// SPDX-License-Identifier: Apache-2.0
import { setTimeout as sleep } from "node:timers/promises";
import { readFile, realpath } from "node:fs/promises";
import { BootloaderClient, FlashWriteError, DEFAULT_BOOTLOADER_BAUD_RATE, DXL_BAUD_RATES } from "./bootloader-client.js";
import { type Request } from "./cli-options.js";
import { identify, readStatus, readUid } from "./device.js";
import { DynamixelClient } from "./dynamixel-client.js";
import { readRoute, RestoreError, withHatRoute } from "./hat-route.js";
import { NodeNetworkTransport, type NetworkEndpoint } from "./node-network-transport.js";
import { NodeSerialTransport } from "./node-serial-transport.js";
import { listPorts, matchPort } from "./ports.js";
import { readField } from "./register.js";
import { PacketSession } from "./session.js";
import { delay, type ByteTransport, TransportClosureError } from "./transport.js";
import { checkLoader, flashApp, planApp, verifyInstalled, type ImagePolicy } from "./update.js";

export type Progress = {
  stage: string; evidence: Record<string, unknown>; log: (message: string) => void;
};

async function connect(transport: ByteTransport, id: number) {
  const session = new PacketSession(transport);
  await session.open();
  return new DynamixelClient(session, id);
}

async function using<T>(client: DynamixelClient, action: (dxl: DynamixelClient) => Promise<T>) {
  try { return await action(client); }
  finally { await client.session.close(); }
}

// A reconnect may retry an open and an identity read. It must never retry the supplied action.
async function reconnect(make: () => Promise<DynamixelClient>, check: (d: DynamixelClient) => Promise<unknown>) {
  const end = Date.now() + 12000;
  for (;;) {
    let client: DynamixelClient | undefined;
    try {
      client = await make();
      await check(client);
      return client;
    } catch (error) {
      await client?.session.close();
      if (error instanceof TransportClosureError || !(error instanceof Error) ||
          !/timeout|closed|not available|not found|ECONNREFUSED|ECONNRESET|ENOENT|EIO|ENODEV/i.test(error.message) ||
          Date.now() >= end) throw error;
      await delay(200);
    }
  }
}

type Mode = "app" | "loader";
type Opener = (mode: Mode) => Promise<DynamixelClient>;

function endpoints(req: Request): Opener {
  let serial = req.v["usb-serial"];
  const h5 = req.product === "k1_hat_h5";
  const reenumerates = h5 && (req.op === "entry" || req.op === "run" || req.v.run || req.v["from-app"]);
  if (reenumerates && !req.network && process.env.CYCLO_FIXED_USB === "1")
    throw new Error("H5 control port can renumber during reset. Use native Linux for this command.");
  let first = true;
  return async mode => {
    if (req.network) return connect(new NodeNetworkTransport(req.network), req.id);
    let path = req.v.port!;
    if (serial || reenumerates) {
      const ports = await listPorts();
      const selected = first ? await realpath(path) : undefined;
      serial ??= ports.find(p => p.path === selected)?.serialNumber;
      if (!serial) throw new Error("USB serial required to follow H5 re-enumeration");
      const found = matchPort(ports, serial, h5 ? mode : undefined);
      if (!found) throw new Error("selected USB device not available in " + mode + " mode");
      if (selected && found !== selected) throw new Error("port and serial mismatch");
      first = false;
      path = found;
    }
    const baudRate = mode === "loader" ? DEFAULT_BOOTLOADER_BAUD_RATE : req.baud;
    return connect(new NodeSerialTransport({path, baudRate}), req.id);
  };
}

async function writeRegister(d: DynamixelClient, req: Request) {
  const reg = req.reg!, data = req.data!;
  const target = reg.address === 7 ? data[0] : req.id;
  if (target !== req.id) {
    const other = new DynamixelClient(d.session, target);
    try {
      await other.ping(req.timeout);
      throw new Error("requested device ID is already occupied");
    } catch (e) {
      if (!(e instanceof Error) || e.message !== "packet timeout") throw e;
    }
  }
  try { await d.write(reg.address, data, req.timeout); }
  catch (error) {
    // Some ID writes reply at the new ID. Reconcile once without repeating the write.
    if (target === req.id || !(error instanceof Error) || !/timeout/.test(error.message)) throw error;
  }
  d.setId(target);
  const identity = await identify(d, req.product, req.timeout);
  const result = await readField(d, reg, req.timeout);
  if (result.bytes.some((value, i) => value !== data[i])) throw new Error("register readback mismatch");
  return {identity, ...result};
}

async function appCommand(d: DynamixelClient, req: Request, p: Progress) {
  const {op, product, timeout} = req;
  p.stage = "identity";
  if (op === "dxl-ping") return d.ping(timeout);
  if (op === "status") {
    const status = await readStatus(d, product, timeout);
    return {...status, uid: await readUid(d, product, timeout)};
  }
  const identity = await identify(d, product, timeout);
  p.evidence.identity = identity;
  p.stage = op;
  if (op === "dxl-read") {
    if (req.reg) return readField(d, req.reg, timeout);
    const {address, length} = req.read!;
    return {address, bytes: Array.from(await d.read(address, length, timeout))};
  }
  if (op === "dxl-write") return writeRegister(d, req);
  if (op === "dxl-reboot") { await d.reboot(timeout); return {acknowledged: true}; }
  throw new Error("unexpected application command");
}

export async function operate(req: Request, p: Progress, signal?: AbortSignal) {
  const {board, product, timeout, v, op} = req;
  const policy: ImagePolicy = {board, sha256: v.sha256!, allowCharacterization: v["allow-characterization"], expectEmpty: v["expect-empty"]};
  p.stage = "image";
  const data = req.usesImage ? await readFile(v.app!) : undefined;
  const plan = data && await planApp(data, policy);
  if (plan) p.evidence.image = plan;
  if (req.dry) {
    p.stage = "plan";
    return {dryRun: true, eraseScope: "application", from: v["from-app"] ? "app" : "loader",
            restart: !!v.run, expectEmpty: !!v["expect-empty"], rate: DXL_BAUD_RATES[req.rate]};
  }
  p.stage = "open";
  const open = endpoints(req);
  if (op.startsWith("dxl-") || op === "status")
    return using(await open("app"), d => appCommand(d, req, p));

  let expectedUid: string | undefined;
  let expectedBaud: number | undefined;
  let loaderClient: BootloaderClient | undefined;
  function loader(d: DynamixelClient) {
    if (loaderClient?.dxl !== d) loaderClient = new BootloaderClient(d.session, d, expectedUid);
    return loaderClient;
  }
  const identifyForEntry = (app: DynamixelClient) => identify(app, product, timeout, "entry");
  const enter = async (app: DynamixelClient) => {
    p.stage = "identity";
    const identity = await identifyForEntry(app);
    p.evidence.identity = identity;
    expectedUid = await readUid(app, product, timeout);
    expectedBaud = identity.baudIndex;
    if (expectedUid && /^(0+|f+)$/.test(expectedUid)) throw new Error("invalid application UID");
    if (product === "cyclo_imu_h5" && DXL_BAUD_RATES[expectedBaud] !== req.baud)
      throw new Error("saved IMU speed mismatch");
    // A direct RS-485 bus may already have another loader waiting at entry speed.
    if (product === "cyclo_imu_h5" && !req.network) {
      const transport = app.session.transport;
      if (!transport.changeOpenBaudRate) throw new Error("cannot check recovery address");
      try {
        await transport.changeOpenBaudRate(DEFAULT_BOOTLOADER_BAUD_RATE);
        await app.session.flush();
        await new BootloaderClient(app.session, app).info(100);
        throw new Error("bootloader already active on this bus");
      } catch (error) {
        if (!(error instanceof Error && error.message === "packet timeout")) throw error;
      } finally {
        await transport.changeOpenBaudRate(req.baud);
        await app.session.flush();
      }
      if (await readUid(app, product, timeout) !== expectedUid) throw new Error("application UID changed");
    }
    p.stage = "entry";
    signal?.throwIfAborted();
    await app.bootloaderEntry(timeout);
  };

  const h5Udp = product === "k1_hat_h5" && req.network?.protocol === "udp";
  const unlimited = !!v["retry-until-success"];

  function linkError(error: unknown) {
    return error instanceof Error && !(error instanceof TransportClosureError) &&
      /^(packet timeout|network (connect timeout|write timeout|socket closed))$|\b(ECONNREFUSED|ENETDOWN|ENETUNREACH|EHOSTUNREACH|ECONNRESET)\b/.test(error.message);
  }

  // A new UDP socket discards stale ACKs. A locked loader ignores the new
  // source port until its 30 s idle reset. Only send INFO while waiting.
  async function recoverLink(client: BootloaderClient) {
    const deadline = performance.now() + 45000;
    for (;;) {
      signal?.throwIfAborted();
      await client.session.close();
      await sleep(250, undefined, {signal});
      try {
        await client.session.open();
        const current = await client.info(1000);
        checkLoader(board, current);
        return current;
      } catch (error) {
        if (!linkError(error) || (!unlimited && performance.now() >= deadline)) throw error;
      }
    }
  }

  async function transfer(d: DynamixelClient) {
    const client = loader(d);
    p.stage = "loader";
    const info = await client.info(timeout);
    checkLoader(board, info);
    p.evidence.loader = info;
    if (op === "info" || op === "entry") return info;
    if (!plan || !data) throw new Error("missing image");
    if (op === "flash") {
      p.stage = "flash";
      let last = -1, allChunksSent = false;
      const install = () => flashApp(client, data, policy, (done, total) => {
        allChunksSent = done === total;
        const percent = Math.floor(10 * done / total) * 10;
        if (percent !== last) p.log("Transfer " + percent + "%");
        last = percent;
      }, req.rate, signal);
      let writes = 0, reconnects = 0;
      for (;;) {
        signal?.throwIfAborted();
        try {
          p.evidence.installed = await install();
          break;
        } catch (err) {
          if (!h5Udp) throw err;
          signal?.throwIfAborted();
          if (err instanceof FlashWriteError) {
            if (!unlimited && writes >= 3) throw err;
            p.evidence.flashRestarts = ++writes;
            p.log(`Flash write failed. Restarting from zero (retry ${writes}).`);
            await sleep(Math.min(10000, 250 * 2 ** (writes - 1)), undefined, {signal});
          } else if (linkError(err)) {
            if (!unlimited && reconnects >= 3) throw err;
            p.evidence.linkRecoveries = ++reconnects;
            p.log("UDP interrupted. Checking loader state before any new erase.");
            const current = await recoverLink(client);
            if (current.appValid) {
              // After the final chunk a lost COMMIT ACK can hide a successful update.
              if (!allChunksSent) throw err;
              p.evidence.installed = verifyInstalled(plan, current);
              break;
            }
          } else throw err;
          last = -1;
          allChunksSent = false;
        }
      }
    } else {
      p.stage = "verify";
      p.evidence.installed = verifyInstalled(plan, info);
    }
    if (op === "run" || v.run) {
      p.stage = "run";
      signal?.throwIfAborted();
      await client.runApp();
      return {restartAcknowledged: true};
    }
    return {verified: true};
  }

  async function checkApp(app: DynamixelClient) {
    const identity = await identify(app, product, timeout);
    const uid = await readUid(app, product, timeout);
    if ((expectedUid && uid !== expectedUid) ||
        (expectedBaud !== undefined && identity.baudIndex !== expectedBaud))
      throw new Error("device UID or saved baud changed after restart");
    p.evidence.reconnected = {identity, uid};
  }

  const ready = async (d: DynamixelClient) => checkLoader(board, await loader(d).info(timeout));
  if (req.hub) {
    const {host, id, uid} = req.hub;
    const management = new NodeNetworkTransport({protocol: "udp", host, port: 5008});
    return using(await connect(management, id), async hub => {
      p.stage = "route";
      const saved = await readRoute(hub, 6, uid);
      if (saved.port !== 5006) throw new Error("unexpected HAT channel 6 port");
      p.evidence.saved = saved;
      if (saved.baudIndex !== 8) throw new Error("C5 application route must be at 6 Mbps before flashing");
      const c5 = (protocol: NetworkEndpoint["protocol"]) =>
        connect(new NodeNetworkTransport({protocol, host, port: saved.port}), req.id);
      const tcp = () => c5("tcp");
      signal?.throwIfAborted();
      const result = await withHatRoute(hub, saved, async switchToLoader => {
        if (v["from-app"]) {
          const app = await reconnect(tcp, identifyForEntry);
          await using(app, enter);
        }
        signal?.throwIfAborted();
        await switchToLoader();
        await delay(200);
        return using(await reconnect(tcp, ready), transfer);
      }).catch(error => {
        // withHatRoute only rethrows the original error after a successful readback.
        p.evidence.restored = !(error instanceof RestoreError);
        throw error;
      });
      p.evidence.restored = true;
      p.stage = "reconnect";
      const verified = await reconnect(() => c5(saved.protocol ? "udp" : "tcp"), checkApp);
      await verified.session.close();
      return result;
    });
  }

  const fromApp = op === "entry" || v["from-app"];
  if (fromApp) {
    await using(await open("app"), enter);
    await delay(250);
  }
  p.stage = "loader";
  const active = fromApp ? await reconnect(() => open("loader"), ready) : await open("loader");
  const result = await using(active, transfer);
  if (op === "run" || v.run) {
    p.stage = "reconnect";
    await delay(350);
    const app = await reconnect(() => open("app"), checkApp);
    await app.session.close();
  }
  return result;
}
