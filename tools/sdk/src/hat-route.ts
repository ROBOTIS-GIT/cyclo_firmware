// SPDX-License-Identifier: Apache-2.0
import type { DynamixelClient } from "./dynamixel-client.js";
import { identify, readUid } from "./device.js";
import { models } from "./models.generated.js";
import { delay } from "./transport.js";

const regs = models.k1_hat_h5.registers;
function channelRegisters(channel: number) {
  if (!Number.isInteger(channel) || channel < 1 || channel > 6) throw new Error("invalid bridge channel");
  const field = (name: string) => regs[name as keyof typeof regs].address;
  return {
    proto: field(`Socket ${channel} Protocol`),
    port: field(`Socket ${channel} Port`),
    baud: field(`DXL ${channel} Baud Rate`),
    applied: field(`DXL ${channel} Applied Baud Rate`),
    bit: 1 << (channel - 1),
  };
}
const owner = regs["Bridge USB Owner"].address;
const status = regs["Bridge Status Version"].address;
type Channel = ReturnType<typeof channelRegisters>;

export class RestoreError extends Error {
  override name = "RestoreError";
  constructor(readonly saved: Route, cause: unknown, readonly operationError?: unknown) {
    super("H5 route restoration unconfirmed. Stop and check the saved protocol and baud.", {cause});
  }
}

type Route = { channel: number; uid: string; protocol: number; baudIndex: number; port: number };
export async function readRoute(hub: DynamixelClient, channel: number, expectedUid?: string): Promise<Route> {
  await identify(hub, "k1_hat_h5");
  const uid = await readUid(hub, "k1_hat_h5");
  if (!uid || /^(0+|f+)$/.test(uid) || (expectedUid && uid !== expectedUid))
    throw new Error("H5 UID mismatch");
  const header = await hub.read(regs["Bridge Profile Header"].address, 12);
  if (String.fromCharCode(...header.subarray(0, 4)) !== "BPRF" ||
      header[4] !== 1 || header[5] !== 0 || header[8] !== 6 || header[9] !== 84 ||
      header[10] !== 96 || header[11] !== 0)
    throw new Error("unsupported bridge profile layout");
  const ch = channelRegisters(channel);
  const protocol = await hub.read1(ch.proto);
  const socketPort = await hub.read2(ch.port);
  const desired = await hub.read1(ch.baud);
  if (protocol > 1 || !socketPort || desired > 8 ||
      !await channelReady(hub, ch, protocol, desired))
    throw new Error("unexpected bridge configuration or busy channel");
  return {channel, uid, protocol, port: socketPort, baudIndex: desired};
}

async function channelReady(hub: DynamixelClient, ch: Channel, protocol: number, index: number) {
  const [version, busy, udp, config] = await hub.read(status, 4);
  if (version !== 1) throw new Error("unsupported bridge status layout");
  const rates = await hub.read(ch.applied, owner - ch.applied + 1);
  if (rates.at(-1)) throw new Error("bridge owned by USB");
  return rates[0] === index && !((busy | config | rates.at(-2)!) & ch.bit) &&
    Number(Boolean(udp & ch.bit)) === protocol;
}

async function waitForChannel(hub: DynamixelClient, ch: Channel, protocol: number, index: number) {
  for (let attempt = 0; attempt < 30; ++attempt) {
    if (await channelReady(hub, ch, protocol, index)) return;
    await delay(50);
  }
  throw new Error("bridge configuration readback timeout");
}

/** Only call after an explicit write request. Close TCP before each physical baud change. */
export async function withHatRoute<T>(hub: DynamixelClient, saved: Route,
    work: (loaderSpeed: () => Promise<void>) => Promise<T>): Promise<T> {
  const ch = channelRegisters(saved.channel);
  const {baud, proto} = ch;
  let changedProtocol = false, changedBaud = false;
  let operationError: unknown;
  const ensureOwner = async () => {
    if (await readUid(hub, "k1_hat_h5") !== saved.uid || await hub.read1(owner))
      throw new Error("H5 identity or route owner changed");
  };
  const loaderSpeed = async () => {
    await ensureOwner();
    if (saved.baudIndex !== 2) {
      changedBaud = true;
      await hub.write1(baud, 2);
      await waitForChannel(hub, ch, 0, 2);
    }
  };
  try {
    if (saved.protocol !== 0) {
      await ensureOwner();
      changedProtocol = true;
      await hub.write1(proto, 0);
      if (await hub.read1(proto) !== 0) throw new Error("TCP selection failed");
      await waitForChannel(hub, ch, 0, saved.baudIndex);
    }
    return await work(loaderSpeed);
  } catch (error) {
    operationError = error;
    throw error;
  } finally {
    // A missing acknowledgement may still mean that the write took effect.
    // Verify each restoration independently. Never hide an unresolved state.
    const errors: unknown[] = [];
    if (changedBaud) {
      try {
        await ensureOwner();
        if (await hub.read1(baud) !== saved.baudIndex) await hub.write1(baud, saved.baudIndex);
        await waitForChannel(hub, ch, 0, saved.baudIndex);
      } catch (e) { errors.push(e); }
    }
    if (changedProtocol) {
      try {
        await ensureOwner();
        if (await hub.read1(proto) !== saved.protocol) await hub.write1(proto, saved.protocol);
        await waitForChannel(hub, ch, saved.protocol, saved.baudIndex);
      } catch (e) { errors.push(e); }
    }
    try {
      const final = await readRoute(hub, saved.channel, saved.uid);
      if (final.port !== saved.port || final.protocol !== saved.protocol || final.baudIndex !== saved.baudIndex)
        throw new Error("saved bridge route differs after restore");
    } catch (e) { errors.push(e); }
    if (errors.length) throw new RestoreError(saved, errors[0], operationError);
  }
}
