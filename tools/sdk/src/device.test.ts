// SPDX-License-Identifier: Apache-2.0
import { test } from "node:test";
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { once } from "node:events";
import { createSocket } from "node:dgram";
import { createServer } from "node:net";
import { DynamixelClient, PacketSession, WebSerialTransport, WebSocketTransport, buildPacket,
  parsePacket, Instruction, decodeField, encodeField, readStatus, models } from "./browser.js";
import { NodeNetworkTransport } from "./node-network-transport.js";
import { identify } from "./device.js";
import { matchPort } from "./ports.js";
import { parseCli } from "./cli-options.js";
import { readRoute, withHatRoute, RestoreError } from "./hat-route.js";

const fixture = Uint8Array.from([0xff,0xff,0xfd,0x00,0x01,0x03,0x00,0x01,0x19,0x4e]);
const reply = buildPacket(1, Instruction.Status, Uint8Array.of(0, 210, 0, 1));
const ping = {id: 1, modelNumber: 210, firmwareVersion: 1};

test("only loader entry accepts compatible earlier application versions", async t => {
  const model = models.k1_hat_h5;
  const saved = {...model};
  t.after(() => { Object.assign(model, saved); });
  Object.assign(model, {minFw: 2, fw: 4});
  const device = (fw: number, ctFw = fw, modelNumber = 210) => ({
    getId: () => 1,
    ping: async () => ({...ping, modelNumber, firmwareVersion: fw}),
    read: async () => Uint8Array.of(modelNumber, 0, 0, 0, 0, 0, ctFw, 1, 8, 0),
  } as unknown as DynamixelClient);
  const entry = (d: DynamixelClient) => identify(d, "k1_hat_h5", 1000, "entry");
  for (const fw of [2, 3, 4]) await entry(device(fw));
  for (const fw of [0, 1, 5]) await assert.rejects(entry(device(fw)), /firmware version/);
  await assert.rejects(entry(device(3, 3, 213)), /device model/);
  await assert.rejects(entry(device(3, 4)), /readback/);
  await assert.rejects(identify(device(3), "k1_hat_h5"), /firmware version/);
  await identify(device(4), "k1_hat_h5");
});

test("browser entry point has no bare, node or native dependencies", async () => {
  const seen = new Set<string>();
  async function visit(path: string) {
    if (seen.has(path)) return;
    seen.add(path);
    const js = await readFile(new URL(path, import.meta.url), "utf8");
    assert.doesNotMatch(js, /\b(?:Buffer\.|process\.|require\s*\()/);
    for (const [,next] of js.matchAll(/(?:from\s+|import\s*\(?\s*)["']([^"']+)["']/g)) {
      assert.match(next, /^\.\/[a-z.-]+\.js$/);
      await visit(next);
    }
  }
  await visit("./browser.js");
  assert.ok(seen.has("./device.js"));
});

test("generated fields retain endian order, signed units, access, limits and 64-bit times", () => {
  const imu = models.cyclo_imu_h5.registers;
  assert.equal(decodeField(imu["Angular Velocity Y"], Uint8Array.of(0, 0, 240, 255)), -1);
  assert.equal(decodeField(imu["Integration End Time"], new Uint8Array(8).fill(255)), "18446744073709551615");
  assert.equal(decodeField(models.k1_hat_h5.registers["IP Address"], Uint8Array.of(192,168,200,200)), "192.168.200.200");
  assert.deepEqual(encodeField(imu.ID, 202), Uint8Array.of(202));
  assert.throws(() => encodeField(imu.ID, 254), /read-only/);
  // @ts-expect-error read-only fields are rejected at compile time and at run time.
  assert.throws(() => encodeField(imu["Model Number"], 1), /read-only/);
});

test("strict option validation happens before opening anything", () => {
  const options = ["--board", "k1_hat_h5-rev07", "--id", "1", "--port", "/none"];
  for (const args of [["status", "--execute"], ["flash", "--execute"], ["entry"], ["dxl-reboot"],
      ["status", "--id", "1"], ["status", "--tcp", "127.0.0.1:1234"], ["dxl-read", "--address", "65535", "--length", "2"],
      ["dxl-write", "--execute", "--register", "DXL 6 Baud Rate", "--value", "2"],
      ["dxl-write", "--execute", "--register", "Model Number", "--value", "0"]])
    assert.throws(() => parseCli([...args, ...options]));
  for (const id of ["-1", "254", "1.5", "256", "0x0"]) {
    assert.throws(() => parseCli(["status", ...options.map(v => v === "1" ? id : v)]));
  }
  const update = ["flash", "--board", "k1_hat_c5-rev07", "--id", "1", "--app", "none",
    "--sha256", "0".repeat(64), "--execute", "--run"];
  assert.throws(() => parseCli([...update, "--tcp", "127.0.0.1:5006"]));
  assert.throws(() => parseCli([...update, "--hat", "127.0.0.1", "--h5-id", "1"]));
  assert.throws(() => parseCli(["status", "--board", "k1_hat_h5", "--port", "/none", "--id", "1"]));
});

test("renumbering follows exactly one control port with the same USB serial", () => {
  const app = {path:"/dev/ttyACM0", serialNumber:"AS1", vendorId:"fff1", productId:"ff4a", interfaceNumber:"00"};
  const loader = {...app, path:"/dev/ttyACM4", productId:"ff48"};
  assert.equal(matchPort([app, {...app, interfaceNumber:"02", path:"/dev/ttyACM1"}], "AS1", "app"), app.path);
  assert.equal(matchPort([loader, {...loader, serialNumber:"AS2"}], "AS1", "loader"), loader.path);
  assert.equal(matchPort([loader], "AS1", "app"), undefined);
  assert.throws(() => matchPort([loader, {...loader, path:"/dev/ttyACM1"}], "AS1", "loader"), /ambiguous/);
});

test("Web Serial reassembles split first-read packets, rejects CRC errors and releases locks", async () => {
  let stream!: ReadableStreamDefaultController<Uint8Array>, closed = false, bad = false;
  const readable = new ReadableStream<Uint8Array>({start(c) { stream = c; }});
  const writable = new WritableStream<Uint8Array>({write(packet) {
    const {instruction, params} = parsePacket(packet);
    const bytes = instruction === 1 ? reply.slice() :
      buildPacket(1, Instruction.Status, params[0] === 0 ? Uint8Array.of(0,210,0,0,0,0,0,1,1,8,0) :
        Uint8Array.of(0,8,8,8,8,8,8));
    if (instruction === 1) assert.deepEqual(packet, fixture);
    else assert.equal(instruction, 2);
    if (bad) bytes[bytes.length - 1] ^= 1;
    stream.enqueue(Uint8Array.of(2, 3, 4, 0xff, 0xff));
    stream.enqueue(bytes.slice(2));
  }});
  const session = new PacketSession(new WebSerialTransport({
    async open() {}, readable, writable, async close() {closed = true;},
  }, 115200));
  await session.open();
  const dxl = new DynamixelClient(session, 1);
  assert.equal((await readStatus(dxl, "k1_hat_h5")).fields["DXL 6 Baud Rate"], 8);
  bad = true;
  await assert.rejects(dxl.ping(), /bad packet crc/);
  const pending = session.waitForPacket(10000);
  stream.close();
  await assert.rejects(pending, /disconnected/);
  await session.close();
  assert.ok(!readable.locked && !writable.locked && closed);
});

test("WebSocket sends binary bytes and drops a disconnected transaction", async t => {
  let socket!: FakeSocket;
  class FakeSocket {
    readyState = 1;
    onopen?: () => void;
    onmessage?: (event: {data: ArrayBuffer}) => void;
    onclose?: () => void;
    constructor() { socket = this; queueMicrotask(() => this.onopen?.()); }
    send(data: Uint8Array) {
      assert.deepEqual(data, fixture);
      for (const byte of reply) this.onmessage?.({data: Uint8Array.of(byte).buffer});
    }
    close() { this.readyState = 3; }
  }
  const old = globalThis.WebSocket;
  t.after(() => { globalThis.WebSocket = old; });
  globalThis.WebSocket = FakeSocket as unknown as typeof WebSocket;
  const session = new PacketSession(new WebSocketTransport("ws://localhost"));
  await session.open();
  assert.deepEqual(await new DynamixelClient(session, 1).ping(), ping);
  const pending = session.waitForPacket(10000);
  socket.onclose?.();
  await assert.rejects(pending, /closed/);
  await session.close();
});

test("connected UDP accepts partial datagrams and times out without a reply", async t => {
  const socket = createSocket("udp4");
  socket.bind(0, "127.0.0.1");
  await once(socket, "listening");
  t.after(() => socket.close());
  socket.once("message", (bytes, remote) => {
    assert.deepEqual(Uint8Array.from(bytes), fixture);
    socket.send(reply.slice(0, 5), remote.port, remote.address);
    socket.send(reply.slice(5), remote.port, remote.address);
  });
  const session = new PacketSession(new NodeNetworkTransport({protocol:"udp",host:"127.0.0.1",port:socket.address().port}));
  await session.open();
  t.after(() => session.close());
  const client = new DynamixelClient(session, 1);
  assert.deepEqual(await client.ping(), ping);
  await assert.rejects(client.ping(40), /timeout/);
});

test("TCP splits frames and closes immediately on link loss", async t => {
  const server = createServer(s => {
    let n = 0;
    s.on("data", () => {
      if (n++) s.end();
      else { s.write(reply.slice(0,3)); setImmediate(() => s.write(reply.slice(3))); }
    });
  });
  server.listen(0, "127.0.0.1");
  await once(server, "listening");
  t.after(() => server.close());
  const address = server.address();
  assert.ok(address && typeof address !== "string");
  const session = new PacketSession(new NodeNetworkTransport({protocol:"tcp",host:"127.0.0.1",port:address.port}));
  await session.open();
  t.after(() => session.close());
  const client = new DynamixelClient(session, 1);
  assert.deepEqual(await client.ping(), ping);
  await assert.rejects(client.ping(10000), /closed/);
});

for (const failure of ["transfer", "lost-ack", "restore"]) test("C5 route cleanup on " + failure, async () => {
  const ct = new Uint8Array(3000);
  ct.set([210,0,0,0,0,0,1,1,8], 0);
  ct[39] = 1;
  ct[59] = ct[65] = 8;
  ct.set([66,80,82,70,1,0,250,0,6,84,96,0], 80);
  ct[768] = 1; ct[770] = 32;
  ct.fill(11, 2828, 2840);
  const hub = {
    getId: () => 1, ping: async () => ping,
    read: async (n:number, len:number) => ct.slice(n,n+len),
    read1: async (n:number) => ct[n], read2: async () => 5006,
    write1: async (n:number, v:number) => {
      if (failure === "restore" && v === 8) throw new Error("restore failed");
      ct[n] = v;
      if (n === 59) ct[65] = v;
      if (n === 39) ct[770] = v << 5;
      if (failure === "lost-ack" && v === 2) throw new Error("lost ACK");
    }
  } as unknown as DynamixelClient;
  const result = withHatRoute(hub, {channel:6, uid:"0b".repeat(12), protocol:1, baudIndex:8, port:5006}, async change => {
    await change();
    throw new Error("lost C5");
  });
  if (failure === "restore") await assert.rejects(result, RestoreError);
  else await assert.rejects(result, /lost C5|lost ACK/);
  assert.equal(ct[39], 1);
  assert.equal(ct[59], failure === "restore" ? 2 : 8);
});

test("network boot entry is confined to H5 management UDP", () => {
  const args = ["entry", "--execute", "--id", "200", "--board"];
  for (const board of ["k1_hat_h5-rev05", "k1_hat_h5-rev07"]) {
    const target = [...args, board];
    assert.equal(parseCli([...target, "--udp", "192.168.200.200:5008"]).network?.port, 5008);
    assert.throws(() => parseCli([...target, "--tcp", "192.168.200.200:5008"]));
    assert.throws(() => parseCli([...target, "--udp", "192.168.200.200:5002"]));
  }
  for (const board of ["k1_hat_c5-rev07", "cyclo_imu_h5-rev07"])
    assert.throws(() => parseCli([...args, board, "--udp", "192.168.200.200:5008"]));
});

test("unlimited retries are opt-in for H5 UDP flash only", () => {
  const args = ["flash", "--retry-until-success", "--app", "app.bin", "--sha256", "a".repeat(64),
                "--id", "200", "--board", "k1_hat_h5-rev05"];
  assert.doesNotThrow(() => parseCli([...args, "--udp", "192.168.200.200:5008"]));
  assert.throws(() => parseCli([...args, "--port", "/dev/ttyACM0"]), /requires H5 UDP/);
  assert.throws(() => parseCli(["info", "--retry-until-success"]), /unexpected option/);
});

test("all six routes check their own applied state and shared USB ownership", async () => {
  const ct = new Uint8Array(3000);
  ct.set([210,0,0,0,0,0,1,1,8]);
  ct.fill(11, 2828, 2840);
  ct.set([66,80,82,70,1,0,250,0,6,84,96,0], 80);
  ct[768] = 1;
  const hub = {
    getId: () => 1, ping: async () => ping,
    read: async (n:number, len:number) => ct.slice(n,n+len),
    read1: async (n:number) => ct[n], read2: async (n:number) => ct[n] | (ct[n+1] << 8),
  } as unknown as DynamixelClient;
  for (let i = 0; i < 6; ++i) {
    ct[34+i] = 1;
    new DataView(ct.buffer).setUint16(40+2*i, 5001+i, true);
    ct[54+i] = ct[60+i] = 8;
    ct[770] |= 1 << i;
    ct[88] = 5;
    await assert.rejects(readRoute(hub, i+1), /unsupported bridge profile/);
    ct[88] = 6;
    ct[769] = 63 ^ (1 << i);
    assert.equal((await readRoute(hub, i+1)).port, 5001+i);
    for (const addr of [66, 769, 771, 67]) {
      ct[addr] = addr === 67 ? 1 : 1 << i;
      await assert.rejects(readRoute(hub, i+1), /busy channel|owned by USB/);
      ct[addr] = 0;
    }
  }
});

test("H5 VCP masks and six read-only bridge records match the wire layout", () => {
  const regs = models.k1_hat_h5.registers;
  const mask = regs["VCP Requested Channel Mask"];
  for (let value = 1; value <= 63; value++)
    assert.deepEqual(encodeField(mask, value), Uint8Array.of(value));
  for (const value of [0, 64, 255]) assert.throws(() => encodeField(mask, value));
  const records = Object.values(regs).filter(reg => reg.address >= 96 && reg.address < 600);
  assert.equal(records.length, 6);
  records.forEach((reg, i) => {
    assert.equal(reg.address, 96 + i * 84);
    assert.equal(reg.writable, false);
    const data = new Uint8Array(84).fill(i + 1);
    assert.deepEqual(decodeField(reg, data), Array.from(data));
  });
});
