import assert from "node:assert/strict";
import { test } from "node:test";

import { BootloaderClient } from "./bootloader-client.js";
import { boards } from "./device.js";
import { DynamixelClient } from "./dynamixel-client.js";
import { models as appModels } from "./models.generated.js";
import {
  Instruction,
  RESERVED_BOOTLOADER,
  buildPacket,
  parsePacket,
  readU32LE,
  writeU16LE,
  writeU32LE,
} from "./protocol.js";
import type { PacketSession } from "./session.js";

class FakeSession {
  readonly transport = {};
  packets: Uint8Array[] = [];
  writes: Uint8Array[] = [];
  flushCount = 0;

  async write(data: Uint8Array): Promise<void> {
    this.writes.push(data.slice());
  }

  async waitForPacket(): Promise<Uint8Array> {
    const packet = this.packets.shift();
    if (!packet) {
      throw new Error("no queued packet");
    }
    return packet;
  }

  async flush(): Promise<void> {
    this.flushCount++;
  }
}

class FakeDxl {
  calls: Array<string | [string, number, number]> = [];

  constructor(private readonly modelNumber: number) {}

  getId(): number {
    return 1;
  }

  async ping(): Promise<{ id: number; modelNumber: number; firmwareVersion: number }> {
    this.calls.push("ping");
    return { id: 1, modelNumber: this.modelNumber, firmwareVersion: 1 };
  }

  async bootloaderEntry(): Promise<void> {
    this.calls.push("bootloaderEntry");
  }
}

const uid = Uint8Array.of(1,2,3,4,5,6,7,8,9,10,11,12);

function bootInfoStatus(
  boardIdValue = "k1_hat_c5",
  options: {
    protocolVersion?: number;
    bootloaderVersion?: number;
    appBase?: number;
    appMaxSize?: number;
    flashProgramUnit?: number;
    preferredChunkSize?: number;
    appSize?: number;
    appCrc32?: number;
  } = {},
): Uint8Array {
  const boardId = new TextEncoder().encode(boardIdValue);
  const data = new Uint8Array(25 + boardId.length + 15);
  let offset = 0;
  data[offset] = options.protocolVersion ?? 1; offset += 1;
  writeU16LE(data, offset, options.bootloaderVersion ?? 1); offset += 2;
  writeU32LE(data, offset, options.appBase ?? 0x08010000); offset += 4;
  writeU32LE(data, offset, options.appMaxSize ?? 160 * 1024); offset += 4;
  writeU16LE(data, offset, options.flashProgramUnit ?? 16); offset += 2;
  writeU16LE(data, offset, options.preferredChunkSize ?? 1024); offset += 2;
  data[offset] = 1; offset += 1;
  writeU32LE(data, offset, options.appSize ?? 4096); offset += 4;
  writeU32LE(data, offset, options.appCrc32 ?? 0x12345678); offset += 4;
  data[offset] = boardId.length; offset += 1;
  data.set(boardId, offset);
  data.set([255, 1, 2, ...uid], offset + boardId.length);

  const params = new Uint8Array(1 + data.length);
  params[0] = 0;
  params.set(data, 1);
  return buildPacket(1, Instruction.Status, params, RESERVED_BOOTLOADER, { byteStuff: false });
}

const models = {k1_hat_h5: 210, k1_hat_c5: 213, k1_imu_rev07: 6040} as const;

function revisionImage(boardId: string, modelOverride?: number, fwOverride?: number): Uint8Array {
  const board = boardId.startsWith("k1_hat_h5") ? "k1_hat_h5" :
    boardId === "k1_imu_rev07" ? "k1_imu_rev07" : "k1_hat_c5";
  const image = new Uint8Array(128);
  const view = new DataView(image.buffer);
  view.setUint32(32, 0x43594249, true);
  view.setUint16(36, 1, true); view.setUint16(38, 64, true);
  view.setUint32(40, 0x08020000, true);
  view.setUint32(44, (board === "k1_hat_c5" ? 128 : 384) * 1024, true);
  const product = board === "k1_imu_rev07" ? "cyclo_imu_h5" : board;
  view.setUint16(48, fwOverride ?? appModels[product].fw, true);
  view.setUint16(50, modelOverride ?? models[board], true);
  image.set(new TextEncoder().encode(boardId), 52);
  return image;
}

for (const [boardId, imageId, maximum, advertised, expected] of [
  ["k1_hat_c5", "k1_hat_c5_rev05", 128 * 1024, 1024, 256],
  ["k1_hat_c5", "k1_hat_c5_rev07", 128 * 1024, 128, 128],
  ["k1_hat_h5", "k1_hat_h5_rev05", 384 * 1024, 1024, 1024],
  ["k1_hat_h5", "k1_hat_h5_rev07", 384 * 1024, 1024, 1024],
] as const) {
  const image = Uint8Array.from({length: 800}, (_, i) => i & 255);
  image.set(revisionImage(imageId));
  const session = new FakeSession();
  session.packets.push(bootInfoStatus(boardId, {bootloaderVersion: 1,
    appBase: 0x08020000, appMaxSize: maximum, preferredChunkSize: advertised}));
  const count = Math.ceil(image.length / expected);
  for (let i = 0; i < count + 3; ++i)
    session.packets.push(buildPacket(1, Instruction.Status, Uint8Array.of(0), RESERVED_BOOTLOADER, {byteStuff: false}));
  await new BootloaderClient(session as unknown as PacketSession,
    new FakeDxl(models[boardId]) as unknown as DynamixelClient).flash(image);
  const writes = session.writes.map(packet => parsePacket(packet));
  const begin = writes.find(packet => packet.instruction === Instruction.Begin);
  assert.ok(begin);
  assert.equal(readU32LE(begin.params, 8), appModels[boardId].fw, imageId);
  const data = writes.filter(packet => packet.instruction === Instruction.Write);
  assert.equal(data.length, count);
  data.forEach((packet, index) => {
    const bytes = packet.params;
    const view = new DataView(bytes.buffer, bytes.byteOffset, bytes.byteLength);
    assert.equal(view.getUint32(0, true), index * expected);
    assert.equal(view.getUint16(4, true), Math.min(expected, image.length - index * expected));
    assert.deepEqual(bytes.subarray(10), image.subarray(index * expected, (index + 1) * expected));
  });
  assert.deepEqual(writes.slice(-2).map(packet => packet.instruction), [Instruction.Verify, Instruction.Commit]);
}

for (const [requested, hz] of [9600, 57600, 115200, 1000000, 2000000, 3000000, 4000000, 4500000, 6000000].entries()) {
  for (const fault of ["none", "bad-version", "bad-protocol", "missing-uid", "zero-uid", "bad-ack", "link", "timeout", "stale", "wrong-id", "wrong-rate", "probe-only", "hat-usb", "imu-probe"]) {
    if (requested === 2 && !["none", "probe-only", "imu-probe"].includes(fault)) continue;
    const board = fault === "hat-usb" ? "k1_hat_h5" : fault === "imu-probe" ? "k1_imu_rev07" : "k1_hat_c5";
    let localRate = 115200, peerIndex = 2, erase = 0, proof = 0;
    const session = new FakeSession();
    Object.assign(session.transport, {
      async changeOpenBaudRate(rate: number) {
        if (rate === hz && fault === "link") throw new Error("bridge busy");
        localRate = rate;
      },
    });
    session.write = async bytes => {
      const {instruction, params} = parsePacket(bytes);
      assert.equal(localRate, peerIndex === 2 ? 115200 : hz);
      let reply = new Uint8Array();
      let id = 1;
      if (instruction === Instruction.Info) {
        const base = parsePacket(bootInfoStatus(board, {
          protocolVersion: fault === "bad-protocol" ? 2 : 1,
          bootloaderVersion: fault === "bad-version" ? 2 : 1, appMaxSize: board === "k1_hat_c5" ? 0x20000 : 0x60000, appBase: 0x08020000,
        })).params.subarray(1);
        if (params.length) {
          if (fault === "timeout") return;
          proof = new DataView(params.buffer, params.byteOffset).getUint32(0, true);
          if (fault === "stale") params[0] ^= 0xff;
          if (fault === "wrong-id") id = 2;
        }
        const index = params.length && fault === "wrong-rate" ? 2 : peerIndex;
        const serial = fault === "missing-uid" ? [] : fault === "zero-uid" ? new Uint8Array(12) : uid;
        reply = Uint8Array.from([...base.subarray(0, -15), 255, 1, index, ...params, ...serial]);
      } else if (instruction === Instruction.SetBaud) {
        reply = Uint8Array.of(fault === "bad-ack" ? 255 : params[0]);
        peerIndex = params[0];
      } else if (instruction === Instruction.Begin) {
        assert.equal(localRate, hz);
        assert.equal(params.length, requested === 2 ? 24 : 28);
        assert.equal(readU32LE(params, 8), 0, "preserve an explicit version");
        assert.deepEqual(params.slice(-12), uid);
        if (requested !== 2) assert.equal(new DataView(params.buffer, params.byteOffset).getUint32(12, true), proof);
        erase++;
      }
      session.packets.push(buildPacket(id, Instruction.Status, Uint8Array.of(0, ...reply), RESERVED_BOOTLOADER, {byteStuff:false}));
    };
    const client = new BootloaderClient(session as unknown as PacketSession, new FakeDxl(models[board]) as unknown as DynamixelClient);
    if (fault === "probe-only" || fault === "imu-probe") {
      assert.equal((await client.probeBaud(requested, board)).activeBaudIndex, requested);
      assert.equal(localRate, 115200);
      assert.equal(erase, 0);
    } else {
      const run = fault === "hat-usb"
        ? client.flash(revisionImage("k1_hat_h5_rev07"), undefined, 0, board, requested)
        : client.flash(revisionImage("k1_hat_c5_rev05"), undefined, 0, board, requested);
      if (fault === "none" || fault === "hat-usb") {
        await run;
        assert.equal(erase, 1);
      } else {
        await assert.rejects(run);
        assert.equal(erase, 0, fault);
        assert.equal(localRate, 115200, fault);
      }
    }
  }
}

// An application ID and a shared loader ID serve different purposes.
// Matching capacity or a caller-supplied ID cannot enable a foreign loader.
for (const imageId of ["k1_hat_h5_rev05", "k1_hat_h5_rev07"]) {
  test(imageId + " requires the H5 loader ID before rate negotiation or BEGIN", async () => {
    const session = new FakeSession();
    const client = () => new BootloaderClient(session as unknown as PacketSession,
      new FakeDxl(models.k1_hat_h5) as unknown as DynamixelClient);
    const layout = {bootloaderVersion: 1, appBase: 0x08020000, appMaxSize: 384 * 1024};
    for (const reported of ["other_h5", imageId]) {
      for (const expected of [undefined, reported, "k1_hat_h5"]) {
        session.packets.push(bootInfoStatus(reported, layout));
        await assert.rejects(client().flash(revisionImage(imageId), undefined, 0, expected, 6),
          /unsupported board|unexpected bootloader board/);
      }
      session.packets.push(bootInfoStatus(reported, layout));
      await assert.rejects(client().probeBaud(6, "k1_hat_h5"), /unexpected bootloader board/);
    }
    session.packets.push(bootInfoStatus("k1_hat_h5", layout));
    await assert.rejects(client().flash(revisionImage(imageId), undefined, 0, imageId, 6),
      /unexpected bootloader board/);
    assert.deepEqual(session.writes.map(p => parsePacket(p).instruction), Array(9).fill(Instruction.Info));
  });
}

// The board and flash layout are correct. Changing only the model must
// stop the updater before the first rate change or flash transaction.
for (const [board, imageId, wrongModel] of [
  ["k1_hat_h5", "k1_hat_h5_rev05", models.k1_imu_rev07],
  ["k1_hat_h5", "k1_hat_h5_rev07", models.k1_hat_c5],
  ["k1_hat_c5", "k1_hat_c5_rev05", models.k1_hat_h5],
  ["k1_hat_c5", "k1_hat_c5_rev07", models.k1_imu_rev07],
  ["k1_imu_rev07", "k1_imu_rev07", models.k1_hat_h5],
] as const) {
  test(imageId + " rejects a mismatched model before BEGIN", async () => {
    const session = new FakeSession();
    session.packets.push(bootInfoStatus(board, {
      bootloaderVersion: 1, appBase: 0x08020000,
      appMaxSize: (board === "k1_hat_c5" ? 128 : 384) * 1024,
    }));
    const client = new BootloaderClient(session as unknown as PacketSession,
      new FakeDxl(models[board]) as unknown as DynamixelClient);
    await assert.rejects(client.flash(revisionImage(imageId, wrongModel), undefined, 0, board, 6),
      /incompatible application identity/);
    assert.deepEqual(session.writes.map(p => parsePacket(p).instruction), [Instruction.Info]);
  });
}

for (const board of ["k1_hat_c5-rev05", "k1_hat_c5-rev07"] as const) {
  test(board + " rejects a FW1 target before BEGIN even though FW1 can enter the loader", async () => {
    const session = new FakeSession();
    session.packets.push(bootInfoStatus("k1_hat_c5", {appBase: 0x08020000, appMaxSize: 128 * 1024}));
    const client = new BootloaderClient(session as unknown as PacketSession,
      new FakeDxl(models.k1_hat_c5) as unknown as DynamixelClient);
    const oldImage = revisionImage(boards[board].app, undefined, 1);
    await assert.rejects(client.flash(oldImage, undefined, 1, "k1_hat_c5", 2, {board}),
      /selected PCB or loader mismatch/);
    assert.deepEqual(session.writes.map(p => parsePacket(p).instruction), [Instruction.Info]);
  });
}

for (const [rate, image] of [
  [9, revisionImage("k1_hat_c5_rev05")],
  [-1, revisionImage("k1_hat_c5_rev07")],
  [6, revisionImage("k1_hat_h5_rev05")],
  [6, revisionImage("k1_hat_c5_rev04")],
  [6, revisionImage("unknown")],
  [6, new Uint8Array(64)],
] as const) {
  const session = new FakeSession();
  Object.assign(session.transport, {changeOpenBaudRate: async () => assert.fail("unexpected retune")});
  session.packets.push(bootInfoStatus("k1_hat_c5", {
    bootloaderVersion: 1, appBase: 0x08020000, appMaxSize: 0x20000,
  }));
  const client = new BootloaderClient(session as unknown as PacketSession, new FakeDxl(models.k1_hat_c5) as unknown as DynamixelClient);
  await assert.rejects(client.flash(image, undefined, 0, "k1_hat_c5", rate));
  assert.deepEqual(session.writes.map(p => parsePacket(p).instruction), [Instruction.Info]);
}
