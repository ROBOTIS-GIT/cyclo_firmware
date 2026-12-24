// Exercise the real TypeScript packet stream and C parser with every built app.
import assert from "node:assert/strict";
import { spawn } from "node:child_process";
import { once } from "node:events";
import { readFile } from "node:fs/promises";
import { createInterface } from "node:readline";
import { NodeSerialTransport, BootloaderClient, DXL_BAUD_RATES, DynamixelClient, PacketSession,
         boards, flashApp, planApp, sha256, Instruction, parseImageIdentity, parsePacket } from "../tools/sdk/dist/index.js";

// A successful port.update() can leave a different speed in the kernel.
async function checkSerialBaud() {
  const peer = spawn("tests/build/serial_pty", [], {stdio: ["pipe", "pipe", "inherit"]});
  const exited = once(peer, "exit");
  const lines = createInterface({input: peer.stdout})[Symbol.asyncIterator]();
  const path = (await lines.next()).value;
  const port = new NodeSerialTransport({path, baudRate: 115200});
  try {
    await port.open();
    for (const rate of DXL_BAUD_RATES) {
      for (const speed of [rate, 115200]) {
        await port.changeOpenBaudRate(speed);
        peer.stdin.write("\n");
        assert.equal((await lines.next()).value, `${speed} ${speed}`, "kernel RX/TX baud");
      }
    }
  } finally {
    peer.stdin.end();
    await port.close();
  }
  assert.equal((await exited)[0], 0);
  console.log("Verified Linux RX/TX baud changes and return to 115200 on a pseudo-terminal");
}

async function check({path, boot, image, policy}, index, otherProducts) {
  const peer = spawn("tests/build/boot_peer", [boot, path], {stdio: ["pipe", "pipe", "inherit"]});
  const exited = once(peer, "exit");
  let speed = 115200;
  let preflight = true;
  const session = new PacketSession({
    onData(listener) {
      peer.stdout.on("data", listener);
      return () => peer.stdout.off("data", listener);
    },
    async changeOpenBaudRate(rate) { speed = rate; },
    async write(packet) {
      if (preflight) assert.equal(parsePacket(packet).instruction, Instruction.Info);
      const prefix = Buffer.alloc(4);
      prefix.writeUInt32LE(speed);
      peer.stdin.write(Buffer.concat([prefix, packet]));
    },
  });
  session.attach();
  try {
    const client = new BootloaderClient(session, new DynamixelClient(session, 7));
    // INFO identifies the loader and its layout. The model belongs to the app.
    if (index === 2) {
      const current = await client.info();
      assert.equal(current.boardId, boot);
      assert.equal(current.protocolVersion, 1);
      assert.equal(current.bootloaderVersion, 1);
      assert.equal(current.deviceUid, "0102030405060708090a0b0c");
      assert.equal(current.appBase, 0x08020000);
      assert.equal(current.appMaxSize, (boot === "k1_hat_c5" ? 128 : 384) * 1024);
      assert.equal(current.flashProgramUnit, 16);
      assert.equal(current.preferredChunkSize, 1024);
      assert.equal(current.baudMask, (1 << DXL_BAUD_RATES.length) - 1);
      assert.equal(current.activeBaudIndex, index);
      for (const other of otherProducts) {
        await assert.rejects(client.flash(other.image, undefined, 0, boot, index),
          /image too large|application identity does not match bootloader/);
      }
      assert.equal(speed, 115200);
    }
    preflight = false;
    const info = index === 2 ? (await flashApp(client, image, policy), await client.info()) :
      await client.flash(image, undefined, 0, boot, index);
    assert.equal(info.activeBaudIndex, index);
    assert.equal(speed, DXL_BAUD_RATES[index]);
    const installed = await client.info();
    assert.equal(installed.appValid, true);
    assert.equal(installed.appSize, image.length);
    if (index === 2) {
      preflight = true;
      await assert.rejects(flashApp(client, image, {...policy, expectEmpty: true}), /existing application/);
    }
  } finally {
    peer.stdin.end();
    session.detach();
  }
  assert.equal((await exited)[0], 0);
}

const paths = process.argv.slice(2);
assert.equal(paths.length, 5);
if (process.platform === "linux") await checkSerialBaud();
const apps = await Promise.all(paths.map(async path => {
  const image = await readFile(path);
  const { boardId } = parseImageIdentity(image);
  const boot = boardId.startsWith("k1_hat_h5_") ? "k1_hat_h5" :
    boardId.startsWith("k1_hat_c5_") ? "k1_hat_c5" : "k1_imu_rev07";
  const [board] = Object.entries(boards).find(([, def]) => def.app === boardId);
  const policy = {board, sha256: await sha256(image)};
  const plan = await planApp(image, policy);
  await assert.rejects(planApp(image, {...policy, sha256: "0".repeat(64)}), /SHA-256/);
  const bad = Buffer.from(image);
  bad.writeUInt32LE(0, 4);
  await assert.rejects(planApp(bad, {...policy, sha256: await sha256(bad)}), /vector/);
  if (boot === "k1_imu_rev07") {
    assert.equal(plan.imu.sensorToBodyQualification, "PRODUCTION");
    const base = plan.imu.offset;
    for (const role of ["PROFILE", "EXPERIMENT"]) {
      const instrumented = Buffer.from(image);
      instrumented.writeUInt16LE(plan.imu.flags | (1 << 6), base + 12);
      instrumented.fill(0, base + 168, base + 224);
      instrumented.write(role, base + 168);
      const bench = {...policy, sha256: await sha256(instrumented)};
      await assert.rejects(planApp(instrumented, bench), /allow-characterization/);
      await planApp(instrumented, {...bench, allowCharacterization: true});
    }
    const legacy = Buffer.from(image);
    legacy.writeUInt16LE(plan.imu.flags | 0x43, base + 12);
    legacy.fill(0, base + 144, base + 168);
    legacy.write("DEFERRED_HW_SIX_FACE", base + 144);
    const old = {...policy, sha256: await sha256(legacy)};
    await assert.rejects(planApp(legacy, old), /unqualified/);
    await planApp(legacy, {...old, allowCharacterization: true});
  }
  return {path, image, boardId, boot, policy};
}));
assert.equal(new Set(apps.map(app => app.boardId)).size, paths.length);
for (const app of apps) {
  // Both HAT revisions use the same loader within a product.
  const noIO = new Proxy({}, {get() { assert.fail("device accessed before PCB validation"); }});
  for (const wrong of apps.filter(other => other !== app))
    await assert.rejects(flashApp(noIO, wrong.image, {...wrong.policy, board: app.policy.board}),
      /PCB|length|stack/);
  const others = apps.filter(other => other.boot !== app.boot);
  for (const index of DXL_BAUD_RATES.keys()) await check(app, index, others);
  console.log(app.boardId, "verified all nine rates in simulated flash and rejected",
    apps.length - 1, "other-PCB images before I/O");
}
