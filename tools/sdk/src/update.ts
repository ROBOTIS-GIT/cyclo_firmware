// SPDX-License-Identifier: Apache-2.0
import { assertIcmImuManifestFlashPolicy, BootloaderClient } from "./bootloader-client.js";
import { boardName, boards, checkId, hexBytes, type Board } from "./device.js";
import { parseImageIdentity } from "./image-identity.js";
import { parseIcmImuBuildManifest, assertIcmImuBuildManifestMatchesBoard } from "./imu-build-manifest.js";
import { models } from "./models.generated.js";
import { crc32, readU16LE, readU32LE, type BootInfo } from "./protocol.js";

export async function sha256(bytes: Uint8Array) {
  return hexBytes(new Uint8Array(await crypto.subtle.digest("SHA-256", Uint8Array.from(bytes))));
}

export function inspectApp(data: Uint8Array) {
  const identity = parseImageIdentity(data);
  const imu = parseIcmImuBuildManifest(data);
  if (!identity || (identity.boardId === "k1_imu_rev07") !== Boolean(imu))
    throw new Error("missing or inconsistent application metadata");
  return { bytes: data.length, identity, imu };
}

function layout(board: Board) {
  const c5 = boards[board].product === "k1_hat_c5";
  return { capacity: (c5 ? 128 : 384) * 1024, stackTop: c5 ? 0x20010000 : 0x200a0000 };
}

export function checkLoader(board: Board, info: BootInfo) {
  const target = boards[boardName(board)];
  if (info.boardId !== target.loader || info.protocolVersion !== 1 || info.bootloaderVersion !== 1 ||
      info.appBase !== 0x08020000 || info.appMaxSize !== layout(board).capacity ||
      info.flashProgramUnit !== 16 || info.preferredChunkSize < 16 || info.preferredChunkSize % 16)
    throw new Error("unexpected bootloader identity, protocol or flash layout");
}

export type ImagePolicy = { board: Board; sha256: string; allowCharacterization?: boolean; expectEmpty?: boolean };
export type AppPlan = Awaited<ReturnType<typeof planApp>>;

/** Validate the exact image against an independently chosen PCB and a trusted digest. */
export async function planApp(image: Uint8Array, policy: ImagePolicy) {
  const board = boardName(policy.board);
  const digest = policy.sha256;
  const allowCharacterization = policy.allowCharacterization;
  const target = boards[board];
  const { capacity, stackTop } = layout(board);
  if (image.length < 64 || image.length > capacity) throw new Error("invalid application length");
  const stack = readU32LE(image, 0), vector = readU32LE(image, 4);
  if (stack <= 0x20000000 || stack > stackTop || stack % 8 ||
      !(vector & 1) || vector < 0x08020001 || vector >= 0x08020000 + image.length)
    throw new Error("invalid application reset vector or stack");
  const { identity, imu } = inspectApp(image);
  const model = models[target.product];
  if (identity.boardId !== target.app || identity.modelNumber !== model.model ||
      identity.firmwareVersion !== model.fw || identity.appBase !== 0x08020000 || identity.appMaxSize !== capacity)
    throw new Error("application does not match selected PCB, model, version or layout");
  if (imu) {
    assertIcmImuBuildManifestMatchesBoard(imu, target.loader);
    assertIcmImuManifestFlashPolicy(imu);
    if (readU16LE(image, imu.offset + 26) !== 1 ||
        imu.outputRateHz !== 1000 || (imu.flags & ((1 << 2) | (1 << 5) | (1 << 14))))
      throw new Error("unsupported IMU control table or build policy");
    if (!allowCharacterization && (imu.flags & 0x4b || imu.sensorToBodyQualification.includes("DEFERRED")))
      throw new Error("IMU is unqualified; explicitly select --allow-characterization for bench work");
  }
  const checksum = crc32(image);
  if (!/^[a-f0-9]{64}$/.test(digest) || await sha256(image) !== digest)
    throw new Error("application SHA-256 mismatch");
  return {board, loader: target.loader, identity, imu, bytes: image.length, sha256: digest, crc32: checksum};
}

export function verifyInstalled(plan: AppPlan, info: BootInfo) {
  checkLoader(plan.board, info);
  if (!info.appValid || info.appSize !== plan.bytes || info.appCrc32 !== plan.crc32)
    throw new Error("installed application validity, length or CRC32 mismatch");
  return { appValid: true, bytes: info.appSize, crc32: info.appCrc32 };
}

/** Keep a private copy between validation and BEGIN, including during port reconnects. */
export async function flashApp(client: BootloaderClient, image: Uint8Array, policy: ImagePolicy,
    onProgress?: (done: number, total: number) => void, rate = 2, signal?: AbortSignal) {
  const expectEmpty = policy.expectEmpty;
  const data = Uint8Array.from(image);
  const plan = await planApp(data, policy);
  checkId(client.dxl.getId());
  const before = await client.info();
  checkLoader(plan.board, before);
  if (before.activeBaudIndex !== 2 || !(Number(before.baudMask) & (1 << 2)))
    throw new Error("loader entry speed not confirmed");
  await client.flash(data, onProgress, plan.identity.firmwareVersion, plan.loader, rate,
                     {board: plan.board, expectEmpty, signal});
  return verifyInstalled(plan, await client.info());
}
