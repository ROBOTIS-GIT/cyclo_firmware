import {
  BootInfo,
  Instruction,
  RESERVED_BOOTLOADER,
  bootloaderResultName,
  buildPacket,
  crc32,
  parseBootInfo,
  parseBootloaderStatus,
  writeU16LE,
  writeU32LE,
} from "./protocol.js";
import { boardName, boards, type Board } from "./device.js";
import { models } from "./models.generated.js";
import { PacketSession } from "./session.js";
import { delay, isDisconnectError } from "./transport.js";
import { DynamixelClient } from "./dynamixel-client.js";
import { parseImageIdentity, type ImageIdentity } from "./image-identity.js";
import type {
  IcmImuBuildManifest,
} from "./imu-build-manifest.js";
import {
  assertIcmImuBuildManifestMatchesBoard,
  parseIcmImuBuildManifest,
} from "./imu-build-manifest.js";

export type EntryMode = "same-port" | "reopen";
export type EntryLogger = (message: string) => void;

const ENTRY_BYTE = 0x4f;
export const DEFAULT_BOOTLOADER_BAUD_RATE = 115200;
export const DXL_BAUD_RATES = [9600, 57600, 115200, 1000000, 2000000, 3000000, 4000000, 4500000, 6000000] as const;
const ENTRY_INDEX = 2;
const RECOVERY_ID = 1;

function assertBoardFlashLayout(info: BootInfo): void {
  const size = info.boardId === "k1_hat_c5" ? 128 * 1024 :
    (info.boardId === "k1_hat_h5" || info.boardId === "k1_imu_rev07") ? 384 * 1024 : undefined;
  if (!size || info.appBase !== 0x08020000 || info.appMaxSize !== size ||
      info.flashProgramUnit !== 16) {
    throw new Error("unsupported board or application layout. No BEGIN or erase was sent");
  }
}

function assertImageMatchesBootloader(identity: ImageIdentity, info: BootInfo): void {
  // Application identity retains the PCB target; bootloader identity is shared.
  const images: Record<string, {bootloader: string; model: number; size: number}> = {
    k1_imu_rev07: {bootloader: "k1_imu_rev07", model: 6040, size: 384 * 1024},
    k1_hat_c5_rev05: {bootloader: "k1_hat_c5", model: 213, size: 128 * 1024},
    k1_hat_h5_rev05: {bootloader: "k1_hat_h5", model: 210, size: 384 * 1024},
    k1_hat_c5_rev07: {bootloader: "k1_hat_c5", model: 213, size: 128 * 1024},
    k1_hat_h5_rev07: {bootloader: "k1_hat_h5", model: 210, size: 384 * 1024},
  };
  const target = images[identity.boardId];
  const boardMatches = target?.bootloader === info.boardId;
  if (!boardMatches || identity.appBase !== info.appBase || identity.appMaxSize !== info.appMaxSize) {
    throw new Error("application identity does not match bootloader; no BEGIN or erase was sent");
  }
  if (target && (identity.modelNumber !== target.model || identity.appBase !== 0x08020000 ||
      identity.appMaxSize !== target.size || info.flashProgramUnit !== 16)) {
    throw new Error("refusing incompatible application identity or flash layout; no BEGIN or erase was sent");
  }
}

export function assertIcmImuManifestFlashPolicy(
  manifest: IcmImuBuildManifest,
  allowCharacterization = false,
): void {
  if (manifest.usesStm32c5CordicHil) {
    throw new Error(
      "refusing ICM STM32 CORDIC HIL-only firmware; " +
        "the ordinary SDK updater accepts application images, not the " +
        "nonproduction SWD HIL image; no BEGIN or erase was sent",
    );
  }
  if (manifest.isAnalysisOnlyNotFlashable) {
    throw new Error(
      "refusing ICM analysis-only/non-flashable firmware; " +
        "select a production image; " +
        "no BEGIN or erase was sent",
    );
  }
  if (!allowCharacterization && (manifest.flags & 0x4b || manifest.sensorToBodyQualification.includes("DEFERRED")))
    throw new Error("IMU build is unqualified for production; use --allow-characterization for bench work");
  const hasProductionEstimator =
    manifest.outputRateHz > 0 || manifest.usesFixedDefaultVqf1khz;
  if (hasProductionEstimator && !manifest.usesStm32c5CordicMath) {
    throw new Error(
      "refusing ICM production-estimator firmware without STM32 CORDIC " +
        "math; select a canonical CORDIC-enabled image; " +
        "no BEGIN or erase was sent",
    );
  }
}

export class FlashWriteError extends Error {}

export class BootloaderClient {
  private identity?: BootInfo;

  constructor(readonly session: PacketSession, readonly dxl: DynamixelClient,
              private readonly expectedUid?: string) {}

  async enterRaw(timeoutMs = 3000): Promise<void> {
    const deadline = Date.now() + timeoutMs;
    while (Date.now() < deadline) {
      const echo = this.session.waitForByte(ENTRY_BYTE, 5);
      try {
        await this.session.write(Uint8Array.from([ENTRY_BYTE]));
      } catch (err) {
        if (!isDisconnectError(err)) {
          throw err;
        }
      }
      if (await echo) {
        return;
      }
      await delay(2);
    }
    throw new Error("bootloader entry timeout");
  }

  async enterViaDxlInstruction(
    timeoutMs = 5000,
    mode: EntryMode = "same-port",
    onPhase?: EntryLogger,
  ): Promise<void> {
    const deadline = Date.now() + timeoutMs;
    onPhase?.("Sending normal DXL PING");
    const ping = await this.dxl.ping(Math.min(1000, timeoutMs));
    onPhase?.(`Ping OK: id ${ping.id}, model ${ping.modelNumber}, firmware ${ping.firmwareVersion}`);
    onPhase?.("Sending DXL bootloader-entry instruction 0xA0");
    await this.dxl.bootloaderEntry(Math.min(1000, timeoutMs));

    if (mode === "reopen") {
      this.session.transport.setBaudRate?.(DEFAULT_BOOTLOADER_BAUD_RATE);
      onPhase?.(`Reopening at bootloader baud ${DEFAULT_BOOTLOADER_BAUD_RATE}`);
      await this.session.close().catch(() => undefined);
      while (Date.now() < deadline) {
        try {
          await this.session.open();
          await this.session.flush();
          await this.info();
          onPhase?.("Bootloader detected");
          return;
        } catch (err) {
          if (!isDisconnectError(err) && !(err instanceof Error && /timeout|not a bootloader/i.test(err.message))) {
            throw err;
          }
          await delay(100);
        }
      }
      throw new Error("bootloader entry reconnect timeout");
    }

    while (Date.now() < deadline) {
      try {
        await delay(100);
        await this.session.flush();
        await this.info();
        onPhase?.("Bootloader detected");
        return;
      } catch (err) {
        if (!(err instanceof Error && /timeout|not a bootloader/i.test(err.message))) {
          throw err;
        }
      }
    }
    throw new Error("bootloader entry same-port timeout");
  }

  async enterAuto(
    timeoutMs = 5000,
    rebootFallback = false,
    mode: EntryMode = "same-port",
    onPhase?: EntryLogger,
  ): Promise<void> {
    try {
      await this.enterViaDxlInstruction(timeoutMs, mode, onPhase);
      return;
    } catch (entryErr) {
      onPhase?.(`Ping-first entry failed: ${entryErr instanceof Error ? entryErr.message : String(entryErr)}`);
    }

    try {
      onPhase?.("Checking whether bootloader is already active");
      await this.info();
      onPhase?.("Bootloader already active");
      return;
    } catch {
      /* Continue to recovery entry paths. */
    }

    if (rebootFallback) {
      onPhase?.("Sending normal DXL reboot fallback");
      await this.dxl.reboot(1000).catch((err) => {
        if (!isDisconnectError(err)) {
          throw err;
        }
      });
      await delay(250);
    }

    onPhase?.("Using raw O bootloader-entry fallback");
    await this.enterRaw(timeoutMs);
    onPhase?.("Bootloader raw entry confirmed");
  }

  async info(timeoutMs = 1000): Promise<BootInfo> {
    const appId = this.dxl.getId();
    if (!Number.isInteger(appId) || appId < 0 || appId >= 253) throw new Error("bootloader requires unicast");
    const info = parseBootInfo(await this.command(Instruction.Info, new Uint8Array(), timeoutMs));
    if (this.expectedUid && info.deviceUid !== this.expectedUid)
      throw new Error("bootloader and application UID mismatch");
    const first = this.identity;
    if (first && (first.boardId !== info.boardId || first.bootloaderVersion !== info.bootloaderVersion ||
        first.deviceUid !== info.deviceUid || first.protocolVersion !== info.protocolVersion))
      throw new Error("bootloader identity changed");
    this.identity ??= {...info};
    return info;
  }

  private async negotiateBaud(info: BootInfo, index: number): Promise<BootInfo> {
    const transport = this.session.transport;
    if (!transport.changeOpenBaudRate || this.dxl.getId() >= 253 ||
        !Number.isInteger(index) || !DXL_BAUD_RATES[index] ||
        !(info.baudMask & (1 << index)) || info.activeBaudIndex !== 2 || index === 2) {
      throw new Error("required bootloader baud negotiation unavailable; no BEGIN sent");
    }
    const challenge = globalThis.crypto.getRandomValues(new Uint8Array(4));
    const token = new DataView(challenge.buffer).getUint32(0, true);
    try {
      const ack = await this.command(Instruction.SetBaud, Uint8Array.of(index));
      if (ack.length !== 1 || ack[0] !== index) throw new Error("invalid SET_BAUD acknowledgment");
      await transport.changeOpenBaudRate(DXL_BAUD_RATES[index]);
      const confirmed = parseBootInfo(await this.command(Instruction.Info, challenge));
      if (confirmed.deviceUid !== info.deviceUid || confirmed.boardId !== info.boardId || confirmed.protocolVersion !== info.protocolVersion ||
          confirmed.bootloaderVersion !== info.bootloaderVersion || confirmed.appBase !== info.appBase ||
          confirmed.appMaxSize !== info.appMaxSize || confirmed.flashProgramUnit !== info.flashProgramUnit ||
          confirmed.baudMask !== info.baudMask || confirmed.activeBaudIndex !== index ||
          confirmed.baudProbe !== token) {
        throw new Error("new-speed bootloader proof mismatch");
      }
      return confirmed;
    } catch (error) {
      // If the old-speed ACK was lost the device may already be at the new
      // speed. It restores entry speed after its pre-BEGIN inactivity timeout.
      await transport.changeOpenBaudRate(DEFAULT_BOOTLOADER_BAUD_RATE);
      throw error;
    }
  }

  async probeBaud(index: number, expectedBoardId: string): Promise<BootInfo> {
    const info = await this.info();
    if (info.boardId !== expectedBoardId) throw new Error("unexpected bootloader board");
    assertBoardFlashLayout(info);
    if (index === ENTRY_INDEX) {
      if (info.activeBaudIndex !== ENTRY_INDEX || !(info.baudMask & (1 << ENTRY_INDEX)))
        throw new Error("entry speed was not confirmed");
      return info;
    }
    const confirmed = await this.negotiateBaud(info, index);
    try {
      const ack = await this.command(Instruction.SetBaud, Uint8Array.of(2));
      if (ack.length !== 1 || ack[0] !== 2) throw new Error("entry-baud acknowledgment failed");
    } finally {
      await this.session.transport.changeOpenBaudRate!(DEFAULT_BOOTLOADER_BAUD_RATE);
    }
    const restored = await this.info();
    if (restored.boardId !== expectedBoardId || restored.activeBaudIndex !== 2)
      throw new Error("entry-baud readback failed");
    return confirmed;
  }

  async begin(size: number, imageCrc32: number, version = 1, baudProbe?: number): Promise<void> {
    const uid = this.identity?.deviceUid;
    if (!uid) throw new Error("read bootloader INFO before BEGIN");
    const prefix = baudProbe === undefined ? 12 : 16;
    const params = new Uint8Array(prefix + 12);
    for (let i = 0; i < 12; i++) params[prefix + i] = parseInt(uid.slice(2 * i, 2 * i + 2), 16);
    if (baudProbe !== undefined) writeU32LE(params, 12, baudProbe);
    writeU32LE(params, 0, size);
    writeU32LE(params, 4, imageCrc32);
    writeU32LE(params, 8, version);
    await this.command(Instruction.Begin, params, 20000);
  }

  async writeChunk(offset: number, chunk: Uint8Array): Promise<void> {
    const params = new Uint8Array(10 + chunk.length);
    writeU32LE(params, 0, offset);
    writeU16LE(params, 4, chunk.length);
    writeU32LE(params, 6, crc32(chunk));
    params.set(chunk, 10);
    await this.command(Instruction.Write, params, 3000);
  }

  async verify(): Promise<void> {
    await this.command(Instruction.Verify, new Uint8Array(), 10000);
  }

  async commit(): Promise<void> {
    await this.command(Instruction.Commit, new Uint8Array(), 3000);
  }

  async runApp(): Promise<void> {
    await this.command(Instruction.RunApp, new Uint8Array(), 3000);
  }

  async flash(image: Uint8Array, onProgress?: (done: number, total: number) => void, version?: number, expectedBoardId?: string, requiredBaudIndex?: number,
      checks?: {board: Board; allowCharacterization?: boolean; expectEmpty?: boolean; signal?: AbortSignal}): Promise<BootInfo> {
    const info = await this.info();
    if (expectedBoardId != null && info.boardId !== expectedBoardId) {
      throw new Error(`unexpected bootloader board ID ${info.boardId}; expected ${expectedBoardId}; no BEGIN or erase was sent`);
    }
    assertBoardFlashLayout(info);
    if (image.length > info.appMaxSize) {
      throw new Error(`image too large: ${image.length} > ${info.appMaxSize}`);
    }
    if (checks?.expectEmpty && (info.appValid || info.appSize || info.appCrc32))
      throw new Error("new loader reports an existing application; no BEGIN sent");
    const imuManifest = parseIcmImuBuildManifest(image);
    const identity = parseImageIdentity(image);
    if (!identity) {
      throw new Error("revision application identity is missing; no BEGIN or erase was sent");
    }
    assertImageMatchesBootloader(identity, info);
    if (checks) {
      const target = boards[boardName(checks.board)];
      if (identity.boardId !== target.app || identity.firmwareVersion !== models[target.product].fw ||
          info.activeBaudIndex !== ENTRY_INDEX ||
          !(info.baudMask & (1 << ENTRY_INDEX)) || !info.preferredChunkSize)
        throw new Error("selected PCB or loader mismatch; no BEGIN sent");
    }
    if (info.boardId === "k1_imu_rev07" && !imuManifest) {
      throw new Error("REV07 IMU manifest is missing; no BEGIN or erase was sent");
    }
    if (imuManifest) {
      assertIcmImuBuildManifestMatchesBoard(imuManifest, info.boardId);
      assertIcmImuManifestFlashPolicy(imuManifest, checks?.allowCharacterization);
    }
    return this.transferValidatedApp(info, image, version ?? identity.firmwareVersion,
      requiredBaudIndex, onProgress, checks?.signal);
  }

  private async transferValidatedApp(info: BootInfo, image: Uint8Array, version: number,
      requiredBaudIndex?: number, onProgress?: (done: number, total: number) => void, signal?: AbortSignal): Promise<BootInfo> {
    // The H5-bridged HAT C5 path uses conservative writes. The advertised
    // preferred size is an upper bound; CRC VERIFY/COMMIT remain mandatory.
    const hatC5 = info.boardId === "k1_hat_c5";
    const chunkSize = Math.min(info.preferredChunkSize || 1024, hatC5 ? 256 : 1024);
    const checksum = crc32(image);
    // A caller may explicitly choose the recovery rate and the original BEGIN.
    if (info.activeBaudIndex !== undefined && info.activeBaudIndex !== ENTRY_INDEX)
      throw new Error("connect at the bootloader entry speed before updating");
    const id = this.dxl.getId();
    if (!Number.isInteger(id) || id < 0 || id >= 253) throw new Error("application updates require unicast");
    if (chunkSize < info.flashProgramUnit || chunkSize % info.flashProgramUnit)
      throw new Error("invalid bootloader chunk alignment; no BEGIN sent");
    const supports4M = this.dxl.getId() < 253 && (info.baudMask & (1 << 6)) !== 0;
    const baudIndex = requiredBaudIndex ?? (supports4M && this.session.transport.changeOpenBaudRate ? 6 : undefined);
    signal?.throwIfAborted();
    const negotiated = baudIndex === undefined || baudIndex === ENTRY_INDEX
      ? undefined : await this.negotiateBaud(info, baudIndex);
    signal?.throwIfAborted();
    await this.begin(image.length, checksum, version, negotiated?.baudProbe);
    for (let offset = 0; offset < image.length; offset += chunkSize) {
      const chunk = image.subarray(offset, Math.min(offset + chunkSize, image.length));
      let lastError: unknown;
      for (let attempt = 0; attempt < 3; attempt++) {
        signal?.throwIfAborted();
        try {
          await this.writeChunk(offset, chunk);
          lastError = undefined;
          break;
        } catch (err) {
          if (err instanceof FlashWriteError) throw err;
          lastError = err;
          await delay(50);
        }
      }
      if (lastError) {
        throw lastError;
      }
      onProgress?.(Math.min(offset + chunk.length, image.length), image.length);
    }
    signal?.throwIfAborted();
    await this.verify();
    signal?.throwIfAborted();
    await this.commit();
    return negotiated ?? info;
  }

  private async command(instruction: number, params = new Uint8Array(), timeoutMs = 1000): Promise<Uint8Array> {
    const id = RECOVERY_ID;
    await this.session.write(buildPacket(id, instruction, params, RESERVED_BOOTLOADER, { byteStuff: false }));
    const packet = await this.session.waitForPacket(timeoutMs);
    const status = parseBootloaderStatus(packet);
    if (packet[4] !== id)
      throw new Error("bootloader status ID mismatch");
    if (status.result !== 0) {
      const message = `bootloader command 0x${instruction.toString(16)} failed: ${bootloaderResultName(status.result)}`;
      if (instruction === Instruction.Write && status.result === 0x05) throw new FlashWriteError(message);
      throw new Error(message);
    }
    return status.data;
  }
}
