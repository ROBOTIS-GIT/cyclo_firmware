// SPDX-License-Identifier: Apache-2.0
import { models } from "./models.generated.js";
import { decodeField, type Register } from "./register.js";
import { readU16LE } from "./protocol.js";
import type { DynamixelClient } from "./dynamixel-client.js";

export const boards = {
  "k1_hat_c5-rev05": {product: "k1_hat_c5", app: "k1_hat_c5_rev05", loader: "k1_hat_c5"},
  "k1_hat_c5-rev07": {product: "k1_hat_c5", app: "k1_hat_c5_rev07", loader: "k1_hat_c5"},
  "k1_hat_h5-rev05": {product: "k1_hat_h5", app: "k1_hat_h5_rev05", loader: "k1_hat_h5"},
  "k1_hat_h5-rev07": {product: "k1_hat_h5", app: "k1_hat_h5_rev07", loader: "k1_hat_h5"},
  "cyclo_imu_h5-rev07": {product: "cyclo_imu_h5", app: "k1_imu_rev07", loader: "k1_imu_rev07"},
} as const;
export type Board = keyof typeof boards;
export type Product = keyof typeof models;

export function boardName(value: string): Board {
  if (!Object.hasOwn(boards, value)) throw new Error("select an exact PCB with --board");
  return value as Board;
}

export function checkId(id: number) {
  if (!Number.isInteger(id) || id < 0 || id > 252) throw new Error("expected unicast ID 0..252");
  return id;
}

export async function identify(client: DynamixelClient, product: Product, timeout = 1000,
    phase: "current" | "entry" = "current") {
  checkId(client.getId());
  const ping = await client.ping(timeout);
  const model = models[product];
  // Only bootloader entry may start from an older compatible application.
  const minimum = phase === "entry" ? model.minFw : model.fw;
  if (ping.modelNumber !== model.model || !Number.isInteger(ping.firmwareVersion) ||
      ping.firmwareVersion < minimum || ping.firmwareVersion > model.fw)
    throw new Error("unexpected device model or firmware version");
  const ct = await client.read(0, 10, timeout);
  if (readU16LE(ct, 0) !== ping.modelNumber || ct[6] !== ping.firmwareVersion || ct[7] !== ping.id || ct[8] > 8)
    throw new Error("device identity readback mismatch");
  return { ...ping, baudIndex: ct[8], returnDelayUs: ct[9] * 2 };
}

export function hexBytes(bytes: Uint8Array) {
  return Array.from(bytes, b => b.toString(16).padStart(2, "0")).join("");
}

export async function readUid(client: DynamixelClient, product: Product, timeout = 1000) {
  if (product === "k1_hat_c5") return undefined;
  const address = product === "k1_hat_h5" ? models.k1_hat_h5.registers["Factory Device UID"].address :
    models.cyclo_imu_h5.registers["Device UID 0"].address;
  return hexBytes(await client.read(address, 12, timeout));
}

// Keep the first status reads identical to docs/first-read.md. Never change a route.
export async function readStatus(client: DynamixelClient, product: Product, timeout = 1000) {
  const identity = await identify(client, product, timeout);
  const [start, length] = product === "k1_hat_h5" ? [54, 6] :
    product === "k1_hat_c5" ? [70, 14] : [70, 238];
  const block = await client.read(start, length, timeout);
  const fields: Record<string, ReturnType<typeof decodeField>> = {};
  for (const [name, reg] of Object.entries<Register>(models[product].registers)) {
    if (reg.address >= start && reg.address + reg.size <= start + length)
      fields[name] = decodeField(reg, block, start);
  }
  if (product === "cyclo_imu_h5") {
    const valid = Number(fields["IMU Validity Flags"]);
    const dt = Number(fields["Integration DT"]);
    const fault = Number(fields["Hardware Error Status"]);
    if (fault || !dt || !(valid & 128)) for (const axis of "XYZ") delete fields["Angular Velocity " + axis];
    if (fault || !dt || !(valid & 256)) for (const axis of "XYZ") delete fields["Specific Force " + axis];
    if (fault || !(valid & 8)) for (const axis of "WXYZ") delete fields["Orientation " + axis];
  }
  return { identity, fields };
}
