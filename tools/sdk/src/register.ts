// SPDX-License-Identifier: Apache-2.0
import type { DynamixelClient } from "./dynamixel-client.js";

export function field<W extends boolean>(address: number, size: number, writable: W,
    min: number | string, max: number | string, scale: number, unit: string,
    format: "number" | "ipv4" | "bytes" = "number") {
  return { address, size, writable, min, max, scale, unit, format } as const;
}
export type Register = ReturnType<typeof field>;

/** Decode a field from a contiguous CT read. 64-bit times are decimal strings in JSON. */
export function decodeField(reg: Register, data: Uint8Array, start = reg.address) {
  const pos = reg.address - start;
  if (pos < 0 || pos + reg.size > data.length) throw new Error("field outside read");
  const bytes = data.subarray(pos, pos + reg.size);
  if (reg.format === "bytes") return Array.from(bytes);
  if (reg.format === "ipv4") return bytes.join(".");
  const view = new DataView(bytes.buffer, bytes.byteOffset, bytes.length);
  if (reg.size === 8) return view.getBigUint64(0, true).toString();
  const signed = Number(reg.min) < 0;
  const value = reg.size === 1 ? signed ? view.getInt8(0) : view.getUint8(0) :
    reg.size === 2 ? signed ? view.getInt16(0, true) : view.getUint16(0, true) :
    signed ? view.getInt32(0, true) : view.getUint32(0, true);
  return value * reg.scale;
}

export async function readField(client: DynamixelClient, reg: Register, timeout?: number) {
  const bytes = await client.read(reg.address, reg.size, timeout);
  return { value: decodeField(reg, bytes), unit: reg.unit, bytes: Array.from(bytes) };
}

/** Numeric writes accept raw counts, never rounded physical units or indirect windows. */
export function encodeField(reg: Register & {writable: true}, raw: number) {
  if (!reg.writable || reg.format !== "number" || ![1, 2, 4].includes(reg.size)
      || !Number.isSafeInteger(raw) || raw < Number(reg.min) || raw > Number(reg.max)) {
    throw new Error("invalid or read-only register value");
  }
  return Uint8Array.from({length: reg.size}, (_, i) => raw >>> (8 * i));
}
