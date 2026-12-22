// SPDX-License-Identifier: Apache-2.0
import { isIPv4 } from "node:net";
import { parseArgs } from "node:util";
import { boards, boardName, checkId } from "./device.js";
import { DXL_BAUD_RATES } from "./bootloader-client.js";
import { models } from "./models.generated.js";
import { encodeField, type Register } from "./register.js";

export const SCHEMA = 1;
export const VERSION = "1.0.0";
const commands = {
  "version": [], "help": [], "inspect": [], "list-ports": [], "probe": [],
  "dxl-ping": [], "dxl-read": ["address", "length", "register"], "status": [],
  "dxl-write": ["register", "value", "execute"], "dxl-reboot": ["execute"],
  "entry": ["execute"], "info": [], "verify": ["app", "sha256", "allow-characterization"],
  "run": ["app", "sha256", "allow-characterization", "execute"],
  "flash": ["app", "sha256", "allow-characterization", "execute", "from-app", "run",
            "dry-run", "expect-empty", "retry-until-success", "rate", "hat", "h5-id", "h5-uid"],
} as const;
export type Command = keyof typeof commands;
const writeFields = ["ID", "Return Delay Time", "LED"];
export const capabilities = {version: VERSION, schema: SCHEMA, operations: Object.keys(commands),
  boards: Object.keys(boards), writeFields, transports: ["serial", "tcp", "udp"], eraseScope: "application"};
export const usage = `cyclo-firmware COMMAND [options] [--json]
  version | list-ports | inspect APP.bin | probe PORT PRODUCT ID BAUD_INDEX
  status | dxl-ping | dxl-read (--register NAME | --address N --length N)
  dxl-write --register NAME --value RAW --execute | dxl-reboot --execute
  entry --execute | info | verify IMAGE | run IMAGE --execute
  flash IMAGE [--from-app | --expect-empty] [--rate INDEX] [--run] [--execute | --dry-run]
           [--retry-until-success] (H5 UDP flash only; repeated erases wear flash)
  IMAGE    --app APP.bin --sha256 TRUSTED_HEX [--allow-characterization]
  TARGET   --board PCB --id ID [--timeout MS] plus one endpoint
           --port PATH [--baud BPS] [--usb-serial SERIAL] | --tcp IP:PORT | --udp IP:PORT
           --hat IP --h5-id ID --h5-uid HEX (managed C5 flash and restart)
  PCB      ${Object.keys(boards).join(", ")}
Flash without --execute checks files only. Default entry point is an active loader.
See docs/flashing.md before connecting a device.`;

const str = {type: "string"} as const, bool = {type: "boolean"} as const;
const options = {
  board: str, id: str, port: str, "usb-serial": str, baud: str, tcp: str, udp: str, timeout: str,
  register: str, address: str, length: str, value: str, app: str, sha256: str, rate: str,
  hat: str, "h5-id": str, "h5-uid": str, "from-app": bool, run: bool,
  "retry-until-success": bool, "allow-characterization": bool, execute: bool, json: bool, "dry-run": bool, "expect-empty": bool,
};
function integer(value: string | undefined, name: string, max: number, min = 0) {
  const n = Number(value);
  if (value === undefined || !/^-?\d+$/.test(value) || !Number.isSafeInteger(n) || n < min || n > max)
    throw new Error("invalid or missing " + name);
  return n;
}

export function parseCli(args: string[]) {
  const {values: v, positionals, tokens} = parseArgs({args, options, allowPositionals: true, tokens: true});
  const seen = new Set<string>();
  for (const t of tokens) if (t.kind === "option") {
    if (seen.has(t.name)) throw new Error("duplicate option --" + t.name);
    seen.add(t.name);
  }
  const [name, ...rest] = positionals;
  if (!Object.hasOwn(commands, name)) throw new Error("unknown operation. Use cyclo-firmware help");
  const op = name as Command;
  const targetRequired = !["help", "version", "list-ports", "inspect", "probe"].includes(op);
  const flags = targetRequired ? ["board", "id", "port", "usb-serial", "baud", "tcp", "udp", "timeout"] : [];
  for (const key of seen)
    if (!["json", ...flags, ...commands[op]].includes(key)) throw new Error("unexpected option --" + key);
  if (rest.length !== (op === "inspect" ? 1 : op === "probe" ? 4 : 0) || rest.some(a => !a))
    throw new Error("unexpected arguments. Use cyclo-firmware help");
  if (!targetRequired) return {kind: "local" as const, op, rest};
  const board = boardName(v.board ?? "");
  const product = boards[board].product;
  const id = checkId(integer(v.id, "--id", 252));
  const timeout = integer(v.timeout ?? "1000", "--timeout", 60000, 10);
  const dry = op === "flash" && !v.execute;
  if (v["expect-empty"] && v["from-app"]) throw new Error("expected new loader or running application, choose one");
  if (v["dry-run"] && v.execute) throw new Error("--dry-run and --execute conflict");
  if (["entry", "run", "dxl-reboot", "dxl-write"].includes(op) && !v.execute)
    throw new Error("explicit --execute required");
  const usesImage = ["flash", "verify", "run"].includes(op);
  if (usesImage && (!v.app || !/^[a-f0-9]{64}$/.test(v.sha256 ?? "")))
    throw new Error("supply --app and trusted --sha256");
  if (v["allow-characterization"] && product !== "cyclo_imu_h5")
    throw new Error("characterization flag only applies to IMU");
  const endpoints = [v.port, v.tcp, v.udp, v.hat].filter(x => x !== undefined);
  if ((!dry && endpoints.length !== 1) || endpoints.length > 1 || endpoints.some(s => !s))
    throw new Error("select exactly one endpoint");
  const rate = integer(v.rate ?? "2", "--rate", DXL_BAUD_RATES.length - 1);
  const baud = integer(v.baud ?? "6000000", "--baud", 6000000, 9600);
  if (!(DXL_BAUD_RATES as readonly number[]).includes(baud) || (!v.port && (v.baud || v["usb-serial"])) ||
      (v["usb-serial"] !== undefined && !v["usb-serial"]))
    throw new Error("invalid serial endpoint or baud");
  let network;
  if (v.tcp || v.udp) {
    const [host, raw, ...extra] = (v.tcp || v.udp)!.split(":");
    if (!isIPv4(host) || extra.length) throw new Error("expected IPv4:port");
    const port = integer(raw, "network port", 65535, 1);
    const protocol = v.tcp ? "tcp" as const : "udp" as const;
    if (["entry", "flash", "run"].includes(op) &&
        !(product === "k1_hat_h5" && protocol === "udp" && port === 5008))
      throw new Error("use serial, managed --hat for C5, or an Ethernet-enabled H5 loader on UDP 5008");
    network = {protocol, host, port};
  }
  if (v["retry-until-success"] && (product !== "k1_hat_h5" || network?.protocol !== "udp"))
    throw new Error("--retry-until-success requires H5 UDP flash");
  if (rate !== 2 && (network || v.hat || product === "k1_hat_c5"))
    throw new Error("bridged updates require entry rate 2");
  let hub;
  if (v.hat) {
    if (product !== "k1_hat_c5" || !isIPv4(v.hat) || !v.run ||
        ((v.execute || v["h5-uid"] !== undefined) && !/^[0-9a-f]{24}$/.test(v["h5-uid"] ?? "")))
      throw new Error("--hat needs a HAT C5 PCB, IPv4, --run and the 12-byte H5 UID for execution");
    hub = {host: v.hat, id: integer(v["h5-id"], "--h5-id", 252), uid: v["h5-uid"]};
  } else if (v["h5-id"] !== undefined || v["h5-uid"] !== undefined) throw new Error("missing --hat");
  const fields = models[product].registers;
  let reg: Register | undefined, data: Uint8Array | undefined;
  if (v.register !== undefined) {
    if (!Object.hasOwn(fields, v.register) || v.address !== undefined || v.length !== undefined)
      throw new Error("select a single known register");
    reg = (fields as Record<string, Register>)[v.register];
  }
  let read;
  if (op === "dxl-read" && !reg) {
    const address = integer(v.address, "--address", 65535);
    const length = integer(v.length, "--length", 1024, 1);
    if (address + length > 65536) throw new Error("read range too large");
    read = {address, length};
  }
  if (op === "dxl-write") {
    if (!reg?.writable || !writeFields.includes(v.register!))
      throw new Error("unsupported or read-only register");
    data = encodeField({...reg, writable: true}, integer(v.value, "--value", 0xffffffff, -0x80000000));
  }
  return {kind: "device" as const, op, v, board, product, id, timeout, dry, rate, baud,
    network, hub, reg, data, read, usesImage};
}
export type Request = Extract<ReturnType<typeof parseCli>, {kind: "device"}>;
