#!/usr/bin/env node
// SPDX-License-Identifier: Apache-2.0
import { readFile } from "node:fs/promises";
import { BootloaderClient, DEFAULT_BOOTLOADER_BAUD_RATE, DXL_BAUD_RATES } from "./bootloader-client.js";
import { capabilities, parseCli, SCHEMA, usage, VERSION } from "./cli-options.js";
import { boards, checkId } from "./device.js";
import { DynamixelClient } from "./dynamixel-client.js";
import { RestoreError } from "./hat-route.js";
import { type Progress } from "./operations.js";
import { PacketSession } from "./session.js";
import { inspectApp, sha256 } from "./update.js";

const args = process.argv.slice(2);
if (!args.length || args.includes("--help") || args.includes("-h")) args.splice(0, args.length, "help");
if (args[0] === "--version") args[0] = "version";
const json = args.includes("--json");
const progress: Progress = {stage: "arguments", evidence: {}, log: text => console.error(text)};
let operation = args.find(a => !a.startsWith("-")) ?? "unknown";
let target: Record<string, unknown> | null = null;

async function main() {
  const req = parseCli(args);
  operation = req.op;
  if (req.kind === "device") {
    const {board, id, v, hub} = req;
    target = {board, id, endpoint: v.port ?? v.tcp ?? v.udp ?? v.hat, hub};
    const {operate} = await import("./operations.js");
    if (req.op !== "flash" || req.dry) return operate(req, progress);
    const controller = new AbortController();
    const cancel = () => controller.abort(new Error("transfer interrupted, inspect the loader before retrying"));
    process.on("SIGINT", cancel);
    process.on("SIGTERM", cancel);
    try { return await operate(req, progress, controller.signal); }
    finally { process.off("SIGINT", cancel); process.off("SIGTERM", cancel); }
  }
  const [path, product, device, rate] = req.rest;
  switch (req.op) {
    case "help": return usage;
    case "version": return capabilities;
    case "list-ports": {
      progress.stage = "enumerate";
      return (await import("./ports.js")).listPorts();
    }
    case "inspect": {
      progress.stage = "image";
      const bytes = await readFile(path);
      return {...inspectApp(bytes), sha256: await sha256(bytes)};
    }
    case "probe": {
      const choice = Object.values(boards).find(b => b.product === product);
      if (!choice || !/^\d{1,3}$/.test(device) || !/^[0-8]$/.test(rate))
        throw new Error("expected probe PORT PRODUCT ID BAUD_INDEX");
      const id = checkId(Number(device));
      target = {product, id, endpoint: path};
      progress.stage = "open";
      const {NodeSerialTransport} = await import("./node-serial-transport.js");
      const session = new PacketSession(new NodeSerialTransport({path, baudRate: DEFAULT_BOOTLOADER_BAUD_RATE}));
      await session.open();
      try {
        progress.stage = "probe";
        const client = new BootloaderClient(session, new DynamixelClient(session, id));
        return {rate: DXL_BAUD_RATES[Number(rate)], info: await client.probeBaud(Number(rate), choice.loader)};
      } finally { await session.close(); }
    }
    default: throw new Error("unsupported command");
  }
}

function emit(result: unknown, error: {code: string; message: string} | null) {
  const {stage, evidence} = progress;
  if (json) console.log(JSON.stringify({schema: SCHEMA, version: VERSION, operation, target, stage,
    ok: !error, result, error, evidence}));
  else if (error) console.error(error.code, error.message, JSON.stringify(evidence));
  else if (typeof result === "string") console.log(result);
  else console.log(JSON.stringify(Object.keys(evidence).length ? {result, evidence} : result, null, 2));
}

try {
  emit(await main(), null);
} catch (error) {
  if (error instanceof RestoreError) {
    progress.stage = "restore";
    progress.evidence.restored = false;
    progress.evidence.restoreError = String(error.cause);
    if (error.operationError) progress.evidence.operationError = String(error.operationError);
  }
  emit(null, {code: "E_" + progress.stage.toUpperCase().replaceAll("-", "_"),
              message: error instanceof Error ? error.message : String(error)});
  process.exitCode = 1;
}
