// SPDX-License-Identifier: Apache-2.0
import { readdir, readFile, realpath, stat } from "node:fs/promises";
import { dirname } from "node:path";
import { NodeSerialTransport, type NodeSerialPortInfo } from "./node-serial-transport.js";

type Port = NodeSerialPortInfo & { interfaceNumber?: string };
async function attr(path: string) {
  try { return (await readFile(path, "utf8")).trim(); }
  catch { return undefined; }
}

// The isolated device image has no udev daemon. Expose only mapped tty nodes.
export async function listPorts(): Promise<Port[]> {
  if (process.platform !== "linux") return NodeSerialTransport.listPorts();
  const result: Port[] = [];
  for (const name of (await readdir("/dev")).sort()) {
    if (!/^tty(?:ACM|USB)\d+$/.test(name)) continue;
    const path = "/dev/" + name;
    try {
      if (!(await stat(path)).isCharacterDevice()) continue;
      let dir = await realpath("/sys/class/tty/" + name + "/device");
      const port: Port = {path};
      while (dir.startsWith("/sys/")) {
        port.interfaceNumber ??= await attr(dir + "/bInterfaceNumber");
        port.vendorId = await attr(dir + "/idVendor");
        if (port.vendorId) {
          port.productId = await attr(dir + "/idProduct");
          port.serialNumber = await attr(dir + "/serial");
          port.manufacturer = await attr(dir + "/manufacturer");
          break;
        }
        dir = dirname(dir);
      }
      result.push(port);
    } catch (e) {
      if ((e as NodeJS.ErrnoException).code !== "ENOENT") throw e;
    }
  }
  return result;
}

export function matchPort(ports: Port[], serial: string, h5Mode?: "app" | "loader") {
  if (!serial) throw new Error("missing USB serial");
  const matches = ports.filter(p => p.serialNumber === serial && (!h5Mode ||
    (p.vendorId?.toLowerCase() === "fff1" && p.interfaceNumber === "00" &&
      p.productId?.toLowerCase() === (h5Mode === "app" ? "ff4a" : "ff48"))));
  if (matches.length > 1) throw new Error("ambiguous serial endpoint");
  return matches[0]?.path;
}
