// SPDX-License-Identifier: Apache-2.0
import { createSocket, type Socket as Datagram } from "node:dgram";
import { isIPv4, Socket } from "node:net";
import type { ByteTransport } from "./transport.js";
import { TransportEvents } from "./transport-events.js";

export interface NetworkEndpoint { protocol: "tcp" | "udp"; host: string; port: number }

// A connected UDP socket rejects replies from other hosts and source ports.
// PacketSession reassembles partial replies for both transports.
export class NodeNetworkTransport extends TransportEvents implements ByteTransport {
  readonly label: string;
  private socket?: Socket | Datagram;
  private connected = false;

  constructor(readonly endpoint: NetworkEndpoint, private timeoutMs = 3000) {
    super();
    const {protocol, host, port} = endpoint;
    if (!["tcp", "udp"].includes(protocol) || !isIPv4(host) || !Number.isInteger(port) ||
        port < 1 || port > 65535 || Number(host.split(".")[0]) >= 224 || host.startsWith("0."))
      throw new Error("expected unicast IPv4 address and port");
    this.label = protocol + "://" + host + ":" + port;
  }
  get isOpen() { return this.connected; }

  async open() {
    if (this.socket) throw new Error("network session already open");
    const {protocol, host, port} = this.endpoint;
    const socket = this.socket = protocol === "udp" ? createSocket("udp4") : new Socket().setNoDelay(true);
    const fail = (error: Error) => {
      if (this.socket !== socket) return;
      this.disconnected(error);
      void this.close();
    };
    const receive = (bytes: Buffer) => {
      if (this.socket === socket) this.receive(bytes);
    };
    try {
      await new Promise<void>((resolve, reject) => {
        const timer = setTimeout(() => reject(new Error("network connect timeout")), this.timeoutMs);
        const finish = (err?: Error) => {
          clearTimeout(timer);
          if (err) { reject(err); fail(err); }
          else { this.connected = true; resolve(); }
        };
        socket.on("error", finish);
        socket.once("close", () => finish(new Error("network socket closed")));
        if (socket instanceof Socket) {
          socket.on("data", receive);
          socket.connect(port, host, finish);
        } else {
          socket.on("message", receive);
          socket.connect(port, host, finish);
        }
      });
    } catch (error) {
      await this.close();
      throw error;
    }
  }

  async close() {
    const socket = this.socket;
    this.socket = undefined;
    this.connected = false;
    if (socket instanceof Socket) socket.destroy();
    else if (socket) {
      try { socket.close(); } catch { /* Already disconnected. */ }
    }
  }

  async write(bytes: Uint8Array) {
    const socket = this.socket;
    if (!socket || !this.connected) throw new Error("network socket closed");
    await new Promise<void>((resolve, reject) => {
      const timer = setTimeout(() => {
        reject(new Error("network write timeout"));
        void this.close();
      }, this.timeoutMs);
      const done = (err?: Error | null) => {
        clearTimeout(timer);
        if (err) reject(err);
        else resolve();
      };
      if (socket instanceof Socket) socket.write(bytes, done);
      else socket.send(bytes, done);
    });
  }
}
