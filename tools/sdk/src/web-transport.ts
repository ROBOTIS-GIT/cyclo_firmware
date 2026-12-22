// SPDX-License-Identifier: Apache-2.0
import { TransportClosureError, type ByteTransport } from "./transport.js";
import { TransportEvents } from "./transport-events.js";

/** Take an already selected port. Importing the SDK never asks for browser permissions. */
export interface WebSerialPort {
  open(options: {baudRate: number}): Promise<void>;
  close(): Promise<void>;
  readonly readable: ReadableStream<Uint8Array> | null;
  readonly writable: WritableStream<Uint8Array> | null;
}

export class WebSerialTransport extends TransportEvents implements ByteTransport {
  private reader?: ReadableStreamDefaultReader<Uint8Array>;
  private writer?: WritableStreamDefaultWriter<Uint8Array>;
  private pump?: Promise<void>;
  private owned = false;
  get isOpen() { return !!this.reader && !!this.writer; }

  constructor(readonly port: WebSerialPort, private baudRate: number) { super(); }

  async open() {
    if (this.owned) throw new Error("serial port already owned");
    this.owned = true;
    try { await this.port.open({baudRate: this.baudRate}); }
    catch (e) { this.owned = false; throw e; }
    try {
      if (!this.port.readable || !this.port.writable) throw new Error("serial streams unavailable");
      this.writer = this.port.writable.getWriter();
      this.reader = this.port.readable.getReader();
      this.pump = this.listen(this.reader);
    } catch (e) {
      await this.close();
      throw e;
    }
  }

  private async listen(reader: ReadableStreamDefaultReader<Uint8Array>) {
    try {
      while (reader === this.reader) {
        const {value, done} = await reader.read();
        if (done) throw new Error("serial port disconnected");
        if (reader === this.reader) this.receive(value);
      }
    } catch (error) {
      if (this.reader === reader) {
        this.reader = undefined;
        this.disconnected(error instanceof Error ? error : new Error(String(error)));
      }
    } finally {
      reader.releaseLock();
    }
  }

  async write(data: Uint8Array) {
    if (!this.writer || !this.reader) throw new Error("serial port closed");
    await this.writer.write(data);
  }

  async close() {
    if (!this.owned) return;
    const reader = this.reader;
    this.reader = undefined;
    await reader?.cancel().catch(() => {});
    await this.pump;
    this.writer?.releaseLock();
    this.writer = undefined;
    try { await this.port.close(); }
    catch (err) { throw new TransportClosureError("serial closure unconfirmed", {cause: err}); }
    this.owned = false;
  }
}

/** A bridge sends and receives binary frames containing raw serial bytes. */
export class WebSocketTransport extends TransportEvents implements ByteTransport {
  private socket?: WebSocket;
  get isOpen() { return this.socket?.readyState === 1; }
  constructor(readonly url: string, private timeoutMs = 3000) { super(); }

  async open() {
    if (this.socket) throw new Error("WebSocket already owned");
    const socket = this.socket = new WebSocket(this.url);
    socket.binaryType = "arraybuffer";
    try {
      await new Promise<void>((resolve, reject) => {
        const timer = setTimeout(() => reject(new Error("WebSocket connect timeout")), this.timeoutMs);
        const fail = (error: Error) => {
          clearTimeout(timer);
          reject(error);
          if (this.socket === socket) {
            this.disconnected(error);
            void this.close();
          }
        };
        socket.onopen = () => { clearTimeout(timer); resolve(); };
        socket.onmessage = ({data}) => {
          if (socket !== this.socket) return;
          if (!(data instanceof ArrayBuffer)) return fail(new Error("expected binary WebSocket frame"));
          this.receive(new Uint8Array(data));
        };
        socket.onclose = () => fail(new Error("WebSocket closed"));
        socket.onerror = () => fail(new Error("WebSocket error"));
      });
    } catch (error) {
      await this.close();
      throw error;
    }
  }

  async write(data: Uint8Array) {
    if (!this.socket || !this.isOpen) throw new Error("WebSocket closed");
    this.socket.send(Uint8Array.from(data));
  }

  async close() {
    const socket = this.socket;
    this.socket = undefined;
    socket?.close();
  }
}
