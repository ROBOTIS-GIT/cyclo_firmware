// SPDX-License-Identifier: Apache-2.0
import type { CloseHandler, DataHandler } from "./transport.js";

export class TransportEvents {
  private readonly dataHandlers = new Set<DataHandler>();
  private readonly closeHandlers = new Set<CloseHandler>();

  onData(handler: DataHandler) {
    this.dataHandlers.add(handler);
    return () => this.dataHandlers.delete(handler);
  }
  onClose(handler: CloseHandler) {
    this.closeHandlers.add(handler);
    return () => this.closeHandlers.delete(handler);
  }
  protected receive(bytes: Uint8Array) {
    for (const handler of this.dataHandlers) handler(bytes);
  }
  protected disconnected(error: Error) {
    for (const handler of this.closeHandlers) handler(error);
  }
}
