// The autopilot's shell over MAVLink SERIAL_CONTROL, as QGroundControl's MAVLink console uses it: PX4 serves its
// shell this way (and a Zephyr shell backend can too). Input goes out in 70-byte chunks to the SHELL device with
// RESPOND and EXCLUSIVE set; the vehicle answers with REPLY messages carrying output; an empty message polls for
// more; flags 0 hands the shell back.
import { SerialControl } from './messages';
import { decodeMessage, type MavlinkFrame, type MessageClass } from './runtime';

export const SERIAL_CONTROL_DEV_SHELL = 10;
export const SERIAL_CONTROL_FLAG_REPLY = 1;
export const SERIAL_CONTROL_FLAG_RESPOND = 2;
export const SERIAL_CONTROL_FLAG_EXCLUSIVE = 4;
const CHUNK = 70;
const SERIAL_CONTROL_ID = new SerialControl()._message_id;

export type SendMessage = (cls: MessageClass, values: Record<string, number | number[] | string>) => void;

export class MavlinkConsole {
  /** Everything the shell has printed, as received. */
  public output = '';
  private readonly decoder = new TextDecoder();

  constructor(private readonly send: SendMessage) {}

  /** Send `text` (a command line ends in '\n') to the shell; an empty string polls for output. */
  write(text: string): void {
    const bytes = new TextEncoder().encode(text);
    for (let start = 0; start === 0 || start < bytes.length; start += CHUNK) {
      const chunk = bytes.subarray(start, start + CHUNK);
      this.send(SerialControl, {
        device: SERIAL_CONTROL_DEV_SHELL,
        flags: SERIAL_CONTROL_FLAG_RESPOND | SERIAL_CONTROL_FLAG_EXCLUSIVE,
        timeout: 0,
        baudrate: 0,
        count: chunk.length,
        data: Array.from(chunk)
      });
    }
  }

  poll(): void {
    this.write('');
  }

  /** Release the shell (no RESPOND, no EXCLUSIVE). */
  close(): void {
    this.send(SerialControl, { device: SERIAL_CONTROL_DEV_SHELL, flags: 0, timeout: 0, baudrate: 0, count: 0, data: [] });
  }

  /** Take a received frame; returns the shell output it carried ('' for anything else). */
  receive(frame: MavlinkFrame): string {
    if (frame.msgid !== SERIAL_CONTROL_ID) return '';
    const message = decodeMessage(SerialControl, frame.payload);
    if (message.device !== SERIAL_CONTROL_DEV_SHELL || !(message.flags & SERIAL_CONTROL_FLAG_REPLY)) return '';
    const data = (message as unknown as { data: number[] }).data.slice(0, Math.min(message.count, CHUNK));
    const text = this.decoder.decode(Uint8Array.from(data), { stream: true });
    this.output += text;
    return text;
  }
}
