// A MAVLink ground-station session: one parse of the vehicle's byte stream feeds both its VehicleState and the shell
// console, and everything sent goes out framed as this ground station. The default system id is 254 because the
// SITL page is itself a ground station at 255 on the same vehicle.
import type { VehicleState } from '../types';
import { MavlinkVehicle } from './adapter';
import { MavlinkConsole, READ_ONLY } from './console';
import { Heartbeat } from './messages';
import { encodeMessage, frameMessage, type MessageClass } from './runtime';

export const GCS_SYSTEM_ID = 254;
export const GCS_COMPONENT_ID = 190;

export class MavlinkSession {
  readonly vehicle = new MavlinkVehicle();
  readonly console: MavlinkConsole;
  private seq = 0;

  constructor(
    private readonly write: (bytes: Uint8Array) => void,
    readonly system = GCS_SYSTEM_ID,
    readonly component = GCS_COMPONENT_ID,
    /** Whether anything may be sent to the vehicle: only on a trusted-local link (isTrustedLocalAddress). */
    readonly writable = false
  ) {
    this.console = new MavlinkConsole((cls, values) => this.send(cls, values), writable);
  }

  /** Send a message to the vehicle; refused, with nothing sent, on a read-only link. */
  send(cls: MessageClass, values: Record<string, number | number[] | string>): void {
    if (!this.writable) throw new Error(READ_ONLY);
    this.write(frameMessage(cls, encodeMessage(cls, values), this.system, this.component, this.seq++));
  }

  /** A ground station's HEARTBEAT: type GCS, autopilot invalid. Send about once a second. */
  heartbeat(): void {
    this.send(Heartbeat, { type: 6, autopilot: 8, base_mode: 0, custom_mode: 0, system_status: 4, mavlink_version: 3 });
  }

  /** Apply received bytes to `state`; returns the shell output they carried. */
  receive(state: VehicleState, bytes: Uint8Array, nowMs = Date.now()): string {
    let output = '';
    for (const frame of this.vehicle.parser.push(bytes)) {
      this.vehicle.apply(state, frame, nowMs);
      if (frame.system === this.vehicle.system) output += this.console.receive(frame);
    }
    return output;
  }
}
