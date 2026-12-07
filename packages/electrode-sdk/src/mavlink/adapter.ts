// MAVLink into Electrode's VehicleState: a third source beside Synapse and replay. MAVLink's frames are north, east,
// down (world) and forward, right, down (body); Electrode's are east, north, up and forward, left, up. Every
// conversion between them is in this file.
import { appendEvent, quaternionToEuler } from '../state-store';
import type { Attitude, Severity, VehicleState } from '../types';
import {
  Attitude as AttitudeMessage,
  AttitudeQuaternion,
  BatteryStatus,
  CommandAck,
  GlobalPositionInt,
  GpsRawInt,
  Heartbeat,
  LocalPositionNed,
  MESSAGES_BY_ID,
  RcChannels,
  ServoOutputRaw,
  Statustext,
  SysStatus
} from './messages';
import { decodeMessage, MavlinkParser, type MavlinkFrame } from './runtime';

/** MAV_AUTOPILOT values with a mode table here, and the one that marks a non-autopilot sender. */
const AUTOPILOT_ARDUPILOT = 3;
const AUTOPILOT_PX4 = 12;
const AUTOPILOT_INVALID = 8;
const MODE_FLAG_SAFETY_ARMED = 128;

const ARDUCOPTER_MODES: Record<number, string> = {
  0: 'STABILIZE', 1: 'ACRO', 2: 'ALT_HOLD', 3: 'AUTO', 4: 'GUIDED', 5: 'LOITER', 6: 'RTL', 7: 'CIRCLE', 9: 'LAND',
  11: 'DRIFT', 13: 'SPORT', 14: 'FLIP', 15: 'AUTOTUNE', 16: 'POSHOLD', 17: 'BRAKE', 18: 'THROW', 19: 'AVOID_ADSB',
  20: 'GUIDED_NOGPS', 21: 'SMART_RTL', 22: 'FLOWHOLD', 23: 'FOLLOW', 24: 'ZIGZAG', 25: 'SYSTEMID', 26: 'AUTOROTATE',
  27: 'AUTO_RTL'
};
// PX4's custom mode: main mode in bits 16-23, sub mode (of AUTO) in bits 24-31.
const PX4_MAIN_MODES: Record<number, string> = {
  1: 'MANUAL', 2: 'ALTCTL', 3: 'POSCTL', 5: 'ACRO', 6: 'OFFBOARD', 7: 'STABILIZED', 8: 'RATTITUDE'
};
const PX4_AUTO_MODES: Record<number, string> = {
  1: 'READY', 2: 'TAKEOFF', 3: 'HOLD', 4: 'MISSION', 5: 'RTL', 6: 'LAND', 8: 'FOLLOW_TARGET', 9: 'PRECLAND'
};

/** The mode name for a HEARTBEAT's custom mode, by autopilot. */
export function modeName(autopilot: number, customMode: number): string {
  if (autopilot === AUTOPILOT_ARDUPILOT) return ARDUCOPTER_MODES[customMode] ?? `MODE ${customMode}`;
  if (autopilot === AUTOPILOT_PX4) {
    const main = (customMode >> 16) & 0xff;
    const sub = (customMode >>> 24) & 0xff;
    if (main === 4) return PX4_AUTO_MODES[sub] ?? 'AUTO';
    return PX4_MAIN_MODES[main] ?? `MODE ${main}`;
  }
  return `MODE ${customMode}`;
}

const FIX_TYPE_NAMES = ['no_gps', 'no_fix', '2d_fix', '3d_fix', 'dgps', 'rtk_float', 'rtk_fixed', 'static', 'ppp'];

type Quaternion = [number, number, number, number]; // w, x, y, z

function multiply([aw, ax, ay, az]: Quaternion, [bw, bx, by, bz]: Quaternion): Quaternion {
  return [
    aw * bw - ax * bx - ay * by - az * bz,
    aw * bx + ax * bw + ay * bz - az * by,
    aw * by - ax * bz + ay * bw + az * bx,
    aw * bz + ax * by - ay * bx + az * bw
  ];
}

// ENU from NED: swap north and east, negate down (a half turn about the axis between east and north).
const ENU_FROM_NED: Quaternion = [0, Math.SQRT1_2, Math.SQRT1_2, 0];
// FRD from FLU: a half turn about forward.
const FRD_FROM_FLU: Quaternion = [0, 1, 0, 0];

/** A body-FRD-to-NED attitude quaternion as Electrode's attitude (body FLU to ENU, Euler in its UI convention). */
export function attitudeFromNedFrd(q: Quaternion): Attitude | null {
  const [w, x, y, z] = multiply(multiply(ENU_FROM_NED, q), FRD_FROM_FLU);
  return quaternionToEuler({ w, x, y, z });
}

/** The quaternion of MAVLink's ZYX Euler angles (radians, NED/FRD). */
export function quaternionFromEuler(roll: number, pitch: number, yaw: number): Quaternion {
  const [cr, sr] = [Math.cos(roll / 2), Math.sin(roll / 2)];
  const [cp, sp] = [Math.cos(pitch / 2), Math.sin(pitch / 2)];
  const [cy, sy] = [Math.cos(yaw / 2), Math.sin(yaw / 2)];
  return [cr * cp * cy + sr * sp * sy, sr * cp * cy - cr * sp * sy, cr * sp * cy + sr * cp * sy, cr * cp * sy - sr * sp * cy];
}

function severity(mavSeverity: number): Severity {
  if (mavSeverity <= 3) return 'error';
  if (mavSeverity === 4) return 'warning';
  return 'info';
}

/**
 * One MAVLink vehicle: a parser for its byte stream, and the system it follows. The vehicle is the first system
 * whose HEARTBEAT comes from an autopilot; other systems (ground stations, the page itself) are ignored, and so is
 * everything that arrives before that heartbeat.
 */
export class MavlinkVehicle {
  public system: number | null = null;
  public autopilot: number | null = null;
  public readonly parser = new MavlinkParser(MESSAGES_BY_ID);
  private quaternionSeen = false;

  /** Feed received bytes; returns `state` with every whole frame applied. */
  receive(state: VehicleState, bytes: Uint8Array, nowMs = Date.now()): VehicleState {
    for (const frame of this.parser.push(bytes)) this.apply(state, frame, nowMs);
    return state;
  }

  apply(state: VehicleState, frame: MavlinkFrame, nowMs = Date.now()): VehicleState {
    const cls = MESSAGES_BY_ID.get(frame.msgid);
    if (!cls) return state;
    if (frame.msgid === 0 && this.system === null) {
      const heartbeat = decodeMessage(Heartbeat, frame.payload);
      if (heartbeat.autopilot === AUTOPILOT_INVALID) return state;
      this.system = frame.system;
      this.autopilot = heartbeat.autopilot;
    }
    if (frame.system !== this.system) return state;
    const message = decodeMessage(cls, frame.payload);
    state.connected = true;
    state.lastUpdateMs = nowMs;

    if (message instanceof Heartbeat) {
      if (message.autopilot === AUTOPILOT_INVALID) return state;
      state.mode = {
        ...state.mode,
        name: modeName(message.autopilot, message.custom_mode),
        armed: (message.base_mode & MODE_FLAG_SAFETY_ARMED) !== 0
      };
    } else if (message instanceof AttitudeQuaternion) {
      this.quaternionSeen = true;
      state.attitude = attitudeFromNedFrd([message.q1, message.q2, message.q3, message.q4]);
    } else if (message instanceof AttitudeMessage) {
      // ATTITUDE_QUATERNION is the same attitude without the Euler singularity; prefer it once a vehicle sends it.
      if (!this.quaternionSeen) state.attitude = attitudeFromNedFrd(quaternionFromEuler(message.roll, message.pitch, message.yaw));
    } else if (message instanceof LocalPositionNed) {
      const altM = -message.z;
      state.pose = { lat: state.pose?.lat ?? 0, lon: state.pose?.lon ?? 0, altM, xM: message.y, yM: message.x, zM: message.z };
      state.velocity = {
        northMps: message.vx, eastMps: message.vy, downMps: message.vz, groundSpeedMps: Math.hypot(message.vx, message.vy)
      };
    } else if (message instanceof GlobalPositionInt) {
      const pose = state.pose;
      state.pose = {
        lat: message.lat / 1e7,
        lon: message.lon / 1e7,
        altM: pose ? pose.altM : message.relative_alt / 1000,
        xM: pose?.xM ?? 0,
        yM: pose?.yM ?? 0,
        zM: pose ? pose.zM : -message.relative_alt / 1000
      };
    } else if (message instanceof GpsRawInt) {
      const fix = message.fix_type;
      const valid = fix >= 3;
      state.gnss = {
        fixType: fix,
        fixTypeName: FIX_TYPE_NAMES[fix] ?? 'unknown',
        positionValid: valid,
        lat: valid ? message.lat / 1e7 : null,
        lon: valid ? message.lon / 1e7 : null,
        altMslM: valid ? message.alt / 1000 : null,
        horizontalAccuracyM: message.h_acc > 0 ? message.h_acc / 1000 : null,
        verticalAccuracyM: message.v_acc > 0 ? message.v_acc / 1000 : null,
        groundSpeedMps: message.vel === 0xffff ? 0 : message.vel / 100,
        courseOverGroundDeg: message.cog === 0xffff ? null : message.cog / 100,
        // GPS_RAW_INT has one count, of the satellites the fix uses (its name says visible).
        satellitesUsed: message.satellites_visible === 255 ? 0 : message.satellites_visible,
        satellitesVisible: null,
        hdop: message.eph === 0xffff ? null : message.eph / 100,
        updatedAtMs: nowMs
      };
    } else if (message instanceof SysStatus) {
      state.battery = {
        voltageV: message.voltage_battery === 0xffff ? state.battery?.voltageV ?? 0 : message.voltage_battery / 1000,
        currentA: message.current_battery === -1 ? state.battery?.currentA ?? 0 : message.current_battery / 100,
        remainingPct: message.battery_remaining === -1 ? state.battery?.remainingPct ?? 0 : message.battery_remaining
      };
    } else if (message instanceof BatteryStatus) {
      if (message.battery_remaining !== -1 && state.battery) state.battery = { ...state.battery, remainingPct: message.battery_remaining };
    } else if (message instanceof RcChannels) {
      const count = Math.min(message.chancount, 18);
      const channels = Array.from({ length: count }, (_, k) => (message as unknown as Record<string, number>)[`chan${k + 1}_raw`]);
      state.radioControl = channels.length > 0 ? channels : null;
    } else if (message instanceof ServoOutputRaw) {
      const outputs = Array.from({ length: 16 }, (_, k) => (message as unknown as Record<string, number>)[`servo${k + 1}_raw`]);
      const last = outputs.reduce((end, value, k) => (value > 0 ? k + 1 : end), 0);
      state.motors = last > 0 ? outputs.slice(0, last) : null;
    } else if (message instanceof Statustext) {
      appendEvent(state, { severity: severity(message.severity), code: 'statustext', message: message.text, timestampMs: nowMs });
    } else if (message instanceof CommandAck) {
      const accepted = message.result === 0;
      appendEvent(state, {
        severity: accepted ? 'info' : 'warning',
        code: 'command_ack',
        message: `Command ${message.command} ${accepted ? 'accepted' : `refused (result ${message.result})`}`,
        timestampMs: nowMs
      });
    }
    return state;
  }
}
