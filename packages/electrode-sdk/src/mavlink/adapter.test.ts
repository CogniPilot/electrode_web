import { describe, expect, it } from 'vitest';
import { createInitialVehicleState } from '../state-store';
import { MavlinkVehicle, modeName } from './adapter';
import {
  Attitude, AttitudeQuaternion, GpsRawInt, Heartbeat, LocalPositionNed, Statustext, SysStatus
} from './messages';
import { encodeMessage, frameMessage, type MessageClass } from './runtime';

const deg = Math.PI / 180;
let seq = 0;
const frame = (cls: MessageClass, values: Record<string, number | number[] | string>, system = 1, component = 1) =>
  frameMessage(cls, encodeMessage(cls, values), system, component, seq++);
const arducopter = (customMode = 4, armed = true) =>
  frame(Heartbeat, { type: 2, autopilot: 3, base_mode: armed ? 0x81 : 0x01, custom_mode: customMode, system_status: 4, mavlink_version: 3 });

function vehicleWith(...frames: Uint8Array[]) {
  const vehicle = new MavlinkVehicle();
  const state = createInitialVehicleState();
  for (const bytes of [arducopter(), ...frames]) vehicle.receive(state, bytes, 1000);
  return { vehicle, state };
}

describe('MAVLink into VehicleState', () => {
  it('turns NED/FRD attitude into Electrode\'s ENU/FLU convention', () => {
    // Nose north is yaw 90 in ENU; nose east is 0. Roll right-wing-down and pitch nose-up keep their signs.
    const level = vehicleWith(frame(Attitude, { roll: 0, pitch: 0, yaw: 0 })).state.attitude!;
    expect(level.rollDeg).toBeCloseTo(0, 6);
    expect(level.pitchDeg).toBeCloseTo(0, 6);
    expect(vehicleWith(frame(Attitude, { roll: 0, pitch: 0, yaw: 0 })).state.attitude?.yawDeg).toBeCloseTo(90, 4);
    expect(vehicleWith(frame(Attitude, { roll: 0, pitch: 0, yaw: 90 * deg })).state.attitude?.yawDeg).toBeCloseTo(0, 4);
    const tilted = vehicleWith(frame(Attitude, { roll: 10 * deg, pitch: 5 * deg, yaw: 30 * deg })).state.attitude!;
    expect([tilted.rollDeg, tilted.pitchDeg, tilted.yawDeg].map((v) => Number(v.toFixed(3)))).toEqual([10, 5, 60]);
  });

  it('reads ATTITUDE_QUATERNION the same as ATTITUDE, and prefers it once sent', () => {
    const [r, p, y] = [10 * deg, 5 * deg, 30 * deg];
    const [cr, sr, cp, sp, cy, sy] = [Math.cos(r / 2), Math.sin(r / 2), Math.cos(p / 2), Math.sin(p / 2), Math.cos(y / 2), Math.sin(y / 2)];
    const q = { q1: cr * cp * cy + sr * sp * sy, q2: sr * cp * cy - cr * sp * sy, q3: cr * sp * cy + sr * cp * sy, q4: cr * cp * sy - sr * sp * cy };
    const { state } = vehicleWith(frame(AttitudeQuaternion, q), frame(Attitude, { roll: 0, pitch: 0, yaw: 0 }));
    expect([state.attitude!.rollDeg, state.attitude!.pitchDeg, state.attitude!.yawDeg].map((v) => Number(v.toFixed(3)))).toEqual([10, 5, 60]);
  });

  it('puts LOCAL_POSITION_NED in east, north, up', () => {
    const { state } = vehicleWith(frame(LocalPositionNed, { x: 1, y: 2, z: -3, vx: 0.5, vy: -0.25, vz: -1 }));
    expect(state.pose).toMatchObject({ xM: 2, yM: 1, altM: 3, zM: -3 });
    expect(state.velocity).toMatchObject({ northMps: 0.5, eastMps: -0.25, downMps: -1 });
  });

  it('names modes per autopilot and reads armed', () => {
    expect(vehicleWith().state.mode).toMatchObject({ name: 'GUIDED', armed: true });
    expect(modeName(12, (4 << 16) | (2 << 24))).toBe('TAKEOFF');
    expect(modeName(12, 3 << 16)).toBe('POSCTL');
    expect(modeName(3, 99)).toBe('MODE 99');
  });

  it('follows the first autopilot and ignores other systems', () => {
    const vehicle = new MavlinkVehicle();
    const state = createInitialVehicleState();
    // A ground station's heartbeat (autopilot invalid) does not choose the vehicle; data before the vehicle is ignored.
    vehicle.receive(state, frame(Heartbeat, { type: 6, autopilot: 8, mavlink_version: 3 }, 255, 190), 1);
    vehicle.receive(state, frame(LocalPositionNed, { x: 9 }, 1), 2);
    expect([vehicle.system, state.pose, state.connected]).toEqual([null, null, false]);
    vehicle.receive(state, arducopter(), 3);
    vehicle.receive(state, frame(LocalPositionNed, { x: 7 }, 2), 4);
    expect([vehicle.system, state.pose]).toEqual([1, null]);
  });

  it('reads battery, GNSS and status text', () => {
    const { state } = vehicleWith(
      frame(SysStatus, { voltage_battery: 15200, current_battery: 1234, battery_remaining: 76 }),
      frame(GpsRawInt, { fix_type: 3, lat: 473977420, lon: 85455940, alt: 488000, eph: 121, vel: 250, cog: 9000, satellites_visible: 10, h_acc: 800 }),
      frame(Statustext, { severity: 4, text: 'PreArm: Battery low' })
    );
    expect(state.battery).toEqual({ voltageV: 15.2, currentA: 12.34, remainingPct: 76 });
    expect(state.gnss).toMatchObject({ fixTypeName: '3d_fix', positionValid: true, lat: 47.397742, altMslM: 488, hdop: 1.21, groundSpeedMps: 2.5, courseOverGroundDeg: 90, satellitesUsed: 10, horizontalAccuracyM: 0.8 });
    expect(state.events[0]).toMatchObject({ severity: 'warning', code: 'statustext', message: 'PreArm: Battery low' });
  });
});
