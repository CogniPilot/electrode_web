import { parseKey } from '@cognipilot/synapse-fbs/topic_catalog';
import { Builder, ByteBuffer } from 'flatbuffers';

import { TrajectorySetRequest } from './generated/synapse/cmd/trajectory-set-request.js';
import { AttitudeEstimateData } from './generated/synapse/topic/attitude-estimate-data.js';
import { AttitudeEstimateFlags } from './generated/synapse/topic/attitude-estimate-flags.js';
import { LocalPositionCommandData } from './generated/synapse/topic/local-position-command-data.js';
import { LocalPositionCommandMask } from './generated/synapse/topic/local-position-command-mask.js';
import { MissionProgressData } from './generated/synapse/topic/mission-progress-data.js';
import { TrajectoryDegree } from './generated/synapse/topic/trajectory-degree.js';
import { TrajectorySegmentData, TrajectorySegmentDataT } from './generated/synapse/topic/trajectory-segment-data.js';
import { TrajectoryType } from './generated/synapse/topic/trajectory-type.js';
import { VehicleHealthData } from './generated/synapse/topic/vehicle-health-data.js';
import { VehicleHealthFlags } from './generated/synapse/topic/vehicle-health-flags.js';
import { LocalFrame } from './generated/synapse/types/local-frame.js';
import { MissionState } from './generated/synapse/types/mission-state.js';
import { Vec3fT } from './generated/synapse/types/vec3f.js';
import { encodeMocapFrame } from './mocap-encode';
import { decode, expectedTopicEncoding } from './synapse-decode';
import type { GcsFrame, MessageHeader } from './types';

export type OceanEnu = [number, number, number];
export type OceanRdd2Command = 'upload' | 'start' | 'hold' | 'land-island';
export type OceanRdd2MissionState = 'idle' | 'active' | 'paused' | 'complete';

export interface OceanRdd2Telemetry {
  type: 'telemetry';
  time: number;
  position: OceanEnu;
  velocity: OceanEnu;
  attitude: OceanEnu;
  armed: boolean;
  mission: { state: OceanRdd2MissionState; sequence: number; waypoints: OceanEnu[] };
}

const zero: OceanEnu = [0, 0, 0];
const missionStates: Record<OceanRdd2MissionState, MissionState> = {
  idle: MissionState.Idle,
  active: MissionState.Active,
  paused: MissionState.Paused,
  complete: MissionState.Complete
};
const ignoreDerivatives =
  LocalPositionCommandMask.IgnoreVelocityX |
  LocalPositionCommandMask.IgnoreVelocityY |
  LocalPositionCommandMask.IgnoreVelocityZ |
  LocalPositionCommandMask.IgnoreAccelerationX |
  LocalPositionCommandMask.IgnoreAccelerationY |
  LocalPositionCommandMask.IgnoreAccelerationZ |
  LocalPositionCommandMask.IgnoreYawRate;

export function isOceanEnu(value: unknown): value is OceanEnu {
  return Array.isArray(value) && value.length === 3 &&
    [value[0], value[1], value[2]].every((component) =>
      typeof component === 'number' && Number.isFinite(component));
}

function bezierSegment(
  from: OceanEnu, to: OceanEnu, id: number, version: number, index: number, timestamp: bigint
): TrajectorySegmentDataT {
  const between = (u: number) => new Vec3fT(
    from[0] + u * (to[0] - from[0]),
    from[1] + u * (to[1] - from[1]),
    from[2] + u * (to[2] - from[2])
  );
  const segment = new TrajectorySegmentDataT();
  segment.timestampUs = timestamp;
  segment.trajectoryId = id;
  segment.planVersion = version;
  segment.segmentSeq = index;
  segment.p0EnuM = between(0);
  segment.p1EnuM = between(1 / 3);
  segment.p2EnuM = between(2 / 3);
  segment.p3EnuM = between(1);
  segment.trajectoryType = TrajectoryType.Bezier;
  segment.degree = TrajectoryDegree.Cubic;
  segment.frame = LocalFrame.LocalEnu;
  return segment;
}

/** Encode one complete local route and recover its canonical float32 waypoint tuples. */
export function oceanWaypointPacket(waypoints: OceanEnu[], id: number): OceanEnu[] {
  if (waypoints.length === 0 || waypoints.length > 7 || !Array.from(waypoints).every(isOceanEnu)) {
    throw new Error('Enter one to seven finite east, north, up waypoints.');
  }
  const builder = new Builder(2048);
  const count = Math.max(1, waypoints.length - 1);
  TrajectorySetRequest.startSegmentsVector(builder, count);
  for (let i = count - 1; i >= 0; i--) {
    bezierSegment(waypoints[i], waypoints[i + 1] ?? waypoints[i], id, 1, i, 0n).pack(builder);
  }
  const segments = builder.endVector();
  builder.finish(TrajectorySetRequest.createTrajectorySetRequest(builder, id, 0, 1, 0, count, 0, 0, segments));
  const request = TrajectorySetRequest.getRootAsTrajectorySetRequest(new ByteBuffer(builder.asUint8Array()));
  if (request.trajectoryId() !== id || request.segmentsLength() !== count || request.total() !== count) {
    throw new Error('Could not encode the Synapse trajectory.');
  }
  const verified: OceanEnu[] = [];
  for (let i = 0; i < count; i++) {
    const segment = request.segments(i);
    const first = segment?.p0EnuM();
    const last = segment?.p3EnuM();
    if (!first || !last || segment?.segmentSeq() !== i || segment.frame() !== LocalFrame.LocalEnu) {
      throw new Error('Invalid local Synapse trajectory segment.');
    }
    if (!i) verified.push([first.x(), first.y(), first.z()]);
    if (waypoints.length > 1) verified.push([last.x(), last.y(), last.z()]);
  }
  if (!verified.every(isOceanEnu)) throw new Error('Waypoint exceeds the Synapse coordinate range.');
  return verified;
}

function orientation([roll, pitch, yaw]: OceanEnu) {
  const c = Math.cos(roll / 2), s = Math.sin(roll / 2);
  const p = Math.cos(pitch / 2), q = Math.sin(pitch / 2);
  const y = Math.cos(yaw / 2), z = Math.sin(yaw / 2);
  return { w: c * p * y + s * q * z, x: s * p * y - c * q * z,
    y: c * q * y + s * p * z, z: c * p * z - s * q * y };
}

function struct(size: number, write: (builder: Builder) => number): Uint8Array {
  const builder = new Builder(size);
  const offset = write(builder);
  return builder.dataBuffer().bytes().slice(-offset);
}

export function oceanTelemetryFrames(
  telemetry: OceanRdd2Telemetry, header: MessageHeader, missionId: number, publishWaypoints: boolean
): GcsFrame[] {
  const frames: GcsFrame[] = [];
  const timestamp = BigInt(Math.round(telemetry.time * 1e6));
  const [x, y, z] = telemetry.position;
  const attitude = orientation(telemetry.attitude);
  const { waypoints, state, sequence } = telemetry.mission;
  function packet(topic: string, bytes: Uint8Array) {
    const schema = parseKey(topic)?.topic;
    const decoded = decode(topic, bytes, schema ? expectedTopicEncoding(schema) : undefined);
    if (decoded.decoded) {
      frames.push({ kind: 'telemetry', topic, header: { ...header, messageType: decoded.schema }, payload: decoded.payload });
    }
  }
  packet('synapse/mocap/frame', encodeMocapFrame({ position: { x, y, z }, attitude }, {
    bodyId: 1, timestampUs: Number(timestamp), frameNumber: header.sequence
  }));
  packet('att', struct(AttitudeEstimateData.sizeOf(), (builder) =>
    AttitudeEstimateData.createAttitudeEstimateData(builder, timestamp,
      attitude.w, attitude.x, attitude.y, attitude.z, ...zero, AttitudeEstimateFlags.AttitudeValid)));
  packet('health', struct(VehicleHealthData.sizeOf(), (builder) =>
    VehicleHealthData.createVehicleHealthData(builder, timestamp, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
      -1, 2, Number(state === 'active'), 0, 100, telemetry.armed ? VehicleHealthFlags.Armed : 0)));
  packet('mission', struct(MissionProgressData.sizeOf(), (builder) =>
    MissionProgressData.createMissionProgressData(builder, timestamp, missionId, 0, 0,
      sequence, waypoints.length, missionStates[state], 0)));
  const target = waypoints[sequence];
  if (target) {
    packet('pos_sp', struct(LocalPositionCommandData.sizeOf(), (builder) =>
      LocalPositionCommandData.createLocalPositionCommandData(builder, timestamp, ...target, ...zero,
        ...zero, telemetry.attitude[2], 0, ignoreDerivatives, LocalFrame.LocalEnu)));
  }
  if (publishWaypoints) {
    for (const [i, point] of waypoints.entries()) {
      packet('traj', struct(TrajectorySegmentData.sizeOf(), (builder) =>
        bezierSegment(point, waypoints[i + 1] ?? point, missionId, 1, i, timestamp).pack(builder)));
    }
  }
  const [eastMps, northMps, upMps] = telemetry.velocity;
  frames.push({
    kind: 'telemetry', topic: `vehicle/${header.vehicleId}/state/velocity`,
    header: { ...header, messageType: 'Velocity' },
    payload: { eastMps, northMps, downMps: -upMps, groundSpeedMps: Math.hypot(eastMps, northMps) }
  });
  return frames;
}
