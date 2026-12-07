// The MAVLink messages electrode reads and sends: the generated classes (src/generated/mavlink, MIT), by message id.
import type { MessageClass } from './runtime';
import { AttitudeQuaternion } from '../generated/mavlink/messages/attitude-quaternion';
import { Attitude } from '../generated/mavlink/messages/attitude';
import { BatteryStatus } from '../generated/mavlink/messages/battery-status';
import { CommandAck } from '../generated/mavlink/messages/command-ack';
import { CommandLong } from '../generated/mavlink/messages/command-long';
import { ExtendedSysState } from '../generated/mavlink/messages/extended-sys-state';
import { GlobalPositionInt } from '../generated/mavlink/messages/global-position-int';
import { GpsRawInt } from '../generated/mavlink/messages/gps-raw-int';
import { Heartbeat } from '../generated/mavlink/messages/heartbeat';
import { LocalPositionNed } from '../generated/mavlink/messages/local-position-ned';
import { RcChannels } from '../generated/mavlink/messages/rc-channels';
import { SerialControl } from '../generated/mavlink/messages/serial-control';
import { ServoOutputRaw } from '../generated/mavlink/messages/servo-output-raw';
import { Statustext } from '../generated/mavlink/messages/statustext';
import { SysStatus } from '../generated/mavlink/messages/sys-status';

export {
  AttitudeQuaternion,
  Attitude,
  BatteryStatus,
  CommandAck,
  CommandLong,
  ExtendedSysState,
  GlobalPositionInt,
  GpsRawInt,
  Heartbeat,
  LocalPositionNed,
  RcChannels,
  SerialControl,
  ServoOutputRaw,
  Statustext,
  SysStatus
};

export const MESSAGE_CLASSES: MessageClass[] = [
  AttitudeQuaternion,
  Attitude,
  BatteryStatus,
  CommandAck,
  CommandLong,
  ExtendedSysState,
  GlobalPositionInt,
  GpsRawInt,
  Heartbeat,
  LocalPositionNed,
  RcChannels,
  SerialControl,
  ServoOutputRaw,
  Statustext,
  SysStatus
];

export const MESSAGES_BY_ID = new Map<number, MessageClass>(MESSAGE_CLASSES.map((cls) => [new cls()._message_id, cls]));
