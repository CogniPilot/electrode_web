// MAVLink support, imported as '@electrode/sdk/mavlink' (its message classes share names with Electrode's types).
export { MavlinkVehicle, modeName, attitudeFromNedFrd } from './adapter';
export { MavlinkConsole, OUTPUT_LIMIT, READ_ONLY } from './console';
export { isTrustedLocalAddress, mavlinkBytesOf, openMavlinkLink, type LinkStatus, type MavlinkLink } from './link';
export { MESSAGES_BY_ID } from './messages';
export { MavlinkSession, GCS_COMPONENT_ID, GCS_SYSTEM_ID } from './session';
