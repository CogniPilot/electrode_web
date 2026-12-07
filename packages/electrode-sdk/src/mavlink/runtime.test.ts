import { describe, expect, it } from 'vitest';
import { crcExtraOf, decodeMessage, encodeMessage, frameMessage, layoutOf, MavlinkParser, x25 } from './runtime';
import { Attitude, BatteryStatus, Heartbeat, MESSAGE_CLASSES, MESSAGES_BY_ID, Statustext } from './messages';

describe('MAVLink runtime', () => {
  it('reproduces every generated CRC_EXTRA, so each array length is right', () => {
    for (const cls of MESSAGE_CLASSES) {
      const sample = new cls();
      expect([sample._message_name, crcExtraOf(cls)]).toEqual([sample._message_name, sample._crc_extra]);
    }
  });

  it('gives the wire lengths of the spec', () => {
    // Base (MAVLink 1) and full lengths from the MAVLink common message set.
    expect([layoutOf(Heartbeat).baseLength, layoutOf(Heartbeat).length]).toEqual([9, 9]);
    expect([layoutOf(Attitude).baseLength, layoutOf(Attitude).length]).toEqual([28, 28]);
    expect([layoutOf(BatteryStatus).baseLength, layoutOf(BatteryStatus).length]).toEqual([36, 54]);
    expect([layoutOf(Statustext).baseLength, layoutOf(Statustext).length]).toEqual([51, 54]);
  });

  it('uses MAVLink\'s X.25 checksum', () => {
    expect(x25(Array.from('123456789', (c) => c.charCodeAt(0)))).toBe(0x6f91);
  });

  it('reads a HEARTBEAT frame byte for byte', () => {
    // A ground station's HEARTBEAT (system 255, component 190, seq 0): type GCS, autopilot invalid, version 3.
    const bytes = Uint8Array.from(Buffer.from('fd09000000ffbe0000000000000006080000035c2b', 'hex'));
    const parser = new MavlinkParser(MESSAGES_BY_ID);
    const [frame] = parser.push(bytes);
    expect(frame).toMatchObject({ version: 2, seq: 0, system: 255, component: 190, msgid: 0 });
    expect(decodeMessage(Heartbeat, frame.payload)).toMatchObject({ type: 6, autopilot: 8, base_mode: 0, custom_mode: 0, mavlink_version: 3 });
    expect(frameMessage(Heartbeat, encodeMessage(Heartbeat, { type: 6, autopilot: 8, mavlink_version: 3 }), 255, 190, 0)).toEqual(bytes);
  });

  it('round-trips arrays and strings, and zero-extends a truncated payload', () => {
    const voltages = [3700, 3710, 3720, 3730, 65535, 65535, 65535, 65535, 65535, 65535];
    const battery = decodeMessage(BatteryStatus, encodeMessage(BatteryStatus, { voltages, battery_remaining: 87, voltages_ext: [0, 0, 0, 0] }));
    expect(battery).toMatchObject({ voltages, battery_remaining: 87, voltages_ext: [0, 0, 0, 0] });
    const text = encodeMessage(Statustext, { severity: 6, text: 'Ready to FLY' });
    expect(decodeMessage(Statustext, text.subarray(0, 13))).toMatchObject({ severity: 6, text: 'Ready to FLY', id: 0 });
  });

  it('resynchronizes after a corrupt frame and splits frames across pushes', () => {
    const good = frameMessage(Attitude, encodeMessage(Attitude, { roll: 0.1, pitch: -0.2, yaw: 1.5 }), 1, 1, 7);
    const bad = good.slice(); bad[12] ^= 1;
    const unknown = Uint8Array.from([0xfd, 1, 0, 0, 0, 1, 1, 0x34, 0x12, 0, 9, 0, 0]);
    const parser = new MavlinkParser(MESSAGES_BY_ID);
    const stream = new Uint8Array([...bad, ...unknown, ...good]);
    const frames = [...parser.push(stream.subarray(0, 40)), ...parser.push(stream.subarray(40))];
    expect(frames.map((f) => [f.msgid, f.seq])).toEqual([[30, 7]]);
    expect(parser.crcErrors).toBe(1);
    expect(parser.unknown).toBe(1);
    expect(decodeMessage(Attitude, frames[0].payload).yaw).toBeCloseTo(1.5, 6);
  });

  it('reads MAVLink 1 frames', () => {
    const payload = encodeMessage(Heartbeat, { type: 2, autopilot: 3, base_mode: 0x81, custom_mode: 4, mavlink_version: 3 });
    const head = [9, 5, 1, 1, 0];
    const crc = x25([50], x25([...head, ...payload]));
    const [frame] = new MavlinkParser(MESSAGES_BY_ID).push(Uint8Array.from([0xfe, ...head, ...payload, crc & 0xff, crc >> 8]));
    expect(frame).toMatchObject({ version: 1, seq: 5, msgid: 0 });
    expect(decodeMessage(Heartbeat, frame.payload)).toMatchObject({ custom_mode: 4, base_mode: 0x81 });
  });

  it('drops a MAVLink 2 frame with an incompatibility flag it does not know', () => {
    const good = frameMessage(Heartbeat, encodeMessage(Heartbeat, { type: 2, autopilot: 12, base_mode: 0, custom_mode: 0, system_status: 4, mavlink_version: 3 }), 1, 1, 0);
    const flagged = Uint8Array.from(good);
    flagged[2] = 0x02;
    const crc = x25([new Heartbeat()._crc_extra], x25(flagged.subarray(1, flagged.length - 2)));
    flagged[flagged.length - 2] = crc & 0xff;
    flagged[flagged.length - 1] = crc >> 8;
    const parser = new MavlinkParser(MESSAGES_BY_ID);
    expect(parser.push(Uint8Array.from([...flagged, ...good])).map((frame) => frame.seq)).toEqual([0]);
    expect(parser.incompatible).toBe(1);
  });
});
