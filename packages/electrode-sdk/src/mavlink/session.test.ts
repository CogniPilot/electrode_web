import { describe, expect, it } from 'vitest';
import { createInitialVehicleState } from '../state-store';
import { mavlinkBytesOf, openMavlinkLink } from './link';
import { Heartbeat, MESSAGES_BY_ID, SerialControl } from './messages';
import { decodeMessage, encodeMessage, frameMessage, MavlinkParser } from './runtime';
import { MavlinkSession } from './session';

const vehicleFrame = (cls: typeof Heartbeat | typeof SerialControl, values: Record<string, number | number[]>, system = 1) =>
  frameMessage(cls, encodeMessage(cls, values), system, 1, 0);

describe('MAVLink session and link', () => {
  it('sends as system 254 and feeds one parse to state and console', () => {
    const out: Uint8Array[] = [];
    const session = new MavlinkSession((bytes) => out.push(bytes));
    session.heartbeat();
    session.console.write('ls\n');
    const sent = new MavlinkParser(MESSAGES_BY_ID).push(Uint8Array.from(out.flatMap((b) => [...b])));
    expect(sent.map((f) => [f.system, f.component, f.msgid, f.seq])).toEqual([[254, 190, 0, 0], [254, 190, 126, 1]]);
    expect(decodeMessage(Heartbeat, sent[0].payload)).toMatchObject({ type: 6, autopilot: 8 });

    const state = createInitialVehicleState();
    const reply = Array.from(new TextEncoder().encode('nsh> '));
    const bytes = new Uint8Array([
      ...vehicleFrame(Heartbeat, { type: 2, autopilot: 12, base_mode: 0x81, custom_mode: 3 << 16, mavlink_version: 3 }),
      ...vehicleFrame(SerialControl, { device: 10, flags: 1, count: reply.length, data: reply }),
      ...vehicleFrame(SerialControl, { device: 10, flags: 1, count: 3, data: [97, 98, 99] }, 7)
    ]);
    expect(session.receive(state, bytes)).toBe('nsh> ');
    expect(state.mode).toMatchObject({ name: 'POSCTL', armed: true });
  });

  it('takes only {type: "mavlink"} messages off a shared channel', () => {
    const bytes = Uint8Array.of(1, 2, 3);
    expect(mavlinkBytesOf({ type: 'mavlink', bytes })).toBe(bytes);
    expect(mavlinkBytesOf({ type: 'telemetry', position: [0, 0, 1] })).toBeNull();
    expect(mavlinkBytesOf({ type: 'commandResult', id: 1, ok: true })).toBeNull();
    expect(mavlinkBytesOf({ type: 'mavlink', bytes: [1, 2, 3] })).toBeNull();
    // Another sender's message with a byte payload is still not MAVLink.
    expect(mavlinkBytesOf({ type: 'firmware', bytes })).toBeNull();
    expect(mavlinkBytesOf(null)).toBeNull();
  });

  it('carries bytes both ways over a BroadcastChannel and ignores the route messages beside them', async () => {
    const name = 'mavlink-test-' + Math.random().toString(16).slice(2);
    const page = new BroadcastChannel(name);
    const fromElectrode: unknown[] = [];
    page.onmessage = (event) => fromElectrode.push(event.data);
    const received: Uint8Array[] = [];
    const link = openMavlinkLink('broadcast:' + name, (bytes) => received.push(bytes), () => {});
    page.postMessage({ type: 'telemetry', time: 1 });
    page.postMessage({ type: 'mavlink', bytes: Uint8Array.of(0xfd, 1) });
    link.send(Uint8Array.of(9, 8));
    await new Promise((resolve) => setTimeout(resolve, 50));
    expect(received).toEqual([Uint8Array.of(0xfd, 1)]);
    expect(fromElectrode).toEqual([{ type: 'mavlink', bytes: Uint8Array.of(9, 8) }]);
    link.close();
    page.close();
  });

  it('refuses an address it does not know', () => {
    expect(() => openMavlinkLink('udp://1.2.3.4:14550', () => {}, () => {})).toThrow(/Not a MAVLink address/);
    expect(() => openMavlinkLink('broadcast:', () => {}, () => {})).toThrow(/channel name/);
  });
});
