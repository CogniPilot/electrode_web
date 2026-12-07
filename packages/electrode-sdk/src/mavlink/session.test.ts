import { describe, expect, it } from 'vitest';
import { createInitialVehicleState } from '../state-store';
import { isTrustedLocalAddress, mavlinkBytesOf, openMavlinkLink } from './link';
import { OUTPUT_LIMIT, READ_ONLY } from './console';
import { Heartbeat, MESSAGES_BY_ID, SerialControl } from './messages';
import { decodeMessage, encodeMessage, frameMessage, MavlinkParser } from './runtime';
import { MavlinkSession } from './session';

const vehicleFrame = (cls: typeof Heartbeat | typeof SerialControl, values: Record<string, number | number[]>, system = 1) =>
  frameMessage(cls, encodeMessage(cls, values), system, 1, 0);

describe('MAVLink session and link', () => {
  it('sends as system 254 and feeds one parse to state and console', () => {
    const out: Uint8Array[] = [];
    const session = new MavlinkSession((bytes) => out.push(bytes), undefined, undefined, true);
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

  it('sends to the vehicle only on the in-browser broadcast link', () => {
    expect(isTrustedLocalAddress('broadcast:sitl')).toBe(true);
    for (const address of ['broadcast:', 'ws://localhost:5760', 'ws://127.0.0.1:5760', 'wss://[::1]:5760', 'ws://192.168.1.20:5760', 'wss://drone.local/mavlink']) {
      expect(isTrustedLocalAddress(address), address).toBe(false);
    }
    // A WebSocket link, localhost included, is read-only: no shell input, no heartbeat, nothing written.
    const out: Uint8Array[] = [];
    const session = new MavlinkSession((bytes) => out.push(bytes), undefined, undefined, isTrustedLocalAddress('ws://localhost:5760'));
    expect(() => session.console.write('param set MPC_XY_VEL_MAX 20\n')).toThrow(READ_ONLY);
    expect(() => session.heartbeat()).toThrow(READ_ONLY);
    session.console.close();
    expect(out).toEqual([]);
    // It still reads the vehicle.
    const state = createInitialVehicleState();
    session.receive(state, vehicleFrame(Heartbeat, { type: 2, autopilot: 12, base_mode: 0, custom_mode: 0, system_status: 4, mavlink_version: 3 }));
    expect(session.vehicle.system).toBe(1);
  });

  it('keeps the last 64 KB of shell output', () => {
    const session = new MavlinkSession(() => {}, undefined, undefined, true);
    const chunk = Array.from(new TextEncoder().encode('x'.repeat(70)));
    const state = createInitialVehicleState();
    session.receive(state, vehicleFrame(Heartbeat, { type: 2, autopilot: 12, base_mode: 0, custom_mode: 0, system_status: 4, mavlink_version: 3 }));
    for (let i = 0; i < 1000; i++) {
      session.receive(state, vehicleFrame(SerialControl, { device: 10, flags: 1, timeout: 0, baudrate: 0, count: 70, data: chunk }));
    }
    expect(session.console.output.length).toBe(OUTPUT_LIMIT);
  });
});
