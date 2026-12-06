import { describe, expect, it } from 'vitest';
import { MavlinkConsole } from './console';
import { SerialControl } from './messages';
import { encodeMessage, frameMessage, MavlinkParser, type MessageClass } from './runtime';
import { MESSAGES_BY_ID } from './messages';

function console_() {
  const sent: Record<string, unknown>[] = [];
  const shell = new MavlinkConsole((cls: MessageClass, values) => { expect(cls).toBe(SerialControl); sent.push(values); });
  return { shell, sent };
}
const reply = (text: string, device = 10, flags = 1) => {
  const data = Array.from(new TextEncoder().encode(text));
  const bytes = frameMessage(SerialControl, encodeMessage(SerialControl, { device, flags, count: data.length, data }), 1, 1, 0);
  return new MavlinkParser(MESSAGES_BY_ID).push(bytes)[0];
};

describe('MAVLink console', () => {
  it('sends a command line to the shell device with RESPOND and EXCLUSIVE', () => {
    const { shell, sent } = console_();
    shell.write('ver all\n');
    expect(sent).toEqual([{ device: 10, flags: 6, timeout: 0, baudrate: 0, count: 8, data: Array.from(new TextEncoder().encode('ver all\n')) }]);
  });

  it('splits long input into 70-byte chunks, polls with an empty one, and releases with flags 0', () => {
    const { shell, sent } = console_();
    shell.write('x'.repeat(150));
    expect(sent.map((m) => m.count)).toEqual([70, 70, 10]);
    shell.poll();
    expect(sent[3]).toMatchObject({ count: 0, flags: 6 });
    shell.close();
    expect(sent[4]).toMatchObject({ count: 0, flags: 0 });
  });

  it('keeps only the shell\'s replies, across split UTF-8', () => {
    const { shell } = console_();
    expect(shell.receive(reply('nsh> '))).toBe('nsh> ');
    expect(shell.receive(reply('ignored', 0))).toBe('');
    expect(shell.receive(reply('ignored', 10, 2))).toBe('');
    const degree = new TextEncoder().encode('25°C\n');
    const first = reply(''); const second = reply('');
    // A two-byte character split over two replies still decodes once whole.
    first.payload = encodeMessage(SerialControl, { device: 10, flags: 1, count: 3, data: Array.from(degree.subarray(0, 3)) });
    second.payload = encodeMessage(SerialControl, { device: 10, flags: 1, count: 3, data: Array.from(degree.subarray(3)) });
    shell.receive(first); shell.receive(second);
    expect(shell.output).toBe('nsh> 25°C\n');
  });
});
