// Where MAVLink bytes come from and go to. `broadcast:<name>` is a same-origin BroadcastChannel (the SITL page posts
// `{type: 'mavlink', bytes}` there beside its own route and telemetry messages, which this ignores); `ws://` and
// `wss://` addresses are a WebSocket carrying raw MAVLink, as mavlink-router or MAVProxy serve it.

export interface MavlinkLink {
  send(bytes: Uint8Array): void;
  close(): void;
}

export type LinkStatus = 'connecting' | 'connected' | 'error' | 'disconnected';

/** Messages on a shared channel that carry MAVLink: anything else on it is someone else's. */
export function mavlinkBytesOf(data: unknown): Uint8Array | null {
  if (!data || typeof data !== 'object') return null;
  const message = data as { type?: unknown; bytes?: unknown };
  return message.type === 'mavlink' && message.bytes instanceof Uint8Array ? message.bytes : null;
}

/**
 * Whether this browser may write to the vehicle on a link. Only a same-origin broadcast: channel qualifies: it never
 * leaves this browser. A WebSocket, even to localhost, may be a proxy to a vehicle on the network, where commands go
 * only through electrode-command-authority's checked path, so a ws:// or wss:// link is read-only.
 */
export function isTrustedLocalAddress(address: string): boolean {
  return address.startsWith('broadcast:') && address.length > 'broadcast:'.length;
}

export function openMavlinkLink(
  address: string,
  onBytes: (bytes: Uint8Array) => void,
  onStatus: (status: LinkStatus, message: string) => void
): MavlinkLink {
  if (address.startsWith('broadcast:')) {
    const name = address.slice('broadcast:'.length);
    if (!name) throw new Error('A broadcast link needs a channel name: broadcast:<name>');
    const channel = new BroadcastChannel(name);
    channel.onmessage = (event: MessageEvent) => {
      const bytes = mavlinkBytesOf(event.data);
      if (bytes) onBytes(bytes);
    };
    onStatus('connected', `listening on ${name}`);
    return {
      send: (bytes) => channel.postMessage({ type: 'mavlink', bytes }),
      close: () => { channel.close(); onStatus('disconnected', 'closed'); }
    };
  }
  if (/^wss?:\/\//.test(address)) {
    const socket = new WebSocket(address);
    socket.binaryType = 'arraybuffer';
    onStatus('connecting', address);
    socket.onopen = () => onStatus('connected', address);
    socket.onerror = () => onStatus('error', `could not reach ${address}`);
    socket.onclose = () => onStatus('disconnected', 'closed');
    socket.onmessage = (event: MessageEvent) => {
      if (event.data instanceof ArrayBuffer) onBytes(new Uint8Array(event.data));
    };
    return {
      send: (bytes) => { if (socket.readyState === WebSocket.OPEN) socket.send(bytes); },
      close: () => socket.close()
    };
  }
  throw new Error(`Not a MAVLink address: ${address} (use broadcast:<name>, ws:// or wss://)`);
}
