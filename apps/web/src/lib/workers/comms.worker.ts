import {
  applyGcsFrame,
  appendEvent,
  createDemoReplay,
  createInitialVehicleState,
  setMocapDisplaySource,
  framesThroughCursor,
  normalizeReplayFrames,
  refreshStaleTopics,
  replayDurationMs,
  createPlotPacketCatalog,
  encodeRuntimeParameter,
  encodeRuntimeParameterGet,
  encodeRuntimeTrajectory,
  isOceanEnu,
  oceanTelemetryFrames,
  oceanWaypointPacket,
  type OceanEnu,
  type OceanRdd2Command,
  type OceanRdd2Telemetry,
  decodeRuntimeParameterReply,
  decodeSynapseLogFrames,
  extractPlotSeriesUpdates,
  plotSeriesKey,
  SynapseLogRecorder,
  type ConnectionState,
  type GcsFrame,
  type PlotPacketDefinition,
  type PlotSeries,
  type RuntimeMode,
  type TopicCatalog,
  type TransportMessage,
  type VehicleState
} from '@electrode/sdk';
import { ZenohWasmTransport } from '@electrode/sdk/transport';
import { isTrustedLocalAddress, READ_ONLY, MavlinkSession, openMavlinkLink, type MavlinkLink } from '@electrode/sdk/mavlink';

type WorkerIn =
  | { type: 'connect'; mode: RuntimeMode; url: string; vehicleId: string }
  | { type: 'disconnect' }
  | { type: 'connectOcean'; port: MessagePort }
  | { type: 'oceanCommand'; command: OceanRdd2Command; waypoints?: OceanEnu[] }
  | { type: 'setSubscriptions'; keys: string[] }
  | { type: 'setMocapDisplaySource'; source: 'auto' | 'raw' | 'external' }
  | { type: 'virtualManual'; enabled: boolean; input?: VirtualManualInput }
  | { type: 'runtimeParameter'; name: string; value: number }
  | { type: 'runtimeParameterRefresh'; names: string[] }
  | { type: 'runtimeTrajectory'; waypoints: Array<{ east: number; north: number; up: number }> }
  | { type: 'startRecording' }
  | { type: 'stopRecording' }
  | { type: 'exportRecording' }
  | { type: 'loadReplay'; bytes?: Uint8Array }
  | { type: 'playReplay' }
  | { type: 'pauseReplay' }
  | { type: 'seekReplay'; cursorMs: number }
  | { type: 'setReplaySpeed'; speed: number }
  | { type: 'mavlinkConsole'; text: string }
  | { type: 'mavlinkConsoleClose' };

type VirtualManualInput = {
  roll: number;
  pitch: number;
  yaw: number;
  throttle: number;
  flightMode: number;
  armSwitch: boolean;
  killSwitch: boolean;
  active: boolean;
};

const ctx = self as unknown as DedicatedWorkerGlobalScope;
const MAX_PLOT_SAMPLES = 240;
const PLOT_POST_INTERVAL_MS = 250;
const VIRTUAL_MANUAL_TOPIC = 'gcs/v1/cmd/manual';
const VIRTUAL_MANUAL_PERIOD_MS = 20;
const MANUAL_AXIS_MASK = 0x03ff;
const MANUAL_FLAG_ARM = 1;
const MANUAL_FLAG_KILL = 2;
const MANUAL_FLAG_ACTIVE = 4;
const MANUAL_FLAG_VALID = 8;

let vehicleId = 'electrode-01';
let state: VehicleState = createInitialVehicleState(vehicleId);
let mode: RuntimeMode = 'zenoh';
let zenoh: ZenohWasmTransport | null = null;
// MAVLink mode: the link, the session on it, its heartbeat, and a state post at most every 100 ms.
let mavlinkLink: MavlinkLink | null = null;
let mavlinkSession: MavlinkSession | null = null;
let mavlinkTimer: ReturnType<typeof setInterval> | null = null;
let mavlinkStateDirty = false;
const MAVLINK_STATE_POST_MS = 100;
const MAVLINK_HEARTBEAT_MS = 1000;
let oceanPort: MessagePort | null = null;
let oceanLastTelemetry = -Infinity;
let oceanCommandId = 0;
let pendingOceanCommand: { id: number; timer: ReturnType<typeof setTimeout> } | null = null;
let staleTimer: ReturnType<typeof setInterval> | null = null;
let replayTimer: ReturnType<typeof setInterval> | null = null;
let recording = false;
let recorder: SynapseLogRecorder | null = null;
let replayFrames: GcsFrame[] = [];
let replayCursorMs = 0;
let replaySpeed = 1;
let replayPlaying = false;
let plotCatalog: PlotPacketDefinition[] = createPlotPacketCatalog(vehicleId);
let plotSeries = new Map<string, PlotSeries>();
let lastPlotPostMs = 0;
let virtualManualEnabled = false;
let virtualManualTimer: ReturnType<typeof setInterval> | null = null;
let runtimeRefreshTimer: ReturnType<typeof setTimeout> | null = null;
let pendingRuntimeParameters = new Set<string>();
let virtualManualInput: VirtualManualInput = {
  roll: 0,
  pitch: 0,
  yaw: 0,
  throttle: 0.5,
  flightMode: 1,
  armSwitch: true,
  killSwitch: false,
  active: true
};

postState();
postReplay();
postPlotState(true);

ctx.addEventListener('message', (event: MessageEvent<WorkerIn>) => {
  const message = event.data;

  if (message.type === 'connect') {
    vehicleId = message.vehicleId || vehicleId;
    connect(message.mode, message.url);
  } else if (message.type === 'connectOcean') {
    connectOcean(message.port);
  } else if (message.type === 'oceanCommand') {
    sendOceanCommand(message.command, message.waypoints);
  } else if (message.type === 'disconnect') {
    disconnect();
  } else if (message.type === 'mavlinkConsole') {
    if (mavlinkSession?.console.enabled) mavlinkSession.console.write(message.text);
    else if (mavlinkSession) ctx.postMessage({ type: 'mavlinkConsole', text: READ_ONLY + '\n' });
  } else if (message.type === 'mavlinkConsoleClose') {
    mavlinkSession?.console.close();
  } else if (message.type === 'setSubscriptions') {
    zenoh?.setSubscriptions(message.keys);
  } else if (message.type === 'setMocapDisplaySource') {
    state = setMocapDisplaySource(state, message.source);
    postState();
  } else if (message.type === 'virtualManual') {
    setVirtualManual(message.enabled, message.input);
  } else if (message.type === 'runtimeParameter') {
    publishRuntimeCommand('gcs/v1/cmd/gain', encodeRuntimeParameter(message.name, message.value));
  } else if (message.type === 'runtimeParameterRefresh') {
    refreshRuntimeParameters(message.names);
  } else if (message.type === 'runtimeTrajectory') {
    publishRuntimeCommand('gcs/v1/cmd/trajectory', encodeRuntimeTrajectory(message.waypoints));
  } else if (message.type === 'startRecording') {
    recording = true;
    recorder = new SynapseLogRecorder({
      vehicleId,
      source: oceanPort ? 'ocean-web/rdd2' : `electrode-web/${mode}`,
      description: `electrode ${vehicleId} ${mode} session`
    });
    ctx.postMessage({ type: 'recording', recording, count: recorder.frameCount });
  } else if (message.type === 'stopRecording') {
    recording = false;
    ctx.postMessage({ type: 'recording', recording, count: recorder?.frameCount ?? 0 });
    // Stopping saves the log immediately — no separate export step needed.
    if (recorder && recorder.frameCount > 0) {
      void postRecordingExport(recorder);
    }
  } else if (message.type === 'exportRecording') {
    void postRecordingExport(recorder);
  } else if (message.type === 'loadReplay') {
    loadReplay(message.bytes);
  } else if (message.type === 'playReplay') {
    playReplay();
  } else if (message.type === 'pauseReplay') {
    pauseReplay();
  } else if (message.type === 'seekReplay') {
    seekReplay(message.cursorMs);
  } else if (message.type === 'setReplaySpeed') {
    replaySpeed = message.speed;
    postReplay();
  }
});

async function postRecordingExport(source: SynapseLogRecorder | null): Promise<void> {
  const exported = await source?.export();
  if (exported) {
    ctx.postMessage({ type: 'recordingExport', export: exported });
  }
}

function connect(nextMode: RuntimeMode, url: string): void {
  disconnect(false);
  mode = nextMode;
  state = createInitialVehicleState(vehicleId);
  resetPlotState();
  startStaleTimer();

  if (nextMode === 'zenoh') {
    zenoh = new ZenohWasmTransport(url, handleTransportMessage, postConnection, postCatalog, {
      vehicleId,
      onRawSample: handleRawSample
    });
    zenoh.connect().catch((error) => {
      state = appendEvent(state, {
        severity: 'error',
        code: 'zenoh_connect',
        message: error instanceof Error ? error.message : String(error),
        timestampMs: Date.now()
      });
      postState();
    });
    return;
  }

  if (nextMode === 'mavlink') {
    connectMavlink(url);
    return;
  }

  if (nextMode === 'replay') {
    if (replayFrames.length === 0) {
      loadReplay();
    }
    playReplay();
    return;
  }
}

function connectMavlink(url: string): void {
  const writable = isTrustedLocalAddress(url);
  const session = new MavlinkSession((bytes) => mavlinkLink?.send(bytes), undefined, undefined, writable);
  if (!writable) ctx.postMessage({ type: 'mavlinkConsole', text: READ_ONLY + '\n' });
  mavlinkSession = session;
  try {
    mavlinkLink = openMavlinkLink(
      url,
      (bytes) => {
        const output = session.receive(state, bytes);
        if (output) ctx.postMessage({ type: 'mavlinkConsole', text: output });
        mavlinkStateDirty = true;
      },
      (status, message) => postConnection({ mode, status, url, message })
    );
  } catch (error) {
    postConnection({ mode, status: 'error', url, message: error instanceof Error ? error.message : String(error) });
    return;
  }
  if (writable) session.heartbeat();
  let sinceHeartbeat = 0;
  mavlinkTimer = setInterval(() => {
    sinceHeartbeat += MAVLINK_STATE_POST_MS;
    if (sinceHeartbeat >= MAVLINK_HEARTBEAT_MS) {
      sinceHeartbeat = 0;
      if (writable) session.heartbeat();
    }
    if (mavlinkStateDirty) {
      mavlinkStateDirty = false;
      postState();
    }
  }, MAVLINK_STATE_POST_MS);
}

function connectOcean(port: MessagePort): void {
  disconnect(false);
  oceanPort = port;
  vehicleId = 'ocean-rdd2';
  state = createInitialVehicleState(vehicleId);
  resetPlotState();
  startStaleTimer();
  let frameSequence = 0;
  let missionId = 0;
  let lastRoute = '';
  port.onmessage = ({ data }: MessageEvent<unknown>) => {
    if (oceanPort !== port || !data || typeof data !== 'object') return;
    const message = data as Record<string, unknown>;
    if (message.type === 'commandResult') {
      if (pendingOceanCommand && message.id === pendingOceanCommand.id &&
        typeof message.ok === 'boolean' && typeof message.message === 'string') {
        finishOceanCommand(message.message, message.ok);
      }
      return;
    }
    if (message.type !== 'telemetry' || typeof message.time !== 'number' ||
      !Number.isFinite(message.time) || message.time < 0 ||
      !isOceanEnu(message.position) || !isOceanEnu(message.velocity) || !isOceanEnu(message.attitude) ||
      typeof message.armed !== 'boolean' || !message.mission || typeof message.mission !== 'object') {
      return;
    }
    const route = message.mission as Record<string, unknown>;
    if (!Array.isArray(route.waypoints) || route.waypoints.length > 7 ||
      !Array.from(route.waypoints).every(isOceanEnu)) return;
    const waypoints = route.waypoints as OceanEnu[];
    const missionState = route.state === 'active' || route.state === 'complete' ? route.state :
      route.state === 'paused' || route.state === 'holding' ? 'paused' : 'idle';
    const sequence = typeof route.sequence === 'number' && Number.isInteger(route.sequence) ?
      Math.max(0, Math.min(waypoints.length - 1, route.sequence)) : 0;
    const routeKey = JSON.stringify(waypoints);
    const publishWaypoints = routeKey !== lastRoute;
    if (publishWaypoints) {
      lastRoute = routeKey;
      missionId++;
      if (waypoints.length === 0) state.mission = null;
    }
    oceanLastTelemetry = performance.now();
    const now = Date.now();
    const snapshot: OceanRdd2Telemetry = {
      type: 'telemetry', time: message.time, position: message.position, velocity: message.velocity,
      attitude: message.attitude, armed: message.armed, mission: { state: missionState, sequence, waypoints }
    };
    applyFrames(oceanTelemetryFrames(snapshot, {
      sequence: ++frameSequence, sourceTimeNs: snapshot.time * 1e9,
      receiveTimeNs: now * 1e6, expireTimeNs: 0, vehicleId, schemaVersion: 1,
      messageType: '', priority: 'normal', streamId: 'ocean-rdd2'
    }, missionId, publishWaypoints));
  };
  port.start();
  postState();
}

function finishOceanCommand(message: string, ok: boolean): void {
  if (pendingOceanCommand) clearTimeout(pendingOceanCommand.timer);
  pendingOceanCommand = null;
  ctx.postMessage({ type: 'oceanCommandStatus', pending: false, ok, message: message.slice(0, 200) });
}

function sendOceanCommand(command: OceanRdd2Command, waypoints: OceanEnu[] = []): void {
  if (!oceanPort || performance.now() - oceanLastTelemetry > 2400) {
    finishOceanCommand('Waiting for live Ocean Web telemetry.', false);
    return;
  }
  if (pendingOceanCommand) return;
  const id = ++oceanCommandId;
  let message;
  try {
    message = command === 'upload'
      ? { type: 'command', id, command, waypoints: oceanWaypointPacket(waypoints, id) }
      : { type: 'command', id, command };
  } catch (error) {
    finishOceanCommand(error instanceof Error ? error.message : 'Invalid trajectory.', false);
    return;
  }
  oceanPort.postMessage(message);
  pendingOceanCommand = {
    id, timer: setTimeout(() => finishOceanCommand('Ocean Web did not acknowledge the command.', false), 3500)
  };
  ctx.postMessage({ type: 'oceanCommandStatus', pending: true, ok: true, message: 'Waiting for Ocean Web…' });
}

function disconnect(post = true): void {
  oceanPort?.close();
  oceanPort = null;
  oceanLastTelemetry = -Infinity;
  if (pendingOceanCommand) clearTimeout(pendingOceanCommand.timer);
  pendingOceanCommand = null;
  stopVirtualManualTimer();
  if (runtimeRefreshTimer !== null) clearTimeout(runtimeRefreshTimer);
  runtimeRefreshTimer = null;
  pendingRuntimeParameters.clear();
  zenoh?.disconnect().catch(() => {});
  zenoh = null;
  mavlinkLink?.close();
  mavlinkLink = null;
  mavlinkSession = null;
  clearTimer(mavlinkTimer);
  mavlinkTimer = null;
  clearTimer(staleTimer);
  clearTimer(replayTimer);
  staleTimer = null;
  replayTimer = null;
  replayPlaying = false;
  state.connected = false;

  if (post) {
    postConnection({ mode, status: 'disconnected', url: '', message: 'disconnected' });
    postState();
    postReplay();
  }
}

function setVirtualManual(enabled: boolean, input?: VirtualManualInput): void {
  virtualManualEnabled = enabled;
  if (input) {
    virtualManualInput = { ...input };
  }
  if (enabled) {
    startVirtualManualTimer();
    publishVirtualManual();
  } else {
    stopVirtualManualTimer();
  }
}

function startVirtualManualTimer(): void {
  if (virtualManualTimer) return;
  virtualManualTimer = setInterval(publishVirtualManual, VIRTUAL_MANUAL_PERIOD_MS);
}

function stopVirtualManualTimer(): void {
  clearTimer(virtualManualTimer);
  virtualManualTimer = null;
}

function publishVirtualManual(): void {
  if (!virtualManualEnabled || !zenoh) return;
  const payload = encodeManualControl(virtualManualInput);
  zenoh.publishBytes(VIRTUAL_MANUAL_TOPIC, payload).catch(() => {});
}

function publishRuntimeCommand(topic: string, payload: Uint8Array): void {
  if (!zenoh) {
    ctx.postMessage({ type: 'runtimeCommandStatus', status: 'error', message: 'Zenoh is not connected' });
    return;
  }
  zenoh
    .publishBytes(topic, payload)
    .then(() => ctx.postMessage({ type: 'runtimeCommandStatus', status: 'sent', message: `sent to ${topic}` }))
    .catch((error) =>
      ctx.postMessage({
        type: 'runtimeCommandStatus',
        status: 'error',
        message: error instanceof Error ? error.message : String(error)
      })
    );
}

function refreshRuntimeParameters(names: string[]): void {
  if (!zenoh) {
    ctx.postMessage({ type: 'runtimeCommandStatus', status: 'error', message: 'Zenoh is not connected' });
    return;
  }
  if (runtimeRefreshTimer !== null) clearTimeout(runtimeRefreshTimer);
  pendingRuntimeParameters = new Set(names);
  ctx.postMessage({ type: 'runtimeCommandStatus', status: 'sent', message: 'refreshing parameters…' });
  for (const name of names) {
    void zenoh.publishBytes('gcs/v1/cmd/parameters', encodeRuntimeParameterGet(name)).catch((error) => {
      ctx.postMessage({
        type: 'runtimeCommandStatus',
        status: 'error',
        message: error instanceof Error ? error.message : String(error)
      });
    });
  }
  runtimeRefreshTimer = setTimeout(() => {
    if (pendingRuntimeParameters.size > 0) {
      ctx.postMessage({
        type: 'runtimeCommandStatus',
        status: 'error',
        message: `parameter refresh timed out (${pendingRuntimeParameters.size} missing)`
      });
    }
    runtimeRefreshTimer = null;
  }, 8000);
}

function handleRawSample(key: string, payload: Uint8Array): void {
  if (key !== 'gcs/v1/status/reply/parameters') return;
  try {
    const parameter = decodeRuntimeParameterReply(payload);
    if (parameter) {
      pendingRuntimeParameters.delete(parameter.name);
      ctx.postMessage({ type: 'runtimeParameterValue', ...parameter });
      if (pendingRuntimeParameters.size === 0 && runtimeRefreshTimer !== null) {
        clearTimeout(runtimeRefreshTimer);
        runtimeRefreshTimer = null;
        ctx.postMessage({ type: 'runtimeCommandStatus', status: 'sent', message: 'parameters refreshed' });
      }
    }
  } catch {
    ctx.postMessage({ type: 'runtimeCommandStatus', status: 'error', message: 'invalid parameter reply' });
  }
}

function encodeManualControl(input: VirtualManualInput): Uint8Array {
  const payload = new Uint8Array(40);
  const view = new DataView(payload.buffer);
  view.setBigUint64(0, BigInt(Date.now()) * 1000n, true);
  view.setUint32(8, 0, true);
  view.setUint16(12, MANUAL_AXIS_MASK, true);
  view.setInt16(14, toMilli(input.pitch), true);
  view.setInt16(16, toMilli(input.roll), true);
  view.setInt16(18, toMilli(input.throttle), true);
  view.setInt16(20, toMilli(input.yaw), true);
  for (let offset = 22; offset <= 32; offset += 2) {
    view.setInt16(offset, 0, true);
  }
  view.setUint8(34, input.flightMode);
  let flags = MANUAL_FLAG_VALID;
  if (input.armSwitch) flags |= MANUAL_FLAG_ARM;
  if (input.killSwitch) flags |= MANUAL_FLAG_KILL;
  if (input.active) flags |= MANUAL_FLAG_ACTIVE;
  view.setUint8(35, flags);
  return payload;
}

function toMilli(value: number): number {
  const bounded = Math.min(1, Math.max(-1, Number.isFinite(value) ? value : 0));
  return Math.round(bounded * 1000);
}

function handleTransportMessage(message: TransportMessage): void {
  if (message.kind === 'telemetry' || message.kind === 'event') {
    applyFrames([message]);
  }
}

function applyFrames(frames: GcsFrame[]): void {
  for (const frame of frames) {
    state = applyGcsFrame(state, frame);
    updatePlotSeries(frame);
    if (recording) {
      recorder?.recordFrame(frame);
    }
  }

  postState();
  postPlotState();
  if (recording) {
    ctx.postMessage({ type: 'recording', recording, count: recorder?.frameCount ?? 0 });
  }
}

function loadReplay(bytes?: Uint8Array): void {
  clearTimer(replayTimer);
  resetPlotState(false);
  try {
    const decodedFrames = bytes && bytes.length > 0 ? decodeSynapseLogFrames(bytes) : [];
    replayFrames = normalizeReplayFrames(decodedFrames.length > 0 ? decodedFrames : createDemoReplay(vehicleId));
  } catch (error) {
    replayFrames = normalizeReplayFrames(createDemoReplay(vehicleId));
    state = appendEvent(state, {
      severity: 'error',
      code: 'replay_load',
      message: error instanceof Error ? error.message : String(error),
      timestampMs: Date.now()
    });
  }
  replayCursorMs = 0;
  replayPlaying = false;
  mode = 'replay';
  state = createInitialVehicleState(vehicleId);
  postConnection({ mode: 'replay', status: 'connected', url: 'replay://memory', message: 'replay loaded' });
  postReplay();
  postState();
  postPlotState(true);
}

function playReplay(): void {
  if (replayFrames.length === 0) {
    loadReplay();
  }

  replayPlaying = true;
  postReplay();
  let lastTickMs = Date.now();
  clearTimer(replayTimer);
  replayTimer = setInterval(() => {
    const nowMs = Date.now();
    replayCursorMs += (nowMs - lastTickMs) * replaySpeed;
    lastTickMs = nowMs;
    seekReplay(replayCursorMs, true);

    if (replayCursorMs >= replayDurationMs(replayFrames)) {
      pauseReplay();
    }
  }, 50);
}

function pauseReplay(): void {
  replayPlaying = false;
  clearTimer(replayTimer);
  replayTimer = null;
  postReplay();
}

function seekReplay(cursorMs: number, fromPlayback = false): void {
  replayCursorMs = Math.max(0, Math.min(cursorMs, replayDurationMs(replayFrames)));
  const frames = framesThroughCursor(replayFrames, replayCursorMs);
  state = createInitialVehicleState(vehicleId);
  plotSeries = new Map();
  for (const frame of frames) {
    state = applyGcsFrame(state, frame);
    updatePlotSeries(frame);
  }

  if (!fromPlayback) {
    pauseReplay();
  }

  postReplay();
  postState();
  postPlotState(true);
}

function startStaleTimer(): void {
  staleTimer = setInterval(() => {
    state = refreshStaleTopics(state);
    postState();
  }, 500);
}

function postState(): void {
  ctx.postMessage({ type: 'state', state });
}

function postConnection(connection: ConnectionState): void {
  ctx.postMessage({ type: 'connection', connection });
}

function postCatalog(catalog: TopicCatalog): void {
  ctx.postMessage({ type: 'topicCatalog', catalog });
}

function postReplay(): void {
  ctx.postMessage({
    type: 'replay',
    replay: {
      loaded: replayFrames.length > 0,
      playing: replayPlaying,
      cursorMs: replayCursorMs,
      durationMs: replayDurationMs(replayFrames),
      speed: replaySpeed,
      frameCount: replayFrames.length
    }
  });
}

function resetPlotState(post = true): void {
  plotCatalog = createPlotPacketCatalog(vehicleId);
  plotSeries = new Map();
  lastPlotPostMs = 0;
  if (post) {
    postPlotState(true);
  }
}

function updatePlotSeries(frame: GcsFrame): void {
  for (const update of extractPlotSeriesUpdates(frame)) {
    const key = plotSeriesKey(update.packetKey, update.field.path);
    const current =
      plotSeries.get(key) ??
      ({
        key,
        packetKey: update.packetKey,
        topic: update.topic,
        schema: update.schema,
        packetLabel: update.packetLabel,
        fieldPath: update.field.path,
        fieldLabel: update.field.label,
        units: update.field.units,
        valueType: update.field.valueType,
        samples: [],
        lastValue: null,
        updatedAtMs: 0
      } satisfies PlotSeries);

    current.samples = [...current.samples, { timeMs: update.timeMs, value: update.value }].slice(-MAX_PLOT_SAMPLES);
    current.lastValue = update.value;
    current.updatedAtMs = Date.now();
    plotSeries.set(key, current);
  }
}

function postPlotState(force = false): void {
  const nowMs = Date.now();
  if (!force && nowMs - lastPlotPostMs < PLOT_POST_INTERVAL_MS) {
    return;
  }

  lastPlotPostMs = nowMs;
  const packets = mergePlotPackets();
  ctx.postMessage({
    type: 'plotState',
    plotState: {
      packets,
      series: [...plotSeries.values()].sort((a, b) => a.key.localeCompare(b.key)),
      updatedAtMs: nowMs
    }
  });
}

function mergePlotPackets(): PlotPacketDefinition[] {
  const packets = new Map<string, PlotPacketDefinition>();

  for (const packet of plotCatalog) {
    packets.set(packet.key, { ...packet, fields: [...packet.fields], active: false, samples: 0 });
  }

  for (const series of plotSeries.values()) {
    const packet =
      packets.get(series.packetKey) ??
      ({
        key: series.packetKey,
        topic: series.topic,
        schema: series.schema,
        label: series.packetLabel,
        source: 'live',
        fields: [],
        active: false,
        samples: 0
      } satisfies PlotPacketDefinition);

    packet.active = true;
    packet.samples += series.samples.length;
    if (!packet.fields.some((field) => field.path === series.fieldPath)) {
      packet.fields.push({
        path: series.fieldPath,
        label: series.fieldLabel,
        units: series.units,
        valueType: series.valueType
      });
    }
    packets.set(series.packetKey, packet);
  }

  return [...packets.values()].sort((a, b) => {
    if (a.active !== b.active) {
      return a.active ? -1 : 1;
    }
    if (a.source !== b.source) {
      return a.source.localeCompare(b.source);
    }
    return a.label.localeCompare(b.label);
  });
}

function clearTimer(timer: ReturnType<typeof setInterval> | null): void {
  if (timer) {
    clearInterval(timer);
  }
}
