<script lang="ts">
  import { afterUpdate } from 'svelte';
  import { SquareTerminal } from '@lucide/svelte';

  /** Everything the vehicle's shell has printed. */
  export let output = '';
  /** The autopilot's name, when its heartbeat has said. */
  export let autopilot = '';
  export let onSend: (text: string) => void = () => {};

  let line = '';
  let screen: HTMLPreElement | null = null;

  afterUpdate(() => {
    if (screen) screen.scrollTop = screen.scrollHeight;
  });

  function submit(event: SubmitEvent): void {
    event.preventDefault();
    onSend(line + '\n');
    line = '';
  }
</script>

<section class="panel replay-panel console-panel">
  <div class="panel-heading">
    <div>
      <h2>Console</h2>
      <p>{autopilot ? `${autopilot} shell over MAVLink` : 'Vehicle shell over MAVLink (SERIAL_CONTROL)'}</p>
    </div>
    <SquareTerminal size={20} />
  </div>
  <pre class="console-screen" bind:this={screen} aria-live="polite">{output || 'No shell output yet. PX4 answers here; ArduPilot SITL has no shell to reach.'}</pre>
  <form class="console-input" onsubmit={submit}>
    <input class="field" type="text" bind:value={line} placeholder="command, e.g. help" aria-label="Shell command" autocomplete="off" spellcheck="false" />
    <button type="submit" class="icon-button quiet">Send</button>
  </form>
</section>

<style>
  .console-screen {
    margin: 0;
    min-height: 8rem;
    max-height: 16rem;
    overflow: auto;
    padding: 0.5rem;
    font-family: ui-monospace, SFMono-Regular, Menlo, Consolas, monospace;
    font-size: 0.8rem;
    white-space: pre-wrap;
    word-break: break-word;
    background: var(--panel-inset, rgba(0, 0, 0, 0.2));
    border-radius: 6px;
  }
  .console-input {
    display: flex;
    gap: 0.5rem;
    margin-top: 0.5rem;
  }
  .console-input input {
    flex: 1;
    min-width: 0;
  }
</style>
