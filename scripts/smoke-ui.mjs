// UI smoke test: load the built site in a real browser (headless Firefox) and
// check that every panel renders and that nothing unexpected is reported as
// an error.
//
// It checks only the DOM and the console, never component internals, so it
// holds whatever framework renders the page. Run after `npm run build`, with
// the same ELECTRODE_WEB_BASE_PATH the build used. In CI, Playwright's Firefox
// is installed with `npx playwright install --with-deps firefox`.
//
// Errors the page is known to report today are listed in `knownErrors`, each
// matched exactly (kind, first line of the text, reporting script). Any other
// error fails the test, and so does a known error that stops appearing, so the
// list shrinks as soon as a cause is fixed.

import { createReadStream, existsSync, statSync } from 'node:fs';
import { createServer } from 'node:http';
import { extname, join, normalize, resolve } from 'node:path';
import { firefox } from 'playwright';

const buildDir = resolve('apps/web/build');
const basePath = process.env.ELECTRODE_WEB_BASE_PATH ?? '';

// Every panel heading the default page renders (a dashboard profile hides
// some with a class, but they stay in the DOM).
const expectedPanels = [
  'Autopilot',
  'State I/O',
  'Vehicle',
  'Mocap',
  'Map',
  'Control Surfaces',
  'Manual Link',
  'HUD',
  'Replay',
  'Logging',
  'Plots',
  'Events',
  'Topics',
  'Discovery'
];

// Texts are compared after two substitutions only: the test server's origin
// becomes <site>, and a build hash in a chunk name (8 characters before .js)
// becomes *. Everything else must match exactly.
const pageScript = '<site>/_app/immutable/nodes/2.*.js';
const workerChunk = '<site>/_app/immutable/workers/chunks/*.js';
const knownErrors = [
  {
    // three.js cannot get a WebGL context in headless Firefox here; the
    // renderer logs, then throws (the page error below). Settled by CI's
    // environment: remove these three if CI's Firefox has WebGL.
    kind: 'console',
    text: 'THREE.WebGLRenderer: A WebGL context could not be created. Reason:  WebGL creation failed: ',
    source: pageScript
  },
  {
    kind: 'console',
    text: 'THREE.WebGLRenderer: THREE.WebGLRenderer: Error creating WebGL context.',
    source: pageScript
  },
  {
    kind: 'page',
    text: 'THREE.WebGLRenderer: Error creating WebGL context.',
    source: pageScript
  },
  {
    // No Zenoh router runs in the test, so the default endpoint refuses.
    kind: 'console',
    text: `[JavaScript Error: "Firefox can’t establish a connection to the server at ws://127.0.0.1:7447/." {file: "${workerChunk}" line: 1}]`,
    source: workerChunk
  },
  {
    // Upstream bug in @cognipilot/zenoh-wasm's generated glue: on a failed
    // connect, __wbg_message reads `.message` from a value that has none and
    // passes undefined on as a string. Remove when that package is fixed.
    kind: 'page',
    text: `"TypeError: can't access property "length", e is undefined" {file: "${workerChunk}" line: 1}]`,
    source: workerChunk,
    frame: '__wbg_message_fdb8e0026739d05d@'
  }
];

const contentTypes = {
  '.html': 'text/html; charset=utf-8',
  '.js': 'text/javascript',
  '.css': 'text/css',
  '.json': 'application/json',
  '.wasm': 'application/wasm',
  '.png': 'image/png',
  '.svg': 'image/svg+xml',
  '.glb': 'model/gltf-binary',
  '.ico': 'image/x-icon',
  '.woff2': 'font/woff2'
};

function fileFor(urlPath) {
  if (!urlPath.startsWith(`${basePath}/`) && urlPath !== basePath) return null;
  const relative = decodeURIComponent(urlPath.slice(basePath.length)).replace(/^\/+/, '');
  const candidate = normalize(join(buildDir, relative));
  if (!candidate.startsWith(buildDir)) return null;
  if (existsSync(candidate) && statSync(candidate).isFile()) return candidate;
  // The static adapter's single-page fallback.
  return join(buildDir, 'index.html');
}

const server = createServer((request, response) => {
  const path = new URL(request.url ?? '/', 'http://localhost').pathname;
  const file = fileFor(path);
  if (file === null) {
    response.writeHead(404).end();
    return;
  }
  response.writeHead(200, {
    'content-type': contentTypes[extname(file)] ?? 'application/octet-stream'
  });
  createReadStream(file).pipe(response);
});

await new Promise((ready) => server.listen(0, '127.0.0.1', ready));
const origin = `http://127.0.0.1:${server.address().port}${basePath}`;

function normalized(text) {
  return text
    .split(origin)
    .join('<site>')
    .replace(/([/.])[A-Za-z0-9_-]{8}\.js\b/g, '$1*.js');
}

function firstScript(text) {
  return normalized(text).match(/<site>\/[^\s"':)]+\.js/)?.[0] ?? '';
}

const observed = [];
const browser = await firefox.launch();
const problems = [];
let headings;
try {
  const page = await browser.newPage();
  page.on('console', (message) => {
    if (message.type() !== 'error') return;
    observed.push({
      kind: 'console',
      text: normalized(message.text()),
      source: normalized(message.location().url),
      stack: ''
    });
  });
  page.on('pageerror', (error) => {
    const stack = `${error.message}\n${error.stack ?? ''}`;
    observed.push({
      kind: 'page',
      text: normalized(error.message),
      source: firstScript(stack),
      stack: normalized(stack)
    });
  });
  await page.goto(`${origin}/`, { waitUntil: 'load' });
  // A page that fails to mount renders no panel at all; report that with its
  // errors rather than stopping at the timeout.
  await page
    .waitForSelector('section.panel h2', { state: 'attached', timeout: 30000 })
    .catch(() => problems.push('no panel rendered within 30 s'));
  // Let start-up work (workers, first frames) report its errors.
  await page.waitForTimeout(2000);
  headings = await page.$$eval('section.panel h2', (nodes) =>
    nodes.map((node) => node.textContent.trim())
  );
} finally {
  await browser.close();
  server.close();
}

for (const panel of expectedPanels) {
  if (!headings.includes(panel)) problems.push(`panel missing: ${panel}`);
}

const matches = (known, error) =>
  known.kind === error.kind &&
  known.text === error.text.split('\n')[0] &&
  known.source === error.source &&
  (known.frame === undefined || error.stack.includes(known.frame));

for (const error of observed) {
  if (!knownErrors.some((known) => matches(known, error))) {
    problems.push(`unexpected ${error.kind} error from ${error.source}: ${error.text}`);
  }
}
for (const known of knownErrors) {
  if (!observed.some((error) => matches(known, error))) {
    problems.push(`known ${known.kind} error no longer reported (remove it from knownErrors): ${known.text}`);
  }
}

if (problems.length > 0) {
  console.error(problems.join('\n'));
  process.exit(1);
}
console.log(
  `UI smoke: ${expectedPanels.length} panels rendered; ${observed.length} errors, all known.`
);
