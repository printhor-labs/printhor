// Drives headless Chrome over the DevTools Protocol through the browser simulator of Printhor Studio
// (the `wasm` board, printhor-hwi_wasm), end to end:
// - the board card and the Simulator tab, which shows with that board only;
// - a real build of the WebAssembly module by the local helper, run from the Flash step;
// - the panel: the state of the firmware and of the simulated hardware (flags, motion, heaters,
//   tools, pins, serial traffic) updated while it runs, the log, serial port 1, a reset;
// - the board console on the simulated USB port (M115, a move seen in the panel, the settings);
// - the relay of the helper: a raw TCP client (as Pronterface), a WebSocket client (as Universal
//   G-code Sender) and the serial device of the pseudo-terminal (Linux, macOS) reach the same port.
// Prints what it finds (`FAIL` lines for broken expectations) and saves screenshots.
//
// Usage (Node >= 22, Chrome installed; CHROME overrides its path), on a release build:
//   (cd ../dist && python3 -m http.server 8090 --bind 127.0.0.1) &
//   (cd ../../.. && cargo run --release -p studio-helper -- --port 7879 --sim-port 8898 \
//       --allow-origin http://127.0.0.1:8090 --system-toolchain) &
//   HELPER_URL=http://127.0.0.1:7879 HELPER_TOKEN=<its token> SIM_PORT=8898 \
//     node sim-check.mjs http://127.0.0.1:8090/ /tmp/sim-shots
// The first build of the module takes a minute or two.

import { spawn } from "node:child_process";
import { mkdirSync, mkdtempSync, writeFileSync, openSync, readSync, writeSync, closeSync, readFileSync } from "node:fs";
import { createConnection } from "node:net";
import { tmpdir } from "node:os";
import { join } from "node:path";

const [url, outDir] = process.argv.slice(2);
if (!url || !outDir) {
  console.error("usage: node sim-check.mjs <studio url> <screenshots dir>");
  process.exit(2);
}
const helperUrl = process.env.HELPER_URL;
const helperToken = process.env.HELPER_TOKEN;
const simPort = Number(process.env.SIM_PORT || 8899);
if (!helperUrl || !helperToken) {
  console.error("HELPER_URL and HELPER_TOKEN are needed (the helper builds the module)");
  process.exit(2);
}
mkdirSync(outDir, { recursive: true });

const chromeBin = process.env.CHROME || "/Applications/Google Chrome.app/Contents/MacOS/Google Chrome";
const profile = mkdtempSync(join(tmpdir(), "sim-check-"));
const chrome = spawn(chromeBin, [
  // A free port, Chrome's choice (told in DevToolsActivePort of the profile)
  "--headless=new", "--remote-debugging-port=0", `--user-data-dir=${profile}`,
  "--no-first-run", "--hide-scrollbars", "--disable-gpu", "--no-default-browser-check", "--window-size=1440,1000",
  "--lang=en-US", "--accept-lang=en-US,en",
  ...(process.env.CHROME_ARGS || "").split(" ").filter(Boolean),
  "about:blank",
], { stdio: "ignore" });
setTimeout(() => { console.log("! global timeout"); chrome.kill(); process.exit(2); }, Number(process.env.CHECK_TIMEOUT || 900000));

const sleep = (ms) => new Promise((r) => setTimeout(r, ms));
let ws, nextId = 1, failures = 0;
const pending = new Map();
const consoleLines = [];

async function connect() {
  for (let i = 0; i < 150; i++) {
    try {
      const port = readFileSync(join(profile, "DevToolsActivePort"), "utf8").split("\n")[0].trim();
      const targets = await (await fetch(`http://127.0.0.1:${port}/json`)).json();
      const page = targets.find((t) => t.type === "page");
      if (page) {
        ws = new WebSocket(page.webSocketDebuggerUrl);
        await new Promise((res, rej) => { ws.onopen = res; ws.onerror = rej; });
        ws.onmessage = (ev) => {
          const msg = JSON.parse(ev.data);
          if (msg.id && pending.has(msg.id)) {
            pending.get(msg.id)(msg);
            pending.delete(msg.id);
          } else if (msg.method === "Runtime.consoleAPICalled") {
            consoleLines.push(`${msg.params.type}: ${msg.params.args.map((a) => a.value ?? a.description).join(" ")}`);
          } else if (msg.method === "Runtime.exceptionThrown") {
            consoleLines.push(`exception: ${msg.params.exceptionDetails.exception?.description ?? msg.params.exceptionDetails.text}`);
          }
        };
        return;
      }
    } catch {}
    await sleep(200);
  }
  throw new Error("chrome did not start");
}

function send(method, params = {}) {
  const id = nextId++;
  ws.send(JSON.stringify({ id, method, params }));
  return new Promise((res) => pending.set(id, (msg) => {
    if (msg.error) console.log(`! ${method}: ${msg.error.message}`);
    res(msg.result);
  }));
}

async function evaluate(expression) {
  const r = await send("Runtime.evaluate", { expression, awaitPromise: true, returnByValue: true });
  if (r?.exceptionDetails) return `EXCEPTION ${r.exceptionDetails.exception?.description}`;
  return r?.result?.value;
}

async function waitFor(expression, timeout = 15000) {
  const start = Date.now();
  while (Date.now() - start < timeout) {
    if (await evaluate(expression)) return true;
    await sleep(120);
  }
  console.log(`! timeout waiting for: ${expression}`);
  return false;
}

function expect(label, value, ok) {
  if (!ok) failures++;
  console.log(`${ok ? "ok  " : "FAIL"} ${label}: ${typeof value === "string" ? value : JSON.stringify(value)}`);
}

async function shot(name) {
  const r = await Promise.race([send("Page.captureScreenshot", { format: "png" }), sleep(15000).then(() => null)]);
  if (!r) { console.log(`! screenshot ${name} timed out`); return; }
  writeFileSync(join(outDir, `${name}.png`), Buffer.from(r.data, "base64"));
  console.log(`     screenshot ${name}.png`);
}

const click = (selectorJs) => evaluate(`(() => { const el = ${selectorJs}; if (!el) return false; el.click(); return true; })()`);
const byText = (sel, text) => `[...document.querySelectorAll(${JSON.stringify(sel)})].find(e => e.textContent.includes(${JSON.stringify(text)}))`;
const text = (id) => evaluate(`document.getElementById(${JSON.stringify(id)})?.textContent ?? null`);

async function setValue(selectorJs, value) {
  return evaluate(`(() => { const el = ${selectorJs}; if (!el) return false;
    el.value = ${JSON.stringify(value)}; el.dispatchEvent(new Event('input', {bubbles:true}));
    el.dispatchEvent(new Event('change', {bubbles:true})); return true; })()`);
}

/// The lines received whole (the last one may still be on its way: a stream splits them anywhere)
const completeLines = (received) => received.split("\n").slice(0, -1);

/// Sends a line to a raw TCP client and waits for a reply line matching `pattern`
function tcpExchange(line, pattern, timeout = 8000) {
  return new Promise((resolve) => {
    const socket = createConnection({ host: "127.0.0.1", port: simPort });
    let received = "";
    const done = (value) => { clearTimeout(timer); socket.destroy(); resolve(value); };
    const timer = setTimeout(() => done(`timeout (${JSON.stringify(received.slice(-200))})`), timeout);
    socket.on("connect", () => socket.write(line + "\n"));
    socket.on("data", (d) => {
      received += d.toString();
      const hit = completeLines(received).find((l) => pattern.test(l));
      if (hit) done(hit.trim());
    });
    socket.on("error", (e) => done(`error: ${e.message}`));
  });
}

/// The same over a WebSocket (as Universal G-code Sender)
function wsExchange(line, pattern, timeout = 8000) {
  return new Promise((resolve) => {
    const socket = new WebSocket(`ws://127.0.0.1:${simPort}/`);
    let received = "";
    const done = (value) => { clearTimeout(timer); try { socket.close(); } catch {} resolve(value); };
    const timer = setTimeout(() => done(`timeout (${JSON.stringify(received.slice(-200))})`), timeout);
    socket.onopen = () => socket.send(line + "\n");
    socket.onmessage = async (e) => {
      received += typeof e.data === "string" ? e.data : Buffer.from(await e.data.arrayBuffer()).toString();
      const hit = completeLines(received).find((l) => pattern.test(l));
      if (hit) done(hit.trim());
    };
    socket.onerror = () => done("error");
  });
}

/// The same through the serial device of the pseudo-terminal (non-blocking reads)
async function ptyExchange(device, line, pattern, timeout = 8000) {
  const { constants } = await import("node:fs");
  const fd = openSync(device, constants.O_RDWR | constants.O_NOCTTY | constants.O_NONBLOCK);
  try {
    // What the simulator said before (no program had it open) is stale
    const buffer = Buffer.alloc(4096);
    for (;;) {
      try { if (readSync(fd, buffer) <= 0) break; } catch { break; }
    }
    writeSync(fd, line + "\n");
    let received = "";
    const start = Date.now();
    while (Date.now() - start < timeout) {
      try {
        const n = readSync(fd, buffer);
        if (n > 0) received += buffer.subarray(0, n).toString();
      } catch {}
      const hit = completeLines(received).find((l) => pattern.test(l));
      if (hit) return hit.trim();
      await sleep(20);
    }
    return `timeout (${JSON.stringify(received.slice(-200))})`;
  } finally {
    closeSync(fd);
  }
}

try {
  await connect();
  await send("Runtime.enable");
  await send("Page.enable");
  await send("Page.navigate", { url });
  await waitFor("document.querySelectorAll('.card.board').length > 0", 30000);

  // The board card, and its tab: only with that board
  const card = await evaluate("document.getElementById('board-wasm')?.textContent ?? ''");
  expect("the simulator board card", card, card.includes("Browser simulator") && card.includes("Browser simulator"));
  expect("no simulator tab before", await evaluate("!!document.getElementById('step-simulator')"), !(await evaluate("!!document.getElementById('step-simulator')")));
  await click("document.getElementById('board-wasm')");
  await sleep(200);
  expect("the simulator tab with its board", await evaluate("!!document.getElementById('step-simulator')"), await evaluate("!!document.getElementById('step-simulator')"));
  await shot("01-board");

  // An FDM printer
  await evaluate("location.hash = '#/purpose'");
  await waitFor("document.querySelectorAll('.choice-card').length > 0");
  await click(byText(".choice-card", "FDM 3D printer"));
  await sleep(300);

  // The build of the helper
  await evaluate("location.hash = '#/review/build'");
  await waitFor("document.getElementById('helper-connect')");
  await sleep(900);
  await setValue("document.getElementById('helper-address')", helperUrl);
  await setValue("document.getElementById('helper-token')", helperToken);
  await click("document.getElementById('helper-connect')");
  const connected = await waitFor("document.getElementById('helper-build')", 20000);
  expect("connected to the helper", connected, connected);
  await waitFor("!document.getElementById('helper-build').disabled", 20000);
  const blocker = await evaluate("document.getElementById('helper-build').title");
  if (blocker) console.log(`     build button: ${blocker}`);
  await click("document.getElementById('helper-build')");
  const t0 = Date.now();
  await waitFor("document.getElementById('build-state') && document.getElementById('build-state').textContent !== 'Building'", 900000);
  const state = await text("build-state");
  const last = await evaluate("[...document.querySelectorAll('#build-log div')].slice(-3).map(d => d.textContent).join(' / ')");
  expect(`the module built (${Math.round((Date.now() - t0) / 1000)} s)`, `${state}: ${last}`, state === "Built");
  await waitFor("(document.querySelector('.build-result')?.textContent || '').includes('loaded')", 60000);

  // The Flash step: run it
  await evaluate("location.hash = '#/flash'");
  const runCard = await waitFor("document.getElementById('sim-run')", 15000);
  expect("the Flash step offers to run it", await evaluate("[...document.querySelectorAll('.panel-head h2')].map(h => h.textContent).join(' | ')"), runCard);
  await shot("02-flash");
  await click("document.getElementById('sim-run')");
  await waitFor("location.hash === '#/simulator'", 5000);
  const running = await waitFor("document.getElementById('sim-state-badge')?.textContent === 'running'", 20000);
  expect("the simulator runs", await text("sim-state-badge"), running);

  // The panel: the state updates while it runs
  await waitFor("document.getElementById('sim-flags')?.textContent.includes('SYS_READY')", 20000);
  expect("event flags", await text("sim-flags"), (await text("sim-flags") || "").includes("SYS_READY"));
  const up1 = await text("sim-uptime");
  await sleep(1500);
  const up2 = await text("sim-uptime");
  expect("the uptime moves", `${up1} → ${up2}`, up1 !== up2 && /\d:\d\d:\d\d/.test(up2 || ""));
  const pins = await evaluate("[...document.querySelectorAll('#sim-pins .sim-pin')].map(p => p.textContent.trim())");
  expect("pins", pins.join(" "), ["X_EN", "X_STOP", "X_STEP", "X_DIR", "PS_ON"].every((p) => pins.includes(p)));
  const heaters = await evaluate("[...document.querySelectorAll('#sim-heaters tbody tr')].map(r => r.textContent).join(' | ')");
  expect("heaters", heaters, heaters.includes("hot-end") && heaters.includes("bed"));
  // The tools: the active one, and the probe as a BLTouch (its state, not a PWM)
  const tools = await evaluate("[...document.querySelectorAll('#sim-tools tbody tr')].map(r => r.textContent).join(' | ')");
  const activeTool = await text("sim-active-tool");
  expect("tools: the active one and the probe", `${activeTool} / ${tools}`, (activeTool || "").includes("T0") && tools.includes("BLTouch"));
  await shot("03-panel");

  // The relay: attached by itself with the helper connected
  const attached = await waitFor("!!document.getElementById('sim-hosts-addresses')", 10000);
  expect("relayed by the helper", await evaluate("document.getElementById('sim-hosts-addresses')?.textContent"), attached);
  expect("a TCP client (Pronterface)", await tcpExchange("M105", /^ok T:/), /^ok T:/.test(await tcpExchange("M105", /^ok T:/)));
  const wsReply = await wsExchange("M115", /FIRMWARE_NAME/);
  expect("a WebSocket client (Universal G-code Sender)", wsReply, wsReply.includes("Browser simulator"));
  const device = await evaluate("[...document.querySelectorAll('#sim-hosts-addresses code')].map(c => c.textContent).find(t => t.startsWith('/dev/'))");
  if (device) {
    const ptyReply = await ptyExchange(device, "M105", /^ok T:/);
    expect(`the serial device ${device}`, ptyReply, /^ok T:/.test(ptyReply));
  } else {
    console.log("     (no serial device: Windows, or the helper could not open one)");
  }

  // The board console on the simulated USB port: identify, a move seen in the panel
  await evaluate("location.hash = '#/flash/console'");
  await waitFor("document.getElementById('flash-open-console')", 10000);
  await click("document.getElementById('flash-open-console')");
  await waitFor("document.getElementById('console-connect')", 10000);
  await sleep(600);
  await click("document.getElementById('console-connect')");
  const identified = await waitFor("(document.getElementById('console-firmware')?.textContent || '').includes('Browser simulator')", 15000);
  expect("the console identifies the firmware", await evaluate("document.getElementById('console-firmware')?.textContent"), identified);
  for (const line of ["G28", "G1 X60 Y80 Z15 F6000", "M400", "M104 S80"]) {
    await setValue("document.getElementById('console-command')", line);
    await evaluate("document.getElementById('console-command').form.requestSubmit()");
    await sleep(150);
  }
  await waitFor("[...document.querySelectorAll('#console-log div')].filter(d => d.textContent.startsWith('ok')).length >= 3", 60000);
  await shot("04-console");
  await evaluate("location.hash = '#/simulator'");
  const moved = await waitFor("(() => { const rows = [...document.querySelectorAll('#section-sim-motion tbody tr')].map(r => [...r.children].map(c => c.textContent)); const x = rows.find(r => r[0] === 'X'); const y = rows.find(r => r[0] === 'Y'); return x && y && x[1] === '60.00' && y[1] === '80.00'; })()", 30000);
  expect("the move seen in the panel", await evaluate("[...document.querySelectorAll('#section-sim-motion tbody tr')].map(r => r.textContent).join(' | ')"), moved);
  const heating = await waitFor("[...document.querySelectorAll('#sim-heaters tbody tr')].some(r => r.textContent.includes('hot-end') && r.textContent.includes('80') && r.textContent.includes('on'))", 10000);
  expect("the hot-end heating", await evaluate("[...document.querySelectorAll('#sim-heaters tbody tr')].map(r => r.textContent).join(' | ')"), heating);
  // The end-stops released, as the head left them (the pins follow the head, not the last reading)
  const pressed = await evaluate("[...document.querySelectorAll('#sim-pins .sim-pin.on')].map(p => p.textContent.trim()).join(' ')");
  expect("the end-stop pins released away from home", pressed, !/[XYZ]_STOP/.test(pressed || ""));
  const head = await evaluate("document.querySelector('.sim-top .sim-head')?.getAttribute('cx')");
  expect("the head in the top view", head, Number(head) > 55 && Number(head) < 65);
  // The homing probed with the BLTouch, and stowed it
  expect("the probe stowed after the homing", await text("sim-probe-state"), (await text("sim-probe-state")) === "stowed");
  await shot("05-panel-moved");

  // Serial port 1: a host of its own
  await setValue("document.getElementById('sim-port1-command')", "M105");
  await evaluate("document.getElementById('sim-port1-command').form.requestSubmit()");
  const port1 = await waitFor("[...document.querySelectorAll('#sim-port1-log div')].some(d => d.textContent.startsWith('ok T:'))", 10000);
  expect("serial port 1", await evaluate("[...document.querySelectorAll('#sim-port1-log div')].map(d => d.textContent).join(' / ')"), port1);
  const traffic = await evaluate("document.querySelector('#section-sim-serial tbody')?.textContent");
  expect("serial traffic counted", traffic, /lines/.test(traffic || ""));
  for (const [section, name] of [["section-sim-tools", "05a-tools"], ["section-sim-pins", "05b-pins"], ["section-sim-hosts", "05c-hosts"], ["section-sim-log", "05d-log"]]) {
    await evaluate(`document.getElementById(${JSON.stringify(section)})?.scrollIntoView({ block: "start" })`);
    await sleep(400);
    await shot(name);
  }

  // The log, and a reset (from the panel): the board starts again, the console stays
  expect("the firmware log", await evaluate("document.querySelectorAll('#sim-log-lines div').length + ' lines'"), (await evaluate("document.querySelectorAll('#sim-log-lines div').length")) > 5);
  await click("document.getElementById('sim-reset')");
  const restarted = await waitFor("document.getElementById('sim-state-badge')?.textContent === 'running' && document.querySelector('#section-sim-state .facts')?.textContent.includes('Restarts1')", 20000);
  expect("a reset", await evaluate("document.querySelector('#section-sim-state .facts')?.textContent"), restarted);
  await sleep(1500);
  const homed = await evaluate("[...document.querySelectorAll('#section-sim-motion tbody tr')].map(r => r.textContent).join(' | ')");
  expect("the board starts again (its position lost)", homed, !homed.includes("60.00"));
  await shot("06-reset");

  // M500 keeps the settings in the browser
  await evaluate("location.hash = '#/flash/console'");
  await waitFor("document.getElementById('console-command') && !document.getElementById('console-command').disabled", 10000);
  await setValue("document.getElementById('console-command')", "M500");
  await evaluate("document.getElementById('console-command').form.requestSubmit()");
  await evaluate("location.hash = '#/simulator'");
  const saved = await waitFor("(document.querySelector('#section-sim-state .facts')?.textContent || '').includes('saved in this browser')", 10000);
  expect("M500 saved in the browser", await evaluate("document.querySelector('#section-sim-state .facts')?.textContent"), saved);

  // Stop: the console loses its port
  await click("document.getElementById('sim-stop')");
  await waitFor("document.getElementById('sim-state-badge')?.textContent === 'stopped'", 5000);
  expect("stopped", await text("sim-state-badge"), (await text("sim-state-badge")) === "stopped");
  await shot("07-stopped");
} catch (error) {
  failures++;
  console.log(`FAIL exception: ${error?.stack ?? error}`);
} finally {
  const exceptions = consoleLines.filter((l) => l.startsWith("exception") || l.startsWith("error"));
  if (exceptions.length > 0) {
    console.log("page errors:");
    for (const line of exceptions.slice(0, 20)) console.log(`  ${line}`);
  }
  chrome.kill();
  console.log(failures === 0 ? "all checks passed" : `${failures} check(s) failed`);
  process.exit(failures === 0 ? 0 : 1);
}
