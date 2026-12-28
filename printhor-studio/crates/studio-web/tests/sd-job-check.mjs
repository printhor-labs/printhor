// The job of the SD card (Verify and adjust) end to end: Studio in headless Chrome, its serial port
// wired to the native simulator, with a copy of the SD card image of the repository:
// - the files listed, a job started from a line: read, over the line, Go on (`~`), its end;
// - the machine where the rest of the program leaves it, a job cancelled while it waits, a pause, and a line
//   where it can not begin.
// Prints what it finds (`FAIL` lines for broken expectations) and saves screenshots.
//
// Usage (Node >= 22, Chrome installed; CHROME overrides its path), on a release build:
//   (cd ../../../../printhor && cargo build --bin printhor --features with-eeprom,with-sd-card,with-print-job)
//   node sd-job-check.mjs <dist> <the simulator, target/debug/printhor> <screenshots dir>

import { spawn } from "node:child_process";
import { copyFileSync, mkdirSync, mkdtempSync, readFileSync, writeFileSync } from "node:fs";
import { createServer } from "node:http";
import { tmpdir } from "node:os";
import { extname, join, normalize } from "node:path";
import { fileURLToPath } from "node:url";

const [dist, simulator, outDir] = process.argv.slice(2);
if (!dist || !simulator || !outDir) {
  console.error("usage: node sd-job-check.mjs <dist> <simulator> <screenshots dir>");
  process.exit(2);
}
mkdirSync(outDir, { recursive: true });
const work = mkdtempSync(join(tmpdir(), "sd-job-"));
const sleep = (ms) => new Promise((r) => setTimeout(r, ms));
let failures = 0;
function expect(label, value, ok) {
  if (!ok) failures++;
  console.log(`${ok ? "ok  " : "FAIL"} ${label}: ${typeof value === "string" ? value : JSON.stringify(value)}`);
}

// The simulator: its serial port 1 is its standard input and output
copyFileSync(fileURLToPath(new URL("../../../../data/sdcard.img", import.meta.url)), join(work, "sdcard.img"));
const sim = spawn(simulator, [], {
  env: { ...process.env, RUST_LOG: "off", PRINTHOR_SDCARD_IMG: join(work, "sdcard.img"), PRINTHOR_EEPROM_FILE: join(work, "eeprom") },
  stdio: ["pipe", "pipe", "ignore"],
});
let said = "", toPage = () => {};
sim.stdout.on("data", (d) => { said += d; toPage(d.toString()); });
async function hears(pattern, from, timeout = 20000) {
  for (const start = Date.now(); Date.now() - start < timeout; await sleep(30)) {
    if (pattern.test(said.slice(from))) return true;
  }
  console.log(`! the simulator never said ${pattern}: ${said.slice(from)}`);
  return false;
}
async function tell(line) {
  const from = said.length;
  sim.stdin.write(line + "\n");
  await hears(/^(ok|error)/im, from);
  return said.slice(from);
}

const TYPES = { ".html": "text/html", ".js": "text/javascript", ".wasm": "application/wasm", ".json": "application/json", ".css": "text/css", ".svg": "image/svg+xml", ".png": "image/png", ".webmanifest": "application/manifest+json" };
const server = createServer((request, response) => {
  const path = normalize(decodeURIComponent(new URL(request.url, "http://x").pathname)).replace(/^[/.]+/, "") || "index.html";
  try {
    const body = readFileSync(join(dist, path));
    response.writeHead(200, { "content-type": TYPES[extname(path)] ?? "application/octet-stream" }).end(body);
  } catch {
    response.writeHead(404).end();
  }
});
await new Promise((r) => server.listen(0, "127.0.0.1", r));
const url = `http://127.0.0.1:${server.address().port}/`;

const profile = join(work, "chrome");
const chrome = spawn(process.env.CHROME || "/Applications/Google Chrome.app/Contents/MacOS/Google Chrome", [
  "--headless=new", "--remote-debugging-port=0", `--user-data-dir=${profile}`, "--no-first-run", "--hide-scrollbars",
  "--disable-gpu", "--no-default-browser-check", "--window-size=1440,1100", "--lang=en-US", "--accept-lang=en-US,en",
  ...(process.env.CHROME_ARGS || "").split(" ").filter(Boolean), "about:blank",
], { stdio: "ignore" });
function end(code) {
  chrome.kill();
  sim.kill();
  server.close();
  process.exit(code);
}
setTimeout(() => { console.log("! global timeout"); end(2); }, 180000);

let ws, nextId = 1;
const pending = new Map();
function send(method, params = {}) {
  const id = nextId++;
  ws.send(JSON.stringify({ id, method, params }));
  return new Promise((res) => pending.set(id, (msg) => {
    if (msg.error) console.log(`! ${method}: ${msg.error.message}`);
    res(msg.result);
  }));
}
for (let i = 0; !ws && i < 150; i++) {
  try {
    const port = readFileSync(join(profile, "DevToolsActivePort"), "utf8").split("\n")[0].trim();
    const page = (await (await fetch(`http://127.0.0.1:${port}/json`)).json()).find((t) => t.type === "page");
    const socket = new WebSocket(page.webSocketDebuggerUrl);
    await new Promise((res, rej) => { socket.onopen = res; socket.onerror = rej; });
    ws = socket;
  } catch {
    await sleep(100);
  }
}
ws.onmessage = (ev) => {
  const msg = JSON.parse(ev.data);
  if (msg.id) {
    pending.get(msg.id)?.(msg);
    pending.delete(msg.id);
  } else if (msg.method === "Runtime.bindingCalled") {
    sim.stdin.write(msg.params.payload);
  } else if (msg.method === "Runtime.exceptionThrown") {
    failures++;
    console.log(`FAIL exception: ${msg.params.exceptionDetails.exception?.description}`);
  }
};
async function evaluate(expression) {
  const r = await send("Runtime.evaluate", { expression, awaitPromise: true, returnByValue: true });
  return r?.exceptionDetails ? `EXCEPTION ${r.exceptionDetails.exception?.description}` : r?.result?.value;
}
async function waitFor(expression, timeout = 20000) {
  for (const start = Date.now(); Date.now() - start < timeout; await sleep(50)) {
    if ((await evaluate(expression)) === true) return true;
  }
  console.log(`! timeout waiting for: ${expression}`);
  return false;
}
async function shot(name) {
  await evaluate("document.getElementById('section-sd-job')?.scrollIntoView({ behavior: 'instant' })");
  const r = await send("Page.captureScreenshot", { format: "png" });
  writeFileSync(join(outDir, `${name}.png`), Buffer.from(r.data, "base64"));
}

/// A serial port whose other end is the simulator
const FAKE_SERIAL = `(() => {
  const port = {
    getInfo: () => ({}),
    async open() {
      this.readable = new ReadableStream({ start(c) { window.__fromBoard = (t) => c.enqueue(new TextEncoder().encode(t)); }, cancel() { window.__fromBoard = null; } });
      this.writable = new WritableStream({ write(bytes) { window.__toBoard(new TextDecoder().decode(bytes)); } });
    },
    async close() {}, async setSignals() {}, addEventListener() {}, removeEventListener() {},
  };
  Object.defineProperty(navigator, "serial", { value: { requestPort: async () => port, getPorts: async () => [port], addEventListener() {}, removeEventListener() {} } });
})()`;

await send("Page.enable");
await send("Runtime.enable");
await send("Runtime.addBinding", { name: "__toBoard" });
await send("Page.addScriptToEvaluateOnNewDocument", { source: FAKE_SERIAL });
await send("Page.navigate", { url });
await waitFor("document.querySelectorAll('.card.board').length > 0");
const spec = { schema: 1, name: "sd job", board: "skr_mini_e3_v3", profile: "skr_mini_e3_v3", purpose: "cnc", extra_features: ["cartessian-cnc", "with-print-job", "sd-card-uses-spi"] };
await evaluate(`localStorage.setItem('printhor-studio.current', ${JSON.stringify(JSON.stringify(spec))})`);
await send("Page.navigate", { url: "about:blank" });
await send("Page.navigate", { url: `${url}#/verify` });

// The card and the machine, before Studio connects
await sleep(500);
await tell("M803 S0");
const program = ["G21 G90 G54", "G53 G0 X20 Y20 Z20", "S500 M3", "G91", "G1 X5 F1200", "G1 X5", "G1 Z-5", "G1 Y10", "G90 G53 G0 Z20", "M30"];
await tell("M28 line.nc");
for (const line of program) await tell(line);
await tell("M29");
toPage = (text) => { evaluate(`window.__fromBoard?.(${JSON.stringify(text)})`); };

const label = (id) => evaluate(`document.getElementById('${id}')?.textContent.trim() ?? null`);
const click = (id) => evaluate(`(() => { const b = document.getElementById('${id}'); if (!b || b.disabled) return 'off: ' + (b ? b.title : 'missing'); b.click(); return true; })()`);
const enabled = (id) => `document.getElementById('${id}')?.disabled === false`;
/// Pressed as a person does: once it is enabled for a while, not between two commands of the page
async function press(id, timeout = 60000) {
  for (let start = Date.now(), held = 0; Date.now() - start < timeout; await sleep(80)) {
    held = (await evaluate(enabled(id))) === true ? held + 1 : 0;
    if (held > 4) return click(id);
  }
  return `off: ${await evaluate(`document.getElementById('${id}')?.title`)}`;
}
const state = (text, timeout) => waitFor(`(document.getElementById('sd-job-state')?.textContent ?? '').includes(${JSON.stringify(text)})`, timeout);
async function expectState(what, text) {
  const ok = await state(text);
  expect(what, await label("sd-job-state"), ok);
}
async function setLine(n) {
  await waitFor(enabled("sd-job-line"));
  await evaluate(`(() => { const e = document.getElementById('sd-job-line'); e.value = '${n}'; e.dispatchEvent(new Event('change', { bubbles: true })); })()`);
}
async function begins(n, text) {
  await setLine(n);
  expect(`start at the line ${n}`, await label("sd-job-start"), (await press("sd-job-start")) === true);
  await expectState(`line ${n}: "${text}"`, text);
}
async function position() {
  const from = said.length;
  sim.stdin.write("?");
  await hears(/<.*>/, from);
  return said.slice(from).match(/<([^|]*)\|MPos:([^|]*)/)?.slice(1) ?? [];
}

expect("the panel shows", await label("section-sd-job").then((t) => t?.slice(0, 40)), await waitFor("!!document.getElementById('section-sd-job')"));
if (failures) {
  console.log(await evaluate("document.body.innerText.slice(0, 1500)"));
  end(1);
}
const why = await evaluate("[...document.querySelectorAll('#section-sd-job :is(button, input, select):disabled')].filter(e => !e.title).map(e => e.id)");
expect("disabled controls without a reason", why, Array.isArray(why) && why.length === 0);
await click("verify-connect");
const connected = await waitFor(enabled("sd-job-list"));
expect("connected", await label("verify-connect"), connected);
await press("sd-job-list");
await waitFor("document.querySelectorAll('#sd-job-file option').length > 0");
const chosen = await evaluate("(() => { const s = document.getElementById('sd-job-file'); const o = [...s.options].find(o => /line\\.nc/i.test(o.textContent)); if (!o) return s.textContent; s.value = o.value; s.dispatchEvent(new Event('change', { bubbles: true })); return o.value; })()");
expect("the program listed", chosen, /line/i.test(chosen));
if (failures) {
  console.log(await evaluate("document.getElementById('section-sd-job').innerText"), "\n-- said:\n" + said);
  await shot("0-not-listed");
  end(1);
}
await setLine(8);
expect("not homed: why", await evaluate("document.getElementById('sd-job-start').title"), (await evaluate(enabled("sd-job-start"))) === false);
await shot("1-ready");
expect("homing", "", (await press("verify-head-home")) === true);
await waitFor(enabled("sd-job-start"), 60000);

await begins(8, "The tool is over the line");
await sleep(400);
const over = await position();
expect("over the line, up", over, /^30\.000,20\.000/.test(over[1] ?? "") && Number(over[1].split(",")[2]) > 20);
expect("the rest of the page waits", await evaluate("document.getElementById('verify-head-home').title"), (await evaluate(enabled("verify-head-home"))) === false);
await shot("2-over-the-line");
await click("sd-job-go");
await expectState("it ends", "The job ended");
await sleep(500);
const last = await position();
expect("where the program ends", last, last[1] === "30.000,30.000,20.000");

await begins(8, "The tool is over the line");
await click("sd-job-cancel");
await expectState("cancelled", "The job was cancelled");
await sleep(700);
const cancelled = await position();
expect("nothing moves after it", cancelled, cancelled[0]?.startsWith("Idle"));
await begins(40, "It can not begin at that line");
await shot("3-refused");

// A whole job, paused
await begins(1, "running");
await click("sd-job-pause");
expect("paused, or over already", await label("sd-job-state"), (await state("The job is paused", 5000)) || (await state("The job ended", 1000)));
if (await evaluate(enabled("sd-job-pause"))) await click("sd-job-pause");
await expectState("it ends too", "The job ended");
await sleep(500);
expect("where it ends", await position(), (await position())[1] === "30.000,30.000,20.000");
console.log(failures ? `${failures} failures` : "all as expected");
end(failures ? 1 : 0);
