#!/usr/bin/env node
// A session of a GRBL host against the browser simulator of printhor (a CNC build), in Node: it connects
// as Universal G-code Sender does, homes, sets the work zero, and streams programs counting characters
// (the `stream.py` of GRBL: a line goes once the ones not answered yet leave room for it in the buffer of the
// machine), with a status query five times per second.
//
//   node host-session.mjs printhor.wasm [--check] [--zero X,Y,Z] program.nc...
//
// `--check`: in the check mode (`$C`), nothing moves. It ends with 1 if a line has no answer, or there
// is an answer without a line. The lines refused are listed: whether they should be is up to the program.

import { readFileSync } from "node:fs";
import { startSimulator, PORT_USB } from "./printhor-sim.js";

const args = process.argv.slice(2);
const check = args.includes("--check");
const zero = args.includes("--zero") ? args[args.indexOf("--zero") + 1] : "60,60,40";
const [wasm, ...programs] = args.filter((a, i) => !a.startsWith("--") && args[i - 1] !== "--zero");
if (!wasm || programs.length === 0) {
  console.error("usage: node host-session.mjs <printhor.wasm> [--check] [--zero X,Y,Z] <program>...");
  process.exit(2);
}

const encoder = new TextEncoder();
const decoder = new TextDecoder();
let text = "";
let onLine = () => {};
let reports = 0;
let lastReport = "";
const sim = await startSimulator(
  readFileSync(wasm),
  {
    serialOut(port, bytes) {
      if (port !== PORT_USB) return;
      text += decoder.decode(bytes);
      for (let end; (end = text.indexOf("\n")) >= 0; ) {
        const line = text.slice(0, end).trim();
        text = text.slice(end + 1);
        if (line.startsWith("<")) {
          reports += 1;
          lastReport = line;
        } else if (line) onLine(line);
      }
    },
    log(level, message) {
      if (level <= 1) console.error(`[firmware] ${message}`);
    },
    telemetry() {},
    reset() {},
    crash(error) {
      console.error("the module trapped:", error);
      process.exit(3);
    },
  },
  { logLevel: 1 },
);
const send = (data) => sim.serialIn(PORT_USB, typeof data === "string" ? encoder.encode(data) : data);
const wait = (ms) => new Promise((r) => setTimeout(r, ms));
const isAnswer = (line) => line === "ok" || line.startsWith("error:");

/// One command: its answer and what comes before it
function command(line, timeout = 60000) {
  return new Promise((resolve, reject) => {
    const said = [];
    const timer = setTimeout(() => reject(new Error(`${line}: not answered, ${JSON.stringify(said)}`)), timeout);
    onLine = (l) => {
      said.push(l);
      if (isAnswer(l)) {
        clearTimeout(timer);
        resolve(said);
      }
    };
    send(line + "\n");
  });
}

/// Waits for the machine to stand still
async function idle() {
  const from = reports;
  while (reports < from + 2 || !lastReport.startsWith("<Idle")) {
    if (lastReport.startsWith("<Alarm")) throw new Error(`in alarm: ${lastReport}`);
    await wait(20);
  }
}

/// The check mode, on or off (with a soft reset)
async function toggleCheck() {
  const said = await command("$C");
  if (said.at(-1) !== "ok") throw new Error(`$C: ${said.at(-1)}`);
}

/// Streams the lines of a program. The answers come in order, one for each line
async function stream(lines, room) {
  const pending = [];
  const refused = [];
  const surplus = [];
  let next = 0;
  let answered = 0;
  let pauses = 0;
  let quiet = Date.now();
  const cycleStarts = [];
  onLine = (l) => {
    quiet = Date.now();
    if (isAnswer(l)) {
      const line = pending.shift();
      if (line === undefined) surplus.push(l);
      else {
        answered += 1;
        if (l !== "ok") refused.push(`${line.number} ${JSON.stringify(line.text)}: ${l}`);
      }
    } else if (/Put tool|Program paused/.test(l)) {
      // The operator
      pauses += 1;
      cycleStarts.push(setTimeout(() => send("~"), 50));
    } else if (l.startsWith("ALARM")) refused.push(`${answered + 1}: ${l}`);
  };
  while (next < lines.length || pending.length > 0) {
    const used = pending.reduce((n, l) => n + l.text.length + 1, 0);
    if (next < lines.length && (pending.length === 0 || used + lines[next].length + 1 <= room)) {
      pending.push({ number: next + 1, text: lines[next] });
      send(lines[next] + "\n");
      next += 1;
      continue;
    }
    if (Date.now() - quiet > 60000) throw new Error(`line ${pending[0].number} ${pending[0].text}: not answered`);
    await wait(2);
  }
  await wait(200);
  return { answered, refused, surplus, pauses };
}

let failed = false;
await wait(300);
const poll = setInterval(() => send("?"), 200);
try {
  // The handshake: the greeting of the soft reset, and what the hosts read on connecting
  const greeting = new Promise((r) => (onLine = (l) => l.startsWith("Grbl ") && r(l)));
  send(new Uint8Array([0x18]));
  console.log(await Promise.race([greeting, wait(3000).then(() => Promise.reject(new Error("no greeting")))]));
  const settings = await command("$$");
  const info = await command("$I");
  const offsets = await command("$#");
  const modes = await command("$G");
  console.log(`${settings.length - 1} settings, ${offsets.length - 1} offsets, ${info[0]}, ${modes[0]}`);
  const room = Number(info.find((l) => l.startsWith("[OPT:"))?.match(/,(\d+)\]$/)?.[1] ?? 128);
  await command("$H");
  const [x, y, z] = zero.split(",");
  await command(`G10 L2 P1 X${x} Y${y} Z${z}`);
  // The buttons: a jog, and a zero of the work coordinates given back
  await command("$J=G21G91X5F1000");
  await command("$J=G21G91X-5F1000");
  await idle();
  for (const program of programs) {
    if (check) await toggleCheck();
    const lines = readFileSync(program, "latin1").split(/\r?\n/);
    const before = reports;
    const began = Date.now();
    const { answered, refused, surplus, pauses } = await stream(lines, room);
    console.log(
      `${program.split("/").pop()}: ${answered}/${lines.length} lines answered, ${refused.length} refused, ` +
        `${pauses} pauses, ${reports - before} reports, ${((Date.now() - began) / 1000).toFixed(1)} s`,
    );
    for (const r of refused.slice(0, 5)) console.log(`    ${r}`);
    if (surplus.length > 0 || answered !== lines.length) {
      failed = true;
      console.log(`    answers without a line: ${surplus.length}`);
    }
    // `$C` again: it ends with a soft reset
    if (check) await toggleCheck();
  }
  await wait(300);
  console.log(lastReport);
} catch (e) {
  console.error(`FAILED: ${e.message}`);
  failed = true;
}
clearInterval(poll);
process.exit(failed ? 1 : 0);
