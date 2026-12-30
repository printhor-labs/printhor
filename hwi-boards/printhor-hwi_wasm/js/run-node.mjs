#!/usr/bin/env node
// Runs the browser simulator of printhor in Node (no browser): a check of the module, or a headless
// simulated machine.
//
//   node run-node.mjs printhor.wasm                 # the USB port on the standard input/output
//   node run-node.mjs printhor.wasm --tcp 8899      # ... and on TCP port 8899 (Pronterface: 127.0.0.1:8899)
//   node run-node.mjs printhor.wasm --send "M115" --send "G28" --wait-ok 2 --timeout 30
//        # sends the lines one by one (each after the `ok` of the previous one), then waits for the
//        # given number of extra `ok`s, prints the telemetry and exits (0, or 1 on a timeout)
//
// The log of the firmware goes to the standard error (`--log 4` for debug).

import { readFileSync } from "node:fs";
import { createServer } from "node:net";
import { startSimulator, PORT_USB } from "./printhor-sim.js";

const args = process.argv.slice(2);
const wasmPath = args.find((a) => !a.startsWith("--") && !args[args.indexOf(a) - 1]?.startsWith("--"));
const option = (name) => {
  const i = args.indexOf(name);
  return i >= 0 ? args[i + 1] : undefined;
};
const all = (name) => args.flatMap((a, i) => (a === name ? [args[i + 1]] : []));

if (!wasmPath) {
  console.error("usage: node run-node.mjs <printhor.wasm> [--tcp PORT] [--send LINE]... [--wait-ok N] [--timeout S] [--log LEVEL]");
  process.exit(2);
}

const encoder = new TextEncoder();
const decoder = new TextDecoder();
const lines = all("--send");
const scripted = lines.length > 0;
const clients = new Set();
let received = "";
let telemetry = null;

const sim = await startSimulator(
  readFileSync(wasmPath),
  {
    serialOut(port, bytes) {
      if (port !== PORT_USB) return;
      const text = decoder.decode(bytes);
      process.stdout.write(text);
      received += text;
      for (const socket of clients) socket.write(bytes);
    },
    log(level, text) {
      process.stderr.write(`[${["", "ERROR", "WARN", "INFO", "DEBUG", "TRACE"][level] ?? level}] ${text}\n`);
    },
    telemetry(json) {
      telemetry = json;
    },
    reset(stop) {
      console.error(stop ? "[host] the firmware stopped the board" : "[host] the firmware restarted the board");
      process.exit(0);
    },
    crash(error) {
      console.error("[host] the module trapped:", error);
      process.exit(3);
    },
  },
  { logLevel: Number(option("--log") ?? 3) },
);

const tcp = option("--tcp");
if (tcp) {
  createServer((socket) => {
    clients.add(socket);
    socket.on("data", (data) => sim.serialIn(PORT_USB, new Uint8Array(data)));
    socket.on("close", () => clients.delete(socket));
    socket.on("error", () => clients.delete(socket));
  }).listen(Number(tcp), "127.0.0.1", () => console.error(`[host] USB serial port on tcp://127.0.0.1:${tcp}`));
}

if (scripted) {
  const timeout = Number(option("--timeout") ?? 30) * 1000;
  const extraOks = Number(option("--wait-ok") ?? 0);
  const oks = () => (received.match(/^ok\b/gm) ?? []).length;
  const deadline = Date.now() + timeout;
  const waitOks = async (n) => {
    while (oks() < n) {
      if (Date.now() > deadline) {
        console.error(`\n[host] timeout waiting for ok #${n}`);
        sim.requestTelemetry();
        console.error(telemetry);
        process.exit(1);
      }
      await new Promise((r) => setTimeout(r, 5));
    }
  };
  // The firmware is ready when it answers (the boot takes a moment)
  await new Promise((r) => setTimeout(r, 300));
  let expected = 0;
  for (const line of lines) {
    sim.serialIn(PORT_USB, encoder.encode(line + "\n"));
    expected += 1;
    await waitOks(expected);
  }
  await waitOks(expected + extraOks);
  sim.requestTelemetry();
  console.log("\n[telemetry] " + telemetry);
  sim.stop();
  process.exit(0);
} else if (!tcp || process.stdin.isTTY !== undefined) {
  process.stdin.on("data", (data) => sim.serialIn(PORT_USB, new Uint8Array(data)));
}
