// The Web Worker of the browser simulator: runs the firmware module (the `wasm` board) off the page,
// with the host of printhor-hwi_wasm (printhor-sim.js, copied next to it by the build). The page
// talks to it with messages:
//
// - to the worker: {type: "start", bytes, eeprom, logLevel, telemetryMs}, {type: "serial", port,
//   bytes}, {type: "log-level", level}
// - from the worker: {type: "started"}, {type: "serial", port, bytes}, {type: "log", level, text},
//   {type: "telemetry", json}, {type: "eeprom", bytes}, {type: "reset", stop}, {type: "crash",
//   message}
//
// A reset or a crash ends the worker's simulator: the page starts a new worker for the next run.

import { startSimulator } from "./printhor-sim.js";

let sim = null;
let telemetryTimer = null;

function finished() {
  if (telemetryTimer !== null) clearInterval(telemetryTimer);
  telemetryTimer = null;
  sim = null;
}

async function start(message) {
  try {
    sim = await startSimulator(
      message.bytes,
      {
        serialOut: (port, bytes) => self.postMessage({ type: "serial", port, bytes }, [bytes.buffer]),
        log: (level, text) => self.postMessage({ type: "log", level, text }),
        telemetry: (json) => self.postMessage({ type: "telemetry", json }),
        eepromStore: (bytes) => self.postMessage({ type: "eeprom", bytes }, [bytes.buffer]),
        reset: (stop) => {
          finished();
          self.postMessage({ type: "reset", stop });
        },
        crash: (error) => {
          finished();
          self.postMessage({ type: "crash", message: String(error?.message ?? error) });
        },
      },
      { eeprom: message.eeprom ?? undefined, logLevel: message.logLevel ?? 3 },
    );
    telemetryTimer = setInterval(() => sim?.requestTelemetry(), message.telemetryMs ?? 100);
    self.postMessage({ type: "started" });
  } catch (error) {
    finished();
    self.postMessage({ type: "crash", message: String(error?.message ?? error) });
  }
}

self.onmessage = (event) => {
  const message = event.data;
  switch (message.type) {
    case "start":
      start(message);
      break;
    case "serial":
      sim?.serialIn(message.port, message.bytes);
      break;
    case "log-level":
      sim?.setLogLevel(message.level);
      break;
  }
};
