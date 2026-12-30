// The host of the browser simulator of printhor (printhor-hwi_wasm): runs the firmware module
// (`printhor.wasm`, built with `--target wasm32-unknown-unknown --features wasm...`) on the event
// loop of the page, of a Web Worker or of Node.
//
// The module has a plain WebAssembly interface (see `src/host.rs`): this host gives it a clock and
// timers, polls its executor when it pends, and hands over what it sends out (serial bytes, log
// lines, telemetry, EEPROM content) to the callbacks.
//
//   const sim = await startSimulator(wasmBytes, {
//     serialOut(port, bytes) {}, log(level, text) {}, telemetry(json) {},
//     eepromStore(bytes) {}, reset(stop) {}, crash(error) {},
//   }, { eeprom, logLevel });
//   sim.serialIn(PORT_USB, new TextEncoder().encode("M115\n"));
//   sim.requestTelemetry();
//   sim.stop();
//
// The callbacks may call the simulator back (e.g. answer a line): what they send is passed to the
// module once its current call returns (the module is never reentered).

/** The serial ports of the board */
export const PORT_USB = 0;
export const PORT_1 = 1;
export const PORT_2 = 2;

/** Log levels of the `log` callback */
export const LOG_LEVELS = ["off", "error", "warn", "info", "debug", "trace"];

const now = () => (globalThis.performance ? performance.now() : Date.now());

/**
 * Instantiates the firmware module and starts it.
 * @param {BufferSource} wasmBytes the module
 * @param {object} callbacks serialOut(port, Uint8Array), log(level, string), telemetry(string),
 *   eepromStore(Uint8Array), reset(stop: boolean), crash(Error): every one optional
 * @param {{eeprom?: Uint8Array, logLevel?: number}} options the EEPROM content of a previous run,
 *   the most verbose log level handed over (3: info)
 */
export async function startSimulator(wasmBytes, callbacks = {}, options = {}) {
  const cb = callbacks;
  const decoder = new TextDecoder();
  let exports = null;
  let memory = null;
  let stopped = false;
  // Calls into the module in progress: the host never reenters it
  let depth = 0;
  const deferred = [];
  let pollScheduled = false;
  let alarmTimer = null;

  // An immediate turn of the event loop (not a microtask: a task that yields again must let the
  // timers and the messages in)
  const channel = new MessageChannel();
  channel.port1.onmessage = () => {
    pollScheduled = false;
    call(() => exports.printhor_poll());
  };
  const schedulePoll = () => {
    if (!pollScheduled && !stopped) {
      pollScheduled = true;
      channel.port2.postMessage(null);
    }
  };

  const bytesAt = (ptr, len) => new Uint8Array(memory.buffer, ptr, len).slice();

  /** Runs `f` into the module, then what the callbacks deferred; a trap stops the simulator */
  function call(f) {
    if (stopped || !exports) return undefined;
    depth++;
    let result;
    try {
      result = f();
    } catch (error) {
      depth--;
      halt();
      cb.crash?.(error);
      return undefined;
    }
    depth--;
    while (depth === 0 && deferred.length > 0 && !stopped) {
      deferred.shift()();
    }
    return result;
  }

  /** Runs `f` into the module now, or once its current call returns */
  function enter(f) {
    if (depth > 0) {
      deferred.push(() => call(f));
    } else {
      call(f);
    }
  }

  function halt() {
    stopped = true;
    if (alarmTimer !== null) clearTimeout(alarmTimer);
    alarmTimer = null;
    channel.port1.onmessage = null;
    channel.port1.close();
    channel.port2.close();
  }

  const imports = {
    printhor: {
      now_us: () => now() * 1000,
      pend: () => schedulePoll(),
      set_alarm: (atUs) => {
        if (alarmTimer !== null) clearTimeout(alarmTimer);
        alarmTimer = null;
        if (atUs < 0 || stopped) return;
        const delayMs = Math.max(0, (atUs - now() * 1000) / 1000);
        alarmTimer = setTimeout(() => {
          alarmTimer = null;
          call(() => exports.printhor_alarm());
        }, delayMs);
      },
      serial_out: (port, ptr, len) => cb.serialOut?.(port, bytesAt(ptr, len)),
      log: (level, ptr, len) => cb.log?.(level, decoder.decode(bytesAt(ptr, len))),
      telemetry: (ptr, len) => cb.telemetry?.(decoder.decode(bytesAt(ptr, len))),
      eeprom_store: (ptr, len) => cb.eepromStore?.(bytesAt(ptr, len)),
      // Out of the call of the module: the host may drop it
      reset: (stop) => {
        halt();
        setTimeout(() => cb.reset?.(stop !== 0), 0);
      },
    },
  };

  const { instance } = await WebAssembly.instantiate(wasmBytes, imports);
  exports = instance.exports;
  memory = exports.memory;

  /** Copies `bytes` into the module and calls `f(ptr, len)` */
  function withBytes(bytes, f) {
    const len = bytes.length;
    const ptr = exports.printhor_alloc(len);
    new Uint8Array(memory.buffer, ptr, len).set(bytes);
    try {
      return f(ptr, len);
    } finally {
      exports.printhor_free(ptr, len);
    }
  }

  call(() => {
    if (options.eeprom && options.eeprom.length > 0) {
      withBytes(options.eeprom, (ptr, len) => exports.printhor_eeprom_load(ptr, len));
    }
    exports.printhor_set_log_level(options.logLevel ?? 3);
    exports.printhor_start();
  });

  return {
    /** Bytes a host sends to a serial port of the board */
    serialIn(port, bytes) {
      if (bytes.length > 0) enter(() => withBytes(bytes, (ptr, len) => exports.printhor_serial_in(port, ptr, len)));
    },
    /** Asks for the state of the board and of the firmware (the `telemetry` callback) */
    requestTelemetry() {
      enter(() => exports.printhor_telemetry());
    },
    /** The most verbose log level handed over (0: none, 1: error ... 5: trace) */
    setLogLevel(level) {
      enter(() => exports.printhor_set_log_level(level));
    },
    /** Stops the simulator for good */
    stop() {
      halt();
    },
    get running() {
      return !stopped;
    },
  };
}
