# MaSzyna Hardware Protocol v2 - Arduino client

Client library for **MHPv2** (also known as UART v2), the protocol the
[MaSzyna](https://github.com/MaSzyna-EU07/maszyna) railway simulator uses to talk to external
hardware: driving desks, indicator panels, gauges, radio panels and complete simulator cabs.

Unlike the old UART v1 layout, nothing here is hard coded to a byte offset. A controller says which
symbols it wants by name, the simulator answers with short session handles, and from then on only
the values that were asked for travel over the wire.

The protocol specification lives in the simulator repository:
`docs/hardware_protocol_v2.txt` (English) and `docs/hardware_protocol_v2_pl.txt` (Polish).

## What the library does for you

* COBS framing with a CRC32C protected header, so a corrupted or half received frame is dropped, never misread
* the whole handshake: HELLO, WELCOME, symbol resolution, subscriptions, initial snapshot, DEVICE_READY
* automatic reconnection - unplug the USB cable, plug it back in, everything is re-resolved and re-subscribed on its own
* state cache with per value quality, so a gauge can tell "no data" from "does not apply to this locomotive" from a real zero
* discrete commands with acknowledgement and retransmission, and duplicate safe retries
* continuous controls with their own sequence numbers, so a late packet cannot undo a newer position
* input helpers: switch baseline on connect, edge detection, analogue deadband and rate limiting
* a text log: lines the controller sends land in the simulator log and in its debug panel
* diagnostic routines: the controller lists the procedures it offers, the operator starts one from the debug panel, and the routine can put a message box on the simulator screen and read back which button was pressed
* link statistics matching what the simulator shows in its debug panel
* no dynamic allocation, no blocking calls, no timers or interrupts of its own

## Supported boards

Anything with a `Stream` (a hardware serial port) and a C++11 compiler: Uno, Nano, Mega, Leonardo,
ESP32, ESP8266, RP2040, STM32, Teensy, SAMD. On an Uno the library and a small sketch fit in about
800 bytes of RAM with the tuned limits shown below; on a Mega the defaults are comfortable.

## Installation

Copy this folder into your Arduino `libraries` directory, or add it as a submodule and point the IDE
at it. Then:

```cpp
#include <MHPv2.h>
```

## Simulator side

Add one entry per controller to `eu07.ini`:

```
uart2 COM4 115200
```

Diagnostics for every link show up in the simulator debug panel, section **Hardware Protocol v2**.

## Quick start

```cpp
#include <MHPv2.h>

MHPClient mhp(Serial1);

uint8_t stVelocity, cmdBrake, cmdHorn;

void setup()
{
    Serial1.begin(115200);

    stVelocity = mhp.subscribeState("state.velocity", MHP_PERIODIC_OR_CHANGE, 50, 0.2f);
    cmdBrake   = mhp.addCommand("command.trainbrakeset");
    cmdHorn    = mhp.addCommand("command.horn");

    mhp.begin("EU07 Main Desk", "cab.main");
}

void loop()
{
    mhp.poll();

    if (mhp.ready()) {
        mhp.control(cmdBrake, mhpScale(analogRead(A0), 0, 1023, 0.0f, 1.0f));
        mhp.button(cmdHorn, digitalRead(2) == LOW);
    }

    analogWrite(5, mhp.isValid(stVelocity)
        ? (int)mhpScale((long)mhp.getFloat(stVelocity), 0, 160, 0.0f, 255.0f)
        : 0);
}
```

`poll()` must be called as often as possible and never blocks. Everything else is optional.

## API

### Registering symbols (before `begin()`)

| Call | Meaning |
| --- | --- |
| `subscribeState(name, mode, periodMs, deadband)` | state symbol the simulator should push to us |
| `addState(name)` | state symbol resolved but not subscribed |
| `addCommand(name)` | command symbol for `sendCommand()` / `setControl()` |

All three return a symbol id, or `MHP_INVALID_SYMBOL` if the table is full. Names must stay valid
for the lifetime of the program - string literals are the normal case.

Subscription modes: `MHP_PERIODIC`, `MHP_ON_CHANGE`, `MHP_PERIODIC_OR_CHANGE`. The deadband is
absolute and in the unit of the symbol, so `0.01f` on `state.pipe_pressure` means "tell me about
changes of 0.01 bar or more".

### Reading state

| Call | Meaning |
| --- | --- |
| `getFloat(sym)` / `getLong(sym)` / `getBool(sym)` | last received value |
| `quality(sym)` | `MHP_QUALITY_VALID`, `STALE`, `UNAVAILABLE`, `INVALID`, `NOT_APPLICABLE` |
| `isValid(sym)` | quality is VALID |
| `isApplicable(sym)` | the symbol means something on the current vehicle |
| `value(sym)` | the whole `MHPValue` (number, wire type, quality) |

Check the quality before driving a gauge. `state.hv_voltage` on a diesel locomotive comes back as
`NOT_APPLICABLE`, not as 0 V - park the needle instead of showing zero.

### Driving the simulator

| Call | Meaning |
| --- | --- |
| `sendCommand(sym, action, p1, p2)` | discrete command, retransmitted until acknowledged |
| `sendCommandFast(sym, action, p1, p2)` | the same without acknowledgement |
| `setControl(sym, value)` | continuous control, sent immediately |
| `button(sym, pressed)` | PRESS/RELEASE on transitions only, with baseline on connect |
| `button(onSym, offSym, state)` | two position switch driving two different commands |
| `control(sym, value, deadband, minIntervalMs)` | analogue control, sent only on real movement |

Actions are `MHP_PRESS`, `MHP_RELEASE`, `MHP_REPEAT`.

`button()` deliberately does nothing the first time it is called after a connection: the position a
switch happens to be in when the desk connects is a baseline, not an event. That is what keeps a
horn from sounding when the operator plugs the USB cable in with the button pressed.

Values outside the range declared by the simulator are rejected with `OUT_OF_RANGE` rather than
clipped, and the rejection arrives in the `onError` callback.

Commands sent with one symbol, or by one `button()`, are delivered in the order they were given: the
next one goes out when the one before is acknowledged. `button()` returns `false` and tries again on
the next call when all `MHP_MAX_PENDING` slots are taken, so call it in every pass of `loop()`.

### Link

| Call | Meaning |
| --- | --- |
| `connected()` / `ready()` | session established / DEVICE_READY sent |
| `linkState()` | `MHP_LINK_HELLO`, `RESOLVING`, `SUBSCRIBING`, `READY` |
| `sessionId()`, `frameSize()` | current session |
| `silenceMs()` | milliseconds since the last valid frame |
| `statistics()` | frames, CRC and framing errors, NACKs, retransmissions, sessions, round trip time |
| `sendDiagnostics(...)` | supply voltage, temperature, overflows - shown in the simulator debug panel |
| `querySymbol(sym)` | ask for unit and range, answered through `onSymbolInfo` |

Use `silenceMs()` as an output watchdog: about two seconds without a frame means the link is gone
and gauges and lamps should go to a defined safe state.

### Diagnostics and the device log

| Call | Meaning |
| --- | --- |
| `logInfo(text)` / `logWarning` / `logError` / `logDebug` | one line to the simulator log and debug panel |
| `log(severity, text, number)` | the same with a number appended, without dragging in printf |
| `addDiagnostic(name)` | registers a routine; the name is what the operator sees in the drop down |
| `onDiagnosticRun(handler)` / `onDiagnosticCancel(handler)` | the simulator asks to start or stop a routine |
| `diagnosticActive()` / `diagnosticFunction()` | which routine, if any, is running |
| `diagnosticProgress(percent, message)` | shown live in the debug panel |
| `diagnosticFinished(success, message)` | ends the routine |
| `prompt(text, option0, option1, option2)` | asks the simulator to show a message box; without labels it shows a single OK |
| `promptPending()` / `promptAnswered()` / `promptResult()` | wait for the user, then read the button index (or `MHP_PROMPT_DISMISSED`) |

A routine must not block: `onDiagnosticRun` only arms it, and the work happens as a small state
machine ticked from `loop()`, so heartbeats keep flowing while the user takes his time. The
`ValveCalibration` example does exactly that:

```cpp
fnCalibrate = mhp.addDiagnostic("kalibruj zawory analogowe");   // in setup()

// step 1 of the state machine
if (mhp.prompt("Ustaw zawor hamulca w pozycji odciecie", "Gotowe", "Przerwij")) {
    step = WAIT_RELEASED;
}
// step 2
if (mhp.promptAnswered()) {
    if (mhp.promptResult() != 0) { mhp.diagnosticFinished(false, "przerwane"); }
    else { calibration.released = readValve(); mhp.diagnosticProgress(50, "zapisano"); step = ASK_EMERGENCY; }
}
```

The library unwinds a routine on its own if the link dies while it runs: the cancel handler is
called and the simulator sees it end as failed.

### Callbacks

`onState`, `onReady`, `onDisconnect`, `onError`, `onSymbolInfo`, `onContextChange`. All are
optional; the state cache alone is enough for most panels. `onContextChange` fires when the player
changes vehicle, which is when a generic panel may want to re-read symbol metadata.

## Memory and tuning

Define these before including the library, or as build flags:

| Macro | Default | Meaning |
| --- | --- | --- |
| `MHP_MAX_SYMBOLS` | 16 | how many symbols can be registered |
| `MHP_FRAME_SIZE` | 192 | receive and transmit buffer, and the frame size advertised in HELLO |
| `MHP_MAX_PENDING` | 4 | commands waiting for acknowledgement at the same time |
| `MHP_MAX_DIAGNOSTICS` | 4 | diagnostic routines the sketch can register |

Measured with avr-gcc 7.3 and version 1.0 of the library on a small but complete sketch (three symbols, controls and lamps):

| Board | Settings | Flash | RAM |
| --- | --- | --- | --- |
| Uno / Nano (atmega328p) | `-DMHP_FRAME_SIZE=96 -DMHP_MAX_SYMBOLS=8 -DMHP_MAX_DIAGNOSTICS=2` | 16.3 kB | 881 B |
| Mega (atmega2560) | defaults | 16.5 kB | 1301 B |

The simulator negotiates the frame size down to whatever the device asks for, so a small buffer
costs nothing but a few more messages during symbol resolution.

## Notes on the wire

* One serial connection is one controller with one session. Several controllers each get their own `uart2` entry.
* 115200 baud is plenty for a small panel; 1000000 suits a full desk with a fast board.
* An AVR at 16 MHz (Uno, Nano, Mega, with a CH340 or a 16U2 as the USB converter) runs best at **250000**: its UART divides that rate out exactly, while 115200 comes out 2.1% off.
* An AVR core buffers only 64 received bytes. That is 5.5 ms at 115200, 2.5 ms at 250000 and 0.6 ms at 1000000, so call `poll()` more often than that, or enlarge the buffer with the build flag `-DSERIAL_RX_BUFFER_SIZE=256`. A sketch which is late loses frames, seen as `crcErrors` and `lengthErrors` in `statistics()`; the library recovers from it, but the gauges move less smoothly.
* Opening the port resets most boards (the DTR line), so a desk is ready one to three seconds after **Connect** in the simulator.
* Send analogue controls at 20-50 Hz and buttons on events. Unchanged values should not be sent at all - `control()` and `button()` already take care of that.
* Store symbol **names** in your configuration, never handles. Handles only live as long as a session.

## Examples

| Sketch | What it shows |
| --- | --- |
| `MinimalDesk` | the smallest useful controller: one lever, one button, one lamp |
| `IndicatorPanel` | receive only panel with PWM gauges, quality handling and an output watchdog |
| `DrivingDesk` | full desk: master controller, brakes, reverser, switches, lamps, device diagnostics |
| `AlerterButton` | safety panel: debounced acknowledgement button, alerter and SHP lamps, buzzer |
| `ValveCalibration` | diagnostic routines: brake valve calibration with message boxes and EEPROM, plus a lamp test |
| `LinkDiagnostics` | prints link state, counters and round trip time to the USB port |

## Licence

Mozilla Public License 2.0, the same as the simulator.
