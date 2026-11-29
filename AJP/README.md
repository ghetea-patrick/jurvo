# Jurvo AJP

**Absolute Jurvo Protocol** is a compact serial command protocol for controlling configured servos and invoking registered C++ functions on Arduino.

AJP is designed around a small command language, fixed-capacity registries, and a sequential runtime. Commands arrive as a character stream, are parsed until their terminating semicolon, and are then scheduled in the order they were received.

The syntax is intentionally readable. A movement command describes the target, the servo, and optionally how the movement should be performed. Metadata queries use object-style attributes. Functions and movement profiles are registered by the sketch.

> [!NOTE]
> This README describes the AJP 2.0.0 implementation in this folder. The header is the source of truth for compile-time limits and public declarations.

## Contents

- [Features](#features)
- [Installation](#installation)
- [Quick start](#quick-start)
- [Serial protocol basics](#serial-protocol-basics)
- [Servo registration](#servo-registration)
- [Movement commands](#movement-commands)
- [Movement parameters](#movement-parameters)
- [Movement macros](#movement-macros)
- [Moving multiple servos](#moving-multiple-servos)
- [Metadata queries](#metadata-queries)
- [Functions](#functions)
- [Execution order and runtime](#execution-order-and-runtime)
- [Responses and errors](#responses-and-errors)
- [Configuration](#configuration)
- [API reference](#api-reference)
- [Important notes](#important-notes)

## Features

- Character-by-character serial parsing. AJP does not store a complete command string before parsing it.
- Semicolon-terminated commands. An incomplete command is never executed.
- Uppercase servo identifiers and lowercase function and macro identifiers.
- Single-character and multi-character identifiers without a special prefix.
- Absolute angle targets, plus each servo's configured `min`, `mid`, and `max` positions.
- Per-command step and delay settings.
- Named movement macros, with `instant` as the built-in profile.
- Sequential movement of all registered servos through `$`.
- Registered C++ callbacks with signed 32-bit integer inputs and configurable default values.
- Fixed-capacity registries and command queue. No dynamic allocation is required by the AJP implementation.
- Numeric error codes instead of descriptive error strings.

## Installation

AJP is kept deliberately simple for Arduino projects. The implementation consists of two library files:

```text
MyProject/
├── MyProject.ino
├── AJP.h
└── AJP.cpp
```

1. Copy `AJP.h` and `AJP.cpp` into the same folder as your sketch.
2. Include the header in the sketch:

   ```cpp
   #include "AJP.h"
   ```

3. Open the `.ino` file in Arduino IDE, select your board and port, then compile and upload.

Arduino IDE compiles the `.cpp` file in the sketch folder automatically. Do not `#include` `AJP.cpp` from the sketch.

The `AJP.ino` file in this folder is an example sketch. Open it directly to try the included registrations and serial commands.

## Quick start

This example registers two servos, one function, and a movement macro. It uses `Serial` at the default baud rate of `115200`.

```cpp
#include "AJP.h"

Jurvo::AJP jurvo;
int32_t lastFunctionValue = 0;

bool reportValue(int32_t value, void* context) {
    if (context == nullptr) {
        return false;
    }

    int32_t* destination = static_cast<int32_t*>(context);
    *destination = value;
    Serial.println(static_cast<long>(value));
    return true;
}

void setup() {
    jurvo.setup();

    if (jurvo.lastError() != 0) {
        Serial.println(jurvo.lastError());
        return;
    }

    if (!jurvo.newServo(
            "A",
            5,
            Jurvo::AJP::degree(0),
            Jurvo::AJP::degree(90),
            Jurvo::AJP::degree(180))) {
        Serial.println(jurvo.lastError());
        return;
    }

    if (!jurvo.newServo(
            "B",
            7,
            Jurvo::AJP::degree(10),
            Jurvo::AJP::degree(80),
            Jurvo::AJP::degree(170))) {
        Serial.println(jurvo.lastError());
        return;
    }

    if (!jurvo.newFunction("f", 42, reportValue, &lastFunctionValue)) {
        Serial.println(jurvo.lastError());
        return;
    }

    if (!jurvo.newMacro("chill", Jurvo::AJP::degree(0.25f), 60)) {
        Serial.println(jurvo.lastError());
        return;
    }
}

void loop() {
    jurvo.runtime();
}
```

`newServo()` arguments are always in this order:

```text
name, pin, minimum, between, maximum
```

The `between` value is the servo's configured home position. It is used as the initial logical position when the servo is registered.

> [!IMPORTANT]
> Call `jurvo.runtime()` continuously from `loop()`. The parser, command queue, and non-blocking movement scheduler are serviced by this function. Do not put long delays in `loop()` or in registered callbacks.

## Serial protocol basics

AJP receives commands through a `Stream` and executes a command only after receiving its terminating semicolon (`;`). Newlines are not required.

Multiple commands can be sent in one continuous stream:

```text
?A.min;(90)A;\f1337;?A.max;
```

Each command is parsed and accepted in arrival order.

### Whitespace

- Spaces, tabs, carriage returns, and line feeds are ignored while the parser is waiting for a command.
- Whitespace inside a command is invalid.
- An empty command (`;`) produces `-102`.

### Command completion

A command without `;` is incomplete and is not executed. If no character arrives before the configured command timeout, AJP reports `-124` and resets the incomplete parser state.

> [!CAUTION]
> Do not insert spaces into commands. Send `(90)A(1|20);`, not `(90) A (1|20);`.

## Servo registration

Register each servo before sending commands to it. Registration order is significant: it defines the order used by all-servo commands and by servo-list and all-servo metadata responses.

```cpp
jurvo.newServo(
    "A",
    5,
    Jurvo::AJP::degree(0),
    Jurvo::AJP::degree(90),
    Jurvo::AJP::degree(180)
);

jurvo.newServo(
    "AA",
    11,
    Jurvo::AJP::degree(0),
    Jurvo::AJP::degree(45),
    Jurvo::AJP::degree(180)
);
```

The second registration demonstrates a multi-character servo name. No colon or other prefix is needed.

### Servo registration rules

- Servo names contain uppercase letters `A` through `Z` only.
- Names must be unique among registered servos.
- The default maximum name length is 16 characters.
- The pin must not already be assigned to another registered servo.
- The angle limits must satisfy `minimum < between < maximum`.
- The maximum configured angle is `999.99` degrees.
- The servo is attached during registration and is initially commanded to its `between` angle.

The optional pulse-width arguments allow servo calibration:

```cpp
jurvo.newServo(
    "A",
    5,
    Jurvo::AJP::degree(0),
    Jurvo::AJP::degree(90),
    Jurvo::AJP::degree(180),
    600,
    2300
);
```

The default pulse range is `544` to `2400` microseconds. Use values supported by the actual servo and its mechanical linkage.

## Movement commands

The general movement form is:

```text
(target)SERVO;
```

`target` is either a numeric angle or one of the three per-servo keywords: `min`, `mid`, or `max`.

| Command | Meaning |
|---|---|
| `(90)A;` | Move A to 90 degrees. |
| `(90.5)A;` | Move A to 90.5 degrees. |
| `(min)A;` | Move A to its configured minimum. |
| `(mid)A;` | Move A to its configured between/home angle. |
| `(max)A;` | Move A to its configured maximum. |
| `(90)AA;` | Move the multi-character servo `AA` to 90 degrees. |

Angles do not need leading zeroes. AJP accepts integer and decimal angles with up to two fractional digits. For example, `90`, `90.5`, and `90.50` are valid representations.

A numeric angle must be between zero and `999.99` degrees and must also fall within the selected servo's registered limits. Negative servo angles are not supported.

### Meaning of `mid`

`mid` means the configured `between` angle supplied to `newServo()`. It is the servo's home/rest position. AJP does not calculate a new midpoint when a `mid` command is received.

The configured between angle must be strictly between the minimum and maximum angles.

## Movement parameters

A movement can optionally specify a step and a delay using a second pair of parentheses:

```text
(target)SERVO(step|delay);
```

- `step` is the maximum angle increment for each movement step, in degrees.
- `delay` is the time between steps, in milliseconds.
- The step must be greater than zero and can have up to two decimal places.
- The delay must be a non-negative integer. Decimal delays are not supported.

| Command | Step | Delay |
|---|---|---|
| `(90)A;` | Global default | Global default |
| `(90)A(10|20);` | 10 degrees | 20 ms |
| `(90)A(|20);` | Global default | 20 ms |
| `(90)A(10|);` | 10 degrees | Global default |
| `(90)A(|);` | Global default | Global default |

`(|)` is valid. It explicitly leaves both values unspecified and behaves like omitting the parameter parentheses entirely, unless a macro is present (see [Movement macros](#movement-macros)).

The parser requires the vertical bar even when one or both values are omitted. An empty parameter pair such as `()` is invalid.

## Movement macros

A movement macro is a named pair of step and delay values. Macros are registered by the sketch and let commands reuse common movement profiles.

```cpp
jurvo.newMacro("chill", Jurvo::AJP::degree(0.25f), 60);
jurvo.newMacro("normal", Jurvo::AJP::degree(1.0f), 20);
jurvo.newMacro("fast", Jurvo::AJP::degree(5.0f), 2);
```

The method signature is:

```cpp
jurvo.newMacro(name, step, delayMs);
```

Macro names contain lowercase letters `a` through `z` only. Names must be unique among registered macros. The default maximum name length is 16 characters.

### Using a macro

Append the macro name in angle brackets after the servo identifier and any explicit step/delay pair:

```text
(90)A<chill>;
(90)A<normal>;
(90)A<fast>;
(90)A(10|20)<chill>;
```

The resolution order is:

1. Explicit step or delay supplied in `(step|delay)`.
2. The corresponding value from the selected macro.
3. The global default when neither an explicit value nor a macro supplies that setting.

An explicit step overrides only the macro's step. An explicit delay overrides only the macro's delay. The other setting is still inherited from the macro.

Examples:

| Command | Effective step | Effective delay |
|---|---|---|
| `(90)A<chill>;` | `chill` step | `chill` delay |
| `(90)A(2|)<chill>;` | 2 degrees | `chill` delay |
| `(90)A(|15)<chill>;` | `chill` step | 15 ms |
| `(90)A(|)<chill>;` | `chill` step | `chill` delay |
| `(90)A;` | Global default | Global default |

### Built-in `instant` macro

`instant` is the only built-in macro:

```text
(90)A<instant>;
(max)$<instant>;
```

It commands the target angle without software stepping or inter-step delays. It cannot be redefined, and it cannot be combined with explicit step/delay values. For example, `(90)A(2|20)<instant>;` is rejected with `-122`.

> [!NOTE]
> `instant` means that AJP writes the target command immediately. A standard hobby servo still needs physical time to move to that position; AJP does not have position feedback from the servo.

## Moving multiple servos

The special target `$` means all registered servos:

```text
(90)$;
(max)$;
(mid)$;
(90)$<chill>;
```

A `$` movement processes the registered servos sequentially, in registration order.

For example, if servos were registered as `A`, `B`, and `AA`, then:

```text
(90)$;
```

moves A first, then B, then AA. The same movement settings are applied to each servo.

### Per-servo targets

The `min`, `mid`, and `max` keywords are resolved separately for each servo:

- `(min)$;` sends each servo to its own minimum.
- `(mid)$;` sends each servo to its own configured between/home angle.
- `(max)$;` sends each servo to its own maximum.

A numeric target is the same absolute angle for every servo. AJP validates that the target is inside every registered servo's range before enqueueing the command. If even one servo cannot reach the requested numeric angle, the entire command is rejected with `-110`; no servo in that command is moved.

## Metadata queries

Metadata queries use this form:

```text
?TARGET.ATTRIBUTE;
```

The target is a servo identifier or `$` for all registered servos.

### Servo attributes

| Query | Meaning |
|---|---|
| `?A.min;` | Minimum angle of A. |
| `?A.mid;` | Configured between/home angle of A. |
| `?A.max;` | Maximum angle of A. |
| `?A.pin;` | Pin assigned to A. |
| `?AA.max;` | Maximum angle of servo AA. |

### All-servo attributes

| Query | Meaning |
|---|---|
| `?$.min;` | Minimum angles of all servos. |
| `?$.mid;` | Between/home angles of all servos. |
| `?$.max;` | Maximum angles of all servos. |
| `?$.pin;` | Pins assigned to all servos. |

Values are returned in servo registration order, separated by one space.

### Identifier lists

| Query | Meaning |
|---|---|
| `?$;` | Names of all registered servos. |
| `?\;` | Names of all registered functions. |

Names are returned in registration order, separated by one space.

### Response format

- Angles are always printed with exactly two decimal places: `90.00`, `0.25`, `180.00`.
- Pin numbers are printed as integers.
- Identifier lists are separated by a single space.
- Each query response ends with a newline.
- Responses do not include labels or descriptive text.

Examples:

```text
?A.max;
180.00

?$.mid;
90.00 80.00 90.00

?$;
A B AA
```

AJP 2.0.0 does not provide queries for current physical position, macro lists, registry counts, or the configured global defaults.

## Functions

Functions let the sketch expose C++ operations through the serial protocol.

Register a function with a lowercase name, a default integer value, a callback, and an optional context pointer:

```cpp
bool reportValue(int32_t value, void* context) {
    if (context == nullptr) {
        return false;
    }

    int32_t* result = static_cast<int32_t*>(context);
    *result = value;
    return true;
}

int32_t lastValue = 0;

void setup() {
    // Configure the AJP instance and servos first.
    jurvo.newFunction("f", 42, reportValue, &lastValue);
    jurvo.newFunction("ff", -7, reportValue, &lastValue);
}
```

The callback type is:

```cpp
typedef bool (*FunctionCallback)(int32_t value, void* context);
```

### Calling functions

```text
\f1337;
\ff255;
\f;
\ff;
\f-100;
```

| Command | Meaning |
|---|---|
| `\f1337;` | Call `f` with `1337`. |
| `\ff255;` | Call `ff` with `255`. |
| `\f;` | Call `f` with its registered default value (`42` in the example). |
| `\ff;` | Call `ff` with its registered default value (`-7` in the example). |
| `\f-100;` | Call `f` with `-100`. |

Function names contain lowercase letters `a` through `z` only. Function arguments are signed 32-bit integers. They do not support decimal values.

The callback returns `true` when the operation succeeds. Returning `false` reports `-114` over the serial stream.

> [!IMPORTANT]
> A function callback runs synchronously when its queued command reaches the front of the execution queue. Keep callbacks short and non-blocking. A long callback prevents AJP from servicing serial input and servo movement while it runs.

## Execution order and runtime

AJP uses one FIFO command queue for movement commands, metadata queries, and function calls.

- Complete commands are accepted in the order they arrive.
- A command waits until earlier queued commands have completed.
- A movement command targeting `$` processes servos in registration order.
- A metadata query waits behind earlier commands, so it does not overtake an earlier movement.
- A function callback runs when its function command reaches the front of the queue.
- The queue has a fixed capacity. When it is full, a newly completed command is rejected with `-119`.

The default queue capacity is eight pending commands. An active command is tracked separately from the pending queue.

### Runtime servicing

Call `runtime()` frequently:

```cpp
void loop() {
    jurvo.runtime();
}
```

Each call services queued execution and processes up to the configured number of incoming serial characters. The default input limit is 32 characters per `runtime()` call.

Movement is non-blocking: AJP advances a servo by one configured step, waits for the configured delay, and continues on later runtime calls. It does not use a long `delay()` loop to perform a complete movement.

> [!CAUTION]
> The command queue is finite. If the sender transmits commands faster than the runtime can accept them, the queue can fill. Check for numeric errors and avoid flooding the serial port with commands that cannot be scheduled.

## Responses and errors

AJP does not send a success acknowledgement for movement or function commands. Metadata queries produce their requested value. Errors are sent as a line containing only the negative numeric error code.

The same error code is also exposed through `lastError()` as the most recent error known to the AJP instance.

### Error code reference

| Code | Name | Meaning |
|---:|---|---|
| `-101` | `ErrorSyntax` | Command does not match the AJP grammar. |
| `-102` | `ErrorEmptyCommand` | An empty command was terminated with `;`. |
| `-103` | `ErrorUnknownServo` | A referenced servo is not registered. |
| `-104` | `ErrorUnknownFunction` | A referenced function is not registered. |
| `-105` | `ErrorUnknownMacro` | A referenced movement macro is not registered. |
| `-106` | `ErrorInvalidIdentifier` | Identifier is missing or contains invalid characters. |
| `-107` | `ErrorNameTooLong` | Identifier or name token exceeds the configured maximum length. |
| `-108` | `ErrorInvalidNumber` | Numeric angle is malformed or outside the supported numeric form. |
| `-109` | `ErrorNumberOverflow` | Numeric value exceeds the parser's supported range. |
| `-110` | `ErrorAngleOutOfRange` | Target angle is outside a servo's configured minimum/maximum range. |
| `-111` | `ErrorInvalidStep` | Step is zero, malformed, or outside the supported range. |
| `-112` | `ErrorInvalidDelay` | Delay is malformed or exceeds the supported range. |
| `-113` | `ErrorFunctionInput` | Function argument is malformed or outside signed 32-bit range. |
| `-114` | `ErrorFunctionRejected` | Function callback returned `false`. |
| `-115` | `ErrorRegistryFull` | Servo, function, or macro registry has reached its configured capacity. |
| `-116` | `ErrorDuplicateIdentifier` | An identifier is already registered, or a reserved macro name was used. |
| `-117` | `ErrorInvalidConfiguration` | Registration or setup parameters are inconsistent or invalid. |
| `-118` | `ErrorServoAttach` | The Arduino Servo library could not attach the servo to the requested pin. |
| `-119` | `ErrorQueueFull` | The pending command queue is full. |
| `-120` | `ErrorNoServos` | A movement command was received before any servos were registered. |
| `-121` | `ErrorInvalidAttribute` | Metadata attribute is not one of `min`, `mid`, `max`, or `pin`. |
| `-122` | `ErrorMacroConflict` | `instant` was combined with an explicit step/delay pair. |
| `-123` | `ErrorDuplicatePin` | The requested pin is already assigned to another servo. |
| `-124` | `ErrorCommandTimeout` | A command was left incomplete beyond the configured parser timeout. |

### Configuration errors versus serial errors

Registration and configuration methods return `bool` and update `lastError()` when they fail. These setup-time failures are not automatically printed to the serial stream; inspect `lastError()` after each registration call.

Errors detected while parsing or executing serial commands are printed to the configured stream as negative numeric lines.

Example:

```cpp
if (!jurvo.newServo(
        "A",
        5,
        Jurvo::AJP::degree(0),
        Jurvo::AJP::degree(90),
        Jurvo::AJP::degree(180))) {
    Serial.println(jurvo.lastError());
}
```

## Configuration

Compile-time settings are defined near the top of `AJP.h`. Change them there to tune memory use, timing, and capacity for the target board.

| Definition | Default | Purpose |
|---|---:|---|
| `JURVO_AJP_DEFAULT_BAUD_RATE` | `115200` | Default baud rate used by `setup()`. |
| `JURVO_AJP_DEFAULT_STEP_CENTIDEGREES` | `100` | Default movement step in hundredths of a degree (`100` = 1 degree). |
| `JURVO_AJP_DEFAULT_DELAY_MS` | `20` | Default delay between movement steps, in milliseconds. |
| `JURVO_AJP_MAX_SERVOS` | `8` | Maximum number of registered servos. |
| `JURVO_AJP_MAX_FUNCTIONS` | `8` | Maximum number of registered functions. |
| `JURVO_AJP_MAX_MACROS` | `8` | Maximum number of registered custom macros. |
| `JURVO_AJP_MAX_NAME_LENGTH` | `16` | Maximum identifier length. |
| `JURVO_AJP_MAX_QUEUED_COMMANDS` | `8` | Number of pending commands in the FIFO queue. |
| `JURVO_AJP_MAX_INPUT_PER_RUNTIME` | `32` | Maximum serial characters read per `runtime()` call. |
| `JURVO_AJP_COMMAND_TIMEOUT_MS` | `1000` | Maximum inter-character wait before an incomplete command times out. Set to `0` to disable the timeout. |

The header validates configuration ranges at compile time. In particular, the name length must be between 7 and 32 characters, registry capacities must be between 1 and 255, and numeric timing values must fit the supported signed-millisecond range.

### Runtime defaults

The sketch can also change the global defaults after constructing the AJP object:

```cpp
jurvo.setDefaultStep(Jurvo::AJP::degree(0.5f));
jurvo.setDefaultDelay(30);
```

The getters are:

```cpp
Jurvo::AJP::Angle step = jurvo.defaultStep();
uint32_t delayMs = jurvo.defaultDelay();
```

The step is stored as hundredths of a degree. Use `degree()` when supplying an angle or step in ordinary degrees.

## API reference

The public API is declared in `AJP.h`.

| Method | Purpose |
|---|---|
| `AJP()` | Construct an AJP instance. |
| `setup(baudRate)` | Start the global Arduino `Serial` port and attach AJP to it. Uses the configured default baud rate when omitted. |
| `begin(Stream& serialPort)` | Attach AJP to an already initialized Arduino `Stream`. Does not call `begin()` on that stream. |
| `runtime()` | Process incoming bytes and service queued commands and movement. |
| `newServo(name, pin, minimum, between, maximum, minPulseUs, maxPulseUs)` | Register and attach a servo. Pulse-width arguments are optional. |
| `newFunction(name, defaultValue, callback, context)` | Register a function callback. Context is optional. |
| `newMacro(name, step, delayMs)` | Register a step/delay movement profile. |
| `setDefaultStep(step)` | Change the global default movement step. |
| `setDefaultDelay(delayMs)` | Change the global default movement delay. |
| `defaultStep()` | Read the global default step. |
| `defaultDelay()` | Read the global default delay. |
| `servoCount()` | Read the number of registered servos. |
| `functionCount()` | Read the number of registered functions. |
| `macroCount()` | Read the number of registered custom macros. |
| `lastError()` | Read the most recent AJP error code. |
| `degree(float)` | Convert degrees to AJP's fixed-point angle representation. |

### Using a different serial stream

`setup()` uses the global Arduino `Serial` object. To use another `Stream`, initialize that stream yourself and pass it to `begin()`:

```cpp
Serial1.begin(115200);
jurvo.begin(Serial1);
```

`begin()` only connects AJP to the stream. It does not configure the baud rate or initialize the hardware serial peripheral.

## Important notes

> [!WARNING]
> Power servos from a suitable external supply when required by their current draw. Connect the external supply ground to the Arduino ground. Do not assume the board's 5 V pin can safely power multiple servos.

- **Mechanical limits matter.** Configure each servo's minimum, between, and maximum values to match the actual mechanism. A numerically valid angle can still cause a collision if the mechanism's geometry is wrong.
- **AJP tracks commanded position, not measured position.** The stored current angle is updated from the commands AJP sends. A standard servo provides no confirmation that the shaft physically reached that angle.
- **`instant` is not physical teleportation.** It skips AJP's step scheduling and writes the target command immediately; the servo still moves at its own physical speed.
- **Keep callbacks short.** A blocking function callback stops the runtime from processing serial input and scheduled movement until it returns.
- **Register before commanding.** Register servos, functions, and macros during setup, before sending protocol traffic. AJP prevents registry changes while commands are queued or an operation is active.
- **Respect board resources.** The Arduino Servo library uses board-specific timers and has board-specific pin/channel limits. The compile-time AJP servo capacity does not override the hardware or Servo library limits.
- **Treat serial input as untrusted.** AJP validates syntax, names, numeric ranges, servo limits, queue capacity, and registered functions/macros, but the sketch remains responsible for ensuring that commands are safe for the connected mechanism.

AJP aims to make the command easy to read and the runtime predictable. The hardware, unfortunately, has not yet agreed to obey the laws of ideal mathematics.
