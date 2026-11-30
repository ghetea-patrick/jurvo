# Absolute Jurvo Protocol (AJP)

**AJP** is the absolute-positioning member of the Jurvo protocol family. It provides a compact serial command language for controlling registered servos and invoking registered C++ functions on Arduino-compatible embedded systems.

AJP is built around a small, readable grammar and predictable execution: commands are parsed character by character, completed with a semicolon, placed in a bounded FIFO queue, and executed in arrival order. Servo movement can be performed in configurable increments with a configurable delay, or sent immediately through the built-in `instant` profile.

The implementation uses fixed-capacity registries and buffers. It does not allocate memory dynamically while parsing or scheduling commands.

> [!IMPORTANT]
> AJP tracks the **commanded logical angle**, not the measured physical position of a servo. A standard hobby servo does not report its actual shaft position to AJP.

## Contents

- [Features](#features)
- [Installation](#installation)
- [Quick start](#quick-start)
- [Protocol fundamentals](#protocol-fundamentals)
- [Servo registration](#servo-registration)
- [Movement commands](#movement-commands)
- [Movement parameters](#movement-parameters)
- [Movement macros](#movement-macros)
- [Moving multiple servos](#moving-multiple-servos)
- [Metadata queries](#metadata-queries)
- [Registered functions](#registered-functions)
- [Execution and runtime](#execution-and-runtime)
- [Responses and error handling](#responses-and-error-handling)
- [Configuration](#configuration)
- [API reference](#api-reference)
- [Simulated serial sessions](#simulated-serial-sessions)
- [Error code reference](#error-code-reference)
- [Hardware and integration notes](#hardware-and-integration-notes)

## Features

- Character-by-character parsing without storing complete command strings.
- Semicolon-terminated commands and bounded inter-character timeout handling.
- Uppercase servo identifiers and lowercase function and macro identifiers.
- Absolute angle targets with per-servo `min`, `mid`, and `max` positions.
- Angles represented with a resolution of one hundredth of a degree.
- Per-command step and delay overrides.
- Reusable named movement profiles.
- Built-in `instant` movement profile.
- Sequential multi-servo movement through `$`.
- Registered callbacks with signed 32-bit integer arguments and optional context pointers.
- Fixed-capacity registries and a fixed-capacity FIFO command queue.
- Non-blocking, cooperative movement scheduling.
- Numeric error codes instead of descriptive protocol messages.

## Installation

The Arduino-compatible implementation consists of two source files:

```text
AJP/
├── AJP.h
└── AJP.cpp
```

1. Copy both files into your sketch folder or install them as an Arduino library.
2. Include the header in the sketch:

   ```cpp
   #include "AJP.h"
   ```

3. Select the target board and serial port, then compile and upload.

The Arduino build system compiles `AJP.cpp` automatically. Do not include the `.cpp` file directly in the sketch.

> [!NOTE]
> The reference implementation uses Arduino-compatible `Stream`, `Serial`, `Servo`, and `millis()` facilities. Porting it to another embedded environment requires equivalent serial-stream, timing, and servo-output backends.

## Quick start

This example registers two servos, a function callback, and a movement macro. The callback stores its latest value and prints it to the serial connection.

```cpp
#include "AJP.h"

Jurvo::AJP jurvo;
int32_t lastValue = 0;

bool reportValue(int32_t value, void* context) {
    if (context == nullptr) return false;
    *static_cast<int32_t*>(context) = value;
    Serial.println(static_cast<long>(value));
    return true;
}

void setup() {
    jurvo.setup();

    jurvo.newServo("A", 5, Jurvo::AJP::degree(0), Jurvo::AJP::degree(90), Jurvo::AJP::degree(180));
    jurvo.newServo("B", 7, Jurvo::AJP::degree(10), Jurvo::AJP::degree(80), Jurvo::AJP::degree(170));

    jurvo.newFunction("f", 42, reportValue, &lastValue);
    jurvo.newMacro("quick", Jurvo::AJP::degree(5), 0);
}

void loop() {
    jurvo.runtime();
}
```

The `newServo()` arguments are ordered as follows:

```cpp
newServo(name, pin, minimum, between, maximum, minimumPulseUs, maximumPulseUs);
```

The pulse-width arguments are optional. The `between` angle is the configured home position and the initial logical angle assigned to the servo.

> [!IMPORTANT]
> Call `jurvo.runtime()` continuously from `loop()`. It services serial input, queued commands, and movement progress. Long delays in `loop()` or in registered callbacks reduce responsiveness.

## Protocol fundamentals

AJP receives commands from its configured serial `Stream`. A command is complete only when its terminating semicolon (`;`) arrives. Newlines are not required.

A continuous stream may contain multiple commands:

```text
?A.min;?A.max;(90)A;\f1337;?$.pin;
```

Commands are accepted in arrival order. AJP does not require a newline between commands.

### Whitespace

Spaces, tabs, carriage returns, and line feeds are ignored while the parser is idle, between commands. Whitespace inside a command is invalid.

Use:

```text
(90)A(1|20);
```

Do not use:

```text
(90) A (1|20);
```

An empty command (`;`) is rejected with `ErrorEmptyCommand` (`-102`).

### Command completion and timeout

A command without its terminating semicolon remains incomplete and is never executed. By default, if the parser receives no new character for more than 1000 ms while a command is incomplete, it reports `ErrorCommandTimeout` (`-124`) and resets the parser.

The timeout is configurable at compile time. Setting `JURVO_AJP_COMMAND_TIMEOUT_MS` to `0` disables it.

After a syntax error, AJP discards input until the next semicolon so that the parser can resynchronize with the command stream.

## Servo registration

Register each servo before sending commands to it. Registration order determines the order used by all-servo commands and metadata responses.

```cpp
jurvo.newServo("A", 5, Jurvo::AJP::degree(0), Jurvo::AJP::degree(90), Jurvo::AJP::degree(180));
jurvo.newServo("AA", 11, Jurvo::AJP::degree(0), Jurvo::AJP::degree(45), Jurvo::AJP::degree(180));
```

### Registration rules

- Servo names contain uppercase letters `A` through `Z` only.
- Names must be unique.
- The default maximum identifier length is 16 characters.
- Each servo must use a pin that is not already assigned to another registered servo.
- The limits must satisfy `minimum < between < maximum`.
- The maximum supported angle is `999.99` degrees.
- A servo is attached during registration and initially commanded to its `between` angle.

The default pulse range is 544 to 2400 microseconds. Calibration values can be supplied explicitly:

```cpp
jurvo.newServo("A", 5, Jurvo::AJP::degree(0), Jurvo::AJP::degree(90), Jurvo::AJP::degree(180), 600, 2300);
```

Use pulse widths supported by the actual servo and its mechanical linkage. The implementation requires a nonzero minimum pulse, a minimum pulse lower than the maximum pulse, and a maximum pulse no greater than 32767 microseconds.

> [!WARNING]
> A valid numeric angle is not automatically a safe mechanical angle. Configure each servo's limits to match the real mechanism, not merely the range accepted by the protocol.

## Movement commands

The general movement form is:

```text
(target)SERVO;
```

The target is either an absolute numeric angle or one of the registered servo's named positions.

| Command | Meaning |
|---|---|
| `(90)A;` | Move servo `A` to 90 degrees. |
| `(90.5)A;` | Move servo `A` to 90.5 degrees. |
| `(min)A;` | Move servo `A` to its configured minimum. |
| `(mid)A;` | Move servo `A` to its configured between/home angle. |
| `(max)A;` | Move servo `A` to its configured maximum. |
| `(90)AA;` | Move servo `AA` to 90 degrees. |

Angles may contain up to two fractional digits. Leading zeroes are optional. Negative absolute servo angles are not supported.

A numeric target must be between `0.00` and `999.99` degrees and must also lie within the selected servo's registered limits. The limits are inclusive for movement targets.

### Meaning of `mid`

`mid` is not calculated dynamically. It refers to the `between` value supplied to `newServo()`. That value is the servo's configured home/rest position and must be strictly between its minimum and maximum values.

## Movement parameters

A movement can specify a step and delay in a second pair of parentheses:

```text
(target)SERVO(step|delay);
```

- `step` is the maximum angle increment per scheduler step, in degrees.
- `delay` is the time between scheduler steps, in milliseconds.
- A step must be greater than zero and may have up to two fractional digits.
- A delay is a non-negative integer.

Examples:

| Command | Effective step | Effective delay |
|---|---|---|
| `(90)A;` | Global default | Global default |
| `(90)A(10\|20);` | 10 degrees | 20 ms |
| `(90)A(\|20);` | Global default | 20 ms |
| `(90)A(10\|);` | 10 degrees | Global default |
| `(90)A(\|);` | Global default | Global default |

An option pair may leave either value unspecified. `(\|)` is valid and behaves like omitting the option pair when no macro is present. An empty pair such as `()` is invalid.

For example, the following command moves `A` toward 120 degrees in increments of at most 2 degrees, with 25 ms between increments:

```text
(120)A(2|25);
```

The scheduler advances the commanded angle over successive calls to `runtime()`. The delay is a minimum scheduling interval, not a guarantee of exact physical timing; actual servicing depends on how frequently the application calls `runtime()`.

## Movement macros

A movement macro is a registered pair of step and delay values. It allows commands to reuse a named movement profile.

```cpp
jurvo.newMacro("chill", Jurvo::AJP::degree(0.25f), 60);
jurvo.newMacro("normal", Jurvo::AJP::degree(1.0f), 20);
jurvo.newMacro("quick", Jurvo::AJP::degree(5.0f), 0);
```

The registration signature is:

```cpp
newMacro(name, step, delayMs);
```

Macro names contain lowercase letters `a` through `z` only. Names must be unique and may contain up to the configured maximum identifier length. The name `instant` is reserved.

### Using a macro

Append the macro name in angle brackets after the servo identifier and any explicit step/delay pair:

```text
(90)A<chill>;
(90)A<normal>;
(90)A(10|20)<chill>;
(max)$<quick>;
```

Movement settings are resolved independently in this order:

1. An explicitly supplied step or delay.
2. The corresponding value from the selected macro.
3. The global default for any value not supplied by either.

An explicit step therefore overrides only the macro's step, while an explicit delay overrides only its delay.

### Built-in `instant` profile

`instant` is built in and does not need registration:

```text
(90)A<instant>;
(max)$<instant>;
```

It skips AJP's software stepping and sends the target command immediately. It cannot be combined with an explicit step/delay pair. For example, `(90)A(2|20)<instant>;` is rejected with `ErrorMacroConflict` (`-122`).

> [!NOTE]
> `instant` does not make a physical servo move instantaneously. It only removes AJP's software-controlled stepping and waiting.

## Moving multiple servos

The special target `$` selects all registered servos:

```text
(90)$;
(max)$;
(mid)$;
(90)$<chill>;
```

AJP processes the selected servos sequentially in registration order. If the registration order is `A`, `B`, and `AA`, the command acts on `A` first, then `B`, then `AA`.

The named targets `min`, `mid`, and `max` are resolved separately for each servo. A numeric target is the same absolute angle for every selected servo.

Before enqueueing a numeric all-servo command, AJP checks that the target is valid for every registered servo. If even one servo cannot reach it, the entire command is rejected with `ErrorAngleOutOfRange` (`-110`); no servo in that command is moved.

## Metadata queries

Metadata queries use the following form:

```text
?TARGET.ATTRIBUTE;
```

The target is a registered servo identifier or `$` for all registered servos.

### Servo attributes

| Query | Meaning |
|---|---|
| `?A.min;` | Minimum angle of servo `A`. |
| `?A.mid;` | Configured between/home angle of servo `A`. |
| `?A.max;` | Maximum angle of servo `A`. |
| `?A.pin;` | Pin assigned to servo `A`. |
| `?AA.max;` | Maximum angle of servo `AA`. |

### All-servo attributes

| Query | Meaning |
|---|---|
| `?$.min;` | Minimum angles of all registered servos. |
| `?$.mid;` | Between/home angles of all registered servos. |
| `?$.max;` | Maximum angles of all registered servos. |
| `?$.pin;` | Pins assigned to all registered servos. |

Values are returned in registration order. Angles use exactly two decimal places; pin numbers are integers. Values for multiple servos are separated by a single space.

### Identifier lists

```text
?$;
?\;
```

`?$;` lists registered servo names. `?\;` lists registered function names. Names are returned in registration order and separated by a single space.

AJP does not provide serial queries for current logical/physical position, registered macros, registry counts, or global movement defaults.

## Registered functions

Functions expose application-defined C++ operations through the same serial connection.

Register a function with a lowercase name, a signed 32-bit default value, a callback, and an optional context pointer:

```cpp
bool reportValue(int32_t value, void* context) {
    if (context == nullptr) return false;
    *static_cast<int32_t*>(context) = value;
    Serial.println(static_cast<long>(value));
    return true;
}

int32_t lastValue = 0;

jurvo.newFunction("f", 42, reportValue, &lastValue);
jurvo.newFunction("ff", -7, reportValue, &lastValue);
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

A numeric argument is a signed 32-bit integer. If the argument is omitted, AJP uses the default value supplied during registration. Decimal arguments and a leading plus sign are not supported.

The callback returns `true` when the operation succeeds. Returning `false` causes AJP to report `ErrorFunctionRejected` (`-114`). AJP itself does not print a success acknowledgement for a function call; any application output comes from the callback.

> [!IMPORTANT]
> Callbacks execute synchronously when their command reaches the front of the queue. Keep them short and non-blocking. A callback that waits or performs lengthy work prevents AJP from servicing serial input and scheduled servo movement.

The context pointer is owned by the application. The referenced object must remain valid for as long as the function is registered.

## Execution and runtime

AJP uses a single FIFO queue for movement commands, metadata queries, identifier-list queries, and function calls.

- Complete commands are accepted in arrival order.
- A command waits until earlier commands have completed.
- An all-servo movement processes servos in registration order.
- Metadata queries do not overtake earlier commands.
- Function callbacks run when their commands reach the front of the queue.
- A full pending-command queue rejects a newly completed command with `ErrorQueueFull` (`-119`).

The default queue capacity is eight pending commands. The currently active command is tracked separately.

### Runtime servicing

Call `runtime()` frequently from the main loop:

```cpp
void loop() {
    jurvo.runtime();
}
```

Each call services queued work and processes up to `JURVO_AJP_MAX_INPUT_PER_RUNTIME` incoming serial characters. The default input limit is 32 characters per call.

Movement is cooperative and non-blocking. AJP advances a servo by one configured step, waits for the configured delay, and continues on later runtime calls. A long movement therefore does not require a blocking delay inside the library.

> [!CAUTION]
> The queue is finite. Avoid flooding the serial port faster than the application can service it. Monitor error codes, especially `-119`, and keep `runtime()` running regularly.

## Responses and error handling

AJP does not acknowledge successful movement commands. Queries produce their requested values. Application callbacks may print their own output. Errors are written as a line containing only a negative numeric code.

Query and function output follows FIFO execution order. Angle values are formatted with exactly two decimal places, multiple values are separated by one space, and each query ends with a newline. Error lines also end with a newline.

Configuration and registration methods return `bool`. When one of them fails, inspect `lastError()`. Configuration-time errors are not automatically printed to the serial stream. Errors detected while parsing or executing serial commands are printed to the configured stream and also update `lastError()`.

```cpp
if (!jurvo.newServo("A", 5, Jurvo::AJP::degree(0), Jurvo::AJP::degree(90), Jurvo::AJP::degree(180))) {
    Serial.println(jurvo.lastError());
}
```

## Configuration

Compile-time settings are defined near the top of `AJP.h`. Override them before the header is compiled to adjust memory use, capacities, and runtime limits.

| Definition | Default | Purpose |
|---|---:|---|
| `JURVO_AJP_DEFAULT_BAUD_RATE` | `115200` | Baud rate used by `setup()`. |
| `JURVO_AJP_DEFAULT_STEP_CENTIDEGREES` | `100` | Default movement step in hundredths of a degree. |
| `JURVO_AJP_DEFAULT_DELAY_MS` | `20` | Default delay between movement steps. |
| `JURVO_AJP_MAX_SERVOS` | `8` | Maximum registered servos. |
| `JURVO_AJP_MAX_FUNCTIONS` | `8` | Maximum registered functions. |
| `JURVO_AJP_MAX_MACROS` | `8` | Maximum registered custom macros. |
| `JURVO_AJP_MAX_NAME_LENGTH` | `16` | Maximum servo, function, and macro identifier length. |
| `JURVO_AJP_MAX_QUEUED_COMMANDS` | `8` | Number of pending commands in the FIFO queue. |
| `JURVO_AJP_MAX_INPUT_PER_RUNTIME` | `32` | Maximum serial characters processed per `runtime()` call. |
| `JURVO_AJP_COMMAND_TIMEOUT_MS` | `1000` | Maximum inter-character wait; `0` disables the timeout. |

Compile-time validation requires:

- Step values between 1 and 99999 centidegrees.
- Registry and queue capacities between 1 and 255.
- Identifier length between 7 and 32 characters.
- Input limit between 1 and 255 characters per runtime call.
- Delay and timeout values no greater than 2147483647 ms.

### Runtime defaults

The global movement defaults can be changed after constructing the object:

```cpp
jurvo.setDefaultStep(Jurvo::AJP::degree(0.5f));
jurvo.setDefaultDelay(30);
```

Read them through:

```cpp
Jurvo::AJP::Angle step = jurvo.defaultStep();
uint32_t delayMs = jurvo.defaultDelay();
```

Angles and steps are stored as hundredths of a degree. Use `degree()` when supplying ordinary degree values.

## API reference

The public interface is declared in `AJP.h`.

| Method | Purpose |
|---|---|
| `AJP()` | Construct an AJP instance. |
| `setup(baudRate)` | Initialize the global Arduino-compatible `Serial` port. |
| `begin(Stream& serialPort)` | Attach AJP to an already initialized stream. |
| `runtime()` | Process input, queued commands, and movement progress. |
| `newServo(name, pin, minimum, between, maximum, minPulseUs, maxPulseUs)` | Register and attach a servo. Pulse arguments are optional. |
| `newFunction(name, defaultValue, callback, context)` | Register a C++ callback. |
| `newMacro(name, step, delayMs)` | Register a movement profile. |
| `setDefaultStep(step)` | Change the global default movement step. |
| `setDefaultDelay(delayMs)` | Change the global default movement delay. |
| `defaultStep()` | Read the global default step. |
| `defaultDelay()` | Read the global default delay. |
| `servoCount()` | Get the number of registered servos. |
| `functionCount()` | Get the number of registered functions. |
| `macroCount()` | Get the number of registered custom macros. |
| `lastError()` | Read the most recent AJP error. |
| `degree(float)` | Convert a non-negative degree value to the fixed-point angle representation; returns `UINT32_MAX` when the input is outside the supported range. |

### Using a different serial stream

`setup()` initializes the global `Serial` object. To use another stream, initialize it in the application and pass it to `begin()`:

```cpp
Serial1.begin(115200);
jurvo.begin(Serial1);
```

`begin()` only connects AJP to the stream. It does not initialize the serial peripheral or select its baud rate.

## Simulated serial sessions

The following sessions illustrate protocol output. They assume the quick-start sketch has been extended with a third servo, a second function, and the `quick` macro:

```cpp
jurvo.newServo("AA", 11, Jurvo::AJP::degree(0), Jurvo::AJP::degree(45), Jurvo::AJP::degree(180));
jurvo.newFunction("ff", -7, reportValue, &lastValue);
```

The registered servos are:

| Name | Minimum | Between/home | Maximum | Pin |
|---|---:|---:|---:|---:|
| `A` | 0.00° | 90.00° | 180.00° | 5 |
| `B` | 10.00° | 80.00° | 170.00° | 7 |
| `AA` | 0.00° | 45.00° | 180.00° | 11 |

The `quick` macro uses a 5-degree step and a 0 ms delay. Function `f` has a default value of 42, and `ff` has a default value of -7. Both use `reportValue()`, which prints the received integer.

### Session 1: queries, movement, and callbacks

Host sends:

```text
?A.max;?$.pin;?$;?\;
(120)A(10|0);(max)B<quick>;
\f1337;\ff;
?$.mid;
```

The movement commands produce no protocol success text. The queries and callbacks produce the following serial output, in FIFO order:

```text
180.00
5 7 11
A B AA
f ff
1337
-7
90.00 80.00 45.00
```

The `A` movement is completed before the `B` movement, and both movements complete before the later function calls and final query are serviced.

### Session 2: rejected commands

Assume servo `A` is registered with a maximum of 180 degrees and servo `C` has not been registered.

Host sends:

```text
(200)A;(90)C;
```

Serial output:

```text
-110
-103
```

The first command exceeds `A`'s configured maximum. The second refers to an unknown servo.

## Error code reference

Errors are represented by negative integer codes. The same code is returned by `lastError()` as the most recent error known to the AJP instance.

| Code | Name | Meaning |
|---:|---|---|
| `-101` | `ErrorSyntax` | Command does not match the AJP grammar. |
| `-102` | `ErrorEmptyCommand` | An empty command was terminated with `;`. |
| `-103` | `ErrorUnknownServo` | A referenced servo is not registered. |
| `-104` | `ErrorUnknownFunction` | A referenced function is not registered. |
| `-105` | `ErrorUnknownMacro` | A referenced movement macro is not registered. |
| `-106` | `ErrorInvalidIdentifier` | An identifier is missing or contains invalid characters. |
| `-107` | `ErrorNameTooLong` | An identifier exceeds the configured maximum length. |
| `-108` | `ErrorInvalidNumber` | A numeric angle is malformed or outside the supported numeric form. |
| `-109` | `ErrorNumberOverflow` | A numeric value exceeds the parser's supported range. |
| `-110` | `ErrorAngleOutOfRange` | A target is outside a servo's configured limits. |
| `-111` | `ErrorInvalidStep` | A movement step is zero, malformed, or outside the supported range. |
| `-112` | `ErrorInvalidDelay` | A delay is malformed or exceeds the supported range. |
| `-113` | `ErrorFunctionInput` | A function argument is malformed or outside the signed 32-bit range. |
| `-114` | `ErrorFunctionRejected` | A function callback returned `false`. |
| `-115` | `ErrorRegistryFull` | A registry has reached its configured capacity. |
| `-116` | `ErrorDuplicateIdentifier` | An identifier already exists or a reserved macro name was used. |
| `-117` | `ErrorInvalidConfiguration` | Registration or setup parameters are inconsistent or invalid. |
| `-118` | `ErrorServoAttach` | Servo attachment failed for the requested pin. |
| `-119` | `ErrorQueueFull` | The pending command queue is full. |
| `-120` | `ErrorNoServos` | A movement command was received before any servos were registered. |
| `-121` | `ErrorInvalidAttribute` | A metadata attribute is not `min`, `mid`, `max`, or `pin`. |
| `-122` | `ErrorMacroConflict` | `instant` was combined with explicit step/delay values. |
| `-123` | `ErrorDuplicatePin` | The requested pin is already assigned to another servo. |
| `-124` | `ErrorCommandTimeout` | An incomplete command exceeded the parser timeout. |

## Hardware and integration notes

> [!WARNING]
> Power servos from a suitable external supply when required by their current draw. Connect the external supply ground to the controller ground. Do not assume a microcontroller board's logic supply can safely power multiple servos.

- Configure mechanical limits conservatively. A protocol-valid command can still damage a mechanism if its configured limits are wrong.
- AJP tracks commanded position, not measured position. It cannot confirm that a servo physically reached its target.
- `instant` skips software stepping; the servo still moves at its own physical speed.
- Keep callbacks short. A blocking callback prevents the cooperative runtime from servicing other work.
- Register servos, functions, and macros during setup. Registry changes are rejected while a command is queued or active.
- Servo-control peripherals have board-specific timer, pin, and channel limitations. The configured AJP capacity does not override hardware limits.
- Validate commands from external hosts as part of the wider application safety design. AJP validates protocol syntax and configured ranges, but it cannot know the mechanical hazards of the connected system.

AJP keeps the command language deliberately small: describe an absolute target, select how it should move, and let the runtime handle the sequence. The servo still gets the final vote on how quickly it can move.
