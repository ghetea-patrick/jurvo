# Relative Jurvo Protocol (RJP)

**RJP** is the relative-positioning member of the Jurvo protocol family. It provides a compact serial command language for changing registered servo angles by a signed degree amount or by a configured number of **pips**. It also supports immediate absolute positioning, metadata queries, and registered C++ function callbacks.

RJP shares the design language of AJP: character-by-character parsing, semicolon-terminated commands, fixed-capacity registries, a bounded FIFO queue, numeric error codes, and Arduino-compatible `Stream` and `Servo` interfaces. Its movement model is intentionally different: a relative command calculates a new target from the servo's current logical angle and sends that target directly. RJP does not perform AJP-style incremental movement scheduling.

> [!IMPORTANT]
> RJP tracks the **commanded logical angle**, not the measured physical position of a servo. A standard hobby servo does not report its actual shaft position to RJP.

## Contents

- [Features](#features)
- [Installation](#installation)
- [Quick start](#quick-start)
- [Protocol fundamentals](#protocol-fundamentals)
- [Servo registration](#servo-registration)
- [Pips](#pips)
- [Relative movement commands](#relative-movement-commands)
- [Absolute positioning](#absolute-positioning)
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
- Relative movement by signed degree amounts.
- Relative movement by one or more per-servo pips.
- Per-servo pip values with a configurable default for newly registered servos.
- Immediate absolute targets with per-servo `min`, `mid`, and `max` positions.
- Named relative movement macros expressed in degrees or pips.
- Sequential all-servo operations through `$`.
- Metadata queries, including the `pip` attribute.
- Registered callbacks with signed 32-bit integer arguments and optional context pointers.
- Fixed-capacity registries and a fixed-capacity FIFO command queue.
- Numeric error codes instead of descriptive protocol messages.

## Installation

The Arduino-compatible implementation consists of two source files:

```text
RJP/
├── RJP.h
└── RJP.cpp
```

1. Copy both files into your sketch folder or install them as an Arduino library.
2. Include the header in the sketch:

   ```cpp
   #include "RJP.h"
   ```

3. Select the target board and serial port, then compile and upload.

The Arduino build system compiles `RJP.cpp` automatically. Do not include the `.cpp` file directly in the sketch.

> [!NOTE]
> The reference implementation uses Arduino-compatible `Stream`, `Serial`, `Servo`, and `millis()` facilities. Porting it to another embedded environment requires equivalent serial-stream, timing, and servo-output backends.

## Quick start

This example registers two servos with different pip values, a callback function, and two relative macros. It uses the default pulse-width range for both servos.

```cpp
#include "RJP.h"

Jurvo::RJP jurvo;
int32_t lastValue = 0;

bool reportValue(int32_t value, void* context) {
    if (context == nullptr) return false;
    *static_cast<int32_t*>(context) = value;
    Serial.println(static_cast<long>(value));
    return true;
}

void setup() {
    jurvo.setup();
    jurvo.setDefaultPip(Jurvo::RJP::degree(0.5f));

    jurvo.newServo("A", 5, Jurvo::RJP::degree(0), Jurvo::RJP::degree(90), Jurvo::RJP::degree(180));
    jurvo.newServo("B", 7, Jurvo::RJP::degree(10), Jurvo::RJP::degree(80), Jurvo::RJP::degree(170));
    jurvo.setServoPip("B", Jurvo::RJP::degree(2.0f));

    jurvo.newFunction("f", 42, reportValue, &lastValue);
    jurvo.newMacro("arc", Jurvo::RJP::delta(30.0f));
    jurvo.newMacro("threepips", 3, true);
}

void loop() {
    jurvo.runtime();
}
```

The `newServo()` arguments are ordered as follows:

```cpp
newServo(name, pin, minimum, between, maximum, minimumPulseUs, maximumPulseUs);
```

The pulse-width arguments are optional. The `between` angle is the configured home position and the initial logical angle assigned to the servo. Each newly registered servo inherits the current default pip unless an explicit pip is supplied through the overload or changed later with `setServoPip()`.

> [!IMPORTANT]
> Call `jurvo.runtime()` continuously from `loop()`. It services serial input and queued commands. Long delays in `loop()` or in registered callbacks reduce responsiveness.

## Protocol fundamentals

RJP receives commands from its configured serial `Stream`. A command is complete only when its terminating semicolon (`;`) arrives. Newlines are not required.

A continuous stream may contain multiple commands:

```text
?A.pip;A(+);(15)A(-);[max]B;\f1337;
```

Commands are accepted in arrival order. RJP does not require a newline between commands.

### Whitespace

Spaces, tabs, carriage returns, and line feeds are ignored while the parser is idle, between commands. Whitespace inside a command is invalid.

Use:

```text
(30)A(+);
```

Do not use:

```text
(30) A (+);
```

An empty command (`;`) is rejected with `ErrorEmptyCommand` (`-102`).

### Command completion and timeout

A command without its terminating semicolon remains incomplete and is never executed. By default, if the parser receives no new character for more than 1000 ms while a command is incomplete, it reports `ErrorCommandTimeout` (`-124`) and resets the parser.

The timeout is configurable at compile time. Setting `JURVO_RJP_COMMAND_TIMEOUT_MS` to `0` disables it.

After a syntax error, RJP discards input until the next semicolon so that the parser can resynchronize with the command stream.

## Servo registration

Register each servo before sending commands to it. Registration order determines the order used by all-servo commands and metadata responses.

```cpp
jurvo.newServo("A", 5, Jurvo::RJP::degree(0), Jurvo::RJP::degree(90), Jurvo::RJP::degree(180));
jurvo.newServo("AA", 11, Jurvo::RJP::degree(0), Jurvo::RJP::degree(45), Jurvo::RJP::degree(180));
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
jurvo.newServo("A", 5, Jurvo::RJP::degree(0), Jurvo::RJP::degree(90), Jurvo::RJP::degree(180), 600, 2300);
```

To supply a pip during registration, use the overload that places the pip after the two pulse-width arguments:

```cpp
jurvo.newServo("A", 5, Jurvo::RJP::degree(0), Jurvo::RJP::degree(90), Jurvo::RJP::degree(180), 544, 2400, Jurvo::RJP::degree(0.5f));
```

Use pulse widths supported by the actual servo and its mechanical linkage. The implementation requires a nonzero minimum pulse, a minimum pulse lower than the maximum pulse, and a maximum pulse no greater than 32767 microseconds.

> [!WARNING]
> A valid numeric angle is not automatically a safe mechanical angle. Configure each servo's limits to match the real mechanism, not merely the range accepted by the protocol.

## Pips

A **pip** is a per-servo angular unit used by relative pip commands. It is stored with the same hundredth-degree resolution as an angle.

The default pip is `1.00` degree. Change it with:

```cpp
jurvo.setDefaultPip(Jurvo::RJP::degree(0.5f));
```

The default applies to servos registered after the setting is changed. It does not retroactively change the pip values of existing servos.

Set an individual servo's pip with:

```cpp
jurvo.setServoPip("A", Jurvo::RJP::degree(0.25f));
jurvo.setServoPip("B", Jurvo::RJP::degree(2.0f));
```

Read the values through:

```cpp
Jurvo::RJP::Angle defaultPip = jurvo.defaultPip();
Jurvo::RJP::Angle pipA = jurvo.servoPip("A");
```

`servoPip(name)` returns `UINT32_MAX` when the requested servo name is unknown. A pip must be greater than zero and no greater than `999.99` degrees. A per-servo pip cannot be changed while a command is queued or active.

## Relative movement commands

RJP supports two kinds of relative displacement:

1. A fixed angular amount in degrees.
2. A signed number of pips, multiplied by the target servo's configured pip.

### Relative movement by degrees

The general degree-based form is:

```text
(amount)SERVO(direction);
```

The amount is a non-negative angle with up to two fractional digits. The direction is `+` or `-`.

| Command | Meaning |
|---|---|
| `(30)A(+);` | Increase `A` by 30 degrees. |
| `(45)A(-);` | Decrease `A` by 45 degrees. |
| `(12.5)A(+);` | Increase `A` by 12.5 degrees. |
| `(0.25)AA(-);` | Decrease `AA` by 0.25 degrees. |

The amount is written before the servo identifier; the sign is written after it. This keeps the magnitude and direction explicit.

### Relative movement by pips

When no degree amount precedes the servo, the direction clause uses the servo's pip:

| Command | Meaning |
|---|---|
| `A(+);` | Increase `A` by one pip. |
| `A(-);` | Decrease `A` by one pip. |
| `A(+3);` | Increase `A` by three pips. |
| `A(-3);` | Decrease `A` by three pips. |

A pip count is a positive integer in the command text. The sign selects the direction. Each servo supplies its own pip value, so the same pip-count command can produce different angular changes on different servos.

For example, if `A` has a pip of `0.50` degrees and `B` has a pip of `2.00` degrees, the command `A(+3);B(+3);` increases `A` by 1.50 degrees and `B` by 6.00 degrees.

### Invalid combinations

The degree magnitude and the pip-count form are mutually exclusive. Do not combine a degree amount with a pip count:

```text
(30)A(+3);
```

Do not append a relative direction to an absolute target:

```text
[90]A(+);
```

An explicit degree amount must be greater than zero. A pip count must also be greater than zero. Invalid amounts are rejected rather than silently interpreted as no movement.

> [!IMPORTANT]
> Relative targets are calculated from each servo's current **logical** angle when the command reaches the front of the queue. If the resulting target is outside that servo's configured limits, RJP reports `ErrorAngleOutOfRange` (`-110`). An all-servo relative command is validated for every selected servo before any servo output is changed.

## Absolute positioning

RJP also supports an immediate absolute target. Its syntax uses square brackets:

```text
[target]SERVO;
```

Supported targets are numeric angles and the named positions `min`, `mid`, and `max`.

| Command | Meaning |
|---|---|
| `[90]A;` | Set `A` to 90 degrees. |
| `[90.5]A;` | Set `A` to 90.5 degrees. |
| `[min]A;` | Set `A` to its configured minimum. |
| `[mid]A;` | Set `A` to its configured between/home angle. |
| `[max]A;` | Set `A` to its configured maximum. |
| `[90]AA;` | Set `AA` to 90 degrees. |

Unlike AJP, RJP does not provide a step/delay movement profile. The target is sent directly to the servo output layer when the command is executed. The physical servo still needs time to move.

`mid` is the `between` value supplied to `newServo()`. It is not recalculated from the minimum and maximum values.

Numeric absolute targets must be between `0.00` and `999.99` degrees and within the selected servo's registered limits. For an all-servo command, a numeric target must be valid for every servo before RJP changes any servo output.

## Movement macros

RJP macros describe a signed relative displacement. A macro can represent either a fixed number of degrees or a number of pips.

The registration signature is:

```cpp
newMacro(name, amount, inPip);
```

- `name` is a lowercase identifier.
- `amount` is signed.
- With `inPip == false`, `amount` is a fixed angular displacement in **centidegrees**.
- With `inPip == true`, `amount` is a signed integer number of pips.

Use `delta()` to convert an ordinary signed degree value into the fixed-point amount expected by a degree-based macro:

```cpp
jurvo.newMacro("arc", Jurvo::RJP::delta(90.0f));
jurvo.newMacro("return", Jurvo::RJP::delta(-45.5f));
jurvo.newMacro("threepips", 3, true);
jurvo.newMacro("backone", -1, true);
```

Positive values increase the angle; negative values decrease it. Zero is not a valid macro amount. Fixed-degree macro magnitudes cannot exceed `999.99` degrees. Pip-count macros use each target servo's configured pip.

### Using a macro

Append the macro name in angle brackets after a servo identifier or `$`:

```text
A<arc>;
A<return>;
B<threepips>;
$<backone>;
```

A macro is a complete relative command. Do not combine a macro with an explicit degree amount or another direction clause.

RJP does not have AJP's built-in `instant` macro. RJP relative and bracketed absolute commands are already sent directly rather than being interpolated through software steps.

## Moving multiple servos

The special target `$` selects all registered servos.

Relative commands:

```text
(30)$(+);
$(-);
$(+3);
$<arc>;
```

Absolute commands:

```text
[90]$;
[min]$;
[mid]$;
[max]$;
```

All-servo commands process servos in registration order. Relative degree commands apply the same degree displacement to every servo. Relative pip commands apply the same pip count to every servo, but each servo uses its own pip value.

Named absolute targets such as `min`, `mid`, and `max` are resolved separately for each servo. A numeric absolute target is the same angle for every servo.

Before an all-servo movement is applied, RJP calculates and validates the target for every selected servo. If any target is outside its servo's configured limits, the entire command is rejected with `ErrorAngleOutOfRange` (`-110`). No servo in that command is moved.

## Metadata queries

Metadata queries use the same structure as AJP:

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
| `?A.pip;` | Pip configured for servo `A`. |
| `?AA.max;` | Maximum angle of servo `AA`. |

### All-servo attributes

| Query | Meaning |
|---|---|
| `?$.min;` | Minimum angles of all registered servos. |
| `?$.mid;` | Between/home angles of all registered servos. |
| `?$.max;` | Maximum angles of all registered servos. |
| `?$.pin;` | Pins assigned to all registered servos. |
| `?$.pip;` | Pip values of all registered servos. |

Values are returned in registration order. Angles and pip values use exactly two decimal places; pin numbers are integers. Values for multiple servos are separated by a single space.

### Identifier lists

```text
?$;
?\;
```

`?$;` lists registered servo names. `?\;` lists registered function names. Names are returned in registration order and separated by a single space.

RJP does not provide serial queries for current logical/physical position, registered macros, registry counts, or the global default pip.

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
```

The callback type is:

```cpp
typedef bool (*FunctionCallback)(int32_t value, void* context);
```

### Calling functions

```text
\f1337;
\f;
\f-100;
```

A numeric argument is a signed 32-bit integer. If the argument is omitted, RJP uses the default value supplied during registration. Decimal arguments and a leading plus sign are not supported.

The callback returns `true` when the operation succeeds. Returning `false` causes RJP to report `ErrorFunctionRejected` (`-114`). RJP itself does not print a success acknowledgement for a function call; any application output comes from the callback.

> [!IMPORTANT]
> Callbacks execute synchronously when their command reaches the front of the queue. Keep them short and non-blocking. A callback that waits or performs lengthy work prevents RJP from servicing serial input and later commands.

The context pointer is owned by the application. The referenced object must remain valid for as long as the function is registered.

## Execution and runtime

RJP uses a single FIFO queue for relative movements, absolute movements, metadata queries, identifier-list queries, and function calls.

- Complete commands are accepted in arrival order.
- A command waits until earlier queued commands have completed.
- All-servo commands process servos in registration order.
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

Each call services queued work and processes up to `JURVO_RJP_MAX_INPUT_PER_RUNTIME` incoming serial characters. The default input limit is 32 characters per call.

RJP does not interpolate a relative or absolute movement across multiple software steps. Once a movement reaches the front of the queue and passes range validation, RJP updates its logical angle and issues the corresponding servo output command. The physical servo then moves according to its own capabilities.

> [!CAUTION]
> The queue is finite. Avoid flooding the serial port faster than the application can service it. Monitor error codes, especially `-119`, and keep `runtime()` running regularly.

## Responses and error handling

RJP does not acknowledge successful movement commands. Queries produce their requested values. Application callbacks may print their own output. Errors are written as a line containing only a negative numeric code.

Query and function output follows FIFO execution order. Angle and pip values are formatted with exactly two decimal places, multiple values are separated by one space, and each query ends with a newline. Error lines also end with a newline.

Configuration and registration methods return `bool`. When one of them fails, inspect `lastError()`. Configuration-time errors are not automatically printed to the serial stream. Errors detected while parsing or executing serial commands are printed to the configured stream and also update `lastError()`.

```cpp
if (!jurvo.newServo("A", 5, Jurvo::RJP::degree(0), Jurvo::RJP::degree(90), Jurvo::RJP::degree(180))) {
    Serial.println(jurvo.lastError());
}
```

## Configuration

Compile-time settings are defined near the top of `RJP.h`. Override them before the header is compiled to adjust memory use, capacities, and runtime limits.

| Definition | Default | Purpose |
|---|---:|---|
| `JURVO_RJP_DEFAULT_BAUD_RATE` | `115200` | Baud rate used by `setup()`. |
| `JURVO_RJP_DEFAULT_PIP_CENTIDEGREES` | `100` | Default pip for subsequently registered servos, in hundredths of a degree. |
| `JURVO_RJP_MAX_SERVOS` | `8` | Maximum registered servos. |
| `JURVO_RJP_MAX_FUNCTIONS` | `8` | Maximum registered functions. |
| `JURVO_RJP_MAX_MACROS` | `8` | Maximum registered custom macros. |
| `JURVO_RJP_MAX_NAME_LENGTH` | `16` | Maximum servo, function, and macro identifier length. |
| `JURVO_RJP_MAX_QUEUED_COMMANDS` | `8` | Number of pending commands in the FIFO queue. |
| `JURVO_RJP_MAX_INPUT_PER_RUNTIME` | `32` | Maximum serial characters processed per `runtime()` call. |
| `JURVO_RJP_COMMAND_TIMEOUT_MS` | `1000` | Maximum inter-character wait; `0` disables the timeout. |

Compile-time validation requires:

- The default pip to be between 1 and 99999 centidegrees.
- Registry and queue capacities between 1 and 255.
- Identifier length between 7 and 32 characters.
- Input limit between 1 and 255 characters per runtime call.
- Timeout no greater than 2147483647 ms.

### Runtime pip defaults

The default pip can be changed after constructing the object:

```cpp
jurvo.setDefaultPip(Jurvo::RJP::degree(0.25f));
```

Read it with:

```cpp
Jurvo::RJP::Angle pip = jurvo.defaultPip();
```

The value is stored as hundredths of a degree. Changing the default affects future servo registrations; use `setServoPip()` to change an already registered servo.

## API reference

The public interface is declared in `RJP.h`.

| Method | Purpose |
|---|---|
| `RJP()` | Construct an RJP instance. |
| `setup(baudRate)` | Initialize the global Arduino-compatible `Serial` port. |
| `begin(Stream& serialPort)` | Attach RJP to an already initialized stream. |
| `runtime()` | Process input and service queued commands. |
| `newServo(name, pin, minimum, between, maximum, minPulseUs, maxPulseUs)` | Register and attach a servo using the current default pip. Pulse arguments are optional. |
| `newServo(name, pin, minimum, between, maximum, minPulseUs, maxPulseUs, pip)` | Register and attach a servo with an explicit pip. |
| `newFunction(name, defaultValue, callback, context)` | Register a C++ callback. |
| `newMacro(name, amount, inPip)` | Register a signed degree-based or pip-based relative macro. |
| `setDefaultPip(pip)` | Change the default pip for subsequently registered servos. |
| `setServoPip(name, pip)` | Change the pip of a registered servo. |
| `defaultPip()` | Read the default pip. |
| `servoPip(name)` | Read an individual servo's pip; returns `UINT32_MAX` for an unknown name. |
| `servoCount()` | Get the number of registered servos. |
| `functionCount()` | Get the number of registered functions. |
| `macroCount()` | Get the number of registered custom macros. |
| `lastError()` | Read the most recent RJP error. |
| `degree(float)` | Convert a non-negative degree value to the fixed-point angle representation; returns `UINT32_MAX` when the input is outside the supported range. |
| `delta(float)` | Convert a signed degree displacement to fixed-point centidegrees for a degree-based macro; returns `INT32_MIN` when the input is outside the supported range. |

### Using a different serial stream

`setup()` initializes the global `Serial` object. To use another stream, initialize it in the application and pass it to `begin()`:

```cpp
Serial1.begin(115200);
jurvo.begin(Serial1);
```

`begin()` only connects RJP to the stream. It does not initialize the serial peripheral or select its baud rate.

## Simulated serial sessions

The following sessions illustrate protocol output. They assume the quick-start sketch has registered two servos and function `f`, and that its `arc` and `threepips` macros have been registered as shown above.

The registered servos are:

| Name | Minimum | Between/home | Maximum | Pin | Pip |
|---|---:|---:|---:|---:|---:|
| `A` | 0.00° | 90.00° | 180.00° | 5 | 0.50° |
| `B` | 10.00° | 80.00° | 170.00° | 7 | 2.00° |

Function `f` has a default value of 42. The `arc` macro adds 30 degrees. The `threepips` macro adds three pips, using the pip configured for whichever servo receives it.

### Session 1: metadata, relative movement, and callbacks

Host sends:

```text
?A.pip;?$.pip;?$.max;?$.pin;?$;?\;
A(+);B(+3);(15)A(+);A<arc>;B<threepips>;
\f-25;\f;
```

The relative movements produce no protocol success text. The queries and callbacks produce the following serial output, in FIFO order:

```text
0.50
0.50 2.00
180.00 170.00
5 7
A B
f
-25
42
```

The relative commands update logical positions as follows: `A(+)` adds one 0.50-degree pip, `B(+3)` adds three 2.00-degree pips, `(15)A(+)` adds 15 degrees, `A<arc>` adds 30 degrees, and `B<threepips>` adds three more of `B`'s pips. Those angle changes are not printed by RJP.

### Session 2: invalid combinations and range validation

Assume servo `A` starts at 90 degrees and has a maximum of 180 degrees.

Host sends:

```text
(100)A(+);
(30)A(+3);
[90]A(+);
```

Serial output:

```text
-110
-127
-101
```

The first command would move `A` beyond its configured maximum. The second combines a degree amount with a pip count. The third attempts to append a relative direction to an absolute target.

## Error code reference

Errors are represented by negative integer codes. The same code is returned by `lastError()` as the most recent error known to the RJP instance.

| Code | Name | Meaning |
|---:|---|---|
| `-101` | `ErrorSyntax` | Command does not match the RJP grammar. |
| `-102` | `ErrorEmptyCommand` | An empty command was terminated with `;`. |
| `-103` | `ErrorUnknownServo` | A referenced servo is not registered. |
| `-104` | `ErrorUnknownFunction` | A referenced function is not registered. |
| `-105` | `ErrorUnknownMacro` | A referenced relative macro is not registered. |
| `-106` | `ErrorInvalidIdentifier` | An identifier is missing or contains invalid characters. |
| `-107` | `ErrorNameTooLong` | An identifier exceeds the configured maximum length. |
| `-108` | `ErrorInvalidNumber` | A numeric angle is malformed or outside the supported numeric form. |
| `-109` | `ErrorNumberOverflow` | A numeric value exceeds the parser's supported range. |
| `-110` | `ErrorAngleOutOfRange` | A calculated or absolute target is outside a servo's configured limits. |
| `-111` | `ErrorInvalidStep` | Retained in the shared error-code enum; not generated by the current RJP movement grammar. |
| `-112` | `ErrorInvalidDelay` | Retained in the shared error-code enum; not generated by the current RJP movement grammar. |
| `-113` | `ErrorFunctionInput` | A function argument is malformed or outside the signed 32-bit range. |
| `-114` | `ErrorFunctionRejected` | A function callback returned `false`. |
| `-115` | `ErrorRegistryFull` | A registry has reached its configured capacity. |
| `-116` | `ErrorDuplicateIdentifier` | An identifier already exists. |
| `-117` | `ErrorInvalidConfiguration` | Registration or setup parameters are inconsistent or invalid. |
| `-118` | `ErrorServoAttach` | Servo attachment failed for the requested pin. |
| `-119` | `ErrorQueueFull` | The pending command queue is full. |
| `-120` | `ErrorNoServos` | A movement command was received before any servos were registered. |
| `-121` | `ErrorInvalidAttribute` | A metadata attribute is not `min`, `mid`, `max`, `pin`, or `pip`. |
| `-122` | `ErrorMacroConflict` | A degree-based relative amount was combined with a macro. |
| `-123` | `ErrorDuplicatePin` | The requested pin is already assigned to another servo. |
| `-124` | `ErrorCommandTimeout` | An incomplete command exceeded the parser timeout. |
| `-125` | `ErrorInvalidDirection` | A relative direction clause is malformed. |
| `-126` | `ErrorInvalidPip` | A pip is zero or outside the supported range. |
| `-127` | `ErrorInvalidRelativeAmount` | A relative amount is zero or uses an unsupported combination. |
| `-128` | `ErrorInvalidMacroAmount` | A macro amount is zero or a fixed-degree magnitude exceeds the supported range. |

## Hardware and integration notes

> [!WARNING]
> Power servos from a suitable external supply when required by their current draw. Connect the external supply ground to the controller ground. Do not assume a microcontroller board's logic supply can safely power multiple servos.

- Configure mechanical limits conservatively. A protocol-valid angle can still damage a mechanism if its configured limits are wrong.
- RJP tracks commanded position, not measured position. It cannot confirm that a servo physically reached its target.
- A relative command is calculated from the last commanded logical angle, not from sensor feedback.
- A pip is a displacement unit, not a speed setting or a software movement increment.
- Keep callbacks short. A blocking callback prevents the runtime from servicing other work.
- Register servos, functions, and macros during setup. Registry changes are rejected while a command is queued or active.
- Changing the default pip affects subsequently registered servos. Use `setServoPip()` to change an existing servo's pip.
- Servo-control peripherals have board-specific timer, pin, and channel limitations. The configured RJP capacity does not override hardware limits.
- Validate commands from external hosts as part of the wider application safety design. RJP validates protocol syntax and configured ranges, but it cannot know the mechanical hazards of the connected system.

RJP keeps relative movement explicit: choose a degree displacement or a pip count, choose its direction, and let the runtime apply the resulting target. No hidden ramping, no pretend position feedback, and no mysterious units.
