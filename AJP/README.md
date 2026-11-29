# AJP

**Absolute Jurvo Protocol (AJP)** is a compact command protocol for
controlling configured servos and invoking registered C++ functions in
microcontroller-based embedded systems.

AJP is designed for systems where predictable command handling, bounded
memory use, and straightforward serial communication matter. It uses a
small text-based command language, fixed-capacity registries, and a
sequential execution model. Commands arrive as a character stream, are
parsed until their terminating semicolon, and are then scheduled in the
order they were received.

The syntax is intentionally readable. A movement command describes the
target, the servo, and optionally how the movement should be performed.
Metadata queries use object-style attributes. Functions and movement
profiles are registered by the application.

The protocol is intended for embedded and microcontroller applications.
The examples in this document use the current Arduino-compatible AJP
interface, including its `Stream` and Servo abstractions. The protocol
concepts themselves are not limited to a particular microcontroller
family; adapting the implementation to another platform requires
suitable serial-stream and servo-control backends.

## Contents

-   [Features](#features)
-   [Installation](#installation)
-   [Quick start](#quick-start)
-   [Serial protocol basics](#serial-protocol-basics)
-   [Servo registration](#servo-registration)
-   [Movement commands](#movement-commands)
-   [Movement parameters](#movement-parameters)
-   [Movement macros](#movement-macros)
-   [Moving multiple servos](#moving-multiple-servos)
-   [Metadata queries](#metadata-queries)
-   [Functions](#functions)
-   [Execution order and runtime](#execution-order-and-runtime)
-   [Responses and errors](#responses-and-errors)
-   [Configuration](#configuration)
-   [API reference](#api-reference)
-   [Important notes](#important-notes)

## Features

-   Character-by-character serial parsing without storing complete
    command strings.
-   Semicolon-terminated commands. Incomplete commands are never
    executed.
-   Uppercase servo identifiers and lowercase function and macro
    identifiers.
-   Single-character and multi-character identifiers without special
    prefixes.
-   Absolute angle targets, including individual `min`, `mid`, and `max`
    positions.
-   Per-command step and delay settings.
-   Named movement macros, with `instant` as the built-in profile.
-   Sequential multi-servo movement through `$`.
-   Registered C++ callbacks with signed 32-bit integer inputs and
    configurable default values.
-   Fixed-capacity registries and command queue, without dynamic
    allocation.
-   Numeric error codes instead of descriptive error strings.
-   A sequential, non-blocking movement scheduler designed for
    cooperative embedded runtimes.

## Installation

The AJP implementation consists of two source files:

``` text
AJP/
├── AJP.h
└── AJP.cpp
```

For the Arduino IDE reference implementation:

1.  Copy both files into your sketch folder (or install them as a
    library).

2.  Include the header:

    ``` cpp
    #include "AJP.h"
    ```

3.  Select the target board and port, then compile and upload.

The build system compiles `AJP.cpp` automatically. Do not include the
`.cpp` file directly in the sketch.

> \[!NOTE\] The source interface shown here currently relies on
> Arduino-compatible types and facilities. A port to a different
> embedded framework may need a platform-specific serial `Stream`
> adapter and servo-output implementation. AJP's command grammar and
> protocol behaviour can remain the same.

## Quick start

This example registers two servos, one callable function, and a movement
macro. It uses the Arduino-compatible interface supplied with the
current implementation.

``` cpp
#include "AJP.h"

Jurvo::AJP jurvo;
int32_t lastFunctionValue = 0;

bool reportValue(int32_t value, void* context) {
    if (context == nullptr) return false;
    *static_cast<int32_t*>(context) = value;
    Serial.println(static_cast<long>(value));
    return true;
}

void setup() {
    jurvo.setup();

    jurvo.newServo("A", 5, Jurvo::AJP::degree(0), Jurvo::AJP::degree(90), Jurvo::AJP::degree(180));
    if (jurvo.lastError() != 0) Serial.println(jurvo.lastError());

    jurvo.newServo("B", 7, Jurvo::AJP::degree(10), Jurvo::AJP::degree(80), Jurvo::AJP::degree(170));
    if (jurvo.lastError() != 0) Serial.println(jurvo.lastError());

    jurvo.newFunction("f", 42, reportValue, &lastFunctionValue);
    if (jurvo.lastError() != 0) Serial.println(jurvo.lastError());

    jurvo.newMacro("chill", Jurvo::AJP::degree(0.25f), 60);
    if (jurvo.lastError() != 0) Serial.println(jurvo.lastError());
}

void loop() {
    jurvo.runtime();
}
```

The `newServo()` arguments follow this order:

``` text
name, pin, minimum, between, maximum
```

The `between` value is the servo's configured home position. It is also
the initial logical position assigned during registration.

> \[!IMPORTANT\] Call `jurvo.runtime()` continuously from the main loop.
> It services the parser, command queue, and non-blocking movement
> scheduler. Avoid long delays in the main loop and in registered
> callbacks.

## Serial protocol basics

AJP receives commands through its configured serial `Stream` and
executes a command only after receiving its terminating semicolon (`;`).
Newlines are not required.

Multiple commands can be sent in one continuous stream:

``` text
?A.min;(90)A;\f1337;?A.max;
```

Commands are accepted in arrival order.

### A typical request and response

AJP does not acknowledge every successful command. Queries return data,
while errors return a negative numeric code. Movement commands normally
produce no serial response.

For example, with servos `A` and `B` registered as in the quick-start
example:

**Host sends:**

``` text
?A.min;
```

**Device returns:**

``` text
0.00
```

The response contains the requested value only. AJP does not add a label
such as `A minimum:`.

For a movement command:

**Host sends:**

``` text
(90)A;
```

**Device returns:**

``` text
```

There is no success acknowledgement. The AJP runtime schedules the
movement, and the servo-control hardware receives the corresponding
output commands as the movement progresses. Those electrical control
pulses are not text responses on the serial connection.

### Whitespace

-   Spaces, tabs, carriage returns, and line feeds are ignored while the
    parser is waiting for a command.
-   Whitespace inside a command is invalid.
-   An empty command (`;`) produces `-102`.

### Command completion and timeout

A command without `;` is incomplete and is never executed. If no
character arrives before the configured command timeout, AJP reports
`-124` and resets the incomplete parser state.

> \[!CAUTION\] Do not insert spaces into commands. Send `(90)A(1|20);`,
> not `(90) A (1|20);`.

## Servo registration

Register each servo before sending commands to it. Registration order
determines the order used by all-servo commands and metadata responses.

``` cpp
jurvo.newServo("A", 5, Jurvo::AJP::degree(0), Jurvo::AJP::degree(90), Jurvo::AJP::degree(180));
jurvo.newServo("AA", 11, Jurvo::AJP::degree(0), Jurvo::AJP::degree(45), Jurvo::AJP::degree(180));
```

Multi-character names are supported without a colon or other prefix.

### Registration rules

-   Servo names contain uppercase letters `A` through `Z` only.
-   Names must be unique.
-   The default maximum name length is 16 characters.
-   Pins must not already be assigned to another servo.
-   Angle limits must satisfy `minimum < between < maximum`.
-   The maximum supported angle is `999.99` degrees.
-   The servo is attached during registration and initially commanded to
    its `between` angle.

Optional pulse-width arguments allow servo calibration:

``` cpp
jurvo.newServo("A", 5, Jurvo::AJP::degree(0), Jurvo::AJP::degree(90), Jurvo::AJP::degree(180), 600, 2300);
```

The default pulse range is 544 to 2400 microseconds. Use values
supported by the actual servo and its mechanical linkage.

### Example: query registered servo limits

Assume the following registration:

``` cpp
jurvo.newServo("A", 5, Jurvo::AJP::degree(0), Jurvo::AJP::degree(90), Jurvo::AJP::degree(180));
jurvo.newServo("B", 7, Jurvo::AJP::degree(10), Jurvo::AJP::degree(80), Jurvo::AJP::degree(170));
```

**Host sends:**

``` text
?A.min;?A.mid;?A.max;?B.min;?B.mid;?B.max;
```

**Device returns:**

``` text
0.00
90.00
180.00
10.00
80.00
170.00
```

Each query response is on its own line. The order of responses matches
the order of the queries.

## Movement commands

The general movement form is:

``` text
(target)SERVO;
```

The target is either a numeric angle or one of the three per-servo
keywords: `min`, `mid`, and `max`.

  Command      Meaning
  ------------ ----------------------------------------------
  `(90)A;`     Move A to 90 degrees.
  `(90.5)A;`   Move A to 90.5 degrees.
  `(min)A;`    Move A to its configured minimum.
  `(mid)A;`    Move A to its configured between/home angle.
  `(max)A;`    Move A to its configured maximum.
  `(90)AA;`    Move AA to 90 degrees.

Angles do not need leading zeroes. AJP accepts integer and decimal
angles with up to two fractional digits. For example, `90`, `90.5`, and
`90.50` are valid.

Numeric angles must be between zero and `999.99` degrees and must also
fall within the selected servo's registered limits. Negative servo
angles are not supported.

### Meaning of `mid`

`mid` represents the configured `between` angle supplied to
`newServo()`. It is the servo's home/rest position.

AJP does not calculate a new midpoint when a `mid` command is received.
The configured between angle must be strictly between the minimum and
maximum angles.

### Example: command a servo to a named position

Assume servo `A` is registered with a minimum of 0°, a between/home
position of 90°, and a maximum of 180°.

**Host sends:**

``` text
(min)A;(mid)A;(max)A;
```

**Device returns:**

``` text
```

No serial success text is returned for these movement commands. The
requested positions are scheduled in order. The servo output is
generated by the platform's servo-control layer, not printed as a
textual angle report.

## Movement parameters

A movement can optionally specify a step and delay using a second pair
of parentheses:

``` text
(target)SERVO(step|delay);
```

-   `step` is the maximum angle increment per movement step, in degrees.
-   `delay` is the time between steps, in milliseconds.
-   Step must be greater than zero and can have up to two decimal
    places.
-   Delay must be a non-negative integer.

  Command            Step             Delay
  ------------------ ---------------- ----------------
  `(90)A;`           Global default   Global default
  `(90)A(10\|20);`   10 degrees       20 ms
  `(90)A(\|20);`     Global default   20 ms
  `(90)A(10\|);`     10 degrees       Global default
  `(90)A(\|);`       Global default   Global default

`(|)` is valid. It explicitly leaves both values unspecified and behaves
like omitting the parameter parentheses entirely, unless a macro is
present.

An empty parameter pair such as `()` is invalid.

### Example: override the default movement settings

**Host sends:**

``` text
(120)A(2|25);
```

This requests a target of 120° using 2° increments with 25 ms between
increments.

**Device returns:**

``` text
```

There is no serial acknowledgement. The movement scheduler advances the
commanded position in steps, subject to the runtime being serviced
regularly.

To change only the delay:

**Host sends:**

``` text
(120)A(|25);
```

The global default step is used, with a 25 ms delay.

## Movement macros

A movement macro is a named pair of step and delay values. Macros let
commands reuse common movement profiles.

``` cpp
jurvo.newMacro("chill", Jurvo::AJP::degree(0.25f), 60);
jurvo.newMacro("normal", Jurvo::AJP::degree(1.0f), 20);
jurvo.newMacro("fast", Jurvo::AJP::degree(5.0f), 2);
```

The method signature is:

``` cpp
jurvo.newMacro(name, step, delayMs);
```

Macro names contain lowercase letters `a` through `z` only. Names must
be unique, and the default maximum name length is 16 characters.

### Using a macro

Append the macro name in angle brackets after the servo identifier and
any explicit step/delay pair:

``` text
(90)A<chill>;
(90)A<normal>;
(90)A<fast>;
(90)A(10|20)<chill>;
```

Parameter resolution follows this order:

1.  Explicit step or delay supplied in `(step|delay)`.
2.  The corresponding value from the selected macro.
3.  The global default when neither supplies that setting.

An explicit step overrides only the macro's step. An explicit delay
overrides only its delay.

  Command                 Effective step   Effective delay
  ----------------------- ---------------- -----------------
  `(90)A<chill>;`         `chill` step     `chill` delay
  `(90)A(2\|)<chill>;`    2 degrees        `chill` delay
  `(90)A(\|15)<chill>;`   `chill` step     15 ms
  `(90)A(\|)<chill>;`     `chill` step     `chill` delay
  `(90)A;`                Global default   Global default

### Built-in `instant` macro

`instant` is the only built-in macro:

``` text
(90)A<instant>;
(max)$<instant>;
```

It commands the target angle without software stepping or inter-step
delays. It cannot be redefined or combined with explicit step/delay
values.

For example, `(90)A(2|20)<instant>;` is rejected with `-122`.

> \[!NOTE\] `instant` means that AJP issues the target command
> immediately. A standard hobby servo still needs physical time to move.
> AJP does not provide physical position feedback.

## Moving multiple servos

The special target `$` represents all registered servos:

``` text
(90)$;
(max)$;
(mid)$;
(90)$<chill>;
```

A `$` movement processes servos sequentially in registration order.

For example, if servos were registered as `A`, `B`, and `AA`, then
`(90)$;` moves A first, then B, then AA.

### Per-servo targets

The `min`, `mid`, and `max` keywords are resolved separately for each
servo:

-   `(min)$;` sends each servo to its own minimum.
-   `(mid)$;` sends each servo to its own between/home angle.
-   `(max)$;` sends each servo to its own maximum.

A numeric target is the same absolute angle for every servo. AJP
validates the target against every registered servo before enqueueing
the command.

If even one servo cannot reach the requested numeric angle, the entire
command is rejected with `-110`. No servo in that command is moved.

### Example: query all servo pins

Assume three servos were registered in this order: `A` on pin 5, `B` on
pin 7, and `AA` on pin 11.

**Host sends:**

``` text
?$.pin;
```

**Device returns:**

``` text
5 7 11
```

The values are listed in registration order, not alphabetically sorted.

## Metadata queries

Metadata queries use the following form:

``` text
?TARGET.ATTRIBUTE;
```

The target is a servo identifier or `$` for all registered servos.

### Servo attributes

  Query        Meaning
  ------------ -------------------------------------
  `?A.min;`    Minimum angle of A.
  `?A.mid;`    Configured between/home angle of A.
  `?A.max;`    Maximum angle of A.
  `?A.pin;`    Pin assigned to A.
  `?AA.max;`   Maximum angle of AA.

### All-servo attributes

  Query       Meaning
  ----------- ------------------------------------
  `?$.min;`   Minimum angles of all servos.
  `?$.mid;`   Between/home angles of all servos.
  `?$.max;`   Maximum angles of all servos.
  `?$.pin;`   Pins assigned to all servos.

Values are returned in registration order, separated by one space.

### Identifier lists

  Query    Meaning
  -------- ------------------------------------
  `?$;`    Names of all registered servos.
  `?\\;`   Names of all registered functions.

Names are returned in registration order, separated by one space.

### Response format

-   Angles use exactly two decimal places.
-   Pin numbers are printed as integers.
-   Identifier lists are separated by a single space.
-   Each query response ends with a newline.
-   Responses contain no labels or descriptive text.

### Query examples

Assume the following registered servos:

  Name     Minimum   Between/home   Maximum   Pin
  ------ --------- -------------- --------- -----
  A          0.00°         90.00°   180.00°     5
  B         10.00°         80.00°   170.00°     7
  AA         0.00°         45.00°   180.00°    11

**Request 1:**

``` text
?A.max;
```

**Response:**

``` text
180.00
```

**Request 2:**

``` text
?$.mid;
```

**Response:**

``` text
90.00 80.00 45.00
```

**Request 3:**

``` text
?$.pin;
```

**Response:**

``` text
5 7 11
```

**Request 4:**

``` text
?$;
```

**Response:**

``` text
A B AA
```

**Request 5:**

``` text
?\\;
```

**Response:**

``` text
f ff
```

The final example assumes functions `f` and `ff` were registered in that
order.

AJP does not provide queries for current physical position, macro lists,
registry counts, or global defaults.

## Functions

Functions expose C++ operations through the serial protocol.

Register a function with a lowercase name, a default integer value, a
callback, and an optional context pointer:

``` cpp
bool reportValue(int32_t value, void* context) {
    if (context == nullptr) return false;
    *static_cast<int32_t*>(context) = value;
    return true;
}

int32_t lastValue = 0;

jurvo.newFunction("f", 42, reportValue, &lastValue);
jurvo.newFunction("ff", -7, reportValue, &lastValue);
```

The callback type is:

``` cpp
typedef bool (*FunctionCallback)(int32_t value, void* context);
```

### Calling functions

``` text
\f1337;
\ff255;
\f;
\ff;
\f-100;
```

  Command     Meaning
  ----------- --------------------------------------------
  `\f1337;`   Call f with 1337.
  `\ff255;`   Call ff with 255.
  `\f;`       Call f with its registered default value.
  `\ff;`      Call ff with its registered default value.
  `\f-100;`   Call f with -100.

Function names contain lowercase letters `a` through `z` only. Arguments
are signed 32-bit integers and do not support decimal values.

The callback returns `true` when the operation succeeds. Returning
`false` reports `-114` over the serial stream.

### Example: function call and serial output

Suppose `f` is registered with a default value of `42`, and its callback
prints the received value:

**Host sends:**

``` text
\f1337;
```

**Device returns (printed by the example callback):**

``` text
1337
```

Then:

**Host sends:**

``` text
\f;
```

**Device returns (printed by the example callback):**

``` text
42
```

The function command itself does not generate a built-in success
acknowledgement. The visible `1337` and `42` above are printed by the
application callback, not by AJP's protocol layer.

If the callback returns `false`:

**Host sends:**

``` text
\f99;
```

**Device returns:**

``` text
-114
```

### Callback considerations

> \[!IMPORTANT\] Function callbacks run synchronously when their
> commands reach the front of the execution queue. Keep them short and
> non-blocking. A long callback prevents AJP from servicing serial input
> and servo movement.

The `context` pointer allows a callback to access application state
without relying on global variables. The application is responsible for
ensuring that the pointed-to object remains valid for as long as the
function is registered.

## Execution order and runtime

AJP uses a single FIFO command queue for movement commands, metadata
queries, and function calls.

-   Complete commands are accepted in arrival order.
-   A command waits until earlier queued commands have completed.
-   A movement targeting `$` processes servos in registration order.
-   Metadata queries do not overtake earlier commands.
-   Function callbacks execute when their commands reach the front of
    the queue.
-   When the queue is full, a newly completed command is rejected with
    `-119`.

The default queue capacity is eight pending commands. An active command
is tracked separately.

### Runtime servicing

Call `runtime()` frequently:

``` cpp
void loop() {
    jurvo.runtime();
}
```

Each call services queued execution and processes up to the configured
number of incoming serial characters. The default input limit is 32
characters per call.

Movement is non-blocking. AJP advances a servo by one configured step,
waits for the configured delay, and continues on subsequent runtime
calls.

### Example: FIFO ordering

Suppose the host sends these commands in one stream:

``` text
(30)A;?A.max;\f7;
```

AJP schedules them in the order received:

1.  Move servo A to 30°.
2.  Return A's configured maximum angle.
3.  Call function `f` with the value `7`.

If A's registered maximum is 180°, and the callback prints its input,
the application-visible serial output is:

``` text
180.00
7
```

The movement itself produces no success line. The query and callback
output appear only when their commands reach the front of the queue.

> \[!CAUTION\] The command queue is finite. If commands arrive faster
> than the runtime can accept them, the queue can fill. Check for
> numeric errors and avoid flooding the serial port.

## Responses and errors

AJP does not send success acknowledgements for movement commands.
Metadata queries return their requested values. Application callbacks
may print their own output. Errors are sent as a line containing only
the negative numeric error code.

The same code is exposed through `lastError()` as the most recent error
known to the AJP instance.

### Example: invalid movement target

Assume servo `A` is registered with a maximum angle of 180°.

**Host sends:**

``` text
(200)A;
```

**Device returns:**

``` text
-110
```

The target is outside A's configured limits, so the command is rejected.

### Example: unknown servo

**Host sends:**

``` text
(90)C;
```

**Device returns:**

``` text
-103
```

Servo `C` has not been registered.

### Example: malformed command

**Host sends:**

``` text
(90 A;
```

**Device returns:**

``` text
-101
```

The command does not match the AJP grammar.

### Error code reference

  --------------------------------------------------------------------------------
                          Code Name                          Meaning
  ---------------------------- ----------------------------- ---------------------
                        `-101` `ErrorSyntax`                 Command does not
                                                             match the AJP
                                                             grammar.

                        `-102` `ErrorEmptyCommand`           An empty command was
                                                             terminated with `;`.

                        `-103` `ErrorUnknownServo`           A referenced servo is
                                                             not registered.

                        `-104` `ErrorUnknownFunction`        A referenced function
                                                             is not registered.

                        `-105` `ErrorUnknownMacro`           A referenced movement
                                                             macro is not
                                                             registered.

                        `-106` `ErrorInvalidIdentifier`      Identifier is missing
                                                             or contains invalid
                                                             characters.

                        `-107` `ErrorNameTooLong`            Identifier exceeds
                                                             the configured
                                                             maximum length.

                        `-108` `ErrorInvalidNumber`          Numeric angle is
                                                             malformed or outside
                                                             the supported numeric
                                                             form.

                        `-109` `ErrorNumberOverflow`         Numeric value exceeds
                                                             the parser's
                                                             supported range.

                        `-110` `ErrorAngleOutOfRange`        Target is outside a
                                                             servo's configured
                                                             limits.

                        `-111` `ErrorInvalidStep`            Step is zero,
                                                             malformed, or outside
                                                             the supported range.

                        `-112` `ErrorInvalidDelay`           Delay is malformed or
                                                             exceeds the supported
                                                             range.

                        `-113` `ErrorFunctionInput`          Function argument is
                                                             malformed or outside
                                                             signed 32-bit range.

                        `-114` `ErrorFunctionRejected`       Function callback
                                                             returned `false`.

                        `-115` `ErrorRegistryFull`           A registry has
                                                             reached its
                                                             configured capacity.

                        `-116` `ErrorDuplicateIdentifier`    Identifier already
                                                             exists or a reserved
                                                             macro name was used.

                        `-117` `ErrorInvalidConfiguration`   Registration or setup
                                                             parameters are
                                                             inconsistent or
                                                             invalid.

                        `-118` `ErrorServoAttach`            Servo attachment
                                                             failed for the
                                                             requested pin.

                        `-119` `ErrorQueueFull`              Pending command queue
                                                             is full.

                        `-120` `ErrorNoServos`               A movement command
                                                             was received before
                                                             any servos were
                                                             registered.

                        `-121` `ErrorInvalidAttribute`       Metadata attribute is
                                                             not `min`, `mid`,
                                                             `max`, or `pin`.

                        `-122` `ErrorMacroConflict`          `instant` was
                                                             combined with
                                                             explicit step/delay
                                                             values.

                        `-123` `ErrorDuplicatePin`           Requested pin is
                                                             already assigned to
                                                             another servo.

                        `-124` `ErrorCommandTimeout`         Incomplete command
                                                             exceeded the parser
                                                             timeout.
  --------------------------------------------------------------------------------

### Configuration errors versus serial errors

Registration and configuration methods return `bool` and update
`lastError()` when they fail. Setup-time errors are not automatically
printed to the serial stream. Check `lastError()` after each
registration call.

Errors detected while parsing or executing serial commands are printed
to the configured stream as negative numeric lines.

``` cpp
if (!jurvo.newServo("A", 5, Jurvo::AJP::degree(0), Jurvo::AJP::degree(90), Jurvo::AJP::degree(180))) {
    Serial.println(jurvo.lastError());
}
```

## Configuration

Compile-time settings are defined near the top of `AJP.h`. Adjust them
to suit the target board's memory, timing, and capacity requirements.

  ------------------------------------------------------------------------------------------
  Definition                                                   Default Purpose
  --------------------------------------- ---------------------------- ---------------------
  `JURVO_AJP_DEFAULT_BAUD_RATE`                               `115200` Default baud rate
                                                                       used by `setup()`.

  `JURVO_AJP_DEFAULT_STEP_CENTIDEGREES`                          `100` Default step in
                                                                       hundredths of a
                                                                       degree.

  `JURVO_AJP_DEFAULT_DELAY_MS`                                    `20` Default delay between
                                                                       steps.

  `JURVO_AJP_MAX_SERVOS`                                           `8` Maximum registered
                                                                       servos.

  `JURVO_AJP_MAX_FUNCTIONS`                                        `8` Maximum registered
                                                                       functions.

  `JURVO_AJP_MAX_MACROS`                                           `8` Maximum registered
                                                                       custom macros.

  `JURVO_AJP_MAX_NAME_LENGTH`                                     `16` Maximum identifier
                                                                       length.

  `JURVO_AJP_MAX_QUEUED_COMMANDS`                                  `8` Number of pending
                                                                       commands.

  `JURVO_AJP_MAX_INPUT_PER_RUNTIME`                               `32` Maximum serial
                                                                       characters processed
                                                                       per runtime call.

  `JURVO_AJP_COMMAND_TIMEOUT_MS`                                `1000` Maximum
                                                                       inter-character wait.
                                                                       Set to `0` to
                                                                       disable.
  ------------------------------------------------------------------------------------------

Configuration ranges are validated at compile time. Name length must be
between 7 and 32 characters, registry capacities between 1 and 255, and
numeric timing values must fit the supported signed-millisecond range.

### Runtime defaults

Global defaults can also be changed after constructing the AJP object:

``` cpp
jurvo.setDefaultStep(Jurvo::AJP::degree(0.5f));
jurvo.setDefaultDelay(30);
```

Read them using:

``` cpp
Jurvo::AJP::Angle step = jurvo.defaultStep();
uint32_t delayMs = jurvo.defaultDelay();
```

The step is stored as hundredths of a degree. Use `degree()` when
supplying an angle or step in ordinary degrees.

## API reference

The public API is declared in `AJP.h`.

  --------------------------------------------------------------------------------------------------------------
  Method                                                                     Purpose
  -------------------------------------------------------------------------- -----------------------------------
  `AJP()`                                                                    Construct an AJP instance.

  `setup(baudRate)`                                                          Initialize the global
                                                                             Arduino-compatible `Serial` port.

  `begin(Stream& serialPort)`                                                Attach AJP to an already
                                                                             initialized stream.

  `runtime()`                                                                Process input and service queued
                                                                             commands and movement.

  `newServo(name, pin, minimum, between, maximum, minPulseUs, maxPulseUs)`   Register and attach a servo. Pulse
                                                                             arguments are optional.

  `newFunction(name, defaultValue, callback, context)`                       Register a C++ function callback.

  `newMacro(name, step, delayMs)`                                            Register a movement profile.

  `setDefaultStep(step)`                                                     Change the global default movement
                                                                             step.

  `setDefaultDelay(delayMs)`                                                 Change the global default movement
                                                                             delay.

  `defaultStep()`                                                            Read the global default step.

  `defaultDelay()`                                                           Read the global default delay.

  `servoCount()`                                                             Get the number of registered
                                                                             servos.

  `functionCount()`                                                          Get the number of registered
                                                                             functions.

  `macroCount()`                                                             Get the number of registered custom
                                                                             macros.

  `lastError()`                                                              Read the most recent AJP error.

  `degree(float)`                                                            Convert degrees to AJP's
                                                                             fixed-point angle representation.
  --------------------------------------------------------------------------------------------------------------

### Using a different serial stream

`setup()` uses the global Arduino-compatible `Serial` object. To use
another `Stream`, initialize it yourself and pass it to `begin()`:

``` cpp
Serial1.begin(115200);
jurvo.begin(Serial1);
```

`begin()` only connects AJP to the stream. It does not initialize the
serial peripheral or configure its baud rate.

## Important notes

> \[!WARNING\] Power servos from a suitable external supply when
> required by their current draw. Connect the external supply ground to
> the controller ground. Do not assume a microcontroller board's logic
> supply can safely power multiple servos.

-   **Mechanical limits matter.** Configure each servo's minimum,
    between, and maximum values to match the actual mechanism.
-   **AJP tracks commanded position, not measured position.** Its
    logical position is updated from commands. A standard servo does not
    confirm that its shaft physically reached the target.
-   **`instant` is not physical teleportation.** It skips AJP's step
    scheduling, but the servo still moves at its own physical speed.
-   **Keep callbacks short.** Blocking callbacks prevent the runtime
    from processing serial input and scheduled movement.
-   **Register before commanding.** Register servos, functions, and
    macros during setup. AJP prevents registry changes while commands
    are queued or an operation is active.
-   **Respect hardware resources.** Servo-control peripherals have
    platform-specific timer, pin, and channel limitations. AJP's
    configured servo capacity does not override hardware limitations.
-   **Validate incoming commands.** AJP checks syntax, identifiers,
    numeric ranges, servo limits, queue capacity, and registered
    functions/macros. The application remains responsible for ensuring
    that commands are safe for the connected mechanism.

AJP aims to make embedded control commands readable and execution
predictable. The hardware, unfortunately, has not yet agreed to obey the
laws of ideal mathematics.
