# Jurvo

**A lightweight family of communication protocols for servo-driven and robotic systems.**

Jurvo is a collection of communication protocols designed to make it easier to connect, coordinate, and control servo-based hardware. It gives developers a consistent way to communicate with microcontrollers, controllers, and embedded robotic systems, so they can spend less time building custom communication layers and more time integrating hardware and developing the behavior of their machines.

Jurvo takes a practical approach to protocol design: keep communication straightforward, make the control model easy to understand, and keep integration simple. The goal is to make a protocol quick to adopt, flexible enough to adapt to different projects, and predictable to use in real embedded systems.

## Protocols

Jurvo provides two complementary approaches to servo control.

### AJP — Absolute Jurvo Protocol

AJP is the absolute-control variant. It is designed for commands that specify a servo's target position directly, using its configured motion range and reference position.

See the [AJP documentation](AJP/README.md) for its implementation, setup instructions, capabilities, and usage examples.

### RJP — Relative Jurvo Protocol

RJP is the relative-control variant. It is designed for commands that describe movement in relation to a servo's current position, rather than specifying only an absolute destination.

See the [RJP documentation](RJP/README.md) for its implementation, setup instructions, capabilities, and usage examples.

## Why Jurvo?

Robotic projects often involve several devices that need to communicate reliably: microcontrollers, servo controllers, actuators, and the software coordinating them. Every project can build its own command format and communication layer, but doing so repeatedly adds work and creates another piece of custom code to maintain.

Jurvo aims to make that part simpler.

- **Straightforward integration** — keep the communication layer easy to bring into an embedded project.
- **Clear control models** — choose absolute or relative control according to the needs of the mechanism.
- **Developer-focused design** — keep commands understandable and leave room for project-specific hardware and behaviour.
- **Lightweight implementation** — make the protocols practical for microcontroller-based systems.
- **Room to adapt** — use the protocol as a foundation without making every robotic project follow the same hardware design.

The intention is not to hide the hardware from the developer. It is to remove unnecessary communication work between the developer and the hardware.

## Getting started

1. Decide whether your project is better suited to absolute positioning or relative movement.
2. Open the corresponding protocol folder: `AJP/` or `RJP/`.
3. Follow that protocol's README for setup, configuration, and examples.
4. Integrate the implementation with your microcontroller and servo hardware.

## Design philosophy

Jurvo is built around a simple idea: **the communication between a developer's code and a robotic system should be easier to work with, not another subsystem that needs to be reinvented for every project.**

The protocol should be quick to understand, practical to implement, and predictable during operation. The application should remain free to focus on the robot, mechanism, or system being built.
