---
sidebar_position: 1
title: What it is
---

# What it is

A C++17 library that works out the sound of an engine from its geometry: bore and stroke, firing order, the lengths of its pipes, its silencers,
its turbo. Nothing is recorded. Change the exhaust of a V8 so that both banks share a pipe, and the burble goes, for the same reason it would on
the car.

[Try it in your browser](pathname:///lab/index.html): pick an engine, open the throttle, change a pipe.

There are two models:

- **The full one** follows the pressure waves through every pipe as the engine runs. It is for the car you sit in.
- [**The fast one**](./fast.md) is worked out from the full one beforehand, one small file for each engine. It is for the other cars in the race.

It was written for the racing game Cold Intake, and it can be used without it. The licence is MIT.

:::note
Built and tested on Linux and in Chrome. Windows and macOS are not proven yet.
:::
