# ZygoCore

My general-purpose C++20 library for Visual Studio: math, a physics engine for articulated robots, neural networks and reinforcement learning, and the small utilities everything else needs. Written from scratch.

It is the base of my robotics projects: the robot-dog simulator [RoboDog_Sim](https://github.com/ValkaVales/RoboDog_Sim), the RL training in [TestRobotPPO](https://github.com/ValkaVales/TestRobotPPO), and the graphics library [ZygoGL](https://github.com/ValkaVales/ZygoGL). An embedded subset of it also runs on the robot itself, inside [Stm32_MyLib](https://github.com/ValkaVales/Stm32_MyLib).

## What's inside

Everything lives under `src/zygo/`, in the namespace `zygo`.

| Folder | Contents |
|---|---|
| `core/` | basic types (`Real` and fixed-width integers), asserts, memory and string helpers, endianness, encodings, a stopwatch |
| `math/` | vectors, small fixed-size matrices and a general matrix, quaternions, big integers, common helpers |
| `geometry/` | primitives, segments, intersection tests |
| `physics/` | a rigid-body engine built for walking robots: bodies assembled from shapes (box, sphere, capsule, cylinder), hinge joints with limits and velocity / position / torque motors, articulated bodies with an optional reduced-coordinate (joint-space) solver, foot contacts against terrain (including generated height fields), substepping, world snapshots |
| `ai/nn/` | dense layers, activations, distributions, optimizers, running normalizers, an actor-critic network |
| `ai/rl/` | the environment interface, PPO with a rollout buffer, and parallel PPO (one thread per environment) |
| `control/pid/` | a PID controller with derivative, second-derivative and adaptive-damping terms |
| `containers/` | a circular buffer, min/max helpers |
| `crypto/` | AES, SHA-256 |
| `random/` | thread-local random generators, weighted choice |
| `app/` | a simulation clock with stepping control |
| `io_helpers/`, `dbg/` | serialization of vectors and matrices, file names, debug printing |

## Building

Visual Studio 2022 (toolset v143), C++20, x64. Open `ZygoCore.sln` and build `Debug|x64` or `Release|x64`: the result is the static library `ZygoCore.lib`.

## Using it in a project

Clone ZygoCore next to your project, so that both folders share a parent:

```
git clone https://github.com/ValkaVales/ZygoCore.git
```

Then, in your project:

- add `..\ZygoCore\src` to the include directories and include headers as `#include <zygo/...>`;
- add `..\ZygoCore\ZygoCore.vcxproj` to your solution and reference it from your project (Add → Reference). Visual Studio then builds and links the library by itself.

[RoboDog_Sim](https://github.com/ValkaVales/RoboDog_Sim) is a complete example of this setup.

## License

This project is licensed under the Apache License, Version 2.0.

Copyright 2026 Oleksii Kharkov.

See the `LICENSE` file for details.
