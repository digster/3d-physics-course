# 3D Physics From Scratch

[![CI](https://github.com/digster/3d-physics-course/actions/workflows/ci.yml/badge.svg)](https://github.com/digster/3d-physics-course/actions/workflows/ci.yml)

A hands-on tutorial for learning **3D physics** by building a small physics
engine from nothing but vectors and Newton's laws — in **C++20** and **SDL3**.

Every concept ships as a pair:

- a **runnable demo** (`chapters/NN-topic/main.cpp`) — small, self-contained,
  and heavily commented, and
- an **in-depth documentation page** (`docs/chapters/NN-topic.html`) that
  explains the intuition, the math (with diagrams), and the implementation.

There is **no engine dependency** — no Bullet, no Jolt, no PhysX. We write the
integrators, the collision detection, and the constraint solver ourselves,
because understanding *why* they work is the entire point. There is also **no
graphics dependency** beyond SDL3: the demos use a tiny software 3D renderer
that we build in Part I, so the 3D math is tutorial content rather than a
black box.

> **New here? Start with [`docs/index.html`](docs/index.html)** — open it in
> any browser (no server or build step required) for the full curriculum,
> reading order, and diagrams.

---

## What you will build

The curriculum runs from "what is a vector" to a small but real rigid-body
engine with joints and soft bodies:

| Part | Chapters | You learn to… |
|------|----------|---------------|
| I · Foundations        | 1–5   | run an SDL3 loop, and build the vector/matrix/quaternion + software-render + numerical-integration toolkit everything else stands on |
| II · Particles & Forces| 6–9   | simulate points under forces: fountains, springs, ropes, cloth |
| III · Rigid Bodies     | 10–11 | rotate bodies correctly with quaternions and inertia tensors |
| IV · Collision Detection| 12–15| find contacts: broadphase, SAT, GJK/EPA |
| V · Collision Response | 16–18 | make things bounce, rest, stack, and sleep with an impulse solver |
| VI · Constraints & Joints| 19  | connect bodies: chains, hinges, ragdolls |
| VII · Beyond Rigid Bodies| 20  | XPBD soft bodies (jello) |

*(All seven parts — twenty chapters — are complete.)*

---

## Quick start

### Prerequisites

- A C++20 compiler (AppleClang 15+, GCC 11+, or MSVC 2022)
- [CMake](https://cmake.org/) 3.16+
- [SDL3](https://libsdl.org/) — optional. If it is not installed, the build
  fetches and compiles it, which adds a minute or two to the first build.

**macOS:** `brew install sdl3 cmake`

**Windows:** Visual Studio 2022 with the C++ workload and CMake. SDL3 is fetched for
you. Visual Studio puts binaries in `build\bin\RelWithDebInfo\`, so add
`--config RelWithDebInfo` to the build command and `-C RelWithDebInfo` to `ctest`.

#### Linux packages

If your distribution has an SDL3 package (`libsdl3-dev` on Debian 13 and Ubuntu 25.04
or newer), install that. Otherwise the build compiles SDL3 itself, and for that it needs
the desktop's development headers. On Debian and Ubuntu:

```sh
sudo apt-get install build-essential cmake git libx11-dev libxext-dev libxrandr-dev \
  libxcursor-dev libxfixes-dev libxi-dev libxss-dev libxtst-dev libxkbcommon-dev \
  libwayland-dev libegl1-mesa-dev
```

SDL lists the packages for other distributions in its
[Linux build notes](https://wiki.libsdl.org/SDL3/README-linux#build-dependencies).

### Build

```sh
cmake -B build
cmake --build build -j 4
```

All demo binaries land in `build/bin/`.

### Run a demo

```sh
./build/bin/ch01_hello_sdl3      # the first chapter
./build/bin/ch05_integration     # numerical integration playground
./build/bin/ch09_cloth           # a flag waving in the wind (Part II finale)
./build/bin/ch11_rigidbody       # the self-flipping Dzhanibekov T-handle (Part III)
./build/bin/ch12_broadphase      # 140 bodies: broadphase candidate pairs (Part IV)
./build/bin/ch15_gjk             # GJK/EPA on arbitrary convex shapes (Part IV)
./build/bin/ch17_friction        # box stacks & a pyramid: the impulse solver (Part V)
./build/bin/ch18_resting         # a pile settles and falls asleep (Part V)
./build/bin/ch19_joints          # a chain, a hinged trapdoor, and a ragdoll (Part VI)
./build/bin/ch20_xpbd            # a jello cube that squishes and springs back (Part VII)
```

Every 3D demo shares the same controls:

| Input | Action |
|-------|--------|
| Left-drag | Orbit the camera |
| Mouse wheel | Zoom |
| `Space` | Pause / resume the simulation |
| `.` | Single-step one physics tick (while paused) |
| `R` | Reset the scene |
| `1`–`9` | Switch scene variant |
| `W` | Toggle wireframe |
| `H` | Toggle the on-screen help/HUD |
| `Esc` | Quit |

### Run the tests

```sh
ctest --test-dir build --output-on-failure -j 4
```

That runs the unit tests, then every scene of every chapter with no window. Each demo
simulates at least five seconds and checks its own physics: the tower is still standing,
no ball left the bin, the joints hold. The screenshots land in `build/selftest/`. If you
have [Node](https://nodejs.org/), it also checks the docs for broken links and missing
sections (`node tests/check_docs.mjs`).

To try a single scene the same way:

```sh
./build/bin/ch17_friction --selftest --scene 1 --frames 2400 --shot tower.bmp
```

Working on the engine only? This skips SDL and the demos, and adds memory and
undefined-behaviour checks:

```sh
cmake -B build-engine -DPHYS3D_BUILD_DEMOS=OFF -DPHYS3D_SANITIZE=ON
cmake --build build-engine -j 4
ctest --test-dir build-engine --output-on-failure
```

[GitHub Actions](.github/workflows/ci.yml) runs all of this on Linux, macOS, and Windows
for every push.

---

## Repository layout

```
common/     Reusable framework introduced in Part I:
  math/       vec3, vec4, mat4, quat  (header-only, exhaustively commented)
  render/     orbit camera, software renderer, mesh primitives, debug draw
  app.*       window + fixed-timestep loop + input + HUD + --selftest harness
physics/    The from-scratch engine (added starting in Part II)
chapters/   One tiny executable per chapter (NN-topic/main.cpp)
tests/      doctest unit tests for the engine, math, and mesh code
docs/        Static HTML tutorial — open docs/index.html, no build step
```

See [`ARCHITECTURE.md`](ARCHITECTURE.md) for the "why" behind the structure and
the data flow through the software renderer and the physics step.

## License

MIT — see [`LICENSE`](LICENSE).
