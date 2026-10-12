# Overview & Setup

Welcome to the **Bolt** project! Bolt is a high-performance [Jolt Physics](https://github.com/jrouwe/JoltPhysics) integration for the [Bevy](https://bevyengine.org) game engine.

> ⚠️ **Work in Progress (WIP)**: This project is under active development. APIs are experimental and subject to breaking changes.

## 📁 Workspace Structure

The repository is structured as a Cargo workspace with three crates:

- **`bolt-core`**: The engine-agnostic Jolt physics runtime, covering world lifecycle, body management, collision layers, and shape construction. It has **zero Bevy dependencies** and can be used standalone with any ECS or renderer (see the headless benchmark, `bolt-examples/src/bin/headless_bench.rs`).
- **`bolt-bevy`**: The Bevy ECS integration, a thin translator that converts Bevy components (`RigidBody`, `Collider`) into `bolt-core`'s vocabulary and delegates. It provides the `BoltPlugin`, the `PhysicsWorld` resource, and the synchronization systems that bridge Jolt and Bevy.
- **`bolt-examples`**: Interactive and visual example applications (such as the 3D Hello World physics simulation) plus the headless physics benchmark.

## 🛠️ Prerequisites & Toolchain

Bolt heavily relies on C++ bindings (`joltc-sys`) to interface with the native Jolt Physics engine. Because of this FFI boundary, you must have specific toolchains installed to build the project locally.

### 1. Rust Toolchain
You need a 2024 edition compatible Rust toolchain.
- Stable ≥ `1.95` (see the README's Prerequisites).

### 2. C++ Compiler & Standard Library
Because Jolt is written in C++, a compatible compiler is required during the build step:
- **Linux**: `g++` or `clang++` with `libstdc++`.
- **macOS**: Xcode Command Line Tools (which provides `libc++`).
- **Windows**: MSVC build tools or MinGW (providing `libstdc++`).

## 🧪 Testing and Verification

Once your toolchain is set up, you can verify your environment by running the test suite:

```bash
# Run all tests across the entire workspace
cargo test --workspace

# Or specifically test the Bevy integration's unit tests
cargo test -p bolt-bevy --lib

# Or run one crate's public-boundary contract suite (bolt-core handles)
cargo test -p bolt-core --test handles
```

To run a visual example, always use `--release`. Debug builds of Bevy are 10–50× slower and will lie to you about performance:

```bash
cargo run --release -p bolt-examples --bin hello_world
```

For a renderer-free performance check, the headless benchmark drives `bolt-core` directly:

```bash
cargo run --release -p bolt-examples --bin headless_bench -- 1000 1
```
