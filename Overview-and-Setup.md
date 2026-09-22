# Overview & Setup

Welcome to the **Bolt** project! Bolt is a high-performance [Jolt Physics](https://github.com/jrouwe/JoltPhysics) integration for the [Bevy](https://bevyengine.org) game engine.

> ⚠️ **Work in Progress (WIP)**: This project is under active development. APIs are experimental and subject to breaking changes.

## 📁 Workspace Structure

The repository is structured as a Cargo workspace with three primary crates:

- **`bolt-core`**: Designed to be the engine-agnostic core physics abstractions and Jolt wrapper types. Currently, it acts as a foundational scaffold.
- **`bolt-bevy`**: The Bevy ECS integration. It includes the `BoltPlugin`, components (like `RigidBody` and `Collider`), resources, and the synchronization systems required to bridge Jolt and Bevy seamlessly.
- **`bolt-examples`**: Contains interactive and visual example applications (such as the 3D Hello World physics simulation) to demonstrate the engine's capabilities.

## 🛠️ Prerequisites & Toolchain

Bolt heavily relies on C++ bindings (`joltc-sys`) to interface with the native Jolt Physics engine. Because of this FFI boundary, you must have specific toolchains installed to build the project locally.

### 1. Rust Toolchain
You need a 2024 edition compatible Rust toolchain.
- Use `nightly` or a stable version $\ge$ `1.85`.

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

# Or specifically test the Bevy integration
cargo test -p bolt-bevy --lib
```

To run a visual example:

```bash
cargo run --bin hello_world -p bolt-examples
```
