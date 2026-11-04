Welcome to the **Bolt** wiki! Bolt is a high-performance [Jolt Physics](https://github.com/jrouwe/JoltPhysics) integration for the [Bevy](https://bevyengine.org) game engine, built as two crates: an engine-agnostic physics runtime (`bolt-core`) and a thin Bevy translator (`bolt-bevy`).

These pages assume you know Rust syntax but not physics engines. Jargon is defined on first use, and every page walks the real source code, so you should finish each one able to modify the code yourself.

## Table of Contents

### Getting Started
- [Overview & Setup](Overview-and-Setup): what Bolt is, toolchain prerequisites, verifying your build
- [Architecture](Architecture): the two-crate boundary, translate-and-delegate, the mirror-type vocabulary, and the decisions behind them

### bolt-core: the engine-agnostic Jolt runtime
- [The Physics World (`world.rs`)](bolt-core-World): `PhysicsWorld`, `WorldConfig`, `BodySpawn`, opaque `BodyHandle`, the slot table, the movement and push (force/torque/impulse) families, and teardown ordering
- [Shapes & Layers](bolt-core-Shapes-and-Layers): the shape factory, shape ownership, object vs. broadphase layers, and the one-time Jolt bootstrap

### bolt-bevy: the Bevy integration
- [Components](bolt-bevy-Components): `RigidBody`, `Collider` (and its scale-baking policy), `JoltBody`, velocity, damping, and push components (`ExternalForce`/`ExternalTorque`/`ExternalImpulse`)
- [Wrapper & Plugin](bolt-bevy-Wrapper-and-Plugin): the `PhysicsWorld` resource and its delegates (including the push family), `PhysicsConfig` → `WorldConfig`, schedule wiring, gravity
- [Systems & the FixedUpdate Pipeline](bolt-bevy-Systems): the six-stage `PhysicsSet` pipeline — including the ApplyForces stage that applies the push components — change detection, and lifecycle observers

### Physics & Practice
- [Physics Concepts](Physics-Concepts): gravity, motion types, velocities, damping, applied forces and impulses, CCD, active vs. sleeping bodies, determinism
- [Testing Strategy](Testing-Strategy): the three test tiers, handle forging vs. contract tests, the headless benchmark, and the AddressSanitizer net underneath
- [CI Pipeline](CI-Pipeline): every job in `ci.yml` — the bug class each guards against, and the workflow-level hardening (`--locked`, least privilege, cancellation)
- [Debugging & Performance: A WSL Case Study](Debugging-Performance-WSL): when "slow physics" is actually software rendering

### Reference
- [Coordinate Systems, Affine Transforms & Hierarchies](Coordinate-Systems-and-Hierarchies): parenting, world vs. local space, and the double-transformation bug
- [Glossary](Glossary): every piece of jargon used in this wiki, defined in depth
