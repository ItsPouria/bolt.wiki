# Architecture

Bolt is not one crate; it is two, with a deliberately strict boundary between them. This page explains what each crate does, why the split exists, and the vocabulary that flows across the boundary. Once you understand this page, every other page in the wiki is just detail.

---

## 1. The Two Crates

```
        your game / examples
                 │
                 ▼
┌─────────────────────────────────┐
│            bolt-bevy            │
│  Bevy plugin, components        │
│  (RigidBody, Collider, ...)     │
│  ECS synchronization systems    │
│                                 │
│  speaks: Bevy (Components,      │
│  Resources, schedules)          │
└───────────────┬─────────────────┘
                │  translate…        Component data goes IN
                │  …and delegate     Core vocabulary comes OUT
                ▼
┌─────────────────────────────────┐
│            bolt-core            │
│  Engine-agnostic Jolt runtime   │
│  PhysicsWorld, WorldConfig,     │
│  BodySpawn, ShapeSpec,          │
│  opaque BodyHandle              │
│                                 │
│  ZERO Bevy dependencies         │
└───────────────┬─────────────────┘
                ▼
┌─────────────────────────────────┐
│      rolt / joltc-sys (FFI)     │   ← FFI: the layer where Rust
│      C++ Jolt Physics engine    │     calls into C++ code
└─────────────────────────────────┘
```

- **`bolt-core`** owns the physics: world lifecycle, body management, collision layers, and shape construction. It has **zero Bevy dependencies**: its only dependencies are `rolt`/`joltc-sys` (the Rust bindings to Jolt) and `glam` (the math library). This is not an aspiration; it is enforced by `bolt-core/Cargo.toml`, which simply cannot see Bevy.
- **`bolt-bevy`** is a *thin translator*: Bevy components in, core vocabulary out, delegate everything. It contains no physics algorithms of its own.

### Why decouple at all?

Three concrete payoffs:

1. **Bolt works without Bevy.** [`bolt-examples/src/bin/headless_bench.rs`](https://github.com/ItsPouria/bolt/blob/master/bolt-examples/src/bin/headless_bench.rs) drives `bolt-core` directly (no window, no renderer, no ECS) and benchmarks 1000 simulated bodies. The same crate could power a server-side physics simulation or a different engine entirely. See [Testing Strategy](Testing-Strategy) for why this benchmark matters in practice.
2. **The boundary keeps engine churn out of the physics core.** Bevy's API changes every release cycle. When that happens, only `bolt-bevy` (a few small files) needs updating. `bolt-core` compiles untouched.
3. **Testability.** `bolt-core` can be unit-tested without spinning up a Bevy `App`, which keeps its test suite fast and focused (see [Testing Strategy](Testing-Strategy)).

---

## 2. Translate-and-Delegate

`bolt-bevy` follows one pattern everywhere, sometimes called an **anti-corruption layer**, a translation boundary that stops foreign concepts (Jolt's C++ types) from leaking into your domain (Bevy's ECS). The rule is:

> Bevy component data goes in, `bolt-core` vocabulary comes out, and the wrapper delegates every operation to the wrapped `bolt_core::PhysicsWorld`.

Walk the actual code. This is the whole pattern, from `bolt-bevy/src/world.rs`:

```rust
// bolt-bevy/src/world.rs
#[derive(Resource)]
pub struct PhysicsWorld(pub(crate) CorePhysicsWorld);
```

The Bevy resource *wraps* the core world (the field is `pub(crate)`, so outsiders must go through methods). Translation happens before delegation:

```rust
// bolt-bevy/src/world.rs — inside spawn_body
let body_type = match rigidbody {
    RigidBody::Dynamic => BodyType::Dynamic,
    RigidBody::Static => BodyType::Static,
    RigidBody::Kinematic => BodyType::Kinematic,
};

let spawn = BodySpawn {
    shape: collider.to_spec(scale),
    body_type,
    position,
    rotation,
    linear_velocity,
    angular_velocity,
    linear_damping,
    angular_damping,
    user_data: entity.to_bits(),
    use_ccd,
};

let result = self.0.spawn_body(spawn);
```

Every method on the wrapper is this shape: convert, call the identical method on `self.0`, return. There is exactly **one** place in the codebase where Bevy data becomes physics data.

A hard rule follows from this: **no Jolt/`rolt` type appears in `bolt-bevy`'s public API.** If you use `bolt-bevy`, you never import `rolt`. Earlier versions made one acknowledged exception — a `physics_system()` passthrough handing you a `rolt::PhysicsSystem` *borrowed from core* — but it was removed (tracked in [issue #3](https://github.com/ItsPouria/bolt/issues/3)): `rolt` exposes mutators like `destroy_body` as safe `&self` methods, so through the passthrough safe code could destroy bodies behind the [slot table](bolt-core-World)'s back and mutate Jolt state through a shared reference — desyncing handle validation and falsifying the reviewed `unsafe impl Sync` the wrapper leans on. Today the rule is not a convention but a property of the dependency graph: `bolt-bevy` has no `rolt` dependency at all, so a `rolt` type in its public API would not compile.

---

## 3. The Mirror-Type Vocabulary

Because the two crates can't share types (see [decision 6](#5-the-decisions) below), `bolt-bevy` defines *mirror types*, essentially user-facing components that look like their core twins but are separate types:

| bolt-bevy (Bevy side)        | bolt-core (engine side)   | Converted by |
|------------------------------|---------------------------|--------------|
| `RigidBody` (component)      | `BodyType` (enum)         | `match` in `PhysicsWorld::spawn_body` |
| `Collider` (component)       | `ShapeSpec` (enum)        | `Collider::to_spec(scale)` |
| `PhysicsConfig` (resource)   | `WorldConfig` (plain data)| `From<&PhysicsConfig> for WorldConfig` |
| `BodySpawnRequest` (parameter object, borrowed) | `BodySpawn` (parameter object) | built inside bolt-bevy's `PhysicsWorld::spawn_body` |

Why mirrors instead of one shared type? A Bevy component needs `#[derive(Component, Reflect)]`, which comes from `bevy_ecs`. If `bolt-core` exposed the same types, it would need `bevy_reflect` too, and the zero-Bevy-dependency rule would be dead. So each side owns its type, and the [wrapper](bolt-bevy-Wrapper-and-Plugin) translates at the boundary. The cost is a handful of `match` statements; the benefit is that `bolt-core` stays portable forever.

Not everything that crosses the boundary is a mirror, though. The types the wrapper's API *returns* — [`BodyHandle`](bolt-core-World) and `RayHit` (from the [raycast](bolt-core-World)) — are core's own types, unconverted: they cross by **re-export**, published from `bolt_bevy::world` and the [prelude](bolt-bevy-Wrapper-and-Plugin) so callers can name them without depending on `bolt-core` directly. That doesn't soften the [Jolt-type rule](#2-translate-and-delegate) above: the rule bans `rolt`/`joltc-sys` types in bolt-bevy's public API, and bolt-core's own vocabulary is precisely what's allowed through.

---

## 4. Addressing Bodies: Opaque Handles

Bodies in the physics world are addressed by [`BodyHandle`](bolt-core-World), an *opaque* type, meaning its internals are private and the only way to obtain one is for the world to mint it for you (`spawn_body` returns it; you can never construct it from raw bits).

Why does this matter? Jolt identifies bodies with a raw 32-bit `BodyID`. If Bolt exposed those directly, user code could invent a plausible-looking number and pass it in. At best the engine would do something bizarre; at worst it would corrupt state. Wrapping the ID in a newtype with a private field makes forgery a *type error*, not a runtime bug. The world then validates every handle against a [slot table](bolt-core-World) and rejects stale ones (handles whose body was destroyed and whose slot was recycled).

You receive handles wrapped in a [`JoltBody`](bolt-bevy-Components) component; call `.handle()` to get the `BodyHandle` out.

---

## 5. The Decisions

Bolt 0.2.0 was a ground-up refactor (tracked in [issue #2](https://github.com/ItsPouria/bolt/issues/2)). Each architectural choice was made against a rejected alternative. The summary table is here; each linked page explains its decision in context.

| # | Decision | Rejected alternative | Why |
|---|----------|----------------------|-----|
| 1 | Dense [generation slot table](bolt-core-World) for handle validation | `HashMap<BodyId, UserData>` | Hot-path validation becomes one masked compare on contiguous memory instead of a hashed lookup: no SipHash on every physics API call, and stale handles are rejected by a generation match. |
| 2 | Opaque [`BodyHandle`](bolt-core-World) | Raw `rolt::BodyId` in the public API | Unforgeability at the type level; the spec called raw-ID forging a soundness hole. |
| 3 | Hand-rolled, glam-free `joltc-sys` FFI in `bolt-core` | `rolt`'s wrapper methods (which take `rolt`'s `Vec3`) | Historical: Bevy 0.19 used glam 0.32 while `rolt` used 0.33. The two `Vec3` types were incompatible, so core marshalled fields by hand into `JPC_Vec3`. Bevy 0.20 unified glam at 0.33, so this can now be simplified; documented as a cleanup opportunity, not a permanent choice. See [Shapes & Layers](bolt-core-Shapes-and-Layers). |
| 4 | [`BodySpawn`](bolt-core-World) parameter object (second application: bolt-bevy's `BodySpawnRequest`) | A 9-argument `spawn_body` function | A struct with named fields can't have its arguments swapped or misordered at call sites, defaults live in one place, and adding a field later doesn't change any signature — proven when #8 added the two damping fields and every struct-update call site compiled untouched. |
| 5 | Scale baked into [`ShapeSpec`](bolt-bevy-Components) at the boundary (`Collider::to_spec(scale)`) | Passing a transform/scale into `bolt-core` | Core never sees a transform; geometry arrives with final dimensions pre-multiplied. The physics runtime stays pure data-in/data-out. |
| 6 | [Mirror types](#3-the-mirror-type-vocabulary) at the crate boundary | Shared types in `bolt-core` | Reflection (`#[derive(Reflect)]`) can't cross the crate boundary without dragging `bevy_reflect` into core, breaking zero-Bevy-dependency. |
| 7 | `collision_steps` stays bevy-side in [`PhysicsConfig`](bolt-bevy-Wrapper-and-Plugin), not in `WorldConfig` | Putting it in `WorldConfig` | It is not a property of the world; it is a per-tick *stepping policy* chosen by the host application each frame. World construction parameters are fixed at startup; step policy can vary per call. |

---

## Where to next

- [The Physics World](bolt-core-World): the deep dive into `bolt-core/src/world.rs`, including the slot-table internals and every `unsafe` block's safety contract.
- [Components](bolt-bevy-Components): what you actually type as a Bolt user.
- [Systems & the FixedUpdate Pipeline](bolt-bevy-Systems): how the two crates talk once per tick.
