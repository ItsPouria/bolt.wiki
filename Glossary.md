# Glossary

Every piece of jargon used in this wiki, alphabetically. Each entry answers three questions: *what is it*, *why is it here*, and *what breaks without it*. Where a fuller treatment exists, the entry links to it.

### Accumulator

The per-body slot where [`add_force`/`add_torque`](bolt-core-World) contributions pile up until the next [`step`](bolt-core-World) consumes and clears them (Jolt resets it per body in the last collision substep). Calls within one tick sum; nothing survives a step — which is why a sustained push re-issues every fixed tick. See [applied pushes](Physics-Concepts). *What breaks without the clear:* a one-time thrust would accelerate a body forever.

### Active body

A body currently being simulated (awake). See [Sleeping body](#sleeping-body). Bolt exposes it as [`is_active`](bolt-core-World). What breaks without the concept: you'd run expensive per-body logic on the thousands of bodies that are actually motionless.

### AddressSanitizer (ASan)

A memory-error detector built into the compiler toolchain — a compiler flag, not a crate. Instrumented builds check every memory access and report heap-use-after-free, double-free, and buffer overflows at the exact line they happen, with allocated-by/freed-by stack traces. Bolt's CI runs `bolt-core`'s suite under ASan with *both sides of the FFI boundary instrumented* (Rust via `RUSTFLAGS`, Jolt's C++ via `CFLAGS`/`CXXFLAGS`), because Rust's guarantees stop at the [FFI](#ffi-foreign-function-interface) and none of the [test tiers](Testing-Strategy) can see silent C++ heap corruption. See [Testing Strategy](Testing-Strategy) and [CI Pipeline](CI-Pipeline). *What breaks without it:* a double-destroy of a Jolt body corrupts the C++ heap with no panic and no error — the crash surfaces elsewhere, later, or never.

### Anti-corruption layer

A translation boundary that stops a foreign system's concepts from leaking into your domain. Bolt-bevy is one: Jolt's C++ types stop at [`bolt-core`](Architecture)'s boundary, and Bevy code never sees a `rolt` type. *What breaks without it:* Jolt's API shape would dictate Bolt's user-facing API, and every upstream Jolt change would ripple into user code.

### [`ApplyDeferred`](bolt-bevy-Systems)

Bevy's built-in system that forces all queued `Commands` (component inserts, spawns…) to be applied at that exact point in a schedule. *Why it's here:* Bolt places it right after the Spawn stage so `JoltBody` is visible to the same tick's later systems. *What breaks without it:* a newly spawned or respawned entity's initial velocity would be silently skipped for one tick.

### Archetype

Bevy's internal storage grouping: all entities with the same *set* of component types live together in one archetype. *Why you care:* query filters like `Without<StaticMarker>` exclude entire archetypes from iteration rather than testing entities one by one; this is why the [StaticMarker](bolt-bevy-Components) filter costs approximately nothing.

### Black-box test

A test that uses only an interface's public API, like an external consumer would. Contrast [white-box test](#white-box-test). See [Testing Strategy](Testing-Strategy).

### BodyHandle

Bolt's unforgeable address to a physics body: a newtype with a private field wrapping Jolt's raw body ID. Minted only by `spawn_body`, validated against the [slot table](#slot-table) on every use, rejected when stale. See [The Physics World](bolt-core-World). *What breaks without it:* raw IDs could be forged as plain integers, and a plausible-looking guess could address a body the caller has no business touching (spec §2.1 called this a soundness hole).

### Broadphase

The cheap, coarse pass of a physics step that answers "which pairs of bodies *might* be touching?" using bounding volumes in a spatial tree. See [Physics Concepts](Physics-Concepts). *What breaks without it:* N²/2 exact shape tests per step, ~50 million at 10,000 bodies.

### `bypass_change_detection()`

The Mut/DerefMut method that writes a component *without* marking it changed. Bolt uses it when `sync_transforms` writes physics-produced velocities back into `LinearVelocity`/`AngularVelocity` ([why it's load-bearing](bolt-bevy-Systems)). *What breaks without it:* physics output would look like user edits and echo back into the engine, and every moving body would appear "changed" every tick, defeating change detection entirely.

### CCD (Continuous Collision Detection)

A body motion quality that sweeps the body's entire movement through a step (instead of testing discrete positions), catching fast objects that would otherwise *tunnel* through thin walls between frames. Opt-in via the [`ContinuousCollision`](bolt-bevy-Components) marker. See [Physics Concepts](Physics-Concepts).

### Change detection

Bevy's per-component/per-resource bookkeeping of "was this modified since the last time this system ran," queried with `Changed<T>` filters and `Res::is_changed()`. *Why it's here:* it's how Bolt distinguishes user edits from physics output (see the [pipeline](bolt-bevy-Systems)). *What breaks without it:* Bolt would either re-upload every body every tick or overwrite user edits with physics state.

### Collision step / substep

One slice of a physics step: each `collision_steps` division runs the full broadphase→narrowphase→solver pipeline on a fraction of `delta_time`. More substeps = more accuracy = more CPU. Configured per tick via `PhysicsConfig.collision_steps` ([why it isn't in `WorldConfig`](bolt-bevy-Wrapper-and-Plugin)).

### Convex radius

A small rounding Jolt applies to box/cylinder edges that improves collision-detection stability. Bolt's default is 0.05 m, clamped down to a thin shape's smallest dimension so sub-5 cm geometry still builds. Sharp edges are a classic source of solver jitter. See [Shapes & Layers](bolt-core-Shapes-and-Layers).

### Coordinate space (local vs. world)

*Local* = relative to an entity's parent; *world* = absolute in the simulation. Bevy stores local; Jolt speaks world. The whole conversion story is [Coordinate Systems](Coordinate-Systems-and-Hierarchies).

### Damping (linear / angular)

A per-body drag that decays velocity exponentially: `v(t) = v₀·e^(−d·t)`, coefficient in **1/s**. Jolt's default `0.05` retains ~97.5% of a body's speed after half a second; `0.0` keeps analytic gameplay math exact. Bolt exposes it as the [`LinearDamping`/`AngularDamping` components](bolt-bevy-Components), **read once at spawn** (runtime mutation awaits [an upstream JoltC API](https://github.com/SecondHalfGames/JoltC/issues/28)); the world rejects non-finite or negative values rather than tripping Jolt's assert ([contract](bolt-core-World), [physics](Physics-Concepts)). *What breaks without the validation:* negative damping adds energy, and Jolt's own assert on it is a debug-build process abort.

### Dense table

An array indexed directly by ID with no hashing or gaps bookkeeping: slot `i` is at memory offset `i × size`. The [slot tables](bolt-core-World) are dense: validation is one masked compare on contiguous memory. Contrast the rejected `HashMap`, where every lookup is a hash and the memory is scattered.

### `#[derive(Resource)]`

The Bevy attribute that makes a type storable in the ECS world, reachable from systems as `Res<T>`/`ResMut<T>`. Bolt's `PhysicsWorld` and `Gravity` are resources ([why](bolt-bevy-Wrapper-and-Plugin)). *What breaks without it:* there would be nowhere global to *put* the simulation; systems couldn't share it.

### ECS (Entity Component System)

Bevy's architecture: *entities* are IDs, *components* are plain data attached to them, *systems* are functions that run over queries of components. Bolt's data model is entirely ECS components ([Components](bolt-bevy-Components)).

### Escape hatch

A deliberate, documented hole in an abstraction — a *historical* term in Bolt's docs: both hatches (bolt-bevy's `physics_system()` passthrough and bolt-core's getter of the same name) were removed for soundness ([issue #3](https://github.com/ItsPouria/bolt/issues/3)); raw Jolt access let safe code skip [handle validation](bolt-core-World). Unwrapped capabilities now arrive as validated `PhysicsWorld` methods instead — `user_data` was the first, `ray_cast` the second.

### FFI (Foreign Function Interface)

The boundary where Rust calls into another language: here, C++ (Jolt) via the `joltc-sys` bindings. Every `unsafe` block touching a `JPC_*` symbol is an FFI call. *What breaks without care:* mismatched struct layouts, leaked C++ allocations, use-after-free across the boundary, which is why each call site has a [SAFETY comment](#safety-comment).

### Fixed timestep / `FixedUpdate`

Running physics at a constant `delta_time` (Bevy's `FixedUpdate` schedule, 64 Hz default), regardless of frame rate. Slow frames run *more* steps (up to a catch-up limit) instead of longer ones. See [Physics Concepts](Physics-Concepts). *What breaks without it:* variable dt makes the integrator unstable: stacked bodies explode on frame drops.

### Force, torque, impulse (the push family)

The three ways to shove a *dynamic* body without hand-setting its velocity: `add_force` (a continuous push, in newtons), `add_torque` (a continuous spin, in newton-meters — its world-space vector is the spin axis, right-hand rule), `add_impulse` (an instant `Δv = impulse / mass` at the center of mass, in newton-seconds). Force and torque live one step in the [accumulator](#accumulator); impulse changes velocity the moment it lands and needs no re-issue. All three wake sleeping bodies — even a zero-valued call, which is why the ECS appliers skip zero vectors before calling — and Jolt itself ignores all three for static and kinematic bodies. The family is live at every layer: [bolt-core](bolt-core-World)'s API, [bolt-bevy's wrapper resource](bolt-bevy-Wrapper-and-Plugin), and the [`ExternalForce`/`ExternalTorque`/`ExternalImpulse` components](bolt-bevy-Components) applied by the pipeline's [ApplyForces stage](bolt-bevy-Systems). See [applied pushes](Physics-Concepts) and [the push family](bolt-core-World).

### FromWorld

Bevy's constructor trait for resources that need other resources to build. Bolt's `PhysicsWorld` uses it to pick up a `PhysicsConfig` and any `Gravity` resource already in the world at `init_resource` time — which is why the plugin initializes `Gravity` before `PhysicsWorld` ([walkthrough](bolt-bevy-Wrapper-and-Plugin)).

### Generation counter

The high 8 bits of a Jolt BodyID: a per-slot counter bumped every time the slot is freed and reused. Two handles can share an index while meaning different bodies; the generation tells them apart. See the [bit layout](bolt-core-World) and [slot table](#slot-table).

### Glam

The math library (Vec3, Quat, …) used by both Bevy and `bolt-core`. A historical glam version split between Bevy and `rolt` is the origin of [decision 3](Architecture) (hand-rolled FFI marshalling).

### Gravity (`Gravity` resource)

A global acceleration vector (default `(0, -9.81, 0)` m/s²) applied to all dynamic bodies; changes propagate into Jolt via change detection. See [Wrapper & Plugin](bolt-bevy-Wrapper-and-Plugin).

### Handle

Generic term for a reference to something owned elsewhere (here: a body inside a [`PhysicsWorld`](bolt-core-World)). Copies freely, doesn't grant ownership, validated on use.

### Immutable component (`#[component(immutable)]`)

A component Bevy won't let systems mutate in place. [`JoltBody`](bolt-bevy-Components) is immutable: the handle is assigned once at spawn; lifecycle changes remove/re-add the component instead. *What breaks without it:* a system could swap someone's entity↔body link.

### Jolt / rolt / joltc-sys

Three layers of the same stack: **Jolt** is the C++ physics engine; **joltc-sys** is the raw C-API binding (`JPC_*` functions and structs) Bolt calls via FFI; **rolt** is a safe Rust wrapper over those bindings, from which Bolt borrows a few safe types (`PhysicsSystem`, `BodyId`, layer traits). See [Architecture](Architecture).

### Kinematic body

A body immune to forces and gravity, moved only by code — velocity writes, `Transform` edits (claimed by the [`TransformDriven`](bolt-bevy-Components) marker and answered per tick with core's displacement-driven [`move_kinematic`](bolt-core-World)), or an outright teleport — that still pushes dynamic bodies around. See [Physics Concepts](Physics-Concepts) and [`RigidBody::Kinematic`](bolt-bevy-Components).

### `LastPhysicsSyncTick`

The resource where [`sync_transforms`](bolt-bevy-Systems) records its run's change tick; [`apply_user_transforms`](bolt-bevy-Systems) skips any `Changed<Transform>` whose tick matches, so physics-produced transform writes are never mistaken for user teleports. Public type, `pub(crate)` field — outsiders can't fabricate the tick. See [Systems](bolt-bevy-Systems).

### Layer (object vs. broadphase)

Small integer tags used as collision pre-filters: *object layers* tag bodies ("static"/"dynamic"); *broadphase layers* tag the acceleration trees they're filed into. Two filter tables decide tree assignment and pair eligibility. Full treatment: [Shapes & Layers](bolt-core-Shapes-and-Layers).

### llvmpipe / lavapipe

Mesa's CPU rasterizers. Their appearance in a Bevy `AdapterInfo` log means you're rendering on the CPU, the [WSL case study](Debugging-Performance-WSL)'s original villain.

### ManuallyDrop

A std wrapper that suppresses a value's automatic destructor, making *you* responsible for dropping it at a precise point. `PhysicsWorld.physics_system` is `ManuallyDrop` because teardown order is load-bearing: the system must die after all bodies but *before* its allocator and job system ([drop walkthrough](bolt-core-World)). *What breaks without it:* implicit field-drop order could destroy the system after its dependencies: use-after-free during shutdown.

### Marker component

A component with no data whose presence/absence is the signal (e.g. [`StaticMarker`](bolt-bevy-Components), [`ContinuousCollision`](bolt-bevy-Components), [`TransformDriven`](bolt-bevy-Components)). *Why:* archetype-level filtering makes "is the marker there?" essentially free.

### Mirror type

One of the paired types across the crate boundary (`RigidBody`↔`BodyType`, `Collider`↔`ShapeSpec`, `PhysicsConfig`↔`WorldConfig`): same *shape*, different types, converted at the boundary. See [Architecture](Architecture). *Why not shared types:* reflection would drag `bevy_reflect` into `bolt-core`, breaking zero-Bevy-dependency ([decision 6](Architecture)).

### Movement family

The four doors for moving a body on purpose: **teleport** ([`set_position_and_rotation`](bolt-core-World), any body), **velocity** (the `set_*_velocity` setters, any body), **displacement** ([`move_kinematic`](bolt-core-World), kinematics only), and **push** (the [force family](#force-torque-impulse-the-push-family), dynamics only) — one door per way of thinking about motion. All four are wired into Bevy: the first three through their systems, the push through the [`ExternalForce`-family components](bolt-bevy-Components) and the [ApplyForces stage](bolt-bevy-Systems) (with the [wrapper resource's](bolt-bevy-Wrapper-and-Plugin) delegates underneath as the raw handle-level door).

### Narrowphase

The precise, expensive pass that computes exact contact points between shape pairs shortlisted by the [broadphase](#broadphase). See [Physics Concepts](Physics-Concepts).

### Newtype pattern

Wrapping an existing type in a single-field struct to gain a new type with new semantics. Bolt's uses: [`BodyHandle`](#bodyhandle) (unforgeability), [`LinearVelocity`](bolt-bevy-Components) (units + component-ness on a `Vec3`), and [`LinearDamping`/`AngularDamping`](bolt-bevy-Components) (units on an `f32`).

### NonNull

A raw pointer guaranteed never to be null. Bolt holds its two C++ allocations (temp allocator, job system) as `NonNull<T>` so null is rejected at construction (a loud `expect`) instead of lurking as a crash ([struct walkthrough](bolt-core-World)).

### Observer

Bevy's event-driven callback that runs *when an event fires* (e.g. `On<Remove<JoltBody>>`), not on a schedule. Bolt's three observers handle physics cleanup ([walkthrough](bolt-bevy-Systems)). *What breaks without them:* despawning an entity would leak its C++ body until the world dropped.

### Out-pointer

A pointer passed *into* a C function as a "return slot" it fills in; e.g. `JPC_BoxShapeSettings_Create(&settings, &mut shape, &mut err)`. Used throughout the [shape factory](bolt-core-Shapes-and-Layers).

### Parameter object

A struct bundling a function's arguments, replacing a long positional parameter list. [`BodySpawn`](bolt-core-World) is the pattern's poster child ([decision 4](Architecture)) and bolt-bevy's `BodySpawnRequest` its second application: named fields can't be silently swapped, and adding a field breaks no call sites — proven when the damping fields landed and every struct-update call site compiled untouched.

### `PhysicsWorld`

There are two, by design: `bolt_core::world::PhysicsWorld` (the real engine, [walkthrough](bolt-core-World)) and `bolt_bevy::world::PhysicsWorld` (the `#[derive(Resource)]` wrapper that translates and delegates, [walkthrough](bolt-bevy-Wrapper-and-Plugin)).

### Raycast

A query cast into the world as a ray — an origin plus a direction segment — asking what it hits first. Bolt's [`ray_cast`](bolt-core-World) reports the single **closest** hit: the body as a validated [`BodyHandle`](#bodyhandle), its [`user_data`](#user_data) payload (bolt-bevy maps it back to an entity with `Entity::from_bits`), the computed impact point, and the hit's **fraction** (0.0 at the origin, 1.0 at the ray's far end). Read-only; wakes nothing. See [Physics Concepts](Physics-Concepts). *What breaks without the direction rule:* the direction's magnitude is the ray's **maximum distance**, so a normalized direction casts a 1-meter ray — the classic "my raycast misses everything" bug. *The other classic:* an origin on or inside a body hits that body at fraction 0.0, and closest-hit then shadows the whole ray — offset the origin past your own geometry (body-exclusion filters are future work, [#9](https://github.com/ItsPouria/bolt/issues/9)).

### Reference counting (shapes)

Jolt shapes are C++ objects with a reference count: creation grants one reference, adding to a body grants another, and each owner must `Release`. Bolt's factory returns the single reference it holds; `spawn_body` releases it after Jolt takes its own ([ownership contract](bolt-core-Shapes-and-Layers)). *What breaks without it:* leaks on every spawn, or premature frees.

### `#[reflect(Component)]` / reflection

Registers a type with Bevy's runtime type-metadata system so tools (scene serialization, editors) can inspect and reconstruct it by name without compile-time knowledge. The attribute annotates the type; `app.register_type::<…>()` in the [plugin](bolt-bevy-Wrapper-and-Plugin) activates it. *What breaks without it:* saving a scene would silently drop the entity's physics.

### Required components (`#[require(…)]`)

Bevy's mechanism for auto-inserting companion components: adding `RigidBody` automatically adds `Transform`, `LinearVelocity`, `AngularVelocity`, `LinearDamping`, `AngularDamping`. See [Components](bolt-bevy-Components).

### SAFETY comment

The mandatory plain-language justification above every `unsafe` block: which invariant makes it actually safe. Rust doesn't require it to compile, but Bolt's CI/clippy policy (`undocumented_unsafe_blocks`) requires it to merge, and this wiki explains the interesting ones ([world](bolt-core-World), [shapes](bolt-core-Shapes-and-Layers)). *Why it matters:* `unsafe` is only as safe as an argument someone can check; the comment *is* the argument.

### Send / Sync

Rust's auto traits marking a type as movable between threads (`Send`) / shareable by reference across threads (`Sync`). Types holding raw pointers don't get them automatically; `PhysicsWorld` declares them with `unsafe impl` plus a documented proof (`Send`: the world owns every C++ resource it depends on; `Sync`: mutation only via `&mut self`, so the `&self` surface is read-only) ([full argument](bolt-core-World)). *What breaks without them:* `PhysicsWorld` couldn't be a Bevy resource at all.

### Sleeping body

A body whose velocity has stayed low long enough that Jolt stops simulating it (it still collides; awake bodies wake it on contact, and applied [pushes](Physics-Concepts) wake it too — all three members of the force family). See [Physics Concepts](Physics-Concepts).

### Slot table

`PhysicsWorld`'s dense arrays mapping body index → full raw BodyID (and → user_data). The ledger that makes handle validation one masked compare, and stale handles detectable by generation mismatch. Full treatment with the hotel analogy: [The Physics World](bolt-core-World). *What breaks without it:* the old `HashMap` registry paid SipHash on every API call and couldn't reject stale handles.

### Stale handle

A handle whose body was destroyed and whose slot was recycled: same index, old generation. Every world API rejects or no-ops on it (contract: [Testing Strategy](Testing-Strategy)).

### SystemSet

A named ordering anchor for scheduling: systems join sets; sets are ordered relative to each other (Bolt chains its six [`PhysicsSet`](bolt-bevy-Systems) stages inside `FixedUpdate`).

### Translate-and-delegate

Bolt-bevy's one pattern: convert Bevy component data into [core vocabulary](Architecture), call the identically-named method on the wrapped core world, return.

### Tunneling

The failure where a fast body moves *past* a thin obstacle between two sampled steps, never registering a hit. Fixed by [CCD](#ccd-continuous-collision-detection).

### user_data

A 64-bit opaque payload stored inside each Jolt body (via [`BodySpawn`](bolt-core-World)) and in the parallel slot table; bolt-bevy stores `entity.to_bits()` so query results map back to entities.

### wgpu / Dozen (`dzn`)

**wgpu** is Bevy's graphics backend; **Dozen** is Mesa's D3D12→Vulkan driver that exposes a real GPU inside WSL. wgpu hides non-conformant adapters by default, which hid Dozen, the second act of the [WSL case study](Debugging-Performance-WSL).

### White-box test

A test compiled inside the crate, able to see private fields; used where black-box tests *can't* express the scenario (Bolt's unit tests forge handles through `BodyHandle`'s private field). The division of labor: [Testing Strategy](Testing-Strategy).

---

*Missing something? Every page links its jargon back here on first use; if a page used a term you had to look up elsewhere, it belongs in this list.*
