# The Physics World: `bolt-core/src/world.rs`

This page walks [`bolt-core/src/world.rs`](https://github.com/ItsPouria/bolt/blob/master/bolt-core/src/world.rs) top to bottom. It is the heart of Bolt: the `PhysicsWorld` type owns the actual C++ Jolt simulation, and everything else in the project is either its plumbing or its Bevy face. By the end you should be able to add a method to it yourself.

All quotes below are real code from the file, in file order.

---

## 1. Two Constants You Must Understand First

```rust
/// Constant representing an invalid or unallocated Jolt body ID (0xFFFFFFFF).
pub const INVALID_BODY_ID: u32 = 0xffff_ffff;

/// Jolt packs a body ID as a 23-bit index plus an 8-bit sequence number
/// (`BodyID.h`: `cMaxBodyIndex = 0x7fffff`, shift 23). The index addresses
/// the slot tables; the sequence detects stale handles.
const BODY_INDEX_MASK: u32 = 0x007f_ffff;
```

Every Jolt body has an ID. It is not a plain number; it is **two numbers packed into 32 bits**:

| Bits 31 | Bits 23..=30 (8 bits) | Bits 0..=22 (23 bits) |
|---|---|---|
| `unused` (1 bit) | `sequence` (generation counter) | `index` (`0..=8,388,607`) |

Reading a raw ID with `raw & BODY_INDEX_MASK` keeps the index bits and discards the rest; the sequence bits ride along in the ID untouched, which is what lets stale handles be detected.

- The **index** (low 23 bits) addresses a slot in `PhysicsWorld`'s bookkeeping tables. 23 bits means indices run `0..=8,388,607` — `cMaxBodyIndex`, which `BodyID.h` describes as "the maximum amount of bodies supported − 1". Count *bodies*, not indices, and the ceiling is one higher: 8,388,608. Bolt pins that number as `JOLT_MAX_BODIES = BODY_INDEX_MASK + 1` and enforces it (with the `> 0` floor) at [construction](#7-new-construction).
- The **sequence number**, usually called a **generation counter**, is bumped every time a slot is freed and reused. Two handles can point at the *same index* while referring to *different bodies*; the generation is what tells them apart.

A handle is valid only if index *and* generation both match what the world has on record. This one packing scheme powers the whole validation strategy described in [§6](#6-is_valid-and-the-slot-table).

---

## 2. `WorldConfig`: Construction Parameters

```rust
#[derive(Clone, Debug)]
pub struct WorldConfig {
    pub max_bodies: u32,
    pub max_body_pairs: u32,
    pub max_contact_constraints: u32,
    pub num_threads: i32,
    pub temp_allocator_size_mb: u32,
}
```

Plain data, no engine types; engine integrations convert their own config into this at world creation (see [Wrapper & Plugin](bolt-bevy-Wrapper-and-Plugin)). The defaults are:

```rust
max_bodies: 10240,
max_body_pairs: 65536,
max_contact_constraints: 10240,
num_threads: -1,
temp_allocator_size_mb: 10,
```

What each field does:

- **`max_bodies`** sizes Jolt's internal body storage. It is a hard cap, *not* a preallocation of that magnitude: you can set it high without paying the memory up front. It also sizes Bolt's slot tables ([§6](#6-is_valid-and-the-slot-table)), which *are* preallocated (~40 KB for the ID table at the default; the parallel `user_data` table adds ~80 KB). It is one of the two fields [`new`](#7-new-construction) validates (the other is `num_threads`, below): the legal range is **1..=8,388,608**, and anything else panics with an explanatory message *before* Jolt is touched — `max_bodies: 0` used to abort the process (SIGABRT, no output) inside `PhysicsSystem::Init`. The neighbors need no guard: `max_body_pairs`/`max_contact_constraints` are legal at `0` (probed — construction and drop survive).
- **`max_body_pairs`** / **`max_contact_constraints`** cap how many potentially-colliding pairs and contact constraints Jolt will process/solve in a single step. Exceeding them doesn't crash the sim; Jolt ignores the overflow (bodies just fail to collide/constrain that step).
- **`num_threads: -1`** asks Jolt's job system for one worker thread per logical core. Any positive number pins the count. It's the second validated field: anything below `-1` (say `-2`) is rejected by a readable Rust assert *before* the value reaches `JobSystemThreadPool`, which would otherwise abort or misbehave inside Jolt's initialization (pinned by `test_invalid_num_threads_panics_readably`). Determinism note: when reproducibility matters, pin a fixed count — the per-core `-1` makes outcomes formally machine-dependent ([the guarantee and its scope](Physics-Concepts)).
- **`temp_allocator_size_mb`** sizes the scratch allocator Jolt consumes during each `update`. The docs' rule of thumb: roughly 10 MB per few hundred active bodies.

---

## 3. `BodyType` and `BodySpawn`: the Spawn Vocabulary

`BodyType` is the engine-agnostic twin of bolt-bevy's `RigidBody` component:

```rust
pub enum BodyType {
    Dynamic,    // affected by forces, gravity, collisions
    Static,     // never moves, infinite mass (terrain, floors)
    Kinematic,  // immune to forces, moved by code, can push dynamics
}
```

(What these mean *physically* is covered in [Physics Concepts](Physics-Concepts); here we care about the plumbing.)

`BodySpawn` is everything needed to create one body, gathered into a single struct:

```rust
#[derive(Clone, Debug)]
pub struct BodySpawn {
    pub shape: ShapeSpec,
    pub body_type: BodyType,
    pub position: Vec3,
    pub rotation: Quat,
    pub linear_velocity: Vec3,
    pub angular_velocity: Vec3,
    pub linear_damping: f32,
    pub angular_damping: f32,
    pub user_data: u64,
    pub use_ccd: bool,
}
```

**Design decision:** this struct exists instead of a 9-argument `spawn_body(position, rotation, shape, ...)` function. A **parameter object**, meaning a struct that bundles a function's arguments, has three advantages here:

- Named fields can't be silently swapped. With nine loose parameters, accidentally passing `angular_velocity` where `linear_velocity` belongs compiles fine and simulates wrong for weeks.
- Geometry arrives **fully baked**: the doc comment requires "geometry fully baked (entity scale applied by the caller)" and "expressed in world space." `bolt-core` never sees a transform or a scale; whoever builds the `BodySpawn` has already multiplied everything out (bolt-bevy does this in [`Collider::to_spec`](bolt-bevy-Components)).
- Adding a field later (say, friction override) doesn't change any call site that uses struct-update syntax. That prediction has since been cashed for real: [#8](https://github.com/ItsPouria/bolt/issues/8) added the two damping fields and every struct-update call site compiled untouched.

**The damping fields deserve their own mention.** `linear_damping` / `angular_damping` are the struct's first *validated* scalar inputs (see [§10](#10-spawn_body-from-bodyspawn-to-a-live-body)). Units are **inverse seconds**: velocity decays exponentially as `v(t) = v₀·e^(−d·t)`, so Jolt's own default of `0.05` retains ~97.5% of a body's speed after half a second, while `0.0` leaves analytic gameplay code (projectile arcs, aiming, replays) exact. Both are meaningful only for dynamic bodies and are **read once at spawn** — changing them on an existing body does nothing until it respawns, because runtime damping mutation awaits an upstream JoltC API (no `JPC_*Damping` functions exist at the pinned revision; tracked as [SecondHalfGames/JoltC#28](https://github.com/SecondHalfGames/JoltC/issues/28)). `spawn_body` writes both explicitly into Jolt's `JPC_BodyCreationSettings`; before [#8](https://github.com/ItsPouria/bolt/issues/8) bodies silently inherited Jolt's 0.05 through `..Default::default()` — same numbers, but a knob that did nothing. The physics is in [Physics Concepts](Physics-Concepts); the Bevy-side components are in [Components](bolt-bevy-Components).

**`user_data` deserves special mention.** Jolt identifies bodies by internal IDs; game code thinks in entities. This field is an opaque 64-bit payload stored inside Jolt and retrievable from queries. Bolt-bevy stores `entity.to_bits()` in it, so anything that comes back out of the physics engine can be mapped back to a Bevy entity.

---

## 4. `BodyHandle`: the Unforgeable Address

```rust
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub struct BodyHandle(BodyId);
```

That's the entire type. The tuple field is *private* (no `pub`), which makes this an instance of the **newtype pattern** used to create an **opaque type**: from outside the crate, `BodyHandle` is a thing you can copy, store, compare, and hash, but never construct. There is no `BodyHandle::new`, no public field, no `From<u32>`. The only sources of a real handle are `spawn_body` and the closest-hit report of [`ray_cast`](#11-the-crud-methods), which mints one from the hit's raw ID and validates it through the same slot table.

**Design decision:** before 0.2.0, the public API passed raw `rolt::BodyId` values. That meant any `u32`-shaped guess could be handed to the world, and the world would obey. The spec (issue #2, §2.1) called this a soundness hole: forging an ID isn't just a wrong answer, it can address a body the caller has no business touching. The newtype closes the hole *at the type level*: forging is now unrepresentable in external code, and the in-crate tests that need to forge handles for white-box testing do so via the private field, which is invisible to outside crates.

One honest caveat, from the type's doc comment:

> Handles are scoped to the world that minted them: presenting a handle to a different world is not memory-unsafe (validation still runs), but it may silently operate on whatever body occupies the same slot there.

Cross-world use is therefore *safe but possibly wrong*, and there is a [contract test](Testing-Strategy) pinning exactly that behavior.

---

## 5. The `PhysicsWorld` Struct

```rust
pub struct PhysicsWorld {
    physics_system: ManuallyDrop<PhysicsSystem>,
    temp_allocator: NonNull<JPC_TempAllocatorImpl>,
    job_system: NonNull<JPC_JobSystemThreadPool>,
    slots: Vec<u32>,
    user_data: Vec<u64>,
}
```

Five fields, three of which need real explanation because they are `unsafe`-adjacent Rust:

### `ManuallyDrop<PhysicsSystem>`

[`ManuallyDrop`](Glossary) is a wrapper that stops Rust from automatically running a value's destructor when it goes out of scope, leaving *you* responsible for dropping it at a precise moment. Why would we disable the language's own cleanup? Because **destructor order is load-bearing here**. Rust normally drops struct fields in declaration order, but the correct teardown order is:

1. destroy all bodies → 2. drop `physics_system` → 3. delete `job_system` → 4. delete `temp_allocator`

Jolt's C++ `PhysicsSystem` internally references the job system and temp allocator *during its own shutdown*. If Rust's implicit field drop ran first on some field, or ran the physics system *after* its allocator was deleted, shutdown would call into freed C++ memory (undefined behavior, potentially far from the actual bug). So the struct opts the biggest field out of implicit dropping and [`Drop::drop`](#12-drop-teardown-ordering-is-load-bearing) runs the sequence explicitly.

### `NonNull<...>` pointers

[`NonNull`](Glossary) is a raw pointer with two upgrades: it is guaranteed non-null, and it is covariant-ish and opt-in Send/Sync-friendly in a way plain `*mut` is not. The two C++ allocations (allocator, job system) are *owned* by the `PhysicsWorld` but held as pointers rather than Rust types because they are pure FFI handles: opaque C++ objects with no Rust drop glue. `NonNull` documents "this is never null" in the type: construction goes through `NonNull::new(ptr).expect("…")`, so a failed C++ allocation becomes a loud panic at creation, never a null dereference later.

### `slots` and `user_data`: the slot tables

```rust
slots: Vec<u32>,      // body index → full raw BodyID (index + generation)
user_data: Vec<u64>,  // body index → the user_data payload stored in Jolt
```

Both are allocated to `max_bodies` length at construction. A slot is free if `slots[i] == INVALID_BODY_ID`. See the next section for why this replaces a `HashMap`.

---

## 6. `is_valid` and the Slot Table

**Design decision:** the original registry was a `HashMap<BodyId, …>`. Every API call hashed the body ID (SipHash, a cryptographic-strength hash, deliberately slow), probed a scattered table, and *still* couldn't tell a stale handle from a live one without extra bookkeeping. The replacement exploits the structure of the BodyID itself:

> Dense slot table: body index → full raw `BodyID` (index + generation) … sized to `max_bodies` at construction (~40 KB at the default), so hot-path validation is a masked compare on contiguous memory instead of a hash lookup.

Think of the slot table as a **hotel**:

- Each *room number* (index) exists once and forever: the building has `max_bodies` rooms, always.
- A guest (body) checks into a room; the front desk writes the guest's full *serial number* (the complete raw BodyID: index **and** generation) in that room's ledger entry. Empty rooms read `INVALID_BODY_ID`.
- To check whether a key opens a room, you don't search the hotel; you go straight to the room the key claims and compare serials. An old key from a previous guest has an old serial: rejected.

The code, complete:

```rust
#[inline]
fn is_valid(&self, handle: BodyHandle) -> bool {
    let raw = handle.0.raw();
    if raw == INVALID_BODY_ID {
        return false;
    }
    let index = (raw & BODY_INDEX_MASK) as usize;
    index < self.slots.len() && self.slots[index] == raw
}
```

Cost: one branch, one mask, one bounds check, one 32-bit compare on contiguous memory. No hashing, ever.

### The defensive `INVALID` check

The explicit `raw == INVALID_BODY_ID` test looks redundant: its index (8,388,607) is the last slot of a maximum-capacity world — construction caps `max_bodies` at exactly that many slots (`JOLT_MAX_BODIES`), so the slot legally exists. The doc comment explains why the check stays:

> If it were ever recycled to hold a matching raw value, the index/generation comparison alone would validate the invalid ID. Defensive completeness costs one compare.

In other words: the check is not dead code, and the configuration that awakens it is legal, not a mistake. `max_bodies` may legitimately be 8,388,608 — exactly `JOLT_MAX_BODIES`, the largest count Jolt's 23-bit index allows ([§1](#1-two-constants-you-must-understand-first)); anything larger is rejected at [construction](#7-new-construction) — and such a world's slot table has a slot 8,388,607. That slot can hold `0xFFFF_FFFF` (it is the free marker), so without the early return the invalid sentinel would validate as a real body. One compare makes the function correct under *all* legal configurations, not just sane ones.

Every public method that touches a body calls `is_valid` first. That is why a stale handle (destroyed body, recycled slot, old generation) fails everywhere: the stored serial no longer matches.

---

## 7. `new`: Construction

```rust
pub fn new(config: WorldConfig) -> Self {
    assert!(
        config.max_bodies > 0,
        "max_bodies must be at least 1, got 0: Jolt's PhysicsSystem::Init \
         asserts on zero and aborts the process",
    );
    assert!(
        config.max_bodies <= JOLT_MAX_BODIES,
        "max_bodies {} exceeds Jolt's hard limit of {} bodies (BodyID \
         packs a 23-bit index: cMaxBodyIndex = 8,388,607 is the largest \
         index, not the largest count)",
        config.max_bodies,
        JOLT_MAX_BODIES,
    );
    assert!(
        config.num_threads >= -1,
        "num_threads must be -1 (auto) or non-negative, got {}",
        config.num_threads,
    );
    ensure_jolt_initialized();
    let mut physics_system = PhysicsSystem::new();

    physics_system.init(
        config.max_bodies,
        0, // num_body_mutexes (0 = default) calculated automatically by Jolt
        config.max_body_pairs,
        config.max_contact_constraints,
        SimpleBroadPhaseLayer,
        SimpleObjectVsBroadPhaseLayerFilter,
        SimpleObjectLayerPairFilter,
    );
```

Steps, in order:

1. **Validate `max_bodies` and `num_threads` before any FFI work**: `0` and values above `JOLT_MAX_BODIES` (8,388,608 — the derivation is in [§1](#1-two-constants-you-must-understand-first)) panic with a message that explains why, because both would otherwise abort the process inside Jolt's `PhysicsSystem::Init` with no output at all, and `num_threads < -1` is rejected before reaching `JobSystemThreadPool`. That is probed history, not folklore: `max_bodies: 0` died with SIGABRT (signal 6) and printed nothing, and these asserts turn that into an ordinary Rust panic naming the Jolt contract. The `# Panics` doc section on `new` is the full contract: the `max_bodies` pair, `num_threads < -1`, `temp_allocator_size_mb` overflowing `u32` in bytes, and a failed temp-allocator or job-system allocation (out of memory).
2. **Bootstrap Jolt once, globally**: `ensure_jolt_initialized()` (see [Shapes & Layers](bolt-core-Shapes-and-Layers)) is idempotent and safe under concurrency.
3. **Create and init the `PhysicsSystem`** with the config caps and the three layer traits from [`layers.rs`](bolt-core-Shapes-and-Layers).
4. **Allocate the temp allocator**, with an overflow guard:

   ```rust
   let temp_allocator_bytes = config
       .temp_allocator_size_mb
       .checked_mul(1024 * 1024)
       .expect("temp_allocator_size_mb in bytes overflows u32");

   // SAFETY: 10MB is a valid size for the Jolt temp allocator.
   let temp_allocator_ptr = unsafe { JPC_TempAllocatorImpl_new(temp_allocator_bytes) };
   let temp_allocator = NonNull::new(temp_allocator_ptr)
       .expect("Failed to allocate Jolt TempAllocator: Out of memory");
   ```

   `checked_mul` panics on overflow instead of silently wrapping (there's a unit test asserting that panic message). The `expect`s convert failed C++ allocations into clean panics *at construction*.
5. **Start the job system's worker threads** (`JPC_JobSystemThreadPool_new3` with the config's thread count).
6. **Allocate the slot tables**:

   ```rust
   slots: vec![INVALID_BODY_ID; config.max_bodies as usize],
   user_data: vec![0; config.max_bodies as usize],
   ```

   Every room starts empty (`INVALID_BODY_ID`), every ledger entry zeroed.

---

## 8. Raw Access: the Private `body_interface` Helper (and the Hatch That's Gone)

There is no escape hatch here anymore — and that is a decision. `PhysicsWorld` once exposed a public `physics_system()` getter handing you a `&rolt::PhysicsSystem`, the deliberate door to capabilities `bolt-core` did not yet wrap (narrow-phase queries, contact listeners, constraints). It was removed in the [issue #3](https://github.com/ItsPouria/bolt/issues/3) soundness work ([Architecture](Architecture) has the full story): `rolt` exposes mutators as safe `&self` methods, so through the getter safe code could mutate or destroy Jolt state behind the [slot table](#6-is_valid-and-the-slot-table)'s back. **No public escape hatch remains in either crate** — bolt-bevy's passthrough went first, core's getter followed. Future raw-ish capabilities (contact listeners, richer queries) will arrive as *validated* `PhysicsWorld` methods instead; [`user_data`](#11-the-crud-methods) was the first, and [`ray_cast`](#11-the-crud-methods) — the crate's first path to Jolt state with no `unsafe` block at all — is the second.

What remains is the private helper every method funnels through:

```rust
/// # Safety
/// The caller must ensure that the `PhysicsSystem` is still valid.
unsafe fn body_interface(&self) -> *mut joltc_sys::JPC_BodyInterface {
    // SAFETY: The raw pointer from `physics_system` is valid.
    unsafe { joltc_sys::JPC_PhysicsSystem_GetBodyInterface(self.physics_system.raw()) }
}
```

This is the raw C-level body interface used by every spawn/query/destroy method. It's private precisely because it is the *unvalidated* door; the public methods wrap it with slot-table checks. The `unsafe` block here is honest but thin: the safety condition ("system still valid") is discharged by the struct's own lifetime; the system is valid until `Drop` runs, and `body_interface` cannot be called after that.

---

## 9. `step` and `set_gravity`

```rust
pub fn step(&mut self, delta_time: f32, collision_steps: i32) {
    if delta_time <= 0.0 || !delta_time.is_finite() {
        return;
    }

    // SAFETY: physics_system, allocator, and job_system pointers are valid for the lifetime of PhysicsWorld.
    unsafe {
        self.physics_system.update(
            delta_time,
            collision_steps.max(1),
            self.temp_allocator.as_ptr(),
            self.job_system.as_ptr(),
        );
    }
}
```

- **Silent no-op on garbage input**: zero, negative, or NaN delta times return without touching Jolt (unit-tested). A NaN would poison the simulation state for every subsequent step, so it's guarded at the door.
- **`collision_steps.max(1)`**: Jolt requires at least one collision step; the clamp makes a caller's `0` mean "one" rather than an engine assert.
- **What is a collision step?** The step is divided into substeps, each running the full [broadphase → narrowphase → solver](Physics-Concepts) cycle for a slice of `delta_time`. More substeps = more accurate stacking/fast-motion behavior at proportionally more CPU. In Bolt this knob lives per-tick with the host: bolt-bevy reads it from `PhysicsConfig.collision_steps` each tick ([Wrapper & Plugin](bolt-bevy-Wrapper-and-Plugin)); `bolt-core` just takes it as a parameter.

`set_gravity` shows the FFI marshalling idiom used throughout:

```rust
pub fn set_gravity(&mut self, gravity: Vec3) {
    if !gravity.is_finite() {
        return;
    }
    // SAFETY: `physics_system.raw()` returns a valid pointer to the initialized
    // JPC_PhysicsSystem. The JPC_Vec3 struct is correctly initialized with padding.
    unsafe {
        let raw_physics_system = self.physics_system.raw();
        let gravity_vec = JPC_Vec3 {
            x: gravity.x,
            y: gravity.y,
            z: gravity.z,
            _w: 0.0,
        };
        JPC_PhysicsSystem_SetGravity(raw_physics_system, gravity_vec);
    }
}
```

glam's `Vec3` and Jolt's `JPC_Vec3` have the same three leading `f32`s but not the same type, so each field is copied across (after guarding against non-finite vectors), with `_w: 0.0` explicitly zeroing Jolt's SIMD padding (leaving it uninitialized would be undefined behavior in C++). This hand-marshalling is [decision 3](Architecture): it was historically forced by a glam version mismatch between Bevy and `rolt` and is now a documented cleanup opportunity.

---

## 10. `spawn_body`: From `BodySpawn` to a Live Body

The full method assembles a `JPC_BodyCreationSettings` from the parameter object. The interesting parts:

**Validation before anything reaches Jolt.** The method opens by validating damping, pose, and initial velocities before touching FFI:

```rust
// Damping must be finite and non-negative: Jolt asserts on negative
// damping (a debug-build process abort), and negative damping adds
// energy — always a bug, never a tuning choice.
// Positions and velocities must be finite, and rotations must be
// finite and normalized (Jolt asserts IsNormalized() in debug builds).
if !is_finite_and_non_negative(spawn.linear_damping)
    || !is_finite_and_non_negative(spawn.angular_damping)
    || !spawn.position.is_finite()
    || !spawn.rotation.is_finite()
    || !spawn.rotation.is_normalized()
    || !spawn.linear_velocity.is_finite()
    || !spawn.angular_velocity.is_finite()
{
    return None;
}
```

`is_finite_and_non_negative` is a private two-line predicate (`value.is_finite() && value >= 0.0`), and *both halves are load-bearing*: `>= 0.0` alone already rejects `NaN` (every comparison with `NaN` is false) but would accept `f32::INFINITY`, which would freeze a body on its first step — only the finiteness half catches that. The rationale for rejecting at all: Jolt's `MotionProperties` asserts damping ≥ 0, so a negative value is a debug-build process abort, and negative damping *adds* energy. The helper's doc comment nominates the predicate as the shared rule for friction when it is exposed (Jolt asserts non-negative there too); restitution will **not** reuse it, because restitution clamps instead of rejecting. Likewise, `position`, `linear_velocity`, and `angular_velocity` are checked for finiteness, and `rotation` is checked for both finiteness and normalization (`is_normalized()`) because Jolt asserts `inRotation.IsNormalized()` in debug builds.

**Motion type and quality from the enum:**

```rust
let motion_type = match spawn.body_type {
    BodyType::Dynamic => joltc_sys::JPC_MOTION_TYPE_DYNAMIC,
    BodyType::Static => joltc_sys::JPC_MOTION_TYPE_STATIC,
    BodyType::Kinematic => joltc_sys::JPC_MOTION_TYPE_KINEMATIC,
};

let motion_quality = if spawn.use_ccd && spawn.body_type == BodyType::Dynamic {
    joltc_sys::JPC_MOTION_QUALITY_LINEAR_CAST
} else {
    joltc_sys::JPC_MOTION_QUALITY_DISCRETE
};
```

CCD ([Continuous Collision Detection](Physics-Concepts)) is silently downgraded to discrete for non-dynamic bodies: statics never move, and kinematics are moved only by code, so tunneling only threatens dynamics.

**Layer assignment** (why these layers exist is [Shapes & Layers](bolt-core-Shapes-and-Layers)):

```rust
let object_layer = match spawn.body_type {
    BodyType::Static => OBJECT_LAYER_STATIC.raw(),
    BodyType::Dynamic | BodyType::Kinematic => OBJECT_LAYER_DYNAMIC.raw(),
};
```

**Creation, and the shape-ownership handoff** (this is the subtle part):

```rust
// SAFETY: settings and shape_ptr are valid, and motion types match Jolt requirements.
let body_id = unsafe {
    let body_interface = self.body_interface();

    let id = joltc_sys::JPC_BodyInterface_CreateAndAddBody(
        body_interface,
        &settings,
        joltc_sys::JPC_ACTIVATION_ACTIVATE,
    );

    joltc_sys::JPC_Shape_Release(shape_ptr);

    id
};
```

The shape pointer came from `spawn.shape.create()`, a **reference-counted** C++ object carrying one reference (the full ownership contract is in [Shapes & Layers](bolt-core-Shapes-and-Layers)). `CreateAndAddBody` makes Jolt take its *own* reference, so Bolt immediately `Release`s the one it was holding. Net effect: exactly one reference, owned by Jolt, freed when the body is destroyed. Forget the `Release` and every spawn leaks one C++ shape allocation.

**Post-creation bookkeeping:**

```rust
// Check for invalid body ID from Jolt (cInvalidBodyID = 0xFFFFFFFF)
if body_id == INVALID_BODY_ID {
    return None;
}
let index = (body_id & BODY_INDEX_MASK) as usize;
if index >= self.slots.len() {
    // Jolt handed out an index beyond our `max_bodies`; only possible
    // if the world was init'd with a different capacity than ours.
    return None;
}
self.slots[index] = body_id;
self.user_data[index] = spawn.user_data;
let handle = BodyHandle(BodyId::new(body_id));
Some(handle)
```

Failure modes are `None`, not panics: invalid damping (either field non-finite or negative), non-finite pose or velocity, unnormalized rotation ([all rejected up front](#10-spawn_body-from-bodyspawn-to-a-live-body)), shape build failure, or world-at-capacity all return `None` (bolt-bevy logs and strips the components; see [Systems](bolt-bevy-Systems)). Success writes the *full raw ID* (index + generation) into the slot and stores the user data in the parallel table, the ledger entry that makes every future `is_valid` call work.

---

## 11. The CRUD Methods

All body access follows one template. Two representative methods:

```rust
pub fn is_active(&self, handle: BodyHandle) -> bool {
    if !self.is_valid(handle) {
        return false;
    }
    // SAFETY: `is_valid` guarantees the body ID occupies a live slot that
    // was created and added via `CreateAndAddBody` and has not been destroyed.
    unsafe {
        let body_interface = self.body_interface();
        joltc_sys::JPC_BodyInterface_IsActive(body_interface, handle.0.raw())
    }
}
```

```rust
pub fn set_linear_velocity(&mut self, handle: BodyHandle, linear_velocity: Vec3) {
    if !self.is_valid(handle) || !linear_velocity.is_finite() {
        return;
    }
    // SAFETY: `is_valid` guarantees the body ID is allocated and added in this PhysicsWorld.
    unsafe {
        let body_interface = self.body_interface();
        // … marshal Vec3 → JPC_Vec3, call JPC_BodyInterface_SetLinearVelocity …
    }
}
```

The template, always in this order:

1. **`is_valid(handle)` & input finiteness/normalization check**: reject unknown/destroyed/stale handles, and reject non-finite inputs (`!val.is_finite()`, plus `!rotation.is_normalized()` for rotations) before touching FFI to prevent NaN poisoning or debug-build asserts from aborting or destabilizing Jolt. Queries return `None`/`false`; setters are silent no-ops; `destroy_body` returns `false`. These silent refusals are the house style, and their observability — whether bolt-core should log them or return richer errors — is an open policy question tracked in [#12](https://github.com/ItsPouria/bolt/issues/12).
2. **The `unsafe` FFI call**, with a SAFETY comment whose justification is always the same invariant: a slot that passes `is_valid` (full index + generation compare) holds a body that was created *and added* via `JPC_BodyInterface_CreateAndAddBody`, and `destroy_body` is the sole removal path — it resets the slot to `INVALID_BODY_ID` the moment it destroys. So "slot-table valid" implies "added," with no second check needed.

That second step used to be two steps. Every method carried an `IsAdded` re-check between validation and FFI — a second engine-side confirmation left over from the era when the [`physics_system()` escape hatch](#8-raw-access-the-private-body_interface-helper-and-the-hatch-thats-gone) let safe code remove bodies behind the slot table's back. With the hatch gone from both crates, the pre-check was defense in depth with a per-call cost: an extra FFI round-trip on every body read and write on the hot path (bolt-bevy's `sync_transforms` calls several of these per active body per tick). It was removed across `is_active`, `get_transform`, the velocity getters and setters — the slot-table check is *sufficient*, by the two facts above, not merely tolerated — and the `destroy_body`/`Drop` `IsAdded` calls remain, where they guard a different thing: whether a `RemoveBody` is needed before the `DestroyBody`. (Note: `user_data` bypasses FFI entirely, returning `self.user_data[index]` lock-free in $\mathcal{O}(1)$).

The full method set:

| Method | Signature | Invalid/stale handle behavior |
|---|---|---|
| `is_active` | `(&self, BodyHandle) -> bool` | `false` |
| `get_transform` | `(&self, BodyHandle) -> Option<(Vec3, Quat)>` | `None` |
| `get_linear_and_angular_velocity` | `(&self, BodyHandle) -> Option<(Vec3, Vec3)>` | `None` |
| `get_linear_velocity` | `(&self, BodyHandle) -> Option<Vec3>` | `None` |
| `get_angular_velocity` | `(&self, BodyHandle) -> Option<Vec3>` | `None` |
| `user_data` | `(&self, BodyHandle) -> Option<u64>` | `None` ($\mathcal{O}(1)$ lock-free direct array read) |
| `ray_cast` | `(&self, Vec3, Vec3) -> Option<RayHit>` | `None` (no handle input: miss, invalid input, or hit that fails slot-table validation) |
| `set_position_and_rotation` | `(&mut self, BodyHandle, Vec3, Quat)` | no-op on stale handle, non-finite pose, or unnormalized rotation (wakes the body: passes `JPC_ACTIVATION_ACTIVATE`) |
| `set_linear_velocity` | `(&mut self, BodyHandle, Vec3)` | no-op on stale handle or non-finite vector |
| `set_angular_velocity` | `(&mut self, BodyHandle, Vec3)` | no-op on stale handle or non-finite vector |
| `move_kinematic` | `(&mut self, BodyHandle, Vec3, Quat, f32)` | no-op on stale handle, non-finite/unnormalized target, non-positive/non-finite `delta_time`, or a body that is not kinematic (motion type checked before the FFI call — see [below](#move_kinematic-displacement-driven-kinematic-motion)) |
| `add_force` | `(&mut self, BodyHandle, Vec3)` | no-op on stale handle or non-finite vector (wakes the body; non-dynamic bodies are silently ignored by Jolt itself — see [the push family](#the-push-family-add_force-add_torque-add_impulse)) |
| `add_torque` | `(&mut self, BodyHandle, Vec3)` | same as `add_force` |
| `add_impulse` | `(&mut self, BodyHandle, Vec3)` | same as `add_force` (the wake is Jolt's explicit `ActivateBodies` call rather than an activation default) |
| `destroy_body` | `(&mut self, BodyHandle) -> bool` | `false` |

The combined getter is the template with one twist — it marshals two `JPC_Vec3` out-pointers and fills both in a single `JPC_BodyInterface_GetLinearAndAngularVelocity` call, i.e. **one body-lock acquisition** instead of the two that back-to-back `get_linear_velocity` + `get_angular_velocity` would cost. Its callers are exactly the places that want both values anyway: bolt-bevy's `sync_transforms` velocity write-back and the velocity-continuous respawn in `spawn_physics_bodies` (both in [Systems](bolt-bevy-Systems)).

`set_position_and_rotation` is a **teleport**: it moves the body instantly (no interpolation, no collision response for the transit) and forcefully wakes it, which is why bolt-bevy's [user-transform system](bolt-bevy-Systems) uses exactly this call when *you* move a dynamic or static entity — a kinematic's `Transform` edit instead goes to the displacement door, via the `TransformDriven` marker ([Systems](bolt-bevy-Systems)). Together with the velocity setters it completes a deliberate movement family, one method per way of thinking about motion: **teleport** (`set_position_and_rotation` — position-driven, any body), **velocity** (`set_linear_velocity`/`set_angular_velocity` — velocity-driven, any body), **displacement** (`move_kinematic` — kinematics only, below), and **push** (`add_force`/`add_torque`/`add_impulse` — dynamics only, [below](#the-push-family-add_force-add_torque-add_impulse)).

### `move_kinematic`: displacement-driven kinematic motion

A kinematic platform is awkward to drive with either sibling. A teleport arrives instantly at zero velocity, so nothing riding the platform gets carried; hand-computing velocity values for `set_linear_velocity` makes your code the integrator. `move_kinematic` takes the third form of the question — *this target pose, over this much time* — and converts it into the velocity that answers it:

```rust
/// Moves a kinematic body toward a target pose over `delta_time` by
/// setting its velocity internally (displacement / `delta_time`). The
/// velocity **persists until re-issued** — issue this every fixed tick,
/// or the body keeps its last velocity after reaching its target. The
/// position lands on the next [`step`](Self::step).
///
/// Ignored (no FFI call) for: stale handles, non-finite target fields,
/// non-positive or non-finite `delta_time` (Jolt divides by it), and any
/// body that is not kinematic — static bodies hold a null
/// motion-properties pointer, and Jolt's `MoveKinematic` does not guard
/// this (a release-mode null dereference).
pub fn move_kinematic(
    &mut self,
    handle: BodyHandle,
    target_position: Vec3,
    target_rotation: Quat,
    delta_time: f32,
) {
    if !self.is_valid(handle)
        || !target_position.is_finite()
        || !target_rotation.is_finite()
        || !target_rotation.is_normalized()
        || !delta_time.is_finite()
        || delta_time <= 0.0
    {
        return;
    }

    // SAFETY: body_id is valid and registered; the motion-type check
    // below runs before the move, so the non-kinematic null-deref trap
    // (statics hold no motion properties) is unreachable.
    unsafe {
        let body_interface = self.body_interface();
        if joltc_sys::JPC_BodyInterface_GetMotionType(body_interface, handle.0.raw())
            != joltc_sys::JPC_MOTION_TYPE_KINEMATIC
        {
            return;
        }

        // … marshal the target into JPC_Vec3/JPC_Quat, call
        // JPC_BodyInterface_MoveKinematic(interface, handle, pos, rot, delta_time) …
    }
}
```

Three things deserve attention:

- **The velocity persists until re-issued.** The doc comment's bolded line is the contract's sharpest edge: `MoveKinematic` sets velocity = displacement/`delta_time` inside Jolt, and nothing zeroes it when the body arrives. Issue the call every fixed tick, with the target recomputed, or the platform sails past its destination at its last speed. A unit test pins exactly this: after landing at the target, one more step *without* re-issuing carries the body twice as far.
- **The position lands on the next [`step`](#9-step-and-set_gravity), not at call time.** Like the setters, the call only writes engine state; the body arrives when the simulation advances. The landing test asserts the body has not moved between the call and the step — the next `delta_time` of stepping is what delivers it (rotation included).
- **The non-kinematic guard is not paranoia.** Verified against Jolt's source: static bodies carry a *null* motion-properties pointer, and `MoveKinematic` — unlike the setters — has no motion-type check of its own, so calling it on a static is a release-mode null dereference. The house guards check only inputs, but this refusal depends on engine state, so the wrapper asks Jolt for the body's motion type (`JPC_BodyInterface_GetMotionType`) and refuses anything that is not `JPC_MOTION_TYPE_KINEMATIC` before crossing the FFI — the one *refusal* guard in the file that must ask the engine rather than look at its arguments (destroy_body's `IsAdded` check is an engine query too, but it sequences the teardown instead of refusing), and the reason the `unsafe` block's SAFETY comment can call the trap "unreachable". Dynamic bodies are refused too — not because they would crash (their motion properties exist) but because displacement-driving is defined only for kinematics; a dynamic body's motion belongs to gravity and forces.

### The push family: `add_force`, `add_torque`, `add_impulse`

The three doors above hand a body a *pose* or a *velocity*. The push family — added to close out the core layer of [#1](https://github.com/ItsPouria/bolt/issues/1) — is the first way to shove a *dynamic* body that isn't gravity or a hand-computed velocity, and it comes in three physical flavors: a sustained push (**`add_force`**, newtons), a sustained spin-up (**`add_torque`**, newton-meters), and an instant kick (**`add_impulse`**, newton-seconds). `add_force` is the template; the other two are the same method with a different Jolt entry point:

```rust
/// Adds a linear force, in newtons, to the body's force accumulator,
/// applied during the next [`step`](Self::step).
///
/// The accumulator is cleared after every step — a force is
/// one-step-lived. Re-issue this every fixed tick to sustain a
/// continuous push (thrust, wind, springs); for an instant velocity
/// change (jumps, explosions), use
/// [`add_impulse`](Self::add_impulse) instead.
///
/// Ignored (no FFI call) for stale handles and non-finite forces.
/// Sleeping bodies are woken, and non-dynamic bodies are silently
/// ignored by Jolt itself (its `BodyInterface` checks `IsDynamic()`
/// before accumulating — no motion-type guard is needed here, unlike
/// [`move_kinematic`](Self::move_kinematic)).
pub fn add_force(&mut self, handle: BodyHandle, force: Vec3) {
    if !self.is_valid(handle) || !force.is_finite() {
        return;
    }

    // SAFETY: `is_valid` guarantees the body ID is allocated and added in this PhysicsWorld.
    unsafe {
        let body_interface = self.body_interface();

        let jolt_force = joltc_sys::JPC_Vec3 {
            x: force.x,
            y: force.y,
            z: force.z,
            _w: 0.0,
        };

        joltc_sys::JPC_BodyInterface_AddForce(body_interface, handle.0.raw(), jolt_force);
    }
}
```

Four properties carry the family's semantics, each verified against the vendored Jolt source at the pinned `joltc-sys` revision:

- **Force and torque land in a per-body accumulator, and the accumulator is additive.** `JPC_BodyInterface_AddForce` adds to `MotionProperties`' accumulated-force field rather than writing velocity; two calls in one tick simply sum (the pin: two 4000 N calls integrate as one 8000 N push — the accumulator's additivity is the whole reason the verbs are `add_` and not `set_`).
- **The accumulator is one-step-lived.** Jolt's `PhysicsSystem` resets force and torque per body in the last collision substep's sleeping/bounds pass (its own comment: *"Also resets force and torque used during the apply gravity phase"*). Whatever you added is consumed by the [`step`](#9-step-and-set_gravity) it was waiting for and gone afterwards: sustaining a push (thrust, wind, springs, motors) means re-issuing every fixed tick, or the body coasts on the velocity that one step gave it. This is the trap a change-detection-gated force component would spring — apply once on write, never again — and it is precisely why the ECS force layer re-issues every fixed tick instead of gating on `Changed<T>`: bolt-bevy's `apply_external_forces` ([Systems](bolt-bevy-Systems)) is built around exactly this contract.
- **Impulse skips the accumulator entirely.** `add_impulse` changes linear velocity the moment it is called — `Δv = impulse / mass`, before any step — and *adds* to whatever velocity is already there (Δv semantics, not an overwrite). Because the kick lands at the center of mass, it pushes without spinning. One call, one kick: nothing persists, nothing needs re-issuing — the tool for jumps and explosions, while sustained pushes re-issue `add_force`.
- **Torque is force's angular sibling, with the same accumulator contract.** The vector is world-space: its direction is the axis to spin around (right-hand rule), its magnitude the effort, and a pure torque rotates the body without moving its center of mass. JoltC also exposes a one-shot angular impulse (`AddAngularImpulse`); it is not wrapped yet.

All three wake a sleeping body — by two different mechanisms, and the difference is visible in Jolt's source. `AddImpulse` activates the body explicitly (an `ActivateBodies` call after the velocity change); `AddForce`/`AddTorque` rely on the C++ default argument `EActivation::Activate`, which JoltC's three-argument shim wrappers bake in. Either way, a push is a wake — you never have to pair it with an activation call.

And the refusal story differs from [`move_kinematic`](#move_kinematic-displacement-driven-kinematic-motion) in the happiest way: **no motion-type guard is needed**. `MoveKinematic` must be preceded by an engine query because Jolt's own implementation would dereference a static's null motion-properties pointer; the force family has no such trap, because Jolt's `BodyInterface` gates every entry point on `body.IsDynamic()` before touching motion properties — a force handed to a static or kinematic is a silent no-op *inside Jolt itself*. The wrapper therefore asks the engine nothing: it applies only the house input guards (stale handle, non-finite vector, no FFI call), and the finiteness guard is load-bearing for the simulation, not just the call — a NaN that reached the accumulator would poison every subsequent step, which the [refusal-sweep test](Testing-Strategy) checks by stepping after feeding `NaN`/`±inf` and asserting the velocity stayed finite *and* zero.

One scope note: the push family is now live at all three layers. [bolt-core](bolt-core-World) owns the contract, [bolt-bevy's wrapper](bolt-bevy-Wrapper-and-Plugin) delegates all three calls raw (the handle-level door for code holding the resource directly), and [#1](https://github.com/ItsPouria/bolt/issues/1)'s component face turns the family into ECS vocabulary: the [`ExternalForce`/`ExternalTorque`/`ExternalImpulse` components](bolt-bevy-Components), re-issued or fired by the pipeline's [ApplyForces stage](bolt-bevy-Systems).

### `destroy_body`

```rust
pub fn destroy_body(&mut self, handle: BodyHandle) -> bool {
    if !self.is_valid(handle) {
        return false;
    }
    let index = (handle.0.raw() & BODY_INDEX_MASK) as usize;

    // SAFETY: `is_valid` guarantees the ID occupies a live slot — a body
    // allocated by this PhysicsWorld that has not yet been destroyed.
    unsafe {
        let body_interface = self.body_interface();
        if joltc_sys::JPC_BodyInterface_IsAdded(body_interface, handle.0.raw()) {
            joltc_sys::JPC_BodyInterface_RemoveBody(body_interface, handle.0.raw());
        }
        joltc_sys::JPC_BodyInterface_DestroyBody(body_interface, handle.0.raw());
    }

    self.slots[index] = INVALID_BODY_ID;
    self.user_data[index] = 0;
    true
}
```

Remove (detaches from the simulation) then destroy (frees the C++ body), then the crucial last step: the slot is reset to `INVALID_BODY_ID`. From this instant, the handle in your hand is **stale**: its generation no longer matches anything, and every future call rejects it. A double `destroy_body` returns `true` then `false` (contract-tested).

### `ray_cast` and `RayHit`: the query that starts without a handle

Every method above answers a question about a body you already hold. `ray_cast` is the other kind of question — *"what's out there?"* — and it deliberately breaks the CRUD template: no handle input, and no `unsafe` block (with the `IsAdded` pre-checks gone from the template too, the query and the CRUD methods now share the same two-step shape: validate, then call).

```rust
pub fn ray_cast(&self, origin: Vec3, direction: Vec3) -> Option<RayHit>
```

The ray is a segment from `origin` along `direction`, and **the magnitude of `direction` is the ray's maximum distance**: a normalized direction casts a 1-meter ray. To probe 10 m along a unit vector `dir`, pass `dir * 10.0`. The query returns the **single closest** body the segment intersects — Jolt walks its broadphase trees, tests the surviving candidates exactly, and keeps the smallest fraction, pruning everything farther as it goes. Bodies beyond the ray's length are never reported.

One consequence of the closest-hit contract bites early: **a ray whose origin lies on or inside a body reports that body itself at fraction `0.0`**, shadowing everything downrange. Confirmed with a probe during the `raycast_demo` build — an origin exactly on a sphere's surface returned `Some` at fraction `0.0`, an origin just beyond it returned `None`. Callers casting from inside their own geometry must offset the origin past it; the proper remedy, a body filter that excludes the shooter, is the deferred filter capability tracked in [#9](https://github.com/ItsPouria/bolt/issues/9).

The `RayHit` struct (declared in this file, just after `BodyHandle`) carries four fields, all prepared before you see them:

```rust
pub struct RayHit {
    pub body: BodyHandle,   // minted from the hit's raw ID and slot-table-validated
    pub user_data: u64,     // the payload the body was spawned with
    pub hit_point: Vec3,    // computed for you: origin + fraction * direction
    pub fraction: f32,      // 0.0 at the origin, 1.0 at the ray's far end
}
```

- **`fraction` is a parameter of the ray, not a distance in meters.** Multiply it by the direction's magnitude to get meters traveled; `hit_point` is the product of exactly that arithmetic, computed by the world so callers don't repeat it.
- **The hit's body ID is untrusted input.** Jolt reports a raw body ID, and the [unforgeability rule](#4-bodyhandle-the-unforgeable-address) applies to query hits exactly as it does to spawn returns: the world mints a `BodyHandle` and runs it through the same [`is_valid`](#6-is_valid-and-the-slot-table) check before handing it out. A hit that fails validation (defensively) becomes `None` — never a forged handle.
- **`user_data`** comes back through the same public [`user_data`](#11-the-crud-methods) getter every other query uses — which is how bolt-bevy maps a hit back to its entity (`Entity::from_bits(hit.user_data)`).

`None` means: a miss, a ray too short to reach the nearest hit, a non-finite origin or direction, a zero-length direction (all input problems, rejected up front before Jolt is touched), or the defensive validation failure above. The query is read-only (`&self`): it wakes nothing and advances nothing.

One distinction worth underlining: **this is the crate's first fully-safe path to Jolt state — no `unsafe` block anywhere in the method.** Everything else funnels through the private [`body_interface`](#8-raw-access-the-private-body_interface-helper-and-the-hatch-thats-gone) helper; `ray_cast` instead goes through rolt's checked `NarrowPhaseQuery` wrapper, which puts the safety argument in reviewed binding code rather than a hand-written SAFETY comment. What today's API deliberately does *not* offer: surface normals, layer filtering, or collecting all hits — those are tracked in [issue #9](https://github.com/ItsPouria/bolt/issues/9), not promised here.

---

## 12. `Drop`: Teardown Ordering Is Load-Bearing

```rust
impl Drop for PhysicsWorld {
    fn drop(&mut self) {
        // SAFETY: Clean up all live bodies before tearing down the physics
        // system; every non-invalid slot holds a body this world allocated.
        unsafe {
            let body_interface = self.body_interface();
            for &raw in &self.slots {
                if raw == INVALID_BODY_ID {
                    continue;
                }
                if joltc_sys::JPC_BodyInterface_IsAdded(body_interface, raw) {
                    joltc_sys::JPC_BodyInterface_RemoveBody(body_interface, raw);
                }
                joltc_sys::JPC_BodyInterface_DestroyBody(body_interface, raw);
            }
        }

        // SAFETY: Drop ordering is critical. The `physics_system` MUST be dropped first,
        // as Jolt internally references the job_system and temp_allocator during its shutdown.
        unsafe {
            ManuallyDrop::drop(&mut self.physics_system);
        }

        // SAFETY: Now that the physics system is destroyed, it is safe to delete the allocator and job system.
        unsafe {
            JPC_JobSystemThreadPool_delete(self.job_system.as_ptr());
            JPC_TempAllocatorImpl_delete(self.temp_allocator.as_ptr());
        }
    }
}
```

Four phases, and the order is not negotiable:

1. **Sweep the slot table.** Every non-empty room's serial is destroyed through the body interface. This is *why the slot table exists as a `Vec` we can iterate*: dropping a world with live bodies must not trip Jolt's internal `JPH_ASSERT(mNumBodies == 0)`; there is a unit test spawning 10 active bodies and dropping the world to pin exactly that.
2. **Drop the physics system.** This is the [`ManuallyDrop`](Glossary) payoff: implicit field-drop order would not guarantee "system before its dependencies," so the destructor is invoked explicitly at the exact right line. Jolt's shutdown walks internal state that references the job system and allocator, both of which must still be alive.
3. **Delete the job system.**
4. **Delete the temp allocator.**

Swap steps 2–4 and you have use-after-free during shutdown: the kind of bug that only appears as a crash in *someone else's* code path, days later.

---

## 13. `Send` / `Sync`

```rust
// SAFETY: `PhysicsWorld` owns every C++ resource it touches — the
// `PhysicsSystem`, the temp allocator, and the job system's worker threads
// (allocated in `new`, freed only in `Drop`) — and none of them have thread
// affinity. The Rust-side state (`slots`, `user_data`) is plain data. Moving
// the world between threads therefore moves everything it depends on with it.
unsafe impl Send for PhysicsWorld {}

// SAFETY: Sharing `&PhysicsWorld` across threads is sound because no public
// API mutates Jolt state through `&self`:
// - Every mutating method takes `&mut self`, so the borrow checker rules out
//   any overlap between mutation and anything else from the Rust side.
// - The `&self` surface is read-only: body queries (`get_transform`,
//   `user_data`, `is_active`, ...) go through Jolt's *locking* body interface
//   (`JPC_PhysicsSystem_GetBodyInterface`, internally mutex-protected), and
//   `ray_cast` goes through rolt's `NarrowPhaseQuery`, a read-only view.
// - The one raw door — the private `body_interface()` helper — never leaves
//   the crate: only this impl's own methods reach it, readers and writers
//   alike, each validating handles first (the reads are safe because the
//   helper returns Jolt's *locking* interface). The public `physics_system()`
//   escape hatch was removed precisely because it let safe code bypass all
//   of this.
// - `step` drives Jolt's own worker threads, but only while the caller
//   holds `&mut self`, so no `&self` reader can overlap a step.
// Rust-level exclusivity is the primary guarantee; Jolt's locks are defense
// in depth.
unsafe impl Sync for PhysicsWorld {}
```

Why do these need manual implementation at all? Normally the compiler *derives* thread-safety automatically from a struct's fields. But the fields here are `ManuallyDrop` and raw C++ pointers, for which the compiler must assume the worst, so the safe defaults would be "not `Send`, not `Sync`," and you could never put a `PhysicsWorld` in a Bevy resource (which requires both). The `unsafe impl`s are the programmer telling the compiler: "I have verified this is safe."

The argument, in plain language:

- **`Send`** (movable between threads): an *ownership* argument. The world owns every C++ resource it touches — the `PhysicsSystem`, the temp allocator, and the job system's worker threads (allocated in [`new`](#7-new-construction), freed only in [`Drop`](#12-drop-teardown-ordering-is-load-bearing)) — and none of them have thread affinity. The Rust-side state (`slots`, `user_data`) is plain data. Moving the world between threads therefore moves everything it depends on with it.
- **`Sync`** (shareable as `&PhysicsWorld` across threads): an *exclusivity* argument. No public API mutates Jolt state through `&self`. Every mutating method takes `&mut self`, which the borrow checker guarantees is exclusive, so mutation can never overlap anything else. What remains on the `&self` surface is read-only: body queries (`get_transform`, `user_data`, `is_active`, …) go through Jolt's *locking* body interface, and [`ray_cast`](#11-the-crud-methods) goes through rolt's `NarrowPhaseQuery`, a read-only view. The one raw door — the private [`body_interface()` helper](#8-raw-access-the-private-body_interface-helper-and-the-hatch-thats-gone) — never leaves the crate: only the impl's own methods reach it, readers and writers alike, each validating handles first (the reads are safe because the helper returns the *locking* interface). The public [`physics_system()` escape hatch](#8-raw-access-the-private-body_interface-helper-and-the-hatch-thats-gone) was removed in the [issue #3](https://github.com/ItsPouria/bolt/issues/3) soundness work precisely because it let safe code bypass all of this. And [`step`](#9-step-and-set_gravity) drives Jolt's worker threads only while the caller holds `&mut self`, so no reader can overlap a step.

The practical consequence: `PhysicsWorld` works as a `Res<PhysicsWorld>` / `ResMut<PhysicsWorld>` in any Bevy system. Bevy's scheduler never runs systems with conflicting resource access at the same time, but it *will* run several `Res<PhysicsWorld>` readers in parallel on different threads — exactly the situation `Sync` exists for. Rust-level exclusivity is the primary guarantee; Jolt's internal mutexes are defense in depth. And the promise is pinned, not just claimed: a compile-time test, `physics_world_is_send_and_sync`, fails to build if either `unsafe impl` is ever removed (see [Testing Strategy](Testing-Strategy)).

---

## 14. Testing the World

The world's test suite lives in two places, and the split is deliberate ([full story](Testing-Strategy)):

- **In-crate unit tests** (bottom of `world.rs`) are *white-box*: they construct `BodyHandle` values directly through the private field, forging raw IDs to prove that invalid, unallocated, and **stale-generation** handles are rejected. The staleness test literally adds `1 << 23` to a destroyed body's raw ID, bumping the generation while keeping the index. A newer set of tripwires pins Jolt's *real* behavior where forging can't reach it: one spawns → destroys → spawns again to prove a **recycled slot** rejects its original handle; one demands **64 unique handles** from 64 spawns; one drops a world holding a **static, a kinematic, and a dynamic** body cleanly; and one clamps a **zero or negative substep count** to a single collision step instead of tripping a Jolt assert. The user-data test round-trips the payload through the public [`user_data`](#11-the-crud-methods) getter — and asserts `None` once the body is destroyed. The four `ray_cast` tests pin the query contract white-box style: among two stacked boxes the **closest** hit wins; a miss and a ray-too-short both return `None` (the direction's magnitude is the ray's maximum distance — one case deliberately casts a normalized direction, the classic 1-meter-ray gotcha); and non-finite or zero-length inputs are rejected as `None` before Jolt is touched. Note what those tests *don't* do: they never call [`step`](#9-step-and-set_gravity). Jolt's broadphase contains a body the moment it is added, so spawn-then-query is legal in the same breath. The [#8](https://github.com/ItsPouria/bolt/issues/8) damping tests extend the same white-box style to spawn validation: a **13-row truth table** for the `is_finite_and_non_negative` predicate (finiteness and sign, never magnitude — `-0.0` counts as zero, huge-but-finite damping is a user choice, `+inf` is what only the finiteness half catches), `None` rejections for **negative**, **NaN**, and **+inf** damping on either field at the `spawn_body` level, and one physics canary: two identically-launched bodies differing only in linear damping (Jolt's 0.05 vs 5.0) must decelerate at measurably different rates (ratio asserted at 0.25 against a physics reality of ~8%) — if the creation-settings write-through ever regressed to inheriting the default, both bodies would decay identically and the ratio would collapse toward 1. Unlike the raycast quartet, the canary does [`step`](#9-step-and-set_gravity) the world — half a simulated second, long enough for the decay gap to open. The [#7](https://github.com/ItsPouria/bolt/issues/7) construction-validation tests give [`new`](#7-new-construction) the same treatment: `test_zero_max_bodies_panics_readably`, `test_max_bodies_above_jolts_limit_panics_readably`, and `test_invalid_num_threads_panics_readably` pin the readable panic messages via `should_panic(expected)` — covering the inputs that previously aborted or misconfigured Jolt — while `test_one_max_bodies_is_the_legal_floor` proves the floor is usable, not merely accepted: a `max_bodies: 1` world spawns a body into its single slot and reads it back through the handle. The three `move_kinematic` tests extend the tier to the displacement-driven channel: `test_move_kinematic_lands_on_next_step` pins the not-a-teleport contract — the body is still at its origin after the call — plus the landing itself, one step of exactly `delta_time` arriving at the target pose, rotation included; `test_move_kinematic_refuses_non_kinematic_and_invalid_inputs` feeds the method a **static** body (the null-motion-properties trap Jolt's own `MoveKinematic` does not guard: the refusal must happen before the FFI call, or the process dies), a **dynamic** body, zero/negative/NaN `delta_time`, non-finite targets, and finally a stale handle, asserting every refusal leaves the body exactly where it was; and `test_move_kinematic_velocity_persists_until_reissued` is the persistence canary: after landing at the target, a second step *without re-issuing* carries the body twice as far — the exact behavior every caller must design around, and the ECS layer now has: bolt-bevy's `move_transform_driven_kinematics` re-issues the move every fixed tick, so "script stopped editing" collapses into "target ≡ current" and the velocity decays to zero, and it checks the *composed* target for finiteness — the check sits after parent frame × local, so NaN entering through any ingredient (the body's own local, a plain parent's transform, a NaN scale through the parent frame) is caught; a non-finite target this method would silently refuse would otherwise strand the *last* drive velocity in place forever, so the drive halts the body instead ([both moves on the Systems page](bolt-bevy-Systems)). The [#1](https://github.com/ItsPouria/bolt/issues/1) force family pins its semantics analytically, all against the same test mule — `box_spawn`'s 2 m cube, which at Jolt's default convex density of 1000 kg/m³ (`ConvexShape.h`) masses exactly 8000 kg: `test_add_impulse_changes_velocity_immediately_without_step` proves the defining difference from force — 8000 N·s on 8000 kg reads 1 m/s *before any step*, and a second kick adds to an existing 0.5 m/s rather than overwriting it (Δv semantics); `test_add_force_waits_for_step_then_applies_analytically` is its mirror image — velocity dead flat before the step, ΣF/m·dt = 1/60 m/s after it (zero damping keeps the value exact), with two 4000 N calls in one tick summing to the full 8000 N; `test_add_force_is_one_step_lived` is the accumulator's tombstone — step, then step again *without re-issuing*, and the velocity must hold steady (a surviving force would read 2/60), the exact contract the ECS force layer now honors: bolt-bevy's `apply_external_forces` re-issues every fixed tick instead of gating on `Changed<ExternalForce>` ([Systems](bolt-bevy-Systems), whose `test_unchanged_external_force_keeps_applying` pins the pipeline side of it); `test_add_torque_spins_without_translating` checks ω = τ/I·dt against the analytic inertia of a solid box — 16000/3 kg·m² per axis (MassProperties' `(y²+z², x²+z², x²+y²)·m/12`), so 16000 N·m yields 0.05 rad/s after one 1/60 s step — and asserts the center of mass never moved; `test_force_family_wakes_sleeping_bodies` earns its conclusion by asserting its own precondition: two boxes genuinely asleep after 3 s of settling on a *wide* floor (the second sits at x = 5 and would fall off a cube-sized floor forever — a perpetually falling body never sleeps, and the precondition assert catches exactly that), then all three calls must activate the sleepers, with the impulse's 10 m/s landing immediately alongside the wake; and `test_force_family_refusal_sweep` walks the whole refusal surface — NaN, `+inf`, and `−inf` on a live body, then a step proving the velocity stayed finite *and* zero (the guard protects the simulation, not merely the FFI call), a static and a kinematic whose pose and velocity survive all three calls untouched (Jolt's own `IsDynamic()` gate silently ignores non-dynamics), and a destroyed handle that all three calls accept without a panic. The review of this family was mutation-probed: swapping a force argument into an impulse call (or deleting an `is_finite` guard) fails the corresponding test.
- **`bolt-core/tests/handles.rs`** is a separate crate that can *only* use the public API. It proves the contract from the outside: handles stay valid while their body lives, go dead after destroy, double-destroy reports `false`, `user_data` round-trips through the public API, a world at capacity reports `None` for the spawn rather than panicking, and cross-world handles never corrupt memory.

---

## Where to next

- [Shapes & Layers](bolt-core-Shapes-and-Layers): where `ShapeSpec::create()` and the layer filters consumed by `new()` actually live.
- [Wrapper & Plugin](bolt-bevy-Wrapper-and-Plugin): how bolt-bevy wraps this type as a Bevy resource.
- [Physics Concepts](Physics-Concepts): what `Dynamic`/`Static`/`Kinematic` and CCD mean physically.
