# Components: `bolt-bevy/src/components.rs`

This is the file you touch as a Bolt *user*: every Bevy component that makes an entity physical. The page walks `components.rs` in file order, explains the reflection annotations, and documents the scale-baking policy in `Collider::to_spec` (architectural [decision 5](Architecture)).

First, two annotations you'll see on every component:

**`#[derive(Component)]` + `#[reflect(Component)]`.** The first makes the type usable in Bevy's ECS. The second registers it with Bevy's *reflection* system, the machinery that lets tools (scene serialization, the editor, remote debugging) inspect and reconstruct component data by name at runtime, without knowing the type at compile time. Without it, saving a scene containing your entity would silently drop its physics. Registration itself happens in the [plugin](bolt-bevy-Wrapper-and-Plugin) via `app.register_type::<…>()`.

**`#[non_exhaustive]`** on `RigidBody` and `Collider` tells downstream crates the enum may grow variants in future releases, so their `match` arms must include a catch-all. It's a compatibility promise: adding `Collider::ConvexHull` later won't be a breaking change.

---

## 1. `RigidBody`: how the entity moves

```rust
#[non_exhaustive]
#[derive(Component, Clone, Debug, Eq, PartialEq, Reflect)]
#[reflect(Component)]
#[require(
    Transform,
    LinearVelocity,
    AngularVelocity,
    LinearDamping,
    AngularDamping
)]
pub enum RigidBody {
    /// A dynamic body affected by forces, gravity, and impulses (e.g. crates, debris).
    Dynamic,
    /// A static body that does not move and has infinite mass (e.g. terrain, floors, walls).
    Static,
    /// A kinematic body that is not affected by gravity or forces, but can push dynamic bodies.
    /// It is moved manually by setting its velocity or position.
    Kinematic,
}
```

This is the mirror of `bolt-core`'s [`BodyType`](bolt-core-World); the wrapper `match`es one to the other at spawn time. What the variants mean *physically* is in [Physics Concepts](Physics-Concepts); the short version: **Dynamic** falls and gets pushed, **Static** never moves, **Kinematic** ignores all forces and does exactly what your code tells it (while shoving dynamic bodies aside).

### `#[require(…)]`: components that come along automatically

```rust
#[require(
    Transform,
    LinearVelocity,
    AngularVelocity,
    LinearDamping,
    AngularDamping
)]
```

This is Bevy's **required components** mechanism: spawning an entity with a `RigidBody` automatically inserts `Transform`, `LinearVelocity`, `AngularVelocity`, `LinearDamping`, and `AngularDamping` too (unless you already added them). Why it's here: the [systems](bolt-bevy-Systems) assume these exist; the velocity sync systems query them as `Option<&LinearVelocity>`, and required components guarantee the common case is `Some` from the moment of spawning. What breaks without it: every user would have to remember `.insert(LinearVelocity::default())` or their velocities would silently never sync.

The two damping components are required for a subtler reason: `#[require]` inserts missing components via their `Default`. Both implement `Default` **explicitly** (not `derive`d) to return `0.05` — Jolt's own default. A derived `Default` would be `0.0`, and every existing scene would silently lose its damping. The explicit impl keeps bodies spawned without an explicit damping value behaving exactly as they did when they inherited Jolt's silent default.

A minimal physics entity is therefore just:

```rust
commands.spawn((
    Transform::from_xyz(0.0, 4.0, 0.0),
    RigidBody::Dynamic,
    Collider::Box { half_extents: Vec3::splat(0.5) },
));
```

(`LinearVelocity`, `LinearDamping`, and friends arrive on their own.)

---

## 2. `Collider`: the collision shape

```rust
#[non_exhaustive]
#[derive(Component, Clone, Debug, PartialEq, Reflect)]
#[reflect(Component)]
pub enum Collider {
    Box {
        half_extents: Vec3,
    },
    Sphere {
        radius: f32,
    },
    Capsule {
        half_height: f32,
        radius: f32,
    },
    Cylinder {
        half_height: f32,
        radius: f32,
    },
}
```

Mirror of [`ShapeSpec`](bolt-core-Shapes-and-Layers), same four primitives, same units (meters), same Y-axis alignment for capsule/cylinder. The crucial difference from `ShapeSpec` is stated on the enum doc:

> All dimensions are in **local space** (meters) **before** the entity's `Transform::scale` is applied. When spawned, Bolt will automatically scale these primitives based on the entity's global scale.

In other words: a `Collider` is authored in "modeling units": you can reuse one `Collider::Sphere { radius: 1.0 }` on entities of any size, and the entity's scale makes it big or small. The baking to final dimensions happens once, below.

Each variant documents its scaling policy inline, on the variant itself:

- **`Box`**: each axis scales independently (a scaled box is a box).
- **`Sphere`**: *true ellipsoids are not supported by the underlying physics solver*, so a non-uniformly scaled sphere becomes a sphere scaled uniformly by the **largest** scale component (`scale.max_element()`).
- **`Capsule` / `Cylinder`**: the height follows `scale.y`; the radius follows the **larger** of `scale.x`/`scale.z` (radius must stay uniform, so it takes the conservative-max value).

### `to_spec`: scale baked at the boundary

```rust
pub(crate) fn to_spec(&self, scale: Vec3) -> ShapeSpec {
    let scale = scale.abs();
    match self {
        Collider::Box { half_extents } => ShapeSpec::Box {
            half_extents: *half_extents * scale,
        },
        Collider::Sphere { radius } => ShapeSpec::Sphere {
            radius: radius * scale.max_element(),
        },
        Collider::Capsule {
            half_height,
            radius,
        } => ShapeSpec::Capsule {
            half_height: half_height * scale.y,
            radius: radius * scale.x.max(scale.z),
        },
        Collider::Cylinder {
            half_height,
            radius,
        } => ShapeSpec::Cylinder {
            half_height: half_height * scale.y,
            radius: radius * scale.x.max(scale.z),
        },
    }
}
```

This is the single place where Bevy-flavored geometry becomes physics-flavored geometry, and it is [decision 5](Architecture): **the entity scale is multiplied in here, once, and `bolt-core` never sees a transform**. Applying `scale.abs()` ensures negative scale factors (e.g. from mirrored or flipped entities) yield positive shape extents rather than triggering shape construction rejection. The produced `ShapeSpec` carries final, baked dimensions; the physics world builds exactly that shape and holds no opinion about where it came from.

Why this design? Alternative: pass a scale (or full transform) into `bolt-core` and let it scale shapes at construction. That would drag transform semantics, and eventually hierarchy questions, into the engine-agnostic crate, and it would mean core owns a policy (max-element for spheres, etc.) that is really an engine presentation concern. Keeping it in `to_spec` means core stays pure data-in/data-out, and the scaling policy is documented where users read it: on the `Collider` variants.

Note `to_spec` is `pub(crate)`: users never call it; the [spawn system](bolt-bevy-Systems) computes the entity's global scale and the wrapper invokes it inside `spawn_body`.

Two caveats worth knowing:

- Scale is baked **once per spawn**. Changing an entity's `Transform` scale after the body exists does not, by itself, resize the collider — a `Transform` write routes to the [teleport check](bolt-bevy-Systems), not to a respawn. But respawning is no longer "despawn and pray": mutating `RigidBody` or `Collider` in place triggers a respawn (below), and the respawn re-computes the global scale, so a resize is one `Collider` mutation away.
- The scale used is the entity's **global** scale, computed through the hierarchy via `TransformHelper` (see [Systems](bolt-bevy-Systems)), so a child entity inherits its parents' scaling correctly.

### Mutating `RigidBody` / `Collider` respawns the body

The [spawn system](bolt-bevy-Systems) matches `Or<(Changed<RigidBody>, Changed<Collider>)>`, so either component being written — including an in-place `*rb = RigidBody::Dynamic` through `Mut<RigidBody>`, not just a full `.insert()` replacement — tears down the old Jolt body and spawns a fresh one from the current components and pose. The swap is engineered to be non-destructive: the old body's Jolt-side velocities carry over unless the entity has explicit `LinearVelocity`/`AngularVelocity` components, the old body is destroyed only after the replacement exists, and a rejected mutation (say, a collider with a negative extent) keeps the last-known-good body simulating with a warning until the component is fixed. [`test_in_place_rigidbody_mutation_respawns_body`](Testing-Strategy) pins the in-place variant end to end.

---

## 3. `JoltBody`: the link between entity and body

```rust
/// A component attached to Bevy entities that have a live Jolt Physics body.
#[derive(Component, Debug)]
#[component(immutable)]
pub struct JoltBody(pub(crate) BodyHandle);

impl JoltBody {
    /// Returns the [`BodyHandle`] linking this entity to its physics body.
    ///
    /// Handles are opaque and cannot be forged; the physics world rejects
    /// stale ones after their body is destroyed.
    pub fn handle(&self) -> BodyHandle {
        self.0
    }
}
```

This component is inserted by the [spawn system](bolt-bevy-Systems) once the entity's body exists in Jolt; its presence *is* the "this entity is physical" flag. Three details:

- **`pub(crate)` field**: outsiders get the handle only through `.handle()`. Nothing to change there: the field is the same unforgeable [`BodyHandle`](bolt-core-World) as core's, just re-exported in a component.
- **`#[component(immutable)]`**: Bevy won't let systems take `&mut JoltBody`. The handle is assigned at spawn and never rewritten in place; immutability makes "swap someone's handle" unrepresentable. (Bolt removes and re-adds the component through lifecycle [observers](Glossary) instead of mutating it.)
- **You rarely need it directly** (the systems use it internally), but it's your ticket for manual queries: `world.resource::<PhysicsWorld>().get_transform(entity.get::<JoltBody>()?.handle())`.

---

## 4. `LinearVelocity` / `AngularVelocity`: user-facing motion control

```rust
/// The linear velocity of a rigid body in meters per second.
///
/// Modifying this component will update the body's velocity in the physics engine.
#[derive(Component, Debug, Clone, Copy, PartialEq, Default, Deref, DerefMut, Reflect)]
#[reflect(Component)]
pub struct LinearVelocity(pub Vec3);

/// The angular velocity of a rigid body in radians per second, in
/// world space — the vector's direction is the body's spin axis.
///
/// Modifying this component will update the body's angular velocity in the physics engine.
#[derive(Component, Debug, Clone, Copy, PartialEq, Default, Deref, DerefMut, Reflect)]
#[reflect(Component)]
pub struct AngularVelocity(pub Vec3);
```

Newtype wrappers around `Vec3` with public inner fields: `.0` works, and `Deref`/`DerefMut` let you write `velocity.y = 2.0` directly (the [kinematic elevator example](https://github.com/ItsPouria/bolt/blob/master/bolt-examples/src/bin/kinematic_elevator.rs) leans on this). Units: meters/second linear, radians/second angular — and angular is **world-space**: the vector's direction is the spin axis, its magnitude the spin rate (an earlier revision of the doc comment said "around the local X, Y, and Z axes"; the correction landed in the source itself — angular quantities are world-space).

The doc comment promise is the whole [change-detection contract](bolt-bevy-Systems): *modify the component → the `apply_velocities` system notices (via `Changed<LinearVelocity>`) → writes it into Jolt before the next step*. This is how you drive kinematic bodies and deliver instant velocity changes: they're just component writes. (Core's [push family](bolt-core-World) — `add_force`/`add_torque`/`add_impulse` — is the *contributing*-a-change counterpart; the [wrapper resource delegates](bolt-bevy-Wrapper-and-Plugin) all three, and the same family's component face lives [two sections down](#6-externalforce--externaltorque--externalimpulse-pushing-as-components) — `ExternalForce`-class components applied by the pipeline's [ApplyForces stage](bolt-bevy-Systems).)

One nuance: `sync_transforms` writes velocities *back* into these components every tick using `bypass_change_detection()`; otherwise, physics-produced velocity changes would look like user edits and echo back into the engine. That asymmetry (user writes propagate down, engine writes don't bounce up) is explained with the code in [Systems](bolt-bevy-Systems).

---

## 5. `LinearDamping` / `AngularDamping`: spawn-time motion tuning

```rust
/// The linear (translational) damping of a rigid body, in inverse seconds.
///
/// Velocity decays exponentially as `v(t) = v₀·e^(−d·t)`: the default of
/// `0.05` (Jolt's own) retains ~97.5% of a body's speed after half a second,
/// while `0.0` leaves analytic gameplay code (projectile arcs, aiming,
/// replays) exact. Only meaningful for dynamic bodies.
///
/// Read once at spawn — unlike the velocity components, changing this
/// component after the body exists has no effect until the body is respawned
/// (runtime damping control is pending an upstream JoltC API). Values must
/// be finite and non-negative; the world rejects invalid ones at spawn.
#[derive(Component, Debug, Clone, Copy, PartialEq, Deref, DerefMut, Reflect)]
#[reflect(Component)]
pub struct LinearDamping(pub f32);

impl Default for LinearDamping {
    /// Jolt's own default, so bodies spawned without an explicit damping
    /// value keep the behavior they previously inherited silently.
    fn default() -> Self {
        Self(0.05)
    }
}
```

`AngularDamping` is the rotational twin: same `f32` newtype, same exponential law (`ω(t) = ω₀·e^(−d·t)`), same default, same rules.

These follow the [velocity-component pattern](#4-linearvelocity--angularvelocity-user-facing-motion-control) — newtype, public `.0`, `Deref`/`DerefMut`, reflected — **but not its behavior**. The velocity components are a live write-back channel (`apply_velocities` reads them every tick); the damping components are **read exactly once, at spawn**, alongside [CCD](#10-continuouscollision-the-ccd-opt-in) and the collider's scale. Setting `LinearDamping(0.0)` on an entity whose body already exists does nothing: the value is consumed when the [`BodySpawn`](bolt-core-World) is assembled and Jolt has no runtime damping API at Bolt's pinned `joltc-sys` revision (the ask is filed upstream as [SecondHalfGames/JoltC#28](https://github.com/SecondHalfGames/JoltC/issues/28), still open; until it lands and Bolt bumps the pin, read-at-spawn is the whole story). To change a body's damping today, respawn it.

The other sharp edge is the **explicit `Default`**: it returns `0.05`, Jolt's own default, rather than the derived `0.0` — because `#[require]` fills in missing components via `Default`, a derived impl would silently un-damp every existing scene. That's also why the [spawn system](bolt-bevy-Systems) falls back to `0.05` if the component is somehow absent. The physics itself — decay law, units (1/s), when `0.0` is the right call — is in [Physics Concepts](Physics-Concepts); the world-side validation (finite and non-negative, rejected with `None` at spawn) is on the [world page](bolt-core-World).

---

## 6. `ExternalForce` / `ExternalTorque` / `ExternalImpulse`: pushing as components

The [push family](bolt-core-World)'s ECS face — landed on [#1](https://github.com/ItsPouria/bolt/issues/1), this is the component answer to "how does my gameplay system shove a dynamic body?" — three newtype wrappers following the [velocity-component template](#4-linearvelocity--angularvelocity-user-facing-motion-control) exactly:

```rust
/// A continuous linear force, in newtons, applied to the body every
/// fixed tick while this component is present.
///
/// The vector is world-space, and presence is the re-issue: Jolt clears
/// its force accumulator after every step, so a sustained push (thrust,
/// wind, springs) is inserted once and left alone — no per-tick writes.
/// Only meaningful on dynamic bodies (Jolt silently ignores forces on
/// statics and kinematics); a non-zero push wakes a sleeping one.
/// Applied through
/// [`PhysicsWorld::add_force`](crate::world::PhysicsWorld::add_force).
#[derive(Component, Debug, Clone, Copy, PartialEq, Default, Deref, DerefMut, Reflect)]
#[reflect(Component)]
pub struct ExternalForce(pub Vec3);

/// A continuous torque, in newton-meters, applied to the body every
/// fixed tick while this component is present.
///
/// The angular sibling of [`ExternalForce`]: a world-space vector whose
/// direction is the spin axis (right-hand rule), the same
/// presence-is-the-re-issue contract, and the same dynamics-only
/// meaning (Jolt silently ignores torque on statics and kinematics).
/// Applied through
/// [`PhysicsWorld::add_torque`](crate::world::PhysicsWorld::add_torque).
#[derive(Component, Debug, Clone, Copy, PartialEq, Default, Deref, DerefMut, Reflect)]
#[reflect(Component)]
pub struct ExternalTorque(pub Vec3);

/// A one-shot impulse, in newton-seconds: an instant velocity kick
/// (`Δv = impulse / mass`) applied at the next `ApplyForces` run,
/// after which Bolt resets the component to `Vec3::ZERO`.
///
/// The reset is change-detection-safe (it never looks like a user
/// write), so a fresh kick is always a fresh component write — insert,
/// mutate, or write the same value again after a tick. Leaving it at
/// zero does nothing. An impulse whose change was consumed before its
/// body existed — written while bodyless or non-dynamic, or bundled
/// into an unordered `FixedUpdate` command-spawn whose flush lands
/// after the apply system's window — is **discarded** when the body
/// comes into existence as a dynamic body (zeroed, with a warning);
/// a non-dynamic holder skips it, and the discard lands at the
/// dynamic flip: impulses are consumed or discarded, never carried.
/// Writes made outside `FixedUpdate`, or from systems ordered before
/// the `Spawn` stage, fire normally. The vector is world-space and
/// lands at the center of mass (a pure push, no spin). Only
/// meaningful on dynamic bodies; a non-zero kick wakes a sleeping
/// one. Applied through
/// [`PhysicsWorld::add_impulse`](crate::world::PhysicsWorld::add_impulse).
#[derive(Component, Debug, Clone, Copy, PartialEq, Default, Deref, DerefMut, Reflect)]
#[reflect(Component)]
pub struct ExternalImpulse(pub Vec3);
```

The template holds — public `.0`, `Deref`/`DerefMut`, `#[reflect(Component)]` with registration in the [plugin](bolt-bevy-Wrapper-and-Plugin) — with one instructive difference from the damping twins: **`Default` is derived here**, giving `Vec3::ZERO`, and that's *correct* in a way it wouldn't be for damping. Zero is genuinely the right default for a push: a component that does nothing until you write it. Damping needed an explicit `0.05` because Jolt's own default is nonzero and a derived zero would have silently un-damped every scene ([§5](#5-lineardamping--angulardamping-spawn-time-motion-tuning)); the push family has no such hidden inheritance to preserve. Units: **newtons** (force), **newton-meters** (torque), **newton-seconds** (impulse); all three vectors are **world-space** — torque's direction is the spin axis, right-hand rule.

The split to internalize is the same continuous-versus-one-shot the [physics page](Physics-Concepts) teaches, now expressed as component lifecycles:

- **`ExternalForce` / `ExternalTorque`: presence is the re-issue.** Jolt clears its per-body accumulator after every step, so what keeps a push alive is simply the component continuing to exist — insert it once and leave it alone, and the [ApplyForces stage](bolt-bevy-Systems) re-issues it into Jolt every fixed tick, unconditionally (deliberately *not* through a `Changed` filter — [why](bolt-bevy-Systems)). Removing the component removes the push.
- **`ExternalImpulse`: one-shot with a reset.** The kick (an instant `Δv = impulse / mass`, landing at the center of mass — a pure push, no spin) fires once per component write, after which Bolt resets the component to `Vec3::ZERO` through `bypass_change_detection()`. The bypass is what keeps "a fresh kick is a fresh component write" true: the reset never masquerades as a user edit, so writing the same value again fires again ([the system's mechanics](bolt-bevy-Systems)).

Two qualifiers both flavors share. **Dynamics-only:** the applying systems skip statics and kinematics ECS-side, and Jolt would silently ignore them anyway — aiming a push component at a platform is a no-op, not an error. **Wake, with an asterisk:** a *non-zero* value wakes a sleeping body — but so does a *zero* one (Jolt's activation default fires before it looks at the value), which is exactly why the systems skip zero vectors before calling: a calm wind must not pin its holder awake forever.

None of the three appears in `RigidBody`'s `#[require]` list, and that is a decision, not an omission. The required components ([Transform](Coordinate-Systems-and-Hierarchies), the velocity pair, the damping pair) are state *every* body needs a slot for — the sync and spawn machinery reads them unconditionally. A push is opt-in gameplay intent: the overwhelming majority of entities never push anything, and auto-inserting a push component into every archetype would be dead weight with no default behavior to justify it. You add one when a specific system has a push to deliver.

---

## 9. `StaticMarker`: the sync filter

```rust
/// A marker component used to efficiently filter out static bodies from transform synchronization.
#[derive(Component, Debug, Clone, Copy, PartialEq, Default, Reflect)]
#[reflect(Component)]
pub struct StaticMarker;
```

A **marker component**: it carries no data and exists purely to be matched on. Inserted automatically alongside `JoltBody` when the body is `RigidBody::Static`. Why it's here instead of matching on `RigidBody::Static` in queries: `sync_transforms` runs every tick over every body; the `Without<StaticMarker>` filter (the `With<RigidBody>` that once sat beside it lives in the fetch as `&RigidBody` now) lets Bevy's archetype system exclude all statics *architecturally* (they never even enter the iteration) rather than testing an enum per entity per frame. What breaks without it: a static floor would get its `Transform` rewritten from the physics world every tick, clobbering any user repositioning and wasting sync bandwidth.

---

## 10. `ContinuousCollision`: the CCD opt-in

```rust
/// Enables Continuous Collision Detection (CCD) for a dynamic rigid body.
///
/// Use this on fast-moving objects to prevent them from tunneling through walls
/// or visually penetrating the floor.
#[derive(Component, Debug, Clone, Copy, PartialEq, Default, Reflect)]
#[reflect(Component)]
pub struct ContinuousCollision;
```

Another marker. Its presence at spawn time sets `BodySpawn.use_ccd = true`, which maps to Jolt's `JPC_MOTION_QUALITY_LINEAR_CAST` instead of discrete motion quality (the mapping happens in [`spawn_body`](bolt-core-World)). For what tunneling is and when you need CCD, see [Physics Concepts](Physics-Concepts). The one-line version: a bullet moving 1000 m/s steps 16 m per frame at 60 Hz and passes straight through a 0.1 m wall between frames; CCD sweeps the motion continuously instead.

Note it's consumed **at every (re)spawn, but only there** (`Or<(Changed<RigidBody>, Changed<Collider>)>` query): adding the marker to an existing body fires neither `Changed` filter, so nothing respawns and CCD stays off. It's read fresh whenever a (re)spawn does happen — so adding the marker *and then* nudging `RigidBody` or `Collider` (triggering a respawn) enables it after all. It shares that lifecycle with the [`LinearDamping`/`AngularDamping`](#5-lineardamping--angulardamping-spawn-time-motion-tuning) components — the "consumed at spawn" family also covers the collider's scale.

---

## 11. `TransformDriven`: the kinematic ownership marker

```rust
/// Marks a kinematic body as driven by user `Transform` edits.
///
/// While marked, the entity's local `Transform` is **user-authoritative**:
/// `sync_transforms` deliberately does not mirror the physics state into
/// it (that mirror-write is what laundered the parent's motion out of the
/// drive target for parented bodies — the drive would chase its own tail
/// and preserve the status-quo world pose instead of tracking the parent
/// frame). The per-tick kinematic drive issues `move_kinematic` toward
/// parent frame × local, so propagation renders the truth regardless, and
/// each component keeps a single writer: the user writes the local of a
/// marked body, sync writes everything else.
///
/// Removed when the user writes a velocity component (the velocity path
/// takes over) or the body is respawned. Managed by Bolt. Manual
/// insertion: on a non-kinematic it is inert (the drive skips it and sync
/// keeps mirroring); on a kinematic it claims the drive immediately,
/// halting velocity-path motion at the body's current pose.
#[derive(Component, Debug, Clone, Copy, Default, Reflect)]
#[reflect(Component)]
pub struct TransformDriven;
```

The newest marker, and — since the user-authoritative-local fix — reflected and registered like its siblings. Its contract is unusual enough to spell out: when you edit the `Transform` of a kinematic body, `apply_user_transforms` claims the marker on it instead of teleporting the Jolt body; from that moment the entity's **local `Transform` is user-authoritative** — `sync_transforms` deliberately skips mirroring the physics pose into it, so the per-tick `move_transform_driven_kinematics` system reads your intent directly when it computes `parent frame × local` and issues `move_kinematic` with real velocity. (Velocity components still mirror while marked — they can't launder intent, and they're how the drive's decay-to-zero is observable.) The skip is not cosmetic: the old mirror-write laundered the parent's motion out of the drive target for parented bodies, making them hold a fixed world pose instead of tracking the parent frame — the single-writer fix and its story are told on the [Systems page](bolt-bevy-Systems). The skip is also **kinematic-gated** (`marker present && RigidBody::Kinematic`, not the marker alone): a hand-inserted marker on a dynamic body keeps its mirror, so it can't freeze the ECS pose while gravity keeps moving Jolt. Writing a velocity component by hand strips the marker again — `apply_velocities` treats that as the velocity path taking over — and a respawn strips it too, because a fresh body starts unowned. The exits are exhaustive: removing the body's `RigidBody` or `Collider` strips it (both lifecycle observers name it in their removal tuples), and a failed fresh spawn strips it as well — the marker can never outlive the body it named. It is exported from the [prelude](https://github.com/ItsPouria/bolt/blob/master/bolt-bevy/src/prelude.rs) through the components glob so user code can query it, though gameplay code rarely needs to: the marker's life cycle is Bolt's business. Manual insertion's semantics are **per body type**, and the marker's doc comment spells them out because "does nothing" is only half the story. On a **non-kinematic** the marker is inert, by two mechanisms: the [drive skips it ECS-side](bolt-bevy-Systems) — the loop's first statement is a `RigidBody::Kinematic` gate, so a wrongly-marked body costs nothing per tick, not even the futile `GetMotionType` refusal [core's kinematic-only guard](bolt-core-World) would otherwise deliver — and sync keeps mirroring (the gate above), where an earlier revision's marker-only mirror skip would have frozen a marked dynamic body's ECS view while gravity moved Jolt, making manual insertion badly false for exactly that body type. On a **kinematic**, though, a hand-inserted marker is *live*: it claims the drive immediately — the very next tick's `move_transform_driven_kinematics` starts issuing `move_kinematic` toward `parent frame × local`, reading the local as user intent — which halts velocity-path motion at the body's current pose (target ≡ current, and the drive's decay zeroes the velocity). A marker is not a decoration; it is an ownership transfer — one more reason the cheat sheet says Bolt manages it. Why a marker at all (two authoring paths must coexist), how a spawn-time insert is kept from claiming it (the birth-tick discriminator), and why an edit lands on the same tick it is made — that story is told once, on the [Systems page](bolt-bevy-Systems).

---

## Component cheat sheet

| Component | You add it? | Purpose |
|---|---|---|
| `RigidBody` | ✅ required | Motion type: `Dynamic` / `Static` / `Kinematic`; auto-requires `Transform`, `LinearVelocity`, `AngularVelocity`, `LinearDamping`, `AngularDamping`; mutating it (in place or `.insert`) respawns the Jolt body |
| `Collider` | ✅ required | Local-space shape; scale baked at spawn; mutating it respawns the body (velocity-continuously) |
| `LinearVelocity` | optional (auto-inserted) | m/s; write any time — synced to Jolt via change detection |
| `AngularVelocity` | optional (auto-inserted) | rad/s; write any time — synced to Jolt via change detection |
| `LinearDamping` | optional (auto-inserted) | 1/s; set **before spawn** — read once, later changes ignored until respawn |
| `AngularDamping` | optional (auto-inserted) | 1/s; same read-at-spawn lifecycle, for spin decay |
| `ExternalForce` | optional | N; continuous push, world-space — **presence is the re-issue** (applied every fixed tick while the non-zero component is held); dynamics only; a non-zero value wakes sleepers |
| `ExternalTorque` | optional | N·m; same presence-is-the-re-issue contract for spin (world-space vector = spin axis); dynamics only |
| `ExternalImpulse` | optional | N·s; one-shot kick (Δv = J/m at the center of mass) — fires once per write, Bolt resets it to zero; a fresh write fires again; dynamics only |
| `ContinuousCollision` | optional | Enable CCD at spawn |
| `TransformDriven` | ❌ Bolt manages it | Kinematic `Transform`-edit ownership: claimed on your edit, stripped when you write a velocity, the body respawns, or its `RigidBody`/`Collider` is removed — while held on a kinematic, your local `Transform` is user-authoritative (sync skips mirroring into it) and the per-tick `move_kinematic` path drives the body |
| `JoltBody` | ❌ Bolt inserts it | The entity ↔ handle link; read `.handle()` |
| `StaticMarker` | ❌ Bolt inserts it | Excludes statics from transform sync |

---

## Where to next

- [Wrapper & Plugin](bolt-bevy-Wrapper-and-Plugin): the resource and plugin that consume these components.
- [Systems](bolt-bevy-Systems): the pipeline that reads them every tick.
- [Physics Concepts](Physics-Concepts): the meaning behind `Dynamic`/`Kinematic`/CCD.
