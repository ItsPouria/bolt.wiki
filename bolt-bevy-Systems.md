# Systems & the FixedUpdate Pipeline: `bolt-bevy/src/systems.rs`

Every behavior Bolt exhibits each tick lives in this one file — one exception: `apply_gravity`, [stage 3](#4-stage-3-apply_gravity), lives in its own twenty-line module (`gravity.rs`) — six ordered stages, nine systems, three lifecycle observers. This page walks the file in order, then assembles the whole tick into a diagram. The prerequisite for reading it is one Bevy concept:

**Change detection.** Every component and resource in Bevy tracks when it was last mutated. A query filter like `Changed<T>` matches only entities whose `T` was written since that system last ran. For velocities (`LinearVelocity`/`AngularVelocity`), physics-driven writes are *hidden* from change detection via `bypass_change_detection()`, so anything that fires `Changed<LinearVelocity>` is, by construction, a user edit. For `Transform`, `sync_transforms` intentionally marks moving bodies as changed so Bevy's transform propagation and renderer see the motion — so `apply_user_transforms` can't use the same trick. Instead it compares each change's tick against the [`LastPhysicsSyncTick`](#7-stage-6-sync_transforms-results-flow-back-up) resource: a `Changed<Transform>` written by `sync_transforms` itself carries that system's exact run tick and is skipped; a second, birth-tick comparison ([below](#the-birth-tick-discriminator-spawn-placement-is-not-motion)) discards spawn placement the same way; and a tight divergence threshold remains as the residual float-noise filter for whatever survives.

---

## 1. `PhysicsSet`: the pipeline skeleton

```rust
#[derive(SystemSet, Debug, Clone, PartialEq, Eq, Hash)]
pub enum PhysicsSet {
    /// Spawns new bodies.
    Spawn,
    /// Applies velocity changes from ECS to Jolt.
    ApplyVelocities,
    /// Applies gravity forces.
    ApplyGravity,
    /// Re-issues continuous external forces/torques and applies one-shot
    /// impulses from ECS components into Jolt, just before the step.
    /// The slot is a latency choice, not a correctness requirement — the
    /// accumulator would treat a later re-issue exactly the same.
    ApplyForces,
    /// Steps the physics simulation.
    Step,
    /// Synchronizes transforms from Jolt back to ECS.
    SyncTransforms,
}
```

A `SystemSet` is a named ordering anchor: systems join a set, and the [plugin](bolt-bevy-Wrapper-and-Plugin) orders the sets with `.chain()`. The full tick, all inside Bevy's `FixedUpdate` schedule (which runs 0..N times per rendered frame on a fixed clock; see [Physics Concepts](Physics-Concepts)):

```
FixedUpdate (runs 0..N × per frame, fixed Δt)
│
├─ 1. Spawn            spawn_physics_bodies
│     ⚑ ApplyDeferred  (command flush barrier — JoltBody visible immediately)
├─ 2. ApplyVelocities  apply_velocities → apply_user_transforms
│                      → move_transform_driven_kinematics
├─ 3. ApplyGravity     apply_gravity            (only when Gravity changed)
├─ 4. ApplyForces      apply_external_forces → apply_external_impulses
├─ 5. Step             step_physics             (the only place time advances)
└─ 6. SyncTransforms   sync_transforms          (Jolt → ECS writeback)

observers (event-driven, not scheduled):
   Remove<JoltBody>   → destroy the Jolt body
   Remove<RigidBody>  → remove JoltBody (which cascades to the row above)
   Remove<Collider>   → remove JoltBody (same cascade)
```

The reading order to keep in mind: **downstream first** (user intent flows ECS → Jolt in stages 1–4), **then time advances** (stage 5), **then results flow back up** (stage 6). Cleanup is event-driven, off the critical path.

---

## 2. Stage 1: `spawn_physics_bodies`

```rust
pub fn spawn_physics_bodies(
    mut commands: Commands,
    query: Query<
        (
            Entity,
            &RigidBody,
            &Collider,
            Option<&JoltBody>,
            Option<&LinearVelocity>,
            Option<&AngularVelocity>,
            Option<&LinearDamping>,
            Option<&AngularDamping>,
            Option<&ContinuousCollision>,
        ),
        Or<(Changed<RigidBody>, Changed<Collider>)>,
    >,
    transform_helper: TransformHelper,
    mut physics_world: ResMut<PhysicsWorld>,
) {
```

**The filter is the interesting part.** `Or<(Changed<RigidBody>, Changed<Collider>)>` matches both newly spawned physics entities (`Added<T>` sets `Changed<T>` in Bevy) and existing entities whose `RigidBody` or `Collider` was replaced or mutated in place. That second case is a **respawn**: the old Jolt body is replaced with a new one carrying the updated motion type, collider geometry, and `StaticMarker` decision. Because Bolt itself never mutates `RigidBody` or `Collider` during normal simulation, this system is free on every tick where nothing spawned or changed. The `Option<&JoltBody>` in the fetch is the respawn tell: `Some` means this is a replacement, not a first spawn.

**Respawn semantics.** Replacing a live body naively would be destructive — a rejected replacement would leave the entity with *nothing* simulating. The system therefore follows three rules, straight from the doc comment:

- The previous body's Jolt-side velocities are captured **before any teardown** and used as the fallback when the entity carries no explicit `LinearVelocity`/`AngularVelocity` components, so a respawn is velocity-continuous.
- The previous body is destroyed only **after** its replacement has spawned successfully.
- If a respawn fails, the previous body and components are kept and only a warning is logged; fixing the component later re-fires `Changed<…>` and retries.

**World-space coordinates through the hierarchy.** A child entity's `Transform` is local; physics needs world space. The system uses Bevy's `TransformHelper` to compute the full global transform on demand:

```rust
let global = transform_helper
    .compute_global_transform(entity)
    .unwrap_or(GlobalTransform::IDENTITY);
let (scale, rotation, position) = global.to_scale_rotation_translation();
```

Note the **scale** in the destructure: this is the global scale (parents included) that [`Collider::to_spec`](bolt-bevy-Components) will bake into the shape. Then the optional components are deref'd into plain values — the velocity fallbacks coming from the captured Jolt state, the damping components defaulting to `0.05` (their Jolt-faithful `Default`; `#[require]` normally guarantees presence, the fallback just mirrors it) — and the request is assembled:

```rust
// Capture the Jolt-side velocity before any teardown so a respawn
// stays velocity-continuous even when the entity carries no
// `LinearVelocity`/`AngularVelocity` components.
let (fallback_lin_vel, fallback_ang_vel) = existing_body
    .and_then(|old| physics_world.get_linear_and_angular_velocity(old.0))
    .unwrap_or((Vec3::ZERO, Vec3::ZERO));

let lin_vel = linear_velocity.map(|v| **v).unwrap_or(fallback_lin_vel);
let ang_vel = angular_velocity.map(|v| **v).unwrap_or(fallback_ang_vel);
let lin_damp = linear_damping.map(|d| **d).unwrap_or(0.05);
let ang_damp = angular_damping.map(|d| **d).unwrap_or(0.05);

let body_id = physics_world.spawn_body(BodySpawnRequest {
    entity,
    collider,
    scale,
    position,
    rotation,
    rigidbody,
    linear_velocity: lin_vel,
    angular_velocity: ang_vel,
    linear_damping: lin_damp,
    angular_damping: ang_damp,
    use_ccd: ccd.is_some(),
});
```

This call used to feed the wrapper's old positional signature; since [#8](https://github.com/ItsPouria/bolt/issues/8) it builds a [`BodySpawnRequest`](bolt-bevy-Wrapper-and-Plugin) — named fields, borrowed `&Collider`/`&RigidBody`, nothing cloned. Note what the damping slots *don't* do: there's no per-tick write-back for them. Damping is [read once, at spawn](bolt-bevy-Components); changing the component on an existing body does nothing until it respawns.

**Success, respawn, and failure paths** — now a three-arm `match`, because `Some`/`None` alone no longer captures the outcomes:

```rust
match body_id {
    Some(id) => {
        // Destroy the previous body only after its replacement exists:
        // a failed respawn must never tear down a working body.
        if let Some(old_body) = existing_body {
            physics_world.destroy_body(old_body.0);
        }
        let mut entity_cmds = commands.entity(entity);
        entity_cmds.insert(JoltBody(id));
        // A respawn is a fresh body: a marker from the previous one
        // must not survive (e.g. a kinematic switched to dynamic
        // would keep a stale TransformDriven the move refuses anyway).
        entity_cmds.remove::<TransformDriven>();
        if *rigidbody == RigidBody::Static {
            entity_cmds.insert(StaticMarker);
        } else {
            entity_cmds.remove::<StaticMarker>();
        }
    }
    None if existing_body.is_some() => {
        // A mutation was rejected (e.g. an invalid collider). Keep the
        // last-known-good body and components so the entity keeps
        // simulating; fixing the component later triggers another
        // `Changed<...>`-driven respawn attempt.
        warn!(
            "Failed to respawn physics body for entity {:?}; keeping the previous body",
            entity
        );
    }
    None => {
        warn!(
            "Failed to spawn physics body for entity {:?}; removing RigidBody, \
             Collider, and ExternalImpulse (any ExternalForce/ExternalTorque is kept)",
            entity
        );
        commands.entity(entity).remove::<(
            RigidBody,
            Collider,
            JoltBody,
            StaticMarker,
            TransformDriven,
            // The impulse is dead data without a body (its change
            // was consumed or will be discarded at the door when a
            // retry succeeds) — strip it. ExternalForce/Torque are
            // LIVE user data that auto-resumes the moment a body
            // exists (presence is the re-issue): they stay.
            ExternalImpulse,
        )>();
    }
}
```

The `Some` arm is success: the new `JoltBody` is inserted (the entity↔body link), plus [`StaticMarker`](bolt-bevy-Components) for statics (or stripped unconditionally for dynamic/kinematic bodies so entities transitioning away from `Static` never retain a stale marker) — and the [`TransformDriven`](bolt-bevy-Components) marker is stripped too, because a respawn builds a fresh body and a marker from the previous one must not survive it. And only *then* is the old body destroyed, so on the Jolt side the entity is never without a live body: the replacement exists before the predecessor dies. (The ECS component swap itself lands at the [`ApplyDeferred`](Glossary) barrier below, so within the tick the entity's old `JoltBody` briefly points at the destroyed handle — harmless, since every world API rejects stale handles and the flush is the next thing that runs.)

The first `None` arm is a **failed respawn** (invalid damping, invalid collider dims, non-finite/unnormalized pose or velocity, world at capacity — whatever made the wrapper's `spawn_body` return `None` for an entity that already had a body). Nothing is torn down: the last-known-good `JoltBody` keeps simulating, a `warn!` records the rejection, and because the offending `RigidBody`/`Collider` component is still there unmodified, fixing it later fires `Changed` again and the respawn is retried. [`test_failed_respawn_keeps_previous_body_simulating`](Testing-Strategy) pins exactly this: mutate a `Collider` to negative extents, assert the original handle survives and keeps falling, then fix the collider and assert a fresh handle appears.

The bare `None` arm is a **failed fresh spawn**. Keeping a `RigidBody`/`Collider` pair with no body behind it would be confusing at best, so the physics components (`RigidBody`, `Collider`, `JoltBody`, `StaticMarker`) are stripped — `TransformDriven` too, so an ownership marker cannot outlive the body it named, and `ExternalImpulse` with them: the kick is dead data without a body (its change was consumed, or will be discarded at the door when a retry succeeds), while `ExternalForce`/`ExternalTorque` stay — live user data that auto-resumes the moment a body exists (presence is their re-issue). A `warn!` logs the failure. Removing them also resets the lifecycle: if user code re-adds the components later, `Changed` fires again and the spawn is deliberately retried. Two unit tests pin the arm: `test_spawn_physics_bodies_failure` (a negative-extents entity ends up with no `JoltBody`) and `test_failed_spawn_strips_push_components` (the dead impulse is stripped, the force pair survives).

The velocity-continuous respawn has its own end-to-end test: [`test_collider_mutation_preserves_jolt_velocity_without_velocity_components`](Testing-Strategy) drops a body with *no* `LinearVelocity` component (Jolt is the only place its velocity lives), mutates the `Collider` mid-fall, and asserts the body keeps falling — a respawn that lost the Jolt-side velocity would freeze it in mid-air.

**The flush barrier.** The `JoltBody` insertions are queued `Commands`; they don't exist yet. The [plugin](bolt-bevy-Wrapper-and-Plugin) schedules Bevy's built-in `ApplyDeferred` system immediately after `PhysicsSet::Spawn`:

```rust
// Flush spawn commands immediately so JoltBody is queryable in the same tick
app.add_systems(
    FixedUpdate,
    ApplyDeferred
        .after(PhysicsSet::Spawn)
        .before(PhysicsSet::ApplyVelocities),
);
```

Without that barrier, stage 2 (`apply_velocities`, which queries `&JoltBody`) wouldn't see the new components until Bevy's next automatic sync point; a brand-new kinematic platform's initial velocity would silently vanish for a tick.

---

## 3. Stage 2: `apply_velocities` (user edits flow down)

```rust
pub fn apply_velocities(
    mut commands: Commands,
    mut physics_world: ResMut<PhysicsWorld>,
    query: Query<
        (
            Entity,
            &JoltBody,
            Option<&LinearVelocity>,
            Option<&AngularVelocity>,
            Option<&TransformDriven>,
        ),
        (
            Or<(Changed<LinearVelocity>, Changed<AngularVelocity>)>,
            Without<StaticMarker>,
        ),
    >,
) {
    for (entity, body, lin_vel, ang_vel, transform_driven) in query.iter() {
        if transform_driven.is_some() {
            // The user wrote a velocity by hand: the velocity path takes over,
            // and the per-tick MoveKinematic drive must stop — otherwise next
            // tick's move (target == current) would cancel this velocity.
            commands.entity(entity).remove::<TransformDriven>();
        }
        if let Some(vel) = lin_vel {
            physics_world.set_linear_velocity(body.0, **vel);
        }
        if let Some(vel) = ang_vel {
            physics_world.set_angular_velocity(body.0, **vel);
        }
    }
}
```

The canonical change-detection system: it only iterates dynamic/kinematic entities (`Without<StaticMarker>`) whose velocity components were *modified by user code this tick*. Remember why that works: stage 6 (`sync_transforms`) writes physics-produced velocities back with `bypass_change_detection()`, so those writes never fire `Changed` here. Anything this system sees is a genuine user edit: a kinematic platform's script, an impulse, a gameplay teleport-with-velocity.

That genuine-edit guarantee is also what makes the first loop body safe. A kinematic whose `Transform` you edit carries the [`TransformDriven`](bolt-bevy-Components) marker ([claimed below](#kinematic-edits-claim-ownership-instead-of-teleporting)), and the per-tick drive [further below](#move_transform_driven_kinematics-the-per-tick-drive) answers it by issuing `move_kinematic` every fixed tick. Left alone, that drive would cancel a hand-written velocity one tick later: target == current computes zero displacement, and the velocity you just set decays to nothing. So the strip above is ownership arbitration: **the velocity path takes the wheel the moment the user hand-writes a velocity.** No body-type check guards the strip — Bolt's claim path only ever marks kinematics, and a hand-inserted marker on any other body type is inert ([the marker's per-type semantics](bolt-bevy-Components)), so an unconditional strip costs nothing. The arbitration is complete with one last exit: [`spawn_physics_bodies`](#2-stage-1-spawn_physics_bodies) strips the marker on respawn, because a fresh body starts unowned — a kinematic switched to dynamic would otherwise carry a stale note the per-tick move refuses to act on anyway (`test_respawn_strips_transform_driven` pins it: claim first, mutate the `Collider`, respawn, and the marker is gone).

This is one of the two supported ways to move kinematic bodies — writing a velocity, or editing the `Transform` and letting the marker path drive it (below); the [kinematic_elevator example](https://github.com/ItsPouria/bolt/blob/master/bolt-examples/src/bin/kinematic_elevator.rs) is nothing but a system that writes `LinearVelocity`.

### `apply_user_transforms`: user `Transform` edits flow down

Also in `ApplyVelocities`, explicitly `.after(apply_velocities)`:

```rust
pub fn apply_user_transforms(
    mut commands: Commands,
    mut physics_world: ResMut<PhysicsWorld>,
    query: Query<
        (
            Entity,
            &RigidBody,
            &JoltBody,
            Ref<JoltBody>,
            Ref<Transform>,
            Option<&ChildOf>,
        ),
        Changed<Transform>,
    >,
    transform_helper: TransformHelper,
    last_sync_tick: Option<Res<LastPhysicsSyncTick>>,
) {
```

Runs over entities whose local `Transform` changed. Three signature details matter. The fetch takes `Ref<Transform>` instead of `&Transform` because the system needs `transform.last_changed()` — the exact tick this particular change happened on — and `Ref<JoltBody>` for the same reason on the body's *creation* tick (the discriminator below needs both). It takes `&RigidBody` because what to do with an edit now depends on the motion type. And it takes `Option<&ChildOf>` rather than an `Option<&GlobalTransform>`: for root entities (`child_of.is_none()`), `(transform.translation, transform.rotation)` is read directly without invoking `TransformHelper`; only child entities (`child_of.is_some()`) compute their global transform through the hierarchy, falling back to the local values if the helper can't resolve the chain. Unlike velocity components, `sync_transforms` (stage 6) *intentionally mutates* `Transform` without bypassing change detection—because Bevy's transform propagation and renderer require `Changed<Transform>` to know that dynamic meshes moved. Consequently, every moving physical entity will fire `Changed<Transform>` on the following frame.

### `LastPhysicsSyncTick`: skipping engine writes by tick

To distinguish legitimate user teleports from normal physics motion, the system first checks *who* made the change:

```rust
let sync_tick = last_sync_tick.and_then(|t| t.0);
for (entity, rigidbody, body, jolt_body_ref, transform, child_of) in query.iter() {
    // Ignore Transform changes that were written by `sync_transforms`
    if sync_tick == Some(transform.last_changed()) {
        continue;
    }
```

`LastPhysicsSyncTick` is a small resource declared in this file, immediately above `sync_transforms`:

```rust
#[derive(Resource, Default, Debug, Clone, Copy)]
pub struct LastPhysicsSyncTick(pub(crate) Option<bevy::ecs::change_detection::Tick>);
```

`sync_transforms` stamps its run's tick into the resource as its very first action, via Bevy's `SystemChangeTick` system parameter (`sync_tick.0 = Some(system_change_tick.this_run())`). `apply_user_transforms` then skips any `Changed<Transform>` whose `last_changed()` equals that tick — i.e. exactly the writes `sync_transforms` itself made. The exact-tick comparison is sound because Bevy allocates a distinct change tick to every system run: a write made by any other system, or by user code, necessarily lands on a different tick than the one recorded. The field is `pub(crate)` so callers can't fabricate or mutate the tick; the type is public only because the systems taking it as a parameter are public.

### The birth-tick discriminator: spawn placement is not motion

The tick-skip above filters *sync's* writes. It cannot see one last engine-adjacent write: the spawn tick's bundle insert. Spawning an entity with `Transform` in the bundle **is** a `Changed<Transform>` write, and the tick-skip has no `LastPhysicsSyncTick` record to compare it against. Without a guard, every kinematic would be marked as "edited" at birth — and the per-tick move [below](#move_transform_driven_kinematics-the-per-tick-drive), whose target equals the current pose at spawn, would cancel velocity-path motion every tick, neutering the elevator example and every velocity-driven kinematic.

The discriminator is **tick precedence**, one comparison:

```rust
// A Transform write that predates (or shares the tick with) the
// JoltBody's creation is spawn placement, not user motion — the
// body was just created at that pose. Claiming ownership for it
// would mark every kinematic at birth, and the per-tick move
// (target == current) would cancel velocity-path motion every tick.
// Tick precedence (not `is_added`, whose "since this system last
// ran" semantics treat everything as new on a system's first run)
// works both in the pipeline and under run_system_once tests.
//
// Two known edges, both accepted: the raw u32 compare is not
// wraparound-aware, and the u32 straddle across a change-tick wrap
// can misfire in BOTH directions — an ancient spawn read as newer
// than a fresh edit (skipped: a lost claim), or a placement write
// at u32::MAX−k read as older than a post-wrap flush (a false
// claim at birth). The vulnerable window per wrap equals the
// spawn-to-edit gap (any pair straddling the wrap misfires, however
// far apart); long-running servers that spawn kinematics
// continuously will eventually hit one. A wrap-aware compare
// (half-range wrapping_sub, like Tick::is_newer) would close it if
// this ever matters in practice. And a Commands-queued Transform
// write landing on the JoltBody's own flush tick is treated as
// placement forever — "placement wins" is the safe reading of an
// ambiguous case.
if transform.last_changed().get() <= jolt_body_ref.last_changed().get() {
    continue;
}
```

A `Transform` write whose tick predates (or shares) the `JoltBody`'s creation tick is placement, never motion — the body was created *at* that pose. The comment records the rejected alternative: `Ref::is_added` looks like the natural tool, but its "since this system last ran" semantics treat everything as new on a system's first run, which breaks `run_system_once` unit tests, where the system has no earlier run to compare against. Tick precedence works identically in the real schedule and under one-shot tests — five of this file's tests advance the change tick with an intermediate `sync_transforms` run between spawn and edit, exactly as the real schedule advances it between system runs. The comment also documents the comparison's two accepted edges. The raw `u32` compare is not wraparound-aware, and the u32 straddle across a change-tick wrap can misfire in *both* directions: an ancient spawn read as newer than a fresh edit (the edit is skipped — a lost claim), or a placement write near `u32::MAX` read as older than a post-wrap flush (a false claim at birth). The vulnerable window per wrap equals the *spawn-to-edit gap* — any spawn/edit pair straddling the wrap misfires, however far apart they sit — so long-running servers that spawn kinematics continuously will eventually hit one, and a wrap-aware compare (half-range `wrapping_sub`, like Bevy's `Tick::is_newer`) would close it if this ever matters in practice. (An earlier revision sized this window at ~1–2 change ticks; the correction: any pair straddling the wrap is exposed, not just near-adjacent ones.) The other edge: a `Commands`-queued Transform write landing on the `JoltBody`'s own flush tick reads as placement forever — "placement wins" is the safe reading of an ambiguous case.

### Kinematic edits claim ownership instead of teleporting

With both kinds of engine write classified away, whatever survives is a genuine user edit — and what happens next depends on the motion type:

```rust
if *rigidbody == RigidBody::Kinematic {
    // Don't teleport: hand ownership to the per-tick MoveKinematic
    // path. From here on the entity's local Transform is
    // user-authoritative (sync stops mirroring into it), so the
    // drive reads the user's intent directly. The auto sync point
    // on this system's ordering edge flushes the marker before the
    // move system runs, so the edit lands on this same tick's step.
    // Tiebreak: a velocity write and a Transform edit on the same
    // tick means this claim runs AFTER apply_velocities' strip —
    // the Transform edit wins, ownership following the most recent
    // authoring intent.
    commands.entity(entity).insert(TransformDriven);
    continue;
}
```

Dynamic and static bodies keep the teleport semantics (the [divergence threshold](#the-divergence-threshold-now-noise-tight) below). A kinematic instead claims the [`TransformDriven`](bolt-bevy-Components) marker and defers to the per-tick system [below](#move_transform_driven_kinematics-the-per-tick-drive), which drives it toward the ECS-derived pose with real velocity — the whole point being riders: a platform that arrives by teleport arrives at zero velocity and carries nothing, and friction acts only on velocity. There is no marker-chain latency: **the edit lands on the same tick it is made.** The insert is a queued `Commands` write, but the system's explicit `.after(apply_user_transforms)` edge to `move_transform_driven_kinematics` makes Bevy insert an automatic sync point there, which flushes the marker before the move system runs — claim, drive, and this tick's `step` landing the pose, all in one tick. Any latency a user perceives is `FixedUpdate` scheduling (0..N ticks per rendered frame), not this chain. The comment also records the same-tick tiebreak: if a velocity write and a `Transform` edit land on one tick, this claim runs *after* [`apply_velocities`](#3-stage-2-apply_velocities-user-edits-flow-down)'s strip, so the Transform edit wins — ownership follows the most recent authoring intent. The claim itself is pinned by a unit test in this file, `test_kinematic_transform_edit_claims_ownership_not_teleport`: after a genuine 5 mm kinematic edit, the marker is present *and* Jolt is still exactly at its spawn pose — unmoved at that instant because only the claiming system has run; the move system and the landing happen later in that same tick.

### The divergence threshold, now noise-tight

This tick check replaced an earlier design where a divergence threshold alone had to classify every `Changed<Transform>` — coarse enough to absorb float noise on engine writes, which meant genuine small user edits below the threshold were silently ignored. With the tick doing the discrimination, the threshold is free to tighten:

```rust
if let Some((world_pos, world_rot)) = physics_world.get_transform(body.0)
    && (world_pos.distance_squared(pos) > 1e-6 || (1.0 - world_rot.dot(rot).abs()) > 1e-5)
{
    physics_world.set_position_and_rotation(body.0, pos, rot);
}
```

Only if ECS and Jolt genuinely disagree does it call `set_position_and_rotation`, core's teleport, which also wakes the sleeping body. The threshold — `1e-6` squared-distance on position, `1e-5` on the rotation dot product — now matches `sync_transforms`' write-back deadband exactly; its job is absorbing float noise, not classifying writes. The tightening is observable: the old `1e-4` squared-distance floor ignored any nudge smaller than a centimeter, and the unit test `test_apply_user_transforms_small_nudge_after_sync` (in this file's test module) now nudges a **dynamic** entity by **5 mm** after a `sync_transforms` run and asserts the teleport lands in Jolt. The dynamic body is deliberate: kinematic edits no longer take this path at all — they claim the marker ([above](#kinematic-edits-claim-ownership-instead-of-teleporting)) — so the teleport semantics and their eat-window invariant (a genuine post-spawn edit survives the birth-tick discriminator) are pinned where they still apply. For child entities with local transform modifications, their world transform is resolved via `TransformHelper` before checking divergence against Jolt. (Note: in Bevy ECS, moving a *parent* modifies `parent.Transform` without triggering `Changed<Transform>` on children; hierarchy teleports are initiated by transforming the physical entity itself).

**Freshness of the teleport path, investigated (#11).** For a child whose ancestor chain contains a *moving physics body*, what does that `TransformHelper` resolution read? Local `Transform`s, composed on demand — the helper never touches the `GlobalTransform` component (propagation refreshes that only in `PostUpdate`; the helper recomposes from locals on every call). The ancestor's local was written by [`sync_transforms`](#7-stage-6-sync_transforms-results-flow-back-up) at the end of the previous tick — and at apply time that *is* the ancestor's current Jolt pose: `apply_user_transforms` runs before [`step_physics`](#6-stage-5-step_physics), and the step is the only thing that moves a body, so "written last tick" and "current" are the same number. The composed frame is exact as of apply time; the only lag observable is that this tick's step moves the parent again *after* the teleport, and sync's local re-expression absorbs that. An issue claiming a one-tick-stale ancestor frame here was investigated and closed as non-reproducing ([#11](https://github.com/ItsPouria/bolt/issues/11), closed 2026-11-11 — the staleness window is empty). The proposed remedy — swapping `TransformHelper` for `compute_world_affine` on the parent — was **declined**, not forgotten: for a dynamic parent the swap is a semantic no-op, and for the one genuinely divergent composition it is a regression — an actively-scripted [`TransformDriven`](bolt-bevy-Components) kinematic parent's ECS local is the user's intent (where the drive lands *this* tick), while its Jolt pose is the *last* landing, one step behind the platform; composing the intent frame is the better semantics there. The contract is pinned by a test instead: [`test_child_user_edit_lands_on_fresh_parent_frame`](Testing-Strategy) (Tier 3) scripts a per-tick local nudge on a child under a 1 m/s dynamic parent and asserts the child's Jolt pose lands at parent-pose-at-apply-time + local within 1 mm — one parent-step of error (~15 mm at 64 Hz) is the stale-frame signature the test would catch.

### `move_transform_driven_kinematics`: the per-tick drive

The system that makes the marker's promise good, wired in `ApplyVelocities`, explicitly `.after(apply_user_transforms)` — the same explicit edge whose auto-inserted sync point flushes the marker [above](#kinematic-edits-claim-ownership-instead-of-teleporting):

```rust
#[allow(clippy::type_complexity)]
pub fn move_transform_driven_kinematics(
    mut physics_world: ResMut<PhysicsWorld>,
    // Reads the entity's local Transform, which for marked bodies is pure
    // user intent (sync does not mirror into it — that mirroring is what
    // laundered the parent frame out of the target for parented bodies).
    query: Query<(&JoltBody, &RigidBody, &Transform, Option<&ChildOf>), With<TransformDriven>>,
    parent_bodies: Query<&JoltBody, With<RigidBody>>,
    body_globals: Query<&GlobalTransform, With<RigidBody>>,
    plain_hierarchy: Query<(Option<&ChildOf>, &Transform), Without<RigidBody>>,
    time: Res<Time<Fixed>>,
) {
    let delta_time = time.delta_secs();
    for (body, rigidbody, transform, child_of) in query.iter() {
        // ECS-side kinematic gate: a hand-inserted marker on a dynamic or
        // static body is inert (the drive refuses non-kinematics in
        // bolt-core), so skip it here rather than paying a futile
        // GetMotionType FFI refusal every tick.
        if *rigidbody != RigidBody::Kinematic {
            continue;
        }

        let target_affine = match child_of {
            Some(child_of) => compute_world_affine(
                child_of.parent(),
                &parent_bodies,
                &body_globals,
                &plain_hierarchy,
                &physics_world,
            )
            .map(|parent_affine| parent_affine * transform.compute_affine()),
            None => Some(transform.compute_affine()),
        };

        let Some(target_affine) = target_affine else {
            continue;
        };
        // Scale is deliberately dropped: MoveKinematic takes only the pose.
        let (_, rotation, position) = target_affine.to_scale_rotation_translation();

        // Refusal semantics, checked on the FINISHED target: NaN can enter
        // through any ingredient — the entity's local, a plain parent's
        // transform, a NaN scale via the parent frame — and all routes
        // converge here, after the composition. Sending a non-finite
        // target would be refused by move_kinematic's pre-FFI guard,
        // leaving the body holding its LAST drive velocity forever
        // (bolt-core's persistence contract) — a runaway, potentially
        // triggered by a sibling script's bad parent transform rather
        // than this body's own code. Halt instead. The warn fires only
        // when there is actually a runaway to stop (velocity non-zero),
        // so a persistently-poisoned script logs once, not per tick.
        if !position.is_finite() || !rotation.is_finite() {
            if physics_world
                .get_linear_velocity(body.0)
                .is_some_and(|v| v != Vec3::ZERO)
            {
                warn!("TransformDriven target is non-finite; halting body to prevent a runaway");
            }
            physics_world.set_linear_velocity(body.0, Vec3::ZERO);
            physics_world.set_angular_velocity(body.0, Vec3::ZERO);
            continue;
        }

        physics_world.move_kinematic(body.0, position, rotation, delta_time);
    }
}
```

Every marked kinematic gets a `move_kinematic` toward the ECS-derived pose, every fixed tick, through the wrapper's delegating [`move_kinematic`](bolt-bevy-Wrapper-and-Plugin) — core converts *target over `delta_time`* into an internally-set velocity ([the contract](bolt-core-World)), which is what gives the motion real velocity for friction and contacts to respond to. Five decisions carry the design:

- **Issued unconditionally, not on `Changed<Transform>`.** The velocity `move_kinematic` sets **persists until re-issued**. Issuing only when the `Transform` changed would leave that last velocity in place after the user's script stops editing — the platform would drift forever. Issuing every tick makes "stopped editing" mean "target ≡ current pose," so the computed velocity decays to zero and the body halts gracefully. (Core pins the persistence semantics with `test_move_kinematic_velocity_persists_until_reissued`; the acceptance test pinning the carry itself is the [`rider test`](Testing-Strategy) in Tier 3, and the halt itself is pinned there too — `test_transform_driven_platform_halts_when_script_stops` lets a platform's script stop mid-run and asserts zero drift for a full second after.)
- **The target is ECS-derived — the user's authority.** A root body takes its own `Transform`; a parented body composes the parent's world frame via `compute_world_affine` — called on the *parent*, never the entity, whose `JoltBody` would make the helper return the body's *Jolt* pose and silently discard the edit. The local `Transform` it reads is trustworthy precisely because of the [single-writer rule below](#the-transform-mirror-guard-one-writer-per-component): once marked, the entity's local Transform is written by the user and by nobody else. This is the [fresh-parent-frame helper](#children-a-fresh-parent-frame-computed-in-the-tick) sync uses, read in the forward direction: parent affine × local affine, instead of inverse × world affine. The parented branch is pinned end to end by the Tier 3 [`frame test`](Testing-Strategy), written specifically to catch the laundering bug the skip below fixes.
- **Scale is dropped.** The decomposition keeps rotation and position only, because `move_kinematic` takes only a pose — and Jolt never sees scale anyway ([spawn bakes it into colliders](bolt-bevy-Components)).
- **A marked non-kinematic is skipped ECS-side.** The fetch carries `&RigidBody`, and the loop's first statement is the gate: `if *rigidbody != RigidBody::Kinematic { continue; }`. The *semantics* it encodes — a hand-inserted marker on a dynamic or static body is inert, because [core's `move_kinematic`](bolt-core-World) refuses non-kinematics — already held; what the gate adds is cost: without it, every tick paid a futile `GetMotionType` FFI round-trip just to reach that refusal. With it, a wrongly-marked body costs nothing per tick. And it pairs with the [sync-side gate below](#the-transform-mirror-guard-one-writer-per-component) so the marker's meaning is uniform: on a kinematic it means *driven, local is user-authoritative*; anywhere else it means nothing, and nothing behaves differently because of it.
- **A non-finite *composed* target halts the body instead of running away.** The check sits after composition and decomposition, on the finished `position`/`rotation` — deliberately, because NaN can enter through *any* ingredient of the target: the entity's own local, a plain parent's `Transform`, a NaN scale riding in through the parent frame. All of those routes converge at the finished target, so that is the one place a single check catches them all. On failure the drive zeroes *both* velocities through the wrapper and skips the tick's move — the ECS local keeps whatever the script wrote (Bevy's standard NaN behavior), but the simulation stops. Without the guard, the script bug would be answered with silence: [core's `move_kinematic`](bolt-core-World) already ignores non-finite targets (its refusal leaves the body untouched), so the NaN move would be dropped and the body would keep its *last* drive velocity — which persists until re-issued — forever: a runaway. The first version of this check tested the entity's own `Transform` *before* composing anything, and the placement was itself a bug: a poisoned *parent* composed a NaN target the check never saw, `move_kinematic` refused it, and a perfectly healthy child held its last drive velocity forever — the same runaway, triggered by a *sibling* script's bug on the parent rather than the body's own code (the review probe measured it: 12 m of drift in four ticks). (And before the single-writer fix, sync's mirror write would have overwritten a bad *local* and self-healed the body; that accident is gone, so the halt is explicit.) The warn is conditional: it fires only when the body's linear velocity is non-zero — i.e. when there is an actual runaway to stop — so a persistently poisoned script logs once, not once per tick. Pinned by two tests in this file's test module: `test_non_finite_target_halts_instead_of_runaway` drives the body, writes a NaN *local*, and across the following four updates asserts `|velocity| < 0.1` and position stable within 5 cm; `test_non_finite_parent_halts_driven_child_instead_of_runaway` covers the parent route — the child's local stays finite throughout while the parent is poisoned — and was written red-first, failing at a 192 m/s runaway before the fix.

Riders are the acceptance proof: the Tier 3 [`rider test`](Testing-Strategy) scripts a 1.5 m/s platform through raw `Transform` writes and asserts an unparented dynamic crate is carried by friction alone — the one carry teleport semantics could never produce.

Notably absent from *this* stage: any way to apply a force, torque, or impulse — they have a stage of their own now. The [push family](bolt-core-World)'s component face — [`ExternalForce`/`ExternalTorque`/`ExternalImpulse`](bolt-bevy-Components) — is applied by the two systems of stage 4, [`ApplyForces`](#5-stage-4-apply_external_forces-and-apply_external_impulses), between gravity and the step. What reaches a dynamic body through *these* systems is velocity writes (above) and teleports; gravity is stage 3, the push components are stage 4, and the [wrapper's handle-level delegates](bolt-bevy-Wrapper-and-Plugin) remain the raw `ResMut<PhysicsWorld>` route for code that holds the resource directly.

---

## 4. Stage 3: `apply_gravity`

The one pipeline system that lives outside `systems.rs` — the whole of `gravity.rs` is this, plus the `Gravity` resource:

```rust
pub fn apply_gravity(mut world: ResMut<PhysicsWorld>, gravity: Res<Gravity>) {
    if gravity.is_changed() {
        world.set_gravity(gravity.0);
    }
}
```

Covered in [Wrapper & Plugin](bolt-bevy-Wrapper-and-Plugin): one `Res` change-check, one FFI call, only when `Gravity` was actually modified. Stages 2, 3, and 4 exist *because* `step_physics` (stage 5) is the point of no return: user intent must land in Jolt before time advances.

---

## 5. Stage 4: `apply_external_forces` and `apply_external_impulses`

The pipeline's newest stage, and the one that turns the [push family](bolt-core-World) from resource-level method calls into ECS vocabulary: the [`ExternalForce`/`ExternalTorque`/`ExternalImpulse` components](bolt-bevy-Components) are applied here, every fixed tick, just before time advances. Both systems forward through the [wrapper's delegates](bolt-bevy-Wrapper-and-Plugin), and both skip zero vectors and non-dynamic bodies — but their *filters* are deliberately different, and each filter's shape is forced by the physics underneath it.

```rust
/// Re-issues [`ExternalForce`] and [`ExternalTorque`] into Jolt every
/// fixed tick, unconditionally — deliberately *not* gated on `Changed`
/// — because Jolt clears its per-body force and torque accumulators
/// after every step: a change-gated force would apply for exactly one
/// tick and then silently vanish while its component sits unchanged
/// (core's `test_add_force_is_one_step_lived` pins this). The
/// component's presence *is* the re-issue: a sustained push is inserted
/// once and left alone.
///
/// Zero vectors are skipped rather than sent: Jolt's `AddForce` wakes
/// the body even for a zero force (its activation default fires
/// unconditionally inside the dynamic branch), so forwarding a calm
/// wind's `Vec3::ZERO` every tick would pin holders awake forever.
/// Skipping preserves the physics exactly — a zero force does nothing —
/// while letting bodies sleep.
///
/// Non-dynamic bodies are skipped ECS-side rather than paying a futile
/// FFI call Jolt would no-op itself — the same gate
/// [`move_transform_driven_kinematics`] uses. Sleeping bodies are *not*
/// skipped: a push is how they wake.
#[allow(clippy::type_complexity)]
pub fn apply_external_forces(
    mut physics_world: ResMut<PhysicsWorld>,
    query: Query<
        (
            &JoltBody,
            &RigidBody,
            Option<&ExternalForce>,
            Option<&ExternalTorque>,
        ),
        Or<(With<ExternalForce>, With<ExternalTorque>)>,
    >,
) {
    for (body, rigidbody, force, torque) in query.iter() {
        if *rigidbody != RigidBody::Dynamic {
            continue;
        }
        if let Some(force) = force
            && **force != Vec3::ZERO
        {
            physics_world.add_force(body.0, **force);
        }
        if let Some(torque) = torque
            && **torque != Vec3::ZERO
        {
            physics_world.add_torque(body.0, **torque);
        }
    }
}
```

**Why no `Changed` filter.** This is the same trap [core's accumulator contract](bolt-core-World) teaches at the API level, now with pipeline stakes: Jolt clears its per-body force and torque accumulator after every step, so a change-gated force system would apply the push for exactly one tick and then silently vanish while the component sits unchanged — the game would show a thrust that fires once and dies, with no error anywhere. Hence the deliberate absence of `Changed<…>`: the component's *presence* is the re-issue, and a sustained push (thrust, wind, springs) is inserted once and left alone. `test_unchanged_external_force_keeps_applying` pins exactly this through the real pipeline ([Testing Strategy](Testing-Strategy)); mutation-probing the system back onto a `Changed` filter fails it.

```rust
/// Applies [`ExternalImpulse`] as a one-shot kick: every body whose
/// component changed this tick receives the impulse — velocity changes
/// immediately, `Δv = impulse / mass` — after which the component is
/// reset to `Vec3::ZERO` through `bypass_change_detection`, so the
/// reset never looks like a user write. A plain write would trip
/// `Changed` again next tick and re-fire the same kick forever,
/// turning the one-shot into a machine gun; the bypass keeps "a fresh
/// kick is a fresh component write" true.
///
/// Unfireable impulses are discarded here, at the door — this system
/// is the consumer of changes, so it alone can judge "can this still
/// fire?": the `Or` filter also admits bodies whose `JoltBody` is
/// fresh (spawn or respawn), and a non-zero impulse that is *not*
/// changed by this system's own view had its tick consumed before the
/// body existed (written while bodyless or non-dynamic, or bundled
/// into a `FixedUpdate` command-spawn whose flush lands after this
/// system's window). Such a value can never fire; it is zeroed with a
/// warning — impulses are consumed or discarded, never carried — when
/// the body is (or becomes) dynamic; a non-dynamic holder skips it,
/// and the discard lands at the dynamic flip. A fresh write rides the
/// ordinary path and fires, including same-frame world-level inserts
/// and systems ordered before the `Spawn` stage.
///
/// Zero vectors and non-dynamic bodies are skipped without an FFI call
/// (Jolt ignores impulses on statics and kinematics anyway, and a zero
/// impulse would still wake a sleeping body for nothing).
#[allow(clippy::type_complexity)]
pub fn apply_external_impulses(
    mut physics_world: ResMut<PhysicsWorld>,
    mut query: Query<
        (&JoltBody, &RigidBody, &mut ExternalImpulse),
        Or<(Changed<ExternalImpulse>, Changed<JoltBody>)>,
    >,
) {
    for (body, rigidbody, mut impulse) in query.iter_mut() {
        if *rigidbody != RigidBody::Dynamic || **impulse == Vec3::ZERO {
            continue;
        }
        if !impulse.is_changed() {
            warn!(
                "Discarded an unfireable ExternalImpulse for entity {:?} — its change was \
                 consumed before the body existed; impulses are consumed or discarded, never \
                 carried",
                body
            );
            impulse.bypass_change_detection().0 = Vec3::ZERO;
            continue;
        }
        physics_world.add_impulse(body.0, **impulse);
        impulse.bypass_change_detection().0 = Vec3::ZERO;
    }
}
```

**Why the impulse *is* change-gated — and why the reset bypasses change detection.** An impulse is a one-shot kick (`Δv = impulse / mass`, instant, at the center of mass), so here `Changed<ExternalImpulse>` is exactly right: every body whose component was written this tick gets the kick once. The reset to `Vec3::ZERO` afterwards is the load-bearing half — and it must go through `bypass_change_detection()` (the [same tool](#velocity-write-back-bypass_change_detection) sync uses for its silent writes). A plain reset would trip `Changed` again on the next tick and re-fire the same kick forever, turning the one-shot into a machine gun. With the reset silent, "a fresh kick is a fresh component write" stays true: insert, mutate, or write the same value again after a tick — each fires exactly once. Both halves are pinned (`test_external_impulse_fires_once_and_resets`, `test_impulse_rewrite_fires_again`).

**The zero-skip.** Both systems refuse to call Jolt with a zero vector, and the reason is a source-verified quirk of the engine: a push wakes its body *even when the push is zero* — the activation default fires unconditionally inside Jolt's dynamic branch, before anyone looks at the value. So forwarding a calm wind's `Vec3::ZERO` every tick would do zero physics and infinite waking: its holders could never sleep. Skipping the call preserves the simulation exactly (a zero push integrates to nothing) while leaving sleep intact — `test_zero_external_force_lets_body_sleep` pins it by asserting its own precondition (the body is *genuinely* asleep under a zero `ExternalForce`).

**The ECS dynamic gate — and an honest note about it.** Both systems skip statics and kinematics before any FFI call. Audit-honest: that ECS-side gate is *masked* — Jolt itself silently ignores every push on a non-dynamic body (its `IsDynamic()` check), and removing the ECS-side skip alone keeps the whole suite green. The gate is kept for the same reason the [kinematic drive's gate](#move_transform_driven_kinematics-the-per-tick-drive) exists: avoiding a futile FFI round-trip per non-dynamic carrier per tick, not because any test could see the difference. Sleeping dynamics, by contrast, are *not* skipped — a push is how they wake.

**Why the pair is explicitly ordered.** Both systems take `ResMut<PhysicsWorld>`, so without an ordering edge Bevy flags the pair as ambiguous. The effects commute — one accumulates, the other kicks — but the plugin still pins them with `apply_external_impulses.after(apply_external_forces)`, because the ambiguity warning is invisible under `MinimalPlugins` (no `LogPlugin` to print it) and fatal for apps that escalate `ambiguity_detection` to `Error`. The pin is RED-first: `test_fixed_update_schedule_has_no_ambiguous_pairs` installs the escalated setting *before* the first schedule build and panics on the unfixed tree ([Testing Strategy](Testing-Strategy) has the vacuous-pass traps the test had to dodge).

One sharp edge, resolved by policy rather than mechanism: an `ExternalImpulse` written while its entity is bodyless or non-dynamic — or bundled into a `FixedUpdate` command-spawn whose flush lands after this system's window — has its `Changed` tick consumed without firing. The value would sit non-zero and permanently unfireable while the *same value* written after a scene save/load (which rebuilds change ticks) would fire: dead in place, alive across serialization. The resolution is discard-at-the-door, and this system is the one that judges, because it is the consumer of changes: the `Or` filter also admits fresh bodies, and a non-zero impulse that is *not* changed by this system's own view can never fire — it is zeroed through the bypass with a warning when the body comes into existence *as a dynamic body*; a non-dynamic holder skips it, and the discard lands at the dynamic flip (the body rebuild re-fires `Changed<JoltBody>`, giving the system its next look). Impulses are consumed or discarded, never carried. Writes outside `FixedUpdate` — same-frame world-level inserts included — or from systems ordered before the `Spawn` stage, fire normally; a failed fresh spawn strips the dead impulse but keeps `ExternalForce`/`ExternalTorque` (live user data that auto-resumes when a body exists). And the dead window itself is pinned deterministically: the bundle-spawn test orders its spawner `.after(PhysicsSet::Spawn).before(PhysicsSet::ApplyForces)`, so the flush lands inside the window by construction rather than executor-timing luck.

---

## 6. Stage 5: `step_physics`

```rust
pub fn step_physics(
    mut world: ResMut<PhysicsWorld>,
    config: Res<PhysicsConfig>,
    time: Res<Time<Fixed>>,
) {
    let delta_time = time.delta_secs();
    world.step(delta_time, config.collision_steps as i32);
}
```

Two inputs: the **fixed** timestep from `Time<Fixed>` (not the frame's variable delta; that's the entire point of running in `FixedUpdate`), and `collision_steps` read fresh from `PhysicsConfig` each tick, the field that is [deliberately absent from `WorldConfig`](bolt-bevy-Wrapper-and-Plugin) because it's a per-tick policy, not a world property. This is the only system in Bolt that advances time.

---

## 7. Stage 6: `sync_transforms` (results flow back up)

The largest system. Its main query:

```rust
mut query: Query<
    (
        &mut Transform,
        Option<&ChildOf>,
        &JoltBody,
        &RigidBody,
        Option<&mut LinearVelocity>,
        Option<&mut AngularVelocity>,
        Option<&TransformDriven>,
    ),
    Without<StaticMarker>,
>,
```

`Without<StaticMarker>`: statics are excluded *architecturally* (see the [marker's rationale](bolt-bevy-Components)); the `With<RigidBody>` that used to sit beside it in the filter was dropped as redundant — the `&RigidBody` fetch implies it. Two members of the fetch exist only so the per-body loop can recognize the one body class whose `Transform` must *not* be rewritten: `Option<&TransformDriven>` marks the class, and `&RigidBody` — added when the skip became kinematic-gated — narrows it to kinematics ([the guard below](#the-transform-mirror-guard-one-writer-per-component)). Everything else gets its transform rewritten from the simulation every tick; only *velocity mirroring* is gated on the body being active, below.

Beyond the main query, the system takes six parameters. Two close the loop with [`apply_user_transforms`](#3-stage-2-apply_velocities-user-edits-flow-down): `last_sync_tick: Option<ResMut<LastPhysicsSyncTick>>` and Bevy's `SystemChangeTick`. The other four feed the child-entity branch: `physics_world: Res<PhysicsWorld>` supplies body poses (including those of physics-body parents), and the three *parent-frame* queries — `parent_bodies: Query<&JoltBody, With<RigidBody>>`, `body_globals: Query<&GlobalTransform, With<RigidBody>>` (physics bodies' ECS scale — Jolt never sees scale, so the frame gets it from here), and `plain_hierarchy: Query<(Option<&ChildOf>, &Transform), Without<RigidBody>>` — are the ingredients of the fresh parent frame documented [below](#children-a-fresh-parent-frame-computed-in-the-tick). Its first action each run is to stamp its own change tick into the resource:

```rust
if let Some(mut sync_tick) = last_sync_tick {
    sync_tick.0 = Some(system_change_tick.this_run());
}
```

That's the write side of the tick-skip: every `Changed<Transform>` this system produces carries exactly this tick, which is how `apply_user_transforms` recognizes engine writes without a heuristic (the read side is [documented above](#lastphysicssynctick-skipping-engine-writes-by-tick)).

### The `is_active` gate: asleep means no velocity mirroring

The first thing the per-body loop does is ask Jolt whether the body is actually simulating:

```rust
let active = physics_world.is_active(body.0);

if !active {
    // A sleeping (or otherwise inactive) body has no Jolt-side
    // velocity to mirror: zero the components without tripping
    // change detection, as user code never wrote them.
    if let Some(velocity) = lin_vel.as_mut() {
        if velocity.0 != Vec3::ZERO {
            velocity.bypass_change_detection().0 = Vec3::ZERO;
        }
    }
    if let Some(velocity) = ang_vel.as_mut() {
        if velocity.0 != Vec3::ZERO {
            velocity.bypass_change_detection().0 = Vec3::ZERO;
        }
    }
}
```

Note what's *missing*: a `continue`. The gate covers velocity mirroring only — transform sync runs for sleeping bodies too. A sleeping body's own Jolt pose is fixed, but its **parent's frame may be moving**, and the local re-expression has to keep up or the ECS mirror drifts along with the parent ([#4](https://github.com/ItsPouria/bolt/issues/4)). An earlier version skipped inactive bodies entirely, which froze a sleeping child's local `Transform` while its parent kept moving — invisible until the parent-frame fix landed, because that bug's spurious teleports had been keeping children artificially awake (a force-free dynamic body [sleeps after 0.5 s](Physics-Concepts)). What [sleeping means physically](Physics-Concepts): the simulation has parked the body; its ground truth is "not moving."

What the gate still does: zero the velocity components of inactive bodies — asleep ones (statics never even arrive, thanks to `Without<StaticMarker>`; a stale handle also reports inactive) — so gameplay code reading `LinearVelocity` doesn't see a stale launch velocity from before the body fell asleep. The zeroing goes through `bypass_change_detection()`, so it doesn't masquerade as a user edit and echo back into Jolt via `apply_velocities`, and both writes are guarded by `!= Vec3::ZERO` so an already-zero component isn't even nominally written.

### The transform-mirror guard: one writer per component

Everything from the deadband below through the child-entity branch is wrapped in one condition, and its comment is the longest in the file because it encodes the feature's hardest-won lesson:

```rust
// Transform sync runs for sleeping bodies too: a sleeping body's
// Jolt pose is fixed, but its parent's frame may be moving, and the
// local re-expression must continue or the ECS mirror drifts along
// with the parent (#4). Stale handles return None and skip all of
// this; a sleeping root body compares equal and writes nothing.
//
// EXCEPT Transform-driven kinematics: their local Transform is
// user-authoritative (the drive's target is parent frame × local),
// and mirroring the Jolt pose back into it would launder the
// parent's motion out of the target — the drive would chase its
// own tail and hold the status-quo world pose instead of tracking
// the parent frame. Velocities still mirror; the drive lands the
// body at parent × local within a sub-step (the target is computed
// from the parent's pre-step pose, so a fast parent shows one
// sub-step of lag — v·dt), and propagation renders from the same
// frame, so the ECS view is exact.
// Kinematic-gated: a hand-inserted marker on a dynamic body must
// not freeze its ECS mirror (the drive refuses non-kinematics, so
// nothing would ever write the local) — the invariant "marker
// present ⇒ the drive is actually driving" holds only for
// kinematics, so only they get the mirror skip.
let transform_driven_kinematic =
    transform_driven.is_some() && *rigidbody == RigidBody::Kinematic;
if !transform_driven_kinematic
    && let Some((world_pos, world_rot)) = physics_world.get_transform(body.0)
{
    const POS_EPSILON_SQ: f32 = 1e-6;
    const ROT_EPSILON: f32 = 1e-5;
    // …deadband, inverse-affine re-expression, write-back — below…
```

For every unmarked *kinematic and dynamic* body — the guard is `!transform_driven_kinematic`, where `transform_driven_kinematic` means marker present **and** `RigidBody::Kinematic` — this is the stage-6 write-back as always. For a marked kinematic, the transform mirror is **skipped entirely**: while the [`TransformDriven`](bolt-bevy-Components) marker is held, the entity's local `Transform` is **user-authoritative** — the user is its only writer, and sync doesn't touch it.

The bug that forced this was subtle. The per-tick drive's target for a parented marked body is `parent frame × local`, but the *old* sync mirrored the Jolt pose back into the local of every non-static body, marked ones included. For a parented kinematic holding a fixed world pose, that mirror-write re-derived the local from the Jolt pose each tick — storing, say, `local.x = −parent.x` — so the next tick's target came out as `parent.x + (−parent.x) = 0`: the status quo. The drive was **chasing its own tail**, preserving whatever world pose the body already held instead of tracking the parent's moving frame. The parented coverage test found it: the child never rose and never tracked. A capture-into-the-marker design (`TransformDriven` carrying a `target_local` copied at claim time) was tried first and rejected for a clean reason: every *genuine* edit re-captures from the current local — which sync had just laundered — so the poisoned input poisons the copy, and the failure returns.

What landed instead is the **single-writer principle**: each component on the entity keeps exactly one writer. A marked body's local `Transform` is written by the user alone; sync writes everything else (other bodies' transforms, all mirrored velocities). Nothing is lost by the skip — the drive lands the body at `parent × local` every tick, so propagation still renders the truth — and the drive's target is the user's untouched intent by construction.

The skip is **kinematic-gated**, and the gate closed a footgun the marker-only version had. Marker presence alone was a broken invariant: the drive refuses non-kinematics ([bolt-core's kinematic-only guard](bolt-core-World) — `move_kinematic` returns without an FFI call for statics, whose null motion-properties pointer would be a release-mode null dereference in Jolt, and for dynamics, whose motion gravity and applied forces own), so a hand-inserted marker on a **dynamic** body meant nothing would ever write the local — sync skipped mirroring it, and the ECS pose froze in place while gravity kept moving Jolt. "Manual insertion does nothing" was true for statics and badly false for dynamics. The condition is therefore `transform_driven.is_some() && *rigidbody == RigidBody::Kinematic` (the `&RigidBody` in the fetch [above](#7-stage-6-sync_transforms-results-flow-back-up) feeds it), restoring the invariant the marker was meant to provide: **marker present ⇒ the drive is actually driving** — and only kinematics get the user-authoritative local. The comment also makes the skip's fidelity honest in a way the earlier text wasn't: the drive lands the body at `parent × local` *within a sub-step* — the target is computed from the parent's pre-step pose, so a fast parent shows one sub-step of lag (`v·dt`) — and propagation renders from that same frame, so the ECS view is exact.

### The write-back with a deadband

```rust
const POS_EPSILON_SQ: f32 = 1e-6;
const ROT_EPSILON: f32 = 1e-5;
```

Inside the [guard above](#the-transform-mirror-guard-one-writer-per-component) — so for every body the guard let through — the write-back works like this. For root entities (no parent), Jolt's world-space position goes straight into `Transform`, but only if it differs by more than the epsilon:

```rust
if transform.translation.distance_squared(world_pos) > POS_EPSILON_SQ
    || (1.0 - transform.rotation.dot(world_rot).abs()) > ROT_EPSILON
{
    transform.translation = world_pos;
    transform.rotation = world_rot;
}
```

The deadband skips writes for bodies whose pose didn't meaningfully change: sleeping/stacked bodies would otherwise generate dirty writes every tick, which matters both for performance and because a `Changed<Transform>` would hand [`apply_user_transforms`](#3-stage-2-apply_velocities-user-edits-flow-down) an entity to run its tick comparison against — wasted work for an engine write that would be skipped anyway. For a sleeping *root* body this comparison comes up equal every tick (nothing moves it; the gate above only silenced its velocity mirroring), so the deadband is what keeps a parked body write-free; for an awake body it absorbs sub-epsilon float noise.

### Children: a fresh parent frame, computed in the tick

For entities with a parent, writing Jolt's *world* coordinates into a *local* `Transform` would double-transform them (the full math is in [Coordinate Systems](Coordinate-Systems-and-Hierarchies)). The code still builds the world affine, multiplies by the inverse of the parent's world affine, and decomposes — but *where the parent affine comes from* is the interesting part:

```rust
let parent_affine = child_of.and_then(|c| {
    compute_world_affine(
        c.parent(),
        &parent_bodies,
        &body_globals,
        &plain_hierarchy,
        &physics_world,
    )
});
if let Some(parent_affine) = parent_affine {
    let world_affine = Affine3A::from_rotation_translation(world_rot, world_pos);
    let local_affine = parent_affine.inverse() * world_affine;
    let (_, local_rotation, local_translation) =
        local_affine.to_scale_rotation_translation();
    // …epsilon-checked write of local_rotation/local_translation…
}
```

**Why not just read the parent's `GlobalTransform`?** Because inside `FixedUpdate` it is one frame behind: Bevy's transform propagation runs in `PostUpdate`, so a parent that moved *this* tick carries a stale `GlobalTransform` exactly when `sync_transforms` runs. Dividing the child's fresh Jolt pose by that stale frame leaves an error equal to the parent's per-tick motion — and [`apply_user_transforms`](#3-stage-2-apply_velocities-user-edits-flow-down) fed that error back into Jolt as a teleport, every tick, compounding it: a force-free dynamic child drifted ~0.48 m along with a 1 m/s parent over 1 s ([#4](https://github.com/ItsPouria/bolt/issues/4)). The conceptual frame: for a dynamic body, **physics owns the world position; the hierarchy only owns how it is spelled in local coordinates**. A child's local `Transform` changes every tick precisely so its world position can stand still.

So the parent's world frame is computed fresh inside the tick, by the private helper `compute_world_affine`:

- **A parent that is itself a physics body** (has `JoltBody` + `RigidBody`, any motion type — including static) contributes its pose straight from `physics_world.get_transform()`: the authoritative Jolt pose, already world-space. Any ancestor walk **stops at the first physics body** — nothing above it can change the result.
- **That frame's scale comes from the ECS, not Jolt.** Jolt never sees ECS scale — spawn bakes it into colliders and child world offsets — so the frame is assembled `from_scale_rotation_translation`, with the scale read from the ancestor's `GlobalTransform` through `body_globals`. That read touches no other parameter of the system, so it cannot conflict, and its one-tick staleness only shows when scale itself is animated ([the scale rule](Coordinate-Systems-and-Hierarchies) has the full story).
- **A plain (non-physics) parent** composes its local `Transform` up the ancestor chain (again stopping at the first physics body or the root), through the `plain_hierarchy` query introduced [above](#7-stage-6-sync_transforms-results-flow-back-up).

That query's `Without<RigidBody>` filter is the whole trick. A system holding `&mut Transform` cannot also read `Transform` through another query — Bevy rejects the conflicting access — and the obvious tool, `TransformHelper`, panics at runtime with error B0001 here for exactly that reason: internally it queries `&Transform` on every entity in the world. The old stale-component read wasn't carelessness; `GlobalTransform` was the *only* conflict-free frame a single-pass `Transform` writer could get. Filtering the helper query `Without<RigidBody>` makes its reads disjoint from the mutation by construction — physics entities are exactly the entities it skips — so a fresh frame needs no `ParamSet` and no system split.

Note what the decomposition reads — `let (_, local_rotation, local_translation)`: the *child's own* scale component is discarded. Sync writes only translation and rotation; the child's local scale stays whatever the user set (and physics shapes had scale [baked in at spawn](bolt-bevy-Components) anyway). The *parent's* scale is a different story — that one rides in the frame itself, via the `body_globals` read [above](#children-a-fresh-parent-frame-computed-in-the-tick). The hierarchy tests pin this end-to-end: `test_child_entity_spawns_at_world_coordinates` and `test_child_entity_dynamic_sync_transforms` cover the plain-parent cases, `test_child_of_moving_parent_holds_world_position` pins the fresh-frame fix itself — a force-free dynamic child of a drifting parent holds its world position to within a millimeter — and the scaled, rotated, and moving-plain variants (`test_child_of_scaled_parent_holds_world_position`, `test_child_of_rotated_static_parent_holds_world_position`, `test_child_of_rotated_moving_parent_holds_world_position`, `test_child_of_moving_plain_parent_holds_world_position`) cover the frame shapes the formula has to survive ([Tier 3 table](Testing-Strategy)).

### Velocity write-back: `bypass_change_detection`

```rust
// Velocity mirroring runs for marked kinematics too (it cannot
// launder intent — it writes the velocity components, not the
// Transform): the stop test reads the drive's decay through it.
if active && (lin_vel.is_some() || ang_vel.is_some()) {
    if let Some((jolt_lin_vel, jolt_ang_vel)) =
        physics_world.get_linear_and_angular_velocity(body.0)
    {
        if let Some(mut velocity) = lin_vel {
            if velocity.0 != jolt_lin_vel {
                velocity.bypass_change_detection().0 = jolt_lin_vel;
            }
        }
        if let Some(mut velocity) = ang_vel {
            if velocity.0 != jolt_ang_vel {
                velocity.bypass_change_detection().0 = jolt_ang_vel;
            }
        }
    }
}
```

After the simulation, the ECS velocity components are overwritten with what the engine actually produced, so your gameplay code reading `LinearVelocity` sees ground truth (a box that hit the floor reports zero, not the launch velocity). Note this block sits *outside* the [transform-mirror guard](#the-transform-mirror-guard-one-writer-per-component) — deliberately: velocity mirroring runs for marked kinematics too, because it cannot launder intent. It writes the velocity components, never the `Transform`, so the drive's target stays pure user input — and the drive's own decay ("stopped editing" ⇒ `target ≡ current` ⇒ velocity → 0) is observable to gameplay code precisely through this mirror. The `active &&` prefix is the [gate from above](#the-is_active-gate-asleep-means-no-velocity-mirroring) doing its second job: a sleeping body has no Jolt-side velocity to mirror — its components were already zeroed — so the getter isn't even called. Both components are filled from one combined getter — core's [`get_linear_and_angular_velocity`](bolt-core-World), which reads both values under a single body-lock acquisition instead of two — guarded by the `lin_vel.is_some() || ang_vel.is_some()` check so bodies with neither component skip the FFI call entirely. The crucial detail is `bypass_change_detection()`:

> `bypass_change_detection()` mutates the component *without* updating its change tick. From Bevy's perspective, nobody touched it.

Why that's load-bearing: if this write fired `Changed<LinearVelocity>`, stage 2 on the *next* tick would read the physics-produced velocity as a "user edit" and echo it straight back into Jolt. The echo is harmless on tick one, but it would permanently mark every moving body as changed, defeating the entire `Changed<>` optimization, and it would make user edits and engine writes indistinguishable. The `if velocity.0 != jolt_lin_vel` guards above avoid even the no-op write when the values already agree.

This is the asymmetry that makes the whole pipeline coherent: **user writes are loud, engine writes are silent.**

---

## 8. The Observers: cleanup without polling

An **observer** is Bevy's event-driven callback: it runs *immediately when the event fires*, not on a schedule. Bolt uses three, all reacting to `Remove<…>` events: cleanup logic that would otherwise need a polling system scanning for orphaned handles every tick.

**The cascade, bottom up:**

```rust
/// Lifecycle observer that removes and destroys Jolt physics bodies when their
/// Bevy entity or [`JoltBody`] component is despawned / removed.
pub fn cleanup_despawned_physics_bodies(
    event: On<Remove<JoltBody>>,
    query: Query<&JoltBody>,
    mut physics_world: ResMut<PhysicsWorld>,
) {
    if let Ok(body) = query.get(event.entity) {
        physics_world.destroy_body(body.0);
        debug!(
            "Successfully cleaned up Jolt body for despawned entity {:?}",
            event.entity
        );
    }
}
```

`On<Remove<JoltBody>>` fires whether the component was removed directly or *implicitly* (including when the whole entity is despawned, because despawning removes all components). This one observer is why [the test suite](Testing-Strategy) can assert "despawn in Bevy ⇒ body destroyed in Jolt" with no leak.

The other two make the `RigidBody`/`Collider` components the *source of truth*:

```rust
/// Observer that removes the JoltBody when RigidBody is removed.
pub fn remove_jolt_body_on_rigidbody_removal(event: On<Remove<RigidBody>>, mut commands: Commands) {
    if let Ok(mut entity) = commands.get_entity(event.entity) {
        entity.try_remove::<(JoltBody, StaticMarker, TransformDriven)>();
    }
}

/// Observer that removes the JoltBody when Collider is removed.
pub fn remove_jolt_body_on_collider_removal(event: On<Remove<Collider>>, mut commands: Commands) {
    if let Ok(mut entity) = commands.get_entity(event.entity) {
        entity.try_remove::<(JoltBody, StaticMarker, TransformDriven)>();
    }
}
```

Removing either component removes `JoltBody` (and cleans up any lingering `StaticMarker` so subsequent type transitions do not inherit stale sync filters, plus any lingering [`TransformDriven`](bolt-bevy-Components) — the ownership marker joins both removal tuples so it can never outlive the body it named, leaving a body-less entity that the [drive](#move_transform_driven_kinematics-the-per-tick-drive) and the mirror skip would each misread), which fires the first observer, which destroys the body in Jolt. A chain of three tiny reactions replaces what would otherwise be three polling systems; and because observers run within command flushes, a despawned entity's physics body is gone before the next `FixedUpdate`, with no window where a destroyed-entity handle could be used.

Both `remove_*` observers use `try_remove` rather than plain `remove` — same semantics, minus one failure mode. They fire *mid-despawn*: the entity still exists while the observer runs, but the removals they queue apply only after `despawn()` has finished and the entity is gone — and Bevy 0.20's `EntityCommands::remove` warns when its command lands on an entity that no longer exists. Plain `remove` here meant two spurious warnings on *every* physics despawn ([#6](https://github.com/ItsPouria/bolt/issues/6)); `try_remove` is silent, and the [`despawn_quiet` suite](Testing-Strategy) pins the zero-warnings contract with log capture. (The spawn path deliberately keeps plain `remove` — there, a warning signals a real bug.)

Why observers instead of a "sync orphaned handles" system? A poller would burn iterations every tick and, worse, would leave bodies alive for up to a tick after their entity vanished, during which their handles could still be addressed. Event-driven cleanup closes that window completely. What breaks without the observers: every `despawn()` leaks a C++ body until the world is dropped. That is the exact scenario `test_despawn_cleans_up_physics_body` (whose failure message is literally "MEMORY LEAK!") exists to prevent.

---

## Where to next

- [Testing Strategy](Testing-Strategy): the end-to-end tests that pin this pipeline.
- [Physics Concepts](Physics-Concepts): fixed timestep, sleeping bodies, what `step` actually does.
- [Coordinate Systems](Coordinate-Systems-and-Hierarchies): the full math behind the child-entity branch.
