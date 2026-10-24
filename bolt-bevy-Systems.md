# Systems & the FixedUpdate Pipeline: `bolt-bevy/src/systems.rs`

Every behavior Bolt exhibits each tick lives in this one file: five ordered stages, six systems, three lifecycle observers. This page walks the file in order, then assembles the whole tick into a diagram. The prerequisite for reading it is one Bevy concept:

**Change detection.** Every component and resource in Bevy tracks when it was last mutated. A query filter like `Changed<T>` matches only entities whose `T` was written since that system last ran. For velocities (`LinearVelocity`/`AngularVelocity`), physics-driven writes are *hidden* from change detection via `bypass_change_detection()`, so anything that fires `Changed<LinearVelocity>` is, by construction, a user edit. For `Transform`, `sync_transforms` intentionally marks moving bodies as changed so Bevy's transform propagation and renderer see the motion — so `apply_user_transforms` can't use the same trick. Instead it compares each change's tick against the [`LastPhysicsSyncTick`](#6-stage-5-sync_transforms-results-flow-back-up) resource: a `Changed<Transform>` written by `sync_transforms` itself carries that system's exact run tick and is skipped, leaving a tight divergence threshold as the residual float-noise filter for whatever survives.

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
├─ 3. ApplyGravity     apply_gravity            (only when Gravity changed)
├─ 4. Step             step_physics             (the only place time advances)
└─ 5. SyncTransforms   sync_transforms          (Jolt → ECS writeback)

observers (event-driven, not scheduled):
   Remove<JoltBody>   → destroy the Jolt body
   Remove<RigidBody>  → remove JoltBody (which cascades to the row above)
   Remove<Collider>   → remove JoltBody (same cascade)
```

The reading order to keep in mind: **downstream first** (user intent flows ECS → Jolt in stages 1–3), **then time advances** (stage 4), **then results flow back up** (stage 5). Cleanup is event-driven, off the critical path.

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
            Option<&crate::components::ContinuousCollision>,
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
            "Failed to spawn physics body for entity {:?}; removing RigidBody and Collider",
            entity
        );
        commands
            .entity(entity)
            .remove::<(RigidBody, Collider, JoltBody, StaticMarker)>();
    }
}
```

The `Some` arm is success: the new `JoltBody` is inserted (the entity↔body link), plus [`StaticMarker`](bolt-bevy-Components) for statics (or stripped unconditionally for dynamic/kinematic bodies so entities transitioning away from `Static` never retain a stale marker) — and only *then* is the old body destroyed, so on the Jolt side the entity is never without a live body: the replacement exists before the predecessor dies. (The ECS component swap itself lands at the [`ApplyDeferred`](Glossary) barrier below, so within the tick the entity's old `JoltBody` briefly points at the destroyed handle — harmless, since every world API rejects stale handles and the flush is the next thing that runs.)

The first `None` arm is a **failed respawn** (invalid damping, invalid collider dims, non-finite/unnormalized pose or velocity, world at capacity — whatever made the wrapper's `spawn_body` return `None` for an entity that already had a body). Nothing is torn down: the last-known-good `JoltBody` keeps simulating, a `warn!` records the rejection, and because the offending `RigidBody`/`Collider` component is still there unmodified, fixing it later fires `Changed` again and the respawn is retried. [`test_failed_respawn_keeps_previous_body_simulating`](Testing-Strategy) pins exactly this: mutate a `Collider` to negative extents, assert the original handle survives and keeps falling, then fix the collider and assert a fresh handle appears.

The bare `None` arm is a **failed fresh spawn**. Keeping a `RigidBody`/`Collider` pair with no body behind it would be confusing at best, so the physics components (`RigidBody`, `Collider`, `JoltBody`, `StaticMarker`) are stripped, with a `warn!` logging the failure. Removing them also resets the lifecycle: if user code re-adds the components later, `Changed` fires again and the spawn is deliberately retried. There's a unit test (`test_spawn_physics_bodies_failure`) pinning that a negative-extents entity ends up with no `JoltBody`.

The velocity-continuous respawn has its own end-to-end test: [`test_collider_mutation_preserves_jolt_velocity_without_velocity_components`](Testing-Strategy) drops a body with *no* `LinearVelocity` component (Jolt is the only place its velocity lives), mutates the `Collider` mid-fall, and asserts the body keeps falling — a respawn that lost the Jolt-side velocity would freeze it in mid-air.

**The flush barrier.** The `JoltBody` insertions are queued `Commands`; they don't exist yet. The [plugin](bolt-bevy-Wrapper-and-Plugin) schedules Bevy's built-in `ApplyDeferred` system immediately after `PhysicsSet::Spawn`:

```rust
// Flush spawn commands immediately so JoltBody is queryable in the same tick
ApplyDeferred
    .after(crate::systems::PhysicsSet::Spawn)
    .before(crate::systems::PhysicsSet::ApplyVelocities),
```

Without that barrier, stage 2 (`apply_velocities`, which queries `&JoltBody`) wouldn't see the new components until Bevy's next automatic sync point; a brand-new kinematic platform's initial velocity would silently vanish for a tick.

---

## 3. Stage 2: `apply_velocities` (user edits flow down)

```rust
pub fn apply_velocities(
    mut physics_world: ResMut<PhysicsWorld>,
    query: Query<
        (&JoltBody, Option<&LinearVelocity>, Option<&AngularVelocity>),
        (
            Or<(Changed<LinearVelocity>, Changed<AngularVelocity>)>,
            Without<StaticMarker>,
        ),
    >,
) {
    for (body, lin_vel, ang_vel) in query.iter() {
        if let Some(vel) = lin_vel {
            physics_world.set_linear_velocity(body.0, **vel);
        }
        if let Some(vel) = ang_vel {
            physics_world.set_angular_velocity(body.0, **vel);
        }
    }
}
```

The canonical change-detection system: it only iterates dynamic/kinematic entities (`Without<StaticMarker>`) whose velocity components were *modified by user code this tick*. Remember why that works: stage 5 (`sync_transforms`) writes physics-produced velocities back with `bypass_change_detection()`, so those writes never fire `Changed` here. Anything this system sees is a genuine user edit: a kinematic platform's script, an impulse, a gameplay teleport-with-velocity.

This is *the* supported way to move kinematic bodies (the [kinematic_elevator example](https://github.com/ItsPouria/bolt/blob/master/bolt-examples/src/bin/kinematic_elevator.rs) is nothing but a system that writes `LinearVelocity`).

### `apply_user_transforms`: teleporting by moving the `Transform`

Also in `ApplyVelocities`, explicitly `.after(apply_velocities)`:

```rust
pub fn apply_user_transforms(
    mut physics_world: ResMut<PhysicsWorld>,
    query: Query<(Entity, &JoltBody, Ref<Transform>, Option<&ChildOf>), Changed<Transform>>,
    transform_helper: TransformHelper,
    last_sync_tick: Option<Res<LastPhysicsSyncTick>>,
) {
```

Runs over entities whose local `Transform` changed. Two signature details matter. The fetch takes `Ref<Transform>` instead of `&Transform` because the system needs `transform.last_changed()` — the exact tick this particular change happened on. And it takes `Option<&ChildOf>` rather than an `Option<&GlobalTransform>`: for root entities (`child_of.is_none()`), `(transform.translation, transform.rotation)` is read directly without invoking `TransformHelper`; only child entities (`child_of.is_some()`) compute their global transform through the hierarchy, falling back to the local values if the helper can't resolve the chain. Unlike velocity components, `sync_transforms` (stage 5) *intentionally mutates* `Transform` without bypassing change detection—because Bevy's transform propagation and renderer require `Changed<Transform>` to know that dynamic meshes moved. Consequently, every moving physical entity will fire `Changed<Transform>` on the following frame.

### `LastPhysicsSyncTick`: skipping engine writes by tick

To distinguish legitimate user teleports from normal physics motion, the system first checks *who* made the change:

```rust
let sync_tick = last_sync_tick.and_then(|t| t.0);
for (entity, body, transform, child_of) in query.iter() {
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

### The divergence threshold, now noise-tight

This tick check replaced an earlier design where a divergence threshold alone had to classify every `Changed<Transform>` — coarse enough to absorb float noise on engine writes, which meant genuine small user edits below the threshold were silently ignored. With the tick doing the discrimination, the threshold is free to tighten:

```rust
if let Some((world_pos, world_rot)) = physics_world.get_transform(body.0)
    && (world_pos.distance_squared(pos) > 1e-6 || (1.0 - world_rot.dot(rot).abs()) > 1e-5)
{
    physics_world.set_position_and_rotation(body.0, pos, rot);
}
```

Only if ECS and Jolt genuinely disagree does it call `set_position_and_rotation`, core's teleport, which also wakes the sleeping body. The threshold — `1e-6` squared-distance on position, `1e-5` on the rotation dot product — now matches `sync_transforms`' write-back deadband exactly; its job is absorbing float noise, not classifying writes. The tightening is observable: the old `1e-4` squared-distance floor ignored any nudge smaller than a centimeter, and the unit test `test_apply_user_transforms_small_nudge_after_sync` (in this file's test module) now nudges an entity by **5 mm** after a `sync_transforms` run and asserts the teleport lands in Jolt. For child entities with local transform modifications, their world transform is resolved via `TransformHelper` before checking divergence against Jolt. (Note: in Bevy ECS, moving a *parent* modifies `parent.Transform` without triggering `Changed<Transform>` on children; hierarchy teleports are initiated by transforming the physical entity itself).

**Known limitation:** for a child whose ancestor chain contains a *moving physics body*, that `TransformHelper` resolution reads `GlobalTransform` state one propagation behind inside `FixedUpdate`, so each user edit can teleport the body to a pose one tick stale relative to the ancestor's true Jolt frame. The error is bounded per edit and does not compound — the next sync re-expresses the local against the fresh frame — but it is real. The fix plan reuses `compute_world_affine` on the *parent* (calling it on the entity itself would return its Jolt pose and discard the user's edit); it's tracked in [#11](https://github.com/ItsPouria/bolt/issues/11).

---

## 4. Stage 3: `apply_gravity`

```rust
pub fn apply_gravity(mut world: ResMut<PhysicsWorld>, gravity: Res<Gravity>) {
    if gravity.is_changed() {
        world.set_gravity(gravity.0);
    }
}
```

Covered in [Wrapper & Plugin](bolt-bevy-Wrapper-and-Plugin): one `Res` change-check, one FFI call, only when `Gravity` was actually modified. Stages 2 and 3 exist *because* `step_physics` (stage 4) is the point of no return: user intent must land in Jolt before time advances.

---

## 5. Stage 4: `step_physics`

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

## 6. Stage 5: `sync_transforms` (results flow back up)

The largest system. Its main query:

```rust
mut query: Query<
    (
        &mut Transform,
        Option<&ChildOf>,
        &JoltBody,
        Option<&mut LinearVelocity>,
        Option<&mut AngularVelocity>,
    ),
    (With<RigidBody>, Without<StaticMarker>),
>,
```

`Without<StaticMarker>`: statics are excluded *architecturally* (see the [marker's rationale](bolt-bevy-Components)). Everything else gets its transform rewritten from the simulation every tick; only *velocity mirroring* is gated on the body being active, below.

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

### The write-back with a deadband

```rust
const POS_EPSILON_SQ: f32 = 1e-6;
const ROT_EPSILON: f32 = 1e-5;
```

For root entities (no parent), Jolt's world-space position goes straight into `Transform`, but only if it differs by more than the epsilon:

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
- **A plain (non-physics) parent** composes its local `Transform` up the ancestor chain (again stopping at the first physics body or the root), through the `plain_hierarchy` query introduced [above](#6-stage-5-sync_transforms-results-flow-back-up).

That query's `Without<RigidBody>` filter is the whole trick. A system holding `&mut Transform` cannot also read `Transform` through another query — Bevy rejects the conflicting access — and the obvious tool, `TransformHelper`, panics at runtime with error B0001 here for exactly that reason: internally it queries `&Transform` on every entity in the world. The old stale-component read wasn't carelessness; `GlobalTransform` was the *only* conflict-free frame a single-pass `Transform` writer could get. Filtering the helper query `Without<RigidBody>` makes its reads disjoint from the mutation by construction — physics entities are exactly the entities it skips — so a fresh frame needs no `ParamSet` and no system split.

Note what the decomposition reads — `let (_, local_rotation, local_translation)`: the *child's own* scale component is discarded. Sync writes only translation and rotation; the child's local scale stays whatever the user set (and physics shapes had scale [baked in at spawn](bolt-bevy-Components) anyway). The *parent's* scale is a different story — that one rides in the frame itself, via the `body_globals` read [above](#children-a-fresh-parent-frame-computed-in-the-tick). The hierarchy tests pin this end-to-end: `test_child_entity_spawns_at_world_coordinates` and `test_child_entity_dynamic_sync_transforms` cover the plain-parent cases, `test_child_of_moving_parent_holds_world_position` pins the fresh-frame fix itself — a force-free dynamic child of a drifting parent holds its world position to within a millimeter — and the scaled, rotated, and moving-plain variants (`test_child_of_scaled_parent_holds_world_position`, `test_child_of_rotated_static_parent_holds_world_position`, `test_child_of_rotated_moving_parent_holds_world_position`, `test_child_of_moving_plain_parent_holds_world_position`) cover the frame shapes the formula has to survive ([Tier 3 table](Testing-Strategy)).

### Velocity write-back: `bypass_change_detection`

```rust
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

After the simulation, the ECS velocity components are overwritten with what the engine actually produced, so your gameplay code reading `LinearVelocity` sees ground truth (a box that hit the floor reports zero, not the launch velocity). The `active &&` prefix is the [gate from above](#the-is_active-gate-asleep-means-no-velocity-mirroring) doing its second job: a sleeping body has no Jolt-side velocity to mirror — its components were already zeroed — so the getter isn't even called. Both components are filled from one combined getter — core's [`get_linear_and_angular_velocity`](bolt-core-World), which reads both values under a single body-lock acquisition instead of two — guarded by the `lin_vel.is_some() || ang_vel.is_some()` check so bodies with neither component skip the FFI call entirely. The crucial detail is `bypass_change_detection()`:

> `bypass_change_detection()` mutates the component *without* updating its change tick. From Bevy's perspective, nobody touched it.

Why that's load-bearing: if this write fired `Changed<LinearVelocity>`, stage 2 on the *next* tick would read the physics-produced velocity as a "user edit" and echo it straight back into Jolt. The echo is harmless on tick one, but it would permanently mark every moving body as changed, defeating the entire `Changed<>` optimization, and it would make user edits and engine writes indistinguishable. The `if velocity.0 != jolt_lin_vel` guards above avoid even the no-op write when the values already agree.

This is the asymmetry that makes the whole pipeline coherent: **user writes are loud, engine writes are silent.**

---

## 7. The Observers: cleanup without polling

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
pub fn remove_jolt_body_on_rigidbody_removal(event: On<Remove<RigidBody>>, mut commands: Commands) {
    if let Ok(mut entity) = commands.get_entity(event.entity) {
        entity.try_remove::<(JoltBody, StaticMarker)>();
    }
}

pub fn remove_jolt_body_on_collider_removal(event: On<Remove<Collider>>, mut commands: Commands) {
    if let Ok(mut entity) = commands.get_entity(event.entity) {
        entity.try_remove::<(JoltBody, StaticMarker)>();
    }
}
```

Removing either component removes `JoltBody` (and cleans up any lingering `StaticMarker` so subsequent type transitions do not inherit stale sync filters), which fires the first observer, which destroys the body in Jolt. A chain of three tiny reactions replaces what would otherwise be three polling systems; and because observers run within command flushes, a despawned entity's physics body is gone before the next `FixedUpdate`, with no window where a destroyed-entity handle could be used.

Both `remove_*` observers use `try_remove` rather than plain `remove` — same semantics, minus one failure mode. They fire *mid-despawn*: the entity still exists while the observer runs, but the removals they queue apply only after `despawn()` has finished and the entity is gone — and Bevy 0.20's `EntityCommands::remove` warns when its command lands on an entity that no longer exists. Plain `remove` here meant two spurious warnings on *every* physics despawn ([#6](https://github.com/ItsPouria/bolt/issues/6)); `try_remove` is silent, and the [`despawn_quiet` suite](Testing-Strategy) pins the zero-warnings contract with log capture. (The spawn path deliberately keeps plain `remove` — there, a warning signals a real bug.)

Why observers instead of a "sync orphaned handles" system? A poller would burn iterations every tick and, worse, would leave bodies alive for up to a tick after their entity vanished, during which their handles could still be addressed. Event-driven cleanup closes that window completely. What breaks without the observers: every `despawn()` leaks a C++ body until the world is dropped. That is the exact scenario `test_despawn_cleans_up_physics_body` (whose failure message is literally "MEMORY LEAK!") exists to prevent.

---

## Where to next

- [Testing Strategy](Testing-Strategy): the end-to-end tests that pin this pipeline.
- [Physics Concepts](Physics-Concepts): fixed timestep, sleeping bodies, what `step` actually does.
- [Coordinate Systems](Coordinate-Systems-and-Hierarchies): the full math behind the child-entity branch.
