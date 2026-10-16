# Systems & the FixedUpdate Pipeline: `bolt-bevy/src/systems.rs`

Every behavior Bolt exhibits each tick lives in this one file: five ordered stages, six systems, three lifecycle observers. This page walks the file in order, then assembles the whole tick into a diagram. The prerequisite for reading it is one Bevy concept:

**Change detection.** Every component and resource in Bevy tracks when it was last mutated. A query filter like `Changed<T>` matches only entities whose `T` was written since that system last ran. For velocities (`LinearVelocity`/`AngularVelocity`), physics-driven writes are *hidden* from change detection via `bypass_change_detection()`, so anything that fires `Changed<LinearVelocity>` is, by construction, a user edit. For `Transform`, `sync_transforms` intentionally marks moving bodies as changed so Bevy's transform propagation and renderer see the motion, and `apply_user_transforms` then checks a divergence threshold against Jolt's authoritative pose to distinguish genuine user teleports from normal simulation output.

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
            Option<&LinearVelocity>,
            Option<&AngularVelocity>,
            Option<&LinearDamping>,
            Option<&AngularDamping>,
            Option<&crate::components::ContinuousCollision>,
        ),
        (Or<(Added<RigidBody>, Added<Collider>)>, Without<JoltBody>),
    >,
    transform_helper: bevy::transform::helper::TransformHelper,
    mut physics_world: ResMut<PhysicsWorld>,
) {
```

**The filter is the interesting part.** `Or<(Added<RigidBody>, Added<Collider>)>, Without<JoltBody>` means: entities that *just got* their physics components and don't have a body yet. `Added<T>` fires only on the first tick after insertion, so this system is free on every tick where nothing spawned. `Without<JoltBody>` prevents double-spawning (and, combined with the flush barrier below, makes the insert visible before the next run).

**World-space coordinates through the hierarchy.** A child entity's `Transform` is local; physics needs world space. The system uses Bevy's `TransformHelper` to compute the full global transform on demand:

```rust
let global = transform_helper
    .compute_global_transform(entity)
    .unwrap_or(GlobalTransform::IDENTITY);
let (scale, rotation, position) = global.to_scale_rotation_translation();
```

Note the **scale** in the destructure: this is the global scale (parents included) that [`Collider::to_spec`](bolt-bevy-Components) will bake into the shape. Then the optional components are deref'd into plain values — velocities defaulting to `Vec3::ZERO`, the damping components to `0.05` (their Jolt-faithful `Default`; `#[require]` normally guarantees presence, the fallback just mirrors it) — and the request is assembled:

```rust
let lin_vel = linear_velocity.map(|v| **v).unwrap_or(Vec3::ZERO);
let ang_vel = angular_velocity.map(|v| **v).unwrap_or(Vec3::ZERO);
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

**Success and failure paths:**

```rust
if let Some(id) = body_id {
    let mut entity_cmds = commands.entity(entity);
    entity_cmds.insert(JoltBody(id));
    if *rigidbody == RigidBody::Static {
        entity_cmds.insert(StaticMarker);
    } else {
        entity_cmds.remove::<StaticMarker>();
    }
} else {
    error!("Failed to spawn physics body for entity {:?}", entity);
    commands
        .entity(entity)
        .remove::<RigidBody>()
        .remove::<Collider>();
}
```

On success: `JoltBody` inserted (the entity↔body link), plus [`StaticMarker`](bolt-bevy-Components) for statics (or stripped unconditionally for dynamic/kinematic bodies so entities transitioning away from `Static` never retain a stale marker). On failure (invalid damping, invalid collider dims, non-finite/unnormalized pose or velocity, world at capacity), log, then *strip the physics components*. A `RigidBody`/`Collider` pair that silently has no body behind it would be confusing at best, and removing them also resets the lifecycle: if user code re-adds the components later, `Added` fires again and the spawn is deliberately retried. There's a unit test (`test_spawn_physics_bodies_failure`) pinning that a negative-extents entity ends up with no `JoltBody`.

**The flush barrier.** The `JoltBody` insertions are queued `Commands`; they don't exist yet. The [plugin](bolt-bevy-Wrapper-and-Plugin) schedules Bevy's built-in `ApplyDeferred` system immediately after `PhysicsSet::Spawn`:

```rust
// Flush spawn commands immediately so JoltBody is queryable in the same tick
ApplyDeferred
    .after(crate::systems::PhysicsSet::Spawn)
    .before(crate::systems::PhysicsSet::ApplyVelocities),
```

Without that barrier, stage 2 (`apply_velocities`, which queries `&JoltBody`) wouldn't see the new components until Bevy's next automatic sync point; a brand-new kinematic platform's initial velocity would silently vanish for a tick. What breaks without it: first-tick velocity, and the `Without<JoltBody>` dedupe guarantee (query filters are only re-evaluated across sync points).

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

This is *the* supported way to move kinematic bodies (the [kinematic_elevator example](https://github.com/ItsPouria/bolt/blob/main/bolt-examples/src/bin/kinematic_elevator.rs) is nothing but a system that writes `LinearVelocity`).

### `apply_user_transforms`: teleporting by moving the `Transform`

Also in `ApplyVelocities`, explicitly `.after(apply_velocities)`:

```rust
pub fn apply_user_transforms(
    mut physics_world: ResMut<PhysicsWorld>,
    query: Query<(Entity, &JoltBody, &Transform, Option<&GlobalTransform>), Changed<Transform>>,
    transform_helper: bevy::transform::helper::TransformHelper,
) {
```

Runs over entities whose local `Transform` changed. Unlike velocity components, `sync_transforms` (stage 5) *intentionally mutates* `Transform` without bypassing change detection—because Bevy's transform propagation and renderer require `Changed<Transform>` to know that dynamic meshes moved. Consequently, every moving physical entity will fire `Changed<Transform>` on the following frame.

To distinguish legitimate user teleports from normal physics motion, this system **verifies divergence against Jolt's authoritative state**:

```rust
if let Some((world_pos, world_rot)) = physics_world.get_transform(body.0) {
    // If the ECS transform diverges from Jolt's authoritative state by a margin,
    // the user must have modified it manually.
    if world_pos.distance_squared(pos) > 1e-4 || (1.0 - world_rot.dot(rot).abs()) > 1e-4 {
        physics_world.set_position_and_rotation(body.0, pos, rot);
    }
}
```

Only if ECS and Jolt genuinely disagree beyond the divergence threshold does it call `set_position_and_rotation`, core's teleport, which also wakes the sleeping body. For child entities with local transform modifications, their world transform is resolved via `TransformHelper` before checking divergence against Jolt. (Note: in Bevy ECS, moving a *parent* modifies `parent.Transform` without triggering `Changed<Transform>` on children; hierarchy teleports are initiated by transforming the physical entity itself).

Note the threshold: `1e-4` squared-distance on position and `1e-4` on the rotation dot product. This is a deliberate *coarser* epsilon than `sync_transforms` uses (next section); this system's job is catching real user edits, not fighting float noise.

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

The largest system. Its query:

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

`Without<StaticMarker>`: statics are excluded *architecturally* (see the [marker's rationale](bolt-bevy-Components)). Everything else gets its transform (and velocities) rewritten from the simulation every tick.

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

The deadband skips writes for bodies that moved a fraction of a millimeter: sleeping/stacked bodies would otherwise generate dirty writes every tick, which matters both for performance and because a `Changed<Transform>` would trip [`apply_user_transforms`](#3-stage-2-apply_velocities-user-edits-flow-down) into pointless divergence checks.

### Children: the inverse-affine trick

For entities with a parent, writing Jolt's *world* coordinates into a *local* `Transform` would double-transform them (the full math is in [Coordinate Systems](Coordinate-Systems-and-Hierarchies)). The code builds the world affine, multiplies by the inverse of the parent's global affine, and decomposes:

```rust
if let Some(parent_global) = child_of.and_then(|c| parents.get(c.parent()).ok()) {
    let world_affine = Affine3A::from_rotation_translation(world_rot, world_pos);
    let local_affine = parent_global.affine().inverse() * world_affine;
    let (_, local_rotation, local_translation) =
        local_affine.to_scale_rotation_translation();
    // …epsilon-checked write of local_rotation/local_translation…
}
```

The scale component is discarded (`_`): physics shapes had scale [baked in at spawn](bolt-bevy-Components), and re-deriving a local scale here would fight with the way Bevy propagates it. That page's two hierarchy tests (`test_child_entity_spawns_at_world_coordinates`, `test_child_entity_dynamic_sync_transforms`) pin this behavior end-to-end.

### Velocity write-back: `bypass_change_detection`

```rust
if let Some(mut velocity) = lin_vel {
    if let Some(jolt_vel) = physics_world.get_linear_velocity(body.0) {
        if velocity.0 != jolt_vel {
            velocity.bypass_change_detection().0 = jolt_vel;
        }
    }
}
```

After the simulation, the ECS velocity components are overwritten with what the engine actually produced, so your gameplay code reading `LinearVelocity` sees ground truth (a box that hit the floor reports zero, not the launch velocity). The crucial detail is `bypass_change_detection()`:

> `bypass_change_detection()` mutates the component *without* updating its change tick. From Bevy's perspective, nobody touched it.

Why that's load-bearing: if this write fired `Changed<LinearVelocity>`, stage 2 on the *next* tick would read the physics-produced velocity as a "user edit" and echo it straight back into Jolt. The echo is harmless on tick one, but it would permanently mark every moving body as changed, defeating the entire `Changed<>` optimization, and it would make user edits and engine writes indistinguishable. The `if velocity.0 != jolt_vel` guard above it avoids even the no-op write when the values already agree.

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
        entity.remove::<(JoltBody, StaticMarker)>();
    }
}

pub fn remove_jolt_body_on_collider_removal(event: On<Remove<Collider>>, mut commands: Commands) {
    if let Ok(mut entity) = commands.get_entity(event.entity) {
        entity.remove::<(JoltBody, StaticMarker)>();
    }
}
```

Removing either component removes `JoltBody` (and cleans up any lingering `StaticMarker` so subsequent type transitions do not inherit stale sync filters), which fires the first observer, which destroys the body in Jolt. A chain of three tiny reactions replaces what would otherwise be three polling systems; and because observers run within command flushes, a despawned entity's physics body is gone before the next `FixedUpdate`, with no window where a destroyed-entity handle could be used.

Why observers instead of a "sync orphaned handles" system? A poller would burn iterations every tick and, worse, would leave bodies alive for up to a tick after their entity vanished, during which their handles could still be addressed. Event-driven cleanup closes that window completely. What breaks without the observers: every `despawn()` leaks a C++ body until the world is dropped. That is the exact scenario `test_despawn_cleans_up_physics_body` (whose failure message is literally "MEMORY LEAK!") exists to prevent.

---

## Where to next

- [Testing Strategy](Testing-Strategy): the end-to-end tests that pin this pipeline.
- [Physics Concepts](Physics-Concepts): fixed timestep, sleeping bodies, what `step` actually does.
- [Coordinate Systems](Coordinate-Systems-and-Hierarchies): the full math behind the child-entity branch.
