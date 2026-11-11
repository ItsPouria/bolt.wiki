# Coordinate Systems, Affine Transforms & Hierarchies

This document explains how **Bolt** bridges the gap between **Bevy's hierarchical scene graph** and **Jolt Physics' flat, world-space simulation**.

---

## ☕ 1. The Simple Explanation: The Coffee Cup on a Train

To understand why this is important, consider a real-world analogy:

Imagine you place a **coffee cup** on a table inside a **moving train**:

```
[Game World Origin (0, 0, 0)]
       │
       ▼
   [Train] ────────► World Position: (1000m, 0, 500m), Heading: East
       │
       ▼ (Child Of)
  [Coffee Cup] ────► Local Position: (0m, 1m, 0m) relative to the train table
```

### The Conflict Between Game Engines and Physics Engines:
* **Bevy ECS (Hierarchical)**: Bevy thinks in hierarchies. The cup is a **child** of the train. The cup's `Transform` is **local**: *"1 meter above the train floor"*. Bevy computes the cup's final world position by combining the train's motion with the cup's local offset.
* **Jolt Physics (World Space)**: Jolt has no concept of parent entities or trains. It simulates the cup directly in the **absolute world coordinate system**: *"The cup is at `(1000m, 1m, 500m)`"*.

### What is an "Affine Transformation" (`Affine3A`)?
In 3D math, to place any object in space, you need three pieces of information:
1. **Translation**: Where is it? ($X, Y, Z$)
2. **Rotation**: Which way is it facing? (Quaternion)
3. **Scale**: How big is it? ($S_x, S_y, S_z$)

An **Affine Transformation** (represented in Bevy by `Affine3A`) is a compact mathematical matrix that packages **Translation + Rotation + Scale into a single object**. 

The word *affine* means it preserves straight lines and parallel relationships under transformation (moving, rotating, scaling).

### What is `world_affine`?
`world_affine` simply means: **The object's complete 3D position and orientation in the entire game universe, represented as a single transformation matrix.**

### The "Double-Transformation" Bug:
If Jolt simulates the cup and says: *"The cup is at world position `(1000m, 1m, 500m)`"*, and we blindly copy that into the cup's local `Transform`, Bevy's next frame will calculate:

$$\text{Final Position} = \text{Train Position} + \text{Cup World Position} = 1000\text{m} + 1000\text{m} = 2000\text{m}$$

The cup shoots forward at double the speed of the train!

### The Solution (Matrix Inversion):
To find what the cup's local position inside the train should be, we "subtract" the train's movement using the **inverse** of the train's matrix:

$$\text{Cup Local Transform} = (\text{Train World Affine})^{-1} \times \text{Cup World Affine}$$

This single matrix multiplication automatically un-rotates and un-translates the train's motion, placing the cup right back onto the table!

---

## 📐 2. Mathematical Deep Dive

### Forward Kinematics (Parent $\rightarrow$ Child)
In Bevy, global transforms are computed down the hierarchy using matrix multiplication:

$$\mathbf{M}_{\text{child}}^{\text{world}} = \mathbf{M}_{\text{parent}}^{\text{world}} \times \mathbf{M}_{\text{child}}^{\text{local}}$$

Where:
- $\mathbf{M}_{\text{child}}^{\text{local}}$ is the entity's `Transform`.
- $\mathbf{M}_{\text{parent}}^{\text{world}}$ is the parent's `GlobalTransform`.
- $\mathbf{M}_{\text{child}}^{\text{world}}$ is the resulting world matrix computed during Bevy's transform propagation schedule.

### Inverse Kinematics (Physics $\rightarrow$ Local ECS)
Jolt's simulation produces $\mathbf{M}_{\text{child}}^{\text{world}}$ on every physics step. To find the $\mathbf{M}_{\text{child}}^{\text{local}}$ to store in Bevy's ECS:

Multiply both sides by $(\mathbf{M}_{\text{parent}}^{\text{world}})^{-1}$:

$$(\mathbf{M}_{\text{parent}}^{\text{world}})^{-1} \times \mathbf{M}_{\text{child}}^{\text{world}} = (\mathbf{M}_{\text{parent}}^{\text{world}})^{-1} \times \mathbf{M}_{\text{parent}}^{\text{world}} \times \mathbf{M}_{\text{child}}^{\text{local}}$$

Since $\mathbf{A}^{-1} \times \mathbf{A} = \mathbf{I}$ (the identity matrix):

$$\mathbf{M}_{\text{child}}^{\text{local}} = (\mathbf{M}_{\text{parent}}^{\text{world}})^{-1} \times \mathbf{M}_{\text{child}}^{\text{world}}$$

---

## 🛠️ 3. How Bolt Implements This

Bolt implements two-way coordinate translation in `bolt-bevy/src/systems.rs`:

> **Note (0.2.0):** the code below reflects the current API. Bodies are addressed by opaque `BodyHandle`s (wrapped in the `JoltBody` component), collider scale is baked into the shape at spawn from the entity's *global* transform, and the physics world is a thin Bevy resource delegating to `bolt-core`. The math hasn't changed; only the plumbing around it.

### Phase 1: Spawning Physics Bodies in World Space
When an entity with a `RigidBody` or `Collider` is spawned — or an existing one's is mutated (which respawns the body) — Bolt computes its true world-space transform on demand with Bevy's `TransformHelper` (so children inherit their parents' positioning), bakes the global scale into the collider, and spawns the body:

```rust
// bolt-bevy/src/systems.rs
#[allow(clippy::type_complexity)]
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
    for (
        entity,
        rigidbody,
        collider,
        existing_body,
        linear_velocity,
        angular_velocity,
        linear_damping,
        angular_damping,
        ccd,
    ) in query.iter()
    {
        // Capture the Jolt-side velocity before any teardown so a respawn
        // stays velocity-continuous even when the entity carries no
        // `LinearVelocity`/`AngularVelocity` components.
        let (fallback_lin_vel, fallback_ang_vel) = existing_body
            .and_then(|old| physics_world.get_linear_and_angular_velocity(old.0))
            .unwrap_or((Vec3::ZERO, Vec3::ZERO));

        let global = transform_helper
            .compute_global_transform(entity)
            .unwrap_or(GlobalTransform::IDENTITY);
        let (scale, rotation, position) = global.to_scale_rotation_translation();

        let lin_vel = linear_velocity.map(|v| **v).unwrap_or(fallback_lin_vel);
        let ang_vel = angular_velocity.map(|v| **v).unwrap_or(fallback_ang_vel);
        // `#[require]` guarantees presence on spawned bodies; the fallback
        // mirrors the components' Jolt-faithful default of 0.05.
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
    }
}
```

The world-space `position`/`rotation` go straight into the [`BodySpawnRequest`](bolt-bevy-Wrapper-and-Plugin) that wraps the core's [`BodySpawn`](bolt-core-World) parameter object; the global `scale` is multiplied into the collider dimensions by `Collider::to_spec`. `bolt-core` never sees a transform, only final baked geometry.

**When does that world pose lock in?** At spawn-processing time. The system captures the world transform exactly as the hierarchy stands when it first processes the entity — so user code scheduled *before* `PhysicsSet::Spawn` that moves a parent on that very first tick bakes the already-moved frame into the child's authoritative pose. Physics then holds that pose and the ECS tracks it exactly, forever: a one-tick-earlier *initial condition*, not lag or drift — nothing teleports later. To pin a child at its authored world coordinates, let the spawn happen before the moving script attaches (Bolt's own [plain-parent test](Testing-Strategy) warms the simulation up 200 ms first, since a manual test clock's first update can run zero fixed ticks).

---

### Phase 2: Synchronizing Transforms Back to Bevy (`sync_transforms`)
After Jolt advances time during `FixedUpdate`, Bolt writes Jolt's results back to Bevy. The hierarchy branch below is the inverse-affine trick — with the parent's world affine computed *fresh inside the tick* rather than read from the parent's `GlobalTransform` (one propagation behind in `FixedUpdate`; [the full story](bolt-bevy-Systems)). The rest of the system stamps its run tick into `LastPhysicsSyncTick` (so engine writes are recognizable downstream), zeroes sleeping bodies' velocities while *continuing* their transform sync (a sleeping body's own pose is fixed, but its parent's frame may be moving), epsilon-guards every write (to avoid dirtying unchanged bodies), and syncs velocities with change detection bypassed:

```rust
// bolt-bevy/src/systems.rs
#[allow(clippy::type_complexity)]
#[allow(clippy::collapsible_if)]
pub fn sync_transforms(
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
    // Parents that are physics bodies: their world pose comes from Jolt
    // directly — fresher than any ECS read, and it touches no `Transform`,
    // so it cannot conflict with the `&mut Transform` above.
    parent_bodies: Query<&JoltBody, With<RigidBody>>,
    // Physics bodies' ECS scale (Jolt never sees it; spawn bakes it into
    // colliders). GlobalTransform is untouched by every other param, so
    // this read cannot conflict — it exists to keep scaled parents' frames
    // invertible, matching what propagation will compose with later.
    body_globals: Query<&GlobalTransform, With<RigidBody>>,
    // Non-physics ancestors only. `Without<RigidBody>` keeps this query's
    // `&Transform` reads disjoint from the `&mut Transform` above by
    // construction — a fresh parent frame without a B0001 borrow conflict
    // and without a `ParamSet`.
    plain_hierarchy: Query<(Option<&ChildOf>, &Transform), Without<RigidBody>>,
    physics_world: Res<PhysicsWorld>,
    last_sync_tick: Option<ResMut<LastPhysicsSyncTick>>,
    system_change_tick: bevy::ecs::system::SystemChangeTick,
) {
    if let Some(mut sync_tick) = last_sync_tick {
        sync_tick.0 = Some(system_change_tick.this_run());
    }

    for (mut transform, child_of, body, rigidbody, mut lin_vel, mut ang_vel, transform_driven) in
        query.iter_mut()
    {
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

                if transform.translation.distance_squared(local_translation) > POS_EPSILON_SQ
                    || (1.0 - transform.rotation.dot(local_rotation).abs()) > ROT_EPSILON
                {
                    transform.translation = local_translation;
                    transform.rotation = local_rotation;
                }
            } else {
                if transform.translation.distance_squared(world_pos) > POS_EPSILON_SQ
                    || (1.0 - transform.rotation.dot(world_rot).abs()) > ROT_EPSILON
                {
                    transform.translation = world_pos;
                    transform.rotation = world_rot;
                }
            }
        }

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
    }
}
```

The parent affine itself comes from a private helper in the same file, `compute_world_affine` — the piece that makes the formula honest inside `FixedUpdate`:

```rust
fn compute_world_affine(
    entity: Entity,
    parent_bodies: &Query<&JoltBody, With<RigidBody>>,
    body_globals: &Query<&GlobalTransform, With<RigidBody>>,
    plain_hierarchy: &Query<(Option<&ChildOf>, &Transform), Without<RigidBody>>,
    physics_world: &PhysicsWorld,
) -> Option<Affine3A> {
    // Physics body: its Jolt pose *is* its world transform. Jolt never
    // sees ECS scale (spawn bakes it into the collider), so the ancestor's
    // GlobalTransform contributes the scale alone — reading that component
    // is conflict-free (no other param touches GlobalTransform) and its
    // one-tick staleness is at worst a transient for animating scale.
    if let Ok(body) = parent_bodies.get(entity) {
        let (pos, rot) = physics_world.get_transform(body.0)?;
        let scale = body_globals
            .get(entity)
            .map(|global| global.scale())
            .unwrap_or(Vec3::ONE);
        return Some(Affine3A::from_scale_rotation_translation(scale, rot, pos));
    }

    // Plain entity: compose its local transform up the ancestor chain.
    let (child_of, transform) = plain_hierarchy.get(entity).ok()?;
    let mut affine = transform.compute_affine();
    let mut ancestor = child_of.map(|child_of| child_of.parent());

    while let Some(entity) = ancestor {
        if let Ok(body) = parent_bodies.get(entity) {
            // A physics ancestor's Jolt pose is world-space: compose it in
            // front (with its ECS scale, as above) and stop — nothing above
            // it can change the result.
            let (pos, rot) = physics_world.get_transform(body.0)?;
            let scale = body_globals
                .get(entity)
                .map(|global| global.scale())
                .unwrap_or(Vec3::ONE);
            affine = Affine3A::from_scale_rotation_translation(scale, rot, pos) * affine;
            break;
        }

        let (ancestor_child_of, ancestor_transform) = plain_hierarchy.get(entity).ok()?;
        affine = ancestor_transform.compute_affine() * affine;
        ancestor = ancestor_child_of.map(|child_of| child_of.parent());
    }

    Some(affine)
}
```

The key property: $\mathbf{M}_{\text{parent}}^{\text{world}}$ in the formula above is never the parent's `GlobalTransform` component — propagation refreshes that only in `PostUpdate`, so inside `FixedUpdate` it lags a moving parent by one tick, and dividing it out dragged children along (the double-transformation bug's subtler cousin). Instead, a physics-body parent contributes its authoritative Jolt pose directly (already world-space, so the walk stops there), and plain non-physics parents compose their locals up a `Without<RigidBody>`-filtered query — fresh data, disjoint from the system's `&mut Transform`. Why the query must be shaped that way (a `TransformHelper` here panics with B0001) is on the [Systems page](bolt-bevy-Systems). The helper has since grown a second caller: `move_transform_driven_kinematics` composes the same parent frame in the *forward* direction — parent affine × local affine, no inverse — to aim a Transform-driven kinematic at its ECS-derived target ([the ownership story](bolt-bevy-Systems)).

One body class is exempt from the whole round trip: a `TransformDriven` kinematic. The inverse-affine re-expression above derives a child's local spelling *from the Jolt pose* — but for a marked kinematic, the local **is** the input (the drive's target is parent frame × local), so sync deliberately skips the mirror and leaves it user-authored. The skip is gated on the body actually being a kinematic (`marker present && RigidBody::Kinematic`), not on the marker alone: the drive refuses non-kinematics, so a hand-inserted marker on a dynamic body would otherwise freeze its ECS mirror while gravity kept moving Jolt — only kinematics get the user-authoritative local. The failure mode without the skip is the formula eating itself: for a parented marked kinematic holding a fixed world pose, the mirror-write stored `local.x = −parent.x`, and the next tick's target came out as `parent.x + (−parent.x) = 0` — the drive preserving the status quo instead of tracking the parent frame (found by `test_transform_driven_kinematic_tracks_a_moving_parent_frame`, [below](#-4-automated-verification--testing) and on the [Systems page](bolt-bevy-Systems)). Propagation still renders the truth either way, because the drive lands the body at parent × local.

**The scale rule: Jolt owns the pose, the ECS owns the scale.** Jolt never sees ECS scale — spawn bakes it into the collider geometry *and* into a child's world offset (a parent scaled `(2, 1, 1)` with a child at local `(2, 0, 0)` spawns that child at world offset `(4, 0, 0)`). A pose-only frame therefore isn't enough: the helper builds the physics-ancestor's frame with `Affine3A::from_scale_rotation_translation(scale, rot, pos)`, where `pos`/`rot` come from Jolt and the **scale comes from the ancestor's `GlobalTransform` alone**, read through a third query (`body_globals` in the listings above). That read is conflict-free — no other system parameter touches `GlobalTransform` — and its one-tick staleness only shows when scale itself is animated: a transient, versus what the scale-less frame caused. Without the scale term, sync divided the child's world pose by a scale-less frame and wrote local `4`, which propagation multiplied straight back to world `8` — the child's ECS position permanently parked at `(8, 10, 0)` while physics held `(4, 10, 0)`.

Details worth noticing:

- `body.0` is the entity's opaque [`BodyHandle`](bolt-core-World) (inside the `JoltBody` component); the world validates it on every call, so a despawned entity's handle returns `None` rather than touching a recycled body.
- Statics are excluded by `Without<StaticMarker>`: their transforms never sync, so user repositioning of scenery isn't clobbered.
- The tick stamp into `LastPhysicsSyncTick` at the top is what lets [`apply_user_transforms`](bolt-bevy-Systems) recognize these writes as engine output rather than user teleports.
- The `is_active` gate: a sleeping body's ground truth is "not moving," so its velocity mirroring stops — components zeroed, change-detection bypassed so the zeroing doesn't echo back into Jolt. Its *transform* sync continues: the pose is fixed, but the parent's frame may be moving, and the local spelling must keep up. (A `TransformDriven` kinematic is the one exception to the transform half: its local is user-authored and skipped entirely, [above](#-3-how-bolt-implements-this).)
- The write-back skips sub-epsilon changes, so resting (awake-but-still) and sleeping bodies don't generate change-detection noise every tick.
- The velocity write-back reads both components through one combined `get_linear_and_angular_velocity` call — a single body-lock acquisition — and uses `bypass_change_detection()` so physics-produced velocities don't masquerade as user edits ([full pipeline](bolt-bevy-Systems)).

---

## 🧪 4. Automated Verification & Testing

Bolt includes integration tests in `bolt-bevy/tests/physics_loop.rs` to guarantee that hierarchical physics bodies behave correctly:

1. **`test_child_entity_spawns_at_world_coordinates`**:
   - Spawns a parent at `(10.0, 20.0, 30.0)` and a child at local `(0.0, 5.0, 0.0)`.
   - Asserts that Jolt receives the world coordinate `(10.0, 25.0, 30.0)`.
2. **`test_child_entity_dynamic_sync_transforms`**:
   - Spawns a dynamic child under a plain (non-physics) parent.
   - Lets gravity pull the child down.
   - Asserts that `sync_transforms` computes a negative local $Y$ offset relative to the parent, preventing double-transformation drift.
3. **`test_child_of_moving_parent_holds_world_position`**:
   - Zero gravity; a dynamic parent drifts at 1 m/s; a force-free dynamic child spawns at world `(2, 10, 0)`.
   - Asserts the parent really moved (precondition: > 0.8 m in 1 s), then that the child's world position is still within 1 mm of spawn — a moving parent must not drag its children ([the fresh-parent-frame mechanism](bolt-bevy-Systems)).
4. **`test_child_of_rotated_static_parent_holds_world_position`**:
   - A static parent rotated +90° about Y points the child's local +X at world −Z, so the child spawns at `(0, 10, -2)`, not `(2, 10, 0)`.
   - Asserts it stays there — the full rotation round-trip (spawn local → world → Jolt → sync's inverse affine → propagation → world).
5. **`test_child_of_rotated_moving_parent_holds_world_position`**:
   - The same rotated frame, but the parent drifts at 1 m/s so its frame *translates* every tick — unlike the static variant, whose epsilon always skips the write, this drives sync's inverse-affine **write** path through a rotation on every tick.
   - Asserts the child still holds `(0, 10, -2)` to the millimeter.
6. **`test_child_of_scaled_parent_holds_world_position`**:
   - A parent with ECS scale `(2, 1, 1)`; the child spawns at the scale-baked world position `(4, 10, 0)`.
   - Asserts the child holds `(4, 10, 0)` with local spelling exactly `2.0` — pinning the [scale rule](#-3-how-bolt-implements-this) above (pre-fix behavior parked the child at `(8, 10, 0)`).
7. **`test_child_of_moving_plain_parent_holds_world_position`**:
   - A **non-physics** parent moved by a script each tick (the plain-hierarchy branch of `compute_world_affine`); the child also crosses its 0.5 s sleep onset mid-run, exercising sleeping sync under a moving frame.
   - Asserts the child's world position is held to 1 mm while only its local spelling grows — and the script attaches only after a 200 ms warm-up, per the [spawn-time locking note](#-3-how-bolt-implements-this) above.
8. **`test_transform_driven_kinematic_tracks_a_moving_parent_frame`**:
   - A dynamic parent drifts at 1 m/s on the velocity path; its kinematic child, parented 2 m off (deliberately no contact), rises via local `Transform` edits at 0.5 m/s — the forward-composition direction of `compute_world_affine`, exercised end to end.
   - Asserts the child's world x tracks the parent's *current* x within 2 cm while it rises — its entire world motion is the composed target frame, parent × local. The gate is generous on purpose: the correct (Jolt-fresh) frame is sub-millimeter, a `GlobalTransform`-derived frame would lag a full update (~100 mm of parent drift at this test's 100 ms manual batches — the gate is coupled to that pacing and would need tightening under real-time ~16 ms frames), and the pre-fix behavior — sync mirroring the Jolt pose back into the local, laundering the parent's motion out of the target ([above](#-3-how-bolt-implements-this)) — neither rises nor tracks.
9. **`test_child_user_edit_lands_on_fresh_parent_frame`**:
   - A dynamic parent drifts at 1 m/s on the velocity path; a dynamic child under it is re-authored by a script every fixed tick (each write fires `Changed<Transform>`, taking the [teleport path](bolt-bevy-Systems) — the ECS→Jolt direction, where the tests above pin the Jolt→ECS one).
   - Asserts the child's Jolt pose lands at the parent's apply-time frame + local within 1 mm: `TransformHelper` composes the hierarchy's current locals (written by sync at the end of the previous tick, which at apply time *is* the parent's current Jolt pose), so the teleport is fresh, not one parent-step stale — the ~15 mm error a lagged frame would leave. The investigation that confirmed this ([#11](https://github.com/ItsPouria/bolt/issues/11), closed as non-reproducing) is on the [Systems page](bolt-bevy-Systems).

See [Testing Strategy](Testing-Strategy) for the full test tiers, and [Systems](bolt-bevy-Systems) for the pipeline these tests exercise.
