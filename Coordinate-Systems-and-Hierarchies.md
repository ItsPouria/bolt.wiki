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

### Phase 1: Spawning Physics Bodies in World Space
When a new entity with a `RigidBody` is spawned, Bolt extracts its true world-space coordinates:

```rust
// bolt-bevy/src/systems.rs
#[allow(clippy::type_complexity)]
pub fn spawn_physics_bodies(
    mut commands: Commands,
    query: Query<
        (
            Entity,
            &Transform,
            Option<&GlobalTransform>,
            &RigidBody,
            &Collider,
        ),
        Added<RigidBody>,
    >,
    mut physics_world: ResMut<PhysicsWorld>,
) {
    for (entity, transform, global_transform, rigidbody, collider) in query.iter() {
        // Prefer Bevy's propagated world transform; fall back to local Transform if not yet computed
        let (position, rotation) = if let Some(global) = global_transform {
            (global.translation(), global.rotation())
        } else {
            (transform.translation, transform.rotation)
        };

        let body_id = match collider {
            Collider::Box { half_extents } => {
                physics_world.spawn_box(entity, *half_extents, position, rotation, rigidbody)
            }
        };

        if let Some(id) = body_id {
            commands.entity(entity).insert(JoltBody(id));
        } else {
            error!("Failed to spawn physics body for entity {:?}", entity);
        }
    }
}
```

---

### Phase 2: Synchronizing Transforms Back to Bevy (`sync_transforms`)
After Jolt advances time during `FixedUpdate`, Bolt writes Jolt's results back to Bevy:

```rust
// bolt-bevy/src/systems.rs
#[allow(clippy::type_complexity)]
pub fn sync_transforms(
    mut query: Query<(&mut Transform, Option<&ChildOf>, &JoltBody), With<RigidBody>>,
    parents: Query<&GlobalTransform>,
    physics_world: Res<PhysicsWorld>,
) {
    for (mut transform, child_of, body) in query.iter_mut() {
        if let Some((world_pos, world_rot)) = physics_world.get_transform(body.0) {
            // Case A: Entity has a parent -> Inverse Transform into Parent Space
            if let Some(parent_global) = child_of.and_then(|c| parents.get(c.parent()).ok()) {
                let world_affine = Affine3A::from_rotation_translation(world_rot, world_pos);
                let local_affine = parent_global.affine().inverse() * world_affine;
                let (_, local_rotation, local_translation) =
                    local_affine.to_scale_rotation_translation();

                transform.translation = local_translation;
                transform.rotation = local_rotation;
                continue;
            }

            // Case B: Root Entity -> Local space is already World space
            transform.translation = world_pos;
            transform.rotation = world_rot;
        }
    }
}
```

---

## 🧪 4. Automated Verification & Testing

Bolt includes integration tests in `bolt-bevy/tests/physics_loop.rs` to guarantee that hierarchical physics bodies behave correctly:

1. **`test_child_entity_spawns_at_world_coordinates`**:
   - Spawns a parent at `(10.0, 20.0, 30.0)` and a child at local `(0.0, 5.0, 0.0)`.
   - Asserts that Jolt receives the world coordinate `(10.0, 25.0, 30.0)`.
2. **`test_child_entity_dynamic_sync_transforms`**:
   - Spawns a dynamic child attached to a static parent.
   - Lets gravity pull the child down.
   - Asserts that `sync_transforms` computes a negative local $Y$ offset relative to the parent, preventing double-transformation drift.
