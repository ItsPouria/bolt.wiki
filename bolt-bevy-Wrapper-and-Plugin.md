# Wrapper & Plugin: `world.rs`, `plugin.rs`, `gravity.rs`

Three files wire Bolt into Bevy: the `PhysicsWorld` **resource** (a thin wrapper around core), the `BoltPlugin` (schedule wiring), and the `Gravity` resource. This page walks each in order.

---

## Part 1: the `PhysicsWorld` Resource (`world.rs`)

```rust
#[derive(Resource)]
pub struct PhysicsWorld(pub(crate) CorePhysicsWorld);
```

`#[derive(Resource)]` is what lets Bevy store this type in its world and hand it to systems as `Res<PhysicsWorld>` / `ResMut<PhysicsWorld>`. A resource is process-global ECS storage: exactly right for "the one physics simulation." The inner field is `pub(crate)`: outside code must go through the delegating methods, which is what keeps the [translate-and-delegate](Architecture) boundary intact. (`Resource` requires `Send + Sync`, which core's `PhysicsWorld` provides via its reviewed `unsafe impl`s; see [the world page](bolt-core-World).)

### The config conversion, and the missing field

```rust
impl From<&PhysicsConfig> for WorldConfig {
    fn from(config: &PhysicsConfig) -> Self {
        Self {
            max_bodies: config.max_bodies,
            max_body_pairs: config.max_body_pairs,
            max_contact_constraints: config.max_contact_constraints,
            num_threads: config.num_threads,
            temp_allocator_size_mb: config.temp_allocator_size_mb,
        }
    }
}
```

`PhysicsConfig` is the Bevy-facing mirror of core's [`WorldConfig`](bolt-core-World), but with **one extra field**:

```rust
/// Number of collision sub-steps per physics update (default: 1).
pub collision_steps: u32,
```

`WorldConfig` deliberately has no such field ([decision 7](Architecture)). Why the asymmetry? Look at the two types' jobs:

- `WorldConfig` answers "**what is this world?**": capacities, thread count, allocator size. These are fixed at construction; you can't change `max_bodies` of a running world.
- `collision_steps` answers "**how do we advance *this tick*?**": it's an argument to [`step()`](bolt-core-World), not a property of the world. The `step_physics` system reads it from `PhysicsConfig` fresh every tick and passes it into `world.step(delta_time, config.collision_steps as i32)`.

Putting it in `WorldConfig` would bake a per-tick policy into a startup-time struct, and would mean host apps that want different substep counts in different situations (e.g. fewer during a loading screen) can't. Mirroring it would have been easy; keeping it bevy-side is correct.

### `spawn_body`: the one method that translates

Every method on the wrapper delegates 1:1 to core (`step`, `set_gravity`, `is_active`, `set_position_and_rotation`, `get_transform`, `get/set_linear_velocity`, `get/set_angular_velocity`, `user_data`, `ray_cast`, `destroy_body`; each just calls `self.0.same_method(...)`). Only `spawn_body` does real work, because it's the only place Bevy data exists:

```rust
pub fn spawn_body(&mut self, request: BodySpawnRequest<'_>) -> Option<BodyHandle>
```

The argument is **[`BodySpawnRequest`](https://github.com/ItsPouria/bolt/blob/main/bolt-bevy/src/world.rs)**, the Bevy-side parameter object — this page's old text documented a positional signature that had grown to ten arguments and promised it would "collapse into a bevy-side parameter object in a future pass." That pass happened ([#8](https://github.com/ItsPouria/bolt/issues/8)); the struct now carries everything the wrapper needs to convert one entity's components into a [`BodySpawn`](bolt-core-World):

```rust
#[derive(Debug, Clone, Copy)]
pub struct BodySpawnRequest<'a> {
    pub entity: Entity,
    pub collider: &'a Collider,
    pub scale: Vec3,
    pub position: Vec3,
    pub rotation: Quat,
    pub rigidbody: &'a RigidBody,
    pub linear_velocity: Vec3,
    pub angular_velocity: Vec3,
    pub linear_damping: f32,
    pub angular_damping: f32,
    pub use_ccd: bool,
}
```

It's a *borrowed* conversion vessel: `collider` and `rigidbody` are references into the entity's own components, so the [spawn system](bolt-bevy-Systems) builds one cheaply per entity without cloning anything. The named `position`/`rotation` fields replaced an anonymous `(Vec3, Quat)` tuple that had mechanically survived the collapse — a swap-proof of exactly the kind [decision 4](Architecture) exists to prevent. Damping rides along as plain `f32`s (the components are deref'd by the caller; see [Components](bolt-bevy-Components)). `BodySpawnRequest` is exported from the [prelude](https://github.com/ItsPouria/bolt/blob/main/bolt-bevy/src/prelude.rs) beside `PhysicsWorld`, since it's now part of the wrapper's public signature.

Inside: `RigidBody` → `BodyType` via match, `collider.to_spec(scale)` bakes the geometry, `entity.to_bits()` becomes the `user_data` payload (so anything Jolt reports back can be mapped to an entity), and the assembled [`BodySpawn`](bolt-core-World) is handed to core. On failure it logs a `bevy::log::error!` with the entity and returns `None`: core reports failure silently as `None` (invalid collider dimensions, non-finite/negative [damping](bolt-core-World), world at capacity), and the Bevy layer is where logging policy lives. This is the pattern's second application: core got [`BodySpawn`](bolt-core-World), and now the wrapper got its own request type — same rule, no positional argument lists on either side of the boundary.

### `FromWorld`: construction with a config

```rust
impl FromWorld for PhysicsWorld {
    fn from_world(world: &mut World) -> Self {
        let config = world
            .get_resource::<PhysicsConfig>()
            .cloned()
            .unwrap_or_default();
        Self::new(config)
    }
}
```

`FromWorld` is Bevy's trait for "construct me out of the ECS world"; it's what makes `app.init_resource::<PhysicsWorld>()` work when the resource needs other resources to build. The logic: if a `PhysicsConfig` is already inserted (e.g. you added it before the plugin, or `BoltPlugin` inserted its own), use it; otherwise default. This ordering dance is why the plugin inserts config *before* `init_resource::<PhysicsWorld>` (see below).

One deliberate omission: the wrapper has **no** `physics_system()` escape hatch. An earlier version exposed a passthrough returning a `&rolt::PhysicsSystem`; it was removed as a soundness fix ([issue #3](https://github.com/ItsPouria/bolt/issues/3) — [Architecture](Architecture) has the full story): through it, safe code could bypass core's [handle validation](bolt-core-World) and reach Jolt directly. bolt-bevy now has no `rolt` or `joltc-sys` dependency at all, so a `rolt` type in this crate's API cannot even compile — every Jolt interaction goes through core's validated API. (Core's own getter of the same name has since been removed too: **no public escape hatch remains in either crate**, and new raw capabilities arrive as validated [core methods](bolt-core-World) instead, `user_data` the first and `ray_cast` the second.)

### `ray_cast` and the re-exports: making returned types nameable

The raycast is pure delegation like its siblings — the same `Vec3`s in, an `Option<RayHit>` out, nothing to translate — but its arrival made an API gap visible. `spawn_body` returns core's [`BodyHandle`](bolt-core-World); `ray_cast` returns core's `RayHit`. A type a public API hands out must be **nameable** by its callers: before this change you could *receive* a `BodyHandle`, but writing it in your own function signatures or storing it in your own structs required depending on `bolt-core` directly — dragging a second crate into every project that only ever wanted Bolt's Bevy face. The fix is one line in `world.rs`:

```rust
pub use bolt_core::world::{BodyHandle, RayHit};
```

with the [prelude](https://github.com/ItsPouria/bolt/blob/main/bolt-bevy/src/prelude.rs) publishing them beside `PhysicsWorld`:

```rust
pub use crate::world::{BodyHandle, BodySpawnRequest, PhysicsWorld, RayHit};
```

so `use bolt_bevy::prelude::*` is now self-sufficient for every type the wrapper hands out — including the `BodySpawnRequest` that its `spawn_body` signature demands. Notice the import split this forces in `world.rs`: plain `use` for machinery the wrapper consumes privately (`BodySpawn`, `BodyType`, `WorldConfig`, the aliased core world), `pub use` for vocabulary the public API returns (`BodyHandle`, `RayHit`) and takes in (`BodySpawnRequest`, defined in this file).

The delegation itself carries one Bevy-flavored promise in its doc comment: entities spawned by bolt-bevy store `entity.to_bits()` in the payload, so a hit maps back to the struck entity with `Entity::from_bits(hit.user_data)`. And the gotcha rides along in bold: **the direction's magnitude is the ray's maximum distance** — a normalized direction casts a 1-meter ray. The full semantics (closest hit, fraction math, slot-table validation of the hit) live on the [world page](bolt-core-World).

---

## Part 2: Schedule Wiring (`plugin.rs`)

```rust
#[derive(Default, Debug)]
pub struct BoltPlugin {
    /// The configuration for the physics world.
    pub config: PhysicsConfig,
}

impl Plugin for BoltPlugin {
    fn build(&self, app: &mut App) {
```

You construct it as `BoltPlugin::default()` or `BoltPlugin { config: PhysicsConfig { collision_steps: 4, ..Default::default() } }` (the [hello_world example](https://github.com/ItsPouria/bolt/blob/main/bolt-examples/src/bin/hello_world.rs) does the latter). `build` does five things, in order:

**1. Insert config if the user hasn't.**

```rust
if !app.world().contains_resource::<PhysicsConfig>() {
    app.insert_resource(self.config.clone());
}
```

The `if` matters: if *you* inserted a `PhysicsConfig` before adding the plugin (a supported pattern), yours wins. This respects the [FromWorld](#part-1-the-physicsworld-resource-worldrs) lookup order above.

**2. Create the resources.**

```rust
app.init_resource::<PhysicsWorld>();
app.init_resource::<Gravity>();
```

`init_resource` constructs via `FromWorld`, which is why config insertion had to happen first.

**3. Register reflected types**: `RigidBody`, `Collider`, `LinearVelocity`, `AngularVelocity`, `LinearDamping`, `AngularDamping`, `StaticMarker`, `PhysicsConfig`, `Gravity`. This is the runtime half of the `#[reflect(Component)]` / `#[reflect(Resource)]` attributes on those types ([why reflection matters](bolt-bevy-Components)). Notably absent: `JoltBody` and `ContinuousCollision`; the former wraps a core handle (no reflection impl), and the latter is opt-in-only and doesn't need scene serialization support yet. (The damping components *are* registered: scene serialization should round-trip them, and unlike `ContinuousCollision` they carry data worth inspecting.)

**4. Chain the pipeline.**

```rust
app.configure_sets(
    FixedUpdate,
    (
        crate::systems::PhysicsSet::Spawn,
        crate::systems::PhysicsSet::ApplyVelocities,
        crate::systems::PhysicsSet::ApplyGravity,
        crate::systems::PhysicsSet::Step,
        crate::systems::PhysicsSet::SyncTransforms,
    )
        .chain(),
);
```

`.chain()` puts the five [`PhysicsSet`](bolt-bevy-Systems) stages in strict order inside Bevy's `FixedUpdate` schedule, the fixed-timestep schedule that runs 0..N times per frame depending on elapsed time (see [Physics Concepts](Physics-Concepts) for why physics must run on a fixed clock). The full pipeline with its systems is diagrammed in [Systems](bolt-bevy-Systems).

**5. Schedule the systems and observers.**

```rust
// Flush spawn commands immediately so JoltBody is queryable in the same tick
app.add_systems(
    FixedUpdate,
    ApplyDeferred
        .after(crate::systems::PhysicsSet::Spawn)
        .before(crate::systems::PhysicsSet::ApplyVelocities),
);
```

`ApplyDeferred` is Bevy's command-flush barrier: it forces all queued `Commands` (like the `JoltBody` insertions from `spawn_physics_bodies`) to be applied *right there*, mid-schedule. Without it, inserted `JoltBody` components wouldn't be visible to `apply_velocities` and friends until Bevy's next automatic sync point, meaning a freshly spawned entity's initial velocity would be skipped for a tick. The comment says it: "Flush spawn commands immediately so JoltBody is queryable in the same tick."

Then the systems slot into their sets (full treatment in [Systems](bolt-bevy-Systems)):

```rust
spawn_physics_bodies.in_set(crate::systems::PhysicsSet::Spawn),
apply_velocities.in_set(crate::systems::PhysicsSet::ApplyVelocities),
crate::systems::apply_user_transforms
    .in_set(crate::systems::PhysicsSet::ApplyVelocities)
    .after(apply_velocities),
apply_gravity.in_set(crate::systems::PhysicsSet::ApplyGravity),
step_physics.in_set(crate::systems::PhysicsSet::Step),
sync_transforms.in_set(crate::systems::PhysicsSet::SyncTransforms),
```

and three lifecycle observers close it out:

```rust
app.add_observer(crate::systems::cleanup_despawned_physics_bodies);
app.add_observer(crate::systems::remove_jolt_body_on_rigidbody_removal);
app.add_observer(crate::systems::remove_jolt_body_on_collider_removal);
```

---

## Part 3: the Global Pull (`gravity.rs`)

```rust
#[derive(Resource, Debug, Clone, Deref, DerefMut, Reflect)]
#[reflect(Resource)]
pub struct Gravity(pub Vec3);

impl Default for Gravity {
    fn default() -> Self {
        Self(Vec3::new(0.0, -9.81, 0.0))
    }
}

/// System that applies the global gravity vector to all dynamic bodies each tick.
pub fn apply_gravity(mut world: ResMut<PhysicsWorld>, gravity: Res<Gravity>) {
    if gravity.is_changed() {
        world.set_gravity(gravity.0);
    }
}
```

Small file, two ideas worth calling out:

- **`Gravity` is a `Deref` newtype resource**, so `ResMut<Gravity>` can be used almost like a `Vec3`: `**gravity` or `gravity.y` both work. Default: Earth gravity, −9.81 m/s² on Y. Override it by inserting your own `Gravity` resource (e.g. top-down game: `Gravity(Vec3::ZERO)` plus your own forces).
- **`is_changed()` is Bevy's change detection on resources**: the FFI call into Jolt runs only on the tick after something actually modified `Gravity`, not all 60 ticks per second. This is the same [change-detection pattern](Glossary) the systems use with `Changed<…>` query filters. It is cheap when nothing happens, which is why the sync pipeline costs almost nothing while your game is idle.

`apply_gravity` sits in `PhysicsSet::ApplyGravity`, i.e. *after* velocity application and *before* `Step`, so a gravity change lands in Jolt before the next simulation advance.

---

## Where to next

- [Systems](bolt-bevy-Systems): what each scheduled system actually does, tick by tick.
- [The Physics World](bolt-core-World): the machinery all of this delegates to.
- [Components](bolt-bevy-Components): the data flowing through this pipeline.
