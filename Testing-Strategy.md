# Testing Strategy

Bolt's tests are arranged in three tiers, each with a different job and a different relationship to `unsafe` and to privacy. Understanding *why* the tiers exist tells you where to put a new test, the most common contribution question. Run everything with:

```bash
cargo test --workspace
```

(Per-crate commands, `--release` advice, and lint/CI checks are in the [README's testing guide](https://github.com/ItsPouria/bolt#-testing-development-guide).)

---

## Tier 1: In-crate unit tests (the white-box tier)

**Where:** `#[cfg(test)] mod tests` at the bottom of `bolt-core/src/world.rs` (plus smaller suites in `shapes.rs`, `layers.rs`, `world.rs` of bolt-bevy, and a smoke test in bolt-bevy's `lib.rs`).

**What "white-box" means.** These tests compile *inside* `bolt-core`, so they can see private fields. That superpower is the whole point of the tier: [`BodyHandle`](bolt-core-World) has a private field precisely so *external* code can't forge handles. But to *prove* that forged/garbage handles are rejected, someone must be able to forge them. The unit tests are that someone. They construct hostile handles directly:

```rust
let invalid_id = BodyHandle(BodyId::new(INVALID_BODY_ID));          // the 0xFFFFFFFF sentinel
let fake_id = BodyHandle(BodyId::new(9999));                        // plausible but unallocated
let stale = BodyHandle(BodyId::new(body_id.0.raw() + (1 << 23)));   // same slot, bumped generation
```

That last one is the crown jewel: `test_stale_generation_handle_is_invalid` takes a *legitimate* handle, destroys its body, then bumps only the 8-bit generation field (`+ (1 << 23)`; the sequence field starts at bit 23, see the [BodyID layout](bolt-core-World)). The result addresses the *same slot index* as a handle that used to be real. The test asserts `is_active` is `false` and `get_transform` is `None`: the [slot table](bolt-core-World) must reject it on the generation mismatch alone. **This test is the regression tripwire for the entire handle-validation design**: if someone "optimizes" `is_valid` to compare only the index, this is the test that fails.

The rest of the tier walks each API's edge behavior: invalid/unallocated IDs are no-ops (never panics, never touches Jolt), NaN/negative `step` deltas are ignored, capacity overflow of `temp_allocator_size_mb` panics with the exact expected message (`#[should_panic(expected = …)]`), a world dropped with 10 live bodies shuts down cleanly (the `JPH_ASSERT(mNumBodies == 0)` tripwire), user data round-trips through the public [`user_data` getter](bolt-core-World), and every spawn mode (static/kinematic/dynamic, invalid shape) behaves. A newer set of tripwires pins Jolt's own behavior: a destroyed-then-respawned slot is **recycled** and its original handle still rejected, 64 spawns hand out **64 distinct handles**, a world holding a static + kinematic + dynamic body **drops cleanly**, and a zero or negative `collision_steps` **clamps to one step** rather than tripping a Jolt assert. The `ray_cast` quartet pins the query contract: among several overlapping hits the **closest** wins, a miss and a ray-too-short both return `None` (the direction's magnitude is the ray's maximum distance — one case casts a normalized direction, the classic 1-meter-ray gotcha), and non-finite or zero-length inputs are rejected before Jolt is touched. All four run without ever stepping the world: Jolt's broadphase contains a body the moment it is added, so spawn-then-query is legal in the same breath. The [#8](https://github.com/ItsPouria/bolt/issues/8) damping suite extends the tier to spawn *validation*: `test_is_finite_and_non_negative_truth_table` pins the shared predicate with a 13-row truth table (finiteness and sign, never magnitude — collect-then-assert, so one run reports every misbehaving input; `-0.0` is zero, `f32::MAX` is a legitimate tuning choice, `+inf` is what only the finiteness half catches), `test_spawn_rejects_negative_damping` and `test_spawn_rejects_non_finite_damping` prove `spawn_body` returns `None` for bad values on either field, and `test_high_linear_damping_decelerates_faster` is a physics canary — two isolated bodies, zero gravity, identical launch velocities, damping 0.05 vs 5.0, and a ratio assertion at 0.25 against a physics reality of ~8% — so if the creation-settings write-through ever regresses to inheriting the default, both bodies decay identically and the ratio collapses toward 1. (The canary is the damping suite's only test that steps the world.) The [#7](https://github.com/ItsPouria/bolt/issues/7) construction suite carries the message-pinning technique from the temp-allocator overflow test to `PhysicsWorld::new` itself: `test_zero_max_bodies_panics_readably` and `test_max_bodies_above_jolts_limit_panics_readably` use `#[should_panic(expected = …)]` to pin the readable messages (`"max_bodies must be at least 1"`, `"exceeds Jolt's hard limit"`) for the two inputs that previously killed the process with SIGABRT and no output inside Jolt's `PhysicsSystem::Init`, and `test_one_max_bodies_is_the_legal_floor` proves the boundary is inclusive — a `max_bodies: 1` world spawns into its single slot and reads back through the handle, so the floor is usable, not merely accepted. One more tripwire is compile-time rather than runtime: `physics_world_is_send_and_sync` asserts `PhysicsWorld: Send + Sync` through a plain `fn assert_send_sync<T: Send + Sync>()` — if either of the manual `unsafe impl`s on `PhysicsWorld` is ever removed, the crate simply fails to build (the [world page](bolt-core-World) has the argument the impls rest on).

**Limitation:** white-box tests can silently drift from the public contract: they see internals, so they'd keep passing even if the public API stopped being safe. That's what the next tier is for.

---

## Tier 2: `bolt-core/tests/handles.rs` (the black-box contract tier)

**Where:** `bolt-core/tests/`; files there compile as **separate external crates**.

The module doc states the premise:

> Files in `tests/` compile as separate, external crates: they can only use `bolt_core`'s public API, exactly like a stranger consuming it. Forging a handle from raw bits is therefore unrepresentable here by construction; these tests verify the runtime half of the contract: legitimately obtained handles that go stale must be rejected by every API.

This is the **forging-vs-contract** split, and it's worth spelling out:

- **Forging** (can a stranger build a fake handle?) is *prevented by the type system*: the private field makes it a compile error out here. No test can even express it; that's the proof.
- **Contract** (does the world actually reject handles that *become* invalid?) is *runtime behavior*, and this suite pins it, using only handles obtained from `spawn_body`.

The six tests, each a sentence of the public contract:

| Test | Contract |
|---|---|
| `handles_are_valid_while_their_body_lives` | Every getter works on a live body |
| `stale_handles_are_rejected_after_destroy` | After `destroy_body`, getters return `None`/`false` and setters are **safe no-ops** |
| `double_destroy_reports_false` | `destroy_body` returns `true` once, then `false` (idempotent, no side effects) |
| `cross_world_handles_do_not_corrupt` | World A's handle used on world B: **safe but arbitrary**, with no panic and no memory corruption |
| `user_data_round_trips_through_public_api` | The `user_data` payload comes back through the public getter while the body lives, and reads `None` after destroy |
| `spawn_reports_none_when_the_world_is_at_capacity` | Spawning into a world already at `max_bodies` returns `None`, not a panic |

The cross-world one deserves a note: cross-world use is documented as [*safe-but-wrong*](bolt-core-World) (validation runs against B's slot table, so the outcome depends on what occupies the same slot in B). The test doesn't assert *what* B returns for the foreign handle; it now drives the full read/write surface through it — the getters, `user_data`, all three setters — and asserts only that the interaction is memory-safe, panic-free, and leaves both worlds working through their own handles afterwards. If someone tightens handles to be world-scoped (e.g. a world ID baked into the handle), this test's assertion stays true and can be strengthened.

**Limitation:** tier 2 sees only `bolt-core`'s API. It knows nothing about Bevy; it can't catch "the ECS systems leak bodies" or "gravity sync broke." That's the last tier.

---

## Tier 3: `bolt-bevy/tests/physics_loop.rs` (the end-to-end ECS tier)

**Where:** `bolt-bevy/tests/physics_loop.rs`, a full Bevy `App` with `MinimalPlugins` + `TransformPlugin` + `BoltPlugin`, exercising the real [system pipeline](bolt-bevy-Systems) through `app.update()`.

These tests are written the way a player would experience the engine: spawn entities with components, advance time, assert on `Transform`s. One test per promised behavior:

| Test | Pins |
|---|---|
| `test_gravity_pulls_dynamic_bodies` | A dynamic box falls |
| `test_fixed_timestep_prevents_micro_updates` | Physics runs in `FixedUpdate`: a 1 ms time advance moves nothing |
| `test_despawn_cleans_up_physics_body` | Despawn in Bevy ⇒ body destroyed in Jolt (the "MEMORY LEAK!" assertion) |
| `test_child_entity_spawns_at_world_coordinates` | A child at local (0,5,0) on a parent at (10,20,30) spawns at **(10,25,30)** |
| `test_child_entity_dynamic_sync_transforms` | A falling child's local Y goes negative relative to its parent, so no double-transform drift |
| `test_kinematic_body_defies_gravity` | Kinematic bodies ignore gravity entirely |
| `test_apply_velocities_syncs_with_physics_engine` | Writing `LinearVelocity` on a kinematic body moves it exactly 10 m in 1 s |
| `test_{sphere,capsule,cylinder}_dynamic_body_falls` | All four colliders spawn and simulate (box is covered above) |
| `test_user_data_maps_bodies_back_to_entities` | The payload stored at spawn is `entity.to_bits()` and comes back through core's public `user_data` getter — the query-hit→entity mapping |
| `test_static_body_transform_stays_user_authoritative` | Sync never rewrites a static's `Transform`; the user stays the authority (moving the `Transform` teleports the Jolt body) |
| `test_gravity_change_applies_mid_simulation` | Inserting `Gravity(Vec3::ZERO)` mid-run stops vertical acceleration on the next tick |
| `test_despawning_parent_destroys_child_physics_bodies` | Despawning a parent recursively despawns the child — and the child's Jolt body is destroyed, not leaked |
| `test_physics_config_inserted_before_plugin_wins` | A `PhysicsConfig` inserted before `BoltPlugin` wins: `max_bodies: 1` really caps the world at one body |
| `test_velocity_write_on_dynamic_body_moves_it` | Writing `LinearVelocity` on a **dynamic** body moves it too: spawned with `LinearDamping(0.0)`, travel is analytic and asserted **exact** (y = 7.5 from −5 m/s over 0.5 s; the 1/64 s fixed timestep is binary-exact) |
| `test_raycast_maps_hit_back_to_entity` | A ray cast down at a static floor returns the floor's own entity — `Entity::from_bits(hit.user_data)` — with fraction ≈ 0.4 on a 10 m ray and the hit at (0, 1, 0) |

### The `advance_time_safely` pattern, a Bevy testing lesson in itself

Physics tests need *simulated* time (real wall-clock sleeping would be slow and flaky). Bevy's `TimeUpdateStrategy::ManualDuration` fakes the frame delta, but the naive approach is broken, and the test helper's doc comment explains why:

> If you tell Bevy that exactly 1 full second passed in a single frame, `FixedUpdate` realizes it missed 60 frames and tries to run 60 physics steps back-to-back immediately to "catch up". To prevent actual games from freezing if lag spikes occur, Bevy has a hardcoded "catch-up limit" … If we jump time by too much at once, we hit that limit, and the physics simulation gets artificially truncated.
>
> By looping and advancing time by 100 milliseconds per loop, we safely spoon-feed time to the engine.

```rust
fn advance_time_safely(app: &mut App, total_duration: Duration) {
    let step = std::time::Duration::from_millis(100);
    let mut remaining = total_duration;
    while remaining > std::time::Duration::ZERO {
        let current_step = remaining.min(step);
        app.world_mut()
            .insert_resource(bevy::time::TimeUpdateStrategy::ManualDuration(current_step));
        app.update();
        remaining -= current_step;
    }
}
```

100 ms ≈ 6 fixed steps per `app.update()`, comfortably under the catch-up limit, so "advance 1 second" really simulates 1 second. If you write your own Bolt integration test that needs simulated seconds, start from this helper.

---

## The Headless Benchmark: `bolt-examples/src/bin/headless_bench.rs`

Not a test but a measurement tool, and the proof of the [zero-Bevy-dependency claim](Architecture): its imports are `bolt_core`, `glam`, `std`. No window, no renderer, no ECS.

```bash
cargo run --release -p bolt-examples --bin headless_bench -- 1000 1
# args: [dynamic body count] [collision substeps per step]
```

What it does: builds a `PhysicsWorld` directly from `bolt_core`, spawns a 50×50 m static floor plus N dynamic boxes in a 20×20 grid (stacked in layers "so they collide, settle, and (eventually) sleep, a realistic workload"), runs a **warm-up second** ("so the timed section covers the interesting active-settling phase rather than pure free fall"), then times 600 steps at 60 Hz and prints:

```
bodies:            1000 dynamic + 1 static
substeps per step: 1
steps:             600 @ 60 Hz
total:             1.71s
per step:          2850.3 µs
frame budget use:  17.17% of a 16.6 ms frame
```

*(illustrative output shape; your numbers will differ by machine)*

The **frame budget** line is the one to internalize: it converts per-step cost into a percentage of a 16.6 ms (60 fps) frame. This number is what let the [WSL debugging session](Debugging-Performance-WSL) separate "physics is slow" from "rendering is slow": run the bench, get ~2%, and physics is exonerated. `--release` is not optional: debug Jolt is an order of magnitude slower and the numbers would be fiction. Run `-- 40 4` to mirror the `hello_world` example's exact configuration.

Rule of thumb for when to reach for it: whenever physics performance is *in question*, run this before profiling the game; it isolates the simulation from rendering, assets, and the ECS entirely.

---

## Where to put a new test

- Bug in **handle validation or world internals**? Tier 1: forge the hostile handle there.
- New **spawn-validation rule** (like damping's finite-and-non-negative)? Tier 1 as well: pin the predicate with a truth table, the rejection at the API level, and — when the rule guards physics behavior — a canary that steps the world and asserts the observable effect.
- New **public API guarantee** about handle/world behavior? Tier 2: express it through the public API only.
- New **user-facing behavior** (a component, a system rule)? Tier 3: spawn entities, advance time safely, assert on `Transform`s.
- **Performance** question? The bench, never a test.

---

## Where to next

- [The Physics World](bolt-core-World): the internals tier 1 white-boxes.
- [Systems](bolt-bevy-Systems): the pipeline tier 3 exercises.
- [Debugging & Performance: A WSL Case Study](Debugging-Performance-WSL): the bench in action.
