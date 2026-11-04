# Testing Strategy

Bolt's tests are arranged in three tiers, each with a different job and a different relationship to `unsafe` and to privacy. Understanding *why* the tiers exist tells you where to put a new test, the most common contribution question. The tiers are the vertical structure — unit, contract, end-to-end; underneath them runs a fourth, horizontal axis: AddressSanitizer in CI, the memory-level net [at the bottom of this page](#under-all-three-tiers-addresssanitizer). Run everything with:

```bash
cargo test --workspace
```

(Per-crate commands and `--release` advice are in the [README's testing guide](https://github.com/ItsPouria/bolt#-testing--development-guide); what CI itself runs — every job and its reason — is documented on [CI Pipeline](CI-Pipeline).)

---

## Tier 1: In-crate unit tests (the white-box tier)

**Where:** `#[cfg(test)] mod tests` at the bottom of `bolt-core/src/world.rs` (plus smaller suites in `shapes.rs`, `layers.rs`, bolt-bevy's `world.rs` and `systems.rs`, and a smoke test in bolt-bevy's `lib.rs`).

**What "white-box" means.** These tests compile *inside* `bolt-core`, so they can see private fields. That superpower is the whole point of the tier: [`BodyHandle`](bolt-core-World) has a private field precisely so *external* code can't forge handles. But to *prove* that forged/garbage handles are rejected, someone must be able to forge them. The unit tests are that someone. They construct hostile handles directly:

```rust
let invalid_id = BodyHandle(BodyId::new(INVALID_BODY_ID));          // the 0xFFFFFFFF sentinel
let fake_id = BodyHandle(BodyId::new(9999));                        // plausible but unallocated
let stale = BodyHandle(BodyId::new(body_id.0.raw() + (1 << 23)));   // same slot, bumped generation
```

That last one is the crown jewel: `test_stale_generation_handle_is_invalid` takes a *legitimate* handle, destroys its body, then bumps only the 8-bit generation field (`+ (1 << 23)`; the sequence field starts at bit 23, see the [BodyID layout](bolt-core-World)). The result addresses the *same slot index* as a handle that used to be real. The test asserts `is_active` is `false` and `get_transform` is `None`: the [slot table](bolt-core-World) must reject it on the generation mismatch alone. **This test is the regression tripwire for the entire handle-validation design**: if someone "optimizes" `is_valid` to compare only the index, this is the test that fails.

The rest of the tier walks each API's edge behavior: invalid/unallocated IDs are no-ops (never panics, never touches Jolt), NaN/negative `step` deltas are ignored, capacity overflow of `temp_allocator_size_mb` panics with the exact expected message (`#[should_panic(expected = …)]`), a world dropped with 10 live bodies shuts down cleanly (the `JPH_ASSERT(mNumBodies == 0)` tripwire), user data round-trips through the public [`user_data` getter](bolt-core-World), and every spawn mode (static/kinematic/dynamic, invalid shape) behaves. A newer set of tripwires pins Jolt's own behavior: a destroyed-then-respawned slot is **recycled** and its original handle still rejected, 64 spawns hand out **64 distinct handles**, a world holding a static + kinematic + dynamic body **drops cleanly**, and a zero or negative `collision_steps` **clamps to one step** rather than tripping a Jolt assert. The `ray_cast` quartet pins the query contract: among several overlapping hits the **closest** wins, a miss and a ray-too-short both return `None` (the direction's magnitude is the ray's maximum distance — one case casts a normalized direction, the classic 1-meter-ray gotcha), and non-finite or zero-length inputs are rejected before Jolt is touched. All four run without ever stepping the world: Jolt's broadphase contains a body the moment it is added, so spawn-then-query is legal in the same breath. The [#8](https://github.com/ItsPouria/bolt/issues/8) damping suite extends the tier to spawn *validation*: `test_is_finite_and_non_negative_truth_table` pins the shared predicate with a 13-row truth table (finiteness and sign, never magnitude — collect-then-assert, so one run reports every misbehaving input; `-0.0` is zero, `f32::MAX` is a legitimate tuning choice, `+inf` is what only the finiteness half catches), `test_spawn_rejects_negative_damping` and `test_spawn_rejects_non_finite_damping` prove `spawn_body` returns `None` for bad values on either field, and `test_high_linear_damping_decelerates_faster` is a physics canary — two isolated bodies, zero gravity, identical launch velocities, damping 0.05 vs 5.0, and a ratio assertion at 0.25 against a physics reality of ~8% — so if the creation-settings write-through ever regresses to inheriting the default, both bodies decay identically and the ratio collapses toward 1. (The canary is the damping suite's only test that steps the world.) The [#7](https://github.com/ItsPouria/bolt/issues/7) construction suite carries the message-pinning technique from the temp-allocator overflow test to `PhysicsWorld::new` itself: `test_zero_max_bodies_panics_readably`, `test_max_bodies_above_jolts_limit_panics_readably`, and `test_invalid_num_threads_panics_readably` use `#[should_panic(expected = …)]` to pin the readable messages (`"max_bodies must be at least 1"`, `"exceeds Jolt's hard limit"`, `"num_threads must be -1 (auto) or non-negative"`) for invalid config inputs, and `test_one_max_bodies_is_the_legal_floor` proves the boundary is inclusive — a `max_bodies: 1` world spawns into its single slot and reads back through the handle, so the floor is usable, not merely accepted. The three `move_kinematic` tests extend the tier to the displacement-driven channel: `test_move_kinematic_lands_on_next_step` pins the not-a-teleport contract — the body is still at its origin after the call — plus the landing itself, one step of exactly `delta_time` arriving at the target pose, rotation included; `test_move_kinematic_refuses_non_kinematic_and_invalid_inputs` feeds the method a **static** body (the null-motion-properties trap Jolt's own `MoveKinematic` does not guard: the refusal must happen before the FFI call, or the process dies), a **dynamic** body, zero/negative/NaN `delta_time`, non-finite targets, and finally a stale handle, asserting every refusal leaves the body exactly where it was; and `test_move_kinematic_velocity_persists_until_reissued` is the persistence canary — after landing at the target, a second step *without re-issuing* carries the body twice as far, the exact behavior that forces every caller to issue the move every fixed tick. The six `add_force`/`add_torque`/`add_impulse` tests bring the same analytic discipline to the push family (the core layer of [#1](https://github.com/ItsPouria/bolt/issues/1); the [world page](bolt-core-World) carries the full narration): all of them lean on `box_spawn`'s 2 m cube being a known 8000 kg mass (8 m³ at Jolt's default convex density of 1000 kg/m³, `ConvexShape.h`). `test_add_impulse_changes_velocity_immediately_without_step` reads Δv = 1 m/s from an 8000 N·s kick *before any step* — the defining difference from force — and stacks a second kick onto an existing 0.5 m/s rather than overwriting it; `test_add_force_waits_for_step_then_applies_analytically` demands dead-flat velocity before the step and ΣF/m·dt = 1/60 m/s after it, with two 4000 N calls in one tick summing to the full 8000 N (the accumulator is additive — that's why the verbs are `add_`); `test_add_force_is_one_step_lived` steps twice without re-issuing and requires the second step inert (a surviving accumulator would read 2/60) — the trap that will oblige the planned ECS force layer (#1) to re-issue every fixed tick instead of gating on `Changed<ExternalForce>`; `test_add_torque_spins_without_translating` checks ω = τ/I·dt = 0.05 rad/s against the solid-box inertia 16000/3 kg·m² per axis (MassProperties' `(y²+z², x²+z², x²+y²)·m/12`), with the center of mass asserted unmoved; `test_force_family_wakes_sleeping_bodies` earns its conclusion by asserting its precondition — two boxes verifiably asleep after 3 s of settling on a *wide* floor (the x = 5 box would fall off a cube-sized floor forever; a perpetually falling body never sleeps) — before demanding all three calls activate the sleepers; and `test_force_family_refusal_sweep` feeds NaN, `+inf`, and `−inf`, steps, and asserts the velocity stayed finite *and* zero, walks a static and a kinematic through all three calls with pose and velocity untouched (Jolt's own `IsDynamic()` gate silently ignores non-dynamics), and hands a destroyed handle to all three without a panic. The wrapper earned its own pins for the same family, in bolt-bevy's `world.rs` test module: three forwarding tests that drive the wrapper's public API and assert the *behavior* the delegation must produce — a one-line forward has no seam to mock, so the tests answer the only question there is: is the call wired to the right core method? `test_wrapper_add_impulse_changes_velocity_immediately` reads Δv = 1 m/s from an 8000 N·s kick *before any step* — forwarding the call to a step-cleared accumulator instead of core's impulse would read zero; `test_wrapper_add_force_waits_for_step` demands dead-flat velocity until a step lands exactly ΣF/m·dt = 1/60 m/s — miswiring the force delegate to core's `add_impulse` fails the pre-step flatness assert, because an impulse would have moved the body immediately; `test_wrapper_add_torque_spins_without_translating` spins the mule to ω = τ/I·dt = 0.05 rad/s with linear velocity pinned at zero — miswiring torque to `add_force` translates the body instead of spinning it, failing both the spin assert and the linear-at-zero assert. All three lean on a `spawn_dynamic_box` helper, the wrapper twin of core's `box_spawn` mule (the 2 m cube: 8000 kg at Jolt's default 1000 kg/m³ density, 16000/3 kg·m² of inertia per axis), and the review was mutation-probed the same way — force wired to impulse, or torque to force, fails its test. In `shapes.rs`, `test_create_thin_box_and_cylinder_shapes_succeed` verifies that thin boxes and cylinders smaller than Jolt's 0.05 m default convex radius clamp their convex radius cleanly instead of failing shape construction. Over in bolt-bevy's `systems.rs` test module, `test_apply_user_transforms_small_nudge_after_sync` pins the [teleport-detection stack](bolt-bevy-Systems) on a **dynamic** body: after a `sync_transforms` run records its tick in `LastPhysicsSyncTick`, a **5 mm** `Transform` nudge — smaller than the old 1e-4 squared-distance threshold would ever teleport — still reaches Jolt, proving the exact-tick skip classifies the engine writes and the tightened 1e-6/1e-5 thresholds pass the user edit through. The dynamic body is deliberate: kinematic edits no longer take the teleport path at all, so `test_kinematic_transform_edit_claims_ownership_not_teleport` pins the new contract in two halves — a genuine 5 mm kinematic edit inserts the `TransformDriven` marker, and the Jolt body is still exactly at its spawn pose (unmoved *at that instant* because only the claiming system has run; the move system and the landing happen later in that same tick — there is no marker-chain latency). Both tests advance the change tick with an intermediate `sync_transforms` run between spawn and edit, as the real schedule does between system runs — without it, the [birth-tick discriminator](bolt-bevy-Systems) would, correctly, read the same-tick edit as part of spawning. The ownership arbitration has its own quartet now: `test_velocity_write_reclaims_ownership_from_transform_driven` pins the tug-of-war in both directions — after a genuine `Transform` edit claims the marker (asserted as a precondition, so the test can't pass vacuously), a hand-written `LinearVelocity` strips it, the exact reclaim that keeps the per-tick move from cancelling the user's velocity one tick later; `test_respawn_strips_transform_driven` pins the marker's other exit — claim, mutate the `Collider` (a respawn), and the fresh body starts unowned; `test_per_tick_drive_moves_marked_body_to_target` drives the wired pipeline (`app.update()`, not `run_system_once`) and pins the same-tick landing contract: after two warm-up updates (a manual clock's first update runs **zero** fixed ticks — the gotcha [Coordinate Systems](Coordinate-Systems-and-Hierarchies) documents — so the warm-up guarantees the body exists before the edit), a 3 m edit arrives at its target after a *single* update, with an explicit vacuous-pass guard asserting the marker was actually claimed. An earlier version of this test passed vacuously — the edit landed on the spawn tick, was absorbed as placement, and both assertions passed on spawn state; the docs audit's probe crates caught it, and the guard now makes that failure mode impossible. The decay assertion (`|velocity| < 0.1`) runs on the *following* update, because a genuine single-tick drive lands with velocity = displacement / `delta_time` still intact — the decay to ~0 needs the next tick's `target ≡ current` re-issue. The drive's misuse guard is pinned beside it: `test_non_finite_target_halts_instead_of_runaway` drives the body to establish real velocity (asserted as a precondition, `x > 2.9`), writes a NaN local, and across the four following updates asserts the body *halted* — `|velocity| < 0.1` and position stable within 5 cm — rather than ran away. The runaway is what a naive NaN handling produces: [core's `move_kinematic`](bolt-core-World) refuses non-finite targets before the FFI call, so the broken move would be dropped while the *last* drive velocity — which persists until re-issued — stayed in place forever; the drive's guard instead zeroes both velocities and skips the tick's move ([refusal semantics](bolt-bevy-Systems)). The halt's *placement* has its own pin, on the **parent** route: `test_non_finite_parent_halts_driven_child_instead_of_runaway` gives a driven kinematic child a perfectly healthy local and poisons the **parent**'s translation instead — the sibling-script scenario, where the child's own code is innocent and the NaN arrives through the composed frame. The check's first placement (on the child's own `Transform`, before composing) never saw that target: `move_kinematic` refused it silently and the child held its last drive velocity — the review probe measured **12 m of runaway in four ticks** (a 3 m drive edit at 1/64 s is a 192 m/s velocity, held forever). Written red-first — it failed at exactly that 192 m/s before the fix — it now asserts the halt contract across four updates: `|velocity| < 0.1`, no drift beyond 5 cm ([the composition-point check](bolt-bevy-Systems)). And `test_velocity_path_never_gets_marked` pins the negative — a kinematic driven only by `LinearVelocity` never carries the marker across eight updates and still rises under its own velocity. Four more tests in that module pin every branch of `compute_world_affine`, driven through a `run_system_once` closure harness that constructs the helper's exact query parameters: the Jolt-pose branch (the test teleports the Jolt body post-spawn and asserts the helper follows Jolt, *not* the ECS, with an `assert_ne` so it can't pass on the spawn round-trip the two agree on), the plain-chain composition that stops at a physics grandparent (mutation-verified — an inverted multiply order produces (12, 1, 0) where (10, 1, −2) is asserted), a root plain entity whose scale rides along, and an unspawned `RigidBody` yielding `None`. One more tripwire is compile-time rather than runtime: `physics_world_is_send_and_sync` asserts `PhysicsWorld: Send + Sync` through a plain `fn assert_send_sync<T: Send + Sync>()` — if either of the manual `unsafe impl`s on `PhysicsWorld` is ever removed, the crate simply fails to build (the [world page](bolt-core-World) has the argument the impls rest on).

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

The newest file in the tier, [`determinism.rs`](https://github.com/ItsPouria/bolt/blob/master/bolt-core/tests/determinism.rs), steps two identically-constructed worlds side by side — floor, crooked 6-box tower, a lateral sphere shot, a spinning capsule — for 120 ticks and asserts `assert_eq!` (**bit-exact**, deliberately not approximate) on every body transform, once with `num_threads: 1` and once with `4`. It pins the [determinism guarantee](Physics-Concepts) — same-process, same-machine, same-build agreement — through the public API alone, which is exactly what this tier exists for.

**Limitation:** tier 2 sees only `bolt-core`'s API. It knows nothing about Bevy; it can't catch "the ECS systems leak bodies" or "gravity sync broke." That's the last tier.

---

## Tier 3: `bolt-bevy/tests/physics_loop.rs` (the end-to-end ECS tier)

**Where:** `bolt-bevy/tests/physics_loop.rs`, a full Bevy `App` with `MinimalPlugins` + `TransformPlugin` + `BoltPlugin`, exercising the real [system pipeline](bolt-bevy-Systems) through `app.update()` — plus one smaller sibling, `despawn_quiet.rs`, described after the table.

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
| `test_spawned_body_carries_default_damping` | Bevy's `#[require]` attaches `LinearDamping(0.05)` and `AngularDamping(0.05)` automatically to every `RigidBody` |
| `test_static_to_dynamic_transition_removes_static_marker_and_syncs` | Replacing `RigidBody::Static` with `RigidBody::Dynamic` via `.insert(...)` removes `StaticMarker`, destroys the old static body, and spawns a falling dynamic body |
| `test_in_place_rigidbody_mutation_respawns_body` | Mutating `*rb = RigidBody::Dynamic` in place via `Mut<RigidBody>` also removes `StaticMarker`, destroys the old Jolt body, and respawns a dynamic body |
| `test_collider_mutation_preserves_jolt_velocity_without_velocity_components` | Mutating the `Collider` in place on an entity with **no** velocity components respawns the body *velocity-continuously*: the Jolt-side velocity built by 0.5 s of falling carries into the replacement, so the body keeps falling instead of freezing mid-air |
| `test_failed_respawn_keeps_previous_body_simulating` | A rejected mutation (negative-extent collider) keeps the previous `JoltBody` — same handle, still falling — and fixing the `Collider` afterwards respawns a fresh body with a new handle |
| `test_mirrored_negative_scale_collider_spawns_and_falls` | A single-axis mirror (`scale = Vec3::new(-1.0, 1.0, 1.0)`) spawns and falls normally: the negative-determinant decomposition keeps the negative scale component instead of folding the reflection into a rotation, and `Collider::to_spec` applies `scale.abs()` so shape dimensions stay positive |
| `test_child_of_moving_parent_holds_world_position` | A force-free dynamic child of a **moving** dynamic parent holds its world position — within 1 mm of spawn over 1 s while the parent drifts at 1 m/s (the test first asserts the parent moved > 0.8 m, or it would prove nothing). Pins the fresh-parent-frame conversion in `sync_transforms`: with the old stale-`GlobalTransform` conversion the child was dragged along with its parent ([the mechanism](bolt-bevy-Systems)) |
| `test_child_of_rotated_static_parent_holds_world_position` | A **rotated** static parent (+90° about Y) points the child's local +X at world −Z: the child spawns at (0, 10, −2), not (2, 10, 0), and holds it — the full rotation round-trip from spawn local through Jolt and sync's inverse affine back to propagation |
| `test_child_of_rotated_moving_parent_holds_world_position` | The rotated frame **translates** every tick (dynamic parent drifting at 1 m/s): unlike the static variant — whose epsilon always skips the writes — this drives sync's inverse-affine *write* path through a rotation every tick; the child still holds (0, 10, −2) to 1 mm |
| `test_child_of_scaled_parent_holds_world_position` | A parent with ECS scale (2, 1, 1): the child holds its scale-baked spawn position **(4, 10, 0)** with local spelling exactly 2.0 — pins the [scale rule](Coordinate-Systems-and-Hierarchies) (pre-fix behavior parked the child at (8, 10, 0)) |
| `test_child_of_moving_plain_parent_holds_world_position` | A **non-physics** parent moved by a script each tick — the plain-hierarchy branch of `compute_world_affine`, which no other pipeline test reaches: the child's world position is physics-owned and held to 1 mm while only its local spelling grows, and the run crosses the child's 0.5 s sleep onset mid-test. The script attaches only after a 200 ms warm-up, because the child's authoritative pose locks at [spawn-processing time](Coordinate-Systems-and-Hierarchies) |
| `test_transform_driven_kinematic_platform_carries_dynamic_rider` | A kinematic platform driven by user-"script" `Transform` writes at 1.5 m/s — the [`TransformDriven` path](bolt-bevy-Systems) — carries an **unparented** dynamic crate by friction alone. The scene is deliberately horizontal: a rising platform can fake a pass pre-fix (teleport → depenetration shove), while sideways carry has no mechanism but velocity-honest friction (pre-fix the crate sat at exactly x = 0.000). The gate (crate.x > 0.5) sits between that and the μ-limited prediction: Jolt's default μ = 0.2 makes the crate friction-limited (a = μg ≈ 1.96 m/s², ≈ 0.93 m after 1 s), and 0.837 m measured = 0.93 × tick quantization. Also asserts friction can accelerate but never let the crate lead, and reads the synced `LinearVelocity` back as a second signal |
| `test_transform_driven_platform_halts_when_script_stops` | The other half of the [`TransformDriven` design](bolt-bevy-Systems): velocity persists until re-issued, so the per-tick drive must decay it to zero once the script stops editing. A platform slides at 1.5 m/s for half a second of simulated time (a `Local<f32>` stopwatch on `Time<Fixed>` — stop time in simulated ticks, immune to wall-clock jitter), then hands off; velocity must decay to ~0 and the platform must not drift for a full second after. The 0.5 s stop is deliberate: one second of updates covers ~0.9 s of ticks, so the halt lands strictly inside the *first* advance window — stopping at 1.0 s would land the halt early in the second window and read legitimate motion as drift |
| `test_transform_driven_kinematic_tracks_a_moving_parent_frame` | The test that found the transform-mirror laundering bug ([the single-writer fix](bolt-bevy-Systems)): a dynamic parent drifts at 1 m/s on the velocity path, and its kinematic child — parented 2 m off, deliberately no contact — rises via local `Transform` edits at 0.5 m/s. After 1 s the child's world x must track the parent's *current* x within 2 cm while its y rises: its entire world motion is the composed target frame (parent frame × local), nothing else. The gate is generous on purpose — the correct (Jolt-fresh) frame is sub-millimeter, a `GlobalTransform`-derived frame would lag a full update (~100 mm of parent drift at this test's 100 ms manual batches — the gate is coupled to that pacing and would need tightening under real-time ~16 ms frames) and fail: the parent's drift drops out of the target, the x-gate catches the lag, and the accompanying upward runaway is the y-side symptom. The other classic mistake — the entity's own Jolt pose as the target — freezes the child and trips the rise precondition. And the pre-fix drive (sync mirroring the Jolt pose back into the local) neither rises nor tracks. Preconditions assert the parent really moved (> 0.8 m; default damping observes ~0.87 m) and the child really rose (y > 12.2), so neither branch can pass vacuously. Also re-pins that a moving, unmarked dynamic body is never bothered by the per-tick system |

**`despawn_quiet.rs`: pinning an absence.** The tier's newest file asserts a *nothing*: despawning a physics entity must log **zero warnings**. That's harder than it sounds — the warnings travel through the `log` facade, and `MinimalPlugins` carries no `LogPlugin`, so in an ordinary test they vanish unheard. The suite installs a capturing `log::Log` implementation (a `Once`-guarded global logger with thread-local sinks, since `cargo test` runs tests as parallel threads of one process), despawns a dynamic box and a static box, and asserts the captured buffer stays empty both times. It exists because the [`Remove` observers](bolt-bevy-Systems) once used plain `remove`, which warns when its queued command applies after the despawned entity is already gone; the observers now use `try_remove`, and this file turns "no warnings" from a hope into a CI-enforced contract.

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

## Under All Three Tiers: AddressSanitizer

The tiers above are vertical: each one looks at the code from a different altitude. AddressSanitizer (ASan) is horizontal — a net stretched underneath all of them — and it gets its own CI job (the [asan job](CI-Pipeline); that page has the mechanics) because it catches the one bug class no tier can see.

**What ASan is.** A memory-error detector built into the compiler toolchain — *not a crate*: nothing is added to `Cargo.toml`, it's a compiler flag. Compiling with it enabled instruments every memory access to check validity — a museum where every exhibit has an invisible tripwire. Trip a wire and you learn immediately, at the exact line, with stack traces that narrate the memory's life story: allocated *here*, freed *there*, used wrongly *now*. The bug classes it reports — heap-use-after-free, double-free, buffer overflows — are precisely the ones that otherwise manifest as "crashes elsewhere, later, or never."

**Why Bolt specifically cares.** Rust's memory-safety guarantees stop at the [FFI boundary](Glossary). The bug class the [issue #3](https://github.com/ItsPouria/bolt/issues/3) soundness work fixed ([Architecture](Architecture) has the story) — destroying a Jolt body twice → C++ heap corruption — has *no Rust-visible symptom*: no panic, no error return, nothing any of the three tiers could assert on. Tier 1 white-boxes internals, tier 2 pins the public contract, tier 3 watches `Transform`s — all three assert on *values*, and all three would keep passing while memory corrupts underneath. For a crate whose selling point is soundness around a C++ runtime, ASan is the tool that extends checking across the boundary. In CI it runs `bolt-core`'s suite — the bolt-core half of tier 1 plus all of tier 2 — which is where the boundary lives.

**How the CI job instruments both sides.** `RUSTFLAGS="-Zsanitizer=address"` covers the Rust side. `CFLAGS`/`CXXFLAGS="-fsanitize=address -fno-omit-frame-pointer"` flow through joltc-sys's CMake build (the cmake crate initializes `CMAKE_*_FLAGS` from those environment variables at configure time), so Jolt's C++ compiles instrumented too — and both sides share rustc's ASan runtime at link time, which is what makes the net seamless across the boundary. LeakSanitizer is on by default on Linux whenever ASan is enabled, so a clean test exit doubles as a leak check: bolt-core's teardown tests (a world dropped with live bodies, the mixed-body-type teardown suite) are leak tests whether they intend to be or not.

**"A green run proves nothing until you verify instrumentation."** A sanitizer job that silently isn't instrumenting is a green checkmark over nothing, so the job's effectiveness was verified, not assumed:

1. `-fsanitize=address` confirmed present in CMake's generated `flags.make` — for **both** the Jolt and the JoltC targets (instrumenting the wrapper without the engine would leave the boundary unguarded).
2. ~2,887 `__asan` symbols in the compiled `libJolt.a`, including undefined references to `__asan_report_load4/8/16` — proof the C++ genuinely *calls* the sanitizer, not merely compiled near it.
3. `ASAN_OPTIONS=verbosity=1` shows the runtime active inside the test process.

With instrumentation confirmed, all 67 `bolt-core` tests ran green under the sanitizer (59 in-crate unit tests plus the 8 external tier-2 tests). If you ever touch this job's flags, re-run that chain — the ethos generalizes: trust a detector only after you've watched it fire.

**What it costs.** Roughly 2× runtime and 2–3× memory, in a compilation entirely separate from the normal build. That's why it's a dedicated CI job with its own cache slot and never flags on the default build — the [CI page](CI-Pipeline) documents the job's shape and its two quirks (the explicit host `--target` that keeps proc-macros uninstrumented, and nightly as a visitor rather than a migration).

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
- New `unsafe` or a new **teardown/lifecycle path**? Write it in the tier it belongs to — and remember CI double-checks `bolt-core`'s whole suite under [AddressSanitizer](#under-all-three-tiers-addresssanitizer): exercise the dangerous lifecycle and the net checks the memory underneath.

---

## Where to next

- [The Physics World](bolt-core-World): the internals tier 1 white-boxes.
- [Systems](bolt-bevy-Systems): the pipeline tier 3 exercises.
- [CI Pipeline](CI-Pipeline): every job that runs all of this on each push, and why each exists.
- [Debugging & Performance: A WSL Case Study](Debugging-Performance-WSL): the bench in action.
