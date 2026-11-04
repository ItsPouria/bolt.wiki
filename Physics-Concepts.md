# Physics Concepts

The other pages explain Bolt's *code*. This one explains the *physics* the code is managing, the concepts a game programmer needs but rarely gets taught: motion types, velocities, CCD, sleeping, and what a physics "step" actually does inside Jolt. Each section ends with where the concept surfaces in Bolt's API.

---

## 1. The Simulation Step: what "running physics" means

A physics engine is a numerical integrator: it takes the state of every body (position, orientation, velocity) and advances it by a slice of time, `delta_time`. Between two rendered frames, "running physics" means executing this pipeline:

```
step(delta_time, collision_steps)
│
├─ for each collision substep (delta_time / collision_steps each):
│   ├─ 1. Apply forces & gravity        (integrate velocities)
│   ├─ 2. Broadphase                    (cheap: which pairs MIGHT touch?)
│   ├─ 3. Narrowphase                   (expensive: do these shapes REALLY touch?)
│   ├─ 4. Solver                        (resolve contacts & collisions)
│   └─ 5. Integrate positions           (apply final velocities)
└─ sleeping bodies skipped throughout
```

Two of those stages are jargon you'll see everywhere:

**Broadphase** is the cheap, coarse pass that answers *"which pairs of bodies might be touching?"* Every body is wrapped in a simple bounding volume and filed into an acceleration structure (a spatial tree; this is what Jolt's [broadphase layers](bolt-core-Shapes-and-Layers) subdivide). Two distant bodies' bounds don't overlap ⇒ the pair is discarded without ever looking at real geometry. What breaks without it: checking all N bodies against all others is ~N²/2 shape tests. At 10,000 bodies that's 50 million expensive queries per substep.

**Narrowphase** is the precise pass that takes the broadphase's shortlist and asks *"do these actual shapes intersect, and if so, exactly where and how deep?"* This produces the contact points the solver consumes. It's the expensive, per-shape-pair geometry math, which is why the broadphase exists to pre-filter it.

**Substeps / collision steps.** The step is split into `collision_steps` substeps, each running the full pipeline on a fraction of `delta_time`. More substeps = smaller time slices = more accurate stacking, less tunneling, more stable contact resolution, at proportionally more CPU. Bolt exposes this as `PhysicsConfig.collision_steps`, read per tick by `step_physics` ([why it's a per-tick knob, not a world property](bolt-bevy-Wrapper-and-Plugin)). The [headless benchmark](Testing-Strategy) takes it as its second CLI argument precisely so you can measure this trade-off (`hello_world` runs with 4).

**Fixed timestep.** Physics must advance by a *constant* `delta_time` (Bevy's `FixedUpdate` runs it at 64 Hz by default), not the frame's variable delta. Why: integrators are only stable/accurate for a known dt. A frame drop to 20 fps would otherwise make the next step 50 ms long, exploding stacked bodies through each other. With a fixed clock, a slow frame simply runs *more* physics steps (up to Bevy's catch-up limit) to simulate the same wall-clock time. `step_physics` reads `time.delta_secs()` from `Time<Fixed>` for exactly this reason, and Bolt's [test suite](Testing-Strategy) pins that a 1 ms time advance does *not* trigger a step.

---

## 2. Motion Types: `Dynamic`, `Static`, `Kinematic`

Every body is exactly one of these, chosen by the [`RigidBody`](bolt-bevy-Components) component:

| | `Dynamic` | `Static` | `Kinematic` |
|---|---|---|---|
| Affected by gravity & forces | ✅ | ❌ | ❌ |
| Pushed by collisions | ✅ | ❌ | ❌ |
| **Pushes other bodies** | ✅ | ✅ | ✅ |
| Infinite mass | ❌ | ✅ | ❌ (effectively, while driven) |
| Moved by | the simulation | never | **your code** (velocity, `Transform` edits, teleport) |
| Typical use | crates, debris, the player | terrain, floors, walls | elevators, moving platforms, doors |

The mental model: a **dynamic** body is a puppet of the simulation; a **static** body is part of the scenery; a **kinematic** body is animated by your code *but still participates in collisions*; it will shove dynamic bodies out of the way, which is why elevators and moving platforms are kinematic rather than just "a `Transform` animated in `Update`" (that would clip through everything).

Kinematics ignore gravity completely: [the test `test_kinematic_body_defies_gravity`](Testing-Strategy) spawns one at Y=10 and asserts it's *still exactly there* a simulated second later. All four doors of the movement family now work from Bevy — applied pushes, the family's fourth door, live at every layer on [#1](https://github.com/ItsPouria/bolt/issues/1): the [`ExternalForce`-family components](bolt-bevy-Components) applied by the pipeline's [ApplyForces stage](bolt-bevy-Systems) (and it would not reach kinematics anyway: Jolt ignores forces on non-dynamics). You drive kinematics by writing [`LinearVelocity`](bolt-bevy-Components) (change detection carries it into Jolt), or by editing the `Transform` — which a kinematic no longer answers with a teleport but by claiming the [`TransformDriven`](bolt-bevy-Components) marker, handing the edit to the new [`move_transform_driven_kinematics`](bolt-bevy-Systems) system, which issues core's third door — [`move_kinematic`](bolt-core-World), *target pose over a time interval* → internally-set velocity — toward the ECS-derived pose every fixed tick. While the marker is held, the body's local `Transform` is user-authoritative: sync stops mirroring the physics pose into it, and the drive reads your intent directly. That's the difference between a platform that shoves riders by depenetration and one that actually carries them by friction; the ownership rules, the birth-tick discriminator, and why an edit lands on the same tick you make it (Bevy's auto sync point on the drive's ordering edge — not a one-tick marker chain) are on the [Systems page](bolt-bevy-Systems). The teleport itself remains reserved for dynamic and static bodies.

At the FFI level ([spawn_body](bolt-core-World)), the `BodyType` enum maps to Jolt's `JPC_MOTION_TYPE_{DYNAMIC,STATIC,KINEMATIC}`; motion type is baked into the body at creation and can't be changed without respawning.

---

## 3. Gravity and Velocities

**Gravity** is a global acceleration, not a per-body force: `Gravity(Vec3)` defaults to `(0.0, -9.81, 0.0)` (Earth, meters per second squared), and the `apply_gravity` system pushes changes into Jolt when the resource is modified. A top-down game sets `Gravity(Vec3::ZERO)`; a space game might aim it somewhere weird. Only **dynamic** bodies respond to it.

**Linear velocity** is the body's speed and direction, in **meters per second**. 10 m/s ≈ 36 km/h; a 1 m cube crossing the screen at 10 m/s covers ten body-widths per second.

**Angular velocity** is rotational speed around each axis, in **radians per second** (2π rad/s = one full revolution per second). It's a `Vec3` whose *direction* is the rotation axis and whose *magnitude* is the speed (right-hand rule).

Both are plain [`LinearVelocity`/`AngularVelocity` components](bolt-bevy-Components) you read *and* write:

- **Writing** is how you set a body's velocity outright — an instant kick to a dynamic, a cruise speed for a kinematic: `apply_velocities` notices the `Changed` and pushes into Jolt before the next step. (For *contributing* a change instead of setting a state — force, torque, impulse — see [applied pushes](#applied-pushes-force-torque-impulse) below; the family is exposed at all three layers: [core's API](bolt-core-World), the [wrapper resource](bolt-bevy-Wrapper-and-Plugin), and the [push components](bolt-bevy-Components).)
- **Reading** gives ground truth: after `sync_transforms`, the components hold what the engine *actually* produced (a landed box reads `0.0`, not its launch velocity), because the write-back uses `bypass_change_detection` to stay invisible to the change-detection system.

### Applied pushes: force, torque, impulse

Velocity writes *set* a state; the push family — [`add_force`/`add_torque`/`add_impulse`](bolt-core-World) — *contributes* a change, the way physics textbooks do it. Three quantities, three units: force in **newtons**, torque in **newton-meters**, impulse in **newton-seconds**. The split to internalize is continuous versus one-shot:

- **Force and torque are one-step-lived.** They land in a per-body accumulator that Jolt clears at the end of every [`step`](bolt-core-World) — so a thrust, a wind zone, or a motor must re-issue every fixed tick, or the push silently stops after one step. Calls within one tick sum: two 4000 N forces integrate as one 8000 N push. (Bolt's [`ExternalForce`/`ExternalTorque` components](bolt-bevy-Components) hand that re-issue chore to the engine: presence is the re-issue.)
- **Impulse is a one-shot kick.** It skips the accumulator and changes velocity the *moment* it is called (`Δv = impulse / mass`), so a jump or an explosion is one call — nothing persists, nothing to re-issue. Because the kick lands at the center of mass, it pushes without spinning; conversely a pure torque spins without translating (its world-space vector is the spin axis, right-hand rule). (The [`ExternalImpulse` component](bolt-bevy-Components) makes one write one kick: it fires on change, then Bolt resets it to zero through change detection's blind spot.)

Both flavors wake sleeping bodies ([§5](#5-active-and-sleeping-bodies)), and both are dynamics-only — Jolt itself ignores the entire family for static and kinematic bodies, so aiming a force at a platform isn't a crash or a glitch, just a silent no-op.

One layer boundary, stated plainly now that every layer exists: the push family is live at all three of them. [bolt-core](bolt-core-World) owns the physics contract — accumulator, wake, refusal semantics. [bolt-bevy's `PhysicsWorld` resource delegates](bolt-bevy-Wrapper-and-Plugin) all three calls raw: `ResMut<PhysicsWorld>` plus a [`JoltBody`](bolt-bevy-Components) handle, no change detection involved — the handle-level door for code that holds the resource directly. And the *component* layer — the door this page's sibling sections build toward — turns the family into ECS vocabulary: the [`ExternalForce`/`ExternalTorque`/`ExternalImpulse` components](bolt-bevy-Components) carry pushes as plain component data, and the pipeline's [ApplyForces stage](bolt-bevy-Systems) re-issues the continuous pair every fixed tick and fires the impulse once per write. Component writes are the recommended door; the delegates remain underneath it.

### Damping: velocity that decays on its own

Real crates don't slide forever: **damping** is a per-body drag that bleeds velocity over time. Jolt applies it as a simple exponential decay — `dv/dt = −c·v`, which integrates to `v(t) = v₀·e^(−d·t)` for linear velocity and `ω(t) = ω₀·e^(−d·t)` for spin. The unit is **inverse seconds** (the coefficient is a rate, not a force), and the law is scale-free: every second, a body retains `e^(−d)` of its speed.

Two values cover most gameplay decisions:

- **The default `0.05`** (Jolt's own, and Bolt's): gentle. After half a second a body retains `e^(−0.025)` ≈ **97.5%** of its speed — enough to settle stacks and stop endless micro-sliding without visibly slowing anything.
- **`0.0`** disables damping entirely. Use it when gameplay math depends on velocities being exact: projectile arcs you compute by hand, aiming prediction, deterministic replays. Damping is a silent bias toward "slower than the formula says," so analytic code sets it to zero and applies its own drag if desired.

Two Bolt-specific rules:

- **Only dynamic bodies feel it.** Statics never move; kinematics are driven by your code and ignore it.
- **It's read once, at spawn** — unlike the velocity components above, which are a live write-back channel. [`LinearDamping`/`AngularDamping`](bolt-bevy-Components) are consumed when the body is created (they're fields of core's [`BodySpawn`](bolt-core-World)); mutating the component afterward does nothing until the body respawns, because Jolt's C API at Bolt's pinned revision exposes no runtime damping setter. Values must be **finite and non-negative**: negative damping would *add* energy, and the world rejects it at spawn rather than tripping Jolt's assert ([the contract](bolt-core-World)).

---

## 4. CCD: Continuous Collision Detection

**The problem (tunneling).** Discrete physics moves bodies in *jumps*: position at 16.6 ms ago → position now, with nothing in between. A bullet at 1000 m/s travels ~16.6 m per 60 Hz step. A 0.2 m wall between its old and new position is simply *skipped*: no overlap ever exists during a sampled instant, so no collision is ever detected. The bullet tunnels through. The same failure shows up (milder) as fast bodies visibly sinking a few centimeters into floors each frame.

**The fix.** CCD (*Continuous Collision Detection*) changes the motion quality of the body from `JPC_MOTION_QUALITY_DISCRETE` to `JPC_MOTION_QUALITY_LINEAR_CAST`: instead of testing where the body *is*, the engine tests the *swept volume* of its entire motion during the step and finds the first impact along the path, like a tiny raycast for the whole body. The cost is extra broadphase/narrowphase work per moving CCD body, which is why it's an opt-in marker in Bolt, not a global default:

```rust
// spawn-time opt-in; read once by spawn_physics_bodies
commands.spawn((
    Transform::from_xyz(0.0, 5.0, 0.0),
    RigidBody::Dynamic,
    Collider::Sphere { radius: 0.5 },
    ContinuousCollision,          // ← this marker
));
```

Rules of thumb: CCD only matters for **dynamic** bodies (statics never move; kinematics are moved only by code and Bolt [silently downgrades](bolt-core-World) CCD for them), and it's read **once at spawn**. Enable it for projectiles and anything moving faster than a fraction of its own diameter per frame.

---

## 5. Active and Sleeping Bodies

Simulating 10,000 falling crates is expensive; simulating 10,000 crates *resting on the ground, not moving* should be free. That's **sleeping**: once a body's velocity stays below thresholds for a while, Jolt marks it inactive and skips it in every stage of the step; it keeps its position, wakes instantly on contact with an awake body, and costs ~nothing. This is why the [headless benchmark](Testing-Strategy) stacks bodies so they "collide, settle, and (eventually) sleep," a realistic workload: a benchmark of 1000 permanently-tumbling bodies would report numbers your game will never actually pay.

Bolt's window into this is `is_active(handle)` ("awake and simulated"):

```rust
/// Returns whether the body with the given ID is active (awake and
/// simulated) in Jolt.
///
/// Unknown, invalid, or already-destroyed IDs report `false`.
```

Uses: skip custom per-body logic for sleeping bodies, count "how much is actually simulating right now" for perf HUDs, or trigger "everyone's asleep, advance the cutscene" logic.

Three interactions worth knowing:

- **Teleporting wakes.** [`set_position_and_rotation`](bolt-core-World) passes `JPC_ACTIVATION_ACTIVATE`; a teleported body is force-awake (otherwise it might "move" while asleep and never re-collide).
- **Pushes wake.** [`add_force`, `add_torque`, and `add_impulse`](bolt-core-World) all activate a sleeping body — the impulse by an explicit `ActivateBodies` call inside Jolt's `BodyInterface`, force and torque through the `EActivation::Activate` default that JoltC's shim wrappers bake in. A push is a wake: no separate activation call is needed, so an explosion can fling a pile of sleepers in one tick. And the wake fires *before* Jolt looks at the value — even a zero-valued push wakes — which is exactly why Bolt's ECS appliers skip zero vectors before calling (a calm wind must not pin its holder awake). (Live at all three layers: [core](bolt-core-World), the [wrapper resource](bolt-bevy-Wrapper-and-Plugin), and the [push components](bolt-bevy-Components) applied by the [ApplyForces stage](bolt-bevy-Systems).)
- **Layer filters are why sleeping is safe**: a sleeping body still sits in the broadphase tree, so an awake body moving into its space wakes it. Sleep is an optimization of *work*, not an exclusion from *collision*.
- **In Bolt, a sleeping body's ECS mirror keeps updating.** `sync_transforms` keeps re-expressing a sleeping body's `Transform` every tick even though its Jolt pose is fixed — its *parent's* frame may be moving, and the local coordinates have to keep up. Only velocity mirroring stops when a body sleeps (the components read zero). One exception: a `TransformDriven` kinematic's local `Transform` is user-authored, so sync skips the re-expression for it entirely (the [single-writer rule](bolt-bevy-Systems)). The mechanics are on the [Systems page](bolt-bevy-Systems).

---

## 6. Units: the one convention Bolt never negotiates

Jolt is tuned for **meters, kilograms, seconds**. All Bolt surfaces follow: positions and half-extents in meters, linear velocity in m/s, angular velocity in rad/s, gravity in m/s², damping in 1/s. If your game world uses different units, convert *at the boundary* (scale your `Transform`s). Feeding centimeters into a meter-tuned solver makes stacking twitchy and tunnels likely, and no amount of substeps fully fixes wrong units.

---

## 7. Raycasts: asking the world a question

Everything above is about bodies the simulation moves; a **raycast** asks the world a question instead: *starting here, traveling this way — what would I hit first?* A ray is a segment (an origin plus a direction vector), and the answer is a single point of contact. Games use raycasts for line-of-sight tests, laser sights, mouse picking ("what did I click on?"), and ground detection under a character's feet.

Bolt exposes it as [`PhysicsWorld::ray_cast`](bolt-core-World), which returns the **closest** hit — or `None` if the ray misses everything. Three properties do most of the surprising:

- **The direction's length is the ray's length.** The direction is not normalized for you: its magnitude is the maximum distance the ray travels. A normalized direction casts a 1-meter ray; to probe 10 m along a unit vector `dir`, pass `dir * 10.0`.
- **Hits are reported as a fraction, not a distance.** `fraction` runs from 0.0 at the origin to 1.0 at the ray's far end; multiply it by the direction's magnitude to get meters. The impact point comes computed: `origin + fraction * direction`.
- **A ray that starts on or inside a body hits *that* body, at fraction 0.0.** The closest-hit rule then makes it permanent — nothing farther down the ray can ever be reported. This bit the `raycast_demo` example on its first run: a sphere firing from its own surface "hit" itself at 0.0 m forever, the ray rendering as a dot hugging the sphere while the crates went unreported. When casting from a character, camera, or muzzle, start the origin *past* your own geometry; the general remedy — a body filter excluding the shooter — is future work ([#9](https://github.com/ItsPouria/bolt/issues/9)).

The round trip back to the ECS is the [`user_data`](Glossary) payload doing its job: bolt-bevy stores `entity.to_bits()` in every body it spawns, so the struck entity is `Entity::from_bits(hit.user_data)`. A raycast is read-only — it wakes no one and advances nothing — so it is safe to fire between steps, from any system.

---

## 8. Determinism: same inputs, same outputs — on one machine

Replays, lockstep multiplayer, and golden-master tests all lean on one promise: run the simulation twice from the same initial state with the same inputs, and every body follows the identical trajectory. Bolt makes that promise *and documents its scope*, because the honest scope is narrower than the word "determinism" suggests.

**The guarantee:** two identically-constructed worlds, stepped identically, agree **bit-exactly** — every body's position and rotation compared with `assert_eq!`, not an epsilon (an approximate comparison would forgive exactly the last-bit divergence this guarantee is about). The scope is **same-process, same-machine, same-build**: replays, lockstep simulation, repeatable tests — anything on one fixed platform. Cross-machine or cross-platform agreement is explicitly **not** claimed: different CPUs and Jolt builds may take different SIMD paths, and floating-point results depend on which path runs. Even within one build, divergence is conceivable in principle — Jolt spreads each `step()` across a job system, and solver arithmetic is order-sensitive — which is why the guarantee is *tested*, not assumed.

**The probe.** [`bolt-core/tests/determinism.rs`](https://github.com/ItsPouria/bolt/blob/master/bolt-core/tests/determinism.rs) builds twin worlds — a static floor, a deliberately *crooked* 6-box tower (a perfectly symmetric stack can mask divergence), a sphere shot laterally into it, a spinning capsule — steps both side by side for 120 ticks (two simulated seconds of demolition), and asserts bit-exact transform agreement, body for body. It runs twice: once with `num_threads: 1` (the control) and once with `num_threads: 4` (the configuration that actually exercises Jolt's parallel solver). Fifty consecutive runs, zero flakes.

One configuration rule follows directly: **for reproducible results, pin `num_threads` to a fixed count rather than `-1`.** `-1` means one worker per logical core ([`WorldConfig`](bolt-core-World)), so the thread count — and with it, formally, the outcome — becomes a property of whatever machine runs the replay. Pin the count, and any machine can reproduce it.

One tie-back to [§3](#3-gravity-and-velocities): damping is part of the replayed state, so a replay is only bit-exact if bodies are re-spawned with the same damping values — one more reason analytic code prefers `0.0`.

---

## Where to next

- [The Physics World](bolt-core-World): `step()` and friends at the code level.
- [Components](bolt-bevy-Components): motion types and CCD as user-facing components.
- [Testing Strategy](Testing-Strategy): measuring real step cost with the headless bench.
