# Shapes & Layers: `shapes.rs`, `layers.rs`, and `init.rs`

Three small modules complete `bolt-core`. Together they answer three questions the [physics world](bolt-core-World) asks at construction and spawn time:

- **`shapes.rs`** answers *what shape is this body?* (the validating geometry factory)
- **`layers.rs`** answers *which bodies can collide with which?* (the collision filter table)
- **`init.rs`** answers *is the C++ engine ready to run at all?* (the one-time bootstrap)

---

## Part 1: the Geometry Factory (`shapes.rs`)

The module doc comment states the contract every factory function follows:

> 1. Rejects non-finite or non-positive dimensions up front (Jolt asserts on invalid input in debug builds, which would abort the process).
> 2. Delegates to the corresponding `JPC_*ShapeSettings_Create` C call.
> 3. Frees the error string Jolt may allocate, so no C++ memory leaks.
> 4. Returns the raw, reference-counted shape pointer on success, or `None` if the shape could not be built.

Point 1 is the important design choice: Jolt is a C++ library that **asserts** (aborts the process) on bad geometry in debug builds. A user typing `half_extents: Vec3::splat(-1.0)` should get a logged error, not a dead process, so every dimension is validated *before* crossing the [FFI](Glossary) boundary, and failure is reported as `None` rather than a typed error (callers of an engine-agnostic crate decide for themselves whether and how to log).

### `ShapeSpec`

```rust
#[derive(Clone, Debug, PartialEq)]
pub enum ShapeSpec {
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

Four primitives, all dimensions in meters. Two details worth knowing:

- **`Box` uses half-extents**: distances from the center to each face, so total width/height/depth are exactly *twice* the values. (A `Vec3::splat(0.5)` box is a 1 m cube.)
- **`Capsule` and `Cylinder` are aligned along the local Y axis**, and a capsule's total height is `(half_height * 2.0) + (radius * 2.0)`: the cylinder *plus* the two hemispherical caps. `half_height` excludes the caps.

This is the engine-agnostic input vocabulary of the factory: bolt-bevy's `Collider` component is its [mirror type](Architecture), and the boundary conversion *bakes entity scale into these numbers* ([see how](bolt-bevy-Components)). Nothing downstream rescales them; these are the final dimensions.

### Building: `create()`

```rust
pub(crate) fn create(&self) -> Option<*mut JPC_Shape> {
    ensure_jolt_initialized();
    match self {
        ShapeSpec::Box { half_extents } => create_box_shape(*half_extents),
        ShapeSpec::Sphere { radius } => create_sphere_shape(*radius),
        ShapeSpec::Capsule {
            half_height,
            radius,
        } => create_capsule_shape(*half_height, *radius),
        ShapeSpec::Cylinder {
            half_height,
            radius,
        } => create_cylinder_shape(*half_height, *radius),
    }
}
```

Calls `ensure_jolt_initialized()` to ensure Jolt's global factory and allocators are initialized even if shapes are built ahead of `PhysicsWorld::new`, then dispatches to the four `pub(crate)` constructors. `create` itself is `pub(crate)` so raw `joltc-sys` shape pointers stay inside `bolt-core`. A representative constructor is `create_box_shape`:

```rust
pub(crate) fn create_box_shape(half_extents: Vec3) -> Option<*mut JPC_Shape> {
    let min_extent = half_extents.min_element();
    if !half_extents.is_finite() || min_extent <= 0.0 {
        return None;
    }

    let mut shape: *mut JPC_Shape = ptr::null_mut();
    let mut err: *mut JPC_String = ptr::null_mut();

    let settings = JPC_BoxShapeSettings {
        HalfExtent: JPC_Vec3 {
            x: half_extents.x,
            y: half_extents.y,
            z: half_extents.z,
            _w: 0.0,
        },
        // Clamped down so thin boxes (< 0.05 m) pass Jolt's convex-radius
        // check. The clamp is intentionally inclusive: a 0.03 m half-extent
        // yields a convex radius of exactly 0.03 m. The thin-shape tests
        // below pin this boundary (radius == smallest dimension) as accepted
        // behavior.
        ConvexRadius: DEFAULT_CONVEX_RADIUS.min(min_extent),
        ..Default::default()
    };

    // SAFETY: `settings` is fully initialized, and `shape`/`err` are valid
    // out-pointers. Jolt either populates `shape` or allocates an error
    // string into `err`, which we free below.
    unsafe {
        if JPC_BoxShapeSettings_Create(&settings, &mut shape, &mut err) {
            Some(shape)
        } else {
            extract_jolt_error(err);
            None
        }
    }
}
```

Anatomy of the FFI call:

- **Validation first** (`is_finite` catches NaN/∞; `min_extent <= 0.0` catches zero and negative extents).
- **Out-pointers**: the C API receives `&mut shape` and `&mut err`: "return slots" it fills in. Either a shape pointer or an error string comes back, never both.
- **The SAFETY comment** justifies three things: the settings struct is fully initialized (no uninitialized C++ reads), the two out-pointers are valid write targets, and the error path frees the string (see below).
- **`ConvexRadius: DEFAULT_CONVEX_RADIUS.min(...)`**: box and cylinder apply up to a 0.05 m convex radius (clamped down to the smallest extent/radius for thin primitives so Jolt's `min_extent >= ConvexRadius` invariant holds), slightly rounding edges to improve collision-detection stability (sharp edges are a classic source of jitter and solver instability). The constant is `DEFAULT_CONVEX_RADIUS: f32 = 0.05`, and the clamp is intentionally **inclusive** — a 0.03 m half-extent yields a convex radius of exactly 0.03 m, which Jolt accepts. Before the clamp, any dimension under 0.05 m failed shape construction outright; `test_create_thin_box_and_cylinder_shapes_succeed` pins the boundary with a 1.0 × 0.01 × 1.0 m box and a 0.01/0.02 m cylinder, both of which must build.

Validation strictness varies per shape, matching what Jolt will accept:

| Shape | `radius` | height |
|---|---|---|
| `Box` | n/a | each half-extent: finite **and strictly positive** |
| `Sphere` | finite, **strictly positive** | n/a |
| `Capsule` | finite, **strictly positive** | `half_height`: finite, **non-negative** (0 = a sphere, allowed) |
| `Cylinder` | finite, **strictly positive** | `half_height`: finite, **strictly positive** |

(These rules are each pinned by unit tests; e.g. a capsule with negative `half_height` returns `None`, but `half_height = 0.0` succeeds.)

### The ownership contract of the shape pointer

The module docs are explicit, and this is the contract `spawn_body` depends on:

> On success, the returned `JPC_Shape` pointer carries a single reference. The caller must either transfer ownership to a body (via `JPC_BodyCreationSettings`, after which Jolt manages the reference) or release it explicitly with `JPC_Shape_Release` to avoid leaking the C++ allocation.

Jolt shapes are **reference-counted** C++ objects: creating one hands you reference #1; adding it to a body makes Jolt take its own reference. That's why [`spawn_body`](bolt-core-World) calls `JPC_Shape_Release(shape_ptr)` immediately after `CreateAndAddBody`: it's handing Jolt *its* copy of the responsibility, not freeing the shape the body now uses. The unit tests release their shapes directly for the same reason: a test-constructed shape has exactly one reference, and releasing it drops the object cleanly.

### `extract_jolt_error`: no leaked C++ strings

```rust
/// # Safety
/// If `err` is non-null, it must point to a valid `JPC_String` allocated by
/// Jolt. The string is deleted here; the pointer must not be used afterwards.
unsafe fn extract_jolt_error(err: *mut JPC_String) -> String {
    if err.is_null() {
        return "unknown Jolt error".to_string();
    }

    // SAFETY: The caller guarantees `err` is a valid `JPC_String`. We copy the
    // bytes into an owned Rust String and then delete the allocation.
    unsafe {
        let c_str = std::ffi::CStr::from_ptr(joltc_sys::JPC_String_c_str(err));
        let message = c_str.to_string_lossy().into_owned();
        joltc_sys::JPC_String_delete(err);
        message
    }
}
```

Jolt allocates a C++ string to describe each failure. This helper copies it into an owned Rust `String`, then deletes the C++ original; without this, every failed shape creation would leak. The diagnostics are consumed internally ("callers … decide for themselves whether (and how) to log"), and a null pointer yields the fallback `"unknown Jolt error"`. Both behaviors are unit-tested, including a test that makes Jolt allocate a *real* error string and verifies it round-trips and is freed.

---

## Part 2: Who Collides With Whom (`layers.rs`)

### The problem layers solve

A physics engine with 10,000 bodies cannot check every body against every other body every frame; that's ~50 million pairs. Instead it uses **layers** as a cheap pre-filter: each body is tagged with a small integer, and tables say which tags interact. Jolt has two kinds:

- **Object layers** are a tag on each *body*: "I am static geometry" / "I am a dynamic object."
- **Broadphase layers** are a tag on each *acceleration structure* (see [broadphase](Physics-Concepts)). Bodies are filed into broadphase trees by their object layer, so a query can skip whole trees of bodies it can't possibly hit.

Two filter tables connect them. Bolt defines both kinds, two each:

```rust
pub const OBJECT_LAYER_STATIC: ObjectLayer = ObjectLayer::new(0);
pub const OBJECT_LAYER_DYNAMIC: ObjectLayer = ObjectLayer::new(1);
pub const NUM_OBJECT_LAYERS: u32 = 2;

pub const BROAD_PHASE_LAYER_STATIC: BroadPhaseLayer = BroadPhaseLayer::new(0);
pub const BROAD_PHASE_LAYER_DYNAMIC: BroadPhaseLayer = BroadPhaseLayer::new(1);
pub const NUM_BROAD_PHASE_LAYERS: u32 = 2;
```

### The three filters

`PhysicsWorld::new` passes three zero-sized structs to Jolt, each implementing one question the engine asks during simulation:

**1. `SimpleBroadPhaseLayer`: "which tree does this body file into?"**

```rust
impl BroadPhaseLayerInterface for SimpleBroadPhaseLayer {
    fn get_num_broad_phase_layers(&self) -> u32 {
        NUM_BROAD_PHASE_LAYERS
    }

    fn get_broad_phase_layer(&self, layer: ObjectLayer) -> BroadPhaseLayer {
        if layer == OBJECT_LAYER_STATIC {
            BROAD_PHASE_LAYER_STATIC
        } else {
            BROAD_PHASE_LAYER_DYNAMIC
        }
    }
}
```

Maps object layer → broadphase tree: statics into the static tree, everything else into the dynamic tree.

**2. `SimpleObjectVsBroadPhaseLayerFilter`: "may this body query that tree?"**

```rust
fn should_collide(&self, layer1: ObjectLayer, layer2: BroadPhaseLayer) -> bool {
    match layer1 {
        // Static objects only need to test against the dynamic tree
        OBJECT_LAYER_STATIC => layer2 == BROAD_PHASE_LAYER_DYNAMIC,
        // Dynamic objects test against both static and dynamic trees
        _ => true,
    }
}
```

| body layer ↓ vs tree → | STATIC tree | DYNAMIC tree |
|---|---|---|
| **STATIC** | ✗ | ✓ |
| **DYNAMIC / KINEMATIC** | ✓ | ✓ |

The optimization: two static bodies can never move relative to each other, so a static body never needs to check the static tree.

**3. `SimpleObjectLayerPairFilter`: "may these two body layers collide at all?"** (asked in [narrowphase](Physics-Concepts))

```rust
fn should_collide(&self, layer1: ObjectLayer, layer2: ObjectLayer) -> bool {
    !matches!((layer1, layer2), (OBJECT_LAYER_STATIC, OBJECT_LAYER_STATIC))
}
```

| A ↓ vs B → | STATIC | DYNAMIC |
|---|---|---|
| **STATIC** | ✗ | ✓ |
| **DYNAMIC** | ✓ | ✓ |

One rule: **static vs. static never collides** (two immovable objects can't interact). Everything else (dynamic/dynamic, dynamic/static, dynamic/kinematic) collides. Note that kinematic bodies share `OBJECT_LAYER_DYNAMIC`; Bolt's layer story is deliberately minimal until gameplay needs finer control (e.g. player-vs-environment masks).

All three filters are zero-sized structs; Jolt calls back into them through trait objects, and the actual `match` costs a compare. Their behavior is fully pinned by the unit test at the bottom of `layers.rs`, which asserts every cell of both tables above.

---

## Part 3: the `Once` Bootstrap (`init.rs`)

```rust
static JOLT_INIT: Once = Once::new();

/// Initializes the Jolt core (allocators, factory, types).
///
/// Idempotent: safe to call any number of times — only the first call does work.
/// Must run before any Jolt object is created.
pub(crate) fn ensure_jolt_initialized() {
    JOLT_INIT.call_once(|| {
        // SAFETY: Jolt's C-API global setup must run exactly once before any
        // other Jolt call. `Once` guarantees this is the one and only call.
        unsafe {
            JPC_RegisterDefaultAllocator();
            JPC_FactoryInit();
            JPC_RegisterTypes();
        }
    });
}
```

Jolt's C++ runtime needs three one-time global setup calls before *anything* else runs: register the memory allocator, initialize the type factory, register the shape/body types. Doing it twice is a bug; doing it zero times before any other Jolt call is a worse bug.

[`std::sync::Once`](Glossary) is the standard-library primitive for exactly this: `call_once` runs the closure at most one time process-wide, and, crucially, if two threads arrive simultaneously, one runs it while the other *blocks* until it finishes. So the function is idempotent (call it from every `PhysicsWorld::new`, every shape test, whatever) and concurrency-safe, with no `unsafe` in the synchronization itself. The one `unsafe` block's justification is simply the C API's own requirement, with `Once` discharging the "exactly once" half of the contract.

You never call this yourself: `PhysicsWorld::new` does it on line one, and the shape tests call it before constructing shapes.

---

## Where to next

- [The Physics World](bolt-core-World): the consumer of everything on this page.
- [Physics Concepts](Physics-Concepts): what broadphase and narrowphase actually do.
- [Components](bolt-bevy-Components): the Bevy-facing `Collider` that becomes a `ShapeSpec`.
