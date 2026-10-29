# CI Pipeline

Every push to `master`, every pull request against it, and every manual `workflow_dispatch` runs [`.github/workflows/ci.yml`](https://github.com/ItsPouria/bolt/blob/master/.github/workflows/ci.yml): six jobs, in parallel, each guarding a different way for a regression to slip in. This page documents what each job does and, more importantly, *why it exists* — the bug class it catches. The theme throughout: Bolt's invariants are enforced as machine-checkable properties, never as conventions reviewers are trusted to remember.

| Job | What it guards | Timeout |
|---|---|---|
| `fmt` | Formatting drift | 10 min |
| `dep-guard` | The [two-crate architecture](Architecture), via the dependency graph | 15 min |
| `clippy` | Lint regressions (`-D warnings`) | 60 min |
| `docs` | Broken intra-doc links | 30 min |
| `test` | Behavior — all three [test tiers](Testing-Strategy) | 60 min |
| `asan` | Memory safety across the [FFI](Glossary) boundary | 30 min |

---

## Workflow-level design

**Superseded runs cancel themselves.**

```yaml
concurrency:
  group: ${{ github.workflow }}-${{ github.ref }}
  cancel-in-progress: true
```

Every run belongs to a group named after the workflow and its ref (the branch or PR). Push three commits in quick succession and the first two runs are cancelled the moment the third starts: they were testing code that no longer exists, so letting them finish would burn runners and delay the only feedback that matters — the newest commit's.

**Least privilege by default, one documented widening.**

```yaml
permissions:
  contents: read
```

The workflow grants read-only access and every job inherits it. Exactly one job widens the grant: `test` adds `checks: write`, with a comment in the file explaining why — it publishes the JUnit report as a PR check via `action-junit-report`. The asymmetry is deliberate: a misbehaving third-party action anywhere in the workflow can, at worst, read the checkout — it cannot release, comment, or push. The one job that genuinely needs to create check runs gets exactly that, and the justification lives next to the grant, not in a wiki only.

**`--locked` on every cargo invocation.** `clippy`, `docs`, `dep-guard`'s `cargo tree`, `test`'s `nextest run`, `asan`'s `cargo test` — all carry `--locked`. CI therefore verifies exactly the dependency set committed in `Cargo.lock`. Without the flag, cargo would quietly re-resolve dependencies whenever `Cargo.toml` and `Cargo.lock` disagreed, and CI would pass a build nobody ever committed. With it, that skew is a hard error at the commit that introduced it.

**Per-job timeouts.** Ten minutes (`fmt`) up to sixty (`clippy`, `test`), each declared on its job. A wedged job — stalled download, deadlocked test — fails its own run instead of squatting on a runner for GitHub's 6-hour default. The budgets also document expectations: when a job that always finished in ten minutes starts flirting with its thirty, that is a regression worth investigating, not a number to bump.

**The Bevy system libraries.** `clippy`, `docs`, and `test` all begin with:

```bash
sudo apt-get update && sudo apt-get install -y pkg-config libx11-dev libasound2-dev libudev-dev libwayland-dev libxkbcommon-dev
```

These are Bevy's Linux system dependencies: X11 and Wayland client libraries (windowing), ALSA (audio), udev (device hot-plug), plus `pkg-config` so the build can locate them. Any job that *compiles the workspace* needs them, because `bolt-bevy` depends on Bevy with default features. The jobs that don't compile skip the step — `fmt` only parses sources and `dep-guard` only reads the dependency graph — and so does `asan`, because it tests only `bolt-core`, which has zero Bevy dependencies (not luck; the same invariant `dep-guard` enforces below).

**Rust caching where it pays.** The four compile-heavy jobs use `Swatinem/rust-cache@v2`. The `asan` job overrides the key (`key: asan`) so its nightly-plus-sanitizer artifacts get their own cache slot and cannot mix with what the stable jobs cached.

---

## `fmt`: the first feedback, for free

```bash
cargo fmt --all -- --check
```

No APT packages, no cache, a 10-minute budget — and it finishes in well under a minute, because `rustfmt` neither compiles the crates nor touches the network. `--check` means "fail if anything is unformatted" rather than rewriting files. Running this alone and first is a deliberate order: formatting is the cheapest possible feedback, and a contributor shouldn't wait for a 60-minute compile to hear about a stray space. It also settles style by machine, so review diffs stay about substance.

## `dep-guard`: the architecture as a graph property

Bolt's most important design rule is the [two-crate boundary](Architecture): `bolt-bevy` translates Bevy into `bolt-core`'s vocabulary and must never touch Jolt directly, and `bolt-core` must stay engine-agnostic. The usual fate of such rules is to live in a CONTRIBUTING file and erode one "just this once" at a time. This job makes them properties of the dependency graph that a merge cannot violate. Both guards fail closed and both are explained in detail below; first, what each one pins.

**Guard 1 — `bolt-bevy` must not depend directly on `rolt`/`joltc-sys`.**

```bash
set -euo pipefail
tree=$(cargo tree -p bolt-bevy --edges normal,build,dev --depth 1 --locked)
if grep -E '── (rolt|joltc-sys)[^ ]* v[0-9]' <<< "$tree"; then
  echo "::error::bolt-bevy must not depend directly on rolt/joltc-sys (any edge kind)"
  exit 1
fi
```

This is the permanent enforcement of the [escape-hatch removal](bolt-bevy-Wrapper-and-Plugin): `rolt` exposes destructive Jolt operations as safe `&self` methods, so a direct dependency would re-open the door the [issue #3](https://github.com/ItsPouria/bolt/issues/3) soundness work closed. Note what `--depth 1` encodes: a *direct* edge is the violation. The legitimate transitive path (bolt-bevy → bolt-core → rolt) — Bolt's whole [translate-and-delegate](Architecture) design — doesn't appear at depth 1, which is exactly right: the guard forbids the shortcut, not the architecture.

**Guard 2 — `bolt-core` must have zero Bevy dependencies.** Same shape, grepping for `bevy` instead: `cargo tree -p bolt-core` must show no `bevy*` crate on any of the three edge kinds. The [engine-agnostic claim](Overview-and-Setup) — core is usable standalone with any ECS or renderer, which the [headless benchmark](Testing-Strategy) exercises — holds only while core's manifest stays Bevy-free, *including* dev and build edges: "just a dev-dep for the tests" is where re-coupling sneaks in first, and the guard refuses it the same as a normal dependency.

**Three details in the guards, each earned:**

- **They fail closed.** `tree=$(cargo tree …)` runs under `set -euo pipefail`: if `cargo tree` itself errors — a failed git fetch of `rolt`, a manifest/lockfile skew — the assignment fails and aborts the step. Written as a pipeline (`cargo tree | grep …`), a dead `cargo tree` would emit nothing, `grep` would match nothing, and the guard would *pass silently*. A guard that can silently not-run is worse than no guard: it lends the confidence of protection without the protection.
- **`--edges normal,build,dev`, not `--all`.** The job's comment explains it: `all` also includes *feature* edges, which render as `name feature "x"` lines with no version — lines that would slip past the version-anchored pattern. Restricting to the three dependency edge kinds keeps every line the pattern must judge a versioned dependency entry.
- **The `── ` anchor.** `cargo tree` draws entries with `├── ` or `└── `, both containing `── `, so anchoring on that prefix matches only dependency *entries*. The pattern `bevy[^ ]*` then catches the whole `bevy*` family (`bevy_ecs`, `bevy_transform`, …) and `rolt-*` subcrates, while a crate whose name merely *contains* "bevy" without starting with it can't false-positive.

## `clippy` and `docs`: zero-tolerance lints, navigable docs

**Clippy runs maximal and merciless:**

```bash
cargo clippy --workspace --all-targets --all-features --locked -- -D warnings
```

`-D warnings` is the discipline in one flag: every clippy lint is a hard error, so warnings cannot accumulate into wallpaper nobody reads. The scope is maximal on purpose — `--all-targets` lints test and example code too (test code rots like any other code), and `--all-features` leaves no feature-gated path unlinted. The crates add their own lints at the source: `#![warn(clippy::undocumented_unsafe_blocks)]` in both `lib.rs` files, which CI's `-D warnings` escalates, so every `unsafe` block must carry a [SAFETY comment](Glossary) or the merge is refused.

**Docs fail on broken links:**

```bash
RUSTDOCFLAGS="-D warnings" cargo doc --workspace --no-deps --locked
```

rustdoc emits warnings for broken intra-doc links — a `[PhysicsWorld]` pointing at something renamed or removed. Left alone they pile up and the docs quietly rot; with `-D warnings` the job fails and the dead link is fixed at the commit that broke it. (The README's development guide points contributors at this exact command: "CI enforces this.") `--no-deps` keeps rustdoc on Bolt's own crates instead of building documentation for the entire dependency tree.

## `test`: nextest, JUnit, and the PR check

```bash
cargo nextest run --workspace --all-targets --profile ci --locked
```

cargo-nextest is installed via `taiki-e/install-action@v2` (prebuilt binaries — no compile wait), and `--profile ci` selects a profile defined in the repo's shared [`.config/nextest.toml`](https://github.com/ItsPouria/bolt/blob/master/.config/nextest.toml):

```toml
[profile.ci]
# Don't repeat a failing test's output live and in the final summary.
failure-output = "immediate-final"

[profile.ci.junit]
# Written under target/nextest/ci/ by the `ci` profile.
path = "results.junit.xml"
```

The JUnit file lands at `target/nextest/ci/results.junit.xml` and feeds two steps, both guarded by `if: always()`:

1. **`actions/upload-artifact@v4`** uploads it as the `test-results-junit` artifact. `if: always()` because results are most valuable when the run is red; `if-no-files-found: error` because a future configuration change that silently stops producing the report should fail loudly, not archive emptiness.
2. **`mikepenz/action-junit-report@v4`** publishes the same file as a PR check named **Test Report** with a detailed summary — per-test outcomes visible on the PR without opening logs. This step is the reason the `test` job holds `checks: write`, the workflow's single documented permission widening.

## `asan`: memory safety across the FFI boundary

The `test` job asserts on behavior; it cannot see memory corruption. `bolt-core` wraps a C++ runtime, and the bug class the normal tests are blind to is heap corruption on the other side of the [FFI boundary](Glossary) — the double-destroy class the [issue #3](https://github.com/ItsPouria/bolt/issues/3) work fixed, which corrupts Jolt's C++ heap with no panic and no Rust-visible error. This job runs bolt-core's suite under AddressSanitizer with **both sides of the boundary instrumented**:

```yaml
env:
  CFLAGS: "-fsanitize=address -fno-omit-frame-pointer"
  CXXFLAGS: "-fsanitize=address -fno-omit-frame-pointer"
  RUSTFLAGS: "-Zsanitizer=address"
run: cargo +nightly test -p bolt-core --locked --target x86_64-unknown-linux-gnu
```

`RUSTFLAGS` covers the Rust side; `CFLAGS`/`CXXFLAGS` flow into Jolt's CMake build (joltc-sys uses the cmake crate, which initializes `CMAKE_*_FLAGS` from those environment variables at configure time), so `libJolt.a` itself compiles instrumented and shares rustc's ASan runtime at link time. LeakSanitizer comes along free on Linux (on by default with ASan): clean test exits double as leak checks for the teardown tests.

What ASan *is*, why a soundness-first FFI crate needs it, the verification chain that proved the instrumentation real (a green run proves nothing until you verify instrumentation), and the costs — that story is told once, on [Testing Strategy](Testing-Strategy). This page sticks to the job's two deliberate quirks:

**The `--target` names the host triple on purpose.** With no explicit target, cargo applies `RUSTFLAGS` to *every* compilation it drives — including host-only artifacts: proc-macros and build scripts, which must be compiled for and then *executed on* the build machine itself. Bolt's tree contains both (the job's comment names bindgen and paste), and rustc refuses to build a sanitizer-instrumented proc-macro: `building proc macro crate with sanitizers enabled is not supported`. The job would die in dependency code before ever reaching Bolt's own tests. Passing an explicit `--target` switches cargo into host/target mode: `RUSTFLAGS` then apply only to the *target* artifacts — the code under test — while host artifacts compile clean. The triple used is the host's own (`x86_64-unknown-linux-gnu`), so nothing is cross-compiled; the split exists purely so instrumentation stops at the target/host line.

**Nightly is a visitor, not a migration.** `-Zsanitizer` is an unstable flag: it exists only on the nightly compiler, so this job installs nightly (`dtolnay/rust-toolchain@nightly`) and invokes `cargo +nightly`. It is the only job in the workflow that names a toolchain at all — every other job uses the runner's stable default, and the repo pins no `rust-toolchain.toml`. Installing a toolchain via rustup (or a GitHub Action) never *migrates* a project: without a toolchain override file, stable stays the default everywhere else, which is exactly how this job wants it — nightly is a tool this one job borrows, not a direction the project moves.

**Why a separate job, never the default.** Instrumentation costs roughly 2× runtime and 2–3× memory in a compilation entirely separate from the stable build. Hence the shape: its own job, its own cache slot (`key: asan`), its own 30-minute budget — and no sanitizer flags anywhere near the builds developers run daily.

---

## Where to next

- [Testing Strategy](Testing-Strategy): the tiers `test` runs, and the full AddressSanitizer story — what it detects, why Bolt's FFI makes it matter, and how instrumentation was verified.
- [Architecture](Architecture): the two-crate boundary `dep-guard` enforces permanently.
- The [README's testing guide](https://github.com/ItsPouria/bolt#-testing--development-guide): local equivalents of every command on this page.
