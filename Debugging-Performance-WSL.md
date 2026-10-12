# Debugging & Performance: A WSL Case Study

This page documents a real debugging session from Bolt's development, kept as a case study because the *method* is more valuable than the conclusion: **a physics engine integration has two expensive parts — simulation and rendering — and when the frame rate tanks, the first job is figuring out which one is actually guilty.** The initial suspect here was physics. Physics was innocent.

---

## 1. The Symptom

Running the `hello_world` example on WSL2 (Windows Subsystem for Linux with WSLg GUI support):

- **12–18 fps** in a scene with a few dozen shapes.
- The natural conclusion: "the physics engine is slow" — it's the newest, most suspicious code in the project.

## 2. Step One: Isolate the Simulation — the Headless Bench

The first move is to take the renderer out of the equation entirely. Bolt has a tool built for exactly this: the [headless benchmark](Testing-Strategy), which drives `bolt-core` directly — no window, no GPU, no Bevy App:

```bash
cargo run --release -p bolt-examples --bin headless_bench -- 1000 1
```

This simulates **1000 dynamic bodies** (twenty times the example's population) and prints the cost per physics step as a share of a 16.6 ms frame budget. The result:

> **~2% of a 16.6 ms frame.**

Read that carefully: the *entire physics simulation* of twenty times the workload cost a fiftieth of the frame. Even at `40 4` — mirroring `hello_world`'s body count *and* its 4 collision substeps — the budget share stayed in the low single digits. Physics was measurably, quantitatively innocent.

That is the entire value of the [headless bench](Testing-Strategy): it converts a vague complaint ("feels slow") into a bounded claim ("physics uses ~2% of the frame, so ~98% of the problem is elsewhere").

## 3. Step Two: Find the Real Culprit — Software Rendering

With simulation exonerated, the frame was being eaten by rendering. Checking the adapter Bevy logs at startup (or `vulkaninfo --summary`) revealed the answer:

> **llvmpipe** — Mesa's **CPU** rasterizer.

WSL2 + WSLg had silently fallen back to software rendering: every pixel of the scene was being rasterized on the CPU, competing with the game logic and the physics threads for the same cores. No GPU was involved at all. A 3D scene rendered entirely in software is perfectly capable of turning a 500 fps-capable scene into 12–18 fps — the "slow physics" was actually "slow *everything*," with rendering the dominant term.

This failure mode is nasty because it's **silent**: WSLg doesn't warn, the app runs, and the numbers look like a performance bug in *your* code. The tell is the adapter name — anything starting with `llvmpipe` (or `lavapipe`) means CPU rendering.

## 4. The Fix: The GPU Was Reachable All Along

The machine's actual GPU *was* visible to the WSL environment — through Mesa's **Dozen** driver (`dzn`), a D3D12→Vulkan translation layer (WSL exposes the Windows GPU as D3D12; Dozen maps Vulkan onto it). But two obstacles kept it switched off:

1. **Dozen needs `libclc`** (the OpenCL compiler library it uses internally), which wasn't installed — plus `vulkan-tools` to inspect anything with `vulkaninfo`.
2. **Even installed, Dozen reports itself as "non-conformant"** — it hasn't passed Khronos's full conformance suite — and **`wgpu` (Bevy's renderer) hides non-conformant adapters by default**. A perfectly usable driver, filtered out by a safety check.

The remedy is a machine-specific, local workaround — deliberately **not committed** to the examples (it would be wrong on normal Linux/macOS/Windows machines):

- Install `libclc` (and `vulkan-tools`) in the WSL distribution.
- In the example's `main`, override Bevy's `RenderPlugin` with `WgpuSettings` that add the `ALLOW_UNDERLYING_NONCOMPLIANT_ADAPTER` instance flag — telling wgpu "I know this adapter is non-conformant; show it to me anyway."

The exact flag recipe is maintained in the README, which stays current as dependencies move — see **[Developing on WSL](https://github.com/ItsPouria/bolt#-developing-on-wsl)** in the repository README rather than copying flags from this page.

Verification is two lines of output:

- `vulkaninfo --summary` should list **your GPU** — not `llvmpipe`.
- Bevy's startup log prints an `AdapterInfo` line; it should name your GPU vendor, not `llvmpipe`.

After the switch, frame rates went from 12–18 fps to smooth — with the physics cost unchanged at its measured ~2%.

---

## 5. The Generalized Checklist

The next "physics is slow" report — on any platform — should walk this ladder before touching the engine:

1. **Measure the simulation in isolation.** `cargo run --release -p bolt-examples --bin headless_bench -- <bodies> <substeps>` → read the *frame budget use* line. (Always `--release`; debug Jolt is an order of magnitude slower and lies.)
   - If the budget share is high: the problem *is* simulation — now count bodies, check `collision_steps`, and profile knowing the GPU is irrelevant.
   - If it's low (~a few percent): physics is exonerated; look elsewhere.
2. **Check what's actually rendering.** Read Bevy's startup `AdapterInfo` log line or run `vulkaninfo --summary`. `llvmpipe`/`lavapipe` = CPU rasterization = your real problem.
3. **On WSL specifically:** ensure `libclc` is installed, expect the Dozen non-conformance filter, and use the README's [flag recipe](https://github.com/ItsPouria/bolt#-developing-on-wsl) locally.
4. **Re-measure after any change** — with the bench, not with vibes.

The meta-lesson: measure each subsystem in isolation before optimizing any of them. The 2% number is what turned a two-day guess into a five-minute diagnosis.

---

## Where to next

- [Testing Strategy](Testing-Strategy) — the headless bench in full.
- [Physics Concepts](Physics-Concepts) — what a step actually costs and why (substeps).
- [Wrapper & Plugin](bolt-bevy-Wrapper-and-Plugin) — where `collision_steps` lives and why.
