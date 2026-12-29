# FTLC ↔ .NET 10 Interop Benchmark & Stress Test Report

> **Executive Summary:** An empirical, apples-to-apples backend evaluation pitting **Pure Managed C# (.NET 10 RyuJIT — both idiomatic and expert zero-allocation)** against **`ftlc-dotnet` (FTLC `0.5.3` `-shared -O3`)** and **`g++ -O3`** across multi-threaded compute, mesh generation, fluid physics, off-heap HNSW vector search, and multi-tenant Server GC pause stress tests.

---

## Testbed & Methodology

| Parameter | Configuration |
|---|---|
| **Host Machine** | `HeMan` — AMD Ryzen 9 9950X3D (16 cores / 32 threads), Ubuntu 24.04.5 LTS (`x86_64`) |
| **.NET Runtime** | `.NET 10.0.16` (`.NET 10.0.301` SDK), Release build (`-c Release`), **Server GC** enabled |
| **Native Compilers** | `ftlc-plugins` (patched `rysana-os/ftlc` `v0.5.3`, `-shared -O3`) & `g++` (`-O3 -std=c++23 -shared -fPIC`) |
| **Container Portability Check** | `mcr.microsoft.com/dotnet/runtime:10.0-alpine` (Alpine 3.21 `musl`, zero glibc) |
| **Correctness Rule** | Every variant runs the exact same algorithm and inputs, verified via output checksums (`err=0.1126`, `tris=117,676`, `rho=9.57`, Top-10 HNSW recall match) |
| **Reproducibility** | Run `FTLC_PLUGINS=/path/to/ftlc-plugins bash examples/stress-bench/run_bench.sh` |

```mermaid
flowchart LR
    CS["Shared Models (.cs)<br/>Single Source of Truth"] -->|"__import('Models.cs')<br/>(.provide hook)"| FTLC["ftlc-plugins (0.5.3)<br/>4-Hook C++23 Compiler"]
    CPP["C++23 Engine (.cpp)<br/>[[dotnet::handle]]"] --> FTLC
    FTLC -->|".check hook"| ABI["Compile-Time ABI Gate<br/>(bool, string, alignment, fast+cb)"]
    FTLC -->|".emit hook"| GEN["Interop.g.cs<br/>[LibraryImport] + IDisposable + Span"]
    FTLC -->|"-shared -O3 (7–9 ms)"| SO_FTLC["Standalone .so (26–37 KB)<br/>0 DT_NEEDED · 0 %fs: · Alpine musl OK"]
    FTLC -->|"Optional: ImportedModels.g.hpp<br/>+ InteropTrampolines.g.cpp"| GCC["g++ -O3 -shared -fPIC<br/>(295–434 ms, glibc ptmalloc arenas)"]
    GEN --> NET[".NET 10 Backend Host<br/>(Server GC · Parallel.For)"]
    SO_FTLC --> NET
    GCC --> NET
```

---

## 1. Compile Speed & Zero-Dependency Binary Footprint

![Compile Speed and Zero-Dependency Binary Footprint](benchmarks/01_compile_speed_and_size.svg)

| Kernel | Lines (C++23) | FTLC `-shared -O3` | `g++ -O3 -shared -fPIC` | Compile Speedup | External Deps (`DT_NEEDED`) | `%fs:` TLS Insns |
|---|---:|---:|---:|---:|---:|---:|
| [`robot_ik.cpp`](../examples/robotics-ik/robot_ik.cpp) | 341 | **`7.1 ms`** (`25.9 KB`) | `295.4 ms` (`28.5 KB`) | **41.5× faster** | **0** (FTLC) vs `libstdc++/libc/libm` | **0** |
| [`cad_kernel.cpp`](../examples/cad-csg/cad_kernel.cpp) | 359 | **`8.9 ms`** (`34.6 KB`) | `372.5 ms` (`36.1 KB`) | **41.9× faster** | **0** (FTLC) vs `libstdc++/libc/libm` | **0** |
| [`fluid_sim.cpp`](../examples/fluid-sim/fluid_sim.cpp) | 486 | **`9.1 ms`** (`26.0 KB`) | `434.0 ms` (`32.2 KB`) | **47.5× faster** | **0** (FTLC) vs `libstdc++/libc/libm` | **0** |
| [`hnsw_vec.cpp`](../examples/vector-search/hnsw_vec.cpp) | 310 | **`~8 ms`** (`37.0 KB`) | — | — | **0** (verified on Alpine `musl`!) | **0** |

> [!TIP]
> **Why 7–9 ms compile times change developer workflow:** At `<10 ms` per full C++23 recompile—including `.cs` struct parsing, compile-time ABI verification, C# `Interop.g.cs` generation, and ELF `.so` emission—you can edit C++23 math kernels live and hot-swap them into a running `.NET 10` backend **without dropping live simulation state**. And because FTLC emits zero `DT_NEEDED` entries, a `.so` built on Ubuntu `glibc` runs unmodified inside `mcr.microsoft.com/dotnet/runtime:10.0-alpine` (`musl`).

---

## 2. Multi-Threaded Compute Stress Results

![Multi-Threaded Compute Throughput](benchmarks/02_multithreaded_compute.svg)

### Bench 1 — 6-DOF Robotics IK Fleet Stress (`16 threads × 100,000 = 1,600,000` ticks)
*Levenberg-Marquardt 3×6 Jacobian Damped-Least-Squares IK + 5-segment Artificial Potential Field obstacle avoidance, run in 1,000-tick (1 kHz) bursts.*

| Variant | Wall Time | Throughput | p50 / p99 / max (1kHz burst) | Alloc | G0/G1/G2 | GC Pause | Verify |
|---|---:|---:|---:|---:|---:|---:|---|
| Pure C# (`.NET 10` RyuJIT, `stackalloc`) | `35.1 ms` | `45.5 MT/s` | `0.28 / 0.30 / 0.38 ms` | `0 MB` | `0/0/0` | `0.00 ms` | `err=0.1126` |
| **FTLC C++23 `-O3` (`.so`)** | **`29.9 ms`** | **`53.6 MT/s`** | `0.29 / 0.30 / 1.31 ms` | **`0 MB`** | `0/0/0` | **`0.00 ms`** | `err=0.1126` |
| `g++ -O3` (`.so` reference) | `55.4 ms` | `28.9 MT/s` | `0.50 / 0.56 / 0.64 ms` | `0 MB` | `0/0/0` | `0.00 ms` | `err=0.1126` |

- **Takeaway:** FTLC `-O3` beat both `.NET 10` RyuJIT (**1.17× faster**) and `g++ -O3` (**1.85× faster** — FTLC statically links its own fast trig routines without glibc `libm` PLT indirection). At `0.19 µs/tick` single-threaded, one core can drive **>5,200** simultaneous 1 kHz robot control loops.

---

### Bench 2 — Parametric CAD / CSG Marching Tetrahedra (`16 threads × 4 = 64` meshes @ `80³`)
*512,000 voxels (3.07M tetrahedra) per mesh generating 117,676 watertight triangles (`353,028` vertices = `8.5 MB` geometry + `2.1 MB` SDF grid per mesh).*

| Variant | Wall Time | Throughput | p50 / p99 / max (mesh) | Alloc | G0/G1/G2 | GC Pause | Verify |
|---|---:|---:|---:|---:|---:|---:|---|
| Pure C# (**Idiomatic** per-request) | `771.2 ms` | `83.0 m/s` | `184.6 / 208.6 / 208.6 ms` | **`1,664 MB`** | `22/22/22` | **`26.92 ms`** | `tris=117676` |
| Pure C# (**Expert** pooled buffers) | `717.3 ms` | `89.2 m/s` | `171.1 / 203.2 / 203.2 ms` | `0 MB` | `0/0/0` | `0.00 ms` | `tris=117676` |
| **FTLC C++23 `-O3` (Off-Heap)** | **`658.8 ms`** | **`97.1 m/s`** | `161.2 / 169.5 / 169.5 ms` | **`0 MB`** | `0/0/0` | **`0.00 ms`** | `tris=117676` |
| **`g++ -O3` (Off-Heap ref)** | **`619.6 ms`** | **`103.3 m/s`** | `148.5 / 173.8 / 173.8 ms` | **`0 MB`** | `0/0/0` | **`0.00 ms`** | `tris=117676` |

- **Takeaway:** Idiomatic C# (`new float[]` + `new List<Vertex>()`) churned **1.66 GB** of LOH allocations and triggered **22 Gen 2 GCs** (`26.9 ms` paused) in under 1 second. Expert buffer pooling eliminates that GC churn and gets within **9%** of FTLC `-O3` and **16%** of `g++ -O3`, at the cost of manual managed buffer lifecycle management.

---

### Bench 3 — 2D SPH Fluid Physics (`8 concurrent worlds × 2,500 particles × 100` steps)
*Clavet Double-Density Relaxation + dynamic spatial hash grid rebuild every substep (2 rebuilds/step).*

| Variant | Wall Time | Throughput | p50 / p99 / max (step) | Alloc | G0/G1/G2 | GC Pause | Verify |
|---|---:|---:|---:|---:|---:|---:|---|
| Pure C# (**Idiomatic** `List<int>[]` grid) | `238.6 ms` | `3,353 st/s` | `2.09 / 4.83 / 6.95 ms` | **`156 MB`** | `17/9/1` | **`7.92 ms`** | `rho=9.57` |
| Pure C# (**Expert** flat counting-sort) | `197.4 ms` | `4,053 st/s` | `1.68 / 3.52 / 3.63 ms` | `0 MB` | `0/0/0` | `0.00 ms` | `rho=9.57` |
| **FTLC C++23 `-O3` (Off-Heap)** | **`184–191 ms`** | **`4,193–4,348 st/s`** | **`1.58 / 3.29 / 3.33 ms`** | **`0 MB`** | `0/0/0` | **`0.00 ms`** | `rho=9.57` |
| `g++ -O3` (Off-Heap ref) | `185.8 ms` | `4,305 st/s` | `1.58 / 3.32 / 3.85 ms` | `0 MB` | `0/0/0` | `0.00 ms` | `rho=9.57` |

- **Takeaway:** Moving from idiomatic `List<int>[]` buckets to flat counting-sort arrays cuts p99 latency by **~32%** (`4.83 ms` → `3.29 ms`). Once flattened, FTLC `-O3` and `g++ -O3` tie at the top, with Expert C# only **5–6%** behind.

---

## 3. Memory Footprint, GC Churn & Blocking Gen 2 Pause Impact

![Memory Footprint, GC Churn and Blocking Gen 2 Pause Impact](benchmarks/03_gc_memory_and_pauses.svg)

### Bench 4 — Multi-Tenant Server GC Stress (`64` live CAD sessions + `8` API threads × `250` reqs)
*Holds 64 stateful CAD meshes live in memory while 8 API threads serve 2,000 requests allocating `160 KB` LOH DTO buffers + running 500-tick IK steps.*

| Variant | Wall Time | Req/sec | p50 / p99 / max | Resident Managed Heap | Blocking Gen 2 GC Pause |
|---|---:|---:|---:|---:|---:|
| Pure C# (64 tenants **ON** GC heap) | `32.0 ms` | `62,576 r/s` | `0.09 / 0.16 / 0.18 ms` | **`824 MB`** | `1.44 ms` |
| FTLC C++23 (64 tenants **OFF**-heap) | `32.9 ms` | `60,878 r/s` | `0.10 / 0.24 / 5.38 ms` | **`0 MB`** | **`0.34–0.40 ms` (3.6–4.2× shorter)** |

### Bench 5 — Off-Heap HNSW Vector Search (`40,000 × 384-dim` embeddings, [`examples/vector-search`](../examples/vector-search/))
*Contrasts a **pointer-rich object graph** (`float[][]` + `int[][]`) against Bench 4's flat value-type arrays (`Vertex[]`).*

| Metric | Pure Managed C# HNSW | `ftlc-dotnet` Off-Heap C++23 (`37 KB .so`) | Delta |
|---|---:|---:|---|
| **.NET Managed GC Heap Delta** | `73.71 MB` | **`0.00 MB`** (`67.8 MB` off-heap) | **100% off-heap** |
| **Blocking Gen 2 GC Pause** | `6.77 ms` | **`0.24 ms`** | **28.2× shorter pause** |
| **Query Throughput / p50 / p99** | `8,711 QPS` (`122 / 175 µs`) | **`13,347 QPS`** (`76 / 111 µs`) | **1.53× higher QPS** |
| **Per-Query .NET GC Allocation** | `13,436 B/query` (`12.8 MB` / 1k) | **`0.0 B/query`** | **Zero GC churn** |

> [!IMPORTANT]
> **Crucial `.NET` GC Nuance (Bench 4 vs Bench 5):**
> - In **Bench 4**, the 64 resident CAD meshes were flat unmanaged-compatible `Vertex[]` arrays containing **zero object references**. `.NET` Server GC marks reference-free arrays as "no-scan", so even `824 MB` of flat structs only took `1.44 ms` for a blocking Gen 2 GC (still **3.6–4.2× slower** than `0.34–0.40 ms` off-heap, and occupying `824 MB` of managed heap).
> - In **Bench 5 (HNSW)**, the index is a **pointer-rich object graph** (`float[][]` + adjacency `int[][]`). Every Gen 2 GC must trace hundreds of thousands of managed references—spiking blocking pauses to **`6.77 ms` vs `0.24 ms` (28.2× shorter)**! That is where off-heap C++23 delivers an order-of-magnitude backend win.

---

## 4. Graphics & P/Invoke Boundary Benchmarks (Baseline Reference)

| Workload | Measured Result (HeMan · Ryzen 9 9950X3D) |
|---|---|
| **50M serial P/Invoke calls** (`[[dotnet::fast]]`) | **`1.08 ns/call`** (within `0.1 ns` of pure C# `[NoInlining]`) |
| **3D Ray Tracing** (`1280×720`, 1× SPP, `Parallel.For` → `34 KB` FTLC `.so`) | **`12.1 ms` (`82.6 FPS`)**, `0 B` GC alloc per tile |
| **3D Ray Tracing** (`1280×720`, 4× SSAA, 18.7M rays) | **`40.2 ms` (`24.9 FPS`, `465.4 MRays/s`)** |
| **Deep-Zoom Cosmic Julia Fractal** (`1280×720`, 185.5M iters/frame) | **`1.25×` faster 1T than .NET 10**, **`49.3 FPS`** via `Parallel.For` |

---

## 5. Production Concurrency Postmortem: What the Stress Test Caught & Fixed

Running un-serialized 16-thread stress tests immediately surfaced a critical concurrency bug in our initial `-shared` prototype—proving why backend stress testing is indispensable:

> [!WARNING]
> **Initial Failure:** Before the allocator patch, 16 concurrent `.NET` threads calling `Create()` / `BuildMesh()` / `Destroy()` simultaneously inside an FTLC `-shared` `.so` aborted with `free(): double free detected (SIGABRT)`.

**Root Cause Analysis:**
1. Upstream FTLC's built-in static allocator (`src/rt/runtime/malloc.c`) stores per-thread free lists (`__ftl_heap`, `__ftl_free_lists[106]`) in `__thread` TLS (`%fs:offset`), assuming a standalone static executable (`ET_EXEC`) that owns `%fs`.
2. Inside a `dlopen()`'d `.so` hosted by `.NET 10`, `%fs` belongs to the host `pthread` TCB—so `%fs:` accesses collided with host TLS and raced across concurrent threads.
3. Furthermore, FTLC's precompiled runtime cache (`rtmemo`) could inject precompiled executable runtime blobs containing `%fs:` instructions.

**Verified Fix Applied in [`patches/apply_ftlc_patches.py`](../patches/apply_ftlc_patches.py):**
1. **Demote `__thread` under `-shared`** (`src/driver/main.cpp`): all globals in a `-shared` module get `gl.tls = false`, emitting 100% RIP-relative `.bss`/`.data` accesses.
2. **Bypass `rtmemo` under `-shared`** (`src/arch/x64/codegen.cpp`): ensures zero precompiled `%fs:` code leaks in.
3. **Deadlock-free spinlock on `malloc.c`** (`src/rt/runtime/malloc.c`): wraps all public allocator entry points (`malloc`, `free`, `realloc`, `calloc`, `__ftl_alloc`, `__ftl_node_*`, `__ftl_alloc_exc`) with FTLC's `__ftl_spin_lock` calling non-locking `_nl` internal helpers (preventing recursion deadlocks on `realloc` and aligned `cls == 254` frees).

**Verification Proof:**
- `objdump -d lib*_ftlc.so | grep -c "%fs:"` → **`0`** across all emitted `.so` libraries.
- **3× consecutive un-serialized 16-thread runs** of all 4 stress benchmarks → **100% pass, zero crashes**.
- **Tradeoff to keep in mind:** The global spinlock is fast for moderate allocation rates (as shown in Benches 1–4), while workloads with extreme concurrent `malloc`/`free` churn across 32+ threads can still compile the exact same FTLC-verified C++ + generated `ImportedModels.g.hpp` / `InteropTrampolines.g.cpp` with `g++ -O3 -shared -fPIC` to use glibc's per-thread `ptmalloc` arenas.

---

## 6. Honest Backend Architecture Decision Matrix

![Honest Backend Architecture Decision Matrix](benchmarks/04_engineering_decision_heatmap.svg)

```mermaid
flowchart TD
    Q1{"Do you already have a C/C++ library<br/>or need compile-time ABI safety?"}
    Q1 -->|Yes| USE_FTLC["Use ftlc-dotnet<br/>(Single .cs truth + .check + Interop.g.cs)"]
    Q1 -->|No| Q2{"Is resident state a large,<br/>pointer-rich object graph (HNSW, trees, caches)?"}
    Q2 -->|Yes| USE_OFFHEAP["Use ftlc-dotnet Off-Heap C++23<br/>(28× shorter Gen 2 pauses · 0 MB GC heap)"]
    Q2 -->|No| Q3{"Is idiomatic C# causing LOH / GC<br/>tail-latency spikes you can't pool cleanly?"}
    Q3 -->|Yes| USE_OFFHEAP
    Q3 -->|No| STAY_CS["Stay in Pure .NET 10 C#<br/>(RyuJIT is within 5–17% of C++ -O3!)"]

    USE_FTLC --> Q4{"Heavy 32-thread concurrent<br/>malloc/free contention in prod?"}
    USE_OFFHEAP --> Q4
    Q4 -->|"No / Pre-allocated buffers / Need Alpine musl & 8 ms hot-reload"| FTLC_SO["Emit .so via ftlc-plugins -shared -O3<br/>(7–9 ms compile · 0 DT_NEEDED · Alpine musl OK)"]
    Q4 -->|"Yes (extreme allocator contention)"| GCC_SO["Dev with ftlc-plugins (8 ms) · Release with g++ -O3<br/>(using FTLC's ImportedModels.g.hpp + InteropTrampolines.g.cpp)"]
```

### Bottom Line
1. **Don't leave `.NET 10` for raw scalar loops:** Expert, zero-allocation C# (`stackalloc`, flat arrays, pooling) is already within **5%–17%** of native C++ `-O3`.
2. **Use `ftlc-dotnet` where managed runtimes structurally struggle:**
   - Wrapping real C/C++ engines (CAD, robotics, physics, FAISS, codecs) with **zero-boilerplate, compile-time verified ABI bindings** generated from a single `.cs` file.
   - Moving **pointer-rich resident indexes/graphs** off the `.NET` GC heap (**28.2×** shorter Gen 2 pauses, **1.53×** higher QPS, **0.00 MB** GC heap).
   - Shipping **26–37 KB zero-dependency `.so` binaries** that run identically on Ubuntu `glibc` and Alpine `musl`, backed by **7–9 ms** live hot-reload during development.
