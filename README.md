# ftlc-dotnet

**Bi-directional C++23 ↔ .NET 10 interop plugin for [FTLC](https://github.com/rysana-os/ftlc)** — with compile-time ABI verification, zero-boilerplate C# `[LibraryImport]` + `IDisposable` RAII codegen, MSBuild `dotnet run` integration, and millisecond C++23 hot-reload.

> 📊 **Full Empirical Analysis:** See [`docs/BENCHMARK_REPORT.md`](docs/BENCHMARK_REPORT.md) for visual SVG charts, multi-threaded Pure C# vs FTLC `-O3` vs `g++ -O3` stress tables, the TLS/allocator concurrency postmortem, and an honest backend architecture decision matrix.

| 3D Ray-Traced Studio Scene (`1280×720`, 4× SSAA, 465 MRays/s) | Smooth-Shaded Cosmic Julia Fractal (`1280×720`, 185.5M iters/frame) |
|---|---|
| ![3D Ray-Traced Studio Scene](docs/raytrace.png) | ![Cosmic Julia Fractal](docs/fractal.png) |

*Both renders were generated directly by `.NET 10` driving a **34 KB, zero-dependency** Linux `.so` compiled by `ftlc-plugins -shared` in a single `dotnet run -c Release` command — no `g++`, no `clang++`, no `CMake`, no `ld`, and no `libc.so` dependency.*

---

## What It Does

`plugin/dotnet.cpp` uses **4 FTLC plugin hooks** together (`provider .cs · derive handle · check · emitter`):

1. **C# → C++23 (`__import("Models.cs")`, `.provide`):**
   Parses C# `enum`, `struct`, and `record struct` files directly inside FTLC at compile time and injects matching C++23 types — failing the C++ build at the exact `.cs` line & column if a non-blittable C# type (`bool`, `string`, `object`, `decimal`) appears.
2. **Stateful C++23 Classes → C# `IDisposable` RAII (`[[dotnet::handle]]`, `.derive` + `.emit`):**
   Mark any C++ class (even with `std::vector`, `std::string`, etc.) as `class [[dotnet::handle]] RayScene`. FTLC derives `extern "C"` create/destroy/method trampolines automatically and emits a C# `public sealed class RayScene : IDisposable` wrapper with finalizer + `ObjectDisposedException` guards.
3. **Compile-Time .NET ABI Gatekeeper (`.check`):**
   Catches silent P/Invoke bugs before a binary is ever emitted:
   - C++ `bool` (1B) vs C# Win32 `BOOL` (4B) marshaling traps
   - `std::string` / non-interop classes, C++ references, bit-fields, unions, vtables
   - Non-blittable types *inside* function-pointer callbacks
   - `[[dotnet::fast]]` (`CallConvSuppressGCTransition`) combined with managed callbacks (which crashes the CLR at runtime!)
4. **Modern .NET 8/9/10 Codegen (`.emit`):**
   Emits `<out>.out/Interop.g.cs` using FTLC's exact resolved `Field::offset` and `Type::size`:
   - `[StructLayout(LayoutKind.Explicit, Size = ...)]` + `[FieldOffset(...)]`
   - Zero-copy safe `ReadOnlySpan<T>` / `Span<T>` wrappers for `(T* ptr, int count)` pairs
   - Safe `in T` / `ref T` wrappers for single-struct pointers
   - UTF-8 `StringMarshalling = StringMarshalling.Utf8` for `const char*`
   - Zero-overhead `delegate* unmanaged[Cdecl]<...>` callbacks
   - `Native.VerifyImportedLayouts()` asserting `Unsafe.SizeOf` and `Marshal.OffsetOf` byte-for-byte

---

## Repository Layout

```text
plugin/
  dotnet.cpp                  # Full bi-directional FTLC plugin (~550 LOC)
patches/
  apply_ftlc_patches.py       # Three small patches for rysana-os/ftlc v0.5.2 / v0.5.3:
                              #   1. src/plugin/view.cpp inline-method lazy params fix
                              #   2. Linux x86-64 -shared ELF .so output (~110 LOC)
                              #   3. -shared TLS demotion (0 %fs: touches) + thread-safe malloc.c spinlock
msbuild/
  FtlcDotNet.targets          # Drop-in MSBuild target: `dotnet run` invokes `ftlc-plugins -shared`
examples/
  basic/                      # SharedModels.cs + QuoteEngine IDisposable + bad_example.cpp
  vector-search/              # Off-heap C++23 HNSW vector search (0 MB GC heap, Alpine musl verified!)
  gfx-raytracer/              # 3D Ray Tracer + Julia Fractal Shader (82.6 FPS / 465 MRays/s!)
  live-studio/                # Interactive browser studio with ~10 ms C++23 live hot-reload!
  fluid-sim/                  # Real-Time 2D SPH Fluid Lab (stateful off-heap particles + live hot-reload)
  cad-csg/                    # Parametric CAD / CSG Solid Modeler + Marching Tetrahedra + WebGL2 + .STL export
  robotics-ik/                # 6-DOF Jacobian DLS IK + APF Obstacle Avoidance + 64-Ray Wrist LiDAR (1 kHz, 0 B GC)
  stress-bench/               # Head-to-head Pure C# (.NET 10) vs FTLC -O3 vs g++ -O3 multi-threaded stress suite
docs/
  raytrace.png                # Rendered by examples/gfx-raytracer
  fractal.png                 # Rendered by examples/gfx-raytracer
```

---

## Quickstart (Linux x86-64 + .NET 10)

### 1. Build `ftlc-plugins` with the `dotnet` plugin
```bash
git clone https://github.com/rysana-os/ftlc.git
python3 patches/apply_ftlc_patches.py ./ftlc
mkdir -p ./ftlc/plugins/dotnet
cp plugin/dotnet.cpp ./ftlc/plugins/dotnet/dotnet.cpp

cd ftlc
printf '#include "%s"\n' \
  data/json.cpp data/csv.cpp data/toml.cpp sql/sql.cpp \
  regex/re.cpp si/si.cpp soa/soa.cpp layout/layout.cpp dotnet/dotnet.cpp \
  > plugins/ftlc_plugins.inc
sh plugins/build.sh
export FTLC_PLUGINS="$PWD/ftlc-plugins"
```

### 2. Run the 1-command MSBuild examples
```bash
# Basic QuoteEngine RAII + SharedModels.cs demo
cd examples/basic && dotnet run -c Release

# Off-heap HNSW Vector Search (FTLC C++23 vs Pure Managed C# + Alpine musl container proof)
cd ../vector-search && dotnet run -c Release

# 1280x720 3D Ray Tracer & Cosmic Julia Fractal Shader
cd ../gfx-raytracer && dotnet run -c Release
```

### 3. Launch the Interactive Hot-Reload Browser Studios
```bash
# 3D Raytracer & Fractal Live Studio (http://localhost:5050)
cd examples/live-studio && FTLC_PLUGINS="$FTLC_PLUGINS" dotnet run -c Release

# Real-Time 2D SPH Fluid Simulation Lab (http://localhost:5051)
cd examples/fluid-sim && FTLC_PLUGINS="$FTLC_PLUGINS" dotnet run -c Release

# Parametric CAD / CSG Solid Modeler + Marching Tetrahedra + .STL Export (http://localhost:5052)
cd examples/cad-csg && FTLC_PLUGINS="$FTLC_PLUGINS" dotnet run -c Release

# Robotics 6-DOF Inverse Kinematics + 64-Ray LiDAR Studio (http://localhost:5053)
cd examples/robotics-ik && FTLC_PLUGINS="$FTLC_PLUGINS" dotnet run -c Release

# Head-to-head Pure C# vs FTLC -O3 vs g++ -O3 Multi-Threaded Backend Stress Suite
FTLC_PLUGINS="$FTLC_PLUGINS" bash examples/stress-bench/run_bench.sh
```

---

## Measured Results (Ryzen 9 9950X3D, .NET 10.0.16, FTLC 0.5.3)

### 1. Off-Heap HNSW Vector Search (`40,000 × 384-dim` embeddings, `examples/vector-search`)
| Metric | Pure Managed C# HNSW | `ftlc-dotnet` Off-Heap C++23 (`37 KB .so`) | Win |
|---|---:|---:|---|
| **.NET Managed GC Heap Delta** | `73.71 MB` | **`0.00 MB`** (`67.8 MB` off-heap) | **100% off-heap** |
| **Gen 2 Blocking GC Pause** | `6.77 ms` | **`0.24 ms`** | **28.2× shorter pause** |
| **Query Throughput / p50 / p99** | `8,711 QPS` (`122 / 175 µs`) | **`13,347 QPS`** (`76 / 111 µs`) | **1.53× higher QPS** |
| **Per-Query .NET GC Allocation** | `13,436 B/query` (`12.8 MB` / 1k) | **`0.0 B/query`** | **Zero GC churn** |
| **Container Portability** | N/A | **Built on Ubuntu `glibc` → runs unmodified on Alpine `musl` (`mcr.microsoft.com/dotnet/runtime:10.0-alpine`)!** | **0 external `.so` deps** |

### 2. Graphics & Boundary Benchmarks
| Workload | Result |
|---|---|
| **FTLC `-shared -O3` compile + `.cs` import + ABI check + C# codegen** | **`~6 ms`** (`17–37 KB` zero-dependency `.so`) |
| **3D Ray Tracing (`1280×720`, 1× SPP, `Parallel.For` → FTLC `.so`)** | **`12.1 ms` (`82.6 FPS`)**, `0 B` GC alloc per tile |
| **3D Ray Tracing (`1280×720`, 4× SSAA, 18.7M rays)** | **`40.2 ms` (`24.9 FPS`, `465.4 MRays/s`)** |
| **Deep-Zoom Julia Fractal (`1280×720`, 185.5M iters)** | **`1.25×` faster 1T than .NET 10**, **`49.3 FPS`** via `Parallel.For` |
| **50M serial P/Invoke calls** | **`1.08 ns/call`** (within `0.1 ns` of pure C# `[NoInlining]`) |
| **6-DOF Robotics IK + APF Obstacle Avoidance (`1,000`-tick 1 kHz burst)** | **`0.19 µs/tick`**, **`0 B` GC alloc**, `25.9 KB .so` (`7.1 ms` compile) |

### 3. Multi-Threaded Backend Stress Suite (`examples/stress-bench`, Pure C# vs FTLC `-O3` vs `g++ -O3`)
*All variants execute identical math (verified `err=0.1126`, `tris=117676`, `rho=9.57`) across 8–16 concurrent `.NET 10` Server GC threads.*

| Stress Workload | Pure C# (Idiomatic) | Pure C# (Expert Zero-Alloc) | FTLC C++23 `-O3` (`.so`) | `g++ -O3` (`.so` ref) |
|---|---:|---:|---:|---:|
| **6-DOF Robotics IK** (`16T × 100k = 1.6M` ticks) | — | `35.1 ms` (`45.5 MT/s`) | **`29.9 ms` (`53.6 MT/s`)** | `55.4 ms` (`28.9 MT/s`) |
| **CAD / CSG Marching Tets** (`16T`, `64` meshes @ `80³`) | `771.2 ms` (`1,664 MB` alloc, `26.9 ms` GC) | `717.3 ms` (`0 MB` alloc) | **`658.8 ms` (`0 MB` alloc)** | **`619.6 ms` (`0 MB` alloc)** |
| **SPH Fluid Physics** (`8T × 2,500` pts × `100` steps) | `238.6 ms` (`p99 4.83 ms`, `7.9 ms` GC) | `197.4 ms` (`p99 3.52 ms`) | **`184–191 ms` (`p99 3.29 ms`)** | `185.8 ms` (`p99 3.32 ms`) |
| **Compile time (`.cpp` → `.so`)** | N/A | N/A | **`7.1–9.1 ms`** (`26–35 KB`, 0 deps) | `295–434 ms` (`41–47×` slower) |

**Engineering takeaway:** Expert, allocation-free, struct-only `.NET 10` RyuJIT lands within **5%–17%** of native C++ `-O3` on raw scalar math. Interop wins decisively when wrapping existing C/C++ libraries with compile-time ABI safety, avoiding idiomatic managed allocation churn (`1.6 GB` LOH spikes), or moving **pointer-heavy resident state** (e.g. HNSW graphs) off the GC heap (`28×` shorter Gen 2 pauses).

---

## Current Caveats (Experimental Prototype)

* **Target platform:** The `-shared` ELF patch currently targets **Linux x86-64**.
* **Multi-threaded `malloc` & TLS in FTLC `-shared`:** Upstream FTLC's built-in static allocator (`src/rt/runtime/malloc.c`) stores per-thread free lists in `__thread` TLS (`%fs:offset`), which works for static executables (`ET_EXEC`) but would collide with the host `.NET`/glibc/musl TCB inside a `dlopen`'d `.so`. `patches/apply_ftlc_patches.py` fixes this by:
  1. Demoting all `__thread` globals to plain RIP-relative `.bss`/`.data` under `-shared` (verified **0 `%fs:` instructions** via `objdump -d`) and skipping `rtmemo` executable blobs under `-shared`.
  2. Guarding all `malloc.c` entry points (`malloc`, `free`, `realloc`, `calloc`, `__ftl_alloc`, `__ftl_node_*`) with a deadlock-free global spinlock (`__ftl_spin_lock`).
  * **Tradeoff:** Concurrent multi-threaded `new`/`delete`/`std::vector` calls from `.NET` threads are now thread-safe (verified across 3× consecutive 16-thread stress runs with zero crashes), but share a single global allocator lock rather than per-thread arenas. Under extreme allocation-rate contention across many threads, either pre-allocate/reuse C++ buffers per worker or compile the FTLC-checked C++ + generated `ImportedModels.g.hpp` / `InteropTrampolines.g.cpp` with `g++ -O3 -shared -fPIC` (glibc per-thread `ptmalloc` arenas).
  * **No `std::thread` inside `-shared`:** Drive multi-core concurrency from `.NET` (`Parallel.For`, `Task.Run`, thread pool); spawning C++ `std::thread` inside an FTLC `-shared` `.so` is not supported.
* **External C++ → C# callbacks inside FTLC `-shared`:** FTLC lowers function pointers to a closed-world switch dispatcher by default; calling external C# `[UnmanagedCallersOnly]` pointers works out of the box when compiling the `.so` with `g++ -shared` (using FTLC's emitted `ImportedModels.g.hpp` + `InteropTrampolines.g.cpp`), while direct raw indirect `call reg` inside FTLC `-shared` is a future enhancement.

## License

MIT License — see [LICENSE](LICENSE).
