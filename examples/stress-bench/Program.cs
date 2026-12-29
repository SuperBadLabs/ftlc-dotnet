using System.Diagnostics;
using System.Runtime;

namespace StressBench;

public static unsafe class Program
{
    private readonly record struct BenchMetrics(
        string Name,
        double WallMs,
        double Throughput,
        string Unit,
        double P50Ms,
        double P99Ms,
        double MaxMs,
        long AllocMB,
        long HeapMB,
        int G0,
        int G1,
        int G2,
        double GcPauseMs,
        string Check);

    private static (int g0, int g1, int g2, TimeSpan pause, long alloc) SnapGc()
    {
        GC.Collect(2, GCCollectionMode.Forced, true, true);
        GC.WaitForPendingFinalizers();
        GC.Collect(2, GCCollectionMode.Forced, true, true);
        return (
            GC.CollectionCount(0),
            GC.CollectionCount(1),
            GC.CollectionCount(2),
            GC.GetTotalPauseDuration(),
            GC.GetTotalAllocatedBytes(true)
        );
    }

    private static (double p50, double p99, double max) Percentiles(double[] samples)
    {
        Array.Sort(samples);
        int n = samples.Length;
        return (samples[n / 2], samples[(int)Math.Min(n - 1, Math.Floor(n * 0.99))], samples[n - 1]);
    }

    private static void PrintTable(string title, BenchMetrics[] rows)
    {
        Console.WriteLine();
        Console.WriteLine($"=== {title} ===");
        Console.WriteLine($"{"Variant",-34} | {"Wall ms",8} | {"Throughput",14} | {"p50 / p99 / max (ms)",23} | {"Alloc",7} | {"Heap",6} | {"G0/G1/G2",11} | {"GC Pause",9} | Verify");
        Console.WriteLine(new string('-', 148));
        foreach (var r in rows)
        {
            Console.WriteLine(
                $"{r.Name,-34} | {r.WallMs,8:F1} | {r.Throughput,9:F1} {r.Unit,-4} | {r.P50Ms,6:F2} / {r.P99Ms,6:F2} / {r.MaxMs,6:F2} | {r.AllocMB,4} MB | {r.HeapMB,3} MB | {r.G0,3}/{r.G1,3}/{r.G2,3} | {r.GcPauseMs,6:F2} ms | {r.Check}");
        }
    }

    // ========================================================================
    // BENCH 1: 6-DOF ROBOTICS IK FLEET STRESS (16 threads × 100,000 ticks = 1.6M ticks)
    // Pure scalar/trig math, zero heap allocation in all variants!
    // ========================================================================
    private static void RunRoboticsBench(NativeRobotLib ftlcLib, NativeRobotLib? gccLib)
    {
        const int workers = 16;
        const int batchesPerWorker = 100; // 100 batches × 1,000 ticks = 100,000 ticks/worker = 1.6M total ticks!
        var cp = new ControlParams
        {
            TargetX = 1.45f, TargetY = 1.35f, TargetZ = -0.35f,
            Damping = 0.08f, StepGain = 4.5f, RepulseGain = 1.4f,
            SafeDist = 0.35f, MaxJointVel = 4.0f, Dt = 0.001f, Substeps = 1000
        };

        // Warmup
        {
            var m = new ManagedRobotController();
            var wcp = cp;
            m.StepControl(wcp);
            nint h = ftlcLib.Create(); ftlcLib.Step(h, &wcp); ftlcLib.Destroy(h);
            if (gccLib != null) { nint hg = gccLib.Create(); gccLib.Step(hg, &wcp); gccLib.Destroy(hg); }
        }

        BenchMetrics RunVariant(string name, Func<int, (double[] lats, float check)> runner)
        {
            var (g0, g1, g2, p0, a0) = SnapGc();
            var lats = new double[workers * batchesPerWorker];
            var checks = new float[workers];
            long t0 = Stopwatch.GetTimestamp();
            Parallel.For(0, workers, w =>
            {
                var (wl, chk) = runner(w);
                Array.Copy(wl, 0, lats, w * batchesPerWorker, batchesPerWorker);
                checks[w] = chk;
            });
            double wallMs = Stopwatch.GetElapsedTime(t0).TotalMilliseconds;
            var (p50, p99, max) = Percentiles(lats);
            long allocMb = Math.Max(0, (GC.GetTotalAllocatedBytes(true) - a0) / (1024 * 1024));
            long heapMb = GC.GetTotalMemory(false) / (1024 * 1024);
            double gcPause = (GC.GetTotalPauseDuration() - p0).TotalMilliseconds;
            double mTicksPerSec = (workers * batchesPerWorker * 1000.0) / (wallMs / 1000.0) / 1e6;
            return new BenchMetrics(name, wallMs, mTicksPerSec, "MT/s", p50, p99, max, allocMb, heapMb,
                GC.CollectionCount(0) - g0, GC.CollectionCount(1) - g1, GC.CollectionCount(2) - g2, gcPause, $"err={checks[0]:F4}");
        }

        var list = new List<BenchMetrics>
        {
            RunVariant("Pure C# (.NET 10 RyuJIT)", _ =>
            {
                var c = new ManagedRobotController();
                var l = new double[batchesPerWorker];
                ControlStats st = default;
                for (int i = 0; i < batchesPerWorker; i++)
                {
                    long ts = Stopwatch.GetTimestamp();
                    st = c.StepControl(cp);
                    l[i] = Stopwatch.GetElapsedTime(ts).TotalMilliseconds;
                }
                return (l, st.EndError);
            }),
            RunVariant("FTLC C++23 -O3 (.so)", _ =>
            {
                nint h = ftlcLib.Create();
                var l = new double[batchesPerWorker];
                ControlStats st = default;
                var localCp = cp;
                for (int i = 0; i < batchesPerWorker; i++)
                {
                    long ts = Stopwatch.GetTimestamp();
                    st = ftlcLib.Step(h, &localCp);
                    l[i] = Stopwatch.GetElapsedTime(ts).TotalMilliseconds;
                }
                ftlcLib.Destroy(h);
                return (l, st.EndError);
            })
        };

        if (gccLib != null)
        {
            list.Add(RunVariant("g++ -O3 (.so reference)", _ =>
            {
                nint h = gccLib.Create();
                var l = new double[batchesPerWorker];
                ControlStats st = default;
                var localCp = cp;
                for (int i = 0; i < batchesPerWorker; i++)
                {
                    long ts = Stopwatch.GetTimestamp();
                    st = gccLib.Step(h, &localCp);
                    l[i] = Stopwatch.GetElapsedTime(ts).TotalMilliseconds;
                }
                gccLib.Destroy(h);
                return (l, st.EndError);
            }));
        }

        PrintTable("BENCH 1: 6-DOF Robotics IK Fleet Stress (16 threads × 100k ticks = 1.6M ticks, 1kHz bursts)", list.ToArray());
    }

    // ========================================================================
    // BENCH 2: CAD / CSG MARCHING TETRAHEDRA SERVER STRESS (16 threads × 4 meshes = 64 meshes @ 80³)
    // 512,000 voxels & ~150k-250k vertices per mesh! Tests LOH allocations + SDF math!
    // ========================================================================
    private static void RunCadBench(NativeCadLib ftlcLib, NativeCadLib? gccLib)
    {
        const int workers = 16;
        const int meshesPerWorker = 4;
        var prm = new CadParams { GridRes = 80, Fillet = 0.08f, HoleRadius = 0.34f, Twist = 0.25f, Wall = 0.22f, Preset = 0 };

        // Warmup
        {
            var wprm = prm;
            new ManagedCadKernel(false).BuildMesh(wprm);
            new ManagedCadKernel(true).BuildMesh(wprm);
            nint h = ftlcLib.Create(); ftlcLib.BuildMesh(h, &wprm); ftlcLib.Destroy(h);
            if (gccLib != null) { nint hg = gccLib.Create(); gccLib.BuildMesh(hg, &wprm); gccLib.Destroy(hg); }
        }

        BenchMetrics RunVariant(string name, Func<int, (double[] lats, int tris)> runner)
        {
            var (g0, g1, g2, p0, a0) = SnapGc();
            var lats = new double[workers * meshesPerWorker];
            var tris = new int[workers];
            long t0 = Stopwatch.GetTimestamp();
            Parallel.For(0, workers, w =>
            {
                var (wl, tr) = runner(w);
                Array.Copy(wl, 0, lats, w * meshesPerWorker, meshesPerWorker);
                tris[w] = tr;
            });
            double wallMs = Stopwatch.GetElapsedTime(t0).TotalMilliseconds;
            var (p50, p99, max) = Percentiles(lats);
            long allocMb = Math.Max(0, (GC.GetTotalAllocatedBytes(true) - a0) / (1024 * 1024));
            long heapMb = GC.GetTotalMemory(false) / (1024 * 1024);
            double gcPause = (GC.GetTotalPauseDuration() - p0).TotalMilliseconds;
            double mps = (workers * meshesPerWorker) / (wallMs / 1000.0);
            return new BenchMetrics(name, wallMs, mps, "m/s", p50, p99, max, allocMb, heapMb,
                GC.CollectionCount(0) - g0, GC.CollectionCount(1) - g1, GC.CollectionCount(2) - g2, gcPause, $"tris={tris[0]}");
        }

        var list = new List<BenchMetrics>();
        list.Add(RunVariant("Pure C# (Idiomatic per-req)", _ =>
        {
            var l = new double[meshesPerWorker];
            MeshStats st = default;
            for (int i = 0; i < meshesPerWorker; i++)
            {
                long ts = Stopwatch.GetTimestamp();
                var k = new ManagedCadKernel(false);
                st = k.BuildMesh(prm);
                l[i] = Stopwatch.GetElapsedTime(ts).TotalMilliseconds;
            }
            return (l, st.TriangleCount);
        }));
        {
            var pooledManagedCad = new ManagedCadKernel[workers];
            for (int w = 0; w < workers; w++) { pooledManagedCad[w] = new ManagedCadKernel(true); pooledManagedCad[w].BuildMesh(prm); }
            list.Add(RunVariant("Pure C# (Expert Pooled)", w =>
            {
                var k = pooledManagedCad[w];
                var l = new double[meshesPerWorker];
                MeshStats st = default;
                for (int i = 0; i < meshesPerWorker; i++)
                {
                    long ts = Stopwatch.GetTimestamp();
                    st = k.BuildMesh(prm);
                    l[i] = Stopwatch.GetElapsedTime(ts).TotalMilliseconds;
                }
                return (l, st.TriangleCount);
            }));
        }
        // Concurrent 16-thread native create + std::vector build + destroy!
        list.Add(RunVariant("FTLC C++23 -O3 (Off-Heap)", _ =>
        {
            nint h = ftlcLib.Create();
            var lp = prm;
            var l = new double[meshesPerWorker];
            MeshStats st = default;
            for (int i = 0; i < meshesPerWorker; i++)
            {
                long ts = Stopwatch.GetTimestamp();
                st = ftlcLib.BuildMesh(h, &lp);
                l[i] = Stopwatch.GetElapsedTime(ts).TotalMilliseconds;
            }
            ftlcLib.Destroy(h);
            return (l, st.TriangleCount);
        }));

        if (gccLib != null)
        {
            list.Add(RunVariant("g++ -O3 (Off-Heap ref)", _ =>
            {
                nint h = gccLib.Create();
                var l = new double[meshesPerWorker];
                MeshStats st = default;
                var lp = prm;
                for (int i = 0; i < meshesPerWorker; i++)
                {
                    long ts = Stopwatch.GetTimestamp();
                    st = gccLib.BuildMesh(h, &lp);
                    l[i] = Stopwatch.GetElapsedTime(ts).TotalMilliseconds;
                }
                gccLib.Destroy(h);
                return (l, st.TriangleCount);
            }));
        }

        PrintTable("BENCH 2: Parametric CAD / CSG Marching Tetrahedra Stress (16 threads × 4 = 64 meshes @ 80³)", list.ToArray());
    }

    // ========================================================================
    // BENCH 3: SPH FLUID PHYSICS STRESS (8 concurrent worlds × 2,500 particles × 100 steps)
    // Tests spatial hash grid allocation churn + cache locality!
    // ========================================================================
    private static void RunFluidBench(NativeFluidLib ftlcLib, NativeFluidLib? gccLib)
    {
        const int worlds = 8;
        const int particles = 2500;
        const int steps = 100;
        var sp = new SimParams
        {
            GravityX = 0f, GravityY = 14f, RestDensity = 5.5f, Stiffness = 2.6f,
            NearStiffness = 5.2f, Viscosity = 0.14f, SmoothRadius = 0.42f, Dt = 0.008f
        };

        // Warmup
        {
            var wsp = sp;
            var m = new ManagedFluidWorld(false); m.InitDamBreak(16, 9, 500); m.Step(wsp);
            nint h = ftlcLib.Create(); ftlcLib.InitDamBreak(h, 16, 9, 500); ftlcLib.Step(h, &wsp); ftlcLib.Destroy(h);
        }

        BenchMetrics RunVariant(string name, Func<int, (double[] lats, float avgRho)> runner)
        {
            var (g0, g1, g2, p0, a0) = SnapGc();
            var lats = new double[worlds * steps];
            var rhos = new float[worlds];
            long t0 = Stopwatch.GetTimestamp();
            Parallel.For(0, worlds, w =>
            {
                var (wl, r) = runner(w);
                Array.Copy(wl, 0, lats, w * steps, steps);
                rhos[w] = r;
            });
            double wallMs = Stopwatch.GetElapsedTime(t0).TotalMilliseconds;
            var (p50, p99, max) = Percentiles(lats);
            long allocMb = Math.Max(0, (GC.GetTotalAllocatedBytes(true) - a0) / (1024 * 1024));
            long heapMb = GC.GetTotalMemory(false) / (1024 * 1024);
            double gcPause = (GC.GetTotalPauseDuration() - p0).TotalMilliseconds;
            double fps = (worlds * steps) / (wallMs / 1000.0);
            return new BenchMetrics(name, wallMs, fps, "st/s", p50, p99, max, allocMb, heapMb,
                GC.CollectionCount(0) - g0, GC.CollectionCount(1) - g1, GC.CollectionCount(2) - g2, gcPause, $"rho={rhos[0]:F2}");
        }

        var list = new List<BenchMetrics>
        {
            RunVariant("Pure C# (Idiomatic List[] grid)", _ =>
            {
                var w = new ManagedFluidWorld(true);
                w.InitDamBreak(16, 9, particles);
                var l = new double[steps];
                SimStats st = default;
                for (int i = 0; i < steps; i++)
                {
                    long ts = Stopwatch.GetTimestamp();
                    st = w.Step(sp);
                    l[i] = Stopwatch.GetElapsedTime(ts).TotalMilliseconds;
                }
                return (l, st.AvgDensity);
            }),
            RunVariant("Pure C# (Expert Flat Grid)", _ =>
            {
                var w = new ManagedFluidWorld(false);
                w.InitDamBreak(16, 9, particles);
                var l = new double[steps];
                SimStats st = default;
                for (int i = 0; i < steps; i++)
                {
                    long ts = Stopwatch.GetTimestamp();
                    st = w.Step(sp);
                    l[i] = Stopwatch.GetElapsedTime(ts).TotalMilliseconds;
                }
                return (l, st.AvgDensity);
            }),
            RunVariant("FTLC C++23 -O3 (Off-Heap)", _ =>
            {
                nint h = ftlcLib.Create();
                ftlcLib.InitDamBreak(h, 16, 9, particles);
                var lsp = sp;
                var l = new double[steps];
                SimStats st = default;
                for (int i = 0; i < steps; i++)
                {
                    long ts = Stopwatch.GetTimestamp();
                    st = ftlcLib.Step(h, &lsp);
                    l[i] = Stopwatch.GetElapsedTime(ts).TotalMilliseconds;
                }
                ftlcLib.Destroy(h);
                return (l, st.AvgDensity);
            })
        };

        if (gccLib != null)
        {
            list.Add(RunVariant("g++ -O3 (Off-Heap ref)", _ =>
            {
                nint h = gccLib.Create();
                gccLib.InitDamBreak(h, 16, 9, particles);
                var l = new double[steps];
                SimStats st = default;
                var lsp = sp;
                for (int i = 0; i < steps; i++)
                {
                    long ts = Stopwatch.GetTimestamp();
                    st = gccLib.Step(h, &lsp);
                    l[i] = Stopwatch.GetElapsedTime(ts).TotalMilliseconds;
                }
                gccLib.Destroy(h);
                return (l, st.AvgDensity);
            }));
        }

        PrintTable("BENCH 3: SPH Fluid Physics Stress (8 concurrent worlds × 2,500 particles × 100 steps)", list.ToArray());
    }

    // ========================================================================
    // BENCH 4: MULTI-TENANT SERVER GC PAUSE TORTURE TEST!
    // Hold 64 live stateful CAD meshes (~450 MB live geometry state!) in memory
    // while 8 API threads serve 2,000 short-lived JSON/DTO allocations + step 6-DOF IK!
    // ========================================================================
    private static void RunMultiTenantGcBench(NativeCadLib ftlcCad, NativeRobotLib ftlcRobot)
    {
        const int liveTenants = 64;
        const int apiThreads = 8;
        const int reqsPerThread = 250; // 2,000 requests total
        var cadPrm = new CadParams { GridRes = 72, Fillet = 0.08f, HoleRadius = 0.34f, Twist = 0.25f, Wall = 0.22f, Preset = 0 };
        var robotCp = new ControlParams
        {
            TargetX = 1.45f, TargetY = 1.35f, TargetZ = -0.35f,
            Damping = 0.08f, StepGain = 4.5f, RepulseGain = 1.4f,
            SafeDist = 0.35f, MaxJointVel = 4.0f, Dt = 0.001f, Substeps = 500
        };

        BenchMetrics RunManagedTenants()
        {
            // Resident in-memory CAD tenant state ON the .NET GC heap (64 live sessions!)
            var tenants = new ManagedCadKernel[liveTenants];
            Parallel.For(0, liveTenants, i =>
            {
                var k = new ManagedCadKernel(true);
                k.BuildMesh(cadPrm);
                tenants[i] = k;
            });

            var (g0, g1, g2, p0, a0) = SnapGc();
            var lats = new double[apiThreads * reqsPerThread];
            long t0 = Stopwatch.GetTimestamp();
            Parallel.For(0, apiThreads, w =>
            {
                var robot = new ManagedRobotController();
                for (int r = 0; r < reqsPerThread; r++)
                {
                    long ts = Stopwatch.GetTimestamp();
                    // Same ASP.NET Core request DTO / LOH JSON buffer churn (~160 KB/req)
                    var dto = new byte[160 * 1024];
                    dto[0] = (byte)(r & 0xFF);
                    robot.StepControl(robotCp);
                    lats[w * reqsPerThread + r] = Stopwatch.GetElapsedTime(ts).TotalMilliseconds;
                }
            });
            double wallMs = Stopwatch.GetElapsedTime(t0).TotalMilliseconds;
            // Also measure 1 blocking Gen 2 GC pause against the live resident working set
            long gcT0 = Stopwatch.GetTimestamp();
            GC.Collect(2, GCCollectionMode.Forced, true, true);
            double fullGen2Ms = Stopwatch.GetElapsedTime(gcT0).TotalMilliseconds;

            var (p50, p99, max) = Percentiles(lats);
            long allocMb = Math.Max(0, (GC.GetTotalAllocatedBytes(true) - a0) / (1024 * 1024));
            long heapMb = GC.GetTotalMemory(false) / (1024 * 1024);
            double gcPause = (GC.GetTotalPauseDuration() - p0).TotalMilliseconds;
            double rps = (apiThreads * reqsPerThread) / (wallMs / 1000.0);
            GC.KeepAlive(tenants);
            return new BenchMetrics("Pure C# (64 tenants ON GC heap)", wallMs, rps, "r/s", p50, p99, max, allocMb, heapMb,
                GC.CollectionCount(0) - g0, GC.CollectionCount(1) - g1, GC.CollectionCount(2) - g2, gcPause, $"G2={fullGen2Ms:F2}ms");
        }

        BenchMetrics RunOffHeapTenants()
        {
            // Resident in-memory CAD tenant state 100% OFF the .NET GC heap (64 live sessions built concurrently!)
            var tenants = new nint[liveTenants];
            Parallel.For(0, liveTenants, i =>
            {
                nint h = ftlcCad.Create();
                var lp = cadPrm;
                ftlcCad.BuildMesh(h, &lp);
                tenants[i] = h;
            });

            var (g0, g1, g2, p0, a0) = SnapGc();
            var lats = new double[apiThreads * reqsPerThread];
            long t0 = Stopwatch.GetTimestamp();
            Parallel.For(0, apiThreads, w =>
            {
                nint robot = ftlcRobot.Create();
                var lcp = robotCp;
                for (int r = 0; r < reqsPerThread; r++)
                {
                    long ts = Stopwatch.GetTimestamp();
                    // Identical ASP.NET Core request DTO / LOH JSON buffer churn (~160 KB/req)
                    var dto = new byte[160 * 1024];
                    dto[0] = (byte)(r & 0xFF);
                    ftlcRobot.Step(robot, &lcp);
                    lats[w * reqsPerThread + r] = Stopwatch.GetElapsedTime(ts).TotalMilliseconds;
                }
                ftlcRobot.Destroy(robot);
            });
            double wallMs = Stopwatch.GetElapsedTime(t0).TotalMilliseconds;
            // Measure 1 blocking Gen 2 GC pause against the live resident working set
            long gcT0 = Stopwatch.GetTimestamp();
            GC.Collect(2, GCCollectionMode.Forced, true, true);
            double fullGen2Ms = Stopwatch.GetElapsedTime(gcT0).TotalMilliseconds;

            var (p50, p99, max) = Percentiles(lats);
            long allocMb = Math.Max(0, (GC.GetTotalAllocatedBytes(true) - a0) / (1024 * 1024));
            long heapMb = GC.GetTotalMemory(false) / (1024 * 1024);
            double gcPause = (GC.GetTotalPauseDuration() - p0).TotalMilliseconds;
            double rps = (apiThreads * reqsPerThread) / (wallMs / 1000.0);
            Parallel.For(0, liveTenants, i => ftlcCad.Destroy(tenants[i]));
            return new BenchMetrics("FTLC C++23 (64 tenants OFF-heap)", wallMs, rps, "r/s", p50, p99, max, allocMb, heapMb,
                GC.CollectionCount(0) - g0, GC.CollectionCount(1) - g1, GC.CollectionCount(2) - g2, gcPause, $"G2={fullGen2Ms:F2}ms");
        }

        var rows = new[] { RunManagedTenants(), RunOffHeapTenants() };
        PrintTable("BENCH 4: Multi-Tenant Backend GC Pause Stress (64 live CAD sessions + 8 API threads × 250 reqs)", rows);
    }

    public static void Main(string[] args)
    {
        string dir = args.Length > 0 ? args[0] : "/tmp/ftlc_stress";
        Console.WriteLine($"FTLC <-> .NET 10 Backend Stress Test Suite");
        Console.WriteLine($"Runtime: {Environment.Version} | GC: {(GCSettings.IsServerGC ? "Server" : "Workstation")} | CPUs: {Environment.ProcessorCount}");

        using var ftlcRobot = new NativeRobotLib(Path.Combine(dir, "librobot_ftlc.so"));
        using var ftlcCad = new NativeCadLib(Path.Combine(dir, "libcad_ftlc.so"));
        using var ftlcFluid = new NativeFluidLib(Path.Combine(dir, "libfluid_ftlc.so"));

        using var gccRobot = File.Exists(Path.Combine(dir, "librobot_gcc.so")) ? new NativeRobotLib(Path.Combine(dir, "librobot_gcc.so")) : null;
        using var gccCad = File.Exists(Path.Combine(dir, "libcad_gcc.so")) ? new NativeCadLib(Path.Combine(dir, "libcad_gcc.so")) : null;
        using var gccFluid = File.Exists(Path.Combine(dir, "libfluid_gcc.so")) ? new NativeFluidLib(Path.Combine(dir, "libfluid_gcc.so")) : null;

        RunRoboticsBench(ftlcRobot, gccRobot);
        RunCadBench(ftlcCad, gccCad);
        RunFluidBench(ftlcFluid, gccFluid);
        RunMultiTenantGcBench(ftlcCad, ftlcRobot);
    }
}
