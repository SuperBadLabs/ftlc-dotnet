using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.IO;
using System.Runtime.InteropServices;
using System.Text.Json;
using System.Threading;
using System.Threading.Tasks;
using Microsoft.AspNetCore.Builder;
using Microsoft.AspNetCore.Hosting;
using Microsoft.AspNetCore.Http;

[StructLayout(LayoutKind.Sequential)]
public struct Rgba32 { public byte R, G, B, A; }

[StructLayout(LayoutKind.Sequential)]
public struct Particle { public float X, Y, Vx, Vy, Density, NearDensity; }

[StructLayout(LayoutKind.Sequential)]
public struct SimParams
{
    public float GravityX, GravityY, RestDensity, Stiffness, NearStiffness, Viscosity, SmoothRadius, Dt;
    public float MouseX, MouseY, MouseVx, MouseVy, MouseRadius, MouseStrength;
    public int MouseMode;
}

[StructLayout(LayoutKind.Sequential)]
public struct SimStats
{
    public int ParticleCount;
    public float MaxSpeed;
    public float AvgDensity;
    public long NeighborPairs;
}

public sealed unsafe class LoadedFluidEngine : IDisposable
{
    public int Version { get; }
    public long SoBytes { get; }
    public double CompileMs { get; }
    public string InteropCs { get; }
    public string[] Symbols { get; }

    public const float DomainW = 16.0f;
    public const float DomainH = 9.0f;

    private nint _lib;
    private nint _world;
    private readonly delegate* unmanaged[Cdecl]<nint> _create;
    private readonly delegate* unmanaged[Cdecl]<nint, void> _destroy;
    private readonly delegate* unmanaged[Cdecl]<nint, float, float, int, void> _initDam;
    private readonly delegate* unmanaged[Cdecl]<nint, int> _count;
    private readonly delegate* unmanaged[Cdecl]<nint, Particle*, int, int> _export;
    private readonly delegate* unmanaged[Cdecl]<nint, float, float, Particle*, int, void> _import;
    private readonly delegate* unmanaged[Cdecl]<nint, SimParams*, SimStats> _step;
    private readonly delegate* unmanaged[Cdecl]<nint, int, int, int, int, Rgba32*, int, void> _renderBand;

    public LoadedFluidEngine(int version, string soPath, double compileMs, string interopCs, string[] symbols,
                             Particle[]? carryover = null, int initialParticles = 3200)
    {
        Version = version;
        SoBytes = new FileInfo(soPath).Length;
        CompileMs = compileMs;
        InteropCs = interopCs;
        Symbols = symbols;

        _lib = NativeLibrary.Load(soPath);
        _create = (delegate* unmanaged[Cdecl]<nint>)NativeLibrary.GetExport(_lib, "FluidWorld_create");
        _destroy = (delegate* unmanaged[Cdecl]<nint, void>)NativeLibrary.GetExport(_lib, "FluidWorld_destroy");
        _initDam = (delegate* unmanaged[Cdecl]<nint, float, float, int, void>)NativeLibrary.GetExport(_lib, "FluidWorld_init_dam_break");
        _count = (delegate* unmanaged[Cdecl]<nint, int>)NativeLibrary.GetExport(_lib, "FluidWorld_particle_count");
        _export = (delegate* unmanaged[Cdecl]<nint, Particle*, int, int>)NativeLibrary.GetExport(_lib, "FluidWorld_export_particles");
        _import = (delegate* unmanaged[Cdecl]<nint, float, float, Particle*, int, void>)NativeLibrary.GetExport(_lib, "FluidWorld_import_particles");
        _step = (delegate* unmanaged[Cdecl]<nint, SimParams*, SimStats>)NativeLibrary.GetExport(_lib, "FluidWorld_step");
        _renderBand = (delegate* unmanaged[Cdecl]<nint, int, int, int, int, Rgba32*, int, void>)NativeLibrary.GetExport(_lib, "FluidWorld_render_band");

        _world = _create();
        if (carryover is { Length: > 0 })
        {
            fixed (Particle* p = carryover) _import(_world, DomainW, DomainH, p, carryover.Length);
        }
        else
        {
            _initDam(_world, DomainW, DomainH, initialParticles);
        }
    }

    public void Reset(int count) => _initDam(_world, DomainW, DomainH, count);

    public Particle[] SnapshotParticles()
    {
        int n = _count(_world);
        if (n <= 0) return [];
        var arr = new Particle[n];
        fixed (Particle* p = arr) _export(_world, p, n);
        return arr;
    }

    public (SimStats stats, double simMs, double renderMs, long gcAlloc) StepAndRender(SimParams sp, int w, int h, byte[] rgbaOut)
    {
        long a0 = GC.GetAllocatedBytesForCurrentThread();
        var sw = Stopwatch.StartNew();
        // Run 2 substeps per frame for ultra-crisp incompressible liquid feel!
        SimParams sub = sp;
        sub.Dt = sp.Dt * 0.5f;
        _ = _step(_world, &sub);
        SimStats st = _step(_world, &sub);
        sw.Stop();
        double simMs = sw.Elapsed.TotalMilliseconds;

        sw.Restart();
        int bands = Math.Min(32, h);
        int bandH = (h + bands - 1) / bands;
        fixed (byte* pRaw = rgbaOut)
        {
            Rgba32* pixels = (Rgba32*)pRaw;
            nint worldPtr = _world;
            var fn = _renderBand;
            Parallel.For(0, bands, b =>
            {
                int y0 = b * bandH;
                int y1 = Math.Min(y0 + bandH, h);
                fn(worldPtr, w, h, y0, y1, pixels, w * h);
            });
        }
        sw.Stop();
        long a1 = GC.GetAllocatedBytesForCurrentThread();
        return (st, simMs, sw.Elapsed.TotalMilliseconds, Math.Max(0, a1 - a0));
    }

    public void Dispose()
    {
        if (_world != 0) { _destroy(_world); _world = 0; }
        if (_lib != 0) { NativeLibrary.Free(_lib); _lib = 0; }
    }
}

public sealed class FluidHotHost
{
    private readonly string _ftlcPath;
    private readonly string _workDir;
    private readonly object _lock = new();
    private LoadedFluidEngine? _active;
    private int _version;

    public string CurrentCpp { get; private set; } = "";
    public string CurrentCs { get; private set; } = "";

    public FluidHotHost(string ftlcPath, string initialCpp, string initialCs)
    {
        _ftlcPath = ftlcPath;
        _workDir = Path.Combine(Path.GetTempPath(), "ftlc_fluid_studio_work");
        Directory.CreateDirectory(_workDir);
        CurrentCpp = initialCpp;
        CurrentCs = initialCs;
        var res = CompileAndSwap(initialCpp, initialCs, preserveState: false);
        if (!res.Ok) throw new Exception("Initial FTLC fluid compile failed:\n" + res.Diagnostics);
    }

    public record CompileResult(bool Ok, int Version, double CompileMs, long SoBytes, string Diagnostics, string InteropCs, string[] Symbols);

    public CompileResult CompileAndSwap(string cppCode, string csCode, bool preserveState = true)
    {
        int nextVer = Interlocked.Increment(ref _version);
        string cppPath = Path.Combine(_workDir, "fluid_sim.cpp");
        string csPath = Path.Combine(_workDir, "FluidModels.cs");
        string soPath = Path.Combine(_workDir, $"libfluidsim_v{nextVer}.so");
        string genDir = Path.Combine(_workDir, $"gen_v{nextVer}");

        File.WriteAllText(cppPath, cppCode);
        File.WriteAllText(csPath, csCode);

        var psi = new ProcessStartInfo
        {
            FileName = _ftlcPath,
            WorkingDirectory = _workDir,
            RedirectStandardOutput = true,
            RedirectStandardError = true,
            UseShellExecute = false,
        };
        psi.ArgumentList.Add("-shared");
        psi.ArgumentList.Add("-O3");
        psi.ArgumentList.Add(cppPath);
        psi.ArgumentList.Add("-o");
        psi.ArgumentList.Add(soPath);
        psi.ArgumentList.Add($"--plugin-out={genDir}");

        var sw = Stopwatch.StartNew();
        using var proc = Process.Start(psi)!;
        string stdout = proc.StandardOutput.ReadToEnd();
        string stderr = proc.StandardError.ReadToEnd();
        proc.WaitForExit();
        sw.Stop();
        double compileMs = sw.Elapsed.TotalMilliseconds;

        string diag = (stdout + stderr).Trim();
        if (proc.ExitCode != 0)
        {
            return new CompileResult(false, _active?.Version ?? 0, compileMs, _active?.SoBytes ?? 0,
                string.IsNullOrEmpty(diag) ? $"ftlc exited with code {proc.ExitCode}" : diag,
                _active?.InteropCs ?? "", _active?.Symbols ?? []);
        }

        string interopPath = Path.Combine(genDir, "Interop.g.cs");
        string interopCs = File.Exists(interopPath) ? File.ReadAllText(interopPath) : "// (no interop declarations)";
        string[] symbols = ReadSymbols(soPath);

        lock (_lock)
        {
            // Stateful hot-swap: preserve every live particle's position & velocity across the .so swap!
            Particle[]? carryover = (preserveState && _active != null) ? _active.SnapshotParticles() : null;
            LoadedFluidEngine nextEngine;
            try
            {
                nextEngine = new LoadedFluidEngine(nextVer, soPath, compileMs, interopCs, symbols, carryover);
            }
            catch (Exception ex)
            {
                return new CompileResult(false, _active?.Version ?? 0, compileMs, _active?.SoBytes ?? 0,
                    $"Compiled .so in {compileMs:F1} ms, but hot-swap failed: {ex.Message}", interopCs, symbols);
            }

            LoadedFluidEngine? old = _active;
            _active = nextEngine;
            CurrentCpp = cppCode;
            CurrentCs = csCode;
            old?.Dispose();

            string stateMsg = carryover != null ? $" (preserved {carryover.Length:N0} live particles mid-splash!)" : "";
            return new CompileResult(true, nextVer, compileMs, nextEngine.SoBytes,
                $"Compiled libfluidsim_v{nextVer}.so ({nextEngine.SoBytes / 1024.0:F1} KB, 0 external deps) & hot-swapped in {compileMs:F2} ms{stateMsg}",
                interopCs, symbols);
        }
    }

    private static string[] ReadSymbols(string soPath)
    {
        try
        {
            var psi = new ProcessStartInfo("nm", $"-D --defined-only \"{soPath}\"")
            {
                RedirectStandardOutput = true,
                UseShellExecute = false,
            };
            using var p = Process.Start(psi)!;
            string text = p.StandardOutput.ReadToEnd();
            p.WaitForExit();
            var list = new List<string>();
            foreach (string line in text.Split('\n', StringSplitOptions.RemoveEmptyEntries))
            {
                string[] parts = line.Split(' ', StringSplitOptions.RemoveEmptyEntries);
                if (parts.Length >= 3) list.Add(parts[2]);
            }
            return list.ToArray();
        }
        catch { return []; }
    }

    public T WithEngine<T>(Func<LoadedFluidEngine, T> fn)
    {
        lock (_lock) return fn(_active!);
    }
}

public class Program
{
    public static void Main(string[] args)
    {
        string ftlcPath = Environment.GetEnvironmentVariable("FTLC_PLUGINS") ?? "ftlc-plugins";
        string dir = Directory.GetCurrentDirectory();
        string initialCpp = File.ReadAllText(Path.Combine(dir, "fluid_sim.cpp"));
        string initialCs = File.ReadAllText(Path.Combine(dir, "FluidModels.cs"));

        var host = new FluidHotHost(ftlcPath, initialCpp, initialCs);

        var builder = WebApplication.CreateBuilder(args);
        string port = Environment.GetEnvironmentVariable("PORT") ?? "5051";
        builder.WebHost.UseUrls($"http://127.0.0.1:{port}");
        var app = builder.Build();

        app.UseDefaultFiles();
        app.UseStaticFiles();

        byte[] frameBuf = new byte[640 * 360 * 4];

        app.MapGet("/api/state", () => host.WithEngine(eng => Results.Json(new
        {
            cpp = host.CurrentCpp,
            cs = host.CurrentCs,
            interopCs = eng.InteropCs,
            version = eng.Version,
            compileMs = Math.Round(eng.CompileMs, 2),
            soBytes = eng.SoBytes,
            symbols = eng.Symbols,
        })));

        app.MapPost("/api/reset", (HttpContext ctx) =>
        {
            int count = int.TryParse(ctx.Request.Query["count"], out int c) ? Math.Clamp(c, 500, 10000) : 3200;
            host.WithEngine(eng => { eng.Reset(count); return 0; });
            return Results.Ok(new { ok = true, count });
        });

        app.MapPost("/api/compile", async (HttpRequest req) =>
        {
            using var doc = await JsonDocument.ParseAsync(req.Body);
            string cpp = doc.RootElement.GetProperty("cpp").GetString() ?? "";
            string cs = doc.RootElement.GetProperty("cs").GetString() ?? "";
            var res = host.CompileAndSwap(cpp, cs, preserveState: true);
            return Results.Json(new
            {
                ok = res.Ok,
                version = res.Version,
                compileMs = Math.Round(res.CompileMs, 2),
                soBytes = res.SoBytes,
                diagnostics = res.Diagnostics,
                interopCs = res.InteropCs,
                symbols = res.Symbols,
            });
        });

        app.MapGet("/api/step", (HttpContext ctx) =>
        {
            var q = ctx.Request.Query;
            int w = Math.Clamp(int.TryParse(q["w"], out int wi) ? wi : 640, 320, 960);
            int h = Math.Clamp(int.TryParse(q["h"], out int hi) ? hi : 360, 180, 540);
            if (frameBuf.Length != w * h * 4) frameBuf = new byte[w * h * 4];

            float F(string key, float def) => float.TryParse(q[key], out float v) ? v : def;
            var sp = new SimParams
            {
                GravityX = F("gx", 0.0f),
                GravityY = F("gy", 11.5f),
                RestDensity = F("rho", 2.4f),
                Stiffness = F("k", 2.8f),
                NearStiffness = F("kn", 5.5f),
                Viscosity = F("visc", 0.14f),
                SmoothRadius = F("r", 0.42f),
                Dt = 0.016f,
                MouseX = F("mx", 0.0f),
                MouseY = F("my", 0.0f),
                MouseVx = F("mvx", 0.0f),
                MouseVy = F("mvy", 0.0f),
                MouseRadius = F("mr", 2.0f),
                MouseStrength = F("ms", 1.2f),
                MouseMode = int.TryParse(q["mm"], out int mm) ? mm : 0,
            };

            var res = host.WithEngine(eng =>
            {
                var (st, simMs, renMs, alloc) = eng.StepAndRender(sp, w, h, frameBuf);
                return (st, simMs, renMs, alloc, ver: eng.Version, bytes: eng.SoBytes);
            });

            ctx.Response.Headers["X-Sim-Ms"] = res.simMs.ToString("F2");
            ctx.Response.Headers["X-Render-Ms"] = res.renMs.ToString("F2");
            ctx.Response.Headers["X-Particles"] = res.st.ParticleCount.ToString();
            ctx.Response.Headers["X-Pairs"] = res.st.NeighborPairs.ToString();
            ctx.Response.Headers["X-Gc-Alloc"] = res.alloc.ToString();
            ctx.Response.Headers["X-Engine-Version"] = res.ver.ToString();
            ctx.Response.Headers["X-So-Bytes"] = res.bytes.ToString();
            ctx.Response.Headers["Cache-Control"] = "no-store";
            return Results.Bytes(frameBuf, "application/octet-stream");
        });

        Console.WriteLine($"FTLC <-> .NET 10 Real-Time SPH Fluid Studio running on http://127.0.0.1:{port}");
        app.Run();
    }
}
