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

public enum MaterialKind : byte { Matte = 0, Metal = 1, Glass = 2, Emissive = 3 }

[StructLayout(LayoutKind.Sequential)]
public struct Rgba32 { public byte R, G, B, A; }

[StructLayout(LayoutKind.Sequential)]
public struct Vec3 { public float X, Y, Z; }

[StructLayout(LayoutKind.Sequential)]
public struct Sphere
{
    public Vec3 Center;
    public float Radius;
    public Vec3 Color;
    public float Roughness;
    public MaterialKind Material;
}

[StructLayout(LayoutKind.Sequential)]
public struct Camera
{
    public Vec3 Eye;
    public Vec3 Target;
    public float FovDeg;
    public int Width;
    public int Height;
    public int SamplesPerPixel;
}

[StructLayout(LayoutKind.Sequential)]
public struct RenderStats
{
    public long RaysTraced;
    public int Width;
    public int Height;
    public float AvgBrightness;
}

[StructLayout(LayoutKind.Sequential)]
public struct ShaderParams
{
    public float center_x;
    public float center_y;
    public float zoom;
    public float time;
    public int width;
    public int height;
    public int max_iter;
}

public sealed unsafe class LoadedFtlcEngine : IDisposable
{
    public int Version { get; }
    public long SoBytes { get; }
    public double CompileMs { get; }
    public string InteropCs { get; }
    public string[] Symbols { get; }

    private nint _lib;
    private nint _scene;
    private readonly delegate* unmanaged[Cdecl]<nint> _create;
    private readonly delegate* unmanaged[Cdecl]<nint, void> _destroy;
    private readonly delegate* unmanaged[Cdecl]<nint, Sphere*, void> _addSphere;
    private readonly delegate* unmanaged[Cdecl]<nint, Camera*, int, int, Rgba32*, int, RenderStats> _renderBand;
    private readonly delegate* unmanaged[Cdecl]<ShaderParams*, int, int, Rgba32*, int, long> _renderJuliaBand;

    public LoadedFtlcEngine(int version, string soPath, double compileMs, string interopCs, string[] symbols)
    {
        Version = version;
        SoBytes = new FileInfo(soPath).Length;
        CompileMs = compileMs;
        InteropCs = interopCs;
        Symbols = symbols;

        _lib = NativeLibrary.Load(soPath);
        _create = (delegate* unmanaged[Cdecl]<nint>)NativeLibrary.GetExport(_lib, "RayScene_create");
        _destroy = (delegate* unmanaged[Cdecl]<nint, void>)NativeLibrary.GetExport(_lib, "RayScene_destroy");
        _addSphere = (delegate* unmanaged[Cdecl]<nint, Sphere*, void>)NativeLibrary.GetExport(_lib, "RayScene_add_sphere");
        _renderBand = (delegate* unmanaged[Cdecl]<nint, Camera*, int, int, Rgba32*, int, RenderStats>)NativeLibrary.GetExport(_lib, "RayScene_render_band");
        _renderJuliaBand = (delegate* unmanaged[Cdecl]<ShaderParams*, int, int, Rgba32*, int, long>)NativeLibrary.GetExport(_lib, "render_julia_band");

        _scene = _create();
        PopulateDefaultScene();
    }

    private void PopulateDefaultScene()
    {
        Sphere[] spheres =
        [
            new Sphere { Center = new Vec3 { X = 0.0f,  Y = 1.15f, Z = 0.0f  }, Radius = 1.15f, Color = new Vec3 { X = 0.92f, Y = 0.95f, Z = 1.00f }, Roughness = 0.04f, Material = MaterialKind.Metal },
            new Sphere { Center = new Vec3 { X = -2.35f,Y = 0.85f, Z = 0.65f }, Radius = 0.85f, Color = new Vec3 { X = 0.95f, Y = 0.24f, Z = 0.32f }, Roughness = 0.45f, Material = MaterialKind.Matte },
            new Sphere { Center = new Vec3 { X = 2.35f, Y = 0.95f, Z = 0.55f }, Radius = 0.95f, Color = new Vec3 { X = 1.00f, Y = 0.76f, Z = 0.30f }, Roughness = 0.14f, Material = MaterialKind.Metal },
            new Sphere { Center = new Vec3 { X = -1.75f,Y = 2.65f, Z = -0.85f}, Radius = 0.30f, Color = new Vec3 { X = 0.10f, Y = 0.92f, Z = 1.00f }, Roughness = 0.00f, Material = MaterialKind.Emissive },
            new Sphere { Center = new Vec3 { X = 1.85f, Y = 2.55f, Z = -0.75f}, Radius = 0.26f, Color = new Vec3 { X = 1.00f, Y = 0.20f, Z = 0.68f }, Roughness = 0.00f, Material = MaterialKind.Emissive },
            new Sphere { Center = new Vec3 { X = -0.85f,Y = 0.42f, Z = -1.65f}, Radius = 0.42f, Color = new Vec3 { X = 0.22f, Y = 0.52f, Z = 1.00f }, Roughness = 0.08f, Material = MaterialKind.Metal },
            new Sphere { Center = new Vec3 { X = 1.05f, Y = 0.36f, Z = -1.55f}, Radius = 0.36f, Color = new Vec3 { X = 0.18f, Y = 0.90f, Z = 0.55f }, Roughness = 0.12f, Material = MaterialKind.Metal },
            new Sphere { Center = new Vec3 { X = 0.35f, Y = 1.65f, Z = 3.25f }, Radius = 1.65f, Color = new Vec3 { X = 0.55f, Y = 0.32f, Z = 0.95f }, Roughness = 0.18f, Material = MaterialKind.Metal },
        ];
        fixed (Sphere* p = spheres)
        {
            for (int i = 0; i < spheres.Length; i++) _addSphere(_scene, p + i);
        }
    }

    public (long rays, double ms, long gcAlloc) RenderRay(Camera cam, byte[] rgbaOut)
    {
        int w = cam.Width, h = cam.Height;
        int bands = Math.Min(36, h);
        int bandH = (h + bands - 1) / bands;
        long totalRays = 0;

        long a0 = GC.GetAllocatedBytesForCurrentThread();
        var sw = Stopwatch.StartNew();
        fixed (byte* pRaw = rgbaOut)
        {
            Rgba32* pixels = (Rgba32*)pRaw;
            nint scenePtr = _scene;
            var fn = _renderBand;
            Parallel.For(0, bands, b =>
            {
                int y0 = b * bandH;
                int y1 = Math.Min(y0 + bandH, h);
                Camera localCam = cam;
                RenderStats st = fn(scenePtr, &localCam, y0, y1, pixels, w * h);
                Interlocked.Add(ref totalRays, st.RaysTraced);
            });
        }
        sw.Stop();
        long a1 = GC.GetAllocatedBytesForCurrentThread();
        return (totalRays, sw.Elapsed.TotalMilliseconds, Math.Max(0, a1 - a0));
    }

    public (long iters, double ms, long gcAlloc) RenderFractal(ShaderParams sp, byte[] rgbaOut)
    {
        int w = sp.width, h = sp.height;
        int bands = Math.Min(36, h);
        int bandH = (h + bands - 1) / bands;
        long totalIters = 0;

        long a0 = GC.GetAllocatedBytesForCurrentThread();
        var sw = Stopwatch.StartNew();
        fixed (byte* pRaw = rgbaOut)
        {
            Rgba32* pixels = (Rgba32*)pRaw;
            var fn = _renderJuliaBand;
            Parallel.For(0, bands, b =>
            {
                int y0 = b * bandH;
                int y1 = Math.Min(y0 + bandH, h);
                ShaderParams localSp = sp;
                long it = fn(&localSp, y0, y1, pixels, w * h);
                Interlocked.Add(ref totalIters, it);
            });
        }
        sw.Stop();
        long a1 = GC.GetAllocatedBytesForCurrentThread();
        return (totalIters, sw.Elapsed.TotalMilliseconds, Math.Max(0, a1 - a0));
    }

    public void Dispose()
    {
        if (_scene != 0) { _destroy(_scene); _scene = 0; }
        if (_lib != 0) { NativeLibrary.Free(_lib); _lib = 0; }
    }
}

public sealed class HotReloadHost
{
    private readonly string _ftlcPath;
    private readonly string _workDir;
    private readonly ReaderWriterLockSlim _rw = new();
    private LoadedFtlcEngine? _active;
    private int _version;

    public string CurrentCpp { get; private set; } = "";
    public string CurrentCs { get; private set; } = "";

    public HotReloadHost(string ftlcPath, string initialCpp, string initialCs)
    {
        _ftlcPath = ftlcPath;
        _workDir = Path.Combine(Path.GetTempPath(), "ftlc_dotnet_studio_work");
        Directory.CreateDirectory(_workDir);
        CurrentCpp = initialCpp;
        CurrentCs = initialCs;
        var res = CompileAndSwap(initialCpp, initialCs);
        if (!res.Ok) throw new Exception("Initial FTLC compile failed:\n" + res.Diagnostics);
    }

    public record CompileResult(bool Ok, int Version, double CompileMs, long SoBytes, string Diagnostics, string InteropCs, string[] Symbols);

    public CompileResult CompileAndSwap(string cppCode, string csCode)
    {
        int nextVer = Interlocked.Increment(ref _version);
        string cppPath = Path.Combine(_workDir, "raytracer.cpp");
        string csPath = Path.Combine(_workDir, "GfxModels.cs");
        string soPath = Path.Combine(_workDir, $"libgfxengine_v{nextVer}.so");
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
        string[] symbols = ReadExportedSymbols(soPath);

        LoadedFtlcEngine nextEngine;
        try
        {
            nextEngine = new LoadedFtlcEngine(nextVer, soPath, compileMs, interopCs, symbols);
        }
        catch (Exception ex)
        {
            return new CompileResult(false, _active?.Version ?? 0, compileMs, _active?.SoBytes ?? 0,
                $"Compiled .so in {compileMs:F1} ms, but hot-swap failed: {ex.Message}",
                interopCs, symbols);
        }

        LoadedFtlcEngine? oldEngine;
        _rw.EnterWriteLock();
        try
        {
            oldEngine = _active;
            _active = nextEngine;
            CurrentCpp = cppCode;
            CurrentCs = csCode;
        }
        finally { _rw.ExitWriteLock(); }

        oldEngine?.Dispose();
        return new CompileResult(true, nextVer, compileMs, nextEngine.SoBytes,
            $"Compiled libgfxengine_v{nextVer}.so ({nextEngine.SoBytes / 1024.0:F1} KB, 0 external deps) & hot-swapped live in {compileMs:F2} ms!",
            interopCs, symbols);
    }

    private static string[] ReadExportedSymbols(string soPath)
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

    public T WithEngine<T>(Func<LoadedFtlcEngine, T> fn)
    {
        _rw.EnterReadLock();
        try { return fn(_active!); }
        finally { _rw.ExitReadLock(); }
    }
}

public class Program
{
    public static void Main(string[] args)
    {
        string ftlcPath = Environment.GetEnvironmentVariable("FTLC_PLUGINS") ?? "ftlc-plugins";
        string seedDir = Path.Combine(Directory.GetCurrentDirectory(), "seed");
        string initialCpp = File.ReadAllText(Path.Combine(seedDir, "raytracer.cpp"));
        string initialCs = File.ReadAllText(Path.Combine(seedDir, "GfxModels.cs"));

        var host = new HotReloadHost(ftlcPath, initialCpp, initialCs);

        var builder = WebApplication.CreateBuilder(args);
        string port = Environment.GetEnvironmentVariable("PORT") ?? "5050";
        builder.WebHost.UseUrls($"http://127.0.0.1:{port}");
        var app = builder.Build();

        app.UseDefaultFiles();
        app.UseStaticFiles();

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

        app.MapPost("/api/compile", async (HttpRequest req) =>
        {
            using var doc = await JsonDocument.ParseAsync(req.Body);
            string cpp = doc.RootElement.GetProperty("cpp").GetString() ?? "";
            string cs = doc.RootElement.GetProperty("cs").GetString() ?? "";
            var res = host.CompileAndSwap(cpp, cs);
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

        app.MapGet("/api/frame", (HttpContext ctx) =>
        {
            var q = ctx.Request.Query;
            string mode = q["mode"].ToString();
            int w = Math.Clamp(int.TryParse(q["w"], out int wi) ? wi : 800, 160, 1280);
            int h = Math.Clamp(int.TryParse(q["h"], out int hi) ? hi : 450, 90, 720);
            byte[] buf = new byte[w * h * 4];

            var info = host.WithEngine(eng =>
            {
                if (mode == "fractal")
                {
                    var sp = new ShaderParams
                    {
                        center_x = float.TryParse(q["cx"], out float cx) ? cx : -0.34f,
                        center_y = float.TryParse(q["cy"], out float cy) ? cy : 0.12f,
                        zoom = float.TryParse(q["zoom"], out float zm) ? zm : 2.85f,
                        time = float.TryParse(q["time"], out float tm) ? tm : 0.35f,
                        width = w,
                        height = h,
                        max_iter = Math.Clamp(int.TryParse(q["iter"], out int it) ? it : 220, 40, 500),
                    };
                    var (iters, ms, alloc) = eng.RenderFractal(sp, buf);
                    return (work: iters, ms, alloc, ver: eng.Version, bytes: eng.SoBytes);
                }
                else
                {
                    float yaw = float.TryParse(q["yaw"], out float yv) ? yv : 0.04f;
                    float pitch = float.TryParse(q["pitch"], out float pv) ? pv : 0.24f;
                    float dist = float.TryParse(q["dist"], out float dv) ? dv : 5.8f;
                    int spp = int.TryParse(q["spp"], out int sv) ? sv : 1;
                    float eyeX = MathF.Sin(yaw) * MathF.Cos(pitch) * dist;
                    float eyeY = Math.Max(0.25f, 0.95f + MathF.Sin(pitch) * dist);
                    float eyeZ = -MathF.Cos(yaw) * MathF.Cos(pitch) * dist;
                    var cam = new Camera
                    {
                        Eye = new Vec3 { X = eyeX, Y = eyeY, Z = eyeZ },
                        Target = new Vec3 { X = 0.0f, Y = 0.95f, Z = 0.2f },
                        FovDeg = 42.0f,
                        Width = w,
                        Height = h,
                        SamplesPerPixel = spp,
                    };
                    var (rays, ms, alloc) = eng.RenderRay(cam, buf);
                    return (work: rays, ms, alloc, ver: eng.Version, bytes: eng.SoBytes);
                }
            });

            ctx.Response.Headers["X-Render-Ms"] = info.ms.ToString("F2");
            ctx.Response.Headers["X-Work-Count"] = info.work.ToString();
            ctx.Response.Headers["X-Gc-Alloc"] = info.alloc.ToString();
            ctx.Response.Headers["X-Engine-Version"] = info.ver.ToString();
            ctx.Response.Headers["X-So-Bytes"] = info.bytes.ToString();
            ctx.Response.Headers["Cache-Control"] = "no-store";
            return Results.Bytes(buf, "application/octet-stream");
        });

        Console.WriteLine($"FTLC <-> .NET 10 Live Interop Studio running on http://127.0.0.1:{port}");
        app.Run();
    }
}
