using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.IO;
using System.Runtime.InteropServices;
using System.Text.Json;
using System.Threading;
using Microsoft.AspNetCore.Builder;
using Microsoft.AspNetCore.Hosting;
using Microsoft.AspNetCore.Http;

[StructLayout(LayoutKind.Sequential)]
public struct Vec3 { public float X, Y, Z; }

[StructLayout(LayoutKind.Sequential)]
public struct Obstacle { public float X, Y, Z, Radius; }

[StructLayout(LayoutKind.Sequential)]
public struct JointState { public float Q0, Q1, Q2, Q3, Q4, Q5; }

[StructLayout(LayoutKind.Sequential)]
public struct ControlParams
{
    public float TargetX, TargetY, TargetZ;
    public float Damping, StepGain, RepulseGain, SafeDist, MaxJointVel, Dt;
    public int Substeps;
}

[StructLayout(LayoutKind.Sequential)]
public struct ControlStats
{
    public float EndError, MinClearance, MaxJointSpeed;
    public int SubstepsRun, WarningActive;
}

[StructLayout(LayoutKind.Sequential)]
public struct LidarBeam
{
    public float Ox, Oy, Oz, Hx, Hy, Hz, Dist;
    public int Hit;
}

public sealed unsafe class LoadedRobotEngine : IDisposable
{
    public int Version { get; }
    public long SoBytes { get; }
    public double CompileMs { get; }
    public string InteropCs { get; }
    public string[] Symbols { get; }

    private nint _lib;
    private nint _ctrl;
    private readonly delegate* unmanaged[Cdecl]<nint> _create;
    private readonly delegate* unmanaged[Cdecl]<nint, void> _destroy;
    private readonly delegate* unmanaged[Cdecl]<nint, void> _reset;
    private readonly delegate* unmanaged[Cdecl]<nint, JointState> _getJoints;
    private readonly delegate* unmanaged[Cdecl]<nint, JointState*, void> _setJoints;
    private readonly delegate* unmanaged[Cdecl]<nint, void> _clearObs;
    private readonly delegate* unmanaged[Cdecl]<nint, Obstacle*, void> _addObs;
    private readonly delegate* unmanaged[Cdecl]<nint, Obstacle*, int, int> _copyObs;
    private readonly delegate* unmanaged[Cdecl]<nint, Vec3*, int, int> _copyPos;
    private readonly delegate* unmanaged[Cdecl]<nint, ControlParams*, ControlStats> _step;
    private readonly delegate* unmanaged[Cdecl]<nint, LidarBeam*, int, int> _lidar;

    public LoadedRobotEngine(int version, string soPath, double compileMs, string interopCs, string[] symbols,
                             JointState? carryoverJoints = null, Obstacle[]? carryoverObs = null)
    {
        Version = version;
        SoBytes = new FileInfo(soPath).Length;
        CompileMs = compileMs;
        InteropCs = interopCs;
        Symbols = symbols;

        _lib = NativeLibrary.Load(soPath);
        _create = (delegate* unmanaged[Cdecl]<nint>)NativeLibrary.GetExport(_lib, "RobotController_create");
        _destroy = (delegate* unmanaged[Cdecl]<nint, void>)NativeLibrary.GetExport(_lib, "RobotController_destroy");
        _reset = (delegate* unmanaged[Cdecl]<nint, void>)NativeLibrary.GetExport(_lib, "RobotController_reset_pose");
        _getJoints = (delegate* unmanaged[Cdecl]<nint, JointState>)NativeLibrary.GetExport(_lib, "RobotController_get_joints");
        _setJoints = (delegate* unmanaged[Cdecl]<nint, JointState*, void>)NativeLibrary.GetExport(_lib, "RobotController_set_joints");
        _clearObs = (delegate* unmanaged[Cdecl]<nint, void>)NativeLibrary.GetExport(_lib, "RobotController_clear_obstacles");
        _addObs = (delegate* unmanaged[Cdecl]<nint, Obstacle*, void>)NativeLibrary.GetExport(_lib, "RobotController_add_obstacle");
        _copyObs = (delegate* unmanaged[Cdecl]<nint, Obstacle*, int, int>)NativeLibrary.GetExport(_lib, "RobotController_copy_obstacles");
        _copyPos = (delegate* unmanaged[Cdecl]<nint, Vec3*, int, int>)NativeLibrary.GetExport(_lib, "RobotController_copy_joint_positions");
        _step = (delegate* unmanaged[Cdecl]<nint, ControlParams*, ControlStats>)NativeLibrary.GetExport(_lib, "RobotController_step_control");
        _lidar = (delegate* unmanaged[Cdecl]<nint, LidarBeam*, int, int>)NativeLibrary.GetExport(_lib, "RobotController_scan_lidar");

        _ctrl = _create();
        if (carryoverJoints is { } js) _setJoints(_ctrl, &js);
        if (carryoverObs != null)
        {
            _clearObs(_ctrl);
            fixed (Obstacle* p = carryoverObs)
                for (int i = 0; i < carryoverObs.Length; i++) _addObs(_ctrl, p + i);
        }
    }

    public JointState GetJoints() => _getJoints(_ctrl);
    public void Reset() => _reset(_ctrl);

    public Obstacle[] GetObstacles()
    {
        var buf = new Obstacle[32];
        int n;
        fixed (Obstacle* p = buf) n = _copyObs(_ctrl, p, buf.Length);
        return buf[..n];
    }

    public void SetObstacles(Obstacle[] obs)
    {
        _clearObs(_ctrl);
        fixed (Obstacle* p = obs)
            for (int i = 0; i < obs.Length; i++) _addObs(_ctrl, p + i);
    }

    public (ControlStats stats, JointState joints, Vec3[] pts, LidarBeam[] beams, Obstacle[] obs, double usPerTick, long gcAlloc)
        Step(ControlParams cp)
    {
        var pts = new Vec3[7];
        var beams = new LidarBeam[64];

        long a0 = GC.GetAllocatedBytesForCurrentThread();
        long t0 = Stopwatch.GetTimestamp();
        ControlStats st = _step(_ctrl, &cp);
        double elapsedUs = Stopwatch.GetElapsedTime(t0).TotalMicroseconds;
        long a1 = GC.GetAllocatedBytesForCurrentThread();

        int nPts, nBeams;
        fixed (Vec3* pp = pts) nPts = _copyPos(_ctrl, pp, 7);
        fixed (LidarBeam* pb = beams) nBeams = _lidar(_ctrl, pb, 64);

        double usPerTick = elapsedUs / Math.Max(1, st.SubstepsRun);
        return (st, _getJoints(_ctrl), pts[..nPts], beams[..nBeams], GetObstacles(), usPerTick, Math.Max(0, a1 - a0));
    }

    public void Dispose()
    {
        if (_ctrl != 0) { _destroy(_ctrl); _ctrl = 0; }
        if (_lib != 0) { NativeLibrary.Free(_lib); _lib = 0; }
    }
}

public sealed class RobotHotHost
{
    private readonly string _ftlcPath;
    private readonly string _workDir;
    private readonly object _lock = new();
    private LoadedRobotEngine? _active;
    private int _version;

    public string CurrentCpp { get; private set; } = "";
    public string CurrentCs { get; private set; } = "";

    public RobotHotHost(string ftlcPath, string initialCpp, string initialCs)
    {
        _ftlcPath = ftlcPath;
        _workDir = Path.Combine(Path.GetTempPath(), "ftlc_robot_studio_work");
        Directory.CreateDirectory(_workDir);
        CurrentCpp = initialCpp;
        CurrentCs = initialCs;
        var res = CompileAndSwap(initialCpp, initialCs, preserve: false);
        if (!res.Ok) throw new Exception("Initial FTLC robot compile failed:\n" + res.Diagnostics);
    }

    public record CompileResult(bool Ok, int Version, double CompileMs, long SoBytes, string Diagnostics, string InteropCs, string[] Symbols);

    public CompileResult CompileAndSwap(string cppCode, string csCode, bool preserve = true)
    {
        int nextVer = Interlocked.Increment(ref _version);
        string cppPath = Path.Combine(_workDir, "robot_ik.cpp");
        string csPath = Path.Combine(_workDir, "RobotModels.cs");
        string soPath = Path.Combine(_workDir, $"librobotik_v{nextVer}.so");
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
        string interopCs = File.Exists(interopPath) ? File.ReadAllText(interopPath) : "";
        string[] symbols = ReadSymbols(soPath);

        lock (_lock)
        {
            JointState? oldJ = (preserve && _active != null) ? _active.GetJoints() : null;
            Obstacle[]? oldO = (preserve && _active != null) ? _active.GetObstacles() : null;
            LoadedRobotEngine nextEngine;
            try
            {
                nextEngine = new LoadedRobotEngine(nextVer, soPath, compileMs, interopCs, symbols, oldJ, oldO);
            }
            catch (Exception ex)
            {
                return new CompileResult(false, _active?.Version ?? 0, compileMs, _active?.SoBytes ?? 0,
                    $"Compiled .so in {compileMs:F1} ms, but hot-swap failed: {ex.Message}", interopCs, symbols);
            }

            LoadedRobotEngine? old = _active;
            _active = nextEngine;
            CurrentCpp = cppCode;
            CurrentCs = csCode;
            old?.Dispose();

            string stateMsg = oldJ != null ? " (preserved live 6-DOF joint pose & obstacles mid-motion!)" : "";
            return new CompileResult(true, nextVer, compileMs, nextEngine.SoBytes,
                $"Compiled librobotik_v{nextVer}.so ({nextEngine.SoBytes / 1024.0:F1} KB, 0 external deps) & hot-swapped in {compileMs:F2} ms{stateMsg}",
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

    public T WithEngine<T>(Func<LoadedRobotEngine, T> fn)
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
        string initialCpp = File.ReadAllText(Path.Combine(dir, "robot_ik.cpp"));
        string initialCs = File.ReadAllText(Path.Combine(dir, "RobotModels.cs"));

        var host = new RobotHotHost(ftlcPath, initialCpp, initialCs);

        var builder = WebApplication.CreateBuilder(args);
        string port = Environment.GetEnvironmentVariable("PORT") ?? "5053";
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
            var res = host.CompileAndSwap(cpp, cs, preserve: true);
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

        app.MapPost("/api/obstacles", async (HttpRequest req) =>
        {
            using var doc = await JsonDocument.ParseAsync(req.Body);
            var list = new List<Obstacle>();
            foreach (var el in doc.RootElement.EnumerateArray())
            {
                list.Add(new Obstacle
                {
                    X = el.GetProperty("x").GetSingle(),
                    Y = el.GetProperty("y").GetSingle(),
                    Z = el.GetProperty("z").GetSingle(),
                    Radius = el.GetProperty("r").GetSingle(),
                });
            }
            host.WithEngine(eng => { eng.SetObstacles(list.ToArray()); return 0; });
            return Results.Ok(new { ok = true, count = list.Count });
        });

        app.MapGet("/api/step", (HttpContext ctx) =>
        {
            var q = ctx.Request.Query;
            float F(string k, float d) => float.TryParse(q[k], out float v) ? v : d;
            var cp = new ControlParams
            {
                TargetX = F("tx", 1.2f),
                TargetY = F("ty", 1.3f),
                TargetZ = F("tz", 0.6f),
                Damping = F("lam", 0.14f),
                StepGain = F("gain", 6.5f),
                RepulseGain = F("rep", 2.8f),
                SafeDist = F("safe", 0.42f),
                MaxJointVel = F("maxv", 4.5f),
                Dt = 0.001f, // true 1,000 Hz control tick!
                Substeps = Math.Clamp(int.TryParse(q["sub"], out int s) ? s : 16, 1, 2000),
            };
            var res = host.WithEngine(eng =>
            {
                var r = eng.Step(cp);
                return (r, ver: eng.Version, bytes: eng.SoBytes);
            });

            return Results.Json(new
            {
                version = res.ver,
                soBytes = res.bytes,
                usPerTick = Math.Round(res.r.usPerTick, 2),
                gcAlloc = res.r.gcAlloc,
                endError = Math.Round(res.r.stats.EndError, 4),
                minClearance = Math.Round(res.r.stats.MinClearance, 3),
                warning = res.r.stats.WarningActive != 0,
                substeps = res.r.stats.SubstepsRun,
                joints = new[] { res.r.joints.Q0, res.r.joints.Q1, res.r.joints.Q2, res.r.joints.Q3, res.r.joints.Q4, res.r.joints.Q5 },
                pts = Array.ConvertAll(res.r.pts, p => new[] { p.X, p.Y, p.Z }),
                obstacles = Array.ConvertAll(res.r.obs, o => new[] { o.X, o.Y, o.Z, o.Radius }),
                lidar = Array.ConvertAll(res.r.beams, b => new[] { b.Ox, b.Oy, b.Oz, b.Hx, b.Hy, b.Hz, b.Hit }),
            });
        });

        Console.WriteLine($"FTLC <-> .NET 10 Robotics 6-DOF IK + LiDAR Studio running on http://127.0.0.1:{port}");
        app.Run();
    }
}
