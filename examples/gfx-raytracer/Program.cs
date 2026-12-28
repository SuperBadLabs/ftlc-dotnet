using System;
using System.Diagnostics;
using System.IO;
using System.Text;
using System.Threading;
using System.Threading.Tasks;
using GfxInterop.Models;
using GfxInterop.Native;

// 1. Verify C# GfxModels.cs matches FTLC C++23 layout byte-for-byte
Native.VerifyImportedLayouts();

const int W = 1280;
const int H = 720;
var framebuffer = new Rgba32[W * H]; // 3.68 MB managed C# pixel buffer!

static void SavePpm(string path, Rgba32[] pixels, int w, int h)
{
    using var fs = new FileStream(path, FileMode.Create, FileAccess.Write, FileShare.None, 1 << 20);
    byte[] header = Encoding.ASCII.GetBytes($"P6\n{w} {h}\n255\n");
    fs.Write(header);
    byte[] row = new byte[w * 3];
    for (int y = 0; y < h; y++)
    {
        int baseIdx = y * w;
        for (int x = 0; x < w; x++)
        {
            Rgba32 p = pixels[baseIdx + x];
            row[x * 3 + 0] = p.R;
            row[x * 3 + 1] = p.G;
            row[x * 3 + 2] = p.B;
        }
        fs.Write(row);
    }
}

// ============================================================================
// DEMO 1: 1280x720 4x-SSAA 3D Ray-Traced Studio Scene via [[dotnet::handle]]
// ============================================================================
using var scene = new RayScene();

// Center hero chrome mirror sphere
var heroChrome = new Sphere { Center = new Vec3 { X = 0.0f, Y = 1.15f, Z = 0.0f }, Radius = 1.15f, Color = new Vec3 { X = 0.92f, Y = 0.95f, Z = 1.0f }, Roughness = 0.04f, Material = MaterialKind.Metal };
// Left vibrant coral-red matte ceramic sphere
var leftCoral  = new Sphere { Center = new Vec3 { X = -2.35f, Y = 0.85f, Z = 0.65f }, Radius = 0.85f, Color = new Vec3 { X = 0.95f, Y = 0.24f, Z = 0.32f }, Roughness = 0.45f, Material = MaterialKind.Matte };
// Right brushed gold metallic sphere
var rightGold  = new Sphere { Center = new Vec3 { X = 2.35f, Y = 0.95f, Z = 0.55f }, Radius = 0.95f, Color = new Vec3 { X = 1.0f, Y = 0.76f, Z = 0.30f }, Roughness = 0.14f, Material = MaterialKind.Metal };
// Floating cyan neon emissive orb (positioned cleanly above-right)
var cyanLight  = new Sphere { Center = new Vec3 { X = -1.75f, Y = 2.65f, Z = -0.85f }, Radius = 0.30f, Color = new Vec3 { X = 0.10f, Y = 0.92f, Z = 1.0f }, Roughness = 0.0f, Material = MaterialKind.Emissive };
// Second warm magenta neon accent orb (positioned cleanly above-left)
var pinkLight  = new Sphere { Center = new Vec3 { X = 1.85f, Y = 2.55f, Z = -0.75f }, Radius = 0.26f, Color = new Vec3 { X = 1.0f, Y = 0.20f, Z = 0.68f }, Roughness = 0.0f, Material = MaterialKind.Emissive };
// Foreground cobalt glass-like metallic marble
var frontBlue  = new Sphere { Center = new Vec3 { X = -0.85f, Y = 0.42f, Z = -1.65f }, Radius = 0.42f, Color = new Vec3 { X = 0.22f, Y = 0.52f, Z = 1.0f }, Roughness = 0.08f, Material = MaterialKind.Metal };
// Foreground emerald marble
var frontGreen = new Sphere { Center = new Vec3 { X = 1.05f, Y = 0.36f, Z = -1.55f }, Radius = 0.36f, Color = new Vec3 { X = 0.18f, Y = 0.90f, Z = 0.55f }, Roughness = 0.12f, Material = MaterialKind.Metal };
// Background violet giant
var backViolet = new Sphere { Center = new Vec3 { X = 0.35f, Y = 1.65f, Z = 3.25f }, Radius = 1.65f, Color = new Vec3 { X = 0.55f, Y = 0.32f, Z = 0.95f }, Roughness = 0.18f, Material = MaterialKind.Metal };

scene.AddSphere(in heroChrome);
scene.AddSphere(in leftCoral);
scene.AddSphere(in rightGold);
scene.AddSphere(in cyanLight);
scene.AddSphere(in pinkLight);
scene.AddSphere(in frontBlue);
scene.AddSphere(in frontGreen);
scene.AddSphere(in backViolet);

var cam = new Camera
{
    Eye = new Vec3 { X = 0.25f, Y = 2.25f, Z = -5.65f },
    Target = new Vec3 { X = 0.0f, Y = 0.95f, Z = 0.2f },
    FovDeg = 42.0f,
    Width = W,
    Height = H,
    SamplesPerPixel = 4, // 2x2 SSAA = 3.68M primary rays + reflections + shadows!
};

// Warmup (1x) then timed render
var cam1x = cam; cam1x.SamplesPerPixel = 1;
_ = scene.RenderFrame(in cam1x, framebuffer);

long a0 = GC.GetAllocatedBytesForCurrentThread();
var sw = Stopwatch.StartNew();
RenderStats stats = scene.RenderFrame(in cam, framebuffer);
sw.Stop();
long a1 = GC.GetAllocatedBytesForCurrentThread();

double mraysPerSec = (stats.RaysTraced / 1e6) / sw.Elapsed.TotalSeconds;
Console.WriteLine($"=== 1. 3D Ray-Traced Studio Scene ({W}x{H}, 4x SSAA, {scene.SphereCount()} spheres) ===");
Console.WriteLine($"FTLC -shared C++23 : {sw.Elapsed.TotalMilliseconds:F1} ms | {stats.RaysTraced:N0} rays ({mraysPerSec:F1} MRays/s) | C# GC alloc = {a1 - a0} B");
SavePpm("raytraced_scene.ppm", framebuffer, W, H);

// Multi-threaded 32-band C# Parallel.For -> FTLC -shared C++23 ray tracer (zero C++ threads/TLS!)
const int BANDS = 36;
int bandH = (H + BANDS - 1) / BANDS;
long mtRays = 0;
Parallel.For(0, BANDS, b =>
{
    int y0 = b * bandH, y1 = Math.Min(y0 + bandH, H);
    _ = scene.RenderBand(in cam1x, y0, y1, framebuffer);
});

sw.Restart();
mtRays = 0;
Parallel.For(0, BANDS, b =>
{
    int y0 = b * bandH, y1 = Math.Min(y0 + bandH, H);
    RenderStats s = scene.RenderBand(in cam, y0, y1, framebuffer);
    Interlocked.Add(ref mtRays, s.RaysTraced);
});
sw.Stop();
Console.WriteLine($"FTLC -shared + C# Parallel.For (4x SSAA): {sw.Elapsed.TotalMilliseconds:F1} ms ({1000.0 / sw.Elapsed.TotalMilliseconds:F1} FPS | {mtRays / 1e6 / sw.Elapsed.TotalSeconds:F1} MRays/s!)");
SavePpm("raytraced_scene.ppm", framebuffer, W, H);

// Interactive 1x SPP real-time multi-core FPS!
sw.Restart();
Parallel.For(0, BANDS, b =>
{
    int y0 = b * bandH, y1 = Math.Min(y0 + bandH, H);
    _ = scene.RenderBand(in cam1x, y0, y1, framebuffer);
});
sw.Stop();
Console.WriteLine($"Interactive 720p 3D Ray Tracing (1x SPP): {sw.Elapsed.TotalMilliseconds:F1} ms ({1000.0 / sw.Elapsed.TotalMilliseconds:F1} FPS across all cores!)");

// ============================================================================
// DEMO 2: 1280x720 Deep-Zoom Cosmic Julia Fractal Shader (Pure .NET 10 vs FTLC -shared!)
// ============================================================================
var sp = new ShaderParams
{
    center_x = -0.34f,
    center_y = 0.12f,
    zoom = 2.85f,
    time = 0.35f,
    width = W,
    height = H,
    max_iter = 260,
};

// Warmup both
_ = PureCSharpShader.RenderJulia(in sp, framebuffer);
_ = Native.RenderJuliaShader(in sp, framebuffer);

double bestCs = double.MaxValue, bestFtlc = double.MaxValue;
long csAlloc = 0, ftlcAlloc = 0, iters = 0;

for (int k = 0; k < 5; k++)
{
    long ca0 = GC.GetAllocatedBytesForCurrentThread();
    sw.Restart();
    _ = PureCSharpShader.RenderJulia(in sp, framebuffer);
    sw.Stop();
    long ca1 = GC.GetAllocatedBytesForCurrentThread();
    if (sw.Elapsed.TotalMilliseconds < bestCs) { bestCs = sw.Elapsed.TotalMilliseconds; csAlloc = ca1 - ca0; }

    long fa0 = GC.GetAllocatedBytesForCurrentThread();
    sw.Restart();
    iters = Native.RenderJuliaShader(in sp, framebuffer);
    sw.Stop();
    long fa1 = GC.GetAllocatedBytesForCurrentThread();
    if (sw.Elapsed.TotalMilliseconds < bestFtlc) { bestFtlc = sw.Elapsed.TotalMilliseconds; ftlcAlloc = fa1 - fa0; }
}

Console.WriteLine();
Console.WriteLine($"=== 2. 1280x720 Smooth Julia Fractal Shader ({iters:N0} fractal iters, 3.68 MB Span<Rgba32>) ===");
Console.WriteLine($"Pure .NET 10 (1T)  : {bestCs:F2} ms ({1000.0 / bestCs:F1} FPS) | alloc = {csAlloc} B");
Console.WriteLine($"FTLC -shared C++23 : {bestFtlc:F2} ms ({1000.0 / bestFtlc:F1} FPS) | alloc = {ftlcAlloc} B  ({bestCs / bestFtlc:F2}x faster!)");

// Multi-core C# Parallel.For -> FTLC -shared Julia Shader!
sw.Restart();
Parallel.For(0, BANDS, b =>
{
    int y0 = b * bandH, y1 = Math.Min(y0 + bandH, H);
    _ = Native.RenderJuliaBand(in sp, y0, y1, framebuffer);
});
sw.Stop();
Console.WriteLine($"FTLC -shared + C# Parallel.For (720p): {sw.Elapsed.TotalMilliseconds:F2} ms ({1000.0 / sw.Elapsed.TotalMilliseconds:F1} FPS!)");
SavePpm("fractal_shader.ppm", framebuffer, W, H);

static class PureCSharpShader
{
    private static float Clamp01(float x) => x < 0f ? 0f : (x > 1f ? 1f : x);

    public static long RenderJulia(in ShaderParams p, Span<Rgba32> pixels)
    {
        int W = p.width, H = p.height;
        float aspect = (float)W / H;
        float invW = 2.0f / W, invH = 2.0f / H;
        float scale = 1.35f / p.zoom;
        float cr = -0.74543f + 0.02f * MathF.Cos(p.time);
        float ci = 0.11301f + 0.02f * MathF.Sin(p.time);
        int maxIt = p.max_iter;
        long total = 0;

        for (int y = 0; y < H; y++)
        {
            float y0 = (y * invH - 1.0f) * scale + p.center_y;
            for (int x = 0; x < W; x++)
            {
                float x0 = (x * invW - 1.0f) * aspect * scale + p.center_x;
                float zx = x0, zy = y0, mag2 = 0f;
                int it = 0;
                while (it < maxIt)
                {
                    float xx = zx * zx, yy = zy * zy;
                    mag2 = xx + yy;
                    if (mag2 > 256.0f) break;
                    zy = 2.0f * zx * zy + ci;
                    zx = xx - yy + cr;
                    it++;
                }
                total += it;
                if (it == maxIt)
                {
                    pixels[y * W + x] = new Rgba32 { R = 8, G = 10, B = 18, A = 255 };
                }
                else
                {
                    float smooth = it + 1.0f - MathF.Log2(MathF.Log2(mag2) * 0.5f);
                    float t = smooth * 0.045f;
                    float r = 0.52f + 0.48f * MathF.Cos(6.28318f * (t + 0.00f));
                    float g = 0.50f + 0.48f * MathF.Cos(6.28318f * (t + 0.18f));
                    float b = 0.56f + 0.44f * MathF.Cos(6.28318f * (t + 0.42f));
                    float edge = Clamp01(smooth / maxIt * 2.2f);
                    pixels[y * W + x] = new Rgba32
                    {
                        R = (byte)(Clamp01(r * (0.65f + 0.55f * edge)) * 255f),
                        G = (byte)(Clamp01(g * (0.65f + 0.55f * edge)) * 255f),
                        B = (byte)(Clamp01(b * (0.75f + 0.45f * edge)) * 255f),
                        A = 255,
                    };
                }
            }
        }
        return total;
    }
}
