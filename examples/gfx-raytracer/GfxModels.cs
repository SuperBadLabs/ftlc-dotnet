// Single source of truth for BOTH .NET 10 AND C++23 (imported via FTLC `__import("GfxModels.cs")`)
using System.Runtime.InteropServices;

namespace GfxInterop.Models;

public enum MaterialKind : byte
{
    Matte = 0,
    Metal = 1,
    Glass = 2,
    Emissive = 3,
}

[StructLayout(LayoutKind.Sequential)]
public struct Rgba32
{
    public byte R;
    public byte G;
    public byte B;
    public byte A;
}

[StructLayout(LayoutKind.Sequential)]
public struct Vec3
{
    public float X;
    public float Y;
    public float Z;
}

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
