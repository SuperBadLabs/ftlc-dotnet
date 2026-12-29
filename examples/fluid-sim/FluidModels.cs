// Single source of truth for BOTH .NET 10 AND C++23 (imported via FTLC `__import("FluidModels.cs")`)
using System.Runtime.InteropServices;

namespace FluidSim.Models;

[StructLayout(LayoutKind.Sequential)]
public struct Rgba32
{
    public byte R;
    public byte G;
    public byte B;
    public byte A;
}

[StructLayout(LayoutKind.Sequential)]
public struct Particle
{
    public float X;
    public float Y;
    public float Vx;
    public float Vy;
    public float Density;
    public float NearDensity;
}

[StructLayout(LayoutKind.Sequential)]
public struct SimParams
{
    public float GravityX;
    public float GravityY;
    public float RestDensity;
    public float Stiffness;
    public float NearStiffness;
    public float Viscosity;
    public float SmoothRadius;
    public float Dt;
    public float MouseX;
    public float MouseY;
    public float MouseVx;
    public float MouseVy;
    public float MouseRadius;
    public float MouseStrength;
    public int MouseMode; // 0=none, 1=stir, 2=vortex, 3=repel, 4=pour
}

[StructLayout(LayoutKind.Sequential)]
public struct SimStats
{
    public int ParticleCount;
    public float MaxSpeed;
    public float AvgDensity;
    public long NeighborPairs;
}
