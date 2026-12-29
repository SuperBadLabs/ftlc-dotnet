// Single source of truth for BOTH .NET 10 AND C++23 (imported via FTLC `__import("CadModels.cs")`)
using System.Runtime.InteropServices;

namespace CadCsg.Models;

[StructLayout(LayoutKind.Sequential)]
public struct Vertex
{
    public float X;
    public float Y;
    public float Z;
    public float Nx;
    public float Ny;
    public float Nz;
}

[StructLayout(LayoutKind.Sequential)]
public struct CadParams
{
    public int GridRes;       // e.g. 64, 80, 96
    public float Fillet;      // smooth boolean blend radius
    public float HoleRadius;  // center bore / cutout radius
    public float Twist;       // helical twist (radians per unit Y)
    public float Wall;        // wall / flange thickness
    public int Preset;        // 0=Bearing Flange, 1=Helical Gear, 2=CSG Cube Cage, 3=Gyroid Lattice
}

[StructLayout(LayoutKind.Sequential)]
public struct MeshStats
{
    public int TriangleCount;
    public int VertexCount;
    public int GridRes;
    public int ActiveCells;
    public float VolumeApprox;
}
