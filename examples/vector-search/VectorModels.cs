// Single source of truth for BOTH .NET 10 AND C++23 (imported via FTLC `__import("VectorModels.cs")`)
using System.Runtime.InteropServices;

namespace VectorSearch.Models;

[StructLayout(LayoutKind.Sequential)]
public struct SearchHit
{
    public long Id;
    public float Score;
}

[StructLayout(LayoutKind.Sequential)]
public struct IndexStats
{
    public long Count;
    public int Dim;
    public long OffHeapBytes;
    public int MaxLevel;
}
