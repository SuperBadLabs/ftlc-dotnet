// Single source of truth for BOTH .NET 10 AND C++23 (via FTLC `__import("SharedModels.cs")`)!
using System.Runtime.InteropServices;

namespace Pricing.Models;

public enum Side : byte
{
    Buy = 0,
    Sell = 1,
}

[StructLayout(LayoutKind.Sequential)]
public struct Quote
{
    public Side Side;
    public double Price;
    public long Id;
    public int Qty;
    public byte Flags;
}
