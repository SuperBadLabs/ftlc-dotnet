// Single source of truth for BOTH .NET 10 AND C++23 (imported via FTLC `__import("RobotModels.cs")`)
using System.Runtime.InteropServices;

namespace RoboticsIk.Models;

[StructLayout(LayoutKind.Sequential)]
public struct Vec3
{
    public float X;
    public float Y;
    public float Z;
}

[StructLayout(LayoutKind.Sequential)]
public struct Obstacle
{
    public float X;
    public float Y;
    public float Z;
    public float Radius;
}

[StructLayout(LayoutKind.Sequential)]
public struct JointState
{
    public float Q0;
    public float Q1;
    public float Q2;
    public float Q3;
    public float Q4;
    public float Q5;
}

[StructLayout(LayoutKind.Sequential)]
public struct ControlParams
{
    public float TargetX;
    public float TargetY;
    public float TargetZ;
    public float Damping;      // Levenberg-Marquardt lambda
    public float StepGain;     // proportional tracking gain
    public float RepulseGain;  // obstacle avoidance gain
    public float SafeDist;     // obstacle clearance margin (m)
    public float MaxJointVel;  // rad/s clamp
    public float Dt;           // control tick (e.g. 0.001s = 1000 Hz)
    public int Substeps;       // ticks per UI frame (e.g. 16 = 16ms)
}

[StructLayout(LayoutKind.Sequential)]
public struct ControlStats
{
    public float EndError;
    public float MinClearance;
    public float MaxJointSpeed;
    public int SubstepsRun;
    public int WarningActive;
}

[StructLayout(LayoutKind.Sequential)]
public struct LidarBeam
{
    public float Ox;
    public float Oy;
    public float Oz;
    public float Hx;
    public float Hy;
    public float Hz;
    public float Dist;
    public int Hit;
}
