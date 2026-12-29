using System.Runtime.CompilerServices;
using System.Runtime.InteropServices;

namespace StressBench;

// ============================================================================
// Shared Blittable Structs (byte-for-byte identical to the C++23 kernels!)
// ============================================================================
[StructLayout(LayoutKind.Sequential)] public struct Vec3 { public float X, Y, Z; }
[StructLayout(LayoutKind.Sequential)] public struct Obstacle { public float X, Y, Z, Radius; }
[StructLayout(LayoutKind.Sequential)] public struct JointState { public float Q0, Q1, Q2, Q3, Q4, Q5; }
[StructLayout(LayoutKind.Sequential)] public struct ControlParams
{
    public float TargetX, TargetY, TargetZ, Damping, StepGain, RepulseGain, SafeDist, MaxJointVel, Dt;
    public int Substeps;
}
[StructLayout(LayoutKind.Sequential)] public struct ControlStats
{
    public float EndError, MinClearance, MaxJointSpeed;
    public int SubstepsRun, WarningActive;
}

[StructLayout(LayoutKind.Sequential)] public struct Vertex { public float X, Y, Z, Nx, Ny, Nz; }
[StructLayout(LayoutKind.Sequential)] public struct CadParams
{
    public int GridRes;
    public float Fillet, HoleRadius, Twist, Wall;
    public int Preset;
}
[StructLayout(LayoutKind.Sequential)] public struct MeshStats
{
    public int TriangleCount, VertexCount, GridRes, ActiveCells;
    public float VolumeApprox;
}

[StructLayout(LayoutKind.Sequential)] public struct Particle
{
    public float X, Y, Vx, Vy, Density, NearDensity;
}
[StructLayout(LayoutKind.Sequential)] public struct SimParams
{
    public float GravityX, GravityY, RestDensity, Stiffness, NearStiffness, Viscosity, SmoothRadius, Dt;
    public float MouseX, MouseY, MouseVx, MouseVy, MouseRadius, MouseStrength;
    public int MouseMode;
}
[StructLayout(LayoutKind.Sequential)] public struct SimStats
{
    public int ParticleCount;
    public float MaxSpeed, AvgDensity;
    public long NeighborPairs;
}

// ============================================================================
// Internal 3D math helper matching robot_ik.cpp & cad_kernel.cpp identically
// ============================================================================
internal readonly struct V3(float x, float y, float z)
{
    public readonly float X = x, Y = y, Z = z;
    [MethodImpl(MethodImplOptions.AggressiveInlining)] public static V3 operator +(V3 a, V3 b) => new(a.X + b.X, a.Y + b.Y, a.Z + b.Z);
    [MethodImpl(MethodImplOptions.AggressiveInlining)] public static V3 operator -(V3 a, V3 b) => new(a.X - b.X, a.Y - b.Y, a.Z - b.Z);
    [MethodImpl(MethodImplOptions.AggressiveInlining)] public static V3 operator *(V3 a, float s) => new(a.X * s, a.Y * s, a.Z * s);
    [MethodImpl(MethodImplOptions.AggressiveInlining)] public static float Dot(V3 a, V3 b) => a.X * b.X + a.Y * b.Y + a.Z * b.Z;
    [MethodImpl(MethodImplOptions.AggressiveInlining)] public static V3 Cross(V3 a, V3 b) => new(a.Y * b.Z - a.Z * b.Y, a.Z * b.X - a.X * b.Z, a.X * b.Y - a.Y * b.X);
    [MethodImpl(MethodImplOptions.AggressiveInlining)] public static float Len(V3 a) => MathF.Sqrt(Dot(a, a));
    [MethodImpl(MethodImplOptions.AggressiveInlining)] public static V3 Norm(V3 a) { float l = Len(a); return l > 1e-12f ? a * (1f / l) : new(0, 1, 0); }
    [MethodImpl(MethodImplOptions.AggressiveInlining)] public static float Clamp(float x, float lo, float hi) => x < lo ? lo : (x > hi ? hi : x);
}

internal struct Mat3
{
    public float M00, M01, M02, M10, M11, M12, M20, M21, M22;
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public static Mat3 Id() => new() { M00 = 1, M11 = 1, M22 = 1 };
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public static Mat3 RotX(float a) { float c = MathF.Cos(a), s = MathF.Sin(a); return new() { M00 = 1, M11 = c, M12 = -s, M21 = s, M22 = c }; }
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public static Mat3 RotY(float a) { float c = MathF.Cos(a), s = MathF.Sin(a); return new() { M00 = c, M02 = s, M11 = 1, M20 = -s, M22 = c }; }
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public static Mat3 RotZ(float a) { float c = MathF.Cos(a), s = MathF.Sin(a); return new() { M00 = c, M01 = -s, M10 = s, M11 = c, M22 = 1 }; }
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public static Mat3 Mul(in Mat3 a, in Mat3 b) => new()
    {
        M00 = a.M00 * b.M00 + a.M01 * b.M10 + a.M02 * b.M20,
        M01 = a.M00 * b.M01 + a.M01 * b.M11 + a.M02 * b.M21,
        M02 = a.M00 * b.M02 + a.M01 * b.M12 + a.M02 * b.M22,
        M10 = a.M10 * b.M00 + a.M11 * b.M10 + a.M12 * b.M20,
        M11 = a.M10 * b.M01 + a.M11 * b.M11 + a.M12 * b.M21,
        M12 = a.M10 * b.M02 + a.M11 * b.M12 + a.M12 * b.M22,
        M20 = a.M20 * b.M00 + a.M21 * b.M10 + a.M22 * b.M20,
        M21 = a.M20 * b.M01 + a.M21 * b.M11 + a.M22 * b.M21,
        M22 = a.M20 * b.M02 + a.M21 * b.M12 + a.M22 * b.M22,
    };
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public static V3 MulV(in Mat3 a, V3 v) => new(
        a.M00 * v.X + a.M01 * v.Y + a.M02 * v.Z,
        a.M10 * v.X + a.M11 * v.Y + a.M12 * v.Z,
        a.M20 * v.X + a.M21 * v.Y + a.M22 * v.Z);
}

// ============================================================================
// 1. PURE MANAGED C# 6-DOF ROBOTICS IK (Zero-Allocation, Expert C#!)
// ============================================================================
public sealed class ManagedRobotController
{
    private const float BaseH = 0.55f, L1 = 1.15f, L2 = 0.98f, L3 = 0.48f, Tool = 0.28f;
    private readonly float[] _q = [0.25f, -0.35f, -0.85f, 0.0f, 0.45f, 0.0f];
    private readonly Obstacle[] _obstacles =
    [
        new() { X = 1.05f, Y = 1.25f, Z = 0.35f, Radius = 0.32f },
        new() { X = -0.75f, Y = 1.05f, Z = 0.95f, Radius = 0.28f },
        new() { X = 0.55f, Y = 0.65f, Z = -0.95f, Radius = 0.30f },
    ];
    private float _scanAngle;

    private static readonly float[] QMin = [-3.14f, -1.65f, -2.55f, -3.14f, -2.10f, -3.14f];
    private static readonly float[] QMax = [3.14f, 1.65f, 2.55f, 3.14f, 2.10f, 3.14f];
    private static readonly float[] QHome = [0.0f, -0.35f, -0.95f, 0.0f, 0.55f, 0.0f];
    private static readonly int[] JOrigin = [1, 1, 2, 3, 4, 5];

    public void ResetPose()
    {
        _q[0] = 0.25f; _q[1] = -0.35f; _q[2] = -0.85f;
        _q[3] = 0.0f;  _q[4] = 0.45f;  _q[5] = 0.0f;
        _scanAngle = 0f;
    }

    public JointState GetJoints() => new() { Q0 = _q[0], Q1 = _q[1], Q2 = _q[2], Q3 = _q[3], Q4 = _q[4], Q5 = _q[5] };

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private static V3 Solve3x3(float a00, float a01, float a02, float a10, float a11, float a12, float a20, float a21, float a22, V3 b)
    {
        float det = a00 * (a11 * a22 - a12 * a21) - a01 * (a10 * a22 - a12 * a20) + a02 * (a10 * a21 - a11 * a20);
        if (MathF.Abs(det) < 1e-10f) return new(0, 0, 0);
        float inv = 1f / det;
        float x0 = (b.X * (a11 * a22 - a12 * a21) - a01 * (b.Y * a22 - a12 * b.Z) + a02 * (b.Y * a21 - a11 * b.Z)) * inv;
        float x1 = (a00 * (b.Y * a22 - a12 * b.Z) - b.X * (a10 * a22 - a12 * a20) + a02 * (a10 * b.Z - b.Y * a20)) * inv;
        float x2 = (a00 * (a11 * b.Z - b.Y * a21) - a01 * (a10 * b.Z - b.Y * a20) + b.X * (a10 * a21 - a11 * a20)) * inv;
        return new(x0, x1, x2);
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private static V3 ClosestOnSeg(V3 a, V3 b, V3 c)
    {
        V3 ab = b - a;
        float d2 = V3.Dot(ab, ab);
        float t = d2 > 1e-8f ? V3.Clamp(V3.Dot(c - a, ab) / d2, 0f, 1f) : 0f;
        return a + ab * t;
    }

    public ControlStats StepControl(in ControlParams cp)
    {
        int steps = Math.Clamp(cp.Substeps, 1, 2000);
        float dt = V3.Clamp(cp.Dt, 0.0002f, 0.02f);
        float lam2 = cp.Damping * cp.Damping + 1e-4f;
        float maxV = V3.Clamp(cp.MaxJointVel, 0.5f, 12.0f);
        V3 target = new(cp.TargetX, MathF.Max(0.18f, cp.TargetY), cp.TargetZ);

        Span<V3> joints = stackalloc V3[7];
        Span<V3> axes = stackalloc V3[6];
        Span<V3> J = stackalloc V3[6];
        Span<float> dq = stackalloc float[6];

        float minClear = 99f, maxSpd = 0f, endErr = 0f;
        float[] q = _q;
        Obstacle[] obs = _obstacles;

        for (int s = 0; s < steps; s++)
        {
            Mat3 R = Mat3.Id();
            V3 p = new(0, 0, 0);
            joints[0] = p;
            p = p + new V3(0, BaseH, 0);
            joints[1] = p;
            axes[0] = new(0, 1, 0);
            R = Mat3.Mul(R, Mat3.RotY(q[0]));

            axes[1] = Mat3.MulV(R, new(0, 0, 1));
            R = Mat3.Mul(R, Mat3.RotZ(q[1]));
            p = p + Mat3.MulV(R, new(0, L1, 0));
            joints[2] = p;

            axes[2] = Mat3.MulV(R, new(0, 0, 1));
            R = Mat3.Mul(R, Mat3.RotZ(q[2]));
            p = p + Mat3.MulV(R, new(L2 * 0.5f, 0, 0));
            joints[3] = p;

            axes[3] = Mat3.MulV(R, new(1, 0, 0));
            R = Mat3.Mul(R, Mat3.RotX(q[3]));
            p = p + Mat3.MulV(R, new(L2 * 0.5f, 0, 0));
            joints[4] = p;

            axes[4] = Mat3.MulV(R, new(0, 0, 1));
            R = Mat3.Mul(R, Mat3.RotZ(q[4]));
            p = p + Mat3.MulV(R, new(L3, 0, 0));
            joints[5] = p;

            axes[5] = Mat3.MulV(R, new(1, 0, 0));
            R = Mat3.Mul(R, Mat3.RotX(q[5]));
            p = p + Mat3.MulV(R, new(Tool, 0, 0));
            joints[6] = p;

            V3 tip = joints[6];
            V3 err = target - tip;
            endErr = V3.Len(err);

            for (int i = 0; i < 6; i++) J[i] = V3.Cross(axes[i], tip - joints[JOrigin[i]]);

            float a00 = lam2, a01 = 0, a02 = 0, a10 = 0, a11 = lam2, a12 = 0, a20 = 0, a21 = 0, a22 = lam2;
            for (int i = 0; i < 6; i++)
            {
                float vx = J[i].X, vy = J[i].Y, vz = J[i].Z;
                a00 += vx * vx; a01 += vx * vy; a02 += vx * vz;
                a10 += vy * vx; a11 += vy * vy; a12 += vy * vz;
                a20 += vz * vx; a21 += vz * vy; a22 += vz * vz;
            }

            V3 taskVel = err * cp.StepGain;
            float tvLen = V3.Len(taskVel);
            if (tvLen > 3.5f) taskVel = taskVel * (3.5f / tvLen);
            V3 y = Solve3x3(a00, a01, a02, a10, a11, a12, a20, a21, a22, taskVel);

            for (int i = 0; i < 6; i++) dq[i] = V3.Dot(J[i], y) + (QHome[i] - q[i]) * 0.18f;

            minClear = 99f;
            const float linkR = 0.085f;
            for (int seg = 1; seg <= 5; seg++)
            {
                V3 sa = joints[seg], sb = joints[seg + 1];
                for (int oi = 0; oi < obs.Length; oi++)
                {
                    ref readonly Obstacle ob = ref obs[oi];
                    V3 oc = new(ob.X, ob.Y, ob.Z);
                    V3 cpArm = ClosestOnSeg(sa, sb, oc);
                    V3 away = cpArm - oc;
                    float d = V3.Len(away);
                    float clearance = d - ob.Radius - linkR;
                    if (clearance < minClear) minClear = clearance;
                    if (clearance < cp.SafeDist && d > 1e-5f)
                    {
                        float pen = V3.Clamp(1f - clearance / cp.SafeDist, 0f, 1.5f);
                        V3 push = (away * (1f / d)) * (cp.RepulseGain * pen * pen * 4.5f);
                        for (int j = 0; j < seg && j < 6; j++)
                        {
                            V3 Jc = V3.Cross(axes[j], cpArm - joints[JOrigin[j]]);
                            dq[j] += V3.Dot(Jc, push);
                        }
                    }
                }
                if (sb.Y < 0.16f)
                {
                    V3 upPush = new(0, (0.16f - sb.Y) * 14f, 0);
                    for (int j = 0; j < seg && j < 6; j++)
                    {
                        V3 Jc = V3.Cross(axes[j], sb - joints[JOrigin[j]]);
                        dq[j] += V3.Dot(Jc, upPush);
                    }
                }
            }

            for (int i = 0; i < 6; i++)
            {
                float v = V3.Clamp(dq[i], -maxV, maxV);
                float av = MathF.Abs(v);
                if (av > maxSpd) maxSpd = av;
                q[i] = V3.Clamp(q[i] + v * dt, QMin[i], QMax[i]);
            }
            _scanAngle += dt * 3.5f;
        }
        return new() { EndError = endErr, MinClearance = minClear, MaxJointSpeed = maxSpd, SubstepsRun = steps, WarningActive = minClear < cp.SafeDist * 0.75f ? 1 : 0 };
    }
}

// ============================================================================
// 2. PURE MANAGED C# CAD / CSG MARCHING TETRAHEDRA (Idiomatic & Pooled)
// ============================================================================
public sealed class ManagedCadKernel
{
    private readonly bool _reuseBuffers;
    private float[] _field = [];
    private List<Vertex> _verts = [];

    public ManagedCadKernel(bool reuseBuffers) => _reuseBuffers = reuseBuffers;
    public int VertexCount => _verts.Count;
    public List<Vertex> Vertices => _verts;

    private static readonly int[,] CubeTets =
    {
        {0, 5, 1, 6}, {0, 1, 2, 6}, {0, 2, 3, 6},
        {0, 3, 7, 6}, {0, 7, 4, 6}, {0, 4, 5, 6},
    };

    [MethodImpl(MethodImplOptions.AggressiveInlining)] static float SdSphere(V3 p, float r) => V3.Len(p) - r;
    [MethodImpl(MethodImplOptions.AggressiveInlining)] static float SdRoundBox(V3 p, V3 b, float r)
    {
        float qx = MathF.Abs(p.X) - b.X, qy = MathF.Abs(p.Y) - b.Y, qz = MathF.Abs(p.Z) - b.Z;
        float mx = qx > 0 ? qx : 0, my = qy > 0 ? qy : 0, mz = qz > 0 ? qz : 0;
        float inside = MathF.Min(MathF.Max(qx, MathF.Max(qy, qz)), 0f);
        return MathF.Sqrt(mx * mx + my * my + mz * mz) + inside - r;
    }
    [MethodImpl(MethodImplOptions.AggressiveInlining)] static float SdCylinderY(V3 p, float r, float halfH)
    {
        float dx = MathF.Sqrt(p.X * p.X + p.Z * p.Z) - r, dy = MathF.Abs(p.Y) - halfH;
        float mx = dx > 0 ? dx : 0, my = dy > 0 ? dy : 0;
        return MathF.Min(MathF.Max(dx, dy), 0f) + MathF.Sqrt(mx * mx + my * my);
    }
    [MethodImpl(MethodImplOptions.AggressiveInlining)] static float SdCylInfY(V3 p, float r) => MathF.Sqrt(p.X * p.X + p.Z * p.Z) - r;
    [MethodImpl(MethodImplOptions.AggressiveInlining)] static float SdCylInfX(V3 p, float r) => MathF.Sqrt(p.Y * p.Y + p.Z * p.Z) - r;
    [MethodImpl(MethodImplOptions.AggressiveInlining)] static float SdCylInfZ(V3 p, float r) => MathF.Sqrt(p.X * p.X + p.Y * p.Y) - r;
    [MethodImpl(MethodImplOptions.AggressiveInlining)] static float SdTorus(V3 p, float maj, float min)
    {
        float qx = MathF.Sqrt(p.X * p.X + p.Z * p.Z) - maj;
        return MathF.Sqrt(qx * qx + p.Y * p.Y) - min;
    }
    [MethodImpl(MethodImplOptions.AggressiveInlining)] static float OpUnion(float a, float b) => a < b ? a : b;
    [MethodImpl(MethodImplOptions.AggressiveInlining)] static float OpSub(float a, float b) => a > -b ? a : -b;
    [MethodImpl(MethodImplOptions.AggressiveInlining)] static float OpInt(float a, float b) => a > b ? a : b;
    [MethodImpl(MethodImplOptions.AggressiveInlining)] static float OpSmoothUnion(float a, float b, float k)
    {
        if (k <= 1e-5f) return OpUnion(a, b);
        float h = V3.Clamp(0.5f + 0.5f * (b - a) / k, 0f, 1f);
        return b * (1f - h) + a * h - k * h * (1f - h);
    }
    [MethodImpl(MethodImplOptions.AggressiveInlining)] static float OpSmoothSub(float a, float b, float k)
    {
        if (k <= 1e-5f) return OpSub(a, b);
        float h = V3.Clamp(0.5f - 0.5f * (a + b) / k, 0f, 1f);
        return a * (1f - h) + (-b) * h + k * h * (1f - h);
    }
    [MethodImpl(MethodImplOptions.AggressiveInlining)] static float OpSmoothInt(float a, float b, float k)
    {
        if (k <= 1e-5f) return OpInt(a, b);
        float h = V3.Clamp(0.5f - 0.5f * (b - a) / k, 0f, 1f);
        return b * (1f - h) + a * h + k * h * (1f - h);
    }
    [MethodImpl(MethodImplOptions.AggressiveInlining)] static V3 OpTwistY(V3 p, float k)
    {
        if (MathF.Abs(k) < 1e-5f) return p;
        float a = k * p.Y, c = MathF.Cos(a), s = MathF.Sin(a);
        return new(c * p.X - s * p.Z, p.Y, s * p.X + c * p.Z);
    }
    [MethodImpl(MethodImplOptions.AggressiveInlining)] static V3 OpPolarY(V3 p, int count)
    {
        float sector = 6.2831853f / count;
        float ang = MathF.Atan2(p.Z, p.X);
        float r = MathF.Sqrt(p.X * p.X + p.Z * p.Z);
        float snapped = (ang + 0.5f * sector + 6.2831853f) % sector - 0.5f * sector;
        return new(MathF.Cos(snapped) * r, p.Y, MathF.Sin(snapped) * r);
    }

    static float EvalSdf(V3 p, in CadParams prm)
    {
        p = OpTwistY(p, prm.Twist);
        float f = V3.Clamp(prm.Fillet, 0.005f, 0.35f);
        float hr = V3.Clamp(prm.HoleRadius, 0.08f, 0.72f);
        float w = V3.Clamp(prm.Wall, 0.10f, 0.45f);

        if (prm.Preset == 3)
        {
            float freq = 5.4f;
            float gx = p.X * freq, gy = p.Y * freq, gz = p.Z * freq;
            float gyroid = MathF.Sin(gx) * MathF.Cos(gy) + MathF.Sin(gy) * MathF.Cos(gz) + MathF.Sin(gz) * MathF.Cos(gx);
            float thickness = 0.22f + w * 0.65f;
            float lattice = (MathF.Abs(gyroid) - thickness) / freq;
            float shell = SdCylinderY(p, 1.08f, 0.92f);
            float coreBore = SdCylInfY(p, hr * 0.85f);
            float solidLattice = OpSmoothInt(lattice, shell, f * 0.6f);
            float rimTop = SdTorus(p - new V3(0, 0.86f, 0), 1.02f, 0.09f);
            float rimBot = SdTorus(p + new V3(0, 0.86f, 0), 1.02f, 0.09f);
            float o = OpSmoothUnion(solidLattice, OpUnion(rimTop, rimBot), f * 0.5f);
            return OpSmoothSub(o, coreBore, f * 0.4f);
        }

        // Preset 0: Aerospace Bearing Flange Bracket
        float baseC = SdCylinderY(p + new V3(0, 0.58f, 0), 1.18f, w * 0.72f);
        float boss = SdCylinderY(p - new V3(0, 0.02f, 0), hr + 0.34f, 0.72f);
        float solid = OpSmoothUnion(baseC, boss, f * 1.4f);

        V3 rq = OpPolarY(p, 4);
        float rib = SdRoundBox(rq - new V3(0.62f, -0.22f, 0), new(0.42f, 0.32f, 0.065f), 0.025f);
        float slope = (rq.X * 0.72f + (rq.Y + 0.28f) * 0.69f) - 0.56f;
        rib = OpInt(rib, slope);
        solid = OpSmoothUnion(solid, rib, f * 0.85f);

        float collar = SdTorus(p - new V3(0, 0.66f, 0), hr + 0.30f, 0.08f);
        solid = OpSmoothUnion(solid, collar, f * 0.6f);

        V3 bq = OpPolarY(p, 6);
        float bolt = SdCylInfY(bq - new V3(0.94f, 0, 0), 0.095f);
        float cbore = SdCylinderY(bq - new V3(0.94f, -0.34f, 0), 0.16f, 0.14f);
        solid = OpSmoothSub(solid, bolt, f * 0.25f);
        solid = OpSub(solid, cbore);

        float bore = SdCylInfY(p, hr);
        return OpSmoothSub(solid, bore, f * 0.25f);
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    static V3 EvalNormal(V3 p, in CadParams prm, float eps)
    {
        float a = EvalSdf(new(p.X + eps, p.Y - eps, p.Z - eps), prm);
        float b = EvalSdf(new(p.X - eps, p.Y - eps, p.Z + eps), prm);
        float c = EvalSdf(new(p.X - eps, p.Y + eps, p.Z - eps), prm);
        float d = EvalSdf(new(p.X + eps, p.Y + eps, p.Z + eps), prm);
        return V3.Norm(new(a - b - c + d, -a - b + c + d, -a + b - c + d));
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    static V3 InterpIso(V3 p0, V3 p1, float v0, float v1)
    {
        float denom = v1 - v0;
        float t = MathF.Abs(denom) > 1e-8f ? V3.Clamp(-v0 / denom, 0f, 1f) : 0.5f;
        return p0 + (p1 - p0) * t;
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    void EmitTri(List<Vertex> verts, V3 a, V3 b, V3 c, in CadParams prm, float eps)
    {
        V3 na = EvalNormal(a, prm, eps), nb = EvalNormal(b, prm, eps), nc = EvalNormal(c, prm, eps);
        V3 e1 = b - a, e2 = c - a;
        V3 geoN = new(e1.Y * e2.Z - e1.Z * e2.Y, e1.Z * e2.X - e1.X * e2.Z, e1.X * e2.Y - e1.Y * e2.X);
        if (V3.Dot(geoN, na + nb + nc) < 0f) { (b, c) = (c, b); (nb, nc) = (nc, nb); }
        verts.Add(new() { X = a.X, Y = a.Y, Z = a.Z, Nx = na.X, Ny = na.Y, Nz = na.Z });
        verts.Add(new() { X = b.X, Y = b.Y, Z = b.Z, Nx = nb.X, Ny = nb.Y, Nz = nb.Z });
        verts.Add(new() { X = c.X, Y = c.Y, Z = c.Z, Nx = nc.X, Ny = nc.Y, Nz = nc.Z });
    }

    void MarchTet(List<Vertex> verts, ReadOnlySpan<V3> tp, ReadOnlySpan<float> tv, in CadParams prm, float eps)
    {
        Span<int> inIdx = stackalloc int[4];
        Span<int> outIdx = stackalloc int[4];
        int ni = 0, no = 0;
        for (int i = 0; i < 4; i++)
            if (tv[i] < 0f) inIdx[ni++] = i; else outIdx[no++] = i;
        if (ni == 0 || ni == 4) return;
        if (ni == 1)
        {
            int i0 = inIdx[0];
            EmitTri(verts,
                InterpIso(tp[i0], tp[outIdx[0]], tv[i0], tv[outIdx[0]]),
                InterpIso(tp[i0], tp[outIdx[1]], tv[i0], tv[outIdx[1]]),
                InterpIso(tp[i0], tp[outIdx[2]], tv[i0], tv[outIdx[2]]), prm, eps);
        }
        else if (ni == 3)
        {
            int o0 = outIdx[0];
            EmitTri(verts,
                InterpIso(tp[o0], tp[inIdx[0]], tv[o0], tv[inIdx[0]]),
                InterpIso(tp[o0], tp[inIdx[2]], tv[o0], tv[inIdx[2]]),
                InterpIso(tp[o0], tp[inIdx[1]], tv[o0], tv[inIdx[1]]), prm, eps);
        }
        else
        {
            int i0 = inIdx[0], i1 = inIdx[1], o0 = outIdx[0], o1 = outIdx[1];
            V3 p00 = InterpIso(tp[i0], tp[o0], tv[i0], tv[o0]);
            V3 p01 = InterpIso(tp[i0], tp[o1], tv[i0], tv[o1]);
            V3 p10 = InterpIso(tp[i1], tp[o0], tv[i1], tv[o0]);
            V3 p11 = InterpIso(tp[i1], tp[o1], tv[i1], tv[o1]);
            EmitTri(verts, p00, p01, p11, prm, eps);
            EmitTri(verts, p00, p11, p10, prm, eps);
        }
    }

    public MeshStats BuildMesh(in CadParams prm)
    {
        int N = Math.Clamp(prm.GridRes, 24, 112);
        const float B = 1.48f;
        float step = (2f * B) / N;
        float gradEps = step * 0.35f;
        int S = N + 1;
        int totalField = S * S * S;

        float[] field;
        List<Vertex> verts;
        if (_reuseBuffers)
        {
            if (_field.Length < totalField) _field = new float[totalField];
            field = _field;
            _verts.Clear();
            if (_verts.Capacity < N * N * 24) _verts.Capacity = N * N * 24;
            verts = _verts;
        }
        else
        {
            // Idiomatic C# per-request allocation
            field = new float[totalField];
            verts = new List<Vertex>(1024);
            _field = field;
            _verts = verts;
        }

        int inside = 0;
        for (int z = 0; z < S; z++)
        {
            float fz = -B + z * step;
            for (int y = 0; y < S; y++)
            {
                float fy = -B + y * step;
                int row = (z * S + y) * S;
                for (int x = 0; x < S; x++)
                {
                    float fx = -B + x * step;
                    float d = EvalSdf(new(fx, fy, fz), prm);
                    field[row + x] = d;
                    if (d < 0f) inside++;
                }
            }
        }

        int active = 0;
        Span<float> cv = stackalloc float[8];
        Span<V3> cp = stackalloc V3[8];
        Span<V3> tp = stackalloc V3[4];
        Span<float> tv = stackalloc float[4];

        for (int z = 0; z < N; z++)
        {
            float z0 = -B + z * step, z1 = z0 + step;
            for (int y = 0; y < N; y++)
            {
                float y0 = -B + y * step, y1 = y0 + step;
                for (int x = 0; x < N; x++)
                {
                    cv[0] = field[(z * S + y) * S + x];
                    cv[1] = field[(z * S + y) * S + (x + 1)];
                    cv[2] = field[(z * S + (y + 1)) * S + (x + 1)];
                    cv[3] = field[(z * S + (y + 1)) * S + x];
                    cv[4] = field[((z + 1) * S + y) * S + x];
                    cv[5] = field[((z + 1) * S + y) * S + (x + 1)];
                    cv[6] = field[((z + 1) * S + (y + 1)) * S + (x + 1)];
                    cv[7] = field[((z + 1) * S + (y + 1)) * S + x];

                    int mask = 0;
                    for (int k = 0; k < 8; k++) if (cv[k] < 0f) mask |= (1 << k);
                    if (mask == 0 || mask == 255) continue;
                    active++;

                    float x0 = -B + x * step, x1 = x0 + step;
                    cp[0] = new(x0, y0, z0); cp[1] = new(x1, y0, z0); cp[2] = new(x1, y1, z0); cp[3] = new(x0, y1, z0);
                    cp[4] = new(x0, y0, z1); cp[5] = new(x1, y0, z1); cp[6] = new(x1, y1, z1); cp[7] = new(x0, y1, z1);

                    for (int t = 0; t < 6; t++)
                    {
                        tp[0] = cp[CubeTets[t, 0]]; tp[1] = cp[CubeTets[t, 1]]; tp[2] = cp[CubeTets[t, 2]]; tp[3] = cp[CubeTets[t, 3]];
                        tv[0] = cv[CubeTets[t, 0]]; tv[1] = cv[CubeTets[t, 1]]; tv[2] = cv[CubeTets[t, 2]]; tv[3] = cv[CubeTets[t, 3]];
                        MarchTet(verts, tp, tv, prm, gradEps);
                    }
                }
            }
        }

        int vc = verts.Count;
        return new() { TriangleCount = vc / 3, VertexCount = vc, GridRes = N, ActiveCells = active, VolumeApprox = inside * step * step * step };
    }
}

// ============================================================================
// 3. PURE MANAGED C# 2D SPH FLUID (Idiomatic List<int>[] vs Expert Flat Grid)
// ============================================================================
public sealed class ManagedFluidWorld
{
    private readonly bool _idiomaticGrid;
    private float _w = 16f, _h = 9f, _cell = 0.25f;
    private int _gx = 64, _gy = 36;
    private uint _rng = 0xC0FFEE42u;

    private Particle[] _p = [];
    private float[] _px = [], _py = [], _dx = [], _dy = [];

    // Flat counting-sort grid (Expert C# — exact match to fluid_sim.cpp)
    private int[] _cellCount = [], _cellStart = [], _cellCursor = [], _sortedIdx = [], _pCell = [];
    // Idiomatic grid (List<int>[] per cell — what most C# devs write first!)
    private List<int>[] _buckets = [];

    public ManagedFluidWorld(bool idiomaticGrid) => _idiomaticGrid = idiomaticGrid;

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private float Rand01()
    {
        _rng = _rng * 1664525u + 1013904223u;
        return (_rng >> 8) * (1f / 16777216f);
    }

    public void InitDamBreak(float domainW, float domainH, int count)
    {
        _w = domainW; _h = domainH;
        _rng = 0xC0FFEE42u;
        _p = new Particle[count];
        _px = new float[count]; _py = new float[count];
        _dx = new float[count]; _dy = new float[count];

        int cols = (int)MathF.Sqrt(count * 0.72f);
        float spacing = 0.145f;
        for (int i = 0; i < count; i++)
        {
            int col = i % cols, row = i / cols;
            float jx = (Rand01() - 0.5f) * 0.03f;
            float jy = (Rand01() - 0.5f) * 0.03f;
            _p[i] = new()
            {
                X = V3.Clamp(0.45f + col * spacing + jx, 0.15f, _w - 0.15f),
                Y = V3.Clamp(0.45f + row * spacing + jy, 0.15f, _h - 0.15f),
            };
        }
    }

    private void RebuildGrid(float h)
    {
        _cell = h > 0.08f ? h : 0.25f;
        _gx = Math.Max(4, (int)MathF.Ceiling(_w / _cell));
        _gy = Math.Max(4, (int)MathF.Ceiling(_h / _cell));
        int numCells = _gx * _gy;
        int n = _p.Length;
        float invC = 1f / _cell;

        if (_idiomaticGrid)
        {
            _buckets = new List<int>[numCells];
            for (int c = 0; c < numCells; c++) _buckets[c] = new List<int>(8);
            for (int i = 0; i < n; i++)
            {
                int cx = (int)V3.Clamp(_p[i].X * invC, 0f, _gx - 1);
                int cy = (int)V3.Clamp(_p[i].Y * invC, 0f, _gy - 1);
                _buckets[cy * _gx + cx].Add(i);
            }
            return;
        }

        if (_cellCount.Length != numCells) { _cellCount = new int[numCells]; _cellStart = new int[numCells + 1]; _cellCursor = new int[numCells]; }
        else Array.Clear(_cellCount);
        if (_sortedIdx.Length != n) { _sortedIdx = new int[n]; _pCell = new int[n]; }

        for (int i = 0; i < n; i++)
        {
            int cx = (int)V3.Clamp(_p[i].X * invC, 0f, _gx - 1);
            int cy = (int)V3.Clamp(_p[i].Y * invC, 0f, _gy - 1);
            int cid = cy * _gx + cx;
            _pCell[i] = cid;
            _cellCount[cid]++;
        }
        int sum = 0;
        for (int c = 0; c < numCells; c++) { _cellStart[c] = sum; _cellCursor[c] = sum; sum += _cellCount[c]; }
        _cellStart[numCells] = sum;
        for (int i = 0; i < n; i++) _sortedIdx[_cellCursor[_pCell[i]]++] = i;
    }

    public SimStats Step(in SimParams sp)
    {
        float dt = V3.Clamp(sp.Dt, 0.001f, 0.025f);
        float h = V3.Clamp(sp.SmoothRadius, 0.15f, 0.8f);
        float h2 = h * h, invH = 1f / h;
        int n = _p.Length;
        Particle[] p = _p;

        for (int i = 0; i < n; i++)
        {
            p[i].Vx += sp.GravityX * dt;
            p[i].Vy += sp.GravityY * dt;
        }

        RebuildGrid(h);
        float invC = 1f / _cell;
        float visc = V3.Clamp(sp.Viscosity, 0f, 2f);

        if (visc > 1e-4f)
        {
            for (int i = 0; i < n; i++)
            {
                int cx = (int)V3.Clamp(p[i].X * invC, 0f, _gx - 1);
                int cy = (int)V3.Clamp(p[i].Y * invC, 0f, _gy - 1);
                for (int oy = -1; oy <= 1; oy++)
                {
                    int ny = cy + oy; if (ny < 0 || ny >= _gy) continue;
                    for (int ox = -1; ox <= 1; ox++)
                    {
                        int nx = cx + ox; if (nx < 0 || nx >= _gx) continue;
                        int cid = ny * _gx + nx;
                        if (_idiomaticGrid)
                        {
                            var bkt = _buckets[cid];
                            for (int k = 0; k < bkt.Count; k++)
                            {
                                int j = bkt[k]; if (j <= i) continue;
                                float rx = p[j].X - p[i].X, ry = p[j].Y - p[i].Y;
                                float d2 = rx * rx + ry * ry;
                                if (d2 >= h2 || d2 < 1e-8f) continue;
                                float d = MathF.Sqrt(d2), q = d * invH;
                                float nxv = rx / d, nyv = ry / d;
                                float u = (p[i].Vx - p[j].Vx) * nxv + (p[i].Vy - p[j].Vy) * nyv;
                                if (u > 0f)
                                {
                                    float imp = dt * (1f - q) * (visc * u + 0.15f * visc * u * u) * 0.5f;
                                    p[i].Vx -= imp * nxv; p[i].Vy -= imp * nyv;
                                    p[j].Vx += imp * nxv; p[j].Vy += imp * nyv;
                                }
                            }
                        }
                        else
                        {
                            int b = _cellStart[cid], e = _cellStart[cid + 1];
                            for (int k = b; k < e; k++)
                            {
                                int j = _sortedIdx[k]; if (j <= i) continue;
                                float rx = p[j].X - p[i].X, ry = p[j].Y - p[i].Y;
                                float d2 = rx * rx + ry * ry;
                                if (d2 >= h2 || d2 < 1e-8f) continue;
                                float d = MathF.Sqrt(d2), q = d * invH;
                                float nxv = rx / d, nyv = ry / d;
                                float u = (p[i].Vx - p[j].Vx) * nxv + (p[i].Vy - p[j].Vy) * nyv;
                                if (u > 0f)
                                {
                                    float imp = dt * (1f - q) * (visc * u + 0.15f * visc * u * u) * 0.5f;
                                    p[i].Vx -= imp * nxv; p[i].Vy -= imp * nyv;
                                    p[j].Vx += imp * nxv; p[j].Vy += imp * nyv;
                                }
                            }
                        }
                    }
                }
            }
        }

        for (int i = 0; i < n; i++)
        {
            _px[i] = p[i].X; _py[i] = p[i].Y;
            p[i].X += p[i].Vx * dt; p[i].Y += p[i].Vy * dt;
            _dx[i] = 0f; _dy[i] = 0f;
        }

        RebuildGrid(h);
        long pairs = 0;
        float dt2 = dt * dt;

        for (int i = 0; i < n; i++)
        {
            float rho = 0f, rhoNear = 0f;
            int cx = (int)V3.Clamp(p[i].X * invC, 0f, _gx - 1);
            int cy = (int)V3.Clamp(p[i].Y * invC, 0f, _gy - 1);
            for (int oy = -1; oy <= 1; oy++)
            {
                int ny = cy + oy; if (ny < 0 || ny >= _gy) continue;
                for (int ox = -1; ox <= 1; ox++)
                {
                    int nx = cx + ox; if (nx < 0 || nx >= _gx) continue;
                    int cid = ny * _gx + nx;
                    if (_idiomaticGrid)
                    {
                        var bkt = _buckets[cid];
                        for (int k = 0; k < bkt.Count; k++)
                        {
                            int j = bkt[k]; if (j == i) continue;
                            float rx = p[j].X - p[i].X, ry = p[j].Y - p[i].Y;
                            float d2 = rx * rx + ry * ry;
                            if (d2 >= h2) continue;
                            float q = 1f - MathF.Sqrt(d2) * invH;
                            float q2 = q * q;
                            rho += q2; rhoNear += q2 * q; pairs++;
                        }
                    }
                    else
                    {
                        int b = _cellStart[cid], e = _cellStart[cid + 1];
                        for (int k = b; k < e; k++)
                        {
                            int j = _sortedIdx[k]; if (j == i) continue;
                            float rx = p[j].X - p[i].X, ry = p[j].Y - p[i].Y;
                            float d2 = rx * rx + ry * ry;
                            if (d2 >= h2) continue;
                            float q = 1f - MathF.Sqrt(d2) * invH;
                            float q2 = q * q;
                            rho += q2; rhoNear += q2 * q; pairs++;
                        }
                    }
                }
            }
            p[i].Density = rho; p[i].NearDensity = rhoNear;
        }

        for (int i = 0; i < n; i++)
        {
            float press = sp.Stiffness * (p[i].Density - sp.RestDensity);
            float pressNear = sp.NearStiffness * p[i].NearDensity;
            float dxi = 0f, dyi = 0f;
            int cx = (int)V3.Clamp(p[i].X * invC, 0f, _gx - 1);
            int cy = (int)V3.Clamp(p[i].Y * invC, 0f, _gy - 1);
            for (int oy = -1; oy <= 1; oy++)
            {
                int ny = cy + oy; if (ny < 0 || ny >= _gy) continue;
                for (int ox = -1; ox <= 1; ox++)
                {
                    int nx = cx + ox; if (nx < 0 || nx >= _gx) continue;
                    int cid = ny * _gx + nx;
                    if (_idiomaticGrid)
                    {
                        var bkt = _buckets[cid];
                        for (int k = 0; k < bkt.Count; k++)
                        {
                            int j = bkt[k]; if (j == i) continue;
                            float rx = p[j].X - p[i].X, ry = p[j].Y - p[i].Y;
                            float d2 = rx * rx + ry * ry;
                            if (d2 >= h2 || d2 < 1e-8f) continue;
                            float d = MathF.Sqrt(d2), q = 1f - d * invH;
                            float disp = dt2 * (press * q + pressNear * q * q);
                            float ux = (rx / d) * disp * 0.5f, uy = (ry / d) * disp * 0.5f;
                            _dx[j] += ux; _dy[j] += uy; dxi -= ux; dyi -= uy;
                        }
                    }
                    else
                    {
                        int b = _cellStart[cid], e = _cellStart[cid + 1];
                        for (int k = b; k < e; k++)
                        {
                            int j = _sortedIdx[k]; if (j == i) continue;
                            float rx = p[j].X - p[i].X, ry = p[j].Y - p[i].Y;
                            float d2 = rx * rx + ry * ry;
                            if (d2 >= h2 || d2 < 1e-8f) continue;
                            float d = MathF.Sqrt(d2), q = 1f - d * invH;
                            float disp = dt2 * (press * q + pressNear * q * q);
                            float ux = (rx / d) * disp * 0.5f, uy = (ry / d) * disp * 0.5f;
                            _dx[j] += ux; _dy[j] += uy; dxi -= ux; dyi -= uy;
                        }
                    }
                }
            }
            _dx[i] += dxi; _dy[i] += dyi;
        }

        float pillarX = _w * 0.56f, pillarY = _h * 0.62f, pillarR = 1.05f;
        float invDt = 1f / dt, maxSpd = 0f, pad = 0.14f;
        double rhoSum = 0;
        for (int i = 0; i < n; i++)
        {
            float x = p[i].X + _dx[i], y = p[i].Y + _dy[i];
            float ox = x - pillarX, oy = y - pillarY;
            float od2 = ox * ox + oy * oy;
            if (od2 < pillarR * pillarR && od2 > 1e-6f)
            {
                float od = MathF.Sqrt(od2);
                x = pillarX + (ox / od) * pillarR;
                y = pillarY + (oy / od) * pillarR;
            }
            if (x < pad) x = pad; else if (x > _w - pad) x = _w - pad;
            if (y < pad) y = pad; else if (y > _h - pad) y = _h - pad;

            float vx = (x - _px[i]) * invDt, vy = (y - _py[i]) * invDt;
            float spd2 = vx * vx + vy * vy;
            if (spd2 > 900f) { float s = 30f / MathF.Sqrt(spd2); vx *= s; vy *= s; }
            float spd = MathF.Sqrt(vx * vx + vy * vy);
            if (spd > maxSpd) maxSpd = spd;
            rhoSum += p[i].Density;
            p[i].X = x; p[i].Y = y; p[i].Vx = vx; p[i].Vy = vy;
        }

        return new() { ParticleCount = n, MaxSpeed = maxSpd, AvgDensity = (float)(rhoSum / n), NeighborPairs = pairs };
    }
}
