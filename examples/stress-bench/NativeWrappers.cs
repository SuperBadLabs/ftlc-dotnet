using System.Runtime.InteropServices;

namespace StressBench;

public sealed unsafe class NativeRobotLib : IDisposable
{
    private readonly nint _lib;
    public readonly delegate* unmanaged[Cdecl]<nint> Create;
    public readonly delegate* unmanaged[Cdecl]<nint, void> Destroy;
    public readonly delegate* unmanaged[Cdecl]<nint, void> Reset;
    public readonly delegate* unmanaged[Cdecl]<nint, ControlParams*, ControlStats> Step;
    public readonly delegate* unmanaged[Cdecl]<nint, JointState> GetJoints;

    public NativeRobotLib(string soPath)
    {
        _lib = NativeLibrary.Load(soPath);
        Create = (delegate* unmanaged[Cdecl]<nint>)NativeLibrary.GetExport(_lib, "RobotController_create");
        Destroy = (delegate* unmanaged[Cdecl]<nint, void>)NativeLibrary.GetExport(_lib, "RobotController_destroy");
        Reset = (delegate* unmanaged[Cdecl]<nint, void>)NativeLibrary.GetExport(_lib, "RobotController_reset_pose");
        Step = (delegate* unmanaged[Cdecl]<nint, ControlParams*, ControlStats>)NativeLibrary.GetExport(_lib, "RobotController_step_control");
        GetJoints = (delegate* unmanaged[Cdecl]<nint, JointState>)NativeLibrary.GetExport(_lib, "RobotController_get_joints");
    }

    public void Dispose() => NativeLibrary.Free(_lib);
}

public sealed unsafe class NativeCadLib : IDisposable
{
    private readonly nint _lib;
    public readonly delegate* unmanaged[Cdecl]<nint> Create;
    public readonly delegate* unmanaged[Cdecl]<nint, void> Destroy;
    public readonly delegate* unmanaged[Cdecl]<nint, CadParams*, MeshStats> BuildMesh;
    public readonly delegate* unmanaged[Cdecl]<nint, Vertex*, int, int> CopyVertices;

    public NativeCadLib(string soPath)
    {
        _lib = NativeLibrary.Load(soPath);
        Create = (delegate* unmanaged[Cdecl]<nint>)NativeLibrary.GetExport(_lib, "CadKernel_create");
        Destroy = (delegate* unmanaged[Cdecl]<nint, void>)NativeLibrary.GetExport(_lib, "CadKernel_destroy");
        BuildMesh = (delegate* unmanaged[Cdecl]<nint, CadParams*, MeshStats>)NativeLibrary.GetExport(_lib, "CadKernel_build_mesh");
        CopyVertices = (delegate* unmanaged[Cdecl]<nint, Vertex*, int, int>)NativeLibrary.GetExport(_lib, "CadKernel_copy_vertices");
    }

    public void Dispose() => NativeLibrary.Free(_lib);
}

public sealed unsafe class NativeFluidLib : IDisposable
{
    private readonly nint _lib;
    public readonly delegate* unmanaged[Cdecl]<nint> Create;
    public readonly delegate* unmanaged[Cdecl]<nint, void> Destroy;
    public readonly delegate* unmanaged[Cdecl]<nint, float, float, int, void> InitDamBreak;
    public readonly delegate* unmanaged[Cdecl]<nint, SimParams*, SimStats> Step;

    public NativeFluidLib(string soPath)
    {
        _lib = NativeLibrary.Load(soPath);
        Create = (delegate* unmanaged[Cdecl]<nint>)NativeLibrary.GetExport(_lib, "FluidWorld_create");
        Destroy = (delegate* unmanaged[Cdecl]<nint, void>)NativeLibrary.GetExport(_lib, "FluidWorld_destroy");
        InitDamBreak = (delegate* unmanaged[Cdecl]<nint, float, float, int, void>)NativeLibrary.GetExport(_lib, "FluidWorld_init_dam_break");
        Step = (delegate* unmanaged[Cdecl]<nint, SimParams*, SimStats>)NativeLibrary.GetExport(_lib, "FluidWorld_step");
    }

    public void Dispose() => NativeLibrary.Free(_lib);
}
