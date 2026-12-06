using Rhino.Geometry;

namespace Sawyer;

public enum MoveKind
{
    /// <summary>Fast move above the safe height.</summary>
    Rapid,

    /// <summary>Move from the safe height down to just above the material.</summary>
    Approach,

    /// <summary>Feed move into the material along the tool axis.</summary>
    Plunge,

    /// <summary>Cutting move.</summary>
    Cut,

    /// <summary>Move out of the material back to a safe position.</summary>
    Retract
}

/// <summary>
/// One tool position.
/// <para><see cref="Plane"/> origin: the tool tip (the robot TCP).
/// Z axis: the tool axis, pointing from the collet to the tip, i.e. into the material.
/// X axis: the reference for the tool roll. Round cutters cut the same at any rotation,
/// so <see cref="ToolRoll"/> is free to change it.</para>
/// </summary>
/// <param name="Feed">Feed in mm/min for <see cref="MoveKind.Plunge"/> and <see cref="MoveKind.Cut"/>; 0 otherwise.</param>
public readonly record struct MillMove(Plane Plane, MoveKind Kind, double Feed)
{
    public bool IsFeedMove => Kind is MoveKind.Plunge or MoveKind.Cut;
    public Point3d Tip => Plane.Origin;
    public Vector3d ToolAxis => Plane.ZAxis;

    public MillMove WithPlane(Plane plane) => this with { Plane = plane };
}
