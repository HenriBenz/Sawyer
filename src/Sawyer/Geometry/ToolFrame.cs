using Rhino.Geometry;

namespace Sawyer;

/// <summary>
/// Builds and rotates tool planes. Plain vector math, so it behaves the same everywhere.
/// </summary>
public static class ToolFrame
{
    const double ParallelTolerance = 1e-6;

    /// <summary>
    /// A tool plane at <paramref name="tip"/> whose Z axis is <paramref name="toolAxis"/> (collet to tip).
    /// The X axis is <paramref name="xHint"/> projected perpendicular to Z, falling back to world X, then world Y.
    /// </summary>
    public static Plane Create(Point3d tip, Vector3d toolAxis, Vector3d? xHint = null)
    {
        var z = Normalize(toolAxis, nameof(toolAxis));
        var x = Perpendicular(xHint ?? Vector3d.XAxis, z);

        if (x.IsZero)
            x = Perpendicular(Vector3d.XAxis, z);

        if (x.IsZero)
            x = Perpendicular(Vector3d.YAxis, z);

        var y = Vector3d.CrossProduct(z, x);
        return new Plane(tip, x, y);
    }

    /// <summary>A plane for vertical milling: the tool points straight down.</summary>
    public static Plane Down(Point3d tip) => Create(tip, -Vector3d.ZAxis);

    /// <summary>Rotates the plane about its own Z axis (the tool axis) by <paramref name="radians"/>.</summary>
    public static Plane RotateAboutToolAxis(Plane plane, double radians)
    {
        double c = Math.Cos(radians), s = Math.Sin(radians);
        var x = plane.XAxis * c + plane.YAxis * s;
        var y = plane.YAxis * c - plane.XAxis * s;
        return new Plane(plane.Origin, x, y);
    }

    /// <summary>Signed rotation in radians about <paramref name="axis"/> that turns <paramref name="from"/> into <paramref name="to"/> (both projected perpendicular to the axis).</summary>
    public static double SignedAngle(Vector3d from, Vector3d to, Vector3d axis)
    {
        var z = Normalize(axis, nameof(axis));
        var a = Perpendicular(from, z);
        var b = Perpendicular(to, z);

        if (a.IsZero || b.IsZero)
            return 0;

        double sin = Vector3d.CrossProduct(a, b) * z;
        double cos = a * b;
        return Math.Atan2(sin, cos);
    }

    /// <summary>Same plane with the tool axis reversed (X kept, Y and Z flipped).</summary>
    public static Plane FlipToolAxis(Plane plane) => new(plane.Origin, plane.XAxis, -plane.YAxis);

    internal static Vector3d Normalize(Vector3d v, string name)
    {
        double length = v.Length;

        if (!(length > ParallelTolerance) || !double.IsFinite(length))
            throw new ArgumentException("Vector has zero length.", name);

        return v / length;
    }

    static Vector3d Perpendicular(Vector3d v, Vector3d unitZ)
    {
        var p = v - unitZ * (v * unitZ);
        double length = p.Length;
        return length > ParallelTolerance ? p / length : Vector3d.Zero;
    }
}
