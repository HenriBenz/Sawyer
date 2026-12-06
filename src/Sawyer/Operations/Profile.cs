using Rhino.Geometry;

namespace Sawyer;

public enum ProfileSide
{
    /// <summary>Tool center on the curve (engraving, slotting).</summary>
    On,

    /// <summary>Closed curves: tool outside, the curve is the edge of the part.</summary>
    Outside,

    /// <summary>Closed curves: tool inside, the curve is the edge of a hole.</summary>
    Inside,

    /// <summary>Open curves: tool on the left, looking along the curve.</summary>
    Left,

    /// <summary>Open curves: tool on the right, looking along the curve.</summary>
    Right
}

/// <param name="Depth">Total cutting depth below the curve, in mm.</param>
/// <param name="StepDown">Maximum depth per pass, in mm.</param>
/// <param name="Climb">
/// Climb milling when true, conventional when false. Assumes a clockwise spindle seen from above (standard routers).
/// Conventional is the default: it pulls the tool less into the part, which suits a robot arm's lower stiffness.
/// </param>
/// <param name="Tolerance">Chord tolerance when turning curves into straight moves, in mm.</param>
/// <param name="MaxSegment">Longest straight move, in mm. Shorter segments give the tool roll more freedom.</param>
public sealed record ProfileSettings(
    ProfileSide Side,
    double Depth,
    double StepDown,
    Heights? Heights = null,
    bool Climb = false,
    double Tolerance = 0.02,
    double MaxSegment = 10);

/// <summary>
/// 2.5D profile: follows planar curves that lie parallel to the world XY plane, cutting downward in depth passes.
/// The geometry is in the coordinates of the work frame; place the frame on the robot with the Robots frame.
/// </summary>
public static class Profile
{
    const double AngleTolerance = 5 * Math.PI / 180;

    public static MillToolpath Create(IReadOnlyList<Curve> curves, MillTool tool, ProfileSettings settings, string name = "Profile")
    {
        ArgumentNullException.ThrowIfNull(tool);
        ArgumentNullException.ThrowIfNull(settings);

        if (curves.Count == 0)
            throw new ArgumentException("No curves.", nameof(curves));

        var heights = (settings.Heights ?? new()).Validate();
        CheckPositive(settings.Depth, nameof(settings.Depth));
        CheckPositive(settings.StepDown, nameof(settings.StepDown));
        CheckPositive(settings.Tolerance, nameof(settings.Tolerance));
        CheckPositive(settings.MaxSegment, nameof(settings.MaxSegment));

        if (settings.Depth > tool.StickOut)
            throw new ArgumentException($"Depth {settings.Depth:0.##} mm is more than the tool stick-out {tool.StickOut:0.##} mm.", nameof(settings));

        var paths = new List<(Point3d[] Points, bool Closed, double Top)>();

        for (int i = 0; i < curves.Count; i++)
        {
            var curve = curves[i] ?? throw new ArgumentException($"Curve {i} is null.", nameof(curves));
            double top = CheckHorizontal(curve, settings.Tolerance, i);

            foreach (var path in ToolCenterPaths(curve, tool, settings, i))
                paths.Add((ToPoints(path, settings), path.IsClosed, top));
        }

        // One safe height for the whole operation, above the highest curve.
        double safeZ = paths.Max(p => p.Top) + heights.SafeHeight;
        var moves = new MoveList(tool);

        foreach (var (points, closed, top) in paths)
            AddPath(moves, points, closed, top, safeZ, heights.Clearance, settings);

        return new(name, tool, moves.Moves);
    }

    static void AddPath(MoveList moves, Point3d[] points, bool closed, double top, double safeZ, double clearance, ProfileSettings settings)
    {
        var levels = Levels(top, settings.Depth, settings.StepDown);
        var start = points[0];

        moves.Rapid(At(start, safeZ));
        moves.Approach(At(start, top + clearance));

        for (int level = 0; level < levels.Length; level++)
        {
            double z = levels[level];

            if (level > 0 && !closed)
            {
                // Open path: go back to the start above the material, then plunge again.
                moves.Retract(At(points[^1], safeZ));
                moves.Rapid(At(start, safeZ));
                moves.Approach(At(start, top + clearance));
            }

            moves.Plunge(At(start, z));

            for (int i = 1; i < points.Length; i++)
                moves.Cut(At(points[i], z));
        }

        moves.Retract(At(points[^1], safeZ));
    }

    static Plane At(Point3d xy, double z) => ToolFrame.Down(new Point3d(xy.X, xy.Y, z));

    /// <summary>Z levels of the passes, from the first step down to the full depth.</summary>
    internal static double[] Levels(double top, double depth, double stepDown)
    {
        int count = (int)Math.Ceiling(depth / stepDown - 1e-9);
        var levels = new double[count];

        for (int i = 0; i < count; i++)
            levels[i] = top - Math.Min((i + 1) * stepDown, depth);

        return levels;
    }

    static double CheckHorizontal(Curve curve, double tolerance, int index)
    {
        var box = curve.GetBoundingBox(true);

        if (!box.IsValid)
            throw new ArgumentException($"Curve {index} is invalid.");

        if (box.Max.Z - box.Min.Z > tolerance)
            throw new ArgumentException($"Curve {index} is not flat in Z. Profile needs curves parallel to the XY plane of the work frame.");

        return box.Min.Z;
    }

    /// <summary>The paths the tool tip follows: offset by the tool radius and oriented for climb or conventional milling.</summary>
    static IEnumerable<Curve> ToolCenterPaths(Curve curve, MillTool tool, ProfileSettings settings, int index)
    {
        bool closed = curve.IsClosed;
        var side = settings.Side;

        if (closed && side is ProfileSide.Left or ProfileSide.Right)
            throw new ArgumentException($"Curve {index} is closed: use On, Outside or Inside.");

        if (!closed && side is ProfileSide.Outside or ProfileSide.Inside)
            throw new ArgumentException($"Curve {index} is open: use On, Left or Right.");

        var source = curve.DuplicateCurve();
        Curve[] offsets = side == ProfileSide.On
            ? [source]
            : closed
                ? OffsetClosed(source, tool.Radius, side == ProfileSide.Outside, settings.Tolerance, index)
                : OffsetOpen(source, tool.Radius, side == ProfileSide.Left, settings.Tolerance, index);

        foreach (var offset in offsets)
        {
            Orient(offset, side, settings.Climb);
            yield return offset;
        }
    }

    static Curve[] OffsetClosed(Curve curve, double distance, bool outside, double tolerance, int index)
    {
        var plane = new Plane(new Point3d(0, 0, curve.PointAtStart.Z), Vector3d.ZAxis);
        double area = Area(curve, index);

        foreach (double signed in (double[])[distance, -distance])
        {
            var result = curve.Offset(plane, signed, tolerance, CurveOffsetCornerStyle.Round);

            if (result is not { Length: > 0 })
                continue;

            double offsetArea = result.Sum(c => c.IsClosed ? Area(c, index) : 0);

            if (outside ? offsetArea > area : offsetArea < area)
                return result.Where(c => c.IsClosed).ToArray() is { Length: > 0 } closed
                    ? closed
                    : throw new InvalidOperationException($"Offset of curve {index} is not closed.");
        }

        throw new ArgumentException(outside
            ? $"Curve {index} could not be offset outward."
            : $"Curve {index} is too small for this tool, or could not be offset inward.");
    }

    static Curve[] OffsetOpen(Curve curve, double distance, bool left, double tolerance, int index)
    {
        var tangent = curve.TangentAtStart;
        var side = Vector3d.CrossProduct(Vector3d.ZAxis, tangent);

        if (!left)
            side = -side;

        var directionPoint = curve.PointAtStart + side * distance;
        var result = curve.Offset(directionPoint, Vector3d.ZAxis, distance, tolerance, CurveOffsetCornerStyle.Round);

        return result is { Length: > 0 }
            ? result
            : throw new ArgumentException($"Curve {index} could not be offset.");
    }

    static double Area(Curve curve, int index)
    {
        using var mass = AreaMassProperties.Compute(curve);
        return mass?.Area ?? throw new ArgumentException($"Curve {index} is not a valid closed planar curve.");
    }

    /// <summary>
    /// Direction of travel. With a clockwise spindle (seen from above), climb milling has the material on the right
    /// of the direction of travel: outside profiles run clockwise, inside profiles counter-clockwise.
    /// </summary>
    static void Orient(Curve path, ProfileSide side, bool climb)
    {
        if (side == ProfileSide.On)
            return;

        if (path.IsClosed)
        {
            bool clockwise = (side == ProfileSide.Outside) == climb;
            var wanted = clockwise ? CurveOrientation.Clockwise : CurveOrientation.CounterClockwise;

            if (path.ClosedCurveOrientation(Vector3d.ZAxis) != wanted)
                path.Reverse();
        }
        else
        {
            // Tool on the left means material on the right: climb when travelling along the curve.
            bool alongCurveIsClimb = side == ProfileSide.Left;

            if (alongCurveIsClimb != climb)
                path.Reverse();
        }
    }

    static Point3d[] ToPoints(Curve path, ProfileSettings settings)
    {
        Point3d[] points;

        if (path.TryGetPolyline(out var polyline))
        {
            points = Densify([.. polyline], settings.MaxSegment);
        }
        else
        {
            var polylineCurve = path.ToPolyline(settings.Tolerance, AngleTolerance, 0, settings.MaxSegment)
                ?? throw new InvalidOperationException("A toolpath curve could not be converted to straight moves.");

            points = polylineCurve.TryGetPolyline(out var converted)
                ? [.. converted]
                : throw new InvalidOperationException("A toolpath curve could not be converted to straight moves.");
        }

        if (points.Length < 2)
            throw new InvalidOperationException("A toolpath has fewer than two points.");

        return points;
    }

    /// <summary>Splits long polyline segments so no move is longer than <paramref name="maxSegment"/>.</summary>
    internal static Point3d[] Densify(IReadOnlyList<Point3d> polyline, double maxSegment)
    {
        List<Point3d> points = [polyline[0]];

        for (int i = 1; i < polyline.Count; i++)
        {
            var a = polyline[i - 1];
            var b = polyline[i];
            int parts = Math.Max(1, (int)Math.Ceiling(a.DistanceTo(b) / maxSegment - 1e-9));

            for (int k = 1; k <= parts; k++)
                points.Add(a + (b - a) * ((double)k / parts));
        }

        return [.. points];
    }

    static void CheckPositive(double value, string name)
    {
        if (!(double.IsFinite(value) && value > 0))
            throw new ArgumentOutOfRangeException(name, value, $"{name} must be a positive number.");
    }
}
