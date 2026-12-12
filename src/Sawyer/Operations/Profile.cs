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
/// <param name="WallAngle">
/// Tilts the tool in the plane across the path so the side of the cutter leaves a sloped, flat wall, in degrees from
/// vertical (-45 to 45). The top edge of the wall stays on the curve. Positive: the wall leans into the material going
/// down, so the cut is wider at the bottom (an undercut seen from the tool side, e.g. a finger grip cut from the back of
/// a board). Negative: draft, the cut is narrower at the bottom. The tip is placed so the wall reaches the full depth;
/// with a positive angle the far edge of the cutter's end dips up to Ø·sin(angle) deeper, so use it for through cuts or
/// where the floor doesn't matter. Needs a side (not <see cref="ProfileSide.On"/>).
/// </param>
public sealed record ProfileSettings(
    ProfileSide Side,
    double Depth,
    double StepDown,
    Heights? Heights = null,
    bool Climb = false,
    double Tolerance = 0.02,
    double MaxSegment = 10,
    double WallAngle = 0);

/// <summary>
/// 2.5D profile: follows planar curves that lie parallel to the world XY plane, cutting downward in depth passes.
/// The geometry is in the coordinates of the work frame; place the frame on the robot with the Robots frame.
/// </summary>
public static class Profile
{
    const double AngleTolerance = 5 * Math.PI / 180;

    /// <summary>Largest wall angle in degrees.</summary>
    public const double MaxWallAngle = 45;

    /// <summary>Tool tips and tool axes of one depth pass.</summary>
    sealed record Level(Point3d[] Tips, Vector3d[] Axes);

    /// <summary>One curve's passes, from the first step down to the full depth.</summary>
    sealed record Pass(bool Closed, double Top, List<Level> Levels);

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

        double wallAngle = settings.WallAngle;

        if (!(double.IsFinite(wallAngle) && Math.Abs(wallAngle) <= MaxWallAngle))
            throw new ArgumentOutOfRangeException(nameof(settings), wallAngle, $"Wall angle must be between -{MaxWallAngle:0} and {MaxWallAngle:0} degrees.");

        bool tilted = Math.Abs(wallAngle) > 1e-9;
        double angle = wallAngle * Math.PI / 180;

        if (tilted)
        {
            if (settings.Side == ProfileSide.On)
                throw new ArgumentException("A wall angle needs a side (outside, inside, left or right): on the curve there is no wall to tilt.", nameof(settings));

            // How far the tilted cutter reaches below the top, measured along its axis: the collet must stay above it.
            double reach = (settings.Depth + (angle > 0 ? tool.Diameter * Math.Sin(angle) : 0)) / Math.Cos(angle);

            if (reach > tool.StickOut)
                throw new ArgumentException(
                    $"With a {wallAngle:0.#}° wall the cutter reaches {reach:0.##} mm along its axis below the top: more than the stick-out {tool.StickOut:0.##} mm.",
                    nameof(settings));
        }

        var passes = new List<Pass>();

        for (int i = 0; i < curves.Count; i++)
        {
            var curve = curves[i] ?? throw new ArgumentException($"Curve {i} is null.", nameof(curves));
            double top = CheckHorizontal(curve, settings.Tolerance, i);
            double[] depths = [.. Levels(top, settings.Depth, settings.StepDown).Select(z => top - z)];

            if (!tilted)
            {
                foreach (var path in ToolCenterPaths(curve, tool.Radius, settings, i))
                {
                    var points = ToPoints(path, settings);
                    var down = Enumerable.Repeat(-Vector3d.ZAxis, points.Length).ToArray();
                    var levels = depths.Select(d => new Level([.. points.Select(p => new Point3d(p.X, p.Y, top - d))], down)).ToList();
                    passes.Add(new(path.IsClosed, top, levels));
                }
            }
            else
            {
                passes.AddRange(TiltedPasses(curve, top, depths, angle, tool, settings, i));
            }
        }

        // One safe height for the whole operation, above the highest curve.
        double safeZ = passes.Max(p => p.Top) + heights.SafeHeight;
        var moves = new MoveList(tool);

        foreach (var pass in passes)
            AddPass(moves, pass, safeZ, heights.Clearance);

        return new(name, tool, moves.Moves);
    }

    /// <summary>
    /// Passes for a sloped wall. The wall plane contains the curve and leans by <paramref name="angle"/>; the cutter's
    /// axis lies parallel to it, one radius away, so the tool centre path is the curve offset by r·cos(angle) − d·tan(angle)
    /// at depth d, and the tip sits r·sin(angle) below the wall's bottom edge.
    /// </summary>
    static IEnumerable<Pass> TiltedPasses(Curve curve, double top, double[] depths, double angle, MillTool tool, ProfileSettings settings, int index)
    {
        double r = tool.Radius, sin = Math.Sin(angle), cos = Math.Cos(angle), tan = Math.Tan(angle);
        var perLevel = depths.Select(d => ToolCenterPaths(curve, r * cos - d * tan, settings, index).ToArray()).ToArray();
        int count = perLevel[0].Length;

        if (perLevel.Any(l => l.Length != count))
            throw new ArgumentException($"Curve {index} splits into a different number of paths at different depths with this wall angle. Use a smaller angle or split the curve.");

        for (int j = 0; j < count; j++)
        {
            bool closed = perLevel[0][j].IsClosed;
            var levels = new List<Level>();
            Point3d? previousStart = null;

            for (int k = 0; k < depths.Length; k++)
            {
                var path = perLevel[k][j];

                // Start each depth where the one above started, so the step down is short.
                if (closed && previousStart is { } p && path.ClosestPoint(new Point3d(p.X, p.Y, top), out double t))
                    path.ChangeClosedCurveSeam(t);

                var points = ToPoints(path, settings);
                var tangents = Tangents(points, closed);
                var tips = new Point3d[points.Length];
                var axes = new Vector3d[points.Length];

                for (int i = 0; i < points.Length; i++)
                {
                    // Material side: on the right of the travel direction for climb, on the left for conventional.
                    var material = settings.Climb
                        ? Vector3d.CrossProduct(tangents[i], Vector3d.ZAxis)
                        : Vector3d.CrossProduct(Vector3d.ZAxis, tangents[i]);
                    material.Unitize();

                    axes[i] = material * sin - Vector3d.ZAxis * cos;
                    tips[i] = new Point3d(points[i].X, points[i].Y, top - depths[k] - r * sin);
                }

                levels.Add(new(tips, axes));
                previousStart = points[0];
            }

            yield return new(closed, top, levels);
        }
    }

    /// <summary>Horizontal unit tangents at the points of a polyline (averaged at the corners).</summary>
    static Vector3d[] Tangents(Point3d[] points, bool closed)
    {
        int n = points.Length;
        var tangents = new Vector3d[n];

        Vector3d Segment(int a, int b)
        {
            var v = points[b] - points[a];
            v.Z = 0;
            return v.Unitize() ? v : Vector3d.Zero;
        }

        for (int i = 0; i < n; i++)
        {
            var before = i > 0 ? Segment(i - 1, i) : closed && n > 2 ? Segment(n - 2, n - 1) : Vector3d.Zero;
            var after = i < n - 1 ? Segment(i, i + 1) : closed && n > 2 ? Segment(0, 1) : Vector3d.Zero;
            var t = before + after;

            if (!t.Unitize())
                t = after.IsZero ? before : after;

            if (t.IsZero)
                throw new InvalidOperationException("A toolpath has zero-length segments.");

            tangents[i] = t;
        }

        return tangents;
    }

    static void AddPass(MoveList moves, Pass pass, double safeZ, double clearance)
    {
        double clearZ = pass.Top + clearance;
        var first = pass.Levels[0];

        moves.Rapid(Along(first, 0, safeZ));
        moves.Approach(Along(first, 0, clearZ));

        for (int k = 0; k < pass.Levels.Count; k++)
        {
            var level = pass.Levels[k];

            if (k > 0 && !pass.Closed)
            {
                // Open path: go back to the start above the material, then plunge again.
                var previous = pass.Levels[k - 1];
                moves.Retract(Along(previous, previous.Tips.Length - 1, safeZ));
                moves.Rapid(Along(level, 0, safeZ));
                moves.Approach(Along(level, 0, clearZ));
            }

            moves.Plunge(ToolFrame.Create(level.Tips[0], level.Axes[0]));

            for (int i = 1; i < level.Tips.Length; i++)
                moves.Cut(ToolFrame.Create(level.Tips[i], level.Axes[i]));
        }

        var last = pass.Levels[^1];
        moves.Retract(Along(last, last.Tips.Length - 1, safeZ));
    }

    /// <summary>The point at height <paramref name="z"/> on the tool axis line through a tip: approach and retract along the tool axis.</summary>
    static Plane Along(Level level, int i, double z)
    {
        var tip = level.Tips[i];
        var axis = level.Axes[i];
        double s = (z - tip.Z) / -axis.Z;
        return ToolFrame.Create(tip - axis * s, axis);
    }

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

    /// <summary>Number of open curves that a closed-curve side (outside, inside) turns into cuts on the curve.</summary>
    public static int CountOpenOnCurve(IEnumerable<Curve> curves, ProfileSide side) =>
        side is ProfileSide.Outside or ProfileSide.Inside ? curves.Count(c => c is { IsClosed: false }) : 0;

    /// <summary>
    /// The paths the tool tip follows: offset by <paramref name="distance"/> to the tool side (negative: to the material
    /// side) and oriented for climb or conventional milling.
    /// </summary>
    static IEnumerable<Curve> ToolCenterPaths(Curve curve, double distance, ProfileSettings settings, int index)
    {
        bool closed = curve.IsClosed;
        var side = settings.Side;

        if (closed && side is ProfileSide.Left or ProfileSide.Right)
            throw new ArgumentException($"Curve {index} is closed: use On, Outside or Inside.");

        if (!closed && side is ProfileSide.Outside or ProfileSide.Inside)
        {
            // An open curve has no inside or outside: cut on the curve (the component reports it as a remark).
            if (settings.WallAngle != 0)
                throw new ArgumentException($"Curve {index} is open: a wall angle needs Left or Right for open curves.");

            side = ProfileSide.On;
        }

        var source = curve.DuplicateCurve();
        bool flip = distance < 0;
        double amount = Math.Abs(distance);
        Curve[] offsets = side == ProfileSide.On || amount < settings.Tolerance / 10
            ? [source]
            : closed
                ? OffsetClosed(source, amount, (side == ProfileSide.Outside) != flip, settings.Tolerance, index)
                : OffsetOpen(source, amount, (side == ProfileSide.Left) != flip, settings.Tolerance, index);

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
