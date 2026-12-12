using Rhino.Geometry;

namespace Sawyer;

/// <param name="Depth">Pocket depth below the outline in mm. For an opening through the board, its thickness plus a little.</param>
/// <param name="StepDown">Maximum depth per roughing pass in mm.</param>
/// <param name="StepOver">Distance between the roughing rings as a fraction of the cutter diameter, more than 0 and at most 0.5.</param>
/// <param name="Heights">Safe height and clearance above the outline's plane.</param>
/// <param name="StockToLeave">Radial stock in mm that roughing leaves on the walls for a finishing pass at full depth (e.g. 0.3 to 0.5). 0: no wall pass.</param>
/// <param name="FloorStock">Stock in mm that roughing leaves on the floor for a finishing pass. 0: no floor pass.</param>
/// <param name="Climb">Roughing in climb (counter-clockwise rings seen from above, for a clockwise spindle) or conventional (default).</param>
/// <param name="FinishClimb">Floor and wall finishing in climb (default: usually the cleaner wall in wood) or conventional.</param>
/// <param name="Feed">Roughing feed in mm/min; 0 uses the tool's cutting feed.</param>
/// <param name="FinishFeed">Finishing feed in mm/min; 0 uses the roughing feed.</param>
/// <param name="RampAngle">Angle of the ramp along the innermost ring that takes the cutter down to each new depth, in degrees.</param>
/// <param name="Tolerance">Chord tolerance for curves and offsets in mm.</param>
public sealed record PocketSettings(
    double Depth,
    double StepDown,
    double StepOver = 0.4,
    Heights? Heights = null,
    double StockToLeave = 0,
    double FloorStock = 0,
    bool Climb = false,
    bool FinishClimb = true,
    double Feed = 0,
    double FinishFeed = 0,
    double RampAngle = 3,
    double Tolerance = 0.02);

/// <summary>
/// Clears the area inside closed outlines: rings parallel to the outline, cut from the inside out at each depth, entered
/// by a ramp along the innermost ring. Optional finishing passes take the floor and wall stock off afterwards.
/// Each closed curve is one pocket (islands are not supported); the curve's plane is the top of the material, with its
/// normal pointing out of the material (up when the curve lies flat, or the given surface plane). For a pocket that runs
/// out over the part edge, extend the outline past the edge.
/// </summary>
public static class Pocket
{
    /// <summary>Largest step over as a fraction of the cutter diameter: up to half the diameter the rings leave no ridges.</summary>
    public const double MaxStepOver = 0.5;

    const double MaxSegment = 10;
    const double AngleTolerance = 5 * Math.PI / 180;

    sealed class Ring(Curve curve, Point3d[] counterClockwise)
    {
        public Curve Curve { get; } = curve;

        /// <summary>Closed polyline (first point repeated at the end), counter-clockwise seen from +Z.</summary>
        public Point3d[] CounterClockwise { get; } = counterClockwise;

        public List<Ring> Inner { get; } = [];
    }

    public static MillToolpath Create(IReadOnlyList<Curve> outlines, MillTool tool, PocketSettings settings, Plane? surface = null, string name = "Pocket")
    {
        ArgumentNullException.ThrowIfNull(outlines);
        ArgumentNullException.ThrowIfNull(tool);
        ArgumentNullException.ThrowIfNull(settings);

        if (outlines.Count == 0)
            throw new ArgumentException("No outlines.", nameof(outlines));

        Validate(tool, settings);

        if (surface is { IsValid: false })
            throw new ArgumentException("The surface plane is invalid.", nameof(surface));

        var heights = (settings.Heights ?? new()).Validate();
        var builder = new Builder(tool, settings, heights);

        for (int i = 0; i < outlines.Count; i++)
        {
            var (plane, local) = ToLocal(outlines[i], surface, settings.Tolerance, i);
            builder.Mill(plane, local, i);
        }

        builder.RetractToSafe();
        return new(name, tool, builder.Moves.Moves);
    }

    static void Validate(MillTool tool, PocketSettings settings)
    {
        Positive(settings.Depth, "Depth");
        Positive(settings.StepDown, "Step down");
        Positive(settings.Tolerance, "Tolerance");
        NonNegative(settings.StockToLeave, "Stock to leave");
        NonNegative(settings.FloorStock, "Floor stock");
        NonNegative(settings.Feed, "Feed");
        NonNegative(settings.FinishFeed, "Finish feed");

        if (!(double.IsFinite(settings.StepOver) && settings.StepOver > 0 && settings.StepOver <= MaxStepOver))
            throw new ArgumentOutOfRangeException(nameof(settings), settings.StepOver,
                $"Step over must be more than 0 and at most {MaxStepOver:0.#} (half the cutter diameter): wider steps can leave ridges or loose pieces.");

        if (!(double.IsFinite(settings.RampAngle) && settings.RampAngle > 0 && settings.RampAngle <= 90))
            throw new ArgumentOutOfRangeException(nameof(settings), settings.RampAngle, "Ramp angle must be more than 0 and at most 90 degrees.");

        if (settings.FloorStock >= settings.Depth)
            throw new ArgumentException($"Floor stock {settings.FloorStock:0.##} mm must be less than the depth {settings.Depth:0.##} mm.", nameof(settings));

        if (settings.Depth > tool.StickOut)
            throw new ArgumentException($"Depth {settings.Depth:0.##} mm is more than the tool stick-out {tool.StickOut:0.##} mm.", nameof(settings));

        if (tool.Shape == ToolShape.VBit)
            throw new ArgumentException("Pocket needs a flat, bull nose or ball cutter: a V-bit has no flat bottom to clear an area.", nameof(tool));
    }

    /// <summary>The outline's plane (Z out of the material) and the outline in that plane's coordinates (at z = 0).</summary>
    static (Plane Plane, Curve Local) ToLocal(Curve? outline, Plane? surface, double tolerance, int index)
    {
        if (outline is null || !outline.IsValid)
            throw new ArgumentException($"Outline {index} is missing or invalid.");

        if (!outline.IsClosed)
            throw new ArgumentException($"Outline {index} is open: Pocket needs closed curves. For a pocket that runs out over the part edge, extend the outline past the edge and close it.");

        Plane plane;
        Curve curve;

        if (surface is { } given)
        {
            plane = given;
            curve = Curve.ProjectToPlane(outline, plane) ?? throw new ArgumentException($"Outline {index} could not be projected onto the surface plane.");
        }
        else
        {
            if (!outline.TryGetPlane(out plane, tolerance))
                throw new ArgumentException($"Outline {index} is not planar.");

            double up = plane.ZAxis * Vector3d.ZAxis;

            if (Math.Abs(up) < 1e-6)
                throw new ArgumentException($"Outline {index} is vertical: give a surface plane whose Z axis points out of the material.");

            if (up < 0)
                plane.Flip();

            curve = outline.DuplicateCurve();
        }

        var local = curve.DuplicateCurve();
        local.Transform(Transform.PlaneToPlane(plane, Plane.WorldXY));
        local = Curve.ProjectToPlane(local, Plane.WorldXY) ?? throw new ArgumentException($"Outline {index} could not be flattened.");
        return (plane, local);
    }

    sealed class Builder(MillTool tool, PocketSettings settings, Heights heights)
    {
        readonly double _roughFeed = settings.Feed > 0 ? settings.Feed : tool.Feed;
        readonly double _finishFeed = settings.FinishFeed > 0 ? settings.FinishFeed : settings.Feed > 0 ? settings.Feed : tool.Feed;
        readonly double _ramp = Math.Tan(settings.RampAngle * Math.PI / 180);

        Transform _toWorld = Transform.Identity;
        Vector3d _axis = -Vector3d.ZAxis;
        Vector3d _xHint = Vector3d.XAxis;
        bool _inside;
        Point3d _current;

        public MoveList Moves { get; } = new(tool);

        double Tolerance => settings.Tolerance;

        public void Mill(Plane plane, Curve outline, int index)
        {
            _toWorld = Transform.PlaneToPlane(Plane.WorldXY, plane);
            _axis = -plane.ZAxis;
            _axis.Unitize();
            _xHint = plane.XAxis;

            double r = tool.Radius, stock = settings.StockToLeave;
            var walls = Inward(outline, r);

            if (walls.Length == 0)
                throw new ArgumentException($"Outline {index} is too small for the Ø{tool.Diameter:0.##} mm cutter.");

            var rough = stock > 0 ? Inward(outline, r + stock) : walls;

            // Parts narrower than the cutter plus the stock on both sides can only be cut to size: rough them without stock.
            var roots = rough.Select(c => Build(c, index)).ToList();
            var finishWalls = new List<(Curve Wall, Curve[] Inside)>();

            if (stock > 0)
            {
                foreach (var wall in walls)
                {
                    var inside = rough.Where(c => Contains(wall, c.PointAtStart)).ToArray();

                    if (inside.Length == 0)
                        roots.Add(Build(wall, index));
                    else
                        finishWalls.Add((wall, inside));
                }
            }

            foreach (var root in roots)
                CheckCovered(root, r, index);

            // Roughing, level by level.
            double roughDepth = settings.Depth - settings.FloorStock;
            double previous = 0;

            foreach (double z in Profile.Levels(0, roughDepth, settings.StepDown))
            {
                Clear(roots, previous, z, _roughFeed, settings.Climb);
                previous = z;
            }

            // Floor finishing at full depth, still clear of the wall stock.
            if (settings.FloorStock > 0)
                Clear(roots, previous, -settings.Depth, _finishFeed, settings.FinishClimb);

            // Wall finishing in as few passes as the flutes allow.
            foreach (var (wall, inside) in finishWalls)
                FinishWall(wall, inside);

            RetractToSafe();
        }

        /// <summary>Clears all rings at one depth, from the inside out.</summary>
        void Clear(List<Ring> roots, double previousFloor, double z, double feed, bool climb)
        {
            foreach (var root in roots)
                Visit(root, previousFloor, z, feed, climb);
        }

        void Visit(Ring ring, double previousFloor, double z, double feed, bool climb)
        {
            if (ring.Inner.Count == 0)
            {
                var points = Oriented(ring, climb, _inside ? _current : (Point3d?)null);
                Enter(points[0], previousFloor);
                Ramp(points, previousFloor, z, feed);
                CutRing(points, z, feed);
                return;
            }

            foreach (var inner in ring.Inner)
                Visit(inner, previousFloor, z, feed, climb);

            // Step out to this ring through the material between the rings, then go round it.
            var outer = Oriented(ring, climb, _current);
            Cut(outer[0], z, feed);
            CutRing(outer, z, feed);
        }

        void FinishWall(Curve wall, Curve[] inside)
        {
            var points = ToPoints(Orient(wall.DuplicateCurve(), settings.FinishClimb));

            // Lead in from the nearest point of the roughed area, which is clear down to the floor.
            int best = 0;
            double bestDistance = double.MaxValue;
            var from = Point3d.Unset;

            for (int i = 0; i < points.Length - 1; i++)
            {
                foreach (var c in inside)
                {
                    if (!c.ClosestPoint(points[i], out double t))
                        continue;

                    var q = c.PointAt(t);
                    double d = q.DistanceTo(points[i]);

                    if (d < bestDistance)
                        (bestDistance, best, from) = (d, i, q);
                }
            }

            if (!from.IsValid)
                throw new InvalidOperationException("No lead-in point was found for a finishing pass.");

            points = StartAt(points, best);
            var levels = Profile.Levels(0, settings.Depth, tool.FluteLength);

            RetractToSafe();
            Moves.Rapid(At(from, heights.SafeHeight));
            Moves.Approach(At(from, levels[0] + heights.Clearance));

            foreach (double z in levels)
            {
                Moves.Plunge(At(from, z));
                Cut(points[0], z, _finishFeed);
                CutRing(points, z, _finishFeed);
                Cut(from, z, _finishFeed);
            }

            _inside = true;
            _current = new Point3d(from.X, from.Y, levels[^1]);
        }

        /// <summary>From the safe height down into an area that is clear down to <paramref name="floor"/>.</summary>
        void Enter(Point3d start, double floor)
        {
            RetractToSafe();
            Moves.Rapid(At(start, heights.SafeHeight));
            Moves.Approach(At(start, floor + heights.Clearance));
            Moves.Plunge(At(start, floor));
            _inside = true;
        }

        /// <summary>Down from <paramref name="from"/> to <paramref name="to"/> along the ring, ending at its start.</summary>
        void Ramp(Point3d[] points, double from, double to, double feed)
        {
            double perimeter = Perimeter(points);

            // A ring smaller than the cutter's radius would only spin the tool on the spot: plunge instead.
            if (perimeter < Math.PI * tool.Radius)
            {
                Moves.Plunge(At(points[0], to));
                _current = new Point3d(points[0].X, points[0].Y, to);
                return;
            }

            double run = (from - to) / _ramp;
            int loops = Math.Max(1, (int)Math.Ceiling(run / perimeter - 1e-9));
            double total = loops * perimeter, travelled = 0;

            for (int loop = 0; loop < loops; loop++)
            {
                for (int i = 1; i < points.Length; i++)
                {
                    travelled += points[i - 1].DistanceTo(points[i]);
                    Cut(points[i], from - (from - to) * Math.Min(1, travelled / total), feed);
                }
            }
        }

        void CutRing(Point3d[] points, double z, double feed)
        {
            for (int i = 1; i < points.Length; i++)
                Cut(points[i], z, feed);
        }

        void Cut(Point3d xy, double z, double feed)
        {
            Moves.Cut(At(xy, z), feed);
            _current = new Point3d(xy.X, xy.Y, z);
        }

        public void RetractToSafe()
        {
            if (!_inside)
                return;

            Moves.Retract(At(_current, heights.SafeHeight));
            _inside = false;
        }

        /// <summary>Tool plane at a point of the outline's plane coordinates, at height <paramref name="z"/>.</summary>
        Plane At(Point3d xy, double z)
        {
            var point = new Point3d(xy.X, xy.Y, z);
            point.Transform(_toWorld);
            return ToolFrame.Create(point, _axis, _xHint);
        }

        Ring Build(Curve curve, int index)
        {
            var ring = new Ring(curve, ToPoints(Orient(curve.DuplicateCurve(), climb: true)));

            foreach (var inner in Inward(curve, settings.StepOver * tool.Diameter))
                ring.Inner.Add(Build(inner, index));

            return ring;
        }

        /// <summary>
        /// Every point inside the roughing area must be within a radius of a ring. Guards against offsets that
        /// silently fail, which would leave material (or a loose piece in a through cut).
        /// </summary>
        void CheckCovered(Ring root, double r, int index)
        {
            var rings = new List<Point3d[]>();
            Collect(root, rings);

            var box = root.Curve.GetBoundingBox(true);
            double step = Math.Max(r / 2, Math.Max(box.Max.X - box.Min.X, box.Max.Y - box.Min.Y) / 150);
            double limit = r + 2 * Tolerance + 1e-6;

            for (double x = box.Min.X + step / 2; x < box.Max.X; x += step)
            {
                for (double y = box.Min.Y + step / 2; y < box.Max.Y; y += step)
                {
                    var p = new Point3d(x, y, 0);

                    if (!Contains(root.Curve, p) || rings.Any(ring => Distance(ring, p) <= limit))
                        continue;

                    p.Transform(_toWorld);
                    throw new InvalidOperationException(
                        $"Outline {index}: the offsets would leave material near ({p.X:0.#}, {p.Y:0.#}, {p.Z:0.#}). Try a slightly different step over or tolerance.");
                }
            }
        }

        static void Collect(Ring ring, List<Point3d[]> rings)
        {
            rings.Add(ring.CounterClockwise);

            foreach (var inner in ring.Inner)
                Collect(inner, rings);
        }

        Point3d[] Oriented(Ring ring, bool climb, Point3d? near)
        {
            // In a pocket the material is outside the ring: climb runs counter-clockwise (material on the right).
            var points = climb ? ring.CounterClockwise : [.. Enumerable.Reverse(ring.CounterClockwise)];
            return near is { } p ? StartNear(points, p) : points;
        }

        Curve Orient(Curve curve, bool climb)
        {
            var wanted = climb ? CurveOrientation.CounterClockwise : CurveOrientation.Clockwise;

            if (curve.ClosedCurveOrientation(Vector3d.ZAxis) != wanted)
                curve.Reverse();

            return curve;
        }

        /// <summary>Closed polyline of a closed curve; the first point is repeated at the end.</summary>
        Point3d[] ToPoints(Curve curve)
        {
            Point3d[] points;

            if (curve.TryGetPolyline(out var polyline))
            {
                points = Profile.Densify([.. polyline], MaxSegment);
            }
            else
            {
                var converted = curve.ToPolyline(Tolerance, AngleTolerance, 0, MaxSegment);

                if (converted is null || !converted.TryGetPolyline(out var pl))
                    throw new InvalidOperationException("A pocket ring could not be converted to straight moves.");

                points = [.. pl];
            }

            if (points.Length < 3)
                throw new InvalidOperationException("A pocket ring has fewer than three points.");

            if (points[0].DistanceTo(points[^1]) > 1e-9)
                points = [.. points, points[0]];

            return points;
        }

        /// <summary>Closed curves offset inward by <paramref name="distance"/>; empty when nothing is left.</summary>
        Curve[] Inward(Curve curve, double distance)
        {
            double area = Area(curve);

            foreach (double signed in (double[])[distance, -distance])
            {
                var result = curve.Offset(Plane.WorldXY, signed, Tolerance, CurveOffsetCornerStyle.Round);

                if (result is not { Length: > 0 })
                    continue;

                var closed = result.Where(c => c is { IsValid: true, IsClosed: true }).ToArray();

                if (closed.Length == 0 || !(closed.Sum(Area) < area))
                    continue;

                // Keep only real offsets: inside the curve and the right distance from it.
                return closed.Where(c => Area(c) > Tolerance * Tolerance && IsOffset(c, curve, distance)).ToArray();
            }

            return [];
        }

        bool IsOffset(Curve offset, Curve curve, double distance)
        {
            var parameters = offset.DivideByCount(8, true);

            if (parameters is null)
                return false;

            foreach (double t in parameters)
            {
                var p = offset.PointAt(t);

                if (!Contains(curve, p) || !curve.ClosestPoint(p, out double u) || curve.PointAt(u).DistanceTo(p) < distance - 10 * Tolerance)
                    return false;
            }

            return true;
        }

        bool Contains(Curve curve, Point3d p) =>
            curve.Contains(new Point3d(p.X, p.Y, 0), Plane.WorldXY, Tolerance) == PointContainment.Inside;

        static double Area(Curve curve)
        {
            using var mass = AreaMassProperties.Compute(curve);
            return mass?.Area ?? 0;
        }
    }

    static double Perimeter(Point3d[] points)
    {
        double length = 0;

        for (int i = 1; i < points.Length; i++)
            length += points[i - 1].DistanceTo(points[i]);

        return length;
    }

    /// <summary>Shortest distance in XY from <paramref name="p"/> to a polyline.</summary>
    static double Distance(Point3d[] polyline, Point3d p)
    {
        double best = double.MaxValue;

        for (int i = 1; i < polyline.Length; i++)
        {
            double ax = polyline[i - 1].X, ay = polyline[i - 1].Y;
            double dx = polyline[i].X - ax, dy = polyline[i].Y - ay;
            double lengthSquared = dx * dx + dy * dy;
            double t = lengthSquared > 0 ? Math.Clamp(((p.X - ax) * dx + (p.Y - ay) * dy) / lengthSquared, 0, 1) : 0;
            double ex = ax + t * dx - p.X, ey = ay + t * dy - p.Y;
            best = Math.Min(best, ex * ex + ey * ey);
        }

        return Math.Sqrt(best);
    }

    /// <summary>The closed polyline starting at the point on it nearest to <paramref name="target"/>.</summary>
    static Point3d[] StartNear(Point3d[] closed, Point3d target)
    {
        int n = closed.Length - 1;
        int segment = 0;
        double best = double.MaxValue, bestT = 0;

        for (int i = 0; i < n; i++)
        {
            var a = closed[i];
            var b = closed[i + 1];
            double dx = b.X - a.X, dy = b.Y - a.Y, lengthSquared = dx * dx + dy * dy;
            double t = lengthSquared > 0 ? Math.Clamp(((target.X - a.X) * dx + (target.Y - a.Y) * dy) / lengthSquared, 0, 1) : 0;
            double ex = a.X + t * dx - target.X, ey = a.Y + t * dy - target.Y, d = ex * ex + ey * ey;

            if (d < best)
                (best, segment, bestT) = (d, i, t);
        }

        var start = closed[segment] + (closed[segment + 1] - closed[segment]) * bestT;
        var result = new List<Point3d>(n + 2) { start };

        for (int k = 1; k <= n; k++)
            result.Add(closed[(segment + k) % n]);

        result.Add(start);
        return [.. result];
    }

    /// <summary>The closed polyline starting at vertex <paramref name="index"/>.</summary>
    static Point3d[] StartAt(Point3d[] closed, int index)
    {
        int n = closed.Length - 1;
        var result = new Point3d[n + 1];

        for (int k = 0; k <= n; k++)
            result[k] = closed[(index + k) % n];

        return result;
    }

    static void Positive(double value, string name)
    {
        if (!(double.IsFinite(value) && value > 0))
            throw new ArgumentOutOfRangeException(nameof(value), value, $"{name} must be positive.");
    }

    static void NonNegative(double value, string name)
    {
        if (!(double.IsFinite(value) && value >= 0))
            throw new ArgumentOutOfRangeException(nameof(value), value, $"{name} must be zero or positive.");
    }
}
