using NUnit.Framework;
using Rhino.Geometry;
using Rhino.Testing.Fixtures;

namespace Sawyer.Tests;

[TestFixture]
public sealed class PocketTests : RhinoTestFixture
{
    static readonly MillTool Tool = new("6 mm flat", ToolShape.Flat, 6, 22, 30, feed: 1200, plungeFeed: 300);
    const double R = 3, Tol = 0.05;

    static Curve Polygon(params (double X, double Y)[] corners) =>
        new Polyline([.. corners.Select(c => new Point3d(c.X, c.Y, 0)), new Point3d(corners[0].X, corners[0].Y, 0)]).ToNurbsCurve();

    static Curve Rectangle(double width, double height) =>
        Polygon((-width / 2, -height / 2), (width / 2, -height / 2), (width / 2, height / 2), (-width / 2, height / 2));

    // Two 30 x 30 lobes joined by a 10 mm neck: the rings split into two regions.
    static readonly (double, double)[] DumbbellCorners =
        [(-50, -15), (-20, -15), (-20, -5), (20, -5), (20, -15), (50, -15), (50, 15), (20, 15), (20, 5), (-20, 5), (-20, 15), (-50, 15)];

    /// <summary>Distance from a point to the outline (XY), negative outside.</summary>
    static double Inset(Curve outline, Point3d p)
    {
        outline.ClosestPoint(new Point3d(p.X, p.Y, 0), out double t);
        double d = outline.PointAt(t).DistanceTo(new Point3d(p.X, p.Y, 0));
        bool inside = outline.Contains(new Point3d(p.X, p.Y, 0), Plane.WorldXY, 1e-6) != PointContainment.Outside;
        return inside ? d : -d;
    }

    /// <summary>Every grid point at least <paramref name="inset"/> inside the outline is within a radius of a cut at <paramref name="z"/>.</summary>
    static void AssertCleared(MillToolpath path, Curve outline, double z, double inset)
    {
        var moves = path.Moves;
        var segments = new List<(Point3d A, Point3d B)>();

        for (int i = 1; i < moves.Count; i++)
        {
            if (moves[i].IsFeedMove && Math.Abs(moves[i].Tip.Z - z) < 1e-6 && Math.Abs(moves[i - 1].Tip.Z - z) < 1e-6)
                segments.Add((moves[i - 1].Tip, moves[i].Tip));
        }

        var box = outline.GetBoundingBox(true);

        for (double x = box.Min.X; x <= box.Max.X; x += 1)
        {
            for (double y = box.Min.Y; y <= box.Max.Y; y += 1)
            {
                var p = new Point3d(x, y, z);

                if (Inset(outline, p) < inset)
                    continue;

                double nearest = double.MaxValue;

                foreach (var (a, b) in segments)
                    nearest = Math.Min(nearest, new Line(a, b).DistanceTo(p, true));

                Assert.That(nearest, Is.LessThanOrEqualTo(R + Tol), $"uncut spot at ({x}, {y}, {z})");
            }
        }
    }

    [Test]
    public void ClearsARectangleFromTheInsideOutToDepth()
    {
        var outline = Rectangle(60, 40);
        var path = Pocket.Create([outline], Tool, new(Depth: 6, StepDown: 3));
        var cuts = path.Moves.Where(m => m.IsFeedMove).ToArray();

        Assert.That(path.Moves[0].Kind, Is.EqualTo(MoveKind.Rapid));
        Assert.That(path.Moves[0].Tip.Z, Is.EqualTo(20).Within(1e-9));
        Assert.That(path.Moves[^1].Kind, Is.EqualTo(MoveKind.Retract));
        Assert.That(path.Moves[^1].Tip.Z, Is.EqualTo(20).Within(1e-9));
        Assert.That(cuts.Min(m => m.Tip.Z), Is.EqualTo(-6).Within(1e-9));
        Assert.That(path.Moves.All(m => m.ToolAxis.Z < -1 + 1e-9), "vertical tool");

        foreach (var m in cuts)
            Assert.That(Inset(outline, m.Tip), Is.GreaterThanOrEqualTo(R - Tol), "the cutter stays inside the outline");

        foreach (double z in new[] { -3.0, -6.0 })
        {
            var level = cuts.Where(m => m.Kind == MoveKind.Cut && Math.Abs(m.Tip.Z - z) < 1e-9).ToArray();
            Assert.That(level[0].Tip.DistanceTo(new Point3d(0, 0, z)), Is.LessThan(level[^1].Tip.DistanceTo(new Point3d(0, 0, z))), "inside out");
            Assert.That(Inset(outline, level[^1].Tip), Is.EqualTo(R).Within(Tol), "the level ends on the outermost ring");
            AssertCleared(path, outline, z, R);
        }

        // Entered by a ramp, not a plunge into material: the only plunges are down to the surface or a cleared floor.
        var plunges = path.Moves.Where(m => m.Kind == MoveKind.Plunge).ToArray();
        Assert.That(plunges.Select(m => m.Tip.Z), Is.EqualTo(new[] { 0.0, -3.0 }).Within(1e-9));
    }

    [Test]
    public void StockIsLeftForFloorAndWallFinishing()
    {
        var outline = Rectangle(60, 40);
        var path = Pocket.Create([outline], Tool, new(Depth: 6, StepDown: 3, StockToLeave: 0.5, FloorStock: 0.3, Feed: 1000, FinishFeed: 400));
        var rough = path.Moves.Where(m => m.Kind == MoveKind.Cut && m.Feed == 1000).ToArray();
        var finish = path.Moves.Where(m => m.Kind == MoveKind.Cut && m.Feed == 400).ToArray();

        Assert.That(rough, Is.Not.Empty);
        Assert.That(rough.Min(m => m.Tip.Z), Is.EqualTo(-5.7).Within(1e-9), "roughing stops at the floor stock");

        foreach (var m in rough)
            Assert.That(Inset(outline, m.Tip), Is.GreaterThanOrEqualTo(R + 0.5 - Tol), "roughing leaves the wall stock");

        var floor = finish.Where(m => Math.Abs(m.Tip.Z + 6) < 1e-9).ToArray();
        Assert.That(floor, Is.Not.Empty, "a floor pass at full depth");

        // The wall pass runs one radius inside the outline, in climb (counter-clockwise in a pocket).
        var wall = floor.Where(m => Math.Abs(Inset(outline, m.Tip) - R) < Tol).Select(m => m.Tip).ToArray();
        Assert.That(wall.Length, Is.GreaterThan(4));
        Assert.That(wall.Min(p => p.X), Is.EqualTo(-27).Within(Tol));
        Assert.That(wall.Max(p => p.Y), Is.EqualTo(17).Within(Tol));
        Assert.That(SignedArea(wall), Is.GreaterThan(0), "climb finish runs counter-clockwise");

        foreach (var m in finish)
            Assert.That(Inset(outline, m.Tip), Is.GreaterThanOrEqualTo(R - Tol), "finishing stays inside the outline");

        AssertCleared(path, outline, -6, R);
    }

    [Test]
    public void ConventionalRoughingRunsClockwise()
    {
        var outline = Rectangle(60, 40);
        var path = Pocket.Create([outline], Tool, new(Depth: 3, StepDown: 3));
        var outer = path.Moves.Where(m => m.Kind == MoveKind.Cut && Math.Abs(m.Tip.Z + 3) < 1e-9 && Math.Abs(Inset(outline, m.Tip) - R) < Tol)
            .Select(m => m.Tip).ToArray();

        Assert.That(SignedArea(outer), Is.LessThan(0));
    }

    [Test]
    public void SplitRegionsAreEachEnteredAndCleared()
    {
        var outline = Polygon(DumbbellCorners);
        var path = Pocket.Create([outline], Tool, new(Depth: 4, StepDown: 2));
        var cuts = path.Moves.Where(m => m.IsFeedMove).ToArray();

        foreach (var m in cuts)
            Assert.That(Inset(outline, m.Tip), Is.GreaterThanOrEqualTo(R - Tol), "the cutter stays inside the outline");

        Assert.That(path.Moves.Count(m => m.Kind == MoveKind.Approach), Is.EqualTo(4), "two regions, two levels");
        AssertCleared(path, outline, -2, R);
        AssertCleared(path, outline, -4, R);
    }

    [Test]
    public void TiltedOutlineMillsAlongItsNormal()
    {
        var plane = new Plane(new Point3d(100, 0, 50), new Vector3d(1, 0, 1));
        var square = new Rectangle3d(plane, new Interval(-20, 20), new Interval(-20, 20)).ToNurbsCurve();
        var path = Pocket.Create([square], Tool, new(Depth: 4, StepDown: 2));
        var normal = plane.ZAxis;
        normal.Unitize();
        double deepest = double.MaxValue;

        foreach (var m in path.Moves)
        {
            Assert.That((m.ToolAxis + normal).Length, Is.LessThan(1e-9), "tool points into the material");

            if (m.IsFeedMove)
                deepest = Math.Min(deepest, (m.Tip - plane.Origin) * normal);
        }

        Assert.That(deepest, Is.EqualTo(-4).Within(1e-9));
    }

    [Test]
    public void GripOpeningThroughADrawerFront()
    {
        // 12 mm bit, 120 x 35 mm opening with 10 mm corners, through 18 mm plywood (18.5 deep), 0.5 mm left for a finish pass.
        var bit = new MillTool("12 mm", ToolShape.Flat, 12, 25, 35, feed: 1200, plungeFeed: 300);
        var rectangle = new Rectangle3d(Plane.WorldXY, new Interval(-60, 60), new Interval(-17.5, 17.5)).ToNurbsCurve();
        var outline = Curve.CreateFilletCornersCurve(rectangle, 10, 0.001, 0.01);
        var path = Pocket.Create([outline], bit, new(Depth: 18.5, StepDown: 3, StockToLeave: 0.5, FinishFeed: 400));
        var feedMoves = path.Moves.Where(m => m.IsFeedMove).ToArray();

        Assert.That(path.Count, Is.LessThan(20000));
        Assert.That(feedMoves.Min(m => m.Tip.Z), Is.EqualTo(-18.5).Within(1e-9));

        foreach (var m in feedMoves)
            Assert.That(Inset(outline, m.Tip), Is.GreaterThanOrEqualTo(6 - Tol), "the cutter stays inside the opening");

        var wall = feedMoves.Where(m => m.Feed == 400 && Math.Abs(m.Tip.Z + 18.5) < 1e-9).ToArray();
        Assert.That(wall.Max(m => m.Tip.X), Is.EqualTo(54).Within(Tol), "the wall pass runs a radius inside the outline at full depth");
        TestContext.Progress.WriteLine($"grip opening: {path.Count} moves, {path.CutLength / 1000:0.00} m, {path.FeedMinutes:0.0} min at feed");
    }

    [Test]
    public void RejectsBadInput()
    {
        var open = new LineCurve(new Point3d(0, 0, 0), new Point3d(10, 0, 0));
        Assert.Throws<ArgumentException>(() => Pocket.Create([open], Tool, new(5, 2)));
        Assert.Throws<ArgumentException>(() => Pocket.Create([Rectangle(5, 5)], Tool, new(5, 2)), "smaller than the cutter");
        Assert.Throws<ArgumentOutOfRangeException>(() => Pocket.Create([Rectangle(60, 40)], Tool, new(5, 2, StepOver: 0.6)));
        Assert.Throws<ArgumentException>(() => Pocket.Create([Rectangle(60, 40)], Tool, new(31, 5)), "deeper than the stick-out");
        Assert.Throws<ArgumentException>(() => Pocket.Create([Rectangle(60, 40)], Tool, new(5, 2, FloorStock: 5)));
    }

    static double SignedArea(IReadOnlyList<Point3d> points)
    {
        double area = 0;

        for (int i = 0; i < points.Count; i++)
        {
            var a = points[i];
            var b = points[(i + 1) % points.Count];
            area += a.X * b.Y - b.X * a.Y;
        }

        return area / 2;
    }
}
