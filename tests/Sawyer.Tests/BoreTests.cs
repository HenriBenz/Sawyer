using NUnit.Framework;
using Rhino.Geometry;
using Rhino.Testing.Fixtures;

namespace Sawyer.Tests;

[TestFixture]
public sealed class BoreTests : RhinoTestFixture
{
    // 12 mm cutter, 8 mm shank, ~35 mm out of the collet: the validation setup's router bit.
    static readonly MillTool Tool = new("12 mm flat", ToolShape.Flat, 12, 30, 35, feed: 1200, plungeFeed: 300);

    static IEnumerable<MillMove> Feed(MillToolpath path) => path.Moves.Where(m => m.Kind == MoveKind.Cut);

    [Test]
    public void HelixStaysOnTheOrbitAndReachesDepth()
    {
        var hole = new Plane(new Point3d(400, -400, 0), Vector3d.ZAxis);
        var path = Bore.Create([hole], Tool, new(Diameter: 20, Depth: 31, Pitch: 2, Heights: new(20, 2)));
        var cuts = Feed(path).ToArray();

        // All cuts but the last one (to the centre) are on the 4 mm orbit, so the cutter edge is at the 10 mm hole radius.
        foreach (var m in cuts[..^1])
        {
            double r = new Vector2d(m.Tip.X - 400, m.Tip.Y + 400).Length;
            Assert.That(r, Is.EqualTo(4).Within(1e-9));
            Assert.That(m.ToolAxis.Z, Is.EqualTo(-1).Within(1e-9));
        }

        Assert.That(cuts.Min(m => m.Tip.Z), Is.EqualTo(-31).Within(1e-9));
        Assert.That(cuts[^1].Tip.DistanceTo(new Point3d(400, -400, -31)), Is.LessThan(1e-9), "ends in the centre at depth");

        // Depth per turn never exceeds the pitch: 33 mm drop (2 clearance + 31) in 17 turns.
        int perTurn = Bore.SegmentsPerTurn(4, 0.01);
        for (int i = perTurn; i < cuts.Length - 1; i++)
            Assert.That(cuts[i - perTurn].Tip.Z - cuts[i].Tip.Z, Is.LessThanOrEqualTo(2 + 1e-9));

        Assert.That(path.Moves[0].Kind, Is.EqualTo(MoveKind.Rapid));
        Assert.That(path.Moves[0].Tip.Z, Is.EqualTo(20).Within(1e-9));
        Assert.That(path.Moves[^1].Kind, Is.EqualTo(MoveKind.Retract));
        Assert.That(path.Moves[^1].Tip.DistanceTo(new Point3d(400, -400, 20)), Is.LessThan(1e-9), "retracts along the hole axis");
    }

    [Test]
    public void SegmentsMeetTheTolerance()
    {
        foreach (double tolerance in new[] { 0.001, 0.01, 0.05 })
        {
            int n = Bore.SegmentsPerTurn(4, tolerance);
            double sagitta = 4 * (1 - Math.Cos(Math.PI / n));
            Assert.That(sagitta, Is.LessThanOrEqualTo(tolerance + 1e-12).Or.EqualTo(4 * (1 - Math.Cos(Math.PI / 180))).Within(1e-12));
        }

        Assert.That(Bore.SegmentsPerTurn(4, 10), Is.EqualTo(12), "never fewer than 12 segments");
    }

    [Test]
    public void ConventionalTurnsClockwiseAndClimbCounterClockwiseSeenFromAbove()
    {
        static double Turning(BoreSettings settings)
        {
            var cuts = Feed(Bore.Create([Plane.WorldXY], Tool, settings)).ToArray();
            var a = (Vector3d)cuts[0].Tip;
            var b = (Vector3d)cuts[1].Tip;
            return Vector3d.CrossProduct(new(a.X, a.Y, 0), new(b.X, b.Y, 0)).Z;
        }

        Assert.That(Turning(new(20, 10)), Is.LessThan(0), "conventional is clockwise");
        Assert.That(Turning(new(20, 10, Climb: true)), Is.GreaterThan(0), "climb is counter-clockwise");
    }

    [Test]
    public void HolesFollowTheirNormal()
    {
        // A hole drilled into a wall facing +X: the tool points along -X.
        var wall = new Plane(new Point3d(0, 0, 50), Vector3d.YAxis, Vector3d.ZAxis);
        Assert.That(wall.ZAxis.X, Is.EqualTo(1).Within(1e-9));

        var path = Bore.Create([wall], Tool, new(20, 15));
        Assert.That(Feed(path).All(m => m.ToolAxis.X < -1 + 1e-9));
        Assert.That(Feed(path).Min(m => m.Tip.X), Is.EqualTo(-15).Within(1e-9));
    }

    [Test]
    public void RejectsHolesTheCutterCannotMake()
    {
        Assert.Throws<ArgumentException>(() => Bore.Create([Plane.WorldXY], Tool, new(12, 10)), "hole the size of the cutter");
        Assert.Throws<ArgumentOutOfRangeException>(() => Bore.Create([Plane.WorldXY], Tool, new(35, 10, StepOver: 0.8)), "step over above 0.5");
        Assert.Throws<ArgumentException>(() => Bore.Create([Plane.WorldXY], Tool, new(20, 40)), "deeper than the stick-out");
        Assert.Throws<ArgumentException>(() => Bore.Create([], Tool, new(20, 10)));
        Assert.Throws<ArgumentException>(() => Bore.Create([Plane.WorldXY], Tool, new(20, 10, FinishAllowance: 4)), "allowance leaves no room for roughing");
    }

    [Test]
    public void FinishAllowanceRoughsUndersizeThenFinishesInClimb()
    {
        var hole = new Plane(new Point3d(100, 50, 0), Vector3d.ZAxis);
        var path = Bore.Create([hole], Tool, new(Diameter: 20, Depth: 10, Pitch: 2, Heights: new(20, 2), FinishAllowance: 0.5, FinishFeed: 300));
        var moves = path.Moves.ToList();

        // The tool lifts to the clearance height between the two helices, then retracts to the safe height at the end.
        int lift = moves.FindIndex(m => m.Kind == MoveKind.Retract);
        Assert.That(lift, Is.GreaterThan(0).And.LessThan(moves.Count - 1));
        Assert.That(moves[lift].Tip.DistanceTo(new Point3d(100, 50, 2)), Is.LessThan(1e-9));
        Assert.That(moves[^1].Kind, Is.EqualTo(MoveKind.Retract));

        var rough = moves.Take(lift).Where(m => m.Kind == MoveKind.Cut).ToArray();
        var finish = moves.Skip(lift).Where(m => m.Kind == MoveKind.Cut).ToArray();

        double Radius(MillMove m) => new Vector2d(m.Tip.X - 100, m.Tip.Y - 50).Length;
        foreach (var m in rough[..^1]) Assert.That(Radius(m), Is.EqualTo(3.5).Within(1e-9), "roughs 0.5 mm undersize");
        foreach (var m in finish[..^1]) Assert.That(Radius(m), Is.EqualTo(4).Within(1e-9), "finishes at full size");
        Assert.That(rough.Min(m => m.Tip.Z), Is.EqualTo(-10).Within(1e-9));
        Assert.That(finish.Min(m => m.Tip.Z), Is.EqualTo(-10).Within(1e-9));

        // Turning direction seen from above: positive = counter-clockwise (climb for a clockwise spindle).
        static double Turning(MillMove[] cuts, double cx, double cy)
        {
            double sum = 0;
            for (int i = 1; i < cuts.Length - 1; i++)
                sum += (cuts[i - 1].Tip.X - cx) * (cuts[i].Tip.Y - cy) - (cuts[i].Tip.X - cx) * (cuts[i - 1].Tip.Y - cy);
            return sum;
        }

        Assert.That(rough.All(m => m.Feed == 1200), "roughs at the tool's feed");
        Assert.That(finish.All(m => m.Feed == 300), "finishes at the finish feed");
        Assert.That(Turning(rough, 100, 50), Is.LessThan(0), "roughing is conventional by default");
        Assert.That(Turning(finish, 100, 50), Is.GreaterThan(0), "finishing is climb by default");
    }

    [Test]
    public void LargeHolesAreRoughedFromTheCentreOutwards()
    {
        // A 35 mm hinge cup, 13 mm deep, with the 12 mm cutter: three roughing helices, then the finish.
        var cup = new Plane(new Point3d(300, -100, 25), Vector3d.ZAxis);
        var path = Bore.Create([cup], Tool, new(Diameter: 35, Depth: 13, Pitch: 2, Heights: new(20, 2), FinishAllowance: 0.3, StepOver: 0.4));
        var moves = path.Moves.ToList();

        // Every helix starts at the clearance height above the centre's level; split the cuts at the lifts between them.
        var helices = new List<List<MillMove>> { new() };
        foreach (var m in moves.Skip(1))
        {
            if (m.Kind == MoveKind.Retract) helices.Add([]);
            else if (m.Kind == MoveKind.Cut) helices[^1].Add(m);
        }
        helices.RemoveAll(h => h.Count == 0);

        double Radius(MillMove m) => new Vector2d(m.Tip.X - 300, m.Tip.Y + 100).Length;
        var radii = helices.Select(h => Radius(h[0])).ToList();

        Assert.That(radii, Has.Count.EqualTo(4), "three roughing helices and one finish");
        Assert.That(radii[0], Is.LessThanOrEqualTo(Tool.Radius), "the first helix leaves no core");
        Assert.That(radii, Is.Ordered.Ascending, "from the centre outwards");
        for (int i = 1; i < 3; i++)
            Assert.That(radii[i] - radii[i - 1], Is.LessThanOrEqualTo(0.4 * Tool.Diameter + 1e-9));
        Assert.That(radii[2], Is.EqualTo(11.2).Within(1e-9), "roughs 0.3 mm undersize");
        Assert.That(radii[3], Is.EqualTo(11.5).Within(1e-9), "finishes at 35 mm");

        foreach (var helix in helices)
        {
            Assert.That(helix.Min(m => m.Tip.Z), Is.EqualTo(12).Within(1e-9), "every helix goes to the full depth");
            Assert.That(helix.Max(m => Radius(m)) + Tool.Radius, Is.LessThanOrEqualTo(17.5 + 1e-9), "never cuts outside the hole");
        }

        // Small holes keep the single helix.
        Assert.That(Bore.RoughingOrbits(4, 6, 4.8), Is.EqualTo(new[] { 4.0 }));
    }
}
