using NUnit.Framework;
using Rhino.Geometry;
using Rhino.Testing.Fixtures;

namespace Sawyer.Tests;

[TestFixture]
public sealed class OperationTests : RhinoTestFixture
{
    static readonly MillTool Tool = new("6 mm flat", ToolShape.Flat, 6, 22, 30, feed: 1200, plungeFeed: 300);
    const double Tol = 0.05;

    static Curve Square(double half, double z = 0) =>
        new Polyline([new(-half, -half, z), new(half, -half, z), new(half, half, z), new(-half, half, z), new(-half, -half, z)]).ToNurbsCurve();

    [Test]
    public void LevelsStepDownToFullDepth()
    {
        Assert.That(Profile.Levels(0, 10, 4), Is.EqualTo(new[] { -4.0, -8.0, -10.0 }).Within(1e-9));
        Assert.That(Profile.Levels(5, 6, 3), Is.EqualTo(new[] { 2.0, -1.0 }).Within(1e-9));
    }

    [Test]
    public void OutsideProfileIsOffsetByTheRadiusAndCutsAllLevels()
    {
        var path = Profile.Create([Square(50)], Tool, new(ProfileSide.Outside, Depth: 10, StepDown: 4));
        var cuts = path.Moves.Where(m => m.Kind == MoveKind.Cut).ToArray();

        Assert.That(cuts, Is.Not.Empty);
        Assert.That(cuts.Select(m => m.Tip.Z).Distinct().OrderBy(z => z), Is.EqualTo(new[] { -10.0, -8.0, -4.0 }).Within(1e-9));

        foreach (var m in cuts)
        {
            // Distance from the tool center to the 100 x 100 square must be the tool radius (rounded corners included).
            double dx = Math.Max(Math.Abs(m.Tip.X) - 50, 0), dy = Math.Max(Math.Abs(m.Tip.Y) - 50, 0);
            Assert.That(Math.Sqrt(dx * dx + dy * dy), Is.EqualTo(3).Within(Tol), "tool center must stay a radius outside the part");
            Assert.That(m.ToolAxis.Z, Is.EqualTo(-1).Within(1e-9), "vertical milling points the tool down");
            Assert.That(m.Feed, Is.EqualTo(Tool.Feed));
        }

        Assert.That(path.Moves[0].Kind, Is.EqualTo(MoveKind.Rapid));
        Assert.That(path.Moves[0].Tip.Z, Is.EqualTo(20).Within(1e-9));
        Assert.That(path.Moves[^1].Kind, Is.EqualTo(MoveKind.Retract));
        Assert.That(path.Moves[^1].Tip.Z, Is.EqualTo(20).Within(1e-9));
    }

    [TestCase(false, true)]   // conventional outside runs counter-clockwise
    [TestCase(true, false)]   // climb outside runs clockwise
    public void OutsideDirectionFollowsClimbSetting(bool climb, bool expectCounterClockwise)
    {
        var path = Profile.Create([Square(50)], Tool, new(ProfileSide.Outside, Depth: 3, StepDown: 3, Climb: climb));
        Assert.That(SignedArea(FirstLevel(path)) > 0, Is.EqualTo(expectCounterClockwise));
    }

    [TestCase(false, false)]  // conventional inside runs clockwise
    [TestCase(true, true)]    // climb inside runs counter-clockwise
    public void InsideDirectionFollowsClimbSetting(bool climb, bool expectCounterClockwise)
    {
        var path = Profile.Create([Square(50)], Tool, new(ProfileSide.Inside, Depth: 3, StepDown: 3, Climb: climb));
        var level = FirstLevel(path);

        Assert.That(level.Max(p => Math.Max(Math.Abs(p.X), Math.Abs(p.Y))), Is.LessThanOrEqualTo(47 + Tol));
        Assert.That(SignedArea(level) > 0, Is.EqualTo(expectCounterClockwise));
    }

    [Test]
    public void OpenCurveLeftConventionalRunsBackwards()
    {
        var line = new LineCurve(new Point3d(0, 0, 0), new Point3d(100, 0, 0));
        var path = Profile.Create([line], Tool, new(ProfileSide.Left, Depth: 2, StepDown: 2));
        var cuts = path.Moves.Where(m => m.IsFeedMove).ToArray();

        Assert.That(cuts.All(m => Math.Abs(m.Tip.Y - 3) < Tol), "tool on the left of +X is at +Y");
        Assert.That(cuts[0].Tip.X, Is.EqualTo(100).Within(Tol), "conventional with the tool on the left travels against the curve");
        Assert.That(cuts[^1].Tip.X, Is.EqualTo(0).Within(Tol));
    }

    [Test]
    public void OpenCurveMultiplePassesRetractBetweenPasses()
    {
        var line = new LineCurve(new Point3d(0, 0, 0), new Point3d(50, 0, 0));
        var path = Profile.Create([line], Tool, new(ProfileSide.On, Depth: 6, StepDown: 3));

        Assert.That(path.Moves.Count(m => m.Kind == MoveKind.Plunge), Is.EqualTo(2));
        Assert.That(path.Moves.Count(m => m.Kind == MoveKind.Retract), Is.EqualTo(2));
    }

    [Test]
    public void SegmentsAreNoLongerThanMaxSegment()
    {
        var path = Profile.Create([Square(50)], Tool, new(ProfileSide.On, Depth: 1, StepDown: 1, MaxSegment: 7));

        for (int i = 1; i < path.Count; i++)
        {
            if (path.Moves[i].Kind == MoveKind.Cut)
                Assert.That(path.Moves[i - 1].Tip.DistanceTo(path.Moves[i].Tip), Is.LessThanOrEqualTo(7 + 1e-9));
        }
    }

    [Test]
    public void ProfileRejectsTiltedCurvesAndTooDeepCuts()
    {
        var tilted = new LineCurve(new Point3d(0, 0, 0), new Point3d(10, 0, 5));
        Assert.Throws<ArgumentException>(() => Profile.Create([tilted], Tool, new(ProfileSide.On, 1, 1)));
        Assert.Throws<ArgumentException>(() => Profile.Create([Square(20)], Tool, new(ProfileSide.Outside, Depth: 31, StepDown: 5)));
        Assert.Throws<ArgumentException>(() => Profile.Create([Square(20)], Tool, new(ProfileSide.Left, 1, 1)));
    }

    [Test]
    public void DrillPecksAlongTheEntryNormal()
    {
        var tilted = new Plane(new Point3d(10, 0, 0), new Vector3d(1, 0, 1));
        var path = Drill.Create([Plane.WorldXY, tilted], Tool, new(Depth: 10, Peck: 4));

        Assert.That(path.Moves.Count(m => m.Kind == MoveKind.Plunge), Is.EqualTo(6), "3 pecks per hole");

        var plunges = path.Moves.Where(m => m.Kind == MoveKind.Plunge).ToArray();
        Assert.That(plunges[2].Tip.Z, Is.EqualTo(-10).Within(1e-9));

        var axis = tilted.ZAxis;
        axis.Unitize();
        Assert.That((plunges[5].ToolAxis + axis).Length, Is.LessThan(1e-9), "tool points against the surface normal");
        Assert.That(plunges[5].Tip.DistanceTo(tilted.Origin - axis * 10), Is.LessThan(1e-9));
        Assert.That(path.Moves[^1].Kind, Is.EqualTo(MoveKind.Retract));
    }

    [Test]
    public void ImportFlipsAxisAndLinksLargeGaps()
    {
        Plane[] planes =
        [
            new(new Point3d(0, 0, 0), Vector3d.ZAxis),
            new(new Point3d(5, 0, 0), Vector3d.ZAxis),
            new(new Point3d(100, 0, 0), Vector3d.ZAxis),
        ];

        var path = ImportPlanes.Create(planes, Tool, new(FlipToolAxis: true, ApproachDistance: 10, LinkDistance: 50, Feed: 800));

        Assert.That(path.Moves.All(m => m.ToolAxis.Z < -0.999), "flipped to point down");
        Assert.That(path.Moves.Select(m => m.Kind), Is.EqualTo(new[]
        {
            MoveKind.Rapid, MoveKind.Plunge, MoveKind.Cut, MoveKind.Retract, MoveKind.Rapid, MoveKind.Plunge, MoveKind.Retract
        }));
        Assert.That(path.Moves[2].Feed, Is.EqualTo(800));
        Assert.That(path.Moves[0].Tip.Z, Is.EqualTo(10).Within(1e-9), "approach from above, against the tool axis");
    }

    [Test]
    public void JoinRejectsDifferentTools()
    {
        var a = Drill.Create([Plane.WorldXY], Tool, new(5));
        var sameTool = Drill.Create([Plane.WorldXY], new("6 mm flat", ToolShape.Flat, 6, 22, 30, 1200, 300), new(5));
        var other = Drill.Create([Plane.WorldXY], new("3 mm", ToolShape.Flat, 3, 10, 20, 900, 200), new(5));

        Assert.That(MillToolpath.Join([a, sameTool]).Count, Is.EqualTo(a.Count * 2));
        Assert.Throws<ArgumentException>(() => MillToolpath.Join([a, other]));
    }

    static Point3d[] FirstLevel(MillToolpath path)
    {
        double z = path.Moves.First(m => m.Kind == MoveKind.Cut).Tip.Z;
        return [.. path.Moves.Where(m => m.IsFeedMove && Math.Abs(m.Tip.Z - z) < 1e-9).Select(m => m.Tip)];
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
