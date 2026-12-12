using NUnit.Framework;
using Rhino.Geometry;
using Rhino.Testing.Fixtures;

namespace Sawyer.Tests;

[TestFixture]
public sealed class WallAngleTests : RhinoTestFixture
{
    static readonly MillTool Tool = new("6 mm flat", ToolShape.Flat, 6, 22, 30, feed: 1200, plungeFeed: 300);
    const double R = 3;

    static Curve Square(double half) =>
        new Polyline([new(-half, -half, 0), new(half, -half, 0), new(half, half, 0), new(-half, half, 0), new(-half, -half, 0)]).ToNurbsCurve();

    /// <summary>Feed moves on the +X side of a 100 mm square, away from the corners.</summary>
    static MillMove[] RightSide(MillToolpath path) =>
        [.. path.Moves.Where(m => m.IsFeedMove && m.Tip.X > 40 && Math.Abs(m.Tip.Y) < 30)];

    [TestCase(15.0)]
    [TestCase(-10.0)]
    public void ToolLiesOnTheSlopedWallWithItsTopEdgeOnTheCurve(double degrees)
    {
        double a = degrees * Math.PI / 180;
        var path = Profile.Create([Square(50)], Tool, new(ProfileSide.Inside, Depth: 12, StepDown: 4, WallAngle: degrees));
        var side = RightSide(path);

        Assert.That(side, Is.Not.Empty);
        Assert.That(path.Moves.Where(m => m.IsFeedMove).All(m => Math.Abs(Vector3d.VectorAngle(m.ToolAxis, -Vector3d.ZAxis) - Math.Abs(a)) < 1e-6),
            "every cut is tilted by the wall angle");

        var depths = new HashSet<double>();

        foreach (var m in side)
        {
            // Inside a hole the material is at +X here: the tool leans toward it for a positive angle.
            Assert.That(m.ToolAxis.X, Is.EqualTo(Math.Sin(a)).Within(1e-9));
            Assert.That(m.ToolAxis.Y, Is.EqualTo(0).Within(1e-9));

            double depth = -m.Tip.Z - R * Math.Sin(a);
            depths.Add(Math.Round(depth, 6));
            Assert.That(m.Tip.X, Is.EqualTo(50 - R * Math.Cos(a) + depth * Math.Tan(a)).Within(1e-6));

            // The cutter's side towards the wall, followed up along the axis, meets the top at the curve.
            var contact = m.Tip + new Vector3d(R * Math.Cos(a), 0, R * Math.Sin(a));
            var up = -m.ToolAxis;
            var top = contact + up * (-contact.Z / up.Z);
            Assert.That(top.X, Is.EqualTo(50).Within(1e-6));
        }

        Assert.That(depths, Is.EquivalentTo(new[] { 4.0, 8.0, 12.0 }));
    }

    [Test]
    public void PositiveAngleUndercutsAndNegativeAngleDrafts()
    {
        var under = RightSide(Profile.Create([Square(50)], Tool, new(ProfileSide.Inside, 12, 4, WallAngle: 15)));
        var draft = RightSide(Profile.Create([Square(50)], Tool, new(ProfileSide.Inside, 12, 4, WallAngle: -15)));

        Assert.That(under.MinBy(m => m.Tip.Z).Tip.X, Is.GreaterThan(under.MaxBy(m => m.Tip.Z).Tip.X), "wider at the bottom");
        Assert.That(draft.MinBy(m => m.Tip.Z).Tip.X, Is.LessThan(draft.MaxBy(m => m.Tip.Z).Tip.X), "narrower at the bottom");
    }

    [Test]
    public void TiltedOutsideProfileLeansIntoThePart()
    {
        var path = Profile.Create([Square(50)], Tool, new(ProfileSide.Outside, Depth: 6, StepDown: 6, WallAngle: 20));
        var side = path.Moves.Where(m => m.IsFeedMove && m.Tip.X > 40 && Math.Abs(m.Tip.Y) < 30).ToArray();

        Assert.That(side, Is.Not.Empty);
        Assert.That(side.All(m => m.ToolAxis.X < -0.3), "the part is at -X of this wall: the tool tip leans toward it");
    }

    [Test]
    public void ApproachAndRetractFollowTheTiltedAxis()
    {
        var path = Profile.Create([Square(50)], Tool, new(ProfileSide.Inside, Depth: 6, StepDown: 6, WallAngle: 15));
        var moves = path.Moves;
        var approach = moves.First(m => m.Kind == MoveKind.Approach);
        var plunge = moves.First(m => m.Kind == MoveKind.Plunge);

        var along = plunge.Tip - approach.Tip;
        along.Unitize();
        Assert.That((along - plunge.ToolAxis).Length, Is.LessThan(1e-9), "the plunge runs along the tool axis");
        Assert.That(approach.Tip.Z, Is.EqualTo(2).Within(1e-9));
        Assert.That(moves[^1].Tip.Z, Is.EqualTo(20).Within(1e-9));
    }

    [Test]
    public void WallAngleIsValidated()
    {
        Assert.Throws<ArgumentException>(() => Profile.Create([Square(50)], Tool, new(ProfileSide.On, 6, 3, WallAngle: 10)), "no wall on the curve");
        Assert.Throws<ArgumentOutOfRangeException>(() => Profile.Create([Square(50)], Tool, new(ProfileSide.Inside, 6, 3, WallAngle: 50)));
        Assert.Throws<ArgumentException>(() => Profile.Create([Square(50)], Tool, new(ProfileSide.Inside, 28, 7, WallAngle: 30)), "reaches past the stick-out");
    }
}
