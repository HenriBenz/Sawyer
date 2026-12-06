using NUnit.Framework;
using Rhino.Geometry;
using Rhino.Testing.Fixtures;

namespace Sawyer.Tests;

[TestFixture]
public sealed class ToolRollTests : RhinoTestFixture
{
    static readonly MillTool Tool = new("6 mm flat", ToolShape.Flat, 6, 22, 30, feed: 1200, plungeFeed: 300);

    /// <summary>
    /// A stand-in robot: A6 follows the plane's X direction (like a real wrist when the tool axis is fixed),
    /// A5 is either constant or follows a function of A6, and A6 has a narrow range.
    /// </summary>
    static IRobotKinematics FakeKinematics(Func<double, double>? wrist = null, Func<Plane, bool>? reachable = null) =>
        new DelegateKinematics(
            [new(-170, 170), new(-190, 45), new(-120, 156), new(-185, 185), new(-120, 120), new(-100, 100)],
            wristJoint: 4,
            (plane, _) =>
            {
                if (reachable is not null && !reachable(plane))
                    return new(null, 0, "Out of reach.");

                double a6 = Math.Atan2(plane.XAxis.Y, plane.XAxis.X) * 180 / Math.PI;
                double a5 = wrist?.Invoke(a6) ?? 30;
                return new([0, -90, 90, 0, a5, a6], 0);
            });

    /// <summary>Cut moves along a line whose incoming X axes turn 10° per move, two full turns in total.</summary>
    static MillToolpath TwistingPath(int count = 73)
    {
        var moves = new List<MillMove>();

        for (int i = 0; i < count; i++)
        {
            double angle = i * 10 * Math.PI / 180;
            var plane = ToolFrame.Create(new Point3d(i, 0, 0), -Vector3d.ZAxis, new Vector3d(Math.Cos(angle), Math.Sin(angle), 0));
            moves.Add(new(plane, i == 0 ? MoveKind.Plunge : MoveKind.Cut, i == 0 ? Tool.PlungeFeed : Tool.Feed));
        }

        return new("twist", Tool, moves);
    }

    [Test]
    public void KeepsTheWristInRangeOnATwistingPath()
    {
        var result = ToolRoll.Optimize(TwistingPath(), FakeKinematics(), new());

        Assert.That(result.UnreachableCount, Is.Zero);
        Assert.That(result.Joints.All(q => q![5] >= -100 && q[5] <= 100));
        Assert.That(result.MaxFeedJointStep, Is.LessThanOrEqualTo(10 + 1e-9), "the wrist should counter-rotate instead of jumping");
        Assert.That(result.Issues, Is.Empty, string.Join("\n", result.Issues));
    }

    [Test]
    public void WithoutFreedomTheSamePathFails()
    {
        // Rotation fixed at 0: A6 has to follow the 720° twist and leaves its ±100° range.
        var settings = new RotationSettings(MinRotation: 0, MaxRotation: 0);
        var result = ToolRoll.Optimize(TwistingPath(), FakeKinematics(), settings);

        Assert.That(result.UnreachableCount, Is.GreaterThan(0));
    }

    [Test]
    public void RotatedPlanesKeepPositionAndToolAxis()
    {
        var path = TwistingPath(10);
        var result = ToolRoll.Optimize(path, FakeKinematics(), new());

        for (int i = 0; i < path.Count; i++)
        {
            var before = path.Moves[i];
            var after = result.Toolpath.Moves[i];

            Assert.That(after.Tip.DistanceTo(before.Tip), Is.LessThan(1e-9));
            Assert.That((after.ToolAxis - before.ToolAxis).Length, Is.LessThan(1e-9));
            Assert.That(after.Kind, Is.EqualTo(before.Kind));
            Assert.That(after.Feed, Is.EqualTo(before.Feed));
        }
    }

    [Test]
    public void AvoidsTheWristSingularity()
    {
        // A5 crosses zero for some rotations; the optimizer should stay away from those.
        var kinematics = FakeKinematics(wrist: a6 => 60 * Math.Sin(a6 * Math.PI / 180));
        var result = ToolRoll.Optimize(TwistingPath(), kinematics, new());

        Assert.That(result.MinWristAngle, Is.GreaterThanOrEqualTo(10 - 1e-9));
        Assert.That(result.Issues, Is.Empty, string.Join("\n", result.Issues));
    }

    [Test]
    public void ReportsUnreachableMovesAndContinues()
    {
        var kinematics = FakeKinematics(reachable: p => Math.Abs(p.OriginX - 20) > 0.5);
        var result = ToolRoll.Optimize(TwistingPath(), kinematics, new());

        Assert.That(result.UnreachableCount, Is.EqualTo(1));
        Assert.That(result.Joints[20], Is.Null);
        Assert.That(result.Issues.Any(i => i.Move == 20 && i.Message.StartsWith("Unreachable")));
        Assert.That(result.Joints[21], Is.Not.Null);
    }

    [Test]
    public void UnwrapPicksTheClosestWindingInRange()
    {
        Interval[] ranges = [new(-350, 350)];

        Assert.That(ToolRoll.Unwrap([170], [340], ranges)![0], Is.EqualTo(170));
        Assert.That(ToolRoll.Unwrap([170], [-200], ranges)![0], Is.EqualTo(-190));
        Assert.That(ToolRoll.Unwrap([10], null, [new(100, 200)]), Is.Null);
    }

    [Test]
    public void CandidatesCoverTheCircleOnce()
    {
        Assert.That(ToolRoll.Candidates(new()).Length, Is.EqualTo(36));
        Assert.That(ToolRoll.Candidates(new(MinRotation: -90, MaxRotation: 90)), Has.Length.EqualTo(19));
        Assert.Throws<ArgumentOutOfRangeException>(() => ToolRoll.Candidates(new(StepDegrees: 0)));
    }
}
