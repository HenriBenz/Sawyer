using NUnit.Framework;
using Rhino.Geometry;
using Rhino.Testing.Fixtures;

namespace Sawyer.Tests;

[TestFixture]
public sealed class QuickFixTests : RhinoTestFixture
{
    static MillTool Bit(double feed, string name = "6 mm") =>
        new(name, ToolShape.Flat, 6, 22, 30, feed: feed, plungeFeed: 300);

    static Curve Square(double half) =>
        new Polyline([new(-half, -half, 0), new(half, -half, 0), new(half, half, 0), new(-half, half, 0), new(-half, -half, 0)]).ToNurbsCurve();

    [Test]
    public void JoinAcceptsTheSameCutterWithDifferentFeeds()
    {
        var rough = Profile.Create([Square(50)], Bit(1200, "rough"), new(ProfileSide.Outside, Depth: 4, StepDown: 4));
        var finish = Profile.Create([Square(50)], Bit(400, "finish"), new(ProfileSide.Outside, Depth: 4, StepDown: 4));
        var joined = MillToolpath.Join([rough, finish]);

        Assert.That(joined.Count, Is.EqualTo(rough.Count + finish.Count));
        var feeds = joined.Moves.Where(m => m.Kind == MoveKind.Cut).Select(m => m.Feed).Distinct().OrderBy(f => f).ToArray();
        Assert.That(feeds, Is.EqualTo(new[] { 400.0, 1200.0 }));
    }

    [Test]
    public void JoinStillRejectsADifferentCutter()
    {
        var a = Profile.Create([Square(50)], Bit(1200), new(ProfileSide.Outside, Depth: 4, StepDown: 4));
        var other = new MillTool("8 mm", ToolShape.Flat, 8, 22, 30, feed: 1200, plungeFeed: 300);
        var b = Profile.Create([Square(50)], other, new(ProfileSide.Outside, Depth: 4, StepDown: 4));
        Assert.Throws<ArgumentException>(() => MillToolpath.Join([a, b]));
    }

    [Test]
    public void OutsideOnAnOpenCurveCutsOnTheCurve()
    {
        var open = new Polyline([new(0, 0, 0), new(40, 0, 0), new(80, 10, 0)]).ToNurbsCurve();
        var path = Profile.Create([open], Bit(1200), new(ProfileSide.Outside, Depth: 3, StepDown: 3));
        var cuts = path.Moves.Where(m => m.Kind == MoveKind.Cut).ToArray();

        Assert.That(cuts, Is.Not.Empty);
        Assert.That(cuts.Min(m => Math.Abs(m.Tip.Y)), Is.LessThan(1e-6));
        Assert.That(Profile.CountOpenOnCurve([open, Square(10)], ProfileSide.Outside), Is.EqualTo(1));
        Assert.That(Profile.CountOpenOnCurve([open], ProfileSide.Left), Is.EqualTo(0));
    }

    [Test]
    public void ErrorTextDropsDotNetSuffixes()
    {
        var a = new ArgumentException("No curves.", "curves");
        var b = new ArgumentOutOfRangeException("settings", 5.0, "Depth must be positive.");
        Assert.That(a.Message, Does.Contain("(Parameter"));
        Assert.That(ErrorText.Clean(a), Is.EqualTo("No curves."));
        Assert.That(ErrorText.Clean(b), Is.EqualTo("Depth must be positive."));
    }
}
