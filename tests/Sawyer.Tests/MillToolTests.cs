using NUnit.Framework;

namespace Sawyer.Tests;

[TestFixture]
public sealed class MillToolTests
{
    [Test]
    public void ChipLoadAndFeedAreTheSameRelation()
    {
        // The validation bit: 12 mm, 2 flutes, router at full speed, 240 mm/min (the clean 20 % run).
        var tool = new MillTool("12 mm", ToolShape.Flat, 12, 25, 35, feed: 240, plungeFeed: 100, rpm: 34000, flutes: 2);
        Assert.That(tool.ChipLoad, Is.EqualTo(240.0 / 68000).Within(1e-12));
        Assert.That(MillTool.FeedFor(34000, 2, tool.ChipLoad), Is.EqualTo(240).Within(1e-9));
        Assert.That(MillTool.FeedFor(18000, 2, 0.1), Is.EqualTo(3600).Within(1e-9));
    }

    [Test]
    public void ChipLoadNeedsASpindleSpeed()
    {
        var tool = new MillTool("6 mm", ToolShape.Flat, 6, 20, 25, feed: 1000, plungeFeed: 300);
        Assert.That(double.IsNaN(tool.ChipLoad));
        Assert.Throws<ArgumentOutOfRangeException>(() => MillTool.FeedFor(0, 2, 0.1));
        Assert.Throws<ArgumentOutOfRangeException>(() => new MillTool("x", ToolShape.Flat, 6, 20, 25, 1000, 300, flutes: 0));
    }
}
