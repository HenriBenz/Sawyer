using NUnit.Framework;
using Rhino.Geometry;
using Rhino.Testing.Fixtures;

namespace Sawyer.Tests;

[TestFixture]
public sealed class ToolFrameTests : RhinoTestFixture
{
    [Test]
    public void DownPlanePointsTheToolDownWithWorldX()
    {
        var plane = ToolFrame.Down(new Point3d(1, 2, 3));

        Assert.That((plane.ZAxis + Vector3d.ZAxis).Length, Is.LessThan(1e-12));
        Assert.That((plane.XAxis - Vector3d.XAxis).Length, Is.LessThan(1e-12));
        Assert.That(plane.Origin, Is.EqualTo(new Point3d(1, 2, 3)));
    }

    [Test]
    public void FallsBackWhenTheHintIsParallel()
    {
        var plane = ToolFrame.Create(Point3d.Origin, Vector3d.XAxis, Vector3d.XAxis);

        Assert.That(plane.IsValid);
        Assert.That(Math.Abs(plane.XAxis * Vector3d.XAxis), Is.LessThan(1e-12));
    }

    [Test]
    public void RotationAboutToolAxisKeepsAxisAndTurnsX()
    {
        var plane = ToolFrame.Down(Point3d.Origin);
        var rotated = ToolFrame.RotateAboutToolAxis(plane, Math.PI / 2);

        Assert.That((rotated.ZAxis - plane.ZAxis).Length, Is.LessThan(1e-12));
        Assert.That((rotated.XAxis - plane.YAxis).Length, Is.LessThan(1e-12));
        Assert.That(ToolFrame.SignedAngle(plane.XAxis, rotated.XAxis, plane.ZAxis), Is.EqualTo(Math.PI / 2).Within(1e-12));
    }

    [Test]
    public void FlipReversesTheToolAxisOnly()
    {
        var plane = Plane.WorldXY;
        var flipped = ToolFrame.FlipToolAxis(plane);

        Assert.That((flipped.ZAxis + plane.ZAxis).Length, Is.LessThan(1e-12));
        Assert.That((flipped.XAxis - plane.XAxis).Length, Is.LessThan(1e-12));
    }
}
