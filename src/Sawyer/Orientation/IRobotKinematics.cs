using Rhino.Geometry;

namespace Sawyer;

/// <summary>
/// Inverse kinematics of a robot holding the milling tool. Sawyer's core doesn't depend on a robot library;
/// the Grasshopper plug-in implements this with Robots.
/// </summary>
public interface IRobotKinematics
{
    /// <summary>Joint ranges in degrees, in the controller's convention, increasing.</summary>
    IReadOnlyList<Interval> JointRanges { get; }

    /// <summary>
    /// Index of the joint that passes through zero at the wrist singularity (A5 = index 4 on six-axis arms
    /// with a spherical wrist), or -1 if there is none.
    /// </summary>
    int WristJoint { get; }

    /// <summary>
    /// Solves the joint angles for a tool plane (see <see cref="MillMove"/> for the plane convention).
    /// Joints in degrees, controller convention. The result must not depend on earlier calls, and calls may come
    /// from several threads at once (see <see cref="RotationSettings.Parallel"/>).
    /// </summary>
    /// <param name="configuration">Robot configuration to stay in, or null to let the solver pick one.</param>
    IkResult Solve(Plane toolPlane, int? configuration);
}

/// <param name="Joints">Joint angles in degrees, or null when the plane can't be reached.</param>
/// <param name="Configuration">The configuration of the solution (e.g. Robots' shoulder/elbow/wrist flags).</param>
/// <param name="Error">Why the plane can't be reached, when <paramref name="Joints"/> is null.</param>
public readonly record struct IkResult(double[]? Joints, int Configuration, string? Error = null)
{
    public bool IsValid => Joints is not null && Error is null;
}

/// <summary>Kinematics from a function, for scripts and tests.</summary>
public sealed class DelegateKinematics(IReadOnlyList<Interval> jointRanges, int wristJoint, Func<Plane, int?, IkResult> solve) : IRobotKinematics
{
    public IReadOnlyList<Interval> JointRanges { get; } = jointRanges;
    public int WristJoint { get; } = wristJoint;
    public IkResult Solve(Plane toolPlane, int? configuration) => solve(toolPlane, configuration);
}
