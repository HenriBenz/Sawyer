using Rhino.Geometry;
using Robots;

namespace Sawyer.Grasshopper;

/// <summary>How the Robots tool's TCP plane is oriented relative to the cutter.</summary>
public enum TcpAxis
{
    /// <summary>Detect from the TCP position: Z pointing away from the flange means "out of the tool".</summary>
    Auto = 0,

    /// <summary>TCP Z points out of the tool, from the collet to the tip (Sawyer's convention).</summary>
    OutOfTool = 1,

    /// <summary>TCP Z points back into the tool, from the tip to the collet.</summary>
    IntoTool = 2
}

/// <summary>
/// How Sawyer planes become Robots target planes for one Robots tool and work frame.
/// Sawyer planes are in world coordinates with Z from the collet to the tip; Robots target planes are in frame
/// coordinates and follow the tool's TCP plane.
/// </summary>
public sealed class RobotsTool
{
    public Tool Tool { get; }
    public Frame Frame { get; }

    /// <summary>True when the Robots TCP Z points back into the tool, so Sawyer planes are flipped for Robots.</summary>
    public bool FlipZ { get; }

    readonly Transform _worldToFrame;

    public RobotsTool(Tool tool, Frame? frame, TcpAxis axis)
    {
        Tool = tool ?? throw new ArgumentNullException(nameof(tool));
        Frame = frame ?? Frame.Default;

        if (Frame.IsCoupled)
            throw new NotSupportedException("Frames coupled to a positioner or track aren't supported yet.");

        FlipZ = axis switch
        {
            TcpAxis.OutOfTool => false,
            TcpAxis.IntoTool => true,
            _ => DetectFlip(tool.Tcp)
        };

        _worldToFrame = Transform.PlaneToPlane(Frame.Plane, Plane.WorldXY);
    }

    /// <summary>
    /// The TCP of a milling tool sits at the far end of the cutter, so the vector from the TCP back to the flange points
    /// "into the tool". A TCP Z axis along that vector means the tool's Z points into the tool.
    /// </summary>
    internal static bool DetectFlip(Plane tcp)
    {
        var toFlange = Point3d.Origin - tcp.Origin;
        return toFlange.Length > 1e-6 && tcp.ZAxis * toFlange > 0;
    }

    public string Describe() => FlipZ
        ? $"Tool '{Tool.Name}': TCP Z points back into the tool (tip to collet); Sawyer flips its planes to match."
        : $"Tool '{Tool.Name}': TCP Z points out of the tool (collet to tip), like Sawyer's planes.";

    /// <summary>A Sawyer plane (world, Z collet to tip) as a Robots target plane (frame coordinates, tool convention).</summary>
    public Plane ToTargetPlane(Plane sawyerPlane)
    {
        var plane = FlipZ ? ToolFrame.FlipToolAxis(sawyerPlane) : sawyerPlane;
        plane.Transform(_worldToFrame);
        return plane;
    }
}

/// <summary>Inverse kinematics for <see cref="ToolRoll"/>, solved by Robots.</summary>
public sealed class RobotsKinematics : IRobotKinematics
{
    readonly RobotSystem _system;
    readonly RobotArm _robot;
    readonly RobotsTool _tool;

    public RobotsKinematics(RobotSystem system, RobotsTool tool)
    {
        _system = system ?? throw new ArgumentNullException(nameof(system));
        _tool = tool ?? throw new ArgumentNullException(nameof(tool));

        if (system is not IndustrialSystem industrial || industrial.MechanicalGroups.Count != 1)
            throw new NotSupportedException("Sawyer supports robot systems with one industrial robot (KUKA, ABB, Staubli, ...) for now.");

        var group = industrial.MechanicalGroups[0];

        if (group.Externals.Length > 0)
            throw new NotSupportedException("Robot systems with external axes aren't supported yet.");

        _robot = group.Robot;

        if (_robot.Joints.Length != 6)
            throw new NotSupportedException("Sawyer needs a six-axis robot.");

        JointRanges = [.. _robot.Joints.Select((joint, i) =>
        {
            double a = _robot.RadianToDegree(joint.Range.T0, i);
            double b = _robot.RadianToDegree(joint.Range.T1, i);
            return new Interval(Math.Min(a, b), Math.Max(a, b));
        })];
    }

    public IReadOnlyList<Interval> JointRanges { get; }

    /// <summary>A5 on a spherical wrist.</summary>
    public int WristJoint => 4;

    public IkResult Solve(Plane toolPlane, int? configuration)
    {
        var target = new CartesianTarget(
            _tool.ToTargetPlane(toolPlane),
            configuration is int c ? (RobotConfigurations)c : null,
            Motions.Joint,
            _tool.Tool,
            frame: _tool.Frame);

        var solution = _system.Kinematics([target])[0];

        // Sawyer checks joint ranges itself after choosing the windings of A4 and A6, so a range error from Robots'
        // default winding is no reason to reject the pose. Anything else (out of reach, singular) is.
        var error = solution.Errors.FirstOrDefault(e => !e.Contains("permitted range", StringComparison.Ordinal));

        if (error is not null)
            return new(null, (int)solution.Configuration, error);

        var joints = new double[6];

        for (int i = 0; i < 6; i++)
            joints[i] = _robot.RadianToDegree(solution.Joints[i], i);

        return new(joints, (int)solution.Configuration);
    }
}

/// <param name="RapidSpeed">TCP speed for rapid, approach and retract moves in mm/s.</param>
/// <param name="CutZone">Corner blending for feed moves in mm.</param>
/// <param name="RapidZone">Corner blending for rapid moves in mm.</param>
/// <param name="Configuration">Configuration for the first (joint) move, e.g. from the rotation optimiser.</param>
/// <param name="Home">Optional joint angles in degrees (controller convention) to start and end at, with a joint move.</param>
/// <param name="ParkHeight">Start and end this far (mm) above the first and last move, with the tool held as it cuts:
/// a joint move to the start, straight moves down to the toolpath and up at the end. 0 = off.</param>
public sealed record BridgeSettings(double RapidSpeed = 100, double CutZone = 0.5, double RapidZone = 5, int? Configuration = null,
    double[]? Home = null, double ParkHeight = 0);

/// <summary>Turns a Sawyer toolpath into Robots targets.</summary>
public static class RobotsBridge
{
    public static SimpleToolpath ToToolpath(MillToolpath path, RobotsTool tool, BridgeSettings settings, RobotSystem? system = null)
    {
        if (!(settings.RapidSpeed > 0))
            throw new ArgumentException("Rapid speed must be positive.");

        if (!(settings.CutZone >= 0 && settings.RapidZone >= 0))
            throw new ArgumentException("Zones must be zero or positive.");

        if (!(double.IsFinite(settings.ParkHeight) && settings.ParkHeight >= 0))
            throw new ArgumentException("Park height must be zero or positive.");

        bool park = settings.ParkHeight > 0;

        // The tool plane moved against the tool axis, away from the material.
        Plane Raised(Plane plane)
        {
            var raised = plane;
            raised.Origin = plane.Origin - plane.ZAxis * settings.ParkHeight;
            return raised;
        }

        // Robots names the speeds and zones when it builds the program; one object per distinct value keeps the code small.
        var speeds = new Dictionary<double, Speed>();
        Speed SpeedFor(double mmPerSecond) =>
            speeds.TryGetValue(mmPerSecond, out var speed) ? speed : speeds[mmPerSecond] = new Speed(mmPerSecond);

        var zones = new Dictionary<double, Zone>();
        Zone ZoneFor(MillToolpath p, int i, double wanted)
        {
            // A blend can't use more than half of the shorter neighbouring segment (short helix and arc segments).
            double before = i > 0 ? p.Moves[i].Tip.DistanceTo(p.Moves[i - 1].Tip) : double.PositiveInfinity;
            double after = i < p.Count - 1 ? p.Moves[i + 1].Tip.DistanceTo(p.Moves[i].Tip) : double.PositiveInfinity;
            double distance = Math.Round(Math.Min(wanted, 0.5 * Math.Min(before, after)), 2);
            return zones.TryGetValue(distance, out var zone) ? zone : zones[distance] = new Zone(distance);
        }

        var stop = new Zone(0);

        var targets = new List<Target>(path.Count + 4);
        JointTarget? home = null;

        if (settings.Home is { } degrees)
        {
            if (system is null)
                throw new ArgumentException("A home pose needs the robot system.");

            int count = system is IndustrialSystem industrial ? industrial.MechanicalGroups[0].Joints.Length : degrees.Length;

            if (degrees.Length != count)
                throw new ArgumentException($"The home pose needs {count} joint values, but {degrees.Length} were given.");

            var radians = degrees.Select((d, i) => system.DegreeToRadian(d, i)).ToArray();

            // Joint moves at a conservative axis speed (30°/s); the controller scales it further in T1.
            home = new JointTarget(radians, tool.Tool, new Speed(settings.RapidSpeed, Math.PI / 6), stop, frame: tool.Frame);
            targets.Add(home);
        }

        if (park)
        {
            // Park above the first move with the tool already as it will cut (vertical for work from above), reached
            // with a joint move; the toolpath then starts with a straight move down.
            targets.Add(new CartesianTarget(
                tool.ToTargetPlane(Raised(path.Moves[0].Plane)),
                settings.Configuration is int pc ? (RobotConfigurations)pc : null,
                Motions.Joint,
                tool.Tool,
                SpeedFor(settings.RapidSpeed),
                stop,
                frame: tool.Frame));
        }

        for (int i = 0; i < path.Count; i++)
        {
            var move = path.Moves[i];
            bool first = i == 0;
            bool last = i == path.Count - 1;

            var speed = move.IsFeedMove ? SpeedFor(Math.Round(move.Feed / 60, 3)) : SpeedFor(settings.RapidSpeed);
            var zone = last ? stop : ZoneFor(path, i, move.IsFeedMove ? settings.CutZone : settings.RapidZone);

            // Without a park position the first move is a joint move so the robot can get there from wherever it is (in the
            // chosen configuration); everything else is linear, so the tool really follows the path.
            bool joint = first && !park;
            targets.Add(new CartesianTarget(
                tool.ToTargetPlane(move.Plane),
                joint && settings.Configuration is int c ? (RobotConfigurations)c : null,
                joint ? Motions.Joint : Motions.Linear,
                tool.Tool,
                speed,
                zone,
                frame: tool.Frame));
        }

        if (park)
        {
            targets.Add(new CartesianTarget(
                tool.ToTargetPlane(Raised(path.Moves[^1].Plane)),
                null,
                Motions.Linear,
                tool.Tool,
                SpeedFor(settings.RapidSpeed),
                stop,
                frame: tool.Frame));
        }

        if (home is not null)
            targets.Add(home);

        return new SimpleToolpath(targets);
    }
}
