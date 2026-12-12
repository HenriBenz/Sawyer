using Grasshopper.Kernel;
using Grasshopper.Kernel.Data;
using Grasshopper.Kernel.Types;
using Rhino.Geometry;
using Robots;
using Robots.Grasshopper;

namespace Sawyer.Grasshopper;

public sealed class BoreComponent() : SawyerComponent(
    "Bore", "Bore",
    "Round holes larger than the cutter by helical interpolation: the tool spirals down along the wall, makes a full turn " +
    "at the bottom and retracts from the centre. Holes more than twice the cutter's diameter are roughed in several helices " +
    "from the centre outwards. With a finish allowance a last helix finishes the wall at full size. Each plane's origin is the hole centre on the surface and its Z axis points " +
    "out of the material. Points become planes facing up.",
    "2 Operations")
{
    public override Guid ComponentGuid => new("51b0baeb-c6eb-4886-b71e-89bf4c119098");
    public override GH_Exposure Exposure => GH_Exposure.primary;

    protected override void RegisterInputParams(GH_InputParamManager p)
    {
        p.AddPlaneParameter("Positions", "P", "Hole centres on the surface (Z out of the material).", GH_ParamAccess.list);
        p.AddParameter(new MillToolParameter(), "Mill tool", "MT", "The cutter. The hole must be larger than the cutter.", GH_ParamAccess.item);
        p.AddNumberParameter("Diameter", "D", "Hole diameter in mm. Mill a test hole and adjust this until the fit is right.", GH_ParamAccess.item, 20);
        p.AddNumberParameter("Depth", "Dp", "Depth below the surface in mm. For through holes: thickness plus 1 to 2 mm (check what is underneath).", GH_ParamAccess.item, 10);
        p.AddNumberParameter("Pitch", "Pt", "Depth per helix turn in mm.", GH_ParamAccess.item, 2);
        p.AddNumberParameter("Safe height", "SH", "Distance above the surface for moves between holes, in mm. Must clear clamps.", GH_ParamAccess.item, 20);
        p.AddNumberParameter("Clearance", "CL", "Distance above the surface where the helix starts, in mm.", GH_ParamAccess.item, 2);
        p.AddBooleanParameter("Climb", "Cl", "Climb milling (true) or conventional (false).", GH_ParamAccess.item, false);
        p.AddNumberParameter("Feed", "F", "Helix feed in mm/min; 0 uses the tool's feed.", GH_ParamAccess.item, 0);
        p.AddNumberParameter("Tolerance", "T", "Chord tolerance of the helix in mm.", GH_ParamAccess.item, 0.01);
        p.AddNumberParameter("Finish allowance", "FA", "Radial stock in mm that the first helix leaves on the wall for a finishing helix at the full diameter (e.g. 0.3 to 0.5). 0 mills the hole in one pass.", GH_ParamAccess.item, 0);
        p.AddBooleanParameter("Finish climb", "FC", "Finishing helix in climb (true: usually the cleaner wall in wood) or conventional (false).", GH_ParamAccess.item, true);
        p.AddNumberParameter("Finish feed", "FF", "Feed of the finishing helix in mm/min; 0 uses the roughing feed. Slower gives a cleaner wall on a robot.", GH_ParamAccess.item, 0);
        p.AddNumberParameter("Finish pitch", "FP", "Depth per turn of the finishing helix in mm; 0 uses Pitch. The finish only takes the allowance off the wall, so it can be larger (e.g. 4 to 6).", GH_ParamAccess.item, 0);
        p.AddNumberParameter("Step over", "SO", "For holes more than twice the cutter's diameter: largest distance between the roughing helices, as a fraction of the cutter diameter (up to 0.5). They clear the hole from the centre outwards.", GH_ParamAccess.item, 0.4);
    }

    protected override void RegisterOutputParams(GH_OutputParamManager p)
    {
        p.AddParameter(new MillToolpathParameter(), "Toolpath", "TP", "The bore toolpath.", GH_ParamAccess.item);
        p.AddTextParameter("Info", "I", "Moves, cut length and feed time.", GH_ParamAccess.item);
    }

    protected override void Solve(IGH_DataAccess da)
    {
        var planes = GetList<Plane>(da, 0);
        var tool = Get<MillTool>(da, 1);
        var settings = new BoreSettings(
            Get<double>(da, 2), Get<double>(da, 3), Get<double>(da, 4),
            new Heights(Get<double>(da, 5), Get<double>(da, 6)),
            Get<bool>(da, 7), Get<double>(da, 8), Get<double>(da, 9),
            FinishAllowance: Get<double>(da, 10), FinishClimb: Get<bool>(da, 11), FinishFeed: Get<double>(da, 12), FinishPitch: Get<double>(da, 13),
            StepOver: Get<double>(da, 14));

        var path = Bore.Create(planes, tool, settings);
        double outer = (settings.Diameter - tool.Diameter) / 2 - settings.FinishAllowance;
        int helices = Bore.RoughingOrbits(outer, tool.Radius, settings.StepOver * tool.Diameter).Count;

        if (helices > 1)
            AddRuntimeMessage(GH_RuntimeMessageLevel.Remark, $"Each hole is roughed in {helices} helices from the centre outwards.");

        da.SetData(0, new GH_MillToolpath(path));
        da.SetData(1, Info.Describe(path));
    }
}

/// <summary>Shared inputs for the components that talk to Robots.</summary>
static class RobotInputs
{
    public const string TcpAxisDescription =
        "Which way the Robots tool's TCP Z axis points: 0 = detect, 1 = out of the tool (collet to tip), 2 = into the tool (tip to collet).";

    public static RobotsTool Tool(SawyerComponent component, Tool tool, Frame? frame, int axis)
    {
        if (!Enum.IsDefined(typeof(TcpAxis), axis))
            throw new ArgumentException("TCP axis must be 0 (detect), 1 (out of the tool) or 2 (into the tool).");

        var robotsTool = new RobotsTool(tool, frame, (TcpAxis)axis);
        component.AddRuntimeMessage(GH_RuntimeMessageLevel.Remark, robotsTool.Describe());
        return robotsTool;
    }
}

public sealed class ToolRollComponent() : SawyerComponent(
    "Tool Roll", "Roll",
    "Chooses the tool's rotation about its own axis for every move, over the whole toolpath at once, so the robot stays away " +
    "from joint limits and the wrist singularity, moves its joints as little as possible and never changes configuration.",
    "3 Robot")
{
    public override Guid ComponentGuid => new("c08b9bfd-22ed-47ed-a886-31f4dd5e4288");
    public override GH_Exposure Exposure => GH_Exposure.primary;

    protected override void RegisterInputParams(GH_InputParamManager p)
    {
        p.AddParameter(new MillToolpathParameter(), "Toolpath", "TP", "The toolpath.", GH_ParamAccess.item);
        p.AddParameter(new RobotSystemParameter(), "Robot system", "R", "Robots robot system (one six-axis robot).", GH_ParamAccess.item);
        p.AddParameter(new ToolParameter(), "Tool", "T", "Robots tool: the spindle with the TCP at the cutter tip.", GH_ParamAccess.item);
        p.AddParameter(new FrameParameter(), "Frame", "F", "Optional Robots work frame. The toolpath stays in world coordinates.", GH_ParamAccess.item);
        p.AddIntegerParameter("TCP axis", "Ax", RobotInputs.TcpAxisDescription, GH_ParamAccess.item, 0);
        p.AddNumberParameter("Step", "St", "Spacing of the rotations tried, in degrees.", GH_ParamAccess.item, 10);
        p.AddIntervalParameter("Range", "Rg", "Allowed rotations relative to the toolpath's X axis, in degrees (e.g. to keep a cable or hose on one side).", GH_ParamAccess.item, new Interval(-180, 180));
        p.AddNumberParameter("Limit margin", "LM", "Joints closer than this to a limit are avoided, in degrees.", GH_ParamAccess.item, 15);
        p.AddNumberParameter("Wrist margin", "WM", "A5 closer than this to zero (wrist singularity) is avoided, in degrees.", GH_ParamAccess.item, 10);
        p.AddIntegerParameter("Configuration", "C", "Optional Robots configuration to keep (0 to 7). Empty picks the best one at the start.", GH_ParamAccess.item);
        p.AddIntervalParameter("Joint limits", "JL", "Optional tighter limits for A1, A2, ... in degrees, in that order (use -999 to 999 to leave a joint free). " +
            "E.g. A6 within -90 to 90 keeps the spindle cable from winding up.", GH_ParamAccess.list);
        Params.Input[3].Optional = true;
        Params.Input[9].Optional = true;
        Params.Input[10].Optional = true;
    }

    protected override void RegisterOutputParams(GH_OutputParamManager p)
    {
        p.AddParameter(new MillToolpathParameter(), "Toolpath", "TP", "The toolpath with optimised rotations.", GH_ParamAccess.item);
        p.AddNumberParameter("Rotations", "Rot", "Chosen rotation per move in degrees.", GH_ParamAccess.list);
        p.AddNumberParameter("Joints", "J", "Joint angles per move in degrees (one branch per move; empty where unreachable).", GH_ParamAccess.tree);
        p.AddIntegerParameter("Configuration", "C", "The robot configuration used.", GH_ParamAccess.item);
        p.AddTextParameter("Report", "Rep", "Summary and issues.", GH_ParamAccess.item);
        p.AddPointParameter("Issues", "Is", "Tool tips at moves with issues.", GH_ParamAccess.list);
    }

    protected override void Solve(IGH_DataAccess da)
    {
        var path = Get<MillToolpath>(da, 0);
        var system = Get<RobotSystem>(da, 1);
        var tool = RobotInputs.Tool(this, Get<Tool>(da, 2), GetOptional<Frame?>(da, 3, null), Get<int>(da, 4));
        var range = Get<Interval>(da, 6);
        int? configuration = GetOptional<int?>(da, 9, null);
        List<Interval> limits = [];
        da.GetDataList(10, limits);

        var settings = new RotationSettings(
            StepDegrees: Get<double>(da, 5),
            LimitMargin: Get<double>(da, 7),
            WristMargin: Get<double>(da, 8),
            Configuration: configuration,
            MinRotation: range.Min,
            MaxRotation: range.Max,
            JointLimits: limits.Count > 0 ? [.. limits.Select(l => (Interval?)l)] : null);

        var result = ToolRoll.Optimize(path, new RobotsKinematics(system, tool), settings);

        var joints = new GH_Structure<GH_Number>();

        for (int i = 0; i < result.Joints.Length; i++)
        {
            var branch = new GH_Path(i);
            joints.EnsurePath(branch);

            if (result.Joints[i] is { } values)
                joints.AppendRange(values.Select(v => new GH_Number(v)), branch);
        }

        var report = result.Summary();

        if (result.Issues.Count > 0)
            report += Environment.NewLine + string.Join(Environment.NewLine, result.Issues.Take(50));

        if (result.UnreachableCount > 0)
            AddRuntimeMessage(GH_RuntimeMessageLevel.Warning, $"{result.UnreachableCount} moves can't be reached: see Report and Issues.");
        else if (result.Issues.Count > 0)
            AddRuntimeMessage(GH_RuntimeMessageLevel.Warning, $"{result.Issues.Count} issue(s): see Report.");

        da.SetData(0, new GH_MillToolpath(result.Toolpath));
        da.SetDataList(1, result.Rotations);
        da.SetDataTree(2, joints);
        da.SetData(3, result.Configuration);
        da.SetData(4, report);
        da.SetDataList(5, result.Issues.Select(i => i.Move).Distinct().Select(m => result.Toolpath.Moves[m].Tip));
    }
}

public sealed class SpindleToolComponent() : SawyerComponent(
    "Spindle Tool", "Spindle",
    "Robots tool for a spindle and cutter: the TCP is the collet plane moved along the tool axis by the spindle's slide in its holder and the cutter's stick-out. " +
    "Calibrate the collet plane once; after a bit change or after sliding the spindle in its holder, update Slide and the stick-out (or put a touch-off correction into Slide).",
    "3 Robot")
{
    public override Guid ComponentGuid => new("01465014-c15a-4c99-92b7-80bfb2223e35");
    public override GH_Exposure Exposure => GH_Exposure.primary;

    protected override void RegisterInputParams(GH_InputParamManager p)
    {
        p.AddTextParameter("Name", "N", "Tool name (letters, digits, underscores).", GH_ParamAccess.item, "Spindle");
        p.AddPlaneParameter("Collet plane", "CP", "Relative to the robot flange (world XY = flange): origin at the collet nut face on the spindle axis, Z along the axis towards the cutter tip.", GH_ParamAccess.item);
        p.AddNumberParameter("Slide", "S", "Spindle position in its holder along the tool axis in mm, relative to where it was when the collet plane was calibrated; positive moves the tip away from the flange. " +
            "Use it for holders where the spindle slides, or to apply a touch-off correction. 0 for fixed spindles.", GH_ParamAccess.item, 0);
        p.AddParameter(new MillToolParameter(), "Mill tool", "MT", "The cutter; its stick-out is measured from the collet nut face to the tip.", GH_ParamAccess.item);
        p.AddNumberParameter("Weight", "W", "Spindle, holder and cutter mass in kg.", GH_ParamAccess.item, 0);
        p.AddPointParameter("Centroid", "Cg", "Optional centre of mass relative to the flange.", GH_ParamAccess.item);
        p.AddMeshParameter("Mesh", "M", "Optional display and collision mesh relative to the flange.", GH_ParamAccess.item);
        Params.Input[5].Optional = true;
        Params.Input[6].Optional = true;
    }

    protected override void RegisterOutputParams(GH_OutputParamManager p)
    {
        p.AddParameter(new ToolParameter(), "Tool", "T", "Robots tool (TCP Z points out of the tool, from collet to tip).", GH_ParamAccess.item);
        p.AddPlaneParameter("TCP", "P", "The TCP plane relative to the flange.", GH_ParamAccess.item);
    }

    protected override void Solve(IGH_DataAccess da)
    {
        var collet = Get<Plane>(da, 1);
        double slide = Get<double>(da, 2);
        var mill = Get<MillTool>(da, 3);
        var axis = collet.ZAxis;
        axis.Unitize();
        var tcp = ToolFrame.Create(collet.Origin + axis * (slide + mill.StickOut), collet.ZAxis, collet.XAxis);
        var centroid = GetOptional<Point3d?>(da, 5, null);
        var mesh = GetOptional<Mesh?>(da, 6, null);

        AddRuntimeMessage(GH_RuntimeMessageLevel.Remark,
            $"Tip {tcp.Origin.DistanceTo(Point3d.Origin):0.##} mm from the flange centre (slide {slide:0.##} + stick-out {mill.StickOut:0.##} mm past the calibrated collet).");
        var tool = new Tool(tcp, Get<string>(da, 0), Get<double>(da, 4), centroid, mesh);
        da.SetData(0, new GH_Tool { Value = tool });
        da.SetData(1, tcp);
    }
}

public sealed class ToRobotsComponent() : SawyerComponent(
    "To Robots", "ToRobots",
    "Converts a Sawyer toolpath into Robots targets: an optional joint move to a home pose, a joint move to a park position above " +
    "the first move (tool already as it cuts), linear moves at the feeds (mm/min becomes mm/s), up to a park position and back to home.",
    "3 Robot")
{
    public override Guid ComponentGuid => new("cbc6e1c4-4bc3-4a82-831e-30f0ed4a28a5");
    public override GH_Exposure Exposure => GH_Exposure.primary;

    protected override void RegisterInputParams(GH_InputParamManager p)
    {
        p.AddParameter(new MillToolpathParameter(), "Toolpath", "TP", "The toolpath (ideally after Tool Roll).", GH_ParamAccess.item);
        p.AddParameter(new RobotSystemParameter(), "Robot system", "R", "Robots robot system (needed for the home pose).", GH_ParamAccess.item);
        p.AddParameter(new ToolParameter(), "Tool", "T", "Robots tool: the spindle with the TCP at the cutter tip.", GH_ParamAccess.item);
        p.AddParameter(new FrameParameter(), "Frame", "F", "Optional Robots work frame. The toolpath stays in world coordinates.", GH_ParamAccess.item);
        p.AddIntegerParameter("TCP axis", "Ax", RobotInputs.TcpAxisDescription, GH_ParamAccess.item, 0);
        p.AddNumberParameter("Home", "H", "Optional home pose: joint angles in degrees as on the pendant (e.g. 0, -90, 90, 0, 0, 0). The program starts and ends there. Leave it empty to start and end at the park position.", GH_ParamAccess.list);
        p.AddNumberParameter("Rapid speed", "RS", "TCP speed for rapid, approach and retract moves in mm/s. Keep it low for first runs.", GH_ParamAccess.item, 100);
        p.AddNumberParameter("Cut zone", "CZ", "Corner blending while cutting, in mm.", GH_ParamAccess.item, 0.5);
        p.AddNumberParameter("Rapid zone", "RZ", "Corner blending for rapid moves, in mm.", GH_ParamAccess.item, 5);
        p.AddIntegerParameter("Configuration", "C", "Optional configuration for the first move (connect Tool Roll's C).", GH_ParamAccess.item);
        p.AddNumberParameter("Park height", "PH", "Start and end this far above the first and last move in mm, with the tool held as it cuts " +
            "(vertical for work from above): a joint move to the start, a straight move down, and a straight move up at the end. 0 = off.", GH_ParamAccess.item, 100);
        Params.Input[1].Optional = true;
        Params.Input[3].Optional = true;
        Params.Input[5].Optional = true;
        Params.Input[9].Optional = true;
    }

    protected override void RegisterOutputParams(GH_OutputParamManager p)
    {
        p.AddParameter(new ToolpathParameter(), "Toolpath", "T", "Robots toolpath for Create Program.", GH_ParamAccess.item);
    }

    protected override void Solve(IGH_DataAccess da)
    {
        var path = Get<MillToolpath>(da, 0);
        var system = GetOptional<RobotSystem?>(da, 1, null);
        var tool = RobotInputs.Tool(this, Get<Tool>(da, 2), GetOptional<Frame?>(da, 3, null), Get<int>(da, 4));
        List<double> home = [];
        da.GetDataList(5, home);

        double parkHeight = Get<double>(da, 10);
        var settings = new BridgeSettings(Get<double>(da, 6), Get<double>(da, 7), Get<double>(da, 8), GetOptional<int?>(da, 9, null),
            home.Count > 0 ? [.. home] : null, parkHeight);

        if (home.Count == 0 && parkHeight <= 0)
            AddRuntimeMessage(GH_RuntimeMessageLevel.Warning,
                "No home pose and no park height: the program starts with a joint move straight to the first position, " +
                "which can swing the tool close to the work. Set a park height.");

        da.SetData(0, new GH_Toolpath { Value = RobotsBridge.ToToolpath(path, tool, settings, system) });
    }
}
