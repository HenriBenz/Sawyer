using Grasshopper.Kernel;
using Rhino.Geometry;

namespace Sawyer.Grasshopper;

public sealed class CreateMillTool() : SawyerComponent(
    "Create Mill Tool", "MillTool",
    "Defines a milling cutter: shape, size and feeds. The robot side (flange offset, weight) stays in the Robots tool.",
    "1 Tool")
{
    public override Guid ComponentGuid => new("79662dc0-524b-4bc6-9f89-502bbf5b2031");
    public override GH_Exposure Exposure => GH_Exposure.primary;

    protected override void RegisterInputParams(GH_InputParamManager p)
    {
        p.AddTextParameter("Name", "N", "Tool name.", GH_ParamAccess.item, "Router bit");
        p.AddIntegerParameter("Shape", "S", "0 = flat, 1 = ball, 2 = bull nose, 3 = V-bit.", GH_ParamAccess.item, 0);
        p.AddNumberParameter("Diameter", "D", "Cutter diameter in mm.", GH_ParamAccess.item, 6);
        p.AddNumberParameter("Flute length", "FL", "Length of the cutting edges in mm.", GH_ParamAccess.item, 22);
        p.AddNumberParameter("Stick-out", "SO", "Length from the collet to the tip in mm. Limits the cutting depth.", GH_ParamAccess.item, 30);
        p.AddNumberParameter("Feed", "F", "Cutting feed in mm/min.", GH_ParamAccess.item, 1200);
        p.AddNumberParameter("Plunge feed", "PF", "Plunge feed in mm/min.", GH_ParamAccess.item, 300);
        p.AddNumberParameter("Spindle speed", "RPM", "Spindle speed in rpm (for reference; a hand-set router isn't controlled by the program).", GH_ParamAccess.item, 0);
        p.AddNumberParameter("Corner radius", "CR", "Bull nose corner radius in mm.", GH_ParamAccess.item, 0);
        p.AddNumberParameter("Tip angle", "TA", "V-bit included angle in degrees.", GH_ParamAccess.item, 90);
        p.AddIntegerParameter("Flutes", "Z", "Number of cutting edges.", GH_ParamAccess.item, 2);
        p.AddNumberParameter("Chip load", "CL", "Chip thickness per cutting edge in mm. When set (with the spindle speed) it replaces Feed: feed = rpm × flutes × chip load. 0 keeps Feed.", GH_ParamAccess.item, 0);
    }

    protected override void RegisterOutputParams(GH_OutputParamManager p)
    {
        p.AddParameter(new MillToolParameter(), "Mill tool", "MT", "The cutter.", GH_ParamAccess.item);
    }

    protected override void Solve(IGH_DataAccess da)
    {
        int shape = Get<int>(da, 1);

        if (!Enum.IsDefined(typeof(ToolShape), shape))
            throw new ArgumentException("Shape must be 0 (flat), 1 (ball), 2 (bull nose) or 3 (V-bit).");

        double rpm = Get<double>(da, 7);
        int flutes = Get<int>(da, 10);
        double chipLoad = Get<double>(da, 11);
        double feed = chipLoad > 0 ? MillTool.FeedFor(rpm, flutes, chipLoad) : Get<double>(da, 5);

        var tool = new MillTool(
            Get<string>(da, 0), (ToolShape)shape,
            Get<double>(da, 2), Get<double>(da, 3), Get<double>(da, 4),
            feed: feed, plungeFeed: Get<double>(da, 6), rpm: rpm,
            cornerRadius: Get<double>(da, 8), tipAngle: Get<double>(da, 9), flutes: flutes);

        if (tool.Rpm > 0)
        {
            AddRuntimeMessage(GH_RuntimeMessageLevel.Remark,
                $"Feed {tool.Feed:0} mm/min at {tool.Rpm:0} rpm with {tool.Flutes} flutes: {tool.ChipLoad:0.###} mm per edge.");

            if (tool.ChipLoad < 0.01)
                AddRuntimeMessage(GH_RuntimeMessageLevel.Remark,
                    "Very thin chips: the edges rub more than they cut, which heats the cutter and can scorch wood. " +
                    "On a robot a low feed can still be right (less force, truer walls); a lower spindle speed thickens the chip.");
        }

        da.SetData(0, new GH_MillTool(tool));
    }
}

public sealed class ProfileComponent() : SawyerComponent(
    "Profile", "Profile",
    "2.5D profile along flat curves (parallel to the XY plane of the work frame), in depth passes. " +
    "Closed curves: outside or inside; open curves: left or right of the curve.",
    "2 Operations")
{
    public override Guid ComponentGuid => new("6e21f1b4-48c1-418f-9468-8213231b6b05");
    public override GH_Exposure Exposure => GH_Exposure.primary;

    protected override void RegisterInputParams(GH_InputParamManager p)
    {
        p.AddCurveParameter("Curves", "C", "Flat curves at the top of the material.", GH_ParamAccess.list);
        p.AddParameter(new MillToolParameter(), "Mill tool", "MT", "The cutter.", GH_ParamAccess.item);
        p.AddIntegerParameter("Side", "S", "0 = on the curve, 1 = outside, 2 = inside (closed curves), 3 = left, 4 = right (open curves; 1 and 2 cut on an open curve).", GH_ParamAccess.item, 1);
        p.AddNumberParameter("Depth", "D", "Total depth below the curve in mm.", GH_ParamAccess.item, 5);
        p.AddNumberParameter("Step down", "SD", "Maximum depth per pass in mm.", GH_ParamAccess.item, 2);
        p.AddNumberParameter("Safe height", "SH", "Height above the material for moves between features, in mm. Must clear clamps.", GH_ParamAccess.item, 20);
        p.AddNumberParameter("Clearance", "CL", "Height above the material where plunges start, in mm.", GH_ParamAccess.item, 2);
        p.AddBooleanParameter("Climb", "Cl", "Climb milling (true) or conventional (false, the default: gentler on a robot arm).", GH_ParamAccess.item, false);
        p.AddNumberParameter("Tolerance", "T", "Chord tolerance for curves in mm.", GH_ParamAccess.item, 0.02);
        p.AddNumberParameter("Max segment", "MS", "Longest straight move in mm.", GH_ParamAccess.item, 10);
        p.AddNumberParameter("Wall angle", "WA",
            "Tilts the tool across the path so the wall slopes, in degrees from vertical (-45 to 45); the wall's top edge stays on the curve. " +
            "Positive: the wall leans into the material going down, so the cut is wider at the bottom (an undercut, e.g. a finger grip cut from the back). " +
            "Negative: draft, narrower at the bottom. Needs a side (not on the curve). With a positive angle the far edge of the cutter's end dips below the depth: best for through cuts.",
            GH_ParamAccess.item, 0);
    }

    protected override void RegisterOutputParams(GH_OutputParamManager p)
    {
        p.AddParameter(new MillToolpathParameter(), "Toolpath", "TP", "The profile toolpath.", GH_ParamAccess.item);
        p.AddTextParameter("Info", "I", "Moves, cut length and feed time.", GH_ParamAccess.item);
    }

    protected override void Solve(IGH_DataAccess da)
    {
        var curves = GetList<Curve>(da, 0);
        var tool = Get<MillTool>(da, 1);
        int side = Get<int>(da, 2);

        if (!Enum.IsDefined(typeof(ProfileSide), side))
            throw new ArgumentException("Side must be 0 (on), 1 (outside), 2 (inside), 3 (left) or 4 (right).");

        var settings = new ProfileSettings(
            (ProfileSide)side, Get<double>(da, 3), Get<double>(da, 4),
            new Heights(Get<double>(da, 5), Get<double>(da, 6)),
            Get<bool>(da, 7), Get<double>(da, 8), Get<double>(da, 9), Get<double>(da, 10));

        var path = Profile.Create(curves, tool, settings);
        int onCurve = Profile.CountOpenOnCurve(curves, settings.Side);

        if (onCurve > 0)
            AddRuntimeMessage(GH_RuntimeMessageLevel.Remark, $"{onCurve} open curve(s) have no inside or outside: cut on the curve. Use Side 3 (left) or 4 (right) to cut beside them.");
        da.SetData(0, new GH_MillToolpath(path));
        da.SetData(1, Info.Describe(path));
    }
}

public sealed class PocketComponent() : SawyerComponent(
    "Pocket", "Pocket",
    "Clears the area inside closed outlines: rings parallel to the outline, cut from the inside out at each depth and entered by a ramp, " +
    "so nothing is left loose in a through cut. Stock to leave and floor stock add finishing passes for the walls and the floor. " +
    "The outline's plane is the top of the material (its normal points out of the material; flat curves face up). " +
    "For a pocket that runs out over the part edge, extend the outline past the edge. Islands are not supported yet.",
    "2 Operations")
{
    public override Guid ComponentGuid => new("313154dd-c81d-45b9-8d0c-2a4673d363e9");
    public override GH_Exposure Exposure => GH_Exposure.primary;

    protected override void RegisterInputParams(GH_InputParamManager p)
    {
        p.AddCurveParameter("Outlines", "C", "Closed planar curves at the top of the material, one pocket each.", GH_ParamAccess.list);
        p.AddParameter(new MillToolParameter(), "Mill tool", "MT", "The cutter.", GH_ParamAccess.item);
        p.AddNumberParameter("Depth", "D", "Pocket depth below the outline in mm. For an opening through the board: its thickness plus a little (with a spoil board below).", GH_ParamAccess.item, 5);
        p.AddNumberParameter("Step down", "SD", "Maximum depth per roughing pass in mm.", GH_ParamAccess.item, 2);
        p.AddNumberParameter("Step over", "SO", "Distance between the rings as a fraction of the cutter diameter (up to 0.5).", GH_ParamAccess.item, 0.4);
        p.AddNumberParameter("Stock to leave", "ST", "Radial stock in mm that roughing leaves on the walls for a finishing pass at full depth (e.g. 0.3 to 0.5). 0: no wall pass.", GH_ParamAccess.item, 0);
        p.AddNumberParameter("Floor stock", "FS", "Stock in mm that roughing leaves on the floor for a finishing pass. 0: no floor pass.", GH_ParamAccess.item, 0);
        p.AddNumberParameter("Safe height", "SH", "Height above the outline for moves between features, in mm. Must clear clamps.", GH_ParamAccess.item, 20);
        p.AddNumberParameter("Clearance", "CL", "Height above the material (or the floor cleared so far) where entries start, in mm.", GH_ParamAccess.item, 2);
        p.AddBooleanParameter("Climb", "Cl", "Roughing in climb (true) or conventional (false, the default: gentler on a robot arm).", GH_ParamAccess.item, false);
        p.AddBooleanParameter("Finish climb", "FC", "Floor and wall finishing in climb (true: usually the cleaner wall in wood) or conventional (false).", GH_ParamAccess.item, true);
        p.AddNumberParameter("Feed", "F", "Roughing feed in mm/min; 0 uses the tool's feed.", GH_ParamAccess.item, 0);
        p.AddNumberParameter("Finish feed", "FF", "Finishing feed in mm/min; 0 uses the roughing feed. Slower gives cleaner, truer walls on a robot.", GH_ParamAccess.item, 0);
        p.AddNumberParameter("Ramp angle", "RA", "Angle of the ramp down to each new depth, along the innermost ring, in degrees.", GH_ParamAccess.item, 3);
        p.AddNumberParameter("Tolerance", "T", "Chord tolerance for curves and offsets in mm.", GH_ParamAccess.item, 0.02);
        p.AddPlaneParameter("Surface", "S", "Optional plane of the top surface, Z out of the material: outlines are projected onto it. Needed for outlines that aren't flat.", GH_ParamAccess.item);
        Params.Input[15].Optional = true;
    }

    protected override void RegisterOutputParams(GH_OutputParamManager p)
    {
        p.AddParameter(new MillToolpathParameter(), "Toolpath", "TP", "The pocket toolpath.", GH_ParamAccess.item);
        p.AddTextParameter("Info", "I", "Moves, cut length and feed time.", GH_ParamAccess.item);
    }

    protected override void Solve(IGH_DataAccess da)
    {
        var outlines = GetList<Curve>(da, 0);
        var tool = Get<MillTool>(da, 1);
        var settings = new PocketSettings(
            Depth: Get<double>(da, 2), StepDown: Get<double>(da, 3), StepOver: Get<double>(da, 4),
            Heights: new Heights(Get<double>(da, 7), Get<double>(da, 8)),
            StockToLeave: Get<double>(da, 5), FloorStock: Get<double>(da, 6),
            Climb: Get<bool>(da, 9), FinishClimb: Get<bool>(da, 10),
            Feed: Get<double>(da, 11), FinishFeed: Get<double>(da, 12),
            RampAngle: Get<double>(da, 13), Tolerance: Get<double>(da, 14));
        var surface = GetOptional<Plane?>(da, 15, null);

        var path = Pocket.Create(outlines, tool, settings, surface);
        da.SetData(0, new GH_MillToolpath(path));
        da.SetData(1, Info.Describe(path));
    }
}

public sealed class DrillComponent() : SawyerComponent(
    "Drill", "Drill",
    "Drilling or plunge cutting. Each plane's origin is the entry point and its Z axis points out of the material " +
    "(like a surface normal), so holes can point in any direction. Points drill straight down.",
    "2 Operations")
{
    public override Guid ComponentGuid => new("44bfe68f-3f6a-49da-90dc-2c63b144387d");
    public override GH_Exposure Exposure => GH_Exposure.primary;

    protected override void RegisterInputParams(GH_InputParamManager p)
    {
        p.AddPlaneParameter("Positions", "P", "Entry planes (Z out of the material). Points become planes facing up.", GH_ParamAccess.list);
        p.AddParameter(new MillToolParameter(), "Mill tool", "MT", "The cutter.", GH_ParamAccess.item);
        p.AddNumberParameter("Depth", "D", "Hole depth in mm.", GH_ParamAccess.item, 10);
        p.AddNumberParameter("Peck", "Pk", "Depth per peck in mm; 0 drills in one go.", GH_ParamAccess.item, 0);
        p.AddNumberParameter("Safe height", "SH", "Distance above the entry point for moves between holes, in mm.", GH_ParamAccess.item, 20);
        p.AddNumberParameter("Clearance", "CL", "Distance above the entry point where plunges start, in mm.", GH_ParamAccess.item, 2);
    }

    protected override void RegisterOutputParams(GH_OutputParamManager p)
    {
        p.AddParameter(new MillToolpathParameter(), "Toolpath", "TP", "The drilling toolpath.", GH_ParamAccess.item);
        p.AddTextParameter("Info", "I", "Moves, cut length and feed time.", GH_ParamAccess.item);
    }

    protected override void Solve(IGH_DataAccess da)
    {
        var planes = GetList<Plane>(da, 0);
        var tool = Get<MillTool>(da, 1);
        var settings = new DrillSettings(Get<double>(da, 2), Get<double>(da, 3), new Heights(Get<double>(da, 4), Get<double>(da, 5)));

        var path = Drill.Create(planes, tool, settings);
        da.SetData(0, new GH_MillToolpath(path));
        da.SetData(1, Info.Describe(path));
    }
}

public sealed class ImportPlanesComponent() : SawyerComponent(
    "Import Planes", "Import",
    "Turns ordered tool planes from another CAM tool (Boring Beetle, Bark Beetle, a script) into a Sawyer toolpath, " +
    "so tool roll, speeds and Robots output can be applied. Planes: origin at the tool tip, Z from collet to tip.",
    "2 Operations")
{
    public override Guid ComponentGuid => new("354eef81-88bf-4828-ab03-d5c94f19b29a");
    public override GH_Exposure Exposure => GH_Exposure.secondary;

    protected override void RegisterInputParams(GH_InputParamManager p)
    {
        p.AddPlaneParameter("Planes", "P", "Ordered tool planes.", GH_ParamAccess.list);
        p.AddParameter(new MillToolParameter(), "Mill tool", "MT", "The cutter.", GH_ParamAccess.item);
        p.AddBooleanParameter("Flip", "F", "Set when the planes' Z axis points out of the material.", GH_ParamAccess.item, false);
        p.AddNumberParameter("Approach", "A", "Approach and retract distance along the tool axis in mm.", GH_ParamAccess.item, 20);
        p.AddNumberParameter("Link distance", "L", "Retract and re-plunge when two planes are further apart than this (mm). 0 = never.", GH_ParamAccess.item, 0);
        p.AddNumberParameter("Feed", "Fd", "Cutting feed in mm/min; 0 uses the tool's feed.", GH_ParamAccess.item, 0);
    }

    protected override void RegisterOutputParams(GH_OutputParamManager p)
    {
        p.AddParameter(new MillToolpathParameter(), "Toolpath", "TP", "The imported toolpath.", GH_ParamAccess.item);
        p.AddTextParameter("Info", "I", "Moves, cut length and feed time.", GH_ParamAccess.item);
    }

    protected override void Solve(IGH_DataAccess da)
    {
        var planes = GetList<Plane>(da, 0);
        var tool = Get<MillTool>(da, 1);
        var settings = new ImportSettings(Get<bool>(da, 2), Get<double>(da, 3), Get<double>(da, 4), Get<double>(da, 5));

        var path = ImportPlanes.Create(planes, tool, settings);
        da.SetData(0, new GH_MillToolpath(path));
        da.SetData(1, Info.Describe(path));
    }
}

public sealed class JoinToolpaths() : SawyerComponent(
    "Join Toolpaths", "Join",
    "Joins toolpaths that use the same cutter, in order. The moves between them are straight lines at their safe heights: check the preview.",
    "4 Utility")
{
    public override Guid ComponentGuid => new("c9aea031-b7ca-4ffe-aaf0-478c174ee724");
    public override GH_Exposure Exposure => GH_Exposure.primary;

    protected override void RegisterInputParams(GH_InputParamManager p)
    {
        p.AddParameter(new MillToolpathParameter(), "Toolpaths", "TP", "Toolpaths in cutting order.", GH_ParamAccess.list);
    }

    protected override void RegisterOutputParams(GH_OutputParamManager p)
    {
        p.AddParameter(new MillToolpathParameter(), "Toolpath", "TP", "The joined toolpath.", GH_ParamAccess.item);
    }

    protected override void Solve(IGH_DataAccess da)
    {
        var paths = GetList<MillToolpath>(da, 0);
        da.SetData(0, new GH_MillToolpath(MillToolpath.Join(paths)));
    }
}

public sealed class DeconstructToolpath() : SawyerComponent(
    "Deconstruct Toolpath", "DeTP",
    "Plain planes, move kinds and feeds of a toolpath, e.g. for KUKA|prc, other robot tools or your own scripts.",
    "4 Utility")
{
    public override Guid ComponentGuid => new("21bb8864-769d-4d47-a390-2c6aad713719");
    public override GH_Exposure Exposure => GH_Exposure.primary;

    protected override void RegisterInputParams(GH_InputParamManager p)
    {
        p.AddParameter(new MillToolpathParameter(), "Toolpath", "TP", "The toolpath.", GH_ParamAccess.item);
    }

    protected override void RegisterOutputParams(GH_OutputParamManager p)
    {
        p.AddPlaneParameter("Planes", "P", "Tool planes: origin at the tip, Z from collet to tip.", GH_ParamAccess.list);
        p.AddTextParameter("Kinds", "K", "Rapid, Approach, Plunge, Cut or Retract.", GH_ParamAccess.list);
        p.AddNumberParameter("Feeds", "F", "Feed in mm/min (0 for non-cutting moves).", GH_ParamAccess.list);
        p.AddCurveParameter("Polyline", "PL", "The tool tip path.", GH_ParamAccess.item);
        p.AddTextParameter("Info", "I", "Moves, cut length and feed time.", GH_ParamAccess.item);
    }

    protected override void Solve(IGH_DataAccess da)
    {
        var path = Get<MillToolpath>(da, 0);
        da.SetDataList(0, path.Moves.Select(m => m.Plane));
        da.SetDataList(1, path.Moves.Select(m => m.Kind.ToString()));
        da.SetDataList(2, path.Moves.Select(m => m.Feed));
        da.SetData(3, path.ToPolyline().ToPolylineCurve());
        da.SetData(4, Info.Describe(path));
    }
}

static class Info
{
    public static string Describe(MillToolpath path) =>
        $"{path.Count} moves, {path.CutLength / 1000:0.###} m cutting, about {path.FeedMinutes:0.#} min at feed (plus rapids).";
}
