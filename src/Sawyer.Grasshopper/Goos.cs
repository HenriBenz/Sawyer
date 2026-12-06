using System.Drawing;
using Grasshopper.Kernel;
using Grasshopper.Kernel.Types;
using Rhino.Geometry;

namespace Sawyer.Grasshopper;

public sealed class GH_MillTool : GH_Goo<MillTool>
{
    public GH_MillTool() { }
    public GH_MillTool(MillTool value) : base(value) { }

    public override bool IsValid => Value is not null;
    public override string TypeName => "Mill Tool";
    public override string TypeDescription => "A milling cutter.";
    public override IGH_Goo Duplicate() => new GH_MillTool(Value);
    public override string ToString() => Value?.ToString() ?? "Null Mill Tool";

    public override bool CastTo<Q>(ref Q target)
    {
        if (Value is Q value)
        {
            target = value;
            return true;
        }

        return false;
    }

    public override bool CastFrom(object source)
    {
        if (source is MillTool tool)
        {
            Value = tool;
            return true;
        }

        return false;
    }
}

public sealed class GH_MillToolpath : GH_Goo<MillToolpath>, IGH_PreviewData
{
    public GH_MillToolpath() { }
    public GH_MillToolpath(MillToolpath value) : base(value) { }

    public override bool IsValid => Value is not null;
    public override string TypeName => "Mill Toolpath";
    public override string TypeDescription => "An ordered list of tool positions for one cutter.";
    public override IGH_Goo Duplicate() => new GH_MillToolpath(Value);
    public override string ToString() => Value?.ToString() ?? "Null Mill Toolpath";

    public override bool CastTo<Q>(ref Q target)
    {
        if (Value is Q value)
        {
            target = value;
            return true;
        }

        return false;
    }

    public override bool CastFrom(object source)
    {
        if (source is MillToolpath toolpath)
        {
            Value = toolpath;
            return true;
        }

        return false;
    }

    public BoundingBox ClippingBox => Value is null ? BoundingBox.Empty : new(Value.Moves.Select(m => m.Tip));

    public void DrawViewportWires(GH_PreviewWireArgs args)
    {
        if (Value is not { Count: > 1 } path)
            return;

        var moves = path.Moves;

        for (int i = 1; i < moves.Count; i++)
        {
            var line = new Line(moves[i - 1].Tip, moves[i].Tip);

            if (moves[i].Kind is MoveKind.Rapid or MoveKind.Approach or MoveKind.Retract)
                args.Pipeline.DrawDottedLine(line, Preview.Colour(moves[i].Kind));
            else
                args.Pipeline.DrawLine(line, Preview.Colour(moves[i].Kind), Math.Max(1, args.Thickness));
        }
    }

    public void DrawViewportMeshes(GH_PreviewMeshArgs args) { }
}

static class Preview
{
    public static Color Colour(MoveKind kind) => kind switch
    {
        MoveKind.Rapid => Color.FromArgb(200, 60, 60),
        MoveKind.Approach => Color.FromArgb(230, 150, 40),
        MoveKind.Plunge => Color.FromArgb(230, 120, 0),
        MoveKind.Cut => Color.FromArgb(30, 110, 220),
        MoveKind.Retract => Color.FromArgb(40, 170, 80),
        _ => Color.Gray
    };
}

public sealed class MillToolParameter : GH_Param<GH_MillTool>
{
    public MillToolParameter()
        : base("Mill Tool", "MT", "A milling cutter.", "Sawyer", "Parameters", GH_ParamAccess.item) { }

    public override Guid ComponentGuid => new("bbf443d4-f3fb-4050-b66f-d5a528d4e7bd");
    public override GH_Exposure Exposure => GH_Exposure.secondary;
    protected override Bitmap? Icon => Icons.Get(nameof(MillToolParameter));
}

public sealed class MillToolpathParameter : GH_Param<GH_MillToolpath>, IGH_PreviewObject
{
    public MillToolpathParameter()
        : base("Mill Toolpath", "MP", "An ordered list of tool positions for one cutter.", "Sawyer", "Parameters", GH_ParamAccess.item) { }

    public override Guid ComponentGuid => new("a4b3bafe-af1f-4d76-a95a-458c0e023c07");
    public override GH_Exposure Exposure => GH_Exposure.secondary;
    protected override Bitmap? Icon => Icons.Get(nameof(MillToolpathParameter));

    public bool Hidden { get; set; }
    public bool IsPreviewCapable => true;
    public BoundingBox ClippingBox => Preview_ComputeClippingBox();
    public void DrawViewportWires(IGH_PreviewArgs args) => Preview_DrawWires(args);
    public void DrawViewportMeshes(IGH_PreviewArgs args) => Preview_DrawMeshes(args);
}
