using Rhino.Geometry;

namespace Sawyer;

/// <param name="Depth">Hole depth below the entry point, along the drill axis, in mm.</param>
/// <param name="Peck">Depth per peck in mm; 0 drills in one go.</param>
public sealed record DrillSettings(double Depth, double Peck = 0, Heights? Heights = null);

/// <summary>
/// Drilling (or plunge cutting) at entry planes. Each plane's origin is the entry point on the surface and its Z axis
/// points out of the material (like a surface normal); the tool drills along -Z. Holes can point in any direction.
/// </summary>
public static class Drill
{
    public static MillToolpath Create(IReadOnlyList<Plane> entries, MillTool tool, DrillSettings settings, string name = "Drill")
    {
        ArgumentNullException.ThrowIfNull(tool);
        ArgumentNullException.ThrowIfNull(settings);

        if (entries.Count == 0)
            throw new ArgumentException("No drill positions.", nameof(entries));

        if (!(double.IsFinite(settings.Depth) && settings.Depth > 0))
            throw new ArgumentOutOfRangeException(nameof(settings), settings.Depth, "Depth must be positive.");

        if (!(double.IsFinite(settings.Peck) && settings.Peck >= 0))
            throw new ArgumentOutOfRangeException(nameof(settings), settings.Peck, "Peck must be zero or positive.");

        if (settings.Depth > tool.StickOut)
            throw new ArgumentException($"Depth {settings.Depth:0.##} mm is more than the tool stick-out {tool.StickOut:0.##} mm.", nameof(settings));

        var heights = (settings.Heights ?? new()).Validate();
        var moves = new MoveList(tool);

        for (int i = 0; i < entries.Count; i++)
        {
            var entry = entries[i];

            if (!entry.IsValid)
                throw new ArgumentException($"Drill position {i} is invalid.", nameof(entries));

            // Tool plane at the entry point, pointing into the material.
            var bottom = ToolFrame.Create(entry.Origin, -entry.ZAxis, entry.XAxis);
            var clearance = MoveList.Above(bottom, heights.Clearance);
            var safe = MoveList.Above(bottom, heights.SafeHeight);

            moves.Rapid(safe);
            moves.Approach(clearance);

            double step = settings.Peck > 0 ? settings.Peck : settings.Depth;
            int pecks = (int)Math.Ceiling(settings.Depth / step - 1e-9);

            for (int p = 1; p <= pecks; p++)
            {
                double depth = Math.Min(p * step, settings.Depth);
                moves.Plunge(MoveList.Above(bottom, -depth));

                if (p < pecks)
                    moves.Retract(clearance);
            }

            moves.Retract(safe);
        }

        return new(name, tool, moves.Moves);
    }
}
