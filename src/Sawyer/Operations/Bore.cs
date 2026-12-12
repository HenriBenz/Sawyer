using Rhino.Geometry;

namespace Sawyer;

/// <param name="Diameter">Hole diameter in mm, larger than the cutter. Holes more than twice the cutter's diameter are
/// roughed in several helices from the centre outwards, <paramref name="StepOver"/> apart.</param>
/// <param name="Depth">Hole depth below the entry point in mm. For a through hole, the material thickness plus a little.</param>
/// <param name="Pitch">Depth per helix turn in mm.</param>
/// <param name="Heights">Safe height and clearance above the entry point.</param>
/// <param name="Climb">Climb milling (counter-clockwise seen from above, for a clockwise spindle) or conventional (default).</param>
/// <param name="Feed">Helix feed in mm/min; 0 uses the tool's cutting feed.</param>
/// <param name="Tolerance">Largest distance between the helix and its straight segments, in mm.</param>
/// <param name="FinishAllowance">Radial stock in mm that the roughing helix leaves on the wall for a finishing helix
/// at the full diameter (e.g. 0.3 to 0.5). 0 mills the hole in one pass.</param>
/// <param name="FinishClimb">Finishing helix in climb (default: usually the cleaner wall in wood) or conventional.</param>
/// <param name="FinishPitch">Depth per turn of the finishing helix in mm; 0 uses <paramref name="Pitch"/>.</param>
/// <param name="FinishFeed">Feed of the finishing helix in mm/min; 0 uses the roughing feed. A slower finish gives a
/// cleaner, truer wall on a compliant robot.</param>
/// <param name="StepOver">Largest distance between the roughing helices of a large hole, as a fraction of the cutter
/// diameter (up to 0.5).</param>
public sealed record BoreSettings(
    double Diameter, double Depth, double Pitch = 2, Heights? Heights = null,
    bool Climb = false, double Feed = 0, double Tolerance = 0.01,
    double FinishAllowance = 0, bool FinishClimb = true, double FinishPitch = 0, double FinishFeed = 0,
    double StepOver = 0.4);

/// <summary>
/// Round holes larger than the cutter, by helical interpolation: the tool spirals down along the hole wall, makes one
/// full turn at the bottom, moves to the centre and retracts along the hole axis. A hole more than twice the cutter's
/// diameter is roughed in several such helices, from the centre outwards, so no core is left. With a finish allowance
/// the roughing leaves the wall undersize, the tool lifts to the clearance height and a last helix finishes the wall.
/// Each plane's origin is the hole centre on the surface and its Z axis points out of the material; holes can point
/// in any direction.
/// </summary>
public static class Bore
{
    /// <summary>At least this many segments per turn, however loose the tolerance.</summary>
    const int MinSegments = 12;

    /// <summary>At most this many segments per turn, however tight the tolerance (keeps robot programs small).</summary>
    const int MaxSegments = 180;

    public static MillToolpath Create(IReadOnlyList<Plane> entries, MillTool tool, BoreSettings settings, string name = "Bore")
    {
        ArgumentNullException.ThrowIfNull(tool);
        ArgumentNullException.ThrowIfNull(settings);

        if (entries.Count == 0)
            throw new ArgumentException("No hole positions.", nameof(entries));

        Positive(settings.Diameter, "Hole diameter");
        Positive(settings.Depth, "Depth");
        Positive(settings.Pitch, "Pitch");
        Positive(settings.Tolerance, "Tolerance");

        if (!(double.IsFinite(settings.Feed) && settings.Feed >= 0))
            throw new ArgumentOutOfRangeException(nameof(settings), settings.Feed, "Feed must be zero or positive.");

        if (!(double.IsFinite(settings.FinishAllowance) && settings.FinishAllowance >= 0))
            throw new ArgumentOutOfRangeException(nameof(settings), settings.FinishAllowance, "Finish allowance must be zero or positive.");

        if (!(double.IsFinite(settings.FinishFeed) && settings.FinishFeed >= 0))
            throw new ArgumentOutOfRangeException(nameof(settings), settings.FinishFeed, "Finish feed must be zero or positive.");

        if (!(double.IsFinite(settings.FinishPitch) && settings.FinishPitch >= 0))
            throw new ArgumentOutOfRangeException(nameof(settings), settings.FinishPitch, "Finish pitch must be zero or positive.");

        if (!(double.IsFinite(settings.StepOver) && settings.StepOver > 0 && settings.StepOver <= 0.5))
            throw new ArgumentOutOfRangeException(nameof(settings), settings.StepOver, "Step over must be more than 0 and at most 0.5 (a fraction of the cutter diameter).");

        double orbit = (settings.Diameter - tool.Diameter) / 2;

        if (orbit < 1e-3)
            throw new ArgumentException($"Hole Ø{settings.Diameter:0.##} mm must be larger than the cutter Ø{tool.Diameter:0.##} mm. Use Drill for holes the size of the cutter.", nameof(settings));

        if (settings.Depth > tool.StickOut)
            throw new ArgumentException($"Depth {settings.Depth:0.##} mm is more than the tool stick-out {tool.StickOut:0.##} mm.", nameof(settings));

        bool finish = settings.FinishAllowance > 0;
        double roughOrbit = orbit - settings.FinishAllowance;

        if (finish && roughOrbit < 1e-3)
            throw new ArgumentException(
                $"Finish allowance {settings.FinishAllowance:0.##} mm is too large: the roughed hole " +
                $"Ø{settings.Diameter - 2 * settings.FinishAllowance:0.##} mm must still be larger than the cutter Ø{tool.Diameter:0.##} mm.",
                nameof(settings));

        var heights = (settings.Heights ?? new()).Validate();
        double feed = settings.Feed > 0 ? settings.Feed : tool.Feed;
        double finishPitch = settings.FinishPitch > 0 ? settings.FinishPitch : settings.Pitch;
        double finishFeed = settings.FinishFeed > 0 ? settings.FinishFeed : feed;

        // Seen from above (looking down the tool axis), counter-clockwise about the hole normal is climb milling
        // for a clockwise spindle: the material is on the right of the travel direction.
        double direction = settings.Climb ? 1 : -1;
        double finishDirection = settings.FinishClimb ? 1 : -1;

        double drop = heights.Clearance + settings.Depth;
        var orbits = RoughingOrbits(finish ? roughOrbit : orbit, tool.Radius, settings.StepOver * tool.Diameter);

        var moves = new MoveList(tool);

        for (int i = 0; i < entries.Count; i++)
        {
            var entry = entries[i];

            if (!entry.IsValid)
                throw new ArgumentException($"Hole position {i} is invalid.", nameof(entries));

            // Tool plane at the hole centre on the surface, pointing into the material.
            var centre = ToolFrame.Create(entry.Origin, -entry.ZAxis, entry.XAxis);

            // Point at a radius and an angle (about the hole normal) and a height above the surface.
            Plane At(double radius, double angle, double height)
            {
                var point = entry.Origin
                    + radius * (Math.Cos(angle) * entry.XAxis + Math.Sin(angle) * entry.YAxis)
                    + height * entry.ZAxis;

                return ToolFrame.Create(point, -entry.ZAxis, entry.XAxis);
            }

            // Helix from the clearance height to the depth, one full turn at the bottom so the wall is cut to the
            // same depth all round, then to the centre.
            void Helix(double radius, double pitch, double turning, double speed)
            {
                int segments = SegmentsPerTurn(radius, settings.Tolerance);
                int turns = Math.Max(1, (int)Math.Ceiling(drop / pitch - 1e-9));
                int steps = turns * segments;

                for (int s = 1; s <= steps; s++)
                    moves.Cut(At(radius, turning * 2 * Math.PI * s / segments, heights.Clearance - drop * s / steps), speed);

                for (int s = 1; s <= segments; s++)
                    moves.Cut(At(radius, turning * 2 * Math.PI * s / segments, -settings.Depth), speed);

                moves.Cut(MoveList.Above(centre, -settings.Depth), speed);
            }

            moves.Rapid(MoveList.Above(At(orbits[0], 0, 0), heights.SafeHeight));

            for (int o = 0; o < orbits.Count; o++)
            {
                if (o > 0)
                {
                    moves.Retract(MoveList.Above(centre, heights.Clearance));
                }

                moves.Approach(At(orbits[o], 0, heights.Clearance));
                Helix(orbits[o], settings.Pitch, direction, feed);
            }

            if (finish)
            {
                moves.Retract(MoveList.Above(centre, heights.Clearance));
                moves.Approach(At(orbit, 0, heights.Clearance));
                Helix(orbit, finishPitch, finishDirection, finishFeed);
            }

            moves.Retract(MoveList.Above(centre, heights.SafeHeight));
        }

        return new(name, tool, moves.Moves);
    }

    /// <summary>
    /// Radii of the roughing helices, from the centre outwards. A helix leaves no core when its radius is at most the
    /// cutter radius, so one helix is enough up to that. Larger holes start with a helix at half the cutter radius and
    /// step out evenly to <paramref name="outer"/>, at most <paramref name="step"/> apart.
    /// </summary>
    public static IReadOnlyList<double> RoughingOrbits(double outer, double toolRadius, double step)
    {
        if (outer <= toolRadius + 1e-9)
            return [outer];

        double start = toolRadius / 2;
        int gaps = (int)Math.Ceiling((outer - start) / step - 1e-9);
        return [.. Enumerable.Range(0, gaps + 1).Select(i => start + (outer - start) * i / gaps)];
    }

    /// <summary>Segments per turn so the chord deviates at most <paramref name="tolerance"/> from a circle of radius <paramref name="radius"/>.</summary>
    internal static int SegmentsPerTurn(double radius, double tolerance)
    {
        if (tolerance >= radius)
            return MinSegments;

        double step = 2 * Math.Acos(1 - tolerance / radius);
        int segments = (int)Math.Ceiling(2 * Math.PI / step);
        return Math.Clamp(segments, MinSegments, MaxSegments);
    }

    static void Positive(double value, string name)
    {
        if (!(double.IsFinite(value) && value > 0))
            throw new ArgumentOutOfRangeException(nameof(value), value, $"{name} must be positive.");
    }
}
