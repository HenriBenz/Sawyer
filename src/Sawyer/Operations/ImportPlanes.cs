using Rhino.Geometry;

namespace Sawyer;

/// <param name="FlipToolAxis">Set when the incoming planes' Z axis points out of the material instead of from collet to tip.</param>
/// <param name="ApproachDistance">Distance along the tool axis for the approach before the first plane and the retract after the last, in mm.</param>
/// <param name="LinkDistance">
/// When two consecutive planes are further apart than this, the tool retracts, moves and plunges again instead of cutting across. 0 turns it off.
/// </param>
/// <param name="Feed">Cutting feed in mm/min; 0 uses the tool's feed.</param>
public sealed record ImportSettings(bool FlipToolAxis = false, double ApproachDistance = 20, double LinkDistance = 0, double Feed = 0);

/// <summary>
/// Turns an ordered list of tool planes from another CAM tool (Boring Beetle, Bark Beetle, a script) into a Sawyer toolpath,
/// so the robot-aware steps (tool roll, speeds, Robots output) can be applied to it.
/// </summary>
public static class ImportPlanes
{
    public static MillToolpath Create(IReadOnlyList<Plane> planes, MillTool tool, ImportSettings settings, string name = "Imported")
    {
        ArgumentNullException.ThrowIfNull(tool);
        ArgumentNullException.ThrowIfNull(settings);

        if (planes.Count == 0)
            throw new ArgumentException("No planes.", nameof(planes));

        if (!(double.IsFinite(settings.ApproachDistance) && settings.ApproachDistance > 0))
            throw new ArgumentOutOfRangeException(nameof(settings), settings.ApproachDistance, "Approach distance must be positive.");

        if (!(double.IsFinite(settings.LinkDistance) && settings.LinkDistance >= 0))
            throw new ArgumentOutOfRangeException(nameof(settings), settings.LinkDistance, "Link distance must be zero or positive.");

        if (!(double.IsFinite(settings.Feed) && settings.Feed >= 0))
            throw new ArgumentOutOfRangeException(nameof(settings), settings.Feed, "Feed must be zero or positive.");

        double feed = settings.Feed > 0 ? settings.Feed : tool.Feed;
        var toolPlanes = new Plane[planes.Count];

        for (int i = 0; i < planes.Count; i++)
        {
            var plane = planes[i];

            if (!plane.IsValid)
                throw new ArgumentException($"Plane {i} is invalid.", nameof(planes));

            toolPlanes[i] = settings.FlipToolAxis ? ToolFrame.FlipToolAxis(plane) : plane;
        }

        var moves = new MoveList(tool);
        double away = settings.ApproachDistance;

        moves.Rapid(MoveList.Above(toolPlanes[0], away));
        moves.Plunge(toolPlanes[0]);

        for (int i = 1; i < toolPlanes.Length; i++)
        {
            var previous = toolPlanes[i - 1];
            var current = toolPlanes[i];

            if (settings.LinkDistance > 0 && previous.Origin.DistanceTo(current.Origin) > settings.LinkDistance)
            {
                moves.Retract(MoveList.Above(previous, away));
                moves.Rapid(MoveList.Above(current, away));
                moves.Plunge(current);
                continue;
            }

            moves.Cut(current, feed);
        }

        moves.Retract(MoveList.Above(toolPlanes[^1], away));
        return new(name, tool, moves.Moves);
    }
}
