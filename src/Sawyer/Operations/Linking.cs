using Rhino.Geometry;

namespace Sawyer;

/// <summary>Heights shared by the operations, measured along the tool axis away from the material.</summary>
/// <param name="SafeHeight">Above the top of the material for rapid moves between features. Must clear clamps and stock.</param>
/// <param name="Clearance">Above the top of the material where the feed moves start and end.</param>
public sealed record Heights(double SafeHeight = 20, double Clearance = 2)
{
    public Heights Validate()
    {
        if (!(double.IsFinite(Clearance) && Clearance >= 0))
            throw new ArgumentOutOfRangeException(nameof(Clearance), Clearance, "Clearance must be zero or positive.");

        if (!(double.IsFinite(SafeHeight) && SafeHeight > Clearance))
            throw new ArgumentOutOfRangeException(nameof(SafeHeight), SafeHeight, "Safe height must be larger than the clearance.");

        return this;
    }
}

/// <summary>Collects moves for an operation.</summary>
sealed class MoveList
{
    readonly List<MillMove> _moves = [];
    readonly MillTool _tool;

    public MoveList(MillTool tool) => _tool = tool;

    public IReadOnlyList<MillMove> Moves => _moves;
    public Plane? Last => _moves.Count > 0 ? _moves[^1].Plane : null;

    public void Rapid(Plane plane) => Add(plane, MoveKind.Rapid, 0);
    public void Approach(Plane plane) => Add(plane, MoveKind.Approach, 0);
    public void Retract(Plane plane) => Add(plane, MoveKind.Retract, 0);
    public void Plunge(Plane plane) => Add(plane, MoveKind.Plunge, _tool.PlungeFeed);
    public void Cut(Plane plane) => Add(plane, MoveKind.Cut, _tool.Feed);
    public void Cut(Plane plane, double feed) => Add(plane, MoveKind.Cut, feed);

    void Add(Plane plane, MoveKind kind, double feed)
    {
        // Skip zero-length moves; they only add robot targets without moving.
        if (_moves.Count > 0 && _moves[^1].Plane.Origin.DistanceTo(plane.Origin) < 1e-6 && _moves[^1].Plane.ZAxis * plane.ZAxis > 1 - 1e-9)
        {
            if (_moves[^1].Kind == kind)
                return;
        }

        _moves.Add(new(plane, kind, feed));
    }

    /// <summary>The plane moved by <paramref name="distance"/> against the tool axis (away from the material).</summary>
    public static Plane Above(Plane plane, double distance)
    {
        var moved = plane;
        moved.Origin = plane.Origin - plane.ZAxis * distance;
        return moved;
    }
}
