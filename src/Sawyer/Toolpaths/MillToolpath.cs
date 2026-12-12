using Rhino.Geometry;

namespace Sawyer;

/// <summary>
/// An ordered list of tool positions for one cutter. Immutable.
/// </summary>
public sealed class MillToolpath
{
    readonly MillMove[] _moves;

    public string Name { get; }
    public MillTool Tool { get; }
    public IReadOnlyList<MillMove> Moves => _moves;
    public int Count => _moves.Length;

    public MillToolpath(string name, MillTool tool, IEnumerable<MillMove> moves)
    {
        ArgumentException.ThrowIfNullOrWhiteSpace(name);
        ArgumentNullException.ThrowIfNull(tool);

        Name = name;
        Tool = tool;
        _moves = [.. moves];

        for (int i = 0; i < _moves.Length; i++)
        {
            var move = _moves[i];

            if (!move.Plane.IsValid)
                throw new ArgumentException($"Move {i} has an invalid plane.", nameof(moves));

            if (move.IsFeedMove ? !(double.IsFinite(move.Feed) && move.Feed > 0) : move.Feed != 0)
                throw new ArgumentException($"Move {i} ({move.Kind}) has an invalid feed of {move.Feed}.", nameof(moves));
        }
    }

    public MillToolpath WithMoves(IEnumerable<MillMove> moves) => new(Name, Tool, moves);

    /// <summary>
    /// Joins toolpaths that use the same cutter; the feeds may differ, each move carries its own. Each toolpath is expected to start and end at a safe position,
    /// which all Sawyer operations do; the move between them is a straight line.
    /// </summary>
    public static MillToolpath Join(IReadOnlyList<MillToolpath> toolpaths, string? name = null)
    {
        if (toolpaths.Count == 0)
            throw new ArgumentException("No toolpaths to join.", nameof(toolpaths));

        var tool = toolpaths[0].Tool;

        for (int i = 1; i < toolpaths.Count; i++)
        {
            if (!tool.IsSameCutter(toolpaths[i].Tool))
                throw new ArgumentException($"Toolpath {i} uses a different tool ({toolpaths[i].Tool.Name}). Tool changes are not supported yet.", nameof(toolpaths));
        }

        return new(name ?? string.Join(" + ", toolpaths.Select(t => t.Name)), tool, toolpaths.SelectMany(t => t.Moves));
    }

    /// <summary>Total length of the feed moves in mm.</summary>
    public double CutLength => SumLength(feedOnly: true);

    /// <summary>Total length of all moves in mm.</summary>
    public double TotalLength => SumLength(feedOnly: false);

    /// <summary>Estimated cutting time in minutes, counting feed moves only (rapids depend on the robot).</summary>
    public double FeedMinutes
    {
        get
        {
            double minutes = 0;

            for (int i = 1; i < _moves.Length; i++)
            {
                if (_moves[i].IsFeedMove)
                    minutes += _moves[i - 1].Tip.DistanceTo(_moves[i].Tip) / _moves[i].Feed;
            }

            return minutes;
        }
    }

    double SumLength(bool feedOnly)
    {
        double length = 0;

        for (int i = 1; i < _moves.Length; i++)
        {
            if (!feedOnly || _moves[i].IsFeedMove)
                length += _moves[i - 1].Tip.DistanceTo(_moves[i].Tip);
        }

        return length;
    }

    public Polyline ToPolyline() => new(_moves.Select(m => m.Tip));

    public override string ToString() => $"Mill toolpath ({Name}, {Count} moves, {Tool.Name})";
}
