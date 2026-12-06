using Rhino.Geometry;

namespace Sawyer;

/// <param name="StepDegrees">Spacing of the roll angles that are tried, in degrees.</param>
/// <param name="LimitMargin">Joints closer than this to a limit are penalised, in degrees.</param>
/// <param name="WristMargin">The wrist joint (A5) closer than this to zero is penalised, in degrees.</param>
/// <param name="MaxJointStep">A joint moving more than this between two feed moves counts as a jump, in degrees.</param>
/// <param name="Configuration">Robot configuration to keep; null picks the one that works best at the start.</param>
/// <param name="MinRotation">Smallest allowed rotation relative to the incoming plane's X axis, in degrees (e.g. to keep a cable or hose on one side).</param>
/// <param name="MaxRotation">Largest allowed rotation, in degrees.</param>
/// <param name="Parallel">Solve the inverse kinematics on all cores (the kinematics must be thread-safe).</param>
/// <param name="JointLimits">
/// Optional tighter limits per joint in degrees (null entries keep the robot's range). Use them to keep the spindle cable
/// or a dust hose from winding up, e.g. A6 within ±90° of the position where the cable hangs freely.
/// </param>
public sealed record RotationSettings(
    double StepDegrees = 10,
    double LimitMargin = 15,
    double WristMargin = 10,
    double MaxJointStep = 30,
    int? Configuration = null,
    double MinRotation = -180,
    double MaxRotation = 180,
    bool Parallel = true,
    IReadOnlyList<Interval?>? JointLimits = null);

/// <param name="Move">Index of the move in the toolpath.</param>
public readonly record struct RotationIssue(int Move, string Message)
{
    public override string ToString() => $"Move {Move}: {Message}";
}

public sealed class RotationResult
{
    /// <summary>The toolpath with each plane rotated about its tool axis.</summary>
    public required MillToolpath Toolpath { get; init; }

    /// <summary>Chosen rotation per move relative to the incoming plane, in degrees.</summary>
    public required double[] Rotations { get; init; }

    /// <summary>Joint angles per move in degrees (controller convention, with wrist windings resolved); null where unreachable.</summary>
    public required double[]?[] Joints { get; init; }

    public required int Configuration { get; init; }
    public required IReadOnlyList<RotationIssue> Issues { get; init; }

    /// <summary>Smallest distance of any joint to its limit along the path, in degrees.</summary>
    public required double MinLimitMargin { get; init; }

    /// <summary>Smallest absolute wrist angle along the path, in degrees (NaN without a wrist joint).</summary>
    public required double MinWristAngle { get; init; }

    /// <summary>Largest joint change between two feed moves, in degrees.</summary>
    public required double MaxFeedJointStep { get; init; }

    public int UnreachableCount => Joints.Count(j => j is null);

    /// <summary>Smallest and largest value of each joint along the path, in degrees (shows how far A4/A6 wind a cable).</summary>
    public Interval[] JointUsage
    {
        get
        {
            var reached = Joints.OfType<double[]>().ToArray();

            if (reached.Length == 0)
                return [];

            return [.. Enumerable.Range(0, reached[0].Length).Select(j => new Interval(reached.Min(q => q[j]), reached.Max(q => q[j])))];
        }
    }

    public string Summary()
    {
        var lines = new List<string>
        {
            UnreachableCount == 0 ? "All moves reachable." : $"{UnreachableCount} of {Joints.Length} moves unreachable.",
            $"Closest joint to a limit: {MinLimitMargin:0.#}°.",
        };

        if (!double.IsNaN(MinWristAngle))
            lines.Add($"Smallest wrist angle: {MinWristAngle:0.#}°.");

        lines.Add($"Largest joint step while cutting: {MaxFeedJointStep:0.#}°.");

        if (JointUsage is { Length: > 0 } usage)
            lines.Add("Joints used: " + string.Join(", ", usage.Select((r, j) => $"A{j + 1} {r.T0:0}..{r.T1:0}°")) + ".");

        lines.Add(Issues.Count == 0 ? "No issues." : $"{Issues.Count} issue(s).");
        return string.Join(Environment.NewLine, lines);
    }
}

/// <summary>
/// The six-axis part of robot milling. A round cutter cuts the same at any rotation about its own axis, which leaves
/// the robot one free degree of freedom. This picks that rotation for every move, looking at the whole toolpath at
/// once (dynamic programming), so that joints stay away from their limits and the wrist singularity, joint motion
/// stays small and the configuration never flips.
/// </summary>
public static class ToolRoll
{
    const double LimitWeight = 10;
    const double WristWeight = 10;
    const double JointStepScale = 10;
    const double LinkingFactor = 0.2;
    const double JumpPenalty = 100;

    public static RotationResult Optimize(MillToolpath toolpath, IRobotKinematics kinematics, RotationSettings settings)
    {
        ArgumentNullException.ThrowIfNull(toolpath);
        ArgumentNullException.ThrowIfNull(kinematics);
        ArgumentNullException.ThrowIfNull(settings);

        if (toolpath.Count == 0)
            throw new ArgumentException("The toolpath has no moves.", nameof(toolpath));

        var ranges = EffectiveRanges(kinematics.JointRanges, settings.JointLimits);
        var rotations = Candidates(settings);
        var moves = toolpath.Moves;
        int n = moves.Count, k = rotations.Length;

        int configuration = settings.Configuration ?? PickConfiguration(moves, rotations, kinematics);

        // Inverse kinematics for every move and every candidate rotation.
        var solutions = new double[]?[n][];
        var errors = new string?[n];

        // This is most of the work, and every entry is independent, so it runs in parallel.
        void SolveMove(int i)
        {
            solutions[i] = new double[]?[k];

            for (int c = 0; c < k; c++)
            {
                var plane = ToolFrame.RotateAboutToolAxis(moves[i].Plane, ToRadians(rotations[c]));
                var result = kinematics.Solve(plane, configuration);

                if (result.IsValid && result.Configuration == configuration)
                    solutions[i][c] = result.Joints;
                else
                    errors[i] ??= result.Error ?? "Configuration change needed.";
            }
        }

        if (settings.Parallel)
            System.Threading.Tasks.Parallel.For(0, n, SolveMove);
        else
            for (int i = 0; i < n; i++)
                SolveMove(i);

        // Dynamic programming over (move, rotation).
        var cost = new double[n][];
        var back = new int[n][];
        var joints = new double[]?[n][];
        int previous = -1;

        // Scratch buffer for the unwrapped joints of one transition; copied only when it wins.
        var q = new double[ranges.Length];

        for (int i = 0; i < n; i++)
        {
            cost[i] = Enumerable.Repeat(double.PositiveInfinity, k).ToArray();
            back[i] = Enumerable.Repeat(-1, k).ToArray();
            joints[i] = new double[]?[k];

            for (int c = 0; c < k; c++)
            {
                if (solutions[i][c] is not { } raw)
                    continue;

                if (previous < 0)
                {
                    if (!TryUnwrap(raw, null, ranges, q))
                        continue;

                    cost[i][c] = NodeCost(q, ranges, kinematics.WristJoint, settings);
                    joints[i][c] = [.. q];
                    continue;
                }

                double best = double.PositiveInfinity;
                int bestFrom = -1;
                double[]? bestJoints = null;

                for (int p = 0; p < k; p++)
                {
                    if (joints[previous][p] is not { } qp || double.IsPositiveInfinity(cost[previous][p]))
                        continue;

                    if (!TryUnwrap(raw, qp, ranges, q))
                        continue;

                    double total = cost[previous][p]
                        + NodeCost(q, ranges, kinematics.WristJoint, settings)
                        + TransitionCost(q, qp, moves[i], settings);

                    if (total < best)
                    {
                        best = total;
                        bestFrom = p;
                        bestJoints ??= new double[q.Length];
                        q.CopyTo(bestJoints, 0);
                    }
                }

                cost[i][c] = best;
                back[i][c] = bestFrom;
                joints[i][c] = bestJoints;
            }

            if (cost[i].Any(double.IsFinite))
                previous = i;
            else
                errors[i] ??= "Out of joint range at every roll angle.";
        }

        if (previous < 0)
            throw new InvalidOperationException($"No move of the toolpath can be reached. First error: {errors.FirstOrDefault(e => e is not null) ?? "unknown"}");

        // Walk back from the cheapest end state.
        var chosen = new int[n];
        Array.Fill(chosen, -1);
        int state = ArgMin(cost[previous]);

        for (int i = previous; i >= 0; i--)
        {
            // Unreachable moves have no state; back pointers jump over them to the last reachable move.
            if (!cost[i].Any(double.IsFinite))
                continue;

            chosen[i] = state;
            int before = back[i][state];

            if (before < 0)
                break;

            state = before;
        }

        return BuildResult(toolpath, rotations, chosen, joints, errors, ranges, kinematics.WristJoint, configuration, settings);
    }

    static RotationResult BuildResult(MillToolpath toolpath, double[] rotations, int[] chosen, double[]?[][] joints, string?[] errors,
        Interval[] ranges, int wrist, int configuration, RotationSettings settings)
    {
        int n = chosen.Length;
        var moves = toolpath.Moves;
        var angles = new double[n];
        var finalJoints = new double[]?[n];
        var issues = new List<RotationIssue>();
        double lastAngle = rotations[chosen.First(c => c >= 0)];
        double minMargin = double.PositiveInfinity, minWrist = double.PositiveInfinity, maxStep = 0;
        double[]? last = null;

        for (int i = 0; i < n; i++)
        {
            if (chosen[i] < 0)
            {
                angles[i] = lastAngle;
                issues.Add(new(i, $"Unreachable: {errors[i] ?? "no solution"}"));
                continue;
            }

            angles[i] = lastAngle = rotations[chosen[i]];
            var q = joints[i][chosen[i]]!;
            finalJoints[i] = q;

            var (margin, joint) = LimitMargin(q, ranges);
            minMargin = Math.Min(minMargin, margin);

            if (margin < settings.LimitMargin / 2)
                issues.Add(new(i, $"A{joint + 1} is {margin:0.#}° from its limit."));

            if (wrist >= 0)
            {
                double w = Math.Abs(q[wrist]);
                minWrist = Math.Min(minWrist, w);

                if (w < settings.WristMargin / 2)
                    issues.Add(new(i, $"A{wrist + 1} at {q[wrist]:0.#}°, close to the wrist singularity."));
            }

            if (last is not null && moves[i].IsFeedMove)
            {
                var (step, stepJoint) = MaxStep(q, last);
                maxStep = Math.Max(maxStep, step);

                if (step > settings.MaxJointStep)
                    issues.Add(new(i, $"A{stepJoint + 1} jumps {step:0}° while cutting."));
            }

            last = q;
        }

        var rotated = moves.Select((m, i) => m.WithPlane(ToolFrame.RotateAboutToolAxis(m.Plane, ToRadians(angles[i]))));

        return new()
        {
            Toolpath = toolpath.WithMoves(rotated),
            Rotations = angles,
            Joints = finalJoints,
            Configuration = configuration,
            Issues = issues,
            MinLimitMargin = double.IsPositiveInfinity(minMargin) ? double.NaN : minMargin,
            MinWristAngle = wrist >= 0 && !double.IsPositiveInfinity(minWrist) ? minWrist : double.NaN,
            MaxFeedJointStep = maxStep
        };
    }

    /// <summary>The robot's joint ranges narrowed by the user's limits.</summary>
    internal static Interval[] EffectiveRanges(IReadOnlyList<Interval> robot, IReadOnlyList<Interval?>? limits)
    {
        var ranges = robot.ToArray();

        if (limits is null)
            return ranges;

        if (limits.Count > ranges.Length)
            throw new ArgumentException($"{limits.Count} joint limits given, but the robot has {ranges.Length} joints.", nameof(limits));

        for (int j = 0; j < limits.Count; j++)
        {
            if (limits[j] is not { } limit)
                continue;

            double low = Math.Max(ranges[j].T0, Math.Min(limit.T0, limit.T1));
            double high = Math.Min(ranges[j].T1, Math.Max(limit.T0, limit.T1));

            if (!(low < high))
                throw new ArgumentException($"The limit for A{j + 1} ({limit.T0:0.#}° to {limit.T1:0.#}°) doesn't overlap the robot's range ({ranges[j].T0:0.#}° to {ranges[j].T1:0.#}°).", nameof(limits));

            ranges[j] = new Interval(low, high);
        }

        return ranges;
    }

    internal static double[] Candidates(RotationSettings settings)
    {
        if (!(double.IsFinite(settings.StepDegrees) && settings.StepDegrees > 0 && settings.StepDegrees <= 90))
            throw new ArgumentOutOfRangeException(nameof(settings), settings.StepDegrees, "Rotation step must be between 0 and 90 degrees.");

        if (!(settings.LimitMargin >= 0 && settings.WristMargin >= 0 && settings.MaxJointStep > 0))
            throw new ArgumentOutOfRangeException(nameof(settings), "Margins must be zero or positive and the joint step positive.");

        double min = settings.MinRotation, max = settings.MaxRotation;

        if (!(double.IsFinite(min) && double.IsFinite(max) && min <= max && max - min <= 360))
            throw new ArgumentOutOfRangeException(nameof(settings), "Rotation range must satisfy min <= max and span at most 360 degrees.");

        bool fullCircle = max - min > 360 - 1e-9;
        var list = new List<double>();

        for (double a = min; fullCircle ? a < max - 1e-9 : a <= max + 1e-9; a += settings.StepDegrees)
            list.Add(a);

        return [.. list];
    }

    static int PickConfiguration(IReadOnlyList<MillMove> moves, double[] rotations, IRobotKinematics kinematics)
    {
        // The configuration that reaches the first reachable move with the most rotations.
        for (int i = 0; i < moves.Count; i++)
        {
            var counts = new Dictionary<int, int>();

            foreach (double angle in rotations)
            {
                var result = kinematics.Solve(ToolFrame.RotateAboutToolAxis(moves[i].Plane, ToRadians(angle)), null);

                if (result.IsValid)
                    counts[result.Configuration] = counts.GetValueOrDefault(result.Configuration) + 1;
            }

            if (counts.Count > 0)
                return counts.MaxBy(c => c.Value).Key;
        }

        throw new InvalidOperationException("No move of the toolpath can be reached at any roll angle about the tool axis.");
    }

    /// <summary>
    /// Picks the winding of each joint (value ± 360°) that lies in its range and is closest to the previous value
    /// (or to the middle of the range when there is none). Null when a joint can't be brought into range.
    /// </summary>
    internal static double[]? Unwrap(double[] raw, double[]? previous, Interval[] ranges)
    {
        var q = new double[raw.Length];
        return TryUnwrap(raw, previous, ranges, q) ? q : null;
    }

    /// <summary><see cref="Unwrap"/> into a caller's buffer, without allocating.</summary>
    static bool TryUnwrap(double[] raw, double[]? previous, Interval[] ranges, double[] q)
    {
        if (raw.Length != ranges.Length)
            throw new InvalidOperationException($"The kinematics returned {raw.Length} joints but has {ranges.Length} ranges.");

        for (int j = 0; j < raw.Length; j++)
        {
            var range = ranges[j];
            double reference = previous?[j] ?? range.Mid;
            double best = double.NaN;

            for (int turn = -2; turn <= 2; turn++)
            {
                double value = raw[j] + turn * 360;

                if (value < range.T0 - 1e-9 || value > range.T1 + 1e-9)
                    continue;

                if (double.IsNaN(best) || Math.Abs(value - reference) < Math.Abs(best - reference))
                    best = value;
            }

            if (double.IsNaN(best))
                return false;

            q[j] = best;
        }

        return true;
    }

    static double NodeCost(double[] q, Interval[] ranges, int wrist, RotationSettings settings)
    {
        double cost = 0;

        if (settings.LimitMargin > 0)
        {
            for (int j = 0; j < q.Length; j++)
            {
                double margin = Math.Min(q[j] - ranges[j].T0, ranges[j].T1 - q[j]);

                if (margin < settings.LimitMargin)
                    cost += LimitWeight * Square((settings.LimitMargin - margin) / settings.LimitMargin);
            }
        }

        if (wrist >= 0 && settings.WristMargin > 0)
        {
            double w = Math.Abs(q[wrist]);

            if (w < settings.WristMargin)
                cost += WristWeight * Square((settings.WristMargin - w) / settings.WristMargin);
        }

        return cost;
    }

    static double TransitionCost(double[] q, double[] previous, MillMove move, RotationSettings settings)
    {
        double sum = 0, max = 0;

        for (int j = 0; j < q.Length; j++)
        {
            double step = Math.Abs(q[j] - previous[j]);
            sum += Square(step / JointStepScale);
            max = Math.Max(max, step);
        }

        if (!move.IsFeedMove)
            return sum * LinkingFactor;

        return max > settings.MaxJointStep
            ? sum + JumpPenalty * Square(max / settings.MaxJointStep)
            : sum;
    }

    static (double Margin, int Joint) LimitMargin(double[] q, Interval[] ranges)
    {
        double min = double.PositiveInfinity;
        int joint = -1;

        for (int j = 0; j < q.Length; j++)
        {
            double margin = Math.Min(q[j] - ranges[j].T0, ranges[j].T1 - q[j]);

            if (margin < min)
                (min, joint) = (margin, j);
        }

        return (min, joint);
    }

    static (double Step, int Joint) MaxStep(double[] q, double[] previous)
    {
        double max = 0;
        int joint = 0;

        for (int j = 0; j < q.Length; j++)
        {
            double step = Math.Abs(q[j] - previous[j]);

            if (step > max)
                (max, joint) = (step, j);
        }

        return (max, joint);
    }

    static int ArgMin(double[] values)
    {
        int index = 0;

        for (int i = 1; i < values.Length; i++)
        {
            if (values[i] < values[index])
                index = i;
        }

        return index;
    }

    static double Square(double x) => x * x;
    static double ToRadians(double degrees) => degrees * Math.PI / 180;
}
