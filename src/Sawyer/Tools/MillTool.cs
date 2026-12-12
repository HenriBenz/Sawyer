using System.Diagnostics;

namespace Sawyer;

public enum ToolShape { Flat, Ball, Bull, VBit }

/// <summary>
/// A milling cutter. Lengths in mm, feeds in mm/min, spindle speed in rpm.
/// The robot side of the tool (flange offset, mass) is the Robots tool; this class only describes the cutter.
/// </summary>
public sealed record MillTool
{
    public string Name { get; }
    public ToolShape Shape { get; }
    public double Diameter { get; }
    public double Radius => Diameter / 2;

    /// <summary>Length of the cutting edges.</summary>
    public double FluteLength { get; }

    /// <summary>Length from the collet to the tip; limits how deep the tool can reach.</summary>
    public double StickOut { get; }

    /// <summary>Corner radius: 0 for flat, the radius for ball, in between for bull nose.</summary>
    public double CornerRadius { get; }

    /// <summary>Included tip angle in degrees, used by V-bits only.</summary>
    public double TipAngle { get; }

    /// <summary>Cutting feed in mm/min.</summary>
    public double Feed { get; }

    /// <summary>Plunge feed in mm/min.</summary>
    public double PlungeFeed { get; }

    /// <summary>Spindle speed in rpm (informational: hand-set routers are not controlled by the program).</summary>
    public double Rpm { get; }

    /// <summary>Number of cutting edges.</summary>
    public int Flutes { get; }

    /// <summary>Chip thickness per cutting edge at the cutting feed in mm (feed / (rpm × flutes)); NaN without a spindle speed.</summary>
    public double ChipLoad => Rpm > 0 ? Feed / (Rpm * Flutes) : double.NaN;

    /// <summary>
    /// True when <paramref name="other"/> is the same physical cutter: same shape, size, stick-out and flutes.
    /// Name, feeds and spindle speed may differ (roughing and finishing with one bit at different feeds).
    /// </summary>
    public bool IsSameCutter(MillTool other) =>
        other is not null && Shape == other.Shape && Flutes == other.Flutes
        && Diameter == other.Diameter && FluteLength == other.FluteLength && StickOut == other.StickOut
        && CornerRadius == other.CornerRadius && TipAngle == other.TipAngle;

    /// <summary>Feed in mm/min that gives <paramref name="chipLoad"/> mm per cutting edge.</summary>
    public static double FeedFor(double rpm, int flutes, double chipLoad)
    {
        if (!(double.IsFinite(rpm) && rpm > 0))
            throw new ArgumentOutOfRangeException(nameof(rpm), rpm, "A feed from the chip load needs the spindle speed.");

        if (flutes < 1)
            throw new ArgumentOutOfRangeException(nameof(flutes), flutes, "A cutter has at least one flute.");

        if (!(double.IsFinite(chipLoad) && chipLoad > 0))
            throw new ArgumentOutOfRangeException(nameof(chipLoad), chipLoad, "Chip load must be positive.");

        return rpm * flutes * chipLoad;
    }

    public MillTool(string name, ToolShape shape, double diameter, double fluteLength, double stickOut,
        double feed, double plungeFeed, double rpm = 0, double cornerRadius = 0, double tipAngle = 90, int flutes = 2)
    {
        ArgumentException.ThrowIfNullOrWhiteSpace(name);

        if (!Enum.IsDefined(shape))
            throw new ArgumentOutOfRangeException(nameof(shape), shape, "Tool shape is invalid.");

        Name = name;
        Shape = shape;
        Diameter = Positive(diameter, nameof(diameter));
        FluteLength = Positive(fluteLength, nameof(fluteLength));
        StickOut = Positive(stickOut, nameof(stickOut));
        Feed = Positive(feed, nameof(feed));
        PlungeFeed = Positive(plungeFeed, nameof(plungeFeed));
        Rpm = NonNegative(rpm, nameof(rpm));
        Flutes = flutes >= 1 ? flutes : throw new ArgumentOutOfRangeException(nameof(flutes), flutes, "A cutter has at least one flute.");

        if (FluteLength > StickOut)
            throw new ArgumentException("Flute length can't be longer than the stick-out.", nameof(fluteLength));

        CornerRadius = shape switch
        {
            ToolShape.Flat => 0,
            ToolShape.Ball => Radius,
            ToolShape.Bull => cornerRadius > 0 && cornerRadius < Radius
                ? cornerRadius
                : throw new ArgumentOutOfRangeException(nameof(cornerRadius), cornerRadius, "A bull nose corner radius must be between 0 and the tool radius."),
            ToolShape.VBit => 0,
            _ => throw new UnreachableException()
        };

        TipAngle = shape == ToolShape.VBit
            ? (tipAngle > 0 && tipAngle < 180 ? tipAngle : throw new ArgumentOutOfRangeException(nameof(tipAngle), tipAngle, "The V-bit angle must be between 0 and 180 degrees."))
            : 180;
    }

    public override string ToString() => $"Mill tool ({Name}, {Shape} Ø{Diameter:0.##} mm, F{Feed:0})";

    static double Positive(double value, string name) =>
        double.IsFinite(value) && value > 0 ? value : throw new ArgumentOutOfRangeException(name, value, $"{name} must be a positive number.");

    static double NonNegative(double value, string name) =>
        double.IsFinite(value) && value >= 0 ? value : throw new ArgumentOutOfRangeException(name, value, $"{name} must be zero or positive.");
}
