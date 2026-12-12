using System.Text.RegularExpressions;

namespace Sawyer;

/// <summary>Turns exceptions into messages fit for the canvas.</summary>
public static partial class ErrorText
{
    [GeneratedRegex(@"\s*\(Parameter '[^']*'\)|\r?\nActual value was [^\r\n]*\.?")]
    private static partial Regex Noise();

    /// <summary>The exception's message without the .NET suffixes "(Parameter 'x')" and "Actual value was y".</summary>
    public static string Clean(Exception e) => Noise().Replace(e.Message, "").Trim();
}
