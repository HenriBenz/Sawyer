using NUnit.Framework;

namespace Sawyer.Tests;

/// <summary>Starts a headless Rhino 8 once for all tests (path in Rhino.Testing.Configs.xml).</summary>
[SetUpFixture]
public sealed class SetupFixture : Rhino.Testing.Fixtures.RhinoSetupFixture
{
}
