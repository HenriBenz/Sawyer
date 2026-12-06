using System.Drawing;
using Grasshopper.Kernel;

namespace Sawyer.Grasshopper;

public sealed class SawyerInfo : GH_AssemblyInfo
{
    public override string Name => "Sawyer";
    public override string Description => "Open-source, robot-aware milling toolpaths for Grasshopper and Robots.";
    public override Guid Id => new("3e43988f-e7af-4222-9bc7-08f2f58b07b9");
    public override string AuthorName => "Hendrik Benz";
    public override string AuthorContact => "https://github.com/HenriBenz/Sawyer";
    public override string Version => typeof(SawyerInfo).Assembly.GetName().Version?.ToString(3) ?? "0.1.0";
    public override GH_LibraryLicense License => GH_LibraryLicense.opensource;
    public override Bitmap? Icon => Icons.Get("Sawyer");
}

/// <summary>Loads the embedded 24 px icons by name.</summary>
static class Icons
{
    public static Bitmap? Get(string name)
    {
        var assembly = typeof(Icons).Assembly;
        var resource = assembly.GetManifestResourceNames().FirstOrDefault(n => n.EndsWith($".{name}.png", StringComparison.Ordinal));

        if (resource is null)
            return null;

        using var stream = assembly.GetManifestResourceStream(resource);
        return stream is null ? null : new Bitmap(stream);
    }
}

/// <summary>
/// Grasshopper may load Sawyer before Robots (e.g. the Libraries folder before Rhino packages). Sawyer's robot components
/// need Robots' assemblies when they are created, so this finds them in the package folders if they aren't loaded yet.
/// </summary>
public sealed class SawyerPriority : GH_AssemblyPriority
{
    static readonly string[] RobotsAssemblies = ["Robots", "Robots.Grasshopper"];

    public override GH_LoadingInstruction PriorityLoad()
    {
        AppDomain.CurrentDomain.AssemblyResolve += (_, args) =>
        {
            var name = new System.Reflection.AssemblyName(args.Name).Name;

            if (name is null || !RobotsAssemblies.Contains(name))
                return null;

            var loaded = AppDomain.CurrentDomain.GetAssemblies().FirstOrDefault(a => a.GetName().Name == name);

            if (loaded is not null)
                return loaded;

            string file = name == "Robots" ? "Robots.dll" : "Robots.gha";
            var path = PackageFolders().Select(folder => Path.Combine(folder, file)).FirstOrDefault(File.Exists);
            return path is null ? null : System.Reflection.Assembly.LoadFrom(path);
        };

        var tab = Icons.Get("SawyerTab");
        if (tab is not null)
            global::Grasshopper.Instances.ComponentServer.AddCategoryIcon("Sawyer", tab);
        global::Grasshopper.Instances.ComponentServer.AddCategorySymbolName("Sawyer", 'S');

        return GH_LoadingInstruction.Proceed;
    }

    /// <summary>Installed Robots package versions, newest first (per-user before machine-wide).</summary>
    static IEnumerable<string> PackageFolders()
    {
        var roots = new[] { Environment.SpecialFolder.ApplicationData, Environment.SpecialFolder.CommonApplicationData }
            .Select(f => Path.Combine(Environment.GetFolderPath(f), "McNeel", "Rhinoceros", "packages", "8.0", "Robots"))
            .Where(Directory.Exists);

        foreach (var root in roots)
        {
            var versions = Directory.GetDirectories(root)
                .Select(d => (Path: d, Version: Version.TryParse(Path.GetFileName(d).Split('-')[0], out var v) ? v : new Version(0, 0)))
                .OrderByDescending(d => d.Version);

            foreach (var version in versions)
                yield return version.Path;
        }
    }
}
