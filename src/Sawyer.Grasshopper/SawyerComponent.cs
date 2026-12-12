using System.Drawing;
using Grasshopper.Kernel;

namespace Sawyer.Grasshopper;

/// <summary>
/// Base for Sawyer components: shared category, icons by class name, and exceptions turned into runtime errors.
/// </summary>
public abstract class SawyerComponent(string name, string nickname, string description, string subCategory)
    : GH_Component(name, nickname, description, "Sawyer", subCategory)
{
    protected override Bitmap? Icon => Icons.Get(GetType().Name);

    protected sealed override void SolveInstance(IGH_DataAccess da)
    {
        try
        {
            Solve(da);
        }
        catch (Exception e) when (e is ArgumentException or InvalidOperationException or NotSupportedException)
        {
            AddRuntimeMessage(GH_RuntimeMessageLevel.Error, ErrorText.Clean(e));
        }
    }

    protected abstract void Solve(IGH_DataAccess da);

    protected T Get<T>(IGH_DataAccess da, int index)
    {
        T value = default!;

        if (!da.GetData(index, ref value))
            throw new ArgumentException($"Input '{Params.Input[index].Name}' is missing.");

        return value;
    }

    protected T GetOptional<T>(IGH_DataAccess da, int index, T fallback)
    {
        T value = default!;
        return da.GetData(index, ref value) ? value : fallback;
    }

    protected List<T> GetList<T>(IGH_DataAccess da, int index)
    {
        List<T> values = [];

        if (!da.GetDataList(index, values) || values.Count == 0)
            throw new ArgumentException($"Input '{Params.Input[index].Name}' is empty.");

        return values;
    }
}
