// Run 4 of #4466, not for merge: fills every boundary loop of a mesh with AutoHoleFill at its defaults, and says per hole what it did.
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Linq;
using System.Reflection;
using g3;
using gs;
class P {
    // every public settable field and property of the object used is compared with a freshly constructed one (#4466); nothing is registered
    static int Differences(object used, object fresh)
    {
        const BindingFlags all = BindingFlags.Public | BindingFlags.Instance;
        var settings = used.GetType().GetFields(all).Where(f => !f.IsInitOnly).Select(f => (f.Name, Get: (Func<object, object>)f.GetValue))
            .Concat(used.GetType().GetProperties(all).Where(q => q.CanWrite && q.CanRead && q.GetSetMethod() != null && q.GetIndexParameters().Length == 0)
                .Select(q => (q.Name, Get: (Func<object, object>)q.GetValue))).ToList();
        if (settings.Count == 0) throw new InvalidOperationException("no settings found to compare");
        int n = 0;
        foreach (var (name, get) in settings) {
            object a = get(used), b = get(fresh);
            if (Equals(a, b) || a is System.Collections.IEnumerable x && b is System.Collections.IEnumerable y && x.Cast<object>().SequenceEqual(y.Cast<object>())) continue;
            if (a != null && b != null && !a.GetType().IsValueType && a is not string && (name == "Mesh" || name == "FillLoop")) continue;
            Console.Error.WriteLine($"setting differs from the default: {name} = {a ?? "null"}, default {b ?? "null"}");
            ++n;
        }
        return n;
    }

    static int Main(string[] a) {
        var read = StandardMeshReader.ReadMergedMesh(a[0]);
        new MergeCoincidentEdges(read).Apply();
        var mesh = new DMesh3(read, true);
        var loops = new MeshBoundaryLoops(mesh, false);
        loops.Compute();
        int failed = 0;
        var holes = new List<string>();
        foreach (var loop in loops) {
            var fill = new AutoHoleFill(mesh, loop);
            if (Differences(fill, new AutoHoleFill(mesh, loop)) > 0) return 4;
            var sw = Stopwatch.StartNew();
            bool ok = fill.Apply();
            if (!ok) ++failed;
            holes.Add($"{{\"rim\":{loop.Vertices.Length},\"ok\":{(ok ? "true" : "false")},\"used\":\"{fill.UsedFill}\",\"rise\":{(double.IsFinite(fill.FillRise) ? fill.FillRise.ToString("R", System.Globalization.CultureInfo.InvariantCulture) : "null")},\"ms\":{sw.ElapsedMilliseconds}}}");
        }
        Console.WriteLine($"{{\"holes\":[{string.Join(",", holes)}]}}");
        if (failed > 0) return 2;
        var result = StandardMeshWriter.WriteMesh(a[1], mesh, new WriteOptions { RealPrecisionDigits = 17 });
        return result.code == IOCode.Ok ? 0 : 3;
    }
}
