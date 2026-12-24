using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Globalization;
using System.IO;
using System.Linq;
using g3;
using gs;

class Program
{
    // usage: AutoRigProbe figure.obj [figure.joints]   (the joints file holds "Name x y z" lines, the known answer)
    static int Main(string[] args)
    {
        var ci = CultureInfo.InvariantCulture;
        CultureInfo.CurrentCulture = ci;
        var builder = new DMesh3Builder();
        new StandardMeshReader { MeshBuilder = builder }.Read(args[0], ReadOptions.Defaults);
        var input = new DMesh3();
        foreach (var part in builder.Meshes) MeshEditor.Append(input, part);
        double h = input.CachedBounds.Depth;

        var clock = Stopwatch.StartNew();
        var solid = new MeshWindingNumberSolidify(input) { Method = MeshWindingNumberSolidify.Methods.MarchingCubes, CellSize = h / 160 };
        if (!solid.Compute()) { Console.WriteLine("solidify failed " + solid.ResultReason); return 1; }
        var body = solid.Result;
        var cc = new MeshConnectedComponents(body);
        cc.FindConnectedT();
        int components = cc.Count;
        if (components > 1) body = new DSubmesh3(body, cc.Components[cc.LargestByCount].Indices).SubMesh;
        long wrapped = clock.ElapsedMilliseconds;

        var rig = new FigureRig();
        bool ok = rig.Compute(body);
        Console.WriteLine($"{Path.GetFileNameWithoutExtension(args[0])}: triangles {input.TriangleCount} -> {body.TriangleCount}, components {components}, solidify {wrapped} ms, total {clock.ElapsedMilliseconds} ms, {(ok ? "ok" : "FAILED")}; {string.Join("; ", rig.Notes)}");
        if (args.Length < 2) return ok ? 0 : 1;

        var truth = File.ReadAllLines(args[1]).Select(l => l.Split(' ')).ToDictionary(f => f[0],
            f => new Vector3d(double.Parse(f[1], ci), double.Parse(f[2], ci), double.Parse(f[3], ci)));
        var basis = FigureRig.Baseline(input.CachedBounds);
        var mine = new List<double>(); var plain = new List<double>();
        foreach (var (name, at) in truth) {
            double b = 100 * basis[name].Distance(at) / h; plain.Add(b);
            if (!rig.Joints.TryGetValue(name, out var p)) continue;
            double e = 100 * p.Distance(at) / h; mine.Add(e);
            var off = (p - at) * (100 / h);
            Console.WriteLine($"  {name,-14} error {e,5:0.0} %  (x {off.x,5:0.0} y {off.y,5:0.0} z {off.z,5:0.0})  baseline {b,5:0.0} %");
        }
        if (mine.Count > 0) Console.WriteLine($"  median {Median(mine):0.0} %  max {mine.Max():0.0} %   baseline median {Median(plain):0.0} %  max {plain.Max():0.0} %");
        return ok ? 0 : 1;
    }

    static double Median(List<double> v) { var s = v.OrderBy(x => x).ToList(); return (s[(s.Count - 1) / 2] + s[s.Count / 2]) / 2; }
}
