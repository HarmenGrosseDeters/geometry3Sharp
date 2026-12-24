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
        body = Largest(body, out int components);
        // clothes and limbs that are separate shells: when the largest piece is not the whole figure, close the gaps by a wrap
        AxisAlignedBox3d whole = input.CachedBounds, piece = body.CachedBounds;
        bool bridged = piece.Width < 0.95 * whole.Width || piece.Depth < 0.9 * whole.Depth;
        if (bridged) {
            var wrap = new MeshAlphaWrap(input) { Alpha = h / 60, Offset = h / 300 };
            if (!wrap.Compute()) { Console.WriteLine("wrap failed"); return 1; }
            body = Largest(wrap.Result, out components);
        }
        long wrapped = clock.ElapsedMilliseconds;

        var rig = new FigureRig();
        bool ok = rig.Compute(body);
        Console.WriteLine($"{Path.GetFileNameWithoutExtension(args[0])}: triangles {input.TriangleCount} -> {body.TriangleCount}, components {components}{(bridged ? " wrapped" : "")}, solidify {wrapped} ms, total {clock.ElapsedMilliseconds} ms, {(ok ? "ok" : "FAILED")}; {string.Join("; ", rig.Notes)}");
        if (args.Length > 2) File.WriteAllLines(args[2], rig.Joints.Select(j => $"{j.Key} {j.Value.x} {j.Value.y} {j.Value.z}"));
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

    static DMesh3 Largest(DMesh3 mesh, out int count)
    {
        var cc = new MeshConnectedComponents(mesh);
        cc.FindConnectedT();
        count = cc.Count;
        return count > 1 ? new DSubmesh3(mesh, cc.Components[cc.LargestByCount].Indices).SubMesh : mesh;
    }

    static double Median(List<double> v) { var s = v.OrderBy(x => x).ToList(); return (s[(s.Count - 1) / 2] + s[s.Count / 2]) / 2; }
}
