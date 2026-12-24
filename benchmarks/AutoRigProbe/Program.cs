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
    // usage: AutoRigProbe figure.obj [figure.joints]
    //        AutoRigProbe figure.obj --marks figure.marks [figure.joints [out.rig]]   (the joints file holds "Name x y z" lines, the known answer)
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
        var solid = new MeshWindingNumberSolidify(input) { Method = MeshWindingNumberSolidify.Methods.MarchingCubes, CellSize = h / 160, ReduceTolerance = 0 };
        if (!solid.Compute()) { Console.WriteLine("solidify failed " + solid.ResultReason); return 1; }
        var body = solid.Result;
        if (args.Length > 2 && args[1] == "--marks") return Marked(args, input, body, clock);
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

    /// <summary>Bones from marked points and skin weights. out.rig: 17 bones (head, tail), then 17 weights per vertex of the input, as doubles.</summary>
    static int Marked(string[] args, DMesh3 input, DMesh3 body, Stopwatch clock)
    {
        long solid = clock.ElapsedMilliseconds;
        double h = input.CachedBounds.Depth;
        var tree = new DMeshAABBTree3(body, true);
        var rig = new MarkedRig(args[2], input.CachedBounds, tree);
        var skin = MarkedWeights.Create(input, rig, body);
        if (!skin.Compute()) { Console.WriteLine($"{Path.GetFileNameWithoutExtension(args[0])}: {skin.ResultStatus}"); return 1; }
        Console.WriteLine($"{Path.GetFileNameWithoutExtension(args[0])}: triangles {input.TriangleCount} -> {body.TriangleCount}, closed surface {solid} ms, total {clock.ElapsedMilliseconds} ms");
        if (args.Length > 3) {
            var errors = new List<(double E, string Text)>();
            foreach (string line in File.ReadAllLines(args[3])) {
                var f = line.Split(' ');
                var off = (rig.Joints[f[0]] - new Vector3d(double.Parse(f[1]), double.Parse(f[2]), double.Parse(f[3]))) * (100 / h);
                errors.Add((off.Length, $"{f[0]} {off.Length:0.0} (x {off.x:0.0} y {off.y:0.0} z {off.z:0.0})"));
            }
            Console.WriteLine($"  joints: median {Median(errors.Select(e => e.E).ToList()):0.0} %, worst {string.Join(", ", errors.OrderByDescending(e => e.E).Take(4).Select(e => e.Text))}");
        }
        if (args.Length > 4)
            using (var w = new BinaryWriter(File.Create(args[4]))) {
                foreach (var b in rig.Bones) foreach (var p in new[] { b.P0, b.P1 }) { w.Write(p.x); w.Write(p.y); w.Write(p.z); }
                foreach (int v in input.VertexIndices()) {
                    var row = new double[rig.Bones.Length];
                    for (int k = v * MeshSkinWeights.BonesPerVertex; k < (v + 1) * MeshSkinWeights.BonesPerVertex; k++) if (skin.BoneIndex[k] >= 0) row[skin.BoneIndex[k]] = skin.Weight[k];
                    foreach (double x in row) w.Write(x);
                }
            }
        return 0;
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
