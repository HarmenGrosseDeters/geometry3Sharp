// SolidFracture with rough break faces (#3739): flat against rough on generated solids and, with a folder, real STL models.
// Usage: dotnet run -c Release [-- <folder with .stl>]
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.IO;
using System.Linq;
using System.Threading;
using g3;
using gs;

static class Program
{
    static double Volume(DMesh3 m) => MeshMeasurements.VolumeArea(m, m.TriangleIndices(), m.GetVertex).x;
    static DMesh3 Outward(DMesh3 m) { if (Volume(m) < 0) m.ReverseOrientation(); return m; }
    static DMesh3 Box(double x, double y, double z, int n) => Outward(new GridBox3Generator { Box = new Box3d(Vector3d.Zero, new Vector3d(x, y, z)), EdgeVertices = n, NoSharedVertices = false }.Generate().MakeDMesh());

    static IEnumerable<(string, DMesh3)> Generated()
    {
        yield return ("box", Box(.5, .5, .5, 2));
        var hollow = Box(.5, .5, .5, 3);
        var inner = Box(.2, .2, .2, 2);
        inner.ReverseOrientation();
        MeshEditor.Append(hollow, inner);
        yield return ("hollow", hollow);
        yield return ("ball", Outward(new Sphere3Generator_NormalizedCube { Radius = .5, EdgeVertices = 8 }.Generate().MakeDMesh()));
        yield return ("plate", Box(.5, .5, .04, 2));
        yield return ("pillar", Outward(new CappedCylinderGenerator { BaseRadius = .2f, TopRadius = .18f, Height = 1.2f, Slices = 24, Clockwise = false, NoSharedVertices = false }.Generate().MakeDMesh()));
    }

    static IEnumerable<(string, DMesh3)> Real(string dir)
    {
        foreach (string file in Directory.GetFiles(dir, "*.stl").OrderBy(f => f)) {
            var m = StandardMeshReader.ReadMergedMesh(file);
            if (m == null) {
                Console.Error.WriteLine("skipped " + Path.GetFileName(file) + ": unreadable or empty");
                continue;
            }
            new MergeCoincidentEdges(m).Apply();
            if (!m.IsClosed() || Volume(m) <= 0 || !string.IsNullOrEmpty(MeshRobustRepair.NotCleanReason(m, true))) {
                Console.Error.WriteLine("skipped " + Path.GetFileName(file) + ": not a clean closed solid");
                continue;
            }
            yield return (Path.GetFileNameWithoutExtension(file), m);
        }
    }

    // what is wrong with a success, or ""
    static string Judge(DMesh3 solid, SolidFracture f, out double volumeError, out double offSurface, out double innerArea)
    {
        string bad = "";
        double diagonal = solid.GetBounds().DiagonalLength;
        var tree = new DMeshAABBTree3(solid, true);
        offSurface = 0;
        innerArea = 0;
        var inner = new Dictionary<(Vector3d, Vector3d, Vector3d), int>();
        static (Vector3d, Vector3d, Vector3d) Key(Vector3d a, Vector3d b, Vector3d c)
        {
            static int Cmp(Vector3d p, Vector3d q) => p.x != q.x ? p.x.CompareTo(q.x) : p.y != q.y ? p.y.CompareTo(q.y) : p.z.CompareTo(q.z);
            return Cmp(a, b) < 0 && Cmp(a, c) < 0 ? (a, b, c) : Cmp(b, c) < 0 ? (b, c, a) : (c, a, b);
        }
        foreach (var piece in f.Pieces) {
            string reason = MeshRobustRepair.NotCleanReason(piece.Mesh, true);
            if (!string.IsNullOrEmpty(reason)) bad += " unclean:" + reason;
            foreach (int t in piece.Mesh.TriangleIndices()) {
                Vector3d a = default, b = default, c = default;
                piece.Mesh.GetTriVertices(t, ref a, ref b, ref c);
                if (piece.Mesh.GetTriangleGroup(t) == f.InteriorGroup) {
                    inner.TryAdd(Key(a, b, c), 1);
                    innerArea += 0.5 * (b - a).Cross(c - a).Length;
                } else {
                    foreach (var q in new[] { a, b, c, (a + b + c) / 3 })
                        offSurface = Math.Max(offSurface, Math.Sqrt(MeshQueries.TriDistanceSqr(solid, tree.FindNearestTriangle(q), q)) / diagonal);
                }
            }
        }
        if (offSurface > 1e-7) bad += " offsurface";
        int lone = inner.Keys.Count(k => !inner.ContainsKey(Key(k.Item1, k.Item3, k.Item2)));
        if (lone > 0) bad += " notwin:" + lone;
        volumeError = Math.Abs(f.Pieces.Sum(p => Volume(p.Mesh)) / Volume(solid) - 1);
        if (volumeError > 1e-9) bad += " volume";
        var trees = f.Pieces.Select(p => new DMeshAABBTree3(p.Mesh, true)).ToArray();
        var rng = new Random(1);
        var box = solid.GetBounds();
        int gaps = 0, overlaps = 0;
        for (int n = 0, tries = 0; n < 60 && tries < 100000; ++tries) {
            var p = box.Min + new Vector3d(rng.NextDouble() * box.Width, rng.NextDouble() * box.Height, rng.NextDouble() * box.Depth);
            if (tree.WindingNumber(p) < .5 || Math.Sqrt(MeshQueries.TriDistanceSqr(solid, tree.FindNearestTriangle(p), p)) < 1e-5 * diagonal) continue;
            ++n;
            int owners = trees.Count(t => t.WindingNumber(p) > .5);
            if (owners == 0) ++gaps;
            if (owners > 1) ++overlaps;
        }
        if (gaps + overlaps > 0) bad += $" gaps:{gaps} overlaps:{overlaps}";
        return bad;
    }

    static string Hash(SolidFracture f)
    {
        long h = 17;
        unchecked {
            foreach (var p in f.Pieces)
                foreach (int t in p.Mesh.TriangleIndices()) {
                    Vector3d a = default, b = default, c = default;
                    p.Mesh.GetTriVertices(t, ref a, ref b, ref c);
                    foreach (var q in new[] { a, b, c })
                        h = ((h * 1000003 + BitConverter.DoubleToInt64Bits(q.x)) * 1000003 + BitConverter.DoubleToInt64Bits(q.y)) * 1000003 + BitConverter.DoubleToInt64Bits(q.z);
                }
        }
        return h.ToString("x16");
    }

    static void Main(string[] args)
    {
        var cases = args.Length > 0 ? Real(args[0]) : Generated();
        Console.WriteLine("solid tris seeds roughness status ms pieces inner_area_ratio volume_error off_surface hash problems");
        foreach (var (name, solid) in cases) {
            foreach (int count in new[] { 8, 20 }) {
                var seeds = SolidFracture.RandomSeeds(solid, count, 3);
                double flat = 0;
                foreach (double roughness in (Environment.GetEnvironmentVariable("R") ?? "0 0.03 0.05").Split(' ').Select(double.Parse).ToArray()) {
                    using var cancel = new CancellationTokenSource(30000);
                    var f = new SolidFracture(solid, seeds) { Roughness = roughness, Cancellation = cancel.Token };
                    var watch = Stopwatch.StartNew();
                    f.Compute();
                    double ms = watch.Elapsed.TotalMilliseconds;
                    string line = $"{name} {solid.TriangleCount} {count} {roughness} {f.Status} {ms:F0}";
                    if (f.Status == SolidFractureStatus.Success) {
                        string bad = Judge(solid, f, out double volumeError, out double off, out double area);
                        if (roughness == 0) flat = area;
                        line += $" tris {f.Pieces.Sum(p => p.Mesh.TriangleCount)} {f.Pieces.Count} {area / flat:F2} {volumeError:0e+0} {off:0e+0} {Hash(f)}{bad}";
                    } else {
                        line += " " + f.Error;
                    }
                    Console.WriteLine(line);
                }
            }
        }
    }
}
