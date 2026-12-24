using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Security.Cryptography;
using g3;
using gs;

namespace WalkOnStarsProbe
{
    static class Program
    {
        const int Points = 100;
        const ulong PointSeed = 1, WalkSeed = 2;

        static int Main(string[] args)
        {
            CultureInfo.CurrentCulture = CultureInfo.InvariantCulture;
            int walks = args.Length > 2 && int.TryParse(args[2], out int n) ? n : 2000;
            int threads = 4;
            switch (args.Length > 0 ? args[0] : "") {
                case "known": Known(int.Parse(args.ElementAtOrDefault(1) ?? "2000"), threads); return 0;
                case "steps": Steps(args[1], walks, double.Parse(args[3])); return 0;
                case "profile": Profile(args[1], walks); return 0;
                case "sphere-file": {
                    var sphere = Shapes.SphereInBox(10, 14);
                    var raw = sphere.Exact; sphere.Exact = q => (raw(q) + 2.125) / 4.25;
                    var (pts, _) = sphere.Sample(Points, PointSeed);
                    Export(sphere, pts, pts.Select(sphere.Exact).ToArray(), args[1]);
                    return 0;
                }
                case "raw-file": RawFile(args[1], args[2]); return 0;
                case "wos": WalkOnSpheres(args[1], walks, threads, args.Contains("sources")); return 0;
                case "openings": Openings.Run(); return 0;
                case "model": Model(args[1], walks, threads); return 0;
                default: Console.Error.WriteLine("known [walks] | model <file> [walks]"); return 1;
            }
        }

        static double[] Differences(double[] a, double[] b) => a.Zip(b, (x, y) => Math.Abs(x - y)).ToArray();

        static string Summary(double[] d) =>
            $"rms {100 * Math.Sqrt(d.Average(x => x * x)):F2} % max {100 * d.Max():F2} % within2 {d.Count(x => x <= 0.02)}/{d.Length}";

        static string Hash(Domain.Estimate[] e)
        {
            var bytes = e.SelectMany(x => BitConverter.GetBytes(x.Value)).ToArray();
            return Convert.ToHexString(SHA256.HashData(bytes)).Substring(0, 16);
        }

        static Domain DomainOf(TetProblem p)
        {
            var mesh = p.Surface();
            double volume = MeshMeasurements.VolumeArea(mesh, mesh.TriangleIndices(), mesh.GetVertex).x;
            if (volume < 0) throw new Exception("boundary normals point inward");
            return new Domain(mesh, (q, t) => p.Exact != null ? p.Exact(q) : p.BValue[t], t => !double.IsNaN(p.BValue[t]));
        }

        /// <summary> one run of the walks: prints the differences to `reference` and the time, tree build included </summary>
        static Domain.Estimate[] Run(string name, Func<Domain> make, Vector3d[] points, double[] reference, int walks, int threads)
        {
            var watch = Stopwatch.StartNew();
            Domain domain = make();
            var e = domain.Solve(points, walks, WalkSeed, threads);
            double seconds = watch.Elapsed.TotalSeconds;
            var d = Differences(e.Select(x => x.Value).ToArray(), reference);
            double steps = e.Sum(x => x.Steps) / (double)(walks * points.Length);
            Console.WriteLine($"{name}: walks {walks} {Summary(d)} | noise(std max) {100 * e.Max(x => x.StdError):F2} % | steps/walk {steps:F1} capped {e.Sum(x => x.Capped)} " +
                $"| {seconds:F2} s ({1e6 * seconds * threads / e.Sum(x => x.Steps):F2} core-us/step) edges {domain.SilhouetteEdges} hash {Hash(e)}");
            return e;
        }

        // ----- known answers -----

        static void Known(int walks, int threads)
        {
            foreach (var (name, problem) in new[] { ("box", Shapes.Box(12)), ("sphere-in-box", Shapes.SphereInBox(10, 14)) }) {
                var (points, tets) = problem.Sample(Points, PointSeed);
                var exact = points.Select(problem.Exact).ToArray();
                // range of the exact solution over the boundary, the unit of all percentages
                double lo = problem.V.Min(problem.Exact), hi = problem.V.Max(problem.Exact);
                Console.WriteLine($"# {name}: range [{lo:F3}, {hi:F3}], values are scaled to it");
                Func<Vector3d, double> raw = problem.Exact;
                problem.Exact = q => (raw(q) - lo) / (hi - lo);
                exact = points.Select(problem.Exact).ToArray();
                var fine = problem;
                for (int level = 0; level < 3; ++level) {
                    var u = fine.Solve();
                    var at = points.Select((p, i) => fine.At(u, p, tets[i], level)).ToArray();
                    Console.WriteLine($"{name} FEM level {level}: tets {fine.T.Count} {Summary(Differences(at, exact))}");
                    if (level == 2 || fine.T.Count * 8 > 1_000_000) break;
                    fine = fine.Refine();
                }
                Run($"{name} walks 1 thread", () => DomainOf(problem), points, exact, walks, 1);
                Run($"{name} walks", () => DomainOf(problem), points, exact, walks, threads);
                Run($"{name} walks again", () => DomainOf(problem), points, exact, walks, threads);
                Run($"{name} walks NO SILHOUETTE", () => { var d = DomainOf(problem); d.UseSilhouette = false; return d; }, points, exact, walks, threads);
                Run($"{name} walks x16", () => DomainOf(problem), points, exact, 16 * walks, threads);
            }
        }

        /// <summary> cost and result of a few walks on the tet surface for one flat-wall angle (a diagnosis, not a result) </summary>
        static void Steps(string file, int walks, double flat)
        {
            var (problem, points, _, _) = Prepare(file);
            if (problem == null) return;
            var watch = Stopwatch.StartNew();
            var d = DomainOf(problem); d.FlatDegrees = flat; d.MaxSteps = 20000;
            var e = d.Solve(points.Take(20).ToArray(), walks, WalkSeed, 4);
            Console.WriteLine($"flat {flat}: boundary {problem.B.Count} edges {d.SilhouetteEdges} steps/walk {e.Sum(x => x.Steps) / (20.0 * walks):F0} capped {e.Sum(x => x.Capped)} {watch.Elapsed.TotalSeconds:F1} s values " +
                string.Join(" ", e.Take(6).Select(x => x.Value.ToString("F2"))));
        }

        static (TetProblem, Vector3d[], int[], MeshTetrahedralization) Prepare(string file)
        {
            DMesh3 input = StandardMeshReader.ReadMesh(file);
            var label = Labels(input);
            var t = new MeshTetrahedralization(input);
            var watch = Stopwatch.StartNew();
            bool ok = t.Compute();
            Console.WriteLine($"{Path.GetFileNameWithoutExtension(file)}: input triangles {input.TriangleCount} closed {input.IsClosed()} | tets {(ok ? "" : "NOT ")}ok {t.Status} {t.Result?.Tets.Count} in {watch.Elapsed.TotalSeconds:F2} s");
            if (!ok) return (null, null, null, t);
            var tm = t.Result;
            var problem = new TetProblem { V = tm.Vertices, T = tm.Tets, B = tm.BoundaryTriangles, BValue = new List<double>() };
            foreach (Index3i f in tm.BoundaryTriangles)
                problem.BValue.Add(label((tm.Vertices[f.a] + tm.Vertices[f.b] + tm.Vertices[f.c]) / 3));
            var (points, tets) = problem.Sample(Points, PointSeed);
            return (problem, points, tets, t);
        }

        static Func<Vector3d, double> Labels(DMesh3 input)
        {
            var box = input.GetBounds();
            int axis = box.Width > box.Height ? (box.Width > box.Depth ? 0 : 2) : (box.Height > box.Depth ? 1 : 2);
            double lo = box.Min[axis], hi = box.Max[axis], cut = 0.15 * (hi - lo);
            return c => c[axis] < lo + cut ? 0 : c[axis] > hi - cut ? 1 : double.NaN;
        }

        /// <summary>
        /// one thread, few walks: time per query and step radii on the tet surface and on the file; writes the tet surface
        /// problem (boundary, labels, points, finite element reference) next to the file for another solver
        /// </summary>
        static void Profile(string file, int walks)
        {
            var (problem, points, tets, _) = Prepare(file);
            if (problem == null) return;
            DMesh3 input = StandardMeshReader.ReadMesh(file);
            var label = Labels(input);
            var fine = problem.Refine();
            var u = fine.Solve();
            var reference = points.Select((p, i) => fine.At(u, p, tets[i], 1)).ToArray();
            Export(problem, points, reference, Path.ChangeExtension(file, ".wost"));
            foreach (var (name, make) in new (string, Func<Domain>)[] {
                ("tet surface", () => DomainOf(problem)) }) {
                var d = make(); d.Profile = true;
                d.Solve(points, 1, WalkSeed, 1);        // (warm up)
                Array.Clear(d.Ticks); Array.Clear(d.Calls); d.AtMinRadius = d.NearMinRadius = d.WallSteps = 0;
                var watch = Stopwatch.StartNew();
                var e = d.Solve(points, walks, WalkSeed, 1);
                long steps = e.Sum(x => x.Steps);
                double us = 1e6 / Stopwatch.Frequency;
                Console.WriteLine($"{name}: walks {walks} steps/walk {steps / (100.0 * walks):F0} | radius at minimum {100.0 * d.AtMinRadius / d.Calls[1]:F1} %, under 10x minimum {100.0 * d.NearMinRadius / d.Calls[1]:F1} %, from a wall {100.0 * d.WallSteps / d.Calls[1]:F1} % | " +
                    $"us per call: closest {d.Ticks[0] * us / d.Calls[0]:F2} silhouette {d.Ticks[1] * us / d.Calls[1]:F2} ray {d.Ticks[2] * us / d.Calls[2]:F2} | total {1e6 * watch.Elapsed.TotalSeconds / steps:F2} us/step | {Summary(Differences(e.Select(x => x.Value).ToArray(), reference))}");
            }
        }

        static void Export(TetProblem problem, Vector3d[] points, double[] reference, string file)
        {
            var surface = problem.Surface();
            using var w = new StreamWriter(file);
            w.WriteLine($"{surface.VertexCount} {surface.TriangleCount} {points.Length}");
            foreach (int v in surface.VertexIndices()) { var p = surface.GetVertex(v); w.WriteLine($"{p.x:R} {p.y:R} {p.z:R}"); }
            foreach (int t in surface.TriangleIndices()) { var f = surface.GetTriangle(t); double b = problem.BValue[t]; w.WriteLine($"{f.a} {f.b} {f.c} {(double.IsNaN(b) ? -1 : (int)b)}"); }
            for (int i = 0; i < points.Length; ++i) w.WriteLine($"{points[i].x:R} {points[i].y:R} {points[i].z:R} {reference[i]:R}");
        }

        /// <summary>
        /// for a model without a tet mesh: the file's own surface, the two ends fixed, and points inside it (winding number).
        /// The reference column is the manufactured harmonic u = (d.x - min) / range, whose flux d.n the walls must be given
        /// </summary>
        static void RawFile(string file, string output)
        {
            DMesh3 mesh = StandardMeshReader.ReadMesh(file);
            var label = Labels(mesh);
            var tree = new DMeshAABBTree3(mesh, true);
            var box = mesh.GetBounds();
            var d = new Vector3d(1, 1, 1).Normalized;
            double min = d.Dot(box.Center) - 0.5 * d.Dot(box.Diagonal), range = d.Dot(box.Diagonal);
            var random = new SplitMix(PointSeed);
            var points = new List<Vector3d>(); int drawn = 0;
            while (points.Count < Points) {
                var q = new Vector3d(box.Min.x + random.Next() * box.Width, box.Min.y + random.Next() * box.Height, box.Min.z + random.Next() * box.Depth);
                if (Math.Abs(tree.WindingNumber(q)) > 0.5) points.Add(q);
                if (++drawn > 100000) throw new Exception("no inside points");
            }
            using var w = new StreamWriter(output);
            w.WriteLine($"{mesh.VertexCount} {mesh.TriangleCount} {points.Count}");
            var index = new Dictionary<int, int>();
            foreach (int v in mesh.VertexIndices()) { index[v] = index.Count; var p = mesh.GetVertex(v); w.WriteLine($"{p.x:R} {p.y:R} {p.z:R}"); }
            foreach (int t in mesh.TriangleIndices()) { var f = mesh.GetTriangle(t); double b = label(mesh.GetTriCentroid(t)); w.WriteLine($"{index[f.a]} {index[f.b]} {index[f.c]} {(double.IsNaN(b) ? -1 : (int)b)}"); }
            foreach (var p in points) w.WriteLine($"{p.x:R} {p.y:R} {p.z:R} {(d.Dot(p) - min) / range:R}");
            Console.WriteLine($"{Path.GetFileNameWithoutExtension(file)}: {mesh.TriangleCount} triangles, closed {mesh.IsClosed()}, linear {min:R} {range:R}");
        }

        /// <summary>
        /// the surface and points of a problem file with a fixed value on the whole surface (walk on stars is then walk on
        /// spheres), from the harmonic function u = (d.x - min) / range; writes the same as <file>.all for the other solver
        /// </summary>
        static void WalkOnSpheres(string file, int walks, int threads, bool sources)
        {
            var lines = File.ReadAllLines(file);
            var head = lines[0].Split(' ').Select(int.Parse).ToArray();
            var mesh = new DMesh3();
            double[] Row(int i) => lines[i].Split(' ', StringSplitOptions.RemoveEmptyEntries).Select(double.Parse).ToArray();
            for (int i = 0; i < head[0]; ++i) { var r = Row(1 + i); mesh.AppendVertex(new Vector3d(r[0], r[1], r[2])); }
            for (int i = 0; i < head[1]; ++i) { var r = Row(1 + head[0] + i); mesh.AppendTriangle((int)r[0], (int)r[1], (int)r[2]); }
            var d = new Vector3d(1, 1, 1).Normalized;
            var box = mesh.GetBounds();
            double min = d.Dot(box.Center) - 0.5 * d.Dot(box.Diagonal), range = d.Dot(box.Diagonal);
            Func<Vector3d, double> u = q => (d.Dot(q) - min) / range;
            if (sources) {
                // six point sources of alternating sign, 3 % of the diagonal outside the surface: exact inside, steep near them
                var tree = new DMeshAABBTree3(mesh, true);
                var random = new SplitMix(3);
                var at = new List<Vector3d>();
                for (int tries = 0; at.Count < 6 && tries < 10000; ++tries) {
                    int t = (int)(random.Next() * head[1]);
                    Vector3d q = mesh.GetTriCentroid(t) + 0.03 * box.Diagonal.Length * mesh.GetTriNormal(t);
                    if (Math.Abs(tree.WindingNumber(q)) < 0.5 && Math.Sqrt(distance2(tree, mesh, q)) > 0.02 * box.Diagonal.Length) at.Add(q);
                }
                if (at.Count < 6) throw new Exception("no sources");
                Func<Vector3d, double> sum = q => at.Select((a, i) => (i % 2 == 0 ? 1 : -1) / q.Distance(a)).Sum();
                var onSurface = mesh.Vertices().Select(sum).ToArray();
                min = onSurface.Min(); range = onSurface.Max() - min;
                u = q => (sum(q) - min) / range;
                File.WriteAllLines(file + ".src", at.Select(a => $"{a.x:R} {a.y:R} {a.z:R}").Prepend($"{min:R} {range:R}"));
            }
            var points = Enumerable.Range(0, head[2]).Select(i => { var r = Row(1 + head[0] + head[1] + i); return new Vector3d(r[0], r[1], r[2]); }).ToArray();
            var exact = points.Select(u).ToArray();
            using (var w = new StreamWriter(file + (sources ? ".srcall" : ".all"))) {
                w.WriteLine(lines[0]);
                for (int i = 0; i < head[0]; ++i) w.WriteLine(lines[1 + i]);
                for (int i = 0; i < head[1]; ++i) { var r = Row(1 + head[0] + i); w.WriteLine($"{(int)r[0]} {(int)r[1]} {(int)r[2]} 0"); }
                for (int i = 0; i < points.Length; ++i) w.WriteLine($"{points[i].x:R} {points[i].y:R} {points[i].z:R} {exact[i]:R}");
            }
            Console.WriteLine($"linear {min:R} {range:R}");
            Run($"{Path.GetFileNameWithoutExtension(file)} walk on spheres", () => new Domain(mesh, (q, t) => u(q), t => true), points, exact, walks, threads);
        }

        static double distance2(DMeshAABBTree3 tree, DMesh3 mesh, Vector3d q)
        {
            tree.FindNearestTriangle(q, out double d2);
            return d2;
        }

        // ----- a model file -----

        static void Model(string file, int walks, int threads)
        {
            string name = Path.GetFileNameWithoutExtension(file);
            DMesh3 input = StandardMeshReader.ReadMesh(file);
            var Label = Labels(input);
            var (problem, points, tets, _) = Prepare(file);
            if (problem == null) return;

            double[] previous = null, reference = null;
            var fine = problem;
            for (int level = 0; level < 3; ++level) {
                var solve = Stopwatch.StartNew();
                var u = fine.Solve();
                reference = points.Select((p, i) => fine.At(u, p, tets[i], level)).ToArray();
                Console.WriteLine($"{name} FEM level {level}: tets {fine.T.Count} {solve.Elapsed.TotalSeconds:F1} s" +
                    (previous != null ? " | to level below: " + Summary(Differences(reference, previous)) : ""));
                previous = reference;
                if (level == 2 || fine.T.Count * 8 > 1_600_000) break;
                fine = fine.Refine();
            }

            var e = Run($"{name} walks on tet surface", () => DomainOf(problem), points, reference, walks, threads);
            Console.WriteLine($"{name} points: " + string.Join(" ", e.Select((x, i) => $"{x.Value:F4}/{reference[i]:F4}")));
            // what the file itself gives (the real use: no tet mesh), and a variation set after the first runs: a larger minimum radius
            try {
                Run($"{name} walks on input file",
                    () => new Domain(input, (q, t) => Label(input.GetTriCentroid(t)), t => !double.IsNaN(Label(input.GetTriCentroid(t)))),
                    points, reference, walks, threads);
            } catch (Exception ex) { Console.WriteLine($"{name} walks on input file: {ex.Message}"); }
            Run($"{name} walks on tet surface, minimum radius 0.01", () => { var d = DomainOf(problem); d.MinRadius = 0.01; return d; }, points, reference, walks, threads);
        }
    }
}
