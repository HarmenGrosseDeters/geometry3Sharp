using System;
using System.Collections.Generic;
using System.Linq;
using g3;

namespace WalkOnStarsProbe
{
    /// <summary>
    /// can walks tell a room with a window (walls with thickness, closed) from a box with faces missing (a square, or a slit
    /// of the same area)? All walls reflect and a far sphere absorbs; readings at the same inside points
    /// </summary>
    static class Openings
    {
        static readonly Dictionary<(DMesh3, Vector3d), int> Welded = new Dictionary<(DMesh3, Vector3d), int>();

        static int vertex(DMesh3 m, Vector3d p)
        {
            var key = (m, new Vector3d(Math.Round(p.x, 9), Math.Round(p.y, 9), Math.Round(p.z, 9)));
            if (!Welded.TryGetValue(key, out int v)) Welded[key] = v = m.AppendVertex(p);
            return v;
        }

        static void quad(DMesh3 m, Vector3d a, Vector3d b, Vector3d c, Vector3d d)
        {
            int i = vertex(m, a), j = vertex(m, b), k = vertex(m, c), l = vertex(m, d);
            m.AppendTriangle(i, j, k); m.AppendTriangle(i, k, l);
        }

        /// <summary>
        /// the box [lo,hi]^3 (normals out, or in) with a w x h hole in the middle of its face x = hi. Every face is cut at
        /// the hole's y and z, so that neighbours share their edges (an unshared edge is a silhouette from everywhere)
        /// </summary>
        static void box(DMesh3 m, double lo, double hi, double w, double h, bool inward)
        {
            double[][] cuts = { new[] { lo, hi }, new[] { lo, 0.5 - w / 2, 0.5 + w / 2, hi }, new[] { lo, 0.5 - h / 2, 0.5 + h / 2, hi } };
            Vector3d P(int axis, double s, double a, double b) { var p = Vector3d.Zero; p[axis] = s; p[(axis + 1) % 3] = a; p[(axis + 2) % 3] = b; return p; }
            for (int axis = 0; axis < 3; ++axis)
                for (int side = 0; side < 2; ++side) {
                    double s = side == 0 ? lo : hi;
                    double[] a = cuts[(axis + 1) % 3], b = cuts[(axis + 2) % 3];
                    for (int i = 0; i + 1 < a.Length; ++i)
                        for (int j = 0; j + 1 < b.Length; ++j) {
                            if (axis == 0 && side == 1 && i == 1 && j == 1) continue;
                            Vector3d p = P(axis, s, a[i], b[j]), q = P(axis, s, a[i + 1], b[j]), r = P(axis, s, a[i + 1], b[j + 1]), t = P(axis, s, a[i], b[j + 1]);
                            if ((side == 1) != inward) quad(m, p, q, r, t); else quad(m, p, t, r, q);
                        }
                }
        }

        static DMesh3 room(double a)
        {
            var m = new DMesh3();
            box(m, -0.05, 1.05, a, a, false); box(m, 0, 1, a, a, true);
            double y0 = 0.5 - a / 2, y1 = 0.5 + a / 2;
            Vector3d I(double y, double z) => new Vector3d(1, y, z); Vector3d O(double y, double z) => new Vector3d(1.05, y, z);
            quad(m, I(y0, y0), O(y0, y0), O(y1, y0), I(y1, y0)); quad(m, I(y1, y1), O(y1, y1), O(y0, y1), I(y0, y1));
            quad(m, I(y0, y1), O(y0, y1), O(y0, y0), I(y0, y0)); quad(m, I(y1, y0), O(y1, y0), O(y1, y1), I(y1, y1));
            return m;
        }

        public static void Run()
        {
            var random = new SplitMix(5);
            var points = Enumerable.Range(0, 20).Select(_ => new Vector3d(0.1 + 0.8 * random.Next(), 0.1 + 0.8 * random.Next(), 0.1 + 0.8 * random.Next())).ToArray();
            foreach (double a in new[] { 0.4, 0.2, 0.1, 0.05 }) {
                var missing = new DMesh3(); box(missing, 0, 1, a, a, false);
                var crack = new DMesh3();
                double length = Math.Min(0.98, a * a / 0.01), width = a * a / length;
                box(crack, 0, 1, length, width, false);
                foreach (var (name, mesh) in new[] { ("room", room(a)), ("missing", missing), ("crack", crack) })
                    Read($"a {a} {name}", mesh, points);
            }
        }

        static double median(IEnumerable<double> v) { var s = v.OrderBy(x => x).ToArray(); return 0.5 * (s[(s.Length - 1) / 2] + s[s.Length / 2]); }

        static void Read(string name, DMesh3 walls, Vector3d[] points)
        {
            const int walks = 100;
            var all = new DMesh3(walls);
            var far = new Sphere3Generator_NormalizedCube { Radius = 3, EdgeVertices = 12 };
            DMesh3 sphere = far.Generate().MakeDMesh();
            MeshTransforms.Translate(sphere, new Vector3d(0.5, 0.5, 0.5));
            var outer = new HashSet<int>();
            var map = sphere.VertexIndices().ToDictionary(v => v, v => all.AppendVertex(sphere.GetVertex(v)));
            foreach (int t in sphere.TriangleIndices()) { var f = sphere.GetTriangle(t); outer.Add(all.AppendTriangle(map[f.a], map[f.b], map[f.c])); }

            var line = $"{name}: open edges {walls.BoundaryEdgeIndices().Count()}";
            foreach (int budget in new[] { 2000, 20000 }) {
                var share = new List<double>(); var steps = new List<double>();
                foreach (var p in points) {
                    // one walk per call, so that each walk's steps are seen
                    var d = new Domain(all, (q, t) => 1, outer.Contains) { MaxSteps = budget, MinRadius = 2e-4, Shell = 2e-4 };
                    var each = d.Solve(Enumerable.Repeat(p, walks).ToArray(), 1, 7, 4);
                    var escaped = each.Where(e => e.Capped == 0).ToArray();
                    share.Add(escaped.Length / (double)walks);
                    steps.Add(median(each.Select(e => (double)e.Steps)));
                }
                line += $" | {budget}: escaped {100 * median(share):F0} % steps {median(steps):F0}";
            }

            var tree = new DMeshAABBTree3(walls, true);
            var all3 = new double[3]; var rays = new List<double>(); var winding = new List<double>();
            var rng = new SplitMix(11);
            foreach (var p in points) {
                winding.Add(tree.WindingNumber(p));
                int free = 0;
                for (int k = 0; k < 1000; ++k)
                    if (tree.FindNearestHitTriangle(new Ray3d(p, rng.Direction())) == DMesh3.InvalidID) ++free;
                rays.Add(free / 1000.0);
                for (int k = 0; k < walks; ++k) {
                    Vector3d x = p;
                    while (true) {
                        if (x.Distance(new Vector3d(0.5, 0.5, 0.5)) > 3) { ++all3[2]; break; }
                        int t = tree.FindNearestTriangle(x, out double d2);
                        double r = Math.Sqrt(d2);
                        if (r < 2e-3) {
                            var q = MeshQueries.TriangleDistance(walls, t, x);
                            ++all3[walls.GetTriNormal(t).Dot(x - q.TriangleClosest) > 0 ? 0 : 1];
                            break;
                        }
                        x += r * rng.Direction();
                    }
                }
            }
            double n = walks * points.Length;
            Console.WriteLine(line + $" | spheres end front {100 * all3[0] / n:F0} % back {100 * all3[1] / n:F0} % outside {100 * all3[2] / n:F0} % | winding {median(winding):F2} | free rays {100 * median(rays):F2} %");
        }
    }
}
