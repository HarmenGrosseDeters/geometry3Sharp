using System;
using System.Collections.Generic;
using System.Threading.Tasks;
using g3;

namespace WalkOnStarsProbe
{
    /// <summary>
    /// Walk on stars for the Laplace equation with fixed values (Dirichlet) on one part of a triangle surface and zero flux
    /// (Neumann) on the rest: R. Sawhney, B. Miller, I. Gkioulekas, K. Crane, ACM TOG 42(4), 2023, Algorithm 1 without
    /// source and flux terms. Written from the paper.
    /// </summary>
    public class Domain
    {
        readonly DMesh3 dirichlet, neumann;
        readonly Func<Vector3d, int, double> value;          // (closest point, Dirichlet triangle)
        readonly DMeshAABBTree3 dTree, nTree;
        SilhouetteTree silhouette;
        readonly DMesh3 mesh; readonly Func<int, bool> isFixedT;
        void buildSilhouette() { silhouette ??= new SilhouetteTree(mesh, isFixedT, Math.Cos(FlatDegrees * MathUtil.Deg2Rad)); }
        readonly Vector3d center;
        public readonly double Scale;                        // bounding radius

        public double Shell = 0.001, MinRadius = 0.001;      // relative to Scale
        public bool UseSilhouette = true;
        public int MaxSteps = 200000;
        // (a walk that leaves the box of the surface went through a hole or started outside: given up, counted in Capped)
        public double FlatDegrees = 0;
        /// <summary> where the time goes (single thread only): stopwatch ticks and calls per query, step radii </summary>
        public bool Profile;
        public readonly long[] Ticks = new long[3], Calls = new long[3];       // closest point, silhouette, ray
        public long AtMinRadius, NearMinRadius, WallSteps;                     // walls bent less than this have no silhouette
        public int SilhouetteEdges { get { buildSilhouette(); return silhouette.Count; } }

        /// <summary> mesh with one label per triangle id: values[t] = the fixed value, or NaN for an insulated wall </summary>
        public Domain(DMesh3 mesh, Func<Vector3d, int, double> fixedValue, Func<int, bool> isFixed)
        {
            dirichlet = new DMesh3(); neumann = new DMesh3();
            var source = new List<int>();
            var dv = new Dictionary<int, int>(); var nv = new Dictionary<int, int>();
            foreach (int t in mesh.TriangleIndices()) {
                bool d = isFixed(t);
                DMesh3 to = d ? dirichlet : neumann; var map = d ? dv : nv;
                Index3i tri = mesh.GetTriangle(t), m = Index3i.Zero;
                for (int j = 0; j < 3; ++j) {
                    if (!map.TryGetValue(tri[j], out int id)) map[tri[j]] = id = to.AppendVertex(mesh.GetVertex(tri[j]));
                    m[j] = id;
                }
                int nt = to.AppendTriangle(m);
                if (d) { if (nt >= 0) source.Add(t); else throw new Exception("non-manifold Dirichlet part"); }
                else if (nt < 0) {  // (non-manifold input: give the triangle its own vertices)
                    for (int j = 0; j < 3; ++j) m[j] = to.AppendVertex(mesh.GetVertex(tri[j]));
                    to.AppendTriangle(m);
                }
            }
            if (source.Count == 0) throw new Exception("no Dirichlet part");
            value = (p, t) => fixedValue(p, source[t]);
            dTree = new DMeshAABBTree3(dirichlet, true);
            nTree = neumann.TriangleCount > 0 ? new DMeshAABBTree3(neumann, true) : null;
            this.mesh = mesh; this.isFixedT = isFixed;
            Scale = 0.5 * mesh.GetBounds().Diagonal.Length;
            center = mesh.GetBounds().Center;
        }

        public struct Estimate { public double Value, StdError; public long Steps; public int Capped; }

        /// <summary> the same bytes for any thread count: each walk has its own random stream, summed in order per point </summary>
        public Estimate[] Solve(Vector3d[] points, int walks, ulong seed, int threads)
        {
            buildSilhouette();
            var result = new Estimate[points.Length];
            Parallel.For(0, points.Length, new ParallelOptions { MaxDegreeOfParallelism = threads }, i => {
                double sum = 0, sum2 = 0; long steps = 0; int capped = 0;
                for (int w = 0; w < walks; ++w) {
                    var random = new SplitMix(SplitMix.Mix(SplitMix.Mix(seed + (ulong)i) + (ulong)w));
                    double u = walk(points[i], ref random, ref steps, ref capped);
                    sum += u; sum2 += u * u;
                }
                double mean = sum / walks;
                result[i] = new Estimate { Value = mean, Steps = steps, Capped = capped,
                    StdError = Math.Sqrt(Math.Max(0, sum2 / walks - mean * mean) / Math.Max(1, walks - 1)) };
            });
            return result;
        }

        double walk(Vector3d x, ref SplitMix random, ref long steps, ref int capped)
        {
            double eps = Shell * Scale, rmin = MinRadius * Scale;
            Vector3d normal = Vector3d.Zero; bool onWall = false;
            for (int k = 0; ; ++k) {
                ++steps;
                if (Math.Abs(x.x - center.x) > 2 * Scale || Math.Abs(x.y - center.y) > 2 * Scale || Math.Abs(x.z - center.z) > 2 * Scale) { ++capped; return 0.5; }
                long t0 = Profile ? System.Diagnostics.Stopwatch.GetTimestamp() : 0;
                int td = dTree.FindNearestTriangle(x, out double d2);
                if (Profile) { Ticks[0] += System.Diagnostics.Stopwatch.GetTimestamp() - t0; ++Calls[0]; }
                double dd = Math.Sqrt(d2);
                if (dd < eps || k >= MaxSteps) {
                    if (dd >= eps) ++capped;
                    var q = MeshQueries.TriangleDistance(dirichlet, td, x);
                    return value(q.TriangleClosest, td);
                }
                double r = dd;
                if (Profile) t0 = System.Diagnostics.Stopwatch.GetTimestamp();
                if (UseSilhouette && nTree != null) r = silhouette.Distance(x, dd);
                if (Profile) {
                    Ticks[1] += System.Diagnostics.Stopwatch.GetTimestamp() - t0; ++Calls[1];
                    if (r <= rmin) ++AtMinRadius;
                    if (r <= 10 * rmin) ++NearMinRadius;
                    if (onWall) ++WallSteps;
                }
                r = Math.Max(rmin, r);
                Vector3d v = random.Direction();
                if (onWall && v.Dot(normal) > 0) v = -v;          // (hemisphere into the domain)
                Vector3d origin = onWall ? x - (1e-9 * Scale) * normal : x;
                int hit = DMesh3.InvalidID;
                if (Profile) t0 = System.Diagnostics.Stopwatch.GetTimestamp();
                if (nTree != null) hit = nTree.FindNearestHitTriangle(new Ray3d(origin, v), r);
                if (Profile) { Ticks[2] += System.Diagnostics.Stopwatch.GetTimestamp() - t0; ++Calls[2]; }
                if (hit != DMesh3.InvalidID) {
                    Index3i t = neumann.GetTriangle(hit);
                    Vector3d a = neumann.GetVertex(t.a), n = (neumann.GetVertex(t.b) - a).Cross(neumann.GetVertex(t.c) - a);
                    n.Normalize();
                    double along = v.Dot(n);
                    if (along < 0) { n = -n; along = -along; }    // (the side we came from is inside)
                    double s = along > 0 ? (a - origin).Dot(n) / along : 0;
                    x = origin + Math.Max(0, Math.Min(r, s)) * v;
                    normal = n; onWall = true;
                } else {
                    x = origin + r * v; onWall = false;
                }
            }
        }
    }

    public struct SplitMix
    {
        ulong state;
        public SplitMix(ulong seed) { state = seed; }
        public static ulong Mix(ulong z)
        {
            z += 0x9E3779B97F4A7C15UL;
            z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9UL;
            z = (z ^ (z >> 27)) * 0x94D049BB133111EBUL;
            return z ^ (z >> 31);
        }
        public double Next() { ulong z = Mix(state); state += 0x9E3779B97F4A7C15UL; return (z >> 11) * (1.0 / 9007199254740992.0); }
        /// <summary> uniform on the unit sphere (Marsaglia 1972): only + - * / and sqrt </summary>
        public Vector3d Direction()
        {
            while (true) {
                double a = 2 * Next() - 1, b = 2 * Next() - 1, s = a * a + b * b;
                if (s >= 1) continue;
                double f = 2 * Math.Sqrt(1 - s);
                return new Vector3d(a * f, b * f, 1 - 2 * s);
            }
        }
    }

    /// <summary>
    /// Distance to the closest point of the visibility silhouette of the insulated part: edges whose two faces are seen one
    /// from the front and one from the back, open edges and non-manifold edges. Tree with normal cones (paper, section 5.1).
    /// Flat edges can never be a silhouette and edges to a fixed-value face are never nearer than that part: both left out.
    /// </summary>
    class SilhouetteTree
    {
        struct Edge { public Vector3d A, B, N0, N1; public bool Always; }
        struct Node { public Vector3d Lo, Hi, Axis; public double Cos, Sin; public bool NoCone; public int Left, Right, Start, End; }
        readonly List<Edge> edges = new List<Edge>();
        readonly List<Node> nodes = new List<Node>();
        public int Count => edges.Count;

        public SilhouetteTree(DMesh3 mesh, Func<int, bool> isFixed, double flatCos)
        {
            var faces = new Dictionary<(int, int), List<(int t, bool forward)>>();
            foreach (int t in mesh.TriangleIndices()) {
                Index3i v = mesh.GetTriangle(t);
                for (int j = 0; j < 3; ++j) {
                    int a = v[j], b = v[(j + 1) % 3];
                    var key = a < b ? (a, b) : (b, a);
                    if (!faces.TryGetValue(key, out var list)) faces[key] = list = new List<(int, bool)>();
                    list.Add((t, a < b));
                }
            }
            foreach (var kv in faces) {
                var list = kv.Value;
                if (list.Exists(f => isFixed(f.t))) continue;
                var e = new Edge { A = mesh.GetVertex(kv.Key.Item1), B = mesh.GetVertex(kv.Key.Item2) };
                if (list.Count != 2 || list[0].forward == list[1].forward) e.Always = true;
                else {
                    e.N0 = mesh.GetTriNormal(list[0].t); e.N1 = mesh.GetTriNormal(list[1].t);
                    if (e.N0.Dot(e.N1) > Math.Min(flatCos, 1 - 1e-10)) continue;
                }
                edges.Add(e);
            }
            if (edges.Count > 0) build(0, edges.Count);
        }

        int build(int start, int end)
        {
            var node = new Node { Start = start, End = end, Left = -1, Lo = Vector3d.MaxValue, Hi = -Vector3d.MaxValue };
            Vector3d sum = Vector3d.Zero;
            for (int i = start; i < end; ++i) {
                Edge e = edges[i];
                foreach (Vector3d p in new[] { e.A, e.B })
                    for (int j = 0; j < 3; ++j) { node.Lo[j] = Math.Min(node.Lo[j], p[j]); node.Hi[j] = Math.Max(node.Hi[j], p[j]); }
                if (e.Always) node.NoCone = true; else sum += e.N0 + e.N1;
            }
            if (!node.NoCone && sum.Length > 1e-9) {
                node.Axis = sum.Normalized;
                double cos = 1;
                for (int i = start; i < end; ++i) cos = Math.Min(cos, Math.Min(node.Axis.Dot(edges[i].N0), node.Axis.Dot(edges[i].N1)));
                node.Cos = cos; node.Sin = Math.Sqrt(Math.Max(0, 1 - cos * cos));
                if (cos <= 0) node.NoCone = true;
            } else node.NoCone = true;
            int id = nodes.Count; nodes.Add(node);
            if (end - start > 4) {
                Vector3d size = node.Hi - node.Lo;
                int axis = size.x > size.y ? (size.x > size.z ? 0 : 2) : (size.y > size.z ? 1 : 2);
                edges.Sort(start, end - start, Comparer<Edge>.Create((p, q) => (p.A[axis] + p.B[axis]).CompareTo(q.A[axis] + q.B[axis])));
                int mid = (start + end) / 2;
                node.Left = build(start, mid); node.Right = build(mid, end);
                nodes[id] = node;
            }
            return id;
        }

        static double boxDistance2(in Node n, Vector3d x)
        {
            double s = 0;
            for (int j = 0; j < 3; ++j) { double d = Math.Max(0, Math.Max(n.Lo[j] - x[j], x[j] - n.Hi[j])); s += d * d; }
            return s;
        }

        /// <summary> the smaller of maxDistance and the distance to the silhouette seen from x </summary>
        public double Distance(Vector3d x, double maxDistance)
        {
            if (nodes.Count == 0) return maxDistance;
            double best = maxDistance * maxDistance;
            visit(0, x, ref best);
            return Math.Sqrt(best);
        }

        // one face is seen from behind and the other is not (normals point out of the domain). A face seen edge-on counts as
        // seen: from a point on a wall that falls away, the rest of the wall is already hidden (equation 22 with <= 0)
        static bool turnsAway(double a, double b, double tiny) => Math.Max(a, b) > tiny && Math.Min(a, b) < tiny;

        void visit(int id, Vector3d x, ref double best)
        {
            Node n = nodes[id];
            if (boxDistance2(n, x) >= best) return;
            if (!n.NoCone) {
                // all faces front, or all back, for every point of the box: no silhouette inside
                Vector3d d = x - 0.5 * (n.Lo + n.Hi);
                double len = d.Length, radius = 0.5 * (n.Hi - n.Lo).Length;
                if (len > radius) {
                    double sinView = radius / len, cosView = Math.Sqrt(1 - sinView * sinView);
                    // cone half angle + view half angle = s
                    double cosS = n.Cos * cosView - n.Sin * sinView, sinS = n.Sin * cosView + n.Cos * sinView;
                    if (cosS > 0 && Math.Abs(d.Dot(n.Axis)) > sinS * len) return;
                }
            }
            if (n.Left < 0) {
                for (int i = n.Start; i < n.End; ++i) {
                    Edge e = edges[i];
                    Vector3d ab = e.B - e.A;
                    double t = Math.Max(0, Math.Min(1, (x - e.A).Dot(ab) / Math.Max(ab.LengthSquared, double.Epsilon)));
                    Vector3d v = x - (e.A + t * ab);
                    double d2 = v.LengthSquared;
                    if (d2 < best && d2 > 0 && (e.Always || turnsAway(v.Dot(e.N0), v.Dot(e.N1), 1e-6 * Math.Sqrt(d2)))) best = d2;
                }
                return;
            }
            int first = n.Left, second = n.Right;
            if (boxDistance2(nodes[second], x) < boxDistance2(nodes[first], x)) { first = n.Right; second = n.Left; }
            visit(first, x, ref best); visit(second, x, ref best);
        }
    }
}
