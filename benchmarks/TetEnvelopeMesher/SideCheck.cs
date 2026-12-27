using System;
using System.Collections.Generic;
using System.Linq;
using System.Threading.Tasks;
using g3;
using gs;

namespace TetEnvelopeMesher
{
    /// <summary>
    /// A second check of a result that shares nothing with Judge and EnvelopeMesher: no tree, no fast winding number, none of their limits (#2964, after the blind reading 8111988475). Points on the input and on the
    /// border of the tets, moved off the surface by 0.2, 0.5 and 1 % of the diagonal to both sides, are inside or outside of the input (winding number summed over all its triangles) and of the tets (the same over
    /// the border). Where the two disagree, the depth is the distance to the nearer of the two surfaces: a filled hole of width w has points as deep as w / 2, a border that follows the input within the envelope
    /// none deeper than that. What a winding number says of an open input is a reading, not a fact; a closed opening is reported by the share of the border far from the input.
    /// </summary>
    static class SideCheck
    {
        internal sealed class Report
        {
            public double Deepest, Lost, FarBorder, FarthestBorder; public int Samples, Asked, OverLost, Undecided, Over025, Over05, Over1; public Vector3d Where;
            /// <summary> nothing deeper than 0.5 % of the diagonal, and no thin part of the input farther than that from the border </summary>
            public bool Passes => Over05 == 0 && OverLost == 0;
            public string Line() => (Passes ? "PASSES " : "FAILS ") + $"deepest {100 * Deepest:F2} % of the diagonal, {Over025} / {Over05} / {Over1} of {Asked} places deeper than 0.25 / 0.5 / 1 %, thin parts of the input at most {100 * Lost:F2} % from the border ({OverLost} points over 0.5 %), undecided {Undecided}, border more than 1 % from the input {100 * FarBorder:F1} % of its area, at most {100 * FarthestBorder:F2} %";
        }

        public static Report Run(TetMesh3 result, DMesh3 input, int samples = 20000, double work = 1.2e11)
        {
            double[] a = Triangles(input), b = Border(result); double size = input.GetBounds().DiagonalLength; Vector3d mid = input.GetBounds().Center;
            foreach (double[] s in new[] { a, b }) for (int i = 0; i < s.Length; i += 3) { s[i] = (s[i] - mid.x) / size; s[i + 1] = (s[i + 1] - mid.y) / size; s[i + 2] = (s[i + 2] - mid.z) / size; }
            bool closed = input.IsClosed(); double[] steps = { 0.002, 0.005, 0.01 };
            int n = (int)Math.Clamp(work / (2.0 * steps.Length * (a.Length + b.Length) / 9), 1000, samples); var places = Points(a, n / 2); int own = places.Count; places.AddRange(Points(b, n / 2));
            var r = new Report { Samples = places.Count }; var gate = new object(); int far = 0;
            Parallel.For(0, places.Count, i => {
                var (p, normal) = places[i];
                double[] at = { p.x, p.y, p.z };
                double apart = i >= own ? Distance(a, at) : 0;
                lock (gate) { if (apart > 0.01) far++; r.FarthestBorder = Math.Max(r.FarthestBorder, apart); }
                int buried = 0;
                foreach (double h in steps) for (int side = -1; side <= 1; side += 2) {
                    Vector3d v = p + side * h * normal; double[] q = { v.x, v.y, v.z };
                    double x = Math.Abs(Winding(a, q)), y = Math.Abs(Winding(b, q));
                    if (h == steps[0] && x > 0.5) buried++;
                    if (!closed && x > 0.3 && x < 0.7) { lock (gate) { r.Asked++; r.Undecided++; } continue; }
                    double depth = (x > 0.5) == (y > 0.5) ? 0 : Math.Min(Distance(a, q), Distance(b, q));
                    lock (gate) { r.Asked++; if (depth > 0.0025) r.Over025++; if (depth > 0.005) r.Over05++; if (depth > 0.01) r.Over1++; if (depth > r.Deepest) { r.Deepest = depth; r.Where = v * size + mid; } }
                }
                bool inside(double h) { Vector3d v = p + h * normal; return Math.Abs(Winding(a, new[] { v.x, v.y, v.z })) > 0.5; }
                double lost = i < own && buried == 0 && inside(1e-5) != inside(-1e-5) ? Distance(b, at) : 0; lock (gate) { if (lost > 0.005) r.OverLost++; r.Lost = Math.Max(r.Lost, lost); }
            });
            // (parts thinner than the smallest step have no point inside that is asked: they are missed by their distance. Faces of the input that lie on each other and cancel are no surface of its solid)
            r.FarBorder = far / (double)Math.Max(1, places.Count - own); return r;
        }

        /// <summary> parts and Euler number of the welded input, every opening closed by one disc, and those of the border: the same if the result closes every opening simply and keeps the through holes. Text, for reading </summary>
        public static string Counts(TetMesh3 result, DMesh3 given)
        {
            string of(DMesh3 m, out int loops)
            {
                var next = new Dictionary<int, List<int>>(); void link(int v, int w) { if (!next.TryGetValue(v, out var l)) next[v] = l = new List<int>(); l.Add(w); }
                foreach (int e in m.EdgeIndices()) if (m.IsBoundaryEdge(e)) { Index2i ev = m.GetEdgeV(e); link(ev.a, ev.b); link(ev.b, ev.a); }
                loops = 0; bool simple = next.Values.All(l => l.Count == 2); var seen = new HashSet<int>();
                foreach (int v in next.Keys) { if (!seen.Add(v)) continue; loops++; var todo = new Stack<int>(); todo.Push(v); while (todo.Count > 0) foreach (int w in next[todo.Pop()]) if (seen.Add(w)) todo.Push(w); }
                var c = new MeshConnectedComponents(m); c.FindConnectedT();
                return $"{c.Count} parts, Euler number {m.VertexCount - m.EdgeCount + m.TriangleCount + loops}{(simple ? "" : " (openings that meet in a point)")}, {loops} openings";
            }
            var welded = new DMesh3(given, true); new MergeCoincidentEdges(welded) { MergeDistance = 0 }.Apply(); welded = new DMesh3(welded, true);
            return $"input {of(welded, out _)}, {MeshRepairMetrics.InconsistentlyOrientedEdges(welded)} edges turned; border {of(result.ToSurfaceMesh(), out _)}";
        }

        static double[] Triangles(DMesh3 m)
        {
            var s = new double[9 * m.TriangleCount]; int k = 0;
            foreach (Index3i t in m.Triangles()) for (int i = 0; i < 3; ++i) { Vector3d p = m.GetVertex(t[i]); s[k++] = p.x; s[k++] = p.y; s[k++] = p.z; }
            return s;
        }
        // the faces of the tets without a partner, each turned so that its tet is behind it
        static double[] Border(TetMesh3 r)
        {
            var faces = new Dictionary<(int, int, int), (int, int, int, int)>();
            foreach (Index4i t in r.Tets) for (int k = 0; k < 4; ++k) {
                int o = t[k], a = t[(k + 1) & 3], b = t[(k + 2) & 3], c = t[(k + 3) & 3]; int lo = Math.Min(a, Math.Min(b, c)), hi = Math.Max(a, Math.Max(b, c)); var key = (lo, a + b + c - lo - hi, hi);
                if (!faces.Remove(key)) faces[key] = (a, b, c, o);
            }
            var s = new double[9 * faces.Count]; int n = 0;
            foreach (var (a, b, c, o) in faces.Values) {
                Vector3d p = r.Vertices[a], q = r.Vertices[b], w = r.Vertices[c]; if ((q - p).Cross(w - p).Dot(r.Vertices[o] - p) > 0) (q, w) = (w, q);
                foreach (Vector3d v in new[] { p, q, w }) { s[n++] = v.x; s[n++] = v.y; s[n++] = v.z; }
            }
            return s;
        }
        // spread evenly over the area, the same ones in every run
        static List<(Vector3d P, Vector3d Normal)> Points(double[] s, int n)
        {
            int m = s.Length / 9; var sum = new double[m]; double total = 0; Vector3d at(int t, int k) => new Vector3d(s[9 * t + 3 * k], s[9 * t + 3 * k + 1], s[9 * t + 3 * k + 2]);
            for (int t = 0; t < m; ++t) sum[t] = total += (at(t, 1) - at(t, 0)).Cross(at(t, 2) - at(t, 0)).Length;
            var r = new List<(Vector3d, Vector3d)>();
            for (int i = 0; i < n && total > 0; ++i) {
                int t = Array.BinarySearch(sum, (i + 0.5) / n * total); if (t < 0) t = Math.Min(~t, m - 1);
                Vector3d a = at(t, 0), b = at(t, 1), c = at(t, 2), normal = (b - a).Cross(c - a); if (!(normal.Length > 0)) continue;
                double u = (i * 0.7548776662466927) % 1, v = (i * 0.5698402909980532) % 1; if (u + v > 1) { u = 1 - u; v = 1 - v; }
                r.Add((a + u * (b - a) + v * (c - a), normal.Normalized));
            }
            return r;
        }
        // the solid angles of all triangles (Van Oosterom and Strackee 1983), over 4 pi
        static double Winding(double[] s, double[] q)
        {
            double sum = 0, x = q[0], y = q[1], z = q[2];
            for (int i = 0; i < s.Length; i += 9) {
                double ax = s[i] - x, ay = s[i + 1] - y, az = s[i + 2] - z, bx = s[i + 3] - x, by = s[i + 4] - y, bz = s[i + 5] - z, cx = s[i + 6] - x, cy = s[i + 7] - y, cz = s[i + 8] - z;
                double a = Math.Sqrt(ax * ax + ay * ay + az * az), b = Math.Sqrt(bx * bx + by * by + bz * bz), c = Math.Sqrt(cx * cx + cy * cy + cz * cz);
                double det = ax * (by * cz - bz * cy) + ay * (bz * cx - bx * cz) + az * (bx * cy - by * cx);
                sum += Math.Atan2(det, a * b * c + (ax * bx + ay * by + az * bz) * c + (bx * cx + by * cy + bz * cz) * a + (cx * ax + cy * ay + cz * az) * b);
            }
            return sum / (2 * Math.PI);
        }
        static double Distance(double[] s, double[] q)
        {
            double least = double.MaxValue; Vector3d p = new Vector3d(q[0], q[1], q[2]);
            for (int i = 0; i < s.Length; i += 9) {
                // (a box test first: most triangles are far)
                double d2 = 0; for (int k = 0; k < 3; ++k) { double lo = Math.Min(s[i + k], Math.Min(s[i + 3 + k], s[i + 6 + k])), hi = Math.Max(s[i + k], Math.Max(s[i + 3 + k], s[i + 6 + k])), d = Math.Max(0, Math.Max(lo - q[k], q[k] - hi)); d2 += d * d; }
                if (d2 >= least) continue;
                least = Math.Min(least, ToTriangle(p, new Vector3d(s[i], s[i + 1], s[i + 2]), new Vector3d(s[i + 3], s[i + 4], s[i + 5]), new Vector3d(s[i + 6], s[i + 7], s[i + 8])));
            }
            return Math.Sqrt(least);
        }
        static double ToTriangle(Vector3d p, Vector3d a, Vector3d b, Vector3d c)
        {
            Vector3d n = (b - a).Cross(c - a); double l = n.LengthSquared;
            if (l > 0 && (b - a).Cross(p - a).Dot(n) >= 0 && (c - b).Cross(p - b).Dot(n) >= 0 && (a - c).Cross(p - c).Dot(n) >= 0) { double d = (p - a).Dot(n); return d * d / l; }
            double edge(Vector3d u, Vector3d v) { Vector3d e = v - u; double m = e.LengthSquared, t = m > 0 ? Math.Clamp((p - u).Dot(e) / m, 0, 1) : 0; return (p - (u + t * e)).LengthSquared; }
            return Math.Min(edge(a, b), Math.Min(edge(b, c), edge(c, a)));
        }
    }
}
