// MeshConvexDecomposition with library defaults on one model (issue #3130): status, time, phase times and a hash of every
// piece, so two refs can be compared bit for bit, and a check of the result that does not use the operation's own tests (ConvexJudge). "canary-lbracket" is a procedural L-shaped prism: Success, 2 hulls.
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Linq;
using System.Threading;
using g3;
using gs;

static partial class Program
{
    static DMesh3 MakeLBracket()
    {
        var xy = new[] { new Vector2d(0, 0), new Vector2d(2, 0), new Vector2d(2, 0.5), new Vector2d(0.5, 0.5), new Vector2d(0.5, 2), new Vector2d(0, 2) };
        var caps = new[] { new Index3i(0, 1, 2), new Index3i(0, 2, 3), new Index3i(0, 3, 4), new Index3i(0, 4, 5) };
        var m = new DMesh3();
        foreach (double z in new[] { 0.0, 1.0 })
            foreach (Vector2d p in xy)
                m.AppendVertex(new Vector3d(p.x, p.y, z));
        foreach (Index3i t in caps) {
            m.AppendTriangle(t.a, t.c, t.b);
            m.AppendTriangle(6 + t.a, 6 + t.b, 6 + t.c);
        }
        for (int i = 0; i < 6; ++i) {
            int j = (i + 1) % 6;
            m.AppendTriangle(i, j, 6 + j);
            m.AppendTriangle(i, 6 + j, 6 + i);
        }
        return m;
    }

    static void Convex(DMesh3 mesh)
    {
        using var cts = new CancellationTokenSource(TimeSpan.FromSeconds(Math.Max(1.0, budgetS)));
        var op = new MeshConvexDecomposition(mesh) { MaxHulls = 16, Cancellation = cts.Token };
        var sw = Stopwatch.StartNew();
        bool ok = op.Compute();
        long ms = sw.ElapsedMilliseconds;
        row["convex_ms"] = ms;
        row["convex_status"] = op.Status.ToString();
        row["hulls"] = op.Hulls.Count;
        row["phases"] = string.Join(" ", op.PhaseMilliseconds.Select(kv => kv.Key + "=" + kv.Value));
        ulong h = 1469598103934665603UL;
        void Mix(long v) { h = (h ^ (ulong)v) * 1099511628211UL; }
        foreach (var piece in op.Pieces)
            foreach (DMesh3 part in new[] { piece.Hull, piece.Part }) {
                if (part == null) continue;
                Mix(part.TriangleCount);
                foreach (int v in part.VertexIndices()) {
                    Vector3d p = part.GetVertex(v);
                    Mix(BitConverter.DoubleToInt64Bits(p.x)); Mix(BitConverter.DoubleToInt64Bits(p.y)); Mix(BitConverter.DoubleToInt64Bits(p.z));
                }
            }
        row["pieces_hash"] = h.ToString("x16");
        if (ms > 20000) defects["convex_over_20s"] = ms / 1000.0;
        if (!ok) { refused = op.Status.ToString(); row["error"] = Head(op.Error); return; }
        var hulls = op.Pieces.Select(p => p.Hull).ToList();
        var parts = op.Pieces.Select(p => p.Part).ToList();
        double solidVolume = MeshMeasurements.VolumeArea(mesh, mesh.TriangleIndices(), mesh.GetVertex).x;
        row["tiny_hulls"] = hulls.Count(h => MeshMeasurements.VolumeArea(h, h.TriangleIndices(), h.GetVertex).x < 1e-7 * solidVolume);   // (no defect)
        var judge = new ConvexJudge(mesh, op.ConcavityThreshold * op.ReferenceScale);
        sw.Restart();
        foreach (var (name, value) in judge.Check(hulls, parts))
            defects["convex_" + name] = value;
        // The same check on results made wrong: without the largest hull, with it twice, with a small one twice, with a dent in it, and with it enlarged.
        if (hulls.Count > 1) {
            Vector2d Size(int i) => MeshMeasurements.VolumeArea(hulls[i], hulls[i].TriangleIndices(), hulls[i].GetVertex);
            int big = Enumerable.Range(0, hulls.Count).OrderByDescending(i => Size(i).x).First();
            void Planted(string what, string expected, List<DMesh3> h, List<DMesh3> q)
            {
                if (!judge.Check(h, q).Any(d => d.name == expected)) defects["convex_judge_misses_" + what] = 1;
            }
            Planted("missing_hull", "uncovered", hulls.Where((_, i) => i != big).ToList(), parts.Where((_, i) => i != big).ToList());
            Planted("double_hull", "overlap", hulls.Append(hulls[big]).ToList(), parts.Append(parts[big]).ToList());
            // (the smallest one that is not thinner than the overlap allowed between touching hulls)
            int small = Enumerable.Range(0, hulls.Count).Where(i => i == big || judge.SeesOverlap(0.5 * Size(i).x, Size(i))).OrderBy(i => Size(i).x).First();
            Planted("double_small_hull", "overlap", hulls.Append(hulls[small]).ToList(), parts.Append(parts[small]).ToList());
            var dented = new DMesh3(hulls[big]);
            int v0 = dented.VertexIndices().First();
            Vector3d mid = Vector3d.Zero;
            foreach (Vector3d v in dented.Vertices()) mid += v / dented.VertexCount;
            dented.SetVertex(v0, 0.5 * (dented.GetVertex(v0) + mid));
            Planted("dent", "part_outside", hulls.Select((h, i) => i == big ? dented : h).ToList(), parts);
            var large = new DMesh3(hulls[big]);
            double grow = 2 + 8 * op.ConcavityThreshold * op.ReferenceScale / large.CachedBounds.DiagonalLength;
            foreach (int v in large.VertexIndices()) large.SetVertex(v, mid + grow * (large.GetVertex(v) - mid));
            Planted("large_hull", "too_far", hulls.Select((h, i) => i == big ? large : h).ToList(), parts);
        }
        row["judge_ms"] = sw.ElapsedMilliseconds;
    }

    // Checks a decomposition of a solid from the meshes alone: hulls closed and convex (exact orientation), every part in its hull, the
    // parts fill the solid (volumes and sample points), hulls do not overlap (volume of the intersection by clipping), hull surfaces within the
    // threshold of their parts (sample points).
    sealed class ConvexJudge
    {
        const int InsidePoints = 5000, HullPoints = 400;
        readonly double tau, volume, diag;
        readonly List<Vector3d> inside = new List<Vector3d>();

        public ConvexJudge(DMesh3 solid, double threshold)
        {
            tau = threshold;
            AxisAlignedBox3d box = solid.CachedBounds;
            diag = box.DiagonalLength;
            volume = Volume(solid);
            var tree = new DMeshAABBTree3(solid, true);
            tree.FastWindingNumber(box.Center);
            var rnd = new Random(3130);
            for (int i = 0; i < 40 * InsidePoints && inside.Count < InsidePoints; ++i) {
                var p = new Vector3d(box.Min.x + rnd.NextDouble() * box.Width, box.Min.y + rnd.NextDouble() * box.Height, box.Min.z + rnd.NextDouble() * box.Depth);
                double w = tree.FastWindingNumber(p);
                if (w > 0.9)
                    inside.Add(p);
            }
            inside.AddRange(solid.Vertices());     // (also finds a missing piece that is too small for the random points)
        }

        // size: volume and area of the smaller hull
        public bool SeesOverlap(double common, Vector2d size) => common > 1e-6 * size.x + 2e-8 * diag * size.y;

        static double Volume(DMesh3 m)
        {
            Vector3d c = m.CachedBounds.Center;
            double sum = 0;
            foreach (Index3i t in m.Triangles())
                sum += (m.GetVertex(t.a) - c).Dot((m.GetVertex(t.b) - c).Cross(m.GetVertex(t.c) - c));
            return sum / 6;
        }

        public List<(string name, double value)> Check(List<DMesh3> hulls, List<DMesh3> parts)
        {
            var found = new List<(string, double)>();
            int open = 0, bent = 0, outside = 0;
            double far = 0, partVolume = 0;
            var planes = new List<Vector4d[]>();
            List<Vector2d> sizes = hulls.Select(h => MeshMeasurements.VolumeArea(h, h.TriangleIndices(), h.GetVertex)).ToList();
            for (int i = 0; i < hulls.Count; ++i) {
                DMesh3 h = hulls[i];
                if (!h.IsClosed()) open++;
                Vector3d[] hv = h.Vertices().ToArray(), pv = parts[i].Vertices().ToArray();
                bool isBent = false, isOutside = false;
                var list = new List<Vector4d>();
                foreach (Index3i t in h.Triangles()) {
                    Vector3d a = h.GetVertex(t.a), b = h.GetVertex(t.b), c = h.GetVertex(t.c);
                    isBent |= hv.Any(p => ExactPredicates.Orient3d(a, b, c, p) > 0);
                    isOutside |= pv.Any(p => ExactPredicates.Orient3d(a, b, c, p) > 0);
                    Vector3d n = (b - a).Cross(c - a);
                    double len = n.Length;
                    if (len > 1e-7 * (b - a).Length * (c - a).Length)
                        list.Add(new Vector4d(n.x / len, n.y / len, n.z / len, n.Dot(a) / len));
                }
                planes.Add(list.ToArray());
                if (isBent) bent++;
                if (isOutside) outside++;
                partVolume += Volume(parts[i]);
                far = Math.Max(far, Farthest(h, parts[i]));
            }
            int uncovered = inside.Count(p => !planes.Any(q => q.All(n => n.x * p.x + n.y * p.y + n.z * p.z - n.w <= 1e-7 * diag)));
            double overlap = 0;     // of the smaller hull; touching hulls may overlap by the contact tolerance over their surface
            for (int i = 0; i < hulls.Count; ++i)
                for (int j = i + 1; j < hulls.Count; ++j)
                    if (hulls[i].CachedBounds.Intersects(hulls[j].CachedBounds)) {
                        double common = ClippedVolume(hulls[i], planes[j]);
                        Vector2d least = sizes[i].x < sizes[j].x ? sizes[i] : sizes[j];
                        if (SeesOverlap(common, least))
                            overlap = Math.Max(overlap, common / least.x);
                    }
            if (open > 0) found.Add(("hull_open", open));
            if (bent > 0) found.Add(("hull_not_convex", bent));
            if (outside > 0) found.Add(("part_outside", outside));
            if (Math.Abs(partVolume - volume) > 1e-6 * volume) found.Add(("part_volume", partVolume / volume - 1));
            if (uncovered > 0) found.Add(("uncovered", (double)uncovered / inside.Count));
            if (overlap > 0) found.Add(("overlap", overlap));
            if (far > tau * (1 + 1e-6)) found.Add(("too_far", far / tau));
            return found;
        }

        // largest distance of sample points of the hull surface to the surface of the part
        static double Farthest(DMesh3 hull, DMesh3 part)
        {
            var tree = new DMeshAABBTree3(part, true);
            double area = hull.TriangleIndices().Sum(t => hull.GetTriArea(t)), carry = 0.5, max = 0;
            int k = 0;
            foreach (int t in hull.TriangleIndices()) {
                carry += hull.GetTriArea(t) / area * HullPoints;
                Vector3d a = Vector3d.Zero, b = a, c = a;
                hull.GetTriVertices(t, ref a, ref b, ref c);
                for (; carry >= 1; carry -= 1, ++k) {
                    double u = k * 0.7548776662466927 % 1.0, v = k * 0.5698402909980532 % 1.0;
                    if (u + v > 1) { u = 1 - u; v = 1 - v; }
                    max = Math.Max(max, MeshQueries.NearestPointDistance(part, tree, a + u * (b - a) + v * (c - a)));
                }
            }
            return max;
        }

        // volume of a convex mesh within the half spaces: its faces are clipped plane by plane, the cut is closed with a new face
        double ClippedVolume(DMesh3 mesh, Vector4d[] planes)
        {
            Vector3d c0 = mesh.CachedBounds.Center;
            var faces = mesh.Triangles().Select(t => new List<Vector3d> { mesh.GetVertex(t.a) - c0, mesh.GetVertex(t.b) - c0, mesh.GetVertex(t.c) - c0 }).ToList();
            foreach (Vector4d q in planes) {
                var n = new Vector3d(q.x, q.y, q.z);
                double w = q.w - n.Dot(c0);
                double Side(Vector3d p) { double d = n.Dot(p) - w; return Math.Abs(d) < 1e-9 * diag ? 0 : d; }   // (hulls that touch: rounding is no overlap)
                if (faces.All(f => f.All(p => Side(p) <= 0)))
                    continue;
                if (faces.All(f => f.All(p => Side(p) >= 0)))
                    return 0;
                var next = new List<List<Vector3d>>();
                var rim = new List<Vector3d>();
                foreach (List<Vector3d> f in faces) {
                    var g = new List<Vector3d>();
                    for (int i = 0; i < f.Count; ++i) {
                        Vector3d a = f[i], b = f[(i + 1) % f.Count];
                        double da = Side(a), db = Side(b);
                        if (da <= 0) g.Add(a);
                        if (da == 0) rim.Add(a);
                        if (da < 0 && db > 0 || da > 0 && db < 0) {
                            Vector3d x = da < 0 ? a + da / (da - db) * (b - a) : b + db / (db - da) * (a - b);   // (the same point from both faces)
                            g.Add(x);
                            rim.Add(x);
                        }
                    }
                    if (g.Count > 2) next.Add(g);
                }
                if (next.Count == 0)
                    return 0;
                rim = rim.Distinct().ToList();     // (every corner comes from several faces; kept, they multiply from cut to cut)
                if (rim.Count > 2) {
                    Vector3d mid = Vector3d.Zero;
                    foreach (Vector3d r in rim) mid += r / rim.Count;
                    Vector3d.MakePerpVectors(ref n, out Vector3d e1, out Vector3d e2);
                    if (e1.Cross(e2).Dot(n) < 0) e2 = -e2;
                    next.Add(rim.OrderBy(r => Math.Atan2((r - mid).Dot(e2), (r - mid).Dot(e1))).ToList());
                }
                faces = next;
            }
            // (the hull of what is left: with the 0 band above the faces do not close exactly, so their signed sum is no volume)
            var hull = new ConvexHull3(faces.SelectMany(f => f).Distinct().ToList()) { BuildMesh = false };
            return hull.Compute() ? hull.Volume : 0;
        }
    }
}
