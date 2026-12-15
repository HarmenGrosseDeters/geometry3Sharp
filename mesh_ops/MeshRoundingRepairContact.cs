// Diagnostics of the cluster stage (#1047): the near-contact component around each stuck cluster. Read only: off unless the
// diagnostics are on (CollectDiagnostics, DiagnosticsOnThisThread) and the cluster stage runs, and with it on the repair makes the same
// decisions, the same edits and the same mesh, bit for bit (MeshRoundingRepairClusterContactTests). Nothing here writes a field that a
// decision, an effort counter or the mesh reads; the measurement works on its own copy of the positions at the stage's entry.
using System;
using System.Collections.Generic;

namespace g3
{
    public partial class MeshRoundingRepair
    {
        /// <summary>
        /// (diagnostics, #1047) with the diagnostics on and the cluster stage running, measure the near-contact component of every cluster at
        /// its first try (round 0; RepairDiagnostics.ClusterRecord.Contact); on by default, it changes no decision of the repair
        /// </summary>
        internal bool CollectContact = true;
        /// <summary> (diagnostics) the most triangles the closure of a cluster counts (the BFS stops beyond it: capped) </summary>
        internal int ContactCap = int.TryParse(Environment.GetEnvironmentVariable("BOOLCMP_CONTACT_CAP"), out var cc0) && cc0 > 0 ? cc0 : 2000;
        // the positions at the stage's entry (null: no measurement)
        ContactSnapshot diagContactSnap;

        // the stage starts: the copy of the mesh the measurement reads
        void diag_contact_stage()
        {
            diagContactSnap = CollectContact ? new ContactSnapshot(Mesh) : null;
        }

        // the cluster's first try (round 0): its near-contact component at the stage's entry, for each k of RepairDiagnostics.ContactKs
        void diag_contact_cluster(RepairDiagnostics.ClusterRecord rec, List<int> cluster)
        {
            if (diagContactSnap == null || diagClusterRound != 0)
                return;
            rec.Contact = MeasureContact(diagContactSnap, cluster, ContactCap);
        }

        /// <summary> (diagnostics) the measurement of one cluster at every k of RepairDiagnostics.ContactKs, against the snapshot s </summary>
        internal static RepairDiagnostics.ContactRecord MeasureContact(ContactSnapshot s, IList<int> cluster, int cap)
        {
            var c = new RepairDiagnostics.ContactRecord();
            double u = s.Ulp;
            c.MeshTriangles = s.TriangleCount;
            for (int i = 0; i < RepairDiagnostics.ContactKs.Length; ++i) {
                double tau = Math.Pow(2, RepairDiagnostics.ContactKs[i]) * u;
                ContactMeasure m = s.Measure(cluster, tau, cap);
                c.Ring1[i] = m.Ring1;
                c.Closure[i] = m.Closure;
                c.Adjacent[i] = m.Adjacent;
                c.NonAdjacent[i] = m.NonAdjacent;
                c.Capped[i] = m.Capped;
            }
            double gap = s.Gap(cluster);
            c.GapUlps = gap / u;
            return c;
        }

        /// <summary> (diagnostics) what one measurement of a cluster at one tau found </summary>
        internal struct ContactMeasure
        {
            /// <summary> the triangles outside the cluster near (NEAR_tau) a cluster triangle </summary>
            public int Ring1;
            /// <summary> the triangles outside the cluster the BFS over NEAR_tau reaches from it (at most the cap) </summary>
            public int Closure;
            /// <summary> of Closure: those that share a vertex id with a cluster triangle, and those that do not </summary>
            public int Adjacent, NonAdjacent;
            /// <summary> the closure has more triangles than the cap (Closure is the cap then) </summary>
            public bool Capped;
        }

        /// <summary>
        /// (diagnostics, #1047) a copy of a mesh's positions and triangles with a grid of the triangles' boxes, for the relation
        /// NEAR_tau(t, u): t and u distinct, neither degenerate (the exact test), sharing no vertex id (two triangles at a common vertex or
        /// edge touch by construction: that relation would link the whole surface), and at distance at most tau (TriangleDistance, a
        /// double result with an error of about an ulp of the largest coordinate; so tau = 1 ulp means "within about an ulp"). Two triangles
        /// at a common position but with different vertex ids are at distance 0: near at every tau
        /// </summary>
        internal sealed class ContactSnapshot
        {
            readonly Vector3d[] pos;
            readonly Index3i[] tri;
            readonly bool[] valid;
            readonly AxisAlignedBox3d[] box;
            // 0 not known, 1 degenerate, 2 not
            readonly byte[] degenerate;
            readonly int[] stamp;
            int stampNow;
            /// <summary> the largest absolute coordinate of the mesh's vertices, and its ulp (the unit of tau) </summary>
            public readonly double MaxAbs, Ulp;
            /// <summary> the number of triangles of the copy </summary>
            public int TriangleCount { get { return order.Count; } }
            readonly AxisAlignedBox3d all = AxisAlignedBox3d.Empty;
            // the grid: cells of size h from all.Min, each with its triangles; triangles over more than MaxCells cells in big
            readonly double h;
            readonly Dictionary<(int, int, int), List<int>> cells = new Dictionary<(int, int, int), List<int>>();
            readonly List<int> big = new List<int>();
            const int MaxCells = 512;
            readonly List<int> order = new List<int>();

            /// <summary> (tests) the snapshots made on this thread: one per run of the stage, at its entry (the clusters of later rounds and
            /// those after an accepted move are measured against it too) </summary>
            [ThreadStatic] internal static int BuiltOnThisThread;

            public ContactSnapshot(DMesh3 mesh)
            {
                BuiltOnThisThread++;
                pos = new Vector3d[mesh.MaxVertexID];
                foreach (int v in mesh.VertexIndices()) {
                    pos[v] = mesh.GetVertex(v);
                    MaxAbs = Math.Max(MaxAbs, pos[v].MaxAbs);
                }
                Ulp = ulp(MaxAbs);
                int n = mesh.MaxTriangleID;
                tri = new Index3i[n];
                valid = new bool[n];
                box = new AxisAlignedBox3d[n];
                degenerate = new byte[n];
                stamp = new int[n];
                var sizes = new List<double>();
                foreach (int t in mesh.TriangleIndices()) {
                    Index3i tv = mesh.GetTriangle(t);
                    tri[t] = tv;
                    valid[t] = true;
                    var b = new AxisAlignedBox3d(pos[tv.a]);
                    b.Contain(pos[tv.b]); b.Contain(pos[tv.c]);
                    box[t] = b;
                    all.Contain(b);
                    double e = Math.Max(b.Width, Math.Max(b.Height, b.Depth));
                    if (e > 0) sizes.Add(e);
                    order.Add(t);
                }
                sizes.Sort();
                double extent = order.Count == 0 ? 0 : Math.Max(all.Width, Math.Max(all.Height, all.Depth));
                h = sizes.Count > 0 ? sizes[sizes.Count / 2] : 0;
                // (at most about 2^20 cells along an axis; a mesh of points only gets one cell)
                h = Math.Max(h, extent / (1 << 20));
                if (!(h > 0))
                    h = 1;
                foreach (int t in order) {
                    cell_range(box[t], 0, out (int, int, int) lo, out (int, int, int) hi);
                    long count = (long)(hi.Item1 - lo.Item1 + 1) * (hi.Item2 - lo.Item2 + 1) * (hi.Item3 - lo.Item3 + 1);
                    if (count > MaxCells) {
                        big.Add(t);
                        continue;
                    }
                    for (int i = lo.Item1; i <= hi.Item1; ++i)
                        for (int j = lo.Item2; j <= hi.Item2; ++j)
                            for (int k = lo.Item3; k <= hi.Item3; ++k) {
                                List<int> l;
                                if (cells.TryGetValue((i, j, k), out l) == false)
                                    cells[(i, j, k)] = l = new List<int>();
                                l.Add(t);
                            }
                }
            }

            int cell(double x, double min)
            {
                double c = Math.Floor((x - min) / h);
                return c < -(1 << 22) ? -(1 << 22) : c > (1 << 22) ? (1 << 22) : (int)c;
            }

            void cell_range(AxisAlignedBox3d b, double pad, out (int, int, int) lo, out (int, int, int) hi)
            {
                lo = (cell(b.Min.x - pad, all.Min.x), cell(b.Min.y - pad, all.Min.y), cell(b.Min.z - pad, all.Min.z));
                hi = (cell(b.Max.x + pad, all.Min.x), cell(b.Max.y + pad, all.Min.y), cell(b.Max.z + pad, all.Min.z));
            }

            /// <summary> is t a triangle of the copy </summary>
            public bool IsTriangle(int t) { return t >= 0 && t < valid.Length && valid[t]; }
            /// <summary> its vertex ids </summary>
            public Index3i Triangle(int t) { return tri[t]; }

            /// <summary> is t degenerate (ExactTriangleIntersection.IsDegenerate, at the copy's positions) </summary>
            public bool Degenerate(int t)
            {
                if (degenerate[t] == 0) {
                    Triangle3d T = triangle(t);
                    degenerate[t] = ExactTriangleIntersection.IsDegenerate(ref T) ? (byte)1 : (byte)2;
                }
                return degenerate[t] == 1;
            }

            Triangle3d triangle(int t) { return new Triangle3d(pos[tri[t].a], pos[tri[t].b], pos[tri[t].c]); }

            /// <summary> the distance of the triangles t and u at the copy's positions (TriangleDistance) </summary>
            public double Distance(int t, int u)
            {
                Triangle3d A = triangle(t), B = triangle(u);
                return TriangleDistance(ref A, ref B);
            }

            /// <summary> NEAR_tau(t, u) (see the class) </summary>
            public bool Near(int t, int u, double tau)
            {
                if (t == u || IsTriangle(t) == false || IsTriangle(u) == false || SharedVertexIds(tri[t], tri[u]) > 0)
                    return false;
                // (the box prefilter, padded by tau and a little more: it only admits candidates, the distance decides)
                double pad = tau * (1 + 1e-9);
                AxisAlignedBox3d a = box[t], b = box[u];
                if (a.Min.x - b.Max.x > pad || b.Min.x - a.Max.x > pad || a.Min.y - b.Max.y > pad || b.Min.y - a.Max.y > pad
                    || a.Min.z - b.Max.z > pad || b.Min.z - a.Max.z > pad)
                    return false;
                if (Degenerate(t) || Degenerate(u))
                    return false;
                return Distance(t, u) <= tau;
            }

            /// <summary> the triangles whose box meets b padded by pad (and a little more), ascending, into result (cleared first) </summary>
            public void Query(AxisAlignedBox3d b, double pad, List<int> result)
            {
                result.Clear();
                pad = pad * (1 + 1e-9);
                if (++stampNow == int.MaxValue) {
                    Array.Clear(stamp, 0, stamp.Length);
                    stampNow = 1;
                }
                cell_range(b, pad, out (int, int, int) lo, out (int, int, int) hi);
                long count = (long)(hi.Item1 - lo.Item1 + 1) * (hi.Item2 - lo.Item2 + 1) * (hi.Item3 - lo.Item3 + 1);
                if (count > cells.Count) {
                    // (more cells than the grid holds: every triangle)
                    foreach (int t in order)
                        if (meets(box[t], b, pad)) result.Add(t);
                    return;
                }
                foreach (int t in big)
                    if (meets(box[t], b, pad)) { stamp[t] = stampNow; result.Add(t); }
                for (int i = lo.Item1; i <= hi.Item1; ++i)
                    for (int j = lo.Item2; j <= hi.Item2; ++j)
                        for (int k = lo.Item3; k <= hi.Item3; ++k) {
                            List<int> l;
                            if (cells.TryGetValue((i, j, k), out l) == false)
                                continue;
                            foreach (int t in l)
                                if (stamp[t] != stampNow) {
                                    stamp[t] = stampNow;
                                    if (meets(box[t], b, pad)) result.Add(t);
                                }
                        }
                result.Sort();
            }

            static bool meets(AxisAlignedBox3d a, AxisAlignedBox3d b, double pad)
            {
                return a.Min.x - b.Max.x <= pad && b.Min.x - a.Max.x <= pad && a.Min.y - b.Max.y <= pad && b.Min.y - a.Max.y <= pad
                    && a.Min.z - b.Max.z <= pad && b.Min.z - a.Max.z <= pad;
            }

            HashSet<int> cluster_vertices(IList<int> cluster)
            {
                var vs = new HashSet<int>();
                foreach (int t in cluster)
                    if (IsTriangle(t)) { vs.Add(tri[t].a); vs.Add(tri[t].b); vs.Add(tri[t].c); }
                return vs;
            }

            bool adjacent(int u, HashSet<int> vs) { return vs.Contains(tri[u].a) || vs.Contains(tri[u].b) || vs.Contains(tri[u].c); }

            /// <summary>
            /// the cluster's near-contact component at tau: the ring (outside triangles near a cluster triangle), the closure (a BFS over
            /// NEAR_tau from every cluster triangle, the triangles outside the cluster it reaches, at most cap; more: Capped), and of the
            /// closure those that share a vertex id with a cluster triangle (Adjacent) and those that do not
            /// </summary>
            public ContactMeasure Measure(IList<int> cluster, double tau, int cap)
            {
                var m = new ContactMeasure();
                var inCluster = new HashSet<int>(cluster);
                HashSet<int> vs = cluster_vertices(cluster);
                var seeds = new List<int>(inCluster);
                seeds.Sort();
                var near = new List<int>();
                // the ring
                var ring = new HashSet<int>();
                foreach (int t in seeds) {
                    if (IsTriangle(t) == false)
                        continue;
                    Query(box[t], tau, near);
                    foreach (int u in near)
                        if (inCluster.Contains(u) == false && ring.Contains(u) == false && Near(t, u, tau))
                            ring.Add(u);
                }
                m.Ring1 = ring.Count;
                // the closure
                var seen = new HashSet<int>(inCluster);
                var queue = new Queue<int>(seeds);
                while (queue.Count > 0 && m.Capped == false) {
                    int t = queue.Dequeue();
                    if (IsTriangle(t) == false)
                        continue;
                    Query(box[t], tau, near);
                    foreach (int u in near) {
                        if (seen.Contains(u) || Near(t, u, tau) == false)
                            continue;
                        if (m.Closure == cap) {
                            m.Capped = true;
                            break;
                        }
                        seen.Add(u);
                        queue.Enqueue(u);
                        m.Closure++;
                        if (adjacent(u, vs)) m.Adjacent++;
                        else m.NonAdjacent++;
                    }
                }
                return m;
            }

            /// <summary>
            /// the cluster's gap: the smallest distance from a non-degenerate cluster triangle to a non-degenerate triangle outside it that
            /// shares no vertex id with any cluster triangle (the nearest non-adjacent triangle); +infinity where there is none
            /// </summary>
            public double Gap(IList<int> cluster)
            {
                var inCluster = new HashSet<int>(cluster);
                HashSet<int> vs = cluster_vertices(cluster);
                var seeds = new List<int>();
                foreach (int t in inCluster)
                    if (IsTriangle(t) && Degenerate(t) == false) seeds.Add(t);
                seeds.Sort();
                if (seeds.Count == 0)
                    return double.PositiveInfinity;
                double extent = order.Count == 0 ? 0 : all.DiagonalLength;
                var near = new List<int>();
                // (pads of 1, 4, 16, ... ulps: a triangle at distance d <= pad has its box within the pad, so the smallest distance found
                // within the pad is the gap once it is at most the pad)
                for (double pad = Ulp; ; pad *= 4) {
                    double best = double.PositiveInfinity;
                    foreach (int t in seeds) {
                        Query(box[t], pad, near);
                        foreach (int u in near) {
                            if (inCluster.Contains(u) || adjacent(u, vs) || Degenerate(u))
                                continue;
                            best = Math.Min(best, Distance(t, u));
                        }
                    }
                    if (best <= pad)
                        return best;
                    if (pad > 2 * extent)
                        return best;
                }
            }
        }

        // ---- the distance of two triangles, robust in double precision: what it measures is a few ulps ----
        //
        // (DistTriangle3Triangle3 is not used: it rounds distances below 16 eps (L + M) to 0, about 16 to 32 ulps of the largest coordinate,
        // and its sub-queries form squared distances as quadratic forms, with an error of about sqrt(eps) L; at the scale of ulps both decide
        // the answer.) Here: 0 where an edge of one triangle crosses the other strictly (the exact Orient3d); else the smallest of the
        // distances of each edge of one triangle to the other (its endpoints to the face, where they project inside it; its distance to each
        // edge of the other, with the endpoint-to-segment distances that settle parallel edges). Each candidate is the length of a difference
        // formed from coordinate differences (p - q exact where p and q are within a factor 2, else to an ulp of them) plus small multiples of
        // edge vectors: the result has an error of a few eps times the triangles' size and their distance, about an ulp of the largest
        // coordinate where the triangles are as large as the coordinates, much less where they are small. Touching configurations (a vertex
        // on a face or an edge, a common position) give a distance of that order or 0; a strict crossing gives 0 exactly.

        /// <summary> (diagnostics) the distance of two triangles, double precision, an error of about an ulp of the coordinates (see above) </summary>
        internal static double TriangleDistance(ref Triangle3d A, ref Triangle3d B)
        {
            double d = double.PositiveInfinity;
            for (int i = 0; i < 3 && d > 0; ++i)
                d = Math.Min(d, SegmentTriangleDistance(A[i], A[(i + 1) % 3], ref B));
            for (int i = 0; i < 3 && d > 0; ++i)
                d = Math.Min(d, SegmentTriangleDistance(B[i], B[(i + 1) % 3], ref A));
            return d;
        }

        static int orient(Vector3d a, Vector3d b, Vector3d c, Vector3d d)
        {
            return AdaptivePredicates.Orient3d(a.x, a.y, a.z, b.x, b.y, b.z, c.x, c.y, c.z, d.x, d.y, d.z);
        }

        /// <summary> (diagnostics) the distance of the segment pq to the triangle T (0 where it crosses T strictly, exact predicates) </summary>
        internal static double SegmentTriangleDistance(Vector3d p, Vector3d q, ref Triangle3d T)
        {
            Vector3d a = T.V0, b = T.V1, c = T.V2;
            int op = orient(a, b, c, p), oq = orient(a, b, c, q);
            if (op * oq < 0) {
                int s0 = orient(p, q, a, b), s1 = orient(p, q, b, c), s2 = orient(p, q, c, a);
                if (s0 != 0 && s0 == s1 && s1 == s2)
                    return 0;
            }
            double d = Math.Min(PointFaceDistance(p, ref T), PointFaceDistance(q, ref T));
            d = Math.Min(d, SegmentSegmentDistance(p, q, a, b));
            d = Math.Min(d, SegmentSegmentDistance(p, q, b, c));
            d = Math.Min(d, SegmentSegmentDistance(p, q, c, a));
            return d;
        }

        /// <summary> (diagnostics) the distance of p to the plane of T where p projects into T (its boundary included), else +infinity </summary>
        internal static double PointFaceDistance(Vector3d p, ref Triangle3d T)
        {
            Vector3d a = T.V0, b = T.V1, c = T.V2;
            Vector3d n = (b - a).Cross(c - a);
            double nn = n.Length;
            if (!(nn > 0))
                return double.PositiveInfinity;
            if (n.Dot((b - a).Cross(p - a)) < 0 || n.Dot((c - b).Cross(p - b)) < 0 || n.Dot((a - c).Cross(p - c)) < 0)
                return double.PositiveInfinity;
            return Math.Abs((p - a).Dot(n)) / nn;
        }

        /// <summary> (diagnostics) the distance of p to the segment ab </summary>
        internal static double PointSegmentDistance(Vector3d p, Vector3d a, Vector3d b)
        {
            Vector3d d = b - a, r = p - a;
            double dd = d.Dot(d);
            double t = dd > 0 ? Math.Max(0, Math.Min(1, r.Dot(d) / dd)) : 0;
            return (r - t * d).Length;
        }

        /// <summary> (diagnostics) the distance of the segments p0 p1 and q0 q1 (Ericson, Real-Time Collision Detection 5.1.9, with the four
        /// endpoint-to-segment distances that settle near-parallel segments) </summary>
        internal static double SegmentSegmentDistance(Vector3d p0, Vector3d p1, Vector3d q0, Vector3d q1)
        {
            Vector3d d1 = p1 - p0, d2 = q1 - q0, r = p0 - q0;
            double a = d1.Dot(d1), e = d2.Dot(d2), f = d2.Dot(r);
            double s, t;
            if (a == 0 && e == 0) {
                s = t = 0;
            } else if (a == 0) {
                s = 0;
                t = clamp01(f / e);
            } else {
                double c = d1.Dot(r);
                if (e == 0) {
                    t = 0;
                    s = clamp01(-c / a);
                } else {
                    double b = d1.Dot(d2), denom = a * e - b * b;
                    s = denom > 0 ? clamp01((b * f - c * e) / denom) : 0;
                    t = (b * s + f) / e;
                    if (t < 0) { t = 0; s = clamp01(-c / a); }
                    else if (t > 1) { t = 1; s = clamp01((b - c) / a); }
                }
            }
            double best = (r + s * d1 - t * d2).Length;
            best = Math.Min(best, PointSegmentDistance(p0, q0, q1));
            best = Math.Min(best, PointSegmentDistance(p1, q0, q1));
            best = Math.Min(best, PointSegmentDistance(q0, p0, p1));
            best = Math.Min(best, PointSegmentDistance(q1, p0, p1));
            return best;
        }

        static double clamp01(double x) { return x < 0 ? 0 : x > 1 ? 1 : x; }
    }
}
