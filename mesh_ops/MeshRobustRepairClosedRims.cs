using System;
using System.Collections.Generic;
using g3;

namespace gs
{
    // After a refused Apply() (#1786): a file with small openings has a sure solid once each opening is closed by a fan of triangles, but the stages do not find it. They close the openings and
    // resolve the crossings, and then the volume check refuses the exact result, because it reads the solid of the file as given, open, by a winding number that is a guess near an opening. The
    // grid and the wrap after it lose what is thinner than a cell. Here the fans come first, without any cleaning, which could open the file again: every winding number is a whole number then, and
    // one exact resolve gives the solid. The result goes through every final check of apply_reported_inner() against the file as given. What Apply() accepts without this step does not come here
    public partial class MeshRobustRepair
    {
        /// <summary>
        /// The result is the exact resolve of the input with each opening closed by a fan of triangles (#1786): the last attempt of a refused repair, for inputs whose openings are small (their
        /// fans have at most 0.15 of the area of the surface). It is solid where the winding number of the closed input is not 0
        /// </summary>
        public bool UsedClosedRims { get; private set; }

        /// <summary> UsedClosedRims: the openings that were closed; 0 if the input had none, or if the result does not come from that attempt </summary>
        public int OpenRimsClosed { get; private set; }

        /// <summary> the area of the fans, as a share of the input's surface, up to which the attempt is made: above it the fans, not the file, say what is solid </summary>
        internal const double RimMaxAreaShare = 0.15;

        /// <summary> the volume, as a share of the solid's, up to which parts that run opposite ways may cancel where they cross: above it the attempt is refused (see cancels_more_than) </summary>
        internal const double RimMaxCanceledShare = 0.001;

        /// <summary> (tests, benchmarks) without the attempt, as before #1786 </summary>
        internal bool NoClosedRimsForTests;

        // the refused result in Mesh is replaced by the exact resolve of given with its openings closed. false: refused as before, with the same mesh and fields
        bool closed_rims(DMesh3 given)
        {
            if (NoClosedRimsForTests || ExactResolve == false || CheckSelfIntersections == false || RepairF != null || ConfigureRepair != null || CancelF())
                return false;
            DMesh3 closed = with_closed_rims(given, RimMaxAreaShare, out int rims);
            if (closed == null || closed.TriangleCount == 0)
                return false;
            DMesh3 solid = resolved_clean(closed);
            if (solid == null || cancels_more_than(closed, RimMaxCanceledShare * MeshConvexDecomposition.SignedVolume(solid))) {
                end_phase("rims");
                return false;
            }
            var refused = (MeshRobustRepair)MemberwiseClone();
            bool ok = false;
            try {
                completing = solid;
                ResultReason = "";
                SolidifyReason = "";
                UsedSolidify = UsedAlphaWrap = false;
                UsedExactResolve = UsedInput = true;
                ExactResolveReason = "";
                Mesh = new DMesh3(given);
                // (as sure as a result that is not asked for another reading)
                ok = apply_one_reading() && result_loss(given) <= MeshRobustRepairLoss.MaxShare && CancelF() == false;
            } finally {
                completing = null;
                if (ok == false)
                    copy_fields(refused);
                else {
                    UsedClosedRims = true;
                    OpenRimsClosed = rims;
                    LostParts = new LostPart[0];
                    LostPartsSearched = false;
                }
                end_phase("rims");
            }
            return ok;
        }

        // Where a body stored inside out overlaps another one the winding numbers cancel (1 - 1 = 0), and the resolve leaves the overlap empty, without a mark. The wall of a hollow space cancels too,
        // rightly, but crosses nothing. So: do the parts that cross others cancel more than this volume, where they run inward themselves? Where it can't be computed: true
        internal bool cancels_more_than(DMesh3 m, double limit)
        {
            // (above the pair limit resolved() has refused already)
            List<Index2i> pairs = MeshRepairMetrics.SelfIntersectionPairsAtMost(m, int.MaxValue);
            int[] part = parts_by_position(m);
            var crossing = new HashSet<int>();
            var folded = new HashSet<int>();
            foreach (Index2i pair in pairs) {
                int p = part[pair.a], q = part[pair.b];
                if (p == q)
                    folded.Add(p);
                else {
                    crossing.Add(p);
                    crossing.Add(q);
                }
            }
            if (crossing.Count == 0)
                return false;
            var triangles = new Dictionary<int, List<int>>();
            var order = new List<int>();
            foreach (int t in m.TriangleIndices()) {
                if (triangles.TryGetValue(part[t], out List<int> ids) == false) {
                    triangles[part[t]] = ids = new List<int>();
                    order.Add(part[t]);
                }
                ids.Add(t);
            }
            // the most that a part can cancel: a part that does not cross itself runs inward or outward as a whole, one that does can do both
            var bounds = new Dictionary<int, AxisAlignedBox3d>();
            var most = new List<KeyValuePair<double, int>>();
            DMesh3 of(List<int> ids) => new DSubmesh3(m, ids).SubMesh;
            foreach (int p in order) {
                AxisAlignedBox3d box = AxisAlignedBox3d.Empty;
                double volume = 0;
                Vector3d o = m.GetTriVertex(triangles[p][0], 0);
                foreach (int t in triangles[p]) {
                    box.Contain(m.GetTriBounds(t));
                    volume += (m.GetTriVertex(t, 0) - o).Dot((m.GetTriVertex(t, 1) - o).Cross(m.GetTriVertex(t, 2) - o)) / 6;
                }
                bounds[p] = box;
                if (crossing.Contains(p) == false || (volume >= 0 && folded.Contains(p) == false))
                    continue;
                if (CancelF())
                    return true;
                double inward = folded.Contains(p) ? volume_where(of(triangles[p]), new DMesh3(), (w) => w[0] < 0) : -volume;
                if (double.IsNaN(inward))
                    return true;
                most.Add(new KeyValuePair<double, int>(inward, p));
            }
            // the smallest parts count in full, as long as they are below a tenth of the limit together; the others are measured, the largest first
            most.Sort((a, b) => a.Key != b.Key ? a.Key.CompareTo(b.Key) : a.Value.CompareTo(b.Value));
            double canceled = 0;
            int small = 0;
            while (small < most.Count && canceled + most[small].Key <= 0.1 * limit)
                canceled += most[small++].Key;
            for (int k = most.Count - 1; k >= small; --k) {
                if (CancelF())
                    return true;
                int q = most[k].Value;
                var others = new List<int>();
                foreach (int p in order)
                    if (p != q && bounds[p].Intersects(bounds[q]))
                        others.AddRange(triangles[p]);
                canceled += volume_where(of(others), of(triangles[q]), (w) => w[1] < 0 && w[0] + w[1] == 0);
                // (written so that NaN is refused)
                if (!(canceled <= limit))
                    return true;
            }
            return false;
        }

        // the volume of the places where the winding numbers of a and b are like that; NaN if it can't be computed
        static double volume_where(DMesh3 a, DMesh3 b, Func<int[], bool> like)
        {
            var resolve = new ExactMeshBoolean(a, b, ExactMeshBoolean.Operations.Union) { AllowOpenMeshes = true, RoundingConflictSearch = false, WindingPredicate = like };
            if (resolve.Compute() == false)
                return double.NaN;
            return MeshConvexDecomposition.SignedVolume(resolve.Result);
        }

        // per triangle ID the part it belongs to, named by one of its triangles, for a mesh whose edges are in balance by position. Parts that only touch, at a corner or along an edge, stay apart:
        // an edge of more than two triangles joins only those parts that are not in balance there on their own
        internal static int[] parts_by_position(DMesh3 m)
        {
            var root = new int[m.MaxTriangleID];
            for (int k = 0; k < root.Length; ++k)
                root[k] = k;
            int find(int k)
            {
                while (root[k] != k)
                    k = root[k] = root[root[k]];
                return k;
            }
            var ids = new Dictionary<Vector3d, int>();
            var edges = new Dictionary<Index2i, List<int>>();       // the triangles at an edge, ~t where t runs along it backward
            var c = new int[3];
            foreach (int t in m.TriangleIndices()) {
                for (int j = 0; j < 3; ++j) {
                    Vector3d p = m.GetTriVertex(t, j) + Vector3d.Zero;     // (-0 is 0)
                    if (ids.TryGetValue(p, out c[j]) == false)
                        ids[p] = c[j] = ids.Count;
                }
                if (c[0] == c[1] || c[1] == c[2] || c[2] == c[0])
                    continue;
                for (int j = 0; j < 3; ++j) {
                    int a = c[j], b = c[(j + 1) % 3];
                    var e = new Index2i(Math.Min(a, b), Math.Max(a, b));
                    if (edges.TryGetValue(e, out List<int> at) == false)
                        edges[e] = at = new List<int>(2);
                    at.Add(a < b ? t : ~t);
                }
            }
            int tri(int k) => k < 0 ? ~k : k;
            foreach (List<int> at in edges.Values)
                if (at.Count == 2)
                    root[find(tri(at[0]))] = find(tri(at[1]));
            var turns = new Dictionary<int, int>();
            foreach (List<int> at in edges.Values) {
                if (at.Count == 2)
                    continue;
                turns.Clear();
                foreach (int k in at) {
                    turns.TryGetValue(find(tri(k)), out int n);
                    turns[find(tri(k))] = n + (k < 0 ? -1 : 1);
                }
                int first = -1;
                foreach (var kv in turns)
                    if (kv.Value != 0) {
                        if (first >= 0)
                            root[find(kv.Key)] = find(first);
                        first = kv.Key;
                    }
            }
            for (int k = 0; k < root.Length; ++k)
                root[k] = find(k);
            return root;
        }

        // the closed mesh as a clean solid, or null: where its winding number is not 0, so that a body stored inside out, beside or instead of the others, is solid too
        DMesh3 resolved_clean(DMesh3 m)
        {
            for (int round = 0; m != null && round < ExactResolveRounds; ++round) {
                m = resolved(m, round == 0);
                // (a flat sheet with a fan in its plane is a solid thinner than the rounding, in some frames: it encloses nothing, and has to count as lost)
                if (m != null && round == 0)
                    m = DropThinComponents(m, out _, out _);
                string reason = m == null ? "" : not_clean_reason(m, true);
                if (reason == "")
                    return m;
                if (reason != "self-intersections")
                    return null;
            }
            return null;
        }

        // m with a fan over each open rim: the edges, by position, that run more often one way than the other, hanging together at their corners. After that every edge is in balance. null if the
        // fans have more than maxShare of the area of m
        internal static DMesh3 with_closed_rims(DMesh3 m, double maxShare, out int rims)
        {
            rims = 0;
            var ids = new Dictionary<Vector3d, int>();
            var at = new List<Vector3d>();
            var edges = new Dictionary<Index2i, int>();
            var order = new List<Index2i>();        // (as met, so that the result does not depend on the hashing)
            double surface = 0;
            var c = new int[3];
            foreach (int t in m.TriangleIndices()) {
                Index3i v = m.GetTriangle(t);
                for (int j = 0; j < 3; ++j) {
                    Vector3d p = m.GetVertex(v[j]) + Vector3d.Zero;     // (-0 is 0)
                    if (ids.TryGetValue(p, out c[j]) == false) {
                        ids[p] = c[j] = at.Count;
                        at.Add(p);
                    }
                }
                surface += m.GetTriArea(t);
                if (c[0] == c[1] || c[1] == c[2] || c[2] == c[0])
                    continue;
                for (int j = 0; j < 3; ++j) {
                    int a = c[j], b = c[(j + 1) % 3];
                    var e = new Index2i(Math.Min(a, b), Math.Max(a, b));
                    if (edges.TryGetValue(e, out int n) == false)
                        order.Add(e);
                    edges[e] = n + (a < b ? 1 : -1);
                }
            }
            order.RemoveAll(e => edges[e] == 0);
            var root = new int[at.Count];
            for (int k = 0; k < root.Length; ++k)
                root[k] = k;
            int find(int k)
            {
                while (root[k] != k)
                    k = root[k] = root[root[k]];
                return k;
            }
            foreach (Index2i e in order)
                root[find(e.a)] = find(e.b);
            var sums = new Dictionary<int, Vector4d>();     // of the corners of a rim, and their number
            var counted = new HashSet<int>();
            foreach (Index2i e in order)
                foreach (int corner in new[] { e.a, e.b }) {
                    if (counted.Add(corner) == false)
                        continue;
                    int rim = find(corner);
                    sums.TryGetValue(rim, out Vector4d sum);
                    sums[rim] = new Vector4d(sum.x + at[corner].x, sum.y + at[corner].y, sum.z + at[corner].z, sum.w + 1);
                }
            var closed = new DMesh3(m);
            double fans = 0;
            foreach (Index2i e in order) {
                Vector4d sum = sums[find(e.a)];
                var middle = new Vector3d(sum.x / sum.w, sum.y / sum.w, sum.z / sum.w);
                int n = edges[e];
                Vector3d from = at[n > 0 ? e.b : e.a], to = at[n > 0 ? e.a : e.b];
                fans += Math.Abs(n) * MathUtil.Area(from, to, middle);
                for (int k = Math.Abs(n); k > 0; --k)
                    closed.AppendTriangle(closed.AppendVertex(from), closed.AppendVertex(to), closed.AppendVertex(middle));
            }
            rims = sums.Count;
            return fans <= maxShare * surface ? closed : null;
        }
    }
}
