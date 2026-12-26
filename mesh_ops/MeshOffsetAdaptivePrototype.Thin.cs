using System;
using System.Collections.Generic;
using System.Linq;
using g3;

namespace gs
{
    // Thin triangles of the contour with cells of several sizes (#3201). Where a face would leave its cells the contour gets one more point, on an edge of the grid. With large cells that
    // point often lies nearly on another one, or nearly on a side of the face: a needle. Such a point is moved onto a neighbour where that leaves fewer thin triangles, the surface
    // hardly moves and nothing crosses. The changed triangles lose the certificate of their cells, so that they are measured
    public partial class MeshOffsetAdaptivePrototype
    {
        internal double ThinAngleDeg = 1.5;             // triangles with a smaller angle (0: off)
        internal int ThinFound { get; private set; }
        internal int ThinRemoved { get; private set; }
        internal double MaxThinMove = 0.05;             // in cells
        const double MinTurnCos = 0.5;                 // (thin triangles beside a needle say little about the surface: nothing may cross, and the move is short)

        // the sine of the smallest angle: twice the area over the product of the two longer sides
        static double SmallestSine(Vector3d a, Vector3d b, Vector3d c)
        {
            double x = a.Distance(b), y = b.Distance(c), z = c.Distance(a), s = Math.Min(x, Math.Min(y, z));
            double longer = s == x ? y * z : s == y ? x * z : x * y;
            return longer > 0 ? (b - a).Cross(c - a).Length / longer : 0;
        }

        sealed class NearTriangles
        {
            readonly DMesh3 mesh; readonly double size; readonly Vector3d origin;
            readonly Dictionary<Vector3i, List<int>> at = new Dictionary<Vector3i, List<int>>();
            public NearTriangles(DMesh3 m, Vector3d o, double s) { mesh = m; origin = o; size = s; }
            Vector3i Cell(Vector3d p) { return new Vector3i((int)Math.Floor((p.x - origin.x) / size), (int)Math.Floor((p.y - origin.y) / size), (int)Math.Floor((p.z - origin.z) / size)); }
            IEnumerable<Vector3i> Cells(AxisAlignedBox3d b)
            {
                Vector3i lo = Cell(b.Min), hi = Cell(b.Max);
                for (int l = lo.z; l <= hi.z; ++l) for (int j = lo.y; j <= hi.y; ++j) for (int i = lo.x; i <= hi.x; ++i) yield return new Vector3i(i, j, l);
            }
            public void Watch(AxisAlignedBox3d b) { foreach (Vector3i c in Cells(b)) if (!at.ContainsKey(c)) at[c] = new List<int>(); }
            public void Add(int t)
            {
                List<int> l;
                foreach (Vector3i c in Cells(mesh.GetTriBounds(t))) if (at.TryGetValue(c, out l)) l.Add(t);
            }
            public bool Watched(int t)
            {
                foreach (Vector3i c in Cells(mesh.GetTriBounds(t))) if (at.ContainsKey(c)) return true;
                return false;
            }
            // false: a part of the box is not watched
            public bool Find(AxisAlignedBox3d b, HashSet<int> found)
            {
                foreach (Vector3i c in Cells(b)) {
                    List<int> l;
                    if (!at.TryGetValue(c, out l)) return false;
                    foreach (int t in l) if (mesh.IsTriangle(t)) found.Add(t);
                }
                return true;
            }
        }

        void MergeThin(DMesh3 mesh, AdaptiveOctree octree, List<TriCertMeta> meta)
        {
            ThinFound = ThinRemoved = 0;
            if (!(ThinAngleDeg > 0)) return;
            double h = octree.H, limit = Math.Sin(ThinAngleDeg * MathUtil.Deg2Rad);
            var isThin = new bool[mesh.MaxTriangleID];
            Action<int> look = (t) => {
                if (!mesh.IsTriangle(t)) return;
                Index3i v = mesh.GetTriangle(t);
                isThin[t] = SmallestSine(mesh.GetVertex(v.a), mesh.GetVertex(v.b), mesh.GetVertex(v.c)) < limit && !InSmallCells(mesh, v, octree);
            };
            if (UseParallel && isThin.Length > 1000) gParallel.ForIndex(isThin.Length, look);
            else for (int t = 0; t < isThin.Length; ++t) look(t);
            var thin = new List<int>();
            for (int t = 0; t < isThin.Length; ++t) if (isThin[t]) thin.Add(t);
            ThinFound = thin.Count;
            if (thin.Count == 0) return;

            var near = new NearTriangles(mesh, octree.Origin, 4 * h);
            foreach (int t in thin) {
                Index3i v = mesh.GetTriangle(t);
                AxisAlignedBox3d box = AxisAlignedBox3d.Empty;
                for (int k = 0; k < 3; ++k) foreach (int n in mesh.VtxTrianglesItr(v[k])) box.Contain(mesh.GetTriBounds(n));
                near.Watch(box);
            }
            var beside = new bool[mesh.MaxTriangleID];
            Action<int> watched = (t) => { beside[t] = mesh.IsTriangle(t) && near.Watched(t); };      // (reads only)
            if (UseParallel && beside.Length > 1000) gParallel.ForIndex(beside.Length, watched);
            else for (int t = 0; t < beside.Length; ++t) watched(t);
            for (int t = 0; t < beside.Length; ++t) if (beside[t]) near.Add(t);

            var queue = new Queue<int>(thin);
            var options = new List<KeyValuePair<double, Index2i>>();
            while (queue.Count > 0 && !CancelF()) {
                int t = queue.Dequeue();
                if (!mesh.IsTriangle(t)) continue;
                Index3i v = mesh.GetTriangle(t);
                if (!(SmallestSine(mesh.GetVertex(v.a), mesh.GetVertex(v.b), mesh.GetVertex(v.c)) < limit)) continue;
                options.Clear();
                for (int k = 0; k < 3; ++k)
                    foreach (int keep in mesh.VtxVerticesItr(v[k])) {
                        double sine = MergedSine(mesh, keep, v[k], limit, MaxThinMove * h);
                        if (sine > 0) options.Add(new KeyValuePair<double, Index2i>(sine, new Index2i(keep, v[k])));
                    }
                options.Sort((a, b) => a.Key != b.Key ? b.Key.CompareTo(a.Key) : a.Value.a != b.Value.a ? a.Value.a.CompareTo(b.Value.a) : a.Value.b.CompareTo(b.Value.b));
                foreach (var option in options) {
                    int keep = option.Value.a, gone = option.Value.b;
                    if (!StaysApart(mesh, keep, gone, near)) continue;
                    List<int> around = mesh.VtxTrianglesItr(gone).ToList();
                    foreach (int n in around) {
                        Index3i w = mesh.GetTriangle(n);
                        for (int k = 0; k < 3; ++k) Unproven(octree, mesh.GetVertex(w[k]));
                    }
                    DMesh3.EdgeCollapseInfo info;
                    if (mesh.CollapseEdge(keep, gone, out info) != MeshResult.Ok) continue;
                    ++ThinRemoved;
                    foreach (int n in around) {
                        if (n < meta.Count) meta[n] = default(TriCertMeta);
                        if (mesh.IsTriangle(n)) near.Add(n);
                    }
                    foreach (int n in mesh.VtxTrianglesItr(keep)) queue.Enqueue(n);      // (each time one vertex less, so this ends)
                    break;
                }
            }
        }

        static void Unproven(AdaptiveOctree octree, Vector3d p)
        {
            OctreeLeaf leaf = octree.FindLeafAtFineCell((int)Math.Floor((p.x - octree.Origin.x) / octree.H), (int)Math.Floor((p.y - octree.Origin.y) / octree.H), (int)Math.Floor((p.z - octree.Origin.z) / octree.H));
            if (leaf != null && leaf.Level > 0) leaf.SlabValidForCert = false;
        }

        // (the part that a repair joins to stays as it is)
        bool InSmallCells(DMesh3 mesh, Index3i v, AdaptiveOctree octree)
        {
            if (SmallCells == null) return false;
            for (int k = 0; k < 3; ++k) {
                Vector3d p = mesh.GetVertex(v[k]);
                if (SmallCells[1].Contains(OctreeKey.Pack3((int)Math.Floor((p.x - octree.Origin.x) / octree.H) >> 1, (int)Math.Floor((p.y - octree.Origin.y) / octree.H) >> 1, (int)Math.Floor((p.z - octree.Origin.z) / octree.H) >> 1))) return true;
            }
            return false;
        }

        // the smallest sine around gone once it is moved onto keep; 0: not allowed, or no gain
        static double MergedSine(DMesh3 mesh, int keep, int gone, double limit, double move)
        {
            Vector3d p = mesh.GetVertex(keep), g = mesh.GetVertex(gone), sum = Vector3d.Zero;
            double before = 2, after = 2, off = double.MaxValue;
            int thinBefore = 0, thinAfter = 0;
            foreach (int t in mesh.VtxTrianglesItr(gone)) sum += mesh.GetTriArea(t) * mesh.GetTriNormal(t);
            Vector3d turn = sum.Normalized;
            foreach (int t in mesh.VtxTrianglesItr(gone)) {
                Index3i v = mesh.GetTriangle(t);
                Vector3d a = mesh.GetVertex(v.a), b = mesh.GetVertex(v.b), c = mesh.GetVertex(v.c);
                double old = SmallestSine(a, b, c);
                before = Math.Min(before, old);
                if (old < limit) ++thinBefore;
                if (v.a == keep || v.b == keep || v.c == keep) continue;
                Vector3d n = old < limit ? turn : (b - a).Cross(c - a).Normalized;
                if (v.a == gone) a = p; else if (v.b == gone) b = p; else c = p;
                double now = SmallestSine(a, b, c);
                after = Math.Min(after, now);
                if (now < limit) ++thinAfter;
                if (!(old < limit && now < limit) && !((b - a).Cross(c - a).Normalized.Dot(n) > MinTurnCos)) return 0;      // (a strip thinner than the move may face anywhere)
                off = Math.Min(off, new DistPoint3Triangle3(g, new Triangle3d(a, b, c)).GetSquared());
            }
            if (after > 1 || off > move * move) return 0;
            if (thinAfter < thinBefore && after >= before) return after;
            // (several points in one place, as where the surface runs along an edge of the grid: one less, and the others have their turn)
            return thinAfter <= thinBefore && p.Distance(g) <= move ? 1e-3 * after : 0;
        }

        // nothing crosses once gone is moved onto keep
        static bool StaysApart(DMesh3 mesh, int keep, int gone, NearTriangles near)
        {
            AxisAlignedBox3d box = AxisAlignedBox3d.Empty;
            foreach (int t in mesh.VtxTrianglesItr(gone)) box.Contain(mesh.GetTriBounds(t));
            var found = new HashSet<int>();
            if (!near.Find(box, found)) return false;
            foreach (int t in mesh.VtxTrianglesItr(gone)) found.Add(t);
            // (the others crossed nothing before: only what touches a changed triangle can cross now)
            var turned = new List<AxisAlignedBox3d>();
            foreach (int t in mesh.VtxTrianglesItr(gone)) {
                Index3i v = mesh.GetTriangle(t);
                if (v.a == keep || v.b == keep || v.c == keep) continue;
                AxisAlignedBox3d b = AxisAlignedBox3d.Empty;
                for (int k = 0; k < 3; ++k) b.Contain(mesh.GetVertex(v[k] == gone ? keep : v[k]));
                turned.Add(b);
            }
            var part = new DMesh3();
            var map = new Dictionary<int, int>();
            foreach (int t in found.OrderBy(t => t)) {
                Index3i v = mesh.GetTriangle(t);
                bool moved = false;
                for (int k = 0; k < 3; ++k) if (v[k] == gone) { v[k] = keep; moved = true; }
                if (v.a == v.b || v.b == v.c || v.c == v.a) continue;
                if (!moved) {
                    AxisAlignedBox3d b = mesh.GetTriBounds(t);
                    bool touches = false;
                    for (int i = 0; i < turned.Count && !touches; ++i) touches = turned[i].IntersectsOrTouches(b);
                    if (!touches) continue;
                }
                for (int k = 0; k < 3; ++k) {
                    int id;
                    if (!map.TryGetValue(v[k], out id)) map[v[k]] = id = part.AppendVertex(mesh.GetVertex(v[k]));
                    v[k] = id;
                }
                if (part.AppendTriangle(v) < 0) return false;
            }
            return !MeshRepairMetrics.HasSelfIntersections(part);
        }
    }
}
