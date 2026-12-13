using System;
using System.Collections.Generic;
using g3;

namespace gs
{
    /// <summary>
    /// Self-intersection check of a hole fill (#2657): do the new triangles of a fill intersect each other or a triangle of the rest of
    /// the mesh (pairs that share a vertex or an edge meet only there: judged as MeshRepairMetrics.HasSelfIntersections does, exactly)?
    /// Degenerate triangles are skipped, as that metric skips them. Cost: the rest of the mesh is tested by its box against the box of
    /// the new triangles, the candidates against the new triangles by box, then exactly; no tree of the whole mesh.
    /// </summary>
    internal static class HoleFillIntersections
    {
        /// <summary> pairs found, by kind; each counted once </summary>
        internal struct Result
        {
            /// <summary> pairs of two new triangles </summary>
            public int NewNew;
            /// <summary> pairs of a new triangle and a triangle outside the fill </summary>
            public int NewOld;
            public bool Any { get { return NewNew + NewOld > 0; } }
        }

        /// <summary>
        /// the intersections of the triangles newTris of mesh with each other and with the other triangles; with
        /// stopAtFirst the search ends at the first pair found (the counts are then 0 or 1 in one field)
        /// </summary>
        internal static Result Find(DMesh3 mesh, IList<int> newTris, bool stopAtFirst)
        {
            var res = new Result();
            int n = newTris.Count;
            if (n == 0)
                return res;
            var isNew = new HashSet<int>(newTris);
            var tri = new Triangle3d[n];
            var box = new AxisAlignedBox3d[n];
            var alive = new bool[n];
            var all = AxisAlignedBox3d.Empty;
            for (int i = 0; i < n; ++i) {
                int t = newTris[i];
                tri[i] = new Triangle3d(mesh.GetVertex(mesh.GetTriangle(t).a), mesh.GetVertex(mesh.GetTriangle(t).b), mesh.GetVertex(mesh.GetTriangle(t).c));
                alive[i] = !ExactTriangleIntersection.IsDegenerate(ref tri[i]);
                box[i] = new AxisAlignedBox3d(tri[i].V0); box[i].Contain(tri[i].V1); box[i].Contain(tri[i].V2);
                if (alive[i]) all.Contain(box[i]);
            }
            // new against new
            for (int i = 0; i < n; ++i) {
                if (!alive[i]) continue;
                for (int j = i + 1; j < n; ++j) {
                    if (!alive[j] || !box[i].Intersects(box[j])) continue;
                    if (Remesher.pair_intersects(mesh.GetTriangle(newTris[i]), ref tri[i], mesh.GetTriangle(newTris[j]), ref tri[j])) {
                        res.NewNew++;
                        if (stopAtFirst) return res;
                    }
                }
            }
            // new against the rest of the mesh: the rest inside the box of the new triangles first
            var cand = new List<int>();
            foreach (int t in mesh.TriangleIndices()) {
                if (isNew.Contains(t)) continue;
                Index3i it = mesh.GetTriangle(t);
                Vector3d a = mesh.GetVertex(it.a), b = mesh.GetVertex(it.b), c = mesh.GetVertex(it.c);
                var tb = new AxisAlignedBox3d(a); tb.Contain(b); tb.Contain(c);
                if (tb.Intersects(all))
                    cand.Add(t);
            }
            foreach (int t in cand) {
                Index3i it = mesh.GetTriangle(t);
                var T = new Triangle3d(mesh.GetVertex(it.a), mesh.GetVertex(it.b), mesh.GetVertex(it.c));
                if (ExactTriangleIntersection.IsDegenerate(ref T)) continue;
                var tb = new AxisAlignedBox3d(T.V0); tb.Contain(T.V1); tb.Contain(T.V2);
                for (int i = 0; i < n; ++i) {
                    if (!alive[i] || !box[i].Intersects(tb)) continue;
                    if (Remesher.pair_intersects(mesh.GetTriangle(newTris[i]), ref tri[i], it, ref T)) {
                        res.NewOld++;
                        if (stopAtFirst) return res;
                    }
                }
            }
            return res;
        }
    }
}
