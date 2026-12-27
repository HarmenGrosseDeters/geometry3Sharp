using System;
using System.Collections.Generic;
using g3;

namespace gs
{
    // hole fills that cover an opening there and back
    public partial class MeshAutoRepair
    {
        const int MaxFoldedLoop = 500;      // (the least-area triangulation is cubic in the loop's vertices)
        const double MinFoldedArea = 0.05;  // of the squared size of the loop: both layers over an opening that is 1/40 as wide as long

        // how many times the least area a fill must have to count as folded. Where the least fill is flat, it is the right one. A hole that is not flat and passes the same corners
        // twice, eg between boxes that share faces, can need three times the least area
        const double MinFoldFlat = 2, MinFold = 6, Flat = 1.1;
        internal int FoldedFillsForTests;

        // MinimalHoleFill can close a long narrow hole that runs around an opening (the rim of a door frame) with a surface that covers the opening twice, there and
        // back. A fill of much more than the least area that the loop needs is replaced by the triangulation of least area
        bool replace_folded_fill(EdgeLoop loop, MinimalHoleFill filler)
        {
            int n = loop.VertexCount;
            if (n < 5 || n > MaxFoldedLoop)
                return false;
            Vector3d[] p = Array.ConvertAll(loop.Vertices, Mesh.GetVertex);
            Vector3d o = p[0], vector = Vector3d.Zero;
            for (int i = 1; i + 1 < n; ++i)
                vector += 0.5 * (p[i] - o).Cross(p[i + 1] - o);
            double area = 0;
            foreach (int tid in filler.FillTriangles)
                area += Mesh.GetTriArea(tid);
            AxisAlignedBox3d box = AxisAlignedBox3d.Empty;
            foreach (Vector3d q in p)
                box.Contain(q);
            // (no surface on the loop is smaller than its area vector; the fill of a narrow slit is there and back as well, but covers nothing)
            if (!(area > MinFoldFlat * vector.Length && area > MinFoldedArea * box.Diagonal.LengthSquared))
                return false;

            int[] old = filler.FillTriangles;
            var removed = new List<(int tid, Index3i tv, int gid)>();
            foreach (int tid in old) {
                removed.Add((tid, Mesh.GetTriangle(tid), Mesh.HasTriangleGroups ? Mesh.GetTriangleGroup(tid) : -1));
                Mesh.RemoveTriangle(tid, false, false);
            }
            List<Index3i> fill = least_area_fill(loop.Vertices, p, out double least);
            if (fill != null && area > (least <= Flat * vector.Length ? MinFoldFlat : MinFold) * least) {
                int gid = Mesh.AllocateTriangleGroup();
                var added = new List<int>();
                foreach (Index3i t in fill) {
                    int tid = Mesh.AppendTriangle(t, gid);
                    if (tid < 0)
                        break;
                    added.Add(tid);
                }
                if (added.Count == fill.Count) {
                    foreach (int v in filler.FillVertices)
                        if (Mesh.IsVertex(v) && Mesh.GetVtxEdgeCount(v) == 0)
                            Mesh.RemoveVertex(v);
                    ++FoldedFillsForTests;
                    return true;
                }
                foreach (int tid in added)
                    Mesh.RemoveTriangle(tid, false, false);
            }
            foreach (var r in removed)
                Mesh.InsertTriangle(r.tid, r.tv, r.gid);
            return false;
        }

        // the triangulation of the loop with the least area, null if there is none. A chord that is an edge of the mesh already is not used
        internal List<Index3i> least_area_fill(int[] v, Vector3d[] p, out double least)
        {
            int n = v.Length;
            var best = new double[n, n];
            var mid = new int[n, n];
            for (int len = 2; len < n; ++len) {
                for (int i = 0; i + len < n; ++i) {
                    int k = i + len;
                    best[i, k] = double.MaxValue;
                    if (len < n - 1 && (v[i] == v[k] || Mesh.FindEdge(v[i], v[k]) != DMesh3.InvalidID))
                        continue;
                    Vector3d d = p[k] - p[i];
                    for (int m = i + 1; m < k; ++m) {
                        if (best[i, m] == double.MaxValue || best[m, k] == double.MaxValue)
                            continue;
                        double a = best[i, m] + best[m, k] + 0.5 * d.Cross(p[m] - p[i]).Length;
                        if (a < best[i, k]) {
                            best[i, k] = a;
                            mid[i, k] = m;
                        }
                    }
                }
            }
            least = best[0, n - 1];
            if (!(least < double.MaxValue))
                return null;
            var fill = new List<Index3i>();
            var todo = new Stack<Index2i>();
            todo.Push(new Index2i(0, n - 1));
            while (todo.Count > 0) {
                Index2i e = todo.Pop();
                if (e.b - e.a < 2)
                    continue;
                int m = mid[e.a, e.b];
                fill.Add(new Index3i(v[e.b], v[m], v[e.a]));
                todo.Push(new Index2i(e.a, m));
                todo.Push(new Index2i(m, e.b));
            }
            return fill;
        }
    }
}
