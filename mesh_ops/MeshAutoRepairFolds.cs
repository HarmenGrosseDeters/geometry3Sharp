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
        const double MinFold = 2;           // a folded fill has this many times the least area
        // Only where the least fill is flat, it is the right one. A fill of many times the least area that is not flat can be right, eg between boxes that share faces, or where the end of
        // a thin leg is missing, whose front and back lie close to each other
        const double Flat = 1.1;
        internal int FoldedFillsForTests;

        sealed class FoldedFill
        {
            public MinimalHoleFill Filler;
            public List<Index3i> Old = new List<Index3i>(), New;
            public int[] Added;     // the triangles that are in the mesh now
        }

        // MinimalHoleFill can close a long narrow hole that runs around an opening (the rim of a door frame) with a surface that covers the opening twice, there and
        // back. A fill of much more than the least area that the loop needs is replaced by the triangulation of least area, but not by one that meets the mesh where the old one did not
        void replace_folded_fills()
        {
            var folded = new List<FoldedFill>();
            foreach (var (loop, filler) in minimalFills) {
                if (Cancelled())
                    return;
                List<Index3i> fill = unfolded_fill(loop, filler);
                if (fill == null)
                    continue;
                var f = new FoldedFill() { Filler = filler, New = fill, Added = filler.FillTriangles };
                foreach (int tid in filler.FillTriangles)
                    f.Old.Add(Mesh.GetTriangle(tid));
                if (exchange(f, f.New))
                    folded.Add(f);
            }
            if (folded.Count == 0)
                return;
            HashSet<int> meeting = intersecting_triangles(folded.ConvertAll(f => f.Added));
            List<FoldedFill> back = folded.FindAll(f => Array.Exists(f.Added, meeting.Contains) && exchange(f, f.Old));
            if (back.Count > 0) {
                meeting = intersecting_triangles(back.ConvertAll(f => f.Added));
                back.RemoveAll(f => Array.Exists(f.Added, meeting.Contains) && exchange(f, f.New));
            }
            foreach (FoldedFill f in folded) {
                if (back.Contains(f)) {
                    f.Filler.FillTriangles = f.Added;
                    continue;
                }
                minimalFills.RemoveAll(x => x.filler == f.Filler);
                foreach (int v in f.Filler.FillVertices)
                    if (Mesh.IsVertex(v) && Mesh.GetVtxEdgeCount(v) == 0)
                        Mesh.RemoveVertex(v);
                ++FoldedFillsForTests;
            }
        }

        // the triangles of f in the mesh are replaced by these; false: not possible, and nothing is changed
        bool exchange(FoldedFill f, List<Index3i> by)
        {
            var before = Array.ConvertAll(f.Added, Mesh.GetTriangle);
            int old = Mesh.HasTriangleGroups && f.Added.Length > 0 ? Mesh.GetTriangleGroup(f.Added[0]) : -1;
            foreach (int tid in f.Added)
                Mesh.RemoveTriangle(tid, false, false);
            f.Added = append(by, old);
            if (f.Added != null)
                return true;
            f.Added = append(before, old);
            return false;
        }

        int[] append(IList<Index3i> triangles, int gid)
        {
            var added = new List<int>();
            foreach (Index3i t in triangles) {
                int tid = Mesh.AppendTriangle(t, gid);
                if (tid < 0) {
                    foreach (int a in added)
                        Mesh.RemoveTriangle(a, false, false);
                    return null;
                }
                added.Add(tid);
            }
            return added.ToArray();
        }

        // the fill of least area, if that of filler is folded, else null
        List<Index3i> unfolded_fill(EdgeLoop loop, MinimalHoleFill filler)
        {
            int n = loop.VertexCount;
            if (n < 5 || n > MaxFoldedLoop)
                return null;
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
            if (!(area > MinFold * vector.Length && area > MinFoldedArea * box.Diagonal.LengthSquared))
                return null;
            List<Index3i> fill = least_area_fill(loop.Vertices, p, new HashSet<int>(filler.FillTriangles), out double least);
            return fill != null && least <= Flat * vector.Length && area > MinFold * least ? fill : null;
        }

        /// <summary> a triangle with less than this share of its longest side squared is none: three corners on a straight edge cost no area, but leave a triangle without any </summary>
        const double MinLeastTriangle = 1e-8;

        // the triangulation of the loop with the least area, null if there is none. A chord that is an edge of the mesh already, not only of the triangles in own, is not used
        internal List<Index3i> least_area_fill(int[] v, Vector3d[] p, HashSet<int> own, out double least)
        {
            int n = v.Length;
            var best = new double[n, n];
            var mid = new int[n, n];
            for (int len = 2; len < n; ++len) {
                for (int i = 0; i + len < n; ++i) {
                    int k = i + len;
                    best[i, k] = double.MaxValue;
                    if (len < n - 1 && (v[i] == v[k] || other_edge(v[i], v[k], own)))
                        continue;
                    Vector3d d = p[k] - p[i];
                    for (int m = i + 1; m < k; ++m) {
                        if (best[i, m] == double.MaxValue || best[m, k] == double.MaxValue)
                            continue;
                        double area = 0.5 * d.Cross(p[m] - p[i]).Length;
                        if (area < MinLeastTriangle * Math.Max(d.LengthSquared, Math.Max((p[m] - p[i]).LengthSquared, (p[m] - p[k]).LengthSquared)))
                            continue;
                        double a = best[i, m] + best[m, k] + area;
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

        bool other_edge(int a, int b, HashSet<int> own)
        {
            int e = Mesh.FindEdge(a, b);
            if (e == DMesh3.InvalidID)
                return false;
            Index2i t = Mesh.GetEdgeT(e);
            return own.Contains(t.a) == false || (t.b != DMesh3.InvalidID && own.Contains(t.b) == false);
        }
    }
}
