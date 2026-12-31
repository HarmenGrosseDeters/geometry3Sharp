using System;
using System.Collections.Generic;
using g3;

namespace gs
{
    // hole fills that cover an opening there and back
    public partial class MeshAutoRepair
    {
        const int MaxFoldedLoop = 2000;     // (the least-area triangulation is cubic in the loop's vertices: about 5 s at the limit)
        const double MinFoldedArea = 0.05;  // of the squared size of the loop: both layers over an opening that is 1/40 as wide as long
        const double MinFold = 2;           // a folded fill has this many times the least area
        // A fill of many times the least area can be right too, where it encloses something. A folded one encloses next to nothing: the space between it and the least one, over the area that it has
        // more, is thinner than this share of the loop's size (it is not zero: the rims of real door frames are not flat)
        const double MaxFoldThickness = 1e-2;
        const double MaxSlit = 1e-2;        // the hole is a slit if the least fill has at most this share of the area of the folded one
        internal int FoldedFillsForTests;

        sealed class FoldedFill
        {
            public MinimalHoleFill Filler;
            public List<Index3i> Old = new List<Index3i>(), New;
            public bool Slit;
            public int[] Added;     // the triangles that are in the mesh now
        }

        // MinimalHoleFill can close a long narrow hole that runs around an opening (the rim of a door frame) with a surface that covers the opening twice, there and
        // back. A fill of much more than the least area that the loop needs is replaced by the triangulation of least area, but not by one that meets the mesh.
        // After replace_intersecting_fills: where the old one meets the mesh, the fill of LiepaHoleFill is the better one.
        // The sides of a slit are so near to each other that its fill often touches the mesh beside it. The exact pipelines resolve that, and the slit stays closed; a sheet over the opening that the
        // slit runs around would cut through the walls there (#4098)
        void replace_folded_fills(List<(EdgeLoop loop, MinimalHoleFill filler)> fills)
        {
            var folded = new List<FoldedFill>();
            foreach (var (loop, filler) in fills) {
                if (Cancelled())
                    return;
                List<Index3i> fill = unfolded_fill(loop, filler, out bool slit);
                if (fill == null)
                    continue;
                var f = new FoldedFill() { Filler = filler, New = fill, Slit = slit, Added = filler.FillTriangles };
                foreach (int tid in filler.FillTriangles)
                    f.Old.Add(Mesh.GetTriangle(tid));
                if (exchange(f, f.New))
                    folded.Add(f);
            }
            if (folded.Count == 0)
                return;
            HashSet<int> meeting = intersecting_triangles(folded.ConvertAll(f => f.Added));
            foreach (FoldedFill f in folded) {
                if (!(f.Slit && KeepIntersectingFills) && Array.Exists(f.Added, meeting.Contains) && exchange(f, f.Old))
                    continue;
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
            int entry = pass_fill_of(f.Added);
            foreach (int tid in f.Added)
                Mesh.RemoveTriangle(tid, false, false);
            f.Added = append(by, old);
            bool done = f.Added != null;
            if (done == false)
                f.Added = append(before, old);
            if (entry >= 0)
                passFills[entry] = f.Added ?? new int[0];
            return done;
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

        // the fill of least area, if that of filler is folded, else null; slit: it closes a slit
        List<Index3i> unfolded_fill(EdgeLoop loop, MinimalHoleFill filler, out bool slit)
        {
            slit = false;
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
            if (fill == null || !(area > MinFold * least))
                return null;
            slit = least <= MaxSlit * area;
            return space_between(filler.FillTriangles, fill) <= MaxFoldThickness * box.Diagonal.Length * (area - least) ? fill : null;
        }

        // Three corners on a straight edge cost no area, but leave a triangle without any: one with less than this share of its longest side squared costs LeastPenalty of the squared size of the
        // loop, so it is taken only where every other way costs much more, eg to close a slit
        const double MinLeastTriangle = 1e-8, LeastPenalty = 1e-2;

        // the triangulation of the loop with the least area, null if there is none. A chord that is an edge of the mesh already, not only of the triangles in own, is not used
        internal List<Index3i> least_area_fill(int[] v, Vector3d[] p, HashSet<int> own, out double least)
        {
            int n = v.Length;
            AxisAlignedBox3d box = AxisAlignedBox3d.Empty;
            foreach (Vector3d q in p)
                box.Contain(q);
            double penalty = LeastPenalty * box.Diagonal.LengthSquared;
            var best = new double[n, n];        // (both ways round, so that both terms of the sum below lie in a row)
            var mid = new int[n, n];
            for (int len = 2; len < n; ++len) {
                if (Cancelled()) {        // (seconds for a loop of MaxFoldedLoop corners)
                    least = 0;
                    return null;
                }
                for (int i = 0; i + len < n; ++i) {
                    int k = i + len;
                    best[i, k] = best[k, i] = double.MaxValue;
                    if (len < n - 1 && (v[i] == v[k] || other_edge(v[i], v[k], own)))
                        continue;
                    Vector3d d = p[k] - p[i];
                    double least_here = double.MaxValue;
                    for (int m = i + 1; m < k; ++m) {
                        double rest = best[i, m] + best[k, m];
                        if (rest >= least_here)      // (no area is below 0; a pair without a fill is MaxValue)
                            continue;
                        double area = 0.5 * d.Cross(p[m] - p[i]).Length;
                        if (area < MinLeastTriangle * Math.Max(d.LengthSquared, Math.Max((p[m] - p[i]).LengthSquared, (p[m] - p[k]).LengthSquared)))
                            area += penalty;
                        double a = rest + area;
                        if (a < least_here) {
                            least_here = a;
                            mid[i, k] = m;
                        }
                    }
                    best[i, k] = best[k, i] = least_here;
                }
            }
            least = 0;
            if (!(best[0, n - 1] < double.MaxValue))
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
                least += 0.5 * (p[e.b] - p[e.a]).Cross(p[m] - p[e.a]).Length;
                todo.Push(new Index2i(e.a, m));
                todo.Push(new Index2i(m, e.b));
            }
            return fill;
        }

        double space_between(int[] fill, List<Index3i> other)
        {
            Vector3d o = Mesh.GetVertex(other[0].a);
            Func<Index3i, double> volume = t => (Mesh.GetVertex(t.a) - o).Dot((Mesh.GetVertex(t.b) - o).Cross(Mesh.GetVertex(t.c) - o));
            double sum = 0;
            foreach (int t in fill)
                sum += volume(Mesh.GetTriangle(t));
            foreach (Index3i t in other)
                sum -= volume(t);
            return Math.Abs(sum) / 6;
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
