using System;
using System.Collections.Generic;
using g3;

namespace gs
{
    // cracks whose two sides are split at different places
    public partial class MeshAutoRepair
    {
        // Two boundary edges that run along each other in opposite directions are the two sides of a crack. Where one side has a corner inside the other's edge
        // (a T-junction), that edge is split there, so that both sides have the same corners and repair_cracks() joins them. The shape stays: an edge moves by at
        // most the tolerance. Only pairs of edges are compared, whatever loops they are part of: where many such cracks meet, their loops run through each other,
        // and a fill of such a loop is no wall of the model. Returns the number of splits
        int split_cracks_alike()
        {
            crackCorners.Clear();
            double tol = Math.Max(EffectiveRepairTolerance, fileRounding);
            var edges = new List<CrackSide>();
            foreach (int eid in Mesh.BoundaryEdgeIndices()) {
                Index2i ev = Mesh.GetOrientedBoundaryEdgeV(eid);
                var e = new CrackSide { Eid = eid, A = Mesh.GetVertex(ev.a), B = Mesh.GetVertex(ev.b) };
                // (a triangle without area, its three points in a line, is no side of a crack: its splits would stay as more such triangles)
                if (e.A.Distance(e.B) > 2 * tol && e.LineDistance(Mesh.GetVertex(Mesh.GetEdgeOpposingV(eid).a), out _) > tol)
                    edges.Add(e);
            }
            if (edges.Count < 2 || Cancelled())
                return 0;
            var boxes = new List<AxisAlignedBox3d>(edges.Count);
            foreach (CrackSide e in edges) {
                var box = new AxisAlignedBox3d(e.A);
                box.Contain(e.B);
                box.Expand(tol);
                boxes.Add(box);
            }
            var tree = new TriangleBoxTree(new List<AxisAlignedBox3d>(boxes));
            var hits = new List<int>();
            var corners = new List<KeyValuePair<double, Vector3d>>[edges.Count];
            for (int i = 0; i < edges.Count; ++i) {
                if (Cancelled())
                    return 0;
                add_corners(edges, tree, hits, i, edges[i].A, edges[i].B, tol, corners);
                add_corners(edges, tree, hits, i, edges[i].B, edges[i].A, tol, corners);
            }
            int splits = 0;
            for (int i = 0; i < edges.Count; ++i) {
                if (corners[i] == null)
                    continue;
                corners[i].Sort((p, q) => p.Key.CompareTo(q.Key));
                // from A to B: the rest of the edge starts at the last new vertex
                int eid = edges[i].Eid, start = Mesh.GetOrientedBoundaryEdgeV(eid).a, end = Mesh.GetOrientedBoundaryEdgeV(eid).b;
                Vector3d last = edges[i].A;
                foreach (var corner in corners[i]) {
                    if (corner.Value.Distance(last) <= tol)
                        continue;
                    eid = Mesh.FindEdge(start, end);
                    if (Mesh.SplitEdge(eid, out DMesh3.EdgeSplitInfo info) != MeshResult.Ok)
                        break;
                    Mesh.SetVertex(info.vNew, corner.Value);
                    crackCorners.Add(info.vNew);
                    start = info.vNew;
                    last = corner.Value;
                    ++splits;
                }
            }
            return splits;
        }

        // the new corners of the last split_cracks_alike()
        readonly List<int> crackCorners = new List<int>();

        // After the crack step: a new corner whose two edges are both still open has joined nothing, eg where three open edges lie on each other. It is taken back: the hole would run along one of
        // these edges and back, and no fill of such a loop is a wall of the model. Returns the number of corners taken back
        int undo_useless_splits()
        {
            int undone = 0;
            // (the last one first: then a corner has three edges, the two halves and the one to the opposite corner of the triangle that was split, unless another one in that triangle stays)
            for (int i = crackCorners.Count - 1; i >= 0; --i) {
                int v = crackCorners[i];
                if (Mesh.IsVertex(v) == false || Mesh.GetVtxEdgeCount(v) != 3)
                    continue;
                int open = 0, end = DMesh3.InvalidID;
                foreach (int eid in Mesh.VtxEdgesItr(v)) {
                    if (Mesh.IsBoundaryEdge(eid) == false)
                        continue;
                    ++open;
                    Index2i ev = Mesh.GetEdgeV(eid);
                    end = ev.a == v ? ev.b : ev.a;
                }
                if (open == 2 && Mesh.CollapseEdge(end, v, out DMesh3.EdgeCollapseInfo info) == MeshResult.Ok)
                    ++undone;
            }
            return undone;
        }

        internal int SplitCracksForTests()
        {
            compute_tolerances();
            return split_cracks_alike();
        }

        internal int UndoUselessSplitsForTests() { return undo_useless_splits(); }

        // w is an end of edge i, x its other end: a corner of every edge that it lies on. (The tree is asked for the point, not for the box of the edge: that of a long
        // slanted edge meets nearly all others)
        static void add_corners(List<CrackSide> edges, TriangleBoxTree tree, List<int> hits, int i, Vector3d w, Vector3d x, double tol, List<KeyValuePair<double, Vector3d>>[] corners)
        {
            hits.Clear();
            tree.Query(new AxisAlignedBox3d(w), hits);
            foreach (int k in hits) {
                if (k != i && edges[i].Direction.Dot(edges[k].Direction) < 0)
                    add_corner(edges[k], w, x, tol, ref corners[k]);
            }
        }

        // w is an end of another boundary edge, x its other end: w is a corner of the crack if it lies inside e and the two edges run along each other from there
        static void add_corner(CrackSide e, Vector3d w, Vector3d x, double tol, ref List<KeyValuePair<double, Vector3d>> corners)
        {
            // (both edges are longer than the tolerance, so they share more than a point)
            if (e.LineDistance(w, out double t) > tol || !(t > 0 && t < 1) || w.Distance(e.A) <= tol || w.Distance(e.B) <= tol)
                return;
            if (e.LineDistance(x, out double tx) > tol && tx >= 0 && tx <= 1)
                return;
            // (where the other edge goes on beyond the end of e, that end has to lie on it)
            if ((tx < 0 || tx > 1) && new CrackSide { A = w, B = x }.LineDistance(tx < 0 ? e.A : e.B, out _) > tol)
                return;
            (corners ?? (corners = new List<KeyValuePair<double, Vector3d>>())).Add(new KeyValuePair<double, Vector3d>(t, w));
        }

        // a boundary edge, from A to B as its triangle runs
        struct CrackSide
        {
            public int Eid;
            public Vector3d A, B;
            public Vector3d Direction => B - A;
            // the distance of p to the line; t: its place on the edge (0 at A, 1 at B)
            public double LineDistance(Vector3d p, out double t)
            {
                Vector3d d = B - A;
                t = (p - A).Dot(d) / d.LengthSquared;
                return (p - A - d * t).Length;
            }
        }
    }
}
