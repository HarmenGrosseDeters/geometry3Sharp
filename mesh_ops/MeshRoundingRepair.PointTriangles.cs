using System;
using System.Collections.Generic;

namespace g3
{
    // the last step of MovePointsAtOpenEdges (#4491, docs/internal/design/SAFE_ROUNDING.md section 9.8): triangles with two corners at one exact point are taken out
    public partial class MeshRoundingRepair
    {
        /// <summary> the triangles with two corners at one exact point that the last Apply took out (MovePointsAtOpenEdges) </summary>
        internal int PointTrianglesRemoved;

        // Such a triangle A, B, C (A and B at one point) has no area wherever the points go. It lies on the edge from that point to C, once in each direction, so without it the
        // surface is the same. The triangles beyond A-C and B-C are then joined along that edge, and a vertex that is left with several fans gets one copy per fan, as the
        // exact result stores them. All of them at once; where that is refused, group by group. Refused: two that can't be joined (the edge would be open on both sides). So no
        // edge gets open that was not: a closed result stays closed
        void take_out_point_triangles(List<Index2i> pairs, List<int> bad)
        {
            if (FixedHard || has_locks || PointIdF == null || atPosition == null || (long)pairs.Count + bad.Count > OpenEdgeMaxDefects)
                return;
            samplePoints = true;        // (is_point_triangle looks at whole points)
            List<int> all;
            try {
                all = bad.FindAll(is_point_triangle);
            } finally {
                samplePoints = false;
            }
            if (all.Count == 0)
                return;
            var ids = new List<int>(Mesh.MaxVertexID);
            for (int v = 0; v < Mesh.MaxVertexID; ++v)
                ids.Add(Mesh.IsVertex(v) ? PointIdF(v) : -1);
            if (take_out(all, ids) == false) {
                List<List<int>> groups = point_triangle_groups(all);
                if (groups.Count < 2)
                    return;
                // (each try copies the mesh: at most about 2 s of that)
                long copied = 0;
                foreach (List<int> g in groups)
                    if ((copied += Mesh.TriangleCount) <= 20000000)
                        take_out(g, ids);
            }
            if (PointTrianglesRemoved == 0)
                return;
            RemovedTriangles += PointTrianglesRemoved;
            // (the vertices that got a copy have an id too)
            PointIdF = (v) => v < ids.Count ? ids[v] : -1;
            // (without it false_contacts goes on counting the vertices that are gone)
            index_positions();
            bad.RemoveAll(t => Mesh.IsTriangle(t) == false);
            // (a safeguard: no crossing with such a triangle is known. The tree and lastPairs are not renewed: nothing asks them after this last step)
            pairs.RemoveAll(p => Mesh.IsTriangle(p.a) == false || Mesh.IsTriangle(p.b) == false);
            // (the contact edges at these triangles were not judged before. What was crossed at the start stays what it was)
            if (bad.Count == 0 && pairs.Count == 0 && false_contacts().Count == 0) {
                int first = InitialCrossedContacts;
                contact_order_stage(false);
                InitialCrossedContacts = first;
            }
        }

        // The exact points per vertex, for the mesh as it is after Apply. A copy that the step made has a new id, or that of a vertex the repair removed: it gets the point of
        // the vertex it was copied from. exact and pointId: the points and their ids before Apply (equal ids are equal points)
        internal ExactPoint3[] with_points_of_copies(ExactPoint3[] exact, int[] pointId)
        {
            if (PointTrianglesRemoved == 0)
                return exact;
            var at = new Dictionary<int, int>();
            for (int v = 0; v < pointId.Length; ++v)
                at[pointId[v]] = v;
            var all = new ExactPoint3[Math.Max(exact.Length, Mesh.MaxVertexID)];
            Array.Copy(exact, all, exact.Length);
            foreach (int v in Mesh.VertexIndices()) {
                int id = PointIdF(v);
                if (v >= pointId.Length || pointId[v] != id)
                    all[v] = exact[at[id]];
            }
            return all;
        }

        // for tests: the step alone on Mesh, on its triangles without an area; the number taken out
        internal int TakeOutPointTrianglesForTests()
        {
            index_positions();
            var flat = new List<int>();
            foreach (int t in Mesh.TriangleIndices())
                if (Mesh.GetTriArea(t) == 0)
                    flat.Add(t);
            PointTrianglesRemoved = 0;
            take_out_point_triangles(new List<Index2i>(), flat);
            return PointTrianglesRemoved;
        }

        // the triangles, those that share a vertex together, in the order of their smallest ids
        List<List<int>> point_triangle_groups(List<int> tris)
        {
            var at = new Dictionary<int, List<int>>();
            foreach (int t in tris)
                for (int k = 0; k < 3; ++k) {
                    int v = Mesh.GetTriangle(t)[k];
                    if (at.TryGetValue(v, out List<int> list) == false)
                        at[v] = list = new List<int>();
                    list.Add(t);
                }
            var groups = new List<List<int>>();
            var seen = new HashSet<int>();
            var sorted = new List<int>(tris);
            sorted.Sort();
            foreach (int start in sorted) {
                if (seen.Add(start) == false)
                    continue;
                var g = new List<int>() { start };
                for (int i = 0; i < g.Count; ++i)
                    for (int k = 0; k < 3; ++k)
                        foreach (int t in at[Mesh.GetTriangle(g[i])[k]])
                            if (seen.Add(t))
                                g.Add(t);
                g.Sort();
                groups.Add(g);
            }
            return groups;
        }

        // the other edge of the point triangle t between two exact points: two of its three are, and from is one of them. (By the points, not by the positions: the rounding can put
        // all three corners at one position, and then no edge has a length)
        int other_side(int t, int from, List<int> ids)
        {
            Index3i te = Mesh.GetTriEdges(t);
            for (int k = 0; k < 3; ++k) {
                Index2i ev = Mesh.GetEdgeV(te[k]);
                if (te[k] != from && (ids[ev.a] != ids[ev.b] || Mesh.GetVertex(ev.a) != Mesh.GetVertex(ev.b)))
                    return te[k];
            }
            return -1;
        }

        // the triangles out of the mesh and their neighbours joined; false: the mesh is as before
        bool take_out(List<int> tris, List<int> ids)
        {
            var gone = new HashSet<int>(tris);
            // the pairs of triangles that meet across the ones that go: from each edge between one that stays and one that goes, through to the other side
            var joins = new List<(int t1, int e1, int t2, int e2)>();
            foreach (int t in tris) {
                Index3i te = Mesh.GetTriEdges(t);
                for (int k = 0; k < 3; ++k) {
                    int stays = other_of(te[k], t);
                    if (stays < 0 || gone.Contains(stays))
                        continue;
                    int e = te[k], at = t;
                    while (at >= 0 && gone.Contains(at)) {
                        e = other_side(at, e, ids);
                        if (e < 0)
                            return false;       // (a safeguard: no such triangle is known)
                        at = other_of(e, at);
                    }
                    if (at >= 0 && te[k] < e)
                        joins.Add((stays, te[k], at, e));
                }
            }
            var before = new DMesh3(Mesh, false, MeshComponents.All);
            foreach (int t in tris)
                Mesh.RemoveTriangle(t, true, false);
            bool joined = true;
            foreach (var j in joins) {
                if (Mesh.IsEdge(j.e1) && Mesh.IsEdge(j.e2) && Mesh.IsBoundaryEdge(j.e1) && Mesh.IsBoundaryEdge(j.e2))
                    Mesh.MergeEdges(j.e1, j.e2, out _);
                // (or an earlier join has joined these two as well. That the two are neighbours is not enough: they can share another edge)
                joined = joined && (between(j.e1, j.t1, j.t2) || between(j.e2, j.t1, j.t2));
            }
            if (joined) {
                ExactMeshBoolean.split_bowties(Mesh, ids);
                PointTrianglesRemoved += tris.Count;
                return true;
            }
            Mesh.Copy(before, true, true, true);
            return false;
        }

        bool between(int edge, int t1, int t2) { return Mesh.IsEdge(edge) && Mesh.edge_has_t(edge, t1) && Mesh.edge_has_t(edge, t2); }

        int other_of(int edge, int t)
        {
            Index2i et = Mesh.GetEdgeT(edge);
            return et.a == t ? et.b : et.a;
        }
    }
}
