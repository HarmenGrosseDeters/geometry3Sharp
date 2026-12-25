using System;
using System.Collections.Generic;
using System.Linq;
using System.Text;

namespace g3
{
    /// <summary>
    /// "Remesher" for DGraph2 
    /// </summary>
    public class DGraph2Resampler
    {
        public DGraph2 Graph;

        /// <summary>
        /// if this returns true, edge cannot be modified: it is not split or collapsed, and its two vertices stay where they are
        /// </summary>
        public Func<int, bool> FixedEdgeFilterF = (eid) => { return false; };


        public DGraph2Resampler(DGraph2 graph)
        {
            this.Graph = graph;
        }


        /// <summary>
        /// Split edges longer than fMaxLen (at their midpoints, recursively). An fMaxLen of 0 or less, with an edge to split,
        /// throws ArgumentException before the graph is changed (the splitting would never end). An edge longer than
        /// 2 fMaxLen whose midpoint rounds onto one of its end points (an edge of about one ulp of its coordinates) cannot
        /// get shorter and is not split.
        /// </summary>
        public void SplitToMaxEdgeLength(double fMaxLen)
        {
            List<int> queue = new List<int>();
            int NE = Graph.MaxEdgeID;
            for (int eid = 0; eid < NE; ++eid) {
                if (!Graph.IsEdge(eid))
                    continue;
                if (FixedEdgeFilterF(eid))
                    continue;
                Index2i ev = Graph.GetEdgeV(eid);
                double dist = Graph.GetVertex(ev.a).Distance(Graph.GetVertex(ev.b));
                if (dist > fMaxLen && fMaxLen <= 0)
                    throw new ArgumentException("DGraph2Resampler.SplitToMaxEdgeLength: fMaxLen must be positive", nameof(fMaxLen));
                if (dist > fMaxLen && (dist <= 2 * fMaxLen || split_shortens(ev))) {
                    DGraph2.EdgeSplitInfo splitInfo;
                    if (Graph.SplitEdge(eid, out splitInfo) == MeshResult.Ok && dist > 2 * fMaxLen) {
                        queue.Add(eid);
                        queue.Add(splitInfo.eNewBN);
                    }
                }
            }
            while (queue.Count > 0) {
                int eid = queue[queue.Count - 1];
                queue.RemoveAt(queue.Count - 1);
                if (!Graph.IsEdge(eid))
                    continue;
                Index2i ev = Graph.GetEdgeV(eid);
                double dist = Graph.GetVertex(ev.a).Distance(Graph.GetVertex(ev.b));
                if (dist > fMaxLen && (dist <= 2 * fMaxLen || split_shortens(ev))) {
                    DGraph2.EdgeSplitInfo splitInfo;
                    if (Graph.SplitEdge(eid, out splitInfo) == MeshResult.Ok && dist > 2 * fMaxLen) {
                        queue.Add(eid);
                        queue.Add(splitInfo.eNewBN);
                    }
                }
            }
        }





        // the midpoint SplitEdge places differs from both end points (else a split edge longer than 2 fMaxLen comes back
        // to the queue unchanged, forever)
        bool split_shortens(Index2i ev)
        {
            Vector2d a = Graph.GetVertex(ev.a), b = Graph.GetVertex(ev.b);
            Vector2d mid = 0.5 * (a + b);
            return mid != a && mid != b;
        }


        // a vertex of a fixed edge cannot be moved or removed
        bool is_fixed_vertex(int vid)
        {
            foreach (int eid in Graph.VtxEdgesItr(vid)) {
                if (FixedEdgeFilterF(eid))
                    return true;
            }
            return false;
        }


        /// <summary>
        /// Remove vertices that are colinear w/ their two neighbours, within angle tolerance, until none is left.
        /// Vertices of fixed edges stay.
        /// </summary>
        public void CollapseFlatVertices(double fMaxDeviationDeg = 5)
        {
            // [RMS] do modulo-indexing here to avoid pathological cases where we do things like
            // continually collapse a short edge adjacent to a long edge (which will result in crazy over-collapse)
            int N = Graph.MaxVertexID;
            if (N == 0)
                return;          // empty graph
            int nPrime = MathUtil.ModuloIterationStep(N);
            int[] order = new int[N], rank = new int[N];
            for (int k = 0, vid = 0; k < N; ++k, vid = (int)(((long)vid + nPrime) % N)) {
                order[k] = vid;
                rank[vid] = k;
            }

            // Passes over all vertices in this order, until one changes nothing. After the first pass only the two neighbours of a removed
            // vertex can have become flat, so only these are visited again, at their place in the order: in this pass or, if that is over, the
            // next one. A step is pass * N + rank.
            SortedSet<long> again = new SortedSet<long>();
            for (long step = 0; step < N || again.Count > 0; ++step) {
                if (step >= N) {
                    step = again.Min;
                    again.Remove(step);
                }
                Index2i nbrs;
                if (collapse_if_flat(order[(int)(step % N)], fMaxDeviationDeg, out nbrs) == false)
                    continue;
                for (int j = 0; j < 2; ++j) {
                    long next = (step / N) * N + rank[nbrs[j]];
                    if (next <= step)
                        next += N;
                    if (next >= N)          // (else the first pass still comes to it)
                        again.Add(next);
                }
            }
        }


        // remove the vertex if it has two neighbours, both edges can be modified and the angle between them is within the tolerance of 180 degrees
        bool collapse_if_flat(int vid, double fMaxDeviationDeg, out Index2i nbrs)
        {
            nbrs = new Index2i(DGraph2.InvalidID, DGraph2.InvalidID);
            if (!Graph.IsVertex(vid))
                return false;
            if (Graph.GetVtxEdgeCount(vid) != 2)
                return false;

            double open = Math.Abs(Graph.OpeningAngle(vid));
            if (open < 180 - fMaxDeviationDeg)
                return false;

            var edges = Graph.GetVtxEdges(vid);
            int eid = edges.First();
            int eid2 = edges.Last();
            if (FixedEdgeFilterF(eid) || FixedEdgeFilterF(eid2))
                return false;

            Index2i ev = Graph.GetEdgeV(eid), ev2 = Graph.GetEdgeV(eid2);
            nbrs = new Index2i((ev.a == vid) ? ev.b : ev.a, (ev2.a == vid) ? ev2.b : ev2.a);

            DGraph2.EdgeCollapseInfo collapseInfo;
            MeshResult result = Graph.CollapseEdge(nbrs.a, vid, out collapseInfo);
            if (result != MeshResult.Ok)
                throw new Exception("DGraph2Resampler.CollapseFlatVertices: failed!");
            return true;
        }







        /// <summary>
        /// Collapse edges shorter than fDegenLenThresh, each to one of its two vertices (that of a fixed edge). An edge between two fixed
        /// edges stays.
        /// </summary>
        public void CollapseDegenerateEdges(double fDegenLenThresh = MathUtil.Epsilonf)
        {
            bool done = false;
            int max_passes = 100;
            int pass_count = 0;
            while (done == false && pass_count++ < max_passes) {
                done = true;

                int N = Graph.MaxEdgeID;
                for ( int eid = 0; eid < N; eid++ ) {
                    if (!Graph.IsEdge(eid))
                        continue;
                    if (FixedEdgeFilterF(eid))
                        continue;
                    Index2i ev = Graph.GetEdgeV(eid);

                    Vector2d va = Graph.GetVertex(ev.a);
                    Vector2d vb = Graph.GetVertex(ev.b);
                    if ( va.Distance(vb) < fDegenLenThresh ) {
                        int keep = ev.a;
                        int remove = ev.b;
                        if (is_fixed_vertex(remove)) {
                            if (is_fixed_vertex(keep))
                                continue;
                            keep = ev.b; remove = ev.a;
                        }

                        DGraph2.EdgeCollapseInfo collapseInfo;
                        if (Graph.CollapseEdge(keep, remove, out collapseInfo) == MeshResult.Ok) {
                            done = false;
                        }
                    }

                };
            }
        }







        /// <summary>
        /// Collapse edges shorter than fMinLen to their middle. A vertex of a fixed edge and one that does not have two edges keep their
        /// position: the edge is collapsed to such a vertex (also from a sharp corner), and stays if it is between two of them. Otherwise it is
        /// collapsed to its sharp corner (below 140 degrees), and stays between two of these.
        /// </summary>
        public void CollapseToMinEdgeLength(double fMinLen)
        {
            double sharp_threshold_deg = 140.0f;

            double minLenSqr = fMinLen * fMinLen;
            bool done = false;
            int max_passes = 100;
            int pass_count = 0;
            while (done == false && pass_count++ < max_passes) {
                done = true;

                // [RMS] do modulo-indexing here to avoid pathological cases where we do things like
                // continually collapse a short edge adjacent to a long edge (which will result in crazy over-collapse)
                int N = Graph.MaxEdgeID;
                if (N == 0)
                    break;          // empty graph
                int nPrime = MathUtil.ModuloIterationStep(N);
                int cur_eid = 0;
                do {
                    int eid = cur_eid;
                    cur_eid = (cur_eid + nPrime) % N;

                    if (!Graph.IsEdge(eid))
                        continue;
                    if (FixedEdgeFilterF(eid))
                        continue;
                    Index2i ev = Graph.GetEdgeV(eid);

                    Vector2d va = Graph.GetVertex(ev.a);
                    Vector2d vb = Graph.GetVertex(ev.b);
                    double distSqr = va.DistanceSquared(vb);
                    if (distSqr < minLenSqr) {

                        int vtx_idx = -1;    // collapse to this vertex

                        // check valences. want to preserve positions of non-valence-2
                        int na = Graph.GetVtxEdgeCount(ev.a);
                        int nb = Graph.GetVtxEdgeCount(ev.b);
                        bool keep_a = (na != 2) || is_fixed_vertex(ev.a);
                        bool keep_b = (nb != 2) || is_fixed_vertex(ev.b);
                        if (keep_a && keep_b)
                            continue;
                        if (keep_a)
                            vtx_idx = 0;
                        else if (keep_b)
                            vtx_idx = 1;

                        // check opening angles. want to preserve sharp(er) angles
                        if (vtx_idx == -1) {
                            double opena = Math.Abs(Graph.OpeningAngle(ev.a));
                            double openb = Math.Abs(Graph.OpeningAngle(ev.b));
                            if (opena < sharp_threshold_deg && openb < sharp_threshold_deg)
                                continue;
                            else if (opena < sharp_threshold_deg)
                                vtx_idx = 0;
                            else if (openb < sharp_threshold_deg)
                                vtx_idx = 1;
                        }

                        Vector2d newPos = (vtx_idx == -1) ? 0.5 * (va + vb) : ((vtx_idx == 0) ? va : vb);

                        int keep = ev.a, remove = ev.b;
                        if (vtx_idx == 1) {
                            remove = ev.a; keep = ev.b;
                        }

                        DGraph2.EdgeCollapseInfo collapseInfo;
                        if (Graph.CollapseEdge(keep, remove, out collapseInfo) == MeshResult.Ok) {
                            Graph.SetVertex(collapseInfo.vKept, newPos);
                            done = false;
                        }
                    }

                } while (cur_eid != 0);
            }
        }





    }
}
