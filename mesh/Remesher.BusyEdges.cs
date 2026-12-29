// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;

namespace g3
{
    // Most edges need nothing in most sweeps, and the sweeps visit the edges in an order that jumps through memory. So the edges that a sweep can change are found
    // first, in the order of their ids and on all cores, and the sweep visits only those and the edges beside a change it made. The result is that of visiting all
    public partial class Remesher
    {
        /// <summary> (tests) false: the sweeps visit every edge; the same result, slower </summary>
        internal bool SkipIdleEdges = true;

        /// <summary> (tests) how often ProcessEdge was called for an edge in the sweeps of the last pass </summary>
        internal int EdgesVisitedLastPass;

        bool[] busyEdges;

        // by edge id: this sweep may change the edge. null: visit all (one sweep for all operations, or a subclass, whose overrides may do something at any edge)
        bool[] find_busy_edges()
        {
            if (SkipIdleEdges == false || sweepOperations == Operations.All || (GetType() != typeof(Remesher) && GetType() != typeof(RegionRemesher)))
                return null;
            // (what TargetEdgeLengthF and PartEdgeLength leave of the lengths is not known without asking them. They only shorten them, which matters to splits)
            if (sweepOperations == Operations.Split && (TargetEdgeLengthF != null || PartEdgeLength != null))
                return null;
            int n = mesh.MaxEdgeID;
            if (busyEdges == null || busyEdges.Length < n)
                busyEdges = new bool[n + n / 4];
            bool[] busy = busyEdges;
            void block(int k)
            {
                for (int e = k * BusyBlock, end = Math.Min(n, e + BusyBlock); e < end; ++e)
                    busy[e] = mesh.IsEdge(e) && may_change(e);
            }
            int blocks = (n + BusyBlock - 1) / BusyBlock;
            if (EnableParallelSmooth && blocks > 1)
                gParallel.ForRange(blocks, block);
            else
                for (int k = 0; k < blocks; ++k) block(k);
            return busy;
        }
        const int BusyBlock = 8192;

        // the first tests of ProcessEdge in the current sweep. False only if it would leave the edge as it is, without a refusal that is counted
        bool may_change(int eid)
        {
            EdgeConstraint constraint = constraints == null ? EdgeConstraint.Unconstrained : constraints.GetEdgeConstraint(eid);
            Index2i ev = mesh.GetEdgeV(eid);
            Vector3d vA = mesh.GetVertex(ev.a), vB = mesh.GetVertex(ev.b);
            if (sweepOperations == Operations.Collapse)
                return EnableCollapses && constraint.CanCollapse && vA.DistanceSquared(vB) < MinEdgeLength * MinEdgeLength;
            if (sweepOperations == Operations.Split)
                return EnableSplits && constraint.CanSplit && vA.DistanceSquared(vB) > MaxEdgeLength * MaxEdgeLength;
            if (EnableFlips == false || constraint.CanFlip == false || mesh.IsBoundaryEdge(eid))
                return false;
            Index2i ov = mesh.GetEdgeOpposingV(eid);
            return flip_improves_valence(ev.a, ev.b, ov.a, ov.b) || flip_removes_degenerate(ref vA, ref vB, ov.a, ov.b)
                || (MinTriangleQuality > 0 && flip_improves_poor(ref vA, ref vB, ov.a, ov.b));
        }

        void process_and_count(int eid, bool[] busy)
        {
            ++EdgesVisitedLastPass;
            Index2i ev = busy == null ? Index2i.Zero : mesh.GetEdgeV(eid), ov = busy == null ? Index2i.Zero : mesh.GetEdgeOpposingV(eid);
            ProcessResult result = ProcessEdge(eid);
            if (result != ProcessResult.Ok_Collapsed && result != ProcessResult.Ok_Flipped && result != ProcessResult.Ok_Split)
                return;
            ModifiedEdgesLastPass++;
            if (busy == null)
                return;
            // (a new edge, which may have got the id of one that is gone, ends at one of these vertices too)
            visit_edges_at(ev.a, busy); visit_edges_at(ev.b, busy); visit_edges_at(ov.a, busy); visit_edges_at(ov.b, busy);
        }

        // the edges whose first tests read vertex v, its place or its number of edges: those at v, and for a flip those opposite v too
        void visit_edges_at(int v, bool[] busy)
        {
            if (v == DMesh3.InvalidID || mesh.IsVertex(v) == false)
                return;
            foreach (int e in mesh.VtxEdgesFast(v))
                if (e < busy.Length) busy[e] = true;
            if (sweepOperations != Operations.Flip)
                return;
            foreach (int t in mesh.VtxTrianglesFast(v)) {
                Index3i te = mesh.GetTriEdges(t);
                busy[te.a] = busy[te.b] = busy[te.c] = true;        // (a flip makes no new ids)
            }
        }

        // the number of edges at each of the four vertices comes closer to 6 in total if edge ab becomes cd (at an open border nothing counts as right)
        bool flip_improves_valence(int a, int b, int c, int d)
        {
            bool open(int v) { return MeshIsClosed == false && mesh.IsBoundaryVertex(v); }
            int na = mesh.GetVtxEdgeCount(a), nb = mesh.GetVtxEdgeCount(b), nc = mesh.GetVtxEdgeCount(c), nd = mesh.GetVtxEdgeCount(d);
            int ta = open(a) ? na : 6, tb = open(b) ? nb : 6, tc = open(c) ? nc : 6, td = open(d) ? nd : 6;
            return Math.Abs(na - 1 - ta) + Math.Abs(nb - 1 - tb) + Math.Abs(nc + 1 - tc) + Math.Abs(nd + 1 - td)
                < Math.Abs(na - ta) + Math.Abs(nb - tb) + Math.Abs(nc - tc) + Math.Abs(nd - td);
        }
    }
}
