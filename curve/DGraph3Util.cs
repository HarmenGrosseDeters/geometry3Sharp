using System;
using System.Collections.Generic;
using System.Linq;
using System.Text;

namespace g3
{


    /// <summary>
    /// Utility functions for DGraph3 data structure
    /// </summary>
    public static class DGraph3Util
    {
        public struct Curves
        {
            public List<DCurve3> Loops;
            public List<DCurve3> Paths;

            public HashSet<int> BoundaryV;
            public HashSet<int> JunctionV;

            public List<List<int>> LoopEdges;
            public List<List<int>> PathEdges;
        }


        /// <summary>
        /// Decompose graph into simple polylines and polygons.
        /// CurveOrientationF(eid) is true if the vertex pair of graph.GetEdgeV(eid) runs against the wanted direction
        /// (eg MeshIsoCurves.ShouldReverseGraphEdge). Each curve takes its direction from one of its edges; without the
        /// function it is arbitrary.
        /// </summary>
        public static Curves ExtractCurves(DGraph3 graph,
            bool bWantLoopIndices = false,
            Func<int, bool> CurveOrientationF = null )
        {
            Curves c = new Curves();
            c.Loops = new List<DCurve3>();
            c.Paths = new List<DCurve3>();
            if (bWantLoopIndices) {
                c.LoopEdges = new List<List<int>>();
                c.PathEdges = new List<List<int>>();
            }

            HashSet<int> used = new HashSet<int>();

            // find boundary and junction vertices
            HashSet<int> boundaries = new HashSet<int>();
            HashSet<int> junctions = new HashSet<int>();
            foreach ( int vid in graph.VertexIndices() ) {
                if (graph.IsBoundaryVertex(vid))
                    boundaries.Add(vid);
                if (graph.IsJunctionVertex(vid))
                    junctions.Add(vid);
            }

            // walk paths from boundary vertices
            foreach (int start_vid in boundaries) {
                int vid = start_vid;
                int eid = graph.GetVtxEdges(vid)[0];
                if (used.Contains(eid))
                    continue;
                bool reverse = WalkIsAgainst(graph, eid, vid, CurveOrientationF);

                DCurve3 path = new DCurve3() { Closed = false };
                List<int> pathE = (bWantLoopIndices) ? new List<int>() : null;
                path.AppendVertex(graph.GetVertex(vid));
                if (pathE != null)
                    pathE.Add(eid);
                while ( true ) {
                    used.Add(eid);
                    Index2i next = NextEdgeAndVtx(eid, vid, graph);
                    eid = next.a;
                    vid = next.b;
                    path.AppendVertex(graph.GetVertex(vid));
                    if (boundaries.Contains(vid) || junctions.Contains(vid))
                        break;  // done!
                    if (pathE != null)
                        pathE.Add(eid);
                }
                if (reverse) 
                    path.Reverse();
                c.Paths.Add(path);

                if ( pathE != null ) {
                    Util.gDevAssert(pathE.Count == path.VertexCount - 1);
                    if (reverse)
                        pathE.Reverse();
                    c.PathEdges.Add(pathE);
                }
            }

            // ok we should be done w/ boundary verts now...
            //boundaries.Clear();
            c.BoundaryV = boundaries;


            foreach ( int start_vid in junctions ) {
                foreach (int outgoing_eid in graph.VtxEdgesItr(start_vid) ) {
                    if (used.Contains(outgoing_eid))
                        continue;
                    int vid = start_vid;
                    int eid = outgoing_eid;

                    bool reverse = WalkIsAgainst(graph, eid, vid, CurveOrientationF);

                    DCurve3 path = new DCurve3() { Closed = false };
                    List<int> pathE = (bWantLoopIndices) ? new List<int>() : null;
                    path.AppendVertex(graph.GetVertex(vid));
                    if (pathE != null)
                        pathE.Add(eid);
                    while (true) {
                        used.Add(eid);
                        Index2i next = NextEdgeAndVtx(eid, vid, graph);
                        eid = next.a;
                        vid = next.b;
                        path.AppendVertex(graph.GetVertex(vid));
                        if (eid == int.MaxValue || junctions.Contains(vid))
                            break;  // done!
                        if (pathE != null)
                            pathE.Add(eid);
                    }

                    // we could end up back at our start junction vertex!
                    if (vid == start_vid) {
                        path.RemoveVertex(path.VertexCount - 1);
                        path.Closed = true;
                        if (reverse)
                            path.Reverse();
                        c.Loops.Add(path);

                        if (pathE != null) {
                            Util.gDevAssert(pathE.Count == path.VertexCount);
                            if (reverse && pathE.Count > 1)
                                pathE.Reverse(0, pathE.Count - 1);
                            c.LoopEdges.Add(pathE);
                        }

                        // need to mark incoming edge as used...but is it valid now?
                        //Util.gDevAssert(eid != int.MaxValue);
                        if (eid != int.MaxValue)
                            used.Add(eid);

                    } else {
                        if (reverse)
                            path.Reverse();
                        c.Paths.Add(path);

                        if (pathE != null) {
                            Util.gDevAssert(pathE.Count == path.VertexCount - 1);
                            if (reverse)
                                pathE.Reverse();
                            c.PathEdges.Add(pathE);
                        }
                    }
                }

            }
            c.JunctionV = junctions;


            // all that should be left are continuous loops...
            foreach ( int start_eid in graph.EdgeIndices() ) {
                if (used.Contains(start_eid))
                    continue;

                int eid = start_eid;
                Index2i ev = graph.GetEdgeV(eid);
                int vid = ev.a;

                bool reverse = WalkIsAgainst(graph, eid, vid, CurveOrientationF);

                DCurve3 poly = new DCurve3() { Closed = true };
                List<int> polyE = (bWantLoopIndices) ? new List<int>() : null;
                poly.AppendVertex(graph.GetVertex(vid));
                if (polyE != null)
                    polyE.Add(eid);
                while (true) {
                    used.Add(eid);
                    Index2i next = NextEdgeAndVtx(eid, vid, graph);
                    eid = next.a;
                    vid = next.b;
                    poly.AppendVertex(graph.GetVertex(vid));
                    if (polyE != null)
                        polyE.Add(eid);
                    if (eid == int.MaxValue || junctions.Contains(vid))
                        throw new Exception("how did this happen??");
                    if (used.Contains(eid))
                        break;
                }
                poly.RemoveVertex(poly.VertexCount - 1);
                if (reverse)
                    poly.Reverse();
                c.Loops.Add(poly);

                if (polyE != null) {
                    polyE.RemoveAt(polyE.Count - 1);
                    Util.gDevAssert(polyE.Count == poly.VertexCount);
                    if (reverse && polyE.Count > 1)
                        polyE.Reverse(0, polyE.Count - 1);
                    c.LoopEdges.Add(polyE);
                }
            }

            return c;
        }

        // true if a walk that crosses the edge from from_vid runs against the direction that CurveOrientationF wants
        static bool WalkIsAgainst(DGraph3 graph, int eid, int from_vid, Func<int, bool> CurveOrientationF)
        {
            if (CurveOrientationF == null)
                return false;
            bool crossed_backwards = graph.GetEdgeV(eid).a != from_vid;
            return CurveOrientationF(eid) != crossed_backwards;
        }




        /// <summary>
        /// foreach edge [vid,b] connected to junction vertex vid, remove, add new vertex c, 
        /// and then add new edge [b,c]. Optionally move c a bit back along edge from vid.
        /// The new edge has the group of the old one, and c the color of vid. The vertex vid is removed with its last edge (one of the
        /// new vertices can get its id).
        /// </summary>
        public static void DisconnectJunction(DGraph3 graph, int vid, double shrinkFactor = 1.0)
        {
            Vector3d v = graph.GetVertex(vid);
            if (graph.IsVertex(vid) == false)
                return;
            Vector3f color = graph.GetVertexColor(vid);
            int[] nbr_verts = graph.VtxVerticesItr(vid).ToArray();
            for (int k = 0; k < nbr_verts.Length; ++k) {
                int eid = graph.FindEdge(vid, nbr_verts[k]);
                int gid = graph.GetEdgeGroup(eid);
                graph.RemoveEdge(eid, false);       // not the neighbour, which may have no other edge
                if (graph.GetVtxEdgeCount(vid) == 0)
                    graph.RemoveVertex(vid, false);
                Vector3d newpos = Vector3d.Lerp(graph.GetVertex(nbr_verts[k]), v, shrinkFactor);
                int newv = graph.AppendVertex(newpos, color);
                graph.AppendEdge(nbr_verts[k], newv, gid);
            }
        }



        /// <summary>
        /// If we are at edge eid, which as one vertex prev_vid, find 'other' vertex, and other edge connected to that vertex,
        /// and return pair [next_edge, shared_vtx]
        /// Returns [int.MaxValue, shared_vtx] if shared_vtx is not valence=2   (ie stops at boundaries and complex junctions)
        /// </summary>
        public static Index2i NextEdgeAndVtx(int eid, int prev_vid, DGraph3 graph)
        {
            Index2i ev = graph.GetEdgeV(eid);
            if (ev.a == DGraph3.InvalidID)
                return Index2i.Max;
            int next_vid = (ev.a == prev_vid) ? ev.b : ev.a;

            if (graph.GetVtxEdgeCount(next_vid) != 2)
                return new Index2i(int.MaxValue, next_vid);

            foreach (int next_eid in graph.VtxEdgesItr(next_vid)) {
                if (next_eid != eid)
                    return new Index2i(next_eid, next_vid);
            }
            return Index2i.Max;
        }




        /// <summary>
        /// walk through graph from fromVtx, in direction of eid, until we hit the next junction vertex
        /// </summary>
        public static List<int> WalkToNextNonRegularVtx(DGraph3 graph, int fromVtx, int eid)
        {
            List<int> path = new List<int>();
            path.Add(fromVtx);
            int cur_vid = fromVtx;
            int cur_eid = eid;
            bool bContinue = true;
            while (bContinue) {
                Index2i next = DGraph3Util.NextEdgeAndVtx(cur_eid, cur_vid, graph);
                int next_eid = next.a;
                int next_vtx = next.b;
                if (next_eid == int.MaxValue) {
                    if (graph.IsRegularVertex(next_vtx) == false ) {
                        path.Add(next_vtx);
                        bContinue = false;
                    } else {
                        throw new Exception("WalkToNextNonRegularVtx: have no next edge but vtx is regular - how?");
                    }
                } else {
                    path.Add(next_vtx);
                    if (next_vtx == fromVtx || next_eid == eid) {
                        bContinue = false;
                    } else {
                        cur_vid = next_vtx;
                        cur_eid = next_eid;
                    }
                }
            }
            return path;
        }





        /// <summary>
        /// Erode inwards from open boundary vertices of graph (ie vtx with single edge).
        /// Resulting graph is not compact (!)
        /// </summary>
        public static void ErodeOpenSpurs(DGraph3 graph)
        {
            HashSet<int> used = new HashSet<int>();     // do we need this?

            // find boundary and junction vertices
            HashSet<int> boundaries = new HashSet<int>();
            HashSet<int> junctions = new HashSet<int>();
            foreach (int vid in graph.VertexIndices()) {
                if (graph.IsBoundaryVertex(vid))
                    boundaries.Add(vid);
                if (graph.IsJunctionVertex(vid))
                    junctions.Add(vid);
            }

            // walk paths from boundary vertices
            foreach (int start_vid in boundaries) {
                if (graph.IsVertex(start_vid) == false)
                    continue;

                int vid = start_vid;
                int eid = graph.GetVtxEdges(vid)[0];
                if (used.Contains(eid))
                    continue;

                List<int> pathE = new List<int>();
                if (pathE != null)
                    pathE.Add(eid);
                while (true) {
                    used.Add(eid);
                    Index2i next = NextEdgeAndVtx(eid, vid, graph);
                    eid = next.a;
                    vid = next.b;
                    if (boundaries.Contains(vid) || junctions.Contains(vid))
                        break;  // done!
                    if (pathE != null)
                        pathE.Add(eid);
                }

                // delete this path
                foreach (int path_eid in pathE)
                    graph.RemoveEdge(path_eid, true);
            }

        }



    }
}
