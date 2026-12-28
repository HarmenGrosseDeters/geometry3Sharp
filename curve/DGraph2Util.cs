using System;
using System.Collections.Generic;
using System.Linq;
using System.Text;

namespace g3
{


    /// <summary>
    /// Utility functions for DGraph2 data structure
    /// </summary>
    public static class DGraph2Util
    {


        public class Curves
        {
            public List<Polygon2d> Loops;
            public List<PolyLine2d> Paths;
        }


        /// <summary>
        /// Decompose graph into simple polylines and polygons. 
        /// </summary>
        public static Curves ExtractCurves(DGraph2 graph)
        {
            Curves c = new Curves();
            c.Loops = new List<Polygon2d>();
            c.Paths = new List<PolyLine2d>();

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

                PolyLine2d path = new PolyLine2d();
                path.AppendVertex(graph.GetVertex(vid));
                while ( true ) {
                    used.Add(eid);
                    Index2i next = NextEdgeAndVtx(eid, vid, graph);
                    eid = next.a;
                    vid = next.b;
                    path.AppendVertex(graph.GetVertex(vid));
                    if (boundaries.Contains(vid) || junctions.Contains(vid))
                        break;  // done!
                }
                c.Paths.Add(path);
            }

            // ok we should be done w/ boundary verts now...
            boundaries.Clear();


            foreach ( int start_vid in junctions ) {
                foreach (int outgoing_eid in graph.VtxEdgesItr(start_vid) ) {
                    if (used.Contains(outgoing_eid))
                        continue;
                    int vid = start_vid;
                    int eid = outgoing_eid;

                    PolyLine2d path = new PolyLine2d();
                    path.AppendVertex(graph.GetVertex(vid));
                    bool is_loop = false;
                    while (true) {
                        used.Add(eid);
                        Index2i next = NextEdgeAndVtx(eid, vid, graph);
                        eid = next.a;
                        vid = next.b;
                        if ( vid == start_vid ) {
                            is_loop = true;
                            break;
                        }
                        path.AppendVertex(graph.GetVertex(vid));
                        if (eid == int.MaxValue || junctions.Contains(vid))
                            break;
                    }
                    if (is_loop)
                        c.Loops.Add(new Polygon2d(path.Vertices));
                    else
                        c.Paths.Add(path);
                }

            }


            // all that should be left are continuous loops...
            foreach ( int start_eid in graph.EdgeIndices() ) {
                if (used.Contains(start_eid))
                    continue;

                int eid = start_eid;
                Index2i ev = graph.GetEdgeV(eid);
                int vid = ev.a;

                Polygon2d poly = new Polygon2d();
                poly.AppendVertex(graph.GetVertex(vid));
                while (true) {
                    used.Add(eid);
                    Index2i next = NextEdgeAndVtx(eid, vid, graph);
                    eid = next.a;
                    vid = next.b;
                    poly.AppendVertex(graph.GetVertex(vid));
                    if (eid == int.MaxValue || junctions.Contains(vid))
                        throw new Exception("how did this happen??");
                    if (used.Contains(eid))
                        break;
                }
                poly.RemoveVertex(poly.VertexCount - 1);
                c.Loops.Add(poly);
            }

            return c;
        }





        /// <summary>
        /// merge members of c.Paths that have unique endpoint pairings: where exactly two path ends meet (closer than epsilon), the
        /// two paths become one, and a chain that comes back to its start becomes a member of c.Loops.
        /// Does *not* extract closed loops that contain junction vertices,
        /// unless the 'other' end of those junctions is dangling. The dangling paths themselves are not chained, and a path that is
        /// closed by itself (Start and End closer than epsilon) stays a path; a junction it touches counts both of its ends.
        /// Also, horribly innefficient!
        /// </summary>
        public static void ChainOpenPaths(Curves c, double epsilon = MathUtil.Epsilon)
        {
            List<PolyLine2d> to_process = new List<PolyLine2d>(c.Paths);
            c.Paths = new List<PolyLine2d>();

            // first we separate out 'dangling' curves that have no match on at least one side
            List<PolyLine2d> dangling = new List<PolyLine2d>();
            List<PolyLine2d> remaining = new List<PolyLine2d>();

            bool bContinue = true;
            while (bContinue && to_process.Count > 0) {
                bContinue = false;
                foreach (PolyLine2d p in to_process) {
                    var matches_start = find_connected_start(p, to_process, epsilon);
                    var matches_end = find_connected_end(p, to_process, epsilon);
                    if (matches_start.Count == 0 || matches_end.Count == 0) {
                        dangling.Add(p);
                        bContinue = true;
                    } else
                        remaining.Add(p);
                }
                to_process.Clear(); to_process.AddRange(remaining); remaining.Clear();
            }

            // now incrementally merge together unique matches
            // [TODO] this will not match across junctions!
            // The joined path goes to the end of the list. The two ends that meet are gone then, but no other end was close to them, so a path
            // without a match keeps having none and is not looked at again.
            for (int i = 0; i < to_process.Count; ) {
                PolyLine2d p = to_process[i];
                bool match_start0, match_start1;        // is it the start of the other path that meets the start (0) or end (1) of p
                PolyLine2d at_start = find_unique_match(p, true, to_process, epsilon, out match_start0);
                PolyLine2d at_end = find_unique_match(p, false, to_process, epsilon, out match_start1);
                PolyLine2d other = at_start ?? at_end;
                if (other == null) {
                    ++i;
                    continue;
                }
                PolyLine2d merged = null;
                if (at_start == at_end)
                    c.Loops.Add(to_loop(p, other, match_start1));
                else
                    merged = (at_start != null) ? merge_paths(at_start, match_start0, p, true) : merge_paths(p, false, at_end, match_start1);
                to_process.Remove(p);
                to_process.Remove(other);
                if (merged != null)
                    to_process.Add(merged);
            }

            c.Paths.AddRange(to_process);

            // [TODO] now that we have found all loops, we can chain in dangling curves

            c.Paths.AddRange(dangling);

        }





        static List<PolyLine2d> find_connected_start(PolyLine2d pTest, List<PolyLine2d> potential, double eps = MathUtil.Epsilon)
        {
            List<PolyLine2d> result = new List<PolyLine2d>();
            foreach ( var p in potential ) {
                if (pTest == p)
                    continue;
                if (pTest.Start.Distance(p.Start) < eps ||
                     pTest.Start.Distance(p.End) < eps)
                    result.Add(p);
            }
            return result;
        }
        static List<PolyLine2d> find_connected_end(PolyLine2d pTest, List<PolyLine2d> potential, double eps = MathUtil.Epsilon)
        {
            List<PolyLine2d> result = new List<PolyLine2d>();
            foreach (var p in potential) {
                if (pTest == p)
                    continue;
                if ( pTest.End.Distance(p.Start) < eps ||
                     pTest.End.Distance(p.End) < eps)
                    result.Add(p);
            }
            return result;
        }
        // the other path whose end meets the start (or end) of p, if these two ends are the only ones there: neither has another path end,
        // of the own path or of a third one, closer than eps
        static PolyLine2d find_unique_match(PolyLine2d p, bool at_start, List<PolyLine2d> paths, double eps, out bool match_start)
        {
            Vector2d v = at_start ? p.Start : p.End;
            PolyLine2d match;
            if (count_ends(v, paths, eps, p, at_start, out match, out match_start) != 1 || match == p)
                return null;
            PolyLine2d back;
            bool back_start;
            return (count_ends(match_start ? match.Start : match.End, paths, eps, match, match_start, out back, out back_start) == 1) ? match : null;
        }
        // number of path ends closer than eps to v, without the end (skip, skip_start) itself, and the last one found
        static int count_ends(Vector2d v, List<PolyLine2d> paths, double eps, PolyLine2d skip, bool skip_start, out PolyLine2d found, out bool found_start)
        {
            int count = 0;
            found = null; found_start = false;
            foreach (PolyLine2d p in paths) {
                for (int k = 0; k < 2; ++k) {
                    bool start = (k == 0);
                    if ((p == skip && start == skip_start) || !((start ? p.Start : p.End).Distance(v) < eps))
                        continue;
                    count++;
                    found = p; found_start = start;
                }
            }
            return count;
        }
        // p2 connects p1.End, where its start (or its end) is, back to p1.Start. Its end vertices are p1's, so they are not appended again.
        static Polygon2d to_loop(PolyLine2d p1, PolyLine2d p2, bool start2)
        {
            Polygon2d p = new Polygon2d(p1.Vertices);
            List<Vector2d> rest = new List<Vector2d>(p2.Vertices);
            if (start2 == false)
                rest.Reverse();
            for (int i = 1; i < rest.Count - 1; ++i)
                p.AppendVertex(rest[i]);
            return p;               
        }
        // join two paths at a shared end vertex, which is kept only once: the start or the end of p1 and of p2. (Which one has to be given, two
        // paths can meet at both ends.) The inputs are not modified.
        static PolyLine2d merge_paths(PolyLine2d p1, bool start1, PolyLine2d p2, bool start2)
        {
            List<Vector2d> first = new List<Vector2d>(p1.Vertices), second = new List<Vector2d>(p2.Vertices);
            if (start1) {           // p2 goes before p1
                List<Vector2d> tmp = first; first = second; second = tmp;
                if (start2)
                    first.Reverse();
            } else if (start2 == false)
                second.Reverse();
            PolyLine2d pNew = new PolyLine2d(first);
            for (int i = 1; i < second.Count; ++i)
                pNew.AppendVertex(second[i]);
            return pNew;
        }




        /// <summary>
        /// Find and remove any junction (ie valence>2) vertices of the graph.
        /// At a junction, the pair of best-aligned (ie straightest) edges are left 
        /// connected, and all the other edges are disconnected
        /// 
        /// [TODO] currently there is no DGraph2.SetEdge(), so the 'other' edges
        /// are deleted and new edges inserted, with the group of the old ones. Hence, edge IDs are not preserved.
        /// </summary>
        public static int DisconnectJunctions(DGraph2 graph)
        {
            List<int> junctions = new List<int>();

            // find all junctions
            foreach (int vid in graph.VertexIndices()) {
                if (graph.IsJunctionVertex(vid))
                    junctions.Add(vid);
            }


            foreach (int vid in junctions) {
                Vector2d v = graph.GetVertex(vid);
                int[] nbr_verts = graph.VtxVerticesItr(vid).ToArray();

                // find best-aligned pair of edges connected to vid
                Index2i best_aligned = new Index2i(nbr_verts[0], nbr_verts[1]); double max_angle = -1;
                for (int i = 0; i < nbr_verts.Length; ++i) {
                    for (int j = i + 1; j < nbr_verts.Length; ++j) {
                        double angle = Vector2d.AngleD(
                            (graph.GetVertex(nbr_verts[i]) - v).Normalized,
                            (graph.GetVertex(nbr_verts[j]) - v).Normalized);
                        angle = Math.Abs(angle);
                        if (angle > max_angle) {
                            max_angle = angle;
                            best_aligned = new Index2i(nbr_verts[i], nbr_verts[j]);
                        }
                    }
                }

                // for nbr verts that are not part of the best_aligned edges,
                // we remove those edges and add a new one connected to a new vertex
                for (int k = 0; k < nbr_verts.Length; ++k) {
                    if (nbr_verts[k] == best_aligned.a || nbr_verts[k] == best_aligned.b)
                        continue;
                    int eid = graph.FindEdge(vid, nbr_verts[k]);
                    int gid = graph.GetEdgeGroup(eid);
                    graph.RemoveEdge(eid, false);       // not the neighbour, which may have no other edge
                    Vector2d newpos = Vector2d.Lerp(graph.GetVertex(nbr_verts[k]), v, 0.99);
                    int newv = graph.AppendVertex(newpos, graph.GetVertexColor(vid));
                    graph.AppendEdge(nbr_verts[k], newv, gid);
                }
            }

            return junctions.Count;
        }



        /// <summary>
        /// foreach edge [vid,b] connected to junction vertex vid, remove, add new vertex c, 
        /// and then add new edge [b,c]. Optionally move c a bit back along edge from vid.
        /// The new edge has the group of the old one, and c the color of vid. The vertex vid is removed with its last edge (one of the
        /// new vertices can get its id).
        /// </summary>
        public static void DisconnectJunction(DGraph2 graph, int vid, double shrinkFactor = 1.0)
        {
            Vector2d v = graph.GetVertex(vid);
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
                Vector2d newpos = Vector2d.Lerp(graph.GetVertex(nbr_verts[k]), v, shrinkFactor);
                int newv = graph.AppendVertex(newpos, color);
                graph.AppendEdge(nbr_verts[k], newv, gid);
            }
        }





        /// <summary>
        /// If vid has two or more neighbours, returns uniform laplacian, otherwise returns vid position
        /// </summary>
        public static Vector2d VertexLaplacian(DGraph2 graph, int vid, out bool isValid)
        {
            Vector2d v = graph.GetVertex(vid);
            Vector2d centroid = Vector2d.Zero;
            int n = 0;
            foreach (int vnbr in graph.VtxVerticesItr(vid)) {
                centroid += graph.GetVertex(vnbr);
                n++;
            }
            if (n >= 2) {
                centroid /= n;
                isValid = true;
                return centroid-v;
            }
            isValid = false;
            return v;
        }





        /// <summary>
        /// Find the nearest point after the start of the ray where it meets an edge. d must have unit length, else nothing is hit.
        /// Whether an edge is hit is decided exactly: a ray through a vertex hits, and for an edge that lies along the ray hit_ray_t is that of
        /// the end that comes first. An edge that the ray starts on is not hit. (hit_ray_t is rounded: it can be 0 for an edge very close to the
        /// start, and where several edges are met at the same point any of them can be returned.)
        /// </summary>
        public static bool FindRayIntersection(Vector2d o, Vector2d d, out int hit_eid, out double hit_ray_t, DGraph2 graph)
        {
            hit_eid = DGraph2.InvalidID;
            hit_ray_t = double.MaxValue;
            if (d.IsNormalized == false || IntrExact2d.IsFinite(o) == false)
                return false;

            IntrExact2d.LineRef line = IntrExact2d.LineRef.FromDirection(o, d);
            Vector2d a = Vector2d.Zero, b = Vector2d.Zero;
            foreach ( int eid in graph.EdgeIndices() ) {
                graph.GetEdgeV(eid, ref a, ref b);
                if (IntrExact2d.IsFinite(a) == false || IntrExact2d.IsFinite(b) == false)
                    continue;
                int side_a = line.Side(a), side_b = line.Side(b);
                if (side_a * side_b > 0)
                    continue;

                double t;
                if (side_a == 0 && side_b == 0) {
                    // both ends must be after the start, else the ray starts on this edge or has passed it
                    t = Math.Min(IntrExact2d.ParameterAlong(o, d, a), IntrExact2d.ParameterAlong(o, d, b));
                    if (t <= 0)
                        continue;
                } else {
                    // the line is crossed after the start if the start is off the edge's line, on the side that d comes from
                    if (IntrExact2d.LineRef.FromPoints(a, b).Side(o) * (side_b - side_a) <= 0)
                        continue;
                    Vector2d hit = (side_a == 0) ? a : (side_b == 0) ? b :
                        IntrExact2d.Lerp(a, b, IntrExact2d.FractionOnSegment(o, d, a, b));
                    t = Math.Max(IntrExact2d.ParameterAlong(o, d, hit), 0);
                }
                if (t < hit_ray_t) {
                    hit_eid = eid;
                    hit_ray_t = t;
                }
            }
            return (hit_ray_t < double.MaxValue);
        }




        /// <summary>
        /// If we are at edge eid, which as one vertex prev_vid, find 'other' vertex, and other edge connected to that vertex,
        /// and return pair [next_edge, shared_vtx]
        /// Returns [int.MaxValue, shared_vtx] if shared_vtx is not valence=2   (ie stops at boundaries and complex junctions)
        /// </summary>
        public static Index2i NextEdgeAndVtx(int eid, int prev_vid, DGraph2 graph)
        {
            Index2i ev = graph.GetEdgeV(eid);
            if (ev.a == DGraph2.InvalidID)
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
        public static List<int> WalkToNextNonRegularVtx(DGraph2 graph, int fromVtx, int eid)
        {
            List<int> path = new List<int>();
            path.Add(fromVtx);
            int cur_vid = fromVtx;
            int cur_eid = eid;
            bool bContinue = true;
            while (bContinue) {
                Index2i next = DGraph2Util.NextEdgeAndVtx(cur_eid, cur_vid, graph);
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
                    // a ring of regular vertices: the next step would repeat the first edge (the path ends where eid starts)
                    if (next_eid == eid) {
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
        /// compute length of path through graph
        /// </summary>
        public static double PathLength(DGraph2 graph, IList<int> pathVertices)
        {
            double len = 0;
            int N = pathVertices.Count;
            if (N == 0)
                return 0;
            Vector2d prev = graph.GetVertex(pathVertices[0]), next = Vector2d.Zero;
            for (int i = 1; i < N; ++i) {
                next = graph.GetVertex(pathVertices[i]);
                len += prev.Distance(next);
                prev = next;
            }
            return len;
        }


    }
}
