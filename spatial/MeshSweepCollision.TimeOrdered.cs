// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;

namespace g3
{
    // The start position (edges through triangles, parts inside a solid) and the search in the order of time
    // (docs/internal/design/CCD.md 10.14 and 10.15).
    public partial class MeshSweepCollision
    {
        // the moving boxes of one mesh's vertices, edges and triangles, and by primitive their ids and vertices
        sealed class MovingParts
        {
            public DMesh3 Mesh;
            public int[] VertexIds, EdgeIds, TriangleIds;
            public Index2i[] EdgeVertices;
            public Index3i[] TriangleVertices;
            public MovingBoxTree Vertices, Edges, Triangles;
        }

        static int primitives(MovingParts p) { return p.Triangles.Count + p.Edges.Count + (p.Vertices == null ? 0 : p.Vertices.Count); }

        // The moving boxes of the vertices (if asked for), edges and triangles of m; with other (a box that holds every
        // primitive of the other mesh over the step) without those whose box over the whole step, widened by half on both
        // sides, misses it. That is the test of StepBoxesMeet with a box that holds the other primitive, and all its roundings
        // are monotone: such a primitive meets none of the others in StepBoxesMeet, nor in the closed boxes at t = 0, so the
        // search would find its pairs and leave them out (docs/internal/design/CCD.md 10.17).
        MovingParts moving_parts(DMesh3 m, Vector3d[] end, Vector3d delta, bool vertices, AxisAlignedBox3d? other, double half, bool parallel)
        {
            var p = new MovingParts { Mesh = m };
            if (other == null) {
                p.EdgeIds = ids(m.EdgeIndices());
                p.TriangleIds = ids(m.TriangleIndices());
                if (vertices) p.VertexIds = ids(m.VertexIndices());
            } else
                near_ids(p, end, delta, vertices, other.Value, half);
            p.EdgeVertices = new Index2i[p.EdgeIds.Length];
            p.TriangleVertices = new Index3i[p.TriangleIds.Length];
            p.Edges = moving_tree(p.EdgeIds.Length, parallel, (i, b, o) => {
                Index2i e = p.EdgeVertices[i] = m.GetEdgeV(p.EdgeIds[i]);
                put(b, o, box(0, m.GetVertex(e.a), m.GetVertex(e.b), Vector3d.Zero, Vector3d.Zero, Vector3d.Zero, Vector3d.Zero, 2));
                put(b, o + 6, box(0, end_pos(m, end, delta, e.a), end_pos(m, end, delta, e.b), Vector3d.Zero, Vector3d.Zero, Vector3d.Zero, Vector3d.Zero, 2));
            });
            if (is_cancelled())
                return p;        // incomplete: the caller polls before it uses it
            p.Triangles = moving_tree(p.TriangleIds.Length, parallel, (i, b, o) => {
                Index3i t = p.TriangleVertices[i] = m.GetTriangle(p.TriangleIds[i]);
                put(b, o, box(0, m.GetVertex(t.a), m.GetVertex(t.b), m.GetVertex(t.c), Vector3d.Zero, Vector3d.Zero, Vector3d.Zero, 3));
                put(b, o + 6, box(0, end_pos(m, end, delta, t.a), end_pos(m, end, delta, t.b), end_pos(m, end, delta, t.c), Vector3d.Zero, Vector3d.Zero, Vector3d.Zero, 3));
            });
            if (is_cancelled())
                return p;        // incomplete: the caller polls before it uses it
            if (vertices) {
                p.Vertices = moving_tree(p.VertexIds.Length, parallel, (i, b, o) => {
                    Vector3d s = m.GetVertex(p.VertexIds[i]), e = end_pos(m, end, delta, p.VertexIds[i]);
                    put(b, o, new AxisAlignedBox3d(s, s));
                    put(b, o + 6, new AxisAlignedBox3d(e, e));
                });
            }
            return p;
        }

        // the ids of the vertices, edges and triangles of p.Mesh whose step boxes meet the box other (moving_parts)
        static void near_ids(MovingParts p, Vector3d[] end, Vector3d delta, bool vertices, AxisAlignedBox3d other, double half)
        {
            DMesh3 m = p.Mesh;
            if (half > 0)
                for (int c = 0; c < 3; ++c) {      // (an empty box stays empty: nothing meets it)
                    other.Min[c] = ExactInterval.Down(other.Min[c] - half);
                    other.Max[c] = ExactInterval.Up(other.Max[c] + half);
                }
            // by vertex, the sides of the box on which its two positions lie: a primitive's step box is beyond a side
            // exactly if all its vertices are
            var sides = new byte[m.MaxVertexID];
            var near = new List<int>();
            for (int vid = 0; vid < sides.Length; ++vid) {
                if (m.IsVertex(vid) == false)
                    continue;
                Vector3d s = m.GetVertex(vid), e = end_pos(m, end, delta, vid);
                int k = side(s.x, e.x, other.Min.x, other.Max.x, half) | side(s.y, e.y, other.Min.y, other.Max.y, half) << 2 | side(s.z, e.z, other.Min.z, other.Max.z, half) << 4;
                sides[vid] = (byte)k;
                if (k == 0 && vertices)
                    near.Add(vid);
            }
            if (vertices) p.VertexIds = near.ToArray();
            near.Clear();
            var edges = new List<int>();
            for (int tid = 0, n = m.MaxTriangleID; tid < n; ++tid) {
                if (m.IsTriangle(tid) == false)
                    continue;
                Index3i t = m.GetTriangle(tid);
                if ((sides[t.a] & sides[t.b] & sides[t.c]) != 0)
                    continue;
                near.Add(tid);
                // (an edge's box lies in those of its triangles, so an edge that meets it is found here, at its first triangle)
                Index3i te = m.GetTriEdges(tid);
                for (int j = 0; j < 3; ++j) {
                    Index2i ev = m.GetEdgeV(te[j]);
                    if (m.GetEdgeT(te[j]).a == tid && (sides[ev.a] & sides[ev.b]) == 0)
                        edges.Add(te[j]);
                }
            }
            p.TriangleIds = near.ToArray();
            p.EdgeIds = edges.ToArray();
        }

        // 1 if a coordinate that moves from s to e, widened by half with outward rounding, stays above hi; 2 below lo; else 0
        static int side(double s, double e, double lo, double hi, double half)
        {
            double min = Math.Min(s, e), max = Math.Max(s, e);
            if (half > 0) {
                min = ExactInterval.Down(min - half);
                max = ExactInterval.Up(max + half);
            }
            return min > hi ? 1 : max < lo ? 2 : 0;
        }

        // a box that holds every primitive of p over the step (an edge lies in its triangles)
        static AxisAlignedBox3d step_bounds(MovingParts p)
        {
            AxisAlignedBox3d b = AxisAlignedBox3d.Empty;
            p.Triangles.StepBounds(ref b);
            if (p.Vertices != null) p.Vertices.StepBounds(ref b);
            return b;
        }

        // The bounds of the start and end positions of m's vertices; false if one is not finite or
        // outside the solver's range (a NaN box would drop its pairs silently) or cancelled
        bool step_bounds(DMesh3 m, Vector3d[] end, Vector3d delta, out AxisAlignedBox3d bounds)
        {
            Vector3d lo = new Vector3d(double.PositiveInfinity), hi = new Vector3d(double.NegativeInfinity);
            bounds = AxisAlignedBox3d.Empty;
            double r = CcdSolver.InputRange;
            for (int vid = 0, n = m.MaxVertexID; vid < n; ++vid) {
                if (CancelF != null && (vid & 255) == 0 && is_cancelled())
                    return false;
                if (m.IsVertex(vid) == false)
                    continue;
                Vector3d p = m.GetVertex(vid), q = end_pos(m, end, delta, vid);
                if ((Math.Abs(p.x) <= r && Math.Abs(p.y) <= r && Math.Abs(p.z) <= r
                     && Math.Abs(q.x) <= r && Math.Abs(q.y) <= r && Math.Abs(q.z) <= r) == false)
                    return false;
                lo.x = Math.Min(lo.x, Math.Min(p.x, q.x)); hi.x = Math.Max(hi.x, Math.Max(p.x, q.x));
                lo.y = Math.Min(lo.y, Math.Min(p.y, q.y)); hi.y = Math.Max(hi.y, Math.Max(p.y, q.y));
                lo.z = Math.Min(lo.z, Math.Min(p.z, q.z)); hi.z = Math.Max(hi.z, Math.Max(p.z, q.z));
            }
            bounds.Min = lo;
            bounds.Max = hi;
            return true;
        }

        MovingBoxTree moving_tree(int n, bool parallel, Action<int, double[], int> fill)
        {
            var boxes = new double[checked(MovingBoxTree.Stride * n)];
            for_blocks(n, parallel, i => fill(i, boxes, MovingBoxTree.Stride * i));
            return new MovingBoxTree(boxes, n, parallel);
        }

        // ---- the start position

        // jobs of the search for edges through triangles (fixed, so that they depend only on the input)
        const int StartJobs = 512;

        // The edges that pass through a triangle of the other mesh at t = 0 (of the same mesh for a self sweep, without the
        // edge's own vertices): the ends strictly on the two sides of the triangle's plane and the crossing strictly inside,
        // decided exactly. Two triangles that meet at t = 0 in any other way meet at a vertex of one or at a point of an edge
        // of each, which the vertex-triangle and edge-edge queries find at time 0. Sorted as Contacts.
        List<SweepContact> edges_through_triangles(MovingParts a, MovingParts b, bool parallel)
        {
            var list = new List<SweepContact>();
            edges_through_triangles(a, b, true, parallel, list);
            if (self == false && !cancelled)
                edges_through_triangles(b, a, false, parallel, list);
            list.Sort(compare);
            return list;
        }

        void edges_through_triangles(MovingParts e, MovingParts t, bool ofA, bool parallel, List<SweepContact> list)
        {
            int jobs;
            Action<int, Action<int, int>> run = e.Edges.StartOverlaps(t.Triangles, StartJobs, out jobs);
            var found = new List<SweepContact>[jobs];
            Action<int> job = k => {
                if (is_cancelled())
                    return;
                run(k, (i, j) => {
                    if (cancelled) return;
                    int x = e.Edges.Primitive(i), y = t.Triangles.Primitive(j);
                    if (passes_through(e.Mesh, e.EdgeVertices[x], t.Mesh, t.TriangleVertices[y]) == false)
                        return;
                    if (found[k] == null) found[k] = new List<SweepContact>();
                    found[k].Add(new SweepContact {
                        Kind = SweepContactKind.EdgeTriangle, First = e.EdgeIds[x], Second = t.TriangleIds[y], FirstOfMeshA = ofA,
                        Result = new CcdResult { Status = CcdStatus.Collision }, ExactTime = ExactCertification ? ExactCcdTime.Zero : ExactCcdTime.NoContact
                    });
                });
            };
            if (parallel && jobs > 1)
                gParallel.ForRange(jobs, job);
            else
                for (int k = 0; k < jobs; ++k) {
                    if (cancelled) break;
                    job(k);
                }
            if (cancelled)
                return;
            foreach (List<SweepContact> f in found)
                if (f != null) list.AddRange(f);
        }

        bool passes_through(DMesh3 me, Index2i e, DMesh3 mt, Index3i t)
        {
            if (self && (t.a == e.a || t.b == e.a || t.c == e.a || t.a == e.b || t.b == e.b || t.c == e.b))
                return false;
            Vector3d p = me.GetVertex(e.a), q = me.GetVertex(e.b), v0 = mt.GetVertex(t.a), v1 = mt.GetVertex(t.b), v2 = mt.GetVertex(t.c);
            int sp = ExactPredicates.Orient3d(v0, v1, v2, p);
            if (sp == 0 || ExactPredicates.Orient3d(v0, v1, v2, q) != -sp)
                return false;
            int s = ExactPredicates.Orient3d(p, q, v0, v1);
            return s != 0 && ExactPredicates.Orient3d(p, q, v1, v2) == s && ExactPredicates.Orient3d(p, q, v2, v0) == s;
        }

        // every edge has two triangles that run along it in opposite directions
        static bool is_closed_and_oriented(DMesh3 m)
        {
            foreach (int eid in m.EdgeIndices()) {
                Index2i t = m.GetEdgeT(eid);
                if (t.b == DMesh3.InvalidID)
                    return false;
                Index2i e = m.GetEdgeV(eid);
                if (runs_along(m.GetTriangle(t.a), e.a, e.b) == runs_along(m.GetTriangle(t.b), e.a, e.b))
                    return false;
            }
            return true;
        }

        static bool runs_along(Index3i t, int a, int b) { return (t.a == a && t.b == b) || (t.b == a && t.c == b) || (t.c == a && t.a == b); }

        // SolidParts, when nothing touches at t = 0: every connected part of a mesh is then wholly inside or wholly outside
        // the other's solid, so one of its vertices decides, by the exact winding number.
        void parts_in_solid(DMesh3 parts, DMesh3 solid, bool ofA, List<SweepContact> list)
        {
            if (parts.TriangleCount == 0 || solid.TriangleCount == 0 || is_cancelled())
                return;
            var components = new MeshConnectedComponents(parts);
            components.FindConnectedT();
            var tree = new DMeshAABBTree3(solid, true);
            AxisAlignedBox3d bounds = AxisAlignedBox3d.Empty;
            foreach (int tid in solid.TriangleIndices())
                bounds.Contain(solid.GetTriBounds(tid));
            foreach (MeshConnectedComponents.Component c in components) {
                if (is_cancelled())
                    return;
                int vid = int.MaxValue;
                foreach (int tid in c.Indices) {
                    Index3i t = parts.GetTriangle(tid);
                    vid = Math.Min(vid, Math.Min(t.a, Math.Min(t.b, t.c)));
                }
                Vector3d p = parts.GetVertex(vid);
                int winding;
                if (bounds.Contains(p) && gs.VolumeSampleCells.ExactWinding(solid, tree, p, bounds, out winding) && winding != 0)
                    list.Add(new SweepContact {
                        Kind = SweepContactKind.VertexInSolid, First = vid, Second = DMesh3.InvalidID, FirstOfMeshA = ofA,
                        Result = new CcdResult { Status = CcdStatus.Collision }, ExactTime = ExactCertification ? ExactCcdTime.Zero : ExactCcdTime.NoContact
                    });
            }
        }

        // ---- the search in the order of time (CollectAll = false)

        /// <summary> tests: the node pairs and the solver's boxes of the serial start of the search, the primitives of a job's two nodes together, and the pairs (possible and found) after which the jobs' pairs are solved </summary>
        internal int SerialNodePairs = 1 << 15, SerialBoxes = 1 << 17, JobPrimitives = 256;
        internal long GroupPairs = 1 << 22;
        internal int SolvePairs = 1 << 12;

        // a pair of nodes: which trees (0: vertices of A, triangles of B; 1: vertices of B, triangles of A; 2: edges), and
        // the time before which their boxes are apart
        struct NodePair
        {
            public double Time;
            public int Search, A, B, Depth, Sequence;

            // by time, then the deeper one (so that a search among equal times goes to a contact first)
            public bool Before(ref NodePair o)
            {
                if (Time != o.Time) return Time < o.Time;
                if (Depth != o.Depth) return Depth > o.Depth;
                return Sequence < o.Sequence;
            }
        }

        struct TimedPair
        {
            public PairRef Pair;
            public double Time;
        }

        struct TimedResult
        {
            public TimedPair Pair;
            public CcdResult Result;
            public ExactCcdTime Exact;
        }

        // per thread
        sealed class SearchWorker
        {
            public CcdSolver Solver;
            public readonly List<NodePair> Stack = new List<NodePair>();
            public readonly List<TimedPair> Found = new List<TimedPair>();
            public long Candidates;
        }

        MovingBoxTree[] searchFirst, searchSecond;
        MovingParts[] searchFirstParts, searchSecondParts;
        double searchPad, searchHalf;

        // Every pair whose boxes meet at some time up to the earliest near contact is solved; the result is the reduction of
        // these pairs, so it depends neither on the order nor on the pairs that were solved without need. bound: no pair
        // whose boxes first meet after it is needed (the start's contacts: 0).
        void compute_time_ordered(MovingParts a, MovingParts b, double pad, double half, List<SweepContact> atStart, bool parallel)
        {
            searchFirst = self ? new[] { a.Vertices, null, a.Edges } : new[] { a.Vertices, b.Vertices, a.Edges };
            searchSecond = self ? new[] { a.Triangles, null, a.Edges } : new[] { b.Triangles, a.Triangles, b.Edges };
            searchFirstParts = new[] { a, b, a };
            searchSecondParts = new[] { b, a, b };
            try {
                searchPad = pad;
                searchHalf = half;
                double bound = atStart.Count > 0 ? 0 : double.PositiveInfinity;
                var results = new List<TimedResult>();
                List<NodePair> rest = search_serially(ref bound, results);
                if (!cancelled)
                    search_jobs(split_jobs(rest), ref bound, results, parallel);
                if (!cancelled)
                    reduce(atStart, results);
            } finally {
                searchFirst = searchSecond = null;
                searchFirstParts = searchSecondParts = null;
            }
        }

        // The padding of the boxes. A pair whose boxes are apart up to a time has no contact before it. The padding also
        // covers the solver's tolerance: it reports a near contact only where the primitives are within MinSeparation + 2 e +
        // tolerance of each other in every coordinate (guarantee G3), so a pair with a near contact is never left out before that
        // time and the results stay those of the search over all pairs. The tolerance is at most RelativeTolerance times the
        // extent of all points, or e; a box that cannot be split any more is at most a rounding unit of the motion wide.
        double search_pad(AxisAlignedBox3d boundsA, AxisAlignedBox3d boundsB)
        {
            double m = 0, extent = 0;
            for (int c = 0; c < 3; ++c) {
                double lo = Math.Min(boundsA.Min[c], boundsB.Min[c]), hi = Math.Max(boundsA.Max[c], boundsB.Max[c]);
                if (lo > hi) return 0;      // no vertices
                m = Math.Max(m, Math.Max(Math.Abs(lo), Math.Abs(hi)));
                extent = Math.Max(extent, hi - lo);
            }
            double error = ExactInterval.Up(m * CcdSolver.FilterRelative + CcdSolver.FilterAbsolute);
            double tolerance = double.IsNaN(Options.Tolerance) ? Math.Max(ExactInterval.Up(Options.RelativeTolerance * extent), error) : Options.Tolerance;
            return MovingBoxTree.SafePad(Options.MinSeparation + tolerance + 3 * error, m);
        }

        double time_limit { get { return Options.TimeLimit; } }

        // the pair of nodes, if their boxes meet up to the bound
        bool meets(ref NodePair p, double bound)
        {
            if (self && p.Search == 2 && p.A == p.B) {
                p.Time = 0;
                return true;
            }
            return searchFirst[p.Search].NodesMeet(p.A, searchSecond[p.Search], p.B, searchPad, time_limit, out p.Time) && p.Time <= bound;
        }

        bool is_leaf_pair(ref NodePair p) { return searchFirst[p.Search].IsLeaf(p.A) && searchSecond[p.Search].IsLeaf(p.B); }

        // child k of a pair that is no leaf pair; false if there is none (a node against itself has three, the others two)
        bool child(ref NodePair p, int k, out NodePair c)
        {
            c = p;
            ++c.Depth;
            MovingBoxTree x = searchFirst[p.Search], y = searchSecond[p.Search];
            if (self && p.Search == 2 && p.A == p.B) {
                c.A = k < 2 ? x.Left(p.A) : x.Right(p.A);
                c.B = k == 0 ? x.Left(p.A) : x.Right(p.A);
                return k < 3;
            }
            if (x.SplitsFirst(p.A, y, p.B))
                c.A = k == 0 ? x.Left(p.A) : x.Right(p.A);
            else
                c.B = k == 0 ? y.Left(p.B) : y.Right(p.B);
            return k < 2;
        }

        // the pairs of primitives of a leaf pair whose boxes meet up to the bound, without those that share a vertex (self
        // sweep). A pair whose boxes over the whole step are apart is left out too: the padding of the moving boxes covers the
        // solver's error, so without this exact test two parts a rounding unit apart could be reported.
        void leaf_pairs(ref NodePair p, double bound, SearchWorker w)
        {
            MovingBoxTree x = searchFirst[p.Search], y = searchSecond[p.Search];
            bool same = self && p.Search == 2 && p.A == p.B;
            bool edges = p.Search == 2;
            MovingParts px = searchFirstParts[p.Search], py = searchSecondParts[p.Search];
            for (int i = x.Start(p.A), ei = i + x.Size(p.A); i < ei; ++i) {
                double time;
                if (x.PrimitiveMeetsNode(i, y, p.B, searchPad, time_limit, out time) == false || time > bound)
                    continue;
                for (int j = same ? i + 1 : y.Start(p.B), ej = y.Start(p.B) + y.Size(p.B); j < ej; ++j) {
                    if (x.PrimitivesMeet(i, y, j, searchPad, time_limit, out time) == false || time > bound || x.StepBoxesMeet(i, y, j, searchHalf) == false)
                        continue;
                    int xi = x.Primitive(i), yj = y.Primitive(j), first, second;
                    if (edges) {
                        Index2i e = px.EdgeVertices[xi], f = py.EdgeVertices[yj];
                        if (self && (e.a == f.a || e.a == f.b || e.b == f.a || e.b == f.b))
                            continue;
                        first = px.EdgeIds[xi]; second = py.EdgeIds[yj];
                        if (self && second < first) { int s = first; first = second; second = s; }
                    } else {
                        first = px.VertexIds[xi]; second = py.TriangleIds[yj];
                        Index3i t = py.TriangleVertices[yj];
                        if (self && (t.a == first || t.b == first || t.c == first))
                            continue;
                    }
                    ++w.Candidates;
                    var pair = new PairRef { Kind = edges ? SweepContactKind.EdgeEdge : SweepContactKind.VertexTriangle, OfA = p.Search != 1, First = first, Second = second };
                    w.Found.Add(new TimedPair { Pair = pair, Time = time });
                }
            }
        }

        TimedResult solve_timed(TimedPair p, CcdSolver solver, double bound)
        {
            solver.AbandonAfter = bound;
            var r = new TimedResult { Pair = p, Exact = ExactCcdTime.NoContact };
            r.Result = ExactCertification ? solve_pair_exact(p.Pair, solver, out r.Exact) : solve_pair(p.Pair, solver);
            if (solver.Abandoned) System.Threading.Interlocked.Increment(ref PairsAbandoned);
            // (a contact is never before its boxes meet; the smaller of the two keeps it if a tolerance above search_pad's was reached)
            if (r.Result.Status == CcdStatus.Collision)
                r.Pair.Time = Math.Min(r.Pair.Time, r.Result.NearContactTime);
            return r;
        }

        static void keep(ref TimedResult r, List<TimedResult> results, ref double bound)
        {
            if (r.Result.Status == CcdStatus.NoCollision)
                return;
            results.Add(r);
            if (r.Result.Status == CcdStatus.Collision)
                bound = Math.Min(bound, r.Result.NearContactTime);
        }

        // From the earliest pair of nodes on, one after the other: for most inputs that collide this reaches the contact, and
        // no pair is left. Ends after a fixed amount of work with the pairs that are left.
        List<NodePair> search_serially(ref double bound, List<TimedResult> results)
        {
            var queue = new List<NodePair>();
            int sequence = 0;
            for (int s = 0; s < 3; ++s)
                if (searchFirst[s] != null && searchFirst[s].Count > 0 && searchSecond[s].Count > 0) {
                    var root = new NodePair { Search = s, Sequence = sequence++ };
                    if (meets(ref root, bound))
                        push(queue, root);
                }
            var w = new SearchWorker { Solver = new CcdSolver() };
            long boxes = 0;
            for (int n = 0; n < SerialNodePairs && boxes < SerialBoxes && queue.Count > 0; ++n) {
                if (CancelF != null && (n & 15) == 0 && is_cancelled())
                    return queue;
                NodePair p = pop(queue);
                if (p.Time > bound) {
                    queue.Clear();
                    break;
                }
                if (is_leaf_pair(ref p)) {
                    w.Found.Clear();
                    leaf_pairs(ref p, bound, w);
                    foreach (TimedPair t in w.Found) {
                        if (CancelF != null && is_cancelled())
                            return queue;
                        TimedResult r = solve_timed(t, w.Solver, bound);
                        boxes += r.Result.Iterations;
                        keep(ref r, results, ref bound);
                    }
                    continue;
                }
                NodePair c;
                for (int k = 0; child(ref p, k, out c); ++k)
                    if (meets(ref c, bound)) {
                        c.Sequence = sequence++;
                        push(queue, c);
                    }
            }
            CandidatePairCount += w.Candidates;
            return queue;
        }

        static void push(List<NodePair> heap, NodePair p)
        {
            int i = heap.Count;
            heap.Add(p);
            while (i > 0) {
                int parent = (i - 1) >> 1;
                NodePair q = heap[parent];
                if (q.Before(ref p)) break;
                heap[i] = q;
                i = parent;
            }
            heap[i] = p;
        }

        static NodePair pop(List<NodePair> heap)
        {
            NodePair top = heap[0], last = heap[heap.Count - 1];
            heap.RemoveAt(heap.Count - 1);
            int n = heap.Count, i = 0;
            if (n == 0) return top;
            while (true) {
                int c = 2 * i + 1;
                if (c >= n) break;
                NodePair q = heap[c];
                if (c + 1 < n) {
                    NodePair r = heap[c + 1];
                    if (r.Before(ref q)) { q = r; ++c; }
                }
                if (last.Before(ref q)) break;
                heap[i] = q;
                i = c;
            }
            heap[i] = last;
            return top;
        }

        // the pairs of nodes that are left, split until the two nodes hold at most JobPrimitives primitives together, by time
        List<NodePair> split_jobs(List<NodePair> queue)
        {
            var jobs = new List<NodePair>();
            for (int k = 0; k < queue.Count; ++k) {     // (grows)
                if (CancelF != null && (k & 63) == 0 && is_cancelled())
                    return jobs;
                NodePair p = queue[k];
                if (is_leaf_pair(ref p) || searchFirst[p.Search].Size(p.A) + searchSecond[p.Search].Size(p.B) <= JobPrimitives) {
                    p.Depth = 0;
                    p.Sequence = k;
                    jobs.Add(p);
                    continue;
                }
                NodePair c;
                for (int i = 0; child(ref p, i, out c); ++i)
                    if (meets(ref c, double.PositiveInfinity))
                        queue.Add(c);
            }
            jobs.Sort((x, y) => x.Time != y.Time ? x.Time.CompareTo(y.Time) : x.Sequence.CompareTo(y.Sequence));
            return jobs;
        }

        // The jobs in the order of time, in groups: the bound of a group is that of the results before it, so the pairs a job
        // finds depend only on the input. The pairs are solved when there are enough of them, in parallel over the pairs.
        void search_jobs(List<NodePair> jobs, ref double bound, List<TimedResult> results, bool parallel)
        {
            var pairs = new List<TimedPair>();
            for (int g0 = 0, g1; g0 < jobs.Count && jobs[g0].Time <= bound; g0 = g1) {
                if (is_cancelled())
                    return;
                long possible = 0;
                for (g1 = g0; g1 < jobs.Count && (g1 == g0 || possible < GroupPairs); ++g1)
                    possible += (long)searchFirst[jobs[g1].Search].Size(jobs[g1].A) * searchSecond[jobs[g1].Search].Size(jobs[g1].B);
                var found = new TimedPair[g1 - g0][];
                var candidates = new long[g1 - g0];
                double b = bound;
                int first = g0;
                long c0 = System.Diagnostics.Stopwatch.GetTimestamp();
                Action<int, SearchWorker> job = (k, w) => {
                    if (is_cancelled())
                        return;
                    w.Found.Clear();
                    w.Candidates = 0;
                    w.Stack.Clear();
                    if (jobs[first + k].Time <= b)
                        w.Stack.Add(jobs[first + k]);
                    int steps = 0;
                    while (w.Stack.Count > 0) {
                        if (CancelF != null && (++steps & 63) == 0 && is_cancelled())
                            return;
                        if (cancelled)
                            return;
                        NodePair p = w.Stack[w.Stack.Count - 1], c;
                        w.Stack.RemoveAt(w.Stack.Count - 1);
                        if (is_leaf_pair(ref p)) {
                            leaf_pairs(ref p, b, w);
                            continue;
                        }
                        for (int i = 0; child(ref p, i, out c); ++i)
                            if (meets(ref c, b))
                                w.Stack.Add(c);
                    }
                    candidates[k] = w.Candidates;
                    if (w.Found.Count > 0)
                        found[k] = w.Found.ToArray();
                };
                if (parallel && found.Length > 1)
                    gParallel.ForRange(found.Length, () => new SearchWorker { Solver = new CcdSolver() }, job);
                else {
                    var w = new SearchWorker { Solver = new CcdSolver() };
                    for (int k = 0; k < found.Length; ++k) {
                        if (cancelled) break;
                        job(k, w);
                    }
                }
                if (cancelled)
                    return;
                CandidateSeconds += (System.Diagnostics.Stopwatch.GetTimestamp() - c0) / (double)System.Diagnostics.Stopwatch.Frequency;
                for (int k = 0; k < found.Length; ++k) {
                    CandidatePairCount += candidates[k];
                    if (found[k] != null) pairs.AddRange(found[k]);
                }
                if (pairs.Count >= SolvePairs || g1 == jobs.Count) {
                    solve_all(pairs, ref bound, results, parallel);
                    if (cancelled)
                        return;
                }
            }
            if (!cancelled)
                solve_all(pairs, ref bound, results, parallel);
        }

        // in chunks that grow from a few pairs to AbandonChunk, each with the bound of the results before it
        void solve_all(List<TimedPair> pairs, ref double bound, List<TimedResult> results, bool parallel)
        {
            int size = Math.Max(1, Math.Min(AbandonChunk, 256));
            for (int c0 = 0, c1; c0 < pairs.Count; c0 = c1, size = Math.Min(Math.Max(1, AbandonChunk), 2 * size)) {
                if (is_cancelled())
                    return;
                c1 = (int)Math.Min(pairs.Count, (long)c0 + size);
                var res = new TimedResult[c1 - c0];
                double b = bound;
                int first = c0;
                Action<int, CcdSolver> solve = (k, solver) => {
                    if (CancelF != null && (k & 15) == 0 && is_cancelled())
                        return;
                    if (cancelled)
                        return;
                    if (pairs[first + k].Time <= b)
                        res[k] = solve_timed(pairs[first + k], solver, b);
                    else
                        res[k].Result.Status = CcdStatus.NoCollision;     // (not needed: it first meets after a contact)
                };
                if (parallel && res.Length > 1)
                    gParallel.ForRange(res.Length, () => new CcdSolver(), solve);
                else {
                    var solver = new CcdSolver();
                    for (int k = 0; k < res.Length; ++k) {
                        if (cancelled) break;
                        solve(k, solver);
                    }
                }
                if (cancelled)
                    return;
                for (int k = 0; k < res.Length; ++k)
                    keep(ref res[k], results, ref bound);
            }
            pairs.Clear();
        }

        // the times, the status and Contacts from the start's contacts and the results of the pairs whose boxes meet up to the
        // earliest near contact (the others were solved or not by the order of the search; none of them is the first contact)
        void reduce(List<SweepContact> atStart, List<TimedResult> results)
        {
            CandidatePairs = (int)Math.Min(int.MaxValue, CandidatePairCount);
            bool overlap = atStart.Count > 0;
            double near = overlap ? 0 : double.PositiveInfinity;
            ExactCcdTime exact = overlap && ExactCertification ? ExactCcdTime.Zero : ExactCcdTime.NoContact;
            foreach (TimedResult r in results) {
                if (r.Result.Status == CcdStatus.InvalidInput) {
                    fail_invalid("a primitive pair failed solver input validation");
                    return;
                }
                if (r.Result.Status == CcdStatus.Collision) {
                    near = Math.Min(near, r.Result.NearContactTime);
                    if (r.Exact.CompareTo(exact) < 0) exact = r.Exact;
                }
            }
            double earliest = overlap ? 0 : Options.TimeLimit < 1 ? Options.TimeLimit : double.PositiveInfinity;
            bool limited = false;
            Contacts.AddRange(atStart);
            foreach (TimedResult r in results) {
                // (the solver's first box is cut to the time in which the boxes meet, so the second test alone has given the same so
                // far; the first makes it certain that a pair counts only if the search visits it whatever its order)
                if (r.Pair.Time > near || r.Result.TimeOfImpact > near)
                    continue;
                if (ExactCertification) {
                    if (r.Exact.CompareTo(exact) != 0) continue;
                } else {
                    earliest = Math.Min(earliest, r.Result.TimeOfImpact);
                    limited |= r.Result.Status == CcdStatus.IterationLimit;
                }
                Contacts.Add(new SweepContact { Kind = r.Pair.Pair.Kind, First = r.Pair.Pair.First, Second = r.Pair.Pair.Second, FirstOfMeshA = r.Pair.Pair.OfA, Result = r.Result, ExactTime = r.Exact });
            }
            if (exact.HasValue) {
                ExactEarliestTimeOfImpact = exact;
                earliest = exact.TimeLo;
                near = exact.TimeHi;
            }
            EarliestTimeOfImpact = earliest;
            EarliestNearContactTime = near;
            if (ExactCertification) Contacts.Sort(compareExact);
            else Contacts.Sort(compare);
            // (an overlap at the start is certain, whatever another pair's query says)
            Status = limited && overlap == false ? MeshSweepStatus.IterationLimit
                : near < double.PositiveInfinity ? MeshSweepStatus.Collision : MeshSweepStatus.NoCollision;
        }
    }
}
