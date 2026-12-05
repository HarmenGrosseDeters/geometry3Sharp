using System;
using System.Collections;
using System.Collections.Generic;
using System.Linq;
using System.Diagnostics;

namespace g3
{
	/// <summary> thrown by MeshBoundaryLoops.Compute() only if FailureBehavior or SpanBehavior is ThrowException </summary>
	public class MeshBoundaryLoopsException : Exception
	{
		public MeshBoundaryLoopsException(string message) : base(message) {}
		public bool UnclosedLoop = false;
		public bool BowtieFailure = false;
        public bool RepeatedEdge = false;
	}

	/// <summary>
	/// Extract the boundary EdgeLoops (holes) of a mesh; the constructor computes them by default. Enumerate
	/// the object, or use Loops / Count / this[i]. Each loop is a simple cycle (bowtie vertices split walks
	/// into simple loops) oriented along the boundary orientation (as required by the hole fillers), or along
	/// the majority of its edges if the triangles around it are inconsistently oriented (see
	/// IsConsistentlyOriented, SawInconsistentOrientation). A closed mesh has no loops.
	///
	/// Can also extract EdgeSpans for open (unclosed) boundary chains produced by EdgeFilterF (evaluated
	/// once per boundary edge; any cycles attached to open chains are extracted as simple loops). By default
	/// (SpanBehavior = Compute, FailureBehavior = ConvertToOpenSpan) open chains are collected in Spans and
	/// SawOpenSpans is set; no exception is thrown unless a ThrowException behavior is selected. The mesh is
	/// not modified.
	/// </summary>
    public class MeshBoundaryLoops : IEnumerable<EdgeLoop>
    {
        /// <summary> the mesh whose boundary is extracted (not modified) </summary>
        public DMesh3 Mesh;
        /// <summary> the boundary loops found by Compute() </summary>
        public List<EdgeLoop> Loops;

        /// <summary> unclosed boundary chains found by Compute() (if SpanBehavior is Compute) </summary>
        public List<EdgeSpan> Spans;       // spans are unclosed loops
        /// <summary> set to true if any open spans were found </summary>
        public bool SawOpenSpans = false;  // will be set to true if we find any open spans
        public bool FellBackToSpansOnFailure = false;       // set to true if we had to add spans to recover from failure
                                                            // currently this happens if we cannot extract simple loops from a loop with bowties

        // What should we do if we encounter open spans. Mainly a result of EdgeFilter, but can also
        // happen on meshes w/ crazy bowties
        public enum SpanBehaviors
        {
            Ignore, ThrowException, Compute
        };
        public SpanBehaviors SpanBehavior = SpanBehaviors.Compute;

        // What should we do if we encounter an unrecoverable failure while walking a loop
        public enum FailureBehaviors
        {
            ThrowException,       // die, and you clean up
            ConvertToOpenSpan     // keep un-closed loop as a span
        }
        public FailureBehaviors FailureBehavior = FailureBehaviors.ConvertToOpenSpan;

        // if enabled, only edges where this returns true are considered
        public Func<int, bool> EdgeFilterF = null;

        // if we throw an exception, we will try to set FailureBowties, so that client
        // can try repairing these vertices
        public List<int> FailureBowties = null;


        /// <summary> if bAutoCompute is true, Compute() runs here; otherwise set options and call Compute() </summary>
        public MeshBoundaryLoops(DMesh3 mesh, bool bAutoCompute = true)
        {
            this.Mesh = mesh;
			if (bAutoCompute)
           		Compute();
        }

        public int Count {
            get { return Loops.Count; }
        }
        public int SpanCount {
            get { return Spans.Count; }
        }

        public EdgeLoop this[int index] {
            get { return Loops[index]; }
        }

        public IEnumerator<EdgeLoop> GetEnumerator() {
            return Loops.GetEnumerator();
        }
        IEnumerator IEnumerable.GetEnumerator() {
            return Loops.GetEnumerator();
        }


        /// <summary>
        /// Index of Loop with largest vertex count (0 if there are no loops, so check Count first)
        /// </summary>
        public int MaxVerticesLoopIndex {
            get {
                int j = 0;
                for (int i = 1; i < Loops.Count; ++i) {
                    if (Loops[i].Vertices.Length > Loops[j].Vertices.Length)
                        j = i;
                }
                return j;
            }
        }


        /// <summary>
        /// find pair (loop_index,in_loop_index) of vertex vID in EdgeLoops, or Index2i.Max if not found
        /// </summary>
        public Index2i FindVertexIndex(int vID)
        {
            int N = Loops.Count;
            for (int li = 0; li < N; ++li) {
                int idx = Loops[li].FindVertexIndex(vID);
                if (idx >= 0)
                    return new Index2i(li, idx);
            }
            return Index2i.Max;
        }



        /// <summary>
        /// find the loop index that contains a vertex, or return -1
        /// </summary>
        public int FindLoopContainingVertex(int vid)
        {
            int N = Loops.Count;
            for (int li = 0; li < N; ++li) {
                if (Loops[li].Vertices.Contains(vid))
                    return li;
            }
            return -1;
        }


        /// <summary>
        /// find the loop index that contains an edge, or return -1
        /// </summary>
        public int FindLoopContainingEdge(int eid)
        {
            int N = Loops.Count;
            for (int li = 0; li < N; ++li) {
                if (Loops[li].Edges.Contains(eid))
                    return li;
            }
            return -1;
        }



		/// <summary>
		/// Find the set of boundary EdgeLoops (and Spans). If we encounter topological issues and
		/// FailureBehavior or SpanBehavior is ThrowException, we throw MeshBoundaryLoopsException w/ more
		/// info (if possible); with the default behaviors the problem chains become Spans instead.
		/// Diagnostic flags and FailureBowties are reset before each computation. Always returns true.
		/// </summary>
		public bool Compute()
        {
            SawOpenSpans = false;
            FellBackToSpansOnFailure = false;
            FailureBowties = null;
            SawInconsistentOrientation = false;
            if (EdgeFilterF == null)
                return compute_closed_walks();
            return compute_filtered();
        }


        /// <summary>
        /// true if a loop had to be walked against the boundary orientation somewhere (inconsistently
        /// oriented triangles along the boundary). Such loops follow the majority orientation.
        /// </summary>
        public bool SawInconsistentOrientation = false;

        /// <summary>
        /// true if every edge of the loop runs in its boundary orientation (as given by the adjacent
        /// triangle). Filling a loop that is not consistently oriented can create a non-orientable surface.
        /// </summary>
        public bool IsConsistentlyOriented(EdgeLoop loop)
        {
            int N = loop.Vertices.Length;
            for (int j = 0; j < N; ++j) {
                if (Mesh.GetOrientedBoundaryEdgeV(loop.Edges[j]).a != loop.Vertices[j])
                    return false;
            }
            return true;
        }


        // Every boundary vertex has an even number of boundary edges (each triangle fan around it ends in
        // two of them), so without an edge filter the boundary edges always decompose into closed loops.
        // Walk closed walks, preferring the boundary orientation and the left-turn rule at bowties, but
        // continuing against the orientation if there is no other way, then split each walk into simple
        // loops at repeated vertices.
        bool compute_closed_walks()
        {
            Loops = new List<EdgeLoop>();
            Spans = new List<EdgeSpan>();
            if (Mesh.CachedIsClosed)
                return true;

            BitArray used_edge = new BitArray(Mesh.MaxEdgeID);
            int[] all_e = new int[16];
            List<int> walkV = new List<int>(), walkE = new List<int>();

            foreach (int eStart in Mesh.BoundaryEdgeIndices()) {
                if (used_edge[eStart])
                    continue;
                walk_closed_from(eStart, null, used_edge, ref all_e, walkV, walkE);
            }
            return true;
        }


        // Filtered boundary edges can form open chains (vertices of odd filtered degree) as well as
        // closed cycles (all remaining edges after open trails are removed have even degree).
        // Evaluate EdgeFilterF once per boundary edge, trace open trails from odd-degree vertices first
        // (popping any attached simple cycles into Loops), then decompose all remaining even-degree
        // edges into simple closed loops with the same O(N) stack decomposition.
        bool compute_filtered()
        {
            Loops = new List<EdgeLoop>();
            Spans = new List<EdgeSpan>();
            if (Mesh.CachedIsClosed)
                return true;

            int NE = Mesh.MaxEdgeID;
            BitArray in_filter = new BitArray(NE);
            List<int> filtered_edges = new List<int>();
            Dictionary<int, int> rem_deg = new Dictionary<int, int>();

            foreach (int eid in Mesh.BoundaryEdgeIndices()) {
                if (EdgeFilterF(eid) == false)
                    continue;
                in_filter[eid] = true;
                filtered_edges.Add(eid);
                Index2i ev = Mesh.GetEdgeV(eid);
                rem_deg.TryGetValue(ev.a, out int da);
                rem_deg[ev.a] = da + 1;
                rem_deg.TryGetValue(ev.b, out int db);
                rem_deg[ev.b] = db + 1;
            }

            if (filtered_edges.Count == 0)
                return true;

            // Collect odd-degree vertices in deterministic order (order of first appearance in filtered_edges).
            List<int> odd_verts = new List<int>();
            HashSet<int> odd_seen = new HashSet<int>();
            for (int i = 0; i < filtered_edges.Count; ++i) {
                Index2i ev = Mesh.GetEdgeV(filtered_edges[i]);
                if ((rem_deg[ev.a] & 1) != 0 && odd_seen.Add(ev.a))
                    odd_verts.Add(ev.a);
                if ((rem_deg[ev.b] & 1) != 0 && odd_seen.Add(ev.b))
                    odd_verts.Add(ev.b);
            }

            if (odd_verts.Count > 0 && SpanBehavior == SpanBehaviors.ThrowException)
                throw new MeshBoundaryLoopsException("MeshBoundaryLoops.Compute: found open span at vertex " + odd_verts[0]) { UnclosedLoop = true };

            BitArray used_edge = new BitArray(NE);
            int[] all_e = new int[16];
            List<int> walkV = new List<int>(), walkE = new List<int>();

            // Phase 1: trace open trails starting from odd-degree vertices.
            for (int oi = 0; oi < odd_verts.Count; ++oi) {
                int startV = odd_verts[oi];
                while ((rem_deg[startV] & 1) != 0) {
                    int nbe = collect_unused_boundary_edges(startV, in_filter, used_edge, ref all_e);
                    if (nbe == 0)
                        break;
                    // Prefer starting along an outgoing oriented boundary edge when available.
                    int eStart = all_e[0];
                    for (int k = 0; k < nbe; ++k) {
                        if (Mesh.GetOrientedBoundaryEdgeV(all_e[k]).a == startV) {
                            eStart = all_e[k];
                            break;
                        }
                    }

                    walkV.Clear();
                    walkE.Clear();
                    used_edge[eStart] = true;
                    int curV = Mesh.edge_other_v(eStart, startV);
                    rem_deg[startV]--;
                    rem_deg[curV]--;
                    walkV.Add(startV);
                    walkE.Add(eStart);
                    int curE = eStart;

                    while (true) {
                        int nextCount = collect_unused_boundary_edges(curV, in_filter, used_edge, ref all_e);
                        if (nextCount == 0)
                            break;
                        int eNext = choose_next_edge(curE, curV, all_e, nextCount, used_edge);
                        used_edge[eNext] = true;
                        int nextV = Mesh.edge_other_v(eNext, curV);
                        rem_deg[curV]--;
                        rem_deg[nextV]--;
                        walkV.Add(curV);
                        walkE.Add(eNext);
                        curV = nextV;
                        curE = eNext;
                    }

                    split_open_walk(walkV, walkE, curV);
                }
            }

            // Phase 2: all remaining unused filtered edges form an even-degree subgraph -> closed loops.
            for (int i = 0; i < filtered_edges.Count; ++i) {
                int eStart = filtered_edges[i];
                if (used_edge[eStart])
                    continue;
                walk_closed_from(eStart, in_filter, used_edge, ref all_e, walkV, walkE);
            }

            return true;
        }


        void walk_closed_from(int eStart, BitArray in_filter, BitArray used_edge, ref int[] all_e, List<int> walkV, List<int> walkE)
        {
            walkV.Clear();
            walkE.Clear();
            Index2i ev = Mesh.GetOrientedBoundaryEdgeV(eStart);
            int startV = ev.a, curV = ev.b, curE = eStart;
            used_edge[eStart] = true;
            walkV.Add(startV);
            walkE.Add(eStart);

            bool stuck = false;
            while (curV != startV) {
                int nbe = collect_unused_boundary_edges(curV, in_filter, used_edge, ref all_e);
                if (nbe == 0) {     // cannot happen for valid meshes (even boundary valence)
                    stuck = true;
                    break;
                }
                int eNext = choose_next_edge(curE, curV, all_e, nbe, used_edge);
                used_edge[eNext] = true;
                walkV.Add(curV);
                walkE.Add(eNext);
                curV = Mesh.edge_other_v(eNext, curV);
                curE = eNext;
            }

            if (stuck) {
                SawOpenSpans = true;
                FellBackToSpansOnFailure = true;
                if (FailureBehavior == FailureBehaviors.ThrowException || SpanBehavior == SpanBehaviors.ThrowException)
                    throw new MeshBoundaryLoopsException("MeshBoundaryLoops.Compute: boundary walk got stuck at vertex " + curV) { UnclosedLoop = true };
                if (SpanBehavior == SpanBehaviors.Compute)
                    Spans.Add(EdgeSpan.FromEdges(Mesh, new List<int>(walkE)));
                return;
            }
            split_into_simple_loops(walkV, walkE);
        }


        int collect_unused_boundary_edges(int vid, BitArray in_filter, BitArray used_edge, ref int[] all_e)
        {
            int nbe = Mesh.VtxBoundaryEdges(vid, ref all_e[0], ref all_e[1]);
            if (nbe > 2) {
                if (nbe > all_e.Length)
                    all_e = new int[2 * nbe];
                nbe = Mesh.VtxAllBoundaryEdges(vid, all_e);
            }
            int outCount = 0;
            for (int k = 0; k < nbe; ++k) {
                int e = all_e[k];
                if (used_edge[e])
                    continue;
                if (in_filter != null && !in_filter[e])
                    continue;
                all_e[outCount++] = e;
            }
            return outCount;
        }


        int choose_next_edge(int curE, int curV, int[] unused_edges, int count, BitArray used_edge)
        {
            if (count == 1)
                return unused_edges[0];
            int eNext = find_left_turn_edge(curE, curV, unused_edges, count, used_edge);
            if (eNext != -1)
                return eNext;
            // No properly oriented continuation: take the first unused edge.
            return unused_edges[0];
        }


        // walk is v0 -e0-> v1 -e1-> ... -> v0. Cut out a loop whenever a vertex repeats.
        void split_into_simple_loops(List<int> walkV, List<int> walkE)
        {
            int N = walkE.Count;
            List<int> stackV = new List<int>(), stackE = new List<int>();
            Dictionary<int, int> stackPos = new Dictionary<int, int>();
            for (int i = 0; i <= N; ++i) {
                int v = (i < N) ? walkV[i] : walkV[0];
                int k;
                if (stackPos.TryGetValue(v, out k)) {
                    add_loop(stackV.GetRange(k, stackV.Count - k), stackE.GetRange(k, stackE.Count - k));
                    for (int j = k; j < stackV.Count; ++j)
                        stackPos.Remove(stackV[j]);
                    stackV.RemoveRange(k, stackV.Count - k);
                    stackE.RemoveRange(k, stackE.Count - k);
                }
                if (i < N) {
                    stackPos[v] = stackV.Count;
                    stackV.Add(v);
                    stackE.Add(walkE[i]);
                }
            }
        }


        // Open trail v0 -e0-> v1 -e1-> ... -e_{N-1}-> endV (v0 != endV). Pop any repeated-vertex
        // cycles as simple loops; the remaining stack plus endV is a simple open EdgeSpan.
        void split_open_walk(List<int> walkV, List<int> walkE, int endV)
        {
            int N = walkE.Count;
            List<int> stackV = new List<int>(), stackE = new List<int>();
            Dictionary<int, int> stackPos = new Dictionary<int, int>();
            for (int i = 0; i <= N; ++i) {
                int v = (i < N) ? walkV[i] : endV;
                if (stackPos.TryGetValue(v, out int k)) {
                    add_loop(stackV.GetRange(k, stackV.Count - k), stackE.GetRange(k, stackE.Count - k));
                    for (int j = k; j < stackV.Count; ++j)
                        stackPos.Remove(stackV[j]);
                    stackV.RemoveRange(k, stackV.Count - k);
                    stackE.RemoveRange(k, stackE.Count - k);
                }
                if (i < N) {
                    stackPos[v] = stackV.Count;
                    stackV.Add(v);
                    stackE.Add(walkE[i]);
                }
            }

            if (stackE.Count > 0) {
                stackV.Add(endV);
                add_span(stackV, stackE);
            }
        }


        // loop edge j connects vertices j and j+1. Orient along the majority of its boundary edges.
        void add_loop(List<int> vertices, List<int> edges)
        {
            int N = vertices.Count;
            int nForward = 0;
            for (int j = 0; j < N; ++j) {
                if (Mesh.GetOrientedBoundaryEdgeV(edges[j]).a == vertices[j])
                    nForward++;
            }
            if (nForward != 0 && nForward != N)
                SawInconsistentOrientation = true;
            if (2 * nForward < N) {
                vertices.Reverse();
                if (N > 1)
                    edges.Reverse(0, N - 1);
            }
            EdgeLoop loop = new EdgeLoop(Mesh);
            loop.Vertices = vertices.ToArray();
            loop.Edges = edges.ToArray();
            Loops.Add(loop);
        }


        // Open span edge j connects vertices[j] and vertices[j+1]. Orient along the majority of its boundary edges.
        void add_span(List<int> vertices, List<int> edges)
        {
            int N = edges.Count;
            int nForward = 0;
            for (int j = 0; j < N; ++j) {
                if (Mesh.GetOrientedBoundaryEdgeV(edges[j]).a == vertices[j])
                    nForward++;
            }
            if (nForward != 0 && nForward != N)
                SawInconsistentOrientation = true;
            if (2 * nForward < N) {
                vertices.Reverse();
                edges.Reverse();
            }
            SawOpenSpans = true;
            if (SpanBehavior == SpanBehaviors.Compute) {
                EdgeSpan span = new EdgeSpan(Mesh);
                span.Vertices = vertices.ToArray();
                span.Edges = edges.ToArray();
                Spans.Add(span);
            }
        }


        internal static Vector3d SafeUnitVector(Vector3d v)
        {
            if (!v.IsFinite)
                return Vector3d.Zero;
            double m = v.MaxAbs;
            if (!(m > 0))
                return Vector3d.Zero;
            v /= m;
            double len = v.Length;
            return (len > 0 && MathUtil.IsFinite(len)) ? (v / len) : Vector3d.Zero;
        }

        internal static Vector3d SafeEdgeDirection(Vector3d from, Vector3d to)
        {
            if (!from.IsFinite || !to.IsFinite)
                return Vector3d.Zero;
            Vector3d d = to - from;
            if (!d.IsFinite)
                d = 0.5 * to - 0.5 * from;
            return SafeUnitVector(d);
        }

        internal static Vector3d SafeTriUnitNormal(DMesh3 mesh, int tid)
        {
            Index3i tv = mesh.GetTriangle(tid);
            Vector3d a = mesh.GetVertex(tv.a);
            Vector3d b = mesh.GetVertex(tv.b);
            Vector3d c = mesh.GetVertex(tv.c);
            Vector3d ab = SafeEdgeDirection(a, b);
            Vector3d ac = SafeEdgeDirection(a, c);
            if (ab == Vector3d.Zero || ac == Vector3d.Zero)
                return Vector3d.Zero;
            Vector3d cross = ab.Cross(ac);
            if (cross.MaxAbs <= 1e-12)
                return Vector3d.Zero;
            return SafeUnitVector(cross);
        }

        // Monotonic proxy in (-2, 2] for the signed angle in (-pi, pi] from vFrom to vTo projected
        // onto the plane orthogonal to unit normal planeN (antiparallel -> +2, matching PlaneAngleSignedD).
        internal static bool TryProjectedTurnScore(Vector3d vFrom, Vector3d vTo, Vector3d planeN, out double score)
        {
            score = 0.0;
            if (planeN == Vector3d.Zero || vFrom == Vector3d.Zero || vTo == Vector3d.Zero)
                return false;
            Vector3d pFrom = vFrom - vFrom.Dot(planeN) * planeN;
            Vector3d pTo = vTo - vTo.Dot(planeN) * planeN;
            if (pFrom.MaxAbs <= 1e-12 || pTo.MaxAbs <= 1e-12)
                return false;
            Vector3d u = SafeUnitVector(pFrom);
            Vector3d v = SafeUnitVector(pTo);
            if (u == Vector3d.Zero || v == Vector3d.Zero)
                return false;
            double sinVal = u.Cross(v).Dot(planeN);
            double cosVal = u.Dot(v);
            if (!MathUtil.IsFinite(sinVal) || !MathUtil.IsFinite(cosVal))
                return false;
            if (Math.Abs(sinVal) <= 1e-12)
                score = (cosVal < 0.0) ? 2.0 : 0.0;
            else
                score = (sinVal < 0.0) ? (cosVal - 1.0) : (1.0 - cosVal);
            return true;
        }


        Vector3d get_vtx_normal(int vid, int incoming_e)
        {
            Vector3d sum = Vector3d.Zero;
            int count = 0;
            foreach (int ti in Mesh.VtxTrianglesItr(vid)) {
                Vector3d tn = SafeTriUnitNormal(Mesh, ti);
                if (tn != Vector3d.Zero) {
                    sum += tn;
                    count++;
                }
            }
            if (count > 0 && sum.MaxAbs > 1e-12 * count)
                return SafeUnitVector(sum);
            // Incident fans canceled or were degenerate; fall back to the incoming edge's triangle normal.
            Index2i et = Mesh.GetEdgeT(incoming_e);
            if (et.a != DMesh3.InvalidID)
                return SafeTriUnitNormal(Mesh, et.a);
            return Vector3d.Zero;
        }


        // Pick the sharpest left-turn unused outgoing boundary edge at bowtie_v in double precision.
        // Immune to float overflow/underflow and non-finite coordinates; falls back to the first
        // valid unused outgoing edge if geometry is degenerate or non-finite.
        int find_left_turn_edge(int incoming_e, int bowtie_v, int[] bdry_edges, int bdry_edges_count, BitArray used_edges)
        {
            Vector3d n = get_vtx_normal(bowtie_v, incoming_e);
            int other_v = Mesh.edge_other_v(incoming_e, bowtie_v);
            Vector3d ab = SafeEdgeDirection(Mesh.GetVertex(other_v), Mesh.GetVertex(bowtie_v));

            int best_e = -1;
            double best_score = double.PositiveInfinity;
            int fallback_e = -1;

            for (int i = 0; i < bdry_edges_count; ++i) {
                int bdry_eid = bdry_edges[i];
                if (used_edges[bdry_eid])
                    continue;
                Index2i bdry_ev = Mesh.GetOrientedBoundaryEdgeV(bdry_eid);
                if (bdry_ev.a != bowtie_v)
                    continue;

                if (fallback_e == -1)
                    fallback_e = bdry_eid;

                Vector3d bc = SafeEdgeDirection(Mesh.GetVertex(bowtie_v), Mesh.GetVertex(bdry_ev.b));
                if (TryProjectedTurnScore(ab, bc, n, out double score) && score < best_score) {
                    best_score = score;
                    best_e = bdry_eid;
                }
            }

            return (best_e != -1) ? best_e : fallback_e;
        }

    }




}
