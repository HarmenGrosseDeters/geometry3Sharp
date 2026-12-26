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
            ThrowException,       // throw on unrecoverable failure (bowties and inconsistent edges are resolved by fallback)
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



        // Internal diagnostics for linear-work regression tests.
        internal int FallbackWorkCount;
        internal int CompactionCount;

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
            FallbackWorkCount = 0;
            CompactionCount = 0;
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
                walk_closed_from(eStart, null, used_edge, null, ref all_e, walkV, walkE);
            }
            return true;
        }


        // Evaluate EdgeFilterF once per boundary edge, then run upstream's filtered walk + extract_subloops
        // fast path so loop/span order, BowtieVertices, and ThrowException vertex names match upstream
        // wherever upstream succeeds cleanly. When a walk hits a defect (inconsistent orientation,
        // repeated edge, forward bowtie failure, open walk swallowing a closed cycle, or interleaved
        // bowties), fall back strictly for that connected component, leaving all other components intact.
        bool compute_filtered()
        {
            Loops = new List<EdgeLoop>();
            Spans = new List<EdgeSpan>();
            if (Mesh.CachedIsClosed)
                return true;

            int NE = Mesh.MaxEdgeID;
            BitArray in_filter = new BitArray(NE);
            List<int> filtered_edges = new List<int>();
            foreach (int eid in Mesh.BoundaryEdgeIndices()) {
                if (EdgeFilterF(eid) == false)
                    continue;
                in_filter[eid] = true;
                filtered_edges.Add(eid);
            }

            if (filtered_edges.Count == 0)
                return true;

            BitArray used_edge = new BitArray(NE);
            BitArray comp_in_fallback = null;
            Dictionary<int, int> fallback_orig_deg = null;
            Dictionary<int, int> fast_loop_idx = null;
            Dictionary<int, int> fast_span_idx = null;
            HashSet<int> open_span_bowties = null;
            HashSet<int> ignored_span_edges = (SpanBehavior == SpanBehaviors.Ignore) ? new HashSet<int>() : null;
            int null_loop_count = 0, null_span_count = 0;
            List<int> loop_edges = new List<int>();
            List<int> loop_verts = new List<int>();
            List<int> bowties = new List<int>();
            List<int> walkV = null, walkE = null;
            int[] all_e = new int[16];

            try {
                for (int fi = 0; fi < filtered_edges.Count; ++fi) {
                    int eid = filtered_edges[fi];
                    if (used_edge[eid])
                        continue;

                    if (comp_in_fallback != null && comp_in_fallback[eid]) {
                        walk_closed_from(eid, in_filter, used_edge, fallback_orig_deg, ref all_e, walkV, walkE);
                        continue;
                    }

                    int eStart = eid;
                    used_edge[eStart] = true;
                    loop_edges.Add(eStart);
                    int eCur = eid;

                    bool bClosed = false;
                    bool bIsOpenSpan = false;
                    bool needComponentFallback = false;
                    while (!bClosed) {
                        Index2i ev = Mesh.GetOrientedBoundaryEdgeV(eCur);
                        int cure_a = ev.a, cure_b = ev.b;
                        if (bIsOpenSpan) {
                            cure_a = ev.b; cure_b = ev.a;
                        } else {
                            loop_verts.Add(cure_a);
                        }

                        int e0 = -1, e1 = -1;
                        int orig_bdry = Mesh.VtxBoundaryEdges(cure_b, ref e0, ref e1);
                        int bdry_nbrs = orig_bdry;
                        if (orig_bdry > 2) {
                            if (orig_bdry >= all_e.Length)
                                all_e = new int[2 * orig_bdry];
                            int num_be = Mesh.VtxAllBoundaryEdges(cure_b, all_e);
                            int kept = 0;
                            for (int k = 0; k < num_be; ++k) {
                                if (in_filter[all_e[k]])
                                    all_e[kept++] = all_e[k];
                            }
                            bdry_nbrs = kept;
                            if (bdry_nbrs == 2) {
                                e0 = all_e[0]; e1 = all_e[1];
                            }
                        } else {
                            if (orig_bdry >= 1 && !in_filter[e0]) bdry_nbrs--;
                            if (orig_bdry >= 2 && !in_filter[e1]) bdry_nbrs--;
                        }

                        if (bdry_nbrs < 2) {
                            if (SpanBehavior == SpanBehaviors.ThrowException)
                                throw new MeshBoundaryLoopsException("MeshBoundaryLoops.Compute: found open span at vertex " + cure_b) { UnclosedLoop = true };
                            if (bIsOpenSpan) {
                                bClosed = true;
                                continue;
                            } else {
                                bIsOpenSpan = true;
                                eCur = loop_edges[0];
                                loop_edges.Reverse();
                                continue;
                            }
                        }

                        int eNext = -1;
                        if (bdry_nbrs > 2) {
                            if (cure_b == loop_verts[0]) {
                                eNext = -2;
                            } else {
                                eNext = find_left_turn_edge(eCur, cure_b, all_e, bdry_nbrs, used_edge);
                                if (eNext == -1) {
                                    if (bIsOpenSpan) {
                                        if (open_span_bowties == null)
                                            open_span_bowties = new HashSet<int>();
                                        open_span_bowties.Add(cure_b);
                                        bClosed = true;
                                        continue;
                                    }
                                    if (FailureBehavior == FailureBehaviors.ConvertToOpenSpan
                                        && SpanBehavior != SpanBehaviors.ThrowException
                                        && loop_edges.Count == 1
                                        && (bdry_nbrs < orig_bdry || (open_span_bowties != null && open_span_bowties.Contains(cure_b)))) {
                                        // Master converts a 1-edge closed-walk -1 into a valid oriented span without
                                        // unwinding the component; gated strictly to this bowtie (filter-cut or an
                                        // open-span endpoint in the same component) so unrelated components cannot affect it.
                                        if (open_span_bowties == null)
                                            open_span_bowties = new HashSet<int>();
                                        open_span_bowties.Add(loop_verts[0]);
                                        bIsOpenSpan = true;
                                        bClosed = true;
                                        continue;
                                    }
                                    needComponentFallback = true;
                                    break;
                                }
                                if (bIsOpenSpan) {
                                    needComponentFallback = true;
                                    break;
                                }
                            }

                            if (!bowties.Contains(cure_b))
                                bowties.Add(cure_b);
                        } else {
                            Debug.Assert(e0 == eCur || e1 == eCur);
                            eNext = (e0 == eCur) ? e1 : e0;
                            if (eNext != eStart) {
                                Index2i next_ev = Mesh.GetOrientedBoundaryEdgeV(eNext);
                                if (bIsOpenSpan ? (next_ev.b != cure_b) : (next_ev.a != cure_b)) {
                                    needComponentFallback = true;
                                    break;
                                }
                            }
                        }

                        if (eNext == -2 || eNext == eStart) {
                            bClosed = true;
                        } else if (used_edge[eNext]) {
                            needComponentFallback = true;
                            break;
                        } else {
                            loop_edges.Add(eNext);
                            used_edge[eNext] = true;
                            eCur = eNext;
                        }
                    }

                    if (!needComponentFallback) {
                        if (bIsOpenSpan) {
                            loop_edges.Reverse();
                            if (bowties.Count > 0) {
                                EdgeSpan checkSpan = build_fast_span(loop_edges);
                                HashSet<int> seenV = new HashSet<int>();
                                for (int vi = 0; vi < checkSpan.Vertices.Length; ++vi) {
                                    if (!seenV.Add(checkSpan.Vertices[vi])) {
                                        needComponentFallback = true;
                                        break;
                                    }
                                }
                                if (!needComponentFallback) {
                                    SawOpenSpans = true;
                                    if (SpanBehavior == SpanBehaviors.Compute) {
                                        if (fast_span_idx == null)
                                            fast_span_idx = new Dictionary<int, int>();
                                        fast_span_idx[checkSpan.Edges[0]] = Spans.Count;
                                        Spans.Add(checkSpan);
                                    } else if (ignored_span_edges != null) {
                                        ignored_span_edges.Add(eStart);
                                    }
                                }
                            } else {
                                SawOpenSpans = true;
                                if (SpanBehavior == SpanBehaviors.Compute) {
                                    EdgeSpan span = build_fast_span(loop_edges);
                                    if (fast_span_idx == null)
                                        fast_span_idx = new Dictionary<int, int>();
                                    fast_span_idx[span.Edges[0]] = Spans.Count;
                                    Spans.Add(span);
                                } else if (ignored_span_edges != null) {
                                    ignored_span_edges.Add(eStart);
                                }
                            }
                        } else if (bowties.Count > 0) {
                            List<EdgeLoop> subloops = extract_subloops(loop_verts, loop_edges, bowties);
                            if (subloops == null) {
                                needComponentFallback = true;
                            } else {
                                if (fast_loop_idx == null)
                                    fast_loop_idx = new Dictionary<int, int>();
                                for (int si = 0; si < subloops.Count; ++si) {
                                    EdgeLoop sl = subloops[si];
                                    fast_loop_idx[sl.Edges[0]] = Loops.Count;
                                    Loops.Add(sl);
                                }
                            }
                        } else {
                            EdgeLoop loop = new EdgeLoop(Mesh);
                            loop.Vertices = loop_verts.ToArray();
                            loop.Edges = loop_edges.ToArray();
                            if (fast_loop_idx == null)
                                fast_loop_idx = new Dictionary<int, int>();
                            fast_loop_idx[loop.Edges[0]] = Loops.Count;
                            Loops.Add(loop);
                        }
                    }

                    loop_edges.Clear();
                    loop_verts.Clear();
                    bowties.Clear();

                    if (needComponentFallback) {
                        if (comp_in_fallback == null) {
                            comp_in_fallback = new BitArray(NE);
                            fallback_orig_deg = new Dictionary<int, int>();
                            walkV = new List<int>();
                            walkE = new List<int>();
                        }
                        run_component_fallback(eStart, in_filter, used_edge, comp_in_fallback, fallback_orig_deg,
                            fast_loop_idx, fast_span_idx, ignored_span_edges,
                            ref null_loop_count, ref null_span_count, ref all_e, walkV, walkE);
                    }
                }
            } finally {
                if (null_loop_count > 0) {
                    CompactionCount++;
                    FallbackWorkCount += Loops.Count;
                    Loops.RemoveAll(l => l == null);
                }
                if (null_span_count > 0) {
                    CompactionCount++;
                    FallbackWorkCount += Spans.Count;
                    Spans.RemoveAll(s => s == null);
                }
            }

            return true;
        }


        EdgeSpan build_fast_span(List<int> loop_edges)
        {
            // Upstream EdgeSpan.FromEdges uses unoriented GetEdgeV for 1-edge spans; orient along the boundary.
            if (loop_edges.Count == 1) {
                int e = loop_edges[0];
                Index2i ev = Mesh.GetOrientedBoundaryEdgeV(e);
                return new EdgeSpan(Mesh) {
                    Vertices = new int[] { ev.a, ev.b },
                    Edges = new int[] { e }
                };
            }
            return EdgeSpan.FromEdges(Mesh, loop_edges);
        }


        // Per-component fallback for filtered boundaries where upstream's oriented walk fails
        // (inconsistent orientation, repeated edges, bowtie failure, open walk swallowing a closed
        // cycle, or interleaved bowties). Unwinds only eStart's connected component in O(|comp|)
        // by null-marking removed fast-path outputs for a single end-of-run compaction.
        void run_component_fallback(
            int eStart, BitArray in_filter, BitArray used_edge, BitArray comp_in_fallback,
            Dictionary<int, int> fallback_orig_deg,
            Dictionary<int, int> fast_loop_idx, Dictionary<int, int> fast_span_idx,
            HashSet<int> ignored_span_edges,
            ref int null_loop_count, ref int null_span_count,
            ref int[] all_e, List<int> walkV, List<int> walkE)
        {
            // Discover the full filtered connected component containing eStart.
            List<int> comp_edges = new List<int>();
            HashSet<int> comp_edge_set = new HashSet<int>();
            Queue<int> bfs_v = new Queue<int>();
            HashSet<int> bfs_v_seen = new HashSet<int>();

            Index2i start_ev = Mesh.GetEdgeV(eStart);
            bfs_v.Enqueue(start_ev.a); bfs_v_seen.Add(start_ev.a);
            if (bfs_v_seen.Add(start_ev.b))
                bfs_v.Enqueue(start_ev.b);

            while (bfs_v.Count > 0) {
                int v = bfs_v.Dequeue();
                int nbe = Mesh.VtxBoundaryEdges(v, ref all_e[0], ref all_e[1]);
                if (nbe > 2) {
                    if (nbe > all_e.Length)
                        all_e = new int[2 * nbe];
                    nbe = Mesh.VtxAllBoundaryEdges(v, all_e);
                }
                for (int k = 0; k < nbe; ++k) {
                    int ek = all_e[k];
                    if (!in_filter[ek])
                        continue;
                    if (comp_edge_set.Add(ek))
                        comp_edges.Add(ek);
                    int other = Mesh.edge_other_v(ek, v);
                    if (bfs_v_seen.Add(other))
                        bfs_v.Enqueue(other);
                }
            }

            comp_edges.Sort();
            FallbackWorkCount += comp_edges.Count;

            Dictionary<int, int> comp_orig_deg = new Dictionary<int, int>();
            Dictionary<int, int> rem_in = new Dictionary<int, int>();
            Dictionary<int, int> rem_out = new Dictionary<int, int>();

            // Unwind any prior fast-path loops/spans belonging to this component in O(|comp_edges|).
            for (int k = 0; k < comp_edges.Count; ++k) {
                int ce = comp_edges[k];
                if (fast_loop_idx != null && fast_loop_idx.TryGetValue(ce, out int li)) {
                    Loops[li] = null;
                    fast_loop_idx.Remove(ce);
                    null_loop_count++;
                }
                if (fast_span_idx != null && fast_span_idx.TryGetValue(ce, out int si)) {
                    Spans[si] = null;
                    fast_span_idx.Remove(ce);
                    null_span_count++;
                }
                if (ignored_span_edges != null)
                    ignored_span_edges.Remove(ce);

                used_edge[ce] = false;
                comp_in_fallback[ce] = true;
                Index2i ev = Mesh.GetOrientedBoundaryEdgeV(ce);
                comp_orig_deg.TryGetValue(ev.a, out int da);
                comp_orig_deg[ev.a] = da + 1;
                comp_orig_deg.TryGetValue(ev.b, out int db);
                comp_orig_deg[ev.b] = db + 1;
                rem_out.TryGetValue(ev.a, out int ro);
                rem_out[ev.a] = ro + 1;
                rem_in.TryGetValue(ev.b, out int ri);
                rem_in[ev.b] = ri + 1;
            }
            SawOpenSpans = (Spans.Count > null_span_count) || (ignored_span_edges != null && ignored_span_edges.Count > 0);

            HashSet<int> cut_bowties = null;
            int e0 = -1, e1 = -1;
            foreach (KeyValuePair<int, int> kv in comp_orig_deg) {
                fallback_orig_deg[kv.Key] = kv.Value;
                int totalBdry = Mesh.VtxBoundaryEdges(kv.Key, ref e0, ref e1);
                if (totalBdry > 2 && kv.Value < totalBdry) {
                    if (cut_bowties == null)
                        cut_bowties = new HashSet<int>();
                    cut_bowties.Add(kv.Key);
                }
            }

            bool is_open_endpoint(int v)
            {
                rem_in.TryGetValue(v, out int ri);
                rem_out.TryGetValue(v, out int ro);
                if (((ri + ro) & 1) != 0)
                    return true;
                return cut_bowties != null && cut_bowties.Contains(v) && ri != ro;
            }

            // Order open endpoints deterministically by smallest incident edge id in this component.
            List<int> comp_opens = new List<int>();
            HashSet<int> comp_open_set = new HashSet<int>();
            for (int k = 0; k < comp_edges.Count; ++k) {
                Index2i ev = Mesh.GetEdgeV(comp_edges[k]);
                if (is_open_endpoint(ev.a) && comp_open_set.Add(ev.a))
                    comp_opens.Add(ev.a);
                if (is_open_endpoint(ev.b) && comp_open_set.Add(ev.b))
                    comp_opens.Add(ev.b);
            }

            int first_open = (comp_opens.Count > 0) ? comp_opens[0] : DMesh3.InvalidID;

            // Trace open trails in this component.
            for (int oi = 0; oi < comp_opens.Count; ++oi) {
                int startV = comp_opens[oi];
                while (is_open_endpoint(startV)) {
                    int nbe = collect_unused_boundary_edges(startV, in_filter, used_edge, ref all_e);
                    if (nbe == 0)
                        break;
                    int eFirst = all_e[0];
                    Index2i first_ev = Mesh.GetOrientedBoundaryEdgeV(eFirst);
                    bool trailForward = (first_ev.a == startV);

                    walkV.Clear();
                    walkE.Clear();
                    used_edge[eFirst] = true;
                    rem_out[first_ev.a]--;
                    rem_in[first_ev.b]--;
                    int curV = Mesh.edge_other_v(eFirst, startV);
                    walkV.Add(startV);
                    walkE.Add(eFirst);
                    int curE = eFirst;

                    while (true) {
                        int nextCount = collect_unused_boundary_edges(curV, in_filter, used_edge, ref all_e);
                        if (nextCount == 0)
                            break;
                        int eNext;
                        if (cut_bowties != null && cut_bowties.Contains(curV)) {
                            eNext = find_left_turn_edge(curE, curV, all_e, nextCount, used_edge, trailForward);
                            if (eNext == -1)
                                break;
                        } else if (nextCount == 1) {
                            eNext = all_e[0];
                        } else {
                            eNext = find_left_turn_edge(curE, curV, all_e, nextCount, used_edge, trailForward);
                            if (eNext == -1)
                                eNext = all_e[0];
                        }
                        used_edge[eNext] = true;
                        Index2i next_ev = Mesh.GetOrientedBoundaryEdgeV(eNext);
                        rem_out[next_ev.a]--;
                        rem_in[next_ev.b]--;
                        int nextV = Mesh.edge_other_v(eNext, curV);
                        walkV.Add(curV);
                        walkE.Add(eNext);
                        curV = nextV;
                        curE = eNext;
                    }

                    if (is_open_endpoint(curV))
                        comp_opens.Add(curV);

                    SplitWalkIntoSimpleLoops(walkV, walkE, curV,
                        (lv, le) => add_loop(lv, le, fallback_orig_deg),
                        (sv, se) => {
                            // (a trail from an endpoint can close: at a cut bowtie with a flipped triangle)
                            if (SpanBehavior == SpanBehaviors.ThrowException)
                                throw new MeshBoundaryLoopsException("MeshBoundaryLoops.Compute: found open span at vertex " + first_open) { UnclosedLoop = true };
                            add_span(sv, se);
                            if (ignored_span_edges != null)
                                ignored_span_edges.Add(se[0]);
                        });
                }
            }

            // Walk any remaining unused closed cycles with min eid <= eStart now;
            // defer cycles with min eid > eStart to the outer ascending eid scan via comp_in_fallback.
            for (int k = 0; k < comp_edges.Count; ++k) {
                int ce = comp_edges[k];
                if (ce > eStart)
                    break;
                if (!used_edge[ce])
                    walk_closed_from(ce, in_filter, used_edge, fallback_orig_deg, ref all_e, walkV, walkE);
            }
        }


        void walk_closed_from(int eStart, BitArray in_filter, BitArray used_edge, Dictionary<int, int> bowtie_deg, ref int[] all_e, List<int> walkV, List<int> walkE)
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
            SplitWalkIntoSimpleLoops(walkV, walkE, walkV[0], (lv, le) => add_loop(lv, le, bowtie_deg));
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


        // Walk is v0 -e0-> v1 -e1-> ... -e_{N-1}-> endV. Pop a simple cycle whenever a vertex repeats;
        // if onSpan is provided and edges remain after reaching endV, emit the remaining simple span.
        internal static void SplitWalkIntoSimpleLoops(
            List<int> walkV, List<int> walkE, int endV,
            Action<List<int>, List<int>> onLoop,
            Action<List<int>, List<int>> onSpan = null)
        {
            int N = walkE.Count;
            List<int> stackV = new List<int>(), stackE = new List<int>();
            Dictionary<int, int> stackPos = new Dictionary<int, int>();
            for (int i = 0; i <= N; ++i) {
                int v = (i < N) ? walkV[i] : endV;
                if (stackPos.TryGetValue(v, out int k)) {
                    onLoop(stackV.GetRange(k, stackV.Count - k), stackE.GetRange(k, stackE.Count - k));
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
            if (onSpan != null && stackE.Count > 0) {
                stackV.Add(endV);
                onSpan(stackV, stackE);
            }
        }


        // Build an EdgeLoop oriented along the majority of its boundary edges.
        internal static EdgeLoop BuildOrientedLoop(
            DMesh3 mesh, List<int> vertices, List<int> edges,
            Func<int, Index2i> getOrientedEdgeV,
            ref bool sawInconsistentOrientation,
            int[] bowtieVertices = null)
        {
            int N = vertices.Count;
            int nForward = 0;
            for (int j = 0; j < N; ++j) {
                if (getOrientedEdgeV(edges[j]).a == vertices[j])
                    nForward++;
            }
            if (nForward != 0 && nForward != N)
                sawInconsistentOrientation = true;
            if (2 * nForward < N) {
                vertices.Reverse();
                if (N > 1)
                    edges.Reverse(0, N - 1);
            }
            EdgeLoop loop = new EdgeLoop(mesh);
            loop.Vertices = vertices.ToArray();
            loop.Edges = edges.ToArray();
            if (bowtieVertices != null)
                loop.BowtieVertices = bowtieVertices;
            return loop;
        }


        static int[] collect_bowties(List<int> vertices, Dictionary<int, int> bowtie_deg)
        {
            if (bowtie_deg == null)
                return null;
            List<int> bowties = null;
            HashSet<int> seen = null;
            int n = vertices.Count;
            int offset = (n > 1) ? 1 : 0;
            for (int i = 0; i < n; ++i) {
                int v = vertices[(i + offset) % n];
                if (bowtie_deg.TryGetValue(v, out int deg) && deg > 2) {
                    if (bowties == null) {
                        bowties = new List<int>();
                        seen = new HashSet<int>();
                    }
                    if (seen.Add(v))
                        bowties.Add(v);
                }
            }
            return (bowties != null) ? bowties.ToArray() : null;
        }


        // loop edge j connects vertices j and j+1. Orient along the majority of its boundary edges.
        void add_loop(List<int> vertices, List<int> edges, Dictionary<int, int> bowtie_deg)
        {
            int[] bowties = collect_bowties(vertices, bowtie_deg);
            Loops.Add(BuildOrientedLoop(Mesh, vertices, edges, Mesh.GetOrientedBoundaryEdgeV, ref SawInconsistentOrientation, bowties));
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


        // Pick the sharpest left-turn unused boundary edge at bowtie_v in double precision (or sharpest
        // right-turn incoming edge when walking a filtered open trail backwards, forward == false).
        // Avoids wrong turn choices when float casts underflow/overflow at extreme scales; falls back
        // to the first valid unused matching-orientation edge if geometry is degenerate or non-finite.
        int find_left_turn_edge(int incoming_e, int bowtie_v, int[] bdry_edges, int bdry_edges_count, BitArray used_edges, bool forward = true)
        {
            Vector3d n = get_vtx_normal(bowtie_v, incoming_e);
            if (!forward)
                n = -n;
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
                int next_v;
                if (forward) {
                    if (bdry_ev.a != bowtie_v)
                        continue;
                    next_v = bdry_ev.b;
                } else {
                    if (bdry_ev.b != bowtie_v)
                        continue;
                    next_v = bdry_ev.a;
                }

                if (fallback_e == -1)
                    fallback_e = bdry_eid;

                Vector3d bc = SafeEdgeDirection(Mesh.GetVertex(bowtie_v), Mesh.GetVertex(next_v));
                if (TryProjectedTurnScore(ab, bc, n, out double score) && score < best_score) {
                    best_score = score;
                    best_e = bdry_eid;
                }
            }

            return (best_e != -1) ? best_e : fallback_e;
        }


        // Upstream subloop extraction for filtered walks with bowties; returns null if bowties are
        // interleaved so compute_filtered() falls back to compute_filtered_fallback().
        List<EdgeLoop> extract_subloops(List<int> loopV, List<int> loopE, List<int> bowties)
        {
            List<EdgeLoop> subs = new List<EdgeLoop>();

            List<int> dupes = new List<int>();
            foreach (int bv in bowties) {
                if (count_in_list(loopV, bv) > 1)
                    dupes.Add(bv);
            }

            if (dupes.Count == 0) {
                subs.Add(new EdgeLoop(Mesh) {
                    Vertices = loopV.ToArray(), Edges = loopE.ToArray(), BowtieVertices = bowties.ToArray()
                });
                return subs;
            }

            while (dupes.Count > 0) {
                int bi = 0, bv = 0;
                int start_i = -1, end_i = -1;
                int bv_shortest = -1;
                int shortest = int.MaxValue;
                for (; bi < dupes.Count; ++bi) {
                    bv = dupes[bi];
                    if (is_simple_bowtie_loop(loopV, dupes, bv, out start_i, out end_i)) {
                        int len = count_span(loopV, start_i, end_i);
                        if (len < shortest) {
                            bv_shortest = bv;
                            shortest = len;
                        }
                    }
                }
                if (bv_shortest == -1)
                    return null;
                if (bv != bv_shortest) {
                    bv = bv_shortest;
                    is_simple_bowtie_loop(loopV, dupes, bv, out start_i, out end_i);
                }

                Debug.Assert(loopV[start_i] == bv && loopV[end_i] == bv);

                EdgeLoop loop = new EdgeLoop(Mesh);
                loop.Vertices = extract_span(loopV, start_i, end_i, true);
                loop.Edges = EdgeLoop.VertexLoopToEdgeLoop(Mesh, loop.Vertices);
                loop.BowtieVertices = bowties.ToArray();
                subs.Add(loop);

                if (count_in_list(loopV, bv) < 2)
                    dupes.Remove(bv);
            }

            int nLeft = 0;
            for (int i = 0; i < loopV.Count; ++i) {
                if (loopV[i] != -1)
                    nLeft++;
            }
            if (nLeft > 0) {
                EdgeLoop loop = new EdgeLoop(Mesh);
                loop.Vertices = new int[nLeft];
                int vi = 0;
                for (int i = 0; i < loopV.Count; ++i) {
                    if (loopV[i] != -1)
                        loop.Vertices[vi++] = loopV[i];
                }
                loop.Edges = EdgeLoop.VertexLoopToEdgeLoop(Mesh, loop.Vertices);
                loop.BowtieVertices = bowties.ToArray();
                subs.Add(loop);
            }

            return subs;
        }

        // find a part of the walk between two passes of bowtieV that follow each other, without another vertex passed twice
        bool is_simple_bowtie_loop(List<int> loopV, List<int> bowties, int bowtieV, out int start_i, out int end_i)
        {
            int first = find_index(loopV, 0, bowtieV);
            start_i = first;
            end_i = first;
            while (true) {
                int next = find_index(loopV, start_i + 1, bowtieV);
                end_i = (next == -1) ? first : next;        // the last part runs over the end of the list
                if (is_simple_path(loopV, bowties, bowtieV, start_i, end_i))
                    return true;
                if (next == -1)
                    return false;
                start_i = next;
            }
        }

        bool is_simple_path(List<int> loopV, List<int> bowties, int bowtieV, int i1, int i2)
        {
            int N = loopV.Count;
            for (int i = i1; i != i2; i = (i + 1) % N) {
                int vi = loopV[i];
                if (vi == -1)
                    continue;
                if (vi != bowtieV && bowties.Contains(vi))
                    return false;
            }
            return true;
        }

        int[] extract_span(List<int> loop, int i0, int i1, bool bMarkInvalid)
        {
            int num = count_span(loop, i0, i1);
            int[] a = new int[num];
            int ai = 0;
            int N = loop.Count;
            for (int i = i0; i != i1; i = (i + 1) % N) {
                if (loop[i] != -1) {
                    a[ai++] = loop[i];
                    if (bMarkInvalid)
                        loop[i] = -1;
                }
            }
            return a;
        }

        int count_span(List<int> l, int i0, int i1)
        {
            int c = 0;
            int N = l.Count;
            for (int i = i0; i != i1; i = (i + 1) % N) {
                if (l[i] != -1)
                    c++;
            }
            return c;
        }

        int find_index(List<int> loop, int start, int item)
        {
            for (int i = start; i < loop.Count; ++i)
                if (loop[i] == item)
                    return i;
            return -1;
        }

        int count_in_list(List<int> loop, int item)
        {
            int c = 0;
            for (int i = 0; i < loop.Count; ++i)
                if (loop[i] == item)
                    c++;
            return c;
        }

    }

}
