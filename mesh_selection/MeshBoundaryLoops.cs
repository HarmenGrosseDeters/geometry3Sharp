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
	/// Can also extract EdgeSpans for open (unclosed) boundary chains, which come mainly from EdgeFilterF but
	/// can also happen on meshes with bad bowties. By default (SpanBehavior = Compute,
	/// FailureBehavior = ConvertToOpenSpan) they are collected in Spans and SawOpenSpans is set; no exception
	/// is thrown unless a ThrowException behavior is selected. The mesh is not modified.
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
<<<<<<< HEAD
                walkV.Clear(); walkE.Clear();
                Index2i ev = Mesh.GetOrientedBoundaryEdgeV(eStart);
                int startV = ev.a, curV = ev.b, curE = eStart;
                used_edge[eStart] = true;
                walkV.Add(startV); walkE.Add(eStart);

                bool stuck = false;
                while (curV != startV) {
                    int nbe = Mesh.VtxBoundaryEdges(curV, ref all_e[0], ref all_e[1]);
                    if (nbe > 2) {
                        if (nbe > all_e.Length)
                            all_e = new int[2 * nbe];
                        nbe = Mesh.VtxAllBoundaryEdges(curV, all_e);
                    }
                    int eNext = (nbe > 2) ? find_left_turn_edge(curE, curV, all_e, nbe, used_edge) : -1;
                    if (eNext == -1) {
                        // single continuation, or no properly oriented one: prefer oriented, else take any
                        int anyE = -1;
                        for (int k = 0; k < nbe && eNext == -1; ++k) {
                            int e = all_e[k];
                            if (used_edge[e])
                                continue;
                            if (Mesh.GetOrientedBoundaryEdgeV(e).a == curV)
                                eNext = e;
                            else if (anyE == -1)
                                anyE = e;
                        }
                        if (eNext == -1)
                            eNext = anyE;
                    }
                    if (eNext == -1) {      // cannot happen for valid meshes (even boundary valence)
                        stuck = true;
                        break;
                    }
                    used_edge[eNext] = true;
                    walkV.Add(curV); walkE.Add(eNext);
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
                    continue;
=======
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
>>>>>>> origin/master
                }
                split_into_simple_loops(walkV, walkE);
            }
            return true;
        }


<<<<<<< HEAD
        // walk is v0 -e0-> v1 -e1-> ... -> v0. Cut out a loop whenever a vertex repeats.
        void split_into_simple_loops(List<int> walkV, List<int> walkE)
=======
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

            if (comp_opens.Count > 0 && SpanBehavior == SpanBehaviors.ThrowException)
                throw new MeshBoundaryLoopsException("MeshBoundaryLoops.Compute: found open span at vertex " + comp_opens[0]) { UnclosedLoop = true };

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
>>>>>>> origin/master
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
                List<int> rev = new List<int>(N);
                for (int j = 0; j < N; ++j)
                    rev.Add(Mesh.FindEdge(vertices[j], vertices[(j + 1) % N]));
                edges = rev;
            }
            EdgeLoop loop = new EdgeLoop(Mesh);
            loop.Vertices = vertices.ToArray();
            loop.Edges = edges.ToArray();
            Loops.Add(loop);
        }


        // original algorithm, used with EdgeFilterF (filtered boundaries can have open spans)
        bool compute_filtered()
        {
			// This algorithm assumes that triangles are oriented consistently, 
			// so closed boundary-loop can be followed by walking edges in-order

			Loops = new List<EdgeLoop>();
            Spans = new List<EdgeSpan>();

            // early-out if we don't actually have boundaries
            if (Mesh.CachedIsClosed)
                return true;

            int NE = Mesh.MaxEdgeID;

            // Temporary memory used to indicate when we have "used" an edge.
            BitArray used_edge = new BitArray(NE);
            used_edge.SetAll(false);

            // current loop is stored here, cleared after each loop extracted
            List<int> loop_edges = new List<int>();     // [RMS] not sure we need this...
            List<int> loop_verts = new List<int>();
            List<int> bowties = new List<int>();

            // Temp buffer for reading back all boundary edges of a vertex.
            // probably always small but in pathological cases it could be large...
            int[] all_e = new int[16];

            // [TODO] might make sense to precompute some things here, like num_be for each bdry vtx?

            // process all edges of mesh
            for ( int eid = 0; eid < NE; ++eid ) {
                if (!Mesh.IsEdge(eid))
                    continue;
                if ( used_edge[eid] == true )
                    continue;
                if (Mesh.IsBoundaryEdge(eid) == false)
                    continue;

				if (EdgeFilterF != null && EdgeFilterF(eid) == false) {
					used_edge[eid] = true;
					continue;
				}

                // ok this is start of a boundary chain
                int eStart = eid;
                used_edge[eStart] = true;
                loop_edges.Add(eStart);

                int eCur = eid;

                // follow the chain in order of oriented edges
                bool bClosed = false;
                bool bIsOpenSpan = false;
                while ( ! bClosed ) {
                    Index2i ev = Mesh.GetOrientedBoundaryEdgeV(eCur);
                    int cure_a = ev.a, cure_b = ev.b;
                    if (bIsOpenSpan) {
                        cure_a = ev.b; cure_b = ev.a;
                    } else {
                        loop_verts.Add(cure_a);
                    }

                    int e0 = -1, e1 = -1;
                    int bdry_nbrs = Mesh.VtxBoundaryEdges(cure_b, ref e0, ref e1);

					// have to filter this list, if we are filtering. this is ugly.
					if (EdgeFilterF != null) {
						if ( bdry_nbrs > 2 ) {
							if (bdry_nbrs >= all_e.Length)
								all_e = new int[bdry_nbrs];	
							// we may repreat this below...irritating...
							int num_be = Mesh.VtxAllBoundaryEdges(cure_b, all_e);
							bdry_nbrs = BufferUtil.FilterInPlace(all_e, EdgeFilterF, num_be);
							if (bdry_nbrs == 2) {
								e0 = all_e[0]; e1 = all_e[1];	// e0/e1 above may be filtered-out edges
							}
						} else {
							if (EdgeFilterF(e0) == false) bdry_nbrs--;
							if (EdgeFilterF(e1) == false) bdry_nbrs--;
						}
					}


                    if (bdry_nbrs < 2) {   // hit an 'endpoint' vertex (should only happen when Filter is on...)
                        if ( SpanBehavior == SpanBehaviors.ThrowException )
                            throw new MeshBoundaryLoopsException("MeshBoundaryLoops.Compute: found open span at vertex " + cure_b) { UnclosedLoop = true };
                        if (bIsOpenSpan) {
                            bClosed = true;
                            continue;
                        } else {
                            bIsOpenSpan = true;    // begin open span
                            eCur = loop_edges[0];  // restart at other end of loop
                            loop_edges.Reverse();  // do this so we can push to front
                            continue;
                        }
                    }

                    int eNext = -1;

                    if (bdry_nbrs > 2) {
						// found "bowtie" vertex...things just got complicated!

						if (cure_b == loop_verts[0]) {
							// The "end" of the current edge is the same as the start vertex.
							// This means we can close the loop here. Might as well!
							eNext = -2;   // sentinel value used below

						} else {
							// try to find an unused outgoing edge that is oriented properly.
							// This could create sub-loops, we will handle those later
							if (bdry_nbrs >= all_e.Length)
								all_e = new int[2*bdry_nbrs];
							int num_be = Mesh.VtxAllBoundaryEdges(cure_b, all_e);

                            if (EdgeFilterF != null) {
								num_be = BufferUtil.FilterInPlace(all_e, EdgeFilterF, num_be);
							}
                            Debug.Assert(num_be == bdry_nbrs);

							// Try to pick the best "turn left" vertex.
							eNext = find_left_turn_edge(eCur, cure_b, all_e, num_be, used_edge);
                            if ( eNext == -1 ) {
                                if ( FailureBehavior == FailureBehaviors.ThrowException || SpanBehavior == SpanBehaviors.ThrowException)
                                    throw new MeshBoundaryLoopsException("MeshBoundaryLoops.Compute: cannot find valid outgoing edge at bowtie vertex " + cure_b) { BowtieFailure = true };
                                
                                // ok, we are stuck. all we can do now is terminate this loop and keep it as a span
                                if (bIsOpenSpan) {
                                    bClosed = true;
                                } else {
                                    bIsOpenSpan = true;
                                    bClosed = true;
                                }
                                continue;
                            }
                        }

                        if ( bowties.Contains(cure_b) == false )
                            bowties.Add(cure_b);

                    } else {
                        // walk forward to next available edge
                        Debug.Assert(e0 == eCur || e1 == eCur);
                        eNext = (e0 == eCur) ? e1 : e0;
                    }

                    if (eNext == -2) {
                        // found a bowtie vert that is the same as start-of-loop, so we
                        // are just closing it off explicitly
                        bClosed = true;
                    } else if (eNext == eStart) {
                        // found edge at start of loop, so loop is done.
                        bClosed = true;
                    } else if ( used_edge[eNext] != false ) {
                        // disaster case - the next edge is already used, but it is not the start of our loop
                        // All we can do is convert to open span and terminate
                        if (FailureBehavior == FailureBehaviors.ThrowException || SpanBehavior == SpanBehaviors.ThrowException)
                            throw new MeshBoundaryLoopsException("MeshBoundaryLoops.Compute: encountered repeated edge " + eNext) { RepeatedEdge = true };
                        bIsOpenSpan = true;
                        bClosed = true;

                    } else {
                        // push onto accumulated list
                        Debug.Assert( used_edge[eNext] == false );
                        loop_edges.Add(eNext);
                        used_edge[eNext] = true;
                        eCur = eNext;
                    }
                }

                if (bIsOpenSpan) {
                    SawOpenSpans = true;
                    if (SpanBehavior == SpanBehaviors.Compute) {
                        loop_edges.Reverse();  // orient properly
                        EdgeSpan span = EdgeSpan.FromEdges(Mesh, loop_edges);
                        Spans.Add(span);
                    }
                } else if (bowties.Count > 0) {
                    // if we saw a bowtie vertex, we might need to break up this loop,
                    // so call extract_subloops
                    Subloops subloops = extract_subloops(loop_verts, loop_edges, bowties);
                    foreach ( var loop in subloops.Loops )
                        Loops.Add(loop);
                    if ( subloops.Spans.Count > 0 ) {
                        FellBackToSpansOnFailure = true;
                        foreach (var span in subloops.Spans)
                            Spans.Add(span);
                    }
                } else {
                    // clean simple loop, convert to EdgeLoop instance
                    EdgeLoop loop = new EdgeLoop(Mesh);
                    loop.Vertices = loop_verts.ToArray();
                    loop.Edges = loop_edges.ToArray();
                    Loops.Add(loop);
                }

                // reset these lists
                loop_edges.Clear();
                loop_verts.Clear();
                bowties.Clear();
            }

            return true;
        }




        // [TODO] cache this in a dictionary? we will not need very many, but we will
        //   need each multiple times!
        Vector3d get_vtx_normal(int vid)
        {
            Vector3d n = Vector3d.Zero;
            foreach (int ti in Mesh.VtxTrianglesItr(vid))
                n += Mesh.GetTriNormal(ti);
            n.Normalize();
            return n;
        }



        // ok, bdry_edges[0...bdry_edges_count] contains the boundary edges coming out of bowtie_v.
        // We want to pick the best one to continue the loop that came in to bowtie_v on incoming_e.
        // If the loops are all sane, then we will get the smallest loops by "turning left" at bowtie_v.
        // So, we compute the tangent plane at bowtie_v, and then the signed angle for each
        // viable edge in this plane. 
        //
        // [TODO] handle degenerate edges. what do we do then? Currently will only chose
        //  degenerate edge if there are no other options (I think...)
        int find_left_turn_edge(int incoming_e, int bowtie_v, int[] bdry_edges, int bdry_edges_count, BitArray used_edges  )
        {
            // compute normal and edge [a,bowtie]
            Vector3d n = get_vtx_normal(bowtie_v);
            int other_v = Mesh.edge_other_v(incoming_e, bowtie_v);
            Vector3d ab = Mesh.GetVertex(bowtie_v) - Mesh.GetVertex(other_v);
 
            // our winner
            int best_e = -1;
            double best_angle = double.MaxValue;

            for (int i = 0; i < bdry_edges_count; ++i) {
                int bdry_eid = bdry_edges[i];
                if ( used_edges[bdry_eid] == true )
                    continue;       // this edge is already used
                Index2i bdry_ev = Mesh.GetOrientedBoundaryEdgeV(bdry_eid);
                if (bdry_ev.a != bowtie_v)
                    continue;       // have to be able to chain to end of current edge, orientation-wise

                // compute projected angle
                Vector3d bc = Mesh.GetVertex(bdry_ev.b) - Mesh.GetVertex(bowtie_v);
                float fAngleS = MathUtil.PlaneAngleSignedD((Vector3f)ab, (Vector3f)bc, (Vector3f)n);

                // turn left!
                if ( best_angle == double.MaxValue || fAngleS < best_angle ) {
                    best_angle = fAngleS;
                    best_e = bdry_eid;
                }
            }

            // [RMS] w/ bowtie vertices and open spans, this does happen
            //Debug.Assert(best_e != -1);

            return best_e;
        }



        struct Subloops
        {
            public List<EdgeLoop> Loops;
            public List<EdgeSpan> Spans;
        }


        // This is called when loopV contains one or more "bowtie" vertices.
        // These vertices *might* be duplicated in loopV (but not necessarily)
        // If they are, we have to break loopV into subloops that don't contain duplicates.
        //
        // The list bowties contains all the possible duplicates 
        // (all v in bowties occur in loopV at least once)
        //
        // Currently loopE is not used, and the returned EdgeLoop objects do not have their Edges
        // arrays initialized. Perhaps to improve in future.
        //
        // An unhandled case to think about is where we have a sequence [..A..B..A..B..] where
        // A and B are bowties. In this case there are no A->A or B->B subloops. What should
        // we do here??
        Subloops extract_subloops(List<int> loopV, List<int> loopE, List<int> bowties )
        {
            Subloops subs = new Subloops();
            subs.Loops = new List<EdgeLoop>(); subs.Spans = new List<EdgeSpan>();

            // figure out which bowties we saw are actually duplicated in loopV
            List<int> dupes = new List<int>();
            foreach ( int bv in bowties ) {
                if (count_in_list(loopV, bv) > 1)
                    dupes.Add(bv);
            }

            // we might not actually have any duplicates, if we got luck. Early out in that case
            if ( dupes.Count == 0 ) {
                subs.Loops.Add(new EdgeLoop(Mesh) {
                    Vertices = loopV.ToArray(), Edges = loopE.ToArray(), BowtieVertices = bowties.ToArray()
                });
                return subs;
            }

            // This loop extracts subloops until we have dealt with all the
            // duplicate vertices in loopV
            while ( dupes.Count > 0 ) {

                // Find shortest "simple" loop, ie a loop from a bowtie to itself that
                // does not contain any other bowties. This is an independent loop.
                // We're doing a lot of extra work here if we only have one element in dupes...
                int bi = 0, bv = 0;
                int start_i = -1, end_i = -1;
                int bv_shortest = -1; int shortest = int.MaxValue;
                for ( ; bi < dupes.Count; ++bi ) {
                    bv = dupes[bi];
                    if (is_simple_bowtie_loop(loopV, dupes, bv, out start_i, out end_i)) {
                        int len = count_span(loopV, start_i, end_i);
                        if (len < shortest) {
                            bv_shortest = bv;
                            shortest = len;
                        }
                    }
                }

                // failed to find a simple loop. Not sure what to do in this situation. 
                // If we don't want to throw, all we can do is convert the remaining 
                // loop to a span and return. 
                // (Or should we keep it as a loop and set flag??)
                if (bv_shortest == -1) {
                    if (FailureBehavior == FailureBehaviors.ThrowException) {
                        FailureBowties = dupes;
                        throw new MeshBoundaryLoopsException("MeshBoundaryLoops.Compute: Cannot find a valid simple loop");
                    }
                    EdgeSpan span = new EdgeSpan(Mesh);
                    List<int> verts = new List<int>();
                    for (int i = 0; i < loopV.Count; ++i) {
                        if (loopV[i] != -1)
                            verts.Add(loopV[i]);
                    }
                    span.Vertices = verts.ToArray();
                    span.Edges = EdgeSpan.VerticesToEdges(Mesh, span.Vertices);
                    span.BowtieVertices = bowties.ToArray();
                    subs.Spans.Add(span);
                    return subs;
                }

                if (bv != bv_shortest) {
                    bv = bv_shortest;
                    // running again just to get start_i and end_i...
                    is_simple_bowtie_loop(loopV, dupes, bv, out start_i, out end_i);
                }

                Debug.Assert(loopV[start_i] == bv && loopV[end_i] == bv );

                EdgeLoop loop = new EdgeLoop(Mesh);
                loop.Vertices = extract_span(loopV, start_i, end_i, true);
                loop.Edges = EdgeLoop.VertexLoopToEdgeLoop(Mesh, loop.Vertices);
                loop.BowtieVertices = bowties.ToArray();
                subs.Loops.Add(loop);

                // If there are no more duplicates of this bowtie, we can treat
                // it like a regular vertex now
                if (count_in_list(loopV, bv) < 2)
                    dupes.Remove(bv);
            }

            // Should have one loop left that contains duplicates. 
            // Extract this as a separate loop
            int nLeft = 0;
            for ( int i = 0; i < loopV.Count; ++i ) {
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
                subs.Loops.Add(loop);
            }

            return subs;
        }



        /*
         * In all the functions below, the list loopV is assumed to possibly
         * contain "removed" vertices indicated by -1. These are ignored.
         */

    
        // Check if the loop from bowtieV to bowtieV inside loopV contains any other bowtie verts.
        // Also returns start and end indices in loopV of "clean" loop
        // Note that start may be < end, if the "clean" loop wraps around the end
        bool is_simple_bowtie_loop(List<int> loopV, List<int> bowties, int bowtieV, out int start_i, out int end_i)
        {
            // find two indices of bowtie vert
            start_i = find_index(loopV, 0, bowtieV);
            end_i = find_index(loopV, start_i + 1, bowtieV);

            if (is_simple_path(loopV, bowties, bowtieV, start_i, end_i)) {
                return true;

            } else if (is_simple_path(loopV, bowties, bowtieV, end_i, start_i)) {
                int tmp = start_i; start_i = end_i; end_i = tmp;
                return true;

            } else 
                return false;       // not a simple bowtie loop!
        }
        

        // check if forward path from loopV[i1] to loopV[i2] contains any bowtie verts other than bowtieV
        bool is_simple_path(List<int> loopV, List<int> bowties, int bowtieV, int i1, int i2)
        {
            int N = loopV.Count;
            for ( int i = i1; i != i2; i = (i+1)%N ) {
                int vi = loopV[i];
                if (vi == -1)
                    continue;       // skip removed vertices
                if (vi != bowtieV && bowties.Contains(vi))
                    return false;
            }
            return true;
        }


        // Read out the span from loop[i0] to loop [i1-1] into an array.
        // If bMarkInvalid, then these values are set to -1 in loop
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

        // count number of valid vertices in l between loop[i0] and loop[i1-1]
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

        // find the index of item in loop, starting at start index
        int find_index(List<int> loop, int start, int item)
        {
            for (int i = start; i < loop.Count; ++i)
                if (loop[i] == item)
                    return i;
            return -1;
        }
        
        // count number of times item appears in loop
        int count_in_list(List<int> loop, int item) {
            int c = 0;
            for (int i = 0; i < loop.Count; ++i)
                if (loop[i] == item)
                    c++;
            return c;
        }            

    }




}
