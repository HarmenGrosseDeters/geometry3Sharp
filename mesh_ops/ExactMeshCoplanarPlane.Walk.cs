using System;
using System.Collections.Generic;
using System.Numerics;

// Coplanar plane: the walk results and the region index
namespace g3
{
    /// <summary>One vertex of E lying on the walked set, with its incidence counts (N-S1).</summary>
    internal readonly struct CoplanarWalkVertexEvent
    {
        public readonly int Vertex;
        /// <summary>all triangles of E incident to Vertex</summary>
        public readonly int Degree;
        /// <summary>proxied triangles of E incident to Vertex (== Degree without an IsProxied predicate)</summary>
        public readonly int DegreeProxied;
        /// <summary>distinct visited triangles incident to Vertex</summary>
        public readonly int Visited;
        /// <summary>distinct visited proxied triangles incident to Vertex</summary>
        public readonly int VisitedProxied;

        public CoplanarWalkVertexEvent(int vertex, int degree, int degreeProxied, int visited, int visitedProxied)
        {
            Vertex = vertex;
            Degree = degree;
            DegreeProxied = degreeProxied;
            Visited = visited;
            VisitedProxied = visitedProxied;
        }
    }

    internal sealed class CoplanarWalkResult
    {
        /// <summary>triangles T of E with T ∩ S != ∅ that are not a corner-only touch, ascending triangle index</summary>
        public IReadOnlyList<int> Visited { get; }
        /// <summary>vertices of E on S, ascending point id</summary>
        public IReadOnlyList<CoplanarWalkVertexEvent> VertexEvents { get; }

        internal CoplanarWalkResult(IReadOnlyList<int> visited, IReadOnlyList<CoplanarWalkVertexEvent> events)
        {
            Visited = visited;
            VertexEvents = events;
        }
    }

    /// <summary>
    /// Reusable per-caller / per-worker scratch buffers for <see cref="CoplanarRegionIndex.WalkSegmentInto"/>.
    /// Uses generation-stamped flat arrays indexed by local triangle/edge/vertex id (zero per-walk allocations,
    /// zero shared static state; each thread or sequential caller owns its own instance).
    /// </summary>
    internal sealed class CoplanarWalkScratch
    {
        // Internal (rather than private) so tests can exercise Stamp wraparound; production callers treat the stamp
        // arrays as opaque, read walk results from VisitedList / Events, and own one instance per thread.
        internal int[] TriStamp = new int[0];
        internal int[] EdgeStamp = new int[0];
        internal int[] VertStamp = new int[0];
        internal int[] VertSeen = new int[0];
        internal int[] VertSeenProxied = new int[0];
        internal int Stamp;

        internal readonly List<int> VisitedLocal = new List<int>();
        internal readonly List<int> VisitedList = new List<int>();
        internal readonly List<int> TriStack = new List<int>();
        internal readonly List<int> VertexLocal = new List<int>();
        internal readonly List<int> VertexList = new List<int>();
        internal readonly List<int> VertexStack = new List<int>();
        internal readonly List<int> Cands = new List<int>();
        internal readonly List<CoplanarWalkVertexEvent> Events = new List<CoplanarWalkVertexEvent>();

        internal int BeginWalk(int nTris, int nEdges, int nVerts)
        {
            VisitedLocal.Clear();
            VisitedList.Clear();
            TriStack.Clear();
            VertexLocal.Clear();
            VertexList.Clear();
            VertexStack.Clear();
            Cands.Clear();
            Events.Clear();

            if (TriStamp.Length < nTris) TriStamp = new int[grow(TriStamp.Length, nTris)];
            if (EdgeStamp.Length < nEdges) EdgeStamp = new int[grow(EdgeStamp.Length, nEdges)];
            if (VertStamp.Length < nVerts) {
                int cap = grow(VertStamp.Length, nVerts);
                VertStamp = new int[cap];
                VertSeen = new int[cap];
                VertSeenProxied = new int[cap];
            }
            if (Stamp == int.MaxValue) {
                Array.Clear(TriStamp, 0, TriStamp.Length);
                Array.Clear(EdgeStamp, 0, EdgeStamp.Length);
                Array.Clear(VertStamp, 0, VertStamp.Length);
                Stamp = 0;
            }
            return ++Stamp;
        }

        static int grow(int cur, int need)
        {
            int cap = cur < 16 ? 16 : cur;
            while (cap < need) {
                if (cap > (int.MaxValue >> 1))
                    return need;
                cap <<= 1;
            }
            return cap;
        }
    }

    /// <summary>
    /// Closed-set walks of a segment, a point or a line through one certified (m, Pi) (spec: COPLANAR_REGION_CLIPPING.md 10.4,
    /// "Commit 2a addendum"): trapezoidal-map location of the endpoints, boundary-tree seeds, triangle steps across 2-triangle
    /// edges (each edge classified at most once per walk) and O(log deg(v)) vertex steps through the sorted angular fans.
    /// Read-only after construction: concurrent walks are safe when each thread uses its own <see cref="CoplanarWalkScratch"/>
    /// instance (the convenience overloads allocate one per call). Uses only CanonicalOrient and LexCompare (no new predicate,
    /// no error bound).
    /// </summary>
    internal sealed class CoplanarRegionIndex
    {
        struct EdgeHit
        {
            public bool POn;
            public bool QOn;
            public bool Open;
            public bool Overlap;
        }

        readonly ExactMeshArrangement arr;
        readonly CoplanarEmbeddingResult emb;
        readonly CoplanarPlaneRef pr;
        readonly CoplanarTrapMap map;
        readonly CoplanarBoundaryTree bd;
        readonly Dictionary<int, int> globalTriToLocal;
        readonly Dictionary<int, int> globalVertToLocal;
        readonly int[] localTriGlobal;
        readonly Index3i[] localTriEdges;
        readonly Index3i[] localTriVerts;
        readonly bool[] localTriProxied;
        readonly int[] edgeAboveLocal;
        readonly int[] edgeBelowLocal;
        readonly int[] edgePLocal;
        readonly int[] edgeQLocal;
        readonly int[] localVertGlobal;
        readonly int[] localVertDeg;
        readonly int[] localVertDegProxied;

        public CoplanarEmbeddingResult Embedding { get { return emb; } }
        public CoplanarBoundaryTree BoundaryTree { get { return bd; } }
        public CoplanarTrapMap TrapMap { get { return map; } }

        CoplanarRegionIndex(
            ExactMeshArrangement arr, CoplanarEmbeddingResult emb, CoplanarTrapMap map, bool[] isProxied)
        {
            this.arr = arr;
            this.emb = emb;
            this.map = map;
            pr = emb.PlaneRef;
            bd = CoplanarBoundaryTree.Build(arr, emb);

            IReadOnlyList<CoplanarEdge> edges = emb.Edges;
            int nE = edges.Count;
            globalTriToLocal = new Dictionary<int, int>(nE);
            globalVertToLocal = new Dictionary<int, int>(nE);
            var triGlobals = new List<int>(nE);
            var triEdgeList = new List<Index3i>(nE);
            var vertGlobals = new List<int>(nE);

            edgeAboveLocal = new int[nE];
            edgeBelowLocal = new int[nE];
            edgePLocal = new int[nE];
            edgeQLocal = new int[nE];

            int get_or_add_tri(int ti)
            {
                int lt;
                if (globalTriToLocal.TryGetValue(ti, out lt) == false) {
                    lt = triGlobals.Count;
                    globalTriToLocal[ti] = lt;
                    triGlobals.Add(ti);
                    triEdgeList.Add(new Index3i(-1, -1, -1));
                }
                return lt;
            }
            int get_or_add_vert(int v)
            {
                int lv;
                if (globalVertToLocal.TryGetValue(v, out lv) == false) {
                    lv = vertGlobals.Count;
                    globalVertToLocal[v] = lv;
                    vertGlobals.Add(v);
                }
                return lv;
            }
            void attach_edge(int lt, int edgeIdx)
            {
                Index3i cur = triEdgeList[lt];
                if (cur.a < 0) triEdgeList[lt] = new Index3i(edgeIdx, -1, -1);
                else if (cur.b < 0) triEdgeList[lt] = new Index3i(cur.a, edgeIdx, -1);
                else triEdgeList[lt] = new Index3i(cur.a, cur.b, edgeIdx);
            }

            for (int e = 0; e < nE; ++e) {
                CoplanarEdge ce = edges[e];
                edgePLocal[e] = get_or_add_vert(ce.P);
                edgeQLocal[e] = get_or_add_vert(ce.Q);
                if (ce.AboveTri >= 0) {
                    int lt = get_or_add_tri(ce.AboveTri);
                    edgeAboveLocal[e] = lt;
                    attach_edge(lt, e);
                } else {
                    edgeAboveLocal[e] = -1;
                }
                if (ce.BelowTri >= 0) {
                    int lt = get_or_add_tri(ce.BelowTri);
                    edgeBelowLocal[e] = lt;
                    attach_edge(lt, e);
                } else {
                    edgeBelowLocal[e] = -1;
                }
            }

            int nT = triGlobals.Count;
            localTriGlobal = triGlobals.ToArray();
            localTriEdges = triEdgeList.ToArray();
            localTriVerts = new Index3i[nT];
            localTriProxied = new bool[nT];
            for (int lt = 0; lt < nT; ++lt) {
                int ti = localTriGlobal[lt];
                Index3i c = arr.Triangles[ti].Corners;
                localTriVerts[lt] = new Index3i(globalVertToLocal[c.a], globalVertToLocal[c.b], globalVertToLocal[c.c]);
                localTriProxied[lt] = isProxied == null || isProxied[ti];
            }

            int nV = vertGlobals.Count;
            localVertGlobal = vertGlobals.ToArray();
            localVertDeg = new int[nV];
            localVertDegProxied = new int[nV];
            for (int lv = 0; lv < nV; ++lv) {
                int v = localVertGlobal[lv];
                IReadOnlyList<VertexWedge> fan = emb.VertexFan(v);
                int deg = fan.Count;
                localVertDeg[lv] = deg;
                if (isProxied == null) {
                    localVertDegProxied[lv] = deg;
                } else {
                    int dp = 0;
                    for (int i = 0; i < deg; ++i)
                        if (isProxied[fan[i].TriIndex])
                            dp++;
                    localVertDegProxied[lv] = dp;
                }
            }
        }

        /// <summary>
        /// Builds the index for a certified embedding. Returns null if the trapezoidal map exceeds its depth cap in every seed attempt
        /// (the caller then treats (m, Pi) as not certified, 10.4). isProxied (may be null = all; else indexed by triangle index)
        /// selects the triangles that count in DegreeProxied / VisitedProxied.
        /// </summary>
        public static CoplanarRegionIndex TryBuild(
            ExactMeshArrangement arr,
            CoplanarEmbeddingResult emb,
            bool[] isProxied = null,
            int depthCap = -1,
            int maxAttempts = CoplanarTrapMap.DefaultMaxSeedAttempts)
        {
            if (arr == null)
                throw new ArgumentNullException(nameof(arr));
            if (emb == null)
                throw new ArgumentNullException(nameof(emb));
            if (emb.IsEmbedded == false)
                throw new ArgumentException("CoplanarRegionIndex requires a certified embedded CoplanarEmbeddingResult.", nameof(emb));
            CoplanarTrapMap map = CoplanarTrapMap.Build(arr, emb, depthCap, maxAttempts);
            if (map.BuildSucceeded == false)
                return null;
            return new CoplanarRegionIndex(arr, emb, map, isProxied);
        }

        /// <summary>Walk of the closed segment [a, b] (a == b by position: the point a). queryBox must contain S ∩ E.</summary>
        public CoplanarWalkResult WalkSegment(int a, int b, in AxisAlignedBox3d queryBox)
        {
            var scratch = new CoplanarWalkScratch();
            walk(false, a, b, in queryBox, scratch, true);
            return new CoplanarWalkResult(scratch.VisitedList, scratch.Events);
        }

        /// <summary>
        /// Walk of the closed segment [a, b] into caller-owned <paramref name="scratch"/> (results in
        /// <c>scratch.VisitedList</c> and, when <paramref name="needVertexEvents"/> is true, <c>scratch.Events</c>).
        /// Safe for concurrent calls when each thread supplies its own <see cref="CoplanarWalkScratch"/> instance.
        /// </summary>
        public void WalkSegmentInto(int a, int b, in AxisAlignedBox3d queryBox, CoplanarWalkScratch scratch, bool needVertexEvents)
        {
            walk(false, a, b, in queryBox, scratch, needVertexEvents);
        }

        /// <summary>Walk of the whole line through a != b. queryBox must contain L ∩ E.</summary>
        public CoplanarWalkResult WalkLine(int a, int b, in AxisAlignedBox3d queryBox)
        {
            if (pr.LexCompare(arr, a, b) == 0)
                throw new ArgumentException("A line needs two distinct points.", nameof(b));
            var scratch = new CoplanarWalkScratch();
            walk(true, a, b, in queryBox, scratch, true);
            return new CoplanarWalkResult(scratch.VisitedList, scratch.Events);
        }

        int co(int p, int q, int r)
        {
            return pr.CanonicalOrient(arr, p, q, r);
        }

        // Precondition: p <_lex q (CoplanarEdge invariant) and sLo <_lex sHi.
        EdgeHit classify(bool line, int sLo, int sHi, int p, int q)
        {
            var h = new EdgeHit();
            if (line) {
                int l1 = co(sLo, sHi, p), l2 = co(sLo, sHi, q);
                if (l1 == 0 && l2 == 0) {
                    h.Overlap = true;
                    h.POn = true;
                    h.QOn = true;
                } else if (l1 == 0)
                    h.POn = true;
                else if (l2 == 0)
                    h.QOn = true;
                else if (l1 != l2)
                    h.Open = true;
                return h;
            }
            int o1 = co(sLo, sHi, p), o2 = co(sLo, sHi, q);
            if (o1 == 0 && o2 == 0) {
                int lo = pr.LexCompare(arr, sLo, p) >= 0 ? sLo : p;
                int hi = pr.LexCompare(arr, sHi, q) <= 0 ? sHi : q;
                int c = pr.LexCompare(arr, lo, hi);
                if (c > 0)
                    return h;
                h.POn = pr.LexCompare(arr, sLo, p) <= 0;
                h.QOn = pr.LexCompare(arr, q, sHi) <= 0;
                if (c < 0)
                    h.Overlap = true;
                return h;
            }
            if ((o1 > 0 && o2 > 0) || (o1 < 0 && o2 < 0))
                return h;
            int o3 = co(p, q, sLo), o4 = co(p, q, sHi);
            if ((o3 > 0 && o4 > 0) || (o3 < 0 && o4 < 0))
                return h;
            if (o1 == 0)
                h.POn = true;
            else if (o2 == 0)
                h.QOn = true;
            else
                h.Open = true;
            return h;
        }

        int ray_half(int v, int p)
        {
            int dv = arr.compare_along(in pr.DirV, p, v);
            if (dv > 0) return 0;
            if (dv < 0) return 1;
            return arr.compare_along(in pr.DirU, p, v) > 0 ? 0 : 1;
        }

        // kind 0: the ray from v to point ta; kind 1: the direction ta -> tb of a line through v; kind 2: tb -> ta
        int cmp_start(int v, int start, int kind, int ta, int tb)
        {
            if (kind == 0)
                return ExactMeshCoplanarPlane.CompareRayAngle(arr, in pr, v, start, ta);
            int hs = ray_half(v, start);
            int ht = kind == 1 ? ray_half(ta, tb) : ray_half(tb, ta);
            if (hs != ht)
                return hs < ht ? -1 : 1;
            int o = co(ta, tb, start);
            if (kind == 1)
                return o < 0 ? -1 : (o > 0 ? 1 : 0);
            return o > 0 ? -1 : (o < 0 ? 1 : 0);
        }

        // sign of the cross product (start - v) x target
        int orient_to_target(int v, int start, int kind, int ta, int tb)
        {
            if (kind == 0)
                return co(v, start, ta);
            int o = co(ta, tb, start);
            return kind == 1 ? -o : o;
        }

        VertexRayHit locate_ray(int v, int kind, int ta, int tb)
        {
            IReadOnlyList<VertexWedge> fan = emb.VertexFan(v);
            int k = fan.Count;
            int lo = 0, hi = k;
            while (lo < hi) {
                int mid = lo + ((hi - lo) >> 1);
                if (cmp_start(v, fan[mid].StartVertex, kind, ta, tb) <= 0)
                    lo = mid + 1;
                else
                    hi = mid;
            }
            int idx = lo - 1;
            if (idx < 0)
                idx = k - 1;
            VertexWedge w = fan[idx];
            if (cmp_start(v, w.StartVertex, kind, ta, tb) == 0) {
                VertexWedge prev = fan[(idx + k - 1) % k];
                int triRight = (prev.EndVertex == w.StartVertex) ? prev.TriIndex : -1;
                return new VertexRayHit(RayHitKind.Edge, w.TriIndex, triRight, w.StartVertex);
            }
            if (cmp_start(v, w.EndVertex, kind, ta, tb) == 0) {
                VertexWedge next = fan[(idx + 1) % k];
                int triLeft = (next.StartVertex == w.EndVertex) ? next.TriIndex : -1;
                return new VertexRayHit(RayHitKind.Edge, triLeft, w.TriIndex, w.EndVertex);
            }
            if (orient_to_target(v, w.StartVertex, kind, ta, tb) > 0 && orient_to_target(v, w.EndVertex, kind, ta, tb) < 0)
                return new VertexRayHit(RayHitKind.Interior, w.TriIndex, -1, -1);
            return new VertexRayHit(RayHitKind.Outside, -1, -1, -1);
        }

        void walk_point(int a, CoplanarWalkScratch scratch, bool needVertexEvents)
        {
            TrapLocation loc = map.Locate(arr, a);
            List<int> visitedList = scratch.VisitedList;
            if (loc.Kind == TrapLocationKind.Interior) {
                visitedList.Add(loc.Triangle);
            } else if (loc.Kind == TrapLocationKind.Edge) {
                if (loc.TriA >= 0) visitedList.Add(loc.TriA);
                if (loc.TriB >= 0) visitedList.Add(loc.TriB);
                if (visitedList.Count > 1) visitedList.Sort();
            } else if (loc.Kind == TrapLocationKind.Vertex && needVertexEvents) {
                int v = loc.VertexId;
                int lv = globalVertToLocal[v];
                scratch.Events.Add(new CoplanarWalkVertexEvent(v, localVertDeg[lv], localVertDegProxied[lv], 0, 0));
            }
        }

        void walk(bool line, int a, int b, in AxisAlignedBox3d queryBox, CoplanarWalkScratch scratch, bool needVertexEvents)
        {
            int st = scratch.BeginWalk(localTriGlobal.Length, edgeAboveLocal.Length, localVertGlobal.Length);
            int cmpAB = pr.LexCompare(arr, a, b);
            if (line == false && cmpAB == 0) {
                walk_point(a, scratch, needVertexEvents);
                return;
            }

            int[] triStamp = scratch.TriStamp;
            int[] edgeStamp = scratch.EdgeStamp;
            int[] vertStamp = scratch.VertStamp;
            List<int> visitedLocal = scratch.VisitedLocal;
            List<int> visitedList = scratch.VisitedList;
            List<int> triStack = scratch.TriStack;
            List<int> vertexLocal = scratch.VertexLocal;
            List<int> vertexList = scratch.VertexList;
            List<int> vertexStack = scratch.VertexStack;
            List<int> cands = scratch.Cands;

            void visit_local(int lt)
            {
                if (lt >= 0 && triStamp[lt] != st) {
                    triStamp[lt] = st;
                    visitedLocal.Add(lt);
                    visitedList.Add(localTriGlobal[lt]);
                    triStack.Add(lt);
                }
            }
            void visit_global(int t)
            {
                if (t >= 0)
                    visit_local(globalTriToLocal[t]);
            }
            void vertex_local(int lv)
            {
                if (vertStamp[lv] != st) {
                    vertStamp[lv] = st;
                    scratch.VertSeen[lv] = 0;
                    scratch.VertSeenProxied[lv] = 0;
                    vertexLocal.Add(lv);
                    vertexList.Add(localVertGlobal[lv]);
                    vertexStack.Add(lv);
                }
            }
            void seed(TrapLocation loc)
            {
                switch (loc.Kind) {
                    case TrapLocationKind.Interior:
                        visit_global(loc.Triangle);
                        break;
                    case TrapLocationKind.Edge:
                        visit_global(loc.TriA);
                        visit_global(loc.TriB);
                        break;
                    case TrapLocationKind.Vertex:
                        vertex_local(globalVertToLocal[loc.VertexId]);
                        break;
                }
            }

            int sLo = cmpAB < 0 ? a : b;
            int sHi = cmpAB < 0 ? b : a;

            // 1. seeds: the located endpoints and the boundary edges that meet S
            if (line == false) {
                seed(map.Locate(arr, a));
                seed(map.Locate(arr, b));
            }
            bd.Query(in queryBox, cands);
            IReadOnlyList<CoplanarEdge> allEdges = emb.Edges;
            for (int ci = 0; ci < cands.Count; ++ci) {
                int e = cands[ci];
                if (edgeStamp[e] == st)
                    continue;
                edgeStamp[e] = st;
                CoplanarEdge ce = allEdges[e];
                EdgeHit h = classify(line, sLo, sHi, ce.P, ce.Q);
                if (h.POn) vertex_local(edgePLocal[e]);
                if (h.QOn) vertex_local(edgeQLocal[e]);
                if (h.Open || h.Overlap) {
                    int lt = edgeAboveLocal[e] >= 0 ? edgeAboveLocal[e] : edgeBelowLocal[e];
                    visit_local(lt);
                }
            }

            while (triStack.Count > 0 || vertexStack.Count > 0) {
                if (triStack.Count > 0) {
                    int last = triStack.Count - 1;
                    int lt = triStack[last];
                    triStack.RemoveAt(last);
                    Index3i te = localTriEdges[lt];
                    for (int k = 0; k < 3; ++k) {
                        int e = te[k];
                        if (e < 0 || edgeStamp[e] == st)
                            continue;
                        edgeStamp[e] = st;
                        CoplanarEdge ce = allEdges[e];
                        EdgeHit h = classify(line, sLo, sHi, ce.P, ce.Q);
                        if (h.POn) vertex_local(edgePLocal[e]);
                        if (h.QOn) vertex_local(edgeQLocal[e]);
                        if (h.Open || h.Overlap) {
                            visit_local(edgeAboveLocal[e]);
                            visit_local(edgeBelowLocal[e]);
                        }
                    }
                } else {
                    int last = vertexStack.Count - 1;
                    int lv = vertexStack[last];
                    vertexStack.RemoveAt(last);
                    int v = localVertGlobal[lv];
                    VertexRayHit r1, r2;
                    if (line) {
                        r1 = locate_ray(v, 1, sLo, sHi);
                        r2 = locate_ray(v, 2, sLo, sHi);
                    } else {
                        r1 = pr.LexCompare(arr, v, sLo) == 0 ? new VertexRayHit(RayHitKind.Outside, -1, -1, -1) : locate_ray(v, 0, sLo, -1);
                        r2 = pr.LexCompare(arr, v, sHi) == 0 ? new VertexRayHit(RayHitKind.Outside, -1, -1, -1) : locate_ray(v, 0, sHi, -1);
                    }
                    visit_global(r1.TriA);
                    visit_global(r1.TriB);
                    visit_global(r2.TriA);
                    visit_global(r2.TriB);
                }
            }

            if (visitedList.Count > 1)
                visitedList.Sort();
            if (needVertexEvents == false || vertexLocal.Count == 0)
                return;

            int[] vertSeen = scratch.VertSeen;
            int[] vertSeenProxied = scratch.VertSeenProxied;
            for (int i = 0; i < visitedLocal.Count; ++i) {
                int lt = visitedLocal[i];
                bool px = localTriProxied[lt];
                Index3i tv = localTriVerts[lt];
                for (int k = 0; k < 3; ++k) {
                    int lv = tv[k];
                    if (vertStamp[lv] != st)
                        continue;
                    vertSeen[lv]++;
                    if (px)
                        vertSeenProxied[lv]++;
                }
            }
            if (vertexList.Count > 1)
                vertexList.Sort();
            List<CoplanarWalkVertexEvent> events = scratch.Events;
            for (int vi = 0; vi < vertexList.Count; ++vi) {
                int v = vertexList[vi];
                int lv = globalVertToLocal[v];
                events.Add(new CoplanarWalkVertexEvent(v, localVertDeg[lv], localVertDegProxied[lv], vertSeen[lv], vertSeenProxied[lv]));
            }
        }
    }
}
