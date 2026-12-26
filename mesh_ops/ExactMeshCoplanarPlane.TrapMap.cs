using System;
using System.Collections.Generic;
using System.Numerics;

// Coplanar plane: the trapezoidal map and the box tree of its boundary
namespace g3
{
    internal readonly struct TrapLocation
    {
        public readonly TrapLocationKind Kind;
        public readonly int Triangle;
        public readonly int EdgeIndex;
        public readonly int VertexId;
        public readonly int TriA;
        public readonly int TriB;

        TrapLocation(TrapLocationKind kind, int triangle, int edgeIndex, int vertexId, int triA, int triB)
        {
            Kind = kind;
            Triangle = triangle;
            EdgeIndex = edgeIndex;
            VertexId = vertexId;
            TriA = triA;
            TriB = triB;
        }

        public static TrapLocation Outside() { return new TrapLocation(TrapLocationKind.Outside, -1, -1, -1, -1, -1); }
        public static TrapLocation Interior(int tri) { return new TrapLocation(TrapLocationKind.Interior, tri, -1, -1, tri, -1); }
        public static TrapLocation Edge(int edgeIdx, int aboveTri, int belowTri) { return new TrapLocation(TrapLocationKind.Edge, -1, edgeIdx, -1, aboveTri, belowTri); }
        public static TrapLocation Vertex(int vertexId) { return new TrapLocation(TrapLocationKind.Vertex, -1, -1, vertexId, -1, -1); }
    }

    /// <summary>
    /// Deterministic exact 2D trapezoidal map (Seidel 1991; de Berg et al. Ch. 6) over a certified
    /// planar triangulation on Pi.
    ///   - Symbolic lexicographic shear (&lt;_lex via ExactMeshArrangement.compare_along(DirU/DirV))
    ///     handles equal-x vertices and vertical edges without any geometric perturbation.
    ///   - One canonical CoplanarPlaneRef per plane handles faces whose 3D normals point opposite ways.
    ///   - Pure-integer SplitMix64 insertion order over canonically sorted edges with a deterministic
    ///     worst-case DAG depth guard and seed rebuilds (seeds 0 .. maxAttempts - 1).
    /// </summary>
    internal sealed class CoplanarTrapMap
    {
        public const int DefaultMaxSeedAttempts = 4;

        const byte KindLeaf = 0;
        const byte KindX = 1;
        const byte KindY = 2;

        struct DagNode
        {
            public byte Kind;
            public int Ref;      // Leaf: trapezoid id; X: point id; Y: edge index
            public int Left;     // X: x < v; Y: above edge (CanonicalOrient > 0)
            public int Right;    // X: x > v; Y: below edge (CanonicalOrient < 0)
            public int MaxDepth; // exact longest path length from root to this node
        }

        struct Trapezoid
        {
            public int TopEdge;    // edge index, or -1 (+inf)
            public int BottomEdge; // edge index, or -1 (-inf)
            public int LeftP;      // point id, or -1 (-inf)
            public int RightP;     // point id, or -1 (+inf)
            public int UpperLeft;
            public int LowerLeft;
            public int UpperRight;
            public int LowerRight;
            public int LeafNode;
            public int TriangleId; // -1 if outside E(m, Pi)
            public bool Active;
        }

        readonly CoplanarEdge[] edges;
        readonly DagNode[] nodes;
        readonly Trapezoid[] traps;

        public CoplanarPlaneRef PlaneRef { get; }
        public bool BuildSucceeded { get; }
        public int MaxDepth { get; }
        public int SeedUsed { get; }
        public int Attempts { get; }
        public int NodeCount { get { return nodes.Length; } }
        public int TrapezoidCount { get; }
        public IReadOnlyList<CoplanarEdge> Edges { get { return edges; } }

        CoplanarTrapMap(
            CoplanarPlaneRef planeRef,
            CoplanarEdge[] edges,
            DagNode[] nodes,
            Trapezoid[] traps,
            int activeTrapCount,
            bool buildSucceeded,
            int maxDepth,
            int seedUsed,
            int attempts)
        {
            PlaneRef = planeRef;
            this.edges = edges;
            this.nodes = nodes;
            this.traps = traps;
            TrapezoidCount = activeTrapCount;
            BuildSucceeded = buildSucceeded;
            MaxDepth = maxDepth;
            SeedUsed = seedUsed;
            Attempts = attempts;
        }

        public static int DefaultDepthCap(int edgeCount)
        {
            long n = (long)edgeCount + 2;
            int log2 = 0;
            long p = 1;
            while (p < n) {
                p <<= 1;
                log2++;
            }
            return Math.Max(24, 8 * log2);
        }

        static ulong splitmix64(ref ulong state)
        {
            state += 0x9E3779B97F4A7C15UL;
            ulong z = state;
            z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9UL;
            z = (z ^ (z >> 27)) * 0x94D049BB133111EBUL;
            return z ^ (z >> 31);
        }

        static int next_bounded(ref ulong state, int bound)
        {
            ulong ub = (ulong)bound;
            ulong threshold = (0UL - ub) % ub;
            while (true) {
                ulong r = splitmix64(ref state);
                if (r >= threshold)
                    return (int)(r % ub);
            }
        }

        public static CoplanarTrapMap Build(
            ExactMeshArrangement arr,
            CoplanarEmbeddingResult embedding,
            int depthCap = -1,
            int maxAttempts = DefaultMaxSeedAttempts)
        {
            if (arr == null)
                throw new ArgumentNullException(nameof(arr));
            if (embedding == null)
                throw new ArgumentNullException(nameof(embedding));
            if (embedding.IsEmbedded == false)
                throw new ArgumentException("CoplanarTrapMap requires a certified embedded CoplanarEmbeddingResult.", nameof(embedding));
            if (maxAttempts < 1)
                throw new ArgumentOutOfRangeException(nameof(maxAttempts));

            int m = embedding.Edges.Count;
            int cap = depthCap > 0 ? depthCap : DefaultDepthCap(m);
            CoplanarPlaneRef planeRef = embedding.PlaneRef;

            if (m == 0) {
                var emptyTraps = new[] {
                    new Trapezoid {
                        TopEdge = -1, BottomEdge = -1, LeftP = -1, RightP = -1,
                        UpperLeft = -1, LowerLeft = -1, UpperRight = -1, LowerRight = -1,
                        LeafNode = 0, TriangleId = -1, Active = true
                    }
                };
                var emptyNodes = new[] {
                    new DagNode { Kind = KindLeaf, Ref = 0, Left = -1, Right = -1, MaxDepth = 0 }
                };
                return new CoplanarTrapMap(planeRef, new CoplanarEdge[0], emptyNodes, emptyTraps, 1, true, 0, 0, 1);
            }

            // Canonical input-order-independent edge list before deterministic permutation.
            var canonicalEdges = new CoplanarEdge[m];
            for (int i = 0; i < m; ++i)
                canonicalEdges[i] = embedding.Edges[i];
            Array.Sort(canonicalEdges, (e1, e2) => {
                int c = arr.ComparePoints(e1.P, e2.P);
                if (c != 0) return c;
                return arr.ComparePoints(e1.Q, e2.Q);
            });

            var order = new int[m];
            int bestDepth = int.MaxValue;
            for (int attempt = 0; attempt < maxAttempts; ++attempt) {
                for (int i = 0; i < m; ++i)
                    order[i] = i;
                ulong rng = (ulong)attempt;
                for (int i = m - 1; i > 0; --i) {
                    int j = next_bounded(ref rng, i + 1);
                    int tmp = order[i];
                    order[i] = order[j];
                    order[j] = tmp;
                }

                var builder = new Builder(arr, planeRef, canonicalEdges, cap);
                if (builder.TryBuild(order)) {
                    return builder.ToMap(attempt, attempt + 1);
                }
                if (builder.MaxDepth < bestDepth)
                    bestDepth = builder.MaxDepth;
            }

            return new CoplanarTrapMap(planeRef, canonicalEdges, new DagNode[0], new Trapezoid[0], 0, false, bestDepth, -1, maxAttempts);
        }

        /// <summary>
        /// Theorem E1 Condition (4) in expected O(b log b) time (N-S4): builds a trapezoidal decomposition
        /// over the interior-disjoint positively-oriented boundary edges E_bd+ (where AboveTri == 1 encodes
        /// upward covering-degree delta +1 and AboveTri == 0 encodes -1) and propagates the unsigned covering
        /// degree d(tau) across the trapezoid dual graph in O(b), returning true iff every trapezoid has
        /// d(tau) in {0, 1} and every boundary edge jumps by +1 from right to left.
        /// </summary>
        internal static bool VerifyBoundaryCoveringDegree(
            ExactMeshArrangement arr,
            in CoplanarPlaneRef planeRef,
            CoplanarEdge[] boundaryEdges,
            out CoplanarEmbeddingFailure failure,
            int depthCap = -1,
            int maxAttempts = DefaultMaxSeedAttempts)
        {
            failure = CoplanarEmbeddingFailure.None;
            int b = boundaryEdges.Length;
            if (b == 0)
                return true;

            var sortedEdges = new CoplanarEdge[b];
            Array.Copy(boundaryEdges, sortedEdges, b);
            Array.Sort(sortedEdges, (e1, e2) => {
                int c = arr.ComparePoints(e1.P, e2.P);
                if (c != 0) return c;
                return arr.ComparePoints(e1.Q, e2.Q);
            });

            int cap = depthCap > 0 ? depthCap : DefaultDepthCap(b);
            var order = new int[b];
            for (int attempt = 0; attempt < maxAttempts; ++attempt) {
                for (int i = 0; i < b; ++i)
                    order[i] = i;
                ulong rng = (ulong)attempt;
                for (int i = b - 1; i > 0; --i) {
                    int j = next_bounded(ref rng, i + 1);
                    int tmp = order[i];
                    order[i] = order[j];
                    order[j] = tmp;
                }

                var builder = new Builder(arr, planeRef, sortedEdges, cap);
                if (builder.TryBuild(order)) {
                    if (builder.VerifyCoveringDegree())
                        return true;
                    failure = CoplanarEmbeddingFailure.CoveringDegreeExceedsOne;
                    return false;
                }
            }

            failure = CoplanarEmbeddingFailure.DepthCapExceeded;
            return false;
        }

        /// <summary>
        /// Exact point location for any point ID in arr (input vertex or exact implicit/rational point).
        /// Handles query points on vertices, on edges (including vertical edges), on vertical walls,
        /// strictly inside triangles, and outside the subdivision.
        /// </summary>
        public TrapLocation Locate(ExactMeshArrangement arr, int pointId)
        {
            if (BuildSucceeded == false)
                throw new InvalidOperationException("Cannot query a CoplanarTrapMap whose build exceeded the depth cap.");
            if (arr == null)
                throw new ArgumentNullException(nameof(arr));

            int nodeIdx = 0;
            while (true) {
                DagNode n = nodes[nodeIdx];
                if (n.Kind == KindLeaf) {
                    int tri = traps[n.Ref].TriangleId;
                    return tri >= 0 ? TrapLocation.Interior(tri) : TrapLocation.Outside();
                }
                if (n.Kind == KindX) {
                    int c = PlaneRef.LexCompare(arr, pointId, n.Ref);
                    if (c == 0)
                        return TrapLocation.Vertex(n.Ref);
                    nodeIdx = c < 0 ? n.Left : n.Right;
                } else {
                    CoplanarEdge e = edges[n.Ref];
                    int o = PlaneRef.CanonicalOrient(arr, e.P, e.Q, pointId);
                    if (o > 0)
                        nodeIdx = n.Left;
                    else if (o < 0)
                        nodeIdx = n.Right;
                    else {
                        if (PlaneRef.LexCompare(arr, pointId, e.P) == 0)
                            return TrapLocation.Vertex(e.P);
                        if (PlaneRef.LexCompare(arr, pointId, e.Q) == 0)
                            return TrapLocation.Vertex(e.Q);
                        return TrapLocation.Edge(n.Ref, e.AboveTri, e.BelowTri);
                    }
                }
            }
        }

        /// <summary>
        /// Exact point location for an indirect triangle centroid without inserting a point into arr.
        /// Produces the identical TrapLocation as Locate(arr, arr.AddPoint(centroid)).
        /// </summary>
        internal TrapLocation Locate(ExactMeshArrangement arr, ref ExactMeshArrangement.CentroidQuery centroid)
        {
            if (BuildSucceeded == false)
                throw new InvalidOperationException("Cannot query a CoplanarTrapMap whose build exceeded the depth cap.");
            if (arr == null)
                throw new ArgumentNullException(nameof(arr));

            int nodeIdx = 0;
            while (true) {
                DagNode n = nodes[nodeIdx];
                if (n.Kind == KindLeaf) {
                    int tri = traps[n.Ref].TriangleId;
                    return tri >= 0 ? TrapLocation.Interior(tri) : TrapLocation.Outside();
                }
                if (n.Kind == KindX) {
                    int c = PlaneRef.LexCompare(arr, ref centroid, n.Ref);
                    if (c == 0)
                        return TrapLocation.Vertex(n.Ref);
                    nodeIdx = c < 0 ? n.Left : n.Right;
                } else {
                    CoplanarEdge e = edges[n.Ref];
                    int o = PlaneRef.CanonicalOrient(arr, e.P, e.Q, ref centroid);
                    if (o > 0)
                        nodeIdx = n.Left;
                    else if (o < 0)
                        nodeIdx = n.Right;
                    else {
                        if (PlaneRef.LexCompare(arr, ref centroid, e.P) == 0)
                            return TrapLocation.Vertex(e.P);
                        // Defensive parity with Locate(arr, int): X-nodes route queries at e.Q into the right slab before
                        // reaching e's Y-node, so this check is normally unreachable for a valid slab DAG.
                        if (PlaneRef.LexCompare(arr, ref centroid, e.Q) == 0)
                            return TrapLocation.Vertex(e.Q);
                        return TrapLocation.Edge(n.Ref, e.AboveTri, e.BelowTri);
                    }
                }
            }
        }

        /// <summary>
        /// Verifies internal topological and DAG-depth invariants of the built trapezoidal map (used by tests).
        /// </summary>
        internal bool VerifyIntegrity(ExactMeshArrangement arr, out string error)
        {
            error = null;
            if (BuildSucceeded == false)
                return true;

            int activeCount = 0;
            for (int t = 0; t < traps.Length; ++t) {
                Trapezoid tr = traps[t];
                if (tr.Active == false)
                    continue;
                activeCount++;
                if (tr.LeftP >= 0 && tr.RightP >= 0 && PlaneRef.LexCompare(arr, tr.LeftP, tr.RightP) >= 0) {
                    error = "Trapezoid does not satisfy LeftP <_lex RightP.";
                    return false;
                }
                int triFromBottom = tr.BottomEdge >= 0 ? edges[tr.BottomEdge].AboveTri : -1;
                int triFromTop = tr.TopEdge >= 0 ? edges[tr.TopEdge].BelowTri : -1;
                if (triFromBottom != triFromTop || tr.TriangleId != triFromBottom) {
                    error = "Trapezoid has mismatched top/bottom triangle ownership.";
                    return false;
                }
                if (tr.LeafNode < 0 || tr.LeafNode >= nodes.Length || nodes[tr.LeafNode].Kind != KindLeaf || nodes[tr.LeafNode].Ref != t) {
                    error = "Trapezoid leaf back-pointer is invalid.";
                    return false;
                }
                if (check_right_neighbor(t, tr.UpperRight, out error) == false) return false;
                if (check_right_neighbor(t, tr.LowerRight, out error) == false) return false;
                if (check_left_neighbor(t, tr.UpperLeft, out error) == false) return false;
                if (check_left_neighbor(t, tr.LowerLeft, out error) == false) return false;
            }
            if (activeCount != TrapezoidCount) {
                error = "Active trapezoid count mismatch.";
                return false;
            }

            // Recompute exact longest path depth in DAG from root and compare with MaxDepth.
            var depth = new int[nodes.Length];
            for (int i = 0; i < depth.Length; ++i) depth[i] = -1;
            int recomputedMax = verify_dag_depth(0, 0, depth);
            if (recomputedMax != MaxDepth) {
                error = "DAG MaxDepth mismatch.";
                return false;
            }
            return true;
        }

        bool check_right_neighbor(int t, int nb, out string error)
        {
            error = null;
            if (nb < 0) return true;
            if (nb >= traps.Length || traps[nb].Active == false) {
                error = "Trapezoid references inactive right neighbor.";
                return false;
            }
            if (traps[nb].UpperLeft != t && traps[nb].LowerLeft != t) {
                error = "Trapezoid right neighbor does not point back.";
                return false;
            }
            return true;
        }

        bool check_left_neighbor(int t, int nb, out string error)
        {
            error = null;
            if (nb < 0) return true;
            if (nb >= traps.Length || traps[nb].Active == false) {
                error = "Trapezoid references inactive left neighbor.";
                return false;
            }
            if (traps[nb].UpperRight != t && traps[nb].LowerRight != t) {
                error = "Trapezoid left neighbor does not point back.";
                return false;
            }
            return true;
        }

        int verify_dag_depth(int nodeIdx, int curDepth, int[] best)
        {
            if (curDepth <= best[nodeIdx])
                return best[nodeIdx];
            best[nodeIdx] = curDepth;
            DagNode n = nodes[nodeIdx];
            if (n.Kind == KindLeaf)
                return curDepth;
            int dl = verify_dag_depth(n.Left, curDepth + 1, best);
            int dr = verify_dag_depth(n.Right, curDepth + 1, best);
            return dl > dr ? dl : dr;
        }

        sealed class Builder
        {
            readonly ExactMeshArrangement arr;
            readonly CoplanarPlaneRef planeRef;
            readonly CoplanarEdge[] edges;
            readonly int depthCap;
            readonly List<DagNode> nodes;
            readonly List<Trapezoid> traps;
            readonly List<int> crossed = new List<int>(16);
            readonly List<int> topOf = new List<int>(16);
            readonly List<int> botOf = new List<int>(16);
            public int MaxDepth;

            public Builder(ExactMeshArrangement arr, CoplanarPlaneRef planeRef, CoplanarEdge[] edges, int depthCap)
            {
                this.arr = arr;
                this.planeRef = planeRef;
                this.edges = edges;
                this.depthCap = depthCap;
                nodes = new List<DagNode>(edges.Length * 4 + 4);
                traps = new List<Trapezoid>(edges.Length * 3 + 4);
                int rootTrap = add_trapezoid(-1, -1, -1, -1);
                int rootNode = add_leaf_node(rootTrap, 0);
                set_leaf_node(rootTrap, rootNode);
                MaxDepth = 0;
            }

            public bool TryBuild(int[] order)
            {
                for (int i = 0; i < order.Length; ++i) {
                    insert_segment(order[i]);
                    if (MaxDepth > depthCap)
                        return false;
                }
                // Assign exact triangle ownership to every active trapezoid in O(1) each.
                for (int t = 0; t < traps.Count; ++t) {
                    Trapezoid tr = traps[t];
                    if (tr.Active == false)
                        continue;
                    tr.TriangleId = tr.BottomEdge >= 0 ? edges[tr.BottomEdge].AboveTri : -1;
                    traps[t] = tr;
                }
                return true;
            }

            public CoplanarTrapMap ToMap(int seedUsed, int attempts)
            {
                int active = 0;
                for (int t = 0; t < traps.Count; ++t)
                    if (traps[t].Active)
                        active++;
                return new CoplanarTrapMap(planeRef, edges, nodes.ToArray(), traps.ToArray(), active, true, MaxDepth, seedUsed, attempts);
            }

            // O(|traps| + |edges|) dual-graph BFS over Pi \ E_bd+ verifying unsigned covering degree d(tau) in {0, 1}.
            public bool VerifyCoveringDegree()
            {
                int nT = traps.Count;
                int b = edges.Length;
                var headAbove = new int[b];
                var headBelow = new int[b];
                for (int e = 0; e < b; ++e) {
                    headAbove[e] = -1;
                    headBelow[e] = -1;
                }
                var nextSameBottom = new int[nT];
                var nextSameTop = new int[nT];
                var deg = new int[nT];
                var queue = new int[nT];
                int qh = 0, qt = 0;

                for (int t = 0; t < nT; ++t) {
                    deg[t] = int.MinValue;
                    Trapezoid tr = traps[t];
                    if (tr.Active == false)
                        continue;
                    if (tr.BottomEdge >= 0) {
                        nextSameBottom[t] = headAbove[tr.BottomEdge];
                        headAbove[tr.BottomEdge] = t;
                    }
                    if (tr.TopEdge >= 0) {
                        nextSameTop[t] = headBelow[tr.TopEdge];
                        headBelow[tr.TopEdge] = t;
                    }
                    if (tr.BottomEdge < 0 || tr.TopEdge < 0) {
                        deg[t] = 0;
                        queue[qt++] = t;
                    }
                }

                var aboveDone = new bool[b];
                var belowDone = new bool[b];

                while (qh < qt) {
                    int t = queue[qh++];
                    int d = deg[t];
                    Trapezoid tr = traps[t];

                    if (try_visit(tr.UpperLeft, d, deg, queue, ref qt) == false) return false;
                    if (try_visit(tr.LowerLeft, d, deg, queue, ref qt) == false) return false;
                    if (try_visit(tr.UpperRight, d, deg, queue, ref qt) == false) return false;
                    if (try_visit(tr.LowerRight, d, deg, queue, ref qt) == false) return false;

                    if (tr.BottomEdge >= 0) {
                        int e = tr.BottomEdge;
                        if (aboveDone[e] == false) {
                            aboveDone[e] = true;
                            for (int u = headAbove[e]; u >= 0; u = nextSameBottom[u])
                                if (try_visit(u, d, deg, queue, ref qt) == false) return false;
                            int deltaUp = edges[e].AboveTri == 1 ? 1 : -1;
                            if (try_visit(headBelow[e], d - deltaUp, deg, queue, ref qt) == false) return false;
                        }
                    }

                    if (tr.TopEdge >= 0) {
                        int e = tr.TopEdge;
                        if (belowDone[e] == false) {
                            belowDone[e] = true;
                            for (int u = headBelow[e]; u >= 0; u = nextSameTop[u])
                                if (try_visit(u, d, deg, queue, ref qt) == false) return false;
                            int deltaUp = edges[e].AboveTri == 1 ? 1 : -1;
                            if (try_visit(headAbove[e], d + deltaUp, deg, queue, ref qt) == false) return false;
                        }
                    }
                }

                return true;
            }

            static bool try_visit(int nb, int expected, int[] deg, int[] queue, ref int qt)
            {
                if (nb < 0)
                    return true;
                if (expected < 0 || expected > 1)
                    return false;
                if (deg[nb] == int.MinValue) {
                    deg[nb] = expected;
                    queue[qt++] = nb;
                    return true;
                }
                return deg[nb] == expected;
            }

            int add_trapezoid(int topEdge, int bottomEdge, int leftP, int rightP)
            {
                int id = traps.Count;
                traps.Add(new Trapezoid {
                    TopEdge = topEdge,
                    BottomEdge = bottomEdge,
                    LeftP = leftP,
                    RightP = rightP,
                    UpperLeft = -1,
                    LowerLeft = -1,
                    UpperRight = -1,
                    LowerRight = -1,
                    LeafNode = -1,
                    TriangleId = -1,
                    Active = true
                });
                return id;
            }

            void set_leaf_node(int trapId, int nodeId)
            {
                Trapezoid t = traps[trapId];
                t.LeafNode = nodeId;
                traps[trapId] = t;
            }

            int add_leaf_node(int trapId, int depth)
            {
                int id = nodes.Count;
                nodes.Add(new DagNode { Kind = KindLeaf, Ref = trapId, Left = -1, Right = -1, MaxDepth = depth });
                if (depth > MaxDepth)
                    MaxDepth = depth;
                return id;
            }

            int add_internal_node(byte kind, int refId, int left, int right, int depth)
            {
                int id = nodes.Count;
                nodes.Add(new DagNode { Kind = kind, Ref = refId, Left = left, Right = right, MaxDepth = depth });
                if (depth > MaxDepth)
                    MaxDepth = depth;
                return id;
            }

            void bump_leaf_depth(int leafNodeId, int incomingDepth)
            {
                DagNode n = nodes[leafNodeId];
                if (incomingDepth > n.MaxDepth) {
                    n.MaxDepth = incomingDepth;
                    nodes[leafNodeId] = n;
                    if (incomingDepth > MaxDepth)
                        MaxDepth = incomingDepth;
                }
            }

            void redirect_left_to_right(int neighborId, int oldT, int newT)
            {
                if (neighborId < 0) return;
                Trapezoid n = traps[neighborId];
                if (n.UpperRight == oldT) n.UpperRight = newT;
                if (n.LowerRight == oldT) n.LowerRight = newT;
                traps[neighborId] = n;
            }

            void redirect_right_to_left(int neighborId, int oldT, int newT)
            {
                if (neighborId < 0) return;
                Trapezoid n = traps[neighborId];
                if (n.UpperLeft == oldT) n.UpperLeft = newT;
                if (n.LowerLeft == oldT) n.LowerLeft = newT;
                traps[neighborId] = n;
            }

            // Locate the unique trapezoid immediately to the right of p along segment (p, q) (p <_lex q).
            int locate_start_trapezoid(int p, int q)
            {
                int nodeIdx = 0;
                while (true) {
                    DagNode n = nodes[nodeIdx];
                    if (n.Kind == KindLeaf)
                        return n.Ref;
                    if (n.Kind == KindX) {
                        int c = planeRef.LexCompare(arr, p, n.Ref);
                        // When p == n.Ref, segment (p, q) moves strictly into the right half-plane (p <_lex q).
                        nodeIdx = c < 0 ? n.Left : n.Right;
                    } else {
                        CoplanarEdge e = edges[n.Ref];
                        int o = planeRef.CanonicalOrient(arr, e.P, e.Q, p);
                        if (o == 0)
                            o = planeRef.CanonicalOrient(arr, e.P, e.Q, q);
                        nodeIdx = o > 0 ? n.Left : n.Right;
                    }
                }
            }

            void follow_segment(int p, int q)
            {
                crossed.Clear();
                int cur = locate_start_trapezoid(p, q);
                crossed.Add(cur);
                while (true) {
                    Trapezoid tr = traps[cur];
                    if (tr.RightP < 0 || planeRef.LexCompare(arr, tr.RightP, q) >= 0)
                        break;
                    int next;
                    if (tr.UpperRight < 0)
                        next = tr.LowerRight;
                    else if (tr.LowerRight < 0)
                        next = tr.UpperRight;
                    else {
                        int o = planeRef.CanonicalOrient(arr, p, q, tr.RightP);
                        next = o > 0 ? tr.LowerRight : tr.UpperRight;
                    }
                    crossed.Add(next);
                    cur = next;
                }
            }

            void insert_segment(int segIdx)
            {
                CoplanarEdge seg = edges[segIdx];
                int p = seg.P, q = seg.Q;
                follow_segment(p, q);
                int k = crossed.Count;

                if (k == 1) {
                    insert_single(segIdx, p, q, crossed[0]);
                } else {
                    insert_multiple(segIdx, p, q, k);
                }
            }

            void insert_single(int segIdx, int p, int q, int d0Id)
            {
                Trapezoid d0 = traps[d0Id];
                d0.Active = false;
                traps[d0Id] = d0;

                bool leftExists = d0.LeftP != p;
                bool rightExists = d0.RightP != q;

                int leftT = leftExists ? add_trapezoid(d0.TopEdge, d0.BottomEdge, d0.LeftP, p) : -1;
                int rightT = rightExists ? add_trapezoid(d0.TopEdge, d0.BottomEdge, q, d0.RightP) : -1;
                int topT = add_trapezoid(d0.TopEdge, segIdx, p, q);
                int botT = add_trapezoid(segIdx, d0.BottomEdge, p, q);

                // Wire left side.
                if (leftExists) {
                    Trapezoid lt = traps[leftT];
                    lt.UpperLeft = d0.UpperLeft;
                    lt.LowerLeft = d0.LowerLeft;
                    lt.UpperRight = topT;
                    lt.LowerRight = botT;
                    traps[leftT] = lt;
                    redirect_left_to_right(d0.UpperLeft, d0Id, leftT);
                    redirect_left_to_right(d0.LowerLeft, d0Id, leftT);

                    Trapezoid tt = traps[topT];
                    tt.UpperLeft = leftT;
                    tt.LowerLeft = -1;
                    traps[topT] = tt;

                    Trapezoid bt = traps[botT];
                    bt.UpperLeft = -1;
                    bt.LowerLeft = leftT;
                    traps[botT] = bt;
                } else {
                    Trapezoid tt = traps[topT];
                    tt.UpperLeft = d0.UpperLeft;
                    tt.LowerLeft = -1;
                    traps[topT] = tt;
                    redirect_left_to_right(d0.UpperLeft, d0Id, topT);

                    Trapezoid bt = traps[botT];
                    bt.UpperLeft = -1;
                    bt.LowerLeft = d0.LowerLeft;
                    traps[botT] = bt;
                    redirect_left_to_right(d0.LowerLeft, d0Id, botT);
                }

                // Wire right side.
                if (rightExists) {
                    Trapezoid rt = traps[rightT];
                    rt.UpperLeft = topT;
                    rt.LowerLeft = botT;
                    rt.UpperRight = d0.UpperRight;
                    rt.LowerRight = d0.LowerRight;
                    traps[rightT] = rt;
                    redirect_right_to_left(d0.UpperRight, d0Id, rightT);
                    redirect_right_to_left(d0.LowerRight, d0Id, rightT);

                    Trapezoid tt = traps[topT];
                    tt.UpperRight = rightT;
                    tt.LowerRight = -1;
                    traps[topT] = tt;

                    Trapezoid bt = traps[botT];
                    bt.UpperRight = -1;
                    bt.LowerRight = rightT;
                    traps[botT] = bt;
                } else {
                    Trapezoid tt = traps[topT];
                    tt.UpperRight = d0.UpperRight;
                    tt.LowerRight = -1;
                    traps[topT] = tt;
                    redirect_right_to_left(d0.UpperRight, d0Id, topT);

                    Trapezoid bt = traps[botT];
                    bt.UpperRight = -1;
                    bt.LowerRight = d0.LowerRight;
                    traps[botT] = bt;
                    redirect_right_to_left(d0.LowerRight, d0Id, botT);
                }

                // Replace d0.LeafNode in-place with the exact subtree of depth 1..3.
                int rootNode = d0.LeafNode;
                int baseDepth = nodes[rootNode].MaxDepth;
                int yDepth = baseDepth + (leftExists ? 1 : 0) + (rightExists ? 1 : 0);

                int topLeaf = add_leaf_node(topT, yDepth + 1);
                int botLeaf = add_leaf_node(botT, yDepth + 1);
                set_leaf_node(topT, topLeaf);
                set_leaf_node(botT, botLeaf);

                if (leftExists && rightExists) {
                    int leftLeaf = add_leaf_node(leftT, baseDepth + 1);
                    set_leaf_node(leftT, leftLeaf);
                    int rightLeaf = add_leaf_node(rightT, baseDepth + 2);
                    set_leaf_node(rightT, rightLeaf);
                    int yNode = add_internal_node(KindY, segIdx, topLeaf, botLeaf, yDepth);
                    int xRight = add_internal_node(KindX, q, yNode, rightLeaf, baseDepth + 1);
                    nodes[rootNode] = new DagNode { Kind = KindX, Ref = p, Left = leftLeaf, Right = xRight, MaxDepth = baseDepth };
                } else if (leftExists) {
                    int leftLeaf = add_leaf_node(leftT, baseDepth + 1);
                    set_leaf_node(leftT, leftLeaf);
                    int yNode = add_internal_node(KindY, segIdx, topLeaf, botLeaf, yDepth);
                    nodes[rootNode] = new DagNode { Kind = KindX, Ref = p, Left = leftLeaf, Right = yNode, MaxDepth = baseDepth };
                } else if (rightExists) {
                    int rightLeaf = add_leaf_node(rightT, baseDepth + 1);
                    set_leaf_node(rightT, rightLeaf);
                    int yNode = add_internal_node(KindY, segIdx, topLeaf, botLeaf, yDepth);
                    nodes[rootNode] = new DagNode { Kind = KindX, Ref = q, Left = yNode, Right = rightLeaf, MaxDepth = baseDepth };
                } else {
                    nodes[rootNode] = new DagNode { Kind = KindY, Ref = segIdx, Left = topLeaf, Right = botLeaf, MaxDepth = baseDepth };
                }
            }

            void insert_multiple(int segIdx, int p, int q, int k)
            {
                topOf.Clear();
                botOf.Clear();

                int d0Id = crossed[0];
                int dkId = crossed[k - 1];
                Trapezoid d0 = traps[d0Id];
                Trapezoid dk = traps[dkId];

                for (int i = 0; i < k; ++i) {
                    Trapezoid di = traps[crossed[i]];
                    di.Active = false;
                    traps[crossed[i]] = di;
                }

                bool leftExists = d0.LeftP != p;
                bool rightExists = dk.RightP != q;

                int leftT = leftExists ? add_trapezoid(d0.TopEdge, d0.BottomEdge, d0.LeftP, p) : -1;
                int rightT = rightExists ? add_trapezoid(dk.TopEdge, dk.BottomEdge, q, dk.RightP) : -1;

                int curTop = add_trapezoid(d0.TopEdge, segIdx, p, -1);
                int curBot = add_trapezoid(segIdx, d0.BottomEdge, p, -1);

                // Wire left side of d0.
                if (leftExists) {
                    Trapezoid lt = traps[leftT];
                    lt.UpperLeft = d0.UpperLeft;
                    lt.LowerLeft = d0.LowerLeft;
                    lt.UpperRight = curTop;
                    lt.LowerRight = curBot;
                    traps[leftT] = lt;
                    redirect_left_to_right(d0.UpperLeft, d0Id, leftT);
                    redirect_left_to_right(d0.LowerLeft, d0Id, leftT);

                    Trapezoid tt = traps[curTop];
                    tt.UpperLeft = leftT;
                    tt.LowerLeft = -1;
                    traps[curTop] = tt;

                    Trapezoid bt = traps[curBot];
                    bt.UpperLeft = -1;
                    bt.LowerLeft = leftT;
                    traps[curBot] = bt;
                } else {
                    Trapezoid tt = traps[curTop];
                    tt.UpperLeft = d0.UpperLeft;
                    tt.LowerLeft = -1;
                    traps[curTop] = tt;
                    redirect_left_to_right(d0.UpperLeft, d0Id, curTop);

                    Trapezoid bt = traps[curBot];
                    bt.UpperLeft = -1;
                    bt.LowerLeft = d0.LowerLeft;
                    traps[curBot] = bt;
                    redirect_left_to_right(d0.LowerLeft, d0Id, curBot);
                }

                topOf.Add(curTop);
                botOf.Add(curBot);

                // Sweep across internal walls between crossed[i-1] and crossed[i], merging the uninterrupted side.
                for (int i = 1; i < k; ++i) {
                    int prevId = crossed[i - 1];
                    int curId = crossed[i];
                    Trapezoid dPrev = traps[prevId];
                    Trapezoid dCur = traps[curId];
                    int v = dPrev.RightP;
                    int o = planeRef.CanonicalOrient(arr, p, q, v);
                    if (o > 0) {
                        // Wall vertex v is above s: close curTop at v, curBot continues uninterrupted.
                        // Since s crosses below v, curId is the lower right neighbor of dPrev (never UpperRight)
                        // and prevId is the lower left neighbor of dCur (never UpperLeft).
                        int nextTop = add_trapezoid(dCur.TopEdge, segIdx, v, -1);
                        int prevUpperRight = dPrev.UpperRight;
                        int curUpperLeft = dCur.UpperLeft;

                        Trapezoid ct = traps[curTop];
                        ct.RightP = v;
                        ct.UpperRight = prevUpperRight;
                        ct.LowerRight = nextTop;
                        traps[curTop] = ct;
                        redirect_right_to_left(prevUpperRight, prevId, curTop);

                        Trapezoid nt = traps[nextTop];
                        nt.UpperLeft = curUpperLeft;
                        nt.LowerLeft = curTop;
                        traps[nextTop] = nt;
                        redirect_left_to_right(curUpperLeft, curId, nextTop);

                        curTop = nextTop;
                    } else {
                        // Wall vertex v is below s: close curBot at v, curTop continues uninterrupted.
                        // Since s crosses above v, curId is the upper right neighbor of dPrev (never LowerRight)
                        // and prevId is the upper left neighbor of dCur (never LowerLeft).
                        int nextBot = add_trapezoid(segIdx, dCur.BottomEdge, v, -1);
                        int prevLowerRight = dPrev.LowerRight;
                        int curLowerLeft = dCur.LowerLeft;

                        Trapezoid cb = traps[curBot];
                        cb.RightP = v;
                        cb.UpperRight = nextBot;
                        cb.LowerRight = prevLowerRight;
                        traps[curBot] = cb;
                        redirect_right_to_left(prevLowerRight, prevId, curBot);

                        Trapezoid nb = traps[nextBot];
                        nb.UpperLeft = curBot;
                        nb.LowerLeft = curLowerLeft;
                        traps[nextBot] = nb;
                        redirect_left_to_right(curLowerLeft, curId, nextBot);

                        curBot = nextBot;
                    }
                    topOf.Add(curTop);
                    botOf.Add(curBot);
                }

                // Close curTop and curBot at q and wire right side of dk.
                {
                    Trapezoid tt = traps[curTop];
                    tt.RightP = q;
                    traps[curTop] = tt;
                    Trapezoid bt = traps[curBot];
                    bt.RightP = q;
                    traps[curBot] = bt;
                }
                if (rightExists) {
                    Trapezoid rt = traps[rightT];
                    rt.UpperLeft = curTop;
                    rt.LowerLeft = curBot;
                    rt.UpperRight = dk.UpperRight;
                    rt.LowerRight = dk.LowerRight;
                    traps[rightT] = rt;
                    redirect_right_to_left(dk.UpperRight, dkId, rightT);
                    redirect_right_to_left(dk.LowerRight, dkId, rightT);

                    Trapezoid tt = traps[curTop];
                    tt.UpperRight = rightT;
                    tt.LowerRight = -1;
                    traps[curTop] = tt;

                    Trapezoid bt = traps[curBot];
                    bt.UpperRight = -1;
                    bt.LowerRight = rightT;
                    traps[curBot] = bt;
                } else {
                    Trapezoid tt = traps[curTop];
                    tt.UpperRight = dk.UpperRight;
                    tt.LowerRight = -1;
                    traps[curTop] = tt;
                    redirect_right_to_left(dk.UpperRight, dkId, curTop);

                    Trapezoid bt = traps[curBot];
                    bt.UpperRight = -1;
                    bt.LowerRight = dk.LowerRight;
                    traps[curBot] = bt;
                    redirect_right_to_left(dk.LowerRight, dkId, curBot);
                }

                // Create shared leaf nodes for all newly created top/bottom trapezoids and replace DAG leaves.
                for (int i = 0; i < k; ++i) {
                    int tId = topOf[i];
                    if (traps[tId].LeafNode < 0) {
                        int lf = add_leaf_node(tId, 0);
                        set_leaf_node(tId, lf);
                    }
                    int bId = botOf[i];
                    if (traps[bId].LeafNode < 0) {
                        int lf = add_leaf_node(bId, 0);
                        set_leaf_node(bId, lf);
                    }
                }

                // Replace crossed[0].LeafNode.
                {
                    int node0 = d0.LeafNode;
                    int baseDepth = nodes[node0].MaxDepth;
                    int topLeaf = traps[topOf[0]].LeafNode;
                    int botLeaf = traps[botOf[0]].LeafNode;
                    if (leftExists) {
                        int leftLeaf = add_leaf_node(leftT, baseDepth + 1);
                        set_leaf_node(leftT, leftLeaf);
                        int yNode = add_internal_node(KindY, segIdx, topLeaf, botLeaf, baseDepth + 1);
                        bump_leaf_depth(topLeaf, baseDepth + 2);
                        bump_leaf_depth(botLeaf, baseDepth + 2);
                        nodes[node0] = new DagNode { Kind = KindX, Ref = p, Left = leftLeaf, Right = yNode, MaxDepth = baseDepth };
                    } else {
                        bump_leaf_depth(topLeaf, baseDepth + 1);
                        bump_leaf_depth(botLeaf, baseDepth + 1);
                        nodes[node0] = new DagNode { Kind = KindY, Ref = segIdx, Left = topLeaf, Right = botLeaf, MaxDepth = baseDepth };
                    }
                }

                // Replace crossed[1 .. k-2].LeafNode.
                for (int i = 1; i < k - 1; ++i) {
                    int nodeI = traps[crossed[i]].LeafNode;
                    int baseDepth = nodes[nodeI].MaxDepth;
                    int topLeaf = traps[topOf[i]].LeafNode;
                    int botLeaf = traps[botOf[i]].LeafNode;
                    bump_leaf_depth(topLeaf, baseDepth + 1);
                    bump_leaf_depth(botLeaf, baseDepth + 1);
                    nodes[nodeI] = new DagNode { Kind = KindY, Ref = segIdx, Left = topLeaf, Right = botLeaf, MaxDepth = baseDepth };
                }

                // Replace crossed[k-1].LeafNode.
                {
                    int nodeK = dk.LeafNode;
                    int baseDepth = nodes[nodeK].MaxDepth;
                    int topLeaf = traps[topOf[k - 1]].LeafNode;
                    int botLeaf = traps[botOf[k - 1]].LeafNode;
                    if (rightExists) {
                        int rightLeaf = add_leaf_node(rightT, baseDepth + 1);
                        set_leaf_node(rightT, rightLeaf);
                        int yNode = add_internal_node(KindY, segIdx, topLeaf, botLeaf, baseDepth + 1);
                        bump_leaf_depth(topLeaf, baseDepth + 2);
                        bump_leaf_depth(botLeaf, baseDepth + 2);
                        nodes[nodeK] = new DagNode { Kind = KindX, Ref = q, Left = yNode, Right = rightLeaf, MaxDepth = baseDepth };
                    } else {
                        bump_leaf_depth(topLeaf, baseDepth + 1);
                        bump_leaf_depth(botLeaf, baseDepth + 1);
                        nodes[nodeK] = new DagNode { Kind = KindY, Ref = segIdx, Left = topLeaf, Right = botLeaf, MaxDepth = baseDepth };
                    }
                }
            }
        }
    }

    // ---- Stage 5 Commit 2a: boundary tree and closed-set walks (spec: COPLANAR_REGION_CLIPPING.md, 10.4 "Commit 2a addendum") ----

    /// <summary>
    /// Static AABB tree over the geometric boundary edges of one certified (m, Pi), backed by
    /// <see cref="TriangleBoxTree"/>: one leaf box per boundary edge (the exact input vertices of the edge). Deterministic
    /// and thread-safe for concurrent queries with separate hit lists.
    /// </summary>
    internal sealed class CoplanarBoundaryTree
    {
        readonly TriangleBoxTree tree;
        readonly int[] leafEdges;

        /// <summary>Number of boundary edges (leaves).</summary>
        public int BoundaryEdgeCount { get { return leafEdges.Length; } }
        /// <summary>Number of tree nodes (0 if there is no boundary edge).</summary>
        public int NodeCount { get { return tree.NodeCount; } }

        CoplanarBoundaryTree(int[] edgeIdx, List<AxisAlignedBox3d> boxes)
        {
            leafEdges = edgeIdx;
            tree = new TriangleBoxTree(boxes);
        }

        static Vector3d corner_position(ExactMeshArrangement.InputTriangle t, int pointId)
        {
            Index3i c = t.Corners;
            if (c.a == pointId) return t.V0;
            if (c.b == pointId) return t.V1;
            return t.V2;
        }

        public static CoplanarBoundaryTree Build(ExactMeshArrangement arr, CoplanarEmbeddingResult emb)
        {
            if (arr == null)
                throw new ArgumentNullException(nameof(arr));
            if (emb == null)
                throw new ArgumentNullException(nameof(emb));
            if (emb.IsEmbedded == false)
                throw new ArgumentException("CoplanarBoundaryTree requires a certified embedded CoplanarEmbeddingResult.", nameof(emb));
            var edgeIdx = new List<int>();
            var boxes = new List<AxisAlignedBox3d>();
            for (int e = 0; e < emb.Edges.Count; ++e) {
                CoplanarEdge ce = emb.Edges[e];
                if (ce.IsBoundary == false)
                    continue;
                ExactMeshArrangement.InputTriangle t = arr.Triangles[ce.AboveTri >= 0 ? ce.AboveTri : ce.BelowTri];
                Vector3d p = corner_position(t, ce.P), q = corner_position(t, ce.Q);
                edgeIdx.Add(e);
                boxes.Add(new AxisAlignedBox3d(p, q));
            }
            return new CoplanarBoundaryTree(edgeIdx.ToArray(), boxes);
        }

        /// <summary>
        /// Appends to hits the indices (into CoplanarEmbeddingResult.Edges) of all boundary edges whose closed box meets the
        /// closed box, in ascending edge index.
        /// </summary>
        public void Query(in AxisAlignedBox3d box, List<int> hits)
        {
            if (hits == null)
                throw new ArgumentNullException(nameof(hits));
            if (hits.Count == 0) {
                tree.Query(box, hits);
                for (int i = 0; i < hits.Count; ++i)
                    hits[i] = leafEdges[hits[i]];
                if (hits.Count > 1)
                    hits.Sort();
                return;
            }
            var raw = new List<int>();
            tree.Query(box, raw);
            for (int i = 0; i < raw.Count; ++i)
                raw[i] = leafEdges[raw[i]];
            if (raw.Count > 1)
                raw.Sort();
            for (int i = 0; i < raw.Count; ++i)
                hits.Add(raw[i]);
        }
    }
}
