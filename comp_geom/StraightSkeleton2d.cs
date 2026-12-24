// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using static g3.StraightSkeleton2dKernel;

namespace g3
{
    /// <summary> Outcome status of <see cref="StraightSkeleton2d"/>. </summary>
    public enum StraightSkeleton2dStatus
    {
        /// <summary> Exact straight skeleton computed and verified. </summary>
        Success,
        /// <summary> Input polygon is null, degenerate, non-finite, self-intersecting, or has invalid hole placement. </summary>
        InvalidInput,
        /// <summary> An event order, coincidence, or inclusion predicate exceeded the exact radical precision budget. </summary>
        UndecidableEvent,
        /// <summary> A wavefront or face topological invariant failed; refused rather than returning a wrong skeleton. </summary>
        TopologyInvariantFailed,
        /// <summary> Deterministic global work budget was exceeded. </summary>
        BudgetExceeded,
        /// <summary> An exact skeleton node could not be rounded to finite binary64 coordinates within the precision budget. </summary>
        RoundingFailed
    }

    /// <summary> Options controlling <see cref="StraightSkeleton2d"/>. </summary>
    public sealed class StraightSkeleton2dOptions
    {
        /// <summary>
        /// Optional truncation time (inward offset distance). Finite positive values stop propagation at
        /// <c>t = MaxTime</c> and populate <see cref="StraightSkeleton2dResult.TruncationLoops"/> with the remaining
        /// wavefront loops. Default <see cref="double.PositiveInfinity"/> computes the full straight skeleton.
        /// </summary>
        public double MaxTime = double.PositiveInfinity;

        /// <summary>
        /// Deterministic global work cap (Class C solver-defined work charge: total priority-queue event pops,
        /// dual-plane BVH node visits, and active-edge probes during reflex split-cache refills, including initialization).
        /// <c>0</c> (default) uses an input-scaled deterministic budget <c>max(2_000_000, 40_000 * n)</c>.
        /// </summary>
        public int MaxWorkSteps = 0;

        /// <summary>
        /// Maximum bit precision for certified adaptive integer square-root intervals in exact radical sign and
        /// rounding predicates. Default <c>4096</c>.
        /// </summary>
        public int MaxRadicalBits = 4096;

        /// <summary>
        /// Join nodes a few ulps apart even if the rounded faces are valid. Set by <see cref="PolygonRoofGenerator"/> for
        /// its retry after the roof mesh of a valid skeleton is not clean.
        /// </summary>
        internal bool JoinRoundedNodes;
    }

    /// <summary> A node (input corner or internal skeleton event vertex) of a 2D straight skeleton. </summary>
    public readonly struct StraightSkeleton2dNode
    {
        /// <summary> Zero-based node index in <see cref="StraightSkeleton2dResult.Nodes"/>. </summary>
        public int Id { get; }
        /// <summary> 2D world position of the node. </summary>
        public Vector2d Position { get; }
        /// <summary> Wavefront time (perpendicular distance to incident input edge lines; 0 for input vertices). </summary>
        public double Time { get; }
        /// <summary> True for original polygon boundary vertices; false for internal skeleton or truncation nodes. </summary>
        public bool IsInputVertex { get; }
        /// <summary> Caller ring index (<c>-1</c> for outer ring, <c>&gt;= 0</c> for hole index, <c>-2</c> for internal nodes). </summary>
        public int SourceRingIndex { get; }
        /// <summary> Caller vertex index within <see cref="SourceRingIndex"/>, or <c>-1</c> for internal nodes. </summary>
        public int SourceVertexIndex { get; }

        internal StraightSkeleton2dNode(int id, Vector2d position, double time, bool isInputVertex, int sourceRingIndex, int sourceVertexIndex)
        {
            Id = id;
            Position = position;
            Time = time;
            IsInputVertex = isInputVertex;
            SourceRingIndex = sourceRingIndex;
            SourceVertexIndex = sourceVertexIndex;
        }
    }

    /// <summary> A directed arc of a 2D straight skeleton (bisector arc, horizontal ridge arc, or truncation boundary edge). </summary>
    public readonly struct StraightSkeleton2dArc
    {
        /// <summary> Zero-based arc index in <see cref="StraightSkeleton2dResult.Arcs"/>. </summary>
        public int Id { get; }
        /// <summary> Start node ID (lower or equal time). </summary>
        public int StartNode { get; }
        /// <summary> End node ID (higher or equal time). </summary>
        public int EndNode { get; }
        /// <summary> Input edge ID of the face to the left of StartNode -&gt; EndNode, or <c>-1</c> for the flat truncation interior. </summary>
        public int LeftFace { get; }
        /// <summary> Input edge ID of the face to the right of StartNode -&gt; EndNode. </summary>
        public int RightFace { get; }
        /// <summary> True for a horizontal ridge arc created by an antiparallel edge collapse at equal time. </summary>
        public bool IsRidge { get; }
        /// <summary> True for a horizontal wavefront edge frozen at <see cref="StraightSkeleton2dOptions.MaxTime"/>. </summary>
        public bool IsTruncationEdge { get; }

        internal StraightSkeleton2dArc(int id, int startNode, int endNode, int leftFace, int rightFace, bool isRidge, bool isTruncationEdge)
        {
            Id = id;
            StartNode = startNode;
            EndNode = endNode;
            LeftFace = leftFace;
            RightFace = rightFace;
            IsRidge = isRidge;
            IsTruncationEdge = isTruncationEdge;
        }
    }

    /// <summary> A straight-skeleton face belonging to exactly one input polygon edge. </summary>
    public readonly struct StraightSkeleton2dFace
    {
        /// <summary> Zero-based internal input edge index (0 .. total input edges - 1). </summary>
        public int InputEdgeId { get; }
        /// <summary> Caller ring index (<c>-1</c> for outer ring, <c>&gt;= 0</c> for hole index). </summary>
        public int RingIndex { get; }
        /// <summary> Edge index within the caller's ring (<c>ring[EdgeIndex] -&gt; ring[(EdgeIndex + 1) % count]</c>). </summary>
        public int EdgeIndex { get; }
        /// <summary> Closed counter-clockwise cycle of node IDs bounding this face in the XY plane. </summary>
        public int[] BoundaryNodes { get; }

        internal StraightSkeleton2dFace(int inputEdgeId, int ringIndex, int edgeIndex, int[] boundaryNodes)
        {
            InputEdgeId = inputEdgeId;
            RingIndex = ringIndex;
            EdgeIndex = edgeIndex;
            BoundaryNodes = boundaryNodes;
        }
    }

    /// <summary> Result of <see cref="StraightSkeleton2d"/>. </summary>
    public sealed class StraightSkeleton2dResult
    {
        /// <summary> Completion or refusal status. </summary>
        public StraightSkeleton2dStatus Status { get; }
        /// <summary> True iff <see cref="Status"/> is <see cref="StraightSkeleton2dStatus.Success"/>. </summary>
        public bool Ok { get { return Status == StraightSkeleton2dStatus.Success; } }
        /// <summary> Concrete refusal reason (empty on success). </summary>
        public string FailureReason { get; }
        /// <summary> All skeleton nodes (input vertices first, then internal event and truncation nodes). </summary>
        public IReadOnlyList<StraightSkeleton2dNode> Nodes { get; }
        /// <summary> All interior skeleton arcs (bisector arcs, horizontal ridge arcs, and truncation edges). </summary>
        public IReadOnlyList<StraightSkeleton2dArc> Arcs { get; }
        /// <summary> Exactly one counter-clockwise monotone face per input edge. </summary>
        public IReadOnlyList<StraightSkeleton2dFace> Faces { get; }
        /// <summary>
        /// Remaining active wavefront loops at <see cref="StraightSkeleton2dOptions.MaxTime"/> (CCW for outer loops,
        /// CW for surviving holes). Empty for full skeletons or when propagation finished at or before MaxTime.
        /// </summary>
        public IReadOnlyList<int[]> TruncationLoops { get; }
        /// <summary> Maximum node time across the computed skeleton. </summary>
        public double MaxSkeletonTime { get; }
        /// <summary>
        /// Deterministic global work count charged against <see cref="StraightSkeleton2dOptions.MaxWorkSteps"/>
        /// (priority-queue event pops, dual-plane BVH node visits, and active-edge probes in reflex split-cache refills).
        /// </summary>
        public long WorkSteps { get; }

        internal StraightSkeleton2dResult(
            StraightSkeleton2dStatus status,
            string failureReason,
            IReadOnlyList<StraightSkeleton2dNode> nodes,
            IReadOnlyList<StraightSkeleton2dArc> arcs,
            IReadOnlyList<StraightSkeleton2dFace> faces,
            IReadOnlyList<int[]> truncationLoops,
            double maxSkeletonTime,
            long workSteps)
        {
            Status = status;
            FailureReason = failureReason ?? "";
            Nodes = nodes;
            Arcs = arcs;
            Faces = faces;
            TruncationLoops = truncationLoops;
            MaxSkeletonTime = maxSkeletonTime;
            WorkSteps = workSteps;
        }

        internal static StraightSkeleton2dResult Failed(StraightSkeleton2dStatus status, string reason, long workSteps = 0)
        {
            return new StraightSkeleton2dResult(
                status, reason,
                Array.Empty<StraightSkeleton2dNode>(),
                Array.Empty<StraightSkeleton2dArc>(),
                Array.Empty<StraightSkeleton2dFace>(),
                Array.Empty<int[]>(),
                0.0,
                workSteps);
        }
    }

    /// <summary>
    /// Exact-predicate unweighted 2D straight skeleton for a <see cref="GeneralPolygon2d"/> with arbitrary holes.
    /// <para>
    /// Uses a corrected event-driven wavefront propagation (SLAV) with exact 3-plane event times, certified
    /// <see cref="ExactInterval"/> filtering, exact Besicovitch radical-sum zero/sign testing, simultaneous multi-way
    /// spatial clustering with exact CCW cyclic fan pairing, immediate antiparallel ridge collapse, and optional
    /// truncation at <see cref="StraightSkeleton2dOptions.MaxTime"/>.
    /// </para>
    /// <para>
    /// Guarantees: no epsilon guesses for event order or incidence; power-of-two scaling (<c>2^k</c>) produces
    /// bit-identical topology and scaled outputs; invalid, undecidable, or invariant-failing inputs are refused with
    /// an explicit status and reason rather than silently returning a wrong skeleton.
    /// </para>
    /// </summary>
    public class StraightSkeleton2d
    {
        /// <summary> Input polygon (outer ring and optional holes; either orientation is accepted). </summary>
        public GeneralPolygon2d Polygon;

        /// <summary> Optional solver settings (null uses defaults). </summary>
        public StraightSkeleton2dOptions Options;

        /// <summary> Result of the most recent <see cref="Compute()"/> call. </summary>
        public StraightSkeleton2dResult Result { get; private set; }

        /// <summary> Creates an empty <see cref="StraightSkeleton2d"/> solver; assign <see cref="Polygon"/> before calling <see cref="Compute()"/>. </summary>
        public StraightSkeleton2d() { }

        /// <summary> Creates a <see cref="StraightSkeleton2d"/> solver for <paramref name="polygon"/>. </summary>
        public StraightSkeleton2d(GeneralPolygon2d polygon, StraightSkeleton2dOptions options = null)
        {
            Polygon = polygon;
            Options = options;
        }

        /// <summary> Computes the straight skeleton of <paramref name="polygon"/>. </summary>
        public static StraightSkeleton2dResult Compute(GeneralPolygon2d polygon, StraightSkeleton2dOptions options = null)
        {
            return new StraightSkeleton2d(polygon, options).Compute();
        }

        /// <summary>
        /// Computes (or recomputes) the straight skeleton. Resets all internal state on each call so an instance can
        /// be safely reused across different polygons or options.
        /// </summary>
        public StraightSkeleton2dResult Compute()
        {
            Result = null;
            var solver = new Solver(Polygon, Options ?? new StraightSkeleton2dOptions());
            Result = solver.Run();
            return Result;
        }

        // =========================================================================
        // Internal solver state (fresh per Compute() call -> zero stale state)
        // =========================================================================

        sealed class Solver
        {
            readonly GeneralPolygon2d polygon;
            readonly StraightSkeleton2dOptions options;
            readonly int maxRadicalBits;

            NormalizedFrame frame;
            int totalInputEdges;
            InputEdge[] inputEdges;
            readonly List<RoofPlane> allPlanes = new List<RoofPlane>();
            readonly List<StraightSkeleton2dNode> nodes = new List<StraightSkeleton2dNode>();
            readonly List<CompactNodeRef> nodeRefs = new List<CompactNodeRef>();
            readonly List<StraightSkeleton2dArc> arcs = new List<StraightSkeleton2dArc>();
            readonly List<WaveVertex> allVertices = new List<WaveVertex>();
            readonly List<WaveSegment> allSegments = new List<WaveSegment>();

            int[] coplanarParent;
            List<DeferredCollinearCut> deferredCuts;

            readonly struct CompactNodeRef
            {
                public readonly ExactNodeKind Kind;
                public readonly sbyte SignM;
                public readonly int PlaneA;
                public readonly int PlaneB;
                public readonly int PlaneC;
                public readonly double X;
                public readonly double Y;

                CompactNodeRef(ExactNodeKind kind, sbyte signM, int planeA, int planeB, int planeC, double x, double y)
                {
                    Kind = kind;
                    SignM = signM;
                    PlaneA = planeA;
                    PlaneB = planeB;
                    PlaneC = planeC;
                    X = x;
                    Y = y;
                }

                public static CompactNodeRef FromInput(Vector2d normPos)
                    => new CompactNodeRef(ExactNodeKind.Input, 0, -1, -1, -1, normPos.x, normPos.y);

                public static CompactNodeRef FromEvent(in EventTriple ev)
                    => new CompactNodeRef(ExactNodeKind.Event, (sbyte)ev.SignM, ev.Pi.Id, ev.Pj.Id, ev.Pk.Id, 0.0, 0.0);

                public static CompactNodeRef FromTruncation(RoofPlane pA, RoofPlane pB, double tNorm)
                    => new CompactNodeRef(ExactNodeKind.Truncation, 0, pA.Id, pB.Id, -1, tNorm, 0.0);
            }

            readonly struct DeferredCollinearCut
            {
                public readonly int LeftInputEdgeId;
                public readonly int RightInputEdgeId;
                public readonly int MergeNodeId;
                public readonly EventTriple MergeEvent;
                public readonly RoofPlane EdgePlane;

                public DeferredCollinearCut(int leftEdgeId, int rightEdgeId, int mergeNodeId, in EventTriple mergeEvent, RoofPlane edgePlane)
                {
                    LeftInputEdgeId = leftEdgeId;
                    RightInputEdgeId = rightEdgeId;
                    MergeNodeId = mergeNodeId;
                    MergeEvent = mergeEvent;
                    EdgePlane = edgePlane;
                }
            }

            double bboxMinX, bboxMaxX, bboxMinY, bboxMaxY;
            double tGlobalMax;
            bool hasMaxTime;
            double maxTimeWorld;
            double maxTimeNorm;
            long maxWorkSteps;
            long workSteps;

            bool hasCurrentTime;
            EventTriple currentTimeEvent;

            EventMinHeap heap;
            int nextEventSeq;
            bool predicateUndecidable;
            bool budgetExceeded;
            string undecidableReason;

            const int SplitCacheCapacity = 1;
            const int SplitBvhLeafSize = 8;

            struct SplitBvhNode
            {
                public ExactInterval BoxA;
                public ExactInterval BoxB;
                public ExactInterval BoxCLocal; // union of (a_k * AnchorX + b_k * AnchorY + c_k)
                public double AnchorX;
                public double AnchorY;
                public int Left;       // child node index if Right >= 0; start offset in bvhEdgeOrder if Right < 0
                public int Right;      // child node index if >= 0; -(leafCount) if leaf
                public int Parent;     // parent node index (-1 for root)
                public int AliveCount; // count of input edges in subtree with ActiveSegments.Count > 0
            }

            readonly struct BvhQueueItem
            {
                public readonly double TLo;
                public readonly int NodeIdx;

                public BvhQueueItem(double tLo, int nodeIdx)
                {
                    TLo = tLo;
                    NodeIdx = nodeIdx;
                }
            }

            readonly struct DeferredSplitCandidate
            {
                public readonly WaveVertex Vertex;
                public readonly EventTriple Triple;

                public DeferredSplitCandidate(WaveVertex vertex, in EventTriple triple)
                {
                    Vertex = vertex;
                    Triple = triple;
                }
            }

            readonly struct RefillDeferredEntry
            {
                public readonly int EdgeId;
                public readonly EventTriple Triple;

                public RefillDeferredEntry(int edgeId, in EventTriple triple)
                {
                    EdgeId = edgeId;
                    Triple = triple;
                }
            }

            SplitBvhNode[] bvhNodes;
            int[] bvhEdgeOrder;
            int[] bvhLeafOfEdge;
            BvhQueueItem[] bvhHeap;
            int bvhHeapCount;

            // Idea A: reusable buffers for deferred split parking and per-batch changed-edge wake-up
            readonly List<RefillDeferredEntry> refillDeferred = new List<RefillDeferredEntry>(32);
            readonly List<int> batchChangedEdgeIds = new List<int>(16);
            readonly HashSet<int> batchChangedEdgeSet = new HashSet<int>();
            readonly List<DeferredSplitCandidate> wakeDrainBuffer = new List<DeferredSplitCandidate>(32);
            readonly HashSet<int> wakeSeenVertices = new HashSet<int>();
            bool trackBatchEdgeChanges;

            sealed class InputEdge
            {
                public readonly int Id;
                public readonly int RingIndex;
                public readonly int OriginalEdgeIndex;
                public readonly int StartNodeId;
                public readonly int EndNodeId;
                public readonly RoofPlane Plane;
                public readonly List<WaveSegment> ActiveSegments = new List<WaveSegment>(2);
                public List<DeferredSplitCandidate> DeferredSplits;

                public InputEdge(int id, int ringIndex, int origEdgeIndex, int startNodeId, int endNodeId, RoofPlane plane)
                {
                    Id = id;
                    RingIndex = ringIndex;
                    OriginalEdgeIndex = origEdgeIndex;
                    StartNodeId = startNodeId;
                    EndNodeId = endNodeId;
                    Plane = plane;
                }
            }

            sealed class WaveSegment
            {
                public readonly int Id;
                public readonly int InputEdgeId;
                public readonly RoofPlane Plane;
                public WaveVertex Start;
                public WaveVertex End;
                public bool Alive;

                public WaveSegment(int id, int inputEdgeId, RoofPlane plane)
                {
                    Id = id;
                    InputEdgeId = inputEdgeId;
                    Plane = plane;
                    Alive = true;
                }
            }

            struct SplitCandidate
            {
                public readonly int TargetEdgeId;
                public EventTriple Triple;

                public SplitCandidate(int targetEdgeId, in EventTriple triple)
                {
                    TargetEdgeId = targetEdgeId;
                    Triple = triple;
                }
            }

            sealed class WaveVertex
            {
                public readonly int Id;
                public bool Alive;
                public int StartNodeId;
                public WaveSegment InSeg;
                public WaveSegment OutSeg;
                public RoofPlane CollinearPlane; // non-null only for 180-degree collinear vertices
                public bool IsReflex;
                public bool IsAntiparallel;
                public bool HasBirthEvent;
                public EventTriple BirthEvent;
                public int TruncNodeId = -1;

                // Cached certified 2D motion ray for Idea A (lazily computed at most once per vertex)
                public bool HasCornerRay;
                public CornerRay CornerRay;

                // Lazy split-candidate state (O(1) memory per reflex vertex)
                public bool HasSplitPrecomp;
                public SplitVertexPrecomp SplitPrecomp;
                public List<SplitCandidate> SplitCache;
                public int SplitCachePos;
                public bool HasSplitCursor;
                public EventTriple SplitCursorTime;
                public int SplitCursorEdgeId;
                public bool SplitExhausted;

                public WaveVertex(int id, int startNodeId)
                {
                    Id = id;
                    StartNodeId = startNodeId;
                    Alive = true;
                }

                public RoofPlane PlaneForInSegEnd()
                {
                    return CollinearPlane ?? OutSeg.Plane;
                }

                public RoofPlane PlaneForOutSegStart()
                {
                    return CollinearPlane ?? InSeg.Plane;
                }
            }

            enum QueueEventKind
            {
                Edge = 0,
                Split = 1
            }

            struct QueueEvent
            {
                public readonly QueueEventKind Kind;
                public readonly int SeqId;
                public EventTriple Triple;
                public readonly WaveSegment Segment;      // Edge event
                public readonly WaveVertex ExpectedStart; // Edge event staleness check
                public readonly WaveVertex ExpectedEnd;   // Edge event staleness check
                public readonly WaveVertex ReflexVertex;  // Split event
                public readonly int TargetInputEdgeId;    // Split event
                public readonly bool IsWokenSplit;        // True for deferred splits woken by a target edge corner change

                public QueueEvent(int seqId, in EventTriple triple, WaveSegment seg)
                {
                    Kind = QueueEventKind.Edge;
                    SeqId = seqId;
                    Triple = triple;
                    Segment = seg;
                    ExpectedStart = seg.Start;
                    ExpectedEnd = seg.End;
                    ReflexVertex = null;
                    TargetInputEdgeId = -1;
                    IsWokenSplit = false;
                }

                public QueueEvent(int seqId, in EventTriple triple, WaveVertex reflexVertex, int targetInputEdgeId, bool isWokenSplit = false)
                {
                    Kind = QueueEventKind.Split;
                    SeqId = seqId;
                    Triple = triple;
                    Segment = null;
                    ExpectedStart = null;
                    ExpectedEnd = null;
                    ReflexVertex = reflexVertex;
                    TargetInputEdgeId = targetInputEdgeId;
                    IsWokenSplit = isWokenSplit;
                }
            }

            sealed class EventMinHeap
            {
                QueueEvent[] items = new QueueEvent[64];
                int count;
                readonly Solver owner;

                public EventMinHeap(Solver owner) { this.owner = owner; }
                public int Count { get { return count; } }
                public bool IsEmpty { get { return count == 0; } }
                public ref QueueEvent PeekRef() { return ref items[0]; }

                public void Push(in QueueEvent item)
                {
                    if (count == items.Length)
                        Array.Resize(ref items, items.Length * 2);
                    items[count] = item;
                    SiftUp(count++);
                }

                public QueueEvent Pop()
                {
                    QueueEvent root = items[0];
                    int last = --count;
                    if (last > 0) {
                        items[0] = items[last];
                        items[last] = default(QueueEvent);
                        SiftDown(0);
                    } else {
                        items[0] = default(QueueEvent);
                    }
                    return root;
                }

                void SiftUp(int i)
                {
                    while (i > 0) {
                        int parent = (i - 1) >> 1;
                        if (owner.CompareQueueEvents(ref items[i], ref items[parent]) < 0) {
                            QueueEvent tmp = items[i];
                            items[i] = items[parent];
                            items[parent] = tmp;
                            i = parent;
                        } else {
                            break;
                        }
                    }
                }

                void SiftDown(int i)
                {
                    int n = count;
                    while (true) {
                        int left = (i << 1) + 1;
                        if (left >= n) break;
                        int smallest = left;
                        int right = left + 1;
                        if (right < n && owner.CompareQueueEvents(ref items[right], ref items[left]) < 0)
                            smallest = right;
                        if (owner.CompareQueueEvents(ref items[smallest], ref items[i]) < 0) {
                            QueueEvent tmp = items[i];
                            items[i] = items[smallest];
                            items[smallest] = tmp;
                            i = smallest;
                        } else {
                            break;
                        }
                    }
                }
            }

            enum SplitHitKind
            {
                None,
                StrictInterior,
                StartEndpoint,
                EndEndpoint
            }

            readonly struct ResolvedSplitHit
            {
                public readonly WaveVertex ReflexVertex;
                public readonly WaveSegment HitSegment;
                public readonly SplitHitKind HitKind;
                public readonly EventTriple Triple;

                public ResolvedSplitHit(WaveVertex reflexVertex, WaveSegment hitSegment, SplitHitKind hitKind, in EventTriple triple)
                {
                    ReflexVertex = reflexVertex;
                    HitSegment = hitSegment;
                    HitKind = hitKind;
                    Triple = triple;
                }
            }

            sealed class EventCluster
            {
                public readonly int ClusterId;
                public readonly EventTriple Rep;
                public int NodeId = -1;
                public readonly List<WaveSegment> CollapsingSegs = new List<WaveSegment>();
                public readonly HashSet<int> CollapsingSegIds = new HashSet<int>();
                public readonly List<WaveVertex> IncidentVerts = new List<WaveVertex>();
                public readonly HashSet<int> IncidentVertIds = new HashSet<int>();
                public readonly List<WaveSegment> InteriorSplitSegs = new List<WaveSegment>();
                public readonly HashSet<int> InteriorSplitSegIds = new HashSet<int>();
                public readonly List<WaveSegment> ExtraInSegs = new List<WaveSegment>();
                public readonly List<WaveSegment> ExtraOutSegs = new List<WaveSegment>();

                public EventCluster(int id, in EventTriple rep)
                {
                    ClusterId = id;
                    Rep = rep;
                }

                public void AddCollapsingSeg(WaveSegment s)
                {
                    if (CollapsingSegIds.Add(s.Id)) CollapsingSegs.Add(s);
                }

                public void AddIncidentVert(WaveVertex v)
                {
                    if (IncidentVertIds.Add(v.Id)) IncidentVerts.Add(v);
                }

                public void AddInteriorSplitSeg(WaveSegment s)
                {
                    if (InteriorSplitSegIds.Add(s.Id)) InteriorSplitSegs.Add(s);
                }
            }

            readonly struct FanRay
            {
                public readonly WaveSegment Seg;
                public readonly bool IsIncoming;
                public readonly bool ReverseDir; // true for incoming (ray = -d), false for outgoing (ray = +d)

                public FanRay(WaveSegment seg, bool isIncoming)
                {
                    Seg = seg;
                    IsIncoming = isIncoming;
                    ReverseDir = isIncoming;
                }
            }

            public Solver(GeneralPolygon2d polygon, StraightSkeleton2dOptions options)
            {
                this.polygon = polygon;
                this.options = options;
                this.maxRadicalBits = options.MaxRadicalBits >= 64 ? options.MaxRadicalBits : 4096;
            }

            int CompareQueueEvents(ref QueueEvent a, ref QueueEvent b)
            {
                ExactSignResult cmp = CompareEventTimes(ref a.Triple, ref b.Triple, maxRadicalBits);
                if (cmp == ExactSignResult.Undecidable) {
                    predicateUndecidable = true;
                    undecidableReason = "Exact event-time comparison exceeded radical precision budget.";
                    return a.SeqId.CompareTo(b.SeqId);
                }
                if (cmp != ExactSignResult.Zero) return (int)cmp;
                if (a.Kind != b.Kind) return a.Kind < b.Kind ? -1 : 1;
                return a.SeqId.CompareTo(b.SeqId);
            }

            public StraightSkeleton2dResult Run()
            {
                // 1. Validate options
                if (double.IsNaN(options.MaxTime) || options.MaxTime <= 0.0)
                    return StraightSkeleton2dResult.Failed(StraightSkeleton2dStatus.InvalidInput, "MaxTime must be positive (or +Infinity).");
                if (options.MaxWorkSteps < 0)
                    return StraightSkeleton2dResult.Failed(StraightSkeleton2dStatus.InvalidInput, "MaxWorkSteps cannot be negative.");
                if (options.MaxRadicalBits < 64)
                    return StraightSkeleton2dResult.Failed(StraightSkeleton2dStatus.InvalidInput, "MaxRadicalBits must be at least 64.");

                // 2. Validate & normalize input polygon
                StraightSkeleton2dResult initErr = ValidateAndInitialize();
                if (initErr != null) return initErr;

                // 3. Run main event propagation loop
                StraightSkeleton2dResult propErr = PropagateWavefront();
                if (propErr != null) return propErr;

                // 4. Assemble faces and verify every topological & geometric invariant before returning Success
                return BuildAndVerifyResult();
            }

            // =========================================================================
            // Phase 1: Exact input validation, orientation normalization, initial SLAV
            // =========================================================================

            sealed class RawRing
            {
                public int RingIndex; // -1 outer, >= 0 hole
                public Vector2d[] WorldVerts;
                public Vector2d[] NormVerts;
                public int[] OrigVertIndices;
                public int[] OrigEdgeIndices;
            }

            StraightSkeleton2dResult ValidateAndInitialize()
            {
                if (polygon == null || polygon.Outer == null || polygon.Outer.VertexCount < 3)
                    return StraightSkeleton2dResult.Failed(StraightSkeleton2dStatus.InvalidInput, "Polygon outer ring is null or has fewer than 3 vertices.");

                var allWorldPts = new List<Vector2d>(polygon.VertexCount);
                for (int i = 0; i < polygon.Outer.VertexCount; ++i)
                    allWorldPts.Add(polygon.Outer[i]);

                int holeCount = polygon.Holes != null ? polygon.Holes.Count : 0;
                for (int h = 0; h < holeCount; ++h) {
                    Polygon2d hole = polygon.Holes[h];
                    if (hole == null || hole.VertexCount < 3)
                        return StraightSkeleton2dResult.Failed(StraightSkeleton2dStatus.InvalidInput, $"Hole {h} is null or has fewer than 3 vertices.");
                    for (int i = 0; i < hole.VertexCount; ++i)
                        allWorldPts.Add(hole[i]);
                }

                if (!TryBuildFrame(allWorldPts, out frame, out string frameErr))
                    return StraightSkeleton2dResult.Failed(StraightSkeleton2dStatus.InvalidInput, frameErr);

                hasMaxTime = !double.IsPositiveInfinity(options.MaxTime);
                if (hasMaxTime) {
                    maxTimeWorld = options.MaxTime;
                    maxTimeNorm = frame.ScaleTimeToNormalized(maxTimeWorld);
                    if (!MathUtil.IsFinite(maxTimeNorm) || maxTimeNorm <= 0.0 ||
                        frame.ScaleTimeToWorld(maxTimeNorm) != maxTimeWorld) {
                        return StraightSkeleton2dResult.Failed(StraightSkeleton2dStatus.InvalidInput, "MaxTime cannot be represented exactly in the normalized coordinate frame.");
                    }
                }

                // Extract & orient rings: outer CCW (signed area > 0), holes CW (signed area < 0)
                var rings = new List<RawRing>(1 + holeCount);
                if (!BuildOrientedRing(-1, polygon.Outer, wantCCW: true, out RawRing outerRing, out string ringErr))
                    return StraightSkeleton2dResult.Failed(StraightSkeleton2dStatus.InvalidInput, ringErr);
                rings.Add(outerRing);

                for (int h = 0; h < holeCount; ++h) {
                    if (!BuildOrientedRing(h, polygon.Holes[h], wantCCW: false, out RawRing holeRing, out string hErr))
                        return StraightSkeleton2dResult.Failed(StraightSkeleton2dStatus.InvalidInput, hErr);
                    rings.Add(holeRing);
                }

                // Exact non-intersection check across ALL edges of all rings (sweep-line on X intervals)
                if (!VerifyAllRingsSimpleAndDisjoint(rings, out string simpleErr))
                    return StraightSkeleton2dResult.Failed(StraightSkeleton2dStatus.InvalidInput, simpleErr);

                // Exact hole containment & non-nesting check
                for (int h = 1; h < rings.Count; ++h) {
                    Vector2d witness = rings[h].NormVerts[0];
                    if (!ExactPointStrictlyInRing(rings[0].NormVerts, witness))
                        return StraightSkeleton2dResult.Failed(StraightSkeleton2dStatus.InvalidInput, $"Hole {h - 1} is not strictly inside the outer ring.");
                    for (int h2 = 1; h2 < rings.Count; ++h2) {
                        if (h2 == h) continue;
                        if (ExactPointStrictlyInRing(rings[h2].NormVerts, witness))
                            return StraightSkeleton2dResult.Failed(StraightSkeleton2dStatus.InvalidInput, $"Hole {h - 1} lies inside hole {h2 - 1}.");
                    }
                }

                // Compute normalized outer bounding box and exact proven global upper bound on skeleton time
                bboxMinX = double.PositiveInfinity; bboxMaxX = double.NegativeInfinity;
                bboxMinY = double.PositiveInfinity; bboxMaxY = double.NegativeInfinity;
                for (int i = 0; i < outerRing.NormVerts.Length; ++i) {
                    Vector2d p = outerRing.NormVerts[i];
                    if (p.x < bboxMinX) bboxMinX = p.x;
                    if (p.x > bboxMaxX) bboxMaxX = p.x;
                    if (p.y < bboxMinY) bboxMinY = p.y;
                    if (p.y > bboxMaxY) bboxMaxY = p.y;
                }
                double spanX = ExactInterval.Up(bboxMaxX - bboxMinX);
                double spanY = ExactInterval.Up(bboxMaxY - bboxMinY);
                tGlobalMax = ExactInterval.Up(spanX + spanY);
                if (hasMaxTime && maxTimeNorm < tGlobalMax)
                    tGlobalMax = ExactInterval.Up(maxTimeNorm);

                totalInputEdges = 0;
                for (int r = 0; r < rings.Count; ++r)
                    totalInputEdges += rings[r].NormVerts.Length;

                maxWorkSteps = options.MaxWorkSteps > 0
                    ? (long)options.MaxWorkSteps
                    : Math.Max(2_000_000L, 40_000L * totalInputEdges);

                inputEdges = new InputEdge[totalInputEdges];
                heap = new EventMinHeap(this);

                // Build initial nodes, RoofPlanes, InputEdges, WaveSegments, and WaveVertices
                int edgeCursor = 0;
                for (int r = 0; r < rings.Count; ++r) {
                    RawRing ring = rings[r];
                    int m = ring.NormVerts.Length;
                    var ringNodeIds = new int[m];
                    for (int i = 0; i < m; ++i) {
                        ringNodeIds[i] = AddInputNode(ring.WorldVerts[i], ring.NormVerts[i], ring.RingIndex, ring.OrigVertIndices[i]);
                    }

                    var ringSegs = new WaveSegment[m];
                    var ringVerts = new WaveVertex[m];
                    for (int i = 0; i < m; ++i) {
                        int next = (i + 1) % m;
                        int eid = edgeCursor++;
                        var plane = CreatePlane(ring.NormVerts[i], ring.NormVerts[next], isVertical: false);
                        var ie = new InputEdge(eid, ring.RingIndex, ring.OrigEdgeIndices[i], ringNodeIds[i], ringNodeIds[next], plane);
                        inputEdges[eid] = ie;

                        var seg = CreateSegment(eid);
                        ringSegs[i] = seg;
                    }

                    for (int i = 0; i < m; ++i) {
                        int prev = (i - 1 + m) % m;
                        WaveVertex v = CreateVertex(ringNodeIds[i]);
                        v.InSeg = ringSegs[prev];
                        v.OutSeg = ringSegs[i];
                        ringSegs[prev].End = v;
                        ringSegs[i].Start = v;

                        int dSign = Det2Sign(v.InSeg.Plane, v.OutSeg.Plane);
                        if (dSign < 0) {
                            v.IsReflex = true;
                        } else if (dSign == 0) {
                            int dotSign = DotDirSign(v.InSeg.Plane, v.OutSeg.Plane);
                            if (dotSign <= 0)
                                return StraightSkeleton2dResult.Failed(StraightSkeleton2dStatus.InvalidInput, "Polygon contains a 180-degree foldback spike.");
                            // 180-degree forward collinear corner: vertical bisector plane perpendicular to OutSeg through vertex i
                            v.CollinearPlane = CreatePlane(ring.NormVerts[i], ring.NormVerts[(i + 1) % m], isVertical: true);
                        }
                        ringVerts[i] = v;
                    }
                }

                // Schedule initial edge events and initial reflex split events
                for (int i = 0; i < allSegments.Count; ++i) {
                    if (!TryScheduleEdgeEvent(allSegments[i]))
                        return StraightSkeleton2dResult.Failed(StraightSkeleton2dStatus.UndecidableEvent, undecidableReason ?? "Undecidable initial edge event.", workSteps);
                }

                // Build certified 3D dual-plane BVH once over all input edges (O(n log n))
                BuildSplitPlaneBvh();

                for (int i = 0; i < allVertices.Count; ++i) {
                    WaveVertex v = allVertices[i];
                    if (v.IsReflex) {
                        if (!AdvanceAndScheduleNextSplit(v)) {
                            if (budgetExceeded)
                                return StraightSkeleton2dResult.Failed(StraightSkeleton2dStatus.BudgetExceeded, $"Exceeded global work budget ({maxWorkSteps} steps) during initialization.", workSteps);
                            return StraightSkeleton2dResult.Failed(StraightSkeleton2dStatus.UndecidableEvent, undecidableReason ?? "Undecidable initial split event.", workSteps);
                        }
                    }
                }

                return null;
            }

            bool BuildOrientedRing(int ringIndex, Polygon2d poly, bool wantCCW, out RawRing ring, out string error)
            {
                ring = null;
                error = null;
                int m = poly.VertexCount;
                var world = new Vector2d[m];
                var norm = new Vector2d[m];
                var origV = new int[m];
                var origE = new int[m];
                for (int i = 0; i < m; ++i) {
                    world[i] = poly[i];
                    norm[i] = frame.ToNormalized(poly[i]);
                    origV[i] = i;
                    origE[i] = i;
                }

                // Check zero-length edges
                for (int i = 0; i < m; ++i) {
                    int next = (i + 1) % m;
                    if (norm[i].x == norm[next].x && norm[i].y == norm[next].y) {
                        error = ringIndex < 0
                            ? $"Outer ring has zero-length edge at vertex {i}."
                            : $"Hole {ringIndex} has zero-length edge at vertex {i}.";
                        return false;
                    }
                }

                // Exact signed twice-area in normalized coordinates
                ExactDyadic twiceArea = ExactDyadic.Zero;
                for (int i = 0; i < m; ++i) {
                    int next = (i + 1) % m;
                    ExactDyadic xi = ExactDyadic.Of(norm[i].x), yi = ExactDyadic.Of(norm[i].y);
                    ExactDyadic xn = ExactDyadic.Of(norm[next].x), yn = ExactDyadic.Of(norm[next].y);
                    twiceArea = twiceArea + (xi * yn - yi * xn);
                }
                if (twiceArea.Sign == 0) {
                    error = ringIndex < 0 ? "Outer ring has zero area." : $"Hole {ringIndex} has zero area.";
                    return false;
                }

                bool isCCW = twiceArea.Sign > 0;
                if (isCCW != wantCCW) {
                    // Reverse vertex order while preserving exact caller edge mapping:
                    // original edge k connected origV[k] -> origV[(k+1)%m].
                    // Reversed vertex sequence: rev[j] = old[m - 1 - j].
                    // Reversed edge j connects old[m - 1 - j] -> old[(m - 2 - j + m) % m], which is original edge (m - 2 - j + m) % m.
                    var rWorld = new Vector2d[m];
                    var rNorm = new Vector2d[m];
                    var rOrigV = new int[m];
                    var rOrigE = new int[m];
                    for (int j = 0; j < m; ++j) {
                        int oi = m - 1 - j;
                        rWorld[j] = world[oi];
                        rNorm[j] = norm[oi];
                        rOrigV[j] = origV[oi];
                        rOrigE[j] = (m - 2 - j + m) % m;
                    }
                    world = rWorld;
                    norm = rNorm;
                    origV = rOrigV;
                    origE = rOrigE;
                }

                // Check for 180-degree foldback spikes
                for (int i = 0; i < m; ++i) {
                    Vector2d a = norm[(i - 1 + m) % m];
                    Vector2d b = norm[i];
                    Vector2d c = norm[(i + 1) % m];
                    if (ExactPredicates.Orient2d(a, b, c) == 0) {
                        ExactDyadic dx1 = ExactDyadic.Of(b.x) - ExactDyadic.Of(a.x);
                        ExactDyadic dy1 = ExactDyadic.Of(b.y) - ExactDyadic.Of(a.y);
                        ExactDyadic dx2 = ExactDyadic.Of(c.x) - ExactDyadic.Of(b.x);
                        ExactDyadic dy2 = ExactDyadic.Of(c.y) - ExactDyadic.Of(b.y);
                        if ((dx1 * dx2 + dy1 * dy2).Sign <= 0) {
                            error = ringIndex < 0
                                ? $"Outer ring has a 180-degree foldback spike at vertex {origV[i]}."
                                : $"Hole {ringIndex} has a 180-degree foldback spike at vertex {origV[i]}.";
                            return false;
                        }
                    }
                }

                ring = new RawRing {
                    RingIndex = ringIndex,
                    WorldVerts = world,
                    NormVerts = norm,
                    OrigVertIndices = origV,
                    OrigEdgeIndices = origE
                };
                return true;
            }

            readonly struct InputSegItem
            {
                public readonly int RingIdx;
                public readonly int LocalIdx;
                public readonly int RingLen;
                public readonly Vector2d A;
                public readonly Vector2d B;
                public readonly double MinX, MaxX, MinY, MaxY;

                public InputSegItem(int ringIdx, int localIdx, int ringLen, Vector2d a, Vector2d b)
                {
                    RingIdx = ringIdx;
                    LocalIdx = localIdx;
                    RingLen = ringLen;
                    A = a; B = b;
                    MinX = a.x < b.x ? a.x : b.x;
                    MaxX = a.x > b.x ? a.x : b.x;
                    MinY = a.y < b.y ? a.y : b.y;
                    MaxY = a.y > b.y ? a.y : b.y;
                }
            }

            static bool VerifyAllRingsSimpleAndDisjoint(List<RawRing> rings, out string error)
            {
                error = null;
                int total = 0;
                for (int r = 0; r < rings.Count; ++r) total += rings[r].NormVerts.Length;
                var segs = new InputSegItem[total];
                int k = 0;
                for (int r = 0; r < rings.Count; ++r) {
                    Vector2d[] nv = rings[r].NormVerts;
                    int m = nv.Length;
                    for (int i = 0; i < m; ++i)
                        segs[k++] = new InputSegItem(r, i, m, nv[i], nv[(i + 1) % m]);
                }

                // Sweep-line by MinX
                Array.Sort(segs, (x, y) => {
                    int c = x.MinX.CompareTo(y.MinX);
                    if (c != 0) return c;
                    c = x.MaxX.CompareTo(y.MaxX);
                    if (c != 0) return c;
                    c = x.RingIdx.CompareTo(y.RingIdx);
                    return c != 0 ? c : x.LocalIdx.CompareTo(y.LocalIdx);
                });

                for (int i = 0; i < segs.Length; ++i) {
                    InputSegItem si = segs[i];
                    for (int j = i + 1; j < segs.Length; ++j) {
                        InputSegItem sj = segs[j];
                        if (sj.MinX > si.MaxX) break;
                        if (sj.MinY > si.MaxY || si.MinY > sj.MaxY) continue;

                        if (si.RingIdx == sj.RingIdx) {
                            int diff = Math.Abs(si.LocalIdx - sj.LocalIdx);
                            if (diff == 1 || diff == si.RingLen - 1)
                                continue; // adjacent edges share endpoint (already verified non-spike)
                        }

                        if (ExactSegmentsIntersect(si.A, si.B, sj.A, sj.B)) {
                            error = si.RingIdx == sj.RingIdx
                                ? $"Ring {si.RingIdx} is self-intersecting or self-touching."
                                : $"Rings {si.RingIdx} and {sj.RingIdx} intersect or touch.";
                            return false;
                        }
                    }
                }
                return true;
            }

            static bool ExactSegmentsIntersect(Vector2d a, Vector2d b, Vector2d c, Vector2d d)
            {
                int o1 = ExactPredicates.Orient2d(a, b, c);
                int o2 = ExactPredicates.Orient2d(a, b, d);
                int o3 = ExactPredicates.Orient2d(c, d, a);
                int o4 = ExactPredicates.Orient2d(c, d, b);

                if (((o1 > 0 && o2 < 0) || (o1 < 0 && o2 > 0)) &&
                    ((o3 > 0 && o4 < 0) || (o3 < 0 && o4 > 0)))
                    return true;

                if (o1 == 0 && OnSegmentClosed(a, b, c)) return true;
                if (o2 == 0 && OnSegmentClosed(a, b, d)) return true;
                if (o3 == 0 && OnSegmentClosed(c, d, a)) return true;
                if (o4 == 0 && OnSegmentClosed(c, d, b)) return true;
                return false;
            }

            static bool OnSegmentClosed(Vector2d a, Vector2d b, Vector2d p)
            {
                return p.x >= Math.Min(a.x, b.x) && p.x <= Math.Max(a.x, b.x) &&
                       p.y >= Math.Min(a.y, b.y) && p.y <= Math.Max(a.y, b.y);
            }

            /// <summary> Exact horizontal ray-casting point-in-ring test (assuming p is not on the ring boundary). </summary>
            static bool ExactPointStrictlyInRing(Vector2d[] ring, Vector2d p)
            {
                int winding = 0;
                int m = ring.Length;
                for (int i = 0; i < m; ++i) {
                    Vector2d a = ring[i];
                    Vector2d b = ring[(i + 1) % m];
                    if (a.y <= p.y) {
                        if (b.y > p.y && ExactPredicates.Orient2d(a, b, p) > 0)
                            winding++;
                    } else {
                        if (b.y <= p.y && ExactPredicates.Orient2d(a, b, p) < 0)
                            winding--;
                    }
                }
                return winding != 0;
            }

            // =========================================================================
            // Allocation helpers
            // =========================================================================

            RoofPlane CreatePlane(Vector2d u, Vector2d v, bool isVertical)
            {
                var p = new RoofPlane(allPlanes.Count, u, v, isVertical);
                allPlanes.Add(p);
                return p;
            }

            int AddInputNode(Vector2d worldPos, Vector2d normPos, int sourceRing, int sourceVert)
            {
                int id = nodes.Count;
                nodes.Add(new StraightSkeleton2dNode(id, worldPos, 0.0, true, sourceRing, sourceVert));
                nodeRefs.Add(CompactNodeRef.FromInput(normPos));
                return id;
            }

            int AddEventNode(Vector2d worldPos, double worldTime, in EventTriple ev)
            {
                int id = nodes.Count;
                nodes.Add(new StraightSkeleton2dNode(id, worldPos, worldTime, false, -2, -1));
                nodeRefs.Add(CompactNodeRef.FromEvent(ev));
                return id;
            }

            int AddTruncationNode(Vector2d worldPos, double worldTime, RoofPlane pA, RoofPlane pB, double tNorm)
            {
                int id = nodes.Count;
                nodes.Add(new StraightSkeleton2dNode(id, worldPos, worldTime, false, -2, -1));
                nodeRefs.Add(CompactNodeRef.FromTruncation(pA, pB, tNorm));
                return id;
            }

            int AddCutHitNode(Vector2d worldPos, double worldTime)
            {
                int id = nodes.Count;
                nodes.Add(new StraightSkeleton2dNode(id, worldPos, worldTime, false, -2, -1));
                nodeRefs.Add(default(CompactNodeRef));
                return id;
            }

            int FindCoplanar(int edgeId)
            {
                if (coplanarParent == null) return edgeId;
                while (coplanarParent[edgeId] != edgeId) {
                    coplanarParent[edgeId] = coplanarParent[coplanarParent[edgeId]];
                    edgeId = coplanarParent[edgeId];
                }
                return edgeId;
            }

            void UnionCoplanar(int a, int b)
            {
                if (coplanarParent == null) {
                    coplanarParent = new int[totalInputEdges];
                    for (int i = 0; i < totalInputEdges; ++i) coplanarParent[i] = i;
                }
                int ra = FindCoplanar(a);
                int rb = FindCoplanar(b);
                if (ra == rb) return;
                if (ra < rb) coplanarParent[rb] = ra;
                else coplanarParent[ra] = rb;
            }

            void AddArc(int startNode, int endNode, int leftFace, int rightFace, bool isRidge, bool isTruncation)
            {
                if (startNode == endNode) return;
                arcs.Add(new StraightSkeleton2dArc(arcs.Count, startNode, endNode, leftFace, rightFace, isRidge, isTruncation));
            }

            void MarkInputEdgeChanged(int inputEdgeId)
            {
                if (trackBatchEdgeChanges && batchChangedEdgeSet.Add(inputEdgeId))
                    batchChangedEdgeIds.Add(inputEdgeId);
            }

            WaveSegment CreateSegment(int inputEdgeId)
            {
                var seg = new WaveSegment(allSegments.Count, inputEdgeId, inputEdges[inputEdgeId].Plane);
                allSegments.Add(seg);
                List<WaveSegment> active = inputEdges[inputEdgeId].ActiveSegments;
                active.Add(seg);
                if (active.Count == 1 && bvhNodes != null)
                    UpdateBvhEdgeAlive(inputEdgeId, +1);
                MarkInputEdgeChanged(inputEdgeId);
                return seg;
            }

            void KillSegment(WaveSegment seg)
            {
                if (!seg.Alive) return;
                seg.Alive = false;
                List<WaveSegment> active = inputEdges[seg.InputEdgeId].ActiveSegments;
                active.Remove(seg);
                if (active.Count == 0 && bvhNodes != null)
                    UpdateBvhEdgeAlive(seg.InputEdgeId, -1);
                MarkInputEdgeChanged(seg.InputEdgeId);
            }

            WaveVertex CreateVertex(int startNodeId)
            {
                var v = new WaveVertex(allVertices.Count, startNodeId);
                allVertices.Add(v);
                return v;
            }

            // =========================================================================
            // Edge & Split Event Generation (zero epsilon, exact 3-plane times)
            // =========================================================================

            bool TryScheduleEdgeEvent(WaveSegment seg)
            {
                if (!seg.Alive || seg.Start == null || seg.End == null) return true;
                if (seg.Start.IsAntiparallel || seg.End.IsAntiparallel) return true;

                RoofPlane pStart = seg.Start.PlaneForOutSegStart();
                RoofPlane pEdge = seg.Plane;
                RoofPlane pEnd = seg.End.PlaneForInSegEnd();

                int dStart = Det2Sign(pStart, pEdge);
                int dEnd = Det2Sign(pEdge, pEnd);
                if (dStart == 0 || dEnd == 0) return true;

                ExactSignResult mSign = TryCreateEventTriple(pStart, pEdge, pEnd, maxRadicalBits, out EventTriple triple, computeXY: false);
                if (mSign == ExactSignResult.Undecidable) {
                    predicateUndecidable = true;
                    undecidableReason = "Exact denominator sign for edge event exceeded radical precision budget.";
                    return false;
                }
                if (mSign == ExactSignResult.Zero) return true; // constant length

                // Universal shrinking condition: d(length)/dt = -L_j * M_ijk / (D_ij * D_jk) < 0  <=>  sign(M) == sign(D_ij) * sign(D_jk)
                int wantSignM = dStart * dEnd;
                if ((int)mSign != wantSignM) return true; // edge is growing

                // Must be >= current simulation time (and <= tGlobalMax)
                ExactSignResult cmpNow = CompareToCurrentTime(ref triple);
                if (cmpNow == ExactSignResult.Undecidable) {
                    predicateUndecidable = true;
                    undecidableReason = "Comparing edge event time to current time exceeded radical precision budget.";
                    return false;
                }
                if (cmpNow == ExactSignResult.Negative) return true; // in the past (already passed / diverging)

                if (triple.TimeInterval.Lo > tGlobalMax) return true;

                heap.Push(new QueueEvent(nextEventSeq++, triple, seg));
                return !predicateUndecidable;
            }

            ExactSignResult CompareToCurrentTime(ref EventTriple t)
            {
                if (!hasCurrentTime)
                    return CompareEventTimeToDouble(t, 0.0, maxRadicalBits);
                return CompareEventTimes(ref t, ref currentTimeEvent, maxRadicalBits);
            }

            bool AdvanceAndScheduleNextSplit(WaveVertex v)
            {
                EventTriple unused = default(EventTriple);
                return AdvanceAndScheduleNextSplit(v, out _, checkSameTime: false, ref unused);
            }

            /// <summary>
            /// Advances reflex vertex <paramref name="v"/> to its next candidate split event strictly after its cursor
            /// <c>(SplitCursorTime, SplitCursorEdgeId)</c> in lexicographic order.
            /// If <paramref name="checkSameTime"/> is true and the next candidate has exact time equal to
            /// <paramref name="batchTime"/>, returns it in <paramref name="sameTimeEvent"/> instead of pushing to the heap.
            /// </summary>
            bool AdvanceAndScheduleNextSplit(
                WaveVertex v,
                out QueueEvent? sameTimeEvent,
                bool checkSameTime,
                ref EventTriple batchTime)
            {
                sameTimeEvent = null;
                if (!v.Alive || !v.IsReflex || v.SplitExhausted) return true;

                while (true) {
                    if (v.SplitCache == null || v.SplitCachePos >= v.SplitCache.Count) {
                        if (!RefillSplitCache(v)) return false;
                        if (v.SplitCache == null || v.SplitCache.Count == 0) {
                            v.SplitExhausted = true;
                            return true;
                        }
                    }

                    SplitCandidate cand = v.SplitCache[v.SplitCachePos++];
                    v.HasSplitCursor = true;
                    v.SplitCursorTime = cand.Triple;
                    v.SplitCursorEdgeId = cand.TargetEdgeId;

                    // Skip candidates whose target input edge has already completely died
                    if (inputEdges[cand.TargetEdgeId].ActiveSegments.Count == 0)
                        continue;

                    if (checkSameTime) {
                        ExactSignResult cmp = CompareEventTimes(ref cand.Triple, ref batchTime, maxRadicalBits);
                        if (cmp == ExactSignResult.Undecidable) {
                            predicateUndecidable = true;
                            undecidableReason = "Comparing rescan split event against current batch time exceeded radical precision budget.";
                            return false;
                        }
                        v.SplitCursorTime = cand.Triple;
                        if (cmp == ExactSignResult.Zero) {
                            sameTimeEvent = new QueueEvent(nextEventSeq++, cand.Triple, v, cand.TargetEdgeId);
                            return true;
                        }
                        if (cmp == ExactSignResult.Negative) {
                            predicateUndecidable = true;
                            undecidableReason = "Split candidate cursor regressed below current batch time.";
                            return false;
                        }
                    }

                    heap.Push(new QueueEvent(nextEventSeq++, cand.Triple, v, cand.TargetEdgeId));
                    return !predicateUndecidable;
                }
            }

            // =========================================================================
            // Certified 3D Dual-Plane BVH over Normalized Supporting Planes (#3441)
            // =========================================================================

            void BuildSplitPlaneBvh()
            {
                if (totalInputEdges <= SplitBvhLeafSize) {
                    bvhNodes = null;
                    return;
                }

                var iaArr = new ExactInterval[totalInputEdges];
                var ibArr = new ExactInterval[totalInputEdges];
                var icArr = new ExactInterval[totalInputEdges];
                var midA = new double[totalInputEdges];
                var midB = new double[totalInputEdges];
                var midC = new double[totalInputEdges];
                var midX = new double[totalInputEdges];
                var midY = new double[totalInputEdges];
                bvhEdgeOrder = new int[totalInputEdges];
                bvhLeafOfEdge = new int[totalInputEdges];

                for (int k = 0; k < totalInputEdges; ++k) {
                    bvhEdgeOrder[k] = k;
                    RoofPlane p = inputEdges[k].Plane;
                    ExactInterval ia = p.iA / p.iL;
                    ExactInterval ib = p.iB / p.iL;
                    ExactInterval ic = p.iC / p.iL;

                    double aLo = Math.Max(-1.0, ia.Lo), aHi = Math.Min(1.0, ia.Hi);
                    if (double.IsNaN(aLo) || double.IsNaN(aHi) || aLo > aHi) { aLo = -1.0; aHi = 1.0; }
                    ia = new ExactInterval(aLo, aHi);

                    double bLo = Math.Max(-1.0, ib.Lo), bHi = Math.Min(1.0, ib.Hi);
                    if (double.IsNaN(bLo) || double.IsNaN(bHi) || bLo > bHi) { bLo = -1.0; bHi = 1.0; }
                    ib = new ExactInterval(bLo, bHi);

                    if (double.IsNaN(ic.Lo) || double.IsNaN(ic.Hi) || ic.Lo > ic.Hi)
                        ic = new ExactInterval(double.NegativeInfinity, double.PositiveInfinity);

                    iaArr[k] = ia;
                    ibArr[k] = ib;
                    icArr[k] = ic;
                    midA[k] = 0.5 * (ia.Lo + ia.Hi);
                    midB[k] = 0.5 * (ib.Lo + ib.Hi);
                    double mc = 0.5 * (ic.Lo + ic.Hi);
                    midC[k] = MathUtil.IsFinite(mc) ? mc : 0.0;
                    midX[k] = 0.5 * (p.U.x + p.V.x);
                    midY[k] = 0.5 * (p.U.y + p.V.y);
                }

                var nodeList = new List<SplitBvhNode>((totalInputEdges / 4) + 16);

                int BuildRecursive(int start, int count, int parent)
                {
                    int nodeIdx = nodeList.Count;
                    nodeList.Add(default(SplitBvhNode));

                    double aLo = double.PositiveInfinity, aHi = double.NegativeInfinity;
                    double bLo = double.PositiveInfinity, bHi = double.NegativeInfinity;
                    double minMa = double.PositiveInfinity, maxMa = double.NegativeInfinity;
                    double minMb = double.PositiveInfinity, maxMb = double.NegativeInfinity;
                    double minMc = double.PositiveInfinity, maxMc = double.NegativeInfinity;
                    double minMx = double.PositiveInfinity, maxMx = double.NegativeInfinity;
                    double minMy = double.PositiveInfinity, maxMy = double.NegativeInfinity;

                    for (int i = start; i < start + count; ++i) {
                        int e = bvhEdgeOrder[i];
                        ExactInterval ia = iaArr[e], ib = ibArr[e];
                        if (ia.Lo < aLo) aLo = ia.Lo; if (ia.Hi > aHi) aHi = ia.Hi;
                        if (ib.Lo < bLo) bLo = ib.Lo; if (ib.Hi > bHi) bHi = ib.Hi;
                        double ma = midA[e], mb = midB[e], mc = midC[e], mx = midX[e], my = midY[e];
                        if (ma < minMa) minMa = ma; if (ma > maxMa) maxMa = ma;
                        if (mb < minMb) minMb = mb; if (mb > maxMb) maxMb = mb;
                        if (mc < minMc) minMc = mc; if (mc > maxMc) maxMc = mc;
                        if (mx < minMx) minMx = mx; if (mx > maxMx) maxMx = mx;
                        if (my < minMy) minMy = my; if (my > maxMy) maxMy = my;
                    }

                    // Reparameterize all supporting lines in this subtree around the subtree's 2D center (cx, cy):
                    //   a_k * x + b_k * y + c_k == a_k * (x - cx) + b_k * (y - cy) + (a_k * cx + b_k * cy + c_k)
                    // This eliminates interval dependency blow-up between (a_k, b_k) and c_k for spatially localized edges.
                    double cx = 0.5 * (minMx + maxMx);
                    double cy = 0.5 * (minMy + maxMy);
                    if (!MathUtil.IsFinite(cx)) cx = 0.0;
                    if (!MathUtil.IsFinite(cy)) cy = 0.0;
                    ExactInterval iCx = ExactInterval.Of(cx);
                    ExactInterval iCy = ExactInterval.Of(cy);

                    double cLocLo = double.PositiveInfinity, cLocHi = double.NegativeInfinity;
                    for (int i = start; i < start + count; ++i) {
                        int e = bvhEdgeOrder[i];
                        RoofPlane pe = inputEdges[e].Plane;
                        ExactInterval cLoc = !pe.IsVertical
                            ? (iaArr[e] * (iCx - ExactInterval.Of(pe.U.x)) + ibArr[e] * (iCy - ExactInterval.Of(pe.U.y)))
                            : (iaArr[e] * iCx + ibArr[e] * iCy + icArr[e]);
                        if (cLoc.Lo < cLocLo) cLocLo = cLoc.Lo;
                        if (cLoc.Hi > cLocHi) cLocHi = cLoc.Hi;
                    }
                    if (double.IsNaN(cLocLo) || double.IsNaN(cLocHi) || cLocLo > cLocHi) {
                        cLocLo = double.NegativeInfinity;
                        cLocHi = double.PositiveInfinity;
                    }

                    var node = new SplitBvhNode {
                        BoxA = new ExactInterval(aLo, aHi),
                        BoxB = new ExactInterval(bLo, bHi),
                        BoxCLocal = new ExactInterval(cLocLo, cLocHi),
                        AnchorX = cx,
                        AnchorY = cy,
                        Parent = parent,
                        AliveCount = count
                    };

                    if (count <= SplitBvhLeafSize) {
                        node.Left = start;
                        node.Right = -count;
                        nodeList[nodeIdx] = node;
                        for (int i = start; i < start + count; ++i)
                            bvhLeafOfEdge[bvhEdgeOrder[i]] = nodeIdx;
                        return nodeIdx;
                    }

                    double spanA = maxMa - minMa;
                    double spanB = maxMb - minMb;
                    double spanC = maxMc - minMc;
                    double[] keys = (spanA >= spanB && spanA >= spanC)
                        ? midA
                        : (spanB >= spanC ? midB : midC);

                    Array.Sort(bvhEdgeOrder, start, count, Comparer<int>.Create((x, y) => {
                        int cmp = keys[x].CompareTo(keys[y]);
                        return cmp != 0 ? cmp : x.CompareTo(y);
                    }));

                    int leftCount = count >> 1;
                    int leftChild = BuildRecursive(start, leftCount, nodeIdx);
                    int rightChild = BuildRecursive(start + leftCount, count - leftCount, nodeIdx);
                    node.Left = leftChild;
                    node.Right = rightChild;
                    nodeList[nodeIdx] = node;
                    return nodeIdx;
                }

                BuildRecursive(0, totalInputEdges, -1);
                bvhNodes = nodeList.ToArray();
                bvhHeap = new BvhQueueItem[Math.Max(16, bvhNodes.Length)];
                bvhHeapCount = 0;
            }

            void UpdateBvhEdgeAlive(int edgeId, int delta)
            {
                int cur = bvhLeafOfEdge[edgeId];
                while (cur >= 0) {
                    bvhNodes[cur].AliveCount += delta;
                    cur = bvhNodes[cur].Parent;
                }
            }

            [System.Runtime.CompilerServices.MethodImpl(System.Runtime.CompilerServices.MethodImplOptions.AggressiveInlining)]
            void BvhHeapPush(double tLo, int nodeIdx)
            {
                if (bvhHeapCount == bvhHeap.Length)
                    Array.Resize(ref bvhHeap, bvhHeap.Length * 2);
                int i = bvhHeapCount++;
                while (i > 0) {
                    int parent = (i - 1) >> 1;
                    BvhQueueItem p = bvhHeap[parent];
                    if (tLo < p.TLo || (tLo == p.TLo && nodeIdx < p.NodeIdx)) {
                        bvhHeap[i] = p;
                        i = parent;
                    } else {
                        break;
                    }
                }
                bvhHeap[i] = new BvhQueueItem(tLo, nodeIdx);
            }

            [System.Runtime.CompilerServices.MethodImpl(System.Runtime.CompilerServices.MethodImplOptions.AggressiveInlining)]
            BvhQueueItem BvhHeapPop()
            {
                BvhQueueItem root = bvhHeap[0];
                int n = --bvhHeapCount;
                if (n > 0) {
                    BvhQueueItem last = bvhHeap[n];
                    int i = 0;
                    while (true) {
                        int left = (i << 1) + 1;
                        if (left >= n) break;
                        int smallest = left;
                        int right = left + 1;
                        if (right < n) {
                            BvhQueueItem rl = bvhHeap[left], rr = bvhHeap[right];
                            if (rr.TLo < rl.TLo || (rr.TLo == rl.TLo && rr.NodeIdx < rl.NodeIdx))
                                smallest = right;
                        }
                        BvhQueueItem sm = bvhHeap[smallest];
                        if (sm.TLo < last.TLo || (sm.TLo == last.TLo && sm.NodeIdx < last.NodeIdx)) {
                            bvhHeap[i] = sm;
                            i = smallest;
                        } else {
                            break;
                        }
                    }
                    bvhHeap[i] = last;
                }
                return root;
            }

            /// <summary>
            /// Evaluates sound certified interval bounds for dual-plane BVH node <paramref name="node"/> against reflex
            /// vertex <paramref name="pre"/> on <c>[tMinLo, tMaxHi]</c>. Returns false iff every edge in the subtree is
            /// mathematically proven dead, non-approaching (<c>M &gt;= 0</c>), or outside <c>[tMinLo, tMaxHi]</c>.
            /// </summary>
            [System.Runtime.CompilerServices.MethodImpl(System.Runtime.CompilerServices.MethodImplOptions.AggressiveInlining)]
            static bool TryBoundBvhNode(
                in SplitBvhNode node,
                in SplitVertexPrecomp pre,
                double tMinLo,
                double tMaxHi,
                in ExactInterval iXMin, in ExactInterval iYMin,
                in ExactInterval iXMax, in ExactInterval iYMax,
                out double tNodeLo)
            {
                tNodeLo = tMinLo;
                if (node.AliveCount <= 0) return false;

                // Approaching rate R_k = 1 - (a_k * vx + b_k * vy) > 0 <=> M_ijk < 0 (since L_k > 0 and D_ij < 0)
                ExactInterval iR = ExactInterval.Of(1.0) - (node.BoxA * pre.Vx + node.BoxB * pre.Vy);
                if (iR.Hi <= 0.0) return false;

                // Signed distance at tMinLo via exact local anchor identity:
                //   D_k(t) = a_k * (x(t) - AnchorX) + b_k * (y(t) - AnchorY) + cLocal_k - t
                ExactInterval iDxMin = iXMin - ExactInterval.Of(node.AnchorX);
                ExactInterval iDyMin = iYMin - ExactInterval.Of(node.AnchorY);
                ExactInterval iDMin = node.BoxA * iDxMin + node.BoxB * iDyMin + node.BoxCLocal - ExactInterval.Of(tMinLo);
                if (iDMin.Hi < 0.0) return false;

                // Certified lower bound on earliest hit time t_k = tMinLo + D_k(tMinLo) / R_k
                if (iDMin.Lo > 0.0 && MathUtil.IsFinite(iDMin.Lo) && MathUtil.IsFinite(iR.Hi)) {
                    double dtLo = ExactInterval.Down(iDMin.Lo / iR.Hi);
                    if (!double.IsNaN(dtLo) && dtLo > 0.0) {
                        double candLo = ExactInterval.Down(tMinLo + dtLo);
                        if (!double.IsNaN(candLo) && candLo > tNodeLo)
                            tNodeLo = candLo;
                    }
                    if (tNodeLo > tMaxHi) return false;
                }

                // Signed distance D_k(tMaxHi) > 0 certifies every approaching edge hits strictly after tMaxHi
                if (MathUtil.IsFinite(tMaxHi)) {
                    ExactInterval iDxMax = iXMax - ExactInterval.Of(node.AnchorX);
                    ExactInterval iDyMax = iYMax - ExactInterval.Of(node.AnchorY);
                    ExactInterval iDMax = node.BoxA * iDxMax + node.BoxB * iDyMax + node.BoxCLocal - ExactInterval.Of(tMaxHi);
                    if (iDMax.Lo > 0.0) return false;
                }

                return true;
            }

            bool EnsureCornerRay(WaveVertex u)
            {
                if (u.HasCornerRay)
                    return u.CornerRay.HasFiniteRay;
                u.HasCornerRay = true;
                if (u.IsAntiparallel || u.InSeg == null || u.OutSeg == null) {
                    u.CornerRay = default(CornerRay);
                    return false;
                }
                if (u.HasSplitPrecomp) {
                    u.CornerRay = new CornerRay(
                        u.SplitPrecomp.X0, u.SplitPrecomp.Y0,
                        u.SplitPrecomp.Vx, u.SplitPrecomp.Vy,
                        u.SplitPrecomp.HasFiniteRay);
                    return u.CornerRay.HasFiniteRay;
                }
                u.CornerRay = ComputeCornerRay(u.PlaneForOutSegStart(), u.OutSeg.Plane, maxRadicalBits);
                return u.CornerRay.HasFiniteRay;
            }

            /// <summary>
            /// Returns true iff candidate split <paramref name="triple"/> (on supporting line of <paramref name="edgeId"/>)
            /// is mathematically certified to miss every currently active segment of <paramref name="edgeId"/> at event
            /// time <c>triple.TimeInterval</c>, assuming no corner or segment of <paramref name="edgeId"/> changes before
            /// that time (Idea A: A.1 convex-bounded slab fast path + A.2 velocity-bounded 2D segment AABB).
            /// Never has false positives while endpoints of <paramref name="edgeId"/> remain unchanged.
            /// </summary>
            bool CanCertifySplitMissesEdge(int edgeId, in EventTriple triple)
            {
                List<WaveSegment> segs = inputEdges[edgeId].ActiveSegments;
                if (segs.Count == 0) return false;

                ComputeEventXY(triple, out ExactInterval xIv, out ExactInterval yIv);
                if (!MathUtil.IsFinite(xIv.Lo) || !MathUtil.IsFinite(xIv.Hi) ||
                    !MathUtil.IsFinite(yIv.Lo) || !MathUtil.IsFinite(yIv.Hi))
                    return false;

                RoofPlane pk = inputEdges[edgeId].Plane;
                ExactInterval tHit = triple.TimeInterval;
                bool finiteT = MathUtil.IsFinite(tHit.Lo) && MathUtil.IsFinite(tHit.Hi);

                bool hasSHit = false;
                ExactInterval sHit = default(ExactInterval);
                ExactInterval ux = ExactInterval.Of(pk.U.x);
                ExactInterval uy = ExactInterval.Of(pk.U.y);

                for (int i = 0; i < segs.Count; ++i) {
                    WaveSegment seg = segs[i];
                    if (!seg.Alive) continue;
                    WaveVertex uS = seg.Start;
                    WaveVertex uE = seg.End;
                    if (uS == null || uE == null || uS.IsAntiparallel || uE.IsAntiparallel)
                        return false;

                    // A.1 fast path: when both endpoints are non-reflex (convex or collinear), uS moves monotonically
                    // in +d_k and uE in -d_k, so seg(t) stays inside its birth slab for all t >= t_birth until a corner changes.
                    if (!uS.IsReflex && !uE.IsReflex) {
                        if (!hasSHit) {
                            sHit = pk.iB * (xIv - ux) - pk.iA * (yIv - uy);
                            hasSHit = true;
                        }
                        ExactInterval sSB;
                        if (uS.HasBirthEvent) {
                            ComputeEventXY(uS.BirthEvent, out ExactInterval bx, out ExactInterval by);
                            if (!uS.BirthEvent.HasXY) uS.BirthEvent = WithEventXY(uS.BirthEvent, bx, by);
                            sSB = pk.iB * (bx - ux) - pk.iA * (by - uy);
                        } else {
                            CompactNodeRef crS = nodeRefs[uS.StartNodeId];
                            if (crS.X == pk.U.x && crS.Y == pk.U.y)
                                sSB = ExactInterval.Of(0.0);
                            else
                                sSB = pk.iB * (ExactInterval.Of(crS.X) - ux) - pk.iA * (ExactInterval.Of(crS.Y) - uy);
                        }
                        ExactInterval sEB;
                        if (uE.HasBirthEvent) {
                            ComputeEventXY(uE.BirthEvent, out ExactInterval bx, out ExactInterval by);
                            if (!uE.BirthEvent.HasXY) uE.BirthEvent = WithEventXY(uE.BirthEvent, bx, by);
                            sEB = pk.iB * (bx - ux) - pk.iA * (by - uy);
                        } else {
                            CompactNodeRef crE = nodeRefs[uE.StartNodeId];
                            if (crE.X == pk.V.x && crE.Y == pk.V.y)
                                sEB = ExactInterval.Square(pk.iB) + ExactInterval.Square(pk.iA);
                            else
                                sEB = pk.iB * (ExactInterval.Of(crE.X) - ux) - pk.iA * (ExactInterval.Of(crE.Y) - uy);
                        }
                        if (sHit.Hi < sSB.Lo || sHit.Lo > sEB.Hi)
                            continue;
                    }

                    // A.2 velocity-bounded 2D segment AABB at exact hit time t* in tHit:
                    // seg(t*) is the closed segment [uS(t*), uE(t*)], which lies strictly inside the bounding box of
                    // the certified endpoint enclosures uS.CornerRay(tHit) and uE.CornerRay(tHit) until a corner changes.
                    if (!finiteT || !EnsureCornerRay(uS) || !EnsureCornerRay(uE))
                        return false;

                    ExactInterval xSH = uS.CornerRay.X0 + tHit * uS.CornerRay.Vx;
                    ExactInterval xEH = uE.CornerRay.X0 + tHit * uE.CornerRay.Vx;
                    if (!double.IsNaN(xSH.Lo) && !double.IsNaN(xEH.Lo) && !double.IsNaN(xSH.Hi) && !double.IsNaN(xEH.Hi)) {
                        double xMin = xSH.Lo < xEH.Lo ? xSH.Lo : xEH.Lo;
                        double xMax = xSH.Hi > xEH.Hi ? xSH.Hi : xEH.Hi;
                        if (xIv.Hi < xMin || xIv.Lo > xMax)
                            continue;
                    }

                    ExactInterval ySH = uS.CornerRay.Y0 + tHit * uS.CornerRay.Vy;
                    ExactInterval yEH = uE.CornerRay.Y0 + tHit * uE.CornerRay.Vy;
                    if (!double.IsNaN(ySH.Lo) && !double.IsNaN(yEH.Lo) && !double.IsNaN(ySH.Hi) && !double.IsNaN(yEH.Hi)) {
                        double yMin = ySH.Lo < yEH.Lo ? ySH.Lo : yEH.Lo;
                        double yMax = ySH.Hi > yEH.Hi ? ySH.Hi : yEH.Hi;
                        if (yIv.Hi < yMin || yIv.Lo > yMax)
                            continue;
                    }

                    return false;
                }

                return true;
            }

            void RegisterRefillDeferred(WaveVertex v, double tMaxHi)
            {
                for (int i = 0; i < refillDeferred.Count; ++i) {
                    RefillDeferredEntry e = refillDeferred[i];
                    // Any deferred split with t_hit > tMaxHi lies strictly beyond v.SplitCache[last]; if v survives
                    // past v.SplitCache[last], RefillSplitCache will revisit e.EdgeId with its updated corners.
                    if (MathUtil.IsFinite(tMaxHi) && e.Triple.TimeInterval.Lo > tMaxHi)
                        continue;
                    InputEdge ie = inputEdges[e.EdgeId];
                    if (ie.DeferredSplits == null)
                        ie.DeferredSplits = new List<DeferredSplitCandidate>(4);
                    ie.DeferredSplits.Add(new DeferredSplitCandidate(v, e.Triple));
                }
                refillDeferred.Clear();
            }

            /// <summary>
            /// Re-evaluates deferred split candidates on every input edge whose active segments or endpoints changed
            /// during the current simultaneous batch at <c>currentTimeEvent</c>, bringing back any candidate that is
            /// no longer certified outside the edge (Idea A corner-change wake-up).
            /// </summary>
            bool WakeDeferredSplitsForChangedEdges()
            {
                if (batchChangedEdgeIds.Count == 0)
                    return true;

                for (int ei = 0; ei < batchChangedEdgeIds.Count; ++ei) {
                    int edgeId = batchChangedEdgeIds[ei];
                    InputEdge ie = inputEdges[edgeId];
                    List<DeferredSplitCandidate> list = ie.DeferredSplits;
                    if (list == null || list.Count == 0)
                        continue;

                    wakeDrainBuffer.Clear();
                    wakeDrainBuffer.AddRange(list);
                    list.Clear();

                    if (ie.ActiveSegments.Count == 0)
                        continue;

                    wakeSeenVertices.Clear();
                    for (int i = 0; i < wakeDrainBuffer.Count; ++i) {
                        DeferredSplitCandidate dc = wakeDrainBuffer[i];
                        WaveVertex v = dc.Vertex;
                        if (!v.Alive || !v.IsReflex || !wakeSeenVertices.Add(v.Id))
                            continue;

                        if (++workSteps > maxWorkSteps) {
                            budgetExceeded = true;
                            return false;
                        }

                        EventTriple triple = dc.Triple;
                        // At the instant t* of a corner/segment change, seg(t*) still equals its pre-change point set,
                        // so any candidate certified outside seg at t_hit <= t* cannot hit seg at or before t*.
                        ExactSignResult cmpNow = CompareToCurrentTime(ref triple);
                        if (cmpNow == ExactSignResult.Undecidable) {
                            predicateUndecidable = true;
                            undecidableReason = "Exact wake-up time comparison exceeded radical precision budget.";
                            return false;
                        }
                        if (cmpNow != ExactSignResult.Positive)
                            continue;

                        // Still certified outside all updated segments of edgeId? Re-park without pushing to heap.
                        if (CanCertifySplitMissesEdge(edgeId, triple)) {
                            ie.DeferredSplits.Add(new DeferredSplitCandidate(v, triple));
                            continue;
                        }

                        // No longer certified outside: bring candidate back!
                        bool needsDirectWakePush = v.SplitExhausted;
                        if (!needsDirectWakePush && v.HasSplitCursor) {
                            ExactSignResult cmpCur = CompareEventTimes(ref triple, ref v.SplitCursorTime, maxRadicalBits);
                            if (cmpCur == ExactSignResult.Undecidable) {
                                predicateUndecidable = true;
                                undecidableReason = "Exact wake-up cursor comparison exceeded radical precision budget.";
                                return false;
                            }
                            if (cmpCur == ExactSignResult.Negative || (cmpCur == ExactSignResult.Zero && edgeId <= v.SplitCursorEdgeId))
                                needsDirectWakePush = true;
                        }

                        if (needsDirectWakePush) {
                            // Main cursor already passed (t_hit, edgeId) or v was exhausted: push directly onto heap.
                            heap.Push(new QueueEvent(nextEventSeq++, triple, v, edgeId, isWokenSplit: true));
                            if (predicateUndecidable)
                                return false;
                        } else if (v.SplitCache != null) {
                            // Still strictly after v's pending split cursor: invalidate cached suffix so v refills past cursor.
                            v.SplitCachePos = v.SplitCache.Count;
                        }
                    }
                }

                batchChangedEdgeIds.Clear();
                batchChangedEdgeSet.Clear();
                return true;
            }

            /// <summary>
            /// Finds up to <see cref="SplitCacheCapacity"/> earliest alive input-edge split candidates (plus all exact
            /// ties at the boundary) ordered strictly by <c>(exact time, targetEdgeId)</c>, using invariant
            /// supporting-line conditions (fixing Felkel Errors 1-3) plus Idea A certified segment-extent rejection
            /// with exact corner-change wake-up. Uses the certified best-first dual-plane BVH when
            /// <c>totalInputEdges &gt; SplitBvhLeafSize</c>, producing canonical exact-bit identical skeleton nodes,
            /// faces, truncation loops, and 3D roof meshes as an exhaustive scan.
            /// </summary>
            bool RefillSplitCache(WaveVertex v)
            {
                RoofPlane pi = v.InSeg.Plane;
                RoofPlane pj = v.OutSeg.Plane;
                int inEdgeId = v.InSeg.InputEdgeId;
                int outEdgeId = v.OutSeg.InputEdgeId;

                if (v.SplitCache == null) v.SplitCache = new List<SplitCandidate>(SplitCacheCapacity + 2);
                else v.SplitCache.Clear();
                v.SplitCachePos = 0;
                refillDeferred.Clear();

                if (!v.HasSplitPrecomp) {
                    v.SplitPrecomp = new SplitVertexPrecomp(pi, pj, bboxMinX, bboxMaxX, bboxMinY, bboxMaxY, maxRadicalBits);
                    v.HasSplitPrecomp = true;
                }
                SplitVertexPrecomp pre = v.SplitPrecomp;

                double tMinLo = v.HasSplitCursor
                    ? (MathUtil.IsFinite(v.SplitCursorTime.TimeInterval.Lo) ? Math.Max(0.0, v.SplitCursorTime.TimeInterval.Lo) : 0.0)
                    : (hasCurrentTime && MathUtil.IsFinite(currentTimeEvent.TimeInterval.Lo) ? Math.Max(0.0, currentTimeEvent.TimeInterval.Lo) : 0.0);
                double tMaxHi = tGlobalMax;
                if (pre.TRayExitHi < tMaxHi)
                    tMaxHi = pre.TRayExitHi;

                if (bvhNodes == null || !pre.HasFiniteRay) {
                    for (int k = 0; k < totalInputEdges; ++k) {
                        if (!TryProcessSplitEdgeCandidate(v, pi, pj, pre, inEdgeId, outEdgeId, k, tMinLo, ref tMaxHi))
                            return false;
                    }
                    RegisterRefillDeferred(v, tMaxHi);
                    return true;
                }

                ExactInterval iTMin = ExactInterval.Of(tMinLo);
                ExactInterval iXMin = pre.X0 + iTMin * pre.Vx;
                ExactInterval iYMin = pre.Y0 + iTMin * pre.Vy;

                double boundTMaxHi = tMaxHi;
                ExactInterval iTMax = ExactInterval.Of(boundTMaxHi);
                ExactInterval iXMax = MathUtil.IsFinite(boundTMaxHi) ? (pre.X0 + iTMax * pre.Vx) : default(ExactInterval);
                ExactInterval iYMax = MathUtil.IsFinite(boundTMaxHi) ? (pre.Y0 + iTMax * pre.Vy) : default(ExactInterval);

                bvhHeapCount = 0;
                if (TryBoundBvhNode(bvhNodes[0], pre, tMinLo, tMaxHi, iXMin, iYMin, iXMax, iYMax, out double rootTLo))
                    BvhHeapPush(rootTLo, 0);

                while (bvhHeapCount > 0) {
                    BvhQueueItem item = BvhHeapPop();
                    if (item.TLo > tMaxHi)
                        break; // certified: every remaining node in heap has tLo >= item.TLo > tMaxHi

                    if (++workSteps > maxWorkSteps) {
                        budgetExceeded = true;
                        return false;
                    }

                    ref readonly SplitBvhNode node = ref bvhNodes[item.NodeIdx];
                    if (node.AliveCount <= 0) continue;

                    // Re-check upper-time distance bound whenever tMaxHi tightened after this node was queued
                    if (tMaxHi < boundTMaxHi) {
                        boundTMaxHi = tMaxHi;
                        iTMax = ExactInterval.Of(boundTMaxHi);
                        iXMax = pre.X0 + iTMax * pre.Vx;
                        iYMax = pre.Y0 + iTMax * pre.Vy;
                    }
                    if (MathUtil.IsFinite(boundTMaxHi)) {
                        ExactInterval iDxMax = iXMax - ExactInterval.Of(node.AnchorX);
                        ExactInterval iDyMax = iYMax - ExactInterval.Of(node.AnchorY);
                        ExactInterval iDMax = node.BoxA * iDxMax + node.BoxB * iDyMax + node.BoxCLocal - iTMax;
                        if (iDMax.Lo > 0.0) continue;
                    }

                    if (node.Right >= 0) {
                        int lc = node.Left;
                        if (bvhNodes[lc].AliveCount > 0 &&
                            TryBoundBvhNode(bvhNodes[lc], pre, tMinLo, tMaxHi, iXMin, iYMin, iXMax, iYMax, out double lTLo))
                            BvhHeapPush(lTLo, lc);

                        int rc = node.Right;
                        if (bvhNodes[rc].AliveCount > 0 &&
                            TryBoundBvhNode(bvhNodes[rc], pre, tMinLo, tMaxHi, iXMin, iYMin, iXMax, iYMax, out double rTLo))
                            BvhHeapPush(rTLo, rc);
                    } else {
                        int start = node.Left;
                        int end = start - node.Right;
                        for (int idx = start; idx < end; ++idx) {
                            int k = bvhEdgeOrder[idx];
                            if (!TryProcessSplitEdgeCandidate(v, pi, pj, pre, inEdgeId, outEdgeId, k, tMinLo, ref tMaxHi))
                                return false;
                        }
                    }
                }

                RegisterRefillDeferred(v, tMaxHi);
                return true;
            }

            bool TryProcessSplitEdgeCandidate(
                WaveVertex v,
                RoofPlane pi, RoofPlane pj,
                in SplitVertexPrecomp pre,
                int inEdgeId, int outEdgeId, int k,
                double tMinLo, ref double tMaxHi)
            {
                if (k == inEdgeId || k == outEdgeId) return true;
                InputEdge target = inputEdges[k];
                if (target.ActiveSegments.Count == 0) return true;

                if (++workSteps > maxWorkSteps) {
                    budgetExceeded = true;
                    return false;
                }

                RoofPlane pk = target.Plane;

                // Fused O(1) certified rejection + time-only EventTriple creation (reuses pre.Ux/Uy/UL/X0/Y0 once,
                // skips X/Y interval divisions until needed).
                ExactSignResult mSign = TryCreateSplitEventTriple(pre, pk, tMinLo, tMaxHi, maxRadicalBits, out EventTriple triple);
                if (mSign == ExactSignResult.Undecidable) {
                    predicateUndecidable = true;
                    undecidableReason = "Exact split-event denominator exceeded radical precision budget.";
                    return false;
                }
                if (mSign != ExactSignResult.Negative) return true;

                // Global upper bound & outer bounding-box filter (100% conservative using certified intervals)
                if (triple.TimeInterval.Lo > tGlobalMax) return true;
                if (pre.HasFiniteRay) {
                    ExactInterval xIv = pre.X0 + triple.TimeInterval * pre.Vx;
                    ExactInterval yIv = pre.Y0 + triple.TimeInterval * pre.Vy;
                    if (xIv.Hi < bboxMinX || xIv.Lo > bboxMaxX ||
                        yIv.Hi < bboxMinY || yIv.Lo > bboxMaxY)
                        return true;
                    triple = WithEventXY(triple, xIv, yIv);
                } else {
                    ComputeEventXY(triple, out ExactInterval xIv, out ExactInterval yIv);
                    if (xIv.Hi < bboxMinX || xIv.Lo > bboxMaxX ||
                        yIv.Hi < bboxMinY || yIv.Lo > bboxMaxY)
                        return true;
                    triple = WithEventXY(triple, xIv, yIv);
                }

                // Must be >= birth time / current time, and strictly after cursor (SplitCursorTime, SplitCursorEdgeId)
                if (v.HasSplitCursor) {
                    ExactSignResult cmpCur = CompareEventTimes(ref triple, ref v.SplitCursorTime, maxRadicalBits);
                    if (cmpCur == ExactSignResult.Undecidable) {
                        predicateUndecidable = true;
                        undecidableReason = "Exact split cursor comparison exceeded radical precision budget.";
                        return false;
                    }
                    if (cmpCur == ExactSignResult.Negative) return true;
                    if (cmpCur == ExactSignResult.Zero && k <= v.SplitCursorEdgeId) return true;
                } else {
                    ExactSignResult cmpNow = CompareToCurrentTime(ref triple);
                    if (cmpNow == ExactSignResult.Undecidable) {
                        predicateUndecidable = true;
                        undecidableReason = "Exact split time comparison to current time exceeded radical precision budget.";
                        return false;
                    }
                    // At the time of its birth a corner lies at its birth point, whose event is already resolved: taking a split there again would never end
                    if (cmpNow == ExactSignResult.Negative || (v.HasBirthEvent && cmpNow == ExactSignResult.Zero)) return true;
                }

                // If cache is already full, reject immediately if strictly later than the worst cached entry
                if (v.SplitCache.Count >= SplitCacheCapacity) {
                    int lastIdx = v.SplitCache.Count - 1;
                    SplitCandidate worst = v.SplitCache[lastIdx];
                    bool worstWasTight = worst.Triple.IsTimeTightened;
                    ExactSignResult cmpWorst = CompareEventTimes(ref triple, ref worst.Triple, maxRadicalBits);
                    if (!worstWasTight && worst.Triple.IsTimeTightened) {
                        v.SplitCache[lastIdx] = worst;
                        double wHi = worst.Triple.TimeInterval.Hi;
                        if (MathUtil.IsFinite(wHi) && wHi < tMaxHi)
                            tMaxHi = wHi;
                    }
                    if (cmpWorst == ExactSignResult.Undecidable) {
                        predicateUndecidable = true;
                        undecidableReason = "Exact split cache comparison exceeded radical precision budget.";
                        return false;
                    }
                    if (cmpWorst == ExactSignResult.Positive) return true;
                }

                // Idea A: if certified outside every currently active segment of edge k at t_hit, defer and wake on corner change
                if (CanCertifySplitMissesEdge(k, triple)) {
                    refillDeferred.Add(new RefillDeferredEntry(k, triple));
                    return true;
                }

                // Insert in exact sorted order by (Triple, TargetEdgeId)
                var cand = new SplitCandidate(k, triple);
                int pos = v.SplitCache.Count;
                while (pos > 0) {
                    SplitCandidate prev = v.SplitCache[pos - 1];
                    bool prevWasTight = prev.Triple.IsTimeTightened;
                    ExactSignResult cmp = CompareEventTimes(ref cand.Triple, ref prev.Triple, maxRadicalBits);
                    if (!prevWasTight && prev.Triple.IsTimeTightened)
                        v.SplitCache[pos - 1] = prev;
                    if (cmp == ExactSignResult.Undecidable) {
                        predicateUndecidable = true;
                        undecidableReason = "Exact split cache sort exceeded radical precision budget.";
                        return false;
                    }
                    if (cmp == ExactSignResult.Negative || (cmp == ExactSignResult.Zero && cand.TargetEdgeId < prev.TargetEdgeId))
                        pos--;
                    else
                        break;
                }
                v.SplitCache.Insert(pos, cand);

                // Trim excess entries strictly later than SplitCacheCapacity-th entry (keep all exact ties at the cut)
                if (v.SplitCache.Count > SplitCacheCapacity) {
                    SplitCandidate cut = v.SplitCache[SplitCacheCapacity - 1];
                    bool cutWasTight = cut.Triple.IsTimeTightened;
                    while (v.SplitCache.Count > SplitCacheCapacity) {
                        int tailIdx = v.SplitCache.Count - 1;
                        SplitCandidate tail = v.SplitCache[tailIdx];
                        bool tailWasTight = tail.Triple.IsTimeTightened;
                        ExactSignResult cmpTail = CompareEventTimes(ref tail.Triple, ref cut.Triple, maxRadicalBits);
                        if (!cutWasTight && cut.Triple.IsTimeTightened) {
                            v.SplitCache[SplitCacheCapacity - 1] = cut;
                            cutWasTight = true;
                        }
                        if (cmpTail == ExactSignResult.Undecidable) {
                            predicateUndecidable = true;
                            undecidableReason = "Exact split cache trim exceeded radical precision budget.";
                            return false;
                        }
                        if (cmpTail == ExactSignResult.Positive) {
                            v.SplitCache.RemoveAt(tailIdx);
                        } else {
                            if (!tailWasTight && tail.Triple.IsTimeTightened)
                                v.SplitCache[tailIdx] = tail;
                            break;
                        }
                    }
                }

                // Tighten the certified upper-bound window once the cache is full
                if (v.SplitCache.Count >= SplitCacheCapacity) {
                    double worstHi = v.SplitCache[v.SplitCache.Count - 1].Triple.TimeInterval.Hi;
                    if (MathUtil.IsFinite(worstHi) && worstHi < tMaxHi)
                        tMaxHi = worstHi;
                }

                return true;
            }

            // =========================================================================
            // Phase 2: Main Exact Wavefront Propagation Loop
            // =========================================================================

            StraightSkeleton2dResult PropagateWavefront()
            {
                while (!heap.IsEmpty) {
                    if (predicateUndecidable)
                        return StraightSkeleton2dResult.Failed(StraightSkeleton2dStatus.UndecidableEvent, undecidableReason, workSteps);

                    QueueEvent first = heap.Pop();
                    if (++workSteps > maxWorkSteps)
                        return StraightSkeleton2dResult.Failed(StraightSkeleton2dStatus.BudgetExceeded, $"Exceeded global work budget ({maxWorkSteps} event pops).", workSteps);
                    if (predicateUndecidable)
                        return StraightSkeleton2dResult.Failed(StraightSkeleton2dStatus.UndecidableEvent, undecidableReason, workSteps);

                    if (IsStale(first)) continue;

                    // Check bevel truncation limit MaxTime: process all events with t <= MaxTime, stop when t > MaxTime
                    if (hasMaxTime) {
                        ExactSignResult cmpMax = CompareEventTimeToDouble(first.Triple, maxTimeNorm, maxRadicalBits);
                        if (cmpMax == ExactSignResult.Undecidable)
                            return StraightSkeleton2dResult.Failed(StraightSkeleton2dStatus.UndecidableEvent, "Comparing event time to MaxTime exceeded radical precision budget.", workSteps);
                        if (cmpMax == ExactSignResult.Positive)
                            break;
                    }

                    // Enforce exact time monotonicity
                    ExactSignResult cmpMono = CompareToCurrentTime(ref first.Triple);
                    if (cmpMono == ExactSignResult.Undecidable)
                        return StraightSkeleton2dResult.Failed(StraightSkeleton2dStatus.UndecidableEvent, "Event time monotonicity check exceeded radical precision budget.", workSteps);
                    if (cmpMono == ExactSignResult.Negative)
                        return StraightSkeleton2dResult.Failed(StraightSkeleton2dStatus.TopologyInvariantFailed, "Event time regressed below current wavefront time.", workSteps);

                    // Collect ALL simultaneous events at exact time t* = first.Triple
                    var batch = new List<QueueEvent>(4) { first };
                    while (!heap.IsEmpty) {
                        ref QueueEvent next = ref heap.PeekRef();
                        ExactSignResult cmpBatch = CompareEventTimes(ref next.Triple, ref first.Triple, maxRadicalBits);
                        if (cmpBatch == ExactSignResult.Undecidable)
                            return StraightSkeleton2dResult.Failed(StraightSkeleton2dStatus.UndecidableEvent, "Simultaneous batch comparison exceeded radical precision budget.", workSteps);
                        if (cmpBatch == ExactSignResult.Positive) break;

                        QueueEvent popped = heap.Pop();
                        if (++workSteps > maxWorkSteps)
                            return StraightSkeleton2dResult.Failed(StraightSkeleton2dStatus.BudgetExceeded, $"Exceeded global work budget ({maxWorkSteps} event pops).", workSteps);
                        if (predicateUndecidable)
                            return StraightSkeleton2dResult.Failed(StraightSkeleton2dStatus.UndecidableEvent, undecidableReason, workSteps);
                        if (!IsStale(popped))
                            batch.Add(popped);
                    }

                    // Classify every event in the batch; advance phantom splits immediately so any real split at t* joins the batch
                    var validEdgeEvents = new List<QueueEvent>();
                    var validSplitHits = new List<ResolvedSplitHit>();

                    for (int bi = 0; bi < batch.Count; ++bi) {
                        QueueEvent ev = batch[bi];
                        if (IsStale(ev)) continue;

                        if (ev.Kind == QueueEventKind.Edge) {
                            validEdgeEvents.Add(ev);
                        } else {
                            // Test split point against all currently active segments of TargetInputEdgeId
                            bool hitAny = false;
                            List<WaveSegment> targetSegs = inputEdges[ev.TargetInputEdgeId].ActiveSegments;
                            for (int si = 0; si < targetSegs.Count; ++si) {
                                WaveSegment seg = targetSegs[si];
                                if (!seg.Alive || seg == ev.ReflexVertex.InSeg || seg == ev.ReflexVertex.OutSeg)
                                    continue;
                                SplitHitKind kind = ClassifyPointOnSegmentAtEvent(ev.Triple, seg, out bool undec);
                                if (undec)
                                    return StraightSkeleton2dResult.Failed(StraightSkeleton2dStatus.UndecidableEvent, "Split on-segment 4-plane check exceeded radical precision budget.", workSteps);
                                if (kind != SplitHitKind.None) {
                                    validSplitHits.Add(new ResolvedSplitHit(ev.ReflexVertex, seg, kind, ev.Triple));
                                    hitAny = true;
                                }
                            }

                            if (!hitAny && !ev.IsWokenSplit) {
                                // Phantom split event: advance reflex vertex to next candidate in (t, k) order
                                if (!AdvanceAndScheduleNextSplit(ev.ReflexVertex, out QueueEvent? sameTimeNext, checkSameTime: true, ref first.Triple)) {
                                    if (budgetExceeded)
                                        return StraightSkeleton2dResult.Failed(StraightSkeleton2dStatus.BudgetExceeded, $"Exceeded global work budget ({maxWorkSteps} steps).", workSteps);
                                    return StraightSkeleton2dResult.Failed(StraightSkeleton2dStatus.UndecidableEvent, undecidableReason ?? "Phantom split advancement undecidable.", workSteps);
                                }
                                if (sameTimeNext.HasValue) {
                                    if (++workSteps > maxWorkSteps)
                                        return StraightSkeleton2dResult.Failed(StraightSkeleton2dStatus.BudgetExceeded, $"Exceeded global work budget ({maxWorkSteps} steps).", workSteps);
                                    batch.Add(sameTimeNext.Value);
                                }
                            }
                        }
                    }

                    if (validEdgeEvents.Count == 0 && validSplitHits.Count == 0)
                        continue;

                    hasCurrentTime = true;
                    currentTimeEvent = first.Triple;

                    StraightSkeleton2dResult batchErr = ProcessSimultaneousBatch(validEdgeEvents, validSplitHits);
                    if (batchErr != null) return batchErr;
                }

                // Freeze any remaining active wavefront loops at MaxTime (bevel mode)
                if (hasMaxTime) {
                    StraightSkeleton2dResult truncErr = FreezeAtMaxTime();
                    if (truncErr != null) return truncErr;
                }

                return null;
            }

            bool IsStale(in QueueEvent ev)
            {
                if (ev.Kind == QueueEventKind.Edge)
                    return !ev.Segment.Alive || ev.Segment.Start != ev.ExpectedStart || ev.Segment.End != ev.ExpectedEnd;
                return !ev.ReflexVertex.Alive;
            }

            /// <summary>
            /// Exact 4-plane check testing whether event point <paramref name="ev"/> (already on <c>seg.Plane</c>)
            /// lies strictly inside, at an endpoint of, or outside active wavefront segment <paramref name="seg"/>.
            /// </summary>
            SplitHitKind ClassifyPointOnSegmentAtEvent(in EventTriple ev, WaveSegment seg, out bool undecidable)
            {
                undecidable = false;
                RoofPlane pStart = seg.Start.PlaneForOutSegStart();
                RoofPlane pEnd = seg.End.PlaneForInSegEnd();

                int dStart = Det2Sign(pStart, seg.Plane);
                int dEnd = Det2Sign(seg.Plane, pEnd);
                if (dStart == 0 || dEnd == 0) {
                    undecidable = true;
                    return SplitHitKind.None;
                }

                EventTriple evXY = ev;
                if (!evXY.HasXY) {
                    ComputeEventXY(evXY, out ExactInterval ex, out ExactInterval ey);
                    evXY = WithEventXY(evXY, ex, ey);
                }

                ExactSignResult sStartRaw = EvaluatePlaneAtEvent(pStart, evXY, maxRadicalBits);
                if (sStartRaw == ExactSignResult.Undecidable) { undecidable = true; return SplitHitKind.None; }
                int sStart = (int)sStartRaw * dStart;
                if (sStart < 0) return SplitHitKind.None;

                ExactSignResult sEndRaw = EvaluatePlaneAtEvent(pEnd, evXY, maxRadicalBits);
                if (sEndRaw == ExactSignResult.Undecidable) { undecidable = true; return SplitHitKind.None; }
                int sEnd = (int)sEndRaw * dEnd;
                if (sEnd < 0) return SplitHitKind.None;

                if (sStart == 0) return SplitHitKind.StartEndpoint;
                if (sEnd == 0) return SplitHitKind.EndEndpoint;
                return SplitHitKind.StrictInterior;
            }

            // =========================================================================
            // Simultaneous Multi-Way Event Batch Resolution (Cyclic Fan + Antiparallel)
            // =========================================================================

            StraightSkeleton2dResult ProcessSimultaneousBatch(
                List<QueueEvent> validEdgeEvents,
                List<ResolvedSplitHit> validSplitHits)
            {
                batchChangedEdgeIds.Clear();
                batchChangedEdgeSet.Clear();
                trackBatchEdgeChanges = true;
                var clusters = new List<EventCluster>(validEdgeEvents.Count + validSplitHits.Count);

                EventCluster FindOrCreateCluster(in EventTriple triple, out bool undec)
                {
                    undec = false;
                    for (int i = 0; i < clusters.Count; ++i) {
                        ExactSignResult same = SameEventPointAtEqualTime(clusters[i].Rep, triple, maxRadicalBits);
                        if (same == ExactSignResult.Undecidable) { undec = true; return null; }
                        if (same == ExactSignResult.Positive) return clusters[i];
                    }
                    var nc = new EventCluster(clusters.Count, triple);
                    clusters.Add(nc);
                    return nc;
                }

                // 1. Add all collapsing edges
                for (int i = 0; i < validEdgeEvents.Count; ++i) {
                    QueueEvent ev = validEdgeEvents[i];
                    EventCluster c = FindOrCreateCluster(ev.Triple, out bool undec);
                    if (undec)
                        return StraightSkeleton2dResult.Failed(StraightSkeleton2dStatus.UndecidableEvent, "Spatial clustering of edge events exceeded radical precision budget.", workSteps);
                    c.AddCollapsingSeg(ev.Segment);
                    c.AddIncidentVert(ev.Segment.Start);
                    c.AddIncidentVert(ev.Segment.End);
                }

                // 2. Add all valid split hits
                for (int i = 0; i < validSplitHits.Count; ++i) {
                    ResolvedSplitHit hit = validSplitHits[i];
                    EventCluster c = FindOrCreateCluster(hit.Triple, out bool undec);
                    if (undec)
                        return StraightSkeleton2dResult.Failed(StraightSkeleton2dStatus.UndecidableEvent, "Spatial clustering of split events exceeded radical precision budget.", workSteps);
                    c.AddIncidentVert(hit.ReflexVertex);
                    if (hit.HitKind == SplitHitKind.StartEndpoint) {
                        c.AddIncidentVert(hit.HitSegment.Start);
                    } else if (hit.HitKind == SplitHitKind.EndEndpoint) {
                        c.AddIncidentVert(hit.HitSegment.End);
                    } else if (hit.HitKind == SplitHitKind.StrictInterior) {
                        c.AddInteriorSplitSeg(hit.HitSegment);
                    }
                }

                // 3. Belt-and-suspenders: if any alive segment has BOTH endpoints in the same cluster, mark it collapsing
                var globallyCollapsingSegIds = new HashSet<int>();
                for (int ci = 0; ci < clusters.Count; ++ci) {
                    EventCluster c = clusters[ci];
                    for (int vi = 0; vi < c.IncidentVerts.Count; ++vi) {
                        WaveVertex v = c.IncidentVerts[vi];
                        if (v.OutSeg != null && v.OutSeg.Alive && c.IncidentVertIds.Contains(v.OutSeg.End.Id))
                            c.AddCollapsingSeg(v.OutSeg);
                    }
                    for (int si = 0; si < c.CollapsingSegs.Count; ++si)
                        globallyCollapsingSegIds.Add(c.CollapsingSegs[si].Id);
                }

                // Verify no vertex is claimed by two distinct spatial clusters at the same time
                var claimedVerts = new HashSet<int>();
                for (int ci = 0; ci < clusters.Count; ++ci) {
                    EventCluster c = clusters[ci];
                    for (int vi = 0; vi < c.IncidentVerts.Count; ++vi) {
                        if (!claimedVerts.Add(c.IncidentVerts[vi].Id))
                            return StraightSkeleton2dResult.Failed(StraightSkeleton2dStatus.TopologyInvariantFailed, "Wavefront vertex mapped to two distinct spatial clusters at the same event time.", workSteps);
                    }
                }

                // 4. Create rounded skeleton node for each cluster
                for (int ci = 0; ci < clusters.Count; ++ci) {
                    EventCluster c = clusters[ci];
                    if (!TryRoundEventPosition(c.Rep, frame, maxRadicalBits, out Vector2d worldPos, out double worldTime))
                        return StraightSkeleton2dResult.Failed(StraightSkeleton2dStatus.RoundingFailed, "Failed to round skeleton event node to finite double coordinates.", workSteps);
                    c.NodeId = AddEventNode(worldPos, worldTime, c.Rep);
                }

                // 5. Subdivide any non-collapsing active segment split in its strict interior by >= 1 clusters at t*
                var splitsBySeg = new Dictionary<int, (WaveSegment Seg, List<EventCluster> SplitClusters)>();
                for (int ci = 0; ci < clusters.Count; ++ci) {
                    EventCluster c = clusters[ci];
                    for (int si = 0; si < c.InteriorSplitSegs.Count; ++si) {
                        WaveSegment seg = c.InteriorSplitSegs[si];
                        if (globallyCollapsingSegIds.Contains(seg.Id)) continue;
                        if (!splitsBySeg.TryGetValue(seg.Id, out var entry)) {
                            entry = (seg, new List<EventCluster>(2));
                            splitsBySeg[seg.Id] = entry;
                        }
                        entry.SplitClusters.Add(c);
                    }
                }

                // Process split segments in deterministic segment-ID order
                if (splitsBySeg.Count > 0) {
                    var splitSegIds = new List<int>(splitsBySeg.Keys);
                    splitSegIds.Sort();
                    for (int idx = 0; idx < splitSegIds.Count; ++idx) {
                        var entry = splitsBySeg[splitSegIds[idx]];
                        WaveSegment origSeg = entry.Seg;
                        List<EventCluster> sClusters = entry.SplitClusters;

                        if (sClusters.Count > 1) {
                            // Sort split points strictly along +d_seg
                            bool sortUndec = false;
                            bool sortTie = false;
                            sClusters.Sort((a, b) => {
                                if (a.ClusterId == b.ClusterId) return 0;
                                ExactSignResult cmp = CompareEventPointsAlongEdge(a.Rep, b.Rep, origSeg.Plane, maxRadicalBits);
                                if (cmp == ExactSignResult.Undecidable) { sortUndec = true; return a.ClusterId.CompareTo(b.ClusterId); }
                                if (cmp == ExactSignResult.Zero) { sortTie = true; return a.ClusterId.CompareTo(b.ClusterId); }
                                return (int)cmp;
                            });
                            if (sortUndec)
                                return StraightSkeleton2dResult.Failed(StraightSkeleton2dStatus.UndecidableEvent, "Ordering multiple simultaneous split points along an edge exceeded precision budget.", workSteps);
                            if (sortTie)
                                return StraightSkeleton2dResult.Failed(StraightSkeleton2dStatus.TopologyInvariantFailed, "Two distinct clusters projected to the same point on a split edge.", workSteps);
                        }

                        WaveVertex origStart = origSeg.Start;
                        WaveVertex origEnd = origSeg.End;
                        int eid = origSeg.InputEdgeId;
                        KillSegment(origSeg);

                        int k = sClusters.Count;
                        var subs = new WaveSegment[k + 1];
                        for (int m = 0; m <= k; ++m)
                            subs[m] = CreateSegment(eid);

                        subs[0].Start = origStart;
                        origStart.OutSeg = subs[0];

                        subs[k].End = origEnd;
                        origEnd.InSeg = subs[k];

                        for (int m = 0; m < k; ++m) {
                            sClusters[m].ExtraInSegs.Add(subs[m]);
                            sClusters[m].ExtraOutSegs.Add(subs[m + 1]);
                        }
                    }
                }

                // 6. Resolve each cluster via the Cyclic Fan Rule
                var newlyCreatedVerts = new List<WaveVertex>();
                var antiparallelQueue = new Queue<WaveVertex>();
                var sameEdgeMergeQueue = new Queue<WaveVertex>();
                var mergedSegments = new List<WaveSegment>();

                for (int ci = 0; ci < clusters.Count; ++ci) {
                    EventCluster c = clusters[ci];

                    // Close incident vertices and emit traced skeleton arcs
                    for (int vi = 0; vi < c.IncidentVerts.Count; ++vi) {
                        WaveVertex v = c.IncidentVerts[vi];
                        v.Alive = false;
                        AddArc(v.StartNodeId, c.NodeId, v.InSeg.InputEdgeId, v.OutSeg.InputEdgeId, isRidge: false, isTruncation: false);
                    }

                    // Kill collapsing segments
                    for (int si = 0; si < c.CollapsingSegs.Count; ++si)
                        KillSegment(c.CollapsingSegs[si]);

                    // Gather surviving incoming and outgoing segments around cluster c
                    var rays = new List<FanRay>(2 * c.IncidentVerts.Count + 2 * c.ExtraInSegs.Count);
                    var seenInSeg = new HashSet<int>();
                    var seenOutSeg = new HashSet<int>();

                    for (int vi = 0; vi < c.IncidentVerts.Count; ++vi) {
                        WaveVertex v = c.IncidentVerts[vi];
                        if (v.InSeg != null && v.InSeg.Alive && seenInSeg.Add(v.InSeg.Id))
                            rays.Add(new FanRay(v.InSeg, isIncoming: true));
                        if (v.OutSeg != null && v.OutSeg.Alive && seenOutSeg.Add(v.OutSeg.Id))
                            rays.Add(new FanRay(v.OutSeg, isIncoming: false));
                    }
                    for (int ei = 0; ei < c.ExtraInSegs.Count; ++ei) {
                        WaveSegment s = c.ExtraInSegs[ei];
                        if (s.Alive && seenInSeg.Add(s.Id))
                            rays.Add(new FanRay(s, isIncoming: true));
                    }
                    for (int ei = 0; ei < c.ExtraOutSegs.Count; ++ei) {
                        WaveSegment s = c.ExtraOutSegs[ei];
                        if (s.Alive && seenOutSeg.Add(s.Id))
                            rays.Add(new FanRay(s, isIncoming: false));
                    }

                    if (rays.Count == 0)
                        continue; // Complete local collapse (e.g., triangle or square collapsing to a point)

                    if (seenInSeg.Count != seenOutSeg.Count)
                        return StraightSkeleton2dResult.Failed(StraightSkeleton2dStatus.TopologyInvariantFailed, $"Cluster {c.ClusterId} has unbalanced surviving edges ({seenInSeg.Count} in vs {seenOutSeg.Count} out).", workSteps);

                    // Sort rays in exact CCW cyclic order; on exact ray tie place OUT immediately before IN (0-degree antiparallel interior)
                    bool duplicateSameKindRay = false;
                    rays.Sort((a, b) => {
                        if (a.Seg.Id == b.Seg.Id && a.IsIncoming == b.IsIncoming) return 0;
                        int cmp = CompareRayDirectionCCW(a.Seg.Plane, a.ReverseDir, b.Seg.Plane, b.ReverseDir);
                        if (cmp != 0) return cmp;
                        if (a.IsIncoming == b.IsIncoming) {
                            duplicateSameKindRay = true;
                            return a.Seg.Id.CompareTo(b.Seg.Id);
                        }
                        return a.IsIncoming ? 1 : -1; // OUT before IN
                    });
                    if (duplicateSameKindRay)
                        return StraightSkeleton2dResult.Failed(StraightSkeleton2dStatus.TopologyInvariantFailed, "Two surviving wavefront edges of the same orientation coincided on the same ray at an event cluster.", workSteps);

                    // Verify strict alternation OUT, IN, OUT, IN, ...
                    int rc = rays.Count;
                    for (int r = 0; r < rc; ++r) {
                        if (rays[r].IsIncoming == rays[(r + 1) % rc].IsIncoming)
                            return StraightSkeleton2dResult.Failed(StraightSkeleton2dStatus.TopologyInvariantFailed, "Surviving rays around an event cluster do not strictly alternate OUT/IN.", workSteps);
                    }

                    // Pair each OUT ray with the immediately following CCW IN ray
                    int startIdx = rays[0].IsIncoming ? 1 : 0;
                    for (int k = 0; k < rc; k += 2) {
                        FanRay rOut = rays[(startIdx + k) % rc];
                        FanRay rIn = rays[(startIdx + k + 1) % rc];
                        WaveSegment sIn = rIn.Seg;
                        WaveSegment sOut = rOut.Seg;

                        StraightSkeleton2dResult wireErr = WireNewCorner(
                            sIn, sOut, c.NodeId, c.Rep, newlyCreatedVerts, antiparallelQueue, sameEdgeMergeQueue);
                        if (wireErr != null) return wireErr;
                    }
                }

                // 7. Immediately resolve all same-edge collinear reunions and 0-degree antiparallel pairs (horizontal ridges) at time t*
                StraightSkeleton2dResult apErr = ResolveAntiparallelQueue(antiparallelQueue, sameEdgeMergeQueue, newlyCreatedVerts, mergedSegments);
                trackBatchEdgeChanges = false;
                if (apErr != null) return apErr;

                // 7b. Idea A: wake deferred split candidates on any input edge whose segments or endpoints changed at t*
                if (!WakeDeferredSplitsForChangedEdges()) {
                    if (budgetExceeded)
                        return StraightSkeleton2dResult.Failed(StraightSkeleton2dStatus.BudgetExceeded, $"Exceeded global work budget ({maxWorkSteps} steps).", workSteps);
                    return StraightSkeleton2dResult.Failed(StraightSkeleton2dStatus.UndecidableEvent, undecidableReason ?? "Wake-up of deferred split candidates exceeded precision budget.", workSteps);
                }

                // 8. Schedule edge events and reflex split events for all newly created alive vertices and merged segments
                var scheduledEdgeSegs = new HashSet<int>();
                for (int i = 0; i < mergedSegments.Count; ++i) {
                    WaveSegment seg = mergedSegments[i];
                    if (seg.Alive && scheduledEdgeSegs.Add(seg.Id)) {
                        if (!TryScheduleEdgeEvent(seg))
                            return StraightSkeleton2dResult.Failed(StraightSkeleton2dStatus.UndecidableEvent, undecidableReason ?? "Undecidable edge event after same-edge merge.", workSteps);
                    }
                }
                for (int i = 0; i < newlyCreatedVerts.Count; ++i) {
                    WaveVertex v = newlyCreatedVerts[i];
                    if (!v.Alive) continue;

                    if (v.InSeg != null && v.InSeg.Alive && scheduledEdgeSegs.Add(v.InSeg.Id)) {
                        if (!TryScheduleEdgeEvent(v.InSeg))
                            return StraightSkeleton2dResult.Failed(StraightSkeleton2dStatus.UndecidableEvent, undecidableReason ?? "Undecidable edge event after batch.", workSteps);
                    }
                    if (v.OutSeg != null && v.OutSeg.Alive && scheduledEdgeSegs.Add(v.OutSeg.Id)) {
                        if (!TryScheduleEdgeEvent(v.OutSeg))
                            return StraightSkeleton2dResult.Failed(StraightSkeleton2dStatus.UndecidableEvent, undecidableReason ?? "Undecidable edge event after batch.", workSteps);
                    }
                    if (v.IsReflex) {
                        if (!AdvanceAndScheduleNextSplit(v)) {
                            if (budgetExceeded)
                                return StraightSkeleton2dResult.Failed(StraightSkeleton2dStatus.BudgetExceeded, $"Exceeded global work budget ({maxWorkSteps} steps).", workSteps);
                            return StraightSkeleton2dResult.Failed(StraightSkeleton2dStatus.UndecidableEvent, undecidableReason ?? "Undecidable split event for new reflex vertex.", workSteps);
                        }
                    }
                }

                return null;
            }

            StraightSkeleton2dResult WireNewCorner(
                WaveSegment sIn, WaveSegment sOut,
                int nodeId, in EventTriple birthEvent,
                List<WaveVertex> newlyCreatedVerts,
                Queue<WaveVertex> antiparallelQueue,
                Queue<WaveVertex> sameEdgeMergeQueue)
            {
                WaveVertex newV = CreateVertex(nodeId);
                newV.InSeg = sIn;
                newV.OutSeg = sOut;
                newV.HasBirthEvent = true;
                newV.BirthEvent = birthEvent;
                sIn.End = newV;
                sOut.Start = newV;
                MarkInputEdgeChanged(sIn.InputEdgeId);
                MarkInputEdgeChanged(sOut.InputEdgeId);

                int dSign = Det2Sign(sIn.Plane, sOut.Plane);
                if (dSign != 0) {
                    newV.IsReflex = dSign < 0;
                    newlyCreatedVerts.Add(newV);
                    return null;
                }

                int dotSign = DotDirSign(sIn.Plane, sOut.Plane);
                if (dotSign < 0) {
                    newV.IsAntiparallel = true;
                    antiparallelQueue.Enqueue(newV);
                    return null;
                }

                // Mid-propagation 180-degree collinear merge (same direction, same supporting line).
                // Case 1: Two wavefront fragments of the same input edge (or already unified coplanar component)
                // reuniting after a reflex pocket vanished. No new vertical bisector arc is needed; merge sOut into sIn.
                if (sIn.InputEdgeId == sOut.InputEdgeId || FindCoplanar(sIn.InputEdgeId) == FindCoplanar(sOut.InputEdgeId)) {
                    sameEdgeMergeQueue.Enqueue(newV);
                    return null;
                }

                // Case 2: Two distinct collinear input edges meeting mid-propagation.
                // Prefer an exact dyadic vertical bisector plane when the along-edge projection is rational (P / Q);
                // otherwise unify their identical roof plane during propagation (Held & Palfrader 2016) and resolve
                // the exact perpendicular bisector chord post-propagation without altering any wavefront event (#3451).
                if (TryCreateExactRationalVerticalPlane(birthEvent, sOut.Plane, out RoofPlane piPerp)) {
                    newV.CollinearPlane = piPerp;
                    newlyCreatedVerts.Add(newV);
                    return null;
                }

                UnionCoplanar(sIn.InputEdgeId, sOut.InputEdgeId);
                if (deferredCuts == null) deferredCuts = new List<DeferredCollinearCut>(4);
                deferredCuts.Add(new DeferredCollinearCut(sIn.InputEdgeId, sOut.InputEdgeId, nodeId, birthEvent, sIn.Plane));
                sameEdgeMergeQueue.Enqueue(newV);
                return null;
            }

            /// <summary>
            /// Attempts to construct an exact <see cref="RoofPlane"/> vertical bisector at <paramref name="ev"/>
            /// perpendicular to <paramref name="edgePlane"/> whenever the along-edge projection of <paramref name="ev"/>
            /// simplifies to an exact rational <c>P / Q</c> within the operand bit cap.
            /// </summary>
            bool TryCreateExactRationalVerticalPlane(in EventTriple ev, RoofPlane edgePlane, out RoofPlane verticalPlane)
            {
                if (!StraightSkeleton2dKernel.TryCreateExactRationalVerticalPlane(
                        allPlanes.Count, ev, edgePlane, maxRadicalBits, out verticalPlane))
                    return false;
                allPlanes.Add(verticalPlane);
                return true;
            }

            StraightSkeleton2dResult ResolveAntiparallelQueue(
                Queue<WaveVertex> antiparallelQueue,
                Queue<WaveVertex> sameEdgeMergeQueue,
                List<WaveVertex> newlyCreatedVerts,
                List<WaveSegment> mergedSegments)
            {
                while (sameEdgeMergeQueue.Count > 0 || antiparallelQueue.Count > 0) {
                    // Drain same-edge collinear reunions first so segment pointers stay merged before antiparallel checks
                    while (sameEdgeMergeQueue.Count > 0) {
                        WaveVertex m = sameEdgeMergeQueue.Dequeue();
                        if (!m.Alive) continue;
                        WaveSegment msIn = m.InSeg;
                        WaveSegment msOut = m.OutSeg;
                        if (msIn == null || msOut == null || !msIn.Alive || !msOut.Alive || msIn.Id == msOut.Id)
                            return StraightSkeleton2dResult.Failed(StraightSkeleton2dStatus.TopologyInvariantFailed, "Same-edge collinear merge referenced an inactive or self-looping segment.", workSteps);
                        WaveVertex mw = msOut.End;
                        if (mw == null || mw == msIn.Start)
                            return StraightSkeleton2dResult.Failed(StraightSkeleton2dStatus.TopologyInvariantFailed, "Same-edge collinear merge formed a degenerate self-loop.", workSteps);
                        m.Alive = false;
                        msIn.End = mw;
                        mw.InSeg = msIn;
                        MarkInputEdgeChanged(msIn.InputEdgeId);
                        KillSegment(msOut);
                        mergedSegments.Add(msIn);
                    }

                    if (antiparallelQueue.Count == 0) break;

                    WaveVertex ap = antiparallelQueue.Dequeue();
                    if (!ap.Alive) continue;

                    WaveSegment sIn = ap.InSeg;
                    WaveSegment sOut = ap.OutSeg;
                    if (!sIn.Alive || !sOut.Alive)
                        return StraightSkeleton2dResult.Failed(StraightSkeleton2dStatus.TopologyInvariantFailed, "Antiparallel vertex references an inactive segment.", workSteps);

                    WaveVertex u = sIn.Start;
                    WaveVertex w = sOut.End;

                    // Case A: 2-edge antiparallel loop (u == w)
                    if (u == w) {
                        if (u == ap)
                            return StraightSkeleton2dResult.Failed(StraightSkeleton2dStatus.TopologyInvariantFailed, "Degenerate 1-vertex antiparallel self-loop.", workSteps);

                        int uNode;
                        if (u.IsAntiparallel) {
                            uNode = u.StartNodeId;
                        } else {
                            // Should not occur unless u was just created at t* without IsAntiparallel
                            return StraightSkeleton2dResult.Failed(StraightSkeleton2dStatus.TopologyInvariantFailed, "2-edge antiparallel loop has non-antiparallel opposite vertex.", workSteps);
                        }

                        // Horizontal ridge: leftFace = sOut gets (uNode -> apNode), rightFace = sIn gets (apNode -> uNode)
                        AddArc(uNode, ap.StartNodeId, sOut.InputEdgeId, sIn.InputEdgeId, isRidge: true, isTruncation: false);
                        ap.Alive = false;
                        u.Alive = false;
                        KillSegment(sIn);
                        KillSegment(sOut);
                        continue;
                    }

                    // Case B: compare distances from ap along ray +d_out to u(t*) and w(t*)
                    ExactSignResult cmp = CompareAntiparallelOppositeEndpoints(ap, sIn, u, sOut, w);
                    if (cmp == ExactSignResult.Undecidable)
                        return StraightSkeleton2dResult.Failed(StraightSkeleton2dStatus.UndecidableEvent, "Comparing opposite endpoints of an antiparallel collapse exceeded precision budget.", workSteps);

                    if (cmp == ExactSignResult.Negative) {
                        // u is closer to ap than w -> sIn is shorter and collapses completely into ridge (uNode -> apNode)
                        StraightSkeleton2dStatus farSt = TryResolveFarEndpointNode(u, sIn, sOut, ap.BirthEvent, isInEnd: true, out int uNode, out EventTriple uEvent, out string err);
                        if (farSt != StraightSkeleton2dStatus.Success)
                            return StraightSkeleton2dResult.Failed(farSt, err, workSteps);

                        AddArc(uNode, ap.StartNodeId, sOut.InputEdgeId, sIn.InputEdgeId, isRidge: true, isTruncation: false);
                        ap.Alive = false;
                        u.Alive = false;
                        KillSegment(sIn);

                        // Reconnect u.InSeg directly to sOut at uNode
                        WaveSegment prevSeg = u.InSeg;
                        if (prevSeg == null || !prevSeg.Alive)
                            return StraightSkeleton2dResult.Failed(StraightSkeleton2dStatus.TopologyInvariantFailed, "Antiparallel collapse found inactive predecessor segment.", workSteps);

                        StraightSkeleton2dResult wireErr = WireNewCorner(
                            prevSeg, sOut, uNode, uEvent, newlyCreatedVerts, antiparallelQueue, sameEdgeMergeQueue);
                        if (wireErr != null) return wireErr;
                    } else if (cmp == ExactSignResult.Positive) {
                        // w is closer to ap than u -> sOut is shorter and collapses completely into ridge (wNode -> apNode)
                        StraightSkeleton2dStatus farSt = TryResolveFarEndpointNode(w, sIn, sOut, ap.BirthEvent, isInEnd: false, out int wNode, out EventTriple wEvent, out string err);
                        if (farSt != StraightSkeleton2dStatus.Success)
                            return StraightSkeleton2dResult.Failed(farSt, err, workSteps);

                        AddArc(wNode, ap.StartNodeId, sOut.InputEdgeId, sIn.InputEdgeId, isRidge: true, isTruncation: false);
                        ap.Alive = false;
                        w.Alive = false;
                        KillSegment(sOut);

                        // Reconnect sIn directly to w.OutSeg at wNode
                        WaveSegment nextSeg = w.OutSeg;
                        if (nextSeg == null || !nextSeg.Alive)
                            return StraightSkeleton2dResult.Failed(StraightSkeleton2dStatus.TopologyInvariantFailed, "Antiparallel collapse found inactive successor segment.", workSteps);

                        StraightSkeleton2dResult wireErr = WireNewCorner(
                            sIn, nextSeg, wNode, wEvent, newlyCreatedVerts, antiparallelQueue, sameEdgeMergeQueue);
                        if (wireErr != null) return wireErr;
                    } else {
                        // Equal distance: u(t*) == w(t*) with u != w
                        // Both u and w meet at the exact same point at t*; both sIn and sOut collapse!
                        // Take the end point that already has its node at t*, so that both share it
                        bool viaW = w.IsAntiparallel;
                        if (!viaW && w.HasBirthEvent) {
                            ExactSignResult bornW = CompareEventTimes(w.BirthEvent, ap.BirthEvent, maxRadicalBits);
                            if (bornW == ExactSignResult.Undecidable)
                                return StraightSkeleton2dResult.Failed(StraightSkeleton2dStatus.UndecidableEvent, "Comparing equal-length antiparallel endpoint birth time exceeded precision budget.", workSteps);
                            viaW = bornW == ExactSignResult.Zero;
                        }
                        StraightSkeleton2dStatus farSt = TryResolveFarEndpointNode(viaW ? w : u, sIn, sOut, ap.BirthEvent, isInEnd: !viaW, out int meetNode, out EventTriple meetEvent, out string err);
                        if (farSt != StraightSkeleton2dStatus.Success)
                            return StraightSkeleton2dResult.Failed(farSt, err, workSteps);
                        if (viaW) {
                            ExactSignResult bornU = u.HasBirthEvent ? CompareEventTimes(u.BirthEvent, ap.BirthEvent, maxRadicalBits) : ExactSignResult.Negative;
                            if (bornU == ExactSignResult.Undecidable)
                                return StraightSkeleton2dResult.Failed(StraightSkeleton2dStatus.UndecidableEvent, "Comparing equal-length antiparallel endpoint birth time exceeded precision budget.", workSteps);
                            if (bornU != ExactSignResult.Zero)
                                AddArc(u.StartNodeId, meetNode, u.InSeg.InputEdgeId, u.OutSeg.InputEdgeId, isRidge: false, isTruncation: false);
                            else if (u.StartNodeId != meetNode)
                                return StraightSkeleton2dResult.Failed(StraightSkeleton2dStatus.TopologyInvariantFailed, "Antiparallel equal-length endpoints had mismatched simultaneous node IDs.", workSteps);
                        }

                        // Also close w's traced arc into meetNode if w was born earlier
                        bool wBornAtSameTime = false;
                        if (w.IsAntiparallel) {
                            wBornAtSameTime = true;
                        } else if (w.HasBirthEvent) {
                            ExactSignResult cmpW = CompareEventTimes(w.BirthEvent, ap.BirthEvent, maxRadicalBits);
                            if (cmpW == ExactSignResult.Undecidable)
                                return StraightSkeleton2dResult.Failed(StraightSkeleton2dStatus.UndecidableEvent, "Comparing equal-length antiparallel endpoint birth time exceeded precision budget.", workSteps);
                            wBornAtSameTime = cmpW == ExactSignResult.Zero;
                        }

                        if (!wBornAtSameTime) {
                            AddArc(w.StartNodeId, meetNode, sOut.InputEdgeId, w.OutSeg.InputEdgeId, isRidge: false, isTruncation: false);
                        } else if (w.StartNodeId != meetNode) {
                            return StraightSkeleton2dResult.Failed(StraightSkeleton2dStatus.TopologyInvariantFailed, "Antiparallel equal-length endpoints had mismatched simultaneous node IDs.", workSteps);
                        }

                        AddArc(meetNode, ap.StartNodeId, sOut.InputEdgeId, sIn.InputEdgeId, isRidge: true, isTruncation: false);
                        ap.Alive = false;
                        u.Alive = false;
                        w.Alive = false;
                        KillSegment(sIn);
                        KillSegment(sOut);

                        WaveSegment prevSeg = u.InSeg;
                        WaveSegment nextSeg = w.OutSeg;
                        if (prevSeg != null && prevSeg.Alive && nextSeg != null && nextSeg.Alive) {
                            if (prevSeg == nextSeg) {
                                // Degenerate 3rd segment vanished too
                                KillSegment(prevSeg);
                            } else {
                                StraightSkeleton2dResult wireErr = WireNewCorner(
                                    prevSeg, nextSeg, meetNode, meetEvent, newlyCreatedVerts, antiparallelQueue, sameEdgeMergeQueue);
                                if (wireErr != null) return wireErr;
                            }
                        }
                    }
                }
                return null;
            }

            ExactSignResult CompareAntiparallelOppositeEndpoints(
                WaveVertex ap, WaveSegment sIn, WaveVertex u, WaveSegment sOut, WaveVertex w)
            {
                bool uAtEvent = u.IsAntiparallel;
                bool wAtEvent = w.IsAntiparallel;

                if (uAtEvent && wAtEvent)
                    return CompareEventPointsAlongEdge(u.BirthEvent, w.BirthEvent, sOut.Plane, maxRadicalBits);

                if (uAtEvent && !wAtEvent) {
                    // Compare known point u.BirthEvent against w = (sOut, w.PlaneForInSegEnd()) along +d_out:
                    // u is before w iff Sign(Pi_q(u)) * Det2(sOut, q) > 0  =>  (u - w).d_out < 0
                    RoofPlane q = w.PlaneForInSegEnd();
                    int d = Det2Sign(sOut.Plane, q);
                    if (d == 0) return ExactSignResult.Undecidable;
                    ExactSignResult eval = EvaluatePlaneAtEvent(q, u.BirthEvent, maxRadicalBits);
                    if (eval == ExactSignResult.Undecidable) return ExactSignResult.Undecidable;
                    int s = (int)eval * d;
                    return s > 0 ? ExactSignResult.Negative : s < 0 ? ExactSignResult.Positive : ExactSignResult.Zero;
                }

                if (!uAtEvent && wAtEvent) {
                    // Compare u = (p, sIn) against known point w.BirthEvent along +d_out = -d_in:
                    // w is before u (along +d_out, i.e., closer to ap than u along -d_in)
                    // <=> w is strictly AFTER u along +d_in
                    // <=> Sign(Pi_p(w)) * Det2(p, sIn) > 0  =>  (u - w).d_out > 0!
                    RoofPlane p = u.PlaneForOutSegStart();
                    int d = Det2Sign(p, sIn.Plane);
                    if (d == 0) return ExactSignResult.Undecidable;
                    ExactSignResult eval = EvaluatePlaneAtEvent(p, w.BirthEvent, maxRadicalBits);
                    if (eval == ExactSignResult.Undecidable) return ExactSignResult.Undecidable;
                    int s = (int)eval * d;
                    return s > 0 ? ExactSignResult.Positive : s < 0 ? ExactSignResult.Negative : ExactSignResult.Zero;
                }

                return CompareAntiparallelEndpointsAtEventTime(
                    u.PlaneForOutSegStart(), sIn.Plane,
                    sOut.Plane, w.PlaneForInSegEnd(),
                    ap.BirthEvent, maxRadicalBits);
            }

            StraightSkeleton2dStatus TryResolveFarEndpointNode(
                WaveVertex farVert,
                WaveSegment sIn, WaveSegment sOut,
                in EventTriple tEvent,
                bool isInEnd,
                out int nodeId,
                out EventTriple farEvent,
                out string error)
            {
                nodeId = -1;
                farEvent = default(EventTriple);
                error = null;

                // If farVert was ALREADY born at exact time t*, reuse its exact node and BirthEvent (no zero-length arc!)
                if (farVert.HasBirthEvent) {
                    ExactSignResult cmpBirth = CompareEventTimes(farVert.BirthEvent, tEvent, maxRadicalBits);
                    if (cmpBirth == ExactSignResult.Undecidable) {
                        error = "Comparing far endpoint birth time to antiparallel collapse time exceeded precision budget.";
                        return StraightSkeleton2dStatus.UndecidableEvent;
                    }
                    if (cmpBirth == ExactSignResult.Zero) {
                        nodeId = farVert.StartNodeId;
                        farEvent = farVert.BirthEvent;
                        return StraightSkeleton2dStatus.Success;
                    }
                }

                // farVert was moving before t*: compute exact 3-plane intersection (farPlane, sIn, sOut) at t*
                RoofPlane farPlane = isInEnd ? farVert.PlaneForOutSegStart() : farVert.PlaneForInSegEnd();
                ExactSignResult mSign = TryCreateEventTriple(farPlane, sIn.Plane, sOut.Plane, maxRadicalBits, out farEvent);
                if (mSign == ExactSignResult.Undecidable) {
                    error = "Exact 3-plane intersection for antiparallel ridge far endpoint exceeded precision budget.";
                    return StraightSkeleton2dStatus.UndecidableEvent;
                }
                if (mSign == ExactSignResult.Zero) {
                    error = "Antiparallel ridge far endpoint planes are parallel/degenerate.";
                    return StraightSkeleton2dStatus.TopologyInvariantFailed;
                }

                if (!TryRoundEventPosition(farEvent, frame, maxRadicalBits, out Vector2d worldPos, out double worldTime)) {
                    error = "Failed to round antiparallel ridge far endpoint coordinates.";
                    return StraightSkeleton2dStatus.RoundingFailed;
                }

                nodeId = AddEventNode(worldPos, worldTime, farEvent);
                AddArc(farVert.StartNodeId, nodeId, farVert.InSeg.InputEdgeId, farVert.OutSeg.InputEdgeId, isRidge: false, isTruncation: false);
                return StraightSkeleton2dStatus.Success;
            }

            // =========================================================================
            // Phase 3: Optional Bevel Truncation at MaxTime
            // =========================================================================

            StraightSkeleton2dResult FreezeAtMaxTime()
            {
                for (int i = 0; i < allVertices.Count; ++i) {
                    WaveVertex v = allVertices[i];
                    if (!v.Alive) continue;

                    RoofPlane pA = v.PlaneForOutSegStart();
                    RoofPlane pB = v.OutSeg.Plane;
                    if (!TryRoundVertexAtTime(pA, pB, maxTimeNorm, frame, maxRadicalBits, out Vector2d worldPos))
                        return StraightSkeleton2dResult.Failed(StraightSkeleton2dStatus.RoundingFailed, "Failed to round bevel truncation vertex at MaxTime.", workSteps);

                    int tid = AddTruncationNode(worldPos, maxTimeWorld, pA, pB, maxTimeNorm);
                    v.TruncNodeId = tid;
                    AddArc(v.StartNodeId, tid, v.InSeg.InputEdgeId, v.OutSeg.InputEdgeId, isRidge: false, isTruncation: false);
                }

                for (int i = 0; i < allSegments.Count; ++i) {
                    WaveSegment seg = allSegments[i];
                    if (!seg.Alive) continue;
                    if (seg.Start.TruncNodeId < 0 || seg.End.TruncNodeId < 0)
                        return StraightSkeleton2dResult.Failed(StraightSkeleton2dStatus.TopologyInvariantFailed, "Active truncation segment missing endpoint node.", workSteps);
                    // Active segment runs Start -> End (flat top on left, roof face on right -> reversed half-edge for face)
                    AddArc(seg.Start.TruncNodeId, seg.End.TruncNodeId, leftFace: -1, rightFace: seg.InputEdgeId, isRidge: false, isTruncation: true);
                }

                return null;
            }

            // =========================================================================
            // Phase 3b: Exact Post-Propagation Chord Split for Irrational Collinear Merges (#3451)
            // =========================================================================

            readonly struct DirectedNodePair : IEquatable<DirectedNodePair>
            {
                public readonly int U;
                public readonly int V;
                public DirectedNodePair(int u, int v) { U = u; V = v; }
                public bool Equals(DirectedNodePair other) => U == other.U && V == other.V;
                public override bool Equals(object obj) => obj is DirectedNodePair o && Equals(o);
                public override int GetHashCode() => unchecked((U * 397) ^ V);
            }

            sealed class ArcSplitRecord
            {
                public int NodeId;
                public readonly CutHitExact Hit;
                public readonly int GroupId;
                public readonly int ChordIndex;

                public ArcSplitRecord(int nodeId, in CutHitExact hit, int groupId, int chordIndex)
                {
                    NodeId = nodeId;
                    Hit = hit;
                    GroupId = groupId;
                    ChordIndex = chordIndex;
                }
            }

            struct ResolvedChord
            {
                public int StartNode;
                public int EndNode;
                public int LeftFace;
                public int RightFace;
            }

            readonly struct UnionHalfEdge
            {
                public readonly int From;
                public readonly int To;
                public readonly int ArcIndex;   // -1 for input boundary edge, >= 0 for arc index
                public readonly bool IsForward; // true if arc runs From -> To (LeftFace side), false if To -> From (RightFace side)
                public readonly int OtherFace;  // -1 for truncation or input edge
                public readonly bool IsTruncation;

                public UnionHalfEdge(int from, int to, int arcIndex, bool isForward, int otherFace, bool isTruncation)
                {
                    From = from;
                    To = to;
                    ArcIndex = arcIndex;
                    IsForward = isForward;
                    OtherFace = otherFace;
                    IsTruncation = isTruncation;
                }
            }

            bool TryMaterializeNodeRef(int nodeId, Dictionary<int, ExactNodeRef> cache, out ExactNodeRef result)
            {
                if (cache.TryGetValue(nodeId, out result))
                    return true;
                CompactNodeRef cr = nodeRefs[nodeId];
                if (cr.Kind == ExactNodeKind.Input) {
                    result = ExactNodeRef.FromInput(new Vector2d(cr.X, cr.Y));
                } else if (cr.Kind == ExactNodeKind.Truncation) {
                    result = ExactNodeRef.FromTruncation(allPlanes[cr.PlaneA], allPlanes[cr.PlaneB], cr.X);
                } else {
                    ExactSignResult ms = TryCreateEventTriple(
                        allPlanes[cr.PlaneA], allPlanes[cr.PlaneB], allPlanes[cr.PlaneC],
                        maxRadicalBits, out EventTriple ev, computeXY: true);
                    if (ms == ExactSignResult.Undecidable || ms == ExactSignResult.Zero) {
                        result = default(ExactNodeRef);
                        return false;
                    }
                    result = ExactNodeRef.FromEvent(ev);
                }
                cache[nodeId] = result;
                return true;
            }

            StraightSkeleton2dResult ResolveDeferredCollinearCuts(List<int[]> truncLoops)
            {
                // Lazily materialized ExactNodeRefs for nodes participating in coplanar union boundaries
                var exactNodeCache = new Dictionary<int, ExactNodeRef>(deferredCuts.Count * 8);

                // Group deferred cuts and input edges by canonical coplanar root g in ascending order (deterministic)
                var cutsByGroup = new Dictionary<int, List<DeferredCollinearCut>>();
                var edgesByGroup = new Dictionary<int, List<int>>();
                var activeGroups = new List<int>();
                for (int i = 0; i < deferredCuts.Count; ++i) {
                    DeferredCollinearCut dc = deferredCuts[i];
                    int g = FindCoplanar(dc.LeftInputEdgeId);
                    if (!cutsByGroup.TryGetValue(g, out List<DeferredCollinearCut> list)) {
                        list = new List<DeferredCollinearCut>(2);
                        cutsByGroup[g] = list;
                        edgesByGroup[g] = new List<int>(2);
                        activeGroups.Add(g);
                    }
                    list.Add(dc);
                }
                activeGroups.Sort();
                for (int e = 0; e < totalInputEdges; ++e) {
                    int g = FindCoplanar(e);
                    if (edgesByGroup.TryGetValue(g, out List<int> elist))
                        elist.Add(e);
                }

                var resolvedChordsByGroup = new Dictionary<int, List<ResolvedChord>>(activeGroups.Count);
                var preExistingInternalArcs = new HashSet<int>();
                var preExistingChordsByGroup = new Dictionary<int, List<(int U, int V)>>();
                var splitsByArc = new Dictionary<int, List<ArcSplitRecord>>();

                // 1. For each active coplanar group, trace its outer union boundary cycle on original arcs
                //    and locate the exact first exit hit q* along sigma = sigma(p*) strictly above t(p*).
                for (int gi = 0; gi < activeGroups.Count; ++gi) {
                    int g = activeGroups[gi];
                    List<int> groupEdges = edgesByGroup[g];
                    List<DeferredCollinearCut> groupCuts = cutsByGroup[g];
                    var groupPreChords = new List<(int U, int V)>();

                    if (!TryTraceUnionBoundaryCycle(g, groupEdges, arcs, out List<UnionHalfEdge> boundary, groupPreChords, preExistingInternalArcs, out string traceErr))
                        return StraightSkeleton2dResult.Failed(StraightSkeleton2dStatus.TopologyInvariantFailed, traceErr, workSteps);
                    preExistingChordsByGroup[g] = groupPreChords;

                    int bn = boundary.Count;
                    var groupChords = new List<ResolvedChord>(groupCuts.Count);
                    resolvedChordsByGroup[g] = groupChords;

                    for (int ci = 0; ci < groupCuts.Count; ++ci) {
                        DeferredCollinearCut cut = groupCuts[ci];

                        // Cache exact along-edge comparison sign(sigma(v) - sigma(cut)) for every vertex on the union boundary
                        var sigmaCache = new Dictionary<int, ExactSignResult>(bn);
                        for (int bi = 0; bi < bn; ++bi) {
                            if (++workSteps > maxWorkSteps)
                                return StraightSkeleton2dResult.Failed(StraightSkeleton2dStatus.BudgetExceeded, $"Exceeded global work budget ({maxWorkSteps} steps) during collinear cut resolution.", workSteps);
                            int nid = boundary[bi].From;
                            if (!sigmaCache.ContainsKey(nid)) {
                                if (nid == cut.MergeNodeId) {
                                    sigmaCache[nid] = ExactSignResult.Zero;
                                } else {
                                    if (!TryMaterializeNodeRef(nid, exactNodeCache, out ExactNodeRef nRef))
                                        return StraightSkeleton2dResult.Failed(StraightSkeleton2dStatus.UndecidableEvent, "Reconstructing exact union-face boundary node exceeded radical precision budget.", workSteps);
                                    ExactSignResult s = CompareExactNodeAlongEdge(nRef, cut.MergeEvent, cut.EdgePlane, maxRadicalBits);
                                    if (s == ExactSignResult.Undecidable)
                                        return StraightSkeleton2dResult.Failed(StraightSkeleton2dStatus.UndecidableEvent, "Comparing union-face vertex along collinear cut ray exceeded radical precision budget.", workSteps);
                                    sigmaCache[nid] = s;
                                }
                            }
                        }

                        bool hasBest = false;
                        bool bestIsExistingVertex = false;
                        int bestVertexNodeId = -1;
                        int bestArcIdx = -1;
                        CutHitExact bestHit = default(CutHitExact);

                        for (int bi = 0; bi < bn; ++bi) {
                            UnionHalfEdge edge = boundary[bi];
                            int u = edge.From;
                            int v = edge.To;
                            ExactSignResult sU = sigmaCache[u];
                            ExactSignResult sV = sigmaCache[v];

                            // Case A: Existing boundary vertex hit at v (sigma(v) == sigma(cut), t(v) > t(cut)),
                            // including upper crossings (+, -), vertical-edge junctions, and side-grazing pinches
                            // (+, +) or (-, -) where one of the merged collinear edges collapses to zero length at sigma*.
                            // Bottom-pinch pocket closures (-, +) are excluded (an exit must strictly precede them).
                            if (sV == ExactSignResult.Zero && v != cut.MergeNodeId) {
                                UnionHalfEdge nextEdge = boundary[(bi + 1) % bn];
                                ExactSignResult sW = sigmaCache[nextEdge.To];
                                bool isUpperOrGrazingVertex =
                                    !(sU == ExactSignResult.Negative && sW == ExactSignResult.Positive);
                                if (isUpperOrGrazingVertex) {
                                    if (!TryMaterializeNodeRef(v, exactNodeCache, out ExactNodeRef vRef))
                                        return StraightSkeleton2dResult.Failed(StraightSkeleton2dStatus.UndecidableEvent, "Reconstructing exact union-face vertex exceeded radical precision budget.", workSteps);
                                    ExactSignResult cmpTime = CompareExactNodeTimeToEvent(vRef, cut.MergeEvent, maxRadicalBits);
                                    if (cmpTime == ExactSignResult.Undecidable)
                                        return StraightSkeleton2dResult.Failed(StraightSkeleton2dStatus.UndecidableEvent, "Comparing union-face vertex time to collinear merge exceeded radical precision budget.", workSteps);
                                    if (cmpTime == ExactSignResult.Positive) {
                                        bool isEarlier;
                                        if (!hasBest) {
                                            isEarlier = true;
                                        } else if (bestIsExistingVertex) {
                                            if (bestVertexNodeId == v) {
                                                isEarlier = false;
                                            } else {
                                                if (!TryMaterializeNodeRef(bestVertexNodeId, exactNodeCache, out ExactNodeRef bestVRef))
                                                    return StraightSkeleton2dResult.Failed(StraightSkeleton2dStatus.UndecidableEvent, "Reconstructing exact union-face vertex exceeded radical precision budget.", workSteps);
                                                ExactSignResult c = CompareExactNodesTime(vRef, bestVRef);
                                                if (c == ExactSignResult.Undecidable)
                                                    return StraightSkeleton2dResult.Failed(StraightSkeleton2dStatus.UndecidableEvent, "Comparing collinear cut vertex hit times exceeded radical precision budget.", workSteps);
                                                isEarlier = c == ExactSignResult.Negative;
                                            }
                                        } else {
                                            ExactSignResult c = CompareCutHitToNodeTime(bestHit, vRef, maxRadicalBits);
                                            if (c == ExactSignResult.Undecidable)
                                                return StraightSkeleton2dResult.Failed(StraightSkeleton2dStatus.UndecidableEvent, "Comparing collinear cut hit times exceeded radical precision budget.", workSteps);
                                            // Prefer existing vertex on exact tie (c >= 0 means bestHit >= v)
                                            isEarlier = c != ExactSignResult.Negative;
                                        }
                                        if (isEarlier) {
                                            hasBest = true;
                                            bestIsExistingVertex = true;
                                            bestVertexNodeId = v;
                                            bestArcIdx = -1;
                                        }
                                    }
                                }
                            }

                            // Case B: Strict upper-boundary edge crossing (right-to-left: sigma(u) > sigma* > sigma(v))
                            if (edge.ArcIndex >= 0 && sU == ExactSignResult.Positive && sV == ExactSignResult.Negative) {
                                RoofPlane otherPlane = edge.IsTruncation ? null : inputEdges[edge.OtherFace].Plane;
                                if (!TryCreateCutHitOnArc(cut.MergeEvent, cut.EdgePlane, otherPlane, edge.IsTruncation, maxTimeNorm, maxRadicalBits, out CutHitExact candHit, out bool hitUndec)) {
                                    if (hitUndec)
                                        return StraightSkeleton2dResult.Failed(StraightSkeleton2dStatus.UndecidableEvent, "Computing exact collinear cut intersection exceeded radical precision budget.", workSteps);
                                    continue;
                                }

                                bool isEarlier;
                                if (!hasBest) {
                                    isEarlier = true;
                                } else if (bestIsExistingVertex) {
                                    if (!TryMaterializeNodeRef(bestVertexNodeId, exactNodeCache, out ExactNodeRef bestVRef))
                                        return StraightSkeleton2dResult.Failed(StraightSkeleton2dStatus.UndecidableEvent, "Reconstructing exact union-face vertex exceeded radical precision budget.", workSteps);
                                    ExactSignResult c = CompareCutHitToNodeTime(candHit, bestVRef, maxRadicalBits);
                                    if (c == ExactSignResult.Undecidable)
                                        return StraightSkeleton2dResult.Failed(StraightSkeleton2dStatus.UndecidableEvent, "Comparing collinear cut hit to vertex time exceeded radical precision budget.", workSteps);
                                    isEarlier = c == ExactSignResult.Negative;
                                } else {
                                    ExactSignResult c = CompareCutHitTimes(candHit, bestHit, maxRadicalBits);
                                    if (c == ExactSignResult.Undecidable)
                                        return StraightSkeleton2dResult.Failed(StraightSkeleton2dStatus.UndecidableEvent, "Comparing two collinear cut hit times exceeded radical precision budget.", workSteps);
                                    isEarlier = c == ExactSignResult.Negative;
                                }
                                if (isEarlier) {
                                    hasBest = true;
                                    bestIsExistingVertex = false;
                                    bestVertexNodeId = -1;
                                    bestArcIdx = edge.ArcIndex;
                                    bestHit = candHit;
                                }
                            }
                        }

                        if (!hasBest)
                            return StraightSkeleton2dResult.Failed(StraightSkeleton2dStatus.TopologyInvariantFailed, $"Could not locate an upper boundary exit hit for collinear merge node {cut.MergeNodeId}.", workSteps);

                        int qNodeId;
                        int chordIdx = groupChords.Count;
                        if (bestIsExistingVertex) {
                            qNodeId = bestVertexNodeId;
                        } else {
                            qNodeId = -1; // assigned after exact hit sorting and deduplication in step 2
                            if (!splitsByArc.TryGetValue(bestArcIdx, out List<ArcSplitRecord> sList)) {
                                sList = new List<ArcSplitRecord>(2);
                                splitsByArc[bestArcIdx] = sList;
                            }
                            sList.Add(new ArcSplitRecord(-1, bestHit, g, chordIdx));
                        }

                        groupChords.Add(new ResolvedChord {
                            StartNode = cut.MergeNodeId,
                            EndNode = qNodeId,
                            LeftFace = -1,
                            RightFace = -1
                        });
                    }
                }

                // 2. Globally subdivide every hit arc on BOTH sides (and splice into TruncationLoops) in canonical arc order
                var subdividedArcs = new List<StraightSkeleton2dArc>(arcs.Count + deferredCuts.Count);
                var truncEdgeSplits = new Dictionary<DirectedNodePair, List<int>>();

                for (int ai = 0; ai < arcs.Count; ++ai) {
                    StraightSkeleton2dArc a = arcs[ai];
                    if (preExistingInternalArcs.Contains(ai)) continue;

                    if (!splitsByArc.TryGetValue(ai, out List<ArcSplitRecord> sList) || sList.Count == 0) {
                        subdividedArcs.Add(new StraightSkeleton2dArc(subdividedArcs.Count, a.StartNode, a.EndNode, a.LeftFace, a.RightFace, a.IsRidge, a.IsTruncationEdge));
                        continue;
                    }

                    bool isHorizontal = a.IsTruncationEdge || a.IsRidge;
                    RoofPlane dirPlane = isHorizontal ? inputEdges[a.RightFace].Plane : null;
                    int arcDirSign = 1;
                    if (isHorizontal) {
                        if (!TryMaterializeNodeRef(a.EndNode, exactNodeCache, out ExactNodeRef endRef) ||
                            !TryMaterializeNodeRef(a.StartNode, exactNodeCache, out ExactNodeRef startRef))
                            return StraightSkeleton2dResult.Failed(StraightSkeleton2dStatus.UndecidableEvent, "Reconstructing horizontal arc endpoints during collinear cut subdivision exceeded radical precision budget.", workSteps);
                        ExactSignResult ds = CompareExactNodesAlongEdge(endRef, startRef, dirPlane, maxRadicalBits);
                        if (ds == ExactSignResult.Undecidable)
                            return StraightSkeleton2dResult.Failed(StraightSkeleton2dStatus.UndecidableEvent, "Determining horizontal arc orientation during collinear cut subdivision exceeded radical precision budget.", workSteps);
                        if (ds == ExactSignResult.Zero)
                            return StraightSkeleton2dResult.Failed(StraightSkeleton2dStatus.TopologyInvariantFailed, "Zero-length horizontal arc encountered during collinear cut subdivision.", workSteps);
                        arcDirSign = (int)ds;
                    }

                    // Deterministic exact insertion sort along a.StartNode -> a.EndNode
                    for (int i = 1; i < sList.Count; ++i) {
                        ArcSplitRecord key = sList[i];
                        int j = i - 1;
                        while (j >= 0) {
                            ExactSignResult cmp;
                            if (isHorizontal) {
                                cmp = CompareEventPointsAlongEdge(sList[j].Hit.CutEvent, key.Hit.CutEvent, dirPlane, maxRadicalBits);
                                if (cmp != ExactSignResult.Undecidable && arcDirSign < 0)
                                    cmp = cmp == ExactSignResult.Positive ? ExactSignResult.Negative : cmp == ExactSignResult.Negative ? ExactSignResult.Positive : ExactSignResult.Zero;
                            } else {
                                cmp = CompareCutHitTimes(sList[j].Hit, key.Hit, maxRadicalBits);
                            }
                            if (cmp == ExactSignResult.Undecidable)
                                return StraightSkeleton2dResult.Failed(StraightSkeleton2dStatus.UndecidableEvent, "Sorting multiple collinear cut hits along a shared arc exceeded radical precision budget.", workSteps);
                            if (cmp == ExactSignResult.Positive) {
                                sList[j + 1] = sList[j];
                                j--;
                            } else {
                                break;
                            }
                        }
                        sList[j + 1] = key;
                    }

                    // Deduplicate any exact coincident hits along the same arc and allocate each distinct node once
                    var splitNodeChain = new List<int>(sList.Count);
                    for (int i = 0; i < sList.Count; ++i) {
                        int assignedNodeId;
                        if (i > 0) {
                            ExactSignResult cmpPrev = isHorizontal
                                ? CompareEventPointsAlongEdge(sList[i - 1].Hit.CutEvent, sList[i].Hit.CutEvent, dirPlane, maxRadicalBits)
                                : CompareCutHitTimes(sList[i - 1].Hit, sList[i].Hit, maxRadicalBits);
                            if (cmpPrev == ExactSignResult.Undecidable)
                                return StraightSkeleton2dResult.Failed(StraightSkeleton2dStatus.UndecidableEvent, "Deduplicating collinear cut hits exceeded radical precision budget.", workSteps);
                            if (cmpPrev == ExactSignResult.Zero) {
                                assignedNodeId = splitNodeChain[splitNodeChain.Count - 1];
                                sList[i].NodeId = assignedNodeId;
                                List<ResolvedChord> gChordsDup = resolvedChordsByGroup[sList[i].GroupId];
                                ResolvedChord chDup = gChordsDup[sList[i].ChordIndex];
                                chDup.EndNode = assignedNodeId;
                                gChordsDup[sList[i].ChordIndex] = chDup;
                                continue;
                            }
                        }

                        if (!TryRoundCutHitPosition(sList[i].Hit, frame, maxTimeWorld, maxRadicalBits, out Vector2d qPos, out double qTime))
                            return StraightSkeleton2dResult.Failed(StraightSkeleton2dStatus.RoundingFailed, "Failed to round exact collinear cut hit coordinates.", workSteps);
                        assignedNodeId = AddCutHitNode(qPos, qTime);
                        sList[i].NodeId = assignedNodeId;
                        List<ResolvedChord> gChords = resolvedChordsByGroup[sList[i].GroupId];
                        ResolvedChord ch = gChords[sList[i].ChordIndex];
                        ch.EndNode = assignedNodeId;
                        gChords[sList[i].ChordIndex] = ch;
                        splitNodeChain.Add(assignedNodeId);
                    }

                    int prevNode = a.StartNode;
                    for (int i = 0; i < splitNodeChain.Count; ++i) {
                        int curNode = splitNodeChain[i];
                        subdividedArcs.Add(new StraightSkeleton2dArc(subdividedArcs.Count, prevNode, curNode, a.LeftFace, a.RightFace, a.IsRidge, a.IsTruncationEdge));
                        prevNode = curNode;
                    }
                    subdividedArcs.Add(new StraightSkeleton2dArc(subdividedArcs.Count, prevNode, a.EndNode, a.LeftFace, a.RightFace, a.IsRidge, a.IsTruncationEdge));

                    if (a.IsTruncationEdge)
                        truncEdgeSplits[new DirectedNodePair(a.StartNode, a.EndNode)] = splitNodeChain;
                }

                // Splice split nodes into matching truncation loops so flat-top cap shares every vertex (zero T-junctions)
                if (truncEdgeSplits.Count > 0) {
                    for (int li = 0; li < truncLoops.Count; ++li) {
                        int[] oldLoop = truncLoops[li];
                        var expanded = new List<int>(oldLoop.Length + 4);
                        for (int k = 0; k < oldLoop.Length; ++k) {
                            int u = oldLoop[k];
                            int v = oldLoop[(k + 1) % oldLoop.Length];
                            expanded.Add(u);
                            if (truncEdgeSplits.TryGetValue(new DirectedNodePair(u, v), out List<int> mids)) {
                                for (int mi = 0; mi < mids.Count; ++mi)
                                    expanded.Add(mids[mi]);
                            }
                        }
                        truncLoops[li] = expanded.ToArray();
                    }
                }

                // 3. Split each active coplanar union face cycle along its vertical chords and relabel incident arc faces
                var newLeftFace = new int[subdividedArcs.Count];
                var newRightFace = new int[subdividedArcs.Count];
                for (int i = 0; i < subdividedArcs.Count; ++i) {
                    newLeftFace[i] = subdividedArcs[i].LeftFace;
                    newRightFace[i] = subdividedArcs[i].RightFace;
                }

                var finalChordArcs = new List<StraightSkeleton2dArc>(deferredCuts.Count);

                for (int gi = 0; gi < activeGroups.Count; ++gi) {
                    int g = activeGroups[gi];
                    List<int> groupEdges = edgesByGroup[g];
                    List<ResolvedChord> groupChords = resolvedChordsByGroup[g];
                    List<(int U, int V)> preChords = preExistingChordsByGroup[g];

                    if (!TryTraceUnionBoundaryCycle(g, groupEdges, subdividedArcs, out List<UnionHalfEdge> subBoundary, null, null, out string subErr))
                        return StraightSkeleton2dResult.Failed(StraightSkeleton2dStatus.TopologyInvariantFailed, subErr, workSteps);

                    // EdgeTag >= 0: index into subBoundary; EdgeTag <= -1: encoded chord -(2*ci+1) fwd, -(2*ci+2) rev
                    var initialCycle = new List<(int From, int To, int Tag)>(subBoundary.Count);
                    for (int bi = 0; bi < subBoundary.Count; ++bi)
                        initialCycle.Add((subBoundary[bi].From, subBoundary[bi].To, bi));

                    for (int pi = 0; pi < preChords.Count; ++pi) {
                        groupChords.Add(new ResolvedChord {
                            StartNode = preChords[pi].U,
                            EndNode = preChords[pi].V,
                            LeftFace = -1,
                            RightFace = -1
                        });
                    }

                    var activeCycles = new List<List<(int From, int To, int Tag)>> { initialCycle };
                    for (int ci = 0; ci < groupChords.Count; ++ci) {
                        ResolvedChord ch = groupChords[ci];
                        int p = ch.StartNode, q = ch.EndNode;
                        if (p == q)
                            return StraightSkeleton2dResult.Failed(StraightSkeleton2dStatus.TopologyInvariantFailed, "Collinear cut collapsed to a zero-length chord.", workSteps);

                        int targetIdx = -1, idxP = -1, idxQ = -1;
                        for (int cyi = 0; cyi < activeCycles.Count; ++cyi) {
                            List<(int From, int To, int Tag)> cy = activeCycles[cyi];
                            int fp = -1, fq = -1;
                            for (int k = 0; k < cy.Count; ++k) {
                                if (cy[k].From == p) fp = k;
                                if (cy[k].From == q) fq = k;
                            }
                            if (fp >= 0 && fq >= 0 && fp != fq) {
                                targetIdx = cyi;
                                idxP = fp;
                                idxQ = fq;
                                break;
                            }
                        }
                        if (targetIdx < 0)
                            return StraightSkeleton2dResult.Failed(StraightSkeleton2dStatus.TopologyInvariantFailed, $"Could not locate active union cycle containing collinear chord ({p} -> {q}).", workSteps);

                        List<(int From, int To, int Tag)> orig = activeCycles[targetIdx];
                        int m = orig.Count;
                        int fwdTag = -(2 * ci + 1);
                        int revTag = -(2 * ci + 2);

                        var cy1 = new List<(int From, int To, int Tag)>();
                        for (int k = idxQ; k != idxP; k = (k + 1) % m)
                            cy1.Add(orig[k]);
                        cy1.Add((p, q, fwdTag));

                        var cy2 = new List<(int From, int To, int Tag)>();
                        for (int k = idxP; k != idxQ; k = (k + 1) % m)
                            cy2.Add(orig[k]);
                        cy2.Add((q, p, revTag));

                        activeCycles[targetIdx] = cy1;
                        activeCycles.Add(cy2);
                    }

                    if (activeCycles.Count != groupEdges.Count)
                        return StraightSkeleton2dResult.Failed(StraightSkeleton2dStatus.TopologyInvariantFailed, $"Collinear union split produced {activeCycles.Count} cycles for {groupEdges.Count} input edges.", workSteps);

                    // Match each resulting cycle to its unique input edge in groupEdges
                    var inputEdgeByNodes = new Dictionary<DirectedNodePair, int>(groupEdges.Count);
                    for (int ei = 0; ei < groupEdges.Count; ++ei) {
                        int eid = groupEdges[ei];
                        inputEdgeByNodes[new DirectedNodePair(inputEdges[eid].StartNodeId, inputEdges[eid].EndNodeId)] = eid;
                    }

                    var assignedEdges = new HashSet<int>();
                    for (int cyi = 0; cyi < activeCycles.Count; ++cyi) {
                        List<(int From, int To, int Tag)> cy = activeCycles[cyi];
                        int owner = -1;
                        for (int k = 0; k < cy.Count; ++k) {
                            if (inputEdgeByNodes.TryGetValue(new DirectedNodePair(cy[k].From, cy[k].To), out int foundE)) {
                                if (owner >= 0 && owner != foundE)
                                    return StraightSkeleton2dResult.Failed(StraightSkeleton2dStatus.TopologyInvariantFailed, "Split collinear face cycle owns more than one input edge.", workSteps);
                                owner = foundE;
                            }
                        }
                        if (owner < 0 || !assignedEdges.Add(owner))
                            return StraightSkeleton2dResult.Failed(StraightSkeleton2dStatus.TopologyInvariantFailed, "Split collinear face cycle failed unique input-edge assignment.", workSteps);

                        for (int k = 0; k < cy.Count; ++k) {
                            int tag = cy[k].Tag;
                            if (tag >= 0) {
                                UnionHalfEdge uhe = subBoundary[tag];
                                if (uhe.ArcIndex >= 0) {
                                    if (uhe.IsForward) newLeftFace[uhe.ArcIndex] = owner;
                                    else newRightFace[uhe.ArcIndex] = owner;
                                }
                            } else {
                                int enc = -tag - 1;
                                int ci = enc >> 1;
                                bool isFwd = (enc & 1) == 0;
                                ResolvedChord ch = groupChords[ci];
                                if (isFwd) ch.LeftFace = owner;
                                else ch.RightFace = owner;
                                groupChords[ci] = ch;
                            }
                        }
                    }

                    for (int ci = 0; ci < groupChords.Count; ++ci) {
                        ResolvedChord ch = groupChords[ci];
                        if (ch.LeftFace < 0 || ch.RightFace < 0)
                            return StraightSkeleton2dResult.Failed(StraightSkeleton2dStatus.TopologyInvariantFailed, "Resolved collinear chord missing incident face owner.", workSteps);
                        finalChordArcs.Add(new StraightSkeleton2dArc(0, ch.StartNode, ch.EndNode, ch.LeftFace, ch.RightFace, isRidge: false, isTruncationEdge: false));
                    }
                }

                // 4. Replace arcs with the subdivided, relabeled arcs plus all resolved vertical chord arcs
                arcs.Clear();
                for (int i = 0; i < subdividedArcs.Count; ++i) {
                    StraightSkeleton2dArc a = subdividedArcs[i];
                    arcs.Add(new StraightSkeleton2dArc(arcs.Count, a.StartNode, a.EndNode, newLeftFace[i], newRightFace[i], a.IsRidge, a.IsTruncationEdge));
                }
                for (int i = 0; i < finalChordArcs.Count; ++i) {
                    StraightSkeleton2dArc c = finalChordArcs[i];
                    arcs.Add(new StraightSkeleton2dArc(arcs.Count, c.StartNode, c.EndNode, c.LeftFace, c.RightFace, isRidge: false, isTruncationEdge: false));
                }

                return null;
            }

            bool TryTraceUnionBoundaryCycle(
                int groupRoot,
                List<int> groupEdges,
                List<StraightSkeleton2dArc> arcList,
                out List<UnionHalfEdge> orderedBoundary,
                List<(int U, int V)> preExistingChords,
                HashSet<int> preExistingArcIndices,
                out string error)
            {
                orderedBoundary = null;
                error = null;
                var halfEdges = new List<UnionHalfEdge>(groupEdges.Count * 4);

                for (int i = 0; i < groupEdges.Count; ++i) {
                    int eid = groupEdges[i];
                    halfEdges.Add(new UnionHalfEdge(inputEdges[eid].StartNodeId, inputEdges[eid].EndNodeId, -1, true, -1, false));
                }

                for (int ai = 0; ai < arcList.Count; ++ai) {
                    StraightSkeleton2dArc a = arcList[ai];
                    bool leftIn = a.LeftFace >= 0 && FindCoplanar(a.LeftFace) == groupRoot;
                    bool rightIn = a.RightFace >= 0 && FindCoplanar(a.RightFace) == groupRoot;
                    if (leftIn && rightIn) {
                        if (preExistingChords != null) preExistingChords.Add((a.StartNode, a.EndNode));
                        if (preExistingArcIndices != null) preExistingArcIndices.Add(ai);
                        continue;
                    }
                    if (leftIn)
                        halfEdges.Add(new UnionHalfEdge(a.StartNode, a.EndNode, ai, isForward: true, a.RightFace, isTruncation: false));
                    else if (rightIn)
                        halfEdges.Add(new UnionHalfEdge(a.EndNode, a.StartNode, ai, isForward: false, a.LeftFace, isTruncation: a.IsTruncationEdge));
                }

                var nextByNode = new Dictionary<int, UnionHalfEdge>(halfEdges.Count);
                for (int i = 0; i < halfEdges.Count; ++i) {
                    UnionHalfEdge he = halfEdges[i];
                    if (he.From == he.To) {
                        error = $"Collinear union group {groupRoot} contains zero-length self-edge at node {he.From}.";
                        return false;
                    }
                    if (nextByNode.ContainsKey(he.From)) {
                        error = $"Collinear union group {groupRoot} has branching out-degree > 1 at node {he.From}.";
                        return false;
                    }
                    nextByNode[he.From] = he;
                }

                int startNode = inputEdges[groupEdges[0]].StartNodeId;
                orderedBoundary = new List<UnionHalfEdge>(halfEdges.Count);
                int cur = startNode;
                for (int step = 0; step < halfEdges.Count; ++step) {
                    if (!nextByNode.TryGetValue(cur, out UnionHalfEdge he)) {
                        error = $"Collinear union group {groupRoot} boundary broke at node {cur}.";
                        return false;
                    }
                    orderedBoundary.Add(he);
                    cur = he.To;
                }
                if (cur != startNode) {
                    error = $"Collinear union group {groupRoot} boundary is not a single closed cycle.";
                    return false;
                }
                return true;
            }

            ExactSignResult CompareExactNodesTime(in ExactNodeRef a, in ExactNodeRef b)
            {
                if (b.Kind == ExactNodeKind.Event)
                    return CompareExactNodeTimeToEvent(a, b.Event, maxRadicalBits);
                if (a.Kind == ExactNodeKind.Event) {
                    ExactSignResult r = CompareExactNodeTimeToEvent(b, a.Event, maxRadicalBits);
                    return r == ExactSignResult.Positive ? ExactSignResult.Negative : r == ExactSignResult.Negative ? ExactSignResult.Positive : r;
                }
                double ta = a.Kind == ExactNodeKind.Input ? 0.0 : a.TruncTimeNorm;
                double tb = b.Kind == ExactNodeKind.Input ? 0.0 : b.TruncTimeNorm;
                int c = ta.CompareTo(tb);
                return c > 0 ? ExactSignResult.Positive : c < 0 ? ExactSignResult.Negative : ExactSignResult.Zero;
            }

            // =========================================================================
            // Phase 4: DCEL Face Assembly & Strict Self-Verification Gate
            // =========================================================================

            StraightSkeleton2dResult BuildAndVerifyResult()
            {
                // 1. Collect truncation loops (if any) or verify all wavefront vertices/segments terminated
                var truncLoops = new List<int[]>();
                if (hasMaxTime) {
                    var visited = new HashSet<int>();
                    for (int i = 0; i < allVertices.Count; ++i) {
                        WaveVertex v = allVertices[i];
                        if (!v.Alive || visited.Contains(v.Id)) continue;

                        var loop = new List<int>();
                        WaveVertex cur = v;
                        int guard = 0;
                        while (cur != null && visited.Add(cur.Id)) {
                            if (cur.TruncNodeId < 0)
                                return StraightSkeleton2dResult.Failed(StraightSkeleton2dStatus.TopologyInvariantFailed, "Alive vertex at truncation has no truncation node.", workSteps);
                            loop.Add(cur.TruncNodeId);
                            if (cur.OutSeg == null || !cur.OutSeg.Alive)
                                return StraightSkeleton2dResult.Failed(StraightSkeleton2dStatus.TopologyInvariantFailed, "Open wavefront chain at truncation time.", workSteps);
                            cur = cur.OutSeg.End;
                            if (++guard > allVertices.Count + 1)
                                return StraightSkeleton2dResult.Failed(StraightSkeleton2dStatus.TopologyInvariantFailed, "Cycle guard exceeded while tracing truncation loop.", workSteps);
                        }
                        if (cur != v || loop.Count < 3)
                            return StraightSkeleton2dResult.Failed(StraightSkeleton2dStatus.TopologyInvariantFailed, $"Invalid truncation loop (closed={cur == v}, count={loop.Count}).", workSteps);
                        truncLoops.Add(loop.ToArray());
                    }
                } else {
                    for (int i = 0; i < allVertices.Count; ++i) {
                        if (allVertices[i].Alive)
                            return StraightSkeleton2dResult.Failed(StraightSkeleton2dStatus.TopologyInvariantFailed, "Wavefront propagation terminated with active vertices remaining.", workSteps);
                    }
                    for (int i = 0; i < allSegments.Count; ++i) {
                        if (allSegments[i].Alive)
                            return StraightSkeleton2dResult.Failed(StraightSkeleton2dStatus.TopologyInvariantFailed, "Wavefront propagation terminated with active segments remaining.", workSteps);
                    }
                }

                // 1b. Resolve any deferred irrational collinear merges via exact post-propagation vertical chord splitting (#3451)
                if (deferredCuts != null && deferredCuts.Count > 0) {
                    StraightSkeleton2dResult cutErr = ResolveDeferredCollinearCuts(truncLoops);
                    if (cutErr != null) return cutErr;
                }

                // 2. Verify all nodes finite and non-negative time
                double maxTimeFound = 0.0;
                for (int i = 0; i < nodes.Count; ++i) {
                    StraightSkeleton2dNode nd = nodes[i];
                    if (!MathUtil.IsFinite(nd.Position.x) || !MathUtil.IsFinite(nd.Position.y) ||
                        !MathUtil.IsFinite(nd.Time) || nd.Time < 0.0)
                        return StraightSkeleton2dResult.Failed(StraightSkeleton2dStatus.TopologyInvariantFailed, $"Node {i} has non-finite or negative-time coordinates.", workSteps);
                    if (nd.Time > maxTimeFound) maxTimeFound = nd.Time;
                }

                // 2b. Contract strictly bit-identical (0.0 ULP) rounded internal skeleton arcs:
                // When two algebraically distinct internal nodes lie < 0.5 ULP apart, IEEE-754 rounding maps both
                // to identical (x, y, t). Merging them changes zero bits of any coordinate and eliminates zero-length edges.
                bool anyZeroInternalArc = false;
                for (int i = 0; i < arcs.Count; ++i) {
                    StraightSkeleton2dArc a = arcs[i];
                    StraightSkeleton2dNode nu = nodes[a.StartNode];
                    StraightSkeleton2dNode nv = nodes[a.EndNode];
                    if (!nu.IsInputVertex && !nv.IsInputVertex &&
                        nu.Position.x == nv.Position.x && nu.Position.y == nv.Position.y && nu.Time == nv.Time) {
                        anyZeroInternalArc = true;
                        break;
                    }
                }

                List<StraightSkeleton2dNode> outNodes = nodes;
                List<StraightSkeleton2dArc> outArcs = arcs;
                if (anyZeroInternalArc) {
                    int nc = nodes.Count;
                    var parent = new int[nc];
                    for (int i = 0; i < nc; ++i) parent[i] = i;

                    int Find(int x)
                    {
                        while (parent[x] != x) {
                            parent[x] = parent[parent[x]];
                            x = parent[x];
                        }
                        return x;
                    }

                    for (int i = 0; i < arcs.Count; ++i) {
                        StraightSkeleton2dArc a = arcs[i];
                        StraightSkeleton2dNode nu = nodes[a.StartNode];
                        StraightSkeleton2dNode nv = nodes[a.EndNode];
                        if (!nu.IsInputVertex && !nv.IsInputVertex &&
                            nu.Position.x == nv.Position.x && nu.Position.y == nv.Position.y && nu.Time == nv.Time) {
                            int ru = Find(a.StartNode), rv = Find(a.EndNode);
                            if (ru != rv) {
                                if (ru < rv) parent[rv] = ru;
                                else parent[ru] = rv;
                            }
                        }
                    }

                    var remap = new int[nc];
                    outNodes = new List<StraightSkeleton2dNode>(nc);
                    for (int i = 0; i < nc; ++i) {
                        int r = Find(i);
                        if (r == i) {
                            StraightSkeleton2dNode nd = nodes[i];
                            int newId = outNodes.Count;
                            remap[i] = newId;
                            outNodes.Add(new StraightSkeleton2dNode(newId, nd.Position, nd.Time, nd.IsInputVertex, nd.SourceRingIndex, nd.SourceVertexIndex));
                        }
                    }
                    for (int i = 0; i < nc; ++i)
                        remap[i] = remap[Find(i)];

                    outArcs = new List<StraightSkeleton2dArc>(arcs.Count);
                    for (int i = 0; i < arcs.Count; ++i) {
                        StraightSkeleton2dArc a = arcs[i];
                        int ns = remap[a.StartNode], ne = remap[a.EndNode];
                        if (ns == ne) continue;
                        outArcs.Add(new StraightSkeleton2dArc(outArcs.Count, ns, ne, a.LeftFace, a.RightFace, a.IsRidge, a.IsTruncationEdge));
                    }

                    for (int li = 0; li < truncLoops.Count; ++li) {
                        int[] oldLoop = truncLoops[li];
                        var compact = new List<int>(oldLoop.Length);
                        for (int k = 0; k < oldLoop.Length; ++k) {
                            int nid = remap[oldLoop[k]];
                            if (compact.Count == 0 || compact[compact.Count - 1] != nid)
                                compact.Add(nid);
                        }
                        while (compact.Count > 1 && compact[compact.Count - 1] == compact[0])
                            compact.RemoveAt(compact.Count - 1);
                        if (compact.Count < 3)
                            return StraightSkeleton2dResult.Failed(StraightSkeleton2dStatus.RoundingFailed, $"Truncation loop {li} collapsed below 3 vertices after double rounding.", workSteps);
                        truncLoops[li] = compact.ToArray();
                    }
                }

                StraightSkeleton2dResult verified = VerifyRoundedResult(outNodes, outArcs, truncLoops, maxTimeFound);
                if (verified.Status != StraightSkeleton2dStatus.RoundingFailed && !(options.JoinRoundedNodes && verified.Ok))
                    return verified;

                // Rounding made a face invalid. Join the nodes that rounding can no longer tell apart and verify again;
                // if that does not give a valid result either, report the first failure.
                if (TryJoinRoundedNodes(outNodes, outArcs, truncLoops, out var joinedNodes, out var joinedArcs, out var joinedLoops)) {
                    double joinedMaxTime = 0.0;     // the highest node may have been joined to a slightly lower one
                    foreach (StraightSkeleton2dNode nd in joinedNodes) joinedMaxTime = Math.Max(joinedMaxTime, nd.Time);
                    StraightSkeleton2dResult joined = VerifyRoundedResult(joinedNodes, joinedArcs, joinedLoops, joinedMaxTime);
                    if (joined.Ok) return joined;
                }
                if (verified.Ok) return verified;
                return StraightSkeleton2dResult.Failed(verified.Status,
                    verified.FailureReason + " Part of the face is thinner than doubles resolve at these coordinates; " +
                    "snapping the outline to a coarser grid (eg whole millimetres) usually avoids this.", workSteps);
            }

            /// <summary>
            /// Steps 3 and 4 of the gate: traces every face and truncation loop on the rounded nodes and verifies them.
            /// </summary>
            StraightSkeleton2dResult VerifyRoundedResult(
                List<StraightSkeleton2dNode> outNodes, List<StraightSkeleton2dArc> outArcs, List<int[]> truncLoops, double maxTimeFound)
            {
                // 3. Collect directed half-edges per face and verify arc time monotonicity
                var faceEdges = new List<(int From, int To)>[totalInputEdges];
                for (int e = 0; e < totalInputEdges; ++e) {
                    faceEdges[e] = new List<(int, int)>(4);
                    // Input vertices are never merged, so their IDs remain identical to inputEdges[e].Start/EndNodeId
                    faceEdges[e].Add((inputEdges[e].StartNodeId, inputEdges[e].EndNodeId));
                }

                for (int i = 0; i < outArcs.Count; ++i) {
                    StraightSkeleton2dArc a = outArcs[i];
                    double t0 = outNodes[a.StartNode].Time;
                    double t1 = outNodes[a.EndNode].Time;
                    if (!a.IsRidge && !a.IsTruncationEdge && t1 < t0)
                        return StraightSkeleton2dResult.Failed(StraightSkeleton2dStatus.TopologyInvariantFailed, $"Skeleton arc {i} regresses in time ({t0} -> {t1}).", workSteps);
                    if (a.LeftFace >= 0) {
                        if (a.LeftFace >= totalInputEdges)
                            return StraightSkeleton2dResult.Failed(StraightSkeleton2dStatus.TopologyInvariantFailed, $"Arc {i} references invalid LeftFace {a.LeftFace}.", workSteps);
                        faceEdges[a.LeftFace].Add((a.StartNode, a.EndNode));
                    }
                    if (a.RightFace < 0 || a.RightFace >= totalInputEdges)
                        return StraightSkeleton2dResult.Failed(StraightSkeleton2dStatus.TopologyInvariantFailed, $"Arc {i} references invalid RightFace {a.RightFace}.", workSteps);
                    faceEdges[a.RightFace].Add((a.EndNode, a.StartNode));
                }

                // 4. Trace each face into a single closed CCW polygon cycle containing its input edge
                var faces = new StraightSkeleton2dFace[totalInputEdges];
                for (int e = 0; e < totalInputEdges; ++e) {
                    List<(int From, int To)> edges = faceEdges[e];
                    if (edges.Count < 3)
                        return StraightSkeleton2dResult.Failed(StraightSkeleton2dStatus.RoundingFailed, $"Face {e} has fewer than 3 boundary half-edges ({edges.Count}).", workSteps);

                    var nextMap = new Dictionary<int, int>(edges.Count);
                    var inDeg = new Dictionary<int, int>(edges.Count);
                    for (int k = 0; k < edges.Count; ++k) {
                        int u = edges[k].From, w = edges[k].To;
                        if (u == w)
                            return StraightSkeleton2dResult.Failed(StraightSkeleton2dStatus.RoundingFailed, $"Face {e} contains zero-length self-edge at node {u}.", workSteps);
                        if (nextMap.ContainsKey(u))
                            return StraightSkeleton2dResult.Failed(StraightSkeleton2dStatus.TopologyInvariantFailed, $"Face {e} has branching out-degree > 1 at node {u}.", workSteps);
                        nextMap[u] = w;
                        inDeg.TryGetValue(w, out int deg);
                        if (deg > 0)
                            return StraightSkeleton2dResult.Failed(StraightSkeleton2dStatus.TopologyInvariantFailed, $"Face {e} has branching in-degree > 1 at node {w}.", workSteps);
                        inDeg[w] = deg + 1;
                    }

                    int start = inputEdges[e].StartNodeId;
                    var cycle = new int[edges.Count];
                    int cur = start;
                    for (int step = 0; step < edges.Count; ++step) {
                        cycle[step] = cur;
                        if (!nextMap.TryGetValue(cur, out int nxt))
                            return StraightSkeleton2dResult.Failed(StraightSkeleton2dStatus.TopologyInvariantFailed, $"Face {e} boundary cycle broke at node {cur}.", workSteps);
                        cur = nxt;
                    }
                    if (cur != start)
                        return StraightSkeleton2dResult.Failed(StraightSkeleton2dStatus.TopologyInvariantFailed, $"Face {e} boundary is not a single closed cycle.", workSteps);

                    // Verify distinct nodes, non-zero 2D rounded edges, and strictly positive exact 2D area
                    var seenNodes = new HashSet<int>(cycle);
                    if (seenNodes.Count != cycle.Length)
                        return StraightSkeleton2dResult.Failed(StraightSkeleton2dStatus.RoundingFailed, $"Face {e} boundary visits a node more than once.", workSteps);

                    ExactDyadic faceTwiceArea = ExactDyadic.Zero;
                    for (int k = 0; k < cycle.Length; ++k) {
                        Vector2d a = outNodes[cycle[k]].Position;
                        Vector2d b = outNodes[cycle[(k + 1) % cycle.Length]].Position;
                        if (a.x == b.x && a.y == b.y)
                            return StraightSkeleton2dResult.Failed(StraightSkeleton2dStatus.RoundingFailed, $"Face {e} has zero-length 2D edge after double rounding.", workSteps);
                        faceTwiceArea = faceTwiceArea + (ExactDyadic.Of(a.x) * ExactDyadic.Of(b.y) - ExactDyadic.Of(a.y) * ExactDyadic.Of(b.x));
                    }
                    if (faceTwiceArea.Sign <= 0)
                        return StraightSkeleton2dResult.Failed(StraightSkeleton2dStatus.RoundingFailed, $"Face {e} has non-positive 2D area after double rounding.", workSteps);
                    if (CycleSelfCrossesExact(outNodes, cycle))
                        return StraightSkeleton2dResult.Failed(StraightSkeleton2dStatus.RoundingFailed, $"Face {e} boundary self-intersects after double rounding.", workSteps);

                    faces[e] = new StraightSkeleton2dFace(
                        e,
                        inputEdges[e].RingIndex,
                        inputEdges[e].OriginalEdgeIndex,
                        cycle);
                }

                // Verify truncation loops also have distinct vertices, non-zero edges, non-zero exact area, and no self-crossings
                for (int li = 0; li < truncLoops.Count; ++li) {
                    int[] loop = truncLoops[li];
                    var seen = new HashSet<int>(loop);
                    if (seen.Count != loop.Length)
                        return StraightSkeleton2dResult.Failed(StraightSkeleton2dStatus.RoundingFailed, $"Truncation loop {li} visits a node more than once after rounding.", workSteps);
                    ExactDyadic loopTwiceArea = ExactDyadic.Zero;
                    for (int k = 0; k < loop.Length; ++k) {
                        Vector2d a = outNodes[loop[k]].Position;
                        Vector2d b = outNodes[loop[(k + 1) % loop.Length]].Position;
                        if (a.x == b.x && a.y == b.y)
                            return StraightSkeleton2dResult.Failed(StraightSkeleton2dStatus.RoundingFailed, $"Truncation loop {li} has zero-length 2D edge after rounding.", workSteps);
                        loopTwiceArea = loopTwiceArea + (ExactDyadic.Of(a.x) * ExactDyadic.Of(b.y) - ExactDyadic.Of(a.y) * ExactDyadic.Of(b.x));
                    }
                    if (loopTwiceArea.Sign == 0)
                        return StraightSkeleton2dResult.Failed(StraightSkeleton2dStatus.RoundingFailed, $"Truncation loop {li} has zero area after rounding.", workSteps);
                    if (CycleSelfCrossesExact(outNodes, loop))
                        return StraightSkeleton2dResult.Failed(StraightSkeleton2dStatus.RoundingFailed, $"Truncation loop {li} self-intersects after rounding.", workSteps);
                }

                return new StraightSkeleton2dResult(
                    StraightSkeleton2dStatus.Success,
                    "",
                    outNodes.AsReadOnly(),
                    outArcs.AsReadOnly(),
                    faces,
                    truncLoops.AsReadOnly(),
                    maxTimeFound,
                    workSteps);
            }

            /// <summary>
            /// Largest distance, in units of the ulp of the largest input coordinate, between two nodes that may be joined.
            /// </summary>
            const double JoinUlps = 16.0;

            /// <summary>
            /// Several exact skeleton nodes can lie closer together than doubles resolve (three walls that almost meet in
            /// one point, eg a plan typed in decimals or a round end built with sine and cosine). Rounded one by one they can
            /// make a face cross itself or lose an edge. This joins nodes connected by an arc a few ulps long, shortest
            /// first. A join is made only if one of the nodes keeps every incident face's height within
            /// 4 ulp(coordinate) + 2 ulp(height) of the distance to that face's edge line, and no arc runs downwards.
            /// Returns false if nothing was joined.
            /// </summary>
            bool TryJoinRoundedNodes(
                List<StraightSkeleton2dNode> inNodes, List<StraightSkeleton2dArc> inArcs, List<int[]> inLoops,
                out List<StraightSkeleton2dNode> outNodes, out List<StraightSkeleton2dArc> outArcs, out List<int[]> outLoops)
            {
                outNodes = null;
                outArcs = null;
                outLoops = null;

                double maxAbs = 0.0;
                for (int e = 0; e < totalInputEdges; ++e) {
                    Vector2d p = inNodes[inputEdges[e].StartNodeId].Position;
                    maxAbs = Math.Max(maxAbs, Math.Max(Math.Abs(p.x), Math.Abs(p.y)));
                }
                double maxGap = JoinUlps * PolygonRoofGenerator.DoubleUlp(maxAbs);

                int n = inNodes.Count;
                var onTruncation = new bool[n];
                for (int li = 0; li < inLoops.Count; ++li) {
                    for (int k = 0; k < inLoops[li].Length; ++k)
                        onTruncation[inLoops[li][k]] = true;
                }

                var candidates = new List<int>();
                for (int i = 0; i < inArcs.Count; ++i) {
                    StraightSkeleton2dArc a = inArcs[i];
                    StraightSkeleton2dNode u = inNodes[a.StartNode], v = inNodes[a.EndNode];
                    if (u.IsInputVertex || v.IsInputVertex || onTruncation[a.StartNode] != onTruncation[a.EndNode])
                        continue;
                    if (Math.Abs(u.Position.x - v.Position.x) <= maxGap && Math.Abs(u.Position.y - v.Position.y) <= maxGap &&
                        Math.Abs(u.Time - v.Time) <= maxGap)
                        candidates.Add(i);
                }
                if (candidates.Count == 0)
                    return false;

                // Order by geometry, not by id: ids depend on the start vertex of the input rings.
                double Gap(int arc)
                {
                    StraightSkeleton2dNode u = inNodes[inArcs[arc].StartNode], v = inNodes[inArcs[arc].EndNode];
                    return Math.Max(Math.Max(Math.Abs(u.Position.x - v.Position.x), Math.Abs(u.Position.y - v.Position.y)), Math.Abs(u.Time - v.Time));
                }
                int CompareNodes(int i, int j)
                {
                    StraightSkeleton2dNode u = inNodes[i], v = inNodes[j];
                    int c = u.Time.CompareTo(v.Time);
                    if (c == 0) c = u.Position.x.CompareTo(v.Position.x);
                    if (c == 0) c = u.Position.y.CompareTo(v.Position.y);
                    return c != 0 ? c : i.CompareTo(j);
                }
                candidates.Sort((i, j) => {
                    int c = Gap(i).CompareTo(Gap(j));
                    if (c == 0) c = CompareNodes(inArcs[i].EndNode, inArcs[j].EndNode);
                    if (c == 0) c = CompareNodes(inArcs[i].StartNode, inArcs[j].StartNode);
                    return c != 0 ? c : i.CompareTo(j);
                });

                // groupOf[node] = representative; members, incident faces and arcs are kept per representative
                var groupOf = new int[n];
                var members = new List<int>[n];
                var faceSets = new HashSet<int>[n];
                var arcSets = new List<int>[n];
                for (int i = 0; i < n; ++i) {
                    groupOf[i] = i;
                    members[i] = new List<int> { i };
                    faceSets[i] = new HashSet<int>();
                    arcSets[i] = new List<int>();
                }
                for (int i = 0; i < inArcs.Count; ++i) {
                    StraightSkeleton2dArc a = inArcs[i];
                    foreach (int node in new[] { a.StartNode, a.EndNode }) {
                        if (a.LeftFace >= 0) faceSets[node].Add(a.LeftFace);
                        faceSets[node].Add(a.RightFace);
                        arcSets[node].Add(i);
                    }
                }

                double HeightError(int node, HashSet<int> faceIds)
                {
                    StraightSkeleton2dNode nd = inNodes[node];
                    double worst = 0.0;
                    foreach (int e in faceIds) {
                        Vector2d a = inNodes[inputEdges[e].StartNodeId].Position, b = inNodes[inputEdges[e].EndNodeId].Position;
                        double dx = b.x - a.x, dy = b.y - a.y;
                        double dist = (dx * (nd.Position.y - a.y) - dy * (nd.Position.x - a.x)) / Math.Sqrt(dx * dx + dy * dy);
                        worst = Math.Max(worst, Math.Abs(dist - nd.Time));
                    }
                    return worst;
                }

                bool KeepsHeights(int node, HashSet<int> faceIds)
                {
                    StraightSkeleton2dNode nd = inNodes[node];
                    foreach (int e in faceIds) {
                        if (!PolygonRoofGenerator.CheckExactHeightWithinTightBound(nd.Position.x, nd.Position.y, nd.Time, 1.0,
                                inNodes[inputEdges[e].StartNodeId].Position, inNodes[inputEdges[e].EndNodeId].Position))
                            return false;
                    }
                    return true;
                }
                bool KeepsArcsRising(int node, int gu, int gv)
                {
                    double t = inNodes[node].Time;
                    foreach (int g in new[] { gu, gv }) {
                        foreach (int i in arcSets[g]) {
                            StraightSkeleton2dArc a = inArcs[i];
                            if (a.IsRidge || a.IsTruncationEdge) continue;
                            int s = groupOf[a.StartNode], en = groupOf[a.EndNode];
                            bool startIn = s == gu || s == gv, endIn = en == gu || en == gv;
                            if (startIn && endIn) continue;
                            // A neighbour a few ulps away may be joined next; the final gate still rejects a falling arc
                            if (Gap(i) <= maxGap) continue;
                            if (startIn && inNodes[en].Time < t) return false;
                            if (endIn && inNodes[s].Time > t) return false;
                        }
                    }
                    return true;
                }

                bool any = false;
                foreach (int arc in candidates) {
                    int gu = groupOf[inArcs[arc].StartNode], gv = groupOf[inArcs[arc].EndNode];
                    if (gu == gv) continue;
                    var faceIds = new HashSet<int>(faceSets[gu]);
                    faceIds.UnionWith(faceSets[gv]);

                    var pool = new List<int>(members[gu]);
                    pool.AddRange(members[gv]);
                    // Highest first; among equals the node that sits best on the cluster's faces, which mirroring and
                    // quarter turns do not change
                    pool.Sort((i, j) => {
                        int c = inNodes[j].Time.CompareTo(inNodes[i].Time);
                        if (c == 0) c = HeightError(i, faceIds).CompareTo(HeightError(j, faceIds));
                        return c != 0 ? c : CompareNodes(i, j);
                    });
                    int keep = -1;
                    foreach (int node in pool) {
                        if (KeepsArcsRising(node, gu, gv) && KeepsHeights(node, faceIds)) { keep = node; break; }
                    }
                    if (keep < 0) continue;

                    any = true;
                    var allMembers = new List<int>(members[gu]);
                    allMembers.AddRange(members[gv]);
                    var allArcs = new List<int>(arcSets[gu]);
                    allArcs.AddRange(arcSets[gv]);
                    foreach (int node in allMembers) groupOf[node] = keep;
                    members[gu] = members[gv] = arcSets[gu] = arcSets[gv] = null;
                    faceSets[gu] = faceSets[gv] = null;
                    members[keep] = allMembers;
                    arcSets[keep] = allArcs;
                    faceSets[keep] = faceIds;
                }
                if (!any)
                    return false;

                var remap = new int[n];
                outNodes = new List<StraightSkeleton2dNode>(n);
                for (int i = 0; i < n; ++i) {
                    if (groupOf[i] != i) continue;
                    StraightSkeleton2dNode nd = inNodes[i];
                    remap[i] = outNodes.Count;
                    outNodes.Add(new StraightSkeleton2dNode(remap[i], nd.Position, nd.Time, nd.IsInputVertex, nd.SourceRingIndex, nd.SourceVertexIndex));
                }
                for (int i = 0; i < n; ++i)
                    remap[i] = remap[groupOf[i]];

                outArcs = new List<StraightSkeleton2dArc>(inArcs.Count);
                for (int i = 0; i < inArcs.Count; ++i) {
                    StraightSkeleton2dArc a = inArcs[i];
                    int s = remap[a.StartNode], en = remap[a.EndNode];
                    if (s != en)
                        outArcs.Add(new StraightSkeleton2dArc(outArcs.Count, s, en, a.LeftFace, a.RightFace, a.IsRidge, a.IsTruncationEdge));
                }

                outLoops = new List<int[]>(inLoops.Count);
                for (int li = 0; li < inLoops.Count; ++li) {
                    var compact = new List<int>(inLoops[li].Length);
                    foreach (int node in inLoops[li]) {
                        if (compact.Count == 0 || compact[compact.Count - 1] != remap[node])
                            compact.Add(remap[node]);
                    }
                    while (compact.Count > 1 && compact[compact.Count - 1] == compact[0])
                        compact.RemoveAt(compact.Count - 1);
                    if (compact.Count < 3)
                        return false;
                    outLoops.Add(compact.ToArray());
                }
                return true;
            }

            static bool CycleSelfCrossesExact(List<StraightSkeleton2dNode> outNodes, int[] cycle)
            {
                int m = cycle.Length;
                if (m <= 3) return false;
                var segs = new (double MinX, double MaxX, double MinY, double MaxY, Vector2d A, Vector2d B, int Idx)[m];
                for (int i = 0; i < m; ++i) {
                    Vector2d a = outNodes[cycle[i]].Position;
                    Vector2d b = outNodes[cycle[(i + 1) % m]].Position;
                    segs[i] = (
                        a.x < b.x ? a.x : b.x, a.x > b.x ? a.x : b.x,
                        a.y < b.y ? a.y : b.y, a.y > b.y ? a.y : b.y,
                        a, b, i);
                }
                Array.Sort(segs, (x, y) => {
                    int c = x.MinX.CompareTo(y.MinX);
                    return c != 0 ? c : x.Idx.CompareTo(y.Idx);
                });
                for (int i = 0; i < m; ++i) {
                    var si = segs[i];
                    for (int j = i + 1; j < m; ++j) {
                        var sj = segs[j];
                        if (sj.MinX > si.MaxX) break;
                        if (sj.MinY > si.MaxY || si.MinY > sj.MaxY) continue;
                        int diff = Math.Abs(si.Idx - sj.Idx);
                        if (diff == 1 || diff == m - 1) {
                            // Adjacent edges: reject 180-degree collinear foldback overlap
                            Vector2d shared, otherA, otherB;
                            if ((si.Idx + 1) % m == sj.Idx) { shared = si.B; otherA = si.A; otherB = sj.B; }
                            else { shared = sj.B; otherA = sj.A; otherB = si.B; }
                            if (ExactPredicates.Orient2d(otherA, shared, otherB) == 0 &&
                                (OnSegmentClosed(otherA, shared, otherB) || OnSegmentClosed(otherB, shared, otherA)))
                                return true;
                            continue;
                        }
                        if (ExactSegmentsIntersect(si.A, si.B, sj.A, sj.B))
                            return true;
                    }
                }
                return false;
            }
        }
    }
}
