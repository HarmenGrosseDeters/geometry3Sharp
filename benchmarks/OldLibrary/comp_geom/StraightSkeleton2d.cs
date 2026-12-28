// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using static g3.StraightSkeleton2dKernel;

// StraightSkeleton2d: this file holds the public types, the solver's state and data structures and Run(). The solver's stages:
//   StraightSkeleton2d.Input.cs: input validation, oriented rings and planes, and the node, arc and segment helpers of all stages
//   StraightSkeleton2d.SplitEvents.cs: split events, the split-plane BVH and the deferred candidates
//   StraightSkeleton2d.Wavefront.cs: wavefront propagation, simultaneous event batches and antiparallel edges
//   StraightSkeleton2d.Output.cs: collinear cuts, the result's faces and its verification after rounding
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
    public partial class StraightSkeleton2d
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

        sealed partial class Solver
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
        }
    }
}
