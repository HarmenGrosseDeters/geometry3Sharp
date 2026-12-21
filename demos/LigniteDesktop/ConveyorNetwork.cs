using System;
using System.Collections.Generic;
using System.Linq;
using System.Numerics;

namespace LigniteDesktop
{
    public enum ConveyorNodeKind
    {
        ExcavatorFeed,
        FaceDriveStation,
        HopperCar,
        Bandverteiler,
        TripperCarBsw,
        Spreader,
        CoalBunker
    }

    public enum FlopGateState
    {
        Idle,
        CoalToBunker,
        OverburdenToKippe,
        SelectiveSplit
    }

    public sealed class CoalBunkerState
    {
        public double CapacityTonnes { get; set; } = 300_000.0;
        public double StoredTonnes { get; private set; }
        public double TotalDeliveredTonnes { get; private set; }
        public double TotalPowerPlantDrawTonnes { get; private set; }
        /// <summary> tonnes that arrived but did not fit into the bunker (capacity); part of <see cref="TotalDeliveredTonnes"/>, never stored </summary>
        public double RejectedTonnes { get; private set; }
        public double PowerPlantDrawTPerH { get; set; } = 4500.0;
        public double MeanCalorificMJPerKg { get; private set; } = 10.8;
        public double MeanAshPercent { get; private set; } = 5.2;
        public double MeanSulphurPercent { get; private set; } = 0.35;
        public CoalQualityClass QualityClass => SeamBlockModelBuilder.Classify(MeanCalorificMJPerKg, MeanAshPercent, MeanSulphurPercent);
        public double DilutionPercent { get; set; }

        static bool IsFinite(double v) => !double.IsNaN(v) && !double.IsInfinity(v);

        public void Reset()
        {
            StoredTonnes = 0.0;
            TotalDeliveredTonnes = 0.0;
            TotalPowerPlantDrawTonnes = 0.0;
            RejectedTonnes = 0.0;
            MeanCalorificMJPerKg = 10.8;
            MeanAshPercent = 5.2;
            MeanSulphurPercent = 0.35;
            DilutionPercent = 0.0;
        }

        public void FeedCoal(double bankM3, double calorificMJPerKg, double ashPct, double sulphurPct, double densityTPerM3 = 1.3)
        {
            if (bankM3 <= 0.0 || !IsFinite(bankM3)) return;
            double tonnes = bankM3 * Math.Max(0.1, densityTPerM3);
            double prev = StoredTonnes;
            double next = prev + tonnes;
            if (next > 1e-9 && IsFinite(calorificMJPerKg) && IsFinite(ashPct) && IsFinite(sulphurPct)) {
                MeanCalorificMJPerKg = (MeanCalorificMJPerKg * prev + calorificMJPerKg * tonnes) / next;
                MeanAshPercent = (MeanAshPercent * prev + ashPct * tonnes) / next;
                MeanSulphurPercent = (MeanSulphurPercent * prev + sulphurPct * tonnes) / next;
            }
            StoredTonnes = Math.Min(CapacityTonnes, next);
            RejectedTonnes += next - StoredTonnes;
            
            TotalDeliveredTonnes += tonnes;
        }

        /// <summary> true if a delivery of <paramref name="bankM3"/> coal still fits into the bunker; if not, the coal belt holds the material (the plant draw frees room over time) </summary>
        public bool CanAccept(double bankM3, double densityTPerM3 = 1.3) => StoredTonnes + bankM3 * Math.Max(0.1, densityTPerM3) <= CapacityTonnes + 1e-9;

        public void StepDraw(double simDt)
        {
            if (simDt <= 0.0 || StoredTonnes <= 0.0 || PowerPlantDrawTPerH <= 0.0) return;
            double draw = Math.Min(StoredTonnes, PowerPlantDrawTPerH * simDt / 3600.0);
            StoredTonnes -= draw;
            TotalPowerPlantDrawTonnes += draw;
        }
    }

    public sealed class BeltPacket
    {
        public int MaterialClass;
        public double BankVolumeM3;
        public double DistanceM;
        public string TargetSpreaderId;
        public bool HasAssay;
        public double CalorificMJPerKg;
        public double AshPercent;
        public double SulphurPercent;
    }

    public sealed class ConveyorNode
    {
        public string Id { get; }
        public ConveyorNodeKind Kind { get; }
        public Vector2 Position { get; set; }
        public double ElevationM { get; set; }

        public ConveyorNode(string id, ConveyorNodeKind kind, Vector2 pos, double elevM)
        {
            Id = id;
            Kind = kind;
            Position = pos;
            ElevationM = elevM;
        }
    }

    public sealed class ConveyorSegment
    {
        public string Name { get; }
        public ConveyorNode From { get; }
        public ConveyorNode To { get; }
        public List<Vector2> Points { get; }
        public double LengthM { get; private set; }
        public double BeltWidthM { get; set; } = 2.8;
        public double BeltSpeedMs { get; set; } = 7.5;
        public bool IsShiftable { get; set; }
        public bool IsCoalBranch { get; set; }
        public List<BeltPacket> Packets { get; } = new List<BeltPacket>();

        /// <summary>
        /// Design capacity of the belt in bank m3 per hour. Assumed to equal the 10,000 loose m3/h (240,000 m3/day,
        /// en.wikipedia.org/wiki/Bagger_288) of the machine class that loads it, divided by the swell factor 1.25;
        /// a belt of this system is sized for the excavator, there is no published belt figure. Material above it waits in <see cref="Queue"/>.
        /// </summary>
        public double CapacityBankM3PerHour { get; set; } = 10000.0 / 1.25;
        public Queue<BeltPacket> Queue { get; } = new Queue<BeltPacket>();
        double _admitBudgetM3;

        /// <summary>
        /// Size of the buffer in front of this belt (hopper car, transfer chute and the loading skip) in bank m3. When the queue holds this much,
        /// the feeding machine must stop (interlock) instead of piling material up without limit. ASSUMED value: the real hopper volumes are not published.
        /// </summary>
        public double BufferBankM3 { get; set; } = DefaultBufferBankM3;
        /// <summary> assumed buffer in front of a belt: about 2 minutes at the belt capacity (8,000 bank m3/h) </summary>
        public const double DefaultBufferBankM3 = 250.0;
        /// <summary> bank m3 waiting in <see cref="Queue"/> (kept up to date by every enqueue and dequeue) </summary>
        public double QueueBankM3 { get; private set; }
        /// <summary> true while the queue holds at least <see cref="BufferBankM3"/>: nothing more may be put in front of this belt </summary>
        public bool IsBufferFull => QueueBankM3 >= BufferBankM3;
        /// <summary> bank m3 lying on the belt itself </summary>
        public double LoadBankM3 { get { double s = 0; foreach (var p in Packets) s += p.BankVolumeM3; return s; } }
        /// <summary> most material the belt can carry at once: capacity per hour / belt speed, times its length, plus 10 % and 2 m3 of margin (bank m3) </summary>
        public double MaxLoadBankM3 => MaxLoadFor(0.0);
        /// <summary> as <see cref="MaxLoadBankM3"/> for a time step of <paramref name="simDt"/> seconds: a packet admitted in a step may spend up to one more step on the belt, so the bound grows by one step of flow (keeps the throughput independent of the step) </summary>
        public double MaxLoadFor(double simDt) => 1.1 * CapacityBankM3PerHour / 3600.0 * (LengthM / Math.Max(0.1, BeltSpeedMs) + Math.Max(0.0, simDt)) + 2.0;
        /// <summary> seconds in which a packet was held at the end of this belt because the next stage was full </summary>
        public double BlockedSeconds { get; internal set; }
        /// <summary> largest queue seen (bank m3); the interlock keeps it near <see cref="BufferBankM3"/> plus one cut </summary>
        public double PeakQueueBankM3 { get; private set; }

        /// <summary> Puts material on the belt at its tail end; it waits in <see cref="Queue"/> if the belt is at capacity </summary>
        public void Offer(BeltPacket p) => OfferAt(p, 0.0);

        /// <summary> Puts material on the belt at arc-length distance <paramref name="startDistM"/> (e.g. a sliding Trichterwagen position) </summary>
        public void OfferAt(BeltPacket p, double startDistM)
        {
            p.DistanceM = Math.Clamp(startDistM, 0.0, LengthM);
            Queue.Enqueue(p);
            QueueBankM3 += p.BankVolumeM3;
            if (QueueBankM3 > PeakQueueBankM3) PeakQueueBankM3 = QueueBankM3;
        }

        /// <summary> Admits queued material onto the belt for <paramref name="simDt"/> seconds at no more than the capacity (packets are split, bank volume is kept) </summary>
        public void Admit(double simDt)
        {
            double rate = CapacityBankM3PerHour * simDt / 3600.0;
            _admitBudgetM3 = Math.Min(_admitBudgetM3 + rate, Math.Max(rate, 1.0));
            // a belt that is full of material (the head is held by a full next stage) takes nothing more
            double room = MaxLoadFor(simDt) - LoadBankM3;
            double budget = Math.Min(_admitBudgetM3, Math.Max(0.0, room));
            double used = 0;
            while (Queue.Count > 0 && budget - used > 1e-9) {
                var p = Queue.Peek();
                double avail = budget - used;
                if (p.BankVolumeM3 <= avail) {
                    used += p.BankVolumeM3;
                    QueueBankM3 -= p.BankVolumeM3;
                    Queue.Dequeue();
                    Packets.Add(p);
                } else {
                    var part = new BeltPacket {
                        MaterialClass = p.MaterialClass,
                        BankVolumeM3 = avail,
                        DistanceM = p.DistanceM,
                        TargetSpreaderId = p.TargetSpreaderId,
                        HasAssay = p.HasAssay,
                        CalorificMJPerKg = p.CalorificMJPerKg,
                        AshPercent = p.AshPercent,
                        SulphurPercent = p.SulphurPercent
                    };
                    p.BankVolumeM3 -= avail;
                    QueueBankM3 -= avail;
                    used += avail;
                    Packets.Add(part);
                }
            }
            if (Queue.Count == 0) QueueBankM3 = 0.0;
            _admitBudgetM3 -= used;
            if (Queue.Count == 0 && _admitBudgetM3 > 0) _admitBudgetM3 = Math.Min(_admitBudgetM3, 1.0);
        }

        public ConveyorSegment(string name, ConveyorNode from, ConveyorNode to, List<Vector2> points, bool isShiftable, bool isCoalBranch = false)
        {
            Name = name;
            From = from;
            To = to;
            Points = points;
            IsShiftable = isShiftable;
            IsCoalBranch = isCoalBranch;
            RecomputeLength();
        }

        public void RecomputeLength()
        {
            double len = 0;
            for (int i = 0; i + 1 < Points.Count; ++i)
                len += Vector2.Distance(Points[i], Points[i + 1]);
            LengthM = Math.Max(1.0, len);
        }

        public Vector2 SamplePointAt(double distM)
        {
            if (Points.Count == 0) return Vector2.Zero;
            if (Points.Count == 1 || distM <= 0) return Points[0];
            double rem = distM;
            for (int i = 0; i + 1 < Points.Count; ++i) {
                double segLen = Vector2.Distance(Points[i], Points[i + 1]);
                if (rem <= segLen || i == Points.Count - 2) {
                    float t = segLen > 1e-4 ? (float)Math.Clamp(rem / segLen, 0.0, 1.0) : 0f;
                    return Vector2.Lerp(Points[i], Points[i + 1], t);
                }
                rem -= segLen;
            }
            return Points[Points.Count - 1];
        }

        public double ProjectDistance(Vector2 query)
        {
            if (Points.Count < 2) return 0.0;
            double bestDist2 = double.MaxValue, bestArc = 0.0, accum = 0.0;
            for (int i = 0; i + 1 < Points.Count; ++i) {
                Vector2 a = Points[i], b = Points[i + 1], ab = b - a;
                float len2 = ab.LengthSquared();
                double len = Math.Sqrt(len2);
                float t = len2 > 1e-4f ? Math.Clamp(Vector2.Dot(query - a, ab) / len2, 0f, 1f) : 0f;
                Vector2 proj = a + ab * t;
                double d2 = Vector2.DistanceSquared(query, proj);
                if (d2 < bestDist2) {
                    bestDist2 = d2;
                    bestArc = accum + len * t;
                }
                accum += len;
            }
            return Math.Clamp(bestArc, 0.0, LengthM);
        }

        public float TangentAt(double distM)
        {
            if (Points.Count < 2) return 0f;
            double rem = Math.Clamp(distM, 0.0, LengthM);
            for (int i = 0; i + 1 < Points.Count; ++i) {
                Vector2 ab = Points[i + 1] - Points[i];
                double segLen = ab.Length();
                if (rem <= segLen || i == Points.Count - 2)
                    return ab.LengthSquared() > 1e-4f ? MathF.Atan2(ab.Y, ab.X) : 0f;
                rem -= segLen;
            }
            return 0f;
        }
    }

    /// <summary>
    /// Simulates the open-pit conveyor belt network:
    /// Excavator Beladegeraet -> Strossenband (shiftable) -> Bandverteiler ->
    ///   (a) Lignite (class 3) -> Kohlebunker / Kraftwerk
    ///   (b) Overburden (classes 0,1,2,4) -> Verbindungsband -> Kippstrossenband (shiftable) -> BSW -> Absetzer.
    /// </summary>
    public sealed class ConveyorNetwork
    {
        readonly List<int> _pendingTouchedTiles = new List<int>();
        /// <summary> Tiles changed by grading the belt lines (planums); the caller reports them to the viewport once. </summary>
        public List<int> TakeTouchedTiles() { var t = _pendingTouchedTiles.Distinct().ToList(); _pendingTouchedTiles.Clear(); return t; }

        /// <summary> Belt grading repairs done because the ground under a belt changed after it was laid (invariant I2). </summary>
        public int BeltRegrades { get; private set; }
        /// <summary> Count of belts that stayed above the grade limit even after grading and were marked settled until a tile under them changes again. </summary>
        public int SettledUnreducibleBelts { get; private set; }
        /// <summary> Names of the belts repaired by <see cref="MaintainBeltGrade"/> (diagnosis: which belt line changed without a terrain edit). </summary>
        public List<string> RegradedNames { get; } = new List<string>();

        readonly Dictionary<ConveyorSegment, long> _beltLastCheckedGen = new Dictionary<ConveyorSegment, long>();
        readonly Dictionary<ConveyorSegment, int[]> _beltTileIndexCache = new Dictionary<ConveyorSegment, int[]>();
        long _lastBeltCheckTotalGen = -1;
        int _lastBeltCheckSegCount = -1;

        void InvalidateBeltGradeCache(ConveyorSegment seg = null)
        {
            _lastBeltCheckTotalGen = -1;
            if (seg != null) {
                _beltLastCheckedGen.Remove(seg);
                _beltTileIndexCache.Remove(seg);
            } else {
                _beltLastCheckedGen.Clear();
                _beltTileIndexCache.Clear();
            }
        }

        long ComputeBeltTileGenHash(DgmTileStore store, ConveyorSegment seg)
        {
            if (!_beltTileIndexCache.TryGetValue(seg, out int[] tiles)) {
                tiles = store.LineTileIndices(seg.Points, 8f).ToArray();
                _beltTileIndexCache[seg] = tiles;
            }
            unchecked {
                long h = 1469598103934665603L ^ seg.Points.Count;
                for (int i = 0; i < tiles.Length; ++i) {
                    int ti = tiles[i];
                    h = (h ^ ti) * 1099511628211L;
                    h = (h ^ store.TileNonBeltWriteGen(ti)) * 1099511628211L;
                }
                return h;
            }
        }

        /// <summary>
        /// Invariant I2 after a terrain change: every fixed belt whose ground changed and whose incline is above the belt limit is graded again
        /// (<see cref="TerrainPlanner.GradeBeltLine"/>; dozer work booked as earthwork "belt"). Unchanged tiles are skipped in O(1), and a belt
        /// that cannot be reduced further by <see cref="TerrainPlanner.GradeBeltLine"/> is marked settled at its non-belt tile version so it is
        /// never retried endlessly (and cannot ping-pong with another settled belt on the same tile) until a real edit touches its tiles again.
        /// </summary>
        public void MaintainBeltGrade(DgmTileStore store)
        {
            if (store == null) return;
            if (store.PlanFallbacks != _fallbacksSeen) { _fallbacksSeen = store.PlanFallbacks; ++PlanResolves; PlanHeights(store); }   // a belt was graded from the ground because its plan was outgrown: the whole network plans again on the ground as it is now
            long totalGen = store.TotalNonBeltWriteGen;
            if (totalGen == _lastBeltCheckTotalGen && Segments.Count == _lastBeltCheckSegCount)
                return;

            RegisterProtectedBelts(store);
            double limit = TerrainPlanner.BeltMaxGradeDeg + TerrainPlanner.GradeToleranceDeg * 0.5;
            bool prevFlag = store.InMaintainBeltGrade;
            store.InMaintainBeltGrade = true;
            try {
                foreach (var seg in Segments) {
                    if (!IsGroundBelt(seg)) continue;
                    long tileGenHash = ComputeBeltTileGenHash(store, seg);
                    if (_beltLastCheckedGen.TryGetValue(seg, out long prevHash) && prevHash == tileGenHash)
                        continue;
                    if (TerrainPlanner.MaxGradeDeg(store, seg.Points) > limit) {
                        using (SimPerfCensus.Measure("GradeBeltLine:" + seg.Name))
                            _pendingTouchedTiles.AddRange(TerrainPlanner.GradeBeltLine(store, seg.Points));
                        ++BeltRegrades; RegradedNames.Add(seg.Name);
                        if (TerrainPlanner.MaxGradeDeg(store, seg.Points) > limit)
                            ++SettledUnreducibleBelts;
                    }
                    _beltLastCheckedGen[seg] = tileGenHash;
                }
            } finally {
                store.InMaintainBeltGrade = prevFlag;
            }
            _lastBeltCheckTotalGen = store.TotalNonBeltWriteGen;
            _lastBeltCheckSegCount = Segments.Count;
        }

        /// <summary> Grades the belt line on a planum (<see cref="TerrainPlanner.GradeBeltLine"/>) and returns it. </summary>
        List<Vector2> OnPlanum(DgmTileStore store, List<Vector2> line)
        {
            if (store != null) _pendingTouchedTiles.AddRange(TerrainPlanner.GradeBeltLine(store, line));
            return line;
        }

        public List<ConveyorNode> Nodes { get; } = new List<ConveyorNode>();
        public List<ConveyorSegment> Segments { get; } = new List<ConveyorSegment>();

        public ConveyorNode ExcavatorFeed { get; private set; }
        public ConveyorNode Bandverteiler { get; private set; }
        public ConveyorNode TripperBsw { get; private set; }
        public ConveyorNode SpreaderNode { get; private set; }
        public ConveyorNode CoalBunker { get; private set; }

        public ConveyorSegment FaceSegment { get; private set; }
        public ConveyorSegment CoalSegment { get; private set; }
        public ConveyorSegment DumpBenchSegment { get; private set; }
        public ConveyorSegment BswBridgeSegment { get; private set; }

        internal void SetHubRoots(ConveyorNode bv, ConveyorNode bunker, ConveyorSegment coal)
        { Bandverteiler = bv; CoalBunker = bunker; CoalSegment = coal; }
        internal void SetPrimaryFace(ConveyorNode feed, ConveyorSegment face)
        { ExcavatorFeed = feed; FaceSegment = face; }
        internal void SetPrimaryDump(ConveyorNode bsw, ConveyorNode spreader, ConveyorSegment dump, ConveyorSegment bridge)
        { TripperBsw = bsw; SpreaderNode = spreader; DumpBenchSegment = dump; BswBridgeSegment = bridge; }

        /// <summary>
        /// Rated flow of the belts that feed one spreader (connecting belt from the distributor and the tripper-car bridge), bank m3/h. Default: the
        /// excavator class's 10,000 loose m3/h (legacy). <see cref="CitedRatings.SpreaderLineBankM3PerHour"/> is the cited value (concept doc 9.12).
        /// Applies to belts built after it is set.
        /// </summary>
        public double SpreaderLineCapacityBankM3PerHour { get; set; } = 10000.0 / 1.25;
        public Dictionary<string, ConveyorSegment> FaceSegmentsById { get; } = new Dictionary<string, ConveyorSegment>();
        public Dictionary<string, ConveyorSegment> FaceBenchByExcavatorId { get; } = new Dictionary<string, ConveyorSegment>();
        public Dictionary<string, ConveyorNode> HopperByExcavatorId { get; } = new Dictionary<string, ConveyorNode>();
        public Dictionary<string, double> HopperDistanceByExcavatorId { get; } = new Dictionary<string, double>();
        public Dictionary<string, ConveyorSegment> LoaderBridgeByExcavatorId { get; } = new Dictionary<string, ConveyorSegment>();
        public Dictionary<string, bool> LoaderBridgeConnectedById { get; } = new Dictionary<string, bool>();
        public Dictionary<string, ConveyorSegment> DumpBenchBySpreaderId { get; } = new Dictionary<string, ConveyorSegment>();
        public Dictionary<string, ConveyorSegment> BridgeBySpreaderId { get; } = new Dictionary<string, ConveyorSegment>();
        public Dictionary<string, ConveyorNode> BswBySpreaderId { get; } = new Dictionary<string, ConveyorNode>();
        public Dictionary<string, ConveyorNode> SpreaderNodesById { get; } = new Dictionary<string, ConveyorNode>();
        public List<Vector2> TransferStations { get; } = new List<Vector2>();

        public double TotalEnqueuedBankM3 { get; private set; }
        /// <summary> bank m3 that was still on the belts or in their queues when the topology was rebuilt and so left the network </summary>
        public double DiscardedOnRebuildBankM3 { get; private set; }
        public double CoalDeliveredBankM3 { get; private set; }
        /// <summary> switch the flow to another spreader when the class's spreader belt is full (see ResolveAtBandverteiler); off = hold the packet at the distributor </summary>
        public bool TakeoverWhenFull { get; set; } = true;
        /// <summary> bank m3 the distribution point sent to another spreader than its class's because that one's belt was full (counted once per routing decision) </summary>
        public double TakeoverBankM3 { get; private set; }
        /// <summary> The takeover target among the other spreaders' links: never a full one; the least loaded; ties go to the first (deterministic). -1: none can take it. </summary>
        internal static int PickTakeoverCandidate(IReadOnlyList<(bool full, double loadBankM3)> candidates)
        {
            int best = -1; double bestLoad = double.MaxValue;
            for (int i = 0; i < candidates.Count; ++i) {
                if (candidates[i].full) continue;
                if (candidates[i].loadBankM3 < bestLoad - 1e-9) { bestLoad = candidates[i].loadBankM3; best = i; }
            }
            return best;
        }
        public double OverburdenDeliveredBankM3 { get; private set; }
        public FlopGateState LastFlopGateState { get; private set; } = FlopGateState.Idle;
        public int FlopGateSwitchCount { get; private set; }
        public double CoalDilutionPercent { get; private set; }
        public CoalBunkerState Bunker { get; } = new CoalBunkerState();
        /// <summary>
        /// Starts a new run on the network just built: the run counters (enqueued, delivered, dropped at rebuild, dilution) go back to zero. The bunker is a stock that
        /// carries over and keeps its own cumulative books, so it is not reset here.
        /// </summary>
        public void ResetRunCounters()
        {
            TotalEnqueuedBankM3 = 0; CoalDeliveredBankM3 = 0; OverburdenDeliveredBankM3 = 0; DiscardedOnRebuildBankM3 = 0;
            _wheelFeed.Clear();
            InvalidateBeltGradeCache();
            _totalCutCoalForDilution = 0; _totalMixedObInCoalCuts = 0; CoalDilutionPercent = 0;
        }

        double _totalCutCoalForDilution;
        double _totalMixedObInCoalCuts;

        public double OverburdenInTransitBankM3
        {
            get
            {
                double sum = 0;
                foreach (var s in Segments)
                {
                    foreach (var p in s.Packets) if (p.MaterialClass != 3) sum += p.BankVolumeM3;
                    foreach (var p in s.Queue) if (p.MaterialClass != 3) sum += p.BankVolumeM3;
                }
                foreach (var feed in _wheelFeed.Values) foreach (var p in feed) if (p.MaterialClass != 3) sum += p.BankVolumeM3;
                return sum;
            }
        }

        public double CoalInTransitBankM3
        {
            get
            {
                double sum = 0;
                foreach (var s in Segments)
                {
                    foreach (var p in s.Packets) if (p.MaterialClass == 3) sum += p.BankVolumeM3;
                    foreach (var p in s.Queue) if (p.MaterialClass == 3) sum += p.BankVolumeM3;
                }
                foreach (var feed in _wheelFeed.Values) foreach (var p in feed) if (p.MaterialClass == 3) sum += p.BankVolumeM3;
                return sum;
            }
        }

        public double CurrentThroughputM3PerHour
        {
            get
            {
                double m3 = 0;
                foreach (var s in Segments)
                    foreach (var p in s.Packets)
                        m3 += p.BankVolumeM3;
                double totalLen = Segments.Sum(s => s.LengthM);
                if (totalLen < 1.0) return 0;
                double avgSpeed = 7.5;
                return (m3 / totalLen) * avgSpeed * 3600.0;
            }
        }

        public void BuildTopology(DgmTileStore store, Vector2 excPos, IReadOnlyList<Vector2> dumpLine, Vector2? coalBunkerPos = null, IReadOnlyList<Vector2> benchLine = null, bool faceOnRight = true)
        {
            var dumpPts = (dumpLine != null && dumpLine.Count >= 2)
                ? dumpLine.ToList()
                : new List<Vector2> { excPos + new Vector2(-500f, -350f), excPos + new Vector2(100f, -350f) };
            BuildMultiTopology(store,
                new[] { ("exc0", excPos, benchLine, faceOnRight) },
                new[] { ("spreader0", (IReadOnlyList<Vector2>)dumpPts) },
                coalBunkerPos);
        }

        public void BuildMultiTopology(
            DgmTileStore store,
            IReadOnlyList<(string id, Vector2 pos)> excavators,
            IReadOnlyList<(string id, IReadOnlyList<Vector2> dumpLine)> spreaders,
            Vector2? coalBunkerPos = null,
            Vector2? bandverteilerPos = null)
        {
            var expanded = excavators.Select(e => (e.id, e.pos, (IReadOnlyList<Vector2>)null, true)).ToList();
            BuildMultiTopology(store, expanded, spreaders, coalBunkerPos, bandverteilerPos);
        }

        public void BuildMultiTopology(
            DgmTileStore store,
            IReadOnlyList<(string id, Vector2 pos, IReadOnlyList<Vector2> benchLine, bool faceOnRight)> excavators,
            IReadOnlyList<(string id, IReadOnlyList<Vector2> dumpLine)> spreaders,
            Vector2? coalBunkerPos = null,
            Vector2? bandverteilerPos = null)
        {
            // a rebuild drops what was still on the old belts; book it so the balance does not show it as an unexplained residual
            DiscardedOnRebuildBankM3 += OverburdenInTransitBankM3 + CoalInTransitBankM3 - WheelFeedBankM3();   // the wheels keep their material: it goes onto the new belts
            // ... except the wheel of an excavator the new network no longer has: nothing would ever release it, so it is dropped and booked like the belts
            var keptIds = new HashSet<string>(excavators.Select(e => e.id ?? ""));
            foreach (var key in _wheelFeed.Keys.Where(k => k.Length > 0 && !keptIds.Contains(k)).ToList()) {
                DiscardedOnRebuildBankM3 += _wheelFeed[key].Sum(p => p.BankVolumeM3);
                _wheelFeed.Remove(key);
            }
            Nodes.Clear();
            Segments.Clear();
            InvalidateBeltGradeCache();
            FaceSegmentsById.Clear();
            FaceBenchByExcavatorId.Clear();
            HopperByExcavatorId.Clear();
            HopperDistanceByExcavatorId.Clear();
            LoaderBridgeByExcavatorId.Clear();
            LoaderBridgeConnectedById.Clear();
            DumpBenchBySpreaderId.Clear();
            BridgeBySpreaderId.Clear();
            BswBySpreaderId.Clear();
            SpreaderNodesById.Clear();
            TransferStations.Clear();

            float w = (float)(store?.WidthMetres ?? 10000);
            float h = (float)(store?.HeightMetres ?? 10000);
            Vector2 ClampPt(Vector2 p) => new Vector2(Math.Clamp(p.X, 60f, w - 60f), Math.Clamp(p.Y, 60f, h - 60f));
            double Elev(Vector2 p) => store != null ? store.SampleHeight(p.X, p.Y) : 0.0;

            Vector2 avgExc = excavators.Count > 0
                ? new Vector2(excavators.Average(e => e.pos.X), excavators.Average(e => e.pos.Y))
                : new Vector2(w * 0.5f, h * 0.5f);
            Vector2 firstDump = spreaders.Count > 0 && spreaders[0].dumpLine.Count > 0
                ? ClampPt(spreaders[0].dumpLine[0])
                : ClampPt(avgExc + new Vector2(-400f, -300f));

            Vector2 bvPos = ClampPt(bandverteilerPos ?? new Vector2(
                0.5f * (avgExc.X + firstDump.X),
                Math.Min(avgExc.Y, firstDump.Y) - 180f));
            Vector2 bunkerPos = ClampPt(coalBunkerPos ?? new Vector2(bvPos.X + 420f, bvPos.Y - 260f));

            Bandverteiler = new ConveyorNode("bv", ConveyorNodeKind.Bandverteiler, bvPos, Elev(bvPos));
            CoalBunker = new ConveyorNode("bunker", ConveyorNodeKind.CoalBunker, bunkerPos, Elev(bunkerPos));
            Nodes.Add(Bandverteiler);
            Nodes.Add(CoalBunker);

            CoalSegment = new ConveyorSegment("Kohleband -> Kraftwerk", Bandverteiler, CoalBunker,
                OnPlanum(store, TerrainPlanner.PlanConveyorRoute(store, bvPos, bunkerPos, 15f)), isShiftable: false, isCoalBranch: true);
            Segments.Add(CoalSegment);

            for (int i = 0; i < excavators.Count; ++i) {
                var (id, pos, benchLine, faceOnRight) = excavators[i];
                Vector2 pA, pB;
                if (benchLine != null && benchLine.Count >= 2 && Vector2.Distance(benchLine[0], benchLine[benchLine.Count - 1]) > 10f) {
                    Vector2 dir = Vector2.Normalize(benchLine[benchLine.Count - 1] - benchLine[0]);
                    // Strossenband sits on the back/bench side well behind the excavator crawlers
                    Vector2 away = faceOnRight ? new Vector2(-dir.Y, dir.X) : new Vector2(dir.Y, -dir.X);
                    pA = benchLine[0] + away * 115f;
                    pB = benchLine[benchLine.Count - 1] + away * 115f;
                    float segLen = Vector2.Distance(pA, pB);
                    if (segLen < 320f) {
                        Vector2 mid = 0.5f * (pA + pB);
                        pA = mid - dir * 180f;
                        pB = mid + dir * 180f;
                    }
                } else {
                    Vector2 toBv = Vector2.DistanceSquared(bvPos, pos) > 100f ? Vector2.Normalize(bvPos - pos) : Vector2.UnitX;
                    Vector2 perp = new Vector2(-toBv.Y, toBv.X);
                    Vector2 back = pos - toBv * 55f;
                    pA = back - perp * 260f;
                    pB = back + perp * 260f;
                }
                pA = ClampPt(pA);
                pB = ClampPt(pB);
                bool aCloserToBv = Vector2.DistanceSquared(pA, bvPos) < Vector2.DistanceSquared(pB, bvPos);
                Vector2 tailPt = aCloserToBv ? pB : pA;
                Vector2 headPt = aCloserToBv ? pA : pB;

                var tailNode = new ConveyorNode(id, ConveyorNodeKind.ExcavatorFeed, tailPt, Elev(tailPt));
                var headNode = new ConveyorNode($"drive_{id}", ConveyorNodeKind.FaceDriveStation, headPt, Elev(headPt));
                var faceBenchSeg = new ConveyorSegment($"Strossenband ({id})", tailNode, headNode,
                    OnPlanum(store, new List<Vector2> { tailPt, headPt }), isShiftable: true);
                var faceLinkSeg = new ConveyorSegment($"Sammelband ({id})", headNode, Bandverteiler,
                    OnPlanum(store, NoBacktrack(TerrainPlanner.PlanConveyorRoute(store, headPt, bvPos, 15f), bvPos)), isShiftable: false);

                double hopperDist = faceBenchSeg.ProjectDistance(pos);
                Vector2 hopperPt = faceBenchSeg.SamplePointAt(hopperDist);
                bool connected = Vector2.Distance(pos, hopperPt) <= 140f;
                var hopperNode = new ConveyorNode($"hopper_{id}", ConveyorNodeKind.HopperCar, hopperPt, Elev(hopperPt));
                var bridgeSeg = new ConveyorSegment($"Beladegeraet ({id})", hopperNode, hopperNode,
                    new List<Vector2> { connected ? pos : hopperPt, hopperPt }, isShiftable: false);

                Nodes.Add(tailNode);
                Nodes.Add(headNode);
                Nodes.Add(hopperNode);
                Segments.Add(faceBenchSeg);
                Segments.Add(faceLinkSeg);
                Segments.Add(bridgeSeg);

                FaceBenchByExcavatorId[id] = faceBenchSeg;
                FaceSegmentsById[id] = faceBenchSeg;
                HopperByExcavatorId[id] = hopperNode;
                HopperDistanceByExcavatorId[id] = hopperDist;
                LoaderBridgeByExcavatorId[id] = bridgeSeg;
                LoaderBridgeConnectedById[id] = connected;
                TransferStations.Add(headPt);
                if (i == 0) { ExcavatorFeed = hopperNode; FaceSegment = faceBenchSeg; }
            }

            for (int j = 0; j < spreaders.Count; ++j) {
                var (sid, line) = spreaders[j];
                var pts = (line != null && line.Count >= 2 ? line : new[] { firstDump, firstDump + new Vector2(500f, 0f) }).Select(ClampPt).ToList();
                Vector2 dumpStart = pts[0];
                Vector2 dumpDir = Vector2.DistanceSquared(pts[pts.Count - 1], dumpStart) > 1f
                    ? Vector2.Normalize(pts[pts.Count - 1] - dumpStart)
                    : Vector2.UnitX;
                Vector2 dumpPerp = new Vector2(-dumpDir.Y, dumpDir.X);
                float perpM = (float)SpreaderAgent.BridgePerpOffsetM;
                float alongM = (float)SpreaderAgent.BridgeAlongOffsetM;
                Vector2 candPos = dumpStart + dumpDir * alongM + dumpPerp * perpM;
                if (store != null && (candPos.X < 40f || candPos.X > (float)store.WidthMetres - 40f || candPos.Y < 40f || candPos.Y > (float)store.HeightMetres - 40f)) {
                    Vector2 altPos = dumpStart - dumpDir * alongM + dumpPerp * perpM;
                    if (altPos.X >= 40f && altPos.X <= (float)store.WidthMetres - 40f && altPos.Y >= 40f && altPos.Y <= (float)store.HeightMetres - 40f)
                        candPos = altPos;
                }
                Vector2 spPos = ClampPt(candPos);
                var bsw = new ConveyorNode($"bsw_{sid}", ConveyorNodeKind.TripperCarBsw, dumpStart, Elev(dumpStart));
                var spNode = new ConveyorNode(sid, ConveyorNodeKind.Spreader, spPos, Elev(spPos));
                Nodes.Add(bsw);
                Nodes.Add(spNode);
                BswBySpreaderId[sid] = bsw;
                SpreaderNodesById[sid] = spNode;

                var linkSeg = new ConveyorSegment($"Verbindungsband -> {sid}", Bandverteiler, bsw,
                    OnPlanum(store, TerrainPlanner.PlanConveyorRoute(store, bvPos, dumpStart, 15f)), isShiftable: false);
                var dumpSeg = new ConveyorSegment($"Kippstrossenband ({sid})", bsw, bsw, pts, isShiftable: true);
                var bridgeSeg = new ConveyorSegment($"BSW -> {sid}", bsw, spNode,
                    new List<Vector2> { bsw.Position, spNode.Position }, isShiftable: false);
                linkSeg.CapacityBankM3PerHour = SpreaderLineCapacityBankM3PerHour;
                bridgeSeg.CapacityBankM3PerHour = SpreaderLineCapacityBankM3PerHour;
                Segments.Add(linkSeg);
                Segments.Add(dumpSeg);
                Segments.Add(bridgeSeg);
                DumpBenchBySpreaderId[sid] = dumpSeg;
                BridgeBySpreaderId[sid] = bridgeSeg;

                if (j == 0) {
                    TripperBsw = bsw;
                    SpreaderNode = spNode;
                    DumpBenchSegment = dumpSeg;
                    BswBridgeSegment = bridgeSeg;
                }
            }

            foreach (var seg in Segments) {
                for (int k = 1; k + 1 < seg.Points.Count; ++k) {
                    Vector2 pt = seg.Points[k];
                    if (!TransferStations.Any(t => Vector2.DistanceSquared(t, pt) < 400f))
                        TransferStations.Add(pt);
                }
            }            store.StandsChanged = () => PlanHeights(store);
            PlanHeights(store);   // the plan comes from the ground as it is before any belt is graded
            foreach (var kv in DumpBenchBySpreaderId) if (kv.Value.Points != null && kv.Value.Points.Count >= 2 && TerrainPlanner.MaxGradeDeg(store, new List<Vector2>(kv.Value.Points)) > TerrainPlanner.BeltMaxGradeDeg + TerrainPlanner.GradeToleranceDeg * 0.5) _pendingTouchedTiles.AddRange(TerrainPlanner.GradeBeltLine(store, kv.Value.Points));   // a dump bench rail whose ground is above the belt limit is graded (a rail on gentle ground is left as it is: the spreader dumps on that ground); the bench is checked at the belt limit like a belt, I2); it is in the plan, so it meets the belts beside it
            RegisterProtectedBelts(store);
        }

        /// <summary> hard feasibility: can the ground belts be planned within the grading's own slope (80 % of the limit) with a stand at <paramref name="c"/> pinned to the ground there? </summary>
        bool StandIsReachable(DgmTileStore store, Vector2 c, double standR)
        {
            var belts = new List<(string, IReadOnlyList<Vector2>)>();
            foreach (var seg in Segments) if (IsGroundBelt(seg)) belts.Add((seg.Name, seg.Points));
            var r = NetworkPlan.Plan(store, belts, NetworkPlan.HardSlope, new[] { (c, standR + DgmTileStore.StandPinMarginM, (double)store.SampleHeight(c.X, c.Y)) });
            return r.Feasible;
        }

        /// <summary> The height plan of the ground belts, made on the ground before the first belt was graded (shadow: nothing is graded from it yet), null without a terrain </summary>
        public NetworkPlan.Result HeightPlan { get; private set; }
        int _fallbacksSeen;
        /// <summary> how often the network plan was solved again because a belt had outgrown its plan (see <see cref="DgmTileStore.PlanFallbacks"/>) </summary>
        public int PlanResolves { get; private set; }
        void PlanHeights(DgmTileStore store)
        {
            HeightPlan = null;
            if (store == null || store.Tiles == null) return;
            var belts = new List<(string, IReadOnlyList<Vector2>)>();
            foreach (var seg in Segments) if (IsGroundBelt(seg)) belts.Add((seg.Name, seg.Points));
            HeightPlan = NetworkPlan.Plan(store, belts);
            store.StandReachable = store.UseNetworkPlan ? (Func<Vector2, double, bool>)((c, r) => StandIsReachable(store, c, r)) : null;
            store.ClearBeltPlans();
            if (store.UseNetworkPlan && HeightPlan.Feasible) foreach (var kv in HeightPlan.Profiles) store.SetBeltPlan(kv.Key, kv.Value.pts, kv.Value.z);
        }

        /// <summary>
        /// A belt leaves its node towards its destination: leading route points that lie behind the node (the route search sometimes starts with a spur back over the incoming belt)
        /// are dropped, so two belts that meet at a node never run side by side with overlapping corridors (I2 at the joint: the first 25 m of such a spur made a 25 deg step).
        /// </summary>
        public static List<Vector2> NoBacktrack(List<Vector2> route, Vector2 dest)
        {
            if (route == null || route.Count < 3) return route;
            var r = new List<Vector2>(route);
            Vector2 to = dest - r[0];
            while (r.Count > 2 && Vector2.Dot(r[1] - r[0], to) < 0f) r.RemoveAt(1);
            return r;
        }

        /// <summary>
        /// True for a belt that lies on the ground (invariant I2 grades it and keeps it within the belt limit). Not ground belts: the dump bench rails (their own height is the dump),
        /// and the bridges that machines carry (loader bridge, BSW bridge): their incline follows the machine positions and is a separate item of the design note.
        /// </summary>
        public static bool IsGroundBelt(ConveyorSegment seg)
            => seg.From != seg.To && seg.Points != null && seg.Points.Count >= 2 && !seg.Name.StartsWith("Beladegeraet") && !seg.Name.StartsWith("BSW ->");

        readonly List<IReadOnlyList<Vector2>> _registeredLines = new List<IReadOnlyList<Vector2>>();
        /// <summary> Registers every belt line that must stay within the belt grade limit with the store (invariant I2): all belts except the dump bench rails and the loader bridges. </summary>
        public void RegisterProtectedBelts(DgmTileStore store)
        {
            if (store == null) return;
            var current = new HashSet<IReadOnlyList<Vector2>>();
            foreach (var seg in Segments)
                if (IsGroundBelt(seg)) { store.ProtectLine(seg.Points, seg.Name); current.Add(seg.Points); }
            foreach (var old in _registeredLines) if (!current.Contains(old)) store.UnprotectLine(old);   // a belt that was moved got a new line: the old one is not a belt any more (#3060: it would refuse cuts where the belt no longer is)
            _registeredLines.Clear(); _registeredLines.AddRange(current);
            store.RepairAllProtectedLines();
        }

        /// <summary>
        /// Moves ONLY the mobile Trichterwagen (hopper car) along its fixed straight Strossenband and updates the
        /// articulated Beladegeraet bridge endpoints. The Strossenband itself never drags behind the excavator.
        /// </summary>
        public void UpdateExcavatorTail(DgmTileStore store, Vector2 excPos, float excYaw, string excavatorId = null, bool disconnectSteepBridge = false)
        {
            string key = excavatorId ?? FaceBenchByExcavatorId.Keys.FirstOrDefault();
            if (string.IsNullOrEmpty(key) || !FaceBenchByExcavatorId.TryGetValue(key, out var faceBench)) return;

            double dist = faceBench.ProjectDistance(excPos);
            Vector2 hopperPt = faceBench.SamplePointAt(dist);
            if (store != null) {
                hopperPt.X = Math.Clamp(hopperPt.X, 40f, (float)store.WidthMetres - 40f);
                hopperPt.Y = Math.Clamp(hopperPt.Y, 40f, (float)store.HeightMetres - 40f);
            }
            HopperDistanceByExcavatorId[key] = dist;

            if (HopperByExcavatorId.TryGetValue(key, out var hopper)) {
                hopper.Position = hopperPt;
                if (store != null) hopper.ElevationM = store.SampleHeight(hopperPt.X, hopperPt.Y);
            }

            float bridgeDist = Vector2.Distance(excPos, hopperPt);
            bool connected = bridgeDist <= 140f;
            if (connected && disconnectSteepBridge && store != null && bridgeDist >= 1f) {
                double dz = Math.Abs(store.SampleHeight(excPos.X, excPos.Y) - store.SampleHeight(hopperPt.X, hopperPt.Y));
                double tanLim = Math.Tan((TerrainPlanner.BeltMaxGradeDeg + TerrainPlanner.GradeToleranceDeg * 0.85) * Math.PI / 180.0);
                if (dz / bridgeDist > tanLim) connected = false;
            }
            LoaderBridgeConnectedById[key] = connected;
            if (LoaderBridgeByExcavatorId.TryGetValue(key, out var bridge) && bridge.Points.Count >= 2) {
                bridge.Points[0] = connected ? excPos : hopperPt;
                bridge.Points[1] = hopperPt;
                bridge.RecomputeLength();
            }
        }

        /// <summary>
        /// Syncs the BSW and spreader nodes (and their connecting bridge segment) to the live simulated positions.
        /// Note: <see cref="SpreaderAgent.SyncPoseFromBsw"/> tracks the perpendicular crawler offset
        /// (<see cref="SpreaderAgent.BridgePerpOffsetM"/> = 45 m), whereas initial network layouts use the angled
        /// physical bridge length (<see cref="SpreaderAgent.BridgeLengthM"/> = 130 m).
        /// </summary>
        public void UpdateBswAndSpreader(DgmTileStore store, Vector2 bswPos, Vector2 spreaderPos, string spreaderId = null)
        {
            ConveyorNode bsw = spreaderId != null && BswBySpreaderId.TryGetValue(spreaderId, out var bn) ? bn : TripperBsw;
            ConveyorNode spNode = spreaderId != null && SpreaderNodesById.TryGetValue(spreaderId, out var sn) ? sn : SpreaderNode;
            ConveyorSegment bridge = spreaderId != null && BridgeBySpreaderId.TryGetValue(spreaderId, out var br) ? br : BswBridgeSegment;
            if (bsw == null || spNode == null || bridge == null) return;
            bsw.Position = bswPos;
            spNode.Position = spreaderPos;
            if (store != null) {
                bsw.ElevationM = store.SampleHeight(bswPos.X, bswPos.Y);
                spNode.ElevationM = store.SampleHeight(spreaderPos.X, spreaderPos.Y);
            }
            if (bridge.Points.Count >= 2) {
                bridge.Points[0] = bswPos;
                bridge.Points[1] = spreaderPos;
                bridge.RecomputeLength();
            }
        }

        /// <summary>
        /// R2b (concept doc 9.11): material a wheel has cut but not yet delivered, per excavator. <see cref="EnqueueCut"/> with <c>metered</c> puts a cut here,
        /// and <see cref="ReleaseWheelFeed"/> moves it onto the face belt at the excavator's dig rate, so a hopper never receives a whole strip at once.
        /// Counted as enqueued and in transit.
        /// </summary>
        readonly Dictionary<string, List<BeltPacket>> _wheelFeed = new Dictionary<string, List<BeltPacket>>();

        /// <summary> bank m3 cut by <paramref name="excavatorId"/>'s wheel and not yet on its face belt (all excavators when null) </summary>
        public double WheelFeedBankM3(string excavatorId = null)
        {
            double sum = 0.0;
            foreach (var kv in _wheelFeed)
                if (excavatorId == null || kv.Key == excavatorId)
                    foreach (var p in kv.Value) sum += p.BankVolumeM3;
            return sum;
        }

        /// <summary>
        /// Moves up to <paramref name="maxBankM3"/> of <paramref name="excavatorId"/>'s wheel feed onto its face belt (packets split, order kept), and no more
        /// than the face buffer has room for. Returns the bank m3 moved.
        /// </summary>
        public double ReleaseWheelFeed(string excavatorId, double maxBankM3)
        {
            string key = excavatorId ?? "";
            if (maxBankM3 <= 0.0 || !_wheelFeed.TryGetValue(key, out var feed) || feed.Count == 0) return 0.0;
            ConveyorSegment faceSeg = FaceSegmentsById.TryGetValue(key, out var fs) ? fs : FaceSegment;
            if (faceSeg == null || faceSeg.IsBufferFull) return 0.0;
            maxBankM3 = Math.Min(maxBankM3, faceSeg.BufferBankM3 - faceSeg.QueueBankM3);   // the hopper never holds more than its volume
            double startDist = HopperDistanceByExcavatorId.TryGetValue(key, out double d) ? d : 0.0;
            double moved = 0.0;
            while (feed.Count > 0 && maxBankM3 - moved > 1e-9) {
                var p = feed[0];
                double take = Math.Min(p.BankVolumeM3, maxBankM3 - moved);
                if (take >= p.BankVolumeM3 - 1e-12) {
                    feed.RemoveAt(0);
                    faceSeg.OfferAt(p, startDist);
                    moved += p.BankVolumeM3;
                } else {
                    faceSeg.OfferAt(new BeltPacket {
                        MaterialClass = p.MaterialClass, BankVolumeM3 = take, TargetSpreaderId = p.TargetSpreaderId, HasAssay = p.HasAssay,
                        CalorificMJPerKg = p.CalorificMJPerKg, AshPercent = p.AshPercent, SulphurPercent = p.SulphurPercent
                    }, startDist);
                    p.BankVolumeM3 -= take;
                    moved += take;
                }
            }
            return moved;
        }

        public void EnqueueCut(double[] bankDeltaByClass, string excavatorId = null, string targetSpreaderId = null,
            double? coalCalMJPerKg = null, double? coalAshPct = null, double? coalSulphurPct = null, bool metered = false)
        {
            string key = excavatorId ?? FaceBenchByExcavatorId.Keys.FirstOrDefault() ?? "";
            ConveyorSegment faceSeg = !string.IsNullOrEmpty(key) && FaceSegmentsById.TryGetValue(key, out var fs) ? fs : FaceSegment;
            if (faceSeg == null || bankDeltaByClass == null) return;

            double coalInCut = bankDeltaByClass.Length > 3 ? Math.Max(0.0, bankDeltaByClass[3]) : 0.0;
            double obInCut = 0.0;
            for (int c = 0; c < bankDeltaByClass.Length; ++c)
                if (c != 3 && bankDeltaByClass[c] > 0.0) obInCut += bankDeltaByClass[c];
            if (coalInCut > 0.01 && obInCut > 0.01) {
                _totalCutCoalForDilution += coalInCut;
                _totalMixedObInCoalCuts += obInCut;
                CoalDilutionPercent = 100.0 * _totalMixedObInCoalCuts / (_totalCutCoalForDilution + _totalMixedObInCoalCuts);
                Bunker.DilutionPercent = CoalDilutionPercent;
            }

            bool hasAssay = coalCalMJPerKg.HasValue && coalAshPct.HasValue && coalSulphurPct.HasValue;
            double cal = coalCalMJPerKg ?? 10.8;
            double ash = coalAshPct ?? 5.2;
            double sul = coalSulphurPct ?? 0.35;

            double startDist = !string.IsNullOrEmpty(key) && HopperDistanceByExcavatorId.TryGetValue(key, out double d) ? d : 0.0;
            for (int c = 0; c < bankDeltaByClass.Length; ++c) {
                double vol = bankDeltaByClass[c];
                if (vol <= 0.01) continue;
                var pkt = new BeltPacket {
                    MaterialClass = c,
                    BankVolumeM3 = vol,
                    TargetSpreaderId = targetSpreaderId,
                    HasAssay = c == 3 && hasAssay,
                    CalorificMJPerKg = c == 3 ? cal : 0.0,
                    AshPercent = c == 3 ? ash : 0.0,
                    SulphurPercent = c == 3 ? sul : 0.0
                };
                if (metered) {
                    if (!_wheelFeed.TryGetValue(key, out var feed)) _wheelFeed[key] = feed = new List<BeltPacket>();
                    feed.Add(pkt);
                } else {
                    faceSeg.OfferAt(pkt, startDist);
                }
                TotalEnqueuedBankM3 += vol;
            }
        }

        /// <summary>
        /// Shifts a face conveyor (Strossenband) laterally by <paramref name="lateralOffsetM"/> metres (Bandruecken).
        /// </summary>
        public void ShiftFaceConveyor(DgmTileStore store, string excavatorId, float lateralOffsetM)
        {
            string key = excavatorId ?? FaceBenchByExcavatorId.Keys.FirstOrDefault();
            if (string.IsNullOrEmpty(key) || !FaceBenchByExcavatorId.TryGetValue(key, out var bench) || bench.Points.Count < 2) return;
            Vector2 dir = bench.Points[bench.Points.Count - 1] - bench.Points[0];
            if (dir.LengthSquared() < 1f) return;
            dir = Vector2.Normalize(dir);
            Vector2 normal = new Vector2(-dir.Y, dir.X) * lateralOffsetM;
            float w = (float)(store?.WidthMetres ?? 10000);
            float h = (float)(store?.HeightMetres ?? 10000);
            for (int i = 0; i < bench.Points.Count; ++i) {
                Vector2 p = bench.Points[i] + normal;
                bench.Points[i] = new Vector2(Math.Clamp(p.X, 60f, w - 60f), Math.Clamp(p.Y, 60f, h - 60f));
            }
            bench.RecomputeLength();
            InvalidateBeltGradeCache(bench);
            if (store != null) { _pendingTouchedTiles.AddRange(TerrainPlanner.GradeBeltLine(store, bench.Points)); store.RepairProtectedLine(bench.Points); }
            bench.From.Position = bench.Points[0];   // invariant I2: the nodes move with the belt ends, no gap
            bench.To.Position = bench.Points[bench.Points.Count - 1];
            if (store != null) bench.From.ElevationM = store.SampleHeight(bench.Points[0].X, bench.Points[0].Y);
            if (store != null) bench.To.ElevationM = store.SampleHeight(bench.Points[bench.Points.Count - 1].X, bench.Points[bench.Points.Count - 1].Y);
            var link = Segments.FirstOrDefault(s => s.From == bench.To && s.To == Bandverteiler);
            if (link != null && link.Points.Count >= 2) {
                // invariant I2 at the point of change: the link belt is laid again from its new end and graded, never left on the old route
                Vector2 to = link.Points[link.Points.Count - 1];
                var np = store != null ? OnPlanum(store, TerrainPlanner.PlanConveyorRoute(store, bench.Points[bench.Points.Count - 1], to, 15f)) : null;
                bool laid = np != null && np.Count >= 2;
                if (laid) { link.Points.Clear(); link.Points.AddRange(np); } else link.Points[0] = bench.Points[bench.Points.Count - 1];
                link.RecomputeLength();
                InvalidateBeltGradeCache(link);
                // the link now on its new route (or kept on the old one with a moved end) is graded and checked as the registered line it is
                if (store != null) { if (!laid) _pendingTouchedTiles.AddRange(TerrainPlanner.GradeBeltLine(store, link.Points)); store.RepairProtectedLine(link.Points); store.RepairProtectedLine(bench.Points); }   // the link's grading may have touched the ground at the bench end: the bench is checked again
            }
        }

        /// <summary>
        /// Shifts the dump bench conveyor (Bandruecken) laterally by <paramref name="lateralOffsetM"/> metres.
        /// </summary>
        public void ShiftDumpConveyor(DgmTileStore store, float lateralOffsetM)
            => ShiftDumpConveyor(store, null, lateralOffsetM);

        /// <summary>
        /// Shifts a specific spreader's dump bench conveyor (or the primary dump bench when <paramref name="spreaderId"/> is null) laterally.
        /// </summary>
        public void ShiftDumpConveyor(DgmTileStore store, string spreaderId, float lateralOffsetM)
        {
            ConveyorSegment seg = (!string.IsNullOrEmpty(spreaderId) && DumpBenchBySpreaderId.TryGetValue(spreaderId, out var sb)) ? sb : DumpBenchSegment;
            if (seg == null || seg.Points.Count < 2) return;
            Vector2 dir = seg.Points[seg.Points.Count - 1] - seg.Points[0];
            if (dir.LengthSquared() < 1f) return;
            dir = Vector2.Normalize(dir);
            Vector2 normal = new Vector2(-dir.Y, dir.X) * lateralOffsetM;
            float w = (float)(store?.WidthMetres ?? 10000);
            float h = (float)(store?.HeightMetres ?? 10000);
            for (int i = 0; i < seg.Points.Count; ++i) {
                Vector2 p = seg.Points[i] + normal;
                seg.Points[i] = new Vector2(Math.Clamp(p.X, 60f, w - 60f), Math.Clamp(p.Y, 60f, h - 60f));
            }
            seg.RecomputeLength();
            InvalidateBeltGradeCache(seg);
            ConveyorNode targetBsw = (!string.IsNullOrEmpty(spreaderId) && BswBySpreaderId.TryGetValue(spreaderId, out var bn)) ? bn : TripperBsw;
            var link = targetBsw != null ? Segments.FirstOrDefault(s => s.From == Bandverteiler && s.To == targetBsw) : null;
            if (store != null) { _pendingTouchedTiles.AddRange(TerrainPlanner.GradeBeltLine(store, seg.Points)); store.RepairProtectedLine(seg.Points); }
            if (link != null && link.Points.Count >= 2) {
                // invariant I2 at the point of change: the link belt is laid again to the new bench start and graded, never left on the old route
                Vector2 from = link.Points[0];
                var np = store != null ? OnPlanum(store, TerrainPlanner.PlanConveyorRoute(store, from, seg.Points[0], 15f)) : null;
                bool laid = np != null && np.Count >= 2;
                if (laid) { link.Points.Clear(); link.Points.AddRange(np); } else link.Points[link.Points.Count - 1] = seg.Points[0];
                link.RecomputeLength();
                InvalidateBeltGradeCache(link);
                if (store != null) { if (!laid) _pendingTouchedTiles.AddRange(TerrainPlanner.GradeBeltLine(store, link.Points)); store.RepairProtectedLine(link.Points); store.RepairProtectedLine(seg.Points); }   // the link's grading may have touched the ground at the bench start: the bench is checked again
            }
        }

        public void Step(double simDt, SpreaderAgent spreader) => Step(simDt, _ => spreader);

        /// <summary>
        /// Next belt after the Bandverteiler for this packet (coal to the bunker belt, overburden to a Kippstrossenband by class or target), null when
        /// the packet is not at a distributor.
        /// </summary>
        ConveyorSegment ResolveAtBandverteiler(BeltPacket pkt)
        {
            if (pkt.MaterialClass == 3) return CoalSegment;
            ConveyorSegment next = null;
            if (BswBySpreaderId.Count > 1) {
                // Selective geotechnical routing: clay/silt (2) -> deep Vorkippe, sand/gravel (1,4) -> Stuetzkoerper, loess/topsoil (0) -> recultivation.
                var keys = BswBySpreaderId.Keys.ToList();
                int n = keys.Count;
                // Each class group owns a block [lo, hi) of spreaders and the least loaded spreader of the block takes the packet, so a fleet of
                // equal machines is used evenly. Three or more: clay and topsoil get max(1, n/4) spreaders each (one each for up to 7 spreaders, so
                // 6 spreaders give 1 clay, 4 sand/gravel, 1 topsoil), the rest take sand/gravel. Two spreaders: clay stays on the first and topsoil
                // on the last, and sand/gravel, the bulk support material that may go to either, is shared by both; with a fixed spreader for
                // sand/gravel that one machine took nearly all the overburden and capped the whole fleet at its nameplate.
                int lo, hi;
                if (n < 3) {
                    lo = pkt.MaterialClass == 2 ? 0 : pkt.MaterialClass == 0 ? n - 1 : 0;
                    hi = pkt.MaterialClass == 2 ? 1 : n;
                } else {
                    int edge = Math.Max(1, n / 4);
                    lo = pkt.MaterialClass == 2 ? 0 : pkt.MaterialClass == 0 ? n - edge : edge;
                    hi = pkt.MaterialClass == 2 ? edge : pkt.MaterialClass == 0 ? n : n - edge;
                }
                string chosenSid = keys[lo];
                double best = double.MaxValue;
                for (int k = lo; k < hi && hi - lo > 1; ++k) {
                    double load = SpreaderBeltLoadBankM3(keys[k]);
                    if (load < best - 1e-9) { best = load; chosenSid = keys[k]; }
                }
                if (BswBySpreaderId.TryGetValue(chosenSid, out var geoBsw))
                    next = Segments.FirstOrDefault(s => s.From == Bandverteiler && s.To == geoBsw);
                // Takeover: when the class's spreader cannot take the packet (its belt is full: the spreader is down, waits for a track shift or has
                // no room), the distribution point switches the flow to the spreader with the most room instead of holding it. Holding it would stop
                // the distributor's belt for every excavator behind this packet, also those whose own spreader has room (head-of-line). The volume
                // dumped away from its class's spreader is booked (TakeoverBankM3), so the geotechnical class deviation stays visible.
                if (TakeoverWhenFull && next != null && next.IsBufferFull) {
                    // The class rule is set aside for the taken-over packet (a clay packet may land on the topsoil spreader); the deviation is booked.
                    var cands = new List<(ConveyorSegment seg, bool full, double load)>();
                    foreach (var k in keys) {
                        if (!BswBySpreaderId.TryGetValue(k, out var b)) continue;
                        var sg = Segments.FirstOrDefault(s => s.From == Bandverteiler && s.To == b);
                        if (sg == null || sg == next) continue;
                        cands.Add((sg, sg.IsBufferFull, SpreaderBeltLoadBankM3(k)));
                    }
                    int pick = PickTakeoverCandidate(cands.ConvertAll(c => (c.full, c.load)));
                    if (pick >= 0) { next = cands[pick].seg; TakeoverBankM3 += pkt.BankVolumeM3; }
                }
            } else if (!string.IsNullOrEmpty(pkt.TargetSpreaderId) && BswBySpreaderId.TryGetValue(pkt.TargetSpreaderId, out var targetBsw)) {
                next = Segments.FirstOrDefault(s => s.From == Bandverteiler && s.To == targetBsw);
            }
            return next ?? Segments.FirstOrDefault(s => s.From == Bandverteiler && s.To.Kind == ConveyorNodeKind.TripperCarBsw);
        }

        /// <summary> Bank m3 on the belts into and out of this spreader's BSW (link belt queue and load, bridge); grows when the spreader falls behind </summary>
        internal double SpreaderBeltLoadBankM3(string spreaderId)
        {
            if (!BswBySpreaderId.TryGetValue(spreaderId, out var bsw)) return double.MaxValue;
            double load = 0;
            foreach (var sg in Segments)
                if (sg.To == bsw || (sg.From == bsw && sg.From != sg.To))
                    load += sg.QueueBankM3 + sg.LoadBankM3;
            return load;
        }

        /// <summary>
        /// True while the Strossenband of this excavator has room for another cut (its queue is below the buffer). An excavator must not dig while
        /// this is false: the belt chain downstream is full or stopped, so the material would have nowhere to go.
        /// </summary>
        internal ConveyorSegment ResolveFaceSegment(string excavatorId)
        {
            string key = excavatorId ?? FaceBenchByExcavatorId.Keys.FirstOrDefault() ?? "";
            return !string.IsNullOrEmpty(key) && FaceSegmentsById.TryGetValue(key, out var fs) ? fs : FaceSegment;
        }

        public bool CanAcceptCut(string excavatorId)
        {
            ConveyorSegment faceSeg = ResolveFaceSegment(excavatorId);
            return faceSeg == null || !faceSeg.IsBufferFull;
        }

        /// <summary> Total bank m3 waiting in all belt queues (hoppers and transfer buffers); bounded by the sum of the buffers plus one cut per feeding machine </summary>
        public double QueuedBankM3 => Segments.Sum(s => s.QueueBankM3);
        /// <summary> Sum of the buffer sizes of all belts (bank m3) </summary>
        public double BufferCapacityBankM3 => Segments.Where(s => s.From != s.To).Sum(s => s.BufferBankM3);

        public void Step(double simDt, Func<string, SpreaderAgent> resolveSpreader)
        {
            if (simDt <= 0 || Segments.Count == 0) return;
            var arrivals = new List<(ConveyorSegment seg, BeltPacket pkt)>();

            foreach (var seg in Segments) {
                // DumpBenchSegment is a rail for the BSW rather than a directional transfer edge
                if (seg.From == seg.To) continue;
                seg.Admit(simDt);
                double advance = seg.BeltSpeedMs * simDt;
                // Packets are kept in admission order, so index 0 is the head. A packet that reaches the end waits there until the next stage can take it.
                for (int i = 0; i < seg.Packets.Count; ++i) {
                    var p = seg.Packets[i];
                    p.DistanceM += advance;
                    if (p.DistanceM >= seg.LengthM) arrivals.Add((seg, p));
                }
            }

            bool sawCoalAtBv = false, sawObAtBv = false;
            var held = new HashSet<ConveyorSegment>();
            foreach (var (seg, pkt) in arrivals) {
                // a held packet keeps the order of the belt: nothing behind it may pass
                if (held.Contains(seg)) { pkt.DistanceM = seg.LengthM; continue; }
                ConveyorSegment next = null;
                bool accepted = true;
                switch (seg.To.Kind) {
                    case ConveyorNodeKind.FaceDriveStation:
                        next = Segments.FirstOrDefault(s => s.From == seg.To && s.To == Bandverteiler);
                        accepted = next == null || !next.IsBufferFull;
                        break;
                    case ConveyorNodeKind.Bandverteiler:
                        next = ResolveAtBandverteiler(pkt);
                        accepted = next == null || !next.IsBufferFull;
                        break;
                    case ConveyorNodeKind.CoalBunker:
                        accepted = Bunker.CanAccept(pkt.BankVolumeM3);
                        break;
                    case ConveyorNodeKind.TripperCarBsw:
                        next = BridgeBySpreaderId.Values.FirstOrDefault(b => b.From == seg.To) ?? BswBridgeSegment;
                        accepted = next == null || !next.IsBufferFull;
                        break;
                    case ConveyorNodeKind.Spreader:
                        var spr = resolveSpreader?.Invoke(seg.To.Id);
                        accepted = spr == null || spr.CanReceive;
                        break;
                }
                if (!accepted) {
                    pkt.DistanceM = seg.LengthM;
                    held.Add(seg);
                    seg.BlockedSeconds += simDt;
                    continue;
                }
                seg.Packets.Remove(pkt);
                switch (seg.To.Kind) {
                    case ConveyorNodeKind.FaceDriveStation:
                        next?.Offer(pkt);
                        break;

                    case ConveyorNodeKind.Bandverteiler:
                        if (pkt.MaterialClass == 3) sawCoalAtBv = true; else sawObAtBv = true;
                        next?.Offer(pkt);
                        break;

                    case ConveyorNodeKind.CoalBunker:
                        CoalDeliveredBankM3 += pkt.BankVolumeM3;
                        Bunker.FeedCoal(pkt.BankVolumeM3,
                            pkt.HasAssay ? pkt.CalorificMJPerKg : 10.8,
                            pkt.HasAssay ? pkt.AshPercent : 5.2,
                            pkt.HasAssay ? pkt.SulphurPercent : 0.35);
                        break;

                    case ConveyorNodeKind.TripperCarBsw:
                        next?.Offer(pkt);
                        break;

                    case ConveyorNodeKind.Spreader:
                        OverburdenDeliveredBankM3 += pkt.BankVolumeM3;
                        resolveSpreader?.Invoke(seg.To.Id)?.ReceiveOverburden(pkt.MaterialClass, pkt.BankVolumeM3);
                        break;
                }
            }

            if (sawCoalAtBv || sawObAtBv) {
                FlopGateState nextGate = (sawCoalAtBv && sawObAtBv)
                    ? FlopGateState.SelectiveSplit
                    : sawCoalAtBv ? FlopGateState.CoalToBunker : FlopGateState.OverburdenToKippe;
                if (LastFlopGateState != FlopGateState.Idle && nextGate != LastFlopGateState)
                    FlopGateSwitchCount++;
                LastFlopGateState = nextGate;
            }
            Bunker.StepDraw(simDt);
        }
    }

    /// <summary>
    /// Public ratings of the modelled machine class (theoretical values; the demo's performance and availability factors apply on top). Concept doc 9.12.
    /// </summary>
    public static class CitedRatings
    {
        /// <summary> bucket-wheel excavator class: 240,000 m3/day = 10,000 loose m3/h (Bagger 288, en.wikipedia.org/wiki/Bagger_288) </summary>
        public const double ExcavatorLooseM3PerHour = 10000.0;
        /// <summary> spreader class Bandabsetzer 1102 A2RsB 15400: theoretical 15,400 loose m3/h (KuLaDig, LVR, licence dl-by-de/2.0) </summary>
        public const double SpreaderLooseM3PerHour = 15400.0;
        /// <summary>
        /// B 2800 steel-cord belt, 2,800 mm at 7.5 m/s (KuLaDig BKM 20103032, dl-by-de/2.0); no public volume rating, so the theoretical flow comes from the
        /// DIN 22101 cross-section (3-roll trough 35 deg, dynamic surcharge 15 deg, usable width 0.9 B - 0.05 m, middle roll 1.05 m): A = 0.88 m2, Q = A v
        /// </summary>
        public const double B2800LooseM3PerHour = 23900.0;
        /// <summary> a belt that feeds one spreader carries no more than the spreader takes: min(belt, spreader), in bank m3/h </summary>
        public const double SpreaderLineBankM3PerHour = (SpreaderLooseM3PerHour < B2800LooseM3PerHour ? SpreaderLooseM3PerHour : B2800LooseM3PerHour) / 1.25;
    }

    /// <summary> Aggregate metrics of a planned <see cref="ConveyorNetwork"/> matching issue #3146 Phase 2 definitions. </summary>
    public sealed class ConveyorLayoutMetrics
    {
        public double[] HubToTerminalChainLengthsM { get; init; } = Array.Empty<double>();
        public int[] HubToTerminalTransferCounts { get; init; } = Array.Empty<int>();
        public double[] TransferDeflectionAnglesDeg { get; init; } = Array.Empty<double>();
        public double[] DumpBenchSpacingsM { get; init; } = Array.Empty<double>();
        public double[] FaceBenchSpacingsM { get; init; } = Array.Empty<double>();
        public double[] SpreaderBridgeLengthsM { get; init; } = Array.Empty<double>();
        public double[] BeltGradesDeg { get; init; } = Array.Empty<double>();
        public double MedianChainLengthM => Quantile(HubToTerminalChainLengthsM, 0.5);
        public double MedianTransferAngleDeg => Quantile(TransferDeflectionAnglesDeg, 0.5);
        public double MaxTransferAngleDeg => TransferDeflectionAnglesDeg.Length == 0 ? double.NaN : TransferDeflectionAnglesDeg.Max();
        public int HairpinCount => TransferDeflectionAnglesDeg.Count(a => a > ConveyorLayoutRules.MaxTransferDeflectionDeg);
        public double MedianDumpSpacingM => Quantile(DumpBenchSpacingsM, 0.5);
        public double MedianFaceSpacingM => Quantile(FaceBenchSpacingsM, 0.5);
        public double MedianSpreaderBridgeM => Quantile(SpreaderBridgeLengthsM, 0.5);
        public double MedianGradeDeg => Quantile(BeltGradesDeg, 0.5);
        public double P95GradeDeg => Quantile(BeltGradesDeg, 0.95);
        public double MaxGradeDeg => BeltGradesDeg.Length == 0 ? double.NaN : BeltGradesDeg.Max();

        public static double Quantile(double[] values, double p)
        {
            if (double.IsNaN(p) || !double.IsFinite(p))
                throw new ArgumentOutOfRangeException(nameof(p), "Quantile probability p must be finite.");
            if (values == null || values.Length == 0) return double.NaN;
            var s = (double[])values.Clone();
            Array.Sort(s);
            double idx = Math.Clamp(p, 0.0, 1.0) * (s.Length - 1);
            int lo = (int)Math.Floor(idx);
            int hi = Math.Min(s.Length - 1, lo + 1);
            double t = idx - lo;
            return s[lo] * (1.0 - t) + s[hi] * t;
        }
    }

    /// <summary>
    /// Rule-based conveyor layout generator and metrics derived from issue #3146 Phase 2 Hambach measurements.
    /// Does not modify the excavator-to-belt lateral offset rule (left untouched at 115 m in ConveyorNetwork).
    /// </summary>
    public static class ConveyorLayoutRules
    {
        /// <summary> Target hub-to-terminal conveyor chain length (#3146 Phase 2 median: 5.84-6.17 km). </summary>
        public const double TargetChainLengthM = 6000.0;
        /// <summary> Adjacent parallel dump bench-belt spacing (#3146 Phase 2 median: 322.4 m, IQR 10.9 m). </summary>
        public const double DumpBenchBeltSpacingM = 320.0;
        /// <summary> Adjacent parallel face bench-belt spacing (#3146 Phase 2 approx.: 195-200 m). </summary>
        public const double FaceBenchBeltSpacingM = 200.0;
        /// <summary> Lower bound of the target discrete transfer deflection angle (#3146 Phase 2). </summary>
        public const double TransferTargetMinDeg = 45.0;
        /// <summary> Upper bound of the target discrete transfer deflection angle (#3146 Phase 2). </summary>
        public const double TransferTargetMaxDeg = 55.0;
        /// <summary> Default discrete transfer deflection angle (midpoint of 45-55 deg target). </summary>
        public const double TransferTargetDeg = 50.0;
        /// <summary> Hard anti-hairpin ceiling (#3146 Phase 2 max observed deflection: 104.7 deg). </summary>
        public const double MaxTransferDeflectionDeg = 105.0;
        /// <summary> Minimum feasible hub-to-terminal chain length before throwing on an undersized domain. </summary>
        public const double MinFeasibleChainLengthM = 400.0;

        /// <summary>
        /// Builds a deterministic long-haul conveyor network targeting ~6 km hub-to-terminal chains,
        /// ~320 m parallel dump bench spacing, ~200 m parallel face bench spacing, discrete 45-55 deg
        /// transfer houses (zero hairpins), and ~130 m pivot-angled spreader receiving bridges.
        /// Note: excavator-to-belt lateral offset rule is intentionally left unchanged.
        /// </summary>
        public static ConveyorNetwork BuildLongHaulLayout(
            DgmTileStore store,
            int excavatorCount = 5,
            int spreaderCount = 4,
            double targetChainLengthM = TargetChainLengthM,
            double dumpSpacingM = DumpBenchBeltSpacingM,
            double faceSpacingM = FaceBenchBeltSpacingM,
            double transferAngleDeg = TransferTargetDeg,
            bool gradeBelts = false)
        {
            if (store == null) throw new ArgumentNullException(nameof(store));
            if (excavatorCount < 1) throw new ArgumentOutOfRangeException(nameof(excavatorCount));
            if (spreaderCount < 1) throw new ArgumentOutOfRangeException(nameof(spreaderCount));
            if (!double.IsFinite(targetChainLengthM) || !(targetChainLengthM > 0.0))
                throw new ArgumentOutOfRangeException(nameof(targetChainLengthM));
            if (!double.IsFinite(dumpSpacingM) || !(dumpSpacingM > 0.0))
                throw new ArgumentOutOfRangeException(nameof(dumpSpacingM));
            if (!double.IsFinite(faceSpacingM) || !(faceSpacingM > 0.0))
                throw new ArgumentOutOfRangeException(nameof(faceSpacingM));
            if (!double.IsFinite(transferAngleDeg) || transferAngleDeg < TransferTargetMinDeg || transferAngleDeg > TransferTargetMaxDeg)
                throw new ArgumentOutOfRangeException(nameof(transferAngleDeg),
                    $"transferAngleDeg must be in [{TransferTargetMinDeg}, {TransferTargetMaxDeg}].");

            double w = store.WidthMetres;
            double h = store.HeightMetres;
            double minSide = Math.Min(w, h);
            double margin = Math.Min(150.0, 0.05 * minSide);
            double elev(Vector2 p) => store.SampleHeight(p.X, p.Y);
            bool InBounds(Vector2 p) => p.X >= margin - 1e-3 && p.X <= w - margin + 1e-3 && p.Y >= margin - 1e-3 && p.Y <= h - margin + 1e-3;
            Vector2 ClampPt(Vector2 p) => new Vector2(
                Math.Clamp(p.X, (float)margin, (float)(w - margin)),
                Math.Clamp(p.Y, (float)margin, (float)(h - margin)));

            static Vector2 Dir(double deg)
            {
                double r = deg * Math.PI / 180.0;
                return new Vector2((float)Math.Cos(r), (float)Math.Sin(r));
            }
            static Vector2 LeftPerp(Vector2 u) => new Vector2(-u.Y, u.X);

            // Place central distribution hub near the midpoint so both SW->hub face chains and hub->NE dump chains
            // can reach ~6 km strictly forward inside a 10x10 km domain with zero hairpins and zero leg skew.
            Vector2 bvPos = new Vector2((float)(w * 0.515), (float)(h * 0.50));
            double inHeadingDeg = 35.0;
            double outHeadingDeg = inHeadingDeg - transferAngleDeg; // exact transferAngleDeg turn across hub!
            Vector2 uIn = Dir(inHeadingDeg);
            Vector2 uOut = Dir(outHeadingDeg);
            Vector2 nIn = LeftPerp(uIn);

            double fL1Frac = 1600.0 / 6000.0, fL2Frac = 2000.0 / 6000.0, fL3Frac = 1800.0 / 6000.0, benchFrac = 600.0 / 6000.0;
            Vector2 fU1 = Dir(inHeadingDeg);
            Vector2 fU2 = Dir(inHeadingDeg + transferAngleDeg);
            Vector2 fU3 = uIn;
            Vector2 fUnitDisp = fU1 * (float)(benchFrac + fL1Frac) + fU2 * (float)fL2Frac + fU3 * (float)fL3Frac;

            Vector2 dU1 = uOut;
            Vector2 dU2 = Dir(outHeadingDeg + transferAngleDeg);
            Vector2 dU3 = Dir(outHeadingDeg + 2.0 * transferAngleDeg);
            Vector2 nDumpBench = LeftPerp(dU3);
            Vector2 dUnitDisp = dU1 * (float)fL3Frac + dU2 * (float)fL2Frac + dU3 * (float)(fL1Frac + benchFrac);

            double maxFaceSpan = double.PositiveInfinity;
            double maxDumpSpan = double.PositiveInfinity;
            double faceHalfSpan = 0.5 * (excavatorCount - 1) * faceSpacingM;
            double dumpHalfSpan = 0.5 * (spreaderCount - 1) * dumpSpacingM;

            // Check both SW (face) and NE (dump, including spreader bridge reach) margins using the actual shift normals.
            float perpM = (float)SpreaderAgent.BridgePerpOffsetM;
            float alongM = (float)SpreaderAgent.BridgeAlongOffsetM;
            float bridgePadX = Math.Abs(dU3.X) * alongM + Math.Abs(nDumpBench.X) * perpM;
            float bridgePadY = Math.Abs(dU3.Y) * alongM + Math.Abs(nDumpBench.Y) * perpM;

            if (fUnitDisp.X > 1e-4f) maxFaceSpan = Math.Min(maxFaceSpan, (bvPos.X - margin - Math.Abs(nIn.X) * faceHalfSpan) / fUnitDisp.X);
            if (fUnitDisp.Y > 1e-4f) maxFaceSpan = Math.Min(maxFaceSpan, (bvPos.Y - margin - Math.Abs(nIn.Y) * faceHalfSpan) / fUnitDisp.Y);
            if (dUnitDisp.X > 1e-4f) maxDumpSpan = Math.Min(maxDumpSpan, (w - margin - bvPos.X - Math.Abs(nDumpBench.X) * dumpHalfSpan - bridgePadX) / dUnitDisp.X);
            if (dUnitDisp.Y > 1e-4f) maxDumpSpan = Math.Min(maxDumpSpan, (h - margin - bvPos.Y - Math.Abs(nDumpBench.Y) * dumpHalfSpan - bridgePadY) / dUnitDisp.Y);

            double feasibleLen = Math.Min(maxFaceSpan, maxDumpSpan);
            if (!(feasibleLen >= MinFeasibleChainLengthM))
                throw new ArgumentException(
                    $"Domain {w:F0}x{h:F0} m cannot fit {excavatorCount} face ({faceSpacingM:F0} m) and {spreaderCount} dump ({dumpSpacingM:F0} m) chains " +
                    $"without violating transfer-angle limits (max feasible chain length {feasibleLen:F0} m < {MinFeasibleChainLengthM:F0} m).");

            double chainLen = Math.Min(targetChainLengthM, feasibleLen);
            float l1 = (float)(chainLen * fL1Frac);
            float l2 = (float)(chainLen * fL2Frac);
            float l3 = (float)(chainLen * fL3Frac);
            float lb = (float)(chainLen * benchFrac);

            // Also verify hub gantry bays themselves fit within domain bounds.
            for (int i = 0; i < excavatorCount; ++i) {
                float off = (float)((i - 0.5 * (excavatorCount - 1)) * faceSpacingM);
                if (!InBounds(bvPos + nIn * off))
                    throw new ArgumentException($"Face hub gantry offset ({off:F0} m) exceeds domain {w:F0}x{h:F0} m.");
            }
            for (int j = 0; j < spreaderCount; ++j) {
                float off = (float)((j - 0.5 * (spreaderCount - 1)) * dumpSpacingM);
                if (!InBounds(bvPos + nDumpBench * off))
                    throw new ArgumentException($"Dump hub gantry offset ({off:F0} m) exceeds domain {w:F0}x{h:F0} m.");
            }

            var net = new ConveyorNetwork();
            var bvNode = new ConveyorNode("bv", ConveyorNodeKind.Bandverteiler, bvPos, elev(bvPos));
            Vector2 bunkerPos = ClampPt(bvPos + uOut * MathF.Min(400f, l3 * 0.4f));
            var bunkerNode = new ConveyorNode("bunker", ConveyorNodeKind.CoalBunker, bunkerPos, elev(bunkerPos));
            net.Nodes.Add(bvNode);
            net.Nodes.Add(bunkerNode);
            var coalSeg = new ConveyorSegment("Kohleband -> Kraftwerk", bvNode, bunkerNode,
                new List<Vector2> { bvPos, bunkerPos }, isShiftable: false, isCoalBranch: true);
            net.Segments.Add(coalSeg);
            net.SetHubRoots(bvNode, bunkerNode, coalSeg);

            // Face chains (SW -> hub gantry bay): every leg shifted uniformly by nIn * off so every transfer is EXACTLY transferAngleDeg.
            for (int i = 0; i < excavatorCount; ++i) {
                string id = $"Bagger_{i + 1}";
                float off = (float)((i - 0.5 * (excavatorCount - 1)) * faceSpacingM);
                Vector2 shift = nIn * off;
                Vector2 hubIn = bvPos + shift;
                Vector2 p2 = hubIn - fU3 * l3;
                Vector2 p1 = p2 - fU2 * l2;
                Vector2 b1 = p1 - fU1 * l1;
                Vector2 b0 = b1 - fU1 * lb;

                var hopper = new ConveyorNode($"hopper_{id}", ConveyorNodeKind.HopperCar, b0, elev(b0));
                var drive = new ConveyorNode($"drive_{id}", ConveyorNodeKind.FaceDriveStation, b1, elev(b1));
                var bayNode = new ConveyorNode($"hub_in_{id}", ConveyorNodeKind.Bandverteiler, hubIn, elev(hubIn));
                net.Nodes.Add(hopper);
                net.Nodes.Add(drive);
                net.Nodes.Add(bayNode);

                var benchSeg = new ConveyorSegment($"Strossenband ({id})", hopper, drive, new List<Vector2> { b0, b1 }, isShiftable: true);
                var trunkSeg = new ConveyorSegment($"Sammelband ({id})", drive, bayNode, new List<Vector2> { b1, p1, p2, hubIn }, isShiftable: false);
                var hubBusIn = new ConveyorSegment($"HubBus in ({id})", bayNode, bvNode, new List<Vector2> { hubIn, bvPos }, isShiftable: false);
                net.Segments.Add(benchSeg);
                net.Segments.Add(trunkSeg);
                net.Segments.Add(hubBusIn);
                net.FaceBenchByExcavatorId[id] = benchSeg;
                net.FaceSegmentsById[id] = benchSeg;
                net.HopperByExcavatorId[id] = hopper;
                net.HopperDistanceByExcavatorId[id] = 0.0;
                net.TransferStations.Add(p1);
                net.TransferStations.Add(p2);
                net.TransferStations.Add(hubIn);
                if (i == 0) net.SetPrimaryFace(hopper, benchSeg);
            }

            // Dump chains (hub gantry bay -> NE): every leg shifted uniformly by nDumpBench * off so every transfer is EXACTLY transferAngleDeg
            // and adjacent parallel dump benches are spaced EXACTLY dumpSpacingM apart, with zero orphan nodes for any exc/spr counts.
            for (int j = 0; j < spreaderCount; ++j) {
                string sid = $"Absetzer_{j + 1}";
                float off = (float)((j - 0.5 * (spreaderCount - 1)) * dumpSpacingM);
                Vector2 benchShift = nDumpBench * off;
                Vector2 hubOut = bvPos + benchShift;
                Vector2 q1 = hubOut + dU1 * l3;
                Vector2 q2 = q1 + dU2 * l2;
                Vector2 d0 = q2 + dU3 * l1;
                Vector2 d1 = d0 + dU3 * lb;

                Vector2 spPos = d0 + dU3 * alongM + nDumpBench * perpM;
                var bayNode = new ConveyorNode($"hub_out_{sid}", ConveyorNodeKind.Bandverteiler, hubOut, elev(hubOut));
                var bsw = new ConveyorNode($"bsw_{sid}", ConveyorNodeKind.TripperCarBsw, d0, elev(d0));
                var spNode = new ConveyorNode(sid, ConveyorNodeKind.Spreader, spPos, elev(spPos));
                net.Nodes.Add(bayNode);
                net.Nodes.Add(bsw);
                net.Nodes.Add(spNode);

                var hubBusOut = new ConveyorSegment($"HubBus out ({sid})", bvNode, bayNode, new List<Vector2> { bvPos, hubOut }, isShiftable: false);
                var linkSeg = new ConveyorSegment($"Verbindungsband -> {sid}", bayNode, bsw, new List<Vector2> { hubOut, q1, q2, d0 }, isShiftable: false);
                var dumpSeg = new ConveyorSegment($"Kippstrossenband ({sid})", bsw, bsw, new List<Vector2> { d0, d1 }, isShiftable: true);
                var bridgeSeg = new ConveyorSegment($"BSW -> {sid}", bsw, spNode, new List<Vector2> { d0, spPos }, isShiftable: false);
                linkSeg.CapacityBankM3PerHour = net.SpreaderLineCapacityBankM3PerHour;
                bridgeSeg.CapacityBankM3PerHour = net.SpreaderLineCapacityBankM3PerHour;
                net.Segments.Add(hubBusOut);
                net.Segments.Add(linkSeg);
                net.Segments.Add(dumpSeg);
                net.Segments.Add(bridgeSeg);
                net.DumpBenchBySpreaderId[sid] = dumpSeg;
                net.BridgeBySpreaderId[sid] = bridgeSeg;
                net.BswBySpreaderId[sid] = bsw;
                net.SpreaderNodesById[sid] = spNode;
                net.TransferStations.Add(q1);
                net.TransferStations.Add(q2);
                net.TransferStations.Add(d0);
                if (j == 0) net.SetPrimaryDump(bsw, spNode, dumpSeg, bridgeSeg);
            }

            if (gradeBelts) {
                var groundBelts = net.Segments
                    .Where(seg => seg.Points.Count >= 2
                        && !seg.Name.StartsWith("BSW ->", StringComparison.Ordinal)
                        && !seg.Name.StartsWith("HubBus ", StringComparison.Ordinal))
                    .ToList();
                GradeGroundBeltsJointly(store, groundBelts, TerrainPlanner.BeltMaxGradeDeg);
            }

            return net;
        }

        /// <summary>
        /// Grades a set of conveyor corridors jointly so adjacent side slopes never overwrite an earlier
        /// corridor's flat pad above <paramref name="maxGradeDeg"/>. Uses <see cref="NetworkPlan.Plan"/>
        /// for joint heights (crossings, joints, parallel proximity) when feasible and applies all
        /// corridors in one Voronoi pass via <see cref="DgmTileStore.GradeCorridorsJointly"/>.
        /// </summary>
        public static List<int> GradeGroundBeltsJointly(
            DgmTileStore store,
            IReadOnlyList<ConveyorSegment> belts,
            double maxGradeDeg = TerrainPlanner.BeltMaxGradeDeg)
        {
            if (store == null || store.Tiles == null || belts == null || belts.Count == 0) return new List<int>();
            if (!double.IsFinite(maxGradeDeg) || maxGradeDeg <= 0.0) throw new ArgumentOutOfRangeException(nameof(maxGradeDeg));
            double tanClamp = Math.Tan(maxGradeDeg * 0.8 * Math.PI / 180.0);
            var valid = belts.Where(s => s != null && s.Points != null && s.Points.Count >= 2).ToList();
            if (valid.Count == 0) return new List<int>();

            var corridors = new List<(IReadOnlyList<Vector2> centre, IReadOnlyList<double> zAtVertex)>(valid.Count);
            var planInput = valid.Select(s => (s.Name, (IReadOnlyList<Vector2>)s.Points)).ToList();
            var plan = NetworkPlan.Plan(store, planInput, tanClamp);
            if (plan.Feasible && plan.Profiles.Count == valid.Count) {
                foreach (var seg in valid) {
                    var (pts, z) = plan.Profiles[seg.Points];
                    corridors.Add((pts, z));
                }
            } else {
                // Fallback when joint pin/crossing constraints are infeasible: clamp each belt independently
                // against the original ground and still apply all corridors in a single Voronoi pass.
                foreach (var seg in valid) {
                    var dense = TerrainPlanner.Resample(new List<Vector2>(seg.Points), 15f);
                    if (dense.Count < 2) continue;
                    if (Vector2.Distance(dense[dense.Count - 1], seg.Points[seg.Points.Count - 1]) > 0.5f)
                        dense.Add(seg.Points[seg.Points.Count - 1]);
                    var z = new List<double>(dense.Count);
                    for (int i = 0; i < dense.Count; ++i)
                        z.Add(store.SampleHeight(dense[i].X, dense[i].Y));
                    for (int pass = 0; pass < 2; ++pass) {
                        for (int i = 1; i < dense.Count; ++i) {
                            double d = Vector2.Distance(dense[i], dense[i - 1]);
                            z[i] = Math.Clamp(z[i], z[i - 1] - tanClamp * d, z[i - 1] + tanClamp * d);
                        }
                        for (int i = dense.Count - 2; i >= 0; --i) {
                            double d = Vector2.Distance(dense[i], dense[i + 1]);
                            z[i] = Math.Clamp(z[i], z[i + 1] - tanClamp * d, z[i + 1] + tanClamp * d);
                        }
                    }
                    corridors.Add((dense, z));
                }
            }

            if (corridors.Count == 0) return new List<int>();
            store.EarthworkTag = "belt";
            double tanBatter = 1.0 / TerrainPlanner.BeltBatterHperV;
            return store.GradeCorridorsJointly(corridors, halfWidthM: 6.0, tanCut: tanBatter, tanFill: tanBatter,
                out _, out _, maxBatterM: 40.0);
        }

        /// <summary> Measures #3146 Phase 2 metrics on any <see cref="ConveyorNetwork"/> against <paramref name="store"/>. </summary>
        public static ConveyorLayoutMetrics MeasureLayoutMetrics(ConveyorNetwork net, DgmTileStore store)
        {
            if (net == null) throw new ArgumentNullException(nameof(net));
            double PolyLen(IReadOnlyList<Vector2> pts)
            {
                double s = 0.0;
                for (int i = 0; i < pts.Count - 1; ++i) s += Vector2.Distance(pts[i], pts[i + 1]);
                return s;
            }
            double DeflDeg(Vector2 a, Vector2 b, Vector2 c)
            {
                Vector2 v1 = b - a, v2 = c - b;
                float l1 = v1.Length(), l2 = v2.Length();
                if (l1 < 1e-3f || l2 < 1e-3f) return 0.0;
                double d = Math.Clamp(Vector2.Dot(v1, v2) / (l1 * l2), -1.0, 1.0);
                return Math.Acos(d) * 180.0 / Math.PI;
            }
            double SegMidDist(ConveyorSegment a, ConveyorSegment b)
            {
                Vector2 pa = 0.5f * (a.Points[0] + a.Points[a.Points.Count - 1]);
                double best = double.MaxValue;
                for (int i = 0; i < b.Points.Count - 1; ++i) {
                    Vector2 u = b.Points[i], v = b.Points[i + 1], d = v - u;
                    float t = d.LengthSquared() > 1e-6f ? Math.Clamp(Vector2.Dot(pa - u, d) / d.LengthSquared(), 0f, 1f) : 0f;
                    best = Math.Min(best, Vector2.Distance(pa, u + t * d));
                }
                return best;
            }
            bool IsExternalGroundBelt(ConveyorSegment s)
                => s.Points.Count >= 2
                && !s.IsCoalBranch
                && !s.Name.StartsWith("BSW ->", StringComparison.Ordinal)
                && !s.Name.StartsWith("Beladegeraet", StringComparison.Ordinal)
                && !s.Name.StartsWith("HubBus ", StringComparison.Ordinal);

            var chainLens = new List<double>();
            var chainXfers = new List<int>();
            foreach (var kv in net.FaceBenchByExcavatorId) {
                var bench = kv.Value;
                var trunk = net.Segments.FirstOrDefault(s => s.From == bench.To && IsExternalGroundBelt(s));
                if (trunk == null) continue;
                int xf = 0;
                for (int i = 1; i < trunk.Points.Count - 1; ++i)
                    if (DeflDeg(trunk.Points[i - 1], trunk.Points[i], trunk.Points[i + 1]) >= 10.0) xf++;
                chainLens.Add(PolyLen(bench.Points) + PolyLen(trunk.Points));
                chainXfers.Add(xf);
            }
            foreach (var kv in net.DumpBenchBySpreaderId) {
                var dump = kv.Value;
                var link = net.Segments.FirstOrDefault(s => s.To == dump.From && s.Name.StartsWith("Verbindungsband", StringComparison.Ordinal));
                if (link == null) continue;
                int xf = 0;
                for (int i = 1; i < link.Points.Count - 1; ++i)
                    if (DeflDeg(link.Points[i - 1], link.Points[i], link.Points[i + 1]) >= 10.0) xf++;
                chainLens.Add(PolyLen(link.Points) + PolyLen(dump.Points));
                chainXfers.Add(xf);
            }

            var angles = new List<double>();
            foreach (var seg in net.Segments) {
                if (!IsExternalGroundBelt(seg)) continue;
                for (int i = 1; i < seg.Points.Count - 1; ++i) {
                    double a = DeflDeg(seg.Points[i - 1], seg.Points[i], seg.Points[i + 1]);
                    if (a >= 5.0) angles.Add(a);
                }
            }
            foreach (var node in net.Nodes) {
                var inc = net.Segments.Where(s => s.To == node && s.To != s.From && IsExternalGroundBelt(s)).ToList();
                var outg = net.Segments.Where(s => s.From == node && s.To != s.From && IsExternalGroundBelt(s)).ToList();
                foreach (var s1 in inc)
                    foreach (var s2 in outg) {
                        double a = DeflDeg(s1.Points[s1.Points.Count - 2], s1.Points[s1.Points.Count - 1], s2.Points[1]);
                        if (a >= 5.0) angles.Add(a);
                    }
            }
            // Include the hub gantry transition angle between incoming face trunks and outgoing dump trunks.
            var hubInc = net.Segments.Where(s => s.Name.StartsWith("Sammelband", StringComparison.Ordinal) && s.Points.Count >= 2).ToList();
            var hubOut = net.Segments.Where(s => s.Name.StartsWith("Verbindungsband", StringComparison.Ordinal) && s.Points.Count >= 2).ToList();
            if (hubInc.Count > 0 && hubOut.Count > 0) {
                double aHub = DeflDeg(hubInc[0].Points[hubInc[0].Points.Count - 2], hubInc[0].Points[hubInc[0].Points.Count - 1],
                    hubInc[0].Points[hubInc[0].Points.Count - 1] + (hubOut[0].Points[1] - hubOut[0].Points[0]));
                if (aHub >= 5.0) angles.Add(aHub);
            }

            List<double> NnSpacings(ICollection<ConveyorSegment> segs)
            {
                var list = segs.Where(s => s.Points.Count >= 2).ToList();
                var res = new List<double>();
                for (int i = 0; i < list.Count; ++i) {
                    if (list.Count < 2) break;
                    double best = double.MaxValue;
                    for (int j = 0; j < list.Count; ++j)
                        if (j != i) best = Math.Min(best, SegMidDist(list[i], list[j]));
                    res.Add(best);
                }
                return res;
            }

            var bridgeLens = net.BridgeBySpreaderId.Values
                .Where(s => s.Points.Count >= 2)
                .Select(s => PolyLen(s.Points))
                .ToArray();

            var grades = new List<double>();
            if (store != null) {
                foreach (var seg in net.Segments) {
                    if (!IsExternalGroundBelt(seg) && !seg.IsCoalBranch) continue;
                    for (int i = 0; i < seg.Points.Count - 1; ++i) {
                        float sl = Vector2.Distance(seg.Points[i], seg.Points[i + 1]);
                        int steps = Math.Max(1, (int)(sl / 10f));
                        for (int k = 0; k < steps; ++k) {
                            Vector2 p0 = Vector2.Lerp(seg.Points[i], seg.Points[i + 1], k / (float)steps);
                            Vector2 p1 = Vector2.Lerp(seg.Points[i], seg.Points[i + 1], (k + 1) / (float)steps);
                            double dxy = Vector2.Distance(p0, p1);
                            if (dxy >= 5.0) {
                                double dz = store.SampleHeight(p1.X, p1.Y) - store.SampleHeight(p0.X, p0.Y);
                                grades.Add(Math.Abs(Math.Atan2(dz, dxy) * 180.0 / Math.PI));
                            }
                        }
                    }
                }
            }

            return new ConveyorLayoutMetrics {
                HubToTerminalChainLengthsM = chainLens.ToArray(),
                HubToTerminalTransferCounts = chainXfers.ToArray(),
                TransferDeflectionAnglesDeg = angles.ToArray(),
                DumpBenchSpacingsM = NnSpacings(net.DumpBenchBySpreaderId.Values).ToArray(),
                FaceBenchSpacingsM = NnSpacings(net.FaceBenchByExcavatorId.Values).ToArray(),
                SpreaderBridgeLengthsM = bridgeLens,
                BeltGradesDeg = grades.ToArray()
            };
        }
    }
}
