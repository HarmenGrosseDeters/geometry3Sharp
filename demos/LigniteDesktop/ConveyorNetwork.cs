using System;
using System.Collections.Generic;
using System.Linq;
using System.Numerics;

namespace LigniteDesktop
{
    public enum ConveyorNodeKind
    {
        ExcavatorFeed,
        Bandverteiler,
        TripperCarBsw,
        Spreader,
        CoalBunker
    }

    public sealed class BeltPacket
    {
        public int MaterialClass;
        public double BankVolumeM3;
        public double DistanceM;
        public string TargetSpreaderId;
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

        /// <summary> Puts material on the belt; it waits at the start if the belt is at capacity </summary>
        public void Offer(BeltPacket p) { p.DistanceM = 0; Queue.Enqueue(p); }

        /// <summary> Admits queued material onto the belt for <paramref name="simDt"/> seconds at no more than the capacity (packets are split, bank volume is kept) </summary>
        public void Admit(double simDt)
        {
            _admitBudgetM3 = Math.Min(_admitBudgetM3 + CapacityBankM3PerHour * simDt / 3600.0, Math.Max(CapacityBankM3PerHour * simDt / 3600.0, 1.0));
            while (Queue.Count > 0 && _admitBudgetM3 > 1e-9) {
                var p = Queue.Peek();
                if (p.BankVolumeM3 <= _admitBudgetM3) {
                    _admitBudgetM3 -= p.BankVolumeM3;
                    Queue.Dequeue();
                    Packets.Add(p);
                } else {
                    var part = new BeltPacket { MaterialClass = p.MaterialClass, BankVolumeM3 = _admitBudgetM3, DistanceM = 0, TargetSpreaderId = p.TargetSpreaderId };
                    p.BankVolumeM3 -= _admitBudgetM3;
                    _admitBudgetM3 = 0;
                    Packets.Add(part);
                }
            }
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
    }

    /// <summary>
    /// Simulates the open-pit conveyor belt network:
    /// Excavator Beladegeraet -> Strossenband (shiftable) -> Bandverteiler ->
    ///   (a) Lignite (class 3) -> Kohlebunker / Kraftwerk
    ///   (b) Overburden (classes 0,1,2,4) -> Verbindungsband -> Kippstrossenband (shiftable) -> BSW -> Absetzer.
    /// </summary>
    public sealed class ConveyorNetwork
    {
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

        public Dictionary<string, ConveyorSegment> FaceSegmentsById { get; } = new Dictionary<string, ConveyorSegment>();
        public Dictionary<string, ConveyorSegment> DumpBenchBySpreaderId { get; } = new Dictionary<string, ConveyorSegment>();
        public Dictionary<string, ConveyorSegment> BridgeBySpreaderId { get; } = new Dictionary<string, ConveyorSegment>();
        public Dictionary<string, ConveyorNode> BswBySpreaderId { get; } = new Dictionary<string, ConveyorNode>();
        public Dictionary<string, ConveyorNode> SpreaderNodesById { get; } = new Dictionary<string, ConveyorNode>();
        public List<Vector2> TransferStations { get; } = new List<Vector2>();

        public double TotalEnqueuedBankM3 { get; private set; }
        public double CoalDeliveredBankM3 { get; private set; }
        public double OverburdenDeliveredBankM3 { get; private set; }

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

        public void BuildTopology(DgmTileStore store, Vector2 excPos, IReadOnlyList<Vector2> dumpLine, Vector2? coalBunkerPos = null)
        {
            var dumpPts = (dumpLine != null && dumpLine.Count >= 2)
                ? dumpLine.ToList()
                : new List<Vector2> { excPos + new Vector2(-500f, -350f), excPos + new Vector2(100f, -350f) };
            BuildMultiTopology(store,
                new[] { ("exc0", excPos) },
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
            Nodes.Clear();
            Segments.Clear();
            FaceSegmentsById.Clear();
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
                TerrainPlanner.PlanConveyorRoute(store, bvPos, bunkerPos, 15f), isShiftable: false, isCoalBranch: true);
            Segments.Add(CoalSegment);

            for (int i = 0; i < excavators.Count; ++i) {
                var (id, pos) = excavators[i];
                Vector2 feedPos = ClampPt(pos + new Vector2(-45f, -20f));
                var feed = new ConveyorNode(id, ConveyorNodeKind.ExcavatorFeed, feedPos, Elev(feedPos));
                Nodes.Add(feed);
                var faceSeg = new ConveyorSegment($"Strossenband ({id})", feed, Bandverteiler,
                    TerrainPlanner.PlanConveyorRoute(store, feedPos, bvPos, 15f), isShiftable: true);
                Segments.Add(faceSeg);
                FaceSegmentsById[id] = faceSeg;
                if (i == 0) { ExcavatorFeed = feed; FaceSegment = faceSeg; }
            }

            for (int j = 0; j < spreaders.Count; ++j) {
                var (sid, line) = spreaders[j];
                var pts = (line != null && line.Count >= 2 ? line : new[] { firstDump, firstDump + new Vector2(500f, 0f) }).Select(ClampPt).ToList();
                Vector2 dumpStart = pts[0];
                var bsw = new ConveyorNode($"bsw_{sid}", ConveyorNodeKind.TripperCarBsw, dumpStart, Elev(dumpStart));
                var spNode = new ConveyorNode(sid, ConveyorNodeKind.Spreader, dumpStart + new Vector2(0f, 35f), Elev(dumpStart));
                Nodes.Add(bsw);
                Nodes.Add(spNode);
                BswBySpreaderId[sid] = bsw;
                SpreaderNodesById[sid] = spNode;

                var linkSeg = new ConveyorSegment($"Verbindungsband -> {sid}", Bandverteiler, bsw,
                    TerrainPlanner.PlanConveyorRoute(store, bvPos, dumpStart, 15f), isShiftable: false);
                var dumpSeg = new ConveyorSegment($"Kippstrossenband ({sid})", bsw, bsw, pts, isShiftable: true);
                var bridgeSeg = new ConveyorSegment($"BSW -> {sid}", bsw, spNode,
                    new List<Vector2> { bsw.Position, spNode.Position }, isShiftable: false);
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
            }
        }

        public void UpdateExcavatorTail(DgmTileStore store, Vector2 excPos, float excYaw, string excavatorId = null)
        {
            ConveyorSegment faceSeg = excavatorId != null && FaceSegmentsById.TryGetValue(excavatorId, out var fs) ? fs : FaceSegment;
            if (faceSeg == null) return;
            var feed = faceSeg.From;
            Vector2 tail = excPos - new Vector2(MathF.Cos(excYaw), MathF.Sin(excYaw)) * 55f;
            if (store != null) {
                tail.X = Math.Clamp(tail.X, 40f, (float)store.WidthMetres - 40f);
                tail.Y = Math.Clamp(tail.Y, 40f, (float)store.HeightMetres - 40f);
                feed.ElevationM = store.SampleHeight(tail.X, tail.Y);
            }
            feed.Position = tail;
            if (faceSeg.Points.Count > 0) {
                faceSeg.Points[0] = tail;
                faceSeg.RecomputeLength();
            }
        }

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

        public void EnqueueCut(double[] bankDeltaByClass, string excavatorId = null, string targetSpreaderId = null)
        {
            ConveyorSegment faceSeg = excavatorId != null && FaceSegmentsById.TryGetValue(excavatorId, out var fs) ? fs : FaceSegment;
            if (faceSeg == null || bankDeltaByClass == null) return;
            for (int c = 0; c < bankDeltaByClass.Length; ++c) {
                double vol = bankDeltaByClass[c];
                if (vol <= 0.01) continue;
                faceSeg.Offer(new BeltPacket {
                    MaterialClass = c,
                    BankVolumeM3 = vol,
                    DistanceM = 0.0,
                    TargetSpreaderId = targetSpreaderId
                });
                TotalEnqueuedBankM3 += vol;
            }
        }

        /// <summary>
        /// Shifts the dump bench conveyor (Bandruecken) laterally by <paramref name="lateralOffsetM"/> metres.
        /// </summary>
        public void ShiftDumpConveyor(DgmTileStore store, float lateralOffsetM)
        {
            if (DumpBenchSegment == null || DumpBenchSegment.Points.Count < 2) return;
            Vector2 dir = DumpBenchSegment.Points[DumpBenchSegment.Points.Count - 1] - DumpBenchSegment.Points[0];
            if (dir.LengthSquared() < 1f) return;
            dir = Vector2.Normalize(dir);
            Vector2 normal = new Vector2(-dir.Y, dir.X) * lateralOffsetM;
            float w = (float)(store?.WidthMetres ?? 10000);
            float h = (float)(store?.HeightMetres ?? 10000);
            for (int i = 0; i < DumpBenchSegment.Points.Count; ++i) {
                Vector2 p = DumpBenchSegment.Points[i] + normal;
                DumpBenchSegment.Points[i] = new Vector2(Math.Clamp(p.X, 60f, w - 60f), Math.Clamp(p.Y, 60f, h - 60f));
            }
            DumpBenchSegment.RecomputeLength();
            // Update link segment endpoint to match new dump start
            var link = Segments.FirstOrDefault(s => s.From == Bandverteiler && s.To == TripperBsw);
            if (link != null && link.Points.Count >= 2) {
                link.Points[link.Points.Count - 1] = DumpBenchSegment.Points[0];
                link.RecomputeLength();
            }
        }

        public void Step(double simDt, SpreaderAgent spreader) => Step(simDt, _ => spreader);

        public void Step(double simDt, Func<string, SpreaderAgent> resolveSpreader)
        {
            if (simDt <= 0 || Segments.Count == 0) return;
            var arrivals = new List<(ConveyorSegment seg, BeltPacket pkt)>();

            foreach (var seg in Segments) {
                // DumpBenchSegment is a rail for the BSW rather than a directional transfer edge
                if (seg.From == seg.To) continue;
                seg.Admit(simDt);
                double advance = seg.BeltSpeedMs * simDt;
                for (int i = seg.Packets.Count - 1; i >= 0; --i) {
                    var p = seg.Packets[i];
                    p.DistanceM += advance;
                    if (p.DistanceM >= seg.LengthM) {
                        seg.Packets.RemoveAt(i);
                        arrivals.Add((seg, p));
                    }
                }
            }

            foreach (var (seg, pkt) in arrivals) {
                switch (seg.To.Kind) {
                    case ConveyorNodeKind.Bandverteiler:
                        ConveyorSegment next = null;
                        if (pkt.MaterialClass == 3) {
                            next = CoalSegment;
                        } else if (BswBySpreaderId.Count > 1) {
                            // Selective geotechnical routing: clay/silt (2) -> deep Vorkippe (index 0),
                            // sand/gravel (1,4) -> Stuetzkoerper (index 1 % N), loess/topsoil (0) -> recultivation (last)
                            var keys = BswBySpreaderId.Keys.ToList();
                            string chosenSid = pkt.MaterialClass switch {
                                2 => keys[0],
                                0 => keys[keys.Count - 1],
                                _ => keys[Math.Min(1, keys.Count - 1)]
                            };
                            if (BswBySpreaderId.TryGetValue(chosenSid, out var geoBsw))
                                next = Segments.FirstOrDefault(s => s.From == Bandverteiler && s.To == geoBsw);
                        } else if (!string.IsNullOrEmpty(pkt.TargetSpreaderId) && BswBySpreaderId.TryGetValue(pkt.TargetSpreaderId, out var targetBsw)) {
                            next = Segments.FirstOrDefault(s => s.From == Bandverteiler && s.To == targetBsw);
                        }
                        next ??= Segments.FirstOrDefault(s => s.From == Bandverteiler && s.To.Kind == ConveyorNodeKind.TripperCarBsw);
                        if (next != null) {
                            next.Offer(pkt);
                        }
                        break;

                    case ConveyorNodeKind.CoalBunker:
                        CoalDeliveredBankM3 += pkt.BankVolumeM3;
                        break;

                    case ConveyorNodeKind.TripperCarBsw:
                        var bridge = BridgeBySpreaderId.Values.FirstOrDefault(b => b.From == seg.To) ?? BswBridgeSegment;
                        if (bridge != null) {
                            bridge.Offer(pkt);
                        }
                        break;

                    case ConveyorNodeKind.Spreader:
                        OverburdenDeliveredBankM3 += pkt.BankVolumeM3;
                        resolveSpreader?.Invoke(seg.To.Id)?.ReceiveOverburden(pkt.MaterialClass, pkt.BankVolumeM3);
                        break;
                }
            }
        }
    }
}
