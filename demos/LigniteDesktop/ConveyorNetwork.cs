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

        public double TotalEnqueuedBankM3 { get; private set; }
        public double CoalDeliveredBankM3 { get; private set; }
        public double OverburdenDeliveredBankM3 { get; private set; }

        public double OverburdenInTransitBankM3
        {
            get
            {
                double sum = 0;
                foreach (var s in Segments)
                    foreach (var p in s.Packets)
                        if (p.MaterialClass != 3) sum += p.BankVolumeM3;
                return sum;
            }
        }

        public double CoalInTransitBankM3
        {
            get
            {
                double sum = 0;
                foreach (var s in Segments)
                    foreach (var p in s.Packets)
                        if (p.MaterialClass == 3) sum += p.BankVolumeM3;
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
            Nodes.Clear();
            Segments.Clear();

            float w = (float)(store?.WidthMetres ?? 10000);
            float h = (float)(store?.HeightMetres ?? 10000);
            Vector2 ClampPt(Vector2 p) => new Vector2(Math.Clamp(p.X, 60f, w - 60f), Math.Clamp(p.Y, 60f, h - 60f));
            double Elev(Vector2 p) => store != null ? store.SampleHeight(p.X, p.Y) : 0.0;

            Vector2 feedPos = ClampPt(excPos + new Vector2(-45f, -20f));
            Vector2 dumpStart, dumpEnd;
            if (dumpLine != null && dumpLine.Count >= 2) {
                dumpStart = ClampPt(dumpLine[0]);
                dumpEnd = ClampPt(dumpLine[dumpLine.Count - 1]);
            } else {
                // Default Innenkippe bench ~650 m behind/south-west of the excavator
                dumpStart = ClampPt(excPos + new Vector2(-500f, -350f));
                dumpEnd = ClampPt(dumpStart + new Vector2(600f, 0f));
            }

            Vector2 bvPos = ClampPt(new Vector2(
                0.5f * (feedPos.X + dumpStart.X),
                Math.Min(feedPos.Y, dumpStart.Y) - 180f));
            Vector2 bunkerPos = ClampPt(coalBunkerPos ?? new Vector2(bvPos.X + 420f, bvPos.Y - 260f));

            ExcavatorFeed = new ConveyorNode("feed", ConveyorNodeKind.ExcavatorFeed, feedPos, Elev(feedPos));
            Bandverteiler = new ConveyorNode("bv", ConveyorNodeKind.Bandverteiler, bvPos, Elev(bvPos));
            CoalBunker = new ConveyorNode("bunker", ConveyorNodeKind.CoalBunker, bunkerPos, Elev(bunkerPos));
            TripperBsw = new ConveyorNode("bsw", ConveyorNodeKind.TripperCarBsw, dumpStart, Elev(dumpStart));
            SpreaderNode = new ConveyorNode("spreader", ConveyorNodeKind.Spreader, dumpStart + new Vector2(0f, 35f), Elev(dumpStart));

            Nodes.AddRange(new[] { ExcavatorFeed, Bandverteiler, CoalBunker, TripperBsw, SpreaderNode });

            FaceSegment = new ConveyorSegment("Strossenband (Abbau)", ExcavatorFeed, Bandverteiler,
                new List<Vector2> { feedPos, new Vector2(feedPos.X, bvPos.Y), bvPos }, isShiftable: true);
            CoalSegment = new ConveyorSegment("Kohleband -> Kraftwerk", Bandverteiler, CoalBunker,
                new List<Vector2> { bvPos, bunkerPos }, isShiftable: false, isCoalBranch: true);
            var linkSeg = new ConveyorSegment("Verbindungsband", Bandverteiler, TripperBsw,
                new List<Vector2> { bvPos, dumpStart }, isShiftable: false);

            var dumpPts = (dumpLine != null && dumpLine.Count >= 2)
                ? dumpLine.Select(ClampPt).ToList()
                : new List<Vector2> { dumpStart, dumpEnd };
            DumpBenchSegment = new ConveyorSegment("Kippstrossenband", TripperBsw, TripperBsw, dumpPts, isShiftable: true);
            BswBridgeSegment = new ConveyorSegment("BSW -> Absetzer", TripperBsw, SpreaderNode,
                new List<Vector2> { TripperBsw.Position, SpreaderNode.Position }, isShiftable: false);

            Segments.Add(FaceSegment);
            Segments.Add(CoalSegment);
            Segments.Add(linkSeg);
            Segments.Add(DumpBenchSegment);
            Segments.Add(BswBridgeSegment);
        }

        public void UpdateExcavatorTail(DgmTileStore store, Vector2 excPos, float excYaw)
        {
            if (ExcavatorFeed == null || FaceSegment == null) return;
            Vector2 tail = excPos - new Vector2(MathF.Cos(excYaw), MathF.Sin(excYaw)) * 55f;
            if (store != null) {
                tail.X = Math.Clamp(tail.X, 40f, (float)store.WidthMetres - 40f);
                tail.Y = Math.Clamp(tail.Y, 40f, (float)store.HeightMetres - 40f);
                ExcavatorFeed.ElevationM = store.SampleHeight(tail.X, tail.Y);
            }
            ExcavatorFeed.Position = tail;
            if (FaceSegment.Points.Count > 0) {
                FaceSegment.Points[0] = tail;
                FaceSegment.RecomputeLength();
            }
        }

        public void UpdateBswAndSpreader(DgmTileStore store, Vector2 bswPos, Vector2 spreaderPos)
        {
            if (TripperBsw == null || SpreaderNode == null || BswBridgeSegment == null) return;
            TripperBsw.Position = bswPos;
            SpreaderNode.Position = spreaderPos;
            if (store != null) {
                TripperBsw.ElevationM = store.SampleHeight(bswPos.X, bswPos.Y);
                SpreaderNode.ElevationM = store.SampleHeight(spreaderPos.X, spreaderPos.Y);
            }
            if (BswBridgeSegment.Points.Count >= 2) {
                BswBridgeSegment.Points[0] = bswPos;
                BswBridgeSegment.Points[1] = spreaderPos;
                BswBridgeSegment.RecomputeLength();
            }
        }

        public void EnqueueCut(double[] bankDeltaByClass)
        {
            if (FaceSegment == null || bankDeltaByClass == null) return;
            for (int c = 0; c < bankDeltaByClass.Length; ++c) {
                double vol = bankDeltaByClass[c];
                if (vol <= 0.01) continue;
                FaceSegment.Packets.Add(new BeltPacket {
                    MaterialClass = c,
                    BankVolumeM3 = vol,
                    DistanceM = 0.0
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

        public void Step(double simDt, SpreaderAgent spreader)
        {
            if (simDt <= 0 || Segments.Count == 0) return;
            var arrivals = new List<(ConveyorSegment seg, BeltPacket pkt)>();

            foreach (var seg in Segments) {
                // DumpBenchSegment is a rail for the BSW rather than a directional transfer edge
                if (seg == DumpBenchSegment) continue;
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
                        ConveyorSegment next = pkt.MaterialClass == 3
                            ? CoalSegment
                            : Segments.FirstOrDefault(s => s.From == Bandverteiler && s.To == TripperBsw);
                        if (next != null) {
                            pkt.DistanceM = 0;
                            next.Packets.Add(pkt);
                        }
                        break;

                    case ConveyorNodeKind.CoalBunker:
                        CoalDeliveredBankM3 += pkt.BankVolumeM3;
                        break;

                    case ConveyorNodeKind.TripperCarBsw:
                        if (BswBridgeSegment != null) {
                            pkt.DistanceM = 0;
                            BswBridgeSegment.Packets.Add(pkt);
                        }
                        break;

                    case ConveyorNodeKind.Spreader:
                        OverburdenDeliveredBankM3 += pkt.BankVolumeM3;
                        spreader?.ReceiveOverburden(pkt.MaterialClass, pkt.BankVolumeM3);
                        break;
                }
            }
        }
    }
}
