using System;
using System.Collections.Generic;
using System.Linq;
using System.Numerics;
using G3Demos.Demos;

namespace LigniteDesktop
{
    public sealed class AutoExcavatorUnit
    {
        public string Id { get; }
        public string Label { get; }
        public string AssignedSpreaderId { get; }
        public ExcavatorSpec Spec { get; }
        public List<Vector2> BenchLine { get; }
        public List<Station> Stations { get; }
        public int StationIndex { get; private set; }
        public MiningOptions Options => _opts;

        public Vector2 Pos { get; private set; }
        public double Z { get; private set; }
        public float Yaw { get; private set; }
        public float BoomSlew { get; private set; }
        public float BoomPitch { get; private set; }
        public float WheelSpin { get; private set; }
        public double ExcavatedBankM3 { get; private set; }

        float _slewDir = 1f;
        bool _advancing;
        MiningOptions _opts;

        public AutoExcavatorUnit(string id, string label, string spreaderId, ExcavatorSpec spec, List<Vector2> benchLine, List<Station> stations, MiningOptions opts)
        {
            Id = id;
            Label = label;
            AssignedSpreaderId = spreaderId;
            Spec = spec;
            BenchLine = benchLine;
            Stations = stations;
            _opts = opts;
            if (stations.Count > 0) {
                Pos = stations[0].Pivot;
                Yaw = stations[0].TravelHeading;
            } else if (benchLine.Count > 0) {
                Pos = benchLine[0];
            }
        }

        public void SyncGround(DgmTileStore store)
        {
            if (store != null) Z = store.SampleHeight(Pos.X, Pos.Y);
        }

        public void Step(float simDt, float realDt, DgmTileStore store, ConveyorNetwork net, HashSet<int> touchedTiles)
        {
            WheelSpin += realDt * 4.5f;
            if (Stations.Count == 0 || store == null) return;
            if (StationIndex >= Stations.Count) StationIndex = 0;

            Station st = Stations[StationIndex];
            if (_advancing) {
                Vector2 diff = st.Pivot - Pos;
                float dist = diff.Length();
                float step = MathF.Min(dist, 0.12f * simDt);
                if (dist > 0.5f) {
                    Yaw = MathF.Atan2(diff.Y, diff.X);
                    Pos += Vector2.Normalize(diff) * step;
                }
                if (dist <= 1.0f) {
                    Pos = st.Pivot;
                    Yaw = st.TravelHeading;
                    _advancing = false;
                    BoomSlew = Wrap(st.Axis - Yaw) - st.Lo;
                    _slewDir = 1f;
                }
                Z = store.SampleHeight(Pos.X, Pos.Y);
                return;
            }

            float axisRel = Wrap(st.Axis - Yaw);
            float lo = axisRel - st.Lo, hi = axisRel + st.Hi;
            BoomSlew += _slewDir * 0.035f * simDt;
            BoomPitch = _opts.Kind == CutKind.Deep ? -0.18f : 0.14f;

            bool finishedSweep = (_slewDir > 0 && BoomSlew >= hi) || (_slewDir < 0 && BoomSlew <= lo);
            if (finishedSweep) {
                BoomSlew = Math.Clamp(BoomSlew, lo, hi);
                _slewDir = -_slewDir;

                double standZ = store.SampleHeight(Pos.X, Pos.Y);
                double high = _opts.Kind == CutKind.Deep ? 0 : _opts.HighWindow;
                double deep = _opts.Kind == CutKind.High ? 0 : _opts.DeepWindow;
                double floor = standZ - deep, window = Math.Max(2.0, high + deep);

                double[] before = (double[])store.RemovedByClass.Clone();
                var cutTiles = store.CarveSector(Pos.X, Pos.Y, st.Axis, st.Lo, st.Hi,
                    MiningPlan.InnerRadius(_opts), MiningPlan.OuterRadius(_opts),
                    floor, window, Math.Tan(_opts.BatterDeg * Math.PI / 180.0), out double removed);

                foreach (int t in cutTiles) touchedTiles.Add(t);
                if (removed > 0.1) {
                    ExcavatedBankM3 += removed;
                    double[] delta = new double[before.Length];
                    for (int i = 0; i < delta.Length; ++i) delta[i] = Math.Max(0.0, store.RemovedByClass[i] - before[i]);
                    net.EnqueueCut(delta, Id, AssignedSpreaderId);
                }

                StationIndex = (StationIndex + 1) % Stations.Count;
                _advancing = true;
            }
            Z = store.SampleHeight(Pos.X, Pos.Y);
        }

        static float Wrap(float a) { while (a > MathF.PI) a -= 2f * MathF.PI; while (a < -MathF.PI) a += 2f * MathF.PI; return a; }
    }

    public sealed class AutoMineCoordinator
    {
        public bool IsActive { get; private set; }
        public List<AutoExcavatorUnit> Excavators { get; } = new List<AutoExcavatorUnit>();
        public List<(string id, string label, SpreaderAgent agent, ConveyorSegment dumpBench)> Spreaders { get; } = new List<(string, string, SpreaderAgent, ConveyorSegment)>();
        readonly Dictionary<string, SpreaderAgent> _spreaderById = new Dictionary<string, SpreaderAgent>();

        public void Stop() => IsActive = false;

        public string BuildAndStart(
            DgmTileStore store,
            ConveyorNetwork net,
            int excavatorCount,
            int spreaderCount,
            MiningOptions baseOpts,
            IReadOnlyList<Vector2> excZone = null,
            IReadOnlyList<Vector2> dumpZone = null)
        {
            Excavators.Clear();
            Spreaders.Clear();
            _spreaderById.Clear();
            if (store == null || store.Tiles == null) return "Load terrain first.";

            excavatorCount = Math.Clamp(excavatorCount, 1, 4);
            spreaderCount = Math.Clamp(spreaderCount, 1, 3);

            // 1. Sample terrain on an 80 m grid to locate steep mining benches and gentle Innenkippe dump terraces
            const float step = 80f;
            float margin = 350f;
            var benchCandidates = new List<(Vector2 pos, float z, float slopeDeg, Vector2 grad)>();
            var dumpCandidates = new List<(Vector2 pos, float z, float slopeDeg)>();
            Vector2 pitFloor = new Vector2((float)store.WidthMetres * 0.5f, (float)store.HeightMetres * 0.5f);
            Vector2 rimPivot = new Vector2(margin + 200f, margin + 200f);
            float minZ = float.MaxValue, bestRimScore = float.MinValue;

            for (float y = margin; y <= store.HeightMetres - margin; y += step) {
                for (float x = margin; x <= store.WidthMetres - margin; x += step) {
                    float z = store.SampleHeight(x, y);
                    if (z < minZ) { minZ = z; pitFloor = new Vector2(x, y); }
                    float zx1 = store.SampleHeight(x + 25f, y), zx0 = store.SampleHeight(x - 25f, y);
                    float zy1 = store.SampleHeight(x, y + 25f), zy0 = store.SampleHeight(x, y - 25f);
                    Vector2 grad = new Vector2((zx1 - zx0) / 50f, (zy1 - zy0) / 50f);
                    float slopeDeg = MathF.Atan(grad.Length()) * 180f / MathF.PI;
                    if (slopeDeg >= 20f && slopeDeg <= 68f && z < store.ZRef - 8f)
                        benchCandidates.Add((new Vector2(x, y), z, slopeDeg, grad));
                    else if (slopeDeg <= 14f && z < store.ZRef - 30f && z > minZ + 10f)
                        dumpCandidates.Add((new Vector2(x, y), z, slopeDeg));
                    else if (slopeDeg <= 8f && z >= store.ZRef - 18f) {
                        // Prefer SW rim (Drehpunkt / Bandsammelpunkt) near the pit edge
                        float swBias = -((x / (float)store.WidthMetres) + (y / (float)store.HeightMetres));
                        float rScore = swBias * 400f - slopeDeg * 10f;
                        if (rScore > bestRimScore) { bestRimScore = rScore; rimPivot = new Vector2(x, y); }
                    }
                }
            }

            // Order mining bench candidates by elevation diversity (upper overburden -> mid -> deep coal)
            bool hasExcZone = excZone != null && excZone.Count >= 3;
            bool hasDumpZone = dumpZone != null && dumpZone.Count >= 3;
            var filteredBenches = hasExcZone
                ? benchCandidates.Where(c => PointInPolygon(c.pos, excZone)).ToList()
                : benchCandidates;
            if (hasExcZone && filteredBenches.Count == 0) {
                // If polygon has gentle slopes, sample grid points inside the polygon as bench seeds
                for (float y = margin; y <= store.HeightMetres - margin; y += step)
                    for (float x = margin; x <= store.WidthMetres - margin; x += step) {
                        var p = new Vector2(x, y);
                        if (PointInPolygon(p, excZone))
                            filteredBenches.Add((p, store.SampleHeight(x, y), 25f, Vector2.UnitX));
                    }
            }
            var filteredDumps = hasDumpZone
                ? dumpCandidates.Where(d => PointInPolygon(d.pos, dumpZone)).ToList()
                : dumpCandidates;
            if (hasDumpZone && filteredDumps.Count == 0) {
                for (float y = margin; y <= store.HeightMetres - margin; y += step)
                    for (float x = margin; x <= store.WidthMetres - margin; x += step) {
                        var p = new Vector2(x, y);
                        if (PointInPolygon(p, dumpZone))
                            filteredDumps.Add((p, store.SampleHeight(x, y), 5f));
                    }
            }

            filteredBenches.Sort((a, b) => b.slopeDeg.CompareTo(a.slopeDeg));

            var chosenBenches = new List<(List<Vector2> line, float z, bool faceRight)>();
            float[] targetBands = {
                (float)(store.ZRef - 35.0),
                (float)(store.ZRef - 110.0),
                (float)(store.ZRef - 190.0),
                minZ + 30f
            };

            for (int i = 0; i < excavatorCount; ++i) {
                float targetZ = targetBands[i % targetBands.Length];
                Vector2 seed = new Vector2((float)store.WidthMetres * (0.28f + 0.14f * i), (float)store.HeightMetres * 0.5f);
                float bestScore = float.MinValue;
                foreach (var c in filteredBenches) {
                    if (chosenBenches.Any(b => Vector2.Distance(b.line[0], c.pos) < (hasExcZone ? 260f : 650f))) continue;
                    float score = c.slopeDeg * 2f - MathF.Abs(c.z - targetZ) * 0.35f;
                    if (score > bestScore) { bestScore = score; seed = c.pos; }
                }
                var line = TraceContourLine(store, seed, hasExcZone ? 320f : 450f, 80f);
                if (hasExcZone) {
                    line = line.Where(p => PointInPolygon(p, excZone)).ToList();
                    if (line.Count < 2) line = new List<Vector2> { seed, seed + new Vector2(180f, 0f) };
                }
                // Determine which side of the line is higher (the mining face)
                Vector2 dir = line[line.Count - 1] - line[0];
                Vector2 right = dir.LengthSquared() > 1f ? Vector2.Normalize(new Vector2(dir.Y, -dir.X)) : Vector2.UnitX;
                Vector2 mid = line[line.Count / 2];
                bool faceRight = store.SampleHeight(mid.X + right.X * 60f, mid.Y + right.Y * 60f)
                              >= store.SampleHeight(mid.X - right.X * 60f, mid.Y - right.Y * 60f);
                chosenBenches.Add((line, store.SampleHeight(mid.X, mid.Y), faceRight));
            }

            // Pick contour-aligned dump benches on the Innenkippe:
            // - Tiefschuettung (j == 0): flat bench crest overlooking a deep pit void (>= 12 m drop toward pitFloor)
            // - Hochschuettung (j > 0): broad flat upper Hauptkippe terrace (<= 10 m elevation change across boom reach)
            var chosenDumps = new List<(List<Vector2> line, bool recultivate, bool dumpRight)>();
            for (int j = 0; j < spreaderCount; ++j) {
                bool recult = spreaderCount > 1 && j == spreaderCount - 1;
                Vector2 seed = pitFloor + new Vector2(280f * (j - 0.5f), -220f);
                float bestScore = float.MinValue;
                foreach (var d in filteredDumps) {
                    if (!hasDumpZone && chosenBenches.Any(b => Vector2.Distance(b.line[0], d.pos) < 700f)) continue;
                    if (chosenDumps.Any(dl => Vector2.Distance(dl.line[0], d.pos) < (hasDumpZone ? 260f : 600f))) continue;
                    float distPit = Vector2.Distance(d.pos, pitFloor);
                    if (!hasDumpZone && distPit < 150f) continue;
                    Vector2 toPit = distPit > 10f ? Vector2.Normalize(pitFloor - d.pos) : Vector2.UnitY;
                    float zAhead = store.SampleHeight(d.pos.X + toPit.X * 130f, d.pos.Y + toPit.Y * 130f);
                    float dropTowardPit = d.z - zAhead;

                    float score;
                    if (hasDumpZone) {
                        score = -d.slopeDeg * 3f + (recult ? 0f : dropTowardPit * 1.5f);
                    } else if (recult) {
                        // Broad flat upper Hauptkippe plateau away from steep cliffs
                        if (d.z < store.ZRef - 140f || MathF.Abs(dropTowardPit) > 12f) continue;
                        score = -d.slopeDeg * 4f - MathF.Abs(dropTowardPit) * 1.5f - MathF.Abs(distPit - 900f) * 0.05f;
                    } else {
                        // Vorkippe crest overlooking the deep pit void
                        if (dropTowardPit < 8f) continue;
                        score = MathF.Min(dropTowardPit, 40f) * 2.5f - d.slopeDeg * 3.5f - MathF.Abs(distPit - 650f) * 0.06f;
                    }
                    if (score > bestScore) { bestScore = score; seed = d.pos; }
                }

                // Trace a level contour along the dump bench, then keep a dead-straight flight (or 2 straight flights)
                var contour = TraceContourLine(store, seed, hasDumpZone ? 320f : 440f, 90f);
                if (hasDumpZone) {
                    contour = contour.Where(p => PointInPolygon(p, dumpZone)).ToList();
                    if (contour.Count < 2) contour = new List<Vector2> { seed, seed + new Vector2(220f, 0f) };
                }
                var straightLine = new List<Vector2> { contour[0], contour[contour.Count - 1] };
                Vector2 segDir = straightLine[1] - straightLine[0];
                Vector2 rightSide = segDir.LengthSquared() > 1f ? Vector2.Normalize(new Vector2(segDir.Y, -segDir.X)) : Vector2.UnitX;
                Vector2 midDump = 0.5f * (straightLine[0] + straightLine[1]);
                float zR = store.SampleHeight(midDump.X + rightSide.X * 110f, midDump.Y + rightSide.Y * 110f);
                float zL = store.SampleHeight(midDump.X - rightSide.X * 110f, midDump.Y - rightSide.Y * 110f);
                bool dumpRight = recult
                    ? MathF.Abs(zR - store.SampleHeight(midDump.X, midDump.Y)) <= MathF.Abs(zL - store.SampleHeight(midDump.X, midDump.Y))
                    : zR <= zL; // cast toward the lower pit void
                chosenDumps.Add((straightLine, recult, dumpRight));
            }

            // 2. Build multi-branch conveyor network anchored at the SW Drehpunkt (Bandverteiler + Kohlebunker on the outer rim)
            var excInputs = new List<(string id, Vector2 pos)>();
            var spInputs = new List<(string id, IReadOnlyList<Vector2> dumpLine)>();
            for (int i = 0; i < excavatorCount; ++i)
                excInputs.Add(($"Bagger_{i + 1}", chosenBenches[i].line[0]));
            for (int j = 0; j < spreaderCount; ++j)
                spInputs.Add(($"Absetzer_{j + 1}", chosenDumps[j].line));

            Vector2 bunkerPos = new Vector2(
                Math.Clamp(rimPivot.X - 240f, 120f, (float)store.WidthMetres - 120f),
                Math.Clamp(rimPivot.Y - 180f, 120f, (float)store.HeightMetres - 120f));
            net.BuildMultiTopology(store, excInputs, spInputs, bunkerPos, rimPivot);

            // 3. Create spreaders oriented along their contour-matched Kippstrosse
            for (int j = 0; j < spreaderCount; ++j) {
                string sid = $"Absetzer_{j + 1}";
                var seg = net.DumpBenchBySpreaderId[sid];
                bool recultivationSpreader = chosenDumps[j].recultivate;
                var agent = new SpreaderAgent {
                    Mode = recultivationSpreader ? DumpMode.Hochschuettung : DumpMode.Tiefschuettung,
                    TargetLiftM = recultivationSpreader ? 4.0 : -3.0,
                    DumpToRight = chosenDumps[j].dumpRight
                };
                agent.ResetToConveyor(store, seg);
                net.UpdateBswAndSpreader(store, agent.BswPos, agent.Pos, sid);
                Spreaders.Add((sid, $"Absetzer {756 + j}", agent, seg));
                _spreaderById[sid] = agent;
            }

            for (int i = 0; i < excavatorCount; ++i) {
                var (line, _, faceRight) = chosenBenches[i];
                var spec = ExcavatorSpec.Presets[i % ExcavatorSpec.Presets.Length];
                var opts = new MiningOptions {
                    Method = MiningMethod.FullBlockParallel,
                    Kind = baseOpts.Kind,
                    FaceRight = faceRight,
                    Slices = 1,
                    Pendel = true,
                    SweepTotalDeg = 80f,
                    CutDepth = 6f,
                    HighWindow = (float)Math.Min(baseOpts.HighWindow, spec.MaxBench),
                    DeepWindow = baseOpts.DeepWindow,
                    BatterDeg = baseOpts.BatterDeg,
                    Terraces = 1,
                    TopDown = false,
                    BothDirections = true,
                    Spec = spec
                };
                var passes = MiningPlan.Build(line, opts);
                var stations = passes.SelectMany(p => p.Stations).ToList();
                string sid = $"Absetzer_{(i % spreaderCount) + 1}";
                var unit = new AutoExcavatorUnit($"Bagger_{i + 1}", $"Bagger {288 + i}", sid, spec, line, stations, opts);
                unit.SyncGround(store);
                net.UpdateExcavatorTail(store, unit.Pos, unit.Yaw, unit.Id);
                Excavators.Add(unit);
            }

            IsActive = true;
            string modeStr = (hasExcZone || hasDumpZone) ? "Halbautomatik" : "Auto-Betrieb";
            return $"{modeStr} aktiv: {Excavators.Count} Bagger · {Spreaders.Count} Absetzer · Bandverteiler -> Kohle/Kippe.";
        }

        public static bool PointInPolygon(Vector2 p, IReadOnlyList<Vector2> poly)
        {
            if (poly == null || poly.Count < 3) return false;
            bool inside = false;
            for (int i = 0, j = poly.Count - 1; i < poly.Count; j = i++) {
                if (((poly[i].Y > p.Y) != (poly[j].Y > p.Y)) &&
                    (p.X < (poly[j].X - poly[i].X) * (p.Y - poly[i].Y) / (poly[j].Y - poly[i].Y + 1e-7f) + poly[i].X))
                    inside = !inside;
            }
            return inside;
        }

        public void Step(float simDt, float realDt, DgmTileStore store, ConveyorNetwork net, out List<int> touchedTiles)
        {
            touchedTiles = new List<int>();
            if (!IsActive || store == null) return;
            var touched = new HashSet<int>();

            foreach (var ex in Excavators) {
                ex.Step(simDt, realDt, store, net, touched);
                net.UpdateExcavatorTail(store, ex.Pos, ex.Yaw, ex.Id);
            }

            net.Step(simDt, sid => _spreaderById.TryGetValue(sid, out var sp) ? sp : null);

            foreach (var (sid, _, agent, bench) in Spreaders) {
                agent.Step(simDt, store, bench, out var dt);
                foreach (int t in dt) touched.Add(t);
                net.UpdateBswAndSpreader(store, agent.BswPos, agent.Pos, sid);
            }

            touchedTiles.AddRange(touched);
        }

        static List<Vector2> TraceContourLine(DgmTileStore store, Vector2 start, float totalLength, float stepLen)
        {
            var pts = new List<Vector2> { start };
            float targetZ = store.SampleHeight(start.X, start.Y);
            Vector2 cur = start;
            Vector2 prevDir = Vector2.UnitX;
            int steps = Math.Max(2, (int)(totalLength / stepLen));
            float w = (float)store.WidthMetres, h = (float)store.HeightMetres;

            for (int k = 0; k < steps; ++k) {
                float zx1 = store.SampleHeight(cur.X + 20f, cur.Y), zx0 = store.SampleHeight(cur.X - 20f, cur.Y);
                float zy1 = store.SampleHeight(cur.X, cur.Y + 20f), zy0 = store.SampleHeight(cur.X, cur.Y - 20f);
                Vector2 grad = new Vector2((zx1 - zx0) / 40f, (zy1 - zy0) / 40f);
                Vector2 tangent = grad.LengthSquared() > 1e-5f
                    ? Vector2.Normalize(new Vector2(-grad.Y, grad.X))
                    : prevDir;
                if (k > 0 && Vector2.Dot(tangent, prevDir) < 0) tangent = -tangent;
                prevDir = tangent;
                Vector2 next = cur + tangent * stepLen;
                // Gentle pull toward targetZ along gradient
                float errZ = store.SampleHeight(next.X, next.Y) - targetZ;
                if (grad.LengthSquared() > 1e-4f)
                    next -= Vector2.Normalize(grad) * Math.Clamp(errZ * 0.6f, -25f, 25f);
                next = new Vector2(Math.Clamp(next.X, 150f, w - 150f), Math.Clamp(next.Y, 150f, h - 150f));
                pts.Add(next);
                cur = next;
            }
            return pts;
        }
    }
}
