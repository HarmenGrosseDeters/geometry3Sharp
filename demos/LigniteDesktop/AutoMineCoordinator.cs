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
        public int CompletedPasses { get; private set; }
        public int BeltShiftCount { get; private set; }
        public double PassCutBankM3 { get; private set; }
        public float BandrueckenDowntimeSeconds { get; set; } = 7200f;

        float _slewDir = 1f;
        bool _advancing;
        float _sweepSeconds;   // simulated time of the current sweep
        public float CooldownSeconds => _cooldown;
        float _cooldown;       // remaining time the machine needs to dig off the last cut at its capacity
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

        public void Step(float simDt, float realDt, DgmTileStore store, ConveyorNetwork net, HashSet<int> touchedTiles,
            Func<double, double, double, (double cal, double ash, double sul)?> coalAssayFn = null)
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

            if (_cooldown > 0f) {
                // the cut is dug off at no more than the machine's capacity: wait for the rest of the time before the crawler step
                _cooldown -= simDt;
                if (_cooldown <= 0f) { _cooldown = 0f; _advancing = true; }
                Z = store.SampleHeight(Pos.X, Pos.Y);
                return;
            }
            _sweepSeconds += simDt;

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
                    PassCutBankM3 += removed;
                    double[] delta = new double[before.Length];
                    for (int i = 0; i < delta.Length; ++i) delta[i] = Math.Max(0.0, store.RemovedByClass[i] - before[i]);
                    var assay = (delta.Length > 3 && delta[3] > 0.01 && coalAssayFn != null)
                        ? coalAssayFn(Pos.X, Pos.Y, standZ)
                        : null;
                    net.EnqueueCut(delta, Id, AssignedSpreaderId,
                        assay?.cal, assay?.ash, assay?.sul);
                }

                int nextIdx = (StationIndex + 1) % Stations.Count;
                float extraDowntime = 0f;
                if (nextIdx == 0 && PassCutBankM3 > 0.1 && BenchLine.Count >= 2 && Stations.Count >= 2) {
                    PerformBandruecken(store, net);
                    CompletedPasses++;
                    BeltShiftCount++;
                    PassCutBankM3 = 0.0;
                    extraDowntime = BandrueckenDowntimeSeconds;
                }
                StationIndex = nextIdx;
                _cooldown = MathF.Max(0f, MinDigSeconds(removed, Spec) - _sweepSeconds) + extraDowntime;
                _sweepSeconds = 0f;
                if (_cooldown <= 0f) { _cooldown = 0f; _advancing = true; }
            }
            Z = store.SampleHeight(Pos.X, Pos.Y);
        }

        /// <summary> Shortest time (s) in which a machine of this spec can dig <paramref name="bankM3"/> of bank volume: the material swells by SpreaderAgent.SwellFactor and the loose volume per hour is bounded by the spec's capacity. </summary>
        public static float MinDigSeconds(double bankM3, ExcavatorSpec spec)
        {
            if (bankM3 <= 0 || spec == null || spec.CapacityLooseM3PerHour <= 0) return 0f;
            return (float)(bankM3 * SpreaderAgent.SwellFactor / spec.CapacityLooseM3PerHour * 3600.0);
        }

        void PerformBandruecken(DgmTileStore store, ConveyorNetwork net)
        {
            Vector2 d = BenchLine[BenchLine.Count - 1] - BenchLine[0];
            if (d.LengthSquared() < 1f) return;
            d = Vector2.Normalize(d);
            // FaceRight=true places the cut face to the right of BenchLine -> advance vector into the face is (d.Y, -d.X)
            Vector2 advanceDir = _opts.FaceRight ? new Vector2(d.Y, -d.X) : new Vector2(-d.Y, d.X);
            float shiftM = Math.Clamp(_opts.CutDepth * 2f, 8f, 14f);
            Vector2 delta = advanceDir * shiftM;
            float w = (float)(store?.WidthMetres ?? 10000);
            float h = (float)(store?.HeightMetres ?? 10000);
            Vector2 ClampPt(Vector2 p) => new Vector2(Math.Clamp(p.X, 60f, w - 60f), Math.Clamp(p.Y, 60f, h - 60f));

            for (int i = 0; i < BenchLine.Count; ++i)
                BenchLine[i] = ClampPt(BenchLine[i] + delta);
            for (int i = 0; i < Stations.Count; ++i) {
                var stCopy = Stations[i];
                stCopy.Pivot = ClampPt(stCopy.Pivot + delta);
                Stations[i] = stCopy;
            }
            // ShiftFaceConveyor uses left normal (-d.Y, d.X): pass -shiftM when advancing right, +shiftM when advancing left
            net?.ShiftFaceConveyor(store, Id, _opts.FaceRight ? -shiftM : shiftM);
        }

        static float Wrap(float a) { while (a > MathF.PI) a -= 2f * MathF.PI; while (a < -MathF.PI) a += 2f * MathF.PI; return a; }
    }

    public sealed class PrimaryPitMask
    {
        readonly float _x0, _y0, _cellSize, _w, _h;
        readonly int _nx, _ny;
        readonly bool[,] _inPit;
        readonly bool[,] _inPitOrRim;
        readonly int[,] _distFromPit;

        public bool HasPit { get; }
        public Vector2 PitFloor { get; }
        public float MinZ { get; }
        public float PitRadiusM { get; }

        internal PrimaryPitMask(
            float x0, float y0, float cellSize, float w, float h,
            int nx, int ny, bool hasPit, Vector2 pitFloor, float minZ, float pitRadiusM,
            bool[,] inPit, bool[,] inPitOrRim, int[,] distFromPit)
        {
            _x0 = x0; _y0 = y0; _cellSize = cellSize; _w = w; _h = h;
            _nx = nx; _ny = ny; HasPit = hasPit; PitFloor = pitFloor; MinZ = minZ; PitRadiusM = pitRadiusM;
            _inPit = inPit; _inPitOrRim = inPitOrRim; _distFromPit = distFromPit;
        }

        public bool ContainsPit(float x, float y)
        {
            if (!HasPit) return false;
            int ix = Math.Clamp((int)MathF.Floor((x - _x0) / _cellSize), 0, _nx - 1);
            int iy = Math.Clamp((int)MathF.Floor((y - _y0) / _cellSize), 0, _ny - 1);
            return _inPit[ix, iy];
        }

        public bool ContainsOrNearRim(float x, float y)
        {
            if (!HasPit) return true;
            int ix = Math.Clamp((int)MathF.Floor((x - _x0) / _cellSize), 0, _nx - 1);
            int iy = Math.Clamp((int)MathF.Floor((y - _y0) / _cellSize), 0, _ny - 1);
            return _inPitOrRim[ix, iy];
        }

        public Vector2 FindRimPivot(DgmTileStore store, Vector2 fallback)
        {
            if (!HasPit || store == null) return fallback;
            float maxRimM = MathF.Min(950f, MathF.Min(_w, _h) * 0.14f);
            int maxRimCells = Math.Max(3, (int)MathF.Ceiling(maxRimM / _cellSize));
            float probeSpan = Math.Clamp(_cellSize * 0.35f, 8f, 25f);
            float bestScore = float.MinValue;
            Vector2 best = fallback;
            bool foundFlatRim = false;

            for (int iy = 0; iy < _ny; ++iy) {
                for (int ix = 0; ix < _nx; ++ix) {
                    int distCells = _distFromPit[ix, iy];
                    if (distCells < 1 || distCells > maxRimCells) continue;
                    float margin = MathF.Min(120f, MathF.Min(_w, _h) * 0.08f);
                    float x = Math.Clamp(_x0 + (ix + 0.5f) * _cellSize, margin, _w - margin);
                    float y = Math.Clamp(_y0 + (iy + 0.5f) * _cellSize, margin, _h - margin);
                    float z = store.SampleHeight(x, y);
                    if (z < store.ZRef - 38f) continue;

                    float zx1 = store.SampleHeight(Math.Min(_w - 1f, x + probeSpan), y);
                    float zx0 = store.SampleHeight(Math.Max(0f, x - probeSpan), y);
                    float zy1 = store.SampleHeight(x, Math.Min(_h - 1f, y + probeSpan));
                    float zy0 = store.SampleHeight(x, Math.Max(0f, y - probeSpan));
                    float gx = (zx1 - zx0) / (2f * probeSpan);
                    float gy = (zy1 - zy0) / (2f * probeSpan);
                    float slopeDeg = MathF.Atan(MathF.Sqrt(gx * gx + gy * gy)) * 180f / MathF.PI;
                    if (slopeDeg > 10f) continue;

                    float swPref = -((x - PitFloor.X) + (y - PitFloor.Y)) / Math.Max(200f, PitRadiusM);
                    float distM = distCells * _cellSize;
                    float score = swPref - slopeDeg * 0.2f - MathF.Abs(distM - 350f) * 0.003f;
                    if (score > bestScore) { bestScore = score; best = new Vector2(x, y); foundFlatRim = true; }
                }
            }
            if (foundFlatRim) return best;

            for (int iy = 0; iy < _ny; ++iy) {
                for (int ix = 0; ix < _nx; ++ix) {
                    if (_distFromPit[ix, iy] != 1) continue;
                    float margin = MathF.Min(120f, MathF.Min(_w, _h) * 0.08f);
                    float x = Math.Clamp(_x0 + (ix + 0.5f) * _cellSize, margin, _w - margin);
                    float y = Math.Clamp(_y0 + (iy + 0.5f) * _cellSize, margin, _h - margin);
                    float score = -((x - PitFloor.X) + (y - PitFloor.Y));
                    if (score > bestScore) { bestScore = score; best = new Vector2(x, y); }
                }
            }
            return best;
        }
    }

    public sealed class AutoMineCoordinator
    {
        public bool IsActive { get; private set; }
        public bool HasMachines => Excavators.Count > 0 || Spreaders.Count > 0;
        public List<AutoExcavatorUnit> Excavators { get; } = new List<AutoExcavatorUnit>();
        public List<(string id, string label, SpreaderAgent agent, ConveyorSegment dumpBench)> Spreaders { get; } = new List<(string, string, SpreaderAgent, ConveyorSegment)>();
        readonly Dictionary<string, SpreaderAgent> _spreaderById = new Dictionary<string, SpreaderAgent>();
        readonly Dictionary<string, int> _spreaderShiftCountById = new Dictionary<string, int>();

        public int GetSpreaderShiftCount(string spreaderId) =>
            !string.IsNullOrEmpty(spreaderId) && _spreaderShiftCountById.TryGetValue(spreaderId, out int c) ? c : 0;

        public void Stop() => IsActive = false;

        /// <summary> True after <see cref="Stop"/> while the machines still exist: belts and spreaders stand still (nothing is delivered), they are not handed to the manual spreader. </summary>
        public bool FreezesBelts => HasMachines && !IsActive;

        /// <summary> Terrain counters at the start of the current run; the mass balance of a run is measured against it. </summary>
        public MassBalanceBaseline RunBaseline { get; private set; }

        void BeginRun(DgmTileStore store, ConveyorNetwork net)
        {
            net.ResetRunCounters();
            RunBaseline = MassBalanceBaseline.Capture(store);
        }

        public void Clear()
        {
            IsActive = false;
            Excavators.Clear();
            Spreaders.Clear();
            _spreaderById.Clear();
            _spreaderShiftCountById.Clear();
        }

        /// <summary>
        /// Isolates the single deepest open-pit basin via 8-connected flood-fill from the deepest terrain point
        /// so auto-planned benches, dumps, distributor hubs, and critical slopes stay inside one connected mine.
        /// </summary>
        public static PrimaryPitMask BuildPrimaryPitMask(DgmTileStore store, float stepM = 80f, float depthThresholdM = 12f)
        {
            if (store == null || store.Tiles == null) {
                return new PrimaryPitMask(0, 0, 80f, 1000f, 1000f, 1, 1, false, Vector2.Zero, 0f, 500f,
                    new bool[1, 1], new bool[1, 1] { { true } }, new int[1, 1]);
            }
            float w = (float)store.WidthMetres, h = (float)store.HeightMetres;
            float minDim = MathF.Min(w, h);
            float cellSize = Math.Clamp(stepM, MathF.Max(10f, minDim / 260f), MathF.Max(10f, minDim / 25f));
            int nx = Math.Max(4, (int)MathF.Floor(w / cellSize));
            int ny = Math.Max(4, (int)MathF.Floor(h / cellSize));
            var elev = new float[nx, ny];
            float minZ = float.MaxValue;
            int minIx = nx / 2, minIy = ny / 2;
            for (int iy = 0; iy < ny; ++iy) {
                float y = Math.Clamp((iy + 0.5f) * cellSize, 0f, h - 1f);
                for (int ix = 0; ix < nx; ++ix) {
                    float x = Math.Clamp((ix + 0.5f) * cellSize, 0f, w - 1f);
                    float z = store.SampleHeight(x, y);
                    elev[ix, iy] = z;
                    if (z < minZ) { minZ = z; minIx = ix; minIy = iy; }
                }
            }
            var pitFloor = new Vector2((minIx + 0.5f) * cellSize, (minIy + 0.5f) * cellSize);
            double pitRelief = Math.Max(0.0, store.ZRef - minZ);
            double adaptiveDrop = Math.Clamp(pitRelief * 0.22, depthThresholdM, 85.0);
            double cutoff = store.ZRef - adaptiveDrop;
            var inPit = new bool[nx, ny];
            var inPitOrRim = new bool[nx, ny];
            var dist = new int[nx, ny];
            for (int iy = 0; iy < ny; ++iy)
                for (int ix = 0; ix < nx; ++ix)
                    dist[ix, iy] = -1;

            if (elev[minIx, minIy] >= cutoff) {
                for (int iy = 0; iy < ny; ++iy)
                    for (int ix = 0; ix < nx; ++ix)
                        inPitOrRim[ix, iy] = true;
                return new PrimaryPitMask(0f, 0f, cellSize, w, h, nx, ny, false, pitFloor, minZ, minDim * 0.25f,
                    inPit, inPitOrRim, dist);
            }

            // 8-connected BFS from deepest point across depressed cells (< ZRef - depthThresholdM)
            var q = new Queue<(int x, int y)>();
            inPit[minIx, minIy] = true;
            dist[minIx, minIy] = 0;
            q.Enqueue((minIx, minIy));
            int pitCount = 0;
            while (q.Count > 0) {
                var (cx, cy) = q.Dequeue();
                pitCount++;
                for (int dy = -1; dy <= 1; ++dy) {
                    for (int dx = -1; dx <= 1; ++dx) {
                        if (dx == 0 && dy == 0) continue;
                        int nx2 = cx + dx, ny2 = cy + dy;
                        if (nx2 < 0 || nx2 >= nx || ny2 < 0 || ny2 >= ny || inPit[nx2, ny2]) continue;
                        if (elev[nx2, ny2] < cutoff) {
                            inPit[nx2, ny2] = true;
                            dist[nx2, ny2] = 0;
                            q.Enqueue((nx2, ny2));
                        }
                    }
                }
            }

            // Multi-source BFS outwards from primary pit basin to mark immediate rim collar
            var rq = new Queue<(int x, int y)>();
            for (int iy = 0; iy < ny; ++iy)
                for (int ix = 0; ix < nx; ++ix)
                    if (inPit[ix, iy]) rq.Enqueue((ix, iy));

            float rimHaloM = MathF.Min(750f, minDim * 0.10f);
            int rimHaloCells = Math.Max(2, (int)MathF.Ceiling(rimHaloM / cellSize));
            int maxSearchCells = Math.Max(rimHaloCells, (int)MathF.Ceiling(MathF.Min(950f, minDim * 0.14f) / cellSize));
            while (rq.Count > 0) {
                var (cx, cy) = rq.Dequeue();
                int dNext = dist[cx, cy] + 1;
                if (dNext > maxSearchCells) continue;
                for (int dy = -1; dy <= 1; ++dy) {
                    for (int dx = -1; dx <= 1; ++dx) {
                        if (dx == 0 && dy == 0) continue;
                        int nx2 = cx + dx, ny2 = cy + dy;
                        if (nx2 < 0 || nx2 >= nx || ny2 < 0 || ny2 >= ny || dist[nx2, ny2] >= 0) continue;
                        dist[nx2, ny2] = dNext;
                        rq.Enqueue((nx2, ny2));
                    }
                }
            }
            for (int iy = 0; iy < ny; ++iy)
                for (int ix = 0; ix < nx; ++ix)
                    inPitOrRim[ix, iy] = inPit[ix, iy] || (dist[ix, iy] > 0 && dist[ix, iy] <= rimHaloCells);

            float pitRadiusM = MathF.Max(cellSize * 2f, MathF.Sqrt(pitCount * cellSize * cellSize / MathF.PI));
            return new PrimaryPitMask(0f, 0f, cellSize, w, h, nx, ny, true, pitFloor, minZ, pitRadiusM,
                inPit, inPitOrRim, dist);
        }

        public string StartOptimized(
            DgmTileStore store,
            ConveyorNetwork net,
            OptimizationResult opt,
            int spreaderCount,
            IReadOnlyList<Vector2> dumpZone = null)
        {
            if (opt == null || opt.SelectedBenches.Count == 0) return opt?.Summary ?? "No optimized benches.";
            Excavators.Clear();
            Spreaders.Clear();
            _spreaderById.Clear();
            _spreaderShiftCountById.Clear();

            spreaderCount = Math.Clamp(spreaderCount, 1, 3);
            var pitMask = BuildPrimaryPitMask(store);
            Vector2 pitFloor = pitMask.PitFloor;
            const float step = 120f;
            float margin = 350f;
            var dumpCandidates = new List<(Vector2 pos, float z, float slopeDeg)>();

            for (float y = margin; y <= store.HeightMetres - margin; y += step) {
                for (float x = margin; x <= store.WidthMetres - margin; x += step) {
                    if (!pitMask.ContainsOrNearRim(x, y)) continue;
                    float z = store.SampleHeight(x, y);
                    float slopeDeg = MathF.Atan(store.Gradient(x, y, 12.0)) * 180f / MathF.PI;
                    if (slopeDeg <= 14f && z < store.ZRef - 30f && z > pitMask.MinZ + 10f) dumpCandidates.Add((new Vector2(x, y), z, slopeDeg));
                }
            }
            Vector2 rimPivot = pitMask.FindRimPivot(store, new Vector2(550f, 550f));

            bool hasDumpZone = dumpZone != null && dumpZone.Count >= 3;
            var chosenDumps = new List<(List<Vector2> line, bool recult, bool dumpRight)>();
            for (int j = 0; j < spreaderCount; ++j) {
                bool recult = spreaderCount > 1 && j == spreaderCount - 1;
                Vector2 seed = pitFloor + new Vector2(280f * (j - 0.5f), -220f);
                if (hasDumpZone) {
                    var (c, maj, min, _, halfMin) = PolygonFrame(dumpZone);
                    float t = spreaderCount == 1 ? 0f : -0.6f + 1.2f * j / (spreaderCount - 1);
                    seed = c + min * (t * MathF.Min(halfMin, 140f));
                    Vector2 p0 = ClipRayToPolygon(seed, -maj, dumpZone, 220f);
                    Vector2 p1 = ClipRayToPolygon(seed, maj, dumpZone, 220f);
                    Vector2 segDir = p1 - p0;
                    Vector2 rightSide = segDir.LengthSquared() > 1f ? Vector2.Normalize(new Vector2(segDir.Y, -segDir.X)) : Vector2.UnitX;
                    Vector2 mid = 0.5f * (p0 + p1);
                    bool rIn = PointInPolygon(mid + rightSide * 75f, dumpZone);
                    bool lIn = PointInPolygon(mid - rightSide * 75f, dumpZone);
                    chosenDumps.Add((new List<Vector2> { p0, p1 }, recult, rIn != lIn ? rIn : true));
                } else {
                    float bestScore = float.MinValue;
                    foreach (var d in dumpCandidates) {
                        if (opt.SelectedBenches.Any(b => Vector2.Distance(b.BenchLine[0], d.pos) < 650f)) continue;
                        if (chosenDumps.Any(dl => Vector2.Distance(dl.line[0], d.pos) < 550f)) continue;
                        float distPit = Vector2.Distance(d.pos, pitFloor);
                        if (distPit < 150f) continue;
                        Vector2 toPit = Vector2.Normalize(pitFloor - d.pos);
                        float drop = d.z - store.SampleHeight(d.pos.X + toPit.X * 130f, d.pos.Y + toPit.Y * 130f);
                        float score = recult ? -d.slopeDeg * 4f - MathF.Abs(drop) * 1.5f : MathF.Min(drop, 40f) * 2.5f - d.slopeDeg * 3.5f;
                        if (score > bestScore) { bestScore = score; seed = d.pos; }
                    }
                    var contour = TraceContourLine(store, seed, 440f, 110f);
                    var line = new List<Vector2> { contour[0], contour[contour.Count - 1] };
                    Vector2 segDir = line[1] - line[0];
                    Vector2 rightSide = segDir.LengthSquared() > 1f ? Vector2.Normalize(new Vector2(segDir.Y, -segDir.X)) : Vector2.UnitX;
                    Vector2 mid = 0.5f * (line[0] + line[1]);
                    bool dumpRight = store.SampleHeight(mid.X + rightSide.X * 110f, mid.Y + rightSide.Y * 110f)
                                  <= store.SampleHeight(mid.X - rightSide.X * 110f, mid.Y - rightSide.Y * 110f);
                    chosenDumps.Add((line, recult, dumpRight));
                }
            }

            var excInputs = opt.SelectedBenches.Select((b, idx) => ($"Bagger_{idx + 1}", b.BenchLine[0], (IReadOnlyList<Vector2>)b.BenchLine, b.Options.FaceRight)).ToList();
            var spInputs = chosenDumps.Select((d, idx) => ($"Absetzer_{idx + 1}", (IReadOnlyList<Vector2>)d.line)).ToList();
            Vector2 outDir = Vector2.DistanceSquared(rimPivot, pitFloor) > 1f
                ? Vector2.Normalize(rimPivot - pitFloor)
                : new Vector2(-1f, -1f) / MathF.Sqrt(2f);
            Vector2 bunkerPos = new Vector2(
                Math.Clamp(rimPivot.X + outDir.X * 240f, 120f, (float)store.WidthMetres - 120f),
                Math.Clamp(rimPivot.Y + outDir.Y * 240f, 120f, (float)store.HeightMetres - 120f));
            net.BuildMultiTopology(store, excInputs, spInputs, bunkerPos, rimPivot);

            for (int j = 0; j < spreaderCount; ++j) {
                string sid = $"Absetzer_{j + 1}";
                var seg = net.DumpBenchBySpreaderId[sid];
                bool recult = chosenDumps[j].recult;
                var agent = new SpreaderAgent {
                    Mode = recult ? DumpMode.Hochschuettung : DumpMode.Tiefschuettung,
                    TargetLiftM = recult ? 4.0 : -3.0,
                    DumpToRight = chosenDumps[j].dumpRight
                };
                agent.ResetToConveyor(store, seg);
                net.UpdateBswAndSpreader(store, agent.BswPos, agent.Pos, sid);
                Spreaders.Add((sid, $"Absetzer {756 + j}", agent, seg));
                _spreaderById[sid] = agent;
            }

            for (int i = 0; i < opt.SelectedBenches.Count; ++i) {
                var b = opt.SelectedBenches[i];
                string sid = $"Absetzer_{(i % spreaderCount) + 1}";
                var unit = new AutoExcavatorUnit($"Bagger_{i + 1}", $"Bagger {288 + i}", sid, b.Options.Spec, b.BenchLine, b.Stations, b.Options);
                unit.SyncGround(store);
                net.UpdateExcavatorTail(store, unit.Pos, unit.Yaw, unit.Id);
                Excavators.Add(unit);
            }

            BeginRun(store, net);
            IsActive = true;
            return opt.Summary;
        }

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
            _spreaderShiftCountById.Clear();
            if (store == null || store.Tiles == null) return "Load terrain first.";

            excavatorCount = Math.Clamp(excavatorCount, 1, 4);
            spreaderCount = Math.Clamp(spreaderCount, 1, 3);

            // 1. Isolate the primary connected open-pit basin so benches, dumps, and Bandverteiler stay inside one mine
            var pitMask = BuildPrimaryPitMask(store);
            const float step = 80f;
            float margin = 350f;
            var benchCandidates = new List<(Vector2 pos, float z, float slopeDeg, Vector2 grad)>();
            var dumpCandidates = new List<(Vector2 pos, float z, float slopeDeg)>();
            Vector2 pitFloor = pitMask.PitFloor;
            float minZ = pitMask.MinZ;

            for (float y = margin; y <= store.HeightMetres - margin; y += step) {
                for (float x = margin; x <= store.WidthMetres - margin; x += step) {
                    if (!pitMask.ContainsOrNearRim(x, y)) continue;
                    float z = store.SampleHeight(x, y);
                    float zx1 = store.SampleHeight(x + 25f, y), zx0 = store.SampleHeight(x - 25f, y);
                    float zy1 = store.SampleHeight(x, y + 25f), zy0 = store.SampleHeight(x, y - 25f);
                    Vector2 grad = new Vector2((zx1 - zx0) / 50f, (zy1 - zy0) / 50f);
                    float slopeDeg = MathF.Atan(grad.Length()) * 180f / MathF.PI;
                    if (slopeDeg >= 20f && slopeDeg <= 68f && z < store.ZRef - 8f)
                        benchCandidates.Add((new Vector2(x, y), z, slopeDeg, grad));
                    else if (slopeDeg <= 14f && z < store.ZRef - 30f && z > minZ + 10f)
                        dumpCandidates.Add((new Vector2(x, y), z, slopeDeg));
                }
            }
            Vector2 rimPivot = pitMask.FindRimPivot(store, new Vector2(margin + 200f, margin + 200f));

            // Order mining bench candidates by elevation diversity (upper overburden -> mid -> deep coal)
            bool hasExcZone = excZone != null && excZone.Count >= 3;
            bool hasDumpZone = dumpZone != null && dumpZone.Count >= 3;
            var filteredBenches = new List<(Vector2 pos, float z, float slopeDeg, Vector2 grad)>();
            if (hasExcZone) {
                SamplePolygonGrid(store, excZone, 25f, filteredBenches);
            } else {
                filteredBenches.AddRange(benchCandidates);
            }
            var filteredDumps = new List<(Vector2 pos, float z, float slopeDeg)>();
            if (hasDumpZone) {
                var tmp = new List<(Vector2 pos, float z, float slopeDeg, Vector2 grad)>();
                SamplePolygonGrid(store, dumpZone, 25f, tmp);
                foreach (var t in tmp) filteredDumps.Add((t.pos, t.z, t.slopeDeg));
            } else {
                filteredDumps.AddRange(dumpCandidates);
            }

            filteredBenches.Sort((a, b) => b.slopeDeg.CompareTo(a.slopeDeg));

            var chosenBenches = new List<(List<Vector2> line, float z, bool faceRight)>();
            float[] targetBands = {
                (float)(store.ZRef - 35.0),
                (float)(store.ZRef - 110.0),
                (float)(store.ZRef - 190.0),
                minZ + 30f
            };

            if (hasExcZone && filteredBenches.Count > 0) {
                // Partition the user's excavation polygon into excavatorCount strips along its major axis
                var (polyCenter, majorAxis, minorAxis, halfMaj, _) = PolygonFrame(excZone);
                float minSep = Math.Max(40f, (2f * halfMaj) / Math.Max(1, excavatorCount * 2));
                for (int i = 0; i < excavatorCount; ++i) {
                    float t = excavatorCount == 1 ? 0f : -0.7f + 1.4f * i / (excavatorCount - 1);
                    Vector2 stripCenter = polyCenter + majorAxis * (t * halfMaj);
                    Vector2 seed = filteredBenches.OrderBy(c => Vector2.DistanceSquared(c.pos, stripCenter)).First().pos;
                    Vector2 p0 = ClipRayToPolygon(seed, -majorAxis, excZone, 180f);
                    Vector2 p1 = ClipRayToPolygon(seed, majorAxis, excZone, 180f);
                    if (Vector2.Distance(p0, p1) < 30f) {
                        p0 = ClipRayToPolygon(seed, -minorAxis, excZone, 180f);
                        p1 = ClipRayToPolygon(seed, minorAxis, excZone, 180f);
                    }
                    var line = new List<Vector2> { p0, p1 };
                    Vector2 dir = p1 - p0;
                    Vector2 right = dir.LengthSquared() > 1f ? Vector2.Normalize(new Vector2(dir.Y, -dir.X)) : Vector2.UnitX;
                    Vector2 mid = 0.5f * (p0 + p1);
                    bool faceRight = store.SampleHeight(mid.X + right.X * 50f, mid.Y + right.Y * 50f)
                                  >= store.SampleHeight(mid.X - right.X * 50f, mid.Y - right.Y * 50f);
                    chosenBenches.Add((line, store.SampleHeight(mid.X, mid.Y), faceRight));
                }
            } else {
                for (int i = 0; i < excavatorCount; ++i) {
                    float targetZ = targetBands[i % targetBands.Length];
                    Vector2 seed = new Vector2((float)store.WidthMetres * (0.28f + 0.14f * i), (float)store.HeightMetres * 0.5f);
                    if (!pitMask.ContainsOrNearRim(seed.X, seed.Y)) seed = pitFloor;
                    float bestScore = float.MinValue;
                    foreach (var c in filteredBenches) {
                        if (chosenBenches.Any(b => Vector2.Distance(b.line[0], c.pos) < 650f)) continue;
                        float score = c.slopeDeg * 2f - MathF.Abs(c.z - targetZ) * 0.35f;
                        if (score > bestScore) { bestScore = score; seed = c.pos; }
                    }
                    var line = TraceContourLine(store, seed, 450f, 80f);
                    Vector2 dir = line[line.Count - 1] - line[0];
                    Vector2 right = dir.LengthSquared() > 1f ? Vector2.Normalize(new Vector2(dir.Y, -dir.X)) : Vector2.UnitX;
                    Vector2 mid = line[line.Count / 2];
                    bool faceRight = store.SampleHeight(mid.X + right.X * 60f, mid.Y + right.Y * 60f)
                                  >= store.SampleHeight(mid.X - right.X * 60f, mid.Y - right.Y * 60f);
                    chosenBenches.Add((line, store.SampleHeight(mid.X, mid.Y), faceRight));
                }
            }

            // Pick contour-aligned dump benches on the Innenkippe or strictly inside dumpZone
            var chosenDumps = new List<(List<Vector2> line, bool recultivate, bool dumpRight)>();
            if (hasDumpZone && filteredDumps.Count > 0) {
                var (polyCenter, majorAxis, minorAxis, halfMaj, halfMin) = PolygonFrame(dumpZone);
                for (int j = 0; j < spreaderCount; ++j) {
                    bool recult = spreaderCount > 1 && j == spreaderCount - 1;
                    float t = spreaderCount == 1 ? 0f : -0.65f + 1.3f * j / (spreaderCount - 1);
                    Vector2 stripCenter = polyCenter + minorAxis * (t * MathF.Min(halfMin, 140f));
                    Vector2 seed = filteredDumps.OrderBy(d => Vector2.DistanceSquared(d.pos, stripCenter)).First().pos;
                    Vector2 p0 = ClipRayToPolygon(seed, -majorAxis, dumpZone, 220f);
                    Vector2 p1 = ClipRayToPolygon(seed, majorAxis, dumpZone, 220f);
                    var straightLine = new List<Vector2> { p0, p1 };
                    Vector2 segDir = p1 - p0;
                    Vector2 rightSide = segDir.LengthSquared() > 1f ? Vector2.Normalize(new Vector2(segDir.Y, -segDir.X)) : Vector2.UnitX;
                    Vector2 midDump = 0.5f * (p0 + p1);
                    // Orient boom into the interior of dumpZone (or downhill if both are inside)
                    bool rIn = PointInPolygon(midDump + rightSide * 75f, dumpZone);
                    bool lIn = PointInPolygon(midDump - rightSide * 75f, dumpZone);
                    bool dumpRight = rIn != lIn ? rIn : (store.SampleHeight(midDump.X + rightSide.X * 90f, midDump.Y + rightSide.Y * 90f)
                                                       <= store.SampleHeight(midDump.X - rightSide.X * 90f, midDump.Y - rightSide.Y * 90f));
                    chosenDumps.Add((straightLine, recult, dumpRight));
                }
            } else {
                for (int j = 0; j < spreaderCount; ++j) {
                    bool recult = spreaderCount > 1 && j == spreaderCount - 1;
                    Vector2 seed = pitFloor + new Vector2(280f * (j - 0.5f), -220f);
                    float bestScore = float.MinValue;
                    foreach (var d in filteredDumps) {
                        if (chosenBenches.Any(b => Vector2.Distance(b.line[0], d.pos) < 700f)) continue;
                        if (chosenDumps.Any(dl => Vector2.Distance(dl.line[0], d.pos) < 600f)) continue;
                        float distPit = Vector2.Distance(d.pos, pitFloor);
                        if (distPit < 150f) continue;
                        Vector2 toPit = Vector2.Normalize(pitFloor - d.pos);
                        float zAhead = store.SampleHeight(d.pos.X + toPit.X * 130f, d.pos.Y + toPit.Y * 130f);
                        float dropTowardPit = d.z - zAhead;

                        float score;
                        if (recult) {
                            if (d.z < store.ZRef - 140f || MathF.Abs(dropTowardPit) > 12f) continue;
                            score = -d.slopeDeg * 4f - MathF.Abs(dropTowardPit) * 1.5f - MathF.Abs(distPit - 900f) * 0.05f;
                        } else {
                            if (dropTowardPit < 8f) continue;
                            score = MathF.Min(dropTowardPit, 40f) * 2.5f - d.slopeDeg * 3.5f - MathF.Abs(distPit - 650f) * 0.06f;
                        }
                        if (score > bestScore) { bestScore = score; seed = d.pos; }
                    }

                    var contour = TraceContourLine(store, seed, 440f, 110f);
                    var straightLine = new List<Vector2> { contour[0], contour[contour.Count - 1] };
                    Vector2 segDir = straightLine[1] - straightLine[0];
                    Vector2 rightSide = segDir.LengthSquared() > 1f ? Vector2.Normalize(new Vector2(segDir.Y, -segDir.X)) : Vector2.UnitX;
                    Vector2 midDump = 0.5f * (straightLine[0] + straightLine[1]);
                    float zR = store.SampleHeight(midDump.X + rightSide.X * 110f, midDump.Y + rightSide.Y * 110f);
                    float zL = store.SampleHeight(midDump.X - rightSide.X * 110f, midDump.Y - rightSide.Y * 110f);
                    bool dumpRight = recult
                        ? MathF.Abs(zR - store.SampleHeight(midDump.X, midDump.Y)) <= MathF.Abs(zL - store.SampleHeight(midDump.X, midDump.Y))
                        : zR <= zL;
                    chosenDumps.Add((straightLine, recult, dumpRight));
                }
            }

            // 2. Build multi-branch conveyor network anchored at the primary pit's Bandverteiler + Kohlebunker on the outer rim
            var excInputs = new List<(string id, Vector2 pos, IReadOnlyList<Vector2> benchLine, bool faceOnRight)>();
            var spInputs = new List<(string id, IReadOnlyList<Vector2> dumpLine)>();
            for (int i = 0; i < excavatorCount; ++i)
                excInputs.Add(($"Bagger_{i + 1}", chosenBenches[i].line[0], chosenBenches[i].line, chosenBenches[i].faceRight));
            for (int j = 0; j < spreaderCount; ++j)
                spInputs.Add(($"Absetzer_{j + 1}", chosenDumps[j].line));

            Vector2 outDir = Vector2.DistanceSquared(rimPivot, pitFloor) > 1f
                ? Vector2.Normalize(rimPivot - pitFloor)
                : new Vector2(-1f, -1f) / MathF.Sqrt(2f);
            Vector2 bunkerPos = new Vector2(
                Math.Clamp(rimPivot.X + outDir.X * 240f, 120f, (float)store.WidthMetres - 120f),
                Math.Clamp(rimPivot.Y + outDir.Y * 240f, 120f, (float)store.HeightMetres - 120f));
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
                var spec = baseOpts?.Spec ?? ExcavatorSpec.Presets[i % ExcavatorSpec.Presets.Length];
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

            BeginRun(store, net);
            IsActive = true;
            string modeStr = (hasExcZone || hasDumpZone) ? "Halbautomatik" : "Auto-Betrieb";
            return $"{modeStr} aktiv: {Excavators.Count} Bagger · {Spreaders.Count} Absetzer · Bandverteiler -> Kohle/Kippe.";
        }

        static void SamplePolygonGrid(DgmTileStore store, IReadOnlyList<Vector2> poly, float step, List<(Vector2 pos, float z, float slopeDeg, Vector2 grad)> dst)
        {
            float minX = poly.Min(p => p.X), maxX = poly.Max(p => p.X);
            float minY = poly.Min(p => p.Y), maxY = poly.Max(p => p.Y);
            for (float y = minY; y <= maxY; y += step) {
                for (float x = minX; x <= maxX; x += step) {
                    var p = new Vector2(x, y);
                    if (!PointInPolygon(p, poly)) continue;
                    float z = store.SampleHeight(x, y);
                    float gx = (store.SampleHeight(x + 15f, y) - store.SampleHeight(x - 15f, y)) / 30f;
                    float gy = (store.SampleHeight(x, y + 15f) - store.SampleHeight(x, y - 15f)) / 30f;
                    var grad = new Vector2(gx, gy);
                    dst.Add((p, z, MathF.Atan(grad.Length()) * 180f / MathF.PI, grad));
                }
            }
            if (dst.Count == 0) {
                var c = new Vector2(poly.Average(p => p.X), poly.Average(p => p.Y));
                dst.Add((c, store.SampleHeight(c.X, c.Y), 10f, Vector2.UnitX));
            }
        }

        static (Vector2 center, Vector2 major, Vector2 minor, float halfMaj, float halfMin) PolygonFrame(IReadOnlyList<Vector2> poly)
        {
            var center = new Vector2(poly.Average(p => p.X), poly.Average(p => p.Y));
            Vector2 bestEdge = poly[1] - poly[0];
            float bestLen = bestEdge.LengthSquared();
            for (int i = 0; i < poly.Count; ++i) {
                Vector2 e = poly[(i + 1) % poly.Count] - poly[i];
                if (e.LengthSquared() > bestLen) { bestLen = e.LengthSquared(); bestEdge = e; }
            }
            Vector2 major = bestLen > 1e-4f ? Vector2.Normalize(bestEdge) : Vector2.UnitX;
            Vector2 minor = new Vector2(-major.Y, major.X);
            float minU = float.MaxValue, maxU = float.MinValue, minV = float.MaxValue, maxV = float.MinValue;
            foreach (var p in poly) {
                Vector2 d = p - center;
                float u = Vector2.Dot(d, major), v = Vector2.Dot(d, minor);
                minU = MathF.Min(minU, u); maxU = MathF.Max(maxU, u);
                minV = MathF.Min(minV, v); maxV = MathF.Max(maxV, v);
            }
            return (center, major, minor, MathF.Max(40f, 0.5f * (maxU - minU)), MathF.Max(40f, 0.5f * (maxV - minV)));
        }

        static Vector2 ClipRayToPolygon(Vector2 origin, Vector2 dir, IReadOnlyList<Vector2> poly, float maxLen)
        {
            Vector2 lastInside = origin;
            for (float d = 15f; d <= maxLen; d += 15f) {
                Vector2 p = origin + dir * d;
                if (!PointInPolygon(p, poly)) break;
                lastInside = p;
            }
            return lastInside;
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

        public void Step(float simDt, float realDt, DgmTileStore store, ConveyorNetwork net, out List<int> touchedTiles,
            Func<double, double, double, (double cal, double ash, double sul)?> coalAssayFn = null)
        {
            touchedTiles = new List<int>();
            if (!IsActive || store == null) return;
            var touched = new HashSet<int>();

            foreach (var ex in Excavators) {
                ex.Step(simDt, realDt, store, net, touched, coalAssayFn);
                net.UpdateExcavatorTail(store, ex.Pos, ex.Yaw, ex.Id);
            }

            net.Step(simDt, sid => _spreaderById.TryGetValue(sid, out var sp) ? sp : null);

            foreach (var (sid, _, agent, bench) in Spreaders) {
                agent.Step(simDt, store, bench, out var dt);
                foreach (int t in dt) touched.Add(t);
                if (agent.ConsumePassWrapped()) {
                    // Retreat the dump conveyor away from the active pit void after a full bench lift
                    float shift = agent.DumpToRight ? 24f : -24f;
                    net.ShiftDumpConveyor(store, sid, shift);
                    agent.SyncPoseFromBsw(store, bench);
                    _spreaderShiftCountById[sid] = GetSpreaderShiftCount(sid) + 1;
                }
                net.UpdateBswAndSpreader(store, agent.BswPos, agent.Pos, sid);
            }

            touchedTiles.AddRange(touched);
        }

        public static List<Vector2> TraceContourLine(DgmTileStore store, Vector2 start, float totalLength, float stepLen)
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
