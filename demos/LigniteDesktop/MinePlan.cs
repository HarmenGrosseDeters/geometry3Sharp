using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Numerics;
using System.Runtime.InteropServices;
using System.Security.Cryptography;
using System.Text;
using System.Text.Json;
using System.Text.Json.Serialization;
using G3Demos.Demos;

namespace LigniteDesktop
{
    public sealed class PlanTerrainRef
    {
        /// <summary> short id of the terrain the plan was made on: a SHA-256 over its size, origin, height range and every stored height cell (including the cut/dump flag), so two different terrain states never share an id. A plan saved after mining therefore names the mined state; the data itself is never stored </summary>
        public string Id { get; set; } = "";
        public string Summary { get; set; } = "";
        public int TilesX { get; set; }
        public int TilesY { get; set; }
    }

    public sealed class PlanOptions
    {
        public string ExcavatorPreset { get; set; } = "Bagger 288";
        public MiningMethod Method { get; set; } = MiningMethod.FullBlockParallel;
        public CutKind Kind { get; set; } = CutKind.High;
        public bool FaceRight { get; set; } = true;
        public int Slices { get; set; } = 1;
        public bool Pendel { get; set; } = true;
        public float SweepTotalDeg { get; set; } = 80f;
        public float CutDepth { get; set; } = 6f;
        public float HighWindow { get; set; } = 30f;
        public float DeepWindow { get; set; } = 8f;
        public float BatterDeg { get; set; } = 55f;
        public int Terraces { get; set; } = 0;
        public bool TopDown { get; set; } = false;
        public bool BothDirections { get; set; } = true;

        public static PlanOptions From(MiningOptions o) => new PlanOptions {
            ExcavatorPreset = o.Spec.Name, Method = o.Method, Kind = o.Kind, FaceRight = o.FaceRight, Slices = o.Slices, Pendel = o.Pendel,
            SweepTotalDeg = o.SweepTotalDeg, CutDepth = o.CutDepth, HighWindow = o.HighWindow, DeepWindow = o.DeepWindow, BatterDeg = o.BatterDeg,
            Terraces = o.Terraces, TopDown = o.TopDown, BothDirections = o.BothDirections
        };

        public MiningOptions ToMiningOptions()
        {
            var spec = ExcavatorSpec.FindPreset(ExcavatorPreset) ?? ExcavatorSpec.Bagger288;
            return new MiningOptions {
                Method = Method, Kind = Kind, FaceRight = FaceRight, Slices = Math.Clamp(Slices, 1, 20), Pendel = Pendel,
                SweepTotalDeg = Math.Clamp(SweepTotalDeg, 5f, 180f), CutDepth = Math.Clamp(CutDepth, 1f, 40f),
                HighWindow = Math.Clamp(HighWindow, 1f, (float)spec.MaxBench), DeepWindow = Math.Clamp(DeepWindow, 0f, 60f),
                BatterDeg = Math.Clamp(BatterDeg, 20f, 85f), Terraces = Math.Clamp(Terraces, 0, 10), TopDown = TopDown, BothDirections = BothDirections, Spec = spec
            };
        }
    }

    public sealed class PlanSimulation
    {
        /// <summary> fixed simulation step in seconds (a fixed step makes a run reproducible) </summary>
        public float StepS { get; set; } = 2f;
        public int Steps { get; set; } = 1800;
    }

    /// <summary>
    /// One saved planning: everything that determines a run except the terrain, which is referenced by id. The same plan on the same terrain gives the same result
    /// (<see cref="PlanEvaluator"/>); the file is plain, versioned JSON so that tools can edit it.
    /// </summary>
    public sealed class MinePlan
    {
        public const int CurrentSchemaVersion = 2;   // 2: optional "water" section (wells, sump pumps, aquifer); version 1 files still load
        public int SchemaVersion { get; set; } = CurrentSchemaVersion;
        public string Name { get; set; } = "plan";
        public string Notes { get; set; } = "";
        public PlanTerrainRef Terrain { get; set; } = new PlanTerrainRef();
        /// <summary> "auto": the auto planner places benches (Excavators/Spreaders, optional zones). "path": one excavator follows PathMarks (MiningPlan), the spreaders as in auto mode. </summary>
        public string Mode { get; set; } = "auto";
        public int Excavators { get; set; } = 3;
        public int Spreaders { get; set; } = 2;
        public PlanOptions Options { get; set; } = new PlanOptions();
        public List<float[]> PathMarks { get; set; } = new List<float[]>();
        public List<float[]> DumpMarks { get; set; } = new List<float[]>();
        public List<float[]> ExcavationZone { get; set; } = new List<float[]>();
        public List<float[]> DumpZone { get; set; } = new List<float[]>();
        public PlanSimulation Simulation { get; set; } = new PlanSimulation();
        /// <summary> water management (Suempfung): wells, sump pumps, aquifer; null = not simulated </summary>
        public PlanWater Water { get; set; }
        /// <summary> time model of the excavators (shifts, service, failures, weather, run-up; see <see cref="MineTimeModelOptions"/>); null = nameplate round the clock </summary>
        public MineTimeModelOptions TimeModel { get; set; }
        /// <summary> what the mine is asked to produce in a year; with a time model it sets the demand factor (and reports whether the fleet can meet it); null = full demand </summary>
        public ProductionPlan Production { get; set; }

        static readonly JsonSerializerOptions Json = new JsonSerializerOptions {
            WriteIndented = true,
            PropertyNamingPolicy = JsonNamingPolicy.CamelCase,
            Converters = { new JsonStringEnumConverter() },
            MaxDepth = 16
        };

        public string ToJson() => JsonSerializer.Serialize(this, Json);

        /// <summary> parses and validates; throws <see cref="InvalidDataException"/> with a readable reason </summary>
        public static MinePlan FromJson(string json)
        {
            if (json != null && json.Length > 4_000_000) throw new InvalidDataException("plan file too large");
            MinePlan p;
            try { p = JsonSerializer.Deserialize<MinePlan>(json ?? "", Json); }
            catch (Exception ex) when (ex is JsonException || ex is NotSupportedException) { throw new InvalidDataException("not a plan: " + ex.Message); }
            if (p == null) throw new InvalidDataException("empty plan");
            if (p.SchemaVersion < 1 || p.SchemaVersion > CurrentSchemaVersion)
                throw new InvalidDataException($"plan schema version {p.SchemaVersion} is not supported (this build reads 1..{CurrentSchemaVersion})");
            if (p.Mode != "auto" && p.Mode != "path") throw new InvalidDataException("mode must be 'auto' or 'path'");
            p.Excavators = Math.Clamp(p.Excavators, 1, 4);
            p.Spreaders = Math.Clamp(p.Spreaders, 1, 3);
            p.Options ??= new PlanOptions(); p.Terrain ??= new PlanTerrainRef(); p.Simulation ??= new PlanSimulation();
            p.PathMarks ??= new List<float[]>(); p.DumpMarks ??= new List<float[]>(); p.ExcavationZone ??= new List<float[]>(); p.DumpZone ??= new List<float[]>();
            foreach (var list in new[] { p.PathMarks, p.DumpMarks, p.ExcavationZone, p.DumpZone }) {
                if (list.Count > 2000) throw new InvalidDataException("too many points");
                foreach (var pt in list)
                    if (pt == null || pt.Length != 2 || !float.IsFinite(pt[0]) || !float.IsFinite(pt[1])) throw new InvalidDataException("points must be [x, y] with finite numbers");
            }
            if (!(p.Simulation.StepS >= 0.1f && p.Simulation.StepS <= 30f)) throw new InvalidDataException("simulation.stepS must be 0.1..30");
            p.Simulation.Steps = Math.Clamp(p.Simulation.Steps, 1, 43200);
            p.Water?.Validate();
            try { if (p.TimeModel != null) new MineTimeModel(p.TimeModel); p.Production?.Validate(); }
            catch (ArgumentException ex) { throw new InvalidDataException("timeModel/production: " + ex.Message); }
            if (p.Production != null && p.TimeModel == null) throw new InvalidDataException("production needs a timeModel");
            return p;
        }

        public static List<Vector2> ToVectors(List<float[]> pts) => pts.Select(p => new Vector2(p[0], p[1])).ToList();
        public static List<float[]> FromVectors(IEnumerable<Vector2> pts) => pts.Select(p => new[] { p.X, p.Y }).ToList();

        /// <summary> Hex SHA-256 over the grid layout (tile counts, origin, height range, per tile its length) and every height cell of every tile. </summary>
        public static string TerrainContentId(DgmTileStore s)
        {
            using var h = IncrementalHash.CreateHash(HashAlgorithmName.SHA256);
            h.AppendData(Encoding.UTF8.GetBytes(string.Create(CultureInfo.InvariantCulture, $"g3-terrain-v2|{s.TilesX}x{s.TilesY}|{s.OriginEasting:R}|{s.OriginNorthing:R}|{s.ZMin:R}|{s.ZMax:R}|{s.Tiles?.Length ?? 0}")));
            if (s.Tiles != null) {
                foreach (var t in s.Tiles) {
                    h.AppendData(BitConverter.GetBytes(t?.Length ?? -1));
                    if (t != null) h.AppendData(MemoryMarshal.AsBytes(t.AsSpan()));
                }
            }
            return Convert.ToHexString(h.GetHashAndReset()).ToLowerInvariant();
        }

        public static PlanTerrainRef TerrainRefOf(DgmTileStore s)
        {
            if (s == null) return new PlanTerrainRef();
            return new PlanTerrainRef { Id = TerrainContentId(s), Summary = s.Summary ?? "", TilesX = s.TilesX, TilesY = s.TilesY };
        }
    }

    /// <summary> Plans live in one user folder (default: the local application data folder); a name is a file name without a path </summary>
    public sealed class MinePlanStore
    {
        public string Folder { get; }
        public MinePlanStore(string folder = null)
        {
            Folder = folder ?? Path.Combine(Environment.GetFolderPath(Environment.SpecialFolder.LocalApplicationData), "LigniteDesktop", "plans");
        }

        public static bool IsValidName(string name) =>
            !string.IsNullOrEmpty(name) && name.Length <= 64 && name.All(c => (c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') || (c >= '0' && c <= '9') || c == '_' || c == '-' || c == '.') && !name.StartsWith(".");

        string PathOf(string name)
        {
            if (!IsValidName(name)) throw new InvalidDataException("plan names may only contain letters, digits, '_', '-' and '.' (max 64)");
            return Path.Combine(Folder, name + ".plan.json");
        }

        public void Save(MinePlan plan)
        {
            Directory.CreateDirectory(Folder);
            string path = PathOf(plan.Name), tmp = path + ".tmp";
            File.WriteAllText(tmp, plan.ToJson(), new UTF8Encoding(false));
            if (File.Exists(path)) File.Delete(path);
            File.Move(tmp, path);
        }

        public MinePlan Load(string name)
        {
            string path = PathOf(name);
            if (!File.Exists(path)) throw new FileNotFoundException("no plan named " + name);
            var p = MinePlan.FromJson(File.ReadAllText(path));
            p.Name = name;
            return p;
        }

        public List<string> List() =>
            !Directory.Exists(Folder) ? new List<string>()
            : Directory.GetFiles(Folder, "*.plan.json").Select(f => Path.GetFileName(f)).Select(f => f.Substring(0, f.Length - ".plan.json".Length)).Where(IsValidName).OrderBy(n => n, StringComparer.Ordinal).ToList();
    }

    public sealed class PlanMetrics
    {
        public double SimulatedHours { get; set; }
        public double ExcavatedBankM3 { get; set; }
        public double CoalDeliveredBankM3 { get; set; }
        public double OverburdenDeliveredBankM3 { get; set; }
        public double SpreaderDumpedBankM3 { get; set; }
        public double StrippingRatio { get; set; }
        /// <summary> total loose volume dug per hour of simulated time over the nominal capacity of all excavators (0..1) </summary>
        public double ExcavatorUtilization { get; set; }
        public double BeltQueuedBankM3AtEnd { get; set; }
        public double PeakBeltQueuedBankM3 { get; set; }
        public double[] RemovedByClassBankM3 { get; set; }
        /// <summary> hash of the final terrain: two runs of the same plan on the same terrain give the same fingerprint </summary>
        public string TerrainFingerprint { get; set; } = "";
        public string Message { get; set; } = "";
        /// <summary> with a time model: effective time over wall time of all excavators over the run (availability x run-up x performance x demand) </summary>
        public double FleetOee { get; set; }
        /// <summary> with a production plan: required over capability of the plan's year, and whether the fleet can meet it (null/0 without a plan) </summary>
        public double ProductionUtilisation { get; set; }
        public bool ProductionFeasible { get; set; }
        /// <summary> water management result when the plan has a water section </summary>
        public WaterMetrics Water { get; set; }
        /// <summary> the permit line as segments (x0, y0, x1, y1), for the overlay; not part of the metrics JSON </summary>
        [JsonIgnore] public List<float[]> WaterContour { get; set; }
    }

    /// <summary> Runs a plan headless on a copy of the terrain with a fixed step: no wall clock, no random numbers, so a plan always gives the same metrics </summary>
    public static class PlanEvaluator
    {
        public static PlanMetrics Evaluate(DgmTileStore terrain, MinePlan plan)
        {
            if (terrain == null || terrain.Tiles == null) throw new InvalidOperationException("terrain not loaded");
            var store = terrain.Clone();
            return EvaluateInPlace(store, plan);
        }

        /// <summary> as <see cref="Evaluate"/> but on <paramref name="store"/> itself, which is changed (for tests and for callers that made their own copy) </summary>
        public static PlanMetrics EvaluateInPlace(DgmTileStore store, MinePlan plan)
        {
            var net = new ConveyorNetwork();
            DgmTileStore original = plan.Water != null ? store.Clone() : null;   // copy-on-write: the terrain before the run, for the pit of the water balance
            // the tiles this run wrote: shared at the start and written since (a store that was never cloned counts all). Not IsTileShared at the end: the background
            // route planner clones the store during a run, which marks every tile shared again and would drop the earlier writes from the fingerprint.
            var sharedAtStart = new bool[store.Tiles.Length]; var genAtStart = new long[store.Tiles.Length];
            for (int i = 0; i < sharedAtStart.Length; ++i) { sharedAtStart[i] = store.IsTileShared(i); genAtStart[i] = store.TileWriteGen(i); }
            var coord = new AutoMineCoordinator();
            var opts = plan.Options.ToMiningOptions();
            ProductionPlan.FitResult production = null;
            if (plan.TimeModel != null) {
                var tmo = plan.TimeModel.Clone();
                if (plan.Production != null) {
                    // the fleet's nameplate in bank m3 a day: the spec's loose rate over the swell, per machine
                    double perDay = opts.Spec.CapacityLooseM3PerHour / SpreaderAgent.SwellFactor * 24.0;
                    production = plan.Production.Fit(tmo, Enumerable.Repeat(perDay, plan.Mode == "path" ? 1 : plan.Excavators).ToList());
                    tmo.DemandFactor = Math.Max(0.01, production.DemandFactor);
                }
                coord.TimeModel = new MineTimeModel(tmo);
            }
            var ez = plan.ExcavationZone.Count >= 3 ? MinePlan.ToVectors(plan.ExcavationZone) : null;
            var dz = plan.DumpZone.Count >= 3 ? MinePlan.ToVectors(plan.DumpZone) : null;
            string msg;
            if (plan.Mode == "path") {
                // one excavator that follows the marked line (the cut sequence of MiningPlan), the spreaders as in auto mode
                var marks = MinePlan.ToVectors(plan.PathMarks);
                var passes = MiningPlan.Build(marks, opts);
                var stations = passes.SelectMany(q => q.Stations).ToList();
                if (stations.Count == 0) return new PlanMetrics { Message = "path plan needs at least two marks that give a cut" };
                var opt = new OptimizationResult();
                opt.SelectedBenches.Add(new BenchCandidatePlan { BenchLine = marks, Stations = stations, Options = opts });
                msg = coord.StartOptimized(store, net, opt, plan.Spreaders, dz);
            } else {
                msg = coord.BuildAndStart(store, net, plan.Excavators, plan.Spreaders, opts, ez, dz);
            }
            var m = new PlanMetrics { Message = msg ?? "" };
            if (!coord.IsActive) return m;
            float dt = plan.Simulation.StepS;
            double peakQueue = 0;
            for (int i = 0; i < plan.Simulation.Steps; ++i) {
                coord.Step(dt, 0f, store, net, out _);
                double q = 0;
                foreach (var seg in net.Segments) foreach (var p in seg.Queue) q += p.BankVolumeM3;
                if (q > peakQueue) peakQueue = q;
            }
            double seconds = dt * (double)plan.Simulation.Steps;
            double bank = coord.Excavators.Sum(e => e.ExcavatedBankM3);
            double cap = coord.Excavators.Sum(e => e.Spec.CapacityLooseM3PerHour);
            m.SimulatedHours = seconds / 3600.0;
            m.ExcavatedBankM3 = bank;
            m.CoalDeliveredBankM3 = net.CoalDeliveredBankM3;
            m.OverburdenDeliveredBankM3 = net.OverburdenDeliveredBankM3;
            m.SpreaderDumpedBankM3 = coord.Spreaders.Sum(s => s.agent.DumpedBankM3);
            m.StrippingRatio = net.CoalDeliveredBankM3 > 1.0 ? net.OverburdenDeliveredBankM3 / net.CoalDeliveredBankM3 : 0.0;
            if (plan.TimeModel != null) {
                double wall = coord.Excavators.Sum(e => e.TimeUse.WallSeconds);
                m.FleetOee = wall > 0 ? coord.Excavators.Sum(e => e.TimeUse.EffectiveSeconds) / wall : 0.0;
            }
            if (production != null) { m.ProductionUtilisation = production.Utilisation; m.ProductionFeasible = production.Feasible; }
            m.ExcavatorUtilization = cap > 0 && seconds > 0 ? bank * SpreaderAgent.SwellFactor / (seconds / 3600.0) / cap : 0.0;
            m.PeakBeltQueuedBankM3 = peakQueue;
            foreach (var seg in net.Segments) foreach (var p in seg.Queue) m.BeltQueuedBankM3AtEnd += p.BankVolumeM3;
            m.RemovedByClassBankM3 = (double[])store.RemovedByClass.Clone();
            m.TerrainFingerprint = Fingerprint(store, sharedAtStart, genAtStart);
            if (plan.Water != null) { m.Water = MineWater.Evaluate(original, store, plan.Water, out var contour); m.WaterContour = contour; }
            return m;
        }

        static string Fingerprint(DgmTileStore s, bool[] sharedAtStart, long[] genAtStart)
        {
            using var sha = SHA256.Create();
            // only the tiles this store wrote to (all of them for a store that was not cloned), with their index
            for (int i = 0; i < s.Tiles.Length; ++i) {
                if (sharedAtStart[i] && s.TileWriteGen(i) == genAtStart[i]) continue;
                var t = s.Tiles[i];
                var bytes = new byte[t.Length * 2 + 4];
                BitConverter.GetBytes(i).CopyTo(bytes, 0);
                Buffer.BlockCopy(t, 0, bytes, 4, t.Length * 2);
                sha.TransformBlock(bytes, 0, bytes.Length, null, 0);
            }
            sha.TransformFinalBlock(new byte[0], 0, 0);
            return BitConverter.ToString(sha.Hash).Replace("-", "").Substring(0, 16).ToLowerInvariant();
        }
    }

    public sealed class MineLifecycleOptions
    {
        public int Periods { get; set; } = 10;
        public int PeriodDays { get; set; } = 180;
        public double SkeletalStorageCoeff { get; set; } = 1.5e-3;
        public int LakeRecoveryYears { get; set; } = 80;
        public double LakeRainMmPerYear { get; set; } = 720.0;
        public double LakeEvapMmPerYear { get; set; } = 650.0;
        /// <summary> additional constant inflow (m3 per year) beside the Rhine-type transfer, which is scaled to the lake volume (docs/internal/design/MINE_PIT_LAKE.md) </summary>
        public double RiverFeedM3PerYear { get; set; } = 0.0;
        /// <summary> permeability of the shore dump in m/s (ASSUMED: sand and gravel) </summary>
        public double DumpPermeabilityMps { get; set; } = 1e-5;
    }

    public sealed class SequencingPeriod
    {
        public int PeriodIndex { get; set; }
        public double StartDay { get; set; }
        public double EndDay { get; set; }
        public double OverburdenM3 { get; set; }
        public double CoalM3 { get; set; }
        public double CoalTonnes { get; set; }
        public double StrippingRatio { get; set; }
        public double CumulativeCoalTonnes { get; set; }
        public double PeakSubsidenceM { get; set; }
    }

    public sealed class LakeRecoveryStep
    {
        public int Year { get; set; }
        public double LakeLevelZ { get; set; }
        public double LakeVolumeM3 { get; set; }
        public double LakeAreaKm2 { get; set; }
        public double GroundwaterInflowM3PerYear { get; set; }
        public double NetSurfaceFluxM3PerYear { get; set; }
        public double WedgeLevelZ { get; set; }
        public double WedgeVolumePlacedM3 { get; set; }
    }

    public sealed class MineLifecycleReport
    {
        public List<SequencingPeriod> Periods { get; } = new List<SequencingPeriod>();
        public List<LakeRecoveryStep> LakeSteps { get; } = new List<LakeRecoveryStep>();
        public double TotalOverburdenM3 { get; set; }
        public double TotalCoalM3 { get; set; }
        public double TotalCoalTonnes { get; set; }
        public double OverallStrippingRatio { get; set; }
        public double PeakSubsidenceM { get; set; }
        public double MeanSubsidenceM { get; set; }
        public double EquilibriumLakeZ { get; set; }
        public double PitFloorZ { get; set; }
        public double PitRimZ { get; set; }
        public double FinalLakeVolumeM3 { get; set; }
        public int YearsTo95PctFill { get; set; }
        public PitLakeReport Lake { get; set; }
        public bool Certified => false;
        public bool NonCertified => true;
        public bool Synthetic => true;
        public string Disclaimer { get; set; } = "NON-CERTIFIED / synthetic demo estimate only (lake level and subsidence are not for geotechnical, hydrological, or permitting design).";
        public string SubsidenceDisclaimer { get; set; } = "Toy linear drawdown subsidence model (S_sk * drawdown) without a geotechnical or regional compaction reference.";
        public string Note { get; set; } = "";
    }

    public static class MineLifecycleEvaluator
    {
        public static MineLifecycleReport Evaluate(
            DgmTileStore store, PlanWater water, DarcyResult darcyOrNull, MineLifecycleOptions opts = null)
        {
            var rep = new MineLifecycleReport();
            if (store == null || store.Tiles == null) {
                rep.Note = "No terrain loaded.";
                return rep;
            }
            opts ??= new MineLifecycleOptions();
            water ??= new PlanWater();

            int nPeriods = Math.Clamp(opts.Periods, 1, 60);
            int periodDays = Math.Clamp(opts.PeriodDays, 1, 3650);
            double coalDensity = DgmTileStore.ClassDensity[3];

            // Sample subsurface columns & pit hypsometry over a deterministic 28x28 grid
            const int gn = 28;
            double w = store.WidthMetres, h = store.HeightMetres;
            double cellArea = (w / gn) * (h / gn);

            // Detect the closed main pit basin & its natural spill saddle (so Sophienhoehe or outer plains never inflate the lake above the rim)
            var basinGrid = ComputePitBasin(store, 96);
            double naturalRimZ = basinGrid.SpillZ > basinGrid.FloorZ + 5.0
                ? Math.Min(store.ZRef, basinGrid.SpillZ)
                : store.ZRef;
            double zTargetLake = Math.Min(naturalRimZ - water.WaterTableDepthM, naturalRimZ - 2.0);
            double pitThresholdZ = naturalRimZ - water.PitMinDepthM;

            var obPerSlice = new double[nPeriods];
            var coalPerSlice = new double[nPeriods];
            var pitElevs = new List<double>();
            double ddSum = 0.0, maxDd = 0.0;

            double SampleDrawdown(double x, double y, double totalDays)
            {
                if (darcyOrNull?.Mesh != null && darcyOrNull.DrawdownM != null && darcyOrNull.Mesh.Vertices.Count > 0) {
                    double wSum = 0.0, dSum = 0.0;
                    for (int vi = 0; vi < darcyOrNull.Mesh.Vertices.Count; ++vi) {
                        var v = darcyOrNull.Mesh.Vertices[vi];
                        double dx = v.x - x, dy = v.y - y, d2 = dx * dx + dy * dy + 25.0;
                        double wt = 1.0 / d2;
                        wSum += wt;
                        dSum += wt * Math.Max(0.0, darcyOrNull.DrawdownM[vi]);
                    }
                    return wSum > 0.0 ? dSum / wSum : 0.0;
                }
                return MineWater.Drawdown(water, x, y, totalDays);
            }

            double totalDays = nPeriods * (double)periodDays;
            for (int j = 0; j < gn; ++j) {
                double y = (j + 0.5) * (h / gn);
                for (int i = 0; i < gn; ++i) {
                    double x = (i + 0.5) * (w / gn);
                    double zSurf = store.SampleHeight(x, y);
                    double zSeamBase = store.SeamZ(x, y).baseZ;
                    double dd = SampleDrawdown(x, y, totalDays);
                    ddSum += dd;
                    if (dd > maxDd) maxDd = dd;

                    if (zSurf <= pitThresholdZ && basinGrid.IsInsideClosedBasin(x, y, naturalRimZ)) pitElevs.Add(zSurf);

                    // Top-down vertical extraction bench allocation from zSurf down to seam base across nPeriods
                    if (zSurf > zSeamBase + 0.5) {
                        double dzTotal = zSurf - zSeamBase;
                        double dzStep = dzTotal / nPeriods;
                        for (int p = 0; p < nPeriods; ++p) {
                            double zTop = zSurf - p * dzStep;
                            double zBot = zTop - dzStep;
                            double coalH = store.CoalThicknessBetween(x, y, zTop, zBot);
                            double obH = Math.Max(0.0, dzStep - coalH);
                            obPerSlice[p] += obH * cellArea;
                            coalPerSlice[p] += coalH * cellArea;
                        }
                    }
                }
            }

            double ssk = Math.Max(0.0, opts.SkeletalStorageCoeff);
            rep.MeanSubsidenceM = ssk * (ddSum / (gn * gn));
            rep.PeakSubsidenceM = ssk * maxDd;

            double cumCoalT = 0.0, totOb = 0.0, totCoal = 0.0;
            for (int p = 0; p < nPeriods; ++p) {
                double coalT = coalPerSlice[p] * coalDensity;
                cumCoalT += coalT;
                totOb += obPerSlice[p];
                totCoal += coalPerSlice[p];
                rep.Periods.Add(new SequencingPeriod {
                    PeriodIndex = p + 1,
                    StartDay = p * periodDays,
                    EndDay = (p + 1) * periodDays,
                    OverburdenM3 = obPerSlice[p],
                    CoalM3 = coalPerSlice[p],
                    CoalTonnes = coalT,
                    StrippingRatio = coalPerSlice[p] > 1.0 ? obPerSlice[p] / coalPerSlice[p] : 0.0,
                    CumulativeCoalTonnes = cumCoalT,
                    PeakSubsidenceM = rep.PeakSubsidenceM * ((p + 1.0) / nPeriods)
                });
            }
            rep.TotalOverburdenM3 = totOb;
            rep.TotalCoalM3 = totCoal;
            rep.TotalCoalTonnes = totCoal * coalDensity;
            rep.OverallStrippingRatio = totCoal > 1.0 ? totOb / totCoal : 0.0;

            // Post-mining pit lake recovery on exact pit cell elevation curve
            if (pitElevs.Count == 0) {
                rep.PitFloorZ = store.ZRef;
                rep.PitRimZ = store.ZRef;
                rep.EquilibriumLakeZ = store.ZRef;
                rep.Note = "No open-pit depression below PitMinDepthM; pit lake stage skipped.";
                return rep;
            }
            pitElevs.Sort();
            double floorZ = pitElevs[0];
            rep.PitFloorZ = floorZ;
            int years = Math.Clamp(opts.LakeRecoveryYears, 1, 200);
            // designed shore, dump of the shore wedge, transfer-fed filling and slope stability along the rising level (PitLake.cs, docs/internal/design/MINE_PIT_LAKE.md)
            var basin = new PitLakeBasin(pitElevs, cellArea, naturalRimZ, zTargetLake, new ShoreDesign());
            rep.PitRimZ = basin.RimZ;
            var lakeOpts = new PitLakeOptions {
                Years = years, RainMmPerYear = opts.LakeRainMmPerYear, EvapMmPerYear = opts.LakeEvapMmPerYear,
                CatchmentM2 = pitElevs.Count * cellArea, ExtraInflowM3PerYear = Math.Max(0.0, opts.RiverFeedM3PerYear),
                DumpPermeabilityMps = Math.Max(1e-9, opts.DumpPermeabilityMps),
                // the shore is built from the overburden of the schedule: its mean rate (bank m3 per year) limits the dump when it is below the spreader capacity
                DumpSupplyM3PerYear = totOb > 0.0 ? totOb / Math.Max(1e-9, nPeriods * periodDays / 365.25) : double.NaN
            };
            var lake = PitLakeSimulator.Run(basin, lakeOpts);
            rep.Lake = lake;
            double vFinal = basin.FinalVolumeM3; int year95 = years; bool hit95 = false;
            foreach (var y in lake.Years) {
                if (!hit95 && vFinal > 0.0 && y.VolumeM3 >= 0.95 * vFinal) { year95 = y.Year; hit95 = true; }
                rep.LakeSteps.Add(new LakeRecoveryStep {
                    Year = y.Year, LakeLevelZ = y.LevelZ, LakeVolumeM3 = y.VolumeM3, LakeAreaKm2 = y.AreaM2 / 1e6,
                    GroundwaterInflowM3PerYear = y.GroundwaterNetM3, NetSurfaceFluxM3PerYear = y.NetSurfaceM3 + y.TransferInM3 + y.WellInM3 + y.ExtraInM3,
                    WedgeLevelZ = y.WedgeLevelZ, WedgeVolumePlacedM3 = y.WedgeVolumePlacedM3
                });
            }
            rep.EquilibriumLakeZ = lake.Years.Count > 0 ? lake.Years[lake.Years.Count - 1].LevelZ : floorZ;
            rep.FinalLakeVolumeM3 = lake.Years.Count > 0 ? lake.Years[lake.Years.Count - 1].VolumeM3 : 0.0;
            rep.YearsTo95PctFill = hit95 ? year95 : years;
            rep.Note = $"Conserved {nPeriods} extraction slices + {years}-yr lake refill curve.";
            return rep;
        }

        sealed class PitBasinGrid
        {
            public int N;
            public double W, H;
            public double[] Z;
            public double[] ContainZ;   // minimum water level to reach each cell from the main pit floor without crossing the rim
            public double FloorZ, SpillZ;
            public int SeedI, SeedJ;

            public bool IsInsideClosedBasin(double x, double y, double maxLevelZ)
            {
                int i = Math.Clamp((int)Math.Round(x / W * N), 0, N);
                int j = Math.Clamp((int)Math.Round(y / H * N), 0, N);
                return ContainZ[j * (N + 1) + i] < Math.Min(SpillZ - 0.15, maxLevelZ);
            }
        }

        static PitBasinGrid ComputePitBasin(DgmTileStore store, int gridN)
        {
            int n = Math.Clamp(gridN, 8, 256);
            int stride = n + 1;
            double w = store.WidthMetres, h = store.HeightMetres;
            var z = new double[stride * stride];
            var contain = new double[stride * stride];
            Array.Fill(contain, double.PositiveInfinity);

            // Sample terrain heights and pick the deepest cell inside the central 70% (main Hambach pit, not outer pits like Inden)
            int iMin = Math.Max(1, (int)Math.Round(n * 0.15)), iMax = Math.Min(n - 1, (int)Math.Round(n * 0.85));
            int jMin = Math.Max(1, (int)Math.Round(n * 0.15)), jMax = Math.Min(n - 1, (int)Math.Round(n * 0.85));
            int seedI = n / 2, seedJ = n / 2;
            double floorZ = double.PositiveInfinity;
            for (int j = 0; j <= n; ++j) {
                double y = h * j / n;
                for (int i = 0; i <= n; ++i) {
                    double x = w * i / n;
                    double zs = store.SampleHeight(x, y);
                    z[j * stride + i] = zs;
                    if (i >= iMin && i <= iMax && j >= jMin && j <= jMax && zs < floorZ) {
                        floorZ = zs; seedI = i; seedJ = j;
                    }
                }
            }

            // Priority-flood outward from the pit floor: first boundary touch gives exact natural spill saddle SpillZ
            var visited = new bool[stride * stride];
            var pq = new PriorityQueue<int, double>();
            int seedIdx = seedJ * stride + seedI;
            visited[seedIdx] = true;
            pq.Enqueue(seedIdx, z[seedIdx]);

            double waterMark = z[seedIdx];
            double spillZ = store.ZRef;
            bool foundSpill = false;
            int[] di = { -1, 1, 0, 0 };
            int[] dj = { 0, 0, -1, 1 };

            while (pq.Count > 0) {
                int cur = pq.Dequeue();
                int ci = cur % stride, cj = cur / stride;
                if (z[cur] > waterMark) waterMark = z[cur];
                contain[cur] = waterMark;
                if (!foundSpill && (ci == 0 || ci == n || cj == 0 || cj == n)) {
                    spillZ = waterMark;
                    foundSpill = true;
                    break;
                }
                for (int d = 0; d < 4; ++d) {
                    int ni = ci + di[d], nj = cj + dj[d];
                    if (ni < 0 || ni > n || nj < 0 || nj > n) continue;
                    int nk = nj * stride + ni;
                    if (visited[nk]) continue;
                    visited[nk] = true;
                    pq.Enqueue(nk, z[nk]);
                }
            }

            return new PitBasinGrid { N = n, W = w, H = h, Z = z, ContainZ = contain, FloorZ = floorZ, SpillZ = spillZ, SeedI = seedI, SeedJ = seedJ };
        }

        /// <summary>
        /// Builds a translucent 3D post-mining pit lake surface mesh covering only the connected closed main pit basin below <paramref name="lakeLevelZ"/>
        /// (never spilling over the lowest rim saddle into surrounding countryside or neighbouring pits).
        /// </summary>
        public static SubsurfaceMesh BuildPitLakeSurface(DgmTileStore store, double lakeLevelZ, int gridN = 160)
        {
            var mesh = new SubsurfaceMesh();
            if (store == null || store.Tiles == null) return mesh;
            int n = Math.Clamp(gridN, 8, 256);
            var basin = ComputePitBasin(store, n);
            int stride = n + 1;
            double maxAllowedZ = Math.Min(lakeLevelZ, basin.SpillZ - 0.15);
            if (maxAllowedZ <= basin.FloorZ + 0.05) return mesh;

            var pos = new Vector3[stride * stride];
            var col = new Vector3[pos.Length];
            var sub = new bool[pos.Length];

            for (int j = 0; j <= n; ++j) {
                double y = basin.H * j / n;
                for (int i = 0; i <= n; ++i) {
                    double x = basin.W * i / n;
                    int k = j * stride + i;
                    double zSurf = basin.Z[k];
                    double depth = Math.Max(0.0, lakeLevelZ - zSurf);
                    // Strictly connected to main pit floor AND below the basin's natural spill saddle
                    sub[k] = zSurf < lakeLevelZ - 0.1 && basin.ContainZ[k] < maxAllowedZ;
                    pos[k] = new Vector3((float)x, (float)y, (float)lakeLevelZ);
                    float dFrac = (float)Math.Clamp(depth / 140.0, 0.0, 1.0);
                    col[k] = Vector3.Lerp(new Vector3(0.14f, 0.72f, 0.84f), new Vector3(0.06f, 0.25f, 0.62f), dFrac);
                }
            }

            var idx = new List<uint>();
            for (int j = 0; j < n; ++j)
                for (int i = 0; i < n; ++i) {
                    uint a = (uint)(j * stride + i), b = a + 1, c = a + (uint)stride, d = c + 1;
                    // Emit any triangle touching at least 1 submerged basin vertex so the flat water plane extends
                    // slightly beneath the rising pit bank and the DX11 Z-buffer clips cleanly to the exact 1 m DGM1 shoreline.
                    if (sub[a] || sub[b] || sub[d]) { idx.Add(a); idx.Add(b); idx.Add(d); }
                    if (sub[a] || sub[d] || sub[c]) { idx.Add(a); idx.Add(d); idx.Add(c); }
                }

            if (idx.Count == 0) return mesh;
            mesh.Positions = pos;
            mesh.Colors = col;
            mesh.Indices = idx.ToArray();
            return mesh;
        }

        /// <summary>
        /// Builds the 3D engineered shore backfill (Verkippung / dump wedge) surface inside the closed main pit basin
        /// according to <see cref="ShoreDesign"/> (1:3 above water, 100 m 1:25 wave-zone shelf, 1:5 below water),
        /// clipped to the current year's bottom-up placement height <paramref name="wedgeLevelZ"/>.
        /// </summary>
        public static SubsurfaceMesh BuildPitLakeBackfillSurface(
            DgmTileStore store, double rimZ, double finalLakeZ, double wedgeLevelZ, double lakeLevelZ, ShoreDesign shore = null, int gridN = 160)
        {
            var mesh = new SubsurfaceMesh();
            if (store == null || store.Tiles == null) return mesh;
            shore ??= new ShoreDesign();
            int n = Math.Clamp(gridN, 8, 256);
            var basin = ComputePitBasin(store, n);
            int stride = n + 1;
            double effRimZ = Math.Min(rimZ, basin.SpillZ);
            if (wedgeLevelZ <= basin.FloorZ + 0.5 || effRimZ <= basin.FloorZ + 2.0) return mesh;

            // Mark cells inside the closed pit basin below effRimZ
            var inBasin = new bool[stride * stride];
            for (int k = 0; k < inBasin.Length; ++k)
                inBasin[k] = basin.ContainZ[k] < basin.SpillZ - 0.15 && basin.Z[k] < effRimZ - 0.5;

            // Multi-source 8-connected Dijkstra distance (metres) inward from the pit rim boundary
            double dxCell = basin.W / n, dyCell = basin.H / n;
            double diagCell = Math.Sqrt(dxCell * dxCell + dyCell * dyCell);
            var dist = new double[stride * stride];
            Array.Fill(dist, double.PositiveInfinity);
            var pq = new PriorityQueue<int, double>();
            for (int j = 0; j <= n; ++j)
                for (int i = 0; i <= n; ++i) {
                    int k = j * stride + i;
                    if (!inBasin[k]) {
                        dist[k] = 0.0;
                        // Seed only rim cells directly bordering the basin
                        bool nearBasin = (i > 0 && inBasin[k - 1]) || (i < n && inBasin[k + 1])
                                      || (j > 0 && inBasin[k - stride]) || (j < n && inBasin[k + stride]);
                        if (nearBasin) pq.Enqueue(k, 0.0);
                    }
                }

            int[] ndi = { -1, 1, 0, 0, -1, 1, -1, 1 };
            int[] ndj = { 0, 0, -1, 1, -1, -1, 1, 1 };
            double[] stepLen = { dxCell, dxCell, dyCell, dyCell, diagCell, diagCell, diagCell, diagCell };
            while (pq.Count > 0) {
                pq.TryDequeue(out int cur, out double cd);
                if (cd > dist[cur] + 1e-6) continue;
                int ci = cur % stride, cj = cur / stride;
                for (int d = 0; d < 8; ++d) {
                    int ni = ci + ndi[d], nj = cj + ndj[d];
                    if (ni < 0 || ni > n || nj < 0 || nj > n) continue;
                    int nk = nj * stride + ni;
                    if (!inBasin[nk]) continue;
                    double nd = cd + stepLen[d];
                    if (nd < dist[nk]) { dist[nk] = nd; pq.Enqueue(nk, nd); }
                }
            }

            // Evaluate exact inverse of ShoreDesign profile z(dFromRim)
            double wh = shore.WaveHalfHeightM;
            double zWaveHi = Math.Min(effRimZ, finalLakeZ + wh);
            double zWaveLo = Math.Max(basin.FloorZ, finalLakeZ - wh);
            double dAbove = Math.Max(0.0, effRimZ - zWaveHi) * shore.AboveWaterRun;
            double dWave = Math.Max(0.0, zWaveHi - zWaveLo) * shore.WaveZoneRun;

            double DesignZ(double d)
            {
                if (d <= dAbove) return effRimZ - d / Math.Max(1e-6, shore.AboveWaterRun);
                if (d <= dAbove + dWave) return zWaveHi - (d - dAbove) / Math.Max(1e-6, shore.WaveZoneRun);
                return zWaveLo - (d - dAbove - dWave) / Math.Max(1e-6, shore.GeneralRun);
            }

            var pos = new Vector3[stride * stride];
            var col = new Vector3[pos.Length];
            var hasFill = new bool[pos.Length];
            for (int j = 0; j <= n; ++j) {
                double y = basin.H * j / n;
                for (int i = 0; i <= n; ++i) {
                    double x = basin.W * i / n;
                    int k = j * stride + i;
                    double zSurf = basin.Z[k];
                    double zDes = inBasin[k] && double.IsFinite(dist[k]) ? DesignZ(dist[k]) : zSurf;
                    double zPlaced = Math.Min(zDes, wedgeLevelZ);
                    bool filled = inBasin[k] && zPlaced > zSurf + 0.6;
                    hasFill[k] = filled;
                    double zDraw = filled ? zPlaced + 0.25 : zSurf;
                    pos[k] = new Vector3((float)x, (float)y, (float)zDraw);

                    // Colour: sandy beach shelf in 1:25 wave zone, warm ochre overburden above water, darker wet sand below water
                    if (zPlaced < lakeLevelZ - 0.2)
                        col[k] = new Vector3(0.46f, 0.40f, 0.28f);   // submerged shore wedge
                    else if (Math.Abs(zPlaced - finalLakeZ) <= wh + 0.6)
                        col[k] = new Vector3(0.90f, 0.80f, 0.56f);   // engineered 1:25 wave-zone beach terrace
                    else
                        col[k] = new Vector3(0.76f, 0.62f, 0.42f);   // dumped overburden slope (Verkippung)
                }
            }

            var idx = new List<uint>();
            for (int j = 0; j < n; ++j)
                for (int i = 0; i < n; ++i) {
                    uint a = (uint)(j * stride + i), b = a + 1, c = a + (uint)stride, d = c + 1;
                    if (hasFill[a] || hasFill[b] || hasFill[d]) { idx.Add(a); idx.Add(b); idx.Add(d); }
                    if (hasFill[a] || hasFill[d] || hasFill[c]) { idx.Add(a); idx.Add(d); idx.Add(c); }
                }

            if (idx.Count == 0) return mesh;
            mesh.Positions = pos;
            mesh.Colors = col;
            mesh.Indices = idx.ToArray();
            return mesh;
        }

        /// <summary>
        /// Builds a translucent surface heatmap draped at terrain + 2 m showing consolidation subsidence from groundwater drawdown.
        /// Returns an empty mesh when maximum predicted settlement is negligible.
        /// </summary>
        public static SubsurfaceMesh BuildSubsidenceSurface(
            DgmTileStore store, PlanWater water, DarcyResult darcyOrNull, double skeletalStorageCoeff = 1.5e-3, int gridN = 48)
        {
            var mesh = new SubsurfaceMesh();
            if (store == null || store.Tiles == null) return mesh;
            water ??= new PlanWater();
            int n = Math.Clamp(gridN, 8, 96);
            double w = store.WidthMetres, h = store.HeightMetres;
            double ssk = Math.Max(0.0, skeletalStorageCoeff);
            if (ssk <= 0.0) return mesh;

            var pos = new Vector3[(n + 1) * (n + 1)];
            var set = new double[pos.Length];
            double maxS = 0.0;

            double SampleDd(double x, double y)
            {
                if (darcyOrNull?.Mesh != null && darcyOrNull.DrawdownM != null && darcyOrNull.Mesh.Vertices.Count > 0) {
                    double wSum = 0.0, dSum = 0.0;
                    for (int vi = 0; vi < darcyOrNull.Mesh.Vertices.Count; ++vi) {
                        var v = darcyOrNull.Mesh.Vertices[vi];
                        double dx = v.x - x, dy = v.y - y, d2 = dx * dx + dy * dy + 25.0;
                        double wt = 1.0 / d2;
                        wSum += wt;
                        dSum += wt * Math.Max(0.0, darcyOrNull.DrawdownM[vi]);
                    }
                    return wSum > 0.0 ? dSum / wSum : 0.0;
                }
                return MineWater.Drawdown(water, x, y, Math.Max(1.0, water.HorizonDays));
            }

            for (int j = 0; j <= n; ++j) {
                double y = h * j / n;
                for (int i = 0; i <= n; ++i) {
                    double x = w * i / n;
                    int k = j * (n + 1) + i;
                    double zSurf = store.SampleHeight(x, y);
                    double dd = SampleDd(x, y);
                    double s = ssk * Math.Max(0.0, dd);
                    pos[k] = new Vector3((float)x, (float)y, (float)(zSurf + 2.0));
                    set[k] = s;
                    if (s > maxS) maxS = s;
                }
            }

            if (maxS <= 1e-6) return mesh;
            var col = new Vector3[pos.Length];
            for (int k = 0; k < pos.Length; ++k) {
                float u = (float)Math.Clamp(set[k] / maxS, 0.0, 1.0);
                col[k] = u < 0.5f
                    ? Vector3.Lerp(new Vector3(0.15f, 0.75f, 0.70f), new Vector3(0.95f, 0.75f, 0.15f), u * 2f)
                    : Vector3.Lerp(new Vector3(0.95f, 0.75f, 0.15f), new Vector3(0.95f, 0.18f, 0.15f), (u - 0.5f) * 2f);
            }

            double thresh = maxS * 0.05;
            var idx = new List<uint>();
            for (int j = 0; j < n; ++j)
                for (int i = 0; i < n; ++i) {
                    uint a = (uint)(j * (n + 1) + i), b = a + 1, c = a + (uint)(n + 1), d = c + 1;
                    if (set[a] > thresh || set[b] > thresh || set[d] > thresh) { idx.Add(a); idx.Add(b); idx.Add(d); }
                    if (set[a] > thresh || set[d] > thresh || set[c] > thresh) { idx.Add(a); idx.Add(d); idx.Add(c); }
                }

            if (idx.Count == 0) return mesh;
            mesh.Positions = pos;
            mesh.Colors = col;
            mesh.Indices = idx.ToArray();
            return mesh;
        }

        /// <summary>
        /// Steps forward over <paramref name="periods"/> sequential bench deepening stages on a cloned terrain,
        /// filtering wells active by <c>StartDay</c>, solving compact 3D Darcy flow (<c>DomainGridN=6, TargetTets=220</c>),
        /// and evaluating coupled 3D Bishop/GEO-3 slope stability + elastic dewatering subsidence per period.
        /// NON-CERTIFIED engineering demo estimate only.
        /// </summary>
        public static CoupledScheduleReport EvaluateCoupledSchedule(
            DgmTileStore store, PlanWater water, int periods = 4, double periodDays = 90.0,
            DesignSituation situation = DesignSituation.Transient_BS_T)
        {
            var rep = new CoupledScheduleReport { Situation = situation };
            if (store == null || store.Tiles == null) {
                rep.Note = "No terrain loaded.";
                return rep;
            }
            int nPeriods = Math.Clamp(periods, 1, 12);
            double dtDays = Math.Clamp(periodDays, 1.0, 730.0);
            var baseWater = water ?? new PlanWater();
            var simStore = store.Clone();

            // Find lowest pit floor point on a 16x16 grid as the deepening target
            double w = simStore.WidthMetres, h = simStore.HeightMetres;
            double pitX = w * 0.5, pitY = h * 0.5, lowestZ = double.MaxValue;
            for (int j = 1; j < 15; ++j) {
                double y = h * j / 16.0;
                for (int i = 1; i < 15; ++i) {
                    double x = w * i / 16.0;
                    double z = simStore.SampleHeight(x, y);
                    if (z < lowestZ) { lowestZ = z; pitX = x; pitY = y; }
                }
            }
            double cutRadius = Math.Clamp(Math.Min(w, h) * 0.14, 60.0, 200.0);

            double minFs = double.MaxValue, maxUtil = 0.0, maxSub = 0.0;
            int critIdx = 1;
            const double cutPerStep = 12.0;

            for (int p = 0; p < nPeriods; ++p) {
                double endDay = (p + 1) * dtDays;
                if (p > 0) {
                    double curFloor = simStore.SampleHeight(pitX, pitY);
                    double targetFloor = Math.Max(simStore.ZMin + 5.0, curFloor - cutPerStep);
                    simStore.CarveSector(pitX, pitY, 0.0, Math.PI + 0.01, Math.PI + 0.01, 0.0, cutRadius, targetFloor, cutPerStep, 1.0, out _);
                }

                // Filter wells active on or before endDay, remapping assigned pump well indices cleanly
                var activeWater = new PlanWater {
                    KMps = baseWater.KMps,
                    Storativity = baseWater.Storativity,
                    ThicknessM = baseWater.ThicknessM,
                    WaterTableDepthM = baseWater.WaterTableDepthM,
                    PitMinDepthM = baseWater.PitMinDepthM,
                    RainMmPerYear = baseWater.RainMmPerYear,
                    PumpEfficiency = baseWater.PumpEfficiency,
                    SumpLossM = baseWater.SumpLossM,
                    WellLossM = baseWater.WellLossM,
                    EcoShare = baseWater.EcoShare,
                    ProcessShare = baseWater.ProcessShare,
                    PermitLineM = baseWater.PermitLineM,
                    ContourCellM = baseWater.ContourCellM,
                    HorizonDays = (int)Math.Clamp(Math.Round(endDay), 1, 3650)
                };
                var idxMap = new Dictionary<int, int>();
                for (int wi = 0; wi < baseWater.Wells.Count; ++wi) {
                    var well = baseWater.Wells[wi];
                    if (well.StartDay <= endDay) {
                        idxMap[wi] = activeWater.Wells.Count;
                        activeWater.Wells.Add(new WaterWell {
                            Name = well.Name, X = well.X, Y = well.Y, DepthM = well.DepthM,
                            ScreenTopM = well.ScreenTopM, ScreenBottomM = well.ScreenBottomM,
                            QM3PerH = well.QM3PerH, StartDay = well.StartDay
                        });
                    }
                }
                foreach (var pump in baseWater.Pumps) {
                    int mapped = pump.WellIndex == -1 ? -1 : (idxMap.TryGetValue(pump.WellIndex, out int nw) ? nw : -99);
                    if (mapped != -99) {
                        activeWater.Pumps.Add(new WaterPump {
                            Name = pump.Name, CapacityM3PerH = pump.CapacityM3PerH,
                            Enabled = pump.Enabled, WellIndex = mapped
                        });
                    }
                }

                var darcy = DarcyGroundwater.SolveDarcyForTerrain(simStore, activeWater, new DarcyOptions {
                    DomainGridN = 6,
                    TargetTets = 220
                });
                var slope = SlopeStability3D.EvaluateCriticalSlopeForTerrain(simStore, activeWater, darcy, situation);

                double subsidence = 1.5e-3 * Math.Max(0.0, darcy.MaxDrawdownM);
                double fs = slope.PumpedLem.BishopFs;
                double util = slope.PumpedLem.Geo3Utilization;
                if (fs < minFs) { minFs = fs; critIdx = p + 1; }
                if (util > maxUtil) maxUtil = util;
                if (subsidence > maxSub) maxSub = subsidence;

                rep.Periods.Add(new CoupledPeriodResult {
                    PeriodIndex = p + 1,
                    EndDay = endDay,
                    CutDepthM = p * cutPerStep,
                    ActiveWells = activeWater.Wells.Count,
                    TotalWellSinkM3PerDay = darcy.TotalWellSinkM3PerDay,
                    PitWaterLevelZ = darcy.PitWaterLevelZ,
                    MaxDrawdownM = darcy.MaxDrawdownM,
                    PumpedBishopFs = fs,
                    UnpumpedBishopFs = slope.UnpumpedLem.BishopFs,
                    Geo3Utilization = util,
                    PassesGeo3 = util <= 1.0,
                    MeanPorePressureKPa = slope.PumpedLem.MeanPorePressureKPa,
                    SubsidenceM = subsidence
                });
            }

            rep.MinPumpedBishopFs = minFs == double.MaxValue ? 0.0 : minFs;
            rep.MaxGeo3Utilization = maxUtil;
            rep.CriticalPeriodIndex = critIdx;
            rep.MaxSubsidenceM = maxSub;
            rep.Ok = rep.Periods.Count > 0;
            rep.Note = $"Coupled schedule: {rep.Periods.Count} periods, critical P{rep.CriticalPeriodIndex} Bishop Fs={rep.MinPumpedBishopFs:F2} (mu={rep.MaxGeo3Utilization:F2}). NON-CERTIFIED.";
            return rep;
        }
    }

    public sealed class CoupledPeriodResult
    {
        public int PeriodIndex { get; set; }
        public double EndDay { get; set; }
        public double CutDepthM { get; set; }
        public int ActiveWells { get; set; }
        public double TotalWellSinkM3PerDay { get; set; }
        public double PitWaterLevelZ { get; set; }
        public double MaxDrawdownM { get; set; }
        public double PumpedBishopFs { get; set; }
        public double UnpumpedBishopFs { get; set; }
        public double Geo3Utilization { get; set; }
        public bool PassesGeo3 { get; set; }
        public double MeanPorePressureKPa { get; set; }
        public double SubsidenceM { get; set; }
    }

    public sealed class CoupledScheduleReport
    {
        public bool Ok { get; set; }
        public bool Certified => false;
        public bool Synthetic => true;
        public string Disclaimer { get; set; } = "NON-CERTIFIED — coupled hydro-geomechanical demo schedule only";
        public DesignSituation Situation { get; set; } = DesignSituation.Transient_BS_T;
        public List<CoupledPeriodResult> Periods { get; } = new List<CoupledPeriodResult>();
        public double MinPumpedBishopFs { get; set; }
        public double MaxGeo3Utilization { get; set; }
        public int CriticalPeriodIndex { get; set; }
        public double MaxSubsidenceM { get; set; }
        public string Note { get; set; } = "";
    }

    public sealed class PlanKpiSnapshot
    {
        public string Name { get; set; } = "";
        public string Mode { get; set; } = "";
        public double ExcavatedBankM3 { get; set; }
        public double CoalDeliveredBankM3 { get; set; }
        public double OverburdenDeliveredBankM3 { get; set; }
        public double StrippingRatio { get; set; }
        public double SpreaderDumpedBankM3 { get; set; }
        public double ExcavatorUtilization { get; set; }
        public double WaterPumpedM3 { get; set; }
        public double WaterEnergyKWh { get; set; }
        public double PitWaterLevelZ { get; set; }
        public double PumpedBishopFs { get; set; }
        public double Geo3Utilization { get; set; }
        public bool Certified => false;
    }

    public sealed class PlanKpiDelta
    {
        public double ExcavatedBankM3 { get; set; }
        public double CoalDeliveredBankM3 { get; set; }
        public double OverburdenDeliveredBankM3 { get; set; }
        public double StrippingRatio { get; set; }
        public double SpreaderDumpedBankM3 { get; set; }
        public double WaterPumpedM3 { get; set; }
        public double WaterEnergyKWh { get; set; }
        public double PitWaterLevelZ { get; set; }
        public double PumpedBishopFs { get; set; }
        public double Geo3Utilization { get; set; }
    }

    public sealed class PlanComparisonReport
    {
        public bool Ok { get; set; }
        public bool Certified => false;
        public bool NonCertified => true;
        public bool Synthetic => true;
        public string Disclaimer { get; set; } = "NON-CERTIFIED / synthetic — deterministic plan KPI comparison (demo estimates only)";
        public PlanKpiSnapshot PlanA { get; set; } = new PlanKpiSnapshot();
        public PlanKpiSnapshot PlanB { get; set; } = new PlanKpiSnapshot();
        public PlanKpiDelta Delta { get; set; } = new PlanKpiDelta();
        public string Summary { get; set; } = "";
    }

    /// <summary>
    /// Deterministically compares two <see cref="MinePlan"/> variants side-by-side from identical initial terrain copies,
    /// computing excavation/coal/OB/dump KPIs, water energy/balance, compact Darcy heads, and NON-CERTIFIED 3D slope safety.
    /// </summary>
    public static class PlanComparator
    {
        public static PlanComparisonReport Compare(DgmTileStore store, MinePlan planA, MinePlan planB)
        {
            var rep = new PlanComparisonReport();
            if (store == null || store.Tiles == null || planA == null || planB == null) {
                rep.Summary = "Terrain and both plans are required for comparison.";
                return rep;
            }

            static PlanKpiSnapshot RunOne(DgmTileStore baseStore, MinePlan p)
            {
                var before = baseStore.Clone();
                var work = baseStore.Clone();
                var m = PlanEvaluator.EvaluateInPlace(work, p);
                var w = p.Water ?? new PlanWater();
                var wm = m.Water ?? MineWater.Evaluate(before, work, w, out _);
                DarcyResult darcy = DarcyGroundwater.SolveDarcyForTerrain(work, w, new DarcyOptions { DomainGridN = 6, TargetTets = 220 });
                var slope = SlopeStability3D.EvaluateCriticalSlopeForTerrain(work, w, darcy, DesignSituation.Transient_BS_T);

                return new PlanKpiSnapshot {
                    Name = string.IsNullOrWhiteSpace(p.Name) ? "unnamed" : p.Name,
                    Mode = p.Mode ?? "",
                    ExcavatedBankM3 = m.ExcavatedBankM3,
                    CoalDeliveredBankM3 = m.CoalDeliveredBankM3,
                    OverburdenDeliveredBankM3 = m.OverburdenDeliveredBankM3,
                    StrippingRatio = m.StrippingRatio,
                    SpreaderDumpedBankM3 = m.SpreaderDumpedBankM3,
                    ExcavatorUtilization = m.ExcavatorUtilization,
                    WaterPumpedM3 = wm.WellPumpedM3 + wm.SumpPumpedM3,
                    WaterEnergyKWh = wm.TotalEnergyKWh,
                    PitWaterLevelZ = darcy.PitWaterLevelZ,
                    PumpedBishopFs = slope.PumpedLem.BishopFs,
                    Geo3Utilization = slope.PumpedLem.Geo3Utilization
                };
            }

            var a = RunOne(store, planA);
            var b = RunOne(store, planB);
            rep.PlanA = a;
            rep.PlanB = b;
            rep.Delta = new PlanKpiDelta {
                ExcavatedBankM3 = b.ExcavatedBankM3 - a.ExcavatedBankM3,
                CoalDeliveredBankM3 = b.CoalDeliveredBankM3 - a.CoalDeliveredBankM3,
                OverburdenDeliveredBankM3 = b.OverburdenDeliveredBankM3 - a.OverburdenDeliveredBankM3,
                StrippingRatio = b.StrippingRatio - a.StrippingRatio,
                SpreaderDumpedBankM3 = b.SpreaderDumpedBankM3 - a.SpreaderDumpedBankM3,
                WaterPumpedM3 = b.WaterPumpedM3 - a.WaterPumpedM3,
                WaterEnergyKWh = b.WaterEnergyKWh - a.WaterEnergyKWh,
                PitWaterLevelZ = b.PitWaterLevelZ - a.PitWaterLevelZ,
                PumpedBishopFs = b.PumpedBishopFs - a.PumpedBishopFs,
                Geo3Utilization = b.Geo3Utilization - a.Geo3Utilization
            };
            rep.Ok = true;
            rep.Summary =
                $"{a.Name} vs {b.Name}: Coal {rep.Delta.CoalDeliveredBankM3:+0;-0;0} m³ | " +
                $"OB {rep.Delta.OverburdenDeliveredBankM3:+0;-0;0} m³ | Water {rep.Delta.WaterEnergyKWh:+0;-0;0} kWh | " +
                $"Bishop Fs {rep.Delta.PumpedBishopFs:+0.000;-0.000;0.000} (NON-CERTIFIED)";
            return rep;
        }
    }
}
