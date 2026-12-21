// Ego step-time guard for EgoKinematicsEngine (moved out of unit tests so wall-clock jitter
// never flakes CI while still tracking steady-state frame step latency in TerrainDigBenchmark).
//
//   dotnet run -c Release --project benchmarks/TerrainDigBenchmark -- ego [--frames 800] [--max-ms 5.0]
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Globalization;
using System.Numerics;
using G3Demos.Demos;
using LigniteDesktop;

static class EgoBench
{
    static readonly CultureInfo Inv = CultureInfo.InvariantCulture;

    static double Quantile(double[] sorted, double p)
    {
        if (sorted.Length == 0) return double.NaN;
        double idx = Math.Clamp(p, 0.0, 1.0) * (sorted.Length - 1);
        int lo = (int)Math.Floor(idx);
        int hi = Math.Min(sorted.Length - 1, lo + 1);
        double t = idx - lo;
        return sorted[lo] * (1.0 - t) + sorted[hi] * t;
    }

    public static int Run(int frames, double maxMs)
    {
        if (frames < 1 || !double.IsFinite(maxMs) || maxMs <= 0.0) {
            Console.Error.WriteLine("ego: --frames must be >= 1 and --max-ms must be finite and > 0.");
            return 2;
        }

        // Build a 1x1 km HeightGrid fixture with a 28 m bench wall at y = 460 (matches the Ego architecture test).
        var store = DgmTileStore.CreateFlatForTest(zMin: -40.0, zMax: 80.0, flatZ: 0.0, tiles: 1, digMode: DigMode.HeightGrid);
        double span = store.ZMax - store.ZMin;
        double tanWall = Math.Tan(35.0 * Math.PI / 180.0);
        var tile = store.Tiles[0];
        for (int row = 0; row < DgmTileStore.TileSize; ++row) {
            int gy = DgmTileStore.TileSize - 1 - row;
            double z = gy <= 460 ? 0.0 : Math.Min(28.0, (gy - 460.0) * tanWall);
            ushort q = (ushort)(Math.Clamp((int)Math.Round((z - store.ZMin) / span * 32767.0), 0, 32767) << 1);
            int off = row * DgmTileStore.TileSize;
            for (int lx = 0; lx < DgmTileStore.TileSize; ++lx) tile[off + lx] = q;
        }

        var snap = store.CaptureHeightSnapshot();
        var spec = ExcavatorSpec.Bagger288;
        var opts = new MiningOptions { Spec = spec, CutDepth = 6f };
        var unit = new AutoExcavatorUnit("Bagger_1", "Bagger 288", "Absetzer_1", spec,
            new List<Vector2> { new Vector2(500, 420), new Vector2(500, 520) },
            new List<Station> { new Station { Pivot = new Vector2(500, 420), TravelHeading = MathF.PI * 0.5f, Axis = MathF.PI * 0.5f, Lo = 0.5f, Hi = 0.5f } },
            opts);
        unit.SyncGround(store);
        unit.EnsureManualGeometryInitialized();

        var engine = new EgoKinematicsEngine();
        engine.Attach(unit, 0, snap);
        // Warm up JIT once (including StepCanonicalTick & ComputeTransforms) before timing.
        engine.StepFrame(1f / 60f, 15f, new ManualControlInput { SlewInput = 1f }, snap);
        engine.Attach(unit, 0, snap);

        // Lift boom into clear air above the 28 m bench so the timed loop measures a mid-air slew.
        for (int f = 0; f < 40; ++f)
            engine.StepFrame(1f / 60f, 15f, new ManualControlInput { PitchInput = -1f, WheelOn = false }, snap);

        var samplesMs = new double[frames];
        double totalSlewRad = 0.0;
        float prevSlew = engine.BoomSlew;
        long poseSeqBefore = engine.LatestPose.PoseSeq;
        var input = new ManualControlInput { SlewInput = 1f, WheelOn = false };
        var sw = new Stopwatch();
        for (int f = 0; f < frames; ++f) {
            sw.Restart();
            var pose = engine.StepFrame(1f / 60f, 15f, input, snap);
            sw.Stop();
            samplesMs[f] = sw.Elapsed.TotalMilliseconds;
            totalSlewRad += Math.Abs(MathF.IEEERemainder(pose.BoomSlew - prevSlew, 2f * MathF.PI));
            prevSlew = pose.BoomSlew;
        }
        Array.Sort(samplesMs);
        double p50 = Quantile(samplesMs, 0.50);
        double p95 = Quantile(samplesMs, 0.95);
        double wallMax = samplesMs[samplesMs.Length - 1];
        double engineMax = engine.MaxFrameStepMs;

        bool canaryOk = engine.EnqueuedCutCount == 0
            && engine.LatestPose.PoseSeq == poseSeqBefore + frames
            && double.IsFinite(engineMax) && engineMax >= 0.0
            && (frames >= 800 ? totalSlewRad > 2.0 * Math.PI : totalSlewRad > 0.0);
        bool timeOk = engineMax <= maxMs;

        Console.WriteLine(string.Format(Inv,
            "ego frames={0} slew_deg={1:F1} p50={2:F3} ms p95={3:F3} ms max={4:F3} ms engine_max={5:F3} ms limit={6:F2} ms canary={7} status={8}",
            frames, totalSlewRad * 180.0 / Math.PI, p50, p95, wallMax, engineMax, maxMs,
            canaryOk ? "PASS" : "FAIL", canaryOk && timeOk ? "PASS" : "FAIL"));
        return canaryOk && timeOk ? 0 : 1;
    }
}
