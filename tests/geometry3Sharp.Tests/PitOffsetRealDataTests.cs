using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Text.Json;
using g3;
using gs;
using LigniteDesktop;
using Xunit;
using Xunit.Abstractions;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Real-data verdict of the pit-offset design (issue 2962, docs/internal/design/MINE_PIT_OFFSETS.md section 3): the pit that PitFit finds in the Hambach DGM1,
    /// in real UTM coordinates, offset with MeshMiteredOffset (crest envelope) and the protected OSM footprints of the window offset with MeshOffset (buffers).
    /// Needs the NRW download (G3_REAL_TERRAIN=1) and, for the buffers, an Overpass export in G3_OSM_OVERPASS (never committed: ODbL).
    /// G3_PIT_OFFSET_ROWS names a JSON lines file that receives one row per offset call. Every row is a measurement: a defect becomes an issue, not an assertion.
    /// </summary>
    /// <summary> a fact that is reported as skipped (not as passed) unless the environment variable is "1" </summary>
    public sealed class EnvFactAttribute : FactAttribute
    {
        public EnvFactAttribute(string variable) { if (Environment.GetEnvironmentVariable(variable) != "1") Skip = $"manual measurement: set {variable}=1"; }
    }
    public sealed class EnvTheoryAttribute : TheoryAttribute
    {
        public EnvTheoryAttribute(string variable) { if (Environment.GetEnvironmentVariable(variable) != "1") Skip = $"manual measurement: set {variable}=1"; }
    }

    public class PitOffsetRealDataTests
    {
        readonly ITestOutputHelper _o;
        public PitOffsetRealDataTests(ITestOutputHelper o) { _o = o; }

        static readonly JsonSerializerOptions JsonOpts = new JsonSerializerOptions { NumberHandling = System.Text.Json.Serialization.JsonNumberHandling.AllowNamedFloatingPointLiterals };
        static void Row(object row)
        {
            string path = Environment.GetEnvironmentVariable("G3_PIT_OFFSET_ROWS");
            if (!string.IsNullOrEmpty(path)) File.AppendAllText(path, JsonSerializer.Serialize(row, JsonOpts) + "\n");
        }

        static bool IsSimple(List<(double X, double Y)> p)
        {
            int n = p.Count;
            for (int i = 0; i < n; ++i)
                for (int j = i + 2; j < n; ++j) {
                    if (i == 0 && j == n - 1) continue;
                    if (Cross(p[i], p[(i + 1) % n], p[j], p[(j + 1) % n])) return false;
                }
            return true;
        }
        static bool Cross((double X, double Y) a, (double X, double Y) b, (double X, double Y) c, (double X, double Y) d)
        {
            double o1 = Orient(a, b, c), o2 = Orient(a, b, d), o3 = Orient(c, d, a), o4 = Orient(c, d, b);
            return o1 * o2 < 0 && o3 * o4 < 0;
        }
        static double Orient((double X, double Y) a, (double X, double Y) b, (double X, double Y) c) => (b.X - a.X) * (c.Y - a.Y) - (b.Y - a.Y) * (c.X - a.X);

        [EnvFact("G3_REAL_TERRAIN")]
        public void RealHambachPit_EnvelopeAndBuffers()
        {
            string sha = Environment.GetEnvironmentVariable("G3_REF_SHA") ?? "unknown";
            Row(new { kind = "run", sha, utc = DateTime.UtcNow.ToString("o") });

            // canary: a box with a known mitered volume, in the real UTM frame; the run is invalid if it is wrong
            var box = PitSolids.ExtrudeFootprint(new List<(double, double)> { (0, 0), (60, 0), (60, 40), (0, 40) }, -50, 20, 324000, 5642000, 0);
            var can = PitSafetyZones.Envelope(box, 5);
            Assert.True(can.Ok, "canary: " + can);
            Assert.InRange(can.VolumeM3 / (70.0 * 50.0 * 80.0), 1 - 1e-9, 1 + 1e-9);
            Row(new { kind = "canary", status = can.Status, vol = can.VolumeM3 });

            var store = DgmTileStore.DownloadHambach1mAsync(int.Parse(Environment.GetEnvironmentVariable("G3_PIT_KM") ?? "12")).GetAwaiter().GetResult();
            double W = store.WidthMetres, H = store.HeightMetres;
            var pp = new PitDesignParameters();
            var fit = PitFit.FromTerrain((x, y) => store.SampleHeight(x, y), 0, 0, W, H, 25, pp, 0.9, 0.9, PitGeology.SeamBaseZ(store));
            _o.WriteLine($"fit: {fit.Note} ok {fit.Ok} level {fit.FloorZ:F1} benches {fit.BenchCount} floor vertices {fit.Floor?.Count}");
            Assert.NotNull(fit.Floor);
            pp.FloorZ = fit.DesignFloorZ; pp.BenchCount = fit.BenchCount;
            var design = PitDesign.Create(fit.Floor, pp);
            Assert.True(design.Valid, string.Join("; ", design.Issues));
            double oe = store.OriginEasting, on = store.OriginNorthing;
            var local = PitSolids.VoidSolid(design, 20);
            var utm = PitSolids.VoidSolid(design, 20, oe, on, 0);
            _o.WriteLine($"pit solid: {local.TriangleCount} triangles, {fit.Floor.Count} floor vertices, {design.Benches.Count} benches, origin {oe:F0}/{on:F0}");
            Row(new { kind = "pit", tris = local.TriangleCount, floorVertices = fit.Floor.Count, benches = design.Benches.Count, volume = PitSafetyZones.Volume(local) });

            var envUtm = new Dictionary<double, OffsetOutcome>();
            foreach (double s in new[] { 5.0, 20.0, 50.0 }) {
                var a = PitSafetyZones.Envelope(local, s, o => o.MaxPieces = 0);
                var b = PitSafetyZones.Envelope(utm, s);
                envUtm[s] = b;
                bool flip = a.Status != b.Status || a.Ok != b.Ok || (a.Ok && b.Ok && Math.Abs(a.VolumeM3 / b.VolumeM3 - 1) > 1e-9);
                _o.WriteLine($"envelope s={s}: local {a} | utm {b} | frame flip {flip}");
                Row(new { kind = "envelope", s, frame = "local", a.Status, a.Ok, a.Triangles, a.VolumeM3, a.Milliseconds, a.NotClean, a.Error });
                Row(new { kind = "envelope", s, frame = "utm", b.Status, b.Ok, b.Triangles, b.VolumeM3, b.Milliseconds, b.NotClean, b.Error, flip });
            }

            // the certified Euclidean zone around the pit itself (buffer zone with a proven band), against the mitered envelope of the same distance
            foreach (double b in new[] { 50.0, 100.0, 300.0 }) {
                var e = PitSafetyZones.Buffer(utm, b);
                double miterVol = envUtm.TryGetValue(b, out var mo) && mo.Ok ? mo.VolumeM3 : double.NaN;
                _o.WriteLine($"pit buffer b={b}: {e} band {e.BandDeviationM:F2} certified {e.BandCertified}; mitered volume {miterVol:G6}");
                Row(new { kind = "pit-buffer", b, e.Status, e.Ok, e.Triangles, e.Milliseconds, e.BandCertified, e.BandDeviationM, e.NotClean, e.Error, vol = e.VolumeM3, miterVol });
            }

            // nearly coplanar real terrain: a 1.2 km block at the east rim of the pit and one on the plateau 3 km further out, offset by a topsoil-scale 2 m and a 20 m cover
            {
                double rimX = design.Floor.Cx; double step = 25;
                while (rimX < W - 700 && store.SampleHeight(rimX, design.Floor.Cy) < design.TopZ - 10) rimX += step;
                foreach (var (name, cx) in new[] { ("rim", rimX), ("plateau", Math.Min(W - 700, rimX + 3000)) }) {
                    double cy = design.Floor.Cy, half = 600;
                    var block = PitSolids.TerrainBlock((x, y) => store.SampleHeight(x, y), cx - half, cy - half, cx + half, cy + half, 25, store.ZMin - 50, oe, on, 0);
                    Row(new { kind = "terrain-block", name, tris = block.TriangleCount, clean = MeshRobustRepair.NotCleanReason(block) });
                    foreach (var (mode, d) in new[] { ("out", 2.0), ("out", 20.0), ("in", 2.0), ("in", 20.0) }) {
                        var t = mode == "out" ? PitSafetyZones.Envelope(block, d, op => op.MaxPieces = 40_000_000)
                                              : PitSafetyZones.Envelope(block, d, op => { op.Mode = MeshMiteredOffset.OffsetModes.Inward; op.MaxPieces = 40_000_000; });
                        _o.WriteLine($"terrain block {name} {block.TriangleCount} tris, {mode} {d}: {t}");
                        Row(new { kind = "terrain-offset", name, mode, d, inputTris = block.TriangleCount, t.Status, t.Ok, t.Triangles, t.Milliseconds, t.NotClean, t.Error });
                    }
                }
            }

            string osm = Environment.GetEnvironmentVariable("G3_OSM_OVERPASS");
            if (string.IsNullOrEmpty(osm) || !File.Exists(osm)) { _o.WriteLine("no OSM export: buffers not run"); return; }
            var foots = OsmFootprints.Load(File.ReadAllText(osm), oe, on);
            double margin = 3000;
            double zLo = design.P.FloorZ - 10, zHi = design.TopZ + 30;
            int used = 0;
            foreach (var f in foots) {
                double cx = f.Polygon.Average(q => q.X), cy = f.Polygon.Average(q => q.Y);
                if (cx < -margin || cy < -margin || cx > W + margin || cy > H + margin) continue;
                if (!IsSimple(f.Polygon)) { Row(new { kind = "skip", f.Id, reason = "not simple" }); continue; }
                ++used;
                var zone = PitSolids.ExtrudeFootprint(f.Polygon, zLo, zHi, oe, on, 0);
                foreach (double bf in new[] { 100.0, 300.0 }) {
                    var r = PitSafetyZones.Buffer(zone, bf);
                    string sep = "n/a"; double overlap = double.NaN, dist = double.NaN;
                    if (r.Ok && envUtm[50.0].Ok) {
                        overlap = PitSafetyZones.OverlapVolume(envUtm[50.0].Result, r.Result, out string st);
                        dist = PitSafetyZones.SampledMinDistance(utm, zone);
                        sep = double.IsNaN(overlap) ? "boolean " + st : overlap > 0 ? "violates" : "clear";
                    }
                    if (bf == 100.0 && r.Ok && envUtm[50.0].Ok) {
                        // the decision boundary: the largest buffer that still clears the envelope (exact boolean, bisection), against the sampled distance minus the set-back
                        double lo = 0, hi = Math.Max(dist, 1.0), devAtLimit = double.NaN; int calls = 0; bool failed = false;
                        for (int it = 0; it < 14 && !failed; ++it) {
                            double mid = 0.5 * (lo + hi);
                            var m = PitSafetyZones.Buffer(zone, mid); ++calls;
                            if (!m.Ok) { failed = true; Row(new { kind = "limit-failure", f.Id, buffer = mid, m.Status, m.Error, m.NotClean, m.BandCertified }); break; }
                            double ov = PitSafetyZones.OverlapVolume(envUtm[50.0].Result, m.Result, out _);
                            if (double.IsNaN(ov)) { failed = true; Row(new { kind = "limit-failure", f.Id, buffer = mid, reason = "boolean" }); break; }
                            if (ov > 0) hi = mid; else { lo = mid; devAtLimit = m.BandDeviationM; }
                        }
                        bool upperOk = failed || double.IsNaN(devAtLimit) || lo <= dist - 50.0 + devAtLimit + 1e-6;
                        _o.WriteLine($"limit buffer {lo:F1} m (distance {dist:F1}, set-back 50, band {devAtLimit:F1}): upper bound holds {upperOk}");
                        Row(new { kind = "limit", f.Id, limitBuffer = lo, dist, devAtLimit, upperOk, calls, failed });
                    }
                    _o.WriteLine($"{f}: buffer {bf} {r} band {r.BandDeviationM:F2} -> {sep}, distance pit-zone {dist:F1}");
                    Row(new { kind = "buffer", f.Id, f.Landuse, f.Name, polygonVertices = f.Polygon.Count, buffer = bf, r.Status, r.Ok, r.Triangles, r.Milliseconds, r.BandCertified, r.BandDeviationM, r.NotClean, r.Error, sep, overlap, dist });
                }
            }
            _o.WriteLine($"{used} footprints in the window");
        }
    

        /// <summary> the gap of the first run: real residential areas and motorways around the pit (OSM export in G3_OSM_SURROUNDINGS, never committed; (c) OpenStreetMap contributors, ODbL) </summary>
        [EnvFact("G3_REAL_TERRAIN")]
        public void RealHambachPit_SettlementsAndMotorwayBuffers()
        {
            string osm = Environment.GetEnvironmentVariable("G3_OSM_SURROUNDINGS");
            Assert.True(!string.IsNullOrEmpty(osm) && File.Exists(osm), "G3_OSM_SURROUNDINGS must name the Overpass export");
            var store = DgmTileStore.DownloadHambach1mAsync(int.Parse(Environment.GetEnvironmentVariable("G3_PIT_KM") ?? "12")).GetAwaiter().GetResult();
            double W = store.WidthMetres, H = store.HeightMetres;
            var pp = new PitDesignParameters();
            var fit = PitFit.FromTerrain((x, y) => store.SampleHeight(x, y), 0, 0, W, H, 25, pp, 0.9, 0.9, PitGeology.SeamBaseZ(store));
            Assert.NotNull(fit.Floor);
            pp.FloorZ = fit.DesignFloorZ; pp.BenchCount = fit.BenchCount;
            var design = PitDesign.Create(fit.Floor, pp);
            Assert.True(design.Valid);
            double oe = store.OriginEasting, on = store.OriginNorthing;
            var utm = PitSolids.VoidSolid(design, 20, oe, on, 0);
            double zLo = design.P.FloorZ - 10, zHi = design.TopZ + 30;
            var all = OsmFootprints.Load(File.ReadAllText(osm), oe, on);
            double pcx = design.Floor.Cx, pcy = design.Floor.Cy;
            double Near(OsmFootprint f) => f.Polygon.Min(q => Math.Sqrt((q.X - pcx) * (q.X - pcx) + (q.Y - pcy) * (q.Y - pcy)));
            var settlements = all.Where(f => f.Closed && f.Landuse == "residential" && IsSimple(f.Polygon)).OrderBy(Near).Take(12).ToList();
            var roads = all.Where(f => !f.Closed && (f.Highway == "motorway" || f.Highway == "trunk")).OrderBy(Near).Take(12).ToList();
            _o.WriteLine($"{all.Count} ways read; {settlements.Count} nearest residential areas, {roads.Count} nearest motorway ways");
            Row(new { kind = "surroundings-run", ways = all.Count, settlements = settlements.Count, roads = roads.Count });
            var env50 = PitSafetyZones.Envelope(utm, 50.0);
            Assert.True(env50.Ok, env50.ToString());
            var zones = new List<(string kind, OsmFootprint f, List<(double X, double Y)> poly, double[] buffers)>();
            foreach (var f in settlements) zones.Add(("settlement", f, f.Polygon, new[] { 100.0, 300.0, 500.0 }));
            foreach (var f in roads) { var c = PitSolids.CorridorPolygon(f.Polygon, 15.0); if (c != null && IsSimple(c)) zones.Add(("motorway", f, c, new[] { 50.0, 100.0 })); else Row(new { kind = "skip", f.Id, reason = "corridor not simple" }); }
            foreach (var (kind, f, poly, buffers) in zones) {
                var zone = PitSolids.ExtrudeFootprint(poly, zLo, zHi, oe, on, 0);
                double dist = PitSafetyZones.SampledMinDistance(utm, zone);
                foreach (double b in buffers) {
                    var r = PitSafetyZones.Buffer(zone, b);
                    string sep = "n/a"; double overlap = double.NaN;
                    if (r.Ok && env50.Ok) {
                        overlap = PitSafetyZones.OverlapVolume(env50.Result, r.Result, out string st);
                        sep = double.IsNaN(overlap) ? "boolean " + st : overlap > 0 ? "violates" : "clear";
                    }
                    // the decision must agree with the distances: a zone whose buffer reaches the envelope by more than the band must overlap
                    bool mustOverlap = r.Ok && dist + 1e-6 < 50.0 + b - r.BandDeviationM * 0 - 0.0 && dist < 50.0 + b - r.BandDeviationM;
                    bool agree = !r.Ok || double.IsNaN(overlap) || !mustOverlap || overlap > 0;
                    _o.WriteLine($"{kind} {f.Id} {f.Name} ({poly.Count} vertices): distance {dist:F0} m, buffer {b}: {r} -> {sep}; agree {agree}");
                    Row(new { kind = "zone-buffer", zone = kind, f.Id, f.Name, vertices = poly.Count, dist, buffer = b, r.Status, r.Ok, r.Triangles, r.Milliseconds, r.BandCertified, r.BandDeviationM, r.NotClean, r.Error, sep, overlap, agree });
                }
            }
        }

        // ---------------------------------------------------------------- load: more floor vertices and more benches than the fitted pit

        [EnvTheory("G3_PIT_STRESS")]
        [InlineData(48, 11)]
        [InlineData(96, 11)]
        [InlineData(192, 11)]
        public void Stress_FloorVerticesAndBenches(int n, int benches)
        {
            var pp = new PitDesignParameters { BenchCount = benches, FloorZ = -280 };
            var design = PitDesign.Create(PitFloor.Ellipse(1000, 1000, 420, 330, n, 0.4), pp);
            Assert.True(design.Valid, string.Join("; ", design.Issues));
            var local = PitSolids.VoidSolid(design, 20);
            var utm = PitSolids.VoidSolid(design, 20, 318000, 5636000, 0);
            foreach (double s in new[] { 5.0, 20.0, 50.0 }) {
                var a = PitSafetyZones.Envelope(local, s); var b = PitSafetyZones.Envelope(utm, s);
                bool flip = a.Status != b.Status || a.Ok != b.Ok || (a.Ok && b.Ok && Math.Abs(a.VolumeM3 / b.VolumeM3 - 1) > 1e-9);
                _o.WriteLine($"n={n} benches={benches} s={s}: input {local.TriangleCount} tris | local {a} | utm {b} | flip {flip}");
                Row(new { kind = "stress", n, benches, s, inputTris = local.TriangleCount, local = new { a.Status, a.Ok, a.Triangles, a.Milliseconds, a.NotClean, a.Error }, utm = new { b.Status, b.Ok, b.Triangles, b.Milliseconds, b.NotClean, b.Error }, flip });
            }
        }

        // ---------------------------------------------------------------- failure hunt: triangle order, rotation, Inward corridor, small set-backs

        [EnvTheory("G3_PIT_STRESS")]
        [InlineData(24)]
        [InlineData(48)]
        public void Stress_OrderRotationAndModes(int n)
        {
            var pp = new PitDesignParameters { BenchCount = 11, FloorZ = -280 };
            int fails = 0, calls = 0;
            foreach (double rot in new[] { 0.0, 0.4, 1.1 }) {
                var design = PitDesign.Create(PitFloor.Ellipse(1000, 1000, 420, 330, n, rot), pp);
                Assert.True(design.Valid, string.Join("; ", design.Issues));
                var solid = PitSolids.VoidSolid(design, 20, 318000, 5636000, 0);
                foreach (int seed in new[] { 0, 1, 2, 3, 4, 5 }) {
                    var input = seed == 0 ? solid : Invariance.Permuted(solid, seed);
                    foreach (var (mode, s) in new[] { ("out", 1.0), ("out", 5.0), ("out", 20.0), ("out", 50.0), ("in", 1.0), ("in", 5.0), ("in", 20.0) }) {
                        var o = mode == "out" ? PitSafetyZones.Envelope(input, s)
                                              : PitSafetyZones.Envelope(input, s, op => op.Mode = MeshMiteredOffset.OffsetModes.Inward);
                        ++calls; if (!o.Ok) ++fails;
                        Row(new { kind = "stress2", n, rot, seed, mode, s, o.Status, o.Ok, o.Triangles, o.Milliseconds, o.NotClean, o.Error, vol = o.VolumeM3 });
                        if (!o.Ok) _o.WriteLine($"n={n} rot={rot} seed={seed} {mode} s={s}: {o}");
                    }
                }
            }
            _o.WriteLine($"n={n}: {fails} of {calls} not ok");
        }

        // ---------------------------------------------------------------- terrain block cost: the real rim block against a procedural analogue

        [EnvTheory("G3_PIT_STRESS")]
        [InlineData(300)]
        [InlineData(600)]
        [InlineData(900)]
        [InlineData(1200)]
        [InlineData(1500)]
        [InlineData(1800)]
        public void TerrainBlock_Scaling_RealAndProcedural(int sideM)
        {
            // procedural analogue: gentle swell plus 3 cm hash noise on 25 m cells (the vertical noise of a 1 m DGM at that cell size is of that order)
            double Noise(double x, double y) { unchecked { long h = (long)Math.Round(x / 25) * 73856093L ^ (long)Math.Round(y / 25) * 19349663L; h ^= h >> 13; h *= 0x5bd1e995L; h ^= h >> 15; return ((h & 0xffff) / 65535.0 - 0.5) * 0.06; } }
            Func<double, double, double> proc = (x, y) => 120 + 8 * Math.Sin(x / 300.0) * Math.Cos(y / 410.0) + Noise(x, y);
            foreach (var d in new[] { 2.0 }) {
                var block = PitSolids.TerrainBlock(proc, 0, 0, sideM, sideM, 25, -50, 318000, 5636000, 0);
                var t = PitSafetyZones.Envelope(block, d, op => op.MaxPieces = 40_000_000);
                _o.WriteLine($"procedural block side {sideM} m, {block.TriangleCount} tris, out {d}: {t}");
                Row(new { kind = "terrain-scaling", source = "procedural", sideM, inputTris = block.TriangleCount, d, t.Status, t.Ok, t.Triangles, t.Milliseconds, t.NotClean, t.Error });
            }
        }

        [EnvFact("G3_PIT_STRESS")]
        public void TerrainBlock_StageCensus_Procedural()
        {
            double Noise(double x, double y) { unchecked { long h = (long)Math.Round(x / 25) * 73856093L ^ (long)Math.Round(y / 25) * 19349663L; h ^= h >> 13; h *= 0x5bd1e995L; h ^= h >> 15; return ((h & 0xffff) / 65535.0 - 0.5) * 0.06; } }
            Func<double, double, double> proc = (x, y) => 120 + 8 * Math.Sin(x / 300.0) * Math.Cos(y / 410.0) + Noise(x, y);
            var block = PitSolids.TerrainBlock(proc, 0, 0, 900, 900, 25, -50, 318000, 5636000, 0);
            foreach (var (name, tweak) in new (string, Action<MeshMiteredOffset>)[] {
                ("default", op => { }),
                ("SafeRounding off", op => op.SafeRounding = false),
                ("SimplifyFlatRegions off", op => op.SimplifyFlatRegions = false),
                ("both off", op => { op.SafeRounding = false; op.SimplifyFlatRegions = false; }),
                ("OutwardOctreeDrop on", op => op.OutwardOctreeDrop = true) }) {
                var t = PitSafetyZones.Envelope(block, 2.0, tweak);
                _o.WriteLine($"{name}: {t}");
                Row(new { kind = "terrain-census", variant = name, inputTris = block.TriangleCount, t.Status, t.Ok, t.Triangles, t.Milliseconds, t.NotClean, t.Error });
            }
        }

        /// <summary> the 1500 m procedural block that is refused at UTM: which factor matters (frame, noise, set-back)? </summary>
        [EnvTheory("G3_PIT_STRESS")]
        [InlineData("utm", 0.06, 2.0)]
        [InlineData("local", 0.06, 2.0)]
        [InlineData("utm", 0.0, 2.0)]
        [InlineData("utm", 0.06, 20.0)]
        [InlineData("local", 0.0, 2.0)]
        public void TerrainBlock_RefusalFactors(string frame, double noiseAmp, double d)
        {
            double Noise(double x, double y) { unchecked { long h = (long)Math.Round(x / 25) * 73856093L ^ (long)Math.Round(y / 25) * 19349663L; h ^= h >> 13; h *= 0x5bd1e995L; h ^= h >> 15; return ((h & 0xffff) / 65535.0 - 0.5) * noiseAmp; } }
            Func<double, double, double> proc = (x, y) => 120 + 8 * Math.Sin(x / 300.0) * Math.Cos(y / 410.0) + Noise(x, y);
            bool utm = frame == "utm";
            var block = PitSolids.TerrainBlock(proc, 0, 0, 1500, 1500, 25, -50, utm ? 318000 : 0, utm ? 5636000 : 0, 0);
            var t = PitSafetyZones.Envelope(block, d, op => op.MaxPieces = 40_000_000);
            _o.WriteLine($"{frame} noise {noiseAmp} d {d}: {t}");
            Row(new { kind = "terrain-factors", frame, noiseAmp, d, inputTris = block.TriangleCount, t.Status, t.Ok, t.Triangles, t.Milliseconds, t.NotClean, t.Error });
        }
    }
}
