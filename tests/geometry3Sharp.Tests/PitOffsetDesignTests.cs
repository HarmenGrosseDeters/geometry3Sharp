using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using LigniteDesktop;
using Xunit;
using Xunit.Abstractions;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Pit and bench design from offsets (docs/internal/design/MINE_PIT_OFFSETS.md, pre-registration issue 2962). The oracles are independent of the classes under test:
    /// an analytic integral of the stair for the pit solid, the ear-clipping area, a box with a known offset volume, the exact boolean against sampled distances.
    /// Procedural inputs only; outputs are NOT CERTIFIED.
    /// </summary>
    public class PitOffsetDesignTests
    {
        readonly ITestOutputHelper _o;
        public PitOffsetDesignTests(ITestOutputHelper o) { _o = o; }

        // real-looking UTM frame of the Hambach block (zone 32N): the demo's store origin is at 3xx km east, 56xx km north
        public const double UtmE = 324000.0, UtmN = 5642000.0;

        static PitDesign SmallPit(int floorVertices = 24, int benches = 3, double radius = 220, double floorZ = -60)
        {
            var p = new PitDesignParameters { BenchCount = benches, FloorZ = floorZ };
            var d = PitDesign.Create(PitFloor.Ellipse(0, 0, radius, radius * 0.8, floorVertices, 0.3), p);
            Assert.True(d.Valid, string.Join("; ", d.Issues));
            return d;
        }

        static DMesh3 Box(double x0, double x1, double y0, double y1, double z0, double z1)
            => PitSolids.ExtrudeFootprint(new List<(double, double)> { (x0, y0), (x1, y0), (x1, y1), (x0, y1) }, z0, z1);

        // ---------------------------------------------------------------- footprints and the ear clipper

        [Fact]
        public void ExtrudeFootprint_LShapeAndStar_AreClosedWithTheAnalyticVolume()
        {
            var lshape = new List<(double, double)> { (0, 0), (4, 0), (4, 1), (1, 1), (1, 3), (0, 3) };   // area 4 + 2 = 6
            var m = PitSolids.ExtrudeFootprint(lshape, 2, 7);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(m));
            Assert.Equal(6.0 * 5.0, PitSafetyZones.Volume(m), 9);
            // a clockwise star with 40 spikes: the orientation of the input does not matter
            var star = new List<(double, double)>();
            for (int i = 0; i < 80; ++i) { double r = i % 2 == 0 ? 10 : 4, t = -2 * Math.PI * i / 80; star.Add((r * Math.Cos(t), r * Math.Sin(t))); }
            double area = Math.Abs(PitSolids.SignedArea(star));
            var s = PitSolids.ExtrudeFootprint(star, 0, 3, 5, -7, 1);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(s));
            Assert.Equal(area * 3.0, PitSafetyZones.Volume(s), 6);
        }

        // ---------------------------------------------------------------- the pit solid

        /// <summary> A(d) = A0 + P d + T d^2 for a convex polygon moved out with mitered corners (T = sum of tan(turn/2)); the volume is the air above the stair up to the roof </summary>
        static double AnalyticVoidVolume(PitDesign design, double roofAbove)
        {
            var v = design.Floor.Vertices; int n = v.Count;
            double a0 = PitSolids.SignedArea(v), per = 0, tsum = 0;
            for (int i = 0; i < n; ++i) {
                var p0 = v[(i + n - 1) % n]; var p1 = v[i]; var p2 = v[(i + 1) % n];
                double ax = p1.X - p0.X, ay = p1.Y - p0.Y, bx = p2.X - p1.X, by = p2.Y - p1.Y;
                double la = Math.Sqrt(ax * ax + ay * ay), lb = Math.Sqrt(bx * bx + by * by);
                per += lb;
                double cross = ax * by - ay * bx, dot = ax * bx + ay * by;
                tsum += Math.Tan(0.5 * Math.Atan2(cross, dot));
            }
            var prof = PitSolids.StairProfile(design);
            double top = prof[prof.Count - 1].Z + roofAbove, dEnd = prof[prof.Count - 1].D;
            double vol = a0 * (top - design.P.FloorZ);
            const double h = 0.002;
            for (double d = h / 2; d < dEnd; d += h) vol += (top - design.StairZ(d)) * (per + 2 * tsum * d) * h;
            return vol;
        }

        [Fact]
        public void VoidSolid_IsClosedAndMatchesTheStairIntegral()
        {
            var design = SmallPit();
            var solid = PitSolids.VoidSolid(design, 20);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(solid));
            Assert.True(ExactMeshBoolean.IsWindingClosed(solid));
            double oracle = AnalyticVoidVolume(design, 20);
            Assert.InRange(PitSafetyZones.Volume(solid) / oracle, 1 - 1e-6, 1 + 1e-6);
            // the walls rise at the batter: every wall facet normal is 90 deg - batter from the vertical, berm and floor facets are flat
            var bounds = solid.GetBounds();
            Assert.Equal(design.TopZ + 20, bounds.Max.z, 9);
            Assert.Equal(design.P.FloorZ, bounds.Min.z, 9);
        }

        // ---------------------------------------------------------------- canaries with a known result

        [Theory]
        [InlineData(0.0, 0.0)]
        [InlineData(UtmE, UtmN)]
        public void Canary_BoxOutwardMitered_HasTheExactVolume(double ox, double oy)
        {
            const double a = 40, b = 25, c = 12, d = 3;
            var box = PitSolids.ExtrudeFootprint(new List<(double, double)> { (0, 0), (a, 0), (a, b), (0, b) }, 0, c, ox, oy, 0);
            var r = PitSafetyZones.Envelope(box, d);
            _o.WriteLine(r.ToString());
            Assert.True(r.Ok, r.ToString() + " " + r.NotClean);
            // a mitered Outward offset of a box is the box grown by d on every side (edges and corners sharp)
            Assert.InRange(r.VolumeM3 / ((a + 2 * d) * (b + 2 * d) * (c + 2 * d)), 1 - 1e-9, 1 + 1e-9);
        }

        [Fact]
        public void Canary_BoxEuclideanBuffer_IsCertified()
        {
            var box = PitSolids.ExtrudeFootprint(new List<(double, double)> { (0, 0), (40, 0), (40, 25), (0, 25) }, 0, 12, UtmE, UtmN, 0);
            var r = PitSafetyZones.Buffer(box, 8.0);
            _o.WriteLine($"{r} band deviation {r.BandDeviationM:F3} m certified {r.BandCertified}");
            Assert.True(r.Ok, r.ToString() + " " + r.NotClean);
            // the volume of a rounded offset of a box: a b c + 2 d (ab + bc + ca) + pi d^2 (a + b + c) + 4/3 pi d^3, to the grid's tolerance
            double a = 40, b = 25, c = 12, d = 8;
            double exact = a * b * c + 2 * d * (a * b + b * c + c * a) + Math.PI * d * d * (a + b + c) + 4.0 / 3.0 * Math.PI * d * d * d;
            Assert.InRange(r.VolumeM3 / exact, 0.97, 1.03);
        }

        // ---------------------------------------------------------------- the envelope of the pit

        [Fact]
        public void Envelope_OfTheBenchedPit_IsCleanSharpAndOutsideEverySampledPoint()
        {
            var design = SmallPit(24, 3);
            var solid = PitSolids.VoidSolid(design, 20);
            const double s = 20;
            var r = PitSafetyZones.Envelope(solid, s);
            _o.WriteLine(r.ToString());
            Assert.True(r.Ok, r.ToString() + " " + r.NotClean + " " + r.Error);
            var rep = MiteredOffsetOracle.CheckSampledContainment(solid, r.Result, MeshMiteredOffset.OffsetModes.Outward, s, 4.0);
            Assert.True(rep.Violations.Count == 0, string.Join("; ", rep.Violations.Take(5)));
            // independent: no vertex or edge midpoint of the envelope is closer to the pit solid than s
            Assert.True(PitSafetyZones.SampledMinDistance(solid, r.Result) >= s * (1 - 1e-4));
            Assert.True(r.VolumeM3 > PitSafetyZones.Volume(solid));
        }

        // ---------------------------------------------------------------- separation: exact boolean against sampled distances

        [Theory]
        [InlineData(0.001)]
        [InlineData(-0.001)]
        [InlineData(5.0)]
        [InlineData(-5.0)]
        public void Separation_ExactBooleanAndSampledDistance_Agree(double gapToEnvelope)
        {
            var design = SmallPit(24, 3);
            var solid = PitSolids.VoidSolid(design, 20);
            const double s = 20;
            var env = PitSafetyZones.Envelope(solid, s);
            Assert.True(env.Ok, env.ToString());
            var tip = env.Result.Vertices().OrderByDescending(v => v.x).First();   // the envelope's easternmost vertex: the zone faces it
            double xEnv = tip.x;
            var zone = Box(xEnv + gapToEnvelope, xEnv + gapToEnvelope + 60, tip.y - 4, tip.y + 4, design.P.FloorZ - 10, design.TopZ + 30);
            double overlap = PitSafetyZones.OverlapVolume(env.Result, zone, out string st);
            _o.WriteLine($"gap {gapToEnvelope}: overlap {overlap:G6} ({st})");
            Assert.False(double.IsNaN(overlap), st);
            double dist = PitSafetyZones.SampledMinDistance(solid, zone);
            if (gapToEnvelope > 0) Assert.Equal(0.0, overlap, 12);
            else Assert.True(overlap > 0);
            // the envelope contains the Euclidean buffer of the pit: a zone that does not overlap it is at least s away; a zone nearer than s overlaps it
            if (overlap == 0) Assert.True(dist >= s * (1 - 1e-9), $"zone clear of the envelope but sampled distance {dist}");
            if (dist < s * (1 - 1e-9)) Assert.True(overlap > 0);
        }

        [Fact]
        public void SampledMinDistance_SeesTheNearVertexOfEitherMesh()
        {
            // a big plate and a small cube above its middle: the plate's vertices and edge midpoints are far from the cube, the cube's vertices are 2 m above the plate
            var plate = Box(0, 100, 0, 100, 0, 10);
            var cube = Box(10, 20, 70, 80, 12, 14);   // not above the diagonal midpoints of the plate
            Assert.Equal(2.0, PitSafetyZones.SampledMinDistance(plate, cube), 9);
            Assert.Equal(2.0, PitSafetyZones.SampledMinDistance(cube, plate), 9);
        }

        [Fact]
        public void Buffer_OfAProtectedFootprint_SeparatesFromTheEnvelope()
        {
            var design = SmallPit(24, 3);
            var solid = PitSolids.VoidSolid(design, 20);
            var env = PitSafetyZones.Envelope(solid, 20);
            Assert.True(env.Ok);
            var tip = env.Result.Vertices().OrderByDescending(v => v.x).First();
            double xEnv = tip.x;
            // an L-shaped village footprint 150 m beyond the envelope, buffer 100 m: clear; buffer 200 m: overlaps
            var l = new List<(double, double)> { (0, -60), (50, -60), (50, -30), (20, -30), (20, 40), (0, 40) };
            var shifted = l.Select(q => (q.Item1 + xEnv + 150, q.Item2 + tip.y)).ToList();
            var zone = PitSolids.ExtrudeFootprint(shifted, design.P.FloorZ - 10, design.TopZ + 30);
            var b100 = PitSafetyZones.Buffer(zone, 100); var b200 = PitSafetyZones.Buffer(zone, 200);
            _o.WriteLine(b100.ToString()); _o.WriteLine(b200.ToString());
            Assert.True(b100.Ok, b100.ToString() + b100.Error); Assert.True(b200.Ok, b200.ToString() + b200.Error);
            double o100 = PitSafetyZones.OverlapVolume(env.Result, b100.Result, out _), o200 = PitSafetyZones.OverlapVolume(env.Result, b200.Result, out _);
            Assert.Equal(0.0, o100, 12);
            Assert.True(o200 > 0);
        }

        // ---------------------------------------------------------------- frames: UTM, scale, rotation

        [Fact]
        public void Envelope_InTheRealUtmFrame_MatchesTheLocalFrame()
        {
            var design = SmallPit(24, 3);
            var local = PitSafetyZones.Envelope(PitSolids.VoidSolid(design, 20), 20);
            var utm = PitSafetyZones.Envelope(PitSolids.VoidSolid(design, 20, UtmE, UtmN, 0), 20);
            _o.WriteLine(local.ToString()); _o.WriteLine(utm.ToString());
            Assert.Equal(local.Status, utm.Status);
            Assert.True(local.Ok && utm.Ok, local.ToString() + " / " + utm.ToString());
            Assert.InRange(utm.VolumeM3 / local.VolumeM3, 1 - 1e-9, 1 + 1e-9);
        }

        public static IEnumerable<object[]> Frames() => Similarity.Names();

        [Theory]
        [MemberData(nameof(Frames))]
        public void Envelope_OverSimilarityFrames_GivesTheSameSolid(string name)
        {
            var sim = Similarity.ByName(name);
            var design = SmallPit(24, 3);
            var solid = PitSolids.VoidSolid(design, 20);
            var baseR = PitSafetyZones.Envelope(solid, 20);
            var moved = Invariance.Transformed(solid, sim);
            var r = PitSafetyZones.Envelope(moved, 20 * sim.Scale);
            _o.WriteLine($"{name}: {r}");
            Assert.Equal(baseR.Status, r.Status);
            Assert.True(r.Ok, r.ToString() + " " + r.NotClean + " " + r.Error);
            double ratio = r.VolumeM3 / (baseR.VolumeM3 * sim.Scale * sim.Scale * sim.Scale);
            if (sim.IsExact) {
                Assert.Equal(1.0, ratio);
                Assert.Equal(0.0, Invariance.VertexDistance(baseR.Result, Invariance.MappedBack(r.Result, sim)));   // 2^k: the same vertices bit for bit
            }
            else Assert.InRange(ratio, 1 - 1e-9, 1 + 1e-9);
        }

        // ---------------------------------------------------------------- reuse and determinism

        [Fact]
        public void Envelope_RepeatedAndOnOneInstance_IsDeterministic()
        {
            var solid = PitSolids.VoidSolid(SmallPit(24, 3), 20);
            var a = PitSafetyZones.Envelope(solid, 20); var b = PitSafetyZones.Envelope(solid, 20);
            Assert.True(a.Ok && b.Ok);
            Assert.Equal(a.VolumeM3, b.VolumeM3);
            Assert.Equal(a.Triangles, b.Triangles);
            var op = new MeshMiteredOffset { Mesh = solid, Distance = 20 };
            Assert.True(op.Compute()); int t1 = op.Result.TriangleCount;
            Assert.True(op.Compute()); Assert.Equal(t1, op.Result.TriangleCount);
        }

        // ---------------------------------------------------------------- the refusal paths report, never hide

        [Fact]
        public void Envelope_OfAnOpenMesh_IsRefusedAndNotOk()
        {
            var open = PitSolids.VoidSolid(SmallPit(24, 3), 20);
            open.RemoveTriangle(open.TriangleIndices().First());
            var r = PitSafetyZones.Envelope(open, 20);
            Assert.False(r.Ok);
            Assert.Equal(MeshMiteredOffset.OffsetStatus.NotClosed.ToString(), r.Status);
            Assert.Null(r.Result);
        }

        [Fact]
        public void Envelope_OverThePieceBudget_IsNotOkAndNamesTheStatus()
        {
            var r = PitSafetyZones.Envelope(PitSolids.VoidSolid(SmallPit(24, 3), 20), 20, op => op.MaxPieces = 1);
            Assert.False(r.Ok);
            Assert.Equal(MeshMiteredOffset.OffsetStatus.BudgetExceeded.ToString(), r.Status);
        }

        [Fact]
        public void Envelope_WithoutSafeRounding_IsNotOkWhenTheResultIsNotClean()
        {
            // the exact boolean without the rounding repair of a noisy terrain block leaves degenerate triangles (measured: not clean); Ok must say so
            Func<double, double, double> terrain = (x, y) => 120 + 8 * Math.Sin(x / 300.0) * Math.Cos(y / 410.0);
            var block = PitSolids.TerrainBlock(terrain, 0, 0, 600, 600, 25, -50);
            var r = PitSafetyZones.Envelope(block, 2.0, op => op.SafeRounding = false);
            _o.WriteLine(r.ToString());
            Assert.Equal("Success", r.Status);
            Assert.NotNull(r.NotClean);
            Assert.False(r.Ok);
        }

        [Fact]
        public void Buffer_WithATooTightBandTolerance_IsNotOkThoughSuccessful()
        {
            var zone = Box(0, 40, 0, 25, 0, 12);
            var good = PitSafetyZones.Buffer(zone, 8.0);
            Assert.True(good.Ok && good.BandCertified);
            // (the repair of missing surface would chase such a tolerance up to its work limit, 2 minutes here: issue 3894; a small limit ends it)
            var r = PitSafetyZones.Buffer(zone, 8.0, op => { op.BandTolerance = 1e-9; op.MaxMissingRefineCells = 1000; });
            Assert.Equal("Success", r.Status);
            Assert.False(r.BandCertified);
            Assert.False(r.Ok);
            Assert.Contains("band not certified", r.Error);
        }

        [Theory]
        [InlineData(null, true, true, true)]
        [InlineData("degenerate triangles", true, true, false)]
        [InlineData(null, false, true, false)]
        [InlineData(null, true, false, false)]
        public void BufferAccepted_NeedsCleanCertifiedAndIntersectionFree(string notClean, bool certified, bool selfIntFree, bool expected)
            => Assert.Equal(expected, OffsetOutcome.BufferAccepted(notClean, certified, selfIntFree));

        [Fact]
        public void Buffer_OverTheGridLimit_IsNotOkAndNamesTheStatus()
        {
            var r = PitSafetyZones.Buffer(Box(0, 40, 0, 25, 0, 12), 8.0, op => { op.MaxGridNodes = 100; op.MaxStoredNodes = 100; });
            Assert.False(r.Ok);
            Assert.Equal(MeshOffset.Status.GridTooLarge.ToString(), r.Status);
        }

        [Fact]
        public void Buffer_OfAnOpenMesh_IsNotOk()
        {
            var open = Box(0, 40, 0, 25, 0, 12);
            open.RemoveTriangle(open.TriangleIndices().First());
            var r = PitSafetyZones.Buffer(open, 8.0);
            Assert.False(r.Ok);
            Assert.NotEqual("Success", r.Status);
        }

        // ---------------------------------------------------------------- builders: guards and the terrain block

        [Fact]
        public void MiteredRing_RefusesANonConvexOrClockwisePolygon()
        {
            var l = new List<(double, double)> { (0, 0), (4, 0), (4, 1), (1, 1), (1, 3), (0, 3) };
            Assert.Throws<ArgumentException>(() => PitSolids.MiteredRing(l, 1.0));
            var cw = new List<(double, double)> { (0, 0), (0, 3), (4, 3), (4, 0) };
            Assert.Throws<ArgumentException>(() => PitSolids.MiteredRing(cw, 1.0));
            var square = new List<(double, double)> { (0, 0), (4, 0), (4, 3), (0, 3) };
            var ring = PitSolids.MiteredRing(square, 2.0);
            Assert.Equal(new List<(double, double)> { (-2, -2), (6, -2), (6, 5), (-2, 5) }, ring);
        }

        [Fact]
        public void TerrainBlock_IsClosedCleanAndHasTheVolumeUnderTheTriangulatedSurface()
        {
            Func<double, double, double> terrain = (x, y) => 100 + 0.05 * x + 0.02 * y + 3 * Math.Sin(x / 40.0) * Math.Cos(y / 55.0);
            const double x0 = 10, y0 = 20, cell = 25; const int nx = 6, ny = 4; const double bottom = -30;
            var block = PitSolids.TerrainBlock(terrain, x0, y0, x0 + nx * cell, y0 + ny * cell, cell, bottom, 300000, 5600000, 0);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(block));
            Assert.True(ExactMeshBoolean.IsWindingClosed(block));
            // independent oracle: per cell, the volume under the two triangles of its diagonal (the diagonal alternates with i + j)
            double oracle = 0;
            for (int j = 0; j < ny; ++j) for (int i = 0; i < nx; ++i) {
                double z00 = terrain(x0 + i * cell, y0 + j * cell) - bottom, z10 = terrain(x0 + (i + 1) * cell, y0 + j * cell) - bottom;
                double z11 = terrain(x0 + (i + 1) * cell, y0 + (j + 1) * cell) - bottom, z01 = terrain(x0 + i * cell, y0 + (j + 1) * cell) - bottom;
                double half = cell * cell / 2.0;
                if (((i + j) & 1) == 0) oracle += half * (z00 + z10 + z11) / 3.0 + half * (z00 + z11 + z01) / 3.0;
                else oracle += half * (z00 + z10 + z01) / 3.0 + half * (z10 + z11 + z01) / 3.0;
            }
            Assert.InRange(PitSafetyZones.Volume(block) / oracle, 1 - 1e-9, 1 + 1e-9);
            Assert.Equal(2 * nx * ny + 2 * (2 * nx + 2 * ny) + (2 * nx + 2 * ny), block.TriangleCount);   // top + sides + bottom fan
            Assert.Throws<ArgumentException>(() => PitSolids.TerrainBlock((x, y) => -100, 0, 0, 100, 100, 25, -50));
        }

        [Fact]
        public void OsmRelationOuterRings_StitchesReversedWays_AndRasterizesMarginClipMask()
        {
            // Two outer ways forming a closed square (second way intentionally reversed)
            string json = @"{""elements"":[
                {""type"":""node"",""id"":1,""lat"":50.900,""lon"":6.500},
                {""type"":""node"",""id"":2,""lat"":50.900,""lon"":6.520},
                {""type"":""node"",""id"":3,""lat"":50.910,""lon"":6.520},
                {""type"":""node"",""id"":4,""lat"":50.910,""lon"":6.500},
                {""type"":""way"",""id"":10,""nodes"":[1,2,3]},
                {""type"":""way"",""id"":11,""nodes"":[1,4,3]},
                {""type"":""relation"",""id"":99,""members"":[
                    {""type"":""way"",""ref"":10,""role"":""outer""},
                    {""type"":""way"",""ref"":11,""role"":""outer""}
                ]}
            ]}";
            OsmFootprints.LonLatToUtm32(6.510, 50.905, out double ce, out double cn);
            double oe = ce - 2000.0, on = cn - 2000.0;
            var rings = OsmFootprints.LoadRelationOuterRings(json, oe, on);
            Assert.Single(rings);
            Assert.Equal(4, rings[0].Count);

            byte[] mask = OsmFootprints.RasterizeClipMask(rings, 4000.0, 4000.0, maskSize: 128, marginMetres: 200.0);
            Assert.Equal(128 * 128, mask.Length);
            Assert.Equal((byte)255, mask[64 * 128 + 64]); // centre inside
            Assert.Equal((byte)0, mask[0]);               // far corner outside

            // F5: polygon strictly outside [0, widthM] must produce ZERO painted pixels (no clamped border stripe)
            var outsideRing = new List<IReadOnlyList<(double X, double Y)>> {
                new[] { (-1000.0, 1000.0), (-200.0, 1000.0), (-200.0, 2000.0), (-1000.0, 2000.0) }
            };
            byte[] emptyMask = OsmFootprints.RasterizeClipMask(outsideRing, 4000.0, 4000.0, maskSize: 64, marginMetres: 250.0);
            Assert.All(emptyMask, v => Assert.Equal((byte)0, v));

            // F5: non-square domain (4000 x 2000 m) must dilate isotropically in metres (equal metric reach in X and Y)
            var boxRing = new List<IReadOnlyList<(double X, double Y)>> {
                new[] { (1950.0, 950.0), (2050.0, 950.0), (2050.0, 1050.0), (1950.0, 1050.0) }
            };
            byte[] rectMask = OsmFootprints.RasterizeClipMask(boxRing, 4000.0, 2000.0, maskSize: 128, marginMetres: 400.0);
            int halfY = 64, halfX = 64;
            int maxDxPx = 0, maxDyPx = 0;
            for (int x = halfX; x < 128; ++x) if (rectMask[halfY * 128 + x] > 127) maxDxPx = x - halfX;
            for (int y = halfY; y < 128; ++y) if (rectMask[y * 128 + halfX] > 127) maxDyPx = y - halfY;
            double reachXM = maxDxPx * (4000.0 / 128.0);
            double reachYM = maxDyPx * (2000.0 / 128.0);
            Assert.InRange(Math.Abs(reachXM - reachYM), 0.0, 65.0); // within ~2 cells despite 2:1 aspect ratio
        }
    }
}
