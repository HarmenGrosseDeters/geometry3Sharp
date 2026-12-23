using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using LigniteDesktop;
using Xunit;
using Xunit.Abstractions;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Issue 3000, part 2: adversarial cuts through the cut API on a procedural patch (the real-chunk runs are held, see the issue). Oracles: exact volume bookkeeping,
    /// clean closed chunk solids, seams bit for bit, no overhang columns, refused cuts change nothing. G3_FUZZ_CUTS sets the cuts per class (default 8).
    /// </summary>
    public class LigniteCutFuzzTests
    {
        readonly ITestOutputHelper _out;
        public LigniteCutFuzzTests(ITestOutputHelper o) { _out = o; }

        static int CutsPerClass => int.TryParse(Environment.GetEnvironmentVariable("G3_FUZZ_CUTS"), out int n) ? n : 8;
        static ulong Seed => ulong.TryParse(Environment.GetEnvironmentVariable("G3_FUZZ_SEED"), out ulong n) ? n : 20261217UL;
        internal static LignitePatchWorld World() => LignitePatchWorld.Build(1, 384, 288, 288, null);

        [Trait("Category", "Slow")]   // one sequence of 8 exact cuts with the full oracle after every cut on a 384 m patch; 4-5 s per class, up to 8 s
        [Theory]
        [InlineData(CutClass.Random)]
        [InlineData(CutClass.Coplanar)]
        [InlineData(CutClass.Grazing)]
        [InlineData(CutClass.Seam)]
        [InlineData(CutClass.Degenerate)]
        [InlineData(CutClass.Huge)]
        public void Sequence_KeepsEveryInvariant(CutClass cls)
        {
            var w = World();
            int n = cls == CutClass.Huge ? Math.Min(3, CutsPerClass) : CutsPerClass;
            int bad = 0, refused = 0, exact = 0;
            foreach (var c in LigniteCutFuzz.Sequence(cls, Seed, n, w)) {
                var verdict = LigniteCutOracle.Run(w.Store, w.FA.Apply(c));
                if (verdict.Record != null && verdict.Record.Refused) ++refused; else if (verdict.Record != null && verdict.Record.UsedMode == DigMode.ExactBoolean) ++exact;
                if (!verdict.Ok) {
                    ++bad; _out.WriteLine(verdict.ToString());
                }
            }
            _out.WriteLine($"{cls}: {n} cuts, {exact} exact, {refused} refused, {bad} with violations; seed {Seed}");
            Assert.Equal(0, bad);
        }

        internal static LigniteCut SeamFaceCut(LignitePatchWorld w, double offset)
        {
            double v = 22 * 16 + 0.5 + offset;
            return w.FA.Apply(new LigniteCut("seam-face", 20 * 16 + 0.75, v, Math.PI / 2, Math.PI / 2, Math.PI / 2, 3, 20, LigniteCutFuzz.GroundAt(w, 20 * 16 + 0.75, v) - 4, 10, 1.0));
        }

        // #3003 defect 1 (owner decision 2026-12-17): a cutter face exactly in a chunk seam plane leaves a one-sided wall (the chunk that is not cut keeps its wall, which now faces the
        // void). The seam comparison accepts it when the larger side's wall is unchanged by the cut, the smaller side's vertices lie in it and the cutter has a face in that plane.
        [Fact]
        public void CutterFaceOnSeamPlane_IsExact_AndAgreesWithTheIndependentDifference()
        {
            var w0 = World(); var before = w0.Store;
            var s = before.Clone(); s.DigMode = DigMode.ExactBoolean;
            var cs = SeamFaceCut(w0, 0.0);
            s.Carve(cs.Px, cs.Py, cs.Axis, cs.Lo, cs.Hi, cs.RIn, cs.ROut, cs.FloorZ, cs.Window, cs.TanB, out _);
            var rec = s.DigLog[^1];
            Assert.False(rec.FellBack, rec.Reason);
            Assert.Equal(DigMode.ExactBoolean, rec.UsedMode);
            Assert.True(rec.OneSidedWalls >= 3, "the cut leaves one-sided walls on the seam planes");
            Assert.Null(LigniteCutOracle.CheckIndependent(s, (x, y) => before.CellHeight(x, y), cs, rec.ExactRemovedM3));
        }

        // #3003, #2904: the first cut lays a wall open in the seam plane, the second takes a part of that wall and of the ground on both sides of the seam. Rule (2c) accepts it; without the
        // rule it fell back to the grid. The surface of the ground is closed but for the wall that the two cuts laid open
        [Theory]
        [InlineData(true)]
        [InlineData(false)]
        public void ACutThroughAWallThatAnEarlierCutLaidOpen_IsExact(bool rule)
        {
            var w = World();
            w.Store.EnsureExactWorld().AcceptCutOpenWallForTests = rule;
            var first = SeamFaceCut(w, 0.0);
            var second = w.FA.Apply(new LigniteCut("seam-again", 20 * 16 + 2.75, 22 * 16 + 0.25, 0.3, 0.7, 0.8, 2, 11, LigniteCutFuzz.GroundAt(w, 20 * 16 + 0.75, 22 * 16 + 0.5) - 3, 9, 1.0));
            var cutters = new DMesh3();
            var verdict = LigniteCutOracle.Run(w.Store, first);
            Assert.True(verdict.Ok, verdict.ToString());
            new MeshEditor(cutters).AppendMesh(LigniteSurfaceClosure.CutterOf(w.Store, verdict.Record));
            verdict = LigniteCutOracle.Run(w.Store, second);
            Assert.False(verdict.Record.Refused, verdict.ToString());
            Assert.Equal(!rule, verdict.Record.FellBack);
            if (!rule) { Assert.Contains("seam mismatch", verdict.Record.Reason); return; }
            Assert.True(verdict.Ok, verdict.ToString());
            Assert.Equal(DigMode.ExactBoolean, verdict.Record.UsedMode);
            new MeshEditor(cutters).AppendMesh(LigniteSurfaceClosure.CutterOf(w.Store, verdict.Record));
            Assert.Null(LigniteSurfaceClosure.Check(w.Store, LigniteCutOracle.RegionOf(w.Store, second), cutters));
        }

        // #3415: the second cut takes a sheet of ground off a face, thinner than the distance of the booking's columns. It was booked as nothing (or too much), without a warning
        [Theory]
        [InlineData(0.3)]       // no column of the 1 m cells meets it, the 4 x 4 columns do
        [InlineData(0.9)]       // the 1 m columns count it as a full metre or not at all
        [InlineData(0.01)]      // thinner than the distance of the 4 x 4 columns: booked at the centroid
        [InlineData(1e-3)]
        public void AThinSheet_IsBookedWithItsExactVolume(double thickness)
        {
            var w = World();
            foreach (double at in new[] { 0.0, -0.37 }) {      // (on the chunk seam, and beside it)
                DgmTileStore s = w.Store.Clone(); s.DigMode = DigMode.ExactBoolean;
                LigniteCut first = SeamFaceCut(w, at), second = SeamFaceCut(w, at - thickness).With(floorZ: first.FloorZ);
                foreach (LigniteCut c in new[] { first, second }) {
                    double classes = s.RemovedByClass.Sum(), excavated = s.ExcavatedM3;
                    s.Carve(c.Px, c.Py, c.Axis, c.Lo, c.Hi, c.RIn, c.ROut, c.FloorZ, c.Window, c.TanB, out double removed);
                    DigCutRecord r = s.DigLog[^1];
                    Assert.True(r.UsedMode == DigMode.ExactBoolean && !r.Refused && !r.FellBack, r.Reason);
                    Assert.True(r.ExactRemovedM3 > 20 * thickness, $"{r.ExactRemovedM3}");
                    double tol = 1e-9 * r.ExactRemovedM3 + 1e-4;
                    Assert.InRange(r.BookedM3, r.ExactRemovedM3 - tol, r.ExactRemovedM3 + tol);
                    Assert.InRange(removed, r.ExactRemovedM3 - tol, r.ExactRemovedM3 + tol);
                    Assert.InRange(s.ExcavatedM3 - excavated, r.ExactRemovedM3 - tol, r.ExactRemovedM3 + tol);
                    Assert.InRange(s.RemovedByClass.Sum() - classes, r.ExactRemovedM3 - 1e-6 * r.ExactRemovedM3 - tol, r.ExactRemovedM3 + 1e-6 * r.ExactRemovedM3 + tol);
                }
            }
        }

        const double SheetX0 = 7104.5, SheetY0 = 5600.5, SheetBottom = -300, SheetTop = 100;

        // a box about the point at, turned by the angle about z, with the lengths along its own axes and a top that rises by slope along the first of them
        static DMesh3 SheetBox(Vector3d at, double angle, double length, double width, double height, double slope = 0)
        {
            var g = new TrivialBox3Generator { Box = new Box3d(Vector3d.Zero, 0.5 * new Vector3d(length, width, height)) }; g.Generate(); DMesh3 m = g.MakeDMesh();
            double c = Math.Cos(angle), s = Math.Sin(angle);
            foreach (int v in m.VertexIndices().ToList()) {
                Vector3d p = m.GetVertex(v);
                if (p.z > 0) p.z += slope * p.x;
                m.SetVertex(v, at + new Vector3d(c * p.x - s * p.y, s * p.x + c * p.y, p.z));
            }
            if (ExactDigWorld.SignedVolume(m) < 0) m.ReverseOrientation();
            return m;
        }

        static DMesh3 SheetChunk(double width)
        {
            return SheetBox(new Vector3d(SheetX0 + width / 2, SheetY0 + 8, 0.5 * (SheetBottom + SheetTop)), 0, width, 16, SheetTop - SheetBottom);
        }

        // the columns book the exact volume, and as much of it above every height as was removed there
        static void AssertBooksByHeight(DMesh3 before, DMesh3 after, double volume, Func<double, double> removedAbove)
        {
            var (columns, area) = ExactDigWorld.RemovedColumns(before, after, new List<(double, double, double, double)>(), volume);
            Assert.InRange(columns.Sum(c => c.zTop - c.zBot) * area, volume * (1 - 1e-12), volume * (1 + 1e-12));
            for (double z = SheetBottom + 0.1; z < SheetTop + 20; z += 3.7) {
                double booked = columns.Sum(c => Math.Max(0, c.zTop - Math.Max(z, c.zBot))) * area, step = removedAbove(z - ExactDigWorld.ProfileStepM) - removedAbove(z + ExactDigWorld.ProfileStepM);
                Assert.InRange(booked, removedAbove(z) - step - 1e-6 * volume, removedAbove(z) + step + 1e-6 * volume);
            }
        }

        // the columns of a sheet taken off a 16 m chunk, far from the origin: they lie in the sheet and reach over its whole height, so that every layer gets its share
        [Theory]
        [InlineData(0.3, 0)]        // missed by the 1 m columns
        [InlineData(0.3, 1.0)]      // the 1 m columns count it as a full metre
        [InlineData(0.8, 0.8)]      // the 1 m columns are near enough: they are kept, scaled
        [InlineData(0.01, 0)]
        [InlineData(1e-4, 0)]
        public void RemovedColumns_LieInTheSheet_AndStandForItsVolume(double thickness, double coarseWidth)
        {
            DMesh3 before = SheetChunk(16), after = SheetChunk(16 - thickness);
            double volume = ExactDigWorld.SignedVolume(before) - ExactDigWorld.SignedVolume(after);
            var coarse = coarseWidth == 0 ? new List<(double, double, double, double)>()
                : Enumerable.Range(0, 16).Select(i => (SheetX0 + 16 - 0.1, SheetY0 + i + 0.3, SheetTop, coarseWidth == 1.0 ? SheetBottom : SheetTop - 1)).ToList();
            var (columns, area) = ExactDigWorld.RemovedColumns(before, after, coarse, coarseWidth == 0.8 ? 14.0 : volume);
            if (coarseWidth == 0.8) { Assert.Same(coarse, columns); Assert.Equal(14.0 / 16, area, 12); return; }
            Assert.Equal(volume, columns.Sum(c => c.zTop - c.zBot) * area, 8);
            Assert.InRange(columns.Max(c => c.zTop), SheetTop - 1e-3, SheetTop + 1e-3);
            Assert.InRange(columns.Min(c => c.zBot), SheetBottom - 1e-3, SheetBottom + 1e-3);
            foreach (var (x, y, _, _) in columns) {
                Assert.InRange(x, SheetX0 + 16 - thickness - 1e-3, SheetX0 + 16 + 1e-3);
            }
            // (a quarter of the volume in the middle of each 4 m tile)
            Assert.Equal(new[] { 2.0, 6.0, 10.0, 14.0 }, columns.Select(c => Math.Round(c.y - SheetY0, 2)).Distinct().OrderBy(y => y));
            foreach (var tile in columns.GroupBy(c => Math.Round(c.y - SheetY0, 2))) Assert.Equal(volume / 4, tile.Sum(c => c.zTop - c.zBot) * area, 7);
            AssertBooksByHeight(before, after, volume, z => volume * Math.Clamp((SheetTop - z) / (SheetTop - SheetBottom), 0, 1));
            Assert.Empty(ExactDigWorld.RemovedColumns(before, before, coarse, 0).columns);
            Assert.Empty(ExactDigWorld.RemovedColumns(before, before, coarse, -1e-3).columns);
        }

        // sheets of 1 mm to 0.3 m at random angles and places, with a level and with a sloping top: samples at fixed places miss many of them (review of #3458). Every height gets its volume
        [Fact]
        public void RemovedColumns_SheetsAtRandomAngles_EveryHeightGetsItsVolume()
        {
            var rnd = new Random(3458);
            for (int k = 0; k < 200; ++k) {
                double length = new[] { 1.0, 4.0, 11.0 }[k % 3], thickness = new[] { 0.001, 0.02, 0.06, 0.12, 0.3 }[k % 5], height = 5 + 90 * rnd.NextDouble(), angle = Math.PI * rnd.NextDouble();
                double slope = k % 2 == 0 ? 0 : 0.7 * (2 * rnd.NextDouble() - 1);
                var at = new Vector3d(SheetX0 + 8 + 2 * rnd.NextDouble(), SheetY0 + 8 - 2 * rnd.NextDouble(), 20 * rnd.NextDouble() - 100);
                DMesh3 after = SheetBox(new Vector3d(SheetX0 + 8, SheetY0 + 8, SheetBottom + 5), 0, 16, 16, 10), before = new DMesh3(after);
                new MeshEditor(before).AppendMesh(SheetBox(at, angle, length, thickness, height, slope));
                // (above z: the part of the length whose top is above z, up to there; summed in 2,000 slices)
                double Above(double z) {
                    double sum = 0;
                    for (int i = 0; i < 2000; ++i) sum += Math.Max(0, at.z + height / 2 + slope * length * ((i + 0.5) / 2000 - 0.5) - Math.Max(z, at.z - height / 2));
                    return sum / 2000 * length * thickness;
                }
                AssertBooksByHeight(before, after, length * thickness * height, Above);
                // (and in the sheet itself)
                var (columns, area) = ExactDigWorld.RemovedColumns(before, after, new List<(double, double, double, double)>(), length * thickness * height);
                Vector2d along = new Vector2d(Math.Cos(angle), Math.Sin(angle));
                double outside = columns.Where(c => { var d = new Vector2d(c.x - at.x, c.y - at.y); return Math.Abs(d.Dot(along)) > length / 2 + 1e-3 || Math.Abs(d.Dot(along.Perp)) > thickness / 2 + 1e-3; }).Sum(c => c.zTop - c.zBot) * area;
                Assert.InRange(outside, 0, 1e-6 * length * thickness * height);
            }
        }

        // a layer border that rises by 10 % along a sheet of 16 m and leaves it in the middle: half of the sheet has none of the upper layer, the other half up to 0.8 m
        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void RemovedColumns_ABorderThatDipsAlongTheSheet_IsReadPerTile(bool alongX)
        {
            const double thickness = 0.4;
            var chunk = new Vector3d(SheetX0 + 8, SheetY0 + 8, 0.5 * (SheetBottom + SheetTop));
            DMesh3 before = SheetBox(chunk, 0, 16, 16, SheetTop - SheetBottom);
            DMesh3 after = alongX ? SheetBox(chunk - new Vector3d(0, thickness / 2, 0), 0, 16, 16 - thickness, SheetTop - SheetBottom) : SheetBox(chunk - new Vector3d(thickness / 2, 0, 0), 0, 16 - thickness, 16, SheetTop - SheetBottom);
            var (columns, area) = ExactDigWorld.RemovedColumns(before, after, new List<(double, double, double, double)>(), 16 * thickness * (SheetTop - SheetBottom));
            double upper = columns.Sum(c => Math.Max(0, c.zTop - Math.Max(c.zBot, SheetTop + 0.1 * (alongX ? c.x - chunk.x : c.y - chunk.y)))) * area;
            Assert.InRange(upper, 0.9 * 0.2 * 16 * thickness, 1.1 * 0.2 * 16 * thickness);
        }

        // ground that the cut left alone but that got other triangles, sloping, does not count: its parts cancel
        [Fact]
        public void VolumeAbove_IsTheSameForAnotherTriangulation()
        {
            DMesh3 m = SheetBox(new Vector3d(SheetX0 + 8, SheetY0 + 8, 0), 0.3, 16, 16, 40, 0.4), split = new DMesh3(m);
            var rnd = new Random(1);
            for (int k = 0; k < 60; ++k) {
                var tris = split.TriangleIndices().ToList();
                Assert.Equal(MeshResult.Ok, split.PokeTriangle(tris[rnd.Next(tris.Count)], out _));
            }
            // (the sum over the tiles; the tiles alone agree too)
            var o = new Vector3d(m.CachedBounds.Min.x, m.CachedBounds.Min.y, -30);
            double[] Total(DMesh3 mesh) { double[] tiles = ExactDigWorld.VolumeAbove(mesh, o, 5, 6, 300).above; return Enumerable.Range(0, 300).Select(k => Enumerable.Range(0, 30).Sum(tile => tiles[tile * 300 + k])).ToArray(); }
            double[] one = ExactDigWorld.VolumeAbove(m, o, 5, 6, 300).above, other = ExactDigWorld.VolumeAbove(split, o, 5, 6, 300).above;
            for (int k = 0; k < one.Length; ++k) Assert.InRange(one[k] - other[k], -1e-8, 1e-8);
            double[] a = Total(m), b = Total(split);
            Assert.Equal(ExactDigWorld.SignedVolume(m), a[0], 6);
            Assert.Equal(0, a[299]);
            for (int k = 0; k < 300; ++k) Assert.InRange(a[k] - b[k], -1e-8, 1e-8);
        }

        // CONSTRUCTED STATE, not reachable by real cuts: the speculative context's overlay holds lower ground along the cutter's in-plane face than the chunks that were built before it. The
        // one-sided rule's ground read (condition 3) must go through the overlay, like every other read of the preparation (a direct read of the store, or a read that ignores the overlay,
        // would still see the unlowered ground, find the face and accept the wall). Control: without the lowered row the same cut reaches the rule.
        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void SpeculativeSeamPlaneCut_GroundOfTheOneSidedRule_IsReadThroughTheOverlay(bool lowerTheFaceRowInTheOverlay)
        {
            var w = World();
            var cut = SeamFaceCut(w, 0.0);
            var spec = w.Store.Clone(); spec.DigMode = DigMode.ExactBoolean;
            var world = spec.EnsureExactWorld();
            var ctx = new ExactDigWorld.ParallelCutContext(spec, world);
            var built = new System.Collections.Generic.Dictionary<long, ExactDigWorld.Chunk>();
            int c = ExactDigWorld.ChunkCells;
            for (int cy = (int)((cut.Py - 4) / c); cy <= (int)((cut.Py + 4) / c); ++cy)
                for (int cx = (int)((cut.Px - cut.ROut - 4) / c); cx <= (int)((cut.Px + cut.ROut + 4) / c); ++cx) ctx.GetOrBuildLocal(cx, cy, built);   // chunks built from the unlowered cells
            if (lowerTheFaceRowInTheOverlay) {
                int gy = (int)Math.Floor(cut.Py - 0.5), gx0 = Math.Max(0, (int)(cut.Px - cut.ROut - 210)), gx1 = (int)(cut.Px + cut.ROut + 210);
                double span = spec.ZMax - spec.ZMin;
                for (int gx = gx0; gx <= gx1; ++gx) ctx.ApplyLocalCutHeight(gx, gy, spec.ZMin + 1.0, span);
            }
            var prep = world.PrepareCut(ctx, cut.Px, cut.Py, cut.Axis, cut.Lo, cut.Hi, cut.RIn, cut.ROut, cut.FloorZ, cut.Window, cut.TanB);
            if (lowerTheFaceRowInTheOverlay) Assert.Equal(0, prep.Record.OneSidedWalls);
            else { Assert.True(prep.Succeeded, prep.Record?.Reason); Assert.True(prep.Record.OneSidedWalls > 0, "control: the case reaches the rule"); }
        }

        // Serial against speculative: the cutter-face-in-plane cut (B) prepared ahead; with an earlier cut (A) inside B's work chunks the chunk guard rejects the prepared B (this does not exercise the
        // ground read of the one-sided rule, the overlay test above does); in both cases B equals the serial cut bit for bit, one-sided walls included.
        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void SpeculativeSeamPlaneCut_EqualsTheSerialCut_WhetherOrNotAnEarlierCutChangedItsReads(bool earlierCut)
        {
            var w = World();
            var cut = SeamFaceCut(w, 0.0);
            var reference = w.Store.Clone(); reference.DigMode = DigMode.ExactBoolean;
            var spec = w.Store.Clone(); spec.DigMode = DigMode.ExactBoolean;
            reference.EnsureExactWorld(); var world = spec.EnsureExactWorld();
            var ctx = new ExactDigWorld.ParallelCutContext(spec, world);
            var prep = world.PrepareCut(ctx, cut.Px, cut.Py, cut.Axis, cut.Lo, cut.Hi, cut.RIn, cut.ROut, cut.FloorZ, cut.Window, cut.TanB);
            Assert.True(prep.Succeeded, prep.Record?.Reason);
            world.OfferSpeculativeCut(prep);
            if (earlierCut)   // A: a small cut inside B's footprint, on both stores
                foreach (var st in new[] { reference, spec }) st.Carve(cut.Px + 8, cut.Py + 6, 0.0, 0.3, 0.3, 0.0, 4.0, cut.FloorZ + 2, 6.0, 1.0, out _);
            reference.Carve(cut.Px, cut.Py, cut.Axis, cut.Lo, cut.Hi, cut.RIn, cut.ROut, cut.FloorZ, cut.Window, cut.TanB, out double removedRef);
            spec.Carve(cut.Px, cut.Py, cut.Axis, cut.Lo, cut.Hi, cut.RIn, cut.ROut, cut.FloorZ, cut.Window, cut.TanB, out double removedSpec);
            world.ClearSpeculativeCuts();
            Assert.Equal(earlierCut ? 0 : 1, world.SpeculativeCutsUsed);
            DigCutRecord r = reference.DigLog[^1], s = spec.DigLog[^1];
            Assert.Equal(BitConverter.DoubleToInt64Bits(removedRef), BitConverter.DoubleToInt64Bits(removedSpec));
            Assert.Equal(r.FellBack, s.FellBack);
            Assert.Equal(r.SeamMismatches, s.SeamMismatches);
            Assert.Equal(r.OneSidedWalls, s.OneSidedWalls);
            Assert.Equal(r.TrisAfter, s.TrisAfter);
            if (!earlierCut) Assert.True(r.OneSidedWalls > 0, "the case must reach the one-sided rule");
            Assert.Equal(reference.ExactWorld.TotalTriangles, spec.ExactWorld.TotalTriangles);
        }

        // switching the rule off gives back the old behaviour (the fall-back), so the test above sees the rule and nothing else
        [Fact]
        public void CutterFaceOnSeamPlane_FallsBackWithoutTheRule()
        {
            var w = World();
            w.Store.EnsureExactWorld().AcceptOneSidedSeamWall = false;   // this world only
            var verdict = LigniteCutOracle.Run(w.Store, SeamFaceCut(w, 0.0));
            Assert.True(verdict.Record.FellBack);
            Assert.Contains("seam mismatch", verdict.Record.Reason);
        }

        // a cutter face beside the seam plane by less than the seam snap (1e-6 m), on either side, is put on the plane: the cut of the plane itself, bit for bit (#3003). Before that the
        // snap pressed a pocket or a sheet of that thickness onto the seam: crossings or a seam mismatch, and the cut fell back to the grid
        [Theory]
        [InlineData(-1e-12)]
        [InlineData(1e-12)]
        [InlineData(-1e-9)]
        [InlineData(1e-9)]
        [InlineData(-9.5e-7)]
        [InlineData(9.5e-7)]
        public void CutterFaceBesideTheSeamPlane_WithinTheSnap_IsTheCutOnThePlane(double offset)
        {
            LignitePatchWorld w = World(), on = World();
            var verdict = LigniteCutOracle.Run(w.Store, SeamFaceCut(w, offset));
            var reference = LigniteCutOracle.Run(on.Store, SeamFaceCut(on, 0.0));
            Assert.False(verdict.Record.FellBack, verdict.Record.Reason);
            Assert.Equal(DigMode.ExactBoolean, verdict.Record.UsedMode);
            Assert.Equal(reference.Record.Py, verdict.Record.Py);
            Assert.Equal(reference.Record.OneSidedWalls, verdict.Record.OneSidedWalls);
            Assert.Equal(reference.Record.TrisAfter, verdict.Record.TrisAfter);
            Assert.Equal(BitConverter.DoubleToInt64Bits(reference.Record.ExactRemovedM3), BitConverter.DoubleToInt64Bits(verdict.Record.ExactRemovedM3));
            Assert.Equal(on.Store.ExactWorld.TotalTriangles, w.Store.ExactWorld.TotalTriangles);
        }

        [Fact]
        public void SeamCoordinate_MovesOnlyWithinTheSnap()
        {
            double plane = 22 * ExactDigWorld.ChunkCells + 0.5;
            foreach (double d in new[] { 0.0, 1e-12, 1e-9, 9.9e-7 })
                foreach (double p in new[] { plane + d, plane - d }) Assert.Equal(plane, ExactDigWorld.SeamCoordinate(p));
            Assert.Equal(0.5, ExactDigWorld.SeamCoordinate(0.5 - 1e-9));
            foreach (double p in new[] { plane + 1.1e-6, plane - 1.1e-6, plane + 1, plane + ExactDigWorld.ChunkCells / 2.0, -0.25, 1e300 })
                Assert.Equal(BitConverter.DoubleToInt64Bits(p), BitConverter.DoubleToInt64Bits(ExactDigWorld.SeamCoordinate(p)));
            Assert.True(double.IsNaN(ExactDigWorld.SeamCoordinate(double.NaN)));
        }

        // the independent check (no use of the cut's own Boolean): ground before minus ground after, by SurveyReconciliation's Booleans and its prism reference
        [Trait("Category", "Slow")]   // five cuts, each followed by the two Booleans of the reconciliation on 4-12 chunks; 6 s
        [Theory]
        [InlineData(CutClass.Random)]
        [InlineData(CutClass.Seam)]
        [InlineData(CutClass.Grazing)]
        public void FreshWorldCut_VolumeAgreesWithTheIndependentDifference(CutClass cls)
        {
            var w0 = World();
            var before = w0.Store;
            int checkedCuts = 0;
            foreach (var c in LigniteCutFuzz.Sequence(cls, Seed + 1, Math.Min(5, CutsPerClass), w0)) {
                var s = before.Clone();
                s.DigMode = DigMode.ExactBoolean;
                var cs = w0.FA.Apply(c);
                s.Carve(cs.Px, cs.Py, cs.Axis, cs.Lo, cs.Hi, cs.RIn, cs.ROut, cs.FloorZ, cs.Window, cs.TanB, out _);
                var rec = s.DigLog[^1];
                if (rec.Refused || rec.UsedMode != DigMode.ExactBoolean) continue;
                string why = LigniteCutOracle.CheckIndependent(s, (x, y) => before.CellHeight(x, y), cs, rec.ExactRemovedM3);
                Assert.True(why == null, c + ": " + why);
                ++checkedCuts;
            }
            _out.WriteLine($"{cls}: {checkedCuts} cuts checked independently");
        }

        // canaries: the oracles must see seeded defects, or a clean run proves nothing
        [Fact]
        public void Canary_OraclesCatchSeededDefects()
        {
            var w = World();
            var c = w.FA.Apply(new LigniteCut("canary", 192.5, 192.5, 0.3, 1.2, 1.2, 3, 30, LigniteCutFuzz.GroundAt(w, 192.5, 192.5) - 8, 20, 1.0));
            var good = LigniteCutOracle.Run(w.Store, c);
            Assert.True(good.Ok, good.ToString());
            Assert.True(good.RemovedExact > 100, "the canary cut must remove material: " + good.RemovedExact);
            // 1: a volume claim off by 1e-6 relative
            var w2 = World();
            var bad = LigniteCutOracle.Run(w2.Store, c, tamperClaim: x => x * (1 + 1e-6));
            Assert.Contains(bad.Violations, s => s.StartsWith("volume bookkeeping", StringComparison.Ordinal));
            // 2: a seam vertex moved by 1e-3 m in one chunk
            var world = w.Store.EnsureExactWorld();
            var reg = LigniteCutOracle.RegionOf(w.Store, c);
            bool moved = false;
            for (int cy = reg.Item2; cy <= reg.Item4 && !moved; ++cy)
                for (int cx = reg.Item1; cx < reg.Item3 && !moved; ++cx) {
                    DMesh3 m = world.ChunkMesh(cx, cy);
                    double seam = (cx + 1) * ExactDigWorld.ChunkCells + 0.5;
                    var (verts, _) = ExactDigWorld.SeamFace(m, true, seam);
                    var top = verts.OrderByDescending(p => p.Item2).FirstOrDefault();
                    if (verts.Count < 4) continue;
                    foreach (int vid in m.VertexIndices()) {
                        var p = m.GetVertex(vid);
                        if (p.x == seam && p.y == top.Item1 && p.z == top.Item2) { m.SetVertex(vid, new Vector3d(p.x, p.y + 1e-3, p.z)); moved = true; break; }
                    }
                }
            Assert.True(moved, "no seam vertex found to move");
            Assert.Contains(LigniteCutOracle.CheckSolids(w.Store, reg), s => s.StartsWith("seam x", StringComparison.Ordinal));
            // 3: the mesh hash sees a 1e-12 change
            DMesh3 mm = world.ChunkMesh(reg.Item1, reg.Item2);
            ulong h = LigniteCutOracle.MeshHash(mm);
            int v0 = mm.VertexIndices().First();
            var q = mm.GetVertex(v0); mm.SetVertex(v0, new Vector3d(q.x, q.y, q.z + 1e-12));
            Assert.NotEqual(h, LigniteCutOracle.MeshHash(mm));
        }

        // the same cut twice removes nothing more and leaves every chunk as it was
        [Fact]
        public void RepeatedCut_IsIdempotent()
        {
            var w = World();
            int checkedCuts = 0, rebuilt = 0;
            foreach (var c in LigniteCutFuzz.Sequence(CutClass.Random, Seed + 2, 4, w)) {
                var cs = w.FA.Apply(c);
                var first = LigniteCutOracle.Run(w.Store, cs);
                if (first.Record == null || first.Record.Refused) continue;
                var reg = LigniteCutOracle.RegionOf(w.Store, cs);
                var h1 = new Dictionary<(int, int), DMesh3>(); LigniteCutOracle.RegionVolume(w.Store, reg, h1);
                var hash1 = h1.ToDictionary(kv => kv.Key, kv => LigniteCutOracle.MeshHash(kv.Value));
                var vol1 = h1.ToDictionary(kv => kv.Key, kv => ChunkVolume(w.Store, kv.Key, kv.Value));
                var second = LigniteCutOracle.Run(w.Store, cs);
                Assert.True(second.Ok, second.ToString());
                Assert.False(second.Record.Refused, "repeat refused: " + second);
                Assert.True(Math.Abs(second.RemovedExact) <= LigniteCutOracle.VolumeNoiseM3, $"second identical cut removed {second.RemovedExact:R} m3: {cs}");
                var h2 = new Dictionary<(int, int), DMesh3>(); LigniteCutOracle.RegionVolume(w.Store, reg, h2);
                foreach (var kv in h2) {
                    if (hash1[kv.Key] != LigniteCutOracle.MeshHash(kv.Value)) ++rebuilt;   // re-imprinting and re-rounding changes the mesh without changing the solid: counted, not a defect
                    Assert.True(Math.Abs(vol1[kv.Key] - ChunkVolume(w.Store, kv.Key, kv.Value)) <= LigniteCutOracle.VolumeNoiseM3, $"chunk {kv.Key} changed its volume by the repeated cut {cs}");
                }
                ++checkedCuts;
            }
            _out.WriteLine($"{checkedCuts} cuts repeated; {rebuilt} chunk meshes were not bit-identical afterwards");
            Assert.True(checkedCuts >= 2);
        }

        static double ChunkVolume(DgmTileStore store, (int, int) key, DMesh3 m)
        {
            store.EnsureExactWorld().ChunkRange(key.Item1, key.Item2, out int x0, out _, out int y0, out _);
            return SurveyReconciliation.Volume(m, x0 + 0.5, y0 + 0.5);
        }

        // two cuts far apart (disjoint chunks) give the same ground in either order, bit for bit
        [Fact]
        public void DisjointCuts_Commute()
        {
            var a = new LigniteCut("a", 100.5, 190.5, 0.2, 1.0, 1.0, 3, 25, 0, 14, 1.0);
            var b = new LigniteCut("b", 290.5, 190.5, 2.0, 1.0, 1.0, 3, 25, 0, 14, 1.0);
            ulong Final(bool aFirst)
            {
                var w = World();
                LigniteCut Fix(LigniteCut c) => w.FA.Apply(c.With(floorZ: LigniteCutFuzz.GroundAt(w, c.Px, c.Py) - 6));
                var ca = Fix(a); var cb = Fix(b);
                foreach (var c in aFirst ? new[] { ca, cb } : new[] { cb, ca }) { var v = LigniteCutOracle.Run(w.Store, c); Assert.True(v.Ok, v.ToString()); }
                ulong h = 0;
                var reg = (0, 0, w.Store.EnsureExactWorld().ChunksX - 1, w.Store.EnsureExactWorld().ChunksY - 1);
                var meshes = new Dictionary<(int, int), DMesh3>();
                for (int cy = 288 / 16; cy < (288 + 384) / 16; ++cy)
                    for (int cx = 288 / 16; cx < (288 + 384) / 16; ++cx) h += LigniteCutOracle.MeshHash(w.Store.EnsureExactWorld().ChunkMesh(cx, cy)) * (ulong)(cx * 131 + cy * 7 + 1);
                return h;
            }
            Assert.Equal(Final(true), Final(false));
        }
    }
}
