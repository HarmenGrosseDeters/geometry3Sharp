using System;
using System.Collections.Generic;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    // (#3894) The limit on the repair of missing surface counts the distances of the certificate and the patches of the check, too: at a tight tolerance they take
    // nearly all of the time (2 minutes on a plain box)
    public class MeshOffsetRepairWorkTests
    {
        const double Distance = 2, Cell = 0.5;

        static DMesh3 Box(double size = 1)
        {
            return new TrivialBox3Generator { Box = new Box3d(Vector3d.Zero, 0.5 * size * Vector3d.One), NoSharedVertices = false }.Generate().MakeDMesh();
        }

        static MeshOffset Run(DMesh3 m, double cells, long limit, bool parallel = true, double scale = 1, long work = -1, bool steps = true)
        {
            var o = new MeshOffset(m, scale * Distance) { FallbackToFinerCell = false, BandTolerance = scale * cells * Cell, MaxMissingRefineCells = limit, UseParallel = parallel, GradedRounds = steps };
            if (limit > 0 && limit < 100000) o.MissingWorkForTests = 128 * limit;      // (a quarter of what the limit gives, so that small boxes get there)
            if (work >= 0) o.MissingWorkForTests = work;
            Assert.True(o.Compute() || o.ResultStatus == MeshOffset.Status.LargePartMissing, o.ResultStatus.ToString());
            Assert.Equal("", MeshRobustRepair.NotCleanReason(o.Result, checkSelfIntersections: true) ?? "");
            return o;
        }

        static (string, int, long, long, double, double, bool) State(MeshOffset o, double scale = 1)
        {
            return (o.RefineRejectReason, o.MissingRefineFactor, o.MissingRefineCells, o.MissingWorkLeft, o.BandDeviation / scale, o.MissingBound / scale, o.SurfaceComplete);
        }

        // the cells of the first round are below the limit, but not its certificate: the result is that of the contour, which says what is missing
        [Fact]
        public void ATightTolerance_StopsInTheCertificate_WithTheResultBefore()
        {
            DMesh3 m = Box();
            const double Cells = 0.05;
            const long Limit = 4000;
            var plain = new MeshOffset(m, Distance) { FallbackToFinerCell = false, BandTolerance = Cells * Cell, RefineMissingSurface = false };
            Assert.True(plain.Compute());
            Assert.False(plain.SurfaceComplete);
            MeshOffset o = Run(m, Cells, Limit, work: 20000), all = Run(m, Cells, 300000);
            Assert.Equal(("", 2, true), (all.RefineRejectReason, all.MissingRefineFactor, all.SurfaceComplete));
            Assert.InRange(all.MissingRefineCells, 1, Limit);       // (counting cells alone it would fit)
            Assert.Equal(("work limit", 1, false, false), (o.RefineRejectReason, o.MissingRefineFactor, o.SurfaceComplete, o.BandCertified));
            Assert.Equal(0, o.MissingWorkLeft);
            Assert.Equal((plain.BandDeviation, plain.MissingBound, plain.MissingPoints), (o.BandDeviation, o.MissingBound, o.MissingPoints));
            Assert.Equal("", Invariance.Difference(plain.Result, o.Result));
            // the limit on the cells gives 512 distances for each
            var usual = new MeshOffset(m, Distance) { FallbackToFinerCell = false, MaxMissingRefineCells = 1000 };
            Assert.True(usual.Compute());
            Assert.Equal((0L, 512000L), (usual.MissingRefineCells, usual.MissingWorkLeft));
            // no limit: nothing is counted
            MeshOffset none = Run(m, 0.5, 0), most = Run(m, Cells, long.MaxValue);
            Assert.Equal((long.MaxValue, long.MaxValue), (none.MissingWorkLeft, most.MissingWorkLeft));
            Assert.Equal("", Invariance.Difference(all.Result, most.Result));
        }

        // The check of a round uses up what is left: that round is kept, and no other one starts. With more, the certificate of the next round runs into the limit: the same result
        [Fact]
        public void AfterTheCheckUsedItUp_NoRoundStarts()
        {
            DMesh3 m = Box();
            MeshOffset check = Run(m, 0.02, 60000, work: 1000000, steps: false), certificate = Run(m, 0.02, 60000, work: 1550000, steps: false);
            foreach (MeshOffset o in new[] { check, certificate })
                Assert.Equal(("work limit", 2, false, false), (o.RefineRejectReason, o.MissingRefineFactor, o.SurfaceComplete, o.BandCertified));
            Assert.True(check.MissingWorkLeft < 0);
            Assert.Equal(0, certificate.MissingWorkLeft);
            Assert.InRange(check.MissingRefineCells, 1, certificate.MissingRefineCells / 2);     // (the second round was not contoured)
            Assert.Equal((check.BandDeviation, check.MissingBound), (certificate.BandDeviation, certificate.MissingBound));
            Assert.Equal("", Invariance.Difference(check.Result, certificate.Result));
        }

        // a check that ends beyond the limit and proves all is no reason to refuse
        [Fact]
        public void AfterTheCheckUsedItUp_ACompleteResultStays()
        {
            MeshOffset proven = Run(Box(), 0.05, 8000, work: 300000);
            Assert.True(proven.MissingWorkLeft < 0);
            Assert.Equal(("", true, true), (proven.RefineRejectReason, proven.SurfaceComplete, proven.BandCertified));
        }

        // on one thread and several, at a second run (and scaled by powers of two, below) all is the same, also what is left of the work
        [Theory]
        [InlineData(0.05, 4000, 20000)]      // (in the first certificate)
        [InlineData(0.02, 60000, 1000000)]         // (in the check)
        public void TheLimit_StopsAtTheSamePlace_InEveryRun(double cells, long limit, long work)
        {
            DMesh3 m = Box();
            MeshOffset o = Run(m, cells, limit, work: work);
            var state = State(o);
            Assert.Equal("work limit", o.RefineRejectReason);
            DMesh3 first = o.Result;
            Assert.True(o.Compute());
            Assert.Equal(state, State(o));
            Assert.Equal("", Invariance.Difference(first, o.Result));
            MeshOffset serial = Run(m, cells, limit, parallel: false, work: work);
            Assert.Equal(state, State(serial));
            Assert.Equal("", Invariance.Difference(first, serial.Result));
        }

        [Theory]
        [InlineData(0.05, 4000, 20000)]      // (in the first certificate)
        [InlineData(0.02, 60000, 1000000)]         // (in the check)
        public void TheLimit_StopsAtTheSamePlace_ScaledByPowersOfTwo(double cells, long limit, long work)
        {
            DMesh3 m = Box();
            MeshOffset o = Run(m, cells, limit, work: work);
            foreach (Similarity s in new[] { Similarity.Pow2Small, Similarity.Pow2Large }) {
                MeshOffset t = Run(Invariance.Transformed(m, s), cells, limit, scale: s.Scale, work: work);
                Assert.Equal(State(o), State(t, s.Scale));
                Assert.Equal("", Invariance.Difference(o.Result, Invariance.MappedBack(t.Result, s)));
            }
        }

        // turned, moved and scaled the cells lie otherwise and need other work, but the limit holds and the result says what it is
        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void TheLimit_HoldsInEveryFrame(string frame)
        {
            Similarity s = Similarity.ByName(frame);
            MeshOffset o = Run(Invariance.Transformed(Box(), s), 0.05, 4000, scale: s.Scale, work: 20000);
            Assert.InRange(o.MissingRefineCells, 0, 4000);
            Assert.Equal(("work limit", false, 0L), (o.RefineRejectReason, o.SurfaceComplete, o.MissingWorkLeft));
        }

        // The certificate with exactly the distances it asks, and with one less, is the same on any number of threads: where all triangles pass, where 81 fail and pass
        // with more levels (0.11), where many fail and some of them are tightened, and where all do
        // (centreOnly: without the bound of a piece as a whole, which leaves fewer of them)
        [Theory]
        [InlineData(0.5, 0, 0, true)] [InlineData(0.11, 0, 0, true)] [InlineData(0.105, 100, 300, true)] [InlineData(0.08, 700, 900, true)] [InlineData(0.05, 1036, 1036, true)]
        [InlineData(0.105, 0, 0, false)] [InlineData(0.08, 1, 100, false)] [InlineData(0.05, 600, 700, false)]
        public void TheCertificate_StopsAtTheSameCount_OnOneThreadAndSeveral(double cells, int least, int most, bool centreOnly)
        {
            using var old = centreOnly ? new CentreBoundsOnly() : null;
            DMesh3 m = Box();
            var plain = new MeshOffset(m, Distance) { FallbackToFinerCell = false, CheckMissingSurface = false };
            Assert.True(plain.Compute());
            var tree = new DMeshAABBTree3(m, true);
            int n = plain.Result.TriangleCount;
            Func<long, bool, (double, int, long, bool)> run = (left, parallel) => {
                var work = new MeshOffset.BandWork { Left = left };
                double dev = MeshOffset.band_deviation(m, tree, plain.Result, Distance, cells * Cell, 4, parallel, out int unc, new List<int>(), 2, null, null, 0, work);
                return (dev, unc, work.Left, work.Over);
            };
            const long Much = 1L << 40;
            double free = MeshOffset.band_deviation(m, tree, plain.Result, Distance, cells * Cell, 4, false, out int bad, null, 2);
            Assert.InRange(bad, least, most);
            MeshOffset.BandEvaluationsForTests = MeshOffset.PieceBoundsForTests = 0;
            long asked = Much - run(Much, false).Item3;
            Assert.Equal(centreOnly || cells == 0.5, MeshOffset.PieceBoundsForTests == 0);
            Assert.Equal(MeshOffset.BandEvaluationsForTests + 4 * MeshOffset.PieceBoundsForTests, asked);       // (all of them, also those of the extra levels and of the tightening)
            foreach (bool parallel in new[] { false, true }) {
                Assert.Equal((free, bad, Much - asked, false), run(Much, parallel));
                Assert.Equal((free, bad, 0L, false), run(asked, parallel));
                foreach (long less in new[] { asked - 1, asked / 2, 0 })
                    Assert.Equal((double.PositiveInfinity, n, 0L, true), run(less, parallel));
            }
        }

        // parts of about 2 |d| thickness, which an inset loses in part: what is made again is only a part of the surface, repeated and joined, and at the thin ends with the finest cells
        static DMesh3 Lid(double length, double width, double slopeX, double slopeY, int turn, bool block = false)
        {
            DMesh3 m = new TrivialBox3Generator { Box = new Box3d(new AxisAlignedBox3d(0, 0, 0, length, width, 1)), NoSharedVertices = false }.Generate().MakeDMesh();
            foreach (int v in m.VertexIndices()) {
                Vector3d p = m.GetVertex(v);
                if (p.z > 0.5) m.SetVertex(v, new Vector3d(p.x, p.y, 0.5 + slopeX * (p.x - 1) + slopeY * (p.y - width / 2)));
            }
            if (block) MeshEditor.Append(m, new TrivialBox3Generator { Box = new Box3d(new AxisAlignedBox3d(4, -1, -1, 6, 1, 1)), NoSharedVertices = false }.Generate().MakeDMesh());
            MeshTransforms.Rotate(m, Vector3d.Zero, Quaterniond.AxisAngleD(new Vector3d(1, 2, 3).Normalized, turn));
            return m;
        }

        public static IEnumerable<object[]> Lids()
        {
            yield return new object[] { 1.5797709692641027, 1.1309211456826522, 0.14198283784183807, 0.02511861146666045, 6, false, 0.1, true };          // a repeated round
            yield return new object[] { 2.1634256900583515, 1.4252623993089715, 0.15970756937736064, 0.021677425774595433, 75, false, 0.125, true };      // with triangles that stay uncertified
            yield return new object[] { 2.0685458949620585, 1.482114138026775, 0.12957754486686435, 0.0622094485825903, 41, true, 0.1, true };             // beside a block that stays as it is
            yield return new object[] { 4, 1.5, 0.15, 0, 0, false, 0.125, true };                                                                         // a wedge: rounds at its tip
            yield return new object[] { 2.643295807365, 1.5366391302722688, 0.12455559917937759, 0.05040382698662758, 156, false, 0.125, true };           // where the finest round is made wider
            yield return new object[] { 1.5797709692641027, 1.1309211456826522, 0.14198283784183807, 0.02511861146666045, 6, false, 0.1, false };         // the whole grid each time
        }

        static MeshOffset Inset(DMesh3 m, double tolerance, bool local, bool repair, long work, bool parallel)
        {
            var o = new MeshOffset(m, -0.25) { FallbackToFinerCell = false, BandTolerance = 0.25 * tolerance, LocalRefinement = local, RefineMissingSurface = repair, MissingWorkForTests = work, UseParallel = parallel };
            Assert.True(o.Compute() || o.ResultStatus == MeshOffset.Status.LargePartMissing, o.ResultStatus.ToString());
            Assert.Equal("", MeshRobustRepair.NotCleanReason(o.Result, checkSelfIntersections: true) ?? "");
            return o;
        }

        // every distance and every patch of the repair is counted, in all of its rounds
        [Theory]
        [MemberData(nameof(Lids))]
        public void TheRepair_CountsAllItsWork(double length, double width, double slopeX, double slopeY, int turn, bool block, double tolerance, bool local)
        {
            DMesh3 m = Lid(length, width, slopeX, slopeY, turn, block);
            const long Much = 1L << 40;
            Func<bool, (MeshOffset, long)> counted = (repair) => {
                MeshOffset.BandEvaluationsForTests = MeshOffset.PieceBoundsForTests = MeshOffset.CoverPatchesForTests = 0;
                MeshOffset o = Inset(m, tolerance, local, repair, Much, false);
                return (o, MeshOffset.BandEvaluationsForTests + 4 * MeshOffset.PieceBoundsForTests + 4 * MeshOffset.CoverPatchesForTests);
            };
            var (plain, before) = counted(false);
            var (all, both) = counted(true);
            Assert.True(!plain.SurfaceComplete && all.SurfaceComplete && all.MissingRefineFactor > 1);
            Assert.Equal(both - before, Much - all.MissingWorkLeft);
        }

        // with less work than it takes the result is that of one of the rounds before, and says so
        [Theory]
        [MemberData(nameof(Lids))]
        public void TheRepair_StopsAnywhere(double length, double width, double slopeX, double slopeY, int turn, bool block, double tolerance, bool local)
        {
            DMesh3 m = Lid(length, width, slopeX, slopeY, turn, block);
            const long Much = 1L << 40;
            MeshOffset plain = Inset(m, tolerance, local, false, Much, true), all = Inset(m, tolerance, local, true, Much, true);
            long work = Much - all.MissingWorkLeft;
            foreach (int part in new[] { 0, 1, 5, 8 }) {
                MeshOffset o = Inset(m, tolerance, local, true, work * part / 8, true);
                if (part == 8) { Assert.Equal("", Invariance.Difference(all.Result, o.Result)); Assert.Equal(0, o.MissingWorkLeft); }
                Assert.True(o.MissingWorkLeft <= 0, $"{part}: {o.MissingWorkLeft}");
                Assert.True(o.SurfaceComplete || o.RefineRejectReason == "work limit", $"{part}: {o.RefineRejectReason}");
                Assert.InRange(o.MissingBound, all.MissingBound, plain.MissingBound);
                if (part == 0) Assert.Equal("", Invariance.Difference(plain.Result, o.Result));
            }
        }

        // the cells around uncertified triangles (RefineUncertified) are not a part of this repair: its limit does not stop them, not even with what a run before left of it
        [Fact]
        public void RefineUncertified_IsNotLimited()
        {
            DMesh3 m = Box(3);
            MeshTransforms.Rotate(m, Vector3d.Zero, Quaterniond.AxisAngleD(new Vector3d(1, 2, 3).Normalized, 53));
            var o = new MeshOffset(m, -0.4) { FallbackToFinerCell = false, RefineUncertified = true, ExtraCertifyDepth = 0, BandTolerance = 0.09 * 0.4, MissingWorkForTests = 0 };
            Assert.True(o.Compute());
            Assert.True(o.RefineRounds > 0 && o.LocalRounds >= o.RefineRounds);
            var first = (o.RefineRounds, o.BandDeviation, o.RefinedCells);
            DMesh3 result = o.Result;
            Assert.True(o.Compute());
            Assert.Equal(first, (o.RefineRounds, o.BandDeviation, o.RefinedCells));
            Assert.Equal("", Invariance.Difference(result, o.Result));
        }

        // the check of a repaired result gets the patches that are left, and is counted with four distances for each. Without a limit it is the check as ever
        [Fact]
        public void TheCheck_GetsWhatIsLeft()
        {
            // a result that lies 0.045 beside the faces, with a tolerance of 0.0625: its patches of half a cell have to be split
            const double H = 0.125, D = 0.5;
            DMesh3 m = Box(8), beside = Box(9);
            MeshTransforms.Translate(beside, 0.045 * Vector3d.One);
            var tree = new DMeshAABBTree3(m, true);
            Func<long, (MeshOffset.Cover, long)> run = (left) => {
                var o = new MeshOffset(m, D) { FallbackToFinerCell = false, missingWork = left < 0 ? null : new MeshOffset.BandWork { Left = left } };
                return (o.cover_again(m, tree, beside, D, H, 0.5 * H, null), o.MissingWorkLeft);
            };
            var (free, _) = run(-1);
            var (enough, rest) = run(1L << 40);
            var (cut, over) = run(4000);
            Assert.Equal((0, 0), (free.CappedBlocks, enough.CappedBlocks));
            Assert.Equal((free.Patches, free.Bound, free.Missing.Count), (enough.Patches, enough.Bound, enough.Missing.Count));
            Assert.Equal((1L << 40) - 4 * (enough.Patches + enough.ThinPatches), rest);
            Assert.True(cut.CappedBlocks > 0, $"{free.Patches}");
            Assert.True(over < 0);
            Assert.True(cut.Bound >= free.Largest && cut.Missing.Count > 0);
            // a patch counts as four distances, so a quarter as many patches are left
            long left = 2 * free.Patches;
            var (part, _) = run(left);
            Func<long, MeshOffset.Cover> most = (patches) => MeshOffset.cover_offset(m, tree, beside, D, H, 0.5 * H, true, () => false, mostPatches: patches);
            MeshOffset.Cover quarter = most(left / 4), all = most(left);
            Assert.True(quarter.Patches < all.Patches, $"{quarter.Patches} {all.Patches}");
            Assert.Equal((quarter.Patches, quarter.CappedBlocks, quarter.Bound), (part.Patches, part.CappedBlocks, part.Bound));
        }
    }
}
