using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    // (#2623) The tip of a wedge is thinner than any cell somewhere: RefineMissingSurface goes on at a sixteenth to a sixty-fourth of the cell there alone
    public class MeshOffsetTipsTests
    {
        const double Ad = 0.25, Width = 1.5;

        // a slab that gets thicker with the slope s, and is 2 Ad thick at x = 1: what an inset by Ad leaves is a wedge with its edge near x = 1
        static DMesh3 Slab(double s, int degrees)
        {
            DMesh3 m = new TrivialBox3Generator { Box = new Box3d(new AxisAlignedBox3d(0, 0, 0, 4, Width, 1)), NoSharedVertices = false }.Generate().MakeDMesh();
            foreach (int v in m.VertexIndices()) {
                Vector3d p = m.GetVertex(v);
                if (p.z > 0.5) m.SetVertex(v, new Vector3d(p.x, p.y, 2 * Ad + s * (p.x - 1)));
            }
            MeshTransforms.Rotate(m, Vector3d.Zero, Turn(degrees));
            return m;
        }
        static Quaterniond Turn(int degrees) => Quaterniond.AxisAngleD(new Vector3d(1, 2, 3).Normalized, degrees);

        static MeshOffset Run(DMesh3 m, double d, bool parallel = true)
        {
            var o = new MeshOffset(m, d) { RefineMissingSurface = true, UseParallel = parallel };
            Assert.True(o.Compute(), o.ResultStatus.ToString());
            return o;
        }

        // the edge of the wedge, from the planes: known without the library's own cover
        static double FarthestOfTheEdge(DMesh3 result, double s, int degrees)
        {
            double x = 1 + Ad * (Math.Sqrt(1 + s * s) - 1) / s, worst = 0;
            var tree = new DMeshAABBTree3(result, true);
            for (int i = 0; i <= 200; ++i) {
                Vector3d p = Turn(degrees) * new Vector3d(x, Ad + (Width - 2 * Ad) * i / 200, Ad);
                tree.FindNearestTriangle(p, out double sq);
                worst = Math.Max(worst, Math.Sqrt(sq));
            }
            return worst;
        }

        [Theory]
        [InlineData(0.2, 0)]
        [InlineData(0.15, 0)]
        [InlineData(0.15, 20)]
        [InlineData(0.1, 0)]
        [InlineData(0.07, 0)]
        public void TheTipOfAWedge_IsComplete(double s, int degrees)
        {
            DMesh3 m = Slab(s, degrees);
            MeshOffset o = Run(m, -Ad);
            Assert.True(o.SurfaceComplete && o.BandCertified, $"{o.RefineRejectReason} {o.MissingBound}");
            Assert.True(o.MissingRefineFactor > 8, o.MissingRefineFactor.ToString());      // (without it the tip is still missing)
            Assert.Equal("", MeshRobustRepair.NotCleanReason(o.Result, checkSelfIntersections: true) ?? "");
            double h = o.UsedCellSize, tol = 0.5 * h;
            // the thinnest part counts from 0.02 h on: 0.02 h / s of the wedge's length may be left out
            Assert.InRange(FarthestOfTheEdge(o.Result, s, degrees), 0, tol + 0.02 * h / s);
            // every patch again, not only those near the last round
            MeshOffset.Cover all = MeshOffset.cover_offset(m, new DMeshAABBTree3(m, true), o.Result, -Ad, h, tol * (1 + 1e-9), true, () => false);
            Assert.True(all.Bound <= tol * (1 + 1e-9), $"{all.Bound / h} {all.Missing.Count} {all.Open.Count}");
            double band = MeshOffset.band_deviation(m, new DMeshAABBTree3(m, true), o.Result, -Ad, tol, 6, true, out int unc);
            Assert.InRange(band, 0.9 * o.BandDeviation, o.BandDeviation * (1 + 1e-9));
            Assert.Equal(o.UncertifiedTriangles, unc);
        }

        [Fact]
        public void TheTip_IsTheSame_InSerial_Again_AndAtOtherScales()
        {
            DMesh3 m = Slab(0.15, 0);
            MeshOffset o = Run(m, -Ad);
            var first = new DMesh3(o.Result);
            Assert.Equal(16, o.MissingRefineFactor);
            Assert.True(o.Compute());
            Assert.Equal("", Invariance.Difference(first, o.Result));
            Assert.Equal("", Invariance.Difference(first, Run(m, -Ad, parallel: false).Result));
            foreach (Similarity s in new[] { Similarity.Pow2Small, Similarity.Pow2Large })
                Assert.Equal("", Invariance.Difference(first, Invariance.MappedBack(Run(Invariance.Transformed(m, s), s.ApplyLength(-Ad)).Result, s)));
        }

        [Fact]
        public void TheTip_IsComplete_InEveryFrame()
        {
            DMesh3 m = Slab(0.15, 0);
            foreach (Similarity s in Similarity.All()) {
                MeshOffset o = Run(Invariance.Transformed(m, s), s.ApplyLength(-Ad));
                Assert.True(o.SurfaceComplete && o.BandCertified, $"{s.Name}: {o.RefineRejectReason} {o.MissingBound}");
                Assert.Equal("", MeshRobustRepair.NotCleanReason(o.Result, checkSelfIntersections: true) ?? "");
            }
        }

        // cells of the finest round are 8 to one of the grid along each axis: those of the grid within the margin, without the known ones
        [Theory]
        [InlineData(6, 27)]
        [InlineData(3, 1)]
        [InlineData(4, 8)]
        public void Outside_GivesTheCellsOfTheGridWithinTheMargin(int margin, int expected)
        {
            var cells = new List<Vector3i> { new Vector3i(83, 83, 83) };      // (cell 10 of the grid, 3 from its lower and 4 from its upper side)
            var all = MeshOffset.outside(cells, margin, new HashSet<Vector3i>());
            Assert.Equal(expected, all.Count);
            Assert.Contains(new Vector3i(10, 10, 10), all);
            Assert.Equal(expected - 1, MeshOffset.outside(cells, margin, new HashSet<Vector3i> { new Vector3i(10, 10, 10) }).Count);
            Assert.All(MeshOffset.outside(new List<Vector3i> { new Vector3i(1, 1, 1) }, margin, new HashSet<Vector3i>()), c => Assert.True(c.x >= 0 && c.y >= 0 && c.z >= 0));
        }

        // a patch at a vertex of the input is up to a whole cell of the first grid wide (1.5 tolerances if that is more): such a patch beside the replaced triangles is tested again
        [Theory]
        [InlineData(1, 1, 0.5, 5.5)]        // a round on the grid at the default tolerance: 6 rings
        [InlineData(1, 1, 1, 6.5)]          // and at a tolerance of a cell: 7
        [InlineData(0.125, 1, 0.5, 16)]     // the tips: cells of h / 8, the patches of the grid
        public void TheReachOfAPatch_CountsAWholeFirstCell(double h, double first, double tol, double rings)
        {
            Assert.Equal(rings, MeshOffset.covered_reach(h, first, tol), 12);
        }

        // the outside of the same shape as a gap: a wedge cut out of a block, whose thin end an offset nearly closes
        [Fact]
        public void TheTipOfAGap_IsComplete()
        {
            DMesh3 slab = Slab(0.15, 0), block = new TrivialBox3Generator { Box = new Box3d(new AxisAlignedBox3d(-1, -1, -1, 5, Width + 1, 2)), NoSharedVertices = false }.Generate().MakeDMesh();
            var cut = new ExactMeshBoolean(block, slab, ExactMeshBoolean.Operations.Difference);
            Assert.True(cut.Compute());
            MeshOffset o = Run(cut.Result, Ad);
            Assert.True(o.SurfaceComplete && o.BandCertified, $"{o.RefineRejectReason} {o.MissingBound}");
            Assert.True(o.MissingRefineFactor > 8, o.MissingRefineFactor.ToString());
            Assert.Equal("", MeshRobustRepair.NotCleanReason(o.Result, checkSelfIntersections: true) ?? "");
        }

        // the finest round is contoured with a wider region for the tips, and a few triangles of it are not certified: only once more with their cells it can be used
        [Fact]
        public void AWiderFinestRound_IsRepeated_WithTheCellsOfItsUncertifiedTriangles()
        {
            DMesh3 m = new TrivialBox3Generator { Box = new Box3d(new AxisAlignedBox3d(0, 0, 0, 2.643295807365, 1.5366391302722688, 1)), NoSharedVertices = false }.Generate().MakeDMesh();
            foreach (int v in m.VertexIndices()) {
                Vector3d p = m.GetVertex(v);
                if (p.z > 0.5) m.SetVertex(v, new Vector3d(p.x, p.y, 2 * Ad + 0.12455559917937759 * (p.x - 1) + 0.05040382698662758 * (p.y - 1.5366391302722688 / 2)));
            }
            MeshTransforms.Rotate(m, Vector3d.Zero, Turn(156));
            var o = new MeshOffset(m, -Ad) { RefineMissingSurface = true, BandTolerance = 0.125 * Ad };
            Assert.True(o.Compute(), o.ResultStatus.ToString());
            Assert.True(o.SurfaceComplete && o.BandCertified, $"{o.RefineRejectReason} {o.MissingBound}");
            Assert.Equal("", MeshRobustRepair.NotCleanReason(o.Result, checkSelfIntersections: true) ?? "");
        }

        static DMesh3 TiltedLid(double length, double width, double slopeX, double slopeY, int turn)
        {
            DMesh3 m = new TrivialBox3Generator { Box = new Box3d(new AxisAlignedBox3d(0, 0, 0, length, width, 1)), NoSharedVertices = false }.Generate().MakeDMesh();
            foreach (int v in m.VertexIndices()) {
                Vector3d p = m.GetVertex(v);
                if (p.z > 0.5) m.SetVertex(v, new Vector3d(p.x, p.y, 2 * Ad + slopeX * (p.x - 1) + slopeY * (p.y - width / 2)));
            }
            MeshTransforms.Rotate(m, Vector3d.Zero, Turn(turn));
            return m;
        }

        static MeshOffset RepeatedRounds(DMesh3 m, double tolerance, bool reuse = true, bool parallel = true, double scale = 1)
        {
            var o = new MeshOffset(m, -Ad * scale) { RefineMissingSurface = true, BandTolerance = tolerance * Ad * scale, UseParallel = parallel, ReuseRounds = reuse };
            Assert.True(o.Compute(), o.ResultStatus.ToString());
            return o;
        }

        // a repeated round contours only what its new cells change, and gives the triangles and the numbers of the round from the beginning
        [Theory]
        [InlineData(1.5797709692641027, 1.1309211456826522, 0.14198283784183807, 0.02511861146666045, 6, 0.1)]
        [InlineData(2.4783638459529556, 0.8610294211940046, 0.08850664851651836, 0.047967627853140064, 147, 0.125)]
        [InlineData(2.3255311520889084, 0.8656375620819804, 0.06204418815767587, 0.030007337867285745, 27, 0.1)]
        [InlineData(2.1634256900583515, 1.4252623993089715, 0.15970756937736064, 0.021677425774595433, 75, 0.125)]      // (triangles that were not certified before stay in the repeat)
        [InlineData(2.0685458949620585, 1.482114138026775, 0.12957754486686435, 0.0622094485825903, 41, 0.1, true)]      // (the round before is itself joined from parts)
        [InlineData(2.4769535270412235, 1.021859083427982, 0.08042997569797093, 0.04552401935938933, 23, 0.06, true)]      // (the repeat keeps cells that the round before grew into: without them other triangles)
        [InlineData(1.6970684985616564, 0.8596885133812616, 0.08927340256482055, 0.01624015041451908, 14, 0.06)]      // (nearly all fine cells of the round are contoured again, below)
        public void ARepeatedRound_FromTheOneBefore_IsTheOneFromTheBeginning(double length, double width, double slopeX, double slopeY, int turn, double tolerance, bool block = false)
        {
            DMesh3 m = TiltedLid(length, width, slopeX, slopeY, block ? 0 : turn);
            if (block) {
                MeshEditor.Append(m, new TrivialBox3Generator { Box = new Box3d(new AxisAlignedBox3d(4, -1, -1, 6, 1, 1)), NoSharedVertices = false }.Generate().MakeDMesh());
                MeshTransforms.Rotate(m, Vector3d.Zero, Quaterniond.AxisAngleD(new Vector3d(1, 2, 3).Normalized, turn));
            }
            MeshOffset a = RepeatedRounds(m, tolerance), b = RepeatedRounds(m, tolerance, reuse: false);
            Assert.True(a.ReusedRounds > 0);
            Assert.Equal(0, b.ReusedRounds);
            Assert.Equal((b.SurfaceComplete, b.BandCertified, b.UncertifiedTriangles, b.MissingRefineFactor, b.RefineRejectReason, b.BandDeviation, b.MissingBound, b.MissingPoints, b.OffsetPointsChecked),
                (a.SurfaceComplete, a.BandCertified, a.UncertifiedTriangles, a.MissingRefineFactor, a.RefineRejectReason, a.BandDeviation, a.MissingBound, a.MissingPoints, a.OffsetPointsChecked));
            Assert.Equal(MeshOffsetMissingSurfaceTests.TriangleSet(b.Result), MeshOffsetMissingSurfaceTests.TriangleSet(a.Result));
            Assert.Equal("", MeshRobustRepair.NotCleanReason(a.Result, checkSelfIntersections: true) ?? "");
            // the band of the returned mesh, measured again on all of it
            double dev = MeshOffset.band_deviation(m, new DMeshAABBTree3(m, true), a.Result, -Ad, tolerance * Ad, a.MaxBandSplitDepth, true, out int uncertified);
            Assert.Equal(a.UncertifiedTriangles, uncertified);
            Assert.InRange(dev, 0, a.BandDeviation * (1 + 1e-9));
        }

        // where the part to make again has more than three quarters of the round's fine cells, the whole grid was contoured instead: the same triangles for twice the cells, which used up the limit
        [Theory]
        [InlineData(1.8948766896011664, 1.1998235879465118, 0.15615699052631715, 0.044483637308927085, 3, 0.125, 6409)]
        [InlineData(1.6970684985616564, 0.8596885133812616, 0.08927340256482055, 0.01624015041451908, 14, 0.06, 10014)]
        public void ARepeatedRound_OfNearlyAllItsCells_IsStillMadeAgainAsAPart(double length, double width, double slopeX, double slopeY, int turn, double tolerance, int cells)
        {
            DMesh3 m = TiltedLid(length, width, slopeX, slopeY, turn);
            Func<long, MeshOffset> run = (limit) => {
                var o = new MeshOffset(m, -Ad) { RefineMissingSurface = true, GradedRounds = false, BandTolerance = tolerance * Ad, MaxMissingRefineCells = limit };
                Assert.True(o.Compute(), o.ResultStatus.ToString());
                return o;
            };
            MeshOffset free = run(1000000);
            Assert.Equal(1, free.ReusedRounds);
            Assert.InRange(free.MissingRefineCells, 0.95 * cells, 1.05 * cells);
            MeshOffset o = run((long)(1.1 * cells));
            Assert.Equal(("", true, true), (o.RefineRejectReason, o.SurfaceComplete, o.BandCertified));
            Assert.Equal("", Invariance.Difference(free.Result, o.Result));
            Assert.Equal("", MeshRobustRepair.NotCleanReason(o.Result, checkSelfIntersections: true) ?? "");
        }

        [Fact]
        public void ARepeatedRound_SerialAgainAndScaled_GivesTheSame()
        {
            DMesh3 m = TiltedLid(1.5797709692641027, 1.1309211456826522, 0.14198283784183807, 0.02511861146666045, 6);
            MeshOffset a = RepeatedRounds(m, 0.1);
            int reused = a.ReusedRounds;
            Assert.True(reused > 0);
            DMesh3 first = a.Result;
            Assert.True(a.Compute());
            Assert.Equal(reused, a.ReusedRounds);
            Assert.Equal("", Invariance.Difference(first, a.Result));
            Assert.Equal("", Invariance.Difference(first, RepeatedRounds(m, 0.1, parallel: false).Result));
            foreach (Similarity s in new[] { Similarity.Pow2Small, Similarity.Pow2Large })
                Assert.Equal("", Invariance.Difference(first, Invariance.MappedBack(RepeatedRounds(Invariance.Transformed(m, s), 0.1, scale: s.Scale).Result, s)));
        }

        // the limit on the work of the repair: a round over it is not contoured, the result is that of the rounds before and says so
        [Fact]
        public void TheWorkLimit_KeepsTheRoundsBefore_AndReportsWhatStays()
        {
            DMesh3 m = TiltedLid(1.5797709692641027, 1.1309211456826522, 0.14198283784183807, 0.02511861146666045, 6);
            Func<long, bool, MeshOffset> run = (limit, parallel) => {
                var o = new MeshOffset(m, -Ad) { BandTolerance = 0.1 * Ad, MaxMissingRefineCells = limit, RefineMissingSurface = true, UseParallel = parallel };
                Assert.True(o.Compute(), o.ResultStatus.ToString());
                return o;
            };
            MeshOffset all = run(0, true);
            long spent = all.MissingRefineCells;
            Assert.True(all.SurfaceComplete && spent > 0);
            Assert.Equal("", all.RefineRejectReason);
            var plain = new MeshOffset(m, -Ad) { BandTolerance = 0.1 * Ad, RefineMissingSurface = false };
            Assert.True(plain.Compute());
            Assert.False(plain.SurfaceComplete);

            // exactly the work it takes: the same result; negative: no limit
            foreach (long enough in new[] { spent, -1 }) Assert.Equal("", Invariance.Difference(all.Result, run(enough, true).Result));
            // nothing allowed: the mesh without the repair
            MeshOffset none = run(1, true);
            Assert.Equal("work limit", none.RefineRejectReason);
            Assert.Equal(0, none.MissingRefineCells);
            Assert.Equal((plain.MissingBound, plain.MissingPoints, false, 1), (none.MissingBound, none.MissingPoints, none.SurfaceComplete, none.MissingRefineFactor));
            Assert.Equal("", Invariance.Difference(plain.Result, none.Result));
            // one cell less than it takes, and half of it: some rounds
            foreach (long limit in new[] { spent - 1, spent / 2 }) {
                MeshOffset cut = run(limit, true);
                Assert.Equal("work limit", cut.RefineRejectReason);
                Assert.InRange(cut.MissingRefineCells, 1, limit);
                Assert.False(cut.SurfaceComplete || cut.BandCertified);
                Assert.True(cut.MissingBound < plain.MissingBound && cut.MissingBound > all.MissingBound, $"{cut.MissingBound}");
                Assert.Equal("", MeshRobustRepair.NotCleanReason(cut.Result, checkSelfIntersections: true) ?? "");
                Assert.Equal("", Invariance.Difference(cut.Result, run(limit, false).Result));
                long cells = cut.MissingRefineCells;
                DMesh3 first = cut.Result;
                Assert.True(cut.Compute());      // (the work counts from 0 again)
                Assert.Equal(cells, cut.MissingRefineCells);
                Assert.Equal("", Invariance.Difference(first, cut.Result));
            }
        }

        // a round that is foreseen to be far over the limit is left without the search for its cells, with the result that the search gives; one that fits is not left
        [Fact]
        public void ARoundFarOverTheWorkLimit_IsLeftWithoutASearch_WithTheSameResult()
        {
            DMesh3 m = TiltedLid(1.5797709692641027, 1.1309211456826522, 0.14198283784183807, 0.02511861146666045, 6);
            Func<long, bool, MeshOffset> run = (limit, foresee) => {
                var o = new MeshOffset(m, -Ad) { BandTolerance = 0.1 * Ad, MaxMissingRefineCells = limit, RefineMissingSurface = true, GradedRounds = false, ForeseeWork = foresee };
                Assert.True(o.Compute(), o.ResultStatus.ToString());
                return o;
            };
            long spent = run(0, true).MissingRefineCells;
            int left = 0;
            for (int k = 1; k <= 8; ++k) {
                MeshOffset a = run(spent * k / 8, true), b = run(spent * k / 8, false);
                Assert.Equal(0, b.RoundsForeseen);
                Assert.Equal((b.RefineRejectReason, b.MissingRefineCells, b.MissingBound, b.MissingPoints, b.MissingRefineFactor, b.SurfaceComplete, b.BandCertified),
                    (a.RefineRejectReason, a.MissingRefineCells, a.MissingBound, a.MissingPoints, a.MissingRefineFactor, a.SurfaceComplete, a.BandCertified));
                Assert.Equal("", Invariance.Difference(a.Result, b.Result));
                if (k == 8) Assert.True(a.SurfaceComplete && a.RoundsForeseen == 0);
                int foreseen = a.RoundsForeseen;
                Assert.True(a.Compute());       // (counted from 0 again)
                Assert.Equal(foreseen, a.RoundsForeseen);
                left += foreseen;
            }
            Assert.InRange(left, 1, 7);
        }

        // rods a little thicker than 2 |d| leave threads thinner than the cells: half the cell size has only twice the cells there, not 4 times, and a round that fits is not given up
        [Theory]
        [InlineData(0.24, 3, 11, 3, 1)] [InlineData(0.15, 4, 4, 11, 2)] [InlineData(0.15, 2, 11, 8, 12)] [InlineData(0.24, 2, 4, 10, 5)]
        public void ThinThreads_AreCompletedWithExactlyTheWorkTheyTake(double cells, double length, int y, int z, int zShort)
        {
            const double Cell = Ad / 4;
            double t = 2 * Ad + cells * Cell;
            Func<double, double, double, DMesh3> rod = (y0, z0, l) => new TrivialBox3Generator { Box = new Box3d(new AxisAlignedBox3d(0, y0, z0, l, y0 + t, z0 + t)), NoSharedVertices = false }.Generate().MakeDMesh();
            DMesh3 m = rod(0, 0, length);
            MeshEditor.Append(m, rod(2 + y * Cell / 16, z * Cell / 16, length));
            MeshEditor.Append(m, rod(4, zShort * Cell / 16, 1));
            Func<long, bool, bool, MeshOffset> run = (limit, foresee, parallel) => {
                var o = new MeshOffset(m, -Ad) { RefineMissingSurface = true, MaxMissingRefineCells = limit, ForeseeWork = foresee, UseParallel = parallel };
                Assert.True(o.Compute(), o.ResultStatus.ToString());
                return o;
            };
            MeshOffset all = run(20000, false, true);
            Assert.True(all.SurfaceComplete && all.MissingRefineFactor >= 4);
            foreach (bool parallel in new[] { true, false }) {
                MeshOffset o = run(all.MissingRefineCells, true, parallel);
                Assert.Equal((true, 0), (o.SurfaceComplete, o.RoundsForeseen));
                Assert.Equal("", Invariance.Difference(all.Result, o.Result));
            }
        }

        // of a round with more than 128 cells only some are searched for the forecast, and stand for all of them
        [Fact]
        public void TheForecast_CountsASampleForAllCells()
        {
            var o = new MeshOffset(TiltedLid(2.038823976432357, 1.5458526532844887, 0.11337797817465754, 0.008903901059601411, 158), -Ad)
                { BandTolerance = 0.08 * Ad, MaxMissingRefineCells = 6000, RefineMissingSurface = true, GradedRounds = false };
            Assert.True(o.Compute(), o.ResultStatus.ToString());
            Assert.Equal(("work limit", 2, 1), (o.RefineRejectReason, o.MissingRefineFactor, o.RoundsForeseen));
        }

        // the forecast asks a kept round: one that was rejected can have cells that the next one does not need (growth 3.3 on a real model), so that is searched
        [Fact]
        public void ARoundAfterARejectedOne_IsSearched()
        {
            var o = new MeshOffset(TiltedLid(1.874283366452103, 1.2389866506862393, 0.09677948748542903, 0.07983128409824859, 157), -Ad)
                { FallbackToFinerCell = false, BandTolerance = 0.1 * Ad, MaxMissingRefineCells = 12000, RefineMissingSurface = true, GradedRounds = false };
            Assert.True(o.Compute(), o.ResultStatus.ToString());
            Assert.Equal(("work limit", 2, 0), (o.RefineRejectReason, o.MissingRefineFactor, o.RoundsForeseen));
        }

        // the limit reaches the second run with a finer and with a coarser cell
        [Theory]
        [InlineData(true, 2.4103336554534422, 0.8566625561829017, 0.156012344330555, 0.007931903082845687, 143)]
        [InlineData(false, 1.8102602604358737, 1.0447314166672208, 0.13575079196866174, 0.02720354740843342, 34)]
        public void TheWorkLimit_HoldsInTheFallbackRuns(bool finer, double length, double width, double slopeX, double slopeY, int turn)
        {
            DMesh3 m = TiltedLid(length, width, slopeX, slopeY, turn);
            Func<long, MeshOffset> run = (limit) => {
                var o = new MeshOffset(m, -Ad) { RefineMissingSurface = true, MaxMissingRefineCells = limit };
                if (finer) { o.FallbackToFinerCell = true; o.RelativeCellSize = 0.5; o.BandTolerance = 0.1875 * Ad; }
                else { o.AllowCoarserCell = true; o.MaxGridNodes = 1; o.MaxStoredNodes = 3000; }
                Assert.True(o.Compute() || o.ResultStatus == MeshOffset.Status.LargePartMissing, o.ResultStatus.ToString());
                return o;
            };
            MeshOffset cut = run(1);
            Assert.Equal((finer, !finer), (cut.FinerCellUsed, cut.CoarserCellUsed));
            Assert.Equal("work limit", cut.RefineRejectReason);
            Assert.False(cut.SurfaceComplete || cut.BandCertified);
            Assert.True(run(0).SurfaceComplete);
        }

        // two plates whose offsets leave a gap of 0.05 cells: the cells for the whole gap are over the limit, and that is known before any round at the tips is contoured
        [Fact]
        public void AWideGapOverTheLimit_IsLeft_WithoutARound()
        {
            const double Gap = 2 * Ad + 0.05 * Ad / 4;
            DMesh3 m = Plate(0, 0.3);
            MeshEditor.Append(m, Plate(0.3 + Gap, 0.6 + Gap));
            var o = new MeshOffset(m, Ad) { FallbackToFinerCell = false, RefineMissingSurface = true, GradedRounds = false, MaxStoredNodes = 1000000 };
            Assert.False(o.Compute());
            Assert.Equal(MeshOffset.Status.LargePartMissing, o.ResultStatus);      // (the walls of the gap)
            Assert.False(o.SurfaceComplete || o.BandCertified);
            Assert.Equal("node limit", o.RefineRejectReason);
            Assert.Equal(2, o.LocalRounds);      // (none at the tips: without the sample the finest round is contoured once more, 3)
            Assert.Equal("", MeshRobustRepair.NotCleanReason(o.Result, checkSelfIntersections: true) ?? "");
        }
        static DMesh3 Plate(double z0, double z1) => new TrivialBox3Generator { Box = new Box3d(new AxisAlignedBox3d(0, 0, z0, 2, 1.5, z1)), NoSharedVertices = false }.Generate().MakeDMesh();
    }
}
