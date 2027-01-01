using System;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// MeshOffset.RefineUncertified (#2623, docs/design/MESH_OFFSET_CREASE_BAND.md): the cells around the uncertified triangles are contoured again at half, a quarter
    /// and an eighth of the cell (up to three rounds), and a round is kept if its band bound is lower. The tolerance is set below the bound of the plain grid (BandTolerance) so that a rotated cube is
    /// band-uncertified on its creases; refining brings it down. Off by default, so nothing changes unless it is on.
    /// </summary>
    public class MeshOffsetRefineUncertifiedTests
    {
        const double D = -0.4, TolOverD = 0.09;

        static DMesh3 TiltedCube()
        {
            DMesh3 m = DegenerateFamilies.Box(new Vector3d(-1.5, -1.5, -1.5), new Vector3d(1.5, 1.5, 1.5));
            MeshTransforms.Rotate(m, Vector3d.Zero, Quaterniond.AxisAngleD(new Vector3d(1, 2, 3).Normalized, 53));
            return m;
        }

        // (RefineUncertified alone: RefineMissingSurface, on by default, would bring back what is missing at the tilted corners)
        static MeshOffset Run(DMesh3 m, double d, bool refine, bool parallel = true, double tolOverD = TolOverD)
        {
            var o = new MeshOffset(m, d) { FallbackToFinerCell = false, RefineMissingSurface = false, RefineUncertified = refine, UseParallel = parallel, BandTolerance = tolOverD * Math.Abs(d) };
            o.Compute();
            return o;
        }

        [Fact]
        public void TiltedCube_Refined_CertifiesWhereThePlainGridDoesNot_AndIsClean()
        {
            DMesh3 m = TiltedCube();
            MeshOffset plain = Run(m, D, false), refined = Run(m, D, true);
            Assert.Equal(MeshOffset.Status.Success, plain.ResultStatus);
            Assert.False(plain.BandCertified);          // fails on master's grid: the tolerance is below its bound
            Assert.True(plain.UncertifiedTriangles > 0);
            Assert.Equal(0, plain.RefinedCells);
            Assert.Equal(0, plain.RefineFlaggedCells);

            Assert.Equal(MeshOffset.Status.Success, refined.ResultStatus);
            Assert.True(refined.BandCertified);
            Assert.True(refined.BandDeviation <= TolOverD * Math.Abs(D));
            Assert.True(refined.RefinedCells > 0);
            Assert.True(refined.RefineFlaggedCells >= refined.RefinedCells);
            Assert.Equal(0, refined.UncertifiedTriangles);
            Assert.True(refined.SelfIntersectionFree);
            Assert.Equal(0, refined.NonManifoldTriangles);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(refined.Result, checkSelfIntersections: true) ?? "");
            // only the flagged cells carry more triangles
            Assert.True(refined.Result.TriangleCount > plain.Result.TriangleCount);
            Assert.True(refined.Result.TriangleCount < 1.5 * plain.Result.TriangleCount);   // measured 1.10
        }

        [Fact]
        public void TiltedCube_TightTolerance_NeedsMoreRounds()
        {
            DMesh3 m = TiltedCube();
            // 0.07 d: a half cell leaves 3 triangles (bound 0.074 d), the quarter cell around them is tried (kept: a lower bound), 0.08 d: the quarter cell round certifies
            MeshOffset one = Run(m, D, true, true, 0.09), two = Run(m, D, true, true, 0.08);     // (0.08 d: a corner of the offset is 0.089 d from the result, which is RefineMissingSurface's part)
            Assert.Equal(1, one.RefineRounds);
            Assert.True(one.BandCertified);
            Assert.Equal(MeshOffset.Status.Success, two.ResultStatus);
            Assert.True(two.RefineRounds >= 1);
            Assert.True(two.UncertifiedTriangles == 0 && two.BandDeviation <= 0.08 * Math.Abs(D));
            Assert.True(two.MissingPoints > 0 && !two.BandCertified);
            MeshOffset tight = Run(m, D, true, true, 0.07);
            Assert.Equal(3, tight.RefineRounds);                    // every round kept: a lower bound each time
            MeshOffset plain = Run(m, D, false, true, 0.07);
            Assert.True(tight.BandDeviation < plain.BandDeviation);
            Assert.Equal(0, plain.RefineRounds);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(tight.Result, checkSelfIntersections: true) ?? "");
        }

        [Fact]
        public void TiltedCube_PinnedRegions_AndTriangleCountsOfEveryRound()
        {
            using var loose = new CentreBoundsOnly();     // (the case needs triangles that this bound does not certify)
            DMesh3 m = TiltedCube();
            // the cells flagged: the cells of the uncertified triangles' vertices and their 26 neighbours (a mutant that flags fewer cells changes the count)
            MeshOffset a = Run(m, D, true, true, 0.09);
            Assert.Equal(79, a.RefineFlaggedCells);
            Assert.Equal(79, a.RefinedCells);
            Assert.Equal(9956, a.Result.TriangleCount);
            Assert.Equal(318, a.RefineFineCells);          // the fine cells of the half-cell round (a sign change on a cell): pins their choice and offsets
            Assert.Equal("", a.RefineRejectReason);
            // three rounds, each kept: the triangle count pins the geometry of the quarter and eighth cell rounds (a mutant that changes the factor or
            // the region of a later round changes it)
            MeshOffset b = Run(m, D, true, true, 0.07);
            Assert.Equal(3, b.RefineRounds);
            Assert.Equal(208, b.RefinedCells);
            Assert.Equal(42226, b.Result.TriangleCount);
            Assert.Equal(14573, b.RefineFineCells);        // the eighth-cell round
        }

        // a tolerance far below the certificate's floor: a round that does not lower the bound is not kept (the result of the round before stays). The retry
        // hook makes the first attempt count as broken on the way back, so Compute() runs three more attempts (without refinement) and then restores the first
        // attempt's snapshot: its outputs, the reject reason included, are those of the first attempt and not of the last
        [Fact]
        [Trait("Category", "Slow")]   // about 6 s: the 0.02 d tolerance flags 1162 cells over two rounds
        public void TiltedCube_ARejectedRound_KeepsTheRoundBefore_AndTheSnapshotRestoresItsReason()
        {
            using var loose = new CentreBoundsOnly();     // (the case needs triangles that this bound does not certify)
            var c = new MeshOffset(TiltedCube(), D) { FallbackToFinerCell = false, RefineMissingSurface = false, RefineUncertified = true, UseParallel = true, BandTolerance = 0.02 * Math.Abs(D), ForceRetryForTests = true };
            Assert.True(c.Compute());
            Assert.Equal(4, c.Attempts);
            Assert.Equal(2, c.RefineRounds);
            Assert.Equal("bound not lower", c.RefineRejectReason);
            Assert.Equal(1136, c.RefinedCells);
            Assert.Equal(1162, c.RefineFlaggedCells);
            Assert.Equal(55058, c.Result.TriangleCount);
            Assert.True(c.SelfIntersectionFree);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(c.Result, checkSelfIntersections: true) ?? "");
        }

        // the finer cells of a round are limited, as in the repair of missing surface: without it a model with 566,000 uncertified triangles ran out of memory in the second round (#3147).
        // The round is refused, and the result is that of the round before
        [Theory]
        [InlineData(true)]
        [InlineData(false)]
        public void MoreFinerCellsThanTheLimit_KeepsTheRoundBefore(bool parallel)
        {
            Func<long, MeshOffset> run = (nodes) => {
                var o = new MeshOffset(TiltedCube(), D) { FallbackToFinerCell = false, RefineMissingSurface = false, CheckMissingSurface = false, RefineUncertified = true, UseParallel = parallel, BandTolerance = 0.07 * Math.Abs(D) };
                if (nodes > 0) o.MaxStoredNodes = nodes;
                Assert.True(o.Compute());
                return o;
            };
            MeshOffset free = run(0);
            Assert.True(free.RefineRounds >= 2 && free.RefineFineCells > 0, $"{free.RefineRounds} rounds");
            long cells = free.RefineFineCells;      // (of the last round)
            MeshOffset atLimit = run(4 * cells), above = run(4 * (cells - 1));
            Assert.Equal(free.RefineRounds, atLimit.RefineRounds);
            Assert.Equal(free.Result.TriangleCount, atLimit.Result.TriangleCount);
            Assert.Equal(free.BandDeviation, atLimit.BandDeviation);

            Assert.Equal("node limit", above.RefineRejectReason);
            Assert.Equal(free.RefineRounds - 1, above.RefineRounds);
            Assert.False(above.BandCertified);
            Assert.True(above.UncertifiedTriangles > 0);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(above.Result, checkSelfIntersections: true) ?? "");
        }

        // that limit ends the refining only: the repair of missing surface goes on
        [Fact]
        public void TheLimitOfTheRefining_DoesNotEndTheRepairOfMissingSurface()
        {
            Func<long, bool, MeshOffset> run = (nodes, repair) => {
                var o = new MeshOffset(TiltedCube(), D) { FallbackToFinerCell = false, RefineMissingSurface = repair, RefineUncertified = true, BandTolerance = 0.08 * Math.Abs(D) };
                if (nodes > 0) o.MaxStoredNodes = nodes;
                Assert.True(o.Compute());
                return o;
            };
            MeshOffset free = run(0, false);
            Assert.True(free.RefineRounds == 1 && free.MissingPoints > 0, $"{free.RefineRounds} rounds, {free.MissingPoints} missing");
            MeshOffset cut = run(4 * (free.RefineFineCells - 1), false), repaired = run(4 * (free.RefineFineCells - 1), true);
            Assert.Equal("node limit", cut.RefineRejectReason);
            Assert.True(repaired.MissingRefineFactor > 1, $"factor {repaired.MissingRefineFactor}, {repaired.RefineRejectReason}");
            Assert.True(repaired.MissingPoints < cut.MissingPoints);
        }

        // a round of the repair that finds nothing gives no reason; the limit of the refining before it must not count as one, or the repair ends there. The sheet
        // of 0.1 cells inside the plate lies between the nodes at half a cell and is found at a quarter
        [Fact]
        public void TheLimitOfTheRefining_DoesNotEndTheRepairAtItsFirstEmptyRound()
        {
            DMesh3 m = TiltedCube();
            MeshEditor.Append(m, DegenerateFamilies.Box(new Vector3d(4, -0.5, 0.01), new Vector3d(5, 0.5, 0.82)));
            Func<long, bool, MeshOffset> run = (nodes, repair) => {
                var o = new MeshOffset(m, D) { FallbackToFinerCell = false, RefineMissingSurface = repair, RefineUncertified = true, BandTolerance = TolOverD * Math.Abs(D) };
                if (nodes > 0) o.MaxStoredNodes = nodes;
                Assert.True(o.Compute() || o.ResultStatus == MeshOffset.Status.LargePartMissing);
                return o;
            };
            long limit = 4 * (run(0, false).RefineFineCells - 1);
            MeshOffset cut = run(limit, false), repaired = run(limit, true);
            Assert.Equal("node limit", cut.RefineRejectReason);
            Assert.True(cut.MissingPoints > 0);
            Assert.True(repaired.SurfaceComplete, $"{repaired.MissingPoints} missing, factor {repaired.MissingRefineFactor}");
            Assert.Equal(4, repaired.MissingRefineFactor);
            Assert.Equal("node limit", repaired.RefineRejectReason);     // (of the refining: the repair itself is done)
        }

        // a CancelF that switches DualContouring's resolver off while off() is true, on the calling thread only: CancelF also runs on worker threads, and the
        // switch is per thread, so one set there stays on after the test and spoils the next test that gets this pool thread
        static Func<bool> SwitchResolver(Func<bool> off)
        {
            int caller = Environment.CurrentManagedThreadId;
            return () => { if (Environment.CurrentManagedThreadId == caller) DualContouring.SkipResolveForTests = off(); return false; };
        }

        [Fact]
        public void TheResolverSwitch_StaysOffOnOtherThreads()
        {
            bool here, there = true;
            Func<bool> cancel = SwitchResolver(() => true);
            var other = new System.Threading.Thread(() => { cancel(); there = DualContouring.SkipResolveForTests; });
            try { cancel(); here = DualContouring.SkipResolveForTests; } finally { DualContouring.SkipResolveForTests = false; }
            other.Start();
            other.Join();
            Assert.True(here);
            Assert.False(there);
        }

        // the self-intersection guard: DualContouring's own resolver is switched off after the band phase, so the refined mesh does self-intersect and the
        // round is refused (no natural input exists, the resolver removes the intersections)
        [Fact]
        public void SelfIntersectingRefinedMesh_IsRefused()
        {
            var o = new MeshOffset(TiltedCube(), D) { RefineUncertified = true, UseParallel = false, BandTolerance = TolOverD * Math.Abs(D) };
            o.CancelF = SwitchResolver(() => o.PhaseMilliseconds.ContainsKey("band"));
            try { Assert.True(o.Compute()); } finally { DualContouring.SkipResolveForTests = false; }
            Assert.Equal(0, o.RefineRounds);
            Assert.Equal("self-intersecting", o.RefineRejectReason);
            Assert.True(o.SelfIntersectionFree);
            Assert.False(o.BandCertified);
        }

        // #3147: a round contours and certifies only the cells around the refined ones. The triangles are those of the contour of the whole grid, in every round, only their order differs
        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void ARoundOnAPartOfTheGrid_IsTheOneOnTheWholeGrid(string frame)
        {
            Similarity s = Similarity.ByName(frame);
            // (the ball is certified: with it the cells around the refined ones are less than half of all)
            DMesh3 m = Invariance.Transformed(CubeBesideABall(), s);
            const double tolOverD = 0.08;
            Func<bool, bool, MeshOffset> make = (part, parallel) => {
                var o = new MeshOffset(m, D * s.Scale) { FallbackToFinerCell = false, RefineMissingSurface = false, CheckMissingSurface = false, RefineUncertified = true, UseParallel = parallel,
                    BandTolerance = tolOverD * Math.Abs(D) * s.Scale, LocalRefinement = part };
                Assert.True(o.Compute());
                return o;
            };
            MeshOffset whole = make(false, true), one = make(true, true), serial = make(true, false);
            Assert.Equal(0, whole.LocalRounds);
            // (rotated: certified without a round. Rotated and far away: the round is rejected, "bound not lower", on the part as on the whole grid)
            bool kept = !frame.StartsWith("rotated", StringComparison.Ordinal);
            Assert.Equal(kept, whole.RefineRounds > 0);
            Assert.Equal(whole.RefineRounds, one.RefineRounds);
            Assert.Equal(kept ? one.RefineRounds : (frame == "rotated") ? 0 : 1, one.LocalRounds);
            Assert.Equal(MeshOffsetMissingSurfaceTests.TriangleSet(whole.Result), MeshOffsetMissingSurfaceTests.TriangleSet(one.Result));
            Assert.Equal(BitConverter.DoubleToInt64Bits(whole.BandDeviation), BitConverter.DoubleToInt64Bits(one.BandDeviation));
            Assert.Equal((whole.UncertifiedTriangles, whole.RefinedCells, whole.RefineFlaggedCells, whole.RefineFineCells, whole.SelfIntersectionFree, whole.RefineRejectReason),
                (one.UncertifiedTriangles, one.RefinedCells, one.RefineFlaggedCells, one.RefineFineCells, one.SelfIntersectionFree, one.RefineRejectReason));
            Assert.Equal("", MeshRobustRepair.NotCleanReason(one.Result, checkSelfIntersections: true) ?? "");
            Assert.True(one.Result.IsSameMesh(serial.Result, true));
            DMesh3 first = one.Result;
            Assert.True(one.Compute());
            Assert.True(one.Result.IsSameMesh(first, true));
            Assert.Equal(serial.LocalRounds, one.LocalRounds);
        }

        static DMesh3 CubeBesideABall()
        {
            DMesh3 m = TiltedCube(), ball = new Sphere3Generator_NormalizedCube() { Radius = 1.7, EdgeVertices = 16 }.Generate().MakeDMesh();
            MeshTransforms.Translate(ball, 6, 0, 0);
            new MeshEditor(m).AppendMesh(ball);
            return m;
        }

        // the extra levels run only where few triangles fail in all, which a part of the surface does not tell: the whole grid
        [Fact]
        public void WithExtraCertifyDepth_ARoundIsOnTheWholeGrid()
        {
            DMesh3 m = CubeBesideABall();
            Func<int, bool, MeshOffset> make = (extra, part) => {
                var o = new MeshOffset(m, D) { FallbackToFinerCell = false, RefineMissingSurface = false, CheckMissingSurface = false, RefineUncertified = true, BandTolerance = 0.08 * Math.Abs(D),
                    ExtraCertifyDepth = extra, LocalRefinement = part };
                Assert.True(o.Compute());
                return o;
            };
            Assert.True(make(0, true).LocalRounds > 0);       // (the shape is one on which a part is enough)
            MeshOffset one = make(1, true);
            Assert.True(one.RefineRounds > 0);
            Assert.Equal(0, one.LocalRounds);
            Assert.True(one.Result.IsSameMesh(make(1, false).Result, true));
        }

        // a first contour that may cross itself: a part of the grid checks only its own triangles, so its result would be called free of crossings
        [Fact]
        public void AFirstContourThatMayCrossItself_IsNotRefinedOnAPart()
        {
            var o = new MeshOffset(CubeBesideABall(), D) { FallbackToFinerCell = false, RefineMissingSurface = false, CheckMissingSurface = false, RefineUncertified = true, BandTolerance = 0.08 * Math.Abs(D) };
            o.CancelF = SwitchResolver(() => !o.PhaseMilliseconds.ContainsKey("band"));
            DualContouring.SkipResolveForTests = true;
            try { Assert.True(o.Compute()); } finally { DualContouring.SkipResolveForTests = false; }
            Assert.True(o.RefineFlaggedCells > 0);
            Assert.Equal(0, o.LocalRounds);
        }

        [Fact]
        public void Off_IsTheDefault_AndOnWithACertifiedResultChangesNothing()
        {
            Assert.False(new MeshOffset(TiltedCube(), D).RefineUncertified);
            DMesh3 m = TiltedCube();
            // a tolerance the plain grid meets: nothing to refine, the same bits
            MeshOffset off = Run(m, D, false, true, 0.5), on = Run(m, D, true, true, 0.5);
            Assert.True(off.BandCertified);
            Assert.Equal(0, on.RefineFlaggedCells);
            Assert.Equal("", Invariance.Difference(off.Result, on.Result));
            Assert.Equal(off.BandDeviation, on.BandDeviation);
            // the default tolerance (half a cell) is the same with the option on: a certified result stays certified and unchanged
            var d0 = new MeshOffset(m, D) { UseParallel = true }; d0.Compute();
            var d1 = new MeshOffset(m, D) { UseParallel = true, RefineUncertified = true }; d1.Compute();
            Assert.True(d0.BandCertified);
            Assert.True(d1.BandCertified);
            Assert.Equal(0, d1.RefineFlaggedCells);
            Assert.Equal("", Invariance.Difference(d0.Result, d1.Result));
        }

        [Fact]
        public void Refined_SerialEqualsParallel_AndReuseGivesTheSame()
        {
            DMesh3 m = TiltedCube();
            MeshOffset p = Run(m, D, true, true), s = Run(m, D, true, false);
            Assert.True(p.RefinedCells > 0);
            Assert.Equal("", Invariance.Difference(p.Result, s.Result));
            Assert.Equal(p.BandDeviation, s.BandDeviation);
            Assert.Equal(p.RefinedCells, s.RefinedCells);

            var o = new MeshOffset(m, D) { FallbackToFinerCell = false, RefineUncertified = true, BandTolerance = TolOverD * Math.Abs(D) };
            o.Compute();
            DMesh3 first = o.Result; int refined = o.RefinedCells;
            o.Compute();
            Assert.Equal(refined, o.RefinedCells);
            Assert.Equal("", Invariance.Difference(first, o.Result));
            // the option off again on the same instance: the plain result, no refinement left over
            o.RefineUncertified = false;
            o.Compute();
            Assert.Equal(0, o.RefinedCells);
            Assert.Equal(0, o.RefineFlaggedCells);
            Assert.False(o.BandCertified);
        }

        [Fact]
        public void Refined_Pow2Frames_BitIdentical()
        {
            DMesh3 m = TiltedCube();
            MeshOffset r0 = Run(m, D, true);
            Assert.True(r0.RefinedCells > 0);
            foreach (Similarity sim in Similarity.All()) {
                if (!sim.IsExact) continue;
                DMesh3 t = Invariance.Transformed(m, sim);
                MeshOffset r = Run(t, sim.ApplyLength(D), true);
                Assert.Equal(r0.RefinedCells, r.RefinedCells);
                Assert.Equal("", Invariance.Difference(r0.Result, Invariance.MappedBack(r.Result, sim)));
                Assert.Equal(r0.BandDeviation, r.BandDeviation / sim.Scale);
            }
        }

        [Fact]
        public void Refined_OtherFrames_NoWorseThanThePlainGrid_AndClean()
        {
            DMesh3 m = TiltedCube();
            foreach (Similarity sim in Similarity.All()) {
                if (sim.IsExact) continue;
                DMesh3 t = Invariance.Transformed(m, sim);
                MeshOffset plain = Run(t, sim.ApplyLength(D), false), r = Run(t, sim.ApplyLength(D), true);
                Assert.Equal(MeshOffset.Status.Success, r.ResultStatus);
                Assert.True(r.BandDeviation <= plain.BandDeviation, sim.Name);      // (the exact frames certify; here the rounding of the frame may leave a triangle)
                Assert.Equal("", MeshRobustRepair.NotCleanReason(r.Result, checkSelfIntersections: true) ?? "");
            }
        }
    }
}
