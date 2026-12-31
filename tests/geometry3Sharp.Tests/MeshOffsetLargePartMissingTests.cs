using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    // (#4492) What Compute() returns where a large part of the offset is missing, and the result that stays when the memory runs out
    public class MeshOffsetLargePartMissingTests
    {
        const double Ad = 0.25, H = Ad / 4;

        // a block with a plate that leaves a sheet of the given thickness, in cells, after the inset by Ad: the sheet reaches out of the block's inset by reach
        static DMesh3 BlockWithPlate(double reach, double cells = 0.2)
        {
            Func<Vector3d, Vector3d, DMesh3> box = (a, b) => new TrivialBox3Generator { NoSharedVertices = false, Box = new Box3d(0.5 * (a + b), 0.5 * (b - a)) }.Generate().MakeDMesh();
            var u = new ExactMeshBoolean(box(Vector3d.Zero, new Vector3d(1, 1, 1)), box(new Vector3d(0.5, 0.1, 0.25), new Vector3d(1 + reach, 0.9, 0.25 + 2 * Ad + cells * H)), ExactMeshBoolean.Operations.Union);
            Assert.True(u.Compute());
            return u.Result;
        }

        static MeshOffset Unrepaired(DMesh3 m, double d) { return new MeshOffset(m, d) { RefineMissingSurface = false, FallbackToFinerCell = false }; }

        [Fact]
        public void ALargeMissingPart_MakesComputeFalse_AndTheResultStays()
        {
            DMesh3 m = BlockWithPlate(0.8);
            MeshOffset o = Unrepaired(m, -Ad);
            for (int run = 0; run < 2; ++run) {
                Assert.False(o.Compute());
                Assert.Equal(MeshOffset.Status.LargePartMissing, o.ResultStatus);
                Assert.True(o.MissingDistance > Ad && !o.SurfaceComplete && !o.BandCertified);
                Assert.Contains("missing", o.Error);
                Assert.Equal("", MeshRobustRepair.NotCleanReason(o.Result, checkSelfIntersections: true) ?? "");
            }
            // the defaults bring the sheet back
            var defaults = new MeshOffset(m, -Ad);
            Assert.True(defaults.Compute(), defaults.ResultStatus.ToString());
            Assert.True(defaults.SurfaceComplete && defaults.ResultStatus == MeshOffset.Status.Success && defaults.Error == "");
        }

        // a gap that is nearer than the distance is reported as before, and so is everything where the check is off
        [Fact]
        public void ASmallMissingPart_OrNoCheck_StaysTrue()
        {
            MeshOffset small = Unrepaired(BlockWithPlate(0.36), -Ad);
            Assert.True(small.Compute(), small.MissingDistance.ToString());
            Assert.True(small.MissingDistance > 0 && !small.SurfaceComplete, small.MissingDistance.ToString());
            MeshOffset off = Unrepaired(BlockWithPlate(0.8), -Ad);
            off.CheckMissingSurface = false;
            Assert.True(off.Compute());
            Assert.False(off.SurfaceComplete);
        }

        [Fact]
        public void InEveryFrame_AndSerial_ItIsTheSame()
        {
            DMesh3 m = BlockWithPlate(0.8);
            MeshOffset o = Unrepaired(m, -Ad);
            o.Compute();
            MeshOffset serial = Unrepaired(m, -Ad);
            serial.UseParallel = false;
            Assert.False(serial.Compute());
            Assert.Equal("", Invariance.Difference(o.Result, serial.Result));
            foreach (Similarity s in Similarity.All()) {
                MeshOffset t = Unrepaired(Invariance.Transformed(m, s), s.ApplyLength(-Ad));
                bool ok = t.Compute();      // (a turned grid can find a part of the sheet)
                Assert.Equal(t.MissingDistance <= s.ApplyLength(Ad), ok);
                Assert.Equal(ok ? MeshOffset.Status.Success : MeshOffset.Status.LargePartMissing, t.ResultStatus);
                Assert.False(t.SurfaceComplete);
                if (s.IsExact) {
                    Assert.False(ok);
                    Assert.Equal("", Invariance.Difference(o.Result, Invariance.MappedBack(t.Result, s)));
                    Assert.Equal(s.ApplyLength(o.MissingDistance), t.MissingDistance);
                }
            }
        }

        // the second run compares what is missing by itself: a first result that lacks a large part, and a finer one that is complete
        [Fact]
        public void TheSecondRun_ReplacesAResultThatLacksALargePart()
        {
            DMesh3 m = BlockWithPlate(0.8, 0.1);
            var first = new MeshOffset(m, -Ad) { MaxMissingRefineCells = 2000, FallbackToFinerCell = false };
            Assert.False(first.Compute());
            Assert.Equal("work limit", first.RefineRejectReason);
            var o = new MeshOffset(m, -Ad) { MaxMissingRefineCells = 2000 };
            bool ok = o.Compute();
            Assert.True(o.FinerCellTried);
            Assert.True(o.FinerCellUsed && ok, $"{o.FinerCellStatus} {o.MissingDistance} {o.RefineRejectReason}");
            Assert.Equal("", MeshRobustRepair.NotCleanReason(o.Result, checkSelfIntersections: true) ?? "");
        }

        static IEnumerable<Exception> OutOfMemory()
        {
            yield return new OutOfMemoryException();
            yield return new AggregateException(new OutOfMemoryException(), new AggregateException(new OutOfMemoryException()));
        }

        [Fact]
        public void WithoutMemoryForTheSecondRun_TheFirstResultStays()
        {
            DMesh3 m = BlockWithPlate(0.8);
            var first = new MeshOffset(m, -Ad) { MaxMissingRefineCells = 600, FallbackToFinerCell = false };
            first.Compute();
            foreach (Exception e in OutOfMemory()) {
                var o = new MeshOffset(m, -Ad) { MaxMissingRefineCells = 600, FinerRunForTests = () => throw e };
                Assert.Equal(first.ResultStatus == MeshOffset.Status.Success, o.Compute());
                Assert.Equal((true, false, MeshOffset.Status.GridTooLarge), (o.FinerCellTried, o.FinerCellUsed, o.FinerCellStatus));
                Assert.Equal((first.ResultStatus, first.MissingBound, first.SurfaceComplete), (o.ResultStatus, o.MissingBound, o.SurfaceComplete));
                Assert.Equal("", Invariance.Difference(first.Result, o.Result));
            }
            // any other error is not hidden
            foreach (Exception e in new Exception[] { new InvalidOperationException(), new AggregateException(new OutOfMemoryException(), new InvalidOperationException()) }) {
                var o = new MeshOffset(m, -Ad) { MaxMissingRefineCells = 600, FinerRunForTests = () => throw e };
                Assert.Same(e, Assert.ThrowsAny<Exception>(() => o.Compute()));
            }
        }

        // also in the middle of the repair, after steps that were kept
        [Theory]
        [InlineData(0)] [InlineData(1)] [InlineData(2)]
        public void WithoutMemoryForTheRepair_TheResultBeforeItStays(int steps)
        {
            DMesh3 m = BlockWithPlate(0.8, 0.1);
            MeshOffset without = Unrepaired(m, -Ad);
            without.Compute();
            foreach (Exception e in OutOfMemory()) {
                int made = 0;
                var o = new MeshOffset(m, -Ad) { FallbackToFinerCell = false };
                if (steps == 0) o.RepairForTests = () => throw e;
                else o.StepForTests = (before, after, nearby, cover) => { if (++made == steps) throw e; };
                Assert.False(o.Compute());
                Assert.Equal(steps, made);
                Assert.Equal((MeshOffset.Status.LargePartMissing, "out of memory", 1), (o.ResultStatus, o.RefineRejectReason, o.MissingRefineFactor));
                Assert.Equal((without.MissingBound, without.MissingDistance, without.BandDeviation, without.UncertifiedTriangles, without.SelfIntersectionFree),
                    (o.MissingBound, o.MissingDistance, o.BandDeviation, o.UncertifiedTriangles, o.SelfIntersectionFree));
                Assert.Equal("", Invariance.Difference(without.Result, o.Result));
                o.StepForTests = null; o.RepairForTests = null;
                Assert.True(o.Compute() && o.SurfaceComplete);        // (the same instance again, with memory)
            }
        }

        // the rounds that cut everything again keep each better result at once: after a kept one the result before the repair comes back with its own check
        [Fact]
        public void WithoutMemoryAfterAKeptRound_TheResultBeforeTheRepairStays()
        {
            DMesh3 m = BlockWithPlate(0.8, 0.1);
            MeshOffset without = Unrepaired(m, -Ad);
            without.Compute();
            bool thrown = false;
            var o = new MeshOffset(m, -Ad) { FallbackToFinerCell = false, GradedRounds = false };
            o.CancelF = () => { if (o.MissingRefineFactor > 1 && !o.PhaseMilliseconds.ContainsKey("refinemissing")) { thrown = true; throw new OutOfMemoryException(); } return false; };
            Assert.False(o.Compute());
            Assert.True(thrown);
            Assert.Equal((MeshOffset.Status.LargePartMissing, "out of memory", 1), (o.ResultStatus, o.RefineRejectReason, o.MissingRefineFactor));
            Assert.Equal((without.MissingBound, without.MissingDistance, without.MissingPoints, without.BandDeviation), (o.MissingBound, o.MissingDistance, o.MissingPoints, o.BandDeviation));
            Assert.Equal("", Invariance.Difference(without.Result, o.Result));
        }

        // turned, the repair changes the bound and the uncertified triangles too: they go back with the result
        [Fact]
        public void WithoutMemoryAfterAKeptRound_TheStatedBoundIsThatOfTheReturnedResult()
        {
            DMesh3 m = BlockWithPlate(0.8, 0.2);
            MeshTransforms.Rotate(m, Vector3d.Zero, new Quaterniond(new Vector3d(1, 2, 3).Normalized, 37));
            MeshOffset without = Unrepaired(m, -Ad);
            without.Compute();
            Assert.True(without.UncertifiedTriangles > 0);
            bool thrown = false;
            var o = new MeshOffset(m, -Ad) { FallbackToFinerCell = false, GradedRounds = false };
            o.CancelF = () => { if (o.MissingRefineFactor > 1 && !o.PhaseMilliseconds.ContainsKey("refinemissing")) { thrown = true; throw new OutOfMemoryException(); } return false; };
            o.Compute();
            Assert.True(thrown);
            Assert.Equal("out of memory", o.RefineRejectReason);
            Assert.Equal((without.BandDeviation, without.UncertifiedTriangles, without.BandCertified), (o.BandDeviation, o.UncertifiedTriangles, o.BandCertified));
            Assert.Equal("", Invariance.Difference(without.Result, o.Result));
        }

        // the measured defaults (#4492): a change of either needs new numbers
        [Fact]
        public void TheDefaults_AreTheMeasuredOnes()
        {
            var o = new MeshOffset(new DMesh3(), 1);
            Assert.Equal((1000000L, true, true), (o.MaxMissingRefineCells, o.FallbackToFinerCell, o.RefineMissingSurface));
        }

        [Fact]
        public void TheFacade_NamesTheMissingPart()
        {
            GeometryResult<DMesh3> r;
            SolidOps.OffsetForTests = o => o.MaxMissingRefineCells = 600;
            try { r = SolidOps.Offset(BlockWithPlate(0.8, 0.1), -Ad); } finally { SolidOps.OffsetForTests = null; }
            Assert.False(r.IsSuccess);
            Assert.Equal(GeometryStatus.OperationFailed, r.Status);
            Assert.Contains("lacks a large part", r.Error);
            Assert.True(SolidOps.Offset(BlockWithPlate(0.8), -Ad).IsSuccess);
        }

        // a contour whose working data was freed gives the same meshes when it is made again, with and without finer cells
        [Fact]
        public void AContourWithoutItsWorkingData_IsMadeAgainTheSame()
        {
            Func<Vector3d, double> field = p => 0.8 - Math.Sqrt(p.x * p.x + 0.7 * p.y * p.y + 1.3 * p.z * p.z);
            const double h = 0.1;
            Vector3d origin = -1.2 * Vector3d.One;
            var cells = new List<Vector3i>();
            for (int i = 0; i < 24; ++i) for (int j = 0; j < 24; ++j) for (int k = 0; k < 24; ++k) cells.Add(new Vector3i(i, j, k));
            Func<Vector3i, double> coarse = n => field(origin + h * new Vector3d(n.x, n.y, n.z)), fine = n => field(origin + 0.5 * h * new Vector3d(n.x, n.y, n.z));
            var refined = cells.Where(c => c.x > 14 && c.x < 22).ToList();
            var fineCells = (from c in refined from q in Enumerable.Range(0, 8) select new Vector3i(2 * c.x + (q & 1), 2 * c.y + ((q >> 1) & 1), 2 * c.z + (q >> 2))).ToList();
            Func<bool, (DMesh3, DMesh3, DMesh3)> make = free => {
                var dc = new DualContouring { Implicit = new Field { F = field }, IsoValue = 0, CellSize = h, Bounds = new AxisAlignedBox3d(origin, -origin), CandidateCells = cells, NodeValueF = coarse, Simplify = false };
                dc.Generate();
                DMesh3 a = dc.Mesh;
                if (free) { dc.ReleaseWork(); Assert.Same(a, dc.Mesh); Assert.True(dc.SelfIntersectionFree); }
                dc.Generate();
                DMesh3 b = dc.Mesh;
                if (free) dc.ReleaseWork();
                dc.SetRefinement(2, refined, fineCells, fine);
                dc.Generate();
                return (a, b, dc.Mesh);
            };
            var kept = make(false); var freed = make(true);
            Assert.True(kept.Item1.TriangleCount > 1000 && kept.Item3.TriangleCount > kept.Item1.TriangleCount);
            Assert.Equal("", Invariance.Difference(kept.Item1, freed.Item1));
            Assert.Equal("", Invariance.Difference(kept.Item1, freed.Item2));
            Assert.Equal("", Invariance.Difference(kept.Item3, freed.Item3));
        }
        class Field : ImplicitFunction3d { public Func<Vector3d, double> F; public double Value(ref Vector3d p) { return F(p); } }
    }
}
