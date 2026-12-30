using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// The repair of missing surface in steps (#4492): each halves the cells only around what the step before still misses
    public class MeshOffsetGradedTests
    {
        const double Ad = 0.25;

        // a block whose top rises along x: the inset leaves a wedge, thicker than a cell at one end and thinner than any cell at the other. Wide in y, so that the old rounds had much to cut again
        static DMesh3 Wedge(double length, double width, double slope, double turn = 6)
        {
            DMesh3 m = new TrivialBox3Generator { Box = new Box3d(new AxisAlignedBox3d(0, 0, 0, length, width, 1)), NoSharedVertices = false }.Generate().MakeDMesh();
            foreach (int v in m.VertexIndices()) {
                Vector3d p = m.GetVertex(v);
                if (p.z > 0.5) m.SetVertex(v, new Vector3d(p.x, p.y, 2 * Ad + slope * (p.x - 1) + 0.013 * (p.y - width / 2)));
            }
            MeshTransforms.Rotate(m, Vector3d.Zero, Quaterniond.AxisAngleD(new Vector3d(1, 2, 3).Normalized, turn));
            return m;
        }

        static MeshOffset Run(DMesh3 m, double d, Action<MeshOffset> set = null)
        {
            var o = new MeshOffset(m, d);
            set?.Invoke(o);
            Assert.True(o.Compute(), o.ResultStatus.ToString());
            Assert.Equal("", MeshRobustRepair.NotCleanReason(o.Result, checkSelfIntersections: true) ?? "");
            return o;
        }

        // the statements of a result measured again on all of it, not only near the last step
        static void AssertTrue(DMesh3 m, double d, MeshOffset o)
        {
            Assert.True(o.SurfaceComplete && o.BandCertified, $"{o.RefineRejectReason} {o.MissingPoints} {o.UncertifiedTriangles}");
            var tree = new DMeshAABBTree3(m, true);
            double h = o.UsedCellSize, tol = 0.5 * h;
            MeshOffset.Cover all = MeshOffset.cover_offset(m, tree, o.Result, d, h, tol * (1 + 1e-9), true, () => false);
            Assert.True(all.Bound <= tol * (1 + 1e-9), $"{all.Bound / h}");
            MeshOffset.band_deviation(m, tree, o.Result, d, tol, 8, true, out int unc);
            Assert.Equal(0, unc);
        }

        // At a limit that the rounds that cut everything again run into, the steps complete the surface, with fewer triangles. Without a limit both do
        [Fact]
        public void AWideThinSheet_IsCompletedWithLessWork()
        {
            DMesh3 m = Wedge(2.5, 1, 0.05);
            const long Limit = 14000;
            MeshOffset before = Run(m, -Ad, o => { o.GradedRounds = false; o.MaxMissingRefineCells = Limit; });
            Assert.Equal("work limit", before.RefineRejectReason);
            Assert.False(before.SurfaceComplete || before.BandCertified);
            MeshOffset o = Run(m, -Ad, x => x.MaxMissingRefineCells = Limit), all = Run(m, -Ad, x => { x.GradedRounds = false; x.MaxMissingRefineCells = 0; });
            AssertTrue(m, -Ad, o);
            Assert.True(o.GradedSteps > 2 && o.MissingRefineFactor > 4);
            Assert.InRange(o.MissingRefineCells, 1, all.MissingRefineCells / 2);
            Assert.True(1.5 * o.Result.TriangleCount < all.Result.TriangleCount, $"{o.Result.TriangleCount} of {all.Result.TriangleCount}");
            // the same solid
            double volume = MeshMeasurements.VolumeArea(all.Result, all.Result.TriangleIndices(), all.Result.GetVertex).x;
            Assert.Equal(1, MeshMeasurements.VolumeArea(o.Result, o.Result.TriangleIndices(), o.Result.GetVertex).x / volume, 2);
        }

        // After a step only the places around the changed triangles are checked again. All points that a changed triangle can cover are among them, and what the step says of the
        // whole surface is what a check of all of it finds
        [Theory]
        [InlineData(1.7, 0.6, 0.07, 6, 0.5)] [InlineData(1.8, 0.7, 0.05, 6, 0.5)] [InlineData(1.8, 0.7, 0.03, 40, 0.5)] [InlineData(1.75, 0.7, 0.09, 75, 0.5)] [InlineData(1.6, 0.6, 0.04, 20, 0.3)]
        // (found by a search: a step before is made wider while the one after it is repeated)
        [InlineData(1.7290, 0.5736, 0.12862, 12, 0.5)] [InlineData(1.5075, 0.7451, 0.09525, 0, 0.15)] [InlineData(1.6703, 0.5234, 0.07720, 6, 0.5)] [InlineData(1.4274, 0.5879, 0.09979, 78, 0.2)]
        // (not longer than 2: a larger shape is halved inside, and the steps see it so)
        public void EveryStep_ChecksAllThatItChanged(double length, double width, double slope, int turn, double cells)
        {
            DMesh3 m = Wedge(length, width, slope, turn);
            var tree = new DMeshAABBTree3(m, true);
            double tol = cells * Ad / 4, H = Run(m, -Ad, o => o.BandTolerance = tol).UsedCellSize, near = tol * (1 + 1e-9);
            int steps = 0, changed = 0, outside = 0, wrong = 0;
            Run(m, -Ad, o => {
                o.BandTolerance = tol;
                o.StepForTests = (before, after, nearby, cover) => {
                    ++steps;
                    HashSet<(Vector3d, Vector3d, Vector3d)> old = Triangles(before), made = Triangles(after);
                    double reach = (H + tol) * (1 - 1e-6);      // (a patch is up to a cell wide, and covered by what is within the tolerance)
                    foreach (var t in old.Where(q => !made.Contains(q)).Concat(made.Where(q => !old.Contains(q)))) {
                        ++changed;
                        foreach (Vector3d p in new[] { t.Item1, t.Item2, t.Item3 })
                            for (int k = 0; k < 6; ++k) {
                                Vector3d y = p;
                                y[k >> 1] += (k & 1) == 0 ? reach : -reach;
                                if (nearby != null && !nearby(y)) ++outside;
                            }
                    }
                    MeshOffset.Cover all = MeshOffset.cover_offset(m, tree, after, -Ad, H, near, true, () => false);
                    if (all.Bound > cover.Bound * (1 + 1e-9) || all.Missing.Except(cover.Missing).Any() || all.Thin.Select(t => t.At).Except(cover.Thin.Select(t => t.At)).Any()) ++wrong;
                };
            });
            Assert.True(steps > 2 && changed > 500, $"{steps} {changed}");
            Assert.True(outside == 0 && wrong == 0, $"{outside} places of {changed} triangles, {wrong} of {steps} steps");
        }
        // of the steps made until the limit the best one is returned, not the last: one can be a little worse
        [Fact]
        public void AtAnyLimit_TheBestStepIsReturned()
        {
            DMesh3 m = Wedge(1.8, 0.7, 0.05);
            const double H = Ad / 4;
            int worse = 0;
            for (long limit = 500; limit < 8000; limit = limit * 5 / 4) {
                MeshOffset.Cover best = null;
                MeshOffset o = Run(m, -Ad, x => {
                    x.MaxMissingRefineCells = limit;
                    x.StepForTests = (before, after, nearby, cover) => { if (best == null || cover.BetterThan(best, H)) best = cover; else if (best.BetterThan(cover, H)) ++worse; };
                });
                if (best != null) Assert.Equal((best.Missing.Count, best.Open.Count), (o.MissingPoints, o.OpenPatches));
            }
            Assert.True(worse > 0);
        }
        static HashSet<(Vector3d, Vector3d, Vector3d)> Triangles(DMesh3 m)
        {
            return new HashSet<(Vector3d, Vector3d, Vector3d)>(m.Triangles().Select(t => {
                Vector3d a = m.GetVertex(t.a), b = m.GetVertex(t.b), c = m.GetVertex(t.c);
                int k = a.CompareTo(b) <= 0 && a.CompareTo(c) <= 0 ? 0 : b.CompareTo(c) <= 0 ? 1 : 2;
                return k == 0 ? (a, b, c) : k == 1 ? (b, c, a) : (c, a, b);
            }));
        }

        // the other side: a gap that the offset outwards nearly closes
        [Fact]
        public void AWideThinGap_IsCompleted()
        {
            var cut = new ExactMeshBoolean(new TrivialBox3Generator { Box = new Box3d(new AxisAlignedBox3d(-1, -1, -1, 3, 2, 2)), NoSharedVertices = false }.Generate().MakeDMesh(), Wedge(2.2, 1, 0.08), ExactMeshBoolean.Operations.Difference);
            Assert.True(cut.Compute());
            MeshOffset o = Run(cut.Result, Ad);
            Assert.True(o.GradedSteps > 2);
            AssertTrue(cut.Result, Ad, o);
        }

        // RefineUncertified starts the repair with its own cells: the steps go on from them, not at a quarter of the cell everywhere
        [Fact]
        public void WithRefineUncertified_ItIsComplete_WithinTheSameWork()
        {
            DMesh3 m = Wedge(2.5, 1, 0.05);
            MeshOffset o = Run(m, -Ad, x => { x.RefineUncertified = true; x.MaxMissingRefineCells = 14000; });
            Assert.True(o.GradedSteps > 2);
            AssertTrue(m, -Ad, o);
        }

        // over the limit the steps before stay, and what is missing is reported
        [Theory]
        [InlineData(1000)] [InlineData(4000)] [InlineData(8000)]
        public void AtTheLimit_TheStepsBeforeStay(long limit)
        {
            DMesh3 m = Wedge(2.5, 1, 0.05);
            MeshOffset none = Run(m, -Ad, x => x.RefineMissingSurface = false), o = Run(m, -Ad, x => x.MaxMissingRefineCells = limit);
            Assert.Equal("work limit", o.RefineRejectReason);
            Assert.InRange(o.MissingRefineCells, 0, limit);
            Assert.False(o.SurfaceComplete || o.BandCertified);
            Assert.True(o.MissingBound <= none.MissingBound && o.MissingPoints > 0);
            // what is reported is what a check of the whole result finds
            double h = o.UsedCellSize;
            MeshOffset.Cover all = MeshOffset.cover_offset(m, new DMeshAABBTree3(m, true), o.Result, -Ad, h, 0.5 * h * (1 + 1e-9), true, () => false);
            Assert.True(all.Bound > 0.5 * h);
            Assert.InRange(o.MissingBound, all.Bound * (1 - 1e-9), double.MaxValue);
        }

        [Fact]
        public void AgainInSerialAndScaled_ItIsTheSame()
        {
            DMesh3 m = Wedge(2.2, 0.8, 0.07);
            MeshOffset o = Run(m, -Ad);
            Assert.True(o.GradedSteps > 2);
            int steps = o.GradedSteps;
            DMesh3 first = o.Result;
            Assert.True(o.Compute());
            Assert.Equal(steps, o.GradedSteps);
            Assert.Equal("", Invariance.Difference(first, o.Result));
            MeshOffset serial = Run(m, -Ad, x => x.UseParallel = false);
            Assert.Equal("", Invariance.Difference(first, serial.Result));
            Assert.Equal((o.MissingRefineCells, o.MissingBound, o.BandDeviation, o.OffsetPointsChecked), (serial.MissingRefineCells, serial.MissingBound, serial.BandDeviation, serial.OffsetPointsChecked));
            foreach (Similarity s in Similarity.All()) {
                MeshOffset t = Run(Invariance.Transformed(m, s), s.ApplyLength(-Ad));
                Assert.True(t.SurfaceComplete && t.BandCertified, $"{s.Name}: {t.RefineRejectReason} {t.MissingPoints} {t.UncertifiedTriangles}");
                if (s.IsExact) Assert.Equal("", Invariance.Difference(first, Invariance.MappedBack(t.Result, s)));
            }
        }

        // a cancel in any step gives the steps before it, closed and with what is missing
        [Fact]
        public void ACancelInAStep_GivesTheStepsBefore()
        {
            DMesh3 m = Wedge(2.2, 0.8, 0.07);
            var factors = new HashSet<int>();
            for (int k = 0; k < 6; ++k) {
                int stop = k, now = 0;
                MeshOffset o = Run(m, -Ad, x => x.CancelF = () => x.GradedSteps > stop && ++now > 2);
                Assert.Equal("cancelled", o.RefineRejectReason);
                Assert.False(o.SurfaceComplete);
                factors.Add(o.MissingRefineFactor);
            }
            Assert.True(factors.Count > 2, string.Join(" ", factors));
        }
    }
}
