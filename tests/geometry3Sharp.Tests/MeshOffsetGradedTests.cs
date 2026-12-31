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
            // (the repair by itself: no second run at half the cell)
            var o = new MeshOffset(m, d) { FallbackToFinerCell = false };
            set?.Invoke(o);
            Assert.True(o.Compute() || o.ResultStatus == MeshOffset.Status.LargePartMissing, o.ResultStatus.ToString());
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
        // a step goes on from the step before also where that was no better than the best one: it has to look at what that one misses, not at what the best one misses. Such a step with
        // a miss of its own is rare, so the second step is given one here: a point far from the others
        [Theory]
        [InlineData(0.5599, 0.5042, 0.0195, 33)] [InlineData(0.5417, 0.5072, 0.0005, 43)] [InlineData(0.5526, 0.5091, 0.0116, 31)] [InlineData(0.56, 0.5129, 0.0089, 15)]
        public void AStep_LooksAtAllThatTheStepBeforeMisses(double thick, double thin, double slope, int turn)
        {
            DMesh3 m = Plate(1.1, 0.55, thick, 0, 0);
            MeshEditor.Append(m, Plate(1.1, 0.55, thin, slope, 0.7));
            MeshTransforms.Rotate(m, Vector3d.Zero, Quaterniond.AxisAngleD(new Vector3d(1, 2, 3).Normalized, turn));
            Vector3d added = Vector3d.Zero;
            var others = new List<Vector3d>();
            int steps = 0, seen = 0;
            MeshOffset o = Run(m, -Ad, x => x.StepForTests = (before, after, nearby, cover) => {
                ++steps;
                if (steps <= 2) others.AddRange(cover.Missing.Concat(cover.Open));
                if (steps == 2) {
                    double far = 0;
                    foreach (Vector3d p in after.Vertices()) {
                        double near = others.Select(q => q.DistanceSquared(p)).DefaultIfEmpty(double.MaxValue).Min();
                        if (near > far) { far = near; added = p; }
                    }
                    Assert.True(far > 0.09, $"{far}");
                    cover.Missing.Add(added);
                    cover.Bound = 1;
                } else if (steps == 3) {
                    Assert.True(nearby != null, "all is checked again");
                    if (nearby(added)) ++seen;
                }
            });
            Assert.True(steps > 2 && seen == 1, $"{steps} {seen}");
            AssertTrue(m, -Ad, o);
        }

        // Far from the origin the triangles of the steps can cross after the way back. Then the rounds that cut everything again are tried on the same grid: a result that they complete stays complete
        [Theory]
        [InlineData(25)] [InlineData(83)] [InlineData(85)] [InlineData(104)] [InlineData(113)] [InlineData(127)]
        public void FarFromTheOrigin_AResultThatTheRoundsComplete_IsNotLost(int i)
        {
            DMesh3 m = FarBlockWithPlate(i);
            MeshOffset rounds = Run(m, -Ad, o => o.GradedRounds = false), steps = Run(m, -Ad);
            Assert.True(rounds.SurfaceComplete && rounds.BandCertified);
            Assert.True(steps.SurfaceComplete && steps.BandCertified && steps.SelfIntersectionFree, $"{steps.RefineRejectReason} {steps.MissingPoints}");
            DMesh3 first = steps.Result;
            Assert.True(steps.Compute());
            Assert.Equal("", Invariance.Difference(first, steps.Result));
            Assert.Equal("", Invariance.Difference(first, Run(m, -Ad, o => o.UseParallel = false).Result));
        }

        // a time limit that ends while the rounds are tried after the steps: what is returned does not cross itself
        [Theory]
        [InlineData(25)] [InlineData(113)]
        public void FarFromTheOrigin_ACancelAfterTheSteps_NeverGivesCrossings(int i)
        {
            DMesh3 m = FarBlockWithPlate(i);
            int results = 0;
            foreach (int calls in new[] { 1, 4, 16, 64 }) {
                int seen = 0;
                var o = new MeshOffset(m, -Ad) { FallbackToFinerCell = false, UseParallel = false };
                o.CancelF = () => o.PhaseMilliseconds.ContainsKey("refinemissing") && ++seen > calls;
                if (!o.Compute() && o.ResultStatus != MeshOffset.Status.LargePartMissing) {
                    Assert.Equal(MeshOffset.Status.Cancelled, o.ResultStatus);
                    continue;
                }
                ++results;
                Assert.True(o.SelfIntersectionFree);
                Assert.Equal("", MeshRobustRepair.NotCleanReason(o.Result, checkSelfIntersections: true) ?? "");
                if (o.SurfaceComplete) AssertTrue(m, -Ad, o); else Assert.Equal("cancelled", o.RefineRejectReason);
            }
            Assert.True(results > 1, $"{results}");
        }

        // a time limit in the second try leaves a part of its rounds: the statements are those of that mesh, not of the steps before it
        [Theory]
        [InlineData(500)] [InlineData(620)] [InlineData(800)] [InlineData(1000)]
        public void FarFromTheOrigin_ACancelInTheSecondTry_SaysWhatIsTrue(int calls)
        {
            DMesh3 m = FarBlockWithPlate(104);
            int seen = 0;
            var o = new MeshOffset(m, -Ad) { FallbackToFinerCell = false, UseParallel = false };
            o.CancelF = () => o.PhaseMilliseconds.ContainsKey("refinemissing") && ++seen > calls;
            Assert.True(o.Compute());
            Assert.Equal("cancelled", o.RefineRejectReason);
            Assert.True(o.MissingRefineFactor > 1 && o.SelfIntersectionFree);
            double tol = 0.5 * o.UsedCellSize * (1 + 1e-9);
            MeshOffset.Cover all = MeshOffset.cover_offset(m, new DMeshAABBTree3(m, true), o.Result, -Ad, o.UsedCellSize, tol, true, () => false);
            Assert.True(all.Bound <= Math.Max(tol, o.MissingBound * (1 + 1e-6)), $"{all.Bound} {o.MissingBound}");
            Assert.Equal(all.Missing.Count == 0 && all.Open.Count == 0, o.SurfaceComplete);
        }

        // an exception of the caller's CancelF leaves nothing behind for the next run on the instance
        [Fact]
        public void FarFromTheOrigin_AnExceptionInTheSecondTry_ChangesNoLaterRun()
        {
            DMesh3 m = FarBlockWithPlate(104);
            MeshOffset fresh = new MeshOffset(m, -Ad) { FallbackToFinerCell = false }, o = new MeshOffset(m, -Ad) { FallbackToFinerCell = false, UseParallel = false };
            Assert.True(fresh.Compute() && fresh.GradedSteps > 0);
            int seen = 0;
            o.CancelF = () => o.PhaseMilliseconds.ContainsKey("refinemissing") && ++seen > 5 ? throw new InvalidOperationException("stop") : false;
            Assert.Throws<InvalidOperationException>(() => o.Compute());
            o.CancelF = () => false;
            Assert.True(o.Compute());
            Assert.Equal(fresh.GradedSteps, o.GradedSteps);
            Assert.Equal("", Invariance.Difference(fresh.Result, o.Result));
        }

        static DMesh3 FarBlockWithPlate(int i)
        {
            var q = new Random(50000 + i);
            double thick = 0.5 + 0.0625 * (0.05 + 0.8 * q.NextDouble());
            Func<Vector3d, Vector3d, DMesh3> box = (lo, hi) => new TrivialBox3Generator { Box = new Box3d(new AxisAlignedBox3d(lo.x, lo.y, lo.z, hi.x, hi.y, hi.z)), NoSharedVertices = false }.Generate().MakeDMesh();
            var u = new ExactMeshBoolean(box(Vector3d.Zero, new Vector3d(1.2, 1.2, 1.2)), box(new Vector3d(1, 0.1, 0.3), new Vector3d(1.7, 1, 0.3 + thick)), ExactMeshBoolean.Operations.Union);
            Assert.True(u.Compute());
            DMesh3 m = u.Result;
            MeshTransforms.Rotate(m, Vector3d.Zero, Quaterniond.AxisAngleD(new Vector3d(q.NextDouble() - 0.5, q.NextDouble() - 0.5, q.NextDouble() - 0.5).Normalized, 60 * q.NextDouble()));
            MeshTransforms.Translate(m, new Vector3d(3e5 * (1 + q.NextDouble()), 5e5 * (1 + q.NextDouble()), 100 * q.NextDouble()));
            return m;
        }

        // where the steps end, the rounds start from the first contour again, with all that the steps refined: without those cells the thicker plate, which the first step completed, is
        // lost again, and only the places around the thinner one are checked. What the rounds say of the whole surface has to be true
        [Theory]
        [InlineData(1, 0.5585, 0.5074, 0.0014, 6)] [InlineData(1, 0.5599, 0.5042, 0.0195, 33)] [InlineData(2, 0.5591, 0.5056, 0.004, 8)] [InlineData(2, 0.5524, 0.5009, 0.0059, 14)]
        public void AfterTheSteps_TheRoundsKeepWhatTheStepsCompleted(int steps, double thick, double thin, double slope, int turn)
        {
            DMesh3 m = Plate(1.1, 0.55, thick, 0, 0);
            MeshEditor.Append(m, Plate(1.1, 0.55, thin, slope, 0.7));
            MeshTransforms.Rotate(m, Vector3d.Zero, Quaterniond.AxisAngleD(new Vector3d(1, 2, 3).Normalized, turn));
            MeshOffset o = Run(m, -Ad, x => x.StepsForTests = steps);
            Assert.True(o.GradedSteps >= steps && o.MissingRefineFactor > (1 << steps), $"{o.GradedSteps} {o.MissingRefineFactor}");
            AssertTrue(m, -Ad, o);
        }

        // a box whose top rises by slope along x and slightly along y
        static DMesh3 Plate(double length, double width, double thickness, double slope, double y)
        {
            DMesh3 m = new TrivialBox3Generator { Box = new Box3d(new AxisAlignedBox3d(0, y, 0, length, y + width, 1)), NoSharedVertices = false }.Generate().MakeDMesh();
            foreach (int v in m.VertexIndices()) {
                Vector3d p = m.GetVertex(v);
                if (p.z > 0.5) m.SetVertex(v, new Vector3d(p.x, p.y, thickness + slope * p.x + 0.013 * (p.y - y)));
            }
            return m;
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
