// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary> QuadRemesher.ResultCheck (#2535): a result that closes but has a folded face or lies far from the input is reported, or refused, on request. </summary>
    public class QuadRemesherResultCheckTests
    {
        // a plate of 1 x 1 x 0.2, every side 10 x 10: the remesher closes it at an edge of 0.04 of the diagonal, but cuts off a corner with a crossed hexagon
        static DMesh3 Plate()
        {
            var m = new DMesh3();
            var ids = new System.Collections.Generic.Dictionary<(int, int, int), int>();
            int V(int i, int j, int k)
            {
                if (!ids.TryGetValue((i, j, k), out int id)) ids[(i, j, k)] = id = m.AppendVertex(new Vector3d(i / 10.0, j / 10.0, k / 50.0));
                return id;
            }
            void Q(int a, int b, int c, int d) { m.AppendTriangle(a, b, c); m.AppendTriangle(a, c, d); }
            for (int i = 0; i < 10; ++i) for (int j = 0; j < 10; ++j) {
                Q(V(0, i, j), V(0, i, j + 1), V(0, i + 1, j + 1), V(0, i + 1, j));
                Q(V(10, i, j), V(10, i + 1, j), V(10, i + 1, j + 1), V(10, i, j + 1));
                Q(V(i, 0, j), V(i + 1, 0, j), V(i + 1, 0, j + 1), V(i, 0, j + 1));
                Q(V(i, 10, j), V(i, 10, j + 1), V(i + 1, 10, j + 1), V(i + 1, 10, j));
                Q(V(i, j, 0), V(i, j + 1, 0), V(i + 1, j + 1, 0), V(i + 1, j, 0));
                Q(V(i, j, 10), V(i + 1, j, 10), V(i + 1, j + 1, 10), V(i, j + 1, 10));
            }
            return m;
        }

        static DMesh3 Sphere() => new Sphere3Generator_NormalizedCube { Radius = 1, EdgeVertices = 16 }.Generate().MakeDMesh();

        static QuadRemesher Run(DMesh3 m, double edge, QuadResultCheckMode mode, double maxDistance = 1)
        {
            var qr = new QuadRemesher(m) { TargetEdgeLength = edge, ResultCheck = mode, MaxResultDistance = maxDistance, RetryNotClean = false };
            qr.Compute();
            return qr;
        }

        static double Folding(DMesh3 plate) => 0.07 * plate.CachedBounds.DiagonalLength;   // (this edge gives one folded face, 0.03 to 0.06 and 0.08 give none)

        static void AssertSameFaces(DPolyMesh a, DPolyMesh b)
        {
            Assert.Equal(a.VertexCount, b.VertexCount); Assert.Equal(a.FaceCount, b.FaceCount);
            for (int v = 0; v < a.VertexCount; ++v) Assert.Equal(a.GetVertex(v), b.GetVertex(v));
            for (int f = 0; f < a.FaceCount; ++f) Assert.Equal(a.GetFace(f), b.GetFace(f));
        }

        [Fact]
        public void FoldedResult_IsReportedOrRefused_AndTheFacesStayTheSame()
        {
            DMesh3 m = Plate();
            QuadRemesher off = Run(m, Folding(m), QuadResultCheckMode.Off), report = Run(m, Folding(m), QuadResultCheckMode.Report), refuse = Run(m, Folding(m), QuadResultCheckMode.Refuse);
            Assert.Equal(QuadRemeshStatus.Success, off.Status);
            Assert.True(off.FoldedFaces == -1 && double.IsNaN(off.ResultDistance));
            Assert.Equal(QuadRemeshStatus.Success, report.Status);
            Assert.Null(report.Error);
            Assert.True(report.FoldedFaces > 0 && report.ResultDistance > 0 && report.ResultDistance < 1, report.FoldedFaces + " " + report.ResultDistance);
            Assert.Equal(QuadRemeshStatus.NotClean, refuse.Status);
            Assert.Contains(report.NotCleanReason, refuse.Error);
            Assert.Contains("1 folded faces", report.NotCleanReason);
            Assert.Null(off.NotCleanReason);
            Assert.True(!refuse.Success && refuse.FoldedFaces == report.FoldedFaces && refuse.ResultDistance == report.ResultDistance);
            AssertSameFaces(off.Result, report.Result);
            AssertSameFaces(off.Result, refuse.Result);
        }

        [Fact]
        public void CleanResult_PassesTheCheck_AndTheLimitOfTheDistanceIsUsed()
        {
            DMesh3 m = Sphere();
            QuadRemesher clean = Run(m, 0.25, QuadResultCheckMode.Refuse);
            Assert.Equal(QuadRemeshStatus.Success, clean.Status);
            Assert.Equal(0, clean.FoldedFaces);
            Assert.True(clean.Result.ToDMesh3(out _).IsClosed());
            double independent = clean.ResultDeviation(out _);   // vertex samples, a lower bound
            Assert.InRange(clean.ResultDistance, independent, 0.5);
            QuadRemesher strict = Run(m, 0.25, QuadResultCheckMode.Refuse, 0.9 * clean.ResultDistance);
            Assert.Equal(QuadRemeshStatus.NotClean, strict.Status);
            Assert.Contains("MaxResultDistance", strict.Error);
            Assert.Equal(QuadRemeshStatus.Success, Run(m, 0.25, QuadResultCheckMode.Refuse, double.PositiveInfinity).Status);
        }

        static QuadRemesher Retry(DMesh3 m, double edge, double maxDistance = 1, QuadResultCheckMode mode = QuadResultCheckMode.Refuse)
        {
            var qr = new QuadRemesher(m) { TargetEdgeLength = edge, ResultCheck = mode, MaxResultDistance = maxDistance, RetryNotClean = true };
            qr.Compute();
            return qr;
        }

        // the first try has a folded face; the result of the second is that of a run at the finer edge, judged against the edge asked for
        [Fact]
        public void RetryNotClean_TakesTheFirstCleanFinerRun()
        {
            DMesh3 m = Plate();
            double edge = Folding(m);
            foreach (QuadResultCheckMode mode in new[] { QuadResultCheckMode.Report, QuadResultCheckMode.Refuse }) {
                QuadRemesher q = Retry(m, edge, 1, mode);
                Assert.True(q.Status == QuadRemeshStatus.Success && q.FoldedFaces == 0 && q.NotCleanReason == null && q.Error == null, q.Status + " " + q.Error);
                Assert.True(q.FinerScale == 0.85 && q.TargetEdgeLength == edge && ReferenceEquals(q.Mesh, m) && q.RetryNotClean && q.ResultCheck == mode);
                Assert.True(q.Result.ToDMesh3(out _).IsClosed());
                QuadRemesher direct = Run(m, 0.85 * edge, QuadResultCheckMode.Report);
                Assert.Equal(direct.Result.FaceCount, q.Result.FaceCount);
                Assert.Equal(0.85 * direct.ResultDistance, q.ResultDistance, 2);   // (in units of the edge asked for)
                Assert.Equal(QuadRemeshStatus.Success, q.Compute());   // (the same again on one instance)
                Assert.True(q.FinerScale == 0.85 && q.FoldedFaces == 0 && q.Result.FaceCount == direct.Result.FaceCount);
            }
        }

        [Fact]
        public void RetryNotClean_GoesOnToTheSecondScale()
        {
            DMesh3 m = Sphere();
            double a = Run(m, 0.3, QuadResultCheckMode.Report).ResultDistance, b = 0.85 * Run(m, 0.255, QuadResultCheckMode.Report).ResultDistance, c = 0.75 * Run(m, 0.225, QuadResultCheckMode.Report).ResultDistance;
            Assert.True(c < Math.Min(a, b), a + " " + b + " " + c);
            QuadRemesher q = Retry(m, 0.3, 0.5 * (c + Math.Min(a, b)));
            Assert.True(q.Success && q.FinerScale == 0.75, q.Status + " " + q.FinerScale);
        }

        [Fact]
        public void RetryNotClean_KeepsTheFirstResult_WhenNoRunIsClean_OrTheFirstIs()
        {
            DMesh3 m = Plate();
            QuadRemesher first = Run(m, Folding(m), QuadResultCheckMode.Refuse, 1e-9), q = Retry(m, Folding(m), 1e-9);
            Assert.Equal(QuadRemeshStatus.NotClean, q.Status);
            Assert.True(q.FinerScale == 1 && q.Error == first.Error && q.FoldedFaces == first.FoldedFaces && q.ResultDistance == first.ResultDistance);
            AssertSameFaces(first.Result, q.Result);
            QuadRemesher clean = Retry(Sphere(), 0.25);
            Assert.True(clean.Success && clean.FinerScale == 1);
            AssertSameFaces(Run(Sphere(), 0.25, QuadResultCheckMode.Off).Result, clean.Result);
            QuadRemesher off = Retry(m, Folding(m), 1, QuadResultCheckMode.Off);   // (without the check there is no second try)
            Assert.Equal(1.0, off.FinerScale);
            AssertSameFaces(first.Result, off.Result);
        }

        [Fact]
        public void RetryNotClean_IsForClosedInputsOnly()
        {
            DMesh3 m = Sphere();
            m.RemoveTriangle(m.TriangleIndices().First());
            double first = Run(m, 0.3, QuadResultCheckMode.Report).ResultDistance, finer = 0.75 * Run(m, 0.225, QuadResultCheckMode.Report).ResultDistance;
            Assert.True(finer < first);   // (a finer run would be clean at this limit)
            QuadRemesher q = Retry(m, 0.3, 0.5 * (first + finer));
            Assert.True(q.Status == QuadRemeshStatus.NotClean && q.FinerScale == 1, q.Status + " " + q.FinerScale);
        }

        [Fact]
        public void RetryNotClean_IsInvariant()
        {
            DMesh3 m = Plate();
            double edge = Folding(m);
            QuadRemesher reference = Retry(m, edge);
            foreach (Similarity s in Similarity.All()) {
                QuadRemesher q = Retry(Invariance.Transformed(m, s), s.ApplyLength(edge));
                if (s.IsExact) {
                    Assert.True(q.Status == reference.Status && q.FinerScale == reference.FinerScale && q.ResultDistance == reference.ResultDistance, s + ": " + q.Error);
                    Assert.Equal(reference.Result.VertexCount, q.Result.VertexCount);
                    for (int v = 0; v < q.Result.VertexCount; ++v) Assert.Equal(reference.Result.GetVertex(v), s.Inverse(q.Result.GetVertex(v)));
                }
                Assert.Equal(q.NotCleanReason == null, q.Success);   // (a rotation can change the faces)
                Assert.True(!q.Success || q.FoldedFaces == 0 && q.ResultDistance <= 1);
            }
        }

        // a throw in a run of the second try leaves no result, like a throw in the first run (#1786)
        [Fact]
        public void RetryNotClean_ThatThrows_LeavesNoResult()
        {
            DMesh3 m = Plate();
            int calls = 0, throwAt = int.MaxValue;
            double edge = Folding(m);
            var q = new QuadRemesher(m) { TargetEdgeLength = edge, ResultCheck = QuadResultCheckMode.Refuse, MaxResultDistance = 1e-9, Parallel = false, SizeFunction = p => ++calls >= throwAt ? throw new InvalidOperationException("size") : edge, RetryNotClean = false };
            Assert.Equal(QuadRemeshStatus.NotClean, q.Compute());
            throwAt = calls + 1; calls = 0;
            q.RetryNotClean = true;
            Assert.ThrowsAny<Exception>(() => q.Compute());
            Assert.True(q.Status == QuadRemeshStatus.NotComputed && q.Result == null && q.FoldedFaces == -1 && double.IsNaN(q.ResultDistance) && q.NotCleanReason == null, q.Status.ToString());
        }

        [Fact]
        public void RetryNotClean_ScalesTheSizeFunction_AndGivesItBack()
        {
            DMesh3 m = new Sphere3Generator_NormalizedCube { Radius = 10, EdgeVertices = 16 }.Generate().MakeDMesh();   // (longest edge in [1, 2): no unit scaling, so nothing else gives the function back)
            Func<Vector3d, double> size = p => 3;
            QuadRemesher Sized(double edge, double max, bool retry) { var q = new QuadRemesher(m) { TargetEdgeLength = edge, SizeFunction = size, ResultCheck = QuadResultCheckMode.Report, MaxResultDistance = max, RetryNotClean = retry }; q.Compute(); return q; }
            QuadRemesher first = Sized(3, 1, false);
            QuadRemesher q2 = Sized(3, 0.8 * first.ResultDistance, true);
            Assert.True(q2.Success && q2.NotCleanReason == null && q2.FinerScale < 1, q2.NotCleanReason);
            Assert.True(q2.Result.FaceCount > 1.2 * first.Result.FaceCount, first.Result.FaceCount + " " + q2.Result.FaceCount);
            Assert.Same(size, q2.SizeFunction);
        }

        // a pure-quad result that is too far away is not replaced by a clean one with other faces
        [Fact]
        public void RetryNotClean_DoesNotGiveUpPureQuads()
        {
            DMesh3 m = Plate();
            double edge = 0.06 * m.CachedBounds.DiagonalLength;
            QuadRemesher Pure(double e, bool retry) { var q = new QuadRemesher(m) { TargetEdgeLength = e, PureQuads = true, ResultCheck = QuadResultCheckMode.Report, RetryNotClean = retry }; q.Compute(); return q; }
            QuadRemesher first = Pure(edge, false), finer = Pure(0.75 * edge, false), q2 = Pure(edge, true);
            Assert.True(first.PureQuadStatus == PureQuadStatus.Success && first.NotCleanReason != null, first.PureQuadStatus + " " + first.NotCleanReason);
            Assert.True(finer.PureQuadStatus != PureQuadStatus.Success && finer.NotCleanReason == null, finer.PureQuadStatus + " " + finer.NotCleanReason);
            Assert.True(q2.PureQuadStatus == PureQuadStatus.Success && q2.FinerScale == 1 && q2.NotCleanReason == first.NotCleanReason, q2.PureQuadStatus + " " + q2.FinerScale);
            AssertSameFaces(first.Result, q2.Result);
        }

        // the field belongs to the given edge: no second try
        [Fact]
        public void RetryNotClean_IsNotForASuppliedField()
        {
            DMesh3 m = Sphere();
            var field = new CrossField(m); field.Compute();
            QuadRemesher Given(double max) { var q = new QuadRemesher(m) { TargetEdgeLength = 0.3, Field = field, ResultCheck = QuadResultCheckMode.Report, MaxResultDistance = max, RetryNotClean = true }; q.Compute(); return q; }
            QuadRemesher first = Given(1);
            Assert.True(first.Success, first.Error);
            Assert.Equal(1.0, Given(0.8 * first.ResultDistance).FinerScale);
        }

        static QuadRemesher Default(DMesh3 m, double edge, Action<QuadRemesher> set = null)
        {
            var qr = new QuadRemesher(m) { TargetEdgeLength = edge };
            set?.Invoke(qr);
            qr.Compute();
            return qr;
        }

        // the default (owner 2026-12-22): folds are repaired by the second try or refused, a distance above the limit is reported
        [Fact]
        public void Default_RepairsAFoldedResult()
        {
            DMesh3 m = Plate();
            var untouched = new QuadRemesher(m);
            Assert.True(untouched.ResultCheck == QuadResultCheckMode.RefuseFolded && untouched.RetryNotClean && untouched.MaxResultDistance == 1);
            QuadRemesher q = Default(m, Folding(m));
            Assert.True(q.Success && q.FinerScale == 0.85 && q.FoldedFaces == 0 && q.NotCleanReason == null, q.Status + " " + q.Error);
            QuadRemesher report = Default(m, Folding(m), x => x.ResultCheck = QuadResultCheckMode.Report);   // (Report keeps the second try, too)
            AssertSameFaces(q.Result, report.Result);
            var again = new PolyRemeshCheck(m, q.Result, Folding(m));
            Assert.True(again.Compute() && again.FoldedFaces == 0 && again.Hausdorff <= 1 && !again.InsideOut);
            Assert.True(q.Result.ToDMesh3(out _).IsClosed());
        }

        [Fact]
        public void Default_RefusesAFoldedResult_WithoutASecondTry()
        {
            DMesh3 m = Plate();
            QuadRemesher q = Default(m, Folding(m), x => x.RetryNotClean = false);
            Assert.Equal(QuadRemeshStatus.NotClean, q.Status);
            Assert.True(q.FoldedFaces == 1 && q.Error.Contains("1 folded faces") && q.Result != null, q.Error);
            AssertSameFaces(Run(m, Folding(m), QuadResultCheckMode.Off).Result, q.Result);
            // a caller who takes open results (ClosedOutputGuard off) gets a folded one too, with the count
            QuadRemesher unguarded = Default(m, 0.09 * m.CachedBounds.DiagonalLength, x => { x.RetryNotClean = false; x.ClosedOutputGuard = false; });
            Assert.True(unguarded.Success && unguarded.FoldedFaces == 1 && unguarded.NotCleanReason != null, unguarded.Status + " " + unguarded.FoldedFaces);
        }

        [Fact]
        public void Default_OnlyReportsTheDistance()
        {
            DMesh3 m = Sphere();
            QuadRemesher off = Run(m, 0.25, QuadResultCheckMode.Off), q = Default(m, 0.25, x => x.MaxResultDistance = 1e-9);
            Assert.True(q.Success && q.Error == null && q.FoldedFaces == 0 && q.FinerScale == 1, q.Status + " " + q.FinerScale);
            Assert.Contains("MaxResultDistance", q.NotCleanReason);
            AssertSameFaces(off.Result, q.Result);
        }

        // nothing is clean at this limit, but the runs of the second try have no fold: the nearer one is taken by the default, Refuse keeps the first
        [Fact]
        public void Default_PrefersAResultWithoutFolds()
        {
            DMesh3 m = Plate();
            double edge = Folding(m);
            double near85 = 0.85 * Run(m, 0.85 * edge, QuadResultCheckMode.Report).ResultDistance, near75 = 0.75 * Run(m, 0.75 * edge, QuadResultCheckMode.Report).ResultDistance;
            Assert.Equal(0, Run(m, 0.75 * edge, QuadResultCheckMode.Report).FoldedFaces);
            QuadRemesher q = Default(m, edge, x => x.MaxResultDistance = 1e-9);
            Assert.True(q.Success && q.FoldedFaces == 0 && q.NotCleanReason != null, q.Status + " " + q.Error);
            Assert.Equal(near85 <= near75 ? 0.85 : 0.75, q.FinerScale);
            Assert.Equal(Math.Min(near85, near75), q.ResultDistance, 1);
            Assert.True(q.Success && Default(m, edge, x => { x.MaxResultDistance = 1e-9; x.ResultCheck = QuadResultCheckMode.Report; }).FinerScale == 1);
        }

        [Fact]
        public void Default_TakesNoOtherFoldedResult()
        {
            // folded at the edge and at 0.85 of it, not closed at 0.75: the first result stays, refused
            DMesh3 thin = Plate();
            MeshTransforms.Scale(thin, new Vector3d(1, 1, 0.25), Vector3d.Zero);
            double edge = 0.135 * thin.CachedBounds.DiagonalLength;
            Assert.True(Run(thin, edge, QuadResultCheckMode.Report).FoldedFaces > 0 && Run(thin, 0.85 * edge, QuadResultCheckMode.Report).FoldedFaces > 0);
            Assert.Equal(QuadRemeshStatus.NoFaces, Run(thin, 0.75 * edge, QuadResultCheckMode.Report).Status);
            // (with the copy that keeps walls the thin plate closes without a fold, and the clean-result volume fallback keeps its volume at FinerScale == 1)
            QuadRemesher walls = Default(thin, edge);
            Assert.True(walls.Success && walls.FoldedFaces == 0 && walls.NotCleanReason == null && walls.SelfIntersections == 0 && walls.VolumeRatio >= QuadRemesher.MinFallbackVolumeRatio,
                walls.Status + " " + walls.NotCleanReason + " vol=" + walls.VolumeRatio);
            Assert.True(walls.Result.ToDMesh3(out _).IsClosed());
            QuadRemesher q = Default(thin, edge, x => x.RemeshedCopyKeepsWalls = false);
            Assert.True(q.Status == QuadRemeshStatus.NotClean && q.FinerScale == 1 && q.FoldedFaces > 0, q.Status + " " + q.FinerScale);
            AssertSameFaces(Run(thin, edge, QuadResultCheckMode.Off).Result, q.Result);

            // folded at the edge and at 0.75 of it, where it is nearer than without folds at 0.85: that at 0.85 is taken
            DMesh3 narrow = Plate();
            MeshTransforms.Scale(narrow, new Vector3d(0.6, 1, 0.25), Vector3d.Zero);
            edge = 0.17 * narrow.CachedBounds.DiagonalLength;
            QuadRemesher near85 = Run(narrow, 0.85 * edge, QuadResultCheckMode.Report), near75 = Run(narrow, 0.75 * edge, QuadResultCheckMode.Report);
            Assert.True(near85.Success && near85.FoldedFaces == 0 && near75.FoldedFaces > 0 && 0.75 * near75.ResultDistance < 0.85 * near85.ResultDistance);
            q = Default(narrow, edge, x => x.MaxResultDistance = 1e-9);
            Assert.True(q.Success && q.FinerScale == 0.85 && q.FoldedFaces == 0, q.Status + " " + q.FinerScale);
        }

        [Fact]
        public void Default_OnlyReportsAnOpenInput()
        {
            DMesh3 m = Plate();
            double edge = 0.065 * m.CachedBounds.DiagonalLength;
            foreach (int t in m.TriangleIndices().ToList()) if (m.GetTriCentroid(t).x > 0.75) m.RemoveTriangle(t);
            QuadRemesher off = Run(m, edge, QuadResultCheckMode.Off), q = Default(m, edge);
            Assert.True(q.Success && q.FoldedFaces == 1 && q.FinerScale == 1 && q.NotCleanReason != null, q.Status + " " + q.FoldedFaces);
            AssertSameFaces(off.Result, q.Result);
        }

        [Fact]
        public void Default_IsInvariantAndDeterministic()
        {
            DMesh3 m = Plate();
            double edge = Folding(m);
            QuadRemesher reference = Default(m, edge), serial = Default(m, edge, x => x.Parallel = false);
            AssertSameFaces(reference.Result, serial.Result);
            Assert.Equal(QuadRemeshStatus.Success, serial.Compute());
            AssertSameFaces(reference.Result, serial.Result);
            foreach (Similarity s in Similarity.All()) {
                QuadRemesher q = Default(Invariance.Transformed(m, s), s.ApplyLength(edge));
                if (s.IsExact) {
                    Assert.True(q.Status == reference.Status && q.FinerScale == reference.FinerScale && q.Result.VertexCount == reference.Result.VertexCount, s + ": " + q.Error);
                    for (int v = 0; v < q.Result.VertexCount; ++v) Assert.Equal(reference.Result.GetVertex(v), s.Inverse(q.Result.GetVertex(v)));
                }
                Assert.True(q.Success ? q.FoldedFaces == 0 : q.Status == QuadRemeshStatus.NotClean && q.FoldedFaces > 0, s + ": " + q.Status);
            }
        }

        [Fact]
        public void InvalidLimit_IsRefused_OnlyWithTheCheck()
        {
            foreach (double bad in new[] { 0, -1, double.NaN }) {
                Assert.Equal(QuadRemeshStatus.InvalidInput, Run(Sphere(), 0.25, QuadResultCheckMode.Refuse, bad).Status);
                Assert.Equal(QuadRemeshStatus.InvalidInput, Run(Sphere(), 0.25, QuadResultCheckMode.Report, bad).Status);
                Assert.Equal(QuadRemeshStatus.Success, Run(Sphere(), 0.25, QuadResultCheckMode.Off, bad).Status);
            }
        }

        [Fact]
        public void Compute_TwiceOnOneInstance_ForgetsTheFirstCheck()
        {
            DMesh3 m = Plate();
            var qr = new QuadRemesher(m) { TargetEdgeLength = Folding(m), ResultCheck = QuadResultCheckMode.Refuse, RetryNotClean = false };
            Assert.Equal(QuadRemeshStatus.NotClean, qr.Compute());
            int folded = qr.FoldedFaces; double distance = qr.ResultDistance;
            Assert.Equal(QuadRemeshStatus.NotClean, qr.Compute());
            Assert.True(folded == qr.FoldedFaces && distance == qr.ResultDistance);
            qr.TargetEdgeLength = 0.05 * m.CachedBounds.DiagonalLength;
            Assert.Equal(QuadRemeshStatus.Success, qr.Compute());
            Assert.Equal(0, qr.FoldedFaces);
            qr.ResultCheck = QuadResultCheckMode.Off;
            Assert.Equal(QuadRemeshStatus.Success, qr.Compute());
            Assert.True(qr.FoldedFaces == -1 && double.IsNaN(qr.ResultDistance));
        }

        [Fact]
        public void Check_IsInvariant()
        {
            DMesh3 m = Plate();
            double edge = Folding(m);
            QuadRemesher reference = Run(m, edge, QuadResultCheckMode.Refuse);
            foreach (Similarity s in Similarity.All()) {
                QuadRemesher q = Run(Invariance.Transformed(m, s), s.ApplyLength(edge), QuadResultCheckMode.Refuse);
                if (s.IsExact) Assert.True(q.Status == reference.Status && q.FoldedFaces == reference.FoldedFaces && q.ResultDistance == reference.ResultDistance && q.Error == reference.Error, s + ": " + q.Error);
                // (a rotation or a shift can change the faces: the verdict must agree with its own counts, and the same faces moved back must get the same count)
                DPolyMesh back = new DPolyMesh();
                for (int v = 0; v < q.Result.VertexCount; ++v) back.AppendVertex(s.Inverse(q.Result.GetVertex(v)));
                for (int f = 0; f < q.Result.FaceCount; ++f) back.AppendFace(q.Result.GetFace(f), 0);
                var again = new PolyRemeshCheck(m, back, edge);
                Assert.True(again.Compute());
                Assert.Equal(again.FoldedFaces, q.FoldedFaces);
                Assert.True(Math.Abs(again.Hausdorff - q.ResultDistance) < 0.02, s + ": " + again.Hausdorff + " " + q.ResultDistance);
                Assert.Equal(q.FoldedFaces > 0 || !(q.ResultDistance <= 1) ? QuadRemeshStatus.NotClean : QuadRemeshStatus.Success, q.Status);
            }
        }

        [Fact]
        public void PolyRemeshCheck_GivesTheSameBits_AtEveryPowerOfTwo()
        {
            DMesh3 m = Plate();
            double edge = Folding(m);
            DPolyMesh r = Run(m, edge, QuadResultCheckMode.Off).Result;
            var reference = new PolyRemeshCheck(m, r, edge);
            Assert.True(reference.Compute() && reference.FoldedFaces == 1);
            foreach (int k in new[] { -900, -600, -300, -50, -1, 1, 60, 300, 510, 900 }) {
                var mk = new DMesh3(m); var rk = new DPolyMesh();
                Func<Vector3d, Vector3d> scale = p => new Vector3d(ExactPoint3.ScaleB(p.x, k), ExactPoint3.ScaleB(p.y, k), ExactPoint3.ScaleB(p.z, k));
                foreach (int v in m.VertexIndices()) mk.SetVertex(v, scale(m.GetVertex(v)));
                for (int v = 0; v < r.VertexCount; ++v) rk.AppendVertex(scale(r.GetVertex(v)));
                for (int f = 0; f < r.FaceCount; ++f) rk.AppendFace(r.GetFace(f), 0);
                var c = new PolyRemeshCheck(mk, rk, ExactPoint3.ScaleB(edge, k));
                Assert.True(c.Compute());
                Assert.True(c.CrossedFaces.SetEquals(reference.CrossedFaces) && c.OpposedFaces.SetEquals(reference.OpposedFaces) && c.LayeredFaces.SetEquals(reference.LayeredFaces)
                    && c.DegenerateFaces.Count == 0 && c.InsideOut == reference.InsideOut && c.Hausdorff == reference.Hausdorff, "2^" + k + ": folded " + c.FoldedFaces + " h " + c.Hausdorff);
            }
        }

        [Fact]
        public void EveryReason_IsNamed()
        {
            DMesh3 m = Sphere();
            DPolyMesh good = Run(m, 0.25, QuadResultCheckMode.Off).Result;
            string Why(DMesh3 input, DPolyMesh r) { var c = new PolyRemeshCheck(input, r, 0.25); return QuadRemesher.CleanRefusal(c.Compute() ? c : null, 1); }
            bool Folded(DPolyMesh r) { var c = new PolyRemeshCheck(m, r, 0.25); Assert.True(c.Compute()); return QuadRemesher.IsFolded(c); }
            Assert.Null(Why(m, good));
            Assert.Equal("the check could not run", Why(m, null));
            var flipped = new DPolyMesh(); var degenerate = new DPolyMesh();
            for (int v = 0; v < good.VertexCount; ++v) { flipped.AppendVertex(good.GetVertex(v)); degenerate.AppendVertex(good.GetVertex(v)); }
            for (int f = 0; f < good.FaceCount; ++f) { flipped.AppendFace(Enumerable.Reverse(good.GetFace(f)).ToArray(), 0); degenerate.AppendFace(good.GetFace(f), 0); }
            Assert.Contains("inside out", Why(m, flipped));
            Assert.True(Folded(flipped) && !Folded(good) && QuadRemesher.IsFolded(new PolyRemeshCheck(m, good, 0.25) { InsideOut = true }));
            int a = good.GetFace(0)[0], b = good.GetFace(0)[1];
            degenerate.AppendFace(new[] { a, b, degenerate.AppendVertex(0.5 * (good.GetVertex(a) + good.GetVertex(b))) }, 0);   // (no area)
            Assert.Contains("1 degenerate faces", Why(m, degenerate));
            Assert.False(Folded(degenerate));
        }

        [Fact]
        public void IsolatedInputVertex_ThatIsNotFinite_DoesNotMatter()
        {
            DMesh3 m = Sphere();
            m.AppendVertex(new Vector3d(double.NaN, 0, 0));
            QuadRemesher q = Run(m, 0.25, QuadResultCheckMode.Refuse);
            Assert.True(q.Status == QuadRemeshStatus.Success && q.FoldedFaces == 0 && q.ResultDistance < 0.5, q.Status + " " + q.Error + " " + q.ResultDistance);
        }

        [Fact]
        public void Check_IsDeterministic()
        {
            DMesh3 m = Plate();
            DPolyMesh r = Run(m, Folding(m), QuadResultCheckMode.Off).Result;
            double[] h = Enumerable.Range(0, 4).AsParallel().Select(i => { var c = new PolyRemeshCheck(m, r, Folding(m)); c.Compute(); return c.HausdorffInputToResult + 10 * c.HausdorffResultToInput; }).ToArray();
            Assert.All(h, x => Assert.Equal(h[0], x));
        }

        [Fact]
        public void PolyRemeshCheck_WithoutAUsableMesh_ChecksNothing()
        {
            DMesh3 m = Plate();
            DPolyMesh r = Run(m, Folding(m), QuadResultCheckMode.Off).Result;
            var c = new PolyRemeshCheck(m, r, Folding(m));
            Assert.True(c.Compute() && c.FoldedFaces > 0);
            foreach (Action<PolyRemeshCheck> spoil in new Action<PolyRemeshCheck>[] { x => x.Input = null, x => x.Result = null, x => x.Input = new DMesh3(), x => x.EdgeLength = 0, x => x.EdgeLength = double.NaN, x => x.EdgeLength = double.PositiveInfinity }) {
                c.Input = m; c.Result = r; c.EdgeLength = Folding(m);
                Assert.True(c.Compute());
                spoil(c);
                Assert.False(c.Compute());
                Assert.True(c.FoldedFaces == 0 && double.IsNaN(c.Hausdorff));
            }
            DMesh3 broken = Plate();
            broken.SetVertex(0, new Vector3d(double.NaN, 0, 0));
            Assert.False(new PolyRemeshCheck(broken, r, 1).Compute());
        }
    }
}
