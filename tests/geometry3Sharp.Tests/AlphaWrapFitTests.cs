using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// MeshAlphaWrap.FitToInput (issue #4474): the wrap snapped onto its input and refined where its triangles still lie away from it. The
    /// result is clean and of the wrap's topology, its volume and distances are far nearer to the input than those of the wrap and of
    /// the wrap that is only snapped onto it, a gap the wrap closed stays closed, a result that is worse than the plain wrap is not returned, and the result is the same for every
    /// MaxThreads and window.
    /// </summary>
    public class AlphaWrapFitTests
    {
        const double RelAlpha = 20, RelOffset = 500;

        static DMesh3 LShape() { return AlphaWrapFeaturePassTests.LShape(); }
        static DMesh3 Cubes(int nx, int ny, int nz, Func<int, int, int, bool> f) { return AlphaWrapFeaturePassTests.PolyCube(nx, ny, nz, f); }
        static DMesh3 Sphere(int n = 24)
        {
            DMesh3 m = new Sphere3Generator_NormalizedCube() { Radius = 1, EdgeVertices = n, NoSharedVertices = false }.Generate().MakeDMesh();
            return m;
        }
        // a block with a slot one cube wide, open at the top
        static DMesh3 Slotted() { return Cubes(9, 4, 5, (x, y, z) => !(x == 4 && z >= 2)); }

        static MeshAlphaWrap Wrap(DMesh3 input, bool fit, Action<MeshAlphaWrap> set = null, bool near = true)
        {
            var w = new MeshAlphaWrap(input) { SkipNearFacets = near, RelativeAlpha = RelAlpha, RelativeOffset = RelOffset, FitToInput = fit };
            set?.Invoke(w);
            Assert.True(w.Compute(), w.Error);
            return w;
        }

        static double Volume(DMesh3 m)
        {
            double v = 0;
            foreach (int t in m.TriangleIndices()) {
                Index3i tv = m.GetTriangle(t);
                v += m.GetVertex(tv.a).Dot(m.GetVertex(tv.b).Cross(m.GetVertex(tv.c)));
            }
            return v / 6;
        }

        // mean distance of area samples of a (a grid in each triangle, not the pass's own samples) to b, and the largest
        static void Distances(DMesh3 a, DMesh3 b, out double mean, out double max)
        {
            var tree = new DMeshAABBTree3(b, true);
            double sum = 0, total = 0; max = 0;
            foreach (int t in a.TriangleIndices()) {
                Index3i tv = a.GetTriangle(t);
                Vector3d p = a.GetVertex(tv.a), q = a.GetVertex(tv.b), r = a.GetVertex(tv.c);
                double s = 0; int n = 0;
                for (int i = 0; i <= 5; ++i)
                    for (int j = 0; i + j <= 5; ++j) {
                        Vector3d x = ((5 - i - j) * p + i * q + j * r) / 5;
                        double d = Math.Sqrt(MeshQueries.TriDistanceSqr(b, tree.FindNearestTriangle(x), x));
                        s += d; n++; max = Math.Max(max, d);
                    }
                double w = a.GetTriArea(t);
                sum += w * s / n; total += w;
            }
            mean = sum / total;
        }

        static void AssertClean(DMesh3 m, string what)
        {
            Assert.Equal("", MeshRobustRepair.NotCleanReason(m));
            Assert.True(m.IsClosed(), what + ": not closed");
            Assert.Equal(0, MeshRepairMetrics.SelfIntersectionsAtMost(m, 10));
            Assert.True(Invariance.AllFinite(m), what + ": not finite");
        }

        static int Euler(DMesh3 m) { return m.VertexCount - m.EdgeCount + m.TriangleCount; }

        [Fact]
        public void Default_IsOff_AndTheWrapIsUnchanged()
        {
            Assert.False(new MeshAlphaWrap(LShape()).FitToInput);
            var off = Wrap(LShape(), false);
            Assert.Null(off.FitReport);
            Assert.False(off.PhaseMilliseconds.ContainsKey("fit") || off.PhaseMilliseconds.ContainsKey("snap"));
        }

        [Theory]
        [InlineData("lshape")]
        [InlineData("sphere")]
        [InlineData("stairs")]
        public void Fitted_IsClean_AndMuchNearerToTheInput(string name)
        {
            DMesh3 input = name == "lshape" ? LShape() : name == "sphere" ? Sphere() : Cubes(5, 3, 5, (x, y, z) => z <= x);
            var plain = Wrap(input, false);
            var snap = new AlphaWrapSnapPass(new DMesh3(plain.Result, true), input);
            Assert.True(snap.Compute());
            var fit = Wrap(input, true);
            AssertClean(fit.Result, name);
            Assert.False(fit.FitReport.KeptPlainWrap);
            Assert.Equal(0.5 * fit.UsedOffset, fit.FitReport.Tolerance);
            Assert.Equal(Euler(plain.Result), Euler(fit.Result));
            double v = Volume(input), vp = Math.Abs(Volume(plain.Result) - v) / v, vf = Math.Abs(Volume(fit.Result) - v) / v;
            Assert.True(vp > 0.01, $"{name}: the wrap is too good for this test: {vp}");
            // (the triangles of a curved face are chords: at most the tolerance off, on average less)
            Assert.True(vf < 0.5 * vp && vf < 0.5 * fit.FitReport.Tolerance * MeshMeasurements.AreaT(input, input.TriangleIndices()) / v, $"{name}: volume error {vf}, plain {vp}");
            if (name != "sphere") Assert.True(vf < 0.004 && vf < 0.2 * vp, $"{name}: volume error {vf}, plain {vp}");
            Distances(plain.Result, input, out double mp, out double xp);
            Distances(snap.Mesh, input, out double ms, out double xs);
            Distances(fit.Result, input, out double mf, out double xf);
            Assert.True(mf < 0.5 * ms && mf < (name == "sphere" ? 0.3 : 0.1) * mp, $"{name}: mean distance {mf}, snapped {ms}, plain {mp}");
            Assert.True(xf < xs && xf < xp, $"{name}: largest distance {xf}, snapped {xs}, plain {xp}");
            Distances(input, plain.Result, out double ip, out double ixp);
            Distances(input, fit.Result, out double i, out double ix);
            Assert.True(i < (name == "sphere" ? 0.5 : 0.1) * ip && ix < ixp, $"{name}: from the input {i} {ix}, plain {ip} {ixp}");
            // the report says the same as these samples (its samples are midpoints and centroids, so it reads more on triangles across a corner)
            MeshAlphaWrap.FitToInputReport r = fit.FitReport;
            Assert.Equal(fit.Result.TriangleCount, r.FittedTriangles);
            Assert.Equal(plain.Result.TriangleCount, r.WrapTriangles);
            Assert.Equal(r.WrapTriangles + 2 * (r.Splits + r.Insertions), r.FittedTriangles);
            Assert.InRange(r.WrapMeanDistance, 0.7 * mp, 1.7 * mp);
            Assert.InRange(r.FittedMeanDistance, 0.7 * mf, 1.7 * mf);
            Assert.InRange(r.InputToWrapMean, 0.7 * ip, 1.4 * ip);
            Assert.True(Math.Abs(r.InputToFittedMean - i) < 0.1 * ip, $"{name}: {r.InputToFittedMean} {i}");
            Assert.InRange(r.FittedMaxDistance, 0.7 * xf, 1.4 * xf);
        }

        /// <summary> the distances kept from step to step are the ones measured on the finished mesh </summary>
        [Fact]
        public void KeptDistances_AreThoseOfTheResult()
        {
            DMesh3 input = Cubes(5, 3, 5, (x, y, z) => z <= x);
            AlphaWrapFitPass pass = null;
            var w = Wrap(input, true, x => x.ConfigureFit = p => { p.Tolerance *= 0.3; p.MinEdgeLength *= 0.3; pass = p; });
            Assert.True(pass.Splits > 0 && pass.Pokes > 0 && pass.Flips > 0, $"{pass.Splits} {pass.Pokes} {pass.Flips}");
            var team = (WorkerTeam)null;
            Assert.True(AlphaWrapFitPass.Distances(pass.Mesh, new DMeshAABBTree3(new DMesh3(input), true), 1, team, () => false, out double mean, out double max));
            Assert.Equal(pass.MeanAfter, mean, 12);
            Assert.True(max >= pass.MaxAfter - 1e-12);
        }

        [Fact]
        public void LargeInputTriangles_AreSampledAllOver()
        {
            Vector3d p = new Vector3d(0, 0, 0), q = new Vector3d(1, 0, 0), r = new Vector3d(0, 1, 0);
            var at = Enumerable.Range(0, 25).Select(j => AlphaWrapFitPass.PartCentroid(p, q, r, 5, j)).ToArray();
            Assert.Equal(25, at.Select(c => (Math.Round(15 * c.x), Math.Round(15 * c.y))).Distinct().Count());
            Assert.All(at, c => Assert.True(c.x > 0 && c.y > 0 && c.x + c.y < 1));
            Assert.Equal(1.0 / 3, at.Average(c => c.x), 12);
            Assert.Equal(1.0 / 3, at.Average(c => c.y), 12);
            // a plate of two triangles against itself with a dent away from the vertices, midpoints and centroids: seen with cells only
            var plate = new DMesh3();
            foreach (var c in new[] { new Vector3d(0, 0, 0), new Vector3d(1, 0, 0), new Vector3d(1, 1, 0), new Vector3d(0, 1, 0) }) plate.AppendVertex(c);
            plate.AppendTriangle(0, 1, 2); plate.AppendTriangle(0, 2, 3);
            DMesh3 grid = new TriangulatedPolygonGenerator { Polygon = new GeneralPolygon2d(Polygon2d.MakeRectangle(new Vector2d(0.5, 0.5), 1, 1)), Subdivisions = 21 }.Generate().MakeDMesh();
            foreach (int v in grid.VertexIndices()) if (grid.GetVertex(v).xy.Distance(new Vector2d(0.8, 0.12)) < 0.1) grid.SetVertex(v, grid.GetVertex(v) + 5 * Vector3d.AxisZ);
            var tree = new DMeshAABBTree3(grid, true);
            Assert.True(AlphaWrapFitPass.Distances(plate, tree, 1, null, () => false, out double coarse, out double coarseMax));
            Assert.True(AlphaWrapFitPass.Distances(plate, tree, 1, null, () => false, out double fine, out double fineMax, cells: 2000));
            var above = new DMesh3(plate); MeshTransforms.Translate(above, Vector3d.AxisZ);
            Assert.True(AlphaWrapFitPass.Distances(above, new DMeshAABBTree3(plate, true), 1, null, () => false, out double one, out double oneMax, cells: 50));
            Assert.Equal(1, one, 12); Assert.Equal(1, oneMax, 12);
            Assert.True(coarseMax < 1e-6 && fineMax > 0.05 && fine > coarse, $"{coarse} {coarseMax} {fine} {fineMax}");
        }

        [Fact]
        public void AClosedGap_StaysClosed()
        {
            // the slot is 1 wide and the alpha ball 2 across: the wrap closes it, and the lid must stay a lid
            DMesh3 input = Slotted();
            var set = (Action<MeshAlphaWrap>)(w => { w.Alpha = 1.0; w.Offset = 0.02; });
            var plain = Wrap(input, false, set);
            var fit = Wrap(input, true, set);
            AssertClean(fit.Result, "slot");
            Assert.False(fit.FitReport.KeptPlainWrap);
            double solid = 9 * 4 * 5, slot = 4 * 3;
            Assert.True(Volume(plain.Result) > solid);
            Assert.InRange(Volume(fit.Result), solid - 0.1 * slot, solid + 0.01 * solid);
            // with a ball that fits, the slot is open and followed
            var open = Wrap(input, true, w => { w.Alpha = 0.3; w.Offset = 0.02; });
            Assert.InRange(Volume(open.Result), solid - slot - 0.5, solid - slot + 0.5);
        }

        [Fact]
        public void AnOpenInput_IsNotEntered()
        {
            // a cube without a part of its top: the hole is narrower than the ball
            DMesh3 input = Cubes(6, 6, 6, (x, y, z) => true);
            foreach (int t in input.TriangleIndices().ToArray()) {
                Vector3d c = input.GetTriCentroid(t);
                if (c.z > 5.9 && c.x > 2 && c.x < 4 && c.y > 2 && c.y < 4) input.RemoveTriangle(t);
            }
            Assert.False(input.IsClosed());
            var fit = Wrap(input, true, w => { w.Alpha = 2; w.Offset = 0.03; });
            AssertClean(fit.Result, "open cube");
            Assert.InRange(Volume(fit.Result), 215.0, 217.0);
        }

        /// <summary> the result is moved back from the origin with rounding, so the fit has to come after the move: its sheets lie on the input and on each other </summary>
        [Fact]
        public void AtMapCoordinates_TheFittedResultIsClean()
        {
            for (int seed = 1; seed <= 12; ++seed) {
                DMesh3 input = Pile(seed);
                MeshTransforms.Translate(input, new Vector3d(632117.25, 5712043.5, 113.75));
                var w = Wrap(input, true, x => { x.RelativeAlpha = 15; x.RelativeOffset = 300; });
                Assert.NotEqual(Vector3d.Zero, w.plan_centering());
                AssertClean(w.Result, "pile " + seed);
                Assert.False(w.FitReport.KeptPlainWrap);
                Distances(w.Result, input, out _, out double far);
                Assert.InRange(w.ResultDistanceBound, far, far + 2 * w.UsedAlpha + 2 * w.UsedOffset);
            }
        }

        [Fact]
        public void PointsBesideTheTriangles_KeepThePlainWrap_PointsOnThemDoNot()
        {
            DMesh3 box = new TrivialBox3Generator() { Box = new Box3d(Vector3d.Zero, new Vector3d(1, 1, 1)) }.Generate().MakeDMesh();
            var rnd = new Random(7);
            Func<Vector3d> any = () => new Vector3d(rnd.NextDouble(), rnd.NextDouble(), rnd.NextDouble());
            Func<Func<Vector3d>, bool, MeshAlphaWrap> run = (point, fit) => Wrap(box, fit, x => { x.Alpha = 0.3; x.Offset = 0.02; x.Points = Enumerable.Range(0, 200).Select(i => point()).ToList(); });
            // a cloud that joins the box: the fitted surface would shrink away from it
            foreach (Func<Vector3d> beside in new Func<Vector3d>[] { () => new Vector3d(1.1, -0.5, -0.5) + 0.8 * any(), () => new Vector3d(2.5, -0.5, -0.5) + any() }) {
                rnd = new Random(7); DMesh3 plain = run(beside, false).Result;
                rnd = new Random(7); var w = run(beside, true);
                Assert.True(w.FitReport.KeptPlainWrap);
                Assert.True(w.FitReport.PointsToFittedMean > w.FitReport.PointsToWrapMean && w.FitReport.PointsToFittedMax > w.FitReport.PointsToWrapMax + w.UsedOffset);
                Assert.Equal("", Invariance.GeometricDifference(plain, w.Result));
            }
            // points on the box, as of a scan of it
            rnd = new Random(7);
            var on = run(() => { Vector3d p = 2 * any() - Vector3d.One; return new Vector3d(1, p.y, p.z); }, true);
            Assert.False(on.FitReport.KeptPlainWrap);
            Assert.True(on.FitReport.PointsToFittedMean < 0.1 * on.FitReport.PointsToWrapMean && on.FitReport.PointsToWrapMean > 0.01);
            Assert.InRange(Volume(on.Result), 7.95, 8.05);
        }

        /// <summary> the points are measured where they were given, all of them (in groups of 4,096), against the wrap and the fitted surface as returned </summary>
        [Fact]
        public void ReportedPointDistances_EqualAPlainLoop_AtMapCoordinates()
        {
            var at = new Vector3d(632117.25, 5712043.5, 113.75);
            DMesh3 box = new TrivialBox3Generator() { Box = new Box3d(at, new Vector3d(1, 1, 1)) }.Generate().MakeDMesh();
            // points beside the face at x = 1, the later ones farther from it
            const int N = 5000;
            var rnd = new Random(7);
            List<Vector3d> points = Enumerable.Range(0, N).Select(i =>
                at + new Vector3d(1 + (i % 2 == 0 ? 1 : -1) * 0.015 * i / N, 1.9 * rnd.NextDouble() - 0.95, 1.9 * rnd.NextDouble() - 0.95)).ToList();
            Action<MeshAlphaWrap> set = x => { x.Alpha = 0.5; x.Offset = 0.02; x.Points = points; };
            DMesh3 plain = Wrap(box, false, set).Result;
            var w = Wrap(box, true, set);
            Assert.NotEqual(Vector3d.Zero, w.plan_centering());
            Assert.False(w.FitReport.KeptPlainWrap);
            PlainLoop(plain, points, out double wrapMean, out double wrapMax);
            PlainLoop(w.Result, points, out double fittedMean, out double fittedMax);
            Assert.Equal(wrapMean, w.FitReport.PointsToWrapMean, 9);
            Assert.Equal(wrapMax, w.FitReport.PointsToWrapMax, 9);
            Assert.Equal(fittedMean, w.FitReport.PointsToFittedMean, 9);
            Assert.Equal(fittedMax, w.FitReport.PointsToFittedMax, 9);
            Assert.InRange(fittedMax, 0.014, 0.016);
        }

        static void PlainLoop(DMesh3 mesh, List<Vector3d> points, out double mean, out double max)
        {
            double sum = 0; max = 0;
            foreach (Vector3d p in points) {
                double d = Math.Sqrt(mesh.TriangleIndices().Min(t => MeshQueries.TriDistanceSqr(mesh, t, p)));
                sum += d; max = Math.Max(max, d);
            }
            mean = sum / points.Count;
        }

        /// <summary> each of the six distances alone makes the fitted surface the worse one: the means at once, the largest ones above one offset </summary>
        [Fact]
        public void EachDistance_DecidesAlone()
        {
            const double Offset = 0.5;
            Func<MeshAlphaWrap.FitToInputReport> same = () => new MeshAlphaWrap.FitToInputReport {
                WrapMeanDistance = 1, FittedMeanDistance = 1, WrapMaxDistance = 1, FittedMaxDistance = 1.5, InputToWrapMean = 1, InputToFittedMean = 1,
                InputToWrapMax = 1, InputToFittedMax = 1.5, PointsToWrapMean = 1, PointsToFittedMean = 1, PointsToWrapMax = 1, PointsToFittedMax = 1.5 };
            Assert.False(same().FittedIsWorse(Offset));
            foreach (string name in new[] { "FittedMeanDistance", "FittedMaxDistance", "InputToFittedMean", "InputToFittedMax", "PointsToFittedMean", "PointsToFittedMax" }) {
                var field = typeof(MeshAlphaWrap.FitToInputReport).GetField(name);
                foreach (double more in new[] { 0.001, double.NaN, double.PositiveInfinity }) {
                    var report = same();
                    field.SetValue(report, (double)field.GetValue(report) + more);
                    Assert.True(report.FittedIsWorse(Offset), name + " " + more);
                }
            }
        }

        [Fact]
        public void OneOffsetMore_IsAllowedForTheLargestDistance()
        {
            var before = Wrap(LShape(), true);
            foreach (double offsets in new[] { 0.9, 1.1 }) {
                // the vertex farthest along x, pulled out along x: this far from the input
                double by = before.FitReport.WrapMaxDistance + offsets * before.UsedOffset;
                var w = Wrap(LShape(), true, x => x.ChangeFittedForTests = m => {
                    int v = m.VertexIndices().OrderByDescending(i => m.GetVertex(i).x).ThenBy(i => i).First();
                    m.SetVertex(v, m.GetVertex(v) + by * Vector3d.AxisX);
                });
                Assert.Equal(by, w.FitReport.FittedMaxDistance, 6);
                Assert.Equal(offsets > 1, w.FitReport.KeptPlainWrap);
            }
        }

        [Fact]
        public void AWorseResult_IsNotReturned()
        {
            DMesh3 input = LShape();
            var plain = Wrap(input, false);
            Vector3d far = input.GetBounds().Center + new Vector3d(0, 0, 3 * input.GetBounds().DiagonalLength);
            var w = Wrap(input, true, x => x.ChangeFittedForTests = m => m.SetVertex(m.VertexIndices().First(), far));
            Assert.True(w.FitReport.KeptPlainWrap);
            Assert.True(w.FitReport.FittedMaxDistance > w.FitReport.WrapMaxDistance);
            Assert.Equal("", Invariance.GeometricDifference(plain.Result, w.Result));
            // lost surface: every triangle collapsed to one side is seen from the input only
            var shrunk = Wrap(input, true, x => x.ChangeFittedForTests = m => {
                Vector3d on = m.GetVertex(m.VertexIndices().First());
                foreach (int v in m.VertexIndices()) if (m.GetVertex(v).x > input.GetBounds().Center.x) m.SetVertex(v, on);
            });
            Assert.True(shrunk.FitReport.KeptPlainWrap);
            Assert.Equal("", Invariance.GeometricDifference(plain.Result, shrunk.Result));
        }

        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void Fitted_UnderSimilarity(string name)
        {
            Similarity s = Similarity.ByName(name);
            DMesh3 input = LShape();
            var w0 = Wrap(input, true);
            var w = new MeshAlphaWrap(Invariance.Transformed(input, s)) { RelativeAlpha = RelAlpha, RelativeOffset = RelOffset, FitToInput = true };
            if (s.IsRotated) {
                w.Alpha = s.ApplyLength(w0.UsedAlpha);
                w.Offset = s.ApplyLength(w0.UsedOffset);
            }
            Assert.True(w.Compute(), w.Error);
            AssertClean(w.Result, s.Name);
            Assert.False(w.FitReport.KeptPlainWrap);
            if (s.IsExact) {
                Assert.Equal("", Invariance.GeometricDifference(w0.Result, Invariance.MappedBack(w.Result, s)));
                Assert.Equal(w0.FitReport.FittedMeanDistance, w.FitReport.FittedMeanDistance / s.Scale);
                Assert.Equal(w0.FitReport.InputToFittedMax, w.FitReport.InputToFittedMax / s.Scale);
            } else {
                double v = Volume(input);
                Assert.True(Math.Abs(Volume(Invariance.MappedBack(w.Result, s)) - v) < 0.004 * v, s.Name);
            }
        }

        [Fact]
        public void SameResult_ForEveryThreadCountAndWindow_AndOnReuse()
        {
            // flat axis-aligned faces: boxes of neighbouring steps touch without overlapping, which must count as meeting
            foreach (DMesh3 input in new[] { Cubes(5, 3, 5, (x, y, z) => z <= x), Sphere(16) }) {
                long again = 0;
                Action<MeshAlphaWrap> set(int threads, int window) => w => { w.MaxThreads = threads; w.ConfigureFit = p => { p.Window = window; p.Tolerance *= 0.3; p.MinEdgeLength *= 0.3; pass = p; }; };
                DMesh3 serial = Wrap(input, true, set(1, 1)).Result;
                foreach (var (threads, window) in new[] { (1, 128), (3, 7), (4, 128), (2, 1024) }) {
                    var w = Wrap(input, true, set(threads, window));
                    Assert.Equal("", Invariance.GeometricDifference(serial, w.Result));
                    again += pass.Reevaluated;
                    Assert.True(w.Compute());
                    Assert.Equal("", Invariance.GeometricDifference(serial, w.Result));
                }
                Assert.True(again > 0, "no two steps of a window were near each other, so the test shows nothing");
            }
        }
        AlphaWrapFitPass pass;

        // a pile of turned boxes and loose triangles, crossing each other: narrow corners and thin blades in every direction
        static DMesh3 Pile(int seed)
        {
            var rnd = new Random(seed);
            Func<double, Vector3d> any = s => s * new Vector3d(rnd.NextDouble() - 0.5, rnd.NextDouble() - 0.5, rnd.NextDouble() - 0.5);
            var all = new DMesh3();
            var editor = new MeshEditor(all);
            for (int i = 0; i < 6; ++i) {
                var half = new Vector3d(0.05 + 0.6 * rnd.NextDouble(), 0.05 + 0.6 * rnd.NextDouble(), 0.05 + 0.2 * rnd.NextDouble());
                DMesh3 box = new TrivialBox3Generator() { Box = new Box3d(Vector3d.Zero, half) }.Generate().MakeDMesh();
                MeshTransforms.Rotate(box, Vector3d.Zero, new Quaterniond(any(1).Normalized, 360 * rnd.NextDouble()));
                MeshTransforms.Translate(box, any(1.4));
                editor.AppendMesh(box, out _);
            }
            for (int i = 0; i < 6; ++i) {
                Vector3d c = any(1.6);
                all.AppendTriangle(all.AppendVertex(c + any(0.8)), all.AppendVertex(c + any(0.8)), all.AppendVertex(c + any(0.8)));
            }
            return all;
        }

        /// <summary> hard inputs: the result is clean, the same for every window, and every step kept its promises </summary>
        [Theory]
        [InlineData(1)] [InlineData(2)] [InlineData(3)] [InlineData(4)]
        public void Piles_AreClean_WithEveryStepAsPromised(int seed)
        {
            DMesh3 input = Pile(seed);
            Action<MeshAlphaWrap> set(int window) => w => {
                w.RelativeAlpha = 15; w.RelativeOffset = 300;
                w.ConfigureFit = p => { p.Window = window; p.Tolerance *= 0.5; p.MinEdgeLength *= 0.3; pass = p; };
            };
            DMesh3 result = Wrap(input, true, set(64)).Result;
            AssertClean(result, "pile " + seed);
            Assert.True(pass.Splits > 50 && pass.Pokes > 0 && pass.Flips > 50, $"{pass.Splits} {pass.Pokes} {pass.Flips}");
            Assert.True(pass.WorstStep <= 0.9, "a step left " + pass.WorstStep + " of its error");
            Assert.Equal(0, pass.StepsFarther);
            Assert.True(pass.MaxAfter <= pass.MaxBefore);
            Assert.True(AlphaWrapFitPass.Distances(pass.Mesh, new DMeshAABBTree3(new DMesh3(input), true), 1, null, () => false, out double mean, out _));
            Assert.Equal(pass.MeanAfter, mean, 10);
            Assert.Equal("", Invariance.GeometricDifference(result, Wrap(input, true, set(1)).Result));
        }

        [Fact]
        public void TheLoop_KeepsTheShortestLength_AndAsksForCancel()
        {
            foreach (bool longEdges in new[] { false, true }) {
                int asked = 0;
                Wrap(Pile(1), true, x => { x.RelativeAlpha = 15; x.RelativeOffset = 300; x.ConfigureFit = p => {
                    pass = p; p.Window = 1; p.Tolerance *= 0.2;
                    if (longEdges) p.MinEdgeLength = p.Mesh.GetBounds().DiagonalLength;
                    Func<bool> cancel = p.CancelF;
                    p.CancelF = () => { asked++; return cancel(); }; }; });
                Assert.True(asked > pass.Splits + pass.Pokes + pass.Flips);
                if (longEdges) Assert.Equal(0, pass.Splits + pass.Pokes);
                else Assert.True(pass.Splits > 50 && pass.Pokes > 0);
            }
        }

        /// <summary> the limited search finds the triangle of the search without a limit, also among equally near ones, whatever the guess </summary>
        [Fact]
        public void NearestTriangle_IsThatOfTheSearchWithoutALimit()
        {
            foreach (DMesh3 input in new[] { Pile(5), Cubes(5, 3, 5, (x, y, z) => z <= x) }) {
                var tree = new DMeshAABBTree3(input, true);
                AxisAlignedBox3d box = input.GetBounds();
                int near = 0, far = 0;
                for (int i = 0; i <= 12; ++i) for (int j = 0; j <= 12; ++j) for (int k = 0; k <= 12; ++k) {
                    // (half-unit steps on the cubes: many points on edges and in the middle between faces)
                    Vector3d p = box.Center + new Vector3d(0.5 * i - 3, 0.5 * j - 3, 0.5 * k - 3) * (box.MaxDim / 5);
                    int expected = tree.FindNearestTriangle(p, out double sqr);
                    foreach (double reach in new[] { 0, 1e-200, 0.01, 0.3, 1.0, 100.0 }) {
                        Assert.Equal(expected, AlphaWrapFitPass.NearestTriangle(tree, p, reach));
                        if (Math.Sqrt(sqr) < reach) near++; else far++;
                    }
                }
                Assert.True(near > 100 && far > 100);
            }
        }

        [Fact]
        public void NoStep_TurnsATriangleOver_OrMakesItTooSmall()
        {
            double lowest = 1, lowestFlip = 1, thinnest = double.MaxValue; int splits = 0, flips = 0;
            for (int seed = 1; seed <= 6; ++seed)
                Wrap(Pile(seed), true, x => { x.RelativeAlpha = 15; x.RelativeOffset = 300; x.ConfigureFit = p => {
                    p.Window = 1; p.Tolerance *= 0.2; p.MinEdgeLength *= 0.2;
                    double diagonal = p.Mesh.GetBounds().DiagonalLength;
                    var normals = new Dictionary<int, Vector3d>();
                    foreach (int t in p.Mesh.TriangleIndices()) normals[t] = p.Mesh.GetTriNormal(t);
                    p.OnStep = (box, e, v) => {
                        Index2i et = p.Mesh.GetEdgeT(e);
                        Vector3d both = v < 0 ? normals[et.a] + normals[et.b] : Vector3d.Zero;
                        foreach (int t in v >= 0 ? p.Mesh.VtxTrianglesItr(v).ToArray() : new[] { et.a, et.b }) {
                            Vector3d n = p.Mesh.GetTriNormal(t);
                            thinnest = Math.Min(thinnest, p.Mesh.GetTriArea(t) / (diagonal * diagonal));
                            if (v < 0) { flips++; lowestFlip = Math.Min(lowestFlip, n.Dot(both)); }
                            // (a split keeps the ids of the two old triangles; a flip is held to the sum of both normals instead)
                            if (v >= 0 && normals.TryGetValue(t, out Vector3d old)) { splits++; lowest = Math.Min(lowest, n.Dot(old)); }
                            normals[t] = n;
                        }
                    }; }; });
            Assert.True(splits > 1000 && flips > 1000);
            Assert.True(lowestFlip > 0, "a flip turned a triangle against both old ones");
            Assert.True(thinnest >= 0.999e-12, "a triangle of " + thinnest + " diagonal^2");
            Assert.True(lowest >= Math.Cos(100.001 * MathUtil.Deg2Rad), "a triangle turned by " + Math.Acos(lowest) * MathUtil.Rad2Deg);
        }

        /// <summary>
        /// A step evaluated ahead is evaluated again if its box meets that of a step made since: the box must hold every triangle the step makes. (Results
        /// alone do not show a box that is too small: it takes two steps that meet only outside it.)
        /// </summary>
        [Fact]
        public void TheBoxOfAStep_HoldsItsTriangles()
        {
            foreach (int seed in new[] { 1, 2, 3 }) {
                int splits = 0, flips = 0, outside = 0;
                Wrap(Pile(seed), true, x => { x.RelativeAlpha = 15; x.RelativeOffset = 300; x.ConfigureFit = p => {
                    p.Tolerance *= 0.5; p.MinEdgeLength *= 0.3;
                    p.OnStep = (box, e, v) => {
                        if (v >= 0) splits++; else flips++;
                        Index2i et = p.Mesh.GetEdgeT(e);
                        foreach (int t in v >= 0 ? p.Mesh.VtxTrianglesItr(v).ToArray() : new[] { et.a, et.b }) {
                            Index3i tv = p.Mesh.GetTriangle(t);
                            for (int i = 0; i < 3; ++i) if (!box.Contains(p.Mesh.GetVertex(tv[i]))) outside++;
                        }
                    }; }; });
                Assert.True(splits > 50 && flips > 50, $"{splits} {flips}");
                Assert.Equal(0, outside);
            }
        }

        // the default leaves a flat face with few triangles: the report still has as many samples as a wrap that is refined everywhere
        [Fact]
        public void TheReport_SeesADentInAFlatFace()
        {
            DMesh3 box = new TrivialBox3Generator() { Box = new Box3d(Vector3d.Zero, new Vector3d(3, 2, 1)) }.Generate().MakeDMesh();
            var middle = new Vector3d(2.0, 1.3, 1);
            var w = new MeshAlphaWrap(box) { RelativeAlpha = 20, RelativeOffset = 600, FitToInput = true };
            w.ChangeFittedForTests = m => {
                // small triangles in the top around the middle, then a dent 0.05 deep and 0.4 wide
                for (int k = 0; k < 9; ++k)
                    foreach (int e in m.EdgeIndices().ToList()) {
                        if (!m.IsEdge(e)) continue;
                        Index2i ev = m.GetEdgeV(e);
                        Vector3d a = m.GetVertex(ev.a), b = m.GetVertex(ev.b);
                        if (a.z > 0.99 && b.z > 0.99 && a.Distance(b) > 0.12 && new Segment3d(a, b).DistanceSquared(middle) < 1.44) m.SplitEdge(e, out _);
                    }
                foreach (int v in m.VertexIndices().ToList()) {
                    Vector3d p = m.GetVertex(v);
                    if (p.z > 0.99 && p.xy.Distance(middle.xy) < 0.2) m.SetVertex(v, p - 0.05 * Vector3d.AxisZ);
                }
            };
            Assert.True(w.Compute(), w.Error);
            Assert.True(w.FitReport.WrapTriangles < 600, w.FitReport.WrapTriangles + " triangles: not the wrap that this is about");
            Assert.True(w.FitReport.InputToFittedMax > 0.04, "largest distance seen: " + w.FitReport.InputToFittedMax);
        }

        [Fact]
        public void TheReport_SeesTheWholeOfLargeFaces()
        {
            // two triangles a face: a few samples each say little about the rounded edges and the offset over the face
            DMesh3 box = new TrivialBox3Generator() { Box = new Box3d(Vector3d.Zero, new Vector3d(3, 2, 1)) }.Generate().MakeDMesh();
            // (the full refinement: the dent moves the vertices that are there, and the new rule leaves few on the top)
            var w = Wrap(box, true, x => x.ChangeFittedForTests = m => {
                // a dent in the top, away from the corners, midpoints and centroids of its two triangles
                foreach (int v in m.VertexIndices()) if (m.GetVertex(v).z > 0.99 && m.GetVertex(v).xy.Distance(new Vector2d(2.0, 1.3)) < 0.5) m.SetVertex(v, m.GetVertex(v) - 0.9 * Vector3d.AxisZ);
            }, near: false);
            Assert.True(w.FitReport.InputToFittedMax > 0.4 && w.FitReport.KeptPlainWrap, "largest distance seen: " + w.FitReport.InputToFittedMax);
        }

        [Fact]
        public void Reuse_ResetsTheReport()
        {
            var w = Wrap(LShape(), true);
            Assert.NotNull(w.FitReport);
            w.FitToInput = false;
            Assert.True(w.Compute());
            Assert.Null(w.FitReport);
            Assert.Equal("", Invariance.GeometricDifference(Wrap(LShape(), false).Result, w.Result));
        }

        [Fact]
        public void TheFit_BeginsWithTheSnappedWrap()
        {
            // without a single round of either pass the wrap stays as it is: nothing else changes it
            var plain = Wrap(LShape(), false);
            DMesh3 before = null;
            Wrap(LShape(), true, x => { x.ConfigureSnap = p => p.Rounds = 0; x.ConfigureFit = p => before = new DMesh3(p.Mesh, true); });
            Assert.Equal("", Invariance.GeometricDifference(plain.Result, before));
            Wrap(LShape(), true, x => x.ConfigureFit = p => before = new DMesh3(p.Mesh, true));
            var snap = new AlphaWrapSnapPass(new DMesh3(plain.Result, true), LShape());
            Assert.True(snap.Compute());
            Assert.Equal("", Invariance.GeometricDifference(snap.Mesh, before));
        }

        [Fact]
        public void PointLimitReached_IsNotFitted()
        {
            DMesh3 input = AlphaWrapTests.Ellipsoid(1, 1, 1);
            var off = new MeshAlphaWrap(input) { MaxSteinerPoints = 30 };
            Assert.False(off.Compute());
            var on = new MeshAlphaWrap(input) { MaxSteinerPoints = 30, FitToInput = true };
            Assert.False(on.Compute());
            Assert.Equal(MeshAlphaWrap.WrapStatus.PointLimitReached, on.Status);
            Assert.Null(on.FitReport);
            Assert.Equal("", Invariance.GeometricDifference(off.Result, on.Result));
        }

        [Fact]
        public void Cancel_AtAnyQuestion_EvenIfCancelFReturnsTrueOnlyOnce()
        {
            // CancelF true on the n-th call after the wrap only: whatever step asks, the cancel is kept
            int calls = 0, at = int.MaxValue;
            bool following = false;
            DMesh3 input = LShape();
            var w = new MeshAlphaWrap(input) { RelativeAlpha = 8, RelativeOffset = 100, FitToInput = true, MaxThreads = 1, Points = input.Vertices().ToList() };
            AlphaWrapSnapPass snap = null; AlphaWrapFitPass fit = null;
            w.ConfigureSnap = p => { following = true; snap = p; };
            w.ConfigureFit = p => fit = p;
            w.CancelF = () => following && System.Threading.Interlocked.Increment(ref calls) == at;
            Assert.True(w.Compute());
            int all = calls;
            Assert.True(all > 20, "questions " + all);
            // both passes ask themselves, not only the steps after them
            foreach (Func<bool> ask in new[] { snap.CancelF, fit.CancelF }) {
                calls = 0; at = 1;
                Assert.True(ask());
            }
            // (the last ones are those of the comparison with the plain wrap: each of them)
            for (at = 1; at <= all; at += at < all - 12 ? Math.Min(Math.Max(1, all / 60), all - 12 - at) : 1) {
                calls = 0; following = false;
                Assert.False(w.Compute(), "question " + at + " of " + all);
                Assert.Equal(MeshAlphaWrap.WrapStatus.Cancelled, w.Status);
                Assert.Null(w.Result);
                Assert.Null(w.FitReport);
            }
        }

        [Fact]
        public void Cancel_DuringTheSnap()
        {
            DMesh3 input = LShape();
            bool snapping = false;
            var w = new MeshAlphaWrap(input) { RelativeAlpha = RelAlpha, RelativeOffset = RelOffset, FitToInput = true };
            w.ConfigureSnap = p => snapping = true;
            w.CancelF = () => snapping;
            Assert.False(w.Compute());
            Assert.Equal(MeshAlphaWrap.WrapStatus.Cancelled, w.Status);
            Assert.Null(w.Result);
            Assert.Null(w.FitReport);
        }

        [Fact]
        public void Checks_AreNeeded()
        {
            // two plates with a thin gap between them and rounded corners: without the exact check steps on one side cross the other
            DMesh3 input = Slotted();
            Action<MeshAlphaWrap> set = w => { w.Alpha = 0.45; w.Offset = 0.05; };
            AssertClean(Wrap(input, true, set, near: false).Result, "slot");
            var noNormal = Wrap(input, true, w => { w.Alpha = 1.0; w.Offset = 0.02; w.ConfigureFit = p => p.CheckNormalShare = false; }, near: false);
            var with = Wrap(input, true, w => { w.Alpha = 1.0; w.Offset = 0.02; }, near: false);
            Assert.True(noNormal.FitReport.FittedTriangles > with.FitReport.FittedTriangles);
        }

        [Fact]
        public void TheLimit_StopsAndIsReported()
        {
            AlphaWrapFitPass p0 = null;
            var w = Wrap(Sphere(), true, x => x.ConfigureFit = p => { p.MaxGrowth = 0.01; p.Tolerance *= 0.1; p.MinEdgeLength *= 0.1; p0 = p; });
            AssertClean(w.Result, "limited");
            Assert.True(w.FitReport.LimitReached);
            Assert.True(w.FitReport.FittedTriangles <= 1.01 * w.FitReport.WrapTriangles + 3);
            Assert.False(Wrap(Sphere(), true).FitReport.LimitReached);
        }

        [Fact]
        public void Cancel_InThePass()
        {
            bool stop = false;
            var w = new MeshAlphaWrap(LShape()) { RelativeAlpha = RelAlpha, RelativeOffset = RelOffset, FitToInput = true, CancelF = () => stop, ConfigureFit = p => stop = true };
            Assert.False(w.Compute());
            Assert.Equal(MeshAlphaWrap.WrapStatus.Cancelled, w.Status);
            Assert.Null(w.Result);
            Assert.Null(w.FitReport);
        }

        [Fact]
        public void PointsOnly_AndTheDegenerateInputTriangle()
        {
            var pts = new List<Vector3d>();
            for (int i = 0; i < 40; ++i) pts.Add(new Vector3d(Math.Cos(i), Math.Sin(2 * i), 0.1 * i));
            var w = new MeshAlphaWrap(pts) { RelativeAlpha = 5, RelativeOffset = 100, FitToInput = true };
            Assert.True(w.Compute());
            Assert.Null(w.FitReport);
            DMesh3 input = LShape();
            int a = input.AppendVertex(new Vector3d(0.2, 0.2, 0)), b = input.AppendVertex(new Vector3d(0.4, 0.2, 0)), c = input.AppendVertex(new Vector3d(0.8, 0.2, 0));
            input.AppendTriangle(a, b, c);
            AssertClean(Wrap(input, true).Result, "degenerate input triangle");
        }
    }
}
