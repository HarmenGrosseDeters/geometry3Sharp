using System;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// A vertex that rejects a window forgets the window's bound for "too long". What that can cost is counted after the run and added to the stated error (#3626, GEODESICS.md A.18)
    /// </summary>
    public class PolyhedralGeodesicLostBoundTests
    {
        const PolyhedralGeodesicStatus Ok = PolyhedralGeodesicStatus.Ok;

        static DMesh3 Mesh((double, double, double)[] points, (int, int, int)[] triangles)
        {
            var m = new DMesh3(); foreach (var (x, y, z) in points) m.AppendVertex(new Vector3d(x, y, z));
            foreach (var (a, b, c) in triangles) Assert.True(m.AppendTriangle(a, b, c) >= 0);
            return m;
        }

        // a box with two points 1e-9 apart near an edge and one close to a corner: from vertex 0 a vertex is 1.8e-10 too long, its own bound says less than a hundredth of that
        static DMesh3 Box() => Mesh(new[] { (-1.0, -0.6, -0.3), (-1, 0.6, -0.3), (0, 0.6, -0.3), (1, 0, -0.3), (-1, -0.6, 0.3), (1, -0.6, 0.3), (1, 0.6, 0.3), (0, 0.6, 0), (-0.9999689361885348, -9.252932650987226E-06, -0.29999999999999993),
                (-0.9999690871314224, -9.252938594374743E-06, -0.29999999999999993), (0.9999999240468083, 0.6000000000000001, -0.29999999837699115) },
            new[] { (3, 1, 2), (4, 5, 6), (0, 4, 1), (5, 3, 6), (3, 10, 6), (0, 3, 5), (0, 5, 4), (1, 4, 7), (4, 6, 7), (1, 7, 2), (7, 6, 10), (3, 0, 9), (3, 9, 8), (1, 3, 8), (1, 8, 9), (10, 3, 2), (2, 7, 10), (1, 9, 0) });

        // the larger box it comes from (the review of #3597), with more needles
        static DMesh3 LargeBox() => Mesh(new[] {
                (1.0, -0.6, -0.3), (0, -0.6, -0.3), (-1, -0.6, -0.3), (-1, 0, -0.3),
                (-1, 0.6, -0.3), (0, 0.6, -0.3), (1, 0.6, -0.3), (1, 0, -0.3),
                (-1, -0.6, 0.3), (0, -0.6, 0.3), (1, -0.6, 0.3), (1, 0, 0.3),
                (1, 0.6, 0.3), (0, 0.6, 0.3), (-1, 0.6, 0.3), (-1, 0, 0.3),
                (-1, -0.6, 0), (-1, 0.6, 0), (1, -0.6, 0), (1, 0.6, 0),
                (0, 0, -0.3), (0, 0, 0.3), (-1, 0, 0), (1, 0, 0),
                (0, -0.6, 0), (0, 0.6, 0), (-0.9999691568628611, -9.252941340060335E-06, -0.29999999999999993), (-0.9999689361730707, -9.252937255749459E-06, -0.29999999999999993),
                (-0.9999689366039063, -9.252808924309243E-06, -0.29999999999999993), (-0.9999689361885348, -9.252932650987226E-06, -0.29999999999999993), (-0.9999690871314224, -9.252938594374743E-06, -0.29999999999999993), (-0.9999691566558927, -9.253070763504954E-06, -0.29999999999999993),
                (0.9999999240468083, 0.6000000000000001, -0.29999999837699115), (-1.8438785107151016E-08, -0.5999999889365584, -0.3) },
            new[] {
                (0, 1, 20), (0, 20, 7), (1, 2, 3), (1, 3, 31), (7, 20, 5), (7, 32, 6), (20, 3, 4), (20, 4, 5), (8, 9, 21), (8, 21, 15), (9, 10, 11), (9, 11, 21), (15, 21, 13), (15, 13, 14), (21, 11, 12), (21, 12, 13),
                (2, 16, 22), (2, 22, 3), (8, 22, 16), (22, 8, 15), (3, 22, 17), (3, 17, 4), (22, 15, 14), (22, 14, 17), (10, 18, 23), (10, 23, 11), (18, 0, 7), (18, 7, 23), (11, 23, 19), (11, 19, 12), (23, 7, 6), (23, 6, 19),
                (2, 1, 24), (2, 24, 16), (1, 0, 18), (1, 18, 24), (16, 24, 9), (16, 9, 8), (24, 18, 10), (24, 10, 9), (14, 13, 25), (14, 25, 17), (13, 12, 19), (13, 19, 25), (17, 25, 5), (17, 5, 4), (25, 19, 6), (25, 6, 32),
                (3, 20, 27), (20, 1, 26), (20, 26, 27), (26, 3, 28), (3, 27, 28), (27, 26, 29), (26, 28, 30), (28, 27, 29), (28, 29, 30), (29, 26, 30), (3, 26, 31), (26, 1, 33), (32, 7, 5), (5, 25, 32), (1, 31, 33), (31, 26, 33) });

        // a run and, per vertex, how far its distance is above the proven one beyond its own bound (cov). In the unit scale of the run
        sealed class Judged { public PolyhedralGeodesicDistance Run; public double Excess, Scale; }
        static Judged Judge(DMesh3 m, int source, Action<PolyhedralGeodesicDistance> set = null)
        {
            double[] d = null, cov = null; var g = new PolyhedralGeodesicDistance(m) { SecondAttempt = false }; set?.Invoke(g);
            g.AroundLimit = (after, x, xi, c) => { if (after) { d = (double[])x.Clone(); cov = (double[])c.Clone(); } };
            if (g.Compute(new[] { source }) != Ok) return null;
            var t = new PolyhedralGeodesicDistance(m) { MaxWindows = 1, WorkFollowsMaxWindows = false }; Assert.Equal(Ok, t.Compute(new[] { source })); Assert.True(t.Proven);
            int far = m.VertexIndices().OrderByDescending(v => d[v]).First();
            return new Judged { Run = g, Scale = g.Distance[far] / d[far], Excess = m.VertexIndices().Max(v => d[v] - t.LastCheck.Upper[v] - cov[v]) };
        }
        static double Lost(Judged j) => j.Run.LostBound / j.Scale;

        // the vertex bound alone is false, with what was lost it holds, and the stated error says so. The distances keep their bits
        [Fact]
        public void VertexThatForgotAWindow_IsWithinItsBoundAndTheLostOne()
        {
            foreach (var (m, source) in new[] { (Box(), 0), (LargeBox(), 2) }) {
                Judged now = Judge(m, source, g => g.UseReserve = false), before = Judge(m, source, g => g.CountLost = g.UseReserve = false);
                Assert.True(now.Excess > 1e-10, $"{now.Excess:E2}"); Assert.True(Lost(now) > now.Excess); Assert.Equal(0, before.Run.LostBound);
                Assert.True(now.Run.MaxErrorBound >= before.Run.MaxErrorBound + now.Run.LostBound); Assert.True(now.Run.MaxErrorBound <= 1e-4 * m.CachedBounds.MaxDim);
                Assert.Equal(before.Run.Distance.Select(BitConverter.DoubleToInt64Bits), now.Run.Distance.Select(BitConverter.DoubleToInt64Bits)); Assert.Equal(before.Run.Windows, now.Run.Windows);
            }
        }

        // meshes close to the larger box: about 1 in 25 has such a vertex
        [Fact]
        public void EveryVertexIsWithinItsBoundAndTheLostOne_OnMeshesLikeIt()
        {
            int answered = 0, needed = 0;
            for (int i = 1; i <= 400; ++i) {
                var r = new Random(i * 7 + 1); DMesh3 m = LargeBox(); double size = Math.Pow(10, -14 + r.Next(8) + 4 * r.NextDouble());
                foreach (int v in m.VertexIndices()) if (r.Next(3) == 0) m.SetVertex(v, m.GetVertex(v) + size * r.NextDouble() * new Vector3d(r.NextDouble() - 0.5, r.NextDouble() - 0.5, r.NextDouble() - 0.5));
                Judged j = Judge(m, 2); if (j == null) continue;
                ++answered; if (j.Excess > 1e-12) ++needed;
                Assert.True(j.Excess <= Lost(j) + 1e-14, $"mesh {i}: beyond its bound by {j.Excess:E2}, lost {Lost(j):E2}");
            }
            Assert.True(answered > 390 && needed >= 8, $"{answered} answered, {needed} with a vertex beyond its own bound");
        }

        // the count itself, on runs that need every part of it
        [Theory]
        [InlineData(0, 0, 1.4299021202106961E-07)]
        [InlineData(1, 2, 2.7585994112926213E-07)]
        [InlineData(1, 31, 4.2492561587947224E-06)]          // (the sum: the rounds do not settle)
        [InlineData(2, 3, 4.90004407292165E-13)]
        public void LostBound_IsPinned(int mesh, int source, double expected)
        {
            DMesh3 m = mesh == 0 ? Box() : mesh == 1 ? LargeBox() : new Sphere3Generator_NormalizedCube { Radius = 1, EdgeVertices = 6 }.Generate().MakeDMesh();
            Judged j = Judge(m, source); Assert.Equal(expected, Lost(j)); Assert.Equal(source == 31, j.Run.LostBoundSummed);
            Judged sum = Judge(m, source, g => g.LostRounds = 0); Assert.True(sum.Run.LostBoundSummed); Assert.True(Lost(sum) >= Lost(j));
        }

        // cones over a heptagon with a needle: on the first a vertex that does not emit has offers from vertices that cannot come before it, on the second the largest loss reaches a vertex
        // as the third corner of a triangle
        static DMesh3 ConesA() => Mesh(new[] { (0.0, 0.0, 0.6406505026112546), (1, 0, 0), (0.6234898018587336, 0.7818314824680298, 0.317691055786652), (-0.22252093395631434, 0.9749279121818236, 0),
                (-0.900968867902419, 0.43388373911755823, 0.6812012869311502), (-0.9009688679024191, -0.433883739117558, 0), (-0.2225209339563146, -0.9749279121818236, 0.3430925196703023), (0.6234898018587334, -0.7818314824680299, 0),
                (0.1, 0, -0.5), (-0.22252467731716968, -0.9749154656687267, 0.3430921457662683), (-2.9834849971725966E-09, -3.741126341541162E-09, 0.640650500119801) },
            new[] { (0, 1, 2), (8, 2, 1), (2, 4, 0), (8, 3, 2), (4, 2, 3), (8, 4, 3), (0, 4, 5), (8, 5, 4), (0, 5, 10), (8, 6, 5), (0, 6, 7), (8, 7, 6), (0, 7, 1), (8, 1, 7), (5, 6, 9), (6, 0, 9), (5, 9, 10), (9, 0, 10) });
        static DMesh3 ConesB() => Mesh(new[] { (0.0, 0.0, 0.49206171803738075), (1, 0, 0), (0.6234898018587336, 0.7818314824680298, 0.17166146946682662), (-0.22252093395631434, 0.9749279121818236, 0),
                (-0.900968867902419, 0.43388373911755823, 0.5830517017669284), (-0.9009688679024191, -0.433883739117558, 0), (-0.2225209339563146, -0.9749279121818236, 0.14431641886211766), (0.6234898018587334, -0.7818314824680299, 0),
                (0.1, 0, -0.5), (0.09999999999999896, -1.059905488059879E-14, -0.499999999999993), (0.09999999999989015, 3.8496412174785376E-28, -0.4999999999999132) },
            new[] { (0, 1, 2), (8, 2, 1), (0, 2, 3), (8, 3, 2), (0, 3, 4), (8, 4, 3), (0, 4, 5), (8, 5, 10), (0, 5, 6), (8, 6, 5), (0, 6, 7), (8, 7, 9), (0, 7, 1), (8, 1, 7), (7, 6, 9), (6, 8, 9), (5, 4, 10), (4, 8, 10) });

        [Fact]
        public void LostBound_OnCones_IsPinned()
        {
            Assert.Equal(5.8270099968203221E-14, Judge(ConesA(), 0).Run.LostBound); Assert.Equal(1.5919948610488528E-11, Judge(ConesB(), 0).Run.LostBound);
        }

        // a bound that a vertex got after its windows were made adds to the loss in full: the offers are compared with what the vertex emitted, not with the raised bound
        [Fact]
        public void BoundThatRoseAfterTheEmission_IsNotTakenOffTheOffers()
        {
            foreach (int source in new[] { 0, 3, 8 }) {
                double[] lost = new double[2];
                for (int k = 0; k < 2; ++k) {
                    var g = new PolyhedralGeodesicDistance(Box()) { SecondAttempt = false, EmissionLog = new System.Collections.Generic.List<(int, double, double, double, double, double)>() }; double plant = k * 1e-9;
                    g.AroundLimit = (after, d, xi, cov) => { if (!after) foreach (int v in g.EmissionLog.Select(x => x.Vertex).Distinct()) cov[v] += plant; };
                    Assert.Equal(Ok, g.Compute(new[] { source })); lost[k] = g.LostBound;
                }
                Assert.InRange(lost[1] - lost[0], 1.9999e-9, 2.0001e-9);        // (the plant in units of the mesh)
            }
        }

        // the sums over the runs from every vertex
        [Theory]
        [InlineData(0, 2.1153748702061168E-06, 11)]
        [InlineData(1, 3.0846353807620675E-05, 34)]
        [InlineData(2, 2.6750211003782348E-11, 56)]
        [InlineData(3, 0.00022228996909386741, 35)]
        public void LostBound_FromEverySource_IsPinned(int mesh, double expected, int runs)
        {
            DMesh3 m = mesh == 0 ? Box() : mesh == 1 ? LargeBox() : mesh == 2 ? Dented(4) : Bent(); double sum = 0; int count = 0;
            foreach (int source in m.VertexIndices()) {
                var g = new PolyhedralGeodesicDistance(m) { SecondAttempt = false }; if (g.Compute(new[] { source }) != Ok) continue;
                ++count; sum += g.LostBound;
            }
            Assert.Equal((expected, runs), (sum, count));
        }

        static DMesh3 Dented(int edgeVertices)
        {
            DMesh3 m = new Sphere3Generator_NormalizedCube { Radius = 1, EdgeVertices = edgeVertices }.Generate().MakeDMesh();
            foreach (int v in m.VertexIndices()) { Vector3d p = m.GetVertex(v); m.SetVertex(v, p * (0.5 + 0.5 * Math.Abs(p.x * p.y))); }
            return m;
        }

        // an open sheet with folds and columns 1e-9 to 1e-4 apart
        static DMesh3 Bent()
        {
            var m = new DMesh3(); double[] xs = { 0, 0.3, 0.3 + 1e-9, 0.3 + 1e-6, 0.6, 0.6 + 1e-4, 1 }, ys = { 0, 0.2, 0.2 + 1e-7, 0.5, 0.8 };
            foreach (double x in xs) foreach (double y in ys) m.AppendVertex(new Vector3d(x, y, 0.4 * Math.Abs(x - 0.45) + 0.7 * (x - 0.3) * (y - 0.4)));
            for (int i = 0; i + 1 < xs.Length; ++i) for (int j = 0; j + 1 < ys.Length; ++j) {
                int a = i * ys.Length + j, b = a + ys.Length; if ((i + j) % 2 == 0) { m.AppendTriangle(a, b, b + 1); m.AppendTriangle(a, b + 1, a + 1); } else { m.AppendTriangle(a, b, a + 1); m.AppendTriangle(b, b + 1, a + 1); }
            }
            return m;
        }

        [Theory]
        [InlineData(5, 4, 5.5, 1)]
        [InlineData(5, 4.5, 6, 1)]
        [InlineData(5, 4.5, double.PositiveInfinity, double.PositiveInfinity)]
        public void ErrorBetweenTheProvenBounds(double d, double lower, double upper, double expected)
        {
            double x = PolyhedralGeodesicDistance.ErrorBetween(d, lower, upper); Assert.True(x >= expected && x <= expected * (1 + 1e-15));
        }

        [Theory]
        [InlineData(1, 2, double.PositiveInfinity, 10, 3)]
        [InlineData(1, 2, 2, 10, 2)]                        // the second attempt knows better
        [InlineData(1, 2, 0.5, 10, 1)]                      // never below the run's own bound
        [InlineData(1, 20, double.PositiveInfinity, 10, 10)]
        [InlineData(1, 20, 12, 10, 10)]
        public void StatedError(double own, double lost, double proof, double limit, double expected)
        {
            double x = PolyhedralGeodesicDistance.StatedError(own, lost, proof, limit); Assert.InRange(x, expected, expected * (1 + 1e-15));
        }

        // a run whose own bound and lost one together pass the limit is compared with the second attempt; without it the limit is stated
        [Fact]
        public void RunThatCannotShowItsError_IsCheckedOrStatesTheLimit()
        {
            DMesh3 m = Dented(4);         // (with dents, so that some vertices emit)
            double limit = 1e-4 * m.CachedBounds.MaxDim;
            // the plant: a neighbour of the source that emits forgets a bound. Its distance is the edge, so its own bound falls again (LimitByPaths) and only the lost one stays
            PolyhedralGeodesicDistance Run(bool second, double plant)
            {
                var g = new PolyhedralGeodesicDistance(m) { SecondAttempt = second, EmissionLog = new System.Collections.Generic.List<(int, double, double, double, double, double)>() };
                g.AroundLimit = (after, d, xi, cov) => {
                    if (after) return; int far = m.VertexIndices().OrderByDescending(v => d[v]).First(), at = g.EmissionLog.Select(x => x.Vertex).First(v => v != 3 && m.FindEdge(v, 3) >= 0);
                    cov[at] += plant * 1e-4 * d[far];
                };
                Assert.Equal(Ok, g.Compute(new[] { 3 })); return g;
            }
            var plain = Run(true, 0); Assert.Null(plain.LastCheck); Assert.Null(Run(true, 0.1).LastCheck);
            var check = Run(true, 3); Assert.NotNull(check.LastCheck); Assert.False(check.Proven); Assert.True(check.LostBound > limit, $"{check.LostBound}"); Assert.True(check.MaxErrorBound < 0.1 * limit, $"{check.MaxErrorBound} {limit}");
            double stated = Run(false, 3).MaxErrorBound; Assert.InRange(stated, limit * (1 - 1e-12), limit * (1 + 1e-12));
            Assert.Equal(plain.Distance, check.Distance);
        }

        // a folded sheet, symmetric up to 1e-5. Every value offered to vertex 9 is 5e-5 too long and its bound does not say so. In a tie of that size the pruning took the window that covers
        // vertex 9's far side, and nothing else covered it: a vertex was too long by the size of the sheet. The reserve holds the window
        [Fact]
        public void NearTie_DoesNotCostTheCoveringWindow()
        {
            DMesh3 m = Mesh(new[] { (0.0, 0.0, 2.0), (0, 1, 2), (0, 2, 2), (0, 3, 2), (1, 0, 1), (1, 1, 0.8), (1, 2, 0.8), (1, 3, 1), (2.000027, 0, 3E-05), (2.00004, 1, 0), (2, 2, -4.4E-05), (2.00002, 3, -5E-05), (3, 0, 1), (3, 1, 0.8), (3, 2, 0.8), (3, 3, 1) },
                new[] { (0, 4, 1), (1, 4, 5), (2, 5, 6), (3, 6, 7), (4, 8, 5), (5, 8, 9), (5, 9, 6), (6, 9, 10), (6, 10, 11), (6, 11, 7), (8, 12, 9), (9, 12, 13), (9, 13, 10), (10, 13, 14), (10, 14, 11), (11, 14, 15) });
            var truth = new PolyhedralGeodesicDistance(m); Assert.Equal(Ok, truth.Compute(new[] { 8 }));
            foreach (bool reserve in new[] { false, true }) {
                double[] d = null, cov = null; double scale = 0; var plant = new double[16]; plant[9] = 5e-5;
                var g = new PolyhedralGeodesicDistance(m) { SecondAttempt = false, UseReserve = reserve, PlantedError = plant };
                g.AroundLimit = (after, x, xi, c) => { if (after) { d = (double[])x.Clone(); cov = (double[])c.Clone(); scale = m.GetVertex(8).Distance(m.GetVertex(12)) / x[12]; } };
                g.Compute(new[] { 8 }); double excess = m.VertexIndices().Max(v => (d[v] - cov[v]) * scale - truth.Distance[v]) - g.LostBound;
                if (reserve) { Assert.True(excess <= 1e-9, $"{excess}"); Assert.Equal(0, g.OpenLosses); } else Assert.True(excess > 0.9, $"{excess}");
            }
        }

        // every place that cuts a window records the reserve it was cut with: a pin of the counts, since one forgotten place rarely changes a result
        [Fact]
        public void EveryCutOfAWindow_IsRecorded()
        {
            var cuts = new[] { Box(), LargeBox(), Dented(4), Bent() }.Select(m => { var g = new PolyhedralGeodesicDistance(m) { SecondAttempt = false }; Assert.Equal(Ok, g.Compute(new[] { 0 })); return g.NotedCuts; }).ToArray();
            Assert.Equal(new long[] { 136, 701, 687, 495 }, cuts);
        }

        // a loss found after the windows were cut: the run is repeated with the losses known, on the same instance as on a new one, also for sources that can be read only once
        [Fact]
        public void LossFoundLate_RepeatsTheRun()
        {
            int repeated = 0, limited = 0;
            foreach (var m in new[] { Box(), LargeBox(), Dented(4), Bent() }) {
                var again = new PolyhedralGeodesicDistance(m) { SecondAttempt = false };
                foreach (int source in m.VertexIndices()) {
                    if (again.Compute(new[] { source }) != Ok) continue;
                    Assert.Equal(0, again.OpenLosses); if (again.RepeatedRuns == 0) continue; ++repeated;
                    var once = new System.Collections.Generic.Queue<int>(new[] { source }); System.Collections.Generic.IEnumerable<int> Read() { while (once.Count > 0) yield return once.Dequeue(); }
                    var g = new PolyhedralGeodesicDistance(m) { SecondAttempt = false }; Assert.Equal(Ok, g.Compute(Read()));
                    Assert.Equal(g.Distance.Select(BitConverter.DoubleToInt64Bits), again.Distance.Select(BitConverter.DoubleToInt64Bits)); Assert.Equal((g.MaxErrorBound, g.Windows, g.RepeatedRuns), (again.MaxErrorBound, again.Windows, again.RepeatedRuns));

                    // not repeated: the sum proves nothing, so the limit is stated, or what the second attempt shows
                    double limit = 1e-4 * m.CachedBounds.MaxDim; var first = new PolyhedralGeodesicDistance(m) { SecondAttempt = false, RepeatForLosses = false };
                    Assert.Equal(Ok, first.Compute(new[] { source })); Assert.True(first.OpenLosses > 0); Assert.InRange(first.MaxErrorBound, limit * (1 - 1e-12), limit * (1 + 1e-12));
                    var check = new PolyhedralGeodesicDistance(m) { RepeatForLosses = false }; Assert.Equal(Ok, check.Compute(new[] { source })); Assert.True(check.Proven || check.LastCheck != null); Assert.True(check.MaxErrorBound < 0.1 * limit, $"{check.MaxErrorBound}");

                    // a repeated run that ends at the window limit: the first one stands
                    if (g.Windows <= first.Windows) continue; ++limited;
                    var little = new PolyhedralGeodesicDistance(m) { SecondAttempt = false, MaxWindows = first.Windows }; Assert.Equal(Ok, little.Compute(new[] { source }));
                    Assert.Equal(first.Distance.Select(BitConverter.DoubleToInt64Bits), little.Distance.Select(BitConverter.DoubleToInt64Bits)); Assert.True(little.OpenLosses > 0 && little.RepeatedRuns > 1); Assert.Equal(first.MaxErrorBound, little.MaxErrorBound);
                }
            }
            Assert.Equal((52, 38), (repeated, limited));
        }

        // the second attempt's bounds belong to one run: a later run on the same instance, which it does not check, may not use them
        [Fact]
        public void ProofOfOneRun_IsNotUsedForTheNext()
        {
            DMesh3 m = Dented(4); double limit = 1e-4 * m.CachedBounds.MaxDim;
            var g = new PolyhedralGeodesicDistance(m) { EmissionLog = new System.Collections.Generic.List<(int, double, double, double, double, double)>() };
            g.AroundLimit = (after, d, xi, cov) => {
                if (after) return; int far = m.VertexIndices().OrderByDescending(v => d[v]).First(), at = g.EmissionLog.Select(x => x.Vertex).First(v => v != 3 && m.FindEdge(v, 3) >= 0);
                cov[at] += 3e-4 * d[far];
            };
            Assert.Equal(Ok, g.Compute(new[] { 3 })); Assert.True(g.MaxErrorBound < 0.1 * limit);
            g.SecondAttempt = false; g.EmissionLog.Clear();
            Assert.Equal(Ok, g.Compute(new[] { 3 })); Assert.InRange(g.MaxErrorBound, limit * (1 - 1e-12), limit * (1 + 1e-12));
        }

        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void LostBound_InEveryFrame(string name)
        {
            Similarity s = Similarity.ByName(name); DMesh3 a = LargeBox(), b = Invariance.Transformed(a, s); Judged ja = Judge(a, 2), jb = Judge(b, 2);
            if (s.IsExact) { Assert.Equal(ja.Run.LostBound * s.Scale, jb.Run.LostBound); Assert.Equal(ja.Run.MaxErrorBound * s.Scale, jb.Run.MaxErrorBound); }
            else if (jb != null) Assert.True(jb.Excess <= Lost(jb) + 1e-14, $"beyond its bound by {jb.Excess:E2}, lost {Lost(jb):E2}");
        }

        [Fact]
        public void SecondComputeOnOneInstance_CountsAfresh()
        {
            var g = new PolyhedralGeodesicDistance(LargeBox()) { SecondAttempt = false }; g.Compute(new[] { 2 }); double lost = g.LostBound, bound = g.MaxErrorBound;
            g.Compute(new[] { 31 }); Assert.NotEqual(lost, g.LostBound); g.Compute(new[] { 2 }); Assert.Equal((lost, bound), (g.LostBound, g.MaxErrorBound));
            g.MaxDistance = 0; g.Compute(new[] { 2 }); Assert.True(g.LostBound < 1e-300);
        }
    }
}
