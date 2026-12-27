using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Reducer.CountLostSurface (#4153): the cost of a collapse counts the surface that it leaves behind, so thin walls are not cut
    /// off while another collapse would move the surface less.
    /// </summary>
    public class ReducerLostSurfaceTests
    {
        static DMesh3 Box(Vector3d min, Vector3d max)
        {
            var g = new GridBox3Generator { Box = new Box3d(0.5 * (min + max), 0.5 * (max - min)), EdgeVertices = 2, NoSharedVertices = false };
            g.Generate();
            return g.MakeDMesh();
        }

        static DMesh3 Solid(DMesh3 a, DMesh3 b, ExactMeshBoolean.Operations op)
        {
            var pipeline = new SolidBooleanPipeline(a, b, op);
            Assert.True(pipeline.Compute(), pipeline.Status.ToString());
            return new DMesh3(pipeline.Result, true);
        }

        /// <summary> four walls of thickness 2 that meet at right angles, open on two sides (28 triangles, the shape of Thingi10K 74151) </summary>
        static DMesh3 FourWalls() => Solid(Box(Vector3d.Zero, new Vector3d(28, 24, 28)), Box(new Vector3d(2, 2, -5), new Vector3d(40, 22, 26)), ExactMeshBoolean.Operations.Difference);

        /// <summary> 2 to 5 crossing plates of a random thickness of 2 to 8 % of their size </summary>
        static DMesh3 Plates(int seed)
        {
            var r = new Random(seed);
            double U(double a, double b) => a + (b - a) * r.NextDouble();
            double t = U(0.02, 0.08);
            int n = r.Next(2, 6), first = r.Next(3);
            DMesh3 m = null;
            for (int i = 0; i < n; ++i) {
                var h = new Vector3d(U(.4, 1.3), U(.4, 1.3), U(.4, 1.3));
                h[(first + i) % 3] = t;
                var c = new Vector3d(U(-.5, .5), U(-.5, .5), U(-.5, .5));
                m = m == null ? Box(c - h, c + h) : Solid(m, Box(c - h, c + h), ExactMeshBoolean.Operations.Union);
            }
            return m;
        }

        static DMesh3 WavyTorus(int n, int k)
        {
            var m = new DMesh3();
            for (int i = 0; i < n; ++i) for (int j = 0; j < k; ++j) {
                double a = 2 * Math.PI * i / n, b = 2 * Math.PI * j / k, q = 0.35 * (1 + 0.1 * Math.Sin(5 * a + 3 * b)), r = 1 + q * Math.Cos(b);
                m.AppendVertex(new Vector3d(r * Math.Cos(a), r * Math.Sin(a), q * Math.Sin(b)));
            }
            for (int i = 0; i < n; ++i) for (int j = 0; j < k; ++j) {
                int a = i * k + j, b = (i + 1) % n * k + j, c = (i + 1) % n * k + (j + 1) % k, d = i * k + (j + 1) % k;
                m.AppendTriangle(a, b, c); m.AppendTriangle(a, c, d);
            }
            return m;
        }

        static DMesh3 Reduced(DMesh3 input, int triangles, bool count, Action<Reducer> set = null)
        {
            var m = new DMesh3(input);
            var r = new Reducer(m) { PreventSelfIntersections = true, CountLostSurface = count };
            set?.Invoke(r);
            r.ReduceToTriangleCount(triangles);
            return new DMesh3(m, true);
        }

        /// <summary> the two-sided distance as a share of the diagonal of a </summary>
        static double Distance(DMesh3 a, DMesh3 b)
        {
            double diag = a.GetBounds().DiagonalLength;
            var hd = new MeshHausdorffDistance(a, b) { Tolerance = 1e-3 * diag };
            hd.Compute();
            return hd.UpperBound / diag;
        }

        static bool Same(DMesh3 a, DMesh3 b, double scale = 1)
        {
            return a.VertexCount == b.VertexCount && a.TriangleCount == b.TriangleCount
                && a.VertexIndices().All(v => a.GetVertex(v) * scale == b.GetVertex(v)) && a.TriangleIndices().All(t => a.GetTriangle(t) == b.GetTriangle(t));
        }

        [Fact]
        public void FourThinWalls_HalfOfTheTriangles_NoCornerIsCutOff()
        {
            DMesh3 walls = FourWalls();
            Assert.Equal(28, walls.TriangleCount);
            DMesh3 with = Reduced(walls, 14, true), without = Reduced(walls, 14, false);
            Assert.Equal(14, with.TriangleCount);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(with));
            // (every corner of the input is near the result; without the option one is 40 % of the diagonal away)
            Assert.True(Distance(walls, without) > 0.3, "the case does not exercise the option: " + Distance(walls, without));
            Assert.True(Distance(walls, with) < 0.2, Distance(walls, with).ToString());
double volume(DMesh3 m) => MeshMeasurements.VolumeArea(m, m.TriangleIndices(), m.GetVertex).x;
            Assert.True(volume(with) > 0.8 * volume(walls) && volume(without) < 0.5 * volume(walls), $"{volume(walls)} {volume(with)} {volume(without)}");
        }

        [Fact]
        public void CrossingPlates_CloserToTheInput_AndClean()
        {
            double log = 0;
            int better = 0, worse = 0;
            var seeds = Enumerable.Range(1, 40).ToArray();
            foreach (int seed in seeds) {
                DMesh3 input = Plates(seed);
                int target = Math.Max(4, input.TriangleCount / 4);
                DMesh3 with = Reduced(input, target, true), without = Reduced(input, target, false);
                Assert.Equal("", MeshRobustRepair.NotCleanReason(with));
                double ratio = Distance(input, with) / Distance(input, without);
                log += Math.Log(ratio);
                if (ratio < 0.8) ++better;
                if (ratio > 1.25) ++worse;
            }
            Assert.True(Math.Exp(log / seeds.Length) < 0.85, $"ratio {Math.Exp(log / seeds.Length)}, better {better}, worse {worse}");
            Assert.True(better > 4 * worse, $"better {better}, worse {worse}");
        }

        /// <summary> plates without their uppermost faces: the border keeps its vertices, and is priced where the collapse leaves them </summary>
        [Fact]
        public void OpenPlates_CloserToTheInput_BorderInPlace()
        {
            double log = 0;
            int[] seeds = { 1, 3, 7, 12, 16, 30, 34, 37, 43, 45 };      // (34 and 43: no gain if the middle of the edge is tried at the border too)
            foreach (int seed in seeds) {
                DMesh3 input = Plates(seed);
                double top = input.GetBounds().Max.y;
                foreach (int t in input.TriangleIndices().Where(t => input.GetTriNormal(t).y > 0.9 && input.GetTriCentroid(t).y > top - 1e-6).ToList())
                    input.RemoveTriangle(t);
                input = new DMesh3(input, true);
                Assert.False(input.IsClosed());
                DMesh3 with = Reduced(input, input.TriangleCount / 4, true), without = Reduced(input, input.TriangleCount / 4, false);
                var places = new HashSet<Vector3d>(input.VertexIndices().Where(input.IsBoundaryVertex).Select(input.GetVertex));
                Assert.All(with.VertexIndices().Where(with.IsBoundaryVertex), v => Assert.Contains(with.GetVertex(v), places));
                double ratio = Distance(input, with) / Distance(input, without);
                if (seed == 34) Assert.True(ratio < 0.95, ratio.ToString());
                log += Math.Log(ratio);
            }
            Assert.True(Math.Exp(log / seeds.Length) < 0.7, Math.Exp(log / seeds.Length).ToString());
        }

        // the same rule, straight from its definition: seven points of every old triangle, each against every new triangle
        static double SlowLoss(DMesh3 m, int eid, Vector3d p)
        {
            Index2i ev = m.GetEdgeV(eid);
            var old = m.VtxTrianglesItr(ev.a).Union(m.VtxTrianglesItr(ev.b)).ToList();
            var replaced = new List<Triangle3d>();
            foreach (int t in old) {
                Index3i tv = m.GetTriangle(t);
                if (tv.array.Contains(ev.a) && tv.array.Contains(ev.b)) continue;
                Vector3d at(int v) => v == ev.a || v == ev.b ? p : m.GetVertex(v);
                replaced.Add(new Triangle3d(at(tv.a), at(tv.b), at(tv.c)));
            }
            double sqr(Vector3d x) => replaced.Min(t => new DistPoint3Triangle3(x, t).GetSquared());
            double sum = 0;
            foreach (int t in old) {
                Index3i tv = m.GetTriangle(t);
                Vector3d a = m.GetVertex(tv.a), b = m.GetVertex(tv.b), c = m.GetVertex(tv.c);
                sum += m.GetTriArea(t) / 60 * (3 * (sqr(a) + sqr(b) + sqr(c)) + 8 * (sqr(0.5 * (a + b)) + sqr(0.5 * (b + c)) + sqr(0.5 * (c + a))) + 27 * sqr((a + b + c) / 3));
            }
            return 10 * sum;
        }

        [Fact]
        public void Loss_IsTheIntegralOverAllOldTriangles()
        {
            var rnd = new Random(3);
            int checks = 0, positive = 0;
            foreach (DMesh3 m in new[] { Plates(3), FourWalls(), WavyTorus(12, 6) }) {
                var r = new Reducer(m);     // (its quadrics have the scale 1 for a mesh of this size)
                foreach (int eid in m.EdgeIndices().ToList()) {
                    Vector3d a = m.GetEdgePoint(eid, 0), b = m.GetEdgePoint(eid, 1), mid = 0.5 * (a + b);
                    var aside = new Vector3d(rnd.NextDouble() - 0.5, rnd.NextDouble() - 0.5, rnd.NextDouble() - 0.5) * a.Distance(b);
                    foreach (Vector3d p in new[] { a, b, mid, mid + aside, mid + 3 * aside }) {
                        double slow = SlowLoss(m, eid, p), fast = r.SurfaceLossOf(eid, p);
                        double area = m.VtxTrianglesItr(m.GetEdgeV(eid).a).Sum(t => m.GetTriArea(t)), size = m.GetBounds().DiagonalLength;
                        Assert.True(Math.Abs(slow - fast) <= 1e-12 * area * size * size + 1e-12 * slow, $"edge {eid}: {fast}, by definition {slow}");
                        ++checks;
                        if (slow > 1e-6 * area * size * size) ++positive;
                    }
                }
            }
            Assert.True(checks > 1000 && positive > 500, $"{checks} {positive}");
        }

        /// <summary> where the surface is not folded, and in the modes without the option, the result is that of the quadric alone </summary>
        [Fact]
        public void UnfoldedSurface_AndOtherModes_StayAsTheyWere()
        {
            DMesh3 torus = WavyTorus(60, 40);
            Assert.True(Same(Reduced(torus, 2400, false), Reduced(torus, 2400, true)));

            DMesh3 plates = Plates(5);
            DMesh3 limited(bool count, Action<Reducer> run)
            {
                var m = new DMesh3(plates);
                run(new Reducer(m) { CountLostSurface = count });
                return new DMesh3(m, true);
            }
            double diag = plates.GetBounds().DiagonalLength;
            Assert.True(Same(limited(false, r => r.ReduceToMaxQuadricError(1e-3)), limited(true, r => r.ReduceToMaxQuadricError(1e-3))));
            Assert.True(Same(limited(false, r => r.ReduceToEdgeLength(0.3 * diag)), limited(true, r => r.ReduceToEdgeLength(0.3 * diag))));
            int target = plates.TriangleCount / 4;
            foreach (Action<Reducer> set in new Action<Reducer>[] { r => r.AreaWeightedQuadrics = false, r => r.PairCoincidentVertices = true })
                Assert.True(Same(Reduced(plates, target, false, set), Reduced(plates, target, true, set)));
            Assert.False(Same(Reduced(plates, target, false), Reduced(plates, target, true)));
            // (a target in vertices uses it like one in triangles)
            Assert.False(Same(limited(false, r => r.ReduceToVertexCount(plates.VertexCount / 4)), limited(true, r => r.ReduceToVertexCount(plates.VertexCount / 4))));
        }

        [Fact]
        public void AnyFrame_StaysAsClose()
        {
            foreach (int seed in new[] { 2, 7 }) {
                DMesh3 input = Plates(seed);
                int target = input.TriangleCount / 4;
                DMesh3 reference = Reduced(input, target, true);
                double distance = Distance(input, reference), without = Distance(input, Reduced(input, target, false));
                foreach (Similarity s in Similarity.All()) {
                    var moved = new DMesh3(input);
                    foreach (int v in moved.VertexIndices()) moved.SetVertex(v, s.Apply(input.GetVertex(v)));
                    DMesh3 result = Reduced(moved, target, true);
                    if (s.IsExact) {
                        Assert.True(Same(reference, result, s.Scale), $"seed {seed}, {s.Name}");
                        continue;
                    }
                    Assert.Equal("", MeshRobustRepair.NotCleanReason(result));
                    // (many collapses of such a part cost the same, so another frame takes them in another order)
                    double d = Distance(moved, result);
                    Assert.True(d < 1.6 * distance && d < 1.1 * without, $"seed {seed}, {s.Name}: {d}, as given {distance}, without the option {without}");
                }
            }
        }

        [Fact]
        public void SecondReduction_OnTheSameInstance_IsThatOfANewOne()
        {
            DMesh3 a = new DMesh3(Plates(4)), b = new DMesh3(a);
            int n = a.TriangleCount;
            var r = new Reducer(a) { PreventSelfIntersections = true };
            r.ReduceToTriangleCount(n / 2);
            Assert.True(r.SurfaceLossPutBack > 0);
            r.ReduceToTriangleCount(n / 4);
            new Reducer(b) { PreventSelfIntersections = true }.ReduceToTriangleCount(n / 2);
            new Reducer(b) { PreventSelfIntersections = true }.ReduceToTriangleCount(n / 4);
            Assert.True(Same(new DMesh3(a, true), new DMesh3(b, true)));
        }
    }
}
