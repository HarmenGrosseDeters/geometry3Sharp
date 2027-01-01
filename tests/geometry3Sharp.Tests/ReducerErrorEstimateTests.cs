using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Reducer.LargestErrorEstimate (#4641): the errors to the planes stay near 0 where a thin part draws back along its own faces, so the distance of original
    /// vertices to the result counts too.
    /// </summary>
    public class ReducerErrorEstimateTests
    {
        // bent leaves with two sides that are welded at the rim and up to 1 % of the size apart inside: too far for a rim that is held
        static DMesh3 ThinLeaves(int count, int n, int seed = 1)
        {
            var rnd = new Random(seed);
            var m = new DMesh3(false);
            for (int k = 0; k < count; ++k) {
                Quaterniond turn = Quaterniond.AxisAngleD(new Vector3d(rnd.NextDouble() - 0.5, rnd.NextDouble() - 0.5, rnd.NextDouble() - 0.5).Normalized, 360 * rnd.NextDouble());
                var at = new Vector3d(rnd.NextDouble(), rnd.NextDouble(), rnd.NextDouble());
                double size = 0.3 + rnd.NextDouble();
                int[,] front = new int[n + 1, n + 1], back = new int[n + 1, n + 1];
                for (int i = 0; i <= n; ++i)
                    for (int j = 0; j <= n; ++j) {
                        double u = (double)i / n, v = (double)j / n, half = 0.01 * Math.Min(Math.Min(u, 1 - u), Math.Min(v, 1 - v));
                        front[i, j] = m.AppendVertex(at + turn * (size * new Vector3d(u, v, 0.3 * u * u + half)));
                        back[i, j] = half == 0 ? front[i, j] : m.AppendVertex(at + turn * (size * new Vector3d(u, v, 0.3 * u * u - half)));
                    }
                for (int i = 0; i < n; ++i)
                    for (int j = 0; j < n; ++j) {
                        bool first = (i < n / 2.0) == (j < n / 2.0);
                        foreach (int[,] g in new[] { front, back }) {
                            int a = g[i, j], b = g[i + 1, j], c = g[i + 1, j + 1], d = g[i, j + 1];
                            foreach (Index3i t in first ? new[] { new Index3i(a, b, c), new Index3i(a, c, d) } : new[] { new Index3i(a, b, d), new Index3i(b, c, d) })
                                Assert.True((g == front ? m.AppendTriangle(t.a, t.b, t.c) : m.AppendTriangle(t.a, t.c, t.b)) >= 0);
                        }
                    }
            }
            return m;
        }

        static Reducer Reduce(DMesh3 m, double share, int samples = 2000)
        {
            var r = new Reducer(m) { CheckSelfIntersections = false, KeepShape = false, ErrorSamples = samples };
            r.ReduceToTriangleCount((int)(share * m.TriangleCount));
            return r;
        }

        static double Largest(DMesh3 a, DMesh3 b)
        {
            var h = new MeshHausdorffDistance(a, b) { Tolerance = 1e-3 * a.GetBounds().DiagonalLength };
            h.Compute();
            return h.LowerBound;
        }

        // the largest distance of the vertices of a to b, by looking at every triangle
        static double Plain(DMesh3 a, DMesh3 b, int step = 1)
        {
            double d = 0;
            foreach (int v in a.VertexIndices().Where((_, i) => i % step == 0))
                d = Math.Max(d, b.TriangleIndices().Min(t => MeshQueries.TriDistanceSqr(b, t, a.GetVertex(v))));
            return Math.Sqrt(d);
        }

        [Fact]
        public void ThinLeavesThatDrawBack_AreSeen()
        {
            int unseen = 0;
            for (int seed = 1; seed <= 6; ++seed)
                foreach (double share in new[] { 0.25, 0.1 }) {
                    DMesh3 m = ThinLeaves(6, 8, seed), c = new DMesh3(m), planes = new DMesh3(m);
                    double size = m.GetBounds().DiagonalLength, old = Reduce(planes, share, 0).LargestErrorEstimate, now = Reduce(c, share).LargestErrorEstimate, d = Largest(m, c);
                    Assert.Equal("", Invariance.Difference(planes, c));
                    Assert.Equal(Math.Max(old, Plain(m, c)), now, 1e-12 * size);
                    if (d < 0.05 * size)
                        continue;
                    Assert.True(now >= 0.5 * d && now > 0.01 * size, $"{seed} {share}: {now} for {d}, {old} by the planes");
                    if (old < 0.01 * size)
                        ++unseen;
                }
            Assert.True(unseen >= 3, $"only {unseen} results show the fault of the planes alone");
        }

        // above 2,000 vertices every second, third, ... is taken; the order in which they are asked does not matter
        [Fact]
        public void LargeMesh_IsSampledEvenly()
        {
            DMesh3 m = ThinLeaves(12, 14), c = new DMesh3(m);
            Assert.InRange(m.VertexCount, 4001, 6000);
            Reducer r = Reduce(c, 0.1);
            Assert.Equal(Math.Max(Reduce(new DMesh3(m), 0.1, 0).LargestErrorEstimate, Plain(m, c, 3)), r.LargestErrorEstimate, 1e-12);
        }

        [Fact]
        public void MeasuredOnce_AndOnlyOnTheResult()
        {
            DMesh3 m = ThinLeaves(6, 8), c = new DMesh3(m), changed = new DMesh3(m), planes = new DMesh3(m);
            Reducer r = Reduce(c, 0.1), moved = Reduce(changed, 0.1);
            double first = r.LargestErrorEstimate, old = Reduce(planes, 0.1, 0).LargestErrorEstimate;
            Assert.True(first > 2 * old, $"{first} {old}");
            // (read before the change: it stays)
            MeshTransforms.Translate(c, 100 * Vector3d.AxisX);
            Assert.Equal(first, r.LargestErrorEstimate);
            // (first read after the change: it can't be measured any more and says so, also when read again)
            MeshTransforms.Translate(changed, 100 * Vector3d.AxisX);
            Assert.True(double.IsNaN(moved.LargestErrorEstimate) && double.IsNaN(moved.LargestErrorEstimate));
            // (one removed triangle is a change too; the next reduction starts again)
            Reducer cut = Reduce(changed = new DMesh3(m), 0.1);
            changed.RemoveTriangle(changed.TriangleIndices().First());
            Assert.True(double.IsNaN(cut.LargestErrorEstimate));
            cut.ReduceToTriangleCount(changed.TriangleCount);
            Assert.Equal(0, cut.LargestErrorEstimate);
            // (nothing left)
            cut.ReduceToTriangleCount(changed.TriangleCount - 2);
            foreach (int t in changed.TriangleIndices().ToList())
                changed.RemoveTriangle(t);
            Assert.True(double.IsNaN(cut.LargestErrorEstimate));
        }

        class RemovesAll : Reducer
        {
            public RemovesAll(DMesh3 m) : base(m) { CheckSelfIntersections = false; }
            protected override void Precompute(bool bMeshIsClosed = false)
            {
                foreach (int t in mesh.TriangleIndices().ToList())
                    mesh.RemoveTriangle(t);
            }
        }

        // a tall cone on a shallow one: the new vertices lie outside of all planes they stand for, farther than any original vertex is from the result
        static DMesh3 DoubleCone(int sides)
        {
            var m = DMesh3.WithoutNormals();
            int top = m.AppendVertex(new Vector3d(0, 0, 8)), bottom = m.AppendVertex(new Vector3d(0, 0, -0.2));
            for (int i = 0; i < sides; ++i) m.AppendVertex(new Vector3d(PortableMath.Cos(2 * Math.PI * i / sides), PortableMath.Sin(2 * Math.PI * i / sides), 0));
            for (int i = 0; i < sides; ++i) {
                int a = 2 + i, b = 2 + (i + 1) % sides;
                m.AppendTriangle(a, b, top); m.AppendTriangle(b, a, bottom);
            }
            return m;
        }

        [Fact]
        public void ThePlanesCount_WhereTheySeeMoreThanTheVertices()
        {
            DMesh3 input = DoubleCone(8), a = new DMesh3(input), b = new DMesh3(input);
            double planes = Reduce(a, 0.7, 0).LargestErrorEstimate, value = Reduce(b, 0.7).LargestErrorEstimate;
            Assert.True(Plain(input, b) < 0.95 * planes, $"{Plain(input, b)} of the vertices, {planes} of the planes");
            Assert.Equal(planes, value);
        }

        [Fact]
        public void TwoFirstReadsAtTheSameTime_AreTheSame()
        {
            DMesh3 input = ThinLeaves(20, 12);
            var one = new DMesh3(input);
            double expected = Reduce(one, 0.2).LargestErrorEstimate;
            Assert.NotEqual(Reduce(new DMesh3(input), 0.2, 0).LargestErrorEstimate, expected);
            for (int k = 0; k < 20; ++k) {
                Reducer r = Reduce(new DMesh3(input), 0.2);
                var read = new double[2];
                using (var start = new System.Threading.Barrier(2)) {
                    var threads = new System.Threading.Thread[2];
                    for (int i = 0; i < 2; ++i) {
                        int at = i;
                        threads[i] = new System.Threading.Thread(() => { start.SignalAndWait(); read[at] = r.LargestErrorEstimate; });
                        threads[i].Start();
                    }
                    foreach (System.Threading.Thread t in threads) t.Join();
                }
                Assert.Equal(new[] { expected, expected }, read);
            }
        }

        [Fact]
        public void NoTriangleLeft_IsNotMeasured()
        {
            DMesh3 m = ThinLeaves(1, 4);
            var r = new RemovesAll(m);
            r.ReduceToTriangleCount(5);
            Assert.Equal(0, m.TriangleCount);
            Assert.True(double.IsNaN(r.LargestErrorEstimate));
        }

        [Fact]
        public void TheNextReduction_StartsAgain()
        {
            DMesh3 m = ThinLeaves(6, 8), c = new DMesh3(m), other = new DMesh3(m);
            Reducer r = Reduce(c, 0.1), unread = Reduce(other, 0.1);
            Assert.True(r.LargestErrorEstimate > 0);
            foreach (Reducer x in new[] { r, unread }) {
                x.ReduceToTriangleCount(x.Mesh.TriangleCount);
                Assert.Equal(0, x.LargestErrorEstimate);
            }
            DMesh3 again = new DMesh3(m);
            Reducer twice = Reduce(again, 0.5);
            DMesh3 middle = new DMesh3(again);
            twice.ReduceToTriangleCount(again.TriangleCount / 4);
            var one = new Reducer(middle) { CheckSelfIntersections = false, KeepShape = false };
            one.ReduceToTriangleCount(middle.TriangleCount / 4);
            Assert.Equal(one.LargestErrorEstimate, twice.LargestErrorEstimate);
            Reducer fast = Reduce(new DMesh3(m), 0.1);
            fast.FastCollapsePass(1e-9);
            Assert.Equal(0, fast.LargestErrorEstimate);
        }

        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void InEveryFrame(string name)
        {
            Similarity s = Similarity.ByName(name);
            DMesh3 m = ThinLeaves(4, 8), reference = new DMesh3(m), moved = Invariance.Transformed(m, s), input = new DMesh3(moved);
            double size = m.GetBounds().DiagonalLength, scale = Math.Sqrt(MeshMeasurements.VolumeArea(input, input.TriangleIndices(), input.GetVertex).y / MeshMeasurements.VolumeArea(m, m.TriangleIndices(), m.GetVertex).y);
            double e0 = Reduce(reference, 0.15).LargestErrorEstimate, e = Reduce(moved, 0.15).LargestErrorEstimate;
            if (s == Similarity.Pow2Small || s == Similarity.Pow2Large)
                Assert.Equal(e0, e / Math.Pow(2, Math.Round(Math.Log(scale, 2))));
            else {
                Assert.True(e >= Plain(input, moved) * (1 - 1e-9), $"{e}");
                Assert.InRange(e / scale, 0.5 * e0, 2 * e0);
            }
        }

        // vertices that belong to no triangle are no surface, and coordinates that are not finite can't be measured
        [Fact]
        public void LooseAndNonFiniteVertices_AreLeftOut()
        {
            DMesh3 m = ThinLeaves(6, 8), c = new DMesh3(m);
            c.AppendVertex(new Vector3d(1000, 0, 0));
            double e = Reduce(c, 0.1).LargestErrorEstimate;
            Assert.True(e > 0 && e < m.GetBounds().DiagonalLength, $"{e}");
            c = new DMesh3(m);
            c.SetVertex(20, new Vector3d(double.NaN, 0, 0));
            Reducer r = Reduce(c, 0.5);
            Assert.Equal(1, r.NonFiniteVertices);
            Assert.True(double.IsNaN(r.LargestErrorEstimate), $"{r.LargestErrorEstimate}");
        }
    }
}
