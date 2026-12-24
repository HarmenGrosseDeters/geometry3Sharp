using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    // pairs of two meshes that meet in a common corner only are counted, not kept (#3669): everything else must be as if they were kept
    public class ExactCornerContactTests
    {
        // a closed cone with its apex at the origin and n sides, opening towards +y (dir 1) or -y (dir -1)
        static DMesh3 Cone(int n, double dir, Quaterniond? tilt = null)
        {
            var m = new DMesh3();
            Quaterniond r = tilt ?? Quaterniond.Identity;
            int apex = m.AppendVertex(Vector3d.Zero), cap = m.AppendVertex(r * new Vector3d(0, dir, 0));
            var ring = new int[n];
            for (int i = 0; i < n; ++i) {
                double t = 2 * Math.PI * i / n;
                ring[i] = m.AppendVertex(r * new Vector3d(Math.Cos(t), dir, Math.Sin(t)));
            }
            for (int i = 0; i < n; ++i) {
                int a = ring[i], b = ring[(i + 1) % n];
                m.AppendTriangle(apex, dir > 0 ? a : b, dir > 0 ? b : a);
                m.AppendTriangle(cap, dir > 0 ? b : a, dir > 0 ? a : b);
            }
            return m;
        }

        // a fan of open triangles around the origin with corners on a small integer grid: shared planes and edge lines are frequent
        static DMesh3 Fan(Random r, int n)
        {
            var m = new DMesh3();
            int apex = m.AppendVertex(Vector3d.Zero);
            Func<Vector3d> corner = () => new Vector3d(r.Next(-2, 3), r.Next(-2, 3), r.Next(-2, 3));
            for (int i = 0; i < n; ++i)
                m.AppendTriangle(apex, m.AppendVertex(corner()), m.AppendVertex(corner()));
            return m;
        }

        // a tetrahedron on the edge from the origin to (0, 0, 1), on the side of x with the sign of dir
        static DMesh3 Tetrahedron(double dir)
        {
            var m = new DMesh3();
            foreach (Vector3d v in new[] { Vector3d.Zero, new Vector3d(0, 0, 1), new Vector3d(dir, 0, 0), new Vector3d(dir, dir, 0) })
                m.AppendVertex(v);
            foreach (Index3i t in new[] { new Index3i(0, 2, 1), new Index3i(0, 1, 3), new Index3i(1, 2, 3), new Index3i(0, 3, 2) })
                if (dir > 0)
                    m.AppendTriangle(t.a, t.b, t.c);
                else
                    m.AppendTriangle(t.a, t.c, t.b);
            return m;
        }

        static (string output, int intersecting, int self, int candidates, long dropped) Arrange(List<DMesh3> meshes, bool drop, bool linear)
        {
            var arr = new ExactMeshArrangement(meshes.Select(m => new DMesh3(m)).ToList()) { LinearCoplanarPairs = linear, DropCornerContactPairs = drop, TrackCrossMeshTouch = true };
            arr.Compute();
            var lines = arr.Output.Select(t => {
                Vector3d[] p = arr.PointsToVectors(new[] { t.A, t.B, t.C });
                return t.Mesh + " " + t.Source + " " + string.Join(" ", p.Select(v => BitConverter.DoubleToInt64Bits(v.x) + "," + BitConverter.DoubleToInt64Bits(v.y) + "," + BitConverter.DoubleToInt64Bits(v.z)));
            }).OrderBy(x => x, StringComparer.Ordinal);
            // which meshes each triangle is known to meet (the classification skips the others)
            var touches = Enumerable.Range(0, arr.Triangles.Count).Select(t => string.Concat(Enumerable.Range(0, meshes.Count).Select(m => arr.TouchesMesh(t, m) ? "1" : "0")));
            var met = arr.Triangles.Select(t => t.Segments.Count + "/" + string.Join(",", t.Partners.OrderBy(u => u)));
            return (string.Join(";", lines) + " " + string.Join(";", touches) + " " + string.Join(";", met), arr.IntersectingPairs, arr.SelfIntersectingPairs, arr.CandidatePairs, arr.CornerContactPairs);
        }

        static long AssertSame(List<DMesh3> meshes, bool linear)
        {
            var kept = Arrange(meshes, false, linear);
            var dropped = Arrange(meshes, true, linear);
            Assert.Equal(0, kept.dropped);
            Assert.Equal(kept.output, dropped.output);
            Assert.Equal((kept.intersecting, kept.self, kept.candidates), (dropped.intersecting, dropped.self, dropped.candidates));
            return dropped.dropped;
        }

        [Theory]
        [InlineData(true)]
        [InlineData(false)]
        public void SameResultWithAndWithoutTheDroppedPairs(bool linear)
        {
            // apart but for the apex: the side pairs, but for the few with a corner in the other triangle's plane
            Assert.InRange(AssertSame(new List<DMesh3> { Cone(40, 1), Cone(40, -1) }, linear), 40 * 40 * 9 / 10, 40 * 40);
            // cones that cross each other at the shared apex, and three of them
            Quaterniond tilt = Quaterniond.AxisAngleD(new Vector3d(1, 0.3, 0.2).Normalized, 55);
            Assert.True(AssertSame(new List<DMesh3> { Cone(24, 1), Cone(24, 1, tilt) }, linear) > 0);
            Assert.True(AssertSame(new List<DMesh3> { Cone(12, 1), Cone(12, -1), Cone(12, 1, tilt) }, linear) > 0);
            // solids that share an edge: a pair with two common corners meets along it, so it is kept
            Assert.True(AssertSame(new List<DMesh3> { Tetrahedron(1), Tetrahedron(-1) }, linear) > 0);
            long dropped = 0;
            for (int seed = 0; seed < 300; ++seed) {
                var r = new Random(seed);
                List<DMesh3> fans = new List<DMesh3> { Fan(r, 5), Fan(r, 5) };
                long count = AssertSame(fans, linear);
                // either plane can separate the pair, whichever mesh comes first
                Assert.Equal(count, AssertSame(new List<DMesh3> { fans[1], fans[0] }, linear));
                dropped += count;
            }
            Assert.True(dropped > 500, dropped.ToString());
        }

        [Theory]
        [InlineData(true)]
        [InlineData(false)]
        public void ASecondComputeCountsThePairsOnce(bool linear)
        {
            var arr = new ExactMeshArrangement(new List<DMesh3> { Cone(40, 1), Cone(40, -1) }) { LinearCoplanarPairs = linear };
            arr.Compute();
            var first = (arr.IntersectingPairs, arr.CandidatePairs, arr.CornerContactPairs, arr.Output.Count);
            arr.Compute();
            Assert.Equal(first, (arr.IntersectingPairs, arr.CandidatePairs, arr.CornerContactPairs, arr.Output.Count));
        }

        [Theory]
        [InlineData(true)]
        [InlineData(false)]
        public void WithCoversEveryPairIsKept(bool linear)
        {
            // the choice whether covers pay counts the crossings from the list of pairs, so it must see the pairs at the common corner too
            Func<bool, ExactMeshArrangement> arrange = drop => {
                var cover = Cone(8, 1);
                foreach (int v in cover.VertexIndices())
                    cover.SetVertex(v, 0.25 * cover.GetVertex(v) + new Vector3d(0, 0.5, 0));
                var arr = new ExactMeshArrangement(new List<DMesh3> { Cone(40, 1), Cone(40, -1) }) { LinearCoplanarPairs = linear, DropCornerContactPairs = drop, CoverMesh = cover };
                arr.Compute();
                return arr;
            };
            ExactMeshArrangement kept = arrange(false), arr = arrange(true);
            Assert.Equal(0, arr.CornerContactPairs);
            Assert.True(kept.CoverCrossings > 10, kept.CoverCrossings.ToString());
            Assert.Equal((kept.CoverCrossings, kept.CoversDoNotPay, kept.CandidatePairs), (arr.CoverCrossings, arr.CoversDoNotPay, arr.CandidatePairs));
        }

        [Fact]
        public void SerialEqualsParallel()
        {
            var meshes = new List<DMesh3> { Cone(300, 1), Cone(300, -1) };
            var parallel = Arrange(meshes, true, false);
            gParallel.SerialOnThisThread = true;
            try {
                Assert.Equal(parallel, Arrange(meshes, true, false));
            } finally {
                gParallel.SerialOnThisThread = false;
            }
        }

        [Fact]
        public void ConesTouchingTipToTip_UnionIsBothCones_WithoutAListOfAllPairs()
        {
            const int n = 3000;
            DMesh3 a = Cone(n, 1), b = Cone(n, -1);
            // (without the rounding, whose own pair tests make short-lived objects per pair)
            var op = new ExactMeshBoolean(a, b, ExactMeshBoolean.Operations.Union) { SafeRounding = false };
            long before = GC.GetAllocatedBytesForCurrentThread();
            Assert.True(op.Compute());
            long bytes = GC.GetAllocatedBytesForCurrentThread() - before;
            Assert.True(op.Result.IsClosed());
            double volume = MeshMeasurements.VolumeArea(op.Result, op.Result.TriangleIndices(), op.Result.GetVertex).x;
            double cone = 0.5 * n * Math.Sin(2 * Math.PI / n) / 3;
            Assert.Equal(2 * cone, volume, 9);
            Assert.True(op.IntersectingPairs >= n * n);
            // the list of the n * n pairs alone took more (72 MB, twice that while it grew)
            Assert.True(bytes < 150L << 20, bytes.ToString());
            var rounded = new ExactMeshBoolean(Cone(500, 1), Cone(500, -1), ExactMeshBoolean.Operations.Union);
            Assert.True(rounded.Compute());
            Assert.True(rounded.Rounding.IsClean);
        }

        [Fact]
        public void ConesTouchingTipToTip_AreTheSameInEveryFrame()
        {
            var meshes = new List<DMesh3> { Cone(60, 1), Cone(60, -1) };
            foreach (Similarity s in Similarity.All()) {
                var moved = meshes.Select(m => {
                    var c = new DMesh3(m);
                    foreach (int v in c.VertexIndices())
                        c.SetVertex(v, s.Apply(c.GetVertex(v)));
                    return c;
                }).ToList();
                Assert.InRange(AssertSame(moved, true), 60 * 60 * 9 / 10, 60 * 60);
            }
        }
    }
}
