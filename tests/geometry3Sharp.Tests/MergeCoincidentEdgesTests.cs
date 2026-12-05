using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// MergeCoincidentEdges: deterministic ranking by endpoint distance then dihedral angle, MergeDistance == 0
    /// exact welding, extreme scales, OnlyUniquePairs, non-finite/null inputs, reuse, invariance and determinism.
    /// </summary>
    public class MergeCoincidentEdgesTests
    {
        // three separate triangles meeting along the segment (0,0,0)-(1,0,0):
        //   left:  in z=0 plane extending to y=-1, normal -z
        //   right: in z=0 plane extending to y=+1, normal -z (coplanar continuation of left)
        //   fin:   in y=0 plane extending to z=+1, normal +y (90 deg bend against left, compatible orientation with left)
        // insertionOrder permutes which triangle gets the lowest edge IDs.
        static DMesh3 TJunction(int[] insertionOrder, out int tidLeft, out int tidRight, out int tidFin)
        {
            var m = new DMesh3();
            tidLeft = tidRight = tidFin = -1;
            foreach (int which in insertionOrder) {
                if (which == 0) {
                    // left: boundary edge runs (0,0,0) -> (1,0,0), normal -z
                    int a = m.AppendVertex(new Vector3d(0, 0, 0));
                    int b = m.AppendVertex(new Vector3d(1, 0, 0));
                    int c = m.AppendVertex(new Vector3d(0.5, -1, 0));
                    tidLeft = m.AppendTriangle(a, b, c);
                } else if (which == 1) {
                    // right: boundary edge runs (1,0,0) -> (0,0,0), normal -z
                    int a = m.AppendVertex(new Vector3d(1, 0, 0));
                    int b = m.AppendVertex(new Vector3d(0, 0, 0));
                    int c = m.AppendVertex(new Vector3d(0.5, 1, 0));
                    tidRight = m.AppendTriangle(a, b, c);
                } else {
                    // fin: boundary edge runs (1,0,0) -> (0,0,0), normal +y (90 deg against left)
                    int a = m.AppendVertex(new Vector3d(1, 0, 0));
                    int b = m.AppendVertex(new Vector3d(0, 0, 0));
                    int c = m.AppendVertex(new Vector3d(0.5, 0, 1));
                    tidFin = m.AppendTriangle(a, b, c);
                }
            }
            return m;
        }

        static bool ShareEdge(DMesh3 m, int t1, int t2)
        {
            Index3i n1 = m.GetTriNeighbourTris(t1);
            return n1.a == t2 || n1.b == t2 || n1.c == t2;
        }

        [Theory]
        [InlineData(0, 1, 2)]
        [InlineData(0, 2, 1)]
        [InlineData(2, 0, 1)]
        [InlineData(2, 1, 0)]
        [InlineData(1, 2, 0)]
        [InlineData(1, 0, 2)]
        public void CoincidentTJunction_AlwaysWeldsCoplanarContinuationRegardlessOfIdOrder(int a, int b, int c)
        {
            // All three triangles meet at distance 0; dihedral angle must decide in favor of (left, right) (0 deg)
            // over (left, fin) (90 deg), regardless of which triangle has the smallest edge IDs.
            DMesh3 m = TJunction(new[] { a, b, c }, out int tidLeft, out int tidRight, out int tidFin);
            var merge = new MergeCoincidentEdges(m) { MergeDistance = 1e-4 };
            Assert.True(merge.Apply());
            Assert.True(m.CheckValidity(false, FailMode.ReturnOnly));
            Assert.True(ShareEdge(m, tidLeft, tidRight), "expected coplanar left-right to weld");
            Assert.False(ShareEdge(m, tidLeft, tidFin), "fin must not steal the weld from coplanar continuation");
            Assert.False(ShareEdge(m, tidRight, tidFin));
        }

        [Theory]
        [InlineData(true)]
        [InlineData(false)]
        public void ThinWallAmbiguousCrack_AlwaysWeldsCloserPair(bool farFirst)
        {
            // Two triangles on top face (z=0, z=0.001, gap 0.001) and a third opposite-facing triangle on bottom
            // face (z=-0.004, gap 0.004 to z=0). All are within MergeDistance = 0.01. Must weld the closer pair.
            var m = new DMesh3();
            int AddTri(double z, double yApex, bool flip) {
                int v0 = m.AppendVertex(new Vector3d(0, 0, z));
                int v1 = m.AppendVertex(new Vector3d(1, 0, z));
                int v2 = m.AppendVertex(new Vector3d(0.5, yApex, z));
                return flip ? m.AppendTriangle(v1, v0, v2) : m.AppendTriangle(v0, v1, v2);
            }
            int tidFar, tidA, tidB;
            if (farFirst) {
                tidFar = AddTri(-0.004, -1.5, true); // compatible orientation with tidA, 180 deg fold, farther
                tidA = AddTri(0.0, -1, false);
                tidB = AddTri(0.001, 1, true);      // compatible orientation with tidA, 0 deg, closer
            } else {
                tidA = AddTri(0.0, -1, false);
                tidB = AddTri(0.001, 1, true);
                tidFar = AddTri(-0.004, -1.5, true);
            }

            var merge = new MergeCoincidentEdges(m) { MergeDistance = 0.01 };
            Assert.True(merge.Apply());
            Assert.True(m.CheckValidity(false, FailMode.ReturnOnly));
            Assert.True(ShareEdge(m, tidA, tidB), "expected closer pair (gap 0.001) to weld");
            Assert.False(ShareEdge(m, tidA, tidFar), "farther fold (gap 0.004) must not weld");
        }

        [Fact]
        public void DistantDegreeOneEdge_DoesNotStealCloserPair()
        {
            // e0 at z=0, e1 at z=0.1*r (distance 0.1*r), e2 at z=0.9*r (only sees e0, degree 1),
            // e3 at z=-0.8*r (only sees e0 and e1). Pair ranking must weld (e0, e1) first so e2 cannot steal e0.
            const double r = 0.01;
            var m = new DMesh3();
            int Add(double z, double y, bool flip) {
                int v0 = m.AppendVertex(new Vector3d(0, 0, z));
                int v1 = m.AppendVertex(new Vector3d(1, 0, z));
                int v2 = m.AppendVertex(new Vector3d(0.5, y, z));
                return flip ? m.AppendTriangle(v1, v0, v2) : m.AppendTriangle(v0, v1, v2);
            }
            // put e2 FIRST so it gets the lowest edge ID
            int t2 = Add(0.9 * r, 1, true);
            int t3 = Add(-0.8 * r, 1, true);
            int t0 = Add(0.0, -1, false);
            int t1 = Add(0.1 * r, 1, true);

            var merge = new MergeCoincidentEdges(m) { MergeDistance = r };
            Assert.True(merge.Apply());
            Assert.True(m.CheckValidity(false, FailMode.ReturnOnly));
            Assert.True(ShareEdge(m, t0, t1), "closest pair (0.1*r) must weld before distant degree-1 candidate (0.9*r)");
            Assert.False(ShareEdge(m, t0, t2));
            Assert.False(ShareEdge(m, t0, t3));
        }

        [Fact]
        public void OnlyUniquePairs_MergesUniquePairAndSkipsThreeWayAmbiguous()
        {
            DMesh3 m = TJunction(new[] { 0, 1, 2 }, out int tidLeft, out int tidRight, out int tidFin);
            // Add a separate unambiguous pair of triangles at x in [5, 6]
            int a0 = m.AppendVertex(new Vector3d(5, 0, 0));
            int a1 = m.AppendVertex(new Vector3d(6, 0, 0));
            int a2 = m.AppendVertex(new Vector3d(5.5, -1, 0));
            int tU0 = m.AppendTriangle(a0, a1, a2);
            int b0 = m.AppendVertex(new Vector3d(6, 0, 0));
            int b1 = m.AppendVertex(new Vector3d(5, 0, 0));
            int b2 = m.AppendVertex(new Vector3d(5.5, 1, 0));
            int tU1 = m.AppendTriangle(b0, b1, b2);

            var merge = new MergeCoincidentEdges(m) { MergeDistance = 1e-4, OnlyUniquePairs = true };
            Assert.True(merge.Apply());
            Assert.True(m.CheckValidity(false, FailMode.ReturnOnly));
            Assert.True(ShareEdge(m, tU0, tU1), "unambiguous pair must weld with OnlyUniquePairs = true");
            Assert.False(ShareEdge(m, tidLeft, tidRight), "3-way ambiguous edge must be skipped");
            Assert.False(ShareEdge(m, tidLeft, tidFin));
            Assert.False(ShareEdge(m, tidRight, tidFin));
        }

        [Fact]
        public void MergeDistanceZero_WeldsExactCoincidentEdgesOnly()
        {
            // Box split into disconnected triangles (exact coincident vertices): MergeDistance = 0 must close it
            DMesh3 exact = MeshTestUtil.CubeWithShortCrack(0.01, 0.0);
            Assert.False(exact.IsClosed());
            var m0 = new MergeCoincidentEdges(exact) { MergeDistance = 0.0 };
            Assert.True(m0.Apply());
            Assert.Equal(0.0, m0.EffectiveMergeDistance);
            Assert.True(exact.IsClosed());
            Assert.True(exact.CheckValidity(false, FailMode.ReturnOnly));

            // A real non-zero gap (1e-12) must NOT be closed when MergeDistance == 0
            DMesh3 gapped = MeshTestUtil.CubeWithShortCrack(0.01, 1e-12);
            Assert.False(gapped.IsClosed());
            Assert.True(new MergeCoincidentEdges(gapped) { MergeDistance = 0.0 }.Apply());
            Assert.False(gapped.IsClosed());
        }

        [Fact]
        public void FarOutlier_DoesNotDestroyCrackDistancePrecision()
        {
            // Regression test: shifting by bounds.Min for grid bucketing must NOT affect raw endpoint distance checks.
            // 1) 1e-12 gap with a far outlier at (-1e6, 0, 0): MergeDistance == 0 must NOT merge the gapped crack.
            DMesh3 gapped = MeshTestUtil.CubeWithShortCrack(0.01, 1e-12);
            int o0 = gapped.AppendVertex(new Vector3d(-1e6, 0, 0));
            int o1 = gapped.AppendVertex(new Vector3d(-1e6 + 1, 0, 0));
            int o2 = gapped.AppendVertex(new Vector3d(-1e6, 1, 0));
            gapped.AppendTriangle(o0, o1, o2);
            int bdryBefore = gapped.BoundaryEdgeIndices().Count();
            Assert.True(new MergeCoincidentEdges(gapped) { MergeDistance = 0.0 }.Apply());
            Assert.Equal(bdryBefore, gapped.BoundaryEdgeIndices().Count());

            // 2) 1e-8 gap with a far outlier at (-1e8, 0, 0): MergeDistance = 1.2e-8 MUST still close the cube crack
            // (leaving only the 3 boundary edges of the isolated outlier triangle).
            DMesh3 close = MeshTestUtil.CubeWithShortCrack(0.01, 1e-8);
            int p0 = close.AppendVertex(new Vector3d(-1e8, 0, 0));
            int p1 = close.AppendVertex(new Vector3d(-1e8 + 1, 0, 0));
            int p2 = close.AppendVertex(new Vector3d(-1e8, 1, 0));
            close.AppendTriangle(p0, p1, p2);
            Assert.True(new MergeCoincidentEdges(close) { MergeDistance = 1.2e-8 }.Apply());
            Assert.True(close.CheckValidity(false, FailMode.ReturnOnly));
            Assert.Equal(3, close.BoundaryEdgeIndices().Count());
        }

        [Theory]
        [InlineData(-200)]
        [InlineData(-100)]
        [InlineData(100)]
        [InlineData(200)]
        public void ExtremePowerOfTwoScales_MatchOriginalBitForBit(int exponent)
        {
            double scale = Math.Pow(2.0, exponent);
            double invScale = Math.Pow(2.0, -exponent);
            DMesh3 m0 = MeshTestUtil.CubeWithShortCrack(0.01, 1e-4);
            DMesh3 m1 = new DMesh3(m0);
            foreach (int v in m1.VertexIndices())
                m1.SetVertex(v, m1.GetVertex(v) * scale);

            var f0 = new MergeCoincidentEdges(m0) { MergeDistance = 1e-3 };
            var f1 = new MergeCoincidentEdges(m1) { MergeDistance = 1e-3 * scale };
            Assert.True(f0.Apply());
            Assert.True(f1.Apply());
            Assert.True(m0.IsClosed());
            Assert.True(m1.IsClosed());
            Assert.True(m1.CheckValidity(false, FailMode.ReturnOnly));
            foreach (int v in m1.VertexIndices())
                m1.SetVertex(v, m1.GetVertex(v) * invScale);
            Assert.Equal("", Invariance.Difference(m0, m1));
        }

        [Fact]
        public void NullInvalidAndNonFiniteInputs_HandledCleanlyWithoutThrowing()
        {
            var mNull = new MergeCoincidentEdges(null);
            Assert.False(mNull.Apply());
            Assert.True(double.IsNaN(mNull.EffectiveMergeDistance));

            DMesh3 m = MeshTestUtil.CubeWithShortCrack(0.01, 1e-4);
            int edgesBefore = m.EdgeCount;
            foreach (double bad in new[] { -1e-6, double.PositiveInfinity, double.NegativeInfinity }) {
                var merge = new MergeCoincidentEdges(m) { MergeDistance = bad };
                Assert.False(merge.Apply());
                Assert.True(double.IsNaN(merge.EffectiveMergeDistance));
                Assert.Equal(edgesBefore, m.EdgeCount);
            }

            // A valid crack plus an unrelated triangle with a NaN / Infinity vertex: valid crack still closes
            foreach (double bad in new[] { double.NaN, double.PositiveInfinity, double.NegativeInfinity }) {
                DMesh3 mb = MeshTestUtil.CubeWithShortCrack(0.01, 1e-4);
                int badV = mb.AppendVertex(new Vector3d(bad, 0, 0));
                int v1 = mb.AppendVertex(new Vector3d(5, 0, 0));
                int v2 = mb.AppendVertex(new Vector3d(5, 1, 0));
                mb.AppendTriangle(badV, v1, v2);
                int nonFiniteBefore = mb.VertexIndices().Count(v => !mb.GetVertex(v).IsFinite);

                var merge = new MergeCoincidentEdges(mb) { MergeDistance = 1e-3 };
                Assert.True(merge.Apply());
                int nonFiniteAfter = mb.VertexIndices().Count(v => !mb.GetVertex(v).IsFinite);
                Assert.Equal(nonFiniteBefore, nonFiniteAfter);
                // Only the 3 boundary edges of the NaN triangle remain open; the cube crack closed
                Assert.Equal(3, mb.BoundaryEdgeIndices().Count());
            }
        }

        [Fact]
        public void HugeMergeDistance_DoesNotOverflowGridOrThrow()
        {
            DMesh3 m = MeshTestUtil.CubeWithShortCrack(0.01, 1e-4);
            var merge = new MergeCoincidentEdges(m) { MergeDistance = 1e300 };
            Assert.True(merge.Apply());
            Assert.True(m.CheckValidity(false, FailMode.ReturnOnly));
            Assert.True(Invariance.AllFinite(m));
        }

        [Fact]
        public void Reuse_NothingLeaksBetweenRuns()
        {
            DMesh3 m1 = MeshTestUtil.CubeWithShortCrack(0.01, 1e-4);
            DMesh3 m2 = MeshTestUtil.CubeWithShortCrack(0.01, 1e-4);
            MeshTransforms.Scale(m2, 100.0);

            // reference fresh runs
            DMesh3 ref1 = new DMesh3(m1);
            var fRef1 = new MergeCoincidentEdges(ref1) { MergeDistance = 1e-3 };
            Assert.True(fRef1.Apply());
            DMesh3 ref2 = new DMesh3(m2);
            var fRef2 = new MergeCoincidentEdges(ref2) { MergeDistance = 1e-3 * 100.0 };
            Assert.True(fRef2.Apply());

            // fail (-1) -> succeed (m1) -> succeed (m2) on the same instance
            var reused = new MergeCoincidentEdges(m1) { MergeDistance = -1 };
            Assert.False(reused.Apply());

            reused.MergeDistance = 1e-3;
            Assert.True(reused.Apply());
            Assert.Equal("", Invariance.Difference(ref1, m1));

            reused.Mesh = m2;
            reused.MergeDistance = 1e-3 * 100.0;
            Assert.True(reused.Apply());
            Assert.Equal(fRef2.EffectiveMergeDistance, reused.EffectiveMergeDistance);
            Assert.Equal("", Invariance.Difference(ref2, m2));
        }

        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void Invariance_SameResultUnderAllSimilarities(string frame)
        {
            Similarity s = Similarity.ByName(frame);
            DMesh3 m0 = TJunction(new[] { 2, 0, 1 }, out int l0, out int r0, out int f0);
            DMesh3 m1 = Invariance.Transformed(m0, s);

            Assert.True(new MergeCoincidentEdges(m0) { MergeDistance = 1e-4 }.Apply());
            Assert.True(new MergeCoincidentEdges(m1) { MergeDistance = s.ApplyLength(1e-4) }.Apply());
            Assert.True(m1.CheckValidity(false, FailMode.ReturnOnly));
            Assert.True(ShareEdge(m1, l0, r0));
            Assert.False(ShareEdge(m1, l0, f0));
            if (s.IsExact)
                Assert.Equal("", Invariance.GeometricDifference(m0, Invariance.MappedBack(m1, s)));
        }

        [Fact]
        public void Deterministic_RepeatedRunsBitIdentical()
        {
            DMesh3 Run() {
                DMesh3 m = MeshTestUtil.CubeWithShortCrack(0.01, 1e-4);
                Assert.True(new MergeCoincidentEdges(m) { MergeDistance = 1e-3 }.Apply());
                return m;
            }
            DMesh3 a = Run();
            for (int k = 0; k < 3; ++k)
                Assert.Equal("", Invariance.Difference(a, Run()));
        }
    }
}
