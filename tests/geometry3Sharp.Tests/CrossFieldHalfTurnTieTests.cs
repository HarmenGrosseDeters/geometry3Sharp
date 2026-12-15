using System;
using System.Collections.Generic;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// gs.CrossField face indices when an edge's field difference minus its transport is an exact half turn (+-pi): the two
    /// faces of the edge must count it with opposite signs, so the ties cancel in the index sum (Poincare-Hopf, sum = chi).
    /// The wrap used to map both +pi and -pi to +pi; on a voxel box with a hole and AlignCreases the 16 tied face edges
    /// made the index sum 1 instead of chi = 0.
    /// </summary>
    public class CrossFieldHalfTurnTieTests
    {
        static int EulerCharacteristic(DMesh3 m) => m.VertexCount - m.EdgeCount + m.TriangleCount;

        static CrossField Run(DMesh3 m)
        {
            var cf = new CrossField(m) { AlignCreases = true };
            Assert.Equal(CrossFieldStatus.Success, cf.Compute());
            return cf;
        }

        // the result checks: a closed manifold input, finite unit directions, a consistent index sum and histogram
        static void CheckResult(CrossField cf)
        {
            DMesh3 m = cf.Mesh;
            Assert.True(m.IsClosed());
            double sum = 0; int count = 0;
            foreach (int v in m.VertexIndices()) {
                Assert.True(cf.HasField(v));
                Vector3d d = cf.VertexDirection(v);
                Assert.True(d.IsFinite);
                Assert.Equal(1, d.Length, 9);
            }
            foreach (int t in m.TriangleIndices()) {
                sum += cf.FaceIndex(t) / 4.0; if (cf.FaceIndex(t) != 0) count++;
            }
            Assert.Equal(count, cf.SingularFaces.Count);
            Assert.Equal(sum, cf.IndexSum, 12);
        }

        [Fact]
        public void BoxWithHole_AlignCreases_IndexSumIsChi()
        {
            DMesh3 m = CrossFieldShapes.BoxWithHole();
            Assert.Equal(0, EulerCharacteristic(m));
            var cf = Run(m);
            CheckResult(cf);
            Assert.Equal((double)EulerCharacteristic(m), cf.IndexSum);
            // the case does exercise the tie rule (16 tied face edges, 8 edges, on this mesh)
            Assert.True(cf.HalfTurnTies > 0 && cf.HalfTurnTies % 2 == 0, "ties " + cf.HalfTurnTies);
        }

        [Fact]
        public void WrapOdd_IsOdd_AndEqualsTheOldWrapAwayFromTies()
        {
            Assert.Equal(Math.PI, CrossField.WrapOdd(Math.PI));
            Assert.Equal(-Math.PI, CrossField.WrapOdd(-Math.PI));
            Assert.Equal(Math.PI, CrossField.WrapOdd(3 * Math.PI));
            Assert.Equal(-Math.PI, CrossField.WrapOdd(-3 * Math.PI));
            var rnd = new Random(7);
            for (int k = 0; k < 2000; ++k) {
                double a = (rnd.NextDouble() - 0.5) * 40;
                double w = CrossField.WrapOdd(a);
                Assert.Equal(BitConverter.DoubleToInt64Bits(-w), BitConverter.DoubleToInt64Bits(CrossField.WrapOdd(-a)));
                Assert.True(w > -Math.PI && w < Math.PI);
                // the old rule (-pi, pi]: the same bits wherever no step lands on -pi
                double o = a;
                while (o > Math.PI) o -= 2 * Math.PI;
                while (o <= -Math.PI) o += 2 * Math.PI;
                Assert.Equal(BitConverter.DoubleToInt64Bits(o), BitConverter.DoubleToInt64Bits(w));
            }
        }

        public static IEnumerable<object[]> Frames() => Similarity.Names();

        [Theory, MemberData(nameof(Frames))]
        public void BoxWithHole_IndexSum_IsInvariantUnderSimilarities(string name)
        {
            Similarity s = Similarity.ByName(name);
            DMesh3 m = CrossFieldShapes.BoxWithHole();
            var cfBase = Run(m);
            var cf = Run(Invariance.Transformed(m, s));
            CheckResult(cf);
            Assert.Equal((double)EulerCharacteristic(m), cf.IndexSum);
            if (s.IsExact) {
                // scaling by a power of two: the same angles and ties bit for bit, so the same face indices
                Assert.Equal(cfBase.HalfTurnTies, cf.HalfTurnTies);
                foreach (int v in m.VertexIndices())
                    Assert.Equal(BitConverter.DoubleToInt64Bits(cfBase.VertexAngle(v)), BitConverter.DoubleToInt64Bits(cf.VertexAngle(v)));
                foreach (int t in m.TriangleIndices()) Assert.Equal(cfBase.FaceIndex(t), cf.FaceIndex(t));
                Assert.Equal(cfBase.SingularFaces, cf.SingularFaces);
            }
        }

        static void AssertSame(CrossField x, CrossField y)
        {
            Assert.Equal(x.Iterations, y.Iterations);
            Assert.Equal(x.HalfTurnTies, y.HalfTurnTies);
            Assert.Equal(BitConverter.DoubleToInt64Bits(x.IndexSum), BitConverter.DoubleToInt64Bits(y.IndexSum));
            foreach (int v in x.Mesh.VertexIndices())
                Assert.Equal(BitConverter.DoubleToInt64Bits(x.VertexAngle(v)), BitConverter.DoubleToInt64Bits(y.VertexAngle(v)));
            foreach (int t in x.Mesh.TriangleIndices()) Assert.Equal(x.FaceIndex(t), y.FaceIndex(t));
            Assert.Equal(x.SingularFaces, y.SingularFaces);
        }

        [Fact]
        public void BoxWithHole_ComputeTwiceOnOneInstance_IsTheSame()
        {
            DMesh3 m = CrossFieldShapes.BoxWithHole();
            var cf = Run(m);
            var first = Run(m);
            Assert.Equal(CrossFieldStatus.Success, cf.Compute());
            AssertSame(first, cf);
            Assert.Equal(0.0, cf.IndexSum);
        }

        [Fact]
        public void BoxWithHole_ParallelEqualsSerial_AndRepeatedRuns()
        {
            DMesh3 m = CrossFieldShapes.BoxWithHole();
            var parallel = Run(m);
            AssertSame(parallel, Run(m));
            foreach (int order in new[] { 0, -1, 7 }) {
                gParallel.SerialOnThisThread = true; gParallel.SerialOrderOnThisThread = order;
                CrossField serial;
                try { serial = Run(m); }
                finally { gParallel.SerialOnThisThread = false; gParallel.SerialOrderOnThisThread = 0; }
                AssertSame(parallel, serial);
            }
        }
    }
}
