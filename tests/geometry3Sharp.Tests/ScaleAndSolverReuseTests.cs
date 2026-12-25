using System;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary> MeshTransforms.Scale with zero, tiny and huge factors, CG solvers used again with another size, Colorf comparisons (#3930 R4 package 5) </summary>
    public class ScaleAndSolverReuseTests
    {
        // (with vertices of its own per face: their normals are set, those of the shared corners are zero)
        static DMesh3 Box(double half) =>
            new TrivialBox3Generator { Box = new Box3d(Vector3d.Zero, half * Vector3d.One), NoSharedVertices = true }.Generate().MakeDMesh();

        static double SignedVolume(DMesh3 m)
        {
            double sum = 0;
            foreach (int tid in m.TriangleIndices()) {
                Vector3d a = Vector3d.Zero, b = Vector3d.Zero, c = Vector3d.Zero;
                m.GetTriVertices(tid, ref a, ref b, ref c);
                sum += a.Dot(b.Cross(c));
            }
            return sum / 6;
        }

        // one triangle with its own normal on the vertices
        static DMesh3 Triangle(Vector3d a, Vector3d b, Vector3d c)
        {
            var m = new DMesh3(MeshComponents.VertexNormals);
            Vector3f n = (Vector3f)(b - a).Cross(c - a).Normalized;
            m.AppendTriangle(m.AppendVertex(new NewVertexInfo(a, n)), m.AppendVertex(new NewVertexInfo(b, n)), m.AppendVertex(new NewVertexInfo(c, n)));
            return m;
        }

        static void AssertNormals(DMesh3 m, Vector3f expected, string what)
        {
            foreach (int vid in m.VertexIndices())
                Assert.True(m.GetVertexNormal(vid).Distance(expected) < 1e-5f, what + ": " + m.GetVertexNormal(vid) + " instead of " + expected);
        }

        [Theory]
        // flattened along z: the normal of what is left; a mirrored flattening turns the triangle and its normals together
        [InlineData(1, 1, 0)]
        [InlineData(-1, 1, 0)]
        [InlineData(1, -3, 0)]
        [InlineData(-2, -1, 0)]
        public void Scale_ThatFlattens_GivesTheNormalOfTheFlattenedSurface(double x, double y, double z)
        {
            DMesh3 m = Triangle(new Vector3d(0, 0, 0), new Vector3d(1, 0, 0), new Vector3d(0, 1, 1));
            MeshTransforms.Scale(m, new Vector3d(x, y, z), Vector3d.Zero, true);
            Vector3d a = Vector3d.Zero, b = Vector3d.Zero, c = Vector3d.Zero;
            m.GetTriVertices(0, ref a, ref b, ref c);
            Vector3f geometric = (Vector3f)(b - a).Cross(c - a).Normalized;
            AssertNormals(m, geometric, "flattened");
        }

        [Theory]
        [InlineData(1e200)]
        [InlineData(1e-200)]
        public void Scale_ThatFlattensWithVeryLargeOrSmallFactors_GivesTheNormal(double f)
        {
            DMesh3 m = Triangle(new Vector3d(0, 0, 0), new Vector3d(1, 0, 0), new Vector3d(0, 1, 1));
            MeshTransforms.Scale(m, new Vector3d(f, f, 0), Vector3d.Zero, true);
            AssertNormals(m, Vector3f.AxisZ, "flattened");
        }

        [Fact]
        public void Scale_ToAPoint_KeepsTheNormals()
        {
            DMesh3 m = Box(1), before = new DMesh3(m);
            Assert.True(before.GetVertexNormal(0).LengthSquared > 0.9f);
            MeshTransforms.Scale(m, Vector3d.Zero, Vector3d.Zero, true);
            foreach (int vid in m.VertexIndices())
                Assert.Equal(before.GetVertexNormal(vid), m.GetVertexNormal(vid));
        }

        [Theory]
        [InlineData(1e16, 0.5e-16)]
        [InlineData(1e-160, 0.5e160)]
        public void Scale_UniformAndVeryLargeOrSmall_KeepsTheNormals(double s, double half)
        {
            DMesh3 m = Box(half), before = new DMesh3(m);
            MeshTransforms.Scale(m, new Vector3d(s, s, s), Vector3d.Zero, true);
            foreach (int vid in m.VertexIndices())
                Assert.True(m.GetVertexNormal(vid).Distance(before.GetVertexNormal(vid)) < 1e-5f, m.GetVertexNormal(vid).ToString());
        }

        [Fact]
        public void Scale_MirroredWithAProductThatUnderflows_StaysOutward()
        {
            DMesh3 m = Box(0.5e120);
            MeshTransforms.Scale(m, new Vector3d(-1e-120, 1e-120, 1e-120), Vector3d.Zero, true);
            Assert.Equal(1.0, SignedVolume(m), 6);
            foreach (int vid in m.VertexIndices())
                Assert.True(m.GetVertexNormal(vid).Dot((Vector3f)m.GetVertex(vid)) > 0);
        }

        [Fact]
        public void Scale_WithOrdinaryFactors_GivesTheNormalsBitForBitAsBefore()
        {
            DMesh3 m = new Sphere3Generator_NormalizedCube { EdgeVertices = 6 }.Generate().MakeDMesh(), before = new DMesh3(m);
            var scale = new Vector3d(0.3, -7.1, 2.5);
            MeshTransforms.Scale(m, scale, Vector3d.Zero, true);
            foreach (int vid in m.VertexIndices()) {
                Vector3f n = before.GetVertexNormal(vid);
                Assert.Equal((Vector3f)new Vector3d(n.x / scale.x, n.y / scale.y, n.z / scale.z).Normalized, m.GetVertexNormal(vid));
            }
        }

        static void Twice(double[] x, double[] y)
        {
            for (int i = 0; i < x.Length; ++i)
                y[i] = 2 * x[i];
        }
        static void Half(double[] x, double[] y)
        {
            for (int i = 0; i < x.Length; ++i)
                y[i] = 0.5 * x[i];
        }

        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void Solver_UsedAgainWithAnotherSize_WithoutGuess_GivesAllValues(bool preconditioned)
        {
            var cg = new SparseSymmetricCG { MultiplyF = Twice, PreconditionMultiplyF = Half, UseXAsInitialGuess = false };
            foreach (int n in new[] { 2, 3, 1 }) {
                cg.B = new double[n];
                for (int i = 0; i < n; ++i)
                    cg.B[i] = 2 * (i + 1);
                Assert.True(preconditioned ? cg.SolvePreconditioned() : cg.Solve());
                Assert.Equal(n, cg.X.Length);
                for (int i = 0; i < n; ++i)
                    Assert.Equal(i + 1, cg.X[i], 8);
                // the same size again keeps the array
                double[] x = cg.X;
                Assert.True(preconditioned ? cg.SolvePreconditioned() : cg.Solve());
                Assert.Same(x, cg.X);
            }
        }

        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void Solver_GuessOfAnotherSize_Throws(bool preconditioned)
        {
            foreach (int length in new[] { 1, 3 }) {
                var cg = new SparseSymmetricCG { MultiplyF = Twice, PreconditionMultiplyF = Half, B = new double[] { 2, 4 }, X = new double[length] };
                Assert.Throws<ArgumentException>(() => preconditioned ? cg.SolvePreconditioned() : cg.Solve());
            }
        }

        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void MultipleRhsSolver_ReplacesOrRefusesAGuessOfAnotherShape(bool preconditioned)
        {
            Action<double[][], double[][]> twice = (x, y) => { for (int j = 0; j < x.Length; ++j) Twice(x[j], y[j]); };
            Action<double[][], double[][]> half = (x, y) => { for (int j = 0; j < x.Length; ++j) Half(x[j], y[j]); };
            var b = new[] { new double[] { 2, 4, 6 }, new double[] { 8, 10, 12 } };
            // too few rows, too many, a short row, a long row
            var shapes = new[] {
                new[] { new double[3] }, new[] { new double[3], new double[3], new double[3] },
                new[] { new double[3], new double[2] }, new[] { new double[4], new double[3] } };
            foreach (double[][] shape in shapes) {
                var guess = new SparseSymmetricCGMultipleRHS { MultiplyF = twice, PreconditionMultiplyF = half, B = b, X = shape };
                Assert.Throws<ArgumentException>(() => preconditioned ? guess.SolvePreconditioned() : guess.Solve());
                var cg = new SparseSymmetricCGMultipleRHS { MultiplyF = twice, PreconditionMultiplyF = half, B = b, X = shape, UseXAsInitialGuess = false };
                Assert.True(preconditioned ? cg.SolvePreconditioned() : cg.Solve());
                Assert.Equal(2, cg.X.Length);
                for (int j = 0; j < 2; ++j) {
                    Assert.Equal(3, cg.X[j].Length);
                    for (int i = 0; i < 3; ++i)
                        Assert.Equal(b[j][i] / 2, cg.X[j][i], 8);
                }
            }
        }

        [Fact]
        public void Colorf_EqualsAndCompareTo_FollowTheRulesForObjectsAndNaN()
        {
            Assert.False(Colorf.Red.Equals((object)"Red"));
            Assert.False(Colorf.Red.Equals((object)null));
            Assert.False(Colorf.Red.Equals((object)42));
            Assert.True(Colorf.Red.Equals((object)Colorf.Red));

            Colorf zero = new Colorf(0f, 0f, 0f, 1f);
            foreach (Colorf nan in new[] { new Colorf(float.NaN, 0, 0, 1), new Colorf(0, float.NaN, 0, 1), new Colorf(0, 0, float.NaN, 1), new Colorf(0, 0, 0, float.NaN) }) {
                Assert.Equal(0, nan.CompareTo(nan));
                Assert.Equal(-1, nan.CompareTo(zero));
                Assert.Equal(1, zero.CompareTo(nan));
            }
            Assert.Equal(-1, zero.CompareTo(new Colorf(0f, 0f, 1f, 0f)));
            Assert.Equal(1, new Colorf(2f, 0f, 0f, 0f).CompareTo(new Colorf(1f, 9f, 9f, 9f)));
        }
    }
}
