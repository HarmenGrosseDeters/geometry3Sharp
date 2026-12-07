using System;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Regression, invariance, determinism, and mutant-killing tests for R50 (MeshIterativeSmooth Alpha NaN and isolated vertex).
    /// </summary>
    public class MeshIterativeSmoothRobustnessTests
    {
        static DMesh3 Grid(int n) =>
            new GriddedRectGenerator { Width = n - 1, Height = n - 1, EdgeVertices = n }.Generate().MakeDMesh();

        [Fact]
        public void AlphaNaN_ReturnsFalseAndLeavesMeshUnchanged()
        {
            DMesh3 mesh = Grid(4);
            Vector3d[] before = mesh.VertexIndices().Select(v => mesh.GetVertex(v)).ToArray();

            var smooth = new MeshIterativeSmooth(mesh, mesh.VertexIndices().ToArray()) { Alpha = double.NaN };
            Assert.False(smooth.Smooth());

            Vector3d[] after = mesh.VertexIndices().Select(v => mesh.GetVertex(v)).ToArray();
            Assert.Equal(before, after);
            Assert.True(mesh.CheckValidity(false, FailMode.ReturnOnly));

            // ±Inf keeps upstream clamping to [0, 1] and returns true (kills replacing IsNaN with !IsFinite).
            DMesh3 mPos = Grid(4);
            int interior = mPos.VertexIndices().First(v => !mPos.IsBoundaryVertex(v));
            mPos.SetVertex(interior, mPos.GetVertex(interior) + new Vector3d(0, 0, 2));
            Assert.True(new MeshIterativeSmooth(mPos, new[] { interior }) { Alpha = double.PositiveInfinity, Rounds = 1 }.Smooth());
            Assert.True(mPos.GetVertex(interior).IsFinite && mPos.GetVertex(interior).z < 1.0);

            DMesh3 mNeg = Grid(4);
            Vector3d[] beforeNeg = mNeg.VertexIndices().Select(v => mNeg.GetVertex(v)).ToArray();
            Assert.True(new MeshIterativeSmooth(mNeg, mNeg.VertexIndices().ToArray()) { Alpha = double.NegativeInfinity, Rounds = 2 }.Smooth());
            Assert.Equal(beforeNeg, mNeg.VertexIndices().Select(v => mNeg.GetVertex(v)).ToArray());
        }

        [Fact]
        public void IsolatedVertex_StaysUnchangedInSmoothAndUniformSmooth()
        {
            DMesh3 mesh = Grid(3);
            Vector3d isoPos = new Vector3d(5, 5, 5);
            int vIso = mesh.AppendVertex(isoPos);

            // Direct MeshUtil.UniformSmooth check
            Assert.Equal(isoPos, MeshUtil.UniformSmooth(mesh, vIso, 0.5));

            // Through MeshIterativeSmooth.Smooth()
            var smooth = new MeshIterativeSmooth(mesh, new[] { vIso }) { Alpha = 0.25, Rounds = 10 };
            Assert.True(smooth.Smooth());
            Assert.Equal(isoPos, mesh.GetVertex(vIso));

            // Connected interior vertex still moves as expected
            DMesh3 g = Grid(4);
            int interior = g.VertexIndices().First(v => !g.IsBoundaryVertex(v));
            Vector3d p0 = g.GetVertex(interior);
            g.SetVertex(interior, p0 + new Vector3d(0, 0, 2));
            var s2 = new MeshIterativeSmooth(g, new[] { interior }) { Alpha = 0.5, Rounds = 1 };
            Assert.True(s2.Smooth());
            Assert.True(g.GetVertex(interior).z < 1.5);
            Assert.True(g.CheckValidity(false, FailMode.ReturnOnly));
        }

        [Fact]
        public void ParallelDeterminism_RepeatedRunsProduceBitIdenticalVertices()
        {
            DMesh3 baseMesh = Grid(6);
            foreach (int v in baseMesh.VertexIndices()) {
                if (!baseMesh.IsBoundaryVertex(v)) {
                    Vector3d p = baseMesh.GetVertex(v);
                    baseMesh.SetVertex(v, new Vector3d(p.x, p.y, 0.5 * ((v % 3) - 1)));
                }
            }
            int iso = baseMesh.AppendVertex(new Vector3d(9, -3, 2));
            int[] verts = baseMesh.VertexIndices().Where(v => v == iso || !baseMesh.IsBoundaryVertex(v)).ToArray();

            DMesh3 a = new DMesh3(baseMesh);
            DMesh3 b = new DMesh3(baseMesh);
            Assert.True(new MeshIterativeSmooth(a, verts) { Alpha = 0.3, Rounds = 5 }.Smooth());
            Assert.True(new MeshIterativeSmooth(b, verts) { Alpha = 0.3, Rounds = 5 }.Smooth());

            Assert.Equal("", Invariance.Difference(a, b));
            Assert.Equal(new Vector3d(9, -3, 2), a.GetVertex(iso));
        }

        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void AllSimilarities_IsolatedAndConnectedSmooth_PreservesValidityAndBitExactOnPowerOfTwo(string name)
        {
            Similarity s = Similarity.ByName(name);
            DMesh3 baseMesh = Grid(4);
            int interior = baseMesh.VertexIndices().First(v => !baseMesh.IsBoundaryVertex(v));
            baseMesh.SetVertex(interior, baseMesh.GetVertex(interior) + new Vector3d(0, 0, 1));
            int iso = baseMesh.AppendVertex(new Vector3d(5, 5, 5));
            int[] verts = { interior, iso };

            DMesh3 refMesh = new DMesh3(baseMesh);
            Assert.True(new MeshIterativeSmooth(refMesh, verts) { Alpha = 0.25, Rounds = 4 }.Smooth());

            DMesh3 moved = Invariance.Transformed(baseMesh, s);
            Assert.True(new MeshIterativeSmooth(moved, verts) { Alpha = 0.25, Rounds = 4 }.Smooth());
            Assert.True(moved.CheckValidity(false, FailMode.ReturnOnly));
            foreach (int v in moved.VertexIndices())
                Assert.True(moved.GetVertex(v).IsFinite);

            // Isolated vertex did not drift under any similarity
            Assert.Equal(s.Apply(new Vector3d(5, 5, 5)), moved.GetVertex(iso));

            if (s.IsExact) {
                DMesh3 back = Invariance.MappedBack(moved, s);
                Assert.Equal("", Invariance.Difference(refMesh, back));
            }
        }
    }
}
