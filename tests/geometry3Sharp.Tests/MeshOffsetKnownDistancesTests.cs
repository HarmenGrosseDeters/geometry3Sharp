using System;
using System.Collections.Generic;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// #3201: the contour of MeshOffset takes the distances at the ends of a grid edge from the grid instead of asking for them again.
    /// The points and normals must be the same bit for bit, and a grid value that is not the distance there must not be used.
    /// </summary>
    public class MeshOffsetKnownDistancesTests
    {
        const double D = 0.2, Cap = 0.35;

        static DMeshAABBTree3 Tree()
        {
            return new DMeshAABBTree3(CurvedSolids.Sphere(1.0, new Vector3d(0.3, -0.2, 0.1), 10), true);
        }

        // edges across the offset surface at distance D outside: from a (inside the offset) to b (outside)
        static IEnumerable<(Vector3d a, Vector3d b)> Edges()
        {
            var rnd = new Random(5);
            for (int i = 0; i < 400; ++i) {
                Vector3d dir = new Vector3d(rnd.NextDouble() - 0.5, rnd.NextDouble() - 0.5, rnd.NextDouble() - 0.5).Normalized;
                Vector3d c = new Vector3d(0.3, -0.2, 0.1);
                yield return (c + (1.1 + 0.05 * rnd.NextDouble()) * dir, c + (1.25 + 0.05 * rnd.NextDouble()) * dir);
            }
        }

        static double Field(DMeshAABBTree3 tree, Vector3d p)
        {
            tree.FindNearestTriangle(p, out double dsq);
            return D - Math.Sqrt(dsq);
        }

        [Fact]
        public void KnownValues_GiveTheSamePointAndNormal_WithoutAsking()
        {
            DMeshAABBTree3 tree = Tree();
            int crossed = 0;
            foreach (var (a, b) in Edges()) {
                double fa = Field(tree, a), fb = Field(tree, b);
                if (fa > 0 && fb < 0) crossed++;
                MeshOffset.HermiteEndsAskedForTests = 0;
                Assert.True(MeshOffset.hermite(tree, D, 1, Cap, a, b, double.NaN, double.NaN, out Vector3d p0, out Vector3d n0));
                Assert.Equal(2, MeshOffset.HermiteEndsAskedForTests);
                MeshOffset.HermiteEndsAskedForTests = 0;
                Assert.True(MeshOffset.hermite(tree, D, 1, Cap, a, b, fa, fb, out Vector3d p1, out Vector3d n1));
                Assert.Equal(0, MeshOffset.HermiteEndsAskedForTests);
                Assert.Equal(p0, p1);
                Assert.Equal(n0, n1);
                Assert.True(Math.Abs(Field(tree, p1)) < 1e-9, "the point is on the offset surface");
            }
            Assert.Equal(400, crossed);
        }

        [Theory]
        [InlineData("cut off")]         // the grid does not know distances beyond its cap
        [InlineData("other side")]      // the value has the sign of the other side of the input
        [InlineData("on the input")]
        [InlineData("not known")]
        public void ValuesThatAreNotTheDistance_AreAskedAgain(string kind)
        {
            DMeshAABBTree3 tree = Tree();
            foreach (var (a, b) in Edges()) {
                double fa = Field(tree, a), fb = Field(tree, b);
                double wrong = kind == "cut off" ? D - Cap : kind == "other side" ? D + 0.1 : kind == "on the input" ? D : double.NaN;
                MeshOffset.hermite(tree, D, 1, Cap, a, b, fa, fb, out Vector3d p0, out Vector3d n0);
                foreach (bool first in new[] { true, false }) {
                    MeshOffset.HermiteEndsAskedForTests = 0;
                    MeshOffset.hermite(tree, D, 1, Cap, a, b, first ? wrong : fa, first ? fb : wrong, out Vector3d p1, out Vector3d n1);
                    Assert.Equal(1, MeshOffset.HermiteEndsAskedForTests);
                    Assert.Equal(p0, p1);
                    Assert.Equal(n0, n1);
                }
            }
        }

        // a node exactly on the offset surface: no sign change to search for, the middle of the edge with its normal
        [Fact]
        public void NodeOnTheOffsetSurface_StillGivesPointAndNormal()
        {
            DMesh3 box = new GridBox3Generator { Box = new Box3d(Vector3d.Zero, Vector3d.One), EdgeVertices = 3, NoSharedVertices = false }.Generate().MakeDMesh();
            var tree = new DMeshAABBTree3(box, true);
            Vector3d a = new Vector3d(1.125, 0.25, 0.125), b = new Vector3d(1.25, 0.25, 0.125);
            Assert.True(MeshOffset.hermite(tree, 0.25, 1, 0.5, a, b, 0.125, 0, out Vector3d point, out Vector3d normal));
            Assert.Equal(new Vector3d(1.1875, 0.25, 0.125), point);
            Assert.Equal(Vector3d.AxisX, normal);
        }

        [Theory]
        [InlineData(0.2, false)]
        [InlineData(0.2, true)]
        [InlineData(-0.2, false)]
        [InlineData(-0.2, true)]
        public void AWholeOffset_AsksHardlyAnyEndAgain(double distance, bool sparse)
        {
            DMesh3 input = CurvedSolids.Sphere(1.0, new Vector3d(0.3, -0.2, 0.1), 10);
            MeshOffset.HermiteEndsAskedForTests = 0;
            MeshOffset.ForceSparseForTests = sparse;
            MeshOffset op;
            try {
                op = new MeshOffset(input, distance) { UseParallel = false };
                op.Compute();
            } finally { MeshOffset.ForceSparseForTests = false; }
            Assert.Equal(sparse, op.UsedSparseGrid);
            Assert.True(op.BandCertified);
            Assert.True(op.Result.IsClosed());
            Assert.True(op.Result.TriangleCount > 1000);
            // (there is about one crossing edge, with two ends, per two triangles)
            Assert.True(MeshOffset.HermiteEndsAskedForTests < op.Result.TriangleCount / 50, $"{MeshOffset.HermiteEndsAskedForTests} ends asked, {op.Result.TriangleCount} triangles");
        }

        [Theory]
        [InlineData(1, false)]
        [InlineData(1, true)]
        [InlineData(4, false)]      // half of the ball on cells of a quarter of the size
        [InlineData(4, true)]
        public void Contouring_GivesTheUnroundedValues_InsideEndFirst(int refine, bool parallel)
        {
            const int N = 16;
            double h = 2.6 / N;
            var origin = new Vector3d(-1.3, -1.3, -1.3);
            var cells = new List<Vector3i>();
            for (int k = 0; k < N; ++k)
                for (int j = 0; j < N; ++j)
                    for (int i = 0; i < N; ++i)
                        cells.Add(new Vector3i(i, j, k));
            Func<Vector3d, double> field = (p) => 1.0 - p.Length;
            Func<Vector3i, double> node = (n) => field(origin + h * new Vector3d(n.x, n.y, n.z));
            int asked = 0, wrong = 0, rounded = 0, fine = 0;
            var dc = new DualContouring() {
                IsoValue = 0, CellSize = h, Simplify = false, ParallelCompute = parallel,
                Bounds = new AxisAlignedBox3d(origin, origin + 2.6 * Vector3d.One), CandidateCells = cells, NodeValueF = node,
                HermiteF = (Vector3d a, Vector3d b, Vector3d p, out Vector3d point, out Vector3d normal) => throw new InvalidOperationException("the values are known")
            };
            dc.HermiteValuesF = (Vector3d a, Vector3d b, double va, double vb, out Vector3d point, out Vector3d normal) => {
                System.Threading.Interlocked.Increment(ref asked);
                if ((b - a).Length < 0.5 * h) System.Threading.Interlocked.Increment(ref fine);
                if (!(va > 0 && vb < 0) || Math.Abs(va - field(a)) > 1e-14 || Math.Abs(vb - field(b)) > 1e-14)
                    System.Threading.Interlocked.Increment(ref wrong);
                if ((float)va == va && (float)vb == vb) System.Threading.Interlocked.Increment(ref rounded);
                point = Vector3d.Lerp(a, b, va / (va - vb)); normal = point.Normalized;
                return true;
            };
            if (refine > 1) {
                List<Vector3i> coarse = cells.FindAll((c) => c.x >= N / 2);
                var fineCells = new List<Vector3i>();
                foreach (Vector3i c in coarse)
                    for (int i = 0; i < refine * refine * refine; ++i)
                        fineCells.Add(refine * c + new Vector3i(i % refine, i / refine % refine, i / (refine * refine)));
                dc.SetRefinement(refine, coarse, fineCells, (n) => field(origin + h / refine * new Vector3d(n.x, n.y, n.z)));
            }
            dc.Generate();
            Assert.True(dc.Mesh.IsClosed());
            Assert.True(asked > 500, "asked " + asked);
            Assert.Equal(0, wrong);
            Assert.True(refine == 1 ? fine == 0 : fine > 500 && fine < asked, fine + " fine edges");
            Assert.True(rounded < asked / 20, rounded + " of " + asked);
        }
    }
}
