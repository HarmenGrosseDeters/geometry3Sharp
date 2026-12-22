using System;
using System.Collections.Generic;
using System.Threading;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// #3201: work MeshOffset no longer does at millions of triangles (a tree nothing was checked against, a second copy of
    /// the node values, a ray cast per band triangle, a lock per loop item). None of it may change a result.
    /// </summary>
    public class MeshOffsetRuntimeTests
    {
        static DMesh3 Sphere(double radius, int n = 10) => CurvedSolids.Sphere(radius, new Vector3d(0.3, -0.2, 0.1), n);

        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void CertifyBand_SurfaceOnBothSidesOfTheInput_DoesNotCarryTheSignAcross(bool parallel)
        {
            // the outer shell is the offset (+0.2), the inner one is at -0.2: a sign taken over from the outer shell
            // without the distance test would certify it
            DMesh3 input = Sphere(1.0), outer = Sphere(1.2), surface = Sphere(1.2);
            new MeshEditor(surface).AppendMesh(Sphere(0.8));
            Assert.True(MeshOffset.CertifyBand(input, outer, 0.2, 0.05, out _, out int uncOuter, 6, parallel));
            Assert.Equal(0, uncOuter);
            Assert.False(MeshOffset.CertifyBand(input, surface, 0.2, 0.05, out double dev, out int unc, 6, parallel));
            Assert.Equal(surface.TriangleCount - outer.TriangleCount, unc);
            Assert.True(dev > 0.35);
        }

        [Fact]
        public void CertifyBand_NeighbouringTriangles_ShareOneRayCast()
        {
            DMesh3 input = Sphere(1.0), surface = Sphere(1.2, 30);
            MeshOffset.BandRayCastsForTests = 0;
            Assert.True(MeshOffset.CertifyBand(input, surface, 0.2, 0.05, out _, out _, 6, false));
            Assert.InRange(MeshOffset.BandRayCastsForTests, 1, surface.TriangleCount / 10);
        }

        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void CertifyBand_OpenInput_DoesNotShareSigns(bool parallel)
        {
            // (the parity of an open input is not constant on a ball off the mesh: a sign taken from a neighbouring
            // triangle would depend on which triangles the thread saw before)
            DMesh3 input = Sphere(1.0, 14), surface = Sphere(1.2, 40);
            foreach (int t in new List<int>(input.TriangleIndices()))
                if (input.GetTriCentroid(t).z > 1.0)
                    input.RemoveTriangle(t);
            Assert.False(input.IsClosed());
            MeshOffset.BandRayCastsForTests = 0;
            MeshOffset.CertifyBand(input, surface, 0.2, 0.05, out double dev, out int unc, 6, parallel);
            Assert.Equal(963, unc);
            Assert.Equal(0.0, dev - 0.433497, 5);
            if (!parallel)
                Assert.True(MeshOffset.BandRayCastsForTests > surface.TriangleCount / 2);
        }

        [Theory]
        [InlineData(3)]
        [InlineData(100)]
        public void CertifyBand_NonFiniteVertex_DoesNotShareSigns(int vid)
        {
            // (IsClosed() is true, but no ray crosses the triangles of a NaN vertex: a shared sign certified the surface)
            var g = new Sphere3Generator_NormalizedCube { EdgeVertices = 9 };
            DMesh3 input = g.Generate().MakeDMesh();
            new MergeCoincidentEdges(input).Apply();
            Assert.True(input.IsClosed() && input.IsVertex(vid));
            input.SetVertex(vid, new Vector3d(double.NaN, 0, 0));
            DMesh3 surface = Sphere(1.2, 40);
            MeshTransforms.Translate(surface, new Vector3d(-0.3, 0.2, -0.1));
            MeshOffset.BandRayCastsForTests = 0;
            Assert.False(MeshOffset.CertifyBand(input, surface, 0.2, 0.06, out _, out int unc, 4, false));
            Assert.True(unc > 0);
            Assert.True(MeshOffset.BandRayCastsForTests > surface.TriangleCount / 2);
        }

        class Ball : ImplicitFunction3d
        {
            public double Value(ref Vector3d p) { return 1.0 - p.Length; }
        }

        // no HermiteF: the crossings are interpolated between the node values, so their rounding to float is visible
        static DualContouring Contour(bool stored, bool parallel, Func<Vector3i, bool> candidate = null)
        {
            const int N = 24;
            double h = 2.6 / N;
            var origin = new Vector3d(-1.3, -1.3, -1.3);
            var cells = new List<Vector3i>();
            for (int k = 0; k < N; ++k)
                for (int j = 0; j < N; ++j)
                    for (int i = 0; i < N; ++i)
                        if (candidate == null || candidate(new Vector3i(i, j, k)))
                            cells.Add(new Vector3i(i, j, k));
            var dc = new DualContouring() {
                Implicit = new Ball(), IsoValue = 0, CellSize = h, Simplify = false, ParallelCompute = parallel, ExactHermite = false,
                Bounds = new AxisAlignedBox3d(origin, -origin), CandidateCells = cells,
                NodeValueF = (n) => 1.0 - (origin + h * new Vector3d(n.x, n.y, n.z)).Length,
                NodeValuesAreStored = stored
            };
            dc.Generate();
            return dc;
        }

        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void StoredNodeValues_GiveTheMeshOfTheCachedOnes(bool parallel)
        {
            DMesh3 cached = Contour(false, parallel).Mesh, direct = Contour(true, parallel).Mesh;
            Assert.True(direct.TriangleCount > 1000);
            Assert.True(direct.IsClosed());
            Assert.Equal("", Invariance.Difference(cached, direct));
        }

        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void StoredNodeValues_CandidatesThatAreNotClosed_StillGiveTheWholeSurface(bool parallel)
        {
            // a few cells of the surface only: the rest is found by following the crossings, as with the cached values
            Func<Vector3i, bool> seed = (c) => c.x == 12 && c.z == 12;
            DMesh3 cached = Contour(false, parallel, seed).Mesh, direct = Contour(true, parallel, seed).Mesh;
            Assert.True(direct.TriangleCount > 1000);
            Assert.True(direct.IsClosed());
            Assert.Equal("", Invariance.Difference(cached, direct));
        }

        [Fact]
        public void Resolve_WithNothingToCheck_BuildsNoTree()
        {
            var dc = Contour(true, true);
            Assert.Equal(0, dc.CheckedTriangles);
            Assert.False(dc.ResolveBuiltTree);
            Assert.True(dc.SelfIntersectionFree);
            Assert.False(MeshRepairMetrics.HasSelfIntersections(dc.Mesh));
        }

        [Fact]
        public void ForIndex_RunsEveryIndexOnce_AndWrapsAsForEach()
        {
            var hits = new int[100000];
            gParallel.ForIndex(hits.Length, (i) => Interlocked.Increment(ref hits[i]));
            Assert.All(hits, (c) => Assert.Equal(1, c));
            gParallel.ForIndex(0, (i) => throw new InvalidOperationException("no items"));
            var e = Assert.Throws<AggregateException>(() => gParallel.ForIndex(1000, (i) => { if (i == 517) throw new InvalidOperationException("517"); }));
            Assert.Equal("517", Assert.Single(e.InnerExceptions).Message);
        }
    }
}
