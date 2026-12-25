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
            double dev = MeshOffset.band_deviation(input, new DMeshAABBTree3(input, true), surface, 0.2, 0.05, 6, parallel, out int unc);     // (CertifyBand refuses it)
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
            Assert.True(MeshOffset.band_deviation(input, new DMeshAABBTree3(input, true), surface, 0.2, 0.06, 4, false, out int unc) > 0.06);
            Assert.True(unc > 0);
            Assert.True(MeshOffset.BandRayCastsForTests > surface.TriangleCount / 2);
        }

        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void CertifyBand_OpenInput_IsRefused(bool parallel)
        {
            // #3873: behind a small hole the ray misses the surface, so the signed distance jumps from 0.1 to -0.1 inside a triangle of the
            // surface; no centre of a part met that spot, and the surface was certified with 0.05 although points of it are 0.2 off
            DMesh3 closed = Sphere(1.0, 60), surface = Sphere(1.1, 20), open = new DMesh3(closed);
            const int hole = 7940;
            open.RemoveTriangle(hole);
            // a point of the surface where the ray of IsInside enters the ball and leaves it through the hole
            var back = new Ray3d(closed.GetTriCentroid(hole), -new Vector3d(0.331960519038825, 0.462531727525156, 0.822111072077288).Normalized);
            int hit = new DMeshAABBTree3(surface, true).FindNearestHitTriangle(back);
            Vector3d p = back.PointAt(MeshQueries.TriangleIntersection(surface, hit, back).RayParameter);
            Assert.True(new DMeshAABBTree3(open, true).IsInside(p));
            Assert.False(new DMeshAABBTree3(closed, true).IsInside(p));
            Assert.True(MeshOffset.band_deviation(open, new DMeshAABBTree3(open, true), surface, 0.1, 0.05, 6, parallel, out int _) <= 0.05);       // (what it said before)

            foreach (Similarity s in Similarity.All()) {
                DMesh3 c = Invariance.Transformed(closed, s), o = Invariance.Transformed(open, s), f = Invariance.Transformed(surface, s);
                double d = 0.1 * s.Scale, tol = 0.05 * s.Scale;
                Assert.True(MeshOffset.CertifyBand(c, f, d, tol, out double dev, out int unc, 6, parallel), s.Name);
                Assert.Equal(0, unc);
                Assert.InRange(dev, 0, tol);
                Assert.False(MeshOffset.CertifyBand(o, f, d, tol, out dev, out unc, 6, parallel), s.Name);
                Assert.Equal(double.PositiveInfinity, dev);
                Assert.Equal(surface.TriangleCount, unc);
                Assert.False(MeshOffset.CertifyBand(o, f, d, double.PositiveInfinity, out dev, out unc, 6, parallel), s.Name);     // (at any tolerance)
            }
        }

        [Theory]
        [InlineData(double.NaN)]
        [InlineData(double.PositiveInfinity)]
        public void CertifyBand_NonFiniteVertex_IsRefused(double x)
        {
            DMesh3 input = Sphere(1.0), surface = Sphere(1.2);
            input.SetVertex(3, new Vector3d(x, 0, 0));
            Assert.True(input.IsClosed());
            Assert.False(MeshOffset.CertifyBand(input, surface, 0.2, 100, out double dev, out int unc, 4, false));
            Assert.Equal(double.PositiveInfinity, dev);
            Assert.Equal(surface.TriangleCount, unc);
        }

        [Theory]
        [InlineData(double.NaN)]
        [InlineData(double.NegativeInfinity)]
        public void CertifyBand_NonFiniteVertex_AtAnyCorner_IsRefused_AnUnusedOneIsNot(double x)
        {
            // (vertex 3 is the last corner of all its triangles)
            DMesh3 Tetrahedron()
            {
                var m = new DMesh3();
                foreach (var v in new[] { new Vector3d(1, 1, 1), new Vector3d(1, -1, -1), new Vector3d(-1, 1, -1), new Vector3d(-1, -1, 1), new Vector3d(5, 5, 5) }) m.AppendVertex(v);
                m.AppendTriangle(0, 1, 2); m.AppendTriangle(1, 0, 3); m.AppendTriangle(2, 1, 3); m.AppendTriangle(0, 2, 3);
                return m;
            }
            // a small triangle at distance 1 above the middle of triangle (0, 1, 2)
            Vector3d normal = new Vector3d(1, 1, -1).Normalized, c = new Vector3d(1, 1, -1) / 3 + normal, u = new Vector3d(0, 1, 1).Normalized, w = normal.Cross(u);
            var surface = new DMesh3();
            surface.AppendVertex(c); surface.AppendVertex(c + 0.01 * u); surface.AppendVertex(c + 0.01 * w);
            surface.AppendTriangle(0, 1, 2);
            Assert.True(MeshOffset.CertifyBand(Tetrahedron(), surface, 1, 0.1, out double whole, out _));
            for (int vid = 0; vid < 5; ++vid) {
                DMesh3 input = Tetrahedron();
                input.SetVertex(vid, new Vector3d(0.5, x, 0.5));
                bool unused = vid == 4;
                Assert.Equal(unused, MeshOffset.CertifyBand(input, surface, 1, 0.1, out double dev, out int unc));
                Assert.Equal(unused ? whole : double.PositiveInfinity, dev);
                Assert.Equal(unused ? 0 : 1, unc);
            }
        }

        class Ball : ImplicitFunction3d
        {
            public double Value(ref Vector3d p) { return 1.0 - p.Length; }
        }

        // no HermiteF: the crossings are interpolated between the node values, so their rounding to float is visible
        static DualContouring Contour(bool stored, bool parallel, Func<Vector3i, bool> candidate = null, bool shuffled = false, Vector3i shift = default)
        {
            const int N = 24;
            double h = 2.6 / N;
            var origin = new Vector3d(-1.3, -1.3, -1.3);
            var cells = new List<Vector3i>();
            for (int k = 0; k < N; ++k)
                for (int j = 0; j < N; ++j)
                    for (int i = 0; i < N; ++i)
                        if (candidate == null || candidate(new Vector3i(i, j, k)))
                            cells.Add(new Vector3i(i, j, k) + shift);
            if (shuffled) {
                var rnd = new Random(7);
                cells.AddRange(cells.GetRange(0, cells.Count / 3));
                for (int i = cells.Count - 1; i > 0; --i) {
                    int j = rnd.Next(i + 1);
                    Vector3i t = cells[i]; cells[i] = cells[j]; cells[j] = t;
                }
            }
            origin -= h * new Vector3d(shift.x, shift.y, shift.z);
            var dc = new DualContouring() {
                Implicit = new Ball(), IsoValue = 0, CellSize = h, Simplify = false, ParallelCompute = parallel, ExactHermite = false,
                Bounds = new AxisAlignedBox3d(origin, origin + 2.6 * Vector3d.One), CandidateCells = cells,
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

        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void StoredNodeValues_CandidatesInAnyOrderWithRepeats_GiveTheSameMesh(bool parallel)
        {
            DMesh3 cached = Contour(false, parallel).Mesh, direct = Contour(true, parallel, null, true).Mesh;
            Assert.Equal("", Invariance.Difference(cached, direct));
        }

        // the keys of the cells read back only inside [-2^20, 2^20): the shortcut is taken up to the last cell whose
        // neighbours are in that range, else the search runs (MeshOffset's sparse grid lost the far part of a Success there)
        [Theory]
        [InlineData(0)]
        [InlineData(1)]
        [InlineData(2)]
        public void StoredNodeValues_CandidatesAtTheKeyRange_UseTheShortcutOnlyInside(int axis)
        {
            const int Bias = 1 << 20, Top = 23;      // (cells 0 .. Top from the shift)
            foreach (var (shift, inside) in new[] { (Bias - 2 - Top, true), (Bias - 1 - Top, false), (-Bias + 1, true), (-Bias, false) }) {
                var at = Vector3i.Zero;
                at[axis] = shift;
                DualContouring direct = Contour(true, true, null, false, at);
                Assert.Equal(inside, direct.CrossingsFromCandidates);
                Assert.True(direct.Mesh.TriangleCount > 1000 || axis < 2);
                // along z the keys stay distinct, so the cached values give the same mesh
                if (axis == 2) Assert.Equal("", Invariance.Difference(Contour(false, true, null, false, at).Mesh, direct.Mesh));
            }
            // and past the range along z the whole surface is still there
            if (axis == 2) {
                DualContouring past = Contour(true, false, null, false, new Vector3i(0, 0, Bias - 12));
                Assert.False(past.CrossingsFromCandidates);
                Assert.True(past.Mesh.IsClosed() && past.Mesh.TriangleCount > 1000);
            }
        }

        [Fact]
        public void Unite_FromSeveralThreads_GivesOneSetRootedAtTheSmallestRank()
        {
            // groups of a hub (the largest rank) and one leaf per thread; the threads run over the groups side by side, so
            // their links of the same hub collide
            const int groups = 200000, threads = 4, size = threads + 1;
            int[] parent = new int[groups * size], rank = new int[groups * size];
            for (int round = 0; round < 5; ++round) {
                for (int s = 0; s < parent.Length; ++s) { parent[s] = s; rank[s] = s % size == 0 ? int.MaxValue - s : s; }
                var start = new System.Threading.Barrier(threads);
                var run = new System.Threading.Thread[threads];
                for (int t = 0; t < threads; ++t) {
                    int leaf = t + 1;
                    run[t] = new System.Threading.Thread(() => {
                        start.SignalAndWait();
                        for (int g = 0; g < groups; ++g) MeshOffset.unite(parent, rank, g * size, g * size + leaf);
                    });
                    run[t].Start();
                }
                foreach (var t in run) t.Join();
                int wrong = 0;
                for (int s = 0; s < parent.Length; ++s)
                    if (MeshOffset.root_of(parent, s) != s - s % size + 1) ++wrong;
                Assert.True(wrong == 0, "round " + round + ": " + wrong + " nodes in another set");
            }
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
