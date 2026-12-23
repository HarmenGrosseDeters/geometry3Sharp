using System.Collections.Generic;
using System;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    public class MeshPostRepairCleanupTests
    {
        static DMesh3 Sphere(double radius = 1, Vector3d center = default(Vector3d))
        {
            var gen = new Sphere3Generator_NormalizedCube() { EdgeVertices = 12, Radius = radius };
            DMesh3 mesh = gen.Generate().MakeDMesh();
            MeshTransforms.Translate(mesh, center);
            return mesh;
        }

        static double Volume(DMesh3 mesh)
        {
            return MeshMeasurements.VolumeArea(mesh, mesh.TriangleIndices(), mesh.GetVertex).x;
        }

        static int DegenerateCount(DMesh3 mesh)
        {
            double diag = mesh.CachedBounds.DiagonalLength;
            return mesh.TriangleIndices().Count(t => mesh.GetTriArea(t) < 1e-12 * diag * diag);
        }

        static int ShortEdgeCount(DMesh3 mesh, double len)
        {
            return mesh.EdgeIndices().Count(e => {
                Index2i ev = mesh.GetEdgeV(e);
                return mesh.GetVertex(ev.a).Distance(mesh.GetVertex(ev.b)) < len;
            });
        }

        [Fact]
        public void CleanMesh_IsUnchanged()
        {
            DMesh3 mesh = Sphere();
            int nV = mesh.VertexCount, nT = mesh.TriangleCount;
            var cleanup = new MeshPostRepairCleanup(mesh);
            cleanup.Apply();

            Assert.Equal(nV, mesh.VertexCount);
            Assert.Equal(nT, mesh.TriangleCount);
            Assert.Equal(0, cleanup.RemovedDuplicates + cleanup.FixedDegenerate + cleanup.FixedFolds
                + cleanup.DisconnectedBowties + cleanup.FlippedComponents);
            ResultChecks.AssertClean(mesh);
        }

        [Fact]
        public void DuplicateTrianglePair_IsRemoved()
        {
            DMesh3 mesh = Sphere();
            int nT = mesh.TriangleCount;
            int a = mesh.AppendVertex(new Vector3d(5, 0, 0));
            int b = mesh.AppendVertex(new Vector3d(6, 0, 0));
            int c = mesh.AppendVertex(new Vector3d(5, 1, 0));
            mesh.AppendTriangle(a, b, c);
            mesh.AppendTriangle(a, c, b);

            var cleanup = new MeshPostRepairCleanup(mesh);
            cleanup.Apply();

            Assert.Equal(2, cleanup.RemovedDuplicates);
            Assert.Equal(nT, mesh.TriangleCount);
            Assert.True(mesh.IsClosed());
        }

        [Fact]
        public void CapTriangle_IsFlippedAway()
        {
            DMesh3 mesh = Sphere();
            // poke a triangle with a point almost on one of its edges -> cap triangle with ~zero area
            DMesh3.PokeTriangleInfo info;
            Assert.Equal(MeshResult.Ok, mesh.PokeTriangle(mesh.TriangleIndices().First(), new Vector3d(0.5, 0.5 - 1e-9, 1e-9), out info));
            Assert.True(DegenerateCount(mesh) > 0);

            var cleanup = new MeshPostRepairCleanup(mesh);
            cleanup.Apply();

            Assert.Equal(0, DegenerateCount(mesh));
            Assert.True(mesh.IsClosed());
            Assert.True(mesh.CheckValidity(false, FailMode.ReturnOnly));
        }

        [Fact]
        public void NeedleTriangles_AreCollapsed()
        {
            DMesh3 mesh = Sphere();
            // split an edge very close to one end -> very short edge with two needle triangles
            int eid = mesh.EdgeIndices().First();
            Index2i ev = mesh.GetEdgeV(eid);
            DMesh3.EdgeSplitInfo split;
            Assert.Equal(MeshResult.Ok, mesh.SplitEdge(eid, out split));
            mesh.SetVertex(split.vNew, Vector3d.Lerp(mesh.GetVertex(ev.a), mesh.GetVertex(ev.b), 1e-8));
            Assert.Equal(1, ShortEdgeCount(mesh, 1e-6));

            var cleanup = new MeshPostRepairCleanup(mesh);
            cleanup.Apply();

            Assert.Equal(0, ShortEdgeCount(mesh, 1e-6));
            Assert.True(mesh.IsClosed());
            Assert.True(mesh.CheckValidity(false, FailMode.ReturnOnly));
        }

        // a sphere with a few triangles near its top removed: open, but nearly closed
        static DMesh3 NearlyClosedSphere(double radius, int removed)
        {
            DMesh3 m = Sphere(radius);
            foreach (int t in m.TriangleIndices().OrderByDescending(t => m.GetTriCentroid(t).z).ThenBy(t => t).Take(removed).ToArray())
                m.RemoveTriangle(t);
            return m;
        }

        [Fact]
        public void CavityOfAnOpenShell_IsNotInverted()
        {
            // Thingi10K 814760 / 105335: a body with a few boundary edges left and an inside-out closed shell in it:
            // a cavity (winding number of the open body about 1 there), not an inverted part. Before, only closed
            // components could enclose, so the cavity was flipped into a solid part (VolumeIoU's reference, the
            // orientation before the exact resolve and the solidify of the input)
            DMesh3 mesh = NearlyClosedSphere(1, 2);
            Assert.False(mesh.IsClosed());
            DMesh3 cavity = Sphere(0.5);
            cavity.ReverseOrientation();
            MeshEditor.Append(mesh, cavity);
            Assert.Empty(MeshPostRepairCleanup.FindInvertedComponents(mesh));
            // the same under the similarities of the invariance tests
            foreach (Similarity sim in Similarity.All())
                Assert.Empty(MeshPostRepairCleanup.FindInvertedComponents(Invariance.Transformed(mesh, sim)));
            // an outward sphere inside the open one is not taken for an inverted cavity (open bodies only take back
            // an "inverted"; DualContouringTests.Solidify_BrokenBox_IsClosedAndRemovesInteriorShell)
            DMesh3 nested = NearlyClosedSphere(1, 2);
            MeshEditor.Append(nested, Sphere(0.5));
            Assert.Empty(MeshPostRepairCleanup.FindInvertedComponents(nested));
            // a separate inside-out sphere next to the open one is still inverted
            DMesh3 apart = Sphere(0.5, new Vector3d(5, 0, 0));
            apart.ReverseOrientation();
            MeshEditor.Append(mesh, apart);
            Assert.Single(MeshPostRepairCleanup.FindInvertedComponents(mesh));
        }

        [Fact]
        public void OpenBodies_OnlyTakeBackAnInverted()
        {
            // (review of #170) a correct cavity must stay correct with an extra open body around it or along it:
            // A: closed sphere r=2 (+) around a nearly closed open r=1 around a closed r=0.5 (-)
            DMesh3 a = Sphere(2);
            MeshEditor.Append(a, NearlyClosedSphere(1, 2));
            DMesh3 cav = Sphere(0.5); cav.ReverseOrientation();
            MeshEditor.Append(a, cav);
            Assert.Empty(MeshPostRepairCleanup.FindInvertedComponents(a));
            // A2: the same with the open shell reversed
            DMesh3 a2 = Sphere(2);
            DMesh3 openRev = NearlyClosedSphere(1, 2); openRev.ReverseOrientation();
            MeshEditor.Append(a2, openRev);
            MeshEditor.Append(a2, cav);
            Assert.Empty(MeshPostRepairCleanup.FindInvertedComponents(a2));
            // B: hollow closed body (r=2 +, cavity r=1 -) plus an open duplicate of the cavity wall
            DMesh3 b = Sphere(2);
            DMesh3 c1 = Sphere(1); c1.ReverseOrientation();
            MeshEditor.Append(b, c1);
            DMesh3 dup = NearlyClosedSphere(1, 2); dup.ReverseOrientation();
            MeshEditor.Append(b, dup);
            Assert.Empty(MeshPostRepairCleanup.FindInvertedComponents(b));
        }

        // these tests assert on wall time: they run while no other test runs (WallClockCollection). The class inside has the
        // name of the outer one, so the name filters of the checks (`+MeshPostRepairCleanupTests.`) still select them
        public class WallClock
        {
            [Collection(geometry3Sharp.Tests.WallClockCollection.Name)]
            public class MeshPostRepairCleanupTests
            {
                [Fact]
                public void OpenBodies_ManyOpenTriangles_StayCheap()
                {
                    // one closed outward sphere next to a soup of 20k large open triangles: no closed component is inside-out, so
                    // the open ones are never looked at (before the fix: a sweep over all of them, seconds)
                    DMesh3 m = Sphere(1);
                    var rnd = new Random(1);
                    for (int i = 0; i < 20000; ++i) {
                        // (overlapping in x, so the box sweep would keep them all active)
                        Func<Vector3d> r = () => new Vector3d(3 + rnd.NextDouble(), rnd.NextDouble(), rnd.NextDouble());
                        int x = m.AppendVertex(r()), y = m.AppendVertex(r()), z = m.AppendVertex(r());
                        m.AppendTriangle(x, y, z);
                    }
                    var sw = System.Diagnostics.Stopwatch.StartNew();
                    Assert.Empty(MeshPostRepairCleanup.FindInvertedComponents(m));
                    Assert.True(sw.ElapsedMilliseconds < 2000, $"{sw.ElapsedMilliseconds} ms");
                }

                [Fact]
                public void ManyComponents_SideBySide_Fast()
                {
                    // 20000 cubes in a row: the sweep finds no enclosing boxes without comparing all pairs
                    DMesh3 mesh = new DMesh3();
                    for (int i = 0; i < 20000; ++i)
                        MeshEditor.Append(mesh, Cube(new Vector3d(2 * i, 0, 0), 1));
                    var timer = System.Diagnostics.Stopwatch.StartNew();
                    Assert.Empty(MeshPostRepairCleanup.FindInvertedComponents(mesh));
                    Assert.True(timer.ElapsedMilliseconds < 20000, $"{timer.ElapsedMilliseconds} ms");
                }
            }
        }

        [Fact]
        public void PartInAnOpenBowl_IsNotACavity()
        {
            // an open hemisphere (winding number about 0.5 at its center) around a small outward sphere: the bowl
            // does not enclose it, so the sphere is not taken for a cavity (and not flipped)
            DMesh3 bowl = Sphere(1);
            foreach (int t in bowl.TriangleIndices().Where(t => bowl.GetTriCentroid(t).z > 0).ToArray())
                bowl.RemoveTriangle(t);
            DMesh3 mesh = new DMesh3(bowl);
            MeshEditor.Append(mesh, Sphere(0.2, new Vector3d(0, 0, -0.3)));
            Assert.Empty(MeshPostRepairCleanup.FindInvertedComponents(mesh));
            // the inside-out version of the small sphere is inverted, bowl or not
            DMesh3 inv = Sphere(0.2, new Vector3d(0, 0, -0.3));
            inv.ReverseOrientation();
            DMesh3 mesh2 = new DMesh3(bowl);
            MeshEditor.Append(mesh2, inv);
            Assert.Single(MeshPostRepairCleanup.FindInvertedComponents(mesh2));
        }

        [Fact]
        public void CavityOfAnOpenShell_VolumeIoUAgreesWithTheClosedResult()
        {
            // the input's solid (VolumeIoU orients it with FindInvertedComponents) keeps the cavity, so the closed
            // shell with the same cavity agrees with it
            DMesh3 input = NearlyClosedSphere(1, 2);
            DMesh3 cavity = Sphere(0.5);
            cavity.ReverseOrientation();
            MeshEditor.Append(input, cavity);
            DMesh3 result = Sphere(1);
            MeshEditor.Append(result, cavity);
            double missing, extra;
            Assert.True(MeshRepairMetrics.VolumeIoU(input, result, out missing, out extra) > 0.99);
        }

        [Fact]
        public void InsideOutComponent_IsFlipped_ButCavityIsKept()
        {
            DMesh3 mesh = Sphere(1, Vector3d.Zero);
            // separate inside-out sphere -> should be flipped
            DMesh3 inverted = Sphere(1, new Vector3d(5, 0, 0));
            inverted.ReverseOrientation();
            MeshEditor.Append(mesh, inverted);
            // inside-out sphere inside the first one = cavity -> must stay inside-out
            DMesh3 cavity = Sphere(0.5, Vector3d.Zero);
            cavity.ReverseOrientation();
            MeshEditor.Append(mesh, cavity);
            Assert.Single(MeshPostRepairCleanup.FindInvertedComponents(mesh));

            var cleanup = new MeshPostRepairCleanup(mesh);
            cleanup.Apply();

            Assert.Equal(1, cleanup.FlippedComponents);
            Assert.Empty(MeshPostRepairCleanup.FindInvertedComponents(mesh));
            var comps = new MeshConnectedComponents(mesh);
            comps.FindConnectedT();
            var vols = comps.Components.Select(c => MeshMeasurements.VolumeArea(mesh, c.Indices, mesh.GetVertex).x).OrderBy(v => v).ToList();
            Assert.True(vols[0] < 0);     // cavity
            Assert.True(vols[1] > 0 && vols[2] > 0);
        }

        /// <summary>
        /// Closed outward box [min, max] whose face at min[axis] is an n x n grid (2 n^2 triangles) and whose
        /// other faces are coarse fans, so most triangles lie on that face.
        /// </summary>
        static DMesh3 BoxWithDenseFace(Vector3d min, Vector3d max, int axis, int n)
        {
            // local (u, v, w) = cyclic permutation of (x, y, z) starting at axis, the dense face is u = 0
            Func<double, double, double, Vector3d> world = (u, v, w) => {
                double[] l = { u, v, w }, x = new double[3];
                for (int k = 0; k < 3; ++k) {
                    int a = (axis + k) % 3;
                    x[a] = min[a] + l[k] * (max[a] - min[a]);
                }
                return new Vector3d(x[0], x[1], x[2]);
            };
            Func<int, Vector3d> axisDir = k => { var d = Vector3d.Zero; d[(axis + k) % 3] = 1; return d; };
            var mesh = new DMesh3();
            var g = new int[n + 1, n + 1];
            for (int a = 0; a <= n; ++a)
                for (int b = 0; b <= n; ++b)
                    g[a, b] = mesh.AppendVertex(world(0, (double)a / n, (double)b / n));
            var f = new int[2, 2];
            for (int a = 0; a < 2; ++a)
                for (int b = 0; b < 2; ++b)
                    f[a, b] = mesh.AppendVertex(world(1, a, b));
            // orient every triangle by the outward normal of its face
            Action<int, int, int, Vector3d> tri = (i0, i1, i2, outward) => {
                Vector3d nrm = (mesh.GetVertex(i1) - mesh.GetVertex(i0)).Cross(mesh.GetVertex(i2) - mesh.GetVertex(i0));
                if (nrm.Dot(outward) > 0) mesh.AppendTriangle(i0, i1, i2);
                else mesh.AppendTriangle(i0, i2, i1);
            };
            for (int a = 0; a < n; ++a)
                for (int b = 0; b < n; ++b) {
                    tri(g[a, b], g[a + 1, b], g[a + 1, b + 1], -axisDir(0));
                    tri(g[a, b], g[a + 1, b + 1], g[a, b + 1], -axisDir(0));
                }
            tri(f[0, 0], f[1, 0], f[1, 1], axisDir(0));
            tri(f[0, 0], f[1, 1], f[0, 1], axisDir(0));
            // side faces: fan from the far corner next to the first boundary vertex
            Action<Func<int, int>, int, int, Vector3d> side = (bd, farFirst, farLast, outward) => {
                for (int k = 0; k < n; ++k)
                    tri(bd(k), bd(k + 1), farFirst, outward);
                tri(bd(n), farLast, farFirst, outward);
            };
            side(k => g[0, k], f[0, 0], f[0, 1], -axisDir(1));
            side(k => g[n, k], f[1, 0], f[1, 1], axisDir(1));
            side(k => g[k, 0], f[0, 0], f[1, 0], -axisDir(2));
            side(k => g[k, n], f[0, 1], f[1, 1], axisDir(2));
            return mesh;
        }

        [Fact]
        public void InvertedComponents_TouchingBoxesAndCavity_DoNotDependOnUnitOrPosition()
        {
            // A = [0,2]x[0,1]^2 outwards; B = inverted box touching A at x = 2; C = cavity in A (inwards =
            // correct) touching A's wall y = 0. B and C are thin slabs whose contact face is densely
            // triangulated (A's coarsely), so most of their triangles, and the best-shaped ones, lie on A's
            // surface, where the winding number of A is 0 or 1 depending on rounding. Only B is inverted.
            DMesh3 a = BoxWithDenseFace(new Vector3d(0, 0, 0), new Vector3d(2, 1, 1), 0, 1);
            DMesh3 b = BoxWithDenseFace(new Vector3d(2, 0, 0), new Vector3d(2.02, 1, 1), 0, 12);
            b.ReverseOrientation();
            DMesh3 c = BoxWithDenseFace(new Vector3d(0.5, 0, 0.25), new Vector3d(1.5, 0.02, 0.75), 1, 12);
            c.ReverseOrientation();
            foreach (DMesh3 m in new[] { a, b, c })
                Assert.True(m.IsClosed());
            Assert.True(Volume(a) > 0 && Volume(b) < 0 && Volume(c) < 0);
            DMesh3 mesh = new DMesh3(a);
            MeshEditor.Append(mesh, b);
            MeshEditor.Append(mesh, c);
            // generic rotation: the contact faces are coplanar only up to rounding, as in real meshes
            MeshTransforms.Rotate(mesh, Vector3d.Zero, new Quaterniond(new Vector3d(1, 2, 3).Normalized, 37));
            int bTris = b.TriangleCount;

            foreach (var (scale, offset) in new[] { (1.0, 0.0), (0.001, 0.0), (0.1, 0.0), (1.0, 5e6) }) {
                DMesh3 m = new DMesh3(mesh);
                MeshTransforms.Scale(m, scale);
                MeshTransforms.Translate(m, new Vector3d(offset, offset, offset));
                var inverted = MeshPostRepairCleanup.FindInvertedComponents(m);
                Assert.True(inverted.Count == 1 && inverted[0].Length == bTris,
                    $"scale {scale}, offset {offset}: {inverted.Count} inverted components");
            }
        }

        [Fact]
        public void InvertedComponents_ThinCavityTouchingWall_IsNotInverted()
        {
            // thin cavity plate (thickness 1e-4 of its size, correctly oriented inwards) touching the outer
            // wall y = 0 of [0,2]^3: sample points must not be pushed through the plate to outside the box
            foreach (double t in new[] { 1e-2, 1e-4, 2e-5 }) {
                DMesh3 mesh = new GridBox3Generator() {
                    Box = new Box3d(new Vector3d(1, 1, 1), new Vector3d(1, 1, 1)), EdgeVertices = 3 }.Generate().MakeDMesh();
                DMesh3 plate = new GridBox3Generator() {
                    Box = new Box3d(new Vector3d(1, t / 2, 1), new Vector3d(0.5, t / 2, 0.5)), EdgeVertices = 8 }.Generate().MakeDMesh();
                plate.ReverseOrientation();
                MeshEditor.Append(mesh, plate);
                Assert.True(mesh.IsClosed());
                MeshTransforms.Rotate(mesh, Vector3d.Zero, new Quaterniond(new Vector3d(1, 2, 3).Normalized, 37));
                Assert.Empty(MeshPostRepairCleanup.FindInvertedComponents(mesh));
            }
        }

        [Fact]
        public void AutoRepair_WithPostRepairCleanup_GivesCleanClosedMesh()
        {
            // sphere with a hole, a separate two-sided triangle pair and a double cone with a bowtie apex
            DMesh3 mesh = Sphere();
            mesh.RemoveTriangle(mesh.TriangleIndices().First(), false, false);
            int a = mesh.AppendVertex(new Vector3d(5, 0, 0));
            int b = mesh.AppendVertex(new Vector3d(6, 0, 0));
            int c = mesh.AppendVertex(new Vector3d(5, 1, 0));
            mesh.AppendTriangle(a, b, c);
            mesh.AppendTriangle(a, c, b);
            DMesh3 cone = MeshTestUtil.DoubleConeBowtie(8, 1);
            MeshTransforms.Translate(cone, new Vector3d(-5, 0, 0));
            MeshEditor.Append(mesh, cone);
            Assert.False(mesh.IsClosed());

            var repair = new MeshAutoRepair(mesh) { PostRepairCleanup = true };
            Assert.True(repair.Apply());
            DMesh3 result = repair.Mesh;

            Assert.True(result.IsClosed());
            Assert.Empty(MeshIterators.BowtieVertices(result));
            Assert.Equal(0, DegenerateCount(result));
            Assert.Empty(MeshPostRepairCleanup.FindInvertedComponents(result));
            Assert.True(Volume(result) > 0);
            Assert.True(result.CheckValidity(false, FailMode.ReturnOnly));
        }

        static DMesh3 Cube(Vector3d min, double size)
        {
            return new TrivialBox3Generator() { Box = new Box3d(min + 0.5 * size * Vector3d.One, 0.5 * size * Vector3d.One) }.Generate().MakeDMesh();
        }

        [Trait("Category", "Slow")]
        [Fact]
        public void ManyComponents_InsideOutOneFound()
        {
            // 600 hollow cubes (each with a cavity, oriented inwards) in a grid, plus one inside-out cube and one hollow
            // cube with an outward cavity: with more than 500 closed components nothing was checked, so NotCleanReason
            // called such a mesh clean
            DMesh3 mesh = new DMesh3();
            for (int i = 0; i < 600; ++i) {
                Vector3d p = new Vector3d(3 * (i % 30), 3 * (i / 30), 0);
                MeshEditor.Append(mesh, Cube(p, 2));
                DMesh3 cavity = Cube(p + 0.5 * Vector3d.One, 1);
                cavity.ReverseOrientation();
                MeshEditor.Append(mesh, cavity);
            }
            Assert.Empty(MeshPostRepairCleanup.FindInvertedComponents(mesh));
            Assert.Equal("", MeshRobustRepair.NotCleanReason(mesh, false));

            DMesh3 inverted = Cube(new Vector3d(0, -5, 0), 2);
            inverted.ReverseOrientation();
            MeshEditor.Append(mesh, inverted);
            MeshEditor.Append(mesh, Cube(new Vector3d(5, -5, 0), 2));
            MeshEditor.Append(mesh, Cube(new Vector3d(5.5, -4.5, 0.5), 1));      // an outward cube inside another: read as a cavity by parity, merged by the nonzero rule (#2609)
            Assert.Equal(2, MeshPostRepairCleanup.FindInvertedComponents(mesh).Count);
            var found = MeshPostRepairCleanup.OrientationFlips(mesh, null);
            Assert.Single(found);
            Assert.Equal("inside-out components", MeshRobustRepair.NotCleanReason(mesh, false));

            var cleanup = new MeshPostRepairCleanup(mesh);
            cleanup.Apply();
            Assert.Equal(1, cleanup.FlippedComponents);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(mesh, false));
        }

        static DMesh3 FlatBox(double degrees)
        {
            DMesh3 box = new GridBox3Generator() {
                Box = new Box3d(Vector3d.Zero, new Vector3d(2, 2, 0.2)), EdgeVertices = 4 }.Generate().MakeDMesh();
            MeshTransforms.Rotate(box, Vector3d.Zero, new Quaterniond(Vector3d.AxisY, degrees));
            return box;
        }

        [Theory]
        [InlineData(3.0)]
        [InlineData(10.0)]
        [InlineData(30.0)]
        public void CrossingComponents_KeepTheirOrientation(double degrees)
        {
            // finding R1: two outward flat boxes, the second rotated about an axis through the middle, so their large
            // faces cross at a small angle and most of the second's interior lies inside the first. They cross, neither
            // encloses the other: no cavity, nothing inside-out (also on the old code: the samples of the first, whose box
            // lies in the second's, give no majority; CubeCrossingASphere_IsNotACavity is the direct case)
            DMesh3 mesh = FlatBox(0);
            MeshEditor.Append(mesh, FlatBox(degrees));
            Assert.True(mesh.IsClosed() && Volume(mesh) > 0);
            foreach (Similarity sim in Similarity.All())
                Assert.Empty(MeshPostRepairCleanup.FindInvertedComponents(Invariance.Transformed(mesh, sim)));

            // an inside-out crossing box whose box does not lie in the other's is a top-level shell, inside-out, as on
            // the old code: flagged (flipped, the two give the union)
            DMesh3 b = FlatBox(degrees);
            b.ReverseOrientation();
            DMesh3 mesh2 = FlatBox(0);
            MeshEditor.Append(mesh2, b);
            foreach (Similarity sim in Similarity.All()) {
                var found = MeshPostRepairCleanup.FindInvertedComponents(Invariance.Transformed(mesh2, sim));
                Assert.True(found.Count == 1 && found[0].Length == b.TriangleCount && found[0].Min() == b.TriangleCount,
                    $"{sim.Name}: {found.Count}");
            }
        }

        [Theory]
        [InlineData(0.62)]
        [InlineData(0.7)]
        public void CubeCrossingASphere_IsNotACavity(double half)
        {
            // finding R1, direct: an outward cube whose corners poke out of an outward unit sphere (its box lies in the
            // sphere's, most of its interior inside the sphere). The surfaces cross: not nested, so not an outward
            // cavity to flag. (Counted as nested, it was flagged, and the repair flipped it: sphere minus cube.)
            DMesh3 mesh = Sphere(1);
            DMesh3 cube = Cube(-half * Vector3d.One, 2 * half);
            MeshEditor.Append(mesh, cube);
            Assert.True(mesh.IsClosed() && Volume(cube) > 0);
            foreach (Similarity sim in Similarity.All())
                Assert.Empty(MeshPostRepairCleanup.FindInvertedComponents(Invariance.Transformed(mesh, sim)));
            // a cube strictly inside the sphere (corners at 0.95) still is a cavity facing outwards: flagged
            DMesh3 mesh2 = Sphere(1);
            MeshEditor.Append(mesh2, Cube(-0.55 * Vector3d.One, 1.1));
            foreach (Similarity sim in Similarity.All())
                Assert.Single(MeshPostRepairCleanup.FindInvertedComponents(Invariance.Transformed(mesh2, sim)));
        }

        [Fact]
        public void CavitySharingAVertexWithItsShell_IsNested()
        {
            // a tetrahedral cavity whose apex is a corner vertex of the outer cube (the same vertex, a bowtie): the
            // surfaces share only that vertex, which is not a meeting, so the cavity is nested: inward it is correct,
            // outward it is flagged
            foreach (bool inwards in new[] { true, false }) {
                DMesh3 mesh = Cube(Vector3d.Zero, 4);
                int apex = mesh.VertexIndices().First(v => mesh.GetVertex(v) == Vector3d.Zero);
                int a = mesh.AppendVertex(new Vector3d(1, 1, 0.5)), b = mesh.AppendVertex(new Vector3d(1, 0.5, 1));
                int c = mesh.AppendVertex(new Vector3d(0.5, 1, 1));
                var tets = new[] { new Index3i(apex, a, b), new Index3i(apex, b, c), new Index3i(apex, c, a), new Index3i(a, c, b) };
                var tids = tets.Select(t => mesh.AppendTriangle(t)).ToArray();
                double vol = MeshMeasurements.VolumeArea(mesh, tids, mesh.GetVertex).x;
                if ((vol < 0) != inwards)
                    foreach (int t in tids) mesh.ReverseTriOrientation(t);
                Assert.True(mesh.IsClosed());
                foreach (Similarity sim in Similarity.All()) {
                    var found = MeshPostRepairCleanup.FindInvertedComponents(Invariance.Transformed(mesh, sim));
                    if (inwards)
                        Assert.Empty(found);
                    else
                        Assert.True(found.Count == 1 && found[0].OrderBy(t => t).SequenceEqual(tids), $"{sim.Name}: {found.Count}");
                }
            }
        }

        [Fact]
        public void CrossingPairInAShell_KeepsItsOrientation()
        {
            // an outward shell, a spherical cavity in it (inward) and a cube whose corners poke out of the cavity: the
            // cube's samples lie in the shell and the sphere (2 enclosing), but it crosses the sphere: it has no nesting
            // and keeps its orientation, whichever way it faces (on the old code the inward cube was flagged). The
            // crossing pair is not just dropped from the count (that would make the cube a cavity of the shell, and
            // flag the outward one): both readings are possible, the input's orientation decides.
            foreach (bool cubeInwards in new[] { true, false }) {
                DMesh3 mesh = Cube(-5 * Vector3d.One, 10);
                DMesh3 sphere = Sphere(1);
                sphere.ReverseOrientation();
                MeshEditor.Append(mesh, sphere);
                DMesh3 cube = Cube(-0.62 * Vector3d.One, 1.24);
                if (cubeInwards) cube.ReverseOrientation();
                MeshEditor.Append(mesh, cube);
                foreach (Similarity sim in Similarity.All()) {
                    int n = MeshPostRepairCleanup.FindInvertedComponents(Invariance.Transformed(mesh, sim)).Count;
                    Assert.True(n == 0, $"cube inwards {cubeInwards}, {sim.Name}: {n} flagged");
                }
            }
            // the sphere itself is nested in the shell only: facing outwards, it is flagged
            DMesh3 mesh2 = Cube(-5 * Vector3d.One, 10);
            MeshEditor.Append(mesh2, Sphere(1));
            MeshEditor.Append(mesh2, Cube(-0.62 * Vector3d.One, 1.24));
            foreach (Similarity sim in Similarity.All()) {
                var found = MeshPostRepairCleanup.FindInvertedComponents(Invariance.Transformed(mesh2, sim));
                Assert.True(found.Count == 1 && found[0].Length == Sphere(1).TriangleCount, $"{sim.Name}: {found.Count}");
            }
        }

        [Fact]
        public void NestedComponentsNotMeeting_AreStillNested()
        {
            // the crossing rule only applies when the surfaces meet: a cavity strictly inside its shell (and a shell in
            // that cavity) is still nested, so an outward cavity is flagged and an inward one is not, at every scale
            DMesh3 outer = Cube(Vector3d.Zero, 4);
            DMesh3 cavity = Cube(Vector3d.One, 2);
            DMesh3 island = Cube(1.5 * Vector3d.One, 1);
            foreach (bool cavityInwards in new[] { true, false }) {
                DMesh3 mesh = new DMesh3(outer);
                DMesh3 c = new DMesh3(cavity);
                if (cavityInwards) c.ReverseOrientation();
                MeshEditor.Append(mesh, c);
                MeshEditor.Append(mesh, island);
                foreach (Similarity sim in Similarity.All()) {
                    var found = MeshPostRepairCleanup.FindInvertedComponents(Invariance.Transformed(mesh, sim));
                    if (cavityInwards)
                        Assert.Empty(found);
                    else
                        Assert.True(found.Count == 1 && found[0].Length == cavity.TriangleCount, $"{sim.Name}: {found.Count}");
                }
            }
        }

        [Fact]
        public void CavityTouchingItsShell_KeepsItsOrientation()
        {
            // a cavity whose surface touches the outer shell (a zero wall) is not nested by the crossing rule: it keeps its
            // orientation, whichever way it faces (the correct, inward one was not flagged before either). One cavity
            // touching the wall x = 0, y = 0 or z = 0: the contact is in each axis's plane once. A rotation rounds the
            // contact into a crossing or a gap (then nested, and the outward cavity is flagged): the outward one is
            // checked only where the contact stays exactly coplanar; the inward one is correct either way.
            foreach (bool inwards in new[] { true, false })
            foreach (Vector3d min in new[] { new Vector3d(0, 1, 1), new Vector3d(1, 0, 1), new Vector3d(1, 1, 0) }) {
                DMesh3 mesh = Cube(Vector3d.Zero, 4);
                DMesh3 c = Cube(min, 2);
                if (inwards) c.ReverseOrientation();
                MeshEditor.Append(mesh, c);
                foreach (Similarity sim in Similarity.All().Where(sim => inwards || sim.IsRotated == false)) {
                    int n = MeshPostRepairCleanup.FindInvertedComponents(Invariance.Transformed(mesh, sim)).Count;
                    Assert.True(n == 0, $"inwards {inwards}, cavity at {min}, {sim.Name}: {n} flagged");
                }
            }
        }

        [Fact]
        public void EnclosingBoxes_SameAsAllPairs()
        {
            // random nested, overlapping, identical and equal-coordinate boxes on a coarse grid
            var rnd = new Random(3);
            for (int trial = 0; trial < 50; ++trial) {
                var boxes = new List<AxisAlignedBox3d>();
                int n = 1 + rnd.Next(60);
                for (int k = 0; k < n; ++k) {
                    if (k > 0 && rnd.Next(5) == 0) { boxes.Add(boxes[rnd.Next(k)]); continue; }
                    Func<int> c = () => rnd.Next(6);
                    int x0 = c(), y0 = c(), z0 = c();
                    boxes.Add(new AxisAlignedBox3d(new Vector3d(x0, y0, z0), new Vector3d(x0 + 1 + rnd.Next(4), y0 + 1 + rnd.Next(4), z0 + 1 + rnd.Next(4))));
                }
                var found = MeshPostRepairCleanup.enclosing_boxes(boxes);
                for (int i = 0; i < n; ++i) {
                    var expected = Enumerable.Range(0, n).Where(j => j != i && boxes[j].Contains(boxes[i])).ToList();
                    Assert.Equal(expected, found[i]);
                }
            }
        }

        [Fact]
        public void UnusedVertexFarAway_SmallTrianglesNotDegenerate()
        {
            // the degenerate area is relative to the triangles' bounds: an unused vertex 1e4 away made the triangles of
            // a sphere of radius 0.02 "degenerate", and the cleanup collapsed it
            DMesh3 mesh = Cube(Vector3d.Zero, 1);
            DMesh3 sphere = Sphere(0.02, new Vector3d(3, 0, 0));
            MeshEditor.Append(mesh, sphere);
            mesh.AppendVertex(new Vector3d(1e4, 1e4, 1e4));
            int n = mesh.TriangleCount;
            var cleanup = new MeshPostRepairCleanup(mesh);
            cleanup.Apply();
            Assert.Equal(0, cleanup.FixedDegenerate);
            Assert.Equal(n, mesh.TriangleCount);
            ResultChecks.AssertClosed(mesh);
        }
    }
}
