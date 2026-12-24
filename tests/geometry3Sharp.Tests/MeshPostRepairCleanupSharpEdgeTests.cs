using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// The edge of a wedge thinner than 180 - FoldAngleDeg degrees is no folded triangle: MeshPostRepairCleanup took it for one and flipped it, which cut the
    /// wedge off and left a small wall (up to 0.33 m on mine terrain), reported as clean by MeshRobustRepair
    /// </summary>
    public class MeshPostRepairCleanupSharpEdgeTests
    {
        // a body that runs out into a thin wedge at x = 0. teeth: how far the points of its edge stand back in turn (0: a straight edge)
        static DMesh3 Wedge(double height, double teeth, Random rnd)
        {
            const int n = 8;
            var m = new DMesh3();
            int[,] top = new int[n + 1, n + 1], bottom = new int[n + 1, n + 1];
            for (int i = 0; i <= n; ++i)
                for (int j = 0; j <= n; ++j) {
                    double x = (i == 0 ? 0 : i - 0.7) + teeth * ((j * 7) % 3), z = 0.05 * x + 0.02 * j;
                    bottom[i, j] = m.AppendVertex(new Vector3d(x, j, z));
                    top[i, j] = i == 0 ? bottom[i, j] : m.AppendVertex(new Vector3d(x, j, z + height + (i - 1) * 0.05 + (i > 1 ? 0.01 * rnd.Next(3) : 0)));
                }
            void triangle(int a, int b, int c) { if (a != b && b != c && a != c) m.AppendTriangle(a, b, c); }
            void quad(int a, int b, int c, int d) { triangle(a, b, c); triangle(a, c, d); }
            for (int i = 0; i < n; ++i)
                for (int j = 0; j < n; ++j) {
                    quad(top[i, j], top[i + 1, j], top[i + 1, j + 1], top[i, j + 1]);
                    quad(bottom[i, j], bottom[i, j + 1], bottom[i + 1, j + 1], bottom[i + 1, j]);
                }
            for (int i = 0; i < n; ++i) {
                quad(bottom[i, 0], bottom[i + 1, 0], top[i + 1, 0], top[i, 0]);
                quad(bottom[i, n], top[i, n], top[i + 1, n], bottom[i + 1, n]);
                quad(bottom[n, i], bottom[n, i + 1], top[n, i + 1], top[n, i]);
            }
            Assert.Equal("", MeshRobustRepair.NotCleanReason(m));
            return m;
        }

        // the triangles as sorted corners, so that ids do not count
        static List<string> Surface(DMesh3 m)
        {
            return m.TriangleIndices().Select(t => {
                Index3i v = m.GetTriangle(t);
                string[] p = { m.GetVertex(v.a).ToString("R"), m.GetVertex(v.b).ToString("R"), m.GetVertex(v.c).ToString("R") };
                int s = Array.IndexOf(p, p.OrderBy(x => x, StringComparer.Ordinal).First());
                return p[s] + " | " + p[(s + 1) % 3] + " | " + p[(s + 2) % 3];
            }).OrderBy(s => s, StringComparer.Ordinal).ToList();
        }

        static int Folds(DMesh3 m)
        {
            return m.EdgeIndices().Count(e => { Index2i t = m.GetEdgeT(e); return m.GetTriNormal(t.a).Dot(m.GetTriNormal(t.b)) < Math.Cos(175 * MathUtil.Deg2Rad); });
        }

        /// <summary> the edge of a wedge, and with the triangles turned round that of a gap, is not touched; compute twice on one instance </summary>
        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void TheEdgeOfAThinWedge_Stays(string frame)
        {
            foreach (double teeth in new[] { 0, 0.2, 0.4 })
                foreach (bool gap in new[] { false, true }) {
                    DMesh3 m = Invariance.Transformed(Wedge(0.01, teeth, new Random(3)), Similarity.ByName(frame));
                    if (gap) m.ReverseOrientation();
                    Assert.True(Folds(m) >= 8);
                    List<string> before = Surface(m);
                    var cleanup = new MeshPostRepairCleanup(m) { ReferenceDiagonal = m.CachedBounds.DiagonalLength };
                    for (int k = 0; k < 2; ++k) {
                        cleanup.Apply();
                        Assert.Equal(0, cleanup.FixedFolds);
                    }
                    if (gap)
                        continue;       // (a closed body that is inside out is turned by the cleanup)
                    Assert.Equal(before, Surface(m));
                }
        }

        /// <summary> triangles of a body with a wedge turned over: they are turned back, and the wedge is whole </summary>
        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void ARepairedBody_KeepsItsWedge(string frame)
        {
            foreach (int seed in new[] { 0, 5 }) {
                var rnd = new Random(seed);
                DMesh3 good = Invariance.Transformed(Wedge(0.016, 0.2, rnd), Similarity.ByName(frame)), input = new DMesh3();
                foreach (int v in good.VertexIndices())
                    input.AppendVertex(good.GetVertex(v));
                foreach (int t in good.TriangleIndices()) {
                    Index3i q = good.GetTriangle(t);
                    if (rnd.Next(20) == 0) q = new Index3i(q.a, q.c, q.b);
                    if (input.AppendTriangle(q) < 0)
                        input.AppendTriangle(input.AppendVertex(input.GetVertex(q.a)), input.AppendVertex(input.GetVertex(q.b)), input.AppendVertex(input.GetVertex(q.c)));
                }
                var repair = new MeshRobustRepair(input);
                Assert.True(repair.Apply(), repair.ResultReason);
                Assert.Equal("", MeshRobustRepair.NotCleanReason(repair.Mesh));
                Assert.Equal(Surface(good), Surface(repair.Mesh));
            }
        }

        /// <summary> a triangle turned over in a surface has two folds that vanish together: its edge is flipped, however thick the fold </summary>
        [Theory]
        [InlineData(1e-9)]
        [InlineData(0.001)]
        [InlineData(0.01)]
        public void ASurfaceThatRunsForthBackAndForth_IsUnfolded(double thick)
        {
            foreach (Similarity sim in Similarity.All()) {
                var m = new DMesh3();
                int a = m.AppendVertex(new Vector3d(0, 0, 0)), b = m.AppendVertex(new Vector3d(1, 0, 0)), c = m.AppendVertex(new Vector3d(0.5, 0.2, thick)), d = m.AppendVertex(new Vector3d(0.5, 1, 0));
                m.AppendTriangle(a, c, b);
                m.AppendTriangle(a, b, d);
                m.AppendTriangle(b, c, m.AppendVertex(new Vector3d(0.7, -0.5, 6 * thick)));
                m = Invariance.Transformed(m, sim);
                var cleanup = new MeshPostRepairCleanup(m);
                cleanup.Apply();
                Assert.Equal(1, cleanup.FixedFolds);
                Assert.Equal(DMesh3.InvalidID, m.FindEdge(a, b));
                Assert.NotEqual(DMesh3.InvalidID, m.FindEdge(c, d));
                Assert.Equal(0, m.EdgeIndices().Count(e => m.IsBoundaryEdge(e) == false && m.GetTriNormal(m.GetEdgeT(e).a).Dot(m.GetTriNormal(m.GetEdgeT(e).b)) < 0));
            }
        }

        /// <summary> two triangles that lie on each other within the resolution of the cleanup bend neither way and are flipped as before </summary>
        [Fact]
        public void AFlatFold_IsUnfolded_AndAThickOneIsAWedge()
        {
            foreach (double thick in new[] { 0, 1e-8, 1e-6, 1e-3 }) {
                var m = new DMesh3();
                int a = m.AppendVertex(new Vector3d(0, 0, 0)), b = m.AppendVertex(new Vector3d(1, 0, 0)), c = m.AppendVertex(new Vector3d(0.5, 0.2, thick)), d = m.AppendVertex(new Vector3d(0.5, 1, 0));
                m.AppendTriangle(a, c, b);
                m.AppendTriangle(a, b, d);
                var cleanup = new MeshPostRepairCleanup(m);
                cleanup.Apply();
                Assert.Equal(thick < 1e-5 ? 1 : 0, cleanup.FixedFolds);
            }
        }

        // the solid of #3724: beside its thin wedge lies an exact right angle, which rounding turns by 1e-16 more than 90 degrees
        static DMesh3 WedgeBesideARightAngle()
        {
            double[] v = {
                39999.75891496958, -2999.2987851567914, 119.18727065900981, 40000.77708748581, -3000.3382380708204, 119.29851352345366, 39999.94990518837, -3001.0891441577087, 119.85300087240566,
                39998.931732672136, -3000.0496912436797, 119.7417580079618, 40000.05009481163, -2998.9108558422913, 120.14699912759434, 40001.068267327864, -2999.9503087563203, 120.2582419920382,
                40000.24108503042, -3000.7012148432086, 120.81272934099019, 40000.38434955661, -3000.6051946542093, 120.39868446640779, 40000.30837943215, -3000.6817449369123, 120.37873063249654,
                39999.22291251419, -2999.6617619291796, 120.70148647654634, 39999.96513068401, -3000.178019919462, 120.17241036236753, 39999.789351875836, -3000.348329070966, 120.2818523493338,
                40000.21627816026, -3000.7769102177, 120.3006139056655, 40000.01568741076, -3000.1201623567, 120.34364696099857, 40000.392056968434, -3000.6066010661957, 120.19117191869923,
                40000.44261369519, -3000.548743503434, 120.36240851733027, 40000.23353798126, -3000.757157926744, 120.35907324886931, 39999.83990860259, -3000.2904715082045, 120.45308894796484,
                40000.26352548445, -3000.715730424391, 120.47170507042472 };
            int[] t = {
                0,1,2, 0,3,4, 0,4,5, 0,2,3, 0,5,1, 1,5,6, 1,7,8, 1,8,2, 1,6,7, 3,2,9, 3,9,4, 4,9,5, 10,11,12, 10,13,11, 10,14,15, 10,12,14, 10,15,13, 2,8,16, 2,16,6, 2,6,9, 5,9,6, 11,13,17,
                11,17,12, 13,15,17, 14,12,8, 14,7,15, 14,8,7, 17,15,7, 17,7,18, 17,16,12, 17,18,16, 12,16,8, 7,6,18, 16,18,6 };
            var m = new DMesh3();
            for (int i = 0; i < v.Length; i += 3) m.AppendVertex(new Vector3d(v[i], v[i + 1], v[i + 2]));
            for (int i = 0; i < t.Length; i += 3) m.AppendTriangle(t[i], t[i + 1], t[i + 2]);
            return m;
        }

        static double Rand(Random r) { return 2 * r.NextDouble() - 1; }

        static Quaterniond Turn(Random r, double angleDeg) { return new Quaterniond(new Vector3d(Rand(r), Rand(r), Rand(r)).Normalized, angleDeg); }

        // a box with one to three others cut away or added, some turned by a few degrees: thin wedges, thin gaps, right angles and blunt notches side by side
        static DMesh3 BoxesTurnedAFewDegrees(int seed)
        {
            var r = new Random(seed);
            DMesh3 box(Vector3d centre, Vector3d half, Quaterniond q)
            {
                DMesh3 b = new TrivialBox3Generator { Box = new Box3d(Vector3d.Zero, Vector3d.One), NoSharedVertices = false }.Generate().MakeDMesh();
                foreach (int v in b.VertexIndices()) b.SetVertex(v, centre + q * (b.GetVertex(v) * half));
                return b;
            }
            DMesh3 m = box(Vector3d.Zero, Vector3d.One, Quaterniond.Identity);
            for (int k = 1 + r.Next(3); k > 0; --k) {
                var c = new Vector3d(Rand(r), Rand(r), Rand(r));
                var half = new Vector3d(0.15 + r.NextDouble(), 0.15 + r.NextDouble(), 0.15 + r.NextDouble());
                if (r.Next(2) == 0) {       // (it reaches just into the box)
                    int axis = r.Next(3);
                    c[axis] = (2 * r.Next(2) - 1) * (1 + half[axis] - 0.03 * r.NextDouble());
                }
                Quaterniond q = r.Next(3) == 0 ? Quaterniond.Identity : Turn(r, 4.5 * r.NextDouble());
                var cut = new ExactMeshBoolean(m, box(c, half, q), r.Next(4) == 0 ? ExactMeshBoolean.Operations.Union : ExactMeshBoolean.Operations.Difference);
                Assert.True(cut.Compute());
                m = new DMesh3(cut.Result, true);
            }
            return m;
        }

        /// <summary> what lies beside a thin wedge (an exact right angle, a blunt notch, a thin gap) does not make its edge a fault (#3724) </summary>
        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void AWedgeBesideANotch_Stays(string frame)
        {
            DMesh3 m = Invariance.Transformed(WedgeBesideARightAngle(), Similarity.ByName(frame));
            Assert.Equal("", MeshRobustRepair.NotCleanReason(m));
            Assert.True(Folds(m) >= 1);
            List<string> before = Surface(m);
            var cleanup = new MeshPostRepairCleanup(m);
            for (int k = 0; k < 2; ++k) {
                cleanup.Apply();
                Assert.Equal(0, cleanup.FixedFolds);
            }
            Assert.Equal(before, Surface(m));
        }

        // a thin slit into the vertical edge of a box, or a thin shelf across its inner corner; lean: how far the walls lean against the slit (1: by 45 degrees).
        // The tip of the slit is one edge with one triangle on each side, and all four others meet the walls
        static DMesh3 AcrossACorner(bool shelf, double lean, Random r)
        {
            DMesh3 box(Vector3d half) { return new TrivialBox3Generator { Box = new Box3d(Vector3d.Zero, half), NoSharedVertices = false }.Generate().MakeDMesh(); }
            DMesh3 body = box(Vector3d.One);
            if (shelf) {
                DMesh3 corner = box(new Vector3d(1, 1, 2));
                MeshTransforms.Translate(corner, new Vector3d(1, 1, 0));
                var notch = new ExactMeshBoolean(body, corner, ExactMeshBoolean.Operations.Difference);
                Assert.True(notch.Compute());
                body = new DMesh3(notch.Result, true);
            }
            double c = shelf ? 0 : 1, s = shelf ? 1 : -1, h = r.Next(2, 9) / 1024.0, d = r.Next(400, 900) / 1024.0, e = r.Next(400, 900) / 1024.0;       // (exact, so that the slit begins on the walls)
            var slit = new DMesh3();
            slit.AppendVertex(new Vector3d(c + s * d, c, 0));
            slit.AppendVertex(new Vector3d(c, c + s * e, 0));
            slit.AppendVertex(new Vector3d(c, c, h));
            slit.AppendVertex(new Vector3d(c, c, -h));
            slit.AppendTriangle(0, 1, 2); slit.AppendTriangle(1, 0, 3); slit.AppendTriangle(0, 2, 3); slit.AppendTriangle(2, 1, 3);
            foreach (DMesh3 m in new[] { body, slit })
                foreach (int v in m.VertexIndices()) {
                    Vector3d p = m.GetVertex(v);
                    m.SetVertex(v, new Vector3d(p.x + lean * p.z, p.y + lean * p.z, p.z));
                }
            var cut = new ExactMeshBoolean(body, slit, shelf ? ExactMeshBoolean.Operations.Union : ExactMeshBoolean.Operations.Difference);
            Assert.True(cut.Compute());
            var result = new DMesh3(cut.Result, true);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(result));
            Assert.True(Folds(result) >= 1);
            return result;
        }

        /// <summary> a slit across a corner loses more turn by a flip than a turned triangle (its tip and four right angles), but has no second fold </summary>
        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void AThinSlitAcrossACorner_Stays(string frame)
        {
            var r = new Random(5);
            foreach (bool shelf in new[] { false, true })
                foreach (double lean in new[] { 0, 0.25, 0.5, 1 })
                    for (int k = 0; k < 4; ++k) {
                        DMesh3 m = Invariance.Transformed(AcrossACorner(shelf, lean, r), Similarity.ByName(frame));
                        List<string> before = Surface(m);
                        var cleanup = new MeshPostRepairCleanup(m);
                        cleanup.Apply();
                        Assert.True(cleanup.FixedFolds == 0, "shelf " + shelf + ", lean " + lean);
                        Assert.Equal(before, Surface(m));
                    }
        }

        /// <summary> a box with such a slit that lacks a triangle elsewhere: the repair closes the hole and keeps the slit </summary>
        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void ARepairedBox_KeepsItsSlit(bool shelf)
        {
            var r = new Random(7);
            for (int k = 0; k < 5; ++k) {
                DMesh3 good = AcrossACorner(shelf, 0, r), input = new DMesh3(good);
                input.RemoveTriangle(input.TriangleIndices().First(t => input.GetTriNormal(t).x < -0.9), false);
                var repair = new MeshRobustRepair(input);
                Assert.True(repair.Apply(), repair.ResultReason);
                Assert.Equal("", MeshRobustRepair.NotCleanReason(repair.Mesh));
                double volume(DMesh3 m) { return MeshMeasurements.VolumeArea(m, m.TriangleIndices(), m.GetVertex).x; }
                Assert.Equal(volume(good), volume(repair.Mesh), 9);
                Assert.True(Folds(repair.Mesh) >= 1);
            }
        }

        /// <summary> undamaged solids with thin wedges: none of their edges is flipped as a fold </summary>
        [Fact]
        public void UndamagedSolids_KeepTheirWedges()
        {
            int nThin = 0;
            // (the last ones have a blunt notch or a thin gap beside the wedge, turned well beyond 90 degrees)
            foreach (int seed in Enumerable.Range(0, 400).Concat(new[] { 4259, 4642, 5982, 7209, 8072, 13339 })) {
                DMesh3 m = BoxesTurnedAFewDegrees(seed);
                if (m.TriangleCount == 0 || Folds(m) == 0 || MeshRobustRepair.NotCleanReason(m) != "")
                    continue;
                nThin++;
                var cleanup = new MeshPostRepairCleanup(m);
                cleanup.Apply();
                Assert.True(cleanup.FixedFolds == 0, "seed " + seed);
            }
            Assert.True(nThin >= 50, nThin + " solids with a thin wedge");
        }

        /// <summary> on a curved surface the folds round a turned triangle can all bend the same way, like those of a wedge: it is turned back </summary>
        [Fact]
        public void ATurnedTriangleOfASphere_IsUnfolded()
        {
            int nHealed = 0, nLeft = 0;
            for (int seed = 0; seed < 200; ++seed) {
                var r = new Random(seed);
                DMesh3 m = new Sphere3Generator_NormalizedCube { Radius = 1, EdgeVertices = 5 + r.Next(10), NoSharedVertices = false }.Generate().MakeDMesh();
                // a corner is pushed across the opposite edge of one of its triangles
                int v = r.Next(m.VertexCount), t = m.VtxTrianglesItr(v).First(), e = m.GetTriEdges(t).array.First(x => m.GetEdgeV(x).a != v && m.GetEdgeV(x).b != v);
                Vector3d p = m.GetVertex(v), a = m.GetEdgePoint(e, 0.3 + 0.4 * r.NextDouble());
                m.SetVertex(v, p + (1.05 + 0.2 * r.NextDouble()) * (a - p));
                if (Folds(m) == 0)
                    continue;
                var cleanup = new MeshPostRepairCleanup(m);
                cleanup.Apply();
                if (Folds(m) > 0) nLeft++; else nHealed++;
            }
            // (where the corner is pushed far, a flip alone does not take all folds away)
            Assert.True(nHealed >= 170 && nLeft <= 20, nHealed + " healed, " + nLeft + " left");
        }
    }
}
