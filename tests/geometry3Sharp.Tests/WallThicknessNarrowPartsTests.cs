using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// MeshWallThickness.InscribedSphere where the ball of the inward ray sees a wall close to the point (ribs, steps and grooves of few large
    /// triangles), and the inputs that made a value depend on something else than the solid (#3930)
    /// </summary>
    public class WallThicknessNarrowPartsTests
    {
        // the closed solid of the filled cells between the planes, two triangles per side of a cell
        static DMesh3 Cells(double[] x, double[] y, double[] z, Func<double, double, double, bool> filled)
        {
            var mesh = new DMesh3();
            var ids = new Dictionary<Vector3i, int>();
            double[][] at = { x, y, z };
            Func<Vector3i, int> vertex = (i) => {
                if (ids.TryGetValue(i, out int v) == false)
                    ids[i] = v = mesh.AppendVertex(new Vector3d(x[i.x], y[i.y], z[i.z]));
                return v;
            };
            Func<Vector3i, bool> has = (i) => {
                for (int k = 0; k < 3; ++k)
                    if (i[k] < 0 || i[k] + 1 >= at[k].Length) return false;
                return filled((x[i.x] + x[i.x + 1]) / 2, (y[i.y] + y[i.y + 1]) / 2, (z[i.z] + z[i.z + 1]) / 2);
            };
            for (int i = 0; i + 1 < x.Length; ++i)
                for (int j = 0; j + 1 < y.Length; ++j)
                    for (int l = 0; l + 1 < z.Length; ++l) {
                        var c = new Vector3i(i, j, l);
                        if (has(c) == false) continue;
                        for (int k = 0; k < 3; ++k)
                            for (int side = 0; side < 2; ++side) {
                                var next = c;
                                next[k] += 2 * side - 1;
                                if (has(next)) continue;
                                Vector3i p = c, u = Vector3i.Zero, w = Vector3i.Zero;
                                p[k] += side;
                                u[(k + 1) % 3] = 1;
                                w[(k + 2) % 3] = 1;
                                int a = vertex(p), b = vertex(p + u), d = vertex(p + u + w), e = vertex(p + w);
                                if (side == 0) { int t = b; b = e; e = t; }
                                mesh.AppendTriangle(a, b, d);
                                mesh.AppendTriangle(a, d, e);
                            }
                    }
            Assert.True(mesh.IsClosed());
            Assert.True(Invariance.Volume(mesh) > 0);
            return mesh;
        }

        static DMesh3 Rib(double width, double height, double plate)
        {
            return Cells(new double[] { 0, 30, 30 + width, 80 }, new double[] { 0, 40 }, new[] { 0, plate, plate + height }, (x, y, z) => z < plate || (x > 30 && x < 30 + width));
        }

        // the thickest ball that touches p (outward normal n) from inside and holds no point of the solid's surface. Exact for walls along the axes: they are cut into
        // triangles, and on a triangle the point that limits the ball is searched on a fine grid that shrinks around the best one
        static double TrueBall(DMesh3 mesh, Vector3d p, Vector3d n) => TrueBall(mesh, p, n, out _);

        static double TrueBall(DMesh3 mesh, Vector3d p, Vector3d n, out Vector3d contact)
        {
            contact = p;
            double best = double.MaxValue;
            foreach (int tid in mesh.TriangleIndices()) {
                Vector3d a = Vector3d.Zero, b = Vector3d.Zero, c = Vector3d.Zero;
                mesh.GetTriVertices(tid, ref a, ref b, ref c);
                double u0 = 0.5, v0 = 0.5, size = 0.5;
                for (int round = 0; round < 40; ++round, size *= 0.6) {
                    double bu = u0, bv = v0, br = double.MaxValue;
                    for (int i = -4; i <= 4; ++i)
                        for (int j = -4; j <= 4; ++j) {
                            double u = MathUtil.Clamp(u0 + size * i / 4, 0.0, 1.0), v = MathUtil.Clamp(v0 + size * j / 4, 0.0, 1.0);
                            Vector3d w = a + u * ((1 - v) * (b - a) + v * (c - a)) - p;
                            double down = -n.Dot(w), r = down > 1e-9 ? w.LengthSquared / down : double.MaxValue;
                            if (r < br) { br = r; bu = u; bv = v; }
                        }
                    u0 = bu; v0 = bv;
                    if (br < best) { best = br; contact = a + u0 * ((1 - v0) * (b - a) + v0 * (c - a)); }
                }
            }
            return best;
        }

        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void InscribedSphere_OnARibOfLargeTriangles_IsTheRibNotTheSolidBelow(string frame)
        {
            Similarity s = Similarity.ByName(frame);
            DMesh3 mesh = Invariance.Transformed(Rib(2, 3, 10), s);
            Vector3d p = s.Apply(new Vector3d(31, 20, 13)), n = s.ApplyDirection(Vector3d.AxisZ);
            var w = new MeshWallThickness(mesh) { Method = MeshWallThickness.Methods.InscribedSphere };
            Assert.InRange(w.ThicknessAt(p, n) / s.Scale, 2 - 1e-5, 2 + 1e-5);
            // (the middle of the triangles of the rib's top is a third of its width away from the nearest side)
            Assert.True(w.Compute());
            foreach (int tid in mesh.TriangleIndices())
                if (mesh.GetTriNormal(tid).Dot(n) > 0.999 && Math.Abs((mesh.GetTriCentroid(tid) - p).Dot(n)) < 0.1 * s.Scale)
                    Assert.InRange(w.TriangleThickness[tid] / s.Scale, 4.0 / 3 - 1e-5, 4.0 / 3 + 1e-5);
        }

        // planes at the ends and between them, at most this far apart
        static double[] Planes(double most, params double[] ends)
        {
            var at = new List<double> { ends[0] };
            for (int i = 1; i < ends.Length; ++i) {
                int n = (int)Math.Ceiling((ends[i] - ends[i - 1]) / most - 1e-9);
                for (int k = 1; k <= n; ++k)
                    at.Add(ends[i - 1] + (ends[i] - ends[i - 1]) * k / n);
            }
            return at.ToArray();
        }

        [Theory]
        [InlineData(1, 3)]
        [InlineData(1, 5)]
        [InlineData(1.5, 4)]
        [InlineData(1.5, 8)]
        [InlineData(2, 5)]
        [InlineData(4, 8)]
        public void InscribedSphere_OnALowRib_DoesNotDependOnTheSizeOfItsTriangles(double height, double grid)
        {
            // the side of the rib is one row of triangles, which the first ball sees beside the point: of them only a part is a wall
            DMesh3 mesh = Cells(Planes(grid, 0, 29, 31, 60), Planes(grid, 0, 60), Planes(grid, 0, 10, 10 + height), (x, y, z) => z < 10 || (x > 29 && x < 31));
            var thickness = new MeshWallThickness(mesh) { Method = MeshWallThickness.Methods.InscribedSphere };
            for (double y = 20.13; y < 40; y += 0.37)
                Assert.Equal(2, thickness.ThicknessAt(new Vector3d(30, y, 10 + height), Vector3d.AxisZ), 9);
        }

        [Fact]
        public void InscribedSphere_OnANoisyPlate_IsNotTheSizeOfTheNoise()
        {
            // a plate of 12 with triangles of 2 whose corners are off by up to 0.4. Beside many points a small triangle is folded by more than the separation angle: it is no wall. Where
            // several of them make a dent, the value was low before large triangles counted too (156 of these points), and with all triangles counting 300 would be low
            DMesh3 mesh = Cells(Planes(2, 0, 80), Planes(2, 0, 80), Planes(2, 0, 12), (x, y, z) => true);
            var random = new Random(4);
            foreach (int vid in mesh.VertexIndices().ToList())
                mesh.SetVertex(vid, mesh.GetVertex(vid) + 0.4 * new Vector3d(random.NextDouble() - 0.5, random.NextDouble() - 0.5, 2 * random.NextDouble() - 1));
            var thickness = new MeshWallThickness(mesh) { Method = MeshWallThickness.Methods.InscribedSphere };
            int points = 0, low = 0;
            foreach (int tid in mesh.TriangleIndices()) {
                Vector3d p = mesh.GetTriCentroid(tid);
                if (p.x < 20 || p.x > 60 || p.y < 20 || p.y > 60)
                    continue;
                points++;
                if (thickness.ThicknessAt(p, mesh.GetTriNormal(tid)) < 0.7 * 12)
                    low++;
            }
            Assert.Equal(1600, points);
            Assert.InRange(low, 0, 170);
        }

        [Fact]
        public void InscribedSphere_OnARidgeWithSlantedSides_IsTheTrueBall()
        {
            // sides of 45 degrees below a top 2 wide, 1 high, in pieces of 10: larger than the radius of the first ball (5.5)
            DMesh3 mesh = Cells(Planes(100, 0, 27, 28, 30, 31, 60), Planes(10, 0, 60), new double[] { 0, 10, 11 }, (x, y, z) => z < 10 || (x > 27 && x < 31));
            foreach (int vid in mesh.VertexIndices().ToList()) {
                Vector3d v = mesh.GetVertex(vid);
                if (v.z == 11 && (v.x == 27 || v.x == 31))
                    mesh.SetVertex(vid, new Vector3d(v.x, v.y, 10.0));
            }
            // (the walls of the cells that are flat now have no area)
            foreach (int tid in mesh.TriangleIndices().ToList())
                if (mesh.GetTriArea(tid) == 0)
                    mesh.RemoveTriangle(tid, false);
            var thickness = new MeshWallThickness(mesh) { Method = MeshWallThickness.Methods.InscribedSphere };
            for (double y = 20.13; y < 40; y += 1.37) {
                var p = new Vector3d(29, y, 11);
                double expected = TrueBall(mesh, p, Vector3d.AxisZ);
                Assert.InRange(expected, 4.8, 4.9);         // 2 / tan(22.5 degrees)
                Assert.InRange(thickness.ThicknessAt(p, Vector3d.AxisZ) / expected, 1 - 1e-6, 1 + 1e-6);
            }
        }

        [Fact]
        public void InscribedSphere_OnARib_ScalesBitForBit_AndRepeats()
        {
            DMesh3 mesh = Rib(2, 3, 10);
            var w = new MeshWallThickness(mesh) { Method = MeshWallThickness.Methods.InscribedSphere };
            Assert.True(w.Compute());
            double[] first = (double[])w.TriangleThickness.Clone();
            Assert.True(w.Compute());
            Assert.Equal(first, w.TriangleThickness);
            bool before = gParallel.SerialOnThisThread;
            try {
                gParallel.SerialOnThisThread = true;
                Assert.True(w.Compute());
                Assert.Equal(first, w.TriangleThickness);
            } finally { gParallel.SerialOnThisThread = before; }
            foreach (Similarity s in new[] { Similarity.Pow2Small, Similarity.Pow2Large }) {
                var scaled = new MeshWallThickness(Invariance.Transformed(mesh, s)) { Method = MeshWallThickness.Methods.InscribedSphere };
                Assert.True(scaled.Compute());
                Assert.Equal(first.Select(t => t * s.Scale), scaled.TriangleThickness);
            }
        }

        [Fact]
        public void InscribedSphere_OnRibsStepsAndGrooves_IsTheTrueBall()
        {
            var r = new Random(7);
            for (int k = 0; k < 30; ++k) {
                double plate = 5 + 10 * r.NextDouble(), width = plate * (0.2 + 0.5 * r.NextDouble()), height = width * (0.6 + r.NextDouble()), from = 20 + 20 * r.NextDouble();
                double far = k % 3 == 1 ? 90 : from + width;
                DMesh3 mesh = k % 3 == 2
                    ? Cells(new[] { 0, from, far, 90 }, new double[] { 0, 40 }, new[] { 0, height, plate + height }, (x, y, z) => z > height || x < from || x > far)
                    : Cells(k % 3 == 1 ? new[] { 0, from, 90 } : new[] { 0, from, far, 90 }, new double[] { 0, 40 }, new[] { 0, plate, plate + height }, (x, y, z) => z < plate || (x > from && x < far));
                var w = new MeshWallThickness(mesh) { Method = MeshWallThickness.Methods.InscribedSphere, ComputeVertices = false };
                Assert.True(w.Compute());
                foreach (int tid in mesh.TriangleIndices()) {
                    double t = TrueBall(mesh, mesh.GetTriCentroid(tid), mesh.GetTriNormal(tid));
                    Assert.True(Math.Abs(w.TriangleThickness[tid] - t) < 1e-3 * t, $"case {k}, triangle {tid}: {w.TriangleThickness[tid]}, true {t}");
                }
            }
        }

        [Theory]
        [InlineData(16, 45)]
        [InlineData(20, 36)]
        [InlineData(40, 36)]
        public void InscribedSphere_OnTheFacetsOfACylinder_PassesOverTheNextFacets(int slices, double firstWall)
        {
            // the next facets are long triangles that fold by less than SeparationAngle: no wall, although the ball cuts them. It stops at the first facet that folds by
            // more (firstWall degrees): at a distance o from the middle of a facet its radius is the one of the facets' middles less o * cot(half of that angle)
            DMesh3 mesh = new CappedCylinderGenerator { BaseRadius = 2, TopRadius = 2, Height = 30, Slices = slices }.Generate().MakeDMesh();
            var w = new MeshWallThickness(mesh) { Method = MeshWallThickness.Methods.InscribedSphere };
            Assert.True(w.Compute());
            double o = 4 * Math.Sin(Math.PI / slices) / 6, expected = 2 * (2 * Math.Cos(Math.PI / slices) - o / Math.Tan(firstWall / 2 * MathUtil.Deg2Rad));
            int count = 0;
            foreach (int tid in mesh.TriangleIndices()) {
                Vector3d p = mesh.GetTriCentroid(tid);
                if (Math.Abs(mesh.GetTriNormal(tid).y) > 0.5 || p.y < 3 || p.y > 27)
                    continue;
                count++;
                Assert.InRange(w.TriangleThickness[tid], expected - 1e-5, expected + 1e-5);
            }
            Assert.Equal(2 * slices, count);
            // near the edge of a facet the ball cuts the next ones deeper
            Vector3d n = new Vector3d(Math.Cos(Math.PI / slices), 0, Math.Sin(Math.PI / slices)), along = new Vector3d(-n.z, 0, n.x);
            foreach (double part in new[] { 0.5, 0.8, 0.95 }) {
                o = part * 2 * Math.Sin(Math.PI / slices);
                expected = 2 * (2 * Math.Cos(Math.PI / slices) - o / Math.Tan(firstWall / 2 * MathUtil.Deg2Rad));
                Assert.InRange(w.ThicknessAt(2 * Math.Cos(Math.PI / slices) * n + o * along + 15 * Vector3d.AxisY, n), expected - 1e-5, expected + 1e-5);
            }
        }

        [Theory]
        [InlineData(3, 0.2)]
        [InlineData(2, 0.2)]
        [InlineData(1, 0.5)]
        public void InscribedSphere_OnALowBoss_IsNotBelowTheTrueBall(double width, double height)
        {
            // (its sides are low: they do not reach out of the cone around the point, only the lines of their edges do)
            DMesh3 mesh = Cells(new[] { 0, 20, 20 + width, 50 }, new[] { 0, 20, 20 + width, 50 }, new[] { 0, 10, 10 + height }, (x, y, z) => z < 10 || (x > 20 && x < 20 + width && y > 20 && y < 20 + width));
            var w = new MeshWallThickness(mesh) { Method = MeshWallThickness.Methods.InscribedSphere };
            Vector3d p = new Vector3d(20 + width / 2, 20 + width / 2, 10 + height);
            Assert.InRange(w.ThicknessAt(p, Vector3d.AxisZ), TrueBall(mesh, p, Vector3d.AxisZ) - 1e-6, 10 + height + 1e-9);
        }

        // a block of 40 x 40 x 20 with a slit under a slanted roof: its roof falls along x from roof by slope per unit, from x0 to x1, half as wide as half
        static DMesh3 Slit(double x0, double x1, double half, double roof, double slope, double high)
        {
            DMesh3 mesh = Cells(new double[] { 0, 40 }, new double[] { 0, 40 }, new double[] { 0, 20 }, (x, y, z) => true);
            DMesh3 slit = Cells(new[] { x0, x1 }, new[] { 20 - half, 20 + half }, new double[] { 0, 1 }, (x, y, z) => true);
            foreach (int vid in slit.VertexIndices()) {
                Vector3d v = slit.GetVertex(vid);
                slit.SetVertex(vid, new Vector3d(v.x, v.y, roof - slope * (v.x - x0) - (1 - v.z) * high));
            }
            slit.ReverseOrientation();
            MeshEditor.Append(mesh, slit);
            return mesh;
        }

        [Fact]
        public void InscribedSphere_WithASeparationAngleOf90_MeetsSlitsBesideThePoint()
        {
            // (there the cone is a plane through the ball's centre; its crossings with the slit's edges were rounding)
            Vector3d p = new Vector3d(20, 20, 20);
            var r = new Random(90);
            int met = 0;
            for (int k = 0; k < 60; ++k) {
                DMesh3 mesh = Slit(20.5 + 2 * r.NextDouble(), 28 + 8 * r.NextDouble(), 2 + 6 * r.NextDouble(), 8 + 6 * r.NextDouble(), 0.8 * r.NextDouble(), 0.05 + 2 * r.NextDouble());
                double t = TrueBall(mesh, p, Vector3d.AxisZ, out Vector3d contact);
                if (contact.z > 9.99)          // (not below the centre of the first ball)
                    continue;
                met++;
                foreach (double tilt in new[] { 0, 17, 40 }) {
                    Matrix3d turn = Matrix3d.AxisAngleD(new Vector3d(1, 2, 3).Normalized, tilt);
                    DMesh3 turned = new DMesh3(mesh);
                    MeshTransforms.PerVertexTransform(turned, (v) => turn * v);
                    double got = new MeshWallThickness(turned) { Method = MeshWallThickness.Methods.InscribedSphere, SeparationAngle = 90 }.ThicknessAt(turn * p, turn * Vector3d.AxisZ);
                    Assert.True(Math.Abs(got - t) < 1e-3 * t, $"case {k}, tilt {tilt}: {got}, true {t}");
                }
            }
            Assert.InRange(met, 10, 60);
        }

        [Fact]
        public void InscribedSphere_OfVerySmallRibs_ScalesBitForBit()
        {
            // (edges of some 1e-17: a unit normal with a fixed lower limit is zero there)
            var r = new Random(56);
            for (int k = 0; k < 40; ++k) {
                DMesh3 mesh = Rib(k == 0 ? 9.341 : 1 + 9 * r.NextDouble(), k == 0 ? 1.082 : 0.5 + 3 * r.NextDouble(), 10);
                var w = new MeshWallThickness(mesh) { Method = MeshWallThickness.Methods.InscribedSphere, ComputeVertices = false };
                DMesh3 small = new DMesh3(mesh);
                double s = Math.Pow(2, -56);
                foreach (int vid in small.VertexIndices())
                    small.SetVertex(vid, s * small.GetVertex(vid));
                var ws = new MeshWallThickness(small) { Method = MeshWallThickness.Methods.InscribedSphere, ComputeVertices = false };
                Assert.True(w.Compute() && ws.Compute());
                Assert.Equal(w.TriangleThickness.Select(t => t * s), ws.TriangleThickness);
            }
        }

        [Theory]
        [InlineData(2, 3, 13)]
        [InlineData(2, 5, 15)]
        [InlineData(2, 7, 2)]
        [InlineData(2, 20, 2)]
        public void InscribedSphere_OnAPin_HasTheDocumentedLimit(double width, double height, double expected)
        {
            DMesh3 mesh = Cells(new[] { 0, 20, 20 + width, 50 }, new[] { 0, 20, 20 + width, 50 }, new[] { 0, 10, 10 + height }, (x, y, z) => z < 10 || (x > 20 && x < 20 + width && y > 20 && y < 20 + width));
            var w = new MeshWallThickness(mesh) { Method = MeshWallThickness.Methods.InscribedSphere };
            Assert.InRange(w.ThicknessAt(new Vector3d(20 + width / 2, 20 + width / 2, 10 + height), Vector3d.AxisZ), expected * (1 - 1e-5), expected * (1 + 1e-5));
        }

        [Fact]
        public void InscribedSphere_BesideASlitUnderASlantedRoof_IsTheTrueBall()
        {
            // the point on the block's top is beside the slit, and the ball below it meets the slit's roof. In the first case it meets it in the middle of a triangle, not
            // at an edge (without that point: 16.76)
            Vector3d p = new Vector3d(20, 20, 20);
            var r = new Random(3930);
            for (int k = 0; k < 40; ++k) {
                DMesh3 mesh = k == 0 ? Slit(21.934, 33.589, 5.310, 18.956, 0.328, 0.077)
                    : Slit(20.5 + 3 * r.NextDouble(), 28 + 8 * r.NextDouble(), 2 + 6 * r.NextDouble(), 14 + 5 * r.NextDouble(), 0.5 * r.NextDouble() - 0.1, 0.05 + 2 * r.NextDouble());
                double t = TrueBall(mesh, p, Vector3d.AxisZ);
                var w = new MeshWallThickness(mesh) { Method = MeshWallThickness.Methods.InscribedSphere };
                if (k == 0)
                    Assert.InRange(t, 4.45, 4.47);
                Assert.True(Math.Abs(w.ThicknessAt(p, Vector3d.AxisZ) - t) < 1e-3 * t, $"case {k}: {w.ThicknessAt(p, Vector3d.AxisZ)}, true {t}");
            }
        }

        [Theory]
        [InlineData(60)]
        [InlineData(90)]
        public void InscribedSphere_WithOtherSeparationAngles_StopsAtTheSidesOfARib(double angle)
        {
            foreach (double tilt in new[] { 0, 17, 40, 73 }) {
                Matrix3d turn = Matrix3d.AxisAngleD(new Vector3d(1, 2, 3).Normalized, tilt);
                DMesh3 mesh = Rib(2, 20, 10);
                MeshTransforms.PerVertexTransform(mesh, (v) => turn * v);
                var w = new MeshWallThickness(mesh) { Method = MeshWallThickness.Methods.InscribedSphere, SeparationAngle = angle };
                foreach (double x in new[] { 30.3, 30.7, 31, 31.6 }) {
                    Vector3d p = turn * new Vector3d(x, 20, 30), n = turn * Vector3d.AxisZ;
                    double t = w.ThicknessAt(p, n), ball = 2 * Math.Min(x - 30, 32 - x);
                    // (the rib is so high that the first ball sees its sides at 90 degrees from p, where the last one touches them)
                    Assert.True(t > ball * (1 - 1e-5) && t < ball * (1 + 1e-3), $"tilt {tilt}, x {x}: {t}, not {ball}");
                }
                Assert.True(w.Compute());
                foreach (int tid in mesh.TriangleIndices())
                    Assert.True(w.TriangleThickness[tid] > TrueBall(mesh, mesh.GetTriCentroid(tid), mesh.GetTriNormal(tid)) * (1 - 1e-5));
            }
        }

        [Theory]
        [InlineData(100)]
        [InlineData(150)]
        public void InscribedSphere_WithASeparationAngleAbove90_DoesNotTakeAFaceNearThePointForAWall(double angle)
        {
            // a plate of 10 on a stem 4 wide and 20 high. The ball below the middle of the top is 30 thick (the sides of the stem fold by 90 degrees only, no wall here);
            // the plate's lower side is above its centre, in the half of the cone's extension that does not count
            DMesh3 mesh = Cells(new double[] { 0, 38, 42, 80 }, new double[] { 0, 80 }, new double[] { 0, 20, 30 }, (x, y, z) => z > 20 || (x > 38 && x < 42));
            var w = new MeshWallThickness(mesh) { Method = MeshWallThickness.Methods.InscribedSphere, SeparationAngle = angle };
            // (at y = 60 the diagonals of the stem's sides are at the height of the first centre, so that neither of their triangles is seen from it below the cone only)
            Assert.Equal(30, w.ThicknessAt(new Vector3d(40, 60, 30), Vector3d.AxisZ), 9);
        }

        [Fact]
        public void ManyPartsStoredInsideOut_AreTurnedByTheSignOfTheirVolume()
        {
            // (more parts than FindInvertedComponents looks at)
            var mesh = new DMesh3();
            for (int i = 0; i < 600; ++i)
                MeshEditor.Append(mesh, Cells(new double[] { 2 * i, 2 * i + 1 }, new double[] { 0, 1 }, new double[] { 0, 1 }, (x, y, z) => true));
            Assert.Null(MeshWallThickness.InvertedTriangles(mesh));
            mesh.ReverseOrientation();
            bool[] flip = MeshWallThickness.InvertedTriangles(mesh);
            Assert.True(flip != null && mesh.TriangleIndices().All(t => flip[t]));
        }

        [Fact]
        public void InscribedSphere_ATriangleWithoutArea_IsNoWall()
        {
            DMesh3 mesh = Cells(new double[] { 0, 10 }, new double[] { 0, 10 }, new double[] { 0, 10 }, (x, y, z) => true);
            mesh.AppendTriangle(mesh.AppendVertex(new Vector3d(4, 5, 6)), mesh.AppendVertex(new Vector3d(5, 5, 6)), mesh.AppendVertex(new Vector3d(6, 5, 6)));
            var w = new MeshWallThickness(mesh) { Method = MeshWallThickness.Methods.InscribedSphere };
            Assert.Equal(10, w.ThicknessAt(new Vector3d(5, 5, 0), -Vector3d.AxisZ), 9);
        }

        [Theory]
        [InlineData(1e3)]
        [InlineData(1e7)]
        [InlineData(1e12)]
        public void InscribedSphere_ALargeMaxDistance_ChangesNothing(double maxDistance)
        {
            DMesh3 mesh = Cells(new[] { 0, 1e-5 }, new[] { 0, 2e-6 }, new[] { 0, 1e-5 }, (x, y, z) => true);
            var plain = new MeshWallThickness(mesh) { Method = MeshWallThickness.Methods.InscribedSphere };
            var far = new MeshWallThickness(mesh) { Method = MeshWallThickness.Methods.InscribedSphere, MaxDistance = maxDistance };
            Vector3d p = new Vector3d(0, 1e-6, 5e-6);
            Assert.InRange(far.ThicknessAt(p, -Vector3d.AxisX), 2e-6 * (1 - 1e-6), 2e-6 * (1 + 1e-6));
            Assert.True(plain.Compute() && far.Compute());
            Assert.Equal(plain.TriangleThickness, far.TriangleThickness);
        }

        [Fact]
        public void PartsFarApart_AreNotReadAsInsideOut()
        {
            // (the terms of the volume are 1e10 times the volume of the slabs; its sign was rounding)
            int turned = 0;
            for (int k = 0; k < 20; ++k) {
                double at = 9999900.3 + 0.7 * k;
                DMesh3 mesh = Cells(new[] { 0.2, 51.1 }, new[] { 0.2, 51.1 }, new[] { 0.2, 0.3 }, (x, y, z) => true);
                DMesh3 other = new DMesh3(mesh);
                MeshTransforms.Translate(other, new Vector3d(at, at, at));
                MeshEditor.Append(mesh, other);
                Assert.Null(MeshWallThickness.InvertedTriangles(mesh));
                double volume = 0;
                Vector3d o = mesh.GetVertex(0);
                foreach (int tid in mesh.TriangleIndices()) {
                    Index3i t = mesh.GetTriangle(tid);
                    volume += (mesh.GetVertex(t.a) - o).Dot((mesh.GetVertex(t.b) - o).Cross(mesh.GetVertex(t.c) - o));
                }
                if (volume < 0) turned++;
                var w = new MeshWallThickness(mesh) { Method = MeshWallThickness.Methods.Ray, ComputeVertices = false };
                Assert.True(w.Compute());
                Assert.Equal(8, w.Statistics.Count);
                Assert.InRange(w.Statistics.Min, 0.0999, 0.1001);
                Assert.InRange(w.Statistics.Max, 0.0999, 0.1001);
                // the same parts stored inside out are still turned as a whole
                mesh.ReverseOrientation();
                bool[] flip = MeshWallThickness.InvertedTriangles(mesh);
                Assert.True(flip != null && mesh.TriangleIndices().All(t => flip[t]));
                // only the larger one stored inside out: it is turned and the other one is not
                DMesh3 small = Cells(new[] { 0.2, 51.1 }, new[] { 0.2, 51.1 }, new[] { 0.2, 0.3 }, (x, y, z) => true);
                DMesh3 large = Cells(new[] { 0.2, 51.1 }, new[] { 0.2, 51.1 }, new[] { 0.2, 0.5 }, (x, y, z) => true);
                MeshTransforms.Translate(large, new Vector3d(at, at, at));
                large.ReverseOrientation();
                int first = small.MaxTriangleID;
                MeshEditor.Append(small, large);
                flip = MeshWallThickness.InvertedTriangles(small);
                Assert.True(flip != null && small.TriangleIndices().All(t => flip[t] == (t >= first)));
            }
            Assert.InRange(turned, 1, 20);
        }

        [Fact]
        public void Reuse_AfterTheMeshMovedFarAway_KeepsNoOldTree()
        {
            DMesh3 mesh = Cells(new double[] { 0, 1 }, new double[] { 0, 1 }, new double[] { 0, 1 }, (x, y, z) => true);
            var w = new MeshWallThickness(mesh) { Method = MeshWallThickness.Methods.Ray };
            Assert.True(w.Compute());
            Assert.True(w.Spatial.IsValid);
            foreach (double at in new[] { 1e5, -1e5 }) {
                MeshTransforms.Translate(mesh, new Vector3d(at, 0, 0));
                Assert.True(w.Compute());
                Assert.True(w.Spatial == null || w.Spatial.IsValid);
                Assert.InRange(w.Statistics.Max, 1 - 1e-9, 1 + 1e-9);
            }
            Assert.NotNull(w.Spatial);
        }

        [Fact]
        public void Deviation_OrientInvertedParts_CanBeChangedBetweenQueries()
        {
            DMesh3 mesh = Cells(new double[] { 0, 1 }, new double[] { 0, 1 }, new double[] { 0, 1 }, (x, y, z) => true);
            mesh.ReverseOrientation();
            var d = new MeshDeviation(mesh, mesh) { Sign = MeshDeviation.Signs.PseudoNormal };
            Vector3d p = new Vector3d(2, 0.5, 0.5);
            foreach (bool orient in new[] { true, false, true }) {
                d.OrientInvertedParts = orient;
                Assert.Equal(orient ? 1 : -1, d.SignedDistance(p, out _, out _), 12);
            }
        }
    }
}
