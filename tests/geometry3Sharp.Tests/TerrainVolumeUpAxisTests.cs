using System;
using System.Collections.Generic;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// TerrainVolumeDifference.UpAxis (issue 2702): Y-up and X-up inputs need no swizzled copy, and a dug pit with vertical walls is a valid
    /// height field with the exact volume.
    /// </summary>
    public class TerrainVolumeUpAxisTests
    {
        // an n x n stepped terrain over [0,n]^2 (up = height axis, the two others the plan): cell (i,j) is flat at height h(i,j); between cells of different
        // height a vertical wall (two triangles, zero plan area) is added if walls is true. The plan coordinates are (p, q), the height u.
        static DMesh3 Stepped(int n, Func<int, int, double> h, TerrainUpAxis up, bool walls, double scale = 1)
        {
            var mesh = new DMesh3();
            Vector3d P(double p, double q, double u)
            {
                p *= scale; q *= scale; u *= scale;
                // inverse of the cyclic permutation of TerrainVolumeDifference: Z up: (p, q, u); Y up: (q, u, p); X up: (u, p, q)
                return up == TerrainUpAxis.Z ? new Vector3d(p, q, u) : up == TerrainUpAxis.Y ? new Vector3d(q, u, p) : new Vector3d(u, p, q);
            }
            for (int j = 0; j < n; ++j)
                for (int i = 0; i < n; ++i) {
                    double u = h(i, j);
                    int a = mesh.AppendVertex(P(i, j, u)), b = mesh.AppendVertex(P(i + 1, j, u)), c = mesh.AppendVertex(P(i + 1, j + 1, u)), d = mesh.AppendVertex(P(i, j + 1, u));
                    mesh.AppendTriangle(a, b, c); mesh.AppendTriangle(a, c, d);
                    if (!walls) continue;
                    if (i + 1 < n && h(i + 1, j) != u) Wall(mesh, P(i + 1, j, u), P(i + 1, j + 1, u), P(i + 1, j, h(i + 1, j)), P(i + 1, j + 1, h(i + 1, j)));
                    if (j + 1 < n && h(i, j + 1) != u) Wall(mesh, P(i, j + 1, u), P(i + 1, j + 1, u), P(i, j + 1, h(i, j + 1)), P(i + 1, j + 1, h(i, j + 1)));
                }
            return mesh;
        }

        static void Wall(DMesh3 m, Vector3d a, Vector3d b, Vector3d c, Vector3d d)
        {
            int ia = m.AppendVertex(a), ib = m.AppendVertex(b), ic = m.AppendVertex(c), id = m.AppendVertex(d);
            m.AppendTriangle(ia, ib, id); m.AppendTriangle(ia, id, ic);
        }

        // pit of 4 x 4 cells and depth 2 in a 10 x 10 terrain: exact cut volume 32
        static double Pit(int i, int j) { return (i >= 2 && i < 6 && j >= 2 && j < 6) ? -2 : 0; }
        static double Flat(int i, int j) { return 0; }

        static TerrainVolumeDifference Run(TerrainUpAxis up, bool walls, double scale = 1)
        {
            var v = new TerrainVolumeDifference(Stepped(10, Flat, up, false, scale), Stepped(10, Pit, up, walls, scale)) { UpAxis = up };
            Assert.True(v.Compute(), up + " walls " + walls + " overlaps " + v.BeforeOverlaps + "/" + v.AfterOverlaps);
            return v;
        }

        [Theory]
        [InlineData(TerrainUpAxis.Z)]
        [InlineData(TerrainUpAxis.Y)]
        [InlineData(TerrainUpAxis.X)]
        public void PitWithVerticalWalls_ExactVolume_WallsOrNot(TerrainUpAxis up)
        {
            foreach (bool walls in new[] { true, false }) {
                var v = Run(up, walls);
                Assert.Equal(32.0, v.CutVolume);
                Assert.Equal(0.0, v.FillVolume);
                Assert.Equal(100.0, v.OverlapArea);
                Assert.Equal(16.0, v.CutArea);
                Assert.Equal(0, v.AfterOverlaps);
            }
        }

        [Fact]
        public void YUp_EqualsSwizzledZUpCopy_BitForBit()
        {
            // a sloped terrain with a different triangulation in the two surfaces, so the volume is not a round number
            DMesh3 beforeZ = Stepped(7, (i, j) => 0.1 * i + 0.03 * j, TerrainUpAxis.Z, false);
            DMesh3 afterZ = Stepped(5, (i, j) => 0.1 * i - 0.2 * j * j, TerrainUpAxis.Z, false);
            var zUp = new TerrainVolumeDifference(beforeZ, afterZ);
            Assert.True(zUp.Compute());
            foreach (TerrainUpAxis up in new[] { TerrainUpAxis.Y, TerrainUpAxis.X }) {
                DMesh3 b = Swizzle(beforeZ, up), a = Swizzle(afterZ, up);
                var v = new TerrainVolumeDifference(b, a) { UpAxis = up };
                Assert.True(v.Compute());
                Assert.Equal(zUp.CutVolume, v.CutVolume);
                Assert.Equal(zUp.FillVolume, v.FillVolume);
                Assert.Equal(zUp.OverlapArea, v.OverlapArea);
                Assert.Equal(zUp.CutArea, v.CutArea);
                Assert.Equal(zUp.FillArea, v.FillArea);
                // the inputs are not changed
                Assert.Equal(beforeZ.VertexCount, b.VertexCount);
            }
        }

        // an irregular Z-up terrain: jittered plan vertices with non-dyadic offsets, smooth sin / cos heights, a few missing cells (holes)
        static DMesh3 Irregular(int n, double step, double phase, double x0)
        {
            var m = new DMesh3();
            var id = new int[n + 1, n + 1];
            for (int j = 0; j <= n; ++j)
                for (int i = 0; i <= n; ++i) {
                    double x = x0 + i * step + 0.013 * ((i * 7 + j * 3) % 5) + 0.0071 * j, y = j * step * 1.07 + 0.011 * ((i * 5 + j * 11) % 7) - 0.0043 * i;
                    id[i, j] = m.AppendVertex(new Vector3d(x, y, 0.6 * Math.Sin(0.9 * x + phase) * Math.Cos(0.7 * y) + 0.05 * i - 0.1 * phase));
                }
            for (int j = 0; j < n; ++j)
                for (int i = 0; i < n; ++i) {
                    if ((i * 3 + j * 5) % 11 == 4) continue;   // a hole
                    int a = id[i, j], b = id[i + 1, j], c = id[i + 1, j + 1], d = id[i, j + 1];
                    if ((i + j) % 2 == 0) { m.AppendTriangle(a, b, c); m.AppendTriangle(a, c, d); }
                    else { m.AppendTriangle(a, b, d); m.AppendTriangle(b, c, d); }
                }
            return m;
        }

        // the plan-axis swaps are mirror images on a lattice (same bits), but not on jittered vertices: a mirrored permutation differs by 1 to 2 ulp there
        [Fact]
        public void UpAxis_EqualsSwizzledZUpCopy_BitForBit_OnAnIrregularTerrainWithHoles()
        {
            DMesh3 beforeZ = Irregular(9, 0.37, 0.0, 0.0), afterZ = Irregular(7, 0.43, 0.8, 0.05);
            var zUp = new TerrainVolumeDifference(beforeZ, afterZ);
            Assert.True(zUp.Compute());
            Assert.True(zUp.CutVolume != 0 && zUp.FillVolume != 0);
            foreach (TerrainUpAxis up in new[] { TerrainUpAxis.Y, TerrainUpAxis.X }) {
                var v = new TerrainVolumeDifference(Swizzle(beforeZ, up), Swizzle(afterZ, up)) { UpAxis = up };
                Assert.True(v.Compute());
                Assert.Equal(BitConverter.DoubleToInt64Bits(zUp.CutVolume), BitConverter.DoubleToInt64Bits(v.CutVolume));
                Assert.Equal(BitConverter.DoubleToInt64Bits(zUp.FillVolume), BitConverter.DoubleToInt64Bits(v.FillVolume));
                Assert.Equal(BitConverter.DoubleToInt64Bits(zUp.OverlapArea), BitConverter.DoubleToInt64Bits(v.OverlapArea));
                Assert.Equal(BitConverter.DoubleToInt64Bits(zUp.CutArea), BitConverter.DoubleToInt64Bits(v.CutArea));
                Assert.Equal(BitConverter.DoubleToInt64Bits(zUp.FillArea), BitConverter.DoubleToInt64Bits(v.FillArea));
            }
        }

        static DMesh3 Swizzle(DMesh3 z, TerrainUpAxis up)
        {
            var m = new DMesh3(z);
            foreach (int vid in m.VertexIndices()) {
                Vector3d v = m.GetVertex(vid);
                m.SetVertex(vid, up == TerrainUpAxis.Y ? new Vector3d(v.y, v.z, v.x) : new Vector3d(v.z, v.x, v.y));
            }
            return m;
        }

        [Fact]
        public void InputsUnchanged_AndReuse()
        {
            DMesh3 before = Stepped(10, Flat, TerrainUpAxis.Y, false), after = Stepped(10, Pit, TerrainUpAxis.Y, true);
            Vector3d v0 = after.GetVertex(5);
            var v = new TerrainVolumeDifference(before, after) { UpAxis = TerrainUpAxis.Y };
            Assert.True(v.Compute());
            double first = v.CutVolume;
            Assert.True(v.Compute());      // reuse: same instance again
            Assert.Equal(first, v.CutVolume);
            Assert.Equal(v0, after.GetVertex(5));
            Assert.Equal(32.0, first);
        }

        [Fact]
        public void PowerOfTwoScales_VolumeScalesExactly()
        {
            foreach (Similarity s in Similarity.All())
                if (s.IsExact) {
                    var v = Run(TerrainUpAxis.Y, true, s.Scale);
                    Assert.Equal(32.0 * s.Scale * s.Scale * s.Scale, v.CutVolume);
                    Assert.Equal(100.0 * s.Scale * s.Scale, v.OverlapArea);
                }
        }

        [Fact]
        public void YUp_Overhang_IsNotAHeightField()
        {
            // a triangle floating over the ground (overlay overlap) is no vertical wall: counted, and Compute fails
            DMesh3 before = Stepped(10, Flat, TerrainUpAxis.Y, false);
            DMesh3 after = Stepped(10, Pit, TerrainUpAxis.Y, true);
            int a = after.AppendVertex(new Vector3d(1, 5, 1)), b = after.AppendVertex(new Vector3d(1, 5, 3)), c = after.AppendVertex(new Vector3d(3, 5, 1));
            after.AppendTriangle(a, b, c);
            var v = new TerrainVolumeDifference(before, after) { UpAxis = TerrainUpAxis.Y };
            Assert.False(v.Compute());
            Assert.True(v.AfterOverlaps > 0);
            // read as Z up the same surface is a different one (the walls of the pit are no walls): the up axis changes the answer
            var z = new TerrainVolumeDifference(before, Stepped(10, Pit, TerrainUpAxis.Y, true)) { UpAxis = TerrainUpAxis.Z };
            Assert.False(z.Compute() && Math.Abs(z.CutVolume - 32.0) < 1e-9);
        }

        [Fact]
        public void InvalidUpAxis_Fails()
        {
            var v = new TerrainVolumeDifference(Stepped(2, Flat, TerrainUpAxis.Z, false), Stepped(2, Flat, TerrainUpAxis.Z, false)) { UpAxis = (TerrainUpAxis)7 };
            v.CutVolume = 5;
            Assert.False(v.Compute());
            Assert.Equal(0.0, v.CutVolume);
        }
    }
}
