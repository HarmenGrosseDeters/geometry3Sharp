// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary> Empty Measure.MinScaledJacobian, grid reuse/determinism, and similarity invariance for HexMeshQuality (#3190). </summary>
    public class HexMeshQualityMismatchTests
    {
        static readonly List<int[]> SingleHex = new List<int[]> { new[] { 0, 1, 2, 3, 4, 5, 6, 7 } };

        static Vector3d[] ValidHex() => new[] {
            new Vector3d(0.3125, -0.5625, -0.1875), new Vector3d(-0.375, -1.0625, -1.625), new Vector3d(0.375, 0.6875, 0.4375), new Vector3d(0.1875, 0.6875, 0.375),
            new Vector3d(1.5625, -0.8125, 1.5), new Vector3d(3, -1.6875, 2.875), new Vector3d(0.1875, 2.25, 2.0625), new Vector3d(0.4375, 1.125, 1.375)
        };

        static Vector3d[] UnitCube() => new[] {
            new Vector3d(0, 0, 0), new Vector3d(1, 0, 0), new Vector3d(1, 1, 0), new Vector3d(0, 1, 0),
            new Vector3d(0, 0, 1), new Vector3d(1, 0, 1), new Vector3d(1, 1, 1), new Vector3d(0, 1, 1)
        };

        static void MakeHexGrid2x2x2(out List<Vector3d> verts, out List<int[]> hexes, out int centerIdx)
        {
            verts = new List<Vector3d>();
            hexes = new List<int[]>();
            int s = 3;
            int Idx(int x, int y, int z) => (z * s + y) * s + x;
            for (int z = 0; z <= 2; z++)
                for (int y = 0; y <= 2; y++)
                    for (int x = 0; x <= 2; x++)
                        verts.Add(new Vector3d(x * 0.5, y * 0.5, z * 0.5));
            for (int z = 0; z < 2; z++)
                for (int y = 0; y < 2; y++)
                    for (int x = 0; x < 2; x++)
                        hexes.Add(new[] {
                            Idx(x, y, z), Idx(x + 1, y, z), Idx(x + 1, y + 1, z), Idx(x, y + 1, z),
                            Idx(x, y, z + 1), Idx(x + 1, y, z + 1), Idx(x + 1, y + 1, z + 1), Idx(x, y + 1, z + 1)
                        });
            centerIdx = Idx(1, 1, 1);
            verts[centerIdx] = new Vector3d(3.5, 3.5, 3.5);
        }

        static bool SameBits(Vector3d[] a, Vector3d[] b)
        {
            if (a.Length != b.Length) return false;
            for (int i = 0; i < a.Length; i++) {
                if (BitConverter.DoubleToInt64Bits(a[i].x) != BitConverter.DoubleToInt64Bits(b[i].x)
                 || BitConverter.DoubleToInt64Bits(a[i].y) != BitConverter.DoubleToInt64Bits(b[i].y)
                 || BitConverter.DoubleToInt64Bits(a[i].z) != BitConverter.DoubleToInt64Bits(b[i].z))
                    return false;
            }
            return true;
        }

        [Fact]
        public void Measure_EmptyOrNull_ReturnsMinusOneMinScaledJacobian()
        {
            var cases = new (IReadOnlyList<Vector3d> v, IReadOnlyList<int[]> h)[] {
                (null, null),
                (Array.Empty<Vector3d>(), Array.Empty<int[]>()),
                (UnitCube(), Array.Empty<int[]>()),
                (Array.Empty<Vector3d>(), null),
                (null, SingleHex)
            };
            foreach (var c in cases) {
                HexQualityStatistics st = HexMeshQuality.Measure(c.v, c.h);
                Assert.Equal(0, st.Hexes);
                Assert.Equal(0, st.Invalid);
                Assert.Equal(0.0, st.TotalVolume);
                Assert.Equal(-1.0, st.MinScaledJacobian);
                Assert.Equal(0.0, st.AverageScaledJacobian);
                Assert.Equal(0.0, st.Percentile01ScaledJacobian);
            }
        }

        public static IEnumerable<object[]> Frames() => Similarity.Names();

        [Theory, MemberData(nameof(Frames))]
        public void ValidHex_AndUnitCube_AreInvariantUnderSimilarities(string frame)
        {
            Similarity sim = Similarity.ByName(frame);

            Vector3d[] vSrc = ValidHex();
            var v = new Vector3d[8];
            for (int i = 0; i < 8; i++) v[i] = sim.Apply(vSrc[i]);

            Assert.True(HexMeshQuality.IsHexValid(v[0], v[1], v[2], v[3], v[4], v[5], v[6], v[7], out double vsj));
            Assert.True(vsj > 0.003);
            Assert.Null(HexMeshQuality.NotValidReason(v, SingleHex));
            Assert.Equal(0, HexMeshQuality.Measure(v, SingleHex).Invalid);

            Vector3d[] cSrc = UnitCube();
            var c = new Vector3d[8];
            for (int i = 0; i < 8; i++) c[i] = sim.Apply(cSrc[i]);

            Assert.True(HexMeshQuality.IsHexValid(c[0], c[1], c[2], c[3], c[4], c[5], c[6], c[7], out double csj));
            Assert.True(csj > 0.999);
            Assert.Null(HexMeshQuality.NotValidReason(c, SingleHex));
            Assert.True(HexMeshQuality.Measure(c, SingleHex).MinScaledJacobian > 0.999);
        }

        [Fact]
        public void Untangler_ReuseAndDeterminism_MatchFreshRuns()
        {
            MakeHexGrid2x2x2(out List<Vector3d> gridVerts, out List<int[]> gridHexes, out _);

            VolumetricUntangleResult freshGrid = new VolumetricMeshUntangler(gridVerts, gridHexes).Compute();
            VolumetricUntangleResult freshGridSer = new VolumetricMeshUntangler(gridVerts, gridHexes) { EnableParallel = false }.Compute();
            Assert.Equal(VolumetricUntangleStatus.Success, freshGrid.Status);
            Assert.Null(HexMeshQuality.NotValidReason(freshGrid.Vertices, gridHexes));
            Assert.True(SameBits(freshGrid.Vertices, freshGridSer.Vertices));
            Assert.Equal(BitConverter.DoubleToInt64Bits(freshGrid.MinScaledJacobian), BitConverter.DoubleToInt64Bits(freshGridSer.MinScaledJacobian));

            // VolumetricMeshUntangler binds its input mesh in the constructor, so repeat Compute() (A -> A)
            // and verify bit-identical output against a fresh instance.
            var uGrid = new VolumetricMeshUntangler(gridVerts, gridHexes);
            Assert.Equal(VolumetricUntangleStatus.Success, uGrid.Compute().Status);
            VolumetricUntangleResult againGrid = uGrid.Compute();
            Assert.Equal(VolumetricUntangleStatus.Success, againGrid.Status);
            Assert.True(SameBits(freshGrid.Vertices, againGrid.Vertices));
            Assert.Equal(BitConverter.DoubleToInt64Bits(freshGrid.MinScaledJacobian), BitConverter.DoubleToInt64Bits(againGrid.MinScaledJacobian));
        }
    }
}
