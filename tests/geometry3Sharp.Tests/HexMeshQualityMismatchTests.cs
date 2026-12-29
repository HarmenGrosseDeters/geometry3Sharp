// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary> Fixes for the two HexMeshQuality mismatches (#3190): empty Measure.MinScaledJacobian and IsHexValid positive-volume check. </summary>
    public class HexMeshQualityMismatchTests
    {
        static readonly List<int[]> SingleHex = new List<int[]> { new[] { 0, 1, 2, 3, 4, 5, 6, 7 } };

        // Exact dyadic 1/16 witness: all 8 corner tets > 0, 9th principal-axes triple > 0, ScaledJacobian > 0 (~0.0330),
        // yet 5-tetrahedron HexVolume is strictly negative (~-0.01912).
        static Vector3d[] NegativeVolumeWitness() => new[] {
            new Vector3d(0.5625, -0.375, 0.875),
            new Vector3d(-0.0625, -1.0625, -0.875),
            new Vector3d(0.9375, 1.0625, -0.3125),
            new Vector3d(1.0, 1.4375, -0.4375),
            new Vector3d(0.8125, -0.375, 1.125),
            new Vector3d(1.4375, -0.4375, 1.0),
            new Vector3d(0.875, 0.125, 2.0),
            new Vector3d(0.8125, 0.5, 1.125)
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

        [Fact]
        public void NegativeVolumeHex_WithPositiveCornersAndPrincipalAxes_IsRejectedByIsHexValidMeasureAndUntangler()
        {
            Vector3d[] p = NegativeVolumeWitness();

            // Preconditions: the witness passes all 8 corner Orient3d checks, PrincipalAxesSign, and float ScaledJacobian,
            // while its 5-tetrahedron HexVolume is strictly negative.
            for (int c = 0; c < 8; c++) {
                int[] ct = HexMeshQuality.CornerTets[c];
                Assert.True(ExactPredicates.Orient3d(p[ct[3]], p[ct[0]], p[ct[1]], p[ct[2]]) > 0);
            }
            Assert.Equal(1, HexMeshQuality.PrincipalAxesSign(p[0], p[1], p[2], p[3], p[4], p[5], p[6], p[7]));
            Assert.True(HexMeshQuality.ScaledJacobian(p[0], p[1], p[2], p[3], p[4], p[5], p[6], p[7]) > 0.0);
            Assert.True(HexMeshQuality.HexVolume(p[0], p[1], p[2], p[3], p[4], p[5], p[6], p[7]) < 0.0);

            bool valid = HexMeshQuality.IsHexValid(p[0], p[1], p[2], p[3], p[4], p[5], p[6], p[7], out double sj);
            Assert.False(valid);
            Assert.Equal(-1.0, sj);

            string reason = HexMeshQuality.NotValidReason(p, SingleHex);
            Assert.NotNull(reason);
            Assert.Contains("non-positive volume", reason);

            HexQualityStatistics stats = HexMeshQuality.Measure(p, SingleHex);
            Assert.Equal(1, stats.Hexes);
            Assert.Equal(1, stats.Invalid);
            Assert.Equal(-1.0, stats.MinScaledJacobian);

            VolumetricUntangleResult res = new VolumetricMeshUntangler(new List<Vector3d>(p), SingleHex).Compute();
            Assert.Equal(VolumetricUntangleStatus.InvertedElements, res.Status);
            Assert.False(res.Ok);
            Assert.Equal(1, res.InitialInvalidElements);
            Assert.Equal(1, res.FinalInvalidElements);
            Assert.Equal(-1.0, res.MinScaledJacobian);

            VolumetricUntangleResult zero = new VolumetricMeshUntangler(new List<Vector3d>(p), SingleHex) { MaxStages = 0 }.Compute();
            Assert.Equal(VolumetricUntangleStatus.InvertedElements, zero.Status);
            Assert.Equal(1, zero.FinalInvalidElements);
        }

        public static IEnumerable<object[]> Frames() => Similarity.Names();

        [Theory, MemberData(nameof(Frames))]
        public void NegativeVolumeHex_AndUnitCube_AreInvariantUnderSimilarities(string frame)
        {
            Similarity sim = Similarity.ByName(frame);

            Vector3d[] wSrc = NegativeVolumeWitness();
            var w = new Vector3d[8];
            for (int i = 0; i < 8; i++) w[i] = sim.Apply(wSrc[i]);

            Assert.False(HexMeshQuality.IsHexValid(w[0], w[1], w[2], w[3], w[4], w[5], w[6], w[7], out double wsj));
            Assert.Equal(-1.0, wsj);
            string wReason = HexMeshQuality.NotValidReason(w, SingleHex);
            Assert.NotNull(wReason);
            Assert.Contains("non-positive volume", wReason);
            Assert.Equal(1, HexMeshQuality.Measure(w, SingleHex).Invalid);
            VolumetricUntangleResult wr = new VolumetricMeshUntangler(w, SingleHex).Compute();
            Assert.Equal(VolumetricUntangleStatus.InvertedElements, wr.Status);
            Assert.Equal(1, wr.FinalInvalidElements);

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
            Vector3d[] witness = NegativeVolumeWitness();

            VolumetricUntangleResult freshGrid = new VolumetricMeshUntangler(gridVerts, gridHexes).Compute();
            VolumetricUntangleResult freshGridSer = new VolumetricMeshUntangler(gridVerts, gridHexes) { EnableParallel = false }.Compute();
            Assert.Equal(VolumetricUntangleStatus.Success, freshGrid.Status);
            Assert.Null(HexMeshQuality.NotValidReason(freshGrid.Vertices, gridHexes));
            Assert.True(SameBits(freshGrid.Vertices, freshGridSer.Vertices));
            Assert.Equal(BitConverter.DoubleToInt64Bits(freshGrid.MinScaledJacobian), BitConverter.DoubleToInt64Bits(freshGridSer.MinScaledJacobian));

            VolumetricUntangleResult freshWit = new VolumetricMeshUntangler(witness, SingleHex).Compute();
            VolumetricUntangleResult freshWitSer = new VolumetricMeshUntangler(witness, SingleHex) { EnableParallel = false }.Compute();
            Assert.Equal(VolumetricUntangleStatus.InvertedElements, freshWit.Status);
            Assert.Equal(freshWit.Status, freshWitSer.Status);
            Assert.Equal(BitConverter.DoubleToInt64Bits(freshWit.MinScaledJacobian), BitConverter.DoubleToInt64Bits(freshWitSer.MinScaledJacobian));

            // VolumetricMeshUntangler binds its input mesh in the constructor, so repeat Compute() (A -> A)
            // on each instance and verify bit-identical output against fresh instances.
            var uGrid = new VolumetricMeshUntangler(gridVerts, gridHexes);
            Assert.Equal(VolumetricUntangleStatus.Success, uGrid.Compute().Status);
            VolumetricUntangleResult againGrid = uGrid.Compute();
            Assert.Equal(VolumetricUntangleStatus.Success, againGrid.Status);
            Assert.True(SameBits(freshGrid.Vertices, againGrid.Vertices));
            Assert.Equal(BitConverter.DoubleToInt64Bits(freshGrid.MinScaledJacobian), BitConverter.DoubleToInt64Bits(againGrid.MinScaledJacobian));

            var uWit = new VolumetricMeshUntangler(witness, SingleHex);
            Assert.Equal(VolumetricUntangleStatus.InvertedElements, uWit.Compute().Status);
            VolumetricUntangleResult againWit = uWit.Compute();
            Assert.Equal(VolumetricUntangleStatus.InvertedElements, againWit.Status);
            Assert.Equal(1, againWit.InitialInvalidElements);
            Assert.Equal(1, againWit.FinalInvalidElements);
            Assert.Equal(-1.0, againWit.MinScaledJacobian);
        }
    }
}
