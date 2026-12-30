// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary> The answers of HexMeshQuality do not depend on which corner of a hexahedron is numbered first (#3190). </summary>
    public class HexNumberingTests
    {
        static readonly List<int[]> One = new List<int[]> { new[] { 0, 1, 2, 3, 4, 5, 6, 7 } };

        // Jacobian positive everywhere (all 27 Bernstein coefficients > 0), but one of its two splits into 5 tetrahedra has the volume -0.28
        static Vector3d[] ValidHex() => new[] {
            new Vector3d(0.3125, -0.5625, -0.1875), new Vector3d(-0.375, -1.0625, -1.625), new Vector3d(0.375, 0.6875, 0.4375), new Vector3d(0.1875, 0.6875, 0.375),
            new Vector3d(1.5625, -0.8125, 1.5), new Vector3d(3, -1.6875, 2.875), new Vector3d(0.1875, 2.25, 2.0625), new Vector3d(0.4375, 1.125, 1.375)
        };

        // the 24 numberings of one hexahedron that keep it right side out: quarter turns about z and about x
        internal static IEnumerable<Vector3d[]> Numberings(Vector3d[] p)
        {
            int[] z = { 1, 2, 3, 0, 5, 6, 7, 4 }, x = { 3, 2, 6, 7, 0, 1, 5, 4 };
            var seen = new Dictionary<string, Vector3d[]>();
            var todo = new Queue<int[]>();
            todo.Enqueue(new[] { 0, 1, 2, 3, 4, 5, 6, 7 });
            while (todo.Count > 0) {
                int[] q = todo.Dequeue();
                string key = string.Join(",", q);
                if (seen.ContainsKey(key)) continue;
                seen[key] = q.Select(i => p[i]).ToArray();
                todo.Enqueue(z.Select(i => q[i]).ToArray());
                todo.Enqueue(x.Select(i => q[i]).ToArray());
            }
            Assert.Equal(24, seen.Count);
            return seen.Values;
        }

        static double Volume(Vector3d[] p) => HexMeshQuality.HexVolume(p[0], p[1], p[2], p[3], p[4], p[5], p[6], p[7]);

        [Fact]
        public void ValidHex_IsValidInEveryNumbering()
        {
            double refSj = double.NaN, refVol = double.NaN, refMin = double.NaN, refAvg = double.NaN, refP01 = double.NaN, refTotal = double.NaN;
            foreach (Vector3d[] p in Numberings(ValidHex())) {
                Assert.True(HexMeshQuality.IsHexValid(p[0], p[1], p[2], p[3], p[4], p[5], p[6], p[7], out double sj));
                Assert.True(sj > 0.003);
                Assert.Null(HexMeshQuality.NotValidReason(p, One));
                HexQualityStatistics st = HexMeshQuality.Measure(p, One);
                Assert.Equal(0, st.Invalid);
                Assert.Equal(VolumetricUntangleStatus.Success, new VolumetricMeshUntangler(p, One) { RestVertices = p, MaxStages = 0 }.Compute().Status);

                double vol = Volume(p);
                if (double.IsNaN(refSj)) {
                    refSj = sj; refVol = vol; refMin = st.MinScaledJacobian;
                    refAvg = st.AverageScaledJacobian; refP01 = st.Percentile01ScaledJacobian; refTotal = st.TotalVolume;
                } else {
                    Assert.True(Math.Abs(sj - refSj) < 1e-12, $"sj {sj} vs {refSj}");
                    Assert.True(Math.Abs(vol - refVol) < 1e-12, $"vol {vol} vs {refVol}");
                    Assert.True(Math.Abs(st.MinScaledJacobian - refMin) < 1e-12, $"min {st.MinScaledJacobian} vs {refMin}");
                    Assert.True(Math.Abs(st.AverageScaledJacobian - refAvg) < 1e-12, $"avg {st.AverageScaledJacobian} vs {refAvg}");
                    Assert.True(Math.Abs(st.Percentile01ScaledJacobian - refP01) < 1e-12, $"p01 {st.Percentile01ScaledJacobian} vs {refP01}");
                    Assert.True(Math.Abs(st.TotalVolume - refTotal) < 1e-12, $"total {st.TotalVolume} vs {refTotal}");
                }
            }
        }

        [Fact]
        public void Volume_IsThatOfTheTrilinearHex_InEveryNumbering()
        {
            var r = new Random(1);
            for (int t = 0; t < 200; t++) {
                var c = new Vector3d[8];
                for (int i = 0; i < 8; i++) {
                    int x = (i & 3) == 1 || (i & 3) == 2 ? 1 : 0, y = (i & 3) >= 2 ? 1 : 0;
                    c[i] = new Vector3d(x + r.Next(-12, 13) / 16.0, y + r.Next(-12, 13) / 16.0, (i >> 2) + r.Next(-12, 13) / 16.0);
                }
                // volume = (2 * determinant at the centre + mean of the 8 corner determinants) / 3
                double corners = HexMeshQuality.CornerTets.Sum(k => (c[k[0]] - c[k[3]]).Dot((c[k[1]] - c[k[3]]).Cross(c[k[2]] - c[k[3]]))) / 8;
                Vector3d ax = c[1] + c[2] + c[5] + c[6] - c[0] - c[3] - c[4] - c[7], ay = c[2] + c[3] + c[6] + c[7] - c[0] - c[1] - c[4] - c[5],
                         az = c[4] + c[5] + c[6] + c[7] - c[0] - c[1] - c[2] - c[3];
                double expected = (2 * ax.Dot(ay.Cross(az)) / 64 + corners) / 3;
                foreach (Vector3d[] p in Numberings(c))
                    Assert.True(Math.Abs(Volume(p) - expected) < 1e-12, Volume(p) + " against " + expected);
            }
        }

        [Fact]
        public void TotalVolume_OfAGridWithMovedInnerVertices_IsThatOfItsBoundary()
        {
            const int n = 3;
            var r = new Random(4);
            int Id(int x, int y, int z) => (z * (n + 1) + y) * (n + 1) + x;
            var v = new List<Vector3d>();
            var h = new List<int[]>();
            for (int z = 0; z <= n; z++) for (int y = 0; y <= n; y++) for (int x = 0; x <= n; x++) {
                bool inner = x > 0 && y > 0 && z > 0 && x < n && y < n && z < n;
                v.Add(new Vector3d(x, y, z) + (inner ? new Vector3d(r.Next(-8, 9), r.Next(-8, 9), r.Next(-8, 9)) / 32.0 : Vector3d.Zero));
            }
            for (int z = 0; z < n; z++) for (int y = 0; y < n; y++) for (int x = 0; x < n; x++)
                h.Add(new[] { Id(x, y, z), Id(x + 1, y, z), Id(x + 1, y + 1, z), Id(x, y + 1, z), Id(x, y, z + 1), Id(x + 1, y, z + 1), Id(x + 1, y + 1, z + 1), Id(x, y + 1, z + 1) });
            HexQualityStatistics s = HexMeshQuality.Measure(v, h);
            Assert.Equal(0, s.Invalid);
            Assert.True(Math.Abs(s.TotalVolume - 27) < 1e-12, "" + s.TotalVolume);
        }
    }
}
