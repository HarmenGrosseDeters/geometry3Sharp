using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Features of about 1e-9 give cross products shorter than <c>Vector3d.Normalized</c>'s fixed cutoff (2.2e-16): the
    /// same geometry at another power-of-two scale must still give the same answer (#3224).
    /// </summary>
    public class TinyScaleFrameTests
    {
        static readonly double[] Scales = { 1.0, 1024.0, 1.0 / (1 << 28), 1.0 / (1L << 32), 1.0 / (1L << 60) };

        [Fact]
        public void QuadHoleFill_Chord_PowerOfTwoScales_SameChord()
        {
            foreach (double scale in Scales) {
                Vector3d[] p = Enumerable.Range(0, 6).Select(i => {
                    double a = i * Math.PI / 3;
                    return new Vector3d(Math.Cos(a) * (1 + 0.1 * (i % 2)), Math.Sin(a), 0.2 * Math.Cos(a)) * scale;
                }).ToArray();
                Assert.True(QuadHoleFill.BestChord(new[] { 0, 1, 2, 3, 4, 5 }, v => p[v], new HashSet<long>(), out int i0, out int j0), $"scale {scale}");
                Assert.Equal((2, 5), (i0, j0));
            }
        }

        [Fact]
        public void QuadRemesher_SurfaceVector_PowerOfTwoScales_SameBits()
        {
            Vector2d first = default;
            foreach (double scale in Scales) {
                var mesh = new DMesh3();
                foreach (var v in new[] { new Vector3d(0, 0, 0), new Vector3d(1, 0, 0), new Vector3d(0.5, 1, 0), new Vector3d(1.5, 1, 0.3) })
                    mesh.AppendVertex(v * scale);
                mesh.AppendTriangle(0, 1, 2);
                mesh.AppendTriangle(1, 3, 2);
                var tree = new DMeshAABBTree3(mesh, true);
                Vector2d d = QuadRemesher.SurfaceVector(mesh, tree, 0, new Vector3d(0.4, 0.3, 0) * scale, new Vector3d(1.1, 0.8, 0.12) * scale) / scale;
                Assert.False(double.IsNaN(d.x) || double.IsNaN(d.y), $"scale {scale}");
                if (scale == 1.0) first = d;
                else { Assert.Equal(first.x, d.x); Assert.Equal(first.y, d.y); }
            }
        }
    }
}
