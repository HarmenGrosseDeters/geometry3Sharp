using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;
namespace geometry3Sharp.Tests
{
    // (#2363) A vertex with one convex edge among nearly coplanar faces: the offset had a hair-thin hole down to the vertex and was refused ("result vertex distance (0*d)"). Public API only.
    public class MeshMiteredOffsetNarrowFanTests
    {
        // a prism whose top is a fan around one vertex: 3 to 5 wide sectors and a group of 2 to 4 spokes only a few degrees apart. The heights of the ring differ by about 1e-5 of the distance to
        // 1e-3 of it, so the top is nearly flat and most of its faces share one averaged plane. mirrored: the heights with the other sign, so convex and reflex edges change places
        internal static DMesh3 NarrowFan(int seed, bool mirrored = false)
        {
            var r = new Random(seed * 7919 + 3);
            double noise = Math.Pow(10, -5.2 + 0.9 * r.NextDouble());
            int wide = 3 + r.Next(3), narrow = 2 + r.Next(3);
            var angles = new List<double>();
            for (int i = 0; i < wide; i++) angles.Add(2 * Math.PI * (i + .5 * (r.NextDouble() - .5)) / wide);
            double b = angles[0] + .4;
            for (int i = 0; i < narrow; i++) { angles.Add(b); b += .03 + .08 * r.NextDouble(); }
            angles.Sort();
            int n = angles.Count;
            var m = new DMesh3();
            foreach (double x in angles) m.AppendVertex(new Vector3d(Math.Cos(x), Math.Sin(x), .7 + (mirrored ? -1 : 1) * noise * (r.NextDouble() - .5)));
            foreach (double x in angles) m.AppendVertex(new Vector3d(Math.Cos(x), Math.Sin(x), -.7));
            for (int i = 0; i < n; i++) { int j = (i + 1) % n; m.AppendTriangle(i, n + i, n + j); m.AppendTriangle(i, n + j, j); }
            for (int i = 1; i + 1 < n; i++) m.AppendTriangle(n, n + i + 1, n + i);
            int c = m.AppendVertex(new Vector3d(0, 0, .7));
            for (int i = 0; i < n; i++) m.AppendTriangle(c, i, (i + 1) % n);
            return m;
        }

        // the shapes where the hole opened, in every mode (mirrored for the other side); each was refused before
        [Theory]
        [InlineData(255, 26)]
        [InlineData(324, 22)]
        [InlineData(100154, 26)]
        [InlineData(100219, 22)]
        [InlineData(100319, 30)]
        public void NearlyFlatFan_WithOneConvexEdge_Succeeds(int seed, int triangles)
        {
            const double d = 0.1;
            foreach (bool mirrored in new[] { false, true })
            {
                DMesh3 m = NarrowFan(seed, mirrored);
                Assert.Equal(triangles, m.TriangleCount);
                var volume = new Dictionary<MeshMiteredOffset.OffsetModes, double>();
                foreach (var mode in new[] { MeshMiteredOffset.OffsetModes.Outward, MeshMiteredOffset.OffsetModes.Inward, MeshMiteredOffset.OffsetModes.DoubleSided })
                {
                    string label = seed + (mirrored ? " mirrored " : " ") + mode;
                    var op = new MeshMiteredOffset { Mesh = new DMesh3(m), Mode = mode, Distance = d, MiterLimit = 4 };
                    op.Compute();
                    Assert.True(op.Status == MeshMiteredOffset.OffsetStatus.Success, label + ": " + op.Status + " " + op.Error);
                    Assert.Equal("", MeshRobustRepair.NotCleanReason(op.Result, checkSelfIntersections: true));
                    MeshMiteredOffsetThinBladeTests.AssertNoNotch(op.Result, m, d, label);
                    volume[mode] = Invariance.Volume(op.Result);
                }
                // the prism is a right one to about 1e-5: its offset is the ring polygon moved by d, times the height
                double shell = volume[MeshMiteredOffset.OffsetModes.Outward] - volume[MeshMiteredOffset.OffsetModes.Inward];
                Assert.True(Math.Abs(volume[MeshMiteredOffset.OffsetModes.DoubleSided] - shell) < 1e-5 * shell, "shell " + volume[MeshMiteredOffset.OffsetModes.DoubleSided] + " against " + shell);
                double inner = PrismVolume(m, -d), outer = PrismVolume(m, d);
                Assert.True(Math.Abs(volume[MeshMiteredOffset.OffsetModes.Outward] - outer) < 1e-4 * outer, "outward " + volume[MeshMiteredOffset.OffsetModes.Outward] + " against " + outer);
                Assert.True(Math.Abs(volume[MeshMiteredOffset.OffsetModes.Inward] - inner) < 1e-4 * inner, "inward " + volume[MeshMiteredOffset.OffsetModes.Inward] + " against " + inner);
            }
        }

        // the volume of the prism over the ring of NarrowFan with every face moved outwards by d (convex ring, mitered)
        static double PrismVolume(DMesh3 m, double d)
        {
            int n = (m.VertexCount - 1) / 2;
            var p = Enumerable.Range(0, n).Select(i => m.GetVertex(i).xy).ToList();
            double area = 0;
            var q = new List<Vector2d>();
            for (int i = 0; i < n; i++)
            {
                Vector2d a = (p[i] - p[(i + n - 1) % n]).Normalized, b = (p[(i + 1) % n] - p[i]).Normalized;
                Vector2d na = new Vector2d(a.y, -a.x), nb = new Vector2d(b.y, -b.x);
                q.Add(p[i] + d / (1 + na.Dot(nb)) * (na + nb));
            }
            for (int i = 0; i < n; i++) area += 0.5 * (q[i].x * q[(i + 1) % n].y - q[(i + 1) % n].x * q[i].y);
            return area * (1.4 + 2 * d);
        }
    }
}
