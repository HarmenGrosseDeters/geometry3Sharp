using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// QualityMesh2 returns Triangulation2Status.PointLimit, not Success, where refinement stopped at the Steiner limit; the
    /// loft tools accept the mesh and say so (PointLimitReached).
    /// </summary>
    public class Mesh2PointLimitStatusTests
    {
        static ConstrainedMesh2Input Square(Func<Vector2d, Vector2d> map)
        {
            var input = new ConstrainedMesh2Input();
            foreach (var p in new[] { new Vector2d(0, 0), new Vector2d(4, 0), new Vector2d(4, 4), new Vector2d(0, 4) })
                input.Points.Add(map(p));
            for (int i = 0; i < 4; ++i) input.Segments.Add(new Mesh2Segment(i, (i + 1) % 4, 0, true));
            input.Rings.Add(new Mesh2Ring(new[] { 0, 1, 2, 3 }));
            return input;
        }

        static void CheckPointLimit(ConstrainedTriangulation2Result r)
        {
            Assert.Equal(Triangulation2Status.PointLimit, r.Status);
            Assert.Equal(Triangulation2FailureKind.None, r.FailureKind);
            Assert.True(r.Mesh.SteinerLimitReached);
            Assert.True(r.Mesh.TriangleCount > 2);
            var m = r.Mesh;
            // relative to a corner and the extent, so that no product under- or overflows
            var c = m.InputToVertex.Take(4).Select(i => m.Vertices[i]).ToArray();
            double extent = c.Max(q => Math.Max(Math.Abs(q.x - c[0].x), Math.Abs(q.y - c[0].y)));
            double Cross(Vector2d a, Vector2d b, Vector2d o) => (a.x - o.x) / extent * ((b.y - o.y) / extent) - (a.y - o.y) / extent * ((b.x - o.x) / extent);
            double area = 0;
            foreach (var t in m.Triangles) {
                Assert.True(ExactPredicates.Orient2d(m.Vertices[t.a], m.Vertices[t.b], m.Vertices[t.c]) > 0);
                area += Cross(m.Vertices[t.b], m.Vertices[t.c], m.Vertices[t.a]);
            }
            double square = Cross(c[1], c[2], c[0]) + Cross(c[2], c[3], c[0]);
            Assert.InRange(area / square, 1 - 1e-6, 1 + 1e-6);
            Assert.Contains(r.Diagnostics, d => d.StartsWith("steiner limit reached", StringComparison.Ordinal));
        }

        [Fact]
        public void PointLimit_OnlyWhereTheLimitStops_AlsoOnReuse()
        {
            var mesher = new QualityMesh2 { MaxArea = 0.01, SteinerLimit = 5 };
            CheckPointLimit(mesher.Compute(Square(p => p)));
            CheckPointLimit(mesher.Compute(Square(p => p)));
            mesher.SteinerLimit = null;
            var full = mesher.Compute(Square(p => p));
            Assert.Equal(Triangulation2Status.Success, full.Status);
            Assert.False(full.Mesh.SteinerLimitReached);
        }

        [Fact]
        public void PointLimit_OnSnapGrid_WedgeAndRefine()
        {
            CheckPointLimit(new QualityMesh2 { MaxArea = 0.01, SteinerLimit = 5, SnapTolerance = 1e-3 }.Compute(Square(p => p)));
            var spiked = Square(p => p);
            spiked.Points.Add(new Vector2d(3, 0.001));      // a thin wedge with the bottom edge, collapsed by the preprocessing
            spiked.Segments.Add(new Mesh2Segment(0, 4));
            var wedge = new QualityMesh2 { MaxArea = 0.01, SteinerLimit = 5, WedgeTolerance = 0.01 }.Compute(spiked);
            CheckPointLimit(wedge);
            Assert.Contains(wedge.Diagnostics, d => d.StartsWith("wedge:", StringComparison.Ordinal));
            var coarse = new ConstrainedDelaunayMesh2().Compute(Square(p => p));
            Assert.Equal(Triangulation2Status.Success, coarse.Status);
            var refined = new QualityMesh2 { MaxArea = 0.01, SteinerLimit = 5 }.Refine(coarse.Mesh);
            CheckPointLimit(refined);
        }

        [Fact]
        public void PointLimit_UnderSimilarities()
        {
            var basis = new QualityMesh2 { MaxArea = 0.01, SteinerLimit = 5 }.Compute(Square(p => p));
            foreach (var s in Similarity.All2D()) {
                double k = s.ApplyLength(1);
                var r = new QualityMesh2 { MaxArea = 0.01 * k * k, SteinerLimit = 5 }.Compute(Square(s.Apply2d));
                CheckPointLimit(r);
                if (k == Math.Pow(2, Math.Round(Math.Log(k, 2))) && s.Name.StartsWith("scale 2^", StringComparison.Ordinal))
                    Assert.Equal(basis.Mesh.Vertices.Select(p => p * k), r.Mesh.Vertices);
            }
        }

        [Fact]
        public void Empty_StaysEmpty_AtALimitOfZero()
        {
            var input = new ConstrainedMesh2Input();
            input.Points.Add(new Vector2d(0, 0)); input.Points.Add(new Vector2d(1, 0)); input.Points.Add(new Vector2d(2, 0));
            Assert.Equal(Triangulation2Status.Empty, new QualityMesh2 { SteinerLimit = 0 }.Compute(input).Status);
        }

        [Theory]
        [InlineData(1, 0, -1, 2, -1, -1)]
        [InlineData(3, 0, -2, 4, -1, -2)]
        [InlineData(1, 0, -4, 7, -2, -3)]
        public void Success_WhereTheLimitIsUsedUpAndNothingRemains(double ax, double ay, double bx, double by, double cx, double cy)
        {
            var input = new ConstrainedMesh2Input();
            input.Points.AddRange(new[] { new Vector2d(ax, ay), new Vector2d(bx, by), new Vector2d(cx, cy) });
            for (int i = 0; i < 3; ++i) input.Segments.Add(new Mesh2Segment(i, (i + 1) % 3, 0, true));
            QualityMesh2 Mesher(int? limit) => new QualityMesh2 { MinAngle = 33, MaxArea = 1, SteinerLimit = limit };
            var full = Mesher(null).Compute(input);
            int added = full.Mesh.Vertices.Count - 3;
            var exact = Mesher(added).Compute(input);
            Assert.Equal(Triangulation2Status.Success, exact.Status);
            Assert.False(exact.Mesh.SteinerLimitReached);
            Assert.DoesNotContain(exact.Diagnostics, d => d.StartsWith("steiner limit reached", StringComparison.Ordinal));
            Assert.Equal(full.Mesh.Vertices, exact.Mesh.Vertices);
            Assert.Equal(full.Mesh.Triangles, exact.Mesh.Triangles);
            var below = Mesher(added - 1).Compute(input);
            Assert.Equal(Triangulation2Status.PointLimit, below.Status);
            Assert.True(below.Mesh.SteinerLimitReached);
        }

        [Fact]
        public void Empty_StaysEmpty_WhereHolesRemoveAllAndTheLimitIsReached()
        {
            var input = new ConstrainedMesh2Input();      // unlocked segments, no ring
            input.Points.AddRange(new[] { new Vector2d(0, 0), new Vector2d(4, 0), new Vector2d(4, 4), new Vector2d(0, 4) });
            for (int i = 0; i < 4; ++i) input.Segments.Add(new Mesh2Segment(i, (i + 1) % 4));
            input.Points.Add(new Vector2d(2, 0.5));     // encroaches the bottom side of a conforming mesh
            input.HoleSeeds.Add(new Vector2d(2, 2));
            var r = new QualityMesh2 { SteinerLimit = 0, Conforming = true }.Compute(input);
            Assert.True(r.Mesh.SteinerLimitReached);
            Assert.Equal(0, r.Mesh.TriangleCount);
            Assert.Equal(Triangulation2Status.Empty, r.Status);
        }

        static List<Vector3d> Rect(double x0, double x1, double y0, double y1, double z) => new List<Vector3d> {
            new Vector3d(x0, y0, z), new Vector3d(x1, y0, z), new Vector3d(x1, y1, z), new Vector3d(x0, y1, z) };

        static QualityMesh2 Limited() => new QualityMesh2 { MinAngle = 0, MaxArea = 1, SteinerLimit = 5 };

        [Fact]
        public void ContourLoft_KeepsAPointLimitCap_AndSaysSo()
        {
            var lower = Rect(0, 10, 0, 10, 0);
            var upper = Rect(0, 10, 0, 10, 5);
            var loft = new ContourLoft { Caps = true, CapMesher = Limited() };
            var r = loft.Compute(lower, upper);
            Assert.True(r.Status == ContourLoftStatus.Success, r.Status + ": " + r.Reason);
            Assert.True(r.PointLimitReached);
            Assert.Equal("", gs.MeshRobustRepair.NotCleanReason(r.Mesh));
            loft.CapMesher = null;
            var plain = loft.Compute(lower, upper);
            Assert.Equal(ContourLoftStatus.Success, plain.Status);
            Assert.False(plain.PointLimitReached);
        }

        [Theory]
        [InlineData(true)]
        [InlineData(false)]
        public void ContourLoftStack_KeepsAPointLimitMesh_AndSaysSo(bool saddle)
        {
            var slices = new List<IList<IList<Vector3d>>> {
                new List<IList<Vector3d>> { Rect(0, 100, 0, 40, 0) },
                new List<IList<Vector3d>> { Rect(10, 40, 10, 30, 10), Rect(60, 90, 10, 30, 10) } };
            var loft = new ContourLoftStack { CapEnds = true, LoweredSaddle = saddle };
            if (saddle) loft.SaddleMesher = Limited(); else loft.CapMesher = Limited();
            var r = loft.Compute(slices);
            Assert.True(r.Status == ContourLoftStackStatus.Success, r.Status + ": " + r.Reason);
            Assert.True(r.PointLimitReached);
            Assert.Equal("", gs.MeshRobustRepair.NotCleanReason(r.Mesh));
            loft.SaddleMesher = null; loft.CapMesher = null;
            var plain = loft.Compute(slices);
            Assert.Equal(ContourLoftStackStatus.Success, plain.Status);
            Assert.False(plain.PointLimitReached);
        }
    }
}
