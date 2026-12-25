using System;
using System.Linq;
using g3;
using gs;
using Xunit;
using static geometry3Sharp.Tests.SolidPlaneCutSeamTests;

namespace geometry3Sharp.Tests
{
    // #3922: SolidPlaneCut.CutFacesMatch, and the cut face that MeshPlaneCut.FillHolesLike takes from the other half
    public class SolidPlaneCutFacesMatchTests
    {
        // a ring around z: a cut through it has two loops side by side, or one inside the other
        static DMesh3 Torus()
        {
            const int around = 24, n = 12;
            var mesh = new DMesh3();
            for (int i = 0; i < around; ++i) {
                double a = 2 * Math.PI * i / around;
                for (int j = 0; j < n; ++j) {
                    double b = 2 * Math.PI * j / n, r = 3 + Math.Cos(b);
                    mesh.AppendVertex(new Vector3d(r * Math.Cos(a), r * Math.Sin(a), Math.Sin(b)));
                }
            }
            for (int i = 0; i < around; ++i)
                for (int j = 0; j < n; ++j) {
                    int k = (i + 1) % around, l = (j + 1) % n;
                    mesh.AppendTriangle(i * n + j, k * n + j, k * n + l);
                    mesh.AppendTriangle(i * n + j, k * n + l, i * n + l);
                }
            Assert.Equal("", MeshRobustRepair.NotCleanReason(mesh));
            return mesh;
        }

        static DMesh3 Solid(string name)
        {
            switch (name) {
                case "box": return Box(3, 1, 0.8, new Vector3d(0.25, -0.4, 0.15), 35);
                case "ring": return Torus();
                case "holes": return SolidPlaneCutTests.Plate();
                default: return SolidPlaneCutTests.TwoRidges();
            }
        }

        static SolidPlaneCut Cut(DMesh3 solid, Vector3d origin, Vector3d normal, bool exact = false)
        {
            var cut = new SolidPlaneCut(solid, origin, normal) { SkipFastPath = exact };
            Assert.True(cut.Compute(), cut.Error);
            return cut;
        }

        // one fan, two loops side by side, a loop in a loop, and loops that are not star-shaped; every frame, and the same meshes at the 2^k scales
        [Theory]
        [InlineData("box", 1, 0, 0)]
        [InlineData("box", 0.3, 0.9, -0.2)]
        [InlineData("ring", 0, 0, 1)]
        [InlineData("ring", 1, 0.2, 0.1)]
        [InlineData("holes", 0.05, 0.1, 1)]
        [InlineData("holes", 1, 0, 0)]
        [InlineData("ridges", 0.02, 0.1, 1)]
        public void SameTriangles_InEveryFrame(string name, double x, double y, double z)
        {
            DMesh3 solid = Solid(name);
            Vector3d normal = new Vector3d(x, y, z).Normalized, origin = solid.CachedBounds.Center + new Vector3d(0.013, 0.017, 0.011);
            SolidPlaneCut first = Cut(solid, origin, normal);
            Assert.False(first.IsExact);
            foreach (Similarity s in Similarity.All()) {
                DMesh3 moved = Invariance.Transformed(solid, s);
                SolidPlaneCut cut = Cut(moved, s.Apply(origin), s.ApplyDirection(normal));
                if (s.Name == Similarity.RotatedUtmMillimetre.Name) {      // (its coordinates are too coarse for the plain cut)
                    Assert.True(cut.IsExact);
                    Assert.False(cut.CutFacesMatch);
                    continue;
                }
                Assert.True(cut.CutFacesMatch, s.Name);
                AssertSharedCutFace(moved, cut, 0.01);
                Assert.Equal("", MeshRobustRepair.NotCleanReason(cut.Kept));
                Assert.Equal("", MeshRobustRepair.NotCleanReason(cut.Removed));
                if (!s.IsExact)
                    continue;
                foreach (var (a, b) in new[] { (first.Kept, cut.Kept), (first.Removed, cut.Removed) }) {
                    Assert.Equal(a.Triangles(), b.Triangles());
                    Assert.Equal(a.Vertices().Select(v => s.Scale * v), b.Vertices());
                }
            }
        }

        [Fact]
        public void SaysWhereTheFacesNeedNotMatch()
        {
            DMesh3 box = Box(3, 1, 0.8, Vector3d.Zero, 0);
            Vector3d origin = new Vector3d(1.3, 0.4, 0.4);
            var cut = new SolidPlaneCut(box, origin, Vector3d.AxisX);
            Assert.False(cut.CutFacesMatch);
            Assert.True(cut.Compute());
            Assert.True(cut.CutFacesMatch);
            // (nothing of a run before stays)
            cut.ComputeRemoved = false;
            Assert.True(cut.Compute());
            Assert.False(cut.CutFacesMatch);
            cut.ComputeRemoved = true;
            cut.PlaneNormal = Vector3d.Zero;
            Assert.False(cut.Compute());
            Assert.False(cut.CutFacesMatch);

            Assert.True(Cut(box, new Vector3d(5, 0, 0), Vector3d.AxisX).CutFacesMatch);      // (beside the solid: no cut face)
            SolidPlaneCut layer = Cut(box, new Vector3d(3 - 1e-12, 0, 0), Vector3d.AxisX);
            Assert.Equal(SolidPlaneCut.HalfKind.Empty, layer.RemovedKind);
            Assert.False(layer.CutFacesMatch);
            SolidPlaneCut exact = Cut(box, origin, Vector3d.AxisX, true);
            Assert.True(exact.IsExact);
            Assert.False(exact.CutFacesMatch);
        }

        [Fact]
        public void CutFacesHaveTheirGroupOnBothSides()
        {
            DMesh3 box = Box(3, 1, 0.8, Vector3d.Zero, 35);
            box.EnableTriangleGroups(4);
            SolidPlaneCut cut = Cut(box, box.CachedBounds.Center, new Vector3d(1, 2, 0).Normalized);
            Assert.True(cut.CutFacesMatch);
            Assert.Equal(5, cut.CutGroupID);
            double[] areas = new[] { cut.Kept, cut.Removed }.Select(h => h.TriangleIndices().Where(t => h.GetTriangleGroup(t) == 5).Sum(h.GetTriArea)).ToArray();
            Assert.Equal(SharedArea(cut.Kept, cut.Removed), areas[0], 12);
            Assert.Equal(areas[0], areas[1], 12);
        }

        // a far origin of the plane, and the exact way: the corners still have the coordinate of the plane
        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void AcrossAnAxis_FarOriginAndExactWay_InThePlane(bool exact)
        {
            DMesh3 box = Box(3, 2.6, 0.8, new Vector3d(0.1, 0.2, 0.3), 35);
            for (int i = 0; i < 25; ++i) {      // (most of the small ones are changed by the way to the center of the box and back)
                double x = 0.1071 * i - 0.05;
                foreach (Vector3d origin in new[] { new Vector3d(x, 1e5, -3e4), new Vector3d(x, 0.3, 0.2) }) {
                    SolidPlaneCut cut = Cut(box, origin, Vector3d.AxisX, exact);
                    Assert.Equal(exact, cut.IsExact);
                    foreach (DMesh3 half in new[] { cut.Kept, cut.Removed }) {
                        double[] near = half.Vertices().Select(v => v.x).Where(c => Math.Abs(c - x) < 1e-6).ToArray();
                        Assert.True(near.Length >= 3);
                        Assert.All(near, c => Assert.Equal(x, c));
                    }
                }
            }
        }

        // a corner of the solid within the rounding of a plane across an axis counts as on it, and is moved onto it in both halves
        [Fact]
        public void AcrossAnAxis_ACornerBesideThePlaneIsMovedOntoIt()
        {
            DMesh3 box = Box(3, 2.6, 0.8, new Vector3d(5, 6, 7), 35);
            Vector3d corner = box.GetVertex(0), before = corner;
            int id = 0;
            foreach (int vid in box.VertexIndices())
                if (Math.Abs(box.GetVertex(vid).x - box.CachedBounds.Center.x) < Math.Abs(corner.x - box.CachedBounds.Center.x)) {
                    corner = before = box.GetVertex(vid);
                    id = vid;
                }
            double x = corner.x + 3 * MathUtil.Epsilon * 4;
            Assert.NotEqual(x, corner.x);
            SolidPlaneCut cut = Cut(box, new Vector3d(x, 6, 7), Vector3d.AxisX);
            Assert.False(cut.IsExact);
            Assert.Equal(before, box.GetVertex(id));
            corner.x = x;
            Assert.Contains(corner, cut.Kept.Vertices());
            Assert.Contains(corner, cut.Removed.Vertices());
            Assert.DoesNotContain(before, cut.Kept.Vertices().Concat(cut.Removed.Vertices()));
            // (the plain cut leaves the corners of the mesh where they are)
            var plain = new MeshPlaneCut(new DMesh3(box), new Vector3d(x, 6, 7), Vector3d.AxisX);
            Assert.True(plain.Cut() && plain.FillHoles());
            Assert.Contains(before, plain.Mesh.Vertices());
        }

        // new points take free ids of the mesh, others in each half than the middle of the fan
        [Fact]
        public void MeshWithFreeIds_SameTriangles()
        {
            DMesh3 mesh = Torus();
            DMesh3 extra = Box(1, 1, 1, new Vector3d(9, 9, 9), 0);
            var with = new DMesh3();
            MeshEditor.Append(with, extra);
            int first = with.MaxVertexID;
            MeshEditor.Append(with, mesh);
            for (int v = 0; v < first; ++v)
                with.RemoveVertex(v, true, false);
            Assert.False(with.IsCompact);
            SolidPlaneCut cut = Cut(with, new Vector3d(0.01, 0.02, 0.03), new Vector3d(1, 0.2, 0.1).Normalized);
            Assert.True(cut.CutFacesMatch);
            AssertSharedCutFace(mesh, cut, 0.01);
        }

        static MeshPlaneCut Side(DMesh3 solid, Vector3d normal)
        {
            var cut = new MeshPlaneCut(new DMesh3(solid), solid.CachedBounds.Center, normal);
            Assert.True(cut.Cut());
            return cut;
        }

        [Fact]
        public void FillHolesLike_RefusesACutFaceThatDoesNotFit()
        {
            DMesh3 box = Box(3, 1, 0.8, new Vector3d(1, 2, 3), 35);
            Vector3d normal = new Vector3d(1, 2, 0.3).Normalized;
            MeshPlaneCut one = Side(box, normal);
            Assert.True(one.FillHoles(0));
            Assert.True(Side(box, -normal).FillHolesLike(one, 0));

            MeshPlaneCut moved = Side(box, -normal);      // a corner in another place
            int corner = moved.CutLoops[0].Vertices[0];
            moved.Mesh.SetVertex(corner, moved.Mesh.GetVertex(corner) + new Vector3d(1e-15, 1e-15, 1e-15) * 8);
            Assert.False(moved.FillHolesLike(one, 0));

            MeshPlaneCut missing = Side(box, -normal);      // a corner that this half does not have
            missing.Mesh.RemoveVertex(missing.CutLoops[0].Vertices[1], true, false);
            Assert.False(missing.FillHolesLike(one, 0));

            // two boxes, one in the other, that face the same way: their cut faces lie on each other
            var nested = new DMesh3(box);
            MeshEditor.Append(nested, Box(1.5, 0.5, 0.4, box.CachedBounds.Center - 0.5 * (box.GetVertex(6) - box.GetVertex(0)) * 0.5, 35));
            MeshPlaneCut inner = Side(nested, normal), outer = Side(nested, -normal);
            Assert.Equal(2, inner.CutLoops.Count);
            Assert.False(inner.FillHoles(0));
            Assert.False(outer.FillHolesLike(inner, 0));
            Assert.True(outer.CapNotClean);

            MeshPlaneCut part = Side(box, normal);      // a cut face that leaves a loop open
            Assert.True(part.FillHoles(0));
            part.LoopFillTriangles[0] = part.LoopFillTriangles[0].Skip(1).ToArray();
            Assert.False(Side(box, -normal).FillHolesLike(part, 0));
        }
    }
}
