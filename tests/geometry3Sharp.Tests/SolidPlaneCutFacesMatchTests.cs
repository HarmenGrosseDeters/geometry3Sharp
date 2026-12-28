using System;
using System.Collections.Generic;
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

        // two balls and a bar that cross: only the exact way gives halves. They were cut with a box each, and in most frames
        // some planes gave cut faces without a triangle in common (#4407)
        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void ExactWay_NearlyTheSameCutFace(string frame)
        {
            Similarity f = Similarity.ByName(frame);
            DMesh3 solid = SolidPlaneCutSeamTests.Box(3.4, 0.6, 0.8, new Vector3d(0.3, 0.2, 0.1), 40);
            foreach ((double radius, Vector3d center) in new[] { (1, Vector3d.Zero), (0.8, new Vector3d(0.7, 0.3, -0.2)) }) {
                DMesh3 ball = new Sphere3Generator_NormalizedCube { Radius = radius, EdgeVertices = 6, NoSharedVertices = false }.Generate().MakeDMesh();
                MeshTransforms.Translate(ball, center);
                MeshEditor.Append(solid, ball);
            }
            DMesh3 moved = Invariance.Transformed(solid, f);
            var random = new Random(4407);
            for (int i = 0; i < 10; ++i) {
                Vector3d normal = new Vector3d(random.NextDouble() - 0.5, random.NextDouble() - 0.5, random.NextDouble() - 0.5), on = new Vector3d(0.21, 0.12, 0.07);
                var cut = new SolidPlaneCut(moved, f.Apply(on), f.ApplyDirection(normal)) { TagCutFaces = true };
                Assert.True(cut.Compute(), cut.Error);
                Assert.True(cut.IsExact);
                Assert.Equal("", MeshRobustRepair.NotCleanReason(cut.Kept));
                Assert.Equal("", MeshRobustRepair.NotCleanReason(cut.Removed));
                double face = cut.Removed.TriangleIndices().Where(t => cut.Removed.GetTriangleGroup(t) == cut.CutGroupID).Sum(cut.Removed.GetTriArea);
                Assert.True(face > 0.1 * SolidPlaneCutSeamTests.Area(cut.Removed), "no cut face");
                Assert.InRange(SolidPlaneCutSeamTests.SharedArea(cut.Kept, cut.Removed) / face, 0.99, 1 + 1e-9);
                if (!f.IsExact)
                    continue;
                // (the same bits at a scale of 2^k)
                var plain = new SolidPlaneCut(solid, on, normal) { TagCutFaces = true };
                Assert.True(plain.Compute(), plain.Error);
                Assert.True(Invariance.Transformed(plain.Removed, f).IsSameMesh(cut.Removed, true, true));
            }
        }

        // Without Removed the exact way computes the half on the other side as a check where nothing is kept. The thin rest on the kept side, which the rounding
        // can spoil, says nothing about the input: this cut would be refused with it.
        [Fact]
        public void ExactWay_NothingKept_AndRemovedNotAsked()
        {
            var at = new Vector3d(350000, 5650000, 100);
            DMesh3 solid = new Sphere3Generator_NormalizedCube { Radius = 40, EdgeVertices = 4, NoSharedVertices = false }.Generate().MakeDMesh();
            var box = new TrivialBox3Generator { Box = new Box3d(new AxisAlignedBox3d(new Vector3d(-8, -8, -60), new Vector3d(12, 12, 60))), NoSharedVertices = false };
            MeshEditor.Append(solid, box.Generate().MakeDMesh());
            MeshTransforms.Translate(solid, at);
            var normal = new Vector3d(-0.5410596926528644, -0.83798017594963, -0.07101854477398918);
            Vector3d lowest = solid.Vertices().OrderBy(v => (v - at).Dot(normal)).First();
            foreach (bool removed in new[] { false, true }) {
                var cut = new SolidPlaneCut(solid, lowest + 1e-12 * solid.CachedBounds.DiagonalLength * normal, normal) { SkipFastPath = true, ComputeRemoved = removed };
                Assert.True(cut.Compute(), cut.Error);
                Assert.True(cut.IsExact);
                Assert.Equal(0, cut.Kept.TriangleCount);
            }
        }

        // the box of the half-space reaches 4 diagonals below its top: for a plane further away the top stays near the solid
        [Fact]
        public void ExactWay_APlaneFarOutside_CutsNothingOff()
        {
            DMesh3 solid = new TrivialBox3Generator { Box = new Box3d(new AxisAlignedBox3d(new Vector3d(0, 0, 0), new Vector3d(4, 4, 4))), NoSharedVertices = false }.Generate().MakeDMesh();
            MeshEditor.Append(solid, new TrivialBox3Generator { Box = new Box3d(new AxisAlignedBox3d(new Vector3d(1, 1, 2), new Vector3d(3, 3, 6))), NoSharedVertices = false }.Generate().MakeDMesh());
            double d = solid.CachedBounds.DiagonalLength;
            var cut = new SolidPlaneCut(solid, new Vector3d(2, 2, 3 + 3.9 * d), Vector3d.AxisZ);
            Assert.True(cut.Compute(), cut.Error);
            Assert.True(cut.IsExact);
            Assert.Equal(0, cut.Removed.TriangleCount);
            Assert.Equal(64 + 2 * 2 * 2, MeshMeasurements.VolumeArea(cut.Kept, cut.Kept.TriangleIndices(), cut.Kept.GetVertex).x, 9);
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

        // a box around center with side 2 in x and y, from bottom to top, and three corners in the wall y = center.y - 1: at x from the center and height over z
        static DMesh3 BoxWithWallCorners(Vector3d center, double bottom, double top, double z, params (double, double)[] corners)
        {
            var mesh = new DMesh3();
            foreach (double y in new[] { -1.0, 1.0 })
                foreach (var (x, h) in new[] { (-1, bottom), (1, bottom), (1, top), (-1, top) })
                    mesh.AppendVertex(new Vector3d(center.x + x, center.y + y, h));
            foreach (var (x, h) in corners)
                mesh.AppendVertex(new Vector3d(center.x + x, center.y - 1, z + h));
            foreach (Index3i t in new[] {
                new Index3i(8, 9, 10), new Index3i(0, 1, 9), new Index3i(0, 9, 8), new Index3i(1, 2, 9), new Index3i(9, 2, 10), new Index3i(10, 2, 3), new Index3i(10, 3, 8), new Index3i(8, 3, 0),
                new Index3i(4, 6, 5), new Index3i(4, 7, 6), new Index3i(0, 4, 5), new Index3i(0, 5, 1), new Index3i(1, 5, 6), new Index3i(1, 6, 2),
                new Index3i(2, 6, 7), new Index3i(2, 7, 3), new Index3i(3, 7, 4), new Index3i(3, 4, 0) })
                mesh.AppendTriangle(t);
            return mesh;
        }

        // three corners within the rounding of the plane, in a thin triangle of a wall: moved onto the plane they are in one line, so they stay where they are
        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void AcrossAnAxis_CornersThatWouldFoldAWallStay(bool beside)
        {
            DMesh3 mesh = BoxWithWallCorners(new Vector3d(3e5, 4e5, 5e5), 5e5 - 1, 5e5 + 1, 500000.01, (-0.37274, -1.6974e-9), (0.87941, 9.2584e-10), (0.4734, 3.9703e-10));
            Assert.Equal("", MeshRobustRepair.NotCleanReason(mesh));
            Vector3d wall = mesh.GetVertex(10);
            if (beside) {      // (a second part, with a last corner that is in the plane already)
                int v = mesh.AppendVertex(new Vector3d(3e5 + 3, 4e5, 5e5 - 1));
                mesh.AppendVertex(new Vector3d(3e5 + 4, 4e5, 5e5 - 1));
                mesh.AppendVertex(new Vector3d(3e5 + 3, 4e5 + 1, 5e5 - 1));
                mesh.AppendVertex(new Vector3d(3e5 + 3, 4e5, 500000.01));
                mesh.AppendTriangle(v, v + 2, v + 1);
                mesh.AppendTriangle(v, v + 1, v + 3);
                mesh.AppendTriangle(v + 1, v + 2, v + 3);
                mesh.AppendTriangle(v + 2, v, v + 3);
            }
            SolidPlaneCut cut = Cut(mesh, new Vector3d(3e5, 4e5, 500000.01), Vector3d.AxisZ);
            Assert.False(cut.IsExact);
            // (that triangle counts as in the plane, so each half has it, and a cut face on another side of it)
            Assert.False(cut.CutFacesMatch);
            foreach (DMesh3 half in new[] { cut.Kept, cut.Removed }) {
                Assert.Equal("", MeshRobustRepair.NotCleanReason(half));
                Assert.Contains(wall, half.Vertices());
            }
        }

        // only the second half is folded then: the second try gives both again, with one cut face
        [Fact]
        public void AcrossAnAxis_ACornerThatFoldsTheSecondHalf_BothAreCutAgain()
        {
            var center = new Vector3d(1e5, 1.3e5, 1.7e5);
            double z = center.z + 0.01;
            DMesh3 mesh = BoxWithWallCorners(center, center.z - 1, center.z + 1, z, (-0.8463121124805184, 8.731149137020111e-11), (0.5343122310587205, 6.111804395914078e-10),
                (-0.41052574226341676, 3.7834979593753815e-10));
            SolidPlaneCut cut = Cut(mesh, new Vector3d(center.x, center.y, z), Vector3d.AxisZ);
            Assert.False(cut.IsExact);
            Assert.True(cut.CutFacesMatch);
            AssertSharedCutFace(mesh, cut, 0.05);
            AssertTaggedOnBothHalves(mesh, cut);
        }

        // with TagCutFaces the same halves, and the cut face marked in both
        static void AssertTaggedOnBothHalves(DMesh3 mesh, SolidPlaneCut plain)
        {
            Assert.False(mesh.HasTriangleGroups);
            var cut = new SolidPlaneCut(mesh, plain.PlaneOrigin, plain.PlaneNormal) { TagCutFaces = true };
            Assert.True(cut.Compute(), cut.Error);
            Assert.Equal(plain.CutFacesMatch, cut.CutFacesMatch);
            foreach ((DMesh3 half, DMesh3 same) in new[] { (cut.Kept, plain.Kept), (cut.Removed, plain.Removed) }) {
                Assert.True(half.IsSameMesh(same, true));
                Assert.True(half.HasTriangleGroups);
                List<int> marked = half.TriangleIndices().Where(t => half.GetTriangleGroup(t) == cut.CutGroupID).ToList();
                Assert.NotEmpty(marked);
                Assert.All(marked, t => Assert.True(Math.Abs(half.GetTriNormal(t).Dot(plain.PlaneNormal.Normalized)) > 0.99));
            }
        }

        // the same with nothing but a thin layer on one side: that half is empty, whichever it is, and the other keeps its corners
        [Theory]
        [InlineData(1)]
        [InlineData(-1)]
        public void AcrossAnAxis_ALayerBesideCornersThatFold_IsEmpty(int up)
        {
            const double z = 9000.01;
            DMesh3 mesh = BoxWithWallCorners(new Vector3d(1e4, 5e3, 9e3), z - 1, z + 5.27e-11, z, (-0.8176, -3.0445e-11), (0.7024, 2.1153e-11), (-0.4639, 2.0149e-11));
            SolidPlaneCut cut = Cut(mesh, new Vector3d(1e4, 5e3, z), up * Vector3d.AxisZ);
            Assert.False(cut.IsExact);
            Assert.Equal(SolidPlaneCut.HalfKind.Empty, up > 0 ? cut.RemovedKind : cut.KeptKind);
            Assert.Equal(SolidPlaneCut.HalfKind.Solid, up > 0 ? cut.KeptKind : cut.RemovedKind);
        }

        // where a layer counts as empty, the other half still has its corners in the plane, and it is the same without the second half
        [Fact]
        public void AcrossAnAxis_BesideALayer_TheCornersAreInThePlane()
        {
            DMesh3 mesh = Block(new Vector3d(-1, -1, -1), new Vector3d(0, 0, 0.3 + 2e-12));
            MeshEditor.Append(mesh, Block(new Vector3d(0.5, -1, -1), new Vector3d(1.5, 0, 0.3 - 8.9e-16)));
            var cut = new SolidPlaneCut(mesh, new Vector3d(0, 0, 0.3), Vector3d.AxisZ);
            Assert.True(cut.Compute(), cut.Error);
            Assert.Equal(SolidPlaneCut.HalfKind.Empty, cut.RemovedKind);
            Assert.False(cut.IsExact);
            Assert.True(cut.Kept.Vertices().Count(v => v.z == 0.3) >= 8);
            Assert.All(cut.Kept.Vertices(), v => Assert.True(v.z == 0.3 || v.z < 0));
            Vector3d[] both = cut.Kept.Vertices().ToArray();
            cut.ComputeRemoved = false;
            Assert.True(cut.Compute());
            Assert.Equal(both, cut.Kept.Vertices());
            cut = new SolidPlaneCut(mesh, new Vector3d(0, 0, 0.3), -Vector3d.AxisZ);
            Assert.True(cut.Compute(), cut.Error);
            Assert.Equal(SolidPlaneCut.HalfKind.Empty, cut.KeptKind);
            Assert.All(cut.Removed.Vertices(), v => Assert.True(v.z == 0.3 || v.z < 0));
        }

        static DMesh3 Block(Vector3d min, Vector3d max)
        {
            DMesh3 box = Box(1, 1, 1, Vector3d.Zero, 0);
            Vector3d middle = box.CachedBounds.Center;
            foreach (int vid in box.VertexIndices()) {
                Vector3d v = box.GetVertex(vid);
                box.SetVertex(vid, new Vector3d(v.x < middle.x ? min.x : max.x, v.y < middle.y ? min.y : max.y, v.z < middle.z ? min.z : max.z));
            }
            return box;
        }

        // the middle of a cap is moved into the plane only where its loop is there: not where the loop goes around a part that was not cut
        [Fact]
        public void PlainCut_ALoopOutsideThePlaneKeepsTheMiddleOfItsCap()
        {
            DMesh3 box = Box(2, 2, 2, Vector3d.Zero, 30);
            MeshTransforms.Translate(box, -box.CachedBounds.Center);
            var cut = new MeshPlaneCut(box, new Vector3d(0.6, 0, 0), Vector3d.AxisX) { CutFaceSet = new MeshFaceSelection(box) };
            cut.CutFaceSet.Select(box.TriangleIndices().Where(t => box.GetTriCentroid(t).x < 0.1));
            Assert.True(cut.Cut());
            Assert.Contains(cut.CutLoops, l => l.Vertices.Max(v => box.GetVertex(v).x) > 0.7);
            var before = new HashSet<int>(box.VertexIndices());
            cut.FillHoles(0);
            AssertMiddles(cut, before);

            // nor where the mesh was moved before the fill, however little
            foreach (double up in new[] { 10, 1e-9 }) {
                box = Box(2, 2, 2, Vector3d.Zero, 0);
                cut = new MeshPlaneCut(box, new Vector3d(0, 0, 0.3), Vector3d.AxisZ);
                Assert.True(cut.Cut());
                MeshTransforms.Translate(box, new Vector3d(0, 0, up));
                before = new HashSet<int>(box.VertexIndices());
                Assert.True(cut.FillHoles(0));
                AssertMiddles(cut, before);
                Assert.Equal("", MeshRobustRepair.NotCleanReason(box));
            }
        }

        // each new vertex is the mean of its loop
        static void AssertMiddles(MeshPlaneCut cut, HashSet<int> before)
        {
            Vector3d[] added = cut.Mesh.VertexIndices().Where(v => !before.Contains(v)).Select(cut.Mesh.GetVertex).ToArray();
            Assert.NotEmpty(added);
            Assert.All(added, m => Assert.Contains(cut.CutLoops, l => {
                Vector3d sum = Vector3d.Zero;
                foreach (int v in l.Vertices)
                    sum += cut.Mesh.GetVertex(v);
                return (sum / l.VertexCount).EpsilonEqual(m, 1e-14);
            }));
        }

        // a closed piece of two triangles is clipped at the plane: its new corners keep the coordinate that both ends share, and have that of the plane
        [Fact]
        public void PlainCut_TwoTrianglePiece_NewCornersAreExact()
        {
            for (int i = 1; i < 50; ++i) {
                double x = 0.0371 * i, y = 0.1 + 0.013 * i;
                var mesh = new DMesh3();
                mesh.AppendVertex(new Vector3d(-0.3, y, 0.2));
                mesh.AppendVertex(new Vector3d(2.1, y, 0.9));
                mesh.AppendVertex(new Vector3d(-0.7, y, 1.3));
                mesh.AppendTriangle(0, 1, 2);
                mesh.AppendTriangle(0, 2, 1);
                var cut = new MeshPlaneCut(mesh, new Vector3d(x, 0, 0), Vector3d.AxisX);
                Assert.True(cut.Cut());
                Assert.Equal(2, mesh.Vertices().Count(v => v.x == x));
                Assert.All(mesh.Vertices(), v => Assert.Equal(y, v.y));
            }
        }

        // coordinates near their rounding: the short edges of the cut collapse another way in the second half, so the cut face of the first does not fit. The
        // second half gets its own then, and CutFacesMatch says so
        [Fact]
        public void ACutFaceThatDoesNotFit_TheSecondHalfGetsItsOwn()
        {
            DMesh3 sphere = new Sphere3Generator_NormalizedCube { Radius = 1, EdgeVertices = 6, NoSharedVertices = false }.Generate().MakeDMesh();
            sphere.DiscardTriangleGroups();
            MeshTransforms.Translate(sphere, new Vector3d(-26430548.57683859, 42410482.32298833, 39786067.460564));
            SolidPlaneCut cut = Cut(sphere, new Vector3d(-26430549.24016241, 42410481.659664996, 39786067.80697355), new Vector3d(0.5475030629175344, 0.7815665547810343, -0.2989884889818049));
            Assert.False(cut.IsExact);
            Assert.False(cut.CutFacesMatch);
            Assert.Equal(SolidPlaneCut.HalfKind.Solid, cut.KeptKind);
            Assert.Equal(SolidPlaneCut.HalfKind.Solid, cut.RemovedKind);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(cut.Removed));
            AssertTaggedOnBothHalves(sphere, cut);
        }
    }
}
