using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;
using CutStatus = gs.SolidPlaneCut.CutStatus;
using HalfKind = gs.SolidPlaneCut.HalfKind;

namespace geometry3Sharp.Tests
{
    // #3366: both halves are closed and right, or the cut is refused
    public class SolidPlaneCutTests
    {
        static DMesh3 Box(double x0, double y0, double z0, double x1, double y1, double z1)
        {
            var min = new Vector3d(x0, y0, z0);
            var max = new Vector3d(x1, y1, z1);
            return new TrivialBox3Generator() { Box = new Box3d(0.5 * (min + max), 0.5 * (max - min)), NoSharedVertices = false }.Generate().MakeDMesh();
        }

        static DMesh3 Sphere(double radius)
        {
            return new Sphere3Generator_NormalizedCube() { Radius = radius, EdgeVertices = 6, NoSharedVertices = false }.Generate().MakeDMesh();
        }

        static DMesh3 Inward(DMesh3 mesh)
        {
            mesh.ReverseOrientation();
            return mesh;
        }

        static DMesh3 Join(params DMesh3[] parts)
        {
            var mesh = new DMesh3();
            foreach (DMesh3 part in parts)
                MeshEditor.Append(mesh, part);
            return mesh;
        }

        static DMesh3 Boolean(DMesh3 a, DMesh3 b, ExactMeshBoolean.Operations op)
        {
            var boolean = new ExactMeshBoolean(a, b, op);
            Assert.True(boolean.Compute());
            return boolean.Result;
        }

        // a plate with four square holes
        internal static DMesh3 Plate()
        {
            DMesh3 plate = Box(0, 0, 0, 7, 7, 1);
            for (int i = 0; i < 4; ++i) {
                double x = 1 + 3 * (i % 2), y = 1 + 3 * (i / 2);
                plate = Boolean(plate, Box(x, y, -1, x + 2, y + 2, 2), ExactMeshBoolean.Operations.Difference);
            }
            return plate;
        }

        // a bar with a V notch in its top: two ridges of height 2, the valley and the ends at height 1
        internal static DMesh3 TwoRidges()
        {
            double[] top = { 1, 2, 1, 2, 1 };
            int n = top.Length;
            var mesh = new DMesh3();
            for (int row = 0; row < 4; ++row)
                for (int i = 0; i < n; ++i)
                    mesh.AppendVertex(new Vector3d(i, row % 2, row < 2 ? top[i] : 0));
            void Quad(int a, int b, int c, int d) { mesh.AppendTriangle(a, b, c); mesh.AppendTriangle(a, c, d); }
            for (int i = 0; i + 1 < n; ++i) {
                Quad(i, i + 1, n + i + 1, n + i);
                Quad(2 * n + i, 3 * n + i, 3 * n + i + 1, 2 * n + i + 1);
                Quad(2 * n + i, 2 * n + i + 1, i + 1, i);
                Quad(3 * n + i + 1, 3 * n + i, n + i, n + i + 1);
            }
            Quad(0, n, 3 * n, 2 * n);
            Quad(2 * n - 1, n - 1, 3 * n - 1, 4 * n - 1);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(mesh));
            return mesh;
        }

        static double Volume(DMesh3 mesh)
        {
            return mesh.TriangleCount == 0 ? 0 : MeshMeasurements.VolumeArea(mesh, mesh.TriangleIndices(), mesh.GetVertex).x;
        }

        static SolidPlaneCut Cut(DMesh3 mesh, Vector3d origin, Vector3d normal, bool exact = false)
        {
            var before = new DMesh3(mesh);
            var cut = new SolidPlaneCut(mesh, origin, normal) { SkipFastPath = exact };
            Assert.True(cut.Compute(), cut.Status + " " + cut.Error);
            Assert.True(mesh.IsSameMesh(before, true), "the input changed");
            Assert.Equal(CutStatus.Success, cut.Status);
            CheckHalf(cut.Kept, cut.KeptKind, origin, normal, mesh);
            CheckHalf(cut.Removed, cut.RemovedKind, origin, -normal, mesh);
            return cut;
        }

        static void CheckHalf(DMesh3 half, HalfKind kind, Vector3d origin, Vector3d normal, DMesh3 input)
        {
            if (half.TriangleCount == 0) {
                Assert.Equal(HalfKind.Empty, kind);
                return;
            }
            Assert.True(half.IsClosed());
            Assert.True(half.IsCompact);
            string reason = MeshRobustRepair.NotCleanReason(half);
            if (kind == HalfKind.SolidWithContacts)
                Assert.Equal("self-intersections", reason);
            else
                Assert.Equal("", reason);
            double size = input.CachedBounds.DiagonalLength;
            foreach (int vid in half.VertexIndices())
                Assert.True((half.GetVertex(vid) - origin).Dot(normal.Normalized) <= 2e-6 * size + 1e-15 * Math.Abs(origin.Dot(normal.Normalized)), "a vertex on the other side");
        }

        static void AssertVolumes(double kept, double removed, SolidPlaneCut cut)
        {
            double size = cut.Mesh.CachedBounds.DiagonalLength, tolerance = 1e-6 * size * size * size;
            Assert.InRange(Volume(cut.Kept), kept - tolerance, kept + tolerance);
            Assert.InRange(Volume(cut.Removed), removed - tolerance, removed + tolerance);
        }

        // what MeshPlaneCut alone returns as success
        static string PlainCutReason(DMesh3 mesh, Vector3d origin, Vector3d normal)
        {
            var copy = new DMesh3(mesh);
            var cut = new MeshPlaneCut(copy, origin, normal);
            Assert.True(cut.Cut() && cut.FillHoles());
            return MeshRobustRepair.NotCleanReason(copy);
        }

        [Fact]
        public void OrdinaryPlane_IsTheResultOfMeshPlaneCut()
        {
            DMesh3 sphere = Sphere(1);
            Vector3d origin = new Vector3d(0.1, 0.05, 0.2), normal = new Vector3d(1, 2, 3).Normalized;
            SolidPlaneCut cut = Cut(sphere, origin, normal);
            Assert.False(cut.IsExact);
            var plain = new MeshPlaneCut(new DMesh3(sphere), origin, normal);
            Assert.True(plain.Cut() && plain.FillHoles());
            Assert.True(new DMesh3(plain.Mesh, true).IsSameMesh(cut.Kept, true));
            double whole = Volume(sphere);
            AssertVolumes(whole - Volume(cut.Removed), whole - Volume(cut.Kept), cut);
            Assert.True(Volume(cut.Kept) > 0.5 * whole);
        }

        [Fact]
        public void PlaneThroughAHoleCorner_IsRight_WhereThePlainCutIsNot()
        {
            // the plane passes the corner (3, 1) of a hole at the top and runs into the hole below: the loop of the hole and the outer one share that vertex
            DMesh3 plate = Plate();
            Vector3d origin = new Vector3d(3, 1, 1), normal = new Vector3d(1, -1, -0.5).Normalized;
            Assert.NotEqual("", PlainCutReason(plate, origin, normal));
            SolidPlaneCut cut = Cut(plate, origin, normal);
            Assert.True(cut.IsExact);
            AssertVolumes(33 - Volume(cut.Removed), 33 - Volume(cut.Kept), cut);
        }

        [Fact]
        public void HollowSpacesStayHollow()
        {
            DMesh3 body = Join(Box(0, 0, 0, 6, 3, 3), Inward(Box(1, 1, 1, 2, 2, 2)), Inward(Box(4, 1, 1, 5, 2, 2)));
            foreach (bool exact in new[] { false, true }) {
                // through one hollow, and between the two
                AssertVolumes(13, 39, Cut(body, new Vector3d(1.5, 0, 0), Vector3d.AxisX, exact));
                SolidPlaneCut between = Cut(body, new Vector3d(3, 0, 0), Vector3d.AxisX, exact);
                AssertVolumes(26, 26, between);
                foreach (DMesh3 half in new[] { between.Kept, between.Removed }) {
                    var parts = new MeshConnectedComponents(half);
                    parts.FindConnectedT();
                    Assert.Equal(2, parts.Count);
                }
                // along a face of the hollows
                AssertVolumes(18, 34, Cut(body, new Vector3d(0, 0, 1), Vector3d.AxisZ, exact));
            }
        }

        [Theory]
        [InlineData(1e6)]
        [InlineData(1e14)]
        [InlineData(1e16)]
        [InlineData(1e300)]
        public void OriginFarAway_GivesTheSamePlane(double far)
        {
            // (MeshPlaneCut takes vertices as on the plane up to a distance that grows with the origin: it returned the whole box for both halves)
            DMesh3 box = Box(0, 0, 0, 1, 1, 1);
            foreach (bool exact in new[] { false, true }) {
                SolidPlaneCut cut = Cut(box, new Vector3d(far, -far, 0.25), Vector3d.AxisZ, exact);
                AssertVolumes(0.25, 0.75, cut);
                Assert.Equal(exact, cut.IsExact);
                Assert.Equal(HalfKind.Empty, Cut(box, new Vector3d(0, 0, -far), Vector3d.AxisZ, exact).KeptKind);
            }
            // a tilted plane: the distance of the box from it is lost in the rounding of a very large far
            Vector3d origin = new Vector3d(0.5 + 3 * far, 0.5, 0.5 - far), tilted = new Vector3d(1, 2, 3);
            if (far < 1e7)
                AssertVolumes(0.5, 0.5, Cut(box, origin, tilted));
            else
                AssertRefused(CutStatus.InvalidInput, box, origin, tilted);
        }

        [Fact]
        public void SolidFarFromTheOrigin_IsRight_UntilItsCoordinatesAreTooCoarse()
        {
            foreach (double at in new[] { 1e6, 1e9, 1e12 }) {
                SolidPlaneCut cut = Cut(Box(at, at, at, at + 1, at + 1, at + 1), new Vector3d(at, at, at + 0.5), Vector3d.AxisZ);
                AssertVolumes(0.5, 0.5, cut);
                Assert.Equal(at > 1e7, cut.IsExact);      // (at 1e9 MeshPlaneCut takes vertices up to 3.6e-6 beside the plane as on it)
            }
            foreach (double at in new[] { 1e13, 1e15 })
                AssertRefused(CutStatus.Failed, Box(at, at, at, at + 1, at + 1, at + 1), new Vector3d(at, at, at + 0.5), Vector3d.AxisZ);
            // the same for a solid with a component that the orientation rule flags: a hollow where two plates overlap
            DMesh3 Plates(double at) => Join(Box(at, at, at, at + 4, at + 4, at + 0.01), Box(at + 1, at + 1, at, at + 5, at + 5, at + 0.01),
                Inward(Box(at + 2, at + 2, at + 0.0025, at + 3, at + 3, at + 0.005)));
            AssertVolumes(0.115, 0.115, Cut(Plates(0), new Vector3d(2.5, 0, 0), Vector3d.AxisX));
            AssertRefused(CutStatus.Failed, Plates(1e13), new Vector3d(1e13 + 2.5, 1e13, 1e13), Vector3d.AxisX);
        }

        [Fact]
        public void ThinPlate_IsRightOrRefused()
        {
            // (the edge collapse of MeshPlaneCut is longer than some of these are thick: a clean half with 5/6 of the volume)
            Vector3d[] normals = { Vector3d.AxisX, Vector3d.AxisZ, new Vector3d(1, 2, 3) };
            foreach (double t in new[] { 1e-3, 1.2e-6, 1e-7 }) {
                foreach (Vector3d normal in normals) {
                    SolidPlaneCut cut = Cut(Box(0, 0, 0, 1, 1, t), new Vector3d(0.5, 0.5, t / 2), normal);
                    Assert.InRange(Volume(cut.Kept), 0.499 * t, 0.501 * t);
                    Assert.InRange(Volume(cut.Removed), 0.499 * t, 0.501 * t);
                }
            }
            // the rounding of the exact result moves its surface by more than 1 % of the thickness
            Vector3d slope = new Vector3d(0.01, 0.02, 1).Normalized;
            AssertRefused(CutStatus.Failed, Box(0, 0, 0, 1, 1, 1e-7), new Vector3d(0, 1, 0), -slope);
            // (from the other side the rounding of the smaller half is smaller: right, 3/4 and 1/4 of the plate up to 1e-11)
            SolidPlaneCut turned = Cut(Box(0, 0, 0, 1, 1, 1e-7), new Vector3d(0, 1, 0), slope);
            Assert.True(turned.IsExact);
            Assert.InRange(Volume(turned.Kept), 0.749e-7, 0.751e-7);
            Assert.InRange(Volume(turned.Removed), 0.249e-7, 0.251e-7);
            // (the exact way gave halves several times as thick as the plate at 1e-12)
            foreach (double t in new[] { 1e-9, 1e-12 })
                AssertRefused(CutStatus.Failed, Box(0, 0, 0, 1, 1, t), new Vector3d(0.5, 0.5, t / 2), Vector3d.AxisZ);
        }

        [Fact]
        public void InsideOutComponent_IsRefused_AlsoWhereTheOtherHalfIsNotComputed()
        {
            void Refused(double z, params DMesh3[] parts)
            {
                foreach (bool both in new[] { false, true }) {
                    var cut = new SolidPlaneCut(Join(parts), new Vector3d(0, 0, z), Vector3d.AxisZ) { ComputeRemoved = both };
                    Assert.False(cut.Compute());
                    Assert.Equal(CutStatus.InconsistentOrientation, cut.Status);
                }
            }
            Refused(-1, Inward(Box(0, 0, 0, 1, 1, 1)));
            Refused(2, Box(0, 0, 0, 1, 1, 1), Inward(Box(3, 0, 3, 4, 1, 4)));
            Refused(0.1, Box(0, 0, 0, 1, 1, 1), Inward(Box(1, 0, 0.25, 2, 1, 0.75)));                                       // touches a side
            Refused(1, Box(0, 0, 0, 2, 2, 4), Inward(Box(1, 1, 2, 3, 3, 5)));                                               // crosses
            Refused(0.5, Box(0, 0, 0, 5, 5, 5), Inward(Box(1, 1, 1, 4, 4, 4)), Inward(Box(2, 2, 2, 3, 3, 3)));      // in a hollow
            AssertVolumes(49.5, 49.5, Cut(Join(Box(0, 0, 0, 5, 5, 5), Inward(Box(1, 1, 1, 4, 4, 4)), Box(2, 2, 2, 3, 3, 3)), new Vector3d(0, 0, 2.5), Vector3d.AxisZ));
        }

        [Fact]
        public void HollowThatBreaksThroughTheSurface_IsRightOrRefused()
        {
            int right = 0;
            foreach (Vector3d shift in new[] { Vector3d.AxisX, Vector3d.AxisY, Vector3d.AxisZ, -Vector3d.AxisX, -Vector3d.AxisY, -Vector3d.AxisZ }) {
                DMesh3 hollow = Inward(Box(1, 1, 1, 2, 2, 2));
                Vector3d center = new Vector3d(1.5, 1.5, 1.5);
                foreach (int vid in hollow.VertexIndices())
                    if ((hollow.GetVertex(vid) - center).Dot(shift) > 0)
                        hollow.SetVertex(vid, hollow.GetVertex(vid) + 2 * shift);
                DMesh3 body = Join(Box(0, 0, 0, 3, 3, 3), hollow);
                foreach (bool computeRemoved in new[] { false, true }) {      // (the kept half alone does not meet the crossing)
                    var cut = new SolidPlaneCut(body, center, shift) { ComputeRemoved = computeRemoved };
                    if (!cut.Compute()) {
                        Assert.Equal(CutStatus.InconsistentOrientation, cut.Status);
                        continue;
                    }
                    ++right;
                    Assert.Equal(13, Volume(cut.Kept), 6);
                    CheckHalf(cut.Kept, cut.KeptKind, center, shift, body);
                    if (computeRemoved)
                        AssertVolumes(13, 12, cut);
                }
            }
            Assert.InRange(right, 4, 12);
        }

        // a clean half with a wrong volume is rare (ThinPlate_IsRightOrRefused has one), so the check is also tested on its own
        [Theory]
        [InlineData(1.0)]
        [InlineData(1048576.0)]
        public void VolumeCheck_FindsACleanButWrongHalf(double scale)
        {
            DMesh3 outer = Box(0, 0, 0, 6, 3, 3), body = Join(outer, Inward(Box(1, 1, 1, 2, 2, 2)));
            DMesh3 half = Box(0, 0, 0, 6, 3, 2.5), filled = new DMesh3(half);
            MeshEditor.Append(half, Inward(Box(1, 1, 1, 2, 2, 2)));
            foreach (DMesh3 mesh in new[] { body, half, filled })
                MeshTransforms.Scale(mesh, scale);
            var cut = new SolidPlaneCut(body, scale * new Vector3d(9, 9, 2.5), Vector3d.AxisZ);
            Assert.True(cut.has_volume_of_side(half, Vector3d.AxisZ, body.CachedBounds));
            Assert.False(cut.has_volume_of_side(filled, Vector3d.AxisZ, body.CachedBounds));
            Assert.False(cut.has_volume_of_side(half, -Vector3d.AxisZ, body.CachedBounds));
            Assert.False(cut.has_volume_of_side(new DMesh3(), Vector3d.AxisZ, body.CachedBounds));
        }

        [Fact]
        public void BoundsCheck_FindsAMovedExactHalf()
        {
            DMesh3 plate = Box(0, 0, 0, 1, 1, 1e-6);
            var cut = new SolidPlaneCut(plate, new Vector3d(0, 0, 5e-7), Vector3d.AxisZ);
            bool InBounds(double z0, double z1) => cut.is_in_bounds(Box(0, 0, z0, 1, 1, z1), Vector3d.AxisZ, plate.CachedBounds);
            Assert.True(InBounds(0, 5e-7));
            Assert.True(InBounds(-1e-9, 5.01e-7));
            Assert.False(InBounds(-3e-8, 5e-7));       // out of the bounds
            Assert.False(InBounds(0, 5.3e-7));         // over the plane
        }

        [Fact]
        public void ShellsThatFaceTheSameWay_AreOneSolid()
        {
            DMesh3 outer = Box(0, 0, 0, 3, 3, 3);
            DMesh3 body = Join(outer, Box(1, 1, 1, 2, 2, 2));
            Vector3d origin = new Vector3d(0, 0, 1.5);
            var plain = new MeshPlaneCut(new DMesh3(body), origin, Vector3d.AxisZ);      // (one cap lies on the other)
            Assert.True(plain.Cut());
            Assert.False(plain.FillHoles());
            Assert.True(plain.CapNotClean);
            SolidPlaneCut cut = Cut(body, origin, Vector3d.AxisZ);
            Assert.True(cut.IsExact);
            AssertVolumes(13.5, 13.5, cut);
        }

        [Fact]
        public void OneHalfNeedsTheExactCut_BothComeFromIt()
        {
            // two boxes that cross on the removed side only; the plane meets the first alone. Kept alone would pass the check
            DMesh3 body = Join(Box(0, 0, 0, 2, 2, 4), Box(1, 1, 2, 3, 3, 5));
            Vector3d origin = new Vector3d(0, 0, 1);
            SolidPlaneCut cut = Cut(body, origin, Vector3d.AxisZ);
            Assert.True(cut.IsExact);
            AssertVolumes(4, 12 + 12 - 2, cut);
            var keptOnly = new SolidPlaneCut(body, origin, Vector3d.AxisZ) { ComputeRemoved = false };
            Assert.True(keptOnly.Compute());
            Assert.False(keptOnly.IsExact);
            Assert.Null(keptOnly.Removed);
            Assert.Equal(HalfKind.None, keptOnly.RemovedKind);
            Assert.Equal(4, Volume(keptOnly.Kept), 9);
        }

        [Fact]
        public void HalfThatTouchesItselfInThePlane_IsMarked()
        {
            SolidPlaneCut cut = Cut(TwoRidges(), new Vector3d(0, 0, 1), -Vector3d.AxisZ);
            Assert.Equal(HalfKind.SolidWithContacts, cut.KeptKind);
            Assert.Equal(HalfKind.Solid, cut.RemovedKind);
            AssertVolumes(2, 4, cut);
        }

        [Fact]
        public void PlaneInAFace_AndPlaneBesideTheSolid()
        {
            DMesh3 box = Box(0, 0, 0, 1, 2, 3);
            foreach (bool exact in new[] { false, true }) {
                foreach (double z in new[] { 3.0, 4.0, 1e6 }) {
                    SolidPlaneCut above = Cut(box, new Vector3d(0, 0, z), Vector3d.AxisZ, exact);
                    Assert.Equal(HalfKind.Solid, above.KeptKind);
                    Assert.Equal(HalfKind.Empty, above.RemovedKind);
                    AssertVolumes(6, 0, above);
                }
                foreach (double z in new[] { 0.0, -1.0, -1e6 }) {
                    SolidPlaneCut below = Cut(box, new Vector3d(0, 0, z), Vector3d.AxisZ, exact);
                    Assert.Equal(HalfKind.Empty, below.KeptKind);
                    AssertVolumes(0, 6, below);
                }
            }
        }

        // a box of size 4 x 3 x 2, its top a grid of n x n squares; the inner corners of the top are raised by roof
        static DMesh3 GridTop(int n, double roof = 0)
        {
            var mesh = new DMesh3();
            var top = new int[n + 1, n + 1];
            var rim = new List<int>();
            for (int i = 0; i <= n; ++i)
                for (int j = 0; j <= n; ++j)
                    top[i, j] = mesh.AppendVertex(new Vector3d(4.0 * i / n, 3.0 * j / n, 2 + (i > 0 && j > 0 && i < n && j < n ? roof : 0)));
            for (int i = 0; i < n; ++i)
                for (int j = 0; j < n; ++j) {
                    mesh.AppendTriangle(top[i, j], top[i + 1, j], top[i + 1, j + 1]);
                    mesh.AppendTriangle(top[i, j], top[i + 1, j + 1], top[i, j + 1]);
                }
            for (int i = 0; i < n; ++i) rim.Add(top[i, 0]);
            for (int j = 0; j < n; ++j) rim.Add(top[n, j]);
            for (int i = n; i > 0; --i) rim.Add(top[i, n]);
            for (int j = n; j > 0; --j) rim.Add(top[0, j]);
            int[] foot = rim.Select(v => mesh.AppendVertex(new Vector3d(mesh.GetVertex(v).x, mesh.GetVertex(v).y, 0))).ToArray();
            int middle = mesh.AppendVertex(new Vector3d(2, 1.5, 0));
            for (int i = 0; i < foot.Length; ++i) {
                int j = (i + 1) % foot.Length;
                mesh.AppendTriangle(foot[i], foot[j], rim[j]);
                mesh.AppendTriangle(foot[i], rim[j], rim[i]);
                mesh.AppendTriangle(middle, foot[j], foot[i]);
            }
            Assert.True(mesh.IsClosed());
            Assert.InRange(Volume(mesh), 23.9, 24.1);
            return mesh;
        }

        // GridTop(4) with one long and three short edges on each side of the top
        static DMesh3 LongAndShortWalls()
        {
            DMesh3 mesh = GridTop(4);
            foreach (int vid in mesh.VertexIndices().ToArray()) {
                Vector3d v = mesh.GetVertex(vid);
                mesh.SetVertex(vid, new Vector3d(v.x == 4 ? 4 : 0.05 * v.x, v.y == 3 ? 3 : 0.05 / 0.75 * v.y, v.z));
            }
            Assert.InRange(Volume(mesh), 23.9, 24.1);
            return mesh;
        }

        static SolidPlaneCut WithoutShortcut(SolidPlaneCut cut)
        {
            var other = new SolidPlaneCut(cut.Mesh, cut.PlaneOrigin, cut.PlaneNormal) { ComputeRemoved = cut.ComputeRemoved, SkipVanishing = true };
            other.Compute();
            return other;
        }

        // a plane 1e-14 to 1e-11 diagonals beside a face: the layer beyond it counts as empty, on either side of the plane, and the other half is the same
        [Theory]
        [InlineData(1, 1e-12)]
        [InlineData(1, 1e-13)]
        [InlineData(8, 1e-13)]
        [InlineData(8, 1e-11)]
        // (deep enough that the walls along the long edges are above the area of a degenerate triangle; the ones beside them are not)
        [InlineData(0, 1e-11)]
        [InlineData(0, 9e-11)]
        public void LayerThinnerThanItsWallsCanBe_IsEmpty(int n, double depth)
        {
            DMesh3 body = n == 0 ? LongAndShortWalls() : GridTop(n);
            var origin = new Vector3d(1, 1, 2 - depth * 5.4);
            SolidPlaneCut above = Cut(body, origin, Vector3d.AxisZ), below = Cut(body, origin, -Vector3d.AxisZ);
            // the solid half needs no exact boolean: it is the one the cut gives where only that half is asked for
            Assert.True(!above.IsExact && !below.IsExact && above.UsedVanishing && below.UsedVanishing);
            Assert.Equal("", gs.MeshRobustRepair.NotCleanReason(above.Kept));
            Assert.Equal("", gs.MeshRobustRepair.NotCleanReason(below.Removed));
            Assert.Equal(HalfKind.Empty, above.RemovedKind);
            Assert.Equal(HalfKind.Empty, below.KeptKind);
            AssertVolumes(24, 0, above);
            AssertVolumes(0, 24, below);
            SolidPlaneCut other = WithoutShortcut(above);
            Assert.True(other.IsExact);
            AssertVolumes(24, 0, other);
            var solid = new SolidPlaneCut(body, origin, Vector3d.AxisZ) { ComputeRemoved = false };
            Assert.True(solid.Compute() && !solid.IsExact);
            Assert.True(above.Kept.IsSameMesh(solid.Kept, true));
            Assert.True(below.Removed.IsSameMesh(solid.Kept, true));
            // the same half where it is asked for alone
            var alone = new SolidPlaneCut(body, origin, -Vector3d.AxisZ) { ComputeRemoved = false };
            Assert.True(alone.Compute());
            Assert.Equal(HalfKind.Empty, alone.KeptKind);
            Assert.Null(alone.Removed);
        }

        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void ThinLayer_InEveryFrame_TheSolidHalfIsNotExact(string frame)
        {
            Similarity s = Similarity.ByName(frame);
            DMesh3 body = LongAndShortWalls(), mesh = new DMesh3(body);
            foreach (int vid in mesh.VertexIndices().ToArray())
                mesh.SetVertex(vid, s.Apply(mesh.GetVertex(vid)));
            var origin = new Vector3d(1, 1, 2 - 5e-11 * 5.4);
            SolidPlaneCut first = Cut(body, origin, Vector3d.AxisZ), cut = Cut(mesh, s.Apply(origin), s.ApplyDirection(Vector3d.AxisZ));
            // (far from the origin the coordinates are coarser than the layer is deep)
            if (s.Resolution(5.4) < 1e-12)
                Assert.Equal(HalfKind.Empty, cut.RemovedKind);
            double cube = Math.Pow(s.Scale, 3);
            Assert.InRange((cut.Removed.TriangleCount == 0 ? 0 : Volume(cut.Removed)) / cube, -1e-4, 1e-4);
            Assert.InRange(Volume(cut.Kept) / cube, 24 - 1e-4, 24 + 1e-4);
            if (!s.IsExact)
                return;
            Assert.False(cut.IsExact);
            Assert.Equal(first.Kept.TriangleIndices().Select(t => first.Kept.GetTriangle(t)), cut.Kept.TriangleIndices().Select(t => cut.Kept.GetTriangle(t)));
            foreach (int vid in first.Kept.VertexIndices())
                Assert.Equal(s.Apply(first.Kept.GetVertex(vid)), cut.Kept.GetVertex(vid));
        }

        [Theory]
        [InlineData(1)]
        [InlineData(-1)]
        public void ThinLayer_OverCrossingShells_TheSolidHalfIsExact(int side)
        {
            DMesh3 mesh = Join(GridTop(4), Box(-1, 1, 0.5, 1, 2, 1.5));
            SolidPlaneCut cut = Cut(mesh, new Vector3d(1, 1, 2 - 1e-12), side * Vector3d.AxisZ);
            Assert.True(cut.IsExact && cut.UsedVanishing);
            DMesh3 solid = side > 0 ? cut.Kept : cut.Removed;
            Assert.Equal(0, (side > 0 ? cut.Removed : cut.Kept).TriangleCount);
            Assert.InRange(Volume(solid), 25 - 1e-6, 25 + 1e-6);      // (merged: 24 and the half of the box outside)
            // (asked for alone, the empty half still needs the other one to be a solid)
            var alone = new SolidPlaneCut(mesh, new Vector3d(1, 1, 2 - 1e-12), side * Vector3d.AxisZ) { ComputeRemoved = false };
            Assert.True(alone.Compute() && alone.IsExact);
        }

        // a shell inside another that faces the same way: only the exact way merges them, so beside a face it still makes both halves
        [Theory]
        [InlineData(1, 1e-12)]
        [InlineData(-1, 1e-12)]
        [InlineData(1, 5e-11)]
        [InlineData(-1, 5e-11)]
        public void NestedShell_IsMerged_BesideTheFace(int side, double depth)
        {
            DMesh3 body = LongAndShortWalls();
            var origin = new Vector3d(1, 1, 2 - depth);
            SolidPlaneCut cut = Cut(Join(body, Box(1, 1, 0.5, 2, 2, 1.5)), origin, side * Vector3d.AxisZ);
            Assert.True(cut.IsExact);
            Assert.InRange(Volume(side > 0 ? cut.Kept : cut.Removed), 24 - 1e-6, 24 + 1e-6);
            Assert.Equal(HalfKind.Empty, side > 0 ? cut.RemovedKind : cut.KeptKind);
            // (a hollow and a part beside it are no reason for the exact way)
            cut = Cut(Join(body, Inward(Box(1, 1, 0.5, 2, 2, 1.5)), Box(6, 0, 0, 7, 1, 1)), origin, side * Vector3d.AxisZ);
            Assert.False(cut.IsExact);
            Assert.InRange(Volume(side > 0 ? cut.Kept : cut.Removed), 24 - 1e-6, 24 + 1e-6);
        }

        [Fact]
        public void LayerWithACleanRemainder_IsEmpty_WithBothHalvesAndAlone()
        {
            // turned by 45 degrees, the exact boolean keeps a flat solid of 40 triangles
            var turn = new Quaterniond(Vector3d.One.Normalized, 45);
            DMesh3 body = GridTop(3);
            foreach (int vid in body.VertexIndices().ToArray())
                body.SetVertex(vid, turn * body.GetVertex(vid));
            Vector3d origin = turn * new Vector3d(1, 1, 2 - 8e-12 * Math.Sqrt(29)), normal = turn * -Vector3d.AxisZ;
            foreach (bool both in new[] { true, false }) {
                var cut = new SolidPlaneCut(body, origin, normal) { ComputeRemoved = both };
                Assert.True(cut.Compute());
                Assert.True(cut.UsedVanishing);
                Assert.Equal(HalfKind.Empty, cut.KeptKind);
                Assert.Equal(HalfKind.Solid, WithoutShortcut(cut).KeptKind);
            }
        }

        [Fact]
        public void LayerIsFound_BesideAnUnusedVertex_AndNotWhereNothingIsBeyondThePlane()
        {
            DMesh3 body = GridTop(2);
            body.AppendVertex(new Vector3d(1, 1, 100));
            var cut = new SolidPlaneCut(body, new Vector3d(1, 1, 2 - 1e-12), Vector3d.AxisZ) { SkipFastPath = true };
            Assert.True(cut.Compute() && cut.UsedVanishing);
            cut.PlaneOrigin = new Vector3d(1, 1, 2);
            Assert.True(cut.Compute());
            Assert.False(cut.UsedVanishing);
            Assert.Equal(HalfKind.Empty, cut.RemovedKind);
        }

        [Fact]
        public void LayerThatIsNotThinOrHasNoWalls_IsComputed()
        {
            // deeper; deeper with a small top, whose walls are degenerate all the same; a flat roof without walls, the plane through its rim; and a plate of its own, all of it beyond the plane
            double size = GridTop(1).CachedBounds.DiagonalLength;
            DMesh3 plate = Join(GridTop(1), Box(1, 1, 2 + 0.6e-10 * size, 2, 2, 2 + 0.9e-10 * size));
            DMesh3 small = GridTop(1);
            foreach (int vid in small.VertexIndices().ToArray())
                if (small.GetVertex(vid).z > 1)
                    small.SetVertex(vid, new Vector3d(5e-4 * small.GetVertex(vid).x, 5e-4 * small.GetVertex(vid).y, 2));
            // and beside a thin layer a tiny roof with its rim in the plane: no degenerate wall joins that one to the plane
            DMesh3 tiny = GridTop(2, 1.5e-10 * 1e5);
            foreach (int vid in tiny.VertexIndices().ToArray())
                tiny.SetVertex(vid, new Vector3d(10, 1, 2) + 1e-5 * (tiny.GetVertex(vid) - new Vector3d(0, 0, 2)));
            DMesh3 roofs = Join(GridTop(1, 0), tiny);
            foreach (int vid in roofs.VertexIndices().ToArray())
                if (vid < GridTop(1).VertexCount && roofs.GetVertex(vid).z == 2)
                    roofs.SetVertex(vid, roofs.GetVertex(vid) + 1e-12 * size * Vector3d.AxisZ);
            // and a top tilted by less than the depth, the plane across it: a wide flat part joins the layer to the plane
            DMesh3 tilted = GridTop(4);
            foreach (int vid in tilted.VertexIndices().ToArray()) {
                Vector3d v = tilted.GetVertex(vid);
                if (v.z == 2)
                    tilted.SetVertex(vid, new Vector3d(v.x, v.y, 2 + 1e-11 * size * (v.x - 2.5)));
            }
            // and a steeper one: the flat part is a strip of about 1e-7 squared diagonals
            DMesh3 strip = GridTop(4);
            foreach (int vid in strip.VertexIndices().ToArray()) {
                Vector3d v = strip.GetVertex(vid);
                if (v.z == 2)
                    strip.SetVertex(vid, new Vector3d(v.x, v.y, 2 + 1e-5 * size * (v.x - (4 - 1e-6))));
            }
            var cases = new[] { (roofs, 2.0), (tilted, 2.0), (strip, 2.0), (GridTop(4), 2 - 1e-8 * size), (small, 2 - 1e-9 * size), (GridTop(4, 1e-11 * size), 2.0), (plate, 2 - 1e-12 * size) };
            foreach (var (mesh, z) in cases) {
                var cut = new SolidPlaneCut(mesh, new Vector3d(1, 1, z), Vector3d.AxisZ) { SkipFastPath = true };
                bool ok = cut.Compute();
                var other = new SolidPlaneCut(mesh, new Vector3d(1, 1, z), Vector3d.AxisZ) { SkipFastPath = true, SkipVanishing = true };
                Assert.Equal(other.Compute(), ok);
                Assert.False(cut.UsedVanishing);
                Assert.Equal(other.Status, cut.Status);
                Assert.Equal(other.RemovedKind, cut.RemovedKind);
                if (ok)
                    Assert.True(cut.Removed.IsSameMesh(other.Removed, true));
            }
            // (the fourth is a solid, so the comparison is not of empty halves alone)
            Assert.Equal(HalfKind.Solid, Cut(cases[3].Item1, new Vector3d(1, 1, cases[3].Item2), Vector3d.AxisZ).RemovedKind);
        }

        [Fact]
        public void LayerThatCountsAsEmpty_StillNeedsARightMesh()
        {
            DMesh3 wrong = Join(GridTop(1), Inward(Box(6, 0, 0, 7, 1, 1)));
            foreach (int side in new[] { 1, -1 }) {
                foreach (bool both in new[] { true, false }) {
                    var cut = new SolidPlaneCut(wrong, new Vector3d(1, 1, 2 - 1e-12), side * Vector3d.AxisZ) { ComputeRemoved = both };
                    Assert.False(cut.Compute());
                    Assert.Equal(CutStatus.InconsistentOrientation, cut.Status);
                }
            }
            // the groups of an empty half are those of a computed one
            DMesh3 body = GridTop(1);
            body.EnableTriangleGroups();
            SolidPlaneCut grouped = Cut(body, new Vector3d(1, 1, 2 - 1e-12), Vector3d.AxisZ);
            Assert.Equal(HalfKind.Empty, grouped.RemovedKind);
            Assert.True(grouped.Removed.HasTriangleGroups);
        }

        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void LayerThatCountsAsEmpty_InEveryFrame(string frame)
        {
            Similarity s = Similarity.ByName(frame);
            DMesh3 body = GridTop(3), moved = Invariance.Transformed(body, s);
            var origin = new Vector3d(1, 1, 2 - 2e-11);
            SolidPlaneCut a = Cut(body, origin, Vector3d.AxisZ), b = Cut(moved, s.Apply(origin), s.ApplyDirection(Vector3d.AxisZ));
            Assert.Equal(HalfKind.Empty, a.RemovedKind);
            double scale = s.Scale * s.Scale * s.Scale;
            AssertVolumes(24 * scale, 0, b);
            if (!s.IsExact)
                return;
            Assert.Equal(HalfKind.Empty, b.RemovedKind);
            Assert.Equal(a.Kept.Triangles(), b.Kept.Triangles());
            foreach (int vid in a.Kept.VertexIndices())
                Assert.Equal(s.Scale * a.Kept.GetVertex(vid), b.Kept.GetVertex(vid));
        }

        // planes of the difficult kinds (through a vertex, along an edge, in a face, beside a face, nearly along an axis)
        internal static List<KeyValuePair<Vector3d, Vector3d>> DifficultPlanes(DMesh3 mesh, int count, int seed)
        {
            var random = new Random(seed);
            var planes = new List<KeyValuePair<Vector3d, Vector3d>>();
            int[] tris = mesh.TriangleIndices().ToArray();
            double size = mesh.CachedBounds.DiagonalLength;
            Vector3d Direction() => new Vector3d(random.NextDouble() - 0.5, random.NextDouble() - 0.5, random.NextDouble() - 0.5).Normalized;
            for (int i = 0; i < count; ++i) {
                int t = tris[random.Next(tris.Length)];
                Vector3d p = mesh.GetTriVertex(t, 0), q = mesh.GetTriVertex(t, 1), n = mesh.GetTriNormal(t);
                double small = Math.Pow(10, -5 - random.Next(10));
                switch (i % 5) {
                    case 0: n = Direction(); break;
                    case 1: n = (q - p).Normalized.Cross(Direction()).Normalized; break;
                    case 2: break;
                    case 3: p += (random.Next(2) == 0 ? small : -small) * size * n; break;
                    default: n = (Vector3d.AxisZ + small * Direction()).Normalized; break;
                }
                planes.Add(new KeyValuePair<Vector3d, Vector3d>(p, n));
            }
            return planes;
        }

        [Fact]
        public void DifficultPlanes_BothHalvesAreCleanAndAddUp()
        {
            DMesh3[] solids = { Plate(), TwoRidges(), Join(Box(0, 0, 0, 3, 3, 3), Inward(Box(1, 1, 1, 2, 2, 2))) };
            int exact = 0, seed = 1;
            foreach (DMesh3 solid in solids) {
                double whole = Volume(solid);
                foreach (var plane in DifficultPlanes(solid, 40, seed++)) {
                    SolidPlaneCut cut = Cut(solid, plane.Key, plane.Value);
                    exact += cut.IsExact ? 1 : 0;
                    AssertVolumes(whole - Volume(cut.Removed), whole - Volume(cut.Kept), cut);
                }
            }
            Assert.InRange(exact, 5, 60);      // (both ways are used)
        }

        [Fact]
        public void CutsOfTheResult_StayClean()
        {
            DMesh3 solid = Plate();
            var random = new Random(3);
            for (int i = 0; i < 8; ++i) {
                double whole = Volume(solid);
                var plane = DifficultPlanes(solid, 5, 20 + i)[random.Next(5)];
                SolidPlaneCut cut = Cut(solid, plane.Key, plane.Value);
                AssertVolumes(whole - Volume(cut.Removed), whole - Volume(cut.Kept), cut);
                solid = Volume(cut.Kept) > Volume(cut.Removed) ? cut.Kept : cut.Removed;
            }
            Assert.True(Volume(solid) > 0.05);
        }

        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void SameCutInEveryFrame(string frame)
        {
            Similarity s = Similarity.ByName(frame);
            DMesh3 plate = Plate(), moved = Invariance.Transformed(plate, s);
            Vector3d[] normals = { new Vector3d(1, -1, -0.5).Normalized, new Vector3d(1, 2, 3).Normalized };
            Vector3d[] origins = { new Vector3d(3, 1, 1), new Vector3d(3.1, 3.2, 0.4) };
            for (int i = 0; i < 2; ++i) {
                SolidPlaneCut a = Cut(plate, origins[i], normals[i]);
                SolidPlaneCut b = Cut(moved, s.Apply(origins[i]), s.ApplyDirection(normals[i]));
                double scale = s.Scale * s.Scale * s.Scale;
                AssertVolumes(Volume(a.Kept) * scale, Volume(a.Removed) * scale, b);
                if (!s.IsExact)
                    continue;
                Assert.Equal(a.IsExact, b.IsExact);
                foreach (var pair in new[] { (a.Kept, b.Kept), (a.Removed, b.Removed) }) {
                    Assert.Equal(pair.Item1.Triangles(), pair.Item2.Triangles());
                    foreach (int vid in pair.Item1.VertexIndices())
                        Assert.Equal(s.Scale * pair.Item1.GetVertex(vid), pair.Item2.GetVertex(vid));
                }
            }
        }

        [Fact]
        public void ReuseAndRepeatedRuns_GiveTheSameMeshes()
        {
            var cut = new SolidPlaneCut(Plate(), new Vector3d(3, 1, 1), new Vector3d(1, -1, -0.5));
            Assert.True(cut.Compute());
            DMesh3 kept = cut.Kept, removed = cut.Removed;
            Assert.True(cut.Compute());
            Assert.NotSame(kept, cut.Kept);
            Assert.True(kept.IsSameMesh(cut.Kept, true) && removed.IsSameMesh(cut.Removed, true));
            // a refused run leaves nothing of the run before
            Assert.True(cut.IsExact);
            cut.PlaneNormal = Vector3d.Zero;
            Assert.False(cut.Compute());
            Assert.Null(cut.Kept);
            Assert.Null(cut.Removed);
            Assert.False(cut.IsExact);
            Assert.Equal(HalfKind.None, cut.KeptKind);
        }

        static void AssertSameCut(SolidPlaneCut a, SolidPlaneCut b)
        {
            Assert.Equal(a.Status, b.Status);
            Assert.Equal(a.Error, b.Error);
            Assert.Equal(a.IsExact, b.IsExact);
            Assert.Equal((a.KeptKind, a.RemovedKind, a.CutGroupID), (b.KeptKind, b.RemovedKind, b.CutGroupID));
            foreach (var (x, y) in new[] { (a.Kept, b.Kept), (a.Removed, b.Removed) }) {
                Assert.Equal(x == null, y == null);
                if (x == null)
                    continue;
                Assert.Equal(x.Vertices(), y.Vertices());
                Assert.Equal(x.Triangles(), y.Triangles());
            }
        }

        // more planes than cores (in parallel) and one (serial): each cut is the one of its own object, also where it is refused
        [Theory]
        [InlineData(false, true)]
        [InlineData(false, false)]
        [InlineData(true, true)]
        public void CutEach_IsTheSameAsOneByOne(bool one, bool both)
        {
            DMesh3 plate = Plate(), before = new DMesh3(plate);
            var planes = DifficultPlanes(plate, one ? 1 : Math.Max(20, 2 * Environment.ProcessorCount), 8);
            if (!one)
                planes[3] = new KeyValuePair<Vector3d, Vector3d>(planes[3].Key, Vector3d.Zero);
            Vector3d[] origins = planes.Select(p => p.Key).ToArray(), normals = planes.Select(p => p.Value).ToArray();
            for (int run = 0; run < 2; ++run) {
                SolidPlaneCut[] cuts = SolidPlaneCut.CutEach(plate, origins, normals, both);
                Assert.Equal(planes.Count, cuts.Length);
                for (int i = 0; i < cuts.Length; ++i) {
                    var single = new SolidPlaneCut(plate, origins[i], normals[i]) { ComputeRemoved = both };
                    Assert.Equal(!one && i == 3, !single.Compute());
                    AssertSameCut(single, cuts[i]);
                }
                Assert.Equal(both, cuts[0].Removed != null);
                if (!one)
                    Assert.True(cuts.Any(c => c.IsExact) && cuts.Any(c => !c.IsExact));
            }
            Assert.True(plate.IsSameMesh(before, true));
        }

        // a list that throws at some indices, as a cut might
        class Planes : IReadOnlyList<Vector3d>
        {
            public int[] Bad = { };
            public int Count { get; set; }
            // which planes were asked for, and whether the parallel loops were off then
            public readonly System.Collections.Concurrent.ConcurrentDictionary<int, bool> Serial = new System.Collections.Concurrent.ConcurrentDictionary<int, bool>();
            public Vector3d this[int i]
            {
                get {
                    Serial[i] = gParallel.SerialOnThisThread;
                    return Array.IndexOf(Bad, i) >= 0 ? throw new InvalidOperationException("plane " + i) : new Vector3d(0, 0, 1);
                }
            }
            public IEnumerator<Vector3d> GetEnumerator() => throw new NotSupportedException();
            System.Collections.IEnumerator System.Collections.IEnumerable.GetEnumerator() => throw new NotSupportedException();
        }

        [Fact]
        public void CutEach_BadArguments()
        {
            DMesh3 box = Box(0, 0, 0, 1, 1, 2);
            Assert.Throws<ArgumentNullException>(() => SolidPlaneCut.CutEach(box, null, new Vector3d[1]));
            Assert.Throws<ArgumentNullException>(() => SolidPlaneCut.CutEach(box, new Vector3d[1], null));
            Assert.Throws<ArgumentException>(() => SolidPlaneCut.CutEach(box, new Vector3d[1], new Vector3d[2]));
            Assert.Empty(SolidPlaneCut.CutEach(box, new Vector3d[0], new Vector3d[0]));
            Assert.Equal(CutStatus.InvalidInput, SolidPlaneCut.CutEach(null, new Vector3d[1], new[] { Vector3d.AxisZ })[0].Status);
            foreach (int count in new[] { 2, 2 * Environment.ProcessorCount + 2 }) {
                var origins = new Planes { Count = count, Bad = new[] { count - 1, 1 } };
                var error = Assert.Throws<InvalidOperationException>(() => SolidPlaneCut.CutEach(box, origins, new Planes { Count = count }));
                Assert.Equal("plane 1", error.Message);
                Assert.Equal(count, origins.Serial.Count);      // the other planes were cut all the same
            }
            Assert.False(gParallel.SerialOnThisThread);
        }

        // many planes: every cut runs without parallel loops of its own; the caller's setting comes back, whichever it was
        [Fact]
        public void CutEach_ManyPlanes_NoParallelLoopInsideTheParallelLoop()
        {
            DMesh3 box = Box(0, 0, 0, 1, 1, 2);
            var origins = new Planes { Count = 2 * Environment.ProcessorCount + 2 };
            SolidPlaneCut.CutEach(box, origins, new Planes { Count = origins.Count });
            Assert.Equal(origins.Count, origins.Serial.Count);
            Assert.True(origins.Serial.Values.All(serial => serial));
            Assert.False(gParallel.SerialOnThisThread);
            gParallel.SerialOnThisThread = true;
            try {
                SolidPlaneCut.CutEach(box, origins, new Planes { Count = origins.Count });
                Assert.True(gParallel.SerialOnThisThread);
            } finally {
                gParallel.SerialOnThisThread = false;
            }
        }

        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void CutEach_SameInEveryFrame(string frame)
        {
            Similarity s = Similarity.ByName(frame);
            DMesh3 plate = Plate(), moved = Invariance.Transformed(plate, s);
            var planes = Enumerable.Range(0, 2 * Environment.ProcessorCount).Select(i =>
                (Origin: new Vector3d(3 + 0.01 * i, 1 + 0.02 * i, 1), Normal: new Vector3d(1, -1 + 0.1 * i, -0.5).Normalized)).ToArray();
            SolidPlaneCut[] a = SolidPlaneCut.CutEach(plate, planes.Select(p => p.Origin).ToArray(), planes.Select(p => p.Normal).ToArray());
            SolidPlaneCut[] b = SolidPlaneCut.CutEach(moved, planes.Select(p => s.Apply(p.Origin)).ToArray(), planes.Select(p => s.ApplyDirection(p.Normal)).ToArray());
            double scale = s.Scale * s.Scale * s.Scale;
            for (int i = 0; i < a.Length; ++i) {
                AssertVolumes(Volume(a[i].Kept) * scale, Volume(a[i].Removed) * scale, b[i]);
                if (!s.IsExact)
                    continue;
                Assert.Equal((a[i].IsExact, a[i].KeptKind, a[i].RemovedKind), (b[i].IsExact, b[i].KeptKind, b[i].RemovedKind));
                foreach (var pair in new[] { (a[i].Kept, b[i].Kept), (a[i].Removed, b[i].Removed) }) {
                    Assert.Equal(pair.Item1.Triangles(), pair.Item2.Triangles());
                    foreach (int vid in pair.Item1.VertexIndices())
                        Assert.Equal(s.Scale * pair.Item1.GetVertex(vid), pair.Item2.GetVertex(vid));
                }
            }
        }

        [Fact]
        public void NormalOfAnyLength_GivesTheSameCut()
        {
            DMesh3 box = Box(0, 0, 0, 2, 2, 2);
            foreach (double length in new[] { 1e-200, 1e-3, 7, 1e200 }) {
                SolidPlaneCut cut = Cut(box, new Vector3d(0, 0, 0.5), length * Vector3d.AxisZ);
                AssertVolumes(2, 6, cut);
            }
        }

        [Fact]
        public void CutFacesHaveTheirOwnGroup()
        {
            foreach (bool exact in new[] { false, true }) {
                DMesh3 box = Join(Box(0, 0, 0, 1, 1, 1), Box(3, 0, 0, 4, 1, 1));      // (two cut faces, one group)
                box.EnableTriangleGroups();
                foreach (int tid in box.TriangleIndices().ToArray())
                    {
                    Vector3d n = box.GetTriNormal(tid);
                    box.SetTriangleGroup(tid, (int)Math.Round(3 + n.x + 2 * n.y + 3 * n.z));
                }
                SolidPlaneCut cut = Cut(box, new Vector3d(0, 0, 0.25), Vector3d.AxisZ, exact);
                Assert.Equal(exact, cut.IsExact);
                Assert.Equal(7, cut.CutGroupID);
                foreach (DMesh3 half in new[] { cut.Kept, cut.Removed }) {
                    Assert.Equal(6, half.TriangleIndices().Select(half.GetTriangleGroup).Distinct().Count());
                    foreach (int tid in half.TriangleIndices()) {
                        bool inPlane = Enumerable.Range(0, 3).All(j => half.GetTriVertex(tid, j).z == 0.25);
                        Assert.Equal(inPlane, half.GetTriangleGroup(tid) == cut.CutGroupID);
                    }
                }
            }
            Assert.Equal(-1, Cut(Box(0, 0, 0, 1, 1, 1), new Vector3d(0, 0, 0.5), Vector3d.AxisZ).CutGroupID);
        }

        // #3922: a mesh without groups, with TagCutFaces: the halves get groups, the input does not, and the shape is the same as without
        [Fact]
        public void TagCutFaces_GivesTheHalvesOfAMeshWithoutGroupsTheirs()
        {
            foreach (bool exact in new[] { false, true }) {
                DMesh3 box = Join(Box(0, 0, 0, 1, 1, 1), Box(3, 0, 0, 4, 1, 1));
                var origin = new Vector3d(0, 0, 0.25);
                SolidPlaneCut plain = Cut(box, origin, Vector3d.AxisZ, exact);
                Assert.Equal(-1, plain.CutGroupID);
                var cut = new SolidPlaneCut(box, origin, Vector3d.AxisZ) { TagCutFaces = true, SkipFastPath = exact };
                for (int run = 0; run < 2; ++run) {
                    Assert.True(cut.Compute(), cut.Error);
                    Assert.Equal(exact, cut.IsExact);
                    Assert.Equal(1, cut.CutGroupID);
                    Assert.False(box.HasTriangleGroups);
                    foreach (var (half, same) in new[] { (cut.Kept, plain.Kept), (cut.Removed, plain.Removed) }) {
                        Assert.False(same.HasTriangleGroups);
                        Assert.Equal(same.Vertices(), half.Vertices());
                        Assert.Equal(same.Triangles(), half.Triangles());
                        foreach (int tid in half.TriangleIndices())
                            Assert.Equal(Enumerable.Range(0, 3).All(j => half.GetTriVertex(tid, j).z == 0.25) ? 1 : 0, half.GetTriangleGroup(tid));
                    }
                }
                // (an empty half too, and nothing stays without the option)
                cut.PlaneOrigin = new Vector3d(0, 0, 5);
                Assert.True(cut.Compute());
                Assert.True(cut.Removed.HasTriangleGroups);
                cut.TagCutFaces = false;
                Assert.True(cut.Compute());
                Assert.Equal(-1, cut.CutGroupID);
                Assert.False(cut.Kept.HasTriangleGroups);
            }
        }

        // a half that counts as empty beside a thin layer has groups as well, as an empty one of the cut itself
        [Fact]
        public void TagCutFaces_AVanishingLayerGivesAnEmptyHalfWithGroups()
        {
            DMesh3 box = Box(0, 0, 0, 1, 1, 1);
            var cut = new SolidPlaneCut(box, new Vector3d(0, 0, 1 - 1e-11 * box.CachedBounds.DiagonalLength), Vector3d.AxisZ) { TagCutFaces = true, SkipFastPath = true };
            Assert.True(cut.Compute(), cut.Error);
            Assert.Equal(0, cut.Removed.TriangleCount);
            Assert.True(cut.Removed.HasTriangleGroups);
            Assert.True(cut.Kept.HasTriangleGroups);
        }

        [Fact]
        public void TagCutFaces_ChangesNothingOnAMeshWithGroups()
        {
            DMesh3 box = Box(0, 0, 0, 1, 1, 1);
            box.EnableTriangleGroups(4);
            var cut = new SolidPlaneCut(box, new Vector3d(0, 0, 0.5), Vector3d.AxisZ) { TagCutFaces = true };
            Assert.True(cut.Compute());
            Assert.Equal(5, cut.CutGroupID);
            Assert.Equal(new[] { 4, 5 }, cut.Kept.TriangleIndices().Select(cut.Kept.GetTriangleGroup).Distinct().OrderBy(g => g));
        }

        // the marked faces are the cut face, in every frame
        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void TagCutFaces_MarksTheCutFaceInEveryFrame(string name)
        {
            Similarity s = Similarity.ByName(name);
            DMesh3 plate = Plate();
            Vector3d origin = plate.CachedBounds.Center + new Vector3d(0.03, 0.05, 0.02), normal = new Vector3d(1, 0.3, 0.2).Normalized;
            var cut = new SolidPlaneCut(Invariance.Transformed(plate, s), s.Apply(origin), s.ApplyDirection(normal)) { TagCutFaces = true };
            Assert.True(cut.Compute(), cut.Error);
            foreach (var (half, side) in new[] { (cut.Kept, 1), (cut.Removed, -1) }) {
                Vector3d sum = Vector3d.Zero;
                double area = 0, rest = 0;
                foreach (int tid in half.TriangleIndices()) {
                    if (half.GetTriangleGroup(tid) == 1) {
                        area += half.GetTriArea(tid);
                        sum += half.GetTriArea(tid) * half.GetTriNormal(tid);
                    } else
                        rest = Math.Max(rest, half.GetTriArea(tid) > 1e-6 * s.Scale * s.Scale ? side * half.GetTriNormal(tid).Dot(s.ApplyDirection(normal)) : 0);
                }
                Assert.True(area > 0);
                Assert.InRange(side * sum.Dot(s.ApplyDirection(normal)) / area, 1 - 1e-6, 1 + 1e-9);
                Assert.True(rest < 1 - 1e-3, "a part of the cut face has no mark");
            }
        }

        [Fact]
        public void LargestGroupNumber_LeavesTheCutFacesAnUnusedGroup()
        {
            DMesh3 box = Box(0, 0, 0, 1, 1, 1);
            box.EnableTriangleGroups(int.MaxValue);
            box.SetTriangleGroup(0, 0);
            foreach (bool exact in new[] { false, true }) {
                SolidPlaneCut cut = Cut(box, new Vector3d(0, 0, 0.5), Vector3d.AxisZ, exact);
                Assert.Equal(1, cut.CutGroupID);
                Assert.Contains(int.MaxValue, cut.Kept.TriangleIndices().Select(cut.Kept.GetTriangleGroup));
                foreach (int tid in cut.Kept.TriangleIndices())
                    Assert.Equal(Math.Abs(cut.Kept.GetTriCentroid(tid).z - 0.5) < 1e-9, cut.Kept.GetTriangleGroup(tid) == 1);
            }
        }

        static void AssertRefused(CutStatus status, DMesh3 mesh, Vector3d origin, Vector3d normal)
        {
            var cut = new SolidPlaneCut(mesh, origin, normal);
            Assert.False(cut.Compute());
            Assert.Equal(status, cut.Status);
            Assert.NotEqual("", cut.Error);
            Assert.Null(cut.Kept);
            Assert.Null(cut.Removed);
        }

        [Fact]
        public void WhatIsNoSolid_IsRefused()
        {
            Vector3d center = new Vector3d(0.5, 0.5, 0.5), up = Vector3d.AxisZ;
            AssertRefused(CutStatus.InvalidInput, null, center, up);
            AssertRefused(CutStatus.InvalidInput, Box(0, 0, 0, 1, 1, 1), center, Vector3d.Zero);
            AssertRefused(CutStatus.InvalidInput, Box(0, 0, 0, 1, 1, 1), new Vector3d(double.NaN, 0, 0), up);
            AssertRefused(CutStatus.InvalidInput, Box(0, 0, 0, 1, 1, 1), center, new Vector3d(0, double.PositiveInfinity, 0));
            DMesh3 broken = Box(0, 0, 0, 1, 1, 1);
            broken.SetVertex(0, new Vector3d(double.NaN, 0, 0));
            AssertRefused(CutStatus.InvalidInput, broken, center, up);

            AssertRefused(CutStatus.OpenInput, new DMesh3(), center, up);
            // open far from the plane too: a half that happens to be closed is no half of a solid
            foreach (double z in new[] { 0.5, 2.0, -1.0 }) {
                DMesh3 open = Box(0, 0, 0, 1, 1, 1);
                open.RemoveTriangle(0);
                AssertRefused(CutStatus.OpenInput, open, new Vector3d(0, 0, z), up);
            }
            // also if only the closed half is asked for
            DMesh3 openTop = Box(0, 0, 0, 1, 1, 1);
            openTop.RemoveTriangle(openTop.TriangleIndices().First(t => openTop.GetTriNormal(t).z > 0.5));
            var keptOnly = new SolidPlaneCut(openTop, center, up) { ComputeRemoved = false };
            Assert.False(keptOnly.Compute());
            Assert.Equal(CutStatus.OpenInput, keptOnly.Status);
            // and it says what to do next
            Assert.Contains("repair it first (MeshRobustRepair)", keptOnly.Error);
            Assert.Contains("MeshPlaneCut", keptOnly.Error);
            // the same with a top triangle that faces the wrong way
            DMesh3 turned = Box(0, 0, 0, 1, 1, 1);
            int top = turned.TriangleIndices().First(t => turned.GetTriNormal(t).z > 0.5);
            turned.ReverseTriOrientation(top);
            Assert.True(turned.IsClosed());
            keptOnly = new SolidPlaneCut(turned, center, up) { ComputeRemoved = false };
            Assert.False(keptOnly.Compute());
            Assert.Equal(CutStatus.InconsistentOrientation, keptOnly.Status);
            AssertRefused(CutStatus.InconsistentOrientation, Inward(Box(0, 0, 0, 1, 1, 1)), center, up);
        }

        [Fact]
        public void CutBallWithVertexNormals_TiltedPlane_SetsCapCentreNormalsOnBothHalves()
        {
            DMesh3 ball = Sphere(1.0);
            MeshNormals.QuickCompute(ball);
            Assert.True(ball.HasVertexNormals);

            Vector3d origin = new Vector3d(0.1, -0.05, 0.15);
            Vector3d normal = new Vector3d(1, 2, 3).Normalized;
            var cut = new SolidPlaneCut(ball, origin, normal) { ComputeRemoved = true, TagCutFaces = true };
            Assert.True(cut.Compute(), cut.Error);

            foreach (var (half, side) in new[] { (cut.Kept, 1.0), (cut.Removed, -1.0) }) {
                Assert.True(half.IsClosed());
                Assert.True(half.HasVertexNormals);
                Assert.Equal("", MeshRobustRepair.NotCleanReason(half));

                Vector3d expected = side * normal;
                var capCenters = new List<int>();
                foreach (int vid in half.VertexIndices()) {
                    bool any = false, allCap = true;
                    foreach (int tid in half.VtxTrianglesItr(vid)) {
                        any = true;
                        if (half.GetTriangleGroup(tid) != cut.CutGroupID) {
                            allCap = false;
                            break;
                        }
                    }
                    if (any && allCap)
                        capCenters.Add(vid);
                }

                Assert.NotEmpty(capCenters);
                foreach (int vid in capCenters) {
                    Vector3d vn = half.GetVertexNormal(vid);
                    Assert.True(vn.IsFinite, $"cap center {vid} normal is not finite: {vn}");
                    Assert.InRange(vn.Length, 1.0 - 1e-5, 1.0 + 1e-5);
                    Assert.True(vn.Dot(expected) > 0.999,
                        $"side {side}: cap center {vid} normal {vn} does not match expected plane normal {expected}");
                }
            }
        }
    }
}
