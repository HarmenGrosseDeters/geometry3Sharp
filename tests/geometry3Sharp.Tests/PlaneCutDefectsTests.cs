using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;
using Found = gs.MeshRobustRepair.Defects;

namespace geometry3Sharp.Tests
{
    // #3366: MeshPlaneCut.FillHoles returned true for halves that are not clean, and nothing said so. CutDefects names what is wrong at the cut.
    // MeshRobustRepair.FindDefects, which checks the whole mesh, is the reference: for a clean input both must agree
    public class PlaneCutDefectsTests
    {
        static DMesh3 Box(double x0, double y0, double z0, double x1, double y1, double z1)
        {
            Vector3d min = new Vector3d(x0, y0, z0), max = new Vector3d(x1, y1, z1);
            return new TrivialBox3Generator() { Box = new Box3d(0.5 * (min + max), 0.5 * (max - min)), NoSharedVertices = false }.Generate().MakeDMesh();
        }

        static DMesh3 Join(params DMesh3[] parts)
        {
            var mesh = new DMesh3();
            foreach (DMesh3 part in parts)
                MeshEditor.Append(mesh, part);
            return mesh;
        }

        // the solid between the polygon at z0 and at z1; every triangle of the fan from the first corner must lie in the polygon
        static DMesh3 Prism(double z0, double z1, params Vector2d[] polygon)
        {
            var mesh = new DMesh3();
            int n = polygon.Length;
            foreach (double z in new[] { z0, z1 })
                foreach (Vector2d p in polygon)
                    mesh.AppendVertex(new Vector3d(p.x, p.y, z));
            for (int i = 0; i < n; ++i) {
                int j = (i + 1) % n;
                mesh.AppendTriangle(i, j, n + j);
                mesh.AppendTriangle(i, n + j, n + i);
                if (i > 0 && j > 0) {
                    mesh.AppendTriangle(0, j, i);
                    mesh.AppendTriangle(n, n + i, n + j);
                }
            }
            return mesh;
        }

        // an L with a chamfer of 8e-7 in its inner corner, and two boxes 3e-7 beside its walls that end below the plane z = 0.1. The cut edge of
        // the chamfer is shorter than the collapse length (1e-6 diagonals), and the collapse turns one of the walls into the box beside it
        static DMesh3 ChamferedCornerBesideBoxes()
        {
            const double gap = 3e-7;
            return Join(ChamferedCorner(), Box(0.1, gap, -0.9, 0.5, 0.05, -0.1), Box(gap, 0.1, -0.9, 0.05, 0.5, -0.1));
        }

        static DMesh3 ChamferedCorner()
        {
            const double c = 8e-7;
            return Prism(-1, 1, new Vector2d(-1, -1), new Vector2d(1, -1), new Vector2d(1, 0), new Vector2d(c, 0), new Vector2d(0, c), new Vector2d(0, 1), new Vector2d(-1, 1));
        }

        // a block whose top rises in the north and south and falls in the east and west: above the plane through the saddle two hills are left
        // that meet in one vertex
        static DMesh3 Saddle()
        {
            var mesh = new DMesh3();
            double[] height = { 1, 0.5, -1, -0.5 };
            int middle = mesh.AppendVertex(Vector3d.Zero), below = mesh.AppendVertex(new Vector3d(0, 0, -3));
            for (int i = 0; i < 4; ++i)
                mesh.AppendVertex(new Vector3d(i == 0 ? 1 : i == 2 ? -1 : 0, i == 1 ? 1 : i == 3 ? -1 : 0, i % 2 == 0 ? 1 : -1));
            for (int i = 0; i < 4; ++i)
                mesh.AppendVertex(mesh.GetVertex(2 + i) + new Vector3d(0, 0, -3 - (i % 2 == 0 ? 1 : -1)));
            for (int i = 0; i < 4; ++i) {
                int a = 2 + i, b = 2 + (i + 1) % 4;
                mesh.AppendTriangle(middle, a, b);
                mesh.AppendTriangle(below, b + 4, a + 4);
                mesh.AppendTriangle(a, a + 4, b + 4);
                mesh.AppendTriangle(a, b + 4, b);
            }
            return mesh;
        }

        // a hollow with its tip at the origin in a box: the cap at z = 0 touches the tip
        static DMesh3 HollowWithTip()
        {
            var tip = new DMesh3();
            tip.AppendVertex(Vector3d.Zero);
            foreach (var p in new[] { new Vector2d(1, 1), new Vector2d(-1, 1), new Vector2d(-1, -1), new Vector2d(1, -1) })
                tip.AppendVertex(new Vector3d(p.x, p.y, -1));
            for (int i = 0; i < 4; ++i)
                tip.AppendTriangle(0, 1 + (i + 1) % 4, 1 + i);
            tip.AppendTriangle(1, 2, 3);
            tip.AppendTriangle(1, 3, 4);
            return Join(Box(-2.5, -2, -3, 2, 2.25, 3), tip);
        }

        static MeshPlaneCut Cut(DMesh3 input, Vector3d origin, Vector3d normal, out DMesh3 half, out bool filled)
        {
            half = new DMesh3(input);
            var cut = new MeshPlaneCut(half, origin, normal);
            cut.Cut();
            filled = !cut.CutLoopsFailed && !cut.FoundOpenSpans && cut.FillHoles();
            return cut;
        }

        // each cause alone, in every frame that keeps the shape bit for bit
        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void EachCause_IsNamed_AndFillHolesStaysTrue(string frame)
        {
            Similarity s = Similarity.ByName(frame);
            if (!s.IsExact)
                return;
            var cases = new (DMesh3 Mesh, Vector3d Origin, Vector3d Normal, Found Expected)[] {
                (ChamferedCornerBesideBoxes(), new Vector3d(0, 0, 0.1), Vector3d.AxisZ, Found.SelfIntersections),
                (Saddle(), Vector3d.Zero, -Vector3d.AxisZ, Found.Bowties),
                (HollowWithTip(), Vector3d.Zero, Vector3d.AxisZ, Found.SelfIntersections),
                (Box(0, 0, 0, 1, 1, 1), new Vector3d(0, 0, 1e-13), Vector3d.AxisZ, Found.DegenerateTriangles),
                (Box(0, 0, 0, 1, 1, 1), new Vector3d(0, 0, 0.5), Vector3d.AxisZ, Found.None),
            };
            for (int i = 0; i < cases.Length; ++i) {
                DMesh3 mesh = Invariance.Transformed(cases[i].Mesh, s);
                Assert.Equal("", MeshRobustRepair.NotCleanReason(mesh));
                MeshPlaneCut cut = Cut(mesh, s.Apply(cases[i].Origin), s.ApplyDirection(cases[i].Normal), out DMesh3 half, out bool filled);
                Assert.True(filled && !cut.CapNotClean, "case " + i);
                Assert.True(cases[i].Expected == cut.CutDefects, $"case {i}: {cut.CutDefects}");
                Assert.True(cut.CutDefects == MeshRobustRepair.FindDefects(half), $"case {i}: {MeshRobustRepair.FindDefects(half)}");
            }
        }

        // the reference on many difficult planes: nothing missed, nothing marked wrongly
        [Fact]
        public void DifficultPlanes_TheMarkIsThatOfTheWholeCheck()
        {
            var disk = new CappedCylinderGenerator() { BaseRadius = 1, TopRadius = 1, Height = 0.1f, Slices = 60, NoSharedVertices = false }.Generate().MakeDMesh();
            MeshTransforms.Rotate(disk, Vector3d.Zero, new Quaterniond(new Vector3d(1, 2, 3).Normalized, 30));
            if (MeshMeasurements.VolumeArea(disk, disk.TriangleIndices(), disk.GetVertex).x < 0)
                disk.ReverseOrientation();
            int marked = 0, clean = 0, seed = 1;
            foreach (DMesh3 solid in new[] { SolidPlaneCutTests.Plate(), SolidPlaneCutTests.TwoRidges(), disk, ChamferedCornerBesideBoxes() }) {
                Assert.Equal("", MeshRobustRepair.NotCleanReason(solid));
                foreach (var plane in SolidPlaneCutTests.DifficultPlanes(solid, 60, seed++)) {
                    foreach (double side in new[] { 1.0, -1.0 }) {
                        MeshPlaneCut cut = Cut(solid, plane.Key, side * plane.Value, out DMesh3 half, out bool filled);
                        if (!filled || half.TriangleCount == 0)
                            continue;
                        Found whole = MeshRobustRepair.FindDefects(half);
                        Assert.True(whole == cut.CutDefects, $"solid {seed - 2}, plane {plane.Key} {side * plane.Value}: {cut.CutDefects}, whole check {whole}");
                        if (whole == Found.None) ++clean; else ++marked;
                    }
                }
            }
            Assert.True(marked >= 20 && clean >= 200, $"{marked} marked, {clean} clean");
        }

        // a second run on one object, and a defect of the input away from the plane, which is not one of the cut
        [Fact]
        public void EveryRunHasItsOwnMark_AndTheInputsDefectsAreNotReported()
        {
            var cut = Cut(Saddle(), Vector3d.Zero, -Vector3d.AxisZ, out _, out _);
            Assert.Equal(Found.Bowties, cut.CutDefects);
            cut.Mesh = Box(0, 0, -1, 1, 1, 1);
            cut.Cut();
            Assert.True(cut.FillHoles());
            Assert.Equal(Found.None, cut.CutDefects);

            DMesh3 crossing = Join(Box(0, 0, 0, 3, 3, 9), Box(2, 2, 5, 4, 4, 6));
            cut = Cut(crossing, new Vector3d(0, 0, 1), -Vector3d.AxisZ, out DMesh3 half, out bool filled);
            Assert.True(filled);
            Assert.Equal(Found.None, cut.CutDefects);
            Assert.Equal(Found.SelfIntersections, MeshRobustRepair.FindDefects(half));

            // (nor after a run that collapsed edges: the vertices it kept are not those of the next mesh)
            cut = Cut(ChamferedCornerBesideBoxes(), new Vector3d(0, 0, 0.1), Vector3d.AxisZ, out _, out _);
            Assert.Equal(Found.SelfIntersections, cut.CutDefects);
            cut.Mesh = Join(Enumerable.Range(0, 10).SelectMany(i => new[] { Box(5 * i, 0, 0, 5 * i + 3, 3, 9), Box(5 * i + 2, 2, 5, 5 * i + 4, 4, 6) }).ToArray());
            cut.PlaneOrigin = new Vector3d(0, 0, 1);
            cut.PlaneNormal = -Vector3d.AxisZ;
            cut.Cut();
            Assert.True(cut.FillHoles());
            Assert.Equal(Found.None, cut.CutDefects);
        }

        // the same mesh with free vertex and triangle ids, which the cut uses again for its new points
        static DMesh3 WithFreeIds(DMesh3 mesh)
        {
            var random = new Random(5);
            var free = new DMesh3();
            var ids = new int[mesh.MaxVertexID];
            var unused = new List<int>();
            foreach (int vid in mesh.VertexIndices()) {
                for (int i = random.Next(3); i > 0; --i)
                    unused.Add(free.AppendVertex(Vector3d.Zero));
                ids[vid] = free.AppendVertex(mesh.GetVertex(vid));
            }
            int a = free.AppendVertex(Vector3d.Zero), b = free.AppendVertex(Vector3d.AxisX);
            foreach (int vid in unused)
                free.AppendTriangle(a, b, vid);
            foreach (Index3i t in mesh.Triangles())
                free.AppendTriangle(ids[t.a], ids[t.b], ids[t.c]);
            // (the lowest id is free last, so it is used first)
            foreach (int vid in Enumerable.Reverse(unused))
                free.RemoveVertex(vid, true, false);
            return free;
        }

        [Fact]
        public void AMeshWithFreeIds_IsCutAsTheCompactOne()
        {
            int marked = 0, seed = 1;
            foreach (DMesh3 solid in new[] { SolidPlaneCutTests.Plate(), SolidPlaneCutTests.TwoRidges(), Saddle(), ChamferedCornerBesideBoxes() }) {
                DMesh3 free = WithFreeIds(solid);
                Assert.True(free.MaxVertexID > free.VertexCount && free.TriangleCount == solid.TriangleCount);
                foreach (var plane in SolidPlaneCutTests.DifficultPlanes(solid, 40, seed++)) {
                    MeshPlaneCut cut = Cut(solid, plane.Key, plane.Value, out DMesh3 half, out bool filled);
                    MeshPlaneCut other = Cut(free, plane.Key, plane.Value, out DMesh3 same, out bool filledToo);
                    string at = $"solid {seed - 2}, plane {plane.Key} {plane.Value}";
                    Assert.True(filled == filledToo && half.TriangleCount == same.TriangleCount, at);
                    if (filled && same.TriangleCount > 0)
                        Assert.True(other.CutDefects == MeshRobustRepair.FindDefects(same), $"{at}: {other.CutDefects}");
                    marked += filled && other.CutDefects != Found.None ? 1 : 0;
                }
            }
            Assert.True(marked >= 10, marked + " marked");
        }

        [Fact]
        public void TheSecondCutOfOneMesh_IsMarked()
        {
            var mesh = new GridBox3Generator() { Box = new Box3d(Vector3d.Zero, Vector3d.One), EdgeVertices = 5, NoSharedVertices = false }.Generate().MakeDMesh();
            var first = new MeshPlaneCut(mesh, new Vector3d(0, 0, 0.05), Vector3d.AxisZ);
            first.Cut();
            Assert.True(first.FillHoles());
            Assert.Equal("", MeshRobustRepair.NotCleanReason(mesh));
            var second = new MeshPlaneCut(mesh, new Vector3d(0, 0, -1 + 1e-13), Vector3d.AxisZ);
            second.Cut();
            Assert.True(second.FillHoles());
            Assert.Equal(Found.DegenerateTriangles, second.CutDefects);
            // (the mark is that of the last FillHoles, not of the run before)
            second.PlaneOrigin = new Vector3d(0, 0, -2);
            second.Cut();
            Assert.Equal(Found.None, second.CutDefects);
        }

        // slivers come first in the order of the vertices, and the crossing is with the first or a later moved triangle
        [Fact]
        public void SeveralDefects_AreAllNamed_InEveryOrder()
        {
            DMesh3 both = WithFreeIds(Join(Box(5, 0, -1, 6, 1, 1e-13), Saddle()));
            Assert.Equal("", MeshRobustRepair.NotCleanReason(both));
            MeshPlaneCut cut = Cut(both, Vector3d.Zero, -Vector3d.AxisZ, out DMesh3 half, out bool filled);
            Assert.True(filled);
            Assert.Equal(Found.DegenerateTriangles | Found.Bowties, cut.CutDefects);
            Assert.Equal(MeshRobustRepair.FindDefects(half), cut.CutDefects);

            var random = new Random(2);
            var crossing = new int[2];
            // (the small boxes are beside one triangle of each wall only)
            DMesh3 large = ChamferedCornerBesideBoxes(), small = Join(ChamferedCorner(), Box(3e-7, 0.1, -0.12, 0.05, 0.12, -0.1), Box(0.1, 3e-7, -0.12, 0.12, 0.05, -0.1));
            for (int i = 0; i < 80; ++i) {
                DMesh3 scene = i % 2 == 0 ? large : small;
                var mesh = new DMesh3();
                int[] order = Enumerable.Range(0, scene.MaxVertexID).OrderBy(v => random.Next()).ToArray(), place = new int[order.Length];
                foreach (int v in order)
                    place[v] = mesh.AppendVertex(scene.GetVertex(v));
                foreach (Index3i t in scene.Triangles().OrderBy(t => random.Next()))
                    mesh.AppendTriangle(place[t.a], place[t.b], place[t.c]);
                cut = Cut(mesh, new Vector3d(0, 0, 0.1), Vector3d.AxisZ, out half, out filled);
                Assert.True(filled);
                Assert.True(MeshRobustRepair.FindDefects(half) == cut.CutDefects, $"order {i}: {cut.CutDefects}");
                crossing[i % 2] += cut.CutDefects == Found.SelfIntersections ? 1 : 0;
            }
            Assert.True(crossing[0] >= 10 && crossing[1] >= 10, crossing[0] + " " + crossing[1]);
        }

        [Fact]
        public void ABadCap_IsMarkedToo()
        {
            MeshPlaneCut cut = Cut(Join(Box(0, 0, 0, 3, 3, 3), Box(1, 1, 1, 2, 2, 2)), new Vector3d(0, 0, 1.4), Vector3d.AxisZ, out _, out bool filled);
            Assert.True(!filled && cut.CapNotClean);
            Assert.Equal(Found.SelfIntersections, cut.CutDefects);
        }

        // Cut() on an instance that has cut and filled another mesh: everything the first one said is gone
        [Fact]
        public void TheNextCut_ForgetsTheFirst()
        {
            MeshPlaneCut cut = Cut(Join(Box(0, 0, 0, 3, 3, 3), Box(1, 1, 1, 2, 2, 2)), new Vector3d(0, 0, 1.4), Vector3d.AxisZ, out _, out bool filled);
            Assert.True(!filled && cut.CapNotClean && cut.LoopFillTriangles.Count == 2);
            cut.Mesh = Box(0, 0, 0, 1, 1, 1);
            cut.PlaneOrigin = new Vector3d(0, 0, 0.5);
            Assert.True(cut.Cut());
            Assert.False(cut.CapNotClean);
            Assert.Null(cut.LoopFillTriangles);
            Assert.Equal(Found.None, cut.CutDefects);
            Assert.Single(cut.CutLoops);
            Assert.True(cut.FillHoles() && cut.Mesh.IsClosed());
        }
    }
}
