using System;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    // triangles that SafeRounding changes must keep the group and the source of the face they stand for, also where the rounding removes
    // all vertices of that face: a layer of vertices of one input a hair beside a face of the other (#3699)
    public class ExactBooleanThinLayerLabelTests
    {
        // the box [-1, 1]^3 with a grid of cells on each side; groups 1 to 6 by side
        static DMesh3 GridBox(int cells)
        {
            DMesh3 box = new GridBox3Generator { Box = new Box3d(Vector3d.Zero, Vector3d.One), EdgeVertices = cells + 1 }.Generate().MakeDMesh();
            new MergeCoincidentEdges(box).Apply();
            return new DMesh3(box, true);
        }

        [Theory]
        [InlineData(2)]
        [InlineData(4)]
        [InlineData(8)]
        public void CutFacesKeepTheirGroup_LayerBesideThePlane(int cells)
        {
            DMesh3 box = GridBox(cells);
            box.EnableTriangleGroups(1);
            foreach (int t in box.TriangleIndices())
                box.SetTriangleGroup(t, 1);
            var cut = new SolidPlaneCut(box, new Vector3d(0, 0, -1e-12), Vector3d.AxisZ);
            Assert.True(cut.Compute(), cut.Error);
            foreach (DMesh3 half in new[] { cut.Kept, cut.Removed }) {
                Assert.True(half.IsClosed());
                Assert.Equal(4.0, half.TriangleIndices().Where(t => half.GetTriangleGroup(t) == cut.CutGroupID).Sum(half.GetTriArea), 6);
                // (the other faces of a half: one side of the box and four halves of sides)
                Assert.Equal(12.0, half.TriangleIndices().Where(t => half.GetTriangleGroup(t) != cut.CutGroupID).Sum(half.GetTriArea), 6);
            }
        }

        // the lower half of the box, cut by a box whose top face lies 1e-12 below a layer of the grid: the faces of the result at that
        // height come from the cutting box (input 1), every other from the gridded box (input 0)
        [Theory]
        [InlineData(2, false)]
        [InlineData(4, false)]
        [InlineData(8, false)]
        [InlineData(2, true)]
        [InlineData(4, true)]
        [InlineData(8, true)]
        public void Difference_LabelsOfTheFacesAtTheLayer(int cells, bool provenance)
        {
            DMesh3 box = GridBox(cells);
            box.EnableTriangleGroups(1);
            foreach (int t in box.TriangleIndices())
                box.SetTriangleGroup(t, 1);
            DMesh3 cutter = new TrivialBox3Generator { Box = new Box3d(new Vector3d(0, 0, -2 - 1e-12), new Vector3d(2, 2, 2)) }.Generate().MakeDMesh();
            cutter.EnableTriangleGroups(2);
            foreach (int t in cutter.TriangleIndices())
                cutter.SetTriangleGroup(t, 2);
            var op = new ExactMeshBoolean(box, cutter, ExactMeshBoolean.Operations.Difference) { PreserveTriangleGroups = true, TrackFaceProvenance = provenance };
            Assert.True(op.Compute());
            Assert.True(op.Rounding.IsClean);
            DMesh3 r = op.Result;
            int cutGroup = r.TriangleIndices().Select(r.GetTriangleGroup).Max();
            double atLayer = 0;
            foreach (int t in r.TriangleIndices()) {
                bool flat = r.GetTriNormal(t).z < -0.9;
                Assert.Equal(flat, r.GetTriangleGroup(t) == cutGroup);
                if (provenance)
                    Assert.Equal(flat ? 1 : 0, op.ResultProvenance[t].MeshIndex);
                if (flat)
                    atLayer += r.GetTriArea(t);
            }
            Assert.Equal(4.0, atLayer, 6);
        }

        [Fact]
        public void Difference_LabelsInEveryFrame()
        {
            foreach (Similarity s in Similarity.All()) {
                DMesh3 box = Moved(GridBox(4), s);
                DMesh3 cutter = Moved(new TrivialBox3Generator { Box = new Box3d(new Vector3d(0, 0, -2 - 1e-12), new Vector3d(2, 2, 2)) }.Generate().MakeDMesh(), s);
                var op = new ExactMeshBoolean(box, cutter, ExactMeshBoolean.Operations.Difference) { TrackFaceProvenance = true };
                Assert.True(op.Compute(), s.Name);
                // (far from the origin the coordinates are rounded, and slivers at the edges have no defined side: areas, not triangles)
                double cut = op.Result.TriangleIndices().Where(t => op.ResultProvenance[t].MeshIndex == 1).Sum(op.Result.GetTriArea) / (s.Scale * s.Scale);
                Assert.True(Math.Abs(cut - 4.0) < 1e-3, s.Name + " " + cut);
            }
        }

        // one triangle of side 1 in the plane z, facing +z (or -z)
        static DMesh3 Plate(double z, bool down = false)
        {
            var m = new DMesh3();
            int a = m.AppendVertex(new Vector3d(0, 0, z)), b = m.AppendVertex(new Vector3d(1, 0, z)), c = m.AppendVertex(new Vector3d(0, 1, z));
            m.AppendTriangle(a, down ? c : b, down ? b : c);
            return m;
        }

        // the labels of a new triangle in z = 0, where the old triangle at its vertices is from sources[0] and the others have lost theirs
        static int InputOfNewTriangle(double roundingMaxLength, params DMesh3[] sources)
        {
            var before = sources.Select((_, i) => i == 0 ? new Index3i(0, 8, 9) : new Index3i(10 * i, 10 * i + 1, 10 * i + 2)).ToArray();
            var prov = sources.Select((_, i) => new TriangleProvenance { MeshIndex = sources.Length - 1 - i, SourceTriangle = 0 }).ToArray();
            var byInput = Enumerable.Reverse(sources).ToArray();
            return ExactMeshBoolean.RederiveProvenance(Plate(0), byInput, before, prov, roundingMaxLength)[0].MeshIndex;
        }

        [Fact]
        public void AFaceTurnedTheOtherWayAtTheVerticesIsNotEnough()
        {
            // at the vertices: a face 1e-12 away that looks down; elsewhere: the face itself
            Assert.Equal(0, InputOfNewTriangle(1e-9, Plate(1e-12, true), Plate(0)));
        }

        [Fact]
        public void AllFacesWithinTheDriftOfTheNearestCompete()
        {
            // at the vertices: a face far away; the nearest is input 1 at 1.8e-3, and input 0 is within the drift of it at 2.5e-3,
            // farther than the first search box: the lowest input wins, as it does for the faces at the vertices
            Assert.Equal(0, InputOfNewTriangle(1e-3, Plate(1), Plate(1.8e-3), Plate(-2.5e-3)));
        }

        // a slot whose floor lies in z = 0, and a cut 1e-11 below the floor: the floor looks up, the cut face of the removed half down
        [Fact]
        public void CutFacesKeepTheirGroup_SlotFloorBesideThePlane()
        {
            DMesh3 slot = new TrivialBox3Generator { Box = new Box3d(new Vector3d(0, 0, 2), new Vector3d(0.5, 4, 2)) }.Generate().MakeDMesh();
            var op = new ExactMeshBoolean(GridBox(2), slot, ExactMeshBoolean.Operations.Difference);
            Assert.True(op.Compute());
            var solid = new DMesh3(op.Result, true);
            solid.EnableTriangleGroups(1);
            foreach (int t in solid.TriangleIndices())
                solid.SetTriangleGroup(t, 1);
            var cut = new SolidPlaneCut(solid, new Vector3d(0, 0, -1e-11), Vector3d.AxisZ);
            Assert.True(cut.Compute(), cut.Error);
            foreach (DMesh3 half in new[] { cut.Kept, cut.Removed })
                Assert.Equal(4.0, half.TriangleIndices().Where(t => half.GetTriangleGroup(t) == cut.CutGroupID).Sum(half.GetTriArea), 6);
        }

        [Fact]
        public void GroupsAlsoAskForAFaceThatFacesTheSameWay()
        {
            // at the vertex: a face 1e-13 away that looks down (group 1); elsewhere: the face itself (group 2)
            var before = new[] {
                new Vector3d(0, 0, 1e-13), new Vector3d(2, 0, 1e-13), new Vector3d(0, 2, 1e-13),
                new Vector3d(0, 0, 0), new Vector3d(2, 0, 0), new Vector3d(0, 2, 0)
            };
            var tris = new[] { new Index3i(0, 2, 1), new Index3i(3, 4, 5) };
            var res = new DMesh3();
            res.EnableTriangleGroups(0);
            foreach (Vector3d v in before)
                res.AppendVertex(v);
            int b = res.AppendVertex(new Vector3d(1, 0, 0)), c = res.AppendVertex(new Vector3d(0, 1, 0));
            int t = res.AppendTriangle(0, b, c);
            var op = new ExactMeshBoolean(new DMesh3(), new DMesh3(), ExactMeshBoolean.Operations.Union) { PreserveTriangleGroups = true, Result = res };
            op.rederive_groups(tris, before, new[] { 1, 2 });
            Assert.Equal(2, res.GetTriangleGroup(t));
        }

        [Fact]
        public void AWallAtRightAnglesAtTheVerticesIsNotEnough()
        {
            // at the vertices: a wall through the centroid of the new triangle; elsewhere: the face itself, 1e-12 off
            var wall = new DMesh3();
            int a = wall.AppendVertex(new Vector3d(1.0 / 3, -1, -1)), b = wall.AppendVertex(new Vector3d(1.0 / 3, 2, -1)), c = wall.AppendVertex(new Vector3d(1.0 / 3, 0, 2));
            wall.AppendTriangle(a, b, c);
            Assert.Equal(0, InputOfNewTriangle(1e-9, wall, Plate(1e-12)));
        }

        [Fact]
        public void TheSearchReachesTheDriftBeyondTheNearestAtTheVertices()
        {
            // at the vertices: input 1 at 1.8e-3, farther than the drift; input 0 at 2.5e-3, within the drift of it
            Assert.Equal(0, InputOfNewTriangle(1e-3, Plate(1.8e-3), Plate(-2.5e-3)));
        }

        static DMesh3 Moved(DMesh3 mesh, Similarity s)
        {
            var moved = new DMesh3(mesh);
            foreach (int v in moved.VertexIndices())
                moved.SetVertex(v, s.Apply(moved.GetVertex(v)));
            return moved;
        }
    }
}
