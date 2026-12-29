using System;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// MeshWindingNumberSolidify on solids that are thinner than the grid's cells: an empty result is a failure (EmptyResult), whichever way the parts of
    /// the input face.
    /// </summary>
    public class MeshWindingNumberSolidifyTests
    {
        static DMesh3 Box(Vector3d lo, Vector3d hi, Similarity s, bool inward)
        {
            DMesh3 box = new TrivialBox3Generator { Box = new Box3d((lo + hi) / 2, (hi - lo) / 2), NoSharedVertices = false }.Generate().MakeDMesh();
            foreach (int v in box.VertexIndices())
                box.SetVertex(v, s.Apply(box.GetVertex(v)));
            if (inward)
                box.ReverseOrientation();
            return box;
        }

        // two plates 10 x 10 x 0.02, 10 apart; the grid's cells are about 1.9 wide and none of the plates holds a sample
        static DMesh3 Plates(Similarity s, bool firstInward, bool secondInward)
        {
            DMesh3 plates = Box(new Vector3d(0, 0, 0), new Vector3d(10, 10, 0.02), s, firstInward);
            MeshEditor.Append(plates, Box(new Vector3d(20, 0, 0), new Vector3d(30, 10, 0.02), s, secondInward));
            return plates;
        }

        static MeshWindingNumberSolidify Solidify(DMesh3 mesh)
        {
            return new MeshWindingNumberSolidify(mesh) { Adaptive = false, GridResolution = 16 };
        }

        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void PlatesThatFaceDifferentWays_EmptyResultFails(string name)
        {
            Similarity s = Similarity.ByName(name);
            for (int k = 0; k < 4; ++k) {
                MeshWindingNumberSolidify solidify = Solidify(Plates(s, (k & 1) != 0, (k & 2) != 0));
                Assert.False(solidify.Compute(), "plates " + k);
                Assert.Equal(MeshWindingNumberSolidify.EmptyResult, solidify.ResultReason);
                Assert.False(solidify.Compute(), "again, plates " + k);
                Assert.Equal(MeshWindingNumberSolidify.EmptyResult, solidify.ResultReason);
            }
        }

        // a thick box stored a second time, inside out: the two cancel at every cell size, and the reason says that this can be the cause
        [Fact]
        public void BoxStoredWithBothSides_FailsAndNamesTheCause()
        {
            foreach (Similarity s in Similarity.All()) {
                DMesh3 both = Box(Vector3d.Zero, new Vector3d(10, 10, 10), s, false);
                MeshEditor.Append(both, Box(Vector3d.Zero, new Vector3d(10, 10, 10), s, true));
                foreach (int resolution in new[] { 16, 48 }) {
                    MeshWindingNumberSolidify solidify = Solidify(both);
                    solidify.GridResolution = resolution;
                    Assert.False(solidify.Compute(), s.Name);
                    Assert.Equal(MeshWindingNumberSolidify.EmptyResult, solidify.ResultReason);
                }
            }
            Assert.Contains("cancel each other", MeshWindingNumberSolidify.EmptyResult);
        }

        // a sheet stored with both sides has no solid, alone or twice: the empty result is right
        [Fact]
        public void SheetsWithBothSides_EmptyResultIsRight()
        {
            DMesh3 sheets = new DMesh3();
            foreach (double x in new[] { 0.0, 20.0 }) {
                int a = sheets.AppendVertex(new Vector3d(x, 0, 0)), b = sheets.AppendVertex(new Vector3d(x + 10, 0, 1)), c = sheets.AppendVertex(new Vector3d(x, 10, 2));
                sheets.AppendTriangle(a, b, c);
                sheets.AppendTriangle(b, a, c);
            }
            Assert.True(sheets.IsClosed());
            MeshWindingNumberSolidify solidify = Solidify(sheets);
            Assert.True(solidify.Compute(), solidify.ResultReason);
            Assert.Equal(0, solidify.Result.TriangleCount);
        }

        // two cubes that share an edge: the contour has two sheets that touch there
        static DMesh3 CubesSharingAnEdge(double shift, double angle)
        {
            DMesh3 Cube(Vector3d c) => new TrivialBox3Generator { Box = new Box3d(c, new Vector3d(.5, .5, .5)) }.Generate().MakeDMesh();
            DMesh3 cubes = Cube(Vector3d.Zero);
            MeshEditor.Append(cubes, Cube(new Vector3d(1, 1, shift)));
            MeshTransforms.Rotate(cubes, Vector3d.Zero, new Quaterniond(new Vector3d(1, 2, 3).Normalized, angle));
            return cubes;
        }

        // far from the origin, rounding made the two sheets cross, also at half the cell: refused (SelfIntersectingResult)
        [Theory]
        [InlineData(48, 0.013, 17.0)]
        [InlineData(48, 0.11, 30.0)]
        public void TouchingSheets_AtMapCoordinates_AreParted(int resolution, double shift, double angle)
        {
            DMesh3 input = CubesSharingAnEdge(shift, angle);
            MeshTransforms.Translate(input, new Vector3d(5e5, 5.6e6, 100));
            MeshWindingNumberSolidify solidify = new MeshWindingNumberSolidify(input);
            solidify.GridResolution = resolution;
            Assert.True(solidify.Compute(), solidify.ResultReason);
            DMesh3 first = solidify.Result;
            Assert.Equal("", MeshRobustRepair.NotCleanReason(first, checkSelfIntersections: true));
            Assert.True(solidify.Compute(), "again: " + solidify.ResultReason);
            Assert.Equal(first.VertexIndices().Select(v => first.GetVertex(v)), solidify.Result.VertexIndices().Select(v => solidify.Result.GetVertex(v)));
            // a power of two scales the result bit for bit
            DMesh3 scaled = new DMesh3(input);
            MeshTransforms.Scale(scaled, 1024);
            MeshWindingNumberSolidify big = new MeshWindingNumberSolidify(scaled);
            big.GridResolution = resolution;
            Assert.True(big.Compute(), big.ResultReason);
            Assert.Equal(first.VertexIndices().Select(v => 1024 * first.GetVertex(v)), big.Result.VertexIndices().Select(v => big.Result.GetVertex(v)));
        }

        // two tetrahedra of height 1, the tip of the upper one dipping the given depth into the top face of the lower one
        static DMesh3 TipInFace(double depth, Vector3d at)
        {
            DMesh3 mesh = new DMesh3();
            void Tetrahedron(Vector3d a, Vector3d b, Vector3d c, Vector3d d)
            {
                int i = mesh.AppendVertex(at + a), j = mesh.AppendVertex(at + b), k = mesh.AppendVertex(at + c), l = mesh.AppendVertex(at + d);
                mesh.AppendTriangle(i, j, k);
                mesh.AppendTriangle(i, l, j);
                mesh.AppendTriangle(j, l, k);
                mesh.AppendTriangle(k, l, i);
            }
            Tetrahedron(new Vector3d(-2, -1, 0), new Vector3d(0, 2, 0), new Vector3d(2, -1, 0), new Vector3d(0, 0, -1));
            Tetrahedron(new Vector3d(0, 0, -depth), new Vector3d(1, -0.5, 1), new Vector3d(0, 1, 1), new Vector3d(-1, -0.5, 1));
            return mesh;
        }

        [Fact]
        public void PartTouchingSheets_OnlyCuresShallowCrossingsFarFromTheOrigin()
        {
            var map = new Vector3d(5e5, 5.6e6, 100);
            DMesh3 hairline = TipInFace(2e-9, map), original = TipInFace(2e-9, map);
            Assert.True(MeshRepairMetrics.HasSelfIntersections(hairline));
            Assert.True(MeshWindingNumberSolidify.part_touching_sheets(hairline, 1.0));
            Assert.False(MeshRepairMetrics.HasSelfIntersections(hairline));
            foreach (int v in hairline.VertexIndices())
                Assert.InRange(hairline.GetVertex(v).Distance(original.GetVertex(v)), 0, 3.01e-3);
            // a deep crossing stays
            Assert.False(MeshWindingNumberSolidify.part_touching_sheets(TipInFace(0.1, map), 1.0));
            // nothing crosses: nothing to cure
            Assert.False(MeshWindingNumberSolidify.part_touching_sheets(TipInFace(-0.1, map), 1.0));
            // near the origin the crossing is left alone
            Assert.False(MeshWindingNumberSolidify.part_touching_sheets(TipInFace(2e-9, Vector3d.Zero), 1.0));
            // ... and at 100,000 cells from it: below the limit of a million
            Assert.False(MeshWindingNumberSolidify.part_touching_sheets(TipInFace(2e-9, new Vector3d(1e5, 0, 0)), 1.0));
        }
    }
}
