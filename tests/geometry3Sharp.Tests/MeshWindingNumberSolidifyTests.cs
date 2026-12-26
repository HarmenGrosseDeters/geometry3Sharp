using System;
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
    }
}
