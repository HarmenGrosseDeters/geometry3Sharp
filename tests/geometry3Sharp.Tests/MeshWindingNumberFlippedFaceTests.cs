using System;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// The winding number of a closed mesh is 0 outside only if all of its triangles run the same way round (#3930): with a face turned over, the surface at 1/2 bulges out there,
    /// as in front of an opening. The narrow band took such a mesh for one without a bulge, and the solidify cut it off at the border of its grid
    /// </summary>
    public class MeshWindingNumberFlippedFaceTests
    {
        // a box of size 2 with the face at x = 0 turned over
        static DMesh3 FlippedFace(double turn)
        {
            DMesh3 m = new GridBox3Generator() { Box = new Box3d(new Vector3d(1, 1, 1), new Vector3d(1, 1, 1)), EdgeVertices = 2, NoSharedVertices = false }.Generate().MakeDMesh();
            if (Invariance.Volume(m) < 0) m.ReverseOrientation();
            foreach (int t in m.TriangleIndices().ToArray())
                if (m.GetTriCentroid(t).x == 0) m.ReverseTriOrientation(t);
            MeshTransforms.Rotate(m, Vector3d.Zero, Quaterniond.AxisAngleD(Vector3d.AxisZ, turn));
            return m;
        }

        static MeshWindingNumberGrid Grid(DMesh3 m, MeshWindingNumberGrid.ComputeModes mode, double cell = 0.1)
        {
            var g = new MeshWindingNumberGrid(m, new DMeshAABBTree3(m, true), cell) { ComputeMode = mode };
            g.Compute();
            return g;
        }

        [Fact]
        public void TheNarrowBand_IsOnTheSameSide_AsTheFullGrid()
        {
            DMesh3 m = FlippedFace(12);
            for (int run = 0; run < 2; ++run) {
                MeshWindingNumberGrid band = Grid(m, MeshWindingNumberGrid.ComputeModes.NarrowBand), full = Grid(m, MeshWindingNumberGrid.ComputeModes.FullGrid);
                int inside = 0, other = 0;
                foreach (Vector3i i in gIndices.Grid3Indices(full.Dimensions.x, full.Dimensions.y, full.Dimensions.z)) {
                    if (full[i.x, i.y, i.z] > 0.5f) ++inside;
                    if ((full[i.x, i.y, i.z] > 0.5f) != (band[i.x, i.y, i.z] > 0.5f)) ++other;
                }
                Assert.True(inside > 1000);
                Assert.Equal(0, other);
            }
        }

        [Fact]
        public void TheSolidify_KeepsTheBulge()
        {
            foreach (Similarity sim in Similarity.All()) {
                DMesh3 m = Invariance.Transformed(FlippedFace(0), sim);
                var solidify = new MeshWindingNumberSolidify(m) { GridResolution = 32 };
                Assert.True(solidify.Compute(), sim.Name);
                Assert.Equal("", MeshRobustRepair.NotCleanReason(solidify.Result));
                DMesh3 back = Invariance.MappedBack(solidify.Result, sim);
                // (where the winding number of the input is 1/2 in front of the middle of the face)
                Assert.InRange(back.CachedBounds.Min.x, -0.70, -0.58);
                var octree = new MeshWindingNumberSolidify(m) { GridResolution = 32, Adaptive = true };
                Assert.True(octree.Compute(), sim.Name);
                Assert.InRange(Invariance.Volume(back) / Invariance.Volume(Invariance.MappedBack(octree.Result, sim)), 0.98, 1.02);
            }
        }
    }
}
