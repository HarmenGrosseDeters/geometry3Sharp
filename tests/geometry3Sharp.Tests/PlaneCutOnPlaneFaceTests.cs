using System.Collections.Generic;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// #3325: a face of a closed mesh that lies in the cut plane and faces the kept side (the underside of an overhang,
    /// the bottom face) was kept and capped a second time, so FillHoles returned true with a self-intersecting mesh.
    /// </summary>
    public class PlaneCutOnPlaneFaceTests
    {
        // prism over the L-shaped polygon (0,0) (1,0) (1,1) (2,1) (2,2) (0,2) in x-z, y in [0,1]: the overhang's
        // underside is at z = 1, volume 3
        static DMesh3 OverhangPrism(Similarity s)
        {
            var poly = new[] { new Vector2d(0, 0), new Vector2d(1, 0), new Vector2d(1, 1), new Vector2d(2, 1), new Vector2d(2, 2), new Vector2d(0, 2) };
            var mesh = new DMesh3();
            for (int y = 0; y <= 1; ++y)
                foreach (Vector2d p in poly)
                    mesh.AppendVertex(s.Apply(new Vector3d(p.x, y, p.y)));
            foreach (var t in new[] { new Index3i(2, 3, 4), new Index3i(2, 4, 5), new Index3i(2, 5, 0), new Index3i(2, 0, 1) }) {
                mesh.AppendTriangle(t.a, t.b, t.c);
                mesh.AppendTriangle(t.a + 6, t.c + 6, t.b + 6);
            }
            for (int i = 0; i < 6; ++i) {
                int j = (i + 1) % 6;
                mesh.AppendTriangle(i, i + 6, j + 6);
                mesh.AppendTriangle(i, j + 6, j);
            }
            return mesh;
        }

        static double Volume(DMesh3 mesh) => MeshMeasurements.VolumeArea(mesh, mesh.TriangleIndices(), mesh.GetVertex).x;

        static void AssertCut(Similarity s, double z, int side, double volume)
        {
            DMesh3 mesh = OverhangPrism(s);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(mesh));
            Assert.Equal(3, Volume(OverhangPrism(Similarity.Identity)), 12);
            var cut = new MeshPlaneCut(mesh, s.Apply(new Vector3d(0, 0, z)), side * s.ApplyDirection(Vector3d.AxisZ));
            Assert.True(cut.Cut());
            Assert.True(cut.FillHoles());
            if (volume == 0) {
                Assert.Equal(0, mesh.TriangleCount);
                return;
            }
            Assert.Equal("", MeshRobustRepair.NotCleanReason(mesh));
            double scaled = volume * s.Scale * s.Scale * s.Scale;
            Assert.InRange(Volume(mesh), scaled * (1 - 1e-6), scaled * (1 + 1e-6));
        }

        public static IEnumerable<object[]> Frames()
        {
            foreach (Similarity s in Similarity.All())
                yield return new object[] { s };
        }

        [Theory]
        [MemberData(nameof(Frames))]
        public void CutAtTheUndersideOfAnOverhang_IsCleanAndKeepsTheStem(Similarity s)
        {
            AssertCut(s, 1, 1, 1);      // below: the stem [0,1] x [0,1] x [0,1]
            AssertCut(s, 1, -1, 2);     // above: the slab [0,2] x [0,1] x [1,2], the underside face kept
        }

        // sizes where DMesh3.GetTriNormal is zero (below its normalize threshold, above overflow)
        [Theory]
        [InlineData(1e-16)]
        [InlineData(1e200)]
        public void CutAtTheUnderside_ExtremeSizes(double scale)
        {
            DMesh3 mesh = OverhangPrism(new Similarity("size", scale, Matrix3d.Identity, Vector3d.Zero));
            var cut = new MeshPlaneCut(mesh, new Vector3d(0, 0, scale), Vector3d.AxisZ);
            Assert.True(cut.Cut());
            Assert.True(cut.FillHoles());
            Assert.Equal(16, mesh.TriangleCount);       // the stem: as at size 1
            Assert.True(mesh.IsClosed());
        }

        [Fact]
        public void CutAtTheTopFace_ChangesNothing()
        {
            // the face in the plane that faces the removed side bounds the kept solid: it stays as it is, not refilled
            DMesh3 mesh = OverhangPrism(Similarity.Identity);
            var cut = new MeshPlaneCut(mesh, new Vector3d(0, 0, 2), Vector3d.AxisZ);
            Assert.True(cut.Cut());
            Assert.Empty(cut.CutLoops);
            Assert.Equal(12, mesh.VertexCount);
            Assert.Equal(20, mesh.TriangleCount);
        }

        [Fact]
        public void OpenSheetInThePlane_IsKept()
        {
            var mesh = new DMesh3();       // one triangle in z = 0 that faces down: no solid, nothing to remove
            mesh.AppendTriangle(mesh.AppendVertex(Vector3d.Zero), mesh.AppendVertex(Vector3d.AxisY), mesh.AppendVertex(Vector3d.AxisX));
            Assert.True(new MeshPlaneCut(mesh, Vector3d.Zero, Vector3d.AxisZ).Cut());
            Assert.Equal(1, mesh.TriangleCount);
        }

        [Theory]
        [MemberData(nameof(Frames))]
        public void CutAtTheBottomFace_LeavesNothing(Similarity s)
        {
            AssertCut(s, 0, 1, 0);
            AssertCut(s, 0, -1, 3);
        }
    }
}
