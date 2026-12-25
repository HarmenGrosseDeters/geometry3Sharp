using System;
using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntG4.OpenContract
{
    public class MeshUtilOpenContractTests
    {
        private static double SignedVolume(DMesh3 mesh)
        {
            double sum = 0.0;
            foreach (int tid in mesh.TriangleIndices()) {
                Index3i t = mesh.GetTriangle(tid);
                Vector3d a = mesh.GetVertex(t.a);
                Vector3d b = mesh.GetVertex(t.b);
                Vector3d c = mesh.GetVertex(t.c);
                sum += a.Dot(b.Cross(c));
            }
            return sum / 6.0;
        }

        private static DMesh3 MakeFlatDiamondForCollapse(double scale, out int centerEdgeId)
        {
            DMesh3 mesh = new DMesh3(false, false, false, false);
            int v0 = mesh.AppendVertex(new Vector3d(0.0, 0.0, 0.0));
            int v1 = mesh.AppendVertex(new Vector3d(scale, 0.0, 0.0));
            int v2 = mesh.AppendVertex(new Vector3d(0.5 * scale, scale, 0.0));
            int v3 = mesh.AppendVertex(new Vector3d(0.5 * scale, -scale, 0.0));
            int v4 = mesh.AppendVertex(new Vector3d(-scale, 0.0, 0.0));
            int v5 = mesh.AppendVertex(new Vector3d(2.0 * scale, 0.0, 0.0));
            mesh.AppendTriangle(v0, v1, v2);
            mesh.AppendTriangle(v1, v0, v3);
            mesh.AppendTriangle(v0, v2, v4);
            mesh.AppendTriangle(v0, v4, v3);
            mesh.AppendTriangle(v1, v5, v2);
            mesh.AppendTriangle(v1, v3, v5);
            centerEdgeId = mesh.FindEdge(v0, v1);
            return mesh;
        }

        // mesh/MeshUtil.cs:46-56 - ScaleMesh has "// TODO: normals" and silently leaves vertex normals stale under non-uniform scaling
        [Fact]
        public void S03_ScaleMesh_NonUniformScale_UpdatesVertexNormals()
        {
            DMesh3 mesh = new DMesh3(MeshComponents.VertexNormals);
            Vector3f initNormal = (Vector3f)(new Vector3d(1.0, 1.0, 0.0).Normalized);
            int v0 = mesh.AppendVertex(new NewVertexInfo(new Vector3d(1.0, 0.0, 0.0), initNormal));
            int v1 = mesh.AppendVertex(new NewVertexInfo(new Vector3d(0.0, 1.0, 0.0), initNormal));
            int v2 = mesh.AppendVertex(new NewVertexInfo(new Vector3d(1.0, 0.0, 1.0), initNormal));
            mesh.AppendTriangle(v0, v1, v2);

            MeshUtil.ScaleMesh(mesh, Frame3f.Identity, new Vector3f(1.0f, 4.0f, 1.0f));

            // Plane x + y = 1 scaled by (1, 4, 1) becomes x + y/4 = 1, unit normal (4, 1, 0) / sqrt(17)
            Vector3d expectedNormal = new Vector3d(4.0, 1.0, 0.0).Normalized;
            foreach (int vid in mesh.VertexIndices()) {
                Vector3d actualNormal = mesh.GetVertexNormal(vid);
                Assert.True(actualNormal.EpsilonEqual(expectedNormal, 1e-4),
                    "Expected updated normal " + expectedNormal + " but got " + actualNormal);
            }
        }

        // mesh/MeshUtil.cs:46-56 - ScaleMesh with negative-determinant scale does not reverse triangles, silently turning closed mesh inside-out
        [Fact]
        public void S04_ScaleMesh_MirroredScale_PreservesPositiveSignedVolume()
        {
            DMesh3 mesh = new DMesh3(MeshComponents.VertexNormals);
            int v0 = mesh.AppendVertex(new Vector3d(0.0, 0.0, 0.0));
            int v1 = mesh.AppendVertex(new Vector3d(1.0, 0.0, 0.0));
            int v2 = mesh.AppendVertex(new Vector3d(0.0, 1.0, 0.0));
            int v3 = mesh.AppendVertex(new Vector3d(0.0, 0.0, 1.0));
            mesh.AppendTriangle(v0, v2, v1);
            mesh.AppendTriangle(v0, v1, v3);
            mesh.AppendTriangle(v0, v3, v2);
            mesh.AppendTriangle(v1, v2, v3);
            Assert.True(mesh.CheckValidity(false, FailMode.ReturnOnly));
            Assert.True(SignedVolume(mesh) > 0.0);

            MeshUtil.ScaleMesh(mesh, Frame3f.Identity, new Vector3f(-1.0f, 1.0f, 1.0f));

            double volAfter = SignedVolume(mesh);
            Assert.True(volAfter > 0.0, "Mirrored ScaleMesh inverted mesh to negative signed volume " + volAfter);
        }

        // mesh/MeshUtil.cs:63-72 - OpeningAngleD silently returns 90 deg when an adjacent triangle is degenerate (zero-area)
        [Fact]
        public void S05_OpeningAngleD_DegenerateAdjacentTriangle_DoesNotSilentlyReturn90Deg()
        {
            DMesh3 mesh = new DMesh3(false, false, false, false);
            int v0 = mesh.AppendVertex(new Vector3d(0.0, 0.0, 0.0));
            int v1 = mesh.AppendVertex(new Vector3d(2.0, 0.0, 0.0));
            int v2 = mesh.AppendVertex(new Vector3d(1.0, 1.0, 0.0));
            int v3 = mesh.AppendVertex(new Vector3d(1.0, 0.0, 0.0)); // collinear on edge (v0, v1)
            mesh.AppendTriangle(v0, v1, v2);
            mesh.AppendTriangle(v1, v0, v3);
            Assert.True(mesh.CheckValidity(false, FailMode.ReturnOnly));
            int eid = mesh.FindEdge(v0, v1);

            double angle = MeshUtil.OpeningAngleD(mesh, eid);

            Assert.True(double.IsNaN(angle) || angle == double.MaxValue,
                "Expected NaN or double.MaxValue for degenerate adjacent triangle, got " + angle);
        }

        // mesh/MeshUtil.cs:96-132 - CheckIfCollapseCreatesFlip swallows NaN target (NaN <= 0 is false) and reports safe (false)
        [Fact]
        public void S12_CheckIfCollapseCreatesFlip_NaNTargetPosition_ReturnsTrue()
        {
            int eid;
            DMesh3 mesh = MakeFlatDiamondForCollapse(1.0, out eid);

            bool flips = MeshUtil.CheckIfCollapseCreatesFlip(mesh, eid, new Vector3d(double.NaN, 0.0, 0.0));

            Assert.True(flips);
        }

        // mesh/MeshUtil.cs:178-193 - GetEdgeFlipTris on a boundary edge silently returns normally with InvalidID (-1) vertices in orig_t1/flip_t0/flip_t1
        [Fact]
        public void S19_GetEdgeFlipTris_BoundaryEdge_RejectsNonFlippableEdge()
        {
            DMesh3 mesh = new DMesh3(false, false, false, false);
            int v0 = mesh.AppendVertex(new Vector3d(0.0, 0.0, 0.0));
            int v1 = mesh.AppendVertex(new Vector3d(1.0, 0.0, 0.0));
            int v2 = mesh.AppendVertex(new Vector3d(0.0, 1.0, 0.0));
            mesh.AppendTriangle(v0, v1, v2);
            int boundaryEid = mesh.FindEdge(v0, v1);

            Assert.ThrowsAny<Exception>(() => {
                Index3i orig0, orig1, flip0, flip1;
                MeshUtil.GetEdgeFlipTris(mesh, boundaryEid, out orig0, out orig1, out flip0, out flip1);
            });
        }
    }
}
