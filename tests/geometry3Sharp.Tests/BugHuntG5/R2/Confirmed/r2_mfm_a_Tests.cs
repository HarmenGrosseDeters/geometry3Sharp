using System;
using System.Collections.Generic;
using g3;
using gs;
using Xunit;

namespace g3.Tests.BugHuntG5.R2
{
    public class R2_MeshFidelityMetrics_A_Tests
    {
        static void AppendBox(DMesh3 m, double x0, double y0, double z0, double x1, double y1, double z1)
        {
            int v0 = m.AppendVertex(new Vector3d(x0, y0, z0));
            int v1 = m.AppendVertex(new Vector3d(x1, y0, z0));
            int v2 = m.AppendVertex(new Vector3d(x1, y1, z0));
            int v3 = m.AppendVertex(new Vector3d(x0, y1, z0));
            int v4 = m.AppendVertex(new Vector3d(x0, y0, z1));
            int v5 = m.AppendVertex(new Vector3d(x1, y0, z1));
            int v6 = m.AppendVertex(new Vector3d(x1, y1, z1));
            int v7 = m.AppendVertex(new Vector3d(x0, y1, z1));

            m.AppendTriangle(v0, v2, v1);
            m.AppendTriangle(v0, v3, v2);
            m.AppendTriangle(v4, v5, v6);
            m.AppendTriangle(v4, v6, v7);
            m.AppendTriangle(v0, v1, v5);
            m.AppendTriangle(v0, v5, v4);
            m.AppendTriangle(v3, v7, v6);
            m.AppendTriangle(v3, v6, v2);
            m.AppendTriangle(v0, v4, v7);
            m.AppendTriangle(v0, v7, v3);
            m.AppendTriangle(v1, v2, v6);
            m.AppendTriangle(v1, v6, v5);
        }

        static DMesh3 MakeBox(double x0, double y0, double z0, double x1, double y1, double z1)
        {
            DMesh3 m = new DMesh3();
            AppendBox(m, x0, y0, z0, x1, y1, z1);
            return m;
        }

        [Fact]
        public void SharpEdges_CollapsedTriangleOnBoundaryEdge_NotReportedAsSharp()
        {
            DMesh3 reference = new DMesh3();
            int v0 = reference.AppendVertex(new Vector3d(0, 0, 0));
            int v1 = reference.AppendVertex(new Vector3d(1, 0, 0));
            int v2 = reference.AppendVertex(new Vector3d(0, 1, 0));
            int v3 = reference.AppendVertex(new Vector3d(1, 1, 0));
            int v4 = reference.AppendVertex(new Vector3d(0, 0, 0));
            reference.AppendTriangle(v0, v1, v2);
            reference.AppendTriangle(v1, v3, v2);
            reference.AppendTriangle(v0, v4, v1);

            DMesh3 mesh = new DMesh3();
            int m0 = mesh.AppendVertex(new Vector3d(0, 0, 0));
            int m1 = mesh.AppendVertex(new Vector3d(1, 0, 0));
            int m2 = mesh.AppendVertex(new Vector3d(0, 1, 0));
            int m3 = mesh.AppendVertex(new Vector3d(1, 1, 0));
            mesh.AppendTriangle(m0, m1, m2);
            mesh.AppendTriangle(m1, m3, m2);

            List<Vector3d> sharp = MeshFidelityMetrics.SharpEdges(reference, 30, 1e-5);
            Assert.Empty(sharp);

            MeshFidelityMetrics f = new MeshFidelityMetrics(reference, mesh) {
                SurfaceSamples = 200,
                EdgeSamples = 200,
                VolumeSamples = 0,
                OuterSurface = false,
                Curvature = false,
                Parallel = false
            };
            Assert.True(f.Compute());
            Assert.Equal(0.0, f.SharpEdgeLengthReference);
            Assert.Equal(0.0, f.EdgeChamfer);
        }

        [Fact]
        public void SharpEdges_NonManifoldEdgeWithDegenerateSecondFace_NormalIsZero()
        {
            DMesh3 mesh = new DMesh3();
            int a0 = mesh.AppendVertex(new Vector3d(0, 0, 0));
            int b0 = mesh.AppendVertex(new Vector3d(0, 0, 1));
            int c0 = mesh.AppendVertex(new Vector3d(0, -1, 0));
            mesh.AppendTriangle(a0, b0, c0);

            int a1 = mesh.AppendVertex(new Vector3d(0, 0, 0));
            int b1 = mesh.AppendVertex(new Vector3d(0, 0, 1));
            int c1 = mesh.AppendVertex(new Vector3d(1e-8, 0, 0.5));
            mesh.AppendTriangle(a1, b1, c1);

            int a2 = mesh.AppendVertex(new Vector3d(0, 0, 0));
            int b2 = mesh.AppendVertex(new Vector3d(0, 0, 1));
            int c2 = mesh.AppendVertex(new Vector3d(1, 0, 0));
            mesh.AppendTriangle(a2, b2, c2);

            List<Vector3d> normals = new List<Vector3d>();
            List<Vector3d> edges = MeshFidelityMetrics.SharpEdges(mesh, 30, 1e-5, normals);

            Assert.Equal(2, edges.Count);
            Assert.Single(normals);
            Assert.Equal(Vector3d.Zero, normals[0]);
        }

        [Fact]
        public void Compute_OneShotCancelDuringOuterFaces_ReturnsFalse()
        {
            DMesh3 reference = MakeBox(0, 0, 0, 1, 1, 1);
            DMesh3 mesh = MakeBox(0, 0, 0, 1, 1, 1);

            MeshFidelityMetrics f = new MeshFidelityMetrics(reference, mesh) {
                SurfaceSamples = 200,
                EdgeSamples = 200,
                VolumeSamples = 200,
                OuterSurface = true,
                Curvature = false,
                Parallel = false
            };

            bool fired = false;
            f.CancelF = () => {
                if (!fired && !double.IsNaN(f.VolumeIoU)) {
                    fired = true;
                    return true;
                }
                return false;
            };

            bool ok = f.Compute();
            Assert.True(fired);
            Assert.False(ok);
            Assert.True(double.IsNaN(f.Size));
        }

        [Fact]
        public void OuterFaceRemovedIds_InconsistentNonCompactReference_MatchesReferenceTriangleIds()
        {
            DMesh3 reference = new DMesh3();
            int d0 = reference.AppendVertex(new Vector3d(0, 0, 0));
            int d1 = reference.AppendVertex(new Vector3d(1, 0, 0));
            int d2 = reference.AppendVertex(new Vector3d(0, 1, 0));
            int dummyTid = reference.AppendTriangle(d0, d1, d2);
            Assert.Equal(0, dummyTid);

            AppendBox(reference, 2, 2, 2, 8, 8, 8);
            AppendBox(reference, 0, 0, 0, 10, 10, 10);
            reference.ReverseTriOrientation(13);
            reference.RemoveTriangle(dummyTid);
            Assert.False(reference.IsTriangle(dummyTid));

            DMesh3 mesh = MakeBox(0, 0, 0, 10, 10, 10);
            MeshFidelityMetrics f = new MeshFidelityMetrics(reference, mesh) {
                SurfaceSamples = 200,
                EdgeSamples = 200,
                VolumeSamples = 200,
                OuterSurface = true,
                Curvature = false,
                Parallel = false
            };

            Assert.True(f.Compute());
            Assert.True(f.OuterFacesConverged);
            Assert.NotNull(f.OuterFaceRemovedIds);
            Assert.Equal(12, f.OuterFaceRemovedIds.Length);
            foreach (int tid in f.OuterFaceRemovedIds) {
                Assert.True(reference.IsTriangle(tid));
                Assert.InRange(tid, 1, 12);
            }
        }

    }
}
