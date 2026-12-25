using System;
using System.Collections.Generic;
using g3;
using gs;
using Xunit;

namespace g3.Tests.BugHuntG5.R2
{
    public class R2_MeshFidelityMetrics_B_Tests
    {
        static DMesh3 MakeFlatUnitSquare()
        {
            var m = new DMesh3();
            int v0 = m.AppendVertex(new Vector3d(0.0, 0.0, 0.0));
            int v1 = m.AppendVertex(new Vector3d(1.0, 0.0, 0.0));
            int v2 = m.AppendVertex(new Vector3d(1.0, 1.0, 0.0));
            int v3 = m.AppendVertex(new Vector3d(0.0, 1.0, 0.0));
            m.AppendTriangle(v0, v1, v2);
            m.AppendTriangle(v0, v2, v3);
            return m;
        }

        static DMesh3 MakeUnitCube()
        {
            var m = new DMesh3();
            int v0 = m.AppendVertex(new Vector3d(0.0, 0.0, 0.0));
            int v1 = m.AppendVertex(new Vector3d(1.0, 0.0, 0.0));
            int v2 = m.AppendVertex(new Vector3d(1.0, 1.0, 0.0));
            int v3 = m.AppendVertex(new Vector3d(0.0, 1.0, 0.0));
            int v4 = m.AppendVertex(new Vector3d(0.0, 0.0, 1.0));
            int v5 = m.AppendVertex(new Vector3d(1.0, 0.0, 1.0));
            int v6 = m.AppendVertex(new Vector3d(1.0, 1.0, 1.0));
            int v7 = m.AppendVertex(new Vector3d(0.0, 1.0, 1.0));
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
            return m;
        }

        [Fact]
        public void SharpEdges_CollapsedTriangleOnBoundaryEdge_NotCountedAsNonManifoldSharpEdge()
        {
            DMesh3 clean = MakeFlatUnitSquare();
            DMesh3 withCollapsed = MakeFlatUnitSquare();
            int vDup = withCollapsed.AppendVertex(new Vector3d(1.0, 0.0, 0.0));
            int tid = withCollapsed.AppendTriangle(1, 0, vDup);
            Assert.True(tid >= 0);

            List<Vector3d> sharp = MeshFidelityMetrics.SharpEdges(withCollapsed, 30.0, 1e-5);
            Assert.Empty(sharp);

            var f = new MeshFidelityMetrics(clean, withCollapsed) {
                SurfaceSamples = 200,
                EdgeSamples = 200,
                VolumeSamples = 0,
                OuterSurface = false,
                Curvature = false,
                Parallel = false
            };
            Assert.True(f.Compute());
            Assert.Equal(0.0, f.SharpEdgeLengthMesh);
            Assert.Equal(0.0, f.EdgeChamfer);
        }

        [Fact]
        public void SharpEdges_NonManifoldEdgeWithSecondFaceDegenerate_NormalIsZero()
        {
            var m = new DMesh3();
            int a0 = m.AppendVertex(new Vector3d(0.0, 0.0, 0.0));
            int b0 = m.AppendVertex(new Vector3d(1.0, 0.0, 0.0));
            int c0 = m.AppendVertex(new Vector3d(0.0, 1.0, 0.0));
            m.AppendTriangle(a0, b0, c0);

            int a1 = m.AppendVertex(new Vector3d(0.0, 0.0, 0.0));
            int b1 = m.AppendVertex(new Vector3d(1.0, 0.0, 0.0));
            int c1 = m.AppendVertex(new Vector3d(0.5, 0.0, 0.0));
            m.AppendTriangle(a1, b1, c1);

            int a2 = m.AppendVertex(new Vector3d(0.0, 0.0, 0.0));
            int b2 = m.AppendVertex(new Vector3d(1.0, 0.0, 0.0));
            int c2 = m.AppendVertex(new Vector3d(0.0, 0.0, 1.0));
            m.AppendTriangle(a2, b2, c2);

            var normals = new List<Vector3d>();
            List<Vector3d> edges = MeshFidelityMetrics.SharpEdges(m, 30.0, 1e-5, normals);
            Assert.Equal(2, edges.Count);
            Assert.Single(normals);
            Assert.Equal(Vector3d.Zero, normals[0]);
        }

        [Fact]
        public void Compute_OneShotCancelInsideOuterFaces_ReturnsFalseAndResetsOutputs()
        {
            DMesh3 cubeA = MakeUnitCube();
            DMesh3 cubeB = MakeUnitCube();
            bool fired = false;
            var f = new MeshFidelityMetrics(cubeA, cubeB) {
                SurfaceSamples = 200,
                EdgeSamples = 200,
                VolumeSamples = 200,
                OuterSurface = true,
                Curvature = false,
                Parallel = false,
                JudgeChunk = 1
            };
            f.CancelF = () => {
                if (!fired && f.OuterFaceRounds == 1) {
                    fired = true;
                    return true;
                }
                return false;
            };

            bool ok = f.Compute();
            Assert.True(fired);
            Assert.False(ok);
            Assert.True(double.IsNaN(f.Size));
            Assert.Null(f.Precision);
        }
    }
}
