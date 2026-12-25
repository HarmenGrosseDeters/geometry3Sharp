using System;
using g3;
using gs;
using Xunit;

namespace g3.Tests.BugHuntG5.Confirmed
{
    public class W3_G3_R1_ConfirmedTests
    {
        static DMesh3 MakeBox(double x0, double y0, double z0, double x1, double y1, double z1,
            bool skipMinusX = false, bool skipPlusX = false)
        {
            DMesh3 m = new DMesh3();
            int v0 = m.AppendVertex(new Vector3d(x0, y0, z0));
            int v1 = m.AppendVertex(new Vector3d(x1, y0, z0));
            int v2 = m.AppendVertex(new Vector3d(x1, y1, z0));
            int v3 = m.AppendVertex(new Vector3d(x0, y1, z0));
            int v4 = m.AppendVertex(new Vector3d(x0, y0, z1));
            int v5 = m.AppendVertex(new Vector3d(x1, y0, z1));
            int v6 = m.AppendVertex(new Vector3d(x1, y1, z1));
            int v7 = m.AppendVertex(new Vector3d(x0, y1, z1));

            m.AppendTriangle(v0, v3, v2);
            m.AppendTriangle(v0, v2, v1);

            m.AppendTriangle(v4, v5, v6);
            m.AppendTriangle(v4, v6, v7);

            if (!skipMinusX)
            {
                m.AppendTriangle(v0, v4, v7);
                m.AppendTriangle(v0, v7, v3);
            }

            if (!skipPlusX)
            {
                m.AppendTriangle(v1, v2, v6);
                m.AppendTriangle(v1, v6, v5);
            }

            m.AppendTriangle(v0, v1, v5);
            m.AppendTriangle(v0, v5, v4);

            m.AppendTriangle(v3, v7, v6);
            m.AppendTriangle(v3, v6, v2);

            return m;
        }

        static void AppendOpenBoxMinusX(DMesh3 m, double x0, double y0, double z0, double x1, double y1, double z1)
        {
            int v0 = m.AppendVertex(new Vector3d(x0, y0, z0));
            int v1 = m.AppendVertex(new Vector3d(x1, y0, z0));
            int v2 = m.AppendVertex(new Vector3d(x1, y1, z0));
            int v3 = m.AppendVertex(new Vector3d(x0, y1, z0));
            int v4 = m.AppendVertex(new Vector3d(x0, y0, z1));
            int v5 = m.AppendVertex(new Vector3d(x1, y0, z1));
            int v6 = m.AppendVertex(new Vector3d(x1, y1, z1));
            int v7 = m.AppendVertex(new Vector3d(x0, y1, z1));

            m.AppendTriangle(v0, v3, v2);
            m.AppendTriangle(v0, v2, v1);
            m.AppendTriangle(v4, v5, v6);
            m.AppendTriangle(v4, v6, v7);
            m.AppendTriangle(v1, v2, v6);
            m.AppendTriangle(v1, v6, v5);
            m.AppendTriangle(v0, v1, v5);
            m.AppendTriangle(v0, v5, v4);
            m.AppendTriangle(v3, v7, v6);
            m.AppendTriangle(v3, v6, v2);
        }

        static double BruteForceWindingNumber(DMesh3 mesh, Vector3d p)
        {
            double sum = 0.0;
            Vector3d a = Vector3d.Zero, b = Vector3d.Zero, c = Vector3d.Zero;
            foreach (int tid in mesh.TriangleIndices())
            {
                mesh.GetTriVertices(tid, ref a, ref b, ref c);
                Vector3d pa = a - p;
                Vector3d pb = b - p;
                Vector3d pc = c - p;
                double la = pa.Length;
                double lb = pb.Length;
                double lc = pc.Length;
                if (la == 0.0 || lb == 0.0 || lc == 0.0)
                    continue;
                double num = pa.x * (pb.y * pc.z - pc.y * pb.z)
                           - pa.y * (pb.x * pc.z - pc.x * pb.z)
                           + pa.z * (pb.x * pc.y - pc.x * pb.y);
                double den = la * lb * lc
                           + (pa.x * pb.x + pa.y * pb.y + pa.z * pb.z) * lc
                           + (pb.x * pc.x + pb.y * pc.y + pb.z * pc.z) * la
                           + (pc.x * pa.x + pc.y * pa.y + pc.z * pa.z) * lb;
                sum += 2.0 * Math.Atan2(num, den);
            }
            return sum / (4.0 * Math.PI);
        }

        [Fact]
        public void NarrowBand_NestedOpenBoxesDefaultSettings_MatchesBruteForceSide()
        {
            DMesh3 mesh = new DMesh3();
            AppendOpenBoxMinusX(mesh, 0.0, 0.0, 0.0, 6.0, 6.0, 6.0);
            AppendOpenBoxMinusX(mesh, 0.2, 0.2, 0.2, 5.8, 5.8, 5.8);
            DMeshAABBTree3 spatial = new DMeshAABBTree3(mesh, true);

            MeshWindingNumberGrid g = new MeshWindingNumberGrid(mesh, spatial, 0.5);
            g.Compute();

            double dx = (float)0.5;
            Vector3d origin = g.GridOriginD;
            Vector3d pStart = new Vector3d(origin.x, origin.y + 8 * dx, origin.z + 8 * dx);
            Vector3d pCenter = new Vector3d(origin.x + 8 * dx, origin.y + 8 * dx, origin.z + 8 * dx);

            Assert.True(BruteForceWindingNumber(mesh, pStart) > 0.65);
            Assert.True(BruteForceWindingNumber(mesh, pCenter) > 1.65);

            Assert.True(g[0, 8, 8] > g.WindingIsoValue);
            Assert.True(g[8, 8, 8] > g.WindingIsoValue);
        }

        [Fact]
        public void FullGrid_FastWinding_SmallGrid_RespectsCancelF()
        {
            DMesh3 mesh = MakeBox(0.0, 0.0, 0.0, 1.0, 1.0, 1.0);
            DMeshAABBTree3 spatial = new DMeshAABBTree3(mesh, true);
            int cancelChecks = 0;

            MeshWindingNumberGrid g = new MeshWindingNumberGrid(mesh, spatial, 0.5)
            {
                ComputeMode = MeshWindingNumberGrid.ComputeModes.FullGrid,
                UseFastWindingNumber = true,
                BufferCells = 0,
                CancelF = () =>
                {
                    cancelChecks++;
                    return true;
                }
            };
            g.Compute();

            Assert.True(cancelChecks > 0);
            Assert.Equal(0, g.WindingEvaluations);
        }

        [Fact]
        public void NarrowBand_CancelBeforeStart_DoesZeroWindingEvaluations()
        {
            DMesh3 mesh = MakeBox(0.0, 0.0, 0.0, 2.0, 2.0, 2.0);
            DMeshAABBTree3 spatial = new DMeshAABBTree3(mesh, true);

            MeshWindingNumberGrid g = new MeshWindingNumberGrid(mesh, spatial, 0.5)
            {
                ComputeMode = MeshWindingNumberGrid.ComputeModes.NarrowBand,
                CancelF = () => true
            };
            g.Compute();

            Assert.Equal(0, g.WindingEvaluations);
        }

        [Fact]
        public void Reuse_SecondCompute_FullGridOrNoWantSDF_ClearsStaleSDFGrid()
        {
            DMesh3 mesh = MakeBox(0.0, 0.0, 0.0, 2.0, 2.0, 2.0);
            DMeshAABBTree3 spatial = new DMeshAABBTree3(mesh, true);

            MeshWindingNumberGrid g = new MeshWindingNumberGrid(mesh, spatial, 0.5)
            {
                ComputeMode = MeshWindingNumberGrid.ComputeModes.NarrowBand,
                WantMeshSDFGrid = true
            };
            g.Compute();
            Assert.NotNull(g.SDFGrid);

            g.ComputeMode = MeshWindingNumberGrid.ComputeModes.FullGrid;
            g.Compute();
            Assert.Null(g.SDFGrid);

            g.ComputeMode = MeshWindingNumberGrid.ComputeModes.NarrowBand;
            g.WantMeshSDFGrid = true;
            g.Compute();
            Assert.NotNull(g.SDFGrid);

            g.WantMeshSDFGrid = false;
            g.Compute();
            Assert.Null(g.SDFGrid);
        }

        [Fact]
        public void Compute_NegativeBufferCells_ThrowsArgumentException()
        {
            DMesh3 mesh = MakeBox(0.0, 0.0, 0.0, 10.0, 10.0, 10.0);
            DMeshAABBTree3 spatial = new DMeshAABBTree3(mesh, true);

            MeshWindingNumberGrid g = new MeshWindingNumberGrid(mesh, spatial, 1.0)
            {
                ComputeMode = MeshWindingNumberGrid.ComputeModes.NarrowBand,
                BufferCells = -1
            };

            Assert.Throws<ArgumentException>(() => g.Compute());
        }

        [Fact]
        public void Compute_LargeBufferCellsIntOverflow_ThrowsArgumentException()
        {
            double cellSize = 1.0 / (1 << 28);
            double hi = 16.0 + 4.0 * cellSize;
            DMesh3 mesh = MakeBox(0.0, 0.0, 0.0, hi, hi, hi);
            DMeshAABBTree3 spatial = new DMeshAABBTree3(mesh, true);

            MeshWindingNumberGrid g = new MeshWindingNumberGrid(mesh, spatial, cellSize)
            {
                ComputeMode = MeshWindingNumberGrid.ComputeModes.NarrowBand,
                BufferCells = 1 << 30
            };

            Assert.Throws<ArgumentException>(() => g.Compute());
        }
}
}
