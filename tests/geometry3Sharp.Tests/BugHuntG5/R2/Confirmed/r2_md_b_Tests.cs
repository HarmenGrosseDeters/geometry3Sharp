using System;
using g3;
using gs;
using Xunit;

namespace g3.Tests.BugHuntG5.R2
{
    public class R2_MeshDeviation_B_Tests
    {
        [Fact]
        public void SignedDistance_PointsOnTiltedTriangle_NotCorruptedByDistanceSqrCancellation()
        {
            double s = 1e6;
            Vector3d v0 = new Vector3d(0.0, 0.0, 0.0);
            Vector3d v1 = new Vector3d(1.0 * s, 0.3 * s, 0.7 * s);
            Vector3d v2 = new Vector3d(0.2 * s, 1.0 * s, 0.4 * s);
            Vector3d v3 = new Vector3d(0.0, 0.0, -1.0 * s);

            DMesh3 tet = new DMesh3();
            tet.AppendVertex(v0);
            tet.AppendVertex(v1);
            tet.AppendVertex(v2);
            tet.AppendVertex(v3);
            tet.AppendTriangle(0, 1, 2);
            tet.AppendTriangle(0, 2, 3);
            tet.AppendTriangle(0, 3, 1);
            tet.AppendTriangle(1, 3, 2);

            MeshDeviation md = new MeshDeviation(tet, tet) { Sign = MeshDeviation.Signs.Unsigned };
            for (int i = 1; i <= 13; ++i)
            {
                double u = 0.1 + 0.037 * i;
                double v = 0.1 + 0.023 * i;
                Vector3d q = v0 + u * (v1 - v0) + v * (v2 - v0);
                Vector3d closest;
                int tid;
                double d = md.SignedDistance(q, out closest, out tid);
                Assert.True(Math.Abs(d) < 1e-6);
            }
        }

        [Fact]
        public void SignedDistance_ToggleOrientInvertedParts_RecomputesPseudoNormals()
        {
            DMesh3 cube = new DMesh3();
            cube.AppendVertex(new Vector3d(0.0, 0.0, 0.0));
            cube.AppendVertex(new Vector3d(1.0, 0.0, 0.0));
            cube.AppendVertex(new Vector3d(1.0, 1.0, 0.0));
            cube.AppendVertex(new Vector3d(0.0, 1.0, 0.0));
            cube.AppendVertex(new Vector3d(0.0, 0.0, 1.0));
            cube.AppendVertex(new Vector3d(1.0, 0.0, 1.0));
            cube.AppendVertex(new Vector3d(1.0, 1.0, 1.0));
            cube.AppendVertex(new Vector3d(0.0, 1.0, 1.0));

            cube.AppendTriangle(0, 2, 3);
            cube.AppendTriangle(0, 1, 2);
            cube.AppendTriangle(4, 6, 5);
            cube.AppendTriangle(4, 7, 6);
            cube.AppendTriangle(0, 5, 1);
            cube.AppendTriangle(0, 4, 5);
            cube.AppendTriangle(2, 7, 3);
            cube.AppendTriangle(2, 6, 7);
            cube.AppendTriangle(0, 7, 4);
            cube.AppendTriangle(0, 3, 7);
            cube.AppendTriangle(1, 6, 2);
            cube.AppendTriangle(1, 5, 6);

            MeshDeviation md = new MeshDeviation(cube, cube)
            {
                Sign = MeshDeviation.Signs.PseudoNormal,
                OrientInvertedParts = true
            };

            Vector3d p = new Vector3d(0.5, 0.5, 2.0);
            Vector3d closest;
            int tid;
            double dFlipped = md.SignedDistance(p, out closest, out tid);
            Assert.Equal(1.0, dFlipped, 12);

            md.OrientInvertedParts = false;
            double dStored = md.SignedDistance(p, out closest, out tid);
            Assert.Equal(-1.0, dStored, 12);
        }

        [Fact]
        public void PseudoNormal_StrictlyInteriorFacePointNearOverhangVertex_HasCorrectSign()
        {
            double s = 1e6;
            Vector3d v0 = new Vector3d(0.0, 0.0, 0.0);
            Vector3d v1 = new Vector3d(1.0 * s, 0.0, 0.0);
            Vector3d v2 = new Vector3d(0.0, 1.0 * s, 0.0);
            Vector3d v3 = new Vector3d(-1.0 * s, 0.0, 0.0);
            Vector3d v4 = new Vector3d(0.0, -1.0 * s, 0.0);
            Vector3d v5 = new Vector3d(0.5 * s, 0.5 * s, -0.2 * s);
            Vector3d v6 = new Vector3d(-2.0 * s, 2.0 * s, -0.2 * s);

            DMesh3 mesh = new DMesh3();
            mesh.AppendVertex(v0);
            mesh.AppendVertex(v1);
            mesh.AppendVertex(v2);
            mesh.AppendVertex(v3);
            mesh.AppendVertex(v4);
            mesh.AppendVertex(v5);
            mesh.AppendVertex(v6);

            mesh.AppendTriangle(0, 1, 2);
            mesh.AppendTriangle(0, 2, 3);
            mesh.AppendTriangle(0, 3, 4);
            mesh.AppendTriangle(0, 4, 5);
            mesh.AppendTriangle(0, 5, 1);
            mesh.AppendTriangle(6, 2, 1);
            mesh.AppendTriangle(6, 3, 2);
            mesh.AppendTriangle(6, 4, 3);
            mesh.AppendTriangle(6, 5, 4);
            mesh.AppendTriangle(6, 1, 5);

            Vector3d n4 = (v5 - v0).Cross(v1 - v0).Normalized;
            Vector3d q = (1.0 - 1.6e-9) * v0 + 8e-10 * v5 + 8e-10 * v1;
            Vector3d pOut = q + 5e-5 * n4;
            Vector3d pIn = q - 5e-5 * n4;

            MeshDeviation md = new MeshDeviation(mesh, mesh) { Sign = MeshDeviation.Signs.PseudoNormal };
            Vector3d closest;
            int tid;
            double dOut = md.SignedDistance(pOut, out closest, out tid);
            double dIn = md.SignedDistance(pIn, out closest, out tid);

            Assert.True(dOut > 4e-5);
            Assert.True(dIn < -4e-5);
        }

        [Fact]
        public void DeviationStatistics_Histogram_LargeWeightInEarlierBinDoesNotEraseSmallBin()
        {
            double[] values = new double[] { 0.0, 1.0 };
            double[] weights = new double[] { 1e12, 1e-5 };

            DeviationStatistics stats = DeviationStatistics.Compute(values, weights);
            double[] hist = stats.Histogram(2, 0.0, 1.0);

            Assert.Equal(1e-5, hist[1], 12);
        }

        [Fact]
        public void PseudoNormal_IsolatedFarVertexInOpenReference_DoesNotFlipSign()
        {
            DMesh3 sheet = new DMesh3();
            sheet.AppendVertex(new Vector3d(0.0, 0.0, 0.0));
            sheet.AppendVertex(new Vector3d(1.0, 0.0, 0.0));
            sheet.AppendVertex(new Vector3d(1.0, 1.0, 0.0));
            sheet.AppendVertex(new Vector3d(0.0, 1.0, 0.0));
            sheet.AppendTriangle(0, 1, 2);
            sheet.AppendTriangle(0, 2, 3);
            sheet.AppendVertex(new Vector3d(1e7, 0.0, 0.0));

            MeshDeviation md = new MeshDeviation(sheet, sheet) { Sign = MeshDeviation.Signs.PseudoNormal };
            Vector3d closest;
            int tid;
            double d = md.SignedDistance(new Vector3d(0.5, 0.5, -0.5), out closest, out tid);

            Assert.Equal(-0.5, d, 12);
        }
    }
}
