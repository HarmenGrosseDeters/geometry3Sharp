using System;
using Xunit;

namespace g3.Tests.BugHuntG5.R1.Confirmed
{
    public class R1_MeshWeights_A_ConfirmedTests
    {
        [Fact]
        public void VoronoiArea_AcuteThinTriangle_DoesNotDropSmallAngleCotangentTerm()
        {
            DMesh3 mesh = new DMesh3();
            int v0 = mesh.AppendVertex(new Vector3d(0.0, 0.0, 0.0));
            int v1 = mesh.AppendVertex(new Vector3d(5e-5, 0.0, 0.0));
            int v2 = mesh.AppendVertex(new Vector3d(2.5e-5, 1.0, 0.0));
            mesh.AppendTriangle(v0, v1, v2);

            double a0 = MeshWeights.VoronoiArea(mesh, v0);
            double a1 = MeshWeights.VoronoiArea(mesh, v1);
            double a2 = MeshWeights.VoronoiArea(mesh, v2);

            double expectedA0 = 9.374999998046875e-6;
            Assert.True(Math.Abs(a0 - expectedA0) < 1e-10);
            Assert.True(Math.Abs((a0 + a1 + a2) - 2.5e-5) < 1e-10);
        }

        [Fact]
        public void CotanCentroid_SmallNonDegenerateAngle_AvoidsOneMinusCosSquaredCancellation()
        {
            DMesh3 mesh = new DMesh3();
            int v0 = mesh.AppendVertex(new Vector3d(0.0, 0.0, 0.0));
            int v1 = mesh.AppendVertex(new Vector3d(0.5, 0.50011, 0.0));
            int v2 = mesh.AppendVertex(new Vector3d(1.0, 1.0, 0.0));
            mesh.AppendTriangle(v0, v1, v2);

            Vector3d actual = MeshWeights.CotanCentroid(mesh, v0);
            Vector3d expected = new Vector3d(-1.099999973374688e-4, 1.100242026620545e-4, 0.0);

            Assert.True((actual - expected).Length < 1e-11);
        }

        [Fact]
        public void VectorTanHalfAngle_OrdinarySmallAndNearPiAngles_AvoidsCancellation()
        {
            double t = 2e-6;
            Vector3d a = new Vector3d(3.0, 4.0, 0.0).Normalized;
            Vector3d bSmall = new Vector3d(3.0 - 4.0 * t, 4.0 + 3.0 * t, 0.0).Normalized;
            Vector3d bPi = new Vector3d(-3.0 + 4.0 * t, -4.0 - 3.0 * t, 0.0).Normalized;

            double gotSmall = MeshWeights.VectorTanHalfAngle(a, bSmall);
            double gotPi = MeshWeights.VectorTanHalfAngle(a, bPi);

            double exactSmall = 1.0000000000297556e-6;
            double exactPi = 9.9999999997024436e5;

            Assert.True(Math.Abs(gotSmall - exactSmall) < 1e-12 * exactSmall);
            Assert.True(Math.Abs(gotPi - exactPi) < 1e-12 * exactPi);
        }

    }
}
