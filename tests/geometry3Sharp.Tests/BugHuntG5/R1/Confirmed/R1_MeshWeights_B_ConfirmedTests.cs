using System;
using Xunit;
using g3;

namespace g3.Tests.BugHuntG5.R1.Confirmed
{
	public class R1_MeshWeights_B_ConfirmedTests
	{
		[Fact]
		public void VoronoiArea_AcuteThinTriangle_PreservesFullVoronoiArea()
		{
			double h = 2.5e-5;
			DMesh3 mesh = new DMesh3();
			int v0 = mesh.AppendVertex(new Vector3d(0.0, 0.0, 0.0));
			int v1 = mesh.AppendVertex(new Vector3d(1.0, -h, 0.0));
			int v2 = mesh.AppendVertex(new Vector3d(1.0, h, 0.0));
			mesh.AppendTriangle(v0, v1, v2);

			double expectedBase = (3.0 * h - h * h * h) / 8.0;
			double a0 = MeshWeights.VoronoiArea(mesh, v0);
			double a1 = MeshWeights.VoronoiArea(mesh, v1);
			double a2 = MeshWeights.VoronoiArea(mesh, v2);

			Assert.True(Math.Abs(a1 - expectedBase) < 1e-10);
			Assert.True(Math.Abs(a2 - expectedBase) < 1e-10);
			Assert.True(Math.Abs((a0 + a1 + a2) - h) < 1e-10);
		}

		[Fact]
		public void VectorTanHalfAngle_SmallAndNearPiOrdinaryAngles_AvoidsCancellation()
		{
			double t = 2e-6;
			Vector3d a = new Vector3d(1.0, 0.0, 0.0);
			Vector3d bNearZero = new Vector3d(1.0, t, 0.0).Normalized;
			Vector3d bNearPi = new Vector3d(-1.0, t, 0.0).Normalized;

			double root = Math.Sqrt(1.0 + t * t);
			double expectedNearZero = t / (root + 1.0);
			double expectedNearPi = (root + 1.0) / t;

			double gotNearZero = MeshWeights.VectorTanHalfAngle(a, bNearZero);
			double gotNearPi = MeshWeights.VectorTanHalfAngle(a, bNearPi);

			Assert.True(Math.Abs(gotNearZero - expectedNearZero) < 1e-13);
			Assert.True(Math.Abs(gotNearPi - expectedNearPi) < 1e-2);
		}

		[Fact]
		public void CotanCentroid_PlanarStarAboveZeroTolerance_DoesNotDropOrCancelWeight()
		{
			double[] ks = new double[] { 9999.0, 9999.999932 };
			for (int i = 0; i < ks.Length; ++i) {
				double k = ks[i];
				DMesh3 mesh = new DMesh3();
				int v0 = mesh.AppendVertex(new Vector3d(0.0, 0.0, 0.0));
				int v1 = mesh.AppendVertex(new Vector3d(1.0, 0.0, 0.0));
				int v2 = mesh.AppendVertex(new Vector3d(0.0, k, 0.0));
				int v3 = mesh.AppendVertex(new Vector3d(-2.0, 0.0, 0.0));
				int v4 = mesh.AppendVertex(new Vector3d(0.0, -1.0, 0.0));
				mesh.AppendTriangle(v0, v1, v2);
				mesh.AppendTriangle(v0, v2, v3);
				mesh.AppendTriangle(v0, v3, v4);
				mesh.AppendTriangle(v0, v4, v1);

				Vector3d centroid = MeshWeights.CotanCentroid(mesh, v0);
				Assert.True(centroid.Length < 1e-11);
			}
		}
	}
}
