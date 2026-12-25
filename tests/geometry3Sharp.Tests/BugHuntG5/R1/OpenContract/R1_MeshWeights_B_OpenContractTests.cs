using System;
using Xunit;
using g3;

namespace g3.Tests.BugHuntG5.R1.OpenContract
{
	public class R1_MeshWeights_B_OpenContractTests
	{
		[Fact]
		public void MeanValueCentroid_GradedPlanarStar_PreservesLinearReproduction()
		{
			double s = Math.Sqrt(3.0) * 0.5;
			double[] radii = new double[] { 1e-6, 1e-3, 1.0, 1e3, 1.0, 1e-3 };
			double[] ux = new double[] { 1.0, 0.5, -0.5, -1.0, -0.5, 0.5 };
			double[] uy = new double[] { 0.0, s, s, 0.0, -s, -s };

			DMesh3 mesh = new DMesh3();
			int center = mesh.AppendVertex(new Vector3d(0.0, 0.0, 0.0));
			int[] ring = new int[6];
			for (int i = 0; i < 6; ++i) {
				ring[i] = mesh.AppendVertex(new Vector3d(radii[i] * ux[i], radii[i] * uy[i], 0.0));
			}
			for (int i = 0; i < 6; ++i) {
				mesh.AppendTriangle(center, ring[i], ring[(i + 1) % 6]);
			}

			Vector3d centroid = MeshWeights.MeanValueCentroid(mesh, center);
			Assert.True(centroid.Length < 1e-9);
		}

	}
}
