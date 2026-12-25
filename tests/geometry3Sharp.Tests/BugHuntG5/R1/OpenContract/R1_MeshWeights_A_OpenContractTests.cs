using System;
using Xunit;

namespace g3.Tests.BugHuntG5.R1.OpenContract
{
    public class R1_MeshWeights_A_OpenContractTests
    {
        [Fact]
        public void MeanValueCentroid_GradedPlanarOneRing_ReproducesCenterVertex()
        {
            DMesh3 mesh = new DMesh3();
            int center = mesh.AppendVertex(new Vector3d(0.0, 0.0, 0.0));
            Vector3d[] ringPts = new Vector3d[]
            {
                new Vector3d(1e5, 0.0, 0.0),
                new Vector3d(1e2, 1e2, 0.0),
                new Vector3d(0.0, 1.0, 0.0),
                new Vector3d(-1e-2, 1e-2, 0.0),
                new Vector3d(-1e-4, 0.0, 0.0),
                new Vector3d(-1e-2, -1e-2, 0.0),
                new Vector3d(0.0, -1.0, 0.0),
                new Vector3d(1e2, -1e2, 0.0)
            };
            int[] ringIds = new int[ringPts.Length];
            for (int i = 0; i < ringPts.Length; ++i)
            {
                ringIds[i] = mesh.AppendVertex(ringPts[i]);
            }
            for (int i = 0; i < ringIds.Length; ++i)
            {
                mesh.AppendTriangle(center, ringIds[i], ringIds[(i + 1) % ringIds.Length]);
            }

            Vector3d actual = MeshWeights.MeanValueCentroid(mesh, center);

            Assert.True(actual.Length < 1e-10);
        }
    }
}
