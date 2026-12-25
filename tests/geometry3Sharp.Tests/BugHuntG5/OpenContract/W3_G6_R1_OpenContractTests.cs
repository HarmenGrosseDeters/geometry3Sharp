using System;
using Xunit;
using g3;

namespace g3.Tests.BugHuntG5.OpenContract
{
    public class W3_G6_R1_OpenContractTests
    {
        [Fact]
        public void RayIntersection_Sphere_NonUnitDirection_ShouldMatchScaledRayGeometry()
        {
            Vector3f originF = Vector3f.Zero;
            Vector3f dirF = new Vector3f(2.0f, 0.0f, 0.0f);
            Vector3f centerHitF = new Vector3f(5.0f, 0.0f, 0.0f);
            float tf;

            Assert.True(RayIntersection.Sphere(originF, dirF, centerHitF, 1.0f, out tf));
            Assert.InRange(tf, 2.0f - 1e-4f, 2.0f + 1e-4f);
            Assert.True(RayIntersection.SphereSigned(ref originF, ref dirF, ref centerHitF, 1.0f, out tf));
            Assert.InRange(tf, 2.0f - 1e-4f, 2.0f + 1e-4f);

            Vector3f centerMissF = new Vector3f(5.0f, 3.0f, 0.0f);
            Assert.False(RayIntersection.Sphere(originF, dirF, centerMissF, 1.0f, out tf));
            Assert.False(RayIntersection.SphereSigned(ref originF, ref dirF, ref centerMissF, 1.0f, out tf));

            Vector3d originD = Vector3d.Zero;
            Vector3d dirD = new Vector3d(2.0, 0.0, 0.0);
            Vector3d centerHitD = new Vector3d(5.0, 0.0, 0.0);
            double td;
            Assert.True(RayIntersection.SphereSigned(ref originD, ref dirD, ref centerHitD, 1.0, out td));
            Assert.InRange(td, 2.0 - 1e-9, 2.0 + 1e-9);

            Vector3d centerMissD = new Vector3d(5.0, 3.0, 0.0);
            Assert.False(RayIntersection.SphereSigned(ref originD, ref dirD, ref centerMissD, 1.0, out td));
        }
}
}
