using System;
using Xunit;

namespace g3.Tests.BugHuntG5.OpenContract
{
    public class W3_G6_R2_OpenContractTests
    {
        [Fact]
        public void Sphere_And_SphereSigned_NonUnitDirection_HitMissAndParameter()
        {
            Vector3f missOf = new Vector3f(-5.0f, 3.0f, 0.0f);
            Vector3f fastDf = new Vector3f(2.0f, 0.0f, 0.0f);
            Vector3f cf = Vector3f.Zero;
            float tf;
            Assert.False(RayIntersection.Sphere(missOf, fastDf, cf, 1.0f, out tf));
            Assert.False(RayIntersection.SphereSigned(ref missOf, ref fastDf, ref cf, 1.0f, out tf));

            Vector3d missOd = new Vector3d(-5.0, 3.0, 0.0);
            Vector3d fastDd = new Vector3d(2.0, 0.0, 0.0);
            Vector3d cd = Vector3d.Zero;
            double td;
            Assert.False(RayIntersection.SphereSigned(ref missOd, ref fastDd, ref cd, 1.0, out td));

            Vector3f hitOf = new Vector3f(-5.0f, 0.0f, 0.0f);
            Vector3f slowDf = new Vector3f(0.5f, 0.0f, 0.0f);
            Assert.True(RayIntersection.Sphere(hitOf, slowDf, cf, 1.0f, out tf));
            Assert.InRange(tf, 7.999f, 8.001f);
            Assert.True(RayIntersection.SphereSigned(ref hitOf, ref slowDf, ref cf, 1.0f, out tf));
            Assert.InRange(tf, 7.999f, 8.001f);

            Vector3d hitOd = new Vector3d(-5.0, 0.0, 0.0);
            Vector3d slowDd = new Vector3d(0.5, 0.0, 0.0);
            Assert.True(RayIntersection.SphereSigned(ref hitOd, ref slowDd, ref cd, 1.0, out td));
            Assert.InRange(td, 7.999999, 8.000001);

            Assert.True(RayIntersection.Sphere(hitOf, fastDf, cf, 1.0f, out tf));
            Assert.InRange(tf, 1.999f, 2.001f);
            Assert.True(RayIntersection.SphereSigned(ref hitOd, ref fastDd, ref cd, 1.0, out td));
            Assert.InRange(td, 1.999999, 2.000001);
        }
}
}
