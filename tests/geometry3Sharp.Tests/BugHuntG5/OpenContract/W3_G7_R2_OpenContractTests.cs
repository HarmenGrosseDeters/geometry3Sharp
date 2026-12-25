using System;
using g3;
using Xunit;

namespace g3.Tests.BugHuntG5.OpenContract
{
    public class W3_G7_R2_OpenContractTests
    {
        [Fact]
        public void AllThree_UnnormalizedDirection_TestAndFindAgree()
        {
            Vector3d unnorm = new Vector3d(2.0, 0.0, 0.0);
            AxisAlignedBox3d aabb = new AxisAlignedBox3d(-1.0, -1.0, -1.0, 1.0, 1.0, 1.0);
            Box3d obb = new Box3d(Vector3d.Zero, Vector3d.One);

            IntrLine3AxisAlignedBox3 intrA = new IntrLine3AxisAlignedBox3(new Line3d(Vector3d.Zero, unnorm), aabb);
            Assert.Equal(intrA.Test(), intrA.Find());

            IntrLine3Box3 intrB = new IntrLine3Box3(new Line3d(Vector3d.Zero, unnorm), obb);
            Assert.Equal(intrB.Test(), intrB.Find());

            IntrRay3Box3 intrR = new IntrRay3Box3(new Ray3d(Vector3d.Zero, unnorm, true), obb);
            Assert.Equal(intrR.Test(), intrR.Find());
        }
}
}
