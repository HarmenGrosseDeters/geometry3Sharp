using System;
using g3;
using Xunit;

namespace g3.Tests.BugHuntG5.OpenContract
{
    public class W3_G7_R1_OpenContractTests
    {
        [Fact]
        public void S5_IntrLine3AxisAlignedBox3_NonUnitDirection_TestAgreesWithFind()
        {
            AxisAlignedBox3d box = new AxisAlignedBox3d(new Vector3d(0, 0, 0), new Vector3d(1, 1, 1));

            Line3d scaledLine = new Line3d(new Vector3d(-1, 0.5, 0.5), new Vector3d(2, 0, 0));
            IntrLine3AxisAlignedBox3 intr1 = new IntrLine3AxisAlignedBox3(scaledLine, box);
            Assert.Equal(intr1.Find(), intr1.Test());

            Line3d fromFloat = new Line3f(new Vector3f(-1f, -1f, -1f), new Vector3f(1f, 1f, 1f).Normalized);
            IntrLine3AxisAlignedBox3 intr2 = new IntrLine3AxisAlignedBox3(fromFloat, box);
            Assert.Equal(intr2.Find(), intr2.Test());
        }

        [Fact]
        public void S5_IntrLine3Box3_NonUnitDirection_TestAgreesWithFind()
        {
            Box3d box = new Box3d(new Vector3d(0.5, 0.5, 0.5), new Vector3d(0.5, 0.5, 0.5));

            Line3d scaledLine = new Line3d(new Vector3d(-1, 0.5, 0.5), new Vector3d(2, 0, 0));
            IntrLine3Box3 intr1 = new IntrLine3Box3(scaledLine, box);
            Assert.Equal(intr1.Find(), intr1.Test());

            Line3d fromFloat = new Line3f(new Vector3f(-1f, -1f, -1f), new Vector3f(1f, 1f, 1f).Normalized);
            IntrLine3Box3 intr2 = new IntrLine3Box3(fromFloat, box);
            Assert.Equal(intr2.Find(), intr2.Test());
        }
}
}
