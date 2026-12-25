using System;
using g3;
using Xunit;

namespace g3.Tests.BugHuntG5.Confirmed
{
    public class W3_G7_R1_ConfirmedTests
    {
        [Fact]
        public void S1_IntrLine3Box3_CoplanarAxesBox_TestAgreesWithFind()
        {
            Box3d box = new Box3d(Vector3d.Zero, Vector3d.AxisX, Vector3d.AxisY, Vector3d.AxisX, Vector3d.One);
            Line3d line = new Line3d(Vector3d.Zero, Vector3d.AxisZ);
            IntrLine3Box3 intr = new IntrLine3Box3(line, box);
            Assert.Equal(intr.Find(), intr.Test());
        }

        [Fact]
        public void S1_IntrRay3Box3_CoplanarAxesBox_TestAndIntersectsAgreeWithFind()
        {
            Box3d box = new Box3d(Vector3d.Zero, Vector3d.AxisX, Vector3d.AxisY, Vector3d.AxisX, Vector3d.One);
            Ray3d ray = new Ray3d(Vector3d.Zero, Vector3d.AxisZ);
            IntrRay3Box3 intr = new IntrRay3Box3(ray, box);
            bool findHit = intr.Find();
            Assert.Equal(findHit, intr.Test());
            Assert.Equal(findHit, IntrRay3Box3.Intersects(ref ray, ref box));
        }

        [Fact]
        public void S2_IntrLine3AxisAlignedBox3_CornerPointHit_SetsPoint1EqualToPoint0()
        {
            AxisAlignedBox3d box = new AxisAlignedBox3d(new Vector3d(0, 0, 0), new Vector3d(1, 1, 1));
            Line3d line = new Line3d(new Vector3d(2, 0, 1), new Vector3d(-1, 1, 0).Normalized);
            IntrLine3AxisAlignedBox3 intr = new IntrLine3AxisAlignedBox3(line, box);
            Assert.True(intr.Find());
            Assert.Equal(IntersectionType.Point, intr.Type);
            Assert.Equal(1, intr.Quantity);
            Assert.Equal(new Vector3d(1, 1, 1), intr.Point0);
            Assert.Equal(intr.Point0, intr.Point1);
        }

        [Fact]
        public void S2_IntrLine3Box3_CornerPointHit_SetsPoint1EqualToPoint0()
        {
            Box3d box = new Box3d(new Vector3d(0.5, 0.5, 0.5), new Vector3d(0.5, 0.5, 0.5));
            Line3d line = new Line3d(new Vector3d(2, 0, 1), new Vector3d(-1, 1, 0).Normalized);
            IntrLine3Box3 intr = new IntrLine3Box3(line, box);
            Assert.True(intr.Find());
            Assert.Equal(IntersectionType.Point, intr.Type);
            Assert.Equal(1, intr.Quantity);
            Assert.Equal(new Vector3d(1, 1, 1), intr.Point0);
            Assert.Equal(intr.Point0, intr.Point1);
        }

        [Fact]
        public void S2_IntrRay3Box3_OriginOnExitFacePointingOutward_SetsPoint1EqualToPoint0()
        {
            Box3d box = new Box3d(new Vector3d(0.5, 0.5, 0.5), new Vector3d(0.5, 0.5, 0.5));
            Ray3d ray = new Ray3d(new Vector3d(1, 0.5, 0.5), Vector3d.AxisX);
            IntrRay3Box3 intr = new IntrRay3Box3(ray, box);
            Assert.True(intr.Find());
            Assert.Equal(IntersectionType.Point, intr.Type);
            Assert.Equal(1, intr.Quantity);
            Assert.Equal(0.0, intr.RayParam0);
            Assert.Equal(0.0, intr.RayParam1);
            Assert.Equal(new Vector3d(1, 0.5, 0.5), intr.Point0);
            Assert.Equal(intr.Point0, intr.Point1);
        }

        [Fact]
        public void S2_Reuse_SegmentThenPoint_UpdatesPoint1_AllThreeClasses()
        {
            AxisAlignedBox3d aabb = new AxisAlignedBox3d(new Vector3d(0, 0, 0), new Vector3d(1, 1, 1));
            Box3d obox = new Box3d(new Vector3d(0.5, 0.5, 0.5), new Vector3d(0.5, 0.5, 0.5));
            Line3d segLine = new Line3d(new Vector3d(-1, 0.5, 0.5), Vector3d.AxisX);
            Line3d ptLine = new Line3d(new Vector3d(2, 0, 1), new Vector3d(-1, 1, 0).Normalized);

            IntrLine3AxisAlignedBox3 intrAabb = new IntrLine3AxisAlignedBox3(segLine, aabb);
            Assert.True(intrAabb.Find());
            Assert.Equal(IntersectionType.Segment, intrAabb.Type);
            intrAabb.Line = ptLine;
            Assert.True(intrAabb.Find());
            Assert.Equal(IntersectionType.Point, intrAabb.Type);
            Assert.Equal(new Vector3d(1, 1, 1), intrAabb.Point0);
            Assert.Equal(intrAabb.Point0, intrAabb.Point1);

            IntrLine3Box3 intrLineBox = new IntrLine3Box3(segLine, obox);
            Assert.True(intrLineBox.Find());
            Assert.Equal(IntersectionType.Segment, intrLineBox.Type);
            intrLineBox.Line = ptLine;
            Assert.True(intrLineBox.Find());
            Assert.Equal(IntersectionType.Point, intrLineBox.Type);
            Assert.Equal(new Vector3d(1, 1, 1), intrLineBox.Point0);
            Assert.Equal(intrLineBox.Point0, intrLineBox.Point1);

            IntrRay3Box3 intrRayBox = new IntrRay3Box3(new Ray3d(new Vector3d(-1, 0.5, 0.5), Vector3d.AxisX), obox);
            Assert.True(intrRayBox.Find());
            Assert.Equal(IntersectionType.Segment, intrRayBox.Type);
            intrRayBox.Ray = new Ray3d(new Vector3d(0, 0.5, 0.5), -Vector3d.AxisX);
            Assert.True(intrRayBox.Find());
            Assert.Equal(IntersectionType.Point, intrRayBox.Type);
            Assert.Equal(new Vector3d(0, 0.5, 0.5), intrRayBox.Point0);
            Assert.Equal(intrRayBox.Point0, intrRayBox.Point1);
        }

        [Fact]
        public void S3_IntrLine3AxisAlignedBox3_EmptyBox_TestReturnsFalseAndAgreesWithFind()
        {
            Line3d line = new Line3d(Vector3d.Zero, new Vector3d(1, 1, 1).Normalized);
            IntrLine3AxisAlignedBox3 intr = new IntrLine3AxisAlignedBox3(line, AxisAlignedBox3d.Empty);
            Assert.False(intr.Find());
            Assert.False(intr.Test());
        }

        [Fact]
        public void S3_IntrLine3AxisAlignedBox3_EmptyBox_BoundedDoClippingReturnsFalse()
        {
            AxisAlignedBox3d empty = AxisAlignedBox3d.Empty;
            Vector3d o = Vector3d.Zero;
            Vector3d d = new Vector3d(1, 1, 1).Normalized;
            double t0 = 0.0;
            double t1 = 1.0;
            int quantity = 0;
            Vector3d p0 = Vector3d.Zero;
            Vector3d p1 = Vector3d.Zero;
            IntersectionType intrType = IntersectionType.Empty;

            bool hit = IntrLine3AxisAlignedBox3.DoClipping(
                ref t0, ref t1, ref o, ref d, ref empty, true, ref quantity, ref p0, ref p1, ref intrType);
            Assert.False(hit);
            Assert.Equal(0, quantity);
            Assert.Equal(IntersectionType.Empty, intrType);
        }

        [Fact]
        public void S3_IntrLine3AxisAlignedBox3_PartiallyEmptyBox_FindAndTestReturnFalse()
        {
            AxisAlignedBox3d partialEmpty = new AxisAlignedBox3d(double.MaxValue, 0.0, 0.0, double.MinValue, 1.0, 1.0);
            Line3d line = new Line3d(new Vector3d(0, 0.5, 0.5), new Vector3d(1, 1, 1).Normalized);
            IntrLine3AxisAlignedBox3 intr = new IntrLine3AxisAlignedBox3(line, partialEmpty);
            Assert.False(intr.Find());
            Assert.False(intr.Test());
        }

        [Fact]
        public void S4a_IntrLine3AxisAlignedBox3_NonFiniteBox_FindSetsInvalidQuery()
        {
            Line3d line = new Line3d(new Vector3d(-1, 0.5, 0.5), Vector3d.AxisX);

            AxisAlignedBox3d nanBox = new AxisAlignedBox3d(double.NaN, 0, 0, 1, 1, 1);
            IntrLine3AxisAlignedBox3 intrNan = new IntrLine3AxisAlignedBox3(line, nanBox);
            Assert.False(intrNan.Find());
            Assert.Equal(IntersectionResult.InvalidQuery, intrNan.Result);

            AxisAlignedBox3d infBox = new AxisAlignedBox3d(0, 0, 0, 1, 1, double.PositiveInfinity);
            IntrLine3AxisAlignedBox3 intrInf = new IntrLine3AxisAlignedBox3(line, infBox);
            Assert.False(intrInf.Find());
            Assert.Equal(IntersectionResult.InvalidQuery, intrInf.Result);
        }

        [Fact]
        public void S4a_IntrLine3Box3_NonFiniteBox_FindSetsInvalidQuery()
        {
            Line3d line = new Line3d(new Vector3d(-1, 0.5, 0.5), Vector3d.AxisX);

            Box3d nanCenter = new Box3d(new Vector3d(double.NaN, 0, 0), Vector3d.One);
            IntrLine3Box3 intr1 = new IntrLine3Box3(line, nanCenter);
            Assert.False(intr1.Find());
            Assert.Equal(IntersectionResult.InvalidQuery, intr1.Result);

            Box3d infExtent = new Box3d(Vector3d.Zero, new Vector3d(1, double.PositiveInfinity, 1));
            IntrLine3Box3 intr2 = new IntrLine3Box3(line, infExtent);
            Assert.False(intr2.Find());
            Assert.Equal(IntersectionResult.InvalidQuery, intr2.Result);

            Box3d nanAxis = new Box3d(Vector3d.Zero, new Vector3d(double.NaN, 0, 0), Vector3d.AxisY, Vector3d.AxisZ, Vector3d.One);
            IntrLine3Box3 intr3 = new IntrLine3Box3(line, nanAxis);
            Assert.False(intr3.Find());
            Assert.Equal(IntersectionResult.InvalidQuery, intr3.Result);
        }

        [Fact]
        public void S4a_IntrRay3Box3_NonFiniteBox_FindSetsInvalidQuery()
        {
            Ray3d ray = new Ray3d(new Vector3d(-1, 0.5, 0.5), Vector3d.AxisX);

            Box3d nanCenter = new Box3d(new Vector3d(double.NaN, 0, 0), Vector3d.One);
            IntrRay3Box3 intr1 = new IntrRay3Box3(ray, nanCenter);
            Assert.False(intr1.Find());
            Assert.Equal(IntersectionResult.InvalidQuery, intr1.Result);

            Box3d infExtent = new Box3d(Vector3d.Zero, new Vector3d(1, 1, double.PositiveInfinity));
            IntrRay3Box3 intr2 = new IntrRay3Box3(ray, infExtent);
            Assert.False(intr2.Find());
            Assert.Equal(IntersectionResult.InvalidQuery, intr2.Result);

            Box3d nanAxis = new Box3d(Vector3d.Zero, Vector3d.AxisX, Vector3d.AxisY, new Vector3d(0, 0, double.NaN), Vector3d.One);
            IntrRay3Box3 intr3 = new IntrRay3Box3(ray, nanAxis);
            Assert.False(intr3.Find());
            Assert.Equal(IntersectionResult.InvalidQuery, intr3.Result);
        }

        [Fact]
        public void S4b_IntrLine3AxisAlignedBox3_DoClipping_NonFiniteBounds_ReturnsFalse()
        {
            AxisAlignedBox3d box = new AxisAlignedBox3d(new Vector3d(0, 0, 0), new Vector3d(1, 1, 1));
            Vector3d o = new Vector3d(-1, 0.5, 0.5);
            Vector3d d = Vector3d.AxisX;
            double[,] cases = new double[,]
            {
                { double.NaN, 10.0 },
                { 0.0, double.NaN },
                { double.NaN, double.NaN },
                { double.NegativeInfinity, 10.0 },
                { 0.0, double.PositiveInfinity }
            };

            for (int i = 0; i < cases.GetLength(0); i++)
            {
                double t0 = cases[i, 0];
                double t1 = cases[i, 1];
                int quantity = -1;
                Vector3d p0 = Vector3d.Zero;
                Vector3d p1 = Vector3d.Zero;
                IntersectionType intrType = IntersectionType.Segment;
                bool hit = IntrLine3AxisAlignedBox3.DoClipping(
                    ref t0, ref t1, ref o, ref d, ref box, true, ref quantity, ref p0, ref p1, ref intrType);
                Assert.False(hit);
                Assert.Equal(0, quantity);
                Assert.Equal(IntersectionType.Empty, intrType);
            }
        }

        [Fact]
        public void S4b_IntrLine3Box3_DoClipping_NonFiniteBounds_ReturnsFalse()
        {
            Box3d box = new Box3d(new Vector3d(0.5, 0.5, 0.5), new Vector3d(0.5, 0.5, 0.5));
            Vector3d o = new Vector3d(-1, 0.5, 0.5);
            Vector3d d = Vector3d.AxisX;
            double[,] cases = new double[,]
            {
                { double.NaN, 10.0 },
                { 0.0, double.NaN },
                { double.NaN, double.NaN },
                { double.NegativeInfinity, 10.0 },
                { 0.0, double.PositiveInfinity }
            };

            for (int i = 0; i < cases.GetLength(0); i++)
            {
                double t0 = cases[i, 0];
                double t1 = cases[i, 1];
                int quantity = -1;
                Vector3d p0 = Vector3d.Zero;
                Vector3d p1 = Vector3d.Zero;
                IntersectionType intrType = IntersectionType.Segment;
                bool hit = IntrLine3Box3.DoClipping(
                    ref t0, ref t1, o, d, box, true, ref quantity, ref p0, ref p1, ref intrType);
                Assert.False(hit);
                Assert.Equal(0, quantity);
                Assert.Equal(IntersectionType.Empty, intrType);
            }
        }

        [Fact]
        public void S6_Reuse_HitThenInvalidQuery_ResetsQuantityAndOutputs_AllThreeClasses()
        {
            AxisAlignedBox3d aabb = new AxisAlignedBox3d(new Vector3d(1, 1, 1), new Vector3d(2, 2, 2));
            Box3d obox = new Box3d(new Vector3d(1.5, 1.5, 1.5), new Vector3d(0.5, 0.5, 0.5));

            IntrLine3AxisAlignedBox3 intrAabb = new IntrLine3AxisAlignedBox3(
                new Line3d(new Vector3d(0, 1.5, 1.5), Vector3d.AxisX), aabb);
            Assert.True(intrAabb.Find());
            Assert.Equal(2, intrAabb.Quantity);
            intrAabb.Line = new Line3d(new Vector3d(0, 1.5, 1.5), new Vector3d(2, 0, 0));
            Assert.False(intrAabb.Find());
            Assert.Equal(IntersectionResult.InvalidQuery, intrAabb.Result);
            Assert.Equal(IntersectionType.Empty, intrAabb.Type);
            Assert.Equal(0, intrAabb.Quantity);
            Assert.Equal(Vector3d.Zero, intrAabb.Point0);
            Assert.Equal(Vector3d.Zero, intrAabb.Point1);

            IntrLine3Box3 intrLineBox = new IntrLine3Box3(
                new Line3d(new Vector3d(0, 1.5, 1.5), Vector3d.AxisX), obox);
            Assert.True(intrLineBox.Find());
            Assert.Equal(2, intrLineBox.Quantity);
            intrLineBox.Line = new Line3d(new Vector3d(double.NaN, 1.5, 1.5), Vector3d.AxisX);
            Assert.False(intrLineBox.Find());
            Assert.Equal(IntersectionResult.InvalidQuery, intrLineBox.Result);
            Assert.Equal(IntersectionType.Empty, intrLineBox.Type);
            Assert.Equal(0, intrLineBox.Quantity);
            Assert.Equal(Vector3d.Zero, intrLineBox.Point0);
            Assert.Equal(Vector3d.Zero, intrLineBox.Point1);

            IntrRay3Box3 intrRayBox = new IntrRay3Box3(
                new Ray3d(new Vector3d(0, 1.5, 1.5), Vector3d.AxisX), obox);
            Assert.True(intrRayBox.Find());
            Assert.Equal(2, intrRayBox.Quantity);
            intrRayBox.Ray = new Ray3d(new Vector3d(double.NaN, 1.5, 1.5), Vector3d.AxisX);
            Assert.False(intrRayBox.Find());
            Assert.Equal(IntersectionResult.InvalidQuery, intrRayBox.Result);
            Assert.Equal(IntersectionType.Empty, intrRayBox.Type);
            Assert.Equal(0, intrRayBox.Quantity);
            Assert.Equal(Vector3d.Zero, intrRayBox.Point0);
            Assert.Equal(Vector3d.Zero, intrRayBox.Point1);
        }

        [Fact]
        public void S7_Clip_NaNInputs_ReturnFalse_BothClasses()
        {
            double[,] cases = new double[,]
            {
                { 1.0, double.NaN, 0.0, 1.0 },
                { -1.0, double.NaN, 0.0, 1.0 },
                { double.NaN, 0.0, 0.0, 1.0 },
                { 1.0, 0.5, double.NaN, 1.0 },
                { 1.0, 0.5, 0.0, double.NaN }
            };

            for (int i = 0; i < cases.GetLength(0); i++)
            {
                double t0a = cases[i, 2];
                double t1a = cases[i, 3];
                Assert.False(IntrLine3AxisAlignedBox3.Clip(cases[i, 0], cases[i, 1], ref t0a, ref t1a));

                double t0b = cases[i, 2];
                double t1b = cases[i, 3];
                Assert.False(IntrLine3Box3.Clip(cases[i, 0], cases[i, 1], ref t0b, ref t1b));
            }
        }

        [Fact]
        public void S7_Clip_DoesNotReturnTrueWithInvertedInterval_BothClasses()
        {
            double[,] cases = new double[,]
            {
                { 1.0, 1.0 + 5e-9, 0.0, 1.0 },
                { 1e-9, 5e-9, 0.0, 1.0 },
                { 1.0, 5e-9, 0.0, 1e-9 },
                { -1.0, 5e-9, 0.0, 1.0 }
            };

            for (int i = 0; i < cases.GetLength(0); i++)
            {
                double t0a = cases[i, 2];
                double t1a = cases[i, 3];
                bool hitA = IntrLine3AxisAlignedBox3.Clip(cases[i, 0], cases[i, 1], ref t0a, ref t1a);
                Assert.True(!hitA || t0a <= t1a);

                double t0b = cases[i, 2];
                double t1b = cases[i, 3];
                bool hitB = IntrLine3Box3.Clip(cases[i, 0], cases[i, 1], ref t0b, ref t1b);
                Assert.True(!hitB || t0b <= t1b);
            }
        }
}
}
