using System;
using g3;
using Xunit;

namespace g3.Tests.BugHuntG5.Confirmed
{
    public class W3_G7_R2_ConfirmedTests
    {
        [Fact]
        public void Line3AABB_EmptyBox_DiagonalLine_TestAndFindAgreeFalse()
        {
            Line3d line = new Line3d(Vector3d.Zero, new Vector3d(1.0, 1.0, 1.0).Normalized);
            IntrLine3AxisAlignedBox3 intr = new IntrLine3AxisAlignedBox3(line, AxisAlignedBox3d.Empty);

            bool found = intr.Find();
            bool tested = intr.Test();

            Assert.False(found);
            Assert.Equal(IntersectionResult.NoIntersection, intr.Result);
            Assert.False(tested);
        }

        [Fact]
        public void Line3AABB_EmptyBox_DiagonalLine_NegativeComponents_TestFalse()
        {
            Line3d line = new Line3d(new Vector3d(5.0, -10.0, 20.0), new Vector3d(-1.0, 2.0, -3.0).Normalized);
            IntrLine3AxisAlignedBox3 intr = new IntrLine3AxisAlignedBox3(line, AxisAlignedBox3d.Empty);

            Assert.False(intr.Test());
        }

        [Fact]
        public void Line3AABB_EmptyBox_DoClipping_BoundedInterval_ReturnsFalse()
        {
            double t0 = 0.0;
            double t1 = 1.0;
            Vector3d origin = Vector3d.Zero;
            Vector3d direction = new Vector3d(1.0, 1.0, 1.0).Normalized;
            AxisAlignedBox3d box = AxisAlignedBox3d.Empty;
            int quantity = -1;
            Vector3d p0 = Vector3d.Zero;
            Vector3d p1 = Vector3d.Zero;
            IntersectionType intrType = IntersectionType.Unknown;

            bool hit = IntrLine3AxisAlignedBox3.DoClipping(
                ref t0, ref t1, ref origin, ref direction, ref box, true,
                ref quantity, ref p0, ref p1, ref intrType);

            Assert.False(hit);
            Assert.Equal(0, quantity);
            Assert.Equal(IntersectionType.Empty, intrType);
        }

        [Fact]
        public void Line3AABB_DoClipping_NaNBounds_ReturnsFalse()
        {
            Vector3d origin = Vector3d.Zero;
            Vector3d direction = Vector3d.AxisX;
            AxisAlignedBox3d box = new AxisAlignedBox3d(-1.0, -1.0, -1.0, 1.0, 1.0, 1.0);
            double[,] pairs = new double[,]
            {
                { double.NaN, 1.0 },
                { 0.0, double.NaN },
                { double.NaN, double.NaN }
            };

            for (int i = 0; i < pairs.GetLength(0); i++)
            {
                double t0 = pairs[i, 0];
                double t1 = pairs[i, 1];
                int quantity = -1;
                Vector3d p0 = Vector3d.Zero;
                Vector3d p1 = Vector3d.Zero;
                IntersectionType intrType = IntersectionType.Unknown;

                bool hit = IntrLine3AxisAlignedBox3.DoClipping(
                    ref t0, ref t1, ref origin, ref direction, ref box, true,
                    ref quantity, ref p0, ref p1, ref intrType);

                Assert.False(hit);
                Assert.Equal(0, quantity);
                Assert.Equal(IntersectionType.Empty, intrType);
            }
        }

        [Fact]
        public void Line3Box3_DoClipping_NaNBounds_ReturnsFalse()
        {
            Vector3d origin = Vector3d.Zero;
            Vector3d direction = Vector3d.AxisX;
            Box3d box = new Box3d(Vector3d.Zero, Vector3d.One);
            double[,] pairs = new double[,]
            {
                { double.NaN, 1.0 },
                { 0.0, double.NaN },
                { double.NaN, double.NaN }
            };

            for (int i = 0; i < pairs.GetLength(0); i++)
            {
                double t0 = pairs[i, 0];
                double t1 = pairs[i, 1];
                int quantity = -1;
                Vector3d p0 = Vector3d.Zero;
                Vector3d p1 = Vector3d.Zero;
                IntersectionType intrType = IntersectionType.Unknown;

                bool hit = IntrLine3Box3.DoClipping(
                    ref t0, ref t1, origin, direction, box, true,
                    ref quantity, ref p0, ref p1, ref intrType);

                Assert.False(hit);
                Assert.Equal(0, quantity);
                Assert.Equal(IntersectionType.Empty, intrType);
            }
        }

        [Fact]
        public void Line3AABB_And_Line3Box3_DoClipping_InfiniteBounds_ReturnsFalse()
        {
            Vector3d origin = Vector3d.Zero;
            Vector3d direction = Vector3d.AxisX;
            AxisAlignedBox3d aabb = new AxisAlignedBox3d(-1.0, -1.0, -1.0, 1.0, 1.0, 1.0);
            Box3d obb = new Box3d(Vector3d.Zero, Vector3d.One);
            double[,] pairs = new double[,]
            {
                { double.NegativeInfinity, double.PositiveInfinity },
                { double.NegativeInfinity, 1.0 },
                { 0.0, double.PositiveInfinity }
            };

            for (int i = 0; i < pairs.GetLength(0); i++)
            {
                double t0a = pairs[i, 0];
                double t1a = pairs[i, 1];
                int qa = -1;
                Vector3d p0a = Vector3d.Zero;
                Vector3d p1a = Vector3d.Zero;
                IntersectionType ta = IntersectionType.Unknown;

                bool hitA = IntrLine3AxisAlignedBox3.DoClipping(
                    ref t0a, ref t1a, ref origin, ref direction, ref aabb, true,
                    ref qa, ref p0a, ref p1a, ref ta);

                Assert.False(hitA);
                Assert.Equal(0, qa);
                Assert.Equal(IntersectionType.Empty, ta);

                double t0b = pairs[i, 0];
                double t1b = pairs[i, 1];
                int qb = -1;
                Vector3d p0b = Vector3d.Zero;
                Vector3d p1b = Vector3d.Zero;
                IntersectionType tb = IntersectionType.Unknown;

                bool hitB = IntrLine3Box3.DoClipping(
                    ref t0b, ref t1b, origin, direction, obb, true,
                    ref qb, ref p0b, ref p1b, ref tb);

                Assert.False(hitB);
                Assert.Equal(0, qb);
                Assert.Equal(IntersectionType.Empty, tb);
            }
        }

        [Fact]
        public void Line3Box3_CollinearAxes_ParallelLine_TestAndFindAgree()
        {
            Box3d box = new Box3d(Vector3d.Zero, Vector3d.AxisX, Vector3d.AxisX, Vector3d.AxisX, Vector3d.One);
            Line3d line = new Line3d(Vector3d.Zero, Vector3d.AxisY);
            IntrLine3Box3 intr = new IntrLine3Box3(line, box);

            Assert.Equal(intr.Test(), intr.Find());
        }

        [Fact]
        public void Ray3Box3_ZeroAxesPositiveExtent_TestAndFindAgree()
        {
            Box3d box = new Box3d(Vector3d.Zero, Vector3d.Zero, Vector3d.Zero, Vector3d.Zero, Vector3d.One);
            Ray3d ray = new Ray3d(Vector3d.Zero, Vector3d.AxisY);
            IntrRay3Box3 intr = new IntrRay3Box3(ray, box);

            Assert.Equal(intr.Test(), intr.Find());
            Assert.Equal(IntrRay3Box3.Intersects(ref ray, ref box), intr.Find());
        }

        [Fact]
        public void Line3AABB_Find_NonFiniteBox_ReturnsInvalidQuery()
        {
            Line3d line = new Line3d(Vector3d.Zero, Vector3d.AxisX);

            IntrLine3AxisAlignedBox3 nanIntr = new IntrLine3AxisAlignedBox3(
                line, new AxisAlignedBox3d(double.NaN, -1.0, -1.0, 1.0, 1.0, 1.0));
            Assert.False(nanIntr.Find());
            Assert.Equal(IntersectionResult.InvalidQuery, nanIntr.Result);

            IntrLine3AxisAlignedBox3 infIntr = new IntrLine3AxisAlignedBox3(
                line, new AxisAlignedBox3d(-1.0, -1.0, -1.0, 1.0, 1.0, double.PositiveInfinity));
            Assert.False(infIntr.Find());
            Assert.Equal(IntersectionResult.InvalidQuery, infIntr.Result);
        }

        [Fact]
        public void Line3Box3_Find_NonFiniteBox_ReturnsInvalidQuery()
        {
            Line3d line = new Line3d(Vector3d.Zero, Vector3d.AxisX);

            IntrLine3Box3 nanCenter = new IntrLine3Box3(
                line, new Box3d(new Vector3d(double.NaN, 0.0, 0.0), Vector3d.One));
            Assert.False(nanCenter.Find());
            Assert.Equal(IntersectionResult.InvalidQuery, nanCenter.Result);

            IntrLine3Box3 infExtent = new IntrLine3Box3(
                line, new Box3d(Vector3d.Zero, new Vector3d(double.PositiveInfinity, 1.0, 1.0)));
            Assert.False(infExtent.Find());
            Assert.Equal(IntersectionResult.InvalidQuery, infExtent.Result);

            IntrLine3Box3 nanAxis = new IntrLine3Box3(
                line, new Box3d(Vector3d.Zero, new Vector3d(double.NaN, 0.0, 0.0), Vector3d.AxisY, Vector3d.AxisZ, Vector3d.One));
            Assert.False(nanAxis.Find());
            Assert.Equal(IntersectionResult.InvalidQuery, nanAxis.Result);
        }

        [Fact]
        public void Ray3Box3_Find_NonFiniteBox_ReturnsInvalidQuery()
        {
            Ray3d ray = new Ray3d(Vector3d.Zero, Vector3d.AxisX);

            IntrRay3Box3 nanCenter = new IntrRay3Box3(
                ray, new Box3d(new Vector3d(double.NaN, 0.0, 0.0), Vector3d.One));
            Assert.False(nanCenter.Find());
            Assert.Equal(IntersectionResult.InvalidQuery, nanCenter.Result);

            IntrRay3Box3 infExtent = new IntrRay3Box3(
                ray, new Box3d(Vector3d.Zero, new Vector3d(1.0, double.PositiveInfinity, 1.0)));
            Assert.False(infExtent.Find());
            Assert.Equal(IntersectionResult.InvalidQuery, infExtent.Result);

            IntrRay3Box3 nanAxis = new IntrRay3Box3(
                ray, new Box3d(Vector3d.Zero, Vector3d.AxisX, new Vector3d(0.0, double.NaN, 0.0), Vector3d.AxisZ, Vector3d.One));
            Assert.False(nanAxis.Find());
            Assert.Equal(IntersectionResult.InvalidQuery, nanAxis.Result);
        }

        [Fact]
        public void Line3AABB_Reuse_HitToInvalidQuery_ResetsQuantityAndOutputs()
        {
            AxisAlignedBox3d box = new AxisAlignedBox3d(-2.0, -2.0, -2.0, 2.0, 2.0, 2.0);
            IntrLine3AxisAlignedBox3 intr = new IntrLine3AxisAlignedBox3(
                new Line3d(Vector3d.Zero, Vector3d.AxisX), box);

            Assert.True(intr.Find());
            Assert.Equal(2, intr.Quantity);

            intr.Line = new Line3d(Vector3d.Zero, new Vector3d(2.0, 0.0, 0.0));
            Assert.False(intr.Find());
            Assert.Equal(IntersectionResult.InvalidQuery, intr.Result);
            Assert.Equal(IntersectionType.Empty, intr.Type);
            Assert.Equal(0, intr.Quantity);
            Assert.Equal(Vector3d.Zero, intr.Point0);
            Assert.Equal(Vector3d.Zero, intr.Point1);

            intr.Line = new Line3d(Vector3d.Zero, Vector3d.AxisX);
            Assert.True(intr.Find());
            intr.Line = new Line3d(new Vector3d(double.NaN, 0.0, 0.0), Vector3d.AxisX);
            Assert.False(intr.Find());
            Assert.Equal(IntersectionResult.InvalidQuery, intr.Result);
            Assert.Equal(0, intr.Quantity);
            Assert.Equal(Vector3d.Zero, intr.Point0);
            Assert.Equal(Vector3d.Zero, intr.Point1);
        }

        [Fact]
        public void Line3Box3_Reuse_HitToInvalidQuery_ResetsQuantityAndOutputs()
        {
            Box3d box = new Box3d(Vector3d.Zero, new Vector3d(2.0, 2.0, 2.0));
            IntrLine3Box3 intr = new IntrLine3Box3(
                new Line3d(Vector3d.Zero, Vector3d.AxisX), box);

            Assert.True(intr.Find());
            Assert.Equal(2, intr.Quantity);

            intr.Line = new Line3d(Vector3d.Zero, new Vector3d(2.0, 0.0, 0.0));
            Assert.False(intr.Find());
            Assert.Equal(IntersectionResult.InvalidQuery, intr.Result);
            Assert.Equal(IntersectionType.Empty, intr.Type);
            Assert.Equal(0, intr.Quantity);
            Assert.Equal(Vector3d.Zero, intr.Point0);
            Assert.Equal(Vector3d.Zero, intr.Point1);

            intr.Line = new Line3d(Vector3d.Zero, Vector3d.AxisX);
            Assert.True(intr.Find());
            intr.Line = new Line3d(new Vector3d(double.NaN, 0.0, 0.0), Vector3d.AxisX);
            Assert.False(intr.Find());
            Assert.Equal(IntersectionResult.InvalidQuery, intr.Result);
            Assert.Equal(0, intr.Quantity);
            Assert.Equal(Vector3d.Zero, intr.Point0);
            Assert.Equal(Vector3d.Zero, intr.Point1);
        }

        [Fact]
        public void Ray3Box3_Reuse_HitToInvalidQuery_ResetsQuantityAndOutputs()
        {
            Box3d box = new Box3d(Vector3d.Zero, new Vector3d(2.0, 2.0, 2.0));
            IntrRay3Box3 intr = new IntrRay3Box3(
                new Ray3d(new Vector3d(-5.0, 0.0, 0.0), Vector3d.AxisX), box);

            Assert.True(intr.Find());
            Assert.Equal(2, intr.Quantity);

            intr.Ray = new Ray3d(Vector3d.Zero, new Vector3d(2.0, 0.0, 0.0), true);
            Assert.False(intr.Find());
            Assert.Equal(IntersectionResult.InvalidQuery, intr.Result);
            Assert.Equal(IntersectionType.Empty, intr.Type);
            Assert.Equal(0, intr.Quantity);
            Assert.Equal(Vector3d.Zero, intr.Point0);
            Assert.Equal(Vector3d.Zero, intr.Point1);

            intr.Ray = new Ray3d(new Vector3d(-5.0, 0.0, 0.0), Vector3d.AxisX);
            Assert.True(intr.Find());
            intr.Ray = new Ray3d(new Vector3d(double.NaN, 0.0, 0.0), Vector3d.AxisX);
            Assert.False(intr.Find());
            Assert.Equal(IntersectionResult.InvalidQuery, intr.Result);
            Assert.Equal(0, intr.Quantity);
            Assert.Equal(Vector3d.Zero, intr.Point0);
            Assert.Equal(Vector3d.Zero, intr.Point1);
        }

        [Fact]
        public void AllThree_Reuse_SegmentHitToPointHitAndMiss_ClearsStalePoints()
        {
            AxisAlignedBox3d aabb = new AxisAlignedBox3d(-2.0, -2.0, -2.0, 2.0, 2.0, 2.0);
            Box3d obb = new Box3d(Vector3d.Zero, new Vector3d(2.0, 2.0, 2.0));
            Vector3d diag = new Vector3d(1.0, 1.0, 0.0).Normalized;
            Line3d segLine = new Line3d(Vector3d.Zero, Vector3d.AxisX);
            Line3d cornerLine = new Line3d(new Vector3d(-2.0, 2.0, 0.0), diag);
            Line3d missLine = new Line3d(new Vector3d(0.0, 10.0, 0.0), Vector3d.AxisX);

            IntrLine3AxisAlignedBox3 intrA = new IntrLine3AxisAlignedBox3(segLine, aabb);
            Assert.True(intrA.Find());
            intrA.Line = cornerLine;
            Assert.True(intrA.Find());
            Assert.Equal(1, intrA.Quantity);
            Assert.Equal(IntersectionType.Point, intrA.Type);
            Assert.True(intrA.Point1 == Vector3d.Zero || intrA.Point1 == intrA.Point0);
            intrA.Line = missLine;
            Assert.False(intrA.Find());
            Assert.Equal(Vector3d.Zero, intrA.Point0);
            Assert.Equal(Vector3d.Zero, intrA.Point1);

            IntrLine3Box3 intrB = new IntrLine3Box3(segLine, obb);
            Assert.True(intrB.Find());
            intrB.Line = cornerLine;
            Assert.True(intrB.Find());
            Assert.Equal(1, intrB.Quantity);
            Assert.Equal(IntersectionType.Point, intrB.Type);
            Assert.True(intrB.Point1 == Vector3d.Zero || intrB.Point1 == intrB.Point0);
            intrB.Line = missLine;
            Assert.False(intrB.Find());
            Assert.Equal(Vector3d.Zero, intrB.Point0);
            Assert.Equal(Vector3d.Zero, intrB.Point1);

            IntrRay3Box3 intrR = new IntrRay3Box3(new Ray3d(new Vector3d(-5.0, 0.0, 0.0), Vector3d.AxisX), obb);
            Assert.True(intrR.Find());
            intrR.Ray = new Ray3d(new Vector3d(0.0, 2.0, 0.0), Vector3d.AxisY);
            Assert.True(intrR.Find());
            Assert.Equal(1, intrR.Quantity);
            Assert.Equal(IntersectionType.Point, intrR.Type);
            Assert.True(intrR.Point1 == Vector3d.Zero || intrR.Point1 == intrR.Point0);
            intrR.Ray = new Ray3d(new Vector3d(10.0, 0.0, 0.0), Vector3d.AxisX);
            Assert.False(intrR.Find());
            Assert.Equal(Vector3d.Zero, intrR.Point0);
            Assert.Equal(Vector3d.Zero, intrR.Point1);
        }

        [Fact]
        public void Line3AABB_And_Line3Box3_Clip_SmallDenomSlack_MustNotInvertInterval()
        {
            double t0a = 0.0;
            double t1a = 1.0;
            bool okA = IntrLine3AxisAlignedBox3.Clip(1e-9, 1e-8, ref t0a, ref t1a);
            Assert.True(!okA || t0a <= t1a);

            double t0b = 0.0;
            double t1b = 1.0;
            bool okB = IntrLine3AxisAlignedBox3.Clip(-1e-9, 1e-8, ref t0b, ref t1b);
            Assert.True(!okB || t0b <= t1b);

            double t0c = 0.0;
            double t1c = 1.0;
            bool okC = IntrLine3Box3.Clip(1e-9, 1e-8, ref t0c, ref t1c);
            Assert.True(!okC || t0c <= t1c);

            double t0d = 0.0;
            double t1d = 1.0;
            bool okD = IntrLine3Box3.Clip(-1e-9, 1e-8, ref t0d, ref t1d);
            Assert.True(!okD || t0d <= t1d);
        }

        [Fact]
        public void Line3AABB_And_Line3Box3_Clip_NaNInputs_ReturnsFalse()
        {
            double[,] cases = new double[,]
            {
                { double.NaN, 0.0, 0.0, 1.0 },
                { double.NaN, -1.0, 0.0, 1.0 },
                { 1.0, double.NaN, 0.0, 1.0 },
                { -1.0, double.NaN, 0.0, 1.0 },
                { 1.0, 10.0, 0.0, double.NaN },
                { -1.0, 10.0, double.NaN, 1.0 }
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
}
}
