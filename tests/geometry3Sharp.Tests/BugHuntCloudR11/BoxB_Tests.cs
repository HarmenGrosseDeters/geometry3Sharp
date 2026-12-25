using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntCloudR11
{
    // Promise: the name DiagonalLength (length of the box diagonal, sqrt(dx^2 + dy^2 + dz^2)); AxisAlignedBox2i, 3f and 3d compute that.
    public class BoxB_01_Box3iDiagonalLength
    {
        // 3-4-0: sqrt(9 + 16) = 5; expected from the code: sqrt(9) + 16 + 0 = 19
        // 3-4-12: sqrt(9 + 16 + 144) = 13; expected from the code: 3 + 16 + 144 = 163
        [Theory]
        [InlineData(3, 4, 0, 5)]
        [InlineData(3, 4, 12, 13)]
        public void DiagonalLengthIsTheLengthOfTheDiagonal(int w, int h, int d, int expected)
        {
            int actual = new AxisAlignedBox3i(0, 0, 0, w, h, d).DiagonalLength;
            Assert.True(actual == expected, "DiagonalLength of " + w + " x " + h + " x " + d + ": expected " + expected + ", actual " + actual);
        }
    }


    // Promise: "public double DistanceSquared", the squared distance; Distance and DiagonalLength fit into an int here.
    // The int products wrap around before they are converted to double (from 46341 on).
    public class BoxB_02_IntBoxDistanceOverflow
    {
        // box [0,10]^3, point (50010,5,5): only x is outside, by 50000: 50000^2 = 2.5e9, distance 50000.
        // expected from the code: 2.5e9 - 2^32 = -1794967296, and sqrt(negative) = NaN -> 0
        [Fact]
        public void Box3iDistance()
        {
            var box = new AxisAlignedBox3i(0, 0, 0, 10, 10, 10);
            var v = new Vector3i(50010, 5, 5);
            double sqr = box.DistanceSquared(v);
            int dist = box.Distance(v);
            Assert.True(sqr == 2.5e9 && dist == 50000,
                "expected DistanceSquared 2500000000 and Distance 50000, actual " + sqr + " and " + dist);
        }

        // the same in 2D
        [Fact]
        public void Box2iDistance()
        {
            var box = new AxisAlignedBox2i(0, 0, 10, 10);
            var v = new Vector2i(50010, 5);
            double sqr = box.DistanceSquared(v);
            int dist = box.Distance(v);
            Assert.True(sqr == 2.5e9 && dist == 50000,
                "expected DistanceSquared 2500000000 and Distance 50000, actual " + sqr + " and " + dist);
        }

        // 30000 x 40000: sqrt(9e8 + 16e8) = 50000; expected from the code: sqrt(2.5e9 - 2^32) = NaN -> 0
        [Fact]
        public void Box2iDiagonalLength()
        {
            int actual = new AxisAlignedBox2i(0, 0, 30000, 40000).DiagonalLength;
            Assert.True(actual == 50000, "DiagonalLength: expected 50000, actual " + actual);
        }
    }


    // Promise: the name Scale (scale the box about its centre, as the double and float boxes do). All exact results below are integers.
    public class BoxB_03_IntBoxScaleOddWidth
    {
        // factor 1 keeps every box. [0,3]: centre 1.5, half width 1.5 -> [0,3].
        // expected from the code: centre 3/2 = 1, extent 3/2 = 1 -> [0,2]
        [Fact]
        public void ScaleByOneKeepsTheBox()
        {
            var box3 = new AxisAlignedBox3i(0, 0, 0, 3, 3, 3);
            var box2 = new AxisAlignedBox2i(0, 0, 3, 3);
            box3.Scale(1, 1, 1);
            box2.Scale(1, 1, 1);
            Assert.True(box3 == new AxisAlignedBox3i(0, 0, 0, 3, 3, 3) && box2 == new AxisAlignedBox2i(0, 0, 3, 3),
                "expected [0,3] on each axis, actual 3i " + box3 + ", 2i " + box2);
        }

        // unit cell [0,1] by 3: 0.5 -+ 3 * 0.5 = [-1,2]. expected from the code: centre 0, extent 0 -> the point [0,0]
        [Fact]
        public void UnitCellTimesThree()
        {
            var box3 = new AxisAlignedBox3i(0, 0, 0, 1, 1, 1);
            var box2 = new AxisAlignedBox2i(0, 0, 1, 1);
            box3.Scale(3, 3, 3);
            box2.Scale(3, 3, 3);
            Assert.True(box3 == new AxisAlignedBox3i(-1, -1, -1, 2, 2, 2) && box2 == new AxisAlignedBox2i(-1, -1, 2, 2),
                "expected [-1,2] on each axis, actual 3i " + box3 + ", 2i " + box2);
        }
    }


    // Promise: the name Empty; a shrunk or moved empty box is empty. "relative translation" (Translate).
    // The sentinel Min = int.MaxValue, Max = int.MinValue wraps around in the int arithmetic.
    public class BoxB_04_EmptyIntBoxWraps
    {
        // the bounds of an empty sparse grid, without the outer layer of cells: no cell.
        // expected from the code: Min = MaxValue + 1 = MinValue, Max = MinValue - 1 = MaxValue, contains every cell
        [Fact]
        public void ContractedEmptyBoxContainsNothing()
        {
            var box3 = AxisAlignedBox3i.Empty;
            var box2 = AxisAlignedBox2i.Empty;
            box3.Contract(1);
            box2.Contract(1);
            bool in3 = box3.Contains(new Vector3i(5, 6, 7)), in2 = box2.Contains(new Vector2i(5, 6));
            Assert.True(!in3 && !in2, "expected both false, actual 3i " + in3 + " " + box3 + ", 2i " + in2 + " " + box2);
        }

        // empty box moved by 1, then the cell (5,5,5) added: the box of that one cell, [5,5].
        // expected from the code: Min = MaxValue + 1 = MinValue, so the box is [-2147483648,5]
        [Fact]
        public void TranslatedEmptyBoxStaysEmpty()
        {
            var box3 = AxisAlignedBox3i.Empty;
            var box2 = AxisAlignedBox2i.Empty;
            box3.Translate(new Vector3i(1, 1, 1));
            box2.Translate(new Vector2i(1, 1));
            box3.Contain(new Vector3i(5, 5, 5));
            box2.Contain(new Vector2i(5, 5));
            Assert.True(box3.Min == new Vector3i(5, 5, 5) && box2.Min == new Vector2i(5, 5),
                "expected Min 5 on each axis, actual 3i " + box3 + ", 2i " + box2);
        }

        // expected from the code: Max = 0 + (MinValue - MaxValue) = 1, the box [0,1], which contains the origin.
        // (AxisAlignedBox3d and 3f give Max = -infinity: empty)
        [Fact]
        public void EmptyBoxWithMovedMinStaysEmpty()
        {
            var box3 = AxisAlignedBox3i.Empty;
            var box2 = AxisAlignedBox2i.Empty;
            box3.MoveMin(0, 0, 0);
            box2.MoveMin(0, 0);
            bool in3 = box3.Contains(Vector3i.Zero), in2 = box2.Contains(Vector2i.Zero);
            Assert.True(!in3 && !in2, "expected both false, actual 3i " + in3 + " " + box3 + ", 2i " + in2 + " " + box2);
        }
    }


    // Promise: "order1: first-order vector coeff", the sum of area * normal, = 0.5 * (b - a) x (c - a) for one triangle;
    // "triCache: optional", so without it the same result.
    public class BoxB_05_TriCoeffsSmallTriangle
    {
        // legs 1e-6 (x) and 1e-10 (y), smallest angle 1e-4: 0.5 * 1e-6 * 1e-10 = 5e-17 along +z.
        // expected from the code: 0 (|cross| = 1e-16 is below the absolute epsilon 2.2e-16 of Vector3d.Normalize)
        [Fact]
        public void Order1IsAreaTimesNormal()
        {
            var mesh = new DMesh3();
            int a = mesh.AppendVertex(new Vector3d(0, 0, 0));
            int b = mesh.AppendVertex(new Vector3d(1e-6, 0, 0));
            int c = mesh.AppendVertex(new Vector3d(0, 1e-10, 0));
            int t = mesh.AppendTriangle(a, b, c);
            Vector3d p = Vector3d.Zero, order1 = Vector3d.Zero;
            Matrix3d order2 = Matrix3d.Zero;
            double r = 0;
            FastTriWinding.ComputeCoeffs(mesh, new int[] { t }, ref p, ref r, ref order1, ref order2);
            Assert.True(Math.Abs(order1.z - 5e-17) <= 1e-9 * 5e-17, "order1.z: expected 5E-17, actual " + order1.z);
        }
    }
}
