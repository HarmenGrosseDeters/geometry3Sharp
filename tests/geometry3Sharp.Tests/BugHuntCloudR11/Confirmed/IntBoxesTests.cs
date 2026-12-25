using System;
using System.Collections.Generic;
using System.Globalization;
using System.Linq;
using System.Threading;
using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntCloudR11.Confirmed
{
    // Promise: the name, "DiagonalLength", ie sqrt(dx^2 + dy^2 + dz^2), as in AxisAlignedBox2i / 2f / 3f / 2d / 3d.
    // The square root in AxisAlignedBox3i closes after the x term: sqrt(dx^2) + dy^2 + dz^2.
    public class BoxA_01_DiagonalLength3i
    {
        // box (0,0,0)-(2,3,6): sqrt(4 + 9 + 36) = 7 exactly. The code should give 2 + 9 + 36 = 47.
        [Fact]
        public void Box_2_3_6_has_diagonal_7()
        {
            AxisAlignedBox3i box = new AxisAlignedBox3i(0, 0, 0, 2, 3, 6);
            int actual = box.DiagonalLength;
            Assert.True(actual == 7, "DiagonalLength of the 2 x 3 x 6 box: expected 7, actual " + actual);
        }
    }

    // Promise: the names (and DistanceSquared returns double). The differences are multiplied as int, which wraps from 46341 on.
    public class BoxA_02_IntProductsWrap
    {
        // box 0..10, point (50010,5,5): dx = 50000, dy = dz = 0, squared distance 2.5e9.
        // The code should give 2500000000 - 2^32 = -1794967296.
        [Fact]
        public void DistanceSquared3i_of_a_point_50000_away()
        {
            AxisAlignedBox3i box = new AxisAlignedBox3i(0, 0, 0, 10, 10, 10);
            double actual = box.DistanceSquared(new Vector3i(50010, 5, 5));
            Assert.True(actual == 2.5e9, "DistanceSquared (3i): expected 2500000000, actual " + actual);
        }

        // the same point: distance 50000. The code should give (int)sqrt(-1794967296) = (int)NaN = 0, "the point is in the box".
        [Fact]
        public void Distance3i_of_a_point_50000_away()
        {
            AxisAlignedBox3i box = new AxisAlignedBox3i(0, 0, 0, 10, 10, 10);
            int actual = box.Distance(new Vector3i(50010, 5, 5));
            Assert.True(actual == 50000, "Distance (3i): expected 50000, actual " + actual);
        }

        // box 0..10, point (50010,5): distance 50000. The code should give 0.
        [Fact]
        public void Distance2i_of_a_point_50000_away()
        {
            AxisAlignedBox2i box = new AxisAlignedBox2i(0, 0, 10, 10);
            int actual = box.Distance(new Vector2i(50010, 5));
            Assert.True(actual == 50000, "Distance (2i): expected 50000, actual " + actual);
        }

        // box 30000 x 40000: sqrt(9e8 + 16e8) = 50000. The int sum wraps to -1794967296, the code should give 0.
        [Fact]
        public void DiagonalLength2i_of_a_30000_x_40000_box()
        {
            AxisAlignedBox2i box = new AxisAlignedBox2i(0, 0, 30000, 40000);
            int actual = box.DiagonalLength;
            Assert.True(actual == 50000, "DiagonalLength (2i): expected 50000, actual " + actual);
        }
    }

    // Promise: the name; AxisAlignedBox3d / 3f.Scale scale the box about its center, so factor 1 leaves it as it is.
    // The int versions build the box from Center and Extents, which are both cut by the integer division by 2.
    // All expected boxes below have integer corners, so no rounding is involved.
    public class BoxA_03_IntScaleOddSide
    {
        // [0,5]^3 scaled by 1 is [0,5]^3. The code should give center 2, extent 2: [0,4]^3.
        [Fact]
        public void Scale3i_by_1_keeps_the_box()
        {
            AxisAlignedBox3i box = new AxisAlignedBox3i(0, 0, 0, 5, 5, 5);
            box.Scale(1, 1, 1);
            AxisAlignedBox3i expected = new AxisAlignedBox3i(0, 0, 0, 5, 5, 5);
            Assert.True(box == expected, "Scale(1,1,1) (3i): expected " + expected + ", actual " + box);
        }

        // unit box, factor 3: center 0.5, half side 0.5 * 3 = 1.5, so [-1,2]^3. The code should give center 0, extent 0: [0,0]^3.
        [Fact]
        public void Scale3i_unit_box_by_3()
        {
            AxisAlignedBox3i box = new AxisAlignedBox3i(0, 0, 0, 1, 1, 1);
            box.Scale(3, 3, 3);
            AxisAlignedBox3i expected = new AxisAlignedBox3i(-1, -1, -1, 2, 2, 2);
            Assert.True(box == expected, "Scale(3,3,3) of the unit box (3i): expected " + expected + ", actual " + box);
        }

        // [0,5]^2 scaled by 1 is [0,5]^2. The code should give [0,4]^2.
        [Fact]
        public void Scale2i_by_1_keeps_the_box()
        {
            AxisAlignedBox2i box = new AxisAlignedBox2i(0, 0, 5, 5);
            box.Scale(1, 1, 1);
            AxisAlignedBox2i expected = new AxisAlignedBox2i(0, 0, 5, 5);
            Assert.True(box == expected, "Scale(1,1,1) (2i): expected " + expected + ", actual " + box);
        }
    }

    // Promise: the name Empty, and the summary of AxisAlignedBox3f.Empty: "Inverted empty-box sentinel ... for initializing
    // Contain(...) accumulators". An empty box that is moved or made smaller has no points; Translate and MoveMin of the
    // float box keep it so. In the int boxes int.MaxValue + 1 and int.MinValue - 1 wrap around.
    public class BoxA_04_EmptyIntBoxWraps
    {
        // Empty contracted by 1 has no points. The code should give Min = MaxValue + 1 = MinValue, Max = MinValue - 1 = MaxValue:
        // exactly AxisAlignedBox3i.Infinite, which contains everything.
        [Fact]
        public void Contract3i_of_Empty_does_not_contain_the_origin()
        {
            AxisAlignedBox3i box = AxisAlignedBox3i.Empty;
            box.Contract(1);
            Assert.False(box.Contains(new Vector3i(0, 0, 0)),
                "Empty.Contract(1) (3i): expected a box without points, actual " + box);
        }

        // the same in 2D
        [Fact]
        public void Contract2i_of_Empty_does_not_contain_the_origin()
        {
            AxisAlignedBox2i box = AxisAlignedBox2i.Empty;
            box.Contract(1);
            Assert.False(box.Contains(new Vector2i(0, 0)),
                "Empty.Contract(1) (2i): expected a box without points, actual " + box);
        }

        // Empty moved by (1,1,1) is still empty, so the box of the one point (5,5,5) is that point.
        // The code should give Min = MaxValue + 1 = MinValue, ie the box [-2147483648, 5]^3.
        [Fact]
        public void Translate3i_of_Empty_then_Contain_one_point()
        {
            AxisAlignedBox3i box = AxisAlignedBox3i.Empty;
            box.Translate(new Vector3i(1, 1, 1));
            box.Contain(new Vector3i(5, 5, 5));
            AxisAlignedBox3i expected = new AxisAlignedBox3i(5, 5, 5, 5, 5, 5);
            Assert.True(box == expected, "Empty.Translate(1,1,1), Contain(5,5,5) (3i): expected " + expected + ", actual " + box);
        }

        // Empty has volume 0 and no size, wherever it is moved to. Max - Min = MinValue - MaxValue wraps to 1,
        // so the code should give the box (10,20,30)-(11,21,31) of volume 1.
        [Fact]
        public void MoveMin3i_of_Empty_has_no_volume()
        {
            AxisAlignedBox3i box = AxisAlignedBox3i.Empty;
            box.MoveMin(10, 20, 30);
            int actual = box.Volume;
            Assert.True(actual == 0, "Empty.MoveMin(10,20,30).Volume (3i): expected 0, actual " + actual + ", box " + box);
        }
    }
}
