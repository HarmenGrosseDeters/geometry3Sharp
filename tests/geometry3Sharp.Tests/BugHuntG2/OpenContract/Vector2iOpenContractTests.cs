using System;
using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntG2.OpenContract
{
    public class Vector2iOpenContractTests
    {
        // S01: Vector2i.LengthSquared overflows silently to negative for coordinates near 1e6
        // (overflow starts at x = 46341, or x = y = 32768 where sum wraps to int.MinValue).
        [Fact]
        public void Vector2i_LengthSquared_LargeCoords1e6_ThrowsOverflowInsteadOfNegative()
        {
            int result1e6 = 0;
            int resultDiag = 0;
            Exception ex1e6 = Record.Exception(() => result1e6 = new Vector2i(1000000, 0).LengthSquared);
            Exception exDiag = Record.Exception(() => resultDiag = new Vector2i(32768, 32768).LengthSquared);
            Assert.True(ex1e6 is OverflowException && exDiag is OverflowException,
                "Expected OverflowException for LengthSquared overflow, got (1000000,0)->" + result1e6 +
                " and (32768,32768)->" + resultDiag);
        }

        // S02: Vector2i.LengthSquared silently wraps to 0 for non-zero vector (65536, 0),
        // violating norm positive-definiteness (v != Zero => v.LengthSquared > 0).
        [Fact]
        public void Vector2i_LengthSquared_65536_DoesNotWrapToZero()
        {
            int result = 0;
            Exception ex = Record.Exception(() => result = new Vector2i(65536, 0).LengthSquared);
            Assert.True(ex is OverflowException || result > 0,
                "Expected OverflowException or positive value for non-zero (65536, 0).LengthSquared, got " + result);
        }

        // S12: Vector2i operator * (scalar*vec, vec*scalar, vec*vec) silently wraps on int overflow at 1e6.
        [Fact]
        public void Vector2i_OperatorMultiply_Overflow_ThrowsOverflowInsteadOfWrapping()
        {
            Vector2i rLeft = default(Vector2i);
            Vector2i rRight = default(Vector2i);
            Vector2i rVec = default(Vector2i);
            Exception exLeft = Record.Exception(() => rLeft = 1000000 * new Vector2i(1000000, 1));
            Exception exRight = Record.Exception(() => rRight = new Vector2i(1000000, 1) * 1000000);
            Exception exVec = Record.Exception(() => rVec = new Vector2i(1000000, 1) * new Vector2i(1000000, 1));
            Assert.True(exLeft is OverflowException && exRight is OverflowException && exVec is OverflowException,
                "Expected OverflowException for Vector2i *, got s*v=(" + rLeft.x + "," + rLeft.y +
                "), v*s=(" + rRight.x + "," + rRight.y + "), v*v=(" + rVec.x + "," + rVec.y + ")");
        }
    }
}
