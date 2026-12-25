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

        // S04: Vector2i indexer getter silently returns y for out-of-range keys (-1, 2).
        [Fact]
        public void Vector2i_IndexerGet_OutOfRange_ThrowsInsteadOfReturningY()
        {
            var v = new Vector2i(10, 20);
            int valPos = 0;
            int valNeg = 0;
            Exception exPos = Record.Exception(() => valPos = v[2]);
            Exception exNeg = Record.Exception(() => valNeg = v[-1]);
            bool posOk = exPos is IndexOutOfRangeException || exPos is ArgumentOutOfRangeException;
            bool negOk = exNeg is IndexOutOfRangeException || exNeg is ArgumentOutOfRangeException;
            Assert.True(posOk && negOk,
                "Expected out-of-range exception for v[2] and v[-1], got v[2]=" + valPos + ", v[-1]=" + valNeg);
        }

        // S05: Vector2i indexer setter silently overwrites y for out-of-range keys (-1, 2).
        [Fact]
        public void Vector2i_IndexerSet_OutOfRange_ThrowsInsteadOfOverwritingY()
        {
            var vPos = new Vector2i(10, 20);
            var vNeg = new Vector2i(10, 20);
            Exception exPos = Record.Exception(() => vPos[2] = 99);
            Exception exNeg = Record.Exception(() => vNeg[-1] = 88);
            bool posOk = exPos is IndexOutOfRangeException || exPos is ArgumentOutOfRangeException;
            bool negOk = exNeg is IndexOutOfRangeException || exNeg is ArgumentOutOfRangeException;
            Assert.True(posOk && negOk,
                "Expected out-of-range exception on set, got vPos=(" + vPos.x + "," + vPos.y +
                "), vNeg=(" + vNeg.x + "," + vNeg.y + ")");
        }

        // S06: Vector2i(int[]) throws NullReferenceException instead of ArgumentNullException on null.
        [Fact]
        public void Vector2i_ArrayCtor_Null_ThrowsArgumentNullException()
        {
            Assert.Throws<ArgumentNullException>(() => new Vector2i((int[])null));
        }

        // S08: Vector2i unary negation of int.MinValue silently returns int.MinValue (still negative),
        // unlike division by -1 which throws OverflowException.
        [Fact]
        public void Vector2i_UnaryNegate_IntMinValue_ThrowsOverflowInsteadOfRemainingNegative()
        {
            Vector2i result = default(Vector2i);
            Exception ex = Record.Exception(() => result = -new Vector2i(int.MinValue, 5));
            Assert.True(ex is OverflowException,
                "Expected OverflowException for -(int.MinValue, 5), got (" + result.x + ", " + result.y + ")");
        }

        // S09: Vector2i.Add(int) silently wraps on int overflow.
        [Fact]
        public void Vector2i_AddScalar_Overflow_ThrowsOverflowInsteadOfWrapping()
        {
            var v = new Vector2i(int.MaxValue, 0);
            Exception ex = Record.Exception(() => v.Add(1));
            Assert.True(ex is OverflowException,
                "Expected OverflowException for (int.MaxValue, 0).Add(1), got (" + v.x + ", " + v.y + ")");
        }

        // S10: Vector2i operator + (vector+vector and vector+scalar) silently wraps on int overflow.
        [Fact]
        public void Vector2i_OperatorAdd_Overflow_ThrowsOverflowInsteadOfWrapping()
        {
            Vector2i rVec = default(Vector2i);
            Vector2i rSca = default(Vector2i);
            Exception exVec = Record.Exception(() => rVec = new Vector2i(int.MaxValue, 0) + new Vector2i(1, 0));
            Exception exSca = Record.Exception(() => rSca = new Vector2i(int.MaxValue, 0) + 1);
            Assert.True(exVec is OverflowException && exSca is OverflowException,
                "Expected OverflowException for Vector2i +, got v+v=(" + rVec.x + "," + rVec.y +
                "), v+s=(" + rSca.x + "," + rSca.y + ")");
        }

        // S11: Vector2i operator - (vector-vector and vector-scalar) silently wraps on int overflow.
        [Fact]
        public void Vector2i_OperatorSubtract_Overflow_ThrowsOverflowInsteadOfWrapping()
        {
            Vector2i rVec = default(Vector2i);
            Vector2i rSca = default(Vector2i);
            Exception exVec = Record.Exception(() => rVec = new Vector2i(int.MinValue, 0) - new Vector2i(1, 0));
            Exception exSca = Record.Exception(() => rSca = new Vector2i(int.MinValue, 0) - 1);
            Assert.True(exVec is OverflowException && exSca is OverflowException,
                "Expected OverflowException for Vector2i -, got v-v=(" + rVec.x + "," + rVec.y +
                "), v-s=(" + rSca.x + "," + rSca.y + ")");
        }

        // S12: Vector2i operator * (scalar*vec, vec*scalar, vec*vec) silently wraps on int overflow.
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

        // S19: Vector2l indexer getter silently returns y for out-of-range keys (-1L, 2L).
        [Fact]
        public void Vector2l_IndexerGet_OutOfRange_ThrowsInsteadOfReturningY()
        {
            var v = new Vector2l(10L, 20L);
            long valPos = 0L;
            long valNeg = 0L;
            Exception exPos = Record.Exception(() => valPos = v[2L]);
            Exception exNeg = Record.Exception(() => valNeg = v[-1L]);
            bool posOk = exPos is IndexOutOfRangeException || exPos is ArgumentOutOfRangeException;
            bool negOk = exNeg is IndexOutOfRangeException || exNeg is ArgumentOutOfRangeException;
            Assert.True(posOk && negOk,
                "Expected out-of-range exception for v[2L] and v[-1L], got v[2L]=" + valPos + ", v[-1L]=" + valNeg);
        }

        // S20: Vector2l indexer setter silently overwrites y for out-of-range keys (-1L, 2L).
        [Fact]
        public void Vector2l_IndexerSet_OutOfRange_ThrowsInsteadOfOverwritingY()
        {
            var vPos = new Vector2l(10L, 20L);
            var vNeg = new Vector2l(10L, 20L);
            Exception exPos = Record.Exception(() => vPos[2L] = 99L);
            Exception exNeg = Record.Exception(() => vNeg[-1L] = 88L);
            bool posOk = exPos is IndexOutOfRangeException || exPos is ArgumentOutOfRangeException;
            bool negOk = exNeg is IndexOutOfRangeException || exNeg is ArgumentOutOfRangeException;
            Assert.True(posOk && negOk,
                "Expected out-of-range exception on set, got vPos=(" + vPos.x + "," + vPos.y +
                "), vNeg=(" + vNeg.x + "," + vNeg.y + ")");
        }

        // S21: Vector2l(long[]) throws NullReferenceException instead of ArgumentNullException on null.
        [Fact]
        public void Vector2l_ArrayCtor_Null_ThrowsArgumentNullException()
        {
            Assert.Throws<ArgumentNullException>(() => new Vector2l((long[])null));
        }

        // S22: Vector2l unary negation of long.MinValue silently returns long.MinValue (still negative).
        [Fact]
        public void Vector2l_UnaryNegate_LongMinValue_ThrowsOverflowInsteadOfRemainingNegative()
        {
            Vector2l result = default(Vector2l);
            Exception ex = Record.Exception(() => result = -new Vector2l(long.MinValue, 5L));
            Assert.True(ex is OverflowException,
                "Expected OverflowException for -(long.MinValue, 5L), got (" + result.x + ", " + result.y + ")");
        }

        // S23: Vector2l.Add(long) silently wraps on long overflow.
        [Fact]
        public void Vector2l_AddScalar_Overflow_ThrowsOverflowInsteadOfWrapping()
        {
            var v = new Vector2l(long.MaxValue, 0L);
            Exception ex = Record.Exception(() => v.Add(1L));
            Assert.True(ex is OverflowException,
                "Expected OverflowException for (long.MaxValue, 0L).Add(1L), got (" + v.x + ", " + v.y + ")");
        }

        // S24: Vector2l operator + (vector+vector and vector+scalar) silently wraps on long overflow.
        [Fact]
        public void Vector2l_OperatorAdd_Overflow_ThrowsOverflowInsteadOfWrapping()
        {
            Vector2l rVec = default(Vector2l);
            Vector2l rSca = default(Vector2l);
            Exception exVec = Record.Exception(() => rVec = new Vector2l(long.MaxValue, 0L) + new Vector2l(1L, 0L));
            Exception exSca = Record.Exception(() => rSca = new Vector2l(long.MaxValue, 0L) + 1L);
            Assert.True(exVec is OverflowException && exSca is OverflowException,
                "Expected OverflowException for Vector2l +, got v+v=(" + rVec.x + "," + rVec.y +
                "), v+s=(" + rSca.x + "," + rSca.y + ")");
        }

        // S25: Vector2l operator - (vector-vector and vector-scalar) silently wraps on long overflow.
        [Fact]
        public void Vector2l_OperatorSubtract_Overflow_ThrowsOverflowInsteadOfWrapping()
        {
            Vector2l rVec = default(Vector2l);
            Vector2l rSca = default(Vector2l);
            Exception exVec = Record.Exception(() => rVec = new Vector2l(long.MinValue, 0L) - new Vector2l(1L, 0L));
            Exception exSca = Record.Exception(() => rSca = new Vector2l(long.MinValue, 0L) - 1L);
            Assert.True(exVec is OverflowException && exSca is OverflowException,
                "Expected OverflowException for Vector2l -, got v-v=(" + rVec.x + "," + rVec.y +
                "), v-s=(" + rSca.x + "," + rSca.y + ")");
        }

        // S26: Vector2l operator * (scalar*vec, vec*scalar, vec*vec) silently wraps on long overflow.
        [Fact]
        public void Vector2l_OperatorMultiply_Overflow_ThrowsOverflowInsteadOfWrapping()
        {
            long big = 1L << 32;
            Vector2l rLeft = default(Vector2l);
            Vector2l rRight = default(Vector2l);
            Vector2l rVec = default(Vector2l);
            Exception exLeft = Record.Exception(() => rLeft = big * new Vector2l(big, 1L));
            Exception exRight = Record.Exception(() => rRight = new Vector2l(big, 1L) * big);
            Exception exVec = Record.Exception(() => rVec = new Vector2l(big, 1L) * new Vector2l(big, 1L));
            Assert.True(exLeft is OverflowException && exRight is OverflowException && exVec is OverflowException,
                "Expected OverflowException for Vector2l *, got s*v=(" + rLeft.x + "," + rLeft.y +
                "), v*s=(" + rRight.x + "," + rRight.y + "), v*v=(" + rVec.x + "," + rVec.y + ")");
        }
    }
}
