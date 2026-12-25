using System;
using System.Globalization;
using Xunit;

namespace g3.Tests.BugHuntG2.OpenContract
{
    public class Vector3iOpenContractTests
    {
        [Fact]
        public void LengthSquared_CoordinatesNear1e6_DoesNotSilentlyReturnNegative()
        {
            Vector3i v = new Vector3i(1000000, 0, 0);

            try
            {
                int lenSq = v.LengthSquared;
                Assert.True(lenSq > 0, string.Format(
                    CultureInfo.InvariantCulture,
                    "LengthSquared of non-zero vector ({0}, {1}, {2}) must be > 0 (or throw OverflowException), got {3}.",
                    v.x, v.y, v.z, lenSq));
            }
            catch (OverflowException)
            {
                // Explicitly reporting overflow is valid; silently returning a negative squared norm is not.
            }
        }

        [Fact]
        public void LengthSquared_NonZeroVector65536_DoesNotSilentlyReturnZero()
        {
            Vector3i v = new Vector3i(65536, 0, 0);

            try
            {
                int lenSq = v.LengthSquared;
                Assert.True(lenSq > 0, string.Format(
                    CultureInfo.InvariantCulture,
                    "LengthSquared of non-zero vector ({0}, {1}, {2}) must be > 0 (or throw OverflowException), got {3}.",
                    v.x, v.y, v.z, lenSq));
            }
            catch (OverflowException)
            {
                // Explicitly reporting overflow is valid; silently returning 0 for a non-zero vector is not.
            }
        }

        [Fact]
        public void OperatorMultiplyScalarLeft_CoordinatesNear1e6_ThrowsOverflowException()
        {
            Vector3i v = new Vector3i(1000000, 0, 0);
            Vector3i result = default(Vector3i);

            Exception ex = Record.Exception(() => { result = 1000000 * v; });

            Assert.True(
                ex is OverflowException,
                string.Format(
                    CultureInfo.InvariantCulture,
                    "Expected OverflowException for 1000000 * (1000000, 0, 0), got {0} (returned ({1}, {2}, {3})).",
                    ex == null ? "no exception" : ex.GetType().Name,
                    result.x, result.y, result.z));
        }

        [Fact]
        public void OperatorMultiplyScalarRight_CoordinatesNear1e6_ThrowsOverflowException()
        {
            Vector3i v = new Vector3i(1000000, 0, 0);
            Vector3i result = default(Vector3i);

            Exception ex = Record.Exception(() => { result = v * 1000000; });

            Assert.True(
                ex is OverflowException,
                string.Format(
                    CultureInfo.InvariantCulture,
                    "Expected OverflowException for (1000000, 0, 0) * 1000000, got {0} (returned ({1}, {2}, {3})).",
                    ex == null ? "no exception" : ex.GetType().Name,
                    result.x, result.y, result.z));
        }

        [Fact]
        public void OperatorMultiplyVector_CoordinatesNear1e6_ThrowsOverflowException()
        {
            Vector3i v = new Vector3i(1000000, 0, 0);
            Vector3i result = default(Vector3i);

            Exception ex = Record.Exception(() => { result = v * v; });

            Assert.True(
                ex is OverflowException,
                string.Format(
                    CultureInfo.InvariantCulture,
                    "Expected OverflowException for (1000000, 0, 0) * (1000000, 0, 0), got {0} (returned ({1}, {2}, {3})).",
                    ex == null ? "no exception" : ex.GetType().Name,
                    result.x, result.y, result.z));
        }

        [Fact]
        public void ExplicitCastFromVector3d_NaNComponent_ThrowsInsteadOfSilentlyReturningZero()
        {
            Vector3d input = new Vector3d(double.NaN, 1.0, 2.0);
            Vector3i result = default(Vector3i);

            Exception ex = Record.Exception(() => { result = (Vector3i)input; });

            Assert.True(
                ex is ArgumentException || ex is ArithmeticException,
                string.Format(
                    CultureInfo.InvariantCulture,
                    "Expected ArgumentException or ArithmeticException for (Vector3i)(NaN, 1, 2), got {0} (returned ({1}, {2}, {3})).",
                    ex == null ? "no exception" : ex.GetType().Name,
                    result.x, result.y, result.z));
        }

        [Fact]
        public void ExplicitCastFromVector3f_NaNComponent_ThrowsInsteadOfSilentlyReturningZero()
        {
            Vector3f input = new Vector3f(float.NaN, 1.0f, 2.0f);
            Vector3i result = default(Vector3i);

            Exception ex = Record.Exception(() => { result = (Vector3i)input; });

            Assert.True(
                ex is ArgumentException || ex is ArithmeticException,
                string.Format(
                    CultureInfo.InvariantCulture,
                    "Expected ArgumentException or ArithmeticException for (Vector3i)(NaN, 1f, 2f), got {0} (returned ({1}, {2}, {3})).",
                    ex == null ? "no exception" : ex.GetType().Name,
                    result.x, result.y, result.z));
        }

        [Fact]
        public void ExplicitCastFromVector3d_InfiniteComponent_ThrowsOverflowException()
        {
            Vector3d input = new Vector3d(double.PositiveInfinity, double.NegativeInfinity, 0.0);
            Vector3i result = default(Vector3i);

            Exception ex = Record.Exception(() => { result = (Vector3i)input; });

            Assert.True(
                ex is OverflowException,
                string.Format(
                    CultureInfo.InvariantCulture,
                    "Expected OverflowException for (Vector3i)(+Inf, -Inf, 0), got {0} (returned ({1}, {2}, {3})).",
                    ex == null ? "no exception" : ex.GetType().Name,
                    result.x, result.y, result.z));
        }

        [Fact]
        public void ExplicitCastFromVector3f_InfiniteComponent_ThrowsOverflowException()
        {
            Vector3f input = new Vector3f(float.PositiveInfinity, float.NegativeInfinity, 0.0f);
            Vector3i result = default(Vector3i);

            Exception ex = Record.Exception(() => { result = (Vector3i)input; });

            Assert.True(
                ex is OverflowException,
                string.Format(
                    CultureInfo.InvariantCulture,
                    "Expected OverflowException for (Vector3i)(+Inff, -Inff, 0f), got {0} (returned ({1}, {2}, {3})).",
                    ex == null ? "no exception" : ex.GetType().Name,
                    result.x, result.y, result.z));
        }
    }
}
