using System;
using System.Globalization;
using Xunit;

namespace g3.Tests.BugHuntG2.OpenContract
{
    public class Vector3iOpenContractTests
    {
        [Fact]
        public void IndexerGet_OutOfRangeIndex_ThrowsOutOfRangeException()
        {
            Vector3i v = new Vector3i(10, 20, 30);
            int observed = 0;

            Exception ex = Record.Exception(() => { observed = v[3]; });

            Assert.True(
                ex is IndexOutOfRangeException || ex is ArgumentOutOfRangeException,
                string.Format(
                    CultureInfo.InvariantCulture,
                    "Expected IndexOutOfRangeException or ArgumentOutOfRangeException for v[3], got {0} (returned {1}).",
                    ex == null ? "no exception" : ex.GetType().Name,
                    observed));
        }

        [Fact]
        public void IndexerSet_OutOfRangeIndex_ThrowsOutOfRangeExceptionWithoutMutatingZ()
        {
            Vector3i v = new Vector3i(10, 20, 30);

            Exception ex = Record.Exception(() => { v[3] = 99; });

            Assert.True(
                ex is IndexOutOfRangeException || ex is ArgumentOutOfRangeException,
                string.Format(
                    CultureInfo.InvariantCulture,
                    "Expected IndexOutOfRangeException or ArgumentOutOfRangeException for v[3] = 99, got {0} (v is now ({1}, {2}, {3})).",
                    ex == null ? "no exception" : ex.GetType().Name,
                    v.x, v.y, v.z));
        }

        [Fact]
        public void UnaryNegation_IntMinValue_ThrowsOverflowException()
        {
            Vector3i v = new Vector3i(int.MinValue, 0, 0);
            Vector3i result = default(Vector3i);

            Exception ex = Record.Exception(() => { result = -v; });

            Assert.True(
                ex is OverflowException,
                string.Format(
                    CultureInfo.InvariantCulture,
                    "Expected OverflowException for -({0}, {1}, {2}), got {3} (returned ({4}, {5}, {6})).",
                    v.x, v.y, v.z,
                    ex == null ? "no exception" : ex.GetType().Name,
                    result.x, result.y, result.z));
        }

        [Fact]
        public void OperatorAddVector_IntMaxValuePlusOne_ThrowsOverflowException()
        {
            Vector3i a = new Vector3i(int.MaxValue, 0, 0);
            Vector3i b = new Vector3i(1, 0, 0);
            Vector3i result = default(Vector3i);

            Exception ex = Record.Exception(() => { result = a + b; });

            Assert.True(
                ex is OverflowException,
                string.Format(
                    CultureInfo.InvariantCulture,
                    "Expected OverflowException for ({0}, 0, 0) + (1, 0, 0), got {1} (returned ({2}, {3}, {4})).",
                    int.MaxValue,
                    ex == null ? "no exception" : ex.GetType().Name,
                    result.x, result.y, result.z));
        }

        [Fact]
        public void OperatorAddScalar_IntMaxValuePlusOne_ThrowsOverflowException()
        {
            Vector3i a = new Vector3i(int.MaxValue, 0, 0);
            Vector3i result = default(Vector3i);

            Exception ex = Record.Exception(() => { result = a + 1; });

            Assert.True(
                ex is OverflowException,
                string.Format(
                    CultureInfo.InvariantCulture,
                    "Expected OverflowException for ({0}, 0, 0) + 1, got {1} (returned ({2}, {3}, {4})).",
                    int.MaxValue,
                    ex == null ? "no exception" : ex.GetType().Name,
                    result.x, result.y, result.z));
        }

        [Fact]
        public void OperatorSubtractVector_IntMinValueMinusOne_ThrowsOverflowException()
        {
            Vector3i a = new Vector3i(int.MinValue, 0, 0);
            Vector3i b = new Vector3i(1, 0, 0);
            Vector3i result = default(Vector3i);

            Exception ex = Record.Exception(() => { result = a - b; });

            Assert.True(
                ex is OverflowException,
                string.Format(
                    CultureInfo.InvariantCulture,
                    "Expected OverflowException for ({0}, 0, 0) - (1, 0, 0), got {1} (returned ({2}, {3}, {4})).",
                    int.MinValue,
                    ex == null ? "no exception" : ex.GetType().Name,
                    result.x, result.y, result.z));
        }

        [Fact]
        public void OperatorSubtractScalar_IntMinValueMinusOne_ThrowsOverflowException()
        {
            Vector3i a = new Vector3i(int.MinValue, 0, 0);
            Vector3i result = default(Vector3i);

            Exception ex = Record.Exception(() => { result = a - 1; });

            Assert.True(
                ex is OverflowException,
                string.Format(
                    CultureInfo.InvariantCulture,
                    "Expected OverflowException for ({0}, 0, 0) - 1, got {1} (returned ({2}, {3}, {4})).",
                    int.MinValue,
                    ex == null ? "no exception" : ex.GetType().Name,
                    result.x, result.y, result.z));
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
        public void AddVector_IntMaxValuePlusOne_ThrowsOverflowException()
        {
            Vector3i v = new Vector3i(int.MaxValue, 0, 0);

            Exception ex = Record.Exception(() => { v.Add(new Vector3i(1, 0, 0)); });

            Assert.True(
                ex is OverflowException,
                string.Format(
                    CultureInfo.InvariantCulture,
                    "Expected OverflowException for Add((1, 0, 0)) on ({0}, 0, 0), got {1} (v is now ({2}, {3}, {4})).",
                    int.MaxValue,
                    ex == null ? "no exception" : ex.GetType().Name,
                    v.x, v.y, v.z));
        }

        [Fact]
        public void SubtractVector_IntMinValueMinusOne_ThrowsOverflowException()
        {
            Vector3i v = new Vector3i(int.MinValue, 0, 0);

            Exception ex = Record.Exception(() => { v.Subtract(new Vector3i(1, 0, 0)); });

            Assert.True(
                ex is OverflowException,
                string.Format(
                    CultureInfo.InvariantCulture,
                    "Expected OverflowException for Subtract((1, 0, 0)) on ({0}, 0, 0), got {1} (v is now ({2}, {3}, {4})).",
                    int.MinValue,
                    ex == null ? "no exception" : ex.GetType().Name,
                    v.x, v.y, v.z));
        }

        [Fact]
        public void AddScalar_IntMaxValuePlusOne_ThrowsOverflowException()
        {
            Vector3i v = new Vector3i(int.MaxValue, 0, 0);

            Exception ex = Record.Exception(() => { v.Add(1); });

            Assert.True(
                ex is OverflowException,
                string.Format(
                    CultureInfo.InvariantCulture,
                    "Expected OverflowException for Add(1) on ({0}, 0, 0), got {1} (v is now ({2}, {3}, {4})).",
                    int.MaxValue,
                    ex == null ? "no exception" : ex.GetType().Name,
                    v.x, v.y, v.z));
        }

        [Fact]
        public void ArrayConstructor_NullArray_ThrowsArgumentNullException()
        {
            Assert.Throws<ArgumentNullException>(() => new Vector3i((int[])null));
        }

        [Fact]
        public void ArrayConstructor_SingleElementArray_ThrowsArgumentException()
        {
            Assert.Throws<ArgumentException>(() => new Vector3i(new int[] { 1 }));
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
