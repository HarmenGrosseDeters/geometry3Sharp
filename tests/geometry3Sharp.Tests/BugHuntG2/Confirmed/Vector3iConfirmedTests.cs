using System;
using System.Globalization;
using Xunit;

namespace g3.Tests.BugHuntG2.Confirmed
{
    public class Vector3iConfirmedTests
    {
        [Fact]
        public void ToString_NegativeComponents_UsesInvariantMinusSignUnderCustomCulture()
        {
            CultureInfo original = CultureInfo.CurrentCulture;
            try
            {
                // Real ICU locales such as sv-SE, fi-FI, nb-NO, and lt-LT use U+2212 (MINUS SIGN)
                // as NumberFormat.NegativeSign. Cloning InvariantCulture reproduces this deterministically
                // on both net48 and net10.0.
                CultureInfo unicodeMinusCulture = (CultureInfo)CultureInfo.InvariantCulture.Clone();
                unicodeMinusCulture.NumberFormat.NegativeSign = "\u2212";
                CultureInfo.CurrentCulture = unicodeMinusCulture;

                Vector3i v = new Vector3i(-1, -2, -3);
                string actual = v.ToString();

                Assert.Equal("-1 -2 -3", actual);
            }
            finally
            {
                CultureInfo.CurrentCulture = original;
            }
        }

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
    }
}
