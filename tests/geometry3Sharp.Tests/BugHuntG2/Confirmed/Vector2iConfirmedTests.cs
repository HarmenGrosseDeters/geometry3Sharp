using System;
using System.Globalization;
using System.Threading;
using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntG2.Confirmed
{
    public class Vector2iConfirmedTests
    {
        // S03: Vector2i.ToString() uses CurrentCulture instead of CultureInfo.InvariantCulture,
        // unlike twins Vector2d.ToString() and Vector2f.ToString(). Under locales whose NegativeSign
        // is U+2212 (e.g. CLDR/ICU sv-SE, fi-FI), negative coordinates format with non-ASCII U+2212.
        [Fact]
        public void Vector2i_ToString_NegativeValues_UsesInvariantAsciiMinusSign()
        {
            CultureInfo prev = Thread.CurrentThread.CurrentCulture;
            try
            {
                CultureInfo unicodeMinus = (CultureInfo)CultureInfo.InvariantCulture.Clone();
                unicodeMinus.NumberFormat.NegativeSign = "\u2212";
                Thread.CurrentThread.CurrentCulture = unicodeMinus;

                // Twin contract: Vector2d.ToString() uses CultureInfo.InvariantCulture (ASCII '-').
                Assert.StartsWith("-1.", new Vector2d(-1, -2).ToString());

                string actual = new Vector2i(-1, -2).ToString();
                Assert.Equal("-1 -2", actual);
            }
            finally
            {
                Thread.CurrentThread.CurrentCulture = prev;
            }
        }

        // S18: Vector2l.ToString() uses CurrentCulture instead of CultureInfo.InvariantCulture,
        // unlike twins Vector2d.ToString() and Vector2f.ToString().
        [Fact]
        public void Vector2l_ToString_NegativeValues_UsesInvariantAsciiMinusSign()
        {
            CultureInfo prev = Thread.CurrentThread.CurrentCulture;
            try
            {
                CultureInfo unicodeMinus = (CultureInfo)CultureInfo.InvariantCulture.Clone();
                unicodeMinus.NumberFormat.NegativeSign = "\u2212";
                Thread.CurrentThread.CurrentCulture = unicodeMinus;

                // Twin contract: Vector2d.ToString() uses CultureInfo.InvariantCulture (ASCII '-').
                Assert.StartsWith("-1.", new Vector2d(-1, -2).ToString());

                string actual = new Vector2l(-1L, -2L).ToString();
                Assert.Equal("-1 -2", actual);
            }
            finally
            {
                Thread.CurrentThread.CurrentCulture = prev;
            }
        }
    }
}
