using System;
using System.Globalization;
using System.Threading;
using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntG4.Confirmed
{
    public class ColorfConfirmedTests
    {
        private static T RunWithCulture<T>(string cultureName, Func<T> action)
        {
            CultureInfo previous = Thread.CurrentThread.CurrentCulture;
            try {
                Thread.CurrentThread.CurrentCulture = string.IsNullOrEmpty(cultureName)
                    ? CultureInfo.InvariantCulture
                    : new CultureInfo(cultureName);
                return action();
            } finally {
                Thread.CurrentThread.CurrentCulture = previous;
            }
        }

        // color/Colorf.cs:134-137 — Equals(object) performs unguarded cast (Colorf)obj and throws InvalidCastException on non-Colorf objects
        [Fact]
        public void S01_EqualsObject_NonColorf_ShouldReturnFalseInsteadOfThrowing()
        {
            object text = "Red";
            object vec = new Vector3f(1.0f, 0.0f, 0.0f);
            object number = 42;

            Assert.False(Colorf.Red.Equals(text));
            Assert.False(Colorf.Red.Equals(vec));
            Assert.False(Colorf.Red.Equals(number));
            Assert.False(object.Equals(Colorf.Red, vec));
        }

        // color/Colorf.cs:167-170 — ToString() formats with current thread culture instead of CultureInfo.InvariantCulture
        [Fact]
        public void S02_ToString_UnderGermanCulture_ShouldUseInvariantDecimalPoint()
        {
            Colorf c = new Colorf(1.0f, 0.5f, 0.25f, 1.0f);
            string invariant = RunWithCulture("", () => c.ToString());
            string german = RunWithCulture("de-DE", () => c.ToString());

            Assert.Equal("1.00000000 0.50000000 0.25000000 1.00000000", invariant);
            Assert.Equal(invariant, german);
        }

        // color/Colorf.cs:171-174 — ToString(string fmt) formats each channel with current thread culture instead of CultureInfo.InvariantCulture
        [Fact]
        public void S03_ToStringWithFormat_UnderGermanCulture_ShouldUseInvariantDecimalPoint()
        {
            Colorf c = new Colorf(1.0f, 0.5f, 0.25f, 1.0f);
            string invariant = RunWithCulture("", () => c.ToString("F2"));
            string german = RunWithCulture("de-DE", () => c.ToString("F2"));

            Assert.Equal("1.00 0.50 0.25 1.00", invariant);
            Assert.Equal(invariant, german);
        }

        // color/Colorf.cs:142-153 — CompareTo returns +1 for NaN vs itself and +1 in both directions for NaN vs finite, violating IComparable<Colorf>
        [Fact]
        public void S04_CompareTo_WithNaNChannel_ShouldBeReflexiveAndAntisymmetric()
        {
            Colorf[] nanColors = new Colorf[] {
                new Colorf(float.NaN, 0.0f, 0.0f, 1.0f),
                new Colorf(0.0f, float.NaN, 0.0f, 1.0f),
                new Colorf(0.0f, 0.0f, float.NaN, 1.0f),
                new Colorf(0.0f, 0.0f, 0.0f, float.NaN)
            };
            Colorf zero = new Colorf(0.0f, 0.0f, 0.0f, 1.0f);

            for (int i = 0; i < nanColors.Length; ++i) {
                Colorf cNan = nanColors[i];
                Assert.Equal(0, cNan.CompareTo(cNan));
                int ab = Math.Sign(cNan.CompareTo(zero));
                int ba = Math.Sign(zero.CompareTo(cNan));
                Assert.Equal(-ab, ba);
            }
        }
    }
}
