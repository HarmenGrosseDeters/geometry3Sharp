using System;

namespace g3
{
    public class Snapping
    {

        /// <summary>
        /// The multiple of fIncrement (counted from offset) nearest to fValue; halfway, the one nearer to offset.
        /// </summary>
        public static double SnapToIncrement(double fValue, double fIncrement, double offset = 0)
        {
            if (!MathUtil.IsFinite(fValue))
                return 0;
            if (!MathUtil.IsFinite(fValue - offset))
                return fValue;      // (the difference overflows or the offset is not finite: no multiple can be counted)
            fValue -= offset;
            fIncrement = Math.Abs(fIncrement);
            double sign = Math.Sign(fValue);
            fValue = Math.Abs(fValue);
            // count and remainder must belong together: 1.0 / 0.1 rounds up to 10, but 1.0 % 0.1 (exact) is 0.0999 from 9 * 0.1
            double fRem = fValue % fIncrement;
            long nInc = MathUtil.ToLongSaturating(Math.Round((fValue - fRem) / fIncrement));
            if (fRem > fIncrement / 2 && nInc < long.MaxValue)      // (++nInc must not wrap, #804)
                ++nInc;
            return sign * (double)nInc * fIncrement + offset;
        }




        public static double SnapToNearbyIncrement(double fValue, double fIncrement, double fTolerance)
        {
            double snapped = SnapToIncrement(fValue, fIncrement);
            if (Math.Abs(snapped - fValue) < fTolerance)
                return snapped;
            return fValue;
        }

        // low: largest increment <= fValue, high: smallest increment >= fValue. A value that is a multiple up to rounding (0.3, 0.7 or 0.9
        // by 0.1) is that multiple for both; the product n * fIncrement can lie an ulp above or below the typed value.
        // (less than a quarter step: a value halfway between two huge multiples is none of them)
        private static double SnapToIncrementSigned(double fValue, double fIncrement, double offset, bool low)
        {
            double tolerance = 4 * MathUtil.Epsilon * (Math.Abs(fValue) + Math.Abs(offset));
            fIncrement = Math.Abs(fIncrement);
            tolerance = Math.Min(tolerance, fIncrement / 4);
            fValue -= offset;
            if (!MathUtil.IsFinite(fValue))
                return offset;
            double quotient = fValue / fIncrement;
            double nInc = Math.Round(quotient);
            if (Math.Abs(nInc * fIncrement - fValue) >= tolerance)
                nInc = (low) ? Math.Floor(quotient) : Math.Ceiling(quotient);
            return nInc * fIncrement + offset;
        }

        /// <summary>
        /// The largest multiple of fIncrement (counted from offset) that is not above fValue. A fValue that is a multiple up to rounding stays there.
        /// </summary>
        public static double SnapToIncrementLow(double fValue, double fIncrement, double offset=0)
        {
            return SnapToIncrementSigned(fValue, fIncrement, offset, true);
        }

        /// <summary>
        /// The smallest multiple of fIncrement (counted from offset) that is not below fValue. A fValue that is a multiple up to rounding stays there.
        /// </summary>
        public static double SnapToIncrementHigh(double fValue, double fIncrement, double offset = 0)
        {
            return SnapToIncrementSigned(fValue, fIncrement, offset, false);
        }
    }
}
