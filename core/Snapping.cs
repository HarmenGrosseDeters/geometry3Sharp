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
            fValue -= offset;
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

        // low: largest increment <= fValue, high: smallest increment >= fValue
        private static double SnapToIncrementSigned(double fValue, double fIncrement, bool low)
        {
            if (!MathUtil.IsFinite(fValue))
                return 0;
            double nInc = (low) ? Math.Floor(fValue / fIncrement) : Math.Ceiling(fValue / fIncrement);
            // the rounded quotient can lie on the other side of a whole number: compare the multiples themselves
            if (fIncrement > 0) {
                if (low) {
                    if (nInc * fIncrement > fValue)
                        nInc -= 1;
                    else if ((nInc + 1) * fIncrement <= fValue)
                        nInc += 1;
                } else {
                    if (nInc * fIncrement < fValue)
                        nInc += 1;
                    else if ((nInc - 1) * fIncrement >= fValue)
                        nInc -= 1;
                }
            }
            return nInc * fIncrement;
        }

        public static double SnapToIncrementLow(double fValue, double fIncrement, double offset=0)
        {
            return SnapToIncrementSigned(fValue - offset, fIncrement, true) + offset;
        }

        public static double SnapToIncrementHigh(double fValue, double fIncrement, double offset = 0)
        {
            return SnapToIncrementSigned(fValue - offset, fIncrement, false) + offset;
        }
    }
}
