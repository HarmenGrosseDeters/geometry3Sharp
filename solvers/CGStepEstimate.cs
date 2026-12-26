using System;
using System.Collections.Generic;
using g3.CoreMathPort;

namespace g3
{
    /// <summary>
    /// Estimates how many steps a preconditioned conjugate gradient solve still needs, from how fast its error fell over the second half of
    /// the steps so far. For callers that have another solver, whose cost they know in steps.
    /// </summary>
    internal class CGStepEstimate
    {
        const int SampleEvery = 8, CheckEvery = 16;

        readonly int max_left;
        int in_a_row = 0;
        readonly List<double> log_error = new List<double>();      // at the steps 0, SampleEvery, 2 * SampleEvery, ..

        public CGStepEstimate(int maxStepsLeft)
        {
            max_left = maxStepsLeft;
        }

        /// <summary>
        /// Call before each step with |r|^2, |b|^2, z and x of SolvePreconditioned(). True if more than maxStepsLeft steps are left until its stop
        /// test (|r| at most ZeroTolerance |b|, |z| at most ZeroTolerance |x|) holds, by two estimates in a row (every 16 steps).
        /// </summary>
        public bool TooManyLeft(int step, double rr, double bb, double[] z, double[] x)
        {
            if (step % SampleEvery != 0)
                return false;
            double error = Math.Max(rr / bb, BufferUtil.Dot(z, z) / BufferUtil.Dot(x, x));
            log_error.Add(0.5 * CoreMath.Log(error) - CoreMath.Log(MathUtil.ZeroTolerance));
            if (step == 0 || step % CheckEvery != 0)
                return false;
            double now = log_error[step / SampleEvery], half = log_error[step / SampleEvery / 2];
            double fall = (half - now) / (step / 2);
            // (does not fall, or not finite, eg b = 0: the other solver)
            in_a_row = (now <= fall * max_left) ? 0 : in_a_row + 1;
            return in_a_row >= 2;       // (the error of CG rises for a few steps now and then)
        }
    }
}
