using System.Diagnostics;

namespace G3Demos.Demos
{
    /// <summary> shared option helpers of the demos: sizes relative to the model, and a time limit wired to a library CancelF </summary>
    public static class DemoOptions
    {
        /// <summary> the distance in model units: value * size when relative (a fraction of the model's largest extent), else value </summary>
        public static double Length(double value, bool relative, double modelSize)
            => relative ? value * modelSize : value;

        /// <summary>
        /// the demos run synchronously (WebAssembly has one thread, so a button cannot interrupt a run); the time limit is the
        /// cancel: a CancelF that turns true once the limit has passed. limitSeconds &lt;= 0 means no limit.
        /// </summary>
        public static Func<bool> TimeLimit(double limitSeconds, Stopwatch clock)
        {
            if (!(limitSeconds > 0)) return () => false;
            long ticks = (long)(limitSeconds * Stopwatch.Frequency);
            return () => clock.ElapsedTicks > ticks;
        }
    }
}
