using System;
using System.Collections.Generic;
using System.Globalization;
using System.Linq;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// The nightly tests draw new seeds every date. With G3_NIGHTLY_REPLAY set to a comma list of seeds (and the base seed variable of the
    /// test), a nightly test runs only those seeds, each at its place in the loop, so it builds the same case again. tools/nightly_issues.py
    /// uses it to confirm a failure before it files an issue and to see whether the seeds of an open issue pass again.
    /// </summary>
    internal static class NightlyReplay
    {
        internal const string Variable = "G3_NIGHTLY_REPLAY";

        static readonly HashSet<int> Seeds = Parse(Environment.GetEnvironmentVariable(Variable));

        /// <summary>a replay run: the minimum counts of a full night do not apply</summary>
        internal static bool Active => Seeds.Count > 0;

        internal static bool Wants(int seed) => Wants(Seeds, seed);

        internal static bool Wants(HashSet<int> seeds, int seed) => seeds.Count == 0 || seeds.Contains(seed);

        internal static HashSet<int> Parse(string list)
            => new HashSet<int>((list ?? "").Split(new[] { ',' }, StringSplitOptions.RemoveEmptyEntries)
                .Select(s => int.Parse(s.Trim(), CultureInfo.InvariantCulture)));
    }
}
