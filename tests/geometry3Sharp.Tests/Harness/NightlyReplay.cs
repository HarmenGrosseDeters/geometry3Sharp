using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Runtime.CompilerServices;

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

        /// <summary>how many failure lines a nightly test prints: in a replay all, so that no wanted seed is cut off</summary>
        internal static int Shown => Active ? int.MaxValue : 10;

        /// <summary>whether the case of this seed runs. In a replay each wanted case is noted (test method and seed) in the file of
        /// G3_NIGHTLY_REPLAY_RAN, so that a seed counts as passing only if its case ran</summary>
        internal static bool Wants(int seed, [CallerMemberName] string test = null)
        {
            bool wants = Wants(Seeds, seed);
            if (wants && Active) Note(Environment.GetEnvironmentVariable(Variable + "_RAN"), test, seed);
            return wants;
        }

        internal static void Note(string path, string test, int seed)
        {
            Console.Error.WriteLine($"{Variable} is set: {test} runs seed {seed} only");
            if (string.IsNullOrEmpty(path)) return;
            lock (Seeds) File.AppendAllText(path, test + " " + seed.ToString(CultureInfo.InvariantCulture) + "\n");
        }

        internal static bool Wants(HashSet<int> seeds, int seed) => seeds.Count == 0 || seeds.Contains(seed);

        internal static HashSet<int> Parse(string list)
            => new HashSet<int>((list ?? "").Split(new[] { ',' }, StringSplitOptions.RemoveEmptyEntries)
                .Select(s => int.Parse(s.Trim(), CultureInfo.InvariantCulture)));
    }
}
