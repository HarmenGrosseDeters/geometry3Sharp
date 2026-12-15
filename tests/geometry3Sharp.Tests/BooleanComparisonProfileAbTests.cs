using System;
using System.Collections.Generic;
using System.IO;
using System.Linq;
using System.Reflection;
using System.Text.Json;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// The C# side of the in-process A/B of benchmarks/BooleanComparison/Profile.cs (`profile --ab &lt;switch&gt;`, workflow benchmark-ab.yml, #2529 item 3):
    /// one row per side with its own times and hash, every side run `repeat` times, in alternating order (AB, BA, AB, ...). tools/test_benchmark_ab.py
    /// builds these rows by hand; here the rows come from the benchmark code itself, on a procedural case (grid of cubes, no files).
    /// The console is process-wide: the tests of this class run one after the other (one collection) and read only their own JSON lines.
    /// </summary>
    [Collection("ConsoleOut")]
    public class BooleanComparisonProfileAbTests
    {
        static List<Dictionary<string, JsonElement>> RunProfile(params string[] args)
        {
            var saved = Console.Out;
            var text = new StringWriter();
            Console.SetOut(text);
            try { Assert.Equal(0, Profile.Run(args)); }
            finally { Console.SetOut(saved); }
            return text.ToString().Split('\n').Select(l => l.Trim()).Where(l => l.StartsWith("{"))
                .Select(l => JsonSerializer.Deserialize<Dictionary<string, JsonElement>>(l)).ToList();
        }

        [Fact]
        public void OneRowPerSide_EveryRepeatRun_SameCaseAndHashWhereTheLeverDoesNotChangeTheResult()
        {
            // "footprint" (CrossingFootprint) drops candidates the exact classification would drop anyway: the same result on both sides
            var rows = RunProfile("--ab", "footprint", "--repeat", "4", "grid:2");
            Assert.Equal(2, rows.Count);
            Assert.Equal(new[] { "A", "B" }, rows.Select(r => r["side"].GetString()).ToArray());
            Assert.All(rows, r => {
                Assert.Equal("grid:2", r["case"].GetString());
                Assert.Equal("footprint", r["ab"].GetString());
                Assert.Equal(4, r["ms"].GetArrayLength());           // every side ran `repeat` times
                Assert.True(r["ok"].GetBoolean());
                Assert.True(r["deterministic"].GetBoolean());
            });
            Assert.Equal(rows[0]["op"].GetString(), rows[1]["op"].GetString());
            Assert.Equal(rows[0]["hash"].GetString(), rows[1]["hash"].GetString());
            Assert.NotEqual("", rows[0]["hash"].GetString());
        }

        [Fact]
        public void TheSidesAlternate_AB_BA_AB_BA_AfterTheWarmUp()
        {
            var order = new List<bool>();        // the `on` flag of each run: false = side A, true = side B
            var table = (Dictionary<string, Action<ExactMeshBoolean, bool>>)typeof(Profile)
                .GetField("AbSwitches", BindingFlags.NonPublic | BindingFlags.Static).GetValue(null);
            table["probe"] = (b, on) => order.Add(on);
            try {
                var rows = RunProfile("--ab", "probe", "--repeat", "4", "grid:2");
                Assert.Equal(2, rows.Count);
                // (the warm-up sets the lever for both sides first; the timed runs are the last 8 calls)
                Assert.True(order.Count >= 8, "calls: " + order.Count);
                Assert.Equal(new[] { false, true, true, false, false, true, true, false }, order.Skip(order.Count - 8).ToArray());
            } finally {
                table.Remove("probe");
            }
        }
    }
}
