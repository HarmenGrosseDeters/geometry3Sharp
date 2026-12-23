using System;
using System.Collections.Generic;
using System.IO;
using System.Linq;
using System.Text.RegularExpressions;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Every assertion on wall time runs alone: it stands in a class of a collection that does not run beside others (WallClockCollection).
    /// The check reads the test sources. It sees an assertion (or an `if` that fails the test) on a clock or on a value taken from one in the
    /// same test, a Wait or Join with a deadline of less than a minute in such a condition, and the phase sums of MeshRobustRepair. It does not see a time that a
    /// helper returns or another method stores, nor a time budget of the library followed by an assertion on the status.
    /// </summary>
    public class WallClockGuardTests
    {
        [Fact]
        public void AssertionsOnWallTime_StandInASerialCollection()
        {
            string tests = Path.Combine(RepoRoot(), "tests");
            var files = new[] { "geometry3Sharp.Tests", "g3cli.Tests" }
                .SelectMany(p => Directory.EnumerateFiles(Path.Combine(tests, p), "*.cs", SearchOption.AllDirectories))
                .Where(f => !f.Split(Path.DirectorySeparatorChar).Any(d => d == "bin" || d == "obj")).ToArray();
            var sources = files.ToDictionary(f => f, File.ReadAllText);
            var serial = new HashSet<string>(sources.Values.SelectMany(s => Regex.Matches(s,
                @"CollectionDefinition\(([\w.""]+), *DisableParallelization *= *true").Cast<Match>().Select(m => Name(m.Groups[1].Value))));
            serial.Add(WallClockCollection.Name);

            var outside = sources.SelectMany(s => Outside(s.Value, serial).Select(line => Path.GetFileName(s.Key) + ":" + line)).ToList();
            Assert.True(outside.Count == 0, "assertions on wall time beside other tests (move the test into a nested class of WallClockCollection): "
                + string.Join(", ", outside));
        }

        static string RepoRoot()
        {
            for (var dir = new DirectoryInfo(AppContext.BaseDirectory); dir != null; dir = dir.Parent)
                if (File.Exists(Path.Combine(dir.FullName, "geometry3Sharp_netstandard.csproj")))
                    return dir.FullName;
            throw new InvalidOperationException("repository root not found above " + AppContext.BaseDirectory);
        }

        [Theory]
        [InlineData("Assert.True(sw.Elapsed.TotalSeconds < 1);")]
        [InlineData("double took = sw.Elapsed.TotalSeconds;\nAssert.True(\n    took < 1);")]
        [InlineData("var t = sw.ElapsedTicks;\nvar u = t * 2;\nAssert.True(u < 5);")]
        [InlineData("var all = new List<double>();\nall.Add(sw.Elapsed.TotalSeconds);\nAssert.True(all.Min() < 1);")]
        [InlineData("var t0 = DateTime.UtcNow;\nAssert.True((DateTime.UtcNow - t0).TotalSeconds < 1);")]
        [InlineData("Assert.Equal(0, Environment.TickCount64 - start);")]
        [InlineData("Assert.True(task.Wait(TimeSpan.FromSeconds(2)));")]
        [InlineData("Assert.True(thread.Join(10000), \"hangs\");")]
        [InlineData("if (!done.WaitOne(5000))\n    Assert.Fail(\"hangs\");")]
        [InlineData("AssertPhasesAddUp(rr, total, Again);")]
        public void TheCheck_SeesAnAssertionBesideOtherTests_AndAcceptsOneInTheCollection(string body)
        {
            string beside = "public class A\n{\n    [Fact]\n    public void T()\n    {\n        " + body.Replace("\n", "\n        ") + "\n    }\n}\n";
            var serial = new HashSet<string> { WallClockCollection.Name };
            Assert.Single(Outside(beside, serial));
            Assert.Empty(Outside("[Collection(WallClockCollection.Name)]\n" + beside, serial));
        }

        static string Name(string argument) => argument == "Name" || argument.EndsWith("WallClockCollection.Name", StringComparison.Ordinal)
            ? WallClockCollection.Name : argument.Trim('"');

        // what reads a clock, and what waits with a deadline
        const string Clock = @"(\.Elapsed(Milliseconds|Ticks)?\b|\b(GetTimestamp|GetElapsedTime|TickCount\w*|UtcNow|DateTime\.Now|TotalProcessorTime)\b)";
        // (a deadline of less than a minute; a longer one only stops a hang)
        const string Deadline = @"\.(Wait|Join|WaitOne)\(\s*(TimeSpan\.FromSeconds\(\s*[1-5]?\d\s*\)|TimeSpan\.FromMilliseconds\(\s*\d+\s*\)|[1-9]\d{0,3}|[1-5]\d{4})\s*\)";

        /// <summary> the 1-based lines of the assertions on wall time that are not in a class of a serial collection </summary>
        static List<int> Outside(string source, HashSet<string> serial)
        {
            var result = new List<int>();
            if (!Regex.IsMatch(source, Clock + "|" + Deadline + @"|AssertPhasesAddUp\("))
                return result;      // (nothing to see; the patterns over every test file would take longer than a test may)
            // strings and comments blanked, the line breaks kept: a message or a sample asserts nothing
            string code = Regex.Replace(source.Replace("\r\n", "\n"), @"//[^\n]*|/\*[\s\S]*?\*/|\$?@?""(?:[^""\\\n]|\\.)*""|'(?:[^'\\\n]|\\.)+'",
                m => m.Value.StartsWith("/", StringComparison.Ordinal) ? "" : "S" + new string('\n', m.Value.Count(c => c == '\n')));
            string[] lines = source.Replace("\r\n", "\n").Split('\n');      // (with the names of the collections)
            var tests = Regex.Matches(code, @"(?m)^\s*\[\w*(Fact|Theory)\b").Cast<Match>().Select(m => m.Index).ToList();
            tests.Insert(0, 0);
            tests.Add(code.Length);
            for (int k = 0; k + 1 < tests.Count; ++k) {
                string test = code.Substring(tests[k], tests[k + 1] - tests[k]);
                var timed = new HashSet<string>();      // (names are per test: "t" or "ms" mean something else in the next one)
                bool Reads(string s) => Regex.IsMatch(s, Clock) || timed.Any(n => Regex.IsMatch(s, @"(?<![\.\w])" + n + @"\b(?!\.Count\b)"));
                string[] statements = test.Split(';', '{', '}');
                for (int pass = 0; pass < 2; ++pass)    // (a second pass for a value that a loop carries back)
                    foreach (string statement in statements) {
                        Match m = Regex.Match(statement, @"(\w+)\s*(\[[^\]]*\])?\s*[-+*/]?=(?![=>])([\s\S]*)");
                        if (!m.Success) m = Regex.Match(statement, @"(\w+)()\.Add\(([\s\S]*)");
                        if (m.Success && Reads(m.Groups[3].Value))
                            timed.Add(m.Groups[1].Value);
                    }
                foreach (Match assert in Regex.Matches(test, @"\bAssert\.(True|False|InRange|Equal|NotEqual)\(|\bif\s*\(|AssertPhasesAddUp\(")) {
                    bool phases = assert.Value.StartsWith("AssertPhases", StringComparison.Ordinal);
                    if (phases) {
                        if (test.Substring(0, assert.Index).TrimEnd().EndsWith("void", StringComparison.Ordinal)) continue;
                    } else {
                        var arguments = Arguments(test, assert.Index + assert.Length);
                        bool condition = assert.Value.EndsWith("True(", StringComparison.Ordinal) || assert.Value.EndsWith("False(", StringComparison.Ordinal);
                        string judged = condition ? arguments.first : arguments.all;
                        if (!Reads(judged) && !Regex.IsMatch(judged, Deadline)) continue;
                        // (an `if` judges the time only where it fails the test)
                        if (assert.Value.StartsWith("if", StringComparison.Ordinal)
                            && !Regex.IsMatch(test.Substring(arguments.end), @"^\s*\)?\s*\{?\s*(Assert\.Fail|throw\b)")) continue;
                    }
                    int line = code.Take(tests[k] + assert.Index).Count(c => c == '\n');
                    if (!InSerialClass(lines, line, serial))
                        result.Add(line + 1);
                }
            }
            return result;
        }

        /// <summary> the first argument and all arguments of a call whose "(" ends before <paramref name="start"/>, and where it closes </summary>
        static (string first, string all, int end) Arguments(string code, int start)
        {
            int depth = 0, comma = -1, i = start;
            for (; i < code.Length; ++i) {
                char c = code[i];
                if (c == '(' || c == '[' || c == '{') ++depth;
                else if (c == ')' || c == ']' || c == '}') --depth;
                if (depth < 0) break;
                if (depth == 0 && c == ',' && comma < 0) comma = i;
            }
            return (code.Substring(start, (comma < 0 ? i : comma) - start), code.Substring(start, i - start), Math.Min(i + 1, code.Length));
        }

        static bool InSerialClass(string[] lines, int at, HashSet<string> serial)
        {
            int indent = lines[at].Length - lines[at].TrimStart().Length;
            for (int i = at; i >= 0; --i) {
                Match m = Regex.Match(lines[i], @"^( *)(\[.*\] *)?(public|internal)[\w ]* class \w+");
                if (!m.Success || m.Groups[1].Length >= indent)
                    continue;
                // the attributes of the class stand above it, with its doc comment
                for (int a = i; a >= 0 && (a == i || Regex.IsMatch(lines[a], @"^\s*(\[|//)")); --a) {
                    Match c = Regex.Match(lines[a], @"\bCollection\(([\w.""]+)\)");
                    if (c.Success && serial.Contains(Name(c.Groups[1].Value))) return true;
                }
                return false;
            }
            return false;
        }
    }
}
