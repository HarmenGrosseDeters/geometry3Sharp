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
    /// The check reads the test sources, so it sees an assertion on Elapsed, or on a value taken from it or from GetTimestamp in the same
    /// test, and the phase sums of MeshRobustRepair. A time that reaches an assertion through a helper's return value is not seen.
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

        [Fact]
        public void TheCheck_SeesAnAssertionBesideOtherTests_AndAcceptsOneInTheCollection()
        {
            string beside = "    public class A\n    {\n        [Fact]\n        public void T()\n        {\n            var sw = Stopwatch.StartNew();\n"
                + "            double took = sw.Elapsed.TotalSeconds;\n            Assert.True(took < 1, \"took \" + took);\n        }\n    }\n";
            string alone = beside.Replace("    public class A\n", "    [Collection(WallClockCollection.Name)]\n    public class A\n");
            var serial = new HashSet<string> { WallClockCollection.Name };
            Assert.Equal(new[] { 8 }, Outside(beside, serial));
            Assert.Empty(Outside(alone, serial));
        }

        static string Name(string argument) => argument == "Name" || argument.EndsWith("WallClockCollection.Name", StringComparison.Ordinal)
            ? WallClockCollection.Name : argument.Trim('"');

        /// <summary> the 1-based lines of the assertions on wall time that are not in a class of a serial collection </summary>
        static List<int> Outside(string source, HashSet<string> serial)
        {
            var result = new List<int>();
            if (!source.Contains("Elapsed") && !source.Contains("GetTimestamp") && !source.Contains("AssertPhasesAddUp("))
                return result;      // (nothing to see; the line patterns over every test file would take longer than a test may)
            string[] lines = source.Replace("\r\n", "\n").Split('\n');
            var timed = new HashSet<string>();
            for (int i = 0; i < lines.Length; ++i) {
                if (!lines[i].Contains("Elapsed") && !lines[i].Contains("GetTimestamp") && !lines[i].Contains("Assert") && !lines[i].Contains("["))
                    continue;
                string line = Regex.Replace(lines[i], @"\$?""(?:[^""\\]|\\.)*""", "S");      // (a message or a sample asserts nothing)
                if (Regex.IsMatch(line, @"^\s*\[\w*(Fact|Theory)\b"))
                    timed.Clear();      // (names are per test: "t" or "ms" mean something else in the next one)
                if (line.Contains("Elapsed") || line.Contains("GetTimestamp"))
                    foreach (Match m in Regex.Matches(line, @"(\w+)(\[[^\]]*\])?\s*=(?!=)[^;]*(\bElapsed|GetTimestamp\(\))"))
                        timed.Add(m.Groups[1].Value);
                Match assert = Regex.Match(line, @"\bAssert\.(True|False|InRange)\(");
                bool phases = line.Contains("AssertPhasesAddUp(") && !line.Contains("void AssertPhasesAddUp(");
                if (!assert.Success && !phases)
                    continue;
                if (assert.Success && !phases) {
                    string condition = FirstArgument(line.Substring(assert.Index + assert.Length));
                    if (!condition.Contains("Elapsed") && !timed.Any(n => Regex.IsMatch(condition, @"\b" + n + @"\b")))
                        continue;
                }
                if (!InSerialClass(lines, i, serial))
                    result.Add(i + 1);
            }
            return result;
        }

        static string FirstArgument(string rest)
        {
            int depth = 0;
            for (int i = 0; i < rest.Length; ++i) {
                char c = rest[i];
                if (c == '(' || c == '[') ++depth;
                else if (c == ')' || c == ']') --depth;
                if (depth < 0 || (depth == 0 && c == ',')) return rest.Substring(0, i);
            }
            return rest;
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
