using System;
using System.IO;
using System.Text.RegularExpressions;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// The repository pins the .NET SDK to 10.0.x (global.json). The hosted Windows runners carry SDK 11.0.100 next to 10.0.404
    /// since image win25-vs2026 20261129.326 (about 2026-12-04), and without a pin every `dotnet` call there took the newest SDK:
    /// the CI gates ran on a toolchain they were not measured with (#2341's net48 benchmark build failed with NETSDK1005 under
    /// SDK 11). A .NET 11 leg (#2261) chooses its SDK in its own job.
    /// </summary>
    public class ToolchainPinTests
    {
        // (its own lookup: ExactCodeAnalyzerTests is net10.0 only, and this test runs on net48 too)
        static string RepoRoot()
        {
            for (var d = new DirectoryInfo(AppContext.BaseDirectory); d != null; d = d.Parent)
                if (File.Exists(Path.Combine(d.FullName, "BannedSymbols.txt")) && File.Exists(Path.Combine(d.FullName, "CLAUDE.md")))
                    return d.FullName;
            return null;
        }

        [Fact]
        public void GlobalJson_PinsSdk10_WithLatestFeatureRollForward()
        {
            string root = RepoRoot();
            Assert.NotNull(root);
            string path = Path.Combine(root, "global.json");
            Assert.True(File.Exists(path), "global.json is missing: CI would build with whatever SDK the runner image has newest");
            string text = File.ReadAllText(path);
            Match version = Regex.Match(text, "\"version\"\\s*:\\s*\"(\\d+)\\.(\\d+)\\.(\\d+)\"");
            Assert.True(version.Success, "global.json has no sdk.version");
            Assert.Equal("10", version.Groups[1].Value);
            Assert.Equal("0", version.Groups[2].Value);
            // latestFeature: any 10.0.x feature band and patch at or above the version, never 11 (latestMajor) and no failure on a newer 10.0 band (disable / patch)
            Assert.Matches("\"rollForward\"\\s*:\\s*\"latestFeature\"", text);
            Assert.DoesNotMatch("\"allowPrerelease\"\\s*:\\s*true", text);
        }
    }
}
