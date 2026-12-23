using System;
using System.IO;
using System.Text.RegularExpressions;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// The repository pins the .NET SDK to 10.0.x (global.json). The hosted Windows runners carry SDK 11.0.100 next to 10.0.404
    /// since image win25-vs2026 20261129.326 (about 2026-12-04), and without a pin every `dotnet` call there took the newest SDK:
    /// the CI gates ran on a toolchain they were not measured with. A .NET 11 leg (#2261) chooses its SDK in its own job.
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

        /// <summary> the .NET 11 leg of ci.yml (job net11, #2261) sets G3_EXPECT_RUNTIME_MAJOR=11: the net10.0 test assembly must
        /// really run on that runtime (DOTNET_ROLL_FORWARD=LatestMajor), not on a .NET 10 the image also has. Elsewhere unset: no check </summary>
        [Fact]
        public void TestRuntime_IsTheExpectedMajor_WhenTheLegSaysSo()
        {
            string expected = Environment.GetEnvironmentVariable("G3_EXPECT_RUNTIME_MAJOR");
            if (string.IsNullOrEmpty(expected))
                return;
            Assert.Equal(expected, Environment.Version.Major.ToString(System.Globalization.CultureInfo.InvariantCulture));
        }

        [Fact]
        public void GlobalJson_PrefersSdk10_AndRollsForwardOnlyWithoutIt()
        {
            // (the .NET 11 leg of ci.yml removes the pin on purpose and says so with G3_EXPECT_RUNTIME_MAJOR=11)
            string leg = Environment.GetEnvironmentVariable("G3_EXPECT_RUNTIME_MAJOR");
            if (string.IsNullOrEmpty(leg) == false && leg != "10")
                return;
            string root = RepoRoot();
            Assert.NotNull(root);
            string path = Path.Combine(root, "global.json");
            Assert.True(File.Exists(path), "global.json is missing: CI would build with whatever SDK the runner image has newest");
            string text = File.ReadAllText(path);
            Match version = Regex.Match(text, "\"version\"\\s*:\\s*\"(\\d+)\\.(\\d+)\\.(\\d+)\"");
            Assert.True(version.Success, "global.json has no sdk.version");
            Assert.Equal("10", version.Groups[1].Value);
            Assert.Equal("0", version.Groups[2].Value);
            // major: an installed 10.0 SDK wins (the lowest feature band at or above the version), a newer major (the .NET 11 SDK)
            // only where there is none (latestMajor would take 11 on the runner images, #2346; latestFeature fails with only 11).
            Assert.Matches("\"rollForward\"\\s*:\\s*\"major\"", text);
            Assert.DoesNotMatch("\"allowPrerelease\"\\s*:\\s*true", text);
        }

        /// <summary> with only the .NET 11 SDK there is no .NET 10 runtime: without RollForward the net10.0 tests and tools do not start </summary>
        [Fact]
        public void DirectoryBuildProps_LetsNet10Apps_RunOnANewerRuntime()
        {
            string root = RepoRoot();
            Assert.NotNull(root);
            string path = Path.Combine(root, "Directory.Build.props");
            Assert.True(File.Exists(path), "Directory.Build.props is missing");
            Assert.Contains("<RollForward>Major</RollForward>", File.ReadAllText(path));
        }
    }
}
