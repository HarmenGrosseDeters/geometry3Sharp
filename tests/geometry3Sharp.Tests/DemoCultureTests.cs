using System;
using System.Globalization;
using System.Text.RegularExpressions;
using g3;
using G3Demos.Demos;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// The demo scripts print the lines that the browser check and the native host pin: the text must not depend on the machine's culture
    /// (a de-DE machine prints 1,5 for 1.5; eight pinned-line tests failed there). Each script runs under de-DE and must print the invariant line.
    /// </summary>
    [Collection("Culture")]
    public class DemoCultureTests
    {
        static string Mask(string s) => Regex.Replace(s, @"\b(ms|median|max|p95|avg)=\S+", "$1=#");

        static string Under(CultureInfo c, Func<string> run)
        {
            CultureInfo prev = CultureInfo.CurrentCulture;
            CultureInfo.CurrentCulture = c;
            try { return run(); } finally { CultureInfo.CurrentCulture = prev; }
        }

        static CultureInfo German()
        {
            var de = new CultureInfo("de-DE");
            Assert.Equal(",", de.NumberFormat.NumberDecimalSeparator);       // an invariant-globalization host has no German: the test then proves nothing
            return de;
        }

        static string Run(string demo, string json)
        {
            switch (demo) {
                case "tbm": return TunnelBoreScript.Run(json);
                case "geo": return GeologyScript.Run(json);
                case "stab": return StabilityScript.Run(json);
                case "nav": return NavScript.Run(json);
                case "challenge": return ChallengeScript.Run(json);
                case "tunnelshare": return ShareScript.Run(json);
                case "seedpit": return MineScript.RunSeed(json);
                case "mineexport": return MineScript.RunExport(json);
                case "game": return DigGameScript.Run(json);
                default: throw new ArgumentException(demo);
            }
        }

        [Theory]
        [InlineData("tbm", "{\"Rings\":2}")]
        [InlineData("geo", "{\"Seed\":7,\"Rings\":2}")]
        [InlineData("stab", "{\"Depth\":0.5}")]
        [InlineData("nav", "{\"Rings\":4}")]
        [InlineData("challenge", "{\"Seed\":3,\"Stop\":1}")]
        [InlineData("tunnelshare", "{\"Seed\":7,\"Digs\":2,\"Export\":false}")]
        [InlineData("seedpit", "{\"Seed\":42}")]
        [InlineData("game", "{\"Digs\":2}")]
        public void Scripts_PrintTheSameLine_UnderGerman(string demo, string json)
        {
            CultureInfo de = German();
            string expect = Mask(Under(CultureInfo.InvariantCulture, () => Run(demo, json)));
            Assert.Equal(expect, Mask(Under(de, () => Run(demo, json))));
        }

        [Fact]
        public void MineExportScript_PrintsTheSameLine_UnderGerman()
        {
            CultureInfo de = German();
            Assert.Equal(Mask(Under(CultureInfo.InvariantCulture, () => MineScript.RunExport("{\"Seed\":42}"))), Mask(Under(de, () => MineScript.RunExport("{\"Seed\":42}"))));
        }

        [Fact]
        public void ScriptClasses_AlsoRunUnderInvariantCulture_WhenCalledDirectly()
        {
            CultureInfo de = German();
            Assert.Equal(Mask(TunnelBoreScript.Run("{\"Rings\":2}")), Mask(Under(de, () => TunnelBoreScript.Run("{\"Rings\":2}"))));
            Assert.Equal(Mask(ShareScript.Run("{\"Seed\":7,\"Digs\":2}")), Mask(Under(de, () => ShareScript.Run("{\"Seed\":7,\"Digs\":2}"))));
        }

        [Fact]
        public void MineMessages_UseTheInvariantCulture()
        {
            CultureInfo de = German();
            string Msg() => new MineWorld(24, 24, 2, 8, 4, 20).Dump(new Vector3d(4, 4, 10), 2, 1, 1.5).Item2;
            string inv = Under(CultureInfo.InvariantCulture, Msg);
            Assert.Contains("heap needs", inv);
            Assert.Equal(inv, Under(de, Msg));
        }

        [Fact]
        public void TheCallersCulture_IsPutBack()
        {
            CultureInfo de = German();
            CultureInfo seen = null;
            Under(de, () => { TunnelBoreScript.Run("{\"Rings\":1}"); seen = CultureInfo.CurrentCulture; return ""; });
            Assert.Equal("de-DE", seen.Name);
        }

        [Fact]
        public void TheCallersCulture_IsPutBack_AlsoWhenTheScriptThrows()
        {
            CultureInfo prev = CultureInfo.CurrentCulture;
            CultureInfo de = German();
            Under(de, () => {
                Assert.ThrowsAny<Exception>(() => CultureScope.Invariant<string>(() => throw new InvalidOperationException()));
                Assert.Equal("de-DE", CultureInfo.CurrentCulture.Name);
                return "";
            });
            Assert.Equal(prev.Name, CultureInfo.CurrentCulture.Name);
        }
    }
}
