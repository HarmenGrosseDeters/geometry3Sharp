using System;
using System.Collections.Generic;
using System.Collections.Immutable;
using System.IO;
using System.Linq;
using G3ExactCodeAnalyzers;
using Microsoft.CodeAnalysis;
using Microsoft.CodeAnalysis.Diagnostics;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// G3E0005 (#2237): a Dictionary, HashSet or ConcurrentDictionary of long / ulong keys needs an IEqualityComparer, or the
    /// member (or its type) is marked [LongKeyDefaultHash("reason")]. The analyzer, its opt-out and the configuration that switches
    /// it on for the library directories (.editorconfig).
    /// </summary>
    public class LongKeyHashAnalyzerTests
    {
        // the attribute is internal to the library; the analyzer matches it by its full name
        const string Attr = "namespace g3 { [System.AttributeUsage(System.AttributeTargets.All)] internal sealed class LongKeyDefaultHashAttribute : System.Attribute { public LongKeyDefaultHashAttribute(string reason) { } } }";

        // (the shared comparer of the library, EdgeKeyComparer, is internal)
        const string Comparer = "sealed class K : IEqualityComparer<long> { public static readonly K I = new K(); public bool Equals(long a, long b) { return a == b; } public int GetHashCode(long a) { return (int)a; } }";

        static List<Diagnostic> Analyze(string source)
        {
            var c = ExactCodeAnalyzerTests.Compile("using g3; using System.Collections.Generic; using System.Collections.Concurrent; " + Attr + " " + Comparer + " " + source);
            Assert.Empty(c.GetDiagnostics().Where(d => d.Severity == DiagnosticSeverity.Error));
            var analyzers = ImmutableArray.Create<DiagnosticAnalyzer>(new LongKeyHashAnalyzer());
            return c.WithAnalyzers(analyzers).GetAnalyzerDiagnosticsAsync().Result.Where(d => d.Id == "G3E0005").ToList();
        }

        static List<Diagnostic> Member(string member)
        {
            return Analyze("static class C { " + member + " }");
        }

        [Theory]
        [InlineData("static object M() { return new HashSet<long>(); }")]
        [InlineData("static object M() { return new Dictionary<long, int>(); }")]
        [InlineData("static object M() { return new ConcurrentDictionary<long, double>(); }")]
        [InlineData("static object M() { return new HashSet<ulong>(); }")]
        [InlineData("static object M() { return new Dictionary<ulong, List<int>>(); }")]
        // a capacity or a source collection is no comparer
        [InlineData("static object M() { return new Dictionary<long, int>(100); }")]
        [InlineData("static object M() { return new HashSet<long>(100); }")]
        [InlineData("static object M(long[] a) { return new HashSet<long>(a); }")]
        [InlineData("static object M(Dictionary<long, int> d) { return new Dictionary<long, int>(d); }")]
        // initializers, fields, target typed new
        [InlineData("static object M() { return new Dictionary<long, int> { { 1, 2 } }; }")]
        [InlineData("static readonly HashSet<long> F = new HashSet<long>();")]
        [InlineData("static HashSet<long> P { get; } = new();")]
        [InlineData("static object M() { HashSet<long> s = new(); return s; }")]
        // a null comparer is the default one
        [InlineData("static object M() { return new HashSet<long>((IEqualityComparer<long>)null); }")]
        [InlineData("static object M() { return new Dictionary<long, int>(10, null); }")]
        // inside a lambda and a local function
        [InlineData("static object M() { System.Func<object> f = () => new HashSet<long>(); return f; }")]
        [InlineData("static object M() { object L() => new HashSet<long>(); return L(); }")]
        public void BareLongKeyCollection_IsReported(string member)
        {
            Assert.Single(Member(member));
        }

        [Theory]
        [InlineData("static object M() { return new HashSet<long>(K.I); }")]
        [InlineData("static object M() { return new Dictionary<long, int>(K.I); }")]
        [InlineData("static object M() { return new Dictionary<long, int>(100, K.I); }")]
        [InlineData("static object M() { return new ConcurrentDictionary<long, double>(K.I); }")]
        [InlineData("static object M() { return new HashSet<long>(new long[2], K.I); }")]
        [InlineData("static object M() { return new Dictionary<long, int>(K.I) { { 1, 2 } }; }")]
        [InlineData("static object M(IEqualityComparer<long> c) { return new HashSet<long>(c); }")]
        [InlineData("static object M(IEqualityComparer<ulong> c) { return new HashSet<ulong>(c); }")]
        // other key types and other collections
        [InlineData("static object M() { return new HashSet<int>(); }")]
        [InlineData("static object M() { return new Dictionary<string, long>(); }")]
        [InlineData("static object M() { return new Dictionary<(int, int), int>(); }")]
        [InlineData("static object M() { return new List<long>(); }")]
        [InlineData("static object M() { return new SortedDictionary<long, int>(); }")]
        public void ComparerOrOtherKeys_AreAccepted(string member)
        {
            Assert.Empty(Member(member));
        }

        [Fact]
        public void EveryCreationIsReported_AndNothingElse()
        {
            var d = Member("static object M() { var a = new HashSet<long>(); var b = new Dictionary<long, int>(); var c = new HashSet<long>(K.I); return a; }");
            Assert.Equal(2, d.Count);
        }

        [Fact]
        public void AllowListedMember_IsAccepted()
        {
            Assert.Empty(Member("[LongKeyDefaultHash(\"counter keys\")] static object M() { return new HashSet<long>(); }"));
            Assert.Empty(Member("[LongKeyDefaultHash(\"counter keys\")] static readonly HashSet<long> F = new HashSet<long>();"));
        }

        [Fact]
        public void AllowListedType_CoversItsMembersAndNestedTypes()
        {
            Assert.Empty(Analyze("[LongKeyDefaultHash(\"r\")] class A { object M() { return new HashSet<long>(); } class B { object N() { return new HashSet<long>(); } } }"));
            Assert.Empty(Analyze("class A { [LongKeyDefaultHash(\"r\")] class B { object N() { System.Func<object> f = () => new HashSet<ulong>(); return f; } } }"));
        }

        [Fact]
        public void AllowList_CoversOnlyItsOwnMember()
        {
            var d = Member("[LongKeyDefaultHash(\"counter keys\")] static object M() { return new HashSet<long>(); } static object N() { return new HashSet<long>(); }");
            Assert.Single(d);
        }

        [Theory]
        [InlineData("[LongKeyDefaultHash(\"\")]")]
        [InlineData("[LongKeyDefaultHash(\"  \")]")]
        [InlineData("[LongKeyDefaultHash(null)]")]
        public void AllowList_NeedsAReason(string attribute)
        {
            var d = Member(attribute + " static object M() { return new HashSet<long>(); }");
            Assert.Single(d);
            Assert.Contains("needs a reason", d[0].GetMessage());
        }

        [Fact]
        public void Diagnostic_NamesTheTypeAndTheFix()
        {
            var d = Member("static object M() { return new Dictionary<long, int>(); }");
            string m = Assert.Single(d).GetMessage();
            Assert.Contains("Dictionary<long, int>", m);
            Assert.Contains("g3.EdgeKeyComparer", m);
            Assert.Contains("LongKeyDefaultHash", m);
        }

        [Fact]
        public void TheRealAttributeOfTheLibrary_IsAccepted()
        {
            // (the library's own attribute is internal; the analyzer finds it by name, so the name must be right)
            var t = typeof(g3.DMesh3).Assembly.GetType("g3.LongKeyDefaultHashAttribute");
            Assert.NotNull(t);
            Assert.Equal(LongKeyHashAnalyzer.AttributeName, t.FullName);
            Assert.Single(t.GetConstructors());
        }

        // the library directories (the csproj compiles every top level directory but these)
        static readonly string[] NotLibrary = { "tests", "benchmarks", "docs", "tools", "addons", "demos", "Properties", "obj", "bin" };

        [Fact]
        public void EditorConfig_SwitchesTheRuleOnForEveryLibraryDirectory()
        {
            string root = ExactCodeAnalyzerTests.RepoRoot();
            Assert.NotNull(root);
            string[] lines = File.ReadAllLines(Path.Combine(root, ".editorconfig"));
            int at = Array.FindIndex(lines, l => l.StartsWith("dotnet_diagnostic.G3E0005.severity = error", StringComparison.Ordinal));
            Assert.True(at > 0, "no G3E0005 = error line");
            string section = lines[at - 1];
            Assert.StartsWith("[{", section);
            Assert.Contains("/**.cs]", section);
            var listed = new HashSet<string>(section.Substring(2, section.IndexOf('}') - 2).Split(','));
            foreach (string dir in Directory.GetDirectories(root).Select(Path.GetFileName)) {
                if (NotLibrary.Contains(dir) || dir.StartsWith(".", StringComparison.Ordinal))
                    continue;
                bool hasCs = Directory.EnumerateFiles(Path.Combine(root, dir), "*.cs", SearchOption.AllDirectories).Any();
                if (hasCs)
                    Assert.True(listed.Contains(dir), "library directory '" + dir + "' is not in the G3E0005 section of .editorconfig");
            }
            foreach (string dir in listed)
                Assert.True(Directory.Exists(Path.Combine(root, dir)), "the G3E0005 section lists a directory that does not exist: " + dir);
            Assert.Contains(lines, l => l == "dotnet_diagnostic.G3E0005.severity = none");
        }
    }
}
