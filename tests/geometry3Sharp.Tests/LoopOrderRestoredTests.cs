using System;
using System.Collections.Generic;
using System.IO;
using System.Linq;
using System.Reflection;
using Microsoft.CodeAnalysis;
using Microsoft.CodeAnalysis.CSharp;
using Microsoft.CodeAnalysis.CSharp.Syntax;
using Xunit;

namespace geometry3Sharp.Tests
{
    // #3893, PR 3920: a test switch of the library (a mutable static, mostly per thread) that a test leaves set changes what a
    // later test on that thread computes. The source scan: a function (method, lambda or local function) that sets one sets it
    // back in a finally of its own, so it cannot stay on, also when the function runs on a worker thread. A method or
    // constructor (not a lambda: that may run on another thread) may instead leave it to the class's Dispose().
    public class LoopOrderRestoredTests
    {
        // "Type.Member" of every static of the library that can be assigned, from the assembly, so a new switch is covered; with its
        // default as text. Read from a copy of the library of its own: in the one the tests use, a test that runs at the same time
        // may have a process-wide switch set (MeshOffsetNearbyTests does, and this guard then took that value for the default)
        static readonly Lazy<Dictionary<string, string>> Defaults = new Lazy<Dictionary<string, string>>(() => {
            var copy = new System.Runtime.Loader.AssemblyLoadContext("switch defaults", isCollectible: true);
            try { return SwitchesOf(copy.LoadFromAssemblyPath(typeof(g3.DMesh3).Assembly.Location)); }
            finally { copy.Unload(); }
        });

        static Dictionary<string, string> Switches() => Defaults.Value;

        static Dictionary<string, string> SwitchesOf(Assembly library)
        {
            const BindingFlags all = BindingFlags.Static | BindingFlags.Public | BindingFlags.NonPublic | BindingFlags.DeclaredOnly;
            var names = new Dictionary<string, string>();
            string Text(Func<object> get) { try { return (Convert.ToString(get(), System.Globalization.CultureInfo.InvariantCulture) ?? "").ToLowerInvariant(); } catch (Exception) { return ""; } }
            foreach (Type type in library.GetTypes()) {
                if (type.Name.Contains('<')) continue;
                string owner = type.Name.Split('`')[0];
                foreach (FieldInfo f in type.GetFields(all))
                    if (!f.IsInitOnly && !f.IsLiteral && !f.Name.Contains('<'))
                        names[owner + "." + f.Name] = type.ContainsGenericParameters ? "" : Text(() => f.GetValue(null));
                foreach (PropertyInfo p in type.GetProperties(all))
                    if (p.SetMethod != null) names[owner + "." + p.Name] = type.ContainsGenericParameters || p.GetMethod == null ? "" : Text(() => p.GetValue(null));
            }
            return names;
        }

        static string Key(ExpressionSyntax left) =>
            left is MemberAccessExpressionSyntax m ? m.Expression.ToString().Split('.').Last().Split('<')[0] + "." + m.Name.Identifier.Text : null;

        // the default (also a constant named Default...), or in a finally also a saved value (a plain name); a chain a = b = x sets x
        static bool IsReset(ExpressionSyntax value, string now, bool saved)
        {
            while (value is AssignmentExpressionSyntax chain) value = chain.Right;
            return value.ToString() is "false" or "null" or "0" or "default" && now != "true" || value.ToString() == now || saved && value is IdentifierNameSyntax
                || value is MemberAccessExpressionSyntax m && m.Name.Identifier.Text.StartsWith("Default", StringComparison.Ordinal);
        }

        static bool IsFunction(SyntaxNode n) => n is BaseMethodDeclarationSyntax or LocalFunctionStatementSyntax or AnonymousFunctionExpressionSyntax or AccessorDeclarationSyntax;

        /// <summary> the writes of a source text that can leave a switch set </summary>
        static List<string> Left(string text, Dictionary<string, string> switches, ref int seen)
        {
            var left = new List<string>();
            var root = CSharpSyntaxTree.ParseText(text).GetRoot();
            foreach (var write in root.DescendantNodes().OfType<AssignmentExpressionSyntax>()) {
                string key = Key(write.Left);
                if (key == null || !switches.TryGetValue(key, out string now) || IsReset(write.Right, now, write.Ancestors().OfType<FinallyClauseSyntax>().Any())) continue;
                seen++;
                SyntaxNode function = write.Ancestors().FirstOrDefault(IsFunction);
                // (a write that the function makes on its caller's thread only: it compares the thread's id first; the caller resets)
                if (function == null || function.ToString().Contains("CurrentManagedThreadId")) continue;
                bool Resets(SyntaxNode n) => n.DescendantNodes().OfType<AssignmentExpressionSyntax>().Any(a => Key(a.Left) == key && IsReset(a.Right, now, true));
                bool restored = function.DescendantNodes().OfType<FinallyClauseSyntax>()
                        .Any(f => f.Ancestors().First(IsFunction) == function && Resets(f))
                    || function is BaseMethodDeclarationSyntax && function.Parent is TypeDeclarationSyntax type && type.BaseList?.ToString().Contains("IDisposable") == true
                        && type.Members.OfType<MethodDeclarationSyntax>().Any(m => m.Identifier.Text == "Dispose" && Resets(m));
                if (!restored) left.Add("line " + (write.GetLocation().GetLineSpan().StartLinePosition.Line + 1) + ": " + write);
            }
            return left;
        }

        [Fact]
        public void EveryFunctionThatSetsALibrarySwitch_SetsItBackInAFinally()
        {
            string root = Path.Combine(ExactCodeAnalyzerTests.RepoRoot(), "tests", "geometry3Sharp.Tests");
            Dictionary<string, string> switches = Switches();
            var names = switches.Keys.Select(s => s.Split('.')[1]).ToHashSet();
            var left = new List<string>();
            int seen = 0;
            foreach (string file in Directory.GetFiles(root, "*.cs", SearchOption.AllDirectories)) {
                string text = File.ReadAllText(file);
                // (parsing every file takes 6 s)
                // (the hooks for benchmarks may leave a probe switch on, one case per process; no test calls that one)
                if (!file.EndsWith("LoopOrderRestoredTests.cs")) Assert.DoesNotContain("MiteredOffsetHooks.SetProbeSwitches(", text);
                if (!names.Any(text.Contains) || Path.GetFileName(file) == "MiteredOffsetHooks.cs") continue;
                left.AddRange(Left(text, switches, ref seen).Select(l => Path.GetFileName(file) + " " + l));
            }
            Assert.True(seen > 300, "the scan found " + seen);
            Assert.True(left.Count == 0, left.Count + " writes leave a switch set:\n" + string.Join("\n", left));
        }

        [Fact]
        public void TheDefaultsAreNotThoseOfTheRunningTests()
        {
            bool was = g3.MeshIOUtil.ForceExactDecimal;
            try {
                g3.MeshIOUtil.ForceExactDecimal = true;         // (the same output either way, so tests that run now are not disturbed)
                Assert.Equal("false", Switches()["MeshIOUtil.ForceExactDecimal"]);
            } finally { g3.MeshIOUtil.ForceExactDecimal = was; }
        }

        [Theory]
        [InlineData("void T() { gParallel.SerialOnThisThread = true; Run(); gParallel.SerialOnThisThread = false; }", 1)]          // no finally
        [InlineData("void T() { o.CancelF = () => { DualContouring.SkipResolveForTests = true; return false; }; try { o.Compute(); } finally { DualContouring.SkipResolveForTests = false; } }", 1)]     // on any thread
        [InlineData("void T() { try { gParallel.ForEach(r, i => { gParallel.SerialOnThisThread = true; }); } finally { gParallel.SerialOnThisThread = false; } }", 1)]
        [InlineData("void T() { try { foreach (int seed in s) gParallel.SerialOrderOnThisThread = seed; } finally { gParallel.SerialOnThisThread = false; } }", 1)]   // 3914's leak
        [InlineData("void T() { int was = gParallel.SerialOrderOnThisThread; try { gParallel.SerialOrderOnThisThread = 1; } finally { gParallel.SerialOrderOnThisThread = was; } }", 0)]
        [InlineData("void T() { MeshOffset.StopFailed = false; Run(); }", 1)]        // on by default: off is the change
        [InlineData("void T() { try { Run(); } finally { gParallel.SerialOnThisThread = true; } }", 1)]
        [InlineData("C() { gParallel.SerialOnThisThread = true; } public void Dispose() { gParallel.SerialOnThisThread = false; }", 1)]   // nothing calls this Dispose
        [InlineData("C() { gParallel.SerialOnThisThread = true; } public void Dispose() { gParallel.SerialOnThisThread = false; }", 0, " : IDisposable")]
        [InlineData("void T() { o.CancelF = () => { gParallel.SerialOnThisThread = true; return false; }; } public void Dispose() { gParallel.SerialOnThisThread = false; }", 1)]
        [InlineData("void T() { try { MeshOffset.PreferSparseNodes = 1; } finally { MeshOffset.PreferSparseNodes = 0; } }", 0)]
        [InlineData("void T() { try { gParallel.SerialOrderOnThisThread = 7; Run(); } finally { gParallel.SerialOrderOnThisThread = 0; } }", 0)]
        [InlineData("void T() { gParallel.ForEach(r, i => { gParallel.SerialOnThisThread = true; try { Run(i); } finally { gParallel.SerialOnThisThread = false; } }); }", 0)]
        public void TheScanSeesALeak(string method, int leaks, string bases = "")
        {
            int seen = 0;
            Assert.Equal(leaks, Left("class C" + bases + " { " + method + " }", Switches(), ref seen).Count);
        }
    }
}
