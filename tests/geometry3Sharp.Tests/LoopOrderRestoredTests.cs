using System.Collections.Generic;
using System.IO;
using System.Linq;
using Microsoft.CodeAnalysis.CSharp;
using Microsoft.CodeAnalysis.CSharp.Syntax;
using Xunit;

namespace geometry3Sharp.Tests
{
    // #3893: the loop-order adversary and the serial switch belong to the thread, and xunit runs later tests on it. A test that
    // leaves one set changes the point ids that a later test compares between two serial computations.
    public class LoopOrderRestoredTests
    {
        [Fact]
        public void EveryMethodThatSetsALoopSwitch_SetsItBackInAFinally()
        {
            string root = Path.Combine(ExactCodeAnalyzerTests.RepoRoot(), "tests", "geometry3Sharp.Tests");
            var left = new List<string>();
            int seen = 0;
            foreach (string file in Directory.GetFiles(root, "*.cs", SearchOption.AllDirectories)) {
                string text = File.ReadAllText(file);
                // (parsing every file takes 6 s)
                if (!text.Contains("SerialOnThisThread") && !text.Contains("SerialOrderOnThisThread")) continue;
                var tree = CSharpSyntaxTree.ParseText(text);
                foreach (var method in tree.GetRoot().DescendantNodes().OfType<BaseMethodDeclarationSyntax>()) {
                    var writes = method.DescendantNodes().OfType<AssignmentExpressionSyntax>()
                        .Select(a => (a, name: a.Left.ToString().Split('.').Last()))
                        .Where(w => w.name == "SerialOrderOnThisThread" || (w.name == "SerialOnThisThread" && w.a.Right.ToString() == "true")).ToList();
                    foreach (string name in writes.Select(w => w.name).Distinct()) {
                        seen++;
                        bool restored = method.DescendantNodes().OfType<FinallyClauseSyntax>().Any(f => f.DescendantNodes().OfType<AssignmentExpressionSyntax>()
                            .Any(a => a.Left.ToString().Split('.').Last() == name && a.Right.ToString() != "true" && !(a.Right.ToString() != "0" && int.TryParse(a.Right.ToString(), out _))));
                        if (!restored) left.Add(Path.GetFileName(file) + ": " + method.ToString().Split('(')[0].Split(' ').Last() + " leaves " + name + " set");
                    }
                }
            }
            Assert.True(seen > 100, "the scan found " + seen);
            Assert.Empty(left);
        }
    }
}
