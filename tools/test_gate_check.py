import os
import subprocess
import unittest

import gate_check as g

HERE = os.path.dirname(os.path.abspath(__file__))
GATES = g.parse_gates("""
# comment
.github/workflows/** | workflows
tests/mutation/stryker-*.json | shard configs
tests/mutation/*.py | mutation scripts
CLAUDE.md | rules
**/CompatibilitySuppressions.xml | api breaks
tools/*.py | ci scripts
""")


class GlobTests(unittest.TestCase):
    def match(self, glob, path):
        return g.glob_to_regex(glob).match(path) is not None

    def test_star_stays_in_segment(self):
        self.assertTrue(self.match("tools/*.py", "tools/ci_scope.py"))
        self.assertFalse(self.match("tools/*.py", "tools/sub/x.py"))
        self.assertFalse(self.match("tools/*.py", "tools/x.pyc"))

    def test_double_star(self):
        self.assertTrue(self.match(".github/workflows/**", ".github/workflows/ci.yml"))
        self.assertTrue(self.match(".github/workflows/**", ".github/workflows/a/b.yml"))
        self.assertFalse(self.match(".github/workflows/**", ".github/workflowsx/ci.yml"))
        self.assertFalse(self.match(".github/workflows/**", ".github/other.yml"))

    def test_double_star_slash_matches_zero_directories(self):
        self.assertTrue(self.match("**/CompatibilitySuppressions.xml", "CompatibilitySuppressions.xml"))
        self.assertTrue(self.match("**/CompatibilitySuppressions.xml", "addons/x/CompatibilitySuppressions.xml"))
        self.assertFalse(self.match("**/CompatibilitySuppressions.xml", "addons/xCompatibilitySuppressions.xml"))

    def test_dot_is_literal_and_match_is_anchored(self):
        self.assertFalse(self.match("CLAUDE.md", "CLAUDEXmd"))
        self.assertFalse(self.match("CLAUDE.md", "docs/CLAUDE.md"))
        self.assertFalse(self.match("CLAUDE.md", "CLAUDE.md.bak"))
        self.assertTrue(self.match("tests/mutation/stryker-*.json", "tests/mutation/stryker-mesh-fixed.json"))

    def test_question_mark(self):
        self.assertTrue(self.match("a/?.txt", "a/b.txt"))
        self.assertFalse(self.match("a/?.txt", "a//.txt"))


class ParseTests(unittest.TestCase):
    def test_comments_and_blank_lines_are_skipped(self):
        self.assertEqual(len(GATES), 6)

    def test_malformed_lines_raise(self):
        for bad in ("no separator", "| reason only", "glob only |", "/abs | r", "../x | r", "# only comments\n"):
            with self.assertRaises(ValueError, msg=bad):
                g.parse_gates(bad)

    def test_real_list_parses_and_covers_the_required_files(self):
        with open(os.path.join(HERE, "gate_files.txt"), encoding="utf-8") as f:
            gates = g.parse_gates(f.read())
        required = [
            "tests/mutation/stryker-mesh-fixed.json", "tests/mutation/select_shards.py", ".github/workflows/ci.yml",
            ".github/workflows/nightly.yml", "BannedSymbols.txt", "core/ExactCodeAllowList.cs", "CompatibilitySuppressions.xml",
            ".editorconfig", "tests/geometry3Sharp.Tests/SLOW_BACKLOG.txt", "DeterministicApis.txt", "tools/ci_scope.py",
            "tools/new_tests_on_base.py", "tools/trx_durations.py", "tools/changed_line_coverage.py", "docs/REVIEW_CHECKLIST.md",
            "CLAUDE.md", "tools/analyzers/G3ExactCodeAnalyzers/ExactCodeAnalyzers.cs", "tools/gate_files.txt", "tools/gate_check.py",
        ]
        for path in required:
            self.assertEqual(len(g.find_hits(gates, [path])), 1, path)

    def test_real_list_does_not_flag_ordinary_files(self):
        with open(os.path.join(HERE, "gate_files.txt"), encoding="utf-8") as f:
            gates = g.parse_gates(f.read())
        for path in ["math/ExactPoint3.cs", "tests/geometry3Sharp.Tests/FooTests.cs", "docs/ROADMAP.md", "README.md",
                     "benchmarks/Foo/Program.cs"]:
            self.assertEqual(g.find_hits(gates, [path]), [], path)


class ListTests(unittest.TestCase):
    def test_no_glob_of_the_real_list_is_dead(self):
        try:
            files = subprocess.check_output(["git", "ls-files"], cwd=os.path.join(HERE, ".."), text=True).splitlines()
        except (OSError, subprocess.CalledProcessError):
            self.skipTest("not a git checkout")
        with open(os.path.join(HERE, "gate_files.txt"), encoding="utf-8") as f:
            gates = g.parse_gates(f.read())
        dead = [glob for glob, _, rx in gates if not any(rx.match(x) for x in files)]
        self.assertEqual(dead, [])

    def test_main_prints_the_gate_files_only(self):
        p = subprocess.run(["python3", os.path.join(HERE, "gate_check.py"), "math/Foo.cs", "CLAUDE.md"], capture_output=True, text=True)
        self.assertEqual(p.returncode, 0, p.stderr)
        self.assertIn("CLAUDE.md:", p.stdout)
        self.assertNotIn("math/Foo.cs", p.stdout)

    def test_no_workflow_uses_pull_request_target(self):
        wf = os.path.join(HERE, "..", ".github", "workflows")
        for name in os.listdir(wf):
            with open(os.path.join(wf, name), encoding="utf-8") as f:
                self.assertNotIn("pull_request_target", f.read(), name)


if __name__ == "__main__":
    unittest.main()
