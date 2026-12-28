"""Unit tests of tools/linux_split.py and of the jobs of ci.yml that use it
(python3 -m unittest discover -s tools -p 'test_linux_split.py')."""

import os
import re
import subprocess
import sys
import unittest
from xml.sax.saxutils import unescape

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import ci_scope as c  # noqa: E402
import linux_split as ls  # noqa: E402
import net48_split  # noqa: E402

ROOT = c.ROOT


def passes(expression, name):
    """the dotnet test filter semantics of `~`, `!~`, `|`, `&` and brackets on a FullyQualifiedName (Category terms count as true)"""
    tokens = re.findall(r"\(|\)|\||&|[^()|&]+", expression)

    def term(i):
        if tokens[i] == "(":
            value, i = either(i + 1)
            return value, i + 1
        t = tokens[i]
        if t.startswith("Category"):
            return True, i + 1
        if "!~" in t:
            return t.split("!~")[1] not in name, i + 1
        return t.split("~")[1] in name, i + 1

    def both(i):
        value, i = term(i)
        while i < len(tokens) and tokens[i] == "&":
            other, i = term(i + 1)
            value = value and other
        return value, i

    def either(i):
        value, i = both(i)
        while i < len(tokens) and tokens[i] == "|":
            other, i = both(i + 1)
            value = value or other
        return value, i

    return either(0)[0]


class Split(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.names = net48_split.classes()
        cls.bins = ls.bins(cls.names)
        cls.filters = [ls.leg_filter(cls.bins, i) for i in range(len(cls.bins))]

    def legs_of(self, full_name):
        return [i for i, f in enumerate(self.filters) if passes(f, full_name)]

    def test_every_class_runs_in_exactly_one_job(self):
        self.assertGreater(len(self.names), 500)
        self.assertEqual(ls.JOBS, len(self.bins))
        for i, names in enumerate(self.bins):
            for n in names:
                self.assertEqual([i], self.legs_of(f"geometry3Sharp.Tests.{n}.Method"), n)

    def test_a_class_the_script_does_not_find_runs_in_the_last_job_only(self):
        for name in ("geometry3Sharp.Tests.NotThereYetTests.M", "NoNamespaceTests.M"):
            self.assertEqual([ls.JOBS - 1], self.legs_of(name), name)

    def test_the_jobs_are_balanced_on_the_measured_times(self):
        times = net48_split.load_times(ls.TIMES)
        loads = [sum(times.get(n, net48_split.DEFAULT) for n in b) for b in self.bins]
        self.assertLess(max(loads), 1.05 * sum(loads) / len(loads), loads)

    def test_without_nightly_and_without_slow_only_on_request(self):
        for i, f in enumerate(self.filters):
            self.assertTrue(f.endswith("&Category!=Nightly"), f[-60:])
            self.assertTrue(ls.leg_filter(self.bins, i, True).endswith("&Category!=Nightly&Category!=Slow"))

    def test_cli(self):
        tool = os.path.join(ROOT, "tools", "linux_split.py")
        run = lambda *a: subprocess.run([sys.executable, tool, *a], capture_output=True, text=True)
        out = run("settings", "--leg", f"2/{ls.JOBS}").stdout
        self.assertEqual(self.filters[1], unescape(re.search(r"<TestCaseFilter>(.*)</TestCaseFilter>", out).group(1)))
        self.assertIn("<TreatNoTestsAsError>true</TreatNoTestsAsError>", out)
        # (a matrix of another size than the split would leave tests out)
        self.assertNotEqual(0, run("settings", "--leg", f"1/{ls.JOBS - 1}").returncode)


class Workflow(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        with open(os.path.join(ROOT, ".github", "workflows", "ci.yml"), encoding="utf-8") as f:
            cls.text = f.read()

    def job(self, name):
        return re.search(r"\n  %s:\n(.*?)(?=\n  [a-z0-9-]+:\n|\Z)" % name, self.text, re.S).group(1)

    def test_the_matrix_has_every_job_of_the_split(self):
        legs = re.findall(r"- name: (linux[a-z-]*)\n\s+shard: (\w)\n\s+leg: (\d+/\d+)", self.job("linux"))
        letters = "abcdefghij"[:ls.JOBS]
        self.assertEqual([("linux" if i == 0 else "linux-" + x, x, f"{i + 1}/{ls.JOBS}") for i, x in enumerate(letters)], legs)
        rule = self.job("time-rule")
        self.assertIn("for shard in %s; do" % " ".join(letters), rule)
        self.assertEqual(2, rule.count("full/net10-{%s}.trx" % ",".join(letters)) + rule.count("pattern: full-run-trx-*") - 1)

    def test_the_legs_run_the_split_and_nothing_else(self):
        steps = self.job("linux").split("    steps:\n")[1]
        test = steps.split("- name: Test (net10.0)")[1].split("\n      - ")[0]
        self.assertIn('python3 tools/linux_split.py settings --leg "${{ matrix.leg }}" "${slow[@]}" > shard.runsettings', test)
        self.assertIn("--settings shard.runsettings", test)
        self.assertEqual(1, steps.count("dotnet test"))

    def test_a_reused_tree_skips_the_test_legs_and_the_time_rule_reads_the_other_run(self):
        for job, names in (("linux", ("Build", "Test (net10.0)")),
                           ("windows-net10", ("Build the library and the tests", "Which tests", "Test the platform-sensitive set"))):
            for name in names:
                step = self.job(job).split("- name: " + name)[1].split("\n      - ")[0]
                self.assertIn("needs.scope.outputs.reused == ''", step, (job, name))
        self.assertIn("reused: ${{ steps.full.outputs.reused }}", self.job("scope"))
        rule = self.job("time-rule")
        self.assertIn("run-id: ${{ needs.scope.outputs.reused }}", rule)
        self.assertIn("actions: read", rule)
        # (a PR run uploads its trx, or a later batch of the same tree has none to read)
        upload = self.job("linux").split("- uses: actions/upload-artifact@v4")[1]
        self.assertNotIn("pull_request", upload)

    def test_the_manual_windows_run_takes_every_leg_of_the_split(self):
        with open(os.path.join(ROOT, ".github", "workflows", "windows-full.yml"), encoding="utf-8") as f:
            text = f.read()
        letters = "abcdefghij"[:ls.JOBS]
        self.assertEqual([(x, f"{i + 1}/{ls.JOBS}") for i, x in enumerate(letters)], re.findall(r"- shard: (\w)\n\s+leg: (\d+/\d+)", text))
        self.assertIn('python tools/linux_split.py settings --leg "${{ matrix.leg }}" | tr -d \'\\r\' > shard.runsettings', text)
        self.assertIn('[ "${#trx[@]}" -eq %d ]' % ls.JOBS, text)

    def test_no_workflow_calls_an_option_that_ci_scope_does_not_have(self):
        # (review of PR 4468: windows-full.yml still called --linux)
        with open(os.path.join(ROOT, "tools", "ci_scope.py"), encoding="utf-8") as f:
            known = set(re.findall(r'"(--[a-z0-9-]+)"', f.read()))
        directory = os.path.join(ROOT, ".github", "workflows")
        for name in os.listdir(directory):
            with open(os.path.join(directory, name), encoding="utf-8") as f:
                for line in f:
                    called = re.search(r"tools/ci_scope\.py(.*?)(?:[|<>;#]|$)", line)
                    if called and not line.lstrip().startswith("#"):
                        for option in re.findall(r"(?<![\w-])--[a-z0-9-]+", called.group(1)):
                            self.assertIn(option, known, f"{name}: {line.strip()}")

    def test_determinism_checks_are_a_job_beside_the_traces(self):
        with open(os.path.join(ROOT, ".github", "workflows", "determinism.yml"), encoding="utf-8") as f:
            text = f.read()
        job = lambda n: re.search(r"\n  %s:\n(.*?)(?=\n  [a-z0-9-]+:\n|\n  # |\Z)" % n, text, re.S).group(1)
        self.assertIn("name: traces-linux", job("linux"))
        for step in ("Schedule adversary", "Static reachability", "Cost of the correctly rounded CoreMath"):
            self.assertIn("- name: " + step, job("linux-checks"))
            self.assertNotIn("- name: " + step, job("linux"))
        self.assertIn("'full-ci'", job("linux-checks"))


if __name__ == "__main__":
    unittest.main()
