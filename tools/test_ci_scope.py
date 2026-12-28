"""Unit tests of tools/ci_scope.py (python3 -m unittest discover -s tools -p 'test_ci_scope.py')."""

import glob
import json
import os
import re
import subprocess
import sys
import tempfile
import unittest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import ci_scope as c  # noqa: E402

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


class CiWorkflow(unittest.TestCase):
    """Runner load (2026-11-13): the conditions of ci.yml that keep master and draft PRs cheap."""

    @classmethod
    def setUpClass(cls):
        with open(os.path.join(ROOT, ".github", "workflows", "ci.yml"), encoding="utf-8") as f:
            cls.text = f.read()

    def job(self, name):
        return re.search(r"\n  %s:\n(.*?)(?=\n  [a-z0-9-]+:\n|\Z)" % name, self.text, re.S).group(1)

    def test_quick_empty_filter_is_not_a_run_of_the_whole_suite(self):
        # a change with no test class (eg addons/ only) prints `filter=` and a newline; `[ -s filter.txt ]` is true for that lone newline, so
        # `dotnet test --filter ""` ran the whole suite in the quick job and timed out (PR #2771). The step must strip the newline
        step = re.search(r"- name: Which tests\n(.*?)\n      - name:", self.job("quick"), re.S).group(1)
        self.assertRegex(step, r"sed -n 's/\^filter=//p' which\.txt \| tr -d '\\n' > filter\.txt")
        self.assertIn("[ -s filter.txt ]", step)

    def test_master_runs_share_one_group_and_queue(self):
        # a group per SHA let every merge run to the end (20 runs piled up); cancelling master runs lost commits' results
        block = re.search(r"\nconcurrency:\n(.*?)\n\n", self.text, re.S).group(1)
        self.assertNotIn("github.sha", block)
        self.assertIn("github.event.pull_request.number || github.ref", block)
        self.assertIn("cancel-in-progress: ${{ github.event_name == 'pull_request' }}", block)

    def test_draft_gate_is_on_scope_and_everything_needs_it(self):
        header = self.job("scope").split("steps:")[0]
        self.assertRegex(header, r"(^|\n)    if: \(github.event_name != 'pull_request' \|\| github.event.pull_request.draft == false\) && ")
        # labeled starts the full stage (label full-ci, owner 2026-11-23); a labeled run of a ready PR is a complete run (scope runs,
        # so no job is skipped that ran before on the same head, except quick, which the full stage covers). No unlabeled: a run
        # without the label on a head that had a full run would replace its real checks by skipped ones
        self.assertRegex(self.text, r"pull_request:\n    types: \[opened, synchronize, reopened, ready_for_review, labeled, closed\]\n")
        self.assertNotIn("unlabeled", re.search(r"pull_request:\n    types: (.*)\n", self.text).group(1))
        names = re.findall(r"\n  ([a-z0-9-]+):\n(?:    [^\n]*\n|\s*#[^\n]*\n)*?    (?:runs-on|name|needs|if):", self.text.split("\njobs:\n")[1])
        self.assertGreaterEqual(len(set(names)), 5)
        for name in set(names) - {"scope"}:
            self.assertRegex(self.job(name).split("steps:")[0], r"needs: (scope|\[scope)", name)

    def gate(self, event_name, draft=False, action="synchronize", label=None, labels=()):
        header = self.job("scope").split("steps:")[0]
        expr = re.search(r"^    if: (.*)$", header, re.M).group(1)

        class Ns:
            pass

        g = Ns()
        g.event_name = event_name
        g.event = Ns()
        g.event.pull_request = Ns()
        g.event.pull_request.draft = draft
        g.event.action = action
        g.event.label = Ns()
        g.event.label.name = label
        g.event.pull_request.labels = list(labels) + ([label] if label else [])
        py = expr.replace("&&", " and ").replace("||", " or ").replace("false", "False").replace("!(", " not (")
        py = py.replace("github.event.pull_request.labels.*.name", "github.event.pull_request.labels")
        return bool(eval(py, {"github": g, "contains": lambda seq, x: x in seq}))

    def test_gate_event_matrix(self):
        for ev in ("push", "workflow_dispatch"):
            self.assertTrue(self.gate(ev, draft=False))
        self.assertTrue(self.gate("pull_request", draft=False))
        self.assertFalse(self.gate("pull_request", draft=True))
        # (review of #1469) label events: full-ci starts the full stage, bugfix re-runs it; any other label runs nothing
        self.assertTrue(self.gate("pull_request", action="labeled", label="full-ci"))
        self.assertTrue(self.gate("pull_request", action="labeled", label="bugfix", labels=["full-ci"]))
        # bugfix without full-ci starts nothing: the later full-ci event runs the full stage with it (one run, not two)
        self.assertFalse(self.gate("pull_request", action="labeled", label="bugfix"))
        for other in ("gate-change", "documentation"):
            self.assertFalse(self.gate("pull_request", action="labeled", label=other), other)

    def test_closing_a_pr_cancels_its_run_and_runs_nothing(self):
        # the closed event shares the PR's group, where a PR run cancels the one under way; scope (and so every job) is skipped
        self.assertFalse(self.gate("pull_request", action="closed", labels=["full-ci"]))
        group = re.search(r"\n  group: (.*)\n", self.text).group(1)
        self.assertNotIn("closed", group)
        self.assertIn("cancel-in-progress: ${{ github.event_name == 'pull_request' }}", self.text)

    def test_other_label_runs_do_not_cancel(self):
        # their run gets a group of its own (with its run id), so it cannot cancel the full matrix under way
        group = re.search(r"\n  group: (.*)\n", self.text).group(1)
        self.assertIn("github.event.action == 'labeled' && github.event.label.name != 'full-ci' && !(github.event.label.name == 'bugfix' "
                      "&& contains(github.event.pull_request.labels.*.name, 'full-ci')) && format('-label-{0}', github.run_id)", group)

    def test_skipped_runs_have_their_own_group(self):
        # the only skipped run is one of a draft; it must not cancel a real run of the PR (a ready PR run under way, then a draft push)
        group = re.search(r"\n  group: (.*)\n", self.text).group(1)
        self.assertIn("github.event.pull_request.draft && '-skipped'", group)

    def test_isolated_and_time_rule_run_on_master_dispatch_and_tags_only(self):
        # (owner 2026-12-08, CI audit item 1) not on any pull request: the full-ci status counts them as skipped
        for name in ("isolated", "time-rule"):
            h = self.job(name).split("steps:")[0]
            self.assertIn("github.event_name != 'pull_request'", h, name)
            self.assertNotIn("draft", h, name)

    def test_windows_jobs_skip_drafts(self):
        condition = "github.event_name != 'pull_request' || github.event.pull_request.draft == false"
        header = self.job("netstandard").split("steps:")[0]
        self.assertIn("runs-on: windows-latest", header)
        self.assertRegex(header, r"\n    if: needs\.scope\.outputs\.full == 'true' && \(" + re.escape(condition) + r"\)\n")
        # its legs come from the job scope (NetstandardLegs below)
        self.assertIn("include: ${{ fromJSON(needs.scope.outputs.net48_legs) }}", header)


class LinuxShards(unittest.TestCase):
    """Owner 2026-12-07: the net10.0 run of the job linux is three shards (tools/ci_scope.py LINUX_SHARD_A / LINUX_SHARD_B, c is the
    rest): disjoint, complete, every listed substring alive; ci.yml takes the filters from ci_scope.py --linux."""

    @staticmethod
    def shard_of(name):
        """the shards whose filter lets a test with this FullyQualifiedName pass (the semantics of `~` and `!~`)"""
        a = any(x in name for x in c.LINUX_SHARD_A)
        b = any(x in name for x in c.LINUX_SHARD_B) and not a
        return [k for k, v in (("a", a), ("b", b), ("c", not a and not b)) if v]

    @classmethod
    def setUpClass(cls):
        cls.classes = sorted({t for f in c.test_files(ROOT) for t in c.test_classes_of(c._read(ROOT, f))})

    def test_the_filters_have_the_shape_that_ci_yml_and_dotnet_test_expect(self):
        tail = "&" + c.LINUX_FILTER_TAIL
        fa, fb, fc = (c.linux_filter(k) for k in "abc")
        self.assertTrue(fa.endswith(tail) and fb.endswith(tail) and fc.endswith(tail))
        self.assertEqual("(" + "|".join("FullyQualifiedName~" + x for x in c.LINUX_SHARD_A) + ")" + tail, fa)
        self.assertEqual("(" + "|".join("FullyQualifiedName~" + x for x in c.LINUX_SHARD_B) + ")&("
                         + "&".join("FullyQualifiedName!~" + x for x in c.LINUX_SHARD_A) + ")" + tail, fb)
        self.assertEqual("(" + "&".join("FullyQualifiedName!~" + x for x in c.LINUX_SHARD_A + c.LINUX_SHARD_B) + ")" + tail, fc)
        self.assertEqual(c.LINUX_FILTER_TAIL, "Category!=Nightly")
        for f in (fa, fb, fc):
            self.assertNotIn("Slow", f)             # (ci.yml adds Category!=Slow outside the full tier only)
            self.assertRegex(f, r"^(\((FullyQualifiedName(!~|~)\w+[|&])*FullyQualifiedName(!~|~)\w+\)&?)+Category")
        with self.assertRaises(ValueError):
            c.linux_filter("d")

    def test_a_class_in_both_lists_runs_in_a_only(self):
        # (AlphaWrapQualityPassTests: Alpha is b's, Quality is a's; without the exclusion in b it ran twice)
        self.assertEqual(["a"], self.shard_of("g.Tests.AlphaWrapQualityPassTests.M"))
        self.assertIn("FullyQualifiedName!~Quality", c.linux_filter("b"))

    def test_the_lists_are_disjoint_and_not_emptied(self):
        both = c.LINUX_SHARD_A + c.LINUX_SHARD_B
        self.assertEqual(len(both), len(set(both)), "a substring is listed twice (in one shard or in both)")
        self.assertGreaterEqual(len(c.LINUX_SHARD_A), 4)
        self.assertGreaterEqual(len(c.LINUX_SHARD_B), 5)

    def test_every_test_class_is_in_exactly_one_shard(self):
        self.assertGreater(len(self.classes), 500)             # (the scan finds the project's classes)
        for cls in self.classes:
            self.assertEqual(1, len(self.shard_of(f"geometry3Sharp.Tests.{cls}.Method")), (cls, self.shard_of(f"x.{cls}.M")))

    def test_every_listed_substring_matches_a_class(self):
        # a renamed class would drop out of its shard silently (into shard c), and the balance would be gone
        for sub in c.LINUX_SHARD_A + c.LINUX_SHARD_B:
            self.assertTrue(any(sub in cls for cls in self.classes), sub)

    def test_the_shards_are_not_degenerate(self):
        counts = {k: 0 for k in "abc"}
        for cls in self.classes:
            counts[self.shard_of(f"geometry3Sharp.Tests.{cls}.M")[0]] += 1
        for k, n in counts.items():
            self.assertGreater(n, 20, (k, counts))

    def test_ci_yml_runs_the_three_legs_from_ci_scope(self):
        with open(os.path.join(ROOT, ".github", "workflows", "ci.yml"), encoding="utf-8") as f:
            text = f.read()
        job = re.search(r"\n  linux:\n(.*?)(?=\n  [a-z0-9-]+:\n|\Z)", text, re.S).group(1)
        head, steps = job.split("    steps:\n", 1)
        self.assertIn("name: ${{ matrix.name }}", head)
        self.assertEqual([("linux", "a"), ("linux-b", "b"), ("linux-c", "c")], re.findall(r"- name: (linux[a-z-]*)\n\s+shard: (\w)", head))
        self.assertIn("fail-fast: false", head)
        import master_batch
        for name in ("linux", "linux-b", "linux-c"):
            self.assertIn(name, master_batch.REQUIRED)
        test = steps.split("- name: Test (net10.0)")[1].split("\n      - ")[0]
        self.assertIn('python3 tools/ci_scope.py --linux "${{ matrix.shard }}"', test)
        self.assertIn('[ -s filter.txt ] || { echo "::error::tools/ci_scope.py --linux gave no filter"; exit 1; }', test)
        self.assertIn('if [ "$FULL_TIER" != true ]; then filter="$filter&Category!=Slow"; fi', test)
        self.assertIn('--logger "trx;LogFileName=net10-${{ matrix.shard }}.trx"', test)
        self.assertIn("name: full-run-trx-${{ matrix.shard }}", steps)
        # everything that is not a net10.0 shard test runs once, in leg a (the benchmark steps are the job linux-tools since 2026-12-14)
        after = steps.split("- name: Test CLI / MCP server (tools/g3cli)")[1]
        for block in re.split(r"\n      - ", "      - name: Test CLI" + after.split("\n      - ", 1)[0] + "\n      - " + after.split("\n      - ", 1)[1]):
            self.assertIn("matrix.shard == 'a'", block, block.splitlines()[0])
            self.assertNotIn("Build the benchmarks", block)
        # the other jobs read the aggregate result of the matrix (`needs.linux.result` is the worst of the three legs)
        self.assertIn("pattern: full-run-trx-*", text)
        self.assertIn("full/net10-a.trx full/net10-b.trx full/net10-c.trx --by-class 25", text)

    def test_cli(self):
        import subprocess
        tool = os.path.join(ROOT, "tools", "ci_scope.py")
        for shard in "abc":
            out = subprocess.run([sys.executable, tool, "--linux", shard], input="", capture_output=True, text=True, check=True).stdout
            self.assertEqual(["filter=" + c.linux_filter(shard)], out.splitlines())


class Net11Legs(unittest.TestCase):
    """Owner 2026-12-27: the job net11 is two legs (tools/ci_scope.py net11_filter) that together run every test exactly once."""

    @staticmethod
    def shard_of(name):
        a = any(x in name for x in c.NET11_SHARD_A)
        b = all(x not in name for x in c.NET11_SHARD_A)
        return [k for k, v in (("a", a), ("b", b)) if v]

    def test_the_filters_are_complements(self):
        tail = "&" + c.LINUX_FILTER_TAIL
        self.assertEqual("(" + "|".join("FullyQualifiedName~" + x for x in c.NET11_SHARD_A) + ")" + tail, c.net11_filter("a"))
        self.assertEqual("(" + "&".join("FullyQualifiedName!~" + x for x in c.NET11_SHARD_A) + ")" + tail, c.net11_filter("b"))
        with self.assertRaises(ValueError):
            c.net11_filter("c")

    def test_every_test_class_is_in_exactly_one_leg_and_no_leg_is_nearly_empty(self):
        classes = sorted({t for f in c.test_files(ROOT) for t in c.test_classes_of(c._read(ROOT, f))})
        counts = {"a": 0, "b": 0}
        for cls in classes:
            legs = self.shard_of(f"geometry3Sharp.Tests.{cls}.Method")
            self.assertEqual(1, len(legs), (cls, legs))
            counts[legs[0]] += 1
        self.assertGreater(min(counts.values()), 100, counts)
        for sub in c.NET11_SHARD_A:
            self.assertTrue(any(sub in cls for cls in classes), sub)

    def test_ci_yml_runs_both_legs_and_the_other_steps_once(self):
        with open(os.path.join(ROOT, ".github", "workflows", "ci.yml"), encoding="utf-8") as f:
            text = f.read()
        job = re.search(r"\n  net11:\n(.*?)(?=\n  [a-z0-9-]+:\n|\n  #|\Z)", text, re.S).group(1)
        head, steps = job.split("    steps:\n", 1)
        self.assertEqual([("net11", "a"), ("net11-b", "b")], re.findall(r"- name: (net11[a-z-]*)\n\s+shard: (\w)", head))
        self.assertIn("fail-fast: false", head)
        self.assertIn('python3 tools/ci_scope.py --net11 "${{ matrix.shard }}"', steps)
        self.assertIn('--filter "$(cat filter.txt)"', steps)
        self.assertIn('[ -s filter.txt ] || { echo "::error::tools/ci_scope.py --net11 gave no filter"; exit 1; }', steps)
        for name in ("Test CLI / MCP server on .NET 11", "Test the Clipper2 package on .NET 11", "Pack with SDK 11"):
            step = steps.split("- name: " + name)[1].split("\n      - ")[0]
            self.assertIn("matrix.shard == 'a'", step, name)
        self.assertIn("name: ${{ matrix.name }}-results", steps)
        import master_batch
        for leg in ("net11", "net11-b"):
            self.assertIn(leg, master_batch.NEWER)

    def test_cli(self):
        import subprocess
        tool = os.path.join(ROOT, "tools", "ci_scope.py")
        for shard in "ab":
            out = subprocess.run([sys.executable, tool, "--net11", shard], input="", capture_output=True, text=True, check=True).stdout
            self.assertEqual(["filter=" + c.net11_filter(shard)], out.splitlines())


class WindowsLegs(unittest.TestCase):
    """Owner 2026-12-27: a large selection of the job windows-net10 runs in two legs that together run every test of it once."""

    @staticmethod
    def classes_in(filter):
        return re.findall(r"FullyQualifiedName~\.(\w+)\.(?=[|)])", filter)

    def check_every_class_once(self, classes, legs, make):
        parts = [make(x) for x in legs]
        ran = [name for f in parts for name in self.classes_in(f)]
        self.assertEqual(sorted(classes), sorted(ran))
        for f in parts:
            self.assertLessEqual(len(f), c.MAX_WINDOWS_FILTER_CHARS)

    def test_one_leg_for_a_short_selection(self):
        self.assertEqual([{"name": "windows-net10", "leg": "all"}], c.windows_legs(["ATests"]))
        self.assertEqual(["netstandard"], [x["name"] for x in c.net48_legs(["ATests"])])

    def test_the_legs_split_by_expected_time(self):
        times = c.class_seconds()
        slow = sorted((n for n in times if not any(n.startswith(p) for p in c.PLATFORM_PREFIXES + c.NET48_PLATFORM_PREFIXES)),
                      key=lambda n: -times[n])[:60]
        self.assertGreater(sum(times[n] for n in slow), c.LEG_SECONDS)     # few classes, much time: more than one leg
        legs = c.windows_legs(slow)
        self.assertGreater(len(legs), 1)
        self.assertEqual("windows-net10", legs[0]["name"])
        self.assertEqual("windows-net10-b", legs[1]["name"])
        self.check_every_class_once(slow, legs, lambda x: c.platform_filter(slow, leg=x["leg"]))
        for terms in c.platform_legs(slow)[1:]:
            self.assertLessEqual(sum(times[n] for n in self.classes_in("(" + "|".join(terms) + ")")), c.LEG_SECONDS)
        two = c.net48_legs(slow)
        self.assertEqual(("netstandard", True), (two[0]["name"], two[0]["first"]))
        self.assertEqual(("netstandard-2", False), (two[1]["name"], two[1]["first"]))
        self.check_every_class_once(slow, two, lambda x: c.net48_filter("pr", slow, half=x["half"]))

    def test_a_selection_too_long_for_one_command_line_runs_in_more_legs_and_loses_no_class(self):
        many = [f"Class{i:04d}Tests" for i in range(800)]
        for legs, make in ((c.windows_legs(many), lambda x: c.platform_filter(many, leg=x["leg"])),
                           (c.net48_legs(many), lambda x: c.net48_filter("pr", many, half=x["half"]))):
            self.assertGreater(len(legs), 1)
            self.check_every_class_once(many, legs, make)

    def test_a_leg_that_does_not_match_the_selection_fails(self):
        many = [f"Class{i:04d}Tests" for i in range(800)]
        n = len(c.windows_legs(many))
        for leg in ("all", "a", f"1/{n + 1}", f"{n + 1}/{n}"):
            with self.assertRaises(ValueError):
                c.platform_filter(many, leg=leg)
        with self.assertRaises(ValueError):
            c.net48_filter("pr", many, half="all")

    def test_classes_without_a_measured_time_stay_in_few_legs(self):
        zero = [n for n, v in c.class_seconds().items() if v == 0]
        self.assertGreater(len(zero), 100)
        many = zero + [f"Class{i:04d}Tests" for i in range(400)]
        self.assertLessEqual(len(c.windows_legs(many)), 5)      # by filter length; without the least time it is tens
        self.assertLessEqual(len(c.windows_legs(list(c.class_seconds()))), 12)
        self.assertLessEqual(len(c.net48_legs(list(c.class_seconds()))), 12)

    def test_the_command_line_runs_every_selected_term_in_some_leg(self):
        """the workflow's own calls, for a selection of several legs with classes without a namespace: the legs together hold the fixed
        set and every term of the quick selection"""
        changed = "\n".join(c.test_files(ROOT))
        selection = c.quick_tests(changed.split("\n"))
        self.assertTrue(selection["global"])
        script = os.path.join(ROOT, "tools", "ci_scope.py")

        def run(*args):
            out = subprocess.run([sys.executable, script, *args], input=changed, capture_output=True, text=True, check=True)
            return out.stdout.splitlines()[0]

        terms = lambda f: set(f[f.index("(") + 1:f.index(")&")].split("|"))
        quick = terms(c.quick_filter(selection["classes"], selection["global"]))
        for legs_key, make, key, prefixes in (
                ("windows_legs", ("--platform",), "leg", c.PLATFORM_PREFIXES),
                ("net48_legs", ("--net48", "pr"), "half", c.NET48_PLATFORM_PREFIXES)):
            legs = json.loads(run("--" + legs_key.replace("_", "-"))[len(legs_key) + 1:])
            self.assertGreater(len(legs), 1)
            ran = set()
            for leg in legs:
                ran |= terms(run(*make, "--" + key, leg[key]))
            self.assertEqual(set(), (quick | {f"FullyQualifiedName~.{p}" for p in prefixes}) - ran, legs_key)

    def test_a_class_of_the_fixed_set_without_a_namespace_keeps_its_term_in_a_split_selection(self):
        many = ["QuadGlobalTests"] + [f"Class{i:04d}Tests" for i in range(800)]
        self.assertIn("FullyQualifiedName~QuadGlobalTests.", c.platform_filter(many, ["QuadGlobalTests"], leg=c.windows_legs(many, ["QuadGlobalTests"])[0]["leg"]))

    def test_a_selection_that_fits_no_number_of_legs_fails(self):
        with self.assertRaises(ValueError):
            c.windows_legs(["A" * c.MAX_WINDOWS_FILTER_CHARS + "Tests"])

    def test_cli(self):
        import subprocess
        tool = os.path.join(ROOT, "tools", "ci_scope.py")
        run = lambda *a: subprocess.run([sys.executable, tool, *a], input="", capture_output=True, text=True, check=True).stdout.splitlines()
        self.assertEqual(['net48_legs=' + json.dumps(c.net48_legs([]), separators=(",", ":"))], run("--net48-legs"))
        self.assertEqual(['windows_legs=[{"name":"windows-net10","leg":"all"}]'], run("--windows-legs"))
        self.assertEqual("filter=" + c.platform_filter(c.quick_tests([""])["classes"]), run("--platform", "--leg", "all")[0])


class Net48Legs(unittest.TestCase):
    """Owner 2026-12-03 (30-day cost audit, docs/internal/qa/ci-and-gates.md 2.16): on a pull request the job netstandard is one leg that
    builds the net48 test project and runs the platform set plus the --quick selection; master, schedule, dispatch and tags keep
    the full net48 suite in the shards a and b."""

    @classmethod
    def setUpClass(cls):
        with open(os.path.join(ROOT, ".github", "workflows", "ci.yml"), encoding="utf-8") as f:
            cls.text = f.read()
        cls.body = re.search(r"\n  netstandard:\n(.*?)(?=\n  [a-z0-9-]+:\n|\Z)", cls.text, re.S).group(1)
        cls.header = cls.body.split("    steps:\n")[0]

    def legs_step(self):
        """the part of the scope job that chooses the legs of netstandard"""
        return self.text.split("if [ \"$EVENT\" = pull_request ] || [ \"$EVENT\" = schedule ]; then")[1].split("\n          fi\n")[0]

    def test_the_benchmark_steps_are_a_job_of_their_own_that_the_gate_needs(self):
        # (owner 2026-12-14: leg b was the critical path with 5.7 min of non-test steps)
        with open(os.path.join(ROOT, ".github", "workflows", "ci.yml"), encoding="utf-8") as f:
            text = f.read()
        before, rest = text.split("\n  linux-tools:\n")
        job = re.split(r"\n  # |\n  [a-z0-9-]+:\n", rest)[0]
        self.assertIn("if: needs.scope.outputs.full == 'true'", job)
        for name in ("Build the benchmarks", "Error bound audit", "Acceptance gates of the 2D mesher", "A changed golden row", "Test the benchmark analysis"):
            self.assertIn("- name: " + name, job)
            self.assertNotIn("- name: " + name, before, name)
        self.assertNotIn("matrix.shard", job)
        gate = text.split("\n  full-ci-status:\n")[1]
        self.assertRegex(gate, r"needs: \[[^\]]*\blinux-tools\b")
        self.assertIn('ok "$DETERMINISM" && ok "$LINUX_TOOLS"', gate)
        import master_batch
        self.assertIn("linux-tools", master_batch.NEWER)
        self.assertIn("Quad", c.LINUX_SHARD_B)   # (the families that moved from leg c to the leg that lost the benchmark steps)

    def test_a_pull_request_and_a_batch_run_one_leg_named_netstandard(self):
        import json
        one, full = self.legs_step().split("\n          else\n")
        legs = json.loads(re.search(r"net48_legs=(\[.*?\])'", one).group(1))
        self.assertEqual([{"name": "netstandard", "shard": "pr", "half": "all", "first": True}], legs)
        self.assertIn("tools/net48_split.py legs", full)
        # a batch dispatch is turned into `schedule` before the legs are chosen
        self.assertLess(self.text.index("then EVENT=schedule; fi"), self.text.index('if [ "$EVENT" = pull_request ] || [ "$EVENT" = schedule ]'))
        self.assertIn("name: ${{ matrix.name }}", self.header)

    def test_the_batch_needs_no_more_than_the_one_net48_leg(self):
        import master_batch
        self.assertEqual({"netstandard"}, {n for n in master_batch.REQUIRED if n.startswith("netstandard")})

    def test_the_filter_of_every_leg_comes_from_ci_scope(self):
        # (fails on the ci.yml before 2026-12-03: the matrix carried static filters and every PR ran the whole suite)
        self.assertNotIn("filter:", self.header)
        steps = self.body.split("    steps:\n")[1]
        which = steps.split("- name: Which tests")[1].split("\n      - ")[0]
        self.assertIn('if [ "${{ github.event_name }}" = pull_request ]; then git diff --name-only --no-renames HEAD^1 HEAD > changed.txt; else : > changed.txt; fi', which)
        self.assertIn('python tools/ci_scope.py --net48 pr --half "${{ matrix.half }}" --summary "$GITHUB_STEP_SUMMARY" < changed.txt', which)
        self.assertIn('python tools/net48_split.py settings --leg "${{ matrix.shard }}" > shard.runsettings', which)
        test = steps.split("- name: Test (net48 / netstandard2.0)")[1].split("\n      - ")[0]
        self.assertIn("dotnet test tests/geometry3Sharp.Tests -c Release -f net48", test)    # builds the net48 test project
        self.assertIn('--filter "$(cat filter.txt)', test)
        self.assertIn("--settings shard.runsettings", test)
        self.assertIn("shell: bash", test)
        self.assertLess(steps.index("- name: Which tests"), steps.index("- name: Test (net48 / netstandard2.0)"))
        # the merge commit's first parent is the base: the checkout needs two commits
        self.assertIn("fetch-depth: 2", steps.split("- uses: actions/setup-dotnet")[0])

    def test_the_pr_leg_keeps_the_clipper2_and_benchmark_steps(self):
        self.assertNotIn("matrix.shard == 'a'", self.body)
        for name in ("Test the Clipper2 package (net48 / netstandard2.0)", "Benchmark reporting regression (MeshRepairBenchmark)",
                     "net48 benchmark build and smoke run (Windows PowerShell)", "net48 benchmark smoke run (PowerShell 7)"):
            step = self.body.split("- name: " + name)[1].split("\n      - ")[0]
            self.assertIn("matrix.first", step, name)

    def test_the_pr_filter_is_the_platform_set_and_the_quick_selection(self):
        fixed = "|".join("FullyQualifiedName~." + p for p in c.NET48_PLATFORM_PREFIXES)
        self.assertEqual("(" + fixed + ")&Category!=Nightly", c.net48_filter("pr"))
        self.assertEqual("(" + fixed + "|FullyQualifiedName~.ATests.|FullyQualifiedName~+ATests.)&Category!=Nightly", c.net48_filter("pr", ["ATests"]))
        self.assertEqual("(" + fixed + "|FullyQualifiedName~GTests.)&Category!=Nightly", c.net48_filter("pr", ["GTests"], ["GTests"]))
        # the same class terms as the filter of the job quick (one scope logic)
        q = c.quick_tests(["mesh_ops/MeshRoundingRepair.cs"])
        quick_terms = c.quick_filter(q["classes"], q["global"])[1:].split(")&")[0]
        self.assertIn(quick_terms, c.net48_filter("pr", q["classes"], q["global"]))

    def test_the_net48_job_stops_on_an_empty_filter(self):
        with open(os.path.join(ROOT, ".github", "workflows", "ci.yml"), encoding="utf-8") as f:
            ci = f.read()
        self.assertIn('[ -s filter.txt ] || { echo "::error::tools/ci_scope.py --net48 gave no filter"; exit 1; }', ci)

    def test_the_platform_prefixes_name_classes_that_net48_compiles(self):
        # a renamed class would drop out of the set silently; a class that net48 does not compile (the analyzer tests) runs nowhere
        with open(os.path.join(ROOT, c.TEST_DIR, "geometry3Sharp.Tests.csproj"), encoding="utf-8") as f:
            csproj = f.read()
        not_net48 = set()
        for cond, group in re.findall(r"<ItemGroup Condition=\"([^\"]*)\">(.*?)</ItemGroup>", csproj, re.S):
            if "'$(TargetFramework)' != 'net10.0'" in cond or "'$(TargetFramework)' == 'net48'" in cond:
                not_net48 |= {os.path.basename(x.replace("\\", "/")) for x in re.findall(r'<Compile Remove="([^"*]+)"', group)}
        self.assertIn("ExactCodeAnalyzerTests.cs", not_net48)
        on_net48 = {t for f in c.test_files(ROOT) if os.path.basename(f) not in not_net48 for t in c.test_classes_of(c._read(ROOT, f))}
        self.assertEqual(len(c.NET48_PLATFORM_PREFIXES), len(set(c.NET48_PLATFORM_PREFIXES)))
        for p in c.NET48_PLATFORM_PREFIXES:
            self.assertTrue(any(n.startswith(p) for n in on_net48), p)
        for cls in ("LocaleIndependenceTests", "DeterminismStage1Tests", "DeterminismTests", "CoreMathTests", "WriterCultureTests"):
            self.assertTrue(any(cls.startswith(p) for p in c.NET48_PLATFORM_PREFIXES), cls)

    def test_cli(self):
        import subprocess
        tool = os.path.join(ROOT, "tools", "ci_scope.py")
        run = lambda *a, inp="": subprocess.run([sys.executable, tool, *a], input=inp, capture_output=True, text=True, check=True).stdout.splitlines()
        # a tools-only PR: the platform set alone (the job skips its test steps then anyway: library=false)
        self.assertEqual(["filter=" + c.net48_filter("pr")], run("--net48", "pr", inp="tools/a.py\n"))
        out = run("--net48", "pr", inp=c.TEST_DIR + "LocaleIndependenceTests.cs\n")[0]
        self.assertIn("FullyQualifiedName~.LocaleIndependenceTests.", out)
        self.assertIn("FullyQualifiedName~.DMesh3PropertyTests.", out)      # the smoke set of the quick selection


class TwoStageWorkflow(unittest.TestCase):
    """Owner 2026-11-23 (runner load): quick stage on every event of a ready PR, the full matrix only with the label full-ci, the
    commit status full-ci as the merge gate, and batched master runs instead of one per merge."""

    @classmethod
    def setUpClass(cls):
        with open(os.path.join(ROOT, ".github", "workflows", "ci.yml"), encoding="utf-8") as f:
            cls.text = f.read()
        cls.on = cls.text.split("\njobs:\n")[0]

    def job(self, name):
        return re.search(r"\n  %s:\n(.*?)(?=\n  [a-z0-9-]+:\n|\Z)" % name, self.text, re.S).group(1)

    def header(self, name):
        return self.job(name).split("steps:")[0]

    def test_full_stage_jobs_need_the_full_output(self):
        for name in ("linux", "isolated", "time-rule", "netstandard", "windows-net10"):
            self.assertIn("needs.scope.outputs.full == 'true'", self.header(name), name)
        # (owner 2026-12-08, CI audit item 4: the tier rule is a step of leg a of `linux`, so the merge gate covers it through `linux`;
        # tier-rule.yml stays for a manual run and has no pull_request trigger; the Markdown it reads, docs/OPERATIONS.md and
        # docs/guides, is in the paths of ci.yml: DocsOnly)
        self.assertNotIn("\n  tier-rule:\n", self.text)
        step = self.job("linux").split("- name: Tier rule")[1].split("\n      - ")[0]
        self.assertIn("if: matrix.shard == 'a'", step)
        self.assertIn("$R self-test", step)
        self.assertIn("$R tier bin/Release/net10.0/geometry3Sharp.dll --docs docs/OPERATIONS.md --docs docs/guides", step)
        self.assertIn("--baseline tools/DeterminismReach/tier1.txt", step)
        self.assertLess(self.job("linux").index("- name: Build\n"), self.job("linux").index("- name: Tier rule"))
        with open(os.path.join(ROOT, ".github", "workflows", "tier-rule.yml"), encoding="utf-8") as f:
            self.assertNotIn("pull_request", f.read().split("\njobs:")[0].replace("# (pull requests", ""))

    def test_quick_runs_on_a_pr_exactly_when_the_full_stage_does_not(self):
        h = self.header("quick")
        self.assertRegex(h, r"\n    if: github\.event_name == 'pull_request' && needs\.scope\.outputs\.full != 'true'\n")
        q = self.job("quick")
        self.assertIn("dotnet build geometry3Sharp_netstandard.csproj -c Release\n", q)     # both target frameworks
        self.assertIn("dotnet build tests/geometry3Sharp.Tests -c Release -f net10.0", q)
        self.assertIn("tools/ci_scope.py --quick", q)
        self.assertIn('--filter "$(cat filter.txt)"', q)
        self.assertIn("timeout-minutes: 20", h)

    def run_full_step(self, action, label="true", gh_exit=0, event="pull_request", batch=""):
        """runs the bash of the step `full` with a stub `gh`; returns (value of the output full, the gh calls)"""
        block = self.job("scope").split("- id: full")[1].split("        run: |\n")[1].split("\n      # (review of #1469")[0]
        script = "\n".join(line[10:] for line in block.split("\n"))
        with tempfile.TemporaryDirectory() as d:
            calls, out = os.path.join(d, "calls"), os.path.join(d, "out")
            with open(os.path.join(d, "gh"), "w", encoding="utf-8") as f:
                f.write('#!/bin/sh\necho "$@" >> "%s"\nexit %d\n' % (calls, gh_exit))
            os.chmod(os.path.join(d, "gh"), 0o755)
            with open(os.path.join(d, "python3"), "w", encoding="utf-8") as f:     # the batch decision: "nothing new"
                f.write('#!/bin/sh\ncase "$1" in *master_batch*) echo "full=false";; *) echo "legs=[]";; esac\n')
            os.chmod(os.path.join(d, "python3"), 0o755)
            env = dict(os.environ, PATH=d + os.pathsep + os.environ["PATH"], EVENT=event, BATCH=batch, ACTION=action, FULL_LABEL=label,
                       PR="7", REPO="o/r", GITHUB_OUTPUT=out, GITHUB_STEP_SUMMARY=os.path.join(d, "summary"))
            subprocess.run(["bash", "-e", "-o", "pipefail", "-c", script], env=env, check=True, capture_output=True)
            with open(out, encoding="utf-8") as f:
                full = "\n".join(x for x in f.read().splitlines() if x.startswith("full="))
            made = ""
            if os.path.exists(calls):
                with open(calls, encoding="utf-8") as f:
                    made = f.read().strip()
        return full, made

    @unittest.skipIf(os.name == "nt", "runs the step's bash")
    def test_a_push_removes_full_ci_and_does_not_restart_the_full_matrix(self):
        self.assertEqual(self.run_full_step("synchronize"), ("full=false", "api -X DELETE repos/o/r/issues/7/labels/full-ci"))
        for action in ("labeled", "opened", "reopened", "ready_for_review"):
            self.assertEqual(self.run_full_step(action), ("full=true", ""), action)
        self.assertEqual(self.run_full_step("synchronize", label="false"), ("full=false", ""))
        self.assertEqual(self.run_full_step("synchronize", gh_exit=1)[0], "full=false")     # (a fork PR: read-only token)

    @unittest.skipIf(os.name == "nt", "runs the step's bash")
    def test_a_batch_dispatch_decides_like_the_scheduled_run(self):
        self.assertEqual(self.run_full_step("", event="schedule")[0], "full=false")
        self.assertEqual(self.run_full_step("", event="workflow_dispatch", batch="true")[0], "full=false")
        for batch in ("false", ""):                                  # a plain dispatch and a tag run everything
            self.assertEqual(self.run_full_step("", event="workflow_dispatch", batch=batch)[0], "full=true", batch)
        self.assertEqual(self.run_full_step("", event="push", batch="")[0], "full=true")
        self.assertIn("BATCH: ${{ inputs.batch }}", self.job("scope"))
        # like the scheduled run, a batch posts no status and checks out the history the decision diffs
        self.assertIn("(github.event_name == 'workflow_dispatch' && !inputs.batch)", self.header("full-ci-status"))
        self.assertIn("fetch-depth: ${{ (github.event_name == 'schedule' || inputs.batch) && '0' || '2' }}", self.job("scope"))
        self.assertRegex(self.on, r"workflow_dispatch:\n    inputs:\n      batch:\n(        .*\n)*?        default: false")

    def test_the_scope_job_may_remove_the_label(self):
        self.assertIn("\n      pull-requests: write", self.header("scope"))

    def test_the_full_output_comes_from_the_label_the_batch_or_always(self):
        step = self.job("scope").split("- id: full")[1]
        self.assertIn("FULL_LABEL: ${{ contains(github.event.pull_request.labels.*.name, 'full-ci') }}", step)
        self.assertIn("ACTION: ${{ github.event.action }}", step)
        self.assertIn("PR: ${{ github.event.pull_request.number }}", step)
        self.assertIn('echo "full=$FULL_LABEL"', step)
        self.assertIn("schedule)\n              python3 tools/master_batch.py", step)
        self.assertIn('*)\n              echo "full=true"', step)
        self.assertIn("full: ${{ steps.full.outputs.full }}", self.header("scope"))

    def test_master_is_batched(self):
        push = self.on.split("  push:\n")[1].split("\n  pull_request:")[0]
        self.assertNotIn("branches", push)           # no run per merge
        self.assertIn("tags: ['**']", push)
        self.assertRegex(self.on, r"\n  schedule:\n    - cron: '\d+ \*/2 \* \* \*'")
        self.assertIn("workflow_dispatch:", self.on)
        self.assertIn("actions: read", self.header("scope"))

    def test_the_status_is_the_merge_gate(self):
        h = self.header("full-ci-status")
        self.assertIn("needs: [scope, linux, linux-tools, isolated, time-rule, netstandard, windows-net10, new-tests-on-base, determinism]", h)
        # (review: a cancelled run posts nothing, so it cannot race the newer run's status)
        self.assertIn("if: ${{ !cancelled() && ", h)
        self.assertNotIn("always()", h)
        self.assertIn("statuses: write", h)
        body = self.job("full-ci-status")
        self.assertIn("context=full-ci", body)
        self.assertIn('SHA: ${{ github.event.pull_request.head.sha || github.sha }}', body)
        # pending without the label; success only from linux, netstandard and windows-net10 passed (success, never skipped)
        self.assertIn('if [ "$FULL" != true ]; then\n            state=pending', body)
        self.assertIn('[ "$LINUX" = success ] && [ "$NETSTANDARD" = success ] && [ "$WINDOWS_NET10" = success ] && new_tests_ok', body)
        # (owner 2026-12-08, item 3) new-tests-on-base: success is required exactly when the label bugfix is set, else skipped is fine
        self.assertIn("BUGFIX: ${{ contains(github.event.pull_request.labels.*.name, 'bugfix') }}", h)
        self.assertIn('new_tests_ok() { if [ "$BUGFIX" = true ]; then [ "$NEW_TESTS" = success ]; else ok "$NEW_TESTS"; fi; }', body)
        self.assertNotIn("TIER_RULE", body)
        # a failed leg is a failure whatever it is (ok() lets only success and skipped pass; the three legs above are not under it)
        self.assertIn('ok() { [ "$1" = success ] || [ "$1" = skipped ]; }', body)
        self.assertIn("WINDOWS_NET10: ${{ needs.windows-net10.result }}", h)
        self.assertIn('ok "$DETERMINISM"', body)

    def test_the_windows_net10_leg(self):
        # (owner 2026-11-27, #1713) a full-stage job on Windows like netstandard (not on a draft), steps only with library tests in
        # scope, the selection of tools/ci_scope.py --platform (the quick selection plus the fixed set), without Slow and Nightly
        h = self.header("windows-net10")
        self.assertIn("runs-on: windows-latest", h)
        self.assertRegex(h, r"\n    if: needs\.scope\.outputs\.full == 'true' && \(github\.event_name != 'pull_request' \|\| github\.event\.pull_request\.draft == false\)\n")
        self.assertIn("timeout-minutes: 30", h)
        body = self.job("windows-net10")
        for step in body.split("\n      - ")[1:]:
            if "upload-artifact" not in step:
                self.assertIn("if: needs.scope.outputs.library == 'true'", step, step[:60])
        self.assertIn("dotnet build tests/geometry3Sharp.Tests -c Release -f net10.0", body)
        self.assertIn("tools/ci_scope.py --platform", body)
        self.assertIn("dotnet test tests/geometry3Sharp.Tests -c Release -f net10.0 --no-build", body)
        self.assertIn('--filter "$(cat filter.txt)"', body)

    def test_the_windows_net10_job_takes_its_legs_from_ci_scope(self):
        self.assertIn("name: ${{ matrix.name }}", self.header("windows-net10"))
        self.assertIn("fail-fast: false", self.header("windows-net10"))
        self.assertIn("include: ${{ fromJSON(needs.scope.outputs.windows_legs) }}", self.header("windows-net10"))
        self.assertIn("windows_legs: ${{ steps.full.outputs.windows_legs }}", self.header("scope"))
        self.assertIn('python3 tools/ci_scope.py --windows-legs < changed.txt | tee -a "$GITHUB_OUTPUT"', self.job("scope"))
        self.assertIn("echo 'windows_legs=%s'" % json.dumps(c.windows_legs([]), separators=(",", ":")), self.job("scope"))
        self.assertIn('--platform --leg "${{ matrix.leg }}"', self.job("windows-net10"))
        self.assertIn("name: ${{ matrix.name }}-results", self.job("windows-net10"))

    def test_new_tests_on_base_and_determinism_are_jobs_of_the_full_stage(self):
        # (review of #1469: they were in the merge rule but not in the status; reusable workflows in the PR's context now)
        for name, extra in (("new-tests-on-base", " && contains(github.event.pull_request.labels.*.name, 'bugfix')"),
                            ("determinism", " && needs.scope.outputs.determinism == 'true'")):
            h = self.job(name)
            self.assertIn("uses: ./.github/workflows/%s.yml" % name, h)
            self.assertIn("if: github.event_name == 'pull_request' && needs.scope.outputs.full == 'true'" + extra + "\n", h)
            with open(os.path.join(ROOT, ".github", "workflows", name + ".yml"), encoding="utf-8") as f:
                on = f.read().split("\njobs:")[0]
            self.assertIn("workflow_call:", on, name)
            self.assertNotIn("pull_request:", on, name)        # no run of its own on a PR (it would not be in the gate)
        self.assertIn("determinism: ${{ steps.scope.outputs.determinism }}", self.header("scope"))

    def test_the_status_goes_pending_when_the_full_stage_starts(self):
        # (re-review N1: a bugfix re-run on a green head must not show the old green while it runs)
        scope = self.job("scope")
        self.assertIn("statuses: write", self.header("scope"))
        step = scope.split("- name: The status full-ci is pending while the full stage runs")[1]
        self.assertIn("if: github.event_name == 'pull_request' && steps.full.outputs.full == 'true'", step)
        self.assertIn("-f state=pending -f context=full-ci", step)
        self.assertIn("SHA: ${{ github.event.pull_request.head.sha }}", step)
        # it comes after the step that decides `full`
        self.assertLess(scope.index("- id: full"), scope.index("The status full-ci is pending"))

    def test_the_suites_of_a_batch_come_from_master_batch(self):
        h = self.header("scope")
        for k in ("library", "g3cli", "ps1"):
            self.assertIn("%s: ${{ steps.full.outputs.%s || steps.scope.outputs.%s }}" % (k, k, k), h)


class AuditCuts(unittest.TestCase):
    """CI audit of 2026-12-08 (owner approval, docs/internal/qa/ci-and-gates.md 2.19): path gates for the steps without a failure in 30 days, the
    status of a manual run, the quick stage's convention tests, and the schedules."""

    @classmethod
    def setUpClass(cls):
        with open(os.path.join(ROOT, ".github", "workflows", "ci.yml"), encoding="utf-8") as f:
            cls.text = f.read()

    def step(self, name):
        """the text of the step whose name starts with `name`, in the job linux or linux-tools (the benchmark steps, since 2026-12-14)"""
        jobs = "".join(re.search(r"\n  %s:\n(.*?)(?=\n  [a-z0-9-]+:\n|\n  # )" % j, self.text, re.S).group(1) for j in ("linux", "linux-tools"))
        return [x for x in jobs.split("\n      - ") if x.startswith("name: " + name)][0]

    # --- item 2: path gates
    def test_gates_are_false_for_unrelated_changes_and_true_for_their_area(self):
        none = c.scope(["math/Vector3d.cs", "tools/ci_scope.py_not", "docs/x.md"])
        for k in ("bench", "reader_fuzz", "mesh_fuzz", "clipper2", "godot", "mesher2d", "printprep"):
            self.assertFalse(none[k], k)
        for path, gate in (("benchmarks/UVAtlasBenchmark/compare_report.py", "bench"), ("tools/FPTaylorPilot/x.py", "bench"),
                           ("tools/ReaderFuzzPilot/FuzzTarget.cs", "reader_fuzz"), ("tools/MeshFuzzPilot/Program.cs", "mesh_fuzz"),
                           ("addons/geometry3Sharp.Clipper2/Clip.cs", "clipper2"),
                           ("tests/geometry3Sharp.Clipper2.Tests/ClipTests.cs", "clipper2"),
                           ("addons/geometry3Sharp.Godot/GodotMeshData.cs", "godot"),
                           ("tests/geometry3Sharp.Godot.Tests/GodotMeshDataTests.cs", "godot"),
                           ("tests/GodotPackageSmokeTest/Program.cs", "godot"),
                           ("comp_geom/QualityMesh2.cs", "mesher2d"), ("comp_geom/ConstrainedMesh2Types.cs", "mesher2d"),
                           ("comp_geom/DelaunayKernel2.Deletion.cs", "mesher2d"), ("math/ExactPoint3.cs", "mesher2d"),
                           ("benchmarks/Meshing2Benchmark/golden/x.json", "mesher2d"),
                           ("demos/PrintPrep/src/PrintPrep.Core/Checks/PrintableCheck.cs", "printprep"),
                           ("mesh_ops/MeshRobustRepairLostParts.cs", "printprep"), ("mesh/Reducer.Queue.cs", "printprep")):
            r = c.scope([path])
            self.assertTrue(r[gate], (path, gate))
        # only its own gate (a fuzz harness change does not run the Clipper2 steps)
        r = c.scope(["tools/ReaderFuzzPilot/FuzzTarget.cs"])
        self.assertEqual([k for k in ("bench", "reader_fuzz", "mesh_fuzz", "clipper2", "godot", "mesher2d", "printprep") if r[k]], ["reader_fuzz"])

    def test_a_change_of_the_gates_themselves_runs_all_of_them(self):
        for path in (".github/workflows/ci.yml", "tools/ci_scope.py"):
            r = c.scope([path])
            for k in ("bench", "reader_fuzz", "mesh_fuzz", "clipper2", "godot", "mesher2d", "printprep"):
                self.assertTrue(r[k], (path, k))

    def test_all_runs_every_gate(self):
        out = subprocess.run([sys.executable, os.path.join(ROOT, "tools", "ci_scope.py"), "--all"], capture_output=True, text=True,
                             input="").stdout
        for k in ("bench", "reader_fuzz", "mesh_fuzz", "clipper2", "godot", "mesher2d", "printprep"):
            self.assertIn(k + "=true", out)

    def test_ci_yml_gates_each_step_on_a_pr_only_and_exports_the_outputs(self):
        header = re.search(r"\n  scope:\n(.*?)\n    steps:", self.text, re.S).group(1)
        for k in ("bench", "reader_fuzz", "mesh_fuzz", "clipper2", "godot", "mesher2d", "printprep"):
            self.assertIn("%s: ${{ steps.scope.outputs.%s }}" % (k, k), header)
        gate = "(github.event_name != 'pull_request' || needs.scope.outputs.%s == 'true')"
        for step, k in (("Test the Clipper2 package (addons", "clipper2"), ("Pack the Clipper2 package", "clipper2"),
                        ("Clipper2 package smoke test", "clipper2"),
                        ("Test the Godot adapter package (addons", "godot"), ("Pack the Godot adapter package", "godot"),
                        ("Godot adapter package smoke test", "godot"),
                        ("Test the reader fuzz harness", "reader_fuzz"),
                        ("Test the mesh-operation fuzz harness", "mesh_fuzz"), ("Acceptance gates of the 2D mesher", "mesher2d"),
                        ("Test the benchmark analysis", "bench"), ("Test the print preparation demo", "printprep")):
            self.assertIn(gate % k, self.step(step), step)
        # the add-on is still built on a PR that does not change it (a break of the library's API is a compile error there)
        build = self.step("Build the Clipper2 package")
        self.assertIn("github.event_name == 'pull_request' && needs.scope.outputs.clipper2 != 'true'", build)
        godot_build = self.step("Build the Godot adapter package")
        self.assertIn("github.event_name == 'pull_request' && needs.scope.outputs.godot != 'true'", godot_build)
        self.assertIn("RunConfiguration.TreatNoTestsAsError=true", self.step("Test the Godot adapter package (addons"))
        # kept unchanged: the golden-row reason check, the CI-script tests, the error bound audit (no path gate)
        for step in ("A changed golden row of the 2D mesher states a reason", "Test the CI scripts", "Error bound audit"):
            self.assertNotIn("needs.scope.outputs", self.step(step), step)

    def test_every_path_of_the_printprep_gate_exists(self):
        files = subprocess.run(["git", "ls-files"], cwd=ROOT, capture_output=True, text=True).stdout.split("\n")
        for p in c.PRINTPREP_PATHS:
            self.assertTrue(any(f.startswith(p) for f in files), p)

    # --- item 3, 8: the status
    def test_new_tests_on_base_needs_the_bugfix_label_to_run(self):
        h = re.search(r"\n  new-tests-on-base:\n(.*?)\n    uses:", self.text, re.S).group(1)
        self.assertIn("contains(github.event.pull_request.labels.*.name, 'bugfix')", h)

    def test_a_manual_run_posts_the_status_on_its_head_unless_a_ready_pr_owns_it(self):
        h = re.search(r"\n  full-ci-status:\n(.*?)\n    steps:", self.text, re.S).group(1)
        self.assertIn("github.event_name == 'workflow_dispatch'", h)
        self.assertIn("(github.event_name == 'pull_request' && github.event.pull_request.draft == false)", h)
        self.assertIn("pull-requests: read", h)
        body = self.text.split("  full-ci-status:\n")[1]
        # the lookup of the open ready PRs of the head: a manual run neither turns a red PR status green nor stands in for the bugfix
        # and determinism checks of the PR run
        self.assertIn('repos/$REPO/commits/$SHA/pulls', body)
        self.assertIn('select(.state == "open" and .draft == false)', body)
        self.assertIn('|| open=unknown', body)
        self.assertIn('if [ "$open" != 0 ]; then', body)
        self.assertLess(body.index('if [ "$open" != 0 ]'), body.index("-f context=full-ci"))
        self.assertIn("gh api -X POST", body)

    # --- item 4 is in TwoStageWorkflow; item 7: the quick stage
    def test_the_quick_selection_always_has_the_convention_tests(self):
        for cls in ("EdgeKeyHashTests", "MeshMiteredOffsetTests_EdgeKeyHash", "XmlDocumentationTests"):
            self.assertIn(cls, c.SMOKE)
        r = c.quick_tests(["math/Vector3d.cs"], files=[])
        for cls in ("EdgeKeyHashTests", "XmlDocumentationTests"):
            self.assertIn(cls, r["classes"])
        # a change with no library test (a tool) selects none of them
        self.assertEqual(c.quick_tests(["tools/ci_scope.py"], files=[])["classes"], [])
        # every name is a class of the test project, and none is Slow or Nightly (the quick filter excludes both anyway)
        names = set()
        for f in c.test_files(c.ROOT):
            names |= set(c.test_classes_of(c._read(c.ROOT, f)))
        for cls in c.SMOKE:
            self.assertIn(cls, names, cls)

    def test_the_quick_stage_runs_the_g3cli_contract_tests(self):
        f = c.g3cli_quick_filter()
        for cls in c.G3CLI_QUICK:
            self.assertIn("FullyQualifiedName~.%s." % cls, f)
        self.assertTrue(f.endswith("&Category!=Slow&Category!=Nightly"))
        names = set()
        for d, _, files in os.walk(os.path.join(ROOT, "tests", "g3cli.Tests")):
            for x in files:
                if x.endswith(".cs"):
                    names |= set(c.test_classes_of(c._read(d, x)))
        for cls in c.G3CLI_QUICK:
            self.assertIn(cls, names, cls)
        out = subprocess.run([sys.executable, os.path.join(ROOT, "tools", "ci_scope.py"), "--quick-g3cli"], capture_output=True, text=True,
                             input="").stdout.strip()
        self.assertEqual(out, "filter=" + f)
        quick = re.search(r"\n  quick:\n(.*?)\n  linux:", self.text, re.S).group(1)
        step = quick.split("- name: Test the g3cli contracts")[1].split("\n      - ")[0]
        self.assertIn("if: needs.scope.outputs.g3cli == 'true'", step)
        self.assertIn("tools/ci_scope.py --quick-g3cli", step)
        self.assertIn("dotnet test tests/g3cli.Tests", step)

    # --- items 5, 6: the schedules
    def test_runtime_watch_is_weekly(self):
        with open(os.path.join(ROOT, ".github", "workflows", "runtime-watch.yml"), encoding="utf-8") as f:
            on = f.read().split("\njobs:")[0]
        self.assertRegex(on, r"- cron: '17 1 \* \* [0-6]'")      # the same hour, one day of the week
        self.assertNotIn("'17 1 * * *'", on)

    def test_the_windows_arm64_determinism_leg_is_not_run_on_a_pr(self):
        with open(os.path.join(ROOT, ".github", "workflows", "determinism.yml"), encoding="utf-8") as f:
            text = f.read()
        matrix = [l for l in text.split("\n") if l.strip().startswith("include: ${{ fromJSON(")][0]
        pr, rest = matrix.split("github.event_name == 'pull_request' && ")[1].split(" || (", 1)
        self.assertNotIn("windows-11-arm", pr)
        self.assertIn("ubuntu-24.04-arm", pr)
        self.assertEqual(rest.count("windows-11-arm"), 2)     # master / schedule / dispatch: the standing leg, with and without macOS

    # --- item 9
    def test_the_coverage_gate_reports_findings_and_fails_on_incomplete_evidence(self):
        with open(os.path.join(ROOT, ".github", "workflows", "coverage.yml"), encoding="utf-8") as f:
            text = f.read()
        gate = text.split("- name: Changed-line coverage")[1].split("- uses:")[0]
        self.assertIn('if [ "$code" = 1 ]; then', gate)
        self.assertIn("::warning::", gate)
        self.assertIn("exit 0", gate.split('if [ "$code" = 1 ]; then')[1].split("fi")[0])
        self.assertIn("exit $code", gate)          # code 2 (a missing shard report, the diff failed) stays red


class DocsOnly(unittest.TestCase):
    """A PR of Markdown only never runs ci.yml (its paths), so docs.yml posts the merge gate `full-ci` for it (review: without that
    such a PR would wait forever for a required `full-ci`)."""

    def test_docs_only(self):
        self.assertTrue(c.docs_only(["docs/a.md", "README.md"]))
        self.assertFalse(c.docs_only(["docs/a.md", "tools/check_docs.py"]))
        self.assertFalse(c.docs_only(["docs/internal/design/FIXED_WIDTH_EXACT_POINTS.md"]))
        self.assertFalse(c.docs_only([]))

    def test_the_exceptions_are_those_of_ci_yml(self):
        with open(os.path.join(ROOT, ".github", "workflows", "ci.yml"), encoding="utf-8") as f:
            text = f.read()
        paths = re.search(r"\n  pull_request:\n(?:    [^\n]*\n)*?    paths: \[(.*)\]\n", text).group(1)
        items = [x.strip().strip("'") for x in paths.split(",")]
        self.assertEqual(["**", "!**/*.md"], items[:2])
        self.assertEqual(sorted(c.CI_MARKDOWN), sorted(items[2:]))

    def test_markdown_that_tests_or_the_tier_rule_read_is_not_docs_only(self):
        # (review of #1469: these got a docs-only green full-ci although a test or the tier rule reads them)
        for p in ("docs/OPERATIONS.md", "docs/ROBUSTNESS_SWEEP.md", "docs/internal/design/EXACT_FALLBACK_MONOMIALS.md",
                  "docs/internal/design/INDIRECT_PREDICATES.md", "docs/internal/design/MESHING2D_GOLDEN_FORMAT.md", "docs/internal/design/MESHING2D_CATALOGUE.md",
                  "docs/guides/boolean.md", "docs/guides/sub/x.md"):
            self.assertFalse(c.docs_only([p]), p)
            self.assertFalse(c.docs_only(["docs/x.md", p]), p)
        # every Markdown file of SHARED is CI Markdown (the list is derived from it)
        for s_ in c.SHARED:
            if s_.endswith(".md"):
                self.assertTrue(c.is_ci_markdown(s_), s_)

    def test_determinism_scope(self):
        self.assertTrue(c.scope(["tools/DeterminismHarness/Program.cs"])["determinism"])
        self.assertTrue(c.scope(["docs/examples/Ex.cs"])["determinism"])
        self.assertFalse(c.scope(["math/Vector3d.cs"])["determinism"])

    def test_docs_yml_posts_the_gate_only_for_docs_only_prs(self):
        with open(os.path.join(ROOT, ".github", "workflows", "docs.yml"), encoding="utf-8") as f:
            text = f.read()
        self.assertIn("statuses: write", text)
        self.assertIn("tools/ci_scope.py --docs-only", text)
        self.assertIn("context=full-ci", text)
        self.assertIn("steps.docs_only.outputs.docs_only == 'true'", text)
        # (review nit: a failed docs check posts failure, not a pending status)
        self.assertIn("OUTCOME: ${{ steps.check.outcome }}", text)
        self.assertIn('else state=failure', text)


class BenchmarkAnalysisStep(unittest.TestCase):
    """the step "Test the benchmark analysis" of the job linux-tools hung once until the job's limit (2026-12-23, PR 3400) and left no
    log: every program a test of that step starts has a time limit, so a repeat fails there and names the test"""

    def test_every_program_started_by_the_step_has_a_time_limit(self):
        import ast, glob
        with open(os.path.join(ROOT, ".github", "workflows", "ci.yml"), encoding="utf-8") as f:
            step = f.read().split("- name: Test the benchmark analysis")[1].split("\n  # ")[0]
        files = [s for s in re.findall(r"python3 (\S+\.py)", step)]
        for folder, pattern in re.findall(r"discover -s (\S+) -p '(\S+)'", step):
            files += [os.path.relpath(p, ROOT) for p in glob.glob(os.path.join(ROOT, folder, pattern))]
        self.assertGreater(len(set(files)), 15)
        untimed = []
        for path in sorted(set(files)):
            with open(os.path.join(ROOT, path), encoding="utf-8") as f:
                tree = ast.parse(f.read())
            for n in ast.walk(tree):
                if (isinstance(n, ast.Call) and ast.unparse(n.func) in ("subprocess.run", "subprocess.call", "subprocess.check_call",
                                                                       "subprocess.check_output")
                        and not any(k.arg == "timeout" for k in n.keywords)):
                    untimed.append(f"{path}:{n.lineno}")
        self.assertEqual([], untimed)


class Z3PilotPaths(unittest.TestCase):
    """.github/workflows/z3-pilot.yml runs when a source that a proof reads changes (2026-12-23: four such files started no run)"""

    def test_every_source_of_a_proof_contract_starts_the_z3_run(self):
        import glob, subprocess
        files = set(subprocess.run(["git", "-C", ROOT, "ls-files", "*.cs", "*.spec"], capture_output=True, text=True, check=True,
                                   timeout=60).stdout.splitlines())
        by_name = {}
        for f in files:
            by_name.setdefault(os.path.basename(f), []).append(f)
        sources = {}
        for path in glob.glob(os.path.join(ROOT, "tools", "Z3Pilot", "*.py")):
            with open(path, encoding="utf-8") as f:
                text = f.read()
            # every quoted name of a source, however the path around it is built: by its path, else every file of that name
            for name in re.findall(r"""['"]([\w./-]+\.(?:cs|spec))['"]""", text):
                for source in [name] if name in files else by_name.get(os.path.basename(name), []):
                    sources.setdefault(source, os.path.basename(path))
        self.assertGreater(len(sources), 40)
        with open(os.path.join(ROOT, ".github", "workflows", "z3-pilot.yml"), encoding="utf-8") as f:
            paths = f.read().split("    paths:\n")[1].split("workflow_dispatch")[0]
        patterns = [re.escape(p).replace(r"\*\*", ".*").replace(r"\*", "[^/]*") for p in re.findall(r"^\s*- '([^']+)'", paths, re.M)]
        missing = [f"{s} (read by {by})" for s, by in sorted(sources.items()) if not any(re.fullmatch(p, s) for p in patterns)]
        self.assertEqual([], missing)

        # check_pilot_obligations.read_source reads the sources it names together with their partial files: a split adds such a file
        with open(os.path.join(ROOT, "tools", "Z3Pilot", "check_pilot_obligations.py"), encoding="utf-8") as f:
            stems = [n[:-3] for n in re.findall(r"""['"]([\w./-]+\.cs)['"]""", f.read()) if n in files]
        self.assertGreater(len(stems), 1)
        parts = [s for s in sorted(files) if any(s.startswith(stem + ".") for stem in stems)]
        self.assertEqual([], [s for s in parts if not any(re.fullmatch(p, s) for p in patterns)])


class Quick(unittest.TestCase):
    def _net48_builds_bytes(self):
        import io
        raw = io.BytesIO()
        out = io.TextIOWrapper(raw, encoding="utf-8", newline="\r\n")
        old_out, old_in = sys.stdout, sys.stdin
        sys.stdout, sys.stdin = out, io.StringIO("global.json\n")
        try:
            c.main(["--net48-builds"])
            out.flush()
        finally:
            sys.stdout, sys.stdin = old_out, old_in
        return raw.getvalue()

    """tools/ci_scope.py --quick: the net10.0 test classes of the changed areas."""

    def setUp(self):
        import tempfile
        self.root = tempfile.mkdtemp()
        self.addCleanup(__import__("shutil").rmtree, self.root)

    def write(self, path, text):
        full = os.path.join(self.root, path)
        os.makedirs(os.path.dirname(full), exist_ok=True)
        with open(full, "w", encoding="utf-8") as f:
            f.write(text)

    def case(self, cls, uses=""):
        return "namespace g3.Tests {\n public class %s {\n  [Fact] public void A() { %s }\n }\n}\n" % (cls, uses)

    def quick(self, *paths):
        return c.quick_tests(paths, root=self.root)

    def test_a_changed_test_file_runs_its_classes(self):
        self.write(c.TEST_DIR + "FooTests.cs", self.case("FooTests") + "class Helper {}\n")
        r = self.quick(c.TEST_DIR + "FooTests.cs")
        self.assertIn("FooTests", r["classes"])
        self.assertNotIn("Helper", r["classes"])
        self.assertFalse(r["broad"])
        self.assertTrue(set(c.SMOKE) <= set(r["classes"]))

    def test_a_partial_class_file_gives_its_class(self):
        self.write(c.TEST_DIR + "FooTestsExtra.cs", "// class NotThis\n" + self.case("FooTestsExtra"))
        self.assertIn("FooTestsExtra", self.quick(c.TEST_DIR + "FooTestsExtra.cs")["classes"])
        self.assertNotIn("NotThis", self.quick(c.TEST_DIR + "FooTestsExtra.cs")["classes"])

    def test_a_library_file_runs_the_tests_that_use_its_types(self):
        self.write("mesh_ops/Widget.cs", "namespace g3 {\n public class Widget {\n  class Before {}\n }\n}\n")
        self.write(c.TEST_DIR + "WidgetTests.cs", self.case("WidgetTests", "new Widget();"))
        self.write(c.TEST_DIR + "OtherTests.cs", self.case("OtherTests", "Widget w;"))
        self.write(c.TEST_DIR + "UnrelatedTests.cs", self.case("UnrelatedTests", "Before b; Widgets x;"))
        r = self.quick("mesh_ops/Widget.cs")
        self.assertIn("WidgetTests", r["classes"])
        self.assertIn("OtherTests", r["classes"])
        self.assertNotIn("UnrelatedTests", r["classes"])      # (a nested type and a longer word do not count)
        self.assertFalse(r["broad"])

    def test_a_demo_file_runs_no_library_tests(self):
        # a demo file such as demos/G3Demos/Demos/RepairDemo.cs declares eg `public static class Shapes`; before demos/ was a tool
        # directory its types were matched against the tests (about 13 unrelated classes for a demos-only change)
        self.write("demos/G3Demos/Demos/RepairDemo.cs", "namespace G3Demos.Demos {\n public static class Shapes { }\n}\n")
        self.write(c.TEST_DIR + "ShapesTests.cs", self.case("ShapesTests", "Shapes.X();"))
        r = self.quick("demos/G3Demos/Demos/RepairDemo.cs")
        self.assertNotIn("ShapesTests", r["classes"])
        self.assertFalse(r["broad"])

    def pair(self, use="Widget w;"):
        """Widget, used by the library class Gadget, which has tests of its own that do not name Widget"""
        self.write("mesh_ops/Widget.cs", "namespace g3 { public class Widget { } }\n")
        self.write("mesh_ops/Gadget.cs", "namespace g3 { public class Gadget { void F() { %s } } }\n" % use)
        self.write(c.TEST_DIR + "GadgetCacheTests.cs", self.case("GadgetCacheTests", "new Gadget();"))

    def test_the_own_tests_of_a_library_user_run(self):
        # (2026-12-23, #3467: a change to PointCloudNormals did not run PointCloudSurface's tests, and two of them failed)
        self.pair()
        self.write(c.TEST_DIR + "ScenarioTests.cs", self.case("ScenarioTests", "Gadget g;"))
        r = self.quick("mesh_ops/Widget.cs")
        self.assertIn("GadgetCacheTests", r["classes"])
        self.assertEqual(["GadgetCacheTests"], r["indirect"])   # (the classes named after the user, not every test that names it)

    def test_a_user_without_tests_named_after_it_runs_the_tests_that_name_it(self):
        self.write("mesh_ops/Widget.cs", "namespace g3 { public class Widget { } }\n")
        self.write("mesh_ops/Gadget.cs", "namespace g3 { public class Gadget { Widget w; } }\n")
        self.write(c.TEST_DIR + "ScenarioTests.cs", self.case("ScenarioTests", "Gadget g;"))
        self.assertIn("ScenarioTests", self.quick("mesh_ops/Widget.cs")["classes"])

    def test_a_type_named_only_in_a_comment_is_not_a_use(self):
        self.pair(use="/// <see cref=\"Widget\"/> // a Widget\n")
        self.assertNotIn("GadgetCacheTests", self.quick("mesh_ops/Widget.cs")["classes"])

    def test_each_file_is_searched_for_class_names_once(self):
        # a batch of 69 files asked for the class names of each test file up to 100 times: 3 min 20 s of the 30 minutes of the job windows-net10 (2026-12-27)
        class Counting:
            asked = []

            def finditer(self, text):
                self.asked.append(text)
                return regex.finditer(text)
        regex = c._CLASS
        for f in (c.declared_types, c.test_classes_of):
            getattr(f, "cache_clear", lambda: None)()
        c._CLASS = Counting()
        try:
            c.quick_tests(["mesh_ops/MeshRobustRepairHollows.cs", "mesh_ops/MeshAutoRepair.cs", "mesh_ops/MeshPostRepairCleanup.cs"], ROOT)
        finally:
            c._CLASS = regex
        self.assertGreater(len(Counting.asked), 0)
        self.assertEqual(len(Counting.asked), len(set(Counting.asked)))

    def test_indirect_users_are_followed_one_level(self):
        self.pair()
        self.write("mesh_ops/Third.cs", "namespace g3 { public class Third { Gadget g; } }\n")
        self.write(c.TEST_DIR + "ThirdTests.cs", self.case("ThirdTests", "new Third();"))
        self.assertNotIn("ThirdTests", self.quick("mesh_ops/Widget.cs")["classes"])

    def test_a_type_with_many_library_users_leaves_them_to_the_full_run(self):
        self.pair()
        for i in range(c.MAX_LIBRARY_USERS - 1):
            self.write("mesh_ops/User%d.cs" % i, "namespace g3 { public class User%d { Widget w; } }\n" % i)
        self.assertIn("GadgetCacheTests", self.quick("mesh_ops/Widget.cs")["classes"])       # (exactly the limit)
        self.write("mesh_ops/OneMore.cs", "namespace g3 { public class OneMore { Widget w; } }\n")
        r = self.quick("mesh_ops/Widget.cs")
        self.assertNotIn("GadgetCacheTests", r["classes"])
        self.assertIn("left to the full run", c.quick_summary(r))

    def test_the_point_cloud_pair_of_3467(self):
        r = c.quick_tests(["mesh_ops/PointCloudNormals.cs"])
        self.assertIn("PointCloudSurfaceNodeCacheTests", r["classes"])
        self.assertIn("PointCloudSurfaceTests", r["classes"])

    def test_a_partial_library_file_counts_for_its_class(self):
        self.write("mesh_ops/WidgetIncremental.cs", "namespace g3 { public partial class Widget { } }\n")
        self.write(c.TEST_DIR + "OtherTests.cs", self.case("OtherTests", "Widget w;"))
        self.assertIn("OtherTests", self.quick("mesh_ops/WidgetIncremental.cs")["classes"])

    def test_the_quick_job_leaves_out_the_library_users_of_a_widely_used_type_only(self):
        # (2026-12-27, PR 4305: a comment in a file of such a type selected 187 classes)
        self.pair()
        for i in range(c.MAX_CLASSES + 1):
            self.write(c.TEST_DIR + "User%dTests.cs" % i, self.case("User%dTests" % i, "Widget w;"))
        wide = c.quick_tests(["mesh_ops/Widget.cs"], root=self.root)
        self.assertTrue(wide["broad"])
        self.assertIn("GadgetCacheTests", wide["classes"])     # (the full stage's selections keep them)
        narrow = c.quick_tests(["mesh_ops/Widget.cs"], root=self.root, narrow=True)
        self.assertNotIn("GadgetCacheTests", narrow["classes"])
        self.assertIn("left to the full stage", c.quick_summary(narrow))
        os.remove(os.path.join(self.root, c.TEST_DIR + "User0Tests.cs"))     # (30 test files: not widely used)
        self.assertIn("GadgetCacheTests", c.quick_tests(["mesh_ops/Widget.cs"], root=self.root, narrow=True)["classes"])

    def test_only_the_quick_stage_narrows(self):
        # (on what each command asks of quick_tests, not on the live library: which file narrows there changes with every batch)
        import contextlib, io
        from unittest import mock
        asked = []

        def fake(paths, narrow=False):
            asked.append(narrow)
            return {"classes": ["ATests"], "global": [], "indirect": [], "broad": False, "notes": []}

        for argv in (["--quick"], ["--platform"], ["--net48", "pr"]):
            with mock.patch.object(c, "quick_tests", fake), mock.patch.object(sys, "stdin", io.StringIO("mesh_ops/Widget.cs\n")), \
                    contextlib.redirect_stdout(io.StringIO()):
                self.assertEqual(0, c.main(argv))
        self.assertEqual([True, False, False], asked)

    def test_a_widely_used_type_is_broad(self):
        self.write("math/Vector.cs", "namespace g3 { public struct Vector { } }\n")
        for i in range(c.MAX_CLASSES + 1):
            self.write(c.TEST_DIR + "Use%dTests.cs" % i, self.case("Use%dTests" % i, "Vector v;"))
        self.write(c.TEST_DIR + "VectorTests.cs", self.case("VectorTests", "Vector v;"))
        r = self.quick("math/Vector.cs")
        self.assertTrue(r["broad"])
        self.assertEqual(sorted(set(c.SMOKE) | {"VectorTests"}), r["classes"])
        self.assertIn("Broad change: smoke set only", c.quick_summary(r))

    def test_a_widely_used_mesh_type_also_takes_the_classes_named_without_mesh(self):
        # (#3968: RobustRepair...Tests are tests of MeshRobustRepair; Editor is too short, it would match other types' tests)
        self.write("mesh_ops/MeshWidgetFix.cs", "namespace gs { public class MeshWidgetFix { } }\n")
        self.write("mesh_ops/MeshEditor.cs", "namespace gs { public class MeshEditor { } }\n")
        for i in range(c.MAX_CLASSES + 1):
            self.write(c.TEST_DIR + "Use%dTests.cs" % i, self.case("Use%dTests" % i, "MeshWidgetFix w; MeshEditor e;"))
        for name in ("WidgetFixHoleTests", "MeshWidgetFixTests", "OtherWidgetFixTests", "EditorTests"):
            self.write(c.TEST_DIR + name + ".cs", self.case(name, "MeshWidgetFix w; MeshEditor e;"))
        r = self.quick("mesh_ops/MeshWidgetFix.cs")
        self.assertTrue(r["broad"])
        self.assertEqual(sorted(set(c.SMOKE) | {"MeshWidgetFixTests", "WidgetFixHoleTests"}), r["classes"])
        self.assertEqual(sorted(c.SMOKE), self.quick("mesh_ops/MeshEditor.cs")["classes"])

    def test_harness_build_settings_and_data_are_broad(self):
        for p in (c.TEST_DIR + "Harness/Oracle.cs", "geometry3Sharp_netstandard.csproj", "BannedSymbols.txt",
                  c.TEST_DIR + "geometry3Sharp.Tests.csproj"):
            r = self.quick(p)
            self.assertTrue(r["broad"], p)
            self.assertEqual(sorted(c.SMOKE), r["classes"], p)

    def test_tools_docs_and_other_projects_run_no_test(self):
        for p in ("tools/a.py", "docs/x.md", "benchmarks/B/Program.cs", "tests/g3cli.Tests/A.cs", "addons/geometry3Sharp.Clipper2/X.cs"):
            r = self.quick(p)
            self.assertEqual([], r["classes"], p)
            self.assertFalse(r["broad"], p)
        self.assertEqual("", c.quick_filter([]))

    def test_files_the_tests_read_and_doc_examples(self):
        self.assertIn("DocExamplesTests", self.quick("docs/OPERATIONS.md")["classes"])
        self.assertIn("DocExamplesTests", self.quick("docs/examples/Ex.cs")["classes"])
        self.assertIn("RobustnessSweepTests", self.quick("docs/ROBUSTNESS_SWEEP.md")["classes"])
        # (#2346) the output is read by bash on Windows: "\n" line ends even where Python's stdout writes "\r\n" (a Windows stdout,
        # simulated by a TextIOWrapper with newline "\r\n"); a "\r" made -p:BenchNet48=true arrive as "true\r" (NETSDK1005 in #2341)
        import io
        for args, stdin in ((["--net48-builds"], "global.json\n"), (["--quick"], "math/Vector3d.cs\n"), (["--net48", "pr"], "math/Vector3d.cs\n"),
                            (["--platform"], ""), ([], "global.json\n")):
            raw = io.BytesIO()
            out = io.TextIOWrapper(raw, encoding="utf-8", newline="\r\n")
            old_out, old_in = sys.stdout, sys.stdin
            sys.stdout, sys.stdin = out, io.StringIO(stdin)
            try:
                self.assertEqual(0, c.main(args))
                out.flush()
            finally:
                sys.stdout, sys.stdin = old_out, old_in
            data = raw.getvalue()
            self.assertTrue(data.endswith(b"\n"), args)
            self.assertNotIn(b"\r", data, args)
        self.assertIn(b"BenchNet48=true\n", self._net48_builds_bytes())
        # global.json (the SDK pin) is read by ToolchainPinTests; it also counts as a build file of every project (full library CI)
        self.assertIn("ToolchainPinTests", self.quick("global.json")["classes"])
        self.assertTrue(c.scope(["global.json"])["library"])

    def test_a_deleted_file_is_left_to_the_build(self):
        r = self.quick("mesh_ops/Gone.cs")
        self.assertFalse(r["broad"])
        self.assertEqual(sorted(c.SMOKE), r["classes"])

    def test_the_filter(self):
        f = c.quick_filter(["BTests", "ATests"])
        self.assertEqual("(FullyQualifiedName~.ATests.|FullyQualifiedName~+ATests.|FullyQualifiedName~.BTests.|FullyQualifiedName~+BTests.)"
                         "&Category!=Slow&Category!=Nightly", f)
        # (a class of the global namespace has the FullyQualifiedName `C.M`)
        self.assertEqual("(FullyQualifiedName~GTests.)&Category!=Slow&Category!=Nightly", c.quick_filter(["GTests"], ["GTests"]))

    def test_the_platform_filter(self):
        # the fixed set always, as class-name prefixes, plus the quick classes; never empty; without Slow and Nightly
        fixed = "FullyQualifiedName~.Quad|FullyQualifiedName~.CrossField|FullyQualifiedName~.PureQuad|" \
                "FullyQualifiedName~.QuadFixtureInput|FullyQualifiedName~.CoreMath"
        self.assertEqual("(" + fixed + ")&Category!=Slow&Category!=Nightly", c.platform_filter())
        self.assertEqual("(" + fixed + "|FullyQualifiedName~.ATests.|FullyQualifiedName~+ATests.)&Category!=Slow&Category!=Nightly", c.platform_filter(["ATests"]))
        # each prefix names existing test classes (a renamed class would silently drop out of the leg)
        names = {t for f in c.test_files(ROOT) for t in c.test_classes_of(c._read(ROOT, f))}
        for p in c.PLATFORM_PREFIXES:
            self.assertTrue(any(n.startswith(p) for n in names), p)

    def test_a_class_without_a_namespace_is_marked_global(self):
        self.write(c.TEST_DIR + "Spatial/GTests.cs", "using Xunit;\npublic class GTests {\n [Fact] public void A() {}\n}\n")
        self.write(c.TEST_DIR + "NTests.cs", self.case("NTests"))
        r = self.quick(c.TEST_DIR + "Spatial/GTests.cs", c.TEST_DIR + "NTests.cs")
        self.assertEqual(["GTests"], r["global"])
        self.assertIn("GTests", r["classes"])
        real = c.quick_tests([c.TEST_DIR + "Spatial/NtsQuadtreeComparisonTests.cs"])
        self.assertIn("NtsQuadtreeComparisonTests", real["global"])

    def test_the_smoke_classes_exist_and_are_not_slow(self):
        files = c.test_files(ROOT)
        for cls in c.SMOKE:
            hits = [f for f in files if cls in c.test_classes_of(open(os.path.join(ROOT, f), encoding="utf-8").read())]
            self.assertTrue(hits, cls)
            for f in hits:
                self.assertNotIn('"Slow"', open(os.path.join(ROOT, f), encoding="utf-8").read(), cls)

    def test_on_the_real_tree(self):
        r = c.quick_tests(["mesh_ops/MeshRoundingRepair.cs"])
        self.assertIn("MeshRoundingRepairTests", r["classes"])
        self.assertLessEqual(len(r["classes"]), c.MAX_CLASSES + len(c.SMOKE) + 20)

    def test_cli(self):
        import subprocess
        out = subprocess.run([sys.executable, os.path.join(ROOT, "tools", "ci_scope.py"), "--quick"], input="tools/a.py\n",
                             capture_output=True, text=True, check=True).stdout.splitlines()
        self.assertEqual(["filter=", "broad=false"], out)

    def test_the_repair_tests_and_the_note_on_the_real_tree(self):
        # (#3968: the selection left these out, and a script that read only `filter=` did not see that it was not complete)
        import subprocess
        r = subprocess.run([sys.executable, os.path.join(ROOT, "tools", "ci_scope.py"), "--quick"], input="mesh_ops/MeshRobustRepair.cs\n",
                           capture_output=True, text=True, check=True)
        self.assertIn("RobustRepairWrapLostPartRetryTests", r.stdout)
        self.assertIn("note: `mesh_ops/MeshRobustRepair.cs`: ", r.stderr)
        self.assertEqual(["filter", "broad"], [line.split("=")[0] for line in r.stdout.splitlines()])


class Scope(unittest.TestCase):
    def test_library_and_tests_run_everything(self):
        for p in ("math/Vector2d.cs", "tests/geometry3Sharp.Tests/FooTests.cs", ".github/workflows/ci.yml",
                  "geometry3Sharp_netstandard.csproj", "BannedSymbols.txt", "addons/geometry3Sharp.Clipper2/X.cs",
                  "tests/g3cli.Tests/A.cs", "docs/internal/design/FIXED_WIDTH_EXACT_POINTS.md", "docs/examples/Ex.cs",
                  "docs/OPERATIONS.md", "docs/ROBUSTNESS_SWEEP.md", "docs/internal/design/DETERMINISM_PROOF.md"):
            self.assertTrue(c.scope([p])["library"], p)

    def test_tools_benchmarks_docs_only(self):
        for p in ("tools/new_tests_on_base.py", "tools/ReaderFuzzPilot/a.py", "benchmarks/MeshRepairBenchmark/x.py",
                  "benchmarks/TerrainBenchmark/Program.cs", "docs/internal/design/OTHER.md", "tools/g3cli/Program.cs",
                  "tools/PredicateCompiler/Program.cs", "benchmarks/Meshing2Benchmark/Program.cs"):
            self.assertFalse(c.scope([p])["library"], p)

    def test_the_pages_workflow_is_not_library(self):
        # the Pages deploy of the demos builds and checks the demos only; every other workflow still counts as library
        self.assertFalse(c.scope([".github/workflows/pages.yml"])["library"])
        self.assertTrue(c.scope([".github/workflows/pages.yml", ".github/workflows/ci.yml"])["library"])
        self.assertTrue(c.scope([".github/workflows/docs.yml"])["library"])

    def test_the_remesh_quality_workflow_is_not_library(self):
        # the manual Thingi10K remesh benchmark runs the benchmark only, no library test
        self.assertFalse(c.scope([".github/workflows/remesh-quality.yml"])["library"])
        self.assertTrue(c.scope([".github/workflows/remesh-quality.yml", "mesh/Remesher.cs"])["library"])

    def test_demos_are_not_library(self):
        # the browser demos (demos/G3Demos) only reference the library: a change there runs no library suite, and the quick
        # stage does not map its file names (eg Demos/Core.cs) to test classes
        # (Core.cs, ComplexShapes.cs and DigChunks.cs are the exception: the test project compiles them, so they are SHARED)
        for p in ("demos/G3Demos/Demos/RepairDemo.cs", "demos/G3Demos/Pages/DemoPage.razor", "demos/G3Demos/wwwroot/index.html",
                  "demos/G3Demos/G3Demos.csproj", "demos/G3Demos/e2e/cases.json"):
            self.assertFalse(c.scope([p])["library"], p)

    def test_shared_files_count_as_library(self):
        for p in ("benchmarks/QuadtreeBenchmark/Q.cs", "benchmarks/Meshing2Benchmark/Oracle/O.cs",
                  "benchmarks/Meshing2Benchmark/golden/m3.json", "tools/analyzers/G3ExactCodeAnalyzers/A.cs",
                  "tools/PredicateCompiler/Compiler.cs", "tools/g3cli/TrianglePolyFormat.cs",
                  "demos/G3Demos/Demos/Core.cs", "demos/G3Demos/Demos/DigChunks.cs", "demos/G3Demos/Demos/DigGame.cs", "demos/G3Demos/Demos/MineGame.cs", "demos/G3Demos/Demos/TunnelBoring.cs", "demos/G3Demos/Demos/TunnelGeology.cs", "demos/G3Demos/Demos/TunnelStability.cs", "demos/G3Demos/Demos/TunnelNav.cs", "demos/G3Demos/Demos/TunnelChallenge.cs", "demos/G3Demos/Demos/TunnelShare.cs", "demos/G3Demos/Demos/ComplexShapes.cs"):
            self.assertTrue(c.scope([p])["library"], p)

    def test_one_library_file_among_tools_runs_everything(self):
        self.assertTrue(c.scope(["tools/a.py", "math/Vector2d.cs", "docs/x.md"])["library"])

    def test_g3cli_and_ps1(self):
        r = c.scope(["tools/g3cli/Program.cs"])
        self.assertEqual((r["library"], r["g3cli"], r["ps1"]), (False, True, False))
        r = c.scope(["benchmarks/MeshRepairBenchmark/test_validity_reporting.ps1"])
        self.assertEqual((r["library"], r["g3cli"], r["ps1"]), (False, False, True))
        for path in ("benchmarks/net48-compare/run.ps1", "benchmarks/BooleanComparison/Program.cs", "benchmarks/SmallInputWrapBenchmark/Program.cs"):
            r = c.scope([path])
            self.assertEqual((r["library"], r["g3cli"], r["ps1"]), (False, False, True), path)
        r = c.scope(["tools/new_tests_on_base.py"])
        self.assertEqual((r["library"], r["g3cli"], r["ps1"]), (False, False, False))

    def test_empty_change_list_is_not_a_library_change(self):
        self.assertFalse(c.scope([])["library"])


class SharedListIsComplete(unittest.TestCase):
    """Every file a test project or the library project includes from tools/, benchmarks/ or docs/ is on the list."""

    def test_included_paths_are_shared(self):
        # (tests/g3cli.Tests includes tools/g3cli: its tests run when that changes, the g3cli output)
        projects = [p for p in glob.glob(os.path.join(ROOT, "tests", "*", "*.csproj")) if "g3cli.Tests" not in p]
        projects.append(os.path.join(ROOT, "geometry3Sharp_netstandard.csproj"))
        problems = []
        for proj in projects:
            base = os.path.dirname(proj)
            text = open(proj, encoding="utf-8").read()
            for m in re.finditer(r'(?:Include|Update)="([^"]+)"', text):
                inc = m.group(1).replace("\\", "/")
                if "%(" in inc and "*" not in inc:
                    continue
                full = os.path.normpath(os.path.join(base, inc.split("*")[0]))
                rel = os.path.relpath(full, ROOT).replace("\\", "/")
                if not rel.startswith(c.TOOL_DIRS):
                    continue
                probe = rel if not inc.endswith("*.cs") and "*" not in inc else rel.rstrip("/") + "/probe"
                if inc.split("*")[0].endswith("/") or "*" in inc:
                    probe = rel.rstrip("/") + "/probe"
                if not c.affects_library_tests(probe):
                    problems.append(f"{os.path.relpath(proj, ROOT)}: {inc}")
        self.assertEqual(problems, [], "add these to SHARED in tools/ci_scope.py")


if __name__ == "__main__":
    unittest.main()


class Net48Builds(unittest.TestCase):
    """the net48 builds of the quick stage (owner 2026-12-06, #2270): the projects come from the csproj files, a change maps to them"""

    @classmethod
    def setUpClass(cls):
        cls.projects = {p["project"]: p for p in c.net48_projects()}

    def builds(self, *paths):
        return {p: props for p, props in c.net48_builds(list(paths))}

    def test_the_net48_capable_projects_are_read_from_the_csproj_files(self):
        bc = "benchmarks/BooleanComparison/BooleanComparison.csproj"
        self.assertEqual(self.projects[bc]["props"], ["-p:BenchNet48=true"])
        # a TestNet48 switch next to a Windows test is a switch too
        self.assertEqual(self.projects["benchmarks/QuadtreeBenchmark/QuadtreeBenchmark.csproj"]["props"], ["-p:TestNet48=true"])
        self.assertEqual(self.projects["tools/DeterminismHarness/DeterminismHarness.csproj"]["props"], ["-p:TestNet48=true"])
        # a Windows-only condition cannot be built on Linux; the library and the test projects belong to the job netstandard
        for name in ("benchmarks/CoreMathBenchmark/CoreMathBenchmark.csproj", "benchmarks/Meshing2Benchmark/Meshing2Benchmark.csproj",
                     "benchmarks/MeshMeshCutContactBenchmark/MeshMeshCutContactBenchmark.csproj", "geometry3Sharp_netstandard.csproj",
                     "tests/geometry3Sharp.Tests/geometry3Sharp.Tests.csproj", "tests/geometry3Sharp.Clipper2.Tests/geometry3Sharp.Clipper2.Tests.csproj"):
            self.assertNotIn(name, self.projects, name)

    def test_a_benchmark_only_change_is_not_library_but_selects_the_net48_build(self):
        # the #2270 case: library is false, so every `library == 'true'` step of the job netstandard is skipped; the net48 build
        # must not depend on it, and the PR leg must check out and set up without it
        p = "benchmarks/BooleanComparison/CertifyThingi.cs"
        self.assertFalse(c.scope([p])["library"])
        self.assertEqual(self.builds(p), {"benchmarks/BooleanComparison/BooleanComparison.csproj": ["-p:BenchNet48=true"]})
        with open(os.path.join(ROOT, ".github", "workflows", "ci.yml"), encoding="utf-8") as f:
            text = f.read()
        job = re.search(r"\n  netstandard:\n(.*?)(?=\n  [a-z0-9-]+:\n)", text, re.S).group(1)
        step = re.search(r"- name: Which net48-capable projects changed\n(.*?)(?=\n      - name:)", job, re.S).group(1)
        self.assertIn("if: matrix.shard == 'pr' && matrix.first && github.event_name == 'pull_request'\n", step)
        self.assertNotIn("library", step)
        self.assertIn("git diff --name-only", step)
        for use in ("actions/checkout@v4", "actions/setup-dotnet@v4"):
            i = job.index("- uses: " + use)
            self.assertIn("matrix.shard == 'pr'", job[i:i + 250], use)

    def test_every_csproj_that_lists_net48_is_either_listed_or_has_a_reason(self):
        listed = set(self.projects)
        for rel in c.csproj_files():
            with open(os.path.join(ROOT, rel), encoding="utf-8") as f:
                text = f.read()
            if "net48" not in re.sub(r"<!--.*?-->", "", text, flags=re.S):
                continue
            if rel in listed or rel == c.LIBRARY_PROJECT or rel.startswith(c.NET48_COVERED):
                continue
            conds = re.findall(r"<TargetFrameworks?[^>]*Condition=\"([^\"]*)\"[^>]*>[^<]*net48", text)
            self.assertTrue(conds and all("== 'true'" not in x for x in conds), rel + " lists net48 and is neither listed nor Windows-only")

    def test_a_changed_source_of_the_project_selects_its_build_only(self):
        self.assertEqual(self.builds("benchmarks/BooleanComparison/CertifyThingi.cs"),
                         {"benchmarks/BooleanComparison/BooleanComparison.csproj": ["-p:BenchNet48=true"]})
        self.assertEqual(self.builds("benchmarks/BooleanComparison/BooleanComparison.csproj", "benchmarks/BooleanComparison/Certify.cs"),
                         {"benchmarks/BooleanComparison/BooleanComparison.csproj": ["-p:BenchNet48=true"]})

    def test_docs_scripts_data_net10_only_projects_the_library_and_the_test_projects_select_nothing(self):
        for path in ("benchmarks/BooleanComparison/README.md", "benchmarks/BooleanComparison/data/certify_thingi.py", "docs/internal/qa/ci-and-gates.md",
                     "benchmarks/TerrainBenchmark/Program.cs", "mesh_ops/MeshOffset.cs", "tests/geometry3Sharp.Tests/MeshOffsetTests.cs",
                     "tests/geometry3Sharp.Tests/Harness/Allocations.cs", ".github/workflows/ci.yml", "benchmarks/BooleanComparison/results/run.jsonl"):
            self.assertEqual(self.builds(path), {}, path)

    def test_a_linked_source_a_shared_import_and_a_root_build_file_select_their_projects(self):
        bc = "benchmarks/BooleanComparison/BooleanComparison.csproj"
        # BooleanComparison compiles the certificate of the test harness
        self.assertIn(bc, self.builds("tests/geometry3Sharp.Tests/Harness/BooleanCertificate.cs"))
        self.assertIn(bc, self.builds("tests/geometry3Sharp.Tests/Harness/BooleanCertificate.Coverage.cs"))
        # the props and the shims of the BenchNet48 projects
        shared = self.builds("benchmarks/net48-compare/NetCompat.cs")
        self.assertIn(bc, shared)
        self.assertTrue(all(p == "-p:BenchNet48=true" for props in shared.values() for p in props))
        self.assertGreaterEqual(len(shared), 5)
        self.assertEqual(self.builds("benchmarks/net48-compare/README.md"), {})
        # a root build file changes every project
        self.assertEqual(set(self.builds("global.json")), set(self.projects))

    def test_the_parser_on_a_synthetic_tree(self):
        import tempfile
        with tempfile.TemporaryDirectory() as d:
            def proj(rel, body):
                os.makedirs(os.path.dirname(os.path.join(d, rel)), exist_ok=True)
                with open(os.path.join(d, rel), "w") as f:
                    f.write("<Project Sdk=\"Microsoft.NET.Sdk\">" + body + "</Project>")
            proj("a/A.csproj", "<PropertyGroup><TargetFrameworks>net10.0;net48</TargetFrameworks></PropertyGroup>")
            proj("b/B.csproj", "<PropertyGroup><TargetFrameworks Condition=\"'$(X48)' == 'true'\">net10.0;net48</TargetFrameworks></PropertyGroup>"
                 "<ItemGroup><Compile Include=\"..\\shared\\S.cs\" /><ProjectReference Include=\"..\\dep\\Dep.csproj\" /></ItemGroup>")
            proj("w/W.csproj", "<PropertyGroup><TargetFrameworks Condition=\"$([MSBuild]::IsOSPlatform('Windows'))\">net10.0;net48</TargetFrameworks></PropertyGroup>")
            proj("o/O.csproj", "<PropertyGroup><TargetFrameworks Condition=\"'$(OS)' == 'Windows_NT' Or '$(Y48)' == 'true'\">net10.0;net48</TargetFrameworks></PropertyGroup>")
            proj("n/N.csproj", "<PropertyGroup><TargetFramework>net10.0</TargetFramework></PropertyGroup>")
            proj("and/AND.csproj", "<PropertyGroup><TargetFrameworks Condition=\"'$(P1)' == 'true' And '$(P2)' == 'true'\">net48</TargetFrameworks></PropertyGroup>")
            found = {p["project"]: p["props"] for p in c.net48_projects(d)}
            self.assertEqual(found, {"a/A.csproj": [], "b/B.csproj": ["-p:X48=true"], "o/O.csproj": ["-p:Y48=true"], "and/AND.csproj": ["-p:P1=true", "-p:P2=true"]})
            projs = c.net48_projects(d)
            sel = lambda *paths: sorted(p for p, _ in c.net48_builds(list(paths), d, projs))
            self.assertEqual(sel("shared/S.cs"), ["b/B.csproj"])              # a linked source
            self.assertEqual(sel("dep/Other.cs"), ["b/B.csproj"])             # a referenced project
            self.assertEqual(sel("a/x.cs"), ["a/A.csproj"])
            self.assertEqual(sel("a/readme.md", "w/W.cs", "n/N.cs", "zzz/q.cs"), [])

    def test_the_quick_job_builds_what_the_selection_prints(self):
        with open(os.path.join(ROOT, ".github", "workflows", "ci.yml"), encoding="utf-8") as f:
            text = f.read()
        quick = re.search(r"\n  quick:\n(.*?)(?=\n  [a-z0-9-]+:\n)", text, re.S).group(1)
        self.assertIn("tools/ci_scope.py --net48-builds", quick)
        self.assertRegex(quick, r"dotnet build \"\$project\" -c Release -f net48 \$props")
        self.assertIn("if: steps.net48.outputs.any == 'true'", quick)
        # the build of the library and of the test projects for net48 stays in the job netstandard (the projects the selection leaves out)
        net48 = re.search(r"\n  netstandard:\n(.*?)(?=\n  [a-z0-9-]+:\n)", text, re.S)
        self.assertIsNotNone(net48)
        self.assertIn("tests/geometry3Sharp.Tests -c Release -f net48", net48.group(1))
        self.assertIn("tests/geometry3Sharp.Clipper2.Tests -c Release -f net48", net48.group(1))
        # the full stage (merge gate full-ci) builds them too: quick does not run there, so both jobs carry the step
        for name, job in (("quick", quick), ("netstandard", net48.group(1))):
            self.assertIn("tools/ci_scope.py --net48-builds", job, name)
            self.assertRegex(job, r"dotnet build \"\$project\" -c Release -f net48 \$props", name)
            self.assertIn("if: steps.net48.outputs.any == 'true'", job, name)
