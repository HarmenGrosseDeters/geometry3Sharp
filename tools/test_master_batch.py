"""Unit tests of tools/master_batch.py and tools/master_bisect.py
(python3 -m unittest discover -s tools -p 'test_master_batch.py')."""

import os
import subprocess
import sys
import tempfile
import unittest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import master_batch as mb  # noqa: E402
import master_bisect as bis  # noqa: E402
import merge_train as mt  # noqa: E402

HEAD = "h" * 40
OLD = "a" * 40


def run(i, sha, branch="master", conclusion="success"):
    return {"id": i, "head_sha": sha, "head_branch": branch, "conclusion": conclusion}


def jobs(linux, **others):
    """the jobs of a run: the full stage with the given conclusion of linux (and of its shards linux-b and linux-c and of the
    netstandard shards), others as given"""
    out = {"scope": "success", "linux": linux, "linux-b": linux, "linux-c": linux, "netstandard": linux, "netstandard-b": linux, "netstandard-c": linux, "isolated": linux,
           "time-rule": linux}   # (no tier-rule job: it is a step of linux since 2026-12-08; a run before that passes tier_rule=...)
    out.update({k.replace("_", "-"): v for k, v in others.items()})
    return [{"name": k, "conclusion": v} for k, v in out.items() if v != "absent"]


class Decide(unittest.TestCase):
    def decide(self, runs, linux_of, diff=lambda a, b: ["math/Vector3d.cs"], run_id=None):
        return mb.decide(HEAD, runs, lambda r: jobs(linux_of[r["id"]]), diff, run_id)[:2]

    def test_head_already_tested_skips(self):
        full, reason = self.decide([run(2, HEAD)], {2: "success"})
        self.assertFalse(full)
        self.assertIn("already tested", reason)
        # a red run tested it too: running it again would not change the head's result (ShortenedRun: the batch then fails)
        self.assertFalse(self.decide([run(2, HEAD)], {2: "failure"})[0])

    def test_library_change_since_the_last_tested_head_runs(self):
        full, reason = self.decide([run(3, HEAD), run(2, OLD)], {3: "skipped", 2: "success"})
        self.assertTrue(full)
        self.assertIn(OLD[:10], reason)

    def test_cancelled_or_skipped_runs_are_not_tested_ones(self):
        # (the newest run on the head was cancelled or was a skipped batch: the search goes on to OLD)
        for linux in ("cancelled", "skipped", None):
            full, reason = self.decide([run(3, HEAD), run(2, OLD)], {3: linux, 2: "success"})
            self.assertTrue(full, linux)

    def test_only_markdown_since_skips(self):
        full, reason = self.decide([run(2, OLD)], {2: "success"}, diff=lambda a, b: ["docs/x.md", "README.md"])
        self.assertFalse(full)
        self.assertIn("only Markdown", reason)
        # Markdown that a test reads: full
        self.assertTrue(self.decide([run(2, OLD)], {2: "success"}, diff=lambda a, b: ["docs/x.md", "docs/OPERATIONS.md"])[0])

    def test_tools_and_benchmarks_run_without_the_library_suites(self):
        # (review: the tool tests, benchmark builds and the error bound audit of linux must run on master for tools-only merges)
        full, reason, suites = mb.decide(HEAD, [run(2, OLD)], lambda r: jobs("success"),
                                         lambda a, b: ["docs/x.md", "tools/a.py", "benchmarks/B/P.cs"])
        self.assertTrue(full)
        self.assertEqual((False, False, False), (suites["library"], suites["g3cli"], suites["ps1"]))
        self.assertIn("library suites skipped", reason)
        full, _, suites = mb.decide(HEAD, [run(2, OLD)], lambda r: jobs("success"), lambda a, b: ["math/Vector3d.cs"])
        self.assertTrue(suites["library"])
        # (a run without a diff behind it tests everything)
        self.assertIsNone(mb.decide(HEAD, [], lambda r: [], lambda a, b: [])[2])

    def test_a_red_last_run_runs_the_library_suites(self):
        # (re-review N2: a tools-only batch after a red library run must not skip the library and report green)
        red = lambda r: jobs("success", netstandard_b="failure")
        full, reason, suites = mb.decide(HEAD, [run(2, OLD)], red, lambda a, b: ["tools/a.py"])
        self.assertTrue(full)
        self.assertTrue(suites["library"] and suites["g3cli"] and suites["ps1"])
        self.assertIn("red", reason)
        # a green last run keeps the tools-only scope
        self.assertFalse(mb.decide(HEAD, [run(2, OLD)], lambda r: jobs("success"), lambda a, b: ["tools/a.py"])[2]["library"])
        # and a red run on an unchanged head is still not repeated
        self.assertFalse(mb.decide(HEAD, [run(2, HEAD)], red, lambda a, b: [])[0])

    def test_a_run_counts_as_tested_only_with_every_full_stage_job(self):
        # (review: linux green and a netstandard shard cancelled or timed out is not a tested head)
        self.assertTrue(mb.tested(jobs("success")))
        self.assertFalse(mb.tested(jobs("success", netstandard="cancelled")))
        self.assertFalse(mb.tested(jobs("success", netstandard_b="cancelled")))
        self.assertFalse(mb.tested(jobs("success", netstandard_c="cancelled")))
        # (the further net48 legs exist on manual runs and before 2026-12-25 only: a batch without them is tested)
        self.assertTrue(mb.tested(jobs("success", netstandard_b="absent", netstandard_c="absent")))
        self.assertFalse(mb.tested(jobs("success", netstandard_b="absent", netstandard_2="cancelled")))
        self.assertFalse(mb.tested(jobs("success", netstandard="absent")))
        # (owner 2026-12-07: the net10.0 tests are three linux legs; a run with a cancelled, timed out or missing leg is not tested)
        for leg in ("linux_b", "linux_c"):
            self.assertFalse(mb.tested(jobs("success", **{leg: "cancelled"})), leg)
            self.assertFalse(mb.tested(jobs("success", **{leg: "absent"})), leg)
            self.assertTrue(mb.job_failed(jobs("success", **{leg: "failure"})), leg)
        self.assertFalse(mb.tested(jobs("success", tier_rule="cancelled")))
        self.assertFalse(mb.tested(jobs("success", tier_rule="skipped")))
        self.assertFalse(mb.tested(jobs("success", isolated="cancelled")))
        # a tools-only batch skips isolated and time-rule; a run from after the tier rule moved into `linux` (2026-12-08) has no tier-rule job
        self.assertTrue(mb.tested(jobs("success", isolated="skipped", time_rule="skipped")))
        self.assertTrue(mb.tested(jobs("success", tier_rule="absent")))
        self.assertTrue(mb.tested(jobs("success", tier_rule="success")))
        # (a run of the old shape that has the job still counts its failure; in the new shape the failure is a failed `linux`)
        self.assertTrue(mb.job_failed(jobs("success", tier_rule="failure")))
        self.assertTrue(mb.job_failed(jobs("failure", netstandard="success")))
        # net11 (the .NET 11 leg of master runs, #2261): required where a run has it, absent in runs from before it
        self.assertTrue(mb.tested(jobs("success", net11="success")))
        self.assertTrue(mb.tested(jobs("success", net11="failure")))
        self.assertFalse(mb.tested(jobs("success", net11="cancelled")))
        self.assertTrue(mb.tested(jobs("success", net11="absent")))
        self.assertTrue(mb.job_failed(jobs("success", net11="failure")))
        self.assertFalse(mb.job_failed(jobs("success", net11="success")))
        # the second leg (2026-12-27) counts like the first
        both = jobs("success", net11="success") + [{"name": "net11-b", "conclusion": "cancelled"}]
        self.assertFalse(mb.tested(both))
        both[-1]["conclusion"] = "failure"
        self.assertTrue(mb.tested(both))
        self.assertTrue(mb.job_failed(both))
        self.assertTrue(mb.tested(jobs("failure", netstandard="success")))
        full, _ = Decide.decide(self, [run(3, HEAD), run(2, OLD)], {3: "success", 2: "success"}, run_id=None)
        self.assertFalse(full)

    def test_main_prints_the_suites(self):
        import io, contextlib, unittest.mock as um
        with um.patch.object(mb, "gh_json", side_effect=[{"workflow_runs": [dict(run(2, OLD), event="schedule")]}, {"jobs": jobs("success")}]), \
                um.patch.object(mb, "git_diff", return_value=["tools/a.py"]):
            out = io.StringIO()
            with contextlib.redirect_stdout(out):
                mb.main(["--repo", "o/r", "--head", HEAD, "--run-id", "9"])
        lines = out.getvalue().splitlines()
        self.assertIn("full=true", lines)
        self.assertIn("library=false", lines)
        self.assertIn("g3cli=false", lines)

    def test_tools_that_a_suite_reads_run(self):
        # (review: the CLI suite and the Windows benchmark checks are part of the full matrix)
        for p in ("tools/g3cli/Program.cs", "benchmarks/MeshRepairBenchmark/test_validity_reporting.ps1"):
            self.assertTrue(self.decide([run(2, OLD)], {2: "success"}, diff=lambda a, b, p=p: [p])[0], p)

    def test_fork_pr_runs_are_not_master_runs(self):
        # (a fork PR from its branch `master` has head_branch master; its head is not in the clone)
        fork = dict(run(3, HEAD), event="pull_request")
        full, reason = self.decide([fork, dict(run(2, OLD), event="schedule")], {3: "success", 2: "success"})
        self.assertTrue(full)
        self.assertIn("run 2", reason)

    def test_no_tested_run_found_falls_back_to_a_full_run(self):
        full, reason = self.decide([], {})
        self.assertTrue(full)
        self.assertIn("full run", reason)
        full, _ = self.decide([run(2, OLD), run(1, OLD)], {2: "cancelled", 1: "skipped"})
        self.assertTrue(full)

    def test_a_failed_diff_falls_back_to_a_full_run(self):
        full, reason = self.decide([run(2, OLD)], {2: "success"}, diff=lambda a, b: None)
        self.assertTrue(full)
        self.assertIn("diff", reason)

    def test_an_api_error_for_one_run_goes_on(self):
        def jobs_of(r):
            if r["id"] == 3:
                raise RuntimeError("HTTP 502")
            return jobs("success")
        full, reason, _ = mb.decide(HEAD, [run(3, HEAD), run(2, HEAD)], jobs_of, lambda a, b: [])
        # (the search goes on and finds run 2, but the newer run 3 could be a red one: everything runs, no green skip)
        self.assertTrue(full)
        self.assertIn("run 2", reason)
        self.assertIn("run 3 cannot be told", reason)

    def test_the_own_run_tag_runs_and_other_branches_are_ignored(self):
        full, _ = self.decide([run(9, HEAD), run(8, HEAD, branch="v1.0"), run(2, OLD)], {9: "success", 8: "success", 2: "success"},
                              run_id=9)
        self.assertTrue(full)

    def test_the_search_is_bounded(self):
        runs = [run(i, HEAD) for i in range(100, 100 - mb.MAX_RUNS - 5, -1)]
        linux = {r["id"]: "skipped" for r in runs}
        linux[runs[-1]["id"]] = "success"      # beyond the bound
        self.assertTrue(self.decide(runs, linux)[0])

    def test_tested(self):
        self.assertTrue(mb.tested(jobs("success")))
        self.assertTrue(mb.tested(jobs("failure")))
        self.assertFalse(mb.tested(jobs("cancelled")))
        self.assertFalse(mb.tested([{"name": "quick", "conclusion": "success"}]))


class ShortenedRun(unittest.TestCase):
    """owner 2026-12-23: run 51235245127 skipped a head whose run 51232554954 had failed, and showed green. A batch that tests
    nothing is green only after a green run"""
    DOCS = staticmethod(lambda a, b: ["docs/x.md"])

    def both_skips(self, runs, jobs_of):
        """the two ways to test nothing: the head was tested, or only Markdown changed since"""
        yield mb.decide(HEAD, [dict(r, head_sha=HEAD) for r in runs], jobs_of, self.DOCS)
        yield mb.decide(HEAD, [dict(r, head_sha=OLD) for r in runs], jobs_of, self.DOCS)

    def test_green_skips(self):
        for full, reason, suites in self.both_skips([run(2, HEAD)], lambda r: jobs("success")):
            self.assertEqual((False, None), (full, suites), reason)

    def test_failed_is_red(self):
        for failed in (jobs("failure"), jobs("success", windows_net10="failure"), jobs("success", determinism="failure")):
            for full, reason, suites in self.both_skips([run(2, HEAD, conclusion="failure")], lambda r, j=failed: j):
                self.assertEqual((False, mb.RED), (full, suites), reason)
                self.assertIn("run 2 failed", reason)

    def test_an_earlier_red_batch_keeps_it_red(self):
        # (the runs that only said "red" or "skipped" are not full runs: the failed one behind them still counts)
        by_id = {3: [{"name": "scope", "conclusion": "failure"}], 2: jobs("failure")}
        runs = [run(3, HEAD, conclusion="failure"), run(2, HEAD, conclusion="failure")]
        for full, reason, suites in self.both_skips(runs, lambda r: by_id[r["id"]]):
            self.assertEqual((False, mb.RED), (full, suites), reason)

    def test_a_flake_of_scope_after_a_green_run_stays_green(self):
        by_id = {3: [{"name": "scope", "conclusion": "failure"}], 2: jobs("success")}
        for full, reason, suites in self.both_skips([run(3, HEAD, conclusion="failure"), run(2, HEAD)], lambda r: by_id[r["id"]]):
            self.assertEqual((False, None), (full, suites), reason)

    def test_cancelled_is_never_green(self):
        # (a run whose full stage finished but which was cancelled elsewhere: everything again)
        for full, reason, suites in self.both_skips([run(2, HEAD, conclusion="cancelled")], lambda r: jobs("success")):
            self.assertEqual((True, None), (full, suites), reason)
        # the only run was cancelled in its full stage: no full run is known
        for full, reason, suites in self.both_skips([run(2, HEAD, conclusion="cancelled")], lambda r: jobs("cancelled")):
            self.assertTrue(full, reason)
        # cancelled after a job had already failed, with an older green run of the same head: red
        by_id = {3: jobs("cancelled", linux_b="failure"), 2: jobs("success")}
        for full, reason, suites in self.both_skips([run(3, HEAD, conclusion="cancelled"), run(2, HEAD)], lambda r: by_id[r["id"]]):
            self.assertEqual((False, mb.RED), (full, suites), reason)

    def test_the_runs_own_conclusion_counts(self):
        # (GitHub calls the run failed although no listed job says so: red)
        for full, reason, suites in self.both_skips([run(2, HEAD, conclusion="failure")], lambda r: jobs("success")):
            self.assertEqual((False, mb.RED), (full, suites), reason)

    def test_a_change_after_a_run_not_known_green_runs_every_suite(self):
        full, reason, suites = mb.decide(HEAD, [run(2, OLD, conclusion="cancelled")], lambda r: jobs("success"), lambda a, b: ["tools/a.py"])
        self.assertTrue(full and suites["library"], reason)

    def test_a_tools_change_after_a_failed_or_unreadable_newer_run_runs_every_suite(self):
        def jobs_of(r):
            if r["id"] == 4:
                raise RuntimeError("HTTP 502")
            return {3: jobs("cancelled", linux_b="failure"), 2: jobs("success")}[r["id"]]
        for newer in (3, 4):
            runs = [run(newer, OLD, conclusion="cancelled"), run(2, OLD)]
            full, reason, suites = mb.decide(HEAD, runs, jobs_of, lambda a, b: ["tools/a.py"])
            self.assertTrue(full and suites["library"], reason)

    def test_still_running_is_never_green(self):
        running = [run(2, HEAD, conclusion=None)]
        for full, reason, suites in self.both_skips(running, lambda r: jobs(None)):
            self.assertTrue(full, reason)
        for full, reason, suites in self.both_skips(running, lambda r: jobs("success")):
            self.assertTrue(full, reason)

    def test_no_earlier_run_is_a_full_run(self):
        for full, reason, suites in self.both_skips([], lambda r: []):
            self.assertEqual((True, None), (full, suites), reason)

    def test_an_unreadable_newer_run_is_a_full_run(self):
        def jobs_of(r):
            if r["id"] == 3:
                raise RuntimeError("HTTP 502")
            return jobs("success")
        for full, reason, suites in self.both_skips([run(3, HEAD), run(2, HEAD)], jobs_of):
            self.assertEqual((True, None), (full, suites), reason)
            self.assertIn("run 3", reason)

    def test_main_exits_1_on_red(self):
        import io, contextlib, unittest.mock as um
        listed = {"workflow_runs": [dict(run(2, HEAD, conclusion="failure"), event="schedule")]}
        with um.patch.object(mb, "gh_json", side_effect=[listed, {"jobs": jobs("failure")}]):
            out, err = io.StringIO(), io.StringIO()
            with contextlib.redirect_stdout(out), contextlib.redirect_stderr(err):
                code = mb.main(["--repo", "o/r", "--head", HEAD, "--run-id", "9"])
        self.assertEqual(1, code)
        self.assertIn("full=false", out.getvalue().splitlines())
        self.assertIn("::error::", err.getvalue())

    def test_the_step_of_ci_yml_fails_with_the_script(self):
        # (runs the step's own shell text as GitHub does, `bash -e`, with a stand-in script: without pipefail tee hides the exit)
        root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
        with open(os.path.join(root, ".github", "workflows", "ci.yml"), encoding="utf-8") as f:
            text = f.read()
        step = text.split("      - id: full\n")[1].split("        run: |\n")[1].split("\n      # ")[0]
        script = "\n".join(line[10:] for line in step.splitlines())
        for code in (0, 1):
            with tempfile.TemporaryDirectory() as d:
                os.mkdir(os.path.join(d, "tools"))
                with open(os.path.join(d, "tools", "master_batch.py"), "w") as f:
                    f.write(f"import sys\nprint('full=false')\nsys.exit({code})\n")
                env = dict(os.environ, EVENT="workflow_dispatch", BATCH="true", REPO="o/r", HEAD_SHA=HEAD, RUN_ID="1", BRANCH="master",
                           GITHUB_OUTPUT=os.path.join(d, "out"), GITHUB_STEP_SUMMARY=os.path.join(d, "summary"))
                p = subprocess.run(["bash", "-e", "-c", script], cwd=d, env=env, capture_output=True, text=True)
                self.assertEqual(code, p.returncode, p.stderr)


class ReuseARunOfTheSameTree(unittest.TestCase):
    """Owner 2026-12-28: a batch does not run the net10.0 and Windows tests again on a tree that a full run already tested."""

    def git(self, tree_of_merged="T", ancestor=True, parents=2):
        values = {"H^1": "B", "H^2": "M" if parents == 2 else None, "H^{tree}": "T", "M^{tree}": tree_of_merged}

        def line(*args):
            if args[0] == "merge-base":
                self.assertEqual(("merge-base", "--is-ancestor", "B", "M"), args)
                return "" if ancestor else None
            return values[args[-1]]
        return line

    def legs(self, **change):
        names = ["linux", "linux-b", "linux-c", "linux-d", "linux-e", "linux-f", "linux-g"]
        out = [{"name": n, "conclusion": "success", "steps": [{"name": "Test (net10.0)", "conclusion": "success"}]} for n in names]
        out.append({"name": "windows-net10", "conclusion": "success",
                    "steps": [{"name": "Test the platform-sensitive set and the changed areas (net10.0, Windows)", "conclusion": "success"}]})
        out.append({"name": "linux-tools", "conclusion": "success", "steps": []})
        for name, value in change.items():
            job = next(j for j in out if j["name"] == name.replace("_", "-"))
            if value == "absent":
                out.remove(job)
            elif value == "tests skipped":
                job["steps"] = [{"name": job["steps"][0]["name"], "conclusion": "skipped"}]
            else:
                job["conclusion"] = value
        return out

    def reused(self, git=None, run=None, jobs=None):
        run = dict({"id": 7, "head_sha": "M", "event": "pull_request", "conclusion": "success"}, **(run or {}))
        return mb.reused_run("H", lambda sha: [run], lambda r: jobs or self.legs(), git or self.git())

    def test_a_full_run_of_the_merged_commit_is_reused(self):
        self.assertEqual(7, self.reused())

    def test_another_tree_is_not(self):
        self.assertIsNone(self.reused(git=self.git(tree_of_merged="U")))       # (master moved: the merge is a new tree)
        self.assertIsNone(self.reused(git=self.git(ancestor=False)))          # (the run may have merged a master that is not in it)
        self.assertIsNone(self.reused(git=self.git(parents=1)))

    def test_only_a_green_run_that_ran_every_test_leg(self):
        self.assertIsNone(self.reused(run={"conclusion": "failure"}))
        self.assertIsNone(self.reused(run={"event": "schedule"}))
        self.assertIsNone(self.reused(run={"head_sha": "X"}))
        for change in ({"linux_c": "failure"}, {"linux_g": "absent"}, {"linux_b": "tests skipped"}, {"windows_net10": "absent"},
                       {"windows_net10": "tests skipped"}):
            self.assertIsNone(self.reused(jobs=self.legs(**change)), change)

    def test_an_api_error_runs_everything(self):
        def fail(sha):
            raise OSError("api")
        self.assertIsNone(mb.reused_run("H", fail, lambda r: [], self.git()))

    def test_a_new_linux_leg_that_failed_is_not_a_tested_run(self):
        base = jobs("success", linux_d="cancelled")
        self.assertFalse(mb.tested(base))


class Bisect(unittest.TestCase):
    def setUp(self):
        self.dir = tempfile.mkdtemp()
        self.addCleanup(__import__("shutil").rmtree, self.dir)
        self.cwd = os.getcwd()
        os.chdir(self.dir)
        self.addCleanup(os.chdir, self.cwd)

        def g(*a):
            return subprocess.run(["git"] + list(a), check=True, capture_output=True, text=True).stdout.strip()
        self.g = g
        g("init", "-q", "-b", "master")
        g("config", "user.email", "t@example.com")
        g("config", "user.name", "t")
        g("config", "commit.gpgsign", "false")
        with open("v.txt", "w") as f:
            f.write("ok\n")
        g("add", "v.txt")
        g("commit", "-q", "-m", "base")
        self.good = g("rev-parse", "HEAD")
        # five merges; the third makes the check red; each merge brings a side commit that is red on its own (first-parent skips it)
        self.merges = []
        for i in range(5):
            g("checkout", "-q", "-b", f"pr{i}")
            with open(f"side{i}.txt", "w") as f:
                f.write("x\n")
            with open("v.txt", "w") as f:
                f.write("bad\n")
            g("add", ".")
            g("commit", "-q", "-m", f"side {i}")
            with open("v.txt", "w") as f:
                f.write("bad\n" if i >= 2 else "ok\n")
            g("commit", "-q", "-am", f"fix {i}", "--allow-empty")
            g("checkout", "-q", "master")
            g("merge", "-q", "--no-ff", f"pr{i}", "-m", f"Merge pull request #{i}")
            self.merges.append(g("rev-parse", "HEAD"))
        self.bad = self.merges[-1]

    def test_merges_lists_the_first_parent_commits(self):
        found = bis.merges(self.good, self.bad)
        self.assertEqual(self.merges, [sha for sha, _ in found])
        self.assertEqual("Merge pull request #0", found[0][1])

    def test_bisect_finds_the_first_bad_merge(self):
        sha, subject = bis.bisect(self.good, self.bad, "grep -q ok v.txt")
        self.assertEqual(self.merges[2], sha)
        self.assertEqual("Merge pull request #2", subject)
        # the bisect is reset
        self.assertEqual(self.bad, self.g("rev-parse", "HEAD"))

    def test_a_compound_command_fails_on_any_part(self):
        # (review: the redirect and the exit code cover the whole command, not only its last part; chain with &&)
        sha, _ = bis.bisect(self.good, self.bad, "echo checking && grep -q ok v.txt")
        self.assertEqual(self.merges[2], sha)

    def test_a_dirty_tree_is_refused(self):
        with open("v.txt", "a") as f:
            f.write("dirty\n")
        with self.assertRaises(SystemExit):
            bis.bisect(self.good, self.bad, "true")

    def test_the_check_command(self):
        self.assertIn("--filter 'FullyQualifiedName~.FooTests.'", bis.check_command("FullyQualifiedName~.FooTests.", None))
        self.assertEqual("make", bis.check_command("x", "make"))
        with self.assertRaises(SystemExit):
            bis.check_command(None, None)


class TrainRunsDoNotCountAsTested(unittest.TestCase):
    def test_a_run_of_a_train_branch_is_not_a_master_run(self):
        # (the train PR's run has no isolated/time-rule: master's own batched run tests the merge commit)
        runs = [run(5, HEAD, "train/20261214-120000"), run(2, OLD)]
        full, _, _ = mb.decide(HEAD, runs, lambda r: jobs("success"), lambda a, b: ["math/Vector3d.cs"])
        self.assertTrue(full)

    def test_other_branches_are_still_ignored(self):
        runs = [run(5, HEAD, "feature/x"), run(2, OLD)]
        full, _, _ = mb.decide(HEAD, runs, lambda r: jobs("success"), lambda a, b: ["math/Vector3d.cs"])
        self.assertTrue(full)


class FakeGh:
    """the REST calls of tools/merge_train.py against a dict-backed repository"""

    def __init__(self):
        self.refs = {"master": "m" * 40}
        self.prs = []
        self.checks = {}      # head sha -> quick conclusion
        self.files = {}       # pr number -> paths
        self.statuses = {}    # sha -> state of full-ci
        self.conflicts = set()
        self.calls = []
        self.refuse_ff = False
        self.state = {}       # pr number -> "closed"
        self.extra_runs = {}  # head sha -> more check runs
        self.messages = []
        self.master_reads = 0
        self.changed = {}
        self.fetch_master_answer = None
        self.fetched = []
        self.mergeable_seq = None      # a list: the answers of the train PR's `mergeable`, one per read
        self.clean = True
        self.mergeable = True
        self.master_moves_at_read = 0
        self.pushed = []
        self.train_pr = None
        self.merged_train = False

    def pr(self, n, labels=("merge-train",), draft=False, base="master", quick="success", files=("math/Vector3d.cs",)):
        sha = f"{n:040x}"
        self.prs.append({"number": n, "title": f"t{n}", "draft": draft, "base": {"ref": base}, "head": {"sha": sha},
                         "labels": [{"name": x} for x in labels]})
        self.checks[sha] = quick
        self.files[n] = list(files)
        return sha

    def get(self, path):
        if path.startswith("repos/R/pulls?"):
            return list(self.prs)
        if path.endswith("/pulls/900"):
            m = self.mergeable_seq.pop(0) if self.mergeable_seq else self.mergeable
            return {"merged": self.merged_train, "mergeable": m}
        if "/pulls/" in path and "/files" not in path:
            n = int(path.split("/pulls/")[1].split("?")[0])
            pr = [p for p in self.prs if p["number"] == n][0]
            return dict(pr, state=self.state.get(n, "open"), merged=False, mergeable=self.mergeable)
        if "&page=" in path:     # (the lists are served in pages of 100, like the API)
            base, q = path.split("?")
            page = int([x for x in q.split("&") if x.startswith("page=")][0][5:])
            whole = self.get(base)
            key = "check_runs" if isinstance(whole, dict) else None
            items = whole[key] if key else whole
            part = items[(page - 1) * 100:page * 100]
            return {key: part} if key else part
        if "/check-runs" in path:
            sha = path.split("/commits/")[1].split("/")[0]
            return {"check_runs": [{"id": 1, "name": "quick", "conclusion": self.checks[sha]}] + self.extra_runs.get(sha, [])} if self.checks.get(sha) else {"check_runs": []}
        if "/files" in path:
            n = int(path.split("/pulls/")[1].split("/")[0])
            return [{"filename": f} for f in self.files[n]]
        if "/git/ref/heads/" in path:
            name = path.split("/git/ref/heads/")[1]
            if name == "master":
                self.master_reads += 1
                if self.master_moves_at_read and self.master_reads >= self.master_moves_at_read:
                    return {"object": {"sha": "z" * 40}}
            return {"object": {"sha": self.refs[name]}}
        if "/statuses" in path:
            sha = path.split("/commits/")[1].split("/")[0]
            return [{"context": "full-ci", "state": self.statuses[sha], "target_url": "u"}] if sha in self.statuses else []
        raise AssertionError(path)

    def post(self, path, fields=None):
        self.calls.append(("POST", path, fields))
        if path.endswith("/pulls"):
            self.train_pr = {"number": 900, "head": fields["head"], "base": fields["base"]}
            return {"number": 900}
        return {}

    def put(self, path, fields=None):
        self.calls.append(("PUT", path, fields))
        if self.refuse_ff:
            raise mt.Gh.ApiError(405, "protected")
        assert fields["merge_method"] == "merge"
        branch = self.train_pr["head"]
        assert fields["sha"] == self.refs[branch], "the merge must name the tested head"
        self.refs["master"] = fields["sha"]
        self.merged_train = True
        return {"merged": True}


class FakeGit:
    """the git calls of the build against the FakeGh refs (heads are 'c'+sha, as the old fake merged)"""

    def __init__(self, g):
        self.g = g
        self.cur = None

    def exists(self, branch):
        return branch in self.g.refs

    def start(self, branch, base_sha):
        assert base_sha == self.g.refs["master"], "the staging branch must start at master's head"
        self.cur = branch
        self.g.refs[branch] = base_sha

    def merge(self, number, sha, message):
        if sha in self.g.conflicts:
            return False
        self.g.refs[self.cur] = ("c" + sha)[:40]
        self.g.messages.append(message)
        return True

    def head(self):
        return self.g.refs[self.cur]

    def fetch_master(self):
        return self.g.fetch_master_answer or self.g.refs["master"]

    def fetch_branch(self, branch):
        self.g.fetched.append(branch)

    def changed(self, a, b):
        return self.g.changed.get((a, b), set())

    def clean_merge(self, a, b):
        return self.g.clean

    def log(self, a, b):
        return ["abc1234 a change on master", "def5678 another one"]

    def push(self, branch):
        self.g.pushed.append(branch)


class MergeTrain(unittest.TestCase):
    def test_eligibility_rules(self):
        g = FakeGh()
        ok = g.pr(1)
        g.pr(2, labels=())                       # no label: not approved
        g.pr(3, draft=True)
        g.pr(4, labels=("merge-train", "bugfix"))
        g.pr(5, quick="failure")
        g.pr(7, base="release")
        batch, skipped = mt.candidates(g, "R", 4)
        self.assertEqual([p["number"] for p in batch], [1])
        reasons = dict(skipped)
        self.assertNotIn(2, reasons)             # (an unlabelled PR is not listed at all)
        for n in (3, 4, 5, 7):
            self.assertIn(n, reasons)
        self.assertEqual(ok, batch[0]["head"]["sha"])

    def test_batch_is_the_oldest_four_eligible(self):
        g = FakeGh()
        for n in range(1, 8):
            g.pr(n)
        batch, _ = mt.candidates(g, "R", 4)
        self.assertEqual([p["number"] for p in batch], [1, 2, 3, 4])

    def test_build_merges_every_head_and_skips_a_conflict(self):
        g = FakeGh()
        a, b, c = g.pr(1), g.pr(2), g.pr(3)
        g.conflicts.add(b)
        batch, _ = mt.candidates(g, "R", 4)
        st = mt.build(g, "R", batch, git=FakeGit(g))
        self.assertEqual(st["prs"], [1, 3])
        self.assertEqual([n for n, _ in st["skipped"]], [2])
        self.assertTrue(st["branch"].startswith("train/"))
        self.assertEqual(g.refs["master"], "m" * 40)          # master is untouched by the build
        self.assertEqual(st["base_sha"], "m" * 40)

    def test_build_never_overwrites_an_existing_branch(self):
        import datetime
        g = FakeGh()
        g.pr(1)
        batch, _ = mt.candidates(g, "R", 4)
        now = datetime.datetime(2026, 12, 14, 12, 0, 0, tzinfo=datetime.timezone.utc)
        mt.build(g, "R", batch, now, FakeGit(g))
        with self.assertRaises(RuntimeError):
            mt.build(g, "R", batch, now, FakeGit(g))

    def state(self, g):
        g.pr(1), g.pr(2)
        batch, _ = mt.candidates(g, "R", 4)
        st = mt.build(g, "R", batch, git=FakeGit(g))
        st["pr"] = mt.open_train_pr(g, "R", st)
        return st

    def test_land_is_a_fast_forward_after_a_green_run(self):
        g = FakeGh()
        st = self.state(g)
        g.statuses[st["head"]] = "success"
        ok, msg = mt.land(g, "R", st)
        self.assertTrue(ok, msg)
        self.assertEqual(g.refs["master"], st["head"])
        put = [c for c in g.calls if c[0] == "PUT"][0]
        self.assertEqual(put[2]["sha"], st["head"])       # GitHub refuses the merge if the head changed
        self.assertEqual(put[2]["merge_method"], "merge")
        label = [c for c in g.calls if c[1].endswith("/labels")][0]
        self.assertEqual(label[2], {"labels[]": "full-ci"})
        self.assertEqual(len([c for c in g.calls if c[1].endswith("/comments")]), 2)

    def test_land_refuses_a_red_pending_or_missing_status(self):
        for state in ("failure", "pending", None):
            g = FakeGh()
            st = self.state(g)
            if state:
                g.statuses[st["head"]] = state
            ok, _ = mt.land(g, "R", st)
            self.assertFalse(ok, state)
            self.assertEqual(g.refs["master"], "m" * 40, state)

    def test_land_refuses_when_master_moved(self):
        g = FakeGh()
        st = self.state(g)
        g.statuses[st["head"]] = "success"
        g.refs["master"] = "n" * 40
        ok, msg = mt.land(g, "R", st)
        self.assertFalse(ok)
        self.assertIn("moved", msg)
        self.assertEqual(g.refs["master"], "n" * 40)

    def test_land_reports_a_protected_master_and_changes_nothing(self):
        g = FakeGh()
        st = self.state(g)
        g.statuses[st["head"]] = "success"
        g.refuse_ff = True
        ok, msg = mt.land(g, "R", st)
        self.assertFalse(ok)
        self.assertIn("branch protection", msg)
        self.assertEqual(g.refs["master"], "m" * 40)

    def test_land_refuses_when_the_staging_branch_changed_since_the_test(self):
        g = FakeGh()
        st = self.state(g)
        g.statuses[st["head"]] = "success"
        g.refs[st["branch"]] = "z" * 40          # a push to the staging branch after the run
        ok, msg = mt.land(g, "R", st)
        self.assertFalse(ok)
        self.assertIn("staging branch changed", msg)
        self.assertEqual(g.refs["master"], "m" * 40)

    def test_land_refuses_a_pr_that_is_no_longer_eligible(self):
        for what in ("closed", "draft", "bugfix", "unlabelled", "base", "pushed"):
            g = FakeGh()
            st = self.state(g)
            g.statuses[st["head"]] = "success"
            pr = g.prs[0]
            if what == "closed":
                g.state[1] = "closed"
            elif what == "draft":
                pr["draft"] = True
            elif what == "bugfix":
                pr["labels"].append({"name": "bugfix"})
            elif what == "unlabelled":
                pr["labels"] = []
            elif what == "pushed":
                pr["head"]["sha"] = "f" * 40     # a new push after the batch was built and tested
            else:
                pr["base"]["ref"] = "release"
            ok, msg = mt.land(g, "R", st)
            self.assertFalse(ok, what)
            self.assertIn("no longer eligible", msg, what)
            self.assertEqual(g.refs["master"], "m" * 40, what)

    def test_a_pr_whose_quick_runs_are_all_skipped_may_join_but_a_missing_one_may_not(self):
        g = FakeGh()
        sha = g.pr(1, quick="skipped")
        self.assertIsNone(mt.why_not(g, "R", g.prs[0]))
        g.checks[sha] = None                       # no quick run at all (the checks have not started)
        self.assertIn("quick", mt.why_not(g, "R", g.prs[0]))

    def test_a_skipped_quick_run_does_not_hide_a_green_one(self):
        g = FakeGh()
        sha = g.pr(1)
        g.extra_runs[sha] = [{"id": 10**9, "name": "quick", "status": "completed", "conclusion": "skipped"}]
        self.assertIsNone(mt.why_not(g, "R", g.prs[0]))

    def test_land_checks_master_again_right_before_the_merge_call(self):
        g = FakeGh()
        st = self.state(g)
        g.statuses[st["head"]] = "success"
        g.master_reads = 0
        g.master_moves_at_read = 2          # unchanged at the first check, moved by the last one
        ok, msg = mt.land(g, "R", st)
        self.assertFalse(ok)
        self.assertIn("master moved", msg)
        self.assertFalse(g.merged_train)

    def test_land_fails_closed_without_the_recorded_pr_heads(self):
        g = FakeGh()
        st = self.state(g)
        g.statuses[st["head"]] = "success"
        del st["pr_heads"]
        ok, msg = mt.land(g, "R", st)
        self.assertFalse(ok)
        self.assertIn("no head recorded", msg)
        self.assertFalse(g.merged_train)

    def moved(self, g, st, overlap=()):
        """master moved by another commit after the batch was built; g.changed gives the files of each side"""
        g.statuses[st["head"]] = "success"
        g.refs["master"] = "n" * 40
        g.changed[(st["base_sha"], "n" * 40)] = {"docs/x.md"} | set(overlap)
        g.changed[(st["base_sha"], st["head"])] = {"math/Vector3d.cs", "tools/y.py"}

    def test_moved_master_lands_only_with_the_flag_and_lists_the_commits(self):
        g = FakeGh()
        st = self.state(g)
        self.moved(g, st)
        ok, msg = mt.land(g, "R", st, git=FakeGit(g))
        self.assertFalse(ok)                                  # default: strict
        ok, msg = mt.land(g, "R", st, allow_moved=True, git=FakeGit(g))
        self.assertTrue(ok, msg)
        self.assertTrue(g.merged_train)
        comment = [c for c in g.calls if c[1].endswith("/comments")][0][2]["body"]
        self.assertIn("moved by 2 commit(s)", comment)
        self.assertIn("a change on master", comment)

    def test_a_lazy_mergeable_is_retried_until_github_knows(self):
        from unittest import mock
        g = FakeGh()
        st = self.state(g)
        self.moved(g, st)
        g.mergeable_seq = [True, None, None, True]       # (the first read is the already-merged check of land)
        with mock.patch.object(mt.time, "sleep") as sleep:
            ok, msg = mt.land(g, "R", st, allow_moved=True, git=FakeGit(g))
        self.assertTrue(ok, msg)
        self.assertEqual(sleep.call_count, 2)

    def test_moved_master_that_moves_during_the_fetch_is_refused(self):
        g = FakeGh()
        st = self.state(g)
        self.moved(g, st)
        g.fetch_master_answer = "q" * 40         # origin/master is not the master the PR check saw
        ok, msg = mt.land(g, "R", st, allow_moved=True, git=FakeGit(g))
        self.assertFalse(ok)
        self.assertIn("moved again", msg)
        self.assertFalse(g.merged_train)

    def test_the_staging_branch_is_fetched_before_the_diffs(self):
        g = FakeGh()
        st = self.state(g)
        self.moved(g, st)
        mt.land(g, "R", st, allow_moved=True, git=FakeGit(g))
        self.assertEqual(g.fetched, [st["branch"]])

    def test_main_passes_the_flag_to_land(self):
        from unittest import mock
        with mock.patch.object(mt, "land", return_value=(True, "ok")) as land, mock.patch.object(mt, "Gh"), \
                mock.patch.object(mt, "open", mock.mock_open(read_data='{"x": 1}'), create=True):
            mt.main(["land", "--repo", "R", "--allow-moved-master"])
            self.assertIs(land.call_args[0][3], True)
            mt.main(["land", "--repo", "R"])
            self.assertIs(land.call_args[0][3], False)

    def test_moved_master_is_refused_on_overlap_conflict_or_unmergeable(self):
        for what in ("overlap", "conflict", "unmergeable", "unknown"):
            g = FakeGh()
            st = self.state(g)
            self.moved(g, st, overlap=("tools/y.py",) if what == "overlap" else ())
            g.clean = what != "conflict"
            g.mergeable = {"unmergeable": False, "unknown": None}.get(what, True)
            from unittest import mock
            with mock.patch.object(mt.time, "sleep"):
                ok, msg = mt.land(g, "R", st, allow_moved=True, git=FakeGit(g))
            self.assertFalse(ok, what)
            self.assertIn("cannot be landed", msg, what)
            self.assertFalse(g.merged_train, what)

    def test_moved_master_that_moves_again_during_the_checks_is_refused(self):
        g = FakeGh()
        st = self.state(g)
        self.moved(g, st)
        g.master_reads = 0
        g.master_moves_at_read = 2        # the first read sees `n` (checked against), the pre-merge read sees yet another master
        ok, msg = mt.land(g, "R", st, allow_moved=True, git=FakeGit(g))
        self.assertFalse(ok)
        self.assertIn("master moved while", msg)
        self.assertFalse(g.merged_train)

    def test_land_twice_says_already_landed(self):
        g = FakeGh()
        st = self.state(g)
        g.statuses[st["head"]] = "success"
        self.assertTrue(mt.land(g, "R", st)[0])
        ok, msg = mt.land(g, "R", st)
        self.assertFalse(ok)
        self.assertIn("already landed", msg)

    def test_a_pr_that_changes_determinism_paths_may_join(self):
        g = FakeGh()
        g.pr(1, files=["docs/examples/X.cs", "tools/DeterminismHarness/x.cs"])    # the train is a PR: its determinism job sees the union
        batch, skipped = mt.candidates(g, "R", 4)
        self.assertEqual([p["number"] for p in batch], [1])

    def test_the_newest_quick_run_decides_and_more_than_100_runs_are_read(self):
        g = FakeGh()
        sha = g.pr(1)
        g.extra_runs[sha] = [{"id": 0, "name": "other", "conclusion": "failure"}] * 120 + [{"id": 9, "name": "quick", "conclusion": "failure"}]
        batch, skipped = mt.candidates(g, "R", 4)
        self.assertEqual(batch, [])
        self.assertIn("quick", dict(skipped)[1])

    def test_the_quick_run_with_the_highest_id_decides_not_the_last_listed(self):
        g = FakeGh()
        sha = g.pr(1)
        g.extra_runs[sha] = [{"id": 0, "name": "quick", "conclusion": "failure"}]    # (listed after the green run, but older)
        batch, _ = mt.candidates(g, "R", 4)
        self.assertEqual([p["number"] for p in batch], [1])

    def test_a_title_with_a_mention_does_not_reach_the_merge_message(self):
        g = FakeGh()
        g.pr(1)
        g.prs[0]["title"] = "fix for @someone"
        batch, _ = mt.candidates(g, "R", 4)
        mt.build(g, "R", batch, git=FakeGit(g))
        self.assertNotIn("@", g.messages[0])

    def test_build_pushes_the_staging_branch_only_when_something_merged(self):
        g = FakeGh()
        a = g.pr(1)
        g.conflicts.add(a)
        batch, _ = mt.candidates(g, "R", 4)
        st = mt.build(g, "R", batch, git=FakeGit(g))
        self.assertEqual((st["prs"], g.pushed), ([], []))
        g2 = FakeGh()
        g2.pr(1)
        batch, _ = mt.candidates(g2, "R", 4)
        st = mt.build(g2, "R", batch, git=FakeGit(g2))
        self.assertEqual(g2.pushed, [st["branch"]])

    def test_wait_returns_green_red_and_timeout(self):
        g = FakeGh()
        t = [0]
        clock = lambda: t[0]
        sleep = lambda s: t.__setitem__(0, t[0] + s)
        self.assertEqual(mt.wait(g, "R", "x" * 40, 300, 100, sleep, clock)[0], 2)
        g.statuses["x" * 40] = "success"
        self.assertEqual(mt.wait(g, "R", "x" * 40, 300, 100, sleep, clock)[0], 0)
        g.statuses["x" * 40] = "failure"
        self.assertEqual(mt.wait(g, "R", "x" * 40, 300, 100, sleep, clock)[0], 1)


class RealGit(unittest.TestCase):
    """the Git class against real repositories on disk (an origin with refs/pull/N/head)"""

    def sh(self, cwd, *args):
        import subprocess
        return subprocess.run(["git", "-c", "user.name=t", "-c", "user.email=t@t", *args], cwd=cwd, check=True, capture_output=True, text=True).stdout.strip()

    def test_merge_skip_conflict_and_push(self):
        import os, tempfile
        with tempfile.TemporaryDirectory() as d:
            origin, work = os.path.join(d, "o.git"), os.path.join(d, "w")
            self.sh(d, "init", "-q", "--bare", "-b", "master", origin)
            self.sh(d, "clone", "-q", origin, work)
            for name, text in (("a", "1\n"),):
                open(os.path.join(work, name), "w").write(text)
            self.sh(work, "add", "."); self.sh(work, "commit", "-q", "-m", "base"); self.sh(work, "push", "-q", "origin", "HEAD:master")
            base = self.sh(work, "rev-parse", "HEAD")
            heads = {}
            for n, (fname, text) in {1: ("b", "x\n"), 2: ("a", "2\n"), 3: ("a", "3\n")}.items():   # 2 and 3 both change a: conflict
                self.sh(work, "checkout", "-q", "-B", f"f{n}", base)
                open(os.path.join(work, fname), "w").write(text)
                self.sh(work, "add", "."); self.sh(work, "commit", "-q", "-m", f"pr{n}")
                heads[n] = self.sh(work, "rev-parse", "HEAD")
                self.sh(work, "push", "-q", "origin", f"HEAD:refs/pull/{n}/head")
            self.sh(work, "checkout", "-q", "master")
            cwd = os.getcwd()
            os.chdir(work)
            try:
                git = mt.Git()
                self.assertFalse(git.exists("train/x"))
                git.start("train/x", base)
                self.assertTrue(git.merge(1, heads[1], "m1"))
                self.assertTrue(git.merge(2, heads[2], "m2"))
                self.assertFalse(git.merge(3, heads[3], "m3"))          # conflict: aborted, the tree is clean again
                self.assertEqual(self.sh(work, "status", "--porcelain"), "")
                with self.assertRaises(RuntimeError):
                    git.merge(1, "0" * 40, "stale")                      # the PR head is not the one that was approved
                git.push("train/x")
                self.assertTrue(git.exists("train/x"))
                self.assertEqual(self.sh(origin, "rev-parse", "train/x"), git.head())
                self.assertEqual(self.sh(origin, "rev-parse", "master"), base)   # master untouched
            finally:
                os.chdir(cwd)


    def test_moved_master_helpers_against_real_git(self):
        import os, tempfile
        with tempfile.TemporaryDirectory() as d:
            origin, work = os.path.join(d, "o.git"), os.path.join(d, "w")
            self.sh(d, "init", "-q", "--bare", "-b", "master", origin)
            self.sh(d, "clone", "-q", origin, work)

            def commit(path, text, branch=None):
                with open(os.path.join(work, path), "w") as f:
                    f.write(text)
                self.sh(work, "add", "."); self.sh(work, "commit", "-q", "-m", f"change {path}")
                return self.sh(work, "rev-parse", "HEAD")
            base = commit("a", "1\n")
            self.sh(work, "push", "-q", "origin", "HEAD:master")
            self.sh(work, "checkout", "-q", "-b", "train", base)
            ours = commit("b", "x\n")
            conflicting = None
            self.sh(work, "checkout", "-q", "-b", "other", base)
            theirs = commit("c", "y\n")
            self.sh(work, "push", "-q", "-f", "origin", "HEAD:master")
            self.sh(work, "checkout", "-q", "-b", "clash", base)
            clash = commit("b", "different\n")
            cwd = os.getcwd()
            os.chdir(work)
            try:
                git = mt.Git()
                self.assertEqual(git.fetch_master(), theirs)
                self.assertEqual(git.changed(base, theirs), {"c"})
                self.assertEqual(git.changed(base, ours), {"b"})
                self.assertTrue(git.clean_merge(theirs, ours))
                self.assertFalse(git.clean_merge(ours, clash))                  # both add b with different content
                self.sh(work, "checkout", "-q", "-b", "renamer", base)
                self.sh(work, "mv", "a", "a2"); self.sh(work, "commit", "-q", "-m", "rename")
                renamed = self.sh(work, "rev-parse", "HEAD")
                self.assertEqual(git.changed(base, renamed), {"a", "a2"})        # a rename lists both paths: an edit of `a` on the other side overlaps
                self.assertEqual(len(git.log(base, theirs)), 1)
                self.assertEqual(self.sh(work, "status", "--porcelain"), "")    # the trial merge touched nothing
            finally:
                os.chdir(cwd)

    def test_the_flag_filter_runs_before_any_git_process(self):
        from unittest import mock
        git = mt.Git()
        bad = (("push", "--force", "origin", "x"), ("push", "-f", "origin", "x"), ("push", "origin", "+x:y"), ("push", "--delete", "origin", "x"),
               ("push", "-d", "origin", "x"), ("push", "--force-with-lease", "origin", "x"))
        with mock.patch.object(mt.subprocess, "run") as run:
            for args in bad:
                with self.assertRaises(RuntimeError, msg=str(args)):
                    git.run(*args)
            self.assertFalse(run.called)            # refused before git was started
            run.return_value = mock.Mock(returncode=0, stdout="", stderr="")
            git.run("push", "-q", "origin", "train/x:refs/heads/train/x")
            self.assertTrue(run.called)             # and a plain push is not refused

    def test_guards_no_force_no_foreign_branch_clean_clone_right_origin(self):
        import os, tempfile
        with tempfile.TemporaryDirectory() as d:
            origin, work = os.path.join(d, "o.git"), os.path.join(d, "w")
            self.sh(d, "init", "-q", "--bare", "-b", "master", origin)
            self.sh(d, "clone", "-q", origin, work)
            open(os.path.join(work, "a"), "w").close()
            self.sh(work, "add", "."); self.sh(work, "commit", "-q", "-m", "base"); self.sh(work, "push", "-q", "origin", "HEAD:master")
            base = self.sh(work, "rev-parse", "HEAD")
            cwd = os.getcwd()
            os.chdir(work)
            try:
                git = mt.Git("owner/name")
                with self.assertRaises(RuntimeError):
                    git.start("train/x", base)                      # origin is not owner/name
                git = mt.Git("o")          # (check_clone strips ".git" from the origin url: "o.git" would never match)
                with self.assertRaises(RuntimeError):
                    git.start("master", base)                       # not a train/ branch
                with self.assertRaises(RuntimeError):
                    git.push("master")
                for bad in (("push", "--force", "origin", "x"), ("push", "-f", "origin", "x"), ("push", "origin", "+x:y"),
                            ("push", "--delete", "origin", "x"), ("push", "--force-with-lease", "origin", "x")):
                    with self.assertRaises(RuntimeError):
                        git.run(*bad)
                git.check_clone()                                   # positive: clean tree, right origin
                git.start("train/ok", base)                         # positive: a train/ branch starts
                git.push("train/ok")                                # positive: and is pushed (a new branch)
                self.assertEqual(self.sh(origin, "rev-parse", "train/ok"), base)
                open(os.path.join(work, "dirty"), "w").close()
                with self.assertRaises(RuntimeError):
                    git.check_clone()                               # untracked file: not a throwaway clone
            finally:
                os.chdir(cwd)


if __name__ == "__main__":
    unittest.main()
