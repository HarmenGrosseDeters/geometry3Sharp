import contextlib, io, json, os, signal, subprocess, sys, tempfile, threading, time, unittest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "benchmarks", "RepairFidelityThingi"))
import local_bench as lb
import thingi_fidelity

# a stand-in for a benchmark process: <rows file> <mode>. Like the scripts it appends one row and does nothing if the row is there.
FAKE = r'''
import json, os, subprocess, sys, time
rows, mode = sys.argv[1], sys.argv[2]
if os.path.exists(rows) and len(sys.argv) < 4 and open(rows).read(): sys.exit(0)
if mode == "sleep": time.sleep(60)
if mode == "child": subprocess.run([sys.executable, "-c", "x = bytearray(300 * 1024 * 1024); import time; time.sleep(60)"])
if len(sys.argv) > 3:       # like the hollow script: one row per arm, only the missing ones
    have = [json.loads(l)["arm"] for l in open(rows)] if os.path.exists(rows) else []
    for arm in sys.argv[3].split(","):
        if arm not in have:
            late = mode == "slow_under_load" and arm == "new" and not os.path.exists(rows + ".seen")
            if late: open(rows + ".seen", "w").close()
            open(rows, "a").write(json.dumps({"arm": arm, "error": "timeout"} if late else {"arm": arm, "run": time.time()}) + "\n")
    sys.exit(0)
alone = os.path.exists(rows + ".seen")
open(rows + ".seen", "w").close()
verdict = "timeout" if mode == "slow_under_load" and not alone else "clean"
open(rows, "a").write(json.dumps({"id": "1", "verdict": verdict}) + "\n")
'''


class FakeRun:
    def command(self, a, src, work, case, data, rows):
        with open(case) as f:
            return [sys.executable, os.path.join(work, "fake.py"), rows, json.load(f)["mode"]]


class LocalBenchTest(unittest.TestCase):
    def run_cases(self, work, modes, jobs=2, seconds=30, mem=2 * lb.GB):
        with open(os.path.join(work, "fake.py"), "w") as f:
            f.write(FAKE)
        lines = []
        pool = lb.Pool(jobs, mem, seconds, dict(os.environ))
        cases = {k: {"case": k, "mode": m} for k, m in modes.items()}
        bad = lb.run_cases(pool, FakeRun(), None, None, work, cases, None, progress=lambda text, **_: lines.append(text))
        return bad, lines

    def test_resume_runs_only_what_is_missing(self):
        with tempfile.TemporaryDirectory() as work:
            self.assertEqual(self.run_cases(work, {"a": "ok"})[0], {})
            bad, lines = self.run_cases(work, {"a": "ok", "b": "ok"})
            self.assertEqual(bad, {})
            self.assertEqual([l.split()[1] for l in lines], ["b:"])

    def test_time_limit(self):
        with tempfile.TemporaryDirectory() as work:
            self.assertEqual(self.run_cases(work, {"a": "sleep", "b": "ok"}, seconds=1)[0], {"a": "time"})

    def test_memory_limit_counts_child_processes(self):
        with tempfile.TemporaryDirectory() as work:
            self.assertEqual(self.run_cases(work, {"a": "child"}, jobs=1, mem=150 * 1024 * 1024)[0], {"a": "memory"})

    def test_timeout_row_under_load_runs_again_alone_and_only_once(self):
        with tempfile.TemporaryDirectory() as work:
            modes = {"a": "slow_under_load", "b": "ok"}
            self.assertEqual(self.run_cases(work, modes)[0], {})
            self.assertEqual(lb.json_lines(os.path.join(work, "cases", "a.rows"))[0]["verdict"], "clean")
            self.assertEqual(self.run_cases(work, modes)[1], [])

    def test_interrupt_stops_the_processes_and_resume_finishes(self):
        with tempfile.TemporaryDirectory() as work:
            def interrupt():
                time.sleep(1)
                signal.pthread_kill(threading.main_thread().ident, signal.SIGINT)
            threading.Thread(target=interrupt).start()
            start = time.time()
            with self.assertRaises(KeyboardInterrupt):
                self.run_cases(work, {"a": "sleep", "b": "sleep"}, jobs=1)
            self.assertLess(time.time() - start, 5)
            self.assertEqual(os.listdir(os.path.join(work, "cases")).count("a.done"), 0)
            self.assertEqual(self.run_cases(work, {"a": "ok", "b": "ok"})[0], {})

    def test_added_arm_reuses_the_finished_rows_also_when_it_times_out(self):
        with tempfile.TemporaryDirectory() as work:
            class Arms(FakeRun):
                def command(self, a, src, work, case, data, rows):
                    return super().command(a, src, work, case, data, rows) + [",".join(x.split("=")[0] for x in a.arms.split(","))]

            def go(arms):
                with open(os.path.join(work, "fake.py"), "w") as f:
                    f.write(FAKE)
                pool = lb.Pool(2, 2 * lb.GB, 30, dict(os.environ))
                args = type("A", (), {"arms": arms})()
                cases = {"a": {"case": "a", "mode": "slow_under_load"}}
                self.assertEqual(lb.run_cases(pool, Arms(), args, None, work, cases, None, progress=lambda *_, **__: None), {})
                return {r["arm"]: r for r in lb.json_lines(os.path.join(work, "cases", "a.rows"))}

            first = go("master=1")["master"]
            lb.new_arms(work, "master=1", "master=1,new=2")
            rows = go("master=1,new=2")
            self.assertEqual(rows["master"], first)        # not computed again
            self.assertIn("run", rows["new"])              # its timeout under load ran again alone
            lb.new_arms(work, "master=1,new=2", "master=1,new=3")
            self.assertEqual(list(go("master=1,new=3")), ["master", "new"])
            self.assertNotEqual(go("master=1,new=3")["new"], rows["new"])

    def test_wrong_canary_stops_and_is_computed_again(self):
        with tempfile.TemporaryDirectory() as work:
            os.mkdir(os.path.join(work, "cases"))
            for ext, text in (("rows", '{"id": "196125", "verdict": "failed"}\n'), ("done", "ok")):
                with open(os.path.join(work, "cases", "196125-on." + ext), "w") as f:
                    f.write(text)
            with self.assertRaises(SystemExit) as stop:
                lb.check_canary(lb.RUNS["repair-fidelity"], None, work, {"196125-on": {"id": "196125"}})
            self.assertIn("canary wrong", str(stop.exception))
            self.assertEqual(os.listdir(os.path.join(work, "cases")), [])

    def test_repair_that_ran_out_of_time_is_a_timeout(self):
        self.assertTrue(lb.timed_out({"ok": False, "repair_s": 120.0, "reason": "cancelled"}, 120))
        self.assertFalse(lb.timed_out({"ok": False, "repair_s": 119.9}, 120))

    def test_resume_tries_again_what_gave_no_answer(self):
        with tempfile.TemporaryDirectory() as work:
            self.assertEqual(self.run_cases(work, {"a": "child"}, jobs=1, mem=150 * 1024 * 1024)[0], {"a": "memory"})
            self.assertEqual(self.run_cases(work, {"a": "ok"})[0], {})
            with open(os.path.join(work, "cases", "a.rows"), "w") as f:
                f.write('{"id": "1", "verdict": "process failed"}\n')
            self.assertEqual(self.run_cases(work, {"a": "ok"})[0], {})
            self.assertEqual(lb.json_lines(os.path.join(work, "cases", "a.rows"))[0]["verdict"], "clean")

    def test_rows_of_an_earlier_run_over_the_repair_time_are_computed_again(self):
        with tempfile.TemporaryDirectory() as work:
            os.mkdir(os.path.join(work, "cases"))
            lb.write_rows(os.path.join(work, "cases", "a.rows"), [{"id": "1", "ok": False, "repair_s": 121.0}])
            with open(os.path.join(work, "cases", "a.done"), "w") as f:
                f.write("ok")
            with open(os.path.join(work, "fake.py"), "w") as f:
                f.write(FAKE)
            args = type("A", (), {"timeout": 120})()
            pool = lb.Pool(2, lb.GB, 30, dict(os.environ))
            cases = {"a": {"case": "a", "mode": "ok"}}
            lb.run_cases(pool, FakeRun(), args, None, work, cases, None, progress=lambda *_, **__: None)
            self.assertEqual(lb.json_lines(os.path.join(work, "cases", "a.rows")), [{"id": "1", "verdict": "clean"}])

    def test_removed_arm_keeps_its_rows(self):
        with tempfile.TemporaryDirectory() as work:
            os.mkdir(os.path.join(work, "cases"))
            path = os.path.join(work, "cases", "a.rows")
            lb.write_rows(path, [{"arm": "master"}, {"arm": "x"}])
            self.assertEqual(lb.new_arms(work, "master=1,x=2", "master=1"), "master=1,x=2")
            self.assertEqual(len(lb.json_lines(path)), 2)

    def test_closed_terminal_stops_the_models(self):
        with tempfile.TemporaryDirectory() as work:
            code = ("import os, signal, sys; sys.path.insert(0, sys.argv[1]); import local_bench as lb\n"
                    "lb.stop_on_signals()\n"
                    "cmd = [sys.executable, '-c', 'import os, time; open(sys_argv, \"w\").write(str(os.getpid())); time.sleep(60)'.replace('sys_argv', repr(sys.argv[2]))]\n"
                    "pool = lb.Pool(1, lb.GB, 60, dict(os.environ))\n"
                    "pool.map(['a'], lambda k: (cmd, sys.argv[2] + '.log'), lambda *a: None)\n")
            pid_file = os.path.join(work, "pid")
            p = subprocess.Popen([sys.executable, "-c", code, os.path.dirname(os.path.abspath(__file__)), pid_file], stderr=subprocess.DEVNULL)
            for _ in range(100):
                if lb.read(pid_file):
                    break
                time.sleep(0.05)
            p.send_signal(signal.SIGHUP)
            p.wait(timeout=10)
            with self.assertRaises(ProcessLookupError):
                os.kill(int(lb.read(pid_file)), 0)

    def test_work_folder_inside_the_repository_is_refused(self):
        err = io.StringIO()
        with self.assertRaises(SystemExit), contextlib.redirect_stderr(err), contextlib.redirect_stdout(io.StringIO()):
            lb.main(["repair-fidelity", "--ref", "a" * 40, "--work", os.path.join(lb.REPO, "x"), "--check"])
        self.assertIn("outside the repository", err.getvalue())

    def test_spatial_canary_is_the_scripts_exit_code(self):
        with tempfile.TemporaryDirectory() as work:
            script = os.path.join(work, lb.SPATIAL)
            os.makedirs(os.path.dirname(script))
            with open(script, "w") as f:
                f.write("import sys\nbad = 'plant' in open(sys.argv[-1]).read()\nprint('canary wrong: x' if bad else 'fine'); sys.exit(1 if bad else 0)\n")
            run = lb.Spatial()
            run.src, run.work = work, work
            self.assertEqual(run.canary(None, [{"case": "canary"}], ""), "ok")
            self.assertIn("canary wrong: x", run.canary(None, [{"case": "canary-plant"}], ""))

    def test_scrub(self):
        user = lb.getpass.getuser
        lb.getpass.getuser = lambda: "max"
        self.addCleanup(setattr, lb.getpass, "getuser", user)
        self.assertEqual(lb.scrub({"max_tris": "max", "n": [1]}), {"max_tris": "<user>", "n": [1]})
        out = lb.scrub('{"error": "at /home/someone/x/y.cs", "r": "a/b </tmp/q> 1/2", "w": "/mnt/c/Users/Me Too"}')
        self.assertNotIn("someone", out)
        self.assertNotIn("/mnt/c", out)
        self.assertNotIn("Too", out)
        self.assertIn("a/b", out)
        json.loads(out)

    def test_result_file_is_read_by_the_workflow_script(self):
        with tempfile.TemporaryDirectory() as work:
            path = os.path.join(work, "result.txt")
            lb.write_result(path, {"run": "x"}, [{"case": "1-on", "id": "1"}], "## summary\n| a | b |")
            self.assertEqual(thingi_fidelity.load_rows([path]), [{"case": "1-on", "id": "1"}])

    def test_hollow_canary(self):
        sha, other = "a" * 40, "b" * 40
        args = type("A", (), {"arms": f"master={sha},fix={other}"})()

        def row(k, arm, filled, lib, ok=True):
            return {"id": k, "arm": arm, "ok": ok, "lib": "1.0+" + lib, "shells": [{"cls": "hollow", "filled": f} for f in filled]}
        good = [row("196125", "master", [False] * 3, sha), row("196125", "fix", [False] * 3, other),
                row("96453", "master", [True] * 2, sha), row("96453", "fix", [False] * 2, other)]
        judge = lambda rows: lb.RUNS["hollow"].canary(args, rows, "")
        self.assertEqual(judge(good), "ok")
        self.assertIn("196125 on fix", judge(good[:1] + [row("196125", "fix", [True, False, False], other)] + good[2:]))
        self.assertIn("96453 on master", judge(good[:2] + good[3:]))
        self.assertIn("wrong library in the rows of fix", judge(good[:3] + [row("96453", "fix", [False] * 2, sha)]))

    def test_lost_surface_canary(self):
        run = lb.LostSurface()
        judge = lambda out, err="": (setattr(run, "judged", lambda rows: type("P", (), {"stdout": out, "stderr": err, "returncode": 1})()), run.canary(None, [], ""))[1]
        self.assertEqual(judge("Canaries: as expected\nFiles with a row: 1 of 2"), "ok")     # (rows that are still missing are no wrong canary)
        self.assertIn("INVALID RUN", judge("Canaries: **WRONG OR MISSING, the run is invalid**"))
        self.assertIn("INVALID RUN", judge("Canaries: as expected", "Traceback (most recent call last):\nKeyError: 'x'"))


if __name__ == "__main__":
    unittest.main()
