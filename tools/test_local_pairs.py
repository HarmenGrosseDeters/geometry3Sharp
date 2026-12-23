"""python3 -m unittest discover -s tools -p 'test_local_pairs.py'  (no network, no build)"""
import json, os, subprocess, tempfile, unittest
from unittest import mock

import local_pairs as lp


class LocalPairsTests(unittest.TestCase):
    def test_a_line_cut_off_by_an_interruption_is_left_out(self):
        with tempfile.TemporaryDirectory() as d:
            path = os.path.join(d, "rows")
            with open(path, "w") as f:
                f.write('{"pair": 1}\n{"pair": 2, "pa')
            self.assertEqual([{"pair": 1}], lp.rows_in(path))
            self.assertEqual([], lp.rows_in(path + ".none"))

    def test_rows_without_a_full_answer_run_again(self):
        ok = {"paths": {"repair": {"Union": {"status": "ok"}, "repair_ms": 12, "path": "repair"}}}
        self.assertFalse(lp.failed(ok))
        self.assertFalse(lp.failed({"prepare": {"read": "A"}}))
        for bad in ({"error": "x"}, {"prepare": "crash boom"}, {"paths": {"repair": {"Union": {"status": "timeout"}}}},
                    {"paths": {"pipeline": {"Union": {"status": "crash"}}}}):
            self.assertTrue(lp.failed(bad), bad)

    def test_no_paths_or_names_leave_the_machine(self):
        with mock.patch.object(lp.getpass, "getuser", return_value="jdoe"), mock.patch.object(lp.socket, "gethostname", return_value="BOX-7"):
            got = lp.scrub({"why": r"at C:\Users\jdoe\x.off", "e": "open /home/jdoe/a b/c", "l": ["on BOX-7 by JDoe"], "path": "repair", "n": 3})
        self.assertEqual({"why": "at <path>", "e": "open <path>", "l": ["on <host> by <user>"], "path": "repair", "n": 3}, got)

    def test_silent_operations_are_counted_among_the_judged(self):
        answers = [["right", "silent: wrong solid", "refused"], ["not judged"] * 3, ["silent: invalid", "flagged: invalid", "right"]]
        self.assertEqual((2, 6), lp.silent_count([0, 1, 2], lambda r, p: answers[r], "repair"))

    def test_the_result_is_pushed_under_the_neutral_identity(self):
        with tempfile.TemporaryDirectory() as d:
            remote, result, work = (os.path.join(d, x) for x in ("remote.git", "result", "work"))
            subprocess.run(["git", "init", "-q", "--bare", remote], check=True)
            os.makedirs(result)
            os.makedirs(work)
            with open(os.path.join(result, "summary.txt"), "w") as f:
                f.write("x\n")
            real = lp.sh
            fake = lambda cmd, **kw: remote + "\n" if "get-url" in cmd else real(cmd, **kw)
            with mock.patch.object(lp, "sh", fake):
                lp.push(work, result, "0123456789abcdef")
                lp.push(work, result, "fedcba9876543210")      # a second run from the same work folder
            refs = subprocess.run(["git", "-C", remote, "for-each-ref", "--format=%(refname)|%(authoremail)|%(committeremail)"],
                                  capture_output=True, text=True, check=True).stdout.splitlines()
            self.assertEqual(2, len(refs))
            for line in refs:
                name, author, committer = line.split("|")
                self.assertTrue(name.startswith("refs/heads/runs/web-pairs-"))
                self.assertEqual(("<ci@example.invalid>",) * 2, (author, committer))
            files = subprocess.run(["git", "-C", remote, "ls-tree", "-r", "--name-only", refs[0].split("|")[0]], capture_output=True, text=True, check=True).stdout
            self.assertEqual("web-pairs/summary.txt\n", files)

    def test_temporary_files_and_caches_stay_in_the_work_folder(self):
        with tempfile.TemporaryDirectory() as d:
            env = lp.keep_in(d)
            for key in ("TEMP", "TMP", "PIP_CACHE_DIR", "NUGET_PACKAGES", "NUGET_HTTP_CACHE_PATH", "DOTNET_CLI_HOME"):
                self.assertTrue(env[key].startswith(d + os.sep) and os.path.isdir(env[key]), key)

    def test_the_work_folder_must_be_outside_the_repository(self):
        with self.assertRaises(SystemExit):
            lp.main(["--work", os.path.join(lp.REPO, "w")])


if __name__ == "__main__":
    unittest.main()
