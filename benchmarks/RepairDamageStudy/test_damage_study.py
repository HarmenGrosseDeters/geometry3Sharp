import csv, os, tempfile, unittest

import damage_study as d

HEAD = "model_id,tris,damage_type,target_share,elapsed_ms,result_reason,outcome,judge_reasons".split(",")


def write(path, rows):
    with open(path, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(HEAD)
        w.writerows(rows)


class DamageStudy(unittest.TestCase):
    def test_every_model_is_in_one_shard(self):
        for count in (1, 5, 40):
            for shards in range(1, min(count, 10) + 1):
                got = [i for s in range(shards) for i in range(d.share(count, s, shards)[0], sum(d.share(count, s, shards)))]
                self.assertEqual(got, list(range(count)))

    def test_summary_names_lost_results_and_missing_cases(self):
        kinds = [("k%d" % i, 0.05) for i in range(d.CASES)]
        with tempfile.TemporaryDirectory() as t:
            old = [[7, 100, k, s, 1000, "", "right", "ok"] for k, s in kinds]
            old[1][6] = "wrong_unmarked"
            new = [list(r) for r in old]
            new[0][6], new[0][7] = "wrong_marked", "bodies=2_vs_1"
            new[1][6] = "right"
            write(os.path.join(t, "old-0.csv"), old)
            write(os.path.join(t, "new-0.csv"), new[:20])
            write(os.path.join(t, "new-1.csv"), new[20:])
            text, missing = d.summary(t, [("old", "a" * 40), ("new", "b" * 40)], 1)
            self.assertEqual(missing, 0)
            self.assertIn("46 cases in both: 44 right in both, 1 became right, 1 are no longer right.", text)
            self.assertIn("- **lost** 7 k0 5 %: right -> wrong_marked (bodies=2_vs_1)", text)
            self.assertIn("| **all** | | 45 / 0 / 0 / 1 / 0 / 0, 46 s | 45 / 0 / 1 / 0 / 0 / 0, 46 s |", text)
            os.remove(os.path.join(t, "new-1.csv"))
            text, missing = d.summary(t, [("old", "a" * 40), ("new", "b" * 40)], 1)
            self.assertEqual(missing, 26)
            self.assertIn("26 cases are missing", text)

    def test_the_list_keeps_the_order_of_the_table(self):
        with tempfile.TemporaryDirectory() as t:
            write(os.path.join(t, "r.csv"), [[9, 3, "a", 1, 0, "", "", ""], [2, 4, "a", 1, 0, "", "", ""], [9, 3, "b", 1, 0, "", "", ""]])
            self.assertEqual(d.study_ids(os.path.join(t, "r.csv")), [(9, 3), (2, 4)])


if __name__ == "__main__":
    unittest.main()
