import glob, os, unittest


class DownloadLimit(unittest.TestCase):
    """curl --retry obeys Retry-After, so an ABC download without a limit can wait for hours."""

    def test_every_retried_download_of_an_abc_workflow_has_a_time_limit(self):
        here = os.path.dirname(os.path.abspath(__file__))
        files = glob.glob(os.path.join(here, "..", "..", "..", ".github", "workflows", "*abc*.yml"))
        found = 0
        for p in files:
            if os.path.basename(p) == "real-data-reduce-abc.yml":   # (PR 3881)
                continue
            with open(p) as f:
                for line in f:
                    words = line.split()
                    if "curl" in words and "--retry" in words and words[0] != "#":
                        found += 1
                        self.assertEqual(words[0], "timeout", f"{os.path.basename(p)}: {line.strip()}")
        self.assertGreaterEqual(found, 6)


if __name__ == "__main__":
    unittest.main()
