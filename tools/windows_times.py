"""Writes tools/windows_times.json: seconds per test class on Windows .NET 10, without the Slow tests (the PR legs leave them out). It is
the time table by which tools/ci_scope.py splits the Windows and net48 checks of a pull request. Refresh from a run of windows-full.yml:
  gh run download <run> ; dotnet test tests/geometry3Sharp.Tests -c Release --list-tests --filter Category=Slow > slow.txt
  python3 tools/windows_times.py slow.txt */test-results/*.trx"""
import collections
import json
import os
import sys
import xml.etree.ElementTree as ET

TRX = "{http://microsoft.com/schemas/VisualStudio/TeamTest/2010}"


def seconds_per_class(trx_texts, slow_names=()):
    slow = set(slow_names)
    total = collections.defaultdict(float)
    for text in trx_texts:
        root = ET.fromstring(text)
        of_id = {t.get("id"): t.find(TRX + "TestMethod").get("className").split(",")[0].split(".")[-1].split("+")[-1]
                 for t in root.iter(TRX + "UnitTest")}
        for r in root.iter(TRX + "UnitTestResult"):
            if r.get("testName") in slow:
                continue
            h, m, s = r.get("duration", "0:0:0").split(":")
            total[of_id[r.get("testId")]] += int(h) * 3600 + int(m) * 60 + float(s)
    return {c: round(v, 1) for c, v in sorted(total.items())}


def main(argv):
    with open(argv[0], encoding="utf-8-sig", errors="replace") as f:
        slow = [line.strip() for line in f if line.startswith("    ")]
    texts = []
    for path in argv[1:]:
        with open(path, "rb") as f:
            texts.append(f.read())
    out = os.path.join(os.path.dirname(os.path.abspath(__file__)), "windows_times.json")
    with open(out, "w", encoding="utf-8", newline="\n") as f:
        json.dump(seconds_per_class(texts, slow), f, indent=0)
        f.write("\n")
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
