"""Fails when the test classes that ran (trx files) are not the classes that were expected (a `dotnet test --list-tests` output), or a
class has fewer results than listed tests.
Used by .github/workflows/windows-full.yml: a selection that silently loses classes must not pass.
usage: ran_classes.py <list.txt> <run.trx> [<run.trx> ...]"""
import collections
import sys
import xml.etree.ElementTree as ET

TRX = "{http://microsoft.com/schemas/VisualStudio/TeamTest/2010}"


def listed_classes(text):
    """class -> number of distinct test names after the header of `dotnet test --list-tests` (two theory rows with the same values are
    listed twice and run once: xunit skips the duplicate)"""
    names, on = set(), False
    for line in text.splitlines():
        if line.startswith("The following Tests are available"):
            on = True
        elif on and line.startswith("    "):
            method = line.strip().split("(", 1)[0]
            if "." not in method:
                raise ValueError(f"no class in the listed test name: {line.strip()[:200]}")
            names.add(line.strip())
    return collections.Counter(n.split("(", 1)[0].rsplit(".", 1)[0].split(".")[-1] for n in names)


def ran_classes(trx_text):
    """class -> number of results in one trx file"""
    root = ET.fromstring(trx_text)
    of_id = {t.get("id"): t.find(TRX + "TestMethod").get("className").split(",")[0].split(".")[-1] for t in root.iter(TRX + "UnitTest")}
    return collections.Counter(of_id[r.get("testId")] for r in root.iter(TRX + "UnitTestResult"))


def main(argv):
    if len(argv) < 2:
        print("::error::no list or no trx file")
        return 1
    with open(argv[0], encoding="utf-8-sig", errors="replace") as f:
        expected = listed_classes(f.read())
    ran = collections.Counter()
    for path in argv[1:]:
        with open(path, "rb") as f:
            ran += ran_classes(f.read())
    missing, extra = sorted(set(expected) - set(ran)), sorted(set(ran) - set(expected))
    short = sorted(c for c in set(expected) & set(ran) if ran[c] < expected[c])
    print(f"test classes expected {len(expected)}, ran {len(set(expected) & set(ran))}, incomplete {len(short)}, not listed {len(extra)}")
    for name in missing:
        print(f"::error::did not run: {name}")
    for name in extra:
        print(f"::error::ran but not listed: {name}")
    for name in short:
        print(f"::error::ran only {ran[name]} of {expected[name]} listed tests: {name}")
    return 0 if expected and not missing and not extra and not short else 1


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
