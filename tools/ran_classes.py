"""Fails when the test classes that ran (trx files) are not the classes that were expected (a `dotnet test --list-tests` output).
Used by .github/workflows/windows-full.yml: a selection that silently loses classes must not pass.
usage: ran_classes.py <list.txt> <run.trx> [<run.trx> ...]"""
import sys
import xml.etree.ElementTree as ET

TRX = "{http://microsoft.com/schemas/VisualStudio/TeamTest/2010}"


def listed_classes(text):
    """the classes of the indented test names after the header of `dotnet test --list-tests`"""
    classes, on = set(), False
    for line in text.splitlines():
        if line.startswith("The following Tests are available"):
            on = True
        elif on and line.startswith("    "):
            method = line.strip().split("(", 1)[0]
            if "." not in method:
                raise ValueError(f"no class in the listed test name: {line.strip()[:200]}")
            classes.add(method.rsplit(".", 1)[0].split(".")[-1])
    return classes


def ran_classes(trx_text):
    return {m.get("className").split(",")[0].split(".")[-1] for m in ET.fromstring(trx_text).iter(TRX + "TestMethod")}


def main(argv):
    if len(argv) < 2:
        print("::error::no list or no trx file")
        return 1
    with open(argv[0], encoding="utf-8-sig", errors="replace") as f:
        expected = listed_classes(f.read())
    ran = set()
    for path in argv[1:]:
        with open(path, "rb") as f:
            ran |= ran_classes(f.read())
    missing, extra = sorted(expected - ran), sorted(ran - expected)
    print(f"test classes expected {len(expected)}, ran {len(expected & ran)}, not listed {len(extra)}")
    for name in missing:
        print(f"::error::did not run: {name}")
    for name in extra:
        print(f"::error::ran but not listed: {name}")
    return 0 if expected and not missing and not extra else 1


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
