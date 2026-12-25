#!/usr/bin/env python3
"""Compare the constants named in the algorithm documents with their initializers in the library sources (retro item R1219-6).

In docs/internal/design/*_ALGORITHM.md a value written next to a code name is a claim about the code, in one of these forms:
    `Name` = 64        `Name = 64`        `Name` 64        `Name` (default 64)        `Name` = 2^21        `Name` = 200,000        `Name` 5M
For every such pair whose Name is declared in the library with a literal numeric initializer (const, field, property or
local, eg `MaxPasses = 4;`, `1L << 22`, or the name of another such constant), one of the initializers must equal the
value. Names without such an initializer are not checked (they are listed with --verbose). Not claims about a default,
so skipped: ranges ("1 to 4", "0.1 and 0.3"), a setting in a sentence ("with `Name = 3`") and the entries of SETTINGS.
It checks numbers, not the meaning of the sentence. A name declared in several classes passes if any of its values
equals the document's.

Usage:
    python3 tools/check_doc_constants.py [--root <path>] [--verbose]

Exit code 1 on a mismatch, a stale SETTINGS entry, or when nothing at all was checked (a wrong --root).
"""

import argparse
import glob
import os
import re
import sys

SKIP_DIRS = {".git", "bin", "obj", "tests", "benchmarks", "tools", "docs", "node_modules"}

# (document, name, value): the sentence names a setting of the option, not its default
SETTINGS = {
    ("BOOLEAN_ALGORITHM.md", "RoundingRetryOrders", 3.0),    # "the retry with another edit order (RoundingRetryOrders 3)"
    ("REPAIR_ALGORITHM.md", "RoundWindow", 0.0),             # "RoundWindow = 0 selects the serial loop"
}

NUMBER = r"(?:2\^\d+|\d{1,3}(?:,\d{3})+|\d+(?:\.\d+)?(?:[eE][+-]?\d+)?(?:[kM]\b)?)"
# `Name` = 64, `Name` 64, `Name` (64), `Name` (default 64), `Name = 64`
PAIR_RE = re.compile(
    r"`(?:[A-Za-z_]\w*\.)*([A-Z]\w{3,})`\s*(?:=\s*|\(\s*(?:default\s+)?|(?:default\s+)?)(" + NUMBER + r")(?![\w^.,]*\d)"
    r"|`(?:[A-Za-z_]\w*\.)*([A-Z]\w{3,})\s*=\s*(" + NUMBER + r")`")
RANGE_RE = re.compile(r"\s*(?:to|and|or)\s+\d|\s*[-–]\s*\d")
IDENTIFIER_RE = re.compile(r"^(?:[A-Za-z_]\w*\.)*([A-Z]\w{3,})$")
DECL_RE = re.compile(r"\b([A-Z]\w{3,})\s*=\s*([^;,{}()]+?)\s*(?=[;,}])")
LITERAL_RE = re.compile(r"^-?(?:\d[\d_]*(?:\.\d+)?|\.\d+)(?:[eE][+-]?\d+)?[dDfFmMlLuU]*$")
SHIFT_RE = re.compile(r"^(\d+)[lLuU]*\s*<<\s*(\d+)$")


def parse_doc_number(text):
    if text.startswith("2^"):
        return float(2 ** int(text[2:]))
    if text[-1] in "kM":
        return float(text[:-1].replace(",", "")) * (1e3 if text[-1] == "k" else 1e6)
    return float(text.replace(",", ""))


def parse_code_number(text):
    """The value of a literal initializer, or None."""
    text = text.strip()
    m = SHIFT_RE.match(text)
    if m:
        return float(int(m.group(1)) << int(m.group(2)))
    if not LITERAL_RE.match(text):
        return None
    return float(re.sub(r"[dDfFmMlLuU]+$", "", text).replace("_", ""))


def doc_pairs(lines):
    """(line number, name, value) for every name/value pair."""
    for number, line in enumerate(lines, 1):
        for m in PAIR_RE.finditer(line):
            if RANGE_RE.match(line, m.end()) or (m.group(3) and line[:m.start()].endswith("with ")):
                continue
            name, value = (m.group(1), m.group(2)) if m.group(1) else (m.group(3), m.group(4))
            yield number, name, parse_doc_number(value)


def declarations(texts):
    values, aliases = {}, {}
    for text in texts:
        text = re.sub(r"/\*.*?\*/|//[^\n]*", "", text, flags=re.S)
        for m in DECL_RE.finditer(text):
            value = parse_code_number(m.group(2))
            if value is not None:
                values.setdefault(m.group(1), set()).add(value)
                continue
            alias = IDENTIFIER_RE.match(m.group(2).strip())
            if alias:
                aliases.setdefault(m.group(1), set()).add(alias.group(1))
    for name, targets in aliases.items():
        for target in targets:
            if target in values and target != name:
                values.setdefault(name, set()).update(values[target])
    return values


def library_texts(root):
    for dirpath, dirnames, filenames in os.walk(root):
        dirnames[:] = [d for d in dirnames if not (d in SKIP_DIRS and (dirpath == root or d in ("bin", "obj")))]
        for name in filenames:
            if name.endswith(".cs"):
                with open(os.path.join(dirpath, name), encoding="utf-8", errors="replace") as f:
                    yield f.read()


def check(root):
    """(errors, checked count, unchecked names)."""
    values = declarations(library_texts(root))
    errors, checked, unchecked, used = [], 0, set(), set()
    documents = set()
    for path in sorted(glob.glob(os.path.join(root, "docs", "algorithms", "*_ALGORITHM.md"))):
        with open(path, encoding="utf-8") as f:
            lines = f.read().splitlines()
        documents.add(os.path.basename(path))
        for number, name, value in doc_pairs(lines):
            if name not in values:
                unchecked.add(name)
                continue
            checked += 1
            key = (os.path.basename(path), name, value)
            if key in SETTINGS:
                used.add(key)
            elif value not in values[name]:
                in_code = ", ".join(repr(v) for v in sorted(values[name]))
                errors.append(f"{os.path.relpath(path, root)}:{number}: `{name}` is {value!r} in the document, {in_code} in the code")
    for document, name, value in sorted(SETTINGS - used):
        if document in documents:
            errors.append(f"SETTINGS entry ({document}, {name}, {value!r}) matches nothing: remove it")
    return errors, checked, unchecked


def main(argv=None):
    parser = argparse.ArgumentParser(description="Compare constants in the algorithm documents with the code.")
    parser.add_argument("--root", default=".")
    parser.add_argument("--verbose", action="store_true", help="also list the names without a literal initializer")
    args = parser.parse_args(argv)
    errors, checked, unchecked = check(os.path.abspath(args.root))
    for error in errors:
        print(error)
    if args.verbose:
        print("not checked (no literal initializer): " + ", ".join(sorted(unchecked)))
    print(f"check_doc_constants: {len(errors)} mismatches, {checked} values checked")
    return 1 if errors or checked == 0 else 0


if __name__ == "__main__":
    sys.exit(main())
