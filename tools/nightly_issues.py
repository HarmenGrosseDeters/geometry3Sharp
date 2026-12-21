#!/usr/bin/env python3
"""Turns a red nightly run into GitHub issues, one per class of failure (docs/qa/ci-and-gates.md, "Nightly failures").

  collect <trx> <out.json>                  the failures of the run: test, base seed, seed, class, message line
  replay <failures.json> <known.json> <out.json>
                                            runs the seeds again (tonight's, and those of the open issues) with G3_NIGHTLY_REPLAY
  report <replay.json> <sha> <run url>      opens or updates the issues (needs `issues: write`)
  known <known.json>                        the seeds recorded in the open issues (needs `issues: read`)

A failure is filed only when its seed fails again in the replay. An open issue whose seeds all pass gets a comment and is closed.
Seeds are read only from issues and comments the workflow's own account wrote. Python 3 standard library only.
"""
import hashlib
import json
import os
import re
import subprocess
import sys
import xml.etree.ElementTree as ET

LABEL = "nightly-failure"
BOT = "github-actions[bot]"
MAX_SEEDS = 20                 # replayed seeds per night: each is one chain or scene
BASE_VARIABLES = ("G3_FUZZ_NIGHTLY_BASE", "G3_METAMORPHIC_NIGHTLY_BASE")
NS = "{http://microsoft.com/schemas/VisualStudio/TeamTest/2010}"
TEST = re.compile(r"[A-Za-z0-9_.]{1,200}")
# "seed 1041554: ..." or "tolerance seed 1040466 A^B: ..." at the start of a line; not the header "... nightly base seed N"
SEED_LINE = re.compile(r"^(?:[A-Za-z-]+ )?seed[ -](\d{1,10})\b[^:\n]*: (.*)$")
BASE = re.compile(r"(?:base seed|nightly base|G3_[A-Z_]*BASE=) ?(\d{1,10})")


def signature(text):
    """the class of a failure line: without the step index, numbers and the details after the first ';' or position"""
    s = re.sub(r"^pipeline fuzzer: step \d+ ", "", text.strip())
    s = re.split(r";|, eg at |: vertex ", s)[0]
    s = re.sub(r"-?\d+(\.\d+)?([Ee][-+]?\d+)?", "#", s)
    return s[:150].strip()


def short(test):
    return test.split("(")[0].rsplit(".", 1)[-1]


def parse_trx(path):
    """(names of all tests that ran, {failed test: message})"""
    ran, failed = [], {}
    for r in ET.parse(path).getroot().iter(NS + "UnitTestResult"):
        name = r.get("testName", "")
        ran.append(name)
        if r.get("outcome") == "Failed":
            m = r.find("%sOutput/%sErrorInfo/%sMessage" % (NS, NS, NS))
            failed[name] = (m.text or "") if m is not None else ""
    return ran, failed


def failures_of(failed):
    out = []
    for test, message in sorted(failed.items()):
        base = BASE.search(message)
        seeds = []
        for line in message.splitlines():
            m = SEED_LINE.match(line.strip()) if not line.startswith((" shrunk", "  ")) else None
            if m:
                seeds.append((int(m.group(1)), m.group(2)))
        if not seeds:
            first = next((l.strip() for l in message.splitlines() if l.strip()), "no message")
            seeds = [(None, first)]
        for seed, text in seeds:
            out.append({"test": test.split("(")[0], "base": int(base.group(1)) if base else None, "seed": seed,
                        "class": "%s: %s" % (short(test), signature(text)), "line": text[:600]})
    return out


def replay_plan(failures, known):
    """{base: {test: set of seeds}}: tonight's seeds first, then the recorded ones, MAX_SEEDS in total"""
    plan, count = {}, 0
    for f in list(failures) + list(known):
        if f.get("seed") is None or f.get("base") is None or not TEST.fullmatch(f.get("test", "")) or count >= MAX_SEEDS:
            continue
        seeds = plan.setdefault(int(f["base"]), {}).setdefault(f["test"], set())
        if int(f["seed"]) not in seeds:
            seeds.add(int(f["seed"]))
            count += 1
    return plan


def run_replay(plan, run=subprocess.run):
    """{(test, base, seed): "fails" | "passes"}; a seed of a test that did not run has no entry"""
    result = {}
    for i, (base, tests) in enumerate(sorted(plan.items())):
        seeds = sorted(set().union(*tests.values()))
        env = dict(os.environ, G3_NIGHTLY_REPLAY=",".join(map(str, seeds)))
        for v in BASE_VARIABLES:
            env[v] = str(base)
        trx = "replay-%d.trx" % i
        flt = "|".join("FullyQualifiedName~%s" % t for t in sorted(tests))
        run(["dotnet", "test", "tests/geometry3Sharp.Tests", "-c", "Release", "--no-build", "--filter", flt,
             "--logger", "trx;LogFileName=" + trx, "--results-directory", "replay-results"], env=env, check=False)
        path = os.path.join("replay-results", trx)
        if not os.path.exists(path):
            continue
        ran, failed = parse_trx(path)
        again = failures_of(failed)
        for test, wanted in tests.items():
            if not any(r.split("(")[0] == test for r in ran):
                continue
            mine = [f for f in again if f["test"] == test]
            # a test that failed without naming a seed says nothing about the seeds
            if mine and all(f["seed"] is None for f in mine):
                continue
            for s in wanted:
                result[(test, base, s)] = "fails" if any(f["seed"] == s for f in mine) else "passes"
    return result


def marker(cls):
    return "<!-- nightly-class: %s -->" % hashlib.sha1(cls.encode()).hexdigest()[:12]


def seed_marker(f):
    return "<!-- nightly-seed: %s %s %s -->" % (f["test"], f["base"], f["seed"])


SEED_MARKER = re.compile(r"<!-- nightly-seed: ([A-Za-z0-9_.]{1,200}) (\d{1,10}) (\d{1,10}) -->")


def recorded_seeds(texts):
    return [{"test": t, "base": int(b), "seed": int(s)} for text in texts for t, b, s in SEED_MARKER.findall(text or "")]


def describe(entries, sha, url):
    lines = ["- seed %s (base %s) on %s: `%s`" % (f["seed"], f["base"], sha[:9], f["line"].replace("`", "'")) for f in entries]
    markers = [seed_marker(f) for f in entries if f["seed"] is not None and f["base"] is not None]
    return "\n".join(lines + ["", "Run: " + url] + markers)


def decide(failures, replay, issues, sha, url):
    """the changes to make: ("create", title, body) | ("comment", number, body) | ("close", number, body).
    issues: [{number, body, seeds}] of the open issues of this workflow. replay: {(test, base, seed): outcome}"""
    actions, by_class = [], {}
    for f in failures:
        # a failure without a seed (a plain assertion, a crash) cannot be replayed and is filed as it is
        if f["seed"] is None or f["base"] is None or replay.get((f["test"], f["base"], f["seed"])) == "fails":
            by_class.setdefault(f["class"], []).append(f)
    touched = set()
    for cls, entries in sorted(by_class.items()):
        issue = next((i for i in issues if marker(cls) in (i["body"] or "")), None)
        if issue is None:
            body = "%s\n\nThe nightly run failed, and each seed below failed again when replayed.\n\n%s\n\nReplay: `G3_NIGHTLY_REPLAY=<seed>` with `%s=<base>`." % (
                marker(cls), describe(entries, sha, url), BASE_VARIABLES[0])
            actions.append(("create", "Nightly: " + cls[:200], body))
            continue
        touched.add(issue["number"])
        have = {(s["test"], s["base"], s["seed"]) for s in issue["seeds"]}
        new = [f for f in entries if f["seed"] is not None and (f["test"], f["base"], f["seed"]) not in have]
        if new:
            actions.append(("comment", issue["number"], "New seeds of this class.\n\n" + describe(new, sha, url)))
    for i in issues:
        outcomes = [replay.get((s["test"], s["base"], s["seed"])) for s in i["seeds"]]
        if i["number"] not in touched and outcomes and all(o == "passes" for o in outcomes):
            actions.append(("close", i["number"], "All %d recorded seeds pass on %s. Run: %s" % (len(outcomes), sha[:9], url)))
    return actions


def gh(args, payload=None):
    r = subprocess.run(["gh", "api"] + args + (["--input", "-"] if payload is not None else []),
                       input=json.dumps(payload) if payload is not None else None, capture_output=True, text=True, check=True)
    return json.loads(r.stdout) if r.stdout.strip() else None


def open_issues(repo, api=gh):
    out = []
    for i in api(["-X", "GET", "repos/%s/issues" % repo, "-f", "labels=" + LABEL, "-f", "state=open", "-f", "per_page=100"]):
        if i.get("pull_request") or i["user"]["login"] != BOT:
            continue
        comments = api(["-X", "GET", "repos/%s/issues/%d/comments" % (repo, i["number"]), "-f", "per_page=100"])
        texts = [i["body"]] + [c["body"] for c in comments if c["user"]["login"] == BOT]
        out.append({"number": i["number"], "body": i["body"], "seeds": recorded_seeds(texts)})
    return out


def apply(actions, repo, api=gh):
    for kind, what, body in actions:
        if kind == "create":
            api(["-X", "POST", "repos/%s/issues" % repo], {"title": what, "body": body, "labels": [LABEL]})
        else:
            api(["-X", "POST", "repos/%s/issues/%d/comments" % (repo, what)], {"body": body})
            if kind == "close":
                api(["-X", "PATCH", "repos/%s/issues/%d" % (repo, what)], {"state": "closed", "state_reason": "completed"})


def load(path, default):
    if not os.path.exists(path):
        return default
    with open(path, encoding="utf-8") as f:
        return json.load(f)


def save(path, value):
    with open(path, "w", encoding="utf-8") as f:
        json.dump(value, f, indent=1)


def main(argv):
    cmd, args = argv[1], argv[2:]
    repo = os.environ.get("GITHUB_REPOSITORY", "")
    if cmd == "collect":
        trx, out = args
        if os.path.exists(trx):
            failures = failures_of(parse_trx(trx)[1])
        else:
            failures = [{"test": "nightly", "base": None, "seed": None, "class": "nightly: the run left no test results",
                         "line": "no trx: a build failure, a crash or a timeout"}]
        save(out, failures)
    elif cmd == "known":
        save(args[0], [s for i in open_issues(repo) for s in i["seeds"]])
    elif cmd == "replay":
        failures = load(args[0], [])
        save(args[2], {"failures": failures, "outcomes": []})   # a replay cut off by its timeout still reports the failures without a seed
        outcome = run_replay(replay_plan(failures, load(args[1], [])))
        save(args[2], {"failures": failures, "outcomes": [list(k) + [v] for k, v in outcome.items()]})
    elif cmd == "report":
        data = load(args[0], None)
        if data is None:
            print("no replay results: nothing to report")
            return 0
        outcome = {(t, b, s): v for t, b, s, v in data["outcomes"]}
        actions = decide(data["failures"], outcome, open_issues(repo), args[1], args[2])
        for a in actions:
            print(a[0], a[1])
        apply(actions, repo)
    else:
        sys.exit(__doc__)
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv))
