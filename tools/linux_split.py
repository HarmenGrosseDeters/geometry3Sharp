#!/usr/bin/env python3
"""The full net10.0 suite of the job linux in JOBS jobs split by measured time (owner 2026-12-28; docs/internal/qa/ci-and-gates.md 2.18).

The classes of the test project are packed into JOBS jobs, largest first, with the seconds of tools/linux_times.json (a class that
is not listed counts net48_split.DEFAULT seconds, so a new class is picked up at once). Every job but the last takes its classes by
name; the last takes everything the others do not name, so every test runs in exactly one job, also one of a class that this script
does not find. The number of jobs is fixed, not derived from the time: the jobs of a merge build have to fit into the runner slots.
A filter with hundreds of class names is longer than one command line argument may be, so it goes into a runsettings file.

Usage:
    python3 tools/linux_split.py settings --leg i/n [--without-slow] > FILE   # the runsettings file of job i of n
    python3 tools/linux_split.py summary                                      # the classes and summed seconds of each job
    python3 tools/net48_split.py times FILE.trx... > tools/linux_times.json   # refresh the table from net10.0 test reports
"""

import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import ci_scope  # noqa: E402
import net48_split  # noqa: E402

TIMES = os.path.join(ci_scope.ROOT, "tools", "linux_times.json")
JOBS = 7                              # ci.yml lists as many legs (tools/test_ci_scope.py)
FILTER_TAIL = "Category!=Nightly"     # Nightly runs in nightly.yml only


def bins(names=None, times=None):
    return net48_split.split(net48_split.classes() if names is None else names,
                             net48_split.load_times(TIMES) if times is None else times, JOBS)


def leg_filter(all_bins, i, without_slow=False):
    """the dotnet test filter of job i (0-based)"""
    return net48_split.leg_filter(all_bins, i, FILTER_TAIL + ("&Category!=Slow" if without_slow else ""))


def main(argv):
    mode = argv[0] if argv else ""
    if mode == "settings":
        i, n = (int(x) for x in argv[argv.index("--leg") + 1].split("/"))
        all_bins = bins()
        if n != len(all_bins) or not 1 <= i <= n:
            raise SystemExit(f"job {i} of {n}, but this checkout splits into {len(all_bins)} jobs")
        sys.stdout.write(net48_split.settings(leg_filter(all_bins, i - 1, "--without-slow" in argv)))
    elif mode == "summary":
        times = net48_split.load_times(TIMES)
        for i, b in enumerate(bins()):
            print("job %d: %d classes, about %d summed s" % (i + 1, len(b), sum(times.get(n, net48_split.DEFAULT) for n in b)))
    else:
        raise SystemExit(__doc__)
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
