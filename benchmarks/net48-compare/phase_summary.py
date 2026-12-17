"""Per-phase medians of phases.csv (run.ps1) for the job summary of net48-compare.yml (#929).

For every runtime and phase: the sum over the cases of the median over the rounds of the phase time (ms). With the runtimes net10.0 (A), net10.0-ns20
(B: the net10.0 host with the netstandard2.0 library) and net48 (C) the table adds the library share of the excess, (B - A) / (C - A), per phase and
in total. Only a Markdown table is printed; nothing of the models is in it.
"""
import csv
import statistics
import sys
from collections import defaultdict


def medians(path):
    """(runtime, phase) -> sum over (stratum, threads, case, op) of the median over the rounds."""
    cells = defaultdict(list)
    with open(path, newline='') as f:
        for r in csv.DictReader(f):
            cells[(r['runtime'], r['phase'], r['stratum'], r['threads'], r['case'], r['op'])].append(float(r['ms']))
    out = defaultdict(float)
    for (runtime, phase, _s, _t, _c, _o), v in cells.items():
        out[(runtime, phase)] += statistics.median(v)
    return out


def total(med, runtime):
    # (the phases are exclusive times; the dotted names are sub-phases that the parent phase also holds, so only the undotted ones are summed)
    return sum(v for (rt, ph), v in med.items() if rt == runtime and '.' not in ph)


def share(a, b, c):
    """Library share of the excess (b - a) / (c - a); None if there is no excess (c <= a)."""
    return None if c - a <= 0 else (b - a) / (c - a)


def render(med):
    runtimes = sorted({rt for rt, _ in med})
    phases = sorted({ph for _, ph in med}, key=lambda p: -med.get(('net48', p), 0.0))
    lines = ['### phases (sum over the cases of the median over the rounds, ms)', '',
             '| phase | ' + ' | '.join(runtimes) + (' | library share of the excess |' if {'net10.0', 'net10.0-ns20', 'net48'} <= set(runtimes) else ' |'),
             '|---|' + '---:|' * len(runtimes) + ('---:|' if {'net10.0', 'net10.0-ns20', 'net48'} <= set(runtimes) else '')]
    full = {'net10.0', 'net10.0-ns20', 'net48'} <= set(runtimes)
    for ph in phases:
        cells = [f"{med.get((rt, ph), 0.0):,.0f}" for rt in runtimes]
        row = f"| {ph} | " + ' | '.join(cells)
        if full:
            sh = share(med.get(('net10.0', ph), 0.0), med.get(('net10.0-ns20', ph), 0.0), med.get(('net48', ph), 0.0))
            row += ' | ' + ('-' if sh is None else f"{sh:.2f}")
        lines.append(row + ' |')
    cells = [f"{total(med, rt):,.0f}" for rt in runtimes]
    row = '| **sum of the undotted phases** | ' + ' | '.join(cells)
    if full:
        sh = share(total(med, 'net10.0'), total(med, 'net10.0-ns20'), total(med, 'net48'))
        row += ' | ' + ('-' if sh is None else f"**{sh:.2f}**")
    lines.append(row + ' |')
    return '\n'.join(lines)


if __name__ == '__main__':
    print(render(medians(sys.argv[1])))
