import json
import os
import pathlib
import unittest

import tritri_prefilter

TIMEOUT_MS = int(os.environ.get('Z3_PILOT_TIMEOUT_MS', '120000'))
ROOT = pathlib.Path(__file__).resolve().parents[2]

# the code that the model describes (ExactMeshArrangement.apart_on_the_line and its use): a change to any of these
# lines must be checked against the model again
CONTRACT = [
    # the call site: the signs of T's vertices to U's plane and of U's to T's, passed in this order
    'int sT0 = ExactPredicates.Orient3d(u0, u1, u2, t0);',
    'int sT1 = ExactPredicates.Orient3d(u0, u1, u2, t1);',
    'int sT2 = ExactPredicates.Orient3d(u0, u1, u2, t2);',
    'int sU0 = ExactPredicates.Orient3d(t0, t1, t2, u0);',
    'int sU1 = ExactPredicates.Orient3d(t0, t1, t2, u1);',
    'int sU2 = ExactPredicates.Orient3d(t0, t1, t2, u2);',
    'bool proper = sT0 != 0 && sT1 != 0 && sT2 != 0 && sU0 != 0 && sU1 != 0 && sU2 != 0;',
    'bool apart = proper && apart_on_the_line(t0, t1, t2, sT0, sT1, sT2, u0, u1, u2, sU0, sU1, sU2);',
    'if (sT0 != sT1 && sT0 != sT2) { i = 0; sTi = sT0; }',
    'else if (sT1 != sT0 && sT1 != sT2) { i = 1; sTi = sT1; }',
    'else { i = 2; sTi = sT2; }',
    'if (sU0 != sU1 && sU0 != sU2) { j = 0; sUj = sU0; }',
    'else if (sU1 != sU0 && sU1 != sU2) { j = 1; sUj = sU1; }',
    'else { j = 2; sUj = sU2; }',
    'Vector3d p1 = pick(t0, t1, t2, i), q1 = pick(t0, t1, t2, i + 1), r1 = pick(t0, t1, t2, i + 2);',
    'Vector3d p2 = pick(u0, u1, u2, j), q2 = pick(u0, u1, u2, j + 1), r2 = pick(u0, u1, u2, j + 2);',
    'if (sTi < 0) { Vector3d w = q2; q2 = r2; r2 = w; }',
    'if (sUj < 0) { Vector3d w = q1; q1 = r1; r1 = w; }',
    'return ExactPredicates.Orient3d(p1, q1, p2, q2) > 0 || ExactPredicates.Orient3d(p1, r1, r2, p2) > 0;',
]


class TriTriPrefilterTests(unittest.TestCase):
    def test_lemma_and_mutants(self):
        ok, report = tritri_prefilter.run(TIMEOUT_MS)
        out = os.environ.get('Z3_TRITRI_REPORT')
        if out:
            pathlib.Path(out).write_text(json.dumps(report, indent=2) + '\n')
        self.assertTrue(ok, report)
        self.assertEqual(14, len(report))

    def test_source_contract(self):
        text = (ROOT / 'mesh_ops' / 'ExactMeshArrangement.cs').read_text(encoding='utf-8')
        for line in CONTRACT:
            self.assertIn(line, text, 'apart_on_the_line changed: check it against tools/Z3Pilot/tritri_prefilter.py')


if __name__ == '__main__':
    unittest.main()
