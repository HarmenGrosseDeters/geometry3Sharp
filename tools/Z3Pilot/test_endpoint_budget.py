from pathlib import Path
from tempfile import TemporaryDirectory
from unittest import TestCase

from check_pilot_obligations import read_source, run_test, source_contract
from endpoint_budget import ANCHORS, SOURCE, run


class EndpointBudgetTests(TestCase):
    def test_endpoint_budget(self):
        run_test(self, run, 'Z3_ENDPOINT_BUDGET_REPORT')

    def test_source_contract_catches_budget_and_clipping_mutations(self):
        original = read_source(SOURCE)
        for before, after in (
            ('if (lowerBound > MaxPieces)', 'if (lowerBound >= MaxPieces)'),
            ('if (is_ghost_segment(s))\n                            continue;', 'if (false)\n                            continue;'),
            ('return kk >= 0 && (flatMask[ui] & (1 << kk)) != 0 && regionClipped[RegionOf[ui]];',
             'return kk > 0 && (flatMask[ui] & (1 << kk)) != 0 && regionClipped[RegionOf[ui]];'),
            # the sum of the predicted pieces over all triangles (the loop with the capped blocks, #4570)
            ('gParallel.ForRangeCapped(Triangles.Count, (ti) => {', 'gParallel.ForRangeCapped(Triangles.Count - 1, (ti) => {'),
            ('sum += per[ti];', 'sum = per[ti];'),
            ('if (oc0 * oc1 < 0 && op0 * oq0 < 0)', 'if (oc0 * oc1 < 0 && op0 * oq0 <= 0)'),
        ):
            with self.subTest(before=before), TemporaryDirectory() as directory:
                root = Path(directory)
                target = root / SOURCE
                target.parent.mkdir(parents=True)
                mutated = original.replace(before, after)
                self.assertNotEqual(original, mutated)
                target.write_text(mutated)
                with self.assertRaisesRegex(ValueError, 'review the solver transcription'):
                    source_contract(SOURCE, ANCHORS, root=root)
