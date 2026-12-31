import os
import unittest
from pathlib import Path
from tempfile import TemporaryDirectory

import winding_decision_blocks as w
from check_pilot_obligations import ROOT, read_source, run_test, source_contract

TIMEOUT = int(os.environ.get('Z3_PILOT_TIMEOUT_MS', '120000'))
_RUN = []


def cached_run(timeout_ms):
    if not _RUN:
        _RUN.append(w.decision_blocks(timeout_ms))
    return _RUN[0]


class WindingDecisionBlocksTests(unittest.TestCase):
    def test_pilot(self):
        run_test(self, cached_run, 'Z3_WINDING_DECISION_BLOCKS_REPORT')

    def test_every_obligation_has_a_planted_fault_and_satisfiable_premises(self):
        rows = {row['name']: row for row in cached_run(TIMEOUT)['obligations']}
        for name in w.ROWS:
            with self.subTest(row=name):
                self.assertEqual('unsat', rows[name]['result'])
                faults = [row for key, row in rows.items() if key.startswith(name + '__mutant_')]
                self.assertTrue(faults)
                self.assertTrue(all(row['result'] == 'sat' for row in faults))
                if rows[name]['has_premises']:
                    self.assertEqual('sat', rows['premises_satisfiable__' + name]['result'])

    def test_a_fault_in_the_library_file_fails_the_rows_and_the_contract(self):
        """The fault is in the C# file: the contract refuses it, and without the contract a row finds a counterexample."""
        path = 'mesh_ops/ExactMeshBoolean.Classification.cs'
        text = (ROOT / path).read_text(encoding='utf-8-sig')
        for before, after, row in (
                ('if (bm[m]) matters[m] = true;', '', 'merged_matters_differs_from_serial'),
                ('isTouched[m] = false;', '', 'a_piece_starts_with_other_numbers'),
                ('bool[] bAlone = parallel ? new bool[nm] : alone;', 'bool[] bAlone = alone;', 'two_blocks_write_one_slot'),
                ('int lo = b * per, hi = Math.Min(n, lo + per);', 'int lo = b * per, hi = Math.Min(n - 1, lo + per);', 'a_piece_is_in_no_block'),
                ('for (int b = 0; b < blocks; ++b) {\n                            List<int> list', 'for (int b = blocks - 1; b >= 0; --b) {\n List<int> list',
                 'replay_order_differs_from_serial'),
                ('int negativeInFront = negative.Count;', 'int negativeInFront = 0;', 'replay_adds_other_numbers'),
                ('mine[m] = ot.Mesh == m;', 'mine[m] |= ot.Mesh == m;', 'a_piece_reads_what_the_last_one_left'),
                ('bEffect[m] = true;', 'bEffect[m] = b > 0;', 'a_piece_depends_on_its_block')):
            with self.subTest(fault=before), TemporaryDirectory() as directory:
                self.assertIn(before, text)
                root = Path(directory)
                (root / 'mesh_ops').mkdir()
                for file in [*(ROOT / 'mesh_ops').glob('ExactMeshBoolean*.cs'), ROOT / w.GROUPS]:
                    (root / 'mesh_ops' / file.name).write_text(file.read_text(encoding='utf-8-sig'), encoding='utf-8')
                (root / path).write_text(text.replace(before, after, 1), encoding='utf-8')
                with self.assertRaisesRegex(ValueError, 'review the solver transcription'):
                    source_contract(w.BOOLEAN, w.DECISION_ANCHORS, root=root)
                self.assertEqual(['sat'], [r['result'] for r in w.decision_rows(w.read_code(root), TIMEOUT, {row}, faults=False)
                                           if r['name'] == row])

    def test_a_changed_block_count_or_scheduler_is_refused(self):
        text = read_source(w.GROUPS)
        for before, after in (('gParallel.ForRangeCapped(blocks, body, 0);', 'gParallel.ForRangeCapped(blocks - 1, body, 0);'),
                              ('(count + blocks - 1) / blocks', 'count / blocks'),
                              ('(count + BlockSize - 1) / BlockSize', 'count / BlockSize')):
            with self.subTest(fault=before), TemporaryDirectory() as directory:
                self.assertIn(before, text)
                copy = Path(directory) / w.GROUPS
                copy.parent.mkdir()
                copy.write_text(text.replace(before, after, 1), encoding='utf-8')
                with self.assertRaisesRegex(ValueError, 'review the solver transcription'):
                    source_contract(w.GROUPS, w.GROUPS_ANCHORS, root=Path(directory))

    def test_unknown_forms_are_refused(self):
        """A text the models do not cover raises, it does not count as proved."""
        code = w.read_code()
        for row, before, after in (
                ('a_piece_is_in_no_block', 'int lo = b * per,', 'int lo = b * per + shift[b],'),
                ('a_piece_starts_with_other_numbers', 'bool inFront = inside(winding, touched);', 'bool inFront = inside(winding, touched); if (inFront) continue;'),
                ('two_blocks_write_one_slot', 'keep[i] = inFront != inBack;', 'mark(ref keep[i]);'),
                ('a_piece_reads_what_the_last_one_left', 'List<int> bInsideOut = null;', 'List<int> bInsideOut = null; int[] kept = new int[nm];'),
                ('a_piece_starts_with_other_numbers', 'foreach (int m in touched) { winding[m] = 0;', 'if (inBack) foreach (int m in touched) { winding[m] = 0;'),
                ('merged_effect_differs_from_serial', 'if (be[m]) effect[m] = true;', 'if (be[m] && b > 0) effect[m] = true;'),
                ('replay_order_differs_from_serial', 'li < list.Count; ++li', 'li < list.Count; li += 2'),
                ('replay_lists_other_inputs', 'bOutside[m] = true; if (askInsideOut', 'bOutside[m] = true; if (nm > 2 && askInsideOut')):
            with self.subTest(change=after), self.assertRaisesRegex(ValueError, 'unknown form'):
                w.decision_rows(w.plant(code, 'method', before, after), TIMEOUT, {row}, faults=False)

    def test_writes_of_a_block(self):
        """Every write to something shared is seen, whatever its form."""
        code = w.read_code()
        self.assertEqual({('keep', 'i'), ('flip', 'i'), ('front', 'i'), *((f'blk{n}', 'b') for n in ('Outside', 'Matters', 'Effect', 'Alone', 'InsideOut'))},
                         set(w.shared_writes(w.Code(code))))
        for line in ('total += 1;', 'Patches++;', 'openInputs.Add(i);', 'arr.Weights[i] = 1;', 'this.Error = null;', 'stack[i].Clear();', 'matters[m] |= true;',
                     'dec_add(shared, isTouched, touched, 0, 1);', 'measure_inside_out_effect();', 'var q = openInputs; q.Add(i);', 'var q = openInputs; q[0] = i;', 'Counts["pieces"] = i;'):
            with self.subTest(line=line):
                changed = w.plant(code, 'method', 'flip[i] = inFront;', 'flip[i] = inFront; ' + line)
                rows = w.decision_rows(changed, TIMEOUT, {'two_blocks_write_one_slot'}, faults=False)
                self.assertEqual('sat', rows[0]['result'])


if __name__ == '__main__':
    unittest.main()
