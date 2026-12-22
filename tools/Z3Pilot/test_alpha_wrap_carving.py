"""Check the MeshAlphaWrap carving & empty-ball model and reject source drift."""
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest import TestCase

import alpha_wrap_carving
from check_pilot_obligations import ROOT, run_test, source_contract, read_source


class AlphaWrapCarvingTests(TestCase):
    def test_alpha_wrap_carving_obligations(self):
        run_test(self, alpha_wrap_carving.run, 'Z3_ALPHA_WRAP_CARVING_REPORT')

    def test_controls_name_existing_obligations(self):
        for builder, controls in ((alpha_wrap_carving.empty_ball_obligations, alpha_wrap_carving.EMPTY_BALL_CONTROLS),
                                  (alpha_wrap_carving.rescaling_obligations, alpha_wrap_carving.RESCALING_CONTROLS)):
            names = {row['name'] for row in builder(8000)}
            self.assertTrue({target for _, target in controls} <= names)

    def test_source_drift_invalidates_the_model(self):
        for source, anchors, before, after in (
            (alpha_wrap_carving.WRAP_SOURCE, alpha_wrap_carving.WRAP_ANCHORS,
             'static bool bit_is_set(ulong[] bits, int c) { return (bits[c >> 6] & (1UL << (c & 63))) != 0; }',
             'static bool bit_is_set(ulong[] bits, int c) { return false; }'),
            (alpha_wrap_carving.WRAP_SOURCE, alpha_wrap_carving.WRAP_ANCHORS,
             'if (label_of(n) != Outside)\n                        continue;\n                    if (roundPool.Count',
             'if (false && label_of(n) != Outside)\n                        continue;\n                    if (roundPool.Count'),
            (alpha_wrap_carving.WRAP_SOURCE, alpha_wrap_carving.WRAP_ANCHORS,
             'bit_set(innerBits, dirtyInnerWords, c);',
             '// omit inner dedup bit'),
            (alpha_wrap_carving.WRAP_SOURCE, alpha_wrap_carving.WRAP_ANCHORS,
             'if (!(key > 0) && roundGates.Count > 0 && roundGates[0].Key > 0) {',
             'if (false) {'),
            (alpha_wrap_carving.WRAP_SOURCE, alpha_wrap_carving.WRAP_ANCHORS,
             'gates.Push(-1 / key, c, i, stampC);', 'gates.Push(1 / key, c, i, stampC);'),
            (alpha_wrap_carving.WRAP_SOURCE, alpha_wrap_carving.WRAP_ANCHORS,
             'g.NewKey = -1 / g.Key;', 'g.NewKey = 1 / g.Key;'),
            (alpha_wrap_carving.WRAP_SOURCE, alpha_wrap_carving.WRAP_ANCHORS,
             'if (r != g.Key && -1 / r != g.Key)', 'if (r != g.Key)'),
            (alpha_wrap_carving.WRAP_SOURCE, alpha_wrap_carving.WRAP_ANCHORS,
             'bool anyMarked = false;',
             'bool anyMarked = true;'),
            (alpha_wrap_carving.WRAP_SOURCE, alpha_wrap_carving.WRAP_ANCHORS,
             'if ((markBits[q >> 6] & (1UL << (q & 63))) != 0) { clash = true; break; }',
             'if (false && (markBits[q >> 6] & (1UL << (q & 63))) != 0) { clash = true; break; }'),
            (alpha_wrap_carving.WRAP_SOURCE, alpha_wrap_carving.WRAP_ANCHORS,
             'bit_set(markBits, dirtyMarkWords, g.C);\n                        if (g.N >= 0) bit_set(markBits, dirtyMarkWords, g.N);',
             'bit_set(markBits, dirtyMarkWords, g.C);'),
            (alpha_wrap_carving.WRAP_SOURCE, alpha_wrap_carving.WRAP_ANCHORS,
             '// carve: writes label[c] and anchor[c] only (n is read: it can be the outside cell of other gates of the round)\n                    bit_set(markBits, dirtyMarkWords, g.C);',
             '// carve: dropped mark'),
            (alpha_wrap_carving.WRAP_SOURCE, alpha_wrap_carving.WRAP_ANCHORS,
             'label[g.C] = Outside;',
             'label[g.N] = Outside;'),
            (alpha_wrap_carving.WRAP_SOURCE, alpha_wrap_carving.WRAP_ANCHORS,
             'const double FastW2Min = 1.1830521861667747e-271;',
             'const double FastW2Min = 0;'),
            (alpha_wrap_carving.WRAP_SOURCE, alpha_wrap_carving.WRAP_ANCHORS,
             'int shift1 = eu + preShift - wExp, shift2 = ev + preShift - wExp;',
             'int shift1 = eu - wExp, shift2 = ev - wExp;'),
            (alpha_wrap_carving.WRAP_SOURCE, alpha_wrap_carving.WRAP_ANCHORS,
             'x = ScaleVec((n1 + ScaleVec(n2, ev - eu)) / denom, shift1);',
             'x = ScaleVec((n1 + ScaleVec(n2, eu - ev)) / denom, shift1);'),
            (alpha_wrap_carving.WRAP_SOURCE, alpha_wrap_carving.WRAP_ANCHORS,
             '(a == 0 || a2 >= 4 * MinNormal)',
             '(a == 0 || a2 >= MinNormal)'),
            (alpha_wrap_carving.WRAP_SOURCE, alpha_wrap_carving.WRAP_ANCHORS,
             'double t = Math.Min(Math.Abs(t0), Math.Abs(t1));',
             'double t = Math.Max(Math.Abs(t0), Math.Abs(t1));'),
            (alpha_wrap_carving.WRAP_SOURCE, alpha_wrap_carving.WRAP_ANCHORS,
             'if (!(Math.Min(t0, t1) > 0) && !(Math.Max(t0, t1) < 0))',
             'if (!(Math.Min(t0, t1) > 0))'),
            (alpha_wrap_carving.DELAUNAY_SOURCE, alpha_wrap_carving.DELAUNAY_ANCHORS,
             'if (n >= 0 && seen.Add(n)) plan.Reads.Add(n);',
             '// omit boundary neighbor from Reads'),
            (alpha_wrap_carving.DELAUNAY_SOURCE, alpha_wrap_carving.DELAUNAY_ANCHORS,
             'cn[4 * pc.Outer + pc.OuterFacet] = id;',
             '// omit neighbor link write'),
        ):
            with self.subTest(source=source, mutation=before), TemporaryDirectory() as directory:
                root = Path(directory)
                original = read_source(source)
                altered = original.replace(before, after, 1)
                self.assertNotEqual(original, altered)
                copy = root / source
                copy.parent.mkdir(parents=True)
                copy.write_text(altered, encoding='utf-8')
                with self.assertRaisesRegex(ValueError, 'review the solver transcription'):
                    source_contract(source, anchors, root=root)
