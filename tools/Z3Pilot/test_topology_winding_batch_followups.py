import json
import os
from pathlib import Path
import tempfile
import unittest

import topology_winding_batch_followups as t
from check_pilot_obligations import source


class TopologyWindingBatchFollowupTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.report = t.run(int(os.environ.get('Z3_PILOT_TIMEOUT_MS', '120000')))
        output = os.environ.get('Z3_TOPOLOGY_WINDING_BATCH_FOLLOWUPS_REPORT')
        if output:
            Path(output).write_text(json.dumps(cls.report, indent=2) + '\n', encoding='utf-8')

    def rows(self):
        return [r for p in self.report['pilots'].values() for r in p['obligations']]

    def test_capacity_geometry_and_cancellation(self):
        self.assertTrue(self.report['passed'], json.dumps(self.report, indent=2))

    def test_assumptions_are_satisfiable(self):
        for r in self.rows():
            self.assertEqual('sat', r['assumptions_result'], r['name'])

    def test_every_unsat_row_is_a_lemma_or_has_a_sat_control(self):
        names = {r['name']: r for r in self.rows()}
        for name, r in names.items():
            if r['expected'] != 'unsat' or name.startswith('lemma_'):
                continue
            controls = [c for n, c in names.items() if n.startswith(name + '_control_')]
            self.assertTrue(controls, name)
            for c in controls:
                self.assertEqual('sat', c['expected'], c['name'])
                self.assertEqual('sat', c['result'], c['name'])

    def test_drift_in_a_pinned_span_is_detected(self):
        for path, start, end, digest in t.ANCHORS:
            text = t.read_source(path)
            left = text.index(start)
            cut = left + len(start)
            mutated = text[:cut] + 'X' + text[cut:]
            with tempfile.TemporaryDirectory() as d:
                target = Path(d) / path
                target.parent.mkdir(parents=True)
                target.write_text(mutated, encoding='utf-8')
                with self.assertRaises(ValueError, msg=path + ' ' + start):
                    source(path, start, end, digest, root=Path(d))

    def test_unknown_source_forms_fail_instead_of_modelling_something_else(self):
        with self.assertRaises(ValueError):
            t.parse_fit('return rawRefCount(vid) + add < 7;')
        with self.assertRaises(ValueError):
            t.parse_overlap_ops('return true;')
        with self.assertRaises(ValueError):
            t.parse_cull_ops('bool missesMeshBox = false;')
        with self.assertRaises(ValueError):
            t.parse_cull_ops('missesMeshBox = meshBox.Max.x < bx.Min.x || bx.Max.x < meshBox.Min.x;')

    def test_unknown_forms_of_execute_are_refused(self):
        execute = t.span('spatial/MeshBatchQueries.cs', 'static BatchStatus Execute(')
        t.parse_execute(execute)
        answer = 'one(order != null ? order[i] : i);'
        for before, after in ((answer, 'if (cancelF != null && cancelF()) return;\n' + answer),      # an exit that no model reads
                              (answer, answer + ' if (i == 7) break;'),
                              ('int cancelled = 0;', 'int cancelled = 0; n = 0;'),
                              ('BatchStatus.Cancelled : BatchStatus.Ok', 'BatchStatus.MeshModified : BatchStatus.Ok'),
                              ('Volatile.Write(ref cancelled, 1);', 'Volatile.Write(ref cancelled, 0);')):
            with self.subTest(after=after):
                self.assertIn(before, execute)
                with self.assertRaises(ValueError):
                    t.parse_execute(execute.replace(before, after, 1))
        for before, after in (('(i & 63) == 0', '(i & 65) == 0'), ('(i & 63) == 0', '(i % 64) == 0'),
                              ('i > start && ', 'i > start && options.Parallel && ')):
            with self.subTest(after=after):
                self.assertIn(before, execute)
                with self.assertRaises(ValueError):
                    t.cancellation_rows(1000, execute.replace(before, after, 1))

    def test_guard_parsing_follows_the_flip_text(self):
        flip = t.span('mesh/DMesh3_edge_operators.cs', 'public MeshResult FlipEdge(int eab')
        self.assertEqual({('c', 1), ('d', 1)}, t.parse_flip_guards(flip))
        self.assertEqual({('c', 1)}, t.parse_flip_guards(flip.replace(' || vertex_refs_fit(d, 1) == false', '')))
