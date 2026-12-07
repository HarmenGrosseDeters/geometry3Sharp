from unittest import TestCase

import stage5_path_choice as m


class Stage5PathChoiceTests(TestCase):
    def test_every_query_has_its_expected_answer(self):
        for row in m.run():
            with self.subTest(row['name']):
                self.assertEqual(row['expect'], row['got'], row.get('witness'))

    def test_the_corner_check_finds_a_rule_that_ignores_the_overlap(self):
        # control: the gate without the overlap term, on planes with coplanar overlap, is caught at a corner of the band
        row = m.corners_unsat('control', '2', lambda S, n, k: S >= 99 * n)
        self.assertEqual('sat', row['got'])

    def test_measured_witnesses_fall_on_the_predicted_side(self):
        # (N, S, kmin, cheaper path) from the procedural probes on master 66a9f14f, one thread (COPLANAR_REGION_CLIPPING.md)
        cases = [
            ('fan cylinder hub 64', 64, 64 * 74, 0, 'legacy'),
            ('fan cylinder hub 1024', 1024, 1024 * 1034, 0, 'proxy'),
            ('plate 51k + fan hub 2000', 53200, 2000 * 2004 + 51200 * 18, 0, 'legacy'),
            ('plate 51k + fan hub 8000', 59200, 8000 * 8004 + 51200 * 18, 0, 'proxy'),
            ('grid box face 120', 28800, 28800 * 18, 0, 'legacy'),
        ]
        for name, n, S, k, cheaper in cases:
            with self.subTest(name):
                self.assertEqual(cheaper == 'proxy', S + 300 * k >= 100 * n)

    def test_the_code_states_the_rule_of_the_model(self):
        # source contract: the constants and the decision of ExactMeshArrangement.select_proxy_planes are the model's gate2
        # (K = 100, overlap weight 300, inclusive), so that a change of either fails here
        from pathlib import Path
        src = (Path(__file__).resolve().parents[2] / 'mesh_ops' / 'ExactMeshArrangementRegions.cs').read_text(encoding='utf-8-sig')
        self.assertIn('internal const int DefaultLinearProxyCostRatio = 100;', src)
        self.assertIn('internal const int LinearProxyOverlapWeight = 300;', src)
        self.assertIn('pass[r] = S[r] + LinearProxyOverlapWeight * kmin[r] >= K * n[r];', src)
        self.assertIn('long k = ka < kb ? ka : kb;', src)
