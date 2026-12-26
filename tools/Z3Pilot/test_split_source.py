import unittest

import split_termination as st


class SplitSourceTests(unittest.TestCase):
    """The code pilot 4 models (split_termination.py), without the solver: in the fast gate, so that a change of the split
    fails on its pull request (the solver suite test_split_termination.py only runs by hand)."""

    def test_the_source_contract_holds(self):
        st.source_contracts()

    def test_the_source_contract_fails_on_drift(self):
        text = st.read_tree()
        interval = (st.ROOT / st.INTERVAL).read_text(encoding='utf-8-sig').replace('\r\n', '\n')
        st.source_contracts(text, interval)
        drifts = [
            ('if (n0 < 1 || n0 >= iCount)', 'if (n0 < 1)'),                                # the guard of the empty side (before #451)
            ('interval.Center;', '(interval.a + interval.b) * 0.5;'),                       # the midpoint
            ('while (l < iCount && centers', 'while (centers'),                              # the left scan loses its bound
            ('while (r >= 0 && centers', 'while (centers'),                                  # the right scan loses its bound
            ('if ( iCount < minTriCount ) {', 'if ( iCount <= minTriCount ) {'),                 # the leaf test
            ('n1 = iCount - n0;', 'n1 = iCount - n0 + 1;'),                                  # the size of the right side
            ('iStart, n0, depth + 1, minTriCount', 'iStart, n0 + 1, depth + 1, minTriCount'),            # the recursion on the left side
            ('iStart+n0, n1, depth + 1, minTriCount', 'iStart, n1, depth + 1, minTriCount'),             # and on the right side
            ('int leafLimit = Math.Max(TopDownLeafMaxTriCount, 2);', 'int leafLimit = TopDownLeafMaxTriCount;'),  # the leaf limit is not below 2
            (': split_tri_set_midpoint(triangles, centers, 0, count, 0, leafLimit,', ': split_tri_set_midpoint(triangles, centers, 0, count, 0, TopDownLeafMaxTriCount,'),
            ('? split_tri_set_parallel(triangles, centers, count, leafLimit,', '? split_tri_set_parallel(triangles, centers, count, 1,'),
            ('if (s.Count <= limit) return;', 'if (s.Count < limit) return;'),               # the parallel build's leaf test
            ('Math.Max(ParallelBuildSet, minTriCount)', 'minTriCount'),                      # and its limit
            ('const int ParallelBuildSet = 8192;', 'const int ParallelBuildSet = 0;'),
            ('Count = s.Count - n0, Depth', 'Count = s.Count, Depth'),                       # the right side is not smaller
            ('level = new List<build_set>();', ''),                                          # the split sets stay in the level
        ]
        for old, new in drifts:
            self.assertIn(old, text, old)
            with self.assertRaises(ValueError, msg=old):
                st.source_contracts(text.replace(old, new), interval)
        with self.assertRaises(ValueError):
            st.source_contracts(text, interval.replace('(b + a) * 0.5', '(b + a) / 2'))


if __name__ == '__main__':
    unittest.main()
