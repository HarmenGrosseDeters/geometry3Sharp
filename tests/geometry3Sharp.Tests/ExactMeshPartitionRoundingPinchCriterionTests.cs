// Copyright (c) geometry3Sharp contributors. Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1.0.txt
using System.Collections.Generic;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// #2205: the criterion of the post-rounding audit on hand-built complexes of one material (sheet key (1, 0)): a pinch (more than one
    /// fan of the material's triangles at a vertex) is made by the rounding when the rounded complex has more fans at the vertex than the
    /// exact complex. The vertex ids are the global ids of both complexes; a vertex that the exact complex does not have counts one fan.
    /// In a separate file: it uses the internal audit.
    /// </summary>
    public class ExactMeshPartitionRoundingPinchCriterionTests
    {
        // A tet below z = 1 and one above it, which share the point (0, 0, 1) or, with sharedEdge, the segment from (0, 0, 1) to
        // (1, 0, 1). Each corner of the upper tet at a shared point gets the id the caller maps it to (the lower tet's, or another).
        static readonly Vector3d[] Pos = {
            new Vector3d(0, 0, 0), new Vector3d(1, 0, 0), new Vector3d(0, 1, 0), new Vector3d(0, 0, 1),     // 0..3 lower tet
            new Vector3d(0, 1, 2), new Vector3d(1, 2, 2),                                                   // 4, 5 upper tet
            new Vector3d(0, 0, 1), new Vector3d(1, 0, 1),                                                   // 6, 7 copies of 3 and of (1, 0, 1)
            new Vector3d(1, 0, 1),                                                                          // 8 the lower tet's (1, 0, 1) for the edge case
            new Vector3d(-1, -1, 2), new Vector3d(-1, 0, 2), new Vector3d(-2, 0, 2),                        // 9..11 a third tet's far corners (x < 0)
        };

        static void AddTet(List<Index3i> tris, int a, int b, int c, int d)
        {
            tris.Add(new Index3i(a, c, b)); tris.Add(new Index3i(a, b, d)); tris.Add(new Index3i(b, c, d)); tris.Add(new Index3i(c, a, d));
        }

        static List<Index3i> Oriented(List<Index3i> tris)
        {
            // flip each tet (4 consecutive triangles) whose signed volume is negative, so every tet is a positive shell
            var outTris = new List<Index3i>();
            for (int i = 0; i < tris.Count; i += 4) {
                double vol = 0;
                for (int k = 0; k < 4; ++k) {
                    Index3i t = tris[i + k];
                    vol += Pos[t.a].Dot(Pos[t.b].Cross(Pos[t.c]));
                }
                for (int k = 0; k < 4; ++k) {
                    Index3i t = tris[i + k];
                    outTris.Add(vol > 0 ? t : new Index3i(t.a, t.c, t.b));
                }
            }
            return outTris;
        }

        static (List<int> Flagged, int Pinches) Audit(List<Index3i> rounded, List<Index3i> exact, bool compare = true)
        {
            var keys = new List<Index2i> { new Index2i(1, 0) };
            var r = Oriented(rounded);
            ExactMeshPartition.ExactComplexFans fans = null;
            if (compare) {
                var e = Oriented(exact);
                fans = new ExactMeshPartition.ExactComplexFans(Pos, e.ToArray(), new int[e.Count], keys);
            }
            ExactMeshPartition.audit_rounded_orientations(Pos, r.ToArray(), new int[r.Count], keys, fans,
                out List<int> flagged, out List<AxisAlignedBox3d> inverted, out _, out _, out List<AxisAlignedBox3d> pinchBoxes);
            Assert.Empty(inverted);
            Assert.Equal(flagged.Count > 0, pinchBoxes.Count > 0);
            return (flagged, pinchBoxes.Count);
        }

        static List<Index3i> Tets(params (int a, int b, int c, int d)[] tets)
        {
            var tris = new List<Index3i>();
            foreach (var t in tets) AddTet(tris, t.a, t.b, t.c, t.d);
            return tris;
        }

        // a vertex pinch in both complexes: exact, valid
        [Fact]
        public void VertexPinch_InTheExactComplex_IsNotFlagged()
        {
            var both = Tets((0, 1, 2, 3), (3, 4, 5, 7));
            var (flagged, pinches) = Audit(both, both);
            Assert.Equal(0, pinches);
            Assert.Empty(flagged);
        }

        // the upper tet touches at its own vertex 6 in the exact complex (no pinch there), the rounding merged 6 into 3: made by the rounding
        [Fact]
        public void VertexPinch_FromAMergedVertex_IsFlagged()
        {
            var (flagged, pinches) = Audit(Tets((0, 1, 2, 3), (3, 4, 5, 7)), Tets((0, 1, 2, 3), (6, 4, 5, 7)));
            Assert.Equal(1, pinches);
            Assert.Contains(1, flagged);
        }

        // the same without the exact complex (SafeRounding = false: the rounded complex is the exact one): nothing to compare, not flagged
        [Fact]
        public void WithoutAnExactComplex_NothingIsFlagged()
        {
            var (flagged, pinches) = Audit(Tets((0, 1, 2, 3), (3, 4, 5, 7)), null, compare: false);
            Assert.Equal(0, pinches);
            Assert.Empty(flagged);
        }

        // a vertex that the exact complex does not have (new from the Stage 1 repair) counts one fan there
        [Fact]
        public void VertexPinch_AtAVertexTheExactComplexLacks_IsFlagged()
        {
            var (_, pinches) = Audit(Tets((0, 1, 2, 6), (6, 4, 5, 7)), Tets((0, 1, 2, 3), (3, 4, 5, 7)));
            Assert.Equal(1, pinches);
        }

        // three tets at one point: two fans in the exact complex (lower and upper share 3), a third merged into it: 3 > 2, made by the rounding;
        // all three sharing it in the exact complex: 3 = 3, exact
        [Fact]
        public void ThirdFan_FromAMergedVertex_IsFlagged_ThreeExactFansAreNot()
        {
            var rounded = Tets((0, 1, 2, 3), (3, 4, 5, 7), (3, 9, 10, 11));
            Assert.Equal(1, Audit(rounded, Tets((0, 1, 2, 3), (3, 4, 5, 7), (6, 9, 10, 11))).Pinches);
            Assert.Equal(0, Audit(rounded, rounded).Pinches);
        }

        // an edge pinch (the upper tet shares the edge 3-8 of the lower one: a non-manifold edge of four triangles, paired by the radial
        // order): exact when both complexes have it; made by the rounding when the exact upper tet has its own vertices 6 and 7 there
        [Fact]
        public void EdgePinch_IsExact_OrMadeByTheRounding()
        {
            var rounded = Tets((0, 8, 2, 3), (3, 8, 4, 5));
            Assert.Equal(0, Audit(rounded, rounded).Pinches);
            var (flagged, pinches) = Audit(rounded, Tets((0, 8, 2, 3), (6, 7, 4, 5)));
            Assert.Equal(2, pinches);
            Assert.Contains(1, flagged);
        }
    }
}
