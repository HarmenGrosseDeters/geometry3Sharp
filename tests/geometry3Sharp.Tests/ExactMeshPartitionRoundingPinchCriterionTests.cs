// Copyright (c) geometry3Sharp contributors. Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1.0.txt
using System;
using System.Collections.Generic;
using System.Linq;
using System.Numerics;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// #2205: the criterion of the post-rounding audit on hand-built complexes of one material (sheet key (1, 0)): a pinch (more than one
    /// fan of the material's triangles at a vertex) is valid when every fan of the rounded complex there comes from its own fan of the
    /// exact complex at the vertex's merge class (sharing a vertex id, mapped to the survivors of merges); otherwise the rounding made it.
    /// The vertex ids are the global ids of both complexes. In a separate file: it uses the internal audit.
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
            new Vector3d(0, 0, 1),                                                                          // 12 another copy of 3 (a merge survivor)
            new Vector3d(0, 1, 2), new Vector3d(1, 2, 2), new Vector3d(1, 0, 1),                            // 13..15 copies of 4, 5, 7 (merge survivors)
        };

        // the exact points of Pos (integers)
        static readonly ExactPoint3[] ExactPos = Pos.Select(p => ExactPoint3.FromInteger(new BigInteger(p.x), new BigInteger(p.y), new BigInteger(p.z))).ToArray();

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

        static (List<int> Flagged, int Pinches) Audit(List<Index3i> rounded, List<Index3i> exact, bool compare = true, List<int>[] merged = null,
            bool orient = true)
        {
            var keys = new List<Index2i> { new Index2i(1, 0) };
            var r = orient ? Oriented(rounded) : rounded;
            ExactMeshPartition.ExactComplexFans fans = null;
            if (compare) {
                var e = Oriented(exact);
                fans = new ExactMeshPartition.ExactComplexFans(ExactPos, e.ToArray(), new int[e.Count], keys) { Merged = merged };
            }
            ExactMeshPartition.audit_rounded_orientations(Pos, r.ToArray(), new int[r.Count], keys, fans,
                out List<int> flagged, out List<AxisAlignedBox3d> inverted, out _, out _, out List<AxisAlignedBox3d> pinchBoxes);
            if (orient) {
                Assert.Empty(inverted);
                Assert.Equal(flagged.Count > 0, pinchBoxes.Count > 0);
            }
            return (flagged, pinchBoxes.Count);
        }

        static List<int>[] MergedInto(int survivor, params int[] dropped)
        {
            var merged = new List<int>[Pos.Length];
            merged[survivor] = dropped.ToList();
            return merged;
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
    
        // B1 (exact review): the counts agree (two fans at 3 in both complexes) but not the fans: in the exact complex the upper tet touches the
        // lower one at 3 and the third tet has its own vertex 6; the rounding moved the contact to the third tet. Its fan at 3 comes from no
        // exact fan at 3, so the rounding made that contact
        [Fact]
        public void EqualCountsWithAnotherContact_IsFlagged()
        {
            var exact = Tets((0, 1, 2, 3), (3, 4, 5, 7), (6, 9, 10, 11));
            var rounded = Tets((0, 1, 2, 3), (6, 4, 5, 7), (3, 9, 10, 11));
            var (flagged, pinches) = Audit(rounded, exact);
            Assert.Equal(1, pinches);
            Assert.Contains(1, flagged);
            // the same with the third tet first, so its fan (from no exact fan at 3) is the first rounded fan
            Assert.Equal(1, Audit(Tets((3, 9, 10, 11), (0, 1, 2, 3), (6, 4, 5, 7)), exact).Pinches);
        }

        // an exact pinch at 3 whose upper tet's other vertices the rounding merged into others (4, 5, 7 into 13, 14, 15): the rounded fan's
        // vertices are the survivors of the exact fan's, so it still comes from that fan, and the pinch is exact
        [Fact]
        public void ExactPinch_WhoseNeighboursWereMerged_IsNotFlagged()
        {
            var exact = Tets((0, 1, 2, 3), (3, 4, 5, 7));
            var rounded = Tets((0, 1, 2, 3), (3, 13, 14, 15));
            var merged = new List<int>[Pos.Length];
            merged[13] = new List<int> { 4 };
            merged[14] = new List<int> { 5 };
            merged[15] = new List<int> { 7 };
            Assert.Equal(0, Audit(rounded, exact, merged: merged).Pinches);
        }

        // B2: an exact pinch at 3 whose vertex the rounding merged into another one (12, at the same place): the merge class of 12 has the
        // exact fans of 3, so the pinch is exact; without the merge class it would be flagged. A third tet with its own exact vertex 12 is
        // brought into contact with them by that merge: its fan comes from another exact vertex than the others, so that contact is flagged
        [Fact]
        public void ExactPinch_MergedIntoAnotherVertex_IsNotFlagged()
        {
            var exact = Tets((0, 1, 2, 3), (3, 4, 5, 7));
            var rounded = Tets((0, 1, 2, 12), (12, 4, 5, 7));
            Assert.Equal(0, Audit(rounded, exact, merged: MergedInto(12, 3)).Pinches);
            Assert.Equal(1, Audit(rounded, exact).Pinches);

            var exact3 = Tets((0, 1, 2, 3), (3, 4, 5, 7), (12, 9, 10, 11));
            var rounded3 = Tets((0, 1, 2, 12), (12, 4, 5, 7), (12, 9, 10, 11));
            Assert.Equal(1, Audit(rounded3, exact3, merged: MergedInto(12, 3)).Pinches);
        }

        // the rounding merged two vertices at one place (6 into 3) that were in separate fans: each rounded fan comes from an exact fan of the
        // merge class, but from different exact vertices, so the merge made the contact
        [Fact]
        public void MergeOfTwoSeparateVertices_IsFlagged()
        {
            var exact = Tets((0, 1, 2, 3), (6, 4, 5, 7));
            var rounded = Tets((0, 1, 2, 3), (3, 4, 5, 7));
            Assert.Equal(1, Audit(rounded, exact, merged: MergedInto(3, 6)).Pinches);
        }

        // item 5: two triangles of one run at an edge are not paired: a tet with one face reversed has two fans at the face's corners, from
        // one exact fan each, so the audit flags them (joining them without the run check would make one fan and hide it)
        [Fact]
        public void TrianglesOfOneRunAtAnEdge_AreNotJoined()
        {
            var exact = Tets((0, 1, 2, 3));
            var rounded = Oriented(Tets((0, 1, 2, 3)));
            rounded[0] = new Index3i(rounded[0].a, rounded[0].c, rounded[0].b);
            var (flagged, pinches) = Audit(rounded, exact, orient: false);
            Assert.Equal(3, pinches);
            Assert.Contains(1, flagged);
        }

        // B3: the exact complex is paired at a non-manifold edge by the radial order of its exact points. Two tets share the edge 0-1 (an exact
        // edge pinch): T1 = (0, 1, a1, a2), T2 = (0, 1, b1, b2), at angles 0 < atan(1/(R+1)) < atan(1/R) < atan(2/R) around the edge, R = 2^60.
        // As doubles a2 = (R + 1, 1, 0) rounds onto b1 = (R, 1, 0), the order ties and the pairing would join a face of T1 with one of T2
        [Fact]
        public void ExactFans_UseTheExactRadialOrder()
        {
            BigInteger R = BigInteger.Pow(2, 60);
            var pts = new[] {
                ExactPoint3.FromInteger(0, 0, 0), ExactPoint3.FromInteger(0, 0, 1),
                ExactPoint3.FromInteger(R, 0, 0), ExactPoint3.FromInteger(R + 1, 1, 0),     // 2, 3: a1, a2
                ExactPoint3.FromInteger(R, 1, 0), ExactPoint3.FromInteger(R, 2, 0),         // 4, 5: b1, b2
            };
            // T2 first, so that a tie of the double order puts b1's face before a2's
            var tris = new List<Index3i>();
            foreach (var (a, b, c, d) in new[] { (0, 1, 4, 5), (0, 1, 2, 3) }) {
                var tet = new[] { new Index3i(a, c, b), new Index3i(a, b, d), new Index3i(b, c, d), new Index3i(c, a, d) };
                int sign = ExactMeshPartition.exact_orient3d(pts[a], pts[b], pts[c], pts[d]);
                foreach (Index3i t in tet) tris.Add(sign > 0 ? t : new Index3i(t.a, t.c, t.b));
            }
            var keys = new List<Index2i> { new Index2i(1, 0) };
            var exactFans = new ExactMeshPartition.ExactComplexFans(pts, tris, new int[tris.Count], keys).Of(1);
            Assert.Equal(new[] { "1,2,3", "1,4,5" }, exactFans[0].Select(f => string.Join(",", f)).OrderBy(x => x));

            // the same with the points rounded to doubles: a different pairing (the test would not see the exact order otherwise)
            var rounded = pts.Select(q => ExactPoint3.FromInteger(new BigInteger((double)q.X), new BigInteger((double)q.Y), new BigInteger((double)q.Z))).ToArray();
            var doubleFans = new ExactMeshPartition.ExactComplexFans(rounded, tris, new int[tris.Count], keys).Of(1);
            Assert.NotEqual(exactFans[0].Select(f => string.Join(",", f)).OrderBy(x => x), doubleFans[0].Select(f => string.Join(",", f)).OrderBy(x => x));
        }

        // the exact fans at 3 of Tets((0, 1, 2, 3), (3, 4, 5, 7)): A = {0, 1, 2}, B = {4, 5, 7}
        static ExactMeshPartition.ExactComplexFans VertexPinchFans(List<int>[] merged)
        {
            var e = Oriented(Tets((0, 1, 2, 3), (3, 4, 5, 7)));
            return new ExactMeshPartition.ExactComplexFans(ExactPos, e.ToArray(), new int[e.Count], new List<Index2i> { new Index2i(1, 0) }) { Merged = merged };
        }

        // delta review item 1: the coupled escalation merges in place between audits, also two survivors that both have classes (the total
        // size of the classes stays the same). An instance judged before such a merge must use the new survivors: 4 now survives as 14
        [Fact]
        public void MergeOfTwoSurvivors_BetweenAudits_IsSeenByTheSameInstance()
        {
            var merged = new List<int>[Pos.Length];
            merged[13] = new List<int> { 4 };
            merged[14] = new List<int> { 9 };
            var fans = VertexPinchFans(merged);
            Assert.True(fans.IsExactPinch(1, 3, new List<int[]> { new[] { 0, 1, 2 }, new[] { 5, 7, 13 } }));
            merged[14] = new List<int> { 9, 13, 4 };
            merged[13] = null;
            var after = new List<int[]> { new[] { 0, 1, 2 }, new[] { 10, 11, 14 } };
            Assert.True(VertexPinchFans(merged).IsExactPinch(1, 3, after));
            Assert.True(fans.IsExactPinch(1, 3, after));
        }

        // an exact edge pinch along 0-7: tets (0, 7, 1, 2) and (0, 7, 5, 6) on opposite sides of the edge; at 0 the exact fans are
        // A = {1, 2, 7} and B = {5, 6, 7}, and 7 is a vertex of both
        static ExactMeshPartition.ExactComplexFans EdgePinchFans()
        {
            var pts = new ExactPoint3[8];
            for (int i = 0; i < pts.Length; ++i) pts[i] = ExactPoint3.FromInteger(0, 0, 0);
            pts[7] = ExactPoint3.FromInteger(0, 0, 1);
            pts[1] = ExactPoint3.FromInteger(1, 0, 0); pts[2] = ExactPoint3.FromInteger(1, 1, 0);
            pts[5] = ExactPoint3.FromInteger(-1, 0, 0); pts[6] = ExactPoint3.FromInteger(-1, -1, 0);
            var tris = new List<Index3i>();
            foreach (var (a, b, c, d) in new[] { (0, 7, 1, 2), (0, 7, 5, 6) }) {
                var tet = new[] { new Index3i(a, c, b), new Index3i(a, b, d), new Index3i(b, c, d), new Index3i(c, a, d) };
                int sign = ExactMeshPartition.exact_orient3d(pts[a], pts[b], pts[c], pts[d]);
                foreach (Index3i t in tet) tris.Add(sign > 0 ? t : new Index3i(t.a, t.c, t.b));
            }
            var fans = new ExactMeshPartition.ExactComplexFans(pts, tris, new int[tris.Count], new List<Index2i> { new Index2i(1, 0) });
            Assert.Equal(new[] { "1,2,7", "5,6,7" }, fans.Of(1)[0].Select(f => string.Join(",", f)).OrderBy(x => x));
            return fans;
        }

        static bool EdgePinchAccepts(params int[][] roundedFans) => EdgePinchFans().IsExactPinch(1, 0, roundedFans.ToList());

        // delta review item 2: a rounded fan comes from an exact fan only through a vertex that fan alone has. The exact fans share 7, so a
        // rounded fan with vertices of both (half of A glued to B), or with only 7, comes from none: refused, although each rounded fan
        // shares a vertex with its own exact fan
        [Fact]
        public void EdgePinch_RoundedFanOfTwoExactFans_IsFlagged()
        {
            Assert.True(EdgePinchAccepts(new[] { 1, 2, 7 }, new[] { 5, 6, 7 }));
            Assert.True(EdgePinchAccepts(new[] { 5, 6 }, new[] { 1, 2 }));
            Assert.False(EdgePinchAccepts(new[] { 1 }, new[] { 2, 5, 6, 7 }));
            Assert.False(EdgePinchAccepts(new[] { 1, 2, 5 }, new[] { 6 }));
            Assert.False(EdgePinchAccepts(new[] { 7, 9 }, new[] { 5, 6 }));
        }

        // delta review item 3: two rounded fans from one exact fan (the rounding split A): refused in either order. Each rounded fan has at
        // most one exact fan it can come from, so the assignment needs no augmenting matching (the greedy mutant of the review is gone)
        [Fact]
        public void EdgePinch_TwoRoundedFansFromOneExactFan_AreFlagged()
        {
            Assert.False(EdgePinchAccepts(new[] { 1, 7 }, new[] { 2 }));
            Assert.False(EdgePinchAccepts(new[] { 2 }, new[] { 1, 7 }));
        }

        // exact_orient3d has the sign convention of ExactPredicates.Orient3d
        [Fact]
        public void ExactOrient3d_MatchesExactPredicates()
        {
            var rng = new Random(2205);
            for (int i = 0; i < 200; ++i) {
                var p = new Vector3d[4];
                for (int k = 0; k < 4; ++k) p[k] = new Vector3d(rng.Next(-5, 6), rng.Next(-5, 6), rng.Next(-5, 6));
                ExactPoint3 E(Vector3d v) => ExactPoint3.FromInteger(new BigInteger(v.x), new BigInteger(v.y), new BigInteger(v.z));
                Assert.Equal(ExactPredicates.Orient3d(p[0], p[1], p[2], p[3]), ExactMeshPartition.exact_orient3d(E(p[0]), E(p[1]), E(p[2]), E(p[3])));
            }
        }
}
}
