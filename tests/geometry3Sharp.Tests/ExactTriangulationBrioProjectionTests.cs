using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// #2451 review: the projection, the gate boundary and the constraints of the BRIO insertion order of
    /// ExactMeshArrangement.insertion_order. The flip counts do not see the projection (the rank-based Hilbert order stays cheap
    /// for a wrong one), so these tests check the order against DelaunayKernel2.InsertionOrder over the two coordinates that remain
    /// when the face's normal axis is dropped, on axis-aligned faces of each of the three normal axes (exact axis permutations of
    /// the box_hub input).
    /// </summary>
    public class ExactTriangulationBrioProjectionTests
    {
        // the input of ExactTriangulationBrioOrderTests with its coordinates permuted exactly: perm[i] is the source axis of axis i
        static List<DMesh3> Permuted(int slices, int[] perm)
        {
            var list = new List<DMesh3> {
                ExactTriangulationBrioOrderTests.FanCylinderPub(50, 10, slices),
                ExactTriangulationBrioOrderTests.BoxPub(-20, -20, -2, 20, 20, 12) };
            foreach (DMesh3 m in list)
                foreach (int vid in m.VertexIndices()) {
                    Vector3d p = m.GetVertex(vid);
                    m.SetVertex(vid, new Vector3d(p[perm[0]], p[perm[1]], p[perm[2]]));
                }
            return list;
        }

        static ExactMeshArrangement Run(List<DMesh3> meshes, int brioMin)
        {
            var arr = new ExactMeshArrangement(meshes) { BrioMinPoints = brioMin };
            arr.Compute();
            return arr;
        }

        // the interior points of each triangulated input triangle, in ComparePoints order (as triangulate_touched gets them)
        static IEnumerable<(ExactMeshArrangement.InputTriangle t, int[] pts)> Faces(ExactMeshArrangement arr)
        {
            foreach (var g in arr.Output.GroupBy(o => o.Source)) {
                var t = arr.Triangles[g.Key];
                var set = new HashSet<int>(g.SelectMany(o => new[] { arr.Canonical(o.A), arr.Canonical(o.B), arr.Canonical(o.C) }));
                for (int c = 0; c < 3; ++c) set.Remove(arr.Canonical(t.Corners[c]));
                int[] pts = set.ToArray();
                Array.Sort(pts, arr.ComparePoints);
                yield return (t, pts);
            }
        }

        static string S(Vector3d p) => string.Join(",", new[] { p.x, p.y, p.z }.Select(d => d.ToString("R", System.Globalization.CultureInfo.InvariantCulture)));

        [Fact]
        public void Brio_Order_UsesTheProjectionThatDropsTheNormalAxis()
        {
            // kills: a fixed (x, y) projection and dropping the wrong axis (both survive the flip and locality tests)
            var seen = new HashSet<int>();
            foreach (var perm in new[] { new[] { 0, 1, 2 }, new[] { 1, 2, 0 }, new[] { 2, 0, 1 } }) {
                var arr = Run(Permuted(400, perm), 64);
                foreach (var (t, pts) in Faces(arr)) {
                    if (pts.Length <= 64) continue;
                    // the axis on which the three (axis-aligned) corners agree
                    Vector3d a = arr.Approx(t.Corners[0]), b = arr.Approx(t.Corners[1]), c = arr.Approx(t.Corners[2]);
                    int drop = -1;
                    for (int k = 0; k < 3; ++k)
                        if (a[k] == b[k] && b[k] == c[k]) drop = k;
                    Assert.True(drop >= 0);
                    int i0 = drop == 0 ? 1 : 0, i1 = drop == 2 ? 1 : 2;
                    double[] u = pts.Select(p => arr.Approx(p)[i0]).ToArray();
                    double[] v = pts.Select(p => arr.Approx(p)[i1]).ToArray();
                    int[] expected = DelaunayKernel2.InsertionOrder(u, v).Select(k => pts[k]).ToArray();
                    Assert.Equal(expected, arr.insertion_order(t, pts));
                    seen.Add(drop);
                }
            }
            Assert.Equal(new[] { 0, 1, 2 }, seen.OrderBy(k => k));
        }

        [Fact]
        public void Brio_Counters_AreResetByCompute()
        {
            // one instance computed twice: the test counters of the second run count that run only (class 7, stale state)
            var arr = Run(Permuted(400, new[] { 0, 1, 2 }), 64);
            int faces = arr.BrioFaces;
            long flips = arr.TriangulationFlips;
            Assert.True(faces >= 8 && flips > 0);
            arr.Compute();
            Assert.Equal(faces, arr.BrioFaces);
            Assert.Equal(flips, arr.TriangulationFlips);
        }

        [Fact]
        public void Brio_Gate_IsExclusiveAtBrioMinPoints()
        {
            // a face with exactly BrioMinPoints points keeps the monotone order (the guide: "64 points or fewer are unchanged")
            var arr = Run(Permuted(400, new[] { 0, 1, 2 }), 64);
            var (t, pts) = Faces(arr).Where(f => f.pts.Length > 64).First();
            arr.BrioMinPoints = pts.Length;
            Assert.Same(pts, arr.insertion_order(t, pts));
            arr.BrioMinPoints = pts.Length - 1;
            Assert.NotEqual(pts, arr.insertion_order(t, pts));
        }

        [Fact]
        public void Brio_RecoversEveryConstraintEdge_SameAsMonotone()
        {
            // every constraint edge is an edge of the output, and the constraint edges are the same segments as with the monotone
            // order (compared by coordinates: ids are labels of one run)
            var sets = new List<HashSet<string>>();
            foreach (int brioMin in new[] { -1, 64 }) {
                var arr = Run(Permuted(400, new[] { 1, 2, 0 }), brioMin);
                var edges = new HashSet<long>();
                foreach (var o in arr.Output) {
                    int a = arr.Canonical(o.A), b = arr.Canonical(o.B), c = arr.Canonical(o.C);
                    edges.Add(ExactMeshArrangement.EdgeKey(a, b));
                    edges.Add(ExactMeshArrangement.EdgeKey(b, c));
                    edges.Add(ExactMeshArrangement.EdgeKey(c, a));
                }
                var names = new HashSet<string>();
                foreach (long key in arr.ConstraintEdges) {
                    int p = arr.Canonical((int)(key >> 32)), q = arr.Canonical((int)(uint)key);
                    Assert.Contains(ExactMeshArrangement.EdgeKey(p, q), edges);
                    string sp = S(arr.Approx(p)), sq = S(arr.Approx(q));
                    names.Add(string.CompareOrdinal(sp, sq) < 0 ? sp + "|" + sq : sq + "|" + sp);
                }
                if (brioMin > 0) Assert.True(arr.BrioFaces >= 8);
                sets.Add(names);
            }
            Assert.True(sets[0].SetEquals(sets[1]));
        }

        // one Boolean per similarity (two in the 2^k frames). The BRIO path must be taken in every frame (rotated or
        // not, millimetre, kilometre, UTM), the result clean and closed, and the 2^k frames bit for bit the identity's result.
        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void Brio_Boolean_UnderSimilarity_IsCleanClosedAndExactFramesAgree(string name)
        {
            Similarity sim = Similarity.ByName(name);
            var meshes = Permuted(400, new[] { 0, 1, 2 });
            DMesh3 a = Invariance.Transformed(meshes[0], sim), b = Invariance.Transformed(meshes[1], sim);
            var eb = new ExactMeshBoolean(a, b, ExactMeshBoolean.Operations.Difference);
            Assert.True(eb.Compute(), eb.Error);
            Assert.True(eb.Arrangement.BrioFaces >= 8, "faces reordered: " + eb.Arrangement.BrioFaces);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(eb.Result, checkSelfIntersections: true));
            if (sim.IsExact) {
                var plain = new ExactMeshBoolean(meshes[0], meshes[1], ExactMeshBoolean.Operations.Difference);
                Assert.True(plain.Compute(), plain.Error);
                Assert.Equal("", Invariance.Difference(plain.Result, Invariance.MappedBack(eb.Result, sim)));
            }
        }
    }
}
