// Copyright (c) geometry3Sharp contributors. Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1.0.txt
using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// #3982: boxes on a grid of whole numbers, all turned by one rotation, so that some of their faces lie in one plane up to the last digit. The exact partition has
    /// layers there that are thinner than that. The rounding makes them flat, cuts them off at single vertices, or leaves small places where many walls meet, and the
    /// result was marked as not clean. The volumes are known from the grid.
    /// </summary>
    public class ExactMeshPartitionFlatLayerTests
    {
        // the rotation (a quaternion of whole numbers), then min and max of each box
        static readonly Dictionary<string, int[]> Scenes = new Dictionary<string, int[]> {
            // a layer that hangs on its material at an edge too (TryCut)
            ["two boxes, cut"] = new[] { -3, 3, -3, 2,  -4, -3, -5, 0, 3, 1,  -1, -3, -2, 3, 1, 2 },
            ["two boxes, cut and pieces"] = new[] { 3, 3, 1, 2,  -4, 1, -3, 2, 5, 5,  -2, -2, 1, 2, 6, 5 },
            // layers that are cut off (fill_flat_pieces)
            ["two boxes, pieces 1"] = new[] { 0, 3, 1, 1,  -5, -1, -2, 1, 3, 6,  -7, -5, -1, 1, 1, 7 },
            ["two boxes, pieces 2"] = new[] { 2, -2, 1, 2,  -3, -1, -4, 3, 7, 4,  -2, -5, 0, 6, 1, 4 },
            ["two boxes, pieces 3"] = new[] { 1, -2, 3, 1,  -3, -6, -7, 1, 2, 1,  -3, -3, -5, -1, 5, 1 },
            ["two boxes, pieces 4"] = new[] { -3, -2, -3, 3,  -4, 0, -4, 2, 6, 4,  -6, -1, 0, 2, 5, 4 },
            ["two boxes, pieces 5"] = new[] { -3, -1, 0, 4,  -2, -6, -5, 4, 0, -1,  -2, -4, -3, 0, -2, 1 },
            ["three boxes, pieces 1"] = new[] { 0, -1, 1, 3,  0, -4, -4, 2, -2, 4,  -3, 2, -2, 5, 4, 2,  -3, -2, 0, -1, 4, 2 },
            ["three boxes, pieces 2"] = new[] { -2, 2, 3, 2,  0, -1, 0, 6, 5, 6,  -1, 1, -1, 7, 3, 1,  1, 1, -1, 5, 5, 1 },
            ["three boxes, all steps"] = new[] { 3, 1, -2, 3,  1, 0, -3, 3, 4, 3,  1, 0, 0, 5, 6, 6,  1, -1, -5, 3, 7, -1 },
            // small places (SpotCollapse)
            ["three boxes, places 1"] = new[] { 2, 2, 0, 1,  -4, -1, 1, 4, 1, 5,  -4, -4, -4, 2, 2, -2,  -4, -3, -4, 0, -1, 0 },
            ["three boxes, places 2"] = new[] { 1, 2, 0, 1,  -2, -2, -4, 0, 4, 2,  -3, -2, -2, -1, 6, 6,  -4, -5, 0, -2, 3, 2 },
            ["three boxes, places 3"] = new[] { -1, 2, -2, 4,  -4, -6, -5, 2, 2, 1,  -1, -2, -1, 5, 4, 5,  -4, -6, -7, 4, 0, 1 },
            // a cell that the rounding turned over
            ["two boxes, turned cell"] = new[] { 0, -3, 1, 1,  -4, -4, -1, -2, -2, 7,  -4, -4, -1, 0, 2, 7 },
            // a cut that makes more contacts than the defects it removes, then a second round for them
            ["three boxes, two rounds"] = new[] { -3, 0, 2, 2,  0, -2, -3, 2, 4, 3,  0, -3, -2, 6, -1, 6,  0, -5, -4, 4, 3, -2 },
            // the steps that lose no vertex, tried only if those above do not make the result clean
            ["far boxes"] = new[] { 2, 4, 4, 4,  -1, -2, -1, 2, 3, 0,  2, -3, -1, 4, 4, 3,  -3, 1, -2, 2, 2, 0,  0, -1, 2, 3, 1, 3 },
            ["two boxes, the same corners"] = new[] { -3, -1, 1, 4,  0, 1, -6, 6, 3, 0,  0, -1, -6, 2, 5, 0 },
            ["six boxes 1"] = new[] { -3, 1, 0, -3,  -4, 0, 3, 1, 3, 5,  -1, 1, 2, 2, 5, 5,  2, -1, -2, 5, 0, 2,  3, 4, 4, 4, 5, 5,  -3, 3, -5, 2, 4, 1,  4, -5, -2, 5, 5, 1 },
            ["four boxes 1"] = new[] { 0, 1, -4, 1,  -3, 0, -5, -1, 4, -2,  -4, 0, -2, 3, 5, 0,  -4, 4, -5, 2, 5, 3,  1, 1, 3, 4, 5, 4 },
            ["five boxes 1"] = new[] { -4, -2, -3, -3,  -5, -3, -3, 4, 3, 4,  -2, -2, 0, -1, 2, 3,  -5, 1, -1, 3, 4, 0,  -5, -3, -4, 3, 3, 0,  -1, 3, 3, 1, 4, 5 },
            ["six boxes 2"] = new[] { 1, 0, 4, -1,  -1, 1, -1, 4, 2, 1,  -5, -5, -3, 3, 5, -2,  -1, 2, 1, 2, 3, 3,  -4, -2, -5, -3, 1, -4,  2, -4, -3, 3, 3, 3,  1, -1, 3, 2, 5, 5 },
            ["six boxes 3"] = new[] { 2, 0, -1, -1,  -2, -3, 1, 1, 4, 5,  -2, 1, 2, 1, 2, 5,  -5, 2, 0, 4, 3, 5,  3, 1, 0, 4, 4, 3,  -1, 3, -2, 2, 4, 3,  3, 0, 2, 4, 1, 3 },
            ["four boxes 2"] = new[] { -2, -1, -1, -4,  1, 1, -5, 5, 3, 5,  0, 1, 3, 4, 4, 5,  -3, 3, 4, 3, 4, 5,  -2, 4, -4, 1, 5, 0 },
            ["six boxes 4"] = new[] { -3, -1, -2, 1,  -2, -3, -4, 4, 4, -1,  -5, -2, 2, 5, 1, 4,  -1, -3, -3, 1, 4, 3,  -3, 1, 2, 0, 3, 5,  4, -3, -1, 5, 3, 0,  3, -4, -4, 4, 3, 1 },
            ["four boxes 3"] = new[] { 0, -2, 2, -1,  3, 3, 1, 5, 4, 2,  -2, 4, -2, 4, 5, -1,  -1, 2, 3, 5, 5, 4,  -1, 4, -2, 2, 5, 1 },
            ["four boxes 4"] = new[] { 2, -2, -4, 0,  1, -1, 3, 3, 5, 5,  1, 0, 3, 3, 2, 5,  -5, 2, 3, -1, 5, 5,  -4, -3, 3, 2, 4, 5 },
            // a side led through a corner gives a triangle that lies on another one
            ["six boxes 5"] = new[] { -1, 0, 0, -1,  1, -5, -4, 2, 1, 2,  3, 0, 2, 4, 5, 3,  4, 1, 1, 5, 5, 2,  -1, 4, 0, 5, 5, 3,  4, 0, -5, 5, 5, 4,  -1, -2, -5, 5, 4, 5 },
            ["six boxes 6"] = new[] { 2, 4, -1, 1,  -3, 1, -3, 3, 2, 0,  3, -3, -3, 4, 5, 0,  -1, -2, -2, 1, -1, 5,  -1, -3, -2, 4, 3, 3,  3, 0, -2, 5, 5, 0,  -3, 2, -2, 2, 5, 0 }
        };

        public static IEnumerable<object[]> SceneNames() =>
            Scenes.Keys.SelectMany(name => new[] { PartitionMaterialRule.ExactOccupancyMask, PartitionMaterialRule.LowestIndexWins }.Select(rule => new object[] { name, rule }));

        static DMesh3[] Inputs(string name, Similarity sim = null) => Boxes(Scenes[name], sim);

        internal static DMesh3[] Boxes(int[] s, Similarity sim = null)
        {
            var q = new Quaterniond(s[0], s[1], s[2], s[3]);
            q.Normalize();
            var inputs = new List<DMesh3>();
            for (int i = 4; i < s.Length; i += 6) {
                var box = new AxisAlignedBox3d(s[i], s[i + 1], s[i + 2], s[i + 3], s[i + 4], s[i + 5]);
                DMesh3 m = new TrivialBox3Generator { Box = new Box3d(box) }.Generate().MakeDMesh();
                MeshTransforms.Rotate(m, Vector3d.Zero, q);
                if (sim != null)
                    foreach (int v in m.VertexIndices()) m.SetVertex(v, sim.Apply(m.GetVertex(v)));
                inputs.Add(m);
            }
            return inputs.ToArray();
        }

        // how many cells of the grid have each set of boxes (bit i: box i)
        static Dictionary<int, int> CellsOfSets(string name)
        {
            int[] s = Scenes[name];
            var cells = new Dictionary<int, int>();
            for (int x = -8; x < 8; ++x)
                for (int y = -8; y < 8; ++y)
                    for (int z = -8; z < 8; ++z) {
                        int set = 0;
                        for (int i = 4; i < s.Length; i += 6)
                            if (x >= s[i] && y >= s[i + 1] && z >= s[i + 2] && x < s[i + 3] && y < s[i + 4] && z < s[i + 5]) set |= 1 << (i / 6);
                        if (set != 0) cells[set] = cells.TryGetValue(set, out int n) ? n + 1 : 1;
                    }
            return cells;
        }

        static ExactMeshPartition Clean(DMesh3[] inputs, PartitionMaterialRule rule)
        {
            var p = new ExactMeshPartition(inputs) { Rule = rule, StrictRounding = true, TrackFaceProvenance = true };
            Assert.True(p.Compute(), p.Error);
            Assert.True(p.RoundingClean);
            return p;
        }

        // whether two triangles have more in common than corners and edges (a material may touch itself where the exact one does)
        static bool Crosses(DMesh3 m)
        {
            var ids = new Dictionary<Vector3d, int>();
            foreach (int v in m.VertexIndices())
                if (!ids.ContainsKey(m.GetVertex(v))) ids[m.GetVertex(v)] = ids.Count;
            var tris = m.TriangleIndices().Select(t => {
                Index3i c = m.GetTriangle(t);
                var corners = new Triangle3d(m.GetVertex(c.a), m.GetVertex(c.b), m.GetVertex(c.c));
                return (Ids: new Index3i(ids[corners.V0], ids[corners.V1], ids[corners.V2]), Corners: corners);
            }).ToArray();
            for (int i = 0; i < tris.Length; ++i)
                for (int j = 0; j < i; ++j)
                    if (TriangleTriangleFilter.IntersectsBeyondShared(tris[i].Ids, ref tris[i].Corners, tris[j].Ids, ref tris[j].Corners)) return true;
            return false;
        }

        // every material closed, manifold, without a crossing and of the volume of its cells; every wall on the face of a box that it comes from, turned as that face
        // is (or the other way if the provenance says so)
        static void Check(ExactMeshPartition p, DMesh3[] inputs, string name, double length)
        {
            // the rounding may move a vertex by 1e-5 of the diagonal (at most 21 here)
            const double tolerance = 2.1e-4;
            Dictionary<int, int> cells = CellsOfSets(name);
            Dictionary<int, int> expected = cells;
            if (p.Rule == PartitionMaterialRule.LowestIndexWins)
                expected = cells.GroupBy(c => 1 + Enumerable.Range(0, 31).First(i => (c.Key & 1 << i) != 0)).ToDictionary(g => g.Key, g => g.Sum(c => c.Value));
            var found = new HashSet<int>();
            foreach (int id in p.MaterialIds) {
                int key = id;
                if (p.Rule == PartitionMaterialRule.ExactOccupancyMask)
                    key = p.OccupancyMaskOfMaterial[id].Select((inside, i) => inside ? 1 << i : 0).Sum();
                DMesh3 m = p.ExtractMaterial(id);
                Assert.True(m.IsClosed());
                Assert.Equal("", MeshRobustRepair.NotCleanReason(m, checkSelfIntersections: false));
                Assert.False(Crosses(m));
                double volume = MeshMeasurements.VolumeArea(m, m.TriangleIndices(), m.GetVertex).x;
                volume /= length * length * length;
                // (boxes that only touch can overlap in the last digit, which is a material of its own)
                if (expected.TryGetValue(key, out int count)) found.Add(key);
                Assert.True(Math.Abs(volume - count) < 0.01, $"material {key}: {volume}, not {count}");
            }
            Assert.Equal(expected.Count, found.Count);

            foreach (int t in p.Complex.TriangleIndices()) {
                TriangleProvenance from = p.ResultProvenance[t];
                DMesh3 box = inputs[from.MeshIndex];
                Index3i c = p.Complex.GetTriangle(t);
                Vector3d a = p.Complex.GetVertex(c.a), b = p.Complex.GetVertex(c.b), d = p.Complex.GetVertex(c.c);
                Vector3d normal = box.GetTriNormal(from.SourceTriangle), corner = box.GetVertex(box.GetTriangle(from.SourceTriangle).a);
                foreach (Vector3d v in new[] { a, b, d })
                    Assert.True(Math.Abs(normal.Dot(v - corner)) < tolerance * length, $"triangle {t} is {Math.Abs(normal.Dot(v - corner)) / length} from its face");
                // (a triangle with a side of the size of the rounding can point anywhere)
                double height = (b - a).Cross(d - a).Length / Math.Max((b - a).Length, Math.Max((d - b).Length, (a - d).Length));
                if (height > 100 * tolerance * length)
                    Assert.Equal(from.Reversed ? -1 : 1, normal.Dot((b - a).Cross(d - a).Normalized), 2);
            }
        }

        [Theory]
        [MemberData(nameof(SceneNames))]
        public void BoxesWithFacesInOnePlane_AreClean(string name, PartitionMaterialRule rule)
        {
            DMesh3[] inputs = Inputs(name);
            ExactMeshPartition p = Clean(inputs, rule);
            Check(p, inputs, name, 1);
            // no material touches itself along a side where the exact one does not
            if (name == "three boxes, places 2") return;     // the steps that draw places together leave one there, in one frame (#4397)
            var exact = new ExactMeshPartition(inputs) { Rule = rule, SafeRounding = false, AbsorbThinCells = false };
            Assert.True(exact.Compute());
            Dictionary<int, HashSet<(Vector3d, Vector3d)>> there = Contacts(exact);
            foreach (var of in Contacts(p))
                foreach (var (a, b) in of.Value)
                    Assert.Contains(there.TryGetValue(of.Key, out var sides) ? sides : new HashSet<(Vector3d, Vector3d)>(),
                        s => Math.Min(s.Item1.Distance(a) + s.Item2.Distance(b), s.Item1.Distance(b) + s.Item2.Distance(a)) < 1e-3);
        }

        [Theory]
        [InlineData(PartitionMaterialRule.LowestIndexWins)]
        // (the same bodies with the numbers the other way round: here the absorbed piece has a turned triangle)
        [InlineData(PartitionMaterialRule.HighestIndexWins)]
        public void AThinCellThatTheStepsWouldLose_IsAbsorbed(PartitionMaterialRule rule)
        {
            // far from the origin, where the layers are thicker. The last step refuses to lose a cell of a few ulp: the certified absorption takes it
            const string name = "far boxes";
            DMesh3[] inputs = Inputs(name);
            foreach (DMesh3 m in inputs) MeshTransforms.Translate(m, new Vector3d(1e5, -1e5, 1e5 / 3));
            if (rule == PartitionMaterialRule.HighestIndexWins) Array.Reverse(inputs);
            ExactMeshPartition p = Clean(inputs, rule);
            // (the absorption takes one before the last step)
            Assert.Equal(2, p.AbsorbedCells.Count);
            if (rule == PartitionMaterialRule.LowestIndexWins) Check(p, inputs, name, 1);
            // (the exact volumes are those after the absorption)
            Assert.Equal(p.MaterialIds.OrderBy(m => m), p.ExactMaterialVolumes.Keys.OrderBy(m => m));
            foreach (int m in p.MaterialIds) {
                DMesh3 cell = p.ExtractMaterial(m);
                Assert.Equal((p.ExactMaterialVolumes[m].Lo + p.ExactMaterialVolumes[m].Hi) / 2, MeshMeasurements.VolumeArea(cell, cell.TriangleIndices(), cell.GetVertex).x, 1);
            }

            // if the round after it is not clean, the result is the one without the last step, in all it says
            ExactMeshPartition Marked(DMesh3[] of, bool without)
            {
                var q = new ExactMeshPartition(of) {
                    Rule = rule, TrackFaceProvenance = true, WithoutTinySpotsForTest = without, ForceNotCleanAfterLostAbsorptionForTest = !without
                };
                Assert.True(q.Compute(), q.Error);
                Assert.False(q.RoundingClean);
                return q;
            }
            ExactMeshPartition before = Marked(inputs, true), after = Marked(inputs, false);
            AssertSame(before, after);
            Assert.Single(after.AbsorbedCells);
            Assert.NotEqual(p.UnroundedPieceBackMat, after.UnroundedPieceBackMat);
            Assert.Contains(p.MaterialIds, m => p.ExactMaterialVolumes[m].Lo != before.ExactMaterialVolumes[m].Lo);
            if (rule == PartitionMaterialRule.HighestIndexWins) Assert.NotEqual(p.UnroundedPieceFlipped, after.UnroundedPieceFlipped);

            // and beside other bodies with two shells turned over
            DMesh3[] turned = Boxes(new[] { -4, -3, 2, -1,  2, 0, -1, 3, 4, 2,  -2, 4, -3, 2, 6, 2,  -1, 1, 3, 3, 2, 5,  4, 0, 3, 6, 3, 4,  1, 1, 2, 5, 5, 5,  0, -2, -2, 3, 4, 6,  -1, 3, -4, 0, 6, -1 });
            foreach (DMesh3 m in turned) MeshTransforms.Translate(m, new Vector3d(1e5, -1e5, 1e5 / 3));
            foreach (DMesh3 m in inputs) MeshTransforms.Translate(m, new Vector3d(32, 0, 0));
            if (rule == PartitionMaterialRule.HighestIndexWins) Array.Reverse(turned);
            inputs = inputs.Concat(turned).ToArray();
            before = Marked(inputs, true);
            Assert.True(before.Counts["partition_inverted_shells"] > 0);
            AssertSame(before, Marked(inputs, false));
        }

        static void AssertSame(ExactMeshPartition before, ExactMeshPartition after)
        {
            Assert.Equal(Triangles(before), Triangles(after));
            Assert.Equal(before.AbsorbedCells, after.AbsorbedCells);
            Assert.Equal(before.UnroundedPieceBackMat, after.UnroundedPieceBackMat);
            Assert.Equal(before.UnroundedPieceFrontMat, after.UnroundedPieceFrontMat);
            Assert.Equal(before.UnroundedPieceFlipped, after.UnroundedPieceFlipped);
            Assert.Equal(before.MaxRoundingBound, after.MaxRoundingBound);
            Assert.Equal(before.Error, after.Error);
            Assert.Equal(before.SharedThreeWitnesses.Count, after.SharedThreeWitnesses.Count);
            foreach (int m in before.MaterialIds)
                Assert.Equal((before.ExactMaterialVolumes[m].Lo, before.ExactMaterialVolumes[m].Hi), (after.ExactMaterialVolumes[m].Lo, after.ExactMaterialVolumes[m].Hi));
            foreach (string count in new[] { "partition_inverted_shells", "partition_rounding_pinches", "partition_shared3_witnesses", "partition_absorbed_cells" })
                Assert.Equal(before.Counts.TryGetValue(count, out long one) ? one : 0, after.Counts.TryGetValue(count, out long other) ? other : 0);
        }

        static (Vector3d, Vector3d, Vector3d, Index2i, int, int, bool)[] Triangles(ExactMeshPartition p) =>
            p.Complex.TriangleIndices().Select(t => {
                Index3i c = p.Complex.GetTriangle(t);
                TriangleProvenance from = p.ResultProvenance[t];
                return (p.Complex.GetVertex(c.a), p.Complex.GetVertex(c.b), p.Complex.GetVertex(c.c), p.InterfaceMaterials[t], from.MeshIndex, from.SourceTriangle, from.Reversed);
            }).ToArray();

        // the sides that a material has more than twice
        static Dictionary<int, HashSet<(Vector3d, Vector3d)>> Contacts(ExactMeshPartition p)
        {
            var number = new Dictionary<(int, int, int), int>();
            foreach (int t in p.Complex.TriangleIndices()) {
                Index3i c = p.Complex.GetTriangle(t);
                foreach (int m in new[] { p.InterfaceMaterials[t].a, p.InterfaceMaterials[t].b })
                    for (int k = 0; k < 3; ++k) {
                        var side = (m, Math.Min(c[k], c[(k + 1) % 3]), Math.Max(c[k], c[(k + 1) % 3]));
                        number[side] = number.TryGetValue(side, out int n) ? n + 1 : 1;
                    }
            }
            return number.Where(s => s.Value > 2 && s.Key.Item1 > 0).GroupBy(s => s.Key.Item1)
                .ToDictionary(g => g.Key, g => new HashSet<(Vector3d, Vector3d)>(g.Select(s => (p.Complex.GetVertex(s.Key.Item2), p.Complex.GetVertex(s.Key.Item3)))));
        }

        // Two tetrahedra: material 2 closes a hole thinner than the rounding, through which material 1 and the outside meet. The rounding draws the hole into one place, and
        // a side led through it is one that material 2 has four times: a contact that the exact partition does not have, though no vertex shows it
        [Fact]
        public void AContactAlongASideThatTheRoundingMade_IsNotCalledClean()
        {
            DMesh3 Tetrahedron(params double[] at)
            {
                var m = new DMesh3();
                for (int i = 0; i < 12; i += 3) m.AppendVertex(new Vector3d(at[i], at[i + 1], at[i + 2]));
                foreach (var (a, b, c) in new[] { (0, 1, 2), (1, 0, 3), (2, 1, 3), (0, 2, 3) }) m.AppendTriangle(a, b, c);
                if (MeshMeasurements.VolumeArea(m, m.TriangleIndices(), m.GetVertex).x < 0) m.ReverseOrientation();
                return m;
            }
            DMesh3[] inputs = {
                Tetrahedron(0.05882352941176461, 0.05882352941176461, -1.4117647058823528, 1.2941176470588234, 0.2941176470588234, -2.0588235294117645,
                    -0.9411764705882352, -1.941176470588235, 0.588235294117647, 0.9999999999999998, 1.9999999999999996, -1.9999999999999996),
                Tetrahedron(2.235294117647059, -0.7647058823529411, -0.6470588235294117, 1.529411764705882, 1.529411764705882, -2.705882352941176,
                    0.47058823529411753, 2.4705882352941173, -1.2941176470588234, -2.4705882352941173, -0.47058823529411753, 1.2941176470588234)
            };
            ExactMeshPartition p = Clean(inputs, PartitionMaterialRule.LowestIndexWins);
            Assert.True(p.Counts["partition_spot_steps"] > 0);
            Assert.Empty(Contacts(p));
            foreach (int m in p.MaterialIds) Assert.Equal("", MeshRobustRepair.NotCleanReason(p.ExtractMaterial(m)));
        }

        // scenes of other tests that the escalation leaves marked
        [Theory]
        [InlineData("curved sandwich 7")]
        [InlineData("curved sandwich 10")]
        [InlineData("ulp 5000")]
        [InlineData("ulp 5004")]
        [InlineData("crossing only")]
        public void ScenesThatTheEscalationLeavesMarked_AreClean(string name)
        {
            var rule = PartitionMaterialRule.ExactOccupancyMask;
            DMesh3[] inputs;
            bool absorb = true;
            double displacement = 1e-5;
            if (name.StartsWith("ulp")) {
                int seed = int.Parse(name.Substring(4));
                inputs = ExactMeshPartitionRoundingPinchTests.UlpScene(seed, out PartitionMaterialRule own);
                if (seed == 5000) absorb = false; else rule = own;
            } else if (name == "crossing only") {
                inputs = ExactMeshPartitionTests.BuildIssue2077CrossingOnlyScene();
                absorb = false;
                displacement = 0;
            } else {
                inputs = ExactMeshPartitionCoupledRoundingTests.MakeCurvedSandwichRepro(int.Parse(name.Substring(16)));
                rule = PartitionMaterialRule.HighestIndexWins;
            }
            ExactMeshPartition Run(bool without) {
                var p = new ExactMeshPartition(inputs) { Rule = rule, AbsorbThinCells = absorb, RoundingMaxDisplacement = displacement, WithoutTinySpotsForTest = without };
                Assert.True(p.Compute(), p.Error);
                return p;
            }
            Assert.False(Run(true).RoundingClean);
            ExactMeshPartition clean = Run(false);
            Assert.True(clean.RoundingClean);
            // no material is lost, and each has its volume
            Assert.Equal(clean.ExactMaterialVolumes.Keys.OrderBy(m => m), clean.MaterialIds.OrderBy(m => m));
            double size = clean.Complex.CachedBounds.DiagonalLength;
            foreach (int m in clean.MaterialIds) {
                DMesh3 mesh = clean.ExtractMaterial(m);
                Assert.True(mesh.IsClosed());
                Assert.Equal("", MeshRobustRepair.NotCleanReason(mesh, checkSelfIntersections: false));
                // (material 2 of "ulp 5004" touches itself at a corner in the exact partition too)
                Assert.False(Crosses(mesh));
                Vector2d volumeArea = MeshMeasurements.VolumeArea(mesh, mesh.TriangleIndices(), mesh.GetVertex);
                double exact = 0.5 * (clean.ExactMaterialVolumes[m].Lo + clean.ExactMaterialVolumes[m].Hi);
                Assert.True(volumeArea.x > 0);
                Assert.True(Math.Abs(volumeArea.x - exact) <= 1e-5 * size * volumeArea.y, $"material {m}: {volumeArea.x}, not {exact}");
            }
        }

        public static IEnumerable<object[]> SimilarityNames() => Similarity.Names();

        [Theory]
        [MemberData(nameof(SimilarityNames))]
        public void CleanInEveryFrame(string frame)
        {
            Similarity sim = Similarity.ByName(frame);
            foreach (string name in new[] { "two boxes, cut and pieces", "three boxes, all steps", "far boxes" }) {
                DMesh3[] inputs = Inputs(name, sim);
                ExactMeshPartition p = Clean(inputs, PartitionMaterialRule.ExactOccupancyMask);
                Check(p, inputs, name, sim.Scale);
                if (sim.IsExact)
                    ExactMeshPartitionCavityGateTests.AssertBitIdentical(Clean(Inputs(name), PartitionMaterialRule.ExactOccupancyMask), p, name, sim.Scale);
            }
        }

        // in a frame with other rounded corners a scene has other layers and is a new one: the steps may leave it marked, but a clean result must be right
        [Theory]
        [MemberData(nameof(SimilarityNames))]
        public void MoreSteps_InEveryFrame(string frame)
        {
            Similarity sim = Similarity.ByName(frame);
            foreach (string name in new[] { "two boxes, the same corners", "four boxes 3", "five boxes 1" }) {
                DMesh3[] inputs = Inputs(name, sim);
                var p = new ExactMeshPartition(inputs) { Rule = PartitionMaterialRule.ExactOccupancyMask, TrackFaceProvenance = true };
                Assert.True(p.Compute(), p.Error);
                Assert.True(p.RoundingClean || !sim.IsExact);
                if (p.RoundingClean) Check(p, inputs, name, sim.Scale);
                if (sim.IsExact)
                    ExactMeshPartitionCavityGateTests.AssertBitIdentical(Clean(Inputs(name), PartitionMaterialRule.ExactOccupancyMask), p, name, sim.Scale);
            }
        }

        [Fact]
        public void TheLastStepGoesWithTheEscalation_NotWithTheAbsorption()
        {
            const string name = "two boxes, cut and pieces";
            foreach (bool absorb in new[] { false, true })
                foreach (bool escalate in new[] { false, true }) {
                    DMesh3[] inputs = Inputs(name);
                    var p = new ExactMeshPartition(inputs) {
                        Rule = PartitionMaterialRule.ExactOccupancyMask, TrackFaceProvenance = true, AbsorbThinCells = absorb, EnableCoupledEscalation = escalate
                    };
                    Assert.True(p.Compute(), p.Error);
                    Assert.Equal(escalate, p.RoundingClean);
                    Assert.Equal(escalate, p.PhaseMilliseconds.ContainsKey("tiny_spots"));
                    if (escalate) Check(p, inputs, name, 1);
                }
        }

        // a box between two corners, sheared a little (turn: a rotation by a tiny angle), then turned by the quaternion and moved
        static DMesh3 Turned(double[] corners, Vector3d turn, Quaterniond q, Vector3d at)
        {
            DMesh3 m = Boxes(new[] { 0, 0, 0, 1, 0, 0, 0, 1, 1, 1, 0, 0, 0, 1, 1, 1 })[0];
            q.Normalize();
            foreach (int v in m.VertexIndices()) {
                Vector3d p = m.GetVertex(v);
                p = new Vector3d(corners[p.x > 0.5 ? 3 : 0], corners[p.y > 0.5 ? 4 : 1], corners[p.z > 0.5 ? 5 : 2]);
                m.SetVertex(v, q * (p + turn.Cross(p)) + at);
            }
            return m;
        }

        static double WallArea(ExactMeshPartition p) => p.Complex.TriangleIndices().Sum(t => p.Complex.GetTriArea(t));

        [Fact]
        public void AtAContact_TheCutIsTriedFirst()
        {
            // three boxes at one corner, turned a little against each other. Drawn together first, the place stays marked
            double e = 4.292935566972874E-08;
            var q = new Quaterniond(-4, -1, -4, 2);
            q.Normalize();
            DMesh3 Box(int x0, int y0, int z0, int x1, int y1, int z1, Vector3d turn)
            {
                var m = new DMesh3();
                foreach (int z in new[] { z0, z1 })
                    foreach (var (x, y) in new[] { (x0, y0), (x1, y0), (x1, y1), (x0, y1) }) {
                        var v = new Vector3d(x, y, z);
                        m.AppendVertex(q * (v + turn.Cross(v)));
                    }
                foreach (string f in new[] { "0321", "4567", "0154", "1265", "2376", "3047" }) {
                    m.AppendTriangle(f[0] - '0', f[1] - '0', f[2] - '0');
                    m.AppendTriangle(f[0] - '0', f[2] - '0', f[3] - '0');
                }
                return m;
            }
            var p = new ExactMeshPartition(new[] {
                Box(0, 0, 0, 1, 1, 1, new Vector3d(e, e, 0)), Box(0, -1, -1, 1, 1, 0, new Vector3d(e, -e, e)), Box(-1, -1, -1, 1, 1, 1, new Vector3d(e, e, 0)) });
            Assert.True(p.Compute());
            Assert.True(p.RoundingClean);
            Assert.True(p.Counts["partition_spot_steps"] > 0);
            foreach (int m in p.MaterialIds)
                if (m != 0) Assert.Equal("", MeshRobustRepair.NotCleanReason(p.ExtractMaterial(m)) ?? "");
        }

        // thin cells that an earlier version of the last step lost, with a clean result
        [Fact]
        public void AThinMaterial_IsNotLost()
        {
            // three cubes with sides that differ in the last digits: material 2 is a layer of about 99 ulp
            var at = new Vector3d(-1034.028559007695, 1286.5449913249095, -4275.6702910529775);
            DMesh3[] cubes = new[] {
                new[] { -4, -3.999999999998181, -3.999999999987267, 3.9999999999035936, 3.999999999134161, 4 },
                new[] { -3.999999999994543, -3.999999999854481, -3.999999999998181, 4.000000000163709, 4.000000000010914, 3.9999999999290594 },
                new[] { -4, -3.999999999983629, -4.000000000007276, 3.999999999998181, 3.999999999996362, 3.999999999989086 }
            }.Select(k => Turned(k, Vector3d.Zero, new Quaterniond(4, -1, -4, 4), at)).ToArray();
            var p = new ExactMeshPartition(cubes) { Rule = PartitionMaterialRule.HighestIndexWins };
            Assert.True(p.Compute());
            Assert.Equal(new[] { 1, 2, 3 }, p.ExactMaterialVolumes.Keys.OrderBy(m => m));
            Assert.Empty(p.AbsorbedCells);
            Assert.True(!p.RoundingClean || p.MaterialIds.Contains(2));

            // a box in the corner of another one, turned by 1e-7: most of material 2 is a thin layer
            p = new ExactMeshPartition(new[] {
                Turned(new double[] { -2, 1, -2, 2, 2, 2 }, Vector3d.Zero, new Quaterniond(1, -1, 1, 2), Vector3d.Zero),
                Turned(new double[] { -2, 1, 1, -1, 2, 2 }, new Vector3d(0, -1e-7, 0), new Quaterniond(1, -1, 1, 2), Vector3d.Zero) });
            Assert.True(p.Compute());
            DMesh3 two = p.ExtractMaterial(2);
            Assert.True(!p.RoundingClean || MeshMeasurements.VolumeArea(two, two.TriangleIndices(), two.GetVertex).y > 2);
        }

        [Theory]
        [InlineData(1e-7)]
        [InlineData(1e-12)]
        public void AThinHollow_IsNotLost(double angle)
        {
            // two boxes on each other, one turned by a small angle, and the material where exactly one is: a hollow between them, which parts their walls
            var p = new ExactMeshPartition(new[] {
                Turned(new double[] { -2, -1, 1, -1, 1, 2 }, Vector3d.Zero, new Quaterniond(0, -2, 1, 3), Vector3d.Zero),
                Turned(new double[] { -2, -1, -2, -1, 1, 1 }, new Vector3d(-angle, 0, 0), new Quaterniond(0, -2, 1, 3), Vector3d.Zero) }) {
                Rule = PartitionMaterialRule.Custom, MaterialOf = w => w.Count(x => x > 0) == 1 ? 1 : 0
            };
            Assert.True(p.Compute());
            // (the two boxes have 10 and 22, one box of both 30)
            Assert.True(!p.RoundingClean || WallArea(p) > 31);
        }

        [Fact]
        public void TheSameAfterASecondCompute()
        {
            const string name = "three boxes, all steps";
            ExactMeshPartition once = Clean(Inputs(name), PartitionMaterialRule.ExactOccupancyMask);
            ExactMeshPartition twice = Clean(Inputs(name), PartitionMaterialRule.ExactOccupancyMask);
            Assert.True(twice.Compute() && twice.RoundingClean);
            ExactMeshPartitionCavityGateTests.AssertBitIdentical(once, twice, name);
            Assert.Equal(once.ResultProvenance, twice.ResultProvenance);
        }
    }
}
