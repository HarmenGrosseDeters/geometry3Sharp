// Copyright (c) geometry3Sharp contributors. Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1.0.txt
using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// #2203, decision (b): the fallback to the clean result when the rounding pass after the absorption of a touching cavity is not clean.
    /// It uses the internal test hook ExactMeshPartition.ForceNotCleanAfterTouchingAbsorptionForTest, so it is in a file of its own: the
    /// other tests of ExactMeshPartitionCavityGateTests compile against the library before #2203 (new-tests-on-base).
    /// </summary>
    public class ExactMeshPartitionCavityGateFallbackTests
    {
        // the fallback of decision (b): if the rounding pass after the absorption of a touching cavity is not clean (forced by a test hook),
        // the clean result from before the absorption is returned: the result without absorption, bit for bit
        [Fact]
        public void TouchingCavityAbsorption_WhoseNextPassIsNotClean_FallsBackToTheCleanResult()
        {
            DMesh3[] inputs = ExactMeshPartitionCavityGateTests.GrazingTetScene(1001382);
            ExactMeshPartition without = ExactMeshPartitionCavityGateTests.Run(inputs, absorb: false, strict: true);
            Assert.True(without.RoundingClean);
            var p = new ExactMeshPartition(inputs.Select(m => new DMesh3(m)).ToArray()) {
                Rule = PartitionMaterialRule.HighestIndexWins, SafeRounding = true, AbsorbThinCells = true, StrictRounding = true,
                ForceNotCleanAfterTouchingAbsorptionForTest = true
            };
            Assert.True(p.Compute(), p.Error);
            Assert.Equal(1, p.Counts["partition_touching_absorption_fallbacks"]);
            ExactMeshPartitionCavityGateTests.AssertBitIdentical(without, p, "fallback");
            Assert.Empty(p.AbsorbedCells);
            Assert.Equal(without.ExactMaterialVolumes.Keys.OrderBy(k => k), p.ExactMaterialVolumes.Keys.OrderBy(k => k));
            foreach (var kv in without.ExactMaterialVolumes) {
                Assert.Equal(kv.Value.Lo, p.ExactMaterialVolumes[kv.Key].Lo);
                Assert.Equal(kv.Value.Hi, p.ExactMaterialVolumes[kv.Key].Hi);
            }
            Assert.Equal(without.UnroundedPieceBackMat, p.UnroundedPieceBackMat);
            Assert.Equal(without.UnroundedPieceFrontMat, p.UnroundedPieceFrontMat);
            // without the hook the same scene absorbs the void (GrazingTet_WithAbsorption_FillsTheVoid_AndEveryMaterialIsClean)
        }

        // #3982: a shell that touches itself (two cubes that meet along an edge) is separated there before the nesting test of a cavity in it. If the
        // separated copy is not closed (here a triangle is missing), nothing can be said about the cavity, so it is reported
        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void CavityInAShellThatTouchesItself_IsReportedOnlyIfTheSeparatedCopyIsOpen(bool open)
        {
            var pos = new List<Vector3d>();
            var ids = new Dictionary<Vector3d, int>();
            List<Index3i> Shell(bool inward, params AxisAlignedBox3d[] boxes)
            {
                var tris = new List<Index3i>();
                foreach (AxisAlignedBox3d box in boxes) {
                    DMesh3 m = new TrivialBox3Generator { Box = new Box3d(box) }.Generate().MakeDMesh();
                    int Id(int v)
                    {
                        if (!ids.TryGetValue(m.GetVertex(v), out int id)) { ids[m.GetVertex(v)] = id = pos.Count; pos.Add(m.GetVertex(v)); }
                        return id;
                    }
                    foreach (Index3i t in m.Triangles()) tris.Add(inward ? new Index3i(Id(t.a), Id(t.c), Id(t.b)) : new Index3i(Id(t.a), Id(t.b), Id(t.c)));
                }
                return tris;
            }
            var shells = new List<List<Index3i>> {
                Shell(false, new AxisAlignedBox3d(0, 0, 0, 4, 4, 4), new AxisAlignedBox3d(4, 4, 0, 8, 8, 4)),
                Shell(true, new AxisAlignedBox3d(1, 1, 1, 3, 3, 3))
            };
            if (open) shells[0].RemoveAt(shells[0].Count - 1);
            var cavities = new List<(int Shell, List<int> Enclosers)> { (1, new List<int> { 0 }) };
            ExactMeshPartition.cavities_not_clean_after_extraction(pos.ToArray(), shells, cavities, out List<int> unclean, out List<int> touching);
            Assert.Empty(touching);
            Assert.Equal(open ? new[] { 1 } : new int[0], unclean);
        }

        static DMesh3 FarMesh(double far, double[] corners, int[] triangles)
        {
            var mesh = new DMesh3();
            for (int i = 0; i < corners.Length; i += 3)
                mesh.AppendVertex(new Vector3d(far + corners[i], far + corners[i + 1], far + corners[i + 2]));
            for (int i = 0; i < triangles.Length; i += 3)
                mesh.AppendTriangle(triangles[i], triangles[i + 1], triangles[i + 2]);
            return mesh;
        }

        [Theory]
        [InlineData(false, false)]
        [InlineData(true, false)]
        [InlineData(true, true)]
        public void VoidsWhoseWallsWentPastEachOtherInTheRounding_AreNotCalledClean(bool absorb, bool strict)
        {
            // a block of 6000 far from the origin with two thin voids over one triangle, each the common part of three tetrahedra (less a small part). The
            // rounding turns their walls past each other around common edges: the material lies three times over itself there, and no pair of triangles
            // crosses. The extraction can still join the walls to a closed mesh, so the check of the cavities must not go by that
            double far = Math.Pow(2, 52) + Math.Pow(2, 20);
            int[] tet = { 0, 2, 1, 0, 1, 3, 1, 2, 3, 2, 0, 3 };
            var inputs = new[] {
                new TrivialBox3Generator() { Box = new Box3d(new AxisAlignedBox3d(far - 3000, far - 3000, far - 3000, far + 3000, far + 3000, far + 3000)) }.Generate().MakeDMesh(),
                FarMesh(far, new double[] { -23, -119, 352, -36, 333, 89, 110, 147, -313, -49, 219, 192 }, tet),
                FarMesh(far, new double[] { 245, -285, -466, -115, -101, 676, -173, 361, 522, 56, -117, 73 }, tet),
                FarMesh(far, new double[] { -110, 487, 207, 183, -171, -320, 175, -425, -116, 105, -19, -172 }, tet),
                FarMesh(far, new double[] { -23, -119, 352, -46, 491, 97, 110, 147, -313, -49, 219, 192 }, tet),
                FarMesh(far, new double[] { 245, -285, -466, -97, -81, 628, -173, 361, 522, 56, -117, 73 }, tet),
                FarMesh(far, new double[] { -110, 487, 207, 143, -131, -176, 175, -425, -116, 105, -19, -172 }, tet),
                FarMesh(far, new double[] { 47, 21, 2, 25, 55, 54, 40, 7, 37, 41, 20, 25, 37, 29, 32 }, new[] { 0, 2, 1, 1, 2, 3, 2, 0, 3, 0, 1, 4, 1, 3, 4, 3, 0, 4 })
            };
            var partition = new ExactMeshPartition(inputs) {
                Rule = PartitionMaterialRule.Custom,
                MaterialOf = w => w[0] <= 0 || (w[1] > 0 && w[2] > 0 && w[3] > 0) || (w[4] > 0 && w[5] > 0 && w[6] > 0 && w[7] <= 0) ? 0 : 1,
                SafeRounding = false, AbsorbThinCells = absorb, StrictRounding = strict
            };
            Assert.True(partition.Compute(), partition.Error);
            DMesh3 material = partition.ExtractMaterial(1);
            Assert.True(material.IsClosed());

            // absorption fills both voids; without it the result is marked
            Assert.Equal(absorb, partition.RoundingClean);
            Assert.Equal(absorb ? 2 : 0, partition.AbsorbedCells?.Count ?? 0);
            Assert.Equal(absorb ? 12 : 24, material.TriangleCount);
        }

        // #3982: a shell whose corners are all corners of the other one, too: the middles of its triangles decide, the first one that is not on the surface
        [Fact]
        public void ShellWithAllCornersOnTheOther_IsInsideByAMiddleOffTheSurface()
        {
            // the unit cube, corner i at (i & 1, i >> 1 & 1, i >> 2), and the tetrahedron of the corners 0, 1, 2, 4: its first three triangles lie on the cube
            var pos = Enumerable.Range(0, 8).Select(i => new Vector3d(i & 1, i >> 1 & 1, i >> 2)).ToArray();
            int[] q = { 0, 2, 3, 1, 4, 5, 7, 6, 0, 1, 5, 4, 2, 6, 7, 3, 0, 4, 6, 2, 1, 3, 7, 5 };
            var cube = new List<Index3i>();
            for (int i = 0; i < 24; i += 4) { cube.Add(new Index3i(q[i], q[i + 1], q[i + 2])); cube.Add(new Index3i(q[i], q[i + 2], q[i + 3])); }
            var tetrahedron = new List<Index3i> { new Index3i(0, 2, 1), new Index3i(0, 1, 4), new Index3i(0, 4, 2), new Index3i(1, 2, 4) };
            var box = new AxisAlignedBox3d(0, 0, 0, 1, 1, 1);
            Assert.True(ExactMeshPartition.shell_is_inside_other_exact(pos, tetrahedron, new ExactMeshPartition.ShellWalls(pos, cube), box));
            Assert.False(ExactMeshPartition.shell_is_inside_other_exact(pos, cube, new ExactMeshPartition.ShellWalls(pos, tetrahedron), box));
            Assert.False(ExactMeshPartition.shell_is_inside_other_exact(pos, cube, new ExactMeshPartition.ShellWalls(pos, cube), box));
        }
    }
}
