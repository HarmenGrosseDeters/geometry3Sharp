using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary> thin gaps and pins that the cleanups of MeshRobustRepair's repair stage narrow, without that the volume of the whole shows it: they are kept as the file has them </summary>
    public class MeshRobustRepairThinPartsTests
    {
        static DMesh3 Box(Vector3d min, Vector3d max, int n)
        {
            DMesh3 m = new GridBox3Generator() { Box = new Box3d(0.5 * (min + max), 0.5 * (max - min)), EdgeVertices = n, NoSharedVertices = false }.Generate().MakeDMesh();
            var res = new DMesh3(m, false, false, false, false);
            if (Invariance.Volume(res) < 0)
                res.ReverseOrientation();
            return res;
        }

        // needles: edges split at random places
        static void Split(DMesh3 m, int count, Random r)
        {
            for (int k = 0; k < count; ++k) {
                int e = r.Next(m.MaxEdgeID);
                if (m.IsEdge(e))
                    m.SplitEdge(e, out DMesh3.EdgeSplitInfo info, 0.2 + 0.6 * r.NextDouble());
            }
        }

        static readonly Vector3d Low = new Vector3d(0.2, 0.2, 0.2), High = new Vector3d(0.7, 0.6, 0.2 + Gap);
        const double Gap = 1e-5;

        // a block with a thin gap inside, a bar that crosses its side (so that the exact resolve has work), and a triangle almost without area in the block
        internal static DMesh3 BlockWithAGap(int seed)
        {
            var r = new Random(seed);
            DMesh3 block = Box(Vector3d.Zero, new Vector3d(0.9, 0.8, 0.5), 3), gap = Box(Low, High, 2 + r.Next(6)), bar = Box(new Vector3d(-0.2, 0.1, 0.02), new Vector3d(0.15, 0.18, 0.1), 2);
            gap.ReverseOrientation();
            Split(gap, 1 + r.Next(5), r);
            Assert.Equal(MeshResult.Ok, gap.PokeTriangle(r.Next(gap.MaxTriangleID), out DMesh3.PokeTriangleInfo poke));
            Assert.Equal(MeshResult.Ok, gap.PokeTriangle(poke.new_t1, new Vector3d(1e-10, 1 - 2e-10, 1e-10), out poke));
            var m = new DMesh3(block);
            MeshEditor.Append(m, gap);
            MeshEditor.Append(m, bar);
            Assert.True(m.IsClosed());
            return m;
        }

        // the share of the points in the middle of the gap that are solid
        static double Filled(DMesh3 m)
        {
            var tree = new DMeshAABBTree3(m, true);
            int n = 0, solid = 0;
            for (int i = 0; i < 20; ++i)
                for (int j = 0; j < 20; ++j) {
                    var p = new Vector3d(Low.x + (High.x - Low.x) * (i + 0.5) / 20, Low.y + (High.y - Low.y) * (j + 0.5) / 20, 0.5 * (Low.z + High.z));
                    ++n;
                    solid += tree.WindingNumber(p) > 0.5 ? 1 : 0;
                }
            return (double)solid / n;
        }

        public static IEnumerable<object[]> Seeds() => Enumerable.Range(1, 12).Select(i => new object[] { i });

        [Theory]
        [MemberData(nameof(Seeds))]
        public void AThinGap_StaysOpen(int seed)
        {
            DMesh3 m = BlockWithAGap(seed);
            Assert.Equal(0, Filled(m));
            var repair = new MeshRobustRepair(m);
            Assert.True(repair.Apply(), repair.ResultReason);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(repair.Mesh));
            Assert.Equal(0, Filled(repair.Mesh));
        }

        // the block, a pin 1e-5 thick that stands apart, and the bar
        static DMesh3 BlockAndAPin(int seed)
        {
            var r = new Random(seed);
            DMesh3 m = Box(Vector3d.Zero, new Vector3d(0.9, 0.8, 0.5), 3), pin = Box(new Vector3d(1, 0.3, 0.2), new Vector3d(1.4, 0.3 + 1e-5, 0.2 + 2e-5), 2 + r.Next(6));
            Split(pin, 1 + r.Next(5), r);
            Assert.Equal(MeshResult.Ok, m.PokeTriangle(r.Next(m.MaxTriangleID), out DMesh3.PokeTriangleInfo poke));
            Assert.Equal(MeshResult.Ok, m.PokeTriangle(poke.new_t1, new Vector3d(1e-10, 1 - 2e-10, 1e-10), out poke));
            MeshEditor.Append(m, pin);
            MeshEditor.Append(m, Box(new Vector3d(-0.2, 0.1, 0.02), new Vector3d(0.15, 0.18, 0.1), 2));
            return m;
        }

        [Theory]
        [InlineData(1)]
        [InlineData(2)]
        [InlineData(3)]
        [InlineData(4)]
        [InlineData(5)]
        public void AThinPin_KeepsItsThickness(int seed)
        {
            DMesh3 m = BlockAndAPin(seed);
            var repair = new MeshRobustRepair(m);
            Assert.True(repair.Apply(), repair.ResultReason);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(repair.Mesh));
            var tree = new DMeshAABBTree3(repair.Mesh, true);
            for (int i = 0; i < 100; ++i)
                foreach (double w in new[] { 0.1, 0.9 })
                    Assert.True(tree.WindingNumber(new Vector3d(1 + 0.4 * (i + 0.5) / 100, 0.3 + 1e-5 * w, 0.2 + 2e-5 * w)) > 0.5, i + " " + w);
        }

        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void InEveryFrame(string frame)
        {
            Similarity s = Similarity.ByName(frame);
            DMesh3 plain = null;
            foreach (int seed in new[] { 3, 5 }) {
                DMesh3 m = BlockWithAGap(seed);
                var repair = new MeshRobustRepair(Invariance.Transformed(m, s));
                Assert.True(repair.Apply(), repair.ResultReason);
                DMesh3 back = Invariance.MappedBack(repair.Mesh, s);
                Assert.Equal(0, Filled(back));
                if (s.IsExact) {
                    var unscaled = new MeshRobustRepair(m);
                    Assert.True(unscaled.Apply());
                    plain = unscaled.Mesh;
                    Assert.Equal("", Invariance.Difference(plain, back));
                }
            }
        }

        [Fact]
        public void TwiceOnOneInstance_AndAgain()
        {
            DMesh3 m = BlockWithAGap(3), other = BlockWithAGap(5);
            var repair = new MeshRobustRepair(new DMesh3(other));
            Assert.True(repair.Apply());
            repair.Mesh = new DMesh3(m);
            Assert.True(repair.Apply());
            var fresh = new MeshRobustRepair(new DMesh3(m));
            Assert.True(fresh.Apply());
            Assert.Equal("", Invariance.Difference(fresh.Mesh, repair.Mesh));
            Assert.True(repair.UsedInput);
        }

        // the rule: only closed parts, only thin ones, and only from 1 % of their volume on
        [Theory]
        [InlineData(1e-3, 0.985, false, true)]
        [InlineData(1e-3, 1.015, false, true)]
        [InlineData(1e-3, 0.995, false, false)]
        [InlineData(1e-3, 0, false, true)]
        [InlineData(0.1, 0.9, false, false)]
        [InlineData(1e-3, 0.5, true, false)]
        public void WhatCounts(double thickness, double left, bool open, bool counts)
        {
            foreach (bool inward in new[] { false, true }) {
                DMesh3 Scene(double t)
                {
                    DMesh3 m = Box(new Vector3d(-3, -3, -3), new Vector3d(3, 3, 3), 3), part = t == 0 ? new DMesh3() : Box(new Vector3d(1000, 0, 0), new Vector3d(1001, 1, t), 3);
                    if (inward)
                        part.ReverseOrientation();
                    if (open)
                        part.RemoveTriangle(0);
                    MeshEditor.Append(m, part);
                    return m;
                }
                Assert.Equal(counts, MeshRobustRepair.thin_part_changed(Scene(thickness), Scene(left * thickness)));
                Assert.False(MeshRobustRepair.thin_part_changed(Scene(thickness), Scene(thickness)));
            }
        }

        // a pin in a pin: what is in the box of the outer one is the same on both sides
        [Fact]
        public void APinInAPin_IsNoChange()
        {
            DMesh3 m = Box(Vector3d.Zero, new Vector3d(1, 1e-3, 1e-3), 3);
            MeshEditor.Append(m, Box(new Vector3d(0.2, 2e-4, 2e-4), new Vector3d(0.6, 5e-4, 5e-4), 2));
            Assert.False(MeshRobustRepair.thin_part_changed(m, new DMesh3(m)));
            DMesh3 outer = Box(Vector3d.Zero, new Vector3d(1, 1e-3, 1e-3), 3);
            Assert.True(MeshRobustRepair.thin_part_changed(m, outer));
        }

        // a large body that only starts in the range of a thin part, and changes, is not in the part's box
        [Fact]
        public void ALargeBodyThatStartsBesideAThinPart_DoesNotCount()
        {
            DMesh3 Scene(double large)
            {
                DMesh3 m = Box(Vector3d.Zero, new Vector3d(1, 1, 1e-3), 3);
                MeshEditor.Append(m, Box(new Vector3d(0.5, 0.5, 5e-4), new Vector3d(9, 9, large), 2));
                return m;
            }
            Assert.False(MeshRobustRepair.thin_part_changed(Scene(9), Scene(8.9)));
        }

        // beside an open sheet, and with a triangle missing in the block: such a file has no exact result, so only the thin parts go back
        static DMesh3 Opened(DMesh3 m, bool sheet)
        {
            var res = new DMesh3(m);
            if (sheet) {
                int a = res.AppendVertex(new Vector3d(1.1, 1, 0.6)), b = res.AppendVertex(new Vector3d(1.3, 1, 0.6)), c = res.AppendVertex(new Vector3d(1.3, 1.2, 0.62)), d = res.AppendVertex(new Vector3d(1.1, 1.2, 0.6));
                res.AppendTriangle(a, b, c);
                res.AppendTriangle(a, c, d);
            } else
                // (the last triangle of the bar)
                Assert.Equal(MeshResult.Ok, res.RemoveTriangle(res.TriangleIndices().Last()));
            Assert.False(res.IsClosed());
            return res;
        }

        public static IEnumerable<object[]> OpenSeeds() => Enumerable.Range(1, 12).SelectMany(i => new[] { new object[] { i, false }, new object[] { i, true } });

        [Theory]
        [MemberData(nameof(OpenSeeds))]
        public void BesideAnOpenPart_AThinGapStaysOpen(int seed, bool sheet)
        {
            DMesh3 m = Opened(BlockWithAGap(seed), sheet);
            var repair = new MeshRobustRepair(m);
            Assert.True(repair.Apply(), repair.ResultReason);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(repair.Mesh));
            Assert.Equal(0, Filled(repair.Mesh));
            // (the rest of the scene is there as well: the block and the bar)
            Assert.InRange(Invariance.Volume(repair.Mesh), 0.36, 0.362);
            // (the result is still that of the repaired mesh. Without its sheet a file is closed, and is resolved itself)
            if (sheet == false)
                Assert.False(repair.UsedInput);
        }

        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void BesideAnOpenPart_InEveryFrame(string frame)
        {
            Similarity s = Similarity.ByName(frame);
            DMesh3 m = Opened(BlockWithAGap(3), false);
            var repair = new MeshRobustRepair(Invariance.Transformed(m, s));
            Assert.True(repair.Apply(), repair.ResultReason);
            DMesh3 back = Invariance.MappedBack(repair.Mesh, s);
            Assert.Equal(0, Filled(back));
            if (s.IsExact) {
                var unscaled = new MeshRobustRepair(m);
                Assert.True(unscaled.Apply());
                Assert.Equal("", Invariance.Difference(unscaled.Mesh, back));
            }
        }

        // a fin of 2e-6 on the block and a loose sheet far away: repaired one by one. The fin as given has triangles too small for the whole scene, and with them all of the file was refused
        [Fact]
        public void AFinTooThinForTheScene_RefusesNothing()
        {
            var r = new Random(3);
            DMesh3 m = Box(Vector3d.Zero, new Vector3d(0.9, 0.8, 0.5), 3), fin = Box(new Vector3d(0.4, 0.3, 0.45), new Vector3d(0.4 + 2e-6, 0.3 + 4e-6, 0.9), 2);
            Split(fin, 1 + r.Next(3), r);
            Assert.Equal(MeshResult.Ok, m.PokeTriangle(r.Next(m.MaxTriangleID), out DMesh3.PokeTriangleInfo poke));
            Assert.Equal(MeshResult.Ok, m.PokeTriangle(poke.new_t1, new Vector3d(1e-10, 1 - 2e-10, 1e-10), out poke));
            MeshEditor.Append(m, fin);
            MeshEditor.Append(m, Box(new Vector3d(-0.2, 0.1, 0.02), new Vector3d(0.15, 0.18, 0.1), 2));
            int a = m.AppendVertex(new Vector3d(2, 1, 0.6)), b = m.AppendVertex(new Vector3d(2.3, 1, 0.6)), c = m.AppendVertex(new Vector3d(2.3, 1.3, 0.62)), d = m.AppendVertex(new Vector3d(2, 1.3, 0.6));
            m.AppendTriangle(a, b, c);
            m.AppendTriangle(a, c, d);
            var repair = new MeshRobustRepair(m);
            Assert.True(repair.Apply(), repair.ResultReason);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(repair.Mesh));
            Assert.Equal(2, repair.ClusterCount);
        }

        // the parts of a box go back together, and not at all where one of them is open: what the repair stage made of that one would go too
        [Fact]
        public void PartsGoBackByBoxes()
        {
            DMesh3 block = Box(new Vector3d(5, 0, 0), new Vector3d(6, 1, 1), 2), plate = Box(Vector3d.Zero, new Vector3d(1, 1, 1e-3), 3), thinner = Box(Vector3d.Zero, new Vector3d(1, 1, 5e-4), 2);
            DMesh3 inside = Box(new Vector3d(0.2, 0.2, 2e-4), new Vector3d(0.6, 0.6, 4e-4), 2), opened = new DMesh3(inside);
            opened.RemoveTriangle(0);
            DMesh3 Of(params DMesh3[] parts)
            {
                var m = new DMesh3();
                foreach (DMesh3 p in parts)
                    MeshEditor.Append(m, p);
                return m;
            }
            var boxes = new List<AxisAlignedBox3d>() { new AxisAlignedBox3d(-0.1, -0.1, -0.1, 1.1, 1.1, 0.1) };
            DMesh3 res = MeshRobustRepair.with_parts_as_given(Of(block, thinner), Of(block, plate, inside), boxes);
            Assert.Equal(block.TriangleCount + plate.TriangleCount + inside.TriangleCount, res.TriangleCount);
            Assert.Equal(1 + 1e-3 + 0.16 * 2e-4, Invariance.Volume(res), 12);
            Assert.Null(MeshRobustRepair.with_parts_as_given(Of(block, thinner, inside), Of(block, plate, opened), boxes));
        }

        [Fact]
        public void WithoutVolumeChecks_TheInputIsNotTaken()
        {
            var repair = new MeshRobustRepair(BlockWithAGap(3)) { MinVolumeIoU = 0 };
            Assert.True(repair.Apply());
            Assert.False(repair.UsedInput);
        }

        // many thin parts: the search for the parts in a box must not go through all of them
        [Fact]
        public void ManyThinParts_AreAskedOnce()
        {
            var m = new DMesh3();
            DMesh3 pin = Box(Vector3d.Zero, new Vector3d(1, 1e-3, 1e-3), 2);
            for (int i = 0; i < 20000; ++i) {
                var next = new DMesh3(pin);
                MeshTransforms.Translate(next, new Vector3d(0, 0.01 * i, 0));
                MeshEditor.Append(m, next);
            }
            var clock = System.Diagnostics.Stopwatch.StartNew();
            Assert.False(MeshRobustRepair.thin_part_changed(m, new DMesh3(m)));
            Assert.True(clock.ElapsedMilliseconds < 3000, clock.ElapsedMilliseconds + " ms");
        }

        // where the input itself cannot be resolved, the result before stays, and so does its report
        [Fact]
        public void ARefusalOfTheInput_LeavesTheReport()
        {
            var repair = new MeshRobustRepair(BlockWithAGap(3));
            Assert.True(repair.Apply());
            string reason = repair.ExactResolveReason;
            double iou = repair.RepairVolumeIoU;
            var rounding = repair.ExactResolveRounding;
            Assert.Equal("", reason);
            DMesh3 open = BlockWithAGap(3);
            open.RemoveTriangle(0);
            Assert.Null(repair.resolved_as_given(open, open));
            Assert.Equal(reason, repair.ExactResolveReason);
            Assert.Equal(iou, repair.RepairVolumeIoU);
            Assert.Same(rounding, repair.ExactResolveRounding);
        }

        // nothing thin was changed: the result comes from the repaired mesh, as before
        [Fact]
        public void WithoutAThinPart_TheInputIsNotResolved()
        {
            DMesh3 m = Box(Vector3d.Zero, new Vector3d(0.9, 0.8, 0.5), 3);
            MeshEditor.Append(m, Box(new Vector3d(-0.2, 0.1, 0.02), new Vector3d(0.15, 0.18, 0.1), 2));
            var repair = new MeshRobustRepair(m);
            Assert.True(repair.Apply());
            Assert.True(repair.UsedExactResolve);
            Assert.False(repair.UsedInput);
        }
    }
}
