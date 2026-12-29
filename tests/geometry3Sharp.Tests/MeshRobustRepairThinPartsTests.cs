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

        // a closed plate, 1 long, and a box with a missing triangle beside it: their bounds meet, they do not touch (#4386)
        internal static DMesh3 PlateBesideAnOpenBox(double thickness, double side, out DMesh3 plate)
        {
            plate = Box(new Vector3d(-0.5, -0.5 * thickness, -0.25), new Vector3d(0.5, 0.5 * thickness, 0.25), 9);
            DMesh3 box = Box(-0.5 * side * Vector3d.One, 0.5 * side * Vector3d.One, 2);
            box.RemoveTriangle(0);
            double half = side * Math.Sqrt(0.5);
            MeshTransforms.Rotate(box, Vector3d.Zero, new Quaterniond(Vector3d.AxisY, 45));
            MeshTransforms.Translate(box, new Vector3d(0.5 + 0.75 * half, 0, 0.25 + 0.75 * half));
            var m = new DMesh3(plate);
            MeshEditor.Append(m, box);
            return m;
        }

        // the volume of the component of the result that has the place of the plate
        static double VolumeAt(DMesh3 result, DMesh3 plate)
        {
            AxisAlignedBox3d around = plate.CachedBounds;
            around.Expand(1e-3 * around.DiagonalLength);
            return MeshConnectedComponents.Separate(result).Where(c => around.Contains(c.CachedBounds)).Sum(Invariance.Volume);
        }

        // the repair stage's result is clean at once, so no exact step runs: its cleanup took up to 25 % of the plate, without a word
        [Theory]
        [InlineData(1e-4, 1.0 / 3)]
        [InlineData(3e-5, 1.0 / 3)]
        [InlineData(3e-5, 10.0 / 3)]
        [InlineData(1e-5, 10.0 / 3)]
        public void ACleanResult_KeepsThePlateToo(double thickness, double side)
        {
            DMesh3 m = PlateBesideAnOpenBox(thickness, side, out DMesh3 plate);
            var repair = new MeshRobustRepair(new DMesh3(m));
            for (int pass = 0; pass < 2; ++pass) {
                repair.Mesh = new DMesh3(m);
                Assert.True(repair.Apply(), repair.ResultReason);
                Assert.Equal("", MeshRobustRepair.NotCleanReason(repair.Mesh));
                Assert.InRange(VolumeAt(repair.Mesh, plate) / Invariance.Volume(plate), 1 - 1e-6, 1 + 1e-6);
                Assert.InRange(Invariance.Volume(repair.Mesh) / (side * side * side + Invariance.Volume(plate)), 1 - 1e-6, 1 + 1e-6);
                Assert.True(repair.UsedExactResolve && repair.UsedInput == false);
                Assert.Equal(MeshRobustRepair.ResultPaths.ExactResolve, repair.ResultPath);
            }
        }

        // the same plate, 2/3 of it on top of an open box: joined with it, the plate has no component of its own in the result, so volumes by component call it lost
        [Theory]
        [InlineData(3e-5, 1.0, false, false)]
        [InlineData(3e-5, 1.0, false, true)]
        [InlineData(1e-5, 10.0 / 3, false, false)]
        [InlineData(1e-5, 10.0 / 3, false, true)]
        [InlineData(3e-5, 1.0, true, false)]
        [InlineData(3e-5, 1.0, true, true)]
        [InlineData(1e-5, 10.0 / 3, true, false)]
        [InlineData(1e-5, 10.0 / 3, true, true)]
        public void APlateOnAnOpenBox_IsKept(double thickness, double side, bool deep, bool fin)
        {
            DMesh3 plate = Box(new Vector3d(-0.5, 0, -0.25), new Vector3d(0.5, thickness, 0.25), 9), box = Box(new Vector3d(-0.17, -side + (deep ? 0.5 * thickness : 0), -0.04), new Vector3d(side - 0.17, deep ? 0.5 * thickness : 0, side - 0.04), 2);
            box.RemoveTriangle(0);
            var m = new DMesh3(plate);
            MeshEditor.Append(m, box);
            if (fin) {
                Vector3d p = new Vector3d(0.3 * side, -0.4 * side, 0.4 * side);
                m.AppendTriangle(m.AppendVertex(p), m.AppendVertex(p + 0.1 * side * Vector3d.AxisX), m.AppendVertex(p + 0.1 * side * Vector3d.AxisZ));
            }
            var repair = new MeshRobustRepair(m);
            Assert.True(repair.Apply(), repair.ResultReason);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(repair.Mesh));
            double shared = deep ? 0.5 * thickness * 0.67 * 0.29 : 0;
            Assert.InRange((Invariance.Volume(repair.Mesh) - side * side * side + shared) / Invariance.Volume(plate), 0.999, 1.001);
            Assert.Equal((0, MeshRobustRepair.Losses.None), (repair.ThinPartsChanged, repair.ResultLosses & MeshRobustRepair.Losses.OuterSurface));
        }

        [Fact]
        public void ACleanResult_StaysWhereNothingThinChanged()
        {
            DMesh3 m = PlateBesideAnOpenBox(1e-3, 1.0 / 3, out DMesh3 plate);
            var repair = new MeshRobustRepair(m);
            Assert.True(repair.Apply());
            Assert.Equal(MeshRobustRepair.ResultPaths.Repair, repair.ResultPath);
            Assert.False(repair.UsedExactResolve);
            // (nor without the exact step, or without the volume checks)
            foreach (bool exact in new[] { true, false }) {
                m = PlateBesideAnOpenBox(3e-5, 1.0 / 3, out plate);
                repair = new MeshRobustRepair(m) { ExactResolve = exact, MinVolumeIoU = exact ? 0 : new MeshRobustRepair(m).MinVolumeIoU };
                Assert.True(repair.Apply());
                Assert.Equal(MeshRobustRepair.ResultPaths.Repair, repair.ResultPath);
                Assert.InRange(VolumeAt(repair.Mesh, plate) / Invariance.Volume(plate), 0.5, 0.98);
            }
        }

        // a pin whose ends are too small for a clean mesh of the size of the whole: they come out pointed, and the result says so
        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void APinThatCannotBeKept_IsNamed(bool mark)
        {
            DMesh3 pin = Box(new Vector3d(-0.5, -2e-5, -2e-5), new Vector3d(0.5, 2e-5, 2e-5), 5), box = Box(new Vector3d(0.3, 0.01, 0.01), new Vector3d(5.3, 5.01, 5.01), 2);
            box.RemoveTriangle(0);
            var m = new DMesh3(pin);
            MeshEditor.Append(m, box);
            var repair = new MeshRobustRepair(m) { MarkLostSurface = mark };
            for (int pass = 0; pass < 2; ++pass) {
                repair.Mesh = new DMesh3(m);
                Assert.True(repair.Apply(), repair.ResultReason);
                Assert.InRange(VolumeAt(repair.Mesh, pin) / Invariance.Volume(pin), 0.3, 0.95);
                Assert.Equal(mark ? 1 : -1, repair.ThinPartsChanged);
                Assert.Equal(mark ? MeshRobustRepair.Losses.OuterSurface : MeshRobustRepair.Losses.None, repair.ResultLosses);
            }
            // (the next input has nothing to say)
            repair.Mesh = PlateBesideAnOpenBox(3e-5, 1.0 / 3, out _);
            Assert.True(repair.Apply());
            Assert.Equal(mark ? 0 : -1, repair.ThinPartsChanged);
            Assert.Equal(MeshRobustRepair.Losses.None, repair.ResultLosses);
            // (and a clean one, which passes through, is not asked)
            repair.Mesh = Box(Vector3d.Zero, Vector3d.One, 1);
            Assert.True(repair.Apply());
            Assert.Equal(-1, repair.ThinPartsChanged);
        }

        // a pin whose ends are too small for the exact step at the size of the whole: as the file has it, it would be lost altogether there. So it stays as the repair stage made it, and is named
        [Theory]
        [InlineData(5e-6, 20, 40)]
        [InlineData(5e-6, 50, 110)]
        [InlineData(1e-5, 20, 40)]
        public void APinThatTheExactStepLoses_StaysAsRepaired(double half, double turnOfBox, double turn)
        {
            DMesh3 pin = Box(new Vector3d(-0.5, -half, -half), new Vector3d(0.5, half, half), 2), box = Box(-2.5 * Vector3d.One, 2.5 * Vector3d.One, 2);
            box.RemoveTriangle(0);
            MeshTransforms.Rotate(box, Vector3d.Zero, new Quaterniond(new Vector3d(1, 1, 0).Normalized, turnOfBox));
            MeshTransforms.Translate(box, new Vector3d(2.9, 2.7, 0));
            var m = new DMesh3(pin);
            MeshEditor.Append(m, box);
            var q = new Quaterniond(new Vector3d(1, 2, 3).Normalized, turn);
            MeshTransforms.Rotate(m, Vector3d.Zero, q);
            var repair = new MeshRobustRepair(m);
            Assert.True(repair.Apply(), repair.ResultReason);
            Assert.Equal((1, MeshRobustRepair.Losses.OuterSurface), (repair.ThinPartsChanged, repair.ResultLosses));
            var tree = new DMeshAABBTree3(repair.Mesh, true);
            Assert.InRange(Enumerable.Range(0, 100).Count(i => tree.WindingNumber(q * new Vector3d(-0.495 + 0.01 * i, 0, 0)) > 0.5), 40, 100);
        }

        // a washer 1e-5 thick, 0.8 and 1 wide, beside an open box: the repair stage thins it, but the points in its middle stay solid in both results. Then it goes back as the file has it too
        [Theory]
        [InlineData(12)]
        [InlineData(24)]
        public void AWasherThinnedAroundItsMiddle_IsKept(int n)
        {
            DMesh3 washer = new DMesh3(), box = Box(-4 * Vector3d.One, 4 * Vector3d.One, 2);
            for (int i = 0; i < n; ++i)
                foreach (double r in new[] { 0.5, 0.4 })
                    foreach (double y in new[] { 5e-6, -5e-6 })
                        washer.AppendVertex(new Vector3d(r * Math.Cos(2 * Math.PI * i / n), y, r * Math.Sin(2 * Math.PI * i / n)));
            for (int i = 0; i < n; ++i) {
                int a = 4 * i, b = 4 * ((i + 1) % n);
                foreach (var (p, q, r, s) in new[] { (a, b, b + 1, a + 1), (a + 2, a + 3, b + 3, b + 2), (a, a + 2, b + 2, b), (a + 1, b + 1, b + 3, a + 3) }) {
                    washer.AppendTriangle(p, q, r);
                    washer.AppendTriangle(p, r, s);
                }
            }
            Assert.True(washer.IsClosed() && Invariance.Volume(washer) > 0);
            box.RemoveTriangle(0);
            MeshTransforms.Rotate(box, Vector3d.Zero, new Quaterniond(new Vector3d(1, 1, 0).Normalized, 20));
            MeshTransforms.Translate(box, new Vector3d(4.6, 4.4, 0));
            var m = new DMesh3(washer);
            MeshEditor.Append(m, box);
            var repair = new MeshRobustRepair(m);
            Assert.True(repair.Apply(), repair.ResultReason);
            Assert.InRange(VolumeAt(repair.Mesh, washer) / Invariance.Volume(washer), 0.9999, 1.0001);
            Assert.Equal((0, MeshRobustRepair.Losses.None), (repair.ThinPartsChanged, repair.ResultLosses));
        }

        // a thin gap that the result has filled in part is counted by Apply too
        [Fact]
        public void AGapFilledInPart_IsNamed()
        {
            DMesh3 block = Box(Vector3d.Zero, Vector3d.One, 3), gap = Box(new Vector3d(0.1, 0.5, 0.1), new Vector3d(0.9, 0.501, 0.9), 3), smallGap = Box(new Vector3d(0.1, 0.5, 0.1), new Vector3d(0.7, 0.501, 0.9), 3);
            gap.ReverseOrientation();
            smallGap.ReverseOrientation();
            DMesh3 input = new DMesh3(block), filled = new DMesh3(block);
            MeshEditor.Append(input, gap);
            MeshEditor.Append(filled, smallGap);
            var repair = new MeshRobustRepair(input) { RepairF = _ => filled, ExactResolve = false, MinVolumeIoU = 0, PassThroughCleanParts = false };
            Assert.True(repair.Apply(), repair.ResultReason);
            Assert.Equal((1, MeshRobustRepair.Losses.NarrowSpace), (repair.ThinPartsChanged, repair.ResultLosses & MeshRobustRepair.Losses.NarrowSpace));
        }

        // on meshes made by hand: what is asked in the middle of the thin parts
        [Fact]
        public void ThinPartsNotKept_AsksInTheMiddle()
        {
            void Is(int lost, int filled, DMesh3 input, DMesh3 result)
            {
                foreach (double scale in new[] { 1.0, 1048576.0, 1.0 / 1048576 }) {
                    DMesh3 a = new DMesh3(input), b = new DMesh3(result);
                    MeshTransforms.Scale(a, scale);
                    MeshTransforms.Scale(b, scale);
                    Assert.True(MeshRobustRepair.thin_parts_not_kept(a, b, () => false, out int l, out int f));
                    Assert.Equal((lost, filled), (l, f));
                }
            }
            DMesh3 Join(params DMesh3[] parts)
            {
                var m = new DMesh3();
                foreach (DMesh3 p in parts)
                    MeshEditor.Append(m, p);
                return m;
            }
            DMesh3 block = Box(Vector3d.Zero, Vector3d.One, 3), plate = Box(new Vector3d(1.5, 0, 0), new Vector3d(2.5, 1e-3, 1), 3), shorter = Box(new Vector3d(1.5, 0, 0), new Vector3d(2.4, 1e-3, 1), 3),
                nearly = Box(new Vector3d(1.5, 0, 0), new Vector3d(2.47, 1e-3, 1), 3), inside = Box(new Vector3d(0.1, 0.5, 0.1), new Vector3d(0.9, 0.501, 0.9), 3), gap = new DMesh3(inside), smallGap = Box(new Vector3d(0.1, 0.5, 0.1), new Vector3d(0.7, 0.501, 0.9), 3);
            gap.ReverseOrientation();
            smallGap.ReverseOrientation();
            Is(0, 0, Join(block, plate), Join(block, plate));
            Is(1, 0, Join(block, plate), Join(block, shorter));
            Is(1, 0, Join(block, plate), block);
            Is(0, 0, Join(block, plate), Join(block, nearly));
            Is(0, 1, Join(block, gap), block);
            Is(0, 1, Join(block, gap), Join(block, smallGap));
            Is(1, 1, Join(block, gap, plate), Join(block, smallGap, shorter));
            // (a plate in the block counts twice in the volumes: nothing is lost with it)
            Is(0, 0, Join(block, inside), block);
            // (a thick part is not asked)
            Is(0, 0, Join(block, plate), plate);
            Assert.False(MeshRobustRepair.thin_parts_not_kept(Join(block, plate), block, () => true, out _, out _));
        }

        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void ACleanResult_InEveryFrame(string frame)
        {
            Similarity s = Similarity.ByName(frame);
            DMesh3 m = PlateBesideAnOpenBox(3e-5, 1.0 / 3, out DMesh3 plate);
            var repair = new MeshRobustRepair(Invariance.Transformed(m, s));
            Assert.True(repair.Apply(), repair.ResultReason);
            DMesh3 back = Invariance.MappedBack(repair.Mesh, s);
            // (far from the origin the plate itself is rounded: a few of 1/33,000)
            Assert.InRange(VolumeAt(back, plate) / Invariance.Volume(plate), 0.99, 1.01);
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

        // this test asserts on wall time: it runs while no other test runs (WallClockCollection). The class inside has the
        // name of the outer one, so the name filters of the checks (`+MeshRobustRepairThinPartsTests.`) still select it
        public class WallClock
        {
            [Collection(geometry3Sharp.Tests.WallClockCollection.Name)]
            public class MeshRobustRepairThinPartsTests
            {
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
            }
        }
    }
}
