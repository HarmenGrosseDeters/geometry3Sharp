using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// MeshRobustRepair reads an input whose triangles do not fit together (three or more at an edge, or stored twice) a second time, with every triangle, only if the result of the plain reading is
    /// refused or lacks something, and takes the better result (#3248). MeshRobustRepairLoss measures what a result lacks
    /// </summary>
    public class MeshRobustRepairTwoReadingsTests
    {
        static DMesh3 Box(Vector3d center, double half, int n = 2)
        {
            DMesh3 m = new GridBox3Generator() { Box = new Box3d(center, new Vector3d(half, half, half)), EdgeVertices = n + 1, NoSharedVertices = false }.Generate().MakeDMesh();
            if (Invariance.Volume(m) < 0) m.ReverseOrientation();
            return m;
        }
        static DMesh3 Joined(params DMesh3[] parts)
        {
            var m = new DMesh3();
            foreach (DMesh3 p in parts) MeshEditor.Append(m, p);
            return m;
        }
        static DMesh3 Reversed(DMesh3 m)
        {
            var r = new DMesh3(m);
            r.ReverseOrientation();
            return r;
        }
        // loose triangles in the order of seed, those of twice stored a second time the other way round, those of turned the wrong way round
        static DMesh3 Soup(DMesh3 m, int seed, Func<int, bool> twice = null, Func<int, bool> turned = null)
        {
            var order = new List<(int Tid, bool Reversed)>();
            foreach (int tid in m.TriangleIndices()) {
                order.Add((tid, turned != null && turned(tid)));
                if (twice != null && twice(tid)) order.Add((tid, true));
            }
            var rnd = new Random(seed);
            if (seed != 0) order = order.OrderBy(_ => rnd.Next()).ToList();
            var soup = new DMesh3();
            foreach (var (tid, reversed) in order) {
                Index3i t = m.GetTriangle(tid);
                int a = soup.AppendVertex(m.GetVertex(t.a)), b = soup.AppendVertex(m.GetVertex(t.b)), c = soup.AppendVertex(m.GetVertex(t.c));
                soup.AppendTriangle(a, reversed ? c : b, reversed ? b : c);
            }
            return soup;
        }
        static DMesh3 TouchingBoxes() => Joined(Box(Vector3d.Zero, 2), Box(new Vector3d(4, 0, 0), 2));
        static MeshRobustRepair Repaired(DMesh3 input, bool plainOnly = false)
        {
            var r = new MeshRobustRepair(new DMesh3(input)) { SolidifyResolution = 32, plainReadingOnly = plainOnly };
            r.Apply();
            return r;
        }
        static void AssertRight(MeshRobustRepair r, double volume, double tolerance = 1e-9)
        {
            Assert.Equal("", r.ResultReason);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(r.Mesh, true));
            Assert.True(Invariance.AllFinite(r.Mesh));
            Assert.InRange(Invariance.Volume(r.Mesh), volume * (1 - tolerance), volume * (1 + tolerance));
        }

        // one fifth of the triangles turned, or a third stored twice. The plain reading's results have 34 to 126 instead of 64 or 128, with Apply() true. Each input also with every triangle reversed
        [Fact]
        public void WhereThePlainReadingLosesVolume_TheFullOneIsTaken()
        {
            int used = 0;
            foreach (bool copies in new[] { true, false })
                for (int seed = 0; seed < 4; ++seed) {
                    DMesh3 input = copies ? Soup(Box(Vector3d.Zero, 2), seed, twice: t => t % 3 == 0) : Soup(TouchingBoxes(), seed, turned: t => t % 5 == 0);
                    foreach (DMesh3 m in new[] { input, Reversed(input) }) {
                        MeshRobustRepair r = Repaired(m);
                        AssertRight(r, copies ? 64 : 128, 0.02);
                        if (r.UsedFullReading) {
                            ++used;
                            Assert.True(MeshRobustRepairLoss.Share(m, Repaired(m, true).Mesh, 1e-3, null) > MeshRobustRepairLoss.MaxShare);
                        }
                    }
                }
            Assert.InRange(used, 6, 16);
        }

        // a result that lacks nothing stays as it is, also where the other reading would give another one
        [Fact]
        public void WhereThePlainReadingLacksNothing_ItsResultStays_BitForBit()
        {
            int kept = 0;
            for (int seed = 0; seed < 8; ++seed) {
                DMesh3 input = Soup(Box(Vector3d.Zero, 2), seed, twice: t => t % 3 == 0);
                MeshRobustRepair plain = Repaired(input, true), r = Repaired(input);
                if (r.UsedFullReading)
                    continue;
                ++kept;
                Assert.Equal("", plain.ResultReason);
                AssertRight(r, 64);
                Assert.Equal(plain.ResultPath, r.ResultPath);
                Assert.Equal(0, r.RepeatedTrianglesDropped);
                Assert.Equal("", Invariance.Difference(plain.Mesh, r.Mesh));
            }
            Assert.InRange(kept, 1, 7);
        }

        // the box fits together, only the copies of a third of its triangles are loose: they meet no edge of the box, and the plain reading loses 6 of 64
        [Fact]
        public void LooseCopiesOnAClosedBox_AreSeenAsRepeats()
        {
            DMesh3 box = Box(Vector3d.Zero, 2, 3), input = new DMesh3(box);
            foreach (int tid in box.TriangleIndices().Where(t => t % 3 == 2)) {
                Index3i t = box.GetTriangle(tid);
                input.AppendTriangle(input.AppendVertex(box.GetVertex(t.a)), input.AppendVertex(box.GetVertex(t.c)), input.AppendVertex(box.GetVertex(t.b)));
            }
            Assert.InRange(Invariance.Volume(Repaired(input, true).Mesh), 40, 62);
            // (at the default resolution: a coarser solidify may be farther from the surface before that counts as lost)
            var r = new MeshRobustRepair(new DMesh3(input));
            r.Apply();
            Assert.True(r.UsedFullReading);
            AssertRight(r, 64);
        }

        // the full reading can be the wrong one, with a region inside out that the input does not have. Random boxes that touch or cross, some inside out, with some triangles missing, turned or stored
        // twice: the results lack nothing of the input, so they are not refused for that region
        [Theory]
        [InlineData(112)]
        [InlineData(312)]
        public void ARegionInsideOutInTheReadingOnly_IsNoReasonToRefuse(int seed)
        {
            var rnd = new Random(seed);
            var parts = new List<DMesh3>();
            int count = 2 + rnd.Next(3);
            for (int i = 0; i < count; ++i) {
                DMesh3 b = Box(new Vector3d(2 * rnd.Next(3), 2 * rnd.Next(3), 2 * rnd.Next(2)), 1 + rnd.Next(2) * 0.5, 1 + rnd.Next(2));
                if (rnd.Next(3) == 0) b.ReverseOrientation();
                for (int missing = rnd.Next(4); missing > 0; --missing)
                    b.RemoveTriangle(b.TriangleIndices().ElementAt(rnd.Next(b.TriangleCount)));
                parts.Add(new DMesh3(b, true));
            }
            DMesh3 all = Joined(parts.ToArray());
            double share = rnd.NextDouble() * 0.3;
            var kind = all.TriangleIndices().ToDictionary(t => t, t => rnd.NextDouble() < share ? 1 : rnd.Next(12) == 0 ? 2 : 0);
            DMesh3 input = Soup(all, seed + 1, twice: t => kind[t] == 2, turned: t => kind[t] == 1);
            var r = new MeshRobustRepair(new DMesh3(input)) { FullReading = true, SolidifyResolution = 32 };
            Assert.True(r.Apply(), r.ResultReason);
            Assert.True(MeshRobustRepairPatches.LacksInsideOut(MeshRobustRepair.OrientedReference(input, true), r.Mesh, 0.01));
            Assert.InRange(MeshRobustRepairLoss.Solid(input, r.Mesh), 0, 0.01);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(r.Mesh));
        }

        [Fact]
        public void WhichResultIsTaken()
        {
            // over a success: clearly less loss; over a refusal: hardly any
            Assert.True(MeshRobustRepairLoss.IsBetter(true, 0.4, 0.3));
            Assert.False(MeshRobustRepairLoss.IsBetter(true, 0.4, 0.31));
            Assert.False(MeshRobustRepairLoss.IsBetter(true, 0.012, 0.01));
            Assert.True(MeshRobustRepairLoss.IsBetter(false, double.PositiveInfinity, 0.01));
            Assert.False(MeshRobustRepairLoss.IsBetter(false, double.PositiveInfinity, 0.011));
            Assert.False(MeshRobustRepairLoss.RefusalStands(0.05));
            Assert.True(MeshRobustRepairLoss.RefusalStands(0.051));
        }

        // a closed shell in another one that runs the same way: nothing says which is meant, so today's result stays, whatever it is. A second box touches the outer one
        [Fact]
        public void AShellInAShellThatRunsTheSameWay_StaysAsToday()
        {
            DMesh3 input = Joined(Soup(TouchingBoxes(), 1), Box(Vector3d.Zero, 1));
            foreach (DMesh3 m in new[] { input, Reversed(input) }) {
                MeshRobustRepair plain = Repaired(m, true), r = Repaired(m);
                Assert.False(r.UsedFullReading);
                Assert.Equal(plain.ResultReason, r.ResultReason);
                Assert.Equal("", Invariance.Difference(plain.Mesh, r.Mesh));
            }
        }

        // no triangle twice, no edge of three: there is no second reading, whatever the result
        [Fact]
        public void AnInputThatFitsTogether_IsReadOnce()
        {
            MeshRobustRepair r = Repaired(Soup(Joined(Box(Vector3d.Zero, 2), Box(new Vector3d(1, 0.5, 0.25), 2)), 1));
            Assert.Equal("", r.ResultReason);
            Assert.False(r.UsedFullReading);
            Assert.DoesNotContain("loss", r.PhaseMilliseconds.Keys);
        }

        // one of two touching boxes inside out: the plain reading returns one box of the two with Apply() true. The full one does not find it either, but says so
        [Fact]
        public void WhenHalfIsLost_AndTheFullReadingRefuses_TheResultIsRefused()
        {
            DMesh3 input = Soup(Joined(Box(Vector3d.Zero, 2), Reversed(Box(new Vector3d(4, 0, 0), 2))), 1);
            MeshRobustRepair plain = Repaired(input, true), r = Repaired(input);
            Assert.Equal("", plain.ResultReason);
            Assert.InRange(Invariance.Volume(plain.Mesh), 40, 70);
            Assert.Contains(MeshRobustRepair.InsideOutPartLost, r.ResultReason);
            Assert.True(r.UsedFullReading);
        }

        [Fact]
        public void InEveryFrame_AndReused_TheSame()
        {
            DMesh3 input = Soup(TouchingBoxes(), 0, turned: t => t % 5 == 0);
            DMesh3 first = null;
            foreach (Similarity sim in Similarity.All()) {
                var r = new MeshRobustRepair(Invariance.Transformed(input, sim)) { SolidifyResolution = 32 };
                Assert.True(r.Apply(), sim + ": " + r.ResultReason);
                Assert.True(r.UsedFullReading, sim.ToString());
                DMesh3 m = Invariance.MappedBack(r.Mesh, sim);
                Assert.InRange(Invariance.Volume(m), 128 * (1 - 1e-4), 128 * (1 + 1e-4));
                first = first ?? m;
                if (sim.IsExact)
                    Assert.Equal("", Invariance.Difference(first, m));
            }
            // (the caller's next Apply() starts with the plain reading again)
            Assert.False(Repaired(input).FullReading);
            // once more on the same instance: the result is a solid that fits together, so it is read once, and nothing of the first call is left
            var again = new MeshRobustRepair(new DMesh3(input)) { SolidifyResolution = 32 };
            Assert.True(again.Apply());
            Assert.True(again.UsedFullReading);
            Assert.True(again.Apply(), again.ResultReason);
            Assert.False(again.UsedFullReading);
            AssertRight(again, 128);
        }

        // cancelled in the first reading, between them, in the second: false, whatever was there before
        [Fact]
        public void Cancelled_AtAnyCall_IsFalse()
        {
            DMesh3 input = Soup(TouchingBoxes(), 0, turned: t => t % 5 == 0);
            int calls = 0;
            var all = new MeshRobustRepair(new DMesh3(input)) { SolidifyResolution = 32, CancelF = () => { System.Threading.Interlocked.Increment(ref calls); return false; } };
            Assert.True(all.Apply());
            Assert.True(all.UsedFullReading);
            for (int k = 1; k < 8; ++k) {
                int left = calls * k / 8;
                var r = new MeshRobustRepair(new DMesh3(input)) { SolidifyResolution = 32, CancelF = () => System.Threading.Interlocked.Decrement(ref left) < 0 };
                Assert.False(r.Apply(), "cancelled after " + k + "/8 of " + calls);
            }
            // while the first result is measured (the measure then says that nothing is lacking), and at the last question, after the second reading
            var first = new MeshRobustRepair(new DMesh3(input)) { SolidifyResolution = 32 };
            first.CancelF = () => first.PhaseMilliseconds.ContainsKey("rest");
            Assert.False(first.Apply());
            int count = 0, last = calls;
            var at = new MeshRobustRepair(new DMesh3(input)) { SolidifyResolution = 32, CancelF = () => System.Threading.Interlocked.Increment(ref count) >= last };
            Assert.False(at.Apply(), count + " of " + calls);
            Assert.Equal(calls, count);
        }

        // ---- MeshRobustRepairLoss ----

        static double Loss(DMesh3 given, DMesh3 result) => MeshRobustRepairLoss.Solid(given, result);

        [Fact]
        public void WhatIsMissing_AndWhatIsFilled_Counts()
        {
            DMesh3 two = Joined(Box(Vector3d.Zero, 2), Box(new Vector3d(5, 0, 0), 1)), one = Box(Vector3d.Zero, 2);
            Assert.Equal(0, Loss(two, two));
            Assert.InRange(Loss(two, one), 8 / 72.0 - 0.02, 8 / 72.0 + 0.02);
            Assert.InRange(Loss(Reversed(two), one), 8 / 72.0 - 0.02, 8 / 72.0 + 0.02);
            // a hollow space of 8 in 64: filled it counts, unless only what lacks is asked for
            DMesh3 hollow = Joined(one, Reversed(Box(Vector3d.Zero, 1)));
            Assert.InRange(Loss(hollow, one), 8 / 56.0 - 0.02, 8 / 56.0 + 0.02);
            Assert.Equal(0, MeshRobustRepairLoss.Solid(hollow, one, true, false));
            Assert.Equal(1, MeshRobustRepairLoss.Share(two, new DMesh3(), 1e-3, null));
            Assert.Equal(0, MeshRobustRepairLoss.Share(new DMesh3(), one, 1e-3, null));
        }

        // two shells that run the same way, one in the other: a body in a body, or a hollow with its wall the wrong way round. The hollow lacks nothing; the solid is counted as filled, so that the full reading is asked
        [Fact]
        public void BetweenTwoWallsThatRunTheSameWay_AHollowLacksNothing()
        {
            DMesh3 outer = Box(Vector3d.Zero, 2), inner = Box(Vector3d.Zero, 1.5), given = Joined(outer, inner);
            Assert.InRange(Loss(given, outer), 27 / 64.0 - 0.02, 27 / 64.0 + 0.02);
            Assert.Equal(0, MeshRobustRepairLoss.Solid(given, outer, true, false));
            Assert.Equal(0, Loss(given, Joined(outer, Reversed(inner))));
            Assert.Equal(0, Loss(Reversed(given), Joined(outer, Reversed(inner))));
        }

        // a thin wall has hardly a point in it: its surface tells
        [Fact]
        public void ALostThinWall_CountsByItsSurface()
        {
            DMesh3 box = Box(Vector3d.Zero, 2);
            DMesh3 wall = new GridBox3Generator() { Box = new Box3d(new Vector3d(5, 0, 0), new Vector3d(0.001, 2, 2)), EdgeVertices = 3, NoSharedVertices = false }.Generate().MakeDMesh();
            if (Invariance.Volume(wall) < 0) wall.ReverseOrientation();
            DMesh3 given = Joined(box, wall);
            Assert.InRange(Loss(given, box), 0, 0.001);
            Assert.InRange(MeshRobustRepairLoss.Share(given, box, 1e-3, null), 0.2, 0.3);       // (32 of 128)
        }

        // of 16,384 points one or two are in the lost cube and hardly more in both: that is no measurement
        [Fact]
        public void OneOrTwoPoints_SayNothing()
        {
            DMesh3 kept = Box(new Vector3d(-2, -2, -2), 0.11), given = Joined(kept, Box(new Vector3d(2, 2, 2), 0.11));
            Assert.Equal(0, Loss(given, kept));
            Assert.Equal(0, Loss(Joined(kept, Box(new Vector3d(2, 2, 2), 0.09)), kept));
            Assert.InRange(Loss(Joined(kept, Box(new Vector3d(2, 2, 2), 0.4)), kept), 0.8, 1);
        }

        [Fact]
        public void TheShare_ParallelAndSerial_AtEveryScale_TheSame()
        {
            DMesh3 given = Soup(TouchingBoxes(), 1, turned: t => t % 5 == 0), result = Box(Vector3d.Zero, 2);
            double share = MeshRobustRepairLoss.Solid(given, result);
            Assert.InRange(share, 0.3, 0.6);
            for (int k = 0; k < 3; ++k)
                Assert.Equal(share, MeshRobustRepairLoss.Solid(given, result, k > 0));
            foreach (Similarity sim in Similarity.All())
                if (sim.IsExact)
                    Assert.Equal(share, MeshRobustRepairLoss.Solid(Invariance.Transformed(given, sim), Invariance.Transformed(result, sim)));
                else
                    Assert.InRange(MeshRobustRepairLoss.Solid(Invariance.Transformed(given, sim), Invariance.Transformed(result, sim)), share - 0.1, share + 0.1);
        }

        // a box with a square hole from the top, its inner surface stored the wrong way round: it has the winding number 2 in the hole, but it meets the outer surface at the rim, so the hole is one
        // (887959 of Thingi10K). A second box touches it, so that three and more triangles meet at some edges
        [Fact]
        public void ACupWithItsInsideTurned_IsACup()
        {
            var cut = new ExactMeshBoolean(Box(Vector3d.Zero, 2), Box(new Vector3d(0, 0, 2), 1), ExactMeshBoolean.Operations.Difference);
            Assert.True(cut.Compute());
            DMesh3 cup = cut.Result;
            Assert.Equal(60, Invariance.Volume(cup), 9);
            DMesh3 body = Joined(cup, Box(new Vector3d(4, 0, 0), 2));
            Func<int, bool> inside = (t) => {
                Vector3d c = body.GetTriCentroid(t);
                return Math.Max(Math.Abs(c.x), Math.Abs(c.y)) < 1.001 && c.z > 0.999 && c.z < 1.999;
            };
            for (int seed = 0; seed < 4; ++seed) {
                DMesh3 input = Soup(body, seed, turned: inside);
                Assert.InRange(new DMeshAABBTree3(input, true).WindingNumber(new Vector3d(0.1, 0.2, 1.2)), 1.2, 2.1);
                foreach (DMesh3 m in new[] { input, Reversed(input) }) {
                    MeshRobustRepair r = Repaired(m);
                    AssertRight(r, 124, 0.02);
                    Assert.True(new DMeshAABBTree3(r.Mesh, true).WindingNumber(new Vector3d(0.1, 0.2, 1.2)) < 0.5, "seed " + seed);
                }
            }
        }
    }
}
