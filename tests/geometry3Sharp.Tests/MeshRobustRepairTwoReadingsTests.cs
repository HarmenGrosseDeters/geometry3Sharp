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
        // (keepRepeats: a closed box with copies that run the other way fits together without them, and is no case for a second reading. Kept, they are one)
        static MeshRobustRepair Repaired(DMesh3 input, bool plainOnly = false, bool keepRepeats = false)
        {
            var r = new MeshRobustRepair(new DMesh3(input)) { SolidifyResolution = 32, plainReadingOnly = plainOnly, KeepRepeatsForTests = keepRepeats, MaxLostSurfaceShare = 1 };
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
                    DMesh3 asStored = null;
                    foreach (DMesh3 m in new[] { input, Reversed(input) }) {
                        MeshRobustRepair r = Repaired(m, false, copies);
                        AssertRight(r, copies ? 64 : 128, 0.02);
                        // (a file that is inside out as a whole is read as if it were not)
                        if (r.UsedFullReading && asStored != null)
                            Assert.Equal("", Invariance.Difference(asStored, r.Mesh));
                        asStored = r.UsedFullReading ? r.Mesh : null;
                        if (r.UsedFullReading) {
                            ++used;
                            Assert.True(MeshRobustRepairLoss.Share(m, Repaired(m, true, copies).Mesh, 1e-3, null) > MeshRobustRepairLoss.MaxShare);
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
                MeshRobustRepair plain = Repaired(input, true, true), r = Repaired(input, false, true);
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
            Assert.InRange(Invariance.Volume(Repaired(input, true, true).Mesh), 40, 62);
            // (at the default resolution: a coarser solidify may be farther from the surface before that counts as lost)
            var r = new MeshRobustRepair(new DMesh3(input)) { KeepRepeatsForTests = true };
            r.Apply();
            Assert.True(r.UsedFullReading);
            AssertRight(r, 64);
        }

        // the full reading can be the wrong one, with a region inside out that the input does not have. Random boxes that touch or cross, some inside out, with some triangles missing, turned or stored
        // twice: the results lack nothing of what the winding number calls solid, so they are not refused for that region. They are refused for the box that they lack (MaxLostSurfaceShare)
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
            var asked = new MeshRobustRepair(new DMesh3(input)) { FullReading = true, SolidifyResolution = 32 };
            Assert.False(asked.Apply());
            Assert.Equal(MeshRobustRepair.SurfaceLost, asked.ResultReason);
            var r = new MeshRobustRepair(new DMesh3(input)) { FullReading = true, SolidifyResolution = 32, MaxLostSurfaceShare = 1 };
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
            Assert.Equal(MeshRobustRepair.InsideOutPartLost, r.ResultReason);
            // (the full reading's result is no better: in Mesh stays today's)
            Assert.False(r.UsedFullReading);
            Assert.Equal(plain.ResultPath, r.ResultPath);
            Assert.Equal("", Invariance.Difference(plain.Mesh, r.Mesh));
        }

        // the second reading asks for no finer cells around a thin bar (RefineLostPlaces) where it is refused for the box
        [Fact]
        public void WhenTheFullReadingRefuses_ItMakesNoSecondGrid()
        {
            var q = Quaterniond.AxisAngleD(new Vector3d(0.2, 1, 0.4).Normalized, 60);
            DMesh3 bar = new TrivialBox3Generator() { Box = new Box3d(new Vector3d(-2, 1.8, 2), q * Vector3d.AxisX, q * Vector3d.AxisY, q * Vector3d.AxisZ, new Vector3d(2.4, 0.06, 0.06)) }.Generate().MakeDMesh();
            DMesh3 input = Joined(Soup(Joined(Box(Vector3d.Zero, 2), Reversed(Box(new Vector3d(4, 0, 0), 2))), 1), bar);
            var r = new MeshRobustRepair(new DMesh3(input)) { SolidifyResolution = 32, MaxLostSurfaceShare = 1, ExactResolve = false };
            Assert.False(r.Apply());
            Assert.Equal(MeshRobustRepair.InsideOutPartLost, r.ResultReason);
            Assert.True(r.UsedFullReading);
            Assert.True(r.GridPlacesBefore > 30, r.GridPlacesBefore.ToString());
            Assert.Equal("refused anyway", r.GridSecondReason);
        }

        // the same beside two boxes that only the full reading gets right: refused too, and in Mesh is its result, the better one of the two
        [Fact]
        public void WhenTheFullReadingRefuses_WithTheBetterResult_ThatOneIsLeft()
        {
            DMesh3 lost = Soup(Joined(Box(new Vector3d(0, 20, 0), 2), Reversed(Box(new Vector3d(4, 20, 0), 2))), 1);
            DMesh3 input = Joined(Soup(TouchingBoxes(), 0, turned: t => t % 25 == 5), lost);
            MeshRobustRepair plain = Repaired(input, true), r = Repaired(input);
            Assert.Contains(MeshRobustRepair.InsideOutPartLost, r.ResultReason);
            Assert.True(r.UsedFullReading);
            Assert.InRange(Invariance.Volume(plain.Mesh), 170, 180);
            Assert.InRange(Invariance.Volume(r.Mesh), 191, 193);        // (three of the four boxes, whole)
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

        // the option RepairLostSurface beside the two readings: the boxes need the full one, and the block beside them loses its sheet in both. The attempts run on the reading that was taken, and
        // the caller's settings are still set after Apply()
        [Fact]
        public void WithRepairLostSurface_TheSheetComesBack_AndTheOptionStaysOn()
        {
            DMesh3 block = MeshRobustRepairLostSurfaceTests.BlockWithSheet();
            MeshTransforms.Scale(block, 4.5);         // (more surface than the face at which the boxes touch, which reads as buried in every result)
            MeshTransforms.Translate(block, 8 * Vector3d.AxisY);
            DMesh3 input = Joined(Soup(TouchingBoxes(), 0, turned: t => t % 5 == 0), block);
            var without = new MeshRobustRepair(new DMesh3(input)) { MarkLostSurface = true, WrapRelativeAlpha = 80, WrapRelativeOffset = 1200 };
            Assert.True(without.Apply(), without.ResultReason);
            Assert.True(without.UsedFullReading);
            Assert.NotEqual(MeshRobustRepair.Losses.None, without.ResultLosses);
            var r = new MeshRobustRepair(new DMesh3(input)) { RepairLostSurface = true, MeasureAddedSurface = true, WrapRelativeAlpha = 80, WrapRelativeOffset = 1200 };
            Assert.True(r.Apply(), r.ResultReason);
            Assert.True(r.RepairLostSurface);
            Assert.True(r.MeasureAddedSurface);
            Assert.False(double.IsNaN(r.AddedSurfaceShare));
            Assert.NotEqual(MeshRobustRepair.LostSurfaceAttempts.None, r.LostSurfaceAttempt);
            Assert.Equal(r.LostSurfaceAttempt == MeshRobustRepair.LostSurfaceAttempts.WithoutVolumeCheck, r.UsedFullReading);
            Assert.True(r.LostSurfaceShare <= 0.5 * without.LostSurfaceShare, r.LostSurfaceShare + " of " + without.LostSurfaceShare);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(r.Mesh));
            Assert.True(Invariance.Volume(r.Mesh) > 0.99 * Invariance.Volume(without.Mesh));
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
            // (without the questions of the marks: they come when the result stands)
            calls -= MeshRobustRepairDividedSpaceTests.Questions(input, all);
            calls -= MeshRobustRepairLostPiecesTests.Questions(input, all);
            calls -= double.IsNaN(all.GridLostLength) ? 0 : 1;
            calls -= MeshRobustRepairLostSolidTests.Questions(input, all);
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

        // two shells that run the same way, one in the other: a body in a body, or a hollow with its wall the wrong way round. Neither lacks anything, unless the other result has it solid
        [Fact]
        public void BetweenTwoWallsThatRunTheSameWay_OnlyWhatWasSolidBeforeIsLost()
        {
            DMesh3 outer = Box(Vector3d.Zero, 2), inner = Box(Vector3d.Zero, 1.5), given = Joined(outer, inner), hollow = Joined(outer, Reversed(inner));
            foreach (DMesh3 m in new[] { given, Reversed(given) }) {
                Assert.Equal(0, Loss(m, outer));
                Assert.Equal(0, Loss(m, hollow));
                Assert.Equal(1, MeshRobustRepairLoss.Solid(m, hollow, true, true, MeshRobustRepairLoss.HasToBeSolid(true, outer)));
                Assert.Equal(0, MeshRobustRepairLoss.Solid(m, hollow, true, true, MeshRobustRepairLoss.HasToBeSolid(true, hollow)));
                Assert.Equal(0, MeshRobustRepairLoss.Solid(m, outer, true, true, p => true));
                Assert.Equal(1, MeshRobustRepairLoss.Solid(m, hollow, true, true, MeshRobustRepairLoss.HasToBeSolid(false, hollow)));
            }
            // half of the inner wall turned: the winding number in it is about 1, by chance. No two solids, so nothing has to be solid
            var mixed = Box(Vector3d.Zero, 1.5, 9);
            foreach (int t in mixed.TriangleIndices().Where(t => t % 2 == 0).ToArray())
                mixed.ReverseTriOrientation(t);
            Assert.Equal(0, MeshRobustRepairLoss.Solid(Joined(outer, mixed), hollow, true, true, p => true));
            // a lost surface does not hide it: with a thin plate beside that both results lack, 72 of 168 of the surface
            DMesh3 plate = new GridBox3Generator() { Box = new Box3d(new Vector3d(5, 0, 0), new Vector3d(0.001, 2, 2)), EdgeVertices = 3, NoSharedVertices = false }.Generate().MakeDMesh();
            double surface = MeshRobustRepairLoss.Share(Joined(given, plate), hollow, 1e-3, null), both = MeshRobustRepairLoss.Share(Joined(given, plate), hollow, 1e-3, null, true, p => true);
            Assert.InRange(surface, 0.1, 0.2);
            Assert.Equal(1, both);
            // up to 1 % is noise: 0.4 of 64, and 1.1
            foreach (double half in new[] { 0.37, 0.52 }) {
                DMesh3 small = Box(Vector3d.Zero, half);
                Assert.Equal(half > 0.5 ? 1 : 0, MeshRobustRepairLoss.Solid(Joined(outer, small), Joined(outer, Reversed(small)), true, true, p => true));
            }
        }

        [Fact]
        public void AnInputRunsInward_OnlyIfAllOfItDoes()
        {
            DMesh3 box = Box(Vector3d.Zero, 2), apart = Box(new Vector3d(6, 0, 0), 1);
            Assert.False(MeshRobustRepairLoss.RunsInward(box));
            Assert.True(MeshRobustRepairLoss.RunsInward(Reversed(box)));
            Assert.True(MeshRobustRepairLoss.RunsInward(Reversed(Joined(box, Box(new Vector3d(1, 1, 1), 2)))));
            // an eighth outward beside it: 8 of 72; a 64th is none
            Assert.False(MeshRobustRepairLoss.RunsInward(Joined(Reversed(box), apart)));
            Assert.True(MeshRobustRepairLoss.RunsInward(Joined(Reversed(box), Box(new Vector3d(6, 0, 0), 0.5))));
            Assert.False(MeshRobustRepairLoss.RunsInward(new DMesh3()));
            // open: a box without its top, whose walls alone make the signed volume negative about most points
            DMesh3 open = new DMesh3(box);
            foreach (int t in open.TriangleIndices().Where(t => open.GetTriCentroid(t).z > 1.99).ToArray())
                open.RemoveTriangle(t);
            Assert.False(MeshRobustRepairLoss.RunsInward(new DMesh3(open, true)));
            Assert.True(MeshRobustRepairLoss.RunsInward(Reversed(new DMesh3(open, true))));
            foreach (Similarity sim in Similarity.All()) {
                Assert.True(MeshRobustRepairLoss.RunsInward(Invariance.Transformed(Reversed(box), sim)), sim.ToString());
                Assert.False(MeshRobustRepairLoss.RunsInward(Invariance.Transformed(box, sim)), sim.ToString());
            }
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
        // (887959 of Thingi10K). MeshAutoRepair turns the loose triangles until they agree across the rim, and the hole stays one (before, it was filled: 128). A second box touches it, so that three and more triangles meet at some edges
        [Fact]
        public void ACupWithItsInsideTurned_KeepsItsHole()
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
                    AssertRight(Repaired(m), 60 + 64);
                }
            }
        }

        static DMesh3 GridBox(int x0, int y0, int z0, int x1, int y1, int z1)
        {
            var c = new Vector3d(x0 + x1, y0 + y1, z0 + z1) / 2;
            var m = new GridBox3Generator() { Box = new Box3d(c, new Vector3d(x1, y1, z1) - c), EdgeVertices = 3, NoSharedVertices = false }.Generate().MakeDMesh();
            if (Invariance.Volume(m) < 0) m.ReverseOrientation();
            return m;
        }

        // overlapping boxes, all inside out: the full reading has their overlap empty (33 of 39)
        [Fact]
        public void TheOverlapOfTwoBodiesInsideOut_IsNotLost()
        {
            DMesh3 input = Reversed(Joined(GridBox(0, 0, 0, 3, 2, 3), GridBox(1, 1, 0, 4, 4, 3)));
            for (int seed = 0; seed < 3; ++seed)
                foreach (DMesh3 m in new[] { input, Reversed(input) })
                    AssertRight(Repaired(Soup(m, seed)), 39, 0.001);
        }
        // the same beside a part that the full reading brings back: the gain there does not hide the loss
        [Fact]
        public void AGainElsewhere_DoesNotHideALostOverlap()
        {
            // (every unit square two triangles, each with its own corners, in the order of the faces: today 37.59 of 40, the full reading 34.22)
            var input = new DMesh3();
            foreach (int[] b in new[] { new[] { 0, 0, 2, 3, 3, 5, 1 }, new[] { 1, 1, 2, 2, 3, 4, 1 }, new[] { 13, 1, 0, 14, 2, 3, 1 }, new[] { 13, 1, 1, 15, 3, 4, 0 } }) {
                Vector3i size = new Vector3i(b[3] - b[0], b[4] - b[1], b[5] - b[2]);
                void Face(Func<int, int, Vector3i> at, int nu, int nv, bool turned)
                {
                    int V(int u, int v) => input.AppendVertex(new Vector3d(b[0], b[1], b[2]) + (Vector3d)at(u, v));
                    for (int u = 0; u < nu; ++u)
                        for (int v = 0; v < nv; ++v) {
                            if (turned == (b[6] == 0)) { input.AppendTriangle(V(u, v), V(u + 1, v), V(u + 1, v + 1)); input.AppendTriangle(V(u, v), V(u + 1, v + 1), V(u, v + 1)); }
                            else { input.AppendTriangle(V(u, v), V(u + 1, v + 1), V(u + 1, v)); input.AppendTriangle(V(u, v), V(u, v + 1), V(u + 1, v + 1)); }
                        }
                }
                Face((u, v) => new Vector3i(u, v, 0), size.x, size.y, false);
                Face((u, v) => new Vector3i(u, v, size.z), size.x, size.y, true);
                Face((u, v) => new Vector3i(u, 0, v), size.x, size.z, true);
                Face((u, v) => new Vector3i(u, size.y, v), size.x, size.z, false);
                Face((u, v) => new Vector3i(0, u, v), size.y, size.z, false);
                Face((u, v) => new Vector3i(size.x, u, v), size.y, size.z, true);
            }
            Assert.Equal(-22, Invariance.Volume(input), 9);       // (-27 - 4 - 3 + 12)
            var plain = new MeshRobustRepair(new DMesh3(input)) { plainReadingOnly = true };
            var r = new MeshRobustRepair(new DMesh3(input));
            Assert.True(plain.Apply() && r.Apply());
            Assert.InRange(Invariance.Volume(plain.Mesh), 37, 38);
            Assert.False(r.UsedFullReading);
            Assert.Equal("", Invariance.Difference(plain.Mesh, r.Mesh));
        }
    }
}
