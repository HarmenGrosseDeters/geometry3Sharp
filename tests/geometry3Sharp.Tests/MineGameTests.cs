using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using G3Demos.Demos;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary> The lignite mine demo (demos/G3Demos/Demos/MineGame.cs): bucket-wheel cutters, exact removed volumes per layer, the haul and spoil balance. </summary>
    public class MineGameTests
    {
        static double SectorArea(CutParams p, int segs)
        {
            // the polygon area of the annular sector with the exact rational circle points, centred anywhere
            var pts = new List<Vector2d>();
            for (int i = -segs; i <= segs; ++i) pts.Add(Shapes.Circle((0 + (double)i * p.HalfWidth / segs) / 64.0) * p.Outer);
            for (int i = segs; i >= -segs; --i) pts.Add(Shapes.Circle((0 + (double)i * p.HalfWidth / segs) / 64.0) * p.Inner);
            double a = 0;
            for (int i = 0; i < pts.Count; ++i) { Vector2d u = pts[i], v = pts[(i + 1) % pts.Count]; a += u.x * v.y - v.x * u.y; }
            return Math.Abs(a) / 2;
        }

        [Fact]
        public void Cutter_IsAClosedSolidOfTheSectorArea_AndShearKeepsTheVolume()
        {
            var p = new CutParams { HalfWidth = 5, Inner = 2, Outer = 6, Height = 2 };
            DMesh3 flat = MineWorld.MakeCutter(new Vector3d(12, 12, 6), 0, p, 7);
            MeshCheck chk = MeshCheck.Of(flat, false);
            Assert.True(chk.Closed && chk.WindingClosed && chk.Manifold && chk.Finite);
            Assert.Equal(SectorArea(p, 5) * 2, Shapes.Volume(flat), 9);
            p.Shear = 0.5;
            DMesh3 sheared = MineWorld.MakeCutter(new Vector3d(12, 12, 6), 0, p, 7);
            Assert.True(MeshCheck.Of(sheared, false).Closed);
            Assert.Equal(Shapes.Volume(flat), Shapes.Volume(sheared), 9);                      // a shear preserves volume
            Assert.Equal(flat.GetBounds().Max.x + 0.5 * 2, sheared.GetBounds().Max.x, 9);       // the top is shifted along the heading (+x): an overhang above the cut
        }

        [Theory]
        [InlineData(1, 0, 0, 0)]
        [InlineData(0, 1, 0, 16)]
        [InlineData(-1, 0, 0, 32)]
        [InlineData(0, -1, 0, 48)]
        public void HeadingIndex_PicksTheNearestSixtyFourthTurn(double x, double y, double z, int expected)
            => Assert.Equal(expected, MineWorld.HeadingIndex(new Vector3d(x, y, z)));

        static HashSet<(int, int)> ExpectedTouched(MineWorld w, DMesh3 cutter)
        {
            var set = new HashSet<(int, int)>();
            for (int li = 0; li < w.Layers.Count; ++li) {
                DMesh3 local = new DMesh3(cutter);
                double z0 = w.Layers[li].Z0;
                Shapes.Transform(local, v => new Vector3d(v.x, v.y, v.z - z0));
                foreach (int idx in w.Layers[li].World.Overlapping(local.GetBounds())) set.Add((li, idx));
            }
            return set;
        }

        [Fact]
        public void CutAcrossBothLayers_RemovesExactlyTheCutterVolume_SplitByLayer()
        {
            var w = new MineWorld();
            var p = new CutParams { HalfWidth = 5, Inner = 2, Outer = 6, Height = 2 };
            // the cutter occupies z in [1, 3]: one unit in the coal (z < 2), one in the overburden
            MineOutcome o = w.Cut(new Vector3d(12, 12, 2.5), new Vector3d(1, 0, 0), p, true);
            Assert.True(o.Ok && o.Sound, o.Status);
            double vol = Shapes.Volume(MineWorld.MakeCutter(new Vector3d(12, 12, 2.5), 0, p, 3.0));
            Assert.Equal(vol / 2, o.Removed["coal"], 9);
            Assert.Equal(vol / 2, o.Removed["overburden"], 9);
            Assert.True(o.VerifyResidual >= 0 && o.VerifyResidual < 1e-9, $"residual {o.VerifyResidual}");
            Assert.True(o.VerifyResidual > 0, "the residual is the maximum over the chunks (floating point sums: small but not zero here)");
            Assert.Equal(vol, o.VerifiedVolume, 9);                        // the Intersection volumes were computed, and add up to the cutter
            Assert.True(o.VerifyMs >= 0);
            var expectedTouched = ExpectedTouched(new MineWorld(), MineWorld.MakeCutter(new Vector3d(12, 12, 2.5), 0, p, 3.0));
            Assert.True(expectedTouched.Select(t => t.Item1).Distinct().Count() == 2);
            Assert.Equal(expectedTouched.Count, o.Touched.Count);
            Assert.True(expectedTouched.SetEquals(o.Touched));
            Assert.Equal(w.Layers[0].InitialVolume - vol / 2, w.VolumeNow(w.Layers[0]), 9);
            Assert.Equal(w.Layers[1].InitialVolume - vol / 2, w.VolumeNow(w.Layers[1]), 9);
            Assert.Equal(vol / 2, w.Pending, 9);
        }

        [Fact]
        public void CutInTheOverburden_LeavesTheCoalAlone()
        {
            var w = new MineWorld();
            double coal = w.VolumeNow(w.Layers[1]);
            MineOutcome o = w.Cut(new Vector3d(12, 12, 9.5), new Vector3d(0, 1, 0), new CutParams(), false);
            Assert.True(o.Ok && o.Sound, o.Status);
            Assert.Equal(0.0, o.Removed["coal"]);
            Assert.True(o.Removed["overburden"] > 1);
            Assert.Equal(coal, w.VolumeNow(w.Layers[1]));
            Assert.Equal(-1.0, o.VerifyResidual);
            Assert.Equal(0.0, o.VerifiedVolume);
            Assert.NotEmpty(o.Touched);
            Assert.All(o.Touched, t => Assert.Equal(0, t.layer));
        }

        [Fact]
        public void Cut_ReportsAnUnsoundChunk_WhenTheCheckFails()
        {
            var w = new MineWorld { SoundCheck = m => false };
            MineOutcome o = w.Cut(new Vector3d(12, 12, 9.5), new Vector3d(1, 0, 0), new CutParams(), false);
            Assert.True(o.Ok);
            Assert.False(o.Sound);
            Assert.Equal("chunk not closed or not manifold", o.Status);
        }

        [Fact]
        public void Cut_IntoABrokenChunk_IsCountedAsFailed_AndTheChunkStaysTheSame()
        {
            var w = new MineWorld();
            // the cutter at (12, 12, 9.5) reaches the overburden chunks around x, y = 12; open one of them
            var cutter = MineWorld.MakeCutter(new Vector3d(12, 12, 9.5), 0, new CutParams(), 10.0);
            DMesh3 local = new DMesh3(cutter);
            Shapes.Transform(local, v => new Vector3d(v.x, v.y, v.z - w.Layers[0].Z0));
            int idx = w.Layers[0].World.Overlapping(local.GetBounds()).First();
            w.Layers[0].World.Chunks[idx].RemoveTriangle(0);
            int tris = w.Layers[0].World.Chunks[idx].TriangleCount;
            MineOutcome o = w.Cut(new Vector3d(12, 12, 9.5), new Vector3d(1, 0, 0), new CutParams(), false);
            Assert.False(o.Ok);
            Assert.Equal(1, w.Failed);
            Assert.Contains("overburden chunk", o.Status);
            Assert.Equal(tris, w.Layers[0].World.Chunks[idx].TriangleCount);
            Assert.DoesNotContain((0, idx), o.Touched);
        }

        [Fact]
        public void Dump_IsRefusedWithoutHaul_AndChangesNothing()
        {
            var w = new MineWorld();
            var d = w.Dump(new Vector3d(12, 12, 10), 2, 1, 1.5);
            Assert.False(d.ok);
            Assert.Contains("not enough hauled material", d.status);
            Assert.Null(w.Spoil);
            Assert.Equal(0, w.Dumps);
            Assert.Equal(0.0, w.DumpedBank);
        }

        [Fact]
        public void Dump_UsesTheBankVolumeOfTheHeap_AndTheOverburdenBalanceCloses()
        {
            var w = new MineWorld();
            w.Cut(new Vector3d(12, 12, 9.5), new Vector3d(1, 0, 0), new CutParams { Shear = 0.5 }, false);
            double haul = w.Pending;
            Assert.True(haul > 1);
            var d1 = w.Dump(new Vector3d(4, 4, 10), 2, 1, 1.5);
            var d2 = w.Dump(new Vector3d(5, 4, 10), 2, 1, 1.5);                  // overlaps the first heap: the union adds less than a full heap
            Assert.True(d1.ok && d2.ok);
            Assert.True(d2.looseVolume < d1.looseVolume && d2.looseVolume > 0);
            Assert.Equal(Shapes.Volume(w.Spoil), d1.looseVolume + d2.looseVolume, 9);
            Assert.Equal(haul - Shapes.Volume(w.Spoil) / MineWorld.Swell, w.Pending, 9);
            Assert.True(Math.Abs(w.OverburdenResidual()) < 1e-9);
            Assert.True(MeshCheck.Of(w.Spoil, false).Closed);
        }

        static MineWorld WorldWithHaul(int cuts)
        {
            var w = new MineWorld();
            for (int i = 0; i < cuts; ++i) w.Cut(new Vector3d(8 + 4 * (i % 4), 8 + 5 * (i / 4), 9.5), new Vector3d(1, 0, 0), new CutParams { Shear = 0.5 }, false);
            return w;
        }

        [Fact]
        public void Spreader_PlacesDisjointHeaps_UntilTheHaulIsUsed_AndTheBalanceCloses()
        {
            MineWorld w = WorldWithHaul(6);
            double haul = w.Pending;
            var r = w.SpreaderRun(1000);
            Assert.True(r.Placed >= 2, "the haul feeds several heaps");
            Assert.Contains("not enough hauled material", r.Stopped);
            Assert.Equal(r.Placed, w.HeapsPlaced);
            Assert.Equal(r.Placed, w.Dumps);
            Assert.Equal(Shapes.Volume(w.Spoil), r.Loose, 9);                         // the heaps do not touch: the loose volumes add up
            double heapBank = Shapes.Volume(MineWorld.Frustum(0, 0, 10, 2, 1, 1.5, 12)) / MineWorld.Swell;
            Assert.True(w.Pending < heapBank + 1e-9, "less than one more heap is left");
            Assert.Equal(haul - r.Placed * heapBank, w.Pending, 9);
            Assert.True(Math.Abs(w.OverburdenResidual()) < 1e-9);
            Assert.True(MeshCheck.Of(w.Spoil, false).Closed);
            Assert.Equal(0, w.Failed);
        }

        [Fact]
        public void Spreader_StopsAtTheRequestedCount_AndContinuesAtTheNextPosition()
        {
            MineWorld w = WorldWithHaul(6);
            var a = w.SpreaderRun(1);
            Assert.Equal(1, a.Placed);
            Assert.Equal("requested heaps placed", a.Stopped);
            var b = w.SpreaderRun(1);
            Assert.Equal(1, b.Placed);
            Assert.Equal(2, w.HeapsPlaced);
            Vector3d p0 = MineWorld.HeapPosition(0), p1 = MineWorld.HeapPosition(1);
            Assert.Equal(MineWorld.DumpPitch, p1.x - p0.x);
            Assert.Equal(p0.y, p1.y);
            AxisAlignedBox3d bb = w.Spoil.GetBounds();
            Assert.True(bb.Min.x >= p0.x - 2 - 1e-9 && bb.Max.x <= p1.x + 2 + 1e-9);   // two heaps of base radius 2 at the first two positions
            Assert.Equal(p0.z, bb.Min.z);
            Vector3d first2 = MineWorld.HeapPosition(MineWorld.DumpColumns), last = MineWorld.HeapPosition(MineWorld.DumpColumns * MineWorld.DumpRows - 1);
            Assert.Equal(new Vector3d(MineWorld.DumpX0, MineWorld.DumpY0 + MineWorld.DumpPitch, 10), first2);                       // the second row starts after DumpColumns heaps
            Assert.Equal(new Vector3d(MineWorld.DumpX0 + MineWorld.DumpPitch * (MineWorld.DumpColumns - 1), MineWorld.DumpY0 + MineWorld.DumpPitch * (MineWorld.DumpRows - 1), 10), last);
        }

        [Fact]
        public void Spreader_WithoutHaul_PlacesNothing_AndChangesNothing()
        {
            var w = new MineWorld();
            var r = w.SpreaderRun(5);
            Assert.Equal(0, r.Placed);
            Assert.Contains("not enough hauled material", r.Stopped);
            Assert.Null(w.Spoil);
            Assert.Equal(0, w.HeapsPlaced);
        }

        [Fact]
        public void Spreader_StopsWhenTheDumpFieldIsFull()
        {
            var w = new MineWorld();
            w.Pending = 1e6;
            var r = w.SpreaderRun(1000);
            Assert.Equal(MineWorld.DumpColumns * MineWorld.DumpRows, r.Placed);
            Assert.Equal("the dump field is full", r.Stopped);
            Assert.Equal(0, w.SpreaderRun(1).Placed);
            Assert.Equal(0, w.Failed);
        }

        [Fact]
        public void Spreader_IsDeterministic()
        {
            MineWorld a = WorldWithHaul(6), b = WorldWithHaul(6);
            a.SpreaderRun(1000); b.SpreaderRun(1000);
            Assert.Equal(a.Hash(), b.Hash());
        }

        static BenchPlan LShape(int benches = 3) => new BenchPlan {
            Benches = benches,
            Outline = new List<Vector2d> { new Vector2d(4, 4), new Vector2d(30, 4), new Vector2d(30, 20), new Vector2d(20, 20), new Vector2d(20, 30), new Vector2d(4, 30) },
        };

        [Theory]
        [InlineData("rectangle", 1)] [InlineData("rectangle", 2)] [InlineData("rectangle", 3)] [InlineData("rectangle", 4)]
        [InlineData("l-shape", 1)] [InlineData("l-shape", 2)] [InlineData("l-shape", 3)]
        [InlineData("pentagon", 1)] [InlineData("pentagon", 2)]
        public void PagePlans_OfThePresetOutlines_FitTheField_AndAreApplied(string outline, int benches)
        {
            // the page default is the L shape with 3 benches: its cutters (floor outline moved out by batter x height = 2.25) must stay inside the 32 by 32 field.
            // With the old L outline (reaching 30) bench 1 reached 32.25 and every L-shape plan on the page was refused ("bench 1 leaves the 32 by 32 field"),
            // which kept the Pages browser check red (it plans the L shape).
            BenchPlan plan = BenchPlan.ForPage(outline, benches);
            MineWorld w = MineWorld.CreatePlannedPit(plan, out string err);
            Assert.True(w != null, outline + " x " + benches + ": " + err);
            Assert.Equal("", err);
            for (int k = 0; k < benches; ++k) {
                AxisAlignedBox3d bb = plan.Cutter(k).GetBounds();
                Assert.True(bb.Min.x >= 0.5 && bb.Min.y >= 0.5 && bb.Max.x <= 31.5 && bb.Max.y <= 31.5, $"bench {k + 1} of {outline}");
            }
        }

        [Fact]
        public void BenchPlan_OffsetOfARectangle_MovesEveryEdge_AndTheAreaFollowsTheClosedForm()
        {
            var rect = new List<Vector2d> { new Vector2d(2, 3), new Vector2d(10, 3), new Vector2d(10, 7), new Vector2d(2, 7) };
            var o = BenchPlan.Offset(rect, 0.5);
            Assert.Equal(new[] { new Vector2d(1.5, 2.5), new Vector2d(10.5, 2.5), new Vector2d(10.5, 7.5), new Vector2d(1.5, 7.5) }, o);
            var l = LShape().Outline;                                          // a polygon with a reflex corner
            foreach (double d in new[] { -1.0, 0.25, 1.5 })
                Assert.Equal(BenchPlan.OffsetArea(l, d), BenchPlan.SignedArea(BenchPlan.Offset(l, d)), 9);
        }

        [Fact]
        public void BenchPlan_WithObliqueCorners_FollowsTheClosedForms()
        {
            // a pentagon with acute, obtuse and reflex corners: the miter length depends on the corner angle
            var plan = new BenchPlan { Benches = 2, Outline = new List<Vector2d> { new Vector2d(6, 6), new Vector2d(26, 8), new Vector2d(18, 16), new Vector2d(26, 26), new Vector2d(8, 24) } };
            Assert.True(plan.Build());
            foreach (double d in new[] { -1.0, 0.5, 1.5 })
                Assert.Equal(BenchPlan.OffsetArea(plan.Outline, d), BenchPlan.SignedArea(BenchPlan.Offset(plan.Outline, d)), 9);
            for (int k = 0; k < 2; ++k) {
                DMesh3 c = plan.Cutter(k);
                Assert.True(MeshCheck.Of(c, false).Closed);
                Assert.Equal(plan.CutterVolume(k), Shapes.Volume(c), 8);
            }
        }

        [Fact]
        public void BenchPlan_RefusesBadOutlines_AndOutlinesTooSmallForTheBenches()
        {
            var bow = new BenchPlan { Outline = new List<Vector2d> { new Vector2d(0, 0), new Vector2d(8, 8), new Vector2d(8, 0), new Vector2d(0, 8) } };
            Assert.False(bow.Build());
            Assert.Contains("simple", bow.Error);
            var touch = new BenchPlan { Benches = 1, Outline = new List<Vector2d> { new Vector2d(0, 0), new Vector2d(8, 0), new Vector2d(8, 8), new Vector2d(4, 0), new Vector2d(0, 8) } };
            Assert.False(touch.Build());
            var thin = new BenchPlan { Benches = 2, Outline = new List<Vector2d> { new Vector2d(10, 10), new Vector2d(16, 10), new Vector2d(16, 30), new Vector2d(10, 30) } };   // the second bench has no width left (inset 3 on both sides)
            Assert.False(thin.Build());
            Assert.Contains("does not fit", thin.Error);
            var small = LShape(10);
            Assert.False(small.Build());
            Assert.Contains("does not fit", small.Error);
            Assert.Empty(small.Floors);
            var cw = LShape(2);
            cw.Outline.Reverse();                                              // clockwise input is accepted
            Assert.True(cw.Build());
            Assert.True(BenchPlan.SignedArea(cw.Floors[0]) > 0);
        }

        [Fact]
        public void BenchPlan_RefusesAnOutlineWhoseTopWouldFoldOver_RepeatedVerticesAndSpikes()
        {
            // a U shape with a slot 2 wide: the batter (0.5 per unit over 3 units) moves each slot wall 1.5 outwards, so the slot closes at the top
            var u = new BenchPlan { Benches = 1, Outline = new List<Vector2d> { new Vector2d(4, 4), new Vector2d(24, 4), new Vector2d(24, 24), new Vector2d(15, 24), new Vector2d(15, 12), new Vector2d(13, 12), new Vector2d(13, 24), new Vector2d(4, 24) } };
            Assert.False(u.Build());
            Assert.Contains("run into each other", u.Error);
            Assert.Empty(u.Floors);
            u.Outline[3] = new Vector2d(18, 24); u.Outline[4] = new Vector2d(18, 12); u.Outline[5] = new Vector2d(10, 12); u.Outline[6] = new Vector2d(10, 24);      // the same U with a slot 8 wide is fine
            Assert.True(u.Build(), u.Error);
            Assert.True(MeshCheck.Of(u.Cutter(0), false).Closed);
            var dup = new BenchPlan { Benches = 1, Outline = new List<Vector2d> { new Vector2d(4, 4), new Vector2d(20, 4), new Vector2d(20, 4), new Vector2d(20, 20), new Vector2d(4, 20) } };
            Assert.False(dup.Build());                                                    // a repeated vertex
            Assert.Contains("not a simple polygon", dup.Error);
            Assert.Null(BenchPlan.Offset(dup.Outline, 1));                                // and the offset refuses it too
            var spike = new BenchPlan { Benches = 1, Outline = new List<Vector2d> { new Vector2d(4, 4), new Vector2d(24, 4), new Vector2d(24, 20), new Vector2d(14.02, 20), new Vector2d(14, 30), new Vector2d(13.98, 20), new Vector2d(4, 20) } };
            Assert.True(BenchPlan.IsSimple(spike.Outline));
            Assert.Null(BenchPlan.Offset(spike.Outline, 1));                              // the miter at the tip is unbounded
            Assert.False(spike.Build());
            Assert.Contains("spike", spike.Error);
        }

        [Fact]
        public void BenchPlan_Cutters_AreClosedSolids_OfTheClosedFormVolume()
        {
            BenchPlan plan = LShape(3);
            Assert.True(plan.Build());
            Assert.Equal(3, plan.Floors.Count);
            for (int k = 0; k < 3; ++k) {
                DMesh3 c = plan.Cutter(k);
                MeshCheck chk = MeshCheck.Of(c, false);
                Assert.True(chk.Closed && chk.WindingClosed && chk.Manifold && chk.Finite);
                Assert.Equal(plan.CutterVolume(k), Shapes.Volume(c), 8);
                Assert.Equal(plan.FloorZ(k), c.GetBounds().Min.z);
                Assert.Equal(plan.Top, c.GetBounds().Max.z);
            }
            Assert.True(BenchPlan.SignedArea(plan.Floors[1]) < BenchPlan.SignedArea(plan.Floors[0]));
        }

        [Fact]
        public void BenchPlan_OfARectangle_GivesTheBenchesOfTheFixedPit()
        {
            var plan = new BenchPlan { Benches = 4, Outline = new List<Vector2d> { new Vector2d(4, 4), new Vector2d(28, 4), new Vector2d(28, 28), new Vector2d(4, 28) } };
            Assert.True(plan.Build());
            for (int k = 0; k < 4; ++k) {
                // the same rectangle as CreatePit's BenchCutter would take for floor k, inset by 3 per bench (berm 2 + batter 0.5 * height 2)
                double inset = 3 * k;
                DMesh3 fixedBench = MineWorld.BenchCutter(4 + inset, 4 + inset, 28 - inset, 28 - inset, plan.FloorZ(k), 11, 0.5);
                DMesh3 planned = plan.Cutter(k);
                Assert.Equal(Shapes.Volume(fixedBench), Shapes.Volume(planned), 9);
                Assert.Equal(fixedBench.GetBounds().Min, planned.GetBounds().Min);
                Assert.Equal(fixedBench.GetBounds().Max, planned.GetBounds().Max);
            }
        }

        [Fact]
        public void PlannedPit_RemovesTheVolumeOfTheUnionOfTheCutters_AndTheMineStaysSound()
        {
            BenchPlan plan = LShape(3);
            MineWorld w = MineWorld.CreatePlannedPit(plan, out string err);
            Assert.NotNull(w);
            Assert.Equal("", err);
            double before = w.Layers.Sum(l => l.World.Chunks.Sum(c => Shapes.Volume(c)));
            // the cutters were applied before the balance start, so rebuild the plain mine for the removed volume
            var plain = new MineWorld(32, 32, 2, 8, 4);
            double full = plain.Layers.Sum(l => l.InitialVolume);
            DMesh3 union = plan.Cutter(0);
            for (int k = 1; k < 3; ++k) {
                var u = new ExactMeshBoolean(union, plan.Cutter(k), ExactMeshBoolean.Operations.Union);
                Assert.True(u.Compute());
                union = u.Result;
            }
            var box = Shapes.Box(new Vector3d(16, 16, 5), new Vector3d(16, 16, 5), 2);
            var inter = new ExactMeshBoolean(union, box, ExactMeshBoolean.Operations.Intersection);
            Assert.True(inter.Compute());
            Assert.Equal(Shapes.Volume(inter.Result), full - before, 8);
            foreach (MineLayer l in w.Layers) foreach (DMesh3 c in l.World.Chunks) if (c.TriangleCount > 0) Assert.True(MeshCheck.Of(c, false).Closed);
            Assert.Equal(0, w.Failed);
            Assert.True(Math.Abs(w.OverburdenResidual()) < 1e-9);
            var r = w.Cut(new Vector3d(10, 10, 6), new Vector3d(1, 0, 0), new CutParams(), true);   // the planned pit can be mined on
            Assert.True(r.Ok && r.Sound);
        }

        [Theory]
        [InlineData(1, 8, 20, 20, "x min")]       // the top outline (floor outline plus 1.5) leaves the field on one side only
        [InlineData(8, 1, 20, 20, "y min")]
        [InlineData(8, 8, 31, 20, "x max")]
        [InlineData(8, 8, 20, 31, "y max")]
        public void PlannedPit_RefusesAPlanOutsideTheField_OnEverySide(double x0, double y0, double x1, double y1, string side)
        {
            var plan = new BenchPlan { Benches = 1, Outline = new List<Vector2d> { new Vector2d(x0, y0), new Vector2d(x1, y0), new Vector2d(x1, y1), new Vector2d(x0, y1) } };
            Assert.Null(MineWorld.CreatePlannedPit(plan, out string err));
            Assert.Contains("leaves the 32 by 32 field", err);
        }

        [Fact]
        public void BenchPlan_ScalingThePlanByTwo_ScalesTheCutterBitForBit()
        {
            BenchPlan a = LShape(3), b = LShape(3);
            for (int i = 0; i < b.Outline.Count; ++i) b.Outline[i] *= 2;
            b.FloorTop *= 2; b.BenchHeight *= 2; b.Top *= 2; b.Berm *= 2;
            Assert.True(a.Build()); Assert.True(b.Build());
            for (int k = 0; k < 3; ++k) {
                DMesh3 ca = a.Cutter(k), cb = b.Cutter(k);
                Assert.Equal(ca.VertexCount, cb.VertexCount);
                for (int v = 0; v < ca.VertexCount; ++v) Assert.Equal(ca.GetVertex(v) * 2, cb.GetVertex(v));
                Assert.Equal(ca.TriangleCount, cb.TriangleCount);
            }
        }

        [Fact]
        public void HambachScenario_BuildsAPitAtItsOwnScale_AndRemovesTheVolumeOfItsBenches()
        {
            MineWorld w = HambachScenario.Create(out string err);
            Assert.True(w != null, err);
            Assert.Equal("", err);
            Assert.Equal(25.0, w.Metres);
            Assert.Equal(15625.0, w.M3Per);                                      // 1 unit = 25 m
            Assert.Equal(10.0, MineWorld.UnitMetres);                            // the default scale of the other mines is untouched
            BenchPlan plan = HambachScenario.Plan();
            Assert.True(plan.Build());
            Assert.Equal(4, plan.Floors.Count);
            Assert.Equal(3.5, plan.FloorZ(3));                                   // the last floor stays 1.5 units (37.5 m) above the seam: the seam is for the player to open
            var plain = new MineWorld(32, 32, 2, 8, 4);
            double full = plain.Layers.Sum(l => l.InitialVolume), left = w.Layers.Sum(l => l.World.Chunks.Sum(c => Shapes.Volume(c)));
            DMesh3 union = plan.Cutter(0);
            for (int k = 1; k < 4; ++k) {
                var u = new ExactMeshBoolean(union, plan.Cutter(k), ExactMeshBoolean.Operations.Union);
                Assert.True(u.Compute());
                union = u.Result;
            }
            var inter = new ExactMeshBoolean(union, Shapes.Box(new Vector3d(16, 16, 5), new Vector3d(16, 16, 5), 2), ExactMeshBoolean.Operations.Intersection);
            Assert.True(inter.Compute());
            Assert.Equal(Shapes.Volume(inter.Result), full - left, 7);
            Assert.True(full - left > 100, "the pit is a real hole");
            foreach (MineLayer l in w.Layers) foreach (DMesh3 c in l.World.Chunks) if (c.TriangleCount > 0) Assert.True(MeshCheck.Of(c, false).Closed);
            Assert.Equal(0, w.Failed);
        }

        [Fact]
        public void HambachScenario_KeepsRealProportions_ExcavatorFitsOnTheBerms()
        {
            BenchPlan plan = HambachScenario.Plan();
            double m = HambachScenario.UnitMetres;
            ExcavatorSpec x = ExcavatorSpec.Bagger288;
            Assert.True(plan.BenchHeight * m <= 40, "a single slope of the Rhenish pits is at most 40 m high");
            Assert.True(plan.BenchHeight * m <= x.MaxBench, "the machine can work the bench");
            Assert.True(plan.Berm * m >= x.MinBerm, "the machine's 46 m chassis must fit on a berm");
            Assert.True(plan.Berm * m <= 2 * x.Width, "and a berm is not an arbitrary plain");
            CutParams c = HambachScenario.Cut();
            Assert.Equal(plan.BenchHeight, c.Height);                            // one cut takes one bench
            Assert.True(x.Length / m < 10, "the machine is 220 m long: 8.8 units, not a third of the field");
            Assert.True(plan.Build());
            for (int k = 0; k < plan.Benches; ++k) {
                AxisAlignedBox3d bb = plan.Cutter(k).GetBounds();
                Assert.True(bb.Min.x >= 0.5 && bb.Min.y >= 0.5 && bb.Max.x <= 31.5 && bb.Max.y <= 31.5, $"bench {k + 1} inside the field");
            }
            var f = plan.Floors[plan.Benches - 1];
            double minX = f.Min(v => v.x), maxX = f.Max(v => v.x), minY = f.Min(v => v.y), maxY = f.Max(v => v.y);
            Assert.True(Math.Min(maxX - minX, maxY - minY) * m >= 2 * x.Width, "the last floor holds the machine with room to turn");
        }

        [Fact]
        public void ExcavatorSpec_DerivesTheCutFromTheMachine()
        {
            double m = HambachScenario.UnitMetres;
            foreach (ExcavatorSpec x in ExcavatorSpec.Presets) {
                CutParams c = x.ToCutParams(m);
                double tol = m / 16 + 1e-9;                                      // radii are snapped to 1/16 unit
                Assert.InRange((c.Inner + c.Outer) / 2 * m, x.Reach - tol, x.Reach + tol);          // the wheel centre is the middle of the sweep
                Assert.InRange((c.Outer - c.Inner) * m, x.Wheel - tol, x.Wheel + tol);              // a pass is one wheel diameter deep
                Assert.InRange(c.Height * m, x.MaxBench - tol, x.MaxBench + tol);                   // and as high as the machine's bench
                Assert.True(x.Reach > x.Wheel / 2 && x.Reach < x.Length / 2, x.Name);
                Assert.True(x.Wheel < x.Width, x.Name);
                Assert.True(x.Source.Contains("published") && x.Source.Contains("assumed"), "each preset says what is published and what is assumed");
            }
            // the assumption factors are pinned: a working bench of 1.8 wheel diameters (38.88 m for the 288) and a berm of 1.1 chassis widths (50.6 m)
            Assert.Equal(38.88, ExcavatorSpec.Bagger288.MaxBench, 9);
            Assert.Equal(50.6, ExcavatorSpec.Bagger288.MinBerm, 9);
            Assert.Equal(21.6 * 1.8, ExcavatorSpec.Bagger288.MaxBench, 9);
            Assert.Equal(21.6, ExcavatorSpec.Bagger288.Wheel);                   // the text of the source (the infobox says 21 m)
            // a smaller bench caps the height, a larger one is capped at what the machine can work
            ExcavatorSpec b = ExcavatorSpec.Bagger288;
            Assert.Equal(1.5, b.ToCutParams(25, 37.5).Height);
            Assert.Equal(b.ToCutParams(25).Height, b.ToCutParams(25, 500).Height);
            // a bigger machine removes more per pass: the exact volume of the cutter in open ground (a flat block) grows with the preset
            double Vol(ExcavatorSpec x) { MineWorld w = new MineWorld(32, 32, 2, 8, 4, m); CutParams c = x.ToCutParams(m); w.Cut(new Vector3d(16, 16, 6), new Vector3d(1, 0, 0), c, false); return w.OverburdenRemoved + w.CoalRemoved; }
            Assert.True(Vol(ExcavatorSpec.Bagger288) > Vol(ExcavatorSpec.Class1950s));
        }

        [Fact]
        public void PlanStand_IsThePoseOfTheCut_AndTheMachineFacesItsWork()
        {
            var w = new MineWorld(24, 24, 2, 8, 4);
            var p = new CutParams();
            var target = new Vector3d(12.3, 11.9, 9.4);
            var dir = new Vector3d(0.3, 1, 0);
            var st = MineWorld.PlanStand(target, dir, p);
            w.Cut(target, dir, p, false);
            Assert.Equal(st.pivot, w.LastPivot);
            Assert.Equal(st.heading, w.LastHeading);
            Assert.Equal(st.z, w.LastZ);
            Assert.Equal(st.z, st.zTop - p.Height);
            // the pivot is one middle radius behind the pick, along the heading
            Vector2d h = Shapes.Circle(st.heading / 64.0);
            Assert.Equal(GameWorld.Snap(target.x), st.pivot.x + 4 * h.x, 12);
            Assert.Equal(GameWorld.Snap(target.y), st.pivot.y + 4 * h.y, 12);
            // facing: from the machine to the pick, not along the camera: the camera looking west still makes the machine face the pick (east of it)
            w.LastPivot = new Vector3d(2, 2, 8);
            Vector3d face = w.FaceDirection(new Vector3d(14, 2, 9), new Vector3d(-1, 0, 0));
            Assert.Equal(12.0, face.x); Assert.Equal(0.0, face.y);
            Assert.Equal(0, MineWorld.HeadingIndex(face));                       // east; the camera's -x would be 32
            // a pick at the machine's own feet: the view direction decides
            Assert.Equal(new Vector3d(0, 1, 0), w.FaceDirection(new Vector3d(2, 2, 9), new Vector3d(0, 1, 0)));
        }

        [Fact]
        public void Scale_OfAMine_ChangesTheReportedVolumesOnly()
        {
            var a = new MineWorld(24, 24, 2, 8, 4);
            var b = new MineWorld(24, 24, 2, 8, 4, 20);
            Assert.Equal(a.Hash(), b.Hash());                                    // the geometry is in units
            a.Cut(new Vector3d(12, 12, 9.5), new Vector3d(1, 0, 0), new CutParams(), false);
            b.Cut(new Vector3d(12, 12, 9.5), new Vector3d(1, 0, 0), new CutParams(), false);
            Assert.Equal(a.Hash(), b.Hash());
            Assert.Equal(a.OverburdenRemoved, b.OverburdenRemoved);
            Assert.Equal(a.M3Per * 8, b.M3Per);
            var r10 = new MineWorld(24, 24, 2, 8, 4).Dump(new Vector3d(4, 4, 10), 2, 1, 1.5);
            var r20 = new MineWorld(24, 24, 2, 8, 4, 20).Dump(new Vector3d(4, 4, 10), 2, 1, 1.5);
            double Need(string st) { var m = System.Text.RegularExpressions.Regex.Match(st, @"heap needs ([\d,]+) m3"); return double.Parse(m.Groups[1].Value.Replace(",", ""), System.Globalization.CultureInfo.InvariantCulture); }
            Assert.Equal(8.0, Need(r20.status) / Need(r10.status), 2);           // the same heap, reported in m3 of the larger unit
        }

        // a pit of one bench with a 16 by 16 floor at height z0 and walls leaning out by 0.5 per unit of height: the void below level h is the integral of (16 + (z - z0))^2
        static MineWorld OneBenchPit(double floorZ) =>
            MineWorld.CreatePlannedPit(new BenchPlan { Benches = 1, FloorTop = floorZ, Outline = new List<Vector2d> { new Vector2d(8, 8), new Vector2d(24, 8), new Vector2d(24, 24), new Vector2d(8, 24) } }, out _);
        static double PitVoid(double floorZ, double h) { double u = Math.Max(0, h - floorZ); return (Math.Pow(16 + u, 3) - 16 * 16 * 16) / 3; }

        [Theory]
        [InlineData(4.0, 3.0)]        // below the floor: no water
        [InlineData(4.0, 4.0)]
        [InlineData(4.0, 5.5)]
        [InlineData(4.0, 6.0)]        // exactly on a chunk plane of the overburden
        [InlineData(4.0, 6.0625)]
        [InlineData(4.0, 7.25)]
        [InlineData(4.0, 10.0)]       // up to the rim of the world
        [InlineData(1.0, 1.5)]        // a floor in the coal seam: both layers hold water
        [InlineData(1.0, 2.0)]        // the layer boundary
        [InlineData(1.0, 3.25)]
        [InlineData(1.0, 10.0)]
        public void Lake_HoldsTheExactVoidBelowTheLevel_AndItsSurfaceIsTheSectionOfThePit(double floorZ, double h)
        {
            MineWorld w = OneBenchPit(floorZ);
            Assert.NotNull(w);
            MineWorld.LakeResult r = w.Lake(h);
            Assert.True(r.Ok, r.Status);
            Assert.Equal(PitVoid(floorZ, h), r.Volume, 8);
            double side = 16 + Math.Max(0, h - floorZ);
            Assert.Equal(h > floorZ ? side * side : 0.0, r.SurfaceArea, 8);
            if (h > floorZ) {
                Assert.NotNull(r.Surface);
                double area = 0;
                for (int t = 0; t < r.Surface.indices.Length; t += 3) {
                    var p = new Vector3d[3];
                    for (int c = 0; c < 3; ++c) { int v = r.Surface.indices[t + c]; p[c] = new Vector3d(r.Surface.positions[3 * v], r.Surface.positions[3 * v + 1], r.Surface.positions[3 * v + 2]); Assert.Equal((float)h, (float)p[c].z); }
                    area += (p[1] - p[0]).Cross(p[2] - p[0]).z / 2;
                }
                Assert.Equal(side * side, area, 3);                              // float positions: the sum of the drawn triangles
            } else Assert.Null(r.Surface);
        }

        [Fact]
        public void Lake_OfAnUntouchedWorld_IsEmpty_AndTheLevelForAVolumeIsMonotone()
        {
            Assert.Equal(0.0, new MineWorld().Lake(7).Volume, 12);
            MineWorld w = OneBenchPit(4);
            double v1 = w.Lake(5, false).Volume, v2 = w.Lake(6.5, false).Volume, v3 = w.Lake(9, false).Volume;
            Assert.True(v1 < v2 && v2 < v3);
            double target = PitVoid(4, 5.5), res = 1.0 / 256;
            double level = w.LevelForVolume(target, res);
            Assert.InRange(level, 5.5 - res, 5.5 + res);
            Assert.True(w.Lake(level, false).Volume >= target);
            Assert.True(w.Lake(level - res, false).Volume < target);
            Assert.Equal(w.TopZ, w.LevelForVolume(1e9));                          // more water than the pit holds: to the rim
        }

        [Fact]
        public void Lake_AfterACut_HoldsTheCutsVoidAndTheMassBalanceStillCloses()
        {
            var w = new MineWorld();
            w.Cut(new Vector3d(12, 12, 6), new Vector3d(1, 0, 0), new CutParams(), false);
            double removedBelow = w.Lake(10, false).Volume;                        // the void below the top = everything the cut removed
            Assert.Equal(w.OverburdenRemoved + w.CoalRemoved, removedBelow, 8);
            Assert.True(Math.Abs(w.OverburdenResidual()) < 1e-9);
        }

        [Fact]
        public void Cuts_WithNonDyadicCutters_LeaveEveryChunkPlaneVertexExactlyOnItsPlane()
        {
            // the seam hiding (ChunkedWorld.VisibleTriangles) compares plane coordinates exactly: a vertex that the Booleans leave a few ulps off a chunk plane would draw
            // interface faces between solid chunks. The exact Boolean rounds an implicit point on an axis-parallel plane to that plane's coordinate, so none is off:
            // checked on bucket-wheel cuts with arbitrary headings (exact rational circle points, not dyadic), shears and a pit
            MineWorld w = MineWorld.CreatePit();
            var cp = new CutParams { Shear = 0.5 };
            w.Cut(new Vector3d(16, 5.496615921399451, 7.842385563425473), new Vector3d(0, 0.6155828413644737, -0.7880721828726357), cp, false);
            w.Cut(new Vector3d(14.8, 8.43, 5.85), new Vector3d(-0.06357319694897268, 0.6586481177292746, -0.7497606989175752), cp, false);
            w.Cut(new Vector3d(12.3, 12.7, 7.2), new Vector3d(0.9, 0.3, 0), new CutParams { Shear = 0.25 }, false);
            int onPlane = 0;
            foreach (MineLayer l in w.Layers) {
                ChunkedWorld cw = l.World;
                foreach (DMesh3 m in cw.Chunks) foreach (int tid in m.TriangleIndices()) {
                    Index3i t = m.GetTriangle(tid);
                    var v = new[] { m.GetVertex(t.a), m.GetVertex(t.b), m.GetVertex(t.c) };
                    for (int axis = 0; axis < 3; ++axis) {
                        double step = axis == 0 ? cw.Cx : axis == 1 ? cw.Cy : cw.Cz;
                        double c = Math.Round(v[0][axis] / step) * step;
                        double d = Math.Max(Math.Abs(v[0][axis] - c), Math.Max(Math.Abs(v[1][axis] - c), Math.Abs(v[2][axis] - c)));
                        Assert.True(d == 0 || d >= 1e-5, $"a triangle {d:E2} off a chunk plane");        // a face lies on its plane or is nowhere near one
                        if (d == 0) ++onPlane;
                    }
                }
            }
            Assert.True(onPlane > 1000, "the check looked at faces on chunk planes");
        }

        [Fact]
        public void SeedPit_OfSeed42_IsPinnedToTheBitsOfTheBrowserCheck()
        {
            // the same line as `DigSpikeNative seedpit '{"Seed":42}'` and the browser (e2e/mine-game.mjs): the seed mixing, the warm-up and every
            // later step of the generator, the planner and the exact cuts change this hash
            Assert.Equal("seedpit seed=42 corners=10 benches=2 failed=0 out=4ef3882260463026", MineScript.RunSeed("{\"Seed\":42}"));
            Assert.NotEqual(MineScript.RunSeed("{\"Seed\":42}"), MineScript.RunSeed("{\"Seed\":43}"));
        }

        [Fact]
        public void BenchPlan_FromSeed_AlwaysBuilds_IsDeterministic_AndVaries()
        {
            var shapes = new HashSet<string>(); var corners = new HashSet<int>(); var bench = new HashSet<int>();
            double rMin = 99, rMax = 0;
            for (uint seed = 1; seed <= 60; ++seed) {
                BenchPlan a = BenchPlan.FromSeed(seed), b = BenchPlan.FromSeed(seed);
                Assert.True(a.Build(), $"seed {seed}: {a.Error}");
                Assert.InRange(a.Benches, 2, 3);
                Assert.InRange(a.Outline.Count, 7, 10);
                Assert.Equal(a.Outline, b.Outline);                                 // the same seed, the same plan
                Assert.Equal(a.Benches, b.Benches);
                foreach (Vector2d v in a.Outline) { Assert.Equal(v.x, Math.Round(v.x * 16) / 16); Assert.InRange(v.x, 2, 30); Assert.InRange(v.y, 2, 30); }
                corners.Add(a.Outline.Count); bench.Add(a.Benches);
                foreach (Vector2d v in a.Outline) { double r = Math.Sqrt((v.x - 16) * (v.x - 16) + (v.y - 16) * (v.y - 16)); rMin = Math.Min(rMin, r); rMax = Math.Max(rMax, r); }
                shapes.Add(string.Join(";", a.Outline.Select(v => $"{v.x},{v.y}")) + "|" + a.Benches);
            }
            Assert.True(shapes.Count >= 55, "the seeds give different pits");
            Assert.Equal(new[] { 7, 8, 9, 10 }, corners.OrderBy(x => x).ToArray());
            Assert.Equal(new[] { 2, 3 }, bench.OrderBy(x => x).ToArray());
            Assert.InRange(rMin, 9.9, 10.5);                                       // the radii use their whole range 10 .. 13
            Assert.InRange(rMax, 12.5, 13.1);
        }

        [Theory]
        [InlineData(1u)]
        [InlineData(7u)]
        [InlineData(42u)]
        public void PlannedPit_OfASeed_IsSound_AndTheSameSeedGivesTheSameBits(uint seed)
        {
            MineWorld a = MineWorld.CreatePlannedPit(BenchPlan.FromSeed(seed), out string err), b = MineWorld.CreatePlannedPit(BenchPlan.FromSeed(seed), out _);
            Assert.True(a != null, err);
            Assert.Equal(a.Hash(), b.Hash());
            Assert.Equal(0, a.Failed);
            foreach (MineLayer l in a.Layers) foreach (DMesh3 c in l.World.Chunks) if (c.TriangleCount > 0) Assert.True(MeshCheck.Of(c, false).Closed);
            Assert.True(a.Layers.Sum(l => l.InitialVolume) < new MineWorld(32, 32, 2, 8, 4).Layers.Sum(l => l.InitialVolume) - 50, "the pit removed ground");
            Assert.NotEqual(a.Hash(), MineWorld.CreatePlannedPit(BenchPlan.FromSeed(seed + 1), out _).Hash());
        }

        [Fact]
        public void Frustum_HasTheClosedFormVolume()
        {
            DMesh3 f = MineWorld.Frustum(1, 2, 3, 2, 1, 1.5, 12);
            MeshCheck chk = MeshCheck.Of(f, false);
            Assert.True(chk.Closed && chk.Manifold);
            double ab = 12 * 0.5 * 2 * 2 * Math.Sin(2 * Math.PI / 12), at = 12 * 0.5 * 1 * 1 * Math.Sin(2 * Math.PI / 12);   // the 12-gon areas (rational circle points are not uniform: loose bound)
            double expect = 1.5 / 3 * (ab + at + Math.Sqrt(ab * at));
            Assert.InRange(Shapes.Volume(f), expect * 0.9, expect * 1.1);
            Assert.Equal(3.0, f.GetBounds().Min.z);
            Assert.Equal(4.5, f.GetBounds().Max.z);
        }

        [Fact]
        public void ScriptedMine_IsSound_AndPinnedToTheBrowserCheck()
        {
            string line = MineScript.Run("{\"Cuts\":8}");
            Assert.Contains("failed=0 unsound=0", line);
            Assert.Contains("refused=0", line);
            Assert.Contains("chain=8e30cd085f0641a8 out=e2022ee4316ac626", line);            // pinned in demos/G3Demos/e2e/mine-game.mjs
            string again = MineScript.Run("{\"Cuts\":8}");
            Assert.Equal(line.Substring(line.IndexOf("overburden=")), again.Substring(again.IndexOf("overburden=")));      // the volumes, residuals and hashes (the timing before them differs)
        }

        [Fact]
        public void BenchCutter_IsAClosedSolid_WithBatteredWalls()
        {
            DMesh3 b = MineWorld.BenchCutter(0, 0, 10, 10, 0, 2, 0.5);
            Assert.True(MeshCheck.Of(b, false).Closed);
            Assert.Equal((12.0 * 12 * 12 - 10.0 * 10 * 10) / 3, Shapes.Volume(b), 9);        // the width grows from 10 to 12 over the height
            AxisAlignedBox3d bb = b.GetBounds();
            Assert.Equal(-1.0, bb.Min.x);
            Assert.Equal(11.0, bb.Max.y);
        }

        [Fact]
        public void Pit_TakesOutTheBenchVolume_AndExposesTheCoalSeam()
        {
            MineWorld w = MineWorld.CreatePit();
            MineLayer ob = w.Layers[0], coal = w.Layers[1];
            // levels of the benches: half width h0 at the floor, growing by 0.5 per unit of height over 2 units: area (2 h)^2
            double expected = 0;
            foreach (double h0 in new[] { 12.0, 9.0, 6.0, 3.0 })
                expected += 4 * (Math.Pow(h0 + 1, 3) - Math.Pow(h0, 3)) / 1.5;
            Assert.Equal(32.0 * 32 * 8 - expected, w.VolumeNow(ob), 6);
            Assert.Equal(32.0 * 32 * 2, w.VolumeNow(coal), 9);                    // the last floor is the top of the seam: no coal removed
            Assert.Equal(w.VolumeNow(ob), ob.InitialVolume);                      // the balance starts from the pit
            Assert.Equal(0.0, w.Pending);
            Assert.Equal(0, w.Cuts);
            Assert.True(Math.Abs(w.OverburdenResidual()) < 1e-9, "residual");
            int empty = 0;
            foreach (MineLayer l in w.Layers)
                foreach (DMesh3 c in l.World.Chunks) {
                    if (c.TriangleCount == 0) { ++empty; continue; }                // a chunk the pit removed completely
                    MeshCheck chk = MeshCheck.Of(c, false);
                    Assert.True(chk.Closed && chk.WindingClosed && chk.Manifold && chk.Finite, $"closed {chk.Closed} winding {chk.WindingClosed} manifold {chk.Manifold} finite {chk.Finite} boundary {chk.BoundaryEdges}");
                }
            Assert.True(empty > 0, "the pit empties whole chunks");
        }

        [Fact]
        public void CutInThePit_ReachesTheCoal_WithAnExactVolumeCheck()
        {
            MineWorld w = MineWorld.CreatePit();
            // on the lowest floor (z = 2): the cutter spans [1.5, 3.5]... half in the coal below, the rest above it in the pit
            MineOutcome o = w.Cut(new Vector3d(16, 16, 1.5), new Vector3d(1, 0, 0), new CutParams { Height = 1.5 }, true);
            Assert.True(o.Ok && o.Sound, o.Status);
            Assert.True(o.Removed["coal"] > 1);
            Assert.True(o.VerifyResidual < 1e-9);
            Assert.True(w.CoalRemoved > 1);
            Assert.True(Math.Abs(w.OverburdenResidual()) < 1e-9);
        }

        [Fact]
        public void Render_PutsEachLayerInItsOwnFrame_AndColoursCoalBlack()
        {
            var w = new MineWorld();
            RenderMesh coal = w.Render(1, 0), ob = w.Render(0, 0);
            Assert.Equal(0.10f, coal.colors[0]);
            float maxCoalZ = Enumerable.Range(0, coal.positions.Length / 3).Max(i => coal.positions[3 * i + 2]);
            float minObZ = Enumerable.Range(0, ob.positions.Length / 3).Min(i => ob.positions[3 * i + 2]);
            Assert.Equal(2f, maxCoalZ);
            Assert.Equal(2f, minObZ);
        }

        // ---- sections ----

        [Fact]
        public void ClippedArea_ClipsATriangleToAZRange()
        {
            Assert.Equal(1.5, MineWorld.ClippedArea(0, 0, 2, 0, 0, 2, 0, 1), 12);
            Assert.Equal(0.5, MineWorld.ClippedArea(0, 0, 2, 0, 0, 2, 1, 2), 12);
            Assert.Equal(2.0, MineWorld.ClippedArea(0, 0, 2, 0, 0, 2, -1, 3), 12);
            Assert.Equal(0.0, MineWorld.ClippedArea(0, 0, 2, 0, 0, 2, 3, 4), 12);
        }

        [Theory]
        [InlineData(0, 10.0)]     // inside a chunk
        [InlineData(0, 12.0)]     // exactly on a chunk plane
        [InlineData(1, 6.5)]
        [InlineData(1, 8.0)]
        public void Section_OfAnUntouchedWorld_HasTheFullStrataArea(int axis, double p)
        {
            var w = new MineWorld();                                          // 24 x 24 units, strata over 10 units of height
            string before = w.Hash();
            MineWorld.SectionResult r = w.Section(axis, p);
            Assert.True(r.Ok, r.Status);
            Assert.Equal(before, w.Hash());                                   // the world is not changed
            Assert.Equal(24.0 * 10, r.Area, 9);
            for (int k = 0; k < MineWorld.Strata.Length; ++k)
                Assert.Equal(24.0 * (MineWorld.Strata[k].z1 - MineWorld.Strata[k].z0), r.BandArea[k], 9);
            Assert.NotEmpty(r.Chunks.Where(c => c.mesh != null));
        }

        [Fact]
        public void Section_DropsTheChunksBehindThePlane_AndKeepsTheOthers()
        {
            var w = new MineWorld();
            MineWorld.SectionResult r = w.Section(0, 12);                    // cells 0, 1, 2 along x lie behind the plane
            foreach (var (layer, chunk, mesh) in r.Chunks) {
                int cell = chunk % w.Layers[layer].World.Nx;
                if (cell < 3) Assert.Null(mesh); else Assert.NotNull(mesh);
            }
            MineWorld.SectionResult r2 = w.Section(0, 10);                   // the plane crosses cell 2
            Assert.All(r2.Chunks.Where(c => c.chunk % 6 == 2), c => Assert.NotNull(c.mesh));
            Assert.All(r2.Chunks.Where(c => c.chunk % 6 < 2), c => Assert.Null(c.mesh));
        }

        [Fact]
        public void Section_OfANonSquareWorld_StepsTheChunksAlongYByTheYGrid()
        {
            var w = new MineWorld(24, 16, 2, 8, 4);                          // 6 x 4 chunks: a wrong row/column mix-up shows
            Assert.NotEqual(w.Layers[0].World.Nx, w.Layers[0].World.Ny);
            MineWorld.SectionResult r = w.Section(1, 8);                     // rows 0 and 1 lie behind the plane, the plane is the start of row 2
            Assert.True(r.Ok, r.Status);
            Assert.Equal(24.0 * 10, r.Area, 9);
            foreach (var (layer, chunk, mesh) in r.Chunks) {
                ChunkedWorld cw = w.Layers[layer].World;
                int row = chunk / cw.Nx % cw.Ny;
                if (row < 2) Assert.Null(mesh); else Assert.NotNull(mesh);
            }
            MineWorld.SectionResult r2 = w.Section(1, 6);                    // inside row 1
            foreach (var (layer, chunk, mesh) in r2.Chunks) {
                ChunkedWorld cw = w.Layers[layer].World;
                int row = chunk / cw.Nx % cw.Ny;
                if (row < 1) Assert.Null(mesh); else Assert.NotNull(mesh);
            }
            Assert.Equal(24.0 * 10, r2.Area, 9);
        }

        [Fact]
        public void Section_OfACutWorld_KeepsTheHiddenFaceSetOfTheChunksBeyondThePlane()
        {
            var w = new MineWorld();
            w.Cut(new Vector3d(14, 12, 9.5), new Vector3d(1, 0, 0), new CutParams { Shear = 0.5 }, false);
            Assert.True(w.Layers[0].World.SeamTriangles() > 0);
            MineWorld.SectionResult r = w.Section(0, 8);                     // chunks of cell 2 and beyond (x >= 8) are not crossed
            int compared = 0;
            foreach (var (layer, chunk, mesh) in r.Chunks) {
                ChunkedWorld cw = w.Layers[layer].World;
                if (chunk % cw.Nx < 3) continue;                     // cell 2 starts on the plane: its face there is the cap, drawn on purpose
                RenderMesh plain = w.Render(layer, chunk);
                Assert.Equal(plain?.indices.Length ?? 0, mesh?.indices.Length ?? 0);   // the same faces stay hidden as in the plain view
                ++compared;
            }
            Assert.True(compared > 10);
        }

        [Fact]
        public void Section_OnAChunkPlane_DrawsTheCapOfTheChunkBesideIt()
        {
            var w = new MineWorld();
            MineWorld.SectionResult r = w.Section(0, 12);                    // cell 3 starts exactly at x = 12
            var (layer, chunk, mesh) = r.Chunks.First(c => c.layer == 0 && c.chunk == 3);
            // cap (2) + the outer face at y = 0 (2) + the outer bottom face (2); the faces towards chunks that are kept stay hidden
            Assert.Equal(6, mesh.indices.Length / 3);
            float minX = Enumerable.Range(0, mesh.positions.Length / 3).Min(i => mesh.positions[3 * i]);
            Assert.Equal(12f, minX);
        }

        [Fact]
        public void Dump_WhoseUnionFails_IsCountedAsFailed_AndChangesNothing()
        {
            var w = new MineWorld();
            w.Cut(new Vector3d(12, 12, 9.5), new Vector3d(1, 0, 0), new CutParams(), false);
            Assert.True(w.Dump(new Vector3d(4, 4, 10), 2, 1, 1.5).ok);
            w.Spoil.RemoveTriangle(0);                                       // the spoil is no longer a closed solid: the union refuses it
            double pending = w.Pending;
            int tris = w.Spoil.TriangleCount;
            var d = w.Dump(new Vector3d(5, 4, 10), 2, 1, 1.5);
            Assert.False(d.ok);
            Assert.Equal(1, w.Failed);
            Assert.Equal(1, w.Dumps);
            Assert.Equal(pending, w.Pending);
            Assert.Equal(tris, w.Spoil.TriangleCount);
        }

        static double PitWidthBand(double z0, double z1)
        {
            // the pit's width in y through its centre at height z: 2 * (h0 + 0.5 (z - floor)) on each bench (h0 12, 9, 6, 3, floors 8, 6, 4, 2)
            double area = 0;
            foreach (var (h0, floor) in new[] { (12.0, 8.0), (9.0, 6.0), (6.0, 4.0), (3.0, 2.0) }) {
                double a = Math.Max(z0, floor), b = Math.Min(z1, floor + 2);
                if (b <= a) continue;
                double wa = 2 * (h0 + 0.5 * (a - floor)), wb = 2 * (h0 + 0.5 * (b - floor));
                area += (wa + wb) / 2 * (b - a);
            }
            return area;
        }

        [Fact]
        public void Section_ThroughThePit_HasTheStrataAreaOfTheBenches()
        {
            MineWorld w = MineWorld.CreatePit();                             // 32 x 32, benches centred on x = y = 16
            MineWorld.SectionResult r = w.Section(0, 16);
            Assert.True(r.Ok, r.Status);
            Assert.Equal(32.0 * 10 - PitWidthBand(0, 10), r.Area, 7);
            for (int k = 0; k < MineWorld.Strata.Length; ++k) {
                var (name, z0, z1, _) = MineWorld.Strata[k];
                Assert.True(Math.Abs(r.BandArea[k] - (32.0 * (z1 - z0) - PitWidthBand(z0, z1))) < 1e-7, $"{name}: {r.BandArea[k]}");
            }
            Assert.Equal(64.0, r.BandArea[5], 9);                            // the seam is untouched
        }

        [Fact]
        public void Section_ClipsTheSpoil()
        {
            var w = new MineWorld();
            w.Cut(new Vector3d(12, 12, 9.5), new Vector3d(1, 0, 0), new CutParams(), false);
            Assert.True(w.Dump(new Vector3d(10, 10, 10), 3, 1, 2).ok);
            Assert.NotNull(w.Section(0, 10).Spoil);                           // the heap spans x = 7 .. 13: part of it is left
            Assert.Null(w.Section(0, 14).Spoil);                              // all of it is behind the plane
        }

        // ---- path mode ----

        static MineWorld PathPit() => HambachScenario.Create(out _);

        [Fact]
        public void PathNav_IsTheWalkableSurface_BenchesAreNotConnected_AndCoalUnderCoverIsNotSurface()
        {
            MineWorld w = PathPit();
            NavMesh nav = MinePath.BuildNav(w);
            Assert.True(nav.Floor.Count > 100);
            Assert.All(nav.Floor, t => { Vector3d n = (t.b - t.a).Cross(t.c - t.a); Assert.True(n.z > 0 && n.z / Math.Sqrt(n.Dot(n)) >= NavMesh.Cos30 - 1e-9); });
            // the surface levels of the pit: the ground (10), the four floors (8, 6.5, 5, 3.5); no face at the seam top (2) under the cover
            var levels = nav.Floor.Select(t => Math.Round((t.a.z + t.b.z + t.c.z) / 3, 3)).Distinct().OrderBy(z => z).ToList();
            Assert.Contains(10.0, levels); Assert.Contains(8.0, levels); Assert.Contains(3.5, levels);
            Assert.DoesNotContain(2.0, levels);
            // the first floor and the last floor are separate: there is no ramp, and a machine does not climb a wall
            MinePathPlan plan = MinePath.Plan(nav, new[] { new Vector3d(16, 16, 8), new Vector3d(16, 16, 3.5) }, 0.5);
            Assert.False(plan.Found);
            Assert.Contains("not connected", plan.Status);
            Assert.False(MinePath.Plan(nav, new[] { new Vector3d(16, 16, 3.5) }, 0.5).Found);
        }

        [Fact]
        public void PathPlan_FollowsTheRoute_OnOneFloor_WithOverlappingPasses()
        {
            MineWorld w = PathPit();
            NavMesh nav = MinePath.BuildNav(w);
            CutParams cp = HambachScenario.Cut();
            double spacing = MinePath.Spacing(cp);
            Assert.True(spacing < cp.Outer - cp.Inner && spacing > 0);                     // passes overlap
            MinePathPlan plan = MinePath.Plan(nav, new[] { new Vector3d(14, 16, 3.5), new Vector3d(19, 16, 3.5) }, spacing);
            Assert.True(plan.Found, plan.Status);
            Assert.True(plan.Targets.Count >= 4, $"{plan.Targets.Count} passes");
            Assert.Equal(plan.Targets.Count, plan.Directions.Count);
            Assert.All(plan.Targets, t => Assert.InRange(t.z, 3.49, 3.51));                // on the last floor
            for (int i = 1; i < plan.Targets.Count - 1; ++i) {
                double gap = TunnelSpline.Len(plan.Targets[i] - plan.Targets[i - 1]);
                Assert.InRange(gap, 0.5 * spacing, 1.5 * spacing);
            }
            Assert.True(plan.Directions[1].x > 0, "heading along the route (+x)");
            // the route starts and ends at the marked points (x, y), not at face centroids
            Assert.Equal(14.0, plan.Route[0].x, 9); Assert.Equal(16.0, plan.Route[0].y, 9);
            Assert.Equal(19.0, plan.Route[plan.Route.Count - 1].x, 9); Assert.Equal(16.0, plan.Route[plan.Route.Count - 1].y, 9);
            // the zigzag of the face centroids is smoothed: the heading turns by at most a quarter turn between consecutive passes, and the sideways drift stays small
            for (int i = 1; i < plan.Directions.Count; ++i) {
                Vector3d a = plan.Directions[i - 1], b = plan.Directions[i];
                double cos = (a.x * b.x + a.y * b.y) / Math.Sqrt((a.x * a.x + a.y * a.y) * (b.x * b.x + b.y * b.y));
                Assert.True(cos > 0.7, $"heading turns too sharply at pass {i}");
            }
            // a straight run between two points does not wander: the targets stay within one pass depth of the straight line
            Assert.All(plan.Targets, t => Assert.InRange(t.y, 16 - 0.5, 16 + 0.5));
            // the last pass is not a stub: it is at least half a spacing from the one before
            Assert.True(TunnelSpline.Len(plan.Targets[plan.Targets.Count - 1] - plan.Targets[plan.Targets.Count - 2]) >= 0.5 * spacing - 1e-9);
            Assert.Equal(19.0, plan.Targets[plan.Targets.Count - 1].x, 9);       // and the run ends at the second point
            Assert.InRange(plan.Length, 4.0, 7.0);
        }

        [Fact]
        public void PathPlan_RoundsTheCornersOfTheFaceCentroidRoute()
        {
            // a flat 12 x 12 grid of unit cells, two triangles each, with a wall of missing cells (x 5..6, y 0..8): the route must go round it
            var tris = new List<(Vector3d, Vector3d, Vector3d)>();
            for (int j = 0; j < 12; ++j)
                for (int i = 0; i < 12; ++i) {
                    if (i >= 5 && i <= 6 && j <= 8) continue;
                    var a = new Vector3d(i, j, 5); var b = new Vector3d(i + 1, j, 5); var c = new Vector3d(i + 1, j + 1, 5); var d = new Vector3d(i, j + 1, 5);
                    tris.Add((a, b, c)); tris.Add((a, c, d));
                }
            NavMesh nav = NavMesh.FromTriangles(tris);
            var from = new Vector3d(1.5, 1.5, 5); var to = new Vector3d(10.5, 1.5, 5);
            double MaxTurn(IList<Vector3d> p) {
                double t = 0;
                for (int i = 2; i < p.Count; ++i) {
                    Vector3d u = p[i - 1] - p[i - 2], v = p[i] - p[i - 1];
                    double lu = Math.Sqrt(u.x * u.x + u.y * u.y), lv = Math.Sqrt(v.x * v.x + v.y * v.y);
                    if (lu < 1e-9 || lv < 1e-9) continue;
                    t = Math.Max(t, Math.Acos(Math.Max(-1, Math.Min(1, (u.x * v.x + u.y * v.y) / (lu * lv)))));
                }
                return t;
            }
            List<Vector3d> raw = nav.FindPath(from, to, 0).Points;
            MinePathPlan plan = MinePath.Plan(nav, new[] { from, to }, 0.5);
            Assert.True(plan.Found, plan.Status);
            Assert.True(plan.Route.Max(p => p.y) > 8.5, "the route goes round the wall");
            Assert.True(MaxTurn(raw) > 0.7, $"the centroid route has sharp corners (max turn {MaxTurn(raw):F2} rad)");
            Assert.True(MaxTurn(plan.Targets) < 0.8 * MaxTurn(raw), $"the passes turn by at most {MaxTurn(plan.Targets):F2} rad against {MaxTurn(raw):F2} on the raw route");
        }

        [Fact]
        public void PathExecution_DigsTheRouteAway_WithExactBookkeeping_AndIsDeterministic()
        {
            ulong Run(out double removed, out double residual, out int passes)
            {
                MineWorld w = PathPit();
                NavMesh nav = MinePath.BuildNav(w);
                CutParams cp = HambachScenario.Cut();
                MinePathPlan plan = MinePath.Plan(nav, new[] { new Vector3d(13, 16, 3.5), new Vector3d(17, 16, 3.5) }, MinePath.Spacing(cp));
                Assert.True(plan.Found, plan.Status);
                passes = plan.Targets.Count;
                for (int i = 0; i < passes; ++i) {
                    MineOutcome o = w.Cut(plan.Targets[i], plan.Directions[i], cp, false);
                    Assert.True(o.Ok && o.Sound, o.Status);
                }
                removed = w.OverburdenRemoved + w.CoalRemoved;
                residual = w.OverburdenResidual();
                Assert.Equal(0, w.Failed);
                return w.Chain;
            }
            ulong c1 = Run(out double r1, out double res1, out int n1), c2 = Run(out double r2, out double res2, out int n2);
            Assert.Equal(c1, c2);
            Assert.Equal(r1, r2);
            Assert.True(r1 > 0.5, "the route is dug away");
            Assert.True(Math.Abs(res1) < 1e-9, $"overburden balance {res1}");
            Assert.True(n1 >= 4);
        }

        // ---- terrain model (local DGM option): tests use a procedural grid, no data file ----

        /// <summary> a hill with a pit in it on a raster of 1000 m, polynomial only (no Math.Sin) </summary>
        static HeightGrid SyntheticGrid(int n = 1001, double cell = 1.0)
        {
            var z = new double[n * n];
            for (int j = 0; j < n; ++j)
                for (int i = 0; i < n; ++i) {
                    double x = (i - n / 2) / (n / 2.0), y = (j - n / 2) / (n / 2.0);
                    double hill = 120 * (1 - x * x) * (1 - y * y);
                    double pit = 90 * Math.Max(0, 1 - 6 * ((x - 0.1) * (x - 0.1) + y * y));
                    z[i + n * j] = 100 + hill - pit + 8 * x;
                }
            return new HeightGrid(z, n, n, 350000, 5640000, cell);
        }

        [Fact]
        public void Terrain_Fit_MapsTheWindow_AndGrowsTheUnitForTallRelief()
        {
            HeightGrid g = SyntheticGrid();
            MineTerrain t = MineTerrain.Fit(g, 0.5, 0.5, 25, out string err);
            Assert.True(t != null, err);
            Assert.Equal(25.0, t.UnitMetres);                                    // the relief of the window fits in 7.25 units of 25 m
            Assert.Equal(800.0, t.WindowMetres);
            Assert.Equal(MineTerrain.ZMin, t.Z.Min());                           // the lowest point of the window is at 2.5 units
            Assert.True(t.Z.Max() <= MineTerrain.ZMax);
            Assert.All(t.Z, z => Assert.Equal(z, Math.Round(z * 16) / 16));      // heights on the 1/16 lattice
            MineTerrain tall = MineTerrain.Fit(g, 0.5, 0.5, 5, out err);         // a unit of 5 m cannot hold 100+ m of relief: it grows
            Assert.True(tall != null, err);
            Assert.True(tall.UnitMetres > 5 && tall.Z.Max() <= MineTerrain.ZMax, tall.Info);
            Assert.Null(MineTerrain.Fit(SyntheticGrid(401), 0.5, 0.5, 25, out err));
            Assert.Contains("window needs", err);
            HeightGrid holes = SyntheticGrid(); holes.Z[500 + 1001 * 500] = double.NaN;
            Assert.Null(MineTerrain.Fit(holes, 0.5, 0.5, 25, out err));
            Assert.Contains("no data", err);
        }

        [Fact]
        public void Terrain_Read_TakesXyzAndEsriAscii_AndRefusesBrokenInput()
        {
            HeightGrid g = SyntheticGrid(41, 25.0);
            var sw = new System.IO.StringWriter(System.Globalization.CultureInfo.InvariantCulture);
            HeightGridWriter.WriteXyz(sw, g);
            byte[] bytes = System.Text.Encoding.ASCII.GetBytes(sw.ToString());
            HeightGrid back = MineTerrain.Read(new System.IO.MemoryStream(bytes), "tile.xyz", out string err);
            Assert.True(back != null, err);
            Assert.Equal(g.NX, back.NX);
            Assert.Equal(g.Z, back.Z);
            Assert.Null(MineTerrain.Read(new System.IO.MemoryStream(System.Text.Encoding.ASCII.GetBytes("not a grid")), "x.xyz", out err));
            Assert.NotEqual("", err);
            Assert.Null(MineTerrain.Read(new System.IO.MemoryStream(System.Text.Encoding.ASCII.GetBytes("ncols 2\nnrows 2\n1 2 3")), "x.asc", out err));
            Assert.NotEqual("", err);
        }

        [Fact]
        public void Terrain_Cutter_IsASoundSolid_AndTheMineLosesExactlyTheVolumeAboveTheTerrain()
        {
            MineTerrain t = MineTerrain.Fit(SyntheticGrid(), 0.5, 0.5, 25, out string err);
            Assert.True(t != null, err);
            DMesh3 c = t.Cutter(8, 8, 17, 17);
            Assert.True(MeshCheck.Of(c, false).Closed);
            Assert.True(Shapes.Volume(c) > 0);
            MineWorld w = MineWorld.CreateFromTerrain(t, out err);
            Assert.True(w != null, err);
            Assert.Equal(0, w.Failed);
            foreach (MineLayer l in w.Layers) foreach (DMesh3 ch in l.World.Chunks) if (ch.TriangleCount > 0) Assert.True(GameWorld.IsSound(ch));
            double full = new MineWorld(32, 32, 2, 8, 4).Layers[0].InitialVolume;
            double expected = t.VolumeAbove() - 32 * 32 * (MineTerrain.ZTop - 10);   // the volume between the terrain and the field top
            double left = w.Layers[0].World.Chunks.Sum(ch => Shapes.Volume(ch));
            Assert.Equal(expected, full - left, 6);
            Assert.Equal(left, w.Layers[0].InitialVolume, 9);
            Assert.True(Math.Abs(w.OverburdenResidual()) < 1e-9);
        }

        [Fact]
        public void Terrain_Mine_CanBeCut_AndPathPlanned()
        {
            MineTerrain t = MineTerrain.Fit(SyntheticGrid(), 0.5, 0.5, 25, out string err);
            MineWorld w = MineWorld.CreateFromTerrain(t, out err);
            Assert.True(w != null, err);
            NavMesh nav = MinePath.BuildNav(w);
            Assert.True(nav.Floor.Count > 500, "the terrain is walkable surface");
            MinePathPlan plan = MinePath.Plan(nav, new[] { new Vector3d(6, 6, t.Z[12 + 65 * 12]), new Vector3d(10, 6, t.Z[20 + 65 * 12]) }, 1.0);
            Assert.True(plan.Found, plan.Status);
            MineOutcome o = w.Cut(plan.Targets[1], plan.Directions[1], HambachScenario.Cut(), false);
            Assert.True(o.Ok && o.Sound, o.Status);
            Assert.True(o.Removed["overburden"] > 0);
            Assert.True(Math.Abs(w.OverburdenResidual()) < 1e-9);
        }

        [Fact]
        public void Terrain_Fit_PlacesTheWindowByTheFractions_RowsAndColumnsTheRightWayRound()
        {
            // an asymmetric grid: the height rises by 0.02 m per column and 0.1 m per row (1000 m, 1 m cells)
            int n = 1001;
            var z = new double[n * n];
            for (int j = 0; j < n; ++j) for (int i = 0; i < n; ++i) z[i + n * j] = 100 + 0.02 * i + 0.1 * j;
            var g = new HeightGrid(z, n, n, 350000, 5640000, 1.0);
            MineTerrain t = MineTerrain.Fit(g, 0.25, 0.75, 25, out string err);
            Assert.True(t != null, err);
            double x0 = g.X0 + 0.25 * (1000 - 800), y0 = g.Y0 + 0.75 * (1000 - 800);
            double lo = g.Height(x0, y0);                                        // the lowest point is the south-west corner of the window
            foreach (var (a, b) in new[] { (0, 0), (64, 0), (0, 64), (64, 64), (10, 40) }) {
                double e = g.Height(x0 + a * 800.0 / 64, y0 + b * 800.0 / 64);
                Assert.Equal(Math.Round((MineTerrain.ZMin + (e - lo) / 25) * 16) / 16, t.Z[a + 65 * b]);
            }
            Assert.True(t.Z[64 + 65 * 0] < t.Z[0 + 65 * 64], "the rows rise faster than the columns");
            Assert.Equal(lo, t.MinMetres, 9);
        }

        [Fact]
        public void Terrain_Read_EsriAsciiFile_GivesTheSameHeightsAsTheGrid()
        {
            HeightGrid g = SyntheticGrid(21, 50.0);
            var sw = new System.IO.StringWriter(System.Globalization.CultureInfo.InvariantCulture);
            HeightGridWriter.WriteEsriAscii(sw, g);
            byte[] bytes = System.Text.Encoding.ASCII.GetBytes(sw.ToString());
            HeightGrid back = MineTerrain.Read(new System.IO.MemoryStream(bytes), "tile.ASC", out string err);   // the extension decides, and not by case
            Assert.True(back != null, err);
            Assert.Equal(g.NX, back.NX); Assert.Equal(g.NY, back.NY);
            for (int j = 0; j < g.NY; j += 5) for (int i = 0; i < g.NX; i += 5) Assert.Equal(g[i, j], back[i, j], 6);
            // the same bytes under an .xyz name are not an XYZ file
            Assert.Null(MineTerrain.Read(new System.IO.MemoryStream(bytes), "tile.xyz", out err));
        }

        [Fact]
        public void Terrain_Fit_GrowsTheUnitInStepsOfFive_ToTheSmallestFit()
        {
            HeightGrid g = SyntheticGrid();
            MineTerrain t = MineTerrain.Fit(g, 0.5, 0.5, 5, out string err);
            Assert.True(t != null, err);
            Assert.Equal(0.0, t.UnitMetres % 5);
            // the unit before it (5 m less) did not fit: a window of 32 * (u - 5) m has more than 7.25 (u - 5) m of relief
            double u = t.UnitMetres - 5;
            Assert.True(u >= 5);
            MineTerrain smaller = MineTerrain.Fit(g, 0.5, 0.5, u, out err);
            Assert.True(smaller == null || smaller.UnitMetres > u, "a smaller unit would have fitted");
            Assert.True(t.Z.Max() <= MineTerrain.ZMax && t.Z.Min() == MineTerrain.ZMin);
            // exact units for known reliefs (the synthetic hill scaled in height; the unit grows 5 m at a time from the start value): flat enough 5, then 15, then 20 (a step of 10 would give 25)
            double Unit(double amp) { HeightGrid h = SyntheticGrid(); for (int k = 0; k < h.Z.Length; ++k) h.Z[k] = 100 + (h.Z[k] - 100) * amp; return MineTerrain.Fit(h, 0.5, 0.5, 5, out _).UnitMetres; }
            Assert.Equal(5.0, Unit(0.5));
            Assert.Equal(15.0, Unit(1.0));
            Assert.Equal(20.0, Unit(1.6));
        }

        [Fact]
        public void TerrainPatch_ExtendsByOneCellIntoTheNeighbours_AndStopsAtTheGrid()
        {
            Assert.Equal((0, 0, 9, 9), MineWorld.TerrainPatch(0, 0, 8, 64));       // no cell before the first chunk
            Assert.Equal((7, 15, 17, 25), MineWorld.TerrainPatch(1, 2, 8, 64));     // a cell on every side
            Assert.Equal((55, 55, 64, 64), MineWorld.TerrainPatch(7, 7, 8, 64));    // no node after the last
        }
    }
}
