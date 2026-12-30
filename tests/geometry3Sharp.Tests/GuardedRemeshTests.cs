using System;
using System.Collections.Generic;
using System.Linq;
using gs;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary> GuardedRemesh (#2664, option C): the self-intersection guard only for results that have a crossing. </summary>
    public class GuardedRemeshTests
    {
        // the g3cli settings of RemesherSafePresetTests.Setup (smoothing 0.5, projection onto the input, creases 30), 20 passes, serial
        static Func<DMesh3, Remesher> Make(DMesh3 input, double edge) => m => {
            var r = new Remesher(m) { MinTriangleQuality = 0.2 };
            RemesherSafePresetTests.Setup(r, input, edge, false, false);
            return r;
        };
        // a subclass can keep state of its own, so its reruns do not repeat single passes (Remesher.CheckedPasses): the guard is on everywhere,
        // and only these reruns use up a budget that the reruns of a Remesher keep far away from
        sealed class SubclassedRemesher : Remesher { public SubclassedRemesher(DMesh3 m) : base(m) { } }
        static Func<DMesh3, Remesher> MakeSubclass(DMesh3 input, double edge) => m => {
            var r = new SubclassedRemesher(m) { MinTriangleQuality = 0.2 };
            RemesherSafePresetTests.Setup(r, input, edge, false, false);
            return r;
        };
        static readonly Action<Remesher> Passes = r => RemesherSafePresetTests.Run(r, false);

        static DMesh3 Plain(DMesh3 input, double edge, bool guard)
        {
            var m = new DMesh3(input);
            Remesher r = Make(input, edge)(m);
            r.PreventSelfIntersections = guard;
            Passes(r);
            return m;
        }

        static DMesh3 FoldedTube() => RemesherSafePresetTests.Tube(16, 4, 1, 0.05, 3);

        // Guide claim: remeshing-and-deformation#remesher
        [Fact]
        public void CrossingResult_IsRemeshedAgainWithTheGuard_WithoutCrossings()
        {
            DMesh3 input = FoldedTube();
            Assert.True(MeshRepairMetrics.SelfIntersections(Plain(input, 0.8, false)) > 0, "without the guard the walls fold through each other");
            var m = new DMesh3(input);
            var st = GuardedRemesh.Run(m, Make(input, 0.8), Passes, 0);
            Assert.Equal(GuardedRemeshStatus.GuardedRerun, st);
            // the kept remesher (the source of the report's counters) is the one of the rerun
            GuardedRemesh.run_kept(new DMesh3(input), Make(input, 0.8), Passes, 0, 0, out long _, out Remesher rerun);
            Assert.True(rerun.PreventSelfIntersections);
            Assert.Equal(0, MeshRepairMetrics.SelfIntersections(m));
            // (the crossings of a pass and the region around them cover this whole small tube: the result is the one of the guard everywhere,
            // so a repeated pass starts from exactly the mesh, the constraints and the grid of the first attempt)
            Assert.True(rerun.PassesRepeated > 0);
            Assert.Equal("", Invariance.Difference(Plain(input, 0.8, true), m));
            // a subclass always has the guard everywhere
            var sub = new DMesh3(input);
            GuardedRemesh.run_kept(sub, MakeSubclass(input, 0.8), Passes, 0, 0, out long _, out Remesher subclass);
            Assert.Equal(0, subclass.PassesRepeated);
            Assert.True(rerun.SelfIntersectionsRejected > 0);
            Assert.Equal(subclass.SelfIntersectionsRejected, rerun.SelfIntersectionsRejected);      // (the attempts that were undone do not count)
            Assert.Equal("", Invariance.Difference(Plain(input, 0.8, true), sub));
        }

        [Fact]
        public void CleanResult_IsTheUnguardedOne_NoRerun()
        {
            var gen = new GridBox3Generator { Box = new Box3d(Vector3d.Zero, new Vector3d(0.5, 0.35, 0.25)), EdgeVertices = 12 };
            gen.Generate();
            DMesh3 input = gen.MakeDMesh();
            DMesh3 plain = Plain(input, 0.16, false);
            Assert.Equal(0, MeshRepairMetrics.SelfIntersections(plain));
            var m = new DMesh3(input);
            Assert.Equal(GuardedRemeshStatus.Unguarded, GuardedRemesh.Run(m, Make(input, 0.16), Passes));
            Assert.Equal("", Invariance.Difference(plain, m));
        }

        [Fact]
        public void LargeResult_KeepsTheUnguardedResult_AndSaysSo()
        {
            DMesh3 input = FoldedTube();
            DMesh3 plain = Plain(input, 0.8, false);
            int n = plain.TriangleCount;
            Assert.True(MeshRepairMetrics.SelfIntersections(plain) > 0);
            var m = new DMesh3(input);
            Assert.Equal(GuardedRemeshStatus.TooLargeForRerun, GuardedRemesh.Run(m, Make(input, 0.8), Passes, n - 1));
            Assert.Equal("", Invariance.Difference(plain, m));
            // the limit is on the result size: at exactly n triangles the rerun is made
            var m2 = new DMesh3(input);
            Assert.Equal(GuardedRemeshStatus.GuardedRerun, GuardedRemesh.Run(m2, Make(input, 0.8), Passes, n));
        }

        [Fact]
        public void IntersectingInput_IsReported_NoRerun()
        {
            DMesh3 input = RemesherSafePresetTests.Tube(16, 4, 1, 0.05, 3);
            var shifted = new DMesh3(input);
            MeshTransforms.Translate(shifted, new Vector3d(0.3, 0, 0.4));
            new MeshEditor(input).AppendMesh(shifted);
            Assert.True(MeshRepairMetrics.SelfIntersections(input) > 0);
            var m = new DMesh3(input);
            var st = GuardedRemesh.Run(m, Make(input, 0.8), Passes, 0);
            Assert.Equal(GuardedRemeshStatus.InputIntersecting, st);
            Assert.Equal("", Invariance.Difference(Plain(input, 0.8, false), m));
        }

        [Fact]
        public void Invariance_OverSimilarities()
        {
            DMesh3 input = FoldedTube();
            Func<DMesh3, double, (DMesh3, GuardedRemeshStatus)> run = (inp, e) => {
                var m = new DMesh3(inp);
                var st = GuardedRemesh.Run(m, Make(inp, e), Passes, 0);
                return (m, st);
            };
            var (m0, st0) = run(input, 0.8);
            Assert.Equal(GuardedRemeshStatus.GuardedRerun, st0);
            foreach (Similarity s in Similarity.All()) {
                var (m, st) = run(Invariance.Transformed(input, s), s.ApplyLength(0.8));
                if (s.IsExact) {
                    Assert.Equal(st0, st);
                    Assert.Equal("", Invariance.Difference(m0, Invariance.MappedBack(m, s)));
                }
                Assert.True(Invariance.AllFinite(m), s.Name);
            }
        }

        [Fact]
        public void ArgumentsAreChecked_AndRunIsRepeatable()
        {
            DMesh3 input = FoldedTube();
            Assert.Throws<ArgumentNullException>(() => GuardedRemesh.Run(null, Make(input, 0.8), Passes));
            Assert.Throws<ArgumentNullException>(() => GuardedRemesh.Run(input, null, Passes));
            Assert.Throws<ArgumentNullException>(() => GuardedRemesh.Run(input, Make(input, 0.8), null));
            var a = new DMesh3(input); var b = new DMesh3(input);
            GuardedRemesh.Run(a, Make(input, 0.8), Passes, 0);
            GuardedRemesh.Run(b, Make(input, 0.8), Passes, 0);
            Assert.Equal("", Invariance.Difference(a, b));
        }

        // a folding tube and, far from it, a box that remeshes without crossings
        static DMesh3 TubeAndBox(int slices, double wall)
        {
            DMesh3 m = RemesherSafePresetTests.Tube(slices, 4, 1, wall, 3);
            var gen = new GridBox3Generator { Box = new Box3d(new Vector3d(10, 0, 0), new Vector3d(2, 2, 2)), EdgeVertices = 10 };
            gen.Generate();
            new MeshEditor(m).AppendMesh(gen.MakeDMesh());
            return m;
        }

        static long FullWork(DMesh3 input, double edge)
        {
            Assert.Equal(GuardedRemeshStatus.GuardedRerun, GuardedRemesh.Run(new DMesh3(input), MakeSubclass(input, edge), Passes, 0, 0, out long work));
            return work;
        }

        // Guide claim: remeshing-and-deformation#remesher
        [Theory]
        [InlineData(12, 0.05, 1.0)]
        [InlineData(24, 0.1, 0.95)]
        [InlineData(24, 0.1, 1.0)]
        [InlineData(24, 0.05, 0.8)]
        [InlineData(24, 0.05, 0.9)]
        [InlineData(24, 0.05, 1.0)]
        [InlineData(16, 0.05, 0.75)]
        [InlineData(16, 0.05, 0.85)]
        [InlineData(16, 0.1, 1.0)]
        public void BudgetStop_IsFollowedByARegionRerun_WithoutCrossings(int slices, double wall, double edge)
        {
            DMesh3 input = TubeAndBox(slices, wall);
            Assert.True(MeshRepairMetrics.HasSelfIntersections(Plain(input, edge, false)));
            long work = FullWork(input, edge);
            var m = new DMesh3(input);
            Assert.Equal(GuardedRemeshStatus.GuardedRegionRerun, GuardedRemesh.Run(m, MakeSubclass(input, edge), Passes, 0, work - 1, out long used));
            Assert.True(used > work - 1);       // (the work of the stopped rerun; the region reruns are not in it)
            Assert.True(used < work + work / 20);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(m, true));
            var again = new DMesh3(input);
            GuardedRemesh.Run(again, MakeSubclass(input, edge), Passes, 0, work - 1, out long _);
            Assert.Equal("", Invariance.Difference(m, again));
        }

        [Fact]
        public void RegionRerun_InvarianceOverSimilarities()
        {
            DMesh3 input = TubeAndBox(12, 0.05);
            long budget = FullWork(input, 1.0) - 1;
            var m0 = new DMesh3(input);
            Assert.Equal(GuardedRemeshStatus.GuardedRegionRerun, GuardedRemesh.Run(m0, MakeSubclass(input, 1.0), Passes, 0, budget, out long _));
            foreach (Similarity s in Similarity.All()) {
                DMesh3 inp = Invariance.Transformed(input, s);
                var m = new DMesh3(inp);
                var st = GuardedRemesh.Run(m, MakeSubclass(inp, s.ApplyLength(1.0)), Passes, 0, budget, out long _);
                if (s.IsExact) {
                    Assert.Equal(GuardedRemeshStatus.GuardedRegionRerun, st);
                    Assert.Equal("", Invariance.Difference(m0, Invariance.MappedBack(m, s)));
                }
                Assert.True(Invariance.AllFinite(m), s.Name);
            }
        }

        [Fact]
        public void GuardBoxes_OverEverything_GiveTheGuardedResult_AndNone_GiveNoGuardAgainstTheMesh()
        {
            DMesh3 input = FoldedTube();
            var everywhere = new DMesh3(input);
            var r = Make(input, 0.8)(everywhere);
            r.PreventSelfIntersections = true;
            r.GuardBoxes = new List<AxisAlignedBox3d> { new AxisAlignedBox3d(Vector3d.Zero, 100) };
            Passes(r);
            Assert.Equal("", Invariance.Difference(Plain(input, 0.8, true), everywhere));
            var nowhere = new DMesh3(input);
            var r2 = Make(input, 0.8)(nowhere);
            r2.PreventSelfIntersections = true;
            r2.GuardBoxes = new List<AxisAlignedBox3d>();
            Passes(r2);
            Assert.True(MeshRepairMetrics.HasSelfIntersections(nowhere));
        }

        [Fact]
        public void RegionRerun_ThatLeavesACrossing_IsNotKept_AndIsFollowedByAnotherRound()
        {
            DMesh3 input = FoldedTube();
            DMesh3 plain = Plain(input, 0.8, false);
            int rounds = 0, unguardedRounds = 1;
            var boxes = new List<int>();
            Action<Remesher> run = r => {
                boxes.Add(r.GuardBoxes.Count);
                if (++rounds <= unguardedRounds) r.PreventSelfIntersections = false;      // (this round leaves the crossings)
                Passes(r);
            };
            var m = new DMesh3(plain);
            Remesher last = null;
            Assert.True(GuardedRemesh.RegionRerun(m, input, Make(input, 0.8), run, long.MaxValue, Edge, ref last));
            Assert.NotNull(last.GuardBoxes);       // (the kept remesher is the region rerun's)
            Assert.Equal(2, rounds);
            Assert.False(MeshRepairMetrics.HasSelfIntersections(m));
            // never clean: every round is used, and the mesh stays as it was
            rounds = 0; unguardedRounds = int.MaxValue;
            var kept = new DMesh3(plain);
            Assert.False(GuardedRemesh.RegionRerun(kept, input, Make(input, 0.8), run, long.MaxValue, Edge, ref last));
            Assert.Equal(4, rounds);
            // each round adds the pairs the last one left to the region of the earlier ones
            int pairs = MeshRepairMetrics.SelfIntersections(plain);
            Assert.Equal(new[] { pairs, 2 * pairs, pairs, 2 * pairs, 3 * pairs, 4 * pairs }, boxes);
            Assert.Equal("", Invariance.Difference(plain, kept));
        }

        // MaxEdgeLength of SetTargetEdgeLength(0.8)
        const double Edge = 1.33 * 0.8;

        // (a region run that leaves no crossing but is no good: a hole, or the whole mesh moved away)
        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void RegionRerun_ResultThatIsUncleanOrFarFromTheInput_IsNotKept(bool hole)
        {
            Remesher unused = null;
            DMesh3 input = FoldedTube();
            DMesh3 plain = Plain(input, 0.8, false);
            DMesh3 clean = null;
            Action<Remesher> run = r => {
                Passes(r);
                clean = new DMesh3(r.Mesh);
                if (hole)
                    r.Mesh.RemoveTriangle(r.Mesh.TriangleIndices().First());
                else
                    MeshTransforms.Translate(r.Mesh, new Vector3d(3 * Edge, 0, 0));
            };
            var m = new DMesh3(plain);
            Assert.False(GuardedRemesh.RegionRerun(m, input, Make(input, 0.8), run, long.MaxValue, Edge, ref unused));
            Assert.False(MeshRepairMetrics.HasSelfIntersections(clean));
            Assert.Equal("", Invariance.Difference(plain, m));
        }

        // an open input: its result is open too and is kept; a further defect of the result is not hidden by that one
        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void RegionRerun_OpenInput_IsKept_UnlessTheResultHasAnotherDefect(bool secondDefect)
        {
            Remesher unused = null;
            DMesh3 input = FoldedTube();
            input.RemoveTriangle(input.TriangleIndices().First());
            DMesh3 plain = Plain(input, 0.8, false);
            Assert.True(MeshRepairMetrics.HasSelfIntersections(plain));
            Action<Remesher> run = r => {
                Passes(r);
                if (secondDefect)
                    r.Mesh.ReverseTriOrientation(r.Mesh.TriangleIndices().First());
            };
            var m = new DMesh3(plain);
            Assert.Equal(!secondDefect, GuardedRemesh.RegionRerun(m, input, Make(input, 0.8), run, long.MaxValue, Edge, ref unused));
            Assert.False(m.IsClosed());
            Assert.Equal(secondDefect, Invariance.Difference(plain, m) == "");
        }

        [Fact]
        public void RegionRerun_RoundsShareTheBudget()
        {
            Remesher unused = null;
            DMesh3 input = FoldedTube();
            DMesh3 plain = Plain(input, 0.8, false);
            var works = new List<long>();
            int round = 0;
            Action<Remesher> run = r => {
                if (++round == 1) r.PreventSelfIntersections = false;   // (the first round leaves the crossings, at no work)
                Passes(r);
                works.Add(r.GuardWork);
            };
            Action<Remesher> twoGuarded = r => {
                Passes(r);
                works.Add(r.GuardWork);
                if (++round == 1) r.Mesh.Copy(plain);       // (a guarded round that leaves the crossings)
            };
            Assert.True(GuardedRemesh.RegionRerun(new DMesh3(plain), input, Make(input, 0.8), twoGuarded, long.MaxValue, Edge, ref unused));
            Assert.Equal(2, works.Count);
            long budget = works[0] + works[1] - 1;
            Assert.True(budget > works[1]);
            long first = works[0], second = works[1];
            works.Clear(); round = 0;
            Assert.False(GuardedRemesh.RegionRerun(new DMesh3(plain), input, Make(input, 0.8), twoGuarded, budget, Edge, ref unused));
            // a budget that the first round nearly uses up: the second is stopped early, not only judged after its end
            works.Clear(); round = 0;
            budget = first + second / 10;
            Assert.False(GuardedRemesh.RegionRerun(new DMesh3(plain), input, Make(input, 0.8), twoGuarded, budget, Edge, ref unused));
            Assert.True(works[1] < second / 2);
        }

        // (#4250 review) a region run without crossings can have taken a small part through a wall. "good": the second run is right
        [Theory]
        [InlineData(true, true)]
        [InlineData(false, true)]
        [InlineData(false, false)]
        public void RegionRerun_WithAMovedPart_GuardsTheSmallParts(bool good, bool unguardedMoved)
        {
            // the folded tube (crossing after a plain remesh), and apart from it a sphere with a small box just inside its wall
            var sphere = new Sphere3Generator_NormalizedCube { Radius = 1.5, EdgeVertices = 10 };
            sphere.Generate();
            DMesh3 wall = sphere.MakeDMesh();
            MeshTransforms.Translate(wall, new Vector3d(10, 0, 0));
            var small = new GridBox3Generator { Box = new Box3d(new Vector3d(11.3, 0, 0), 0.05 * Vector3d.One), EdgeVertices = 2 };
            small.Generate();
            DMesh3 box = small.MakeDMesh();
            var outside = new DMesh3(box);
            MeshTransforms.Translate(outside, new Vector3d(0.4, 0, 0));
            DMesh3 Scene(DMesh3 tube, DMesh3 part)
            {
                var m = new DMesh3(tube);
                var editor = new MeshEditor(m);
                editor.AppendMesh(wall);
                editor.AppendMesh(part);
                return m;
            }
            DMesh3 input = Scene(FoldedTube(), box);
            DMesh3 unguarded = Scene(Plain(FoldedTube(), 0.8, false), unguardedMoved ? outside : box);
            var boxes = new List<int>();
            Action<Remesher> run = r => {
                boxes.Add(r.GuardBoxes.Count);
                r.Mesh.Copy(Scene(FoldedTube(), good && boxes.Count > 1 ? box : outside));
            };
            var mesh = new DMesh3(unguarded);
            Remesher last = null;
            bool kept = GuardedRemesh.RegionRerun(mesh, input, Make(input, 0.8), run, long.MaxValue, Edge, ref last);
            Assert.Equal(2, boxes.Count);
            Assert.Equal(boxes[0] + 1, boxes[1]);       // (the small box; the sphere and the tube are too large)
            Assert.Equal(good || unguardedMoved, kept);
            DMesh3 expected = good ? input : unguardedMoved ? Scene(FoldedTube(), outside) : unguarded;
            Assert.Equal("", Invariance.Difference(expected, mesh));
        }

        [Fact]
        public void RegionRerun_IsNotTriedForTooManyCrossingPairs()
        {
            Remesher unused = null;
            DMesh3 crossing = Sheets(60);
            Assert.True(MeshRepairMetrics.SelfIntersections(crossing) > 2000);
            int runs = 0;
            Assert.False(GuardedRemesh.RegionRerun(crossing, FoldedTube(), Make(FoldedTube(), 0.8), r => runs++, long.MaxValue, Edge, ref unused));
            Assert.Equal(0, runs);
        }

        // two grids of n x n squares that cross everywhere
        static DMesh3 Sheets(int n)
        {
            var a = new GridBox3Generator { Box = new Box3d(Vector3d.Zero, new Vector3d(1, 1, 1e-3)), EdgeVertices = n };
            a.Generate();
            DMesh3 m = a.MakeDMesh();
            DMesh3 b = a.MakeDMesh();
            MeshTransforms.Rotate(b, Vector3d.Zero, new Quaternionf(Vector3f.AxisX, 0.05f));
            new MeshEditor(m).AppendMesh(b);
            return m;
        }

        // run sets the edge length (as the doc of Run says it may): the region must have the same size in every frame
        [Fact]
        public void RegionRerun_EdgeLengthSetByRun_InvarianceOverExactSimilarities()
        {
            DMesh3 input = TubeAndBox(12, 0.05);
            GuardedRemeshStatus Late(DMesh3 inp, double scale, long budget, out DMesh3 m, out long work)
            {
                m = new DMesh3(inp);
                Func<DMesh3, Remesher> make = x => {
                    var r = new SubclassedRemesher(x) { MinTriangleQuality = 0.2 };
                    RemesherSafePresetTests.Setup(r, inp, 1.0 * scale, false, false);
                    r.MinEdgeLength = 0; r.MaxEdgeLength = 0.1;
                    return r;
                };
                return GuardedRemesh.Run(m, make, r => { r.SetTargetEdgeLength(1.0 * scale); Passes(r); }, 0, budget, out work);
            }
            Late(input, 1, 0, out _, out long full);
            Assert.Equal(GuardedRemeshStatus.GuardedRegionRerun, Late(input, 1, full - 1, out DMesh3 m0, out _));
            foreach (Similarity s in Similarity.All()) {
                if (!s.IsExact)
                    continue;
                Assert.Equal(GuardedRemeshStatus.GuardedRegionRerun, Late(Invariance.Transformed(input, s), s.ApplyLength(1), full - 1, out DMesh3 m, out _));
                Assert.Equal("", Invariance.Difference(m0, Invariance.MappedBack(m, s)));
            }
        }

        [Fact]
        public void CrossingBoxes_CoverBothTrianglesOfAPair_Expanded()
        {
            var m = new DMesh3();
            foreach (var p in new[] { new Vector3d(0, 0, 0), new Vector3d(1, 0, 0), new Vector3d(0, 1, 0),
                                      new Vector3d(0, 0, 5), new Vector3d(2, 0, 5), new Vector3d(0, 3, 6) })
                m.AppendVertex(p);
            int a = m.AppendTriangle(0, 1, 2), b = m.AppendTriangle(3, 4, 5);
            var boxes = new List<AxisAlignedBox3d>();
            GuardedRemesh.AddCrossingBoxes(boxes, m, new List<Index2i> { new Index2i(a, b) }, 0.5);
            AxisAlignedBox3d box = Assert.Single(boxes);
            Assert.Equal(new Vector3d(-0.5, -0.5, -0.5), box.Min);
            Assert.Equal(new Vector3d(2.5, 3.5, 6.5), box.Max);
        }

        static Func<DMesh3, Remesher> MakeP(DMesh3 input, double edge, bool parallel) => m => {
            var r = new Remesher(m) { MinTriangleQuality = 0.2 };
            RemesherSafePresetTests.Setup(r, input, edge, false, parallel);
            return r;
        };

        [Fact]
        public void WorkBudget_StopsTheRerunAtExactlyTheWork_AndKeepsTheUnguardedResult()
        {
            DMesh3 input = FoldedTube();
            DMesh3 plain = Plain(input, 0.8, false);
            var full = new DMesh3(input);
            Assert.Equal(GuardedRemeshStatus.GuardedRerun, GuardedRemesh.Run(full, Make(input, 0.8), Passes, 0, 0, out long work));
            Assert.True(work > 0);
            // a budget equal to the work is not exceeded (the guarded result), one below it is
            var atWork = new DMesh3(input);
            Assert.Equal(GuardedRemeshStatus.GuardedRerun, GuardedRemesh.Run(atWork, Make(input, 0.8), Passes, 0, work, out long w1));
            Assert.Equal(work, w1);
            Assert.Equal("", Invariance.Difference(full, atWork));
            var below = new DMesh3(input);
            Assert.Equal(GuardedRemeshStatus.RerunBudgetExceeded, GuardedRemesh.Run(below, Make(input, 0.8), Passes, 0, work - 1, out long w2));
            Assert.True(w2 > work - 1);
            Assert.Equal("", Invariance.Difference(plain, below));
            Assert.True(MeshRepairMetrics.SelfIntersections(below) > 0);
        }

        [Fact]
        public void GuardWork_IsTheSame_SerialAndParallel_RepeatedAndOverSimilarities()
        {
            // (the pin must see the same input bits on every platform: the tube's Math.Cos / Math.Sin values are snapped to a 2^-20 grid;
            // one ulp in them changes the count by several percent)
            DMesh3 input = FoldedTube();
            foreach (int v in input.VertexIndices()) {
                Vector3d p = input.GetVertex(v);
                input.SetVertex(v, new Vector3d(Math.Round(p.x * 1048576) / 1048576, Math.Round(p.y * 1048576) / 1048576, p.z));
            }
            Func<DMesh3, double, bool, long> work = (inp, e, par) => {
                var m = new DMesh3(inp);
                GuardedRemesh.Run(m, MakeP(inp, e, par), Passes, 0, 0, out long w);
                return w;
            };
            long w0 = work(input, 0.8, false);
            Assert.Equal(16340L, w0);       // (pinned: the exact pair tests of the edge operations of the guarded rerun; a change of the count is a change of the budget scale)
            // the guard everywhere, as the rerun of a subclass has it: the same, as the region around the crossings covers this whole small tube.
            // (16213 with one grid query per new triangle: the same pairs, but a rejected operation stops at another first crossing)
            GuardedRemesh.Run(new DMesh3(input), MakeSubclass(input, 0.8), Passes, 0, 0, out long everywhere);
            Assert.Equal(16340L, everywhere);
            Assert.Equal(w0, work(input, 0.8, false));
            Assert.Equal(w0, work(input, 0.8, true));
            foreach (Similarity s in Similarity.All())
                if (s.IsExact)
                    Assert.Equal(w0, work(Invariance.Transformed(input, s), s.ApplyLength(0.8), false));
        }

        [Fact]
        public void WorkBudget_StopsTheRerunEarly_NotAfterItsEnd()
        {
            DMesh3 input = FoldedTube();
            Assert.Equal(GuardedRemeshStatus.GuardedRerun, GuardedRemesh.Run(new DMesh3(input), Make(input, 0.8), Passes, 0, 0, out long work));
            var m = new DMesh3(input);
            long budget = work / 10;
            Assert.Equal(GuardedRemeshStatus.RerunBudgetExceeded, GuardedRemesh.Run(m, Make(input, 0.8), Passes, 0, budget, out long used));
            // stopped at the first edge after the budget (a few hundred pair tests at most), not run to its end
            Assert.InRange(used, budget + 1, budget + work / 20);
        }
    }
}
