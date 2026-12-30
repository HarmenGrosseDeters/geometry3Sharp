using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// #3379: where solids touch along an edge, the rounding can turn two nearly coplanar triangles past each other. The sheets
    /// then cross in the edge itself, which no test of two triangles sees. MeshRoundingRepair counts such edges and moves a
    /// position near them; ContactEdgeOrder (another implementation) and an exact union of the result with itself judge it here.
    /// </summary>
    public class RoundingContactOrderTests
    {
        // the rules of the cases: in one of the solids, in an odd number of them, in all
        static bool Rule(string name, int set, int n) => name == "any" ? set != 0 : name == "all" ? set == (1 << n) - 1 : (Bits(set) & 1) == 1;
        static int Bits(int set) { int n = 0; for (; set != 0; set &= set - 1) ++n; return n; }

        static ExactMeshBoolean Run(IEnumerable<DMesh3> solids, string rule, bool? search = null, bool? leftoverCure = false)
        {
            List<DMesh3> copies = solids.Select(m => new DMesh3(m)).ToList();
            var b = new ExactMeshBoolean(copies, w => {
                int set = 0;
                for (int i = 0; i < w.Length; ++i) if (w[i] > 0) set |= 1 << i;
                return Rule(rule, set, w.Length);
            }) { RoundingConflictSearch = search, RoundingLeftoverCure = leftoverCure };
            Assert.True(b.Compute(), b.Status + " " + b.Error);
            return b;
        }

        // (and without the last step for what it leaves, #3379)
        static ExactMeshBoolean RunWithoutTheStage(IEnumerable<DMesh3> solids, string rule)
        {
            MeshRoundingRepair.NoContactOrderOnThisThread = true;
            try { return Run(solids, rule, false); } finally { MeshRoundingRepair.NoContactOrderOnThisThread = false; }
        }

        // "": the exact union of the mesh with nothing is the mesh, so its winding number is 0 or 1 everywhere
        static string Overlap(DMesh3 mesh)
        {
            var b = new ExactMeshBoolean(new[] { new DMesh3(mesh) }, w => w[0] > 0) { SafeRounding = false, ComputeExactVertices = true };
            Assert.True(b.Compute(), b.Status + " " + b.Error);
            return SurfaceFingerprint.Difference(SurfaceFingerprint.Of(b.Result, b.ResultExactVertices), SurfaceFingerprint.Of(mesh));
        }

        /// <summary> cases of ExactBooleanManySolidsTests' generators; what is moved: a free corner, or a position of two vertices (near 1392, near 1577, hollow 1996) </summary>
        [Theory]
        [InlineData("near", 1392, "odd")] [InlineData("near", 1485, "odd")] [InlineData("near", 1577, "odd")] [InlineData("near", 2120, "any")] [InlineData("near", 2311, "any")]
        [InlineData("hollow", 1787, "all")] [InlineData("hollow", 1996, "odd")] [InlineData("hollow", 2080, "any")] [InlineData("hollow", 2318, "odd")]
        public void ACrossingInAContactEdge_IsRepaired(string family, int seed, string rule)
        {
            DMesh3[] solids = BooleanManySolidsCases.Make(family, seed, out _);
            ExactMeshBoolean before = RunWithoutTheStage(solids, rule), after = Run(solids, rule);
            Assert.True(before.RoundingClean == false && after.RoundingClean);
            int crossed = ContactEdgeOrder.WrongEdges(before.Result);
            Assert.True(crossed > 0);
            Assert.NotEqual("", Overlap(before.Result));
            Assert.Equal(crossed, before.Rounding.InitialCrossedContacts);
            Assert.Equal(crossed, before.Rounding.RemainingCrossedContacts);
            Assert.Equal(crossed, after.Rounding.InitialCrossedContacts);

            Assert.Equal(0, after.Rounding.RemainingCrossedContacts);
            Assert.InRange(after.Rounding.ContactOrderMoves, 1, crossed);
            Assert.Equal(0, ContactEdgeOrder.WrongEdges(after.Result));
            Assert.Equal("", Overlap(after.Result));
            Assert.Equal("", BooleanOracle.CleanReason(after.Result));
            // the same contacts, and no vertex farther than the bound from where it was
            Assert.Equal(before.Result.VertexCount, after.Result.VertexCount);
            Assert.Equal(before.Result.Vertices().Distinct().Count(), after.Result.Vertices().Distinct().Count());
            int[] moved = before.Result.VertexIndices().Where(v => before.Result.GetVertex(v) != after.Result.GetVertex(v)).ToArray();
            Assert.InRange(moved.Length, 1, 2 * after.Rounding.ContactOrderMoves);
            Assert.All(moved, v => Assert.True(before.Result.GetVertex(v).Distance(after.Result.GetVertex(v)) <= after.Rounding.MaxLength));
            Assert.True(after.Rounding.MaxDrift <= after.Rounding.MaxLength);
            // (a proposal of the stage that is refused is no defect that needs a larger bound)
            Assert.Equal(before.Rounding.SmallestRejectedDrift, after.Rounding.SmallestRejectedDrift);

            // again, and at scales 2^k: the same bit for bit
            Assert.Equal("", BooleanFuzzCheck.SameBits(after.Result, Run(solids, rule).Result, 1));
            foreach (double f in new[] { 1024.0, 1.0 / 4096 })
                Assert.Equal("", BooleanFuzzCheck.SameBits(after.Result, Run(solids.Select(m => BooleanFuzzShapes.Map(m, p => p * f)), rule).Result, f));
        }

        /// <summary> the count of the library is that of the other implementation, and a result without a crossed edge is the one without the stage, bit for bit </summary>
        [Theory]
        [InlineData("touch")] [InlineData("pencil")] [InlineData("near")] [InlineData("size")] [InlineData("hollow")]
        public void OtherResults_StayAsTheyWere(string family)
        {
            int contacts = 0;
            for (int seed = 0; seed < 25; ++seed) {
                DMesh3[] solids = BooleanManySolidsCases.Make(family, seed, out _);
                if (solids.All(ConvexCellOracle.IsSolid) == false) continue;
                foreach (string rule in new[] { "any", "odd" }) {
                    ExactMeshBoolean before = RunWithoutTheStage(solids, rule), after = Run(solids, rule);
                    if (before.RoundingClean) Assert.Equal(0, ContactEdgeOrder.WrongEdges(before.Result));
                    if (before.Rounding.InitialCrossedContacts > 0) continue;
                    Assert.Equal(before.RoundingClean, after.RoundingClean);
                    Assert.Equal(0, after.Rounding.ContactOrderMoves);
                    Assert.Equal("", BooleanFuzzCheck.SameBits(before.Result, after.Result, 1));
                    if (after.Result.Vertices().Distinct().Count() < after.Result.VertexCount) ++contacts;
                }
            }
            Assert.True(contacts >= 3, contacts + " results with contacts");
        }

        // two tetrahedra on both sides of the triangle 0, y, z; the second has a vertex in that face, inside the first by depth
        static DMesh3 TwoSheets(double depth, Vector3d inFace)
        {
            var m = new DMesh3();
            foreach (double side in new[] { 1.0, -1.0 }) {
                int o = m.VertexCount;
                foreach (Vector3d v in new[] { Vector3d.Zero, Vector3d.AxisY, Vector3d.AxisZ, side * Vector3d.AxisX }) m.AppendVertex(v);
                if (side < 0) m.AppendVertex(inFace + depth * Vector3d.AxisX);
                void Add(int a, int b, int c) { if (side > 0) m.AppendTriangle(o + a, o + b, o + c); else m.AppendTriangle(o + b, o + a, o + c); }
                foreach (var e in new[] { new Index2i(0, 1), new Index2i(1, 2), new Index2i(2, 0) }) {
                    Add(e.a, e.b, 3);
                    if (side < 0) Add(e.b, e.a, 4);
                }
                if (side > 0) Add(1, 0, 2);
            }
            return m;
        }

        // the points of the vertices, one per position
        static MeshRoundingRepair RepairOf(DMesh3 m)
        {
            var ids = new Dictionary<Vector3d, int>();
            int[] point = Enumerable.Range(0, m.MaxVertexID).Select(v => { if (!ids.TryGetValue(m.GetVertex(v), out int i)) ids[m.GetVertex(v)] = i = ids.Count; return i; }).ToArray();
            return new MeshRoundingRepair(m) { SharedPositionsTouch = true, PointIdF = v => point[v] };
        }

        /// <summary> the repair alone, in every frame; without the exact points of the vertices it does not look </summary>
        [Fact]
        public void TheRepairAlone_InEveryFrame()
        {
            DMesh3 sheets = TwoSheets(1.0 / (1L << 20), new Vector3d(0, 0.25, 0.25));
            Assert.Equal(3, ContactEdgeOrder.WrongEdges(sheets));
            Assert.True(BooleanOracle.Volume(sheets) > 0);
            foreach (Similarity s in Similarity.All()) {
                DMesh3 m = BooleanFuzzShapes.Map(sheets, s.Apply);
                int wrong = ContactEdgeOrder.WrongEdges(m);
                Assert.Equal(3, wrong);
                var blind = new MeshRoundingRepair(new DMesh3(m)) { SharedPositionsTouch = true };
                Assert.True(blind.Apply());
                Assert.Equal(0, blind.InitialCrossedContacts);
                MeshRoundingRepair r = RepairOf(m);
                Assert.True(r.Apply(), s.Name);
                Assert.Equal(3, r.InitialCrossedContacts);
                Assert.Equal(0, r.RemainingCrossedContacts);
                Assert.Equal(1, r.ContactOrderMoves);
                Assert.Equal(0, ContactEdgeOrder.WrongEdges(m));
                Assert.Equal("", BooleanOracle.CleanReason(m));
                // (used again: nothing left to do, and the counts are those of this run)
                Assert.True(RepairOf(m).Apply());
                Assert.True(r.Apply());
                Assert.Equal(0, r.InitialCrossedContacts + r.ContactOrderMoves);
            }
        }

        /// <summary> what cannot be solved within the bound is counted, and nothing is changed: a vertex 0.05 inside at a bound of 1e-5 of the size </summary>
        [Fact]
        public void ADeepOverlap_IsCountedAndLeft()
        {
            DMesh3 m = TwoSheets(0.05, new Vector3d(0, 0.25, 0.25)), copy = new DMesh3(m);
            MeshRoundingRepair r = RepairOf(m);
            Assert.False(r.Apply());
            Assert.Equal(3, r.InitialCrossedContacts);
            Assert.Equal(3, r.RemainingCrossedContacts);
            Assert.Equal("", BooleanFuzzCheck.SameBits(copy, m, 1));
        }

        /// <summary>
        /// the bound is per component where the unit in the last place sets it: here the first one reaches past x = 2^40, the second does
        /// not and has half its bound. The two move together within the smaller one, which is too short to solve it
        /// </summary>
        [Fact]
        public void AMoveOfTwoComponents_StaysWithinTheSmallerBound()
        {
            double unit = Math.Pow(2, -12);
            DMesh3 At(double x) => BooleanFuzzShapes.Map(TwoSheets(3 * unit, new Vector3d(0, 0.25, 0.25)), p => p + x * Vector3d.AxisX);
            foreach (bool past in new[] { true, false }) {
                DMesh3 m = At(Math.Pow(2, 40) + (past ? 4 : -0.5)), copy = new DMesh3(m);
                MeshRoundingRepair r = RepairOf(m);
                r.UlpFactor = 8;
                Assert.Equal(past, r.Apply());
                Assert.Equal(8 * unit, r.MaxLength);
                Assert.Equal(3, r.InitialCrossedContacts);
                Assert.Equal(past ? 0 : 3, r.RemainingCrossedContacts);
                if (past == false) Assert.Equal("", BooleanFuzzCheck.SameBits(copy, m, 1));
            }
        }

        /// <summary>
        /// degenerate triangles are left: the crossed edges are still counted (a caller can accept those triangles), and not repaired. An edge at a
        /// triangle without any area is left out, its side of the edge is not defined
        /// </summary>
        [Fact]
        public void WithDegenerateTrianglesLeft_TheEdgesAreCounted()
        {
            foreach (bool atCrossed in new[] { false, true }) {
                DMesh3 m = TwoSheets(1.0 / (1L << 20), new Vector3d(0, 0.25, 0.25)), copy;
                // (two triangles without area through an edge, in both directions: one of the three crossed edges, or another one)
                Vector3d along = atCrossed ? Vector3d.AxisY : Vector3d.AxisX;
                int o = m.VertexCount;
                foreach (double d in new[] { 0, 1, 1.5, 1.75 }) m.AppendVertex(d * along);
                m.AppendTriangle(o, o + 1, o + 2);
                m.AppendTriangle(o + 1, o, o + 3);
                copy = new DMesh3(m);
                MeshRoundingRepair r = RepairOf(m);
                r.MaxPasses = 0;
                Assert.False(r.Apply());
                Assert.Equal((0, 2, 0), (r.RemainingIntersections, r.RemainingDegenerate, r.RemainingFalseContacts));
                Assert.Equal((atCrossed ? 2 : 3, 0), (r.RemainingCrossedContacts, r.ContactOrderMoves));
                Assert.Equal("", BooleanFuzzCheck.SameBits(copy, m, 1));
            }
        }

        /// <summary> sheets that cross in the exact result too are no defect: at an open part, and where the target of an imprint crosses itself as it was given </summary>
        [Fact]
        public void WhatCrossesExactly_IsNoDefect()
        {
            DMesh3 deep = TwoSheets(0.05, new Vector3d(0, 0.25, 0.25)), open = new DMesh3(deep);
            int cuts = 0;
            Assert.True(MeshRoundingRepair.HasCrossedContacts(deep));
            Assert.False(MeshRoundingRepair.HasCrossedContacts(TwoSheets(-0.05, new Vector3d(0, 0.25, 0.25))));

            // (one of the two crossed parts is open, away from the crossed edges)
            int total = Applied(deep, false).crossed_left();
            Assert.Equal(3, total);
            foreach (int t in open.TriangleIndices().ToArray()) {
                var cut = new DMesh3(open);
                cut.RemoveTriangle(t);
                MeshRoundingRepair r = Applied(cut, true);
                // (without one of its triangles an edge is at the rim: not counted)
                if (r.RemainingCrossedContacts == 0)
                    continue;
                Assert.Equal(r.RemainingCrossedContacts, r.CrossedAtOpenParts);
                Assert.False(r.RemainingDefectLocated);
                ++cuts;
            }
            Assert.True(cuts > 0);

            // (a triangle on its own, far away: the mesh is open, the crossed parts are not)
            open.AppendTriangle(open.AppendVertex(new Vector3d(3, 0, 0)), open.AppendVertex(new Vector3d(4, 0, 0)), open.AppendVertex(new Vector3d(3, 1, 0)));
            Assert.Equal((3, 0), (Applied(open, false).RemainingCrossedContacts, Applied(open, false).CrossedAtOpenParts));

            DMesh3 tool = BooleanFuzzShapes.Box(new Vector3d(0.5, -1, -1), new Vector3d(2, 2, 2));
            var imprint = new ExactMeshImprint() { Target = new DMesh3(deep), Cutter = tool, StrictRounding = true };
            Assert.True(imprint.Compute(), imprint.Error);
            Assert.True(imprint.CurveEdges.Count > 0 && imprint.RoundingClean);
            Assert.Equal(3, imprint.Rounding.RemainingCrossedContacts);
        }

        /// <summary> two crossed pairs of parts, one part of the first pair with a hole that no triangle at a crossed edge has a side of: only the second pair is a defect, and its place is given </summary>
        [Fact]
        public void OnlyThePartsThatAreOpen_AreExcepted()
        {
            DMesh3 m = ManySheets(0, 2);
            Assert.Equal((6, 0), (Applied(m, false).RemainingCrossedContacts, Applied(m, false).CrossedAtOpenParts));
            int hole = m.TriangleIndices().First();
            Assert.True(m.GetTriCentroid(hole).x < 2);
            for (int k = 0; k < 2; ++k) {
                Assert.Equal(MeshResult.Ok, m.PokeTriangle(hole, out DMesh3.PokeTriangleInfo info));
                hole = info.new_t1;
            }
            Assert.Equal(MeshResult.Ok, m.RemoveTriangle(hole));
            MeshRoundingRepair r = Applied(m, false);
            Assert.Equal((6, 3, 3), (r.RemainingCrossedContacts, r.CrossedAtOpenParts, r.crossed_left()));
            Assert.True(r.RemainingDefectLocated && r.RemainingDefectAt.x > 2);
        }

        static MeshRoundingRepair Applied(DMesh3 mesh, bool clean)
        {
            MeshRoundingRepair r = RepairOf(new DMesh3(mesh));
            Assert.Equal(clean, r.Apply());
            Assert.Equal(clean, r.IsClean);
            return r;
        }

        // pairs of sheets side by side, the first ones too deep to be solved
        static DMesh3 ManySheets(int solvable, int deep)
        {
            var m = new DMesh3();
            for (int i = 0; i < deep + solvable; ++i)
                MeshEditor.Append(m, BooleanFuzzShapes.Map(TwoSheets(i < deep ? 0.05 : 1.0 / (1L << 20), new Vector3d(0, 0.25, 0.25)), p => p + 4 * i * Vector3d.AxisX));
            return m;
        }

        // two cones on both sides of one grid of n x n squares, turned as a whole. They touch in the whole grid, but some inner vertices of the second
        // one (never two next to each other) are inside the first by a random depth from 2^-shallow down to 2^-(shallow + span)
        static DMesh3 TouchingGrids(int seed, double shallow, double span)
        {
            var r = new Random(seed);
            int n = r.Next(3, 6), corners = (n + 1) * (n + 1);
            var turn = new Quaterniond(new Vector3d(r.NextDouble() - 0.5, r.NextDouble() - 0.5, r.NextDouble() + 0.5).Normalized, 360 * r.NextDouble());
            int Id(int i, int j) => i * (n + 1) + j;
            var depth = new double[corners];
            for (int i = 1; i < n; ++i)
                for (int j = 1; j < n; ++j)
                    if (r.NextDouble() < 0.5 && depth[Id(i - 1, j)] == 0 && depth[Id(i, j - 1)] == 0 && depth[Id(i - 1, j - 1)] == 0)
                        depth[Id(i, j)] = Math.Pow(2, -shallow - span * r.NextDouble());
            Vector3d[] grid = Enumerable.Range(0, corners).Select(v => new Vector3d(0, (v / (n + 1) + 0.3 * (r.NextDouble() - 0.5)) / n, (v % (n + 1) + 0.3 * (r.NextDouble() - 0.5)) / n)).ToArray();
            var m = new DMesh3();
            foreach (int side in new[] { 1, -1 }) {
                int o = m.VertexCount;
                for (int v = 0; v < corners; ++v)
                    m.AppendVertex(turn * (grid[v] + (side < 0 ? depth[v] : 0) * Vector3d.AxisX));
                int apex = m.AppendVertex(turn * new Vector3d(side, 0.5, 0.5));
                void Add(int a, int b, int c) => m.AppendTriangle(a, side < 0 ? b : c, side < 0 ? c : b);
                for (int i = 0; i < n; ++i) {
                    for (int j = 0; j < n; ++j) {
                        Add(o + Id(i, j), o + Id(i + 1, j), o + Id(i + 1, j + 1));
                        Add(o + Id(i, j), o + Id(i + 1, j + 1), o + Id(i, j + 1));
                    }
                    Add(o + Id(i + 1, 0), o + Id(i, 0), apex);
                    Add(o + Id(i, n), o + Id(i + 1, n), apex);
                    Add(o + Id(0, i), o + Id(0, i + 1), apex);
                    Add(o + Id(n, i + 1), o + Id(n, i), apex);
                }
            }
            return m;
        }

        /// <summary>
        /// many crossed edges next to each other: the count left is that of the other implementation, and the result is the one with every position
        /// searched again after every move. In the first seeds some edges at a moved position stay crossed; in the last ones a move makes another one
        /// possible at a position searched before
        /// </summary>
        [Theory]
        [InlineData(18, 3, new[] { 0, 69, 111, 121, 134, 1560, 3482, 13558 })] [InlineData(17.5, 1.5, new[] { 30108, 30156, 33266, 33272 })]
        public void NeighbouringCrossedEdges_WhatIsNotSearchedAgainChangesNothing(double shallow, double span, int[] seeds)
        {
            foreach (int seed in seeds) {
                DMesh3 m = TouchingGrids(seed, shallow, span), all = new DMesh3(m);
                MeshRoundingRepair r = RepairOf(m), s = RepairOf(all);
                bool clean = r.Apply();
                MeshRoundingRepair.ContactOrderSearchAllOnThisThread = true;
                try { Assert.Equal(clean, s.Apply()); } finally { MeshRoundingRepair.ContactOrderSearchAllOnThisThread = false; }
                Assert.Equal("", BooleanFuzzCheck.SameBits(all, m, 1));
                Assert.Equal((s.InitialCrossedContacts, s.RemainingCrossedContacts, s.ContactOrderMoves), (r.InitialCrossedContacts, r.RemainingCrossedContacts, r.ContactOrderMoves));
                Assert.True(r.ContactOrderTests <= s.ContactOrderTests);
                Assert.Equal(ContactEdgeOrder.WrongEdges(m), r.RemainingCrossedContacts);
                Assert.Equal(r.RemainingCrossedContacts == 0, clean);
                Assert.True(r.ContactOrderMoves > 0, seed + " no move");
            }
        }

        /// <summary>
        /// the work grows with the number of crossed edges, not with its square: a move looks again only at the edges at its position, and an
        /// edge that cannot be solved is searched once, not once per move elsewhere (it was 17.8 s for the 10 deep pairs and 100 others)
        /// </summary>
        [Fact]
        public void ManyCrossedEdges_TheWorkIsLinear()
        {
            long Work(int solvable, int deep)
            {
                DMesh3 m = ManySheets(solvable, deep);
                MeshRoundingRepair r = RepairOf(m);
                Assert.Equal(deep == 0, r.Apply());
                Assert.Equal(3 * (solvable + deep), r.InitialCrossedContacts);
                Assert.Equal(3 * deep, r.RemainingCrossedContacts);
                Assert.Equal(solvable, r.ContactOrderMoves);
                Assert.Equal(3 * deep, ContactEdgeOrder.WrongEdges(m));
                Assert.Equal("", BooleanOracle.CleanReason(m));
                // (every test counts as a pair test of the budget)
                Assert.True(r.ScanUnits >= (r.ContactOrderTests - 4 * r.ContactOrderMoves) * MeshRoundingRepair.ScanWeight);
                return r.ContactOrderTests;
            }
            long one = Work(1, 0), deepOne = Work(0, 1);
            // (the three crossed edges of a pair share their positions; each position is searched once per set of directions, not once per edge)
            Assert.InRange(deepOne, 1, 20000);
            Assert.InRange(Work(400, 0), one, 440 * one);
            Assert.InRange(Work(100, 10), one, 110 * one + 11 * deepOne);
        }

        /// <summary> the limits: with one evaluation per crossed edge, or a budget of pair tests that is used up, the edges are left and counted </summary>
        [Fact]
        public void AtItsLimits_TheStageStops()
        {
            DMesh3 m = ManySheets(0, 4);
            MeshRoundingRepair full = RepairOf(new DMesh3(m)), limited = RepairOf(new DMesh3(m));
            Assert.False(full.Apply());
            limited.MaxPairTests = 2000;
            Assert.False(limited.Apply());
            Assert.False(limited.EvaluationLimitReached);
            Assert.InRange(limited.ContactOrderTests, 1, 2000);
            Assert.True(full.ContactOrderTests > 4 * limited.ContactOrderTests);
            Assert.Equal(12, limited.RemainingCrossedContacts);
            // (two crossed edges, solved with the seventh evaluation: see ACrossingInAContactEdge_IsRepaired)
            MeshRoundingRepair.ContactOrderEvaluationsOnThisThread = 1;
            try {
                ExactMeshBoolean one = Run(BooleanManySolidsCases.Make("near", 1485, out _), "odd");
                Assert.True(one.RoundingClean && one.Rounding.RemainingCrossedContacts == 0);     // (the step for what the stage leaves)
                one = Run(BooleanManySolidsCases.Make("near", 1485, out _), "odd", false);
                Assert.True(one.RoundingClean == false && one.Rounding.RemainingCrossedContacts > 0);
            } finally {
                MeshRoundingRepair.ContactOrderEvaluationsOnThisThread = 0;
            }
        }

        /// <summary> around the rim of an open sheet inside and outside are not defined: it is not counted </summary>
        [Fact]
        public void TheRimOfAnOpenSheet_IsNotCounted()
        {
            var m = new DMesh3();
            // (three triangles at the edge 0 z, each with its own vertices, two of them through it in one direction side by side)
            foreach (Vector3d far in new[] { new Vector3d(1, 0, 0), new Vector3d(1, 1, 0), new Vector3d(-1, 0.5, 0) })
                m.AppendTriangle(m.AppendVertex(Vector3d.Zero), m.AppendVertex(Vector3d.AxisZ), m.AppendVertex(far));
            MeshRoundingRepair r = RepairOf(m);
            r.Apply();
            Assert.True(ContactEdgeOrder.WrongEdges(m) > 0);
            Assert.Equal(0, r.InitialCrossedContacts);
        }
    }
}
