using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// ExactMeshBoolean.RoundingLeftoverCure (#3913, docs/internal/design/SAFE_ROUNDING.md section 9.8): what the rounding leaves, mostly on open surfaces, removed by
    /// moving whole points, those at open edges too. The states: unions of an open wavy sheet with holes and copies of it turned a little (nearly coplanar everywhere),
    /// and solids of BooleanManySolidsCases that touch; the seeds were found by a search
    /// </summary>
    public class RoundingLeftoverCureTests
    {
        // Rodrigues with the vector t * axis (no sine, cosine or square root: the same on every platform)
        static Vector3d Turn(Vector3d p, Vector3d axis, double t)
        {
            Vector3d k = t * axis, c = k.Cross(p);
            return p + 2 / (1 + k.Dot(k)) * (c + k.Cross(c));
        }

        static Vector3d Axis(Random r) { return new Vector3d(r.NextDouble() - .5, r.NextDouble() - .5, r.NextDouble() - .5); }

        // m turned, on coordinates of 24 bits; far: moved there, on the coordinates that a double has there
        static DMesh3 Moved(DMesh3 m, double far, Func<Vector3d, Vector3d> f)
        {
            var shift = new Vector3d(far, 1.3 * far, .7 * far);
            var r = new DMesh3(m);
            foreach (int v in r.VertexIndices()) {
                Vector3d p = f(r.GetVertex(v));
                r.SetVertex(v, far > 0 ? p + shift - shift : new Vector3d((float)p.x, (float)p.y, (float)p.z));
            }
            return r;
        }

        /// <summary> a case: the sheet of the seed, copies of it turned by at most small (tangent of half the angle), and where they lie </summary>
        public struct Case
        {
            public int Seed, Copies;
            public double Small, Far;
        }

        static readonly Dictionary<string, Case> Cases = new Dictionary<string, Case> {
            // a triangle too small at the rim; three; a contact the rounding made; a crossing; a group that only the walk repairs, twice
            { "rim", new Case { Seed = 16, Copies = 1, Small = 2e-4 } },
            { "three", new Case { Seed = 32, Copies = 1, Small = 2e-4 } },
            { "contact", new Case { Seed = 39, Copies = 4, Small = 1e-6 } },
            { "crossing", new Case { Seed = 32, Copies = 4, Small = 1e-6, Far = 1e3 } },
            { "walk", new Case { Seed = 15, Copies = 7, Small = 2e-4 } },
            { "walk2", new Case { Seed = 18, Copies = 4, Small = 1e-6 } },
            // a cure beside crossed contact edges of an open part
            { "open contact", new Case { Seed = 54, Copies = 4, Small = 1e-6 } },
            // two of its triangles have two corners at one point, which no move of points opens
            { "point", new Case { Seed = 72, Copies = 7, Small = 2e-4 } },
        };

        internal static DMesh3[] Sheets(Case c)
        {
            var r = new Random(c.Seed);
            int n = 4 + r.Next(8);
            var m = new DMesh3();
            double fx = 3 * r.NextDouble(), fy = 3 * r.NextDouble();
            for (int y = 0; y <= n; ++y)
                for (int x = 0; x <= n; ++x) {
                    double w = (fx * x + fy * y) % 2 - 1;
                    m.AppendVertex(new Vector3d(x / (double)n - .5, y / (double)n - .5, 0.2 * w * (1 - Math.Abs(w))));
                }
            for (int y = 0; y < n; ++y)
                for (int x = 0; x < n; ++x) {
                    if (r.Next(10) == 0)
                        continue;
                    int a = y * (n + 1) + x;
                    m.AppendTriangle(a, a + 1, a + n + 2);
                    m.AppendTriangle(a, a + n + 2, a + n + 1);
                }
            Vector3d frame = Axis(r);
            double turn = 4 * r.NextDouble();
            m = Moved(m, c.Far, p => Turn(p, frame, turn));
            var turned = new DMesh3();
            for (int k = 0; k < c.Copies; ++k) {
                Vector3d axis = Axis(r);
                double small = c.Small / (1 << r.Next(10));
                MeshEditor.Append(turned, Moved(m, c.Far, p => Turn(p, axis, small)));
            }
            foreach (DMesh3 x in new[] { m, turned })
                foreach (int v in x.VertexIndices())
                    x.SetVertex(v, x.GetVertex(v) + new Vector3d(c.Far, 1.3 * c.Far, .7 * c.Far));
            return new[] { m, turned };
        }

        internal static ExactMeshBoolean Operation(DMesh3[] ab, bool cure)
        {
            return new ExactMeshBoolean(ab[0], ab[1], ExactMeshBoolean.Operations.Union) { AllowOpenMeshes = true, RoundingConflictSearch = true, RoundingLeftoverCure = cure };
        }

        static ExactMeshBoolean Union(DMesh3[] ab, bool cure, Action<ExactMeshBoolean> set = null)
        {
            ExactMeshBoolean op = Operation(ab, cure);
            set?.Invoke(op);
            Assert.True(op.Compute(), op.Error);
            return op;
        }

        static ExactMeshBoolean Union(string name, bool cure, Action<ExactMeshBoolean> set = null) { return Union(Sheets(Cases[name]), cure, set); }

        // the pairs of triangles that meet beyond what they share, vertices at one position taken as shared: all pairs, exact, without the repair's structures
        static int Crossing(DMesh3 m)
        {
            var first = new Dictionary<Vector3d, int>();
            foreach (int v in m.VertexIndices())
                if (first.ContainsKey(m.GetVertex(v)) == false)
                    first[m.GetVertex(v)] = v;
            int[] ids = m.TriangleIndices().ToArray();
            AxisAlignedBox3d[] box = ids.Select(t => m.GetTriBounds(t)).ToArray();
            Triangle3d[] tri = ids.Select(t => { Index3i v = m.GetTriangle(t); return new Triangle3d(m.GetVertex(v.a), m.GetVertex(v.b), m.GetVertex(v.c)); }).ToArray();
            Index3i[] at = tri.Select(t => new Index3i(first[t.V0], first[t.V1], first[t.V2])).ToArray();
            int n = 0;
            for (int i = 0; i < ids.Length; ++i)
                for (int j = i + 1; j < ids.Length; ++j)
                    if (box[i].Intersects(box[j]) && ExactTriangleIntersection.IntersectsBeyondShared(at[i], ref tri[i], at[j], ref tri[j]))
                        ++n;
            return n;
        }

        // the smallest area of a triangle, over the limit of the check
        static double SmallestArea(DMesh3 m) { return m.TriangleIndices().Min(t => m.GetTriArea(t)) / (1e-12 * m.CachedBounds.Diagonal.LengthSquared); }

        // positions with vertices of two exact points
        static int Contacts(ExactMeshBoolean op)
        {
            return op.Result.VertexIndices().GroupBy(v => op.Result.GetVertex(v)).Count(g => g.Select(v => op.Rounding.PointIdF(v)).Distinct().Count() > 1);
        }

        static void AssertClean(ExactMeshBoolean op, string what = "")
        {
            MeshRoundingRepair r = op.Rounding;
            Assert.True(op.RoundingClean && r.IsClean, what + " " + r.NotCleanReason);
            Assert.True(op.Result.TriangleCount > 0 && Invariance.AllFinite(op.Result) && op.Result.CheckValidity(eFailMode: FailMode.ReturnOnly), what);
            Assert.Equal(0, Crossing(op.Result));
            Assert.True(SmallestArea(op.Result) >= 1, what);
            Assert.True(r.MaxDrift <= r.MaxLength, what);
        }

        // the cure moved points and changed nothing else; what was one position of one exact point still is; and the recorded bound of every vertex holds
        static void AssertOnlyPointsMoved(ExactMeshBoolean off, ExactMeshBoolean on)
        {
            DMesh3 x = off.Result, y = on.Result;
            MeshRoundingRepair r = on.Rounding;
            Assert.Equal(x.VertexCount, y.VertexCount);
            Assert.Equal(x.TriangleCount, y.TriangleCount);
            Assert.All(x.TriangleIndices(), t => Assert.Equal(x.GetTriangle(t), y.GetTriangle(t)));
            foreach (var g in x.VertexIndices().GroupBy(v => new Tuple<Vector3d, int>(x.GetVertex(v), r.PointIdF(v))))
                Assert.Single(g.Select(v => y.GetVertex(v)).Distinct());
            Assert.All(y.VertexIndices(), v => Assert.True(r.TrianglesBoundForTests(v, y.GetVertex(v)) <= r.MaxDrift));
            int moved = x.VertexIndices().Count(v => x.GetVertex(v) != y.GetVertex(v));
            Assert.InRange(moved, 1, r.JointSampleMoves);
        }

        static int MovedAtOpenEdges(ExactMeshBoolean off, ExactMeshBoolean on)
        {
            return off.Result.VertexIndices().Count(v => off.Result.IsBoundaryVertex(v) && off.Result.GetVertex(v) != on.Result.GetVertex(v));
        }

        [Theory]
        [InlineData("rim", 1, 0, 0)]
        [InlineData("three", 3, 0, 0)]
        [InlineData("contact", 1, 0, 1)]
        [InlineData("crossing", 8, 1, 0)]
        [InlineData("walk", 12, 0, 0)]
        [InlineData("walk2", 4, 0, 0)]
        public void LeftOnOpenSheets_CleanWithTheCure(string name, int degenerate, int crossings, int contacts)
        {
            ExactMeshBoolean off = Union(name, false), on = Union(name, true);
            Assert.False(off.RoundingClean);
            Assert.Equal(degenerate, off.Rounding.RemainingDegenerate);
            Assert.Equal(crossings, off.Rounding.RemainingIntersections);
            Assert.Equal(contacts, off.Rounding.RemainingFalseContacts);
            Assert.Equal(0, off.Rounding.OpenEdgePairTests + off.Rounding.PointWalkRepairs);
            Assert.False(off.Result.IsClosed());
            AssertClean(on, name);
            Assert.Equal(0, Contacts(on));
            AssertOnlyPointsMoved(off, on);
            Assert.True(MovedAtOpenEdges(off, on) > 0);
            Assert.InRange(on.Rounding.OpenEdgePairTests, 1, on.RoundingLeftoverCureMaxPairTests);
            // (the work is on top of the repair's own limit)
            Assert.Equal(off.Rounding.PairBudget + on.Rounding.OpenEdgePairTests + on.Rounding.SmallestMovePairTests, on.Rounding.PairBudget);
            Assert.Equal(name.StartsWith("walk") || name == "crossing", on.Rounding.PointWalkRepairs > 0);
        }

        // solids that touch, in an odd number of them
        static ExactMeshBoolean Odd(string family, int seed, bool cure, long most = 12500000, bool search = true)
        {
            List<DMesh3> solids = BooleanManySolidsCases.Make(family, seed, out _).ToList();
            var op = new ExactMeshBoolean(solids, w => w.Count(x => x > 0) % 2 == 1) { RoundingConflictSearch = search, RoundingLeftoverCure = cure, RoundingLeftoverCureMaxPairTests = most };
            Assert.True(op.Compute(), op.Error);
            return op;
        }

        [Theory]
        [InlineData("near", 1146, 0, 2, 1)]
        [InlineData("near", 938, 0, 0, 1)]
        [InlineData("near", 1103, 1, 0, 0)]
        [InlineData("near", 1634, 2, 0, 0)]
        public void LeftOnSolids_CleanWithTheCure(string family, int seed, int degenerate, int crossings, int contacts)
        {
            ExactMeshBoolean off = Odd(family, seed, false), on = Odd(family, seed, true);
            Assert.Equal(degenerate, off.Rounding.RemainingDegenerate);
            Assert.Equal(crossings, off.Rounding.RemainingIntersections);
            Assert.Equal(contacts, off.Rounding.RemainingFalseContacts);
            AssertClean(on);
            // (it goes on where the repair ended: no second repair from the exact result)
            Assert.False(on.Counts.ContainsKey("rounding_leftover_cure"));
            AssertOnlyPointsMoved(off, on);
            Assert.True(on.Result.IsClosed());
            Assert.Equal("", BooleanOracle.CleanReason(on.Result));
            Assert.Equal(0, ContactEdgeOrder.WrongEdges(on.Result));
            // the volume stays, within the bound over the surface
            double area = on.Result.TriangleIndices().Sum(t => on.Result.GetTriArea(t));
            Assert.InRange(Math.Abs(Volume(on.Result) - Volume(off.Result)), 0, on.Rounding.MaxLength * area);
        }

        // the largest move of a vertex between two results with the same vertices, over the bound
        static double LargestMove(ExactMeshBoolean from, ExactMeshBoolean to)
        {
            return from.Result.VertexIndices().Max(v => from.Result.GetVertex(v).Distance(to.Result.GetVertex(v))) / to.Rounding.MaxLength;
        }

        static T FirstMoves<T>(Func<T> f)
        {
            MeshRoundingRepair.FirstMovesOnThisThread = true;
            try {
                return f();
            } finally {
                MeshRoundingRepair.FirstMovesOnThisThread = false;
            }
        }

        static int Moved(ExactMeshBoolean from, ExactMeshBoolean to) { return from.Result.VertexIndices().Count(v => from.Result.GetVertex(v) != to.Result.GetVertex(v)); }

        /// <summary>
        /// the cure moves no farther than it needs to (#4491): the first move that works is up to the bound long and changes the volume; what stays of it is the size of the defect
        /// </summary>
        [Theory]
        [InlineData(938)]
        [InlineData(1103)]
        [InlineData(1634)]
        // (two points that can go back only together)
        [InlineData(68)]
        public void OnSolids_TheMovesAreSmall(int seed)
        {
            ExactMeshBoolean off = Odd("near", seed, false), first = FirstMoves(() => Odd("near", seed, true)), on = Odd("near", seed, true);
            AssertClean(first);
            AssertClean(on);
            Assert.True(LargestMove(off, first) > 0.05, LargestMove(off, first) + " of the bound");
            Assert.True(LargestMove(off, on) < 1e-3 * LargestMove(off, first), LargestMove(off, on) + " of the bound");
            Assert.True(Math.Abs(Volume(on.Result) - Volume(off.Result)) <= 1e-3 * Math.Abs(Volume(first.Result) - Volume(off.Result)));
            Assert.True(Moved(off, on) < Moved(off, first) && on.Rounding.SmallerMoves > 0 && first.Rounding.SmallerMoves == 0);
            // (the reused instance, and the work it took)
            Assert.InRange(on.Rounding.SmallestMovePairTests, 1, 100000);
            DMesh3 again = new DMesh3(on.Result);
            Assert.True(on.Compute());
            Assert.Equal("", Invariance.Difference(again, on.Result));
        }

        /// <summary> a triangle far smaller than the bound needs a move of its own size: the points around it go back, each by itself, and it stays above the limit </summary>
        [Theory]
        [InlineData("rim")]
        [InlineData("three")]
        [InlineData("contact")]
        [InlineData("crossing")]
        [InlineData("walk")]
        [InlineData("walk2")]
        [InlineData("open contact")]
        public void OnOpenSheets_OnlyThePointsThatMustMoveDo(string name)
        {
            // (the open contact needs more than the default limit)
            Action<ExactMeshBoolean> most = op => op.RoundingLeftoverCureMaxPairTests = 1000000;
            ExactMeshBoolean off = Union(name, false), first = FirstMoves(() => Union(name, true, most)), on = Union(name, true, most);
            AssertClean(on);
            Assert.True(LargestMove(off, on) <= LargestMove(off, first));
            Assert.True(Moved(off, on) < 0.8 * Moved(off, first), Moved(off, on) + " of " + Moved(off, first));
            Assert.True(SmallestArea(on.Result) >= 1);
        }

        static double Volume(DMesh3 m)
        {
            Vector3d o = m.VertexIndices().Select(v => m.GetVertex(v)).First();
            return m.TriangleIndices().Sum(t => {
                Index3i v = m.GetTriangle(t);
                return (m.GetVertex(v.a) - o).Dot((m.GetVertex(v.b) - o).Cross(m.GetVertex(v.c) - o)) / 6;
            });
        }

        /// <summary> sheets crossed in an edge where solids touch (section 9.3): with that stage's own moves off, the cure removes them </summary>
        [Theory]
        [InlineData("near", 1392)]
        [InlineData("near", 1485)]
        [InlineData("hollow", 1996)]
        public void CrossedContacts_CleanWithTheCure(string family, int seed)
        {
            MeshRoundingRepair.NoContactOrderOnThisThread = true;
            try {
                // (off without the search: that switches off the last step for crossed contacts of every Boolean too, #3379)
                ExactMeshBoolean off = Odd(family, seed, false, search: false), on = Odd(family, seed, true);
                int crossed = ContactEdgeOrder.WrongEdges(off.Result);
                Assert.True(crossed > 0 && off.RoundingClean == false);
                Assert.Equal(crossed, off.Rounding.RemainingCrossedContacts);
                Assert.Equal(crossed, on.Rounding.InitialCrossedContacts);
                Assert.Equal(0, on.Rounding.RemainingCrossedContacts);
                AssertClean(on);
                AssertOnlyPointsMoved(off, on);
                Assert.Equal(0, ContactEdgeOrder.WrongEdges(on.Result));
                Assert.Equal("", BooleanOracle.CleanReason(on.Result));
            } finally {
                MeshRoundingRepair.NoContactOrderOnThisThread = false;
            }
        }

        /// <summary> the walk finds a state without defects that the last checks refuse (it threw there): it goes on from another one, and the defect is reported </summary>
        [Fact]
        public void AStateThatTheLastChecksRefuse_IsNotTheEnd()
        {
            MeshRoundingRepair.NoContactOrderOnThisThread = true;
            try {
                List<DMesh3> solids = BooleanManySolidsCases.Make("hollow", 1787, out _).ToList();
                var op = new ExactMeshBoolean(solids, w => w.All(x => x > 0)) { RoundingConflictSearch = true, RoundingLeftoverCure = true, RoundingLeftoverCureMaxPairTests = 600000 };
                Assert.True(op.Compute(), op.Error);
                Assert.False(op.RoundingClean);
                Assert.Equal(1, op.Rounding.RemainingCrossedContacts);
                Assert.Equal(1, ContactEdgeOrder.WrongEdges(op.Result));
                Assert.Equal(0, Crossing(op.Result));
            } finally {
                MeshRoundingRepair.NoContactOrderOnThisThread = false;
            }
        }

        [Fact]
        public void ACleanResult_IsTheSameWithTheCure()
        {
            int clean = 0, left = 0;
            for (int seed = 0; seed < 40; ++seed) {
                DMesh3[] ab = Sheets(new Case { Seed = seed, Copies = 1, Small = 2e-4 });
                ExactMeshBoolean off = Union(ab, false), on = Union(ab, true);
                if (off.RoundingClean == false) {
                    ++left;
                    AssertClean(on, "seed " + seed);
                    continue;
                }
                ++clean;
                Assert.Equal("", Invariance.Difference(off.Result, on.Result));
                Assert.Equal(0, on.Rounding.OpenEdgePairTests);
            }
            Assert.True(clean >= 25 && left >= 5, clean + " " + left);
        }

        /// <summary> on by default (#4491), with the conflict search; off where the cure or the conflict search is switched off, and in the repair used directly </summary>
        [Fact]
        public void OnByDefault_OffWithoutTheConflictSearch()
        {
            DMesh3[] ab = Sheets(Cases["rim"]);
            var op = new ExactMeshBoolean(ab[0], ab[1], ExactMeshBoolean.Operations.Union) { AllowOpenMeshes = true };
            Assert.True(op.RoundingLeftoverCure == null && op.RoundingConflictSearch == null);
            Assert.False(new MeshRoundingRepair(ab[0]).MovePointsAtOpenEdges);
            Assert.True(op.Compute());
            Assert.True(op.RoundingClean && op.Rounding.MovePointsAtOpenEdges);
            var first = new DMesh3(op.Result);
            foreach ((bool? cure, bool? search, bool on) in new (bool?, bool?, bool)[] { (false, null, false), (null, false, false), (false, true, false), (true, null, true), (null, true, true), (null, null, true) }) {
                op.RoundingLeftoverCure = cure;
                op.RoundingConflictSearch = search;
                Assert.True(op.Compute());
                Assert.True(on == op.RoundingClean && on == op.Rounding.MovePointsAtOpenEdges && on == op.Counts.ContainsKey("rounding_leftover_pair_tests"), cure + " " + search);
                if (on)
                    Assert.Equal("", Invariance.Difference(first, op.Result));
            }
        }

        /// <summary> what the cure leaves is not repaired from the start again, by the orders for crossed sheets either, and its many small repairs share one search tree </summary>
        [Fact]
        public void WhatTheCureLeaves_IsNotRepairedAgain()
        {
            ExactMeshBoolean some = Union("crossing", true, op => op.RoundingLeftoverCureMaxPairTests = 100000);
            Assert.True(some.Rounding.RemainingDegenerate > 0 && some.Rounding.RemainingIntersections == 0 && some.Rounding.InitialCrossedContacts > 0, some.Rounding.NotCleanReason);
            Assert.Equal(0, some.RetryRunsForTests);
            Assert.False(some.Counts.ContainsKey("rounding_leftover_cure"));
            Assert.InRange(some.Rounding.KeptTreeSearches, 5, 100);
        }

        /// <summary> a crossing or a contact gets the cure first; the searches of RoundingConflictSearch, where the call has them off, only for what it leaves </summary>
        [Fact]
        public void TheOtherSearches_DoNotRunBeforeTheCure()
        {
            Func<bool, ExactMeshBoolean> run = (cure) => {
                var op = new ExactMeshBoolean(BooleanManySolidsCases.Make("hollow", 2555, out _).ToList(), w => w.Count(x => x > 0) % 2 == 1) { RoundingLeftoverCure = cure };
                Assert.True(op.Compute(), op.Error);
                return op;
            };
            ExactMeshBoolean off = run(false), on = run(true);
            Assert.True(off.Rounding.RemainingFalseContacts > 0 && off.Rounding.ConflictSearchProposals == 0);
            Assert.False(on.Rounding.ConflictSearch);
            Assert.True(on.Rounding.OpenEdgePairTests > 0 && on.Rounding.ConflictSearchProposals == 0);
            AssertClean(on);
        }

        /// <summary> what other steps can answer is left to them, and too much of it is not tried after them either </summary>
        [Fact]
        public void WhatOthersCanAnswer_IsLeftToThem()
        {
            ExactMeshBoolean off = Union("walk", false);
            Func<int, int, MeshRoundingRepair> repair = (leave, most) => Again(off, r => { r.LeaveDegenerateToOthers = leave; r.OpenEdgeMaxDefects = most; });
            MeshRoundingRepair left = repair(12, 12), tooMuch = repair(12, 11), tried = repair(11, 12);
            Assert.True(left.OpenEdgesLeftToOthers && left.OpenEdgePairTests == 0 && left.RemainingDegenerate == 12);
            Assert.False(tooMuch.OpenEdgesLeftToOthers);
            Assert.True(tried.IsClean && tried.OpenEdgesLeftToOthers == false, tried.NotCleanReason);
        }

        /// <summary> triangles that no move can open: the others are repaired by moves, those are taken out (#4491), and little work is spent on them </summary>
        [Fact]
        public void TrianglesAtOnePoint_AreTakenOut()
        {
            ExactMeshBoolean off = Union("point", false), on = Union("point", true);
            Assert.Equal(13, off.Rounding.RemainingDegenerate);
            Assert.True(on.RoundingClean, on.Rounding.NotCleanReason);
            Assert.Equal(2, on.Rounding.PointTrianglesRemoved);
            Assert.Equal(off.Result.TriangleCount - 2, on.Result.TriangleCount);
            Assert.InRange(on.Rounding.OpenEdgePairTests, 1, 10000);
            Assert.Equal(0, Crossing(on.Result));
            Assert.All(on.Result.TriangleIndices(), t => Assert.True(on.Result.GetTriArea(t) > 0));
            Assert.True(on.Result.CheckValidity(eFailMode: FailMode.ReturnOnly) && on.Rounding.MaxDrift <= on.Rounding.MaxLength);
        }

        [Fact]
        public void TheWork_IsLimited()
        {
            // no limit left: as without the cure
            ExactMeshBoolean off = Union("walk", false), none = Union("walk", true, op => op.RoundingLeftoverCureMaxPairTests = 0);
            Assert.Equal("", Invariance.Difference(off.Result, none.Result));
            Assert.Equal(off.Rounding.NotCleanReason, none.Rounding.NotCleanReason);
            // too little: it stops there, and says that the result is not clean
            ExactMeshBoolean some = Union("walk", true, op => op.RoundingLeftoverCureMaxPairTests = 10000);
            Assert.False(some.RoundingClean);
            Assert.InRange(some.Rounding.OpenEdgePairTests, 10000, 10100);
            Assert.InRange(some.Rounding.RemainingDegenerate, 1, off.Rounding.RemainingDegenerate - 1);
            Assert.True(some.Rounding.MaxDrift <= some.Rounding.MaxLength);
        }

        /// <summary>
        /// less work than the default is enough: the sample may not cross a contact edge that is not (1404, else the cure needs 2.1 instead of 1.5 million tests), and the walk sees the
        /// crossings between the triangles it moved (else it makes states that are not better)
        /// </summary>
        [Fact]
        public void LittleWork_IsEnough()
        {
            ExactMeshBoolean solids = Odd("hollow", 1404, true, most: 1800000), sheets = Union("walk2", true, op => op.RoundingLeftoverCureMaxPairTests = 400000);
            AssertClean(solids);
            AssertClean(sheets);
            Assert.True(sheets.Rounding.PointWalkRepairs > 0);
            // (contact edges of open parts may cross in the exact result too: they hold no move back)
            AssertClean(Union("open contact", true, op => op.RoundingLeftoverCureMaxPairTests = 1000000));
        }

        /// <summary> most proposals are refused before any pair test: they count too, or a cure that fails would take far longer than its limit says </summary>
        [Fact]
        public void RefusedProposals_CostWork()
        {
            ExactMeshBoolean off = Union("walk", false), on = Union("walk", true);
            long proposals = on.Rounding.JointSampleProposals - off.Rounding.JointSampleProposals;
            Assert.True(proposals > 1000, proposals + " proposals");
            // (one test each, and one more for every two triangles moved: a point has several)
            Assert.True(on.Rounding.OpenEdgePairTests > 3 * proposals, on.Rounding.OpenEdgePairTests + " tests for " + proposals + " proposals");
            // the steps of a walk as well: 2,902 of them here, with 6 triangles each on average (820,815 tests without that)
            on = Odd("near", 905, true, most: 1000000);
            AssertClean(on);
            Assert.InRange(on.Rounding.OpenEdgePairTests, 830000, 850000);
        }

        /// <summary> a walk that does not remove all defects of a group still makes the state with the fewest </summary>
        [Fact]
        public void APartOfTheDefects_IsRemovedToo()
        {
            ExactMeshBoolean off = Odd("near", 905, false), on = Odd("near", 905, true, most: 750000);
            Assert.False(on.RoundingClean);
            Assert.Equal(1, on.Rounding.PointWalkRepairs);
            Assert.Equal(1, on.Rounding.RemainingDegenerate);
            Assert.Equal(3, off.Rounding.RemainingDegenerate);
            Assert.Equal(0, Crossing(on.Result));
            Assert.True(on.Rounding.MaxDrift <= on.Rounding.MaxLength);
            AssertOnlyPointsMoved(off, on);
        }

        /// <summary> the run for the crossed contacts has what the first run left of the limit </summary>
        [Fact]
        public void TheWork_IsLimitedOverBothRuns()
        {
            MeshRoundingRepair.NoContactOrderOnThisThread = true;
            try {
                Func<long, ExactMeshBoolean> run = (limit) => {
                    var op = new ExactMeshBoolean(BooleanManySolidsCases.Make("hollow", 2555, out _).ToList(), w => w.Count(x => x > 0) % 2 == 1) { RoundingConflictSearch = true, RoundingLeftoverCure = true, RoundingLeftoverCureMaxPairTests = limit };
                    Assert.True(op.Compute(), op.Error);
                    return op;
                };
                ExactMeshBoolean all = run(100000);
                Assert.True(all.RoundingClean && all.Rounding.OpenEdgePairTests > 2000, all.Rounding.NotCleanReason + " " + all.Rounding.OpenEdgePairTests);
                // too little for both runs together: no fewer defects, so the result without the cure stays
                foreach (long limit in new[] { 0, 1500, 9 * all.Rounding.OpenEdgePairTests / 10 }) {
                    ExactMeshBoolean some = run(limit);
                    Assert.False(some.RoundingClean, limit + " of " + all.Rounding.OpenEdgePairTests);
                    Assert.False(some.Counts.ContainsKey("rounding_leftover_cure"));
                    // (the work of the try is told all the same)
                    Assert.InRange(some.Counts["rounding_leftover_pair_tests"], limit == 0 ? 0 : 1, limit + 100);
                    Assert.Equal("", Invariance.Difference(run(0).Result, some.Result));
                }
            } finally {
                MeshRoundingRepair.NoContactOrderOnThisThread = false;
            }
        }

        // the cure alone, on what is left without it
        static MeshRoundingRepair Again(ExactMeshBoolean off, Action<MeshRoundingRepair> set)
        {
            var r = new MeshRoundingRepair(new DMesh3(off.Result)) { SharedPositionsTouch = true, ConflictSearch = true, MovePointsAtOpenEdges = true, PointIdF = off.Rounding.PointIdF };
            set(r);
            r.Apply();
            return r;
        }

        /// <summary> past its own limit the way back stops: the moves stay as they are, and the result is as clean </summary>
        [Fact]
        public void TheWayBack_HasItsOwnLimit()
        {
            ExactMeshBoolean off = Union("walk", false);
            MeshRoundingRepair all = Again(off, r => { }), some = Again(off, r => r.SmallestMoveMaxPairTests = 2000), none = Again(off, r => r.SmallestMoveMaxPairTests = 0);
            Assert.True(all.SmallestMovePairTests > 4000 && some.SmallestMovePairTests < 4000, all.SmallestMovePairTests + " and " + some.SmallestMovePairTests);
            Assert.True(all.SmallerMoves > some.SmallerMoves && some.SmallerMoves > none.SmallerMoves, all.SmallerMoves + ", " + some.SmallerMoves + ", " + none.SmallerMoves);
            Assert.True(all.IsClean && some.IsClean && none.IsClean);
        }

        /// <summary> a hard-fixed vertex keeps its whole point, and so does a vertex at a shared position whose exact point is not known </summary>
        [Fact]
        public void FixedAndUnknownPoints_Stay()
        {
            ExactMeshBoolean off = Union("walk", false);
            DMesh3 x = off.Result;
            Func<MeshRoundingRepair, HashSet<Vector3d>> moved = (r) => new HashSet<Vector3d>(x.VertexIndices().Where(v => x.GetVertex(v) != r.Mesh.GetVertex(v)).Select(v => x.GetVertex(v)));
            HashSet<Vector3d> free = moved(Again(off, r => { }));
            // (one vertex of each position that moves, and of these the positions of more than one vertex)
            var first = new HashSet<int>(x.VertexIndices().Where(v => free.Contains(x.GetVertex(v))).GroupBy(v => x.GetVertex(v)).Select(g => g.First()));
            var shared = new HashSet<int>(x.VertexIndices().Where(v => free.Contains(x.GetVertex(v))).GroupBy(v => x.GetVertex(v)).Where(g => g.Count() > 1).Select(g => g.First()));
            Assert.True(first.Count > shared.Count && shared.Count > 0);
            HashSet<Vector3d> withFixed = moved(Again(off, r => { r.OpenEdgeMaxPairTests = 200000; r.FixedHard = true; r.FixedVertexF = first.Contains; }));
            Assert.Empty(withFixed.Where(free.Contains));
            Func<int, int> id = off.Rounding.PointIdF;
            HashSet<Vector3d> withUnknown = moved(Again(off, r => { r.OpenEdgeMaxPairTests = 200000; r.PointIdF = v => shared.Contains(v) ? -1 : id(v); }));
            Assert.Empty(withUnknown.Where(p => shared.Any(v => x.GetVertex(v) == p)));
            Assert.NotEmpty(withUnknown);
        }

        [Fact]
        public void ATangle_IsNotTried()
        {
            ExactMeshBoolean off = Union("walk", false);
            Func<int, MeshRoundingRepair> repair = (most) => Again(off, r => r.OpenEdgeMaxDefects = most);
            MeshRoundingRepair tried = repair(12), not = repair(11);
            Assert.True(tried.IsClean && tried.OpenEdgePairTests > 0, tried.NotCleanReason);
            Assert.Equal(12, not.RemainingDegenerate);
            Assert.Equal(0, not.OpenEdgePairTests);
        }

        public static IEnumerable<object[]> FrameNames() { return Similarity.Names(); }

        [Theory]
        [MemberData(nameof(FrameNames))]
        public void IsInvariantUnderSimilarities(string frame)
        {
            Similarity s = Similarity.ByName(frame);
            foreach (string name in new[] { "contact", "walk" }) {
                ExactMeshBoolean op = Union(Sheets(Cases[name]).Select(m => Invariance.Transformed(m, s)).ToArray(), true);
                if (s.IsExact) {
                    ExactMeshBoolean reference = Union(name, true);
                    AssertClean(op, s.Name);
                    Assert.Equal(reference.Rounding.OpenEdgePairTests, op.Rounding.OpenEdgePairTests);
                    Assert.Equal(reference.Rounding.MaxDrift * s.Scale, op.Rounding.MaxDrift);
                    Assert.Equal("", Invariance.Difference(reference.Result, Invariance.MappedBack(op.Result, s)));
                } else if (op.RoundingClean)
                    AssertClean(op, s.Name);   // (another frame rounds the input differently: not this state)
                else
                    Assert.NotNull(op.Rounding.NotCleanReason);
            }
        }

        [Theory]
        [InlineData("contact")]
        [InlineData("crossing")]
        [InlineData("walk")]
        public void CheckMode_Serial_Repeated_AndReused_Same(string name)
        {
            ExactMeshBoolean op = Union(name, true);
            // (check mode: every bound, ghost, canonical id and near query against its slow reference; each throws)
            MeshRoundingRepair.CheckOnThisThread = true;
            try {
                Assert.Equal("", Invariance.Difference(op.Result, Union(name, true).Result));
            } finally {
                MeshRoundingRepair.CheckOnThisThread = false;
            }
            gParallel.SerialOnThisThread = true;
            try {
                Assert.Equal("", Invariance.Difference(op.Result, Union(name, true).Result));
            } finally {
                gParallel.SerialOnThisThread = false;
            }
            ExactMeshBoolean twice = Operation(Sheets(Cases[name]), true);
            for (int k = 0; k < 2; ++k) {
                Assert.True(twice.Compute(), twice.Error);
                Assert.Equal("", Invariance.Difference(op.Result, twice.Result));
                Assert.Equal(op.Rounding.OpenEdgePairTests, twice.Rounding.OpenEdgePairTests);
                Assert.Equal(op.Rounding.PointWalkRepairs, twice.Rounding.PointWalkRepairs);
            }
            // (the same repair instance once more finds nothing to do, and counts its last run)
            Assert.True(op.Rounding.Apply());
            Assert.Equal(0, op.Rounding.OpenEdgePairTests + op.Rounding.PointWalkRepairs);
        }

        /// <summary> with the retries: the cure comes after them, for what they leave (#4491) </summary>
        [Fact]
        public void WithRetryOrders_TheCureRunsLast()
        {
            ExactMeshBoolean on = Union("rim", true), both = Union("rim", true, op => op.RoundingRetryOrders = 3);
            AssertClean(both);
            Assert.Equal(3, both.RetryRunsForTests);
            Assert.Equal(1, both.Counts["rounding_leftover_cure"]);
            Assert.Equal("", Invariance.Difference(on.Result, both.Result));
            // (without the cure of crossed contacts, which puts it last as well)
            foreach (Action<ExactMeshBoolean> set in new Action<ExactMeshBoolean>[] { op => op.RoundingRetryOrders = 3, op => op.RoundingLastOrders = 3 }) {
                ExactMeshBoolean only = Union("rim", true, op => { op.RoundingConflictSearch = false; set(op); });
                AssertClean(only);
                Assert.Equal(1, only.Counts["rounding_leftover_cure"]);
            }
        }
    }
}
