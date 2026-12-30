using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// The joint sample stage of MeshRoundingRepair (#2978, docs/internal/design/SAFE_ROUNDING.md section 9.5): several vertices around a defect moved at once,
    /// where no single move and no pair of the conflict stage repairs it. The states are differences of a terrain block and the same block after a few
    /// cuts (nearly coplanar everywhere), generated here and found by a search over seeds; the survey's bound of 1e-6
    /// </summary>
    public class MeshRoundingRepairTestsJointSample
    {
        // two vertices at one position in the neck of a handle, with crossings beside it; crossings; crossings at two places; a triangle too small to open by one vertex
        const int Neck = 9907, Crossings = 2453, TwoPlaces = 10063, Tiny = 8907;
        // the stage finds nothing here
        const int NotRepaired = 905;

        // a block: heights on an n x n grid, walls, a flat bottom
        static DMesh3 Block(Func<int, int, double> height, int n, double bottom)
        {
            var m = new DMesh3();
            for (int layer = 0; layer < 2; ++layer)
                for (int y = 0; y <= n; ++y)
                    for (int x = 0; x <= n; ++x)
                        m.AppendVertex(new Vector3d(x, y, layer == 0 ? height(x, y) : bottom));
            int low = (n + 1) * (n + 1);
            Func<int, int, int> id = (x, y) => y * (n + 1) + x;
            for (int y = 0; y < n; ++y)
                for (int x = 0; x < n; ++x) {
                    int a = id(x, y), b = id(x + 1, y), c = id(x + 1, y + 1), d = id(x, y + 1);
                    m.AppendTriangle(a, b, c); m.AppendTriangle(a, c, d);
                    m.AppendTriangle(low + a, low + c, low + b); m.AppendTriangle(low + a, low + d, low + c);
                }
            Action<int, int> wall = (a, b) => { m.AppendTriangle(a, low + a, low + b); m.AppendTriangle(a, low + b, b); };
            for (int i = 0; i < n; ++i) {
                wall(id(i, 0), id(i + 1, 0)); wall(id(n, i), id(n, i + 1));
                wall(id(n - i, n), id(n - i - 1, n)); wall(id(0, n - i), id(0, n - i - 1));
            }
            return m;
        }

        // turned about z by the angle with tangent t of its half (no sine or cosine: the same on every platform), then shifted
        static DMesh3 Turned(DMesh3 m, double t, Vector3d shift)
        {
            double c = (1 - t * t) / (1 + t * t), s = 2 * t / (1 + t * t);
            var r = new DMesh3(m);
            foreach (int v in r.VertexIndices()) {
                Vector3d p = r.GetVertex(v);
                r.SetVertex(v, new Vector3d(c * p.x - s * p.y, s * p.x + c * p.y, p.z) + shift);
            }
            return r;
        }

        static readonly Dictionary<int, DMesh3[]> cases = new Dictionary<int, DMesh3[]>();

        // the two solids of a seed (built once: the cuts are booleans of their own)
        static DMesh3[] Case(int seed)
        {
            lock (cases) {
                DMesh3[] found;
                if (cases.TryGetValue(seed, out found) == false)
                    cases[seed] = found = Build(seed);
                return found.Select(m => new DMesh3(m)).ToArray();
            }
        }

        static DMesh3[] Build(int seed)
        {
            var r = new Random(seed);
            int n = 4 + r.Next(5);
            var z = new double[n + 1, n + 1];
            double amp = 0.3 * r.NextDouble(), sx = r.NextDouble() - .5, sy = r.NextDouble() - .5;
            for (int y = 0; y <= n; ++y)
                for (int x = 0; x <= n; ++x)
                    z[x, y] = Math.Round(100 + sx * x + sy * y + amp * r.NextDouble(), 2);
            DMesh3 ground = Block((x, y) => z[x, y], n, 80);
            double turn = 4 * r.NextDouble() - 2;
            var shift = new Vector3d(r.NextDouble() * 5000, r.NextDouble() * 5000, 0);
            ground = Turned(ground, turn, shift);
            DMesh3 dug = ground;
            int cuts = 3 + r.Next(6);
            for (int k = 0; k < cuts; ++k) {
                double cx = r.NextDouble() * n, cy = r.NextDouble() * n, w = 1 + r.NextDouble() * 4;
                double floor = 99.5 + sx * cx + sy * cy + r.NextDouble() * 0.7, slope = (r.NextDouble() - .5) * .6;
                DMesh3 c = Block((x, y) => 110, 1, 0);
                foreach (int v in c.VertexIndices()) {
                    Vector3d p = c.GetVertex(v);
                    c.SetVertex(v, new Vector3d((p.x - .5) * w, (p.y - .5) * w, p.z > 50 ? 120 : floor + slope * p.x));
                }
                c = Turned(Turned(c, 4 * r.NextDouble() - 2, new Vector3d(cx, cy, 0)), turn, shift);
                var op = new ExactMeshBoolean(dug, c, ExactMeshBoolean.Operations.Difference);
                if (op.Compute())
                    dug = op.Result;
            }
            return r.Next(2) == 0 ? new[] { ground, dug } : new[] { dug, ground };
        }

        static ExactMeshBoolean Difference(int seed, bool stage = true, Similarity s = null, bool serial = false, bool check = false)
        {
            DMesh3[] ab = Case(seed);
            if (s != null)
                ab = ab.Select(m => Invariance.Transformed(m, s)).ToArray();
            MeshRoundingRepair.NoJointSampleOnThisThread = stage == false;
            MeshRoundingRepair.CheckOnThisThread = check;
            gParallel.SerialOnThisThread = serial;
            try {
                var op = Operation(ab);
                op.Compute();
                return op;
            } finally {
                MeshRoundingRepair.NoJointSampleOnThisThread = MeshRoundingRepair.CheckOnThisThread = gParallel.SerialOnThisThread = false;
            }
        }

        static ExactMeshBoolean Operation(DMesh3[] ab)
        {
            return new ExactMeshBoolean(ab[0], ab[1], ExactMeshBoolean.Operations.Difference) { StrictRounding = true, RoundingMaxDisplacement = 1e-6, RoundingLeftoverCure = false };
        }

        // the pairs of triangles that meet beyond what they share, vertices at one position taken as shared: all pairs, exact, without the repair's structures
        static int Crossing(DMesh3 m)
        {
            var first = new Dictionary<Vector3d, int>();
            foreach (int v in m.VertexIndices())
                if (first.ContainsKey(m.GetVertex(v)) == false)
                    first[m.GetVertex(v)] = v;
            var ids = m.TriangleIndices().ToArray();
            var box = ids.Select(t => m.GetTriBounds(t)).ToArray();
            var tri = ids.Select(t => { Index3i v = m.GetTriangle(t); return new Triangle3d(m.GetVertex(v.a), m.GetVertex(v.b), m.GetVertex(v.c)); }).ToArray();
            var at = tri.Select(t => new Index3i(first[t.V0], first[t.V1], first[t.V2])).ToArray();
            int n = 0;
            for (int i = 0; i < ids.Length; ++i)
                for (int j = i + 1; j < ids.Length; ++j)
                    if (box[i].IntersectsOrTouches(box[j]) && ExactTriangleIntersection.IntersectsBeyondShared(at[i], ref tri[i], at[j], ref tri[j]))
                        ++n;
            return n;
        }

        static void AssertClean(ExactMeshBoolean op, string what = "")
        {
            Assert.True(op.Status == ExactMeshBoolean.BooleanStatus.Success, what + " " + op.Error);
            Assert.True(op.Result.TriangleCount > 0 && op.Result.IsClosed() && Invariance.AllFinite(op.Result), what);
            Assert.True(op.Result.CheckValidity(eFailMode: FailMode.ReturnOnly), what);
            // (the results touch themselves at single points, which NotCleanReason reports as self-intersections)
            Assert.Equal("", MeshRobustRepair.NotCleanReason(op.Result, false));
            Assert.Equal(0, Crossing(op.Result));
            Assert.Equal(0, op.Rounding.RemainingFalseContacts);
            Assert.True(op.Rounding.IsClean && op.Rounding.MaxDrift <= op.Rounding.MaxLength, what);
        }

        static double Volume(DMesh3 m)
        {
            Vector3d o = m.VertexIndices().Select(v => m.GetVertex(v)).First();
            return m.TriangleIndices().Sum(t => {
                Index3i v = m.GetTriangle(t);
                return (m.GetVertex(v.a) - o).Dot((m.GetVertex(v.b) - o).Cross(m.GetVertex(v.c) - o)) / 6;
            });
        }

        [Theory]
        [InlineData(Neck, 2, 2)]
        [InlineData(Crossings, 0, 2)]
        [InlineData(TwoPlaces, 0, 4)]
        [InlineData(Tiny, 1, 0)]
        public void LeftWithoutTheStage_CleanWithIt(int seed, int degenerate, int crossings)
        {
            ExactMeshBoolean off = Difference(seed, stage: false), op = Difference(seed);
            Assert.Equal(ExactMeshBoolean.BooleanStatus.RoundingNotClean, off.Status);
            Assert.Equal(degenerate, off.Rounding.RemainingDegenerate);
            Assert.Equal(crossings, off.Rounding.RemainingIntersections);
            Assert.Equal(0, off.Rounding.JointSampleProposals);
            AssertClean(op);
            // only positions changed, of at most JointSampleVertices vertices per repair
            MeshRoundingRepair r = op.Rounding;
            DMesh3 x = off.Rounding.Mesh, y = r.Mesh;
            Assert.Equal(x.TriangleCount, y.TriangleCount);
            Assert.All(x.TriangleIndices(), t => Assert.Equal(x.GetTriangle(t), y.GetTriangle(t)));
            int moved = x.VertexIndices().Count(v => x.GetVertex(v) != y.GetVertex(v));
            Assert.InRange(r.JointSampleRepairs, 1, degenerate + crossings);
            Assert.InRange(r.JointSampleMoves, moved, MeshRoundingRepair.JointSampleVertices * r.JointSampleRepairs);
            Assert.True(moved > 1);
            Assert.Equal(off.Rounding.Moves + r.JointSampleMoves, r.Moves);
            // (the drift of the moves is recorded)
            Assert.All(y.VertexIndices(), v => Assert.True(r.TrianglesBoundForTests(v, y.GetVertex(v)) <= r.MaxDrift));
            // what is taken off and what stays make up the first solid, within the bound over the surface
            DMesh3[] ab = Case(seed);
            var both = new ExactMeshBoolean(ab[0], ab[1], ExactMeshBoolean.Operations.Intersection);
            Assert.True(both.Compute(), both.Error);
            double area = op.Result.TriangleIndices().Sum(t => op.Result.GetTriArea(t));
            Assert.InRange(Math.Abs(Volume(op.Result) + Volume(both.Result) - Volume(ab[0])), 0, 1e-6 * Volume(ab[0]) + r.MaxLength * area);
        }

        public static IEnumerable<object[]> FrameNames() { return Similarity.Names(); }

        [Theory]
        [MemberData(nameof(FrameNames))]
        public void IsInvariantUnderSimilarities(string frame)
        {
            Similarity s = Similarity.ByName(frame);
            foreach (int seed in new[] { Neck, Crossings }) {
                ExactMeshBoolean op = Difference(seed, s: s);
                if (s.IsExact) {
                    ExactMeshBoolean reference = Difference(seed);
                    AssertClean(op, s.Name);
                    Assert.Equal(reference.Rounding.JointSampleProposals, op.Rounding.JointSampleProposals);
                    Assert.Equal(reference.Rounding.MaxDrift * s.Scale, op.Rounding.MaxDrift);
                    Assert.Equal("", Invariance.Difference(reference.Result, Invariance.MappedBack(op.Result, s)));
                } else if (op.Status == ExactMeshBoolean.BooleanStatus.Success)
                    AssertClean(op, s.Name);   // (another frame rounds the input differently: not this state)
                else
                    Assert.Equal(ExactMeshBoolean.BooleanStatus.RoundingNotClean, op.Status);
            }
        }

        [Theory]
        [InlineData(Tiny)]
        [InlineData(Crossings)]
        public void CheckMode_Serial_Repeated_AndReused_Same(int seed)
        {
            // (check mode: every bound, ghost, canonical id and near query against its slow reference; each throws)
            ExactMeshBoolean op = Difference(seed);
            AssertClean(op);
            Assert.Equal("", Invariance.Difference(op.Result, Difference(seed, check: true).Result));
            Assert.Equal("", Invariance.Difference(op.Result, Difference(seed, serial: true).Result));
            ExactMeshBoolean twice = Operation(Case(seed));
            for (int k = 0; k < 2; ++k) {
                Assert.True(twice.Compute(), twice.Error);
                Assert.Equal("", Invariance.Difference(op.Result, twice.Result));
                Assert.Equal(op.Rounding.JointSampleProposals, twice.Rounding.JointSampleProposals);
                Assert.Equal(op.Rounding.JointSampleRepairs, twice.Rounding.JointSampleRepairs);
                Assert.Equal(op.Rounding.JointSampleMoves, twice.Rounding.JointSampleMoves);
            }
        }

        // the state that the repair leaves without the stage, and the repair of it
        static DMesh3 State(int seed) { return new DMesh3(Difference(seed, stage: false).Rounding.Mesh, true); }

        static MeshRoundingRepair Repair(DMesh3 m, Action<MeshRoundingRepair> set = null)
        {
            var r = new MeshRoundingRepair(m) { SharedPositionsTouch = true, UlpFactor = 0, ConflictSearch = true, MaxDisplacement = 1e-6 };
            set?.Invoke(r);
            r.Apply();
            return r;
        }

        [Fact]
        public void TheSameInstanceTwice_CountsItsLastRun()
        {
            MeshRoundingRepair r = Repair(State(Crossings));
            Assert.True(r.IsClean && r.JointSampleRepairs > 0 && r.JointSampleMoves > 0 && r.JointSampleProposals > 0);
            Assert.True(r.Apply());
            Assert.Equal(0, r.JointSampleRepairs + r.JointSampleMoves + r.JointSampleProposals);
        }

        [Fact]
        public void NotRepaired_LeavesTheMeshAsItWas()
        {
            ExactMeshBoolean off = Difference(NotRepaired, stage: false), op = Difference(NotRepaired);
            Assert.Equal(ExactMeshBoolean.BooleanStatus.RoundingNotClean, op.Status);
            Assert.Equal(0, op.Rounding.JointSampleRepairs);
            Assert.Equal(op.Rounding.JointSampleTries, op.Rounding.JointSampleProposals);
            Assert.Equal("", Invariance.Difference(off.Rounding.Mesh, op.Rounding.Mesh));
            Assert.False(op.Rounding.EvaluationLimitReached);
        }

        [Fact]
        public void TheProposals_AreCapped()
        {
            MeshRoundingRepair r = Repair(State(NotRepaired), x => x.JointSampleBudget = 1000);
            Assert.Equal(1000, r.JointSampleProposals);
            r = Repair(State(NotRepaired), x => x.JointSampleTries = 700);
            Assert.Equal(700, r.JointSampleProposals);
        }

        // two tetrahedra; the second one touches the first at a vertex of its own, at the same position
        static MeshRoundingRepair TwoTetrahedra(bool touching = true)
        {
            var m = new DMesh3();
            foreach (double side in new[] { 1.0, -1.0 }) {
                double o = touching || side > 0 ? 0 : -1;
                int a = m.AppendVertex(new Vector3d(o, 0, 0)), b = m.AppendVertex(new Vector3d(o + side, 0, 0)), c = m.AppendVertex(new Vector3d(o + side, side, 0)), d = m.AppendVertex(new Vector3d(o + side, 0, side));
                m.AppendTriangle(a, c, b); m.AppendTriangle(a, b, d); m.AppendTriangle(b, c, d); m.AppendTriangle(a, d, c);
                if (side < 0)
                    foreach (int t in new[] { 4, 5, 6, 7 }) m.ReverseTriOrientation(t);
            }
            var r = new MeshRoundingRepair(m) { SharedPositionsTouch = true, MaxDisplacement = 1 };
            Assert.True(r.Apply());
            Assert.Equal(8, m.TriangleCount);
            return r;
        }

        static KeyValuePair<int, Vector3d> At(int v, Vector3d p) { return new KeyValuePair<int, Vector3d>(v, p); }

        [Fact]
        public void AProposal_IsJudgedByPositionBoundAndDefects()
        {
            MeshRoundingRepair r = TwoTetrahedra();
            DMesh3 m = r.Mesh;
            Vector3d b = m.GetVertex(1), c = m.GetVertex(2), d = m.GetVertex(3);
            // a small move; the other solid touches the same position before and after: no crossing
            Assert.True(r.SampleForTests(new[] { At(1, b + 0.01 * d) }, 0, 0));
            // the drift bound
            var dir = new Vector3d(1, 0, 0);
            Assert.True(r.SampleForTests(new[] { At(1, b + 0.99 * r.MaxLength * dir) }, 0, 0));
            Assert.False(r.SampleForTests(new[] { At(1, b + 1.01 * r.MaxLength * dir) }, 0, 0));
            // onto a vertex (within the bound), but not where that vertex moves away; two moved ones onto one place
            Assert.True(b.Distance(m.GetVertex(0)) < 0.9 * r.MaxLength);
            Assert.False(r.SampleForTests(new[] { At(0, b) }, 99, 99));
            Assert.True(r.SampleForTests(new[] { At(0, b), At(1, b + 0.1 * dir) }, 99, 99));
            Vector3d mid = 0.5 * (b + c);
            Assert.True(r.SampleForTests(new[] { At(1, mid), At(2, mid + 0.1 * dir) }, 99, 99));
            Assert.False(r.SampleForTests(new[] { At(1, mid), At(2, mid) }, 99, 99));
            // b on the line a - c: one triangle without area
            Assert.True(r.SampleForTests(new[] { At(1, 0.5 * c) }, 1, 99));
            Assert.False(r.SampleForTests(new[] { At(1, 0.5 * c) }, 0, 99));
        }

        [Fact]
        public void AProposal_KeepsTheContactOfAnotherSolid()
        {
            // (the two solids have a vertex each at the origin: triangles there touch, they do not cross, whichever of the solids moves elsewhere)
            MeshRoundingRepair r = TwoTetrahedra();
            foreach (int v in new[] { 1, 2, 3, 5, 6, 7 })
                Assert.True(r.SampleForTests(new[] { At(v, 1.01 * r.Mesh.GetVertex(v)) }, 0, 0), "vertex " + v);
            // the origin's vertex of one solid moved into the other one
            Assert.False(r.SampleForTests(new[] { At(0, 0.1 * (r.Mesh.GetVertex(5) + r.Mesh.GetVertex(6) + r.Mesh.GetVertex(7))) }, 0, 0));
        }

        [Fact]
        public void AProposal_StaysWithinTheBoundOfTheGhosts()
        {
            // (a ghost: a triangle that an earlier contraction removed; its old place has to stay near the surface as well)
            int beyond = 0;
            foreach (int seed in new[] { 131, 222 }) {
                MeshRoundingRepair r = Difference(seed).Rounding;
                foreach (int v in r.Mesh.VertexIndices())
                    for (int i = 0; i < 26 * 20; ++i) {
                        Vector3d p = r.Mesh.GetVertex(v) + (i / 26 + 1) / 20.0 * r.MaxLength * MeshRoundingRepair.SearchDirections[i % 26];
                        if (r.TrianglesBoundForTests(v, p) > r.MaxLength || r.GhostsBoundForTests(v, p) <= r.MaxLength)
                            continue;
                        ++beyond;
                        Assert.False(r.SampleForTests(new[] { At(v, p) }, 99, int.MaxValue));
                    }
            }
            Assert.True(beyond > 0, "no ghost was beyond the bound alone");
        }

        [Fact]
        public void HardFixedVertices_AreNotMoved()
        {
            foreach (int seed in new[] { Neck, Crossings }) {
                DMesh3 m = State(seed), before = new DMesh3(m, true);
                Repair(m);
                List<int> moved = before.VertexIndices().Where(v => before.GetVertex(v) != m.GetVertex(v)).ToList();
                Assert.True(moved.Count > 1);
                // those the repair would move, fixed: others may take their place
                DMesh3 held = new DMesh3(before, true);
                Repair(held, x => { x.FixedVertexF = moved.Contains; x.FixedHard = true; });
                Assert.All(moved, v => Assert.Equal(before.GetVertex(v), held.GetVertex(v)));
                // all fixed: nothing to propose
                held = new DMesh3(before, true);
                Assert.Equal(0, Repair(held, x => { x.FixedVertexF = v => true; x.FixedHard = true; }).JointSampleProposals);
                Assert.Equal("", Invariance.Difference(before, held));
            }
        }

        [Fact]
        public void AnInsideOutComponent_IsNotSearched()
        {
            DMesh3 m = State(Crossings);
            m.ReverseOrientation();
            MeshRoundingRepair r = Repair(m);
            Assert.True(r.RemainingIntersections > 0);
            Assert.Equal(0, r.JointSampleProposals);
        }

        [Fact]
        public void WithRetryOrders_ADegenerateTriangleAlone_IsLeftToThem()
        {
            // (a call that another edit order answers keeps its result; with a crossing left the retries do not run, and the stage does)
            foreach (int seed in new[] { Tiny, Crossings }) {
                var results = new List<ExactMeshBoolean>();
                foreach (bool stage in new[] { false, true }) {
                    MeshRoundingRepair.NoJointSampleOnThisThread = stage == false;
                    try {
                        ExactMeshBoolean op = Operation(Case(seed));
                        op.RoundingRetryOrders = 3;
                        op.Compute();
                        results.Add(op);
                    } finally {
                        MeshRoundingRepair.NoJointSampleOnThisThread = false;
                    }
                }
                Assert.Equal(seed == Crossings, results[1].Rounding.JointSampleProposals > 0);
                if (seed == Tiny) {
                    Assert.Equal(results[0].Status, results[1].Status);
                    Assert.Equal("", Invariance.Difference(results[0].Rounding.Mesh, results[1].Rounding.Mesh));
                } else
                    AssertClean(results[1]);
            }
        }

        [Fact]
        public void NotAskedFor_OrClean_NotRun()
        {
            // without the conflict search
            MeshRoundingRepair r = Repair(State(Crossings), x => x.ConflictSearch = false);
            Assert.True(r.RemainingIntersections > 0);
            Assert.Equal(0, r.JointSampleProposals);
            // clean without it: the same mesh
            for (int seed = 0; seed < 8; ++seed) {
                ExactMeshBoolean off = Difference(seed, stage: false), on = Difference(seed);
                Assert.True(off.Rounding.IsClean, "seed " + seed);
                Assert.Equal(0, on.Rounding.JointSampleProposals);
                Assert.Equal("", Invariance.Difference(off.Result, on.Result));
            }
        }
    }
}
