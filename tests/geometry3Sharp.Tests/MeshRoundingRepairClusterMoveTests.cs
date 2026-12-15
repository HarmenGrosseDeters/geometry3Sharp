using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;
using Edit = g3.MeshRoundingRepair.ScriptEdit;
using Kind = g3.MeshRoundingRepair.ScriptKind;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// The cluster move of MeshRoundingRepair (spike, #1047 hypothesis H3; off by default: ClusterMove, ClusterMoveOnThisThread). After the
    /// joint stage, the clusters of stuck triangles (the pairs left and the degenerate triangles, linked by the pairs and shared vertices)
    /// are moved as one edit: one patch (one side of the pairs) or the whole cluster by one translation along a normal (a ladder of 1, 2, 4,
    /// ... ulps up to the room), or the whole cluster onto one plane; accepted by improves like every edit, the drift checked for every
    /// triangle at every moved vertex. The inputs are in ClusterMoveFixtures; the flag-off fingerprints were taken on master (bad184966)
    /// </summary>
    public class MeshRoundingRepairClusterMoveTests
    {
        // the fingerprints (mesh bits and every counter) of master on the inputs of ClusterMoveFixtures, without the flag
        static readonly Dictionary<string, string> MasterFingerprints = new Dictionary<string, string> {
            ["pyramid on slab"] = "9E404CECA785A57FDC0CEDF7",
            ["pyramid on sheet"] = "7DCE4E031D471CA07B4A576B",
            ["pyramid on sheet, shared positions"] = "7DCE4E031D471CA07B4A576B",
            ["cluster one round"] = "FDEB4166C0400A033E56AD38",
            ["collinear"] = "4AD48A9B7B76428E43F882E4",
            ["poked deep"] = "09D84DBE0D6A7CCE9B24A236",
            ["poked shallow"] = "43ACA44CC8CE81C527A05596",
            ["unwelded"] = "7FAC5447EA2B57A3B899C9C3",
            ["plates difference 2e-9"] = "DF98BB0905A02128105473A0",
            ["plates intersection 2e-9"] = "AFA8C27376DC828E3752BB26",
            ["plates union 2e-9"] = "56EF29300FB0FD95B90A1269",
            ["plates difference 1e-15"] = "A208FB319747509A080FEE5F",
            ["pyramid difference 8 12"] = "BBDF4734CC361B79DE8056A5",
            ["pyramid intersection 64 7"] = "C536333A4C473396C39B6945",
            ["pyramid union 1024 12"] = "A0E57B63AE448CF6BD94B370",
            ["pyramid difference 1e6 7"] = "667BA69941B964C597B28651",
        };

        public static IEnumerable<object[]> InputNames() { return ClusterMoveFixtures.InputNames(); }
        public static IEnumerable<object[]> BooleanCases() { return ClusterMoveFixtures.BooleanCases(); }

        static int Total(MeshRoundingRepair r) { return r.RemainingDegenerate + r.RemainingIntersections + r.RemainingFalseContacts; }

        static MeshRoundingRepair Repair(string name, out DMesh3 mesh, bool cluster, bool check = false, bool serial = false, Action<MeshRoundingRepair> extra = null)
        {
            MeshRoundingRepair.CheckOnThisThread = check;
            gParallel.SerialOnThisThread = serial;
            try {
                return ClusterMoveFixtures.Repair(name, out mesh, r => { r.ClusterMove = cluster; extra?.Invoke(r); });
            } finally {
                MeshRoundingRepair.CheckOnThisThread = false;
                gParallel.SerialOnThisThread = false;
            }
        }

        static ExactMeshBoolean Boolean(string name, bool cluster)
        {
            MeshRoundingRepair.ClusterMoveOnThisThread = cluster;
            try {
                return ClusterMoveFixtures.Boolean(name);
            } finally {
                MeshRoundingRepair.ClusterMoveOnThisThread = false;
            }
        }

        // ---- flag off: master, bit for bit ----

        [Theory]
        [MemberData(nameof(InputNames))]
        public void FlagOff_SameAsMaster_MeshAndCounters(string name)
        {
            MeshRoundingRepair r = Repair(name, out DMesh3 m, cluster: false);
            Assert.Equal(MasterFingerprints[name], ClusterMoveFixtures.Fingerprint(r, m));
            Assert.Equal(0, r.ClusterStageRuns);
            Assert.Equal(0, r.ClusterProposals);
        }

        [Theory]
        [MemberData(nameof(BooleanCases))]
        public void FlagOff_Boolean_SameAsMaster_MeshAndCounters(string name)
        {
            ExactMeshBoolean b = Boolean(name, cluster: false);
            Assert.Equal(MasterFingerprints[name], ClusterMoveFixtures.Fingerprint(b.Rounding, b.Result));
            Assert.Equal(0, b.Rounding.ClusterStageRuns);
        }

        [Theory]
        [MemberData(nameof(InputNames))]
        public void FlagOn_NoBudget_SameMeshAsOff(string name)
        {
            // the stage with no evaluation to spend: it runs (where defects are left) and changes nothing
            MeshRoundingRepair off = Repair(name, out DMesh3 mOff, cluster: false);
            MeshRoundingRepair on = Repair(name, out DMesh3 mOn, cluster: true, extra: r => r.ClusterStageEvaluationsPerDefect = 0);
            Assert.Equal(ClusterMoveFixtures.Print(mOff), ClusterMoveFixtures.Print(mOn));
            Assert.Equal(ClusterMoveFixtures.Counters(off), ClusterMoveFixtures.Counters(on));
            Assert.Equal(0, on.ClusterProposals);
            Assert.Equal(Total(off) > 0 ? 1 : 0, on.ClusterStageRuns);
        }

        // ---- the known gain ----

        [Fact]
        public void PyramidOnSlab_WithoutClusterMove_PairsLeft()
        {
            // the pyramid's bottom crosses the slab's top within 8 ulps per unit; the slab is hard-fixed. No single corner, no pass, no
            // search separates it: every proposal leaves the pairs or adds one
            MeshRoundingRepair r = Repair("pyramid on slab", out DMesh3 m, cluster: false);
            Assert.Equal(12, r.InitialIntersections);
            Assert.Equal(8, r.RemainingIntersections);
            Assert.Equal(0, r.RemainingDegenerate);
            Assert.False(r.IsClean);
            Assert.Equal("self-intersections", MeshRobustRepair.NotCleanReason(m));
        }

        [Fact]
        public void PyramidOnSlab_ClusterMove_CleanWithinTheBound_SlabUnchanged()
        {
            DMesh3 input = ClusterMoveFixtures.PyramidOnSlab(out int slabVertices, out _);
            MeshRoundingRepair off = Repair("pyramid on slab", out DMesh3 mOff, cluster: false);
            MeshRoundingRepair r = Repair("pyramid on slab", out DMesh3 m, cluster: true);
            Assert.True(r.IsClean);
            Assert.Equal(0, r.RemainingIntersections);
            Assert.Equal(0, r.RemainingDegenerate);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(m));
            Assert.True(m.IsClosed() && m.CheckValidity(eFailMode: FailMode.ReturnOnly) && Invariance.AllFinite(m));
            Assert.True(r.ClusterMoves >= 1 && r.ClusterProposals >= r.ClusterMoves);
            Assert.Equal(off.Moves + r.ClusterMoves, r.Moves);
            // (the stages before it as without it)
            Assert.Equal(off.Collapses, r.Collapses);
            Assert.Equal(off.PositionSearchMoves, r.PositionSearchMoves);
            Assert.Equal(off.JointMoves, r.JointMoves);
            Assert.True(r.MaxDrift <= r.MaxLength, $"{r.MaxDrift:R} {r.MaxLength:R}");
            // the hard-fixed slab did not move; every vertex of the pyramid that moved is within the bound
            for (int v = 0; v < slabVertices; ++v)
                Assert.Equal(input.GetVertex(v), m.GetVertex(v));
            int moved = 0;
            foreach (int v in m.VertexIndices()) {
                double d = input.GetVertex(v).Distance(m.GetVertex(v));
                Assert.True(d <= r.MaxLength, $"vertex {v} moved {d:R}");
                if (d > 0) moved++;
            }
            Assert.True(moved > 2, "more than two vertices moved: no joint move of two corners did it");
            Assert.Equal(m.TriangleCount, input.TriangleCount);
        }

        [Fact]
        public void PyramidOnSlab_CheckMode_SameResult()
        {
            // check mode: the partner lists, the bounds, the canonical ids, the near queries against scans (each throws)
            MeshRoundingRepair plain = Repair("pyramid on slab", out DMesh3 m0, cluster: true);
            MeshRoundingRepair check = Repair("pyramid on slab", out DMesh3 m1, cluster: true, check: true);
            Assert.Equal(ClusterMoveFixtures.Print(m0), ClusterMoveFixtures.Print(m1));
            Assert.Equal(plain.ClusterMoves, check.ClusterMoves);
            Assert.Equal(plain.ClusterProposals, check.ClusterProposals);
        }

        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void PyramidOnSheet_CoplanarContact_ClusterMoveSeparates(bool sharedPositions)
        {
            string name = sharedPositions ? "pyramid on sheet, shared positions" : "pyramid on sheet";
            MeshRoundingRepair off = Repair(name, out _, cluster: false);
            Assert.Equal(14, off.RemainingIntersections);
            DMesh3 input = ClusterMoveFixtures.PyramidOnSheet(out int sheetVertices, out _);
            MeshRoundingRepair r = Repair(name, out DMesh3 m, cluster: true);
            Assert.Equal(0, r.RemainingIntersections);
            Assert.Equal(0, r.RemainingDegenerate);
            Assert.Equal(1, r.ClusterMoves);
            // (an open sheet: no self-intersection, nothing degenerate; only open)
            Assert.Equal(MeshRobustRepair.Defects.NotClosed, MeshRobustRepair.FindDefects(m));
            for (int v = 0; v < sheetVertices; ++v)
                Assert.Equal(input.GetVertex(v), m.GetVertex(v));
            Assert.True(r.MaxDrift <= r.MaxLength);
        }

        [Fact]
        public void PyramidOnSheet_SoftFixedApex_DoesNotMove()
        {
            // FixedVertexF without FixedHard: a preference the passes may override, but the cluster move never moves a fixed vertex
            DMesh3 input = ClusterMoveFixtures.PyramidOnSheet(out _, out int[] centerApex);
            Repair("pyramid on sheet", out DMesh3 mFree, cluster: true);
            Assert.NotEqual(input.GetVertex(centerApex[1]), mFree.GetVertex(centerApex[1]));
            MeshRoundingRepair r = Repair("pyramid on sheet", out DMesh3 m, cluster: true, extra: x => x.FixedVertexF = v => v == centerApex[1]);
            Assert.Equal(input.GetVertex(centerApex[1]), m.GetVertex(centerApex[1]));
            Assert.Equal(0, r.RemainingIntersections);
            Assert.True(r.ClusterMoves >= 1);
            Assert.Equal(MeshRobustRepair.Defects.NotClosed, MeshRobustRepair.FindDefects(m));
        }

        // ---- flag on: never more defects ----

        [Theory]
        [MemberData(nameof(InputNames))]
        public void FlagOn_NeverMoreDefects_CheckMode(string name)
        {
            MeshRoundingRepair off = Repair(name, out DMesh3 mOff, cluster: false);
            MeshRoundingRepair on = Repair(name, out DMesh3 mOn, cluster: true, check: true);
            Assert.True(Total(on) <= Total(off), $"{name}: {Total(on)} defects with the stage, {Total(off)} without");
            if (on.ClusterMoves == 0)
                Assert.Equal(ClusterMoveFixtures.Print(mOff), ClusterMoveFixtures.Print(mOn));
            else
                Assert.True(Total(on) < Total(off), name);
            Assert.True(on.MaxDrift <= on.MaxLength, name);
            Assert.True(Invariance.AllFinite(mOn), name);
            // (the unwelded input is not a valid mesh to begin with: the edits keep what was valid valid)
            if (mOff.CheckValidity(eFailMode: FailMode.ReturnOnly))
                Assert.True(mOn.CheckValidity(eFailMode: FailMode.ReturnOnly), name);
            // where the stage moved: what the repair reports matches an independent count of the pairs left (as without it, off)
            if (on.ClusterMoves > 0 && on.SharedPositionsTouch == false)
                Assert.Equal(on.RemainingIntersections - off.RemainingIntersections,
                    MeshRepairMetrics.SelfIntersectionPairs(mOn).Count - MeshRepairMetrics.SelfIntersectionPairs(mOff).Count);
        }

        [Theory]
        [MemberData(nameof(BooleanCases))]
        public void FlagOn_Boolean_NeverMoreDefects(string name)
        {
            ExactMeshBoolean off = Boolean(name, cluster: false), on = Boolean(name, cluster: true);
            Assert.True(Total(on.Rounding) <= Total(off.Rounding), name);
            if (on.Rounding.ClusterMoves == 0)
                Assert.Equal(ClusterMoveFixtures.Print(off.Result), ClusterMoveFixtures.Print(on.Result));
            Assert.True(off.Status != ExactMeshBoolean.BooleanStatus.Success || on.Status == ExactMeshBoolean.BooleanStatus.Success, name);
        }

        // ---- the drift of every moved vertex (Script: the drift rule alone decides) ----

        static DMesh3 Sphere() { return new Sphere3Generator_NormalizedCube() { EdgeVertices = 4, Radius = 1 }.Generate().MakeDMesh(); }

        static MeshRoundingRepair Script(DMesh3 m, List<Edit> script, double maxDisplacement)
        {
            var r = new MeshRoundingRepair(m) { MaxDisplacement = maxDisplacement, SharedPositionsTouch = true, RemoveTinyComponents = false, Script = script };
            MeshRoundingRepair.CheckOnThisThread = true;
            try {
                r.Apply();
            } finally {
                MeshRoundingRepair.CheckOnThisThread = false;
            }
            return r;
        }

        static Edit Many(params (int v, Vector3d p)[] moves)
        {
            var d = new SortedDictionary<int, Vector3d>();
            foreach (var (v, p) in moves) d[v] = p;
            return new Edit { Kind = Kind.MoveMany, Many = d };
        }

        [Fact]
        public void Script_MoveMany_TheBoundOfEveryMovedVertex()
        {
            // three vertices of one triangle; the last (largest id) carries 0.6 of the bound from a single move first. A cluster move that
            // takes it to 1.2 from its start is refused, whatever the others do; one that takes it to 0.9 is accepted, its drift 0.9
            DMesh3 start = Sphere(), m = new DMesh3(start);
            Index3i tv = start.GetTriangle(start.TriangleIndices().First());
            int[] vs = new[] { tv.a, tv.b, tv.c }.OrderBy(v => v).ToArray();
            double bound = 0.05 * MeshRepairMetrics.TriangleBounds(start).DiagonalLength;
            Func<int, double, Vector3d> outward = (v, f) => start.GetVertex(v) + f * bound * start.GetVertex(v).Normalized;
            var script = new List<Edit> {
                new Edit { Kind = Kind.Move, A = vs[2], P = outward(vs[2], 0.6) },
                Many((vs[0], outward(vs[0], 0.1)), (vs[1], outward(vs[1], 0.1)), (vs[2], outward(vs[2], 1.2))),
                Many((vs[0], outward(vs[0], 0.1)), (vs[1], outward(vs[1], 0.1)), (vs[2], outward(vs[2], 0.9))),
            };
            MeshRoundingRepair r = Script(m, script, 0.05);
            Assert.Equal(new[] { true, false, true }, r.ScriptAccepted);
            Assert.Equal(outward(vs[2], 0.9), m.GetVertex(vs[2]));
            Assert.Equal(outward(vs[0], 0.1), m.GetVertex(vs[0]));
            Assert.True(r.MaxDrift <= bound && r.MaxDrift >= 0.89 * bound, $"{r.MaxDrift:R} {bound:R}");
            Assert.Equal(1, r.ClusterMoves);
        }

        [Fact]
        public void Script_MoveMany_FarVertexBeyondTheBound_Refused()
        {
            // two vertices with no triangle in common: the later one (by id) carries 0.6 of the bound; moved to 1.2 with the first one
            // moved a little, the edit is refused (the bound of the triangles at every moved vertex, not only at the first)
            DMesh3 start = Sphere(), m = new DMesh3(start);
            int w = start.VertexIndices().Min();
            var near = new HashSet<int>();
            foreach (int t in start.VtxTrianglesItr(w)) { Index3i tv = start.GetTriangle(t); near.Add(tv.a); near.Add(tv.b); near.Add(tv.c); }
            int u = start.VertexIndices().Where(v => near.Contains(v) == false).Max();
            double bound = 0.05 * MeshRepairMetrics.TriangleBounds(start).DiagonalLength;
            Func<int, double, Vector3d> outward = (v, f) => start.GetVertex(v) + f * bound * start.GetVertex(v).Normalized;
            var script = new List<Edit> {
                new Edit { Kind = Kind.Move, A = u, P = outward(u, 0.6) },
                Many((w, outward(w, 0.1)), (u, outward(u, 1.2))),
                Many((w, outward(w, 0.1)), (u, outward(u, 0.9))),
            };
            MeshRoundingRepair r = Script(m, script, 0.05);
            Assert.Equal(new[] { true, false, true }, r.ScriptAccepted);
            Assert.Equal(outward(u, 0.9), m.GetVertex(u));
            Assert.True(r.MaxDrift <= bound && r.MaxDrift >= 0.89 * bound, $"{r.MaxDrift:R} {bound:R}");
        }

        // a box [0, 1]^3 and a tetrahedron whose apex pokes 1e-7 into it at the corner (1, 1, 1)
        static DMesh3 PokedCorner(out int apex)
        {
            DMesh3 m = DegenerateFamilies.Box(Vector3d.Zero, Vector3d.One);
            double e = 1e-7;
            apex = m.AppendVertex(new Vector3d(1 - e, 1 - e, 1 - e));
            int a = m.AppendVertex(new Vector3d(2, 1.2, 1.1)), b = m.AppendVertex(new Vector3d(1.2, 2, 1.1)), c = m.AppendVertex(new Vector3d(1.1, 1.2, 2));
            m.AppendTriangle(apex, b, a); m.AppendTriangle(apex, c, b); m.AppendTriangle(apex, a, c); m.AppendTriangle(a, b, c);
            return m;
        }

        [Fact]
        public void MoveMany_SharedPositionsTouch_NoVertexOntoAnother()
        {
            // SharedPositionsTouch: vertices at one position touch uncounted, so no moved vertex may land on another vertex. The apex moved onto
            // the box's corner would remove the pokes (the triangles then share the corner's position); refused. Moved just past it: accepted
            foreach (bool ontoCorner in new[] { true, false }) {
                DMesh3 m = PokedCorner(out int apex);
                Assert.True(m.CheckValidity(eFailMode: FailMode.ReturnOnly));
                var r = new MeshRoundingRepair(m) { SharedPositionsTouch = true, MaxPasses = 0 };
                MeshRoundingRepair.CheckOnThisThread = true;
                try {
                    r.Apply();
                    Assert.True(r.RemainingIntersections > 0);
                    Vector3d to = ontoCorner ? Vector3d.One : new Vector3d(1 + 1e-7, 1 + 1e-7, 1 + 1e-7);
                    bool ok = r.try_move_many(new List<int> { apex }, new Dictionary<int, Vector3d> { [apex] = to });
                    Assert.Equal(ontoCorner == false, ok);
                    Assert.Equal(ontoCorner ? new Vector3d(1 - 1e-7, 1 - 1e-7, 1 - 1e-7) : to, m.GetVertex(apex));
                } finally {
                    MeshRoundingRepair.CheckOnThisThread = false;
                }
            }
        }

        [Fact]
        public void PyramidOnSheet_CoincidentVertexOutside_CheckMode()
        {
            // SharedPositionsTouch: a small tetrahedron touches a rim vertex of the pyramid at one position (a vertex of its own, a larger id).
            // The cluster move takes the rim vertex off that position: the canonical ids during the evaluation (check mode: the cached ones
            // against the dictionary) must follow
            var m = new DMesh3();
            ClusterMoveFixtures.Sheet(m);
            int[] ca = ClusterMoveFixtures.Pyramid(m, new Vector3d(0.25, -0.3, 0), 0.4, 7, 0.3, 0);
            int rim = ca[1] + 1;
            Vector3d p = m.GetVertex(rim), outward = (p - new Vector3d(0.25, -0.3, 0)).Normalized;
            int t0 = m.AppendVertex(p);
            Vector3d side = outward.Cross(Vector3d.AxisZ).Normalized;
            int t1 = m.AppendVertex(p + 0.1 * outward + 0.05 * side + new Vector3d(0, 0, 0.02));
            int t2 = m.AppendVertex(p + 0.1 * outward - 0.05 * side + new Vector3d(0, 0, 0.02));
            int t3 = m.AppendVertex(p + 0.12 * outward + new Vector3d(0, 0, 0.1));
            m.AppendTriangle(t0, t1, t2); m.AppendTriangle(t0, t3, t1); m.AppendTriangle(t0, t2, t3); m.AppendTriangle(t1, t3, t2);
            // (the tetrahedron hard-fixed: it stays where it touches the rim vertex while the pyramid moves)
            Func<int, bool> fixedF = v => v >= t0;
            var off = new MeshRoundingRepair(new DMesh3(m)) { SharedPositionsTouch = true, FixedHard = true, FixedVertexF = fixedF };
            off.Apply();
            var r = new MeshRoundingRepair(m) { SharedPositionsTouch = true, ClusterMove = true, FixedHard = true, FixedVertexF = fixedF };
            MeshRoundingRepair.CheckOnThisThread = true;
            try {
                r.Apply();
            } finally {
                MeshRoundingRepair.CheckOnThisThread = false;
            }
            Assert.True(off.RemainingIntersections > 0);
            Assert.True(r.ClusterMoves >= 1);
            Assert.True(Total(r) < Total(off), $"{Total(r)} vs {Total(off)}");
            Assert.NotEqual(p, m.GetVertex(rim));
            Assert.Equal(p, m.GetVertex(t0));
        }

        [Fact]
        public void Script_MoveMany_FirstVertexBeyondTheBound_Refused()
        {
            DMesh3 start = Sphere(), m = new DMesh3(start);
            Index3i tv = start.GetTriangle(start.TriangleIndices().First());
            double bound = 0.05 * MeshRepairMetrics.TriangleBounds(start).DiagonalLength;
            int lo = Math.Min(tv.a, Math.Min(tv.b, tv.c)), hi = Math.Max(tv.a, Math.Max(tv.b, tv.c));
            Func<int, double, Vector3d> outward = (v, f) => start.GetVertex(v) + f * bound * start.GetVertex(v).Normalized;
            MeshRoundingRepair r = Script(m, new List<Edit> { Many((lo, outward(lo, 1.5)), (hi, outward(hi, 0.1))) }, 0.05);
            Assert.Equal(new[] { false }, r.ScriptAccepted);
            Assert.Equal("", Invariance.Difference(start, m));
        }

        // ---- invariance, reuse, determinism ----

        public static IEnumerable<object[]> FrameNames() { return Similarity.Names(); }

        static MeshRoundingRepair PyramidOnSlab(Similarity s, out DMesh3 m, bool cluster, bool serial = false)
        {
            DMesh3 input = ClusterMoveFixtures.PyramidOnSlab(out int n, out _);
            m = s != null ? Invariance.Transformed(input, s) : input;
            var r = new MeshRoundingRepair(m) { FixedHard = true, FixedVertexF = v => v < n, ClusterMove = cluster };
            gParallel.SerialOnThisThread = serial;
            try {
                r.Apply();
            } finally {
                gParallel.SerialOnThisThread = false;
            }
            return r;
        }

        [Theory]
        [MemberData(nameof(FrameNames))]
        public void PyramidOnSlab_IsInvariantUnderSimilarities(string frame)
        {
            Similarity s = Similarity.ByName(frame);
            MeshRoundingRepair reference = PyramidOnSlab(null, out DMesh3 m0, cluster: true);
            MeshRoundingRepair off = PyramidOnSlab(s, out _, cluster: false);
            MeshRoundingRepair r = PyramidOnSlab(s, out DMesh3 m, cluster: true);
            if (s.IsExact) {
                // a power-of-two scale: the same edits and the same mesh, bit for bit
                Assert.Equal("", Invariance.Difference(m0, Invariance.MappedBack(m, s)));
                Assert.Equal(reference.ClusterMoves, r.ClusterMoves);
                Assert.Equal(reference.ClusterProposals, r.ClusterProposals);
                Assert.Equal(reference.MaxDrift * s.Scale, r.MaxDrift);
                Assert.True(r.IsClean, s.Name);
                return;
            }
            // another frame rounds the inputs differently: not this state. Whatever it is, the stage adds no defect, and a result claimed
            // clean is clean within the bound
            Assert.True(Total(r) <= Total(off), s.Name);
            Assert.True(r.MaxDrift <= r.MaxLength, s.Name);
            if (r.IsClean)
                Assert.Equal("", MeshRobustRepair.NotCleanReason(m));
        }

        [Fact]
        public void PyramidOnSlab_ReusedInstance_SameAsFresh()
        {
            DMesh3 input = ClusterMoveFixtures.PyramidOnSlab(out int n, out _);
            DMesh3 m = new DMesh3(input);
            var r = new MeshRoundingRepair(m) { FixedHard = true, FixedVertexF = v => v < n, ClusterMove = true };
            r.Apply();
            DMesh3 first = new DMesh3(m);
            int moves = r.ClusterMoves, proposals = r.ClusterProposals;
            string counters = ClusterMoveFixtures.Counters(r);
            // the same instance, the mesh back to the input (its edits include a flip)
            m.Copy(input);
            r.Apply();
            Assert.Equal("", Invariance.Difference(first, m));
            Assert.Equal(moves, r.ClusterMoves);
            Assert.Equal(proposals, r.ClusterProposals);
            Assert.Equal(counters, ClusterMoveFixtures.Counters(r));
            Assert.True(moves >= 1);
        }

        [Fact]
        public void PyramidOnSlab_SerialEqualsParallel_Repeated()
        {
            MeshRoundingRepair serial = PyramidOnSlab(null, out DMesh3 ms, cluster: true, serial: true);
            Assert.True(serial.IsClean);
            for (int i = 0; i < 3; ++i) {
                MeshRoundingRepair parallel = PyramidOnSlab(null, out DMesh3 mp, cluster: true);
                Assert.Equal("", Invariance.Difference(ms, mp));
                Assert.Equal(ClusterMoveFixtures.Counters(serial), ClusterMoveFixtures.Counters(parallel));
                Assert.Equal(serial.ClusterProposals, parallel.ClusterProposals);
            }
        }

        [Fact]
        public void ThreadFlag_SameAsInstanceFlag()
        {
            MeshRoundingRepair viaInstance = Repair("pyramid on slab", out DMesh3 m0, cluster: true);
            MeshRoundingRepair.ClusterMoveOnThisThread = true;
            MeshRoundingRepair viaThread;
            DMesh3 m1;
            try {
                viaThread = Repair("pyramid on slab", out m1, cluster: false);
            } finally {
                MeshRoundingRepair.ClusterMoveOnThisThread = false;
            }
            Assert.Equal(ClusterMoveFixtures.Print(m0), ClusterMoveFixtures.Print(m1));
            Assert.Equal(viaInstance.ClusterMoves, viaThread.ClusterMoves);
        }

        [Fact]
        public void StuckClusters_PyramidOnSlab_OneClusterOfThePairs()
        {
            MeshRoundingRepair r = Repair("pyramid on slab", out DMesh3 m, cluster: false);
            List<Index2i> pairs = MeshRepairMetrics.SelfIntersectionPairs(m);
            Assert.Equal(8, pairs.Count);
            List<int> c = Assert.Single(r.stuck_clusters(pairs, new List<int>()));
            // every triangle of a pair, in id order, and nothing else
            Assert.Equal(pairs.SelectMany(p => new[] { p.a, p.b }).Distinct().OrderBy(t => t).ToList(), c);
            // over the size limit: none
            r.ClusterMaxTriangles = c.Count - 1;
            Assert.Empty(r.stuck_clusters(pairs, new List<int>()));
        }
    }
}
