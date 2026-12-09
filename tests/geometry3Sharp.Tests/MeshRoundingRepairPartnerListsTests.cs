using System;
using System.Collections.Generic;
using System.Linq;
using System.Security.Cryptography;
using g3;
using gs;
using Xunit;
using Ops = g3.ExactMeshBoolean.Operations;

namespace geometry3Sharp.Tests
{
    // The old side of MeshRoundingRepair.improves from maintained partner lists (#1630): the intersections of the removed
    // triangles are read from the lists instead of tested again against all their box neighbours, which on a fan cap are
    // all n wedges of the cap. The result, the evaluations and the pair tests (the effort limit) must be those of the old
    // loop, bit for bit; with CheckOnThisThread every evaluation compares both and every pair search the lists
    public class MeshRoundingRepairPartnerListsTests
    {
        // (#1630) a capped cylinder and its copy shifted by 2 ulps in x: the union rounds 2n + 6 rim collapses, each of which
        // removes a cap wedge whose box contains the hub
        internal static DMesh3[] ShiftedCylinder(int slices)
        {
            var a = new CappedCylinderGenerator { BaseRadius = 0.5f, TopRadius = 0.5f, Height = 1, Slices = slices }.Generate().MakeDMesh();
            double maxAbs = a.Vertices().Max(v => Math.Abs(v.x));
            double step = 2 * (NextUp(maxAbs) - maxAbs);
            var b = new DMesh3(a);
            foreach (int vid in b.VertexIndices()) {
                Vector3d v = b.GetVertex(vid);
                v.x += step;
                b.SetVertex(vid, v);
            }
            return new[] { a, b };
        }

        // the next double above a positive x (Math.BitIncrement, not on net48)
        static double NextUp(double x) => BitConverter.Int64BitsToDouble(BitConverter.DoubleToInt64Bits(x) + 1);

        // vertex ids and coordinate bits, triangle ids and corners
        internal static string Hash(DMesh3 mesh)
        {
            var buf = new List<byte>();
            foreach (int v in mesh.VertexIndices()) {
                buf.AddRange(BitConverter.GetBytes(v));
                Vector3d p = mesh.GetVertex(v);
                buf.AddRange(BitConverter.GetBytes(p.x)); buf.AddRange(BitConverter.GetBytes(p.y)); buf.AddRange(BitConverter.GetBytes(p.z));
            }
            foreach (int t in mesh.TriangleIndices()) {
                Index3i x = mesh.GetTriangle(t);
                buf.AddRange(BitConverter.GetBytes(t));
                buf.AddRange(BitConverter.GetBytes(x.a)); buf.AddRange(BitConverter.GetBytes(x.b)); buf.AddRange(BitConverter.GetBytes(x.c));
            }
            using (var sha = SHA256.Create())
                return BitConverter.ToString(sha.ComputeHash(buf.ToArray())).Replace("-", "").Substring(0, 32);
        }

        struct Run
        {
            public bool Ok;
            public string Hash;
            public long Evaluations, PairTests, FromLists, FromLoop, CachedAccepts, Enumerated, Made, Remaining;
            public bool LimitReached, StoppedByPairTests;
            public int Triangles;
        }

        static Run Union(DMesh3 a, DMesh3 b, bool lists, bool check = false, long maxPairTests = 5000000)
        {
            return Boolean(a, b, Ops.Union, lists, check, maxPairTests);
        }

        // (the old partners first, which needs the lists, is off in both runs: these tests compare the lists with the old loop, effort
        // included; the old partners first has its own tests, MeshRoundingRepairTieExitTests)
        static Run Boolean(DMesh3 a, DMesh3 b, Ops operation, bool lists, bool check = false, long maxPairTests = 5000000)
        {
            MeshRoundingRepair.NoPartnerListsOnThisThread = lists == false;
            MeshRoundingRepair.NoOldPartnersFirstOnThisThread = true;
            MeshRoundingRepair.CheckOnThisThread = check;
            try {
                var op = new ExactMeshBoolean(a, b, operation) { RoundingMaxPairTests = maxPairTests };
                var r = new Run { Ok = op.Compute() };
                Assert.True(r.Ok, op.Error);
                MeshRoundingRepair rr = op.Rounding;
                r.Hash = Hash(op.Result);
                r.Evaluations = rr.Evaluations; r.PairTests = rr.PairTests;
                r.Enumerated = rr.EnumeratedNeighbours; r.Made = rr.ExactPairTests;
                r.Remaining = rr.RemainingIntersections + rr.RemainingDegenerate + rr.RemainingFalseContacts;
                r.FromLists = rr.PartnerOldSides; r.FromLoop = rr.LoopOldSides; r.CachedAccepts = rr.CachedAccepts;
                r.LimitReached = rr.EvaluationLimitReached; r.StoppedByPairTests = rr.StoppedByPairTests;
                r.Triangles = op.Result.TriangleCount;
                if (r.LimitReached == false && r.Triangles > 0)
                    Assert.Equal("", MeshRobustRepair.NotCleanReason(op.Result));
                return r;
            } finally {
                MeshRoundingRepair.NoPartnerListsOnThisThread = false;
                MeshRoundingRepair.NoOldPartnersFirstOnThisThread = false;
                MeshRoundingRepair.CheckOnThisThread = false;
            }
        }

        static void AssertSame(Run master, Run lists)
        {
            Assert.Equal(master.Hash, lists.Hash);
            Assert.Equal(master.Evaluations, lists.Evaluations);
            MeshRoundingRepairStarFilterTests.AssertSameEffort(master.Enumerated, master.Made, lists.Enumerated, lists.Made);
            Assert.Equal(master.LimitReached, lists.LimitReached);
            Assert.Equal(master.StoppedByPairTests, lists.StoppedByPairTests);
            Assert.Equal(master.CachedAccepts, lists.CachedAccepts);
        }

        // the union at three sizes: the same mesh, evaluations and pair tests as the old loop, and every old side that was not
        // the cached one of the evaluation before read from the lists (n = 960: about 1 s for both runs)
        [Theory]
        [InlineData(240)]
        [InlineData(480)]
        [InlineData(960)]
        public void ShiftedCylinderUnion_IsTheOldLoopsBitForBit_WithEveryOldSideFromTheLists(int n)
        {
            DMesh3[] m = ShiftedCylinder(n);
            Run master = Union(m[0], m[1], lists: false);
            Run lists = Union(m[0], m[1], lists: true);
            AssertSame(master, lists);
            Assert.Equal(0, master.FromLists);
            Assert.Equal(0, lists.FromLoop);
            Assert.Equal(2 * n + 6, lists.FromLists);
            Assert.Equal(master.FromLoop, lists.FromLists);
        }

        // every evaluation, rejected or accepted, compared with the old loop (intersections and pair tests), and the lists
        // compared with every pair search (CheckOnThisThread)
        [Theory]
        [InlineData(30)]
        [InlineData(120)]
        public void ShiftedCylinderUnion_EveryEvaluationAgreesWithTheOldLoop(int n)
        {
            DMesh3[] m = ShiftedCylinder(n);
            Run master = Union(m[0], m[1], lists: false);
            Run checkedRun = Union(m[0], m[1], lists: true, check: true);
            AssertSame(master, checkedRun);
            Assert.True(checkedRun.FromLists > 0);
        }

        // accepted edits that reuse the old side of a rejected evaluation of the same removed triangles (a move tried at
        // another distance): the rejection leaves the lists as they were. The difference of a bumpy blob and its 2-ulp shift
        // has dozens of them, the difference of a capped cylinder and its copy turned by 1e-9 rad about z about a dozen,
        // each compared with the old loop
        [Theory]
        [InlineData("blob")]
        [InlineData("turned cylinder")]
        public void BlobDifference_AnAcceptAfterARejectionOfTheSameTriangles_AgreesWithTheOldLoop(string shape)
        {
            DMesh3 a, b;
            if (shape == "blob") {
                a = Blob(Vector3d.Zero, 12);
                b = Shifted(a, 2);
            } else {
                a = ShiftedCylinder(30)[0];
                b = new DMesh3(a);
                MeshTransforms.Rotate(b, Vector3d.Zero, new Quaterniond(Vector3d.AxisZ, 1e-9));
            }
            // (disable #2478 early doomed-component exit so the 2-ulp blob difference exercises repair_passes and CachedAccepts)
            bool prevNoEarly = MeshRoundingRepair.NoEarlyDoomedExitOnThisThread;
            MeshRoundingRepair.NoEarlyDoomedExitOnThisThread = true;
            Run master, checkedRun;
            try {
                master = Boolean(a, b, Ops.Difference, lists: false);
                checkedRun = Boolean(a, b, Ops.Difference, lists: true, check: true);
            } finally {
                MeshRoundingRepair.NoEarlyDoomedExitOnThisThread = prevNoEarly;
            }
            AssertSame(master, checkedRun);
            // (the difference of a solid and its 2-ulp copy: slivers, all removed by the rounding)
            Assert.Equal(0, checkedRun.Triangles);
            Assert.True(checkedRun.CachedAccepts > 0, "no accepted edit after a rejected evaluation of the same triangles");
            Assert.True(checkedRun.FromLists > 0);
        }

        // a budget that stops the repair part way: with the lists the effort counted is at most the old loop's at every
        // evaluation (fewer exact tests made, #2380 (b2)), so the stop lands at the same evaluation or a later one, and the
        // result is no less clean (the edits before the earlier stop are the same; every accepted edit keeps or lowers the defects)
        [Theory]
        [InlineData(20000)]
        [InlineData(60000)]
        public void ShiftedCylinderUnion_TheEffortLimitStopsNoEarlier(long budget)
        {
            DMesh3[] m = ShiftedCylinder(240);
            Run master = Union(m[0], m[1], lists: false, maxPairTests: budget);
            Run lists = Union(m[0], m[1], lists: true, maxPairTests: budget);
            Assert.True(master.LimitReached && master.StoppedByPairTests, "the budget does not stop the repair");
            MeshRoundingRepairStarFilterTests.AssertStopsNoEarlier(master.Evaluations, master.Remaining, lists.Evaluations, lists.Remaining);
        }

        // the 2^k frames give the same bits after mapping back; every frame a clean result
        [Theory, MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void ShiftedCylinderUnion_IsInvariantUnderTheExactSimilarities(string frame)
        {
            Similarity s = Similarity.ByName(frame);
            DMesh3[] m = ShiftedCylinder(60);
            var op = new ExactMeshBoolean(Invariance.Transformed(m[0], s), Invariance.Transformed(m[1], s), Ops.Union);
            Assert.True(op.Compute(), $"{s.Name}: {op.Error}");
            Assert.Equal("", MeshRobustRepair.NotCleanReason(op.Result));
            // (the 2^k frames take the same path: the old sides from the lists)
            if (s.IsExact)
                Assert.True(op.Rounding.PartnerOldSides > 0, s.Name);
            if (s.IsExact && s != Similarity.Identity) {
                var op0 = new ExactMeshBoolean(m[0], m[1], Ops.Union);
                Assert.True(op0.Compute(), op0.Error);
                Assert.Equal(Hash(op0.Result), Hash(Invariance.MappedBack(op.Result, s)));
            }
        }

        // Compute twice on one instance: the same result (the lists of the first Apply are not read by the second)
        [Fact]
        public void ShiftedCylinderUnion_ComputeTwice_SameResult()
        {
            DMesh3[] m = ShiftedCylinder(120);
            var op = new ExactMeshBoolean(m[0], m[1], Ops.Union);
            Assert.True(op.Compute(), op.Error);
            string first = Hash(op.Result);
            long evaluations = op.Rounding.Evaluations, fromLists = op.Rounding.PartnerOldSides;
            Assert.True(op.Compute(), op.Error);
            Assert.Equal(first, Hash(op.Result));
            Assert.Equal(evaluations, op.Rounding.Evaluations);
            Assert.Equal(fromLists, op.Rounding.PartnerOldSides);
        }

        // a non-fan case: a bumpy blob and its 2-ulp shift (rim collapses on curved walls, about 1,400 evaluations)
        [Fact]
        public void BlobUnion_IsTheOldLoopsBitForBit()
        {
            DMesh3 a = Blob(Vector3d.Zero, 24), b = Shifted(a, 2);
            Run master = Union(a, b, lists: false);
            Run lists = Union(a, b, lists: true);
            AssertSame(master, lists);
            Assert.Equal(0, lists.FromLoop);
            Assert.True(lists.FromLists > 1000);
        }

        // every vertex moved by `ulps` ulps of (|x| + 1) along x
        internal static DMesh3 Shifted(DMesh3 a, int ulps)
        {
            var b = new DMesh3(a);
            foreach (int vid in b.VertexIndices()) {
                Vector3d v = b.GetVertex(vid);
                double w = Math.Abs(v.x) + 1;
                v.x += ulps * (NextUp(w) - w);
                b.SetVertex(vid, v);
            }
            return b;
        }

        internal static DMesh3 Blob(Vector3d c, int edgeVertices)
        {
            DMesh3 m = new Sphere3Generator_NormalizedCube() { EdgeVertices = edgeVertices, Radius = 1 }.Generate().MakeDMesh();
            foreach (int v in m.VertexIndices()) {
                Vector3d p = m.GetVertex(v).Normalized;
                double s = 1 + 0.2 * Math.Sin(5 * p.x + 0.3) * Math.Sin(6 * p.y + 0.7) * Math.Sin(7 * p.z + 1.1);
                m.SetVertex(v, c + p * s);
            }
            return m;
        }
    }
}
