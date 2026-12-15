using System;
using System.Collections.Generic;
using System.Linq;
using System.Text.RegularExpressions;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// The near-contact measurement of the cluster stage (#1047: RepairDiagnostics.ContactRecord, ContactLines; MeshRoundingRepairContact.cs):
    /// the robust triangle distance, the relation NEAR_k (distance at most 2^k ulps of the largest coordinate, no shared vertex id, neither
    /// triangle degenerate), the ring, the closure with its cap, the split by mesh adjacency and the gap, on procedural fixtures with known
    /// answers; and the repair unchanged with the measurement on and off
    /// </summary>
    public class MeshRoundingRepairClusterContactTests
    {
        // every coordinate in [1024, 2048): the largest coordinate's ulp is 2^-42, and z = Z + o u is exact
        const double B = 1024, Z = 1500;
        static readonly double U = Math.Pow(2, -42);

        static int Tri(DMesh3 m, Vector3d a, Vector3d b, Vector3d c)
        {
            return m.AppendTriangle(m.AppendVertex(a), m.AppendVertex(b), m.AppendVertex(c));
        }

        static Vector3d P(double x, double y, double ulps) { return new Vector3d(B + x, B + y, Z + ulps * U); }

        static RepairDiagnostics.ContactRecord Measure(DMesh3 m, int[] cluster, int cap = 2000)
        {
            var s = new MeshRoundingRepair.ContactSnapshot(m);
            Assert.Equal(U, s.Ulp);
            return MeshRoundingRepair.MeasureContact(s, cluster, cap);
        }

        // ---- the distance ----

        [Fact]
        public void Distance_ParallelSheetsAtUlps_Exact_LibraryDistanceRoundsToZero()
        {
            foreach (double o in new[] { 1.0, 3, 32, 300 }) {
                var A = new Triangle3d(P(1, 1, 0), P(3, 1, 0), P(1, 3, 0));
                var S = new Triangle3d(P(0, 0, o), P(6, 0, o), P(0, 6, o));
                Assert.Equal(o * U, MeshRoundingRepair.TriangleDistance(ref A, ref S));
                Assert.Equal(o * U, MeshRoundingRepair.TriangleDistance(ref S, ref A));
            }
            // (why the library's distance is not used: it rounds 3 ulps at these coordinates to 0)
            var a = new Triangle3d(P(1, 1, 0), P(3, 1, 0), P(1, 3, 0));
            var b = new Triangle3d(P(0, 0, 3), P(6, 0, 3), P(0, 6, 3));
            Assert.Equal(0, new DistTriangle3Triangle3(a, b).Get());
        }

        [Fact]
        public void Distance_CrossingIsZero_TouchingAboutZero_AndAgreesWithTheLibraryAtUnitScale()
        {
            // an edge of B through the interior of A
            var A = new Triangle3d(P(0, 0, 0), P(4, 0, 0), P(0, 4, 0));
            var X = new Triangle3d(P(1, 1, -1e12), P(1, 1, 1e12), P(2, 1.5, 1e12));
            Assert.Equal(0, MeshRoundingRepair.TriangleDistance(ref A, ref X));
            // a vertex of B on A's face
            var T = new Triangle3d(P(1, 1, 0), P(1, 2, 1e12), P(2, 1, 1e12));
            Assert.Equal(0, MeshRoundingRepair.TriangleDistance(ref A, ref T));
            // skew edges: A's edge along x at z 0, the edge of E along y at height 5 ulps above it, E rising from there
            var E = new Triangle3d(P(2, -1, 5), P(2, 1, 5), P(2, 0, 4101));
            var F = new Triangle3d(P(0, 0, 0), P(4, 0, 0), P(2, -3, -4096));
            Assert.Equal(5 * U, MeshRoundingRepair.TriangleDistance(ref F, ref E));
            Assert.Equal(5 * U, MeshRoundingRepair.TriangleDistance(ref E, ref F));
            // well-separated pairs at unit scale: the same as DistTriangle3Triangle3
            var rnd = new Random(7);
            for (int i = 0; i < 200; ++i) {
                Func<double, Vector3d> r = off => new Vector3d(rnd.NextDouble(), rnd.NextDouble(), rnd.NextDouble() + off);
                var p = new Triangle3d(r(0), r(0), r(0));
                var q = new Triangle3d(r(0.5), r(0.5), r(0.5));
                double lib = new DistTriangle3Triangle3(p, q).Get();
                double ours = MeshRoundingRepair.TriangleDistance(ref p, ref q);
                if (lib > 1e-6)
                    Assert.True(Math.Abs(lib - ours) <= 1e-9 * Math.Max(1, lib), i + ": " + lib + " " + ours);
                else
                    Assert.True(ours <= 1e-6, i + ": " + lib + " " + ours);
            }
        }

        // ---- the fixtures ----

        // a cluster triangle at Z and sheets at 1, 3, 10, 17, 100, 300 ulps above it (each over all of it, no shared vertex)
        static DMesh3 Stack(out int cluster)
        {
            var m = new DMesh3();
            cluster = Tri(m, P(1, 1, 0), P(3, 1, 0), P(1, 3, 0));
            foreach (double o in new[] { 1.0, 3, 10, 17, 100, 300 })
                Tri(m, P(0, 0, o), P(6, 0, o), P(0, 6, o));
            return m;
        }

        [Fact]
        public void Stack_RingAndClosure_PerK()
        {
            DMesh3 m = Stack(out int c);
            RepairDiagnostics.ContactRecord r = Measure(m, new[] { c });
            // k = 0: the sheet at 1 ulp (the next is 2 ulps from it); k = 4: 1, 3, 10 near the cluster, 17 near 1 (16 ulps) only: the
            // closure is transitive; k = 8: up to 100, and 300 through 100 (200 ulps)
            Assert.Equal(new[] { 1, 3, 5 }, r.Ring1);
            Assert.Equal(new[] { 1, 4, 6 }, r.Closure);
            Assert.Equal(new[] { 0, 0, 0 }, r.Adjacent);
            Assert.Equal(r.Closure, r.NonAdjacent);
            Assert.Equal(new[] { false, false, false }, r.Capped);
            Assert.Equal(1.0, r.GapUlps);
            Assert.Equal(0.0, RepairDiagnostics.GapLog2(r.GapUlps));
        }

        [Fact]
        public void Gap32_NotNearAtK4_NearAtK8()
        {
            var m = new DMesh3();
            int c = Tri(m, P(1, 1, 0), P(3, 1, 0), P(1, 3, 0));
            Tri(m, P(0, 0, 32), P(6, 0, 32), P(0, 6, 32));
            RepairDiagnostics.ContactRecord r = Measure(m, new[] { c });
            Assert.Equal(new[] { 0, 0, 1 }, r.Ring1);
            Assert.Equal(new[] { 0, 0, 1 }, r.Closure);
            Assert.Equal(32.0, r.GapUlps);
            Assert.Equal(5.0, RepairDiagnostics.GapLog2(r.GapUlps));
        }

        [Fact]
        public void TetOverSheet_AllFourFacesWithin8Ulps()
        {
            // the cluster: a sheet triangle; a tet (its four triangles share vertices) with its bottom face 8 ulps above it: every face of the
            // tet has a bottom corner 8 ulps above the sheet, so all four are near from k = 4 on, none at k = 0
            var m = new DMesh3();
            int c = Tri(m, P(0, 0, 0), P(10, 0, 0), P(0, 10, 0));
            int a = m.AppendVertex(P(1, 1, 8)), b = m.AppendVertex(P(4, 1, 8)), d = m.AppendVertex(P(1, 4, 8)), apex = m.AppendVertex(new Vector3d(B + 2, B + 2, Z + 0.5));
            m.AppendTriangle(a, d, b); m.AppendTriangle(a, b, apex); m.AppendTriangle(b, d, apex); m.AppendTriangle(d, a, apex);
            RepairDiagnostics.ContactRecord r = Measure(m, new[] { c });
            Assert.Equal(new[] { 0, 4, 4 }, r.Ring1);
            Assert.Equal(new[] { 0, 4, 4 }, r.Closure);
            Assert.Equal(new[] { 0, 4, 4 }, r.NonAdjacent);
            Assert.Equal(8.0, r.GapUlps);
        }

        // the cluster C1, C2 (no shared vertex); R shares the vertex v with C1 and lies 1 ulp above C2; S lies 4 ulps below C2 and shares
        // nothing; E shares C2's edge (a mesh neighbour, outside the cluster) and is near nothing else
        static DMesh3 Rim(out int[] cluster, out int r, out int s, out int e)
        {
            var m = new DMesh3();
            int c0 = m.AppendVertex(P(0, 0, 0)), c1 = m.AppendVertex(P(10, 0, 0)), c2 = m.AppendVertex(P(0, 10, 0));
            int C2 = m.AppendTriangle(c0, c1, c2);
            e = m.AppendTriangle(c1, c0, m.AppendVertex(P(5, -5, 0)));
            int v = m.AppendVertex(P(20, 20, 1));
            int C1 = m.AppendTriangle(v, m.AppendVertex(P(30, 20, 1)), m.AppendVertex(P(20, 30, 1)));
            r = m.AppendTriangle(m.AppendVertex(P(2, 2, 1)), m.AppendVertex(P(5, 2, 1)), v);
            s = Tri(m, P(1, 1, -4), P(4, 1, -4), P(1, 4, -4));
            cluster = new[] { C1, C2 };
            return m;
        }

        [Fact]
        public void Rim_AdjacentAndNonAdjacent_SharedVertexPairsNotNear()
        {
            DMesh3 m = Rim(out int[] cluster, out int R, out int S, out int E);
            RepairDiagnostics.ContactRecord r = Measure(m, cluster);
            // k = 0: R (1 ulp above C2, mesh-adjacent through v); k = 4 and 8: R and S (4 ulps, not adjacent). E is at distance 0 from C2 by
            // their common edge and never near (a shared vertex id)
            Assert.Equal(new[] { 1, 2, 2 }, r.Ring1);
            Assert.Equal(new[] { 1, 2, 2 }, r.Closure);
            Assert.Equal(new[] { 1, 1, 1 }, r.Adjacent);
            Assert.Equal(new[] { 0, 1, 1 }, r.NonAdjacent);
            // the gap: the nearest non-adjacent triangle is S (R is nearer but adjacent; E shares C2's vertices)
            Assert.Equal(4.0, r.GapUlps);
            var snap = new MeshRoundingRepair.ContactSnapshot(m);
            Assert.False(snap.Near(cluster[1], E, 1e6 * U));
            Assert.True(snap.Near(cluster[1], R, U));
            Assert.False(snap.Near(cluster[0], R, 1e6 * U));
            Assert.Equal(0, snap.Distance(cluster[1], E));
        }

        // a chain T0 .. TL: Ti at i ulps above Z over x in [2i, 2i + 3]; Ti and Ti+1 are 1 ulp apart, Ti and Ti+2 a unit apart
        static DMesh3 Chain(int L, out int first)
        {
            var m = new DMesh3();
            first = -1;
            for (int i = 0; i <= L; ++i) {
                int t = Tri(m, P(2 * i, 0, i), P(2 * i + 3, 0, i), P(2 * i, 3, i));
                if (i == 0) first = t;
            }
            return m;
        }

        [Fact]
        public void Chain_ClosureIsTheChain_CapExact()
        {
            const int L = 6;
            DMesh3 m = Chain(L, out int t0);
            RepairDiagnostics.ContactRecord r = Measure(m, new[] { t0 });
            Assert.Equal(new[] { 1, 1, 1 }, r.Ring1);
            Assert.Equal(new[] { L, L, L }, r.Closure);
            Assert.Equal(new[] { false, false, false }, r.Capped);
            // the cap: exactly L is not capped; L - 1 is
            r = Measure(m, new[] { t0 }, cap: L);
            Assert.Equal(new[] { L, L, L }, r.Closure);
            Assert.Equal(new[] { false, false, false }, r.Capped);
            r = Measure(m, new[] { t0 }, cap: L - 1);
            Assert.Equal(new[] { L - 1, L - 1, L - 1 }, r.Closure);
            Assert.Equal(new[] { true, true, true }, r.Capped);
            Assert.Equal(1.0, r.GapUlps);
        }

        [Fact]
        public void DegenerateTriangles_NotNear()
        {
            var m = new DMesh3();
            int c = Tri(m, P(1, 1, 0), P(3, 1, 0), P(1, 3, 0));
            // a collinear triangle 1 ulp above the cluster
            Tri(m, P(1, 1, 1), P(2, 1, 1), P(3, 1, 1));
            RepairDiagnostics.ContactRecord r = Measure(m, new[] { c });
            Assert.Equal(new[] { 0, 0, 0 }, r.Ring1);
            Assert.True(double.IsPositiveInfinity(r.GapUlps));
        }

        [Fact]
        public void Lines_Format()
        {
            var d = new RepairDiagnostics();
            // (triangle 0 is the cluster of both: the stack's 1, 4, 6 and the chain's 6, 6, 6)
            d.Clusters.Add(new RepairDiagnostics.ClusterRecord { Contact = Measure(Stack(out _), new[] { 0 }) });
            d.Clusters.Add(new RepairDiagnostics.ClusterRecord { Contact = Measure(Chain(6, out _), new[] { 0 }) });
            d.Clusters.Add(new RepairDiagnostics.ClusterRecord());
            List<string> lines = d.ContactLines().ToList();
            Assert.Equal(3, lines.Count);
            Assert.Equal("k=0 clusters=2 ring1(min/med/p90/max)=1/1/1/1 closure(min/med/p90/max)=1/1/6/6 capped=0 nonadjacent_share=1 gap_log2(min/med/p90)=0/0/0 gap_zero=0 gap_none=0", lines[0]);
            Assert.StartsWith("k=4 clusters=2 ring1(min/med/p90/max)=1/1/3/3 closure(min/med/p90/max)=4/4/6/6 ", lines[1]);
            Assert.StartsWith("k=8 clusters=2 ring1(min/med/p90/max)=1/1/5/5 closure(min/med/p90/max)=6/6/6/6 ", lines[2]);
            foreach (string l in lines)
                Assert.True(l.Length < 600, l);
            Assert.All(new RepairDiagnostics().ContactLines(), l => Assert.Contains("clusters=0 ring1(min/med/p90/max)=-/-/-/-", l));
        }

        // ---- in the stage ----

        static MeshRoundingRepair Repair(string name, out DMesh3 mesh, bool diag, bool contact, bool keep = false, Action<MeshRoundingRepair> hook = null)
        {
            return ClusterMoveFixtures.Repair(name, out mesh, r => {
                r.ClusterMove = true; r.CollectDiagnostics = diag; r.CollectContact = contact; r.CollectClusterCandidates = keep;
                if (hook != null) r.AtClusterStageForTests = hook;
            });
        }

        static string Stage(MeshRoundingRepair r) { return r.ClusterMoves + " " + r.ClusterProposals + " " + r.ClusterStageRuns + " " + r.DirtyTreeBuilds; }

        static string Lines(RepairDiagnostics d, bool stripContact)
        {
            string s = string.Join("\n", new[] { d.ClusterSummary(), d.ClusterClassSummary() }.Concat(d.ClusterRungLines()).Concat(d.AuditLines())
                .Concat(d.ClusterLines(int.MaxValue)).Concat(d.Lines()).Concat(new[] { d.Summary() }));
            return stripContact ? Regex.Replace(s, " contact_k8_closure=-?[0-9]+", "") : s;
        }

        [Theory]
        [MemberData(nameof(InputNames))]
        public void ContactOnAndOff_SameMeshCountersAndLines(string name)
        {
            MeshRoundingRepair plain = Repair(name, out DMesh3 mPlain, diag: false, contact: false);
            MeshRoundingRepair on = Repair(name, out DMesh3 mOn, diag: true, contact: true);
            MeshRoundingRepair off = Repair(name, out DMesh3 mOff, diag: true, contact: false);
            string f = ClusterMoveFixtures.Fingerprint(plain, mPlain);
            Assert.Equal(f, ClusterMoveFixtures.Fingerprint(on, mOn));
            Assert.Equal(f, ClusterMoveFixtures.Fingerprint(off, mOff));
            Assert.Equal(Stage(plain), Stage(on));
            Assert.Equal(Stage(plain), Stage(off));
            Assert.Equal(Lines(off.Diagnostics, true), Lines(on.Diagnostics, true));
            Assert.All(off.Diagnostics.Clusters, c => Assert.Null(c.Contact));
            // with it on: every cluster of round 0 measured, none of a later round
            Assert.All(on.Diagnostics.Clusters, c => Assert.Equal(c.Round == 0, c.Contact != null));
            Assert.Null(plain.Diagnostics);
        }

        public static IEnumerable<object[]> InputNames() { return ClusterMoveFixtures.InputNames(); }

        [Theory]
        [InlineData("pyramid on slab")]
        [InlineData("tet inside pyramid on sheet")]
        [InlineData("cluster one round")]
        public void Stage_MeasuresEachClusterAtTheMeshOfTheStageEntry(string name)
        {
            // the mesh at the stage's entry (a run that stops there), and the clusters the stage tried (a full run)
            MeshRoundingRepair.ContactSnapshot entry = null;
            Repair(name, out _, diag: true, contact: true, hook: rr => entry = new MeshRoundingRepair.ContactSnapshot(rr.Mesh));
            Assert.NotNull(entry);
            MeshRoundingRepair.ContactSnapshot.BuiltOnThisThread = 0;
            MeshRoundingRepair r = Repair(name, out _, diag: true, contact: true, keep: true);
            RepairDiagnostics d = r.Diagnostics;
            // (one copy of the mesh, at the stage's entry, for every cluster: not the mesh after a move accepted in round 0)
            Assert.Equal(r.ClusterStageRuns, MeshRoundingRepair.ContactSnapshot.BuiltOnThisThread);
            Assert.NotEmpty(d.Clusters);
            int measured = 0;
            foreach (RepairDiagnostics.ClusterRecord c in d.Clusters) {
                if (c.Round != 0) { Assert.Null(c.Contact); continue; }
                measured++;
                RepairDiagnostics.ContactRecord x = MeshRoundingRepair.MeasureContact(entry, c.TriangleIds, 2000);
                Assert.Equal(x.Ring1, c.Contact.Ring1);
                Assert.Equal(x.Closure, c.Contact.Closure);
                Assert.Equal(x.Adjacent, c.Contact.Adjacent);
                Assert.Equal(x.NonAdjacent, c.Contact.NonAdjacent);
                Assert.Equal(x.Capped, c.Contact.Capped);
                Assert.Equal(x.GapUlps, c.Contact.GapUlps);
                // the ring is in the closure, the closure is adjacent plus not, and k grows the sets
                for (int k = 0; k < 3; ++k) {
                    Assert.True(c.Contact.Ring1[k] <= c.Contact.Closure[k]);
                    Assert.Equal(c.Contact.Closure[k], c.Contact.Adjacent[k] + c.Contact.NonAdjacent[k]);
                    if (k > 0) Assert.True(c.Contact.Closure[k] >= c.Contact.Closure[k - 1]);
                }
            }
            Assert.True(measured > 0);
            foreach (string l in d.ContactLines().Concat(d.ClusterLines(40)))
                Assert.True(l.Length < 600, l);
            Assert.Contains(" contact_k8_closure=" + d.Clusters[0].Contact.Closure[2], d.ClusterLines(1).First());
        }
    }
}
