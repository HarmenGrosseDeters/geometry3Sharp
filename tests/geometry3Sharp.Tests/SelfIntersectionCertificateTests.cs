using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;
using Ops = g3.ExactMeshBoolean.Operations;

namespace geometry3Sharp.Tests
{
    // EMBER lever 2 (#2273): the certificate that a pipeline result has no self-intersections lets the next boolean skip the self-pairs of
    // that operand. The tests: the stamp, the chain with and without certificates (the same results, bit for bit), the edited mesh, the
    // dirty result, the operand without a certificate, frames, determinism and reuse.
    // (the switch SelfIntersectionCertificate.Enabled is per thread ([ThreadStatic]); the class's tests are in one collection, so they run one after the other)
    [Collection("SelfIntersectionCertificate")]
    public class SelfIntersectionCertificateTests
    {
        static DMesh3 Cube(double lo = 0, double hi = 10) => ScenarioParts.Box(new Vector3d(lo, lo, lo), new Vector3d(hi, hi, hi));

        // 64-bit hash of the vertices (bit patterns) and triangles of a mesh, by id
        static ulong Hash(DMesh3 m)
        {
            ulong h = 1469598103934665603UL;
            Action<ulong> mix = x => { h ^= x; h *= 1099511628211UL; };
            mix((ulong)m.VertexCount); mix((ulong)m.TriangleCount);
            foreach (int v in m.VertexIndices()) {
                Vector3d p = m.GetVertex(v);
                mix((ulong)v); mix((ulong)BitConverter.DoubleToInt64Bits(p.x)); mix((ulong)BitConverter.DoubleToInt64Bits(p.y)); mix((ulong)BitConverter.DoubleToInt64Bits(p.z));
            }
            foreach (int t in m.TriangleIndices()) {
                Index3i f = m.GetTriangle(t);
                mix((ulong)t); mix((ulong)(uint)f.a); mix((ulong)(uint)f.b); mix((ulong)(uint)f.c);
            }
            return h;
        }

        // the S2 chain through SolidBooleanPipeline, `steps` steps in frame s: the hash of every result and the number of self-joins skipped per step
        static (List<ulong> hashes, List<int> skipped, List<DMesh3> results) Chain(int steps, bool certificates, Similarity s = null)
        {
            s = s ?? Similarity.Identity;
            bool old = SelfIntersectionCertificate.Enabled;
            SelfIntersectionCertificate.Enabled = certificates;
            try {
                var hashes = new List<ulong>();
                var skipped = new List<int>();
                var results = new List<DMesh3>();
                DMesh3 cur = Invariance.Transformed(ScenarioParts.Box(Vector3d.Zero, new Vector3d(100, 60, 8)), s);
                foreach (var (name, op, tool0) in ScenarioS2BooleanChainTests.Chain().Take(steps)) {
                    var p = new SolidBooleanPipeline(cur, Invariance.Transformed(tool0, s), op);
                    ExactMeshBoolean last = null;
                    p.ConfigureBoolean = o => last = o;
                    Assert.True(p.Compute(), $"{name}: {p.Status} {p.Error}");
                    long n = 0;
                    if (last != null)
                        last.Counts.TryGetValue("self_join_skipped", out n);
                    skipped.Add((int)n);
                    cur = p.Result;
                    hashes.Add(Hash(cur));
                    results.Add(cur);
                }
                return (hashes, skipped, results);
            } finally { SelfIntersectionCertificate.Enabled = old; }
        }

        // ---- the stamp ----

        [Fact]
        public void Certificate_IsValid_OnlyForTheMeshAsCertified()
        {
            DMesh3 m = Cube();
            Assert.False(SelfIntersectionCertificate.IsValid(m));
            SelfIntersectionCertificate.Issue(m);
            Assert.True(SelfIntersectionCertificate.IsValid(m));
            Assert.True(SelfIntersectionCertificate.IsValid(m));        // (checking changes nothing)
            // a copy is another object
            Assert.False(SelfIntersectionCertificate.IsValid(new DMesh3(m)));
            // revoked
            SelfIntersectionCertificate.Revoke(m);
            Assert.False(SelfIntersectionCertificate.IsValid(m));
            // switched off
            SelfIntersectionCertificate.Issue(m);
            SelfIntersectionCertificate.Enabled = false;
            try { Assert.False(SelfIntersectionCertificate.IsValid(m)); } finally { SelfIntersectionCertificate.Enabled = true; }
            Assert.True(SelfIntersectionCertificate.IsValid(m));
        }

        public static IEnumerable<object[]> Edits()
        {
            foreach (string e in new[] { "SetVertex", "SetVertexSame", "AppendVertex", "AppendTriangle", "RemoveTriangle", "FlipTriangle", "RawVertexBuffer", "RawVertexBufferBack", "RawTriangleBuffer" })
                yield return new object[] { e };
        }

        // a mesh edited after the certificate was issued is not certified any more, by whatever way it was edited
        [Theory, MemberData(nameof(Edits))]
        public void EditedMesh_LosesItsCertificate(string edit)
        {
            DMesh3 m = Cube();
            SelfIntersectionCertificate.Issue(m);
            Assert.True(SelfIntersectionCertificate.IsValid(m));
            int v0 = m.VertexIndices().First(), t0 = m.TriangleIndices().First();
            switch (edit) {
                case "SetVertex": m.SetVertex(v0, m.GetVertex(v0) + new Vector3d(0.5, 0, 0)); break;
                case "SetVertexSame": m.SetVertex(v0, m.GetVertex(v0)); break;     // (the timestamps change)
                case "AppendVertex": m.AppendVertex(new Vector3d(50, 50, 50)); break;
                case "AppendTriangle": { int a = m.AppendVertex(new Vector3d(20, 0, 0)), b = m.AppendVertex(new Vector3d(21, 0, 0)), c = m.AppendVertex(new Vector3d(20, 1, 0)); m.AppendTriangle(a, b, c); break; }
                case "RemoveTriangle": m.RemoveTriangle(t0); break;
                case "FlipTriangle": m.ReverseTriOrientation(t0); break;
                case "RawVertexBuffer": {
                    // (no timestamp changes: the hash does)
                    int ts = m.Timestamp, sts = m.ShapeTimestamp;
                    m.VerticesBuffer[3 * v0] = m.VerticesBuffer[3 * v0] + 0.25;
                    Assert.Equal(ts, m.Timestamp); Assert.Equal(sts, m.ShapeTimestamp);
                    break;
                }
                case "RawVertexBufferBack": {
                    // (an edit and its undo through the buffer: the same mesh again, the certificate is valid again; that is right)
                    double x = m.VerticesBuffer[3 * v0];
                    m.VerticesBuffer[3 * v0] = x + 1;
                    Assert.False(SelfIntersectionCertificate.IsValid(m));
                    m.VerticesBuffer[3 * v0] = x;
                    Assert.True(SelfIntersectionCertificate.IsValid(m));
                    return;
                }
                case "RawTriangleBuffer": {
                    int ts = m.Timestamp;
                    var tb = m.TrianglesBuffer;
                    int b = tb[3 * t0 + 1], c = tb[3 * t0 + 2];
                    tb[3 * t0 + 1] = c; tb[3 * t0 + 2] = b;
                    Assert.Equal(ts, m.Timestamp);
                    break;
                }
            }
            Assert.False(SelfIntersectionCertificate.IsValid(m), edit);
        }

        // ---- the boolean ----

        // an operand that is a certified clean cube: its self-join is skipped, the same result as without
        [Fact]
        public void ExactMeshBoolean_SkipsTheSelfJoin_OfACertifiedInput_AndGivesTheSameResult()
        {
            DMesh3 a = Cube(), b = Cube(5, 15);
            SelfIntersectionCertificate.Issue(a);
            var plain = new ExactMeshBoolean(a, b, Ops.Union);
            Assert.True(plain.Compute(), plain.Error);
            Assert.Equal(0L, plain.Counts["self_join_skipped"]);
            var skip = new ExactMeshBoolean(a, b, Ops.Union) { CertifiedInputs = SelfIntersectionCertificate.ValidOf(new List<DMesh3> { a, b }) };
            Assert.True(skip.Compute(), skip.Error);
            Assert.True(skip.Counts["self_join_skipped"] > 0);
            Assert.Equal(Hash(plain.Result), Hash(skip.Result));
            Assert.Equal(0, skip.SelfIntersectingPairs);
        }

        // an input that the boolean replaces by a prepared copy (ByNesting turns the inner shell of two nested outward cubes around) is not the
        // mesh that was certified: no skip, the same result as without the certificate
        [Fact]
        public void APreparedCopyOfACertifiedInput_IsNotSkipped()
        {
            DMesh3 a = Cube(0, 10); new MeshEditor(a).AppendMesh(Cube(3, 7));     // two nested shells, both outward: no self-intersection
            DMesh3 b = Cube(5, 15);
            SelfIntersectionCertificate.Issue(a);
            var op = new ExactMeshBoolean(a, b, Ops.Union) { Orientation = ExactMeshBoolean.OrientationModes.ByNesting, CertifiedInputs = SelfIntersectionCertificate.ValidOf(new List<DMesh3> { a, b }) };
            Assert.True(op.Compute(), op.Error);
            Assert.Equal(0L, op.Counts["self_join_skipped"]);
            var plain = new ExactMeshBoolean(a, b, Ops.Union) { Orientation = ExactMeshBoolean.OrientationModes.ByNesting };
            Assert.True(plain.Compute(), plain.Error);
            Assert.Equal(Hash(plain.Result), Hash(op.Result));
        }

        // the skip is what drops the pairs: a mesh that does intersect itself, marked as certified by hand, gets no self-pairs; unmarked it does;
        // the operand that is not marked is never skipped
        [Fact]
        public void TheSkipIsPerInput_AndDropsTheSelfPairsOfThatInputOnly()
        {
            DMesh3 crossing = Cube(); new MeshEditor(crossing).AppendMesh(Cube(5, 15));      // two cubes in one mesh: self-intersecting
            DMesh3 tool = Cube(100, 110);
            var full = new ExactMeshBoolean(crossing, tool, Ops.Union) { Orientation = ExactMeshBoolean.OrientationModes.AreaMajority };
            full.Compute();
            Assert.True(full.SelfIntersectingPairs > 0, "the mesh intersects itself");
            var forged = new ExactMeshBoolean(crossing, tool, Ops.Union) { CertifiedInputs = new[] { true, false } };
            forged.Compute();
            Assert.Equal(0, forged.SelfIntersectingPairs);
            // (the second input is the one with the pairs: not marked, so they are found)
            var other = new ExactMeshBoolean(tool, crossing, Ops.Union) { CertifiedInputs = new[] { true, false } };
            other.Compute();
            Assert.True(other.SelfIntersectingPairs > 0, "the unmarked input is joined with itself");
        }

        // a certified result that is edited so that it intersects itself is not skipped: ValidOf is false, the pairs are found
        [Fact]
        public void EditedCertifiedMesh_GetsTheFullSelfJoin()
        {
            DMesh3 a = Cube();
            SelfIntersectionCertificate.Issue(a);
            int v = a.VertexIndices().First(vid => a.GetVertex(vid).x == 0 && a.GetVertex(vid).y == 0 && a.GetVertex(vid).z == 0);
            a.SetVertex(v, new Vector3d(14, 14, 14));       // through the opposite corner: the cube folds into itself
            Assert.Null(SelfIntersectionCertificate.ValidOf(new List<DMesh3> { a }));
            DMesh3 tool = Cube(100, 110);
            var op = new ExactMeshBoolean(new List<DMesh3> { a, tool }, Ops.Union) { CertifiedInputs = SelfIntersectionCertificate.ValidOf(new List<DMesh3> { a, tool }) };
            op.Compute();
            Assert.Equal(0L, op.Counts["self_join_skipped"]);
            Assert.True(op.SelfIntersectingPairs > 0, "the folded cube intersects itself");
        }

        // ---- the pipeline ----

        [Fact]
        public void Pipeline_IssuesACertificate_OnlyForACleanResult()
        {
            var clean = new SolidBooleanPipeline(Cube(), Cube(5, 15), Ops.Union);
            Assert.True(clean.Compute());
            Assert.True(clean.Report.Clean);
            Assert.True(SelfIntersectionCertificate.IsValid(clean.Result));
            // two cubes that touch along an edge: a result with contacts is not clean, and not certified
            var touch = new SolidBooleanPipeline(Cube(0, 10), ScenarioParts.Box(new Vector3d(10, 10, 0), new Vector3d(20, 20, 10)), Ops.Union);
            Assert.True(touch.Compute());
            Assert.False(touch.Report.Clean, "the result has a contact");
            Assert.False(SelfIntersectionCertificate.IsValid(touch.Result));
            // a plain ExactMeshBoolean result is not certified
            var plain = new ExactMeshBoolean(Cube(), Cube(5, 15), Ops.Union);
            Assert.True(plain.Compute());
            Assert.False(SelfIntersectionCertificate.IsValid(plain.Result));
        }

        // the condition of the certificate is Report.Clean (M1: "ContactsResult == 0" instead): a result that is unclean with no contacts (a crossing,
        // an open edge) gets none
        [Theory]
        [InlineData("", 0, 12, true)]
        [InlineData("self-intersections", 0, 12, false)]
        [InlineData("not closed", 0, 12, false)]
        [InlineData("self-intersections", 3, 12, false)]
        [InlineData("", 0, 0, false)]
        public void Certifiable_FollowsTheCleanReport_NotTheContacts(string reason, int contacts, int triangles, bool expected)
        {
            var report = new SolidBooleanReport { NotCleanReason = reason, ContactsResult = contacts };
            DMesh3 mesh = triangles > 0 ? Cube() : new DMesh3();
            Assert.Equal(expected, SolidBooleanPipeline.Certifiable(report, mesh));
        }

        // the chain: with and without certificates the same result at every step, bit for bit; with them the self-join of the previous result is skipped
        [Fact]
        public void Chain_GivesTheSameResultsWithAndWithoutCertificates()
        {
            int steps = 24;
            var off = Chain(steps, certificates: false);
            var on = Chain(steps, certificates: true);
            Assert.Equal(off.hashes, on.hashes);
            Assert.All(off.skipped, n => Assert.Equal(0, n));
            Assert.Equal(0, on.skipped[0]);     // (the plate is the caller's)
            Assert.True(on.skipped.Skip(1).All(n => n > 0), "a step after the first skips the self-join of the previous result: " + string.Join(",", on.skipped));
        }

        // random chains of boxes on a lattice (faces coplanar with the faces of the part, edges and vertices touching) and rotated cylinders, unions and
        // differences: the same result at every step with and without certificates (also where a step is refused: the same status)
        [Theory]
        [InlineData(1), InlineData(2), InlineData(3), InlineData(4), InlineData(5), InlineData(6)]
        public void RandomChains_GiveTheSameResultsWithAndWithoutCertificates(int seed)
        {
            var results = new List<List<string>>();
            for (int pass = 0; pass < 2; ++pass) {
                bool old = SelfIntersectionCertificate.Enabled;
                SelfIntersectionCertificate.Enabled = pass == 1;
                var log = new List<string>();
                try {
                    var rnd = new Random(seed);
                    DMesh3 cur = ScenarioParts.Box(Vector3d.Zero, new Vector3d(40, 30, 10));
                    for (int step = 0; step < 8; ++step) {
                        DMesh3 tool;
                        bool union = rnd.Next(3) != 0;
                        if (rnd.Next(2) == 0) {
                            double x = 2 * rnd.Next(0, 18), y = 2 * rnd.Next(0, 13), z = 2 * rnd.Next(-1, 5);
                            tool = ScenarioParts.Box(new Vector3d(x, y, z), new Vector3d(x + 2 * rnd.Next(1, 6), y + 2 * rnd.Next(1, 6), z + 2 * rnd.Next(1, 5)));
                        } else {
                            var c = new Vector3d(5 + 30 * rnd.NextDouble(), 5 + 20 * rnd.NextDouble(), 5);
                            tool = ScenarioParts.Rotated(ScenarioParts.Cylinder(c.x, c.y, 0, 12, 1.5 + 2 * rnd.NextDouble(), 12), c, new Vector3d(rnd.NextDouble() - 0.5, rnd.NextDouble() - 0.5, 1), 360 * rnd.NextDouble());
                        }
                        var p = new SolidBooleanPipeline(cur, tool, union ? Ops.Union : Ops.Difference);
                        bool ok = p.Compute();
                        log.Add(ok ? $"{p.Status} {p.Report.Clean} {Hash(p.Result):x16}" : $"refused {p.Status}");
                        if (ok == false || p.Result.TriangleCount == 0)
                            break;
                        cur = p.Result;
                    }
                } finally { SelfIntersectionCertificate.Enabled = old; }
                results.Add(log);
            }
            Assert.Equal(results[0], results[1]);
            Assert.True(results[0].Count >= 3, "the chain ran: " + string.Join("; ", results[0]));
        }

        // the premise: the arrangement's own self-join finds no pair in any certified result of the chain (the pipeline's final check
        // is at least as strict as the arrangement's test), also with the certificates switched off for this check
        [Fact]
        public void EveryCertifiedResultOfTheChain_HasNoSelfPairsForTheArrangement()
        {
            var run = Chain(30, certificates: true);
            int certified = 0;
            foreach (DMesh3 r in run.results) {
                if (SelfIntersectionCertificate.IsValid(r) == false)
                    continue;
                certified++;
                var a = new ExactMeshArrangement(new List<DMesh3> { r }) { SelfIntersections = true };       // (no SkipSelfPairs: the full self-join)
                a.Compute();
                Assert.Equal(0, a.SelfIntersectingPairs);
            }
            Assert.Equal(run.results.Count, certified);
        }

        // a certified result edited between two steps: the next step takes the full path and gives what a run without certificates gives
        [Fact]
        public void Chain_AfterAnEditOfTheCertifiedResult_TakesTheFullPath()
        {
            foreach (string edit in new[] { "SetVertex", "RawVertexBuffer" }) {
                DMesh3 cur = null; ulong expected = 0, got = 0; int skipped = -1;
                for (int pass = 0; pass < 2; ++pass) {
                    bool old = SelfIntersectionCertificate.Enabled;
                    SelfIntersectionCertificate.Enabled = pass == 1;
                    try {
                        var p0 = new SolidBooleanPipeline(Cube(), Cube(5, 15), Ops.Union);
                        Assert.True(p0.Compute());
                        cur = p0.Result;
                        int v = cur.VertexIndices().First();
                        Vector3d moved = cur.GetVertex(v) + new Vector3d(0.001, 0, 0);
                        if (edit == "SetVertex") cur.SetVertex(v, moved);
                        else { cur.VerticesBuffer[3 * v] = moved.x; cur.VerticesBuffer[3 * v + 1] = moved.y; cur.VerticesBuffer[3 * v + 2] = moved.z; }
                        var p1 = new SolidBooleanPipeline(cur, ScenarioParts.Cylinder(5, 5, -1, 12, 2, 12), Ops.Difference);
                        ExactMeshBoolean last = null;
                        p1.ConfigureBoolean = o => last = o;
                        p1.Compute();
                        ulong h = p1.Result == null ? 0 : Hash(p1.Result);
                        if (pass == 0) expected = h; else { got = h; skipped = last == null ? -1 : (int)last.Counts["self_join_skipped"]; }
                    } finally { SelfIntersectionCertificate.Enabled = old; }
                }
                Assert.Equal(0, skipped);
                Assert.Equal(expected, got);
            }
        }

        // frames: with certificates the chain in every frame of Similarity.All() is the chain of the identity frame (bit for bit for the exact frames)
        [Fact]
        public void Chain_WithCertificates_IsInvariantOverAllFrames()
        {
            int steps = 12;
            var first = Chain(steps, certificates: true);
            foreach (Similarity s in Similarity.All()) {
                var run = Chain(steps, certificates: true, s);
                Assert.True(run.skipped.Skip(1).All(n => n > 0), s.Name);
                DMesh3 back = Invariance.MappedBack(run.results.Last(), s);
                if (s.IsExact)
                    Assert.Equal("", Invariance.Difference(first.results.Last(), back));
                else {
                    double v0 = Invariance.Volume(first.results.Last()), v1 = Invariance.Volume(back);
                    Assert.True(Math.Abs(v0 - v1) <= Math.Max(1e-9, 100 * s.Resolution(60.0)) * Math.Max(1.0, v0), $"{s.Name}: volume {v1} vs {v0}");
                }
            }
        }

        // determinism: serial equals parallel, repeated runs are equal, and one pipeline instance computed twice
        [Fact]
        public void Chain_WithCertificates_IsDeterministic_AndReusable()
        {
            int steps = 12;
            var a = Chain(steps, certificates: true);
            var b = Chain(steps, certificates: true);
            Assert.Equal(a.hashes, b.hashes);
            bool serial = gParallel.SerialOnThisThread;
            gParallel.SerialOnThisThread = true;
            try {
                var c = Chain(steps, certificates: true);
                Assert.Equal(a.hashes, c.hashes);
            } finally { gParallel.SerialOnThisThread = serial; }
            // reuse: the same instance, twice; the first result is not changed by the second run and each is certified
            var p = new SolidBooleanPipeline(a.results[2], ScenarioS2BooleanChainTests.Chain()[3].Tool, ScenarioS2BooleanChainTests.Chain()[3].Op);
            Assert.True(p.Compute());
            DMesh3 r1 = p.Result; ulong h1 = Hash(r1);
            Assert.True(SelfIntersectionCertificate.IsValid(r1));
            Assert.True(p.Compute());
            Assert.Equal(h1, Hash(p.Result));
            Assert.True(SelfIntersectionCertificate.IsValid(p.Result));
            Assert.Equal(h1, Hash(r1));
        }
    }
}
