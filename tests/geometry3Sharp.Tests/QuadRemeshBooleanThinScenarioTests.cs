using System;
using System.Collections.Concurrent;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Scenario S4 of #1786, the second half: a quad remesh of a Boolean result with small dihedral angles and thin strips (QuadBooleanScenarioShapes.ThinNames: two boxes turned by
    /// 3 degrees, a box cut by a box turned by 10 degrees, a plate with a slot that leaves a strip of 0.01), through the cross field step as well:
    ///   Boolean -> CrossField -> QuadRemesher (the field supplied), and Boolean -> Remesher (safe preset) -> CrossField -> QuadRemesher.
    /// The contract after every step: the Boolean result is clean (NotCleanReason "") and finite; the field is Success with finite directions and the same bits when repeated; the
    /// quad step gives a closed manifold result of the Euler characteristic of the solid or a non-Success status (#1797: a closed input never gives a silent hole); the same bits (scaled)
    /// under 2^k, serial and parallel, repeated. The coarse Boolean result is also quad remeshed with the field supplied: there the remesher cannot refine a copy (the field belongs to
    /// the mesh), and reports NoFaces where the run with its own field refines the copy and succeeds; documented below.
    /// </summary>
    public class QuadRemeshBooleanThinScenarioTests : IClassFixture<QuadRemeshBooleanThinScenarioTests.ThinFixture>
    {
        // Shared read-only identity baselines computed once per class (#1928) so 2^k rows and follow-up checks do not recompute them.
        public sealed class ThinFixture
        {
            readonly ConcurrentDictionary<string, Lazy<string>> cleanReasons = new ConcurrentDictionary<string, Lazy<string>>();
            readonly ConcurrentDictionary<(string, bool), Lazy<CrossField>> fieldIdentity = new ConcurrentDictionary<(string, bool), Lazy<CrossField>>();
            readonly ConcurrentDictionary<string, Lazy<DMesh3>> remeshedMesh = new ConcurrentDictionary<string, Lazy<DMesh3>>();
            readonly ConcurrentDictionary<string, Lazy<(CrossField field, QuadRemesher supplied)>> remeshedSupplied =
                new ConcurrentDictionary<string, Lazy<(CrossField, QuadRemesher)>>();
            readonly ConcurrentDictionary<string, Lazy<QuadRemesher>> remeshedOwn = new ConcurrentDictionary<string, Lazy<QuadRemesher>>();
            readonly ConcurrentDictionary<(string, bool), Lazy<(CrossField field, QuadRemesher own, QuadRemesher supplied)>> rawIdentity =
                new ConcurrentDictionary<(string, bool), Lazy<(CrossField, QuadRemesher, QuadRemesher)>>();

            public string InputNotCleanReason(string name) =>
                cleanReasons.GetOrAdd(name, n => new Lazy<string>(() => MeshRobustRepair.NotCleanReason(QuadBooleanScenarioShapes.Shape(n)))).Value;

            public CrossField FieldIdentity(string name, bool creases) =>
                fieldIdentity.GetOrAdd((name, creases), k => new Lazy<CrossField>(() => Field(QuadBooleanScenarioShapes.Shape(k.Item1), k.Item2))).Value;

            public DMesh3 RemeshedMesh(string name) =>
                remeshedMesh.GetOrAdd(name, n => new Lazy<DMesh3>(() => {
                    double t = QuadBooleanScenarioShapes.TargetOf(n);
                    double remeshTarget = (n == "twin-box" ? 2.0 / 3 : 0.5) * t;
                    return QuadRemeshBooleanScenarioTests.SafeRemesh(QuadBooleanScenarioShapes.Shape(n), remeshTarget, separateSweeps: false);     // (the old order: with separate sweeps no refinement is needed, and these tests are about it)
                })).Value;

            public (DMesh3 remeshed, CrossField field, QuadRemesher supplied) RemeshedSupplied(string name)
            {
                DMesh3 remeshed = RemeshedMesh(name);
                var (cf, supplied) = remeshedSupplied.GetOrAdd(name, n => new Lazy<(CrossField, QuadRemesher)>(() => {
                    DMesh3 m = RemeshedMesh(n);
                    CrossField f = Field(m, true);
                    var s = new QuadRemesher(m) { TargetEdgeLength = QuadBooleanScenarioShapes.TargetOf(n), PreserveCreases = true, Field = f };
                    s.Compute();
                    return (f, s);
                })).Value;
                return (remeshed, cf, supplied);
            }

            public QuadRemesher RemeshedOwn(string name) =>
                remeshedOwn.GetOrAdd(name, n => new Lazy<QuadRemesher>(() => {
                    var o = new QuadRemesher(RemeshedMesh(n)) { TargetEdgeLength = QuadBooleanScenarioShapes.TargetOf(n), PreserveCreases = true };
                    o.Compute();
                    return o;
                })).Value;

            public (CrossField field, QuadRemesher own, QuadRemesher supplied) RawIdentity(string name, bool creases) =>
                rawIdentity.GetOrAdd((name, creases), k => new Lazy<(CrossField, QuadRemesher, QuadRemesher)>(() => {
                    DMesh3 shape = QuadBooleanScenarioShapes.Shape(k.Item1);
                    double t = QuadBooleanScenarioShapes.TargetOf(k.Item1);
                    CrossField cf = FieldIdentity(k.Item1, k.Item2);
                    var own = new QuadRemesher(shape) { TargetEdgeLength = t, PreserveCreases = k.Item2 };
                    own.Compute();
                    var supplied = new QuadRemesher(shape) { TargetEdgeLength = t, PreserveCreases = k.Item2, Field = cf };
                    supplied.Compute();
                    return (cf, own, supplied);
                })).Value;
        }

        readonly ThinFixture fixture;
        public QuadRemeshBooleanThinScenarioTests(ThinFixture fixture) { this.fixture = fixture; }

        public static IEnumerable<object[]> Cases()
        {
            foreach (string name in QuadBooleanScenarioShapes.ThinNames)
                foreach (Similarity s in Similarity.All())
                    yield return new object[] { name, s.Name };
        }

        // Split by creases so no single row runs 4 quad remeshes (#1928: twin-box/utm exceeded 10 s), preserving full Similarity.All() across every shape and mode.
        public static IEnumerable<object[]> RawCases()
        {
            foreach (string name in QuadBooleanScenarioShapes.ThinNames)
                foreach (Similarity s in Similarity.All()) {
                    yield return new object[] { name, s.Name, false };
                    yield return new object[] { name, s.Name, true };
                }
        }

        static CrossField Field(DMesh3 m, bool creases)
        {
            var cf = new CrossField(m) { AlignCreases = creases, CreaseAngleDegrees = 30 };
            cf.Compute();
            return cf;
        }

        // closed manifold result of the Euler characteristic, or a status that is not Success (never an open result under Success)
        static bool AssertClosedOrRefused(QuadRemesher qr, int euler, string what)
        {
            if (qr.Status != QuadRemeshStatus.Success) {
                Assert.True(qr.Status == QuadRemeshStatus.NoFaces, what + ": " + qr.Status + " " + qr.Error);
                Assert.False(string.IsNullOrEmpty(qr.Error), what);
                return false;
            }
            QuadBooleanScenarioShapes.AssertClosed(qr, euler, what);
            return true;
        }

        [Theory, MemberData(nameof(Cases))]
        public void BooleanResult_IsCleanAndFinite_AndTheFieldIsSuccessWithTheSameBits(string name, string frame)
        {
            Similarity sim = Similarity.ByName(frame);
            DMesh3 input = QuadBooleanScenarioShapes.Shape(name);
            Assert.Equal("", fixture.InputNotCleanReason(name));
            Assert.True(Invariance.AllFinite(input));
            Assert.True(input.IsClosed());
            Assert.Equal(QuadBooleanScenarioShapes.EulerOf(name), input.VertexCount - input.EdgeCount + input.TriangleCount);
            DMesh3 m = Invariance.Transformed(input, sim);
            foreach (bool creases in new[] { false, true }) {
                CrossField cf = sim == Similarity.Identity ? fixture.FieldIdentity(name, creases) : Field(m, creases);
                Assert.Equal(CrossFieldStatus.Success, cf.Status);
                Assert.True(cf.Converged, name + "/" + frame);
                int withField = 0;
                foreach (int v in m.VertexIndices()) {
                    if (!cf.HasField(v)) continue;
                    ++withField;
                    for (int k = 0; k < 4; ++k) Assert.True(cf.VertexDirection(v, k).IsFinite, name + "/" + frame);
                }
                Assert.Equal(m.VertexCount, withField);
                // repeated: the same bits; 2^k scalings: the same angles
                CrossField again = Field(m, creases);
                for (int v = 0; v < m.MaxVertexID; ++v)
                    if (m.IsVertex(v)) { Assert.Equal(cf.HasField(v), again.HasField(v)); if (cf.HasField(v)) Assert.Equal(BitConverter.DoubleToInt64Bits(cf.VertexAngle(v)), BitConverter.DoubleToInt64Bits(again.VertexAngle(v))); }
                if (sim.IsExact && sim != Similarity.Identity) {
                    CrossField identity = fixture.FieldIdentity(name, creases);
                    for (int v = 0; v < input.MaxVertexID; ++v)
                        if (input.IsVertex(v) && identity.HasField(v)) Assert.Equal(BitConverter.DoubleToInt64Bits(identity.VertexAngle(v)), BitConverter.DoubleToInt64Bits(cf.VertexAngle(v)));
                }
            }
        }

        [Theory, MemberData(nameof(Cases))]
        public void RemeshedBooleanResult_FieldThenQuads_IsClosedOrRefused_AndTheSameBitsUnderPow2(string name, string frame)
        {
            Similarity sim = Similarity.ByName(frame);
            double t = QuadBooleanScenarioShapes.TargetOf(name);
            // The twin boxes can use a coarser triangulation before quad remeshing with the same quad target.
            double remeshTarget = (name == "twin-box" ? 2.0 / 3 : 0.5) * t;
            int euler = QuadBooleanScenarioShapes.EulerOf(name);
            DMesh3 remeshed;
            CrossField cf;
            QuadRemesher supplied;
            QuadRemesher own = null;
            if (sim == Similarity.Identity) {
                (remeshed, cf, supplied) = fixture.RemeshedSupplied(name);
                own = fixture.RemeshedOwn(name);
            } else {
                DMesh3 m = Invariance.Transformed(QuadBooleanScenarioShapes.Shape(name), sim);
                remeshed = QuadRemeshBooleanScenarioTests.SafeRemesh(m, sim.Scale * remeshTarget, separateSweeps: false);
                cf = Field(remeshed, true);
                supplied = new QuadRemesher(remeshed) { TargetEdgeLength = sim.Scale * t, PreserveCreases = true, Field = cf };
                supplied.Compute();
                // wedge and twin-box need a refined copy (RefinementSplits > 0, checked below) so own vs supplied is skipped for them (#2339); strip has RefinementSplits == 0 and compares own vs supplied on every frame.
                if (name == "strip") {
                    own = new QuadRemesher(remeshed) { TargetEdgeLength = sim.Scale * t, PreserveCreases = true };
                    own.Compute();
                } else {
                    Assert.True(fixture.RemeshedOwn(name).RefinementSplits > 0);
                }
            }
            Assert.Equal("", MeshRobustRepair.NotCleanReason(remeshed));
            Assert.True(Invariance.AllFinite(remeshed));
            Assert.Equal(CrossFieldStatus.Success, cf.Status);
            string what = name + "/" + frame;
            bool ok = AssertClosedOrRefused(supplied, euler, what);
            // the supplied field equals the remesher's own bit for bit where the own run did not need the second run on a refined copy (RefinementSplits 0: the field belongs to the mesh,
            // so a supplied field cannot take that second run; then the supplied run may report NoFaces where the own one succeeds, see the doc of QuadRemesher: a hole is never silent)
            // (in the identity frame the remeshed meshes need no second run: the comparison is made there, not skipped)
            // (wedge and twin-box need the second run since V2 of lever S2 and #2230 Step B gave their Boolean results other tie-breaks / another
            // triangle order: the refinement and its count depend on the order of an equal input, #2339; the results stay closed or refused. For them
            // the bit-for-bit comparison of the supplied and the own field below is not made)
            if (frame == Similarity.Identity.Name) Assert.Equal(name == "wedge" ? 3659 : (name == "twin-box" ? 6178 : 0), own.RefinementSplits);
            if (own != null && own.RefinementSplits == 0) {
                Assert.Equal(own.Status, supplied.Status);
                if (ok) Assert.Equal(QuadBooleanScenarioShapes.Hash(own.Result), QuadBooleanScenarioShapes.Hash(supplied.Result));
            }
            if (sim.IsExact && sim != Similarity.Identity) {
                // the status is invariant under the 2^k scalings as well (the quads of the identity frame are the quads of this one, or both refuse)
                QuadRemesher identity = fixture.RemeshedSupplied(name).supplied;
                Assert.Equal(identity.Status, supplied.Status);
                if (ok)
                    Assert.Equal(QuadBooleanScenarioShapes.Hash(identity.Result), QuadBooleanScenarioShapes.Hash(supplied.Result, sim.Scale));
            }
        }

        [Fact]
        public void CoarseTwinBoxes_GivenFieldExplainsNoFaces()
        {
            const string name = "twin-box";
            DMesh3 mesh = QuadBooleanScenarioShapes.Shape(name);
            Assert.True(mesh.IsClosed());

            var (field, own, supplied) = fixture.RawIdentity(name, false);
            Assert.Equal(CrossFieldStatus.Success, field.Status);
            Assert.Equal(QuadRemeshStatus.NoFaces, supplied.Status);
            Assert.Equal(0, supplied.RefinementSplits);

            Assert.Equal(QuadRemeshStatus.Success, own.Status);
            Assert.True(own.RefinementSplits > 0);
            QuadBooleanScenarioShapes.AssertClosed(own, QuadBooleanScenarioShapes.EulerOf(name), name);

            Assert.Contains("a supplied Field or Frames prevents refinement", supplied.Error);
            Assert.Contains("Use a finer mesh, or set Field and Frames to null", supplied.Error);
        }

        [Fact]
        public void CoarseTwinBoxes_ClosedOutputGuardOff_OmitsRefinementHint()
        {
            const string name = "twin-box";
            DMesh3 mesh = QuadBooleanScenarioShapes.Shape(name);
            Assert.True(mesh.IsClosed());
            CrossField field = fixture.FieldIdentity(name, false);
            Assert.Equal(CrossFieldStatus.Success, field.Status);

            var supplied = new QuadRemesher(mesh) {
                TargetEdgeLength = QuadBooleanScenarioShapes.TargetOf(name),
                Field = field,
                ClosedOutputGuard = false
            };
            Assert.Equal(QuadRemeshStatus.NoFaces, supplied.Compute());
            Assert.Equal(0, supplied.RefinementSplits);
            Assert.Equal("no face was extracted", supplied.Error);
        }

        [Theory, MemberData(nameof(RawCases))]
        public void RawBooleanResult_QuadsAreClosedOrRefused_AndTheFieldSuppliedGivesNoSilentHole(string name, string frame, bool creases)
        {
            Similarity sim = Similarity.ByName(frame);
            double t = QuadBooleanScenarioShapes.TargetOf(name);
            int euler = QuadBooleanScenarioShapes.EulerOf(name);
            string what = name + "/" + frame;
            QuadRemesher own, supplied;
            if (sim == Similarity.Identity) {
                (_, own, supplied) = fixture.RawIdentity(name, creases);
            } else {
                DMesh3 m = Invariance.Transformed(QuadBooleanScenarioShapes.Shape(name), sim);
                own = new QuadRemesher(m) { TargetEdgeLength = sim.Scale * t, PreserveCreases = creases };
                own.Compute();
                // the field supplied on the coarse Boolean result: no second run on a refined copy (the field belongs to the mesh), so a result with a hole is reported as NoFaces
                supplied = new QuadRemesher(m) { TargetEdgeLength = sim.Scale * t, PreserveCreases = creases, Field = Field(m, creases) };
                supplied.Compute();
            }
            AssertClosedOrRefused(own, euler, what + (creases ? "/creases" : ""));
            AssertClosedOrRefused(supplied, euler, what + (creases ? "/creases/field" : "/field"));
            if (sim.IsExact) {
                // pinned (the claims of the guide and of #2094, measured): twin-box and wedge, the field given on the coarse Boolean result: NoFaces at once (no second run on a refined
                // copy); the remesher's own field: both twin-box and wedge succeed cleanly (under #2230 Step B's min-degree tie-break, wedge with PreserveCreases also succeeds closed)
                if (name == "twin-box" || name == "wedge") {
                    Assert.Equal(QuadRemeshStatus.NoFaces, supplied.Status);
                    Assert.Equal(QuadRemeshStatus.Success, own.Status);
                }
                if (sim != Similarity.Identity) {
                    // the 2^k frames: the status of both runs and the bits of the own run are those of the identity frame
                    var (_, identity, idSupplied) = fixture.RawIdentity(name, creases);
                    Assert.Equal(identity.Status, own.Status);
                    Assert.Equal(idSupplied.Status, supplied.Status);
                    if (identity.Status == QuadRemeshStatus.Success)
                        Assert.Equal(QuadBooleanScenarioShapes.Hash(identity.Result), QuadBooleanScenarioShapes.Hash(own.Result, sim.Scale));
                    if (idSupplied.Status == QuadRemeshStatus.Success)
                        Assert.Equal(QuadBooleanScenarioShapes.Hash(idSupplied.Result), QuadBooleanScenarioShapes.Hash(supplied.Result, sim.Scale));
                }
            }
        }

        // determinism of the chain: repeated runs, serial equals parallel in the field-supplied quad step, reuse of the remesher
        [Theory]
        [InlineData("twin-box")]
        [InlineData("wedge")]
        public void Chain_IsDeterministic(string name)
        {
            double t = QuadBooleanScenarioShapes.TargetOf(name);
            DMesh3 r1 = name == "wedge"
                ? new DMesh3(fixture.RemeshedMesh(name))
                : QuadRemeshBooleanScenarioTests.SafeRemesh(QuadBooleanScenarioShapes.Shape(name), 0.5 * t, separateSweeps: false);
            DMesh3 r2 = QuadRemeshBooleanScenarioTests.SafeRemesh(QuadBooleanScenarioShapes.Shape(name), 0.5 * t, separateSweeps: false);
            Assert.Equal(PortableMath.Hash(r1), PortableMath.Hash(r2));
            var par = new QuadRemesher(r1) { TargetEdgeLength = t, PreserveCreases = true, Field = Field(r1, true) };
            var ser = new QuadRemesher(r2) { TargetEdgeLength = t, PreserveCreases = true, Field = Field(r2, true), Parallel = false };
            par.Compute(); ser.Compute();
            Assert.Equal(par.Status, ser.Status);
            Assert.True(par.Status == QuadRemeshStatus.Success || par.Status == QuadRemeshStatus.NoFaces, par.Status + " " + par.Error);
            if (par.Result == null) { Assert.Null(ser.Result); return; }
            ulong h = QuadBooleanScenarioShapes.Hash(par.Result);
            Assert.Equal(h, QuadBooleanScenarioShapes.Hash(ser.Result));
            Assert.Equal(par.Status, par.Compute());
            Assert.Equal(h, QuadBooleanScenarioShapes.Hash(par.Result));
        }
    }
}
