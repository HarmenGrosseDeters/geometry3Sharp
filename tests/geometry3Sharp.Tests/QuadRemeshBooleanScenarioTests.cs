using System;
using System.Collections.Concurrent;
using System.Collections.Generic;
using System.Diagnostics;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Scenario S4 of #1786: a quad remesh of a Boolean result. The inputs are ExactMeshBoolean results of simple solids (QuadBooleanScenarioShapes:
    /// a box with a through hole, two offset spheres, a plate with two holes, a T-junction of two cylinders). Two chains, with full Similarity.All()
    /// invariance across every chain/mode (all 8 frames on all 4 shapes for raw+creases, on box-cyl for raw without creases, and on box-cyl and tee
    /// for safe-remesh) and exact 2^k bit-identity plus the combined rotated+scaled+utm frame on every shape:
    ///   - the raw Boolean result straight into QuadRemesher (default and PreserveCreases): long cap fans and slivers, refined by the remesher (#1797);
    ///   - Remesher with ApplySafePreset to half the target first (the defaults of Remesher do not guard against slivers and self-intersections, so
    ///     the safe preset is what keeps the solid clean: NotCleanReason "" after the step), then QuadRemesher.
    /// The contract after each step: the expected status, a closed manifold result with the Euler characteristic of the solid, finite coordinates,
    /// the same bits (scaled) under 2^k. (The step times, under 1 s alone, are judged by the time rule of CI on an isolated re-run, not asserted
    /// here: in the full parallel run a case took up to 17 s.)
    /// </summary>
    public class QuadRemeshBooleanScenarioTests : IClassFixture<QuadRemeshBooleanScenarioTests.ScenarioFixture>
    {
        // Shared read-only identity baselines computed once per class (#1928) so exact 2^k rows and determinism checks do not recompute them.
        public sealed class ScenarioFixture
        {
            readonly ConcurrentDictionary<string, Lazy<string>> cleanReasons = new ConcurrentDictionary<string, Lazy<string>>();
            readonly ConcurrentDictionary<(string, bool), Lazy<(QuadRemesher qr, ulong hash)>> rawIdentity = new ConcurrentDictionary<(string, bool), Lazy<(QuadRemesher, ulong)>>();
            readonly ConcurrentDictionary<string, Lazy<DMesh3>> safeRemeshed = new ConcurrentDictionary<string, Lazy<DMesh3>>();
            readonly ConcurrentDictionary<string, Lazy<QuadRemesher>> safeQuad = new ConcurrentDictionary<string, Lazy<QuadRemesher>>();

            public string InputNotCleanReason(string name) =>
                cleanReasons.GetOrAdd(name, n => new Lazy<string>(() => MeshRobustRepair.NotCleanReason(QuadBooleanScenarioShapes.Shape(n)))).Value;

            public (QuadRemesher qr, ulong hash) RawIdentity(string name, bool creases) =>
                rawIdentity.GetOrAdd((name, creases), k => new Lazy<(QuadRemesher, ulong)>(() => {
                    QuadRemesher qr = Quad(QuadBooleanScenarioShapes.Shape(k.Item1), QuadBooleanScenarioShapes.TargetOf(k.Item1), k.Item2);
                    ulong h = qr.Status == QuadRemeshStatus.Success ? QuadBooleanScenarioShapes.Hash(qr.Result) : 0UL;
                    return (qr, h);
                })).Value;

            public DMesh3 SafeRemeshed(string name) =>
                safeRemeshed.GetOrAdd(name, n => new Lazy<DMesh3>(() =>
                    SafeRemesh(QuadBooleanScenarioShapes.Shape(n), 0.5 * QuadBooleanScenarioShapes.TargetOf(n)))).Value;

            public (DMesh3 remeshed, QuadRemesher qr) SafeIdentity(string name)
            {
                DMesh3 remeshed = SafeRemeshed(name);
                QuadRemesher qr = safeQuad.GetOrAdd(name, n => new Lazy<QuadRemesher>(() =>
                    Quad(SafeRemeshed(n), QuadBooleanScenarioShapes.TargetOf(n), true))).Value;
                return (remeshed, qr);
            }
        }

        readonly ScenarioFixture fixture;
        public QuadRemeshBooleanScenarioTests(ScenarioFixture fixture) { this.fixture = fixture; }

        static bool IsCoreFrame(Similarity s) => s.IsExact || s.Name == "rotated, scale 1e-3, utm";

        // Full Similarity.All() on box-cyl and tee; exact 2^k frames plus the combined rotated+scaled+utm frame on spheres and plate (#1928).
        public static IEnumerable<object[]> SafeCases()
        {
            foreach (string name in QuadBooleanScenarioShapes.Names)
                foreach (Similarity s in Similarity.All())
                    if (name == "box-cyl" || name == "tee" || IsCoreFrame(s))
                        yield return new object[] { name, s.Name };
        }

        // the remesh step: Remesher with the safe preset (MinTriangleQuality, PreventSelfIntersections), creases kept, projected onto the input
        internal static DMesh3 SafeRemesh(DMesh3 input, double h)
        {
            var m = new DMesh3(input);
            var r = new Remesher(m);
            r.ApplySafePreset();
            r.SetProjectionTarget(MeshProjectionTarget.Auto(input));
            r.SetTargetEdgeLength(h);
            MeshConstraintUtil.PreserveBoundaryAndFeatures(r, 30);
            for (int k = 0; k < 8; ++k) r.BasicRemeshPass();
            return new DMesh3(m, true);
        }

        static QuadRemesher Quad(DMesh3 m, double t, bool creases)
        {
            var qr = new QuadRemesher(m) { TargetEdgeLength = t, PreserveCreases = creases };
            qr.Compute();
            return qr;
        }

        // Full Similarity.All() on all 4 shapes for creases=true and on box-cyl for creases=false; exact 2^k + combined frame on the other shapes for creases=false (#1928).
        public static IEnumerable<object[]> RawCases()
        {
            foreach (string name in QuadBooleanScenarioShapes.Names)
                foreach (Similarity s in Similarity.All()) {
                    if (name == "box-cyl" || IsCoreFrame(s))
                        yield return new object[] { name, s.Name, false };
                    yield return new object[] { name, s.Name, true };
                }
        }

        [Theory, MemberData(nameof(RawCases))]
        public void RawBooleanResult_QuadRemeshesToAClosedMesh(string name, string frame, bool creases)
        {
            Similarity sim = Similarity.ByName(frame);
            Assert.Equal("", fixture.InputNotCleanReason(name));
            double t = QuadBooleanScenarioShapes.TargetOf(name);
            int euler = QuadBooleanScenarioShapes.EulerOf(name);
            QuadRemesher qr;
            if (sim == Similarity.Identity) {
                DMesh3 input = QuadBooleanScenarioShapes.Shape(name);
                Assert.True(Invariance.AllFinite(input));
                qr = fixture.RawIdentity(name, creases).qr;
            } else {
                DMesh3 m = Invariance.Transformed(QuadBooleanScenarioShapes.Shape(name), sim);
                Assert.True(Invariance.AllFinite(m));
                qr = Quad(m, sim.Scale * t, creases);
            }
            string what = name + "/" + frame + (creases ? "/creases" : "");
            PolyMeshMetrics pm = QuadBooleanScenarioShapes.AssertClosed(qr, euler, what);
            Assert.True(pm.QuadFraction >= 0.75, what + ": quads " + pm.QuadFraction);
            if (sim.IsExact && sim != Similarity.Identity)
                Assert.Equal(fixture.RawIdentity(name, creases).hash, QuadBooleanScenarioShapes.Hash(qr.Result, sim.Scale));
        }

        [Theory, MemberData(nameof(SafeCases))]
        public void SafeRemeshedBooleanResult_StaysCleanAndQuadRemeshesToAClosedMesh(string name, string frame)
        {
            Similarity sim = Similarity.ByName(frame);
            double t = QuadBooleanScenarioShapes.TargetOf(name);
            int euler = QuadBooleanScenarioShapes.EulerOf(name);
            DMesh3 remeshed;
            QuadRemesher qr;
            if (sim == Similarity.Identity) {
                (remeshed, qr) = fixture.SafeIdentity(name);
            } else {
                DMesh3 m = Invariance.Transformed(QuadBooleanScenarioShapes.Shape(name), sim);
                remeshed = SafeRemesh(m, 0.5 * sim.Scale * t);
                qr = Quad(remeshed, sim.Scale * t, true);
            }
            Assert.Equal("", MeshRobustRepair.NotCleanReason(remeshed));
            Assert.True(Invariance.AllFinite(remeshed));
            PolyMeshMetrics pm = QuadBooleanScenarioShapes.AssertClosed(qr, euler, name + "/" + frame);
            Assert.True(pm.QuadFraction >= 0.75, name + "/" + frame + ": quads " + pm.QuadFraction);
        }

        // determinism of the chain: repeated runs, serial equals parallel in the quad step, and reuse of the remesher instance
        [Theory]
        [InlineData("tee")]
        public void Chain_IsDeterministic(string name) => ChainIsDeterministic(name);

        // Slow: on the plate the serial quad remesh alone takes about 5 s, and the test needs it (5.6 s alone; split into rows the serial row
        // was 4.9 s, #1928)
        [Trait("Category", "Slow")]
        [Fact]
        public void Chain_IsDeterministic_Plate() => ChainIsDeterministic("plate");

        void ChainIsDeterministic(string name)
        {
            double t = QuadBooleanScenarioShapes.TargetOf(name);
            DMesh3 r1 = new DMesh3(fixture.SafeRemeshed(name)), r2 = SafeRemesh(QuadBooleanScenarioShapes.Shape(name), 0.5 * t);
            Assert.Equal(PortableMath.Hash(r1), PortableMath.Hash(r2));
            var par = new QuadRemesher(r1) { TargetEdgeLength = t, PreserveCreases = true };
            var ser = new QuadRemesher(r2) { TargetEdgeLength = t, PreserveCreases = true, Parallel = false };
            par.Compute(); ser.Compute();
            ulong h = QuadBooleanScenarioShapes.Hash(par.Result);
            Assert.Equal(h, QuadBooleanScenarioShapes.Hash(ser.Result));
            par.Compute();
            Assert.Equal(h, QuadBooleanScenarioShapes.Hash(par.Result));
        }
    }
}
