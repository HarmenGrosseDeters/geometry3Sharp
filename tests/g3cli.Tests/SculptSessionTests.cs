// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Globalization;
using System.IO;
using System.Text.Json.Nodes;
using g3;
using g3cli.Sculptor;
using Xunit;
using static g3cli.Tests.TestMeshes;

namespace g3cli.Tests
{
    public class SculptSessionTests : IClassFixture<TestMeshes>
    {
        readonly TestMeshes m;
        public SculptSessionTests(TestMeshes meshes) { m = meshes; }

        static string F(double d) => d.ToString("R", CultureInfo.InvariantCulture);

        static double RegularNGonArea(double radius, int n)
        {
            return 0.5 * n * radius * radius * Math.Sin(2.0 * Math.PI / n);
        }

        static void AssertOk(int exit, JsonObject r)
        {
            Assert.True(exit == 0, $"expected exit 0, got {exit}: {r?.ToJsonString()}");
            Assert.Equal("ok", S(r["code"]));
        }

        [Fact]
        public void Canary_Cube20WithThroughHole5_MatchesAnalyticVolumeAndGenus()
        {
            string session = m.Path_("sculpt_canary.json");
            int segs = 32;
            double side = 20.0, holeR = 2.5;

            var (exit, r) = Run("sculpt", "new", session,
                "--stock", $"{{\"primitive\":\"box\",\"params\":{{\"size\":[{F(side)},{F(side)},{F(side)}],\"center\":[0,0,{F(side * 0.5)}]}}}}",
                "--name", "canary_cube_hole");
            AssertOk(exit, r);
            Assert.True(B(r["clean"]));
            Assert.Equal("exact", S(r["exactness"]));
            Assert.Equal(8000.0, D(r["volume"]), 9);
            Assert.Equal(12, I(r["triangles"]));

            (exit, r) = Run("sculpt", "apply", session,
                "--op", $"{{\"type\":\"subtract\",\"label\":\"bore\",\"params\":{{\"primitive\":\"cylinder\",\"params\":{{\"radius\":{F(holeR)},\"height\":30,\"segments\":{segs},\"centered\":true}},\"transform\":{{\"translate\":[0,0,{F(side * 0.5)}]}}}}}}");
            AssertOk(exit, r);
            Assert.True(B(r["clean"]));
            Assert.Equal("exact", S(r["exactness"]));
            Assert.Equal("exact_arrangement", S(r["exactness_method"]));
            Assert.True(B(r["all_exact"]));
            Assert.Equal(0, I(r["band_certified_ops"]));
            Assert.Equal(1, I(r["metrics"]["genus"]));
            Assert.Equal(0, I(r["metrics"]["self_intersections"]));

            double tessExpected = side * side * side - RegularNGonArea(holeR, segs) * side;
            double smoothExpected = side * side * side - Math.PI * holeR * holeR * side;
            double measured = D(r["volume"]);
            Assert.True(Math.Abs(measured - tessExpected) / tessExpected < 1e-9,
                $"expected tessellated volume {tessExpected}, got {measured}");
            Assert.True(Math.Abs(measured - smoothExpected) / smoothExpected < 0.01,
                $"expected smooth volume {smoothExpected}, got {measured}");
            Assert.True(Math.Abs(D(r["volume_delta"]) - (-RegularNGonArea(holeR, segs) * side)) < 1e-6);
        }

        [Theory]
        [InlineData("{\"primitive\":\"box\",\"params\":{\"size\":[10,8,6]}}")]
        [InlineData("{\"primitive\":\"cylinder\",\"params\":{\"radius\":5,\"height\":12,\"segments\":24}}")]
        [InlineData("{\"primitive\":\"cylinder\",\"params\":{\"bottom_radius\":6,\"top_radius\":3,\"height\":10,\"segments\":24}}")]
        [InlineData("{\"primitive\":\"cone\",\"params\":{\"radius\":5,\"height\":10,\"segments\":24}}")]
        [InlineData("{\"primitive\":\"sphere\",\"params\":{\"radius\":5,\"segments\":24}}")]
        [InlineData("{\"primitive\":\"torus\",\"params\":{\"major_radius\":10,\"minor_radius\":3,\"major_segments\":24,\"minor_segments\":12}}")]
        [InlineData("{\"primitive\":\"extrude_polygon\",\"params\":{\"points\":[[0,0],[10,0],[10,4],[4,4],[4,10],[0,10]],\"height\":5}}")]
        public void AllPrimitives_BuildCleanClosedPositiveVolumeSolids(string stockJson)
        {
            string session = m.Path_($"sculpt_prim_{Guid.NewGuid():N}.json");
            var (exit, r) = Run("sculpt", "new", session, "--stock", stockJson);
            AssertOk(exit, r);
            Assert.True(B(r["clean"]));
            Assert.True(B(r["metrics"]["closed"]));
            Assert.True(D(r["volume"]) > 0);
            Assert.Equal(0, I(r["metrics"]["self_intersections"]));
            Assert.Equal(0, I(r["metrics"]["inverted_components"]));
        }

        [Fact]
        public void Torus_AndConcaveExtrude_HaveExpectedGenusAndVolume()
        {
            string torusPath = m.Path_("sculpt_torus.json");
            var (exit, r) = Run("sculpt", "new", torusPath,
                "--stock", "{\"primitive\":\"torus\",\"params\":{\"major_radius\":10,\"minor_radius\":3,\"major_segments\":32,\"minor_segments\":16}}");
            AssertOk(exit, r);
            Assert.Equal(1, I(r["metrics"]["genus"]));
            double approxTorusVol = 2.0 * Math.PI * Math.PI * 10.0 * 9.0;
            Assert.True(Math.Abs(D(r["volume"]) - approxTorusVol) / approxTorusVol < 0.05);

            string lPath = m.Path_("sculpt_l.json");
            (exit, r) = Run("sculpt", "new", lPath,
                "--stock", "{\"primitive\":\"extrude_polygon\",\"params\":{\"points\":[[0,0],[10,0],[10,4],[4,4],[4,10],[0,10]],\"height\":5}}");
            AssertOk(exit, r);
            Assert.Equal(0, I(r["metrics"]["genus"]));
            // Area of L = 10*4 + 4*6 = 64; height = 5 => volume = 320.
            Assert.Equal(320.0, D(r["volume"]), 9);
        }

        [Fact]
        public void AddSubtractIntersect_MirrorFlipAndUnion_AndUndoRoundTrip()
        {
            string session = m.Path_("sculpt_chain.json");
            var (exit, r0) = Run("sculpt", "new", session,
                "--stock", "{\"primitive\":\"box\",\"params\":{\"size\":[10,10,10],\"center\":[5,5,5]}}");
            AssertOk(exit, r0);
            string hash0 = SculptSession.Sha256File(session);
            Assert.Equal(1000.0, D(r0["volume"]), 9);

            // add overlapping box
            var (e1, r1) = Run("sculpt", "apply", session,
                "--op", "{\"type\":\"add\",\"label\":\"wing\",\"params\":{\"primitive\":\"box\",\"params\":{\"size\":[10,6,6],\"center\":[12,5,5]}}}");
            AssertOk(e1, r1);
            Assert.Equal("exact", S(r1["exactness"]));
            // Overlap in X is [7,10] (width 3), Y 6, Z 6 => added volume = 10*6*6 - 3*6*6 = 252 => total 1252.
            Assert.Equal(1252.0, D(r1["volume"]), 7);
            double volAfterAdd = D(r1["volume"]);
            string hash1 = SculptSession.Sha256File(session);

            // intersect with bounding box clipping X <= 14
            var (e2, r2) = Run("sculpt", "apply", session,
                "--op", "{\"type\":\"intersect\",\"label\":\"trim\",\"params\":{\"primitive\":\"box\",\"params\":{\"size\":[14,20,20],\"center\":[7,5,5]}}}");
            AssertOk(e2, r2);
            // Removes X in [14,17] of the 6x6 wing => 3*6*6 = 108 removed => 1144.
            Assert.Equal(1144.0, D(r2["volume"]), 7);

            // mirror union across x = 0 (stock's -X face is flush with x = 0, so both halves merge into 1 clean solid)
            var (e3, r3) = Run("sculpt", "apply", session,
                "--op", "{\"type\":\"mirror\",\"label\":\"sym\",\"params\":{\"axis\":\"x\",\"offset\":0,\"mode\":\"union\"}}");
            AssertOk(e3, r3);
            Assert.Equal("exact", S(r3["exactness"]));
            Assert.Equal("exact_arrangement", S(r3["exactness_method"]));
            Assert.Equal(2288.0, D(r3["volume"]), 6);
            Assert.Equal(1, I(r3["metrics"]["components"]));

            // mirror flip (exact reflection, no boolean)
            var (e4, r4) = Run("sculpt", "apply", session,
                "--op", "{\"type\":\"mirror\",\"label\":\"flip\",\"params\":{\"axis\":\"y\",\"offset\":0,\"mode\":\"flip\"}}");
            AssertOk(e4, r4);
            Assert.Equal("exact", S(r4["exactness"]));
            Assert.Equal("exact_reflection", S(r4["exactness_method"]));
            Assert.Equal(2288.0, D(r4["volume"]), 6);

            // undo 3 steps back to op 1
            var (eu, ru) = Run("sculpt", "undo", session, "--count", "3");
            AssertOk(eu, ru);
            Assert.Equal(1, I(ru["op_count"]));
            Assert.Equal(volAfterAdd, D(ru["volume"]), 9);
            Assert.Equal(hash1, SculptSession.Sha256File(session));

            // undo last step back to stock
            (eu, ru) = Run("sculpt", "undo", session);
            AssertOk(eu, ru);
            Assert.Equal(0, I(ru["op_count"]));
            Assert.Equal(1000.0, D(ru["volume"]), 9);
            Assert.Equal(hash0, SculptSession.Sha256File(session));
        }

        [Fact]
        public void Offset_MiteredIsExact_AndRoundedIsLabeledBandCertified()
        {
            string session = m.Path_("sculpt_offset.json");
            var (exit, r) = Run("sculpt", "new", session,
                "--stock", "{\"primitive\":\"box\",\"params\":{\"size\":[20,20,20]}}");
            AssertOk(exit, r);

            // Mitered outward offset by 2 => exact 24x24x24 cube
            (exit, r) = Run("sculpt", "apply", session,
                "--op", "{\"type\":\"offset\",\"params\":{\"distance\":2,\"direction\":\"outward\",\"style\":\"mitered\"}}");
            AssertOk(exit, r);
            Assert.Equal("exact", S(r["exactness"]));
            Assert.Equal("exact_arrangement", S(r["exactness_method"]));
            Assert.True(B(r["all_exact"]));
            Assert.Equal(0, I(r["band_certified_ops"]));
            Assert.Equal(24.0 * 24.0 * 24.0, D(r["volume"]), 6);

            // Rounded offset opt-in => band_certified label surfaced on op and session (use smaller box/larger d for fast <5s test)
            string roundSession = m.Path_("sculpt_offset_round.json");
            (exit, r) = Run("sculpt", "new", roundSession,
                "--stock", "{\"primitive\":\"box\",\"params\":{\"size\":[10,10,10]}}");
            AssertOk(exit, r);
            (exit, r) = Run("sculpt", "apply", roundSession,
                "--op", "{\"type\":\"offset\",\"params\":{\"distance\":2.0,\"direction\":\"outward\",\"style\":\"rounded\"}}");
            AssertOk(exit, r);
            Assert.Equal("band_certified", S(r["exactness"]));
            Assert.Equal("band_certified", S(r["exactness_method"]));
            Assert.False(B(r["all_exact"]));
            Assert.Equal(1, I(r["band_certified_ops"]));
            Assert.True(B(r["clean"]));
            Assert.True(D(r["volume"]) > 10.0 * 10.0 * 10.0);
        }

        [Fact]
        public void Fillet_DefaultsToExactChamfer_AndSupportsOptInRounded()
        {
            string session = m.Path_("sculpt_fillet_chamfer.json");
            var (exit, r) = Run("sculpt", "new", session,
                "--stock", "{\"primitive\":\"box\",\"params\":{\"size\":[20,20,20]}}");
            AssertOk(exit, r);

            // Default style is exact chamfer
            (exit, r) = Run("sculpt", "apply", session,
                "--op", "{\"type\":\"fillet\",\"params\":{\"radius\":2}}");
            AssertOk(exit, r);
            Assert.Equal("exact", S(r["exactness"]));
            Assert.Equal("exact_arrangement", S(r["exactness_method"]));
            Assert.True(B(r["all_exact"]));
            Assert.True(B(r["clean"]));
            Assert.Equal(0, I(r["metrics"]["genus"]));
            double volChamfer = D(r["volume"]);
            Assert.True(volChamfer < 8000.0 && volChamfer > 7000.0, $"unexpected chamfered cube volume {volChamfer}");

            // Opt-in rounded fillet (morphological opening via MeshOffset)
            string roundSession = m.Path_("sculpt_fillet_round.json");
            (exit, r) = Run("sculpt", "new", roundSession,
                "--stock", "{\"primitive\":\"box\",\"params\":{\"size\":[20,20,20]}}");
            AssertOk(exit, r);
            (exit, r) = Run("sculpt", "apply", roundSession,
                "--op", "{\"type\":\"fillet\",\"params\":{\"radius\":2,\"style\":\"round\",\"mode\":\"convex\"}}");
            AssertOk(exit, r);
            Assert.Equal("band_certified", S(r["exactness"]));
            Assert.False(B(r["all_exact"]));
            Assert.Equal(1, I(r["band_certified_ops"]));
            Assert.True(B(r["clean"]));
            Assert.True(D(r["volume"]) < 8000.0 && D(r["volume"]) > 7000.0);
        }

        [Fact]
        public void RefusedOps_LeaveSessionByteForByteUnchanged()
        {
            string session = m.Path_("sculpt_refuse.json");
            var (exit, r) = Run("sculpt", "new", session,
                "--stock", "{\"primitive\":\"box\",\"params\":{\"size\":[10,10,10]}}",
                "--max-ops", "1",
                "--max-triangles", "500");
            AssertOk(exit, r);
            string initialHash = SculptSession.Sha256File(session);

            // Empty subtraction
            (exit, r) = Run("sculpt", "apply", session,
                "--op", "{\"type\":\"subtract\",\"params\":{\"primitive\":\"box\",\"params\":{\"size\":[20,20,20]}}}");
            Assert.NotEqual(0, exit);
            Assert.Equal(ResultCodes.EmptyMesh, S(r["code"]));
            Assert.Equal(initialHash, SculptSession.Sha256File(session));

            // Inward offset consuming entire solid
            (exit, r) = Run("sculpt", "apply", session,
                "--op", "{\"type\":\"offset\",\"params\":{\"distance\":10,\"direction\":\"inward\",\"style\":\"mitered\"}}");
            Assert.NotEqual(0, exit);
            Assert.Equal(ResultCodes.EmptyMesh, S(r["code"]));
            Assert.Equal(initialHash, SculptSession.Sha256File(session));

            // Self-intersecting extrude_polygon
            (exit, r) = Run("sculpt", "apply", session,
                "--op", "{\"type\":\"add\",\"params\":{\"primitive\":\"extrude_polygon\",\"params\":{\"points\":[[0,0],[10,10],[10,0],[0,10]],\"height\":5}}}");
            Assert.NotEqual(0, exit);
            Assert.Equal(ResultCodes.InvalidArguments, S(r["code"]));
            Assert.Equal(initialHash, SculptSession.Sha256File(session));

            // Exceeding max_triangles via primitive estimate
            (exit, r) = Run("sculpt", "apply", session,
                "--op", "{\"type\":\"add\",\"params\":{\"primitive\":\"torus\",\"params\":{\"major_radius\":10,\"minor_radius\":2,\"major_segments\":40,\"minor_segments\":20}}}");
            Assert.NotEqual(0, exit);
            Assert.Equal(ResultCodes.PolicyRefused, S(r["code"]));
            Assert.Equal(initialHash, SculptSession.Sha256File(session));

            // Undo past start
            (exit, r) = Run("sculpt", "undo", session, "--count", "1");
            Assert.NotEqual(0, exit);
            Assert.Equal(ResultCodes.InvalidArguments, S(r["code"]));
            Assert.Equal(initialHash, SculptSession.Sha256File(session));

            // Valid op fills max_ops = 1
            (exit, r) = Run("sculpt", "apply", session,
                "--op", "{\"type\":\"subtract\",\"params\":{\"primitive\":\"box\",\"params\":{\"size\":[4,4,20]}}}");
            AssertOk(exit, r);
            string afterOneHash = SculptSession.Sha256File(session);

            // Second op exceeds max_ops
            (exit, r) = Run("sculpt", "apply", session,
                "--op", "{\"type\":\"add\",\"params\":{\"primitive\":\"box\",\"params\":{\"size\":[2,2,2]}}}");
            Assert.NotEqual(0, exit);
            Assert.Equal(ResultCodes.PolicyRefused, S(r["code"]));
            Assert.Equal(afterOneHash, SculptSession.Sha256File(session));
        }

        [Fact]
        public void ReplayDeterminism_AndScaleInvariance2k_AndExport()
        {
            double[] volumes = new double[3];
            int[] tris = new int[3];
            int[] ks = { -10, 0, 10 };
            for (int i = 0; i < ks.Length; ++i) {
                double s = Math.Pow(2.0, ks[i]);
                string sess = m.Path_($"sculpt_scale_{i}.json");
                var (e, r) = Run("sculpt", "new", sess,
                    "--stock", $"{{\"primitive\":\"box\",\"params\":{{\"size\":[{F(20 * s)},{F(20 * s)},{F(20 * s)}]}}}}");
                AssertOk(e, r);
                (e, r) = Run("sculpt", "apply", sess,
                    "--op", $"{{\"type\":\"subtract\",\"params\":{{\"primitive\":\"cylinder\",\"params\":{{\"radius\":{F(2.5 * s)},\"height\":{F(30 * s)},\"segments\":16,\"centered\":true}}}}}}");
                AssertOk(e, r);
                (e, r) = Run("sculpt", "apply", sess,
                    "--op", $"{{\"type\":\"offset\",\"params\":{{\"distance\":{F(1.0 * s)},\"direction\":\"outward\",\"style\":\"mitered\"}}}}");
                AssertOk(e, r);
                volumes[i] = D(r["volume"]) / (s * s * s);
                tris[i] = I(r["triangles"]);
            }
            Assert.Equal(tris[1], tris[0]);
            Assert.Equal(tris[1], tris[2]);
            Assert.True(Math.Abs(volumes[0] - volumes[1]) / volumes[1] < 1e-12);
            Assert.True(Math.Abs(volumes[2] - volumes[1]) / volumes[1] < 1e-12);

            // Bit-identical replay + export
            string sPath = m.Path_("sculpt_scale_1.json");
            string outA = m.Path_("sculpt_export_a.g3mesh");
            string outB = m.Path_("sculpt_export_b.g3mesh");
            var (ea, ra) = Run("sculpt", "export", sPath, outA);
            var (eb, rb) = Run("sculpt", "export", sPath, outB);
            AssertOk(ea, ra);
            AssertOk(eb, rb);
            Assert.Equal(S(ra["log_sha256"]), S(rb["log_sha256"]));
            Assert.Equal(D(ra["volume"]), D(rb["volume"]));
            Assert.Equal(File.ReadAllBytes(outA), File.ReadAllBytes(outB));

            // Show matches export metrics
            var (es, rs) = Run("sculpt", "show", sPath);
            AssertOk(es, rs);
            Assert.Equal(D(ra["volume"]), D(rs["volume"]));
            Assert.Equal(I(ra["triangles"]), I(rs["triangles"]));
            Assert.Equal(2, I(rs["ops"].AsArray().Count));
        }

        [Fact]
        public void NegativeScale_IsRejected_PointingToMirror()
        {
            string session = m.Path_("sculpt_negscale.json");
            var (exit, r) = Run("sculpt", "new", session,
                "--stock", "{\"primitive\":\"box\",\"params\":{\"size\":[10,10,10]},\"transform\":{\"scale\":[-1,1,1]}}");
            Assert.NotEqual(0, exit);
            Assert.Equal(ResultCodes.InvalidArguments, S(r["code"]));
            Assert.Contains("mirror", S(r["message"]));
        }

        [Fact]
        public void Chamfer_DoesNotGougeConcaveLBracketCorner_AndRejectsNonConvexMode()
        {
            string session = m.Path_("sculpt_lbracket_chamfer.json");
            string objPath = m.Path_("sculpt_lbracket_chamfer.obj");
            var (e, r) = Run("sculpt", "new", session,
                "--stock", "{\"primitive\":\"extrude_polygon\",\"params\":{\"points\":[[0,0],[20,0],[20,10],[10,10],[10,20],[0,20]],\"height\":10}}");
            AssertOk(e, r);
            string beforeHash = SculptSession.Sha256File(session);

            // mode: concave / both must fail cleanly with chamfer style
            foreach (string badMode in new[] { "concave", "both" }) {
                (e, r) = Run("sculpt", "apply", session,
                    "--op", $"{{\"type\":\"fillet\",\"params\":{{\"radius\":2,\"style\":\"chamfer\",\"mode\":\"{badMode}\"}}}}");
                Assert.NotEqual(0, e);
                Assert.Equal(ResultCodes.InvalidArguments, S(r["code"]));
                Assert.Equal(beforeHash, SculptSession.Sha256File(session));
            }

            (e, r) = Run("sculpt", "apply", session,
                "--op", "{\"type\":\"fillet\",\"params\":{\"radius\":2,\"style\":\"chamfer\"}}");
            AssertOk(e, r);
            Assert.True(B(r["clean"]));
            Assert.Equal(0, I(r["metrics"]["genus"]));

            (e, r) = Run("sculpt", "export", session, objPath);
            AssertOk(e, r);

            // Points on the flat top face just inside the concave inner corner (10,10,10) must stay strictly inside.
            DMesh3 mesh = StandardMeshReader.ReadMesh(objPath);
            var tree = new DMeshAABBTree3(mesh, true);
            Assert.True(tree.IsInside(new Vector3d(9.0, 9.5, 9.9)), "chamfer gouged interior near (9.0, 9.5, 9.9)");
            Assert.True(tree.IsInside(new Vector3d(9.5, 9.0, 9.9)), "chamfer gouged interior near (9.5, 9.0, 9.9)");
            Assert.True(tree.IsInside(new Vector3d(5.0, 5.0, 9.9)), "interior sanity point outside");
            Assert.False(tree.IsInside(new Vector3d(0.2, 0.2, 9.8)), "outer corner was not chamfered");
        }

        [Fact]
        public void ExtrudePolygon_HandlesUtmCoordinates_AndStripsCollinearVertices()
        {
            double ox = 632000.0, oy = 5712000.0;
            string utm = m.Path_("sculpt_utm_tri.json");
            var (e, r) = Run("sculpt", "new", utm,
                "--stock", $"{{\"primitive\":\"extrude_polygon\",\"params\":{{\"points\":[[{F(ox)},{F(oy)}],[{F(ox + 0.01)},{F(oy + 0.003)}],[{F(ox + 0.002)},{F(oy + 0.01)}]],\"height\":0.05}}}}");
            AssertOk(e, r);
            double expected = 0.5 * (0.01 * 0.01 - 0.003 * 0.002) * 0.05;
            Assert.True(Math.Abs(D(r["volume"]) - expected) / expected < 1e-6, $"expected {expected}, got {r["volume"]}");

            string col = m.Path_("sculpt_collinear.json");
            (e, r) = Run("sculpt", "new", col,
                "--stock", "{\"primitive\":\"extrude_polygon\",\"params\":{\"points\":[[0,0],[5,0],[10,0],[10,10],[5,10],[0,10]],\"height\":5}}");
            AssertOk(e, r);
            Assert.True(B(r["clean"]));
            Assert.Equal(12, I(r["triangles"])); // simplified 4-gon => 12 tris, zero T-junctions
            Assert.Equal(500.0, D(r["volume"]), 9);
        }

        [Theory]
        [InlineData(1e-20)]
        [InlineData(1e200)]
        public void AxisAngleRotation_NormalizesExtremeFiniteAxes(double scale)
        {
            string sess = m.Path_($"sculpt_axis_{Guid.NewGuid():N}.json");
            var (e, r) = Run("sculpt", "new", sess,
                "--stock", $"{{\"primitive\":\"box\",\"params\":{{\"size\":[20,4,2]}},\"transform\":{{\"rotate_axis_angle_deg\":{{\"axis\":[{F(scale)},0,0],\"angle_deg\":90}}}}}}");
            AssertOk(e, r);
            JsonArray sz = r["metrics"]["bounds"]["size"].AsArray();
            Assert.Equal(20.0, sz[0].GetValue<double>(), 6);
            Assert.Equal(2.0, sz[1].GetValue<double>(), 6);
            Assert.Equal(4.0, sz[2].GetValue<double>(), 6);
        }

        [Fact]
        public void SingleComponent_WarningAndRefusal_AndStlFloat32Flag()
        {
            string session = m.Path_("sculpt_disjoint.json");
            var (e, r) = Run("sculpt", "new", session,
                "--stock", "{\"primitive\":\"box\",\"params\":{\"size\":[10,10,10]}}");
            AssertOk(e, r);
            Assert.True(B(r["single_component"]));
            string hashBefore = SculptSession.Sha256File(session);

            // Adding a floating box with require_single_component refuses and leaves session unchanged
            string floatingOp = "{\"type\":\"add\",\"label\":\"floating\",\"params\":{\"primitive\":\"box\",\"params\":{\"size\":[4,4,4],\"center\":[30,0,0]}}}";
            (e, r) = Run("sculpt", "apply", session, "--op", floatingOp, "--require-single-component");
            Assert.NotEqual(0, e);
            Assert.Equal(ResultCodes.PolicyRefused, S(r["code"]));
            Assert.Equal(hashBefore, SculptSession.Sha256File(session));

            // Without the flag, op succeeds cleanly but flags single_component = false and emits a warning
            (e, r) = Run("sculpt", "apply", session, "--op", floatingOp);
            AssertOk(e, r);
            Assert.True(B(r["clean"]));
            Assert.False(B(r["single_component"]));
            Assert.False(B(r["metrics"]["single_component"]));
            Assert.Equal(2, I(r["metrics"]["components"]));
            Assert.Contains("disconnected components", r["warnings"].ToJsonString());

            // Show also emits the floating-parts warning
            (e, r) = Run("sculpt", "show", session, "--no-wall-thickness");
            AssertOk(e, r);
            Assert.False(B(r["single_component"]));
            Assert.Contains("disconnected components", r["warnings"].ToJsonString());

            // Export refuses when require_single_component is set
            string outStl = m.Path_("sculpt_disjoint.stl");
            (e, r) = Run("sculpt", "export", session, outStl, "--require-single-component");
            Assert.NotEqual(0, e);
            Assert.Equal(ResultCodes.PolicyRefused, S(r["code"]));
            Assert.False(File.Exists(outStl));

            // Binary STL flags float32_coordinates = true; OBJ flags false
            (e, r) = Run("sculpt", "export", session, outStl);
            AssertOk(e, r);
            Assert.True(B(r["float32_coordinates"]));
            Assert.Contains("disconnected components", r["warnings"].ToJsonString());

            string outObj = m.Path_("sculpt_disjoint.obj");
            (e, r) = Run("sculpt", "export", session, outObj);
            AssertOk(e, r);
            Assert.False(B(r["float32_coordinates"]));
        }
    }
}
