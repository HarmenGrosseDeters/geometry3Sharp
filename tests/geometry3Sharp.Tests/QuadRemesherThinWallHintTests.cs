// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary> SuggestedEdgeLength and thin-wall refusal hint on closed inputs (#2535) </summary>
    public class QuadRemesherThinWallHintTests
    {
        static DMesh3 MakeBox(double sx, double sy, double sz)
            => new TrivialBox3Generator { Box = new Box3d(Vector3d.Zero, new Vector3d(sx / 2, sy / 2, sz / 2)) }.Generate().MakeDMesh();

        static DMesh3 MakeSphere(double r)
            => new Sphere3Generator_NormalizedCube { Radius = r, EdgeVertices = 16 }.Generate().MakeDMesh();

        static QuadRemesher RunDefault(DMesh3 m, double edge, bool parallel = true, bool retryNotClean = true)
        {
            var qr = new QuadRemesher(m) { TargetEdgeLength = edge, Parallel = parallel, RetryNotClean = retryNotClean };
            qr.Compute();
            return qr;
        }

        [Fact]
        public void ThinPlateNoFaces_SuggestsWorkingEdgeLength_WithoutTouchingAdaptedState()
        {
            DMesh3 plate = MakeBox(20, 20, 0.2);
            double edge = 2.0;
            QuadRemesher.AdaptedEdgeCalls = 0;

            QuadRemesher qr = RunDefault(plate, edge, retryNotClean: false);
            Assert.Equal(QuadRemeshStatus.NoFaces, qr.Status);
            Assert.InRange(qr.SuggestedEdgeLength, 0.3, 0.5);
            Assert.True(qr.SuggestedEdgeLength <= 0.97 * edge);
            Assert.Contains("thin walls", qr.Error);
            Assert.Contains("SuggestedEdgeLength", qr.Error);
            Assert.Equal(0.0, qr.AdaptedEdgeLength);
            Assert.Equal(0, QuadRemesher.AdaptedEdgeCalls);

            QuadRemesher retry = RunDefault(MakeBox(20, 20, 0.2), qr.SuggestedEdgeLength);
            Assert.Equal(QuadRemeshStatus.Success, retry.Status);
            Assert.Null(retry.NotCleanReason);
            Assert.Equal(0.0, retry.SuggestedEdgeLength);
            QuadBooleanScenarioShapes.AssertClosed(retry, 2, "plate-at-suggested-edge");
        }

        [Fact]
        public void UnitScaleThinPlate_TakesUnscaledComputePath_AndSuggestsEdgeLength()
        {
            // Longest edge of a 1.2 x 1.2 x 0.02 box is sqrt(2)*1.2 ~= 1.697 in [1, 2), so EdgeExponent == 0.
            DMesh3 plate = MakeBox(1.2, 1.2, 0.02);
            Assert.Equal(0, IntrinsicTriangulation.EdgeExponent(plate));
            double edge = 0.2;
            QuadRemesher.AdaptedEdgeCalls = 0;

            QuadRemesher qr = RunDefault(plate, edge, retryNotClean: false);
            Assert.Equal(QuadRemeshStatus.NoFaces, qr.Status);
            Assert.InRange(qr.SuggestedEdgeLength, 0.03, 0.05);
            Assert.Contains("thin walls", qr.Error);
            Assert.Equal(0, QuadRemesher.AdaptedEdgeCalls);
        }

        [Fact]
        public void ThinPlateNotClean_SuggestsWorkingEdgeLength()
        {
            DMesh3 plate = MakeBox(20, 20, 0.2);
            QuadRemesher.AdaptedEdgeCalls = 0;

            var qr = new QuadRemesher(plate) {
                TargetEdgeLength = 0.42,
                ResultCheck = QuadResultCheckMode.Refuse,
                RetryNotClean = false,
                MaxResultDistance = 1e-6
            };
            Assert.Equal(QuadRemeshStatus.NotClean, qr.Compute());
            Assert.True(qr.SuggestedEdgeLength > 0 && qr.SuggestedEdgeLength <= 0.97 * qr.TargetEdgeLength,
                "suggested=" + qr.SuggestedEdgeLength + " edge=" + qr.TargetEdgeLength);
            Assert.Contains("thin walls", qr.Error);
            Assert.Equal(0.0, qr.AdaptedEdgeLength);
            Assert.Equal(0, QuadRemesher.AdaptedEdgeCalls);
        }

        [Fact]
        public void VeryThinWallBelowAdaptedEdgeFloor_IsNotClampedUp()
        {
            DMesh3 ultraThin = MakeBox(20, 20, 0.05);
            double diag = ultraThin.GetBounds().DiagonalLength;
            double edge = 2.0;

            QuadRemesher qr = RunDefault(ultraThin, edge, retryNotClean: false);
            Assert.Equal(QuadRemeshStatus.NoFaces, qr.Status);
            Assert.True(qr.SuggestedEdgeLength > 0.05 && qr.SuggestedEdgeLength < 0.20,
                $"suggested={qr.SuggestedEdgeLength}, floor={qr.AdaptedEdgeFloor * diag}");
            Assert.True(qr.SuggestedEdgeLength < qr.AdaptedEdgeFloor * diag);
            Assert.Contains("thin walls", qr.Error);
            Assert.Equal(0, QuadRemesher.AdaptedEdgeCalls);
        }

        [Fact]
        public void RetryAdaptedEdgeBlockedByFloor_ReusesCachedThickness_AndReportsUnclampedSuggestion()
        {
            DMesh3 ultraThin = MakeBox(20, 20, 0.05);
            double diag = ultraThin.GetBounds().DiagonalLength;
            double edge = 2.0;
            QuadRemesher.AdaptedEdgeCalls = 0;

            var qr = new QuadRemesher(ultraThin) {
                TargetEdgeLength = edge,
                RetryAdaptedEdge = true,
                RetryNotClean = false,
                AdaptedEdgeFloor = 0.05
            };
            qr.Compute();

            Assert.Equal(QuadRemeshStatus.NoFaces, qr.Status);
            Assert.Equal(0.0, qr.AdaptedEdgeLength);
            Assert.Equal(1, QuadRemesher.AdaptedEdgeCalls);
            Assert.True(qr.SuggestedEdgeLength > 0.05 && qr.SuggestedEdgeLength < 0.20);
            Assert.True(qr.SuggestedEdgeLength < qr.AdaptedEdgeFloor * diag);
            Assert.Contains("thin walls", qr.Error);
        }

        [Fact]
        public void ThickRefusal_Success_SuppliedFieldOrFrames_ClosedGuardOff_AndOpenMesh_HaveZeroSuggestedEdgeLength()
        {
            // Thick sphere forced to NotClean via tiny MaxResultDistance: 2*p05 ~= 100 > 0.97 * 10
            DMesh3 thick = MakeSphere(50.0);
            var thickRefused = new QuadRemesher(thick) {
                TargetEdgeLength = 10.0,
                ResultCheck = QuadResultCheckMode.Refuse,
                RetryNotClean = false,
                MaxResultDistance = 1e-6
            };
            Assert.Equal(QuadRemeshStatus.NotClean, thickRefused.Compute());
            Assert.Equal(0.0, thickRefused.SuggestedEdgeLength);
            Assert.DoesNotContain("thin walls", thickRefused.Error);

            // Clean Success
            QuadRemesher ok = RunDefault(MakeSphere(10.0), 1.5);
            Assert.Equal(QuadRemeshStatus.Success, ok.Status);
            Assert.Equal(0.0, ok.SuggestedEdgeLength);

            // Supplied Field disables hint
            DMesh3 plate = MakeBox(20, 20, 0.2);
            var cf = new CrossField(plate);
            Assert.Equal(CrossFieldStatus.Success, cf.Compute());
            var withField = new QuadRemesher(plate) { TargetEdgeLength = 2.0, Field = cf };
            withField.Compute();
            Assert.Equal(QuadRemeshStatus.NoFaces, withField.Status);
            Assert.Equal(0.0, withField.SuggestedEdgeLength);
            Assert.DoesNotContain("thin walls", withField.Error ?? "");

            // Supplied Frames disables hint
            var frames = new IntegrableFrames(plate, cf);
            var withFrames = new QuadRemesher(plate) { TargetEdgeLength = 2.0, Frames = frames };
            withFrames.Compute();
            Assert.Equal(QuadRemeshStatus.NoFaces, withFrames.Status);
            Assert.Equal(0.0, withFrames.SuggestedEdgeLength);
            Assert.DoesNotContain("thin walls", withFrames.Error ?? "");

            // ClosedOutputGuard = false disables hint
            var guardOff = new QuadRemesher(plate) { TargetEdgeLength = 2.0, ClosedOutputGuard = false };
            guardOff.Compute();
            Assert.Equal(0.0, guardOff.SuggestedEdgeLength);
            Assert.DoesNotContain("thin walls", guardOff.Error ?? "");

            // Open mesh (delete one triangle from thin plate)
            DMesh3 open = MakeBox(20, 20, 0.2);
            open.RemoveTriangle(0);
            QuadRemesher openQr = RunDefault(open, 2.0);
            Assert.Equal(0.0, openQr.SuggestedEdgeLength);
            Assert.DoesNotContain("thin walls", openQr.Error ?? "");
        }

        [Fact]
        public void WallThicknessP05Edge_ReturnsZeroOnAreaSumOverflow_AndHandlesScaleUnderflow()
        {
            // Finite box with coordinates near 1e153 gives finite triangle areas that overflow when summed.
            DMesh3 huge = MakeBox(1e153, 1e153, 1e153);
            Assert.Equal(0.0, QuadRemesher.WallThicknessP05Edge(huge));

            // Boundary around 0.97 * TargetEdgeLength on a unit-scale thin plate (2*p05 ~= 0.4).
            DMesh3 plate = MakeBox(20, 20, 0.2);
            double est = QuadRemesher.WallThicknessP05Edge(plate);
            Assert.InRange(est, 0.3, 0.5);

            var justAbove = new QuadRemesher(plate) {
                TargetEdgeLength = est / 0.96,
                ResultCheck = QuadResultCheckMode.Refuse,
                RetryNotClean = false,
                MaxResultDistance = 1e-6
            };
            Assert.Equal(QuadRemeshStatus.NotClean, justAbove.Compute());
            Assert.Equal(est, justAbove.SuggestedEdgeLength);
            Assert.Contains("thin walls", justAbove.Error);

            var justBelow = new QuadRemesher(plate) {
                TargetEdgeLength = est / 0.98,
                ResultCheck = QuadResultCheckMode.Refuse,
                RetryNotClean = false,
                MaxResultDistance = 1e-6
            };
            Assert.Equal(QuadRemeshStatus.NotClean, justBelow.Compute());
            Assert.Equal(0.0, justBelow.SuggestedEdgeLength);
            Assert.DoesNotContain("thin walls", justBelow.Error);
        }

        [Fact]
        public void Reuse_ClearsAndRestoresSuggestedEdgeLength()
        {
            DMesh3 plate = MakeBox(20, 20, 0.2);
            DMesh3 sphere = MakeSphere(10.0);
            QuadRemesher freshPlate = RunDefault(plate, 2.0, retryNotClean: false);
            QuadRemesher freshSphere = RunDefault(sphere, 1.5, retryNotClean: false);
            Assert.True(freshPlate.SuggestedEdgeLength > 0);
            Assert.Equal(0.0, freshSphere.SuggestedEdgeLength);

            var qr = new QuadRemesher(plate) { TargetEdgeLength = 2.0, RetryNotClean = false };
            qr.Compute();
            Assert.Equal(freshPlate.SuggestedEdgeLength, qr.SuggestedEdgeLength);
            Assert.Equal(freshPlate.Error, qr.Error);

            qr.Mesh = sphere;
            qr.TargetEdgeLength = 1.5;
            qr.Compute();
            Assert.Equal(QuadRemeshStatus.Success, qr.Status);
            Assert.Equal(0.0, qr.SuggestedEdgeLength);
            Assert.Equal(freshSphere.Error, qr.Error);
            Assert.Equal(QuadBooleanScenarioShapes.Hash(freshSphere.Result), QuadBooleanScenarioShapes.Hash(qr.Result));

            qr.Mesh = plate;
            qr.TargetEdgeLength = 2.0;
            qr.Compute();
            Assert.Equal(freshPlate.Status, qr.Status);
            Assert.Equal(freshPlate.SuggestedEdgeLength, qr.SuggestedEdgeLength);
            Assert.Equal(freshPlate.Error, qr.Error);
        }

        [Fact]
        public void Determinism_SerialParallelAndSharedSeparate_MatchBitForBit()
        {
            DMesh3 plate = MakeBox(20, 20, 0.2);
            QuadRemesher ser = RunDefault(plate, 2.0, parallel: false, retryNotClean: false);
            QuadRemesher par = RunDefault(plate, 2.0, parallel: true, retryNotClean: false);
            var sep = new QuadRemesher(plate) { TargetEdgeLength = 2.0, Parallel = false, ShareRuns = false, RetryNotClean = false };
            sep.Compute();

            Assert.Equal(BitConverter.DoubleToInt64Bits(ser.SuggestedEdgeLength), BitConverter.DoubleToInt64Bits(par.SuggestedEdgeLength));
            Assert.Equal(BitConverter.DoubleToInt64Bits(ser.SuggestedEdgeLength), BitConverter.DoubleToInt64Bits(sep.SuggestedEdgeLength));
            Assert.Equal(ser.Error, par.Error);
            Assert.Equal(ser.Error, sep.Error);
        }

        public static IEnumerable<object[]> Frames() => Similarity.Names();

        [Theory, MemberData(nameof(Frames))]
        public void SuggestedEdgeLength_AndError_AreInvariantUnderSimilarities(string frame)
        {
            Similarity sim = Similarity.ByName(frame);
            DMesh3 plate = MakeBox(20, 20, 0.2);
            double edge = 2.0;
            QuadRemesher baseQr = RunDefault(plate, edge, retryNotClean: false);
            Assert.Equal(QuadRemeshStatus.NoFaces, baseQr.Status);
            Assert.True(baseQr.SuggestedEdgeLength > 0);

            QuadRemesher qr = RunDefault(Invariance.Transformed(plate, sim), sim.ApplyLength(edge), retryNotClean: false);
            if (sim.IsExact) {
                Assert.Equal(baseQr.Status, qr.Status);
                Assert.Equal(baseQr.SuggestedEdgeLength * sim.Scale, qr.SuggestedEdgeLength);
                Assert.Equal(baseQr.Error, qr.Error);
            } else if (qr.Status == QuadRemeshStatus.NoFaces || qr.Status == QuadRemeshStatus.NotClean) {
                Assert.True(qr.SuggestedEdgeLength > 0);
                Assert.Contains("thin walls", qr.Error);
            }
        }

        static DMesh3 MakeThinRing(double rOuter = 10.0, double rInner = 9.0, double height = 1.0, int segs = 48)
        {
            var m = new DMesh3();
            double hz = 0.5 * height;
            var ring = new int[segs, 4]; // (outer-bot, outer-top, inner-top, inner-bot)
            for (int i = 0; i < segs; i++) {
                double a = 2.0 * Math.PI * i / segs;
                double ca = Math.Cos(a), sa = Math.Sin(a);
                ring[i, 0] = m.AppendVertex(new Vector3d(rOuter * ca, rOuter * sa, -hz));
                ring[i, 1] = m.AppendVertex(new Vector3d(rOuter * ca, rOuter * sa, hz));
                ring[i, 2] = m.AppendVertex(new Vector3d(rInner * ca, rInner * sa, hz));
                ring[i, 3] = m.AppendVertex(new Vector3d(rInner * ca, rInner * sa, -hz));
            }
            for (int i = 0; i < segs; i++) {
                int j = (i + 1) % segs;
                for (int k = 0; k < 4; k++) {
                    int k1 = (k + 1) % 4;
                    m.AppendTriangle(ring[i, k], ring[j, k], ring[j, k1]);
                    m.AppendTriangle(ring[i, k], ring[j, k1], ring[i, k1]);
                }
            }
            return m;
        }

        [Fact]
        public void RetryAdaptedEdge_WhenFailedAtEstimatedLength_DoesNotSuggestSameLength()
        {
            // On a thin closed ring (outer 10, inner 9, height 1), 2*p05 is ~2.0 (above AdaptedEdgeFloor * diag ~= 0.28).
            // RetryAdaptedEdge runs at ~2.0 and fails with NoFaces; SuggestedEdgeLength must stay 0 (do not re-suggest the failed length).
            DMesh3 ring = MakeThinRing(10.0, 9.0, 1.0, 48);
            Assert.True(ring.IsClosed());
            double edge = 4.0;

            QuadRemesher plain = RunDefault(ring, edge, retryNotClean: false);
            Assert.Equal(QuadRemeshStatus.NoFaces, plain.Status);
            Assert.True(plain.SuggestedEdgeLength > 0.0, "expected plain thin-ring refusal to suggest an edge length");

            QuadRemesher.AdaptedEdgeCalls = 0;
            var adapted = new QuadRemesher(ring) { TargetEdgeLength = edge, RetryAdaptedEdge = true, RetryNotClean = false };
            adapted.Compute();
            Assert.Equal(QuadRemeshStatus.NoFaces, adapted.Status);
            Assert.Equal(1, QuadRemesher.AdaptedEdgeCalls);
            Assert.Equal(0.0, adapted.AdaptedEdgeLength);
            Assert.Equal(0.0, adapted.SuggestedEdgeLength);
            Assert.DoesNotContain("thin walls", adapted.Error ?? "");
        }

        [Fact]
        public void HintIsAbsent_OnSuccessAndOpenMesh_AtThinEdge()
        {
            // Kills review mutants: "hint also on Success" and "hint also on open meshes".
            DMesh3 plate = MakeBox(20, 20, 0.2);
            double est = QuadRemesher.WallThicknessP05Edge(plate);
            Assert.InRange(est, 0.3, 0.5);
            double edge = est / 0.96;

            QuadRemesher ok = RunDefault(plate, edge);
            Assert.Equal(QuadRemeshStatus.Success, ok.Status);
            Assert.Equal(0.0, ok.SuggestedEdgeLength);
            Assert.DoesNotContain("thin walls", ok.Error ?? "");

            DMesh3 open = MakeBox(20, 20, 0.2);
            open.RemoveTriangle(0);
            var openQr = new QuadRemesher(open) {
                TargetEdgeLength = edge,
                ResultCheck = QuadResultCheckMode.Refuse,
                RetryNotClean = false,
                MaxResultDistance = 1e-6
            };
            Assert.Equal(QuadRemeshStatus.NotClean, openQr.Compute());
            Assert.Equal(0.0, openQr.SuggestedEdgeLength);
            Assert.DoesNotContain("thin walls", openQr.Error ?? "");
        }

        [Fact]
        public void Cache_IsClearedBetweenRuns_WhenSameMeshScaledInPlace()
        {
            // Kills review mutant: "cache not cleared between runs".
            DMesh3 plate = MakeBox(1.2, 1.2, 0.02);
            var qr = new QuadRemesher(plate) { TargetEdgeLength = 0.2, RetryNotClean = false };
            Assert.Equal(QuadRemeshStatus.NoFaces, qr.Compute());
            double first = qr.SuggestedEdgeLength;
            Assert.InRange(first, 0.03, 0.05);

            foreach (int vid in plate.VertexIndices()) {
                Vector3d p = plate.GetVertex(vid);
                plate.SetVertex(vid, new Vector3d(p.x, p.y, p.z * 1.25));
            }
            Assert.Equal(QuadRemeshStatus.NoFaces, qr.Compute());
            double second = qr.SuggestedEdgeLength;
            Assert.True(second > first * 1.15, $"expected cache cleared after in-place scale: first={first}, second={second}");
        }

        [Fact]
        public void Percentile_Is5thNot10th_ByArea()
        {
            // Kills review mutant: "10th percentile instead of the 5th".
            // Box 20 x 20 x 4 has area 1120; separate plate 6.5 x 6.5 x 0.1 has area 87.1 (~7.2% of total 1207.1).
            DMesh3 box = MakeBox(20, 20, 4);
            DMesh3 thin = MakeBox(6.5, 6.5, 0.1);
            MeshTransforms.Translate(thin, new Vector3d(30, 0, 0));
            MeshEditor.Append(box, thin);

            var qr = new QuadRemesher(box) {
                TargetEdgeLength = 2.0,
                ResultCheck = QuadResultCheckMode.Refuse,
                RetryNotClean = false,
                MaxResultDistance = 1e-6
            };
            Assert.Equal(QuadRemeshStatus.NoFaces, qr.Compute());
            Assert.InRange(qr.SuggestedEdgeLength, 0.1, 0.35);
        }

        [Fact]
        public void ErrorHint_FollowsOriginalReason_WithExactRatio()
        {
            // Kills review mutants: "ratio in the text inverted" and "hint replaces the reason instead of following it".
            DMesh3 plate = MakeBox(20, 20, 0.2);
            double edge = 2.0;
            QuadRemesher qr = RunDefault(plate, edge, retryNotClean: false);
            Assert.Equal(QuadRemeshStatus.NoFaces, qr.Status);
            double ratio = qr.SuggestedEdgeLength / edge;
            string expectedSuffix = "; thin walls: try " + ratio.ToString("G3", System.Globalization.CultureInfo.InvariantCulture) + " times TargetEdgeLength (see SuggestedEdgeLength)";
            Assert.NotNull(qr.Error);
            Assert.False(qr.Error.StartsWith("thin walls", StringComparison.Ordinal), "hint must follow original refusal reason: " + qr.Error);
            Assert.EndsWith(expectedSuffix, qr.Error, StringComparison.Ordinal);
        }
    }
}
