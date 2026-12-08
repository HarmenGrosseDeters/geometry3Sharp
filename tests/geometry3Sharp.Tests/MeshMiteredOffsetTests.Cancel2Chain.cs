// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.IO;
using System.Linq;
using System.Security.Cryptography;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Base-compatible tests for #2114 Approach A (exact 2-chain shared-wall cancellation before ExactMeshBoolean).
    /// Uses only APIs present on master so tools/new_tests_on_base.py compiles this file against master and observes
    /// failure of the work-counter test on the unpatched library.
    /// </summary>
    public class MeshMiteredOffsetTests_Cancel2Chain
    {
        static string MeshSha256(DMesh3 m)
        {
            if (m == null) return "NULL";
            using (var sha = SHA256.Create())
            using (var ms = new MemoryStream()) {
                using (var bw = new BinaryWriter(ms, System.Text.Encoding.UTF8, leaveOpen: true)) {
                    bw.Write(m.VertexCount);
                    bw.Write(m.TriangleCount);
                    foreach (int vid in m.VertexIndices()) {
                        Vector3d v = m.GetVertex(vid);
                        bw.Write(BitConverter.DoubleToInt64Bits(v.x == 0.0 ? 0.0 : v.x));
                        bw.Write(BitConverter.DoubleToInt64Bits(v.y == 0.0 ? 0.0 : v.y));
                        bw.Write(BitConverter.DoubleToInt64Bits(v.z == 0.0 ? 0.0 : v.z));
                    }
                    foreach (int tid in m.TriangleIndices()) {
                        Index3i t = m.GetTriangle(tid);
                        bw.Write(t.a);
                        bw.Write(t.b);
                        bw.Write(t.c);
                    }
                }
                byte[] hash = sha.ComputeHash(ms.ToArray());
                return BitConverter.ToString(hash).Replace("-", "").Substring(0, 16);
            }
        }

        static void AssertCleanClosedValid(DMesh3 m, string label)
        {
            Assert.NotNull(m);
            Assert.True(m.TriangleCount > 0, label);
            Assert.True(m.IsClosed(), label);
            Assert.True(m.CheckValidity(false, FailMode.ReturnOnly), label);
            Assert.True(Invariance.AllFinite(m), label);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(m, checkSelfIntersections: true));
        }

        static void AssertMeshesBitIdentical(DMesh3 expected, DMesh3 actual, string label)
        {
            Assert.Equal(expected.VertexCount, actual.VertexCount);
            Assert.Equal(expected.TriangleCount, actual.TriangleCount);
            Assert.Equal(
                expected.TriangleIndices().Select(t => expected.GetTriangle(t)).ToArray(),
                actual.TriangleIndices().Select(t => actual.GetTriangle(t)).ToArray());
            foreach (int v in expected.VertexIndices())
                Assert.True(expected.GetVertex(v) == actual.GetVertex(v), $"{label}: vertex {v} differs");
        }

        [Fact]
        public void WorkCounter_BoxCyl_PiecesAndPatchesDropSharply_FailsOnMaster()
        {
            // Fails on master: without Approach A, box-cyl Outward generates > 50k arrangement pieces (exceeding
            // MaxPieces = 30000) and > 8k patches. With Approach A it produces ~19k pieces, < 4k patches,
            // and clean closed output (hash re-pinned after #2214 exact work-frame origin, V2 of lever S2 #2326, and
            // #2355 zip_strip keeping unsplit outer triangle IDs: 178 -> 180 triangles, vertices removed 860 -> 867, clean and closed).
            DMesh3 boxCyl = QuadBooleanScenarioShapes.Shape("box-cyl");
            var op = new MeshMiteredOffset {
                Mesh = new DMesh3(boxCyl),
                Mode = MeshMiteredOffset.OffsetModes.Outward,
                Distance = 0.05,
                MiterLimit = 1.5,
                MaxPieces = 30000
            };
            bool ok = op.Compute();
            Assert.True(ok && op.Status == MeshMiteredOffset.OffsetStatus.Success,
                $"expected Success within MaxPieces=30000, got {op.Status}: {op.Error}");
            Assert.True(op.BooleanPatches < 4000, $"expected < 4000 patches after 2-chain cancellation, got {op.BooleanPatches}");
            AssertCleanClosedValid(op.Result, "box-cyl Outward");
            Assert.Equal("743F3AD4A9AFE7AD", MeshSha256(op.Result));
        }

        [Fact]
        public void OrdinaryInputs_SimpleShapes_PinnedBaselineHashes()
        {
            // Pinned SHA-256 hashes across Outward, Inward, and DoubleSided: box and cyl16 retain their #2114
            // origin/master (b058681f4) hashes; wedge (asymmetric non-dyadic range) was re-pinned under #2214
            // exact per-axis work-frame origin; box_out, box_dbl, cyl16_out, wedge_out and wedge_dbl again under V2 of lever S2 (#2326: the
            // boolean inside breaks cocircular ties or orders its triangles differently); cyl16_out re-pinned under #2355
            // (zip_strip keeps unsplit outer triangle IDs: master reverted coplanar cleanup at 1122 triangles, PR simplifies cleanly to 60 triangles,
            // clean and closed). Expected to change with any later legitimate boolean output change.
            DMesh3 box = QuadBooleanScenarioShapes.Box(Vector3d.Zero, Vector3d.One, 2);
            DMesh3 rotBox = new DMesh3(box);
            MeshTransforms.Rotate(rotBox, new Vector3d(0.5, 0.5, 0.5), Quaterniond.AxisAngleD(new Vector3d(1, 2, 3).Normalized, 37));
            DMesh3 cyl = QuadBooleanScenarioShapes.Cylinder(Vector3d.Zero, new Vector3d(0, 0, 1.0), 0.4, 16, 2);
            DMesh3 wedge = QuadBooleanScenarioShapes.Shape("wedge");

            var cases = new (string name, DMesh3 mesh, MeshMiteredOffset.OffsetModes mode, double d, double ml, string expectedSha)[] {
                ("box_out_ml4", box, MeshMiteredOffset.OffsetModes.Outward, 0.1, 4.0, "8DD6DFE0DFC5EC8D"),
                ("box_out_ml15", box, MeshMiteredOffset.OffsetModes.Outward, 0.1, 1.5, "D932099D563B23B5"),
                ("box_in_ml4", box, MeshMiteredOffset.OffsetModes.Inward, 0.1, 4.0, "A46FF66569F6EBD6"),
                ("box_dbl_ml15", box, MeshMiteredOffset.OffsetModes.DoubleSided, 0.08, 1.5, "0E4984DAA346FD0E"),
                ("cyl16_out_ml15", cyl, MeshMiteredOffset.OffsetModes.Outward, 0.08, 1.5, "A44FF49CA03E1E48"),
                ("cyl16_in_ml15", cyl, MeshMiteredOffset.OffsetModes.Inward, 0.06, 1.5, "92ACAF81AFC0CBA2"),
                ("wedge_out_ml15", wedge, MeshMiteredOffset.OffsetModes.Outward, 0.05, 1.5, "BE99B8F23E8D28A1"),
                ("wedge_in_ml15", wedge, MeshMiteredOffset.OffsetModes.Inward, 0.04, 1.5, "73AA107F390E2A02"),
                ("wedge_dbl_ml15", wedge, MeshMiteredOffset.OffsetModes.DoubleSided, 0.04, 1.5, "C3E2FDA4C6792CA0"),
            };

            foreach (var c in cases) {
                var op = new MeshMiteredOffset {
                    Mesh = new DMesh3(c.mesh),
                    Mode = c.mode,
                    Distance = c.d,
                    MiterLimit = c.ml
                };
                Assert.True(op.Compute() && op.Status == MeshMiteredOffset.OffsetStatus.Success, $"{c.name}: {op.Status} {op.Error}");
                AssertCleanClosedValid(op.Result, c.name);
                Assert.Equal(c.expectedSha, MeshSha256(op.Result));
            }

            // Rotated box (built with Quaterniond.AxisAngleD / libm trig: verify clean solid & exact volume rather than OS-sensitive hash).
            var rotOp = new MeshMiteredOffset {
                Mesh = new DMesh3(rotBox),
                Mode = MeshMiteredOffset.OffsetModes.Outward,
                Distance = 0.1,
                MiterLimit = 1.5
            };
            Assert.True(rotOp.Compute() && rotOp.Status == MeshMiteredOffset.OffsetStatus.Success, rotOp.Error);
            AssertCleanClosedValid(rotOp.Result, "rotbox_out_ml15");
            double rotVol = MeshMeasurements.VolumeArea(rotOp.Result, rotOp.Result.TriangleIndices(), rotOp.Result.GetVertex).x;
            Assert.InRange(rotVol, 1.7279, 1.7280);
        }

        [Fact]
        public void OrdinaryInputs_CompoundShapes_PinnedBaselineHashes()
        {
            // Pinned SHA-256 hashes on non-convex compound shapes (kills the mutant that applies Outward cancellation
            // to Inward/DoubleSided): twin-box retains its #2114 (b058681f4) hash; box-cyl (asymmetric non-dyadic
            // cylinder coordinates) was re-pinned under #2214 exact per-axis work-frame origin; both again under V2 of lever S2
            // (#2326) and #2355 (zip_strip keeps unsplit outer triangle IDs: twinbox 124 triangles, boxcyl 178 -> 180 triangles
            // with vertices removed 860 -> 867; both clean and closed).
            DMesh3 twinBox = QuadBooleanScenarioShapes.Shape("twin-box");
            DMesh3 boxCyl = QuadBooleanScenarioShapes.Shape("box-cyl");

            var cases = new (string name, DMesh3 mesh, MeshMiteredOffset.OffsetModes mode, double d, double ml, string expectedSha)[] {
                ("twinbox_out_ml15", twinBox, MeshMiteredOffset.OffsetModes.Outward, 0.04, 1.5, "07F52CE097120D66"),
                ("boxcyl_out_ml15", boxCyl, MeshMiteredOffset.OffsetModes.Outward, 0.05, 1.5, "743F3AD4A9AFE7AD"),
            };

            foreach (var c in cases) {
                var op = new MeshMiteredOffset {
                    Mesh = new DMesh3(c.mesh),
                    Mode = c.mode,
                    Distance = c.d,
                    MiterLimit = c.ml
                };
                Assert.True(op.Compute() && op.Status == MeshMiteredOffset.OffsetStatus.Success, $"{c.name}: {op.Status} {op.Error}");
                AssertCleanClosedValid(op.Result, c.name);
                Assert.Equal(c.expectedSha, MeshSha256(op.Result));
            }

            // Non-convex Inward (general boolean path, bypasses ConvexInset): kills Inward-using-Outward-rule mutant.
            var boxCylIn = new MeshMiteredOffset {
                Mesh = new DMesh3(boxCyl),
                Mode = MeshMiteredOffset.OffsetModes.Inward,
                Distance = 0.04,
                MiterLimit = 1.5
            };
            Assert.True(boxCylIn.Compute() && boxCylIn.Status == MeshMiteredOffset.OffsetStatus.Success, boxCylIn.Error);
            AssertCleanClosedValid(boxCylIn.Result, "boxcyl_in_ml15");
            double volIn = MeshMeasurements.VolumeArea(boxCylIn.Result, boxCylIn.Result.TriangleIndices(), boxCylIn.Result.GetVertex).x;
            double volOrig = MeshMeasurements.VolumeArea(boxCyl, boxCyl.TriangleIndices(), boxCyl.GetVertex).x;
            Assert.True(volIn > 0.1 * volOrig && volIn < 0.85 * volOrig,
                $"non-convex Inward volume {volIn} must shrink strictly inside original {volOrig}");
        }

        [Theory]
        [InlineData(MeshMiteredOffset.OffsetModes.Outward, 0.05, 0, 8)]
        [InlineData(MeshMiteredOffset.OffsetModes.Inward, 0.04, 0, 8)]
        [InlineData(MeshMiteredOffset.OffsetModes.DoubleSided, 0.04, 0, 4)]
        [InlineData(MeshMiteredOffset.OffsetModes.DoubleSided, 0.04, 4, 8)]
        public void SimilarityAll_Wedge_BitIdenticalAtPowerOfTwo(MeshMiteredOffset.OffsetModes mode, double baseD, int startIdx, int endIdx)
        {
            DMesh3 baseWedge = QuadBooleanScenarioShapes.Shape("wedge");
            var refOp = new MeshMiteredOffset {
                Mesh = new DMesh3(baseWedge),
                Mode = mode,
                Distance = baseD,
                MiterLimit = 1.5
            };
            Assert.True(refOp.Compute() && refOp.Status == MeshMiteredOffset.OffsetStatus.Success, $"{mode} ref");
            AssertCleanClosedValid(refOp.Result, $"{mode} ref");
            double refVol = MeshMeasurements.VolumeArea(refOp.Result, refOp.Result.TriangleIndices(), refOp.Result.GetVertex).x;

            Similarity[] sims = Similarity.All().ToArray();
            int stop = Math.Min(endIdx, sims.Length);
            for (int si = startIdx; si < stop; ++si) {
                Similarity sim = sims[si];
                DMesh3 transformed = Invariance.Transformed(baseWedge, sim);
                var op = new MeshMiteredOffset {
                    Mesh = transformed,
                    Mode = mode,
                    Distance = baseD * sim.Scale,
                    MiterLimit = 1.5
                };
                Assert.True(op.Compute() && op.Status == MeshMiteredOffset.OffsetStatus.Success, $"{mode} {sim.Name}: {op.Status} {op.Error}");
                AssertCleanClosedValid(op.Result, $"{mode} {sim.Name}");

                double vol = MeshMeasurements.VolumeArea(op.Result, op.Result.TriangleIndices(), op.Result.GetVertex).x;
                double expectedVol = refVol * sim.Scale * sim.Scale * sim.Scale;
                Assert.True(Math.Abs(vol - expectedVol) <= 1e-4 * expectedVol,
                    $"{mode} {sim.Name}: volume {vol} vs expected {expectedVol}");

                if (sim.IsExact) {
                    Assert.Equal(refOp.Result.VertexCount, op.Result.VertexCount);
                    Assert.Equal(refOp.Result.TriangleCount, op.Result.TriangleCount);
                    Assert.Equal(
                        refOp.Result.TriangleIndices().Select(t => refOp.Result.GetTriangle(t)).ToArray(),
                        op.Result.TriangleIndices().Select(t => op.Result.GetTriangle(t)).ToArray());
                    foreach (int v in refOp.Result.VertexIndices())
                        Assert.Equal(refOp.Result.GetVertex(v), sim.Inverse(op.Result.GetVertex(v)));
                }
            }
        }

        [Fact]
        public void Reuse_SameInstanceAcrossModesAndMeshes_BitIdenticalToFresh()
        {
            DMesh3 wedge = QuadBooleanScenarioShapes.Shape("wedge");
            DMesh3 twinBox = QuadBooleanScenarioShapes.Shape("twin-box");

            var steps = new (string name, DMesh3 mesh, MeshMiteredOffset.OffsetModes mode, double d)[] {
                ("wedge_out", wedge, MeshMiteredOffset.OffsetModes.Outward, 0.05),
                ("wedge_in", wedge, MeshMiteredOffset.OffsetModes.Inward, 0.04),
                ("wedge_dbl", wedge, MeshMiteredOffset.OffsetModes.DoubleSided, 0.04),
                ("twinbox_out", twinBox, MeshMiteredOffset.OffsetModes.Outward, 0.04),
            };

            var reused = new MeshMiteredOffset { MiterLimit = 1.5 };
            foreach (var s in steps) {
                var fresh = new MeshMiteredOffset {
                    Mesh = new DMesh3(s.mesh),
                    Mode = s.mode,
                    Distance = s.d,
                    MiterLimit = 1.5
                };
                Assert.True(fresh.Compute() && fresh.Status == MeshMiteredOffset.OffsetStatus.Success, $"fresh {s.name}");

                reused.Mesh = new DMesh3(s.mesh);
                reused.Mode = s.mode;
                reused.Distance = s.d;
                Assert.True(reused.Compute() && reused.Status == MeshMiteredOffset.OffsetStatus.Success, $"reused {s.name}");
                AssertCleanClosedValid(reused.Result, $"reused {s.name}");
                AssertMeshesBitIdentical(fresh.Result, reused.Result, s.name);
            }
        }

        [Fact]
        public void PreCheckFallback_InsideOutAndSelfOverlappingInputs_TakeExistingPathUnchanged()
        {
            // 1. Inside-out component with positive total signed volume (large positive box + small disjoint reversed
            //    box, net volume +7 > 0 so it passes the early volume check and reaches the Outward pre-check):
            //    pre-check detects InsideOutCellsOfInput[0] > 0 and falls back to the two-mesh path, returning InsideOut.
            //    Kills the skip-pre-check mutant (which skips CountInsideOutCells on workMesh and returns Success).
            DMesh3 posBox = QuadBooleanScenarioShapes.Box(Vector3d.Zero, new Vector3d(2, 2, 2), 1);
            DMesh3 revBox = QuadBooleanScenarioShapes.Box(new Vector3d(4, 0, 0), new Vector3d(5, 1, 1), 1);
            revBox.ReverseOrientation();
            var mixedInsideOut = new DMesh3(posBox);
            MeshEditor.Append(mixedInsideOut, revBox);
            var opInsideOut = new MeshMiteredOffset {
                Mesh = mixedInsideOut,
                Mode = MeshMiteredOffset.OffsetModes.Outward,
                Distance = 0.1,
                MiterLimit = 1.5
            };
            Assert.False(opInsideOut.Compute());
            Assert.Equal(MeshMiteredOffset.OffsetStatus.InsideOut, opInsideOut.Status);

            // 2. Two overlapping positively-oriented boxes (winding == 2 in overlap): pre-check sees
            //    WindingOutsideZeroOneOfInput[0] == true and takes the existing self-overlap resolution path.
            DMesh3 a = QuadBooleanScenarioShapes.Box(Vector3d.Zero, Vector3d.One, 2);
            DMesh3 b = QuadBooleanScenarioShapes.Box(new Vector3d(0.5, 0, 0), new Vector3d(1.5, 1, 1), 2);
            var combined = new DMesh3(a);
            MeshEditor.Append(combined, b);
            var opOverlap = new MeshMiteredOffset {
                Mesh = combined,
                Mode = MeshMiteredOffset.OffsetModes.Outward,
                Distance = 0.1,
                MiterLimit = 4.0
            };
            Assert.True(opOverlap.Compute() && opOverlap.Status == MeshMiteredOffset.OffsetStatus.Success,
                $"overlapping boxes failed: {opOverlap.Status} {opOverlap.Error}");
            AssertCleanClosedValid(opOverlap.Result, "overlapping boxes Outward");
            // Union of [0,1]^3 and [0.5,1.5]x[0,1]^2 is [0,1.5]x[0,1]^2; outward +0.1 gives 1.7 x 1.2 x 1.2 = 2.448.
            double vol = MeshMeasurements.VolumeArea(opOverlap.Result, opOverlap.Result.TriangleIndices(), opOverlap.Result.GetVertex).x;
            Assert.InRange(vol, 2.447, 2.449);

            // 3. Self-intersecting closed workMesh with small MaxPieces: Outward pre-check respects MaxPieces
            //    and refuses cleanly with BudgetExceeded instead of triangulating unboundedly.
            var opBudget = new MeshMiteredOffset {
                Mesh = new DMesh3(combined),
                Mode = MeshMiteredOffset.OffsetModes.Outward,
                Distance = 0.1,
                MiterLimit = 1.5,
                MaxPieces = 50
            };
            Assert.False(opBudget.Compute());
            Assert.Equal(MeshMiteredOffset.OffsetStatus.BudgetExceeded, opBudget.Status);
        }

        [Fact]
        public void MaxPieces_DirectPreCheck_ResolvesInsideOutAndOverlapWithinBudget()
        {
            // Documented status improvement under MaxPieces (#2296 L2): the direct Outward pre-check avoids the
            // discarded two-mesh union, so inputs whose workMesh fits within MaxPieces return the true geometric
            // outcome instead of BudgetExceeded. Fails on master (both return BudgetExceeded there).
            // 1. posBox [0,2]^3 + reversed box [4,5]x[0,1]^2 (subdivisions 3), MaxPieces = 1000: InsideOut.
            DMesh3 posBox = QuadBooleanScenarioShapes.Box(Vector3d.Zero, new Vector3d(2, 2, 2), 3);
            DMesh3 revBox = QuadBooleanScenarioShapes.Box(new Vector3d(4, 0, 0), new Vector3d(5, 1, 1), 3);
            revBox.ReverseOrientation();
            var mixed = new DMesh3(posBox);
            MeshEditor.Append(mixed, revBox);
            var opInsideOut = new MeshMiteredOffset {
                Mesh = mixed,
                Mode = MeshMiteredOffset.OffsetModes.Outward,
                Distance = 0.1,
                MiterLimit = 1.5,
                MaxPieces = 1000
            };
            Assert.False(opInsideOut.Compute());
            Assert.Equal(MeshMiteredOffset.OffsetStatus.InsideOut, opInsideOut.Status);

            // 2. Two overlapping boxes (subdivisions 3, MiterLimit 1.5), MaxPieces = 2000: Success (44 triangles, bit-identical to unbudgeted).
            DMesh3 a = QuadBooleanScenarioShapes.Box(Vector3d.Zero, Vector3d.One, 3);
            DMesh3 b = QuadBooleanScenarioShapes.Box(new Vector3d(0.5, 0, 0), new Vector3d(1.5, 1, 1), 3);
            var overlap = new DMesh3(a);
            MeshEditor.Append(overlap, b);
            var unbudgeted = new MeshMiteredOffset {
                Mesh = new DMesh3(overlap),
                Mode = MeshMiteredOffset.OffsetModes.Outward,
                Distance = 0.1,
                MiterLimit = 1.5
            };
            Assert.True(unbudgeted.Compute() && unbudgeted.Status == MeshMiteredOffset.OffsetStatus.Success, unbudgeted.Error);
            var opOverlap = new MeshMiteredOffset {
                Mesh = overlap,
                Mode = MeshMiteredOffset.OffsetModes.Outward,
                Distance = 0.1,
                MiterLimit = 1.5,
                MaxPieces = 2000
            };
            Assert.True(opOverlap.Compute() && opOverlap.Status == MeshMiteredOffset.OffsetStatus.Success,
                $"budgeted overlap failed: {opOverlap.Status} {opOverlap.Error}");
            AssertCleanClosedValid(opOverlap.Result, "budgeted overlap Outward");
            Assert.Equal(44, opOverlap.Result.TriangleCount);
            AssertMeshesBitIdentical(unbudgeted.Result, opOverlap.Result, "budgeted overlap matches unbudgeted");
        }

        // Pinned SHA-256 hashes (originally recorded against b058681f4 for #2114, re-pinned under #2214 exact
        // per-axis work-frame origin, V2 of lever S2 #2326, and #2355 zip_strip keeping unsplit outer triangle IDs;
        // expected to change with any later legitimate change to the boolean output).
        [Theory, Trait("Category", "Nightly")]
        [InlineData(1030101, "BC9BB6CAB8D05A73")]
        [InlineData(1030113, "FF23882C6A8A8526")]
        public void Nightly_Seeds1030101And1030113_ReducedPiecesAndPinnedHashes(int seed, string expectedSha)
        {
            var rng = new Random(seed * 3571 + 19);
            DMesh3 mesh = MetamorphicGapHelpers.SeededSolid(seed, allowSlivers: false);
            double diag = MetamorphicGapHelpers.TriBounds(mesh).DiagonalLength;
            double d1 = (0.03 + 0.03 * rng.NextDouble()) * diag;

            var op = new MeshMiteredOffset {
                Mesh = new DMesh3(mesh),
                Mode = MeshMiteredOffset.OffsetModes.Outward,
                Distance = d1,
                MiterLimit = 1.5,
                MaxPieces = 600000
            };
            bool ok = op.Compute();

            Assert.True(ok && op.Status == MeshMiteredOffset.OffsetStatus.Success, $"seed {seed}: {op.Status} {op.Error}");
            Assert.True(op.BooleanPatches < 20000, $"seed {seed}: expected < 20000 patches, got {op.BooleanPatches}");
            AssertCleanClosedValid(op.Result, $"seed {seed}");
            Assert.Equal(expectedSha, MeshSha256(op.Result));
        }
    }
}
