#pragma warning disable G3EXP004, G3EXP007
using System;
using System.Collections.Generic;
using System.IO;
using System.Linq;
using System.Text;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntSeams202701
{
    /// <summary>
    /// Red tests for Part 1 of the 2027-01 seam bug hunt (changes since 2026-12-26).
    /// Each test targets one distinct root cause verified against origin/master
    /// (d7dd93a3a2258617ecbfea8c3a5ea481f67ca636), using ordinary finite inputs and
    /// independent expected values.
    /// </summary>
    public class Part1PostDec26Tests
    {
        // =====================================================================
        // Helpers (procedural ordinary meshes only)
        // =====================================================================

        static DMesh3 MakeBox(double x0, double y0, double z0, double x1, double y1, double z1, bool inward = false)
        {
            var mesh = new DMesh3();
            AppendBox(mesh, x0, y0, z0, x1, y1, z1, inward);
            return mesh;
        }

        static void AppendBox(DMesh3 mesh, double x0, double y0, double z0, double x1, double y1, double z1, bool inward = false)
        {
            int v0 = mesh.AppendVertex(new Vector3d(x0, y0, z0));
            int v1 = mesh.AppendVertex(new Vector3d(x1, y0, z0));
            int v2 = mesh.AppendVertex(new Vector3d(x1, y1, z0));
            int v3 = mesh.AppendVertex(new Vector3d(x0, y1, z0));
            int v4 = mesh.AppendVertex(new Vector3d(x0, y0, z1));
            int v5 = mesh.AppendVertex(new Vector3d(x1, y0, z1));
            int v6 = mesh.AppendVertex(new Vector3d(x1, y1, z1));
            int v7 = mesh.AppendVertex(new Vector3d(x0, y1, z1));

            int[,] tris = {
                { v0, v2, v1 }, { v0, v3, v2 }, // z = z0 (-Z)
                { v4, v5, v6 }, { v4, v6, v7 }, // z = z1 (+Z)
                { v0, v1, v5 }, { v0, v5, v4 }, // y = y0 (-Y)
                { v3, v7, v6 }, { v3, v6, v2 }, // y = y1 (+Y)
                { v0, v4, v7 }, { v0, v7, v3 }, // x = x0 (-X)
                { v1, v2, v6 }, { v1, v6, v5 }  // x = x1 (+X)
            };

            for (int i = 0; i < tris.GetLength(0); ++i) {
                if (inward)
                    mesh.AppendTriangle(tris[i, 0], tris[i, 2], tris[i, 1]);
                else
                    mesh.AppendTriangle(tris[i, 0], tris[i, 1], tris[i, 2]);
            }
        }

        // =====================================================================
        // P1-01 (S03): MeshTetrahedralization discards welded + OrientClosedShells
        // mesh before FindEnclosedCavities(Mesh), silently filling enclosed cavity
        // =====================================================================

        [Fact]
        public void P1_01_MeshTetrahedralization_EnclosedCavityWithOneFlippedFace_MustReturnCavityInput()
        {
            // Outer cube [0,10]^3 (outward, vol = 1000) + inner regular tetrahedron
            // inscribed in [2,8]^3 (vol = 6^3 / 3 = 72) with 3 inward faces (75% area)
            // and 1 flipped outward face (25% area < 1/3).
            DMesh3 mesh = MakeBox(0, 0, 0, 10, 10, 10, inward: false);
            int t0 = mesh.AppendVertex(new Vector3d(2, 2, 2));
            int t1 = mesh.AppendVertex(new Vector3d(8, 8, 2));
            int t2 = mesh.AppendVertex(new Vector3d(8, 2, 8));
            int t3 = mesh.AppendVertex(new Vector3d(2, 8, 8));
            // 3 inward faces (normals point toward centroid (5,5,5)):
            mesh.AppendTriangle(t0, t2, t1);
            mesh.AppendTriangle(t0, t1, t3);
            mesh.AppendTriangle(t0, t3, t2);
            // 1 flipped outward face (inward would be (t1, t2, t3)):
            mesh.AppendTriangle(t1, t3, t2);

            var tet = new MeshTetrahedralization(mesh) {
                MaxVolumeError = 0,
                RequireSameTopology = false
            };
            bool ok = tet.Compute();

            // Independent expectation: 3 of 4 faces (75% area) are inward inside the outward
            // cube, so OrientClosedShells repairs the shell to inward and Compute must refuse
            // with TetStatus.CavityInput rather than silently filling the cavity solid.
            Assert.False(ok);
            Assert.Equal(MeshTetrahedralization.TetStatus.CavityInput, tet.Status);
            Assert.Null(tet.Result);
        }

        // =====================================================================
        // P1-02 (S02): NonClosingBoundedStream rebasing breaks STL mid-file
        // refusal (stands_inside_stl) under ReadOptions.Limits
        // =====================================================================

        [Fact]
        public void P1_02_StandardMeshReader_MidFileAsciiStlWithLimits_MustRefuseWithFileParsingError()
        {
            DMesh3 cube = MakeBox(0, 0, 0, 1, 1, 1);
            var ms = new MemoryStream();
            var writeOpts = WriteOptions.Defaults;
            writeOpts.bWriteBinary = false;
            var wr = BoundedMeshIO.WriteMeshToStream(ms, ".stl", cube, writeOpts);
            Assert.Equal(IOCode.Ok, wr.code);

            string text = Encoding.ASCII.GetString(ms.ToArray());
            int afterFirstFacet = text.IndexOf("endfacet", StringComparison.Ordinal) + "endfacet".Length;
            Assert.True(afterFirstFacet > "endfacet".Length);
            while (afterFirstFacet < text.Length && (text[afterFirstFacet] == '\r' || text[afterFirstFacet] == '\n'))
                afterFirstFacet++;

            ms.Position = afterFirstFacet;

            var builder = new DMesh3Builder();
            var warnings = new List<string>();
            var reader = new StandardMeshReader() { MeshBuilder = builder };
            reader.warningEvent += (msg, _) => warnings.Add(msg);
            var opts = ReadOptions.Defaults;
            opts.Limits = new MeshReadLimits();

            IOReadResult res = reader.Read(ms, "stl", opts);

            // Independent expectation: stream stands after facet 1 of a 12-facet STL file
            // (not at a "solid" header); must be refused with FileParsingError, not read
            // silently as a truncated 11-triangle open mesh with IOCode.Ok and 0 warnings.
            Assert.Equal(IOCode.FileParsingError, res.code);
            Assert.Empty(builder.Meshes);
        }

        // =====================================================================
        // P1-03 (S04): BoundedMeshIO.ReadCore ignores stricter ReadOptions.Limits
        // MaxFileBytes while alreadyBounded suppresses inner checks
        // =====================================================================

        [Fact]
        public void P1_03_BoundedMeshIO_StricterReadOptionsMaxFileBytes_MustEnforceLimit()
        {
            // Binary STL of a 12-triangle cube is exactly 84 + 12 * 50 = 684 bytes.
            DMesh3 cube = MakeBox(0, 0, 0, 1, 1, 1);
            var ms = new MemoryStream();
            var writeOpts = WriteOptions.Defaults;
            writeOpts.bWriteBinary = true;
            var wr = BoundedMeshIO.WriteMeshToStream(ms, ".stl", cube, writeOpts);
            Assert.Equal(IOCode.Ok, wr.code);
            Assert.Equal(684, ms.Length);
            ms.Position = 0;

            var readOpts = ReadOptions.Defaults;
            readOpts.Limits = new MeshReadLimits { MaxFileBytes = 100 };
            var boundedOpts = new BoundedIOOptions { ReadOptions = readOpts };

            MeshReadDiagnostics diag = BoundedMeshIO.ReadMeshesWithDiagnostics(ms, ".stl", boundedOpts);

            // Independent expectation: 684 bytes > 100-byte MaxFileBytes cap -> must fail
            // with LimitExceeded == true, Ok == false, and 0 meshes.
            Assert.False(diag.Ok);
            Assert.True(diag.LimitExceeded);
            Assert.Equal(IOCode.FileParsingError, diag.Result.code);
            Assert.Empty(diag.Meshes);
        }

        // =====================================================================
        // P1-04 (S05): MeshAutoRepair KeepHollowSpaces + PostRepairCleanup flips
        // kept hollow shell (around == 2) back outward while reporting KeptHollowSpaces == 1
        // =====================================================================

        [Fact]
        public void P1_04_MeshAutoRepair_KeepHollowSpacesWithPostRepairCleanup_MustKeepInwardShell()
        {
            // Three disjoint concentric cubes:
            // B = [-10,10]^3 outward (vol +8000)
            // A = [-6,6]^3 outward (vol +1728)
            // H = [-3,3]^3 inward (vol -216; enclosed by 2 outward shells)
            DMesh3 mesh = MakeBox(-10, -10, -10, 10, 10, 10, inward: false);
            AppendBox(mesh, -6, -6, -6, 6, 6, 6, inward: false);
            AppendBox(mesh, -3, -3, -3, 3, 3, 3, inward: true);

            var repair = new MeshAutoRepair(mesh) { PostRepairCleanup = true };
            bool ok = repair.Apply();

            Assert.True(ok);
            Assert.Equal(1, repair.KeptHollowSpaces);

            // Independent expectation: if KeptHollowSpaces == 1, the repaired mesh must
            // actually contain 1 inward shell (signed volume -216).
            var comps = new MeshConnectedComponents(repair.Mesh);
            comps.FindConnectedT();
            int inwardShells = 0;
            for (int ci = 0; ci < comps.Count; ++ci) {
                double vol = MeshMeasurements.VolumeArea(repair.Mesh, comps[ci].Indices, repair.Mesh.GetVertex).x;
                if (vol < 0)
                    inwardShells++;
            }
            Assert.Equal(1, inwardShells);
        }

        // =====================================================================
        // P1-05 (S11): MeshRobustRepair WrapInput = SurfaceFilesAndFailures
        // bypasses NestingAmbiguous refusal and silently fills ambiguous shell
        // =====================================================================

        [Fact]
        public void P1_05_MeshRobustRepair_SurfaceFilesAndFailures_MustRefuseNestingAmbiguous()
        {
            // Two concentric outward cubes [-1,1]^3 (vol 8) and [-0.9,0.9]^3 (vol 5.832):
            // nonzero vol = 8, parity vol = 2.168, IoU = 2.168 / 8 = 0.271 < 0.5 -> NestingAmbiguous.
            DMesh3 mesh = MakeBox(-1, -1, -1, 1, 1, 1, inward: false);
            AppendBox(mesh, -0.9, -0.9, -0.9, 0.9, 0.9, 0.9, inward: false);

            var repair = new MeshRobustRepair(mesh) {
                WrapInput = MeshRobustRepair.InputWraps.SurfaceFilesAndFailures
            };
            bool ok = repair.Apply();

            // Independent expectation: documented as "Still refused: a file with a closed
            // shell inside a closed shell, both outward, where it makes a large part of the
            // whole solid whether that is a hollow body or two bodies (NestingAmbiguous)."
            Assert.False(ok);
            Assert.Contains("NestingAmbiguous", repair.ResultReason ?? "");
        }

        // =====================================================================
        // P1-06 (S24): SolidBooleanPipeline.FilledHollows.sameResult omits caller
        // options (MinThickness, ThinInputs, DoubledPartsMode, InputGrid, UncutSide,
        // ConfigureBoolean), silently dropping InputsWithFilledHollows &
        // RepairVolumeNotConfirmed despite 12.8% filled-hollow volume error
        // =====================================================================

        [Fact]
        public void P1_06_SolidBooleanPipeline_FilledHollowsSameResult_MustHonorMinThicknessAndThinInputs()
        {
            // Inputs[0] (A): outer cube [0,10]^3 stored twice outward (24 tris on separate vertices)
            // + inner cavity [1,9]x[1,9]x[4,6] stored once inward (12 tris).
            // As given: winding in cavity is 2 - 1 = 1 -> solid [0,10]^3 (vol = 1000, thickness 2.69 >= 2.0).
            // Deduplicated (once): hollow cube (vol = 1000 - 8*8*2 = 872, thickness 2.20 >= 2.0).
            DMesh3 meshA = MakeBox(0, 0, 0, 10, 10, 10, inward: false);
            AppendBox(meshA, 0, 0, 0, 10, 10, 10, inward: false);
            AppendBox(meshA, 1, 1, 4, 9, 9, 6, inward: true);

            // Inputs[1] (B): box [0.5,9.5]x[0.5,9.5]x[3.5,6.5] covering the cavity.
            // Vol = 9*9*3 = 243, Area = 2*(81 + 27 + 27) = 270 -> thickness 2*V/A = 1.8 < 2.0 (thin).
            DMesh3 meshB = MakeBox(0.5, 0.5, 3.5, 9.5, 9.5, 6.5, inward: false);

            var pipe = new SolidBooleanPipeline(meshA, meshB, ExactMeshBoolean.Operations.Union) {
                MinThickness = 2.0,
                ThinInputs = SolidBooleanPipeline.ThinInputModes.TreatAsEmpty
            };
            bool ok = pipe.Compute();

            Assert.True(ok);
            Assert.Equal(SolidBooleanPipeline.PipelineStatus.Success, pipe.Status);
            // Independent expectation: B is treated as empty (thickness 1.8 < 2.0), so the
            // actual operation produces vol = 1000 as given vs vol = 872 with each triangle
            // stored once (12.8% difference). InputsWithFilledHollows must contain 0 and
            // RepairVolumeNotConfirmed must be true.
            Assert.Contains(0, pipe.Report.InputsWithFilledHollows);
            Assert.True(pipe.Report.RepairVolumeNotConfirmed);
        }

        // =====================================================================
        // P1-07 (S15): ExactMeshMinkowskiSum.retry_with_single_patches omits
        // TurnInsideOutParts = false, silently turning inverted part on retry
        // =====================================================================

        [Fact]
        public void P1_07_ExactMeshMinkowskiSum_TurnInsideOutPartsFalse_MustNotTurnOnRetry()
        {
            double s = 1.0 / 4096.0;
            DMesh3 meshA = MakeBox(0, 0, 0, 2, 2, 2, inward: false);
            AppendBox(meshA, 400, 0, 0, 401 + s, 1 + s, 1 + s, inward: true);
            DMesh3 meshB = MakeBox(0, 0, 0, 1, 1, 1, inward: false);

            var op = new ExactMeshMinkowskiSum(meshA, meshB) {
                TurnInsideOutParts = false,
                StrictRounding = true
            };
            bool ok = op.Compute();

            // Independent expectation: with TurnInsideOutParts = false, the inward box
            // [400, 401+s]x[0, 1+s]^2 swept by [0,1]^3 produces an interior hollow cavity
            // of side s = 1/4096, so Compute must fail (InconsistentOrientation or
            // RoundingNotClean), never silently turn the box solid and return Success.
            Assert.False(ok);
            Assert.NotEqual(ExactMeshMinkowskiSum.MinkowskiStatus.Success, op.Status);
        }

        // =====================================================================
        // P1-08 (S07): MeshAttributeBaker PBR baking MetallicRoughness without
        // BaseColor skips invisible Mask cutout check -> 0 uncertain, wrong values
        // =====================================================================

        [Fact]
        public void P1_08_MeshAttributeBaker_MetallicRoughnessOnly_MustNotBakeInvisibleMaskCutoutAsCertain()
        {
            // HighPoly: opaque quad at z = 0 (Roughness=0.9, Metallic=0.0) + invisible
            // Mask decal at z = 0.005 (Alpha=0 < Cutoff=0.5, Roughness=0.1, Metallic=1.0).
            var high = new DMesh3(MeshComponents.VertexUVs);
            int a0 = high.AppendVertex(new NewVertexInfo(new Vector3d(0, 0, 0)) { bHaveUV = true, uv = new Vector2f(0, 0) });
            int a1 = high.AppendVertex(new NewVertexInfo(new Vector3d(1, 0, 0)) { bHaveUV = true, uv = new Vector2f(1, 0) });
            int a2 = high.AppendVertex(new NewVertexInfo(new Vector3d(1, 1, 0)) { bHaveUV = true, uv = new Vector2f(1, 1) });
            int a3 = high.AppendVertex(new NewVertexInfo(new Vector3d(0, 1, 0)) { bHaveUV = true, uv = new Vector2f(0, 1) });
            int t0 = high.AppendTriangle(a0, a1, a2);
            int t1 = high.AppendTriangle(a0, a2, a3);

            int b0 = high.AppendVertex(new NewVertexInfo(new Vector3d(0, 0, 0.005)) { bHaveUV = true, uv = new Vector2f(0, 0) });
            int b1 = high.AppendVertex(new NewVertexInfo(new Vector3d(1, 0, 0.005)) { bHaveUV = true, uv = new Vector2f(1, 0) });
            int b2 = high.AppendVertex(new NewVertexInfo(new Vector3d(1, 1, 0.005)) { bHaveUV = true, uv = new Vector2f(1, 1) });
            int b3 = high.AppendVertex(new NewVertexInfo(new Vector3d(0, 1, 0.005)) { bHaveUV = true, uv = new Vector2f(0, 1) });
            int t2 = high.AppendTriangle(b0, b1, b2);
            int t3 = high.AppendTriangle(b0, b2, b3);

            int[] triMats = new int[high.MaxTriangleID];
            triMats[t0] = 0;
            triMats[t1] = 0;
            triMats[t2] = 1;
            triMats[t3] = 1;

            var opaqueMat = new BakeMaterial {
                AlphaMode = PbrAlphaMode.Opaque,
                BaseColorFactor = new Vector4f(1, 1, 1, 1),
                RoughnessFactor = 0.9f,
                MetallicFactor = 0.0f
            };
            var invisibleCutoutMat = new BakeMaterial {
                AlphaMode = PbrAlphaMode.Mask,
                AlphaCutoff = 0.5f,
                BaseColorFactor = new Vector4f(0, 0, 0, 0),
                RoughnessFactor = 0.1f,
                MetallicFactor = 1.0f
            };

            // LowPoly at z = 0.005 (coplanar with the invisible cutout above the visible surface):
            var low = new DMesh3(MeshComponents.VertexUVs);
            int l0 = low.AppendVertex(new NewVertexInfo(new Vector3d(0, 0, 0.005)) { bHaveUV = true, uv = new Vector2f(0, 0) });
            int l1 = low.AppendVertex(new NewVertexInfo(new Vector3d(1, 0, 0.005)) { bHaveUV = true, uv = new Vector2f(1, 0) });
            int l2 = low.AppendVertex(new NewVertexInfo(new Vector3d(1, 1, 0.005)) { bHaveUV = true, uv = new Vector2f(1, 1) });
            int l3 = low.AppendVertex(new NewVertexInfo(new Vector3d(0, 1, 0.005)) { bHaveUV = true, uv = new Vector2f(0, 1) });
            low.AppendTriangle(l0, l1, l2);
            low.AppendTriangle(l0, l2, l3);

            var baker = new MeshAttributeBaker {
                HighPoly = high,
                LowPoly = low,
                Width = 16,
                Height = 16,
                DilationPixels = 0,
                Channels = BakeChannels.MetallicRoughness,
                SourceMaterials = new[] { opaqueMat, invisibleCutoutMat },
                HighPolyTriangleMaterialIds = triMats
            };
            bool ok = baker.Compute();
            Assert.True(ok);
            Assert.Equal(MeshAttributeBakerStatus.Success, baker.Status);

            // Independent expectation: the closest surface is an alpha=0 Mask cutout (invisible),
            // so the baked material must come from the visible opaque layer (roughness 0.9,
            // metallic 0.0) and never silently certify the invisible decal (0.1, 1.0) with 0 uncertainty.
            int centerIdx = (8 * 16 + 8) * 2;
            Assert.True(
                Math.Abs(baker.MetallicRoughness[centerIdx] - 0.9f) < 1e-3f &&
                Math.Abs(baker.MetallicRoughness[centerIdx + 1] - 0.0f) < 1e-3f,
                $"Expected visible opaque layer (0.9, 0.0), got ({baker.MetallicRoughness[centerIdx]}, {baker.MetallicRoughness[centerIdx + 1]}) with Covered={baker.CoveredTexelCount}, Uncertain={baker.UncertainTexelCount}.");
        }

        // =====================================================================
        // P1-09 (S01): QuadRemesher.TryCreaseAlignedCopyClean turns InvalidInput
        // (CreaseAngleDegrees outside [0, 180]) into QuadRemeshStatus.Success
        // =====================================================================

        [Fact]
        public void P1_09_QuadRemesher_InvalidCreaseAngleDegrees_MustReturnInvalidInput()
        {
            DMesh3 cube = MakeBox(0, 0, 0, 1, 1, 1);
            var qr = new QuadRemesher(cube) {
                TargetEdgeLength = 0.25,
                CreaseAngleDegrees = -10.0
            };
            QuadRemeshStatus status = qr.Compute();

            // Independent expectation: -10 is outside [0, 180] -> must fail with InvalidInput
            // and Result == null, not silently succeed with a 45-degree crease fallback.
            Assert.Equal(QuadRemeshStatus.InvalidInput, status);
            Assert.Equal(QuadRemeshStatus.InvalidInput, qr.Status);
            Assert.Null(qr.Result);
        }

        // =====================================================================
        // P1-10 (S16): SolidOps.Simplify explicit opt-out PreventSelfIntersections = false
        // is silently defeated by Reducer.CheckSelfIntersections = true
        // =====================================================================

        [Fact]
        public void P1_10_SolidOpsSimplify_PreventSelfIntersectionsFalse_MustAllowCollapseWithinMaxDeviation()
        {
            // Clean closed 18-tri solid:
            // Box [0,2]x[0,2]x[0,1] with top face dimpled inward at (1,1,0.96) (14 tris)
            // + irreducible tetrahedron hovering at z in [0.97, 1.5] (4 tris, gap >= 0.006).
            var mesh = new DMesh3();
            int b0 = mesh.AppendVertex(new Vector3d(0, 0, 0));
            int b1 = mesh.AppendVertex(new Vector3d(2, 0, 0));
            int b2 = mesh.AppendVertex(new Vector3d(2, 2, 0));
            int b3 = mesh.AppendVertex(new Vector3d(0, 2, 0));
            int t0 = mesh.AppendVertex(new Vector3d(0, 0, 1));
            int t1 = mesh.AppendVertex(new Vector3d(2, 0, 1));
            int t2 = mesh.AppendVertex(new Vector3d(2, 2, 1));
            int t3 = mesh.AppendVertex(new Vector3d(0, 2, 1));
            int dimple = mesh.AppendVertex(new Vector3d(1, 1, 0.96));

            mesh.AppendTriangle(b0, b2, b1);
            mesh.AppendTriangle(b0, b3, b2);
            mesh.AppendTriangle(b0, b1, t1);
            mesh.AppendTriangle(b0, t1, t0);
            mesh.AppendTriangle(b1, b2, t2);
            mesh.AppendTriangle(b1, t2, t1);
            mesh.AppendTriangle(b2, b3, t3);
            mesh.AppendTriangle(b2, t3, t2);
            mesh.AppendTriangle(b3, b0, t0);
            mesh.AppendTriangle(b3, t0, t3);
            // Dimpled top face (+Z):
            mesh.AppendTriangle(t0, t1, dimple);
            mesh.AppendTriangle(t1, t2, dimple);
            mesh.AppendTriangle(t2, t3, dimple);
            mesh.AppendTriangle(t3, t0, dimple);

            // Disjoint irreducible tetrahedron above dimple (apex at (1, 1, 0.97)):
            int p0 = mesh.AppendVertex(new Vector3d(1.0, 1.0, 0.97));
            int p1 = mesh.AppendVertex(new Vector3d(0.9, 0.9, 1.5));
            int p2 = mesh.AppendVertex(new Vector3d(1.1, 0.9, 1.5));
            int p3 = mesh.AppendVertex(new Vector3d(1.0, 1.1, 1.5));
            // Outward orientation (top face +Z, side faces outward):
            mesh.AppendTriangle(p1, p2, p3);
            mesh.AppendTriangle(p0, p2, p1);
            mesh.AppendTriangle(p0, p3, p2);
            mesh.AppendTriangle(p0, p1, p3);

            var res = SolidOps.Simplify(mesh, new SolidSimplifyFacadeOptions {
                MaxDeviation = 0.05,
                PreventSelfIntersections = false,
                VerifyClean = false
            });

            Assert.Equal(GeometryStatus.Success, res.Status);
            Assert.NotNull(res.Value);
            // Independent expectation: collapsing a dimple edge moves z by <= 0.0267 < 0.05
            // and reduces 18 -> 16 tris; only self-intersection prevention blocks it, and
            // PreventSelfIntersections = false explicitly opted out.
            Assert.True(res.Value.TriangleCount < 18,
                $"Expected dimple collapse (< 18 tris) with PreventSelfIntersections=false, got {res.Value.TriangleCount} tris (Warnings={res.Warnings.Count}).");
        }
    }
}
