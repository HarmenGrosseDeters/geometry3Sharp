using System;
using System.Collections.Generic;
using System.IO;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntSeams202701
{
    /// <summary>
    /// Red tests for Part 2 of the 2027-01 seam bug hunt ("Do operations fit together?").
    /// Each test targets one distinct adversarially verified chaining cause on origin/master
    /// (d7dd93a3a2258617ecbfea8c3a5ea481f67ca636), using ordinary finite inputs and
    /// independent expected values.
    /// </summary>
    public class Part2ChainingTests
    {
        // =====================================================================
        // Helpers (procedural ordinary meshes only)
        // =====================================================================

        static DMesh3 MakeBox(double x0, double y0, double z0, double x1, double y1, double z1, bool inward = false, bool wantNormals = false)
        {
            var mesh = wantNormals ? new DMesh3(MeshComponents.VertexNormals) : new DMesh3(MeshComponents.None);
            AppendBox(mesh, x0, y0, z0, x1, y1, z1, inward);
            if (wantNormals)
                MeshNormals.QuickCompute(mesh);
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

        sealed class FuncIndexMap : IIndexMap
        {
            readonly Func<int, int> map;
            public FuncIndexMap(Func<int, int> map) { this.map = map; }
            public int this[int i] => map(i);
        }

        // =====================================================================
        // P2-01 (2D-4): ThreeMFWriter (beam lattice) -> StandardMeshReader.ReadMergedMesh
        // -> MeshAlphaWrap leaks isolated beam nodes into DMesh3 and wraps them
        // =====================================================================

        [Fact]
        public void P2_01_ThreeMFBeamLattice_ReadMergedMeshAndAlphaWrap_MustNotLeakUntessellatedBeamNodes()
        {
            DMesh3 enclosure = MakeBox(0, 0, 0, 2, 2, 2);
            var lattice = new BeamLattice3(
                new[] { new Vector3d(6, 0, 0), new Vector3d(10, 0, 0) },
                new[] { new BeamLatticeBeam(0, 1, 0.15, 0.15) });

            var writeMeshes = new List<WriteMesh> {
                new WriteMesh(enclosure, "enclosure"),
                new WriteMesh(null, "strut")
            };
            var ext = new ThreeMFWriteExtensions {
                MeshExtensions = new List<ThreeMFMeshWriteExtensions> {
                    null,
                    new ThreeMFMeshWriteExtensions { BeamLattice = lattice }
                }
            };

            var ms = new MemoryStream();
            IOWriteResult wr = new ThreeMFWriter().Write(ms, writeMeshes, null, WriteOptions.Defaults, ext);
            Assert.Equal(IOCode.Ok, wr.code);
            ms.Position = 0;

            DMesh3 merged = StandardMeshReader.ReadMergedMesh(ms, "3mf");
            Assert.NotNull(merged);

            var wrap = new MeshAlphaWrap(merged) { Alpha = 0.2, Offset = 0.02 };
            Assert.True(wrap.Compute());

            // Independent expectation: with default TessellateBeamLattices = false, the beam
            // lattice stays only in Extensions ("which is not in the mesh"), so the merged mesh
            // must hold only the [0,2]^3 enclosure (8 vertices, Max.x == 2.0) and MeshAlphaWrap
            // must produce 1 shell around [0,2]^3 (Max.x <= 2.2), never phantom spheres at x = 6, 10.
            Assert.Equal(8, merged.VertexCount);
            Assert.True(merged.CachedBounds.Max.x <= 2.0 + 1e-9,
                $"Expected merged Max.x <= 2.0, got {merged.CachedBounds.Max.x}");
            Assert.True(wrap.Result.CachedBounds.Max.x <= 2.2,
                $"Expected wrap Max.x <= 2.2 around enclosure only, got {wrap.Result.CachedBounds.Max.x}");
        }

        // =====================================================================
        // P2-02 (2D-1): GLTFWriter (multi-material closed attribute-free cube)
        // -> StandardMeshReader.ReadMeshes -> SolidPlaneCut silently opens seams
        // =====================================================================

        [Fact]
        public void P2_02_GLTFMultiMaterialClosedCube_RoundTripIntoSolidPlaneCut_MustStayClosedWithEightVertices()
        {
            // Closed 8-vertex, 12-triangle unit cube with NO normals, NO UVs, NO vertex colors,
            // and 2 untextured PbrMaterials (6 triangles each).
            DMesh3 cube = MakeBox(0, 0, 0, 1, 1, 1, inward: false, wantNormals: false);
            Assert.Equal(8, cube.VertexCount);
            Assert.True(cube.IsClosed());

            var mat0 = new PbrMaterial { BaseColorFactor = new Vector4f(1, 0, 0, 1) };
            var mat1 = new PbrMaterial { BaseColorFactor = new Vector4f(0, 0, 1, 1) };
            var wm = new WriteMesh(cube, "cube") {
                Materials = new List<GenericMaterial> { mat0, mat1 },
                TriToMaterialMap = new FuncIndexMap(tid => tid < 6 ? 0 : 1)
            };

            var ms = new MemoryStream();
            var wopts = WriteOptions.Defaults;
            wopts.bWriteMaterials = true;
            IOWriteResult wr = new GLTFWriter().WriteGLB(ms, new List<WriteMesh> { wm }, wopts);
            Assert.Equal(IOCode.Ok, wr.code);
            ms.Position = 0;

            var warnings = new List<string>();
            List<DMesh3> meshes = StandardMeshReader.ReadMeshes(ms, "glb", (msg, _) => warnings.Add(msg));
            Assert.Single(meshes);
            DMesh3 loaded = meshes[0];

            // Independent expectation: GLTFWriter wrote ONE shared 8-vertex POSITION accessor and
            // 12 triangles partitioning a closed cube, with zero attribute splits. Round-tripped
            // mesh must keep 8 vertices, remain closed, and be accepted by SolidPlaneCut.
            Assert.Equal(8, loaded.VertexCount);
            Assert.True(loaded.IsClosed(),
                $"Expected closed cube after GLB round-trip, got VertexCount={loaded.VertexCount}, IsClosed={loaded.IsClosed()}, Warnings={warnings.Count}");

            var cut = new SolidPlaneCut(loaded, new Vector3d(0.5, 0, 0), Vector3d.AxisX);
            Assert.True(cut.Compute());
        }

        // =====================================================================
        // P2-03 (2A-2): MeshRobustRepair -> MeshTetrahedralization (KeepInputSurface)
        // TetMeshFidelity.compare_topology drops nested cavity on 3-shell solid
        // =====================================================================

        [Fact]
        public void P2_03_MeshRobustRepairToTetKeepInputSurface_ThreeShellNonzeroSolid_MustSucceedWithSameTopology()
        {
            // Disjoint 3-shell solid (exact nonzero solid = [0,10]^3 \ (1,4)x(2,8)^2, vol = 892,
            // 2 boundary shells, Euler = 4):
            DMesh3 mesh = MakeBox(0, 0, 0, 10, 10, 10, inward: false);
            AppendBox(mesh, 1, 2, 2, 4, 8, 8, inward: true);   // cavity (-108)
            AppendBox(mesh, 6, 4, 4, 8, 6, 6, inward: false);  // redundant outward (+8)

            var repair = new MeshRobustRepair(mesh);
            Assert.True(repair.Apply());
            Assert.Equal("", MeshRobustRepair.NotCleanReason(repair.Mesh, true));

            var tet = new MeshTetrahedralization(repair.Mesh) {
                KeepInputSurface = true
            };
            bool ok = tet.Compute();

            // Independent expectation: MeshRobustRepair returned a clean 3-shell nonzero solid
            // whose exact boundary has 2 shells (outer + cavity, vol 892). KeepInputSurface must
            // accept the exact tet mesh with Topology == Same rather than failing InputNotFollowed.
            Assert.True(ok, $"Expected Success, got Status={tet.Status}, Error={tet.Error}, Topology={tet.Fidelity?.Topology}");
            Assert.Equal(MeshTetrahedralization.TetStatus.Success, tet.Status);
            Assert.Equal(TetMeshFidelity.TopologyResult.Same, tet.Fidelity.Topology);
        }

        // =====================================================================
        // P2-04 (2C-B): SmoothedHoleFill -> MeshAttributeBaker leaves inverted
        // (0,+1,0) & zero (0,0,0) normals on -Y hole, baking AO = 0.0 (black)
        // =====================================================================

        [Fact]
        public void P2_04_SmoothedHoleFillToAttributeBaker_BottomFaceHole_MustProduceOutwardNormalsAndOpenAO()
        {
            // Subdivided unit cube [0,1]^3 with outward unit normals (exact (0,-1,0) on y = 0):
            var gen = new GridBox3Generator {
                Box = new Box3d(new Vector3d(0.5, 0.5, 0.5), new Vector3d(0.5, 0.5, 0.5)),
                EdgeVertices = 7
            };
            DMesh3 high = gen.Generate().MakeDMesh();
            Assert.True(high.HasVertexNormals);

            // Delete interior 4x4 quads [1/6, 5/6] x {0} x [1/6, 5/6] on bottom face y = 0:
            var toRemove = new List<int>();
            foreach (int tid in high.TriangleIndices()) {
                Vector3d c = high.GetTriCentroid(tid);
                if (Math.Abs(c.y) < 1e-6 && c.x > 1.0 / 6.0 && c.x < 5.0 / 6.0 && c.z > 1.0 / 6.0 && c.z < 5.0 / 6.0)
                    toRemove.Add(tid);
            }
            Assert.Equal(32, toRemove.Count);
            foreach (int tid in toRemove)
                high.RemoveTriangle(tid);

            var loops = new MeshBoundaryLoops(high);
            Assert.Equal(1, loops.Count);

            var filler = new SmoothedHoleFill(high, loops[0]);
            Assert.True(filler.Apply());
            Assert.False(filler.SmoothingFailed);
            Assert.True(high.IsClosed());

            // UV-mapped low-poly quad on y = 0 facing outward -Y:
            var low = new DMesh3(MeshComponents.VertexNormals | MeshComponents.VertexUVs);
            int l0 = low.AppendVertex(new NewVertexInfo(new Vector3d(0, 0, 0)) { bHaveN = true, n = -Vector3f.AxisY, bHaveUV = true, uv = new Vector2f(0, 0) });
            int l1 = low.AppendVertex(new NewVertexInfo(new Vector3d(1, 0, 0)) { bHaveN = true, n = -Vector3f.AxisY, bHaveUV = true, uv = new Vector2f(1, 0) });
            int l2 = low.AppendVertex(new NewVertexInfo(new Vector3d(1, 0, 1)) { bHaveN = true, n = -Vector3f.AxisY, bHaveUV = true, uv = new Vector2f(1, 1) });
            int l3 = low.AppendVertex(new NewVertexInfo(new Vector3d(0, 0, 1)) { bHaveN = true, n = -Vector3f.AxisY, bHaveUV = true, uv = new Vector2f(0, 1) });
            low.AppendTriangle(l0, l1, l2);
            low.AppendTriangle(l0, l2, l3);

            var baker = new MeshAttributeBaker {
                HighPoly = high,
                LowPoly = low,
                Width = 16,
                Height = 16,
                DilationPixels = 0,
                AoMaxDistance = 1.5,
                Channels = BakeChannels.ObjectSpaceNormal | BakeChannels.AmbientOcclusion
            };
            Assert.True(baker.Compute());
            Assert.Equal(MeshAttributeBakerStatus.Success, baker.Status);

            // Independent expectation: unobstructed exterior y = 0 face of convex [0,1]^3 has
            // outward normal (0, -1, 0) and AmbientOcclusion == 1.0 everywhere on the face.
            int px = 8 * 16 + 8;
            float ny = baker.ObjectSpaceNormals[px * 3 + 1];
            float ao = baker.AmbientOcclusion[px];
            Assert.True(ny < -0.9f && ao > 0.9f,
                $"Expected outward normal (0,-1,0) and open AO=1.0 on filled bottom face, got normal.y={ny}, AO={ao}");
        }

        // =====================================================================
        // P2-05 (2C-C): PlanarHoleFiller -> MeshAttributeBaker leaves hardcoded
        // (0,-1,0) normals on +X face, baking exact AO = 0.0 at default options
        // =====================================================================

        [Fact]
        public void P2_05_PlanarHoleFillerToAttributeBaker_PlusXFace_MustProducePlusXNormalsAndOpenAO()
        {
            var gen = new TrivialBox3Generator {
                Box = new Box3d(new Vector3d(0.5, 0.5, 0.5), new Vector3d(0.5, 0.5, 0.5)),
                NoSharedVertices = false
            };
            DMesh3 high = gen.Generate().MakeDMesh();
            Assert.True(high.HasVertexNormals);

            // Delete the +X face (x == 1, outward normal (+1, 0, 0)):
            var toRemove = new List<int>();
            foreach (int tid in high.TriangleIndices()) {
                if (high.GetTriCentroid(tid).x > 0.99)
                    toRemove.Add(tid);
            }
            Assert.Equal(2, toRemove.Count);
            foreach (int tid in toRemove)
                high.RemoveTriangle(tid);

            var loops = new MeshBoundaryLoops(high);
            Assert.Equal(1, loops.Count);

            var filler = new PlanarHoleFiller(high) { FillTargetEdgeLen = 0.25 };
            filler.SetPlane(new Vector3d(1, 0.5, 0.5), Vector3d.AxisX);
            filler.AddFillLoop(loops[0]);
            Assert.True(filler.Fill());
            Assert.True(high.IsClosed());

            // UV-mapped low-poly quad on x = 1 facing outward +X:
            var low = new DMesh3(MeshComponents.VertexNormals | MeshComponents.VertexUVs);
            int l0 = low.AppendVertex(new NewVertexInfo(new Vector3d(1, 0, 0)) { bHaveN = true, n = Vector3f.AxisX, bHaveUV = true, uv = new Vector2f(0, 0) });
            int l1 = low.AppendVertex(new NewVertexInfo(new Vector3d(1, 1, 0)) { bHaveN = true, n = Vector3f.AxisX, bHaveUV = true, uv = new Vector2f(1, 0) });
            int l2 = low.AppendVertex(new NewVertexInfo(new Vector3d(1, 1, 1)) { bHaveN = true, n = Vector3f.AxisX, bHaveUV = true, uv = new Vector2f(1, 1) });
            int l3 = low.AppendVertex(new NewVertexInfo(new Vector3d(1, 0, 1)) { bHaveN = true, n = Vector3f.AxisX, bHaveUV = true, uv = new Vector2f(0, 1) });
            low.AppendTriangle(l0, l1, l2);
            low.AppendTriangle(l0, l2, l3);

            var baker = new MeshAttributeBaker {
                HighPoly = high,
                LowPoly = low,
                Width = 16,
                Height = 16,
                DilationPixels = 0,
                Channels = BakeChannels.ObjectSpaceNormal | BakeChannels.AmbientOcclusion
            };
            Assert.True(baker.Compute());
            Assert.Equal(MeshAttributeBakerStatus.Success, baker.Status);

            // Independent expectation: unobstructed exterior +X face of convex [0,1]^3 has
            // outward normal (+1, 0, 0) and AmbientOcclusion == 1.0 (all default bake options).
            int px = 8 * 16 + 8;
            float nx = baker.ObjectSpaceNormals[px * 3 + 0];
            float ny = baker.ObjectSpaceNormals[px * 3 + 1];
            float ao = baker.AmbientOcclusion[px];
            Assert.True(nx > 0.9f && ao > 0.9f,
                $"Expected outward normal (+1,0,0) and open AO=1.0 on filled +X face, got normal=({nx},{ny},...), AO={ao}");
        }

        // =====================================================================
        // P2-06 (2B-3): SolidOps.PlaneCut / SolidOps.Offset ReadOneSide = true
        // unconditionally blocked by CloneAndValidateSolid on doubled-face solids
        // =====================================================================

        [Fact]
        public void P2_06_SolidOpsPlaneCut_DoubledFaceBoxWithReadOneSide_MustSucceedWithHalfVolume()
        {
            // Closed [0,2]^3 stored with both sides of every triangle (16 verts, 24 tris):
            DMesh3 doubledBox = MakeBox(0, 0, 0, 2, 2, 2, inward: false);
            AppendBox(doubledBox, 0, 0, 0, 2, 2, 2, inward: true);

            // Direct SolidPlaneCut succeeds on the exact same doubled-face input:
            var direct = new SolidPlaneCut(doubledBox, new Vector3d(1, 0, 0), Vector3d.AxisX) { ReadOneSide = true };
            Assert.True(direct.Compute());

            GeometryResult<DMesh3> res = SolidOps.PlaneCut(
                doubledBox,
                new Vector3d(1, 0, 0),
                Vector3d.AxisX,
                new SolidPlaneCutFacadeOptions { ReadOneSide = true });

            // Independent expectation: cutting [0,2]^3 by x <= 1 yields [0,1]x[0,2]x[0,2]
            // (exact volume 4.0) with ReadOneSide = true, matching SolidPlaneCut.
            Assert.True(res.IsSuccess, $"Expected SuccessWithWarnings with ReadOneSide=true, got Status={res.Status}, Error={res.Error}");
            Assert.NotNull(res.Value);
            double vol = MeshMeasurements.VolumeArea(res.Value, res.Value.TriangleIndices(), res.Value.GetVertex).x;
            Assert.InRange(vol, 4.0 - 1e-4, 4.0 + 1e-4);
        }

        // =====================================================================
        // P2-07 (2B-5a): SolidOps.Difference (hollow solid) -> MeshTetrahedralization
        // with SurfaceTolerance > 0 jumps to AlphaWrap and refuses CavityInput
        // =====================================================================

        [Fact]
        public void P2_07_HollowSolidToTetrahedralization_SurfaceToleranceFallback_MustNotRegressToCavityInput()
        {
            // Clean closed hollow cube [0,4]^3 \ [1,3]^3 (24 tris, exact volume 64 - 8 = 56):
            GeometryResult<DMesh3> diff = SolidOps.Difference(MakeBox(0, 0, 0, 4, 4, 4), MakeBox(1, 1, 1, 3, 3, 3));
            Assert.True(diff.IsSuccess);
            DMesh3 hollow = diff.Value;

            // Baseline without SurfaceTolerance (SurfaceTolerance = 0) succeeds via envelope path:
            var baseTet = new MeshTetrahedralization(hollow) {
                SurfaceTolerance = 0
            };
            Assert.True(baseTet.Compute());
            Assert.Equal(MeshTetrahedralization.TetStatus.Success, baseTet.Status);

            // Setting SurfaceTolerance > 0 (refused by triangle cap -> fallback):
            var tolTet = new MeshTetrahedralization(hollow) {
                SurfaceTolerance = 0.001,
                SurfaceToleranceMaxTriangles = 12
            };
            bool ok = tolTet.Compute();

            // Independent expectation: documented contract ("as if this were 0... So the option
            // never gives a worse status than without it") requires not regressing from Success
            // to CavityInput / Result == null when SurfaceTolerance falls back.
            Assert.True(ok, $"Expected fallback not worse than SurfaceTolerance=0 (Success), got Status={tolTet.Status}, Error={tolTet.Error}");
            Assert.Equal(MeshTetrahedralization.TetStatus.Success, tolTet.Status);
            Assert.NotNull(tolTet.Result);
        }

        // =====================================================================
        // P2-08 (2D-6): PolyMeshIO.WriteOBJ -> PolyMeshIO.ReadOBJ silently ignores
        // ReadOptions.Limits (MaxVertices, Cancel, MaxElements)
        // =====================================================================

        [Fact]
        public void P2_08_PolyMeshIO_ReadOBJWithMaxVerticesLimit_MustEnforceReadOptionsLimits()
        {
            // Closed unit cube DPolyMesh (8 vertices, 6 quad faces):
            var poly = new DPolyMesh();
            poly.AppendVertex(0, 0, 0);
            poly.AppendVertex(1, 0, 0);
            poly.AppendVertex(1, 1, 0);
            poly.AppendVertex(0, 1, 0);
            poly.AppendVertex(0, 0, 1);
            poly.AppendVertex(1, 0, 1);
            poly.AppendVertex(1, 1, 1);
            poly.AppendVertex(0, 1, 1);
            poly.AppendFace(new[] { 0, 3, 2, 1 });
            poly.AppendFace(new[] { 4, 5, 6, 7 });
            poly.AppendFace(new[] { 0, 1, 5, 4 });
            poly.AppendFace(new[] { 2, 3, 7, 6 });
            poly.AppendFace(new[] { 0, 4, 7, 3 });
            poly.AppendFace(new[] { 1, 2, 6, 5 });

            var sw = new StringWriter();
            IOWriteResult wr = PolyMeshIO.WriteOBJ(sw, poly);
            Assert.Equal(IOCode.Ok, wr.code);

            var limits = new MeshReadLimits { MaxVertices = 4 };
            var opts = ReadOptions.Defaults;
            opts.Limits = limits;
            IOReadResult rr = PolyMeshIO.ReadOBJ(new StringReader(sw.ToString()), opts, out DPolyMesh loaded);

            // Independent expectation: cube has 8 vertices > MaxVertices (4), so ReadOBJ must
            // fail with FileParsingError, LimitExceeded == true, and loaded == null (matching ReadPLY).
            Assert.Equal(IOCode.FileParsingError, rr.code);
            Assert.True(limits.LimitExceeded);
            Assert.Null(loaded);
        }

        // =====================================================================
        // P2-09 (2A-4A): MeshRobustRepair -> SolidOps.Repair emits factually
        // inverted "Repair flipped 1 component(s) due to nesting." warning
        // =====================================================================

        [Fact]
        public void P2_09_SolidOpsRepair_NestedOutwardBoxes_MustNotEmitInvertedFlippedWarning()
        {
            // Two disjoint closed outward boxes [0,10]^3 (+1000) and [4,6]^3 (+8).
            // Nonzero rule keeps BOTH outward (0 components flipped; IoU = 992/1000 = 0.992 > 0.5).
            DMesh3 mesh = MakeBox(0, 0, 0, 10, 10, 10, inward: false);
            AppendBox(mesh, 4, 4, 4, 6, 6, 6, inward: false);

            GeometryResult<DMesh3> res = SolidOps.Repair(mesh);
            Assert.True(res.IsSuccess);
            Assert.NotNull(res.Value);

            // Confirm 0 components were actually flipped inward:
            var comps = new MeshConnectedComponents(res.Value);
            comps.FindConnectedT();
            int inwardCount = 0;
            for (int ci = 0; ci < comps.Count; ++ci) {
                double vol = MeshMeasurements.VolumeArea(res.Value, comps[ci].Indices, res.Value.GetVertex).x;
                if (vol < 0) inwardCount++;
            }
            Assert.Equal(0, inwardCount);

            // Independent expectation: since 0 components were flipped, SolidOps.Repair must NOT
            // emit a warning claiming "Repair flipped 1 component(s) due to nesting."
            Assert.DoesNotContain(res.Warnings, w => w.Contains("Repair flipped", StringComparison.OrdinalIgnoreCase));
        }

        // =====================================================================
        // P2-10 (2D-7): ThreeMFWriter (WriteTriangleSetsFromGroups = true) ->
        // StandardMeshReader.ReadMeshes drops all triangle sets with 0 warnings
        // =====================================================================

        [Fact]
        public void P2_10_ThreeMFTriangleSets_StandardMeshReaderReadMeshes_MustPreserveOrWarn()
        {
            DMesh3 box = MakeBox(0, 0, 0, 1, 1, 1);
            box.EnableTriangleGroups();
            int idx = 0;
            foreach (int tid in box.TriangleIndices())
                box.SetTriangleGroup(tid, idx++ < 6 ? 1 : 2);

            var ms = new MemoryStream();
            IOWriteResult wr = new ThreeMFWriter().Write(
                ms,
                new List<WriteMesh> { new WriteMesh(box, "cube") },
                null,
                WriteOptions.Defaults,
                new ThreeMFWriteExtensions { WriteTriangleSetsFromGroups = true });
            Assert.Equal(IOCode.Ok, wr.code);
            ms.Position = 0;

            var warnings = new List<string>();
            List<DMesh3> meshes = StandardMeshReader.ReadMeshes(ms, "3mf", (msg, _) => warnings.Add(msg));
            Assert.Single(meshes);

            // Independent expectation: file carries 2 <t:triangleset> groups covering all 12 faces;
            // StandardMeshReader discards ThreeMFReader.Extensions, so it must either apply groups
            // or warn on warningEvent (matching PropertyGroups at StandardMeshReader.cs:976-979).
            Assert.True(meshes[0].HasTriangleGroups || warnings.Count > 0,
                $"Expected triangle groups to be loaded or omitted with a warning, got HasTriangleGroups={meshes[0].HasTriangleGroups}, Warnings={warnings.Count}");
        }
    }
}
