using System;
using g3;
using Godot;
using gs;
using Xunit;

namespace geometry3Sharp.Godot.Tests
{
    public class GodotMeshDataTests
    {
        static DMesh3 MakeAttributedCube(Vector3d origin, double size, bool multiGroup = false)
        {
            var mesh = new DMesh3(bWantNormals: true, bWantColors: true, bWantUVs: true, bWantTriGroups: multiGroup);
            Vector3d[] p =
            {
                origin + new Vector3d(0, 0, 0),
                origin + new Vector3d(size, 0, 0),
                origin + new Vector3d(size, size, 0),
                origin + new Vector3d(0, size, 0),
                origin + new Vector3d(0, 0, size),
                origin + new Vector3d(size, 0, size),
                origin + new Vector3d(size, size, size),
                origin + new Vector3d(0, size, size),
            };
            for (int i = 0; i < 8; ++i)
            {
                var info = new NewVertexInfo(p[i])
                {
                    bHaveN = true,
                    n = new Vector3f(0, 1, 0),
                    bHaveC = true,
                    c = new Vector3f(i / 8.0f, (i % 4) / 4.0f, 0.5f),
                    bHaveUV = true,
                    uv = new Vector2f(i / 8.0f, (i % 2) * 0.25f + 0.125f)
                };
                mesh.AppendVertex(info);
            }

            // Outward CCW faces.
            int[][] tris =
            {
                new[] { 0, 2, 1, 42 }, new[] { 0, 3, 2, 42 }, // -Z
                new[] { 4, 5, 6, 7  }, new[] { 4, 6, 7, 7  }, // +Z
                new[] { 0, 1, 5, 100 }, new[] { 0, 5, 4, 100 }, // -Y
                new[] { 3, 6, 2, 7  }, new[] { 3, 7, 6, 7  }, // +Y
                new[] { 0, 4, 7, 42 }, new[] { 0, 7, 3, 42 }, // -X
                new[] { 1, 2, 6, 100 }, new[] { 1, 6, 5, 100 }, // +X
            };
            foreach (int[] t in tris)
                mesh.AppendTriangle(t[0], t[1], t[2], multiGroup ? t[3] : -1);

            MeshNormals.QuickCompute(mesh);
            return mesh;
        }

        static double SignedVolume(DMesh3 mesh, Vector3d origin)
            => MeshMeasurements.VolumeArea(mesh, mesh.TriangleIndices(), vid => mesh.GetVertex(vid) - origin).x;

        static double SignedVolume(GodotSurfaceData s)
        {
            double sum = 0.0;
            for (int i = 0; i < s.Indices.Length; i += 3)
            {
                Vector3d a = s.Vertices[s.Indices[i]].ToG3d();
                Vector3d b = s.Vertices[s.Indices[i + 1]].ToG3d();
                Vector3d c = s.Vertices[s.Indices[i + 2]].ToG3d();
                sum += a.Dot(b.Cross(c));
            }
            return sum / 6.0;
        }

        [Fact]
        public void SingleSurface_RoundTrip_PreservesVolumeManifoldAndAttributes()
        {
            DMesh3 src = MakeAttributedCube(Vector3d.Zero, 2.0, multiGroup: false);
            double srcVol = SignedVolume(src, Vector3d.Zero);
            Assert.Equal(8.0, srcVol, 12);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(src, checkSelfIntersections: true));

            GodotMeshData data = src.ToGodotMeshData(new GodotMeshExportOptions { FlipWinding = true, FlipV = true });
            Assert.Single(data.Surfaces);
            Assert.Equal(8, data.TotalVertexCount);
            Assert.Equal(12, data.TotalTriangleCount);

            GodotSurfaceData s = data.Surfaces[0];
            // Default FlipWinding = true turns CCW into Godot CW, negating raw index cross-product volume
            // while keeping outward vertex normals untouched.
            Assert.Equal(-8.0, SignedVolume(s), 6);
            Assert.NotNull(s.Normals);
            Assert.NotNull(s.UVs);
            Assert.NotNull(s.Colors);
            for (int i = 0; i < s.Vertices.Length; ++i)
            {
                Vector3d centerDir = s.Vertices[i].ToG3d() - new Vector3d(1, 1, 1);
                Assert.True(centerDir.Dot(s.Normals![i].ToG3d()) > 0.0);
            }

            DMesh3 back = data.ToDMesh3(new GodotMeshImportOptions { FlipWinding = true, FlipV = true, PreserveFaceGroups = false });
            Assert.Equal("", MeshRobustRepair.NotCleanReason(back, checkSelfIntersections: true));
            Assert.Equal(src.VertexCount, back.VertexCount);
            Assert.Equal(src.TriangleCount, back.TriangleCount);
            Assert.Equal(8.0, SignedVolume(back, Vector3d.Zero), 12);
            Assert.False(back.HasTriangleGroups);
            Assert.True(back.HasVertexNormals);
            Assert.True(back.HasVertexUVs);
            Assert.True(back.HasVertexColors);

            // Mismatching FlipWinding flips signed volume sign.
            DMesh3 inverted = data.ToDMesh3(new GodotMeshImportOptions { FlipWinding = false });
            Assert.Equal(-8.0, SignedVolume(inverted, Vector3d.Zero), 12);

            // Check UV FlipV round-trip, RGB color, and normal preservation (compact export orders vertices by first triangle encounter).
            for (int i = 0; i < src.VertexCount; ++i)
            {
                Vector3d sp = src.GetVertex(i);
                int match = -1;
                foreach (int bid in back.VertexIndices())
                {
                    if (back.GetVertex(bid) == sp) { match = bid; break; }
                }
                Assert.True(match >= 0, $"Missing vertex {sp} in round-tripped mesh.");
                Assert.Equal(src.GetVertexUV(i), back.GetVertexUV(match));
                Assert.Equal(src.GetVertexColor(i), back.GetVertexColor(match));
                Assert.Equal(src.GetVertexNormal(i), back.GetVertexNormal(match));
            }
        }

        [Fact]
        public void MultiSurface_FragmentedSparseDMesh3_SortsGroupsAndRoundTrips()
        {
            DMesh3 src = MakeAttributedCube(Vector3d.Zero, 2.0, multiGroup: true);
            // Create sparse vertex and triangle ID gaps plus an unreferenced vertex.
            int unusedVid = src.AppendVertex(new Vector3d(999, 999, 999));
            DMesh3 dummyCube = MakeAttributedCube(new Vector3d(10, 0, 0), 1.0, multiGroup: true);
            var editor = new MeshEditor(src);
            editor.AppendMesh(dummyCube);
            foreach (int tid in new System.Collections.Generic.List<int>(src.TriangleIndices()))
            {
                Index3i t = src.GetTriangle(tid);
                if (src.GetVertex(t.a).x >= 9.0)
                    src.RemoveTriangle(tid, bRemoveIsolatedVertices: false);
            }
            Assert.False(src.IsCompact);
            Assert.True(src.IsVertex(unusedVid));

            GodotMeshData data = src.ToGodotMeshData();
            Assert.Equal(3, data.Surfaces.Count);
            Assert.Equal(new[] { 7, 42, 100 }, new[] { data.Surfaces[0].FaceGroupId, data.Surfaces[1].FaceGroupId, data.Surfaces[2].FaceGroupId });
            Assert.Equal(12, data.TotalTriangleCount);
            foreach (GodotSurfaceData s in data.Surfaces)
                foreach (Vector3 v in s.Vertices)
                    Assert.True(v.X < 5.0f); // unused/deleted vertices omitted

            // Without welding: signed volume sum and groups match, seam vertices stay split per surface.
            DMesh3 splitBack = data.ToDMesh3(new GodotMeshImportOptions { WeldVertices = false, PreserveFaceGroups = true });
            Assert.True(splitBack.CheckValidity(eFailMode: FailMode.ReturnOnly));
            Assert.Equal(8.0, SignedVolume(splitBack, Vector3d.Zero), 12);
            Assert.Equal(12, splitBack.TriangleCount);
            Assert.True(splitBack.HasTriangleGroups);

            // With exact seam welding: re-stitches into a single closed, clean manifold solid.
            DMesh3 weldedBack = data.ToDMesh3(new GodotMeshImportOptions { WeldVertices = true, WeldTolerance = 0.0, PreserveFaceGroups = true });
            Assert.Equal("", MeshRobustRepair.NotCleanReason(weldedBack, checkSelfIntersections: true));
            Assert.Equal(8, weldedBack.VertexCount);
            Assert.Equal(12, weldedBack.TriangleCount);
            Assert.Equal(8.0, SignedVolume(weldedBack, Vector3d.Zero), 12);

            // SplitByFaceGroups = false collapses into one surface with FaceGroupId = 0.
            GodotMeshData merged = src.ToGodotMeshData(new GodotMeshExportOptions { SplitByFaceGroups = false });
            Assert.Single(merged.Surfaces);
            Assert.Equal(0, merged.Surfaces[0].FaceGroupId);
            Assert.Equal(8, merged.TotalVertexCount);
        }

        [Fact]
        public void MissingNormals_ComputesWithoutMutatingInput()
        {
            DMesh3 src = new DMesh3(bWantNormals: false, bWantColors: false, bWantUVs: false, bWantTriGroups: false);
            DMesh3 cube = MakeAttributedCube(Vector3d.Zero, 1.0);
            foreach (int vid in cube.VertexIndices())
                src.AppendVertex(cube.GetVertex(vid));
            foreach (int tid in cube.TriangleIndices())
                src.AppendTriangle(cube.GetTriangle(tid));
            Assert.False(src.HasVertexNormals);

            GodotMeshData data = src.ToGodotMeshData(new GodotMeshExportOptions { ComputeNormalsIfMissing = true });
            Assert.False(src.HasVertexNormals); // input untouched
            Assert.NotNull(data.Surfaces[0].Normals);
            for (int i = 0; i < data.Surfaces[0].Vertices.Length; ++i)
            {
                Vector3 n = data.Surfaces[0].Normals![i];
                Assert.InRange(n.Length(), 0.999f, 1.001f);
                Vector3d outDir = data.Surfaces[0].Vertices[i].ToG3d() - new Vector3d(0.5, 0.5, 0.5);
                Assert.True(outDir.Dot(n.ToG3d()) > 0.0);
            }

            GodotMeshData noNorm = src.ToGodotMeshData(new GodotMeshExportOptions { ComputeNormalsIfMissing = false });
            Assert.Null(noNorm.Surfaces[0].Normals);
        }

        [Fact]
        public void DPolyMesh_QuadAndConcaveNGon_PreservesVolumeAndGroups()
        {
            var poly = new DPolyMesh();
            // Unit cube with 6 quad faces split across two groups (9 and 3 -> sorted [3, 9]).
            poly.AppendVertex(0, 0, 0);
            poly.AppendVertex(1, 0, 0);
            poly.AppendVertex(1, 1, 0);
            poly.AppendVertex(0, 1, 0);
            poly.AppendVertex(0, 0, 1);
            poly.AppendVertex(1, 0, 1);
            poly.AppendVertex(1, 1, 1);
            poly.AppendVertex(0, 1, 1);
            poly.AppendQuad(0, 3, 2, 1, group: 9);
            poly.AppendQuad(4, 5, 6, 7, group: 3);
            poly.AppendQuad(0, 1, 5, 4, group: 9);
            poly.AppendQuad(3, 7, 6, 2, group: 3);
            poly.AppendQuad(0, 4, 7, 3, group: 9);
            poly.AppendQuad(1, 2, 6, 5, group: 3);

            GodotMeshData data = poly.ToGodotMeshData();
            Assert.Equal(2, data.Surfaces.Count);
            Assert.Equal(3, data.Surfaces[0].FaceGroupId);
            Assert.Equal(9, data.Surfaces[1].FaceGroupId);
            Assert.Equal(12, data.TotalTriangleCount);
            Assert.NotNull(data.Surfaces[0].Normals);

            DMesh3 back = data.ToDMesh3(new GodotMeshImportOptions { WeldVertices = true, WeldTolerance = 0.0 });
            Assert.Equal("", MeshRobustRepair.NotCleanReason(back, checkSelfIntersections: true));
            Assert.Equal(1.0, SignedVolume(back, Vector3d.Zero), 12);

            // Concave L-shaped 6-gon in XY plane: area = 2*2 - 1*1 = 3.
            var lPoly = new DPolyMesh();
            lPoly.AppendVertex(0, 0, 0);
            lPoly.AppendVertex(2, 0, 0);
            lPoly.AppendVertex(2, 1, 0);
            lPoly.AppendVertex(1, 1, 0);
            lPoly.AppendVertex(1, 2, 0);
            lPoly.AppendVertex(0, 2, 0);
            lPoly.AppendFace(new[] { 0, 1, 2, 3, 4, 5 }, group: 5);

            GodotMeshData lData = lPoly.ToGodotMeshData(new GodotMeshExportOptions { FlipWinding = false });
            Assert.Single(lData.Surfaces);
            Assert.Equal(4, lData.TotalTriangleCount);
            double area = 0.0;
            GodotSurfaceData ls = lData.Surfaces[0];
            for (int i = 0; i < ls.Indices.Length; i += 3)
            {
                Vector3d a = ls.Vertices[ls.Indices[i]].ToG3d();
                Vector3d b = ls.Vertices[ls.Indices[i + 1]].ToG3d();
                Vector3d c = ls.Vertices[ls.Indices[i + 2]].ToG3d();
                area += 0.5 * (b - a).Cross(c - a).z;
            }
            Assert.Equal(3.0, area, 6);
        }

        [Fact]
        public void UtmOriginOffset_PreservesVolumeAt1e8()
        {
            var offset = new Vector3d(100_000_000.0, 50_000_000.0, 250.0);
            DMesh3 src = MakeAttributedCube(offset, 1.0);
            GodotMeshData data = src.ToGodotMeshData(new GodotMeshExportOptions { OriginOffset = offset });

            Assert.Equal(-1.0, SignedVolume(data.Surfaces[0]), 6);
            DMesh3 back = data.ToDMesh3(new GodotMeshImportOptions { OriginOffset = offset });
            Assert.Equal("", MeshRobustRepair.NotCleanReason(back, checkSelfIntersections: true));
            Assert.Equal(1.0, SignedVolume(back, offset), 12);
        }

        [Fact]
        public void Welding_CrossCellBoundary_NegativeZero_ExtremeRatio_AndDegenerateCollapse()
        {
            // Points straddling a grid cell boundary (0.5099 vs 0.5101 for tol = 0.01 -> cell 50 vs cell 51, well away from origin), plus -0.0 vs +0.0.
            var verts = new[]
            {
                new Vector3(0.0f, 0.0f, 0.0f),
                new Vector3(0.5099f, 0.0f, 0.0f),
                new Vector3(0.0f, 1.0f, 0.0f),
                new Vector3(-0.0f, -0.0f, -0.0f),
                new Vector3(0.5101f, 0.0f, 0.0f),
                new Vector3(1.0f, -1.0f, 0.0f),
            };
            // After FlipWinding = true, tri 0 is (0, 1, 2) (edge 0->1) and tri 1 is (3, 5, 4) (edge 4->3, oppositely oriented when welded).
            var s = new GodotSurfaceData(verts, new[] { 0, 2, 1, 3, 4, 5 });
            var data = new GodotMeshData(new[] { s });

            // Exact tol = 0 merges +0.0 and -0.0 only.
            DMesh3 exact = data.ToDMesh3(new GodotMeshImportOptions { WeldVertices = true, WeldTolerance = 0.0, FlipWinding = true });
            Assert.Equal(5, exact.VertexCount);
            Assert.Equal(2, exact.TriangleCount);

            // tol = 0.01 merges (0,0,0) with (-0,-0,-0) AND (0.5099,0,0) with (0.5101,0,0) across cell boundary.
            DMesh3 welded = data.ToDMesh3(new GodotMeshImportOptions { WeldVertices = true, WeldTolerance = 0.01, FlipWinding = true });
            Assert.Equal(4, welded.VertexCount);
            Assert.Equal(2, welded.TriangleCount);

            // Extreme extent / tol ratio (1e6 / 1e-10 = 1e16 > 1e14) triggers X-sorted sweep fallback without overflow.
            // At 1e6f, float ULP is 0.0625 so 1e6f + 1.0f is exact and distinct.
            var farVerts = new[]
            {
                new Vector3(0.0f, 0.0f, 0.0f),
                new Vector3(1.0f, 0.0f, 0.0f),
                new Vector3(0.0f, 1.0f, 0.0f),
                new Vector3(1_000_000.0f, 0.0f, 0.0f),
                new Vector3(1_000_000.0f, 1.0f, 0.0f),
                new Vector3(1_000_001.0f, 0.0f, 0.0f),
            };
            var farData = new GodotMeshData(new[] { new GodotSurfaceData(farVerts, new[] { 0, 2, 1, 3, 5, 4 }) });
            DMesh3 farWelded = farData.ToDMesh3(new GodotMeshImportOptions { WeldVertices = true, WeldTolerance = 1e-10, FlipWinding = true });
            Assert.Equal(6, farWelded.VertexCount);
            Assert.Equal(2, farWelded.TriangleCount);

            // Sliver triangle collapsed by welding is skipped when WeldVertices = true.
            var sliver = new GodotSurfaceData(
                new[] { new Vector3(0, 0, 0), new Vector3(0.001f, 0, 0), new Vector3(0, 1, 0) },
                new[] { 0, 2, 1 });
            DMesh3 collapsed = new GodotMeshData(new[] { sliver }).ToDMesh3(new GodotMeshImportOptions { WeldVertices = true, WeldTolerance = 0.01 });
            Assert.Equal(0, collapsed.TriangleCount);
        }

        [Fact]
        public void Determinism_AndPowerOfTwoScaleInvariance()
        {
            DMesh3 src = MakeAttributedCube(Vector3d.Zero, 1.0, multiGroup: true);
            GodotMeshData run1 = src.ToGodotMeshData();
            GodotMeshData run2 = src.ToGodotMeshData();
            Assert.Equal(run1.Surfaces.Count, run2.Surfaces.Count);
            for (int i = 0; i < run1.Surfaces.Count; ++i)
            {
                Assert.Equal(run1.Surfaces[i].FaceGroupId, run2.Surfaces[i].FaceGroupId);
                Assert.Equal(run1.Surfaces[i].Vertices, run2.Surfaces[i].Vertices);
                Assert.Equal(run1.Surfaces[i].Normals, run2.Surfaces[i].Normals);
                Assert.Equal(run1.Surfaces[i].Indices, run2.Surfaces[i].Indices);
            }

            // 2^-10 and 2^10 exact binary scales give bit-identical scaled coordinates and identical normals/indices.
            foreach (double scale in new[] { 1.0 / 1024.0, 1024.0 })
            {
                DMesh3 scaled = new DMesh3(src);
                MeshTransforms.Scale(scaled, scale);
                GodotMeshData sData = scaled.ToGodotMeshData();
                Assert.Equal(run1.Surfaces.Count, sData.Surfaces.Count);
                for (int si = 0; si < run1.Surfaces.Count; ++si)
                {
                    Assert.Equal(run1.Surfaces[si].Indices, sData.Surfaces[si].Indices);
                    Assert.Equal(run1.Surfaces[si].Normals, sData.Surfaces[si].Normals);
                    for (int vi = 0; vi < run1.Surfaces[si].Vertices.Length; ++vi)
                    {
                        Vector3 a = run1.Surfaces[si].Vertices[vi];
                        Vector3 b = sData.Surfaces[si].Vertices[vi];
                        float fs = (float)scale;
                        Assert.Equal(a.X * fs, b.X);
                        Assert.Equal(a.Y * fs, b.Y);
                        Assert.Equal(a.Z * fs, b.Z);
                    }
                }
            }
        }

        [Fact]
        public void InvalidInputs_EmptyMeshes_Tangents_AndNonManifoldRejection()
        {
            // Empty DMesh3 and empty GodotMeshData.
            GodotMeshData empty = new DMesh3().ToGodotMeshData();
            Assert.Empty(empty.Surfaces);
            Assert.Equal(0, empty.TotalVertexCount);
            Assert.Equal(0, empty.TotalTriangleCount);
            Assert.Equal(0, empty.ToDMesh3().TriangleCount);

            // Empty DPolyMesh.
            Assert.Empty(new DPolyMesh().ToGodotMeshData().Surfaces);

            // Null arguments.
            Assert.Throws<ArgumentNullException>(() => GodotMeshData.FromDMesh3(null!));
            Assert.Throws<ArgumentNullException>(() => GodotMeshData.FromDPolyMesh(null!));
            Assert.Throws<ArgumentNullException>(() => new GodotMeshData(null!));

            // Bad surface lengths.
            var triVerts = new[] { Vector3.Zero, Vector3.Right, Vector3.Up };
            Assert.Throws<ArgumentException>(() => new GodotSurfaceData(triVerts, new[] { 0, 1 }));
            Assert.Throws<ArgumentException>(() => new GodotSurfaceData(triVerts, new[] { 0, 1, 2 }, normals: new[] { Vector3.Up }));
            Assert.Throws<ArgumentException>(() => new GodotSurfaceData(triVerts, new[] { 0, 1, 2 }, tangents: new float[3]));
            Assert.Throws<ArgumentException>(() => new GodotSurfaceData(triVerts, new[] { 0, 1, 2 }, uvs: new[] { Vector2.Zero }));
            Assert.Throws<ArgumentException>(() => new GodotSurfaceData(triVerts, new[] { 0, 1, 2 }, colors: new[] { Colors.White }));

            // Valid tangent array preserved and finite-checked.
            var tangents = new float[] { 1, 0, 0, 1, 1, 0, 0, 1, 1, 0, 0, -1 };
            var withTan = new GodotSurfaceData(triVerts, new[] { 0, 2, 1 }, tangents: tangents);
            Assert.Equal(12, withTan.Tangents!.Length);
            Assert.Equal(1, new GodotMeshData(new[] { withTan }).ToDMesh3().TriangleCount);

            tangents[5] = float.NaN;
            Assert.Throws<ArgumentException>(() => new GodotMeshData(new[] { new GodotSurfaceData(triVerts, new[] { 0, 2, 1 }, tangents: tangents) }).ToDMesh3());

            // Out-of-range triangle indices rejected at construction time (before reaching ToDMesh3 or Godot ArrayMesh).
            Assert.Throws<ArgumentOutOfRangeException>(() => new GodotSurfaceData(triVerts, new[] { 0, 1, 99 }));
            Assert.Throws<ArgumentOutOfRangeException>(() => new GodotSurfaceData(triVerts, new[] { -1, 0, 1 }));

            // Non-finite vertex and finite double overflowing float.
            var nanMesh = new DMesh3();
            int n0 = nanMesh.AppendVertex(new Vector3d(double.NaN, 0, 0));
            int n1 = nanMesh.AppendVertex(new Vector3d(1, 0, 0));
            int n2 = nanMesh.AppendVertex(new Vector3d(0, 1, 0));
            nanMesh.AppendTriangle(n0, n1, n2);
            Assert.Throws<ArgumentException>(() => nanMesh.ToGodotMeshData());

            var hugeMesh = new DMesh3();
            int h0 = hugeMesh.AppendVertex(new Vector3d(1e40, 0, 0));
            int h1 = hugeMesh.AppendVertex(new Vector3d(1e40 + 1, 0, 0));
            int h2 = hugeMesh.AppendVertex(new Vector3d(1e40, 1, 0));
            hugeMesh.AppendTriangle(h0, h1, h2);
            Assert.Throws<ArgumentException>(() => hugeMesh.ToGodotMeshData());

            // Invalid DPolyMesh face and non-finite vertex.
            var badPoly = new DPolyMesh();
            badPoly.AppendVertex(0, 0, 0);
            badPoly.AppendVertex(1, 0, 0);
            badPoly.AppendFace(new[] { 0, 1 });
            Assert.Throws<ArgumentException>(() => badPoly.ToGodotMeshData());

            var nanPoly = new DPolyMesh();
            nanPoly.AppendVertex(double.PositiveInfinity, 0, 0);
            nanPoly.AppendVertex(1, 0, 0);
            nanPoly.AppendVertex(0, 1, 0);
            nanPoly.AppendTriangle(0, 1, 2);
            Assert.Throws<ArgumentException>(() => nanPoly.ToGodotMeshData());

            // Non-manifold edge (3 triangles sharing edge 0-1) throws InvalidOperationException on ToDMesh3.
            var nmVerts = new[] { Vector3.Zero, Vector3.Right, Vector3.Up, new Vector3(0, 0, 1), new Vector3(0, -1, 0) };
            var nm = new GodotSurfaceData(nmVerts, new[] { 0, 1, 2, 0, 1, 3, 0, 1, 4 });
            Assert.Throws<InvalidOperationException>(() => new GodotMeshData(new[] { nm }).ToDMesh3());

            // Negative WeldTolerance rejected.
            Assert.Throws<ArgumentOutOfRangeException>(() => empty.ToDMesh3(new GodotMeshImportOptions { WeldVertices = true, WeldTolerance = -1e-4 }));

            // Non-finite OriginOffset rejected.
            Assert.Throws<ArgumentException>(() => empty.ToDMesh3(new GodotMeshImportOptions { OriginOffset = new Vector3d(double.NaN, 0, 0) }));
            Assert.Throws<ArgumentException>(() => new DMesh3().ToGodotMeshData(new GodotMeshExportOptions { OriginOffset = new Vector3d(0, double.PositiveInfinity, 0) }));
        }

        [Fact]
        public void Welding_HigherIndexSmallerX_AndGridRoundingGap_Regressions()
        {
            // Finding 1 regression: X-sorted sweep when higher-index vertex (1) has smaller X than vertex (0).
            var sweepVerts = new[]
            {
                new Vector3(1.0f, 0.0f, 0.0f),   // idx 0
                new Vector3(0.2f, 0.0f, 0.0f),   // idx 1 (smaller X, within tol=1.0 of idx 0!)
                new Vector3(1e16f, 0.0f, 0.0f),  // idx 2 (forces X-sorted sweep: maxExtent/tol = 1e16 > 1e13)
                new Vector3(1.0f, 5.0f, 0.0f),
                new Vector3(0.2f, 5.0f, 0.0f),
                new Vector3(1e16f, 5.0f, 0.0f),
            };
            var sweepData = new GodotMeshData(new[] { new GodotSurfaceData(sweepVerts, new[] { 0, 3, 2, 1, 5, 4 }) });
            DMesh3 sweepWelded = sweepData.ToDMesh3(new GodotMeshImportOptions { WeldVertices = true, WeldTolerance = 1.0, FlipWinding = true });
            Assert.Equal(4, sweepWelded.VertexCount);
            Assert.Equal(2, sweepWelded.TriangleCount);

            // Finding 2 regression: minP.x = -10_000_000.0f, p = (0,0,0), q = (1e-7,0,0), tol = 1.0000000116861103e-07.
            double tol = 1.0000000116861103e-07;
            var gapVerts = new[]
            {
                new Vector3(0.0f, 0.0f, 0.0f),
                new Vector3(1e-7f, 0.0f, 0.0f),
                new Vector3(0.0f, 1.0f, 0.0f),
                new Vector3(-10_000_000.0f, 0.0f, 0.0f),
                new Vector3(-10_000_000.0f, 1.0f, 0.0f),
                new Vector3(1e-7f, -1.0f, 0.0f),
            };
            var gapData = new GodotMeshData(new[] { new GodotSurfaceData(gapVerts, new[] { 0, 2, 3, 1, 5, 4 }) });
            DMesh3 gapWelded = gapData.ToDMesh3(new GodotMeshImportOptions { WeldVertices = true, WeldTolerance = tol, FlipWinding = true });
            Assert.Equal(5, gapWelded.VertexCount);
            Assert.Equal(2, gapWelded.TriangleCount);

            // Huge tolerance (> double.MaxValue / 2) shares cell 0 safely without overflow.
            var hugeData = new GodotMeshData(new[] { new GodotSurfaceData(
                new[] { new Vector3(0, 0, 0), new Vector3(1, 0, 0), new Vector3(0, 1, 0) },
                new[] { 0, 2, 1 }) });
            DMesh3 hugeWelded = hugeData.ToDMesh3(new GodotMeshImportOptions { WeldVertices = true, WeldTolerance = double.MaxValue });
            Assert.Equal(1, hugeWelded.VertexCount);
            Assert.Equal(0, hugeWelded.TriangleCount);
        }

        [Fact]
        public void Welding_NonManifoldCollapse_Throws_AndMixedAttributes_PreferRealValues()
        {
            // Three separate triangles whose vertices weld onto the same edge (0, 1) cause AppendTriangle NonManifoldID.
            var verts = new[]
            {
                new Vector3(0, 0, 0), new Vector3(1, 0, 0), new Vector3(0, 1, 0),
                new Vector3(0, 0, 0), new Vector3(1, 0, 0), new Vector3(0, -1, 0),
                new Vector3(0, 0, 0), new Vector3(1, 0, 0), new Vector3(0, 0, 1),
            };
            var nmWeld = new GodotMeshData(new[] { new GodotSurfaceData(verts, new[] { 0, 2, 1, 3, 5, 4, 6, 8, 7 }) });
            Assert.Throws<InvalidOperationException>(() => nmWeld.ToDMesh3(new GodotMeshImportOptions { WeldVertices = true, WeldTolerance = 0.0 }));

            // Mixed-attribute surfaces: surface 0 has no normals/UVs/colors; surface 1 has real attributes at shared vertex positions.
            var s0 = new GodotSurfaceData(
                new[] { new Vector3(0, 0, 0), new Vector3(1, 0, 0), new Vector3(0, 1, 0) },
                new[] { 0, 2, 1 },
                faceGroupId: 0);
            var s1 = new GodotSurfaceData(
                new[] { new Vector3(0, 0, 0), new Vector3(1, 0, 0), new Vector3(0, -1, 0) },
                new[] { 0, 1, 2 },
                faceGroupId: 1,
                normals: new[] { new Vector3(0, 0, 1), new Vector3(1, 0, 0), new Vector3(0, -1, 0) },
                uvs: new[] { new Vector2(0.25f, 0.75f), new Vector2(0.5f, 0.5f), new Vector2(0.1f, 0.2f) },
                colors: new[] { new Color(0.2f, 0.4f, 0.6f, 1.0f), Colors.Red, Colors.Blue });
            DMesh3 mixed = new GodotMeshData(new[] { s0, s1 }).ToDMesh3(new GodotMeshImportOptions { WeldVertices = true, WeldTolerance = 0.0 });
            Assert.Equal(4, mixed.VertexCount);
            Assert.Equal(2, mixed.TriangleCount);
            Assert.Equal(new Vector3f(0, 0, 1), mixed.GetVertexNormal(0));
            Assert.Equal(new Vector2f(0.25f, 0.75f), mixed.GetVertexUV(0));
            Assert.Equal(new Vector3f(0.2f, 0.4f, 0.6f), mixed.GetVertexColor(0));
        }

        [Fact]
        public void NegativeFaceGroupIds_AndRejectNonFiniteFalse()
        {
            var sA = new GodotSurfaceData(
                new[] { Vector3.Zero, Vector3.Right, Vector3.Up },
                new[] { 0, 2, 1 },
                faceGroupId: 5);
            var sB = new GodotSurfaceData(
                new[] { new Vector3(2, 0, 0), new Vector3(3, 0, 0), new Vector3(2, 1, 0) },
                new[] { 0, 2, 1 },
                faceGroupId: -100);
            var sC = new GodotSurfaceData(
                new[] { new Vector3(4, 0, 0), new Vector3(5, 0, 0), new Vector3(4, 1, 0) },
                new[] { 0, 2, 1 },
                faceGroupId: -1);

            DMesh3 imported = new GodotMeshData(new[] { sA, sB, sC }).ToDMesh3(new GodotMeshImportOptions { PreserveFaceGroups = true });
            GodotMeshData reexported = imported.ToGodotMeshData();
            Assert.Equal(new[] { -100, -1, 5 }, new[] { reexported.Surfaces[0].FaceGroupId, reexported.Surfaces[1].FaceGroupId, reexported.Surfaces[2].FaceGroupId });

            // RejectNonFinite = false permits NaN through export and import without throwing.
            var nanMesh = new DMesh3();
            int n0 = nanMesh.AppendVertex(new Vector3d(double.NaN, 0, 0));
            int n1 = nanMesh.AppendVertex(new Vector3d(1, 0, 0));
            int n2 = nanMesh.AppendVertex(new Vector3d(0, 1, 0));
            nanMesh.AppendTriangle(n0, n1, n2);
            GodotMeshData nanData = nanMesh.ToGodotMeshData(new GodotMeshExportOptions { RejectNonFinite = false, ComputeNormalsIfMissing = false });
            Assert.True(float.IsNaN(nanData.Surfaces[0].Vertices[0].X));
            DMesh3 nanBack = nanData.ToDMesh3(new GodotMeshImportOptions { RejectNonFinite = false });
            Assert.Equal(1, nanBack.TriangleCount);
        }

        [Fact]
        public void DPolyMesh_MixedExtremeScales_UniformExtremeScales_AndDegenerateFace()
        {
            // Finding 3 regression: Face 0 at 2^-520 (normal +Z) vs Face 1 at 2^-400 (normal +Y) sharing (0, 0, 0).
            double tiny = Math.Pow(2.0, -520);
            double bigger = Math.Pow(2.0, -400);
            var mixed = new DPolyMesh();
            mixed.AppendVertex(0, 0, 0);              // 0 (shared)
            mixed.AppendVertex(tiny, 0, 0);           // 1
            mixed.AppendVertex(0, tiny, 0);           // 2
            mixed.AppendVertex(0, 0, bigger);         // 3
            mixed.AppendVertex(bigger, 0, 0);         // 4
            mixed.AppendTriangle(0, 1, 2);            // normal (0, 0, +1)
            mixed.AppendTriangle(0, 3, 4);            // normal (0, +1, 0), 2^240x larger area!
            GodotMeshData mixedData = mixed.ToGodotMeshData(new GodotMeshExportOptions { FlipWinding = false });
            Vector3 n0 = mixedData.Surfaces[0].Normals![0];
            Assert.Equal(0.0f, n0.X);
            Assert.Equal(1.0f, n0.Y);
            Assert.Equal(0.0f, n0.Z);

            // Uniform 2^-540 and 2^+540 (RejectNonFinite=false for 2^540 since positions overflow float).
            foreach (double scale in new[] { Math.Pow(2.0, -540), Math.Pow(2.0, 540) })
            {
                var p = new DPolyMesh();
                p.AppendVertex(0, 0, 0);
                p.AppendVertex(0, 0, scale);
                p.AppendVertex(scale, 0, 0);
                p.AppendTriangle(0, 1, 2); // normal (0, +1, 0)
                GodotMeshData d = p.ToGodotMeshData(new GodotMeshExportOptions { FlipWinding = false, RejectNonFinite = false });
                Vector3 n = d.Surfaces[0].Normals![0];
                Assert.True(float.IsFinite(n.X) && float.IsFinite(n.Y) && float.IsFinite(n.Z));
                Assert.Equal(new Vector3(0, 1, 0), n);
            }

            // Degenerate / collinear face yields finite zero normal without NaN/Inf.
            var col = new DPolyMesh();
            col.AppendVertex(0, 0, 0);
            col.AppendVertex(1, 0, 0);
            col.AppendVertex(2, 0, 0);
            col.AppendTriangle(0, 1, 2);
            GodotMeshData colData = col.ToGodotMeshData();
            Assert.All(colData.Surfaces[0].Normals!, n => Assert.Equal(Vector3.Zero, n));
        }

        [Fact]
        public void DMesh3BuffersParity_Vector3Layout_AndNonManifoldDPolyMesh()
        {
            // Verify Godot.Vector3 memory layout matches packed float3 expected by DMesh3Buffers.CopyTriangleSoup.
            Assert.Equal(3 * sizeof(float), System.Runtime.CompilerServices.Unsafe.SizeOf<Vector3>());
            var probe = new[] { new Vector3(1.25f, -2.5f, 3.75f) };
            ReadOnlySpan<float> floats = System.Runtime.InteropServices.MemoryMarshal.Cast<Vector3, float>(probe.AsSpan());
            Assert.Equal(1.25f, floats[0]);
            Assert.Equal(-2.5f, floats[1]);
            Assert.Equal(3.75f, floats[2]);

            // Multi-group mesh export matches DMesh3Buffers.ToSurfaceBuffersByGroupFloat indices and positions bit-for-bit.
            DMesh3 cube = MakeAttributedCube(Vector3d.Zero, 2.0, multiGroup: true);
            GodotMeshData gData = cube.ToGodotMeshData(new GodotMeshExportOptions { FlipWinding = true, SplitByFaceGroups = true });
            var rawSurfaces = DMesh3Buffers.ToSurfaceBuffersByGroupFloat(cube, new MeshBufferExportOptions { FlipTriangleWinding = true, OmitUnusedVertices = true });
            Assert.Equal(rawSurfaces.Count, gData.Surfaces.Count);
            for (int i = 0; i < rawSurfaces.Count; ++i)
            {
                Assert.Equal(rawSurfaces[i].GroupId, gData.Surfaces[i].FaceGroupId);
                Assert.Equal(rawSurfaces[i].Buffers.Indices, gData.Surfaces[i].Indices);
                Assert.Equal(rawSurfaces[i].Buffers.VertexCount, gData.Surfaces[i].Vertices.Length);
                for (int vi = 0; vi < gData.Surfaces[i].Vertices.Length; ++vi)
                {
                    Assert.Equal(rawSurfaces[i].Buffers.Positions[3 * vi], gData.Surfaces[i].Vertices[vi].X);
                    Assert.Equal(rawSurfaces[i].Buffers.Positions[3 * vi + 1], gData.Surfaces[i].Vertices[vi].Y);
                    Assert.Equal(rawSurfaces[i].Buffers.Positions[3 * vi + 2], gData.Surfaces[i].Vertices[vi].Z);
                }
            }

            // Non-manifold DPolyMesh (3 triangles sharing edge 0-1) preserves all 3 faces across groups via SplitVertices.
            var nmPoly = new DPolyMesh();
            nmPoly.AppendVertex(0, 0, 0);
            nmPoly.AppendVertex(1, 0, 0);
            nmPoly.AppendVertex(0, 1, 0);
            nmPoly.AppendVertex(0, -1, 0);
            nmPoly.AppendVertex(0, 0, 1);
            nmPoly.AppendTriangle(0, 1, 2, group: 10);
            nmPoly.AppendTriangle(0, 1, 3, group: 20);
            nmPoly.AppendTriangle(0, 1, 4, group: 30);
            GodotMeshData nmData = nmPoly.ToGodotMeshData();
            Assert.Equal(3, nmData.Surfaces.Count);
            Assert.Equal(new[] { 10, 20, 30 }, new[] { nmData.Surfaces[0].FaceGroupId, nmData.Surfaces[1].FaceGroupId, nmData.Surfaces[2].FaceGroupId });
            Assert.Equal(3, nmData.TotalTriangleCount);
        }

        [Fact]
        public void SolidBooleanPipeline_CutHoleAndRefusal_MatchesGuideExample()
        {
            DMesh3 block = new TrivialBox3Generator
            {
                Box = new Box3d(Vector3d.Zero, new Vector3d(1.0, 1.0, 1.0))
            }.Generate().MakeDMesh();

            DMesh3 cutter = new CappedCylinderGenerator
            {
                BaseRadius = 0.4f,
                TopRadius = 0.4f,
                Height = 3.0f,
                Slices = 32,
                NoSharedVertices = false
            }.Generate().MakeDMesh();
            MeshTransforms.Translate(cutter, new Vector3d(0.0, -1.5, 0.0));

            var okPipe = new SolidBooleanPipeline(block, cutter, ExactMeshBoolean.Operations.Difference);
            Assert.True(okPipe.Compute());
            Assert.Equal(SolidBooleanPipeline.PipelineStatus.Success, okPipe.Status);
            Assert.Equal(SolidBooleanResultKind.Solid, okPipe.Report.ResultKind);
            Assert.NotNull(okPipe.Result);

            // Recompute normals after SolidBooleanPipeline (as shown in README) so every corner normal points outward.
            MeshNormals.QuickCompute(okPipe.Result);
            GodotMeshData cutData = okPipe.Result.ToGodotMeshData();
            Assert.Single(cutData.Surfaces);
            Assert.True(cutData.TotalTriangleCount > 0);
            GodotSurfaceData cutSurf = cutData.Surfaces[0];
            Assert.NotNull(cutSurf.Normals);
            for (int i = 0; i < cutSurf.Indices.Length; i += 3)
            {
                // Godot CW winding: (c - a) x (b - a) points outward.
                int ia = cutSurf.Indices[i], ib = cutSurf.Indices[i + 1], ic = cutSurf.Indices[i + 2];
                Vector3d pa = cutSurf.Vertices[ia].ToG3d();
                Vector3d pb = cutSurf.Vertices[ib].ToG3d();
                Vector3d pc = cutSurf.Vertices[ic].ToG3d();
                Vector3d faceN = (pc - pa).Cross(pb - pa).Normalized;
                Assert.True(faceN.Dot(cutSurf.Normals![ia].ToG3d()) > 0.0, $"tri {i / 3} corner 0 normal not aligned with outward face normal");
                Assert.True(faceN.Dot(cutSurf.Normals[ib].ToG3d()) > 0.0, $"tri {i / 3} corner 1 normal not aligned with outward face normal");
                Assert.True(faceN.Dot(cutSurf.Normals[ic].ToG3d()) > 0.0, $"tri {i / 3} corner 2 normal not aligned with outward face normal");
            }

            // Round-trip through GodotMeshData stays closed, manifold, finite, and preserves the cut volume.
            DMesh3 roundTrip = cutData.ToDMesh3();
            Assert.Equal("", MeshRobustRepair.NotCleanReason(roundTrip, checkSelfIntersections: true));
            double expectedVol = 8.0 - 2.0 * (32 * 0.5 * 0.4 * 0.4 * Math.Sin(2.0 * Math.PI / 32));
            Assert.InRange(Math.Abs(SignedVolume(roundTrip, Vector3d.Zero) - expectedVol), 0.0, 1e-4);

            Vector3[] colliderSoup = GodotCollisionData.ToConcaveTriangleSoup(okPipe.Result);
            Assert.Equal(3 * okPipe.Result.TriangleCount, colliderSoup.Length);

            // EmptyExact case: oversized cutter removes the entire block cleanly (0 triangles -> clear mesh & collider).
            DMesh3 giantCutter = new TrivialBox3Generator
            {
                Box = new Box3d(Vector3d.Zero, new Vector3d(5.0, 5.0, 5.0))
            }.Generate().MakeDMesh();
            var emptyPipe = new SolidBooleanPipeline(block, giantCutter, ExactMeshBoolean.Operations.Difference);
            Assert.True(emptyPipe.Compute());
            Assert.Equal(SolidBooleanResultKind.EmptyExact, emptyPipe.Report.ResultKind);
            Assert.NotNull(emptyPipe.Result);
            Assert.Equal(0, emptyPipe.Result.TriangleCount);
            Assert.Empty(emptyPipe.Result.ToGodotMeshData().Surfaces);

            // Refusal case: open cutter inside the block refuses cleanly without returning a mesh.
            DMesh3 openCutter = new TrivialBox3Generator
            {
                Box = new Box3d(Vector3d.Zero, new Vector3d(0.4, 0.4, 0.4))
            }.Generate().MakeDMesh();
            openCutter.RemoveTriangle(0);

            var badPipe = new SolidBooleanPipeline(block, openCutter, ExactMeshBoolean.Operations.Difference)
            {
                RepairOnRefusal = false
            };
            Assert.False(badPipe.Compute());
            Assert.Equal(SolidBooleanPipeline.PipelineStatus.OpenInput, badPipe.Status);
            Assert.Equal(SolidBooleanResultKind.None, badPipe.Report.ResultKind);
            Assert.Null(badPipe.Result);
            Assert.False(string.IsNullOrWhiteSpace(badPipe.Error));
        }

        [Fact]
        public void ComputedNormals_SparseDeletedVertices_AndMultiGroup_MapToCorrectVertexIds()
        {
            // Build a mesh WITHOUT vertex normals where low vertex IDs (0..7) are deleted and surviving vertices
            // live at higher IDs (8..15), plus a second face group at 16..18 with opposite normal direction.
            // Kills any mutation indexing computedNormals[i] instead of computedNormals[vMap[i]].
            var mesh = new DMesh3(bWantNormals: false, bWantColors: false, bWantUVs: false, bWantTriGroups: true);
            DMesh3 deletedBox = new TrivialBox3Generator { Box = new Box3d(new Vector3d(-10, 0, 0), new Vector3d(1, 1, 1)) }.Generate().MakeDMesh();
            DMesh3 keptBox = new TrivialBox3Generator { Box = new Box3d(new Vector3d(10, 0, 0), new Vector3d(1, 1, 1)) }.Generate().MakeDMesh();
            keptBox.DiscardVertexNormals();
            deletedBox.DiscardVertexNormals();

            new MeshEditor(mesh).AppendMesh(deletedBox);
            new MeshEditor(mesh).AppendMesh(keptBox);

            // Delete all triangles and vertices of the first box (IDs 0..7) so vertex IDs start at 8.
            foreach (int tid in new System.Collections.Generic.List<int>(mesh.TriangleIndices()))
            {
                Index3i tv = mesh.GetTriangle(tid);
                if (mesh.GetVertex(tv.a).x < 0.0)
                    mesh.RemoveTriangle(tid, bRemoveIsolatedVertices: true);
                else
                    mesh.SetTriangleGroup(tid, 10);
            }
            Assert.False(mesh.IsCompact);
            Assert.False(mesh.IsVertex(0));
            Assert.False(mesh.HasVertexNormals);

            // Append a second group (group 20) facing strictly -Z while a live dummy group (group 5) faces strictly +Z.
            int a0 = mesh.AppendVertex(new Vector3d(0, 0, 5));
            int a1 = mesh.AppendVertex(new Vector3d(1, 0, 5));
            int a2 = mesh.AppendVertex(new Vector3d(0, 1, 5));
            mesh.AppendTriangle(a0, a1, a2, gid: 5); // +Z normal

            int b0 = mesh.AppendVertex(new Vector3d(0, 0, -5));
            int b1 = mesh.AppendVertex(new Vector3d(0, 1, -5));
            int b2 = mesh.AppendVertex(new Vector3d(1, 0, -5));
            mesh.AppendTriangle(b0, b1, b2, gid: 20); // -Z normal

            // Single-surface export: surviving box vertices at IDs 8..15 must have unit outward normals (not zero from deleted IDs 0..7).
            GodotMeshData single = mesh.ToGodotMeshData(new GodotMeshExportOptions { SplitByFaceGroups = false, ComputeNormalsIfMissing = true });
            GodotSurfaceData s0 = single.Surfaces[0];
            Assert.NotNull(s0.Normals);
            for (int i = 0; i < s0.Vertices.Length; ++i)
            {
                Vector3 n = s0.Normals![i];
                Assert.InRange(n.Length(), 0.99f, 1.01f);
                if (s0.Vertices[i].X > 5.0f)
                {
                    Vector3 dir = s0.Vertices[i] - new Vector3(10.0f, 0.0f, 0.0f);
                    Assert.True(dir.Dot(n) > 0.5f, $"sparse vertex {i} has wrong computed normal {n}");
                }
            }

            // Multi-surface export: group 5 -> +Z, group 10 -> outward box, group 20 -> -Z.
            GodotMeshData split = mesh.ToGodotMeshData(new GodotMeshExportOptions { SplitByFaceGroups = true, ComputeNormalsIfMissing = true });
            Assert.Equal(3, split.Surfaces.Count);
            Assert.Equal(5, split.Surfaces[0].FaceGroupId);
            Assert.All(split.Surfaces[0].Normals!, n => Assert.InRange(n.Z, 0.99f, 1.01f));
            Assert.Equal(20, split.Surfaces[2].FaceGroupId);
            Assert.All(split.Surfaces[2].Normals!, n => Assert.InRange(n.Z, -1.01f, -0.99f));
        }

        [Fact]
        public void ValidateSurfaceCount_Enforces256Limit_AndGroupSurfaceNameRoundTrips()
        {
            static GodotSurfaceData MakeTriSurface(int gid) => new GodotSurfaceData(
                new[] { Vector3.Zero, Vector3.Right, Vector3.Up },
                new[] { 0, 2, 1 },
                faceGroupId: gid);

            static GodotSurfaceData MakeEmptySurface(int gid) => new GodotSurfaceData(
                Array.Empty<Vector3>(),
                Array.Empty<int>(),
                faceGroupId: gid);

            // Exactly 256 non-empty surfaces (+ extra empty ones) are accepted.
            var okList = new System.Collections.Generic.List<GodotSurfaceData>(260);
            for (int i = 0; i < GodotResourceExtensions.MaxArrayMeshSurfaces; ++i)
                okList.Add(MakeTriSurface(i));
            for (int i = 0; i < 4; ++i)
                okList.Add(MakeEmptySurface(1000 + i));
            Assert.Equal(256, GodotResourceExtensions.ValidateSurfaceCount(new GodotMeshData(okList)));

            // 257 and 400 non-empty face groups throw with SplitByFaceGroups = false hint.
            okList.Add(MakeTriSurface(256));
            var ex257 = Assert.Throws<InvalidOperationException>(() => GodotResourceExtensions.ValidateSurfaceCount(new GodotMeshData(okList)));
            Assert.Contains("256", ex257.Message);
            Assert.Contains("SplitByFaceGroups = false", ex257.Message);

            // Build a 400-group DMesh3: default SplitByFaceGroups=true fails surface cap, SplitByFaceGroups=false succeeds with all 400 triangles.
            var manyGroups = new DMesh3(bWantNormals: false, bWantColors: false, bWantUVs: false, bWantTriGroups: true);
            for (int g = 0; g < 400; ++g)
            {
                int v0 = manyGroups.AppendVertex(new Vector3d(g * 2.0, 0, 0));
                int v1 = manyGroups.AppendVertex(new Vector3d(g * 2.0 + 1.0, 0, 0));
                int v2 = manyGroups.AppendVertex(new Vector3d(g * 2.0, 1.0, 0));
                manyGroups.AppendTriangle(v0, v1, v2, gid: g);
            }
            GodotMeshData split400 = manyGroups.ToGodotMeshData();
            Assert.Equal(400, split400.Surfaces.Count);
            Assert.Throws<InvalidOperationException>(() => GodotResourceExtensions.ValidateSurfaceCount(split400));

            GodotMeshData merged400 = manyGroups.ToGodotMeshData(new GodotMeshExportOptions { SplitByFaceGroups = false });
            Assert.Equal(1, GodotResourceExtensions.ValidateSurfaceCount(merged400));
            Assert.Equal(400, merged400.TotalTriangleCount);

            // Group surface name formatting / parsing round-trips positive, zero, and negative group IDs.
            foreach (int gid in new[] { int.MinValue, -42, 0, 7, 100, int.MaxValue })
            {
                string name = GodotResourceExtensions.FormatGroupSurfaceName(gid);
                Assert.True(GodotResourceExtensions.TryParseGroupSurfaceName(name, out int parsed));
                Assert.Equal(gid, parsed);
            }
            Assert.False(GodotResourceExtensions.TryParseGroupSurfaceName(null, out _));
            Assert.False(GodotResourceExtensions.TryParseGroupSurfaceName("", out _));
            Assert.False(GodotResourceExtensions.TryParseGroupSurfaceName("custom_surface", out _));
            Assert.False(GodotResourceExtensions.TryParseGroupSurfaceName("group_abc", out _));
        }
    }
}
