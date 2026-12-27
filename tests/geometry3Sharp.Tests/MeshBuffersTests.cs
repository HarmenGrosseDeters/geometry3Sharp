using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    public class MeshBuffersTests
    {
        static DMesh3 MakeAttributedBox(bool includeGroups = true)
        {
            DMesh3 mesh = new TrivialBox3Generator {
                Box = new Box3d(new Vector3d(1, 2, 3), new Vector3d(1.5, 2.0, 0.75)),
                NoSharedVertices = false
            }.Generate().MakeDMesh();
            mesh.EnableVertexNormals(Vector3f.AxisY);
            mesh.EnableVertexUVs(Vector2f.Zero);
            mesh.EnableVertexColors(Vector3f.One);
            foreach (int vid in mesh.VertexIndices()) {
                Vector3d p = mesh.GetVertex(vid);
                mesh.SetVertexNormal(vid, ((Vector3f)(p - new Vector3d(1, 2, 3))).Normalized);
                mesh.SetVertexUV(vid, new Vector2f((float)(p.x * 0.25), (float)(p.y * 0.5)));
                mesh.SetVertexColor(vid, new Vector3f((float)(0.1 + 0.05 * vid), 0.5f, 0.9f));
            }
            if (includeGroups) {
                mesh.EnableTriangleGroups(0);
                int idx = 0;
                foreach (int tid in mesh.TriangleIndices())
                    mesh.SetTriangleGroup(tid, (idx++ % 3) * 10 + 5);
            }
            return mesh;
        }

        static double SignedVolume(double[] positions, int[] indices)
        {
            double v = 0;
            for (int t = 0; t < indices.Length; t += 3) {
                int ia = 3 * indices[t], ib = 3 * indices[t + 1], ic = 3 * indices[t + 2];
                var a = new Vector3d(positions[ia], positions[ia + 1], positions[ia + 2]);
                var b = new Vector3d(positions[ib], positions[ib + 1], positions[ib + 2]);
                var c = new Vector3d(positions[ic], positions[ic + 1], positions[ic + 2]);
                v += a.Dot(b.Cross(c));
            }
            return v / 6.0;
        }

        static double TriangleAreaSum(float[] positions, int[] indices)
        {
            double area = 0;
            for (int t = 0; t < indices.Length; t += 3) {
                int ia = 3 * indices[t], ib = 3 * indices[t + 1], ic = 3 * indices[t + 2];
                var a = new Vector3d(positions[ia], positions[ia + 1], positions[ia + 2]);
                var b = new Vector3d(positions[ib], positions[ib + 1], positions[ib + 2]);
                var c = new Vector3d(positions[ic], positions[ic + 1], positions[ic + 2]);
                area += 0.5 * (b - a).Cross(c - a).Length;
            }
            return area;
        }

        static void AssertAttributeEquality(DMesh3 expected, DMesh3 actual)
        {
            Assert.Equal("", Invariance.Difference(expected, actual));
            Assert.Equal(expected.HasVertexNormals, actual.HasVertexNormals);
            Assert.Equal(expected.HasVertexUVs, actual.HasVertexUVs);
            Assert.Equal(expected.HasVertexColors, actual.HasVertexColors);
            Assert.Equal(expected.HasTriangleGroups, actual.HasTriangleGroups);
            foreach (int vid in expected.VertexIndices()) {
                if (expected.HasVertexNormals)
                    Assert.Equal(expected.GetVertexNormal(vid), actual.GetVertexNormal(vid));
                if (expected.HasVertexUVs)
                    Assert.Equal(expected.GetVertexUV(vid), actual.GetVertexUV(vid));
                if (expected.HasVertexColors)
                    Assert.Equal(expected.GetVertexColor(vid), actual.GetVertexColor(vid));
            }
            if (expected.HasTriangleGroups) {
                foreach (int tid in expected.TriangleIndices())
                    Assert.Equal(expected.GetTriangleGroup(tid), actual.GetTriangleGroup(tid));
                Assert.True(actual.MaxGroupID >= expected.MaxGroupID);
            }
        }

        [Fact]
        public void RoundTripDouble_CompactAttributedMesh_IsBitIdentical()
        {
            DMesh3 src = MakeAttributedBox();
            CompactMeshBuffersDouble buf = DMesh3Buffers.ToCompactBuffersDouble(src);
            Assert.Equal(src.VertexCount, buf.VertexCount);
            Assert.Equal(src.TriangleCount, buf.TriangleCount);
            Assert.NotNull(buf.Normals);
            Assert.NotNull(buf.UVs);
            Assert.NotNull(buf.Colors);
            Assert.NotNull(buf.FaceGroups);
            Assert.Null(buf.CompactToMeshVertexId);
            Assert.Null(buf.CompactToMeshTriangleId);

            MeshBufferImportResult res = DMesh3Buffers.FromIndexedTriangles(
                buf.Positions, buf.Indices, null,
                buf.Normals, buf.UVs, buf.Colors, buf.FaceGroups);
            Assert.Equal(MeshBufferImportStatus.Success, res.Status);
            Assert.True(res.Succeeded);
            Assert.NotNull(res.Mesh);
            Assert.True(res.Mesh!.CheckValidity(false, FailMode.ReturnOnly));
            AssertAttributeEquality(src, res.Mesh);
        }

        [Fact]
        public void RoundTripDouble_SparseMesh_OmitUnusedAndIdMaps()
        {
            DMesh3 src = MakeAttributedBox();
            // Create sparse IDs and an unused vertex by removing two triangles and one vertex.
            int[] tids = src.TriangleIndices().ToArray();
            src.RemoveTriangle(tids[0], bRemoveIsolatedVertices: false);
            src.RemoveTriangle(tids[3], bRemoveIsolatedVertices: false);
            int isolatedVid = src.AppendVertex(new Vector3d(99, 99, 99));
            int removedVid = src.AppendVertex(new Vector3d(55, 55, 55));
            src.RemoveVertex(removedVid);
            Assert.False(src.IsCompact);

            CompactMeshBuffersDouble withUnused = DMesh3Buffers.ToCompactBuffersDouble(src, new MeshBufferExportOptions {
                IncludeIdMaps = true,
                OmitUnusedVertices = false
            });
            Assert.Equal(src.VertexCount, withUnused.VertexCount);
            Assert.Equal(src.TriangleCount, withUnused.TriangleCount);
            Assert.Contains(isolatedVid, withUnused.CompactToMeshVertexId!);
            Assert.Equal(src.TriangleIndices().ToArray(), withUnused.CompactToMeshTriangleId!);

            DMesh3 compactedRef = new DMesh3(src, bCompact: true);
            MeshBufferImportResult res1 = DMesh3Buffers.FromIndexedTriangles(
                withUnused.Positions, withUnused.Indices, null,
                withUnused.Normals, withUnused.UVs, withUnused.Colors, withUnused.FaceGroups);
            Assert.Equal(MeshBufferImportStatus.Success, res1.Status);
            Assert.True(res1.Mesh!.CheckValidity(false, FailMode.ReturnOnly));
            AssertAttributeEquality(compactedRef, res1.Mesh);

            CompactMeshBuffersDouble withoutUnused = DMesh3Buffers.ToCompactBuffersDouble(src, new MeshBufferExportOptions {
                IncludeIdMaps = true,
                OmitUnusedVertices = true
            });
            Assert.Equal(src.VertexCount - 1, withoutUnused.VertexCount);
            Assert.DoesNotContain(isolatedVid, withoutUnused.CompactToMeshVertexId!);
            MeshBufferImportResult res2 = DMesh3Buffers.FromIndexedTriangles(
                withoutUnused.Positions, withoutUnused.Indices, null,
                withoutUnused.Normals, withoutUnused.UVs, withoutUnused.Colors, withoutUnused.FaceGroups);
            Assert.Equal(MeshBufferImportStatus.Success, res2.Status);
            Assert.True(res2.Mesh!.CheckValidity(false, FailMode.ReturnOnly));
            Assert.Equal(src.TriangleCount, res2.Mesh.TriangleCount);
            Assert.Equal(src.VertexCount - 1, res2.Mesh.VertexCount);
        }

        [Fact]
        public void ExportOptions_ExcludeAttributes_ProducesNullBuffersAndNoComponentsOnReimport()
        {
            DMesh3 src = MakeAttributedBox();
            CompactMeshBuffersDouble buf = DMesh3Buffers.ToCompactBuffersDouble(src, new MeshBufferExportOptions {
                IncludeNormals = false,
                IncludeUVs = false,
                IncludeColors = false,
                IncludeFaceGroups = false
            });
            Assert.Null(buf.Normals);
            Assert.Null(buf.UVs);
            Assert.Null(buf.Colors);
            Assert.Null(buf.FaceGroups);

            MeshBufferImportResult res = DMesh3Buffers.FromIndexedTriangles(buf.Positions, buf.Indices);
            Assert.Equal(MeshBufferImportStatus.Success, res.Status);
            Assert.False(res.Mesh!.HasVertexNormals);
            Assert.False(res.Mesh.HasVertexUVs);
            Assert.False(res.Mesh.HasVertexColors);
            Assert.False(res.Mesh.HasTriangleGroups);
            Assert.True(res.Mesh.CheckValidity(false, FailMode.ReturnOnly));
        }

        [Fact]
        public void FlipTriangleWinding_ReversesSignedVolume_AndDoubleFlipIsBitIdentical()
        {
            DMesh3 src = MakeAttributedBox();
            CompactMeshBuffersDouble ccw = DMesh3Buffers.ToCompactBuffersDouble(src);
            CompactMeshBuffersDouble cw = DMesh3Buffers.ToCompactBuffersDouble(src, new MeshBufferExportOptions {
                FlipTriangleWinding = true
            });
            double vCcw = SignedVolume(ccw.Positions, ccw.Indices);
            double vCw = SignedVolume(cw.Positions, cw.Indices);
            Assert.Equal(-vCcw, vCw, 12);

            MeshBufferImportResult restored = DMesh3Buffers.FromIndexedTriangles(
                cw.Positions, cw.Indices,
                new MeshBufferImportOptions { FlipTriangleWinding = true },
                cw.Normals, cw.UVs, cw.Colors, cw.FaceGroups);
            Assert.Equal(MeshBufferImportStatus.Success, restored.Status);
            Assert.True(restored.Mesh!.CheckValidity(false, FailMode.ReturnOnly));
            AssertAttributeEquality(src, restored.Mesh);
        }

        [Fact]
        public void OriginOffset_AtUtmCoordinates_KeepsSubMillimeterFloatPrecision()
        {
            var utmOffset = new Vector3d(500000, 5600000, 123.5);
            // EdgeVertices = 18 produces > 1,700 vertices (> 5,100 coordinates), crossing multiple DVector 2048-element blocks.
            DMesh3 src = new Sphere3Generator_NormalizedCube { Radius = 2.5, EdgeVertices = 18 }.Generate().MakeDMesh();
            MeshTransforms.Translate(src, utmOffset + new Vector3d(12.345, -7.89, 104.25));

            CompactMeshBuffersFloat direct = DMesh3Buffers.ToCompactBuffersFloat(src);
            CompactMeshBuffersFloat centered = DMesh3Buffers.ToCompactBuffersFloat(src, new MeshBufferExportOptions {
                OriginOffset = utmOffset
            });
            CompactMeshBuffersDouble centeredDouble = DMesh3Buffers.ToCompactBuffersDouble(src, new MeshBufferExportOptions {
                OriginOffset = utmOffset
            });

            MeshBufferImportResult directBack = DMesh3Buffers.FromIndexedTriangles(direct.Positions, direct.Indices);
            MeshBufferImportResult centeredBack = DMesh3Buffers.FromIndexedTriangles(
                centered.Positions, centered.Indices,
                new MeshBufferImportOptions { OriginOffset = utmOffset });
            MeshBufferImportResult centeredDoubleBack = DMesh3Buffers.FromIndexedTriangles(
                centeredDouble.Positions, centeredDouble.Indices,
                new MeshBufferImportOptions { OriginOffset = utmOffset },
                normals: centeredDouble.Normals);

            Assert.True(directBack.Succeeded && centeredBack.Succeeded && centeredDoubleBack.Succeeded);
            double directMaxErr = src.VertexIndices().Max(v => src.GetVertex(v).Distance(directBack.Mesh!.GetVertex(v)));
            double centeredMaxErr = src.VertexIndices().Max(v => src.GetVertex(v).Distance(centeredBack.Mesh!.GetVertex(v)));
            Assert.True(directMaxErr > 0.05, $"expected float UTM precision loss, got {directMaxErr}");
            Assert.True(centeredMaxErr < 1e-4, $"expected sub-millimeter precision with OriginOffset, got {centeredMaxErr}");
            Assert.Equal("", Invariance.Difference(src, centeredDoubleBack.Mesh!));

#if NET8_0_OR_GREATER
            var spanPosD = new double[3 * src.VertexCount];
            var spanPosF = new float[3 * src.VertexCount];
            var spanIdx = new int[3 * src.TriangleCount];
            DMesh3Buffers.CopyCompactBuffers(src, spanPosD.AsSpan(), spanIdx.AsSpan(), originOffset: utmOffset);
            Assert.Equal(centeredDouble.Positions, spanPosD);
            DMesh3Buffers.CopyCompactBuffers(src, spanPosF.AsSpan(), spanIdx.AsSpan(), originOffset: utmOffset);
            Assert.Equal(centered.Positions, spanPosF);
#endif
        }

        [Fact]
        public void ToSurfaceBuffersByGroup_SplitsDeterministically_ConservesTrianglesAndArea()
        {
            DMesh3 mesh = new Sphere3Generator_NormalizedCube { Radius = 1.5, EdgeVertices = 6 }.Generate().MakeDMesh();
            mesh.EnableTriangleGroups(0);
            int[] groupPalette = new[] { 30, -2, 7, 30, 7 };
            int idx = 0;
            foreach (int tid in mesh.TriangleIndices())
                mesh.SetTriangleGroup(tid, groupPalette[idx++ % groupPalette.Length]);

            IReadOnlyList<SurfaceMeshBuffersDouble> surfacesD = DMesh3Buffers.ToSurfaceBuffersByGroupDouble(mesh, new MeshBufferExportOptions {
                IncludeIdMaps = true
            });
            IReadOnlyList<SurfaceMeshBuffersFloat> surfacesF = DMesh3Buffers.ToSurfaceBuffersByGroupFloat(mesh);

            Assert.Equal(new[] { -2, 7, 30 }, surfacesD.Select(s => s.GroupId).ToArray());
            Assert.Equal(new[] { -2, 7, 30 }, surfacesF.Select(s => s.GroupId).ToArray());

            int totalTris = 0;
            double totalAreaF = 0;
            for (int i = 0; i < surfacesD.Count; ++i) {
                CompactMeshBuffersDouble bd = surfacesD[i].Buffers;
                CompactMeshBuffersFloat bf = surfacesF[i].Buffers;
                Assert.Equal(bd.VertexCount, bf.VertexCount);
                Assert.Equal(bd.TriangleCount, bf.TriangleCount);
                totalTris += bd.TriangleCount;

                // All indices in bounds and no unused vertices inside surface
                var used = new bool[bd.VertexCount];
                foreach (int vi in bd.Indices) {
                    Assert.InRange(vi, 0, bd.VertexCount - 1);
                    used[vi] = true;
                }
                Assert.All(used, u => Assert.True(u));
                Assert.All(bd.FaceGroups!, g => Assert.Equal(surfacesD[i].GroupId, g));

                MeshBufferImportResult reimported = DMesh3Buffers.FromIndexedTriangles(
                    bd.Positions, bd.Indices, null, bd.Normals, bd.UVs, bd.Colors, bd.FaceGroups);
                Assert.Equal(MeshBufferImportStatus.Success, reimported.Status);
                Assert.True(reimported.Mesh!.CheckValidity(true, FailMode.ReturnOnly));
                totalAreaF += TriangleAreaSum(bf.Positions, bf.Indices);
            }

            Assert.Equal(mesh.TriangleCount, totalTris);
            Assert.Equal(Invariance.Area(mesh), totalAreaF, 4);

            // Single-group fallback when mesh has no triangle groups
            DMesh3 noGroups = new TrivialBox3Generator { NoSharedVertices = false }.Generate().MakeDMesh();
            Assert.False(noGroups.HasTriangleGroups);
            IReadOnlyList<SurfaceMeshBuffersFloat> single = DMesh3Buffers.ToSurfaceBuffersByGroupFloat(noGroups);
            Assert.Single(single);
            Assert.Equal(0, single[0].GroupId);
            Assert.Equal(noGroups.TriangleCount, single[0].Buffers.TriangleCount);
            Assert.Null(single[0].Buffers.FaceGroups);

            // Empty mesh returns 0 surfaces
            Assert.Empty(DMesh3Buffers.ToSurfaceBuffersByGroupDouble(new DMesh3()));
        }

        [Fact]
        public void ToTriangleSoup_MatchesVerticesAndWindingFlip()
        {
            DMesh3 mesh = new DMesh3();
            int v0 = mesh.AppendVertex(new Vector3d(10, 0, 0));
            int v1 = mesh.AppendVertex(new Vector3d(11, 0, 0));
            int v2 = mesh.AppendVertex(new Vector3d(10, 2, 0));
            mesh.AppendTriangle(v0, v1, v2);

            var offset = new Vector3d(10, 0, 0);
            double[] soupD = DMesh3Buffers.ToTriangleSoupDouble(mesh, flipTriangleWinding: true, originOffset: offset);
            float[] soupF = DMesh3Buffers.ToTriangleSoupFloat(mesh, flipTriangleWinding: true, originOffset: offset);
            Assert.Equal(new double[] { 0, 0, 0, 0, 2, 0, 1, 0, 0 }, soupD);
            Assert.Equal(new float[] { 0, 0, 0, 0, 2, 0, 1, 0, 0 }, soupF);
        }

        [Fact]
        public void ErrorAndEdgeCases_ReturnExpectedStatusesWithoutThrowing()
        {
            // Empty
            MeshBufferImportResult emptyD = DMesh3Buffers.FromIndexedTriangles(Array.Empty<double>(), Array.Empty<int>());
            Assert.Equal(MeshBufferImportStatus.Empty, emptyD.Status);
            Assert.True(emptyD.Succeeded);
            Assert.NotNull(emptyD.Mesh);
            Assert.Equal(0, emptyD.Mesh!.VertexCount);
            Assert.True(emptyD.Mesh.CheckValidity(false, FailMode.ReturnOnly));

            MeshBufferImportResult emptyF = DMesh3Buffers.FromIndexedTriangles(Array.Empty<float>(), Array.Empty<int>());
            Assert.Equal(MeshBufferImportStatus.Empty, emptyF.Status);
            Assert.True(emptyF.Succeeded);

            // Nulls
            Assert.Equal(MeshBufferImportStatus.InvalidInput, DMesh3Buffers.FromIndexedTriangles((double[])null!, Array.Empty<int>()).Status);
            Assert.Equal(MeshBufferImportStatus.InvalidInput, DMesh3Buffers.FromIndexedTriangles(Array.Empty<double>(), null!).Status);

            // Non-multiple of 3
            Assert.Equal(MeshBufferImportStatus.InvalidInput, DMesh3Buffers.FromIndexedTriangles(new double[] { 0, 0 }, Array.Empty<int>()).Status);
            Assert.Equal(MeshBufferImportStatus.InvalidInput, DMesh3Buffers.FromIndexedTriangles(new double[] { 0, 0, 0 }, new[] { 0, 0 }).Status);

            // Mismatched attributes
            double[] pos = { 0, 0, 0, 1, 0, 0, 0, 1, 0 };
            int[] idx = { 0, 1, 2 };
            Assert.Equal(MeshBufferImportStatus.InvalidInput, DMesh3Buffers.FromIndexedTriangles(pos, idx, normals: new float[3]).Status);
            Assert.Equal(MeshBufferImportStatus.InvalidInput, DMesh3Buffers.FromIndexedTriangles(pos, idx, uvs: new float[3]).Status);
            Assert.Equal(MeshBufferImportStatus.InvalidInput, DMesh3Buffers.FromIndexedTriangles(pos, idx, colors: new float[3]).Status);
            Assert.Equal(MeshBufferImportStatus.InvalidInput, DMesh3Buffers.FromIndexedTriangles(pos, idx, faceGroups: new int[2]).Status);

            // Non-finite coordinates and attributes
            Assert.Equal(MeshBufferImportStatus.NonFiniteCoordinates,
                DMesh3Buffers.FromIndexedTriangles(new double[] { double.NaN, 0, 0, 1, 0, 0, 0, 1, 0 }, idx).Status);
            Assert.Equal(MeshBufferImportStatus.NonFiniteCoordinates,
                DMesh3Buffers.FromIndexedTriangles(new float[] { float.PositiveInfinity, 0, 0, 1, 0, 0, 0, 1, 0 }, idx).Status);
            Assert.Equal(MeshBufferImportStatus.NonFiniteCoordinates,
                DMesh3Buffers.FromIndexedTriangles(pos, idx, new MeshBufferImportOptions { OriginOffset = new Vector3d(double.NaN, 0, 0) }).Status);
            Assert.Equal(MeshBufferImportStatus.NonFiniteCoordinates,
                DMesh3Buffers.FromIndexedTriangles(pos, idx, normals: new float[] { 0, 1, 0, float.NaN, 1, 0, 0, 1, 0 }).Status);

            // Out-of-range indices
            Assert.Equal(MeshBufferImportStatus.IndexOutOfRange,
                DMesh3Buffers.FromIndexedTriangles(pos, new[] { 0, 1, 3 }).Status);
            Assert.Equal(MeshBufferImportStatus.IndexOutOfRange,
                DMesh3Buffers.FromIndexedTriangles(pos, new[] { 0, -1, 2 }).Status);

            // Degenerate triangles
            int[] withDegenerate = { 0, 1, 2, 0, 0, 1 };
            MeshBufferImportResult skippedDeg = DMesh3Buffers.FromIndexedTriangles(pos, withDegenerate);
            Assert.Equal(MeshBufferImportStatus.Success, skippedDeg.Status);
            Assert.Equal(1, skippedDeg.SkippedDegenerateTriangles);
            Assert.Equal(1, skippedDeg.Mesh!.TriangleCount);
            Assert.True(skippedDeg.Mesh.CheckValidity(false, FailMode.ReturnOnly));

            MeshBufferImportResult refusedDeg = DMesh3Buffers.FromIndexedTriangles(pos, withDegenerate, new MeshBufferImportOptions {
                SkipDegenerateTriangles = false
            });
            Assert.Equal(MeshBufferImportStatus.InvalidInput, refusedDeg.Status);
        }

        [Fact]
        public void NonManifoldEdge_AllThreePolicies_ProduceExpectedStatusAndValidMeshes()
        {
            // 3 triangles sharing edge (0, 1)
            double[] pos = {
                0, 0, 0,
                1, 0, 0,
                0, 1, 0,
                0, -1, 0,
                0, 0, 1
            };
            int[] indices = {
                0, 1, 2,
                1, 0, 3,
                0, 1, 4
            };

            MeshBufferImportResult refused = DMesh3Buffers.FromIndexedTriangles(pos, indices, new MeshBufferImportOptions {
                NonManifoldPolicy = NonManifoldPolicy.Refuse
            });
            Assert.Equal(MeshBufferImportStatus.NonManifoldEdge, refused.Status);
            Assert.False(refused.Succeeded);
            Assert.Null(refused.Mesh);

            MeshBufferImportResult split = DMesh3Buffers.FromIndexedTriangles(pos, indices, new MeshBufferImportOptions {
                NonManifoldPolicy = NonManifoldPolicy.SplitVertices
            });
            Assert.Equal(MeshBufferImportStatus.Success, split.Status);
            Assert.True(split.SplitNonManifoldVertices > 0);
            Assert.Equal(3, split.Mesh!.TriangleCount);
            Assert.True(split.Mesh.CheckValidity(true, FailMode.ReturnOnly));

            MeshBufferImportResult skipped = DMesh3Buffers.FromIndexedTriangles(pos, indices, new MeshBufferImportOptions {
                NonManifoldPolicy = NonManifoldPolicy.SkipTriangles
            });
            Assert.Equal(MeshBufferImportStatus.Success, skipped.Status);
            Assert.Equal(1, skipped.SkippedNonManifoldTriangles);
            Assert.Equal(2, skipped.Mesh!.TriangleCount);
            Assert.True(skipped.Mesh.CheckValidity(true, FailMode.ReturnOnly));

            // Same-orientation edge collision (0,1,2) + (0,1,3) also refuses under Refuse and repairs under Split/Skip
            int[] badOrient = { 0, 1, 2, 0, 1, 3 };
            Assert.Equal(MeshBufferImportStatus.NonManifoldEdge,
                DMesh3Buffers.FromIndexedTriangles(pos, badOrient).Status);

            MeshBufferImportResult badOrientSplit = DMesh3Buffers.FromIndexedTriangles(pos, badOrient, new MeshBufferImportOptions {
                NonManifoldPolicy = NonManifoldPolicy.SplitVertices
            });
            Assert.Equal(MeshBufferImportStatus.Success, badOrientSplit.Status);
            Assert.Equal(2, badOrientSplit.Mesh!.TriangleCount);
            Assert.True(badOrientSplit.Mesh.CheckValidity(true, FailMode.ReturnOnly));
        }

        [Fact]
        public void HighValenceVertex_RefusesOrDoublesCorrectly()
        {
            const int nTris = 33000; // > short.MaxValue - 1 (32,766)
            int nv = nTris + 2;
            double[] pos = new double[3 * nv];
            pos[0] = 0; pos[1] = 0; pos[2] = 0;
            for (int i = 1; i < nv; ++i) {
                pos[3 * i] = i * 0.001;
                pos[3 * i + 1] = 1.0;
                pos[3 * i + 2] = 0.0;
            }
            int[] idx = new int[3 * nTris];
            for (int t = 0; t < nTris; ++t) {
                idx[3 * t] = 0;
                idx[3 * t + 1] = t + 1;
                idx[3 * t + 2] = t + 2;
            }

            MeshBufferImportResult refused = DMesh3Buffers.FromIndexedTriangles(pos, idx, new MeshBufferImportOptions {
                SplitHighValenceVertices = false
            });
            Assert.Equal(MeshBufferImportStatus.VertexValenceExceeded, refused.Status);

            MeshBufferImportResult doubled = DMesh3Buffers.FromIndexedTriangles(pos, idx, new MeshBufferImportOptions {
                SplitHighValenceVertices = true
            });
            Assert.Equal(MeshBufferImportStatus.Success, doubled.Status);
            Assert.True(doubled.DoubledHighValenceVertices >= 1);
            Assert.Equal(nTris, doubled.Mesh!.TriangleCount);
            Assert.Equal(nv + doubled.DoubledHighValenceVertices, doubled.Mesh.VertexCount);
            Assert.True(doubled.Mesh.CheckValidity(true, FailMode.ReturnOnly));
        }

        [Fact]
        public void LargeParallelImport_MatchesSerialAppendAndIsDeterministic()
        {
            // GridBox3Generator EdgeVertices=62 -> 6 * 61 * 61 * 2 = 44,652 triangles (> ExactMeshEdgeGroups.ParallelFrom / 3)
            DMesh3 src = new GridBox3Generator { EdgeVertices = 62, NoSharedVertices = false }.Generate().MakeDMesh();
            CompactMeshBuffersDouble buf = DMesh3Buffers.ToCompactBuffersDouble(src);

            MeshBufferImportResult r1 = DMesh3Buffers.FromIndexedTriangles(buf.Positions, buf.Indices, null, buf.Normals);
            MeshBufferImportResult r2 = DMesh3Buffers.FromIndexedTriangles(buf.Positions, buf.Indices, null, buf.Normals);
            Assert.Equal(MeshBufferImportStatus.Success, r1.Status);
            Assert.Equal(MeshBufferImportStatus.Success, r2.Status);
            Assert.True(r1.Mesh!.CheckValidity(false, FailMode.ReturnOnly));
            Assert.Equal("", Invariance.Difference(src, r1.Mesh));
            Assert.Equal("", Invariance.Difference(r1.Mesh, r2.Mesh!));
        }

#if NET8_0_OR_GREATER
        [Fact]
        public void SpanOverloads_MatchArrayOverloadsBitForBit()
        {
            DMesh3 src = MakeAttributedBox();
            CompactMeshBuffersDouble bufD = DMesh3Buffers.ToCompactBuffersDouble(src);
            CompactMeshBuffersFloat bufF = DMesh3Buffers.ToCompactBuffersFloat(src);

            MeshBufferImportResult arrD = DMesh3Buffers.FromIndexedTriangles(
                bufD.Positions, bufD.Indices, null, bufD.Normals, bufD.UVs, bufD.Colors, bufD.FaceGroups);
            MeshBufferImportResult spanD = DMesh3Buffers.FromIndexedTriangles(
                bufD.Positions.AsSpan(), bufD.Indices.AsSpan(), null,
                bufD.Normals.AsSpan(), bufD.UVs.AsSpan(), bufD.Colors.AsSpan(), bufD.FaceGroups.AsSpan());
            AssertAttributeEquality(arrD.Mesh!, spanD.Mesh!);

            MeshBufferImportResult arrF = DMesh3Buffers.FromIndexedTriangles(
                bufF.Positions, bufF.Indices, null, bufF.Normals, bufF.UVs, bufF.Colors, bufF.FaceGroups);
            MeshBufferImportResult spanF = DMesh3Buffers.FromIndexedTriangles(
                bufF.Positions.AsSpan(), bufF.Indices.AsSpan(), null,
                bufF.Normals.AsSpan(), bufF.UVs.AsSpan(), bufF.Colors.AsSpan(), bufF.FaceGroups.AsSpan());
            AssertAttributeEquality(arrF.Mesh!, spanF.Mesh!);

            // CopyCompactBuffers on compact and sparse meshes
            foreach (bool makeSparse in new[] { false, true }) {
                DMesh3 m = MakeAttributedBox();
                if (makeSparse) {
                    m.RemoveTriangle(0);
                    m.RemoveVertex(m.AppendVertex(Vector3d.Zero));
                }
                var offset = new Vector3d(1, 2, 3);
                CompactMeshBuffersDouble expD = DMesh3Buffers.ToCompactBuffersDouble(m, new MeshBufferExportOptions {
                    FlipTriangleWinding = true, OriginOffset = offset
                });
                CompactMeshBuffersFloat expF = DMesh3Buffers.ToCompactBuffersFloat(m, new MeshBufferExportOptions {
                    FlipTriangleWinding = true, OriginOffset = offset
                });

                var dstPosD = new double[3 * m.VertexCount];
                var dstIdxD = new int[3 * m.TriangleCount];
                DMesh3Buffers.CopyCompactBuffers(m, dstPosD.AsSpan(), dstIdxD.AsSpan(), flipTriangleWinding: true, originOffset: offset);
                Assert.Equal(expD.Positions, dstPosD);
                Assert.Equal(expD.Indices, dstIdxD);

                var dstPosF = new float[3 * m.VertexCount];
                var dstIdxF = new int[3 * m.TriangleCount];
                DMesh3Buffers.CopyCompactBuffers(m, dstPosF.AsSpan(), dstIdxF.AsSpan(), flipTriangleWinding: true, originOffset: offset);
                Assert.Equal(expF.Positions, dstPosF);
                Assert.Equal(expF.Indices, dstIdxF);

                double[] expSoupD = DMesh3Buffers.ToTriangleSoupDouble(m, flipTriangleWinding: true, originOffset: offset);
                float[] expSoupF = DMesh3Buffers.ToTriangleSoupFloat(m, flipTriangleWinding: true, originOffset: offset);
                var dstSoupD = new double[9 * m.TriangleCount];
                var dstSoupF = new float[9 * m.TriangleCount];
                DMesh3Buffers.CopyTriangleSoup(m, dstSoupD.AsSpan(), flipTriangleWinding: true, originOffset: offset);
                DMesh3Buffers.CopyTriangleSoup(m, dstSoupF.AsSpan(), flipTriangleWinding: true, originOffset: offset);
                Assert.Equal(expSoupD, dstSoupD);
                Assert.Equal(expSoupF, dstSoupF);
            }

            Assert.Throws<ArgumentException>(() => DMesh3Buffers.CopyCompactBuffers(src, new double[1].AsSpan(), new int[3 * src.TriangleCount].AsSpan()));
            Assert.Throws<ArgumentException>(() => DMesh3Buffers.CopyTriangleSoup(src, new double[1].AsSpan()));
        }
#endif

        [Fact]
        public void SimilarityInvariance_Pow2ScalesAreBitIdentical()
        {
            DMesh3 baseMesh = MakeAttributedBox();
            CompactMeshBuffersDouble baseBuf = DMesh3Buffers.ToCompactBuffersDouble(baseMesh);

            foreach (Similarity s in Similarity.All()) {
                DMesh3 transformed = Invariance.Transformed(baseMesh, s);
                CompactMeshBuffersDouble buf = DMesh3Buffers.ToCompactBuffersDouble(transformed);
                MeshBufferImportResult reimported = DMesh3Buffers.FromIndexedTriangles(
                    buf.Positions, buf.Indices, null, buf.Normals, buf.UVs, buf.Colors, buf.FaceGroups);
                Assert.Equal(MeshBufferImportStatus.Success, reimported.Status);
                Assert.True(reimported.Mesh!.CheckValidity(false, FailMode.ReturnOnly));
                Assert.Equal("", Invariance.Difference(transformed, reimported.Mesh));

                if (s.IsExact) {
                    Assert.Equal(baseBuf.Indices, buf.Indices);
                    for (int i = 0; i < buf.Positions.Length; ++i) {
                        double expected = s.Scale * baseBuf.Positions[i];
                        Assert.Equal(
                            BitConverter.DoubleToInt64Bits(expected),
                            BitConverter.DoubleToInt64Bits(buf.Positions[i]));
                    }
                }
            }
        }

        [Fact]
        public void DPolyMeshBuffers_RoundTripTriangulateAndValidation()
        {
            var poly = new DPolyMesh();
            poly.AppendVertex(0, 0, 0);
            poly.AppendVertex(2, 0, 0);
            poly.AppendVertex(2, 2, 0);
            poly.AppendVertex(0, 2, 0);
            poly.AppendVertex(1, 3, 0);
            poly.AppendVertex(0, 3, 0);
            poly.AppendQuad(0, 1, 2, 3, group: 5);
            poly.AppendFace(new[] { 3, 2, 4, 5, 0 }, group: 9);

            CompactPolyMeshBuffersDouble expD = DPolyMeshBuffers.ToCompactBuffersDouble(poly);
            CompactPolyMeshBuffersFloat expF = DPolyMeshBuffers.ToCompactBuffersFloat(poly);
            Assert.Equal(6, expD.VertexCount);
            Assert.Equal(2, expD.FaceCount);
            Assert.Equal(new[] { 0, 4, 9 }, expD.FaceOffsets);
            Assert.Equal(new[] { 5, 9 }, expD.FaceGroups);
            Assert.Equal(expD.FaceIndices, expF.FaceIndices);

            PolyMeshBufferImportResult impD = DPolyMeshBuffers.FromPolygonBuffers(
                expD.Positions, expD.FaceOffsets, expD.FaceIndices, expD.FaceGroups);
            Assert.Equal(PolyMeshBufferImportStatus.Success, impD.Status);
            Assert.True(impD.Succeeded);
            Assert.Empty(impD.Mesh!.Validate().InvalidFaces);
            Assert.Equal(expD.FaceOffsets, impD.Mesh.FaceOffsets.ToArray());
            Assert.Equal(expD.FaceIndices, impD.Mesh.FaceIndices.ToArray());
            Assert.Equal(expD.FaceGroups, impD.Mesh.FaceGroups.ToArray());

            // Double flip restores exact indices
            CompactPolyMeshBuffersDouble flipped = DPolyMeshBuffers.ToCompactBuffersDouble(poly, flipWinding: true);
            PolyMeshBufferImportResult unflipped = DPolyMeshBuffers.FromPolygonBuffers(
                flipped.Positions, flipped.FaceOffsets, flipped.FaceIndices, flipped.FaceGroups, flipWinding: true);
            Assert.Equal(PolyMeshBufferImportStatus.Success, unflipped.Status);
            Assert.Equal(expD.FaceIndices, unflipped.Mesh!.FaceIndices.ToArray());

            // Triangulated export
            CompactMeshBuffersDouble triD = DPolyMeshBuffers.ToTriangulatedBuffersDouble(poly);
            CompactMeshBuffersFloat triF = DPolyMeshBuffers.ToTriangulatedBuffersFloat(poly);
            Assert.Equal(5, triD.TriangleCount); // quad (2) + pentagon (3)
            Assert.Equal(5, triF.TriangleCount);
            Assert.Equal(new[] { 5, 5, 9, 9, 9 }, triD.FaceGroups);

#if NET8_0_OR_GREATER
            PolyMeshBufferImportResult spanRes = DPolyMeshBuffers.FromPolygonBuffers(
                expD.Positions.AsSpan(), expD.FaceOffsets.AsSpan(), expD.FaceIndices.AsSpan(), expD.FaceGroups.AsSpan());
            Assert.Equal(PolyMeshBufferImportStatus.Success, spanRes.Status);
            Assert.Equal(expD.FaceIndices, spanRes.Mesh!.FaceIndices.ToArray());
#endif

            // Error cases
            Assert.Equal(PolyMeshBufferImportStatus.Empty,
                DPolyMeshBuffers.FromPolygonBuffers(Array.Empty<double>(), new[] { 0 }, Array.Empty<int>()).Status);
            Assert.Equal(PolyMeshBufferImportStatus.InvalidInput,
                DPolyMeshBuffers.FromPolygonBuffers((double[])null!, new[] { 0 }, Array.Empty<int>()).Status);
            Assert.Equal(PolyMeshBufferImportStatus.InvalidInput,
                DPolyMeshBuffers.FromPolygonBuffers(expD.Positions, new[] { 0, 2, 9 }, expD.FaceIndices).Status); // <3 verts
            Assert.Equal(PolyMeshBufferImportStatus.InvalidInput,
                DPolyMeshBuffers.FromPolygonBuffers(expD.Positions, new[] { 0, 4, 8 }, new[] { 0, 1, 1, 2, 2, 3, 4, 5 }).Status); // repeated vert
            Assert.Equal(PolyMeshBufferImportStatus.IndexOutOfRange,
                DPolyMeshBuffers.FromPolygonBuffers(expD.Positions, new[] { 0, 3 }, new[] { 0, 1, 99 }).Status);
            Assert.Equal(PolyMeshBufferImportStatus.NonFiniteCoordinates,
                DPolyMeshBuffers.FromPolygonBuffers(new[] { double.NaN, 0, 0, 1, 0, 0, 0, 1, 0 }, new[] { 0, 3 }, new[] { 0, 1, 2 }).Status);

            // Additional DPolyMeshBuffers validation & edge cases
            Assert.Equal(PolyMeshBufferImportStatus.NonFiniteCoordinates,
                DPolyMeshBuffers.FromPolygonBuffers(
                    Array.Empty<double>(), new[] { 0 }, Array.Empty<int>(),
                    rejectNonFinite: true, originOffset: new Vector3d(double.NaN, 0, 0)).Status);
            Assert.Equal(PolyMeshBufferImportStatus.Empty,
                DPolyMeshBuffers.FromPolygonBuffers(
                    Array.Empty<double>(), new[] { 0 }, Array.Empty<int>(),
                    rejectNonFinite: false, originOffset: new Vector3d(double.NaN, 0, 0)).Status);
            Assert.Equal(PolyMeshBufferImportStatus.InvalidInput,
                DPolyMeshBuffers.FromPolygonBuffers(expD.Positions, Array.Empty<int>(), Array.Empty<int>()).Status);
            Assert.Equal(PolyMeshBufferImportStatus.InvalidInput,
                DPolyMeshBuffers.FromPolygonBuffers(expD.Positions, new[] { 1, 4 }, new[] { 0, 1, 2 }).Status);
            Assert.Equal(PolyMeshBufferImportStatus.InvalidInput,
                DPolyMeshBuffers.FromPolygonBuffers(expD.Positions, new[] { 0, 4 }, new[] { 0, 1, 2 }).Status);
            Assert.Equal(PolyMeshBufferImportStatus.InvalidInput,
                DPolyMeshBuffers.FromPolygonBuffers(expD.Positions, new[] { 0, 4, 3 }, new[] { 0, 1, 2 }).Status);
            Assert.Equal(PolyMeshBufferImportStatus.InvalidInput,
                DPolyMeshBuffers.FromPolygonBuffers(expD.Positions, expD.FaceOffsets, expD.FaceIndices, new[] { 1 }).Status);

            // Skipped faces reporting on ToTriangulatedBuffersDouble/Float
            var badPoly = new DPolyMesh();
            badPoly.AppendVertex(0, 0, 0);
            badPoly.AppendVertex(1, 0, 0);
            badPoly.AppendVertex(0, 1, 0);
            badPoly.AppendVertex(1, 1, 0);
            badPoly.AppendVertex(0.5, 0.5, 1);
            badPoly.AppendTriangle(0, 1, 2, group: 1);
            badPoly.AppendTriangle(1, 0, 3, group: 2);
            badPoly.AppendTriangle(0, 1, 4, group: 3); // 3rd triangle on edge (0,1) -> non-manifold skip
            badPoly.AppendFace(new[] { 0, 1 }, group: 4); // <3 verts -> invalid skip
            CompactMeshBuffersDouble triSkippedD = DPolyMeshBuffers.ToTriangulatedBuffersDouble(badPoly, out int skippedD);
            CompactMeshBuffersFloat triSkippedF = DPolyMeshBuffers.ToTriangulatedBuffersFloat(badPoly, out int skippedF);
            Assert.Equal(2, skippedD);
            Assert.Equal(2, skippedF);
            Assert.Equal(2, triSkippedD.TriangleCount);
            Assert.Equal(2, triSkippedF.TriangleCount);
        }

        [Fact]
        public void BulkEdgeOrdering_MatchesSerialAppendTriangle_HighValenceAndScrambled()
        {
            // >32-valence fan around vertex 0 plus scrambled corner vertex order (2, 3, 0)
            const int fanTris = 50;
            int nv = fanTris + 1;
            var pos = new double[3 * nv];
            pos[0] = 0; pos[1] = 0; pos[2] = 0;
            for (int i = 1; i < nv; ++i) {
                pos[3 * i] = i;
                pos[3 * i + 1] = (i & 1) == 0 ? 1.0 : 2.0;
                pos[3 * i + 2] = 0.25 * i;
            }
            var idx = new List<int>(3 * fanTris);
            // Scrambled corner order (k, k+1, 0) around central vertex 0 (valence 50 > 32)
            for (int i = 2; i < fanTris; ++i)
                idx.AddRange(new[] { i, i + 1, 0 });
            idx.AddRange(new[] { fanTris, 1, 0, 1, 2, 0 });
            int[] idxArr = idx.ToArray();

            var serial = new DMesh3();
            for (int v = 0; v < nv; ++v)
                serial.AppendVertex(new Vector3d(pos[3 * v], pos[3 * v + 1], pos[3 * v + 2]));
            for (int t = 0; t < idxArr.Length; t += 3)
                Assert.True(serial.AppendTriangle(idxArr[t], idxArr[t + 1], idxArr[t + 2]) >= 0);

            MeshBufferImportResult bulkArr = DMesh3Buffers.FromIndexedTriangles(pos, idxArr);
            Assert.Equal(MeshBufferImportStatus.Success, bulkArr.Status);
            AssertSerialEdgeParity(serial, bulkArr.Mesh!);

#if NET8_0_OR_GREATER
            MeshBufferImportResult bulkSpan = DMesh3Buffers.FromIndexedTriangles(pos.AsSpan(), idxArr.AsSpan());
            Assert.Equal(MeshBufferImportStatus.Success, bulkSpan.Status);
            AssertSerialEdgeParity(serial, bulkSpan.Mesh!);
#endif
        }

        static void AssertSerialEdgeParity(DMesh3 expected, DMesh3 actual)
        {
            Assert.True(actual.CheckValidity(false, FailMode.ReturnOnly));
            Assert.Equal(expected.MaxEdgeID, actual.MaxEdgeID);
            Assert.Equal(expected.EdgeCount, actual.EdgeCount);
            for (int e = 0; e < expected.MaxEdgeID; ++e) {
                Assert.Equal(expected.GetEdgeV(e), actual.GetEdgeV(e));
                Assert.Equal(expected.GetEdgeT(e), actual.GetEdgeT(e));
            }
            for (int t = 0; t < expected.MaxTriangleID; ++t)
                Assert.Equal(expected.GetTriEdges(t), actual.GetTriEdges(t));
            for (int v = 0; v < expected.MaxVertexID; ++v)
                Assert.Equal(expected.VtxEdgesItr(v).ToArray(), actual.VtxEdgesItr(v).ToArray());
        }

        [Fact]
        public void CopyCompactBuffers_BlockBoundariesAndFastCopy_AreExact()
        {
            int[] vertexCounts = { 683, 1366, 2048 }; // cross DVector 2048 block boundaries at phase 2, phase 1, and exact multiple
            foreach (int nv in vertexCounts) {
                var pos = new double[3 * nv];
                for (int i = 0; i < pos.Length; ++i)
                    pos[i] = (i + 1) * 0.125;
                int nt = nv - 2;
                var idx = new int[3 * nt];
                for (int t = 0; t < nt; ++t) {
                    idx[3 * t] = 0;
                    idx[3 * t + 1] = t + 1;
                    idx[3 * t + 2] = t + 2;
                }
                DMesh3 mesh = DMesh3Buffers.FromIndexedTriangles(pos, idx).Mesh!;

                CompactMeshBuffersDouble cmpD = DMesh3Buffers.ToCompactBuffersDouble(mesh);
                Assert.Equal(pos, cmpD.Positions);
                Assert.Equal(idx, cmpD.Indices);

                var offset = new Vector3d(100.5, -200.25, 300.75);
                CompactMeshBuffersDouble cmpOffD = DMesh3Buffers.ToCompactBuffersDouble(
                    mesh, new MeshBufferExportOptions { OriginOffset = offset, FlipTriangleWinding = true });
                CompactMeshBuffersFloat cmpOffF = DMesh3Buffers.ToCompactBuffersFloat(
                    mesh, new MeshBufferExportOptions { OriginOffset = offset, FlipTriangleWinding = true });
                for (int v = 0; v < nv; ++v) {
                    Assert.Equal(pos[3 * v] - offset.x, cmpOffD.Positions[3 * v]);
                    Assert.Equal(pos[3 * v + 1] - offset.y, cmpOffD.Positions[3 * v + 1]);
                    Assert.Equal(pos[3 * v + 2] - offset.z, cmpOffD.Positions[3 * v + 2]);
                    Assert.Equal((float)(pos[3 * v] - offset.x), cmpOffF.Positions[3 * v]);
                    Assert.Equal((float)(pos[3 * v + 1] - offset.y), cmpOffF.Positions[3 * v + 1]);
                    Assert.Equal((float)(pos[3 * v + 2] - offset.z), cmpOffF.Positions[3 * v + 2]);
                }

#if NET8_0_OR_GREATER
                var copyPosD = new double[3 * nv];
                var copyIdx = new int[3 * nt];
                DMesh3Buffers.CopyCompactBuffers(mesh, copyPosD.AsSpan(), copyIdx.AsSpan(), flipTriangleWinding: false, originOffset: Vector3d.Zero);
                Assert.Equal(pos, copyPosD);
                Assert.Equal(idx, copyIdx);

                var copyPosF = new float[3 * nv];
                DMesh3Buffers.CopyCompactBuffers(mesh, copyPosF.AsSpan(), copyIdx.AsSpan(), flipTriangleWinding: true, originOffset: offset);
                Assert.Equal(cmpOffF.Positions, copyPosF);
                Assert.Equal(cmpOffF.Indices, copyIdx);
#endif
            }
        }

        [Fact]
        public void PolicyImport_PreservesAttributesAndHandlesMultiDoublingAndMaxGroupId()
        {
            double[] pos = {
                0, 0, 0, 1, 0, 0, 0, 1, 0, 0, -1, 0, 0, 0, 1
            };
            int[] idx = {
                0, 1, 2,
                0, 3, 1,
                0, 1, 4 // non-manifold on edge (0, 1)
            };
            float[] nrm = {
                0, 0, 1, 1, 0, 0, 0, 1, 0, 0, -1, 0, 0, 0, 1
            };
            float[] uv = {
                0.1f, 0.2f, 0.3f, 0.4f, 0.5f, 0.6f, 0.7f, 0.8f, 0.9f, 1.0f
            };
            float[] col = {
                1, 0, 0, 0, 1, 0, 0, 0, 1, 1, 1, 0, 0, 1, 1
            };
            int[] grp = { 10, 20, int.MaxValue };

            MeshBufferImportResult splitRes = DMesh3Buffers.FromIndexedTriangles(
                pos, idx, new MeshBufferImportOptions { NonManifoldPolicy = NonManifoldPolicy.SplitVertices },
                nrm, uv, col, grp);
            Assert.Equal(MeshBufferImportStatus.Success, splitRes.Status);
            Assert.Equal(2, splitRes.SplitNonManifoldVertices);
            DMesh3 sm = splitRes.Mesh!;
            Assert.True(sm.CheckValidity(true, FailMode.ReturnOnly));
            Assert.Equal(3, sm.TriangleCount);
            Assert.Equal(10, sm.GetTriangleGroup(0));
            Assert.Equal(20, sm.GetTriangleGroup(1));
            Assert.Equal(int.MaxValue, sm.GetTriangleGroup(2));
            Assert.Equal(int.MaxValue, sm.MaxGroupID);
            // Split copies of vertices 0 and 1 keep original attributes
            Assert.Equal(sm.GetVertexNormal(0), sm.GetVertexNormal(5));
            Assert.Equal(sm.GetVertexUV(0), sm.GetVertexUV(5));
            Assert.Equal(sm.GetVertexColor(0), sm.GetVertexColor(5));

            MeshBufferImportResult skipRes = DMesh3Buffers.FromIndexedTriangles(
                pos, idx, new MeshBufferImportOptions { NonManifoldPolicy = NonManifoldPolicy.SkipTriangles },
                nrm, uv, col, grp);
            Assert.Equal(MeshBufferImportStatus.Success, skipRes.Status);
            Assert.Equal(1, skipRes.SkippedNonManifoldTriangles);
            Assert.Equal(2, skipRes.Mesh!.TriangleCount);
            Assert.Equal(10, skipRes.Mesh.GetTriangleGroup(0));
            Assert.Equal(20, skipRes.Mesh.GetTriangleGroup(1));

            // Multi-doubling high-valence fan (> 2 * 32,766 = 65,532 triangles)
            const int fanTris = 66000;
            int nv = fanTris + 2;
            var fpos = new double[3 * nv];
            var fnrm = new float[3 * nv];
            var fuv = new float[2 * nv];
            var fcol = new float[3 * nv];
            var fidx = new int[3 * fanTris];
            var fgrp = new int[fanTris];
            fnrm[0] = 0; fnrm[1] = 1; fnrm[2] = 0;
            fuv[0] = 0.25f; fuv[1] = 0.75f;
            fcol[0] = 0.5f; fcol[1] = 0.6f; fcol[2] = 0.7f;
            for (int i = 1; i < nv; ++i) {
                fpos[3 * i] = i;
                fpos[3 * i + 1] = 1;
                fnrm[3 * i + 2] = 1;
            }
            for (int t = 0; t < fanTris; ++t) {
                fidx[3 * t] = 0;
                fidx[3 * t + 1] = t + 1;
                fidx[3 * t + 2] = t + 2;
                fgrp[t] = t == fanTris - 1 ? int.MaxValue : (t % 7);
            }
            MeshBufferImportResult dblRes = DMesh3Buffers.FromIndexedTriangles(
                fpos, fidx, new MeshBufferImportOptions { SplitHighValenceVertices = true },
                fnrm, fuv, fcol, fgrp);
            Assert.Equal(MeshBufferImportStatus.Success, dblRes.Status);
            Assert.True(dblRes.DoubledHighValenceVertices >= 2);
            DMesh3 dm = dblRes.Mesh!;
            Assert.True(dm.CheckValidity(true, FailMode.ReturnOnly));
            Assert.Equal(fanTris, dm.TriangleCount);
            Assert.Equal(int.MaxValue, dm.GetTriangleGroup(fanTris - 1));
            Assert.Equal(int.MaxValue, dm.MaxGroupID);
            Assert.Equal(new Vector3f(0, 1, 0), dm.GetVertexNormal(dm.MaxVertexID - 1));
            Assert.Equal(new Vector2f(0.25f, 0.75f), dm.GetVertexUV(dm.MaxVertexID - 1));
            Assert.Equal(new Vector3f(0.5f, 0.6f, 0.7f), dm.GetVertexColor(dm.MaxVertexID - 1));
        }

        [Fact]
        public void SurfacesSparseFlippedOffset_AndValidationGuards()
        {
            DMesh3 sparse = MakeAttributedBox(includeGroups: true);
            int[] toRemove = sparse.TriangleIndices().Where((t, idx) => idx % 4 == 0).ToArray();
            foreach (int tid in toRemove)
                sparse.RemoveTriangle(tid, true);
            var utm = new Vector3d(500000, 5600000, 0);
            MeshTransforms.Translate(sparse, utm);

            var opts = new MeshBufferExportOptions {
                FlipTriangleWinding = true,
                OriginOffset = utm,
                IncludeIdMaps = true
            };
            IReadOnlyList<SurfaceMeshBuffersFloat> surfaces = DMesh3Buffers.ToSurfaceBuffersByGroupFloat(sparse, opts);
            int totalTris = 0;
            foreach (SurfaceMeshBuffersFloat s in surfaces) {
                totalTris += s.Buffers.TriangleCount;
                Assert.NotNull(s.Buffers.CompactToMeshVertexId);
                Assert.NotNull(s.Buffers.CompactToMeshTriangleId);
                foreach (float p in s.Buffers.Positions)
                    Assert.True(Math.Abs(p) < 100f);
                foreach (int i in s.Buffers.Indices)
                    Assert.InRange(i, 0, s.Buffers.VertexCount - 1);
            }
            Assert.Equal(sparse.TriangleCount, totalTris);

            // Isolated vertices only (0 triangles)
            var isolated = new DMesh3();
            isolated.AppendVertex(new Vector3d(1, 2, 3));
            isolated.AppendVertex(new Vector3d(4, 5, 6));
            IReadOnlyList<SurfaceMeshBuffersDouble> isoSurf = DMesh3Buffers.ToSurfaceBuffersByGroupDouble(isolated);
            Assert.Empty(isoSurf);

            // Validation guards: non-finite OriginOffset on empty buffers, invalid policy cast, out-of-range inside degenerate tri
            Assert.Equal(MeshBufferImportStatus.NonFiniteCoordinates,
                DMesh3Buffers.FromIndexedTriangles(
                    Array.Empty<double>(), Array.Empty<int>(),
                    new MeshBufferImportOptions { RejectNonFinite = true, OriginOffset = new Vector3d(double.PositiveInfinity, 0, 0) }).Status);
            Assert.Equal(MeshBufferImportStatus.Empty,
                DMesh3Buffers.FromIndexedTriangles(
                    Array.Empty<double>(), Array.Empty<int>(),
                    new MeshBufferImportOptions { RejectNonFinite = false, OriginOffset = new Vector3d(double.NaN, 0, 0) }).Status);
            Assert.Equal(MeshBufferImportStatus.InvalidInput,
                DMesh3Buffers.FromIndexedTriangles(
                    new double[] { 0, 0, 0, 1, 0, 0, 0, 1, 0 }, new[] { 0, 1, 2 },
                    new MeshBufferImportOptions { NonManifoldPolicy = (NonManifoldPolicy)99 }).Status);
            Assert.Equal(MeshBufferImportStatus.IndexOutOfRange,
                DMesh3Buffers.FromIndexedTriangles(
                    new double[] { 0, 0, 0, 1, 0, 0, 0, 1, 0 }, new[] { -1, -1, 0 }).Status);
        }

        [Fact]
        public void DPolyMeshBuffers_SimilarityInvariance()
        {
            var poly = new DPolyMesh();
            poly.AppendVertex(0, 0, 0);
            poly.AppendVertex(2, 0, 0);
            poly.AppendVertex(2, 2, 0);
            poly.AppendVertex(0, 2, 0);
            poly.AppendQuad(0, 1, 2, 3, group: 7);
            CompactPolyMeshBuffersDouble baseBuf = DPolyMeshBuffers.ToCompactBuffersDouble(poly);

            foreach (Similarity s in Similarity.All()) {
                var tPos = new double[baseBuf.Positions.Length];
                for (int i = 0; i < baseBuf.Positions.Length; i += 3) {
                    Vector3d p = s.Apply(new Vector3d(baseBuf.Positions[i], baseBuf.Positions[i + 1], baseBuf.Positions[i + 2]));
                    tPos[i] = p.x; tPos[i + 1] = p.y; tPos[i + 2] = p.z;
                }
                PolyMeshBufferImportResult imp = DPolyMeshBuffers.FromPolygonBuffers(
                    tPos, baseBuf.FaceOffsets, baseBuf.FaceIndices, baseBuf.FaceGroups);
                Assert.Equal(PolyMeshBufferImportStatus.Success, imp.Status);
                CompactPolyMeshBuffersDouble round = DPolyMeshBuffers.ToCompactBuffersDouble(imp.Mesh!);
                Assert.Equal(baseBuf.FaceOffsets, round.FaceOffsets);
                Assert.Equal(baseBuf.FaceIndices, round.FaceIndices);
                Assert.Equal(baseBuf.FaceGroups, round.FaceGroups);
                if (s.IsExact) {
                    for (int i = 0; i < round.Positions.Length; ++i) {
                        Assert.Equal(
                            BitConverter.DoubleToInt64Bits(tPos[i]),
                            BitConverter.DoubleToInt64Bits(round.Positions[i]));
                    }
                }
            }
        }
    }
}
