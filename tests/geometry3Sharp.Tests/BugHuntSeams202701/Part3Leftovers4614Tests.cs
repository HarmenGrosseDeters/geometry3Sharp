using System;
using System.Globalization;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntSeams202701
{
    /// <summary>
    /// Red tests for Part 3 of the 2027-01 seam bug hunt (Issue #4614 leftovers on origin/master).
    /// Each test targets one distinct adversarially verified cause on origin/master
    /// (d7dd93a3a2258617ecbfea8c3a5ea481f67ca636), using ordinary finite inputs and
    /// independent expected values.
    /// </summary>
    public class Part3Leftovers4614Tests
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

        static void AppendUnweldedBox(DMesh3 mesh, double x0, double y0, double z0, double x1, double y1, double z1, bool inward = false)
        {
            Vector3d[] c = {
                new Vector3d(x0, y0, z0), new Vector3d(x1, y0, z0),
                new Vector3d(x1, y1, z0), new Vector3d(x0, y1, z0),
                new Vector3d(x0, y0, z1), new Vector3d(x1, y0, z1),
                new Vector3d(x1, y1, z1), new Vector3d(x0, y1, z1)
            };
            int[,] tris = {
                { 0, 2, 1 }, { 0, 3, 2 },
                { 4, 5, 6 }, { 4, 6, 7 },
                { 0, 1, 5 }, { 0, 5, 4 },
                { 3, 7, 6 }, { 3, 6, 2 },
                { 0, 4, 7 }, { 0, 7, 3 },
                { 1, 2, 6 }, { 1, 6, 5 }
            };
            for (int i = 0; i < tris.GetLength(0); ++i) {
                int a = mesh.AppendVertex(c[tris[i, 0]]);
                int b = mesh.AppendVertex(c[tris[i, inward ? 2 : 1]]);
                int d = mesh.AppendVertex(c[tris[i, inward ? 1 : 2]]);
                mesh.AppendTriangle(a, b, d);
            }
        }

        static double SignedVolume(DMesh3 mesh)
        {
            double vol6 = 0.0;
            foreach (int tid in mesh.TriangleIndices()) {
                Index3i tv = mesh.GetTriangle(tid);
                Vector3d a = mesh.GetVertex(tv.a);
                Vector3d b = mesh.GetVertex(tv.b);
                Vector3d c = mesh.GetVertex(tv.c);
                vol6 += a.Dot(b.Cross(c));
            }
            return vol6 / 6.0;
        }

        // =====================================================================
        // Finding 1 (P3-01, #4614 line 31):
        // SparseCholesky.Add after Factorize() fails to clear factored, leaving
        // IsValid == true and Solve() silently returning the stale factor's solution.
        // =====================================================================
        [Fact]
        public void P3_01_SparseCholesky_AddAfterFactorize_MustInvalidateAndRejectStaleSolve()
        {
            var chol = new SparseCholesky(2);
            chol.Add(0, 0, 4.0);
            chol.Add(1, 1, 4.0);
            Assert.True(chol.Factorize());
            Assert.True(chol.IsValid);

            // Mutate A from diag(4, 4) to diag(8, 4) without calling Factorize() again.
            chol.Add(0, 0, 4.0);

            // Matrix has changed since the last Factorize(): IsValid must be false and
            // Solve() must throw InvalidOperationException rather than returning stale [2, 2]
            // (exact solution for diag(8, 4) * x = [8, 8] is [1, 2]).
            Assert.False(chol.IsValid);
            var x = new double[2];
            Assert.Throws<InvalidOperationException>(() => chol.Solve(new[] { 8.0, 8.0 }, x));
        }

        // =====================================================================
        // Finding 2 (P3-04, #4614 line 84 & Comment 3, F10):
        // MeshWindingNumberSolidify called directly on an unwelded triangle soup
        // drops an inside-out box silently (Compute() == true, ResultReason == "").
        // =====================================================================
        [Fact]
        public void P3_02_MeshWindingNumberSolidify_UnweldedSoupWithInwardBox_MustPreserveBothBoxes()
        {
            var soup = new DMesh3(MeshComponents.None);
            // Box 1: outward [0, 2]^3 (exact volume = 8), 36 unshared vertices
            AppendUnweldedBox(soup, 0, 0, 0, 2, 2, 2, inward: false);
            // Box 2: inward [4, 5] x [0, 1]^2 (exact volume = 1), 36 unshared vertices
            AppendUnweldedBox(soup, 4, 0, 0, 5, 1, 1, inward: true);

            var op = new MeshWindingNumberSolidify(soup);
            bool ok = op.Compute();

            Assert.True(ok);
            Assert.NotNull(op.Result);

            // Independent expectation from solid-angle nonzero rule: 2 closed components,
            // total volume = 2^3 + 1^3 = 9.0. On master, ResultReason == "" yet Box 2 is
            // silently dropped (1 component, volume ~8.0).
            var cc = new MeshConnectedComponents(op.Result);
            cc.FindConnectedT();
            double vol = SignedVolume(op.Result);

            Assert.Equal(2, cc.Count);
            Assert.InRange(vol, 8.5, 9.5);
        }

        // =====================================================================
        // Finding 3 (P3-03, #4614 line 39):
        // ShellNesting.lies_inside checks only triangles[0]'s centroid and discards
        // shell.Winding's bool return value, missing an enclosed tet touching z = 1.
        // =====================================================================
        [Fact]
        public void P3_03_ShellNesting_EnclosedTetWithFirstTriOnTopFace_MustDetectNesting()
        {
            var mesh = MakeBox(0, 0, 0, 1, 1, 1, inward: false);

            // Disjoint-ID closed outward tetrahedron inscribed in [0, 1]^3 (volume 1/24 > 0):
            // all 4 vertices lie on boundary faces of [0, 1]^3 and triangles[0] lies on z = 1.
            int v0 = mesh.AppendVertex(new Vector3d(0.25, 0.25, 1.0));
            int v1 = mesh.AppendVertex(new Vector3d(0.75, 0.25, 1.0));
            int v2 = mesh.AppendVertex(new Vector3d(0.50, 0.75, 1.0));
            int v3 = mesh.AppendVertex(new Vector3d(0.50, 0.50, 0.0));
            mesh.AppendTriangle(v0, v1, v2); // triangles[0]: centroid (0.5, 5/12, 1.0) on z = 1
            mesh.AppendTriangle(v1, v0, v3);
            mesh.AppendTriangle(v2, v1, v3);
            mesh.AppendTriangle(v0, v2, v3);

            ShellNesting nesting = ShellNesting.Of(mesh);

            // By convexity, T is strictly inside [0, 1]^3 except for its 4 boundary vertices
            // and top face -> PairCount must be 1 (and matches the 180-deg rotated mesh).
            Assert.Equal(2, nesting.PartCount);
            Assert.Equal(1, nesting.PairCount);
        }

        // =====================================================================
        // Finding 4 (P3-02, #4614 line 40):
        // MeshDeviation.SignedDistance uses CachedBounds including isolated unused
        // vertices, inflating degenerateArea above the real triangle areas and
        // silently flipping the signed distance on an open sheet.
        // =====================================================================
        [Fact]
        public void P3_04_MeshDeviation_OpenSheetWithFarIsolatedVertex_MustPreserveSign()
        {
            // Open flat +Z-facing unit square [0, 1]^2 x {0} (two triangles of area 0.5 each)
            var refMesh = new DMesh3(MeshComponents.None);
            int v0 = refMesh.AppendVertex(new Vector3d(0, 0, 0));
            int v1 = refMesh.AppendVertex(new Vector3d(1, 0, 0));
            int v2 = refMesh.AppendVertex(new Vector3d(1, 1, 0));
            int v3 = refMesh.AppendVertex(new Vector3d(0, 1, 0));
            refMesh.AppendTriangle(v0, v1, v2);
            refMesh.AppendTriangle(v0, v2, v3);

            // Isolated unused vertex (part of no triangle) with ordinary coordinate 2e6:
            // inflates CachedBounds.DiagonalLength >= 2e6 so degenerateArea >= 4.0 > 0.5.
            refMesh.AppendVertex(new Vector3d(2e6, 0, 0));

            var query = MakeBox(0, 0, -1, 1, 1, 0);
            var dev = new MeshDeviation(query, refMesh); // default Sign = Signs.PseudoNormal

            // Point (0.5, 0.5, -0.5) lies 0.5 behind the +Z-facing square -> exact signed distance -0.5.
            double sd = dev.SignedDistance(new Vector3d(0.5, 0.5, -0.5), out Vector3d closest, out int tid);

            Assert.True(tid != DMesh3.InvalidID);
            Assert.Equal(-0.5, sd, 9);
        }

        // =====================================================================
        // Finding 5 (P3-11, #4614 line 42):
        // RemoveOccludedTriangles.Apply checks Spatial != null && testAgainstMesh == Mesh
        // without checking Spatial.Mesh == Mesh && Spatial.IsValid, silently deleting an
        // entire standalone cube after op.Mesh is reassigned.
        // =====================================================================
        [Fact]
        public void P3_05_RemoveOccludedTriangles_ReassignedMeshWithPrebuiltSpatial_MustNotDeleteStandaloneCube()
        {
            var mesh1 = MakeBox(0, 0, 0, 10, 10, 10);
            var spatial1 = new DMeshAABBTree3(mesh1, true);
            var op = new RemoveOccludedTriangles(mesh1, spatial1);
            Assert.True(op.Apply());
            Assert.Empty(op.RemovedT);

            // Reuse the operator on a standalone convex cube [3, 7]^3 with 0 occluded faces.
            var mesh2 = MakeBox(3, 3, 3, 7, 7, 7);
            op.Mesh = mesh2;
            bool ok = op.Apply();

            Assert.True(ok);
            Assert.False(op.RemoveFailed);
            // Independent expectation: convex cube [3, 7]^3 has 0 occluded triangles -> all 12 remain.
            // On master, spatial1 (for [0, 10]^3) is reused silently and all 12 triangles are deleted.
            Assert.Empty(op.RemovedT);
            Assert.Equal(12, mesh2.TriangleCount);
        }

        // =====================================================================
        // Finding 6 (P3-05, #4614 line 18):
        // PackedSparseMatrix[r, c] = value mutates one entry without clearing
        // IsSymmetric, so Square() silently computes A * A^T instead of A * A.
        // =====================================================================
        [Fact]
        public void P3_06_PackedSparseMatrix_SetOffDiagonalThenSquare_MustEqualMatrixSquare()
        {
            var d = new DenseMatrix(2, 2);
            d[0, 0] = 1.0; d[0, 1] = 2.0;
            d[1, 0] = 2.0; d[1, 1] = 3.0;

            PackedSparseMatrix a = PackedSparseMatrix.FromDense(d, bSymmetric: true);
            a.Sort();

            // Mutate (0, 1) from 2 to 5 so A = [[1, 5], [2, 3]] (non-symmetric).
            a[0, 1] = 5.0;

            PackedSparseMatrix a2 = a.Square();

            // Hand-computed exact A^2 = [[1*1+5*2, 1*5+5*3], [2*1+3*2, 2*5+3*3]] = [[11, 20], [8, 19]].
            // On master, stale IsSymmetric == true makes Square() return A * A^T = [[26, 17], [17, 13]].
            Assert.Equal(11.0, a2[0, 0], 12);
            Assert.Equal(20.0, a2[0, 1], 12);
            Assert.Equal(8.0, a2[1, 0], 12);
            Assert.Equal(19.0, a2[1, 1], 12);
        }

        // =====================================================================
        // Finding 7 (P3-07A, #4614 line 65):
        // DVector<T>.GetBytes() uses Marshal.SizeOf<T>() (bool -> 4, char -> 1)
        // with Buffer.BlockCopy, returning 12 bytes for 3 bools and silently
        // truncating 50% of DVector<char>.
        // =====================================================================
        [Fact]
        public void P3_07_DVector_GetBytes_BoolAndChar_MustMatchManagedPrimitiveSizes()
        {
            var vb = new DVector<bool>();
            vb.Add(true);
            vb.Add(false);
            vb.Add(true);
            byte[] boolBytes = vb.GetBytes();

            // CLR sizeof(bool) == 1 -> 3 elements = 3 bytes [1, 0, 1].
            Assert.Equal(new byte[] { 1, 0, 1 }, boolBytes);

            var vc = new DVector<char>();
            vc.Add('A');
            vc.Add('B');
            vc.Add('C');
            byte[] charBytes = vc.GetBytes();

            // CLR sizeof(char) == 2 (UTF-16) -> 3 elements = 6 bytes, not truncated 3 bytes.
            Assert.Equal(6, charBytes.Length);
        }

        // =====================================================================
        // Finding 8 (P3-07B, #4614 line 79):
        // Locale-dependent conversion & formatting: under de-DE,
        // DVector<string>.GetBufferCast<double>() silently parses "1.5" as 15.0
        // and Util.ToSecMilli formats 1.5 s as "1,50000".
        // =====================================================================
        [Fact]
        public void P3_08_LocaleIndependence_DVectorGetBufferCastAndUtilToSecMilli_MustUseInvariantCulture()
        {
            CultureInfo prev = CultureInfo.CurrentCulture;
            try {
                CultureInfo.CurrentCulture = CultureInfo.GetCultureInfo("de-DE");

                var vs = new DVector<string>(new[] { "1.5" });
                double[] parsed = vs.GetBufferCast<double>();
                string formatted = Util.ToSecMilli(TimeSpan.FromSeconds(1.5));

                // Independent expectation: invariant-culture parsing of "1.5" is 1.5 (not 15.0),
                // and invariant formatting of 1.5 s uses decimal dot "1.50000" (not "1,50000").
                Assert.Equal(1.5, parsed[0], 12);
                Assert.Equal("1.50000", formatted);
            } finally {
                CultureInfo.CurrentCulture = prev;
            }
        }

        // =====================================================================
        // Finding 9 (P3-12, #4614 line 66):
        // MeshUtil.ScaleMesh omits vertex normal transformation (// TODO: normals)
        // and does not reverse triangle orientation under mirror scale.
        // =====================================================================
        [Fact]
        public void P3_09_MeshUtil_ScaleMesh_NonUniformAndMirror_MustUpdateNormalsAndOrientation()
        {
            // 1) Non-uniform scale (1, 4, 1) on triangle (1,0,0),(0,1,0),(0,0,1) with normal (1,1,1)/sqrt(3):
            //    exact inverse-transpose unit normal is (4, 1, 4) / sqrt(33).
            var tri = new DMesh3(MeshComponents.VertexNormals);
            Vector3f n0 = new Vector3f(1, 1, 1).Normalized;
            int v0 = tri.AppendVertex(new NewVertexInfo(new Vector3d(1, 0, 0), n0));
            int v1 = tri.AppendVertex(new NewVertexInfo(new Vector3d(0, 1, 0), n0));
            int v2 = tri.AppendVertex(new NewVertexInfo(new Vector3d(0, 0, 1), n0));
            tri.AppendTriangle(v0, v1, v2);

            MeshUtil.ScaleMesh(tri, Frame3f.Identity, new Vector3f(1, 4, 1));

            Vector3f expectedN = new Vector3f(4, 1, 4).Normalized;
            Vector3f actualN = tri.GetVertexNormal(v0);
            Assert.True(actualN.Distance(expectedN) < 1e-5f,
                $"Expected inverse-transpose normal {expectedN}, got stale {actualN}");

            // 2) Mirror scale (-1, 1, 1) on closed outward unit cube [0, 1]^3:
            //    must keep positive outward signed volume +1.0 (not inside-out -1.0).
            var cube = MakeBox(0, 0, 0, 1, 1, 1, inward: false, wantNormals: true);
            MeshUtil.ScaleMesh(cube, Frame3f.Identity, new Vector3f(-1, 1, 1));

            Assert.Equal(1.0, SignedVolume(cube), 9);
        }

        // =====================================================================
        // Finding 10 (P3-09B, #4614 line 77):
        // DGraph2 and DGraph3 EnableVertexColors / DiscardVertexColors mutate
        // HasVertexColors and vertex colors without calling updateTimeStamp(false).
        // =====================================================================
        [Fact]
        public void P3_10_DGraph2And3_EnableAndDiscardVertexColors_MustIncrementTimestamp()
        {
            var g2 = new DGraph2();
            int v2 = g2.AppendVertex(Vector2d.Zero);
            int ts2Before = g2.Timestamp;
            int sts2Before = g2.ShapeTimestamp;

            g2.EnableVertexColors(new Vector3f(1, 0, 0));
            Assert.True(g2.HasVertexColors);
            Assert.Equal(new Vector3f(1, 0, 0), g2.GetVertexColor(v2));
            Assert.True(g2.Timestamp > ts2Before, "DGraph2.EnableVertexColors did not increment Timestamp");
            Assert.Equal(sts2Before, g2.ShapeTimestamp);

            int ts2Enabled = g2.Timestamp;
            g2.DiscardVertexColors();
            Assert.False(g2.HasVertexColors);
            Assert.True(g2.Timestamp > ts2Enabled, "DGraph2.DiscardVertexColors did not increment Timestamp");
            Assert.Equal(sts2Before, g2.ShapeTimestamp);

            var g3 = new DGraph3();
            g3.AppendVertex(Vector3d.Zero);
            int ts3Before = g3.Timestamp;
            int sts3Before = g3.ShapeTimestamp;

            g3.EnableVertexColors(new Vector3f(0, 1, 0));
            Assert.True(g3.Timestamp > ts3Before, "DGraph3.EnableVertexColors did not increment Timestamp");
            Assert.Equal(sts3Before, g3.ShapeTimestamp);

            int ts3Enabled = g3.Timestamp;
            g3.DiscardVertexColors();
            Assert.True(g3.Timestamp > ts3Enabled, "DGraph3.DiscardVertexColors did not increment Timestamp");
            Assert.Equal(sts3Before, g3.ShapeTimestamp);
        }
    }
}
