using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Linq;
using System.Threading;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    public class SubdivisionTests
    {
        // ---- procedural mesh builders ----

        static DPolyMesh MakeCubePoly()
        {
            var m = new DPolyMesh();
            m.AppendVertex(0, 0, 0);
            m.AppendVertex(1, 0, 0);
            m.AppendVertex(1, 1, 0);
            m.AppendVertex(0, 1, 0);
            m.AppendVertex(0, 0, 1);
            m.AppendVertex(1, 0, 1);
            m.AppendVertex(1, 1, 1);
            m.AppendVertex(0, 1, 1);

            m.AppendQuad(0, 3, 2, 1, 10); // -Z
            m.AppendQuad(4, 5, 6, 7, 11); // +Z
            m.AppendQuad(0, 1, 5, 4, 12); // -Y
            m.AppendQuad(2, 3, 7, 6, 13); // +Y
            m.AppendQuad(0, 4, 7, 3, 14); // -X
            m.AppendQuad(1, 2, 6, 5, 15); // +X
            return m;
        }

        static DPolyMesh MakeQuadGridPoly(int nx, int ny, Func<double, double, double> zFn = null)
        {
            var m = new DPolyMesh();
            for (int j = 0; j <= ny; ++j) {
                for (int i = 0; i <= nx; ++i) {
                    double x = (double)i / nx;
                    double y = (double)j / ny;
                    double z = zFn != null ? zFn(x, y) : 0.0;
                    m.AppendVertex(x, y, z);
                }
            }
            for (int j = 0; j < ny; ++j) {
                for (int i = 0; i < nx; ++i) {
                    int a = j * (nx + 1) + i;
                    int b = a + 1;
                    int c = a + (nx + 1) + 1;
                    int d = a + (nx + 1);
                    m.AppendQuad(a, b, c, d, j * nx + i);
                }
            }
            return m;
        }

        static DPolyMesh MakeTorusPoly(int major, int minor, double rMajor = 2.0, double rMinor = 0.6)
        {
            var m = new DPolyMesh();
            for (int i = 0; i < major; ++i) {
                double u = 2.0 * Math.PI * i / major;
                double cu = Math.Cos(u), su = Math.Sin(u);
                for (int j = 0; j < minor; ++j) {
                    double v = 2.0 * Math.PI * j / minor;
                    double r = rMajor + rMinor * Math.Cos(v);
                    m.AppendVertex(r * cu, r * su, rMinor * Math.Sin(v));
                }
            }
            for (int i = 0; i < major; ++i) {
                int iNext = (i + 1) % major;
                for (int j = 0; j < minor; ++j) {
                    int jNext = (j + 1) % minor;
                    int a = i * minor + j;
                    int b = iNext * minor + j;
                    int c = iNext * minor + jNext;
                    int d = i * minor + jNext;
                    m.AppendQuad(a, b, c, d, i);
                }
            }
            return m;
        }

        static DPolyMesh MakeNGonPrism(int sides)
        {
            var m = new DPolyMesh();
            for (int i = 0; i < sides; ++i) {
                double a = 2.0 * Math.PI * i / sides;
                m.AppendVertex(Math.Cos(a), Math.Sin(a), 0.0);
            }
            for (int i = 0; i < sides; ++i) {
                double a = 2.0 * Math.PI * i / sides;
                m.AppendVertex(Math.Cos(a), Math.Sin(a), 1.0);
            }
            var bottom = new int[sides];
            var top = new int[sides];
            for (int i = 0; i < sides; ++i) {
                bottom[i] = sides - 1 - i;
                top[i] = sides + i;
            }
            m.AppendFace(bottom, 1);
            m.AppendFace(top, 2);
            for (int i = 0; i < sides; ++i) {
                int next = (i + 1) % sides;
                m.AppendQuad(i, next, sides + next, sides + i, 10 + i);
            }
            return m;
        }

        static DPolyMesh MakeBoundaryFanPoly(int quads, Func<double, double, double> zFn)
        {
            // Center vertex 0 on the boundary y = 0, surrounded by a half-disk of quads.
            var m = new DPolyMesh();
            m.AppendVertex(0, 0, zFn(0, 0));
            for (int j = 0; j <= quads; ++j) {
                double a = Math.PI * j / quads;
                double x = Math.Cos(a);
                double y = Math.Sin(a);
                m.AppendVertex(x, y, zFn(x, y));
            }
            for (int j = 0; j < quads; ++j) {
                double aMid = Math.PI * (j + 0.5) / quads;
                double x = 1.6 * Math.Cos(aMid);
                double y = 1.6 * Math.Sin(aMid);
                m.AppendVertex(x, y, zFn(x, y));
            }
            for (int j = 0; j < quads; ++j)
                m.AppendQuad(0, 1 + j, 1 + quads + 1 + j, 1 + j + 1, j);
            return m;
        }

        static DMesh3 MakeTetrahedron()
        {
            var m = new DMesh3(true, false, false, true);
            m.AppendVertex(new Vector3d(1, 1, 1));
            m.AppendVertex(new Vector3d(-1, -1, 1));
            m.AppendVertex(new Vector3d(-1, 1, -1));
            m.AppendVertex(new Vector3d(1, -1, -1));
            m.AppendTriangle(0, 2, 1, 0);
            m.AppendTriangle(0, 1, 3, 1);
            m.AppendTriangle(0, 3, 2, 2);
            m.AppendTriangle(1, 2, 3, 3);
            return m;
        }

        static DMesh3 MakeOctahedron(bool withColors = false, bool withUVs = false)
        {
            var m = new DMesh3(true, withColors, withUVs, true);
            m.AppendVertex(new Vector3d(1, 0, 0));
            m.AppendVertex(new Vector3d(-1, 0, 0));
            m.AppendVertex(new Vector3d(0, 1, 0));
            m.AppendVertex(new Vector3d(0, -1, 0));
            m.AppendVertex(new Vector3d(0, 0, 1));
            m.AppendVertex(new Vector3d(0, 0, -1));
            if (withColors) {
                for (int i = 0; i < 6; ++i)
                    m.SetVertexColor(i, new Vector3f(i / 5.0f, 1.0f - i / 5.0f, 0.25f));
            }
            if (withUVs) {
                for (int i = 0; i < 6; ++i)
                    m.SetVertexUV(i, new Vector2f(i * 0.1f, i * 0.2f));
            }
            m.AppendTriangle(0, 2, 4, 0);
            m.AppendTriangle(2, 1, 4, 1);
            m.AppendTriangle(1, 3, 4, 2);
            m.AppendTriangle(3, 0, 4, 3);
            m.AppendTriangle(2, 0, 5, 4);
            m.AppendTriangle(1, 2, 5, 5);
            m.AppendTriangle(3, 1, 5, 6);
            m.AppendTriangle(0, 3, 5, 7);
            return m;
        }

        static DMesh3 MakeIcosahedron()
        {
            double phi = 0.5 * (1.0 + Math.Sqrt(5.0));
            var m = new DMesh3(true, false, false, true);
            Vector3d[] pts = {
                new Vector3d(-1,  phi, 0), new Vector3d( 1,  phi, 0), new Vector3d(-1, -phi, 0), new Vector3d( 1, -phi, 0),
                new Vector3d(0, -1,  phi), new Vector3d(0,  1,  phi), new Vector3d(0, -1, -phi), new Vector3d(0,  1, -phi),
                new Vector3d( phi, 0, -1), new Vector3d( phi, 0,  1), new Vector3d(-phi, 0, -1), new Vector3d(-phi, 0,  1)
            };
            foreach (Vector3d p in pts)
                m.AppendVertex(p);
            int[,] faces = {
                {0,11,5},{0,5,1},{0,1,7},{0,7,10},{0,10,11},
                {1,5,9},{5,11,4},{11,10,2},{10,7,6},{7,1,8},
                {3,9,4},{3,4,2},{3,2,6},{3,6,8},{3,8,9},
                {4,9,5},{2,4,11},{6,2,10},{8,6,7},{9,8,1}
            };
            for (int i = 0; i < 20; ++i)
                m.AppendTriangle(faces[i, 0], faces[i, 1], faces[i, 2], i);
            return m;
        }

        static DMesh3 MakeBipyramid(int n)
        {
            var m = new DMesh3(true, false, false, false);
            int top = m.AppendVertex(new Vector3d(0, 0, 1));
            int bot = m.AppendVertex(new Vector3d(0, 0, -1));
            for (int i = 0; i < n; ++i) {
                double a = 2.0 * Math.PI * i / n;
                double r = 1.0 + 0.1 * Math.Cos(2.0 * a);
                m.AppendVertex(new Vector3d(r * Math.Cos(a), r * Math.Sin(a), 0.15 * Math.Sin(a)));
            }
            for (int i = 0; i < n; ++i) {
                int a = 2 + i;
                int b = 2 + (i + 1) % n;
                m.AppendTriangle(top, a, b);
                m.AppendTriangle(bot, b, a);
            }
            return m;
        }

        static DMesh3 MakeTriGrid(int nx, int ny, Func<double, double, double> zFn = null, bool withUVs = false, bool withColors = false)
        {
            var m = new DMesh3(true, withColors, withUVs, true);
            for (int j = 0; j <= ny; ++j) {
                for (int i = 0; i <= nx; ++i) {
                    double x = (double)i / nx;
                    double y = (double)j / ny;
                    double z = zFn != null ? zFn(x, y) : 0.0;
                    int vid = m.AppendVertex(new Vector3d(x, y, z));
                    if (withUVs)
                        m.SetVertexUV(vid, new Vector2f((float)(2.0 * x + 0.5 * y), (float)(3.0 * y - 0.25 * x)));
                    if (withColors)
                        m.SetVertexColor(vid, new Vector3f((float)x, (float)y, (float)(1.0 - x)));
                }
            }
            for (int j = 0; j < ny; ++j) {
                for (int i = 0; i < nx; ++i) {
                    int a = j * (nx + 1) + i;
                    int b = a + 1;
                    int c = a + (nx + 1) + 1;
                    int d = a + (nx + 1);
                    m.AppendTriangle(a, b, c, j * nx + i);
                    m.AppendTriangle(a, c, d, j * nx + i);
                }
            }
            return m;
        }

        static DMesh3 MakeBoundaryFanTri(int tris, Func<double, double, double> zFn)
        {
            var m = new DMesh3(true, false, false, false);
            m.AppendVertex(new Vector3d(0, 0, zFn(0, 0)));
            for (int j = 0; j <= tris; ++j) {
                double a = Math.PI * j / tris;
                double x = Math.Cos(a);
                double y = Math.Sin(a);
                m.AppendVertex(new Vector3d(x, y, zFn(x, y)));
            }
            for (int j = 0; j < tris; ++j)
                m.AppendTriangle(0, 1 + j, 1 + j + 1);
            return m;
        }

        static int CountUndirectedEdges(DPolyMesh mesh)
        {
            var set = new HashSet<long>();
            for (int f = 0; f < mesh.FaceCount; ++f) {
                int s = mesh.FaceOffsets[f], e = mesh.FaceOffsets[f + 1];
                for (int k = s; k < e; ++k) {
                    int a = mesh.FaceIndices[k];
                    int b = mesh.FaceIndices[k + 1 < e ? k + 1 : s];
                    set.Add(a < b ? ((long)a << 32) | (uint)b : ((long)b << 32) | (uint)a);
                }
            }
            return set.Count;
        }

        static DPolyMesh TransformPoly(DPolyMesh src, Similarity s)
        {
            var dst = new DPolyMesh(src.VertexCount, src.FaceCount, src.FaceIndices.Count);
            for (int i = 0; i < src.VertexCount; ++i)
                dst.AppendVertex(s.Apply(src.GetVertex(i)));
            for (int f = 0; f < src.FaceCount; ++f)
                dst.AppendFace(src.GetFace(f), src.GetFaceGroup(f));
            return dst;
        }

        static string PolyDifference(DPolyMesh a, DPolyMesh b)
        {
            if (a.VertexCount != b.VertexCount) return $"vc {a.VertexCount} vs {b.VertexCount}";
            if (a.FaceCount != b.FaceCount) return $"fc {a.FaceCount} vs {b.FaceCount}";
            for (int i = 0; i < a.VertexCoordinates.Count; ++i) {
                if (BitConverter.DoubleToInt64Bits(a.VertexCoordinates[i]) != BitConverter.DoubleToInt64Bits(b.VertexCoordinates[i]))
                    return $"coord {i}: {a.VertexCoordinates[i]:R} vs {b.VertexCoordinates[i]:R}";
            }
            for (int i = 0; i < a.FaceOffsets.Count; ++i)
                if (a.FaceOffsets[i] != b.FaceOffsets[i]) return $"offset {i}";
            for (int i = 0; i < a.FaceIndices.Count; ++i)
                if (a.FaceIndices[i] != b.FaceIndices[i]) return $"index {i}";
            for (int i = 0; i < a.FaceGroups.Count; ++i)
                if (a.FaceGroups[i] != b.FaceGroups[i]) return $"group {i}";
            return "";
        }

        static string NormalsDifference(Vector3d[] a, Vector3d[] b)
        {
            if (a.Length != b.Length) return $"len {a.Length} vs {b.Length}";
            for (int i = 0; i < a.Length; ++i) {
                if (BitConverter.DoubleToInt64Bits(a[i].x) != BitConverter.DoubleToInt64Bits(b[i].x) ||
                    BitConverter.DoubleToInt64Bits(a[i].y) != BitConverter.DoubleToInt64Bits(b[i].y) ||
                    BitConverter.DoubleToInt64Bits(a[i].z) != BitConverter.DoubleToInt64Bits(b[i].z))
                    return $"normal {i}: {a[i]} vs {b[i]}";
            }
            return "";
        }

        static Vector3d ComputeAverageVertexNormal(DPolyMesh mesh, int vid)
        {
            Vector3d sum = Vector3d.Zero;
            for (int f = 0; f < mesh.FaceCount; ++f) {
                int s = mesh.FaceOffsets[f], e = mesh.FaceOffsets[f + 1], m = e - s;
                for (int k = 0; k < m; ++k) {
                    if (mesh.FaceIndices[s + k] == vid) {
                        Vector3d p = mesh.GetVertex(vid);
                        Vector3d pNext = mesh.GetVertex(mesh.FaceIndices[s + (k + 1) % m]);
                        Vector3d pPrev = mesh.GetVertex(mesh.FaceIndices[s + (k + m - 1) % m]);
                        sum += (pNext - p).Cross(pPrev - p);
                    }
                }
            }
            return sum.Normalized;
        }

        static Vector3d ComputeAverageVertexNormal(DMesh3 mesh, int vid)
        {
            Vector3d sum = Vector3d.Zero;
            foreach (int tid in mesh.VtxTrianglesItr(vid)) {
                Index3i t = mesh.GetTriangle(tid);
                Vector3d a = mesh.GetVertex(t.a), b = mesh.GetVertex(t.b), c = mesh.GetVertex(t.c);
                sum += (b - a).Cross(c - a);
            }
            return sum.Normalized;
        }

        // ---- Catmull-Clark topology & geometry ----

        [Fact]
        public void CatmullClark_Cube_TopologyCountsEulerAndCleanDMesh()
        {
            DPolyMesh cube = MakeCubePoly();
            int[] expV = { 26, 98, 386 };
            int[] expF = { 24, 96, 384 };
            int[] expE = { 48, 192, 768 };

            for (int lvl = 1; lvl <= 3; ++lvl) {
                var cc = new CatmullClarkSubdivision(cube) { Levels = lvl };
                Assert.True(cc.Compute(), cc.Error);
                Assert.Equal(SubdivisionStatus.Success, cc.Status);
                Assert.NotNull(cc.Result);
                Assert.True(cc.Result.IsAllQuads());
                Assert.Equal(expV[lvl - 1], cc.Result.VertexCount);
                Assert.Equal(expF[lvl - 1], cc.Result.FaceCount);
                int edges = CountUndirectedEdges(cc.Result);
                Assert.Equal(expE[lvl - 1], edges);
                Assert.Equal(2, cc.Result.VertexCount - edges + cc.Result.FaceCount);

                DMesh3 tri = cc.Result.ToDMesh3(out _);
                Assert.True(tri.IsClosed());
                Assert.Equal("", MeshRobustRepair.NotCleanReason(tri));
                Assert.True(Invariance.AllFinite(tri));
                Assert.True(Invariance.Volume(tri) > 0.0);
            }
        }

        [Fact]
        public void CatmullClark_Torus_PreservesEulerZero()
        {
            DPolyMesh torus = MakeTorusPoly(8, 6);
            var cc = new CatmullClarkSubdivision(torus) { Levels = 2, ProjectToLimitSurface = true, ComputeLimitNormals = true };
            Assert.True(cc.Compute(), cc.Error);
            DPolyMesh r = cc.Result;
            Assert.True(r.IsAllQuads());
            int e = CountUndirectedEdges(r);
            Assert.Equal(0, r.VertexCount - e + r.FaceCount);

            DMesh3 tri = r.ToDMesh3(out _);
            Assert.True(tri.IsClosed());
            Assert.Equal("", MeshRobustRepair.NotCleanReason(tri));
            Assert.All(cc.LimitNormals, n => Assert.InRange(n.Length, 0.999999, 1.000001));
        }

        [Fact]
        public void CatmullClark_NGonPrism_SubdividesToPureQuadsAndLimitMatchesHighLevel()
        {
            DPolyMesh prism = MakeNGonPrism(5); // 2 pentagons + 5 quads -> 30 corners -> 30 quads
            var cc1 = new CatmullClarkSubdivision(prism) { Levels = 1 };
            Assert.True(cc1.Compute(), cc1.Error);
            Assert.True(cc1.Result.IsAllQuads());
            Assert.Equal(30, cc1.Result.FaceCount);
            Assert.Equal(2, cc1.Result.VertexCount - CountUndirectedEdges(cc1.Result) + cc1.Result.FaceCount);
            DMesh3 tri = cc1.Result.ToDMesh3(out _);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(tri));

            // Compare Level 0 exact n-gon limit surface & normals against Levels 4 and 5 (verifying geometric convergence).
            var ccLim = new CatmullClarkSubdivision(prism) { Levels = 0, ProjectToLimitSurface = true, ComputeLimitNormals = true };
            var cc4 = new CatmullClarkSubdivision(prism) { Levels = 4 };
            var cc5 = new CatmullClarkSubdivision(prism) { Levels = 5 };
            Assert.True(ccLim.Compute(), ccLim.Error);
            Assert.True(cc4.Compute(), cc4.Error);
            Assert.True(cc5.Compute(), cc5.Error);

            for (int v = 0; v < prism.VertexCount; ++v) {
                double d4 = ccLim.Result.GetVertex(v).Distance(cc4.Result.GetVertex(v));
                double d5 = ccLim.Result.GetVertex(v).Distance(cc5.Result.GetVertex(v));
                Assert.True(d5 < 1e-4 && d5 < d4 * 0.4, $"v{v} limit dist L4={d4} L5={d5}");
                Vector3d nHi = ComputeAverageVertexNormal(cc5.Result, v);
                double dot = ccLim.LimitNormals[v].Dot(nHi);
                Assert.True(dot > 0.999, $"v{v} normal dot {dot}: {ccLim.LimitNormals[v]} vs {nHi}");
            }
        }

        [Fact]
        public void CatmullClark_MixedNGons_SubdividesCleanly()
        {
            var poly = new DPolyMesh();
            int[] sides = { 3, 4, 5, 6, 8 };
            double x0 = 0;
            int totalCorners = 0;
            foreach (int k in sides) {
                var face = new int[k];
                for (int i = 0; i < k; ++i) {
                    double a = 2.0 * Math.PI * i / k;
                    face[i] = poly.AppendVertex(x0 + Math.Cos(a), Math.Sin(a), 0);
                }
                poly.AppendFace(face, k);
                totalCorners += k;
                x0 += 4.0;
            }
            var cc = new CatmullClarkSubdivision(poly) { Levels = 1, ComputeLimitNormals = true };
            Assert.True(cc.Compute(), cc.Error);
            Assert.True(cc.Result.IsAllQuads());
            Assert.Equal(totalCorners, cc.Result.FaceCount);
            Assert.All(cc.Result.VertexCoordinates, c => Assert.True(MathUtil.IsFinite(c)));
            Assert.All(cc.LimitNormals, n => Assert.True((n - Vector3d.AxisZ).Length < 1e-12, n.ToString()));
        }

        [Fact]
        public void CatmullClark_Cube_LimitPositionAndAnalyticNormalsMatchHighLevel()
        {
            DPolyMesh cube = MakeCubePoly();
            var cc0 = new CatmullClarkSubdivision(cube) { Levels = 0, ProjectToLimitSurface = true, ComputeLimitNormals = true };
            var cc5 = new CatmullClarkSubdivision(cube) { Levels = 5 };
            var cc6 = new CatmullClarkSubdivision(cube) { Levels = 6 };
            Assert.True(cc0.Compute(), cc0.Error);
            Assert.True(cc5.Compute(), cc5.Error);
            Assert.True(cc6.Compute(), cc6.Error);

            Vector3d center = new Vector3d(0.5, 0.5, 0.5);
            for (int v = 0; v < cube.VertexCount; ++v) {
                double d5 = cc0.Result.GetVertex(v).Distance(cc5.Result.GetVertex(v));
                double d6 = cc0.Result.GetVertex(v).Distance(cc6.Result.GetVertex(v));
                Assert.True(d6 < 1e-5 && d6 < d5 * 0.4, $"v{v} d5={d5} d6={d6}");
                Vector3d expectedN = (cube.GetVertex(v) - center).Normalized;
                Assert.True(cc0.LimitNormals[v].Distance(expectedN) < 1e-12, $"v{v}: {cc0.LimitNormals[v]} vs {expectedN}");
            }

            // Also verify level 1 projected to limit surface matches level 6.
            var cc1Lim = new CatmullClarkSubdivision(cube) { Levels = 1, ProjectToLimitSurface = true, ComputeLimitNormals = true };
            Assert.True(cc1Lim.Compute(), cc1Lim.Error);
            for (int v = 0; v < cc1Lim.Result.VertexCount; ++v) {
                Assert.True(cc1Lim.Result.GetVertex(v).Distance(cc6.Result.GetVertex(v)) < 1e-4);
                Vector3d nHi = ComputeAverageVertexNormal(cc6.Result, v);
                Assert.True(cc1Lim.LimitNormals[v].Dot(nHi) > 0.9999, $"v{v} dot {cc1Lim.LimitNormals[v].Dot(nHi)}");
            }
        }

        [Fact]
        public void CatmullClark_BoundaryLimitNormals_MatchHighLevelOnCurvedSurface()
        {
            Func<double, double, double> zFn = (x, y) => 0.25 * (x * x - y * y) + 0.1 * x * y;
            for (int quads = 1; quads <= 4; ++quads) {
                DPolyMesh fan = MakeBoundaryFanPoly(quads, zFn);
                var ccLim = new CatmullClarkSubdivision(fan) { Levels = 0, ProjectToLimitSurface = true, ComputeLimitNormals = true };
                var ccHi = new CatmullClarkSubdivision(fan) { Levels = 5 };
                Assert.True(ccLim.Compute(), ccLim.Error);
                Assert.True(ccHi.Compute(), ccHi.Error);

                double dist = ccLim.Result.GetVertex(0).Distance(ccHi.Result.GetVertex(0));
                Assert.True(dist < 1e-4, $"quads={quads} limit dist {dist}");
                Vector3d nHi = ComputeAverageVertexNormal(ccHi.Result, 0);
                double dot = ccLim.LimitNormals[0].Dot(nHi);
                Assert.True(dot > 0.999, $"quads={quads} normal dot {dot}: {ccLim.LimitNormals[0]} vs {nHi}");
            }
        }

        [Theory]
        [InlineData(SubdivisionBoundaryMode.Smooth)]
        [InlineData(SubdivisionBoundaryMode.PinCorners)]
        [InlineData(SubdivisionBoundaryMode.PinAll)]
        public void CatmullClark_FlatGrid_StaysFlatAndRespectsBoundaryMode(SubdivisionBoundaryMode mode)
        {
            DPolyMesh grid = MakeQuadGridPoly(3, 3);
            // Shift non-corner boundary vertex 1 off uniform spacing so smooth boundary rules move it strictly.
            grid.SetVertex(1, new Vector3d(0.2, 0.0, 0.0));
            var cc = new CatmullClarkSubdivision(grid) {
                Levels = 2,
                BoundaryMode = mode,
                ProjectToLimitSurface = true,
                ComputeLimitNormals = true
            };
            Assert.True(cc.Compute(), cc.Error);
            DPolyMesh r = cc.Result;
            for (int v = 0; v < r.VertexCount; ++v) {
                Assert.True(Math.Abs(r.GetVertex(v).z) < 1e-14, $"v{v} z={r.GetVertex(v).z}");
                Assert.True((cc.LimitNormals[v] - Vector3d.AxisZ).Length < 1e-12, $"v{v} n={cc.LimitNormals[v]}");
            }

            // Corner (0,0) is vertex 0; non-uniform boundary vertex (0.2, 0) is vertex 1.
            Vector3d cornerPos = r.GetVertex(0);
            Vector3d edgePos = r.GetVertex(1);
            if (mode == SubdivisionBoundaryMode.Smooth) {
                Assert.True(cornerPos.x > 1e-3 && cornerPos.y > 1e-3);
                Assert.True(edgePos.y == 0.0);
            } else if (mode == SubdivisionBoundaryMode.PinCorners) {
                Assert.Equal(grid.GetVertex(0), cornerPos);
                Assert.True(Math.Abs(edgePos.x - 0.2) > 1e-3); // smoothed along the boundary while corner stays pinned
            } else {
                Assert.Equal(grid.GetVertex(0), cornerPos);
                Assert.Equal(grid.GetVertex(1), edgePos);
            }
        }

        [Fact]
        public void CatmullClark_CreaseRules_HardSemiSharpFractionalDartAndCorner()
        {
            DPolyMesh cube = MakeCubePoly();

            // Hard crease along entire bottom ring (0-1-2-3-0): bottom corners have 3? No, 2 sharp edges each -> stay on z=0 plane!
            var ccHard = new CatmullClarkSubdivision(cube) { Levels = 3 };
            ccHard.SetCrease(0, 1, double.PositiveInfinity);
            ccHard.SetCrease(1, 2, double.PositiveInfinity);
            ccHard.SetCrease(2, 3, double.PositiveInfinity);
            ccHard.SetCrease(3, 0, double.PositiveInfinity);
            Assert.True(ccHard.Compute(), ccHard.Error);
            for (int v = 0; v < 4; ++v)
                Assert.Equal(0.0, ccHard.Result.GetVertex(v).z, 14);
            // Midpoint of original edge (0,1) after level 1 is vertex 8 (Wait: check collinearity via exact distance to line y=0, z=0).
            var ccHard1 = new CatmullClarkSubdivision(cube) { Levels = 1 };
            ccHard1.SetCrease(0, 1, double.PositiveInfinity);
            Assert.True(ccHard1.Compute(), ccHard1.Error);
            bool foundMidpoint = false;
            for (int v = 8; v < ccHard1.Result.VertexCount; ++v) {
                if (ccHard1.Result.GetVertex(v).Distance(new Vector3d(0.5, 0.0, 0.0)) < 1e-14)
                    foundMidpoint = true;
            }
            Assert.True(foundMidpoint, "hard crease edge midpoint must lie at (0.5, 0, 0)");

            // Dart vertex: single sharp edge (0,1) on cube -> vertex 0 has only 1 sharp edge, so it uses the pure smooth rule!
            var ccSmooth1 = new CatmullClarkSubdivision(cube) { Levels = 1 };
            Assert.True(ccSmooth1.Compute(), ccSmooth1.Error);
            Assert.Equal(ccSmooth1.Result.GetVertex(0), ccHard1.Result.GetVertex(0));

            // 3-crease corner at vertex 0: stays fixed exactly at (0,0,0).
            var ccCorner = new CatmullClarkSubdivision(cube) { Levels = 2 };
            ccCorner.SetCrease(0, 1, double.PositiveInfinity);
            ccCorner.SetCrease(0, 3, double.PositiveInfinity);
            ccCorner.SetCrease(0, 4, double.PositiveInfinity);
            Assert.True(ccCorner.Compute(), ccCorner.Error);
            Assert.Equal(Vector3d.Zero, ccCorner.Result.GetVertex(0));

            // Fractional 3-crease corner s=0.5: midpoint between smooth and original (0,0,0).
            var ccCornerFrac = new CatmullClarkSubdivision(cube) { Levels = 1 };
            ccCornerFrac.SetCrease(0, 1, 0.5);
            ccCornerFrac.SetCrease(0, 3, 0.5);
            ccCornerFrac.SetCrease(0, 4, 0.5);
            Assert.True(ccCornerFrac.Compute(), ccCornerFrac.Error);
            Vector3d expectedCornerFrac = 0.5 * ccSmooth1.Result.GetVertex(0);
            Assert.True(ccCornerFrac.Result.GetVertex(0).Distance(expectedCornerFrac) < 1e-14);

            // Finite semi-sharp crease s=2.0 stays sharp through level 2 and smooths at level 3.
            var ccSemi2 = new CatmullClarkSubdivision(cube) { Levels = 2 };
            var ccSemi3 = new CatmullClarkSubdivision(cube) { Levels = 3 };
            var ccHard2 = new CatmullClarkSubdivision(cube) { Levels = 2 };
            var ccHard3 = new CatmullClarkSubdivision(cube) { Levels = 3 };
            foreach (var c in new[] { ccSemi2, ccSemi3 }) {
                c.SetCrease(0, 1, 2.0);
                c.SetCrease(1, 2, 2.0);
                c.SetCrease(2, 3, 2.0);
                c.SetCrease(3, 0, 2.0);
                Assert.True(c.Compute(), c.Error);
            }
            foreach (var c in new[] { ccHard2, ccHard3 }) {
                c.SetCrease(0, 1, double.PositiveInfinity);
                c.SetCrease(1, 2, double.PositiveInfinity);
                c.SetCrease(2, 3, double.PositiveInfinity);
                c.SetCrease(3, 0, double.PositiveInfinity);
                Assert.True(c.Compute(), c.Error);
            }
            Assert.Equal("", PolyDifference(ccSemi2.Result, ccHard2.Result));
            Assert.True(ccSemi3.Result.GetVertex(0).z > 1e-4, "semi-sharp crease with s=2 must smooth at level 3");

            // Fractional crease s=0.5 on edge (0,1) lies midway between s=0 and s=1.
            var ccFrac = new CatmullClarkSubdivision(cube) { Levels = 1 };
            ccFrac.SetCrease(0, 1, 0.5);
            Assert.True(ccFrac.Compute(), ccFrac.Error);
            Vector3d eSmooth = Vector3d.Zero, eHard = Vector3d.Zero, eFrac = Vector3d.Zero;
            for (int v = 8; v < ccHard1.Result.VertexCount; ++v) {
                if (ccHard1.Result.GetVertex(v).Distance(new Vector3d(0.5, 0.0, 0.0)) < 1e-14) {
                    eHard = ccHard1.Result.GetVertex(v);
                    eSmooth = ccSmooth1.Result.GetVertex(v);
                    eFrac = ccFrac.Result.GetVertex(v);
                    break;
                }
            }
            Assert.True(eFrac.Distance(0.5 * (eSmooth + eHard)) < 1e-14);

            // SetCrease(..., 0) and ClearCreases() remove creases cleanly.
            ccFrac.SetCrease(0, 1, 0.0);
            Assert.True(ccFrac.Compute(), ccFrac.Error);
            Assert.Equal("", PolyDifference(ccFrac.Result, ccSmooth1.Result));
            ccFrac.SetCrease(0, 1, 3.0);
            ccFrac.ClearCreases();
            Assert.True(ccFrac.Compute(), ccFrac.Error);
            Assert.Equal("", PolyDifference(ccFrac.Result, ccSmooth1.Result));
        }

        [Fact]
        public void CatmullClark_FaceGroupsPreservedAndInputNotMutated()
        {
            DPolyMesh cube = MakeCubePoly();
            double[] origCoords = cube.VertexCoordinates.ToArray();
            var cc = new CatmullClarkSubdivision(cube) { Levels = 2 };
            Assert.True(cc.Compute(), cc.Error);
            Assert.Equal(origCoords, cube.VertexCoordinates.ToArray());
            for (int g = 10; g <= 15; ++g)
                Assert.Equal(16, cc.Result.FaceGroups.Count(x => x == g));
        }

        [Fact]
        public void CatmullClark_FailurePathsAndCancellation()
        {
            // Null input
            var cc = new CatmullClarkSubdivision();
            Assert.False(cc.Compute());
            Assert.Equal(SubdivisionStatus.InvalidInput, cc.Status);

            // Empty mesh
            cc.Input = new DPolyMesh();
            Assert.False(cc.Compute());
            Assert.Equal(SubdivisionStatus.InvalidInput, cc.Status);

            // Negative levels
            cc.Input = MakeCubePoly();
            cc.Levels = -1;
            Assert.False(cc.Compute());
            Assert.Equal(SubdivisionStatus.InvalidInput, cc.Status);
            cc.Levels = 1;

            // Non-finite vertex
            DPolyMesh badV = MakeCubePoly();
            badV.SetVertex(0, new Vector3d(double.NaN, 0, 0));
            cc.Input = badV;
            Assert.False(cc.Compute());
            Assert.Equal(SubdivisionStatus.InvalidInput, cc.Status);

            // Face with < 3 vertices
            var badF = new DPolyMesh();
            badF.AppendVertex(0, 0, 0); badF.AppendVertex(1, 0, 0);
            badF.AppendFace(new[] { 0, 1 });
            cc.Input = badF;
            Assert.False(cc.Compute());
            Assert.Equal(SubdivisionStatus.InvalidInput, cc.Status);

            // Out-of-range index
            var badIdx = new DPolyMesh();
            badIdx.AppendVertex(0, 0, 0); badIdx.AppendVertex(1, 0, 0); badIdx.AppendVertex(0, 1, 0);
            badIdx.AppendFace(new[] { 0, 1, 5 });
            cc.Input = badIdx;
            Assert.False(cc.Compute());
            Assert.Equal(SubdivisionStatus.InvalidInput, cc.Status);

            // Repeated vertex in face
            var repF = new DPolyMesh();
            repF.AppendVertex(0, 0, 0); repF.AppendVertex(1, 0, 0); repF.AppendVertex(0, 1, 0);
            repF.AppendFace(new[] { 0, 1, 1, 2 });
            cc.Input = repF;
            Assert.False(cc.Compute());
            Assert.Equal(SubdivisionStatus.InvalidInput, cc.Status);

            // Bad crease sharpness (NaN and negative)
            cc.Input = MakeCubePoly();
            cc.SetCrease(0, 1, double.NaN);
            Assert.False(cc.Compute());
            Assert.Equal(SubdivisionStatus.InvalidInput, cc.Status);
            cc.SetCrease(0, 1, -1.0);
            Assert.False(cc.Compute());
            Assert.Equal(SubdivisionStatus.InvalidInput, cc.Status);
            cc.ClearCreases();

            // Non-manifold edge (3 faces sharing edge 0-1)
            var nm3 = new DPolyMesh();
            nm3.AppendVertex(0, 0, 0); nm3.AppendVertex(1, 0, 0);
            nm3.AppendVertex(0, 1, 0); nm3.AppendVertex(0, -1, 0); nm3.AppendVertex(0, 0, 1);
            nm3.AppendTriangle(0, 1, 2);
            nm3.AppendTriangle(1, 0, 3);
            nm3.AppendTriangle(0, 1, 4);
            cc.Input = nm3;
            Assert.False(cc.Compute());
            Assert.Equal(SubdivisionStatus.NonManifoldEdge, cc.Status);

            // Inconsistent orientation (2 faces traversing 0->1 in the same direction)
            var badOrient = new DPolyMesh();
            badOrient.AppendVertex(0, 0, 0); badOrient.AppendVertex(1, 0, 0);
            badOrient.AppendVertex(0, 1, 0); badOrient.AppendVertex(0, -1, 0);
            badOrient.AppendTriangle(0, 1, 2);
            badOrient.AppendTriangle(0, 1, 3);
            cc.Input = badOrient;
            Assert.False(cc.Compute());
            Assert.Equal(SubdivisionStatus.NonManifoldEdge, cc.Status);

            // Bowtie vertex (2 triangles touching only at vertex 0)
            var bowtie = new DPolyMesh();
            bowtie.AppendVertex(0, 0, 0);
            bowtie.AppendVertex(1, 0, 0); bowtie.AppendVertex(0, 1, 0);
            bowtie.AppendVertex(-1, 0, 0); bowtie.AppendVertex(0, -1, 0);
            bowtie.AppendTriangle(0, 1, 2);
            bowtie.AppendTriangle(0, 3, 4);
            cc.Input = bowtie;
            Assert.False(cc.Compute());
            Assert.Equal(SubdivisionStatus.NonManifoldEdge, cc.Status);

            // Face limit exceeded
            cc.Input = MakeCubePoly();
            cc.Levels = 3;
            cc.MaxOutputFaces = 100;
            Assert.False(cc.Compute());
            Assert.Equal(SubdivisionStatus.FaceLimitExceeded, cc.Status);
            cc.MaxOutputFaces = 2_000_000;

            // Cancelled token
            using (var cts = new CancellationTokenSource()) {
                cts.Cancel();
                cc.Cancellation = cts.Token;
                Assert.False(cc.Compute());
                Assert.Equal(SubdivisionStatus.Cancelled, cc.Status);
            }
        }

        // ---- Loop subdivision ----

        [Fact]
        public void Loop_PlatonicSolids_TopologyEulerAndCleanDMesh()
        {
            foreach (DMesh3 solid in new[] { MakeTetrahedron(), MakeOctahedron(), MakeIcosahedron() }) {
                int v0 = solid.VertexCount, e0 = solid.EdgeCount, t0 = solid.TriangleCount;
                for (int lvl = 1; lvl <= 3; ++lvl) {
                    var loop = new LoopSubdivision(solid) { Levels = lvl };
                    Assert.True(loop.Compute(), loop.Error);
                    Assert.Equal(SubdivisionStatus.Success, loop.Status);
                    DMesh3 r = loop.Result;
                    Assert.Equal(t0 * (1 << (2 * lvl)), r.TriangleCount);
                    Assert.Equal(2, r.VertexCount - r.EdgeCount + r.TriangleCount);
                    Assert.True(r.IsClosed());
                    Assert.Equal("", MeshRobustRepair.NotCleanReason(r));
                    Assert.True(Invariance.AllFinite(r));
                    Assert.True(Invariance.Volume(r) > 0.0);
                    Assert.Equal(v0, solid.VertexCount);
                    Assert.Equal(e0, solid.EdgeCount);
                }
            }
        }

        [Fact]
        public void Loop_LimitSurfaceAndNormals_MatchHighLevelForValences3To8()
        {
            for (int n = 3; n <= 8; ++n) {
                DMesh3 bipyr = MakeBipyramid(n);
                var lim = new LoopSubdivision(bipyr) { Levels = 0, ProjectToLimitSurface = true, PreserveAttributes = true };
                var l6 = new LoopSubdivision(bipyr) { Levels = 6, PreserveAttributes = true };
                var l7 = new LoopSubdivision(bipyr) { Levels = 7, PreserveAttributes = true };
                Assert.True(lim.Compute(), lim.Error);
                Assert.True(l6.Compute(), l6.Error);
                Assert.True(l7.Compute(), l7.Error);

                // Check all vertices, especially poles (0, 1) which have valence n.
                for (int v = 0; v < bipyr.VertexCount; ++v) {
                    double d6 = lim.Result.GetVertex(v).Distance(l6.Result.GetVertex(v));
                    double d7 = lim.Result.GetVertex(v).Distance(l7.Result.GetVertex(v));
                    Assert.True(d7 < 1.5e-4 && d7 < d6 * 0.4, $"n={n} v{v} d6={d6} d7={d7}");
                    Vector3d nAna = lim.Result.GetVertexNormal(v);
                    Vector3d nHi = ComputeAverageVertexNormal(l7.Result, v);
                    Assert.True(nAna.Dot(nHi) > 0.999, $"n={n} v{v} normal dot {nAna.Dot(nHi)}: {nAna} vs {nHi}");
                }

                // Check classic n=6 formula (1/2 V + 1/12 sum V_i) explicitly.
                if (n == 6) {
                    Vector3d sum = Vector3d.Zero;
                    for (int i = 0; i < 6; ++i)
                        sum += bipyr.GetVertex(2 + i);
                    Vector3d expected = 0.5 * bipyr.GetVertex(0) + (1.0 / 12.0) * sum;
                    Assert.True(lim.Result.GetVertex(0).Distance(expected) < 1e-14);
                }
            }
        }

        [Fact]
        public void Loop_BoundaryLimitNormals_MatchHighLevelOnCurvedSurface()
        {
            Func<double, double, double> zFn = (x, y) => 0.2 * (x * x - y * y) + 0.1 * x * y;
            for (int tris = 1; tris <= 5; ++tris) {
                DMesh3 fan = MakeBoundaryFanTri(tris, zFn);
                var lim = new LoopSubdivision(fan) { Levels = 0, ProjectToLimitSurface = true, PreserveAttributes = true };
                var hi = new LoopSubdivision(fan) { Levels = 5, PreserveAttributes = true };
                Assert.True(lim.Compute(), lim.Error);
                Assert.True(hi.Compute(), hi.Error);

                double dist = lim.Result.GetVertex(0).Distance(hi.Result.GetVertex(0));
                Assert.True(dist < 1e-4, $"tris={tris} limit dist {dist}");
                Vector3d nAna = lim.Result.GetVertexNormal(0);
                Vector3d nHi = ComputeAverageVertexNormal(hi.Result, 0);
                Assert.True(nAna.Dot(nHi) > 0.999, $"tris={tris} normal dot {nAna.Dot(nHi)}: {nAna} vs {nHi}");
            }
        }

        [Theory]
        [InlineData(SubdivisionBoundaryMode.Smooth)]
        [InlineData(SubdivisionBoundaryMode.PinCorners)]
        [InlineData(SubdivisionBoundaryMode.PinAll)]
        public void Loop_FlatGrid_StaysFlatAndRespectsBoundaryMode(SubdivisionBoundaryMode mode)
        {
            DMesh3 grid = MakeTriGrid(3, 3);
            var loop = new LoopSubdivision(grid) {
                Levels = 2,
                BoundaryMode = mode,
                ProjectToLimitSurface = true,
                PreserveAttributes = true
            };
            Assert.True(loop.Compute(), loop.Error);
            DMesh3 r = loop.Result;
            foreach (int v in r.VertexIndices()) {
                Assert.True(Math.Abs(r.GetVertex(v).z) < 1e-14, $"v{v} z={r.GetVertex(v).z}");
                Vector3d n = r.GetVertexNormal(v);
                Assert.True((n - Vector3d.AxisZ).Length < 1e-6, $"v{v} n={n}");
            }

            // On MakeTriGrid, corner (1, 0) = vid 3 has 1 incident triangle (valence 2); corner (0, 0) = vid 0 has 2 triangles (valence 3).
            Vector3d cornerVal2 = r.GetVertex(3);
            Vector3d edgeMid = r.GetVertex(1);
            if (mode == SubdivisionBoundaryMode.Smooth) {
                Assert.True(cornerVal2.x < 1.0 - 1e-3 && cornerVal2.y > 1e-3);
            } else if (mode == SubdivisionBoundaryMode.PinCorners) {
                Assert.Equal(grid.GetVertex(3), cornerVal2);
            } else {
                Assert.Equal(grid.GetVertex(3), cornerVal2);
                Assert.Equal(grid.GetVertex(1), edgeMid);
            }
        }

        [Fact]
        public void Loop_CreasesAttributesAndSparseMesh()
        {
            DMesh3 oct = MakeOctahedron(withColors: true, withUVs: true);
            int e02 = oct.FindEdge(0, 2);
            Assert.True(e02 >= 0);

            // SetCreaseEdge matches SetCrease bit-for-bit.
            var loopV = new LoopSubdivision(oct) { Levels = 2 };
            loopV.SetCrease(0, 2, double.PositiveInfinity);
            loopV.SetCrease(2, 1, double.PositiveInfinity);
            loopV.SetCrease(1, 3, double.PositiveInfinity);
            loopV.SetCrease(3, 0, double.PositiveInfinity);

            var loopE = new LoopSubdivision(oct) { Levels = 2 };
            loopE.SetCreaseEdge(e02, double.PositiveInfinity);
            loopE.SetCreaseEdge(oct.FindEdge(2, 1), double.PositiveInfinity);
            loopE.SetCreaseEdge(oct.FindEdge(1, 3), double.PositiveInfinity);
            loopE.SetCreaseEdge(oct.FindEdge(3, 0), double.PositiveInfinity);

            Assert.True(loopV.Compute(), loopV.Error);
            Assert.True(loopE.Compute(), loopE.Error);
            Assert.Equal("", DMeshFullDifference(loopV.Result, loopE.Result));

            // Math.Max merge when SetCrease and SetCreaseEdge target the same edge.
            var loopMerge = new LoopSubdivision(oct) { Levels = 2 };
            loopMerge.SetCrease(0, 2, 0.5);
            loopMerge.SetCreaseEdge(e02, double.PositiveInfinity);
            loopMerge.SetCrease(2, 1, double.PositiveInfinity);
            loopMerge.SetCreaseEdge(oct.FindEdge(2, 1), 0.5);
            loopMerge.SetCrease(1, 3, double.PositiveInfinity);
            loopMerge.SetCrease(3, 0, double.PositiveInfinity);
            Assert.True(loopMerge.Compute(), loopMerge.Error);
            Assert.Equal("", DMeshFullDifference(loopV.Result, loopMerge.Result));

            // ClearCreases removes both vertex-pair and edge-ID creases.
            var loopPlain = new LoopSubdivision(oct) { Levels = 2 };
            Assert.True(loopPlain.Compute(), loopPlain.Error);
            loopMerge.ClearCreases();
            Assert.True(loopMerge.Compute(), loopMerge.Error);
            Assert.Equal("", DMeshFullDifference(loopPlain.Result, loopMerge.Result));

            // Dart vertex (single sharp edge) matches smooth; 4-crease corner stays fixed.
            var loopDart = new LoopSubdivision(oct) { Levels = 1 };
            var loopSmooth1 = new LoopSubdivision(oct) { Levels = 1 };
            loopDart.SetCrease(0, 2, double.PositiveInfinity);
            Assert.True(loopDart.Compute(), loopDart.Error);
            Assert.True(loopSmooth1.Compute(), loopSmooth1.Error);
            Assert.Equal(loopSmooth1.Result.GetVertex(0), loopDart.Result.GetVertex(0));

            var loopCorner = new LoopSubdivision(oct) { Levels = 2 };
            loopCorner.SetCrease(0, 2, double.PositiveInfinity);
            loopCorner.SetCrease(0, 3, double.PositiveInfinity);
            loopCorner.SetCrease(0, 4, double.PositiveInfinity);
            Assert.True(loopCorner.Compute(), loopCorner.Error);
            Assert.Equal(oct.GetVertex(0), loopCorner.Result.GetVertex(0));

            // Equatorial hard crease loop stays on z = 0 plane.
            for (int v = 0; v < 4; ++v)
                Assert.Equal(0.0, loopV.Result.GetVertex(v).z, 14);

            // Attributes preserved.
            Assert.True(loopV.Result.HasTriangleGroups);
            Assert.True(loopV.Result.HasVertexUVs);
            Assert.True(loopV.Result.HasVertexColors);
            Assert.True(loopV.Result.HasVertexNormals);
            for (int g = 0; g < 8; ++g)
                Assert.Equal(16, loopV.Result.TriangleIndices().Count(t => loopV.Result.GetTriangleGroup(t) == g));

            // Semi-sharp crease s=2 matches hard through level 2 and smooths at level 3.
            var loopSemi2 = new LoopSubdivision(oct) { Levels = 2 };
            var loopSemi3 = new LoopSubdivision(oct) { Levels = 3 };
            foreach (var l in new[] { loopSemi2, loopSemi3 }) {
                l.SetCrease(0, 2, 2.0);
                l.SetCrease(2, 1, 2.0);
                l.SetCrease(1, 3, 2.0);
                l.SetCrease(3, 0, 2.0);
                Assert.True(l.Compute(), l.Error);
            }
            Assert.Equal("", Invariance.Difference(loopSemi2.Result, loopV.Result));
            var loopHard3 = new LoopSubdivision(oct) { Levels = 3 };
            loopHard3.SetCrease(0, 2, double.PositiveInfinity);
            loopHard3.SetCrease(2, 1, double.PositiveInfinity);
            loopHard3.SetCrease(1, 3, double.PositiveInfinity);
            loopHard3.SetCrease(3, 0, double.PositiveInfinity);
            Assert.True(loopHard3.Compute(), loopHard3.Error);
            Assert.True(loopSemi3.Result.GetVertex(0).Distance(loopHard3.Result.GetVertex(0)) > 1e-4);

            // Linear UV interpolation on flat grid stays exact in the interior.
            DMesh3 uvGrid = MakeTriGrid(3, 3, withUVs: true, withColors: true);
            var uvLoop = new LoopSubdivision(uvGrid) { Levels = 2, BoundaryMode = SubdivisionBoundaryMode.PinAll, PreserveAttributes = true };
            Assert.True(uvLoop.Compute(), uvLoop.Error);
            foreach (int v in uvLoop.Result.VertexIndices()) {
                Vector3d p = uvLoop.Result.GetVertex(v);
                Vector2f uv = uvLoop.Result.GetVertexUV(v);
                Assert.True(Math.Abs(uv.x - (2.0 * p.x + 0.5 * p.y)) < 1e-5, $"uv.x mismatch at {p}: {uv}");
                Assert.True(Math.Abs(uv.y - (3.0 * p.y - 0.25 * p.x)) < 1e-5, $"uv.y mismatch at {p}: {uv}");
            }

            // Sparse DMesh3 (with deleted dummy vertices & triangles before the real octahedron, preserving all attributes).
            var sparse = new DMesh3(true, true, true, true);
            int d0 = sparse.AppendVertex(new Vector3d(9, 9, 9));
            int d1 = sparse.AppendVertex(new Vector3d(9, 10, 9));
            int d2 = sparse.AppendVertex(new Vector3d(10, 9, 9));
            int dt = sparse.AppendTriangle(d0, d1, d2, 99);
            int[] map = new int[oct.MaxVertexID];
            foreach (int v in oct.VertexIndices()) {
                int nv = sparse.AppendVertex(oct.GetVertex(v));
                sparse.SetVertexColor(nv, oct.GetVertexColor(v));
                sparse.SetVertexUV(nv, oct.GetVertexUV(v));
                map[v] = nv;
            }
            foreach (int t in oct.TriangleIndices()) {
                Index3i tri = oct.GetTriangle(t);
                sparse.AppendTriangle(map[tri.a], map[tri.b], map[tri.c], oct.GetTriangleGroup(t));
            }
            sparse.RemoveTriangle(dt, bRemoveIsolatedVertices: true);
            Assert.True(sparse.MaxVertexID > sparse.VertexCount);

            var loopSparse = new LoopSubdivision(sparse) { Levels = 2 };
            loopSparse.SetCrease(map[0], map[2], double.PositiveInfinity);
            loopSparse.SetCrease(map[2], map[1], double.PositiveInfinity);
            loopSparse.SetCrease(map[1], map[3], double.PositiveInfinity);
            loopSparse.SetCrease(map[3], map[0], double.PositiveInfinity);
            Assert.True(loopSparse.Compute(), loopSparse.Error);
            Assert.Equal("", DMeshFullDifference(loopSparse.Result, loopV.Result));
        }

        [Fact]
        public void Loop_FailurePathsAndCancellation()
        {
            var loop = new LoopSubdivision();
            Assert.False(loop.Compute());
            Assert.Equal(SubdivisionStatus.InvalidInput, loop.Status);

            loop.Input = new DMesh3();
            Assert.False(loop.Compute());
            Assert.Equal(SubdivisionStatus.InvalidInput, loop.Status);

            loop.Input = MakeOctahedron();
            loop.Levels = -1;
            Assert.False(loop.Compute());
            Assert.Equal(SubdivisionStatus.InvalidInput, loop.Status);
            loop.Levels = 1;

            loop.SetCreaseEdge(9999, 1.0);
            Assert.False(loop.Compute());
            Assert.Equal(SubdivisionStatus.InvalidInput, loop.Status);
            loop.ClearCreases();

            loop.SetCrease(0, 2, double.NaN);
            Assert.False(loop.Compute());
            Assert.Equal(SubdivisionStatus.InvalidInput, loop.Status);
            loop.ClearCreases();

            DMesh3 badV = MakeOctahedron();
            badV.SetVertex(0, new Vector3d(double.PositiveInfinity, 0, 0));
            loop.Input = badV;
            Assert.False(loop.Compute());
            Assert.Equal(SubdivisionStatus.InvalidInput, loop.Status);

            // Bowtie vertex in DMesh3
            var bowtie = new DMesh3();
            bowtie.AppendVertex(new Vector3d(0, 0, 0));
            bowtie.AppendVertex(new Vector3d(1, 0, 0)); bowtie.AppendVertex(new Vector3d(0, 1, 0));
            bowtie.AppendVertex(new Vector3d(-1, 0, 0)); bowtie.AppendVertex(new Vector3d(0, -1, 0));
            bowtie.AppendTriangle(0, 1, 2);
            bowtie.AppendTriangle(0, 3, 4);
            loop.Input = bowtie;
            Assert.False(loop.Compute());
            Assert.Equal(SubdivisionStatus.NonManifoldEdge, loop.Status);

            loop.Input = MakeOctahedron();
            loop.Levels = 3;
            loop.MaxOutputTriangles = 100;
            Assert.False(loop.Compute());
            Assert.Equal(SubdivisionStatus.FaceLimitExceeded, loop.Status);
            loop.MaxOutputTriangles = 4_000_000;

            using (var cts = new CancellationTokenSource()) {
                cts.Cancel();
                loop.Cancellation = cts.Token;
                Assert.False(loop.Compute());
                Assert.Equal(SubdivisionStatus.Cancelled, loop.Status);
            }
        }

        // ---- mandatory CLAUDE.md invariance, reuse, determinism & perf sanity ----

        [Fact]
        public void CatmullClark_SimilarityAll_Invariance()
        {
            DPolyMesh cube = MakeCubePoly();
            var baseline = new CatmullClarkSubdivision(cube) { Levels = 2, ProjectToLimitSurface = true, ComputeLimitNormals = true };
            baseline.SetCrease(0, 1, 1.5);
            Assert.True(baseline.Compute(), baseline.Error);

            double baseVol = Invariance.Volume(baseline.Result.ToDMesh3(out _));
            double baseArea = Invariance.Area(baseline.Result.ToDMesh3(out _));

            foreach (Similarity s in Similarity.All()) {
                DPolyMesh tx = TransformPoly(cube, s);
                var cc = new CatmullClarkSubdivision(tx) { Levels = 2, ProjectToLimitSurface = true, ComputeLimitNormals = true };
                cc.SetCrease(0, 1, 1.5);
                Assert.True(cc.Compute(), $"{s.Name}: {cc.Error}");
                Assert.Equal(baseline.Result.VertexCount, cc.Result.VertexCount);
                Assert.Equal(baseline.Result.FaceCount, cc.Result.FaceCount);

                if (s.IsExact) {
                    for (int v = 0; v < cc.Result.VertexCount; ++v) {
                        Vector3d inv = s.Inverse(cc.Result.GetVertex(v));
                        Vector3d b = baseline.Result.GetVertex(v);
                        Assert.Equal(BitConverter.DoubleToInt64Bits(b.x), BitConverter.DoubleToInt64Bits(inv.x));
                        Assert.Equal(BitConverter.DoubleToInt64Bits(b.y), BitConverter.DoubleToInt64Bits(inv.y));
                        Assert.Equal(BitConverter.DoubleToInt64Bits(b.z), BitConverter.DoubleToInt64Bits(inv.z));
                    }
                    Assert.Equal("", NormalsDifference(baseline.LimitNormals, cc.LimitNormals));
                } else {
                    double tol = 16.0 * s.Resolution(2.0);
                    double nTol = Math.Max(1e-10, tol);
                    for (int v = 0; v < cc.Result.VertexCount; ++v) {
                        double d = s.Inverse(cc.Result.GetVertex(v)).Distance(baseline.Result.GetVertex(v));
                        Assert.True(d <= tol, $"{s.Name} v{v}: diff {d} > {tol}");
                        Vector3d nBack = s.Rotation.Transpose() * cc.LimitNormals[v];
                        double nd = nBack.Distance(baseline.LimitNormals[v]);
                        Assert.True(nd <= nTol, $"{s.Name} n{v}: diff {nd} > {nTol}");
                    }
                    DMesh3 tri = cc.Result.ToDMesh3(out _);
                    Assert.InRange(Invariance.Volume(tri) / (baseVol * s.Scale * s.Scale * s.Scale), 0.9999, 1.0001);
                    Assert.InRange(Invariance.Area(tri) / (baseArea * s.Scale * s.Scale), 0.9999, 1.0001);
                }
            }
        }

        static int FloatBits(float f) => BitConverter.ToInt32(BitConverter.GetBytes(f), 0);

        static string DMeshFullDifference(DMesh3 x, DMesh3 y)
        {
            string geom = Invariance.Difference(x, y);
            if (geom != "")
                return geom;
            if (x.HasTriangleGroups != y.HasTriangleGroups) return "groups presence differs";
            if (x.HasVertexNormals != y.HasVertexNormals) return "normals presence differs";
            if (x.HasVertexUVs != y.HasVertexUVs) return "uvs presence differs";
            if (x.HasVertexColors != y.HasVertexColors) return "colors presence differs";
            if (x.HasTriangleGroups) {
                for (int t = 0; t < x.MaxTriangleID; ++t)
                    if (x.IsTriangle(t) && x.GetTriangleGroup(t) != y.GetTriangleGroup(t))
                        return $"group {t}: {x.GetTriangleGroup(t)} vs {y.GetTriangleGroup(t)}";
            }
            for (int v = 0; v < x.MaxVertexID; ++v) {
                if (!x.IsVertex(v)) continue;
                if (x.HasVertexNormals) {
                    Vector3f a = x.GetVertexNormal(v), b = y.GetVertexNormal(v);
                    if (FloatBits(a.x) != FloatBits(b.x) ||
                        FloatBits(a.y) != FloatBits(b.y) ||
                        FloatBits(a.z) != FloatBits(b.z))
                        return $"normal {v}: {a} vs {b}";
                }
                if (x.HasVertexUVs) {
                    Vector2f a = x.GetVertexUV(v), b = y.GetVertexUV(v);
                    if (FloatBits(a.x) != FloatBits(b.x) ||
                        FloatBits(a.y) != FloatBits(b.y))
                        return $"uv {v}: {a} vs {b}";
                }
                if (x.HasVertexColors) {
                    Vector3f a = x.GetVertexColor(v), b = y.GetVertexColor(v);
                    if (FloatBits(a.x) != FloatBits(b.x) ||
                        FloatBits(a.y) != FloatBits(b.y) ||
                        FloatBits(a.z) != FloatBits(b.z))
                        return $"color {v}: {a} vs {b}";
                }
            }
            return "";
        }

        [Fact]
        public void Loop_SimilarityAll_Invariance()
        {
            DMesh3 oct = MakeOctahedron(withColors: true, withUVs: true);
            var baseline = new LoopSubdivision(oct) { Levels = 2, ProjectToLimitSurface = true, PreserveAttributes = true };
            baseline.SetCrease(0, 2, 1.5);
            Assert.True(baseline.Compute(), baseline.Error);

            double baseVol = Invariance.Volume(baseline.Result);
            double baseArea = Invariance.Area(baseline.Result);

            foreach (Similarity s in Similarity.All()) {
                DMesh3 tx = Invariance.Transformed(oct, s);
                var loop = new LoopSubdivision(tx) { Levels = 2, ProjectToLimitSurface = true, PreserveAttributes = true };
                loop.SetCrease(0, 2, 1.5);
                Assert.True(loop.Compute(), $"{s.Name}: {loop.Error}");
                Assert.Equal(baseline.Result.VertexCount, loop.Result.VertexCount);
                Assert.Equal(baseline.Result.TriangleCount, loop.Result.TriangleCount);

                if (s.IsExact) {
                    for (int v = 0; v < loop.Result.VertexCount; ++v) {
                        Vector3d inv = s.Inverse(loop.Result.GetVertex(v));
                        Vector3d b = baseline.Result.GetVertex(v);
                        Assert.Equal(BitConverter.DoubleToInt64Bits(b.x), BitConverter.DoubleToInt64Bits(inv.x));
                        Assert.Equal(BitConverter.DoubleToInt64Bits(b.y), BitConverter.DoubleToInt64Bits(inv.y));
                        Assert.Equal(BitConverter.DoubleToInt64Bits(b.z), BitConverter.DoubleToInt64Bits(inv.z));
                        Vector3f nb = baseline.Result.GetVertexNormal(v);
                        Vector3f ni = loop.Result.GetVertexNormal(v);
                        Assert.Equal(FloatBits(nb.x), FloatBits(ni.x));
                        Assert.Equal(FloatBits(nb.y), FloatBits(ni.y));
                        Assert.Equal(FloatBits(nb.z), FloatBits(ni.z));
                    }
                } else {
                    double tol = 16.0 * s.Resolution(2.0);
                    for (int v = 0; v < loop.Result.VertexCount; ++v) {
                        double d = s.Inverse(loop.Result.GetVertex(v)).Distance(baseline.Result.GetVertex(v));
                        Assert.True(d <= tol, $"{s.Name} v{v}: diff {d} > {tol}");
                        Vector3d nBack = s.Rotation.Transpose() * (Vector3d)loop.Result.GetVertexNormal(v);
                        Assert.True(nBack.Distance((Vector3d)baseline.Result.GetVertexNormal(v)) < 1e-5, $"{s.Name} n{v}");
                    }
                    Assert.InRange(Invariance.Volume(loop.Result) / (baseVol * s.Scale * s.Scale * s.Scale), 0.9999, 1.0001);
                    Assert.InRange(Invariance.Area(loop.Result) / (baseArea * s.Scale * s.Scale), 0.9999, 1.0001);
                }
            }
        }

        [Fact]
        public void Both_Reuse_ResetsStateMatchesDifferentMeshAndRecoversFromCancel()
        {
            DPolyMesh cube = MakeCubePoly();
            var cc = new CatmullClarkSubdivision(cube) { Levels = 2, ProjectToLimitSurface = true, ComputeLimitNormals = true };
            cc.SetCrease(0, 1, 1.5);
            Assert.True(cc.Compute(), cc.Error);
            DPolyMesh r1 = cc.Result;
            Vector3d[] n1 = cc.LimitNormals;
            Assert.True(cc.Compute(), cc.Error);
            Assert.Equal("", PolyDifference(r1, cc.Result));
            Assert.Equal("", NormalsDifference(n1, cc.LimitNormals));

            // Subsequent failing run clears Result and LimitNormals.
            cc.Levels = -1;
            Assert.False(cc.Compute());
            Assert.Null(cc.Result);
            Assert.Null(cc.LimitNormals);

            // Reuse with a different mesh B after ClearCreases matches a fresh instance bit-for-bit.
            DPolyMesh prism = MakeNGonPrism(5);
            cc.ClearCreases();
            cc.Input = prism;
            cc.Levels = 1;
            Assert.True(cc.Compute(), cc.Error);
            var ccFresh = new CatmullClarkSubdivision(prism) { Levels = 1, ProjectToLimitSurface = true, ComputeLimitNormals = true };
            Assert.True(ccFresh.Compute(), ccFresh.Error);
            Assert.Equal("", PolyDifference(ccFresh.Result, cc.Result));
            Assert.Equal("", NormalsDifference(ccFresh.LimitNormals, cc.LimitNormals));

            // Cancel, then clear cancellation and reuse cleanly.
            using (var cts = new CancellationTokenSource()) {
                cts.Cancel();
                cc.Cancellation = cts.Token;
                Assert.False(cc.Compute());
                Assert.Equal(SubdivisionStatus.Cancelled, cc.Status);
            }
            cc.Cancellation = default;
            Assert.True(cc.Compute(), cc.Error);
            Assert.Equal("", PolyDifference(ccFresh.Result, cc.Result));

            // Same reuse checks for LoopSubdivision.
            DMesh3 oct = MakeOctahedron(withColors: true, withUVs: true);
            var loop = new LoopSubdivision(oct) { Levels = 2, ProjectToLimitSurface = true, PreserveAttributes = true };
            loop.SetCrease(0, 2, 1.5);
            Assert.True(loop.Compute(), loop.Error);
            DMesh3 l1 = loop.Result;
            Assert.True(loop.Compute(), loop.Error);
            Assert.Equal("", DMeshFullDifference(l1, loop.Result));

            loop.Levels = -1;
            Assert.False(loop.Compute());
            Assert.Null(loop.Result);

            DMesh3 ico = MakeIcosahedron();
            loop.ClearCreases();
            loop.Input = ico;
            loop.Levels = 1;
            Assert.True(loop.Compute(), loop.Error);
            var loopFresh = new LoopSubdivision(ico) { Levels = 1, ProjectToLimitSurface = true, PreserveAttributes = true };
            Assert.True(loopFresh.Compute(), loopFresh.Error);
            Assert.Equal("", DMeshFullDifference(loopFresh.Result, loop.Result));

            using (var cts = new CancellationTokenSource()) {
                cts.Cancel();
                loop.Cancellation = cts.Token;
                Assert.False(loop.Compute());
                Assert.Equal(SubdivisionStatus.Cancelled, loop.Status);
            }
            loop.Cancellation = default;
            Assert.True(loop.Compute(), loop.Error);
            Assert.Equal("", DMeshFullDifference(loopFresh.Result, loop.Result));
        }

        [Collection(WallClockCollection.Name)]
        public class WallClock
        {
            [Fact]
            public void CatmullClark_ParallelMatchesSerialBitExact_100k()
            {
                DPolyMesh bigQuad = MakeQuadGridPoly(160, 160, (x, y) => 0.1 * Math.Sin(4.0 * x) * Math.Cos(4.0 * y));
                var ccSerial = new CatmullClarkSubdivision(bigQuad) { Levels = 1, UseParallel = false, ProjectToLimitSurface = true, ComputeLimitNormals = true };
                var ccPar = new CatmullClarkSubdivision(bigQuad) { Levels = 1, UseParallel = true, ProjectToLimitSurface = true, ComputeLimitNormals = true };
                Assert.True(ccSerial.Compute(), ccSerial.Error);
                var sw = Stopwatch.StartNew();
                Assert.True(ccPar.Compute(), ccPar.Error);
                sw.Stop();
                Assert.Equal(102400, ccPar.Result.FaceCount);
                Assert.Equal("", PolyDifference(ccSerial.Result, ccPar.Result));
                Assert.Equal("", NormalsDifference(ccSerial.LimitNormals, ccPar.LimitNormals));
                Assert.True(sw.Elapsed.TotalSeconds < 5.0, $"Catmull-Clark 102k took {sw.Elapsed.TotalSeconds:F3}s");

                var ccRev = new CatmullClarkSubdivision(bigQuad) { Levels = 1, UseParallel = true, ProjectToLimitSurface = true, ComputeLimitNormals = true };
                gParallel.SerialOnThisThread = true;
                gParallel.SerialOrderOnThisThread = -1;
                try {
                    Assert.True(ccRev.Compute(), ccRev.Error);
                } finally {
                    gParallel.SerialOrderOnThisThread = 0;
                    gParallel.SerialOnThisThread = false;
                }
                Assert.Equal("", PolyDifference(ccSerial.Result, ccRev.Result));
                Assert.Equal("", NormalsDifference(ccSerial.LimitNormals, ccRev.LimitNormals));
            }

            [Fact]
            public void Loop_ParallelMatchesSerialBitExact_100k()
            {
                DMesh3 bigTri = MakeTriGrid(112, 112, (x, y) => 0.1 * Math.Sin(4.0 * x) * Math.Cos(4.0 * y), withUVs: true, withColors: true);
                var loopSerial = new LoopSubdivision(bigTri) { Levels = 1, UseParallel = false, ProjectToLimitSurface = true, PreserveAttributes = true };
                var loopPar = new LoopSubdivision(bigTri) { Levels = 1, UseParallel = true, ProjectToLimitSurface = true, PreserveAttributes = true };
                Assert.True(loopSerial.Compute(), loopSerial.Error);
                var sw = Stopwatch.StartNew();
                Assert.True(loopPar.Compute(), loopPar.Error);
                sw.Stop();
                Assert.Equal(100352, loopPar.Result.TriangleCount);
                Assert.Equal("", DMeshFullDifference(loopSerial.Result, loopPar.Result));
                Assert.True(sw.Elapsed.TotalSeconds < 5.0, $"Loop 100k took {sw.Elapsed.TotalSeconds:F3}s");

                var loopRev = new LoopSubdivision(bigTri) { Levels = 1, UseParallel = true, ProjectToLimitSurface = true, PreserveAttributes = true };
                gParallel.SerialOnThisThread = true;
                gParallel.SerialOrderOnThisThread = -1;
                try {
                    Assert.True(loopRev.Compute(), loopRev.Error);
                } finally {
                    gParallel.SerialOrderOnThisThread = 0;
                    gParallel.SerialOnThisThread = false;
                }
                Assert.Equal("", DMeshFullDifference(loopSerial.Result, loopRev.Result));
            }
        }

        // ---- review regression tests (Findings 1-9) ----

        [Fact]
        public void BoundaryNormals_PinAllAndHardInteriorCrease_UseCornerAverageNormal()
        {
            Func<double, double, double> zFn = (x, y) => 0.35 * (x * x - y * y) + 0.2 * x * y;

            // Catmull-Clark PinAll on curved fans k=2,3,4 matches exact incident corner-normal average.
            for (int quads = 2; quads <= 4; ++quads) {
                DPolyMesh fan = MakeBoundaryFanPoly(quads, zFn);
                var ccPin = new CatmullClarkSubdivision(fan) {
                    Levels = 0, BoundaryMode = SubdivisionBoundaryMode.PinAll, ProjectToLimitSurface = true, ComputeLimitNormals = true
                };
                Assert.True(ccPin.Compute(), ccPin.Error);
                Assert.Equal(fan.GetVertex(0), ccPin.Result.GetVertex(0));
                Vector3d expected = ComputeAverageVertexNormal(fan, 0);
                Assert.True(ccPin.LimitNormals[0].Distance(expected) < 1e-12, $"CC PinAll k={quads}: {ccPin.LimitNormals[0]} vs {expected}");

                // Smooth boundary mode with an interior hard crease meeting vertex 0 pins vertex 0 and uses corner normal.
                var ccCrease = new CatmullClarkSubdivision(fan) {
                    Levels = 0, BoundaryMode = SubdivisionBoundaryMode.Smooth, ProjectToLimitSurface = true, ComputeLimitNormals = true
                };
                ccCrease.SetCrease(0, 2, double.PositiveInfinity);
                Assert.True(ccCrease.Compute(), ccCrease.Error);
                Assert.Equal(fan.GetVertex(0), ccCrease.Result.GetVertex(0));
                Assert.True(ccCrease.LimitNormals[0].Distance(expected) < 1e-12, $"CC bnd+hard k={quads}: {ccCrease.LimitNormals[0]} vs {expected}");
            }

            // Loop PinAll and Smooth+hard interior crease on curved fans k=2,3,4,5.
            for (int tris = 2; tris <= 5; ++tris) {
                DMesh3 fan = MakeBoundaryFanTri(tris, zFn);
                var loopPin = new LoopSubdivision(fan) {
                    Levels = 0, BoundaryMode = SubdivisionBoundaryMode.PinAll, ProjectToLimitSurface = true, PreserveAttributes = true
                };
                Assert.True(loopPin.Compute(), loopPin.Error);
                Assert.Equal(fan.GetVertex(0), loopPin.Result.GetVertex(0));
                Vector3d expected = ComputeAverageVertexNormal(fan, 0);
                Assert.True(((Vector3d)loopPin.Result.GetVertexNormal(0)).Distance(expected) < 1e-6, $"Loop PinAll k={tris}");

                var loopCrease = new LoopSubdivision(fan) {
                    Levels = 0, BoundaryMode = SubdivisionBoundaryMode.Smooth, ProjectToLimitSurface = true, PreserveAttributes = true
                };
                loopCrease.SetCrease(0, 2, double.PositiveInfinity);
                Assert.True(loopCrease.Compute(), loopCrease.Error);
                Assert.Equal(fan.GetVertex(0), loopCrease.Result.GetVertex(0));
                Assert.True(((Vector3d)loopCrease.Result.GetVertexNormal(0)).Distance(expected) < 1e-6, $"Loop bnd+hard k={tris}");
            }
        }

        [Fact]
        public void FractionalCreases_SingleFractionalEdge_IsContinuousAcrossBoundaryAndMixedInfiniteRegimes()
        {
            Func<double, double, double> zFn = (x, y) => 0.3 * (x * x - y * y) + 0.15 * x * y;
            DPolyMesh qFan = MakeBoundaryFanPoly(3, zFn);

            // Boundary vertex meeting fractional interior crease: s=0.001 close to s=0; s=1.999 (decays to 0.999) close to s=+inf.
            var cc0 = new CatmullClarkSubdivision(qFan) { Levels = 1, ProjectToLimitSurface = true, ComputeLimitNormals = true };
            var ccSmall = new CatmullClarkSubdivision(qFan) { Levels = 1, ProjectToLimitSurface = true, ComputeLimitNormals = true };
            var ccNear2 = new CatmullClarkSubdivision(qFan) { Levels = 1, ProjectToLimitSurface = true, ComputeLimitNormals = true };
            var ccInf = new CatmullClarkSubdivision(qFan) { Levels = 1, ProjectToLimitSurface = true, ComputeLimitNormals = true };
            ccSmall.SetCrease(0, 2, 0.001);
            ccNear2.SetCrease(0, 2, 1.999);
            ccInf.SetCrease(0, 2, double.PositiveInfinity);
            Assert.True(cc0.Compute() && ccSmall.Compute() && ccNear2.Compute() && ccInf.Compute());
            Assert.True(ccSmall.Result.GetVertex(0).Distance(cc0.Result.GetVertex(0)) < 0.01, "CC bnd s->0 pos");
            Assert.True(ccSmall.LimitNormals[0].Distance(cc0.LimitNormals[0]) < 0.01, "CC bnd s->0 n");
            Assert.True(ccNear2.Result.GetVertex(0).Distance(ccInf.Result.GetVertex(0)) < 0.01, "CC bnd s->inf pos");
            Assert.True(ccNear2.LimitNormals[0].Distance(ccInf.LimitNormals[0]) < 0.01, "CC bnd s->inf n");

            // Interior cube vertex: 1 inf + 1 frac (s=0.001 near dart s=0; s=0.999 near 2-hard crease).
            DPolyMesh cube = MakeCubePoly();
            var cDart0 = new CatmullClarkSubdivision(cube) { Levels = 0, ProjectToLimitSurface = true, ComputeLimitNormals = true };
            var cDartSmall = new CatmullClarkSubdivision(cube) { Levels = 0, ProjectToLimitSurface = true, ComputeLimitNormals = true };
            var cDartNear1 = new CatmullClarkSubdivision(cube) { Levels = 0, ProjectToLimitSurface = true, ComputeLimitNormals = true };
            var cTwoHard = new CatmullClarkSubdivision(cube) { Levels = 0, ProjectToLimitSurface = true, ComputeLimitNormals = true };
            cDart0.SetCrease(0, 1, double.PositiveInfinity);
            cDartSmall.SetCrease(0, 1, double.PositiveInfinity); cDartSmall.SetCrease(0, 3, 0.001);
            cDartNear1.SetCrease(0, 1, double.PositiveInfinity); cDartNear1.SetCrease(0, 3, 0.999);
            cTwoHard.SetCrease(0, 1, double.PositiveInfinity); cTwoHard.SetCrease(0, 3, double.PositiveInfinity);
            Assert.True(cDart0.Compute() && cDartSmall.Compute() && cDartNear1.Compute() && cTwoHard.Compute());
            Assert.True(cDartSmall.Result.GetVertex(0).Distance(cDart0.Result.GetVertex(0)) < 0.01, "CC 1h+1f s->0");
            Assert.True(cDartNear1.Result.GetVertex(0).Distance(cTwoHard.Result.GetVertex(0)) < 0.01, "CC 1h+1f s->1");

            // Interior cube vertex: 2 hard + 1 frac (s=0.001 near 2-hard; s=0.999 near 3-hard corner).
            var c2hSmall = new CatmullClarkSubdivision(cube) { Levels = 0, ProjectToLimitSurface = true, ComputeLimitNormals = true };
            var c2hNear1 = new CatmullClarkSubdivision(cube) { Levels = 0, ProjectToLimitSurface = true, ComputeLimitNormals = true };
            var c3h = new CatmullClarkSubdivision(cube) { Levels = 0, ProjectToLimitSurface = true, ComputeLimitNormals = true };
            c2hSmall.SetCrease(0, 1, double.PositiveInfinity); c2hSmall.SetCrease(0, 3, double.PositiveInfinity); c2hSmall.SetCrease(0, 4, 0.001);
            c2hNear1.SetCrease(0, 1, double.PositiveInfinity); c2hNear1.SetCrease(0, 3, double.PositiveInfinity); c2hNear1.SetCrease(0, 4, 0.999);
            c3h.SetCrease(0, 1, double.PositiveInfinity); c3h.SetCrease(0, 3, double.PositiveInfinity); c3h.SetCrease(0, 4, double.PositiveInfinity);
            Assert.True(c2hSmall.Compute() && c2hNear1.Compute() && c3h.Compute());
            Assert.True(c2hSmall.Result.GetVertex(0).Distance(cTwoHard.Result.GetVertex(0)) < 0.01, "CC 2h+1f s->0");
            Assert.True(c2hNear1.Result.GetVertex(0).Distance(c3h.Result.GetVertex(0)) < 0.01, "CC 2h+1f s->1");

            // Fractional s=0.5 with limit projection and normals stays strictly finite and normalized.
            var cHalf = new CatmullClarkSubdivision(cube) { Levels = 0, ProjectToLimitSurface = true, ComputeLimitNormals = true };
            cHalf.SetCrease(0, 1, 0.5); cHalf.SetCrease(0, 3, 0.5);
            Assert.True(cHalf.Compute(), cHalf.Error);
            Assert.InRange(cHalf.LimitNormals[0].Length, 0.999999, 1.000001);

            // Same boundary continuity check on Loop (s=0.001 vs 0; s=1.999 decaying to 0.999 vs +inf).
            DMesh3 tFan = MakeBoundaryFanTri(3, zFn);
            var l0 = new LoopSubdivision(tFan) { Levels = 1, ProjectToLimitSurface = true, PreserveAttributes = true };
            var lSmall = new LoopSubdivision(tFan) { Levels = 1, ProjectToLimitSurface = true, PreserveAttributes = true };
            var lNear2 = new LoopSubdivision(tFan) { Levels = 1, ProjectToLimitSurface = true, PreserveAttributes = true };
            var lInf = new LoopSubdivision(tFan) { Levels = 1, ProjectToLimitSurface = true, PreserveAttributes = true };
            lSmall.SetCrease(0, 2, 0.001);
            lNear2.SetCrease(0, 2, 1.999);
            lInf.SetCrease(0, 2, double.PositiveInfinity);
            Assert.True(l0.Compute() && lSmall.Compute() && lNear2.Compute() && lInf.Compute());
            Assert.True(lSmall.Result.GetVertex(0).Distance(l0.Result.GetVertex(0)) < 0.01, "Loop bnd s->0 pos");
            Assert.True(((Vector3d)lSmall.Result.GetVertexNormal(0)).Distance((Vector3d)l0.Result.GetVertexNormal(0)) < 0.01, "Loop bnd s->0 n");
            Assert.True(lNear2.Result.GetVertex(0).Distance(lInf.Result.GetVertex(0)) < 0.01, "Loop bnd s->inf pos");
            Assert.True(((Vector3d)lNear2.Result.GetVertexNormal(0)).Distance((Vector3d)lInf.Result.GetVertexNormal(0)) < 0.01, "Loop bnd s->inf n");
        }

        [Fact]
        public void ExtremeCoordinateRanges_AndIsolatedVertices_StayFiniteAndExact()
        {
            // ±1e308 cube & octahedron stay finite and produce unit limit normals.
            double big = 1e308;
            DPolyMesh bigCube = TransformPoly(MakeCubePoly(), new Similarity("1e308", big, Matrix3d.Identity, new Vector3d(-0.5 * big, -0.5 * big, -0.5 * big)));
            var ccBig = new CatmullClarkSubdivision(bigCube) { Levels = 1, ProjectToLimitSurface = true, ComputeLimitNormals = true };
            Assert.True(ccBig.Compute(), ccBig.Error);
            Assert.All(ccBig.Result.VertexCoordinates, c => Assert.True(MathUtil.IsFinite(c)));
            Assert.All(ccBig.LimitNormals, n => Assert.InRange(n.Length, 0.999999, 1.000001));

            DMesh3 bigOct = Invariance.Transformed(MakeOctahedron(), new Similarity("1e308", big, Matrix3d.Identity, Vector3d.Zero));
            var loopBig = new LoopSubdivision(bigOct) { Levels = 1, ProjectToLimitSurface = true, PreserveAttributes = true };
            Assert.True(loopBig.Compute(), loopBig.Error);
            Assert.True(Invariance.AllFinite(loopBig.Result));
            Assert.All(loopBig.Result.VertexIndices(), v => Assert.InRange(((Vector3d)loopBig.Result.GetVertexNormal(v)).Length, 0.9999, 1.0001));

            // Exact 2^520 and 2^-520 scaling: positions scale bit-exact and normals match baseline (never vanish to zero).
            DPolyMesh cube = MakeCubePoly();
            var ccBase = new CatmullClarkSubdivision(cube) { Levels = 1, ProjectToLimitSurface = true, ComputeLimitNormals = true };
            Assert.True(ccBase.Compute(), ccBase.Error);
            DMesh3 oct = MakeOctahedron();
            var loopBase = new LoopSubdivision(oct) { Levels = 1, ProjectToLimitSurface = true, PreserveAttributes = true };
            Assert.True(loopBase.Compute(), loopBase.Error);

            double[] scales = { Math.Pow(2.0, -520), Math.Pow(2.0, 520) };
            foreach (double sc in scales) {
                var s = new Similarity($"2^{Math.Log(sc, 2)}", sc, Matrix3d.Identity, Vector3d.Zero);
                var ccS = new CatmullClarkSubdivision(TransformPoly(cube, s)) { Levels = 1, ProjectToLimitSurface = true, ComputeLimitNormals = true };
                Assert.True(ccS.Compute(), ccS.Error);
                Assert.Equal("", NormalsDifference(ccBase.LimitNormals, ccS.LimitNormals));
                for (int v = 0; v < ccS.Result.VertexCount; ++v)
                    Assert.Equal(ccBase.Result.GetVertex(v), s.Inverse(ccS.Result.GetVertex(v)));

                var loopS = new LoopSubdivision(Invariance.Transformed(oct, s)) { Levels = 1, ProjectToLimitSurface = true, PreserveAttributes = true };
                Assert.True(loopS.Compute(), loopS.Error);
                for (int v = 0; v < loopS.Result.VertexCount; ++v) {
                    Assert.Equal(loopBase.Result.GetVertex(v), s.Inverse(loopS.Result.GetVertex(v)));
                    Assert.Equal(loopBase.Result.GetVertexNormal(v), loopS.Result.GetVertexNormal(v));
                }
            }

            // Isolated extreme vertex beside a UTM cube does not corrupt local framing or itself.
            DPolyMesh utmWithIso = TransformPoly(cube, Similarity.Utm);
            int isoId = utmWithIso.AppendVertex(1e308, -1e308, 1e308);
            var ccIso = new CatmullClarkSubdivision(utmWithIso) { Levels = 1, ProjectToLimitSurface = true, ComputeLimitNormals = true };
            Assert.True(ccIso.Compute(), ccIso.Error);
            Assert.Equal(new Vector3d(1e308, -1e308, 1e308), ccIso.Result.GetVertex(isoId));
            Assert.Equal(Vector3d.Zero, ccIso.LimitNormals[isoId]);
            Assert.True(ccIso.LimitNormals[0].Distance(ccBase.LimitNormals[0]) < 1e-12);
        }

        [Fact]
        public void FaceLimits_DefaultsExactCapOverflowAndNonFiniteAttributes()
        {
            var ccDefault = new CatmullClarkSubdivision();
            var loopDefault = new LoopSubdivision();
            Assert.Equal(2_000_000, ccDefault.MaxOutputFaces);
            Assert.Equal(4_000_000, loopDefault.MaxOutputTriangles);

            DPolyMesh cube = MakeCubePoly();
            ccDefault.Input = cube;
            ccDefault.Levels = 1;
            ccDefault.MaxOutputFaces = 0;
            Assert.False(ccDefault.Compute());
            Assert.Equal(SubdivisionStatus.InvalidInput, ccDefault.Status);
            ccDefault.MaxOutputFaces = -5;
            Assert.False(ccDefault.Compute());
            Assert.Equal(SubdivisionStatus.InvalidInput, ccDefault.Status);
            ccDefault.MaxOutputFaces = 24;
            Assert.True(ccDefault.Compute(), ccDefault.Error);
            ccDefault.MaxOutputFaces = 23;
            Assert.False(ccDefault.Compute());
            Assert.Equal(SubdivisionStatus.FaceLimitExceeded, ccDefault.Status);
            ccDefault.MaxOutputFaces = int.MaxValue;
            ccDefault.Levels = 20;
            Assert.False(ccDefault.Compute());
            Assert.Equal(SubdivisionStatus.FaceLimitExceeded, ccDefault.Status);

            DMesh3 oct = MakeOctahedron();
            loopDefault.Input = oct;
            loopDefault.Levels = 1;
            loopDefault.MaxOutputTriangles = 0;
            Assert.False(loopDefault.Compute());
            Assert.Equal(SubdivisionStatus.InvalidInput, loopDefault.Status);
            loopDefault.MaxOutputTriangles = -5;
            Assert.False(loopDefault.Compute());
            Assert.Equal(SubdivisionStatus.InvalidInput, loopDefault.Status);
            loopDefault.MaxOutputTriangles = 32;
            Assert.True(loopDefault.Compute(), loopDefault.Error);
            loopDefault.MaxOutputTriangles = 31;
            Assert.False(loopDefault.Compute());
            Assert.Equal(SubdivisionStatus.FaceLimitExceeded, loopDefault.Status);
            loopDefault.MaxOutputTriangles = int.MaxValue;
            loopDefault.Levels = 20;
            Assert.False(loopDefault.Compute());
            Assert.Equal(SubdivisionStatus.FaceLimitExceeded, loopDefault.Status);

            // Non-finite UV and color rejected when PreserveAttributes = true, ignored when false.
            DMesh3 badUV = MakeOctahedron(withColors: true, withUVs: true);
            badUV.SetVertexUV(0, new Vector2f(float.NaN, 0.0f));
            var loopBadUV = new LoopSubdivision(badUV) { PreserveAttributes = true };
            Assert.False(loopBadUV.Compute());
            Assert.Equal(SubdivisionStatus.InvalidInput, loopBadUV.Status);
            loopBadUV.PreserveAttributes = false;
            Assert.True(loopBadUV.Compute(), loopBadUV.Error);

            DMesh3 badCol = MakeOctahedron(withColors: true, withUVs: true);
            badCol.SetVertexColor(0, new Vector3f(0.0f, float.PositiveInfinity, 0.0f));
            var loopBadCol = new LoopSubdivision(badCol) { PreserveAttributes = true };
            Assert.False(loopBadCol.Compute());
            Assert.Equal(SubdivisionStatus.InvalidInput, loopBadCol.Status);
        }

        [Fact]
        public void EdgeCases_SingleFacesLargeBoundaryFanAndTwoFaceShell()
        {
            // Single triangle & single quad in Catmull-Clark.
            var singleTriPoly = new DPolyMesh();
            singleTriPoly.AppendVertex(0, 0, 0); singleTriPoly.AppendVertex(1, 0, 0); singleTriPoly.AppendVertex(0, 1, 0);
            singleTriPoly.AppendTriangle(0, 1, 2);
            var ccTri = new CatmullClarkSubdivision(singleTriPoly) { Levels = 2, ProjectToLimitSurface = true, ComputeLimitNormals = true };
            Assert.True(ccTri.Compute(), ccTri.Error);
            Assert.True(ccTri.Result.IsAllQuads());
            Assert.Equal(3 * 4, ccTri.Result.FaceCount);

            var singleQuad = new DPolyMesh();
            singleQuad.AppendVertex(0, 0, 0); singleQuad.AppendVertex(1, 0, 0); singleQuad.AppendVertex(1, 1, 0); singleQuad.AppendVertex(0, 1, 0);
            singleQuad.AppendQuad(0, 1, 2, 3);
            var ccQuad = new CatmullClarkSubdivision(singleQuad) { Levels = 2, ProjectToLimitSurface = true, ComputeLimitNormals = true };
            Assert.True(ccQuad.Compute(), ccQuad.Error);
            Assert.Equal(16, ccQuad.Result.FaceCount);

            // Single triangle in Loop.
            var singleTri = new DMesh3(true, false, false, false);
            singleTri.AppendVertex(new Vector3d(0, 0, 0)); singleTri.AppendVertex(new Vector3d(1, 0, 0)); singleTri.AppendVertex(new Vector3d(0, 1, 0));
            singleTri.AppendTriangle(0, 1, 2);
            var loopTri = new LoopSubdivision(singleTri) { Levels = 2, ProjectToLimitSurface = true, PreserveAttributes = true };
            Assert.True(loopTri.Compute(), loopTri.Error);
            Assert.Equal(16, loopTri.Result.TriangleCount);

            // Large boundary fan (k = 16) in Loop exercises cancellation-free cot(theta/2) path.
            Func<double, double, double> zFn = (x, y) => 0.15 * (x * x - y * y) + 0.05 * x * y;
            DMesh3 fan16 = MakeBoundaryFanTri(16, zFn);
            var l16Lim = new LoopSubdivision(fan16) { Levels = 0, ProjectToLimitSurface = true, PreserveAttributes = true };
            var l16Hi = new LoopSubdivision(fan16) { Levels = 4, PreserveAttributes = true };
            Assert.True(l16Lim.Compute() && l16Hi.Compute());
            Vector3d n16Hi = ComputeAverageVertexNormal(l16Hi.Result, 0);
            Assert.True(((Vector3d)l16Lim.Result.GetVertexNormal(0)).Dot(n16Hi) > 0.999);

            // Closed 2-face quad shell (every vertex has valence n == 2, interior).
            var shell = new DPolyMesh();
            shell.AppendVertex(0, 0, 0); shell.AppendVertex(1, 0, 0); shell.AppendVertex(1, 1, 0); shell.AppendVertex(0, 1, 0);
            shell.AppendQuad(0, 1, 2, 3);
            shell.AppendQuad(3, 2, 1, 0);
            var ccShell = new CatmullClarkSubdivision(shell) { Levels = 1, ProjectToLimitSurface = true, ComputeLimitNormals = true };
            Assert.True(ccShell.Compute(), ccShell.Error);
            Assert.Equal(8, ccShell.Result.FaceCount);
            Assert.All(ccShell.Result.VertexCoordinates, c => Assert.True(MathUtil.IsFinite(c)));
        }

        [Fact]
        public void Both_MultipleComponentsAndOpenBorders_PreserveTopologyFlatPatchesAndStraightCreases()
        {
            // Catmull-Clark: 2 disconnected closed cubes + 1 open flat 2x2 quad patch (3 components total).
            var multiPoly = new DPolyMesh();
            int AddCube(double ox)
            {
                int b = multiPoly.VertexCount;
                multiPoly.AppendVertex(ox, 0, 0); multiPoly.AppendVertex(ox + 1, 0, 0);
                multiPoly.AppendVertex(ox + 1, 1, 0); multiPoly.AppendVertex(ox, 1, 0);
                multiPoly.AppendVertex(ox, 0, 1); multiPoly.AppendVertex(ox + 1, 0, 1);
                multiPoly.AppendVertex(ox + 1, 1, 1); multiPoly.AppendVertex(ox, 1, 1);
                multiPoly.AppendQuad(b + 0, b + 3, b + 2, b + 1);
                multiPoly.AppendQuad(b + 4, b + 5, b + 6, b + 7);
                multiPoly.AppendQuad(b + 0, b + 1, b + 5, b + 4);
                multiPoly.AppendQuad(b + 2, b + 3, b + 7, b + 6);
                multiPoly.AppendQuad(b + 0, b + 4, b + 7, b + 3);
                multiPoly.AppendQuad(b + 1, b + 2, b + 6, b + 5);
                return b;
            }
            int c0 = AddCube(0.0);
            int c1 = AddCube(4.0);
            int patchStart = multiPoly.VertexCount;
            for (int iy = 0; iy <= 2; ++iy)
                for (int ix = 0; ix <= 2; ++ix)
                    multiPoly.AppendVertex(8.0 + ix, iy, 0.5);
            for (int iy = 0; iy < 2; ++iy)
                for (int ix = 0; ix < 2; ++ix) {
                    int v00 = patchStart + iy * 3 + ix;
                    multiPoly.AppendQuad(v00, v00 + 1, v00 + 4, v00 + 3);
                }

            var cc = new CatmullClarkSubdivision(multiPoly) {
                Levels = 2,
                BoundaryMode = SubdivisionBoundaryMode.PinCorners,
                ProjectToLimitSurface = true
            };
            // Mark bottom perimeter + 4 vertical edges of cube 0 as hard creases so bottom corners are pinned (3 creases) and bottom edges stay straight
            cc.SetCrease(c0 + 0, c0 + 1, double.PositiveInfinity);
            cc.SetCrease(c0 + 1, c0 + 2, double.PositiveInfinity);
            cc.SetCrease(c0 + 2, c0 + 3, double.PositiveInfinity);
            cc.SetCrease(c0 + 3, c0 + 0, double.PositiveInfinity);
            cc.SetCrease(c0 + 0, c0 + 4, double.PositiveInfinity);
            cc.SetCrease(c0 + 1, c0 + 5, double.PositiveInfinity);
            cc.SetCrease(c0 + 2, c0 + 6, double.PositiveInfinity);
            cc.SetCrease(c0 + 3, c0 + 7, double.PositiveInfinity);
            Assert.True(cc.Compute(), cc.Error);
            Assert.Equal((6 + 6 + 4) * 16, cc.Result.FaceCount);
            DMesh3 ccTri = cc.Result.ToDMesh3(out _);
            var ccComps = new MeshConnectedComponents(ccTri);
            ccComps.FindConnectedT();
            Assert.Equal(3, ccComps.Count);
            // Open flat patch (x >= 7.5) stays strictly on z == 0.5
            int flatPatchVerts = 0;
            foreach (int vid in ccTri.VertexIndices()) {
                Vector3d p = ccTri.GetVertex(vid);
                if (p.x >= 7.5) {
                    flatPatchVerts++;
                    Assert.True(Math.Abs(p.z - 0.5) < 1e-13, $"flat patch z drift {p.z - 0.5}");
                }
            }
            Assert.True(flatPatchVerts > 25);
            // Cube 0 bottom crease edge (c0+0..c0+1): all subdivided vertices along y==0, x in [0,1] stay on z==0
            int creaseEdgeVerts = 0;
            for (int vid = 0; vid < cc.Result.VertexCount; ++vid) {
                Vector3d p = cc.Result.GetVertex(vid);
                if (p.x >= -1e-9 && p.x <= 1.0 + 1e-9 && Math.Abs(p.y) < 1e-9 && p.z < 0.1) {
                    creaseEdgeVerts++;
                    Assert.True(Math.Abs(p.z) < 1e-13, $"hard crease drifted off z=0: {p.z}");
                }
            }
            Assert.True(creaseEdgeVerts >= 5);

            // Loop: 2 disconnected closed octahedra + 1 open flat triangulated 2x2 patch (3 components total).
            DMesh3 multiTri = MakeOctahedron();
            DMesh3 oct2 = MakeOctahedron();
            MeshTransforms.Translate(oct2, new Vector3d(5.0, 0.0, 0.0));
            MeshEditor.Append(multiTri, oct2);
            var patchMesh = new DMesh3();
            for (int iy = 0; iy <= 2; ++iy)
                for (int ix = 0; ix <= 2; ++ix)
                    patchMesh.AppendVertex(new Vector3d(10.0 + ix, iy, -0.25));
            for (int iy = 0; iy < 2; ++iy)
                for (int ix = 0; ix < 2; ++ix) {
                    int v00 = iy * 3 + ix;
                    patchMesh.AppendTriangle(v00, v00 + 1, v00 + 4);
                    patchMesh.AppendTriangle(v00, v00 + 4, v00 + 3);
                }
            MeshEditor.Append(multiTri, patchMesh);

            int inputTris = multiTri.TriangleCount; // 8 + 8 + 8 = 24
            var loop = new LoopSubdivision(multiTri) {
                Levels = 2,
                BoundaryMode = SubdivisionBoundaryMode.PinCorners,
                ProjectToLimitSurface = true
            };
            // Pin equator of first octahedron as hard straight creases (z == 0)
            foreach (int eid in multiTri.EdgeIndices()) {
                Index2i ev = multiTri.GetEdgeV(eid);
                Vector3d a = multiTri.GetVertex(ev.a), b = multiTri.GetVertex(ev.b);
                if (a.x < 2.0 && b.x < 2.0 && Math.Abs(a.z) < 1e-12 && Math.Abs(b.z) < 1e-12)
                    loop.SetCreaseEdge(eid, double.PositiveInfinity);
            }
            Assert.True(loop.Compute(), loop.Error);
            Assert.Equal(inputTris * 16, loop.Result.TriangleCount);
            Assert.True(loop.Result.CheckValidity(false, FailMode.ReturnOnly));
            var loopComps = new MeshConnectedComponents(loop.Result);
            loopComps.FindConnectedT();
            Assert.Equal(3, loopComps.Count);

            int loopFlatVerts = 0;
            foreach (int vid in loop.Result.VertexIndices()) {
                Vector3d p = loop.Result.GetVertex(vid);
                if (p.x >= 9.5) {
                    loopFlatVerts++;
                    Assert.True(Math.Abs(p.z - (-0.25)) < 1e-13, $"Loop flat patch z drift {p.z + 0.25}");
                }
            }
            Assert.True(loopFlatVerts > 25);
        }

        [Fact]
        public void SetCrease_NonEdgeOrOutOfRange_ReturnsInvalidInput()
        {
            DPolyMesh cube = MakeCubePoly();
            var cc = new CatmullClarkSubdivision { Input = cube, Levels = 1 };
            cc.SetCrease(0, 6, double.PositiveInfinity); // space diagonal, not an edge
            Assert.False(cc.Compute());
            Assert.Equal(SubdivisionStatus.InvalidInput, cc.Status);
            cc.ClearCreases();
            cc.SetCrease(0, 99999, 2.0);
            Assert.False(cc.Compute());
            Assert.Equal(SubdivisionStatus.InvalidInput, cc.Status);

            DMesh3 tet = MakeTetrahedron();
            var loop = new LoopSubdivision { Input = tet, Levels = 1 };
            loop.SetCrease(0, 99999, 2.0);
            Assert.False(loop.Compute());
            Assert.Equal(SubdivisionStatus.InvalidInput, loop.Status);

            DMesh3 oct = MakeOctahedron();
            // Vertices 0 and 5 are opposite poles of the octahedron (no edge between them)
            var loop2 = new LoopSubdivision { Input = oct, Levels = 1 };
            int vFar = -1;
            foreach (int v in oct.VertexIndices()) {
                if (v != 0 && oct.FindEdge(0, v) == DMesh3.InvalidID) { vFar = v; break; }
            }
            Assert.True(vFar >= 0);
            loop2.SetCrease(0, vFar, double.PositiveInfinity);
            Assert.False(loop2.Compute());
            Assert.Equal(SubdivisionStatus.InvalidInput, loop2.Status);
        }

        [Fact]
        public void LimitProjection_ExactCases_Level2MatchesLevel5()
        {
            // No creases, finite sharpness <= 2, and fractional sharpness 0.5:
            // Levels=2 with ProjectToLimitSurface must match Levels=5 with ProjectToLimitSurface on original vertices.
            DPolyMesh cube = MakeCubePoly();
            DMesh3 oct = MakeOctahedron();

            var cc2 = new CatmullClarkSubdivision { Input = cube, Levels = 2, ProjectToLimitSurface = true, UseParallel = false };
            var cc5 = new CatmullClarkSubdivision { Input = cube, Levels = 5, ProjectToLimitSurface = true, UseParallel = false };
            Assert.True(cc2.Compute(), cc2.Error);
            Assert.True(cc5.Compute(), cc5.Error);
            for (int v = 0; v < cube.VertexCount; ++v)
                Assert.True((cc2.Result.GetVertex(v) - cc5.Result.GetVertex(v)).Length < 1e-12, $"CC smooth vertex {v}");

            cc2.SetCrease(0, 1, 2.0); cc5.SetCrease(0, 1, 2.0);
            cc2.SetCrease(1, 2, 0.5); cc5.SetCrease(1, 2, 0.5);
            Assert.True(cc2.Compute(), cc2.Error);
            Assert.True(cc5.Compute(), cc5.Error);
            for (int v = 0; v < cube.VertexCount; ++v)
                Assert.True((cc2.Result.GetVertex(v) - cc5.Result.GetVertex(v)).Length < 1e-12, $"CC finite crease vertex {v}");

            var l2 = new LoopSubdivision { Input = oct, Levels = 2, ProjectToLimitSurface = true, UseParallel = false };
            var l5 = new LoopSubdivision { Input = oct, Levels = 5, ProjectToLimitSurface = true, UseParallel = false };
            l2.SetCrease(0, 2, 2.0); l5.SetCrease(0, 2, 2.0);
            l2.SetCrease(0, 3, 0.5); l5.SetCrease(0, 3, 0.5);
            Assert.True(l2.Compute(), l2.Error);
            Assert.True(l5.Compute(), l5.Error);
            for (int v = 0; v < oct.VertexCount; ++v)
                Assert.True((l2.Result.GetVertex(v) - l5.Result.GetVertex(v)).Length < 1e-12, $"Loop finite crease vertex {v}");
        }

        [Fact]
        public void Loop_Valence3Weight_AndSharpnessDecay_MatchHandComputed()
        {
            // Mutant killer: Loop valence-3 smooth weight beta(3) = 3/16 (not 3/17).
            DMesh3 tet = MakeTetrahedron();
            var loop = new LoopSubdivision { Input = tet, Levels = 1, UseParallel = false };
            Assert.True(loop.Compute(), loop.Error);
            for (int v = 0; v < 4; ++v) {
                Vector3d sum = Vector3d.Zero;
                foreach (int nb in tet.VtxVerticesItr(v))
                    sum += tet.GetVertex(nb);
                Vector3d expected = (1.0 - 3.0 * (3.0 / 16.0)) * tet.GetVertex(v) + (3.0 / 16.0) * sum;
                Assert.True((loop.Result.GetVertex(v) - expected).Length < 1e-14, $"Tet v{v} mismatch");
            }

            // Mutant killer: sharpness decays by 1.0 per level (not 0.9):
            // sharpness 2 for Levels=3 must match 2 infinite levels followed by 1 smooth level.
            DPolyMesh cube = MakeCubePoly();
            var ccDirect = new CatmullClarkSubdivision { Input = cube, Levels = 3, UseParallel = false };
            ccDirect.SetCrease(0, 1, 2.0);
            Assert.True(ccDirect.Compute(), ccDirect.Error);

            var ccInf2 = new CatmullClarkSubdivision { Input = cube, Levels = 2, UseParallel = false };
            ccInf2.SetCrease(0, 1, double.PositiveInfinity);
            Assert.True(ccInf2.Compute(), ccInf2.Error);
            var ccSmooth1 = new CatmullClarkSubdivision { Input = ccInf2.Result, Levels = 1, UseParallel = false };
            Assert.True(ccSmooth1.Compute(), ccSmooth1.Error);

            Assert.Equal(ccSmooth1.Result.VertexCount, ccDirect.Result.VertexCount);
            int sharedCount = ccInf2.Result.VertexCount;
            for (int v = 0; v < sharedCount; ++v)
                Assert.True((ccDirect.Result.GetVertex(v) - ccSmooth1.Result.GetVertex(v)).Length < 1e-13, $"CC decay v{v}");
            for (int v = sharedCount; v < ccDirect.Result.VertexCount; ++v) {
                Vector3d p = ccDirect.Result.GetVertex(v);
                double best = double.PositiveInfinity;
                for (int u = sharedCount; u < ccSmooth1.Result.VertexCount; ++u)
                    best = Math.Min(best, (p - ccSmooth1.Result.GetVertex(u)).Length);
                Assert.True(best < 1e-13, $"CC decay unmatched level-3 v{v}, best={best}");
            }
        }

        [Fact]
        public void CreaseBlending_TwoFractional_AndTwoInfinitePlusFractional_MatchHandComputed()
        {
            // Unit cube vertex 0 = (0,0,0), incident edges to (1,0,0), (0,1,0), (0,0,1).
            DPolyMesh cube = MakeCubePoly();
            int v0 = 0;
            Vector3d p0 = cube.GetVertex(v0);
            // Smooth reference for vertex 0
            var ccSmooth = new CatmullClarkSubdivision { Input = cube, Levels = 1, UseParallel = false };
            Assert.True(ccSmooth.Compute(), ccSmooth.Error);
            Vector3d vSmooth = ccSmooth.Result.GetVertex(v0);

            // Identify neighbors of v0
            var nbs = new List<int>();
            for (int f = 0; f < cube.FaceCount; ++f) {
                int s = cube.FaceOffsets[f], e = cube.FaceOffsets[f + 1];
                for (int k = s; k < e; ++k) {
                    if (cube.FaceIndices[k] == v0) {
                        int prev = cube.FaceIndices[k > s ? k - 1 : e - 1];
                        int next = cube.FaceIndices[k + 1 < e ? k + 1 : s];
                        if (!nbs.Contains(prev)) nbs.Add(prev);
                        if (!nbs.Contains(next)) nbs.Add(next);
                    }
                }
            }
            Assert.Equal(3, nbs.Count);

            // Mutant killer: two fractional creases (0.5 each) blend with half the sum (0.5), not sum (1.0).
            var ccTwoFrac = new CatmullClarkSubdivision { Input = cube, Levels = 1, UseParallel = false };
            ccTwoFrac.SetCrease(v0, nbs[0], 0.5);
            ccTwoFrac.SetCrease(v0, nbs[1], 0.5);
            Assert.True(ccTwoFrac.Compute(), ccTwoFrac.Error);
            Vector3d vCrease = 0.75 * p0 + 0.125 * cube.GetVertex(nbs[0]) + 0.125 * cube.GetVertex(nbs[1]);
            Vector3d expectedTwoFrac = 0.5 * vSmooth + 0.5 * vCrease;
            Assert.True((ccTwoFrac.Result.GetVertex(v0) - expectedTwoFrac).Length < 1e-13,
                $"Two-frac got {ccTwoFrac.Result.GetVertex(v0)}, expected {expectedTwoFrac}");

            // Mutant killer: two infinite creases + one fractional (0.5) blend toward corner p0 (blend factor 0.5).
            var ccTwoInf = new CatmullClarkSubdivision { Input = cube, Levels = 1, UseParallel = false };
            ccTwoInf.SetCrease(v0, nbs[0], double.PositiveInfinity);
            ccTwoInf.SetCrease(v0, nbs[1], double.PositiveInfinity);
            ccTwoInf.SetCrease(v0, nbs[2], 0.5);
            Assert.True(ccTwoInf.Compute(), ccTwoInf.Error);
            Vector3d expectedTwoInf = 0.5 * vCrease + 0.5 * p0;
            Assert.True((ccTwoInf.Result.GetVertex(v0) - expectedTwoInf).Length < 1e-13,
                $"Two-inf+frac got {ccTwoInf.Result.GetVertex(v0)}, expected {expectedTwoInf}");

            // Mutant killer (Loop): two fractional creases (0.5 each) blend with t = 0.5 * FracSum (0.5), not FracSum (1.0).
            DMesh3 oct = MakeOctahedron();
            int lv = 0;
            var lNbs = new List<int>();
            foreach (int nb in oct.VtxVerticesItr(lv))
                lNbs.Add(nb);
            Assert.Equal(4, lNbs.Count);
            var loopSmooth = new LoopSubdivision { Input = oct, Levels = 1, UseParallel = false };
            Assert.True(loopSmooth.Compute(), loopSmooth.Error);
            var loopTwoFrac = new LoopSubdivision { Input = oct, Levels = 1, UseParallel = false };
            loopTwoFrac.SetCrease(lv, lNbs[0], 0.5);
            loopTwoFrac.SetCrease(lv, lNbs[1], 0.5);
            Assert.True(loopTwoFrac.Compute(), loopTwoFrac.Error);
            Vector3d lp0 = oct.GetVertex(lv);
            Vector3d lvSmooth = loopSmooth.Result.GetVertex(lv);
            Vector3d lvCrease = 0.75 * lp0 + 0.125 * oct.GetVertex(lNbs[0]) + 0.125 * oct.GetVertex(lNbs[1]);
            Vector3d expectedLoopTwoFrac = 0.5 * lvSmooth + 0.5 * lvCrease;
            Assert.True((loopTwoFrac.Result.GetVertex(lv) - expectedLoopTwoFrac).Length < 1e-13,
                $"Loop two-frac got {loopTwoFrac.Result.GetVertex(lv)}, expected {expectedLoopTwoFrac}");
        }

        [Fact]
        public void CatmullClark_AsymmetricBorderNormal_AndNGonAlpha_MatchLimit()
        {
            // Mutant killer: border normal with 2 faces (factor 4 vs 3) on an asymmetric open quad strip.
            DPolyMesh strip = MakeQuadGridPoly(2, 1, (x, y) => 0.4 * x * x + 0.25 * x * y + 0.15 * y * y);
            // Move one neighbor asymmetrically so a wrong factor 4->3 shifts the normal.
            strip.SetVertex(4, strip.GetVertex(4) + new Vector3d(0.1, -0.05, 0.35));
            var cc0 = new CatmullClarkSubdivision { Input = strip, Levels = 0, ProjectToLimitSurface = true, ComputeLimitNormals = true, UseParallel = false };
            var cc5 = new CatmullClarkSubdivision { Input = strip, Levels = 5, ProjectToLimitSurface = true, ComputeLimitNormals = true, UseParallel = false };
            Assert.True(cc0.Compute(), cc0.Error);
            Assert.True(cc5.Compute(), cc5.Error);
            // Vertex 1 is the middle border vertex shared by 2 faces (valence 3).
            double angle = Vector3d.AngleD(cc0.LimitNormals[1], cc5.LimitNormals[1]);
            Assert.True(angle < 1e-6, $"Asymmetric 2-face border normal drifted by {angle} deg");

            // Mutant killer: n-gon border vertex alpha factor (requires k >= 3 faces with at least one n-gon so vCur != 0)
            // at Levels=0 vs Levels=5. Vertex 1 sits on the border shared by a 5-gon and two quads (k=3).
            var m = new DPolyMesh();
            m.AppendVertex(new Vector3d(0.0, 0.0, 0.0));   // 0
            m.AppendVertex(new Vector3d(1.0, 0.0, 0.15));  // 1 (border, k=3)
            m.AppendVertex(new Vector3d(1.5, 0.8, 0.25));  // 2
            m.AppendVertex(new Vector3d(0.5, 1.4, -0.15)); // 3
            m.AppendVertex(new Vector3d(-0.4, 0.9, 0.3));  // 4
            m.AppendVertex(new Vector3d(2.3, 0.6, -0.2));  // 5
            m.AppendVertex(new Vector3d(2.1, -0.5, 0.35)); // 6
            m.AppendVertex(new Vector3d(1.6, -1.2, -0.1)); // 7
            m.AppendVertex(new Vector3d(0.6, -1.0, 0.2));  // 8
            m.AppendFace(new[] { 0, 1, 2, 3, 4 }); // 5-gon (border edge 0-1)
            m.AppendFace(new[] { 1, 6, 5, 2 });    // 4-gon
            m.AppendFace(new[] { 1, 8, 7, 6 });    // 4-gon (border edge 1-8)
            var n0 = new CatmullClarkSubdivision { Input = m, Levels = 0, ProjectToLimitSurface = true, ComputeLimitNormals = true, UseParallel = false };
            var n5 = new CatmullClarkSubdivision { Input = m, Levels = 5, ProjectToLimitSurface = true, ComputeLimitNormals = true, UseParallel = false };
            Assert.True(n0.Compute(), n0.Error);
            Assert.True(n5.Compute(), n5.Error);
            // Vertex 1 is the k=3 border vertex touching the 5-gon and both 4-gons.
            double a1 = Vector3d.AngleD(n0.LimitNormals[1], n5.LimitNormals[1]);
            Assert.True(a1 < 1e-5, $"N-gon k=3 border vertex 1 normal drifted by {a1} deg");
        }

        [Fact]
        public void Subdivision_FarCoordinates_MatchOriginShifted()
        {
            Vector3d shift = new Vector3d(5.6e6, 0.0, 0.0);
            DPolyMesh c0 = MakeCubePoly();
            DPolyMesh cFar = MakeCubePoly();
            for (int v = 0; v < cFar.VertexCount; ++v)
                cFar.SetVertex(v, cFar.GetVertex(v) + shift);

            var cc0 = new CatmullClarkSubdivision { Input = c0, Levels = 2, ProjectToLimitSurface = true, UseParallel = false };
            var ccFar = new CatmullClarkSubdivision { Input = cFar, Levels = 2, ProjectToLimitSurface = true, UseParallel = false };
            Assert.True(cc0.Compute(), cc0.Error);
            Assert.True(ccFar.Compute(), ccFar.Error);
            for (int v = 0; v < cc0.Result.VertexCount; ++v)
                Assert.True((ccFar.Result.GetVertex(v) - shift - cc0.Result.GetVertex(v)).Length < 1e-9, $"CC far shift v{v}");

            DMesh3 o0 = MakeOctahedron();
            DMesh3 oFar = MakeOctahedron();
            foreach (int v in oFar.VertexIndices())
                oFar.SetVertex(v, oFar.GetVertex(v) + shift);

            var l0 = new LoopSubdivision { Input = o0, Levels = 2, ProjectToLimitSurface = true, UseParallel = false };
            var lFar = new LoopSubdivision { Input = oFar, Levels = 2, ProjectToLimitSurface = true, UseParallel = false };
            Assert.True(l0.Compute(), l0.Error);
            Assert.True(lFar.Compute(), lFar.Error);
            foreach (int v in l0.Result.VertexIndices())
                Assert.True((lFar.Result.GetVertex(v) - shift - l0.Result.GetVertex(v)).Length < 1e-9, $"Loop far shift v{v}");
        }
    }
}
