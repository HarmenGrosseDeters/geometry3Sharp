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
            Assert.Equal("", Invariance.Difference(loopV.Result, loopE.Result));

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

            // Sparse DMesh3 (with deleted dummy vertices & triangles before the real octahedron).
            var sparse = new DMesh3(true, false, false, true);
            int d0 = sparse.AppendVertex(new Vector3d(9, 9, 9));
            int d1 = sparse.AppendVertex(new Vector3d(9, 10, 9));
            int d2 = sparse.AppendVertex(new Vector3d(10, 9, 9));
            int dt = sparse.AppendTriangle(d0, d1, d2, 99);
            int[] map = new int[oct.MaxVertexID];
            foreach (int v in oct.VertexIndices())
                map[v] = sparse.AppendVertex(oct.GetVertex(v));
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
            Assert.Equal("", Invariance.Difference(loopSparse.Result, loopV.Result));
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

        [Fact]
        public void Loop_SimilarityAll_Invariance()
        {
            DMesh3 oct = MakeOctahedron();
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
        public void Both_Reuse_ResetsStateAndMatchesBitExact()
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

            DMesh3 oct = MakeOctahedron();
            var loop = new LoopSubdivision(oct) { Levels = 2, ProjectToLimitSurface = true, PreserveAttributes = true };
            loop.SetCrease(0, 2, 1.5);
            Assert.True(loop.Compute(), loop.Error);
            DMesh3 l1 = loop.Result;
            Assert.True(loop.Compute(), loop.Error);
            Assert.Equal("", Invariance.Difference(l1, loop.Result));

            loop.Levels = -1;
            Assert.False(loop.Compute());
            Assert.Null(loop.Result);
        }

        [Fact]
        public void Both_ParallelMatchesSerialBitExact_And100kSanity()
        {
            // 160x160 grid -> 25,600 quads -> 1 level = 102,400 quads (well above ParallelThreshold=4096).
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

            // Check reversed parallel schedule via SerialOrderOnThisThread.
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

            // 112x112 tri grid -> 25,088 tris -> 1 level = 100,352 tris.
            DMesh3 bigTri = MakeTriGrid(112, 112, (x, y) => 0.1 * Math.Sin(4.0 * x) * Math.Cos(4.0 * y));
            var loopSerial = new LoopSubdivision(bigTri) { Levels = 1, UseParallel = false, ProjectToLimitSurface = true, PreserveAttributes = true };
            var loopPar = new LoopSubdivision(bigTri) { Levels = 1, UseParallel = true, ProjectToLimitSurface = true, PreserveAttributes = true };
            Assert.True(loopSerial.Compute(), loopSerial.Error);
            sw.Restart();
            Assert.True(loopPar.Compute(), loopPar.Error);
            sw.Stop();
            Assert.Equal(100352, loopPar.Result.TriangleCount);
            Assert.Equal("", Invariance.Difference(loopSerial.Result, loopPar.Result));
            Assert.True(sw.Elapsed.TotalSeconds < 5.0, $"Loop 100k took {sw.Elapsed.TotalSeconds:F3}s");
        }
    }
}
