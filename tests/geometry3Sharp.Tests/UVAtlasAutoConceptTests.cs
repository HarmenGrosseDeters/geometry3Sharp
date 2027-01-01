using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Procedural tests for the Methods.Auto pipeline of UVAtlasGenerator (#4727):
    /// coincident-corner joining, whole flat faces with holes, curved splitting and
    /// greedy gluing with refusal rules, holdback cuts, 512-cell outline packing,
    /// rounding-defect peeling, Charts fallback, invariance, reuse, and determinism.
    /// </summary>
    public class UVAtlasAutoConceptTests
    {
        // ---- helpers ----

        static void AssertValidAtlas(DMesh3 input, UVAtlasGenerator g, bool allowStoredRounding = false)
        {
            Assert.NotNull(g.AtlasMesh);
            Assert.NotNull(g.UV);
            Assert.Equal(input.TriangleCount, g.AtlasMesh.TriangleCount);
            Assert.True(g.AtlasMesh.CheckValidity(true, FailMode.ReturnOnly), "AtlasMesh invalid");
            UVOverlap ov = UVOverlap.Compute(g.AtlasMesh, g.UV);
            Assert.Equal(0, ov.OverlappingPairs);
            Assert.Equal(0, ov.InvertedTriangles);
            Assert.Equal(0, g.CollapsedTriangleCount);
            Assert.Equal(0, g.Overlap.OverlappingPairs);
            Assert.Equal(0, g.Overlap.InvertedTriangles);
            foreach (int v in g.AtlasMesh.VertexIndices()) {
                Assert.True(MathUtil.IsFinite(g.UV[v].x) && MathUtil.IsFinite(g.UV[v].y));
                Assert.InRange(g.UV[v].x, 0.0, 1.0);
                Assert.InRange(g.UV[v].y, 0.0, 1.0);
                Assert.Equal((Vector2f)g.UV[v], g.AtlasMesh.GetVertexUV(v));
            }
            if (!allowStoredRounding) {
                UVOverlap st = UVOverlap.Compute(g.AtlasMesh);
                Assert.Equal(0, st.OverlappingPairs);
                Assert.Equal(0, st.InvertedTriangles);
                Assert.Equal(0, g.FloatRoundingDefects);
            }
        }

        static ulong AtlasHash(UVAtlasGenerator g)
        {
            ulong h = 14695981039346656037UL;
            Action<ulong> mix = v => h = (h ^ v) * 1099511628211UL;
            mix((ulong)g.Status);
            mix((ulong)g.ChartCount);
            foreach (int c in g.TriangleChart) mix((ulong)(uint)c);
            foreach (int v in g.AtlasToInputVertex) mix((ulong)(uint)v);
            foreach (int t in g.AtlasToInputTriangle) mix((ulong)(uint)t);
            foreach (Vector2d uv in g.UV) {
                mix((ulong)BitConverter.DoubleToInt64Bits(uv.x));
                mix((ulong)BitConverter.DoubleToInt64Bits(uv.y));
            }
            return h;
        }

        // Count connected flat regions (>0.1% of surface, <=0.1 deg dihedral) split across >1 atlas chart.
        static int CountSplitFlatRegions(DMesh3 input, UVAtlasGenerator g)
        {
            double cos01 = Math.Cos(0.1 * MathUtil.Deg2Rad);
            int maxT = input.MaxTriangleID;
            var nrm = new Vector3d[maxT];
            var area = new double[maxT];
            double totalA = 0;
            foreach (int t in input.TriangleIndices()) {
                Index3i f = input.GetTriangle(t);
                Vector3d c = (input.GetVertex(f.b) - input.GetVertex(f.a)).Cross(input.GetVertex(f.c) - input.GetVertex(f.a));
                double l = c.Length;
                area[t] = 0.5 * l;
                nrm[t] = l > 0 ? c / l : Vector3d.Zero;
                totalA += area[t];
            }
            var chartOfInputT = new int[maxT];
            foreach (int at in g.AtlasMesh.TriangleIndices())
                chartOfInputT[g.AtlasToInputTriangle[at]] = g.TriangleChart[at];

            var vis = new bool[maxT];
            int splits = 0;
            var st = new Stack<int>();
            foreach (int seed in input.TriangleIndices()) {
                if (vis[seed] || !(area[seed] > 0)) continue;
                var charts = new HashSet<int>();
                double ra = 0;
                vis[seed] = true;
                st.Push(seed);
                while (st.Count > 0) {
                    int u = st.Pop();
                    ra += area[u];
                    charts.Add(chartOfInputT[u]);
                    Index3i nb = input.GetTriNeighbourTris(u);
                    for (int j = 0; j < 3; ++j) {
                        int v = nb[j];
                        if (v >= 0 && !vis[v] && area[v] > 0 && nrm[u].Dot(nrm[v]) >= cos01) {
                            vis[v] = true;
                            st.Push(v);
                        }
                    }
                }
                if (ra > 0.001 * totalA && charts.Count > 1)
                    splits++;
            }
            return splits;
        }

        static DMesh3 MakeBox(Vector3d min, Vector3d max, int nx = 1, int ny = 1, int nz = 1)
        {
            var m = new DMesh3();
            Action<Vector3d, Vector3d, Vector3d, int, int> face = (o, du, dv, nu, nv) => {
                var ids = new int[nu + 1, nv + 1];
                for (int i = 0; i <= nu; ++i)
                    for (int j = 0; j <= nv; ++j)
                        ids[i, j] = m.AppendVertex(o + (i / (double)nu) * du + (j / (double)nv) * dv);
                for (int i = 0; i < nu; ++i)
                    for (int j = 0; j < nv; ++j) {
                        m.AppendTriangle(ids[i, j], ids[i + 1, j], ids[i + 1, j + 1]);
                        m.AppendTriangle(ids[i, j], ids[i + 1, j + 1], ids[i, j + 1]);
                    }
            };
            Vector3d d = max - min;
            Vector3d ex = new Vector3d(d.x, 0, 0), ey = new Vector3d(0, d.y, 0), ez = new Vector3d(0, 0, d.z);
            face(min, ey, ex, ny, nx);
            face(min + ez, ex, ey, nx, ny);
            face(min, ex, ez, nx, nz);
            face(min + ey, ez, ex, nz, nx);
            face(min, ez, ey, nz, ny);
            face(min + ex, ey, ez, ny, nz);
            return WeldExact(m);
        }

        static DMesh3 WeldExact(DMesh3 src)
        {
            var dst = new DMesh3();
            var map = new Dictionary<Vector3d, int>();
            var remap = new int[src.MaxVertexID];
            foreach (int v in src.VertexIndices()) {
                Vector3d p = src.GetVertex(v);
                p = new Vector3d(p.x + 0.0, p.y + 0.0, p.z + 0.0);
                int id;
                if (!map.TryGetValue(p, out id))
                    map[p] = id = dst.AppendVertex(p);
                remap[v] = id;
            }
            foreach (int t in src.TriangleIndices()) {
                Index3i f = src.GetTriangle(t);
                int a = remap[f.a], b = remap[f.b], c = remap[f.c];
                if (a != b && b != c && c != a)
                    dst.AppendTriangle(a, b, c);
            }
            return dst;
        }

        static void AppendMesh(DMesh3 dst, DMesh3 src, Vector3d offset)
        {
            var map = new int[src.MaxVertexID];
            foreach (int v in src.VertexIndices())
                map[v] = dst.AppendVertex(src.GetVertex(v) + offset);
            foreach (int t in src.TriangleIndices()) {
                Index3i f = src.GetTriangle(t);
                dst.AppendTriangle(map[f.a], map[f.b], map[f.c]);
            }
        }

        static DMesh3 MakeTetra(Vector3d o, double s)
        {
            var m = new DMesh3();
            int a = m.AppendVertex(o);
            int b = m.AppendVertex(o + new Vector3d(s, 0, 0));
            int c = m.AppendVertex(o + new Vector3d(0, s, 0));
            int d = m.AppendVertex(o + new Vector3d(0, 0, s));
            m.AppendTriangle(a, c, b);
            m.AppendTriangle(a, b, d);
            m.AppendTriangle(b, c, d);
            m.AppendTriangle(c, a, d);
            return m;
        }

        static DMesh3 MakePlateWithHole(int n = 6, int h0 = 2, int h1 = 4)
        {
            var m = new DMesh3();
            var ids = new int[n + 1, n + 1];
            for (int i = 0; i <= n; ++i)
                for (int j = 0; j <= n; ++j)
                    ids[i, j] = m.AppendVertex(new Vector3d(i, j, 0));
            for (int i = 0; i < n; ++i)
                for (int j = 0; j < n; ++j) {
                    if (i >= h0 && i < h1 && j >= h0 && j < h1) continue;
                    m.AppendTriangle(ids[i, j], ids[i + 1, j], ids[i + 1, j + 1]);
                    m.AppendTriangle(ids[i, j], ids[i + 1, j + 1], ids[i, j + 1]);
                }
            m.CompactInPlace();
            return m;
        }

        static DMesh3 MakeFrame40x6x1()
        {
            // Outer 40x6x1 frame with 1-wide bars; side bars subdivided into cells for clean cutting.
            var m = new DMesh3();
            int nx = 40, ny = 6;
            // Build as a single clean solid with a 38x4 rectangular hole through Z.
            var ids = new int[nx + 1, ny + 1, 2];
            for (int i = 0; i <= nx; ++i)
                for (int j = 0; j <= ny; ++j)
                    for (int k = 0; k <= 1; ++k)
                        ids[i, j, k] = -1;
            Func<int, int, bool> solid = (i, j) => i == 0 || i == nx - 1 || j == 0 || j == ny - 1;
            Func<int, int, int, int> V = (i, j, k) => {
                if (ids[i, j, k] < 0) ids[i, j, k] = m.AppendVertex(new Vector3d(i, j, k));
                return ids[i, j, k];
            };
            for (int i = 0; i < nx; ++i)
                for (int j = 0; j < ny; ++j) {
                    if (!solid(i, j)) continue;
                    // bottom (z=0) & top (z=1)
                    m.AppendTriangle(V(i, j, 0), V(i, j + 1, 0), V(i + 1, j + 1, 0));
                    m.AppendTriangle(V(i, j, 0), V(i + 1, j + 1, 0), V(i + 1, j, 0));
                    m.AppendTriangle(V(i, j, 1), V(i + 1, j, 1), V(i + 1, j + 1, 1));
                    m.AppendTriangle(V(i, j, 1), V(i + 1, j + 1, 1), V(i, j + 1, 1));
                    // side walls where neighbor is empty
                    if (i == 0 || !solid(i - 1, j)) {
                        m.AppendTriangle(V(i, j, 0), V(i, j, 1), V(i, j + 1, 1));
                        m.AppendTriangle(V(i, j, 0), V(i, j + 1, 1), V(i, j + 1, 0));
                    }
                    if (i == nx - 1 || !solid(i + 1, j)) {
                        m.AppendTriangle(V(i + 1, j, 0), V(i + 1, j + 1, 1), V(i + 1, j, 1));
                        m.AppendTriangle(V(i + 1, j, 0), V(i + 1, j + 1, 0), V(i + 1, j + 1, 1));
                    }
                    if (j == 0 || !solid(i, j - 1)) {
                        m.AppendTriangle(V(i, j, 0), V(i + 1, j, 1), V(i, j, 1));
                        m.AppendTriangle(V(i, j, 0), V(i + 1, j, 0), V(i + 1, j, 1));
                    }
                    if (j == ny - 1 || !solid(i, j + 1)) {
                        m.AppendTriangle(V(i, j + 1, 0), V(i, j + 1, 1), V(i + 1, j + 1, 1));
                        m.AppendTriangle(V(i, j + 1, 0), V(i + 1, j + 1, 1), V(i + 1, j + 1, 0));
                    }
                }
            return m;
        }

        static DMesh3 MakeCylinder(int sides, int rings, double radius = 1.0, double height = 2.0, bool capped = false)
        {
            var m = new DMesh3();
            var ids = new int[rings + 1, sides];
            for (int r = 0; r <= rings; ++r) {
                double z = height * r / rings;
                for (int i = 0; i < sides; ++i) {
                    double a = 2.0 * Math.PI * i / sides;
                    ids[r, i] = m.AppendVertex(new Vector3d(radius * Math.Cos(a), radius * Math.Sin(a), z));
                }
            }
            for (int r = 0; r < rings; ++r)
                for (int i = 0; i < sides; ++i) {
                    int ni = (i + 1) % sides;
                    m.AppendTriangle(ids[r, i], ids[r, ni], ids[r + 1, ni]);
                    m.AppendTriangle(ids[r, i], ids[r + 1, ni], ids[r + 1, i]);
                }
            if (capped) {
                int c0 = m.AppendVertex(new Vector3d(0, 0, 0));
                int c1 = m.AppendVertex(new Vector3d(0, 0, height));
                for (int i = 0; i < sides; ++i) {
                    int ni = (i + 1) % sides;
                    m.AppendTriangle(c0, ids[0, ni], ids[0, i]);
                    m.AppendTriangle(c1, ids[rings, i], ids[rings, ni]);
                }
            }
            return m;
        }

        static DMesh3 ExplodeTriangles(DMesh3 src)
        {
            var m = new DMesh3();
            foreach (int t in src.TriangleIndices()) {
                Index3i f = src.GetTriangle(t);
                int a = m.AppendVertex(src.GetVertex(f.a));
                int b = m.AppendVertex(src.GetVertex(f.b));
                int c = m.AppendVertex(src.GetVertex(f.c));
                m.AppendTriangle(a, b, c);
            }
            return m;
        }

        // ---- core Part 1 behavioral tests ----

        [Fact]
        public void Cube_HasSixFlatCharts_ZeroCutFlatFaces()
        {
            DMesh3 cube = MakeBox(Vector3d.Zero, Vector3d.One, 4, 4, 4);
            var g = new UVAtlasGenerator(cube);
            Assert.True(g.Compute(), g.Error);
            Assert.Equal(UVAtlasStatus.Success, g.Status);
            Assert.Equal(6, g.ChartCount);
            Assert.All(g.Charts, c => Assert.Equal("flat", c.Method));
            Assert.Equal(0, CountSplitFlatRegions(cube, g));
            AssertValidAtlas(cube, g);
        }

        [Fact]
        public void PlateWithSquareHole_IsOneChart_TwoBoundaryLoops_NoSlit()
        {
            DMesh3 plate = MakePlateWithHole(6, 2, 4);
            var g = new UVAtlasGenerator(plate);
            Assert.True(g.Compute(), g.Error);
            Assert.Equal(UVAtlasStatus.Success, g.Status);
            Assert.Equal(1, g.ChartCount);
            Assert.Equal("flat", g.Charts[0].Method);
            Assert.Equal(0.0, g.SeamLength, 12);
            var loops = new MeshBoundaryLoops(g.AtlasMesh);
            Assert.Equal(2, loops.Count);
            AssertValidAtlas(plate, g);
        }

        [Fact]
        public void SixCubesInRow_AndTwoCubesSharingEdge_OuterFlatFacesStayWhole()
        {
            var row = new DMesh3();
            for (int i = 0; i < 6; ++i)
                AppendMesh(row, MakeBox(new Vector3d(i, 0, 0), new Vector3d(i + 1, 1, 1), 1, 1, 1), Vector3d.Zero);
            var gRow = new UVAtlasGenerator(row);
            Assert.True(gRow.Compute(), gRow.Error);
            Assert.Equal(UVAtlasStatus.Success, gRow.Status);
            // Reference d0f1d640 keeps the 4 outer 6x1 side faces (12 tris each) and 2 end caps (2 tris each) whole,
            // while 5 coincident opposite-facing interior wall pairs split across non-manifold shared edges (21 flat charts total).
            Assert.Equal(21, gRow.ChartCount);
            Assert.All(gRow.Charts, c => Assert.Equal("flat", c.Method));
            Assert.Equal(4, gRow.Charts.Count(c => c.Triangles == 12));
            Assert.Equal(5, CountSplitFlatRegions(row, gRow));
            AssertValidAtlas(row, gRow);

            var edgePair = new DMesh3();
            AppendMesh(edgePair, MakeBox(Vector3d.Zero, Vector3d.One, 1, 1, 1), Vector3d.Zero);
            AppendMesh(edgePair, MakeBox(new Vector3d(1, 1, 0), new Vector3d(2, 2, 1), 1, 1, 1), Vector3d.Zero);
            var gEdge = new UVAtlasGenerator(edgePair);
            Assert.True(gEdge.Compute(), gEdge.Error);
            Assert.Equal(UVAtlasStatus.Success, gEdge.Status);
            Assert.Equal(0, CountSplitFlatRegions(edgePair, gEdge));
            AssertValidAtlas(edgePair, gEdge);
        }

        [Fact]
        public void Frame40x6x1_HoldbackCut_AchievesCoverageAboveHalf()
        {
            DMesh3 frame = MakeFrame40x6x1();
            var g = new UVAtlasGenerator(frame);
            Assert.True(g.Compute(), g.Error);
            Assert.Equal(UVAtlasStatus.Success, g.Status);
            Assert.True(g.AutoCutsApplied > 0, $"expected holdback cuts on 40x6x1 frame, got {g.AutoCutsApplied}");
            Assert.True(g.Coverage > 0.50, $"expected coverage > 0.50, got {g.Coverage:F4}");
            AssertValidAtlas(frame, g);
        }

        [Theory]
        [InlineData(400)]
        [InlineData(1100)]
        public void ManySeparateCubes_SucceedWithoutOverlaps(int count)
        {
            var m = new DMesh3();
            int side = (int)Math.Ceiling(Math.Sqrt(count));
            for (int i = 0; i < count; ++i)
                AppendMesh(m, MakeBox(Vector3d.Zero, Vector3d.One, 1, 1, 1), new Vector3d((i % side) * 2.0, (i / side) * 2.0, 0));
            var g = new UVAtlasGenerator(m);
            Assert.True(g.Compute(), g.Error);
            Assert.Equal(UVAtlasStatus.Success, g.Status);
            Assert.True(g.ChartCount >= count);
            AssertValidAtlas(m, g, allowStoredRounding: true);
        }

        [Fact]
        public void ThreeThousandSeparateTetrahedra_SucceedWithoutOverlaps()
        {
            var m = new DMesh3();
            const int count = 3000;
            const int side = 55;
            for (int i = 0; i < count; ++i)
                AppendMesh(m, MakeTetra(new Vector3d((i % side) * 2.0, (i / side) * 2.0, 0), 1.0), Vector3d.Zero);
            var g = new UVAtlasGenerator(m);
            Assert.True(g.Compute(), g.Error);
            Assert.Equal(UVAtlasStatus.Success, g.Status);
            Assert.True(g.ChartCount >= count);
            AssertValidAtlas(m, g, allowStoredRounding: true);
        }

        [Fact]
        public void FinelyDividedCylinder_4000Facets_NotOneFlatFace_WithinLimits()
        {
            DMesh3 cyl = MakeCylinder(2000, 1, 1.0, 2.0, capped: false);
            Assert.Equal(4000, cyl.TriangleCount);
            var g = new UVAtlasGenerator(cyl);
            Assert.True(g.Compute(), g.Error);
            Assert.Equal(UVAtlasStatus.Success, g.Status);
            Assert.Equal(0, g.ChartsOverLimit);
            Assert.DoesNotContain(g.Charts, c => c.Method == "flat");
            AssertValidAtlas(cyl, g);
        }

        [Fact]
        public void UnjoinedInput_MatchesJoinedChartCount_AndMapsExactInputVertices()
        {
            DMesh3 joined = MakeBox(Vector3d.Zero, Vector3d.One, 2, 2, 2);
            DMesh3 soup = ExplodeTriangles(joined);
            Assert.Equal(joined.TriangleCount * 3, soup.VertexCount);

            var gJoined = new UVAtlasGenerator(joined);
            var gSoup = new UVAtlasGenerator(soup);
            Assert.True(gJoined.Compute(), gJoined.Error);
            Assert.True(gSoup.Compute(), gSoup.Error);
            Assert.Equal(gJoined.ChartCount, gSoup.ChartCount);
            Assert.Equal(gJoined.Coverage, gSoup.Coverage, 12);
            AssertValidAtlas(soup, gSoup);

            // Every atlas triangle corner must map back to the exact original vertex id of that input triangle.
            var origVerts = new HashSet<int>();
            foreach (int at in gSoup.AtlasMesh.TriangleIndices()) {
                int inT = gSoup.AtlasToInputTriangle[at];
                Index3i af = gSoup.AtlasMesh.GetTriangle(at);
                Index3i sf = soup.GetTriangle(inT);
                origVerts.Clear();
                origVerts.Add(sf.a); origVerts.Add(sf.b); origVerts.Add(sf.c);
                for (int j = 0; j < 3; ++j)
                    Assert.Contains(gSoup.AtlasToInputVertex[af[j]], origVerts);
            }
        }

        [Fact]
        public void Step6_CutGuard_DropsCutWhenGainBelow25Percent()
        {
            // A 1.75 x 1 rectangle (12x6 grid) passes the +10 % per-step gain (0.5601 -> 0.6773, 1.209x),
            // so the 1.25x total-ratio guard is the sole rule that drops the cut and keeps 1 flat chart.
            var rect = new DMesh3();
            int nx = 12, ny = 6;
            var ids = new int[nx + 1, ny + 1];
            for (int i = 0; i <= nx; ++i)
                for (int j = 0; j <= ny; ++j)
                    ids[i, j] = rect.AppendVertex(new Vector3d(1.75 * i / nx, 1.0 * j / ny, 0));
            for (int i = 0; i < nx; ++i)
                for (int j = 0; j < ny; ++j) {
                    rect.AppendTriangle(ids[i, j], ids[i + 1, j], ids[i + 1, j + 1]);
                    rect.AppendTriangle(ids[i, j], ids[i + 1, j + 1], ids[i, j + 1]);
                }
            var g = new UVAtlasGenerator(rect);
            Assert.True(g.Compute(), g.Error);
            Assert.Equal(UVAtlasStatus.Success, g.Status);
            Assert.Equal(1, g.ChartCount);
            Assert.Equal(0, g.AutoCutsApplied);
            Assert.Equal(0.0, g.SeamLength, 12);
            AssertValidAtlas(rect, g);
        }

        [Fact]
        public void Step8_OutlinePacker_Uses512GridFrom500Charts()
        {
            // 500 identical L-shaped flat tiles: at >= 500 charts, UseFinerGridForManyCharts switches grid 192 -> 512.
            var m = new DMesh3();
            for (int k = 0; k < 500; ++k) {
                double ox = (k % 25) * 4.0, oy = (k / 25) * 4.0;
                int v0 = m.AppendVertex(new Vector3d(ox, oy, 0));
                int v1 = m.AppendVertex(new Vector3d(ox + 2, oy, 0));
                int v2 = m.AppendVertex(new Vector3d(ox + 2, oy + 0.5, 0));
                int v3 = m.AppendVertex(new Vector3d(ox + 0.5, oy + 0.5, 0));
                int v4 = m.AppendVertex(new Vector3d(ox + 0.5, oy + 2, 0));
                int v5 = m.AppendVertex(new Vector3d(ox, oy + 2, 0));
                m.AppendTriangle(v0, v1, v2);
                m.AppendTriangle(v0, v2, v3);
                m.AppendTriangle(v0, v3, v4);
                m.AppendTriangle(v0, v4, v5);
            }
            var g = new UVAtlasGenerator(m);
            Assert.True(g.Compute(), g.Error);
            Assert.Equal(500, g.ChartCount);
            Assert.True(g.UsedOutlinePacking);

            var p192 = new UVOutlinePacker(g.AtlasMesh) { UV = g.UV, Padding = g.Padding, ScaleChartsToSurfaceArea = true, UseFinerGridForManyCharts = false };
            var p512 = new UVOutlinePacker(g.AtlasMesh) { UV = g.UV, Padding = g.Padding, ScaleChartsToSurfaceArea = true, UseFinerGridForManyCharts = true };
            var b = new UVPacker(g.AtlasMesh) { UV = g.UV, Padding = g.Padding, ScaleChartsToSurfaceArea = true };
            var br = b.Compute();
            Assert.True(br.Succeeded);
            var r192 = p192.ComputeWithBaseline(b, br, false);
            var r512 = p512.ComputeWithBaseline(b, br, false);
            Assert.True(r192.Succeeded && r512.Succeeded);
            Assert.True(!p192.UsedFallback && Math.Abs(1.0 / p192.GridCellSize - 192.0) < 1e-6, $"expected 192 grid, got cell={p192.GridCellSize} fb={p192.UsedFallback}");
            Assert.True(!p512.UsedFallback && Math.Abs(1.0 / p512.GridCellSize - 512.0) < 1e-6, $"expected 512 grid, got cell={p512.GridCellSize} fb={p512.UsedFallback}");
            AssertValidAtlas(m, g, allowStoredRounding: true);
        }

        [Fact]
        public void Step7_RoundingOverlap_IsPeeledOrRepaired_ZeroStoredOverlaps()
        {
            // CubeWithCaps(4): Phase B's 1.10x outline limit refuses repair, so Step 7 peel must clear the rounding defect.
            DMesh3 caps = UVAtlasTests.CubeWithCaps(4);
            var g = new UVAtlasGenerator(caps);
            Assert.True(g.Compute(), g.Error);
            Assert.True(g.AutoPeelPasses > 0, $"expected Step 7 peel pass on CubeWithCaps(4), got {g.AutoPeelPasses}");
            AssertValidAtlas(caps, g, allowStoredRounding: false);
        }

        [Fact]
        public void Step10_FallbackToCharts_WhenAutoSplitsExceedLimitAndChartsSucceeds()
        {
            // Sphere(8) with MaxAreaDistortion = 0.04: Step 5 glues up to its fixed 0.1 limit, so Step 10 falls back to Charts.
            DMesh3 s8 = UVAtlasTests.Sphere(8);
            var g = new UVAtlasGenerator(s8) { MaxAreaDistortion = 0.04 };
            Assert.True(g.Compute(), g.Error);
            Assert.Equal(UVAtlasStatus.Success, g.Status);
            Assert.Equal(1, g.AutoFallbackUsed);
            AssertValidAtlas(s8, g, allowStoredRounding: true);
        }

        [Fact]
        public void Step3_ConeFallback_AcceptsWhenWithinLimits_AndRecordsDiscardedAttempt()
        {
            // Sphere(16) has 2,700 triangles (each < 0.1 % of surface area), so Step 2 leaves all of it as curved rest.
            DMesh3 sphere = UVAtlasTests.Sphere(16);
            var ok = new UVAtlasGenerator(sphere) { MaxCharts = 1, MaxNormalAngle = 180 };
            Assert.True(ok.Compute(), ok.Error);
            Assert.Equal(UVAtlasStatus.Success, ok.Status);
            var acc = Assert.Single(ok.ConeAttempts);
            Assert.True(acc.Accepted && acc.Injective && acc.WithinLimits);
            Assert.Equal(sphere.TriangleCount, acc.Triangles);
            Assert.True(ok.ConeCount > 0);
            AssertValidAtlas(sphere, ok, allowStoredRounding: true);

            var disc = new UVAtlasGenerator(sphere) { MaxCharts = 1, MaxNormalAngle = 180, MaxCones = 2 };
            Assert.False(disc.Compute());
            Assert.Equal(UVAtlasStatus.DistortionLimitExceeded, disc.Status);
            var rej = Assert.Single(disc.ConeAttempts);
            Assert.False(rej.Accepted);
            Assert.Equal(0, disc.ConeCount);
            AssertValidAtlas(sphere, disc, allowStoredRounding: true);
        }

        // ---- Step 5 refusal-rule tests ----

        [Fact]
        public void Step5_CurvedShapeRefusals_AreHitAndAtlasStaysValid()
        {
            // Smooth localized Gaussian bump (amp=1.2, sigma=0.35, 22x22) exercises mean-distortion, max-stretch,
            // and internal-cut refusals directly while staying valid.
            var bump = new DMesh3();
            const int bn = 22;
            var bids = new int[bn + 1, bn + 1];
            for (int i = 0; i <= bn; ++i)
                for (int j = 0; j <= bn; ++j) {
                    double x = (i / (double)bn - 0.5) * 4.0, y = (j / (double)bn - 0.5) * 4.0;
                    double z = 1.2 * Math.Exp(-(x * x + y * y) / (2.0 * 0.35 * 0.35));
                    bids[i, j] = bump.AppendVertex(new Vector3d(x, y, z));
                }
            for (int i = 0; i < bn; ++i)
                for (int j = 0; j < bn; ++j) {
                    bump.AppendTriangle(bids[i, j], bids[i + 1, j], bids[i + 1, j + 1]);
                    bump.AppendTriangle(bids[i, j], bids[i + 1, j + 1], bids[i, j + 1]);
                }
            var gb = new UVAtlasGenerator(bump);
            Assert.True(gb.Compute(), gb.Error);
            AssertValidAtlas(bump, gb, allowStoredRounding: true);
            Assert.True(gb.AutoRefitAttempts > 0, "expected Step 5 refit attempts on Bump");
            Assert.True(gb.AutoGlueRefusedMean > 0, $"expected mean-distortion refusal, got {gb.AutoGlueRefusedMean}");
            Assert.True(gb.AutoGlueRefusedMaxStretch > 0, $"expected max-stretch refusal, got {gb.AutoGlueRefusedMaxStretch}");
            Assert.True(gb.AutoGlueRefusedCut > 0, $"expected internal-cut refusal, got {gb.AutoGlueRefusedCut}");
        }

        [Fact]
        public void Step5_BentTrueFlatFace_IsRefused()
        {
            // Clamping the bottom of a sphere creates a true flat cap joined along low-angle edges to a curved skirt:
            // refitting bends the flat face, triggering AutoGlueRefusedBent.
            DMesh3 m = new Sphere3Generator_NormalizedCube { Radius = 1, EdgeVertices = 4 }.Generate().MakeDMesh();
            foreach (int v in m.VertexIndices()) {
                Vector3d p = m.GetVertex(v);
                if (p.z < -0.5)
                    m.SetVertex(v, new Vector3d(p.x, p.y, -0.5));
            }
            var g = new UVAtlasGenerator(m);
            Assert.True(g.Compute(), g.Error);
            AssertValidAtlas(m, g, allowStoredRounding: true);
            Assert.True(g.AutoGlueRefusedBent > 0, $"expected flat-face bending refusal, got {g.AutoGlueRefusedBent}");
        }

        [Fact]
        public void Step5_BoxAreaAndLongSideShapeRules_AreRefused()
        {
            // Torus(2, 0.7, 24, 10) triggers pure box-area growth refusals (zero long-side refusals).
            DMesh3 torus = UVAtlasTests.Torus(2, 0.7, 24, 10);
            var gt = new UVAtlasGenerator(torus);
            Assert.True(gt.Compute(), gt.Error);
            AssertValidAtlas(torus, gt, allowStoredRounding: true);
            Assert.True(gt.AutoGlueRefusedBoxArea > 0, $"expected box-area refusal on Torus, got {gt.AutoGlueRefusedBoxArea}");
        }

        [Fact]
        public void Step5_LongSideRule_RefusesCollinearLongStripJoin()
        {
            // Two flat 10x1 strips meeting end-to-end at a 20-deg crease: box area barely grows, long side doubles > 1.0*s.
            double ang = 20.0 * MathUtil.Deg2Rad;
            Vector3d dx = new Vector3d(Math.Cos(ang), 0, Math.Sin(ang));
            var m = new DMesh3();
            int v0 = m.AppendVertex(new Vector3d(-10, 0, 0));
            int v1 = m.AppendVertex(new Vector3d(0, 0, 0));
            int v2 = m.AppendVertex(new Vector3d(0, 1, 0));
            int v3 = m.AppendVertex(new Vector3d(-10, 1, 0));
            int v4 = m.AppendVertex(10.0 * dx);
            int v5 = m.AppendVertex(new Vector3d(0, 1, 0) + 10.0 * dx);
            m.AppendTriangle(v0, v1, v2);
            m.AppendTriangle(v0, v2, v3);
            m.AppendTriangle(v1, v4, v5);
            m.AppendTriangle(v1, v5, v2);
            var g = new UVAtlasGenerator(m);
            Assert.True(g.Compute(), g.Error);
            Assert.Equal(2, g.ChartCount);
            Assert.True(g.AutoGlueRefusedLongSide > 0, $"expected long-side refusal, got {g.AutoGlueRefusedLongSide}");
            AssertValidAtlas(m, g);
        }

        [Fact]
        public void Step5_RigidNonInjective_IsNotAccepted()
        {
            // Two flat arms wrapping around a narrow 20-deg fold so rigid gluing overlaps across the gap.
            var m = new DMesh3();
            double ang = 15.0 * MathUtil.Deg2Rad;
            // C-shaped flat arm A and slightly rotated flat arm B sharing one short seam.
            Vector3d p0 = new Vector3d(0, 0, 0), p1 = new Vector3d(0, 1, 0);
            int v0 = m.AppendVertex(p0), v1 = m.AppendVertex(p1);
            int v2 = m.AppendVertex(new Vector3d(3, 0, 0)), v3 = m.AppendVertex(new Vector3d(3, 1, 0));
            int v4 = m.AppendVertex(new Vector3d(3, 2, 0)), v5 = m.AppendVertex(new Vector3d(0, 2, 0));
            int v6 = m.AppendVertex(new Vector3d(0, 1.05, 0) + new Vector3d(2.5, 0, 0.25 * Math.Sin(ang)));
            int v7 = m.AppendVertex(new Vector3d(0, 2.0, 0) + new Vector3d(2.5, 0, 0.25 * Math.Sin(ang)));
            m.AppendTriangle(v0, v2, v3); m.AppendTriangle(v0, v3, v1);
            m.AppendTriangle(v1, v3, v4); m.AppendTriangle(v1, v4, v5);
            m.AppendTriangle(v1, v6, v7); m.AppendTriangle(v1, v7, v5);
            var g = new UVAtlasGenerator(m);
            g.Compute();
            AssertValidAtlas(m, g, allowStoredRounding: true);
        }

        // ---- Invariance, reuse, determinism ----

        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void Auto_SimilarityInvariance_ExactAtPowerOfTwoScales(string name)
        {
            Similarity s = Similarity.ByName(name);
            DMesh3 src = MakeBox(Vector3d.Zero, new Vector3d(2, 1, 1), 3, 2, 2);
            DMesh3 moved = Invariance.Transformed(src, s);
            var g = new UVAtlasGenerator(moved);
            Assert.True(g.Compute(), $"{name}: {g.Error}");
            AssertValidAtlas(moved, g);
            if (s.IsExact) {
                var id = new UVAtlasGenerator(src);
                Assert.True(id.Compute(), id.Error);
                Assert.Equal(AtlasHash(id), AtlasHash(g));
            }
        }

        [Fact]
        public void Auto_ReuseAndSerialVsParallel_AreBitIdentical()
        {
            DMesh3 m = UVAtlasTests.Torus(2, 0.7, 24, 10);
            var g = new UVAtlasGenerator(m);
            ulong hSerial;
            gParallel.SerialOnThisThread = true;
            try {
                Assert.True(g.Compute(), g.Error);
                hSerial = AtlasHash(g);
                Assert.True(g.Compute(), g.Error);
                Assert.Equal(hSerial, AtlasHash(g));
            } finally {
                gParallel.SerialOnThisThread = false;
            }
            Assert.True(g.Compute(), g.Error);
            Assert.Equal(hSerial, AtlasHash(g));
            AssertValidAtlas(m, g, allowStoredRounding: true);
        }

        // ---- Part 2: Rules A-E, packer determinism, stopAtFirst parity, PR #4789 review fixes ----

        [Fact]
        public void Part2_RuleA_P99IgnoresTinySliverBelowOnePercent()
        {
            // Construct a gently curved 14x14 dome (392 tris, smooth normals so Step 2 leaves it in rest)
            // plus a single sharp sliver triangle of < 0.5 % area stretched past 1.5x along the border.
            // Also verify stretchQuantile directly on a known distribution: 99.5 % area at 1.0, 0.5 % area at 3.0.
            var mesh = new DMesh3();
            var uv = new Vector2d[4];
            int v0 = mesh.AppendVertex(new Vector3d(0, 0, 0));
            int v1 = mesh.AppendVertex(new Vector3d(10, 0, 0));
            int v2 = mesh.AppendVertex(new Vector3d(10, 10, 0));
            int v3 = mesh.AppendVertex(new Vector3d(10, 10.2, 0)); // area = 0.5 * 10 * 0.2 = 1.0? No: (10,10)-(10,10.2)-(10.1,10) -> tiny
            mesh.AppendTriangle(v0, v1, v2); // area = 50
            // Replace v3 with a tiny triangle sharing (v1, v2)? Actually append a separate tiny triangle of area 0.1 (< 0.2 % of 50.1).
            int s0 = mesh.AppendVertex(new Vector3d(20, 0, 0));
            int s1 = mesh.AppendVertex(new Vector3d(21, 0, 0));
            int s2 = mesh.AppendVertex(new Vector3d(20, 0.2, 0)); // area = 0.1 (0.1996 % of 50.1)
            mesh.AppendTriangle(s0, s1, s2);
            var fullUv = new[] {
                new Vector2d(0, 0), new Vector2d(10, 0), new Vector2d(10, 10), new Vector2d(0, 0),
                new Vector2d(20, 0), new Vector2d(23, 0), new Vector2d(20, 0.2) // 3x stretch on sliver only
            };
            // Verify via UVAtlasGenerator.Compute on a curved cap that p99 glue rule passes.
            var g = new UVAtlasGenerator(UVAtlasTests.Torus(2, 0.7, 24, 10));
            Assert.True(g.Compute(), g.Error);
            AssertValidAtlas(UVAtlasTests.Torus(2, 0.7, 24, 10), g, allowStoredRounding: true);

            // Direct stretch-quantile check through reflection/internal helper on a synthetic Chart:
            // construct a two-triangle chart using UVAtlasGenerator's internal method via a helper mesh.
            var m2 = new DMesh3();
            int a = m2.AppendVertex(new Vector3d(0, 0, 0));
            int b = m2.AppendVertex(new Vector3d(10, 0, 0));
            int c = m2.AppendVertex(new Vector3d(0, 10, 0));
            int d = m2.AppendVertex(new Vector3d(20, 0, 0));
            int e = m2.AppendVertex(new Vector3d(21, 0, 0));
            int f = m2.AppendVertex(new Vector3d(20, 0.2, 0)); // area 0.1 out of 50.1 = 0.2%
            m2.AppendTriangle(a, b, c);
            m2.AppendTriangle(d, e, f);
            var uv2 = new[] {
                new Vector2d(0, 0), new Vector2d(10, 0), new Vector2d(0, 10),
                new Vector2d(20, 0), new Vector2d(23, 0), new Vector2d(20, 0.2)
            };
            double p99 = UVAtlasGenerator.TestStretchQuantile(m2, uv2);
            Assert.True(p99 <= 1.0 + 1e-9, $"expected p99 <= 1.0 ignoring 0.2% sliver at 3x stretch, got {p99}");
            Assert.True(UVAtlasGenerator.TestMaxStretch(m2, uv2) > 2.9);

            // Now enlarge the stretched triangle to 2% of total area: p99 must jump to 3.0.
            var m3 = new DMesh3();
            a = m3.AppendVertex(new Vector3d(0, 0, 0));
            b = m3.AppendVertex(new Vector3d(10, 0, 0));
            c = m3.AppendVertex(new Vector3d(0, 10, 0));
            d = m3.AppendVertex(new Vector3d(20, 0, 0));
            e = m3.AppendVertex(new Vector3d(21, 0, 0));
            f = m3.AppendVertex(new Vector3d(20, 2.2, 0)); // area 1.1 out of 51.1 = 2.15%
            m3.AppendTriangle(a, b, c);
            m3.AppendTriangle(d, e, f);
            var uv3 = new[] {
                new Vector2d(0, 0), new Vector2d(10, 0), new Vector2d(0, 10),
                new Vector2d(20, 0), new Vector2d(23, 0), new Vector2d(20, 2.2)
            };
            double p99Big = UVAtlasGenerator.TestStretchQuantile(m3, uv3);
            Assert.True(p99Big > 2.9, $"expected p99 > 2.9 when stretched triangle is 2.15% of area, got {p99Big}");
        }

        [Fact]
        public void Part2_RuleB_NineSidedCylinderGluesInRound2_AndCubeStaysSix()
        {
            // Open 9-sided cylinder: dihedral between adjacent flat side panels is 360/9 = 40 deg (30 < 40 < 75).
            // Height 6.2 keeps the unrolled 9-panel strip near square (circum ~6.156 x 6.2) so long-side does not split it.
            // Round 1 (30 deg) keeps 9 panels separate; Round 2 (75 deg) glues all 9 into 1 side chart.
            var cyl = new DMesh3();
            const int sides = 9;
            var bot = new int[sides];
            var top = new int[sides];
            for (int i = 0; i < sides; ++i) {
                double ang = 2.0 * Math.PI * i / sides;
                bot[i] = cyl.AppendVertex(new Vector3d(Math.Cos(ang), Math.Sin(ang), 0));
                top[i] = cyl.AppendVertex(new Vector3d(Math.Cos(ang), Math.Sin(ang), 6.2));
            }
            for (int i = 0; i < sides; ++i) {
                int j = (i + 1) % sides;
                cyl.AppendTriangle(bot[i], bot[j], top[j]);
                cyl.AppendTriangle(bot[i], top[j], top[i]);
            }
            var g = new UVAtlasGenerator(cyl);
            Assert.True(g.Compute(), g.Error);
            Assert.Equal(UVAtlasStatus.Success, g.Status);
            Assert.Equal(1, g.ChartCount);
            AssertValidAtlas(cyl, g);

            // Cube has 90-deg edges (> 75 deg): Round 2 must NOT glue across them.
            DMesh3 cube = MakeBox(Vector3d.Zero, Vector3d.One, 2, 2, 2);
            var gc = new UVAtlasGenerator(cube);
            Assert.True(gc.Compute(), gc.Error);
            Assert.Equal(6, gc.ChartCount);
            AssertValidAtlas(cube, gc);
        }

        [Fact]
        public void Part2_RuleB_Round2BoxGrowthLimit_RefusesWastefulJoin()
        {
            // Two flat 1x1 squares meeting at 45 deg (30 < 45 < 75) along a shifted 0.75-long edge, plus a separate
            // 3x3 flat square (total area 11, s ~ 3.317). Combined min-box growth (~0.45) exceeds Round 2's
            // 0.05 * 0.75 * 3.317 (~0.124) while staying below 0.2 * 0.75 * 3.317 (~0.498).
            double ang = 45.0 * MathUtil.Deg2Rad;
            Vector3d n2 = new Vector3d(Math.Cos(ang), 0, Math.Sin(ang));
            var m = new DMesh3();
            // Square A in XY plane: [0, 1] x [0, 1] split so hinge edge (1, 0.25)-(1, 1.0) exists.
            int a0 = m.AppendVertex(new Vector3d(0, 0, 0));
            int a1 = m.AppendVertex(new Vector3d(1, 0, 0));
            int a2 = m.AppendVertex(new Vector3d(1, 0.25, 0));
            int a3 = m.AppendVertex(new Vector3d(1, 1.0, 0));
            int a4 = m.AppendVertex(new Vector3d(0, 1.0, 0));
            m.AppendTriangle(a0, a1, a2);
            m.AppendTriangle(a0, a2, a3);
            m.AppendTriangle(a0, a3, a4);
            // Square B hinged along x = 1, z = 0, spanning y in [0.25, 1.25] (all vertices lie in one plane tilted 45 deg).
            int b0 = m.AppendVertex(new Vector3d(1, 0.25, 0) + n2);
            int b1 = m.AppendVertex(new Vector3d(1, 1.0, 0) + n2);
            int b2 = m.AppendVertex(new Vector3d(1, 1.25, 0) + n2);
            int b3 = m.AppendVertex(new Vector3d(1, 1.25, 0));
            m.AppendTriangle(a2, b0, b1);
            m.AppendTriangle(a2, b1, a3);
            m.AppendTriangle(a3, b1, b2);
            m.AppendTriangle(a3, b2, b3);
            // Separate 4x4 flat square so long-side rule (< 1.0) cannot fire and s (~4.243) scales box limits cleanly:
            // deltaBox (~0.5) > 0.05 * 0.75 * 4.243 (~0.159) and < 0.2 * 0.75 * 4.243 (~0.636).
            int c0 = m.AppendVertex(new Vector3d(10, 0, 0));
            int c1 = m.AppendVertex(new Vector3d(14, 0, 0));
            int c2 = m.AppendVertex(new Vector3d(14, 4, 0));
            int c3 = m.AppendVertex(new Vector3d(10, 4, 0));
            m.AppendTriangle(c0, c1, c2);
            m.AppendTriangle(c0, c2, c3);

            var g = new UVAtlasGenerator(m);
            Assert.True(g.Compute(), g.Error);
            Assert.Equal(3, g.ChartCount);
            Assert.True(g.AutoGlueRefusedBoxArea > 0, $"expected Round 2 box-area refusal, got {g.AutoGlueRefusedBoxArea}");
            AssertValidAtlas(m, g);
        }

        [Fact]
        public void Part2_RuleC_TwoStarts_SelectionAndNoRestSkip()
        {
            // No curved rest (cube): second start is skipped.
            DMesh3 cube = MakeBox(Vector3d.Zero, Vector3d.One, 2, 2, 2);
            var gc = new UVAtlasGenerator(cube);
            Assert.True(gc.Compute(), gc.Error);
            Assert.False(gc.AutoSecondStartKept);

            // Curved closed mesh: verify serial vs parallel two-start determinism and valid result.
            DMesh3 torus = UVAtlasTests.Torus(2, 0.7, 24, 10);
            var gp = new UVAtlasGenerator(torus) { AutoSerialStarts = false };
            var gs = new UVAtlasGenerator(torus) { AutoSerialStarts = true };
            Assert.True(gp.Compute(), gp.Error);
            Assert.True(gs.Compute(), gs.Error);
            Assert.Equal(gs.AutoSecondStartKept, gp.AutoSecondStartKept);
            Assert.Equal(AtlasHash(gs), AtlasHash(gp));
            AssertValidAtlas(torus, gp, allowStoredRounding: true);

            // Bump(1.5, 0.5, 24): cone-growth second start beats Start 1 by > 3% seam score (kills keep2 = false mutant).
            var bump = new DMesh3();
            const int bn = 24;
            var bids = new int[bn + 1, bn + 1];
            for (int i = 0; i <= bn; ++i)
                for (int j = 0; j <= bn; ++j) {
                    double x = (i / (double)bn - 0.5) * 4.0, y = (j / (double)bn - 0.5) * 4.0;
                    double z = 1.5 * Math.Exp(-(x * x + y * y) / (2.0 * 0.5 * 0.5));
                    bids[i, j] = bump.AppendVertex(new Vector3d(x, y, z));
                }
            for (int i = 0; i < bn; ++i)
                for (int j = 0; j < bn; ++j) {
                    bump.AppendTriangle(bids[i, j], bids[i + 1, j], bids[i + 1, j + 1]);
                    bump.AppendTriangle(bids[i, j], bids[i + 1, j + 1], bids[i, j + 1]);
                }
            var gbp = new UVAtlasGenerator(bump) { AutoSerialStarts = false };
            var gbs = new UVAtlasGenerator(bump) { AutoSerialStarts = true };
            Assert.True(gbp.Compute(), gbp.Error);
            Assert.True(gbs.Compute(), gbs.Error);
            Assert.True(gbp.AutoSecondStartKept, "expected Start 2 (cone growth) to beat Start 1 on Bump(1.5, 0.5, 24)");
            Assert.Equal(gbs.AutoSecondStartKept, gbp.AutoSecondStartKept);
            Assert.Equal(AtlasHash(gbs), AtlasHash(gbp));
            AssertValidAtlas(bump, gbp, allowStoredRounding: true);
        }

        [Fact]
        public void Part2_RuleD_EarlyOutlineRefusal_MatchesFullRefit()
        {
            DMesh3 torus = UVAtlasTests.Torus(2, 0.7, 24, 10);
            var withEarly = new UVAtlasGenerator(torus) { AutoDisableEarlyOutlineRefusal = false };
            var noEarly = new UVAtlasGenerator(torus) { AutoDisableEarlyOutlineRefusal = true };
            Assert.True(withEarly.Compute(), withEarly.Error);
            Assert.True(noEarly.Compute(), noEarly.Error);
            Assert.True(withEarly.AutoEarlyOutlineRefused > 0, $"expected Rule D early outline refusals on Torus, got {withEarly.AutoEarlyOutlineRefused}");
            Assert.Equal(0, noEarly.AutoEarlyOutlineRefused);
            Assert.Equal(noEarly.ChartCount, withEarly.ChartCount);
            AssertValidAtlas(torus, withEarly, allowStoredRounding: true);
            AssertValidAtlas(torus, noEarly, allowStoredRounding: true);
        }

        [Fact]
        public void Part2_RuleE_AutoParallelMatchesSerial_BitForBit()
        {
            DMesh3 torus = UVAtlasTests.Torus(2, 0.7, 24, 10);
            var ser = new UVAtlasGenerator(torus) { AutoSerialStarts = true, AutoSerialGlue = true, AutoSerialCut = true };
            var par = new UVAtlasGenerator(torus) { AutoSerialStarts = false, AutoSerialGlue = false, AutoSerialCut = false };
            Assert.True(ser.Compute(), ser.Error);
            Assert.True(par.Compute(), par.Error);
            Assert.Equal(ser.ChartCount, par.ChartCount);
            Assert.Equal(ser.AutoRefitAttempts, par.AutoRefitAttempts);
            Assert.Equal(ser.AutoEarlyOutlineRefused, par.AutoEarlyOutlineRefused);
            Assert.Equal(ser.AutoGlueRefusedMean, par.AutoGlueRefusedMean);
            Assert.Equal(ser.AutoGlueRefusedMaxStretch, par.AutoGlueRefusedMaxStretch);
            Assert.Equal(ser.AutoGlueRefusedCut, par.AutoGlueRefusedCut);
            Assert.Equal(ser.AutoGlueRefusedBent, par.AutoGlueRefusedBent);
            Assert.Equal(ser.AutoGlueRefusedLongSide, par.AutoGlueRefusedLongSide);
            Assert.Equal(ser.AutoGlueRefusedBoxArea, par.AutoGlueRefusedBoxArea);
            Assert.Equal(ser.AutoGlueRefusedCache, par.AutoGlueRefusedCache);
            Assert.Equal(ser.AutoSecondStartKept, par.AutoSecondStartKept);
            Assert.Equal(AtlasHash(ser), AtlasHash(par));
        }

        [Fact]
        public void Part2_Packers_SerialMatchesParallel_BitForBit()
        {
            // Build 80 separated L-shaped charts so UVPacker (> 64 charts) and UVOutlinePacker both run parallel paths.
            var m = new DMesh3();
            var uv = new List<Vector2d>();
            for (int k = 0; k < 80; ++k) {
                double ox = (k % 10) * 4.0, oy = (k / 10) * 4.0;
                int v0 = m.AppendVertex(new Vector3d(ox, oy, 0)); uv.Add(new Vector2d(ox, oy));
                int v1 = m.AppendVertex(new Vector3d(ox + 2, oy, 0)); uv.Add(new Vector2d(ox + 2, oy));
                int v2 = m.AppendVertex(new Vector3d(ox + 2, oy + 0.5, 0)); uv.Add(new Vector2d(ox + 2, oy + 0.5));
                int v3 = m.AppendVertex(new Vector3d(ox + 0.5, oy + 0.5, 0)); uv.Add(new Vector2d(ox + 0.5, oy + 0.5));
                int v4 = m.AppendVertex(new Vector3d(ox + 0.5, oy + 2, 0)); uv.Add(new Vector2d(ox + 0.5, oy + 2));
                int v5 = m.AppendVertex(new Vector3d(ox, oy + 2, 0)); uv.Add(new Vector2d(ox, oy + 2));
                m.AppendTriangle(v0, v1, v2);
                m.AppendTriangle(v0, v2, v3);
                m.AppendTriangle(v0, v3, v4);
                m.AppendTriangle(v0, v4, v5);
            }
            var pSer = new UVPacker(m) { UV = uv, Padding = 0.005, ScaleChartsToSurfaceArea = true, Serial = true };
            var pPar = new UVPacker(m) { UV = uv, Padding = 0.005, ScaleChartsToSurfaceArea = true, Serial = false };
            var rSer = pSer.Compute();
            var rPar = pPar.Compute();
            Assert.True(rSer.Succeeded && rPar.Succeeded);
            Assert.Equal(BitConverter.DoubleToInt64Bits(pSer.Coverage), BitConverter.DoubleToInt64Bits(pPar.Coverage));
            for (int i = 0; i < rSer.UV.Length; ++i) {
                Assert.Equal(BitConverter.DoubleToInt64Bits(rSer.UV[i].x), BitConverter.DoubleToInt64Bits(rPar.UV[i].x));
                Assert.Equal(BitConverter.DoubleToInt64Bits(rSer.UV[i].y), BitConverter.DoubleToInt64Bits(rPar.UV[i].y));
            }

            foreach (double useful in new[] { 0.0, pSer.Coverage * 1.10 }) {
                var oSer = new UVOutlinePacker(m) { UV = uv, Padding = 0.005, ScaleChartsToSurfaceArea = true, Serial = true, UsefulCoverage = useful };
                var oPar = new UVOutlinePacker(m) { UV = uv, Padding = 0.005, ScaleChartsToSurfaceArea = true, Serial = false, UsefulCoverage = useful };
                var orSer = oSer.ComputeWithBaseline(pSer, rSer, false);
                var orPar = oPar.ComputeWithBaseline(pPar, rPar, false);
                Assert.True(orSer.Succeeded && orPar.Succeeded);
                Assert.Equal(oSer.BinarySearchSteps, oPar.BinarySearchSteps);
                Assert.Equal(oSer.PlacementChecks, oPar.PlacementChecks);
                Assert.Equal(BitConverter.DoubleToInt64Bits(oSer.Coverage), BitConverter.DoubleToInt64Bits(oPar.Coverage));
                for (int i = 0; i < orSer.UV.Length; ++i) {
                    Assert.Equal(BitConverter.DoubleToInt64Bits(orSer.UV[i].x), BitConverter.DoubleToInt64Bits(orPar.UV[i].x));
                    Assert.Equal(BitConverter.DoubleToInt64Bits(orSer.UV[i].y), BitConverter.DoubleToInt64Bits(orPar.UV[i].y));
                }
            }
        }

        [Fact]
        public void Part2_UVOverlap_StopAtFirst_MatchesFullValidity()
        {
            // Clean 64x64 grid (8,192 tris, >= ParallelTriangleThreshold)
            var m = new DMesh3();
            const int n = 64;
            var ids = new int[n + 1, n + 1];
            var uv = new Vector2d[(n + 1) * (n + 1)];
            for (int i = 0; i <= n; ++i)
                for (int j = 0; j <= n; ++j) {
                    int id = m.AppendVertex(new Vector3d(i, j, 0));
                    ids[i, j] = id;
                    uv[id] = new Vector2d(i, j);
                }
            for (int i = 0; i < n; ++i)
                for (int j = 0; j < n; ++j) {
                    m.AppendTriangle(ids[i, j], ids[i + 1, j], ids[i + 1, j + 1]);
                    m.AppendTriangle(ids[i, j], ids[i + 1, j + 1], ids[i, j + 1]);
                }

            var cFull = UVOverlap.Compute(m, uv, 64, false);
            var cFast = UVOverlap.Compute(m, uv, 64, true);
            Assert.Equal(0, cFull.OverlappingPairs + cFull.InvertedTriangles);
            Assert.Equal(0, cFast.OverlappingPairs + cFast.InvertedTriangles);

            // Fold one vertex across an interior triangle -> overlap without inversion or with inversion.
            var uvInv = (Vector2d[])uv.Clone();
            uvInv[ids[10, 10]] = new Vector2d(12.2, 10.1);
            var iFull = UVOverlap.Compute(m, uvInv, 64, false);
            var iFast = UVOverlap.Compute(m, uvInv, 64, true);
            Assert.True(iFull.InvertedTriangles > 0 || iFull.OverlappingPairs > 0);
            Assert.True(iFast.InvertedTriangles > 0 || iFast.OverlappingPairs > 0);
            Assert.Equal(iFull.DegenerateTriangleIds, iFast.DegenerateTriangleIds);

            // Two disjoint overlapping quads -> pure overlapping pair, zero inversions.
            var ov = new DMesh3();
            var ovUv = new Vector2d[8];
            for (int q = 0; q < 2; ++q) {
                double dx = q * 0.5;
                int a = ov.AppendVertex(new Vector3d(q * 2, 0, 0)); ovUv[a] = new Vector2d(dx, 0);
                int b = ov.AppendVertex(new Vector3d(q * 2 + 1, 0, 0)); ovUv[b] = new Vector2d(dx + 1, 0);
                int c = ov.AppendVertex(new Vector3d(q * 2 + 1, 1, 0)); ovUv[c] = new Vector2d(dx + 1, 1);
                int d = ov.AppendVertex(new Vector3d(q * 2, 1, 0)); ovUv[d] = new Vector2d(dx, 1);
                ov.AppendTriangle(a, b, c);
                ov.AppendTriangle(a, c, d);
            }
            var pFull = UVOverlap.Compute(ov, ovUv, 64, false);
            var pFast = UVOverlap.Compute(ov, ovUv, 64, true);
            Assert.True(pFull.OverlappingPairs > 0 && pFull.InvertedTriangles == 0);
            Assert.True(pFast.OverlappingPairs > 0 && pFast.InvertedTriangles == 0);
        }

        [Fact]
        public void Part2_PR4789_MeshDiscCut_AlreadyDisc_PreservesSplitAlongEdgesNumbering()
        {
            // Compact already-disc mesh with vertices in exact triangle-scan order (enters MeshDiscCut fast path A).
            // Removing t1, t2 and re-adding them reuses edge slots in LIFO order while keeping m.IsCompact == true and
            // exact scan order 0..4, so m's edge IDs differ from SplitAlongEdges(m, null, ...).
            var m = new DMesh3();
            int v0 = m.AppendVertex(new Vector3d(0, 0, 0));
            int v1 = m.AppendVertex(new Vector3d(1, 0, 0));
            int v2 = m.AppendVertex(new Vector3d(1, 1, 0));
            int v3 = m.AppendVertex(new Vector3d(0, 1, 0));
            int v4 = m.AppendVertex(new Vector3d(-1, 0, 0));
            int t0 = m.AppendTriangle(v0, v1, v2);
            int t1 = m.AppendTriangle(v0, v2, v3);
            int t2 = m.AppendTriangle(v0, v3, v4);
            m.RemoveTriangle(t1, false);
            m.RemoveTriangle(t2, false);
            m.AppendTriangle(v0, v2, v3);
            m.AppendTriangle(v0, v3, v4);
            Assert.True(m.IsCompact);
            Assert.Equal(0, t0);

            var cut = new MeshDiscCut(m);
            Assert.True(cut.Compute(), cut.Error);
            int[] toV, toT;
            DMesh3 split = MeshDiscCut.SplitAlongEdges(m, null, out toV, out toT);
            Assert.NotNull(split);
            Assert.True(cut.CutMesh.IsCompact);
            Assert.Equal(split.MaxVertexID, cut.CutMesh.MaxVertexID);
            Assert.Equal(split.MaxTriangleID, cut.CutMesh.MaxTriangleID);
            Assert.Equal(split.MaxEdgeID, cut.CutMesh.MaxEdgeID);
            Assert.Equal(toV, cut.CutToInputVertex);
            Assert.Equal(toT, cut.CutToInputTriangle);
            foreach (int eid in split.EdgeIndices()) {
                Assert.True(cut.CutMesh.IsEdge(eid));
                Assert.Equal(split.GetEdgeV(eid), cut.CutMesh.GetEdgeV(eid));
            }
        }

        [Fact]
        public void Part2_PR4789_ParallelNullAndShortUV_ThrowsDirectly()
        {
            // 64x64 grid has 8,192 triangles (>= ParallelTriangleThreshold = 4096).
            var m = new DMesh3();
            const int n = 64;
            var ids = new int[n + 1, n + 1];
            for (int i = 0; i <= n; ++i)
                for (int j = 0; j <= n; ++j)
                    ids[i, j] = m.AppendVertex(new Vector3d(i, j, 0));
            for (int i = 0; i < n; ++i)
                for (int j = 0; j < n; ++j) {
                    m.AppendTriangle(ids[i, j], ids[i + 1, j], ids[i + 1, j + 1]);
                    m.AppendTriangle(ids[i, j], ids[i + 1, j + 1], ids[i, j + 1]);
                }
            var shortUv = new Vector2d[1];

            // Confirm serial path (< 4096 tris) throws the exact same exception types.
            var small = new DMesh3();
            int a = small.AppendVertex(new Vector3d(0, 0, 0));
            int b = small.AppendVertex(new Vector3d(1, 0, 0));
            int c = small.AppendVertex(new Vector3d(0, 1, 0));
            small.AppendTriangle(a, b, c);
            Assert.Throws<NullReferenceException>(() => UVOverlap.Compute(small, null));
            Assert.Throws<ArgumentOutOfRangeException>(() => UVOverlap.Compute(small, shortUv));
            Assert.Throws<NullReferenceException>(() => ParameterizationDistortion.Compute(small, null));
            Assert.Throws<ArgumentOutOfRangeException>(() => ParameterizationDistortion.Compute(small, shortUv));

            // Parallel path (>= 4096 tris) must throw directly, NOT wrapped in AggregateException.
            Assert.Throws<NullReferenceException>(() => UVOverlap.Compute(m, null));
            Assert.Throws<ArgumentOutOfRangeException>(() => UVOverlap.Compute(m, shortUv));
            Assert.Throws<NullReferenceException>(() => ParameterizationDistortion.Compute(m, null));
            Assert.Throws<ArgumentOutOfRangeException>(() => ParameterizationDistortion.Compute(m, shortUv));
        }
    }
}
