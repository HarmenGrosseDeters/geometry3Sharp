// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Linq;
using System.Numerics;
using System.Threading;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    public class ConvexHull3Tests
    {
        static bool IsFinite(double v) => !double.IsNaN(v) && !double.IsInfinity(v);

        static DMesh3 MakeCube(double minX, double minY, double minZ, double maxX, double maxY, double maxZ)
        {
            var m = new DMesh3();
            int v000 = m.AppendVertex(new Vector3d(minX, minY, minZ));
            int v100 = m.AppendVertex(new Vector3d(maxX, minY, minZ));
            int v110 = m.AppendVertex(new Vector3d(maxX, maxY, minZ));
            int v010 = m.AppendVertex(new Vector3d(minX, maxY, minZ));
            int v001 = m.AppendVertex(new Vector3d(minX, minY, maxZ));
            int v101 = m.AppendVertex(new Vector3d(maxX, minY, maxZ));
            int v111 = m.AppendVertex(new Vector3d(maxX, maxY, maxZ));
            int v011 = m.AppendVertex(new Vector3d(minX, maxY, maxZ));

            // -Z
            m.AppendTriangle(v000, v010, v110);
            m.AppendTriangle(v000, v110, v100);
            // +Z
            m.AppendTriangle(v001, v101, v111);
            m.AppendTriangle(v001, v111, v011);
            // -Y
            m.AppendTriangle(v000, v100, v101);
            m.AppendTriangle(v000, v101, v001);
            // +Y
            m.AppendTriangle(v010, v011, v111);
            m.AppendTriangle(v010, v111, v110);
            // -X
            m.AppendTriangle(v000, v001, v011);
            m.AppendTriangle(v000, v011, v010);
            // +X
            m.AppendTriangle(v100, v110, v111);
            m.AppendTriangle(v100, v111, v101);
            return m;
        }

        static DMesh3 MakeTetrahedron()
        {
            var m = new DMesh3();
            int a = m.AppendVertex(new Vector3d(0, 0, 0));
            int b = m.AppendVertex(new Vector3d(1, 0, 0));
            int c = m.AppendVertex(new Vector3d(0, 1, 0));
            int d = m.AppendVertex(new Vector3d(0, 0, 1));
            m.AppendTriangle(a, c, b);
            m.AppendTriangle(a, b, d);
            m.AppendTriangle(b, c, d);
            m.AppendTriangle(c, a, d);
            return m;
        }

        static DMesh3 MakeOctahedron(double r = 1.0)
        {
            var m = new DMesh3();
            int px = m.AppendVertex(new Vector3d(r, 0, 0));
            int nx = m.AppendVertex(new Vector3d(-r, 0, 0));
            int py = m.AppendVertex(new Vector3d(0, r, 0));
            int ny = m.AppendVertex(new Vector3d(0, -r, 0));
            int pz = m.AppendVertex(new Vector3d(0, 0, r));
            int nz = m.AppendVertex(new Vector3d(0, 0, -r));
            m.AppendTriangle(px, py, pz);
            m.AppendTriangle(py, nx, pz);
            m.AppendTriangle(nx, ny, pz);
            m.AppendTriangle(ny, px, pz);
            m.AppendTriangle(py, px, nz);
            m.AppendTriangle(nx, py, nz);
            m.AppendTriangle(ny, nx, nz);
            m.AppendTriangle(px, ny, nz);
            return m;
        }

        static DMesh3 MakeConvexIcosphere(int subdivisions, double radius = 1.0)
        {
            double phi = (1.0 + Math.Sqrt(5.0)) * 0.5;
            var verts = new List<Vector3d> {
                new Vector3d(-1, phi, 0).Normalized * radius,
                new Vector3d(1, phi, 0).Normalized * radius,
                new Vector3d(-1, -phi, 0).Normalized * radius,
                new Vector3d(1, -phi, 0).Normalized * radius,
                new Vector3d(0, -1, phi).Normalized * radius,
                new Vector3d(0, 1, phi).Normalized * radius,
                new Vector3d(0, -1, -phi).Normalized * radius,
                new Vector3d(0, 1, -phi).Normalized * radius,
                new Vector3d(phi, 0, -1).Normalized * radius,
                new Vector3d(phi, 0, 1).Normalized * radius,
                new Vector3d(-phi, 0, -1).Normalized * radius,
                new Vector3d(-phi, 0, 1).Normalized * radius
            };
            var tris = new List<Index3i> {
                new Index3i(0, 11, 5), new Index3i(0, 5, 1), new Index3i(0, 1, 7), new Index3i(0, 7, 10), new Index3i(0, 10, 11),
                new Index3i(1, 5, 9), new Index3i(5, 11, 4), new Index3i(11, 10, 2), new Index3i(10, 7, 6), new Index3i(7, 1, 8),
                new Index3i(3, 9, 4), new Index3i(3, 4, 2), new Index3i(3, 2, 6), new Index3i(3, 6, 8), new Index3i(3, 8, 9),
                new Index3i(4, 9, 5), new Index3i(2, 4, 11), new Index3i(6, 2, 10), new Index3i(8, 6, 7), new Index3i(9, 8, 1)
            };
            for (int s = 0; s < subdivisions; ++s) {
                var midCache = new Dictionary<long, int>();
                var nextTris = new List<Index3i>(tris.Count * 4);
                foreach (Index3i t in tris) {
                    int ab = GetMidpoint(t.a, t.b, verts, midCache, radius);
                    int bc = GetMidpoint(t.b, t.c, verts, midCache, radius);
                    int ca = GetMidpoint(t.c, t.a, verts, midCache, radius);
                    nextTris.Add(new Index3i(t.a, ab, ca));
                    nextTris.Add(new Index3i(t.b, bc, ab));
                    nextTris.Add(new Index3i(t.c, ca, bc));
                    nextTris.Add(new Index3i(ab, bc, ca));
                }
                tris = nextTris;
            }
            var m = new DMesh3();
            foreach (Vector3d v in verts)
                m.AppendVertex(v);
            foreach (Index3i t in tris)
                m.AppendTriangle(t.a, t.b, t.c);
            return m;
        }

        static int GetMidpoint(int a, int b, List<Vector3d> verts, Dictionary<long, int> cache, double radius)
        {
            long key = a < b ? ((long)a << 32) | (uint)b : ((long)b << 32) | (uint)a;
            if (cache.TryGetValue(key, out int idx))
                return idx;
            Vector3d mid = ((verts[a] + verts[b]) * 0.5).Normalized * radius;
            idx = verts.Count;
            verts.Add(mid);
            cache[key] = idx;
            return idx;
        }

        static DMesh3 MakeSubdividedCubeWithMidpoints()
        {
            var m = new DMesh3();
            int[,,] g = new int[3, 3, 3];
            for (int ix = 0; ix < 3; ++ix)
                for (int iy = 0; iy < 3; ++iy)
                    for (int iz = 0; iz < 3; ++iz)
                        g[ix, iy, iz] = (ix == 1 && iy == 1 && iz == 1) ? -1 : m.AppendVertex(new Vector3d(ix - 1, iy - 1, iz - 1));

            for (int a = 0; a < 2; ++a) {
                for (int b = 0; b < 2; ++b) {
                    // -Z, +Z
                    AddQuad(m, g[a, b, 0], g[a, b + 1, 0], g[a + 1, b + 1, 0], g[a + 1, b, 0]);
                    AddQuad(m, g[a, b, 2], g[a + 1, b, 2], g[a + 1, b + 1, 2], g[a, b + 1, 2]);
                    // -Y, +Y
                    AddQuad(m, g[a, 0, b], g[a + 1, 0, b], g[a + 1, 0, b + 1], g[a, 0, b + 1]);
                    AddQuad(m, g[a, 2, b], g[a, 2, b + 1], g[a + 1, 2, b + 1], g[a + 1, 2, b]);
                    // -X, +X
                    AddQuad(m, g[0, a, b], g[0, a, b + 1], g[0, a + 1, b + 1], g[0, a + 1, b]);
                    AddQuad(m, g[2, a, b], g[2, a + 1, b], g[2, a + 1, b + 1], g[2, a, b + 1]);
                }
            }
            return m;
        }

        static void AddQuad(DMesh3 m, int a, int b, int c, int d)
        {
            m.AppendTriangle(a, b, c);
            m.AppendTriangle(a, c, d);
        }

        // Closed mesh covering [-1, 1]^3 TWICE: shell 1 uses corner edges only; shell 2 subdivides every edge
        // at its midpoint (so shell 1 and shell 2 share NO undirected edges, every dihedral is <= 0, and every
        // triangle plane lies on the outer cube hull — only exact vol6(M) == vol6(H) catches it).
        static DMesh3 MakeEdgeMidpointDoubleWrappedCube()
        {
            DMesh3 c1 = MakeCube(-1, -1, -1, 1, 1, 1);
            DMesh3 c2 = MakeSubdividedCubeWithMidpoints();
            var combined = new DMesh3();
            var map = new int[c1.MaxVertexID];
            foreach (int vid in c1.VertexIndices())
                map[vid] = combined.AppendVertex(c1.GetVertex(vid));
            foreach (int tid in c1.TriangleIndices()) {
                Index3i f = c1.GetTriangle(tid);
                combined.AppendTriangle(map[f.a], map[f.b], map[f.c]);
            }
            var map2 = new int[c2.MaxVertexID];
            foreach (int vid in c2.VertexIndices())
                map2[vid] = combined.AppendVertex(c2.GetVertex(vid));
            foreach (int tid in c2.TriangleIndices()) {
                Index3i f = c2.GetTriangle(tid);
                combined.AppendTriangle(map2[f.a], map2[f.b], map2[f.c]);
            }
            return combined;
        }

        static List<Vector3d> FibonacciSphere(int n, double radius = 1.0)
        {
            var pts = new List<Vector3d>(n);
            double goldenAngle = Math.PI * (3.0 - Math.Sqrt(5.0));
            for (int i = 0; i < n; ++i) {
                double y = 1.0 - (2.0 * (i + 0.5)) / n;
                double r = Math.Sqrt(Math.Max(0.0, 1.0 - y * y));
                double theta = goldenAngle * i;
                pts.Add(new Vector3d(Math.Cos(theta) * r * radius, y * radius, Math.Sin(theta) * r * radius));
            }
            return pts;
        }

        static void AssertValidHullOracle(ConvexHull3 hull, IReadOnlyList<Vector3d> inputPts)
        {
            Assert.Equal(ConvexHull3.HullStatus.Success, hull.Status);
            Assert.Equal(3, hull.Dimension);
            Assert.NotNull(hull.Result);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(hull.Result, true));
            Assert.True(hull.Volume > 0 && IsFinite(hull.Volume));
            Assert.True(hull.SurfaceArea > 0 && IsFinite(hull.SurfaceArea));
            Assert.Equal(0, hull.BigIntFallbackCalls);

            // Check Euler characteristic V - E + F = 2 on triangles.
            var triEdges = new HashSet<long>();
            foreach (Index3i t in hull.HullTriangles) {
                triEdges.Add(EdgeKey(t.a, t.b));
                triEdges.Add(EdgeKey(t.b, t.c));
                triEdges.Add(EdgeKey(t.c, t.a));
            }
            Assert.Equal(2, hull.HullVertices.Length - triEdges.Count + hull.HullTriangles.Length);

            // Check Euler characteristic V - E + F = 2 on polygonal facets.
            var facetEdges = new HashSet<long>();
            foreach (int[] f in hull.HullFacets) {
                Assert.True(f.Length >= 3);
                for (int k = 0; k < f.Length; ++k)
                    facetEdges.Add(EdgeKey(f[k], f[(k + 1) % f.Length]));
            }
            Assert.Equal(2, hull.HullVertices.Length - facetEdges.Count + hull.HullFacets.Length);

            // Exact containment oracle: every input point lies on or behind every hull facet plane.
            foreach (int[] f in hull.HullFacets) {
                Vector3d a = hull.HullVertices[f[0]];
                Vector3d b = hull.HullVertices[f[1]];
                Vector3d c = hull.HullVertices[f[2]];
                for (int i = 0; i < inputPts.Count; ++i)
                    Assert.True(ExactPredicates.Orient3d(a, b, c, inputPts[i]) <= 0);
            }
        }

        static long EdgeKey(int a, int b) => a < b ? ((long)a << 32) | (uint)b : ((long)b << 32) | (uint)a;

        static void AssertExactHullEqual(ConvexHull3 a, ConvexHull3 b)
        {
            Assert.Equal(a.Status, b.Status);
            Assert.Equal(a.Dimension, b.Dimension);
            Assert.Equal(a.Orient3dCalls, b.Orient3dCalls);
            Assert.Equal(a.HullVertices.Length, b.HullVertices.Length);
            for (int i = 0; i < a.HullVertices.Length; ++i) {
                Assert.Equal(BitConverter.DoubleToInt64Bits(a.HullVertices[i].x), BitConverter.DoubleToInt64Bits(b.HullVertices[i].x));
                Assert.Equal(BitConverter.DoubleToInt64Bits(a.HullVertices[i].y), BitConverter.DoubleToInt64Bits(b.HullVertices[i].y));
                Assert.Equal(BitConverter.DoubleToInt64Bits(a.HullVertices[i].z), BitConverter.DoubleToInt64Bits(b.HullVertices[i].z));
            }
            Assert.Equal(a.HullVertexIndices, b.HullVertexIndices);
            Assert.Equal(a.HullTriangles, b.HullTriangles);
            Assert.Equal(a.HullFacets.Length, b.HullFacets.Length);
            for (int i = 0; i < a.HullFacets.Length; ++i)
                Assert.Equal(a.HullFacets[i], b.HullFacets[i]);
            Assert.True(a.ComputeExactVolume(out BigInteger na, out BigInteger da));
            Assert.True(b.ComputeExactVolume(out BigInteger nb, out BigInteger db));
            Assert.Equal(na, nb);
            Assert.Equal(da, db);
            Assert.Equal(BitConverter.DoubleToInt64Bits(a.Volume), BitConverter.DoubleToInt64Bits(b.Volume));
        }

        [Fact]
        public void LargeCapFacets_FollowedByManySmallFacets_MergeCorrectly()
        {
            // Two 128-gon caps make the merge step's edge set large before the 128 small side facets.
            const int n = 128;
            var pts = new List<Vector3d>();
            for (int i = 0; i < n; ++i) {
                double t = 2.0 * Math.PI * i / n;
                double x = Math.Round(1000.0 * Math.Cos(t)), y = Math.Round(1000.0 * Math.Sin(t));
                pts.Add(new Vector3d(x, y, 0.0));
                pts.Add(new Vector3d(x, y, 100.0));
            }
            var hull = new ConvexHull3(pts);
            Assert.True(hull.Compute());
            AssertValidHullOracle(hull, pts);
            Assert.Equal(2 * n, hull.HullVertices.Length);
            Assert.Equal(n + 2, hull.HullFacets.Length);
            Assert.Equal(2, hull.HullFacets.Count(f => f.Length == n));
            Assert.Equal(n, hull.HullFacets.Count(f => f.Length == 4));
        }

        [Fact]
        public void Primitives_ExactVolume_Facets_AndEulerCharacteristic()
        {
            // Cube [-1, 1]^3 -> exact volume 8/1, area 24, 6 quad facets.
            DMesh3 cube = MakeCube(-1, -1, -1, 1, 1, 1);
            var cubePts = new List<Vector3d>();
            foreach (int vid in cube.VertexIndices()) cubePts.Add(cube.GetVertex(vid));
            var hCube = new ConvexHull3(cubePts);
            Assert.True(hCube.Compute());
            AssertValidHullOracle(hCube, cubePts);
            Assert.Equal(8, hCube.HullVertices.Length);
            Assert.Equal(6, hCube.HullFacets.Length);
            foreach (int[] f in hCube.HullFacets) Assert.Equal(4, f.Length);
            Assert.Equal(12, hCube.HullTriangles.Length);
            Assert.True(hCube.ComputeExactVolume(out BigInteger num, out BigInteger den));
            Assert.Equal(new BigInteger(8), num);
            Assert.Equal(BigInteger.One, den);
            Assert.Equal(24.0, hCube.SurfaceArea, 12);
            Assert.Equal(79, hCube.Orient3dCalls);

            // MergeCoplanarFaces = false keeps 12 triangle facets.
            var hUnmerged = new ConvexHull3(cubePts) { MergeCoplanarFaces = false };
            Assert.True(hUnmerged.Compute());
            Assert.Equal(12, hUnmerged.HullFacets.Length);
            foreach (int[] f in hUnmerged.HullFacets) Assert.Equal(3, f.Length);
            Assert.True(hUnmerged.ComputeExactVolume(out BigInteger un, out BigInteger ud));
            Assert.Equal(num, un);
            Assert.Equal(den, ud);

            // Shifted box [1, 3.5] x [-2, 1] x [0.25, 2.25] -> 2.5 * 3 * 2 = 15/1.
            DMesh3 box = MakeCube(1.0, -2.0, 0.25, 3.5, 1.0, 2.25);
            DMesh3 staticBoxHull = ConvexHull3.Compute(box);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(staticBoxHull, true));
            var hBox = new ConvexHull3(box);
            Assert.True(hBox.Compute());
            Assert.True(hBox.ComputeExactVolume(out num, out den));
            Assert.Equal(new BigInteger(15), num);
            Assert.Equal(BigInteger.One, den);
            Assert.Equal(staticBoxHull.TriangleCount, hBox.Result.TriangleCount);

            // Tetrahedron -> 1/6.
            DMesh3 tet = MakeTetrahedron();
            var hTet = new ConvexHull3(tet);
            Assert.True(hTet.Compute());
            Assert.Equal(4, hTet.HullVertices.Length);
            Assert.Equal(4, hTet.HullFacets.Length);
            Assert.True(hTet.ComputeExactVolume(out num, out den));
            Assert.Equal(BigInteger.One, num);
            Assert.Equal(new BigInteger(6), den);

            // Octahedron (r = 1) -> 4/3.
            DMesh3 oct = MakeOctahedron(1.0);
            var hOct = new ConvexHull3(oct);
            Assert.True(hOct.Compute());
            Assert.Equal(6, hOct.HullVertices.Length);
            Assert.Equal(8, hOct.HullFacets.Length);
            Assert.True(hOct.ComputeExactVolume(out num, out den));
            Assert.Equal(new BigInteger(4), num);
            Assert.Equal(new BigInteger(3), den);

            // Icospheres 0, 1, 2.
            for (int sub = 0; sub <= 2; ++sub) {
                DMesh3 ico = MakeConvexIcosphere(sub, 1.0);
                var icoPts = new List<Vector3d>();
                foreach (int vid in ico.VertexIndices()) icoPts.Add(ico.GetVertex(vid));
                var hIco = new ConvexHull3(icoPts);
                Assert.True(hIco.Compute());
                AssertValidHullOracle(hIco, icoPts);
                Assert.Equal(ico.VertexCount, hIco.HullVertices.Length);
                Assert.Equal(ico.TriangleCount, hIco.HullTriangles.Length);
            }

            // Subdivided cube with face/edge midpoints and interior points merges cleanly back to 8 verts / 6 quad facets.
            DMesh3 subCube = MakeSubdividedCubeWithMidpoints();
            var subPts = new List<Vector3d>();
            foreach (int vid in subCube.VertexIndices()) subPts.Add(subCube.GetVertex(vid));
            subPts.Add(new Vector3d(0, 0, 0));
            subPts.Add(new Vector3d(0.25, -0.5, 0.75));
            var hSub = new ConvexHull3(subPts);
            Assert.True(hSub.Compute());
            AssertValidHullOracle(hSub, subPts);
            Assert.Equal(8, hSub.HullVertices.Length);
            Assert.Equal(6, hSub.HullFacets.Length);
            foreach (int[] f in hSub.HullFacets) Assert.Equal(4, f.Length);
            Assert.True(hSub.ComputeExactVolume(out num, out den));
            Assert.Equal(new BigInteger(8), num);
            Assert.Equal(BigInteger.One, den);

            // 7 strictly extreme integer vertices + all 21 pairwise midpoints: Quickhull splits conflict lists
            // so 2 midpoints enter the hull as collinear boundary vertices (kills M3_collinear_drop_skip).
            var colBase = new Vector3d[] {
                new Vector3d(-6, 6, 0),
                new Vector3d(-8, -8, -4),
                new Vector3d(6, 2, 2),
                new Vector3d(-8, 0, 6),
                new Vector3d(-2, 4, 8),
                new Vector3d(8, -6, -2),
                new Vector3d(8, 0, -6)
            };
            var colPts = new List<Vector3d>(colBase);
            for (int i = 0; i < colBase.Length; ++i) {
                for (int j = i + 1; j < colBase.Length; ++j) {
                    colPts.Add(colBase[i] * 0.75 + colBase[j] * 0.25);
                    colPts.Add((colBase[i] + colBase[j]) * 0.5);
                    colPts.Add(colBase[i] * 0.25 + colBase[j] * 0.75);
                }
            }
            var hColBase = new ConvexHull3(colBase);
            Assert.True(hColBase.Compute());
            Assert.True(hColBase.ComputeExactVolume(out BigInteger cbNum, out BigInteger cbDen));
            var hCol = new ConvexHull3(colPts);
            Assert.True(hCol.Compute());
            AssertValidHullOracle(hCol, colPts);
            Assert.Equal(7, hCol.HullVertices.Length);
            Assert.True(hCol.ComputeExactVolume(out num, out den));
            Assert.Equal(cbNum, num);
            Assert.Equal(cbDen, den);

            // Capped cylinder -> clean hull and ToDMesh() produces an independent clean mesh (no trig-pinned exact count).
            var cylGen = new CappedCylinderGenerator { BaseRadius = 1.0f, TopRadius = 1.0f, Height = 2.0f, Slices = 16 };
            DMesh3 cyl = cylGen.Generate().MakeDMesh();
            var hCyl = new ConvexHull3(cyl) { BuildMesh = false };
            Assert.True(hCyl.Compute());
            Assert.Null(hCyl.Result);
            DMesh3 built = hCyl.ToDMesh();
            Assert.NotNull(built);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(built, true));
            Assert.True(hCyl.Volume > 0 && hCyl.Volume < Math.PI * 2.0 * 1.01);
            var cylFacetEdges = new HashSet<long>();
            foreach (int[] f in hCyl.HullFacets) {
                for (int k = 0; k < f.Length; ++k)
                    cylFacetEdges.Add(EdgeKey(f[k], f[(k + 1) % f.Length]));
            }
            Assert.Equal(2, hCyl.HullVertices.Length - cylFacetEdges.Count + hCyl.HullFacets.Length);
        }

        [Fact]
        public void PointLocation_Support_AndIsClosedMeshConvex()
        {
            DMesh3 cube = MakeCube(-1, -1, -1, 1, 1, 1);
            var h = new ConvexHull3(cube);
            Assert.True(h.Compute());

            // Interior, boundary (face, edge, vertex), exterior, and 1-ulp checks.
            Assert.Equal(-1, h.PointLocation(Vector3d.Zero));
            Assert.Equal(0, h.PointLocation(new Vector3d(1, 0, 0)));
            Assert.Equal(0, h.PointLocation(new Vector3d(1, 1, 0)));
            Assert.Equal(0, h.PointLocation(new Vector3d(1, 1, 1)));
            Assert.Equal(1, h.PointLocation(new Vector3d(1.0001, 0, 0)));
            double onePlus = BitConverter.Int64BitsToDouble(BitConverter.DoubleToInt64Bits(1.0) + 1);
            double oneMinus = BitConverter.Int64BitsToDouble(BitConverter.DoubleToInt64Bits(1.0) - 1);
            Assert.Equal(1, h.PointLocation(new Vector3d(onePlus, 0, 0)));
            Assert.Equal(-1, h.PointLocation(new Vector3d(oneMinus, 0, 0)));

            // 64 deterministic directions for Support / SupportIndex vs exact brute-force oracle.
            List<Vector3d> dirs = FibonacciSphere(64, 1.0);
            foreach (Vector3d d in dirs) {
                int idx = h.SupportIndex(d);
                Vector3d sv = h.Support(d);
                Assert.Equal(h.HullVertices[idx], sv);
                int expectedIdx = 0;
                for (int i = 1; i < h.HullVertices.Length; ++i) {
                    if (CompareDotExactOracle(h.HullVertices[i], h.HullVertices[expectedIdx], d) > 0)
                        expectedIdx = i;
                }
                Assert.Equal(expectedIdx, idx);
            }

            // IsClosedMeshConvex accepts convex meshes.
            Assert.True(ConvexHull3.IsClosedMeshConvex(cube, out ConvexHull3 outHull));
            Assert.NotNull(outHull);
            Assert.Equal(ConvexHull3.HullStatus.Success, outHull.Status);
            Assert.True(ReferenceEquals(cube, outHull.SourceMesh));
            for (int i = 0; i < outHull.HullVertices.Length; ++i)
                Assert.Equal(outHull.HullVertices[i], cube.GetVertex(outHull.HullVertexIndices[i]));
            Assert.True(ConvexHull3.IsClosedMeshConvex(MakeTetrahedron()));
            Assert.True(ConvexHull3.IsClosedMeshConvex(MakeOctahedron(2.0)));
            Assert.True(ConvexHull3.IsClosedMeshConvex(MakeConvexIcosphere(1, 1.0)));
            Assert.True(ConvexHull3.IsClosedMeshConvex(MakeSubdividedCubeWithMidpoints()));

            // Rejects concave L-shape (box + shifted overlapping box via ExactMeshBoolean).
            DMesh3 b1 = MakeCube(0, 0, 0, 2, 1, 1);
            DMesh3 b2 = MakeCube(0, 0, 0, 1, 2, 1);
            var uni = new ExactMeshBoolean(b1, b2, ExactMeshBoolean.Operations.Union);
            Assert.True(uni.Compute());
            Assert.False(ConvexHull3.IsClosedMeshConvex(uni.Result));

            // Rejects hollow box (inverted inner cavity).
            DMesh3 hollow = MakeCube(-2, -2, -2, 2, 2, 2);
            DMesh3 inner = MakeCube(-0.5, -0.5, -0.5, 0.5, 0.5, 0.5);
            inner.ReverseOrientation();
            var innerMap = new int[inner.MaxVertexID];
            foreach (int vid in inner.VertexIndices()) innerMap[vid] = hollow.AppendVertex(inner.GetVertex(vid));
            foreach (int tid in inner.TriangleIndices()) { Index3i f = inner.GetTriangle(tid); hollow.AppendTriangle(innerMap[f.a], innerMap[f.b], innerMap[f.c]); }
            Assert.False(ConvexHull3.IsClosedMeshConvex(hollow));

            // Rejects two disjoint boxes.
            DMesh3 twoBoxes = MakeCube(0, 0, 0, 1, 1, 1);
            DMesh3 other = MakeCube(3, 0, 0, 4, 1, 1);
            var otherMap = new int[other.MaxVertexID];
            foreach (int vid in other.VertexIndices()) otherMap[vid] = twoBoxes.AppendVertex(other.GetVertex(vid));
            foreach (int tid in other.TriangleIndices()) { Index3i f = other.GetTriangle(tid); twoBoxes.AppendTriangle(otherMap[f.a], otherMap[f.b], otherMap[f.c]); }
            Assert.False(ConvexHull3.IsClosedMeshConvex(twoBoxes));

            // Rejects edge-midpoint double-wrapped cube (kills M8_convex_vol6_skip).
            DMesh3 doubleWrapped = MakeEdgeMidpointDoubleWrappedCube();
            Assert.False(ConvexHull3.IsClosedMeshConvex(doubleWrapped));

            // Rejects 1-ulp bent cube (dyadic midpoint displaced inward by 1 ulp).
            DMesh3 bent = MakeSubdividedCubeWithMidpoints();
            foreach (int vid in bent.VertexIndices()) {
                Vector3d v = bent.GetVertex(vid);
                if (v.x == 0.0 && v.y == 0.0 && v.z == 1.0) {
                    bent.SetVertex(vid, new Vector3d(0.0, 0.0, oneMinus));
                    break;
                }
            }
            Assert.False(ConvexHull3.IsClosedMeshConvex(bent));

            // Rejects open mesh, inverted mesh, inconsistent orientation, zero-volume sheet, and non-finite vertex.
            DMesh3 open = MakeCube(-1, -1, -1, 1, 1, 1);
            open.RemoveTriangle(0);
            Assert.False(ConvexHull3.IsClosedMeshConvex(open));

            DMesh3 inverted = MakeCube(-1, -1, -1, 1, 1, 1);
            inverted.ReverseOrientation();
            Assert.False(ConvexHull3.IsClosedMeshConvex(inverted));

            DMesh3 inconsistent = MakeCube(-1, -1, -1, 1, 1, 1);
            Index3i t0 = inconsistent.GetTriangle(0);
            inconsistent.RemoveTriangle(0);
            inconsistent.AppendTriangle(t0.a, t0.c, t0.b);
            Assert.False(ConvexHull3.IsClosedMeshConvex(inconsistent));

            // Rejects zero-volume sheet, non-finite vertex, null, and pre-cancelled token.
            DMesh3 sheet = new DMesh3();
            int sa = sheet.AppendVertex(new Vector3d(0, 0, 0));
            int sb = sheet.AppendVertex(new Vector3d(1, 0, 0));
            int sc = sheet.AppendVertex(new Vector3d(0, 1, 0));
            int sd = sheet.AppendVertex(new Vector3d(1, 1, 0));
            sheet.AppendTriangle(sa, sb, sc);
            sheet.AppendTriangle(sb, sd, sc);
            sheet.AppendTriangle(sa, sc, sb);
            sheet.AppendTriangle(sb, sc, sd);
            Assert.False(ConvexHull3.IsClosedMeshConvex(sheet));

            DMesh3 nanMesh = MakeCube(-1, -1, -1, 1, 1, 1);
            nanMesh.AppendVertex(new Vector3d(double.NaN, 0, 0));
            Assert.False(ConvexHull3.IsClosedMeshConvex(nanMesh));
            Assert.False(ConvexHull3.IsClosedMeshConvex(null));
            using (var cts = new CancellationTokenSource()) {
                cts.Cancel();
                Assert.False(ConvexHull3.IsClosedMeshConvex(cube, out _, cts.Token));
            }

            // F1: Rejects cube union disjoint 4-vertex collinear tetrahedron strictly inside the cube.
            DMesh3 cubeWithDisjointCol = MakeCube(-2, -2, -2, 2, 2, 2);
            int da = cubeWithDisjointCol.AppendVertex(new Vector3d(0.0, 0.0, 0.0));
            int db = cubeWithDisjointCol.AppendVertex(new Vector3d(0.25, 0.0, 0.0));
            int dc = cubeWithDisjointCol.AppendVertex(new Vector3d(0.5, 0.0, 0.0));
            int dd = cubeWithDisjointCol.AppendVertex(new Vector3d(0.75, 0.0, 0.0));
            cubeWithDisjointCol.AppendTriangle(da, dc, db);
            cubeWithDisjointCol.AppendTriangle(da, db, dd);
            cubeWithDisjointCol.AppendTriangle(db, dc, dd);
            cubeWithDisjointCol.AppendTriangle(dc, da, dd);
            Assert.False(ConvexHull3.IsClosedMeshConvex(cubeWithDisjointCol));

            // F1: Rejects cube union bowtie-attached 4-vertex collinear tetrahedron sharing corner (-2,-2,-2).
            DMesh3 cubeWithBowtieCol = MakeCube(-2, -2, -2, 2, 2, 2);
            int cornerVid = -1;
            foreach (int vid in cubeWithBowtieCol.VertexIndices()) {
                Vector3d v = cubeWithBowtieCol.GetVertex(vid);
                if (v.x == -2.0 && v.y == -2.0 && v.z == -2.0) { cornerVid = vid; break; }
            }
            Assert.True(cornerVid >= 0);
            int bb = cubeWithBowtieCol.AppendVertex(new Vector3d(-1.5, -2.0, -2.0));
            int bc = cubeWithBowtieCol.AppendVertex(new Vector3d(-1.0, -2.0, -2.0));
            int bd = cubeWithBowtieCol.AppendVertex(new Vector3d(-0.5, -2.0, -2.0));
            cubeWithBowtieCol.AppendTriangle(cornerVid, bc, bb);
            cubeWithBowtieCol.AppendTriangle(cornerVid, bb, bd);
            cubeWithBowtieCol.AppendTriangle(bb, bc, bd);
            cubeWithBowtieCol.AppendTriangle(bc, cornerVid, bd);
            Assert.False(ConvexHull3.IsClosedMeshConvex(cubeWithBowtieCol));

            // F2: SupportIndex at extreme scales (NaN cancellation, +Inf overflow tie, underflow, mixed exponents, zero dir).
            double p200 = 1e200;
            var hHuge = new ConvexHull3(MakeCube(-p200, -p200, -p200, p200, p200, p200));
            Assert.True(hHuge.Compute());
            Vector3d sHuge = hHuge.Support(new Vector3d(p200, -p200, 0));
            Assert.Equal(p200, sHuge.x);
            Assert.Equal(-p200, sHuge.y);

            var hOverflowTie = new ConvexHull3(new[] {
                new Vector3d(1e300, 1e300, 0),
                new Vector3d(1e300, -1e300, 0),
                new Vector3d(0, 0, 1e300),
                new Vector3d(0, 0, -1e300)
            });
            Assert.True(hOverflowTie.Compute());
            Vector3d sTie = hOverflowTie.Support(new Vector3d(1e308, 1e300, 0));
            Assert.Equal(1e300, sTie.x);
            Assert.Equal(1e300, sTie.y);

            double eps600 = ExactPoint3.ScaleB(1.0, -600);
            var hTiny = new ConvexHull3(MakeCube(-eps600, -eps600, -eps600, eps600, eps600, eps600));
            Assert.True(hTiny.Compute());
            Assert.Equal(eps600, hTiny.Support(new Vector3d(eps600, 0, 0)).x);

            double big600 = ExactPoint3.ScaleB(1.0, 600);
            var hMixSup = new ConvexHull3(new[] {
                new Vector3d(0, 0, 0),
                new Vector3d(big600, 0, 0),
                new Vector3d(0, eps600, 0),
                new Vector3d(0, 0, eps600)
            });
            Assert.True(hMixSup.Compute());
            // (2^600, 0, 0) . (2^-1000, 2^300, 0) = 2^-400 < 2^-300 = (0, 2^-600, 0) . (2^-1000, 2^300, 0).
            Assert.Equal(eps600, hMixSup.Support(new Vector3d(ExactPoint3.ScaleB(1.0, -1000), ExactPoint3.ScaleB(1.0, 300), 0.0)).y);
            Assert.Equal(0, h.SupportIndex(Vector3d.Zero));

            // M14 killer: near-tie SupportIndex where plain double dot products coincide/flip.
            var nearA = new Vector3d(1.0, ExactPoint3.ScaleB(1.0, -53), ExactPoint3.ScaleB(1.0, -53));
            var nearB = new Vector3d(1.0, ExactPoint3.ScaleB(3.0, -54), 0.0);
            var hNearTie = new ConvexHull3(new[] {
                nearA, nearB,
                new Vector3d(-1, 0, 0), new Vector3d(-1, 1, 0),
                new Vector3d(-1, 0, 1), new Vector3d(-1, -1, -1)
            });
            Assert.True(hNearTie.Compute());
            Assert.True(CompareDotExactOracle(nearA, nearB, new Vector3d(1, 1, 1)) > 0);
            Assert.Equal(nearA, hNearTie.Support(new Vector3d(1, 1, 1)));

            // M15 killer: subnormal-product SupportIndex where scaled products underflow to 0.0 vs 2^-1074 with err == 0.0.
            var subA = new Vector3d(ExactPoint3.ScaleB(1.0, -536), ExactPoint3.ScaleB(1.0, -536), 0.0);
            var subB = new Vector3d(ExactPoint3.ScaleB(3.0, -537), 0.0, 0.0);
            var subDir = new Vector3d(ExactPoint3.ScaleB(1.0, -537), ExactPoint3.ScaleB(1.0, -537), 1.0);
            var hSubProd = new ConvexHull3(new[] {
                subA, subB,
                new Vector3d(0, 0, -1), new Vector3d(-1, 0, -1),
                new Vector3d(0, -1, -1), new Vector3d(-1, -1, -1)
            });
            Assert.True(hSubProd.Compute());
            Assert.Contains(subA, hSubProd.HullVertices);
            Assert.Contains(subB, hSubProd.HullVertices);
            Assert.True(CompareDotExactOracle(subA, subB, subDir) > 0);
            Assert.Equal(subA, hSubProd.Support(subDir));

            // M15c killer: nonzero subnormal-product SupportIndex where p != 0.0 (so p == 0.0 alone misses it).
            double e538 = ExactPoint3.ScaleB(1.0, -538);
            var subNzA = new Vector3d(5.0 * e538, 5.0 * e538, 0.0);
            var subNzB = new Vector3d(11.0 * e538, 0.0, 0.0);
            var subNzDir = new Vector3d(ExactPoint3.ScaleB(1.0, -537), ExactPoint3.ScaleB(1.0, -537), 1.0);
            var hSubNz = new ConvexHull3(new[] {
                subNzA, subNzB,
                new Vector3d(0, 0, -1), new Vector3d(-1, 0, -1),
                new Vector3d(0, -1, -1), new Vector3d(-1, -1, -1)
            });
            Assert.True(hSubNz.Compute());
            Assert.Contains(subNzA, hSubNz.HullVertices);
            Assert.Contains(subNzB, hSubNz.HullVertices);
            Assert.True(CompareDotExactOracle(subNzB, subNzA, subNzDir) > 0);
            Assert.Equal(subNzB, hSubNz.Support(subNzDir));

            // Exception paths on uncomputed hull and non-finite inputs.
            var uncomputed = new ConvexHull3(cube);
            Assert.Throws<InvalidOperationException>(() => uncomputed.PointLocation(Vector3d.Zero));
            Assert.Throws<InvalidOperationException>(() => uncomputed.SupportIndex(Vector3d.AxisX));
            Assert.Throws<ArgumentException>(() => h.PointLocation(new Vector3d(double.NaN, 0, 0)));
            Assert.Throws<ArgumentException>(() => h.SupportIndex(new Vector3d(double.PositiveInfinity, 0, 0)));
        }

        [Fact]
        public void DegenerateDimensions_AndExtremeMixedExponents()
        {
            // Null, empty, NaN, Inf.
            var hNull = new ConvexHull3((IReadOnlyList<Vector3d>)null);
            Assert.False(hNull.Compute());
            Assert.Equal(ConvexHull3.HullStatus.InvalidInput, hNull.Status);

            var hEmpty = new ConvexHull3(new Vector3d[0]);
            Assert.False(hEmpty.Compute());
            Assert.Equal(ConvexHull3.HullStatus.InvalidInput, hEmpty.Status);

            var hNan = new ConvexHull3(new[] { Vector3d.Zero, new Vector3d(double.NaN, 0, 0) });
            Assert.False(hNan.Compute());
            Assert.Equal(ConvexHull3.HullStatus.InvalidInput, hNan.Status);

            var hInf = new ConvexHull3(new[] { Vector3d.Zero, new Vector3d(0, double.PositiveInfinity, 0) });
            Assert.False(hInf.Compute());
            Assert.Equal(ConvexHull3.HullStatus.InvalidInput, hInf.Status);

            // Dimension 0 (including -0.0 merged with +0.0).
            var hDim0 = new ConvexHull3(new[] { new Vector3d(-0.0, 0.0, -0.0), new Vector3d(0.0, -0.0, 0.0) });
            Assert.False(hDim0.Compute());
            Assert.Equal(ConvexHull3.HullStatus.Degenerate, hDim0.Status);
            Assert.Equal(0, hDim0.Dimension);

            // M9 killer: 3D tetrahedron with -0.0 coordinates must normalize every -0.0 bit pattern to +0.0.
            long negZeroBits = BitConverter.DoubleToInt64Bits(-0.0);
            var hNegZero = new ConvexHull3(new[] {
                new Vector3d(-0.0, -0.0, -0.0),
                new Vector3d(1.0, -0.0, -0.0),
                new Vector3d(-0.0, 1.0, -0.0),
                new Vector3d(-0.0, -0.0, 1.0)
            });
            Assert.True(hNegZero.Compute());
            foreach (Vector3d v in hNegZero.HullVertices) {
                Assert.NotEqual(negZeroBits, BitConverter.DoubleToInt64Bits(v.x));
                Assert.NotEqual(negZeroBits, BitConverter.DoubleToInt64Bits(v.y));
                Assert.NotEqual(negZeroBits, BitConverter.DoubleToInt64Bits(v.z));
            }

            // Dimension 1 (collinear).
            var hDim1 = new ConvexHull3(new[] {
                new Vector3d(0, 0, 0), new Vector3d(1, 2, 3), new Vector3d(2, 4, 6), new Vector3d(3, 6, 9)
            });
            Assert.False(hDim1.Compute());
            Assert.Equal(ConvexHull3.HullStatus.Degenerate, hDim1.Status);
            Assert.Equal(1, hDim1.Dimension);

            // Dimension 2 (tilted coplanar grid).
            var coplanar = new List<Vector3d>();
            for (int ix = 0; ix < 4; ++ix)
                for (int iy = 0; iy < 4; ++iy)
                    coplanar.Add(new Vector3d(ix, iy, 2 * ix - iy + 0.5));
            var hDim2 = new ConvexHull3(coplanar);
            Assert.False(hDim2.Compute());
            Assert.Equal(ConvexHull3.HullStatus.Degenerate, hDim2.Status);
            Assert.Equal(2, hDim2.Dimension);

            // Extreme mixed-exponent sliver: (0,0,0), (1,0,0), (0.5, 2^-200, 0), (0.5, 0, 2^-200) -> exact 2^-400 / 6.
            double eps200 = ExactPoint3.ScaleB(1.0, -200);
            var hSliver = new ConvexHull3(new[] {
                new Vector3d(0, 0, 0),
                new Vector3d(1, 0, 0),
                new Vector3d(0.5, eps200, 0),
                new Vector3d(0.5, 0, eps200)
            });
            Assert.True(hSliver.Compute());
            Assert.True(hSliver.ComputeExactVolume(out BigInteger sn, out BigInteger sd));
            Assert.Equal(BigInteger.One, sn);
            Assert.Equal(new BigInteger(6) << 400, sd);

            // Underflowing collinear-distractor sliver at 2^-600 (area^2 = 2^-1200 == 0.0 in double): kills M5_skip_orient2d_fallback.
            double eps600 = ExactPoint3.ScaleB(1.0, -600);
            var hTinyCol = new ConvexHull3(new[] {
                new Vector3d(0, 0, 0),
                new Vector3d(0.5, 0, 0),
                new Vector3d(0.5, eps600, 0),
                new Vector3d(0.5, 0, eps600),
                new Vector3d(1, 0, 0)
            });
            Assert.True(hTinyCol.Compute());
            Assert.Equal(3, hTinyCol.Dimension);
            Assert.True(hTinyCol.ComputeExactVolume(out sn, out sd));
            Assert.Equal(BigInteger.One, sn);
            Assert.Equal(new BigInteger(6) << 1200, sd);

            // Underflowing coplanar-distractor sliver at 2^-600 (vol == 0.0 in double): kills M6_skip_exact_orient3d_simplex3.
            var hTinyCop = new ConvexHull3(new[] {
                new Vector3d(0, 0, 0),
                new Vector3d(0.5, 0.5, 0),
                new Vector3d(0.5, 0.5, eps600),
                new Vector3d(0, 1, 0),
                new Vector3d(1, 1, 0)
            });
            Assert.True(hTinyCop.Compute());
            Assert.Equal(3, hTinyCop.Dimension);
            Assert.True(hTinyCop.ComputeExactVolume(out sn, out sd));
            Assert.Equal(BigInteger.One, sn);
            Assert.Equal(new BigInteger(6) << 600, sd);

            // DMesh3 ignores unreferenced finite vertex (1e20) but rejects unreferenced NaN vertex.
            DMesh3 withFarUnused = MakeCube(-1, -1, -1, 1, 1, 1);
            withFarUnused.AppendVertex(new Vector3d(1e20, 0, 0));
            var hUnusedOk = new ConvexHull3(withFarUnused);
            Assert.True(hUnusedOk.Compute());
            Assert.Equal(8, hUnusedOk.HullVertices.Length);
            Assert.True(hUnusedOk.ComputeExactVolume(out sn, out sd));
            Assert.Equal(new BigInteger(8), sn);
            Assert.Equal(BigInteger.One, sd);

            DMesh3 withNanUnused = MakeCube(-1, -1, -1, 1, 1, 1);
            withNanUnused.AppendVertex(new Vector3d(0, double.NaN, 0));
            var hUnusedNan = new ConvexHull3(withNanUnused);
            Assert.False(hUnusedNan.Compute());
            Assert.Equal(ConvexHull3.HullStatus.InvalidInput, hUnusedNan.Status);

            // Extreme mixed-exponent SurfaceArea (F3): [(0,0,0), (2^600,0,0), (0,2^-600,0), (0,0,2^-600)].
            // Two faces have area 0.5, slanted face has area 0.5 * sqrt(2), tiny face has area 0.5 * 2^-1200.
            double big600 = ExactPoint3.ScaleB(1.0, 600);
            var hMixArea = new ConvexHull3(new[] {
                new Vector3d(0, 0, 0),
                new Vector3d(big600, 0, 0),
                new Vector3d(0, eps600, 0),
                new Vector3d(0, 0, eps600)
            });
            Assert.True(hMixArea.Compute());
            double expectedMixArea = 1.0 + Math.Sqrt(0.5);
            Assert.True(
                Math.Abs(hMixArea.SurfaceArea - expectedMixArea) < 1e-12,
                "mixed-exponent SurfaceArea got " + hMixArea.SurfaceArea + ", expected " + expectedMixArea);
            Assert.True(hMixArea.ComputeExactVolume(out sn, out sd));
            Assert.Equal(BigInteger.One, sn);
            Assert.Equal(new BigInteger(6) << 600, sd);
        }

        [Fact]
        public void SimilarityAll_Pow2BitIdentity_AndPermutationInvariance()
        {
            DMesh3 oct = MakeOctahedron(1.5);
            var basePts = new List<Vector3d>();
            foreach (int vid in oct.VertexIndices()) basePts.Add(oct.GetVertex(vid));
            var hBase = new ConvexHull3(basePts);
            Assert.True(hBase.Compute());
            Assert.True(hBase.ComputeExactVolume(out BigInteger baseNum, out BigInteger baseDen));

            foreach (Similarity sim in Similarity.All()) {
                var txPts = new List<Vector3d>(basePts.Count);
                foreach (Vector3d p in basePts) txPts.Add(sim.Apply(p));
                var hTx = new ConvexHull3(txPts);
                Assert.True(hTx.Compute(), "failed for similarity " + sim.Name);
                AssertValidHullOracle(hTx, txPts);
                Assert.Equal(hBase.HullVertices.Length, hTx.HullVertices.Length);
                Assert.Equal(hBase.HullFacets.Length, hTx.HullFacets.Length);
                Assert.Equal(hBase.HullTriangles.Length, hTx.HullTriangles.Length);

                if (sim.IsExact) {
                    Assert.Equal(hBase.Orient3dCalls, hTx.Orient3dCalls);
                    Assert.Equal(hBase.HullVertexIndices, hTx.HullVertexIndices);
                    Assert.Equal(hBase.HullTriangles, hTx.HullTriangles);
                    for (int i = 0; i < hBase.HullFacets.Length; ++i)
                        Assert.Equal(hBase.HullFacets[i], hTx.HullFacets[i]);
                    for (int i = 0; i < hBase.HullVertices.Length; ++i) {
                        Vector3d expected = sim.Apply(hBase.HullVertices[i]);
                        Assert.Equal(BitConverter.DoubleToInt64Bits(expected.x), BitConverter.DoubleToInt64Bits(hTx.HullVertices[i].x));
                        Assert.Equal(BitConverter.DoubleToInt64Bits(expected.y), BitConverter.DoubleToInt64Bits(hTx.HullVertices[i].y));
                        Assert.Equal(BitConverter.DoubleToInt64Bits(expected.z), BitConverter.DoubleToInt64Bits(hTx.HullVertices[i].z));
                    }
                    Assert.True(hTx.ComputeExactVolume(out BigInteger txNum, out BigInteger txDen));
                    int log2S = (int)Math.Round(Math.Log(sim.Scale, 2));
                    BigInteger scaledBaseNum = baseNum;
                    BigInteger scaledBaseDen = baseDen;
                    if (log2S >= 0) scaledBaseNum <<= (3 * log2S);
                    else scaledBaseDen <<= (-3 * log2S);
                    BigInteger g = BigInteger.GreatestCommonDivisor(scaledBaseNum, scaledBaseDen);
                    Assert.Equal(scaledBaseNum / g, txNum);
                    Assert.Equal(scaledBaseDen / g, txDen);
                    Assert.Equal(
                        BitConverter.DoubleToInt64Bits(ExactPoint3.ScaleB(hBase.SurfaceArea, 2 * log2S)),
                        BitConverter.DoubleToInt64Bits(hTx.SurfaceArea));
                } else {
                    double expectedVol = hBase.Volume * sim.Scale * sim.Scale * sim.Scale;
                    double relTol = Math.Max(1e-10, 10.0 * sim.Resolution(1.5) / 1.5);
                    Assert.True(
                        Math.Abs(hTx.Volume - expectedVol) <= expectedVol * relTol,
                        sim.Name + ": got " + hTx.Volume + ", expected " + expectedVol + ", relTol " + relTol);
                }
            }

            // Permutation invariance on Fibonacci sphere (including Orient3dCalls bit-identity).
            List<Vector3d> sphere = FibonacciSphere(80, 1.0);
            var hS0 = new ConvexHull3(sphere);
            Assert.True(hS0.Compute());
            var rng = new Random(20261218);
            for (int trial = 0; trial < 5; ++trial) {
                var perm = new List<Vector3d>(sphere);
                for (int i = perm.Count - 1; i > 0; --i) {
                    int j = rng.Next(i + 1);
                    Vector3d tmp = perm[i]; perm[i] = perm[j]; perm[j] = tmp;
                }
                var hPerm = new ConvexHull3(perm);
                Assert.True(hPerm.Compute());
                Assert.Equal(hS0.Orient3dCalls, hPerm.Orient3dCalls);
                Assert.Equal(hS0.HullTriangles, hPerm.HullTriangles);
                Assert.Equal(hS0.HullFacets.Length, hPerm.HullFacets.Length);
                for (int i = 0; i < hS0.HullFacets.Length; ++i)
                    Assert.Equal(hS0.HullFacets[i], hPerm.HullFacets[i]);
                for (int i = 0; i < hS0.HullVertices.Length; ++i) {
                    Assert.Equal(BitConverter.DoubleToInt64Bits(hS0.HullVertices[i].x), BitConverter.DoubleToInt64Bits(hPerm.HullVertices[i].x));
                    Assert.Equal(BitConverter.DoubleToInt64Bits(hS0.HullVertices[i].y), BitConverter.DoubleToInt64Bits(hPerm.HullVertices[i].y));
                    Assert.Equal(BitConverter.DoubleToInt64Bits(hS0.HullVertices[i].z), BitConverter.DoubleToInt64Bits(hPerm.HullVertices[i].z));
                }
            }

            // Similarity.All() on a coplanar-merging subdivided cube (rotated frames may bend quad diagonals by 1 ulp).
            DMesh3 subCube = MakeSubdividedCubeWithMidpoints();
            var scPts = new List<Vector3d>();
            foreach (int vid in subCube.VertexIndices()) scPts.Add(subCube.GetVertex(vid));
            var hScBase = new ConvexHull3(scPts);
            Assert.True(hScBase.Compute());
            Assert.Equal(8, hScBase.HullVertices.Length);
            Assert.Equal(6, hScBase.HullFacets.Length);
            foreach (Similarity sim in Similarity.All()) {
                var txSc = new List<Vector3d>(scPts.Count);
                foreach (Vector3d p in scPts) txSc.Add(sim.Apply(p));
                var hScTx = new ConvexHull3(txSc);
                Assert.True(hScTx.Compute(), "subdivided cube failed for " + sim.Name);
                if (sim.IsExact) {
                    AssertValidHullOracle(hScTx, txSc);
                    Assert.Equal(hScBase.Orient3dCalls, hScTx.Orient3dCalls);
                    Assert.Equal(8, hScTx.HullVertices.Length);
                    Assert.Equal(6, hScTx.HullFacets.Length);
                    Assert.Equal(hScBase.HullTriangles, hScTx.HullTriangles);
                    int log2S = (int)Math.Round(Math.Log(sim.Scale, 2));
                    Assert.Equal(
                        BitConverter.DoubleToInt64Bits(ExactPoint3.ScaleB(hScBase.SurfaceArea, 2 * log2S)),
                        BitConverter.DoubleToInt64Bits(hScTx.SurfaceArea));
                } else {
                    // Non-exact irrational rotation bends coplanar midpoints by ~1 ulp, which can produce genuine
                    // exact-nonzero sliver facets below NotCleanReason's 1e-12 * diag^2 float threshold.
                    Assert.Equal(ConvexHull3.HullStatus.Success, hScTx.Status);
                    Assert.Equal(3, hScTx.Dimension);
                    string r = MeshRobustRepair.NotCleanReasons(hScTx.Result, true);
                    Assert.True(r == "" || r == "degenerate triangles", sim.Name + ": " + r);
                    foreach (int[] f in hScTx.HullFacets) {
                        for (int i = 0; i < txSc.Count; ++i)
                            Assert.True(ExactPredicates.Orient3d(hScTx.HullVertices[f[0]], hScTx.HullVertices[f[1]], hScTx.HullVertices[f[2]], txSc[i]) <= 0);
                    }
                    double expectedVol = hScBase.Volume * sim.Scale * sim.Scale * sim.Scale;
                    double relTol = Math.Max(1e-10, 10.0 * sim.Resolution(2.0) / 2.0);
                    Assert.True(Math.Abs(hScTx.Volume - expectedVol) <= expectedVol * relTol);
                }
            }
        }

        [Fact]
        public void ExactGridCore_MatchesDoubleAndHandlesWideIntegers()
        {
            // Small exact integer cube [-2, 2]^3 with face/edge midpoints matches double ConvexHull3 bit-for-bit.
            var intPts = new List<ConvexHull3.ExactInt3>();
            var dblPts = new List<Vector3d>();
            for (int x = -2; x <= 2; x += 2) {
                for (int y = -2; y <= 2; y += 2) {
                    for (int z = -2; z <= 2; z += 2) {
                        intPts.Add(new ConvexHull3.ExactInt3(x, y, z));
                        dblPts.Add(new Vector3d(x, y, z));
                    }
                }
            }
            ConvexHull3.ExactGridHull eg = ConvexHull3.ComputeExactGrid(intPts, mergeCoplanarFaces: true);
            var hDbl = new ConvexHull3(dblPts) { MergeCoplanarFaces = true };
            Assert.True(hDbl.Compute());

            Assert.Equal(ConvexHull3.HullStatus.Success, eg.Status);
            Assert.Equal(3, eg.Dimension);
            Assert.Equal(8, eg.LocalVertices.Length);
            Assert.Equal(6, eg.Facets.Length);
            Assert.Equal(6, eg.PlaneKeys.Count);
            Assert.Equal(new BigInteger(6 * 64), eg.Volume6); // volume = 4^3 = 64 -> vol6 = 384.
            Assert.Equal(hDbl.HullTriangles, eg.Triangles);
            Assert.Equal(hDbl.HullFacets.Length, eg.Facets.Length);
            for (int i = 0; i < hDbl.HullFacets.Length; ++i)
                Assert.Equal(hDbl.HullFacets[i], eg.Facets[i]);

            // Wide integers (> 53 bits) exercise BigInteger fallback and kill M10 if Exact53 guard widens past 53 bits.
            BigInteger baseX = BigInteger.One << 54;
            var widePts = new[] {
                new ConvexHull3.ExactInt3(BigInteger.Zero, BigInteger.Zero, BigInteger.Zero),
                new ConvexHull3.ExactInt3(baseX + 1, BigInteger.Zero, BigInteger.Zero),
                new ConvexHull3.ExactInt3(baseX, BigInteger.One, BigInteger.Zero),
                new ConvexHull3.ExactInt3(baseX + 1, BigInteger.Zero, BigInteger.One)
            };
            ConvexHull3.ExactGridHull wideHull = ConvexHull3.ComputeExactGrid(widePts, mergeCoplanarFaces: true);
            Assert.Equal(ConvexHull3.HullStatus.Success, wideHull.Status);
            Assert.Equal(3, wideHull.Dimension);
            Assert.True(wideHull.BigIntCalls > 0);
            // det([(baseX+1,0,0), (baseX,1,0), (baseX+1,0,1)]) = baseX + 1.
            Assert.Equal(baseX + 1, wideHull.Volume6);
            Assert.Equal(4, wideHull.PlaneKeys.Count);

            // Narrow 55-bit orientation test: point (baseX+2, 0, 0) vs triangle ((0,0,0), (baseX+1,0,0), (baseX,1,0)):
            // doubling to IEEE double collapses baseX+1 and baseX+2 -> wrong sign or coplanarity if Exact53 guard is widened!
            var narrowWidePts = new[] {
                new ConvexHull3.ExactInt3(BigInteger.Zero, BigInteger.Zero, BigInteger.Zero),
                new ConvexHull3.ExactInt3(baseX, BigInteger.Zero, BigInteger.Zero),
                new ConvexHull3.ExactInt3(baseX + 1, BigInteger.One, BigInteger.Zero),
                new ConvexHull3.ExactInt3(baseX + 1, BigInteger.Zero, BigInteger.One),
                new ConvexHull3.ExactInt3(baseX + 2, BigInteger.One, BigInteger.Zero)
            };
            ConvexHull3.ExactGridHull nw = ConvexHull3.ComputeExactGrid(narrowWidePts, mergeCoplanarFaces: true);
            Assert.Equal(ConvexHull3.HullStatus.Success, nw.Status);
            // All 5 points are extreme (check bottom face is quad or two triangles with non-zero exact area):
            // vol6 = det([baseX,0,0],[baseX+1,1,0],[baseX+1,0,1]) + det([baseX+1,1,0],[baseX+2,1,0],[baseX+1,0,1])
            //      = baseX + 1 = baseX + 1? Let's verify exact bottom polygon area * 1 (height z=1):
            // Bottom triangle 1: (0,0)-(baseX,0)-(baseX+1,1) => 2A = baseX.
            // Bottom triangle 2: (0,0)-(baseX+1,1)-(baseX+2,1) => 2A = 1.
            // Wait: (0,0)-(baseX,0)-(baseX+2,1)-(baseX+1,1) is strictly convex iff (baseX+2,1) lies right of (baseX,0)-(baseX+1,1),
            // cross((1,1), (2,1)) = 1*1 - 1*2 = -1 < 0 -> YES, CCW!
            // Triangle (0,0),(baseX,0),(baseX+2,1) has 2A = baseX; (0,0),(baseX+2,1),(baseX+1,1) has 2A = 1 -> 2A = baseX + 1.
            Assert.Equal(baseX + 1, nw.Volume6);
            Assert.Equal(5, nw.LocalVertices.Length);

            // 9-point wide-integer box [0, 2*baseX] x [0, baseX] x [0, baseX] plus q = (baseX, baseX + 1, baseX / 2):
            // q sits 1 unit above the +Y face; narrowing to IEEE double collapses baseX + 1 to baseX, dropping q.
            var wideBoxPts = new[] {
                new ConvexHull3.ExactInt3(BigInteger.Zero, BigInteger.Zero, BigInteger.Zero),
                new ConvexHull3.ExactInt3(2 * baseX, BigInteger.Zero, BigInteger.Zero),
                new ConvexHull3.ExactInt3(BigInteger.Zero, baseX, BigInteger.Zero),
                new ConvexHull3.ExactInt3(2 * baseX, baseX, BigInteger.Zero),
                new ConvexHull3.ExactInt3(BigInteger.Zero, BigInteger.Zero, baseX),
                new ConvexHull3.ExactInt3(2 * baseX, BigInteger.Zero, baseX),
                new ConvexHull3.ExactInt3(BigInteger.Zero, baseX, baseX),
                new ConvexHull3.ExactInt3(2 * baseX, baseX, baseX),
                new ConvexHull3.ExactInt3(baseX, baseX + 1, baseX / 2)
            };
            ConvexHull3.ExactGridHull wideBox = ConvexHull3.ComputeExactGrid(wideBoxPts, mergeCoplanarFaces: true);
            Assert.Equal(ConvexHull3.HullStatus.Success, wideBox.Status);
            Assert.Equal(9, wideBox.LocalVertices.Length);
            Assert.Equal(12 * baseX * baseX * baseX + 4 * baseX * baseX, wideBox.Volume6);

            // Exact 54-bit boundary (F5): base53 = 2^53 (BitLength 54), so ALL 9 points satisfy BitLength <= 54,
            // and base53 + 1 collapses to base53 in IEEE-754 double. Kills M10_exact_grid_exact53_to_54 (<= 53 -> <= 54).
            BigInteger base53 = BigInteger.One << 53;
            var wide54Pts = new[] {
                new ConvexHull3.ExactInt3(BigInteger.Zero, BigInteger.Zero, BigInteger.Zero),
                new ConvexHull3.ExactInt3(base53, BigInteger.Zero, BigInteger.Zero),
                new ConvexHull3.ExactInt3(BigInteger.Zero, base53, BigInteger.Zero),
                new ConvexHull3.ExactInt3(base53, base53, BigInteger.Zero),
                new ConvexHull3.ExactInt3(BigInteger.Zero, BigInteger.Zero, base53),
                new ConvexHull3.ExactInt3(base53, BigInteger.Zero, base53),
                new ConvexHull3.ExactInt3(BigInteger.Zero, base53, base53),
                new ConvexHull3.ExactInt3(base53, base53, base53),
                new ConvexHull3.ExactInt3(base53 / 2, base53 + 1, base53 / 2)
            };
            ConvexHull3.ExactGridHull wide54 = ConvexHull3.ComputeExactGrid(wide54Pts, mergeCoplanarFaces: true);
            Assert.Equal(ConvexHull3.HullStatus.Success, wide54.Status);
            Assert.Equal(9, wide54.LocalVertices.Length);
            Assert.Equal(6 * base53 * base53 * base53 + 2 * base53 * base53, wide54.Volume6);

            // Exact 53-bit upper boundary cube [0, 2^53 - 1]^3 uses the Exact53 fast path in Orient3d cleanly.
            BigInteger max53 = (BigInteger.One << 53) - 1;
            var exact53Cube = new[] {
                new ConvexHull3.ExactInt3(0, 0, 0), new ConvexHull3.ExactInt3(max53, 0, 0),
                new ConvexHull3.ExactInt3(0, max53, 0), new ConvexHull3.ExactInt3(max53, max53, 0),
                new ConvexHull3.ExactInt3(0, 0, max53), new ConvexHull3.ExactInt3(max53, 0, max53),
                new ConvexHull3.ExactInt3(0, max53, max53), new ConvexHull3.ExactInt3(max53, max53, max53)
            };
            ConvexHull3.ExactGridHull h53 = ConvexHull3.ComputeExactGrid(exact53Cube, mergeCoplanarFaces: true);
            Assert.Equal(ConvexHull3.HullStatus.Success, h53.Status);
            Assert.Equal(6, h53.Facets.Length);
            Assert.Equal(6 * max53 * max53 * max53, h53.Volume6);

            // M10 killer: Exact53 guard must check ALL THREE axes (X, Y, and Z), not X alone.
            BigInteger half53 = BigInteger.One << 52;
            BigInteger qtr53 = BigInteger.One << 51;
            BigInteger expectedAxisVol6 = 6 * base53 * half53 * half53 + 2 * half53 * half53;
            for (int axis = 0; axis < 3; ++axis) {
                var axisPts = new ConvexHull3.ExactInt3[9];
                int idx = 0;
                for (int a = 0; a <= 1; ++a) {
                    for (int b = 0; b <= 1; ++b) {
                        for (int c = 0; c <= 1; ++c) {
                            BigInteger w = a == 0 ? BigInteger.Zero : base53;
                            BigInteger u = b == 0 ? BigInteger.Zero : half53;
                            BigInteger v = c == 0 ? BigInteger.Zero : half53;
                            axisPts[idx++] = axis == 0
                                ? new ConvexHull3.ExactInt3(w, u, v)
                                : (axis == 1 ? new ConvexHull3.ExactInt3(u, w, v) : new ConvexHull3.ExactInt3(u, v, w));
                        }
                    }
                }
                axisPts[8] = axis == 0
                    ? new ConvexHull3.ExactInt3(base53 + 1, qtr53, qtr53)
                    : (axis == 1 ? new ConvexHull3.ExactInt3(qtr53, base53 + 1, qtr53) : new ConvexHull3.ExactInt3(qtr53, qtr53, base53 + 1));
                ConvexHull3.ExactGridHull axisHull = ConvexHull3.ComputeExactGrid(axisPts, mergeCoplanarFaces: true);
                Assert.Equal(ConvexHull3.HullStatus.Success, axisHull.Status);
                Assert.Equal(9, axisHull.LocalVertices.Length);
                Assert.Equal(expectedAxisVol6, axisHull.Volume6);
            }

            // mergeCoplanarFaces: false keeps 12 triangle facets.
            ConvexHull3.ExactGridHull egUnmerged = ConvexHull3.ComputeExactGrid(intPts, mergeCoplanarFaces: false);
            Assert.Equal(ConvexHull3.HullStatus.Success, egUnmerged.Status);
            Assert.Equal(12, egUnmerged.Facets.Length);
            Assert.Equal(new BigInteger(6 * 64), egUnmerged.Volume6);

            // Degenerate dimensions 0, 1, 2.
            Assert.Equal(0, ConvexHull3.ComputeExactGrid(new[] { ConvexHull3.ExactInt3.Zero }).Dimension);
            Assert.Equal(1, ConvexHull3.ComputeExactGrid(new[] {
                new ConvexHull3.ExactInt3(0, 0, 0), new ConvexHull3.ExactInt3(1, 2, 3), new ConvexHull3.ExactInt3(2, 4, 6)
            }).Dimension);
            Assert.Equal(2, ConvexHull3.ComputeExactGrid(new[] {
                new ConvexHull3.ExactInt3(0, 0, 0), new ConvexHull3.ExactInt3(2, 0, 0),
                new ConvexHull3.ExactInt3(0, 2, 0), new ConvexHull3.ExactInt3(2, 2, 0)
            }).Dimension);

            // Exact K / K - 1 budget boundary in GridIntKernel.
            long egCalls = wideBox.Orient3dCalls;
            Assert.Equal(ConvexHull3.HullStatus.Success, ConvexHull3.ComputeExactGrid(wideBoxPts, true, maxOrient3dCalls: egCalls).Status);
            Assert.Equal(ConvexHull3.HullStatus.BudgetExceeded, ConvexHull3.ComputeExactGrid(wideBoxPts, true, maxOrient3dCalls: egCalls - 1).Status);
        }

        [Fact]
        public void Reuse_Budgets_AndCancellation()
        {
            // Pin defaults.
            List<Vector3d> pts = FibonacciSphere(50, 1.0);
            var h = new ConvexHull3(pts);
            Assert.True(h.MergeCoplanarFaces);
            Assert.True(h.BuildMesh);
            Assert.Equal(0, h.MaxInputPoints);
            Assert.Equal(0, h.MaxOrient3dCalls);
            Assert.Equal(ConvexHull3.HullStatus.NotComputed, h.Status);
            Assert.Equal(-1, h.Dimension);

            // First run on 50 points succeeds.
            Assert.True(h.Compute());
            long exactCalls = h.Orient3dCalls;
            Assert.True(exactCalls > 0);

            // Exact MaxInputPoints boundary: N succeeds, N - 1 returns BudgetExceeded.
            h.MaxInputPoints = pts.Count;
            Assert.True(h.Compute());
            h.MaxInputPoints = pts.Count - 1;
            Assert.False(h.Compute());
            Assert.Equal(ConvexHull3.HullStatus.BudgetExceeded, h.Status);
            Assert.Null(h.Result);
            Assert.Empty(h.HullVertices);
            Assert.Equal(0, h.Orient3dCalls);
            h.MaxInputPoints = 0;

            // Exact MaxOrient3dCalls boundary: K succeeds, K - 1 returns BudgetExceeded (kills M9_budget_cap_skip).
            h.MaxOrient3dCalls = exactCalls;
            Assert.True(h.Compute());
            Assert.Equal(exactCalls, h.Orient3dCalls);
            h.MaxOrient3dCalls = exactCalls - 1;
            Assert.False(h.Compute());
            Assert.Equal(ConvexHull3.HullStatus.BudgetExceeded, h.Status);
            h.MaxOrient3dCalls = 0;

            // Pre-cancelled token returns Cancelled.
            using (var cts = new CancellationTokenSource()) {
                cts.Cancel();
                h.Cancellation = cts.Token;
                Assert.False(h.Compute());
                Assert.Equal(ConvexHull3.HullStatus.Cancelled, h.Status);
            }

            // Deterministic mid-run cancellation via CancellingKernel (zero timing dependence; kills removed loop checks).
            List<Vector3d> sphere50 = FibonacciSphere(50, 1.0);
            sphere50.Sort((a, b) => {
                int c = a.x.CompareTo(b.x);
                if (c != 0) return c;
                c = a.y.CompareTo(b.y);
                if (c != 0) return c;
                return a.z.CompareTo(b.z);
            });
            using (var cts = new CancellationTokenSource()) {
                var ck = new CancellingKernel(sphere50.ToArray(), 25, cts);
                Assert.Throws<OperationCanceledException>(() => ConvexHull3.RunQuickhull(ref ck, true, cts.Token));
                Assert.True(cts.IsCancellationRequested);
            }

            // SourceMesh MaxInputPoints ignores unreferenced vertices, and setting both Points & SourceMesh is InvalidInput.
            DMesh3 cubeWithUnused = MakeCube(-1, -1, -1, 1, 1, 1);
            cubeWithUnused.AppendVertex(new Vector3d(10, 10, 10));
            cubeWithUnused.AppendVertex(new Vector3d(20, 20, 20));
            var hMeshBudget = new ConvexHull3(cubeWithUnused) { MaxInputPoints = 8 };
            Assert.True(hMeshBudget.Compute());
            hMeshBudget.Points = pts;
            Assert.False(hMeshBudget.Compute());
            Assert.Equal(ConvexHull3.HullStatus.InvalidInput, hMeshBudget.Status);
            hMeshBudget.Points = null;
            hMeshBudget.MaxInputPoints = 7;
            Assert.False(hMeshBudget.Compute());
            Assert.Equal(ConvexHull3.HullStatus.BudgetExceeded, hMeshBudget.Status);

            // Reuse across Degenerate and InvalidInput, then recover to bit-identical Success vs fresh instance.
            h.Cancellation = default(CancellationToken);
            h.Points = new[] { Vector3d.Zero, new Vector3d(1, 0, 0) };
            Assert.False(h.Compute());
            Assert.Equal(ConvexHull3.HullStatus.Degenerate, h.Status);
            h.Points = null;
            Assert.False(h.Compute());
            Assert.Equal(ConvexHull3.HullStatus.InvalidInput, h.Status);

            h.Points = pts;
            Assert.True(h.Compute());
            var fresh = new ConvexHull3(pts);
            Assert.True(fresh.Compute());
            AssertExactHullEqual(fresh, h);

            // Fibonacci spheres, every point on the hull: the number of side tests grows as n log n.
            foreach (int n in new[] { 50, 200, 800 }) {
                var hs = new ConvexHull3(FibonacciSphere(n, 1.0)) { BuildMesh = false };
                Assert.True(hs.Compute());
                Assert.Equal(n, hs.HullVertices.Length);
                Assert.True(hs.Orient3dCalls < 4.0 * n * Math.Log(n, 2), $"n = {n}: {hs.Orient3dCalls} calls");
            }
        }

        // Points within a few units in the last place of a tilted plane: the plane test in doubles must leave them to the exact one.
        [Fact]
        public void NearlyCoplanarPoints_HullContainsEveryPoint()
        {
            var rnd = new Random(3130);
            for (int t = 0; t < 60; ++t) {
                Vector3d u = new Vector3d(rnd.NextDouble(), rnd.NextDouble(), rnd.NextDouble()), v = new Vector3d(rnd.NextDouble(), -rnd.NextDouble(), rnd.NextDouble());
                Vector3d n = u.Cross(v), shift = (t % 3) * new Vector3d(17.3, -5.1, 2.7);
                var pts = new List<Vector3d>();
                for (int i = 0; i < 60; ++i)
                    pts.Add(shift + rnd.NextDouble() * u + rnd.NextDouble() * v + (t % 2) * 1e-16 * rnd.Next(-3, 4) * n);
                pts.Add(shift + 0.4 * u + 0.4 * v + n);
                var hull = new ConvexHull3(pts);
                Assert.True(hull.Compute(), hull.Error);
                AssertValidHullOracle(hull, pts);
                foreach (double k in new[] { 1024.0, 1.0 / 1024 }) {
                    var scaled = new ConvexHull3(pts.Select(p => k * p).ToList());
                    Assert.True(scaled.Compute(), scaled.Error);
                    Assert.Equal(hull.HullTriangles, scaled.HullTriangles);
                    Assert.Equal(hull.HullVertices.Select(p => k * p), scaled.HullVertices);
                    Assert.Equal(hull.Orient3dCalls, scaled.Orient3dCalls);
                }
            }
        }

        // The filtered side of a point is the exact one: general points, points within rounding of the plane, points on it, and faces
        // so small that the products of the filter underflow.
        [Fact]
        public void SideOfAFace_EqualsOrient3d()
        {
            var rnd = new Random(64);
            Vector3d Any() => new Vector3d(rnd.NextDouble() - 0.5, rnd.NextDouble() - 0.5, rnd.NextDouble() - 0.5);
            var signs = new int[3];
            foreach (double face in new[] { 1.0, 1e-3, 1e-8, 1e-100, 1e-158, 1e-160, 1e-161, 1e-162, 1e-170 })
                for (int t = 0; t < 300; ++t) {
                    Vector3d a = face < 1e-20 ? Vector3d.Zero : Any(), u = face * Any(), v = face * Any();
                    var pts = new List<Vector3d> { a, a + u, a + v };
                    for (int i = 0; i < 6; ++i)
                        pts.Add(a + ((rnd.NextDouble() - 0.5) * u + (rnd.NextDouble() - 0.5) * v) / (i < 3 ? face : 1.0));
                    pts.Add(Any());
                    // exactly on a tilted plane: x + 2y + 3z = 0, with coordinates that are small integers times a power of two
                    double s = ExactPoint3.ScaleB(1.0, -(int)(-Math.Log(face, 2)));
                    int first = pts.Count;
                    for (int i = 0; i < 6; ++i)
                        pts.Add((i < 3 ? s : 1.0) * (rnd.Next(-4, 5) * new Vector3d(2, -1, 0) + rnd.Next(-4, 5) * new Vector3d(3, 0, -1)));
                    var kernel = new ConvexHull3.DoubleKernel(pts.ToArray(), 0, default(System.Threading.CancellationToken));
                    foreach (int f in new[] { 0, first }) {
                        kernel.MakePlane(f, f + 1, f + 2, out ConvexHull3.FacePlane plane);
                        for (int p = 0; p < pts.Count; ++p) {
                            int expected = ExactPredicates.Orient3d(pts[f], pts[f + 1], pts[f + 2], pts[p]);
                            Assert.True(expected == kernel.Side(ref plane, f, f + 1, f + 2, p), $"face size {face}, case {t}, point {p}");
                            signs[expected + 1]++;
                        }
                    }
                }
            Assert.All(signs, n => Assert.True(n > 5000));
        }

        // The bound of the filter as derived in CONVEX_HULL_3D.md section 4: 64 u m1 m2 E, and no filter where the products can underflow.
        [Fact]
        public void PlaneFilterBound_IsTheDerivedOne()
        {
            var pts = new[] { new Vector3d(0, 0, 0), new Vector3d(0.25, -0.5, 0.125), new Vector3d(0.0625, 0.125, -0.25), new Vector3d(0.75, 0, 0) };
            var kernel = new ConvexHull3.DoubleKernel(pts, 0, default(System.Threading.CancellationToken));
            kernel.MakePlane(0, 1, 2, out ConvexHull3.FacePlane plane);
            Assert.Equal(64 * 1.1102230246251565E-16 * 0.5 * 0.25 * 0.75, plane.Bound);
            pts[1] *= ExactPoint3.ScaleB(1.0, -500);
            pts[2] *= ExactPoint3.ScaleB(1.0, -500);
            kernel = new ConvexHull3.DoubleKernel(pts, 0, default(System.Threading.CancellationToken));
            kernel.MakePlane(0, 1, 2, out plane);
            Assert.Equal(double.PositiveInfinity, plane.Bound);
        }

        // Among equally far points the lowest index is the next apex: pinned by the triangles of a lattice without merging.
        [Fact]
        public void Lattice_TiesTakeTheLowestIndex()
        {
            var pts = new List<Vector3d>();
            for (int i = 0; i < 64; ++i)
                pts.Add(new Vector3d(i & 3, (i >> 2) & 3, i >> 4));
            var hull = new ConvexHull3(pts) { BuildMesh = false, MergeCoplanarFaces = false };
            Assert.True(hull.Compute());
            Assert.Equal(341, hull.Orient3dCalls);
        }

        // Volume is computed on first access: the same from many threads, after a second Compute, and never a stale one.
        [Fact]
        public void Volume_OnFirstAccess_ThreadsAndReuse()
        {
            var hull = new ConvexHull3(FibonacciSphere(300, 1.0)) { BuildMesh = false };
            Assert.Equal(0.0, hull.Volume);
            Assert.True(hull.Compute());
            var values = new double[16];
            System.Threading.Tasks.Parallel.For(0, values.Length, i => values[i] = hull.Volume);
            hull.ComputeExactVolume(out System.Numerics.BigInteger num, out System.Numerics.BigInteger den);
            double exact = ExactPoint3.ToDouble(num, den, 0);
            Assert.All(values, v => Assert.Equal(exact, v));
            Assert.Equal(exact, hull.FastVolume(), 12);
            Assert.Equal(hull.SurfaceArea, hull.FastSurfaceArea(), 12);
            Assert.True(hull.Compute());
            Assert.Equal(exact, hull.Volume);

            var flat = new ConvexHull3(new List<Vector3d> { Vector3d.Zero, Vector3d.AxisX, Vector3d.AxisY, new Vector3d(1, 1, 0) }) { BuildMesh = false };
            Assert.False(flat.Compute());
            Assert.Equal(0.0, flat.Volume);
        }

        struct CancellingKernel : ConvexHull3.IHullKernel
        {
            readonly Vector3d[] pts;
            readonly int cancelAtCall;
            readonly CancellationTokenSource cts;
            long calls;

            public int Count => pts.Length;
            public long Orient3dCalls => calls;
            public long BigIntCalls => 0;

            public CancellingKernel(Vector3d[] sortedPts, int cancelAtCall, CancellationTokenSource cts)
            {
                pts = sortedPts;
                this.cancelAtCall = cancelAtCall;
                this.cts = cts;
                calls = 0;
            }

            public int Orient3d(int a, int b, int c, int d)
            {
                calls++;
                if (calls == cancelAtCall)
                    cts.Cancel();
                return ExactPredicates.Orient3d(pts[a], pts[b], pts[c], pts[d]);
            }

            public int SelectInitialSimplex(out int i0, out int i1, out int i2, out int i3)
            {
                i0 = 0;
                i1 = pts.Length - 1;
                i2 = -1;
                i3 = -1;
                double bestA = -1.0;
                Vector3d e01 = pts[i1] - pts[i0];
                for (int i = 1; i < pts.Length - 1; ++i) {
                    double a2 = e01.Cross(pts[i] - pts[i0]).LengthSquared;
                    if (a2 > bestA) { bestA = a2; i2 = i; }
                }
                double bestV = -1.0;
                Vector3d n012 = e01.Cross(pts[i2] - pts[i0]);
                for (int i = 1; i < pts.Length - 1; ++i) {
                    if (i == i2) continue;
                    double v = Math.Abs(n012.Dot(pts[i] - pts[i0]));
                    if (v > bestV && Orient3d(i0, i1, i2, i) != 0) { bestV = v; i3 = i; }
                }
                if (Orient3d(i0, i1, i2, i3) > 0) { int t = i1; i1 = i2; i2 = t; }
                return 3;
            }

            public bool HasCachedFarthest => false;
            public bool IsPreSorted => true;
            public bool IsBefore(int a, int b) => a < b;
            public void SortCompactVertices(int[] indices, int count, double[] keys) { }
            public Vector3d GetScaled(int p) => default(Vector3d);

            public void MakePlane(int a, int b, int c, out ConvexHull3.FacePlane plane) { plane = default(ConvexHull3.FacePlane); }
            public void MakePlanePts(Vector3d pa, Vector3d pb, Vector3d pc, out ConvexHull3.FacePlane plane) { plane = default(ConvexHull3.FacePlane); }

            public int Side(ref ConvexHull3.FacePlane plane, int a, int b, int c, int p) => Orient3d(a, b, c, p);

            public int SidePt(ref ConvexHull3.FacePlane plane, int a, int b, int c, int p, Vector3d q, out double score)
            {
                score = 0.0;
                return Orient3d(a, b, c, p);
            }

            public int PickFarthestPoint(ref ConvexHull3.FacePlane plane, int fa, int fb, int fc, int head, int[] next)
            {
                Vector3d n = (pts[fb] - pts[fa]).Cross(pts[fc] - pts[fa]);
                int apex = -1;
                double bestD = -1.0;
                for (int pi = head; pi >= 0; pi = next[pi]) {
                    if (Orient3d(fa, fb, fc, pi) <= 0) continue;
                    double d = n.Dot(pts[pi] - pts[fa]);
                    if (d > bestD) { bestD = d; apex = pi; }
                }
                return apex;
            }
        }

        // Exact BigInteger sign of (a - b) . dir for brute-force Support verification (no double rounding).
        static int CompareDotExactOracle(Vector3d a, Vector3d b, Vector3d dir)
        {
            ExactPoint3.Decompose(dir.x, out BigInteger dxm, out int dxe);
            ExactPoint3.Decompose(dir.y, out BigInteger dym, out int dye);
            ExactPoint3.Decompose(dir.z, out BigInteger dzm, out int dze);
            ExactPoint3.Decompose(a.x, out BigInteger axm, out int axe);
            ExactPoint3.Decompose(a.y, out BigInteger aym, out int aye);
            ExactPoint3.Decompose(a.z, out BigInteger azm, out int aze);
            ExactPoint3.Decompose(b.x, out BigInteger bxm, out int bxe);
            ExactPoint3.Decompose(b.y, out BigInteger bym, out int bye);
            ExactPoint3.Decompose(b.z, out BigInteger bzm, out int bze);

            BigInteger t0 = dxm * axm; int e0 = dxe + axe;
            BigInteger t1 = -(dxm * bxm); int e1 = dxe + bxe;
            BigInteger t2 = dym * aym; int e2 = dye + aye;
            BigInteger t3 = -(dym * bym); int e3 = dye + bye;
            BigInteger t4 = dzm * azm; int e4 = dze + aze;
            BigInteger t5 = -(dzm * bzm); int e5 = dze + bze;

            int minE = int.MaxValue;
            if (!t0.IsZero && e0 < minE) minE = e0;
            if (!t1.IsZero && e1 < minE) minE = e1;
            if (!t2.IsZero && e2 < minE) minE = e2;
            if (!t3.IsZero && e3 < minE) minE = e3;
            if (!t4.IsZero && e4 < minE) minE = e4;
            if (!t5.IsZero && e5 < minE) minE = e5;
            if (minE == int.MaxValue)
                return 0;

            BigInteger sum = BigInteger.Zero;
            if (!t0.IsZero) sum += t0 << (e0 - minE);
            if (!t1.IsZero) sum += t1 << (e1 - minE);
            if (!t2.IsZero) sum += t2 << (e2 - minE);
            if (!t3.IsZero) sum += t3 << (e3 - minE);
            if (!t4.IsZero) sum += t4 << (e4 - minE);
            if (!t5.IsZero) sum += t5 << (e5 - minE);
            return sum.Sign;
        }

        [Fact]
        public void DegenerateSmallLattice_StrictOracle_MatchesExactGridAndPermutations()
        {
            var rng = new Random(3081);
            int dim0 = 0, dim1 = 0, dim2 = 0, dim3 = 0;

            for (int trial = 0; trial < 600; ++trial) {
                var pts = new List<Vector3d>();
                var intPts = new List<ConvexHull3.ExactInt3>();

                if (trial < 10) {
                    // Explicit dim 0 (duplicates).
                    int x = rng.Next(-2, 3), y = rng.Next(-2, 3), z = rng.Next(-2, 3);
                    int n = 1 + rng.Next(4);
                    for (int i = 0; i < n; ++i) {
                        pts.Add(new Vector3d(x, y, z));
                        intPts.Add(new ConvexHull3.ExactInt3(x, y, z));
                    }
                } else if (trial < 30) {
                    // Explicit dim 1 (collinear with duplicates).
                    int n = 2 + rng.Next(8);
                    for (int i = 0; i < n; ++i) {
                        int k = rng.Next(-4, 5);
                        pts.Add(new Vector3d(k, -k, 2 * k));
                        intPts.Add(new ConvexHull3.ExactInt3(k, -k, 2 * k));
                    }
                } else if (trial < 60) {
                    // Explicit dim 2 (coplanar with duplicates).
                    int n = 3 + rng.Next(12);
                    for (int i = 0; i < n; ++i) {
                        int u = rng.Next(-3, 4), v = rng.Next(-3, 4);
                        pts.Add(new Vector3d(u, v, u - v));
                        intPts.Add(new ConvexHull3.ExactInt3(u, v, u - v));
                    }
                } else {
                    int r = 1 + rng.Next(4);
                    int n = 1 + rng.Next(28);
                    for (int i = 0; i < n; ++i) {
                        int x = rng.Next(-r, r + 1);
                        int y = rng.Next(-r, r + 1);
                        int z = rng.Next(-r, r + 1);
                        pts.Add(new Vector3d(x, y, z));
                        intPts.Add(new ConvexHull3.ExactInt3(x, y, z));
                    }
                }

                var h = new ConvexHull3(pts);
                bool ok = h.Compute();
                ConvexHull3.ExactGridHull eg = ConvexHull3.ComputeExactGrid(intPts, mergeCoplanarFaces: true);

                Assert.Equal(h.Dimension, eg.Dimension);
                if (!ok) {
                    Assert.Equal(ConvexHull3.HullStatus.Degenerate, h.Status);
                    Assert.Equal(ConvexHull3.HullStatus.Degenerate, eg.Status);
                    if (h.Dimension == 0) dim0++;
                    else if (h.Dimension == 1) dim1++;
                    else if (h.Dimension == 2) dim2++;
                    continue;
                }

                dim3++;
                Assert.Equal(3, h.Dimension);
                Assert.Equal(ConvexHull3.HullStatus.Success, eg.Status);
                Assert.Equal("", MeshRobustRepair.NotCleanReason(h.Result, true));

                // Every hull vertex must be an input point.
                var inputSet = new HashSet<Vector3d>(pts);
                foreach (Vector3d hv in h.HullVertices)
                    Assert.Contains(hv, inputSet);

                // Strict exact facet oracle: containment, planarity, and strict convexity.
                foreach (int[] f in h.HullFacets) {
                    Assert.True(f.Length >= 3);
                    Vector3d a = h.HullVertices[f[0]];
                    Vector3d b = h.HullVertices[f[1]];
                    Vector3d c = h.HullVertices[f[2]];
                    for (int i = 0; i < pts.Count; ++i)
                        Assert.True(ExactPredicates.Orient3d(a, b, c, pts[i]) <= 0);
                    for (int k = 3; k < f.Length; ++k)
                        Assert.Equal(0, ExactPredicates.Orient3d(a, b, c, h.HullVertices[f[k]]));

                    int refIdx = -1;
                    for (int vi = 0; vi < h.HullVertices.Length; ++vi) {
                        if (ExactPredicates.Orient3d(a, b, c, h.HullVertices[vi]) < 0) {
                            refIdx = vi;
                            break;
                        }
                    }
                    Assert.True(refIdx >= 0);
                    Vector3d refV = h.HullVertices[refIdx];
                    for (int k = 0; k < f.Length; ++k) {
                        Vector3d prev = h.HullVertices[f[(k + f.Length - 1) % f.Length]];
                        Vector3d curr = h.HullVertices[f[k]];
                        Vector3d next = h.HullVertices[f[(k + 1) % f.Length]];
                        Assert.True(ExactPredicates.Orient3d(prev, curr, next, refV) < 0);
                    }
                }

                // Closed oriented manifold edges and Euler V - E + F == 2 on both triangles and facets.
                var directedEdges = new HashSet<long>();
                var triEdges = new HashSet<long>();
                foreach (Index3i t in h.HullTriangles) {
                    Assert.True(directedEdges.Add(((long)t.a << 32) | (uint)t.b));
                    Assert.True(directedEdges.Add(((long)t.b << 32) | (uint)t.c));
                    Assert.True(directedEdges.Add(((long)t.c << 32) | (uint)t.a));
                    triEdges.Add(EdgeKey(t.a, t.b));
                    triEdges.Add(EdgeKey(t.b, t.c));
                    triEdges.Add(EdgeKey(t.c, t.a));
                }
                foreach (long ek in directedEdges) {
                    int u = (int)(ek >> 32);
                    int v = (int)(ek & 0xFFFFFFFFL);
                    Assert.Contains(((long)v << 32) | (uint)u, directedEdges);
                }
                Assert.Equal(2, h.HullVertices.Length - triEdges.Count + h.HullTriangles.Length);

                var facetEdges = new HashSet<long>();
                var facetHalfEdges = new Dictionary<long, int>();
                for (int fi = 0; fi < h.HullFacets.Length; ++fi) {
                    int[] f = h.HullFacets[fi];
                    for (int k = 0; k < f.Length; ++k) {
                        int u = f[k];
                        int v = f[(k + 1) % f.Length];
                        facetEdges.Add(EdgeKey(u, v));
                        long hk = ((long)u << 32) | (uint)v;
                        Assert.False(facetHalfEdges.ContainsKey(hk));
                        facetHalfEdges[hk] = fi;
                    }
                }
                Assert.Equal(2, h.HullVertices.Length - facetEdges.Count + h.HullFacets.Length);

                // Closed opposite facet half-edges and no two adjacent facets coplanar.
                foreach (KeyValuePair<long, int> kv in facetHalfEdges) {
                    int u = (int)(kv.Key >> 32);
                    int v = (int)(kv.Key & 0xFFFFFFFFL);
                    long revKey = ((long)v << 32) | (uint)u;
                    Assert.True(facetHalfEdges.TryGetValue(revKey, out int fj));
                    int fi = kv.Value;
                    Assert.NotEqual(fi, fj);
                    int[] f = h.HullFacets[fi];
                    int[] g = h.HullFacets[fj];
                    Vector3d a = h.HullVertices[f[0]];
                    Vector3d b = h.HullVertices[f[1]];
                    Vector3d c = h.HullVertices[f[2]];
                    bool strictlyBehind = false;
                    for (int k = 0; k < g.Length; ++k) {
                        if (ExactPredicates.Orient3d(a, b, c, h.HullVertices[g[k]]) < 0) {
                            strictlyBehind = true;
                            break;
                        }
                    }
                    Assert.True(strictlyBehind);
                }

                // Grid path matches double path identically.
                Assert.Equal(h.HullTriangles, eg.Triangles);
                Assert.Equal(h.HullFacets.Length, eg.Facets.Length);
                for (int i = 0; i < h.HullFacets.Length; ++i)
                    Assert.Equal(h.HullFacets[i], eg.Facets[i]);
                Assert.True(h.ComputeExactVolume(out BigInteger volNum, out BigInteger volDen));
                Assert.Equal(eg.Volume6 * volDen, volNum * 6);

                // Permutation invariance.
                var perm = new List<Vector3d>(pts);
                for (int i = perm.Count - 1; i > 0; --i) {
                    int j = rng.Next(i + 1);
                    Vector3d tmp = perm[i]; perm[i] = perm[j]; perm[j] = tmp;
                }
                var hPerm = new ConvexHull3(perm);
                Assert.True(hPerm.Compute());
                Assert.Equal(h.Orient3dCalls, hPerm.Orient3dCalls);
                Assert.Equal(h.HullTriangles, hPerm.HullTriangles);
                Assert.Equal(h.HullFacets.Length, hPerm.HullFacets.Length);
                for (int i = 0; i < h.HullFacets.Length; ++i)
                    Assert.Equal(h.HullFacets[i], hPerm.HullFacets[i]);
                Assert.Equal(h.HullVertices, hPerm.HullVertices);
            }

            Assert.True(dim0 > 0 && dim1 > 0 && dim2 > 0 && dim3 >= 300,
                $"unexpected dimension counts: d0={dim0} d1={dim1} d2={dim2} d3={dim3}");
        }
    }
}
