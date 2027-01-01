#pragma warning disable G3EXP006
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Linq;
using System.Threading;
using g3;
using gs;
using Xunit;
using Xunit.Abstractions;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Tests for <see cref="TerrainTilePyramid"/> (experimental G3EXP006): error guarantee, E2 + synchronous seam rescue,
    /// per-seam common-bottom manifold walls, float32 UTM precision, determinism, reuse, cancellation, and validation.
    /// </summary>
    public class TerrainTilePyramidTests
    {
        readonly ITestOutputHelper _output;

        public TerrainTilePyramidTests(ITestOutputHelper output)
        {
            _output = output;
        }

        static HeightGrid CopySubGrid(HeightGrid g, int ci0, int cj0, int ci1, int cj1)
        {
            int nx = ci1 - ci0 + 1, ny = cj1 - cj0 + 1;
            var z = new double[nx * ny];
            for (int j = 0; j < ny; ++j)
                Array.Copy(g.Z, ci0 + g.NX * (cj0 + j), z, nx * j, nx);
            return new HeightGrid(z, nx, ny, g.X0 + ci0 * g.CellSize, g.Y0 + cj0 * g.CellSize, g.CellSize);
        }

        static bool CellOk(HeightGrid g, int ci, int cj)
        {
            if (ci < 0 || cj < 0 || ci >= g.NX - 1 || cj >= g.NY - 1) return false;
            return HeightGrid.IsData(g[ci, cj]) && HeightGrid.IsData(g[ci + 1, cj]) &&
                   HeightGrid.IsData(g[ci, cj + 1]) && HeightGrid.IsData(g[ci + 1, cj + 1]);
        }

        static TerrainTilePyramid Run(HeightGrid g, int tileSize, int levels, double eps, bool wallLocked = true)
        {
            var p = new TerrainTilePyramid {
                Grid = g,
                TileSize = tileSize,
                LevelCount = levels,
                HeightError = eps,
                UseWallLockedPrepass = wallLocked
            };
            Assert.True(p.Compute(), p.Status + ": " + p.Message);
            Assert.Equal(TerrainTilePyramidStatus.Ok, p.Status);
            return p;
        }

        static void AssertValidTileSurfaceAndWalls(TerrainTilePyramid p, HeightGrid g)
        {
            for (int l = 0; l < p.LevelCount; ++l) {
                double eps = p.LevelErrors[l];
                for (int ty = 0; ty < p.TilesY; ++ty) {
                    for (int tx = 0; tx < p.TilesX; ++tx) {
                        TerrainTile t = p.GetTile(tx, ty, l);
                        Assert.NotNull(t);
                        Assert.Equal(tx, t.TileX);
                        Assert.Equal(ty, t.TileY);
                        Assert.Equal(l, t.Level);
                        Assert.Equal(eps, t.GuaranteedError);
                        if (!t.HasData) {
                            Assert.Equal(0, t.SurfaceMesh.TriangleCount);
                            Assert.Equal(0, t.MeshWithWalls.TriangleCount);
                            continue;
                        }

                        // Finite vertices and exact surface error bound via independent ErrorOfTin path.
                        foreach (int vid in t.SurfaceMesh.VertexIndices())
                            Assert.True(t.SurfaceMesh.GetVertex(vid).IsFinite);
                        foreach (int vid in t.MeshWithWalls.VertexIndices())
                            Assert.True(t.MeshWithWalls.GetVertex(vid).IsFinite);

                        // Surface mesh must be height field (CCW from above, positive area) and strictly 2-manifold.
                        Assert.True(t.SurfaceMesh.CheckValidity(false, FailMode.ReturnOnly),
                            $"SurfaceMesh invalid at ({tx},{ty}) L{l}");
                        foreach (int tid in t.SurfaceMesh.TriangleIndices()) {
                            Assert.True(t.SurfaceMesh.GetTriArea(tid) > 0, $"Zero-area tri at ({tx},{ty}) L{l}");
                            Assert.True(t.SurfaceMesh.GetTriNormal(tid).z > 0, $"Inverted tri at ({tx},{ty}) L{l}");
                        }

                        HeightGrid sub = CopySubGrid(g, t.CellX0, t.CellY0, t.CellX1, t.CellY1);
                        TerrainGridTin.ErrorOfTin(sub, t.SurfaceMesh, out double nodeErr, out double surfErr);
                        Assert.True(surfErr <= eps, $"Tile ({tx},{ty}) L{l}: checked surfErr={surfErr} > eps={eps}");
                        Assert.True(t.SurfaceError <= eps, $"Tile ({tx},{ty}) L{l}: reported SurfaceError={t.SurfaceError} > eps={eps}");
                        Assert.True(nodeErr <= surfErr + 1e-12);
                        Assert.True(surfErr <= t.SurfaceError + 1e-9);

                        // MeshWithWalls must be strictly 2-manifold, finite, consistently oriented, with positive-area triangles.
                        Assert.True(t.MeshWithWalls.CheckValidity(false, FailMode.ReturnOnly),
                            $"MeshWithWalls invalid at ({tx},{ty}) L{l}");
                        foreach (int eid in t.MeshWithWalls.EdgeIndices()) {
                            Index2i et = t.MeshWithWalls.GetEdgeT(eid);
                            int tc = (et.a != DMesh3.InvalidID ? 1 : 0) + (et.b != DMesh3.InvalidID ? 1 : 0);
                            Assert.True(tc == 1 || tc == 2, $"Non-manifold edge {eid} (count={tc}) at ({tx},{ty}) L{l}");
                        }
                        foreach (int tid in t.MeshWithWalls.TriangleIndices())
                            Assert.True(t.MeshWithWalls.GetTriArea(tid) > 0, $"Zero-area wall/surf tri at ({tx},{ty}) L{l}");
                    }
                }
            }
        }

        // Minimal exact directed edge key using raw IEEE-754 double bit patterns.
        readonly struct ExactPt : IEquatable<ExactPt>
        {
            public readonly long X, Y, Z;
            public ExactPt(Vector3d v)
            {
                X = BitConverter.DoubleToInt64Bits(v.x == 0 ? 0.0 : v.x);
                Y = BitConverter.DoubleToInt64Bits(v.y == 0 ? 0.0 : v.y);
                Z = BitConverter.DoubleToInt64Bits(v.z == 0 ? 0.0 : v.z);
            }
            public bool Equals(ExactPt o) => X == o.X && Y == o.Y && Z == o.Z;
            public override bool Equals(object obj) => obj is ExactPt o && Equals(o);
            public override int GetHashCode()
            {
                unchecked {
                    int h = X.GetHashCode();
                    h = h * 31 + Y.GetHashCode();
                    h = h * 31 + Z.GetHashCode();
                    return h;
                }
            }
        }

        readonly struct ExactDirEdge : IEquatable<ExactDirEdge>
        {
            public readonly ExactPt A, B;
            public ExactDirEdge(Vector3d a, Vector3d b) { A = new ExactPt(a); B = new ExactPt(b); }
            public bool Equals(ExactDirEdge o) => A.Equals(o.A) && B.Equals(o.B);
            public override bool Equals(object obj) => obj is ExactDirEdge o && Equals(o);
            public override int GetHashCode()
            {
                unchecked { return A.GetHashCode() * 397 ^ B.GetHashCode(); }
            }
        }

        static List<(Vector3d a, Vector3d b)> ExtractSharedBoundaryEdges(
            HeightGrid g, DMesh3 surf, bool isVert, int fixedIdx, double seamCoord, double s0, double s1)
        {
            double tol = 8.0 * 1.1102230246251565e-16 * (Math.Abs(seamCoord) + Math.Max(g.NX, g.NY) * g.CellSize) + 1e-12 * g.CellSize;
            double org = isVert ? g.Y0 : g.X0;
            var res = new List<(Vector3d, Vector3d)>();
            foreach (int eid in surf.EdgeIndices()) {
                if (!surf.IsBoundaryEdge(eid)) continue;
                Index2i ev = surf.GetEdgeV(eid);
                Vector3d pa = surf.GetVertex(ev.a), pb = surf.GetVertex(ev.b);
                double ca = isVert ? pa.x : pa.y, cb = isVert ? pb.x : pb.y;
                if (Math.Abs(ca - seamCoord) > tol || Math.Abs(cb - seamCoord) > tol) continue;
                double sa = isVert ? pa.y : pa.x, sb = isVert ? pb.y : pb.x;
                if (Math.Max(sa, sb) < s0 - tol || Math.Min(sa, sb) > s1 + tol) continue;

                int ia = (int)Math.Round((sa - org) / g.CellSize);
                int ib = (int)Math.Round((sb - org) / g.CellSize);
                int lo = Math.Min(ia, ib), hi = Math.Max(ia, ib);
                bool both = false;
                for (int k = lo; k < hi; ++k)
                    if ((isVert ? (CellOk(g, fixedIdx - 1, k) && CellOk(g, fixedIdx, k)) : (CellOk(g, k, fixedIdx - 1) && CellOk(g, k, fixedIdx)))) { both = true; break; }
                if (!both) continue;

                int tid = surf.GetEdgeT(eid).a;
                Index3i tr = surf.GetTriangle(tid);
                int a = ev.a, b = ev.b;
                bool fwd = (tr.a == a && tr.b == b) || (tr.b == a && tr.c == b) || (tr.c == a && tr.a == b);
                if (!fwd) { int tmp = a; a = b; b = tmp; }
                res.Add((surf.GetVertex(a), surf.GetVertex(b)));
            }
            return res;
        }

        static string CheckSameLevelSeams(TerrainTilePyramid p, HeightGrid g)
        {
            for (int l = 0; l < p.LevelCount; ++l) {
                for (int ty = 0; ty < p.TilesY; ++ty) {
                    for (int tx = 0; tx < p.TilesX; ++tx) {
                        TerrainTile a = p.GetTile(tx, ty, l);
                        if (!a.HasData) continue;
                        double y0 = g.Y0 + a.CellY0 * g.CellSize, y1 = g.Y0 + a.CellY1 * g.CellSize;
                        double x0 = g.X0 + a.CellX0 * g.CellSize, x1 = g.X0 + a.CellX1 * g.CellSize;
                        if (tx + 1 < p.TilesX) {
                            TerrainTile b = p.GetTile(tx + 1, ty, l);
                            if (b.HasData) {
                                var ea = ExtractSharedBoundaryEdges(g, a.SurfaceMesh, true, a.CellX1, x1, y0, y1);
                                var eb = ExtractSharedBoundaryEdges(g, b.SurfaceMesh, true, b.CellX0, x1, y0, y1);
                                var setB = new Dictionary<ExactDirEdge, int>();
                                foreach (var e in eb) {
                                    var k = new ExactDirEdge(e.a, e.b);
                                    setB[k] = setB.TryGetValue(k, out int c) ? c + 1 : 1;
                                }
                                foreach (var e in ea) {
                                    var rev = new ExactDirEdge(e.b, e.a);
                                    if (!setB.TryGetValue(rev, out int c) || c <= 0)
                                        return $"V({tx + 1},{ty}) L{l} mismatch on {e.a}->{e.b}";
                                    if (c == 1) setB.Remove(rev); else setB[rev] = c - 1;
                                }
                                if (setB.Count > 0)
                                    return $"V({tx + 1},{ty}) L{l} extra edges on east tile ({setB.Count})";
                            }
                        }
                        if (ty + 1 < p.TilesY) {
                            TerrainTile b = p.GetTile(tx, ty + 1, l);
                            if (b.HasData) {
                                var ea = ExtractSharedBoundaryEdges(g, a.SurfaceMesh, false, a.CellY1, y1, x0, x1);
                                var eb = ExtractSharedBoundaryEdges(g, b.SurfaceMesh, false, b.CellY0, y1, x0, x1);
                                var setB = new Dictionary<ExactDirEdge, int>();
                                foreach (var e in eb) {
                                    var k = new ExactDirEdge(e.a, e.b);
                                    setB[k] = setB.TryGetValue(k, out int c) ? c + 1 : 1;
                                }
                                foreach (var e in ea) {
                                    var rev = new ExactDirEdge(e.b, e.a);
                                    if (!setB.TryGetValue(rev, out int c) || c <= 0)
                                        return $"H({tx},{ty + 1}) L{l} mismatch on {e.a}->{e.b}";
                                    if (c == 1) setB.Remove(rev); else setB[rev] = c - 1;
                                }
                                if (setB.Count > 0)
                                    return $"H({tx},{ty + 1}) L{l} extra edges on north tile ({setB.Count})";
                            }
                        }
                    }
                }
            }
            return null;
        }

        static double MaxFloat32ReconstructedGap(TerrainTilePyramid p, HeightGrid g)
        {
            double worst = 0.0;
            Vector3d RoundTrip(Vector3d v, Vector3d origin)
            {
                float fx = (float)(v.x - origin.x);
                float fy = (float)(v.y - origin.y);
                float fz = (float)(v.z - origin.z);
                return new Vector3d(origin.x + fx, origin.y + fy, origin.z + fz);
            }
            for (int l = 0; l < p.LevelCount; ++l) {
                for (int ty = 0; ty < p.TilesY; ++ty) {
                    for (int tx = 0; tx < p.TilesX; ++tx) {
                        TerrainTile a = p.GetTile(tx, ty, l);
                        if (!a.HasData) continue;
                        double x1 = g.X0 + a.CellX1 * g.CellSize, y0 = g.Y0 + a.CellY0 * g.CellSize, y1 = g.Y0 + a.CellY1 * g.CellSize;
                        double x0 = g.X0 + a.CellX0 * g.CellSize;
                        if (tx + 1 < p.TilesX && p.GetTile(tx + 1, ty, l).HasData) {
                            TerrainTile b = p.GetTile(tx + 1, ty, l);
                            var ea = ExtractSharedBoundaryEdges(g, a.SurfaceMesh, true, a.CellX1, x1, y0, y1).Select(e => (RoundTrip(e.a, a.TileOrigin), RoundTrip(e.b, a.TileOrigin))).ToList();
                            var eb = ExtractSharedBoundaryEdges(g, b.SurfaceMesh, true, b.CellX0, x1, y0, y1).Select(e => (RoundTrip(e.a, b.TileOrigin), RoundTrip(e.b, b.TileOrigin))).ToList();
                            worst = Math.Max(worst, MaxVertexPairGap(ea, eb));
                        }
                        if (ty + 1 < p.TilesY && p.GetTile(tx, ty + 1, l).HasData) {
                            TerrainTile b = p.GetTile(tx, ty + 1, l);
                            var ea = ExtractSharedBoundaryEdges(g, a.SurfaceMesh, false, a.CellY1, y1, x0, x1).Select(e => (RoundTrip(e.a, a.TileOrigin), RoundTrip(e.b, a.TileOrigin))).ToList();
                            var eb = ExtractSharedBoundaryEdges(g, b.SurfaceMesh, false, b.CellY0, y1, x0, x1).Select(e => (RoundTrip(e.a, b.TileOrigin), RoundTrip(e.b, b.TileOrigin))).ToList();
                            worst = Math.Max(worst, MaxVertexPairGap(ea, eb));
                        }
                    }
                }
            }
            return worst;
        }

        static double MaxVertexPairGap(List<(Vector3d a, Vector3d b)> ea, List<(Vector3d a, Vector3d b)> eb)
        {
            if (ea.Count != eb.Count) return double.PositiveInfinity;
            var ptsA = ea.SelectMany(e => new[] { e.a, e.b }).OrderBy(p => p.x).ThenBy(p => p.y).ThenBy(p => p.z).ToList();
            var ptsB = eb.SelectMany(e => new[] { e.a, e.b }).OrderBy(p => p.x).ThenBy(p => p.y).ThenBy(p => p.z).ToList();
            double worst = 0.0;
            for (int i = 0; i < ptsA.Count; ++i)
                worst = Math.Max(worst, ptsA[i].Distance(ptsB[i]));
            return worst;
        }

        static void AssertCrossLevelWallsCoverAllPairs(TerrainTilePyramid p, HeightGrid g)
        {
            // Verify every shared interior wall vertex lies strictly below minZ(seam) across ALL levels,
            // and both sides have wall quads covering every shared boundary segment down to <= seamBottomZ.
            for (int l = 0; l < p.LevelCount; ++l) {
                for (int ty = 0; ty < p.TilesY; ++ty) {
                    for (int tx = 0; tx < p.TilesX; ++tx) {
                        TerrainTile t = p.GetTile(tx, ty, l);
                        if (!t.HasData) continue;
                        void CheckWallSide(bool isVert, int fixedIdx, double seamCoord, double s0, double s1, double expectedBotZ, Vector3d expectedNormal)
                        {
                            var segs = ExtractSharedBoundaryEdges(g, t.SurfaceMesh, isVert, fixedIdx, seamCoord, s0, s1);
                            if (segs.Count == 0) return;
                            Assert.False(double.IsNaN(expectedBotZ));
                            double tol = 8.0 * 1.1102230246251565e-16 * (Math.Abs(seamCoord) + Math.Max(g.NX, g.NY) * g.CellSize) + 1e-12 * g.CellSize;
                            int wallTriCount = 0;
                            foreach (int tid in t.MeshWithWalls.TriangleIndices()) {
                                Index3i tr = t.MeshWithWalls.GetTriangle(tid);
                                Vector3d a = t.MeshWithWalls.GetVertex(tr.a), b = t.MeshWithWalls.GetVertex(tr.b), c = t.MeshWithWalls.GetVertex(tr.c);
                                double ca = isVert ? a.x : a.y, cb = isVert ? b.x : b.y, cc = isVert ? c.x : c.y;
                                if (Math.Abs(ca - seamCoord) <= tol && Math.Abs(cb - seamCoord) <= tol && Math.Abs(cc - seamCoord) <= tol) {
                                    wallTriCount++;
                                    double zTop = Math.Max(a.z, Math.Max(b.z, c.z));
                                    double zBot = Math.Min(a.z, Math.Min(b.z, c.z));
                                    Assert.True(zTop > expectedBotZ, $"Wall tri at ({tx},{ty}) L{l} top {zTop} <= {expectedBotZ}");
                                    Assert.True(zBot <= expectedBotZ, $"Wall tri at ({tx},{ty}) L{l} bot {zBot} > {expectedBotZ}");
                                    // Every wall vertex strictly below the surface edge is a bottom vertex and must lie at <= expectedBotZ.
                                    int botCount = 0;
                                    foreach (Vector3d v in new[] { a, b, c }) {
                                        if (v.z <= expectedBotZ) botCount++;
                                        else Assert.True(v.z > expectedBotZ, $"Wall vertex above bottom expected");
                                    }
                                    Assert.True(botCount == 1 || botCount == 2, $"Wall tri at ({tx},{ty}) L{l} expected 1 or 2 bottom verts, got {botCount}");
                                    // Verify outward normal direction.
                                    Vector3d nrm = t.MeshWithWalls.GetTriNormal(tid);
                                    Assert.True(nrm.Dot(expectedNormal) > 0.999999, $"Wall normal {nrm} wrong direction (expected {expectedNormal}) at ({tx},{ty}) L{l}");
                                }
                            }
                            Assert.Equal(2 * segs.Count, wallTriCount);
                        }
                        void CheckNoWallOnOuterSide(bool isVert, double seamCoord)
                        {
                            double tol = 8.0 * 1.1102230246251565e-16 * (Math.Abs(seamCoord) + Math.Max(g.NX, g.NY) * g.CellSize) + 1e-12 * g.CellSize;
                            foreach (int tid in t.MeshWithWalls.TriangleIndices()) {
                                Index3i tr = t.MeshWithWalls.GetTriangle(tid);
                                Vector3d a = t.MeshWithWalls.GetVertex(tr.a), b = t.MeshWithWalls.GetVertex(tr.b), c = t.MeshWithWalls.GetVertex(tr.c);
                                double ca = isVert ? a.x : a.y, cb = isVert ? b.x : b.y, cc = isVert ? c.x : c.y;
                                Assert.False(Math.Abs(ca - seamCoord) <= tol && Math.Abs(cb - seamCoord) <= tol && Math.Abs(cc - seamCoord) <= tol,
                                    $"Unexpected wall tri on outer map border at ({tx},{ty}) L{l}");
                            }
                        }
                        double x0 = g.X0 + t.CellX0 * g.CellSize, x1 = g.X0 + t.CellX1 * g.CellSize;
                        double y0 = g.Y0 + t.CellY0 * g.CellSize, y1 = g.Y0 + t.CellY1 * g.CellSize;
                        if (tx > 0) CheckWallSide(true, t.CellX0, x0, y0, y1, p.SeamBottomV[tx, ty], new Vector3d(-1, 0, 0));
                        else CheckNoWallOnOuterSide(true, x0);
                        if (tx + 1 < p.TilesX) CheckWallSide(true, t.CellX1, x1, y0, y1, p.SeamBottomV[tx + 1, ty], new Vector3d(1, 0, 0));
                        else CheckNoWallOnOuterSide(true, x1);
                        if (ty > 0) CheckWallSide(false, t.CellY0, y0, x0, x1, p.SeamBottomH[tx, ty], new Vector3d(0, -1, 0));
                        else CheckNoWallOnOuterSide(false, y0);
                        if (ty + 1 < p.TilesY) CheckWallSide(false, t.CellY1, y1, x0, x1, p.SeamBottomH[tx, ty + 1], new Vector3d(0, 1, 0));
                        else CheckNoWallOnOuterSide(false, y1);
                        // Also confirm total triangle count equals surface triangles + sum of shared wall quads only (no stray coastline walls).
                        int sharedSegs =
                            (tx > 0 ? ExtractSharedBoundaryEdges(g, t.SurfaceMesh, true, t.CellX0, x0, y0, y1).Count : 0) +
                            (tx + 1 < p.TilesX ? ExtractSharedBoundaryEdges(g, t.SurfaceMesh, true, t.CellX1, x1, y0, y1).Count : 0) +
                            (ty > 0 ? ExtractSharedBoundaryEdges(g, t.SurfaceMesh, false, t.CellY0, y0, x0, x1).Count : 0) +
                            (ty + 1 < p.TilesY ? ExtractSharedBoundaryEdges(g, t.SurfaceMesh, false, t.CellY1, y1, x0, x1).Count : 0);
                        Assert.Equal(t.SurfaceMesh.TriangleCount + 2 * sharedSegs, t.MeshWithWalls.TriangleCount);
                    }
                }
            }
            // Confirm bottomZ is strictly below every valid shared-step seam node (ignoring unused orphan nodes and one-sided coastlines).
            for (int sy = 1; sy < p.TilesY; ++sy) {
                for (int tx = 0; tx < p.TilesX; ++tx) {
                    double bot = p.SeamBottomH[tx, sy];
                    if (double.IsNaN(bot)) continue;
                    int gy = sy * p.TileSize, gi0 = tx * p.TileSize, gi1 = Math.Min(gi0 + p.TileSize, g.NX - 1);
                    for (int i = gi0; i < gi1; ++i)
                        if (CellOk(g, i, gy - 1) && CellOk(g, i, gy)) {
                            Assert.True(bot < g[i, gy]);
                            Assert.True(bot < g[i + 1, gy]);
                        }
                }
            }
            for (int ty = 0; ty < p.TilesY; ++ty) {
                for (int sx = 1; sx < p.TilesX; ++sx) {
                    double bot = p.SeamBottomV[sx, ty];
                    if (double.IsNaN(bot)) continue;
                    int gx = sx * p.TileSize, gj0 = ty * p.TileSize, gj1 = Math.Min(gj0 + p.TileSize, g.NY - 1);
                    for (int j = gj0; j < gj1; ++j)
                        if (CellOk(g, gx - 1, j) && CellOk(g, gx, j)) {
                            Assert.True(bot < g[gx, j]);
                            Assert.True(bot < g[gx, j + 1]);
                        }
                }
            }
        }

        static ulong HashPyramid(TerrainTilePyramid p)
        {
            ulong h = 14695981039346656037UL;
            void Mix(long v)
            {
                unchecked { h = (h ^ (ulong)v) * 1099511628211UL; }
            }
            void MixD(double d) => Mix(BitConverter.DoubleToInt64Bits(d == 0 ? 0.0 : d));
            void HashMesh(DMesh3 m)
            {
                Mix(m.VertexCount);
                Mix(m.TriangleCount);
                foreach (int v in m.VertexIndices()) {
                    Vector3d pt = m.GetVertex(v);
                    Mix(v); MixD(pt.x); MixD(pt.y); MixD(pt.z);
                }
                foreach (int t in m.TriangleIndices()) {
                    Index3i tr = m.GetTriangle(t);
                    Mix(t); Mix(tr.a); Mix(tr.b); Mix(tr.c);
                }
            }
            MixD(p.SharedDatumZ);
            Mix(p.TotalRescuePasses);
            Mix(p.TotalRescuedSeams);
            Mix(p.TotalRescuedNodes);
            for (int sy = 1; sy < p.TilesY; ++sy)
                for (int tx = 0; tx < p.TilesX; ++tx)
                    MixD(p.SeamBottomH[tx, sy]);
            for (int ty = 0; ty < p.TilesY; ++ty)
                for (int sx = 1; sx < p.TilesX; ++sx)
                    MixD(p.SeamBottomV[sx, ty]);
            for (int l = 0; l < p.LevelCount; ++l)
                for (int ty = 0; ty < p.TilesY; ++ty)
                    for (int tx = 0; tx < p.TilesX; ++tx) {
                        TerrainTile t = p.GetTile(tx, ty, l);
                        Mix(tx); Mix(ty); Mix(l);
                        Mix(t.HasData ? 1 : 0);
                        MixD(t.TileOrigin.x); MixD(t.TileOrigin.y); MixD(t.TileOrigin.z);
                        MixD(t.SurfaceError); MixD(t.NodeError);
                        HashMesh(t.SurfaceMesh);
                        HashMesh(t.MeshWithWalls);
                    }
            return h;
        }

        static HeightGrid HillsAndCliffs(int nx, int ny, double x0 = 0, double y0 = 0, double cell = 1.0, bool withNoData = false)
        {
            var g = new HeightGrid(new double[nx * ny], nx, ny, x0, y0, cell);
            for (int j = 0; j < ny; ++j)
                for (int i = 0; i < nx; ++i) {
                    double r = Math.Sqrt((i - nx * 0.45) * (i - nx * 0.45) + (j - ny * 0.52) * (j - ny * 0.52));
                    double cliff = r < nx * 0.22 ? 3.5 : 0.0;
                    g[i, j] = 10.0 * Math.Sin(i * 0.11) * Math.Cos(j * 0.09) + 0.8 * Math.Sin(0.05 * i * j) + cliff;
                }
            if (withNoData) {
                for (int j = ny / 2 - 4; j <= ny / 2 + 4; ++j)
                    for (int i = nx / 2 - 6; i <= nx / 2 + 6; ++i)
                        if (i >= 0 && j >= 0 && i < nx && j < ny) g[i, j] = double.NaN;
                // Clear a full 17x17 corner block so tile (0,0) with TileSize=16 is completely empty (NoData).
                int hole = Math.Min(nx, ny) > 20 ? 17 : Math.Min(nx, ny) / 3;
                for (int j = 0; j < hole; ++j)
                    for (int i = 0; i < hole; ++i)
                        g[i, j] = double.NaN;
            }
            return g;
        }

        static HeightGrid Diag1CounterexampleGrid()
        {
            var rng = new Random(20261229);
            int n = 9;
            var g = new HeightGrid(new double[n * n], n, n, 0, 0, 1.0);
            for (int j = 0; j < n; ++j)
                for (int i = 0; i < n; ++i)
                    g[i, j] = rng.NextDouble() < 0.25 ? (rng.Next(2) == 0 ? 1.0 : -1.0) : 0.0;
            return g;
        }

        // ---- Known answers ----

        [Theory]
        [InlineData(0.0, 0.0, 0.0)]
        [InlineData(552000.5, 4182000.5, 125.0)]
        public void TiltedPlane_HasExactlyTwoSurfaceTrianglesPerTileAtEveryLevel(double x0, double y0, double z0)
        {
            int n = 33;
            var g = new HeightGrid(new double[n * n], n, n, x0, y0, 1.0);
            for (int j = 0; j < n; ++j)
                for (int i = 0; i < n; ++i)
                    g[i, j] = z0 + 0.125 * i - 0.0625 * j;

            TerrainTilePyramid p = Run(g, tileSize: 16, levels: 4, eps: 0.1);
            Assert.Equal(2, p.TilesX);
            Assert.Equal(2, p.TilesY);
            Assert.Equal(0, p.TotalRescuePasses);
            AssertValidTileSurfaceAndWalls(p, g);
            Assert.Null(CheckSameLevelSeams(p, g));
            AssertCrossLevelWallsCoverAllPairs(p, g);
            for (int l = 0; l < 4; ++l)
                for (int ty = 0; ty < 2; ++ty)
                    for (int tx = 0; tx < 2; ++tx) {
                        TerrainTile t = p.GetTile(tx, ty, l);
                        Assert.Equal(2, t.SurfaceMesh.TriangleCount);
                        Assert.True(t.SurfaceError < 1e-9);
                        // Interior corner tile has 2 shared edges (2*2=4 wall tris) -> 6 total tris.
                        Assert.Equal(6, t.MeshWithWalls.TriangleCount);
                    }
        }

        // ---- Stage 1 failure modes & adversarial grids ----

        [Fact]
        public void CliffBesideEdgeAndCornerSpike_StrictlyMeetSurfaceError()
        {
            int n = 33;
            var g = new HeightGrid(new double[n * n], n, n, 0, 0, 1.0);
            g[17, 8] = 100.0;   // cliff 1 cell beside vertical seam x=16
            g[15, 15] = 50.0;   // spike 1 cell diagonally from corner (16,16)
            g[17, 17] = -50.0;  // opposite spike across corner (16,16)

            TerrainTilePyramid p = Run(g, tileSize: 16, levels: 3, eps: 0.1);
            AssertValidTileSurfaceAndWalls(p, g);
            Assert.Null(CheckSameLevelSeams(p, g));
            AssertCrossLevelWallsCoverAllPairs(p, g);
        }

        [Fact]
        public void Stage1CounterexampleAndAdversarialSearch_AllConvergeWithinError()
        {
            // Exact DIAG 1 counterexample where vertex-only E2 gave 0.6667 > 0.6.
            HeightGrid c = Diag1CounterexampleGrid();
            TerrainTilePyramid pc = Run(c, tileSize: 4, levels: 3, eps: 0.15); // level 1 = 0.6
            AssertValidTileSurfaceAndWalls(pc, c);
            Assert.Null(CheckSameLevelSeams(pc, c));
            AssertCrossLevelWallsCoverAllPairs(pc, c);

            // 80 randomized 9x9 binary/ternary grids exercising flips, corners, and rescue cascades.
            var rng = new Random(1337);
            for (int trial = 0; trial < 80; ++trial) {
                int n = 9;
                var g = new HeightGrid(new double[n * n], n, n, 0, 0, 1.0);
                double pNonZero = 0.2 + 0.3 * (trial % 3);
                for (int j = 0; j < n; ++j)
                    for (int i = 0; i < n; ++i)
                        g[i, j] = rng.NextDouble() < pNonZero ? (rng.Next(2) == 0 ? 1.0 : -1.0) : 0.0;

                double eps0 = trial % 2 == 0 ? 0.15 : 0.1; // hits L1=0.6 or L1=0.4
                TerrainTilePyramid p = Run(g, tileSize: 4, levels: 2, eps: eps0);
                AssertValidTileSurfaceAndWalls(p, g);
                Assert.Null(CheckSameLevelSeams(p, g));
                AssertCrossLevelWallsCoverAllPairs(p, g);
            }
        }

        [Fact]
        public void HillsCliffsUnevenAndNoDataCrossingSeams_AllValidAndWatertight()
        {
            // Uneven dimensions (55 x 47 with TileSize=16 -> 4 x 3 tiles) with seam/corner-crossing NoData holes.
            HeightGrid g = HillsAndCliffs(55, 47, x0: 552000.5, y0: 4182000.5, cell: 1.0, withNoData: true);
            TerrainTilePyramid p = Run(g, tileSize: 16, levels: 4, eps: 0.1);
            Assert.Equal(4, p.TilesX);
            Assert.Equal(3, p.TilesY);
            AssertValidTileSurfaceAndWalls(p, g);
            Assert.Null(CheckSameLevelSeams(p, g));
            AssertCrossLevelWallsCoverAllPairs(p, g);
            Assert.Equal(0.0, MaxFloat32ReconstructedGap(p, g));

            // Confirm tile (0,0) is completely empty (NoData) and remainder tiles exist on East/North.
            Assert.False(p.GetTile(0, 0, 0).HasData);
            Assert.Equal(54, p.GetTile(3, 0, 0).CellX1);
            Assert.Equal(46, p.GetTile(0, 2, 0).CellY1);
        }

        [Fact]
        public void Diag1Counterexample_TriggersAndConvergesViaRescue()
        {
            // Force plain E2 (no wall-locked pre-pass) so Pass 0 hits NotConverged and exercises synchronous rescue.
            HeightGrid c = Diag1CounterexampleGrid();
            TerrainTilePyramid p = Run(c, tileSize: 4, levels: 3, eps: 0.15, wallLocked: false);
            Assert.True(p.TotalRescuePasses >= 1, "Expected plain E2 to trigger synchronous rescue on DIAG 1");
            Assert.True(p.TotalRescuedSeams >= 1);
            Assert.True(p.TotalRescuedNodes >= 1);
            AssertValidTileSurfaceAndWalls(p, c);
            Assert.Null(CheckSameLevelSeams(p, c));
            AssertCrossLevelWallsCoverAllPairs(p, c);
        }

        [Fact]
        public void SingleTileGrid_MatchesTerrainGridTinBitForBit()
        {
            HeightGrid g = HillsAndCliffs(33, 33, x0: 100, y0: 200, cell: 2.0);
            TerrainTilePyramid p = Run(g, tileSize: 64, levels: 2, eps: 0.25);
            Assert.Equal(1, p.TilesX);
            Assert.Equal(1, p.TilesY);
            AssertValidTileSurfaceAndWalls(p, g);

            var refTin = new TerrainGridTin { Grid = g, Epsilon = 0.25 };
            Assert.True(refTin.Compute());
            TerrainTile t0 = p.GetTile(0, 0, 0);
            Assert.Equal(refTin.Result.VertexCount, t0.SurfaceMesh.VertexCount);
            Assert.Equal(refTin.Result.TriangleCount, t0.SurfaceMesh.TriangleCount);
            Assert.Equal(t0.SurfaceMesh.TriangleCount, t0.MeshWithWalls.TriangleCount);
            Assert.Equal(refTin.SurfaceError, t0.SurfaceError);
            Assert.Equal(refTin.NodeError, t0.NodeError);
            for (int v = 0; v < refTin.Result.MaxVertexID; ++v) {
                Assert.Equal(refTin.Result.IsVertex(v), t0.SurfaceMesh.IsVertex(v));
                if (refTin.Result.IsVertex(v))
                    Assert.Equal(refTin.Result.GetVertex(v), t0.SurfaceMesh.GetVertex(v));
            }
            for (int tr = 0; tr < refTin.Result.MaxTriangleID; ++tr) {
                Assert.Equal(refTin.Result.IsTriangle(tr), t0.SurfaceMesh.IsTriangle(tr));
                if (refTin.Result.IsTriangle(tr))
                    Assert.Equal(refTin.Result.GetTriangle(tr), t0.SurfaceMesh.GetTriangle(tr));
            }
        }

        [Fact]
        public void SeamBottomsVaryPerSeamAndCornersShareMinimum()
        {
            // Valley on south side (z~0), high plateau on north side (z~500): per-seam bottom stays tight on plateau.
            int n = 49;
            var g = new HeightGrid(new double[n * n], n, n, 0, 0, 1.0);
            for (int j = 0; j < n; ++j)
                for (int i = 0; i < n; ++i)
                    g[i, j] = j < 20 ? 0.0 : (j < 28 ? (j - 20) * 62.5 : 500.0);

            TerrainTilePyramid p = Run(g, tileSize: 16, levels: 2, eps: 0.5);
            AssertValidTileSurfaceAndWalls(p, g);
            AssertCrossLevelWallsCoverAllPairs(p, g);

            // North horizontal seam (sy=2, y=32) has minZ=500 -> bottom = 500 - 2*(0.5*4) = 496.
            // South horizontal seam (sy=1, y=16) has minZ=0 -> bottom = 0 - 4 = -4.
            Assert.Equal(496.0, p.SeamBottomH[1, 2]);
            Assert.Equal(-4.0, p.SeamBottomH[1, 1]);
            // Middle tile (1,1) north corner sits at 496, not dragged down to -4.
            TerrainTile topCenter = p.GetTile(1, 2, 0);
            Assert.True(topCenter.MeshWithWalls.CachedBounds.Min.z >= 495.999);
        }

        [Fact]
        public void PlantedCrackCanary_DetectedByExactAndFloat32Checkers()
        {
            HeightGrid g = HillsAndCliffs(33, 33);
            TerrainTilePyramid p = Run(g, tileSize: 16, levels: 2, eps: 0.25);
            Assert.Null(CheckSameLevelSeams(p, g));
            Assert.Equal(0.0, MaxFloat32ReconstructedGap(p, g));

            // Perturb one shared seam vertex on tile (0,0) east edge by 1e-4 m.
            TerrainTile t00 = p.GetTile(0, 0, 0);
            double xSeam = g.X0 + t00.CellX1 * g.CellSize;
            foreach (int vid in t00.SurfaceMesh.VertexIndices()) {
                Vector3d v = t00.SurfaceMesh.GetVertex(vid);
                if (Math.Abs(v.x - xSeam) < 1e-12 && v.y > g.Y0 && v.y < g.Y0 + t00.CellY1 * g.CellSize) {
                    t00.SurfaceMesh.SetVertex(vid, new Vector3d(v.x, v.y, v.z + 1e-4));
                    break;
                }
            }
            Assert.NotNull(CheckSameLevelSeams(p, g));
            Assert.True(MaxFloat32ReconstructedGap(p, g) >= 9e-5);
        }

        // ---- Invariance, Determinism, Reuse, Cancellation, Validation ----

        [Fact]
        public void NonDyadicCellSize_SharesBitIdenticalSeamCoordinates()
        {
            HeightGrid g = HillsAndCliffs(49, 49, x0: 565626.500269071, y0: 4909493.4995900635, cell: 0.3);
            TerrainTilePyramid p = Run(g, tileSize: 16, levels: 3, eps: 0.15);
            AssertValidTileSurfaceAndWalls(p, g);
            Assert.Null(CheckSameLevelSeams(p, g));
            AssertCrossLevelWallsCoverAllPairs(p, g);
        }

        [Fact]
        public void FrozenSeamHook_NeverSplitsLockedEdge_UntilAllowSeamSplit()
        {
            int n = 5;
            var g = new HeightGrid(new double[n * n], n, n, 0, 0, 1.0);
            g[2, 0] = 5.0; // bump on south seam midpoint (2,0) between frozen endpoints [0,4]

            var frozen = new TerrainGridTin {
                Grid = g,
                Epsilon = 0.1,
                SeamHook = new TerrainGridTinSeamHook {
                    GlobalX0 = 0, GlobalY0 = 0, GlobalNX = n, GlobalNY = n, OriginI = 0, OriginJ = 0,
                    FrozenSouth = new[] { 0, 4 },
                    AllowSeamSplit = false
                }
            };
            Assert.False(frozen.Compute());
            Assert.Equal(TerrainGridTinStatus.NotConverged, frozen.Status);
            Assert.DoesNotContain(frozen.Result.Vertices(), v => Math.Abs(v.x - 2.0) < 1e-9 && Math.Abs(v.y) < 1e-9);

            var rescue = new TerrainGridTin {
                Grid = g,
                Epsilon = 0.1,
                SeamHook = new TerrainGridTinSeamHook {
                    GlobalX0 = 0, GlobalY0 = 0, GlobalNX = n, GlobalNY = n, OriginI = 0, OriginJ = 0,
                    FrozenSouth = new[] { 0, 4 },
                    AllowSeamSplit = true
                }
            };
            Assert.True(rescue.Compute());
            Assert.Equal(TerrainGridTinStatus.Ok, rescue.Status);
            Assert.Contains(rescue.Result.Vertices(), v => Math.Abs(v.x - 2.0) < 1e-9 && Math.Abs(v.y) < 1e-9);
        }

        [Fact]
        public void Float32UtmSeamGap_IsZero_AndMatchesLocalTranslation()
        {
            HeightGrid local = HillsAndCliffs(49, 49, x0: 0, y0: 0, cell: 1.0);
            HeightGrid utm = HillsAndCliffs(49, 49, x0: 565626.500269071, y0: 4909493.4995900635, cell: 1.0);

            TerrainTilePyramid pLocal = Run(local, tileSize: 16, levels: 3, eps: 0.1);
            TerrainTilePyramid pUtm = Run(utm, tileSize: 16, levels: 3, eps: 0.1);

            Assert.Equal(0.0, MaxFloat32ReconstructedGap(pUtm, utm));
            double ulp = 4.0 * 1.1102230246251565e-16 * Math.Max(Math.Abs(utm.X0), Math.Abs(utm.Y0));
            for (int l = 0; l < 3; ++l)
                for (int ty = 0; ty < pLocal.TilesY; ++ty)
                    for (int tx = 0; tx < pLocal.TilesX; ++tx) {
                        TerrainTile a = pLocal.GetTile(tx, ty, l);
                        TerrainTile b = pUtm.GetTile(tx, ty, l);
                        Assert.Equal(a.SurfaceMesh.VertexCount, b.SurfaceMesh.VertexCount);
                        Assert.Equal(a.SurfaceMesh.TriangleCount, b.SurfaceMesh.TriangleCount);
                        Assert.Equal(a.MeshWithWalls.TriangleCount, b.MeshWithWalls.TriangleCount);
                        Assert.True(Math.Abs(b.TileOrigin.x - (a.TileOrigin.x + utm.X0)) <= ulp);
                        Assert.True(Math.Abs(b.TileOrigin.y - (a.TileOrigin.y + utm.Y0)) <= ulp);
                        Assert.Equal(a.TileOrigin.z, b.TileOrigin.z);
                        Assert.True(b.SurfaceError <= b.GuaranteedError);
                        Assert.True(Math.Abs(b.SurfaceError - a.SurfaceError) <= 1e-6);
                        foreach (int vid in a.SurfaceMesh.VertexIndices()) {
                            Vector3d pa = a.SurfaceMesh.GetVertex(vid), pb = b.SurfaceMesh.GetVertex(vid);
                            Assert.True(Math.Abs(pb.x - (pa.x + utm.X0)) <= ulp);
                            Assert.True(Math.Abs(pb.y - (pa.y + utm.Y0)) <= ulp);
                            Assert.Equal(pa.z, pb.z);
                        }
                    }
        }

        [Fact]
        public void Invariance_Pow2ScaleIsBitIdentical_AndUtmTranslationMatches()
        {
            HeightGrid g1 = HillsAndCliffs(33, 33, x0: 0, y0: 0, cell: 1.0);
            TerrainTilePyramid p1 = Run(g1, tileSize: 16, levels: 3, eps: 0.2);

            foreach (Similarity s in new[] { Similarity.Pow2Small, Similarity.Pow2Large }) {
                var z = g1.Z.Select(v => s.Scale * v).ToArray();
                var gs = new HeightGrid(z, g1.NX, g1.NY, 0, 0, s.Scale * g1.CellSize);
                TerrainTilePyramid ps = Run(gs, tileSize: 16, levels: 3, eps: 0.2 * s.Scale);
                for (int l = 0; l < 3; ++l)
                    for (int ty = 0; ty < p1.TilesY; ++ty)
                        for (int tx = 0; tx < p1.TilesX; ++tx) {
                            TerrainTile a = p1.GetTile(tx, ty, l), b = ps.GetTile(tx, ty, l);
                            Assert.Equal(a.SurfaceMesh.VertexCount, b.SurfaceMesh.VertexCount);
                            Assert.Equal(a.SurfaceMesh.TriangleCount, b.SurfaceMesh.TriangleCount);
                            Assert.Equal(a.MeshWithWalls.VertexCount, b.MeshWithWalls.VertexCount);
                            Assert.Equal(a.MeshWithWalls.TriangleCount, b.MeshWithWalls.TriangleCount);
                            foreach (int vid in a.MeshWithWalls.VertexIndices()) {
                                Vector3d pa = a.MeshWithWalls.GetVertex(vid), pb = b.MeshWithWalls.GetVertex(vid);
                                Assert.Equal(s.Scale * pa.x, pb.x);
                                Assert.Equal(s.Scale * pa.y, pb.y);
                                Assert.Equal(s.Scale * pa.z, pb.z);
                            }
                        }
            }

            // Non-zero origin scaled by 2^k keeps vertices and triangles bit-identical away from the margin floor.
            HeightGrid gz1 = HillsAndCliffs(33, 33, x0: 100.0, y0: 200.0, cell: 1.0);
            TerrainTilePyramid pz1 = Run(gz1, tileSize: 16, levels: 3, eps: 0.2);
            foreach (double s in new[] { 1.0 / 1024.0, 1024.0 }) {
                var gzs = new HeightGrid(gz1.Z.Select(v => v * s).ToArray(), gz1.NX, gz1.NY, gz1.X0 * s, gz1.Y0 * s, gz1.CellSize * s);
                TerrainTilePyramid pzs = Run(gzs, tileSize: 16, levels: 3, eps: 0.2 * s);
                for (int l = 0; l < 3; ++l)
                    for (int ty = 0; ty < pz1.TilesY; ++ty)
                        for (int tx = 0; tx < pz1.TilesX; ++tx) {
                            TerrainTile a = pz1.GetTile(tx, ty, l), b = pzs.GetTile(tx, ty, l);
                            Assert.Equal(a.MeshWithWalls.VertexCount, b.MeshWithWalls.VertexCount);
                            Assert.Equal(a.MeshWithWalls.TriangleCount, b.MeshWithWalls.TriangleCount);
                            foreach (int vid in a.MeshWithWalls.VertexIndices()) {
                                Vector3d pa = a.MeshWithWalls.GetVertex(vid), pb = b.MeshWithWalls.GetVertex(vid);
                                Assert.Equal(s * pa.x, pb.x);
                                Assert.Equal(s * pa.y, pb.y);
                                Assert.Equal(s * pa.z, pb.z);
                            }
                        }
            }
        }

        [Fact]
        public void Determinism_ParallelMatchesSerialAndReversedOrder()
        {
            HeightGrid g = HillsAndCliffs(49, 49, x0: 1000, y0: 2000, cell: 1.0, withNoData: true);
            ulong hPar1 = HashPyramid(Run(g, tileSize: 16, levels: 3, eps: 0.15));
            ulong hPar2 = HashPyramid(Run(g, tileSize: 16, levels: 3, eps: 0.15));

            bool prevSerial = gParallel.SerialOnThisThread;
            int prevOrder = gParallel.SerialOrderOnThisThread;
            ulong hSer, hRev, hShuf;
            try {
                gParallel.SerialOnThisThread = true;
                gParallel.SerialOrderOnThisThread = 0;
                hSer = HashPyramid(Run(g, tileSize: 16, levels: 3, eps: 0.15));
                gParallel.SerialOrderOnThisThread = -1;
                hRev = HashPyramid(Run(g, tileSize: 16, levels: 3, eps: 0.15));
                gParallel.SerialOrderOnThisThread = 42;
                hShuf = HashPyramid(Run(g, tileSize: 16, levels: 3, eps: 0.15));
            } finally {
                gParallel.SerialOnThisThread = prevSerial;
                gParallel.SerialOrderOnThisThread = prevOrder;
            }

            Assert.Equal(hPar1, hPar2);
            Assert.Equal(hPar1, hSer);
            Assert.Equal(hPar1, hRev);
            Assert.Equal(hPar1, hShuf);
        }

        [Fact]
        public void Determinism_RescuePath_ParallelMatchesSerialAndReversedOrder()
        {
            // Verify determinism when synchronous seam rescue actually executes (multi-pass rescue).
            bool prevSerial = gParallel.SerialOnThisThread;
            int prevOrder = gParallel.SerialOrderOnThisThread;
            HeightGrid gr = MakeRoughTerrain(65, 65, 7);
            TerrainTilePyramid prPar1 = Run(gr, tileSize: 16, levels: 3, eps: 0.15, wallLocked: false);
            Assert.True(prPar1.TotalRescuePasses >= 1);
            ulong hrPar1 = HashPyramid(prPar1);
            ulong hrPar2 = HashPyramid(Run(gr, tileSize: 16, levels: 3, eps: 0.15, wallLocked: false));
            ulong hrSer, hrRev, hrShuf;
            try {
                gParallel.SerialOnThisThread = true;
                gParallel.SerialOrderOnThisThread = 0;
                hrSer = HashPyramid(Run(gr, tileSize: 16, levels: 3, eps: 0.15, wallLocked: false));
                gParallel.SerialOrderOnThisThread = -1;
                hrRev = HashPyramid(Run(gr, tileSize: 16, levels: 3, eps: 0.15, wallLocked: false));
                gParallel.SerialOrderOnThisThread = 42;
                hrShuf = HashPyramid(Run(gr, tileSize: 16, levels: 3, eps: 0.15, wallLocked: false));
            } finally {
                gParallel.SerialOnThisThread = prevSerial;
                gParallel.SerialOrderOnThisThread = prevOrder;
            }
            Assert.Equal(hrPar1, hrPar2);
            Assert.Equal(hrPar1, hrSer);
            Assert.Equal(hrPar1, hrRev);
            Assert.Equal(hrPar1, hrShuf);
        }

        [Fact]
        public void ReuseAndValidationAndCancellation()
        {
            var p = new TerrainTilePyramid();
            Assert.False(p.Compute());
            Assert.Equal(TerrainTilePyramidStatus.InvalidInput, p.Status);
            Assert.Null(p.GetTile(0, 0, 0));

            p.Grid = HillsAndCliffs(17, 17);
            p.TileSize = 1;
            Assert.False(p.Compute());
            Assert.Equal(TerrainTilePyramidStatus.InvalidInput, p.Status);

            p.TileSize = 8;
            p.LevelCount = 0;
            Assert.False(p.Compute());
            Assert.Equal(TerrainTilePyramidStatus.InvalidInput, p.Status);

            p.LevelCount = 2;
            p.HeightError = 0;
            Assert.False(p.Compute());
            Assert.Equal(TerrainTilePyramidStatus.InvalidInput, p.Status);

            p.HeightError = 1e308;
            Assert.False(p.Compute());
            Assert.Equal(TerrainTilePyramidStatus.InvalidInput, p.Status);

            var allNaN = new HeightGrid(Enumerable.Repeat(double.NaN, 25).ToArray(), 5, 5, 0, 0, 1.0);
            p.Grid = allNaN;
            p.HeightError = 0.1;
            Assert.False(p.Compute());
            Assert.Equal(TerrainTilePyramidStatus.NoData, p.Status);

            // Reuse same instance on two different valid grids and verify clean state reset.
            p.Grid = HillsAndCliffs(33, 33);
            p.TileSize = 16;
            p.LevelCount = 3;
            p.HeightError = 0.2;
            Assert.True(p.Compute());
            Assert.Equal(2, p.TilesX);
            Assert.Equal(3, p.LevelErrors.Count);
            Assert.Equal(new[] { 0.2, 0.8, 3.2 }, p.LevelErrors);
            Assert.Throws<ArgumentOutOfRangeException>(() => p.GetTile(2, 0, 0));
            Assert.Throws<ArgumentOutOfRangeException>(() => p.GetTile(0, 0, 3));

            p.Grid = HillsAndCliffs(17, 17);
            p.TileSize = 8;
            p.LevelCount = 2;
            p.HeightError = 0.5;
            Assert.True(p.Compute());
            Assert.Equal(2, p.TilesX);
            Assert.Equal(new[] { 0.5, 2.0 }, p.LevelErrors);

            // Cancellation (thread-safe callback) followed by clean reuse.
            int calls = 0;
            p.CancelF = () => Interlocked.Increment(ref calls) >= 2;
            Assert.False(p.Compute());
            Assert.Equal(TerrainTilePyramidStatus.Cancelled, p.Status);
            Assert.Null(p.GetTile(0, 0, 0));

            p.CancelF = () => false;
            Assert.True(p.Compute());
            Assert.Equal(TerrainTilePyramidStatus.Ok, p.Status);
            Assert.NotNull(p.GetTile(0, 0, 0));

            // Step 3 (wall build) also polls CancelF: on a 1-level 2x2 tilted plane (1 round per seam/tile),
            // Steps 1-2 poll 18 times (1 + 4*2 + 1 + 4*2) and Step 3 adds 4 polls (22 total).
            bool prevSerial = gParallel.SerialOnThisThread;
            try {
                gParallel.SerialOnThisThread = true;
                int n = 33;
                var gp = new HeightGrid(new double[n * n], n, n, 0, 0, 1.0);
                for (int j = 0; j < n; ++j)
                    for (int i = 0; i < n; ++i)
                        gp[i, j] = 0.125 * i - 0.0625 * j;
                int totalPolls = 0;
                p.Grid = gp;
                p.TileSize = 16;
                p.LevelCount = 1;
                p.HeightError = 0.1;
                p.CancelF = () => { Interlocked.Increment(ref totalPolls); return false; };
                Assert.True(p.Compute());
                Assert.Equal(22, totalPolls);
                int polls = 0;
                p.CancelF = () => Interlocked.Increment(ref polls) >= 20;
                Assert.False(p.Compute());
                Assert.Equal(TerrainTilePyramidStatus.Cancelled, p.Status);
            } finally {
                gParallel.SerialOnThisThread = prevSerial;
            }
        }

        [Fact]
        public void ExtremeCoordinatesAndOverflow_RejectedCleanly()
        {
            var g = HillsAndCliffs(17, 17);
            var p = new TerrainTilePyramid { Grid = g, TileSize = 8, LevelCount = 1, HeightError = 1e308 };
            Assert.False(p.Compute());
            Assert.Equal(TerrainTilePyramidStatus.InvalidInput, p.Status);

            var gLow = new HeightGrid(new double[25], 5, 5, 0, 0, 1.0);
            for (int k = 0; k < gLow.Z.Length; ++k) gLow.Z[k] = -1e308;
            p.Grid = gLow; p.TileSize = 2; p.LevelCount = 2; p.HeightError = 1e307;
            Assert.False(p.Compute());
            Assert.Equal(TerrainTilePyramidStatus.InvalidInput, p.Status);

            var gHigh = new HeightGrid(new double[25], 5, 5, 0, 0, 1.0);
            for (int k = 0; k < gHigh.Z.Length; ++k) gHigh.Z[k] = 1e308;
            p.Grid = gHigh; p.HeightError = 1e295; p.LevelCount = 1;
            Assert.True(p.Compute(), p.Status + ": " + p.Message);
            Assert.Equal(1e308, p.SharedDatumZ);

            // WorldRoundingMargin overflow / NaN cases (flat far from origin; tiny CellSize with step).
            var gFar = new HeightGrid(new double[25], 5, 5, 1e180, 0, 1.0);
            p.Grid = gFar; p.TileSize = 2; p.LevelCount = 1; p.HeightError = 0.1;
            Assert.False(p.Compute());
            Assert.Equal(TerrainTilePyramidStatus.InvalidInput, p.Status);

            var gTiny = new HeightGrid(new double[25], 5, 5, 0, 0, 1e-320);
            gTiny[1, 0] = 1.0;
            p.Grid = gTiny;
            Assert.False(p.Compute());
            Assert.Equal(TerrainTilePyramidStatus.InvalidInput, p.Status);

            // Invalid CellSize / origin (mutated via field / initializer to bypass HeightGrid constructor check)
            foreach (double badCell in new[] { 0.0, -1.0, double.NaN, double.PositiveInfinity }) {
                p.Grid = new HeightGrid { Z = new double[25], NX = 5, NY = 5, CellSize = badCell };
                Assert.False(p.Compute());
                Assert.Equal(TerrainTilePyramidStatus.InvalidInput, p.Status);
            }
            p.Grid = new HeightGrid { Z = new double[25], NX = 5, NY = 5, X0 = double.NaN, Y0 = 0, CellSize = 1.0 };
            Assert.False(p.Compute());
            Assert.Equal(TerrainTilePyramidStatus.InvalidInput, p.Status);

            // TerrainGridTin partial seam array must be rejected by EmitFrozenSide.
            var tinPartial = new TerrainGridTin {
                Grid = new HeightGrid(new double[25], 5, 5, 0, 0, 1.0),
                Epsilon = 0.1,
                SeamHook = new TerrainGridTinSeamHook {
                    GlobalX0 = 0, GlobalY0 = 0, GlobalNX = 5, GlobalNY = 5, OriginI = 0, OriginJ = 0,
                    FrozenSouth = new[] { 1, 3 }
                }
            };
            Assert.False(tinPartial.Compute());
            Assert.Equal(TerrainGridTinStatus.InvalidInput, tinPartial.Status);
        }

        [Fact]
        public void SmallTilesSingleLevelAndOneCellRemainder_AllValid()
        {
            TerrainTilePyramid p2 = Run(HillsAndCliffs(9, 9), tileSize: 2, levels: 2, eps: 0.2);
            Assert.Equal(4, p2.TilesX);
            AssertValidTileSurfaceAndWalls(p2, p2.Grid);
            Assert.Null(CheckSameLevelSeams(p2, p2.Grid));
            AssertCrossLevelWallsCoverAllPairs(p2, p2.Grid);

            TerrainTilePyramid pRem = Run(HillsAndCliffs(18, 18), tileSize: 16, levels: 1, eps: 0.15);
            Assert.Equal(2, pRem.TilesX);
            Assert.Equal(1, pRem.LevelCount);
            Assert.Equal(17, pRem.GetTile(1, 0, 0).CellX1);
            AssertValidTileSurfaceAndWalls(pRem, pRem.Grid);
            Assert.Null(CheckSameLevelSeams(pRem, pRem.Grid));
            AssertCrossLevelWallsCoverAllPairs(pRem, pRem.Grid);
        }

        [Fact]
        public void ScaleAndUtmSimilarity_RemainValidAndWatertight()
        {
            foreach (Similarity s in new[] { Similarity.Millimetre, Similarity.Kilometre, Similarity.Utm }) {
                HeightGrid baseG = HillsAndCliffs(33, 33, x0: 0, y0: 0, cell: 1.0);
                var z = baseG.Z.Select(v => s.Scale * v + s.Translation.z).ToArray();
                var gs = new HeightGrid(z, baseG.NX, baseG.NY, s.Translation.x, s.Translation.y, s.Scale * baseG.CellSize);
                TerrainTilePyramid ps = Run(gs, tileSize: 16, levels: 3, eps: 0.2 * s.Scale);
                AssertValidTileSurfaceAndWalls(ps, gs);
                Assert.Null(CheckSameLevelSeams(ps, gs));
                AssertCrossLevelWallsCoverAllPairs(ps, gs);
            }
            // Combined UTM + Millimetre cell size (ulp / cell ~ 1e-6 >> 1e-9).
            HeightGrid umBase = HillsAndCliffs(33, 33, x0: 0, y0: 0, cell: 1.0);
            var umZ = umBase.Z.Select(v => 1e-3 * v).ToArray();
            var umG = new HeightGrid(umZ, umBase.NX, umBase.NY, 632117.25, 5712043.5, 1e-3);
            TerrainTilePyramid pUm = Run(umG, tileSize: 16, levels: 2, eps: 2e-4);
            AssertValidTileSurfaceAndWalls(pUm, umG);
            Assert.Null(CheckSameLevelSeams(pUm, umG));
            AssertCrossLevelWallsCoverAllPairs(pUm, umG);
        }

        [Fact]
        public void NoDataCheckerboardAtSeam_IsEdgeManifoldAndWithinError()
        {
            int n = 17;
            var g = new HeightGrid(new double[n * n], n, n, 0, 0, 1.0);
            for (int j = 0; j < n; ++j)
                for (int i = 0; i < n; ++i)
                    g[i, j] = 0.2 * Math.Sin(i * 0.5) * Math.Cos(j * 0.5);
            // Diagonal checkerboard of NoData cells meeting right at seam x=8, node (8,8).
            g[7, 7] = double.NaN;
            g[9, 9] = double.NaN;
            TerrainTilePyramid p = Run(g, tileSize: 8, levels: 2, eps: 0.1);
            Assert.Null(CheckSameLevelSeams(p, g));
            AssertCrossLevelWallsCoverAllPairs(p, g);
            for (int l = 0; l < p.LevelCount; ++l)
                for (int ty = 0; ty < p.TilesY; ++ty)
                    for (int tx = 0; tx < p.TilesX; ++tx) {
                        TerrainTile t = p.GetTile(tx, ty, l);
                        if (!t.HasData) continue;
                        Assert.True(t.SurfaceMesh.CheckValidity(true, FailMode.ReturnOnly));
                        Assert.True(t.MeshWithWalls.CheckValidity(true, FailMode.ReturnOnly));
                        foreach (int eid in t.MeshWithWalls.EdgeIndices()) {
                            Index2i et = t.MeshWithWalls.GetEdgeT(eid);
                            int tc = (et.a != DMesh3.InvalidID ? 1 : 0) + (et.b != DMesh3.InvalidID ? 1 : 0);
                            Assert.True(tc == 1 || tc == 2);
                        }
                        HeightGrid sub = CopySubGrid(g, t.CellX0, t.CellY0, t.CellX1, t.CellY1);
                        TerrainGridTin.ErrorOfTin(sub, t.SurfaceMesh, out _, out double se);
                        Assert.True(se <= t.GuaranteedError);
                    }
        }

        [Fact]
        public void CenteredNegativeOriginNonDyadic_SmoothSine_ConvergesWithoutDrop()
        {
            // Smooth sine terrain spanning y = 0 with non-dyadic CellSize = 0.3 (repro for F1).
            double y0 = -500.9, cell = 0.3;
            int ts = 8, ny = 1681, nx = 17;
            var gSmooth = new HeightGrid(new double[nx * ny], nx, ny, -2.5, y0, cell);
            for (int j = 0; j < ny; ++j)
                for (int i = 0; i < nx; ++i)
                    gSmooth[i, j] = 10.0 * Math.Sin(i * 0.2) * Math.Cos(j * 0.2);
            TerrainTilePyramid pSmooth = Run(gSmooth, tileSize: ts, levels: 2, eps: 0.1);
            AssertValidTileSurfaceAndWalls(pSmooth, gSmooth);
            Assert.Null(CheckSameLevelSeams(pSmooth, gSmooth));
        }

        [Theory]
        [InlineData(-250.0, 0.1, 16)]
        [InlineData(-500.0, 0.1, 16)]
        [InlineData(-1000.0, 0.2, 16)]
        [InlineData(-500.0, 0.3, 8)]
        [InlineData(-1000.9, 0.3, 8)]
        public void CenteredNegativeOriginNonDyadic_CliffAtZeroCrossing_ConvergesWithoutDrop(double cy0, double cCell, int cTs)
        {
            int mid = (int)Math.Floor(-cy0 / cCell);
            int j0 = (mid / cTs) * cTs;
            int cny = j0 + cTs + 9;
            int cnx = 2 * cTs + 1;
            var g = new HeightGrid(new double[cnx * cny], cnx, cny, -cTs * cCell, cy0, cCell);
            for (int j = j0; j <= j0 + cTs && j < cny; ++j) {
                g[cTs, j] = (j % 2 == 0) ? 5.0 : 0.0;
                g[cTs - 1, j] = 2.5;
                g[cTs + 1, j] = -2.5;
            }
            TerrainTilePyramid p = Run(g, tileSize: cTs, levels: 2, eps: 0.1);
            AssertValidTileSurfaceAndWalls(p, g);
            Assert.Null(CheckSameLevelSeams(p, g));
            AssertCrossLevelWallsCoverAllPairs(p, g);
        }

        [Fact]
        public void OrphanNodesAndOneSidedCoastline_DoNotAffectDatumOrSeamBottoms()
        {
            // Unused orphan node on a shared seam surrounded by a 3x3 NaN moat must not pull SharedDatumZ or SeamBottomV.
            HeightGrid g = HillsAndCliffs(33, 33);
            for (int dj = -1; dj <= 1; ++dj)
                for (int di = -1; di <= 1; ++di)
                    if (di != 0 || dj != 0) g[16 + di, 8 + dj] = double.NaN;
            g[16, 8] = -1e6;
            TerrainTilePyramid p = Run(g, tileSize: 16, levels: 2, eps: 0.1);
            Assert.True(p.SharedDatumZ > -100.0 && p.SharedDatumZ < 100.0, $"Orphan polluted SharedDatumZ={p.SharedDatumZ}");
            Assert.True(p.SeamBottomV[1, 0] > -100.0, $"Orphan polluted SeamBottomV={p.SeamBottomV[1, 0]}");
            AssertCrossLevelWallsCoverAllPairs(p, g);

            // Extreme -1e308 orphan node must not cause overflow InvalidInput.
            g[16, 8] = -1e308;
            TerrainTilePyramid pExt = Run(g, tileSize: 16, levels: 2, eps: 1e307);
            Assert.Equal(TerrainTilePyramidStatus.Ok, pExt.Status);

            // One-sided coastline at -1e308 (neighbor tile completely NaN) emits zero walls and succeeds.
            var gCoast = new HeightGrid(new double[9 * 5], 9, 5, 0, 0, 1.0);
            for (int j = 0; j < 5; ++j)
                for (int i = 0; i < 9; ++i)
                    gCoast[i, j] = (i <= 4) ? -1e308 : double.NaN;
            TerrainTilePyramid pCoast = Run(gCoast, tileSize: 4, levels: 2, eps: 1e307);
            Assert.True(double.IsNaN(pCoast.SeamBottomV[1, 0]));
            Assert.Equal(pCoast.GetTile(0, 0, 0).SurfaceMesh.TriangleCount, pCoast.GetTile(0, 0, 0).MeshWithWalls.TriangleCount);
            AssertCrossLevelWallsCoverAllPairs(pCoast, gCoast);
        }

        [Fact]
        public void TerrainGridTin_WithoutHook_MatchesMasterMarginBits()
        {
            var g = new HeightGrid(new double[65 * 33], 65, 33, 1234.5, 6789.1, 0.7);
            g[1, 0] = 11.4;
            var tin = new TerrainGridTin { Grid = g, Epsilon = 0.1 };
            Assert.True(tin.Compute());
            Assert.Equal(0x3DC9DE0FBE608BC1L, BitConverter.DoubleToInt64Bits(tin.SurfaceError));
        }

        [Fact]
        public void FrozenSeamHook_DiagonalSplitUsesExactIntegerNode()
        {
            // For dx=22, k=15: 0.0 + (15.0 / 22.0) * 22.0 == 14.999999999999998 < 15.0, exercising snapSplitBorder.
            int nx = 23, ny = 3;
            var g = new HeightGrid(new double[nx * ny], nx, ny, 0, 0, 1.0);
            g[15, 0] = 5.0;
            var tin = new TerrainGridTin {
                Grid = g,
                Epsilon = 0.1,
                SeamHook = new TerrainGridTinSeamHook {
                    GlobalX0 = 0, GlobalY0 = 0, GlobalNX = nx, GlobalNY = ny, OriginI = 0, OriginJ = 0,
                    FrozenSouth = new[] { 0, 22 },
                    AllowSeamSplit = true
                }
            };
            Assert.True(tin.Compute(), tin.Status + ": " + tin.Message);
            foreach (Vector3d v in tin.Result.Vertices()) {
                if (Math.Abs(v.y) < 1e-12)
                    Assert.Equal(Math.Floor(v.x), v.x);
            }
        }

        [Fact]
        public void RescuePassLimit_ReturnsFailed()
        {
            HeightGrid g = MakeRoughTerrain(65, 65, 7);
            var pFail = new TerrainTilePyramid {
                Grid = g,
                TileSize = 16,
                LevelCount = 3,
                HeightError = 0.15,
                UseWallLockedPrepass = false,
                MaxRescuePassesOverride = 1
            };
            Assert.False(pFail.Compute());
            Assert.Equal(TerrainTilePyramidStatus.Failed, pFail.Status);
            Assert.Contains("rescue pass limit", pFail.Message);

            // Exact boundary: cap == 2 succeeds with TotalRescuePasses == 2 (kills > vs >=).
            var pExact = new TerrainTilePyramid {
                Grid = g,
                TileSize = 16,
                LevelCount = 3,
                HeightError = 0.15,
                UseWallLockedPrepass = false,
                MaxRescuePassesOverride = 2
            };
            Assert.True(pExact.Compute(), pExact.Status + ": " + pExact.Message);
            Assert.Equal(2, pExact.TotalRescuePasses);
        }

        [Fact]
        public void CompareE2VsWallLockedPrepass()
        {
            var cases = new (string name, HeightGrid g, int tileSize, int levels, double eps)[] {
                ("hills_97", HillsAndCliffs(97, 97, withNoData: true), 32, 4, 0.1),
                ("diag1_9", Diag1CounterexampleGrid(), 4, 3, 0.15),
                ("rough_65", MakeRoughTerrain(65, 65, 7), 16, 3, 0.15),
            };
            foreach (var c in cases) {
                var sw0 = Stopwatch.StartNew();
                TerrainTilePyramid pE2 = Run(c.g, c.tileSize, c.levels, c.eps, wallLocked: false);
                sw0.Stop();
                var sw1 = Stopwatch.StartNew();
                TerrainTilePyramid pE2W = Run(c.g, c.tileSize, c.levels, c.eps, wallLocked: true);
                sw1.Stop();
                AssertValidTileSurfaceAndWalls(pE2, c.g);
                AssertValidTileSurfaceAndWalls(pE2W, c.g);
                Assert.Null(CheckSameLevelSeams(pE2, c.g));
                Assert.Null(CheckSameLevelSeams(pE2W, c.g));
                AssertCrossLevelWallsCoverAllPairs(pE2, c.g);
                AssertCrossLevelWallsCoverAllPairs(pE2W, c.g);
                Assert.Equal(0, pE2W.TotalRescuePasses);

                long tE2 = TotalSurfaceTris(pE2), tE2W = TotalSurfaceTris(pE2W);
                _output.WriteLine($"{c.name}: E2={sw0.Elapsed.TotalMilliseconds:F1}ms tris={tE2} rescuePasses={pE2.TotalRescuePasses} rescuedSeams={pE2.TotalRescuedSeams} rescuedNodes={pE2.TotalRescuedNodes} | E2W={sw1.Elapsed.TotalMilliseconds:F1}ms tris={tE2W} rescuePasses={pE2W.TotalRescuePasses} rescuedSeams={pE2W.TotalRescuedSeams} rescuedNodes={pE2W.TotalRescuedNodes}");
            }
        }

        static long TotalSurfaceTris(TerrainTilePyramid p)
        {
            long sum = 0;
            for (int l = 0; l < p.LevelCount; ++l)
                for (int ty = 0; ty < p.TilesY; ++ty)
                    for (int tx = 0; tx < p.TilesX; ++tx)
                        sum += p.GetTile(tx, ty, l).SurfaceMesh.TriangleCount;
            return sum;
        }

        static HeightGrid MakeRoughTerrain(int nx, int ny, int seed)
        {
            var rng = new Random(seed);
            var g = new HeightGrid(new double[nx * ny], nx, ny, 0, 0, 1.0);
            for (int j = 0; j < ny; ++j)
                for (int i = 0; i < nx; ++i)
                    g[i, j] = 2.0 * Math.Sin(i * 0.23) * Math.Cos(j * 0.19) + 0.6 * (rng.NextDouble() * 2.0 - 1.0);
            return g;
        }

        // ---- Stage 3: Incremental digging (UpdateRegion) ----

        static ulong HashFullState(TerrainTilePyramid p)
        {
            ulong h = 14695981039346656037UL;
            void Mix(long v) { unchecked { h = (h ^ (ulong)v) * 1099511628211UL; } }
            void MixD(double d) => Mix(double.IsNaN(d) ? 0x7FF8000000000000L : BitConverter.DoubleToInt64Bits(d == 0 ? 0.0 : d));
            void MixArr(int[] a)
            {
                if (a == null) { Mix(-1); return; }
                Mix(a.Length);
                for (int i = 0; i < a.Length; ++i) Mix(a[i]);
            }
            void MixMesh(DMesh3 m)
            {
                Mix(m.MaxVertexID); Mix(m.VertexCount);
                for (int v = 0; v < m.MaxVertexID; ++v) {
                    Mix(m.IsVertex(v) ? 1 : 0);
                    if (m.IsVertex(v)) { Vector3d pt = m.GetVertex(v); MixD(pt.x); MixD(pt.y); MixD(pt.z); }
                }
                Mix(m.MaxTriangleID); Mix(m.TriangleCount);
                for (int t = 0; t < m.MaxTriangleID; ++t) {
                    Mix(m.IsTriangle(t) ? 1 : 0);
                    if (m.IsTriangle(t)) { Index3i tr = m.GetTriangle(t); Mix(tr.a); Mix(tr.b); Mix(tr.c); }
                }
            }
            Mix(p.TilesX); Mix(p.TilesY); Mix(p.LevelCount);
            MixD(p.SharedDatumZ);
            for (int sy = 1; sy < p.TilesY; ++sy)
                for (int tx = 0; tx < p.TilesX; ++tx)
                    MixD(p.SeamBottomH[tx, sy]);
            for (int ty = 0; ty < p.TilesY; ++ty)
                for (int sx = 1; sx < p.TilesX; ++sx)
                    MixD(p.SeamBottomV[sx, ty]);
            for (int l = 0; l < p.LevelCount; ++l) {
                for (int sy = 1; sy < p.TilesY; ++sy)
                    for (int tx = 0; tx < p.TilesX; ++tx) {
                        MixArr(p.BaseSeamsH[l][tx, sy]);
                        MixArr(p.ActiveSeamsH[l][tx, sy]);
                        Mix(p.HadRescueH[l][tx, sy] ? 1 : 0);
                    }
                for (int ty = 0; ty < p.TilesY; ++ty)
                    for (int sx = 1; sx < p.TilesX; ++sx) {
                        MixArr(p.BaseSeamsV[l][sx, ty]);
                        MixArr(p.ActiveSeamsV[l][sx, ty]);
                        Mix(p.HadRescueV[l][sx, ty] ? 1 : 0);
                    }
                for (int ty = 0; ty < p.TilesY; ++ty)
                    for (int tx = 0; tx < p.TilesX; ++tx) {
                        TerrainTile t = p.GetTile(tx, ty, l);
                        Mix(t.TileX); Mix(t.TileY); Mix(t.Level);
                        Mix(t.CellX0); Mix(t.CellY0); Mix(t.CellX1); Mix(t.CellY1);
                        Mix(t.HasData ? 1 : 0);
                        MixD(t.GuaranteedError); MixD(t.SurfaceError); MixD(t.NodeError);
                        MixD(t.TileOrigin.x); MixD(t.TileOrigin.y); MixD(t.TileOrigin.z);
                        MixMesh(t.SurfaceMesh);
                        MixMesh(t.MeshWithWalls);
                    }
            }
            return h;
        }

        static void AssertBitIdenticalToFullRebuild(TerrainTilePyramid inc, HeightGrid g, int tileSize, int levels, double eps, bool wallLocked = true, bool fullCheck = true)
        {
            TerrainTilePyramid full = Run(g, tileSize, levels, eps, wallLocked);
            Assert.Equal(full.TilesX, inc.TilesX);
            Assert.Equal(full.TilesY, inc.TilesY);
            Assert.Equal(full.LevelCount, inc.LevelCount);
            Assert.Equal(full.TotalRescuedSeams, inc.TotalRescuedSeams);
            Assert.Equal(full.TotalRescuedNodes, inc.TotalRescuedNodes);
            Assert.Equal(BitConverter.DoubleToInt64Bits(full.SharedDatumZ), BitConverter.DoubleToInt64Bits(inc.SharedDatumZ));
            for (int sy = 1; sy < full.TilesY; ++sy)
                for (int tx = 0; tx < full.TilesX; ++tx) {
                    double fa = full.SeamBottomH[tx, sy], ia = inc.SeamBottomH[tx, sy];
                    Assert.Equal(double.IsNaN(fa), double.IsNaN(ia));
                    if (!double.IsNaN(fa)) Assert.Equal(BitConverter.DoubleToInt64Bits(fa), BitConverter.DoubleToInt64Bits(ia));
                }
            for (int ty = 0; ty < full.TilesY; ++ty)
                for (int sx = 1; sx < full.TilesX; ++sx) {
                    double fa = full.SeamBottomV[sx, ty], ia = inc.SeamBottomV[sx, ty];
                    Assert.Equal(double.IsNaN(fa), double.IsNaN(ia));
                    if (!double.IsNaN(fa)) Assert.Equal(BitConverter.DoubleToInt64Bits(fa), BitConverter.DoubleToInt64Bits(ia));
                }
            for (int l = 0; l < full.LevelCount; ++l) {
                for (int sy = 1; sy < full.TilesY; ++sy)
                    for (int tx = 0; tx < full.TilesX; ++tx) {
                        Assert.Equal(full.BaseSeamsH[l][tx, sy], inc.BaseSeamsH[l][tx, sy]);
                        Assert.Equal(full.ActiveSeamsH[l][tx, sy], inc.ActiveSeamsH[l][tx, sy]);
                        Assert.Equal(full.HadRescueH[l][tx, sy], inc.HadRescueH[l][tx, sy]);
                    }
                for (int ty = 0; ty < full.TilesY; ++ty)
                    for (int sx = 1; sx < full.TilesX; ++sx) {
                        Assert.Equal(full.BaseSeamsV[l][sx, ty], inc.BaseSeamsV[l][sx, ty]);
                        Assert.Equal(full.ActiveSeamsV[l][sx, ty], inc.ActiveSeamsV[l][sx, ty]);
                        Assert.Equal(full.HadRescueV[l][sx, ty], inc.HadRescueV[l][sx, ty]);
                    }
            }
            Assert.Equal(HashFullState(full), HashFullState(inc));
            if (fullCheck) {
                AssertValidTileSurfaceAndWalls(inc, g);
                Assert.Null(CheckSameLevelSeams(inc, g));
                AssertCrossLevelWallsCoverAllPairs(inc, g);
            }
        }

        [Fact]
        public void UpdateRegion_InteriorAndStripEdge_MinimalRebuildAndBitIdentical()
        {
            // Interior dig inside tile (1,1) touches zero seams and keeps untouched tile objects.
            HeightGrid g = HillsAndCliffs(49, 49);
            TerrainTilePyramid p = Run(g, tileSize: 16, levels: 3, eps: 0.15);
            TerrainTile untouched00 = p.GetTile(0, 0, 0);
            for (int j = 20; j <= 24; ++j)
                for (int i = 20; i <= 24; ++i)
                    g[i, j] -= 2.0;
            TerrainTileUpdateResult r1 = p.UpdateRegion(20, 20, 24, 24);
            Assert.Equal(TerrainTilePyramidStatus.Ok, r1.Status);
            Assert.Equal(0, r1.RebuiltSeams);
            Assert.Equal(0, r1.ChangedSeams);
            Assert.Equal(3, r1.RebuiltTiles);
            Assert.Equal(3, r1.RebuiltWallMeshes);
            Assert.Equal(new[] { new Index3i(1, 1, 0), new Index3i(1, 1, 1), new Index3i(1, 1, 2) }, r1.RebuiltTileCoords);
            Assert.Same(untouched00, p.GetTile(0, 0, 0));
            AssertBitIdenticalToFullRebuild(p, g, 16, 3, 0.15);

            // Tiny bump at i=15 (1 cell west of seam x=16) inside flat grid (with fixed +/-1 bounds far away
            // so SharedDatumZ stays 0.0): seam strip is recomputed, base seam stays unchanged, and neighbor (1,1) is NOT rebuilt.
            var gf = new HeightGrid(new double[33 * 33], 33, 33, 0, 0, 1.0);
            gf[0, 32] = 1.0;
            gf[0, 31] = -1.0;
            TerrainTilePyramid pf = Run(gf, tileSize: 16, levels: 3, eps: 0.1);
            TerrainTile neighbor = pf.GetTile(1, 1, 0);
            gf[15, 24] = 0.01;
            TerrainTileUpdateResult rf = pf.UpdateRegion(15, 24, 15, 24);
            Assert.Equal(TerrainTilePyramidStatus.Ok, rf.Status);
            Assert.Equal(3, rf.RebuiltSeams);
            Assert.Equal(0, rf.ChangedSeams);
            Assert.Equal(3, rf.RebuiltTiles);
            Assert.Same(neighbor, pf.GetTile(1, 1, 0));
            AssertBitIdenticalToFullRebuild(pf, gf, 16, 3, 0.1);

            // Raising i=15 by +2.0 changes the seam and forces neighbor (1,1) to rebuild too.
            gf[15, 24] = 2.0;
            TerrainTileUpdateResult rf2 = pf.UpdateRegion(15, 24, 15, 24);
            Assert.Equal(TerrainTilePyramidStatus.Ok, rf2.Status);
            Assert.True(rf2.ChangedSeams >= 1);
            Assert.Equal(6, rf2.RebuiltTiles);
            Assert.NotSame(neighbor, pf.GetTile(1, 1, 0));
            AssertBitIdenticalToFullRebuild(pf, gf, 16, 3, 0.1);
        }

        [Fact]
        public void UpdateRegion_CrossSeamAndCornerDig_MatchesFullRebuild()
        {
            HeightGrid g = HillsAndCliffs(49, 49);
            TerrainTilePyramid p = Run(g, tileSize: 16, levels: 3, eps: 0.15);

            // Across vertical seam x=16 (touches tiles (0,1) and (1,1)).
            for (int j = 20; j <= 24; ++j)
                for (int i = 15; i <= 17; ++i)
                    g[i, j] -= 3.0;
            TerrainTileUpdateResult rSeam = p.UpdateRegion(15, 20, 17, 24);
            Assert.Equal(TerrainTilePyramidStatus.Ok, rSeam.Status);
            Assert.Equal(6, rSeam.RebuiltTiles);
            AssertBitIdenticalToFullRebuild(p, g, 16, 3, 0.15);

            // Across 4-tile corner (16,16) (touches tiles (0,0), (1,0), (0,1), (1,1)).
            for (int j = 15; j <= 17; ++j)
                for (int i = 15; i <= 17; ++i)
                    g[i, j] += 4.5;
            TerrainTileUpdateResult rCorner = p.UpdateRegion(15, 15, 17, 17);
            Assert.Equal(TerrainTilePyramidStatus.Ok, rCorner.Status);
            Assert.Equal(12, rCorner.RebuiltTiles);
            AssertBitIdenticalToFullRebuild(p, g, 16, 3, 0.15);
        }

        [Fact]
        public void UpdateRegion_DatumShift_UpdatesUntouchedOriginsWithoutRetriangulation()
        {
            HeightGrid g = HillsAndCliffs(49, 49);
            TerrainTilePyramid p = Run(g, tileSize: 16, levels: 2, eps: 0.15);
            double origDatum = p.SharedDatumZ;
            TerrainTile old00 = p.GetTile(0, 0, 0);

            // Lower global minZ inside tile (1,1).
            g[22, 22] = -100.0;
            TerrainTileUpdateResult r1 = p.UpdateRegion(22, 22, 22, 22);
            Assert.Equal(TerrainTilePyramidStatus.Ok, r1.Status);
            Assert.True(r1.SharedDatumChanged);
            Assert.NotEqual(origDatum, p.SharedDatumZ);
            Assert.Equal(2, r1.RebuiltTiles);
            Assert.Same(old00.SurfaceMesh, p.GetTile(0, 0, 0).SurfaceMesh);
            Assert.Same(old00.MeshWithWalls, p.GetTile(0, 0, 0).MeshWithWalls);
            Assert.Equal(p.SharedDatumZ, p.GetTile(0, 0, 0).TileOrigin.z);
            AssertBitIdenticalToFullRebuild(p, g, 16, 2, 0.15);

            // Raise global maxZ inside tile (1,1).
            g[23, 23] = 200.0;
            TerrainTileUpdateResult r2 = p.UpdateRegion(23, 23, 23, 23);
            Assert.Equal(TerrainTilePyramidStatus.Ok, r2.Status);
            Assert.True(r2.SharedDatumChanged);
            Assert.Equal(2, r2.RebuiltTiles);
            AssertBitIdenticalToFullRebuild(p, g, 16, 2, 0.15);

            // Mask both extremes to NaN so SharedDatumZ rebounds.
            g[22, 22] = double.NaN;
            g[23, 23] = double.NaN;
            TerrainTileUpdateResult r3 = p.UpdateRegion(22, 22, 23, 23);
            Assert.Equal(TerrainTilePyramidStatus.Ok, r3.Status);
            Assert.True(r3.SharedDatumChanged);
            Assert.Equal(origDatum, p.SharedDatumZ);
            AssertBitIdenticalToFullRebuild(p, g, 16, 2, 0.15);
        }

        [Fact]
        public void UpdateRegion_WallBottomOnlyChange_RebuildsNeighborWallsReusingSurface()
        {
            // Flat 33x17 grid with g[16,8]=-5 already present on the seam via valid east cells (16,7) and (16,8).
            // Marking g[15,8]=NaN initially suppresses (16,8) from SeamBottomV[1,0]; restoring g[15,8]=0 drops
            // SeamBottomV[1,0] from -0.8 to -5.8 without changing BaseSeamsV[L][1,0] = [0, 7, 8, 9, 16].
            var g = new HeightGrid(new double[33 * 17], 33, 17, 0, 0, 1.0);
            g[16, 8] = -5.0;
            g[15, 8] = double.NaN;
            TerrainTilePyramid p = Run(g, tileSize: 16, levels: 2, eps: 0.1);
            Assert.Equal(-0.8, p.SeamBottomV[1, 0]);
            Assert.Equal(new[] { 0, 7, 8, 9, 16 }, p.BaseSeamsV[0][1, 0]);
            TerrainTile east0 = p.GetTile(1, 0, 0);

            g[15, 8] = 0.0;
            TerrainTileUpdateResult r = p.UpdateRegion(15, 8, 15, 8);
            Assert.Equal(TerrainTilePyramidStatus.Ok, r.Status);
            Assert.False(r.SharedDatumChanged);
            Assert.Equal(0, r.ChangedSeams);
            Assert.Equal(2, r.RebuiltTiles);       // only west tile (0,0) across L0/L1
            Assert.Equal(4, r.RebuiltWallMeshes);  // both west (0,0) and east (1,0) across L0/L1
            Assert.Equal(new[] { new Index3i(0, 0, 0), new Index3i(1, 0, 0), new Index3i(0, 0, 1), new Index3i(1, 0, 1) }, r.RebuiltWallTileCoords);
            Assert.Equal(r.RebuiltWallMeshes, r.RebuiltWallTileCoords.Count);
            Assert.Equal(-5.8, p.SeamBottomV[1, 0]);
            Assert.Same(east0.SurfaceMesh, p.GetTile(1, 0, 0).SurfaceMesh);
            Assert.NotSame(east0.MeshWithWalls, p.GetTile(1, 0, 0).MeshWithWalls);
            AssertBitIdenticalToFullRebuild(p, g, 16, 2, 0.1);

            // Reverse: masking g[15,8]=NaN again raises SeamBottomV[1,0] back to -0.8 while reusing east SurfaceMesh.
            TerrainTile east1 = p.GetTile(1, 0, 0);
            g[15, 8] = double.NaN;
            TerrainTileUpdateResult rBack = p.UpdateRegion(15, 8, 15, 8);
            Assert.Equal(TerrainTilePyramidStatus.Ok, rBack.Status);
            Assert.Equal(0, rBack.ChangedSeams);
            Assert.Equal(2, rBack.RebuiltTiles);
            Assert.Equal(4, rBack.RebuiltWallMeshes);
            Assert.Same(east1.SurfaceMesh, p.GetTile(1, 0, 0).SurfaceMesh);
            Assert.Equal(-0.8, p.SeamBottomV[1, 0]);
            AssertBitIdenticalToFullRebuild(p, g, 16, 2, 0.1);
        }

        [Fact]
        public void UpdateRegion_NoDataHolesAndAllNoDataAtomicRollback()
        {
            HeightGrid g = HillsAndCliffs(49, 49, withNoData: true);
            TerrainTilePyramid p = Run(g, tileSize: 16, levels: 2, eps: 0.15);

            // Punch a new NaN hole crossing vertical seam x=32, then restore it.
            var saved = new double[5, 5];
            for (int j = 0; j < 5; ++j)
                for (int i = 0; i < 5; ++i) {
                    saved[i, j] = g[30 + i, 20 + j];
                    g[30 + i, 20 + j] = double.NaN;
                }
            TerrainTileUpdateResult rHole = p.UpdateRegion(30, 20, 34, 24);
            Assert.Equal(TerrainTilePyramidStatus.Ok, rHole.Status);
            AssertBitIdenticalToFullRebuild(p, g, 16, 2, 0.15);

            for (int j = 0; j < 5; ++j)
                for (int i = 0; i < 5; ++i)
                    g[30 + i, 20 + j] = saved[i, j];
            TerrainTileUpdateResult rFill = p.UpdateRegion(30, 20, 34, 24);
            Assert.Equal(TerrainTilePyramidStatus.Ok, rFill.Status);
            AssertBitIdenticalToFullRebuild(p, g, 16, 2, 0.15);

            // Turning the entire grid NoData must return NoData and leave the prior pyramid intact.
            ulong beforeHash = HashFullState(p);
            for (int k = 0; k < g.Z.Length; ++k) g.Z[k] = double.NaN;
            TerrainTileUpdateResult rEmpty = p.UpdateRegion(0, 0, g.NX - 1, g.NY - 1);
            Assert.Equal(TerrainTilePyramidStatus.NoData, rEmpty.Status);
            Assert.Equal(TerrainTilePyramidStatus.Ok, p.Status);
            Assert.Equal(beforeHash, HashFullState(p));
        }

        [Fact]
        public void UpdateRegion_RescueComponentAndSpillRestart_MatchesFullRebuild()
        {
            // Case A: Rough terrain with plain E2 has coupled HadRescue seams; digging inside a rescued tile
            // must expand across the coupled HadRescue component and match a fresh full rebuild bit-for-bit.
            HeightGrid gr = MakeRoughTerrain(65, 65, 7);
            TerrainTilePyramid pr = Run(gr, tileSize: 16, levels: 3, eps: 0.15, wallLocked: false);
            Assert.True(pr.TotalRescuePasses >= 1);
            int rescueTx = -1, rescueTy = -1;
            for (int l = 0; l < pr.LevelCount && rescueTx < 0; ++l) {
                for (int ty = 0; ty < pr.TilesY && rescueTx < 0; ++ty)
                    for (int sx = 1; sx < pr.TilesX; ++sx)
                        if (pr.HadRescueV[l][sx, ty]) { rescueTx = sx; rescueTy = ty; break; }
                for (int sy = 1; sy < pr.TilesY && rescueTx < 0; ++sy)
                    for (int tx = 0; tx < pr.TilesX; ++tx)
                        if (pr.HadRescueH[l][tx, sy]) { rescueTx = tx; rescueTy = sy; break; }
            }
            Assert.True(rescueTx >= 0);
            int ci = rescueTx * 16 + 8, cj = rescueTy * 16 + 8;
            gr[ci, cj] -= 1.25;
            TerrainTileUpdateResult rr = pr.UpdateRegion(ci, cj, ci, cj);
            Assert.Equal(TerrainTilePyramidStatus.Ok, rr.Status);
            Assert.True(rr.RebuiltTiles > pr.LevelCount, "Expected HadRescue expansion to rebuild coupled neighbor(s)");
            AssertBitIdenticalToFullRebuild(pr, gr, 16, 3, 0.15, wallLocked: false);

            // Case B: Spill outside comp on DIAG 1 counterexample (start flat -> inject tile (0,0) spikes
            // so initial seed is tile (0,0) only, rescue spills onto a boundary seam, and restart matches full rebuild).
            HeightGrid diag = Diag1CounterexampleGrid();
            var gd = new HeightGrid(new double[9 * 9], 9, 9, 0, 0, 1.0);
            TerrainTilePyramid pd = Run(gd, tileSize: 4, levels: 3, eps: 0.15, wallLocked: false);
            Assert.Equal(0, pd.TotalRescuePasses);
            // Copy all non-seam interior/outer nodes of tile (0,0) and then remaining nodes in two stages.
            for (int j = 0; j < 9; ++j)
                for (int i = 0; i < 9; ++i)
                    if (i <= 3 && j <= 3) gd[i, j] = diag[i, j];
            Assert.Equal(TerrainTilePyramidStatus.Ok, pd.UpdateRegion(0, 0, 3, 3).Status);
            AssertBitIdenticalToFullRebuild(pd, gd, 4, 3, 0.15, wallLocked: false);
            // Inject the remaining tile (1,1) / outer values (excluding seam 4 so the edit is interior to tile (1,1) etc.).
            for (int j = 0; j < 9; ++j)
                for (int i = 0; i < 9; ++i)
                    if (i >= 5 && j >= 5) gd[i, j] = diag[i, j];
            Assert.Equal(TerrainTilePyramidStatus.Ok, pd.UpdateRegion(5, 5, 8, 8).Status);
            AssertBitIdenticalToFullRebuild(pd, gd, 4, 3, 0.15, wallLocked: false);
            // Inject remaining heights to reach full DIAG 1 counterexample.
            for (int j = 0; j < 9; ++j)
                for (int i = 0; i < 9; ++i)
                    gd[i, j] = diag[i, j];
            Assert.Equal(TerrainTilePyramidStatus.Ok, pd.UpdateRegion(0, 0, 8, 8).Status);
            AssertBitIdenticalToFullRebuild(pd, gd, 4, 3, 0.15, wallLocked: false);
            // Now flatten back to 0 inside tile (0,0) to verify rescue teardown matches full rebuild.
            for (int j = 0; j <= 3; ++j)
                for (int i = 0; i <= 3; ++i)
                    gd[i, j] = 0.0;
            Assert.Equal(TerrainTilePyramidStatus.Ok, pd.UpdateRegion(0, 0, 3, 3).Status);
            AssertBitIdenticalToFullRebuild(pd, gd, 4, 3, 0.15, wallLocked: false);
            // Case C: Trig-free dyadic grid (0.25 increments, seed=40) triggers a brand-new rescue on L1 H(0,1)
            // and executes spilledOutside restart, matching fresh Compute() bit-for-bit across platforms.
            HeightGrid gs = MakeDyadicGrid(33, 33, 40);
            TerrainTilePyramid ps = Run(gs, tileSize: 16, levels: 3, eps: 0.25, wallLocked: false);
            bool hadBefore = ps.HadRescueH[1][0, 1];
            gs[11, 13] += 4.0;
            TerrainTileUpdateResult rs = ps.UpdateRegion(11, 13, 11, 13);
            Assert.Equal(TerrainTilePyramidStatus.Ok, rs.Status);
            Assert.False(hadBefore);
            Assert.True(ps.HadRescueH[1][0, 1]);
            Assert.True(rs.RescuePasses >= 1);
            Assert.True(rs.RebuiltTiles > ps.LevelCount);
            AssertBitIdenticalToFullRebuild(ps, gs, 16, 3, 0.25, wallLocked: false);

            // Reverting the spike tears down HadRescueH[1][0,1] and matches a fresh Compute() bit-for-bit (kills ResetInteriorSeams H mutant).
            gs[11, 13] -= 4.0;
            TerrainTileUpdateResult rsBack = ps.UpdateRegion(11, 13, 11, 13);
            Assert.Equal(TerrainTilePyramidStatus.Ok, rsBack.Status);
            Assert.False(ps.HadRescueH[1][0, 1]);
            AssertBitIdenticalToFullRebuild(ps, gs, 16, 3, 0.25, wallLocked: false);
        }

        static HeightGrid MakeDyadicGrid(int nx, int ny, int seed)
        {
            var r = new Random(seed);
            var g = new HeightGrid(new double[nx * ny], nx, ny, 0, 0, 1.0);
            for (int j = 0; j < ny; ++j)
                for (int i = 0; i < nx; ++i)
                    g[i, j] = r.Next(-4, 5) * 0.25;
            return g;
        }

        [Fact]
        public void UpdateRegion_SeamDataMaskOnlyChange_RebuildsNeighborWallsReusingSurface()
        {
            // Pin s=0 lower at -6.0 so SeamBottomV[1,0] stays -6.8 while toggling g[15,8] between NaN/+Inf/-Inf
            // and finite 0.0 flips BothSidesHaveDataStep without changing SeamBottomV or BaseSeamsV (F1).
            var g = new HeightGrid(new double[33 * 17], 33, 17, 0, 0, 1.0);
            for (int i = 15; i <= 17; ++i) { g[i, 0] = -6.0; g[i, 1] = -6.0; }
            g[16, 8] = -5.0;
            g[15, 8] = double.NaN;
            TerrainTilePyramid p = Run(g, tileSize: 16, levels: 2, eps: 0.1);
            Assert.Equal(-6.8, p.SeamBottomV[1, 0]);

            foreach (double holeVal in new[] { double.NaN, double.PositiveInfinity, double.NegativeInfinity }) {
                if (double.IsNaN(holeVal)) {
                    // Restore NaN -> finite 0.0 first.
                    TerrainTile eastHole = p.GetTile(1, 0, 0);
                    g[15, 8] = 0.0;
                    TerrainTileUpdateResult rOpen = p.UpdateRegion(15, 8, 15, 8);
                    Assert.Equal(TerrainTilePyramidStatus.Ok, rOpen.Status);
                    Assert.Equal(0, rOpen.ChangedSeams);
                    Assert.Equal(-6.8, p.SeamBottomV[1, 0]);
                    Assert.Equal(2, rOpen.RebuiltTiles);
                    Assert.Equal(4, rOpen.RebuiltWallMeshes);
                    Assert.Same(eastHole.SurfaceMesh, p.GetTile(1, 0, 0).SurfaceMesh);
                    Assert.NotSame(eastHole.MeshWithWalls, p.GetTile(1, 0, 0).MeshWithWalls);
                    AssertBitIdenticalToFullRebuild(p, g, 16, 2, 0.1);
                } else {
                    // Finite -> +/-Infinity drops the shared-step walls on east tile without changing SeamBottomV.
                    g[15, 8] = holeVal;
                    TerrainTile eastFin = p.GetTile(1, 0, 0);
                    TerrainTileUpdateResult rInf = p.UpdateRegion(15, 8, 15, 8);
                    Assert.Equal(TerrainTilePyramidStatus.Ok, rInf.Status);
                    Assert.Equal(0, rInf.ChangedSeams);
                    Assert.Equal(-6.8, p.SeamBottomV[1, 0]);
                    Assert.Equal(2, rInf.RebuiltTiles);
                    Assert.Equal(4, rInf.RebuiltWallMeshes);
                    Assert.Same(eastFin.SurfaceMesh, p.GetTile(1, 0, 0).SurfaceMesh);
                    Assert.NotSame(eastFin.MeshWithWalls, p.GetTile(1, 0, 0).MeshWithWalls);
                    AssertBitIdenticalToFullRebuild(p, g, 16, 2, 0.1);

                    // +/-Infinity -> finite restores them identically.
                    TerrainTile eastInf = p.GetTile(1, 0, 0);
                    g[15, 8] = 0.0;
                    TerrainTileUpdateResult rRest = p.UpdateRegion(15, 8, 15, 8);
                    Assert.Equal(TerrainTilePyramidStatus.Ok, rRest.Status);
                    Assert.Equal(0, rRest.ChangedSeams);
                    Assert.Equal(4, rRest.RebuiltWallMeshes);
                    Assert.Same(eastInf.SurfaceMesh, p.GetTile(1, 0, 0).SurfaceMesh);
                    AssertBitIdenticalToFullRebuild(p, g, 16, 2, 0.1);
                }
            }
        }

        [Fact]
        public void UpdateRegion_HorizontalSeamWallAndMaskOnlyChange_RebuildsNeighborWallsReusingSurface()
        {
            // Case A: SeamBottomH-only change on horizontal seam H[0,1] (y=16, 17x33 grid) without changing BaseSeamsH.
            var gBot = new HeightGrid(new double[17 * 33], 17, 33, 0, 0, 1.0);
            gBot[8, 16] = -5.0;
            gBot[8, 15] = double.NaN;
            TerrainTilePyramid pBot = Run(gBot, tileSize: 16, levels: 2, eps: 0.1);
            Assert.Equal(-0.8, pBot.SeamBottomH[0, 1]);
            TerrainTile north0 = pBot.GetTile(0, 1, 0);

            gBot[8, 15] = 0.0;
            TerrainTileUpdateResult rBot = pBot.UpdateRegion(8, 15, 8, 15);
            Assert.Equal(TerrainTilePyramidStatus.Ok, rBot.Status);
            Assert.Equal(0, rBot.ChangedSeams);
            Assert.Equal(2, rBot.RebuiltTiles);
            Assert.Equal(4, rBot.RebuiltWallMeshes);
            Assert.Equal(-5.8, pBot.SeamBottomH[0, 1]);
            Assert.Same(north0.SurfaceMesh, pBot.GetTile(0, 1, 0).SurfaceMesh);
            Assert.NotSame(north0.MeshWithWalls, pBot.GetTile(0, 1, 0).MeshWithWalls);
            AssertBitIdenticalToFullRebuild(pBot, gBot, 16, 2, 0.1);

            // Case B: _seamBothSidesH mask-only flip with SeamBottomH[0,1] pinned at -6.8 by s=0.
            var gMask = new HeightGrid(new double[17 * 33], 17, 33, 0, 0, 1.0);
            for (int j = 15; j <= 17; ++j) { gMask[0, j] = -6.0; gMask[1, j] = -6.0; }
            gMask[8, 16] = -5.0;
            gMask[8, 15] = double.NaN;
            TerrainTilePyramid pMask = Run(gMask, tileSize: 16, levels: 2, eps: 0.1);
            Assert.Equal(-6.8, pMask.SeamBottomH[0, 1]);
            TerrainTile northHole = pMask.GetTile(0, 1, 0);

            gMask[8, 15] = 0.0;
            TerrainTileUpdateResult rMask = pMask.UpdateRegion(8, 15, 8, 15);
            Assert.Equal(TerrainTilePyramidStatus.Ok, rMask.Status);
            Assert.Equal(0, rMask.ChangedSeams);
            Assert.Equal(-6.8, pMask.SeamBottomH[0, 1]);
            Assert.Equal(2, rMask.RebuiltTiles);
            Assert.Equal(4, rMask.RebuiltWallMeshes);
            Assert.Same(northHole.SurfaceMesh, pMask.GetTile(0, 1, 0).SurfaceMesh);
            Assert.NotSame(northHole.MeshWithWalls, pMask.GetTile(0, 1, 0).MeshWithWalls);
            AssertBitIdenticalToFullRebuild(pMask, gMask, 16, 2, 0.1);
        }

        [Fact]
        public void UpdateRegion_RescueCapFailure_RollsBackAtomically()
        {
            HeightGrid gs = MakeDyadicGrid(33, 33, 40);
            TerrainTilePyramid ps = Run(gs, tileSize: 16, levels: 3, eps: 0.25, wallLocked: false);
            ulong beforeHash = HashFullState(ps);
            gs[11, 13] += 4.0;
            ps.MaxRescuePassesOverride = 1;
            TerrainTileUpdateResult rFail = ps.UpdateRegion(11, 13, 11, 13);
            Assert.Equal(TerrainTilePyramidStatus.Failed, rFail.Status);
            Assert.Contains("rescue pass limit", rFail.Message);
            Assert.Equal(TerrainTilePyramidStatus.Ok, ps.Status);
            Assert.Equal(beforeHash, HashFullState(ps));

            // Exact cap boundary: cap == 2 succeeds with RescuePasses == 2 (kills > vs >=).
            ps.MaxRescuePassesOverride = 2;
            TerrainTileUpdateResult rOk = ps.UpdateRegion(11, 13, 11, 13);
            Assert.Equal(TerrainTilePyramidStatus.Ok, rOk.Status);
            Assert.Equal(2, rOk.RescuePasses);
            AssertBitIdenticalToFullRebuild(ps, gs, 16, 3, 0.25, wallLocked: false);
        }

        [Fact]
        public void UpdateRegion_Pow2ScaleInvariance_AndSizeSeriesBoundedWork()
        {
            HeightGrid gBase = HillsAndCliffs(33, 33);
            TerrainTilePyramid pBase = Run(gBase, tileSize: 16, levels: 2, eps: 0.2);
            for (int j = 5; j <= 7; ++j)
                for (int i = 5; i <= 7; ++i)
                    gBase[i, j] -= 1.5;
            Assert.Equal(TerrainTilePyramidStatus.Ok, pBase.UpdateRegion(5, 5, 7, 7).Status);

            foreach (Similarity s in new[] { Similarity.Pow2Small, Similarity.Pow2Large }) {
                var gs = new HeightGrid(gBase.Z.Select(v => v * s.Scale).ToArray(), gBase.NX, gBase.NY, 0, 0, s.Scale);
                for (int j = 5; j <= 7; ++j)
                    for (int i = 5; i <= 7; ++i)
                        gs[i, j] = (gBase[i, j] + 1.5) * s.Scale;
                TerrainTilePyramid ps = Run(gs, tileSize: 16, levels: 2, eps: 0.2 * s.Scale);
                for (int j = 5; j <= 7; ++j)
                    for (int i = 5; i <= 7; ++i)
                        gs[i, j] -= 1.5 * s.Scale;
                Assert.Equal(TerrainTilePyramidStatus.Ok, ps.UpdateRegion(5, 5, 7, 7).Status);
                Assert.Equal(s.Scale * pBase.SharedDatumZ, ps.SharedDatumZ);
                for (int l = 0; l < 2; ++l)
                    for (int ty = 0; ty < 2; ++ty)
                        for (int tx = 0; tx < 2; ++tx) {
                            TerrainTile a = pBase.GetTile(tx, ty, l), b = ps.GetTile(tx, ty, l);
                            Assert.Equal(a.MeshWithWalls.VertexCount, b.MeshWithWalls.VertexCount);
                            Assert.Equal(a.MeshWithWalls.TriangleCount, b.MeshWithWalls.TriangleCount);
                            foreach (int vid in a.MeshWithWalls.VertexIndices()) {
                                Vector3d pa = a.MeshWithWalls.GetVertex(vid), pb = b.MeshWithWalls.GetVertex(vid);
                                Assert.Equal(s.Scale * pa.x, pb.x);
                                Assert.Equal(s.Scale * pa.y, pb.y);
                                Assert.Equal(s.Scale * pa.z, pb.z);
                            }
                        }
            }

            // Size series: a fixed 3x3 interior dig rebuilds exactly 2 tiles and 0 seams across growing grids.
            foreach (int n in new[] { 33, 49, 65 }) {
                HeightGrid gn = HillsAndCliffs(n, n);
                TerrainTilePyramid pn = Run(gn, tileSize: 16, levels: 2, eps: 0.15);
                for (int j = 20; j <= 22; ++j)
                    for (int i = 20; i <= 22; ++i)
                        gn[i, j] -= 1.2;
                TerrainTileUpdateResult rn = pn.UpdateRegion(20, 20, 22, 22);
                Assert.Equal(TerrainTilePyramidStatus.Ok, rn.Status);
                Assert.Equal(2, rn.RebuiltTiles);
                Assert.Equal(0, rn.RebuiltSeams);
            }
        }

        [Fact]
        public void UpdateRegion_ValidationNoOpCancelAndDeterminism()
        {
            // Calling before Compute() fails cleanly.
            var uninit = new TerrainTilePyramid();
            Assert.Equal(TerrainTilePyramidStatus.InvalidInput, uninit.UpdateRegion(0, 0, 1, 1).Status);
            Assert.Equal(TerrainTilePyramidStatus.InvalidInput, uninit.UpdateRegion(new AxisAlignedBox2d(0, 0, 1, 1)).Status);

            HeightGrid g = HillsAndCliffs(49, 49, withNoData: true);
            TerrainTilePyramid p = Run(g, tileSize: 16, levels: 2, eps: 0.15);
            ulong stableHash = HashFullState(p);

            // Invalid bounds leave state unchanged.
            Assert.Equal(TerrainTilePyramidStatus.InvalidInput, p.UpdateRegion(5, 0, 4, 5).Status);
            Assert.Equal(TerrainTilePyramidStatus.InvalidInput, p.UpdateRegion(0, 5, 5, 4).Status);
            Assert.Equal(TerrainTilePyramidStatus.InvalidInput, p.UpdateRegion(new AxisAlignedBox2d(double.NaN, 0, 1, 1)).Status);
            Assert.Equal(TerrainTilePyramidStatus.InvalidInput, p.UpdateRegion(new AxisAlignedBox2d(double.PositiveInfinity, 0, 1, 1)).Status);
            Assert.Equal(TerrainTilePyramidStatus.InvalidInput, p.UpdateRegion(AxisAlignedBox2d.Empty).Status);
            Assert.Equal(TerrainTilePyramidStatus.InvalidInput, p.UpdateRegion(new AxisAlignedBox2d(5, 0, 1, 1)).Status);

            // Mutated pyramid settings, replaced g.Z array, or flipped UseWallLockedPrepass return InvalidInput.
            double[] origZ = g.Z;
            g.Z = (double[])origZ.Clone();
            Assert.Equal(TerrainTilePyramidStatus.InvalidInput, p.UpdateRegion(0, 0, 4, 4).Status);
            g.Z = origZ;
            p.UseWallLockedPrepass = false;
            Assert.Equal(TerrainTilePyramidStatus.InvalidInput, p.UpdateRegion(0, 0, 4, 4).Status);
            p.UseWallLockedPrepass = true;
            p.TileSize = 8;
            Assert.Equal(TerrainTilePyramidStatus.InvalidInput, p.UpdateRegion(0, 0, 4, 4).Status);
            p.TileSize = 16;
            p.LevelCount = 3;
            Assert.Equal(TerrainTilePyramidStatus.InvalidInput, p.UpdateRegion(0, 0, 4, 4).Status);
            p.LevelCount = 2;
            p.HeightError = 0.5;
            Assert.Equal(TerrainTilePyramidStatus.InvalidInput, p.UpdateRegion(0, 0, 4, 4).Status);
            p.HeightError = 0.15;
            g.X0 = 10.0;
            Assert.Equal(TerrainTilePyramidStatus.InvalidInput, p.UpdateRegion(0, 0, 4, 4).Status);
            g.X0 = 0.0;
            p.Grid = HillsAndCliffs(49, 49, withNoData: true);
            Assert.Equal(TerrainTilePyramidStatus.InvalidInput, p.UpdateRegion(0, 0, 4, 4).Status);
            p.Grid = g;
            Assert.Equal(stableHash, HashFullState(p));

            // Disjoint regions are Ok no-ops.
            TerrainTileUpdateResult rNoOp1 = p.UpdateRegion(-10, 0, -1, 5);
            Assert.Equal(TerrainTilePyramidStatus.Ok, rNoOp1.Status);
            Assert.Equal(0, rNoOp1.RebuiltTiles);
            Assert.Equal(0, rNoOp1.RebuiltSeams);
            TerrainTileUpdateResult rNoOp2 = p.UpdateRegion(new AxisAlignedBox2d(100, 100, 120, 120));
            Assert.Equal(TerrainTilePyramidStatus.Ok, rNoOp2.Status);
            Assert.Equal(0, rNoOp2.RebuiltTiles);
            Assert.Equal(stableHash, HashFullState(p));

            // Cancellation during UpdateRegion leaves the previous pyramid completely intact (atomic).
            for (int j = 20; j <= 24; ++j)
                for (int i = 20; i <= 24; ++i)
                    g[i, j] -= 2.5;
            int polls = 0;
            p.CancelF = () => Interlocked.Increment(ref polls) >= 1;
            Assert.Equal(TerrainTilePyramidStatus.Cancelled, p.UpdateRegion(20, 20, 24, 24).Status);
            Assert.Equal(TerrainTilePyramidStatus.Ok, p.Status);
            Assert.Equal(stableHash, HashFullState(p));

            // Cancel mid-update (after initial check) with a valid datum-shifting edit is also atomic.
            g[40, 40] = -100.0;
            polls = 0;
            p.CancelF = () => Interlocked.Increment(ref polls) >= 4;
            Assert.Equal(TerrainTilePyramidStatus.Cancelled, p.UpdateRegion(15, 15, 40, 40).Status);
            Assert.Equal(TerrainTilePyramidStatus.Ok, p.Status);
            Assert.Equal(stableHash, HashFullState(p));

            // Reusing the same instance after cancellation succeeds and matches a fresh Compute().
            p.CancelF = null;
            Assert.Equal(TerrainTilePyramidStatus.Ok, p.UpdateRegion(15, 15, 40, 40).Status);
            AssertBitIdenticalToFullRebuild(p, g, 16, 2, 0.15);

            // Infinite and huge finite world boxes clamp cleanly instead of overflowing index conversion (F3).
            // (CellSize=1e-150 underflows DMesh3.GetTriArea, so skip area check on gTiny; fullCheck runs on gNeg.)
            var gTiny = new HeightGrid(new double[17 * 17], 17, 17, 0, 0, 1e-150);
            TerrainTilePyramid pTiny = Run(gTiny, tileSize: 8, levels: 2, eps: 0.1);
            gTiny[8, 8] = 1.0;
            Assert.Equal(TerrainTilePyramidStatus.Ok, pTiny.UpdateRegion(new AxisAlignedBox2d(-1e160, -1e160, 1e160, 1e160)).Status);
            AssertBitIdenticalToFullRebuild(pTiny, gTiny, 8, 2, 0.1, fullCheck: false);
            gTiny[8, 8] = 0.0;
            Assert.Equal(TerrainTilePyramidStatus.Ok, pTiny.UpdateRegion(AxisAlignedBox2d.Infinite).Status);
            AssertBitIdenticalToFullRebuild(pTiny, gTiny, 8, 2, 0.1, fullCheck: false);
            var gNeg = new HeightGrid(new double[17 * 17], 17, 17, -1.0, -1.0, 1.0);
            TerrainTilePyramid pNeg = Run(gNeg, tileSize: 8, levels: 2, eps: 0.1);
            gNeg[8, 8] = 1.0;
            Assert.Equal(TerrainTilePyramidStatus.Ok, pNeg.UpdateRegion(AxisAlignedBox2d.Infinite).Status);
            AssertBitIdenticalToFullRebuild(pNeg, gNeg, 8, 2, 0.1, fullCheck: true);

            // Step 5 (wall build) cancellation on a pinned dyadic tilted plane (totalPolls == 8; poll 8 is inside wallJobs).
            bool prevS5 = gParallel.SerialOnThisThread;
            try {
                gParallel.SerialOnThisThread = true;
                var gp = new HeightGrid(new double[33 * 33], 33, 33, 0, 0, 1.0);
                for (int j = 0; j < 33; ++j)
                    for (int i = 0; i < 33; ++i)
                        gp[i, j] = 0.125 * i - 0.0625 * j;
                TerrainTilePyramid pp = Run(gp, tileSize: 16, levels: 1, eps: 0.1);
                ulong hBeforeS5 = HashFullState(pp);
                gp[20, 20] -= 1.0;
                int s5Total = 0;
                pp.CancelF = () => { Interlocked.Increment(ref s5Total); return false; };
                Assert.Equal(TerrainTilePyramidStatus.Ok, pp.UpdateRegion(20, 20, 20, 20).Status);
                Assert.Equal(8, s5Total);

                // Reset and verify cancelling at poll 8 aborts inside Step 5 wall building without mutating prior state.
                gp[20, 20] += 1.0;
                pp.CancelF = null;
                Assert.True(pp.Compute());
                hBeforeS5 = HashFullState(pp);
                gp[20, 20] -= 1.0;
                int s5Polls = 0;
                pp.CancelF = () => Interlocked.Increment(ref s5Polls) >= 8;
                Assert.Equal(TerrainTilePyramidStatus.Cancelled, pp.UpdateRegion(20, 20, 20, 20).Status);
                Assert.Equal(TerrainTilePyramidStatus.Ok, pp.Status);
                Assert.Equal(hBeforeS5, HashFullState(pp));
            } finally {
                gParallel.SerialOnThisThread = prevS5;
            }

            // Determinism across parallel, serial forward, reverse, and shuffled order.
            p.CancelF = null;
            TerrainTilePyramid pPar = Run(HillsAndCliffs(49, 49, withNoData: true), 16, 2, 0.15);
            for (int j = 15; j <= 24; ++j)
                for (int i = 15; i <= 24; ++i)
                    pPar.Grid[i, j] -= 2.5;
            Assert.Equal(TerrainTilePyramidStatus.Ok, pPar.UpdateRegion(15, 15, 24, 24).Status);
            ulong hRef = HashFullState(pPar);
            AssertBitIdenticalToFullRebuild(pPar, pPar.Grid, 16, 2, 0.15);

            bool prevSerial = gParallel.SerialOnThisThread;
            int prevOrder = gParallel.SerialOrderOnThisThread;
            try {
                foreach (int order in new[] { 0, -1, 42 }) {
                    gParallel.SerialOnThisThread = true;
                    gParallel.SerialOrderOnThisThread = order;
                    TerrainTilePyramid ps = Run(HillsAndCliffs(49, 49, withNoData: true), 16, 2, 0.15);
                    for (int j = 15; j <= 24; ++j)
                        for (int i = 15; i <= 24; ++i)
                            ps.Grid[i, j] -= 2.5;
                    Assert.Equal(TerrainTilePyramidStatus.Ok, ps.UpdateRegion(15, 15, 24, 24).Status);
                    Assert.Equal(hRef, HashFullState(ps));
                }
            } finally {
                gParallel.SerialOnThisThread = prevSerial;
                gParallel.SerialOrderOnThisThread = prevOrder;
            }
        }

        [Fact]
        public void UpdateRegion_WorldBoxUtmSingleTileAndSequentialEdits_MatchFullRebuild()
        {
            // UTM + non-dyadic cell size using AxisAlignedBox2d overload.
            double x0 = 565626.500269071, y0 = 4909493.4995900635, cell = 0.3;
            HeightGrid gUtm = HillsAndCliffs(49, 49, x0, y0, cell);
            TerrainTilePyramid pUtm = Run(gUtm, tileSize: 16, levels: 2, eps: 0.15);
            for (int j = 14; j <= 18; ++j)
                for (int i = 14; i <= 18; ++i)
                    gUtm[i, j] -= 1.8;
            var box = new AxisAlignedBox2d(x0 + 14 * cell, y0 + 14 * cell, x0 + 18 * cell, y0 + 18 * cell);
            Assert.Equal(TerrainTilePyramidStatus.Ok, pUtm.UpdateRegion(box).Status);
            AssertBitIdenticalToFullRebuild(pUtm, gUtm, 16, 2, 0.15);
            // Non-dyadic cell=0.3 at ~4.9e6 m introduces at most ~1 float32 ULP between different tile origins.
            Assert.True(MaxFloat32ReconstructedGap(pUtm, gUtm) <= 1e-6);

            // Fractional upper bound (15.5) covers cell 15 whose east corner is seam node 16 (ceiling vs floor).
            gUtm[16, 10] += 5.0;
            var ceilBox = new AxisAlignedBox2d(x0 + 15 * cell, y0 + 10 * cell, x0 + 15.5 * cell, y0 + 10 * cell);
            Assert.Equal(TerrainTilePyramidStatus.Ok, pUtm.UpdateRegion(ceilBox).Status);
            AssertBitIdenticalToFullRebuild(pUtm, gUtm, 16, 2, 0.15);

            // Single-tile pyramid update.
            HeightGrid gOne = HillsAndCliffs(33, 33, 100, 200, 2.0);
            TerrainTilePyramid pOne = Run(gOne, tileSize: 64, levels: 2, eps: 0.25);
            for (int j = 10; j <= 14; ++j)
                for (int i = 10; i <= 14; ++i)
                    gOne[i, j] += 3.0;
            TerrainTileUpdateResult rOne = pOne.UpdateRegion(10, 10, 14, 14);
            Assert.Equal(TerrainTilePyramidStatus.Ok, rOne.Status);
            Assert.Equal(0, rOne.RebuiltSeams);
            Assert.Equal(2, rOne.RebuiltTiles);
            AssertBitIdenticalToFullRebuild(pOne, gOne, 64, 2, 0.25);

            // Sequential multi-dig sequence on 49x49 grid (all checked bit-for-bit against fresh Compute).
            HeightGrid gSeq = HillsAndCliffs(49, 49);
            TerrainTilePyramid pSeq = Run(gSeq, tileSize: 16, levels: 2, eps: 0.15);
            var edits = new[] {
                (20, 20, 24, 24, -1.5),
                (15, 30, 17, 34, 2.2),
                (31, 31, 33, 33, -4.0),
                (0, 0, 5, 5, 1.0),
                (20, 20, 24, 24, 1.5),
            };
            foreach (var (i0, j0, i1, j1, dz) in edits) {
                for (int j = j0; j <= j1; ++j)
                    for (int i = i0; i <= i1; ++i)
                        gSeq[i, j] += dz;
                Assert.Equal(TerrainTilePyramidStatus.Ok, pSeq.UpdateRegion(i0, j0, i1, j1).Status);
                AssertBitIdenticalToFullRebuild(pSeq, gSeq, 16, 2, 0.15, fullCheck: false);
            }
            AssertValidTileSurfaceAndWalls(pSeq, gSeq);
            Assert.Null(CheckSameLevelSeams(pSeq, gSeq));
            AssertCrossLevelWallsCoverAllPairs(pSeq, gSeq);
        }

        [Fact]
        public void UpdateRegion_PendingBoxRetainedAcrossCancelThrowAndFailure_MatchesFullRebuild()
        {
            // (a) Cancel during dig A, then dig B elsewhere: union A U B is rebuilt and matches full Compute bit-for-bit.
            HeightGrid g = HillsAndCliffs(49, 49, withNoData: true);
            TerrainTilePyramid p = Run(g, tileSize: 16, levels: 2, eps: 0.15);
            ulong h0 = HashFullState(p);
            for (int j = 20; j <= 24; ++j)
                for (int i = 20; i <= 24; ++i)
                    g[i, j] -= 2.5;
            p.CancelF = () => true;
            Assert.Equal(TerrainTilePyramidStatus.Cancelled, p.UpdateRegion(20, 20, 24, 24).Status);
            Assert.Equal(h0, HashFullState(p));

            p.CancelF = null;
            for (int j = 2; j <= 4; ++j)
                for (int i = 2; i <= 4; ++i)
                    g[i, j] += 1.5;
            TerrainTileUpdateResult rUnion = p.UpdateRegion(2, 2, 4, 4);
            Assert.Equal(TerrainTilePyramidStatus.Ok, rUnion.Status);
            Assert.Contains(new Index3i(1, 1, 0), rUnion.RebuiltTileCoords);
            Assert.Contains(new Index3i(0, 0, 0), rUnion.RebuiltTileCoords);
            AssertBitIdenticalToFullRebuild(p, g, 16, 2, 0.15);

            // (b) CancelF throws during lower-left dig A -> InvalidInput leaves box intact, then upper-right dig B expands cMaxI/cMaxJ.
            ulong h1 = HashFullState(p);
            for (int j = 5; j <= 6; ++j)
                for (int i = 5; i <= 6; ++i)
                    g[i, j] -= 1.0;
            p.CancelF = () => throw new InvalidOperationException("boom");
            Assert.Throws<InvalidOperationException>(() => p.UpdateRegion(5, 5, 6, 6));
            Assert.Equal(h1, HashFullState(p));
            p.CancelF = null;
            Assert.Equal(TerrainTilePyramidStatus.InvalidInput, p.UpdateRegion(5, 0, 4, 5).Status);

            for (int j = 36; j <= 38; ++j)
                for (int i = 36; i <= 38; ++i)
                    g[i, j] -= 3.0;
            TerrainTileUpdateResult rAfterThrow = p.UpdateRegion(36, 36, 38, 38);
            Assert.Equal(TerrainTilePyramidStatus.Ok, rAfterThrow.Status);
            Assert.Contains(new Index3i(0, 0, 0), rAfterThrow.RebuiltTileCoords);
            Assert.Contains(new Index3i(2, 2, 0), rAfterThrow.RebuiltTileCoords);
            AssertBitIdenticalToFullRebuild(p, g, 16, 2, 0.15);

            // (c) Disjoint world box after cancel still processes pending box and matches full Compute.
            g[22, 22] += 4.0;
            p.CancelF = () => true;
            Assert.Equal(TerrainTilePyramidStatus.Cancelled, p.UpdateRegion(22, 22, 22, 22).Status);
            p.CancelF = null;
            TerrainTileUpdateResult rDisjointWorld = p.UpdateRegion(new AxisAlignedBox2d(100, 100, 120, 120));
            Assert.Equal(TerrainTilePyramidStatus.Ok, rDisjointWorld.Status);
            Assert.True(rDisjointWorld.RebuiltTiles > 0);
            AssertBitIdenticalToFullRebuild(p, g, 16, 2, 0.15);

            // (d) Rescue cap failure retains pending box; out-of-bounds index call drains it cleanly.
            HeightGrid gs = MakeDyadicGrid(33, 33, 40);
            TerrainTilePyramid ps = Run(gs, tileSize: 16, levels: 3, eps: 0.25, wallLocked: false);
            gs[11, 13] += 4.0;
            ps.MaxRescuePassesOverride = 1;
            Assert.Equal(TerrainTilePyramidStatus.Failed, ps.UpdateRegion(11, 13, 11, 13).Status);
            ps.MaxRescuePassesOverride = 0;
            TerrainTileUpdateResult rDrain = ps.UpdateRegion(-5, -5, -1, -1);
            Assert.Equal(TerrainTilePyramidStatus.Ok, rDrain.Status);
            Assert.True(rDrain.RebuiltTiles > 0);
            AssertBitIdenticalToFullRebuild(ps, gs, 16, 3, 0.25, wallLocked: false);

            // (e) Compute() clears any pending box so a following out-of-bounds call is a true no-op.
            g[22, 22] -= 1.0;
            p.CancelF = () => true;
            Assert.Equal(TerrainTilePyramidStatus.Cancelled, p.UpdateRegion(22, 22, 22, 22).Status);
            p.CancelF = null;
            Assert.True(p.Compute());
            TerrainTileUpdateResult rClean = p.UpdateRegion(-5, -5, -1, -1);
            Assert.Equal(TerrainTilePyramidStatus.Ok, rClean.Status);
            Assert.Equal(0, rClean.RebuiltTiles);
        }

        [Fact]
        public void UpdateRegion_DatumShiftAndWallDirtySimultaneous_ReportsWallCoordsAndMatchesFullRebuild()
        {
            // Moves SharedDatumZ and changes vertical seam wall bottom in the same dig without changing BaseSeamsV (kills M1).
            var g = new HeightGrid(new double[33 * 17], 33, 17, 0, 0, 1.0);
            g[16, 8] = -5.0;
            g[15, 8] = double.NaN;
            TerrainTilePyramid p = Run(g, tileSize: 16, levels: 2, eps: 0.1);
            TerrainTile eastBefore = p.GetTile(1, 0, 0);

            g[15, 8] = 2.0;
            TerrainTileUpdateResult r = p.UpdateRegion(15, 8, 15, 8);
            Assert.Equal(TerrainTilePyramidStatus.Ok, r.Status);
            Assert.True(r.SharedDatumChanged);
            Assert.Equal(0, r.ChangedSeams);
            Assert.Equal(new[] { new Index3i(0, 0, 0), new Index3i(0, 0, 1) }, r.RebuiltTileCoords);
            Assert.Equal(new[] { new Index3i(0, 0, 0), new Index3i(1, 0, 0), new Index3i(0, 0, 1), new Index3i(1, 0, 1) }, r.RebuiltWallTileCoords);
            Assert.Equal(r.RebuiltWallMeshes, r.RebuiltWallTileCoords.Count);
            Assert.Same(eastBefore.SurfaceMesh, p.GetTile(1, 0, 0).SurfaceMesh);
            Assert.NotSame(eastBefore.MeshWithWalls, p.GetTile(1, 0, 0).MeshWithWalls);
            AssertBitIdenticalToFullRebuild(p, g, 16, 2, 0.1);

            // Turning an entire tile from HasData=true to HasData=false reports it in RebuiltWallTileCoords too.
            var gDrop = new HeightGrid(new double[33 * 17], 33, 17, 0, 0, 1.0);
            TerrainTilePyramid pDrop = Run(gDrop, tileSize: 16, levels: 1, eps: 0.1);
            for (int j = 0; j < 17; ++j)
                for (int i = 0; i <= 15; ++i)
                    gDrop[i, j] = double.NaN;
            TerrainTileUpdateResult rDrop = pDrop.UpdateRegion(0, 0, 15, 16);
            Assert.Equal(TerrainTilePyramidStatus.Ok, rDrop.Status);
            Assert.False(pDrop.GetTile(0, 0, 0).HasData);
            Assert.Contains(new Index3i(0, 0, 0), rDrop.RebuiltTileCoords);
            Assert.Contains(new Index3i(0, 0, 0), rDrop.RebuiltWallTileCoords);
            Assert.Equal(rDrop.RebuiltWallMeshes, rDrop.RebuiltWallTileCoords.Count);
            AssertBitIdenticalToFullRebuild(pDrop, gDrop, 16, 1, 0.1);

            // Mirror on east tile (1,0) so west tile (0,0) is wallDirty-only: verifies canonical (level, tileY, tileX) order.
            var gEast = new HeightGrid(new double[33 * 17], 33, 17, 0, 0, 1.0);
            gEast[16, 8] = -5.0;
            gEast[17, 8] = double.NaN;
            TerrainTilePyramid pEast = Run(gEast, tileSize: 16, levels: 2, eps: 0.1);
            gEast[17, 8] = 2.0;
            TerrainTileUpdateResult rEast = pEast.UpdateRegion(17, 8, 17, 8);
            Assert.Equal(TerrainTilePyramidStatus.Ok, rEast.Status);
            Assert.True(rEast.SharedDatumChanged);
            Assert.Equal(0, rEast.ChangedSeams);
            Assert.Equal(new[] { new Index3i(1, 0, 0), new Index3i(1, 0, 1) }, rEast.RebuiltTileCoords);
            Assert.Equal(new[] { new Index3i(0, 0, 0), new Index3i(1, 0, 0), new Index3i(0, 0, 1), new Index3i(1, 0, 1) }, rEast.RebuiltWallTileCoords);
            AssertBitIdenticalToFullRebuild(pEast, gEast, 16, 2, 0.1);
        }

        [Fact]
        public void UpdateRegion_EastAndNorthStripBoundaryEdit_RecomputesSeamAndMatchesFullRebuild()
        {
            // Pin datum at +/-5 so editing gx+1=17 or gy+1=17 does not shift SharedDatumZ (kills M6).
            var g = new HeightGrid(new double[33 * 33], 33, 33, 0, 0, 1.0);
            g[0, 32] = 5.0;
            g[0, 31] = -5.0;
            TerrainTilePyramid p = Run(g, tileSize: 16, levels: 2, eps: 0.1);

            // Column gx+1=17 is strictly east of vertical seam x=16 and outside west tile (0,0) [0..16].
            g[17, 8] = 2.0;
            TerrainTileUpdateResult rV = p.UpdateRegion(17, 8, 17, 8);
            Assert.Equal(TerrainTilePyramidStatus.Ok, rV.Status);
            Assert.False(rV.SharedDatumChanged);
            Assert.True(rV.RebuiltSeams >= 2);
            Assert.True(rV.ChangedSeams >= 1);
            Assert.Contains(new Index3i(0, 0, 0), rV.RebuiltTileCoords);
            AssertBitIdenticalToFullRebuild(p, g, 16, 2, 0.1);

            // Row gy+1=17 is strictly north of horizontal seam y=16 and outside south tile (1,0) [0..16].
            g[24, 17] = 2.0;
            TerrainTileUpdateResult rH = p.UpdateRegion(24, 17, 24, 17);
            Assert.Equal(TerrainTilePyramidStatus.Ok, rH.Status);
            Assert.False(rH.SharedDatumChanged);
            Assert.True(rH.RebuiltSeams >= 2);
            Assert.True(rH.ChangedSeams >= 1);
            Assert.Contains(new Index3i(1, 0, 0), rH.RebuiltTileCoords);
            AssertBitIdenticalToFullRebuild(p, g, 16, 2, 0.1);
        }

        [Fact]
        public void UpdateRegion_CancelCornerThenDigFarCorner_RebuildsOnlyCornerTiles()
        {
            // Pin datum in tile (0,3) so corner digs of +/-2.5 do not shift SharedDatumZ.
            var g = new HeightGrid(new double[65 * 65], 65, 65, 0, 0, 1.0);
            g[0, 64] = 10.0;
            g[0, 63] = -10.0;
            TerrainTilePyramid p = Run(g, tileSize: 16, levels: 2, eps: 0.15);
            TerrainTile untouchedMid = p.GetTile(1, 1, 0);

            for (int j = 2; j <= 4; ++j)
                for (int i = 2; i <= 4; ++i)
                    g[i, j] -= 2.5;
            p.CancelF = () => true;
            Assert.Equal(TerrainTilePyramidStatus.Cancelled, p.UpdateRegion(2, 2, 4, 4).Status);
            Assert.Equal(1, p.PendingBoxCount);

            p.CancelF = null;
            for (int j = 60; j <= 62; ++j)
                for (int i = 60; i <= 62; ++i)
                    g[i, j] -= 2.5;
            TerrainTileUpdateResult r = p.UpdateRegion(60, 60, 62, 62);
            Assert.Equal(TerrainTilePyramidStatus.Ok, r.Status);
            Assert.Equal(0, p.PendingBoxCount);
            Assert.False(r.SharedDatumChanged);
            Assert.Equal(0, r.RebuiltSeams);
            Assert.Equal(4, r.RebuiltTiles);
            var expected = new[] { new Index3i(0, 0, 0), new Index3i(3, 3, 0), new Index3i(0, 0, 1), new Index3i(3, 3, 1) };
            Assert.Equal(expected, r.RebuiltTileCoords);
            Assert.Equal(expected, r.RebuiltWallTileCoords);
            Assert.Same(untouchedMid, p.GetTile(1, 1, 0));
            AssertBitIdenticalToFullRebuild(p, g, 16, 2, 0.15);

            TerrainTileUpdateResult rAfter = p.UpdateRegion(-5, -5, -1, -1);
            Assert.Equal(TerrainTilePyramidStatus.Ok, rAfter.Status);
            Assert.Equal(0, rAfter.RebuiltTiles);
        }

        [Fact]
        public void UpdateRegion_PendingBoxesBeyondLimit_MergesLeastAddedAreaAndMatchesFullRebuild()
        {
            var g = new HeightGrid(new double[129 * 129], 129, 129, 0, 0, 1.0);
            g[4, 128] = 5.0;
            g[5, 128] = -5.0;
            TerrainTilePyramid p = Run(g, tileSize: 8, levels: 1, eps: 0.25);
            p.MaxPendingBoxesOverride = 16;

            var sites = new (int x, int y)[] {
                (2, 2), (2, 10),
                (36, 4), (68, 4), (100, 4),
                (4, 44), (36, 44), (68, 44), (100, 44),
                (4, 84), (36, 84), (68, 84), (100, 84),
                (4, 124), (36, 124), (68, 124),
                // Beyond MaxPendingBoxesOverride (16):
                (124, 124), (124, 4), (124, 44),
            };
            p.CancelF = () => true;
            for (int k = 0; k < sites.Length; ++k) {
                var (x, y) = sites[k];
                g[x, y] = -1.5;
                Assert.Equal(TerrainTilePyramidStatus.Cancelled, p.UpdateRegion(x, y, x, y).Status);
                int expectedCount = Math.Min(k + 1, 16);
                Assert.Equal(expectedCount, p.PendingBoxCount);
            }

            p.CancelF = null;
            TerrainTileUpdateResult r = p.UpdateRegion(-5, -5, -1, -1);
            Assert.Equal(TerrainTilePyramidStatus.Ok, r.Status);
            Assert.Equal(0, p.PendingBoxCount);
            // Merging least-added-area pairs keeps rebuilt tiles tightly bounded (vs ~256 if opposite corners merged).
            Assert.True(r.RebuiltTiles <= 25, $"Expected <= 25 rebuilt tiles, got {r.RebuiltTiles}");
            AssertBitIdenticalToFullRebuild(p, g, 8, 1, 0.25, fullCheck: false);

            // Also verify the default MaxPendingBoxes (256) cap directly with 260 non-merging 1x1 cancelled digs.
            p.MaxPendingBoxesOverride = 0;
            p.CancelF = () => true;
            for (int k = 0; k < 260; ++k) {
                int x = 4 + 6 * (k % 17);
                int y = 4 + 6 * (k / 17);
                Assert.Equal(TerrainTilePyramidStatus.Cancelled, p.UpdateRegion(x, y, x, y).Status);
                Assert.Equal(Math.Min(k + 1, TerrainTilePyramid.MaxPendingBoxes), p.PendingBoxCount);
            }
            p.CancelF = null;
            Assert.True(p.Compute());
            Assert.Equal(0, p.PendingBoxCount);
        }

        [Fact]
        public void UpdateRegion_OverlappingAndNearbyPendingBoxes_MergeAndRebuildEachTileOnce()
        {
            var g = new HeightGrid(new double[49 * 49], 49, 49, 0, 0, 1.0);
            g[0, 48] = 10.0;
            g[0, 47] = -10.0;
            TerrainTilePyramid p = Run(g, tileSize: 16, levels: 2, eps: 0.15);

            // Part A: 3 overlapping cancelled boxes crossing vertical seam x=16 collapse into 1 box.
            p.CancelF = () => true;
            for (int k = 0; k < 3; ++k) {
                for (int j = 20 + k; j <= 24 + k; ++j)
                    for (int i = 14 + k; i <= 18 + k; ++i)
                        g[i, j] -= 1.0;
                Assert.Equal(TerrainTilePyramidStatus.Cancelled, p.UpdateRegion(14 + k, 20 + k, 18 + k, 24 + k).Status);
                Assert.Equal(1, p.PendingBoxCount);
            }
            p.CancelF = null;
            TerrainTileUpdateResult rA = p.UpdateRegion(-5, -5, -1, -1);
            Assert.Equal(TerrainTilePyramidStatus.Ok, rA.Status);
            Assert.Equal(0, p.PendingBoxCount);
            Assert.Equal(4, rA.RebuiltTiles);
            Assert.Equal(2, rA.RebuiltSeams);
            Assert.Equal(rA.RebuiltTileCoords.Count, rA.RebuiltTileCoords.Distinct().Count());
            Assert.Equal(rA.RebuiltWallTileCoords.Count, rA.RebuiltWallTileCoords.Distinct().Count());
            AssertBitIdenticalToFullRebuild(p, g, 16, 2, 0.15);

            // Part B: two nearby 3x3 digs (addedArea=6 <= min(18, 64)) merge eagerly; distant collinear 1x1 stays separate.
            p.CancelF = () => true;
            for (int j = 2; j <= 4; ++j)
                for (int i = 2; i <= 4; ++i)
                    g[i, j] -= 1.5;
            Assert.Equal(TerrainTilePyramidStatus.Cancelled, p.UpdateRegion(2, 2, 4, 4).Status);
            for (int j = 2; j <= 4; ++j)
                for (int i = 7; i <= 9; ++i)
                    g[i, j] -= 1.5;
            Assert.Equal(TerrainTilePyramidStatus.Cancelled, p.UpdateRegion(7, 2, 9, 4).Status);
            Assert.Equal(1, p.PendingBoxCount);

            g[40, 2] -= 1.5;
            Assert.Equal(TerrainTilePyramidStatus.Cancelled, p.UpdateRegion(40, 2, 40, 2).Status);
            Assert.Equal(2, p.PendingBoxCount);

            p.CancelF = null;
            TerrainTileUpdateResult rB = p.UpdateRegion(-5, -5, -1, -1);
            Assert.Equal(TerrainTilePyramidStatus.Ok, rB.Status);
            Assert.Equal(4, rB.RebuiltTiles);
            AssertBitIdenticalToFullRebuild(p, g, 16, 2, 0.15);

            // Part C: two separate boxes strictly inside tile (1,1) (outside 2-cell seam strips) rebuild it only once per level.
            p.CancelF = () => true;
            g[18, 18] -= 2.0;
            Assert.Equal(TerrainTilePyramidStatus.Cancelled, p.UpdateRegion(18, 18, 18, 18).Status);
            g[30, 30] -= 2.0;
            Assert.Equal(TerrainTilePyramidStatus.Cancelled, p.UpdateRegion(30, 30, 30, 30).Status);
            Assert.Equal(2, p.PendingBoxCount);

            p.CancelF = null;
            TerrainTileUpdateResult rC = p.UpdateRegion(-5, -5, -1, -1);
            Assert.Equal(TerrainTilePyramidStatus.Ok, rC.Status);
            Assert.Equal(2, rC.RebuiltTiles);
            Assert.Equal(new[] { new Index3i(1, 1, 0), new Index3i(1, 1, 1) }, rC.RebuiltTileCoords);
            AssertBitIdenticalToFullRebuild(p, g, 16, 2, 0.15);
        }

        [Fact]
        public void UpdateRegion_DatumShiftWithTwoDistantBoxes_UpdatesOriginsAndPreservesWallOrder()
        {
            HeightGrid g = HillsAndCliffs(49, 49);
            TerrainTilePyramid p = Run(g, tileSize: 16, levels: 2, eps: 0.15);
            TerrainTile midBefore = p.GetTile(1, 1, 0);

            g[2, 2] = -200.0;
            p.CancelF = () => true;
            Assert.Equal(TerrainTilePyramidStatus.Cancelled, p.UpdateRegion(2, 2, 2, 2).Status);
            Assert.Equal(1, p.PendingBoxCount);

            p.CancelF = null;
            g[46, 46] = 300.0;
            TerrainTileUpdateResult r = p.UpdateRegion(46, 46, 46, 46);
            Assert.Equal(TerrainTilePyramidStatus.Ok, r.Status);
            Assert.True(r.SharedDatumChanged);
            Assert.Equal(0, p.PendingBoxCount);
            Assert.Equal(4, r.RebuiltTiles);
            var expected = new[] { new Index3i(0, 0, 0), new Index3i(2, 2, 0), new Index3i(0, 0, 1), new Index3i(2, 2, 1) };
            Assert.Equal(expected, r.RebuiltTileCoords);
            Assert.Equal(expected, r.RebuiltWallTileCoords);
            Assert.Same(midBefore.SurfaceMesh, p.GetTile(1, 1, 0).SurfaceMesh);
            Assert.Same(midBefore.MeshWithWalls, p.GetTile(1, 1, 0).MeshWithWalls);
            Assert.Equal(p.SharedDatumZ, p.GetTile(1, 1, 0).TileOrigin.z);
            AssertBitIdenticalToFullRebuild(p, g, 16, 2, 0.15);
        }

        [Fact]
        public void UpdateRegion_RejectedUpfrontInvalidCalls_KeepNoBox()
        {
            HeightGrid g = HillsAndCliffs(49, 49);
            TerrainTilePyramid p = Run(g, tileSize: 16, levels: 2, eps: 0.15);
            double[] origZ = g.Z;

            Assert.Equal(TerrainTilePyramidStatus.InvalidInput, p.UpdateRegion(5, 0, 4, 5).Status);
            Assert.Equal(0, p.PendingBoxCount);
            Assert.Equal(TerrainTilePyramidStatus.InvalidInput, p.UpdateRegion(new AxisAlignedBox2d(double.NaN, 0, 1, 1)).Status);
            Assert.Equal(0, p.PendingBoxCount);
            Assert.Equal(TerrainTilePyramidStatus.InvalidInput, p.UpdateRegion(AxisAlignedBox2d.Empty).Status);
            Assert.Equal(0, p.PendingBoxCount);

            p.TileSize = 8;
            Assert.Equal(TerrainTilePyramidStatus.InvalidInput, p.UpdateRegion(2, 2, 4, 4).Status);
            Assert.Equal(0, p.PendingBoxCount);
            p.TileSize = 16;

            g.Z = (double[])origZ.Clone();
            Assert.Equal(TerrainTilePyramidStatus.InvalidInput, p.UpdateRegion(2, 2, 4, 4).Status);
            Assert.Equal(0, p.PendingBoxCount);
            g.Z = origZ;

            Assert.Equal(0, p.UpdateRegion(-5, -5, -1, -1).RebuiltTiles);

            // With one pending box in (0,0), an upfront InvalidInput call for (2,2) leaves PendingBoxCount==1 and does not add (2,2).
            g[2, 2] -= 1.0;
            p.CancelF = () => true;
            Assert.Equal(TerrainTilePyramidStatus.Cancelled, p.UpdateRegion(2, 2, 2, 2).Status);
            Assert.Equal(1, p.PendingBoxCount);
            p.CancelF = null;
            p.TileSize = 8;
            Assert.Equal(TerrainTilePyramidStatus.InvalidInput, p.UpdateRegion(40, 40, 42, 42).Status);
            Assert.Equal(1, p.PendingBoxCount);
            p.TileSize = 16;
            TerrainTileUpdateResult rDrain = p.UpdateRegion(-5, -5, -1, -1);
            Assert.Equal(TerrainTilePyramidStatus.Ok, rDrain.Status);
            Assert.DoesNotContain(new Index3i(2, 2, 0), rDrain.RebuiltTileCoords);
            Assert.Contains(new Index3i(0, 0, 0), rDrain.RebuiltTileCoords);
        }
    }
}
#pragma warning restore G3EXP006
