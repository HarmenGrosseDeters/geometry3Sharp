// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    public class TerrainContoursTests
    {
        static DMesh3 GridMesh(int nx, int ny, double dx, Func<int, int, double> zFn, Func<int, int, bool> skipCell = null)
        {
            var mesh = new DMesh3();
            var vid = new int[nx, ny];
            for (int j = 0; j < ny; ++j)
                for (int i = 0; i < nx; ++i)
                    vid[i, j] = mesh.AppendVertex(new Vector3d(i * dx, j * dx, zFn(i, j)));
            for (int j = 0; j < ny - 1; ++j)
                for (int i = 0; i < nx - 1; ++i) {
                    if (skipCell != null && skipCell(i, j)) continue;
                    int a = vid[i, j], b = vid[i + 1, j], c = vid[i + 1, j + 1], d = vid[i, j + 1];
                    mesh.AppendTriangle(a, b, c);
                    mesh.AppendTriangle(a, c, d);
                }
            return mesh;
        }

        static double SignedAreaXY(IReadOnlyList<Vector3d> pts)
        {
            double a = 0.0;
            for (int i = 0; i < pts.Count; ++i) {
                Vector3d p = pts[i], q = pts[(i + 1) % pts.Count];
                a += p.x * q.y - q.x * p.y;
            }
            return 0.5 * a;
        }

        static bool ProperSegmentCross2d(Vector2d a, Vector2d b, Vector2d c, Vector2d d)
        {
            int o1 = ExactPredicates.Orient2d(a, b, c);
            int o2 = ExactPredicates.Orient2d(a, b, d);
            int o3 = ExactPredicates.Orient2d(c, d, a);
            int o4 = ExactPredicates.Orient2d(c, d, b);
            return (o1 * o2 < 0) && (o3 * o4 < 0);
        }

        // Independent property checks for Z-up height fields without vertical walls.
        static void AssertContourInvariants(DMesh3 mesh, TerrainContours tc, bool checkCrossLevels = true)
        {
            Assert.Equal(TerrainContoursStatus.Ok, tc.Status);
            Assert.Equal("", tc.Message);

            // Collect boundary edges (undirected) and strictly-crossing edges per level.
            var boundaryEdges = new List<(Vector2d a, Vector2d b)>();
            foreach (int eid in mesh.EdgeIndices()) {
                if (mesh.IsBoundaryEdge(eid)) {
                    Index2i ev = mesh.GetEdgeV(eid);
                    boundaryEdges.Add((mesh.GetVertex(ev.a).xy, mesh.GetVertex(ev.b).xy));
                }
            }

            // Collect all segments across all levels to verify zero self- or cross-level intersections.
            var allSegs = new List<(double level, int lineIdx, int segIdx, Vector2d a, Vector2d b)>();

            for (int li = 0; li < tc.Lines.Count; ++li) {
                TerrainContourLine line = tc.Lines[li];
                Assert.True(line.Closed ? line.Points.Count >= 3 : line.Points.Count >= 2,
                    $"Line {li} at level {line.Level} has too few points ({line.Points.Count}, closed={line.Closed})");

                for (int k = 0; k < line.Points.Count; ++k) {
                    Vector3d pt = line.Points[k];
                    Assert.Equal(line.Level, pt.z);
                    if (k > 0)
                        Assert.NotEqual(line.Points[k - 1], pt);
                }
                if (line.Closed)
                    Assert.NotEqual(line.Points[0], line.Points[line.Points.Count - 1]);

                int segCount = line.Closed ? line.Points.Count : line.Points.Count - 1;
                for (int s = 0; s < segCount; ++s) {
                    Vector2d a = line.Points[s].xy;
                    Vector2d b = line.Points[(s + 1) % line.Points.Count].xy;
                    Assert.NotEqual(a, b);
                    allSegs.Add((line.Level, li, s, a, b));
                }

                // Open endpoints must lie on a boundary edge of the mesh or a hole.
                if (!line.Closed) {
                    Assert.True(PointOnAnySegment(line.Points[0].xy, boundaryEdges, 1e-10),
                        $"Open contour start {line.Points[0]} not on boundary");
                    Assert.True(PointOnAnySegment(line.Points[line.Points.Count - 1].xy, boundaryEdges, 1e-10),
                        $"Open contour end {line.Points[line.Points.Count - 1]} not on boundary");
                }
            }

            // No segment crosses any other segment (same line, same level, or another level).
            for (int i = 0; i < allSegs.Count; ++i) {
                for (int j = i + 1; j < allSegs.Count; ++j) {
                    if (!checkCrossLevels && allSegs[i].level != allSegs[j].level) continue;
                    Assert.False(ProperSegmentCross2d(allSegs[i].a, allSegs[i].b, allSegs[j].a, allSegs[j].b),
                        $"Segments cross: level {allSegs[i].level} vs {allSegs[j].level}");
                }
            }

            // Every strictly crossing mesh edge (zLo < L < zHi) must appear exactly once at level L.
            foreach (double level in tc.ComputedLevels) {
                var expectedStrictPts = new List<Vector3d>();
                foreach (int eid in mesh.EdgeIndices()) {
                    Index2i ev = mesh.GetEdgeV(eid);
                    Vector3d pa = mesh.GetVertex(ev.a), pb = mesh.GetVertex(ev.b);
                    if ((pa.z < level && pb.z > level) || (pb.z < level && pa.z > level)) {
                        Vector3d pLo = pa.z < pb.z ? pa : pb;
                        Vector3d pHi = pa.z < pb.z ? pb : pa;
                        double t = (level - pLo.z) / (pHi.z - pLo.z);
                        expectedStrictPts.Add(new Vector3d(pLo.x + t * (pHi.x - pLo.x), pLo.y + t * (pHi.y - pLo.y), level));
                    }
                }
                var levelLines = tc.Lines.Where(l => l.Level == level).ToList();
                foreach (Vector3d ep in expectedStrictPts) {
                    int hits = 0;
                    foreach (var ln in levelLines)
                        foreach (var pt in ln.Points)
                            if (pt == ep) hits++;
                    Assert.Equal(1, hits);
                }
            }
        }

        static bool PointOnAnySegment(Vector2d p, List<(Vector2d a, Vector2d b)> segs, double tol)
        {
            foreach (var (a, b) in segs) {
                Vector2d ab = b - a;
                double lenSq = ab.LengthSquared;
                if (lenSq == 0.0) continue;
                double t = (p - a).Dot(ab) / lenSq;
                if (t < -1e-9 || t > 1.0 + 1e-9) continue;
                Vector2d proj = a + Math.Max(0.0, Math.Min(1.0, t)) * ab;
                if (p.Distance(proj) <= tol) return true;
            }
            return false;
        }

        [Fact]
        public void Plane_Sloped_ProducesOpenLinesWithHigherGroundOnLeft()
        {
            // z = 2*x + y on [0, 4] x [0, 4], z in [0, 12]
            DMesh3 plane = GridMesh(5, 5, 1.0, (i, j) => 2.0 * i + j);
            var tc = new TerrainContours(plane) { Interval = 2.0, Base = 0.0 };
            Assert.True(tc.Compute());
            AssertContourInvariants(plane, tc);

            // Levels 2, 4, 6, 8, 10 (level 12 only touches corner (4,4), so no line at 12)
            Assert.Equal(5, tc.Lines.Count);
            foreach (var ln in tc.Lines) {
                Assert.False(ln.Closed);
                foreach (Vector3d p in ln.Points) {
                    Assert.Equal(ln.Level, 2.0 * p.x + p.y, 12);
                }
                // Gradient is (+2, +1); left normal of dir = (-dir.y, dir.x), so higher ground on left means (-dir.y)*2 + dir.x*1 > 0.
                Vector2d dir = ln.Points[ln.Points.Count - 1].xy - ln.Points[0].xy;
                Vector2d left = new Vector2d(-dir.y, dir.x);
                Assert.True(left.x * 2.0 + left.y * 1.0 > 0.0, $"Expected higher ground on left, dir={dir}, left={left}");
            }
        }

        [Fact]
        public void Cone_ClosedLoopsCCW_AndPeakTouchingLevelGivesNoLine()
        {
            // Cone centered at (5,5) with height 10 - r, peak at z=10
            DMesh3 cone = GridMesh(11, 11, 1.0, (i, j) => {
                double r = Math.Sqrt((i - 5.0) * (i - 5.0) + (j - 5.0) * (j - 5.0));
                return Math.Max(0.0, 10.0 - r);
            });
            var tc = new TerrainContours(cone) { Levels = new[] { 6.0, 8.0, 10.0 } };
            Assert.True(tc.Compute());
            AssertContourInvariants(cone, tc);

            // Levels 6 and 8 produce one CCW closed loop each; peak at 10 gives NO line.
            Assert.Equal(2, tc.Lines.Count);
            Assert.All(tc.Lines, l => {
                Assert.True(l.Closed);
                Assert.True(SignedAreaXY(l.Points) > 0.0, "Hill contour must be CCW (higher ground on left)");
            });
            Assert.DoesNotContain(tc.Lines, l => l.Level == 10.0);
        }

        [Fact]
        public void Saddle_LevelThroughSaddleVertex_NoJunctionsNoSelfCrossing()
        {
            // 1) Classic hyperbolic saddle z = (x - 2)^2 - (y - 2)^2 on [0,4]^2, saddle vertex at (2,2,0).
            DMesh3 saddle = GridMesh(5, 5, 1.0, (i, j) => (i - 2.0) * (i - 2.0) - (j - 2.0) * (j - 2.0));
            var tc = new TerrainContours(saddle) { Levels = new[] { -1.0, 0.0, 1.0 } };
            Assert.True(tc.Compute());
            AssertContourInvariants(saddle, tc);
            var level0 = tc.Lines.Where(l => l.Level == 0.0).ToList();
            Assert.Equal(2, level0.Count);
            // Both lines at level 0 touch the saddle vertex (2,2,0) without crossing.
            Assert.All(level0, l => Assert.Contains(new Vector3d(2.0, 2.0, 0.0), l.Points));

            // 2) Figure-8 saddle: two hills touching at a single saddle vertex at z = 5, surrounded by z = 0.
            // Grid 5x3: hill1 peak at (1,1)=6, hill2 peak at (3,1)=6, saddle at (2,1)=5, perimeter=0.
            DMesh3 fig8 = GridMesh(5, 3, 1.0, (i, j) => {
                if (j == 1 && (i == 1 || i == 3)) return 6.0;
                if (j == 1 && i == 2) return 5.0;
                return 0.0;
            });
            var tc8 = new TerrainContours(fig8) { Levels = new[] { 5.0 } };
            Assert.True(tc8.Compute());
            AssertContourInvariants(fig8, tc8);
            // Decomposed into two simple CCW closed loops, each touching the saddle vertex (2,1,5) once.
            Assert.Equal(2, tc8.Lines.Count);
            Assert.All(tc8.Lines, l => {
                Assert.True(l.Closed);
                Assert.True(SignedAreaXY(l.Points) > 0.0);
                Assert.Equal(1, l.Points.Count(p => p == new Vector3d(2.0, 1.0, 5.0)));
            });
        }

        [Fact]
        public void Plateau_FlatAtLevel_EmitsRimLineAndFlatPitBottomEmitsNoLine()
        {
            // Flat plateau at z = 5 on [2,4]x[2,4], surrounded by z = 0 on outer ring.
            DMesh3 plateau = GridMesh(7, 7, 1.0, (i, j) =>
                (i >= 2 && i <= 4 && j >= 2 && j <= 4) ? 5.0 : 0.0);
            var tcPlat = new TerrainContours(plateau) { Levels = new[] { 5.0 } };
            Assert.True(tcPlat.Compute());
            AssertContourInvariants(plateau, tcPlat);
            Assert.Single(tcPlat.Lines);
            Assert.True(tcPlat.Lines[0].Closed);
            // Rim of [2,4]x[2,4] has exact enclosed area 4.0 and CCW orientation (plateau on left).
            Assert.Equal(4.0, SignedAreaXY(tcPlat.Lines[0].Points), 12);

            // Flat pit bottom at z = 2 on [2,4]x[2,4], surrounded by z = 10 on outer ring.
            DMesh3 pit = GridMesh(7, 7, 1.0, (i, j) =>
                (i >= 2 && i <= 4 && j >= 2 && j <= 4) ? 2.0 : 10.0);
            var tcPit = new TerrainContours(pit) { Levels = new[] { 2.0, 6.0 } };
            Assert.True(tcPit.Compute());
            AssertContourInvariants(pit, tcPit);
            // Level 2 (flat pit bottom): NO line. Level 6: 1 CW closed loop (higher ground outside -> on left!).
            Assert.Single(tcPit.Lines);
            Assert.Equal(6.0, tcPit.Lines[0].Level);
            Assert.True(tcPit.Lines[0].Closed);
            Assert.True(SignedAreaXY(tcPit.Lines[0].Points) < 0.0, "Pit contour must be CW (higher outer ground on left)");
        }

        [Fact]
        public void Ridge_1DKnifeEdgeAntennaAndBridgeAtLevel_NoZeroAreaSelfOverlaps()
        {
            // 1) 3-vertex 1D knife-edge ridge at z = 5 surrounded by z = 0 -> NO line.
            DMesh3 knife = GridMesh(7, 5, 1.0, (i, j) =>
                (j == 2 && i >= 2 && i <= 4) ? 5.0 : 0.0);
            var tcKnife = new TerrainContours(knife) { Levels = new[] { 5.0 } };
            Assert.True(tcKnife.Compute());
            AssertContourInvariants(knife, tcKnife);
            Assert.Empty(tcKnife.Lines);

            // 2) Plateau [1,2]x[1,2] at z = 5 with pure 1D antenna (2,1)-(3,1)-(4,1) at z = 5 (no flat triangle with diagonals) -> clean plateau rim of area 1.
            DMesh3 antenna = GridMesh(7, 5, 1.0, (i, j) => {
                if (i >= 1 && i <= 2 && j >= 1 && j <= 2) return 5.0;
                if (j == 1 && (i == 3 || i == 4)) return 5.0;
                return 0.0;
            });
            var tcAnt = new TerrainContours(antenna) { Levels = new[] { 5.0 } };
            Assert.True(tcAnt.Compute());
            AssertContourInvariants(antenna, tcAnt);
            Assert.Single(tcAnt.Lines);
            Assert.True(tcAnt.Lines[0].Closed);
            Assert.Equal(1.0, SignedAreaXY(tcAnt.Lines[0].Points), 12);

            // 3) Two plateaus [1,2]x[1,2] and [4,5]x[1,2] at z = 5 linked by bridge vertex (3,1) at z = 5:
            //    edge (2,1)-(3,1) is a pure 1D bridge (< 5 on both sides) while ((3,1),(4,1),(4,2)) is a flat triangle on the right plateau (area 0.5).
            //    Cancelling the 1D bridge separates the two plateaus cleanly into two simple loops of areas 1.0 and 1.5.
            DMesh3 bridge = GridMesh(7, 4, 1.0, (i, j) => {
                if (i >= 1 && i <= 2 && j >= 1 && j <= 2) return 5.0;
                if (i >= 4 && i <= 5 && j >= 1 && j <= 2) return 5.0;
                if (i == 3 && j == 1) return 5.0;
                return 0.0;
            });
            var tcBr = new TerrainContours(bridge) { Levels = new[] { 5.0 } };
            Assert.True(tcBr.Compute());
            AssertContourInvariants(bridge, tcBr);
            Assert.Equal(2, tcBr.Lines.Count);
            double[] bridgeAreas = tcBr.Lines.Select(l => SignedAreaXY(l.Points)).OrderBy(a => a).ToArray();
            Assert.Equal(1.0, bridgeAreas[0], 12);
            Assert.Equal(1.5, bridgeAreas[1], 12);
        }

        [Fact]
        public void TerrainWithHole_OpenContoursEndOnHoleBoundary()
        {
            // Sloped plane z = x with a central hole [2,4]x[2,4] removed.
            DMesh3 holed = GridMesh(7, 7, 1.0, (i, j) => (double)i,
                skipCell: (i, j) => i >= 2 && i < 4 && j >= 2 && j < 4);
            var tc = new TerrainContours(holed) { Levels = new[] { 3.0 } };
            Assert.True(tc.Compute());
            AssertContourInvariants(holed, tc);

            // Level 3 is split into two open segments by the hole: y in [0,2] and y in [4,6].
            Assert.Equal(2, tc.Lines.Count);
            Assert.All(tc.Lines, l => Assert.False(l.Closed));
        }

        [Fact]
        public void VerticalWall_EmitsContourAlongWallWithHigherGroundOnLeft()
        {
            // Upper shelf x in [-2, 0] at z = 10; vertical wall at x = 0; lower floor x in [0, 2] at z = 0; y in [0, 4].
            var m = new DMesh3();
            int u00 = m.AppendVertex(new Vector3d(-2, 0, 10));
            int u01 = m.AppendVertex(new Vector3d(-2, 4, 10));
            int t0 = m.AppendVertex(new Vector3d(0, 0, 10));
            int t1 = m.AppendVertex(new Vector3d(0, 4, 10));
            int b0 = m.AppendVertex(new Vector3d(0, 0, 0));
            int b1 = m.AppendVertex(new Vector3d(0, 4, 0));
            int l00 = m.AppendVertex(new Vector3d(2, 0, 0));
            int l01 = m.AppendVertex(new Vector3d(2, 4, 0));

            // Upper shelf (CCW in XY)
            m.AppendTriangle(u00, t0, t1);
            m.AppendTriangle(u00, t1, u01);
            // Vertical wall connecting top (t0, t1) and bottom (b0, b1)
            m.AppendTriangle(t1, t0, b0);
            m.AppendTriangle(t1, b0, b1);
            // Lower floor (CCW in XY)
            m.AppendTriangle(b0, l00, l01);
            m.AppendTriangle(b0, l01, b1);

            var tc = new TerrainContours(m) { Levels = new[] { 5.0, 10.0 } };
            Assert.True(tc.Compute());
            Assert.Equal(2, tc.Lines.Count);
            foreach (var ln in tc.Lines) {
                Assert.False(ln.Closed);
                Assert.All(ln.Points, p => {
                    Assert.Equal(0.0, p.x, 12);
                    Assert.Equal(ln.Level, p.z, 12);
                });
                // Higher ground is x < 0, which lies to the left of +y direction.
                Assert.True(ln.Points[ln.Points.Count - 1].y > ln.Points[0].y);
            }
        }

        [Fact]
        public void MixedWinding_AndShuffledTrianglesAndVertices_AreBitIdentical()
        {
            DMesh3 baseMesh = GridMesh(9, 9, 1.0, (i, j) =>
                Math.Sin(i * 0.7) * 3.0 + Math.Cos(j * 0.6) * 2.5 + 0.4 * i);

            var tcBase = new TerrainContours(baseMesh) { Interval = 1.0, Base = 0.0 };
            Assert.True(tcBase.Compute());
            AssertContourInvariants(baseMesh, tcBase);

            // Shuffle vertex IDs, shuffle triangle insertion order, and flip half the triangles.
            var rng = new Random(3842);
            int[] vPerm = Enumerable.Range(0, baseMesh.VertexCount).OrderBy(_ => rng.Next()).ToArray();
            var invV = new int[vPerm.Length];
            var shuffled = new DMesh3();
            for (int i = 0; i < vPerm.Length; ++i) {
                invV[vPerm[i]] = shuffled.AppendVertex(baseMesh.GetVertex(vPerm[i]));
            }
            int[] tOrder = baseMesh.TriangleIndices().OrderBy(_ => rng.Next()).ToArray();
            for (int k = 0; k < tOrder.Length; ++k) {
                Index3i t = baseMesh.GetTriangle(tOrder[k]);
                if ((k & 1) == 0)
                    shuffled.AppendTriangle(invV[t.a], invV[t.b], invV[t.c]);
                else
                    shuffled.AppendTriangle(invV[t.a], invV[t.c], invV[t.b]);
            }

            var tcShuf = new TerrainContours(shuffled) { Interval = 1.0, Base = 0.0 };
            Assert.True(tcShuf.Compute());
            AssertLinesBitIdentical(tcBase.Lines, tcShuf.Lines);
        }

        [Fact]
        public void PowerOfTwoScaling_IsBitIdentical()
        {
            DMesh3 baseMesh = GridMesh(9, 9, 1.0, (i, j) =>
                0.5 * i + 0.25 * j + Math.Sin(i * 0.5) * Math.Cos(j * 0.5) * 4.0);
            var tcBase = new TerrainContours(baseMesh) { Interval = 0.5, Base = 0.25 };
            Assert.True(tcBase.Compute());
            Assert.NotEmpty(tcBase.Lines);

            foreach (int exp in new[] { -6, -2, 3, 10 }) {
                double s = Math.Pow(2.0, exp);
                double inv = Math.Pow(2.0, -exp);
                var scaled = new DMesh3(baseMesh);
                foreach (int vid in scaled.VertexIndices())
                    scaled.SetVertex(vid, scaled.GetVertex(vid) * s);

                var tcScaled = new TerrainContours(scaled) { Interval = 0.5 * s, Base = 0.25 * s };
                Assert.True(tcScaled.Compute());
                Assert.Equal(tcBase.Lines.Count, tcScaled.Lines.Count);
                for (int i = 0; i < tcBase.Lines.Count; ++i) {
                    Assert.Equal(BitConverter.DoubleToInt64Bits(tcBase.Lines[i].Level),
                        BitConverter.DoubleToInt64Bits(tcScaled.Lines[i].Level * inv));
                    Assert.Equal(tcBase.Lines[i].Closed, tcScaled.Lines[i].Closed);
                    Assert.Equal(tcBase.Lines[i].Points.Count, tcScaled.Lines[i].Points.Count);
                    for (int k = 0; k < tcBase.Lines[i].Points.Count; ++k) {
                        Vector3d a = tcBase.Lines[i].Points[k];
                        Vector3d b = tcScaled.Lines[i].Points[k] * inv;
                        Assert.Equal(BitConverter.DoubleToInt64Bits(a.x), BitConverter.DoubleToInt64Bits(b.x));
                        Assert.Equal(BitConverter.DoubleToInt64Bits(a.y), BitConverter.DoubleToInt64Bits(b.y));
                        Assert.Equal(BitConverter.DoubleToInt64Bits(a.z), BitConverter.DoubleToInt64Bits(b.z));
                    }
                }
            }
        }

        [Fact]
        public void UpAxis_YAndX_MatchPermutedZUpBitIdentically()
        {
            DMesh3 zMesh = GridMesh(6, 6, 1.0, (i, j) => 0.7 * i + 0.4 * j + ((i == 3 && j == 3) ? 4.0 : 0.0));
            var tcZ = new TerrainContours(zMesh) { Interval = 1.0, Base = 0.0, UpAxis = TerrainUpAxis.Z };
            Assert.True(tcZ.Compute());

            // Y-up: (u, v, h) = (z, x, y) -> original (x, y, z) = (v, h, u)
            var yMesh = new DMesh3(zMesh);
            foreach (int vid in yMesh.VertexIndices()) {
                Vector3d p = zMesh.GetVertex(vid);
                yMesh.SetVertex(vid, new Vector3d(p.y, p.z, p.x));
            }
            var tcY = new TerrainContours(yMesh) { Interval = 1.0, Base = 0.0, UpAxis = TerrainUpAxis.Y };
            Assert.True(tcY.Compute());
            Assert.Equal(tcZ.Lines.Count, tcY.Lines.Count);
            for (int i = 0; i < tcZ.Lines.Count; ++i) {
                Assert.Equal(tcZ.Lines[i].Level, tcY.Lines[i].Level);
                Assert.Equal(tcZ.Lines[i].Closed, tcY.Lines[i].Closed);
                Assert.Equal(tcZ.Lines[i].Points.Count, tcY.Lines[i].Points.Count);
                for (int k = 0; k < tcZ.Lines[i].Points.Count; ++k) {
                    Vector3d zp = tcZ.Lines[i].Points[k];
                    Vector3d yp = tcY.Lines[i].Points[k];
                    Assert.Equal(new Vector3d(zp.y, zp.z, zp.x), yp);
                }
            }

            // X-up: (u, v, h) = (y, z, x) -> original (x, y, z) = (h, u, v)
            var xMesh = new DMesh3(zMesh);
            foreach (int vid in xMesh.VertexIndices()) {
                Vector3d p = zMesh.GetVertex(vid);
                xMesh.SetVertex(vid, new Vector3d(p.z, p.x, p.y));
            }
            var tcX = new TerrainContours(xMesh) { Interval = 1.0, Base = 0.0, UpAxis = TerrainUpAxis.X };
            Assert.True(tcX.Compute());
            Assert.Equal(tcZ.Lines.Count, tcX.Lines.Count);
            for (int i = 0; i < tcZ.Lines.Count; ++i) {
                Assert.Equal(tcZ.Lines[i].Points.Count, tcX.Lines[i].Points.Count);
                for (int k = 0; k < tcZ.Lines[i].Points.Count; ++k) {
                    Vector3d zp = tcZ.Lines[i].Points[k];
                    Vector3d xp = tcX.Lines[i].Points[k];
                    Assert.Equal(new Vector3d(zp.z, zp.x, zp.y), xp);
                }
            }
        }

        [Fact]
        public void MaxLevelsBoundary_AndInvalidIntervalAndBase_RefusedCleanly()
        {
            // Heights in [0, 10] -> with Interval=1, Base=0, levels are 1..10 (10 levels).
            DMesh3 ramp = GridMesh(3, 3, 1.0, (i, j) => i * 5.0);

            var atCap = new TerrainContours(ramp) { Interval = 1.0, Base = 0.0, MaxLevels = 10 };
            Assert.True(atCap.Compute());
            Assert.Equal(10, atCap.ComputedLevels.Count);

            var overCap = new TerrainContours(ramp) { Interval = 1.0, Base = 0.0, MaxLevels = 9 };
            Assert.False(overCap.Compute());
            Assert.Equal(TerrainContoursStatus.InvalidInput, overCap.Status);
            Assert.Empty(overCap.Lines);

            foreach (double badInterval in new[] { 0.0, -1.0, double.NaN, double.PositiveInfinity }) {
                var tc = new TerrainContours(ramp) { Interval = badInterval };
                Assert.False(tc.Compute());
                Assert.Equal(TerrainContoursStatus.InvalidInput, tc.Status);
            }

            var badBase = new TerrainContours(ramp) { Interval = 1.0, Base = double.NaN };
            Assert.False(badBase.Compute());
            Assert.Equal(TerrainContoursStatus.InvalidInput, badBase.Status);

            var badExplicit = new TerrainContours(ramp) { Levels = new[] { 1.0, double.PositiveInfinity } };
            Assert.False(badExplicit.Compute());
            Assert.Equal(TerrainContoursStatus.InvalidInput, badExplicit.Status);

            var overExplicit = new TerrainContours(ramp) { Levels = new[] { 1.0, 2.0, 3.0 }, MaxLevels = 2 };
            Assert.False(overExplicit.Compute());
            Assert.Equal(TerrainContoursStatus.InvalidInput, overExplicit.Status);
        }

        [Fact]
        public void NonHeightField_NonFinite_ComputeTwice_ReuseAndCancellation()
        {
            // Overhang: two triangles overlapping in XY
            var overhang = new DMesh3();
            int a = overhang.AppendVertex(new Vector3d(0, 0, 0));
            int b = overhang.AppendVertex(new Vector3d(4, 0, 2));
            int c = overhang.AppendVertex(new Vector3d(0, 4, 2));
            int d = overhang.AppendVertex(new Vector3d(1, 1, 5));
            int e = overhang.AppendVertex(new Vector3d(5, 1, 6));
            int f = overhang.AppendVertex(new Vector3d(1, 5, 6));
            overhang.AppendTriangle(a, b, c);
            overhang.AppendTriangle(d, e, f);
            var tcOver = new TerrainContours(overhang) { Interval = 1.0 };
            Assert.False(tcOver.Compute());
            Assert.Equal(TerrainContoursStatus.NotHeightField, tcOver.Status);

            // Vertical-only mesh -> NotHeightField
            var vertOnly = new DMesh3();
            int va = vertOnly.AppendVertex(new Vector3d(0, 0, 0));
            int vb = vertOnly.AppendVertex(new Vector3d(0, 4, 0));
            int vc = vertOnly.AppendVertex(new Vector3d(0, 4, 4));
            vertOnly.AppendTriangle(va, vb, vc);
            var tcVert = new TerrainContours(vertOnly) { Interval = 1.0 };
            Assert.False(tcVert.Compute());
            Assert.Equal(TerrainContoursStatus.NotHeightField, tcVert.Status);

            // Non-finite used vertex -> NonFiniteCoordinate
            DMesh3 nanMesh = GridMesh(3, 3, 1.0, (i, j) => (i == 1 && j == 1) ? double.NaN : (double)i);
            var tcNan = new TerrainContours(nanMesh) { Interval = 1.0 };
            Assert.False(tcNan.Compute());
            Assert.Equal(TerrainContoursStatus.NonFiniteCoordinate, tcNan.Status);

            // Compute twice, cancel, then reuse on valid mesh -> bit-identical, no stale state.
            DMesh3 good = GridMesh(5, 5, 1.0, (i, j) => i + 0.5 * j);
            var tc = new TerrainContours(good) { Interval = 1.0 };
            Assert.True(tc.Compute());
            var first = tc.Lines.ToList();

            tc.CancelF = () => true;
            Assert.False(tc.Compute());
            Assert.Equal(TerrainContoursStatus.Cancelled, tc.Status);
            Assert.Empty(tc.Lines);

            tc.CancelF = () => false;
            Assert.True(tc.Compute());
            AssertLinesBitIdentical(first, tc.Lines);

            // ToCurve3 conversion check
            DCurve3 curve = tc.Lines[0].ToCurve3();
            Assert.Equal(tc.Lines[0].Closed, curve.Closed);
            Assert.Equal(tc.Lines[0].Points.Count, curve.VertexCount);
        }

        [Fact]
        public void Closed1DKnifeEdgeRing_AtLevel_ProducesNoLine_KillsM1()
        {
            // Closed 1D ring of vertices at z = 5 around an interior pit (z = 0) and surrounded by z = 0:
            // every triangle incident to a ring edge has its third vertex < 5, so opposite directed segments
            // must cancel via knifeMap (without knifeMap, 2 opposite-winding closed loops would survive).
            // Use a custom triangulation where ring edges form no flat triangles:
            // Inner center (0,0,0), 4 ring vertices at (±2,0,5) and (0,±2,5), 4 outer vertices at (±4,±4,0).
            var m = new DMesh3();
            int ctr = m.AppendVertex(new Vector3d(0, 0, 0));
            int r0 = m.AppendVertex(new Vector3d(2, 0, 5));
            int r1 = m.AppendVertex(new Vector3d(0, 2, 5));
            int r2 = m.AppendVertex(new Vector3d(-2, 0, 5));
            int r3 = m.AppendVertex(new Vector3d(0, -2, 5));
            int o0 = m.AppendVertex(new Vector3d(4, 4, 0));
            int o1 = m.AppendVertex(new Vector3d(-4, 4, 0));
            int o2 = m.AppendVertex(new Vector3d(-4, -4, 0));
            int o3 = m.AppendVertex(new Vector3d(4, -4, 0));

            // 4 inner triangles sloping down to ctr (z=0)
            m.AppendTriangle(ctr, r0, r1);
            m.AppendTriangle(ctr, r1, r2);
            m.AppendTriangle(ctr, r2, r3);
            m.AppendTriangle(ctr, r3, r0);
            // 4 outer triangles sloping down to outer corners (z=0)
            m.AppendTriangle(r0, o0, r1);
            m.AppendTriangle(r1, o1, r2);
            m.AppendTriangle(r2, o2, r3);
            m.AppendTriangle(r3, o3, r0);

            var tc = new TerrainContours(m) { Levels = new[] { 5.0 } };
            Assert.True(tc.Compute());
            Assert.Empty(tc.Lines);
        }

        [Fact]
        public void DisconnectedVerticalSheet_ReturnsNotHeightField_KillsM2()
        {
            // Valid horizontal shelf + disconnected floating vertical triangle with nonzero height span.
            var m = new DMesh3();
            int a = m.AppendVertex(new Vector3d(0, 0, 0));
            int b = m.AppendVertex(new Vector3d(4, 0, 2));
            int c = m.AppendVertex(new Vector3d(0, 4, 2));
            m.AppendTriangle(a, b, c);

            int va = m.AppendVertex(new Vector3d(10, 0, 0));
            int vb = m.AppendVertex(new Vector3d(10, 4, 0));
            int vc = m.AppendVertex(new Vector3d(10, 4, 5));
            m.AppendTriangle(va, vb, vc);

            var tc = new TerrainContours(m) { Interval = 1.0 };
            Assert.False(tc.Compute());
            Assert.Equal(TerrainContoursStatus.NotHeightField, tc.Status);
        }

        [Fact]
        public void DisjointOverlappingAabbTriangles_SeparatedOnlyBySecondTriangle_Succeeds_KillsM6()
        {
            // A = (0,0)-(2,1)-(0,2), B = (2.05,0)-(3,0)-(2.05,2) -> overlapping AABBs,
            // disjoint in XY, separated ONLY by edge (2.05,2)->(2.05,0) of B!
            var m = new DMesh3();
            int a0 = m.AppendVertex(new Vector3d(0, 0, 0));
            int a1 = m.AppendVertex(new Vector3d(2, 1, 2));
            int a2 = m.AppendVertex(new Vector3d(0, 2, 0));
            int b0 = m.AppendVertex(new Vector3d(2.05, 0, 0));
            int b1 = m.AppendVertex(new Vector3d(3, 0, 2));
            int b2 = m.AppendVertex(new Vector3d(2.05, 2, 2));
            m.AppendTriangle(a0, a1, a2);
            m.AppendTriangle(b0, b1, b2);

            Assert.Equal(0, TerrainVolumeDifference.XYOverlaps(m));
            var tc = new TerrainContours(m) { Levels = new[] { 1.0 } };
            Assert.True(tc.Compute());
            Assert.Equal(2, tc.Lines.Count);
        }

        [Fact]
        public void ThreePetalSaddle_ShuffledOrder_DecomposesBitIdentically_KillsM4()
        {
            // Center saddle (0,0,5) surrounded by 3 alternating high petals (z=8) and 3 low valleys (z=0),
            // enclosed by a z=0 perimeter -> single raw cycle touching (0,0,5) 3 times, decomposed into 3 simple CCW loops.
            var m = new DMesh3();
            int ctr = m.AppendVertex(new Vector3d(0, 0, 5));
            var ring = new int[6];
            var outer = new int[6];
            for (int k = 0; k < 6; ++k) {
                double ang = k * Math.PI / 3.0;
                double z = (k % 2 == 0) ? 8.0 : 0.0;
                ring[k] = m.AppendVertex(new Vector3d(2.0 * Math.Cos(ang), 2.0 * Math.Sin(ang), z));
                outer[k] = m.AppendVertex(new Vector3d(4.0 * Math.Cos(ang), 4.0 * Math.Sin(ang), 0.0));
            }
            for (int k = 0; k < 6; ++k) {
                int kn = (k + 1) % 6;
                m.AppendTriangle(ctr, ring[k], ring[kn]);
                m.AppendTriangle(ring[k], outer[k], outer[kn]);
                m.AppendTriangle(ring[k], outer[kn], ring[kn]);
            }

            var tcBase = new TerrainContours(m) { Levels = new[] { 5.0 } };
            Assert.True(tcBase.Compute());
            Assert.Equal(3, tcBase.Lines.Count);
            Assert.All(tcBase.Lines, l => {
                Assert.True(l.Closed);
                Assert.True(SignedAreaXY(l.Points) > 0.0);
                Assert.Equal(1, l.Points.Count(p => p == new Vector3d(0, 0, 5)));
            });

            // Reversed triangle order must produce bit-identical 3-loop decomposition.
            var rev = new DMesh3();
            foreach (int vid in m.VertexIndices()) rev.AppendVertex(m.GetVertex(vid));
            foreach (int tid in m.TriangleIndices().Reverse()) {
                Index3i t = m.GetTriangle(tid);
                rev.AppendTriangle(t.a, t.b, t.c);
            }
            var tcRev = new TerrainContours(rev) { Levels = new[] { 5.0 } };
            Assert.True(tcRev.Compute());
            AssertLinesBitIdentical(tcBase.Lines, tcRev.Lines);
        }

        [Fact]
        public void BuildLevels_ExtremeRangeAndNegativeZero_AndLerpSafeEndpointGuard()
        {
            // Extreme range [-1e308, +1e308] with Base = -1e308, Interval = 1e308 -> levels 0 and +1e308 (no spurious overflow!).
            var extreme = new DMesh3();
            int e0 = extreme.AppendVertex(new Vector3d(0, 0, -1e308));
            int e1 = extreme.AppendVertex(new Vector3d(2, 0, 1e308));
            int e2 = extreme.AppendVertex(new Vector3d(0, 2, 0.0));
            extreme.AppendTriangle(e0, e1, e2);
            var tcExt = new TerrainContours(extreme) { Interval = 1e308, Base = -1e308 };
            Assert.True(tcExt.Compute());
            Assert.Equal(2, tcExt.ComputedLevels.Count);
            Assert.Equal(0.0, tcExt.ComputedLevels[0]);
            Assert.Equal(1e308, tcExt.ComputedLevels[1]);
            // Check -0.0 normalization
            var tcNegZero = new TerrainContours(extreme) { Levels = new[] { -0.0 } };
            Assert.True(tcNegZero.Compute());
            Assert.Single(tcNegZero.ComputedLevels);
            Assert.Equal(BitConverter.DoubleToInt64Bits(0.0), BitConverter.DoubleToInt64Bits(tcNegZero.ComputedLevels[0]));

            // LerpSafe endpoint guard: |a| >> |b| with t rounding to 1.0 must stay inside [a, b] (never overshoot b!).
            var wide = new DMesh3();
            int w0 = wide.AppendVertex(new Vector3d(-1e16, 0, -1.0));
            int w1 = wide.AppendVertex(new Vector3d(1.5, 0, 1.0));
            int w2 = wide.AppendVertex(new Vector3d(1.5, 1.0, 1.0));
            wide.AppendTriangle(w0, w1, w2);
            double nearHi = BitConverter.Int64BitsToDouble(BitConverter.DoubleToInt64Bits(1.0) - 1);
            var tcWide = new TerrainContours(wide) { Levels = new[] { nearHi } };
            Assert.True(tcWide.Compute());
            Assert.Single(tcWide.Lines);
            Assert.All(tcWide.Lines[0].Points, p => Assert.True(p.x <= 1.5, $"Endpoint overshot x=1.5: {p.x}"));
        }

        [Fact]
        public void SimilarityAll2D_UnusedNaN_NonCompact_Flat_CapPin_MidRunCancel_AndSerialParallel()
        {
            // Pin default cap and MaxLevels < 1 refusal
            Assert.Equal(10000, TerrainContours.DefaultMaxLevels);
            DMesh3 flat = GridMesh(3, 3, 1.0, (i, j) => 5.0);
            var tcBadCap = new TerrainContours(flat) { MaxLevels = 0 };
            Assert.False(tcBadCap.Compute());
            Assert.Equal(TerrainContoursStatus.InvalidInput, tcBadCap.Status);
            // Flat mesh succeeds with 0 lines
            var tcFlat = new TerrainContours(flat) { Interval = 1.0 };
            Assert.True(tcFlat.Compute());
            Assert.Empty(tcFlat.Lines);

            // Unused NaN vertex + deleted vertex/triangle IDs (non-compact DMesh3)
            DMesh3 baseMesh = GridMesh(7, 7, 1.0, (i, j) => 0.5 * i + 0.3 * j + Math.Sin(i * 0.6) * 2.0);
            var tcBase = new TerrainContours(baseMesh) { Interval = 1.0, Base = 0.0 };
            Assert.True(tcBase.Compute());

            var nonCompact = new DMesh3(baseMesh);
            int unusedNan = nonCompact.AppendVertex(new Vector3d(double.NaN, double.PositiveInfinity, 0.0));
            int tempV = nonCompact.AppendVertex(new Vector3d(100, 100, 0));
            nonCompact.RemoveVertex(tempV);
            var tcNonCompact = new TerrainContours(nonCompact) { Interval = 1.0, Base = 0.0, CancelF = null };
            Assert.True(tcNonCompact.Compute());
            AssertLinesBitIdentical(tcBase.Lines, tcNonCompact.Lines);

            // Similarity.All2D() (UTM, 1e-3, 1e3, RotatedZ, RotatedZUtmMillimetre, 2^-10, 2^10)
            foreach (Similarity sim in Similarity.All2D()) {
                var tm = new DMesh3(baseMesh);
                foreach (int vid in tm.VertexIndices())
                    tm.SetVertex(vid, sim.Apply(tm.GetVertex(vid)));
                var tcSim = new TerrainContours(tm) {
                    Interval = sim.ApplyLength(1.0),
                    Base = sim.Translation.z
                };
                Assert.True(tcSim.Compute(), $"Failed on similarity {sim.Name}: {tcSim.Status} {tcSim.Message}");
                Assert.Equal(tcBase.Lines.Count, tcSim.Lines.Count);
                if (sim.IsExact) {
                    for (int i = 0; i < tcBase.Lines.Count; ++i) {
                        Assert.Equal(tcBase.Lines[i].Points.Count, tcSim.Lines[i].Points.Count);
                        for (int k = 0; k < tcBase.Lines[i].Points.Count; ++k) {
                            Vector3d inv = sim.Inverse(tcSim.Lines[i].Points[k]);
                            Assert.Equal(BitConverter.DoubleToInt64Bits(tcBase.Lines[i].Points[k].x), BitConverter.DoubleToInt64Bits(inv.x));
                            Assert.Equal(BitConverter.DoubleToInt64Bits(tcBase.Lines[i].Points[k].y), BitConverter.DoubleToInt64Bits(inv.y));
                            Assert.Equal(BitConverter.DoubleToInt64Bits(tcBase.Lines[i].Points[k].z), BitConverter.DoubleToInt64Bits(inv.z));
                        }
                    }
                } else {
                    double tol = 1e4 * sim.Resolution(10.0);
                    Assert.Equal(tcBase.Lines.Sum(l => l.Points.Count), tcSim.Lines.Sum(l => l.Points.Count));
                    foreach (var ln in tcSim.Lines)
                        foreach (var p in ln.Points)
                            Assert.True(Math.Abs(p.z - ln.Level) <= tol);
                }
            }

            // Cross-mesh reuse (A then B vs fresh B) and mid-run stateful cancellation
            DMesh3 meshB = GridMesh(5, 5, 1.0, (i, j) => 3.0 * i - j);
            var freshB = new TerrainContours(meshB) { Interval = 2.0, Base = 0.0 };
            Assert.True(freshB.Compute());

            tcBase.Terrain = meshB;
            tcBase.Interval = 2.0;
            tcBase.Base = 0.0;
            Assert.True(tcBase.Compute());
            AssertLinesBitIdentical(freshB.Lines, tcBase.Lines);

            // Mid-run stateful cancellation (triggers inside loop, not at entry)
            DMesh3 medium = GridMesh(35, 35, 1.0, (i, j) => i + j);
            int polls = 0;
            var tcCancel = new TerrainContours(medium) { Interval = 1.0, CancelF = () => ++polls > 4 };
            Assert.False(tcCancel.Compute());
            Assert.Equal(TerrainContoursStatus.Cancelled, tcCancel.Status);
            Assert.Empty(tcCancel.Lines);

            // Serial vs parallel bit-identity
            bool prevSerial = gParallel.SerialOnThisThread;
            try {
                gParallel.SerialOnThisThread = true;
                var tcSerial = new TerrainContours(medium) { Interval = 2.0 };
                Assert.True(tcSerial.Compute());
                gParallel.SerialOnThisThread = false;
                var tcParallel = new TerrainContours(medium) { Interval = 2.0 };
                Assert.True(tcParallel.Compute());
                AssertLinesBitIdentical(tcSerial.Lines, tcParallel.Lines);
            } finally {
                gParallel.SerialOnThisThread = prevSerial;
            }
        }

        static void AssertLinesBitIdentical(IReadOnlyList<TerrainContourLine> a, IReadOnlyList<TerrainContourLine> b)
        {
            Assert.Equal(a.Count, b.Count);
            for (int i = 0; i < a.Count; ++i) {
                Assert.Equal(BitConverter.DoubleToInt64Bits(a[i].Level), BitConverter.DoubleToInt64Bits(b[i].Level));
                Assert.Equal(a[i].Closed, b[i].Closed);
                Assert.Equal(a[i].Points.Count, b[i].Points.Count);
                for (int k = 0; k < a[i].Points.Count; ++k) {
                    Assert.Equal(BitConverter.DoubleToInt64Bits(a[i].Points[k].x), BitConverter.DoubleToInt64Bits(b[i].Points[k].x));
                    Assert.Equal(BitConverter.DoubleToInt64Bits(a[i].Points[k].y), BitConverter.DoubleToInt64Bits(b[i].Points[k].y));
                    Assert.Equal(BitConverter.DoubleToInt64Bits(a[i].Points[k].z), BitConverter.DoubleToInt64Bits(b[i].Points[k].z));
                }
            }
        }

        // random terrain on a jittered grid, heights in tenths
        static DMesh3 TenthsTerrain(int seed, out Random r)
        {
            r = new Random(seed);
            const int N = 7;
            var m = new DMesh3();
            for (int j = 0; j < N; ++j)
                for (int i = 0; i < N; ++i)
                    m.AppendVertex(new Vector3d(8 * i + r.Next(-2, 3), 8 * j + r.Next(-2, 3), r.Next(1, 14) / 10.0));
            for (int j = 0; j + 1 < N; ++j)
                for (int i = 0; i + 1 < N; ++i) {
                    int a = j * N + i;
                    foreach (Index3i t in new[] { new Index3i(a, a + 1, a + N + 1), new Index3i(a, a + N + 1, a + N) }) {
                        int k = r.Next(3);      // (any corner first)
                        m.AppendTriangle(t[k], t[(k + 1) % 3], t[(k + 2) % 3]);
                    }
                }
            return m;
        }

        [Theory]
        [InlineData(0.1)]
        [InlineData(0.3)]
        public void LevelsNextToVertexHeights_NoLineRepeatsAPoint(double interval)
        {
            int lines = 0;
            for (int seed = 0; seed < 60; ++seed) {
                var c = new TerrainContours(TenthsTerrain(seed, out _)) { Interval = interval, Base = (interval == 0.3) ? 0.1 : 0 };
                Assert.True(c.Compute(), c.Message);
                foreach (TerrainContourLine line in c.Lines) {
                    Assert.Equal(line.Points.Count, line.Points.Distinct().Count());
                    lines++;
                }
            }
            Assert.True(lines > 500);
        }

        [Fact]
        public void TerraceAtADecimalLevel_CountsAsAbove()
        {
            foreach (double unit in new[] { 1.0, Math.Pow(2, -30), Math.Pow(2, 40) })
                for (int k = 1; k <= 40; ++k) {
                    double z = k / 10.0;
                    var m = new DMesh3();      // rows at y = 0 (low), 1 and 2 (the terrace at z), 3 (high)
                    foreach (double h in new[] { z - 0.05, z, z, z + 0.05 })
                        for (int i = 0; i < 2; ++i) m.AppendVertex(new Vector3d(i * unit, (m.VertexCount / 2) * unit, h * unit));
                    for (int a = 0; a < 6; a += 2) { m.AppendTriangle(a, a + 1, a + 3); m.AppendTriangle(a, a + 3, a + 2); }
                    var c = new TerrainContours(m) { Interval = 0.1 * unit };
                    Assert.True(c.Compute(), c.Message);
                    TerrainContourLine line = Assert.Single(c.Lines);
                    Assert.All(line.Points, p => Assert.Equal(unit, p.y));      // (the rim towards the lower ground)
                }
        }

        [Theory]
        [InlineData(0)]
        [InlineData(1)]
        [InlineData(2)]
        public void ClosedRingThatWindsTwice_IsRefused_WhicheverEdgeIsFree(int first)
        {
            // every triangle has one free edge, at the same place in its corner order
            const int N = 32;      // two turns
            var m = new DMesh3();
            for (int i = 0; i < N; ++i) {
                double a = i * 4 * Math.PI / N;
                m.AppendVertex(new Vector3d(Math.Cos(a), Math.Sin(a), i));
                m.AppendVertex(new Vector3d(2 * Math.Cos(a), 2 * Math.Sin(a), i));
            }
            for (int i = 0; i < N; ++i) {
                int j = (i + 1) % N;
                foreach (Index3i t in new[] { new Index3i(2 * i + 1, 2 * j + 1, 2 * i), new Index3i(2 * j, 2 * i, 2 * j + 1) })
                    m.AppendTriangle(t[first], t[(first + 1) % 3], t[(first + 2) % 3]);
            }
            var c = new TerrainContours(m);
            Assert.False(c.Compute());
            Assert.Equal(TerrainContoursStatus.NotHeightField, c.Status);
            Assert.False(new TerrainProfile(m) { Path = new[] { new Vector2d(0, 0), new Vector2d(2, 1) } }.Compute());
        }

        [Fact]
        public void OverlapCheck_AgreesWithAllPairs()
        {
            int over = 0, clean = 0;
            for (int seed = 0; seed < 300; ++seed) {
                DMesh3 m = TenthsTerrain(seed, out Random r);
                if (seed % 3 == 0) m.RemoveTriangle(r.Next(m.TriangleCount));
                if (seed % 2 == 0) {
                    int v = r.Next(49);
                    m.SetVertex(v, m.GetVertex(v) + new Vector3d(r.Next(-9, 10), r.Next(-9, 10), 0));
                }
                if (seed % 5 == 0) {      // a loose triangle, on, beside or inside the terrain
                    Vector3d p = new Vector3d(r.Next(-20, 60), r.Next(-20, 60), 1);
                    m.AppendTriangle(m.AppendVertex(p), m.AppendVertex(p + new Vector3d(2, 0, 0)), m.AppendVertex(p + new Vector3d(0, 2, 0)));
                }
                bool overlap = TerrainVolumeDifference.XYOverlaps(m) > 0;
                if (overlap) over++; else clean++;
                Assert.Equal(!overlap, new TerrainContours(m).Compute());
                Assert.Equal(!overlap, new TerrainProfile(m) { Path = new[] { new Vector2d(0, 0), new Vector2d(9, 9) } }.Compute());
            }
            Assert.True(over > 60 && clean > 60);
        }
    }
}
