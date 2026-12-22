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
    /// <summary>
    /// Tests for <see cref="ExactMeshSweptVolume"/> (PR 1: exact translational swept volumes).
    /// Includes an independent inverse-polyline segment-vs-solid oracle using exact Orient3d/Orient2d
    /// predicates (zero shared code with ExactMeshSweptVolume).
    /// </summary>
    public class ExactMeshSweptVolumeTests
    {
        // ---------- Procedural mesh helpers ----------

        static DMesh3 MakeBox(double minX, double minY, double minZ, double maxX, double maxY, double maxZ)
        {
            var m = new DMesh3();
            int v0 = m.AppendVertex(new Vector3d(minX, minY, minZ));
            int v1 = m.AppendVertex(new Vector3d(maxX, minY, minZ));
            int v2 = m.AppendVertex(new Vector3d(maxX, maxY, minZ));
            int v3 = m.AppendVertex(new Vector3d(minX, maxY, minZ));
            int v4 = m.AppendVertex(new Vector3d(minX, minY, maxZ));
            int v5 = m.AppendVertex(new Vector3d(maxX, minY, maxZ));
            int v6 = m.AppendVertex(new Vector3d(maxX, maxY, maxZ));
            int v7 = m.AppendVertex(new Vector3d(minX, maxY, maxZ));

            // Bottom (-Z)
            m.AppendTriangle(v0, v2, v1); m.AppendTriangle(v0, v3, v2);
            // Top (+Z)
            m.AppendTriangle(v4, v5, v6); m.AppendTriangle(v4, v6, v7);
            // Front (-Y)
            m.AppendTriangle(v0, v1, v5); m.AppendTriangle(v0, v5, v4);
            // Back (+Y)
            m.AppendTriangle(v2, v3, v7); m.AppendTriangle(v2, v7, v6);
            // Left (-X)
            m.AppendTriangle(v3, v0, v4); m.AppendTriangle(v3, v4, v7);
            // Right (+X)
            m.AppendTriangle(v1, v2, v6); m.AppendTriangle(v1, v6, v5);
            return m;
        }

        static DMesh3 MakeUnitBox() => MakeBox(0, 0, 0, 1, 1, 1);

        static DMesh3 MakeInvertedBox(double minX, double minY, double minZ, double maxX, double maxY, double maxZ)
        {
            DMesh3 b = MakeBox(minX, minY, minZ, maxX, maxY, maxZ);
            foreach (int tid in b.TriangleIndices())
                b.ReverseTriOrientation(tid);
            return b;
        }

        static DMesh3 MakeExtrudedPolygonZ(Vector2d[] polyCCW, double z0, double z1)
        {
            // Extrude a simple CCW polygon via ear clipping for caps (supports concave polygons like L and U).
            int n = polyCCW.Length;
            var m = new DMesh3();
            var bot = new int[n];
            var top = new int[n];
            for (int i = 0; i < n; ++i) {
                bot[i] = m.AppendVertex(new Vector3d(polyCCW[i].x, polyCCW[i].y, z0));
                top[i] = m.AppendVertex(new Vector3d(polyCCW[i].x, polyCCW[i].y, z1));
            }
            for (int i = 0; i < n; ++i) {
                int j = (i + 1) % n;
                m.AppendTriangle(bot[i], bot[j], top[j]);
                m.AppendTriangle(bot[i], top[j], top[i]);
            }
            var remaining = Enumerable.Range(0, n).ToList();
            while (remaining.Count > 3) {
                bool clipped = false;
                for (int i = 0; i < remaining.Count; ++i) {
                    int ip = remaining[(i + remaining.Count - 1) % remaining.Count];
                    int ic = remaining[i];
                    int inext = remaining[(i + 1) % remaining.Count];
                    Vector2d a = polyCCW[ip], b = polyCCW[ic], c = polyCCW[inext];
                    if (ExactPredicates.Orient2d(a, b, c) <= 0) continue;
                    bool containsOther = false;
                    for (int k = 0; k < remaining.Count; ++k) {
                        int ik = remaining[k];
                        if (ik == ip || ik == ic || ik == inext) continue;
                        Vector2d p = polyCCW[ik];
                        if (ExactPredicates.Orient2d(a, b, p) >= 0
                            && ExactPredicates.Orient2d(b, c, p) >= 0
                            && ExactPredicates.Orient2d(c, a, p) >= 0) {
                            containsOther = true;
                            break;
                        }
                    }
                    if (!containsOther) {
                        m.AppendTriangle(top[ip], top[ic], top[inext]);
                        m.AppendTriangle(bot[ip], bot[inext], bot[ic]);
                        remaining.RemoveAt(i);
                        clipped = true;
                        break;
                    }
                }
                Assert.True(clipped, "polygon ear clipping failed");
            }
            m.AppendTriangle(top[remaining[0]], top[remaining[1]], top[remaining[2]]);
            m.AppendTriangle(bot[remaining[0]], bot[remaining[2]], bot[remaining[1]]);
            return m;
        }

        static DMesh3 MakeLShape() => MakeExtrudedPolygonZ(new[] {
            new Vector2d(0, 0), new Vector2d(2, 0), new Vector2d(2, 1),
            new Vector2d(1, 1), new Vector2d(1, 2), new Vector2d(0, 2)
        }, 0, 1);

        static DMesh3 MakeUChannel() => MakeExtrudedPolygonZ(new[] {
            new Vector2d(0, 0), new Vector2d(3, 0), new Vector2d(3, 3),
            new Vector2d(2, 3), new Vector2d(2, 1), new Vector2d(1, 1),
            new Vector2d(1, 3), new Vector2d(0, 3)
        }, 0, 1);

        static DMesh3 MakeHollowBox(double outer, double wall)
        {
            DMesh3 m = MakeBox(0, 0, 0, outer, outer, outer);
            DMesh3 cavity = MakeInvertedBox(wall, wall, wall, outer - wall, outer - wall, outer - wall);
            MeshEditor.Append(m, cavity);
            return m;
        }

        static double VolumeOf(DMesh3 m)
        {
            return MeshMeasurements.VolumeArea(m, m.TriangleIndices(), m.GetVertex).x;
        }

        static void AssertCleanResult(DMesh3 mesh)
        {
            Assert.NotNull(mesh);
            Assert.True(mesh.TriangleCount >= 4, "expected at least 4 triangles");
            Assert.True(mesh.IsClosed(), "result is not closed");
            Assert.True(ExactMeshBoolean.IsWindingClosed(mesh), "result is not winding-closed");
            foreach (int vid in mesh.VertexIndices()) {
                Vector3d v = mesh.GetVertex(vid);
                Assert.True(v.IsFinite, $"non-finite vertex {vid}: {v}");
            }
            string reason = MeshRobustRepair.NotCleanReason(mesh, checkSelfIntersections: true);
            if (reason == "self-intersections") {
                Assert.Empty(SolidBooleanPipeline.CrossingTrianglesOfAll(mesh));
            } else {
                Assert.Equal("", reason);
            }
        }

        static void AssertBitIdenticalScaled(DMesh3 reference, DMesh3 candidate, double scale)
        {
            Assert.Equal(reference.VertexCount, candidate.VertexCount);
            Assert.Equal(reference.TriangleCount, candidate.TriangleCount);
            var refV = reference.VertexIndices().ToArray();
            var canV = candidate.VertexIndices().ToArray();
            Assert.Equal(refV, canV);
            for (int i = 0; i < refV.Length; ++i) {
                Vector3d rv = reference.GetVertex(refV[i]) * scale;
                Vector3d cv = candidate.GetVertex(canV[i]);
                Assert.Equal(BitConverter.DoubleToInt64Bits(rv.x == 0 ? 0 : rv.x), BitConverter.DoubleToInt64Bits(cv.x == 0 ? 0 : cv.x));
                Assert.Equal(BitConverter.DoubleToInt64Bits(rv.y == 0 ? 0 : rv.y), BitConverter.DoubleToInt64Bits(cv.y == 0 ? 0 : cv.y));
                Assert.Equal(BitConverter.DoubleToInt64Bits(rv.z == 0 ? 0 : rv.z), BitConverter.DoubleToInt64Bits(cv.z == 0 ? 0 : cv.z));
            }
            var refT = reference.TriangleIndices().ToArray();
            var canT = candidate.TriangleIndices().ToArray();
            Assert.Equal(refT, canT);
            for (int i = 0; i < refT.Length; ++i)
                Assert.Equal(reference.GetTriangle(refT[i]), candidate.GetTriangle(canT[i]));
        }

        static int ConnectedShellCount(DMesh3 mesh)
        {
            var c = new MeshConnectedComponents(mesh);
            c.FindConnectedT();
            return c.Count;
        }

        // ---------- Independent Exact Inverse-Polyline Oracle (zero shared code with ExactMeshSweptVolume) ----------

        static readonly Vector3d[] OracleRayDirs = new[] {
            new Vector3d(1.0, 0.3719123, 0.5173841),
            new Vector3d(0.4123987, 1.0, 0.6891345),
            new Vector3d(0.7312981, 0.2891723, 1.0),
            new Vector3d(-1.0, 0.6192341, 0.2318947),
            new Vector3d(0.2193847, -1.0, 0.7712398),
            new Vector3d(0.8192837, 0.4491823, -1.0),
            new Vector3d(-0.6319283, -0.4129837, 1.0),
            new Vector3d(0.5123491, -0.8192371, -0.3719823)
        };

        /// <summary> Exact integer winding number of a closed mesh at point p via non-degenerate ray crossings. </summary>
        static int OracleWinding(DMesh3 mesh, Vector3d p)
        {
            AxisAlignedBox3d bounds = mesh.GetBounds();
            if (!bounds.Contains(p))
                return 0;
            double far = Math.Max(1.0, bounds.Diagonal.Length * 4.0);
            for (int dIdx = 0; dIdx < OracleRayDirs.Length; ++dIdx) {
                Vector3d q = p + far * OracleRayDirs[dIdx];
                bool degenerate = false;
                int winding = 0;
                foreach (int tid in mesh.TriangleIndices()) {
                    Index3i t = mesh.GetTriangle(tid);
                    Vector3d a = mesh.GetVertex(t.a), b = mesh.GetVertex(t.b), c = mesh.GetVertex(t.c);
                    int s0 = ExactPredicates.Orient3d(a, b, c, p);
                    int s1 = ExactPredicates.Orient3d(a, b, c, q);
                    if (s0 == 0 || s1 == 0) { degenerate = true; break; }
                    if (s0 == s1) continue;
                    int e0 = ExactPredicates.Orient3d(p, q, a, b);
                    int e1 = ExactPredicates.Orient3d(p, q, b, c);
                    int e2 = ExactPredicates.Orient3d(p, q, c, a);
                    if (e0 == 0 || e1 == 0 || e2 == 0) { degenerate = true; break; }
                    if (e0 == e1 && e1 == e2)
                        winding += (s0 < 0 && s1 > 0) ? 1 : -1;
                }
                if (!degenerate)
                    return winding;
            }
            throw new InvalidOperationException("OracleWinding found no non-degenerate ray for probe " + p);
        }

        static bool OraclePointInTri2D(Vector2d p, Vector2d a, Vector2d b, Vector2d c)
        {
            int o0 = ExactPredicates.Orient2d(a, b, p);
            int o1 = ExactPredicates.Orient2d(b, c, p);
            int o2 = ExactPredicates.Orient2d(c, a, p);
            bool hasPos = o0 > 0 || o1 > 0 || o2 > 0;
            bool hasNeg = o0 < 0 || o1 < 0 || o2 < 0;
            return !(hasPos && hasNeg);
        }

        static bool OracleSegSeg2D(Vector2d p0, Vector2d p1, Vector2d q0, Vector2d q1)
        {
            int o1 = ExactPredicates.Orient2d(p0, p1, q0);
            int o2 = ExactPredicates.Orient2d(p0, p1, q1);
            int o3 = ExactPredicates.Orient2d(q0, q1, p0);
            int o4 = ExactPredicates.Orient2d(q0, q1, p1);
            if (o1 != o2 && o3 != o4) return true;
            if (o1 == 0 && OnBox(p0, p1, q0)) return true;
            if (o2 == 0 && OnBox(p0, p1, q1)) return true;
            if (o3 == 0 && OnBox(q0, q1, p0)) return true;
            if (o4 == 0 && OnBox(q0, q1, p1)) return true;
            return false;
        }

        static bool OnBox(Vector2d a, Vector2d b, Vector2d p)
        {
            return p.x >= Math.Min(a.x, b.x) && p.x <= Math.Max(a.x, b.x)
                && p.y >= Math.Min(a.y, b.y) && p.y <= Math.Max(a.y, b.y);
        }

        static bool OracleSegmentHitsTriangle(Vector3d p0, Vector3d p1, Vector3d a, Vector3d b, Vector3d c)
        {
            int sp0 = ExactPredicates.Orient3d(a, b, c, p0);
            int sp1 = ExactPredicates.Orient3d(a, b, c, p1);
            if ((sp0 > 0 && sp1 > 0) || (sp0 < 0 && sp1 < 0))
                return false;
            if (sp0 != 0 && sp1 != 0) {
                int e0 = ExactPredicates.Orient3d(p0, p1, a, b);
                int e1 = ExactPredicates.Orient3d(p0, p1, b, c);
                int e2 = ExactPredicates.Orient3d(p0, p1, c, a);
                bool hasPos = e0 > 0 || e1 > 0 || e2 > 0;
                bool hasNeg = e0 < 0 || e1 < 0 || e2 < 0;
                return !(hasPos && hasNeg);
            }
            // Coplanar / endpoint-on-plane case: project along dominant triangle normal axis.
            Vector3d n = (b - a).Cross(c - a);
            int drop = (Math.Abs(n.x) >= Math.Abs(n.y) && Math.Abs(n.x) >= Math.Abs(n.z)) ? 0
                : (Math.Abs(n.y) >= Math.Abs(n.z) ? 1 : 2);
            Vector2d Proj(Vector3d v) => drop == 0 ? new Vector2d(v.y, v.z) : (drop == 1 ? new Vector2d(v.x, v.z) : new Vector2d(v.x, v.y));
            Vector2d ta = Proj(a), tb = Proj(b), tc = Proj(c);
            if (sp0 == 0 && OraclePointInTri2D(Proj(p0), ta, tb, tc)) return true;
            if (sp1 == 0 && OraclePointInTri2D(Proj(p1), ta, tb, tc)) return true;
            if (sp0 == 0 && sp1 == 0) {
                Vector2d q0 = Proj(p0), q1 = Proj(p1);
                if (OracleSegSeg2D(q0, q1, ta, tb) || OracleSegSeg2D(q0, q1, tb, tc) || OracleSegSeg2D(q0, q1, tc, ta))
                    return true;
            }
            return false;
        }

        /// <summary> Exact definition: x in M + gamma iff (x - gamma) intersects static closed solid M. </summary>
        static bool OracleInTranslationalSweep(DMesh3 tool, IReadOnlyList<Vector3d> waypoints, Vector3d x)
        {
            for (int k = 0; k < waypoints.Count; ++k) {
                if (OracleWinding(tool, x - waypoints[k]) > 0)
                    return true;
            }
            for (int k = 0; k < waypoints.Count - 1; ++k) {
                Vector3d q0 = x - waypoints[k];
                Vector3d q1 = x - waypoints[k + 1];
                foreach (int tid in tool.TriangleIndices()) {
                    Index3i t = tool.GetTriangle(tid);
                    if (OracleSegmentHitsTriangle(q0, q1, tool.GetVertex(t.a), tool.GetVertex(t.b), tool.GetVertex(t.c)))
                        return true;
                }
            }
            return false;
        }

        static void AssertMatchesOracle(DMesh3 tool, IReadOnlyList<Vector3d> waypoints, DMesh3 result, IEnumerable<Vector3d> probes)
        {
            foreach (Vector3d x in probes) {
                bool expected = OracleInTranslationalSweep(tool, waypoints, x);
                bool actual = OracleWinding(result, x) > 0;
                Assert.True(expected == actual, $"Oracle mismatch at {x}: expected={expected}, actual={actual}");
            }
        }

        // ---------- 1. Oracle self-check ----------

        [Fact]
        public void Oracle_RejectsDeliberatelyBrokenResults()
        {
            DMesh3 tool = MakeLShape();
            var path = new[] { Vector3d.Zero, new Vector3d(2, 0, 0) };
            // 1. Shifted result must fail oracle
            var op = new ExactMeshSweptVolume(tool, path);
            Assert.True(op.Compute());
            var wrongShifted = new DMesh3(op.Result);
            MeshTransforms.Translate(wrongShifted, new Vector3d(0, 0, 5));
            Assert.NotEqual(OracleInTranslationalSweep(tool, path, new Vector3d(0.5, 0.5, 0.5)), OracleWinding(wrongShifted, new Vector3d(0.5, 0.5, 0.5)) > 0);

            // 2. Bounding box replacing concave L-shape sweep must fail oracle at the concave pocket
            DMesh3 bbox = MakeBox(0, 0, 0, 4, 2, 1);
            Vector3d pocketProbe = new Vector3d(1.5, 1.5, 0.5);
            Assert.True(OracleInTranslationalSweep(tool, path, new Vector3d(0.5, 1.5, 0.5)));
            Assert.False(OracleInTranslationalSweep(tool, path, new Vector3d(0.5, 1.5, 1.5)));
            Assert.True(OracleWinding(bbox, new Vector3d(3.5, 1.5, 0.5)) > 0);
            Assert.False(OracleInTranslationalSweep(tool, path, new Vector3d(3.5, 1.5, 0.5)));
            Assert.True(OracleInTranslationalSweep(tool, path, pocketProbe));
        }

        // ---------- 2. Core correctness, voids, self-overlap, and direct subtraction ----------

        [Fact]
        public void SingleSegmentBox_MatchesExactAnalyticalVolumeAndCancelsWalls()
        {
            DMesh3 box = MakeUnitBox();
            Vector3d d = new Vector3d(2.0, 1.5, 0.5);
            var op = new ExactMeshSweptVolume(box, d);
            Assert.True(op.Compute(), op.Error);
            Assert.Equal(SweepStatus.Success, op.Status);
            Assert.True(op.RoundingClean);
            Assert.Equal(1, op.SegmentCount);
            Assert.False(op.UsedBatchedTree);
            Assert.True(op.CancelledTrianglePairs > 0, "expected shared walls and base cap to cancel");
            AssertCleanResult(op.Result);

            // For a unit cube translated by (dx, dy, dz), V = 1 + |dx| + |dy| + |dz| = 5.0
            Assert.Equal(1.0 + Math.Abs(d.x) + Math.Abs(d.y) + Math.Abs(d.z), VolumeOf(op.Result), 10);
        }

        [Fact]
        public void ConcaveLAndU_SelfOverlappingSweepsMatchOracle()
        {
            var probes = new List<Vector3d>();
            for (double x = -0.5; x <= 4.5; x += 0.5)
                for (double y = -0.5; y <= 3.5; y += 0.5)
                    for (double z = 0.25; z <= 0.75; z += 0.5) {
                        // Avoid exact boundary coordinates so winding probes stay strictly interior/exterior.
                        probes.Add(new Vector3d(x + 0.125, y + 0.125, z));
                    }

            DMesh3 lShape = MakeLShape();
            var lPath = new[] { Vector3d.Zero, new Vector3d(1, 0, 0), new Vector3d(1, 1, 0) };
            var lOp = new ExactMeshSweptVolume(lShape, lPath);
            Assert.True(lOp.Compute(), lOp.Error);
            AssertCleanResult(lOp.Result);
            AssertMatchesOracle(lShape, lPath, lOp.Result, probes);

            DMesh3 uChan = MakeUChannel();
            var uPath = new[] { Vector3d.Zero, new Vector3d(1, 0, 0), new Vector3d(0, 0, 0), new Vector3d(0, 1, 0) };
            var uOp = new ExactMeshSweptVolume(uChan, uPath);
            Assert.True(uOp.Compute(), uOp.Error);
            AssertCleanResult(uOp.Result);
            AssertMatchesOracle(uChan, uPath, uOp.Result, probes);
        }

        [Fact]
        public void ClosedRectangularLoop_PreservesThroughHoleVoid()
        {
            DMesh3 box = MakeUnitBox();
            // Frame around [1, 3] x [1, 3] x [0, 1]: outer [0, 4] x [0, 4] x [0, 1] minus hole [1, 3] x [1, 3] x [0, 1]
            var loop = new[] {
                new Vector3d(0, 0, 0),
                new Vector3d(3, 0, 0),
                new Vector3d(3, 3, 0),
                new Vector3d(0, 3, 0),
                new Vector3d(0, 0, 0)
            };
            var op = new ExactMeshSweptVolume(box, loop);
            Assert.True(op.Compute(), op.Error);
            AssertCleanResult(op.Result);

            Assert.Equal(12.0, VolumeOf(op.Result), 10); // 16 - 4 = 12
            int euler = op.Result.VertexCount - op.Result.EdgeCount + op.Result.TriangleCount;
            Assert.Equal(0, euler); // genus 1 torus-like loop

            var probes = new[] {
                new Vector3d(2.0, 2.0, 0.5), // center of through-hole (must be outside)
                new Vector3d(1.5, 1.5, 0.5),
                new Vector3d(0.5, 0.5, 0.5), // inside frame corner
                new Vector3d(3.5, 2.0, 0.5), // inside right bar
                new Vector3d(2.0, 3.5, 0.5), // inside top bar
                new Vector3d(-0.5, 2.0, 0.5) // outside outer boundary
            };
            AssertMatchesOracle(box, loop, op.Result, probes);
            Assert.Equal(0, OracleWinding(op.Result, new Vector3d(2.0, 2.0, 0.5)));
        }

        [Fact]
        public void HollowBox_ShortTranslationPreservesInternalCavity()
        {
            // Outer 4x4x4 with cavity [1, 3]^3 (width 2). Move +0.5 in X: remaining cavity is [1.5, 3] x [1, 3] x [1, 3] (vol 6).
            DMesh3 hollow = MakeHollowBox(4.0, 1.0);
            var d = new Vector3d(0.5, 0, 0);
            var op = new ExactMeshSweptVolume(hollow, d);
            Assert.True(op.Compute(), op.Error);
            AssertCleanResult(op.Result);

            Assert.Equal(2, ConnectedShellCount(op.Result));
            // Outer sweep volume = 4.5 * 4 * 4 = 72; remaining cavity = 1.5 * 2 * 2 = 6; net = 66.
            Assert.Equal(66.0, VolumeOf(op.Result), 10);

            var probes = new[] {
                new Vector3d(2.25, 2.0, 2.0), // inside remaining cavity (must be outside swept volume)
                new Vector3d(1.25, 2.0, 2.0), // swept over by left wall (inside swept volume)
                new Vector3d(3.25, 2.0, 2.0), // inside right wall at start
                new Vector3d(4.25, 2.0, 2.0), // swept over by right wall
                new Vector3d(4.75, 2.0, 2.0)  // outside
            };
            AssertMatchesOracle(hollow, new[] { Vector3d.Zero, d }, op.Result, probes);
            Assert.Equal(0, OracleWinding(op.Result, new Vector3d(2.25, 2.0, 2.0)));
        }

        [Fact]
        public void SelfIntersectingFigure8AndFullReversal_AreCleanAndMatchOracle()
        {
            DMesh3 box = MakeUnitBox();

            // 180-degree full reversal
            var rev = new[] { Vector3d.Zero, new Vector3d(3, 0, 0), Vector3d.Zero };
            var revOp = new ExactMeshSweptVolume(box, rev);
            Assert.True(revOp.Compute(), revOp.Error);
            AssertCleanResult(revOp.Result);
            Assert.Equal(4.0, VolumeOf(revOp.Result), 10);

            // Figure-8 self-crossing path
            var fig8 = new[] {
                new Vector3d(0, 0, 0),
                new Vector3d(2, 2, 0),
                new Vector3d(4, 0, 0),
                new Vector3d(4, 2, 0),
                new Vector3d(2, 0, 0),
                new Vector3d(0, 2, 0),
                new Vector3d(0, 0, 0)
            };
            var fOp = new ExactMeshSweptVolume(box, fig8);
            Assert.True(fOp.Compute(), fOp.Error);
            AssertCleanResult(fOp.Result);

            var probes = new List<Vector3d>();
            for (double x = -0.5; x <= 5.5; x += 0.5)
                for (double y = -0.5; y <= 3.5; y += 0.5)
                    // Dyadic offsets (1/16, 3/32) keep x, y, x+y, y-x strictly off multiples of 1/2 (all swept planes).
                    probes.Add(new Vector3d(x + 0.0625, y + 0.09375, 0.5));
            AssertMatchesOracle(box, fig8, fOp.Result, probes);
        }

        [Fact]
        public void ZigzagCncPocket_SingleArrangementAndBatchedTreeAgree()
        {
            DMesh3 tool = MakeBox(-0.5, -0.5, 0, 0.5, 0.5, 1.5);
            var path = new List<Vector3d>();
            for (int i = 0; i < 6; ++i) {
                double y = i * 0.75; // overlaps adjacent passes (tool width = 1.0)
                double x0 = (i % 2 == 0) ? 0.0 : 4.0;
                double x1 = (i % 2 == 0) ? 4.0 : 0.0;
                path.Add(new Vector3d(x0, y, 0.0));
                path.Add(new Vector3d(x1, y, 0.0));
            }
            // Add second plunge layer overlapping in Z
            int firstCount = path.Count;
            for (int i = 0; i < firstCount; ++i)
                path.Add(new Vector3d(path[firstCount - 1 - i].x, path[firstCount - 1 - i].y, -0.5));

            var single = new ExactMeshSweptVolume(tool, path) { BatchSegments = 0 };
            var batched = new ExactMeshSweptVolume(tool, path) { BatchSegments = 4 };
            Assert.True(single.Compute(), single.Error);
            Assert.True(batched.Compute(), batched.Error);
            Assert.False(single.UsedBatchedTree);
            Assert.True(batched.UsedBatchedTree);
            AssertCleanResult(single.Result);
            AssertCleanResult(batched.Result);

            // Layer 1 (z=0): [-0.5, 4.5] x [-0.5, 4.25] x [0, 1.5]; Layer 2 (z=-0.5): [-0.5, 4.5] x [-0.5, 4.25] x [-0.5, 1.0].
            // Union is the full box [-0.5, 4.5] x [-0.5, 4.25] x [-0.5, 1.5] = 5.0 * 4.75 * 2.0 = 47.5.
            double vs = VolumeOf(single.Result);
            double vb = VolumeOf(batched.Result);
            Assert.Equal(47.5, vs, 8);
            Assert.Equal(vs, vb, 8);
            Assert.True(Invariance.VertexDistance(single.Result, batched.Result) < 1e-10);
        }

        [Fact]
        public void OverlappingMultiBodyTool_PreResolvesCleanly()
        {
            DMesh3 bodyA = MakeBox(0, 0, 0, 2, 1, 1);
            DMesh3 bodyB = MakeBox(1, 0, 0, 3, 2, 1); // overlaps bodyA in [1,2]x[0,1]x[0,1]
            var combined = new DMesh3(bodyA);
            MeshEditor.Append(combined, bodyB);

            var path = new[] { Vector3d.Zero, new Vector3d(0, 0, 2) };
            var op = new ExactMeshSweptVolume(combined, path);
            Assert.True(op.Compute(), op.Error);
            AssertCleanResult(op.Result);

            // Footprint area: 2*1 + 2*2 - 1*1 = 5; total height: 1 + 2 = 3 => volume 15
            Assert.Equal(15.0, VolumeOf(op.Result), 10);

            DMesh3 cycle = op.BuildExactSweepCycle(out SweepStatus cst, out string cerr);
            Assert.Equal(SweepStatus.Success, cst);
            Assert.Null(cerr);
            Assert.Empty(SolidBooleanPipeline.CrossingTrianglesOfAll(cycle));
        }

        [Fact]
        public void DirectUnroundedSubtraction_WorkpieceAndChunkSeam()
        {
            DMesh3 tool = MakeBox(-0.5, -0.5, 0.5, 0.5, 0.5, 2.5);
            var path = new[] {
                new Vector3d(0.0, 0.0, 0.0),
                new Vector3d(4.0, 0.0, 0.0),
                new Vector3d(4.0, 2.0, 0.0)
            };
            var sweep = new ExactMeshSweptVolume(tool, path);
            ExactMesh sweptExact = sweep.ToExactMesh(out SweepStatus st, out string err);
            Assert.Equal(SweepStatus.Success, st);
            Assert.Null(err);
            Assert.NotNull(sweptExact);

            DMesh3 workpiece = MakeBox(-1, -1, 0, 5, 3, 2); // volume 6 * 4 * 2 = 48
            DMesh3 carved = ExactMesh.FromDMesh(workpiece).Difference(sweptExact).Round();
            AssertCleanResult(carved);

            // Cut depth inside workpiece: z in [0.5, 2.0] (1.5). Footprint: L-shape of area 5*1 + 1*2 = 7. Removed = 10.5.
            double expectedRemoved = 10.5;
            Assert.Equal(48.0 - expectedRemoved, VolumeOf(carved), 10);

            // Multi-chunk 2x2 dig cut across shared seam planes at x=2, y=1 using one BuildExactSweepCycle()
            DMesh3 cycle = sweep.BuildExactSweepCycle(out SweepStatus cs, out string cerr);
            Assert.Equal(SweepStatus.Success, cs);
            Assert.Null(cerr);
            Assert.True(ExactMeshBoolean.IsWindingClosed(cycle));

            DMesh3[] chunks = {
                MakeBox(-1, -1, 0, 2, 1, 2),
                MakeBox(2, -1, 0, 5, 1, 2),
                MakeBox(-1, 1, 0, 2, 3, 2),
                MakeBox(2, 1, 0, 5, 3, 2)
            };
            double totalAfter = 0;
            foreach (DMesh3 ch in chunks) {
                var diff = new ExactMeshBoolean(ch, cycle, ExactMeshBoolean.Operations.Difference);
                Assert.True(diff.Compute(), diff.Error);
                AssertCleanResult(diff.Result);
                totalAfter += VolumeOf(diff.Result);
            }
            Assert.Equal(48.0 - expectedRemoved, totalAfter, 10);
        }

        [Fact]
        public void TrackSegmentGroups_TagsOutputInSingleAndBatchedModes()
        {
            DMesh3 box = MakeUnitBox();
            var path = new[] {
                new Vector3d(0, 0, 0),
                new Vector3d(2, 0, 0),
                new Vector3d(2, 2, 0),
                new Vector3d(0, 2, 0),
                new Vector3d(0, 4, 0)
            };

            var off = new ExactMeshSweptVolume(box, path) { TrackSegmentGroups = false };
            Assert.True(off.Compute(), off.Error);
            Assert.False(off.Result.HasTriangleGroups);

            var single = new ExactMeshSweptVolume(box, path) { TrackSegmentGroups = true, BatchSegments = 0 };
            Assert.True(single.Compute(), single.Error);
            AssertCleanResult(single.Result);
            Assert.True(single.Result.HasTriangleGroups);
            var singleGroups = single.Result.TriangleIndices().Select(t => single.Result.GetTriangleGroup(t)).Distinct().OrderBy(x => x).ToList();
            Assert.True(singleGroups.Count >= 4, "expected distinct groups across segments");

            var batched = new ExactMeshSweptVolume(box, path) { TrackSegmentGroups = true, BatchSegments = 2 };
            Assert.True(batched.Compute(), batched.Error);
            AssertCleanResult(batched.Result);
            Assert.True(batched.Result.HasTriangleGroups);
            var batchedGroups = batched.Result.TriangleIndices().Select(t => batched.Result.GetTriangleGroup(t)).Distinct().OrderBy(x => x).ToList();
            Assert.True(batchedGroups.Count >= 4, "expected distinct groups across batched segments");
        }

        [Fact]
        public void StationaryAndDuplicateWaypoints_DeduplicateCleanly()
        {
            DMesh3 box = MakeUnitBox();
            var singlePt = new ExactMeshSweptVolume(box, new[] { new Vector3d(3, 4, 5) });
            Assert.True(singlePt.Compute(), singlePt.Error);
            Assert.Equal(0, singlePt.SegmentCount);
            AssertCleanResult(singlePt.Result);
            Assert.Equal(1.0, VolumeOf(singlePt.Result), 10);

            var dupes = new ExactMeshSweptVolume(box, new[] {
                Vector3d.Zero, Vector3d.Zero, new Vector3d(2, 0, 0), new Vector3d(2, 0, 0)
            });
            Assert.True(dupes.Compute(), dupes.Error);
            Assert.Equal(1, dupes.SegmentCount);
            AssertCleanResult(dupes.Result);
            Assert.Equal(3.0, VolumeOf(dupes.Result), 10);
        }

        // ---------- 3. CLAUDE.md invariance, reuse, determinism ----------

        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void SimilarityAll_ToolAndPathInvariant_Pow2BitIdentical(string simName)
        {
            Similarity s = Similarity.ByName(simName);
            DMesh3 baseTool = MakeLShape();
            var basePath = new[] { Vector3d.Zero, new Vector3d(1.5, 0, 0), new Vector3d(1.5, 1.5, 0.5) };

            var refOp = new ExactMeshSweptVolume(baseTool, basePath);
            Assert.True(refOp.Compute(), refOp.Error);

            DMesh3 transTool = Invariance.Transformed(baseTool, s);
            var transPath = basePath.Select(p => s.ApplyDirection(p) * s.Scale).ToArray();
            var op = new ExactMeshSweptVolume(transTool, transPath);
            Assert.True(op.Compute(), $"sim={simName}: {op.Error}");
            AssertCleanResult(op.Result);

            if (s.IsExact) {
                AssertBitIdenticalScaled(refOp.Result, op.Result, s.Scale);
            } else {
                DMesh3 mappedBack = Invariance.MappedBack(op.Result, s);
                double baseSize = baseTool.GetBounds().Diagonal.Length + 3.0;
                double tol = s.DistanceResolution(baseSize);
                Assert.True(Invariance.VertexDistance(refOp.Result, mappedBack) <= tol,
                    $"sim={simName} vertex dist exceeded {tol}");
                double vRef = VolumeOf(refOp.Result);
                double vGot = VolumeOf(op.Result) / (s.Scale * s.Scale * s.Scale);
                double volTol = Math.Max(1e-6 * vRef, 16.0 * s.Resolution(baseSize) * Invariance.Area(refOp.Result));
                Assert.True(Math.Abs(vRef - vGot) <= volTol, $"sim={simName}: ref={vRef}, got={vGot}, tol={volTol}");
            }
        }

        [Fact]
        public void PathAtUtmWithToolAtOrigin_IsCleanAndAccurate()
        {
            DMesh3 tool = MakeUnitBox();
            var offset = new Vector3d(632117.25, 5712043.5, 113.75);
            var path = new[] {
                offset,
                offset + new Vector3d(2.0, 0.0, 0.0),
                offset + new Vector3d(2.0, 1.0, 0.5)
            };
            int seenBooleans = 0;
            var op = new ExactMeshSweptVolume(tool, path) {
                BooleanCreatedHook = b => {
                    seenBooleans++;
                    if (b.MeshA != null && b.MeshA.TriangleCount > 0) {
                        AxisAlignedBox3d bb = b.MeshA.GetBounds();
                        double m = Math.Max(
                            Math.Max(Math.Abs(bb.Min.x), Math.Abs(bb.Max.x)),
                            Math.Max(Math.Max(Math.Abs(bb.Min.y), Math.Abs(bb.Max.y)), Math.Max(Math.Abs(bb.Min.z), Math.Abs(bb.Max.z))));
                        Assert.True(m < 100.0, $"expected recentered work-frame MeshA, got max |coord| = {m}");
                    }
                }
            };
            Assert.True(op.Compute(), op.Error);
            Assert.True(seenBooleans > 0);
            AssertCleanResult(op.Result);
            Assert.Equal(4.5, VolumeOf(op.Result), 8); // 1 + 2 (x) + 1 (y) + 0.5 (z) = 4.5
        }

        [Fact]
        public void PermutedInput_ProducesBitIdenticalResult()
        {
            DMesh3 baseTool = MakeLShape();
            var path = new[] { Vector3d.Zero, new Vector3d(1, 0, 0), new Vector3d(1, 1, 0.5) };
            var refOp = new ExactMeshSweptVolume(baseTool, path);
            Assert.True(refOp.Compute(), refOp.Error);

            for (int seed = 1; seed <= 3; ++seed) {
                DMesh3 perm = Invariance.Permuted(baseTool, seed);
                var op = new ExactMeshSweptVolume(perm, path);
                Assert.True(op.Compute(), op.Error);
                AssertBitIdenticalScaled(refOp.Result, op.Result, 1.0);
            }
        }

        [Fact]
        public void ReusedInstance_AfterSuccessAndFailure_MatchesFreshInstance()
        {
            DMesh3 box = MakeUnitBox();
            var pathA = new[] { Vector3d.Zero, new Vector3d(2, 0, 0), new Vector3d(2, 2, 0) };
            var pathB = new[] { Vector3d.Zero, new Vector3d(0, 1.5, 0), new Vector3d(1, 1.5, 0) };

            var reused = new ExactMeshSweptVolume(box, pathA) { TrackSegmentGroups = true, BatchSegments = 1 };
            Assert.True(reused.Compute(), reused.Error);
            Assert.True(reused.UsedBatchedTree);

            // Force a failing call on the same instance.
            DMesh3 openMesh = MakeUnitBox();
            openMesh.RemoveTriangle(0);
            reused.Tool = openMesh;
            Assert.False(reused.Compute());
            Assert.Equal(SweepStatus.NotClosed, reused.Status);
            Assert.Null(reused.Result);
            Assert.False(reused.RoundingClean);

            // Reuse again for B with different flags.
            reused.Tool = box;
            reused.Waypoints = pathB;
            reused.TrackSegmentGroups = false;
            reused.BatchSegments = 16;
            Assert.True(reused.Compute(), reused.Error);

            var fresh = new ExactMeshSweptVolume(box, pathB);
            Assert.True(fresh.Compute(), fresh.Error);

            Assert.Equal(fresh.Status, reused.Status);
            Assert.Equal(fresh.SegmentCount, reused.SegmentCount);
            Assert.Equal(fresh.Contacts, reused.Contacts);
            Assert.Equal(fresh.CancelledTrianglePairs, reused.CancelledTrianglePairs);
            Assert.Equal(fresh.RoundingClean, reused.RoundingClean);
            Assert.Equal(fresh.UsedBatchedTree, reused.UsedBatchedTree);
            AssertBitIdenticalScaled(fresh.Result, reused.Result, 1.0);
        }

        [Fact]
        public void RepeatedRuns_AreBitIdentical()
        {
            DMesh3 tool = MakeUChannel();
            var path = new[] { Vector3d.Zero, new Vector3d(1.5, 0.25, 0), new Vector3d(1.5, 1.75, 0.5) };
            var op1 = new ExactMeshSweptVolume(tool, path);
            var op2 = new ExactMeshSweptVolume(tool, path);
            Assert.True(op1.Compute(), op1.Error);
            Assert.True(op2.Compute(), op2.Error);
            AssertBitIdenticalScaled(op1.Result, op2.Result, 1.0);
        }

        // ---------- 4. Refusals, defaults, budget boundaries, cancellation ----------

        [Fact]
        public void Defaults_ArePinned()
        {
            var op = new ExactMeshSweptVolume();
            Assert.True(op.SafeRounding);
            Assert.True(op.SimplifyFlatRegions);
            Assert.False(op.TrackSegmentGroups);
            Assert.Equal(0L, op.MaxPieces);
            Assert.Equal(16, op.BatchSegments);
            Assert.Equal(0, op.RepairRetryOrders);
            Assert.Equal(SweepStatus.NotComputed, op.Status);
        }

        [Fact]
        public void InvalidInputsAndParameters_ReturnExpectedStatuses()
        {
            DMesh3 box = MakeUnitBox();
            var okPath = new[] { Vector3d.Zero, new Vector3d(1, 0, 0) };

            Assert.Equal(SweepStatus.InvalidInput, RunStatus(null, okPath));
            Assert.Equal(SweepStatus.InvalidInput, RunStatus(new DMesh3(), okPath));
            Assert.Equal(SweepStatus.InvalidInput, RunStatus(box, null));
            Assert.Equal(SweepStatus.InvalidInput, RunStatus(box, Array.Empty<Vector3d>()));
            Assert.Equal(SweepStatus.InvalidInput, RunStatus(box, new[] { Vector3d.Zero, new Vector3d(double.NaN, 0, 0) }));
            Assert.Equal(SweepStatus.InvalidInput, RunStatus(box, new[] { Vector3d.Zero, new Vector3d(double.PositiveInfinity, 0, 0) }));

            // (built with AppendVertex: DMesh3.SetVertex asserts on a non-finite position in a Debug build, #3089)
            DMesh3 nanBox = MakeBox(double.NaN, 0, 0, 1, 1, 1);
            Assert.Equal(SweepStatus.InvalidInput, RunStatus(nanBox, okPath));

            DMesh3 hugeBox = MakeBox(0, 0, 0, 1e300, 1, 1);
            Assert.Equal(SweepStatus.InvalidInput, RunStatus(hugeBox, okPath));

            DMesh3 openBox = MakeUnitBox();
            openBox.RemoveTriangle(0);
            Assert.Equal(SweepStatus.NotClosed, RunStatus(openBox, okPath));

            DMesh3 flippedOne = MakeUnitBox();
            flippedOne.ReverseTriOrientation(0);
            Assert.Equal(SweepStatus.NotClosed, RunStatus(flippedOne, okPath));

            Assert.Equal(SweepStatus.InsideOut, RunStatus(MakeInvertedBox(0, 0, 0, 1, 1, 1), okPath));

            var badMax = new ExactMeshSweptVolume(box, okPath) { MaxPieces = -1 };
            Assert.False(badMax.Compute());
            Assert.Equal(SweepStatus.InvalidParameters, badMax.Status);

            var badBatch = new ExactMeshSweptVolume(box, okPath) { BatchSegments = -1 };
            Assert.False(badBatch.Compute());
            Assert.Equal(SweepStatus.InvalidParameters, badBatch.Status);

            var badRetry = new ExactMeshSweptVolume(box, okPath) { RepairRetryOrders = 4 };
            Assert.False(badRetry.Compute());
            Assert.Equal(SweepStatus.InvalidParameters, badRetry.Status);
        }

        static SweepStatus RunStatus(DMesh3 tool, IReadOnlyList<Vector3d> path)
        {
            var op = new ExactMeshSweptVolume(tool, path);
            Assert.False(op.Compute());
            Assert.Null(op.Result);
            return op.Status;
        }

        [Fact]
        public void MaxPieces_ExactBoundary_SucceedsAtLimitAndRefusesBelow()
        {
            DMesh3 tool = MakeLShape();
            var path = new[] { Vector3d.Zero, new Vector3d(1, 0, 0), new Vector3d(1, 1, 0) };
            long maxObservedPieces = 0;
            var created = new List<ExactMeshBoolean>();
            var probe = new ExactMeshSweptVolume(tool, path) {
                BooleanCreatedHook = b => created.Add(b)
            };
            Assert.True(probe.Compute(), probe.Error);
            foreach (var b in created) {
                if (b.Counts != null && b.Counts.TryGetValue("pieces", out long p) && p > maxObservedPieces)
                    maxObservedPieces = p;
            }
            Assert.True(maxObservedPieces > 0, "expected positive piece count");

            var atLimit = new ExactMeshSweptVolume(tool, path) { MaxPieces = maxObservedPieces };
            Assert.True(atLimit.Compute(), atLimit.Error);
            Assert.Equal(SweepStatus.Success, atLimit.Status);
            AssertCleanResult(atLimit.Result);

            var belowLimit = new ExactMeshSweptVolume(tool, path) { MaxPieces = maxObservedPieces - 1 };
            Assert.False(belowLimit.Compute());
            Assert.Equal(SweepStatus.BudgetExceeded, belowLimit.Status);
            Assert.Null(belowLimit.Result);
        }

        [Fact]
        public void MidRunCancellation_ReturnsCancelledAndInstanceStaysReusable()
        {
            DMesh3 tool = MakeLShape();
            var path = new[] { Vector3d.Zero, new Vector3d(1, 0, 0), new Vector3d(1, 1, 0) };
            var cts = new CancellationTokenSource();
            int hookCalls = 0;
            var op = new ExactMeshSweptVolume(tool, path) {
                Cancellation = cts.Token,
                BooleanCreatedHook = _ => {
                    if (++hookCalls == 1)
                        cts.Cancel();
                }
            };
            Assert.False(op.Compute());
            Assert.Equal(SweepStatus.Cancelled, op.Status);
            Assert.Null(op.Result);

            // Instance must remain cleanly reusable after cancellation.
            op.Cancellation = CancellationToken.None;
            op.BooleanCreatedHook = null;
            Assert.True(op.Compute(), op.Error);
            Assert.Equal(SweepStatus.Success, op.Status);
            AssertCleanResult(op.Result);
        }

        [Fact]
        public void BuildExactSweepCycle_RejectsInvalidTool()
        {
            DMesh3 open = MakeUnitBox();
            open.RemoveTriangle(0);
            var op = new ExactMeshSweptVolume(open, new Vector3d(1, 0, 0));
            DMesh3 cycle = op.BuildExactSweepCycle(out SweepStatus st, out string err);
            Assert.Null(cycle);
            Assert.Equal(SweepStatus.NotClosed, st);
            Assert.NotNull(err);
        }

        [Fact]
        public void StationarySelfOverlappingTool_IsCleanAndMatchesUnionVolume()
        {
            // Two overlapping unit boxes: [0,1]^3 U [0.5,1.5]x[0,1]^2 => volume 1.5
            DMesh3 tool = MakeBox(0, 0, 0, 1, 1, 1);
            MeshEditor.Append(tool, MakeBox(0.5, 0, 0, 1.5, 1, 1));

            var single = new ExactMeshSweptVolume(tool, new[] { Vector3d.Zero });
            Assert.True(single.Compute(), single.Error);
            Assert.Equal(SweepStatus.Success, single.Status);
            Assert.Equal(0, single.SegmentCount);
            AssertCleanResult(single.Result);
            Assert.Equal(1.5, VolumeOf(single.Result), 10);

            var dup = new ExactMeshSweptVolume(tool, new[] { new Vector3d(1, 2, 3), new Vector3d(1, 2, 3) });
            Assert.True(dup.Compute(), dup.Error);
            Assert.Equal(SweepStatus.Success, dup.Status);
            Assert.Equal(0, dup.SegmentCount);
            AssertCleanResult(dup.Result);
            Assert.Equal(1.5, VolumeOf(dup.Result), 10);
        }

        [Fact]
        public void MultiChunkBatchedTree_MatchesExactVolume()
        {
            DMesh3 tool = MakeBox(0, 0, 0, 1, 1, 1);
            var path = new[] { Vector3d.Zero, new Vector3d(1, 0, 0), new Vector3d(5, 0, 0), new Vector3d(9, 0, 0) };
            var op = new ExactMeshSweptVolume(tool, path) { BatchSegments = 1 };
            Assert.True(op.Compute(), op.Error);
            Assert.True(op.UsedBatchedTree);
            AssertCleanResult(op.Result);
            Assert.Equal(10.0, VolumeOf(op.Result), 10);
        }

        [Fact]
        public void BuildExactSweepCycle_UnitBoxAlongX_EmitsOnlyNonDegenerateTriangles()
        {
            DMesh3 tool = MakeUnitBox();
            var op = new ExactMeshSweptVolume(tool, new Vector3d(2.0, 0.0, 0.0));
            DMesh3 cycle = op.BuildExactSweepCycle(out SweepStatus st, out string err);
            Assert.Equal(SweepStatus.Success, st);
            Assert.Null(err);
            Assert.NotNull(cycle);
            // 10 non-forward faces of M0 + 2 forward top caps + 8 side wall tris = 20
            Assert.Equal(20, cycle.TriangleCount);
            bool sawX1 = false;
            foreach (int tid in cycle.TriangleIndices()) {
                Index3i t = cycle.GetTriangle(tid);
                Vector3d a = cycle.GetVertex(t.a);
                Vector3d b = cycle.GetVertex(t.b);
                Vector3d c = cycle.GetVertex(t.c);
                Assert.True((b - a).Cross(c - a).LengthSquared > 0.0, $"degenerate triangle {tid} in cycle");
                Assert.NotEqual(2.0, a.x);
                Assert.NotEqual(2.0, b.x);
                Assert.NotEqual(2.0, c.x);
                if (a.x == 1.0 || b.x == 1.0 || c.x == 1.0)
                    sawX1 = true;
            }
            Assert.True(sawX1, "expected split ring at x=1 from forward +X faces only");

            Assert.True(op.Compute(), op.Error);
            // 12 base + 2*8 (+X prisms) = 28 entries, 20 kept => 4 cancelled pairs (2 base caps + 2 shared +X wall tris)
            Assert.Equal(4, op.CancelledTrianglePairs);
        }

        [Fact]
        public void CollapsedWorldCycle_And_StationaryAt1e16_AreRefused()
        {
            DMesh3 tool = MakeUnitBox();
            var moving = new ExactMeshSweptVolume(tool, new[] { new Vector3d(1e16, 0, 0), new Vector3d(1e16, 10, 0) });
            Assert.Null(moving.BuildExactSweepCycle(out SweepStatus st1, out string err1));
            Assert.Equal(SweepStatus.InvalidInput, st1);
            Assert.NotNull(err1);
            Assert.False(moving.Compute());
            Assert.Equal(SweepStatus.InvalidInput, moving.Status);

            var stationary = new ExactMeshSweptVolume(tool, new[] { new Vector3d(1e16, 0, 0) });
            Assert.Null(stationary.BuildExactSweepCycle(out SweepStatus st2, out string err2));
            Assert.Equal(SweepStatus.InvalidInput, st2);
            Assert.NotNull(err2);
            Assert.False(stationary.Compute());
            Assert.Equal(SweepStatus.InvalidInput, stationary.Status);
        }

        [Fact]
        public void MixedExponentUnderflow_IsRefusedAsInvalidInput()
        {
            double s = ExactPoint3.ScaleB(1.0, -899);
            DMesh3 tiny = MakeBox(0, 0, 0, s, s, s);
            double far = ExactPoint3.ScaleB(1.0, 899);
            var op = new ExactMeshSweptVolume(tiny, new[] { Vector3d.Zero, new Vector3d(far, 0, 0) });
            Assert.False(op.Compute());
            Assert.Equal(SweepStatus.InvalidInput, op.Status);
            Assert.Null(op.BuildExactSweepCycle(out SweepStatus st, out string err));
            Assert.Equal(SweepStatus.InvalidInput, st);
            Assert.NotNull(err);
        }

        [Fact]
        public void SafeRoundingOff_And_MixedDegenerateAndUnusedNaN_WorkCleanly()
        {
            DMesh3 tool = MakeUnitBox();
            // Add an unused NaN vertex and a degenerate coincident-vertex triangle
            tool.AppendVertex(new Vector3d(double.NaN, 1e300, 0));
            int dv = tool.AppendVertex(new Vector3d(0.5, 0.5, 0.5));
            tool.AppendTriangle(dv, dv, dv);

            var op = new ExactMeshSweptVolume(tool, new Vector3d(2.0, 0.0, 0.0)) { SafeRounding = false };
            Assert.True(op.Compute(), op.Error);
            Assert.Equal(SweepStatus.Success, op.Status);
            Assert.False(op.RoundingClean);
            Assert.NotNull(op.Result);
            Assert.Equal(3.0, VolumeOf(op.Result), 10);
        }

        [Fact]
        public void BuildExactSweepCycle_StationarySelfOverlapAndGroups_AreClosed()
        {
            DMesh3 tool = MakeBox(0, 0, 0, 1, 1, 1);
            MeshEditor.Append(tool, MakeBox(0.5, 0, 0, 1.5, 1, 1));

            var stationary = new ExactMeshSweptVolume(tool, new[] { new Vector3d(1, 2, 3) }) { TrackSegmentGroups = true };
            DMesh3 cycle0 = stationary.BuildExactSweepCycle(out SweepStatus st0, out string err0);
            Assert.Equal(SweepStatus.Success, st0);
            Assert.Null(err0);
            Assert.True(cycle0.TriangleCount > 0);
            Assert.True(cycle0.HasTriangleGroups);
            Assert.True(ExactMeshBoolean.IsWindingClosed(cycle0));

            var moving = new ExactMeshSweptVolume(MakeUnitBox(), new[] { Vector3d.Zero, new Vector3d(2, 0, 0), new Vector3d(2, 2, 0) }) {
                TrackSegmentGroups = true
            };
            DMesh3 cycle1 = moving.BuildExactSweepCycle(out SweepStatus st1, out string err1);
            Assert.Equal(SweepStatus.Success, st1);
            Assert.Null(err1);
            Assert.True(cycle1.HasTriangleGroups);
            Assert.True(ExactMeshBoolean.IsWindingClosed(cycle1));
            var groups = cycle1.TriangleIndices().Select(t => cycle1.GetTriangleGroup(t)).Distinct().OrderBy(g => g).ToArray();
            Assert.True(groups.Length >= 2, "expected multiple segment groups in cycle");
        }

        [Fact]
        public void BatchedTreeCancellation_StopsMidRun()
        {
            DMesh3 tool = MakeUnitBox();
            var path = new[] {
                Vector3d.Zero, new Vector3d(1, 0, 0), new Vector3d(2, 0, 0),
                new Vector3d(3, 0, 0), new Vector3d(4, 0, 0)
            };
            var cts = new CancellationTokenSource();
            int hookCalls = 0;
            var op = new ExactMeshSweptVolume(tool, path) {
                BatchSegments = 1,
                Cancellation = cts.Token,
                BooleanCreatedHook = _ => {
                    if (++hookCalls == 3)
                        cts.Cancel();
                }
            };
            Assert.False(op.Compute());
            Assert.Equal(SweepStatus.Cancelled, op.Status);
            Assert.Null(op.Result);
        }

        // ---------- 7. Review regression & exactness coverage ----------

        static void DecomposeDouble(double x, out BigInteger mant, out int exp)
        {
            if (x == 0.0) {
                mant = BigInteger.Zero;
                exp = 0;
                return;
            }
            long bits = BitConverter.DoubleToInt64Bits(x);
            bool neg = (bits < 0);
            int rawExp = (int)((bits >> 52) & 0x7FFL);
            long frac = bits & ((1L << 52) - 1);
            if (rawExp == 0) {
                mant = new BigInteger(frac);
                exp = -1074;
            } else {
                mant = new BigInteger((1L << 52) | frac);
                exp = rawExp - 1075;
            }
            if (neg) mant = -mant;
        }

        static BigInteger ScaledInt(double x, int minExp)
        {
            DecomposeDouble(x, out BigInteger m, out int e);
            return m.IsZero ? BigInteger.Zero : (m << (e - minExp));
        }

        static BigInteger ExactDet3(Vector3d a, Vector3d b, Vector3d c, int minExp)
        {
            BigInteger ax = ScaledInt(a.x, minExp), ay = ScaledInt(a.y, minExp), az = ScaledInt(a.z, minExp);
            BigInteger bx = ScaledInt(b.x, minExp), by = ScaledInt(b.y, minExp), bz = ScaledInt(b.z, minExp);
            BigInteger cx = ScaledInt(c.x, minExp), cy = ScaledInt(c.y, minExp), cz = ScaledInt(c.z, minExp);
            return ax * (by * cz - bz * cy) - ay * (bx * cz - bz * cx) + az * (bx * cy - by * cx);
        }

        static int CommonMinExp(IEnumerable<Vector3d> pts)
        {
            int minExp = int.MaxValue;
            foreach (Vector3d p in pts) {
                if (p.x != 0.0) { DecomposeDouble(p.x, out _, out int e); if (e < minExp) minExp = e; }
                if (p.y != 0.0) { DecomposeDouble(p.y, out _, out int e); if (e < minExp) minExp = e; }
                if (p.z != 0.0) { DecomposeDouble(p.z, out _, out int e); if (e < minExp) minExp = e; }
            }
            return minExp == int.MaxValue ? 0 : minExp;
        }

        static BigInteger ExactMeshVol6(DMesh3 mesh, int minExp)
        {
            BigInteger sum = BigInteger.Zero;
            foreach (int tid in mesh.TriangleIndices()) {
                Index3i t = mesh.GetTriangle(tid);
                sum += ExactDet3(mesh.GetVertex(t.a), mesh.GetVertex(t.b), mesh.GetVertex(t.c), minExp);
            }
            return sum;
        }

        // 6 times the volume, with multiplicity, of the tool at the start and the slabs of its front triangles: the exact volume of the sweep cycle
        static BigInteger SlabSumVol6(DMesh3 tool, IReadOnlyList<Vector3d> path, int minExp)
        {
            BigInteger sum = ExactMeshVol6(tool, minExp);
            for (int k = 0; k + 1 < path.Count; ++k) {
                foreach (int tid in tool.TriangleIndices()) {
                    Index3i t = tool.GetTriangle(tid);
                    Vector3d a = tool.GetVertex(t.a), b = tool.GetVertex(t.b), c = tool.GetVertex(t.c);
                    // (det(b - a, c - a, d) = det of the triangle with d as sum of the three minors)
                    BigInteger[] D(Vector3d p, Vector3d q) => Enumerable.Range(0, 3).Select(i => ScaledInt(q[i], minExp) - ScaledInt(p[i], minExp)).ToArray();
                    BigInteger[] u = D(a, b), v = D(a, c), d = D(path[k], path[k + 1]);
                    BigInteger det = (u[1] * v[2] - u[2] * v[1]) * d[0] + (u[2] * v[0] - u[0] * v[2]) * d[1] + (u[0] * v[1] - u[1] * v[0]) * d[2];
                    if (det.Sign > 0)
                        sum += 3 * det;
                }
            }
            return sum;
        }

        static void AssertNoOppositeTriangles(DMesh3 cycle)
        {
            var seen = new HashSet<(Vector3d, Vector3d, Vector3d)>();
            (Vector3d, Vector3d, Vector3d) Key(Vector3d a, Vector3d b, Vector3d c)
            {
                if (Less(b, a) && Less(b, c)) return (b, c, a);
                return Less(c, a) && Less(c, b) ? (c, a, b) : (a, b, c);
            }
            bool Less(Vector3d a, Vector3d b) => a.x != b.x ? a.x < b.x : a.y != b.y ? a.y < b.y : a.z < b.z;
            foreach (int t in cycle.TriangleIndices()) {
                Index3i f = cycle.GetTriangle(t);
                Vector3d a = cycle.GetVertex(f.a), b = cycle.GetVertex(f.b), c = cycle.GetVertex(f.c);
                Assert.DoesNotContain(Key(a, c, b), seen);
                seen.Add(Key(a, b, c));
            }
        }

        static DMesh3 MakeGrazingTetrahedron()
        {
            var tool = new DMesh3();
            tool.AppendVertex(new Vector3d(0.0, 0.0, 0.0));
            tool.AppendVertex(new Vector3d(0.0, -0.5, 0.0));
            tool.AppendVertex(new Vector3d(0.5, 0.0, 0.5));
            tool.AppendVertex(new Vector3d(-0.5, 0.5, 0.5));
            tool.AppendTriangle(0, 2, 1);
            tool.AppendTriangle(0, 3, 2);
            tool.AppendTriangle(0, 1, 3);
            tool.AppendTriangle(1, 2, 3);
            return tool;
        }

        public static IEnumerable<object[]> CycleCases()
        {
            foreach (string tool in new[] { "box", "L", "hollow", "edge pair", "tetrahedron" })
                foreach (string path in new[] { "straight", "bend", "zigzag", "retraced", "loop" })
                    yield return new object[] { tool, path };
        }

        [Theory]
        [MemberData(nameof(CycleCases))]
        public void SweepCycle_IsTheToolPlusTheSlabsOfItsFrontTriangles(string toolName, string pathName)
        {
            DMesh3 tool = toolName == "box" ? MakeUnitBox() : toolName == "L" ? MakeLShape() : toolName == "hollow" ? MakeHollowBox(4.0, 1.0) : MakeGrazingTetrahedron();
            if (toolName == "edge pair") {
                // two boxes that share an edge: four triangles meet there, and up to two of them carry a wall
                tool = MakeBox(0, 0, 0, 1, 1, 1);
                MeshEditor.Append(tool, MakeBox(1, 1, 0, 2, 2, 1));
            }
            Vector3d p = new Vector3d(0.25, 0.5, -0.125), u = new Vector3d(0.75, 0.375, 0.25), v = new Vector3d(-0.25, 0.625, 0.5);
            var path = new List<Vector3d> { p, p + u };
            if (pathName == "straight") path.Add(p + 2 * u);
            if (pathName == "bend") path.Add(p + u + v);
            if (pathName == "zigzag") path.AddRange(new[] { p + u + v, p + 2 * u + v, p + 2 * u });
            if (pathName == "retraced") path.AddRange(new[] { p + 0.5 * u, p + 2 * u });
            if (pathName == "loop") path.AddRange(new[] { p + u + v, p });

            foreach (bool groups in new[] { false, true }) {
                var op = new ExactMeshSweptVolume(tool, path) { TrackSegmentGroups = groups };
                DMesh3 cycle = op.BuildExactSweepCycle(out SweepStatus status, out string error);
                Assert.Equal(SweepStatus.Success, status);
                Assert.Null(error);
                Assert.True(ExactMeshBoolean.IsWindingClosed(cycle));
                AssertNoOppositeTriangles(cycle);
                int minExp = Math.Min(CommonMinExp(path), Math.Min(CommonMinExp(tool.Vertices()), CommonMinExp(cycle.Vertices())));
                Assert.Equal(SlabSumVol6(tool, path, minExp), ExactMeshVol6(cycle, minExp));

                // (the winding is that of the tool at the start plus one for every slab around the point: positive exactly in the swept volume)
                var rnd = new Random(5);
                AxisAlignedBox3d box = cycle.CachedBounds;
                for (int i = 0; i < 60; ++i) {
                    var x = new Vector3d(box.Min.x + rnd.NextDouble() * box.Width, box.Min.y + rnd.NextDouble() * box.Height, box.Min.z + rnd.NextDouble() * box.Depth);
                    int winding = OracleWinding(cycle, x);
                    Assert.True(winding >= 0);
                    Assert.Equal(OracleInTranslationalSweep(tool, path, x), winding > 0);
                }
                if (groups) {
                    // (group 0: the tool at the start; group k: segment k, with the vertices of its two poses only)
                    foreach (int t in cycle.TriangleIndices()) {
                        int g = cycle.GetTriangleGroup(t);
                        Assert.InRange(g, 0, path.Count - 1);
                        Index3i f = cycle.GetTriangle(t);
                        foreach (int vid in new[] { f.a, f.b, f.c }) {
                            Vector3d at = cycle.GetVertex(vid);
                            Assert.Contains(tool.Vertices(), w => w + path[g] == at || (g > 0 && w + path[g - 1] == at));
                        }
                    }
                }
            }
        }

        [Fact]
        public void TwistedPoses_AreReplacedByExactTranslations()
        {
            // The rounding of v + p turns the ends and the walls of a slab of these tools to different sides. The poses then come from the tool and the way
            // on a grid of 2^-52 or 2^-53 per axis (onGrid is the way there), so that the exact volume is that of exact translations.
            DMesh3 Tetrahedron(Vector3d a, Vector3d b, Vector3d c, Vector3d d, bool flip)
            {
                var m = new DMesh3();
                foreach (Vector3d v in new[] { a, b, c, d }) m.AppendVertex(v);
                foreach (Index3i t in new[] { new Index3i(0, 1, 2), new Index3i(0, 2, 3), new Index3i(0, 3, 1), new Index3i(1, 3, 2) })
                    m.AppendTriangle(flip ? new Index3i(t.a, t.c, t.b) : t);
                return m;
            }
            double ulp = ExactPoint3.ScaleB(1.0, -53);
            DMesh3 grazing = MakeGrazingTetrahedron();
            // (only the end of a slab is on another side; only a wall is)
            DMesh3 endOnly = Tetrahedron(new Vector3d(-0.5, -0.5, 0.5), new Vector3d(0.0, 0.25, -0.5), new Vector3d(0.25, 0.25, 0.5), new Vector3d(0.5, 0.5, -0.5), true);
            DMesh3 wallOnly = Tetrahedron(new Vector3d(-0.5, 0.5, 0.0), new Vector3d(0.0, -0.5, 0.0), new Vector3d(0.25, 0.0, 0.5), new Vector3d(0.5, 0.5, -0.5), false);
            var ways = new[] {
                (grazing, new Vector3d(0.5 + ulp, 0.0, 0.5 + 2.0 * ulp), new Vector3d(0.5, 0.0, 0.5 + 2.0 * ulp)),
                (grazing, new Vector3d(0.5 + 2.0 * ulp, 0.0, 0.5 + ulp), new Vector3d(0.5 + 2.0 * ulp, 0.0, 0.5)),
                (endOnly, new Vector3d(-0.5 - ulp, 0.0, -0.5 - ulp), new Vector3d(-0.5, 0.0, -0.5)),
                (wallOnly, new Vector3d(0.5 - 3.0 * ulp, -0.5 - ulp, 0.25 - 3.0 * ulp), new Vector3d(0.5 - 3.0 * ulp, -0.5, 0.25 - 3.0 * ulp))
            };
            foreach ((DMesh3 tool, Vector3d way, Vector3d onGrid) in ways) {
                var op = new ExactMeshSweptVolume(tool, way);
                DMesh3 cycle = op.BuildExactSweepCycle(out SweepStatus status, out string error);
                Assert.Equal(SweepStatus.Success, status);
                Assert.Null(error);
                Assert.True(ExactMeshBoolean.IsWindingClosed(cycle));
                foreach (Vector3d x in cycle.Vertices())
                    Assert.Contains(tool.Vertices(), v => v == x || v + onGrid == x);
                int minExp = Math.Min(CommonMinExp(new[] { onGrid }), Math.Min(CommonMinExp(tool.Vertices()), CommonMinExp(cycle.Vertices())));
                Assert.Equal(SlabSumVol6(tool, new[] { Vector3d.Zero, onGrid }, minExp), ExactMeshVol6(cycle, minExp));

                Assert.True(op.Compute(), op.Error);
                Assert.True(op.RoundingClean);
                AssertCleanResult(op.Result);
                DMesh3 first = op.Result;
                Assert.True(op.Compute(), op.Error);
                AssertBitIdenticalScaled(first, op.Result, 1.0);
                foreach (int k in new[] { -20, 13 }) {
                    double scale = ExactPoint3.ScaleB(1.0, k);
                    var scaled = new DMesh3(tool);
                    MeshTransforms.Scale(scaled, scale);
                    var other = new ExactMeshSweptVolume(scaled, scale * way);
                    Assert.True(other.Compute(), other.Error);
                    AssertBitIdenticalScaled(first, other.Result, scale);
                }
            }
        }

        [Fact]
        public void PosesThatAreNotTwisted_StayTheRoundedSums_AndWallsKeepTheirDiagonal()
        {
            // Without a twisted triangle the poses are v + p as rounded, not those of the grid (0.1 and 1/3 are no multiples of its step at 1e6), and
            // the diagonal of a wall runs from the smaller vertex (here in the order of x) at the start to the larger one at the end: is_twisted looks at these walls.
            var tool = new DMesh3();
            foreach (Vector3d v in new[] { new Vector3d(0.1, 0.1, 0.1), new Vector3d(0.2, 0.4, 1.7), new Vector3d(0.3, 1.3, 0.2), new Vector3d(1.1, 0.2, 1.0 / 3.0) })
                tool.AppendVertex(v);
            foreach (Index3i t in new[] { new Index3i(0, 2, 3), new Index3i(0, 1, 2), new Index3i(0, 3, 1), new Index3i(1, 3, 2) })
                tool.AppendTriangle(t);
            var path = new[] { Vector3d.Zero, new Vector3d(1e6, 0.7e6, 0.3e6) };
            DMesh3 cycle = new ExactMeshSweptVolume(tool, path).BuildExactSweepCycle(out SweepStatus status, out string error);
            Assert.True(status == SweepStatus.Success, error);

            Vector3d[] start = tool.Vertices().Select(v => v + path[0]).ToArray(), end = tool.Vertices().Select(v => v + path[1]).ToArray();
            Assert.All(cycle.Vertices(), x => Assert.True(start.Contains(x) || end.Contains(x), "not a rounded sum: " + x));
            var diagonals = new HashSet<(int, int)>();
            foreach (int e in cycle.EdgeIndices()) {
                Vector3d a = cycle.GetEdgePoint(e, 0), b = cycle.GetEdgePoint(e, 1);
                if (Array.IndexOf(start, a) < 0) (a, b) = (b, a);
                int i = Array.IndexOf(start, a), j = Array.IndexOf(end, b);
                if (i < 0 || j < 0 || i == j)
                    continue;
                Assert.True(i < j, "diagonal from " + i + " to " + j);
                diagonals.Add((i, j));
            }
            Assert.InRange(diagonals.Count, 3, 4);        // (one per edge of the contour)
        }

        [Fact]
        public void PathsAlmostInAFacePlane_StayClean()
        {
            // Ways inside the plane of a face of a tilted box, up to rounding: its slab is twisted in most of these cases.
            // (Leaving twisted triangles out, instead of exact translations, fails here.)
            for (int seed = 0; seed < 150; ++seed) {
                var rnd = new Random(seed);
                Vector3d R() => new Vector3d(rnd.NextDouble() - 0.5, rnd.NextDouble() - 0.5, rnd.NextDouble() - 0.5);
                DMesh3 tool = MakeBox(0, 0, 0, 0.1 + rnd.NextDouble(), 0.1 + rnd.NextDouble(), 0.1 + rnd.NextDouble());
                MeshTransforms.Rotate(tool, Vector3d.Zero, Quaterniond.AxisAngleD(R().Normalized, 360 * rnd.NextDouble()));
                if (seed % 2 == 0)
                    MeshTransforms.Translate(tool, 100 * R());
                var path = new List<Vector3d> { seed % 5 == 0 ? 1000 * R() : Vector3d.Zero };
                int segments = 1 + rnd.Next(4);
                for (int i = 0; i < segments; ++i) {
                    Index3i f = tool.GetTriangle(rnd.Next(tool.TriangleCount));
                    Vector3d u = tool.GetVertex(f.b) - tool.GetVertex(f.a), v = tool.GetVertex(f.c) - tool.GetVertex(f.a);
                    path.Add(path[path.Count - 1] + 2 * (rnd.NextDouble() - 0.5) * u + (rnd.Next(2) == 0 ? 0.0 : 2 * (rnd.NextDouble() - 0.5)) * v);
                }
                var op = new ExactMeshSweptVolume(tool, path);
                Assert.True(op.Compute(), "seed " + seed + ": " + op.Error);
                Assert.True(op.RoundingClean, "seed " + seed);
                Assert.True(string.IsNullOrEmpty(MeshRobustRepair.NotCleanReason(op.Result)), "seed " + seed + ": " + MeshRobustRepair.NotCleanReason(op.Result));
            }
        }

        [Fact]
        public void SelfTouchingSweep_ProducesCleanContactsPositive()
        {
            // Two unit boxes sharing the vertical edge (1,1,0)-(1,1,1) swept along +Z by 1.0.
            // Output keeps a touching pinch along (1,1,z) with Contacts > 0 and clean exact volume 4.0.
            DMesh3 tool = MakeBox(0, 0, 0, 1, 1, 1);
            MeshEditor.Append(tool, MakeBox(1, 1, 0, 2, 2, 1));
            var op = new ExactMeshSweptVolume(tool, new Vector3d(0.0, 0.0, 1.0));
            Assert.True(op.Compute(), op.Error);
            Assert.Equal(SweepStatus.Success, op.Status);
            Assert.True(op.RoundingClean);
            Assert.True(op.Contacts > 0, $"expected Contacts > 0 on self-touching sweep, got {op.Contacts}");
            AssertCleanResult(op.Result);
            Assert.Equal(4.0, VolumeOf(op.Result), 10);
        }

        [Fact]
        public void NonBoxConvexOctahedron_MatchesAnalyticalVolumeFormula()
        {
            // Skewed convex octahedron: V(M + [0, d]) = V(M) + 0.5 * sum_f |A_f . d|
            var verts = new[] {
                new Vector3d(0.0, 0.0, -0.8),
                new Vector3d(0.0, 0.0, 1.3),
                new Vector3d(1.1, 0.1, 0.0),
                new Vector3d(-0.2, 1.2, 0.1),
                new Vector3d(-0.9, -0.1, 0.05),
                new Vector3d(0.15, -1.0, -0.05)
            };
            var faces = new[] {
                // Upper cap around v1 (+Z)
                new Index3i(1, 2, 3), new Index3i(1, 3, 4), new Index3i(1, 4, 5), new Index3i(1, 5, 2),
                // Lower cap around v0 (-Z)
                new Index3i(0, 3, 2), new Index3i(0, 4, 3), new Index3i(0, 5, 4), new Index3i(0, 2, 5)
            };
            var oct = new DMesh3();
            foreach (Vector3d v in verts) oct.AppendVertex(v);
            foreach (Index3i f in faces) oct.AppendTriangle(f);
            Assert.True(ExactMeshBoolean.IsWindingClosed(oct));

            double vBase = VolumeOf(oct);
            Assert.True(vBase > 0.0);
            Vector3d[] dirs = {
                new Vector3d(0.73, -1.17, 0.59),
                new Vector3d(0.0, 0.0, 2.5),
                // Near-parallel to face (1, 2, 3)
                new Vector3d(0.9, -0.7, 0.45)
            };
            foreach (Vector3d d in dirs) {
                double sweptArea = 0.0;
                foreach (int tid in oct.TriangleIndices()) {
                    Index3i t = oct.GetTriangle(tid);
                    Vector3d a = oct.GetVertex(t.a), b = oct.GetVertex(t.b), c = oct.GetVertex(t.c);
                    Vector3d areaVec = 0.5 * (b - a).Cross(c - a);
                    sweptArea += Math.Abs(areaVec.Dot(d));
                }
                double expected = vBase + 0.5 * sweptArea;
                var op = new ExactMeshSweptVolume(oct, d);
                Assert.True(op.Compute(), op.Error);
                Assert.Equal(SweepStatus.Success, op.Status);
                Assert.True(op.RoundingClean);
                AssertCleanResult(op.Result);
                double actual = VolumeOf(op.Result);
                double relErr = Math.Abs(actual - expected) / expected;
                Assert.True(relErr < 1e-12, $"Octahedron dir={d}: expected={expected:R}, actual={actual:R}, relErr={relErr:E3}");
            }
        }

        [Fact]
        public void GenericNonAxisAlignedDirection_MatchesInversePolylineOracle()
        {
            DMesh3 tool = MakeLShape();
            var path = new[] {
                Vector3d.Zero,
                new Vector3d(1.37, -0.83, 0.61),
                new Vector3d(0.41, 1.29, -0.47),
                new Vector3d(-0.79, 0.31, 1.13)
            };
            var op = new ExactMeshSweptVolume(tool, path);
            Assert.True(op.Compute(), op.Error);
            Assert.Equal(SweepStatus.Success, op.Status);
            Assert.True(op.RoundingClean);
            AssertCleanResult(op.Result);

            var probes = new List<Vector3d> {
                new Vector3d(0.5, 0.5, 0.5),
                new Vector3d(1.37 + 0.5, -0.83 + 0.5, 0.61 + 0.5),
                new Vector3d(0.41 + 0.5, 1.29 + 0.5, -0.47 + 0.5),
                new Vector3d(-0.79 + 0.5, 0.31 + 0.5, 1.13 + 0.5),
                // Concave pockets shifted along path waypoints
                new Vector3d(1.6, 1.6, 0.5),
                new Vector3d(1.37 + 1.6, -0.83 + 1.6, 0.61 + 0.5),
                new Vector3d(-0.79 + 1.6, 0.31 + 1.6, 1.13 + 0.5),
                // Segment midpoints (interior)
                new Vector3d(0.685 + 0.4, -0.415 + 0.4, 0.305 + 0.5),
                new Vector3d(0.89 + 0.4, 0.23 + 0.4, 0.07 + 0.5),
                new Vector3d(-0.19 + 0.4, 0.8 + 0.4, 0.33 + 0.5),
                // Clear exteriors
                new Vector3d(5.0, 5.0, 5.0),
                new Vector3d(-4.0, -3.0, -2.0),
                new Vector3d(0.5, -3.0, 0.5)
            };
            AssertMatchesOracle(tool, path, op.Result, probes);
        }

        [Fact]
        public void MaxCycleEntries_ExactBoundaryAndNegativeRefused()
        {
            DMesh3 tool = MakeUnitBox();
            var neg = new ExactMeshSweptVolume(tool, new Vector3d(2.0, 0.0, 0.0)) { MaxCycleEntries = -1 };
            Assert.False(neg.Compute());
            Assert.Equal(SweepStatus.InvalidParameters, neg.Status);
            Assert.Null(neg.BuildExactSweepCycle(out SweepStatus stNeg, out _));
            Assert.Equal(SweepStatus.InvalidParameters, stNeg);

            // Unit box along +X: 12 base faces + 2 forward faces * 8 prism faces = 28 raw entries.
            var atLimit = new ExactMeshSweptVolume(tool, new Vector3d(2.0, 0.0, 0.0)) { MaxCycleEntries = 28 };
            Assert.NotNull(atLimit.BuildExactSweepCycle(out SweepStatus stOk, out string errOk));
            Assert.Equal(SweepStatus.Success, stOk);
            Assert.Null(errOk);
            Assert.True(atLimit.Compute(), atLimit.Error);
            Assert.Equal(SweepStatus.Success, atLimit.Status);

            var underLimit = new ExactMeshSweptVolume(tool, new Vector3d(2.0, 0.0, 0.0)) { MaxCycleEntries = 27 };
            Assert.Null(underLimit.BuildExactSweepCycle(out SweepStatus stUnder, out _));
            Assert.Equal(SweepStatus.BudgetExceeded, stUnder);
            Assert.Null(underLimit.ToExactMesh(out SweepStatus stExactUnder, out _));
            Assert.Equal(SweepStatus.BudgetExceeded, stExactUnder);
            Assert.False(underLimit.Compute());
            Assert.Equal(SweepStatus.BudgetExceeded, underLimit.Status);

            // Zero-segment (stationary) path: unit box has 12 triangles (kills M24).
            var zeroOk = new ExactMeshSweptVolume(tool, new[] { Vector3d.Zero }) { MaxCycleEntries = 12 };
            Assert.NotNull(zeroOk.BuildExactSweepCycle(out SweepStatus stZOk, out string errZOk));
            Assert.Equal(SweepStatus.Success, stZOk);
            Assert.Null(errZOk);
            Assert.True(zeroOk.Compute(), zeroOk.Error);
            Assert.Equal(SweepStatus.Success, zeroOk.Status);

            var zeroUnder = new ExactMeshSweptVolume(tool, new[] { Vector3d.Zero }) { MaxCycleEntries = 11 };
            Assert.Null(zeroUnder.BuildExactSweepCycle(out SweepStatus stZUnder, out _));
            Assert.Equal(SweepStatus.BudgetExceeded, stZUnder);
            Assert.Null(zeroUnder.ToExactMesh(out SweepStatus stZExactUnder, out _));
            Assert.Equal(SweepStatus.BudgetExceeded, stZExactUnder);
            Assert.False(zeroUnder.Compute());
            Assert.Equal(SweepStatus.BudgetExceeded, zeroUnder.Status);
        }
    }
}
