// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Linq;
using System.Threading;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    public class MeshEdgeBevelTests
    {
        // =====================================================================
        // Independent procedural mesh builders (zero committed mesh files)
        // =====================================================================

        static DMesh3 MakeBox(double minX, double minY, double minZ, double maxX, double maxY, double maxZ)
        {
            Vector3d center = new Vector3d(0.5 * (minX + maxX), 0.5 * (minY + maxY), 0.5 * (minZ + maxZ));
            Vector3d half = new Vector3d(0.5 * (maxX - minX), 0.5 * (maxY - minY), 0.5 * (maxZ - minZ));
            return new TrivialBox3Generator { Box = new Box3d(center, half) }.Generate().MakeDMesh();
        }

        static DMesh3 MakeUnitCube() => MakeBox(0.0, 0.0, 0.0, 1.0, 1.0, 1.0);

        static DMesh3 MakeSubdividedCube(int divisions)
        {
            return new GridBox3Generator {
                Box = new Box3d(new Vector3d(0.5, 0.5, 0.5), new Vector3d(0.5, 0.5, 0.5)),
                EdgeVertices = divisions + 1
            }.Generate().MakeDMesh();
        }

        static DMesh3 MakeExtrudedPolygonZ(Vector2d[] polyCCW, double z0, double z1)
        {
            int n = polyCCW.Length;
            var mesh = new DMesh3();
            var bot = new int[n];
            var top = new int[n];
            for (int i = 0; i < n; ++i) {
                bot[i] = mesh.AppendVertex(new Vector3d(polyCCW[i].x, polyCCW[i].y, z0));
                top[i] = mesh.AppendVertex(new Vector3d(polyCCW[i].x, polyCCW[i].y, z1));
            }
            // Side quads (outward CCW when viewed from outside).
            for (int i = 0; i < n; ++i) {
                int j = (i + 1) % n;
                mesh.AppendTriangle(bot[i], bot[j], top[j]);
                mesh.AppendTriangle(bot[i], top[j], top[i]);
            }
            // Caps via ConstrainedDelaunayMesh2 (handles non-convex L/C polygons cleanly).
            var input2 = new ConstrainedMesh2Input();
            var ring = new int[n];
            for (int i = 0; i < n; ++i) {
                input2.Points.Add(polyCCW[i]);
                ring[i] = i;
            }
            input2.Rings.Add(new Mesh2Ring(ring, hole: false, marker: 0, locked: true));
            var res = new ConstrainedDelaunayMesh2().Compute(input2);
            Assert.Equal(Triangulation2Status.Success, res.Status);
            ConstrainedMesh2 cm = res.Mesh;
            for (int ti = 0; ti < cm.Triangles.Count; ++ti) {
                Index3i t = cm.Triangles[ti];
                mesh.AppendTriangle(top[t.a], top[t.b], top[t.c]);
                mesh.AppendTriangle(bot[t.a], bot[t.c], bot[t.b]);
            }
            return mesh;
        }

        static DMesh3 MakeLBracket()
        {
            // Dyadic L-shape: [0,2]x[0,2] minus (1,2]x(1,2], extruded z in [0,1].
            var poly = new[] {
                new Vector2d(0, 0),
                new Vector2d(2, 0),
                new Vector2d(2, 1),
                new Vector2d(1, 1),
                new Vector2d(1, 2),
                new Vector2d(0, 2)
            };
            return MakeExtrudedPolygonZ(poly, 0.0, 1.0);
        }

        static DMesh3 MakeSteppedBlock()
        {
            // Extrude L-profile in XZ along Y in [0, 2] -> yields saddle corner at (1, 0, 1) and (1, 2, 1).
            var profile = new[] {
                new Vector2d(0, 0),
                new Vector2d(2, 0),
                new Vector2d(2, 1),
                new Vector2d(1, 1),
                new Vector2d(1, 2),
                new Vector2d(0, 2)
            };
            DMesh3 m = MakeExtrudedPolygonZ(profile, 0.0, 2.0);
            // Map (x, y_extrude_z, z_height) -> (x, z_height, y_extrude_z) preserving orientation (swap Y,Z + flip tris).
            foreach (int vid in m.VertexIndices()) {
                Vector3d p = m.GetVertex(vid);
                m.SetVertex(vid, new Vector3d(p.x, p.z, p.y));
            }
            m.ReverseOrientation();
            return m;
        }

        static DMesh3 MakeThinCChannel(double gap)
        {
            // L-bracket with concave inner corner at (1, 1, z) plus an unconnected opposite wall
            // sitting at x = 1 + gap, y = 1 + gap (strictly inside the flat chamfer when gap < w/2).
            DMesh3 lbr = MakeLBracket();
            DMesh3 wall = MakeBox(1.0 + gap, 1.0 + gap, 0.0, 1.5 + gap, 2.0, 1.0);
            var editor = new MeshEditor(lbr);
            editor.AppendMesh(wall);
            return lbr;
        }

        static DMesh3 MakeRegularPrism(int sides, double radius, double height)
        {
            var poly = new Vector2d[sides];
            for (int i = 0; i < sides; ++i) {
                double ang = 2.0 * Math.PI * i / sides;
                poly[i] = new Vector2d(radius * Math.Cos(ang), radius * Math.Sin(ang));
            }
            return MakeExtrudedPolygonZ(poly, 0.0, height);
        }

        static DMesh3 MakeWedgePrism(double interiorAngleRad, double sideLen, double height)
        {
            double half = 0.5 * interiorAngleRad;
            double x = sideLen * Math.Cos(half);
            double y = sideLen * Math.Sin(half);
            var poly = new[] {
                new Vector2d(0.0, 0.0),
                new Vector2d(x, -y),
                new Vector2d(x, y)
            };
            return MakeExtrudedPolygonZ(poly, 0.0, height);
        }

        static DMesh3 MakeRegularOctahedron()
        {
            var m = new DMesh3();
            int px = m.AppendVertex(new Vector3d(1, 0, 0));
            int py = m.AppendVertex(new Vector3d(0, 1, 0));
            int nx = m.AppendVertex(new Vector3d(-1, 0, 0));
            int ny = m.AppendVertex(new Vector3d(0, -1, 0));
            int pz = m.AppendVertex(new Vector3d(0, 0, 1));
            int nz = m.AppendVertex(new Vector3d(0, 0, -1));
            m.AppendTriangle(pz, px, py);
            m.AppendTriangle(pz, py, nx);
            m.AppendTriangle(pz, nx, ny);
            m.AppendTriangle(pz, ny, px);
            m.AppendTriangle(nz, py, px);
            m.AppendTriangle(nz, nx, py);
            m.AppendTriangle(nz, ny, nx);
            m.AppendTriangle(nz, px, ny);
            return m;
        }

        static DMesh3 MakePyramid(int sides, double radius, double height)
        {
            var m = new DMesh3();
            int apex = m.AppendVertex(new Vector3d(0, 0, height));
            int baseCenter = m.AppendVertex(new Vector3d(0, 0, 0));
            var ring = new int[sides];
            for (int i = 0; i < sides; ++i) {
                double ang = 2.0 * Math.PI * i / sides;
                ring[i] = m.AppendVertex(new Vector3d(radius * Math.Cos(ang), radius * Math.Sin(ang), 0.0));
            }
            for (int i = 0; i < sides; ++i) {
                int j = (i + 1) % sides;
                m.AppendTriangle(apex, ring[i], ring[j]);
                m.AppendTriangle(baseCenter, ring[j], ring[i]);
            }
            return m;
        }

        static DMesh3 MakeOpenLSheet()
        {
            var m = new DMesh3();
            int v0 = m.AppendVertex(new Vector3d(0, 0, 0));
            int v1 = m.AppendVertex(new Vector3d(1, 0, 0));
            int v2 = m.AppendVertex(new Vector3d(0, 1, 0));
            int v3 = m.AppendVertex(new Vector3d(1, 1, 0));
            int v4 = m.AppendVertex(new Vector3d(0, 0, 1));
            int v5 = m.AppendVertex(new Vector3d(1, 0, 1));
            // Horizontal floor z=0 (normal +Z) and vertical wall y=0 (normal +Y).
            m.AppendTriangle(v0, v1, v3);
            m.AppendTriangle(v0, v3, v2);
            m.AppendTriangle(v1, v0, v4);
            m.AppendTriangle(v1, v4, v5);
            return m;
        }

        static DMesh3 ScaleMesh(DMesh3 src, double s)
        {
            var copy = new DMesh3(src);
            foreach (int vid in copy.VertexIndices())
                copy.SetVertex(vid, s * copy.GetVertex(vid));
            return copy;
        }

        static DMesh3 Snapshot(DMesh3 src) => new DMesh3(src);

        static void AssertMeshUnchanged(DMesh3 before, DMesh3 after)
        {
            Assert.Equal(before.VertexCount, after.VertexCount);
            Assert.Equal(before.TriangleCount, after.TriangleCount);
            Assert.Equal(before.EdgeCount, after.EdgeCount);
            foreach (int vid in before.VertexIndices())
                Assert.Equal(before.GetVertex(vid), after.GetVertex(vid));
            foreach (int tid in before.TriangleIndices())
                Assert.Equal(before.GetTriangle(tid), after.GetTriangle(tid));
        }

        static int EulerCharacteristic(DMesh3 m)
        {
            int v = 0;
            foreach (int vid in m.VertexIndices()) {
                if (m.GetVtxTriangleCount(vid) > 0)
                    v++;
            }
            return v - m.EdgeCount + m.TriangleCount;
        }

        static int FindEdgeBetween(DMesh3 m, Vector3d a, Vector3d b, double tol = 1e-12)
        {
            foreach (int eid in m.EdgeIndices()) {
                Index2i ev = m.GetEdgeV(eid);
                Vector3d p0 = m.GetVertex(ev.a);
                Vector3d p1 = m.GetVertex(ev.b);
                if ((p0.Distance(a) <= tol && p1.Distance(b) <= tol) ||
                    (p0.Distance(b) <= tol && p1.Distance(a) <= tol))
                    return eid;
            }
            throw new InvalidOperationException($"Edge not found between {a} and {b}");
        }

        static void AssertAllFinite(DMesh3 m)
        {
            foreach (int vid in m.VertexIndices())
                Assert.True(m.GetVertex(vid).IsFinite, $"Non-finite vertex {vid}");
        }

        static void AssertCleanClosed(MeshEdgeBevelResult res, DMesh3 input)
        {
            Assert.NotNull(res.Mesh);
            Assert.Equal("", res.NotCleanReason);
            AssertAllFinite(res.Mesh);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(res.Mesh, checkSelfIntersections: true));
            Assert.Equal(EulerCharacteristic(input), EulerCharacteristic(res.Mesh));
        }

        static void AssertCleanOpen(MeshEdgeBevelResult res, DMesh3 input, int expectedLoops)
        {
            Assert.NotNull(res.Mesh);
            Assert.Equal("", res.NotCleanReason);
            DMesh3 m = res.Mesh;
            Assert.True(m.TriangleCount > 0);
            AssertAllFinite(m);
            foreach (int vid in m.VertexIndices())
                Assert.False(m.IsBowtieVertex(vid), $"Bowtie vertex {vid}");
            Assert.False(MeshRobustRepair.HasDegenerateTriangles(m));
            Assert.Equal(0, MeshRepairMetrics.InconsistentlyOrientedEdges(m));
            Assert.Empty(MeshPostRepairCleanup.OrientationFlips(m, null));
            Assert.False(MeshRepairMetrics.HasSelfIntersections(m));
            var loops = new MeshBoundaryLoops(m);
            Assert.Equal(expectedLoops, loops.Count);
            Assert.Equal(0, loops.SpanCount);
            Assert.False(loops.SawOpenSpans);
            Assert.False(loops.FellBackToSpansOnFailure);
            Assert.False(loops.SawInconsistentOrientation);
            Assert.Equal(EulerCharacteristic(input), EulerCharacteristic(m));
        }

        static bool HasSameBits(double a, double b)
            => BitConverter.DoubleToInt64Bits(a) == BitConverter.DoubleToInt64Bits(b);

        static void AssertMeshesBitIdentical(DMesh3 a, DMesh3 b, double scaleAToB = 1.0)
        {
            Assert.Equal(a.MaxVertexID, b.MaxVertexID);
            Assert.Equal(a.MaxTriangleID, b.MaxTriangleID);
            Assert.Equal(a.VertexCount, b.VertexCount);
            Assert.Equal(a.TriangleCount, b.TriangleCount);
            foreach (int vid in a.VertexIndices()) {
                Assert.True(b.IsVertex(vid));
                Vector3d pa = a.GetVertex(vid) * scaleAToB;
                Vector3d pb = b.GetVertex(vid);
                Assert.True(HasSameBits(pa.x, pb.x) && HasSameBits(pa.y, pb.y) && HasSameBits(pa.z, pb.z),
                    $"Vertex {vid} differs: {pa} vs {pb}");
            }
            foreach (int tid in a.TriangleIndices()) {
                Assert.True(b.IsTriangle(tid));
                Assert.Equal(a.GetTriangle(tid), b.GetTriangle(tid));
            }
        }

        // Independent plane-distance oracle for flat bevel strips on a single beveled edge.
        static double MeasureFlatStripSetbackFromEdgeLine(DMesh3 m, int stripGroupId, Vector3d a, Vector3d b, Vector3d nFace, Vector3d pFace)
        {
            double maxDist = 0.0;
            foreach (int tid in m.TriangleIndices()) {
                if (m.GetTriangleGroup(tid) != stripGroupId)
                    continue;
                Index3i tv = m.GetTriangle(tid);
                for (int k = 0; k < 3; ++k) {
                    Vector3d p = m.GetVertex(tv[k]);
                    if (Math.Abs((p - pFace).Dot(nFace)) < 1e-10 * Math.Max(1.0, pFace.Length)) {
                        // Distance from p to infinite edge line a->b.
                        Vector3d dir = (b - a).Normalized;
                        Vector3d ap = p - a;
                        double d = (ap - ap.Dot(dir) * dir).Length;
                        if (d > maxDist) maxDist = d;
                    }
                }
            }
            return maxDist;
        }

        // =====================================================================
        // Core geometric oracle tests & M1-M10 mutant killers
        // =====================================================================

        [Fact]
        public void Box_SingleEdge_Flat_ExactVolumeAndStripWidth_M1()
        {
            DMesh3 cube = MakeUnitCube();
            DMesh3 before = Snapshot(cube);
            int eid = FindEdgeBetween(cube, new Vector3d(0, 0, 0), new Vector3d(1, 0, 0));
            double d = 0.2;

            var res = new MeshEdgeBevel().Compute(cube, new[] { eid }, new MeshEdgeBevelOptions {
                Width = d,
                Profile = BevelProfile.Flat
            });

            Assert.Equal(MeshEdgeBevelStatus.Success, res.Status);
            AssertCleanClosed(res, cube);
            AssertMeshUnchanged(before, cube);
            Assert.Equal(0, res.ClampedEdgeCount);
            Assert.Equal(1.0 - 0.5 * d * d, ResultChecks.Volume(res.Mesh), 12);

            double dFront = MeasureFlatStripSetbackFromEdgeLine(res.Mesh, res.BevelStripGroupId,
                new Vector3d(0, 0, 0), new Vector3d(1, 0, 0), new Vector3d(0, -1, 0), new Vector3d(0, 0, 0));
            double dBottom = MeasureFlatStripSetbackFromEdgeLine(res.Mesh, res.BevelStripGroupId,
                new Vector3d(0, 0, 0), new Vector3d(1, 0, 0), new Vector3d(0, 0, -1), new Vector3d(0, 0, 0));
            Assert.Equal(d, dFront, 9);
            Assert.Equal(d, dBottom, 9);
        }

        [Fact]
        public void Box_SingleEdge_CircularArc_VolumeConvergenceAndRadiusOracle()
        {
            DMesh3 cube = MakeUnitCube();
            int eid = FindEdgeBetween(cube, new Vector3d(0, 0, 0), new Vector3d(1, 0, 0));
            double r = 0.25;
            double alpha = 0.5 * Math.PI;
            double prevVol = double.NegativeInfinity;

            int[] segs = { 1, 2, 4, 8, 16 };
            foreach (int s in segs) {
                var res = new MeshEdgeBevel().Compute(cube, new[] { eid }, new MeshEdgeBevelOptions {
                    Width = r,
                    WidthMode = BevelWidthMode.RollingBallRadius,
                    Profile = s == 1 ? BevelProfile.Flat : BevelProfile.CircularArc,
                    Segments = s
                });
                Assert.Equal(MeshEdgeBevelStatus.Success, res.Status);
                AssertCleanClosed(res, cube);

                double expectedDelta = -1.0 * r * r * (Math.Tan(0.5 * alpha) - 0.5 * s * Math.Sin(alpha / s));
                double vol = ResultChecks.Volume(res.Mesh);
                Assert.Equal(1.0 + expectedDelta, vol, 12);
                Assert.True(vol > prevVol, $"Volume must increase monotonically toward true fillet as S grows (S={s})");
                prevVol = vol;

                if (s >= 2) {
                    // Every strip vertex must lie at exact distance r from centerline (x, r, r).
                    foreach (int tid in res.Mesh.TriangleIndices()) {
                        if (res.Mesh.GetTriangleGroup(tid) != res.BevelStripGroupId) continue;
                        Index3i tv = res.Mesh.GetTriangle(tid);
                        for (int k = 0; k < 3; ++k) {
                            Vector3d p = res.Mesh.GetVertex(tv[k]);
                            double dist = Math.Sqrt((p.y - r) * (p.y - r) + (p.z - r) * (p.z - r));
                            Assert.True(Math.Abs(dist - r) <= 1e-9, $"Strip vertex radius {dist} vs {r}");
                        }
                    }
                }
            }
        }

        [Fact]
        public void Box_All12Edges_Flat_ExactVolume_M4()
        {
            double a = 2.0;
            double d = 0.3;
            DMesh3 box = MakeBox(0, 0, 0, a, a, a);
            int[] edges = MeshEdgeBevel.FindSharpEdges(box, 30.0);
            Assert.Equal(12, edges.Length);

            var res = new MeshEdgeBevel().Compute(box, edges, new MeshEdgeBevelOptions {
                Width = d,
                Profile = BevelProfile.Flat
            });

            Assert.Equal(MeshEdgeBevelStatus.Success, res.Status);
            AssertCleanClosed(res, box);
            Assert.Equal(8, res.CornerCount);
            double expectedVol = a * a * a - 6.0 * a * d * d + (16.0 / 3.0) * d * d * d;
            Assert.Equal(expectedVol, ResultChecks.Volume(res.Mesh), 12);
        }

        [Fact]
        public void Box_All12Edges_CircularArc_And_SuperEllipse_M4()
        {
            DMesh3 cube = MakeUnitCube();
            int[] edges = MeshEdgeBevel.FindSharpEdges(cube, 30.0);

            var arc = new MeshEdgeBevel().Compute(cube, edges, new MeshEdgeBevelOptions {
                Width = 0.15,
                WidthMode = BevelWidthMode.RollingBallRadius,
                Profile = BevelProfile.CircularArc,
                Segments = 4
            });
            Assert.Equal(MeshEdgeBevelStatus.Success, arc.Status);
            AssertCleanClosed(arc, cube);
            Assert.True(ResultChecks.Volume(arc.Mesh) < 1.0);

            double[] exps = { 0.5, 1.0, 2.0, 8.0, 16.0 };
            foreach (double p in exps) {
                var se = new MeshEdgeBevel().Compute(cube, edges, new MeshEdgeBevelOptions {
                    Width = 0.15,
                    Profile = BevelProfile.SuperEllipse,
                    Segments = 4,
                    SuperEllipseExponent = p
                });
                Assert.Equal(MeshEdgeBevelStatus.Success, se.Status);
                AssertCleanClosed(se, cube);
                if (p == 2.0) {
                    // On orthogonal 90-degree edges, SuperEllipse p=2 equals CircularArc.
                    Assert.Equal(ResultChecks.Volume(arc.Mesh), ResultChecks.Volume(se.Mesh), 6);
                }
            }

            // Verify p=16 SuperEllipse endpoint short-circuit leaves zero gap at k=S on single edge.
            int e0 = FindEdgeBetween(cube, new Vector3d(0, 0, 0), new Vector3d(1, 0, 0));
            var se16 = new MeshEdgeBevel().Compute(cube, new[] { e0 }, new MeshEdgeBevelOptions {
                Width = 0.2,
                Profile = BevelProfile.SuperEllipse,
                Segments = 4,
                SuperEllipseExponent = 16.0
            });
            Assert.Equal(MeshEdgeBevelStatus.Success, se16.Status);
            AssertCleanClosed(se16, cube);
            double dFront = MeasureFlatStripSetbackFromEdgeLine(se16.Mesh, se16.BevelStripGroupId,
                new Vector3d(0, 0, 0), new Vector3d(1, 0, 0), new Vector3d(0, -1, 0), new Vector3d(0, 0, 0));
            double dBottom = MeasureFlatStripSetbackFromEdgeLine(se16.Mesh, se16.BevelStripGroupId,
                new Vector3d(0, 0, 0), new Vector3d(1, 0, 0), new Vector3d(0, 0, -1), new Vector3d(0, 0, 0));
            Assert.Equal(0.2, dFront, 9);
            Assert.Equal(0.2, dBottom, 9);
        }

        [Fact]
        public void Box_TwoOppositeTopEdges_ClampsToSafetyFactor_M2()
        {
            DMesh3 cube = MakeUnitCube();
            int eA = FindEdgeBetween(cube, new Vector3d(0, 0, 1), new Vector3d(1, 0, 1));
            int eB = FindEdgeBetween(cube, new Vector3d(0, 1, 1), new Vector3d(1, 1, 1));

            var clamped = new MeshEdgeBevel().Compute(cube, new[] { eA, eB }, new MeshEdgeBevelOptions {
                Width = 0.6,
                Profile = BevelProfile.Flat,
                ClampOverlap = true,
                ClampSafetyFactor = 0.95
            });
            Assert.Equal(MeshEdgeBevelStatus.SuccessClamped, clamped.Status);
            AssertCleanClosed(clamped, cube);
            Assert.Equal(2, clamped.ClampedEdgeCount);
            Assert.All(clamped.EffectiveWidths, w => Assert.True(w <= 0.475 + 1e-12, $"w={w} exceeded 0.475"));

            var refused = new MeshEdgeBevel().Compute(cube, new[] { eA, eB }, new MeshEdgeBevelOptions {
                Width = 0.6,
                Profile = BevelProfile.Flat,
                ClampOverlap = false
            });
            Assert.Equal(MeshEdgeBevelStatus.RefusedGeometryTooThin, refused.Status);
            Assert.Null(refused.Mesh);
            Assert.NotEmpty(refused.Reason);
        }

        [Fact]
        public void Box_ClosedTopLoop_And_UnequalWidthBridge()
        {
            DMesh3 cube = MakeUnitCube();
            int[] topLoop = {
                FindEdgeBetween(cube, new Vector3d(0, 0, 1), new Vector3d(1, 0, 1)),
                FindEdgeBetween(cube, new Vector3d(1, 0, 1), new Vector3d(1, 1, 1)),
                FindEdgeBetween(cube, new Vector3d(1, 1, 1), new Vector3d(0, 1, 1)),
                FindEdgeBetween(cube, new Vector3d(0, 1, 1), new Vector3d(0, 0, 1))
            };
            var res = new MeshEdgeBevel().Compute(cube, topLoop, new MeshEdgeBevelOptions {
                Width = 0.12,
                Profile = BevelProfile.CircularArc,
                Segments = 3
            });
            Assert.Equal(MeshEdgeBevelStatus.Success, res.Status);
            AssertCleanClosed(res, cube);
            Assert.Equal(4, res.CornerCount);

            // Unequal widths at valence-2 corner -> quad bridge patch.
            var bridge = new MeshEdgeBevel().Compute(cube, new[] { topLoop[0], topLoop[1] }, new MeshEdgeBevelOptions {
                EdgeWidths = new Dictionary<int, double> { { topLoop[0], 0.1 }, { topLoop[1], 0.2 } },
                Profile = BevelProfile.Flat
            });
            Assert.Equal(MeshEdgeBevelStatus.Success, bridge.Status);
            AssertCleanClosed(bridge, cube);
        }

        [Fact]
        public void LBracket_ConcaveEdge_IncreasesVolume_M3()
        {
            DMesh3 lbr = MakeLBracket();
            double volIn = ResultChecks.Volume(lbr);
            int concaveEdge = FindEdgeBetween(lbr, new Vector3d(1, 1, 0), new Vector3d(1, 1, 1));
            double r = 0.2;
            int s = 4;
            double alpha = 0.5 * Math.PI;

            var res = new MeshEdgeBevel().Compute(lbr, new[] { concaveEdge }, new MeshEdgeBevelOptions {
                Width = r,
                WidthMode = BevelWidthMode.RollingBallRadius,
                Profile = BevelProfile.CircularArc,
                Segments = s
            });
            Assert.Equal(MeshEdgeBevelStatus.Success, res.Status);
            AssertCleanClosed(res, lbr);

            double volOut = ResultChecks.Volume(res.Mesh);
            double deltaFlush = +1.0 * r * r * (Math.Tan(0.5 * alpha) - 0.5 * s * Math.Sin(alpha / s));
            // On the L-bracket, the concave fillet extends into the pocket outside the original flat cap,
            // so §4.1 takes the tapered pinch-cap fallback (t_a = t_b = r, L = 1) with exact closed-form ΔV_pinch.
            double expectedDelta = (1.0 - (2.0 / 3.0) * (2.0 * r) / 1.0) * deltaFlush;
            Assert.True(volOut > volIn, $"Concave fillet must increase volume ({volOut} vs {volIn})");
            Assert.Equal(volIn + expectedDelta, volOut, 12);
        }

        [Fact]
        public void SteppedBlock_SaddleCorner_FlatAndCurved()
        {
            DMesh3 step = MakeSteppedBlock();
            int eVert = FindEdgeBetween(step, new Vector3d(1, 0, 1), new Vector3d(1, 0, 2));
            int eConc = FindEdgeBetween(step, new Vector3d(1, 0, 1), new Vector3d(1, 2, 1));
            int eHorz = FindEdgeBetween(step, new Vector3d(1, 0, 1), new Vector3d(2, 0, 1));

            var flat = new MeshEdgeBevel().Compute(step, new[] { eVert, eConc, eHorz }, new MeshEdgeBevelOptions {
                Width = 0.15,
                Profile = BevelProfile.Flat
            });
            Assert.Equal(MeshEdgeBevelStatus.Success, flat.Status);
            AssertCleanClosed(flat, step);

            var curved = new MeshEdgeBevel().Compute(step, new[] { eVert, eConc, eHorz }, new MeshEdgeBevelOptions {
                Width = 0.12,
                Profile = BevelProfile.CircularArc,
                Segments = 2
            });
            Assert.Equal(MeshEdgeBevelStatus.Success, curved.Status);
            AssertCleanClosed(curved, step);
        }

        [Fact]
        public void Prisms_3_5_6_8_RollingBallVsFaceSlide()
        {
            int[] sideCounts = { 3, 5, 6, 8 };
            foreach (int sides in sideCounts) {
                DMesh3 prism = MakeRegularPrism(sides, radius: 1.0, height: 2.0);
                int[] sharp = MeshEdgeBevel.FindSharpEdges(prism, 15.0);
                double r = 0.08;
                var rb = new MeshEdgeBevel().Compute(prism, sharp, new MeshEdgeBevelOptions {
                    Width = r,
                    WidthMode = BevelWidthMode.RollingBallRadius,
                    Profile = BevelProfile.CircularArc,
                    Segments = 2
                });
                Assert.Equal(MeshEdgeBevelStatus.Success, rb.Status);
                AssertCleanClosed(rb, prism);
                Assert.True(ResultChecks.Volume(rb.Mesh) < ResultChecks.Volume(prism));

                var fs = new MeshEdgeBevel().Compute(prism, sharp, new MeshEdgeBevelOptions {
                    Width = 0.08,
                    WidthMode = BevelWidthMode.FaceSlideWidth,
                    Profile = BevelProfile.Flat
                });
                Assert.Equal(MeshEdgeBevelStatus.Success, fs.Status);
                AssertCleanClosed(fs, prism);
            }
        }

        [Fact]
        public void BladeWedge_1799999Deg_And_TinyRidge_CancellationFreeRatio_M10()
        {
            // 1. 179.9999-degree blade wedge (interior psi = 0.0001 deg, alpha = 179.9999 deg).
            double psiDeg = 0.0001;
            double psiRad = psiDeg * (Math.PI / 180.0);
            double expectedKBlade = 1.0 / Math.Tan(0.5 * psiRad);
            DMesh3 blade = MakeWedgePrism(psiRad, sideLen: 1.0, height: 1.0);
            int bladeEdge = FindEdgeBetween(blade, new Vector3d(0, 0, 0), new Vector3d(0, 0, 1));
            double rBlade = 0.1 / expectedKBlade;

            var bladeRes = new MeshEdgeBevel().Compute(blade, new[] { bladeEdge }, new MeshEdgeBevelOptions {
                Width = rBlade,
                WidthMode = BevelWidthMode.RollingBallRadius,
                Profile = BevelProfile.Flat
            });
            Assert.Equal(MeshEdgeBevelStatus.Success, bladeRes.Status);
            AssertCleanClosed(bladeRes, blade);
            // Measure fitted setback from original blade edge along side face.
            double half = 0.5 * psiRad;
            Vector3d nSide = new Vector3d(-Math.Sin(half), -Math.Cos(half), 0.0);
            double measuredD = MeasureFlatStripSetbackFromEdgeLine(bladeRes.Mesh, bladeRes.BevelStripGroupId,
                new Vector3d(0, 0, 0), new Vector3d(0, 0, 1), nSide, Vector3d.Zero);
            double measuredK = measuredD / rBlade;
            double relErrBlade = Math.Abs(measuredK - expectedKBlade) / expectedKBlade;
            Assert.True(relErrBlade <= 1e-9, $"179.9999 deg blade relative error {relErrBlade:E3} exceeded 1e-9");

            // 2. Tiny 1e-4-radian ridge prism at scales 2^-10 and 2^10.
            double alphaRidge = 1e-4;
            double expectedKRidge = Math.Tan(0.5 * alphaRidge);
            double[] scales = { 1.0 / 1024.0, 1024.0 };
            foreach (double s in scales) {
                DMesh3 ridge = ScaleMesh(MakeWedgePrism(Math.PI - alphaRidge, sideLen: 1.0, height: 1.0), s);
                int ridgeEdge = FindEdgeBetween(ridge, Vector3d.Zero, new Vector3d(0, 0, s));
                double w = 0.05 * s;
                var ridgeRes = new MeshEdgeBevel().Compute(ridge, new[] { ridgeEdge }, new MeshEdgeBevelOptions {
                    Width = w,
                    WidthMode = BevelWidthMode.FaceSlideWidth,
                    Profile = BevelProfile.Flat
                });
                Assert.Equal(MeshEdgeBevelStatus.Success, ridgeRes.Status);
                AssertCleanClosed(ridgeRes, ridge);

                // Compute exact rolling-ball radius from strip midpoint normal distance vs expected r = w / k_e.
                double halfRidge = 0.5 * (Math.PI - alphaRidge);
                Vector3d nR = new Vector3d(-Math.Sin(halfRidge), -Math.Cos(halfRidge), 0.0);
                double dMeas = MeasureFlatStripSetbackFromEdgeLine(ridgeRes.Mesh, ridgeRes.BevelStripGroupId,
                    Vector3d.Zero, new Vector3d(0, 0, s), nR, Vector3d.Zero);
                double relD = Math.Abs(dMeas - w) / w;
                Assert.True(relD <= 1e-9, $"Ridge setback relative err {relD:E3} at scale {s}");

                Assert.True(MeshEdgeBevel.TryComputeEdgeBendAngle(ridge, ridgeEdge, out double alphaMeas));
                double relAlpha = Math.Abs(alphaMeas - alphaRidge) / alphaRidge;
                Assert.True(relAlpha <= 1e-9, $"Ridge bend angle relative err {relAlpha:E3} at scale {s}");
                Assert.True(Math.Abs(Math.Tan(0.5 * alphaMeas) - expectedKRidge) / expectedKRidge <= 1e-9);
            }
        }

        [Fact]
        public void OctahedronApex_Valence4_LockedBoundary_M8()
        {
            DMesh3 oct = MakeRegularOctahedron();
            int[] apexEdges = {
                FindEdgeBetween(oct, new Vector3d(0, 0, 1), new Vector3d(1, 0, 0)),
                FindEdgeBetween(oct, new Vector3d(0, 0, 1), new Vector3d(0, 1, 0)),
                FindEdgeBetween(oct, new Vector3d(0, 0, 1), new Vector3d(-1, 0, 0)),
                FindEdgeBetween(oct, new Vector3d(0, 0, 1), new Vector3d(0, -1, 0))
            };

            var flat = new MeshEdgeBevel().Compute(oct, apexEdges, new MeshEdgeBevelOptions {
                Width = 0.15,
                Profile = BevelProfile.Flat
            });
            Assert.True(flat.Status == MeshEdgeBevelStatus.Success, $"{flat.Status}: {flat.Reason} ({flat.NotCleanReason})");
            AssertCleanClosed(flat, oct);
            Assert.Equal(1, flat.FallbackPatchCount);

            var curved = new MeshEdgeBevel().Compute(oct, apexEdges, new MeshEdgeBevelOptions {
                Width = 0.12,
                WidthMode = BevelWidthMode.RollingBallRadius,
                Profile = BevelProfile.CircularArc,
                Segments = 4
            });
            Assert.True(curved.Status == MeshEdgeBevelStatus.Success, $"{curved.Status}: {curved.Reason} ({curved.NotCleanReason})");
            AssertCleanClosed(curved, oct);
            Assert.Equal(1, curved.FallbackPatchCount);
        }

        [Fact]
        public void HexPyramidApex_Valence6_PinchCaps()
        {
            DMesh3 pyr = MakePyramid(sides: 6, radius: 1.0, height: 1.5);
            int[] apexEdges = pyr.EdgeIndices()
                .Where(eid => {
                    Index2i ev = pyr.GetEdgeV(eid);
                    return pyr.GetVertex(ev.a).z > 1.0 || pyr.GetVertex(ev.b).z > 1.0;
                })
                .ToArray();
            Assert.Equal(6, apexEdges.Length);

            var res = new MeshEdgeBevel().Compute(pyr, apexEdges, new MeshEdgeBevelOptions {
                Width = 0.1,
                Profile = BevelProfile.Flat
            });
            Assert.Equal(MeshEdgeBevelStatus.Success, res.Status);
            AssertCleanClosed(res, pyr);
            Assert.Equal(1, res.FallbackPatchCount);
        }

        [Fact]
        public void ThinCChannel_NonAdjacentWall_BackoffAndRefusal_M6()
        {
            double w = 0.4;
            double gap = 0.25 * w; // 0.1: chamfer x+y=2.4 crosses wall [1.1, 1.6]x[1.1, 2.0]; backoff to 0.1 clears x+y=2.1 < 2.2.
            DMesh3 chan = MakeThinCChannel(gap);
            int innerEdge = FindEdgeBetween(chan, new Vector3d(1.0, 1.0, 0.0), new Vector3d(1.0, 1.0, 1.0));

            // Backoff disabled: NotCleanReason self-intersection gate MUST refuse honestly (never Success!).
            var noBackoff = new MeshEdgeBevel().Compute(chan, new[] { innerEdge }, new MeshEdgeBevelOptions {
                Width = w,
                Profile = BevelProfile.Flat,
                ClampOverlap = true,
                MaxGlobalBackoffSteps = 0
            });
            Assert.NotEqual(MeshEdgeBevelStatus.Success, noBackoff.Status);
            Assert.NotEqual(MeshEdgeBevelStatus.SuccessClamped, noBackoff.Status);
            Assert.Null(noBackoff.Mesh);
            Assert.NotEmpty(noBackoff.NotCleanReason);

            // Backoff enabled: halves widths until clean.
            var withBackoff = new MeshEdgeBevel().Compute(chan, new[] { innerEdge }, new MeshEdgeBevelOptions {
                Width = w,
                Profile = BevelProfile.Flat,
                ClampOverlap = true,
                MaxGlobalBackoffSteps = 8
            });
            Assert.Equal(MeshEdgeBevelStatus.SuccessClamped, withBackoff.Status);
            AssertCleanClosed(withBackoff, chan);
            Assert.True(withBackoff.MaxEffectiveWidth < w);
        }

        [Fact]
        public void OpenLSheet_BoundaryTermination_7ClauseGate()
        {
            DMesh3 sheet = MakeOpenLSheet();
            int ridge = FindEdgeBetween(sheet, new Vector3d(0, 0, 0), new Vector3d(1, 0, 0));

            var flat = new MeshEdgeBevel().Compute(sheet, new[] { ridge }, new MeshEdgeBevelOptions {
                Width = 0.2,
                Profile = BevelProfile.Flat
            });
            Assert.Equal(MeshEdgeBevelStatus.Success, flat.Status);
            AssertCleanOpen(flat, sheet, expectedLoops: 1);

            var curved = new MeshEdgeBevel().Compute(sheet, new[] { ridge }, new MeshEdgeBevelOptions {
                Width = 0.2,
                Profile = BevelProfile.CircularArc,
                Segments = 3
            });
            Assert.Equal(MeshEdgeBevelStatus.Success, curved.Status);
            AssertCleanOpen(curved, sheet, expectedLoops: 1);
        }

        [Fact]
        public void SourceMap_FindTransitionEdges_CoplanarAndModes_M7()
        {
            // 1. Direct deterministic {0} vs {0,1} coplanar-edge test: Primary(tid) returns 0 on both sides,
            // so comparing Primary alone misses the shared edge (kills M7).
            DMesh3 flatQuad = new DMesh3();
            int v0 = flatQuad.AppendVertex(new Vector3d(0, 0, 0));
            int v1 = flatQuad.AppendVertex(new Vector3d(1, 0, 0));
            int v2 = flatQuad.AppendVertex(new Vector3d(1, 1, 0));
            int v3 = flatQuad.AppendVertex(new Vector3d(0, 1, 0));
            int t0 = flatQuad.AppendTriangle(v0, v1, v2);
            int t1 = flatQuad.AppendTriangle(v0, v2, v3);
            int sharedDiag = FindEdgeBetween(flatQuad, new Vector3d(0, 0, 0), new Vector3d(1, 1, 0));
            var mixBuilder = new SourceMap.Builder(flatQuad.MaxTriangleID);
            mixBuilder.Add(t0, SourceKind.On, new[] {
                new TriangleProvenance { MeshIndex = 0, SourceTriangle = 0 }
            });
            mixBuilder.Add(t1, SourceKind.On, new[] {
                new TriangleProvenance { MeshIndex = 0, SourceTriangle = 1 },
                new TriangleProvenance { MeshIndex = 1, SourceTriangle = 0 }
            });
            SourceMap mixMap = mixBuilder.Build(0.0);
            Assert.Equal(new[] { sharedDiag }, mixMap.FindTransitionEdges(flatQuad, TransitionEdgeMode.AnyOperandSetChange, 0.0));
            Assert.Empty(mixMap.FindTransitionEdges(flatQuad, TransitionEdgeMode.StrictOperandChange, 0.0));
            Assert.Empty(mixMap.FindTransitionEdges(flatQuad, TransitionEdgeMode.AnyOperandSetChange, 1.0));

            // 2. Real ExactMeshBoolean union of [0,2]^3 and [1,3]x[0,2]x[0,1] (non-rectangular coplanar overlap on y=0).
            DMesh3 a = MakeBox(0, 0, 0, 2, 2, 2);
            DMesh3 b = MakeBox(1, 0, 0, 3, 2, 1);
            var union = new ExactMeshBoolean(a, b, ExactMeshBoolean.Operations.Union) {
                TrackSources = true
            };
            Assert.True(union.Compute());
            Assert.NotNull(union.Sources);

            int[] anyEdges = union.Sources.FindTransitionEdges(union.Result, TransitionEdgeMode.AnyOperandSetChange, 0.0);
            int[] strictEdges = union.Sources.FindTransitionEdges(union.Result, TransitionEdgeMode.StrictOperandChange, 0.0);
            int[] sharpAny = union.Sources.FindTransitionEdges(union.Result, TransitionEdgeMode.AnyOperandSetChange, 10.0);
            Assert.NotEmpty(anyEdges);
            Assert.NotEmpty(sharpAny);
            Assert.True(strictEdges.Length <= anyEdges.Length);
            Assert.True(sharpAny.Length <= anyEdges.Length);
            // Verify strictEdges is a subset of anyEdges and every returned edge is ascending & interior manifold.
            for (int i = 1; i < anyEdges.Length; ++i)
                Assert.True(anyEdges[i] > anyEdges[i - 1]);
            foreach (int eid in anyEdges)
                Assert.False(union.Result.IsBoundaryEdge(eid));
            foreach (int eid in strictEdges)
                Assert.Contains(eid, anyEdges);

            // Check validation exceptions.
            Assert.Throws<ArgumentNullException>(() => union.Sources.FindTransitionEdges(null));
            Assert.Throws<ArgumentOutOfRangeException>(() => union.Sources.FindTransitionEdges(union.Result, TransitionEdgeMode.AnyOperandSetChange, -1.0));
            Assert.Throws<ArgumentOutOfRangeException>(() => union.Sources.FindTransitionEdges(union.Result, TransitionEdgeMode.AnyOperandSetChange, double.NaN));

            // SourceKind.New and SourceKind.Unknown are skipped deterministically.
            var builder = new SourceMap.Builder(union.Result.MaxTriangleID);
            foreach (int tid in union.Result.TriangleIndices())
                builder.Add(tid, tid % 2 == 0 ? SourceKind.New : SourceKind.Unknown, null);
            SourceMap emptySrc = builder.Build(0.0);
            Assert.Empty(emptySrc.FindTransitionEdges(union.Result));
        }

        [Fact]
        public void BooleanCSG_UnionAndDifference_BevelTransitionSeam()
        {
            DMesh3 a = MakeBox(0, 0, 0, 2, 2, 2);
            DMesh3 b = MakeBox(1.2, 0.5, 1.2, 2.8, 1.5, 2.8);

            var uPipe = new SolidBooleanPipeline(a, b, ExactMeshBoolean.Operations.Union) { TrackSources = true };
            Assert.True(uPipe.Compute());
            int[] uSeams = uPipe.Sources.FindTransitionEdges(uPipe.Result, TransitionEdgeMode.AnyOperandSetChange, 10.0);
            Assert.NotEmpty(uSeams);
            var uBevel = new MeshEdgeBevel().Compute(uPipe.Result, uSeams, new MeshEdgeBevelOptions {
                Width = 0.08,
                Profile = BevelProfile.Flat,
                ClampOverlap = true
            });
            Assert.True(uBevel.Status == MeshEdgeBevelStatus.Success || uBevel.Status == MeshEdgeBevelStatus.SuccessClamped);
            AssertCleanClosed(uBevel, uPipe.Result);

            var dPipe = new SolidBooleanPipeline(a, b, ExactMeshBoolean.Operations.Difference) { TrackSources = true };
            Assert.True(dPipe.Compute());
            int[] dSeams = dPipe.Sources.FindTransitionEdges(dPipe.Result, TransitionEdgeMode.AnyOperandSetChange, 10.0);
            Assert.NotEmpty(dSeams);
            var dBevel = new MeshEdgeBevel().Compute(dPipe.Result, dSeams, new MeshEdgeBevelOptions {
                Width = 0.08,
                Profile = BevelProfile.CircularArc,
                Segments = 2,
                ClampOverlap = true
            });
            Assert.True(dBevel.Status == MeshEdgeBevelStatus.Success || dBevel.Status == MeshEdgeBevelStatus.SuccessClamped);
            AssertCleanClosed(dBevel, dPipe.Result);
        }

        [Fact]
        public void SimilarityAll_Invariance_Pow2BitIdentical()
        {
            DMesh3 baseCube = MakeUnitCube();
            int baseEdge = FindEdgeBetween(baseCube, new Vector3d(0, 0, 0), new Vector3d(1, 0, 0));
            var bevel = new MeshEdgeBevel();

            MeshEdgeBevelResult idRes = bevel.Compute(baseCube, new[] { baseEdge }, new MeshEdgeBevelOptions {
                Width = 0.15,
                Profile = BevelProfile.CircularArc,
                Segments = 3
            });
            Assert.Equal(MeshEdgeBevelStatus.Success, idRes.Status);
            AssertCleanClosed(idRes, baseCube);

            foreach (Similarity sim in Similarity.All()) {
                DMesh3 transformed = Invariance.Transformed(baseCube, sim);
                double w = sim.ApplyLength(0.15);
                var res = bevel.Compute(transformed, new[] { baseEdge }, new MeshEdgeBevelOptions {
                    Width = w,
                    Profile = BevelProfile.CircularArc,
                    Segments = 3
                });
                Assert.Equal(MeshEdgeBevelStatus.Success, res.Status);
                AssertCleanClosed(res, transformed);
                if (sim.IsExact) {
                    Assert.Equal(idRes.GlobalWorkCount, res.GlobalWorkCount);
                    AssertMeshesBitIdentical(idRes.Mesh, res.Mesh, sim.Scale);
                    Assert.True(HasSameBits(idRes.EffectiveWidths[0] * sim.Scale, res.EffectiveWidths[0]));
                } else {
                    if (sim != Similarity.RotatedUtmMillimetre)
                        Assert.Equal(idRes.GlobalWorkCount, res.GlobalWorkCount);
                    double expectedVol = ResultChecks.Volume(idRes.Mesh) * sim.Scale * sim.Scale * sim.Scale;
                    double actualVol = ResultChecks.Volume(res.Mesh);
                    Assert.True(Math.Abs(actualVol - expectedVol) <= 1e-3 * expectedVol,
                        $"{sim.Name}: vol {actualVol} vs {expectedVol}");
                    if (sim != Similarity.RotatedUtmMillimetre) {
                        Assert.True(Math.Abs(actualVol - expectedVol) <= 1e-6 * expectedVol,
                            $"{sim.Name}: vol {actualVol} vs {expectedVol}");
                    }
                }
            }
        }

        [Fact]
        public void ExtremeScales_Pow2Minus540_Pow2Plus540_Utm1e8_Overflow1e308_M5()
        {
            DMesh3 unit = MakeUnitCube();
            int eid = FindEdgeBetween(unit, new Vector3d(0, 0, 0), new Vector3d(1, 0, 0));
            var bevel = new MeshEdgeBevel();
            var idRes = bevel.Compute(unit, new[] { eid }, new MeshEdgeBevelOptions { Width = 0.2, Profile = BevelProfile.Flat });
            Assert.Equal(MeshEdgeBevelStatus.Success, idRes.Status);

            double[] pow2Scales = { ExactPoint3.ScaleB(1.0, -540), ExactPoint3.ScaleB(1.0, 540) };
            foreach (double s in pow2Scales) {
                DMesh3 m = ScaleMesh(unit, s);
                var res = bevel.Compute(m, new[] { eid }, new MeshEdgeBevelOptions { Width = 0.2 * s, Profile = BevelProfile.Flat });
                Assert.Equal(MeshEdgeBevelStatus.Success, res.Status);
                AssertCleanClosed(res, m);
                AssertMeshesBitIdentical(idRes.Mesh, res.Mesh, s);
            }

            // UTM 1e8 centering and unconditional w_minWorld refusal.
            DMesh3 utm = new DMesh3(unit);
            Vector3d offset = new Vector3d(1e8, 1e8, 0.0);
            foreach (int vid in utm.VertexIndices())
                utm.SetVertex(vid, utm.GetVertex(vid) + offset);
            var utmOk = bevel.Compute(utm, new[] { eid }, new MeshEdgeBevelOptions { Width = 0.2, Profile = BevelProfile.Flat });
            Assert.Equal(MeshEdgeBevelStatus.Success, utmOk.Status);
            AssertCleanClosed(utmOk, utm);

            var utmTooTiny = bevel.Compute(utm, new[] { eid }, new MeshEdgeBevelOptions { Width = 1e-10, Profile = BevelProfile.Flat });
            Assert.Equal(MeshEdgeBevelStatus.RefusedGeometryTooThin, utmTooTiny.Status);
            Assert.Null(utmTooTiny.Mesh);

            // +/-1e308 overflow guard rejected cleanly as InvalidSelection.
            DMesh3 huge = ScaleMesh(unit, 1e308);
            var hugeRes = bevel.Compute(huge, new[] { eid }, new MeshEdgeBevelOptions { Width = 1e307, Profile = BevelProfile.Flat });
            Assert.Equal(MeshEdgeBevelStatus.InvalidSelection, hugeRes.Status);
            Assert.Null(hugeRes.Mesh);
        }

        [Fact]
        public void InvalidSelection_ValidationMatrix()
        {
            var bevel = new MeshEdgeBevel();
            DMesh3 cube = MakeUnitCube();
            int e0 = FindEdgeBetween(cube, new Vector3d(0, 0, 0), new Vector3d(1, 0, 0));
            var okOpts = new MeshEdgeBevelOptions { Width = 0.1 };

            Assert.Equal(MeshEdgeBevelStatus.InvalidSelection, bevel.Compute(null, new[] { e0 }, okOpts).Status);
            Assert.Equal(MeshEdgeBevelStatus.InvalidSelection, bevel.Compute(new DMesh3(), new[] { 0 }, okOpts).Status);
            Assert.Equal(MeshEdgeBevelStatus.InvalidSelection, bevel.Compute(cube, null, okOpts).Status);
            Assert.Equal(MeshEdgeBevelStatus.InvalidSelection, bevel.Compute(cube, new int[0], okOpts).Status);
            Assert.Equal(MeshEdgeBevelStatus.InvalidSelection, bevel.Compute(cube, new[] { e0 }, null).Status);
            Assert.Equal(MeshEdgeBevelStatus.InvalidSelection, bevel.Compute(cube, new[] { 9999 }, okOpts).Status);
            Assert.Equal(MeshEdgeBevelStatus.InvalidSelection, bevel.Compute(cube, new[] { e0 }, new MeshEdgeBevelOptions { Width = 0.0 }).Status);
            Assert.Equal(MeshEdgeBevelStatus.InvalidSelection, bevel.Compute(cube, new[] { e0 }, new MeshEdgeBevelOptions { Width = 0.1, Segments = 0 }).Status);
            Assert.Equal(MeshEdgeBevelStatus.InvalidSelection, bevel.Compute(cube, new[] { e0 }, new MeshEdgeBevelOptions { Width = 0.1, SuperEllipseExponent = 0.1 }).Status);
            Assert.Equal(MeshEdgeBevelStatus.InvalidSelection, bevel.Compute(cube, new[] { e0 }, new MeshEdgeBevelOptions { Width = 0.1, ClampSafetyFactor = 1.0 }).Status);
            Assert.Equal(MeshEdgeBevelStatus.InvalidSelection, bevel.Compute(cube, new[] { e0 }, new MeshEdgeBevelOptions { Width = 0.1, MinEffectiveWidthRatio = 0.0 }).Status);
            Assert.Equal(MeshEdgeBevelStatus.InvalidSelection, bevel.Compute(cube, new[] { e0 }, new MeshEdgeBevelOptions { Width = 0.1, MiterLimit = 0.5 }).Status);
            Assert.Equal(MeshEdgeBevelStatus.InvalidSelection, bevel.Compute(cube, new[] { e0 }, new MeshEdgeBevelOptions { Width = 0.1, EdgeWidths = new Dictionary<int, double> { { 9999, 0.1 } } }).Status);

            // Coplanar diagonal edge on cube face rejected.
            int coplanarEid = cube.EdgeIndices().First(eid => {
                Index2i ev = cube.GetEdgeV(eid);
                Vector3d d = cube.GetVertex(ev.b) - cube.GetVertex(ev.a);
                int nonZero = (Math.Abs(d.x) > 0 ? 1 : 0) + (Math.Abs(d.y) > 0 ? 1 : 0) + (Math.Abs(d.z) > 0 ? 1 : 0);
                return nonZero == 2;
            });
            Assert.Equal(MeshEdgeBevelStatus.InvalidSelection, bevel.Compute(cube, new[] { e0, coplanarEid }, okOpts).Status);

            // Open boundary edge rejected.
            DMesh3 sheet = MakeOpenLSheet();
            int bEid = sheet.EdgeIndices().First(eid => sheet.IsBoundaryEdge(eid));
            Assert.Equal(MeshEdgeBevelStatus.InvalidSelection, bevel.Compute(sheet, new[] { bEid }, okOpts).Status);

            // Distant bowtie vertex rejected.
            DMesh3 withBowtie = new DMesh3(cube);
            int apex = withBowtie.AppendVertex(new Vector3d(10, 0, 0));
            int a1 = withBowtie.AppendVertex(new Vector3d(11, 0, 0));
            int a2 = withBowtie.AppendVertex(new Vector3d(11, 1, 0));
            int b1 = withBowtie.AppendVertex(new Vector3d(9, 0, 1));
            int b2 = withBowtie.AppendVertex(new Vector3d(9, 1, 1));
            withBowtie.AppendTriangle(apex, a1, a2);
            withBowtie.AppendTriangle(apex, b1, b2);
            Assert.Equal(MeshEdgeBevelStatus.InvalidSelection, bevel.Compute(withBowtie, new[] { e0 }, okOpts).Status);

            // Non-finite vertex rejected.
            DMesh3 withNaN = new DMesh3(cube);
            withNaN.SetVertex(0, new Vector3d(double.NaN, 0, 0));
            Assert.Equal(MeshEdgeBevelStatus.InvalidSelection, bevel.Compute(withNaN, new[] { e0 }, okOpts).Status);

            // Unused far outlier vertex must not distort working frame.
            DMesh3 withOutlier = new DMesh3(cube);
            withOutlier.AppendVertex(new Vector3d(1e100, 1e100, 1e100));
            var outlierRes = bevel.Compute(withOutlier, new[] { e0 }, new MeshEdgeBevelOptions { Width = 0.2, Profile = BevelProfile.Flat });
            Assert.Equal(MeshEdgeBevelStatus.Success, outlierRes.Status);
            AssertCleanClosed(outlierRes, cube);
        }

        [Fact]
        public void Attributes_PreserveOriginalGroups_Normals_UVs_Colors()
        {
            DMesh3 cube = MakeUnitCube();
            cube.EnableTriangleGroups();
            cube.EnableVertexUVs(Vector2f.Zero);
            cube.EnableVertexColors(Vector3f.One);
            foreach (int vid in cube.VertexIndices()) {
                Vector3d p = cube.GetVertex(vid);
                cube.SetVertexUV(vid, new Vector2f((float)p.x, (float)p.y));
                cube.SetVertexColor(vid, new Vector3f((float)p.x, (float)p.y, (float)p.z));
            }
            int g = 5;
            foreach (int tid in cube.TriangleIndices())
                cube.SetTriangleGroup(tid, g++);
            int maxG = g - 1;
            int e0 = FindEdgeBetween(cube, new Vector3d(0, 0, 0), new Vector3d(1, 0, 0));

            var res = new MeshEdgeBevel().Compute(cube, new[] { e0 }, new MeshEdgeBevelOptions {
                Width = 0.2,
                Profile = BevelProfile.CircularArc,
                Segments = 2,
                PreserveOriginalGroups = true
            });
            Assert.Equal(MeshEdgeBevelStatus.Success, res.Status);
            AssertCleanClosed(res, cube);
            Assert.Equal(-1, res.OriginalGroupId);
            Assert.Equal(maxG + 1, res.BevelStripGroupId);
            Assert.Equal(maxG + 2, res.CornerPatchGroupId);
            Assert.True(res.Mesh.HasVertexNormals);
            Assert.True(res.Mesh.HasVertexUVs);
            Assert.True(res.Mesh.HasVertexColors);
            foreach (int vid in res.Mesh.VertexIndices()) {
                Vector3f n = res.Mesh.GetVertexNormal(vid);
                Assert.True(MathUtil.IsFinite(n.x) && MathUtil.IsFinite(n.y) && MathUtil.IsFinite(n.z));
                Assert.InRange(n.Length, 0.99f, 1.01f);
            }
        }

        [Fact]
        public void Reuse_And_MidLoopCancellation()
        {
            DMesh3 cube = MakeUnitCube();
            int e0 = FindEdgeBetween(cube, new Vector3d(0, 0, 0), new Vector3d(1, 0, 0));
            int[] all = MeshEdgeBevel.FindSharpEdges(cube, 30.0);
            var optsA = new MeshEdgeBevelOptions { Width = 0.15, Profile = BevelProfile.Flat };
            var optsB = new MeshEdgeBevelOptions { Width = 0.1, Profile = BevelProfile.CircularArc, Segments = 2 };

            var reused = new MeshEdgeBevel();
            var rFail = reused.Compute(cube, new[] { 9999 }, optsA);
            Assert.Equal(MeshEdgeBevelStatus.InvalidSelection, rFail.Status);

            var rA = reused.Compute(cube, new[] { e0 }, optsA);
            var rB = reused.Compute(cube, all, optsB);
            var freshB = new MeshEdgeBevel().Compute(cube, all, optsB);
            Assert.Equal(MeshEdgeBevelStatus.Success, rA.Status);
            Assert.Equal(MeshEdgeBevelStatus.Success, rB.Status);
            AssertMeshesBitIdentical(freshB.Mesh, rB.Mesh);

            // Mid-loop cancellation after edge analysis, then successful reuse.
            using (var cts = new CancellationTokenSource()) {
                reused.StageCheckpointForTests = stage => {
                    if (stage == "after_edge_data")
                        cts.Cancel();
                };
                var cancelled = reused.Compute(cube, all, optsB, cts.Token);
                Assert.Equal(MeshEdgeBevelStatus.Cancelled, cancelled.Status);
                Assert.Null(cancelled.Mesh);
            }
            reused.StageCheckpointForTests = null;
            var afterCancel = reused.Compute(cube, all, optsB);
            Assert.Equal(MeshEdgeBevelStatus.Success, afterCancel.Status);
            AssertMeshesBitIdentical(freshB.Mesh, afterCancel.Mesh);
        }

        [Fact]
        public void WorkBudget_DefaultPin_SubdividedSeries_And_ExactBoundary()
        {
            Assert.Equal(2_000_000L, new MeshEdgeBevelOptions().MaxWorkUnits);

            var bevel = new MeshEdgeBevel();
            int[] divs = { 1, 2, 4 };
            var works = new long[divs.Length];
            var sizes = new long[divs.Length];
            for (int i = 0; i < divs.Length; ++i) {
                DMesh3 box = MakeSubdividedCube(divs[i]);
                int[] sharp = MeshEdgeBevel.FindSharpEdges(box, 30.0);
                var res = bevel.Compute(box, sharp, new MeshEdgeBevelOptions {
                    Width = 0.08,
                    Profile = BevelProfile.Flat
                });
                Assert.Equal(MeshEdgeBevelStatus.Success, res.Status);
                AssertCleanClosed(res, box);
                works[i] = res.GlobalWorkCount;
                sizes[i] = box.TriangleCount + box.EdgeCount;
            }
            Assert.True(works[1] > works[0] && works[2] > works[1]);
            // Ratio work/inputSize stays bounded (no super-linear blow-up).
            double r0 = (double)works[0] / sizes[0];
            double r2 = (double)works[2] / sizes[2];
            Assert.True(r2 <= 2.5 * r0, $"Work grew super-linearly: ratio {r2} vs {r0}");

            // Exact cap boundary: == work succeeds, == work - 1 fails with NotClean.
            DMesh3 cube = MakeUnitCube();
            int e0 = FindEdgeBetween(cube, new Vector3d(0, 0, 0), new Vector3d(1, 0, 0));
            var baseRes = bevel.Compute(cube, new[] { e0 }, new MeshEdgeBevelOptions { Width = 0.1, Profile = BevelProfile.Flat });
            Assert.Equal(MeshEdgeBevelStatus.Success, baseRes.Status);
            Assert.Equal(124L, baseRes.GlobalWorkCount);
            var atCap = bevel.Compute(cube, new[] { e0 }, new MeshEdgeBevelOptions {
                Width = 0.1,
                Profile = BevelProfile.Flat,
                MaxWorkUnits = baseRes.GlobalWorkCount
            });
            Assert.Equal(MeshEdgeBevelStatus.Success, atCap.Status);
            var belowCap = bevel.Compute(cube, new[] { e0 }, new MeshEdgeBevelOptions {
                Width = 0.1,
                Profile = BevelProfile.Flat,
                MaxWorkUnits = baseRes.GlobalWorkCount - 1
            });
            Assert.Equal(MeshEdgeBevelStatus.NotClean, belowCap.Status);
            Assert.Null(belowCap.Mesh);

            // GlobalWorkCount invariance across vertex/triangle renumbering (same geometry).
            var perm = new DMesh3();
            int[] oldVids = cube.VertexIndices().Reverse().ToArray();
            var oldToNew = new Dictionary<int, int>();
            for (int i = 0; i < oldVids.Length; ++i)
                oldToNew[oldVids[i]] = perm.AppendVertex(cube.GetVertex(oldVids[i]));
            int[] oldTids = cube.TriangleIndices().Reverse().ToArray();
            for (int i = 0; i < oldTids.Length; ++i) {
                Index3i tv = cube.GetTriangle(oldTids[i]);
                perm.AppendTriangle(oldToNew[tv.a], oldToNew[tv.b], oldToNew[tv.c]);
            }
            int permE0 = FindEdgeBetween(perm, new Vector3d(0, 0, 0), new Vector3d(1, 0, 0));
            var permRes = bevel.Compute(perm, new[] { permE0 }, new MeshEdgeBevelOptions {
                Width = 0.1,
                Profile = BevelProfile.Flat
            });
            Assert.Equal(MeshEdgeBevelStatus.Success, permRes.Status);
            AssertCleanClosed(permRes, perm);
            Assert.Equal(baseRes.GlobalWorkCount, permRes.GlobalWorkCount);
            Assert.Equal(baseRes.EffectiveWidths[0], permRes.EffectiveWidths[0]);
        }

        [Fact]
        public void AppendTriangleFailure_ReportsNotCleanAndExactCode_M9()
        {
            DMesh3 cube = MakeUnitCube();
            int e0 = FindEdgeBetween(cube, new Vector3d(0, 0, 0), new Vector3d(1, 0, 0));

            var bevel = new MeshEdgeBevel {
                AppendTriangleForTests = (m, tv, gid) => DMesh3.NonManifoldID
            };
            var nonManifold = bevel.Compute(cube, new[] { e0 }, new MeshEdgeBevelOptions { Width = 0.1 });
            Assert.Equal(MeshEdgeBevelStatus.NotClean, nonManifold.Status);
            Assert.Null(nonManifold.Mesh);
            Assert.Contains("AppendTriangle", nonManifold.Reason);
            Assert.Contains("NonManifoldID", nonManifold.Reason);

            bevel.AppendTriangleForTests = (m, tv, gid) => DMesh3.InvalidID;
            var invalid = bevel.Compute(cube, new[] { e0 }, new MeshEdgeBevelOptions { Width = 0.1 });
            Assert.Equal(MeshEdgeBevelStatus.NotClean, invalid.Status);
            Assert.Null(invalid.Mesh);
            Assert.Contains("AppendTriangle", invalid.Reason);
            Assert.Contains("InvalidID", invalid.Reason);
        }

        [Fact]
        public void ResidualBackoff_CancellationAndWorkBudget_B1()
        {
            DMesh3 cube = MakeUnitCube();
            int eA = FindEdgeBetween(cube, new Vector3d(0, 0, 1), new Vector3d(1, 0, 1));
            int eB = FindEdgeBetween(cube, new Vector3d(0, 1, 1), new Vector3d(1, 1, 1));
            int[] sel = { eA, eB };

            // MaxClampIterations = 1 with overlapping widths forces entry into residual_backoff loop.
            var baseOpts = new MeshEdgeBevelOptions {
                Width = 0.6,
                Profile = BevelProfile.Flat,
                ClampOverlap = true,
                ClampSafetyFactor = 0.95,
                MaxClampIterations = 1,
                MaxGlobalBackoffSteps = 4,
                MinEffectiveWidthRatio = 0.05
            };
            var okRes = new MeshEdgeBevel().Compute(cube, sel, baseOpts);
            Assert.Equal(MeshEdgeBevelStatus.SuccessClamped, okRes.Status);
            AssertCleanClosed(okRes, cube);

            // 1. Cancellation inside residual_backoff returns Cancelled.
            var cancelBevel = new MeshEdgeBevel();
            bool sawResidual = false;
            using (var cts = new CancellationTokenSource()) {
                cancelBevel.StageCheckpointForTests = stage => {
                    if (stage == "residual_backoff") {
                        sawResidual = true;
                        cts.Cancel();
                    }
                };
                var cancelled = cancelBevel.Compute(cube, sel, baseOpts, cts.Token);
                Assert.True(sawResidual, "Expected residual_backoff checkpoint to fire");
                Assert.Equal(MeshEdgeBevelStatus.Cancelled, cancelled.Status);
                Assert.Null(cancelled.Mesh);
            }

            // 2. Work budget exhausted at residual_backoff returns NotClean.
            var noBackoff = new MeshEdgeBevel().Compute(cube, sel, new MeshEdgeBevelOptions {
                Width = 0.6,
                Profile = BevelProfile.Flat,
                ClampOverlap = true,
                ClampSafetyFactor = 0.95,
                MaxClampIterations = 1,
                MaxGlobalBackoffSteps = 0,
                MinEffectiveWidthRatio = 0.05
            });
            Assert.Equal(MeshEdgeBevelStatus.RefusedGeometryTooThin, noBackoff.Status);

            var budgetBevel = new MeshEdgeBevel();
            bool sawBudgetResidual = false;
            budgetBevel.StageCheckpointForTests = stage => {
                if (stage == "residual_backoff")
                    sawBudgetResidual = true;
            };
            var exhausted = budgetBevel.Compute(cube, sel, new MeshEdgeBevelOptions {
                Width = 0.6,
                Profile = BevelProfile.Flat,
                ClampOverlap = true,
                ClampSafetyFactor = 0.95,
                MaxClampIterations = 1,
                MaxGlobalBackoffSteps = 4,
                MinEffectiveWidthRatio = 0.05,
                MaxWorkUnits = noBackoff.GlobalWorkCount
            });
            Assert.True(sawBudgetResidual, "Expected residual_backoff checkpoint before budget exhaustion");
            Assert.Equal(MeshEdgeBevelStatus.NotClean, exhausted.Status);
            Assert.Null(exhausted.Mesh);
            Assert.Contains("Work budget", exhausted.Reason);
        }

        [Fact]
        public void DynamicPullback_FiftyIndependentViolations_ConvergesWithoutGlobalHalving_B2()
        {
            // 80 disconnected T-shapes where triangle inset clamps (e1, e2) to 0.475 while leaving e0 at 0.55,
            // so e1 violates dynamic pullback (0.55 + 0.475 = 1.025 > 0.95) on all 80 simultaneously (80 > MaxClampIterations=60).
            const int count = 80;
            var combined = new DMesh3();
            var editor = new MeshEditor(combined);
            for (int i = 0; i < count; ++i) {
                double x = 6.0 * i;
                var poly = new[] {
                    new Vector2d(x, 0.0),
                    new Vector2d(x + 1.0, 0.0),
                    new Vector2d(x + 1.0, 1.0),
                    new Vector2d(x + 2.0, 1.0),
                    new Vector2d(x + 2.0, 2.0),
                    new Vector2d(x - 1.0, 2.0),
                    new Vector2d(x - 1.0, 1.0),
                    new Vector2d(x, 1.0)
                };
                editor.AppendMesh(MakeExtrudedPolygonZ(poly, 0.0, 1.0));
            }

            var sel = new List<int>(count * 3);
            foreach (int eid in combined.EdgeIndices()) {
                Index2i ev = combined.GetEdgeV(eid);
                Vector3d p0 = combined.GetVertex(ev.a);
                Vector3d p1 = combined.GetVertex(ev.b);
                if (Math.Abs(p0.z - 1.0) > 1e-12 || Math.Abs(p1.z - 1.0) > 1e-12)
                    continue;
                if (!MeshEdgeBevel.TryComputeEdgeBendAngle(combined, eid, out double alpha) || alpha < 0.1)
                    continue;
                bool isBottom = Math.Abs(p0.y) < 1e-12 && Math.Abs(p1.y) < 1e-12;
                bool isStemSide = Math.Abs(p0.x - p1.x) < 1e-12 && p0.y <= 1.0 + 1e-12 && p1.y <= 1.0 + 1e-12;
                if (isBottom || isStemSide)
                    sel.Add(eid);
            }
            Assert.Equal(count * 3, sel.Count);

            var res = new MeshEdgeBevel().Compute(combined, sel, new MeshEdgeBevelOptions {
                Width = 0.55,
                Profile = BevelProfile.Flat,
                ClampOverlap = true,
                ClampSafetyFactor = 0.95,
                MaxClampIterations = 60
            });
            Assert.True(res.Status == MeshEdgeBevelStatus.SuccessClamped, $"{res.Status}: {res.Reason} ({res.NotCleanReason})");
            AssertCleanClosed(res, combined);
            // Global 0.5x backoff would drop initial 0.55 edges to <= 0.275; parallel sweep converges near 0.475.
            Assert.True(res.MaxEffectiveWidth > 0.40,
                $"Expected sweep convergence without global halving, got MaxEffectiveWidth={res.MaxEffectiveWidth}");
        }

        [Fact]
        public void OpenLSheet_NearOppositeWall_BackoffAndRefusal_M6()
        {
            DMesh3 sheet = MakeOpenLSheet();
            // Opposite open quad at y = 0.1, z in [0.1, 0.6]: no contact with floor z=0 or wall y=0,
            // intersected by chamfer plane y+z=0.4, cleared by backoff plane y+z=0.1.
            int q0 = sheet.AppendVertex(new Vector3d(0.0, 0.1, 0.1));
            int q1 = sheet.AppendVertex(new Vector3d(1.0, 0.1, 0.1));
            int q2 = sheet.AppendVertex(new Vector3d(1.0, 0.1, 0.6));
            int q3 = sheet.AppendVertex(new Vector3d(0.0, 0.1, 0.6));
            sheet.AppendTriangle(q0, q1, q2);
            sheet.AppendTriangle(q0, q2, q3);
            int ridge = FindEdgeBetween(sheet, new Vector3d(0, 0, 0), new Vector3d(1, 0, 0));

            var noBackoff = new MeshEdgeBevel().Compute(sheet, new[] { ridge }, new MeshEdgeBevelOptions {
                Width = 0.4,
                Profile = BevelProfile.Flat,
                ClampOverlap = true,
                MaxGlobalBackoffSteps = 0
            });
            Assert.NotEqual(MeshEdgeBevelStatus.Success, noBackoff.Status);
            Assert.NotEqual(MeshEdgeBevelStatus.SuccessClamped, noBackoff.Status);
            Assert.Null(noBackoff.Mesh);
            Assert.Equal("self-intersections", noBackoff.NotCleanReason);

            var withBackoff = new MeshEdgeBevel().Compute(sheet, new[] { ridge }, new MeshEdgeBevelOptions {
                Width = 0.4,
                Profile = BevelProfile.Flat,
                ClampOverlap = true,
                MaxGlobalBackoffSteps = 8
            });
            Assert.Equal(MeshEdgeBevelStatus.SuccessClamped, withBackoff.Status);
            AssertCleanOpen(withBackoff, sheet, expectedLoops: 2);
            Assert.True(withBackoff.MaxEffectiveWidth < 0.2);
        }

        [Fact]
        public void ConcaveAndAsymmetricValence3_Orient3d_M4()
        {
            DMesh3 outer = MakeBox(0, 0, 0, 2, 2, 2);
            DMesh3 cutout = MakeBox(1, 1, 1, 3, 3, 3);
            var diff = new ExactMeshBoolean(outer, cutout, ExactMeshBoolean.Operations.Difference);
            Assert.True(diff.Compute());
            DMesh3 notch = diff.Result;
            double volIn = ResultChecks.Volume(notch);

            int eX = FindEdgeBetween(notch, new Vector3d(1, 1, 1), new Vector3d(2, 1, 1));
            int eY = FindEdgeBetween(notch, new Vector3d(1, 1, 1), new Vector3d(1, 2, 1));
            int eZ = FindEdgeBetween(notch, new Vector3d(1, 1, 1), new Vector3d(1, 1, 2));

            var asymFlat = new MeshEdgeBevel().Compute(notch, new[] { eX, eY, eZ }, new MeshEdgeBevelOptions {
                EdgeWidths = new Dictionary<int, double> { { eX, 0.1 }, { eY, 0.15 }, { eZ, 0.2 } },
                Profile = BevelProfile.Flat
            });
            Assert.Equal(MeshEdgeBevelStatus.Success, asymFlat.Status);
            AssertCleanClosed(asymFlat, notch);
            Assert.True(ResultChecks.Volume(asymFlat.Mesh) > volIn);

            var curved = new MeshEdgeBevel().Compute(notch, new[] { eX, eY, eZ }, new MeshEdgeBevelOptions {
                Width = 0.15,
                WidthMode = BevelWidthMode.RollingBallRadius,
                Profile = BevelProfile.CircularArc,
                Segments = 4
            });
            Assert.Equal(MeshEdgeBevelStatus.Success, curved.Status);
            AssertCleanClosed(curved, notch);
            Assert.True(ResultChecks.Volume(curved.Mesh) > volIn);
        }

        [Fact]
        public void ValidateTrimmedFaceLoopAreas_RejectsInvertedLoops_B4()
        {
            Assert.False(MeshEdgeBevel.ValidateTrimmedFaceLoopAreas(new[] { -1.0 }, 0, out string r1));
            Assert.NotEmpty(r1);
            Assert.False(MeshEdgeBevel.ValidateTrimmedFaceLoopAreas(new[] { -1.0, -0.25 }, 1, out string r2));
            Assert.NotEmpty(r2);
            Assert.False(MeshEdgeBevel.ValidateTrimmedFaceLoopAreas(new[] { 0.0 }, 2, out _));
            Assert.False(MeshEdgeBevel.ValidateTrimmedFaceLoopAreas(new[] { double.NaN }, 3, out _));
            Assert.False(MeshEdgeBevel.ValidateTrimmedFaceLoopAreas(new double[0], 4, out _));
            Assert.True(MeshEdgeBevel.ValidateTrimmedFaceLoopAreas(new[] { 1.0, -0.25 }, 5, out string rOk));
            Assert.Equal("", rOk);
        }

        [Fact]
        public void MiterLimit_BevelCutCap_PositiveAndRefusal_N4()
        {
            // Positive: 300-degree reflex V-notch with d=0.1 and MiterLimit=1.5 caps the outward miter spike from x=0.20 to x=0.15.
            double yNotch = 2.0 / Math.Sqrt(3.0);
            var notchPoly = new[] {
                new Vector2d(0.0, 0.0),
                new Vector2d(-2.0, -yNotch),
                new Vector2d(-2.0, -2.0),
                new Vector2d(2.0, -2.0),
                new Vector2d(2.0, 2.0),
                new Vector2d(-2.0, 2.0),
                new Vector2d(-2.0, yNotch)
            };
            DMesh3 notch = MakeExtrudedPolygonZ(notchPoly, 0.0, 1.0);
            int eNa = FindEdgeBetween(notch, new Vector3d(0, 0, 1), new Vector3d(-2.0, -yNotch, 1));
            int eNb = FindEdgeBetween(notch, new Vector3d(0, 0, 1), new Vector3d(-2.0, yNotch, 1));

            var capRes = new MeshEdgeBevel().Compute(notch, new[] { eNa, eNb }, new MeshEdgeBevelOptions {
                Width = 0.1,
                Profile = BevelProfile.Flat,
                MiterLimit = 1.5
            });
            Assert.True(capRes.Status == MeshEdgeBevelStatus.Success, $"{capRes.Status}: {capRes.Reason} ({capRes.NotCleanReason})");
            AssertCleanClosed(capRes, notch);
            Assert.Equal(3, capRes.CornerCount);
            var capVerts = new List<Vector3d>();
            foreach (int vid in capRes.Mesh.VertexIndices()) {
                Vector3d p = capRes.Mesh.GetVertex(vid);
                if (p.x > 0.08 && p.x < 0.5 && Math.Abs(p.y) < 0.1 && Math.Abs(p.z - 1.0) < 1e-9)
                    capVerts.Add(p);
            }
            Assert.Equal(2, capVerts.Count);
            Assert.All(capVerts, p => Assert.Equal(0.15, p.x, 6));

            // Refusal: 20-degree wedge with MiterLimit=1.5 (< 0.5/sin(10 deg) = 2.88) escapes convex wedge.
            double psi20 = 20.0 * Math.PI / 180.0;
            double x20 = 2.0 * Math.Cos(0.5 * psi20);
            double y20 = 2.0 * Math.Sin(0.5 * psi20);
            DMesh3 w20 = MakeWedgePrism(psi20, sideLen: 2.0, height: 1.0);
            int e20a = FindEdgeBetween(w20, new Vector3d(0, 0, 1), new Vector3d(x20, -y20, 1));
            int e20b = FindEdgeBetween(w20, new Vector3d(0, 0, 1), new Vector3d(x20, y20, 1));

            var refuseRes = new MeshEdgeBevel().Compute(w20, new[] { e20a, e20b }, new MeshEdgeBevelOptions {
                Width = 0.05,
                Profile = BevelProfile.Flat,
                MiterLimit = 1.5
            });
            Assert.Equal(MeshEdgeBevelStatus.RefusedGeometryTooThin, refuseRes.Status);
            Assert.Null(refuseRes.Mesh);
            Assert.NotEmpty(refuseRes.Reason);
        }

        [Fact]
        public void EdgeCases_ReviewCoverage_N9()
        {
            // 1. Valence-2 CreaseSplit == true sector (unequal widths across unselected vertical crease at origin).
            DMesh3 cube = MakeUnitCube();
            int eX = FindEdgeBetween(cube, new Vector3d(0, 0, 0), new Vector3d(1, 0, 0));
            int eY = FindEdgeBetween(cube, new Vector3d(0, 0, 0), new Vector3d(0, 1, 0));
            var splitRes = new MeshEdgeBevel().Compute(cube, new[] { eX, eY }, new MeshEdgeBevelOptions {
                EdgeWidths = new Dictionary<int, double> { { eX, 0.1 }, { eY, 0.2 } },
                Profile = BevelProfile.Flat
            });
            Assert.Equal(MeshEdgeBevelStatus.Success, splitRes.Status);
            AssertCleanClosed(splitRes, cube);

            // 2. Coplanar face trimming with an interior hole (pierced square plate).
            DMesh3 outerPlate = MakeBox(0, 0, 0, 4, 4, 1);
            DMesh3 holeBox = MakeBox(1, 1, -1, 3, 3, 2);
            var pierce = new ExactMeshBoolean(outerPlate, holeBox, ExactMeshBoolean.Operations.Difference);
            Assert.True(pierce.Compute());
            DMesh3 plate = pierce.Result;
            int outerTop = FindEdgeBetween(plate, new Vector3d(0, 0, 1), new Vector3d(4, 0, 1));
            var plateRes = new MeshEdgeBevel().Compute(plate, new[] { outerTop }, new MeshEdgeBevelOptions {
                Width = 0.2,
                Profile = BevelProfile.Flat
            });
            Assert.Equal(MeshEdgeBevelStatus.Success, plateRes.Status);
            AssertCleanClosed(plateRes, plate);

            // 3. w_areaFloor,e refusal (above ratioFloor and wMinWorld, below 2*S*1e-12*diag^2/(c_e*L_e)).
            DMesh3 longBox = MakeBox(0, 0, 0, 100, 1, 1);
            int shortEdge = FindEdgeBetween(longBox, new Vector3d(0, 0, 0), new Vector3d(0, 1, 0));
            var areaFloorRes = new MeshEdgeBevel().Compute(longBox, new[] { shortEdge }, new MeshEdgeBevelOptions {
                Width = 1e-8,
                MinEffectiveWidthRatio = 0.01,
                Profile = BevelProfile.Flat
            });
            Assert.Equal(MeshEdgeBevelStatus.RefusedGeometryTooThin, areaFloorRes.Status);
            Assert.Null(areaFloorRes.Mesh);

            // 4. MaxGlobalBackoffSteps hitting floorWidthsWork preserves lastNotClean reason.
            DMesh3 chan = MakeThinCChannel(gap: 0.1);
            int innerEdge = FindEdgeBetween(chan, new Vector3d(1, 1, 0), new Vector3d(1, 1, 1));
            var floorRes = new MeshEdgeBevel().Compute(chan, new[] { innerEdge }, new MeshEdgeBevelOptions {
                Width = 0.4,
                MinEffectiveWidthRatio = 0.6,
                Profile = BevelProfile.Flat,
                ClampOverlap = true,
                MaxGlobalBackoffSteps = 4
            });
            Assert.Equal(MeshEdgeBevelStatus.RefusedGeometryTooThin, floorRes.Status);
            Assert.Null(floorRes.Mesh);
            Assert.Equal("self-intersections", floorRes.NotCleanReason);
            Assert.Contains("self-intersections", floorRes.Reason);

            // 5. PreserveOriginalGroups with mixed-group coplanar face and maxG overflow guard.
            DMesh3 mixed = MakeSubdividedCube(2);
            mixed.EnableTriangleGroups();
            int g11Count = 0, g22Count = 0;
            foreach (int tid in mixed.TriangleIndices()) {
                Index3i tv = mixed.GetTriangle(tid);
                Vector3d a = mixed.GetVertex(tv.a), b = mixed.GetVertex(tv.b), c = mixed.GetVertex(tv.c);
                if (a.z == 1.0 && b.z == 1.0 && c.z == 1.0) {
                    double cy = (a.y + b.y + c.y) / 3.0;
                    if (cy < 0.5) { mixed.SetTriangleGroup(tid, 11); g11Count++; }
                    else { mixed.SetTriangleGroup(tid, 22); g22Count++; }
                } else {
                    mixed.SetTriangleGroup(tid, 3);
                }
            }
            Assert.True(g11Count > 0 && g22Count > 0);
            int[] topFrontEdges = mixed.EdgeIndices().Where(eid => {
                Index2i ev = mixed.GetEdgeV(eid);
                Vector3d p0 = mixed.GetVertex(ev.a), p1 = mixed.GetVertex(ev.b);
                return p0.z == 1.0 && p1.z == 1.0 && p0.y == 0.0 && p1.y == 0.0;
            }).ToArray();
            var mixedRes = new MeshEdgeBevel().Compute(mixed, topFrontEdges, new MeshEdgeBevelOptions {
                Width = 0.1,
                Profile = BevelProfile.Flat,
                PreserveOriginalGroups = true
            });
            Assert.Equal(MeshEdgeBevelStatus.Success, mixedRes.Status);
            AssertCleanClosed(mixedRes, mixed);
            var outGroups = new HashSet<int>();
            foreach (int tid in mixedRes.Mesh.TriangleIndices())
                outGroups.Add(mixedRes.Mesh.GetTriangleGroup(tid));
            Assert.Contains(11, outGroups);
            Assert.Contains(22, outGroups);

            DMesh3 ovf = MakeUnitCube();
            ovf.EnableTriangleGroups();
            ovf.SetTriangleGroup(ovf.TriangleIndices().First(), int.MaxValue - 2);
            var ovfRes = new MeshEdgeBevel().Compute(ovf, new[] { eX }, new MeshEdgeBevelOptions {
                Width = 0.1,
                PreserveOriginalGroups = true
            });
            Assert.Equal(MeshEdgeBevelStatus.NotClean, ovfRes.Status);
            Assert.Null(ovfRes.Mesh);

            // 6. ComputeVertexNormals = true at 2^-540 and 2^540.
            foreach (double s in new[] { ExactPoint3.ScaleB(1.0, -540), ExactPoint3.ScaleB(1.0, 540) }) {
                DMesh3 sc = ScaleMesh(cube, s);
                var nr = new MeshEdgeBevel().Compute(sc, new[] { eX }, new MeshEdgeBevelOptions {
                    Width = 0.2 * s,
                    Profile = BevelProfile.Flat,
                    ComputeVertexNormals = true
                });
                Assert.Equal(MeshEdgeBevelStatus.Success, nr.Status);
                AssertCleanClosed(nr, sc);
                Assert.True(nr.Mesh.HasVertexNormals);
                foreach (int vid in nr.Mesh.VertexIndices()) {
                    Vector3f n = nr.Mesh.GetVertexNormal(vid);
                    Assert.True(MathUtil.IsFinite(n.x) && MathUtil.IsFinite(n.y) && MathUtil.IsFinite(n.z));
                    Assert.InRange(n.Length, 0.99f, 1.01f);
                }
            }

            // 7. SuperEllipse on concave inner edge and non-90-degree edge.
            DMesh3 lbr = MakeLBracket();
            int conc = FindEdgeBetween(lbr, new Vector3d(1, 1, 0), new Vector3d(1, 1, 1));
            var seConc = new MeshEdgeBevel().Compute(lbr, new[] { conc }, new MeshEdgeBevelOptions {
                Width = 0.15,
                Profile = BevelProfile.SuperEllipse,
                Segments = 3,
                SuperEllipseExponent = 3.0
            });
            Assert.Equal(MeshEdgeBevelStatus.Success, seConc.Status);
            AssertCleanClosed(seConc, lbr);

            DMesh3 hex = MakeRegularPrism(6, radius: 1.0, height: 2.0);
            int hexVert = hex.EdgeIndices().First(eid => {
                Index2i ev = hex.GetEdgeV(eid);
                return Math.Abs(hex.GetVertex(ev.a).z - hex.GetVertex(ev.b).z) > 1.0;
            });
            var seHex = new MeshEdgeBevel().Compute(hex, new[] { hexVert }, new MeshEdgeBevelOptions {
                Width = 0.1,
                Profile = BevelProfile.SuperEllipse,
                Segments = 3,
                SuperEllipseExponent = 3.0
            });
            Assert.Equal(MeshEdgeBevelStatus.Success, seHex.Status);
            AssertCleanClosed(seHex, hex);

            // 8. FindSharpEdges validation exceptions.
            Assert.Throws<ArgumentNullException>(() => MeshEdgeBevel.FindSharpEdges(null, 30.0));
            Assert.Throws<ArgumentOutOfRangeException>(() => MeshEdgeBevel.FindSharpEdges(cube, -1.0));
            Assert.Throws<ArgumentOutOfRangeException>(() => MeshEdgeBevel.FindSharpEdges(cube, 181.0));
            Assert.Throws<ArgumentOutOfRangeException>(() => MeshEdgeBevel.FindSharpEdges(cube, double.NaN));
            Assert.Throws<InvalidOperationException>(() => MeshEdgeBevel.FindSharpEdges(MakeOpenLSheet(), 30.0, skipBoundaryEdges: false));
        }

        [Fact]
        public void NearStraightBend_UnequalSetbacks_BridgesWithoutMiterCutFailure()
        {
            // 175-degree convex bend and 185-degree reflex bend on a planar top face with unequal setbacks:
            // the two rails are nearly parallel, so their intersection slides far along one edge with
            // opposite-sign rail projections (den0 * den1 < 0) and must bridge locally instead of refusing.
            double bend = 0.087; // ~2.5 deg per side -> 175 deg convex / 185 deg reflex at x = 0
            foreach (double yMid in new[] { bend, -bend }) {
                var poly = new[] {
                    new Vector2d(-2.0, -2.0),
                    new Vector2d(2.0, -2.0),
                    new Vector2d(2.0, 0.0),
                    new Vector2d(0.0, yMid),
                    new Vector2d(-2.0, 0.0)
                };
                DMesh3 prism = MakeExtrudedPolygonZ(poly, 0.0, 1.0);
                int eLeft = FindEdgeBetween(prism, new Vector3d(-2.0, 0.0, 1.0), new Vector3d(0.0, yMid, 1.0));
                int eRight = FindEdgeBetween(prism, new Vector3d(0.0, yMid, 1.0), new Vector3d(2.0, 0.0, 1.0));

                var bevel = new MeshEdgeBevel();
                var opts = new MeshEdgeBevelOptions {
                    Profile = BevelProfile.CircularArc,
                    Segments = 3,
                    MiterLimit = 4.0,
                    EdgeWidths = new Dictionary<int, double> { { eLeft, 0.03 }, { eRight, 0.18 } }
                };
                var res1 = bevel.Compute(prism, new[] { eLeft, eRight }, opts);
                Assert.True(res1.Status == MeshEdgeBevelStatus.Success,
                    $"yMid={yMid}: expected Success, got {res1.Status}: {res1.Reason} ({res1.NotCleanReason})");
                AssertCleanClosed(res1, prism);

                // Determinism & instance reuse.
                var res2 = bevel.Compute(prism, new[] { eLeft, eRight }, opts);
                Assert.Equal(res1.Status, res2.Status);
                AssertMeshesBitIdentical(res1.Mesh, res2.Mesh);
            }
        }

        [Fact]
        public void GeneralCornerPatch_HighValenceApexAndMixedSetbacks_SucceedsCleanly()
        {
            // Pentagonal pyramid: valence-5 apex with all lateral ridges + base loop beveled with CircularArc(3).
            // Exercises BuildGeneralCornerPatch on a non-planar high-valence corner with small corner triangles
            // and requires no locked-boundary splits.
            const int n = 5;
            DMesh3 pyr = new DMesh3();
            int apex = pyr.AppendVertex(new Vector3d(0.0, 0.0, 0.8));
            int baseCenter = pyr.AppendVertex(new Vector3d(0.0, 0.0, 0.0));
            var ring = new int[n];
            for (int i = 0; i < n; ++i) {
                double ang = 2.0 * Math.PI * i / n;
                ring[i] = pyr.AppendVertex(new Vector3d(Math.Cos(ang), Math.Sin(ang), 0.0));
            }
            for (int i = 0; i < n; ++i) {
                int j = (i + 1) % n;
                pyr.AppendTriangle(ring[i], ring[j], apex);
                pyr.AppendTriangle(ring[j], ring[i], baseCenter);
            }

            int[] sharp = MeshEdgeBevel.FindSharpEdges(pyr, 30.0);
            Assert.True(sharp.Length >= 2 * n);

            var bevel = new MeshEdgeBevel();
            var opts = new MeshEdgeBevelOptions {
                Width = 0.05,
                Profile = BevelProfile.CircularArc,
                Segments = 3,
                ClampOverlap = true
            };
            var res = bevel.Compute(pyr, sharp, opts);
            Assert.True(res.Status == MeshEdgeBevelStatus.Success || res.Status == MeshEdgeBevelStatus.SuccessClamped,
                $"Expected Success/SuccessClamped, got {res.Status}: {res.Reason} ({res.NotCleanReason})");
            AssertCleanClosed(res, pyr);
            Assert.True(res.FallbackPatchCount >= 1);

            // Determinism on reuse.
            var res2 = bevel.Compute(pyr, sharp, opts);
            Assert.Equal(res.Status, res2.Status);
            AssertMeshesBitIdentical(res.Mesh, res2.Mesh);
        }
    }
}
