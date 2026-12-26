using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Tests for experimental <see cref="PlanarFacePolygons"/>: extracting 2D <see cref="GeneralPolygon2d"/>
    /// regions (CCW outer boundaries and CW holes) from planar mesh faces such as <see cref="SolidPlaneCut"/> caps.
    /// Covers single face, face with holes, multi-island faces, nested island-in-hole, opposite face normal,
    /// arbitrary oblique planes, collinear simplification, Similarity.All() + exact 2^k scaling + UTM,
    /// invalid/non-planar/closed refusals, reuse, and determinism.
    /// </summary>
    public class PlanarFacePolygonsTests
    {
        static DMesh3 MakeBox(Vector3d min, Vector3d max, bool withGroups = true)
        {
            Vector3d center = 0.5 * (min + max);
            Vector3d ext = 0.5 * (max - min);
            DMesh3 m = new TrivialBox3Generator { Box = new Box3d(center, ext) }.Generate().MakeDMesh();
            if (withGroups && !m.HasTriangleGroups) {
                m.EnableTriangleGroups(1);
            } else if (!withGroups && m.HasTriangleGroups) {
                m.DiscardTriangleGroups();
            }
            return m;
        }

        static DMesh3 MakeHollowBox(double outerHalf, double innerHalf, double height)
        {
            DMesh3 outer = MakeBox(new Vector3d(-outerHalf, -outerHalf, 0), new Vector3d(outerHalf, outerHalf, height));
            DMesh3 inner = MakeBox(new Vector3d(-innerHalf, -innerHalf, -1.0), new Vector3d(innerHalf, innerHalf, height + 1.0));
            var b = new ExactMeshBoolean(outer, inner, ExactMeshBoolean.Operations.Difference);
            Assert.True(b.Compute(), b.Error);
            DMesh3 res = b.Result;
            res.EnableTriangleGroups(1);
            return res;
        }

        static DMesh3 CombineMeshes(params DMesh3[] parts)
        {
            var m = new DMesh3();
            m.EnableTriangleGroups(1);
            var editor = new MeshEditor(m);
            foreach (DMesh3 p in parts)
                editor.AppendMesh(p);
            return m;
        }

        static DMesh3 TransformMesh(DMesh3 src, Similarity sim)
        {
            var copy = new DMesh3(src);
            foreach (int vid in copy.VertexIndices())
                copy.SetVertex(vid, sim.Apply(copy.GetVertex(vid)));
            return copy;
        }

        static double SumTriAreas(DMesh3 m, IEnumerable<int> tids)
        {
            double sum = 0.0;
            foreach (int tid in tids)
                sum += m.GetTriArea(tid);
            return sum;
        }

        static List<int> GroupTris(DMesh3 m, int gid)
        {
            var list = new List<int>();
            foreach (int tid in m.TriangleIndices())
                if (m.GetTriangleGroup(tid) == gid)
                    list.Add(tid);
            return list;
        }

        [Fact]
        public void SimpleSolidPlaneCut_ExtractsExactRectangleByGroupAndByPlane()
        {
            DMesh3 box = MakeBox(new Vector3d(0, 0, 0), new Vector3d(10, 6, 8));
            Vector3d origin = new Vector3d(5, 3, 4);
            Vector3d normal = Vector3d.AxisZ;

            var cut = new SolidPlaneCut(box, origin, normal);
            Assert.True(cut.Compute(), cut.Error);
            Assert.True(cut.CutGroupID >= 0);

            // 1. By CutGroupID on Kept (cap normal == +Z)
            var keptPoly = new PlanarFacePolygons(cut.Kept, cut.CutGroupID, origin, normal);
            Assert.Equal(PlanarFacePolygonsStatus.Success, keptPoly.Compute());
            Assert.Equal("", keptPoly.Error);
            Assert.Single(keptPoly.Polygons);
            Assert.Empty(keptPoly.Polygons[0].Holes);
            Assert.False(keptPoly.Polygons[0].Outer.IsClockwise);
            Assert.Equal(60.0, keptPoly.TotalArea, 10);
            Assert.Equal(60.0, keptPoly.Polygons[0].Area, 10);

            // Every 2D vertex lifts back onto the 3D cut plane (z == 4)
            foreach (Vector2d v2 in keptPoly.Polygons[0].Outer.Vertices) {
                Vector3d p3 = keptPoly.PlaneFrame.FromFrameP(new Vector3d(v2.x, v2.y, 0.0));
                Assert.Equal(4.0, p3.z, 12);
                Assert.InRange(p3.x, -1e-12, 10.0 + 1e-12);
                Assert.InRange(p3.y, -1e-12, 6.0 + 1e-12);
            }

            // 2. On Removed (cap normal == -Z, opposite to PlaneNormal!) still yields positive CCW polygon
            var remPoly = new PlanarFacePolygons(cut.Removed, cut.CutGroupID, origin, normal);
            Assert.Equal(PlanarFacePolygonsStatus.Success, remPoly.Compute());
            Assert.Single(remPoly.Polygons);
            Assert.False(remPoly.Polygons[0].Outer.IsClockwise);
            Assert.Equal(60.0, remPoly.TotalArea, 10);

            // 3. Without triangle groups, via FindPlanarTriangles
            DMesh3 noGroups = MakeBox(new Vector3d(0, 0, 0), new Vector3d(10, 6, 8), withGroups: false);
            var cut2 = new SolidPlaneCut(noGroups, origin, normal);
            Assert.True(cut2.Compute(), cut2.Error);
            int[] found = PlanarFacePolygons.FindPlanarTriangles(cut2.Kept, origin, normal);
            Assert.NotEmpty(found);
            var byTris = new PlanarFacePolygons(cut2.Kept, found, origin, normal);
            Assert.Equal(PlanarFacePolygonsStatus.Success, byTris.Compute());
            Assert.Single(byTris.Polygons);
            Assert.Equal(60.0, byTris.TotalArea, 10);
        }

        [Fact]
        public void HollowSolidCut_ExtractsPolygonWithClockwiseHoleAndExactArea()
        {
            // Outer 20x20 (area 400), inner square hole 8x8 (area 64) -> net area 336
            DMesh3 hollow = MakeHollowBox(10.0, 4.0, 12.0);
            Vector3d origin = new Vector3d(0, 0, 6.0);
            Vector3d normal = Vector3d.AxisZ;

            var cut = new SolidPlaneCut(hollow, origin, normal);
            Assert.True(cut.Compute(), cut.Error);

            var op = new PlanarFacePolygons(cut.Kept, cut.CutGroupID, origin, normal);
            Assert.Equal(PlanarFacePolygonsStatus.Success, op.Compute());
            Assert.Equal("", op.Error);
            Assert.Single(op.Polygons);

            GeneralPolygon2d gp = op.Polygons[0];
            Assert.False(gp.Outer.IsClockwise);
            Assert.Single(gp.Holes);
            Assert.True(gp.Holes[0].IsClockwise);
            Assert.Equal(400.0, gp.Outer.SignedArea, 8);
            Assert.Equal(-64.0, gp.Holes[0].SignedArea, 8);
            Assert.Equal(336.0, gp.Area, 8);
            Assert.Equal(336.0, op.TotalArea, 8);

            // Point classification: center (0,0) is in hole, (7,0) is in wall, (15,0) is outside
            Assert.False(gp.Contains(new Vector2d(0.0, 0.0)));
            Assert.True(gp.Contains(new Vector2d(7.0, 0.0)));
            Assert.False(gp.Contains(new Vector2d(15.0, 0.0)));
        }

        [Fact]
        public void MultiIslandAndNestedIslandInHole_ExtractAllRegionsWithExactTotalArea()
        {
            // Concentric: outer hollow square 20x20 with 12x12 hole (area 400 - 144 = 256)
            // + inner solid island 4x4 inside the hole (area 16)
            // + separate side bar 6x8 at x in [15, 21], y in [-4, 4] (area 48)
            // Total cross-section area = 256 + 16 + 48 = 320
            DMesh3 outerRing = MakeHollowBox(10.0, 6.0, 10.0);
            DMesh3 innerIsland = MakeBox(new Vector3d(-2, -2, 0), new Vector3d(2, 2, 10));
            DMesh3 sideBar = MakeBox(new Vector3d(15, -4, 0), new Vector3d(21, 4, 10));
            DMesh3 combined = CombineMeshes(outerRing, innerIsland, sideBar);

            Vector3d origin = new Vector3d(0, 0, 5.0);
            Vector3d normal = Vector3d.AxisZ;
            var cut = new SolidPlaneCut(combined, origin, normal);
            Assert.True(cut.Compute(), cut.Error);

            var op = new PlanarFacePolygons(cut.Kept, cut.CutGroupID, origin, normal);
            Assert.Equal(PlanarFacePolygonsStatus.Success, op.Compute());
            Assert.Equal(3, op.Polygons.Count);

            // Sorted by descending outer area: 400 (ring, 1 hole), 48 (side bar, 0 holes), 16 (inner island, 0 holes)
            Assert.Single(op.Polygons[0].Holes);
            Assert.Equal(256.0, op.Polygons[0].Area, 8);
            Assert.Empty(op.Polygons[1].Holes);
            Assert.Equal(48.0, op.Polygons[1].Area, 8);
            Assert.Empty(op.Polygons[2].Holes);
            Assert.Equal(16.0, op.Polygons[2].Area, 8);
            Assert.Equal(320.0, op.TotalArea, 8);

            // Verify match against exact 3D triangle area sum
            double triArea = SumTriAreas(cut.Kept, GroupTris(cut.Kept, cut.CutGroupID));
            Assert.Equal(triArea, op.TotalArea, 8);
        }

        [Fact]
        public void ObliquePlaneExplicitTangentAndCollinearSimplify_PreserveGeometry()
        {
            DMesh3 box = MakeBox(new Vector3d(-4, -4, -4), new Vector3d(4, 4, 4));
            Vector3d origin = new Vector3d(0, 0, 0);
            Vector3d normal = new Vector3d(1, 1, 1).Normalized;
            Vector3d tangentU = new Vector3d(1, -1, 0).Normalized;

            var cut = new SolidPlaneCut(box, origin, normal);
            Assert.True(cut.Compute(), cut.Error);
            double expectedArea = SumTriAreas(cut.Kept, GroupTris(cut.Kept, cut.CutGroupID));

            var raw = new PlanarFacePolygons(cut.Kept, cut.CutGroupID, origin, normal) {
                TangentU = tangentU,
                SimplifyCollinear = false
            };
            Assert.Equal(PlanarFacePolygonsStatus.Success, raw.Compute());
            Assert.Single(raw.Polygons);
            Assert.Equal(expectedArea, raw.TotalArea, 8);
            Assert.True(raw.PlaneFrame.X.EpsilonEqual(tangentU, 1e-12));
            Assert.True(raw.PlaneFrame.Z.EpsilonEqual(normal, 1e-12));

            var simplified = new PlanarFacePolygons(cut.Kept, cut.CutGroupID, origin, normal) {
                TangentU = tangentU,
                SimplifyCollinear = true
            };
            Assert.Equal(PlanarFacePolygonsStatus.Success, simplified.Compute());
            Assert.Single(simplified.Polygons);
            // Regular hexagon slice of a cube through (0,0,0) with normal (1,1,1) has exactly 6 corners!
            Assert.Equal(6, simplified.Polygons[0].Outer.VertexCount);
            Assert.Equal(expectedArea, simplified.TotalArea, 8);
        }

        [Fact]
        public void SimilarityInvariance_AllFramesUtmAndExactPowerOfTwoScaling()
        {
            DMesh3 hollow = MakeHollowBox(10.0, 4.0, 12.0);
            Vector3d baseOrigin = new Vector3d(0, 0, 6.0);
            Vector3d baseNormal = Vector3d.AxisZ;
            Vector3d baseU = Vector3d.AxisX;

            var baseCut = new SolidPlaneCut(hollow, baseOrigin, baseNormal);
            Assert.True(baseCut.Compute(), baseCut.Error);
            DMesh3 baseCapMesh = baseCut.Kept;
            int capGroup = baseCut.CutGroupID;

            var refOp = new PlanarFacePolygons(baseCapMesh, capGroup, baseOrigin, baseNormal) { TangentU = baseU };
            Assert.Equal(PlanarFacePolygonsStatus.Success, refOp.Compute());

            foreach (Similarity sim in Similarity.All()) {
                DMesh3 transformed = TransformMesh(baseCapMesh, sim);
                Vector3d o = sim.Apply(baseOrigin);
                Vector3d n = sim.ApplyDirection(baseNormal);
                Vector3d u = sim.ApplyDirection(baseU);

                var op = new PlanarFacePolygons(transformed, capGroup, o, n) { TangentU = u };
                Assert.Equal(PlanarFacePolygonsStatus.Success, op.Compute());
                Assert.Single(op.Polygons);
                Assert.Single(op.Polygons[0].Holes);

                double areaUnscaled = op.TotalArea / (sim.Scale * sim.Scale);
                if (sim.IsExact) {
                    Assert.Equal(refOp.Polygons[0].Outer.VertexCount, op.Polygons[0].Outer.VertexCount);
                    Assert.Equal(refOp.Polygons[0].Holes[0].VertexCount, op.Polygons[0].Holes[0].VertexCount);
                    for (int i = 0; i < refOp.Polygons[0].Outer.VertexCount; ++i)
                        Assert.Equal(refOp.Polygons[0].Outer[i] * sim.Scale, op.Polygons[0].Outer[i]);
                    for (int i = 0; i < refOp.Polygons[0].Holes[0].VertexCount; ++i)
                        Assert.Equal(refOp.Polygons[0].Holes[0][i] * sim.Scale, op.Polygons[0].Holes[0][i]);
                } else {
                    double tol = 1e-6 * refOp.TotalArea + 1e-4 * sim.Resolution(20.0) * 20.0;
                    Assert.True(Math.Abs(areaUnscaled - refOp.TotalArea) <= Math.Max(1e-5, tol),
                        $"{sim.Name}: area={areaUnscaled} vs ref={refOp.TotalArea}");
                }
            }
        }

        [Fact]
        public void InvalidNonPlanarClosedAndEmptyInputs_RefuseCleanlyAndReuseResetsState()
        {
            DMesh3 box = MakeBox(new Vector3d(0, 0, 0), new Vector3d(10, 6, 8));

            // 1. Null mesh
            var sNull = new PlanarFacePolygons(null, new[] { 0 }, Vector3d.Zero, Vector3d.AxisZ);
            Assert.Equal(PlanarFacePolygonsStatus.InvalidInput, sNull.Compute());
            Assert.False(string.IsNullOrWhiteSpace(sNull.Error));

            // 2. Zero normal
            var sZeroN = new PlanarFacePolygons(box, new[] { 0 }, Vector3d.Zero, Vector3d.Zero);
            Assert.Equal(PlanarFacePolygonsStatus.InvalidInput, sZeroN.Compute());
            Assert.False(string.IsNullOrWhiteSpace(sZeroN.Error));

            // 3. Invalid triangle ID
            var sBadTid = new PlanarFacePolygons(box, new[] { 99999 }, Vector3d.Zero, Vector3d.AxisZ);
            Assert.Equal(PlanarFacePolygonsStatus.InvalidInput, sBadTid.Compute());
            Assert.False(string.IsNullOrWhiteSpace(sBadTid.Error));

            // 4. Empty triangle selection
            var sEmpty = new PlanarFacePolygons(box, Array.Empty<int>(), Vector3d.Zero, Vector3d.AxisZ);
            Assert.Equal(PlanarFacePolygonsStatus.Empty, sEmpty.Compute());
            Assert.Empty(sEmpty.Polygons);

            // 5. Non-planar subset (all triangles of a 3D box!)
            var sNonPlanar = new PlanarFacePolygons(box, box.TriangleIndices().ToArray(), Vector3d.Zero, Vector3d.AxisZ);
            Assert.Equal(PlanarFacePolygonsStatus.NotPlanar, sNonPlanar.Compute());
            Assert.False(string.IsNullOrWhiteSpace(sNonPlanar.Error));

            // 6. Closed 3D box with planarity check disabled has no boundary loops -> NonManifoldBoundary
            var sClosed = new PlanarFacePolygons(box, box.TriangleIndices().ToArray(), Vector3d.Zero, Vector3d.AxisZ) {
                ValidatePlanarity = false
            };
            Assert.Equal(PlanarFacePolygonsStatus.NonManifoldBoundary, sClosed.Compute());
            Assert.False(string.IsNullOrWhiteSpace(sClosed.Error));

            // 7. Reuse after failure on a valid planar face resets Error and matches a fresh instance bit-for-bit
            int[] topTris = PlanarFacePolygons.FindPlanarTriangles(box, new Vector3d(0, 0, 8), Vector3d.AxisZ);
            sNonPlanar.TriangleIds = topTris;
            sNonPlanar.PlaneOrigin = new Vector3d(0, 0, 8);
            Assert.Equal(PlanarFacePolygonsStatus.Success, sNonPlanar.Compute());
            Assert.Equal("", sNonPlanar.Error);

            var fresh = new PlanarFacePolygons(box, topTris, new Vector3d(0, 0, 8), Vector3d.AxisZ);
            Assert.Equal(PlanarFacePolygonsStatus.Success, fresh.Compute());
            Assert.Equal(fresh.TotalArea, sNonPlanar.TotalArea);
            Assert.Equal(fresh.Polygons[0].Outer.VertexCount, sNonPlanar.Polygons[0].Outer.VertexCount);
            for (int i = 0; i < fresh.Polygons[0].Outer.VertexCount; ++i)
                Assert.Equal(fresh.Polygons[0].Outer[i], sNonPlanar.Polygons[0].Outer[i]);
        }

        static bool SegmentsProperlyCross(Vector2d a, Vector2d b, Vector2d c, Vector2d d)
        {
            int o1 = ExactPredicates.Orient2d(a, b, c);
            int o2 = ExactPredicates.Orient2d(a, b, d);
            int o3 = ExactPredicates.Orient2d(c, d, a);
            int o4 = ExactPredicates.Orient2d(c, d, b);
            return ((o1 > 0 && o2 < 0) || (o1 < 0 && o2 > 0)) &&
                   ((o3 > 0 && o4 < 0) || (o3 < 0 && o4 > 0));
        }

        static bool RingsProperlyCross(Polygon2d p, Polygon2d q)
        {
            int pn = p.VertexCount, qn = q.VertexCount;
            for (int i = 0; i < pn; ++i) {
                Vector2d a = p[i], b = p[(i + 1) % pn];
                for (int j = 0; j < qn; ++j) {
                    Vector2d c = q[j], d = q[(j + 1) % qn];
                    if (SegmentsProperlyCross(a, b, c, d))
                        return true;
                }
            }
            return false;
        }

        [Fact]
        public void SimplifyCollinear_HoleCornerTouchingSideMidpointOnTurnedPlane_PreservesSharedVertexAndAvoidsCrossings()
        {
            // Build a 4x4 grid on an oblique turned plane (tilted & shifted so projection has realistic rounding).
            // Remove a diamond hole with corners (2,0), (3,1), (2,2), (1,1): its bottom corner (2,0) lies
            // directly on the midpoint of the straight bottom edge (0,0)-(1,0)-(2,0)-(3,0)-(4,0) of the outer ring.
            Quaterniond rot = Quaterniond.AxisAngleD(new Vector3d(1.0, 2.0, 3.0).Normalized, 37.0);
            Vector3d origin = new Vector3d(350123.5, 5650456.25, 117.75);
            Vector3d u3 = rot * Vector3d.AxisX;
            Vector3d v3 = rot * Vector3d.AxisY;
            Vector3d n3 = rot * Vector3d.AxisZ;

            var mesh = new DMesh3();
            int[,] vid = new int[5, 5];
            for (int iy = 0; iy <= 4; ++iy) {
                for (int ix = 0; ix <= 4; ++ix) {
                    Vector3d p = origin + ix * u3 + iy * v3;
                    vid[ix, iy] = mesh.AppendVertex(p);
                }
            }

            // Triangulate each unit cell so the diamond (2,0)-(3,1)-(2,2)-(1,1) is made of 4 clean half-cell triangles
            // and omit those 4 triangles to form the hole touching the outer side midpoint (2,0).
            for (int iy = 0; iy < 4; ++iy) {
                for (int ix = 0; ix < 4; ++ix) {
                    int v00 = vid[ix, iy];
                    int v10 = vid[ix + 1, iy];
                    int v11 = vid[ix + 1, iy + 1];
                    int v01 = vid[ix, iy + 1];

                    if (ix == 1 && iy == 0) {
                        // Diagonal v01=(1,1) to v10=(2,0): lower-left stays, upper-right is in the diamond hole
                        mesh.AppendTriangle(v00, v10, v01);
                    } else if (ix == 2 && iy == 0) {
                        // Diagonal v00=(2,0) to v11=(3,1): lower-right stays, upper-left is in the diamond hole
                        mesh.AppendTriangle(v00, v10, v11);
                    } else if (ix == 2 && iy == 1) {
                        // Diagonal v01=(2,2) to v10=(3,1): upper-right stays, lower-left is in the diamond hole
                        mesh.AppendTriangle(v10, v11, v01);
                    } else if (ix == 1 && iy == 1) {
                        // Diagonal v00=(1,1) to v11=(2,2): upper-left stays, lower-right is in the diamond hole
                        mesh.AppendTriangle(v00, v11, v01);
                    } else {
                        mesh.AppendTriangle(v00, v10, v11);
                        mesh.AppendTriangle(v00, v11, v01);
                    }
                }
            }

            int[] allTris = mesh.TriangleIndices().ToArray();
            double expectedArea = SumTriAreas(mesh, allTris); // 16 - 2 = 14

            var op = new PlanarFacePolygons(mesh, allTris, origin, n3) {
                SimplifyCollinear = true
            };
            Assert.Equal(PlanarFacePolygonsStatus.Success, op.Compute());
            Assert.Single(op.Polygons);
            GeneralPolygon2d gp = op.Polygons[0];
            Assert.Single(gp.Holes);
            Assert.Equal(expectedArea, gp.Area, 8);

            // Outer ring must keep all 4 square corners plus the shared touch vertex (2,0) -> exactly 5 vertices
            // (all other collinear grid points on the 4 sides are still removed).
            Assert.Equal(5, gp.Outer.VertexCount);
            Assert.Equal(4, gp.Holes[0].VertexCount);

            // The shared vertex must appear with bit-identical 2D coordinates in both outer and hole rings.
            Vector3d touchD = mesh.GetVertex(vid[2, 0]) - origin;
            var expectedTouch2d = new Vector2d(touchD.Dot(op.PlaneFrame.X), touchD.Dot(op.PlaneFrame.Y));
            Vector2d sharedOuter = gp.Outer.Vertices.Single(p => p.Distance(expectedTouch2d) < 1e-12);
            Assert.Contains(sharedOuter, gp.Holes[0].Vertices);

            // Neither ring may properly cross the other.
            Assert.False(RingsProperlyCross(gp.Outer, gp.Holes[0]));
        }

        [Fact]
        public void FoldedPlanarAnnulus_LoopOutsideOuterRing_RefusedAsNonManifoldBoundary()
        {
            // Planar (z = 0) edge-connected manifold annulus whose "inner" ring is folded outside the outer square:
            // outer loop [0,10]x[0,10] (area 100), secondary loop [12,18]x[2,8] (area 36, strictly outside!).
            var mesh = new DMesh3();
            int o0 = mesh.AppendVertex(new Vector3d(0, 0, 0));
            int o1 = mesh.AppendVertex(new Vector3d(10, 0, 0));
            int o2 = mesh.AppendVertex(new Vector3d(10, 10, 0));
            int o3 = mesh.AppendVertex(new Vector3d(0, 10, 0));

            int i0 = mesh.AppendVertex(new Vector3d(12, 2, 0));
            int i1 = mesh.AppendVertex(new Vector3d(18, 2, 0));
            int i2 = mesh.AppendVertex(new Vector3d(18, 8, 0));
            int i3 = mesh.AppendVertex(new Vector3d(12, 8, 0));

            int[] outerV = { o0, o1, o2, o3 };
            int[] innerV = { i0, i1, i2, i3 };
            for (int k = 0; k < 4; ++k) {
                int kn = (k + 1) % 4;
                mesh.AppendTriangle(outerV[k], outerV[kn], innerV[kn]);
                mesh.AppendTriangle(outerV[k], innerV[kn], innerV[k]);
            }

            var op = new PlanarFacePolygons(mesh, mesh.TriangleIndices().ToArray(), Vector3d.Zero, Vector3d.AxisZ);
            Assert.Equal(PlanarFacePolygonsStatus.NonManifoldBoundary, op.Compute());
            Assert.False(string.IsNullOrWhiteSpace(op.Error));
        }
    }
}
