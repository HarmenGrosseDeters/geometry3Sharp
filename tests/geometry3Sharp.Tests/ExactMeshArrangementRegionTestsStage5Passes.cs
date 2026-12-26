using System;
using System.Collections.Generic;
using System.Linq;
using System.Security.Cryptography;
using g3;
using gs;
using Xunit;
using Ops = g3.ExactMeshBoolean.Operations;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Stage 5 (4B-1) Commit 3 (docs/internal/design/COPLANAR_REGION_CLIPPING.md section 10.6):
    /// Passes 2A-2C exact 2D coplanar arrangement + coplanar_stack 2D point location (all sources on active planes).
    /// Covers every mandatory #2052 review / re-check regression case (B1-B4, N-B5, same-mesh touch_only rim strip,
    /// CoplanarBoxFilter with empty T.Coplanar, N-S3 owner carriers, S4/N-S6 Partition/Stacks/VolumeGradient,
    /// N-S7 PreserveTriangleGroups &amp; welded sides with PreDecideCoplanar true/false, flipped-neighbour seam,
    /// S5 N-ary cull, Case R Cylinder(16)+0.25, N4 provenance independence, and all existing RegionClipping cases).
    /// </summary>
    public class ExactMeshArrangementRegionTestsStage5Passes
    {
        static string MeshHash(DMesh3 mesh)
        {
            if (mesh == null)
                return "null";
            using (var sha = SHA256.Create()) {
                var buf = new List<byte>(mesh.VertexCount * 24 + mesh.TriangleCount * 12 + 16);
                void PutInt(int v)
                {
                    buf.Add((byte)v); buf.Add((byte)(v >> 8)); buf.Add((byte)(v >> 16)); buf.Add((byte)(v >> 24));
                }
                void PutDouble(double d)
                {
                    long bits = BitConverter.DoubleToInt64Bits(d);
                    for (int s = 0; s < 64; s += 8)
                        buf.Add((byte)(bits >> s));
                }
                PutInt(mesh.VertexCount);
                PutInt(mesh.TriangleCount);
                foreach (int vid in mesh.VertexIndices()) {
                    PutInt(vid);
                    Vector3d p = mesh.GetVertex(vid);
                    PutDouble(p.x); PutDouble(p.y); PutDouble(p.z);
                }
                foreach (int tid in mesh.TriangleIndices()) {
                    PutInt(tid);
                    Index3i t = mesh.GetTriangle(tid);
                    PutInt(t.a); PutInt(t.b); PutInt(t.c);
                }
                byte[] hash = sha.ComputeHash(buf.ToArray());
                return BitConverter.ToString(hash).Replace("-", "");
            }
        }

        static string ComplexHash(NTMesh3 mesh)
        {
            if (mesh == null)
                return "null";
            using (var sha = SHA256.Create()) {
                var buf = new List<byte>(mesh.VertexCount * 24 + mesh.TriangleCount * 12 + 16);
                void PutInt(int v)
                {
                    buf.Add((byte)v); buf.Add((byte)(v >> 8)); buf.Add((byte)(v >> 16)); buf.Add((byte)(v >> 24));
                }
                void PutDouble(double d)
                {
                    long bits = BitConverter.DoubleToInt64Bits(d);
                    for (int s = 0; s < 64; s += 8)
                        buf.Add((byte)(bits >> s));
                }
                PutInt(mesh.VertexCount);
                PutInt(mesh.TriangleCount);
                foreach (int vid in mesh.VertexIndices()) {
                    PutInt(vid);
                    Vector3d p = mesh.GetVertex(vid);
                    PutDouble(p.x); PutDouble(p.y); PutDouble(p.z);
                }
                foreach (int tid in mesh.TriangleIndices()) {
                    PutInt(tid);
                    Index3i t = mesh.GetTriangle(tid);
                    PutInt(t.a); PutInt(t.b); PutInt(t.c);
                }
                byte[] hash = sha.ComputeHash(buf.ToArray());
                return BitConverter.ToString(hash).Replace("-", "");
            }
        }

        static DMesh3 Box(double x0, double y0, double z0, double x1, double y1, double z1)
        {
            return new TrivialBox3Generator() {
                Box = new Box3d(new AxisAlignedBox3d(new Vector3d(x0, y0, z0), new Vector3d(x1, y1, z1)))
            }.Generate().MakeDMesh();
        }

        static DMesh3 FineBox(double x0, double y0, double z0, double x1, double y1, double z1, int n)
        {
            return new GridBox3Generator() {
                Box = new Box3d(
                    new Vector3d((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2),
                    new Vector3d((x1 - x0) / 2, (y1 - y0) / 2, (z1 - z0) / 2)),
                EdgeVertices = n
            }.Generate().MakeDMesh();
        }

        static DMesh3 Appended(DMesh3 a, DMesh3 b)
        {
            var r = new DMesh3(a);
            new MeshEditor(r).AppendMesh(b);
            return r;
        }

        static DMesh3 Spiral()
        {
            var m = new DMesh3();
            double[] cx = { 1, 0, -1, 0, 1, 0 }, cy = { 0, 1, 0, -1, 0, 1 };
            int[] pb = new int[6], pt = new int[6], qb = new int[6], qt = new int[6];
            for (int j = 0; j < 6; ++j) {
                pb[j] = m.AppendVertex(new Vector3d(cx[j], cy[j], 0)); pt[j] = m.AppendVertex(new Vector3d(cx[j], cy[j], 1));
                qb[j] = m.AppendVertex(new Vector3d(2 * cx[j], 2 * cy[j], 0)); qt[j] = m.AppendVertex(new Vector3d(2 * cx[j], 2 * cy[j], 1));
            }
            void Quad(int a, int b, int c, int d) { m.AppendTriangle(a, b, c); m.AppendTriangle(a, c, d); }
            for (int j = 0; j < 5; ++j) {
                Quad(pt[j], qt[j], qt[j + 1], pt[j + 1]);
                Quad(pb[j], pb[j + 1], qb[j + 1], qb[j]);
                Quad(qb[j], qb[j + 1], qt[j + 1], qt[j]);
                Quad(pb[j], pt[j], pt[j + 1], pb[j + 1]);
            }
            Quad(pb[0], qb[0], qt[0], pt[0]);
            Quad(pb[5], pt[5], qt[5], qb[5]);
            return m;
        }

        static DMesh3 ZCappedCylinder(int n, double r, double z0, double z1)
        {
            var m = new DMesh3();
            int cBot = m.AppendVertex(new Vector3d(0, 0, z0));
            int cTop = m.AppendVertex(new Vector3d(0, 0, z1));
            var bot = new int[n];
            var top = new int[n];
            for (int i = 0; i < n; ++i) {
                double ang = 2.0 * Math.PI * i / n;
                double x = r * Math.Cos(ang);
                double y = r * Math.Sin(ang);
                bot[i] = m.AppendVertex(new Vector3d(x, y, z0));
                top[i] = m.AppendVertex(new Vector3d(x, y, z1));
            }
            for (int i = 0; i < n; ++i) {
                int j = (i + 1) % n;
                m.AppendTriangle(cBot, bot[j], bot[i]);
                m.AppendTriangle(cTop, top[i], top[j]);
                m.AppendTriangle(bot[i], bot[j], top[j]);
                m.AppendTriangle(bot[i], top[j], top[i]);
            }
            return m;
        }

        static DMesh3 ExtrudedPolygon(IReadOnlyList<Vector2d> poly, double z0, double z1)
        {
            int n = poly.Count;
            var m = new DMesh3();
            var bot = new int[n];
            var top = new int[n];
            for (int i = 0; i < n; ++i) {
                bot[i] = m.AppendVertex(new Vector3d(poly[i].x, poly[i].y, z0));
                top[i] = m.AppendVertex(new Vector3d(poly[i].x, poly[i].y, z1));
            }
            for (int i = 1; i + 1 < n; ++i) {
                m.AppendTriangle(bot[0], bot[i + 1], bot[i]);
                m.AppendTriangle(top[0], top[i], top[i + 1]);
            }
            for (int i = 0; i < n; ++i) {
                int j = (i + 1) % n;
                m.AppendTriangle(bot[i], bot[j], top[j]);
                m.AppendTriangle(bot[i], top[j], top[i]);
            }
            return m;
        }

        static ExactMeshBoolean AssertBitIdentical(
            List<DMesh3> meshes,
            Ops op,
            bool expectActive = true,
            bool allowOpen = false,
            bool checkClean = true,
            bool checkStacks = false,
            Action<ExactMeshBoolean> configure = null,
            string label = "")
        {
            var leg = new ExactMeshBoolean(meshes, op) {
                AllowOpenMeshes = allowOpen,
                ArrangementLinearCoplanarPairs = false,
                RecordStacks = checkStacks
            };
            var lin = new ExactMeshBoolean(meshes, op) {
                AllowOpenMeshes = allowOpen,
                ArrangementLinearCoplanarPairs = true, ArrangementLinearProxyCostRatio = 0,
                RecordStacks = checkStacks
            };
            configure?.Invoke(leg);
            configure?.Invoke(lin);

            bool okLeg = leg.Compute();
            bool okLin = lin.Compute();
            Assert.Equal(okLeg, okLin);
            Assert.Equal(leg.Status, lin.Status);
            Assert.Equal(leg.SelfIntersectingPairs, lin.SelfIntersectingPairs);
            Assert.Equal(leg.RoundingClean, lin.RoundingClean);
            Assert.True(lin.IntersectingPairs >= 0, $"{label}: IntersectingPairs negative ({lin.IntersectingPairs})");
            Assert.True(lin.IntersectingPairs <= leg.IntersectingPairs,
                $"{label}: linear IntersectingPairs={lin.IntersectingPairs} > legacy={leg.IntersectingPairs}");
            Assert.Equal(MeshHash(leg.Result), MeshHash(lin.Result));
            if (expectActive && lin.Arrangement != null)
                Assert.True(lin.Arrangement.HasActiveCoplanarPlanes, $"{label}: expected active Stage 5 coplanar plane");

            if (okLin && lin.Result != null && !allowOpen && lin.Result.TriangleCount > 0) {
                string reasonLeg = MeshRobustRepair.NotCleanReason(leg.Result) ?? "";
                string reasonLin = MeshRobustRepair.NotCleanReason(lin.Result) ?? "";
                Assert.Equal(reasonLeg, reasonLin);
                if (checkClean)
                    Assert.Equal("", reasonLin);
            }

            if (checkStacks && leg.StacksPerPiece != null) {
                Assert.NotNull(lin.StacksPerPiece);
                Assert.Equal(leg.StacksPerPiece.Length, lin.StacksPerPiece.Length);
                for (int i = 0; i < leg.StacksPerPiece.Length; ++i) {
                    List<int> ls = leg.StacksPerPiece[i];
                    List<int> rs = lin.StacksPerPiece[i];
                    if (ls == null) {
                        Assert.Null(rs);
                    } else {
                        Assert.NotNull(rs);
                        Assert.Equal(ls, rs);
                    }
                }
            }

            return lin;
        }

        [Fact]
        public void B1_SpiralWithSmallBoxOnMiddleOfTopFace_WholePlaneFallback_BitIdentical()
        {
            // B1: Spiral() self-overlaps in quadrant (+x,+y) so planeEmbedded[0, z=1] == false;
            // a certified FineBox rests on the middle of Spiral()'s top face far from the self-overlap
            // (so planeEmbedded[1, z=1] == true and z=1 is an active Stage 5 coplanar plane!).
            DMesh3 spiral = Spiral();
            DMesh3 midBox = FineBox(-1.75, 0.25, 0.5, -1.25, 0.75, 1.0, 4);
            var inputs = new List<DMesh3> { spiral, midBox };

            foreach (Ops op in new[] { Ops.Union, Ops.Intersection, Ops.Difference }) {
                AssertBitIdentical(inputs, op, expectActive: true, checkClean: false, checkStacks: true, label: $"B1 mid {op}");
            }

            // Also cover the review case where the box overlaps the self-overlapping region too.
            var overlapInputs = new List<DMesh3> { spiral, FineBox(-1.5, -0.5, 0.5, 0.5, 1.5, 1.0, 4) };
            foreach (Ops op in new[] { Ops.Union, Ops.Intersection, Ops.Difference }) {
                AssertBitIdentical(overlapInputs, op, expectActive: true, checkClean: false, checkStacks: true, label: $"B1 overlap {op}");
            }
        }

        [Fact]
        public void B2_FanCappedCylinderPlusTwoTriangleBox_SmallComponentKeepsFlatEdge()
        {
            // B2: fan-capped cylinder (K=16 >= K_min on z=1) + box with a 2-triangle coplanar top face (|R| = 2 < K_min).
            // Step 4 certifies ALL component sizes >= 1 on candidate plane z=1 so the 2-triangle face keeps its diagonal flat.
            DMesh3 cyl = ZCappedCylinder(16, 1.0, 0.0, 1.0);
            DMesh3 smallBox = Box(-0.4, -0.4, 0.5, 0.4, 0.4, 1.0);
            var inputs = new List<DMesh3> { cyl, smallBox };

            var arrLeg = new ExactMeshArrangement(inputs) { SelfIntersections = true, RegionClipping = true, LinearCoplanarPairs = false };
            var arrLin = new ExactMeshArrangement(inputs) { SelfIntersections = true, RegionClipping = true, LinearCoplanarPairs = true, LinearProxyCostRatio = 0 };
            arrLeg.Compute();
            arrLin.Compute();
            Assert.True(arrLin.HasActiveCoplanarPlanes);
            Assert.Equal(arrLeg.Output.Count, arrLin.Output.Count);

            foreach (Ops op in new[] { Ops.Union, Ops.Intersection, Ops.Difference }) {
                AssertBitIdentical(inputs, op, expectActive: true, checkStacks: true, label: $"B2 {op}");
            }
        }

        [Fact]
        public void B3_BoundaryVertexOnFlatSpoke_OneHalfPlane_AndNonCoplanarCutEndingOnFlatSpoke()
        {
            // ZCappedCylinder(16, r=1, z=0..1) has top cap on z=1 with center (0,0,1) and spoke along +x axis y=0 from (0,0,1) to (1,0,1).
            DMesh3 cyl = ZCappedCylinder(16, 1.0, 0.0, 1.0);

            // (a) Coplanar prism whose boundary vertex (0.5, 0, 1) lies strictly inside the flat spoke (0,0)-(1,0),
            // with BOTH incident boundary edges entering strictly into the y > 0 half-plane.
            DMesh3 wedgeOneSide = ExtrudedPolygon(new[] {
                new Vector2d(0.5, 0.0),
                new Vector2d(0.85, 0.35),
                new Vector2d(0.15, 0.35)
            }, 0.5, 1.0);
            var oneSideInputs = new List<DMesh3> { cyl, wedgeOneSide };
            foreach (Ops op in new[] { Ops.Union, Ops.Intersection, Ops.Difference }) {
                AssertBitIdentical(oneSideInputs, op, expectActive: true, checkStacks: true, label: $"B3 one-half-plane {op}");
            }

            // (b) Non-coplanar tilted prism whose vertical edge terminates at (0.5, 0, 1) on the flat spoke,
            // together with a third coplanar layer covering (0.5, 0, 1).
            DMesh3 cutter = ExtrudedPolygon(new[] {
                new Vector2d(0.5, 0.0),
                new Vector2d(0.85, 0.35),
                new Vector2d(0.15, 0.35)
            }, 0.5, 1.5);
            DMesh3 topPlate = FineBox(-0.8, -0.8, 1.0, 0.8, 0.8, 1.5, 4);
            var nonCoplanarInputs = new List<DMesh3> { cyl, cutter, topPlate };
            foreach (Ops op in new[] { Ops.Union, Ops.Difference }) {
                AssertBitIdentical(nonCoplanarInputs, op, expectActive: true, checkStacks: true, label: $"B3 non-coplanar end-on-spoke {op}");
            }
        }

        [Fact]
        public void B4_SelfIntersectingMeshPiercingOwnEmbeddedRegionUnderMeshA_BitIdentical()
        {
            // B4: Mesh C has a certified 3x3 embedded grid on z=0 PLUS a same-mesh non-coplanar fin piercing C's own
            // flat interior edges on z=0; Mesh A is a certified coplanar box resting on z=0 over the self-cut.
            var meshC = FineBox(0, 0, -1, 3, 3, 0, 4);
            // Add a closed self-intersecting spike inside mesh C that pierces C's top face z=0 across flat grid edges.
            DMesh3 spike = Box(0.5, 1.25, -0.5, 2.5, 1.75, 0.5);
            DMesh3 selfC = Appended(meshC, spike);
            DMesh3 meshA = FineBox(-0.5, -0.5, 0, 3.5, 3.5, 1, 4);

            var inputs = new List<DMesh3> { selfC, meshA };
            var arrLeg = new ExactMeshArrangement(inputs) { SelfIntersections = true, RegionClipping = true, LinearCoplanarPairs = false };
            var arrLin = new ExactMeshArrangement(inputs) { SelfIntersections = true, RegionClipping = true, LinearCoplanarPairs = true, LinearProxyCostRatio = 0 };
            arrLeg.Compute();
            arrLin.Compute();

            Assert.True(arrLin.HasActiveCoplanarPlanes);
            Assert.True(arrLeg.SelfIntersectingPairs > 0);
            Assert.Equal(arrLeg.SelfIntersectingPairs, arrLin.SelfIntersectingPairs);
            Assert.Equal(arrLeg.Output.Count, arrLin.Output.Count);

            foreach (Ops op in new[] { Ops.Union, Ops.Intersection, Ops.Difference }) {
                AssertBitIdentical(inputs, op, expectActive: true, checkStacks: true, label: $"B4 {op}");
            }
        }

        [Fact]
        public void NB5_ActiveCoplanarPlane_NonEmbeddedBridge_ExactRegionOf()
        {
            // Certified triangular cap on z=0 (4 triangles >= K_min covering x>=0, y>=0, x+y<=2).
            var cap = new DMesh3();
            int v00 = cap.AppendVertex(new Vector3d(0, 0, 0));
            int v10 = cap.AppendVertex(new Vector3d(1, 0, 0));
            int v20 = cap.AppendVertex(new Vector3d(2, 0, 0));
            int v01 = cap.AppendVertex(new Vector3d(0, 1, 0));
            int v11 = cap.AppendVertex(new Vector3d(1, 1, 0));
            int v02 = cap.AppendVertex(new Vector3d(0, 2, 0));
            cap.AppendTriangle(v00, v10, v01);
            cap.AppendTriangle(v10, v11, v01);
            cap.AppendTriangle(v10, v20, v11);
            cap.AppendTriangle(v01, v11, v02);

            // Non-embedded mesh B on z=0 (two overlapping triangles far away force E1 failure on (B, z=0)):
            //   - U_bridge lies strictly in x + y >= 2.25 (disjoint from cap), yet its AABB [1.5,1.75]x[0.75,1.0]
            //     overlaps cap triangle (v10,v20,v11) with !separated (coplanar);
            //   - U_hit shares a flat edge with U_bridge and enters cap.
            // Without proxy-leaf neededExtra for S_nonemb(Pi), U_bridge and U_hit split into two regions.
            var meshB = new DMesh3();
            int b0 = meshB.AppendVertex(new Vector3d(1.5, 0.75, 0));
            int b1 = meshB.AppendVertex(new Vector3d(1.75, 0.75, 0));
            int b2 = meshB.AppendVertex(new Vector3d(1.5, 1.0, 0));
            int b3 = meshB.AppendVertex(new Vector3d(0.5, 0.5, 0));
            meshB.AppendTriangle(b0, b1, b2); // U_bridge
            meshB.AppendTriangle(b0, b2, b3); // U_hit
            // Far self-overlapping pair on z=0 so planeEmbedded[1, z=0] == false
            int f0 = meshB.AppendVertex(new Vector3d(5, 0, 0));
            int f1 = meshB.AppendVertex(new Vector3d(6, 0, 0));
            int f2 = meshB.AppendVertex(new Vector3d(5, 1, 0));
            int f3 = meshB.AppendVertex(new Vector3d(5.25, 0.25, 0));
            int f4 = meshB.AppendVertex(new Vector3d(5.75, 0.25, 0));
            int f5 = meshB.AppendVertex(new Vector3d(5.25, 0.75, 0));
            meshB.AppendTriangle(f0, f1, f2);
            meshB.AppendTriangle(f3, f4, f5);

            var inputs = new List<DMesh3> { cap, meshB };
            var leg = new ExactMeshArrangement(inputs) { SelfIntersections = true, RegionClipping = true, LinearCoplanarPairs = false };
            var lin = new ExactMeshArrangement(inputs) { SelfIntersections = true, RegionClipping = true, LinearCoplanarPairs = true, LinearProxyCostRatio = 0 };
            leg.Compute();
            lin.Compute();

            Assert.True(lin.HasActiveCoplanarPlanes);
            Assert.Equal(leg.SelfIntersectingPairs, lin.SelfIntersectingPairs);
            Assert.Equal(leg.Output.Count, lin.Output.Count);
            int uBridge = leg.MeshTriangles[1][0], uHit = leg.MeshTriangles[1][1];
            Assert.Equal(leg.RegionOf[uBridge], leg.RegionOf[uHit]);
            Assert.Equal(leg.RegionOf[uBridge], lin.RegionOf[uBridge]);
            Assert.Equal(leg.RegionOf[uHit], lin.RegionOf[uHit]);
        }

        [Fact]
        public void CoplanarBoxFilter_EmptyLegacyCoplanar_ActivePlaneStacksAndResultsExact()
        {
            // Two certified flush FineBoxes (so legacy T.Coplanar.Count == 0 on certified cap triangles) plus a non-embedded
            // Spiral on z=1: exercises CoplanarBoxFilter = true and false with empty T.Coplanar and NaN boxes bypassed.
            DMesh3 a = FineBox(-2, -2, 0, 2, 2, 1, 4);
            DMesh3 b = FineBox(-1.5, -1.5, 1, 1.5, 1.5, 2, 4);

            var twoInputs = new List<DMesh3> { a, b };
            ExactMeshBoolean linOn = AssertBitIdentical(twoInputs, Ops.Union, expectActive: true, checkStacks: true,
                configure: eb => eb.CoplanarBoxFilter = true, label: "CoplanarBoxFilter=true 2-mesh");
            AssertBitIdentical(twoInputs, Ops.Union, expectActive: true, checkStacks: true,
                configure: eb => eb.CoplanarBoxFilter = false, label: "CoplanarBoxFilter=false 2-mesh");

            // Confirm at least one triangle on the active z=1 plane really has empty legacy Coplanar!
            bool sawEmptyCoplanarOnActive = false;
            ExactMeshArrangement arr = linOn.Arrangement;
            for (int ti = 0; ti < arr.Triangles.Count; ++ti) {
                if (arr.IsOnActiveCoplanarPlane(ti) && arr.Triangles[ti].Coplanar.Count == 0) {
                    sawEmptyCoplanarOnActive = true;
                    break;
                }
            }
            Assert.True(sawEmptyCoplanarOnActive);

            // Also with a 3rd non-embedded mesh (Spiral) sharing z=1: exercises TrapMap + NonEmbGridTree + legacy src.Coplanar together.
            var threeInputs = new List<DMesh3> { a, b, Spiral() };
            AssertBitIdentical(threeInputs, Ops.Union, expectActive: true, checkClean: false, checkStacks: true,
                configure: eb => eb.CoplanarBoxFilter = true, label: "CoplanarBoxFilter=true 3-mesh");
            AssertBitIdentical(threeInputs, Ops.Difference, expectActive: true, checkClean: false, checkStacks: true,
                configure: eb => eb.CoplanarBoxFilter = false, label: "CoplanarBoxFilter=false 3-mesh");
        }

        [Fact]
        public void NS3_OwnerNonFlatSideReceivesSplitPointsFromOtherFlatEdges_ZeroTJunctions()
        {
            // Mesh A has a 2-triangle top face [0,2]x[0,2] on z=1 whose boundary sides cross the interior flat grid
            // edges of Mesh B's 5x5 FineBox [-1,3]x[-1,3] on z=1. Without owner-carrier registration (N-S3),
            // Mesh A's top triangles miss the split points from Mesh B's flat edges.
            DMesh3 ownerSmall = Box(0, 0, 0, 2, 2, 1);
            DMesh3 gridBig = FineBox(-1, -1, 1, 3, 3, 2, 5);
            var inputs = new List<DMesh3> { ownerSmall, gridBig };

            foreach (Ops op in new[] { Ops.Union, Ops.Intersection, Ops.Difference }) {
                AssertBitIdentical(inputs, op, expectActive: true, checkStacks: true, label: $"NS3 {op}");
            }
        }

        [Fact]
        public void S4_NS6_Partition_Stacks_VolumeGradient_AndNonNegativePairs_BitIdentical()
        {
            // Three flush subdivided boxes + a small 2-tri-face box sharing z=1: verifies ExactMeshPartition,
            // StacksPerPiece, BooleanVolumeGradient, and ExactMeshBoolean.IntersectingPairs >= 0.
            DMesh3 a = FineBox(0, 0, 0, 2, 2, 1, 4);
            DMesh3 b = FineBox(0.5, 0.25, 0.5, 2.5, 2.25, 1, 4);
            DMesh3 c = Box(0.75, 0.5, 0.25, 1.75, 1.5, 1);
            var inputs = new List<DMesh3> { a, b, c };

            // 1. ExactMeshPartition bit-identical Complex & MaterialIds
            var partLeg = new ExactMeshPartition(inputs) { ArrangementLinearCoplanarPairs = false };
            var partLin = new ExactMeshPartition(inputs) { ArrangementLinearCoplanarPairs = true, ArrangementLinearProxyCostRatio = 0 };
            Assert.True(partLeg.Compute(), partLeg.Error);
            Assert.True(partLin.Compute(), partLin.Error);
            Assert.Equal(partLeg.Status, partLin.Status);
            Assert.Equal(partLeg.RoundingClean, partLin.RoundingClean);
            Assert.Equal(partLeg.MaterialIds, partLin.MaterialIds);
            Assert.Equal(ComplexHash(partLeg.Complex), ComplexHash(partLin.Complex));

            // 2. BooleanVolumeGradient bit-identical Volume, FirstMoment, SecondMoment, and vertex Gradients
            var ebLeg = new ExactMeshBoolean(new List<DMesh3> { a, b }, Ops.Union) {
                RetainClassification = true,
                ArrangementLinearCoplanarPairs = false
            };
            var ebLin = new ExactMeshBoolean(new List<DMesh3> { a, b }, Ops.Union) {
                RetainClassification = true,
                ArrangementLinearCoplanarPairs = true, ArrangementLinearProxyCostRatio = 0
            };
            Assert.True(ebLeg.Compute(), ebLeg.Error);
            Assert.True(ebLin.Compute(), ebLin.Error);
            Assert.True(ebLin.Arrangement.HasActiveCoplanarPlanes);
            Assert.True(ebLin.IntersectingPairs >= 0);

            var gLeg = new BooleanVolumeGradient(ebLeg) { ComputeFirstMoment = true, ComputeSecondMoment = true };
            var gLin = new BooleanVolumeGradient(ebLin) { ComputeFirstMoment = true, ComputeSecondMoment = true };
            Assert.True(gLeg.Compute(), gLeg.Error);
            Assert.True(gLin.Compute(), gLin.Error);
            Assert.Equal(BitConverter.DoubleToInt64Bits(gLeg.Volume), BitConverter.DoubleToInt64Bits(gLin.Volume));
            Assert.Equal(gLeg.FirstMoment, gLin.FirstMoment);
            for (int k = 0; k < 6; ++k)
                Assert.Equal(BitConverter.DoubleToInt64Bits(gLeg.SecondMoment[k]), BitConverter.DoubleToInt64Bits(gLin.SecondMoment[k]));
            Assert.Equal(gLeg.Gradient.Length, gLin.Gradient.Length);
            for (int m = 0; m < gLeg.Gradient.Length; ++m) {
                Assert.Equal(gLeg.Gradient[m].Length, gLin.Gradient[m].Length);
                for (int v = 0; v < gLeg.Gradient[m].Length; ++v)
                    Assert.Equal(gLeg.Gradient[m][v], gLin.Gradient[m][v]);
            }

            // 3. StacksPerPiece with non-embedded Spiral + certified FineBox + small Box
            var stackInputs = new List<DMesh3> { Spiral(), FineBox(-2, -2, 1, 2, 2, 2, 4), Box(-1.5, -0.5, 0.5, 0.5, 1.5, 1) };
            AssertBitIdentical(stackInputs, Ops.Union, expectActive: true, checkClean: false, checkStacks: true, label: "S4 3-layer stacks");
        }

        [Theory]
        [InlineData(true)]
        [InlineData(false)]
        public void NS7_PreserveTriangleGroupsSeam_AndWeldedCoincidentSides_BitIdentical(bool preDecide)
        {
            // Box A has two distinct triangle groups across its z=1 face (creating an interior IsFlat == false seam);
            // Box B is flush on z=1 and shares exact coincident boundary sides with Box A (welded cross-mesh sides).
            DMesh3 a = FineBox(0, 0, 0, 2, 2, 1, 4);
            a.EnableTriangleGroups(1);
            foreach (int tid in a.TriangleIndices()) {
                Vector3d c = a.GetTriCentroid(tid);
                a.SetTriangleGroup(tid, c.x < 1.0 ? 10 : 20);
            }
            DMesh3 b = FineBox(0, 0, 1, 2, 2, 2, 4);
            b.EnableTriangleGroups(30);

            var inputs = new List<DMesh3> { a, b };
            foreach (Ops op in new[] { Ops.Union, Ops.Difference }) {
                var leg = new ExactMeshBoolean(inputs, op) {
                    PreserveTriangleGroups = true,
                    ArrangementPreDecideCoplanar = preDecide,
                    ArrangementLinearCoplanarPairs = false
                };
                var lin = new ExactMeshBoolean(inputs, op) {
                    PreserveTriangleGroups = true,
                    ArrangementPreDecideCoplanar = preDecide,
                    ArrangementLinearCoplanarPairs = true, ArrangementLinearProxyCostRatio = 0
                };
                Assert.True(leg.Compute(), leg.Error);
                Assert.True(lin.Compute(), lin.Error);
                Assert.True(lin.Arrangement.HasActiveCoplanarPlanes);
                Assert.Equal(MeshHash(leg.Result), MeshHash(lin.Result));
                Assert.True(lin.Result.HasTriangleGroups);
                foreach (int tid in leg.Result.TriangleIndices())
                    Assert.Equal(leg.Result.GetTriangleGroup(tid), lin.Result.GetTriangleGroup(tid));
            }
        }

        [Fact]
        public void FlippedNeighbourSeam_OppositeNormalCoplanarPair_CrossedAndPreserved()
        {
            // Mesh A has a 3x3 grid on z=0 where the right half has flipped normals (rejected by flat_edge,
            // accepted by E1 Condition 0 as an interior IsFlat == false seam); Mesh B is a certified grid on z=0
            // crossing the seam.
            var meshA = new DMesh3();
            int[,] g = new int[5, 3];
            for (int y = 0; y <= 2; ++y)
                for (int x = 0; x <= 4; ++x)
                    g[x, y] = meshA.AppendVertex(new Vector3d(x, y, 0));
            for (int y = 0; y < 2; ++y) {
                for (int x = 0; x < 4; ++x) {
                    if (x < 2) {
                        meshA.AppendTriangle(g[x, y], g[x + 1, y], g[x + 1, y + 1]);
                        meshA.AppendTriangle(g[x, y], g[x + 1, y + 1], g[x, y + 1]);
                    } else {
                        // Opposite normal across the x=2 interior seam
                        meshA.AppendTriangle(g[x, y], g[x + 1, y + 1], g[x + 1, y]);
                        meshA.AppendTriangle(g[x, y], g[x, y + 1], g[x + 1, y + 1]);
                    }
                }
            }

            DMesh3 meshB = FineBox(0.5, 0.25, 0, 3.5, 1.75, 1, 4);
            var inputs = new List<DMesh3> { meshA, meshB };

            var arrLeg = new ExactMeshArrangement(inputs) { SelfIntersections = true, RegionClipping = true, LinearCoplanarPairs = false };
            var arrLin = new ExactMeshArrangement(inputs) { SelfIntersections = true, RegionClipping = true, LinearCoplanarPairs = true, LinearProxyCostRatio = 0 };
            arrLeg.Compute();
            arrLin.Compute();
            Assert.True(arrLin.HasActiveCoplanarPlanes);
            Assert.Equal(arrLeg.SelfIntersectingPairs, arrLin.SelfIntersectingPairs);
            Assert.Equal(arrLeg.Output.Count, arrLin.Output.Count);

            AssertBitIdentical(inputs, Ops.Union, expectActive: true, allowOpen: true, checkClean: false, checkStacks: true, label: "FlippedNeighbourSeam");
        }

        [Fact]
        public void S5_NaryCull_CulledCoplanarMeshOverKeptCoplanarMesh_BitIdentical()
        {
            // S5: 3-way Intersection A ∩ B ∩ C where B has a face outside A (culled by CullOutsideA)
            // yet coplanar over a kept face of C, plus another coplanar overlap inside A.
            DMesh3 a = FineBox(0, 0, 0, 2, 2, 1, 4);
            DMesh3 b = Appended(FineBox(0.5, 0.5, 0, 1.5, 1.5, 1, 4), FineBox(5, 5, 0, 7, 7, 1, 4));
            DMesh3 c = FineBox(0.25, 0.25, 0, 8, 8, 1, 4);
            var inputs = new List<DMesh3> { a, b, c };

            AssertBitIdentical(inputs, Ops.Intersection, expectActive: true, checkStacks: true, label: "S5 N-ary cull");
        }

        [Fact]
        public void CaseR_Cylinder16_Shift025_Pass2C_524Tris_BitIdentical()
        {
            // P2 / Case R: Cylinder(16) + Shifted(0.25) puts cB strictly in the open interior of a flat spoke of A.
            // Kills disabling Pass 2C!
            DMesh3 a = ExactMeshBooleanCoplanarWalkTests.Cylinder(16);
            DMesh3 b = ExactMeshBooleanCoplanarWalkTests.Shifted(a, 0.25);
            var inputs = new List<DMesh3> { a, b };

            ExactMeshBoolean unionLin = AssertBitIdentical(inputs, Ops.Union, expectActive: true, checkStacks: true, label: "Case R Union");
            Assert.Equal(524, unionLin.Result.TriangleCount);
            AssertBitIdentical(inputs, Ops.Intersection, expectActive: true, checkStacks: true, label: "Case R Intersection");
            AssertBitIdentical(inputs, Ops.Difference, expectActive: true, checkStacks: true, label: "Case R Difference");

            BooleanCertificate cert = BooleanCertificate.Run(a, b, Ops.Union, out _, x => {
                x.RegionClipping = true;
                x.ArrangementLinearCoplanarPairs = true; x.ArrangementLinearProxyCostRatio = 0;
            });
            Assert.Equal("", cert.Check());
            Assert.Equal(0, cert.Uncovered);
        }

        [Fact]
        public void N4_CanonicalPlaneAndPointKeyProvenanceIndependence()
        {
            // Permuting mesh order changes planeRep and PointKey provenance; Stage 5 matches legacy bit-identically
            // for every ordering AND produces the exact same surface across orderings.
            DMesh3 a = FineBox(0, 0, 0, 2, 2, 1, 4);
            DMesh3 b = FineBox(0.5, 0.25, 0.5, 2.5, 2.25, 1, 3);
            DMesh3 c = FineBox(-0.5, 0.5, 0, 1.5, 1.75, 1, 4);

            ExactMeshBoolean r1 = AssertBitIdentical(new List<DMesh3> { a, b, c }, Ops.Union, expectActive: true, label: "N4 abc");
            ExactMeshBoolean r2 = AssertBitIdentical(new List<DMesh3> { c, b, a }, Ops.Union, expectActive: true, label: "N4 cba");

            // Exact symmetric difference between orderings is empty both ways.
            var d12 = new ExactMeshBoolean(new List<DMesh3> { new DMesh3(r1.Result), new DMesh3(r2.Result) }, Ops.Difference) {
                ArrangementLinearCoplanarPairs = true, ArrangementLinearProxyCostRatio = 0
            };
            var d21 = new ExactMeshBoolean(new List<DMesh3> { new DMesh3(r2.Result), new DMesh3(r1.Result) }, Ops.Difference) {
                ArrangementLinearCoplanarPairs = true, ArrangementLinearProxyCostRatio = 0
            };
            Assert.True(d12.Compute() && d21.Compute());
            Assert.Equal(0, d12.Result.TriangleCount);
            Assert.Equal(0, d21.Result.TriangleCount);
        }

        [Theory]
        [InlineData("cylinders 2 ulps")]
        [InlineData("cylinders 0.25")]
        [InlineData("cylinders 1e-9")]
        [InlineData("identical fine boxes")]
        [InlineData("fine boxes offset")]
        [InlineData("fine box inside fine box face")]
        [InlineData("three fine boxes")]
        [InlineData("two fine boxes plus one")]
        [InlineData("spiral and box")]
        public void ExistingRegionClippingCasesAndReviewCases_BitIdentical(string name)
        {
            DMesh3 c = ExactMeshBooleanCoplanarWalkTests.Cylinder(6);
            List<DMesh3> inputs;
            switch (name) {
                case "cylinders 2 ulps": inputs = new List<DMesh3> { c, ExactMeshBooleanCoplanarWalkTests.Shifted(c, 0) }; break;
                case "cylinders 0.25": inputs = new List<DMesh3> { c, ExactMeshBooleanCoplanarWalkTests.Shifted(c, 0.25) }; break;
                case "cylinders 1e-9": inputs = new List<DMesh3> { c, ExactMeshBooleanCoplanarWalkTests.Shifted(c, 1e-9) }; break;
                case "identical fine boxes": inputs = new List<DMesh3> { FineBox(0, 0, 0, 1, 1, 1, 4), FineBox(0, 0, 0, 1, 1, 1, 4) }; break;
                case "fine boxes offset": inputs = new List<DMesh3> { FineBox(0, 0, 0, 1, 1, 1, 5), FineBox(0.25, 0.25, 0.5, 1.25, 1.25, 1, 4) }; break;
                case "fine box inside fine box face": inputs = new List<DMesh3> { FineBox(0, 0, 0, 2, 2, 1, 5), FineBox(0.5, 0.5, 0.5, 1.5, 1.5, 1, 3) }; break;
                case "three fine boxes": inputs = new List<DMesh3> { FineBox(0, 0, 0, 1, 1, 1, 4), FineBox(0.25, 0.1, 0.5, 1.25, 1.2, 1, 4), FineBox(-0.3, 0.2, 0.2, 0.6, 0.9, 1, 3) }; break;
                case "two fine boxes plus one": inputs = new List<DMesh3> { Appended(FineBox(0, 0, 0, 1, 1, 1, 4), FineBox(0.25, 0.1, 0.5, 1.25, 1.2, 1, 3)), FineBox(0.1, 0.3, 0.2, 0.9, 0.8, 1, 3) }; break;
                default: inputs = new List<DMesh3> { Spiral(), Box(-1.5, -0.5, 0.5, 0.5, 1.5, 1) }; break;
            }
            bool expectAct = name != "spiral and box";
            bool clean = name != "spiral and box" && name != "two fine boxes plus one";
            foreach (Ops op in new[] { Ops.Union, Ops.Intersection, Ops.Difference }) {
                AssertBitIdentical(inputs, op, expectActive: expectAct, checkClean: clean, checkStacks: true, label: $"{name} {op}");
            }
        }

        static List<DMesh3> MakeDisjointSheets(int count)
        {
            var list = new List<DMesh3>(count);
            for (int i = 0; i < count; ++i) {
                var m = new DMesh3();
                double z = i * 2.0;
                int v0 = m.AppendVertex(new Vector3d(0, 0, z));
                int v1 = m.AppendVertex(new Vector3d(1, 0, z));
                int v2 = m.AppendVertex(new Vector3d(1, 1, z));
                int v3 = m.AppendVertex(new Vector3d(0, 1, z));
                int vc = m.AppendVertex(new Vector3d(0.5, 0.5, z));
                m.AppendTriangle(v0, v1, vc);
                m.AppendTriangle(v1, v2, vc);
                m.AppendTriangle(v2, v3, vc);
                m.AppendTriangle(v3, v0, vc);
                list.Add(m);
            }
            return list;
        }

        [Fact]
        public void DisjointSheets1024_SparsePerPlaneStorage_BoundedAllocationAndSelfOverlapFallback()
        {
            // 512 and 1,024 disjoint 4-triangle sheets on distinct planes (zero candidate pairs).
            // Dense [nM, nP] tables grow quadratically (~4x from 512 to 1024 and > 65 MiB at 1024);
            // sparse per-plane storage grows linearly (~2x) and stays well below 28 MiB.
            List<DMesh3> sheets512 = MakeDisjointSheets(512);
            List<DMesh3> sheets1024 = MakeDisjointSheets(1024);
            bool prevSerial = gParallel.SerialOnThisThread;
            gParallel.SerialOnThisThread = true;
            try {
                // Warmup JIT on a small instance so measurements reflect arrangement allocations only.
                var warm = new ExactMeshArrangement(MakeDisjointSheets(16)) {
                    SelfIntersections = true,
                    RegionClipping = true,
                    LinearCoplanarPairs = true, LinearProxyCostRatio = 0
                };
                warm.Compute();

                long before512 = GC.GetAllocatedBytesForCurrentThread();
                var arr512 = new ExactMeshArrangement(sheets512) {
                    SelfIntersections = true,
                    RegionClipping = true,
                    LinearCoplanarPairs = true, LinearProxyCostRatio = 0
                };
                arr512.Compute();
                long alloc512 = GC.GetAllocatedBytesForCurrentThread() - before512;

                long before1024 = GC.GetAllocatedBytesForCurrentThread();
                var arr1024 = new ExactMeshArrangement(sheets1024) {
                    SelfIntersections = true,
                    RegionClipping = true,
                    LinearCoplanarPairs = true, LinearProxyCostRatio = 0
                };
                arr1024.Compute();
                long alloc1024 = GC.GetAllocatedBytesForCurrentThread() - before1024;

                Assert.False(arr512.UsedLinearCoplanarPairs);
                Assert.False(arr1024.UsedLinearCoplanarPairs);
                Assert.Equal(512, arr512.Stage5MeshesSkippedIsolated);
                Assert.Equal(1024, arr1024.Stage5MeshesSkippedIsolated);
                Assert.False(arr1024.HasActiveCoplanarPlanes);
                Assert.Equal(0, arr1024.CandidatePairs);
                Assert.Equal(0, arr1024.SelfIntersectingPairs);
                Assert.Equal(1024 * 4, arr1024.Output.Count);
                Assert.True(alloc512 > 0);
                double growth = (double)alloc1024 / alloc512;
                Assert.True(growth < 2.5,
                    $"Expected near-linear allocation growth alloc(1024)/alloc(512) < 2.5, got {growth:F2} ({alloc512 / (1024.0 * 1024.0):F2} -> {alloc1024 / (1024.0 * 1024.0):F2} MiB)");
                Assert.True(alloc1024 < 10L * 1024 * 1024,
                    $"Expected isolated pre-filter allocation < 10 MiB for 1024 disjoint sheets, got {alloc1024 / (1024.0 * 1024.0):F2} MiB");
            } finally {
                gParallel.SerialOnThisThread = prevSerial;
            }

            // Isolated single-plane mesh WITH a planar self-overlap must still detect self-intersections bit-identically.
            var selfOverlap = new DMesh3();
            int a0 = selfOverlap.AppendVertex(new Vector3d(0, 0, 0));
            int a1 = selfOverlap.AppendVertex(new Vector3d(2, 0, 0));
            int a2 = selfOverlap.AppendVertex(new Vector3d(2, 2, 0));
            int a3 = selfOverlap.AppendVertex(new Vector3d(0, 2, 0));
            int ac = selfOverlap.AppendVertex(new Vector3d(1, 1, 0));
            selfOverlap.AppendTriangle(a0, a1, ac);
            selfOverlap.AppendTriangle(a1, a2, ac);
            selfOverlap.AppendTriangle(a2, a3, ac);
            selfOverlap.AppendTriangle(a3, a0, ac);
            int o0 = selfOverlap.AppendVertex(new Vector3d(0.25, 0.25, 0));
            int o1 = selfOverlap.AppendVertex(new Vector3d(1.75, 0.25, 0));
            int o2 = selfOverlap.AppendVertex(new Vector3d(0.25, 1.75, 0));
            selfOverlap.AppendTriangle(o0, o1, o2);

            var legSelf = new ExactMeshArrangement(new List<DMesh3> { selfOverlap }) {
                SelfIntersections = true,
                RegionClipping = true,
                LinearCoplanarPairs = false
            };
            var linSelf = new ExactMeshArrangement(new List<DMesh3> { selfOverlap }) {
                SelfIntersections = true,
                RegionClipping = true,
                LinearCoplanarPairs = true, LinearProxyCostRatio = 0
            };
            legSelf.Compute();
            linSelf.Compute();
            Assert.True(legSelf.SelfIntersectingPairs > 0);
            Assert.Equal(legSelf.SelfIntersectingPairs, linSelf.SelfIntersectingPairs);
            Assert.Equal(legSelf.Output.Count, linSelf.Output.Count);

            // Far-away disjoint 4-triangle sheet lying on the SAME active plane (z = 0) as two overlapping boxes
            // must not take the isolated-plane shortcut (entries.Count > 1 -> plane becomes active and needs its Index).
            DMesh3 boxA = FineBox(0, 0, 0, 2, 2, 1, 3);
            DMesh3 boxB = FineBox(1, 0, 0, 3, 2, 1, 3);
            DMesh3 farSheet = new DMesh3();
            int fs0 = farSheet.AppendVertex(new Vector3d(100, 100, 0));
            int fs1 = farSheet.AppendVertex(new Vector3d(101, 100, 0));
            int fs2 = farSheet.AppendVertex(new Vector3d(101, 101, 0));
            int fs3 = farSheet.AppendVertex(new Vector3d(100, 101, 0));
            int fsc = farSheet.AppendVertex(new Vector3d(100.5, 100.5, 0));
            farSheet.AppendTriangle(fs0, fs1, fsc);
            farSheet.AppendTriangle(fs1, fs2, fsc);
            farSheet.AppendTriangle(fs2, fs3, fsc);
            farSheet.AppendTriangle(fs3, fs0, fsc);
            AssertBitIdentical(new List<DMesh3> { boxA, boxB, farSheet }, Ops.Union,
                allowOpen: true, expectActive: true, checkStacks: true, label: "far disjoint sheet on active plane");
        }

        [Fact]
        public void ManyMeshesOnOnePlane_4x4TouchingFineBoxesPlusSlab_BitIdenticalAndUsesCertifiedGridTree()
        {
            // 16 touching FineBoxes (n = 3) plus 1 covering slab = 17 certified meshes on z = 1 (> 8 threshold,
            // exercising CertifiedGridTree in QueryActiveCoplanarPartners and certInputTree in Passes 2A/2C).
            const int K = 4;
            var inputs = new List<DMesh3>(K * K + 1);
            for (int ix = 0; ix < K; ++ix)
                for (int iy = 0; iy < K; ++iy)
                    inputs.Add(FineBox(ix, iy, 0, ix + 1, iy + 1, 1, 3));
            inputs.Add(FineBox(-0.5, -0.5, 1, K + 0.5, K + 0.5, 2, 3));

            ExactMeshBoolean res = AssertBitIdentical(inputs, Ops.Union, expectActive: true, checkStacks: true, label: "4x4 grid + slab Union");
            Assert.True(res.Result.IsClosed());
        }

        [Fact]
        public void NonFiniteGridBox_CertifiedFallbackAndInvalidQueryBox_BitIdentical()
        {
            // Case (a): small box near origin with one top vertex nudged to x = double.Epsilon (sets grid unit = 2^-1074
            // so its own z = 0 pieces have finite grid boxes ~1e223, validBox == true), paired with a larger box on z = 0
            // whose grid coordinates overflow to +/-Infinity (tris_grid_box returns false -> CertifiedFallback).
            // Kills skipping CertifiedFallback and treating a non-finite grid box as finite.
            DMesh3 smallBox = FineBox(0, 0, 0, 1e-100, 1e-100, 1e-100, 3);
            bool nudged = false;
            foreach (int vid in smallBox.VertexIndices()) {
                Vector3d p = smallBox.GetVertex(vid);
                if (p.x == 0 && p.y == 0 && p.z > 0) {
                    smallBox.SetVertex(vid, new Vector3d(double.Epsilon, p.y, p.z));
                    nudged = true;
                    break;
                }
            }
            Assert.True(nudged);
            DMesh3 largeBox = FineBox(-1, -1, 0, 1, 1, 1, 3);
            var inputsA = new List<DMesh3> { smallBox, largeBox };
            AssertBitIdentical(inputsA, Ops.Union, expectActive: true, checkStacks: true, label: "non-finite case (a) Union");
            AssertBitIdentical(inputsA, Ops.Difference, expectActive: true, checkStacks: true, label: "non-finite case (a) Difference");

            // Case (b): two unit-scale boxes overlapping on z = 0 plus a disjoint unit-scale tetrahedron with one vertex at
            // x = double.Epsilon (grid unit = 2^-1074 -> both boxes' grid boxes and piece boxes overflow -> validBox == false).
            // Kills skipping certified meshes when validBox == false.
            var tet = new DMesh3();
            int t0 = tet.AppendVertex(new Vector3d(double.Epsilon, 0, -2));
            int t1 = tet.AppendVertex(new Vector3d(1, 0, -2));
            int t2 = tet.AppendVertex(new Vector3d(0, 1, -2));
            int t3 = tet.AppendVertex(new Vector3d(0, 0, -1));
            tet.AppendTriangle(t0, t2, t1);
            tet.AppendTriangle(t0, t1, t3);
            tet.AppendTriangle(t1, t2, t3);
            tet.AppendTriangle(t2, t0, t3);
            Assert.True(tet.IsClosed());

            DMesh3 bigA = FineBox(0, 0, 0, 2, 2, 1, 3);
            DMesh3 bigB = FineBox(1, 0, 0, 3, 2, 1, 3);
            var inputsB = new List<DMesh3> { bigA, bigB, tet };
            AssertBitIdentical(inputsB, Ops.Union, expectActive: true, checkStacks: true, label: "non-finite case (b) Union");
            AssertBitIdentical(inputsB, Ops.Difference, expectActive: true, checkStacks: true, label: "non-finite case (b) Difference");
        }

        [Fact]
        public void ParallelStage5_Step4Step6AndPasses2ABC_SerialEqualsParallel_BitIdentical()
        {
            // Case 1: 4x5 touching FineBoxes (n = 3, interior flat edges at y = iy + 0.5; 20 > 8 -> certInputTree != null)
            // + shifted slab (n = 6, interior vertices at (ix + 0.75, iy + 0.5) landing strictly on those flat edges;
            // 20 + 16 = 36 Pass 2C tasks across 2 chunks) -> exercises all 5 Stage 5 parallel passes including
            // certInputTree != null edge hits in run_pass2c_parallel.
            var gridInputs = new List<DMesh3>(21);
            for (int ix = 0; ix < 4; ++ix)
                for (int iy = 0; iy < 5; ++iy)
                    gridInputs.Add(FineBox(ix, iy, 0, ix + 1, iy + 1, 1, 3));
            gridInputs.Add(FineBox(-0.25, -0.5, 1, 4.75, 4.5, 2, 6));

            // Case 2: Large certified FineBox pierced by a fine sphere -> exercises run_tri_plane_walks_parallel (> 16 tasks).
            DMesh3 baseBox = FineBox(0, 0, 0, 4, 4, 2, 6);
            DMesh3 sphere = new Sphere3Generator_NormalizedCube() { Radius = 1.2, EdgeVertices = 6 }.Generate().MakeDMesh();
            MeshTransforms.Translate(sphere, new Vector3d(2.0, 2.0, 2.0));
            var triWalkInputs = new List<DMesh3> { baseBox, sphere };

            // Case 3: Finely subdivided overlapping FineBoxes (n = 7, offset) -> exercises Pass 2A/2B/2C with many interior vertices.
            DMesh3 fineA = FineBox(0, 0, 0, 4, 4, 2, 7);
            DMesh3 fineB = FineBox(0.25, 0.25, 0, 4.25, 4.25, 2, 7);
            var pass2cInputs = new List<DMesh3> { fineA, fineB };

            var cases = new (string name, List<DMesh3> inputs, bool expectActive)[] {
                ("4x4 grid + slab", gridInputs, true),
                ("box + sphere tri-plane walks", triWalkInputs, false),
                ("fine offset boxes Pass 2A-2C", pass2cInputs, true)
            };

            foreach (var c in cases) {
                var par = new ExactMeshBoolean(c.inputs, Ops.Union) {
                    RegionClipping = true,
                    ArrangementLinearCoplanarPairs = true, ArrangementLinearProxyCostRatio = 0
                };
                Assert.True(par.Compute(), $"{c.name} parallel: {par.Error}");
                Assert.True(par.Arrangement.UsedLinearCoplanarPairs, $"{c.name}: expected linear coplanar pairs");
                Assert.True(par.Arrangement.Stage5ParallelDispatches > 0, $"{c.name}: expected >= 1 parallel Stage 5 dispatch");
                if (c.expectActive)
                    Assert.True(par.Arrangement.HasActiveCoplanarPlanes, $"{c.name}: expected active coplanar planes");
                ResultChecks.AssertClean(par.Result);
                string hPar = MeshHash(par.Result);
                int candPar = par.Arrangement.CandidatePairs;
                int interPar = par.Arrangement.IntersectingPairs;
                int selfPar = par.Arrangement.SelfIntersectingPairs;
                int dispPar = par.Arrangement.Stage5ParallelDispatches;
                bool activePar = par.Arrangement.HasActiveCoplanarPlanes;

                // Reuse check on the same ExactMeshBoolean instance (mesh, flags, and counters).
                Assert.True(par.Compute(), $"{c.name} reuse: {par.Error}");
                Assert.Equal(hPar, MeshHash(par.Result));
                Assert.True(par.Arrangement.UsedLinearCoplanarPairs);
                Assert.Equal(activePar, par.Arrangement.HasActiveCoplanarPlanes);
                Assert.Equal(candPar, par.Arrangement.CandidatePairs);
                Assert.Equal(interPar, par.Arrangement.IntersectingPairs);
                Assert.Equal(selfPar, par.Arrangement.SelfIntersectingPairs);
                Assert.Equal(dispPar, par.Arrangement.Stage5ParallelDispatches);

                // Legacy comparison: Stage 5 parallel must match legacy bit for bit (mesh and self-intersection count).
                var leg = new ExactMeshBoolean(c.inputs, Ops.Union) {
                    RegionClipping = true,
                    ArrangementLinearCoplanarPairs = false
                };
                Assert.True(leg.Compute(), $"{c.name} legacy: {leg.Error}");
                Assert.Equal(MeshHash(leg.Result), hPar);
                Assert.Equal(leg.Arrangement.Output.Count, par.Arrangement.Output.Count);
                Assert.Equal(leg.Arrangement.SelfIntersectingPairs, selfPar);
                Assert.Equal(0, leg.Arrangement.Stage5ParallelDispatches);

                // Serial, reversed-order, and seeded-permutation order checks must match parallel bit for bit.
                bool prevSerial = gParallel.SerialOnThisThread;
                int prevOrder = gParallel.SerialOrderOnThisThread;
                try {
                    foreach (int order in new[] { 0, -1, 1, 2 }) {
                        gParallel.SerialOnThisThread = true;
                        gParallel.SerialOrderOnThisThread = order;
                        var ser = new ExactMeshBoolean(c.inputs, Ops.Union) {
                            RegionClipping = true,
                            ArrangementLinearCoplanarPairs = true, ArrangementLinearProxyCostRatio = 0
                        };
                        Assert.True(ser.Compute(), $"{c.name} serial(order={order}): {ser.Error}");
                        Assert.True(ser.Arrangement.UsedLinearCoplanarPairs);
                        Assert.Equal(hPar, MeshHash(ser.Result));
                        Assert.Equal(candPar, ser.Arrangement.CandidatePairs);
                        Assert.Equal(interPar, ser.Arrangement.IntersectingPairs);
                        Assert.Equal(selfPar, ser.Arrangement.SelfIntersectingPairs);
                        Assert.Equal(dispPar, ser.Arrangement.Stage5ParallelDispatches);
                    }
                } finally {
                    gParallel.SerialOrderOnThisThread = prevOrder;
                    gParallel.SerialOnThisThread = prevSerial;
                }
            }
        }

        static string ArrangementHash(ExactMeshArrangement arr)
        {
            if (arr == null)
                return "null";
            var exactCache = new Dictionary<int, byte[]>();
            byte[] EncodePoint(int pid)
            {
                if (exactCache.TryGetValue(pid, out byte[] cached))
                    return cached;
                ExactPoint3 p = arr.Exact(pid);
                byte[] bx = p.X.ToByteArray();
                byte[] by = p.Y.ToByteArray();
                byte[] bz = p.Z.ToByteArray();
                byte[] bw = p.W.ToByteArray();
                var bytes = new byte[16 + bx.Length + by.Length + bz.Length + bw.Length];
                int off = 0;
                void WritePart(byte[] part)
                {
                    int len = part.Length;
                    bytes[off++] = (byte)len;
                    bytes[off++] = (byte)(len >> 8);
                    bytes[off++] = (byte)(len >> 16);
                    bytes[off++] = (byte)(len >> 24);
                    Buffer.BlockCopy(part, 0, bytes, off, len);
                    off += len;
                }
                WritePart(bx); WritePart(by); WritePart(bz); WritePart(bw);
                exactCache[pid] = bytes;
                return bytes;
            }

            using (var sha = SHA256.Create()) {
                var buf = new List<byte>(arr.Output.Count * 48 + 16);
                void PutInt(int v)
                {
                    buf.Add((byte)v); buf.Add((byte)(v >> 8)); buf.Add((byte)(v >> 16)); buf.Add((byte)(v >> 24));
                }
                PutInt(arr.ScaleExp);
                PutInt(arr.Output.Count);
                for (int i = 0; i < arr.Output.Count; ++i) {
                    var o = arr.Output[i];
                    PutInt(o.Mesh);
                    PutInt(o.Source);
                    buf.AddRange(EncodePoint(o.A));
                    buf.AddRange(EncodePoint(o.B));
                    buf.AddRange(EncodePoint(o.C));
                }
                byte[] hash = sha.ComputeHash(buf.ToArray());
                return BitConverter.ToString(hash).Replace("-", "");
            }
        }

        [Fact]
        public void ParallelStage5_ExtendedBranches_SelfNonEmbIsolatedAndReuse()
        {
            // (a) Self-intersections in multi-chunk parallel run_tri_plane_walks_parallel and run_plane_plane_walks_parallel:
            // one mesh containing two overlapping subdivided boxes + a piercing sphere (sameMesh == true, Self > 0, wPlane >= 0).
            DMesh3 selfMesh = FineBox(0, 0, 0, 4, 4, 2, 5);
            MeshEditor.Append(selfMesh, FineBox(1, 1, 0.5, 3, 3, 2.5, 5));
            DMesh3 sp = new Sphere3Generator_NormalizedCube() { Radius = 1.1, EdgeVertices = 5 }.Generate().MakeDMesh();
            MeshTransforms.Translate(sp, new Vector3d(2.0, 2.0, 2.0));
            MeshEditor.Append(selfMesh, sp);

            var arrSelfPar = new ExactMeshArrangement(new List<DMesh3> { selfMesh }) {
                SelfIntersections = true, RegionClipping = true, LinearCoplanarPairs = true, LinearProxyCostRatio = 0
            };
            arrSelfPar.Compute();
            Assert.True(arrSelfPar.UsedLinearCoplanarPairs);
            Assert.True(arrSelfPar.Stage5ParallelDispatches > 0);
            Assert.True(arrSelfPar.SelfIntersectingPairs > 0);
            string hSelfPar = ArrangementHash(arrSelfPar);

            var arrSelfLeg = new ExactMeshArrangement(new List<DMesh3> { selfMesh }) {
                SelfIntersections = true, RegionClipping = true, LinearCoplanarPairs = false
            };
            arrSelfLeg.Compute();
            Assert.Equal(arrSelfLeg.SelfIntersectingPairs, arrSelfPar.SelfIntersectingPairs);
            Assert.Equal(arrSelfLeg.Output.Count, arrSelfPar.Output.Count);
            Assert.Equal(ArrangementHash(arrSelfLeg), hSelfPar);

            // (b) S_nonemb(p) (nonEmbInputTree != null) in multi-chunk parallel Passes 2A-2C:
            // two fine offset boxes sharing z = 2 (many real segments & Pass 2C vertices) plus a third mesh with two
            // overlapping coplanar triangles at z = 2 (fails CertifyEmbedding -> lands in S_nonemb(p)).
            DMesh3 fineA = FineBox(0, 0, 0, 4, 4, 2, 7);
            DMesh3 fineB = FineBox(0.25, 0.25, 0, 4.25, 4.25, 2, 7);
            DMesh3 nonEmb = FineBox(1, 1, 2, 3, 3, 3, 2);
            // Add an overlapping coplanar triangle on z = 2 inside nonEmb so its z = 2 entry is non-embedded.
            int nv0 = nonEmb.AppendVertex(new Vector3d(1.2, 1.2, 2.0));
            int nv1 = nonEmb.AppendVertex(new Vector3d(2.8, 1.2, 2.0));
            int nv2 = nonEmb.AppendVertex(new Vector3d(1.2, 2.8, 2.0));
            nonEmb.AppendTriangle(nv0, nv1, nv2);
            var nonEmbInputs = new List<DMesh3> { fineA, fineB, nonEmb };

            var nonEmbPar = new ExactMeshBoolean(nonEmbInputs, Ops.Union) {
                AllowOpenMeshes = true, RegionClipping = true, ArrangementLinearCoplanarPairs = true, ArrangementLinearProxyCostRatio = 0
            };
            Assert.True(nonEmbPar.Compute(), nonEmbPar.Error);
            Assert.True(nonEmbPar.Arrangement.UsedLinearCoplanarPairs);
            Assert.True(nonEmbPar.Arrangement.HasActiveCoplanarPlanes);
            Assert.True(nonEmbPar.Arrangement.Stage5ParallelDispatches > 0);
            string hNonEmb = MeshHash(nonEmbPar.Result);

            var nonEmbLeg = new ExactMeshBoolean(nonEmbInputs, Ops.Union) {
                AllowOpenMeshes = true, RegionClipping = true, ArrangementLinearCoplanarPairs = false
            };
            Assert.True(nonEmbLeg.Compute(), nonEmbLeg.Error);
            Assert.Equal(MeshHash(nonEmbLeg.Result), hNonEmb);

            // (c) Isolated == true in parallel certify_plane_entries_parallel (>= 4 disjoint single-plane sheets).
            var isoInputs = new List<DMesh3>();
            for (int k = 0; k < 8; ++k) {
                DMesh3 sheet = new DMesh3();
                int gx = 4;
                int[,] vid = new int[gx, gx];
                for (int i = 0; i < gx; ++i)
                    for (int j = 0; j < gx; ++j)
                        vid[i, j] = sheet.AppendVertex(new Vector3d(i, j, k * 2.0));
                for (int i = 0; i < gx - 1; ++i)
                    for (int j = 0; j < gx - 1; ++j) {
                        sheet.AppendTriangle(vid[i, j], vid[i + 1, j], vid[i + 1, j + 1]);
                        sheet.AppendTriangle(vid[i, j], vid[i + 1, j + 1], vid[i, j + 1]);
                    }
                isoInputs.Add(sheet);
            }
            var arrIso = new ExactMeshArrangement(isoInputs) {
                SelfIntersections = true, RegionClipping = true, LinearCoplanarPairs = true, LinearProxyCostRatio = 0
            };
            arrIso.Compute();
            Assert.True(arrIso.UsedLinearCoplanarPairs);
            Assert.True(arrIso.Stage5ParallelDispatches > 0);
            Assert.Equal(0, arrIso.IntersectingPairs);
            Assert.Equal(0, arrIso.SelfIntersectingPairs);
            Assert.Equal(8 * 2 * 3 * 3, arrIso.Output.Count);

            var arrIsoLeg = new ExactMeshArrangement(isoInputs) {
                SelfIntersections = true, RegionClipping = true, LinearCoplanarPairs = false
            };
            arrIsoLeg.Compute();
            Assert.Equal(arrIsoLeg.Output.Count, arrIso.Output.Count);
            Assert.Equal(ArrangementHash(arrIsoLeg), ArrangementHash(arrIso));

            // (d) A -> B reuse and LinearCoplanarPairs toggle reset on the same ExactMeshArrangement instance.
            arrIso.Meshes = new List<DMesh3> { selfMesh };
            arrIso.Compute();
            Assert.Equal(arrSelfPar.SelfIntersectingPairs, arrIso.SelfIntersectingPairs);
            Assert.Equal(arrSelfPar.Output.Count, arrIso.Output.Count);
            Assert.Equal(arrSelfPar.Stage5ParallelDispatches, arrIso.Stage5ParallelDispatches);
            Assert.Equal(hSelfPar, ArrangementHash(arrIso));

            arrIso.LinearCoplanarPairs = false;
            arrIso.Compute();
            Assert.False(arrIso.UsedLinearCoplanarPairs);
            Assert.Equal(0, arrIso.Stage5ParallelDispatches);
            Assert.Equal(hSelfPar, ArrangementHash(arrIso));

            // Serial order adversary { 0, -1, 1 } on self-intersecting and S_nonemb cases.
            bool prevSerial = gParallel.SerialOnThisThread;
            int prevOrder = gParallel.SerialOrderOnThisThread;
            try {
                foreach (int order in new[] { 0, -1, 1 }) {
                    gParallel.SerialOnThisThread = true;
                    gParallel.SerialOrderOnThisThread = order;
                    var sSelf = new ExactMeshArrangement(new List<DMesh3> { selfMesh }) {
                        SelfIntersections = true, RegionClipping = true, LinearCoplanarPairs = true, LinearProxyCostRatio = 0
                    };
                    sSelf.Compute();
                    Assert.Equal(arrSelfPar.SelfIntersectingPairs, sSelf.SelfIntersectingPairs);
                    Assert.Equal(arrSelfPar.IntersectingPairs, sSelf.IntersectingPairs);
                    Assert.Equal(arrSelfPar.Output.Count, sSelf.Output.Count);
                    Assert.Equal(hSelfPar, ArrangementHash(sSelf));

                    var sNonEmb = new ExactMeshBoolean(nonEmbInputs, Ops.Union) {
                        AllowOpenMeshes = true, RegionClipping = true, ArrangementLinearCoplanarPairs = true, ArrangementLinearProxyCostRatio = 0
                    };
                    Assert.True(sNonEmb.Compute(), sNonEmb.Error);
                    Assert.Equal(hNonEmb, MeshHash(sNonEmb.Result));
                }
            } finally {
                gParallel.SerialOrderOnThisThread = prevOrder;
                gParallel.SerialOnThisThread = prevSerial;
            }
        }

        [Fact]
        public void ParallelStage5_SimilarityAll_ReachesMultiChunkParallelDispatches()
        {
            // Two offset subdivided boxes sharing z = 0 and z = 2 (n = 5: 12 Step 4 cert entries + multi-chunk
            // plane-plane walks + multi-chunk Passes 2A-2C) exercised across all Similarity.All() frames plus
            // z-axis rotations that preserve horizontal coplanarity.
            DMesh3 a0 = FineBox(0, 0, 0, 4, 4, 2, 5);
            DMesh3 b0 = FineBox(0.25, 0.25, 0, 4.25, 4.25, 2, 5);

            var frames = Similarity.All()
                .Append(Similarity.RotatedZ)
                .Append(Similarity.RotatedZUtmMillimetre)
                .ToList();

            string identityHash = null;
            int multiChunkFrames = 0;
            int exactScaledChecked = 0;
            foreach (Similarity s in frames) {
                DMesh3 a = Invariance.Transformed(a0, s);
                DMesh3 b = Invariance.Transformed(b0, s);
                bool mustUseLinear = !s.IsRotated || s == Similarity.RotatedZ || s == Similarity.RotatedZUtmMillimetre;

                var par = new ExactMeshBoolean(new List<DMesh3> { a, b }, Ops.Union) {
                    RegionClipping = true,
                    ArrangementLinearCoplanarPairs = true, ArrangementLinearProxyCostRatio = 0
                };
                Assert.True(par.Compute(), $"{s.Name} parallel: {par.Error}");
                ResultChecks.AssertClean(par.Result);
                string hPar = MeshHash(par.Result);

                if (mustUseLinear) {
                    Assert.True(par.Arrangement.UsedLinearCoplanarPairs, $"{s.Name}: expected linear coplanar pairs");
                    Assert.True(par.Arrangement.HasActiveCoplanarPlanes, $"{s.Name}: expected active coplanar planes");
                    // Step 4 (>= 4 cert jobs) plus at least one multi-chunk Stage 5 pass (nChunks > 1).
                    Assert.True(par.Arrangement.Stage5ParallelDispatches >= 2,
                        $"{s.Name}: expected >= 2 Stage 5 parallel dispatches, got {par.Arrangement.Stage5ParallelDispatches}");
                    multiChunkFrames++;
                }

                var leg = new ExactMeshBoolean(new List<DMesh3> { a, b }, Ops.Union) {
                    RegionClipping = true,
                    ArrangementLinearCoplanarPairs = false
                };
                Assert.True(leg.Compute(), $"{s.Name} legacy: {leg.Error}");
                Assert.Equal(MeshHash(leg.Result), hPar);

                if (s == Similarity.Identity) {
                    identityHash = hPar;
                } else if (s.IsExact) {
                    DMesh3 mappedBack = Invariance.MappedBack(par.Result, s);
                    Assert.Equal(identityHash, MeshHash(mappedBack));
                    exactScaledChecked++;
                }
            }

            Assert.NotNull(identityHash);
            Assert.True(multiChunkFrames >= 8, $"expected >= 8 similarity frames to hit multi-chunk parallel Stage 5, got {multiChunkFrames}");
            Assert.True(exactScaledChecked >= 2, $"expected >= 2 non-identity 2^k scale frames, got {exactScaledChecked}");
        }

        [Fact]
        public void IndirectCentroid_ZeroAddedPoints_FiltersOff_SimilarityReuseAndDeterminism()
        {
            DMesh3 a0 = FineBox(0, 0, 0, 3, 3, 2, 3);
            DMesh3 b0 = FineBox(0.5, 0.5, 0, 3.5, 3.5, 2, 3);
            var inputs0 = new List<DMesh3> { a0, b0 };

            // (1) Standalone ExactMeshArrangement PointCount must equal ExactMeshBoolean's Arrangement.PointCount
            // across all three coplanar paths: RegionClipping=true + Linear=false (legacy coplanar_stack),
            // RegionClipping=true + Linear=true (Stage 5 active TrapMap.Locate + coplanar_stack),
            // and RegionClipping=false (coplanar_walk) — proving zero centroid points are inserted into arr.
            foreach (var cfg in new[] {
                (region: true, linear: false, label: "legacy coplanar_stack"),
                (region: true, linear: true, label: "Stage 5 active coplanar_stack"),
                (region: false, linear: false, label: "coplanar_walk")
            }) {
                var standArr = new ExactMeshArrangement(inputs0) {
                    SelfIntersections = true,
                    PreDecideCoplanar = true,
                    RecordEdgeLines = cfg.region == false,
                    RegionClipping = cfg.region,
                    LinearCoplanarPairs = cfg.linear, LinearProxyCostRatio = 0
                };
                standArr.Compute();

                var eb = new ExactMeshBoolean(inputs0, Ops.Union) {
                    RegionClipping = cfg.region,
                    ArrangementLinearCoplanarPairs = cfg.linear, ArrangementLinearProxyCostRatio = 0
                };
                Assert.True(eb.Compute(), $"{cfg.label}: {eb.Error}");
                ResultChecks.AssertClean(eb.Result);
                Assert.Equal(standArr.PointCount, eb.Arrangement.PointCount);
                if (cfg.linear)
                    Assert.True(eb.Arrangement.HasActiveCoplanarPlanes);
                string hBase = MeshHash(eb.Result);

                // Reuse: second Compute() on the same instance matches bit for bit and keeps PointCount identical.
                Assert.True(eb.Compute(), $"{cfg.label} reuse: {eb.Error}");
                Assert.Equal(hBase, MeshHash(eb.Result));
                Assert.Equal(standArr.PointCount, eb.Arrangement.PointCount);

                // Serial order adversary { 0, -1, 1 } matches parallel bit for bit.
                bool prevSerial = gParallel.SerialOnThisThread;
                int prevOrder = gParallel.SerialOrderOnThisThread;
                try {
                    foreach (int order in new[] { 0, -1, 1 }) {
                        gParallel.SerialOnThisThread = true;
                        gParallel.SerialOrderOnThisThread = order;
                        var ser = new ExactMeshBoolean(inputs0, Ops.Union) {
                            RegionClipping = cfg.region,
                            ArrangementLinearCoplanarPairs = cfg.linear, ArrangementLinearProxyCostRatio = 0
                        };
                        Assert.True(ser.Compute(), $"{cfg.label} serial({order}): {ser.Error}");
                        Assert.Equal(hBase, MeshHash(ser.Result));
                        Assert.Equal(standArr.PointCount, ser.Arrangement.PointCount);
                    }
                } finally {
                    gParallel.SerialOrderOnThisThread = prevOrder;
                    gParallel.SerialOnThisThread = prevSerial;
                }
            }

            // (2) Similarity invariance across Similarity.All() + RotatedZ + RotatedZUtmMillimetre for both legacy and Stage 5.
            var frames = Similarity.All()
                .Append(Similarity.RotatedZ)
                .Append(Similarity.RotatedZUtmMillimetre)
                .ToList();
            string identityHash = null;
            int exactChecked = 0;
            foreach (Similarity s in frames) {
                DMesh3 a = Invariance.Transformed(a0, s);
                DMesh3 b = Invariance.Transformed(b0, s);
                var finputs = new List<DMesh3> { a, b };

                var leg = new ExactMeshBoolean(finputs, Ops.Difference) {
                    RegionClipping = true,
                    ArrangementLinearCoplanarPairs = false
                };
                Assert.True(leg.Compute(), $"{s.Name} legacy: {leg.Error}");
                ResultChecks.AssertClean(leg.Result);
                string hLeg = MeshHash(leg.Result);

                var lin = new ExactMeshBoolean(finputs, Ops.Difference) {
                    RegionClipping = true,
                    ArrangementLinearCoplanarPairs = true, ArrangementLinearProxyCostRatio = 0
                };
                Assert.True(lin.Compute(), $"{s.Name} linear: {lin.Error}");
                Assert.Equal(hLeg, MeshHash(lin.Result));

                if (s == Similarity.Identity) {
                    identityHash = hLeg;
                } else if (s.IsExact) {
                    Assert.Equal(identityHash, MeshHash(Invariance.MappedBack(leg.Result, s)));
                    exactChecked++;
                }
            }
            Assert.NotNull(identityHash);
            Assert.True(exactChecked >= 2);

            // (3) Direct CoplanarTrapMap.Locate(arr, ref CentroidQuery) parity with Locate(arr, int) across all 4 outcomes:
            // Interior, Edge, Vertex, and Outside.
            var sheet = new DMesh3();
            int s0 = sheet.AppendVertex(new Vector3d(0, 0, 0));
            int s1 = sheet.AppendVertex(new Vector3d(6, 0, 0));
            int s2 = sheet.AppendVertex(new Vector3d(6, 6, 0));
            int s3 = sheet.AppendVertex(new Vector3d(0, 6, 0));
            int sc = sheet.AppendVertex(new Vector3d(3, 3, 0));
            sheet.AppendTriangle(s0, s1, sc);
            sheet.AppendTriangle(s1, s2, sc);
            sheet.AppendTriangle(s2, s3, sc);
            sheet.AppendTriangle(s3, s0, sc);

            // Additional query points on z = 0 to form triangles whose centroids hit Interior, Edge, Vertex, and Outside.
            var qmesh = new DMesh3();
            int qA = qmesh.AppendVertex(new Vector3d(9, 0, 0));
            int qB = qmesh.AppendVertex(new Vector3d(9, 6, 0));
            int qC = qmesh.AppendVertex(new Vector3d(12, 3, 0));
            qmesh.AppendTriangle(qA, qB, qC);

            var mapArr = new ExactMeshArrangement(new List<DMesh3> { sheet, qmesh });
            mapArr.Compute();
            var planeRef = CoplanarPlaneRef.FromTriangle(mapArr, 0);
            var emb = ExactMeshCoplanarPlane.CertifyEmbedding(mapArr, planeRef, new List<int> { 0, 1, 2, 3 });
            Assert.NotNull(emb);
            var trapMap = CoplanarTrapMap.Build(mapArr, emb);
            Assert.True(trapMap.BuildSucceeded);

            int p0 = mapArr.VertexPoints[0][s0];
            int p1 = mapArr.VertexPoints[0][s1];
            int p2 = mapArr.VertexPoints[0][s2];
            int p3 = mapArr.VertexPoints[0][s3];
            int pc = mapArr.VertexPoints[0][sc];
            int pqA = mapArr.VertexPoints[1][qA];
            int pqB = mapArr.VertexPoints[1][qB];
            int pqC = mapArr.VertexPoints[1][qC];

            // (p0, p1, pc) -> Interior (3, 1); (p0, p1, p2) -> centroid (4, 2) on edge (p1, pc) or interior;
            // (p0, p2, pc) -> centroid (3, 3) == vertex pc! (p0, p0, p1) -> centroid (2, 0) on boundary edge (p0, p1)!
            // (pqA, pqB, pqC) -> Outside (10, 3)!
            var queries = new[] {
                (a: p0, b: p1, c: pc, expectedKind: TrapLocationKind.Interior),
                (a: p0, b: p0, c: p1, expectedKind: TrapLocationKind.Edge),
                (a: p0, b: p2, c: pc, expectedKind: TrapLocationKind.Vertex),
                (a: pqA, b: pqB, c: pqC, expectedKind: TrapLocationKind.Outside)
            };
            int beforePts = mapArr.PointCount;
            foreach (var q in queries) {
                var cq = new ExactMeshArrangement.CentroidQuery(mapArr, q.a, q.b, q.c);
                TrapLocation locCq = trapMap.Locate(mapArr, ref cq);
                Assert.Equal(beforePts, mapArr.PointCount);
                Assert.Equal(q.expectedKind, locCq.Kind);

                ExactPoint3 ep = cq.Exact(mapArr);
                int pid = mapArr.AddPoint(ExactPoint3.Create(ep.X, ep.Y, ep.Z, ep.W));
                TrapLocation locId = trapMap.Locate(mapArr, pid);
                Assert.Equal(locId.Kind, locCq.Kind);
                Assert.Equal(locId.Triangle, locCq.Triangle);
                Assert.Equal(locId.EdgeIndex, locCq.EdgeIndex);
                Assert.Equal(locId.TriA, locCq.TriA);
                Assert.Equal(locId.TriB, locCq.TriB);
                Assert.Equal(locId.VertexId, locCq.VertexId);
                beforePts = mapArr.PointCount;
            }
        }

        [Fact]
        public void Stage5Commit4_DefaultLinearCoplanarPairsOn_BooleanArrangementAndPartition()
        {
            DMesh3 a = FineBox(0, 0, 0, 3, 3, 2, 3);
            DMesh3 b = FineBox(0.5, 0.5, 0, 3.5, 3.5, 2, 3);
            var inputs = new List<DMesh3> { a, b };

            // 1. ExactMeshArrangement defaults LinearCoplanarPairs to true, matches explicit false, and is reusable.
            var arrDef = new ExactMeshArrangement(inputs) { SelfIntersections = true, RegionClipping = true, LinearProxyCostRatio = 0 };
            Assert.True(arrDef.LinearCoplanarPairs);
            arrDef.Compute();
            Assert.True(arrDef.UsedLinearCoplanarPairs);
            Assert.True(arrDef.HasActiveCoplanarPlanes);
            string hArrDef = ArrangementHash(arrDef);

            arrDef.Compute();
            Assert.True(arrDef.UsedLinearCoplanarPairs);
            Assert.Equal(hArrDef, ArrangementHash(arrDef));

            var arrOff = new ExactMeshArrangement(inputs) { SelfIntersections = true, RegionClipping = true, LinearCoplanarPairs = false };
            arrOff.Compute();
            Assert.False(arrOff.UsedLinearCoplanarPairs);
            Assert.Equal(ArrangementHash(arrOff), hArrDef);

            // 2. ExactMeshBoolean defaults ArrangementLinearCoplanarPairs to true, matches explicit false, is reusable,
            //    and is deterministic across serial orders.
            var boolDef = new ExactMeshBoolean(inputs, Ops.Union) { ArrangementLinearProxyCostRatio = 0 };
            Assert.True(boolDef.ArrangementLinearCoplanarPairs);
            Assert.True(boolDef.Compute(), boolDef.Error);
            Assert.True(boolDef.Arrangement.UsedLinearCoplanarPairs);
            Assert.True(boolDef.Arrangement.HasActiveCoplanarPlanes);
            ResultChecks.AssertClean(boolDef.Result);
            string hBoolDef = MeshHash(boolDef.Result);

            Assert.True(boolDef.Compute(), boolDef.Error);
            Assert.True(boolDef.Arrangement.UsedLinearCoplanarPairs);
            Assert.Equal(hBoolDef, MeshHash(boolDef.Result));

            var boolOff = new ExactMeshBoolean(inputs, Ops.Union) { ArrangementLinearCoplanarPairs = false };
            Assert.True(boolOff.Compute(), boolOff.Error);
            Assert.False(boolOff.Arrangement.UsedLinearCoplanarPairs);
            Assert.Equal(MeshHash(boolOff.Result), hBoolDef);

            bool prevSerial = gParallel.SerialOnThisThread;
            int prevOrder = gParallel.SerialOrderOnThisThread;
            try {
                foreach (int order in new[] { 0, -1, 1 }) {
                    gParallel.SerialOnThisThread = true;
                    gParallel.SerialOrderOnThisThread = order;
                    var ser = new ExactMeshBoolean(inputs, Ops.Union) { ArrangementLinearProxyCostRatio = 0 };
                    Assert.True(ser.Compute(), $"serial({order}): {ser.Error}");
                    Assert.True(ser.Arrangement.UsedLinearCoplanarPairs);
                    Assert.Equal(hBoolDef, MeshHash(ser.Result));
                }
            } finally {
                gParallel.SerialOrderOnThisThread = prevOrder;
                gParallel.SerialOnThisThread = prevSerial;
            }

            // Similarity invariance on default-configured ExactMeshBoolean (with bit-identical legacy parity).
            string identityHash = null;
            int exactScaledChecked = 0;
            foreach (Similarity s in Similarity.All()) {
                var simInputs = new List<DMesh3> { Invariance.Transformed(a, s), Invariance.Transformed(b, s) };
                var simBool = new ExactMeshBoolean(simInputs, Ops.Union) { ArrangementLinearProxyCostRatio = 0 };
                Assert.True(simBool.Compute(), $"{s.Name}: {simBool.Error}");
                ResultChecks.AssertClean(simBool.Result);
                if (!s.IsRotated)
                    Assert.True(simBool.Arrangement.UsedLinearCoplanarPairs, $"{s.Name}: expected linear coplanar pairs");
                string hSim = MeshHash(simBool.Result);

                var simOff = new ExactMeshBoolean(simInputs, Ops.Union) { ArrangementLinearCoplanarPairs = false };
                Assert.True(simOff.Compute(), $"{s.Name} legacy: {simOff.Error}");
                Assert.False(simOff.Arrangement.UsedLinearCoplanarPairs);
                Assert.Equal(MeshHash(simOff.Result), hSim);

                if (s == Similarity.Identity) {
                    identityHash = hSim;
                } else if (s.IsExact) {
                    Assert.Equal(identityHash, MeshHash(Invariance.MappedBack(simBool.Result, s)));
                    exactScaledChecked++;
                }
            }
            Assert.NotNull(identityHash);
            Assert.True(exactScaledChecked >= 2);

            // 3. ExactMeshPartition defaults ArrangementLinearCoplanarPairs to true, matches explicit false, and is reusable.
            var partDef = new ExactMeshPartition(inputs) { ArrangementLinearProxyCostRatio = 0 };
            Assert.True(partDef.ArrangementLinearCoplanarPairs);
            Assert.True(partDef.Compute(), partDef.Error);
            Assert.True(partDef.RoundingClean);
            Assert.True(partDef.Arrangement.UsedLinearCoplanarPairs);
            Assert.True(partDef.Arrangement.HasActiveCoplanarPlanes);
            Assert.True(partDef.Complex.TriangleCount > 0);
            Assert.True(partDef.MaterialIds.Length > 0);
            string hPartDef = ComplexHash(partDef.Complex);

            Assert.True(partDef.Compute(), partDef.Error);
            Assert.True(partDef.Arrangement.UsedLinearCoplanarPairs);
            Assert.Equal(hPartDef, ComplexHash(partDef.Complex));

            var partOff = new ExactMeshPartition(inputs) { ArrangementLinearCoplanarPairs = false };
            Assert.True(partOff.Compute(), partOff.Error);
            Assert.False(partOff.Arrangement.UsedLinearCoplanarPairs);
            Assert.Equal(partOff.Status, partDef.Status);
            Assert.Equal(partOff.RoundingClean, partDef.RoundingClean);
            Assert.Equal(partOff.MaterialIds, partDef.MaterialIds);
            Assert.Equal(ComplexHash(partOff.Complex), hPartDef);
        }

        [Fact]
        public void SmallProxyPairFallback_TouchingBoxesAndSelfIntersect_PairsCutsAndOutputBitsMatch()
        {
            // (1) Touching-box scene: 3x3 touching FineBox(n = 3, 8 tris/face) + covering slab on z = 1.
            const int K = 3;
            var touchInputs = new List<DMesh3>(K * K + 1);
            for (int ix = 0; ix < K; ++ix)
                for (int iy = 0; iy < K; ++iy)
                    touchInputs.Add(FineBox(ix, iy, 0, ix + 1, iy + 1, 1, 3));
            touchInputs.Add(FineBox(-0.5, -0.5, 1, K + 0.5, K + 0.5, 2, 3));

            var arrLeg = new ExactMeshArrangement(touchInputs) {
                SelfIntersections = true, RegionClipping = true, LinearCoplanarPairs = false, KeepCandidatePairs = true
            };
            arrLeg.Compute();

            var arrOn = new ExactMeshArrangement(touchInputs) {
                SelfIntersections = true, RegionClipping = true, LinearCoplanarPairs = true, LinearProxyCostRatio = 0, KeepCandidatePairs = true
            };
            arrOn.Compute();

            var arrOff = new ExactMeshArrangement(touchInputs) {
                SelfIntersections = true, RegionClipping = true, LinearCoplanarPairs = true, LinearProxyCostRatio = 0, SmallProxyPairExpand = 0, KeepCandidatePairs = true
            };
            arrOff.Compute();

            var arrAll = new ExactMeshArrangement(touchInputs) {
                SelfIntersections = true, RegionClipping = true, LinearCoplanarPairs = true, LinearProxyCostRatio = 0, SmallProxyPairExpand = int.MaxValue, KeepCandidatePairs = true
            };
            arrAll.Compute();

            // Kills "expansion off" mutant: default expansion must fire on small touching-box faces and stay 0 when disabled.
            Assert.True(arrOn.UsedLinearCoplanarPairs);
            Assert.True(arrOff.UsedLinearCoplanarPairs);
            Assert.True(arrOn.SmallProxyPairsExpanded > 0, "expected small-pair expansion to fire on touching boxes");
            Assert.Equal(0, arrOff.SmallProxyPairsExpanded);
            Assert.True(arrAll.SmallProxyPairsExpanded >= arrOn.SmallProxyPairsExpanded);

            // Kills M11 (dropping inner boxes_overlap_3d(bt, bu)) and M13 (swapping handle_pair(mb, tj, ma, ti)):
            // every expanded candidate pair key (exact packed (ma_tri, mb_tri) long) must exist in legacy CandidatePairList.
            Assert.NotNull(arrLeg.CandidatePairList);
            Assert.NotNull(arrOn.CandidatePairList);
            Assert.NotNull(arrAll.CandidatePairList);
            var legPairs = new HashSet<long>(arrLeg.CandidatePairList);
            for (int i = 0; i < arrOn.CandidatePairList.Count; ++i)
                Assert.True(legPairs.Contains(arrOn.CandidatePairList[i]), $"arrOn pair {arrOn.CandidatePairList[i]} not in legacy CandidatePairList");
            for (int i = 0; i < arrAll.CandidatePairList.Count; ++i)
                Assert.True(legPairs.Contains(arrAll.CandidatePairList[i]), $"arrAll pair {arrAll.CandidatePairList[i]} not in legacy CandidatePairList");

            // SelfIntersectingPairs, IntersectingPairs (Stage 5 ON vs OFF), cut-list order, and output bits match.
            Assert.Equal(arrLeg.SelfIntersectingPairs, arrOn.SelfIntersectingPairs);
            Assert.Equal(arrOff.SelfIntersectingPairs, arrOn.SelfIntersectingPairs);
            Assert.Equal(arrOff.IntersectingPairs, arrOn.IntersectingPairs);
            Assert.Equal(arrOff.IntersectingPairs, arrAll.IntersectingPairs);
            string hLeg = ArrangementHash(arrLeg);
            Assert.Equal(hLeg, ArrangementHash(arrOn));
            Assert.Equal(hLeg, ArrangementHash(arrOff));
            Assert.Equal(hLeg, ArrangementHash(arrAll));

            // Cut-list order: both ON and OFF have identical active-plane count, strictly ascending deduplicated cut lists,
            // and every OFF cut is present in ON (OFF <= ON). A leaf pair only goes through separated() (a plane-side test),
            // so ON can record extra candidate segments; those extra segments lie outside every certified region on their
            // plane, so Pass 2A cannot change the output with them. Serial-order adversary { 0, -1, 1 } must match bit-for-bit.
            Assert.NotNull(arrOn.ActivePlaneCutLists);
            Assert.NotNull(arrOff.ActivePlaneCutLists);
            Assert.Equal(arrOff.ActivePlaneCutLists.Length, arrOn.ActivePlaneCutLists.Length);
            int nonEmptyCuts = 0;
            for (int ap = 0; ap < arrOn.ActivePlaneCutLists.Length; ++ap) {
                int[] cOn = arrOn.ActivePlaneCutLists[ap];
                int[] cOff = arrOff.ActivePlaneCutLists[ap];
                if (cOn != null) {
                    nonEmptyCuts++;
                    for (int i = 1; i < cOn.Length; ++i)
                        Assert.True(cOn[i - 1] < cOn[i], "ON cut list must be strictly ascending");
                }
                if (cOff != null) {
                    Assert.NotNull(cOn);
                    for (int i = 1; i < cOff.Length; ++i)
                        Assert.True(cOff[i - 1] < cOff[i], "OFF cut list must be strictly ascending");
                    var onSet = new HashSet<int>(cOn);
                    for (int i = 0; i < cOff.Length; ++i)
                        Assert.True(onSet.Contains(cOff[i]), $"OFF cut {cOff[i]} missing from ON cut list on plane {ap}");
                }
            }
            Assert.True(nonEmptyCuts > 0, "expected non-empty active-plane cut lists on touching-box scene");

            bool prevSerial = gParallel.SerialOnThisThread;
            int prevOrder = gParallel.SerialOrderOnThisThread;
            try {
                foreach (int order in new[] { 0, -1, 1 }) {
                    gParallel.SerialOnThisThread = true;
                    gParallel.SerialOrderOnThisThread = order;
                    var arrSer = new ExactMeshArrangement(touchInputs) {
                        SelfIntersections = true, RegionClipping = true, LinearCoplanarPairs = true, LinearProxyCostRatio = 0, KeepCandidatePairs = true
                    };
                    arrSer.Compute();
                    Assert.Equal(arrOn.SmallProxyPairsExpanded, arrSer.SmallProxyPairsExpanded);
                    Assert.Equal(arrOn.SelfIntersectingPairs, arrSer.SelfIntersectingPairs);
                    Assert.Equal(arrOn.IntersectingPairs, arrSer.IntersectingPairs);
                    Assert.Equal(hLeg, ArrangementHash(arrSer));
                    Assert.Equal(arrOn.ActivePlaneCutLists.Length, arrSer.ActivePlaneCutLists.Length);
                    for (int ap = 0; ap < arrOn.ActivePlaneCutLists.Length; ++ap)
                        Assert.Equal(arrOn.ActivePlaneCutLists[ap], arrSer.ActivePlaneCutLists[ap]);
                }
            } finally {
                gParallel.SerialOrderOnThisThread = prevOrder;
                gParallel.SerialOnThisThread = prevSerial;
            }

            // ExactMeshBoolean output bits, clean check, reuse, and 2^k scale invariance on touching boxes.
            var boolLeg = new ExactMeshBoolean(touchInputs, Ops.Union) { ArrangementLinearCoplanarPairs = false };
            Assert.True(boolLeg.Compute(), boolLeg.Error);
            ResultChecks.AssertClean(boolLeg.Result);
            string hBool = MeshHash(boolLeg.Result);

            var boolOn = new ExactMeshBoolean(touchInputs, Ops.Union) { ArrangementLinearProxyCostRatio = 0 };
            Assert.True(boolOn.Compute(), boolOn.Error);
            ResultChecks.AssertClean(boolOn.Result);
            Assert.True(boolOn.Arrangement.SmallProxyPairsExpanded > 0);
            Assert.Equal(boolLeg.SelfIntersectingPairs, boolOn.SelfIntersectingPairs);
            Assert.Equal(hBool, MeshHash(boolOn.Result));

            // Reuse: second Compute() on arrOn keeps SmallProxyPairsExpanded and hash identical;
            // running again with LinearCoplanarPairs = false resets SmallProxyPairsExpanded to 0 (kills M19);
            // running again with KeepCandidatePairs = false clears ActivePlaneCutLists to null (kills M20);
            // and switching SmallProxyPairExpand = 0 resets SmallProxyPairsExpanded to 0.
            int expandedCount = arrOn.SmallProxyPairsExpanded;
            arrOn.Compute();
            Assert.Equal(expandedCount, arrOn.SmallProxyPairsExpanded);
            Assert.NotNull(arrOn.ActivePlaneCutLists);
            Assert.Equal(hLeg, ArrangementHash(arrOn));

            arrOn.LinearCoplanarPairs = false;
            arrOn.Compute();
            Assert.False(arrOn.UsedLinearCoplanarPairs);
            Assert.Equal(0, arrOn.SmallProxyPairsExpanded);
            Assert.Equal(hLeg, ArrangementHash(arrOn));

            arrOn.LinearCoplanarPairs = true; arrOn.LinearProxyCostRatio = 0;
            arrOn.KeepCandidatePairs = false;
            arrOn.Compute();
            Assert.True(arrOn.UsedLinearCoplanarPairs);
            Assert.Equal(expandedCount, arrOn.SmallProxyPairsExpanded);
            Assert.Null(arrOn.ActivePlaneCutLists);
            Assert.Equal(hLeg, ArrangementHash(arrOn));

            arrOn.SmallProxyPairExpand = 0;
            arrOn.Compute();
            Assert.Equal(0, arrOn.SmallProxyPairsExpanded);
            Assert.Equal(hLeg, ArrangementHash(arrOn));

            // 2^k scale invariance: expansion count and mapped-back output bits are invariant under exact power-of-two scales.
            foreach (Similarity s in Similarity.All()) {
                if (!s.IsExact || s == Similarity.Identity)
                    continue;
                var scaledInputs = touchInputs.Select(m => Invariance.Transformed(m, s)).ToList();
                var scaledBool = new ExactMeshBoolean(scaledInputs, Ops.Union) { ArrangementLinearProxyCostRatio = 0 };
                Assert.True(scaledBool.Compute(), $"{s.Name}: {scaledBool.Error}");
                Assert.Equal(expandedCount, scaledBool.Arrangement.SmallProxyPairsExpanded);
                Assert.Equal(hBool, MeshHash(Invariance.MappedBack(scaledBool.Result, s)));
            }

            // (2) Self-intersecting touching-box mesh (two crossing FineBox(n = 3) appended into one mesh + slab):
            //     verifies SelfIntersectingPairs > 0 and IntersectingPairs match across legacy, ON, and OFF.
            DMesh3 selfMesh = FineBox(0, 0, 0, 2, 2, 1, 3);
            MeshEditor.Append(selfMesh, FineBox(0.5, 0.5, 0.25, 2.5, 2.5, 1.25, 3));
            var selfInputs = new List<DMesh3> { selfMesh, FineBox(-0.5, -0.5, 1, 3, 3, 2, 3) };
            var sLeg = new ExactMeshArrangement(selfInputs) { SelfIntersections = true, RegionClipping = true, LinearCoplanarPairs = false };
            var sOn = new ExactMeshArrangement(selfInputs) { SelfIntersections = true, RegionClipping = true, LinearCoplanarPairs = true, LinearProxyCostRatio = 0 };
            var sOff = new ExactMeshArrangement(selfInputs) { SelfIntersections = true, RegionClipping = true, LinearCoplanarPairs = true, LinearProxyCostRatio = 0, SmallProxyPairExpand = 0 };
            sLeg.Compute();
            sOn.Compute();
            sOff.Compute();
            Assert.True(sLeg.SelfIntersectingPairs > 0);
            Assert.True(sOn.SmallProxyPairsExpanded > 0);
            Assert.Equal(0, sOff.SmallProxyPairsExpanded);
            Assert.Equal(sLeg.SelfIntersectingPairs, sOn.SelfIntersectingPairs);
            Assert.Equal(sOff.SelfIntersectingPairs, sOn.SelfIntersectingPairs);
            Assert.Equal(sOff.IntersectingPairs, sOn.IntersectingPairs);
            Assert.Equal(ArrangementHash(sLeg), ArrangementHash(sOn));
            Assert.Equal(ArrangementHash(sOff), ArrangementHash(sOn));

            // (3) Exact threshold boundary (8 x 8 = 64): SmallProxyPairExpand = 64 expands, 63 does not (kills <= -> <).
            var twoBoxes = new List<DMesh3> { FineBox(0, 0, 0, 1, 1, 1, 3), FineBox(1, 0, 0, 2, 1, 1, 3) };
            var b64 = new ExactMeshArrangement(twoBoxes) { SelfIntersections = true, RegionClipping = true, LinearProxyCostRatio = 0, SmallProxyPairExpand = 64 };
            var b63 = new ExactMeshArrangement(twoBoxes) { SelfIntersections = true, RegionClipping = true, LinearProxyCostRatio = 0, SmallProxyPairExpand = 63 };
            b64.Compute();
            b63.Compute();
            Assert.True(b64.SmallProxyPairsExpanded > 0);
            Assert.Equal(0, b63.SmallProxyPairsExpanded);
            Assert.Equal(b63.SelfIntersectingPairs, b64.SelfIntersectingPairs);
            Assert.Equal(b63.IntersectingPairs, b64.IntersectingPairs);
            Assert.Equal(ArrangementHash(b63), ArrangementHash(b64));

            // (4) Ring case (64-tri fan caps): small-pair fallback must NEVER trigger.
            DMesh3 cylA = ZCappedCylinder(64, 0.5, 0.0, 1.0);
            DMesh3 cylB = new DMesh3(cylA);
            MeshTransforms.Translate(cylB, new Vector3d(0.25, 0, 0));
            var cylArr = new ExactMeshArrangement(new List<DMesh3> { cylA, cylB }) { SelfIntersections = true, RegionClipping = true, LinearProxyCostRatio = 0 };
            cylArr.Compute();
            Assert.True(cylArr.UsedLinearCoplanarPairs);
            Assert.Equal(0, cylArr.SmallProxyPairsExpanded);

            // (5) Multi-component same-plane safety (kills using cA.Triangles.Count instead of cA.PlaneMeshTriCount):
            //     Mesh A has a connected 154-tri U-shaped sheet on z = 0 spanning [0, 9] x [0, 9] with a bay at [3, 6] x [0, 2],
            //     plus a disjoint 8-tri island on z = 0 inside the bay at [3.5, 5.5] x [0.25, 1.75].
            //     Mesh B's perpendicular 8-tri face on y = 1 crosses both arms of the U AND the island (162 * 8 = 1296 > 512,
            //     whereas island alone is 8 * 8 = 64 <= 512). Gating on PlaneMeshTriCount prevents half-expand / half-walk
            //     duplicate pairs and double-counted IntersectingPairs.
            DMesh3 multiA = new DMesh3();
            int[,] gv = new int[10, 10];
            for (int ix = 0; ix <= 9; ++ix)
                for (int iy = 0; iy <= 9; ++iy)
                    gv[ix, iy] = multiA.AppendVertex(new Vector3d(ix, iy, 0));
            for (int ix = 0; ix < 9; ++ix)
                for (int iy = 0; iy < 9; ++iy) {
                    if (ix >= 3 && ix < 6 && iy < 2)
                        continue; // bay for the disjoint small island
                    multiA.AppendTriangle(gv[ix, iy], gv[ix + 1, iy], gv[ix + 1, iy + 1]);
                    multiA.AppendTriangle(gv[ix, iy], gv[ix + 1, iy + 1], gv[ix, iy + 1]);
                }
            MeshEditor.Append(multiA, FineBox(3.5, 0.25, 0, 5.5, 1.75, 1, 3)); // 8-tri face on z = 0 inside the U's bay
            DMesh3 crossB = FineBox(0.5, 1.0, -0.5, 8.5, 2.0, 0.5, 3); // y = 1 face (8 tris) crosses both U arms and the island
            var mcInputs = new List<DMesh3> { multiA, crossB };
            var mcLeg = new ExactMeshArrangement(mcInputs) { SelfIntersections = true, RegionClipping = true, LinearCoplanarPairs = false };
            var mcOn = new ExactMeshArrangement(mcInputs) { SelfIntersections = true, RegionClipping = true, LinearCoplanarPairs = true, LinearProxyCostRatio = 0 };
            var mcOff = new ExactMeshArrangement(mcInputs) { SelfIntersections = true, RegionClipping = true, LinearCoplanarPairs = true, LinearProxyCostRatio = 0, SmallProxyPairExpand = 0 };
            mcLeg.Compute();
            mcOn.Compute();
            mcOff.Compute();
            Assert.Equal(mcLeg.SelfIntersectingPairs, mcOn.SelfIntersectingPairs);
            Assert.Equal(mcOff.SelfIntersectingPairs, mcOn.SelfIntersectingPairs);
            Assert.Equal(mcOff.IntersectingPairs, mcOn.IntersectingPairs);
            Assert.Equal(ArrangementHash(mcLeg), ArrangementHash(mcOn));
            Assert.Equal(ArrangementHash(mcOff), ArrangementHash(mcOn));
        }
    }
}
