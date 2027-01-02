using System;
using System.Collections.Generic;
using System.Linq;
using Xunit;
using g3;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Procedural tests for the three-stage exact slicing pipeline in <see cref="MeshSlicer"/>:
    /// Stage 1 (bit-equal seam joining), Stage 2 (turning clearly outside closed negative parts),
    /// and Stage 3 (exact 2D overlap resolution, single rounding, and post-rounding crossing checks).
    /// </summary>
    public class MeshSlicerThreeStageTests
    {
        private static DMesh3 MakeBox(
            double x0, double y0, double z0,
            double x1, double y1, double z1,
            bool inward = false,
            bool noSharedVertices = false)
        {
            Vector3d c = new Vector3d(0.5 * (x0 + x1), 0.5 * (y0 + y1), 0.5 * (z0 + z1));
            Vector3d ext = new Vector3d(0.5 * (x1 - x0), 0.5 * (y1 - y0), 0.5 * (z1 - z0));
            DMesh3 m = new TrivialBox3Generator {
                Box = new Box3d(c, ext),
                NoSharedVertices = noSharedVertices
            }.Generate().MakeDMesh();
            if (inward)
                m.ReverseOrientation();
            return m;
        }

        private static DMesh3 MakePrism((double x, double y)[] verts, double z0, double z1, bool inward = false)
        {
            var m = new DMesh3();
            int n = verts.Length;
            int[] bot = new int[n];
            int[] top = new int[n];
            for (int i = 0; i < n; ++i) {
                bot[i] = m.AppendVertex(new Vector3d(verts[i].x, verts[i].y, z0));
                top[i] = m.AppendVertex(new Vector3d(verts[i].x, verts[i].y, z1));
            }
            // Side quads
            for (int i = 0; i < n; ++i) {
                int j = (i + 1) % n;
                m.AppendTriangle(bot[i], bot[j], top[j]);
                m.AppendTriangle(bot[i], top[j], top[i]);
            }
            // Fan caps from last vertex (all test prisms are star-shaped from their last vertex)
            int anchor = n - 1;
            for (int i = 0; i < n - 2; ++i) {
                m.AppendTriangle(bot[anchor], bot[i + 1], bot[i]);
                m.AppendTriangle(top[anchor], top[i], top[i + 1]);
            }
            if (inward)
                m.ReverseOrientation();
            return m;
        }

        private static DMesh3 MakeMidRingPrism((double x, double y)[] verts, double z0, double zMid, double z1, bool inward = false, int capAnchorIdx = -1)
        {
            var m = new DMesh3();
            int n = verts.Length;
            int[] bot = new int[n];
            int[] mid = new int[n];
            int[] top = new int[n];
            for (int i = 0; i < n; ++i) {
                bot[i] = m.AppendVertex(new Vector3d(verts[i].x, verts[i].y, z0));
                mid[i] = m.AppendVertex(new Vector3d(verts[i].x, verts[i].y, zMid));
                top[i] = m.AppendVertex(new Vector3d(verts[i].x, verts[i].y, z1));
            }
            for (int i = 0; i < n; ++i) {
                int j = (i + 1) % n;
                m.AppendTriangle(bot[i], bot[j], mid[j]);
                m.AppendTriangle(bot[i], mid[j], mid[i]);
                m.AppendTriangle(mid[i], mid[j], top[j]);
                m.AppendTriangle(mid[i], top[j], top[i]);
            }
            int anchor = capAnchorIdx >= 0 ? capAnchorIdx : n - 1;
            for (int k = 1; k < n - 1; ++k) {
                int i = (anchor + k) % n;
                int j = (anchor + k + 1) % n;
                m.AppendTriangle(bot[anchor], bot[j], bot[i]);
                m.AppendTriangle(top[anchor], top[i], top[j]);
            }
            if (inward)
                m.ReverseOrientation();
            return m;
        }

        private static DMesh3 Combine(params DMesh3[] parts)
        {
            var m = new DMesh3();
            foreach (DMesh3 p in parts)
                MeshEditor.Append(m, p);
            return m;
        }

        private static void AssertValidClosedLayer(SliceLayer2d layer)
        {
            Assert.Empty(layer.OpenChains);
            Assert.True(MathUtil.IsFinite(layer.Area));
            double sum = 0.0;
            foreach (GeneralPolygon2d gp in layer.Polygons) {
                Assert.True(gp.Outer.VertexCount >= 3);
                Assert.False(gp.Outer.IsClockwise);
                foreach (Vector2d v in gp.Outer.Vertices)
                    Assert.True(MathUtil.IsFinite(v.x) && MathUtil.IsFinite(v.y));
                foreach (Polygon2d h in gp.Holes) {
                    Assert.True(h.VertexCount >= 3);
                    Assert.True(h.IsClockwise);
                    foreach (Vector2d v in h.Vertices)
                        Assert.True(MathUtil.IsFinite(v.x) && MathUtil.IsFinite(v.y));
                }
                sum += gp.Area;
            }
            Assert.Equal(sum, layer.Area, 8);
        }

        // ---- Stage 1: Bit-equal 3D seams ----

        [Fact]
        public void Stage1_BitEqualAndSignedZeroSeams_CloseCleanly()
        {
            DMesh3 m = MakeBox(-2, -3, 0, 2, 3, 10, noSharedVertices: true);
            // Replace +0.0 coordinates on half of the triangles with -0.0 to verify -0.0 == +0.0 seam matching.
            foreach (int vid in m.VertexIndices()) {
                Vector3d p = m.GetVertex(vid);
                if ((vid & 1) != 0) {
                    if (p.z == 0.0) p.z = -0.0;
                }
                m.SetVertex(vid, p);
            }
            // Also split an interior seam at x == 0 with +0.0 on left half and -0.0 on right half.
            DMesh3 splitCube = MakeBox(-5, 0, 0, 5, 10, 10);
            // Cut along x = 0 by building two open half-boxes whose seam lies on x = +0.0 and x = -0.0.
            var twoHalves = new DMesh3();
            double[] xSign = { 0.0, -0.0 };
            // Left half: x in [-5, +0.0], open on x = 0 face
            DMesh3 left = MakeBox(-5, 0, 0, 0, 10, 10, noSharedVertices: true);
            foreach (int tid in left.TriangleIndices().ToArray()) {
                Index3i t = left.GetTriangle(tid);
                if (left.GetVertex(t.a).x == 0.0 && left.GetVertex(t.b).x == 0.0 && left.GetVertex(t.c).x == 0.0)
                    left.RemoveTriangle(tid, bRemoveIsolatedVertices: true);
            }
            // Right half: x in [-0.0, 5], open on x = 0 face, with -0.0 on all seam vertices
            DMesh3 right = MakeBox(0, 0, 0, 5, 10, 10, noSharedVertices: true);
            foreach (int tid in right.TriangleIndices().ToArray()) {
                Index3i t = right.GetTriangle(tid);
                if (right.GetVertex(t.a).x == 0.0 && right.GetVertex(t.b).x == 0.0 && right.GetVertex(t.c).x == 0.0)
                    right.RemoveTriangle(tid, bRemoveIsolatedVertices: true);
            }
            foreach (int vid in right.VertexIndices()) {
                Vector3d p = right.GetVertex(vid);
                if (p.x == 0.0) p.x = xSign[1];
                right.SetVertex(vid, p);
            }
            MeshEditor.Append(twoHalves, left);
            MeshEditor.Append(twoHalves, right);

            var slicer = new MeshSlicer(twoHalves) { SliceHeights = new[] { 2.5, 5.0, 7.5 } };
            Assert.Equal(MeshSlicerStatus.Success, slicer.Compute());
            Assert.Equal(0, slicer.OpenSliceCount);
            Assert.Equal(0, slicer.TurnedPartCount);
            foreach (SliceLayer2d layer in slicer.Layers) {
                AssertValidClosedLayer(layer);
                Assert.Single(layer.Polygons);
                Assert.Empty(layer.Polygons[0].Holes);
                Assert.Equal(100.0, layer.Area, 9);
            }

            // Also verify plain NoSharedVertices box closes cleanly.
            var s2 = new MeshSlicer(m) { SliceHeights = new[] { 5.0 } };
            Assert.Equal(MeshSlicerStatus.Success, s2.Compute());
            AssertValidClosedLayer(s2.Layers[0]);
            Assert.Equal(24.0, s2.Layers[0].Area, 9);
        }

        [Fact]
        public void Stage1_OneUlpGapAtSeam_IsNotWeldedAndWarns()
        {
            DMesh3 left = MakeBox(-5, 0, 0, 0, 10, 10);
            foreach (int tid in left.TriangleIndices().ToArray()) {
                Index3i t = left.GetTriangle(tid);
                if (left.GetVertex(t.a).x == 0.0 && left.GetVertex(t.b).x == 0.0 && left.GetVertex(t.c).x == 0.0)
                    left.RemoveTriangle(tid, bRemoveIsolatedVertices: true);
            }
            DMesh3 right = MakeBox(0, 0, 0, 5, 10, 10);
            foreach (int tid in right.TriangleIndices().ToArray()) {
                Index3i t = right.GetTriangle(tid);
                if (right.GetVertex(t.a).x == 0.0 && right.GetVertex(t.b).x == 0.0 && right.GetVertex(t.c).x == 0.0)
                    right.RemoveTriangle(tid, bRemoveIsolatedVertices: true);
            }
            // Shift seam vertices on right half by 1 ULP away from 1.0 (after translating by +1 so ULP is ~2.22e-16).
            MeshTransforms.Translate(left, new Vector3d(1, 0, 0));
            MeshTransforms.Translate(right, new Vector3d(1, 0, 0));
            double onePlusUlp = BitConverter.Int64BitsToDouble(BitConverter.DoubleToInt64Bits(1.0) + 1);
            foreach (int vid in right.VertexIndices()) {
                Vector3d p = right.GetVertex(vid);
                if (p.x == 1.0) p.x = onePlusUlp;
                right.SetVertex(vid, p);
            }

            DMesh3 mesh = Combine(left, right);
            var slicer = new MeshSlicer(mesh) { SliceHeights = new[] { 5.0 } };
            Assert.Equal(MeshSlicerStatus.OpenOrNonManifoldSlice, slicer.Compute());
            Assert.True(slicer.OpenSliceCount > 0);
            Assert.NotEmpty(slicer.Layers[0].OpenChains);
        }

        [Fact]
        public void Stage1_FourBoundaryEdgesAtSharedSeam_ClearPerComponentPairing_Closes()
        {
            // Two distinct side-by-side boxes each split along a UV seam at their shared vertical edge (5, 0, z):
            // each box is its own mesh-connected component (with one internal open seam along x = 5, y = 0),
            // contributing exactly one +1 and one -1 boundary edge at (5,0,0)-(5,0,10).
            DMesh3 boxA = MakeBox(0, 0, 0, 5, 10, 10);
            DMesh3 boxB = MakeBox(5, 0, 0, 10, 10, 10);
            // Split the shared edge (5,0,0)-(5,0,10) in both boxes by duplicating its two vertices on one adjacent face.
            DMesh3 SplitEdgeOnBox(DMesh3 b, double faceCoordX)
            {
                DMesh3 copy = new DMesh3();
                var vMap = new Dictionary<int, int>();
                var vMapFace = new Dictionary<int, int>();
                foreach (int tid in b.TriangleIndices()) {
                    Index3i t = b.GetTriangle(tid);
                    Vector3d pa = b.GetVertex(t.a), pb = b.GetVertex(t.b), pc = b.GetVertex(t.c);
                    bool onFace = (pa.x == faceCoordX && pb.x == faceCoordX && pc.x == faceCoordX);
                    int AddV(int oldV)
                    {
                        if (onFace && b.GetVertex(oldV).y == 0.0) {
                            if (!vMapFace.TryGetValue(oldV, out int fv)) {
                                fv = copy.AppendVertex(b.GetVertex(oldV));
                                vMapFace[oldV] = fv;
                            }
                            return fv;
                        }
                        if (!vMap.TryGetValue(oldV, out int nv)) {
                            nv = copy.AppendVertex(b.GetVertex(oldV));
                            vMap[oldV] = nv;
                        }
                        return nv;
                    }
                    copy.AppendTriangle(AddV(t.a), AddV(t.b), AddV(t.c));
                }
                return copy;
            }

            DMesh3 mesh = Combine(SplitEdgeOnBox(boxA, 5.0), SplitEdgeOnBox(boxB, 5.0));
            var slicer = new MeshSlicer(mesh) { SliceHeights = new[] { 5.0 } };
            Assert.Equal(MeshSlicerStatus.Success, slicer.Compute());
            AssertValidClosedLayer(slicer.Layers[0]);
            Assert.Equal(100.0, slicer.Layers[0].Area, 9);
        }

        [Fact]
        public void Stage1_AmbiguousThreeWaySeam_KeepsOpenChainAndWarning()
        {
            // Three open sheets meeting along the same vertical edge (0,0,0)-(0,0,10) -> 3 boundary edges -> ambiguous.
            var m = new DMesh3();
            void AddQuad(Vector3d a, Vector3d b, Vector3d c, Vector3d d)
            {
                int va = m.AppendVertex(a), vb = m.AppendVertex(b), vc = m.AppendVertex(c), vd = m.AppendVertex(d);
                m.AppendTriangle(va, vb, vc);
                m.AppendTriangle(va, vc, vd);
            }
            AddQuad(new Vector3d(0, 0, 0), new Vector3d(5, 0, 0), new Vector3d(5, 0, 10), new Vector3d(0, 0, 10));
            AddQuad(new Vector3d(0, 0, 0), new Vector3d(0, 5, 0), new Vector3d(0, 5, 10), new Vector3d(0, 0, 10));
            AddQuad(new Vector3d(0, 0, 0), new Vector3d(-5, -5, 0), new Vector3d(-5, -5, 10), new Vector3d(0, 0, 10));

            var slicer = new MeshSlicer(m) { SliceHeights = new[] { 5.0 } };
            Assert.Equal(MeshSlicerStatus.OpenOrNonManifoldSlice, slicer.Compute());
            Assert.Equal(1, slicer.OpenSliceCount);
            Assert.NotEmpty(slicer.Layers[0].OpenChains);
        }

        // ---- Stage 2: Turned parts, cavities, unclear border, and limits ----

        [Fact]
        public void Stage2_ProtrudingTurnedPart_AboveClearBorder_TurnsAndUnites()
        {
            // Outward box [0,10]^3 + inward bar [9.9,20]x[4,6]x[4,6]:
            // total area = 88.8, inside surface = 4 (x=9.9) + 0.8 (overlap strips) = 4.8 -> outsideFraction = 94.6% >= 0.9375.
            DMesh3 m = Combine(
                MakeBox(0, 0, 0, 10, 10, 10),
                MakeBox(9.9, 4, 4, 20, 6, 6, inward: true));
            var slicer = new MeshSlicer(m) { SliceHeights = new[] { 5.0 } };
            Assert.Equal(MeshSlicerStatus.Success, slicer.Compute());
            Assert.Equal(1, slicer.TurnedPartCount);
            AssertValidClosedLayer(slicer.Layers[0]);
            Assert.Single(slicer.Layers[0].Polygons);
            Assert.Empty(slicer.Layers[0].Polygons[0].Holes);
            Assert.Equal(120.0, slicer.Layers[0].Area, 9);
        }

        [Fact]
        public void Stage2_UnclearHalfInHalfOutTurnedBox_LeavesUnchangedAndWarns()
        {
            // Outward box [0,10]^3 + inward box [5,15]x[0,10]x[0,10]: 50% outside -> strictly in (0.0625, 0.9375) -> unclear.
            DMesh3 m = Combine(
                MakeBox(0, 0, 0, 10, 10, 10),
                MakeBox(5, 0, 0, 15, 10, 10, inward: true));
            var slicer = new MeshSlicer(m) { SliceHeights = new[] { 5.0 } };
            Assert.Equal(MeshSlicerStatus.CompletedWithWarnings, slicer.Compute());
            Assert.Equal(0, slicer.TurnedPartCount);
            Assert.False(string.IsNullOrWhiteSpace(slicer.Error));
            Assert.Contains("unclear orientation", slicer.Error, StringComparison.OrdinalIgnoreCase);
            AssertValidClosedLayer(slicer.Layers[0]);
            // Left unchanged as inward: cancels [5,10]x[0,10], leaving [0,5]x[0,10] of area 50.
            Assert.Single(slicer.Layers[0].Polygons);
            Assert.Equal(50.0, slicer.Layers[0].Area, 9);
        }

        [Fact]
        public void Stage2_RealCavityAndThroughHole_BelowClearBorder_StayCavities()
        {
            // Real flush through-bore [3,7]x[3,7]x[0,10] inside [0,10]^3: 0% outside (<= 0.0625) -> stays cavity with Success.
            DMesh3 flushBore = Combine(
                MakeBox(0, 0, 0, 10, 10, 10),
                MakeBox(3, 3, 0, 7, 7, 10, inward: true));
            var sFlush = new MeshSlicer(flushBore) { SliceHeights = new[] { 5.0 } };
            Assert.Equal(MeshSlicerStatus.Success, sFlush.Compute());
            Assert.Equal(0, sFlush.TurnedPartCount);
            AssertValidClosedLayer(sFlush.Layers[0]);
            Assert.Single(sFlush.Layers[0].Polygons);
            Assert.Single(sFlush.Layers[0].Polygons[0].Holes);
            Assert.Equal(84.0, sFlush.Layers[0].Area, 9);

            // Protruding through-hole [3,7]x[3,7]x[-1,11] sticks 28.6% outside [0,10]^3 (> 0.0625): left unchanged with warning.
            DMesh3 protrudingBore = Combine(
                MakeBox(0, 0, 0, 10, 10, 10),
                MakeBox(3, 3, -1, 7, 7, 11, inward: true));
            var sProt = new MeshSlicer(protrudingBore) { SliceHeights = new[] { 5.0 } };
            Assert.Equal(MeshSlicerStatus.CompletedWithWarnings, sProt.Compute());
            Assert.Equal(0, sProt.TurnedPartCount);
            Assert.Contains("unclear orientation", sProt.Error, StringComparison.OrdinalIgnoreCase);
            AssertValidClosedLayer(sProt.Layers[0]);
            Assert.Single(sProt.Layers[0].Polygons);
            Assert.Single(sProt.Layers[0].Polygons[0].Holes);
            Assert.Equal(84.0, sProt.Layers[0].Area, 9);
        }

        [Fact]
        public void Stage2_InsideOutHollowSolidOverlappingSolid_ReversesBothShellsAndUnites()
        {
            // Inside-out hollow box ([0,10]^3 inward with [3,7]^3 outward cavity) overlapping an outward peg [9.95,25]x[4,6]x[4,6].
            // Outer inward shell is >99% outside the peg (>= 0.9375) -> turns outward; its enclosed cavity reverses to inward;
            // the outward peg has only 4.4/128.4 = 3.4% inside the flipped host (<= 0.0625) -> stays positive (TurnedPartCount == 2).
            DMesh3 m = Combine(
                MakeBox(0, 0, 0, 10, 10, 10, inward: true),
                MakeBox(3, 3, 3, 7, 7, 7, inward: false),
                MakeBox(9.95, 4, 4, 25, 6, 6, inward: false));
            var slicer = new MeshSlicer(m) { SliceHeights = new[] { 5.0 } };
            Assert.Equal(MeshSlicerStatus.Success, slicer.Compute());
            Assert.Equal(2, slicer.TurnedPartCount);
            AssertValidClosedLayer(slicer.Layers[0]);
            Assert.Single(slicer.Layers[0].Polygons);
            Assert.Single(slicer.Layers[0].Polygons[0].Holes);
            // [0,10]^2 (100) + [10,25]x[4,6] (30) - cavity [3,7]^2 (16) = 114.
            Assert.Equal(114.0, slicer.Layers[0].Area, 9);
        }

        [Fact]
        public void Stage2_DoubledCavity_StaysCavityWithoutCancelling()
        {
            // Outer box [0,10]^3 + TWO identical inward cavities [2,8]^3: neither cavity may flip positive;
            // the doubled bore has winding 1 - 2 = -1 (dropped), so CompletedWithWarnings is reported while area stays 64.
            DMesh3 m = Combine(
                MakeBox(0, 0, 0, 10, 10, 10),
                MakeBox(2, 2, 2, 8, 8, 8, inward: true),
                MakeBox(2, 2, 2, 8, 8, 8, inward: true));
            var slicer = new MeshSlicer(m) { SliceHeights = new[] { 5.0 } };
            Assert.Equal(MeshSlicerStatus.CompletedWithWarnings, slicer.Compute());
            Assert.Equal(0, slicer.TurnedPartCount);
            Assert.Contains("negative-winding", slicer.Error, StringComparison.OrdinalIgnoreCase);
            AssertValidClosedLayer(slicer.Layers[0]);
            Assert.Single(slicer.Layers[0].Polygons);
            Assert.Single(slicer.Layers[0].Polygons[0].Holes);
            Assert.Equal(64.0, slicer.Layers[0].Area, 9);
        }

        [Fact]
        public void Stage2_DocumentedLimit_TurnedPartFullyInsideAnother_CountsAsCavity()
        {
            DMesh3 m = Combine(
                MakeBox(0, 0, 0, 10, 10, 10),
                MakeBox(2, 2, 2, 8, 8, 8, inward: true));
            var slicer = new MeshSlicer(m) { SliceHeights = new[] { 5.0 } };
            Assert.Equal(MeshSlicerStatus.Success, slicer.Compute());
            Assert.Equal(0, slicer.TurnedPartCount);
            AssertValidClosedLayer(slicer.Layers[0]);
            Assert.Single(slicer.Layers[0].Polygons);
            Assert.Single(slicer.Layers[0].Polygons[0].Holes);
            Assert.Equal(64.0, slicer.Layers[0].Area, 9);
        }

        // ---- Stage 3: One exclusive test per trigger condition (bits 0..4) ----

        /// <summary>
        /// Trigger condition 0 (proper edge crossing with every vertex AND every sub-edge midpoint strictly outside the other ring):
        /// shifted crossed bars [0,10]x[4,6] and [0.5,1.5]x[0,14]. Exclusively triggers condition 0 (bits 1..4 are all false).
        /// </summary>
        private static DMesh3 BuildTrigger0CrossedBars() => Combine(
            MakeBox(0, 4, 0, 10, 6, 10),
            MakeBox(0.5, 0, 0, 1.5, 14, 10));

        [Fact]
        public void Stage3_Trigger0_ProperEdgeCrossing_CrossedBars_UnitesToSinglePolygon()
        {
            var slicer = new MeshSlicer(BuildTrigger0CrossedBars()) { SliceHeights = new[] { 5.0 } };
            Assert.Equal(MeshSlicerStatus.Success, slicer.Compute());
            AssertValidClosedLayer(slicer.Layers[0]);
            Assert.Single(slicer.Layers[0].Polygons);
            Assert.Empty(slicer.Layers[0].Polygons[0].Holes);
            // 10*2 + 1*14 - 1*2 = 32.0
            Assert.Equal(32.0, slicer.Layers[0].Area, 9);
        }

        [Fact]
        public void Stage3_Trigger0_SelfCrossingSingleRing_BowtiePrism_ResolvesSimplePositiveLobe()
        {
            // Asymmetric closed bowtie prism (0,0)-(10,0)-(0,6)-(2,6): crosses at (5/3, 5).
            // Positive lower lobe area = 25, negative upper lobe (w = -1, area = -1) is dropped with warning.
            DMesh3 bowtie = MakePrism(new[] { (0.0, 0.0), (10.0, 0.0), (0.0, 6.0), (2.0, 6.0) }, 0, 10);
            var slicer = new MeshSlicer(bowtie) { SliceHeights = new[] { 5.0 } };
            Assert.Equal(MeshSlicerStatus.CompletedWithWarnings, slicer.Compute());
            Assert.Contains("negative-winding", slicer.Error, StringComparison.OrdinalIgnoreCase);
            AssertValidClosedLayer(slicer.Layers[0]);
            Assert.Single(slicer.Layers[0].Polygons);
            Assert.Empty(slicer.Layers[0].Polygons[0].Holes);
            Assert.Equal(25.0, slicer.Layers[0].Area, 9);
        }

        /// <summary>Trigger condition 1 (partial overlap with zero proper edge crossings): notched square + vertex-crossing kite.</summary>
        private static DMesh3 BuildTrigger1VertexOnlyOverlap()
        {
            // A: [0,10]^2 with triangular notch cut out of left edge at (5,5); area = 75.
            DMesh3 a = MakePrism(new[] { (0.0, 0.0), (10.0, 0.0), (10.0, 10.0), (0.0, 10.0), (5.0, 5.0) }, 0, 10);
            // B: kite (-4,5)-(0,0)-(8,5)-(0,10); area = 60. Edges meet A only at vertices (0,0) and (0,10),
            // with (8,5) strictly inside A and (-4,5) strictly outside A -> zero proper edge crossings!
            DMesh3 b = MakePrism(new[] { (-4.0, 5.0), (0.0, 0.0), (8.0, 5.0), (0.0, 10.0) }, 0, 10);
            return Combine(a, b);
        }

        [Fact]
        public void Stage3_Trigger1_PartialOverlapWithoutProperCrossing_UnitesToSinglePolygon()
        {
            var slicer = new MeshSlicer(BuildTrigger1VertexOnlyOverlap()) { SliceHeights = new[] { 5.0 } };
            Assert.Equal(MeshSlicerStatus.Success, slicer.Compute());
            AssertValidClosedLayer(slicer.Layers[0]);
            Assert.Single(slicer.Layers[0].Polygons);
            Assert.Empty(slicer.Layers[0].Polygons[0].Holes);
            Assert.Equal(120.0, slicer.Layers[0].Area, 9);
        }

        /// <summary>Trigger condition 2 (same-sign nesting): nested outward boxes 2 to 4 deep.</summary>
        private static DMesh3 BuildTrigger2NestedOutward4Deep() => Combine(
            MakeBox(0, 0, 0, 20, 20, 10),
            MakeBox(2, 2, 0, 18, 18, 10),
            MakeBox(4, 4, 0, 16, 16, 10),
            MakeBox(6, 6, 0, 14, 14, 10));

        [Fact]
        public void Stage3_Trigger2_SameSignNesting_FourDeepOutwardBoxes_UnitesToOuterPolygon()
        {
            var slicer = new MeshSlicer(BuildTrigger2NestedOutward4Deep()) { SliceHeights = new[] { 5.0 } };
            Assert.Equal(MeshSlicerStatus.Success, slicer.Compute());
            AssertValidClosedLayer(slicer.Layers[0]);
            Assert.Single(slicer.Layers[0].Polygons);
            Assert.Empty(slicer.Layers[0].Polygons[0].Holes);
            Assert.Equal(400.0, slicer.Layers[0].Area, 9);
        }

        /// <summary>Trigger condition 3 (top-level negative ring): protruding through-hole cavity sliced above host.</summary>
        private static DMesh3 BuildTrigger3TopLevelNegativeRing() => Combine(
            MakeBox(0, 0, 0, 10, 10, 10),
            MakeBox(3, 3, -1, 7, 7, 11, inward: true));

        [Fact]
        public void Stage3_Trigger3_TopLevelNegativeRing_ProtrudingCavityAboveHost_YieldsEmptyLayer()
        {
            var slicer = new MeshSlicer(BuildTrigger3TopLevelNegativeRing()) { SliceHeights = new[] { 10.5 } };
            Assert.Equal(MeshSlicerStatus.CompletedWithWarnings, slicer.Compute());
            Assert.Equal(0, slicer.TurnedPartCount);
            Assert.Contains("negative-winding", slicer.Error, StringComparison.OrdinalIgnoreCase);
            AssertValidClosedLayer(slicer.Layers[0]);
            Assert.Empty(slicer.Layers[0].Polygons);
            Assert.Equal(0.0, slicer.Layers[0].Area, 9);
        }

        // ---- PR 4843 Review Scenes (added before fixing) ----

        [Fact]
        public void Review1_TurnedPegStickingOut33Percent_LeavesUnchangedAndWarns()
        {
            // Host box [4,14]^3, peg [7,11]^2 x [8,18] stored inside out (~33% of surface outside).
            // Must NOT return Success: left unchanged and flagged CompletedWithWarnings (both unclear part and negative winding).
            DMesh3 m = Combine(
                MakeBox(4, 4, 4, 14, 14, 14),
                MakeBox(7, 7, 8, 11, 11, 18, inward: true));
            var slicer = new MeshSlicer(m) { SliceHeights = new[] { 13.5, 14.5 } };
            Assert.Equal(MeshSlicerStatus.CompletedWithWarnings, slicer.Compute());
            Assert.Equal(0, slicer.TurnedPartCount);
            Assert.Contains("unclear orientation", slicer.Error, StringComparison.OrdinalIgnoreCase);
            Assert.Contains("negative-winding", slicer.Error, StringComparison.OrdinalIgnoreCase);
            AssertValidClosedLayer(slicer.Layers[0]);
            AssertValidClosedLayer(slicer.Layers[1]);
            Assert.Equal(84.0, slicer.Layers[0].Area, 9);
            Assert.Equal(0.0, slicer.Layers[1].Area, 9);
        }

        [Fact]
        public void Review2_CorrectPegStickingOut42PercentInTurnedHost_LeavesPegUnchangedAndWarns()
        {
            // Inside-out host box [4,14]^3, correct peg [7,11]^2 x [8,18] (~42% outside, ~58% inside).
            // Host turns outward, peg is unclear -> left positive (TurnedPartCount == 1), CompletedWithWarnings, z=14.5 keeps 16.
            DMesh3 m = Combine(
                MakeBox(4, 4, 4, 14, 14, 14, inward: true),
                MakeBox(7, 7, 8, 11, 11, 18, inward: false));
            var slicer = new MeshSlicer(m) { SliceHeights = new[] { 13.5, 14.5 } };
            Assert.Equal(MeshSlicerStatus.CompletedWithWarnings, slicer.Compute());
            Assert.Equal(1, slicer.TurnedPartCount);
            Assert.Contains("unclear orientation", slicer.Error, StringComparison.OrdinalIgnoreCase);
            AssertValidClosedLayer(slicer.Layers[0]);
            AssertValidClosedLayer(slicer.Layers[1]);
            Assert.Equal(100.0, slicer.Layers[0].Area, 9);
            Assert.Equal(16.0, slicer.Layers[1].Area, 9);
        }

        [Fact]
        public void Review3a_TwoSleevesWithOneSharedBore_Gives180WithHole()
        {
            // Two concentric sleeves [4,14]^2 and [2,16]^2, both carrying the same bore [7,11]^2.
            DMesh3 m = Combine(
                MakeBox(4, 4, 0, 14, 14, 10),
                MakeBox(7, 7, 0, 11, 11, 10, inward: true),
                MakeBox(2, 2, 0, 16, 16, 10),
                MakeBox(7, 7, 0, 11, 11, 10, inward: true));
            var slicer = new MeshSlicer(m) { SliceHeights = new[] { 5.0 } };
            Assert.Equal(MeshSlicerStatus.Success, slicer.Compute());
            AssertValidClosedLayer(slicer.Layers[0]);
            Assert.Single(slicer.Layers[0].Polygons);
            Assert.Single(slicer.Layers[0].Polygons[0].Holes);
            Assert.Equal(180.0, slicer.Layers[0].Area, 9);
        }

        [Fact]
        public void Review3b_TwoOverlappingHollowBoxesWithOneCommonCavity_Gives104WithHole()
        {
            // Two overlapping hollow boxes [0,10]x[0,10] and [2,12]x[0,10] sharing cavity [3,7]x[3,7].
            DMesh3 m = Combine(
                MakeBox(0, 0, 0, 10, 10, 10),
                MakeBox(3, 3, 0, 7, 7, 10, inward: true),
                MakeBox(2, 0, 0, 12, 10, 10),
                MakeBox(3, 3, 0, 7, 7, 10, inward: true));
            var slicer = new MeshSlicer(m) { SliceHeights = new[] { 5.0 } };
            Assert.Equal(MeshSlicerStatus.Success, slicer.Compute());
            AssertValidClosedLayer(slicer.Layers[0]);
            Assert.Single(slicer.Layers[0].Polygons);
            Assert.Single(slicer.Layers[0].Polygons[0].Holes);
            Assert.Equal(104.0, slicer.Layers[0].Area, 9);
        }

        [Fact]
        public void Review4_IslandCrossingLShapedCavityAtCornersOnly_Gives58()
        {
            // Box [0,10]^2, L-shaped inward cavity (1,1)(9,1)(9,5)(5,5)(5,9)(1,9) (listed ending at star-center (1,1)),
            // diamond island (3,5)(5,3)(7,5)(5,7) whose vertices touch the cavity wall and whose edge (7,5)-(5,7) exits it.
            DMesh3 outer = MakeBox(0, 0, 0, 10, 10, 10);
            DMesh3 cavity = MakePrism(
                new[] { (9.0, 1.0), (9.0, 5.0), (5.0, 5.0), (5.0, 9.0), (1.0, 9.0), (1.0, 1.0) },
                0, 10, inward: true);
            DMesh3 island = MakePrism(
                new[] { (3.0, 5.0), (5.0, 3.0), (7.0, 5.0), (5.0, 7.0) },
                0, 10, inward: false);
            DMesh3 m = Combine(outer, cavity, island);

            var slicer = new MeshSlicer(m) { SliceHeights = new[] { 5.0 } };
            Assert.Equal(MeshSlicerStatus.Success, slicer.Compute());
            AssertValidClosedLayer(slicer.Layers[0]);
            Assert.Single(slicer.Layers[0].Polygons);
            Assert.Equal(58.0, slicer.Layers[0].Area, 9);
        }

        [Fact]
        public void Review5_RotatedAndTiltedTouchingBoxes_StayTwoPolygonsWithSuccess()
        {
            DMesh3 basePair = Combine(MakeBox(0, 0, 0, 5, 10, 10), MakeBox(5, 0, 0, 10, 10, 10));
            foreach (double deg in new[] { 30.0, 71.3 }) {
                DMesh3 m = new DMesh3(basePair);
                MeshTransforms.Rotate(m, Vector3d.Zero, Quaterniond.AxisAngleD(Vector3d.AxisZ, deg));
                var slicer = new MeshSlicer(m) { SliceHeights = new[] { 5.0 } };
                Assert.Equal(MeshSlicerStatus.Success, slicer.Compute());
                AssertValidClosedLayer(slicer.Layers[0]);
                Assert.Equal(2, slicer.Layers[0].Polygons.Count);
                Assert.Equal(100.0, slicer.Layers[0].Area, 6);
            }

            // Tilted touching boxes at non-zero origin offset
            DMesh3 tilted = new DMesh3(basePair);
            Quaterniond q = Quaterniond.AxisAngleD(new Vector3d(1, 2, 3).Normalized, 37.0);
            MeshTransforms.Rotate(tilted, Vector3d.Zero, q);
            MeshTransforms.Translate(tilted, new Vector3d(100.0, -50.0, 25.0));
            Vector3d dir = q * Vector3d.AxisZ;
            double h = (q * new Vector3d(5, 5, 5) + new Vector3d(100.0, -50.0, 25.0)).Dot(dir);
            var sTilt = new MeshSlicer(tilted) { SliceDirection = dir, SliceHeights = new[] { h } };
            Assert.Equal(MeshSlicerStatus.Success, sTilt.Compute());
            AssertValidClosedLayer(sTilt.Layers[0]);
            Assert.Equal(2, sTilt.Layers[0].Polygons.Count);
            Assert.Equal(100.0, sTilt.Layers[0].Area, 6);
        }

        /// <summary>Trigger condition 4 (opposite-sign nested flush wall): island flush with cavity wall.</summary>
        private static DMesh3 BuildTrigger4IslandFlushWithCavityWall() => Combine(
            MakeBox(0, 0, 0, 10, 10, 10),
            MakeBox(2, 2, 2, 8, 8, 8, inward: true),
            MakeBox(2, 3, 2, 5, 7, 8, inward: false));

        [Fact]
        public void Stage3_Trigger4_IslandFlushWithCavityWall_MergesIntoSinglePolygon()
        {
            var slicer = new MeshSlicer(BuildTrigger4IslandFlushWithCavityWall()) { SliceHeights = new[] { 5.0 } };
            Assert.Equal(MeshSlicerStatus.Success, slicer.Compute());
            AssertValidClosedLayer(slicer.Layers[0]);
            // Outer [0,10]^2 minus cavity [2,8]^2 plus flush island [2,5]x[3,7] -> 1 polygon with 1 C-shaped hole, area 76.
            Assert.Single(slicer.Layers[0].Polygons);
            Assert.Single(slicer.Layers[0].Polygons[0].Holes);
            Assert.Equal(76.0, slicer.Layers[0].Area, 9);
        }

        [Fact]
        public void Stage3_CavityFlushWithOuterWall_MergesIntoSingleSimplePolygon()
        {
            DMesh3 m = Combine(
                MakeBox(0, 0, 0, 10, 10, 10),
                MakeBox(0, 2, 2, 5, 8, 8, inward: true));
            var slicer = new MeshSlicer(m) { SliceHeights = new[] { 5.0 } };
            Assert.Equal(MeshSlicerStatus.Success, slicer.Compute());
            AssertValidClosedLayer(slicer.Layers[0]);
            Assert.Single(slicer.Layers[0].Polygons);
            Assert.Empty(slicer.Layers[0].Polygons[0].Holes);
            Assert.Equal(70.0, slicer.Layers[0].Area, 9);
        }

        [Fact]
        public void Stage3_PostRoundingCrossing_ReportsWarning()
        {
            // Exact midpoint-safe IEEE-754 construction in [0.5, 2.0]^2 (u = 2^-52 = 1 ULP at 1.0):
            //   At z = 0.5, every quad diagonal intersects at the exact dyadic midpoint of each side edge:
            //   - T1 bottom edge (1.0, 1.0) -> (2.0, 1.0 + 2u) splits cleanly at exact mid (1.5, 1.0 + u),
            //     so y_diag(x) = 1.0 + 2(x - 1)u.
            //   - B1 top edge (0.625, 1.0 - u) -> (1.625, 1.0 + u) splits at exact mid (1.125, 1.0);
            //     its right half (1.125, 1.0) -> (1.625, 1.0 + u) lies strictly below E_diag.
            //   - B2 top edge (1.2421875, 1.0 - u) -> (1.5078125, 1.0 + u) splits at exact mid (1.375, 1.0);
            //     its right half (1.375, 1.0) -> (1.5078125, 1.0 + u) also lies strictly below E_diag.
            //   - Bridge [0.625, 1.0] x [0.5, 2.0] joins B1 and T1 along x = 1.0 into ONE simple C-shaped ring in exact 2D.
            //   - B1 and B2 intersect exactly at V = (68.875/47, 1.0 + (32/47)u) ~= (1.4654255, 1.0 + 0.68085u),
            //     strictly below y_diag(V.x) = 1.0 + 0.93085u (disjoint jaws in exact 2D).
            //   - Single rounding sends V.y to 1.0 + u > 1.0 + 0.93085u, pushing the lower jaw's reflex vertex
            //     strictly above the same ring's upper jaw E_diag -> same-ring self-crossing -> CompletedWithWarnings!
            double u = Math.Pow(2.0, -52);
            DMesh3 t1 = MakePrism(new[] { (1.0, 1.0), (2.0, 1.0 + 2.0 * u), (1.0, 2.0) }, 0.0, 1.0);
            DMesh3 b1 = MakePrism(new[] { (0.625, 0.5), (1.625, 0.5), (1.625, 1.0 + u), (0.625, 1.0 - u) }, 0.0, 1.0);
            DMesh3 b2 = MakePrism(new[] { (1.2421875, 0.5), (1.5078125, 0.5), (1.5078125, 1.0 + u), (1.2421875, 1.0 - u) }, 0.0, 1.0);
            DMesh3 bridge = MakeBox(0.625, 0.5, 0.0, 1.0, 2.0, 1.0);
            DMesh3 m = Combine(t1, b1, b2, bridge);

            var slicer = new MeshSlicer(m) { SliceHeights = new[] { 0.5 } };
            MeshSlicerStatus st = slicer.Compute();
            Assert.Equal(MeshSlicerStatus.CompletedWithWarnings, st);
            Assert.Contains("crossing after rounding", slicer.Error, StringComparison.OrdinalIgnoreCase);
            Assert.Single(slicer.Layers[0].Polygons);
        }

        // ---- Invariance, determinism, reuse, cancellation, and caps ----

        [Fact]
        public void Invariance_SeamedTurnedOverlappingMesh_SimilarityAndPow2AndParallelBitIdentical()
        {
            // Combined mesh exercising all 3 stages simultaneously: UV-seamed box + overlapping protruding turned bar
            // (94.6% outside >= 0.9375) + enclosed cavity.
            DMesh3 BuildScene() => Combine(
                MakeBox(0, 0, 0, 10, 10, 10, noSharedVertices: true),
                MakeBox(9.9, 4, 4, 20, 6, 6, inward: true),
                MakeBox(2, 2, 2, 6, 6, 8, inward: true));

            DMesh3 baseMesh = BuildScene();
            var sSer = new MeshSlicer(baseMesh) { SliceCount = 12, Parallel = false };
            Assert.Equal(MeshSlicerStatus.Success, sSer.Compute());
            Assert.Equal(1, sSer.TurnedPartCount);

            var sPar = new MeshSlicer(baseMesh) { SliceCount = 12, Parallel = true };
            Assert.Equal(MeshSlicerStatus.Success, sPar.Compute());
            Assert.Equal(sSer.TurnedPartCount, sPar.TurnedPartCount);
            Assert.Equal(sSer.Layers.Count, sPar.Layers.Count);
            for (int i = 0; i < sSer.Layers.Count; ++i) {
                Assert.Equal(
                    BitConverter.DoubleToInt64Bits(sSer.Layers[i].Area),
                    BitConverter.DoubleToInt64Bits(sPar.Layers[i].Area));
                Assert.Equal(sSer.Layers[i].Polygons.Count, sPar.Layers[i].Polygons.Count);
                for (int p = 0; p < sSer.Layers[i].Polygons.Count; ++p) {
                    Polygon2d a = sSer.Layers[i].Polygons[p].Outer;
                    Polygon2d b = sPar.Layers[i].Polygons[p].Outer;
                    Assert.Equal(a.VertexCount, b.VertexCount);
                    for (int v = 0; v < a.VertexCount; ++v) {
                        Assert.Equal(BitConverter.DoubleToInt64Bits(a[v].x), BitConverter.DoubleToInt64Bits(b[v].x));
                        Assert.Equal(BitConverter.DoubleToInt64Bits(a[v].y), BitConverter.DoubleToInt64Bits(b[v].y));
                    }
                }
            }

            // Exact 2^k scale bit-identity (scaled coordinates unscaled back by 2^-k are bit-equal).
            foreach (int k in new[] { -10, 10 }) {
                double factor = Math.Pow(2.0, k);
                DMesh3 scaled = BuildScene();
                MeshTransforms.Scale(scaled, factor);
                var sK = new MeshSlicer(scaled) { SliceCount = 12, Parallel = true };
                Assert.Equal(MeshSlicerStatus.Success, sK.Compute());
                Assert.Equal(1, sK.TurnedPartCount);
                for (int i = 0; i < sSer.Layers.Count; ++i) {
                    double invA = sK.Layers[i].Area / (factor * factor);
                    Assert.Equal(
                        BitConverter.DoubleToInt64Bits(sSer.Layers[i].Area),
                        BitConverter.DoubleToInt64Bits(invA));
                    Assert.Equal(sSer.Layers[i].Polygons.Count, sK.Layers[i].Polygons.Count);
                    for (int p = 0; p < sSer.Layers[i].Polygons.Count; ++p) {
                        Polygon2d a = sSer.Layers[i].Polygons[p].Outer;
                        Polygon2d b = sK.Layers[i].Polygons[p].Outer;
                        Assert.Equal(a.VertexCount, b.VertexCount);
                        for (int v = 0; v < a.VertexCount; ++v) {
                            Assert.Equal(BitConverter.DoubleToInt64Bits(a[v].x), BitConverter.DoubleToInt64Bits(b[v].x / factor));
                            Assert.Equal(BitConverter.DoubleToInt64Bits(a[v].y), BitConverter.DoubleToInt64Bits(b[v].y / factor));
                        }
                    }
                }
            }

            // Full Similarity.All() invariance on the combined 3-stage scene at Z = 5 midpoint.
            double expectedMidArea = 120.0 - 16.0;
            foreach (Similarity sim in Similarity.All()) {
                DMesh3 tm = Invariance.Transformed(BuildScene(), sim);
                Vector3d dir = (sim.Apply(Vector3d.AxisZ) - sim.Apply(Vector3d.Zero)).Normalized;
                double h = sim.Apply(new Vector3d(0, 0, 5.0)).Dot(dir);
                var s = new MeshSlicer(tm) { SliceDirection = dir, SliceHeights = new[] { h } };
                MeshSlicerStatus st = s.Compute();
                Assert.True(st == MeshSlicerStatus.Success || st == MeshSlicerStatus.CompletedWithWarnings, $"{sim.Name}: {st} {s.Error}");
                Assert.Equal(1, s.TurnedPartCount);
                double unscaledArea = s.Layers[0].Area / (sim.Scale * sim.Scale);
                Assert.True(Math.Abs(unscaledArea - expectedMidArea) < 1e-4, $"{sim.Name}: area={unscaledArea}");
            }
        }

        [Fact]
        public void InstanceReuse_ResetsTurnedPartCountAndWarnings()
        {
            // First call: unclear half-in/half-out turned box + separate turned box -> CompletedWithWarnings, TurnedPartCount == 1.
            DMesh3 m1 = Combine(
                MakeBox(0, 0, 0, 10, 10, 10),
                MakeBox(5, 0, 0, 15, 10, 10, inward: true),
                MakeBox(30, 0, 0, 35, 5, 10, inward: true));
            var slicer = new MeshSlicer(m1) { SliceHeights = new[] { 5.0 } };
            Assert.Equal(MeshSlicerStatus.CompletedWithWarnings, slicer.Compute());
            Assert.Equal(1, slicer.TurnedPartCount);
            Assert.NotEmpty(slicer.Error);

            // Second call on clean single box must reset TurnedPartCount, Error, Status.
            slicer.Mesh = MakeBox(0, 0, 0, 4, 4, 4);
            slicer.SliceHeights = new[] { 2.0 };
            Assert.Equal(MeshSlicerStatus.Success, slicer.Compute());
            Assert.Equal(0, slicer.TurnedPartCount);
            Assert.Equal("", slicer.Error);
            Assert.Equal(16.0, slicer.Layers[0].Area, 9);
        }

        [Fact]
        public void Cancel_StopsInsideStages1_2_And_3()
        {
            // Stage 1/2 cancellation (triggers inside seam/orientation loop before slicing).
            DMesh3 seamed = MakeBox(0, 0, 0, 10, 10, 10, noSharedVertices: true);
            int calls = 0;
            var s12 = new MeshSlicer(seamed) {
                SliceHeights = new[] { 5.0 },
                Cancel = new ProgressCancel(() => ++calls >= 1)
            };
            Assert.Equal(MeshSlicerStatus.Cancelled, s12.Compute());
            Assert.Empty(s12.Layers);

            // Stage 3 cancellation (allow Stage 1/2 and slicing setup to proceed, cancel inside exact 2D resolve).
            DMesh3 grid = new DMesh3();
            for (int i = 0; i < 12; ++i) {
                MeshEditor.Append(grid, MakeBox(0, i * 2, 0, 26, i * 2 + 1, 10));
                MeshEditor.Append(grid, MakeBox(i * 2, 0, 0, i * 2 + 1, 26, 10));
            }
            int stage3Calls = 0;
            var s3 = new MeshSlicer(grid) {
                SliceHeights = new[] { 5.0 },
                Parallel = false,
                Cancel = new ProgressCancel(() => ++stage3Calls >= 6)
            };
            Assert.Equal(MeshSlicerStatus.Cancelled, s3.Compute());
            Assert.Contains("during slicing", s3.Error, StringComparison.OrdinalIgnoreCase);
            Assert.Empty(s3.Layers);
        }

        [Fact]
        public void MaxSegmentsPerSlice_EnforcedInsideStage3ExactResolve()
        {
            // 10 horizontal bars + 10 vertical bars = 80 raw slice segments per layer (under MaxSegmentsPerSlice = 200),
            // but their 10x10 = 100 crossings split into > 400 arrangement half-edges, exceeding MaxSegmentsPerSlice = 200.
            DMesh3 grid = new DMesh3();
            for (int i = 0; i < 10; ++i) {
                MeshEditor.Append(grid, MakeBox(0, i * 2, 0, 22, i * 2 + 1, 10));
                MeshEditor.Append(grid, MakeBox(i * 2, 0, 0, i * 2 + 1, 22, 10));
            }

            var slicer = new MeshSlicer(grid) {
                SliceHeights = new[] { 5.0 },
                MaxSegmentsPerSlice = 200
            };
            Assert.Equal(MeshSlicerStatus.InvalidInput, slicer.Compute());
            Assert.Contains("MaxSegmentsPerSlice", slicer.Error, StringComparison.Ordinal);
        }

        [Fact]
        public void Cancel_StopsInsideStage3PlanarGraphBuildAndWalk()
        {
            // 25x25 crossing bars: 625 crossings (~2500 atomic edges, ~5000 half-edges, ~1250 vertices).
            // Verify Cancel is polled throughout DCEL build and face/loop walk, not only during the split sweep.
            DMesh3 grid = new DMesh3();
            for (int i = 0; i < 25; ++i) {
                MeshEditor.Append(grid, MakeBox(0, i * 2, 0, 52, i * 2 + 1, 10));
                MeshEditor.Append(grid, MakeBox(i * 2, 0, 0, i * 2 + 1, 52, 10));
            }

            int totalPolls = 0;
            var baseline = new MeshSlicer(grid) {
                SliceHeights = new[] { 5.0 },
                Parallel = false,
                Cancel = new ProgressCancel(() => { totalPolls++; return false; })
            };
            Assert.Equal(MeshSlicerStatus.Success, baseline.Compute());
            Assert.True(totalPolls >= 20, $"Expected frequent Cancel polling across Stage 3 build/walk, got {totalPolls}.");

            // Cancelling on late polls (well past the split sweep, inside DCEL build / face walk / loop extraction) must cancel.
            foreach (int limit in new[] { totalPolls / 2, (totalPolls * 3) / 4, totalPolls - 3, totalPolls - 1 }) {
                int count = 0;
                var s = new MeshSlicer(grid) {
                    SliceHeights = new[] { 5.0 },
                    Parallel = false,
                    Cancel = new ProgressCancel(() => ++count >= limit)
                };
                Assert.Equal(MeshSlicerStatus.Cancelled, s.Compute());
                Assert.Empty(s.Layers);
            }
        }

        // ---- Hand-mutant coverage from PR #4843 review (9 known-input + 5 kept surviving mutants) ----

        [Fact]
        public void Mutant1_TurnedBorder_67PercentOutsideStaysUnclear_95PercentTurns()
        {
            // Host [4,14]^3 + inside-out peg [7,11]^2 x [11,21]: inside = 16 + 4*12 = 64 of 192 -> 66.7% outside.
            // Must remain unclear (CompletedWithWarnings, TurnedPartCount == 0), killing lowering turned border to 0.6.
            DMesh3 unclear = Combine(
                MakeBox(4, 4, 4, 14, 14, 14),
                MakeBox(7, 7, 11, 11, 11, 21, inward: true));
            var sUnclear = new MeshSlicer(unclear) { SliceHeights = new[] { 13.5, 14.5 } };
            Assert.Equal(MeshSlicerStatus.CompletedWithWarnings, sUnclear.Compute());
            Assert.Equal(0, sUnclear.TurnedPartCount);
            Assert.Contains("unclear orientation", sUnclear.Error, StringComparison.OrdinalIgnoreCase);

            // Nearly all outside (94.6% >= 0.9375) must turn cleanly with Success.
            DMesh3 clear = Combine(
                MakeBox(0, 0, 0, 10, 10, 10),
                MakeBox(9.9, 4, 4, 20, 6, 6, inward: true));
            var sClear = new MeshSlicer(clear) { SliceHeights = new[] { 5.0 } };
            Assert.Equal(MeshSlicerStatus.Success, sClear.Compute());
            Assert.Equal(1, sClear.TurnedPartCount);
            Assert.Equal(120.0, sClear.Layers[0].Area, 9);
        }

        [Fact]
        public void Mutant2_PositivePartInTurnedHost_58PercentOutsideStaysUnclear_FullyInsideTurns()
        {
            // Inside-out host [4,14]^3 + correct peg [7,11]^2 x [10,20]: 58.3% outside / 41.7% inside.
            // Host turns, peg is unclear -> left positive with warning (kills lowering positive-in-turned threshold to 0.3).
            DMesh3 unclear = Combine(
                MakeBox(4, 4, 4, 14, 14, 14, inward: true),
                MakeBox(7, 7, 10, 11, 11, 20, inward: false));
            var sUnclear = new MeshSlicer(unclear) { SliceHeights = new[] { 13.5, 14.5 } };
            Assert.Equal(MeshSlicerStatus.CompletedWithWarnings, sUnclear.Compute());
            Assert.Equal(1, sUnclear.TurnedPartCount);
            Assert.Contains("unclear orientation", sUnclear.Error, StringComparison.OrdinalIgnoreCase);
            Assert.Equal(100.0, sUnclear.Layers[0].Area, 9);
            Assert.Equal(16.0, sUnclear.Layers[1].Area, 9);

            // Fully enclosed positive cavity inside turned host must turn to cavity (TurnedPartCount == 2).
            DMesh3 enclosed = Combine(
                MakeBox(4, 4, 4, 14, 14, 14, inward: true),
                MakeBox(6, 6, 6, 12, 12, 12, inward: false));
            var sEnc = new MeshSlicer(enclosed) { SliceHeights = new[] { 9.0 } };
            Assert.Equal(MeshSlicerStatus.Success, sEnc.Compute());
            Assert.Equal(2, sEnc.TurnedPartCount);
            Assert.Equal(64.0, sEnc.Layers[0].Area, 9);
        }

        [Fact]
        public void Mutant3_StaleWindingOfTurnedCavityRemoved_TurnedIslandInTurnedCavityGives68()
        {
            // Turned box [0,10]^3, its positive cavity [2,8]^3 (flipped to cavity), turned island [4,6]^3.
            // If stale raw +1 winding of [2,8]^3 is not removed, island sees ambient +1 and stays a cavity (area 64 instead of 68).
            DMesh3 m = Combine(
                MakeBox(0, 0, 0, 10, 10, 10, inward: true),
                MakeBox(2, 2, 2, 8, 8, 8, inward: false),
                MakeBox(4, 4, 4, 6, 6, 6, inward: true));
            var slicer = new MeshSlicer(m) { SliceHeights = new[] { 5.0 } };
            Assert.Equal(MeshSlicerStatus.Success, slicer.Compute());
            Assert.Equal(3, slicer.TurnedPartCount);
            AssertValidClosedLayer(slicer.Layers[0]);
            Assert.Equal(2, slicer.Layers[0].Polygons.Count);
            Assert.Equal(68.0, slicer.Layers[0].Area, 9);
        }

        [Fact]
        public void Mutant4_EnclosingCavityWindingAdded_TurnedIslandInCorrectHostCavityGives68()
        {
            // Correct box [0,10]^3, real inward cavity [2,8]^3, turned island [4,6]^3.
            // If enclosing cavity winding (-1) is not added to ambient, island sees +1 and stays a cavity (area 64 instead of 68).
            DMesh3 m = Combine(
                MakeBox(0, 0, 0, 10, 10, 10, inward: false),
                MakeBox(2, 2, 2, 8, 8, 8, inward: true),
                MakeBox(4, 4, 4, 6, 6, 6, inward: true));
            var slicer = new MeshSlicer(m) { SliceHeights = new[] { 5.0 } };
            Assert.Equal(MeshSlicerStatus.Success, slicer.Compute());
            Assert.Equal(1, slicer.TurnedPartCount);
            AssertValidClosedLayer(slicer.Layers[0]);
            Assert.Equal(2, slicer.Layers[0].Polygons.Count);
            Assert.Equal(68.0, slicer.Layers[0].Area, 9);
        }

        [Fact]
        public void Mutant5_DoubledSurfaceInwardFirstWithOverlappingBar_Gives112()
        {
            // Inside-out [0,10]^3 stored BEFORE right [0,10]^3, plus overlapping bar [8,16]x[4,6]x[0,10].
            // Double-sided box (Directions == 3) must orient CCW (+1) at top level: union area = 100 + 12 = 112 (mutant gives 12).
            DMesh3 m = Combine(
                MakeBox(0, 0, 0, 10, 10, 10, inward: true),
                MakeBox(0, 0, 0, 10, 10, 10, inward: false),
                MakeBox(8, 4, 0, 16, 6, 10, inward: false));
            var slicer = new MeshSlicer(m) { SliceHeights = new[] { 5.0 } };
            Assert.Equal(MeshSlicerStatus.Success, slicer.Compute());
            AssertValidClosedLayer(slicer.Layers[0]);
            Assert.Single(slicer.Layers[0].Polygons);
            Assert.Empty(slicer.Layers[0].Polygons[0].Holes);
            Assert.Equal(112.0, slicer.Layers[0].Area, 9);
        }

        [Fact]
        public void Mutant6_EdgeMultiplicityPreserved_NotCutToSign()
        {
            // Two identical outer boxes [0,10]^3 (multiplicity +2 on every outer edge) + one cavity [2,8]^3 (-1):
            // inside [2,8]^2 winding is 2 - 1 = +1 (solid, area 100, 0 holes). Cutting multiplicity to sign gives 1 - 1 = 0 (area 64).
            DMesh3 m = Combine(
                MakeBox(0, 0, 0, 10, 10, 10),
                MakeBox(0, 0, 0, 10, 10, 10),
                MakeBox(2, 2, 0, 8, 8, 10, inward: true));
            var slicer = new MeshSlicer(m) { SliceHeights = new[] { 5.0 } };
            Assert.Equal(MeshSlicerStatus.Success, slicer.Compute());
            AssertValidClosedLayer(slicer.Layers[0]);
            Assert.Single(slicer.Layers[0].Polygons);
            Assert.Empty(slicer.Layers[0].Polygons[0].Holes);
            Assert.Equal(100.0, slicer.Layers[0].Area, 9);

            // Also overlapping boxes sharing a partial wall x=0, y in [2,8] (multiplicity +2 along shared stretch).
            DMesh3 partial = Combine(
                MakeBox(0, 0, 0, 10, 10, 10),
                MakeBox(0, 2, 0, 6, 8, 10));
            var sPart = new MeshSlicer(partial) { SliceHeights = new[] { 5.0 } };
            Assert.Equal(MeshSlicerStatus.Success, sPart.Compute());
            AssertValidClosedLayer(sPart.Layers[0]);
            Assert.Single(sPart.Layers[0].Polygons);
            Assert.Equal(100.0, sPart.Layers[0].Area, 9);
        }

        [Fact]
        public void Mutant7_VertexHitInComponentNestingRay_CarvesHoleAtAlignedLexMinY()
        {
            // Outer diamond (0,5)-(5,0)-(10,5)-(5,10) overlapping right box [7,12]x[2,8] (triggers Stage 3) +
            // floating cavity [3,6]x[5,6] whose lex-min vertex (3,5) shares exact y=5 with outer vertex (0,5).
            // No edge strictly crosses y=5 to the left of (3,5); ONLY the vertex hit at (0,5) finds the enclosing face!
            DMesh3 diamond = MakeMidRingPrism(new[] { (0.0, 5.0), (5.0, 0.0), (10.0, 5.0), (5.0, 10.0) }, 0, 5, 10);
            DMesh3 rightBox = MakeBox(7, 2, 0, 12, 8, 10);
            DMesh3 cavity = MakeBox(3, 5, 0, 6, 6, 10, inward: true);
            DMesh3 m = Combine(diamond, rightBox, cavity);

            var slicer = new MeshSlicer(m) { SliceHeights = new[] { 5.0 } };
            Assert.Equal(MeshSlicerStatus.Success, slicer.Compute());
            AssertValidClosedLayer(slicer.Layers[0]);
            Assert.Single(slicer.Layers[0].Polygons);
            Assert.Single(slicer.Layers[0].Polygons[0].Holes);
            // Diamond (50) + rightBox (30) - overlap triangle (9) - cavity (3) = 68.
            Assert.Equal(68.0, slicer.Layers[0].Area, 9);
        }

        [Fact]
        public void Mutant8_DirectPathWorldRoundingCrossing_SharpTipAcrossEdgeMiddle_ReportsWarning()
        {
            // Tilted UTM slice (originU/originV ~ 5.7e6, origin.Dot(nAxis) ~ 0) on the direct path:
            // Ring A has slanted bottom edge (0, 0) -> (10, 3) (v = 1.5 at u = 5).
            // Ring B is a tapered triangular prism whose tip moves linearly from (5, 1.49) at n=-5 to (5, 1.51) at n=+5,
            // so changing slice height by dh = 5e-8 shifts the interpolated tip in centered scaled space by ~0.1 world ULP.
            // Just before exact contact, scaled coords are strictly disjoint (direct path -> 2 polygons),
            // while adding originV ~ 5.7e6 rounds the tip across Ring A's edge -> HasWorldProperInterRingCrossing warns!
            Vector3d rawDir = new Vector3d(1, 1, 1);
            var probe = new MeshSlicer(MakeBox(0, 0, 0, 1, 1, 1)) { SliceDirection = rawDir, SliceHeights = new[] { 0.5 } };
            Assert.Equal(MeshSlicerStatus.Success, probe.Compute());
            Vector3d uAxis = probe.PlaneFrame.X;
            Vector3d vAxis = probe.PlaneFrame.Y;
            Vector3d nAxis = probe.PlaneFrame.Z;

            Vector3d origin = 5.7e6 * uAxis + 5.7e6 * vAxis;

            DMesh3 ExtrudeTapered((double u, double v)[] botRing, (double u, double v)[] topRing)
            {
                var mesh = new DMesh3();
                int n = botRing.Length;
                int[] bot = new int[n], top = new int[n];
                for (int i = 0; i < n; ++i) {
                    bot[i] = mesh.AppendVertex(origin + botRing[i].u * uAxis + botRing[i].v * vAxis - 5.0 * nAxis);
                    top[i] = mesh.AppendVertex(origin + topRing[i].u * uAxis + topRing[i].v * vAxis + 5.0 * nAxis);
                }
                for (int i = 0; i < n; ++i) {
                    int j = (i + 1) % n;
                    mesh.AppendTriangle(bot[i], bot[j], top[j]);
                    mesh.AppendTriangle(bot[i], top[j], top[i]);
                }
                int anchor = n - 1;
                for (int k = 1; k < n - 1; ++k) {
                    int i = (anchor + k) % n;
                    int j = (anchor + k + 1) % n;
                    mesh.AppendTriangle(bot[anchor], bot[j], bot[i]);
                    mesh.AppendTriangle(top[anchor], top[i], top[j]);
                }
                return mesh;
            }

            var ringAPts = new[] { (0.0, 0.0), (10.0, 3.0), (10.0, 10.0), (0.0, 10.0) };
            DMesh3 ringA = ExtrudeTapered(ringAPts, ringAPts);
            DMesh3 ringB = ExtrudeTapered(
                new[] { (4.0, -2.0), (6.0, -2.0), (5.0, 1.49) },
                new[] { (4.0, -2.0), (6.0, -2.0), (5.0, 1.51) });
            DMesh3 m = Combine(ringA, ringB);

            double h0 = origin.Dot(nAxis);
            bool triggered = false;
            var slicer = new MeshSlicer(m) { SliceDirection = rawDir };
            for (int k = -40; k <= 40; ++k) {
                slicer.SliceHeights = new[] { h0 + k * 5e-8 };
                MeshSlicerStatus st = slicer.Compute();
                if (st == MeshSlicerStatus.CompletedWithWarnings &&
                    slicer.Error.IndexOf("crossing after rounding", StringComparison.OrdinalIgnoreCase) >= 0 &&
                    slicer.Layers[0].Polygons.Count == 2) {
                    triggered = true;
                    break;
                }
            }
            Assert.True(triggered, "Expected direct-path HasWorldProperInterRingCrossing to flag the sharp tip crossing after rounding.");
        }

        [Fact]
        public void Mutant9_RepeatedPinchVertexSplit_TwoHolesTouchingAtCorner_YieldsTwoSimpleHoles()
        {
            // Outer box [0,10]^3 + overlapping bar [8,12]x[4,6]x[0,10] (triggers Stage 3) +
            // two cavities [2,5]^2 and [5,8]^2 touching at pinch corner (5,5).
            // Step 9 must split the repeated pinch vertex (5,5) into 2 distinct simple hole cycles (not one figure-8).
            DMesh3 m = Combine(
                MakeBox(0, 0, 0, 10, 10, 10),
                MakeBox(8, 4, 0, 12, 6, 10),
                MakeBox(2, 2, 0, 5, 5, 10, inward: true),
                MakeBox(5, 5, 0, 8, 8, 10, inward: true));
            var slicer = new MeshSlicer(m) { SliceHeights = new[] { 5.0 } };
            Assert.Equal(MeshSlicerStatus.Success, slicer.Compute());
            AssertValidClosedLayer(slicer.Layers[0]);
            GeneralPolygon2d gp = Assert.Single(slicer.Layers[0].Polygons);
            Assert.Equal(2, gp.Holes.Count);
            Assert.All(gp.Holes, h => Assert.Equal(h.VertexCount, h.Vertices.Distinct().Count()));
            Assert.Equal(100.0 + 4.0 - 9.0 - 9.0, slicer.Layers[0].Area, 9);
        }

        [Fact]
        public void SurvivingMutantA_SeamPairWithEqualDirections_RejectedNotPaired()
        {
            // Split a box [0,15]x[0,10]^2 along x=5 into left open cup [0,5] (vol +500, outward) and
            // right open cup [5,15] (vol -1000, REVERSED inward). Along the x=5 seam both boundary edges run in
            // the SAME direction (Dir == Dir) -> Stage 1 must NOT pair them (stays open, TurnedPartCount == 0).
            // If equal-direction pairs are accepted, Stage 1 closes them into one volume -500 component -> TurnedPartCount == 1!
            DMesh3 MakeOpenCup(double x0, double x1, double openFaceX, bool reverse)
            {
                DMesh3 b = MakeBox(x0, 0, 0, x1, 10, 10, inward: false);
                var toRemove = new List<int>();
                foreach (int tid in b.TriangleIndices()) {
                    Index3i tv = b.GetTriangle(tid);
                    Vector3d a = b.GetVertex(tv.a), c = b.GetVertex(tv.b), d = b.GetVertex(tv.c);
                    if (a.x == openFaceX && c.x == openFaceX && d.x == openFaceX)
                        toRemove.Add(tid);
                }
                foreach (int tid in toRemove)
                    b.RemoveTriangle(tid, bRemoveIsolatedVertices: false, bPreserveManifold: false);
                if (reverse)
                    b.ReverseOrientation();
                return b;
            }

            DMesh3 m = Combine(MakeOpenCup(0, 5, 5, reverse: false), MakeOpenCup(5, 15, 5, reverse: true));
            var slicer = new MeshSlicer(m) { SliceHeights = new[] { 5.0 } };
            Assert.Equal(MeshSlicerStatus.OpenOrNonManifoldSlice, slicer.Compute());
            Assert.Equal(0, slicer.TurnedPartCount);
            Assert.Equal(1, slicer.OpenSliceCount);
            Assert.NotEmpty(slicer.Layers[0].OpenChains);
        }

        [Fact]
        public void SurvivingMutantC_SharedPinchVertexInterleavingABAB_ReportsWarning()
        {
            // Two quads A (above PQ) and B (below PQ) touching ONLY at P=(0,0) and Q=(6, 6+4u) in exact 2D:
            //   - A = A_left U A_right has rational bottom vertex A2 = (1.75, 1.75 + 4/3 u) (strictly above PQ),
            //     which rounds DOWN to (1.75, 1.75 + u) -> rounded slope 1 + 0.5714 u.
            //   - B = B_left U B_right has rational top vertex B2 = (77/27, 77/27 + 44/27 u) (strictly below PQ),
            //     where 2^51 * 77 mod 27 == 13 < 13.5 so x_B2 rounds DOWN by 0.963 u while y_B2 rounds to round(x_B2) + 2u
            //     -> rounded slope 1 + 0.7013 u > 1 + 0.5714 u!
            // After rounding, NO non-sharing edges intersect and NO rays at P or Q are collinear;
            // ONLY the degree-4 chord-diagram interleaving check (A-B-A-B around P and Q) catches the crossing!
            double u = Math.Pow(2.0, -52);
            DMesh3 aLeft = MakeMidRingPrism(new[] { (0.0, 0.0), (5.25, 5.25 + 4.0 * u), (1.0, 5.0) }, 0.0, 0.5, 1.0);
            DMesh3 aRight = MakeMidRingPrism(new[] { (1.21875, 1.21875 + u), (6.0, 6.0 + 4.0 * u), (1.0, 5.0) }, 0.0, 0.5, 1.0);
            DMesh3 bLeft = MakeMidRingPrism(new[] { (0.0, 0.0), (5.0, 1.0), (3.5, 3.5 + 2.0 * u) }, 0.0, 0.5, 1.0);
            DMesh3 bRight = MakeMidRingPrism(new[] { (0.6875, 0.6875), (5.0, 1.0), (6.0, 6.0 + 4.0 * u) }, 0.0, 0.5, 1.0);
            DMesh3 m = Combine(aLeft, aRight, bLeft, bRight);

            var slicer = new MeshSlicer(m) { SliceHeights = new[] { 0.5 } };
            Assert.Equal(MeshSlicerStatus.CompletedWithWarnings, slicer.Compute());
            Assert.Contains("crossing after rounding", slicer.Error, StringComparison.OrdinalIgnoreCase);
            Assert.Equal(2, slicer.Layers[0].Polygons.Count);
        }

        [Fact]
        public void SurvivingMutantD_SharedCollinearRationalVertexKept_NoCrossingWarning()
        {
            // Two copies of trapezoid (0,0)-(3,1)-(3,3)-(0,3) (w=+2 above y=x/3) plus two inward cavities C1, C2
            // whose intersection carves a triangular hole (0.5,1)-(1.5,1)-(1,1/3) touching edge (0,0)-(3,1) at exact rational (1, 1/3).
            // Since round(1/3) < 1/3, dropping the shared collinear rational vertex (1, 1/3) from the outer cycle
            // causes the hole tip to cross (0,0)-(3,1) after rounding -> "crossing after rounding" warning + 4 outer verts instead of 5.
            DMesh3 sAbove = MakeMidRingPrism(new[] { (0.0, 0.0), (3.0, 1.0), (3.0, 3.0), (0.0, 3.0) }, 0.0, 0.5, 1.0);
            DMesh3 c1 = MakeMidRingPrism(new[] { (0.5, 1.0), (1.25, 0.0), (2.5, 0.0), (2.5, 1.0) }, 0.0, 0.5, 1.0, inward: true);
            DMesh3 c2 = MakeMidRingPrism(new[] { (0.25, 0.0), (0.75, 0.0), (1.5, 1.0), (0.25, 1.0) }, 0.0, 0.5, 1.0, inward: true);
            DMesh3 m = Combine(sAbove, new DMesh3(sAbove), c1, c2);

            var slicer = new MeshSlicer(m) { SliceHeights = new[] { 0.5 } };
            slicer.Compute();
            Assert.DoesNotContain("crossing after rounding", slicer.Error, StringComparison.OrdinalIgnoreCase);
            GeneralPolygon2d gp = Assert.Single(slicer.Layers[0].Polygons);
            Assert.Single(gp.Holes);
            Assert.Equal(5, gp.Outer.VertexCount);
        }

        [Fact]
        public void SurvivingMutantF_FlushCavityOnHostBoundary_UsesInsideFallbackStaysCavity()
        {
            // Outward box [0,10]^3 + inward cavity [1,10]x[0,10]x[9,10] flush on the +X, +Y, and +Z host faces
            // (50% of surface on the max faces where the perturbed +X ray exits without hitting the host).
            // Without on-surface -> InsidePoint fallback, those flush samples read w=0 -> unclear warning instead of Success.
            DMesh3 m = Combine(
                MakeBox(0, 0, 0, 10, 10, 10),
                MakeBox(1, 0, 9, 10, 10, 10, inward: true));
            var slicer = new MeshSlicer(m) { SliceHeights = new[] { 9.5 } };
            Assert.Equal(MeshSlicerStatus.Success, slicer.Compute());
            Assert.Equal(0, slicer.TurnedPartCount);
            AssertValidClosedLayer(slicer.Layers[0]);
            Assert.Single(slicer.Layers[0].Polygons);
            Assert.Empty(slicer.Layers[0].Polygons[0].Holes);
            Assert.Equal(10.0, slicer.Layers[0].Area, 9);
        }

        [Fact]
        public void SurvivingMutantG_SegmentsMeetClosedExact_AllFourEndpointTestsKilled()
        {
            // Four CCW single-ring prisms with a 1-vertex zero-width fin touching the interior of non-adjacent edge W.
            // The fin edge adjacent to W is skipped by diff == 1, so each case triggers EXCLUSIVELY one of o1..o4 in
            // SegmentsMeetClosedExact; Stage 3 cancels the fin (VertexCount 5), while skipping o_k keeps it (VertexCount 6).
            var cases = new (string Name, (double x, double y)[] Ring, int Anchor)[] {
                // o1: ei=W=(2,0)->(8,6) [MinX=2], ej=(5,3)->(4,8) [MinX=4], ej.A=(5,3) on ei
                ("o1", new[] { (2.0, 0.0), (8.0, 6.0), (5.0, 3.0), (4.0, 8.0), (0.0, 8.0), (0.0, 0.0) }, 5),
                // o2: ei=W=(8,2)->(4,6) [MinX=4], ej=(5,1)->(6,4) [MinX=5], ej.B=(6,4) on ei
                ("o2", new[] { (0.0, 0.0), (5.0, 1.0), (6.0, 4.0), (8.0, 2.0), (4.0, 6.0), (0.0, 6.0) }, 0),
                // o3: ei=(5,3)->(1,6) [MinX=1], ej=W=(2,0)->(8,6) [MinX=2], ei.A=(5,3) on ej
                ("o3", new[] { (2.0, 0.0), (8.0, 6.0), (5.0, 3.0), (1.0, 6.0), (0.0, 8.0), (0.0, 0.0) }, 5),
                // o4: ei=(2,1)->(6,4) [MinX=2], ej=W=(8,2)->(4,6) [MinX=4], ei.B=(6,4) on ej
                ("o4", new[] { (0.0, 0.0), (2.0, 1.0), (6.0, 4.0), (8.0, 2.0), (4.0, 6.0), (0.0, 6.0) }, 0)
            };

            foreach (var c in cases) {
                DMesh3 m = MakeMidRingPrism(c.Ring, 0.0, 5.0, 10.0, inward: false, capAnchorIdx: c.Anchor);
                var slicer = new MeshSlicer(m) { SliceHeights = new[] { 5.0 } };
                Assert.True(slicer.Compute() == MeshSlicerStatus.Success, $"{c.Name}: {slicer.Status} {slicer.Error}");
                AssertValidClosedLayer(slicer.Layers[0]);
                GeneralPolygon2d gp = Assert.Single(slicer.Layers[0].Polygons);
                Assert.True(gp.Outer.VertexCount == 5, $"{c.Name}: expected fin cancelled to 5 verts, got {gp.Outer.VertexCount}");
            }
        }
    }
}
