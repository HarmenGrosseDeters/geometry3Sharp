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
            // Outward box [0,10]^3 + inward box [9,20]x[0,10]x[0,10]:
            // inside surface = 100 (x=9 face) + 4*10 (side overlap strips) = 140 of 640 -> outsideFraction = 78.1% >= 0.75.
            DMesh3 m = Combine(
                MakeBox(0, 0, 0, 10, 10, 10),
                MakeBox(9, 0, 0, 20, 10, 10, inward: true));
            var slicer = new MeshSlicer(m) { SliceHeights = new[] { 5.0 } };
            Assert.Equal(MeshSlicerStatus.Success, slicer.Compute());
            Assert.Equal(1, slicer.TurnedPartCount);
            AssertValidClosedLayer(slicer.Layers[0]);
            Assert.Single(slicer.Layers[0].Polygons);
            Assert.Empty(slicer.Layers[0].Polygons[0].Holes);
            Assert.Equal(200.0, slicer.Layers[0].Area, 9);
        }

        [Fact]
        public void Stage2_UnclearHalfInHalfOutTurnedBox_LeavesUnchangedAndWarns()
        {
            // Outward box [0,10]^3 + inward box [5,15]x[0,10]x[0,10]: 50% outside -> strictly in (0.375, 0.75) -> unclear.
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
            // Through-hole inward box [3,7]x[3,7]x[-1,11] through [0,10]^3:
            // side surface inside = 4*4*10 = 160, outside = 4*4*2 + 2*16 = 64 -> outsideFraction = 64/224 = 0.2857 <= 0.375.
            DMesh3 m = Combine(
                MakeBox(0, 0, 0, 10, 10, 10),
                MakeBox(3, 3, -1, 7, 7, 11, inward: true));
            var slicer = new MeshSlicer(m) { SliceHeights = new[] { 5.0 } };
            Assert.Equal(MeshSlicerStatus.Success, slicer.Compute());
            Assert.Equal(0, slicer.TurnedPartCount);
            AssertValidClosedLayer(slicer.Layers[0]);
            Assert.Single(slicer.Layers[0].Polygons);
            Assert.Single(slicer.Layers[0].Polygons[0].Holes);
            Assert.Equal(84.0, slicer.Layers[0].Area, 9);
        }

        [Fact]
        public void Stage2_InsideOutHollowSolidOverlappingSolid_ReversesBothShellsAndUnites()
        {
            // Inside-out hollow box ([0,10]^3 inward with [3,7]^3 outward cavity) overlapping an outward box [9,18]x[0,10]x[0,10].
            // Outer inward shell is 460/600 = 76.7% outside (>= 0.75) -> turns outward; its enclosed outward cavity reverses to inward.
            DMesh3 m = Combine(
                MakeBox(0, 0, 0, 10, 10, 10, inward: true),
                MakeBox(3, 3, 3, 7, 7, 7, inward: false),
                MakeBox(9, 0, 0, 18, 10, 10, inward: false));
            var slicer = new MeshSlicer(m) { SliceHeights = new[] { 5.0 } };
            Assert.Equal(MeshSlicerStatus.Success, slicer.Compute());
            Assert.Equal(2, slicer.TurnedPartCount);
            AssertValidClosedLayer(slicer.Layers[0]);
            Assert.Single(slicer.Layers[0].Polygons);
            Assert.Single(slicer.Layers[0].Polygons[0].Holes);
            Assert.Equal(180.0 - 16.0, slicer.Layers[0].Area, 9);
        }

        [Fact]
        public void Stage2_DoubledCavity_StaysCavityWithoutCancelling()
        {
            // Outer box [0,10]^3 + TWO identical inward cavities [2,8]^3: neither cavity may flip positive.
            DMesh3 m = Combine(
                MakeBox(0, 0, 0, 10, 10, 10),
                MakeBox(2, 2, 2, 8, 8, 8, inward: true),
                MakeBox(2, 2, 2, 8, 8, 8, inward: true));
            var slicer = new MeshSlicer(m) { SliceHeights = new[] { 5.0 } };
            Assert.Equal(MeshSlicerStatus.Success, slicer.Compute());
            Assert.Equal(0, slicer.TurnedPartCount);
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
            // Positive lower lobe area = 25, negative upper lobe area = -1 (net signed volume > 0).
            DMesh3 bowtie = MakePrism(new[] { (0.0, 0.0), (10.0, 0.0), (0.0, 6.0), (2.0, 6.0) }, 0, 10);
            var slicer = new MeshSlicer(bowtie) { SliceHeights = new[] { 5.0 } };
            Assert.Equal(MeshSlicerStatus.Success, slicer.Compute());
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
            Assert.Equal(MeshSlicerStatus.Success, slicer.Compute());
            Assert.Equal(0, slicer.TurnedPartCount);
            AssertValidClosedLayer(slicer.Layers[0]);
            Assert.Empty(slicer.Layers[0].Polygons);
            Assert.Equal(0.0, slicer.Layers[0].Area, 9);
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
            //   - B1 and B2 intersect exactly at V = (68.875/47, 1.0 + (32/47)u) ~= (1.4654255, 1.0 + 0.68085u),
            //     strictly below y_diag(V.x) = 1.0 + 0.93085u (so B1 U B2 is strictly disjoint from T1 in exact 2D).
            //   - Single rounding sends V.y to 1.0 + u > 1.0 + 0.93085u, pushing the reflex vertex of B1 U B2
            //     strictly above E_diag so the rounded rings properly cross -> CompletedWithWarnings!
            double u = Math.Pow(2.0, -52);
            DMesh3 t1 = MakePrism(new[] { (1.0, 1.0), (2.0, 1.0 + 2.0 * u), (1.0, 2.0) }, 0.0, 1.0);
            DMesh3 b1 = MakePrism(new[] { (0.625, 0.5), (1.625, 0.5), (1.625, 1.0 + u), (0.625, 1.0 - u) }, 0.0, 1.0);
            DMesh3 b2 = MakePrism(new[] { (1.2421875, 0.5), (1.5078125, 0.5), (1.5078125, 1.0 + u), (1.2421875, 1.0 - u) }, 0.0, 1.0);
            DMesh3 m = Combine(t1, b1, b2);

            var slicer = new MeshSlicer(m) { SliceHeights = new[] { 0.5 } };
            MeshSlicerStatus st = slicer.Compute();
            Assert.Equal(MeshSlicerStatus.CompletedWithWarnings, st);
            Assert.Contains("crossing after rounding", slicer.Error, StringComparison.OrdinalIgnoreCase);
            Assert.Equal(2, slicer.Layers[0].Polygons.Count);
        }

        // ---- Invariance, determinism, reuse, cancellation, and caps ----

        [Fact]
        public void Invariance_SeamedTurnedOverlappingMesh_SimilarityAndPow2AndParallelBitIdentical()
        {
            // Combined mesh exercising all 3 stages simultaneously: UV-seamed box + overlapping protruding turned box
            // (78.1% outside >= 0.75) + enclosed cavity.
            DMesh3 BuildScene() => Combine(
                MakeBox(0, 0, 0, 10, 10, 10, noSharedVertices: true),
                MakeBox(9, 0, 0, 20, 10, 10, inward: true),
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
            double expectedMidArea = 200.0 - 16.0;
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
    }
}
