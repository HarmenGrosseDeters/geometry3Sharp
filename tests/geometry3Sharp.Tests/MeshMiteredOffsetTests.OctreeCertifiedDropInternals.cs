// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Internal A/B bit-identity tests, exact-certificate unit tests, and hand-mutant killers (M1–M10) for
    /// <see cref="MeshMiteredOffset"/> certified octree Inward empty proof and buried prism/wedge drop (#2363).
    /// Kept separate from <see cref="MeshMiteredOffsetTests_OctreeCertifiedDrop"/> so
    /// tools/new_tests_on_base.py can compile and run the public-API tests directly against origin/master.
    /// </summary>
    public class MeshMiteredOffsetTests_OctreeCertifiedDropInternals
    {
        static DMesh3 MakeThinTorus(int majorSegs, int minorSegs, double majorR = 1.0, double minorR = 0.08)
        {
            var mesh = new DMesh3();
            for (int i = 0; i < majorSegs; ++i) {
                double u = 2.0 * Math.PI * i / majorSegs;
                double cu = Math.Cos(u), su = Math.Sin(u);
                for (int j = 0; j < minorSegs; ++j) {
                    double v = 2.0 * Math.PI * j / minorSegs;
                    double r = majorR + minorR * Math.Cos(v);
                    mesh.AppendVertex(new Vector3d(r * cu, r * su, minorR * Math.Sin(v)));
                }
            }
            for (int i = 0; i < majorSegs; ++i) {
                int i1 = (i + 1) % majorSegs;
                for (int j = 0; j < minorSegs; ++j) {
                    int j1 = (j + 1) % minorSegs;
                    int a = i * minorSegs + j;
                    int b = i1 * minorSegs + j;
                    int c = i1 * minorSegs + j1;
                    int d = i * minorSegs + j1;
                    mesh.AppendTriangle(a, b, c);
                    mesh.AppendTriangle(a, c, d);
                }
            }
            return mesh;
        }

        static DMesh3 MakeBlockWithThinKnob(int edgeVertices, double knobRadius = 0.06)
        {
            DMesh3 block = QuadBooleanScenarioShapes.Box(new Vector3d(-0.5, -0.5, -0.5), new Vector3d(0.5, 0.5, 0.5), 1);
            DMesh3 neck = QuadBooleanScenarioShapes.Box(new Vector3d(-0.03, -0.03, 0.45), new Vector3d(0.03, 0.03, 0.75), 1);
            DMesh3 knob = new Sphere3Generator_NormalizedCube {
                Radius = knobRadius,
                EdgeVertices = edgeVertices
            }.Generate().MakeDMesh();
            MeshTransforms.Translate(knob, new Vector3d(0.0, 0.0, 0.78));
            var u1 = new ExactMeshBoolean(block, neck, ExactMeshBoolean.Operations.Union);
            Assert.True(u1.Compute() && u1.Status == ExactMeshBoolean.BooleanStatus.Success, u1.Error);
            var u2 = new ExactMeshBoolean(u1.Result, knob, ExactMeshBoolean.Operations.Union);
            Assert.True(u2.Compute() && u2.Status == ExactMeshBoolean.BooleanStatus.Success, u2.Error);
            return u2.Result;
        }

        static DMesh3 MakeBlockWithSmallSphericalCavity(int edgeVertices, double cavityRadius = 0.06)
        {
            DMesh3 outer = QuadBooleanScenarioShapes.Box(new Vector3d(-0.5, -0.5, -0.5), new Vector3d(0.5, 0.5, 0.5), 1);
            DMesh3 cav = new Sphere3Generator_NormalizedCube {
                Radius = cavityRadius,
                EdgeVertices = edgeVertices
            }.Generate().MakeDMesh();
            cav.ReverseOrientation();
            MeshEditor.Append(outer, cav);
            return outer;
        }

        static DMesh3 MakeConcaveLBlock()
        {
            DMesh3 a = QuadBooleanScenarioShapes.Box(new Vector3d(-0.5, -0.5, -0.5), new Vector3d(0.5, 0.0, 0.5), 1);
            DMesh3 b = QuadBooleanScenarioShapes.Box(new Vector3d(-0.5, -0.5, -0.5), new Vector3d(0.0, 0.5, 0.5), 1);
            var eb = new ExactMeshBoolean(a, b, ExactMeshBoolean.Operations.Union);
            Assert.True(eb.Compute() && eb.Status == ExactMeshBoolean.BooleanStatus.Success, eb.Error);
            return eb.Result;
        }

        /// <summary>
        /// Sharp acute triangular prism whose acute edge has cos(alpha) ~ 0.10 (miter ratio ~ 10):
        /// with a large MiterLimit (16.0), the miter apex protrudes far beyond the octree root box
        /// (expanded by 1.125*d) while the base edge is close to an adjacent backing slab.
        /// Exercises the root-containment guard (M7) and exact miter-vertex coverage.
        /// </summary>
        static DMesh3 MakeAcuteBladeWithBackingWall()
        {
            var m = new DMesh3();
            // Acute triangular prism along Z in [-0.15, 0.15]: sharp ridge at (0, 0.12, z), wide base at y = 0.
            int a0 = m.AppendVertex(new Vector3d(-0.02, 0.0, -0.15));
            int b0 = m.AppendVertex(new Vector3d(0.02, 0.0, -0.15));
            int c0 = m.AppendVertex(new Vector3d(0.0, 0.12, -0.15));
            int a1 = m.AppendVertex(new Vector3d(-0.02, 0.0, 0.15));
            int b1 = m.AppendVertex(new Vector3d(0.02, 0.0, 0.15));
            int c1 = m.AppendVertex(new Vector3d(0.0, 0.12, 0.15));
            m.AppendTriangle(a0, c0, b0);
            m.AppendTriangle(a1, b1, c1);
            m.AppendTriangle(a0, b0, b1); m.AppendTriangle(a0, b1, a1);
            m.AppendTriangle(b0, c0, c1); m.AppendTriangle(b0, c1, b1);
            m.AppendTriangle(c0, a0, a1); m.AppendTriangle(c0, a1, c1);

            // Backing slab slightly below y = 0 so the base region is deeply inside B(dM, d) at d = 0.15.
            DMesh3 slab = QuadBooleanScenarioShapes.Box(new Vector3d(-0.3, -0.12, -0.15), new Vector3d(0.3, -0.02, 0.15), 1);
            MeshEditor.Append(m, slab);
            return m;
        }

        /// <summary>
        /// Stepped T-fin where a narrow recessed convex step edge is buried inside a nearby wall's offset
        /// while the perpendicular convex edge sharing the SAME corner vertex protrudes into free space.
        /// Dropping the buried wedge without calling record_vertex_convex_edge (M10) omits the exposed corner.
        /// </summary>
        static DMesh3 MakeStepWithBuriedAndExposedAdjacentEdges()
        {
            DMesh3 body = QuadBooleanScenarioShapes.Box(new Vector3d(-0.5, -0.5, -0.5), new Vector3d(0.5, 0.5, 0.5), 1);
            DMesh3 ledge = QuadBooleanScenarioShapes.Box(new Vector3d(0.45, -0.04, -0.04), new Vector3d(0.56, 0.04, 0.45), 1);
            var eb = new ExactMeshBoolean(body, ledge, ExactMeshBoolean.Operations.Union);
            Assert.True(eb.Compute() && eb.Status == ExactMeshBoolean.BooleanStatus.Success, eb.Error);
            return eb.Result;
        }

        static void AssertABBitIdentical(DMesh3 mesh, MeshMiteredOffset.OffsetModes mode, double d, double ml, string label,
            bool expectDrops = false, bool expectEmpty = false)
        {
            var opOff = new MeshMiteredOffset {
                Mesh = new DMesh3(mesh),
                Mode = mode,
                Distance = d,
                MiterLimit = ml,
                OctreeCertifiedDropEnabled = false,
                LeaveOutCoveredLines = false        // (which lines are left out depends on the polyhedra, so the drop changes the triangles of flat faces there; that path is checked below)
            };
            bool okOff = opOff.Compute();

            var opOn = new MeshMiteredOffset {
                Mesh = new DMesh3(mesh),
                Mode = mode,
                Distance = d,
                MiterLimit = ml,
                OctreeCertifiedDropEnabled = true,
                OutwardOctreeDrop = true,
                LeaveOutCoveredLines = false
            };
            bool okOn = opOn.Compute();

            Assert.Equal(okOff, okOn);
            Assert.Equal(opOff.Status, opOn.Status);
            if (expectEmpty) {
                Assert.Equal(MeshMiteredOffset.OffsetStatus.Empty, opOn.Status);
                Assert.True(opOn.OctreeProvedInwardEmpty, $"{label}: expected OctreeProvedInwardEmpty");
                return;
            }

            Assert.True(okOn && opOn.Status == MeshMiteredOffset.OffsetStatus.Success, $"{label}: {opOn.Error}");
            Assert.False(opOn.OctreeProvedInwardEmpty, $"{label}: non-empty solid must not set OctreeProvedInwardEmpty");
            if (expectDrops) {
                Assert.True(opOn.OctreeDroppedPrisms > 0 || opOn.OctreeDroppedWedges > 0, $"{label}: expected buried drops");
                Assert.True(opOn.OctreeFillerBoxes > 0, $"{label}: expected cuboid fillers");
            }
            Assert.Equal("", Invariance.Difference(opOff.Result, opOn.Result));
            Assert.Equal("", MeshRobustRepair.NotCleanReason(opOn.Result, checkSelfIntersections: true));
            var oracle = MiteredOffsetOracle.CheckSampledContainment(mesh, opOn.Result, mode, d, ml);
            Assert.True(oracle.Passed, $"{label}: {oracle.FailureSummary}");

            // the default: the same solid
            var opCovers = new MeshMiteredOffset { Mesh = new DMesh3(mesh), Mode = mode, Distance = d, MiterLimit = ml, OutwardOctreeDrop = true };
            Assert.True(opCovers.Compute(), $"{label}: {opCovers.Error}");
            Assert.Equal("", MeshRobustRepair.NotCleanReason(opCovers.Result, checkSelfIntersections: true));
            double volume = Invariance.Volume(opOff.Result);
            Assert.True(Math.Abs(Invariance.Volume(opCovers.Result) - volume) <= 1e-9 * volume, $"{label}: volume");
        }

        [Fact]
        public void AB_BitIdentical_BuriedDropInward()
        {
            // Partially-collapsed Inward (prisms + wedges + corners dropped, thick block survives)
            AssertABBitIdentical(MakeBlockWithThinKnob(edgeVertices: 2, knobRadius: 0.06),
                MeshMiteredOffset.OffsetModes.Inward, 0.12, 4.0, "BlockWithThinKnob_In", expectDrops: true);
        }

        [Fact]
        public void AB_BitIdentical_BuriedDropOutwardAndInwardEmpty()
        {
            // 1. Closed-up small interior spherical cavity (Outward)
            AssertABBitIdentical(MakeBlockWithSmallSphericalCavity(edgeVertices: 2, cavityRadius: 0.06),
                MeshMiteredOffset.OffsetModes.Outward, 0.12, 4.0, "SmallCavity_Out", expectDrops: true);

            // 2. Fully-consumed thin torus (both On and Off return Empty; kills M4)
            AssertABBitIdentical(MakeThinTorus(majorSegs: 6, minorSegs: 6, majorR: 1.0, minorR: 0.08),
                MeshMiteredOffset.OffsetModes.Inward, 0.14, 4.0, "ThinTorus_Empty", expectEmpty: true);
        }

        [Fact]
        public void AB_BitIdentical_SurvivingCoreAcuteMiterAndMixedBuriedVertex()
        {
            // 1. Concave L-block (Inward and Outward)
            DMesh3 lBlock = MakeConcaveLBlock();
            AssertABBitIdentical(lBlock, MeshMiteredOffset.OffsetModes.Inward, 0.10, 4.0, "ConcaveL_In");
            AssertABBitIdentical(lBlock, MeshMiteredOffset.OffsetModes.Outward, 0.10, 4.0, "ConcaveL_Out");

            // 2. Compact non-convex solid whose surviving core [-0.0002, 0.0002]^3 is smaller than depth-11 leaf
            //    radius (well under the probe budget) so prove_box_empty hits OctreeMaxEmptyDepth (kills M8).
            DMesh3 coreA = QuadBooleanScenarioShapes.Box(new Vector3d(-0.1002, -0.1002, -0.1002), new Vector3d(0.1002, 0.1002, 0.1002), 1);
            DMesh3 coreB = QuadBooleanScenarioShapes.Box(new Vector3d(0.05, -0.03, -0.03), new Vector3d(0.12, 0.03, 0.03), 1);
            var coreU = new ExactMeshBoolean(coreA, coreB, ExactMeshBoolean.Operations.Union);
            Assert.True(coreU.Compute() && coreU.Status == ExactMeshBoolean.BooleanStatus.Success, coreU.Error);
            AssertABBitIdentical(coreU.Result,
                MeshMiteredOffset.OffsetModes.Inward, 0.10, 4.0, "ThinSurvivingCore_In");

            // 3. Sharp acute blade near backing wall with large MiterLimit=16 (apex protrudes past oct.Root)
            AssertABBitIdentical(MakeAcuteBladeWithBackingWall(),
                MeshMiteredOffset.OffsetModes.Outward, 0.15, 16.0, "AcuteBladeLargeMiter_Out");

            // 4. Mixed vertex with one buried convex edge and one exposed adjacent convex edge (kills M10)
            AssertABBitIdentical(MakeStepWithBuriedAndExposedAdjacentEdges(),
                MeshMiteredOffset.OffsetModes.Outward, 0.12, 4.0, "MixedBuriedExposedVertex_Out");

            // 5. Tightest bevel bound MiterLimit = 1.0 (bevel distance 1.0*d vs OctreeCertFraction = 0.992*d)
            AssertABBitIdentical(MakeBlockWithSmallSphericalCavity(edgeVertices: 2, cavityRadius: 0.06),
                MeshMiteredOffset.OffsetModes.Outward, 0.12, 1.0, "SmallCavity_MiterLimit1_Out", expectDrops: true);
        }

        [Fact]
        public void CertifiedPointTriangleDistUpper_ExceedsExactDistanceAndFailsClosed()
        {
            // Non-dyadic distance: c = (0, 0, 0) to plane x + y + z = 1 has exact dist = 1 / sqrt(3).
            Vector3d v0 = new Vector3d(1, 0, 0);
            Vector3d v1 = new Vector3d(0, 1, 0);
            Vector3d v2 = new Vector3d(0, 0, 1);
            Vector3d c = Vector3d.Zero;
            var dp = new DistPoint3Triangle3(c, new Triangle3d(v0, v1, v2)).Compute();
            double hi = MeshMiteredOffset.CertifiedPointTriangleDistUpper(c, v0, v1, v2, dp.TriangleBaryCoords);
            double exactApprox = Math.Sqrt(1.0 / 3.0);
            // Certified upper bound must be >= exact 1/sqrt(3) (strictly above ExactInterval.Down(exactApprox))
            // and tight within a handful of ulps (kills M1: Sqrt.Lo instead of Sqrt.Hi).
            Assert.True(hi * hi >= 1.0 / 3.0 || ExactInterval.Up(hi * hi) >= 1.0 / 3.0);
            Assert.True(hi > exactApprox, $"expected certified upper bound {hi:R} > double sqrt(1/3) {exactApprox:R}");
            Assert.True(hi < exactApprox * (1.0 + 1e-13));

            // Even with corrupted/negative barycentric coordinates, result is still a valid upper bound of dist(c, T).
            double hiBadBary = MeshMiteredOffset.CertifiedPointTriangleDistUpper(c, v0, v1, v2, new Vector3d(-5, -2, -1));
            Assert.True(hiBadBary >= 1.0 && hiBadBary < 1.0 + 1e-13);

            // Non-finite inputs fail closed to +infinity.
            double hiInf = MeshMiteredOffset.CertifiedPointTriangleDistUpper(
                new Vector3d(double.PositiveInfinity, 0, 0), v0, v1, v2, dp.TriangleBaryCoords);
            Assert.True(double.IsPositiveInfinity(hiInf));
        }

        [Fact]
        public void CertifiedBoxCenterAndRadiusHi_BoundsAllEightCornersAtAllScales()
        {
            // Asymmetric non-cubic box + extreme scales (kills M2: dropping mz or using Lo instead of Hi).
            double[] scales = { Math.Pow(2.0, -200), 1.0, Math.Pow(2.0, 200) };
            foreach (double s in scales) {
                Vector3d min = new Vector3d(0.1 * s, -0.3 * s, 0.2 * s);
                Vector3d max = new Vector3d(0.4 * s, 0.5 * s, 1.9 * s);
                MeshMiteredOffset.CertifiedBoxCenterAndRadiusHi(min, max, out Vector3d c, out double rBHi, out double rBSqHi);
                for (int mask = 0; mask < 8; ++mask) {
                    Vector3d corner = new Vector3d(
                        (mask & 1) == 0 ? min.x : max.x,
                        (mask & 2) == 0 ? min.y : max.y,
                        (mask & 4) == 0 ? min.z : max.z);
                    double exactSq = (corner - c).LengthSquared;
                    double exactR = (corner - c).Length;
                    Assert.True(rBSqHi >= exactSq, $"scale {s}: rBSqHi {rBSqHi:R} < exactSq {exactSq:R}");
                    Assert.True(rBHi >= exactR, $"scale {s}: rBHi {rBHi:R} < exactR {exactR:R}");
                }
            }
        }

        [Fact]
        public void ExactSurfaceBvh_BoxDisjointFromSurface_DistinguishesCrossingTouchingAndSeparatedTriangles()
        {
            // Single diagonal triangle in plane x + y + z = 0.5 with vertices (0.5,0,0), (0,0.5,0), (0,0,0.5).
            var m = new DMesh3();
            int a = m.AppendVertex(new Vector3d(0.5, 0.0, 0.0));
            int b = m.AppendVertex(new Vector3d(0.0, 0.5, 0.0));
            int c = m.AppendVertex(new Vector3d(0.0, 0.0, 0.5));
            m.AppendTriangle(a, b, c);
            var bvh = MeshMiteredOffset.ExactSurfaceBvh.Build(m);
            Assert.NotNull(bvh);

            // 1. Box crossed by the diagonal triangle (center off-plane at (0.2, 0.2, 0.2), plane cuts corners):
            //    MUST return false (kills M3: skipping plane/SAT checks or returning true on AABB overlap).
            Vector3d crossMin = new Vector3d(0.1, 0.1, 0.1), crossMax = new Vector3d(0.3, 0.3, 0.3);
            MeshMiteredOffset.CertifiedBoxCenterAndRadiusHi(crossMin, crossMax, out Vector3d cc, out _, out double crSqHi);
            Assert.False(bvh.BoxDisjointFromSurface(crossMin, crossMax, cc, crSqHi));

            // 2. Box touching vertex (0.5, 0, 0) exactly on its corner: MUST return false.
            Vector3d touchMin = new Vector3d(0.5, 0.0, 0.0), touchMax = new Vector3d(0.7, 0.2, 0.2);
            MeshMiteredOffset.CertifiedBoxCenterAndRadiusHi(touchMin, touchMax, out Vector3d tc, out _, out double trSqHi);
            Assert.False(bvh.BoxDisjointFromSurface(touchMin, touchMax, tc, trSqHi));

            // 2b. Exact-zero edge-cross-axis touch at origin: triangle (0,0,0)-(1,1,0)-(0,0,1) touches box
            //     [0,1] x [-1,0] x [0,1] along x=y=0 so the 2D separating axis (e.y,-e.x)=(1,-1) gives exact [0,0]
            //     for both triangle min and box max -> MUST return false (kills M4: < mutated to <=).
            var mTouch0 = new DMesh3();
            int z0 = mTouch0.AppendVertex(new Vector3d(0.0, 0.0, 0.0));
            int z1 = mTouch0.AppendVertex(new Vector3d(1.0, 1.0, 0.0));
            int z2 = mTouch0.AppendVertex(new Vector3d(0.0, 0.0, 1.0));
            mTouch0.AppendTriangle(z0, z1, z2);
            var bvhTouch0 = MeshMiteredOffset.ExactSurfaceBvh.Build(mTouch0);
            Vector3d t0Min = new Vector3d(0.0, -1.0, 0.0), t0Max = new Vector3d(1.0, 0.0, 1.0);
            MeshMiteredOffset.CertifiedBoxCenterAndRadiusHi(t0Min, t0Max, out Vector3d t0c, out _, out double t0rSqHi);
            Assert.False(bvhTouch0.BoxDisjointFromSurface(t0Min, t0Max, t0c, t0rSqHi));

            // 3. Box whose AABB overlaps the triangle's AABB [0,0.5]^3, strictly above plane x+y+z=0.5:
            Vector3d sepMin = new Vector3d(0.30, 0.30, 0.30), sepMax = new Vector3d(0.45, 0.45, 0.45);
            MeshMiteredOffset.CertifiedBoxCenterAndRadiusHi(sepMin, sepMax, out Vector3d sc, out _, out double srSqHi);
            Assert.True(bvh.BoxDisjointFromSurface(sepMin, sepMax, sc, srSqHi));

            // 4. Box genuinely straddling the triangle's supporting plane z = 0 AND overlapping its AABB [0,1]x[0,1]x[0,0],
            //    so plane_lower_squared_exceeds MUST return false and ONLY triangle_strictly_separated_from_box separates it
            //    (kills replacing triangle_strictly_separated_from_box with return false).
            var m2 = new DMesh3();
            Vector3d q0 = new Vector3d(0.0, 0.0, 0.0), q1 = new Vector3d(1.0, 0.0, 0.0), q2 = new Vector3d(0.0, 1.0, 0.0);
            int p0 = m2.AppendVertex(q0), p1 = m2.AppendVertex(q1), p2 = m2.AppendVertex(q2);
            m2.AppendTriangle(p0, p1, p2);
            var bvh2 = MeshMiteredOffset.ExactSurfaceBvh.Build(m2);
            Vector3d satMin = new Vector3d(0.6, 0.6, -0.05), satMax = new Vector3d(0.9, 0.9, 0.05);
            MeshMiteredOffset.CertifiedBoxCenterAndRadiusHi(satMin, satMax, out Vector3d satC, out _, out double satRSqHi);
            Assert.False(CertifiedPointMeshDistance.plane_lower_squared_exceeds(q0, q1, q2, satC, satRSqHi));
            Assert.True(bvh2.BoxDisjointFromSurface(satMin, satMax, satC, satRSqHi));
            Assert.True(MeshMiteredOffset.ExactSurfaceBvh.triangle_strictly_separated_from_box(q0, q1, q2, satMin, satMax));
            Assert.True(MeshMiteredOffset.ExactSurfaceBvh.triangle_strictly_separated_from_box(q0, q2, q1, satMin, satMax));

            // 5. Direct negative-normal 3D SAT check (kills flipping nx >= 0 corner selection in separated_on_axis_3d):
            //    triangle with reversed winding has face normal fn = (-0.25, -0.25, -0.25).
            Vector3d va = new Vector3d(0.5, 0.0, 0.0), vb = new Vector3d(0.0, 0.5, 0.0), vc = new Vector3d(0.0, 0.0, 0.5);
            Assert.False(MeshMiteredOffset.ExactSurfaceBvh.triangle_strictly_separated_from_box(va, vc, vb, crossMin, crossMax));
            Assert.True(MeshMiteredOffset.ExactSurfaceBvh.triangle_strictly_separated_from_box(va, vc, vb, sepMin, sepMax));

            // 6. Skewed geometrically-spaced 200-triangle mesh (Finding 3): balanced BVH fallback keeps depth < 64
            //    so BoxDisjointFromSurface still proves disjointness without overflowing its fixed stack.
            var mSkew = new DMesh3();
            for (int i = 0; i < 200; ++i) {
                double x = Math.Pow(2.0, -i);
                int i0 = mSkew.AppendVertex(new Vector3d(x, 0.0, 0.0));
                int i1 = mSkew.AppendVertex(new Vector3d(x, 0.01, 0.0));
                int i2 = mSkew.AppendVertex(new Vector3d(x, 0.0, 0.01));
                mSkew.AppendTriangle(i0, i1, i2);
            }
            var bvhSkew = MeshMiteredOffset.ExactSurfaceBvh.Build(mSkew);
            Vector3d skMin = new Vector3d(0.0, 0.5, 0.5), skMax = new Vector3d(0.5, 0.8, 0.8);
            MeshMiteredOffset.CertifiedBoxCenterAndRadiusHi(skMin, skMax, out Vector3d skC, out _, out double skRSqHi);
            Assert.True(bvhSkew.BoxDisjointFromSurface(skMin, skMax, skC, skRSqHi));
        }

        [Fact]
        public void CertifiedPlaneRhsHi_And_BoxStrictlySeparatedByPlanes_RespectsLastVertexTouchAndRootBounds()
        {
            // Last vertex (index 3) is the unique extreme along n = (1, 0, 0): kills M5 (omitting last vertex).
            var verts = new Vector3d[] {
                new Vector3d(0.0, 0.0, 0.0),
                new Vector3d(0.2, 1.0, 0.0),
                new Vector3d(0.3, 0.0, 1.0),
                new Vector3d(1.0, 0.5, 0.5)
            };
            Vector3d nPos = new Vector3d(1.0, 0.0, 0.0);
            double rhsPos = MeshMiteredOffset.CertifiedPlaneRhsHi(nPos, verts, verts.Length);
            Assert.True(rhsPos >= 1.0);
            var planesPos = new (Vector3d n, double rhsHi)[] { (nPos, rhsPos) };

            // Box containing x in [0.5, 1.5]: overlaps last vertex at x=1.0 -> MUST NOT be separated (kills M5).
            Assert.False(MeshMiteredOffset.BoxStrictlySeparatedByPlanes(
                new Vector3d(0.5, 0.0, 0.0), new Vector3d(1.5, 1.0, 1.0), planesPos, 1));

            // Exact minDot.Lo == rhsHi boundary -> MUST NOT be separated (kills M6: > mutated to >=).
            double exactBoundary = (ExactInterval.Of(1.0) * ExactInterval.Of(1.0)
                                  + ExactInterval.Of(0.0) * ExactInterval.Of(0.0)
                                  + ExactInterval.Of(0.0) * ExactInterval.Of(0.0)).Lo;
            var planesExact = new (Vector3d n, double rhsHi)[] { (nPos, exactBoundary) };
            Assert.False(MeshMiteredOffset.BoxStrictlySeparatedByPlanes(
                new Vector3d(1.0, 0.0, 0.0), new Vector3d(2.0, 1.0, 1.0), planesExact, 1));

            // Box strictly beyond rhsPos -> MUST be separated.
            Assert.True(MeshMiteredOffset.BoxStrictlySeparatedByPlanes(
                new Vector3d(1.01, 0.0, 0.0), new Vector3d(2.0, 1.0, 1.0), planesPos, 1));

            // Mixed-sign normal n = (-1, 2, -3): verifies min/max corner choice for negative components.
            Vector3d nMix = new Vector3d(-1.0, 2.0, -3.0);
            double rhsMix = MeshMiteredOffset.CertifiedPlaneRhsHi(nMix, verts, verts.Length);
            var planesMix = new (Vector3d n, double rhsHi)[] { (nMix, rhsMix) };
            Assert.True(MeshMiteredOffset.BoxStrictlySeparatedByPlanes(
                new Vector3d(-3.0, 5.0, -3.0), new Vector3d(-2.0, 6.0, -2.0), planesMix, 1));
            Assert.False(MeshMiteredOffset.BoxStrictlySeparatedByPlanes(
                new Vector3d(-1.0, -1.0, -1.0), new Vector3d(1.0, 1.0, 1.0), planesMix, 1));

            // Root-containment guard (kills M7): octree root is CoveredEmit on [-1, 1]^3, while a sharp mitered
            // wedge has its base inside [-1, 1]^3 and its miter apex protruding to x = 2.5 outside RootMax.
            // Without box_inside_box(box, oct.RootMin, oct.RootMax), is_poly_covered_by_octree would return true
            // because the octree only covers [-1, 1]^3!
            var rootNode = new MeshMiteredOffset.CertifiedOctNode {
                Min = new Vector3d(-1.0, -1.0, -1.0),
                Max = new Vector3d(1.0, 1.0, 1.0),
                State = MeshMiteredOffset.OctCellState.CoveredEmit
            };
            var oct = new MeshMiteredOffset.CertifiedOctree {
                Root = rootNode,
                RootMin = rootNode.Min,
                RootMax = rootNode.Max,
                RootSize = 2.0
            };
            var ptsA = new Vector3d[] { new Vector3d(0.0, 0.0, -0.5), new Vector3d(0.5, 0.2, -0.5), new Vector3d(2.5, 0.0, -0.5), new Vector3d(0.5, -0.2, -0.5) };
            var ptsB = new Vector3d[] { new Vector3d(0.0, 0.0, 0.5), new Vector3d(0.5, 0.2, 0.5), new Vector3d(2.5, 0.0, 0.5), new Vector3d(0.5, -0.2, 0.5) };
            Assert.False(MeshMiteredOffset.try_drop_wedge_prism_by_octree(oct, ptsA, ptsB));
            // Same wedge entirely inside [-1, 1]^3 MUST drop and mark rootNode.Used.
            ptsA[2] = new Vector3d(0.9, 0.0, -0.5);
            ptsB[2] = new Vector3d(0.9, 0.0, 0.5);
            Assert.True(MeshMiteredOffset.try_drop_wedge_prism_by_octree(oct, ptsA, ptsB));
            Assert.True(rootNode.Used);
        }

        [Fact]
        public void OctreeFillerBoxes_TrackedInProvenanceAndDropPrismsWedgesAndCorners()
        {
            DMesh3 cav = MakeBlockWithSmallSphericalCavity(edgeVertices: 6, cavityRadius: 0.06);
            var opCav = new MeshMiteredOffset {
                Mesh = new DMesh3(cav),
                OutwardOctreeDrop = true,
                Mode = MeshMiteredOffset.OffsetModes.Outward,
                Distance = 0.12,
                MiterLimit = 4.0
            };
            var provCav = MiteredOffsetProvenance.ComputeWithProvenance(opCav, out bool okCav);
            Assert.True(okCav && opCav.Status == MeshMiteredOffset.OffsetStatus.Success, opCav.Error);
            Assert.True(opCav.OctreeDroppedPrisms > 0, "expected buried prisms dropped on closed cavity");
            Assert.True(opCav.OctreeDroppedWedges > 0, "expected buried wedges dropped on closed cavity");
            Assert.True(opCav.OctreeDroppedCorners > 0, "expected buried corners dropped on closed cavity");
            Assert.True(opCav.OctreeFillerBoxes > 0, "expected cuboid fillers emitted on closed cavity");
            Assert.Equal(opCav.OctreeFillerBoxes, provCav.FillerPolyCount);
            Assert.True(provCav.InputTrisByKind[(int)MeshMiteredOffset.OffsetPrimitiveKind.OctreeFiller] > 0);
            Assert.Equal(opCav.PolyhedraCount, provCav.PrismPolyCount + provCav.WedgePolyCount + provCav.CornerPolyCount + provCav.FillerPolyCount);

            DMesh3 knob = MakeBlockWithThinKnob(edgeVertices: 3, knobRadius: 0.06);
            var opKnob = new MeshMiteredOffset {
                Mesh = new DMesh3(knob),
                Mode = MeshMiteredOffset.OffsetModes.Inward,
                Distance = 0.12,
                MiterLimit = 4.0
            };
            var provKnob = MiteredOffsetProvenance.ComputeWithProvenance(opKnob, out bool okKnob);
            Assert.True(okKnob && opKnob.Status == MeshMiteredOffset.OffsetStatus.Success, opKnob.Error);
            Assert.True(opKnob.OctreeDroppedPrisms > 0, "expected buried prisms dropped on thin knob");
            Assert.True(opKnob.OctreeDroppedWedges > 0, "expected buried wedges dropped on thin knob");
            Assert.True(opKnob.OctreeDroppedCorners > 0, "expected buried corners dropped on thin knob");
            Assert.True(opKnob.OctreeFillerBoxes > 0, "expected cuboid fillers emitted on thin knob");
            Assert.Equal(opKnob.OctreeFillerBoxes, provKnob.FillerPolyCount);
            Assert.Equal(opKnob.PolyhedraCount, provKnob.PrismPolyCount + provKnob.WedgePolyCount + provKnob.CornerPolyCount + provKnob.FillerPolyCount);
        }

        [Fact]
        public void OctreeCertifiedDrop_WorkCountersDeterministicAndCapsRespected()
        {
            // 1. Exact work-counter invariance across 2^k Similarity frames and vertex renumbering (Class 16).
            DMesh3 torus = MakeThinTorus(majorSegs: 12, minorSegs: 8, majorR: 1.0, minorR: 0.08);
            var opRef = new MeshMiteredOffset {
                Mesh = new DMesh3(torus),
                Mode = MeshMiteredOffset.OffsetModes.Inward,
                Distance = 0.12,
                MiterLimit = 4.0
            };
            Assert.True(opRef.Compute() && opRef.Status == MeshMiteredOffset.OffsetStatus.Empty, opRef.Error);
            int refNodes = opRef.OctreeNodesVisited;
            int refProbes = opRef.OctreeEmptyProbes;
            Assert.True(refNodes > 0 && refNodes <= 65536);
            Assert.False(opRef.OctreeHitNodeCap);
            Assert.False(opRef.OctreeHitEmptyProbeCap);

            // Reverse vertex/triangle order (renumbering): octree spatial structure & work count stay identical.
            var renum = new DMesh3();
            int nVerts = torus.VertexCount;
            var vmap = new int[nVerts];
            for (int i = nVerts - 1; i >= 0; --i)
                vmap[i] = renum.AppendVertex(torus.GetVertex(i));
            var tris = new List<Index3i>(torus.Triangles());
            for (int i = tris.Count - 1; i >= 0; --i)
                renum.AppendTriangle(vmap[tris[i].a], vmap[tris[i].b], vmap[tris[i].c]);
            var opRenum = new MeshMiteredOffset {
                Mesh = renum,
                Mode = MeshMiteredOffset.OffsetModes.Inward,
                Distance = 0.12,
                MiterLimit = 4.0
            };
            Assert.True(opRenum.Compute() && opRenum.Status == MeshMiteredOffset.OffsetStatus.Empty, opRenum.Error);
            Assert.Equal(refNodes, opRenum.OctreeNodesVisited);
            Assert.Equal(refProbes, opRenum.OctreeEmptyProbes);

            // Exact 2^k scale frames preserve work counts identically.
            foreach (Similarity s in Similarity.All()) {
                if (!s.IsExact) continue;
                var opS = new MeshMiteredOffset {
                    Mesh = Invariance.Transformed(torus, s),
                    Mode = MeshMiteredOffset.OffsetModes.Inward,
                    Distance = s.ApplyLength(0.12),
                    MiterLimit = 4.0
                };
                Assert.True(opS.Compute() && opS.Status == MeshMiteredOffset.OffsetStatus.Empty, opS.Error);
                Assert.Equal(refNodes, opS.OctreeNodesVisited);
                Assert.Equal(refProbes, opS.OctreeEmptyProbes);
            }

            // 2. 3-size scaling check (Class 14): work stays bounded well under 65,536 across growing tessellations.
            foreach (var (maj, min) in new[] { (12, 8), (16, 10), (24, 16) }) {
                var opSz = new MeshMiteredOffset {
                    Mesh = MakeThinTorus(maj, min, majorR: 1.0, minorR: 0.08),
                    Mode = MeshMiteredOffset.OffsetModes.Inward,
                    Distance = 0.12,
                    MiterLimit = 4.0
                };
                Assert.True(opSz.Compute() && opSz.Status == MeshMiteredOffset.OffsetStatus.Empty, opSz.Error);
                Assert.True(opSz.OctreeNodesVisited > 0 && opSz.OctreeNodesVisited <= 65536);
                Assert.True(opSz.OctreeEmptyProbes <= 65536);
            }

            // 3. Shipped OctreeMaxEmptyProbes = 65536 cap hit (Class 6): wide thin plate (thickness 0.1960, d=0.10)
            //    has half-thickness 0.0980: depth-10 fails certLimit (0.0992), depth-11 passes (0.0980 + rB < 0.0992),
            //    so traversal spans >65k depth-11 cells and hits OctreeHitEmptyProbeCap cleanly before falling back
            //    to ExactMeshBoolean which returns Empty.
            DMesh3 widePlate = QuadBooleanScenarioShapes.Box(new Vector3d(-0.5, -0.5, 0.0), new Vector3d(0.5, 0.5, 0.1960), 1);
            DMesh3 notch = QuadBooleanScenarioShapes.Box(new Vector3d(0.2, 0.2, -0.1), new Vector3d(0.6, 0.6, 0.3), 1);
            var ebPlate = new ExactMeshBoolean(widePlate, notch, ExactMeshBoolean.Operations.Difference);
            Assert.True(ebPlate.Compute() && ebPlate.Status == ExactMeshBoolean.BooleanStatus.Success, ebPlate.Error);
            var opCap = new MeshMiteredOffset {
                Mesh = ebPlate.Result,
                Mode = MeshMiteredOffset.OffsetModes.Inward,
                Distance = 0.10,
                MiterLimit = 4.0
            };
            Assert.True(opCap.Compute() && opCap.Status == MeshMiteredOffset.OffsetStatus.Empty, opCap.Error);
            Assert.True(opCap.OctreeHitEmptyProbeCap, "expected OctreeMaxEmptyProbes cap to be exercised");
            Assert.False(opCap.OctreeProvedInwardEmpty);

            // 4. Deterministic in-loop cancellation inside build_certified_octree (kills removing build_node poll):
            //    with a pre-cancelled token, build_node aborts at nodeCount == 64 instead of visiting all refNodes.
            using (var cts = new System.Threading.CancellationTokenSource()) {
                cts.Cancel();
                var opCancel = new MeshMiteredOffset { Cancellation = cts.Token };
                Assert.Null(opCancel.build_certified_octree(torus, 0.12, isOutward: false));
                Assert.True(opCancel.OctreeNodesVisited <= 128 && opCancel.OctreeNodesVisited < refNodes,
                    $"expected early abort inside build_node, got {opCancel.OctreeNodesVisited} vs {refNodes}");
            }
        }
    }
}
