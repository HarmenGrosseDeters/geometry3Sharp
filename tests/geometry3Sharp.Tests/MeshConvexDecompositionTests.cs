// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    public class MeshConvexDecompositionTests
    {
        public static DMesh3 MakeBox(double x0, double y0, double z0, double x1, double y1, double z1)
        {
            var m = new DMesh3();
            int i000 = m.AppendVertex(new Vector3d(x0, y0, z0));
            int i100 = m.AppendVertex(new Vector3d(x1, y0, z0));
            int i110 = m.AppendVertex(new Vector3d(x1, y1, z0));
            int i010 = m.AppendVertex(new Vector3d(x0, y1, z0));
            int i001 = m.AppendVertex(new Vector3d(x0, y0, z1));
            int i101 = m.AppendVertex(new Vector3d(x1, y0, z1));
            int i111 = m.AppendVertex(new Vector3d(x1, y1, z1));
            int i011 = m.AppendVertex(new Vector3d(x0, y1, z1));
            void Quad(int a, int b, int c, int d)
            {
                m.AppendTriangle(a, b, c);
                m.AppendTriangle(a, c, d);
            }
            Quad(i000, i010, i110, i100);
            Quad(i001, i101, i111, i011);
            Quad(i000, i100, i101, i001);
            Quad(i110, i010, i011, i111);
            Quad(i000, i001, i011, i010);
            Quad(i100, i110, i111, i101);
            return m;
        }

        static DMesh3 ExactUnion(params DMesh3[] meshes)
        {
            var b = new ExactMeshBoolean(meshes, ExactMeshBoolean.Operations.Union) {
                SafeRounding = true,
                StrictRounding = true
            };
            Assert.True(b.Compute() && b.RoundingClean, "ExactUnion failed: " + b.Status + " " + b.Error);
            return b.Result;
        }

        static DMesh3 ExactDiff(DMesh3 a, params DMesh3[] tools)
        {
            var list = new List<DMesh3>(1 + tools.Length) { a };
            list.AddRange(tools);
            var b = new ExactMeshBoolean(list, ExactMeshBoolean.Operations.Difference) {
                SafeRounding = true,
                StrictRounding = true
            };
            Assert.True(b.Compute() && b.RoundingClean, "ExactDiff failed: " + b.Status + " " + b.Error);
            return b.Result;
        }

        public static DMesh3 BuildLBracket()
        {
            return ExactUnion(
                MakeBox(0, 0, 0, 2, 0.5, 1),
                MakeBox(0, 0, 0, 0.5, 2, 1));
        }

        public static DMesh3 BuildHollowOpenBox()
        {
            return ExactDiff(
                MakeBox(0, 0, 0, 2, 2, 2),
                MakeBox(0.3, 0.3, -0.5, 1.7, 1.7, 2.5));
        }

        public static DMesh3 BuildSlottedToaster()
        {
            // Slot width 0.12 on diagonal sqrt(4+1+1.44)=2.538 => ~0.047*diag (strict slot preservation)
            DMesh3 body = MakeBox(0, 0, 0, 2.0, 1.0, 1.2);
            DMesh3 slot1 = MakeBox(0.25, 0.20, 0.20, 1.75, 0.32, 1.5);
            DMesh3 slot2 = MakeBox(0.25, 0.68, 0.20, 1.75, 0.80, 1.5);
            return ExactDiff(body, slot1, slot2);
        }

        public static DMesh3 BuildTorus(int majorSegs, int minorSegs, double majorR, double minorR)
        {
            var m = new DMesh3();
            int[,] vids = new int[majorSegs, minorSegs];
            for (int i = 0; i < majorSegs; ++i) {
                double phi = 2.0 * Math.PI * i / majorSegs;
                double cp = Math.Cos(phi), sp = Math.Sin(phi);
                for (int j = 0; j < minorSegs; ++j) {
                    double theta = 2.0 * Math.PI * j / minorSegs;
                    double ct = Math.Cos(theta), st = Math.Sin(theta);
                    double r = majorR + minorR * ct;
                    vids[i, j] = m.AppendVertex(new Vector3d(r * cp, r * sp, minorR * st));
                }
            }
            for (int i = 0; i < majorSegs; ++i) {
                int i1 = (i + 1) % majorSegs;
                for (int j = 0; j < minorSegs; ++j) {
                    int j1 = (j + 1) % minorSegs;
                    int a = vids[i, j], b = vids[i1, j], c = vids[i1, j1], d = vids[i, j1];
                    m.AppendTriangle(a, b, c);
                    m.AppendTriangle(a, c, d);
                }
            }
            return m;
        }

        public static DMesh3 BuildNestedHollowSphere(int res = 8)
        {
            var outer = new Sphere3Generator_NormalizedCube { Radius = 1.0, EdgeVertices = res }.Generate().MakeDMesh();
            var inner = new Sphere3Generator_NormalizedCube { Radius = 0.6, EdgeVertices = res }.Generate().MakeDMesh();
            inner.ReverseOrientation();
            var merged = new DMesh3(outer);
            MeshEditor.Append(merged, inner);
            return merged;
        }

        static bool AnyHullContainsPoint(IReadOnlyList<DMesh3> hulls, Vector3d p)
        {
            for (int i = 0; i < hulls.Count; ++i) {
                var ch = new ConvexHull3(hulls[i]) { BuildMesh = false };
                Assert.True(ch.Compute());
                if (ch.PointLocation(p) < 0)
                    return true;
            }
            return false;
        }

        static DMesh3 PermuteMesh(DMesh3 src, int seed)
        {
            var vids = new List<int>(src.VertexIndices());
            var tids = new List<int>(src.TriangleIndices());
            var rng = new Random(seed);
            for (int i = vids.Count - 1; i > 0; --i) {
                int j = rng.Next(i + 1);
                (vids[i], vids[j]) = (vids[j], vids[i]);
            }
            for (int i = tids.Count - 1; i > 0; --i) {
                int j = rng.Next(i + 1);
                (tids[i], tids[j]) = (tids[j], tids[i]);
            }
            var dst = new DMesh3();
            var map = new Dictionary<int, int>();
            for (int i = 0; i < vids.Count; ++i)
                map[vids[i]] = dst.AppendVertex(src.GetVertex(vids[i]));
            for (int i = 0; i < tids.Count; ++i) {
                Index3i t = src.GetTriangle(tids[i]);
                dst.AppendTriangle(map[t.a], map[t.b], map[t.c]);
            }
            return dst;
        }

        [Fact]
        public void ConvexControls_ReturnSingleZeroConcavityHull()
        {
            var box = MakeBox(0, 0, 0, 1, 2, 3);
            var spherePts = new Sphere3Generator_NormalizedCube { Radius = 1.0, EdgeVertices = 6 }.Generate().MakeDMesh();
            var convexSphere = ConvexHull3.Compute(spherePts);

            // Regular octahedron: all faces are single triangles, so rotation preserves exact convexity.
            var oct = new DMesh3();
            int px = oct.AppendVertex(new Vector3d(1, 0, 0));
            int nx = oct.AppendVertex(new Vector3d(-1, 0, 0));
            int py = oct.AppendVertex(new Vector3d(0, 1, 0));
            int ny = oct.AppendVertex(new Vector3d(0, -1, 0));
            int pz = oct.AppendVertex(new Vector3d(0, 0, 1));
            int nz = oct.AppendVertex(new Vector3d(0, 0, -1));
            oct.AppendTriangle(px, py, pz);
            oct.AppendTriangle(py, nx, pz);
            oct.AppendTriangle(nx, ny, pz);
            oct.AppendTriangle(ny, px, pz);
            oct.AppendTriangle(py, px, nz);
            oct.AppendTriangle(nx, py, nz);
            oct.AppendTriangle(ny, nx, nz);
            oct.AppendTriangle(px, ny, nz);
            var rotOct = Invariance.Transformed(oct, Similarity.Rotated);

            foreach (DMesh3 m in new[] { box, convexSphere, rotOct }) {
                Assert.True(ConvexHull3.IsClosedMeshConvex(m));
                var d = new MeshConvexDecomposition(m);
                Assert.True(d.Compute(), d.Error);
                Assert.Single(d.Pieces);
                Assert.Equal(0.0, d.MaxConcavity);
                MeshConvexDecompositionOracleTests.AssertValidDecomposition(m, d, 0.0);
            }

            // A rotated triangulated box can have ~1 ulp non-planarity across quad diagonals.
            var rotBox = Invariance.Transformed(box, Similarity.Rotated);
            var dr = new MeshConvexDecomposition(rotBox);
            Assert.True(dr.Compute(), dr.Error);
            Assert.Single(dr.Pieces);
            MeshConvexDecompositionOracleTests.AssertValidDecomposition(rotBox, dr, 0.05 * dr.ReferenceScale);
        }

        [Fact]
        public void LBracket_AxisAlignedAndRotated_TwoHullsAndNotchClear()
        {
            DMesh3 l = BuildLBracket();
            foreach (Similarity sim in new[] { Similarity.Identity, Similarity.Rotated }) {
                DMesh3 m = Invariance.Transformed(l, sim);
                var d = new MeshConvexDecomposition(m) {
                    ConcavityThreshold = 0.01,
                    MctsIterations = 40
                };
                Assert.True(d.Compute(), $"{sim.Name}: {d.Error}");
                Assert.Equal(2, d.Pieces.Count);
                MeshConvexDecompositionOracleTests.AssertValidDecomposition(m, d, 0.01 * d.ReferenceScale);

                Vector3d notchPt = sim.Apply(new Vector3d(1.25, 1.25, 0.5));
                Assert.False(AnyHullContainsPoint(d.Hulls, notchPt), $"{sim.Name}: hull intrudes into L-bracket notch");
            }
        }

        [Fact]
        public void HollowOpenBox_CoacdFig9_AxisAlignedAndRotated_FourHullsWithMcts()
        {
            DMesh3 box = BuildHollowOpenBox();
            foreach (Similarity sim in new[] { Similarity.Identity, Similarity.Rotated }) {
                DMesh3 m = Invariance.Transformed(box, sim);
                var d = new MeshConvexDecomposition(m) {
                    ConcavityThreshold = 0.01,
                    SearchStrategy = ConvexSearchStrategy.Mcts,
                    PlaneSearchMode = ConvexPlaneSearchMode.Auto,
                    MctsIterations = 60,
                    MctsMaxDepth = 3
                };
                Assert.True(d.Compute(), $"{sim.Name}: {d.Error}");
                Assert.Equal(4, d.Pieces.Count);
                MeshConvexDecompositionOracleTests.AssertValidDecomposition(m, d, 0.01 * d.ReferenceScale);

                Vector3d holeCenter = sim.Apply(new Vector3d(1.0, 1.0, 1.0));
                Assert.False(AnyHullContainsPoint(d.Hulls, holeCenter), $"{sim.Name}: hull fills hollow open box interior");
            }
        }

        [Fact]
        public void SlottedToaster_PreservesNarrowSlots()
        {
            DMesh3 toaster = BuildSlottedToaster();
            var d = new MeshConvexDecomposition(toaster) {
                ConcavityThreshold = 0.02,
                MctsIterations = 50
            };
            Assert.True(d.Compute(), d.Error);
            MeshConvexDecompositionOracleTests.AssertValidDecomposition(toaster, d, 0.02 * d.ReferenceScale);

            // Check points deep inside both slots stay strictly outside all hulls.
            foreach (double y in new[] { 0.26, 0.74 }) {
                foreach (double x in new[] { 0.6, 1.0, 1.4 }) {
                    Assert.False(AnyHullContainsPoint(d.Hulls, new Vector3d(x, y, 0.8)),
                        $"hull intrudes into toaster slot at ({x}, {y}, 0.8)");
                }
            }
        }

        [Fact]
        public void Torus_PreservesBore()
        {
            DMesh3 torus = BuildTorus(14, 8, 1.0, 0.35);
            var dt = new MeshConvexDecomposition(torus) {
                ConcavityThreshold = 0.06,
                MaxHulls = 32,
                CandidatePlanesPerAxis = 12,
                MctsIterations = 30
            };
            Assert.True(dt.Compute(), dt.Error);
            MeshConvexDecompositionOracleTests.AssertValidDecomposition(torus, dt, 0.06 * dt.ReferenceScale);
            Assert.False(AnyHullContainsPoint(dt.Hulls, Vector3d.Zero), "torus bore filled by hull");
        }

        [Fact]
        public void HollowCube_PreservesCavity()
        {
            // Enclosed hollow cube: exact planar walls with MCTS (zero curved-shell sagitta noise).
            DMesh3 outerBox = MakeBox(-1, -1, -1, 1, 1, 1);
            DMesh3 innerBox = MakeBox(-0.6, -0.6, -0.6, 0.6, 0.6, 0.6);
            innerBox.ReverseOrientation();
            DMesh3 hollowBox = new DMesh3(outerBox);
            MeshEditor.Append(hollowBox, innerBox);
            var db = new MeshConvexDecomposition(hollowBox) {
                ConcavityThreshold = 0.02,
                MctsIterations = 40
            };
            Assert.True(db.Compute(), db.Error);
            Assert.True(db.Pieces.Count <= 12, $"expected <= 12 hulls for hollow cube, got {db.Pieces.Count}");
            MeshConvexDecompositionOracleTests.AssertValidDecomposition(hollowBox, db, 0.02 * db.ReferenceScale);
            Assert.False(AnyHullContainsPoint(db.Hulls, Vector3d.Zero), "hollow cube void filled by hull");
        }

        [Fact]
        public void NestedHollowSphere_PreservesCavity()
        {
            // Nested hollow sphere: curved annular cuts exercised with Greedy search.
            DMesh3 hollow = BuildNestedHollowSphere(3);
            var dh = new MeshConvexDecomposition(hollow) {
                SearchStrategy = ConvexSearchStrategy.Greedy,
                ConcavityThreshold = 0.16,
                MaxHulls = 32,
                CandidatePlanesPerAxis = 6,
                SamplePointCount = 512
            };
            Assert.True(dh.Compute(), dh.Error);
            MeshConvexDecompositionOracleTests.AssertValidDecomposition(hollow, dh, 0.16 * dh.ReferenceScale);
            Assert.False(AnyHullContainsPoint(dh.Hulls, Vector3d.Zero), "nested hollow sphere void filled by hull");
        }

        [Fact]
        public void NonCleanAndInvalidInputs_AreRefusedWithoutAutoRepair()
        {
            // Null / empty
            var dNull = new MeshConvexDecomposition(null);
            Assert.False(dNull.Compute());
            Assert.Equal(ConvexDecompositionStatus.InvalidInput, dNull.Status);

            var dEmpty = new MeshConvexDecomposition(new DMesh3());
            Assert.False(dEmpty.Compute());
            Assert.Equal(ConvexDecompositionStatus.InvalidInput, dEmpty.Status);

            // Non-finite coordinate
            DMesh3 bad = MakeBox(0, 0, 0, 1, 1, 1);
            bad.SetVertex(0, new Vector3d(double.NaN, 0, 0));
            var dNan = new MeshConvexDecomposition(bad);
            Assert.False(dNan.Compute());
            Assert.Equal(ConvexDecompositionStatus.InvalidInput, dNan.Status);

            // Open mesh
            DMesh3 open = MakeBox(0, 0, 0, 1, 1, 1);
            foreach (int tid in open.TriangleIndices()) { open.RemoveTriangle(tid); break; }
            var dOpen = new MeshConvexDecomposition(open);
            Assert.False(dOpen.Compute());
            Assert.Equal(ConvexDecompositionStatus.NotCleanInput, dOpen.Status);

            // Inverted mesh
            DMesh3 inv = MakeBox(0, 0, 0, 1, 1, 1);
            inv.ReverseOrientation();
            var dInv = new MeshConvexDecomposition(inv);
            Assert.False(dInv.Compute());
            Assert.Equal(ConvexDecompositionStatus.NotCleanInput, dInv.Status);

            // Self-intersecting mesh (two overlapping boxes appended without boolean)
            DMesh3 selfInt = MakeBox(0, 0, 0, 1, 1, 1);
            MeshEditor.Append(selfInt, MakeBox(0.5, 0.5, 0.5, 1.5, 1.5, 1.5));
            var dSi = new MeshConvexDecomposition(selfInt);
            Assert.False(dSi.Compute());
            Assert.Equal(ConvexDecompositionStatus.NotCleanInput, dSi.Status);

            // Explicit MeshRobustRepair first then succeeds cleanly
            var repair = new MeshRobustRepair(new DMesh3(selfInt));
            Assert.True(repair.Apply(), repair.ResultReason);
            var dAfter = new MeshConvexDecomposition(repair.Mesh) { ConcavityThreshold = 0.05, MctsIterations = 30 };
            Assert.True(dAfter.Compute(), dAfter.Error);
            MeshConvexDecompositionOracleTests.AssertValidDecomposition(repair.Mesh, dAfter, 0.05 * dAfter.ReferenceScale);
        }

        [Fact]
        public void ExactPlaneCut_CoplanarAndAnnularCuts_AreWatertight()
        {
            // L-bracket cut strictly along its coplanar step face y = 0.5
            DMesh3 l = BuildLBracket();
            bool okL = MeshConvexDecomposition.ExactPlaneCut(l, Vector3d.AxisY, 0.5, out DMesh3 negL, out DMesh3 posL, out bool nonSplitL, out string errL);
            Assert.True(okL, errL);
            Assert.False(nonSplitL);
            Assert.True(string.IsNullOrEmpty(MeshRobustRepair.NotCleanReason(negL, true)));
            Assert.True(string.IsNullOrEmpty(MeshRobustRepair.NotCleanReason(posL, true)));
            double vSumL = MeshConvexDecompositionOracleTests.ComputeSignedVolume(negL) + MeshConvexDecompositionOracleTests.ComputeSignedVolume(posL);
            Assert.Equal(MeshConvexDecompositionOracleTests.ComputeSignedVolume(l), vSumL, 10);

            // Nested hollow sphere cut through the equator (annular cap with outer CCW + inner CW hole)
            DMesh3 hollow = BuildNestedHollowSphere(8);
            bool okH = MeshConvexDecomposition.ExactPlaneCut(hollow, Vector3d.AxisZ, 0.0, out DMesh3 negH, out DMesh3 posH, out _, out string errH);
            Assert.True(okH, errH);
            Assert.True(string.IsNullOrEmpty(MeshRobustRepair.NotCleanReason(negH, true)));
            Assert.True(string.IsNullOrEmpty(MeshRobustRepair.NotCleanReason(posH, true)));
            double vSumH = MeshConvexDecompositionOracleTests.ComputeSignedVolume(negH) + MeshConvexDecompositionOracleTests.ComputeSignedVolume(posH);
            Assert.Equal(MeshConvexDecompositionOracleTests.ComputeSignedVolume(hollow), vSumH, 10);
        }

        [Fact]
        public void UncappedProbe_MultiStepVolume_MatchesExactVolume()
        {
            DMesh3 l = BuildLBracket();
            var p0 = MeshConvexDecomposition.ProbePiece.FromDMesh(l);
            double v0 = MeshConvexDecompositionOracleTests.ComputeSignedVolume(l);
            Assert.Equal(v0, p0.Volume, 10);

            Assert.True(MeshConvexDecomposition.SplitProbe(p0, Vector3d.AxisX, 0.8, out var n1, out var p1));
            Assert.Equal(v0, n1.Volume + p1.Volume, 9);

            Assert.True(MeshConvexDecomposition.SplitProbe(n1, Vector3d.AxisY, 0.7, out var n2, out var p2));
            Assert.Equal(n1.Volume, n2.Volume + p2.Volume, 9);

            Assert.True(MeshConvexDecomposition.SplitProbe(n2, Vector3d.AxisZ, 0.5, out var n3, out var p3));
            Assert.Equal(n2.Volume, n3.Volume + p3.Volume, 9);
        }

        [Fact]
        public void DeterministicPca_CoversAllThreeRegimes_AndIsPermutationInvariant()
        {
            // Regime 1: distinct eigenvalues (1 x 2 x 4 box)
            DMesh3 rect = MakeBox(0, 0, 0, 1, 2, 4);
            var r1 = MeshConvexDecomposition.ComputeDeterministicPcaFrame(rect);
            Assert.Equal(1, r1.Regime);

            // Regime 2: 1 distinct + degenerate 2D plane (square prism 1 x 1 x 4)
            DMesh3 prism = MakeBox(0, 0, 0, 1, 1, 4);
            var r2 = MeshConvexDecomposition.ComputeDeterministicPcaFrame(prism);
            Assert.Equal(2, r2.Regime);

            // Regime 3: 3D isotropic (cube 2 x 2 x 2)
            DMesh3 cube = MakeBox(0, 0, 0, 2, 2, 2);
            var r3 = MeshConvexDecomposition.ComputeDeterministicPcaFrame(cube);
            Assert.Equal(3, r3.Regime);

            // Permutation invariance + skewness sign stability on asymmetric L-bracket
            DMesh3 l = BuildLBracket();
            var pl0 = MeshConvexDecomposition.ComputeDeterministicPcaFrame(l);
            var pl1 = MeshConvexDecomposition.ComputeDeterministicPcaFrame(PermuteMesh(l, 42));
            Assert.True(pl0.Axis0.Distance(pl1.Axis0) < 1e-12);
            Assert.True(pl0.Axis1.Distance(pl1.Axis1) < 1e-12);
            Assert.True(pl0.Axis2.Distance(pl1.Axis2) < 1e-12);

            // Skewness sign flips strictly with a rotated asymmetric shape (not tied to world sign!).
            // Note: on the equal-arm L-bracket, Axis0 is along (1,-1,0) (reflection-symmetric, m3=0)
            // while Axis1 is along (1,1,0) (genuinely asymmetric, |m3| >> thresh).
            DMesh3 lRot = Invariance.Transformed(l, Similarity.Rotated);
            var plR = MeshConvexDecomposition.ComputeDeterministicPcaFrame(lRot);
            Assert.True(Math.Abs(plR.Axis0.Dot(Similarity.Rotated.ApplyDirection(pl0.Axis0)) - 1.0) < 1e-10);
            Assert.True(Math.Abs(plR.Axis1.Dot(Similarity.Rotated.ApplyDirection(pl0.Axis1)) - 1.0) < 1e-10);

            double areaSum = 0.0, m3Sum = 0.0;
            foreach (int tid in l.TriangleIndices()) {
                Index3i t = l.GetTriangle(tid);
                Vector3d a = l.GetVertex(t.a), b = l.GetVertex(t.b), c = l.GetVertex(t.c);
                double area = 0.5 * (b - a).Cross(c - a).Length;
                double sa = (a - pl0.Centroid).Dot(pl0.Axis1);
                double sb = (b - pl0.Centroid).Dot(pl0.Axis1);
                double sc = (c - pl0.Centroid).Dot(pl0.Axis1);
                areaSum += area;
                m3Sum += (area / 10.0) * ((sa + sb + sc) * (sa * sa + sb * sb + sc * sc) + sa * sb * sc);
            }
            Assert.True(areaSum > 0.0 && m3Sum / areaSum > 1e-3, $"expected positive skewness along Axis1, got {m3Sum / areaSum}");
        }

        [Fact]
        public void AbsoluteThreshold_AndMaxVerticesPerHull_WorkConservatively()
        {
            DMesh3 torus = BuildTorus(16, 10, 1.0, 0.35);
            // Real-metric absolute threshold mode
            var dAbs = new MeshConvexDecomposition(torus) {
                AbsoluteConcavityThreshold = 0.25,
                MaxHulls = 32,
                CandidatePlanesPerAxis = 12,
                MctsIterations = 25
            };
            Assert.True(dAbs.Compute(), dAbs.Error);
            MeshConvexDecompositionOracleTests.AssertValidDecomposition(torus, dAbs, 0.25);

            // Outward-conservative hull vertex cap on a sphere (many vertices -> capped <= 16).
            // Default ConcavityThreshold=0.05 (~0.1 world) is exceeded by the 16-vertex cap => BudgetExceeded (F2).
            DMesh3 sphere = new Sphere3Generator_NormalizedCube { Radius = 1.0, EdgeVertices = 6 }.Generate().MakeDMesh();
            var dCap = new MeshConvexDecomposition(sphere) {
                MaxVerticesPerHull = 16,
                CertifyConcavity = false
            };
            Assert.False(dCap.Compute());
            Assert.Equal(ConvexDecompositionStatus.BudgetExceeded, dCap.Status);
            Assert.Single(dCap.Hulls);
            Assert.True(dCap.Hulls[0].VertexCount <= 16, $"expected <= 16 hull verts, got {dCap.Hulls[0].VertexCount}");
            MeshConvexDecompositionOracleTests.AssertHullValidAndConvex(dCap.Hulls[0], "capped-sphere-hull");
            MeshConvexDecompositionOracleTests.AssertContainment(dCap.Hulls[0], sphere, "capped-sphere");

            // With a threshold large enough for the 16-vertex outer hull, Compute() returns Success.
            var dCapLoose = new MeshConvexDecomposition(sphere) {
                ConcavityThreshold = 0.4,
                MaxVerticesPerHull = 16,
                CertifyConcavity = false
            };
            Assert.True(dCapLoose.Compute(), dCapLoose.Error);
            Assert.Single(dCapLoose.Hulls);
            Assert.True(dCapLoose.Hulls[0].VertexCount <= 16, $"expected <= 16 hull verts, got {dCapLoose.Hulls[0].VertexCount}");
            MeshConvexDecompositionOracleTests.AssertHullValidAndConvex(dCapLoose.Hulls[0], "capped-sphere-hull-loose");
            MeshConvexDecompositionOracleTests.AssertContainment(dCapLoose.Hulls[0], sphere, "capped-sphere-loose");
        }

        [Fact]
        public void SimilarityInvariance_Pow2BitIdentical_AndAllFramesValid()
        {
            DMesh3 l = BuildLBracket();
            var baseD = new MeshConvexDecomposition(l) {
                ConcavityThreshold = 0.01,
                MctsIterations = 30
            };
            Assert.True(baseD.Compute(), baseD.Error);
            Assert.Equal(1L, baseD.Counts["exact_cut_attempts"]);

            foreach (Similarity sim in Similarity.All()) {
                DMesh3 m = Invariance.Transformed(l, sim);
                var d = new MeshConvexDecomposition(m) {
                    ConcavityThreshold = 0.01,
                    MctsIterations = 30
                };
                Assert.True(d.Compute(), $"{sim.Name}: {d.Error}");
                Assert.Equal(baseD.Pieces.Count, d.Pieces.Count);
                // Exact 2^k frames repeat the attempt sequence; rotated frames may take extra nudges (grazing rounding)
                // but never exceed the per-split cap of 64 per committed cut.
                long att = d.Counts["exact_cut_attempts"];
                if (sim.IsExact)
                    Assert.True(baseD.Counts["exact_cut_attempts"] == att, $"{sim.Name}: exact_cut_attempts {att} != {baseD.Counts["exact_cut_attempts"]}");
                else
                    Assert.True(att >= d.Counts["cuts_committed"] && att <= 64L * d.Counts["cuts_committed"], $"{sim.Name}: exact_cut_attempts {att}");
                MeshConvexDecompositionOracleTests.AssertValidDecomposition(m, d, 0.01 * d.ReferenceScale);

                if (sim.IsExact) {
                    Assert.Equal(baseD.ReferenceScale * sim.Scale, d.ReferenceScale);
                    for (int i = 0; i < d.Hulls.Count; ++i) {
                        DMesh3 mapped = Invariance.MappedBack(d.Hulls[i], sim);
                        Assert.Equal(baseD.Hulls[i].VertexCount, mapped.VertexCount);
                        Assert.Equal(baseD.Hulls[i].TriangleCount, mapped.TriangleCount);
                        foreach (int vid in baseD.Hulls[i].VertexIndices())
                            Assert.Equal(baseD.Hulls[i].GetVertex(vid), mapped.GetVertex(vid));
                    }
                }
            }
        }

        static void AssertMeshesBitIdentical(DMesh3 expected, DMesh3 actual, string label)
        {
            Assert.Equal(expected.VertexCount, actual.VertexCount);
            Assert.Equal(expected.TriangleCount, actual.TriangleCount);
            foreach (int vid in expected.VertexIndices())
                Assert.True(expected.GetVertex(vid) == actual.GetVertex(vid), $"{label} vertex {vid} differs");
            foreach (int tid in expected.TriangleIndices())
                Assert.True(expected.GetTriangle(tid) == actual.GetTriangle(tid), $"{label} triangle {tid} differs");
        }

        static MeshConvexDecomposition AssertSerialMatchesParallelBitIdentical(
            DMesh3 mesh, double concavity, int mctsIters, int planesPerAxis, string label, int maxHulls = 64, int samplePointCount = 2000)
        {
            var dSerial = new MeshConvexDecomposition(mesh) {
                ConcavityThreshold = concavity,
                MctsIterations = mctsIters,
                CandidatePlanesPerAxis = planesPerAxis,
                MaxHulls = maxHulls,
                SamplePointCount = samplePointCount,
                MaxThreads = 1
            };
            var dPar = new MeshConvexDecomposition(mesh) {
                ConcavityThreshold = concavity,
                MctsIterations = mctsIters,
                CandidatePlanesPerAxis = planesPerAxis,
                MaxHulls = maxHulls,
                SamplePointCount = samplePointCount,
                MaxThreads = 0
            };
            Assert.True(dSerial.Compute(), $"{label} serial: {dSerial.Status}: {dSerial.Error}");
            Assert.True(dPar.Compute(), $"{label} parallel: {dPar.Status}: {dPar.Error}");
            Assert.Equal(ConvexDecompositionStatus.Success, dSerial.Status);
            Assert.Equal(dSerial.Status, dPar.Status);
            Assert.Equal(dSerial.ReferenceScale, dPar.ReferenceScale);
            Assert.Equal(dSerial.MaxConcavity, dPar.MaxConcavity);
            Assert.Equal(dSerial.Pieces.Count, dPar.Pieces.Count);
            for (int i = 0; i < dSerial.Pieces.Count; ++i) {
                var ps = dSerial.Pieces[i];
                var pp = dPar.Pieces[i];
                Assert.Equal(ps.Concavity, pp.Concavity);
                Assert.Equal(ps.PartVolume, pp.PartVolume);
                Assert.Equal(ps.HullVolume, pp.HullVolume);
                Assert.Equal(ps.Depth, pp.Depth);
                AssertMeshesBitIdentical(dSerial.Hulls[i], dPar.Hulls[i], $"{label} hull[{i}]");
                AssertMeshesBitIdentical(dSerial.Parts[i], dPar.Parts[i], $"{label} part[{i}]");
            }
            return dSerial;
        }

        [Fact]
        [Trait("Category", "Slow")] // runs full serial + parallel exact decompositions of a torus (8 s locally; <= 10 s limit)
        public void ParallelMatchesSerial_Torus_BitIdentical()
        {
            var dTorus = AssertSerialMatchesParallelBitIdentical(
                BuildTorus(10, 6, 1.0, 0.35), 0.06, 20, 8, "Torus_10x6", maxHulls: 32, samplePointCount: 512);
            // Pinned totals (review of #3091): a change in the per-split attempt accounting moves these.
            Assert.Equal(12L, dTorus.Counts["cuts_committed"]);
            Assert.Equal(16L, dTorus.Counts["exact_cut_attempts"]);
        }

        [Fact]
        public void LBracket_ExactCutAttempts_PinnedAndScaleInvariant()
        {
            // Class 16: the attempt total is pinned exactly (a mutant that adds, drops or double counts an attempt changes it)
            // and is the same for 2^k scaled copies of the input.
            foreach (double k in new[] { 1.0, 2.0, 0.5, 1024.0 }) {
                DMesh3 m = BuildLBracket();
                MeshTransforms.Scale(m, k, k, k);
                var d = new MeshConvexDecomposition(m) { ConcavityThreshold = 0.01, MctsIterations = 30, MaxThreads = 1 };
                Assert.True(d.Compute());
                Assert.Equal(1L, d.Counts["cuts_committed"]);
                Assert.Equal(1L, d.Counts["exact_cut_attempts"]);
            }
        }

        [Theory]
        [InlineData(63, true)]  // 63 non-splitting planes (1 attempt each) then the valid one: attempt 64 is allowed
        [InlineData(64, false)] // 64 non-splitting planes use the whole per-split cap before the valid plane is tried
        public void ExactCut_PerSplitAttemptCap_IsEnforced(int validIndex, bool expectSuccess)
        {
            DMesh3 box = MakeBox(0, 0, 0, 2, 2, 2);
            var ranked = new List<MeshConvexDecomposition.CuttingPlane>();
            for (int i = 0; i < validIndex; ++i)
                ranked.Add(new MeshConvexDecomposition.CuttingPlane(new Vector3d(1, 0, 0), 5.0 + i, 0.1)); // misses the box
            ranked.Add(new MeshConvexDecomposition.CuttingPlane(new Vector3d(1, 0, 0), 1.0, 0.1));       // splits the box
            long attempts = 0;
            bool ok = MeshConvexDecomposition.TryCommitExactCut(box, ranked, 0.0,
                out var neg, out var pos, out int used, out string err, ref attempts);
            Assert.Equal(expectSuccess, ok);
            if (expectSuccess) {
                Assert.Equal(validIndex, used);
                Assert.Null(err);
                Assert.Equal(64L, attempts);
            } else {
                Assert.Equal(-1, used);
                Assert.Contains("per-split exact-cut attempt cap (64)", err);
                Assert.Equal(64L, attempts);
            }
        }

        [Fact]
        public void Determinism_Reuse_Cancellation_AndBudgetBoundaries()
        {
            DMesh3 l = BuildLBracket();

            // Serial == Parallel bit-identical across L-bracket and hollow open box (torus in dedicated test).
            var lSerial = AssertSerialMatchesParallelBitIdentical(l, 0.01, 30, 20, "LBracket");
            Assert.Equal(1L, lSerial.Counts["cuts_committed"]);
            // Pinned total of exact-cut attempts (review of #3091): one committed cut on the L-bracket.
            Assert.Equal(1L, lSerial.Counts["exact_cut_attempts"]);
            AssertSerialMatchesParallelBitIdentical(BuildHollowOpenBox(), 0.05, 20, 12, "HollowOpenBox");

            // Reuse: compute A then B on one instance == fresh instance on B (bit-for-bit)
            DMesh3 box = MakeBox(0, 0, 0, 1, 1, 1);
            var freshBox = new MeshConvexDecomposition(box) { ConcavityThreshold = 0.01, MctsIterations = 30 };
            Assert.True(freshBox.Compute());
            var reused = new MeshConvexDecomposition(l) { ConcavityThreshold = 0.01, MctsIterations = 30 };
            Assert.True(reused.Compute());
            reused.Mesh = box;
            Assert.True(reused.Compute());
            Assert.Single(reused.Pieces);
            Assert.Equal(0.0, reused.MaxConcavity);
            Assert.Equal(freshBox.ReferenceScale, reused.ReferenceScale);
            Assert.Equal(freshBox.MaxConcavity, reused.MaxConcavity);
            AssertMeshesBitIdentical(freshBox.Hulls[0], reused.Hulls[0], "reuse-box-hull");
            AssertMeshesBitIdentical(freshBox.Parts[0], reused.Parts[0], "reuse-box-part");

            // Mid-run cancellation + post-cancel reuse (bit-for-bit vs fresh serial LBracket run)
            int calls = 0;
            reused.Mesh = l;
            reused.CancelF = () => ++calls >= 3;
            Assert.False(reused.Compute());
            Assert.Equal(ConvexDecompositionStatus.Cancelled, reused.Status);
            reused.CancelF = null;
            Assert.True(reused.Compute());
            Assert.Equal(lSerial.Pieces.Count, reused.Pieces.Count);
            Assert.Equal(lSerial.ReferenceScale, reused.ReferenceScale);
            Assert.Equal(lSerial.MaxConcavity, reused.MaxConcavity);
            for (int i = 0; i < lSerial.Pieces.Count; ++i) {
                AssertMeshesBitIdentical(lSerial.Hulls[i], reused.Hulls[i], $"reuse-l-hull[{i}]");
                AssertMeshesBitIdentical(lSerial.Parts[i], reused.Parts[i], $"reuse-l-part[{i}]");
            }

            // Default budgets pinned
            var def = new MeshConvexDecomposition(box);
            Assert.Equal(64, def.MaxHulls);
            Assert.Equal(16, def.MaxDepth);

            // Budget boundary: L-bracket needs 2 hulls -> MaxHulls=2 succeeds, MaxHulls=1 returns BudgetExceeded (never Success)
            var dExact = new MeshConvexDecomposition(l) { ConcavityThreshold = 0.01, MaxHulls = 2, MctsIterations = 30 };
            Assert.True(dExact.Compute());
            Assert.Equal(ConvexDecompositionStatus.Success, dExact.Status);

            var dUnder = new MeshConvexDecomposition(l) { ConcavityThreshold = 0.01, MaxHulls = 1, MctsIterations = 30 };
            Assert.False(dUnder.Compute());
            Assert.Equal(ConvexDecompositionStatus.BudgetExceeded, dUnder.Status);
            Assert.Single(dUnder.Pieces);
            Assert.True(dUnder.AllHullsConvexAndClean);
        }

        [Fact]
        public void PreventHullOverlap_RejectsMergeAcrossMiddleHull()
        {
            static MeshConvexDecomposition.WorkingPiece MakeLeaf(DMesh3 box)
            {
                var ch = new ConvexHull3(box) { BuildMesh = true, MergeCoplanarFaces = true };
                Assert.True(ch.Compute());
                return new MeshConvexDecomposition.WorkingPiece {
                    Part = box,
                    HullObj = ch,
                    HullMesh = ch.Result,
                    PartVolume = MeshConvexDecomposition.SignedVolume(box),
                    HullVolume = ch.Volume,
                    Bounds = ch.Result.GetBounds(),
                    Alive = true
                };
            }

            // L and R sit on opposite sides of tall middle post M:
            // merging L+R has low concavity (<= 0.6) but penetrates M, whereas L+M and R+M have high concavity.
            DMesh3 boxL = MakeBox(0.0, 0.0, 0.0, 1.0, 1.0, 1.0);
            DMesh3 boxR = MakeBox(1.01, 0.0, 0.0, 2.01, 1.0, 1.0);
            DMesh3 boxM = MakeBox(1.002, 0.0, 0.0, 1.008, 3.0, 1.0);

            var leavesOn = new List<MeshConvexDecomposition.WorkingPiece> { MakeLeaf(boxL), MakeLeaf(boxM), MakeLeaf(boxR) };
            var dOn = new MeshConvexDecomposition(boxL) { PreventHullOverlap = true, CertifyConcavity = false, VolumeWeight = 0.3 };
            Assert.Equal(0, dOn.MergePass(leavesOn, 0.6, 5.0, out _));

            var leavesOff = new List<MeshConvexDecomposition.WorkingPiece> { MakeLeaf(boxL), MakeLeaf(boxM), MakeLeaf(boxR) };
            var dOff = new MeshConvexDecomposition(boxL) { PreventHullOverlap = false, CertifyConcavity = false, VolumeWeight = 0.3 };
            Assert.Equal(1, dOff.MergePass(leavesOff, 0.6, 5.0, out _));
        }

        [Fact]
        public void ReviewRegressions_F2_F4_F5_F6_AndOracleScale()
        {
            // F5: ComputeProbeConcavity must return +Infinity when ConvexHull3 fails (not 0.0).
            var flat = new DMesh3();
            int v0 = flat.AppendVertex(new Vector3d(0, 0, 0));
            int v1 = flat.AppendVertex(new Vector3d(1, 0, 0));
            int v2 = flat.AppendVertex(new Vector3d(0, 1, 0));
            flat.AppendTriangle(v0, v1, v2);
            var flatProbe = MeshConvexDecomposition.ProbePiece.FromDMesh(flat);
            var badRes = MeshConvexDecomposition.ComputeProbeConcavity(flatProbe, 0.3, 64);
            Assert.True(double.IsPositiveInfinity(badRes.Concavity), $"Expected +Infinity on failed hull, got {badRes.Concavity}");

            // F6: HullsOverlapInterior must stay separated at 1e-7 scale (no unscaled 1e-12/1e-18 skip).
            var smallA = new ConvexHull3(MakeBox(0.0, 0.0, 0.0, 1e-7, 1e-7, 1e-7)) { BuildMesh = false };
            var smallB = new ConvexHull3(MakeBox(2e-7, 0.0, 0.0, 3e-7, 1e-7, 1e-7)) { BuildMesh = false };
            Assert.True(smallA.Compute());
            Assert.True(smallB.Compute());
            Assert.False(MeshConvexDecomposition.HullsOverlapInterior(smallA, smallB, 1e-15));

            // F6: SimplifyHullOutward handles 2^-30 and 2^30 scales cleanly with containment preserved.
            var sphereGen = new Sphere3Generator_NormalizedCube { Radius = 1.0, EdgeVertices = 3 };
            DMesh3 unitSphere = sphereGen.Generate().MakeDMesh();
            var unitHull = new ConvexHull3(unitSphere) { BuildMesh = true, MergeCoplanarFaces = true };
            Assert.True(unitHull.Compute());
            foreach (double scale in new[] { ExactPoint3.ScaleB(1.0, -30), ExactPoint3.ScaleB(1.0, 30) }) {
                DMesh3 sMesh = new DMesh3(unitHull.Result);
                foreach (int vid in sMesh.VertexIndices())
                    sMesh.SetVertex(vid, sMesh.GetVertex(vid) * scale);
                var sHull = new ConvexHull3(sMesh) { BuildMesh = true, MergeCoplanarFaces = true };
                Assert.True(sHull.Compute());
                var simp = MeshConvexDecomposition.SimplifyHullOutward(sMesh, sHull, 12);
                Assert.True(simp.HullVertices.Length <= 12);
                MeshConvexDecompositionOracleTests.AssertHullValidAndConvex(simp.Result, $"simp-scale-{scale:G2}");
                MeshConvexDecompositionOracleTests.AssertContainment(simp.Result, sMesh, $"simp-scale-{scale:G2}");
            }

            // F2: MaxVerticesPerHull=5 on a sphere cannot be met by 8-vertex fallback => BudgetExceeded.
            var dCap5 = new MeshConvexDecomposition(unitHull.Result) {
                ConcavityThreshold = 0.5,
                MaxVerticesPerHull = 5,
                CertifyConcavity = true
            };
            Assert.False(dCap5.Compute());
            Assert.Equal(ConvexDecompositionStatus.BudgetExceeded, dCap5.Status);
            Assert.Contains("MaxVerticesPerHull", dCap5.Error);

            // F2: MaxVerticesPerHull=8 on a sphere inflates concavity beyond 0.001 => BudgetExceeded (both certified and probe).
            foreach (bool cert in new[] { true, false }) {
                var dInfl = new MeshConvexDecomposition(unitHull.Result) {
                    ConcavityThreshold = 0.001,
                    MaxVerticesPerHull = 8,
                    CertifyConcavity = cert
                };
                Assert.False(dInfl.Compute());
                Assert.Equal(ConvexDecompositionStatus.BudgetExceeded, dInfl.Status);
                Assert.True(dInfl.MaxConcavity > 0.001, $"Expected inflated concavity > 0.001 (cert={cert}), got {dInfl.MaxConcavity}");
                Assert.Single(dInfl.Hulls);
                Assert.True(dInfl.Hulls[0].VertexCount <= 8);
            }

            // F4: Multi-component split on HollowOpenBox with MaxHulls=2 must never return Success with > MaxHulls pieces.
            DMesh3 hollowBox = BuildHollowOpenBox();
            var dCap2 = new MeshConvexDecomposition(hollowBox) {
                ConcavityThreshold = 0.01,
                MaxHulls = 2,
                MctsIterations = 12
            };
            bool ok2 = dCap2.Compute();
            Assert.False(ok2);
            Assert.Equal(ConvexDecompositionStatus.BudgetExceeded, dCap2.Status);
            Assert.True(dCap2.Pieces.Count <= 2, $"Expected <= 2 pieces, got {dCap2.Pieces.Count}");

            // Class 10a / F6: 1e-3-scale hulls overlapping by 1e-9 (100x above 1e-8*1e-3, 10x below 1e-8*1.0).
            DMesh3 sBox1 = MakeBox(0.0, 0.0, 0.0, 1e-3, 1e-3, 1e-3);
            DMesh3 sBox2 = MakeBox(1e-3 - 1e-9, 0.0, 0.0, 2e-3 - 1e-9, 1e-3, 1e-3);
            var h1 = new ConvexHull3(sBox1) { BuildMesh = false }.LetCompute();
            var h2 = new ConvexHull3(sBox2) { BuildMesh = false }.LetCompute();
            Assert.True(MeshConvexDecomposition.HullsOverlapInterior(h1, h2, 1e-8 * 1e-3));
            Assert.False(MeshConvexDecomposition.HullsOverlapInterior(h1, h2, 1e-8 * 1.0));
        }

        [Fact]
        public void ExactPlaneCut_ScaleRelativeDefaults_AndSmallScaleOverlapOracle()
        {
            // F3: ExactPlaneCut at 1e-3 scale with default rounding tolerances keeps clean, volume-conserving halves.
            DMesh3 smallBox = MakeBox(0.0, 0.0, 0.0, 1e-3, 1e-3, 1e-3);
            bool cutOk = MeshConvexDecomposition.ExactPlaneCut(
                smallBox, new Vector3d(1, 1, 0).Normalized, 0.4e-3 * Math.Sqrt(2.0),
                out DMesh3 neg, out DMesh3 pos, out bool nonSplit, out string err);
            Assert.True(cutOk, err);
            Assert.False(nonSplit);
            Assert.True(string.IsNullOrEmpty(MeshRobustRepair.NotCleanReason(neg, checkSelfIntersections: true)));
            Assert.True(string.IsNullOrEmpty(MeshRobustRepair.NotCleanReason(pos, checkSelfIntersections: true)));
            double vIn = MeshConvexDecomposition.SignedVolume(smallBox);
            double vSum = MeshConvexDecomposition.SignedVolume(neg) + MeshConvexDecomposition.SignedVolume(pos);
            Assert.True(Math.Abs(vSum - vIn) / vIn < 1e-6);

            // F1: Cut with a non-dyadic oblique plane exercising exact rational intersection vertices (isExactDouble=false).
            DMesh3 l = BuildLBracket();
            bool lOk = MeshConvexDecomposition.ExactPlaneCut(
                l, new Vector3d(1.0, 0.3333333333333333, 0.14285714285714285).Normalized, 0.85,
                out DMesh3 lNeg, out DMesh3 lPos, out bool lNonSplit, out string lErr);
            Assert.True(lOk, lErr);
            Assert.False(lNonSplit);
            Assert.True(string.IsNullOrEmpty(MeshRobustRepair.NotCleanReason(lNeg, checkSelfIntersections: true)));
            Assert.True(string.IsNullOrEmpty(MeshRobustRepair.NotCleanReason(lPos, checkSelfIntersections: true)));
        }

        [Fact]
        public void AklToussaintPruning_MatchesUnprunedHull_AcrossScales()
        {
            var sphereGen = new Sphere3Generator_NormalizedCube { Radius = 1.0, EdgeVertices = 6 };
            DMesh3 baseSphere = sphereGen.Generate().MakeDMesh();
            var baseVerts = new List<Vector3d>();
            foreach (int vid in baseSphere.VertexIndices())
                baseVerts.Add(baseSphere.GetVertex(vid));
            // Add interior points that Akl-Toussaint pruning should safely discard.
            for (int i = 0; i < 40; ++i) {
                double t = (i + 1) / 41.0;
                baseVerts.Add(new Vector3d(
                    0.4 * Math.Cos(i * 2.399963229728653),
                    0.4 * Math.Sin(i * 2.399963229728653),
                    0.4 * (2.0 * t - 1.0)));
            }

            foreach (double scale in new[] { ExactPoint3.ScaleB(1.0, -20), 1.0, ExactPoint3.ScaleB(1.0, 20) }) {
                var scaled = new List<Vector3d>(baseVerts.Count);
                var bounds = AxisAlignedBox3d.Empty;
                for (int i = 0; i < baseVerts.Count; ++i) {
                    Vector3d p = baseVerts[i] * scale;
                    scaled.Add(p);
                    bounds.Contain(p);
                }

                var unpruned = new ConvexHull3(scaled) { BuildMesh = false, MergeCoplanarFaces = true };
                Assert.True(unpruned.Compute());

                var pruned = MeshConvexDecomposition.PruneInteriorVerticesForHull(scaled, bounds.DiagonalLength);
                Assert.NotNull(pruned);
                Assert.True(pruned.Count < scaled.Count, $"Expected pruning at scale {scale:G2}: {pruned.Count} vs {scaled.Count}");

                var fromPruned = new ConvexHull3(pruned) { BuildMesh = false, MergeCoplanarFaces = true };
                Assert.True(fromPruned.Compute());

                Assert.Equal(unpruned.HullVertices.Length, fromPruned.HullVertices.Length);
                double volRelDiff = Math.Abs(unpruned.Volume - fromPruned.Volume) / unpruned.Volume;
                Assert.True(volRelDiff <= 1e-12, $"Scale {scale:G2} volume mismatch: relDiff={volRelDiff:E3}");
            }

            // Far-from-origin (UTM-like) translation + exact thin bump (1e-10 * diag) must preserve exact hull vertex set.
            var offset = new Vector3d(1e7, -2e7, 5e6);
            var utmVerts = new List<Vector3d>(baseVerts.Count + 1);
            var utmBounds = AxisAlignedBox3d.Empty;
            for (int i = 0; i < baseVerts.Count; ++i) {
                Vector3d p = baseVerts[i] + offset;
                utmVerts.Add(p);
                utmBounds.Contain(p);
            }
            var utmPruned = MeshConvexDecomposition.PruneInteriorVerticesForHull(utmVerts, utmBounds.DiagonalLength);
            Assert.NotNull(utmPruned);
            var utmFull = new ConvexHull3(utmVerts) { BuildMesh = false }.LetCompute();
            var utmFromPruned = new ConvexHull3(utmPruned) { BuildMesh = false }.LetCompute();
            Assert.Equal(utmFull.HullVertices.Length, utmFromPruned.HullVertices.Length);

            // Thin bump of 1e-10 above a flat cube face (not extreme in any of the 26 Akl directions if placed slightly off-center?
            // Verify exact Orient3d never discards a true outer vertex).
            var boxVerts = new List<Vector3d> {
                new Vector3d(-1,-1,-1), new Vector3d(1,-1,-1), new Vector3d(-1,1,-1), new Vector3d(1,1,-1),
                new Vector3d(-1,-1, 1), new Vector3d(1,-1, 1), new Vector3d(-1,1, 1), new Vector3d(1,1, 1)
            };
            for (int i = 0; i < 64; ++i)
                boxVerts.Add(new Vector3d(0.1 * ((i % 4) - 1.5), 0.1 * (((i / 4) % 4) - 1.5), 0.1 * ((i / 16) - 1.5)));
            Vector3d bump = new Vector3d(0.123, -0.234, 1.0 + 1e-10);
            boxVerts.Add(bump);
            var boxPruned = MeshConvexDecomposition.PruneInteriorVerticesForHull(boxVerts, Math.Sqrt(12.0));
            Assert.NotNull(boxPruned);
            Assert.Contains(bump, boxPruned);

            // Non-finite vertex must return null (never silently drop NaN).
            var nanVerts = new List<Vector3d>(boxVerts) { new Vector3d(double.NaN, 0.0, 0.0) };
            Assert.Null(MeshConvexDecomposition.PruneInteriorVerticesForHull(nanVerts, Math.Sqrt(12.0)));
        }

        [Fact]
        public void PreventHullOverlap_ResolvesSiblingOverlap_OnEnclosingComponents()
        {
            // C-bracket (3-box union: back + top arm + bottom arm) enclosing a disjoint convex post in its opening.
            DMesh3 back = MakeBox(0.0, 0.0, 0.0, 0.5, 3.0, 1.0);
            DMesh3 bottom = MakeBox(0.0, 0.0, 0.0, 2.5, 0.5, 1.0);
            DMesh3 top = MakeBox(0.0, 2.5, 0.0, 2.5, 3.0, 1.0);
            var u1 = new ExactMeshBoolean(back, bottom, ExactMeshBoolean.Operations.Union);
            Assert.True(u1.Compute());
            var u2 = new ExactMeshBoolean(u1.Result, top, ExactMeshBoolean.Operations.Union);
            Assert.True(u2.Compute());
            DMesh3 scene = u2.Result;
            // Disjoint convex post sitting strictly inside the C-bracket concavity.
            DMesh3 post = MakeBox(1.1, 1.0, 0.1, 1.9, 2.0, 0.9);
            MeshEditor.Append(scene, post);
            Assert.True(string.IsNullOrEmpty(MeshRobustRepair.NotCleanReason(scene, checkSelfIntersections: true)));

            // Use ConcavityThreshold=0.5 so the C-bracket passes the main split loop unsplit and
            // ResolveHullOverlaps is GUARANTEED to run and split it (non-vacuous ovSplits >= 1).
            var decomp = new MeshConvexDecomposition(scene) {
                ConcavityThreshold = 0.5,
                PreventHullOverlap = true,
                MaxHulls = 16,
                MctsIterations = 16
            };
            bool ok = decomp.Compute();
            Assert.True(ok, $"{decomp.Status}: {decomp.Error}");
            Assert.Equal(ConvexDecompositionStatus.Success, decomp.Status);
            Assert.True(decomp.AllPartsClean);
            Assert.True(decomp.AllHullsConvexAndClean);
            Assert.True(decomp.Hulls.Count >= 3);
            Assert.True(decomp.Counts.TryGetValue("overlap_splits", out long ovSplits) && ovSplits >= 1,
                $"Expected ResolveHullOverlaps to split enclosing C-bracket, got overlap_splits={ovSplits}");

            double contactTol = 1e-8 * decomp.ReferenceScale;
            var hullObjs = new ConvexHull3[decomp.Hulls.Count];
            for (int i = 0; i < decomp.Hulls.Count; ++i)
                hullObjs[i] = new ConvexHull3(decomp.Hulls[i]) { BuildMesh = false }.LetCompute();
            for (int i = 0; i < hullObjs.Length; ++i) {
                for (int j = i + 1; j < hullObjs.Length; ++j)
                    Assert.False(
                        MeshConvexDecomposition.HullsOverlapInterior(hullObjs[i], hullObjs[j], contactTol),
                        $"Output hulls {i} and {j} overlap interior with PreventHullOverlap=true");
            }

            // With MaxHulls=2, the C-bracket + post cannot be split into non-overlapping hulls => BudgetExceeded.
            var capped = new MeshConvexDecomposition(scene) {
                ConcavityThreshold = 0.5,
                PreventHullOverlap = true,
                MaxHulls = 2,
                MctsIterations = 16
            };
            Assert.False(capped.Compute());
            Assert.Equal(ConvexDecompositionStatus.BudgetExceeded, capped.Status);
        }

        [Fact]
        public void ProbeMaxCutoff_AndExactPlaneCut_DimensionlessDefaults_AcrossScales()
        {
            // maxCutoff contract: early exit returns Concavity > maxCutoff without changing true concavity.
            DMesh3 l = BuildLBracket();
            var probe = MeshConvexDecomposition.ProbePiece.FromDMesh(l);
            var full = MeshConvexDecomposition.ComputeProbeConcavity(probe, 0.3, 512, computeHb: true, computeDir2: true);
            Assert.True(full.Concavity > 0.05);
            var cut = MeshConvexDecomposition.ComputeProbeConcavity(probe, 0.3, 512, computeHb: true, computeDir2: true, maxCutoff: 0.001);
            Assert.True(cut.Concavity > 0.001);
            Assert.True(cut.Concavity <= full.Concavity + 1e-12);

            // Dimensionless Cut.cs defaults (1e-5, 1e-12) produce clean, volume-conserving cuts across 1e-3, 1, 1e3 scales.
            foreach (double scale in new[] { 1e-3, 1.0, 1e3 }) {
                DMesh3 box = MakeBox(0.0, 0.0, 0.0, scale, scale, scale);
                bool ok = MeshConvexDecomposition.ExactPlaneCut(
                    box, new Vector3d(1.0, 0.7, 0.3).Normalized, 0.6 * scale,
                    out DMesh3 neg, out DMesh3 pos, out bool nonSplit, out string err);
                Assert.True(ok, $"scale={scale}: {err}");
                Assert.False(nonSplit);
                Assert.True(string.IsNullOrEmpty(MeshRobustRepair.NotCleanReason(neg, checkSelfIntersections: true)));
                Assert.True(string.IsNullOrEmpty(MeshRobustRepair.NotCleanReason(pos, checkSelfIntersections: true)));
                double vIn = MeshConvexDecomposition.SignedVolume(box);
                double vSum = MeshConvexDecomposition.SignedVolume(neg) + MeshConvexDecomposition.SignedVolume(pos);
                Assert.True(Math.Abs(vSum - vIn) / vIn < 1e-9, $"scale={scale} vol mismatch");
            }
        }

        [Fact]
        public void MergePass_CacheAndLowerBound_ProduceCleanNonOverlappingResult()
        {
            // Three adjacent boxes forming an L-shape: the two arms can merge cleanly (Concavity == 0 when aligned),
            // while the perpendicular corner arm has high concavity relative to a straight arm.
            DMesh3 b1 = MakeBox(0.0, 0.0, 0.0, 1.0, 1.0, 1.0);
            DMesh3 b2 = MakeBox(1.0, 0.0, 0.0, 2.0, 1.0, 1.0);
            DMesh3 b3 = MakeBox(0.0, 1.0, 0.0, 1.0, 2.0, 1.0);

            MeshConvexDecomposition.WorkingPiece MakeLeaf(DMesh3 m)
            {
                var ch = new ConvexHull3(m) { BuildMesh = true, MergeCoplanarFaces = true }.LetCompute();
                var bb = AxisAlignedBox3d.Empty;
                for (int vi = 0; vi < ch.HullVertices.Length; ++vi) bb.Contain(ch.HullVertices[vi]);
                return new MeshConvexDecomposition.WorkingPiece {
                    Part = m,
                    HullObj = ch,
                    HullMesh = ch.Result,
                    PartVolume = MeshConvexDecomposition.SignedVolume(m),
                    HullVolume = ch.Volume,
                    Concavity = 0.0,
                    HbLow = 0.0,
                    HbHigh = 0.0,
                    Rv = 0.0,
                    Certified = true,
                    Depth = 1,
                    Bounds = bb
                };
            }

            var leaves = new List<MeshConvexDecomposition.WorkingPiece> { MakeLeaf(b1), MakeLeaf(b2), MakeLeaf(b3) };
            var d = new MeshConvexDecomposition(b1) { CertifyConcavity = true, PreventHullOverlap = true };
            int merges = d.MergePass(leaves, 0.05, 4.0, out bool cancelled);
            Assert.False(cancelled);
            Assert.Equal(1, merges);
            var alive = new List<MeshConvexDecomposition.WorkingPiece>();
            foreach (var lp in leaves) if (lp.Alive) alive.Add(lp);
            Assert.Equal(2, alive.Count);
            Assert.False(MeshConvexDecomposition.HullsOverlapInterior(alive[0].HullObj, alive[1].HullObj, 1e-9));
        }

        [Fact]
        public void AklToussaintPruning_SliverFacetNearPoints_KillsOrient3dAndFloatFilterMutants()
        {
            Vector3d[] aklDirs = {
                new Vector3d(1, 0, 0), new Vector3d(-1, 0, 0),
                new Vector3d(0, 1, 0), new Vector3d(0, -1, 0),
                new Vector3d(0, 0, 1), new Vector3d(0, 0, -1),
                new Vector3d(1, 1, 0), new Vector3d(1, -1, 0), new Vector3d(-1, 1, 0), new Vector3d(-1, -1, 0),
                new Vector3d(1, 0, 1), new Vector3d(1, 0, -1), new Vector3d(-1, 0, 1), new Vector3d(-1, 0, -1),
                new Vector3d(0, 1, 1), new Vector3d(0, 1, -1), new Vector3d(0, -1, 1), new Vector3d(0, -1, -1),
                new Vector3d(1, 1, 1), new Vector3d(1, 1, -1), new Vector3d(1, -1, 1), new Vector3d(1, -1, -1),
                new Vector3d(-1, 1, 1), new Vector3d(-1, 1, -1), new Vector3d(-1, -1, 1), new Vector3d(-1, -1, -1)
            };

            static List<Vector3d> SortedHullVerts(ConvexHull3 h)
            {
                var list = new List<Vector3d>(h.HullVertices);
                list.Sort((a, b) => {
                    int c = a.x.CompareTo(b.x);
                    if (c != 0) return c;
                    c = a.y.CompareTo(b.y);
                    if (c != 0) return c;
                    return a.z.CompareTo(b.z);
                });
                return list;
            }

            static void AssertNotExtreme(Vector3d p, Vector3d[] dirs, double[] maxVals, string label)
            {
                for (int d = 0; d < dirs.Length; ++d) {
                    double v = p.x * dirs[d].x + p.y * dirs[d].y + p.z * dirs[d].z;
                    Assert.True(v < maxVals[d], $"{label} unexpectedly extreme in direction {d}: {v} >= {maxVals[d]}");
                }
            }

            static Vector3d OutwardFacetNormal(ConvexHull3 h, int fi)
            {
                int[] f = h.HullFacets[fi];
                Vector3d a = h.HullVertices[f[0]];
                Vector3d b = h.HullVertices[f[1]];
                Vector3d c = h.HullVertices[f[2]];
                // ExactPredicates.Orient3d(a, b, c, d) = det([b-a, c-a, d-a]);
                // ConvexHull3 satisfies Orient3d(a, b, c, inner) <= 0, so (b - a) x (c - a) points outward.
                return (b - a).Cross(c - a).Normalized;
            }

            static Vector3d FacetCentroid(ConvexHull3 h, int fi)
            {
                int[] f = h.HullFacets[fi];
                Vector3d sum = Vector3d.Zero;
                for (int k = 0; k < f.Length; ++k) sum += h.HullVertices[f[k]];
                return sum / f.Length;
            }

            // Sub-case A: 7-vertex sliver spindle (r = 8e-8, z in [-1, 1]).
            // All 7 vertices are Akl-26 extremes and every facet has sin(angle) < 1e-6 (fWellCond[fi] == false),
            // so keeping p12 and p9 relies strictly on ExactPredicates.Orient3d confirmation (kills M1).
            var seed7 = new List<Vector3d> {
                new Vector3d(0.0, 0.0, -1.0),
                new Vector3d(0.0, 0.0,  1.0)
            };
            double th = 22.5 * Math.PI / 180.0;
            double r = 8e-8;
            double[] zs = { 0.25, -0.25, 0.12, -0.12, 0.0 };
            for (int k = 0; k < 5; ++k) {
                double ang = th + 2.0 * Math.PI * k / 5.0;
                seed7.Add(new Vector3d(r * Math.Cos(ang), r * Math.Sin(ang), zs[k]));
            }
            var inner7 = new ConvexHull3(seed7) { BuildMesh = false, MergeCoplanarFaces = false }.LetCompute();
            Assert.Equal(10, inner7.HullFacets.Length);
            double[] ext7 = new double[26];
            for (int d = 0; d < 26; ++d) {
                double mx = double.NegativeInfinity;
                for (int i = 0; i < seed7.Count; ++i)
                    mx = Math.Max(mx, seed7[i].Dot(aklDirs[d]));
                ext7[d] = mx;
            }

            // Confirm every facet is a sliver (sin(angle) <= 1e-6) so the float filter skips all 10 facets.
            for (int fi = 0; fi < inner7.HullFacets.Length; ++fi) {
                int[] f = inner7.HullFacets[fi];
                Vector3d a = inner7.HullVertices[f[0]];
                Vector3d b = inner7.HullVertices[f[1]];
                Vector3d c = inner7.HullVertices[f[2]];
                Vector3d e1 = b - a, e2 = c - a;
                double sin = e1.Cross(e2).Length / (e1.Length * e2.Length);
                Assert.True(sin <= 1e-6, $"Expected sliver facet {fi}, got sin={sin:E3}");
            }

            double diag7 = 2.0;
            Vector3d p12 = FacetCentroid(inner7, 0) + (1e-12 * diag7) * OutwardFacetNormal(inner7, 0);
            Vector3d p9 = FacetCentroid(inner7, 5) + (1e-9 * diag7) * OutwardFacetNormal(inner7, 5);
            AssertNotExtreme(p12, aklDirs, ext7, "spindle-p12");
            AssertNotExtreme(p9, aklDirs, ext7, "spindle-p9");

            var verts7 = new List<Vector3d>(seed7) { p12, p9 };
            for (int j = 0; j < 70; ++j) {
                Vector3d baseV = seed7[j % seed7.Count];
                verts7.Add(new Vector3d(0.2 * baseV.x, 0.2 * baseV.y, 0.2 * baseV.z + 0.002 * (j - 35)));
            }
            var pruned7 = MeshConvexDecomposition.PruneInteriorVerticesForHull(verts7, diag7);
            Assert.NotNull(pruned7);
            Assert.True(pruned7.Count < verts7.Count);
            Assert.Contains(p12, pruned7);
            Assert.Contains(p9, pruned7);

            var full7 = new ConvexHull3(verts7) { BuildMesh = false }.LetCompute();
            var fromPruned7 = new ConvexHull3(pruned7) { BuildMesh = false }.LetCompute();
            Assert.Contains(p12, full7.HullVertices);
            Assert.Contains(p9, full7.HullVertices);
            Assert.Equal(SortedHullVerts(full7), SortedHullVerts(fromPruned7));

            // Sub-case B: well-conditioned wide 7-vertex spindle (r = 0.5, min sin >= 0.47 >> 1e-6)
            // with non-extreme points at 1e-12 and 1e-9 * diag outside oblique facets
            // (kills M1+M10 widened float filter up to +1e-3 * diag).
            var seedWide = new List<Vector3d> {
                new Vector3d(0.0, 0.0, -1.0),
                new Vector3d(0.0, 0.0,  1.0)
            };
            double rWide = 0.5;
            for (int k = 0; k < 5; ++k) {
                double ang = th + 2.0 * Math.PI * k / 5.0;
                seedWide.Add(new Vector3d(rWide * Math.Cos(ang), rWide * Math.Sin(ang), zs[k]));
            }
            var innerWide = new ConvexHull3(seedWide) { BuildMesh = false, MergeCoplanarFaces = false }.LetCompute();
            Assert.Equal(10, innerWide.HullFacets.Length);
            double[] extWide = new double[26];
            for (int d = 0; d < 26; ++d) {
                double mx = double.NegativeInfinity;
                for (int i = 0; i < seedWide.Count; ++i)
                    mx = Math.Max(mx, seedWide[i].Dot(aklDirs[d]));
                extWide[d] = mx;
            }
            double diagWide = 2.0;
            Vector3d o12 = FacetCentroid(innerWide, 0) + (1e-12 * diagWide) * OutwardFacetNormal(innerWide, 0);
            Vector3d o9 = FacetCentroid(innerWide, 5) + (1e-9 * diagWide) * OutwardFacetNormal(innerWide, 5);
            AssertNotExtreme(o12, aklDirs, extWide, "wide-p12");
            AssertNotExtreme(o9, aklDirs, extWide, "wide-p9");

            var vertsWide = new List<Vector3d>(seedWide) { o12, o9 };
            for (int j = 0; j < 70; ++j) {
                double t = (j + 1) / 71.0;
                vertsWide.Add(new Vector3d(
                    0.15 * Math.Cos(j * 2.399963229728653),
                    0.15 * Math.Sin(j * 2.399963229728653),
                    0.2 * (2.0 * t - 1.0)));
            }
            var prunedWide = MeshConvexDecomposition.PruneInteriorVerticesForHull(vertsWide, diagWide);
            Assert.NotNull(prunedWide);
            Assert.True(prunedWide.Count < vertsWide.Count);
            Assert.Contains(o12, prunedWide);
            Assert.Contains(o9, prunedWide);

            var fullWide = new ConvexHull3(vertsWide) { BuildMesh = false }.LetCompute();
            var fromPrunedWide = new ConvexHull3(prunedWide) { BuildMesh = false }.LetCompute();
            Assert.Contains(o12, fullWide.HullVertices);
            Assert.Contains(o9, fullWide.HullVertices);
            Assert.Equal(SortedHullVerts(fullWide), SortedHullVerts(fromPrunedWide));
        }

        [Fact]
        public void FinalOverlapCheck_ReturnsCutFailed_AndKeepsPiecesPopulated()
        {
            // Sub-case A (pure public input, no test hook): two strictly disjoint unit spheres whose
            // outward-simplified 8-vertex hulls overlap in the caller frame.
            var sphereGen = new Sphere3Generator_NormalizedCube { Radius = 1.0, EdgeVertices = 4 };
            DMesh3 sA = sphereGen.Generate().MakeDMesh();
            DMesh3 sB = sphereGen.Generate().MakeDMesh();
            MeshTransforms.Translate(sB, new Vector3d(1.44, 1.44, 0.0));
            MeshEditor.Append(sA, sB);
            Assert.True(string.IsNullOrEmpty(MeshRobustRepair.NotCleanReason(sA, checkSelfIntersections: true)));

            var dSimp = new MeshConvexDecomposition(sA) {
                ConcavityThreshold = 0.9,
                MaxVerticesPerHull = 8,
                PreventHullOverlap = true,
                MergeHulls = false,
                CertifyConcavity = false
            };
            Assert.False(dSimp.Compute());
            Assert.Equal(ConvexDecompositionStatus.CutFailed, dSimp.Status);
            Assert.Contains("MaxVerticesPerHull", dSimp.Error);
            Assert.Contains("overlap", dSimp.Error);
            Assert.Equal(2, dSimp.Pieces.Count);
            Assert.Equal(2, dSimp.Hulls.Count);
            Assert.True(dSimp.AllPartsClean);
            Assert.True(dSimp.AllHullsConvexAndClean);
        }

        static DMesh3 BuildPokedBoxAtOffset(double depth, Vector3d offset)
        {
            var m = new DMesh3();
            int apex = m.AppendVertex(new Vector3d(0.5 - depth, 0.3, 0.6));
            int a = m.AppendVertex(new Vector3d(1.5, 0.1, 0.4));
            int b = m.AppendVertex(new Vector3d(1.5, 0.5, 0.4));
            int c = m.AppendVertex(new Vector3d(1.5, 0.3, 0.9));
            m.AppendTriangle(a, b, c);
            m.AppendTriangle(apex, b, a);
            m.AppendTriangle(apex, c, b);
            m.AppendTriangle(apex, a, c);
            MeshEditor.Append(m, MakeBox(0.0, 0.0, 0.0, 0.5, 1.0, 1.0));
            MeshTransforms.Translate(m, offset);
            return m;
        }

        [Fact]
        public void CallerFrameStage2Repair_VolumeGuard_RejectsLargeDriftAndFailsCompute()
        {
            Vector3d farOffset = new Vector3d(1e12, 0.0, 0.0);
            DMesh3 input = BuildPokedBoxAtOffset(0.004, farOffset);
            Assert.False(string.IsNullOrEmpty(MeshRobustRepair.NotCleanReason(input, checkSelfIntersections: true)));

            // Confirm precondition: stage 1 (UlpFactor=0) stays dirty; stage 2 (UlpFactor=256) becomes clean
            // with relative volume drift > 1e-4 so the volume guard is genuinely exercised (kills M5).
            DMesh3 s1 = new DMesh3(input);
            new MeshRoundingRepair(s1) {
                SharedPositionsTouch = true,
                UlpFactor = 0,
                AbsoluteTolerance = 0,
                MaxDisplacement = 1e-5,
                DegenerateArea = 1e-12
            }.Apply();
            string s1Reason = MeshRobustRepair.NotCleanReason(s1, checkSelfIntersections: true);
            Assert.False(string.IsNullOrEmpty(s1Reason));

            double volBefore = MeshConvexDecomposition.SignedVolume(input);
            DMesh3 s2 = new DMesh3(input);
            new MeshRoundingRepair(s2) {
                SharedPositionsTouch = true,
                UlpFactor = 256,
                MaxDisplacement = 1e-5,
                DegenerateArea = 1e-12
            }.Apply();
            string s2Reason = MeshRobustRepair.NotCleanReason(s2, checkSelfIntersections: true);
            Assert.True(string.IsNullOrEmpty(s2Reason), $"s2 dirty (s1={s1Reason}): {s2Reason}");
            double volAfter = MeshConvexDecomposition.SignedVolume(s2);
            double relVolDiff = Math.Abs(volAfter - volBefore) / volBefore;
            Assert.True(relVolDiff > 1e-4, $"Expected stage-2 relative volume drift > 1e-4, got {relVolDiff:E3}");

            // Direct helper check: volume guard rejects stage 2 and leaves the part marked failed.
            DMesh3 part = new DMesh3(input);
            Assert.False(MeshConvexDecomposition.TryRepairCallerFramePart(ref part));

            // End-to-end Compute() via internal CallerPartTestHook returns CutFailed with populated Pieces.
            DMesh3 cube = MakeBox(0.0, 0.0, 0.0, 1.0, 1.0, 1.0);
            var decomp = new MeshConvexDecomposition(cube) {
                CallerPartTestHook = _ => BuildPokedBoxAtOffset(0.004, farOffset)
            };
            Assert.False(decomp.Compute());
            Assert.Equal(ConvexDecompositionStatus.CutFailed, decomp.Status);
            Assert.False(decomp.AllPartsClean);
            Assert.Single(decomp.Pieces);

            // Positive control: small poke at 1e10 offset fails stage 1 but passes stage 2 within <= 1e-4 volume drift.
            DMesh3 tinyPoke = BuildPokedBoxAtOffset(5e-5, new Vector3d(1e10, 0.0, 0.0));
            Assert.False(string.IsNullOrEmpty(MeshRobustRepair.NotCleanReason(tinyPoke, checkSelfIntersections: true)));
            Assert.True(MeshConvexDecomposition.TryRepairCallerFramePart(ref tinyPoke));
            Assert.True(string.IsNullOrEmpty(MeshRobustRepair.NotCleanReason(tinyPoke, checkSelfIntersections: true)));
        }

        [Fact]
        public void MergePass_UnionCap_RecordsCountsAndStopsAtCap()
        {
            DMesh3 scene = new DMesh3();
            for (int ix = 0; ix < 4; ++ix) {
                for (int iy = 0; iy < 3; ++iy) {
                    for (int iz = 0; iz < 2; ++iz) {
                        double x = ix * 0.1;
                        double y = iy * 0.1;
                        double z = iz * 0.1;
                        MeshEditor.Append(scene, MakeBox(x, y, z, x + 0.02, y + 0.02, z + 0.02));
                    }
                }
            }
            Assert.True(string.IsNullOrEmpty(MeshRobustRepair.NotCleanReason(scene, checkSelfIntersections: true)));

            var decomp = new MeshConvexDecomposition(scene) {
                AbsoluteConcavityThreshold = 100.0,
                CertifyConcavity = false,
                PreventHullOverlap = false,
                MergeHulls = true,
                MaxHulls = 64
            };
            Assert.True(decomp.Compute(), $"{decomp.Status}: {decomp.Error}");
            Assert.Equal(ConvexDecompositionStatus.Success, decomp.Status);
            Assert.Equal(256L, decomp.Counts["merge_union_attempts"]);
            Assert.Equal(1L, decomp.Counts["merge_union_cap_hit"]);
            Assert.True(decomp.AllPartsClean);
            Assert.True(decomp.AllHullsConvexAndClean);

            // Small input stays well below the cap and still records both counter keys.
            var small = new MeshConvexDecomposition(BuildLBracket()) {
                ConcavityThreshold = 0.01,
                MctsIterations = 30,
                MergeHulls = true
            };
            Assert.True(small.Compute(), $"{small.Status}: {small.Error}");
            Assert.True(small.Counts.ContainsKey("merge_union_attempts"));
            Assert.Equal(0L, small.Counts["merge_union_cap_hit"]);
        }

        [Fact]
        public void ExactPlaneCut_FilterBound_FallsBackToExactOnOppositeSignDouble()
        {
            // Clean outward-wound tetrahedron whose apex P evaluates strictly > 0 in double
            // ((n.x*P.x + n.y*P.y + n.z*P.z) - d = +1.11e-16) but strictly < 0 exactly (-2.09e-17).
            // The double error bound (16 * eps * sum) forces exact fallback; setting it to 0 makes
            // ExactPlaneCut misclassify P as positive and attempt a spurious split (kills filter-bound mutant).
            Vector3d A = new Vector3d(0.0, 0.0, 0.0);
            Vector3d B = new Vector3d(0.5, 0.0, 0.0);
            Vector3d C = new Vector3d(0.0, 0.5, 0.0);
            Vector3d P = new Vector3d(0.5154004474658859, 0.36231807671612676, 0.43658966277608474);
            var tet = new DMesh3();
            int ia = tet.AppendVertex(A);
            int ib = tet.AppendVertex(B);
            int ic = tet.AppendVertex(C);
            int ip = tet.AppendVertex(P);
            tet.AppendTriangle(ia, ic, ib);
            tet.AppendTriangle(ip, ia, ib);
            tet.AppendTriangle(ip, ib, ic);
            tet.AppendTriangle(ip, ic, ia);
            Assert.True(MeshConvexDecomposition.SignedVolume(tet) > 0.0);
            Assert.True(string.IsNullOrEmpty(MeshRobustRepair.NotCleanReason(tet, checkSelfIntersections: true)));

            Vector3d n = new Vector3d(1.0, 0.7, 0.3);
            double d = 0.9;
            double dblVal = (n.x * P.x + n.y * P.y + n.z * P.z) - d;
            Assert.True(dblVal > 0.0, $"Expected positive double plane value at P, got {dblVal:E3}");

            bool ok = MeshConvexDecomposition.ExactPlaneCut(
                tet, n, d, out DMesh3 neg, out DMesh3 pos, out bool nonSplitting, out string err);
            Assert.False(ok, $"Expected non-splitting cut, got ok=true err={err}");
            Assert.True(nonSplitting);
            Assert.NotNull(neg);
            Assert.Null(pos);

            // Sub-case B (mirror positive-exact undecided apex; kills Fallback -> 0):
            // T = 2^46 gives ulp(T) = 2^-6 = 0.015625, so all coordinates below are exact IEEE-754 doubles.
            // At P2, n2·P2 = +0.125 sits strictly inside the filter bound (16 * eps * 2^47 = 0.25),
            // while A2, B2, C2 are strictly negative (-1.0, -1.0, -1.5). Treating undecided P2 as 0
            // misclassifies this crossing tetrahedron as non-splitting.
            double T = ExactPoint3.ScaleB(1.0, 46);
            Vector3d A2 = new Vector3d(T - 0.5, -T - 0.5, 0.0);
            Vector3d B2 = new Vector3d(T - 0.5, -T - 0.5, 1.0);
            Vector3d C2 = new Vector3d(T - 1.0, -T - 0.5, 0.5);
            Vector3d P2 = new Vector3d(T + 0.0625, -T + 0.0625, 0.5);
            var tet2 = new DMesh3();
            int ia2 = tet2.AppendVertex(A2);
            int ib2 = tet2.AppendVertex(B2);
            int ic2 = tet2.AppendVertex(C2);
            int ip2 = tet2.AppendVertex(P2);
            tet2.AppendTriangle(ia2, ib2, ic2);
            tet2.AppendTriangle(ip2, ia2, ic2);
            tet2.AppendTriangle(ip2, ic2, ib2);
            tet2.AppendTriangle(ip2, ib2, ia2);
            double v2 = MeshConvexDecomposition.SignedVolume(tet2);
            Assert.True(v2 > 0.0, $"Expected positive signed volume for mirror tet, got {v2:E3}");
            string clean2 = MeshRobustRepair.NotCleanReason(tet2, checkSelfIntersections: true);
            Assert.True(string.IsNullOrEmpty(clean2), $"Mirror tet not clean: {clean2}");

            Vector3d n2 = new Vector3d(1.0, 1.0, 0.0);
            double d2 = 0.0;
            double dblVal2 = (n2.x * P2.x + n2.y * P2.y + n2.z * P2.z) - d2;
            double bound2 = 16.0 * ExactPredicates.Epsilon * (Math.Abs(n2.x * P2.x) + Math.Abs(n2.y * P2.y) + Math.Abs(n2.z * P2.z) + Math.Abs(d2));
            Assert.True(dblVal2 > 0.0 && dblVal2 < bound2, $"Expected 0 < dblVal2 < bound2, got {dblVal2:E3} vs {bound2:E3}");

            bool ok2 = MeshConvexDecomposition.ExactPlaneCut(
                tet2, n2, d2, out DMesh3 neg2, out DMesh3 pos2, out bool nonSplit2, out string err2);
            Assert.True(ok2, $"Expected real split on mirror tet, got nonSplit={nonSplit2} err={err2}");
            Assert.False(nonSplit2);
            Assert.NotNull(neg2);
            Assert.NotNull(pos2);
            Assert.True(string.IsNullOrEmpty(MeshRobustRepair.NotCleanReason(neg2, checkSelfIntersections: true)));
            Assert.True(string.IsNullOrEmpty(MeshRobustRepair.NotCleanReason(pos2, checkSelfIntersections: true)));
            static double LocalSignedVolume(DMesh3 mesh, Vector3d origin)
            {
                double v6 = 0.0;
                foreach (int tid in mesh.TriangleIndices()) {
                    Index3i t = mesh.GetTriangle(tid);
                    Vector3d a = mesh.GetVertex(t.a) - origin;
                    Vector3d b = mesh.GetVertex(t.b) - origin;
                    Vector3d c = mesh.GetVertex(t.c) - origin;
                    v6 += a.Dot(b.Cross(c));
                }
                return v6 / 6.0;
            }
            Vector3d origin2 = new Vector3d(T, -T, 0.0);
            double v2Local = LocalSignedVolume(tet2, origin2);
            double vNeg2 = LocalSignedVolume(neg2, origin2);
            double vPos2 = LocalSignedVolume(pos2, origin2);
            Assert.True(vNeg2 > 0.0 && vPos2 > 0.0, $"Expected positive half volumes, got neg={vNeg2:E3} pos={vPos2:E3}");
            // At T = 2^46, ulp(T) = 0.015625 (~1.1% of diag), so rounding cut vertices to double yields ~2.3e-3 drift.
            double relDrift2 = Math.Abs((vNeg2 + vPos2) - v2Local) / v2Local;
            Assert.True(relDrift2 < 1e-2, $"Mirror tet volume drift: {relDrift2:E3}");
        }

        [Fact]
        public void WorkingFrame_ExtremePow2Scales_BitIdenticalAndKillsZeroFrameExp()
        {
            DMesh3 l = BuildLBracket();
            var baseD = new MeshConvexDecomposition(l) {
                ConcavityThreshold = 0.01,
                MctsIterations = 30
            };
            Assert.True(baseD.Compute(), $"{baseD.Status}: {baseD.Error}");
            Assert.Equal(2, baseD.Pieces.Count);

            int[] exponents = { -60, 60, -200, 200, -500, 500 };
            foreach (int k in exponents) {
                var scaled = new DMesh3(l);
                foreach (int vid in scaled.VertexIndices()) {
                    Vector3d v = scaled.GetVertex(vid);
                    scaled.SetVertex(vid, new Vector3d(
                        ExactPoint3.ScaleB(v.x, k),
                        ExactPoint3.ScaleB(v.y, k),
                        ExactPoint3.ScaleB(v.z, k)));
                }
                var d = new MeshConvexDecomposition(scaled) {
                    ConcavityThreshold = 0.01,
                    MctsIterations = 30
                };
                Assert.True(d.Compute(), $"k={k}: {d.Status}: {d.Error}");
                Assert.Equal(baseD.Pieces.Count, d.Pieces.Count);
                Assert.Equal(ExactPoint3.ScaleB(baseD.ReferenceScale, k), d.ReferenceScale);
                for (int i = 0; i < d.Hulls.Count; ++i) {
                    Assert.Equal(baseD.Hulls[i].VertexCount, d.Hulls[i].VertexCount);
                    Assert.Equal(baseD.Hulls[i].TriangleCount, d.Hulls[i].TriangleCount);
                    foreach (int vid in baseD.Hulls[i].VertexIndices()) {
                        Vector3d v = d.Hulls[i].GetVertex(vid);
                        Vector3d back = new Vector3d(
                            ExactPoint3.ScaleB(v.x, -k),
                            ExactPoint3.ScaleB(v.y, -k),
                            ExactPoint3.ScaleB(v.z, -k));
                        Assert.Equal(baseD.Hulls[i].GetVertex(vid), back);
                    }
                }
            }
        }

        [Fact]
        public void TryCommitExactCut_AttemptTotal_AccumulatesAcrossSplits_AndCutHalvesAreClean()
        {
            // Complements ExactCut_PerSplitAttemptCap_IsEnforced: the per-split cap counts only this split's attempts,
            // while the run total passed by ref keeps accumulating (it is not reset per split).
            DMesh3 cube = MakeBox(0.0, 0.0, 0.0, 1.0, 1.0, 1.0);
            var ranked = new List<MeshConvexDecomposition.CuttingPlane>();
            for (int k = 0; k < 63; ++k)
                ranked.Add(new MeshConvexDecomposition.CuttingPlane(Vector3d.AxisX, 5.0 + k, 0.1)); // misses the cube
            ranked.Add(new MeshConvexDecomposition.CuttingPlane(Vector3d.AxisX, 0.5, 0.1));         // splits it

            long attempts = 7;
            Assert.True(MeshConvexDecomposition.TryCommitExactCut(cube, ranked, 0.002,
                out List<DMesh3> neg, out List<DMesh3> pos, out int used, out string err, ref attempts), err);
            Assert.Equal(63, used);
            Assert.Equal(7L + 64L, attempts);
            Assert.Single(neg);
            Assert.Single(pos);
            Assert.True(string.IsNullOrEmpty(MeshRobustRepair.NotCleanReason(neg[0], checkSelfIntersections: true)));
            Assert.True(string.IsNullOrEmpty(MeshRobustRepair.NotCleanReason(pos[0], checkSelfIntersections: true)));
            Assert.Equal(0.5, MeshConvexDecomposition.SignedVolume(neg[0]), 12);
            Assert.Equal(0.5, MeshConvexDecomposition.SignedVolume(pos[0]), 12);
        }

        [Theory]
        [InlineData(63, true)]  // the first searched plane is attempt 64 of the split: still allowed
        [InlineData(64, false)] // 64 non-splitting planes use up the per-split cap before the searched planes
        public void Compute_PerSplitAttemptCapExhausted_ReturnsCutFailed(int misses, bool expectSuccess)
        {
            // Review of #3091: end-to-end through Compute(). An internal hook puts `misses` planes that miss the piece
            // (one exact-cut attempt each) in front of the searched planes of every split.
            DMesh3 l = BuildLBracket();
            int splits = 0;
            var d = new MeshConvexDecomposition(l) {
                ConcavityThreshold = 0.01,
                MctsIterations = 40,
                RankedPlanesTestHook = ranked => {
                    splits++;
                    var r = new List<MeshConvexDecomposition.CuttingPlane>();
                    for (int k = 0; k < misses; ++k)
                        r.Add(new MeshConvexDecomposition.CuttingPlane(Vector3d.AxisX, 1000.0 + k, 0.1));
                    r.AddRange(ranked);
                    return r;
                }
            };
            bool ok = d.Compute();
            Assert.True(splits >= 1);
            if (expectSuccess) {
                Assert.True(ok, d.Error);
                Assert.Equal(ConvexDecompositionStatus.Success, d.Status);
                Assert.Equal(2, d.Pieces.Count);
                MeshConvexDecompositionOracleTests.AssertValidDecomposition(l, d, 0.01 * d.ReferenceScale);
            } else {
                Assert.False(ok);
                Assert.Equal(ConvexDecompositionStatus.CutFailed, d.Status);
                Assert.Contains("per-split exact-cut attempt cap (64)", d.Error);
                Assert.Equal(1, splits);
            }
        }

        [Fact]
        public void NonFiniteOrOverThresholdLeafConcavity_ReturnsBudgetExceeded_NeverSuccess()
        {
            // Review of #3091: the final status guard (!IsFinite(MaxConcavity) || MaxConcavity > tau) is unreachable
            // on finite inputs, so an internal hook replaces the leaf concavity before the output pass.
            DMesh3 cube = MakeBox(0.0, 0.0, 0.0, 1.0, 1.0, 1.0);

            var control = new MeshConvexDecomposition(cube) { CertifyConcavity = false, LeafConcavityTestHook = c => c };
            Assert.True(control.Compute(), control.Error);
            Assert.Equal(ConvexDecompositionStatus.Success, control.Status);
            Assert.Equal(0.0, control.MaxConcavity);

            // Boundary: with AbsoluteConcavityThreshold = 0.25 the unit cube's working frame is the caller frame
            // (extent 1, frame exponent 0), so tauWork = 0.25. A leaf exactly at tau succeeds; just above it does not.
            var atTau = new MeshConvexDecomposition(cube) {
                CertifyConcavity = false, AbsoluteConcavityThreshold = 0.25, LeafConcavityTestHook = _ => 0.25
            };
            Assert.True(atTau.Compute(), atTau.Error);
            Assert.Equal(0.25, atTau.MaxConcavity);
            var overTau = new MeshConvexDecomposition(cube) {
                CertifyConcavity = false, AbsoluteConcavityThreshold = 0.25, LeafConcavityTestHook = _ => 0.2525
            };
            Assert.False(overTau.Compute());
            Assert.Equal(ConvexDecompositionStatus.BudgetExceeded, overTau.Status);
            Assert.Equal(0.2525, overTau.MaxConcavity);
            Assert.Single(overTau.Pieces);

            foreach (double injected in new[] { double.NaN, double.PositiveInfinity, double.MaxValue / 4 }) {
                var d = new MeshConvexDecomposition(cube) { CertifyConcavity = false, LeafConcavityTestHook = _ => injected };
                Assert.False(d.Compute(), $"injected {injected}: returned Success");
                Assert.Equal(ConvexDecompositionStatus.BudgetExceeded, d.Status);
                Assert.Single(d.Pieces);
                Assert.True(d.AllHullsConvexAndClean);
                Assert.True(d.MaxConcavity > d.ReferenceScale, $"injected {injected}: MaxConcavity {d.MaxConcavity}");
                if (double.IsNaN(injected) || double.IsInfinity(injected))
                    Assert.Equal(double.PositiveInfinity, d.MaxConcavity);
            }
        }
    }

    static class ConvexHull3TestExt
    {
        public static ConvexHull3 LetCompute(this ConvexHull3 ch)
        {
            Assert.True(ch.Compute());
            return ch;
        }
    }
}
