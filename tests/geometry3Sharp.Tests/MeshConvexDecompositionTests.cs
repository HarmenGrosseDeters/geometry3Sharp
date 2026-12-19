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
            DMesh3 hollow = BuildNestedHollowSphere(6);
            var dh = new MeshConvexDecomposition(hollow) {
                SearchStrategy = ConvexSearchStrategy.Greedy,
                ConcavityThreshold = 0.16,
                MaxHulls = 32,
                CandidatePlanesPerAxis = 8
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

            // Outward-conservative hull vertex cap on a sphere (many vertices -> capped <= 16)
            DMesh3 sphere = new Sphere3Generator_NormalizedCube { Radius = 1.0, EdgeVertices = 6 }.Generate().MakeDMesh();
            var dCap = new MeshConvexDecomposition(sphere) {
                MaxVerticesPerHull = 16,
                CertifyConcavity = false
            };
            Assert.True(dCap.Compute(), dCap.Error);
            Assert.Single(dCap.Hulls);
            Assert.True(dCap.Hulls[0].VertexCount <= 16, $"expected <= 16 hull verts, got {dCap.Hulls[0].VertexCount}");
            MeshConvexDecompositionOracleTests.AssertHullValidAndConvex(dCap.Hulls[0], "capped-sphere-hull");
            MeshConvexDecompositionOracleTests.AssertContainment(dCap.Hulls[0], sphere, "capped-sphere");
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

            foreach (Similarity sim in Similarity.All()) {
                DMesh3 m = Invariance.Transformed(l, sim);
                var d = new MeshConvexDecomposition(m) {
                    ConcavityThreshold = 0.01,
                    MctsIterations = 30
                };
                Assert.True(d.Compute(), $"{sim.Name}: {d.Error}");
                Assert.Equal(baseD.Pieces.Count, d.Pieces.Count);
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

        [Fact]
        public void Determinism_Reuse_Cancellation_AndBudgetBoundaries()
        {
            DMesh3 l = BuildLBracket();

            // Serial == Parallel bit-identical
            var dSerial = new MeshConvexDecomposition(l) { ConcavityThreshold = 0.01, MctsIterations = 30, MaxThreads = 1 };
            var dPar = new MeshConvexDecomposition(l) { ConcavityThreshold = 0.01, MctsIterations = 30, MaxThreads = 0 };
            Assert.True(dSerial.Compute() && dPar.Compute());
            Assert.Equal(dSerial.Pieces.Count, dPar.Pieces.Count);
            for (int i = 0; i < dSerial.Hulls.Count; ++i) {
                Assert.Equal(dSerial.Hulls[i].TriangleCount, dPar.Hulls[i].TriangleCount);
                foreach (int vid in dSerial.Hulls[i].VertexIndices())
                    Assert.Equal(dSerial.Hulls[i].GetVertex(vid), dPar.Hulls[i].GetVertex(vid));
            }

            // Reuse: compute A then B on one instance == fresh instance on B
            DMesh3 box = MakeBox(0, 0, 0, 1, 1, 1);
            var reused = new MeshConvexDecomposition(l) { ConcavityThreshold = 0.01, MctsIterations = 30 };
            Assert.True(reused.Compute());
            reused.Mesh = box;
            Assert.True(reused.Compute());
            Assert.Single(reused.Pieces);
            Assert.Equal(0.0, reused.MaxConcavity);

            // Mid-run cancellation + post-cancel reuse
            int calls = 0;
            reused.Mesh = l;
            reused.CancelF = () => ++calls >= 3;
            Assert.False(reused.Compute());
            Assert.Equal(ConvexDecompositionStatus.Cancelled, reused.Status);
            reused.CancelF = null;
            Assert.True(reused.Compute());
            Assert.Equal(2, reused.Pieces.Count);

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
    }
}
