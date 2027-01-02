using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Procedural regression, invariance, reuse, and determinism tests for the #4710 convex decomposition
    /// passenger rule (input passenger grouping, margin check, cut re-attachment, V2 cut-created passengers,
    /// chain resolution, large-solid separation, 0-passenger preservation, thread determinism, and 2^k scaling).
    /// </summary>
    public class MeshConvexDecompositionPassengerTests
    {
        // =====================================================================
        // Procedural mesh builders (small, clean, closed, outward-oriented)
        // =====================================================================

        static DMesh3 MakeBox(double x0, double x1, double y0, double y1, double z0, double z1)
        {
            var m = DMesh3.WithoutNormals();
            int v000 = m.AppendVertex(new Vector3d(x0, y0, z0));
            int v100 = m.AppendVertex(new Vector3d(x1, y0, z0));
            int v110 = m.AppendVertex(new Vector3d(x1, y1, z0));
            int v010 = m.AppendVertex(new Vector3d(x0, y1, z0));
            int v001 = m.AppendVertex(new Vector3d(x0, y0, z1));
            int v101 = m.AppendVertex(new Vector3d(x1, y0, z1));
            int v111 = m.AppendVertex(new Vector3d(x1, y1, z1));
            int v011 = m.AppendVertex(new Vector3d(x0, y1, z1));

            // Outward CCW winding (signed volume > 0).
            m.AppendTriangle(v000, v010, v110); m.AppendTriangle(v000, v110, v100); // -z
            m.AppendTriangle(v001, v101, v111); m.AppendTriangle(v001, v111, v011); // +z
            m.AppendTriangle(v000, v100, v101); m.AppendTriangle(v000, v101, v001); // -y
            m.AppendTriangle(v010, v011, v111); m.AppendTriangle(v010, v111, v110); // +y
            m.AppendTriangle(v000, v001, v011); m.AppendTriangle(v000, v011, v010); // -x
            m.AppendTriangle(v100, v110, v111); m.AppendTriangle(v100, v111, v101); // +x
            return m;
        }

        static DMesh3 MakeLShape(double xLen, double zLen, double armThick, double yLen)
        {
            var poly = new[] {
                new Vector2d(0.0, 0.0),
                new Vector2d(xLen, 0.0),
                new Vector2d(xLen, armThick),
                new Vector2d(armThick, armThick),
                new Vector2d(armThick, zLen),
                new Vector2d(0.0, zLen),
            };
            return ExtrudeSimplePolygonXZ(poly, 0.0, yLen);
        }

        // Clean single L-shape with a tiny ear connected to the vertical arm at x = 0.3 that protrudes
        // into x in [0.3, 0.335], z in [0.303, 0.312], so cutting along x = 0.3 severs it onto the x >= 0.3 side
        // right above the horizontal arm (within 0.25 * tau and < 1 % volume of the horizontal arm).
        static DMesh3 MakeLShapeWithSeverableTab()
        {
            var poly = new[] {
                new Vector2d(0.0, 0.0),
                new Vector2d(1.2, 0.0),
                new Vector2d(1.2, 0.300),
                new Vector2d(0.300, 0.300),
                new Vector2d(0.300, 0.303),
                new Vector2d(0.335, 0.303),
                new Vector2d(0.335, 0.312),
                new Vector2d(0.300, 0.312),
                new Vector2d(0.300, 0.800),
                new Vector2d(0.0, 0.800),
            };
            return ExtrudeSimplePolygonXZ(poly, 0.0, 0.4);
        }

        static DMesh3 ExtrudeSimplePolygonXZ(Vector2d[] poly, double y0, double y1)
        {
            int n = poly.Length;
            var m = DMesh3.WithoutNormals();
            for (int i = 0; i < n; ++i)
                m.AppendVertex(new Vector3d(poly[i].x, y0, poly[i].y));
            for (int i = 0; i < n; ++i)
                m.AppendVertex(new Vector3d(poly[i].x, y1, poly[i].y));

            for (int i = 0; i < n; ++i) {
                int j = (i + 1) % n;
                m.AppendTriangle(i, n + i, j);
                m.AppendTriangle(j, n + i, n + j);
            }

            var tris2d = EarClipCCW(poly);
            foreach (var t in tris2d) {
                m.AppendTriangle(t.a, t.b, t.c);
                m.AppendTriangle(n + t.a, n + t.c, n + t.b);
            }
            return m;
        }

        static List<Index3i> EarClipCCW(Vector2d[] poly)
        {
            var idx = new List<int>(poly.Length);
            for (int i = 0; i < poly.Length; ++i) idx.Add(i);
            var tris = new List<Index3i>(poly.Length - 2);
            int guard = 0;
            while (idx.Count > 3 && guard++ < poly.Length * poly.Length) {
                bool clipped = false;
                for (int k = 0; k < idx.Count; ++k) {
                    int ia = idx[(k + idx.Count - 1) % idx.Count];
                    int ib = idx[k];
                    int ic = idx[(k + 1) % idx.Count];
                    Vector2d a = poly[ia], b = poly[ib], c = poly[ic];
                    double area2 = (b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x);
                    if (area2 <= 0.0) continue;
                    bool hasInside = false;
                    for (int m = 0; m < idx.Count; ++m) {
                        int ip = idx[m];
                        if (ip == ia || ip == ib || ip == ic) continue;
                        if (PointInTri2d(poly[ip], a, b, c)) { hasInside = true; break; }
                    }
                    if (!hasInside) {
                        tris.Add(new Index3i(ia, ib, ic));
                        idx.RemoveAt(k);
                        clipped = true;
                        break;
                    }
                }
                if (!clipped) break;
            }
            if (idx.Count == 3)
                tris.Add(new Index3i(idx[0], idx[1], idx[2]));
            return tris;
        }

        static bool PointInTri2d(Vector2d p, Vector2d a, Vector2d b, Vector2d c)
        {
            double c1 = (b.x - a.x) * (p.y - a.y) - (b.y - a.y) * (p.x - a.x);
            double c2 = (c.x - b.x) * (p.y - b.y) - (c.y - b.y) * (p.x - b.x);
            double c3 = (a.x - c.x) * (p.y - c.y) - (a.y - c.y) * (p.x - c.x);
            return c1 >= 0.0 && c2 >= 0.0 && c3 >= 0.0;
        }

        static DMesh3 CombineSolids(params DMesh3[] solids)
        {
            var combined = DMesh3.WithoutNormals();
            foreach (DMesh3 s in solids)
                MeshEditor.Append(combined, s);
            return combined;
        }

        static DMesh3 MakeSlabWithStuds(int studsPerArm)
        {
            var parts = new List<DMesh3> { MakeLShape(2.0, 1.2, 0.3, 0.6) };
            for (int i = 0; i < studsPerArm; ++i) {
                double x0 = 0.38 + i * (1.40 / Math.Max(studsPerArm, 1));
                parts.Add(MakeBox(x0, x0 + 0.04, 0.25, 0.29, 0.304, 0.324));
            }
            for (int i = 0; i < studsPerArm; ++i) {
                double z0 = 0.38 + i * (0.68 / Math.Max(studsPerArm, 1));
                parts.Add(MakeBox(0.304, 0.324, 0.25, 0.29, z0, z0 + 0.04));
            }
            return CombineSolids(parts.ToArray());
        }

        static DMesh3 ScalePow2(DMesh3 src, int exp)
        {
            var m = new DMesh3(src);
            foreach (int vid in m.VertexIndices()) {
                Vector3d v = m.GetVertex(vid);
                m.SetVertex(vid, new Vector3d(
                    ExactPoint3.ScaleB(v.x, exp),
                    ExactPoint3.ScaleB(v.y, exp),
                    ExactPoint3.ScaleB(v.z, exp)));
            }
            return m;
        }

        static void AssertBitIdenticalHulls(MeshConvexDecomposition a, MeshConvexDecomposition b, int scaleExpAtoB = 0)
        {
            Assert.Equal(a.Status, b.Status);
            Assert.Equal(a.Hulls.Count, b.Hulls.Count);
            for (int hi = 0; hi < a.Hulls.Count; ++hi) {
                DMesh3 ha = a.Hulls[hi];
                DMesh3 hb = b.Hulls[hi];
                Assert.Equal(ha.VertexCount, hb.VertexCount);
                Assert.Equal(ha.TriangleCount, hb.TriangleCount);
                int[] va = ha.VertexIndices().ToArray();
                int[] vb = hb.VertexIndices().ToArray();
                for (int i = 0; i < va.Length; ++i) {
                    Vector3d pa = ha.GetVertex(va[i]);
                    Vector3d pb = hb.GetVertex(vb[i]);
                    if (scaleExpAtoB != 0) {
                        pa = new Vector3d(
                            ExactPoint3.ScaleB(pa.x, scaleExpAtoB),
                            ExactPoint3.ScaleB(pa.y, scaleExpAtoB),
                            ExactPoint3.ScaleB(pa.z, scaleExpAtoB));
                    }
                    Assert.Equal(BitConverter.DoubleToInt64Bits(pa.x), BitConverter.DoubleToInt64Bits(pb.x));
                    Assert.Equal(BitConverter.DoubleToInt64Bits(pa.y), BitConverter.DoubleToInt64Bits(pb.y));
                    Assert.Equal(BitConverter.DoubleToInt64Bits(pa.z), BitConverter.DoubleToInt64Bits(pb.z));
                }
                int[] ta = ha.TriangleIndices().ToArray();
                int[] tb = hb.TriangleIndices().ToArray();
                for (int i = 0; i < ta.Length; ++i)
                    Assert.Equal(ha.GetTriangle(ta[i]), hb.GetTriangle(tb[i]));
            }
        }

        // =====================================================================
        // 1. Slab with many studs
        // =====================================================================

        [Fact]
        public void SlabWithManyStuds_SucceedsWithinSmallHullBudget()
        {
            DMesh3 mesh = MakeSlabWithStuds(studsPerArm: 10); // 1 slab + 20 separate studs = 21 solids
            Assert.Equal(string.Empty, MeshRobustRepair.NotCleanReason(mesh, checkSelfIntersections: true));

            // Without passengers, 21 separate solids immediately exceed MaxHulls = 6.
            var d = new MeshConvexDecomposition(mesh) { MaxHulls = 6 };
            Assert.True(d.Compute(), d.Status + ": " + d.Error);
            Assert.Equal(ConvexDecompositionStatus.Success, d.Status);
            Assert.False(d.UsedOverlapFallback);
            Assert.Equal(20L, d.Counts["input_passengers"]);
            Assert.InRange(d.Hulls.Count, 2, 4);
            MeshConvexDecompositionOracleTests.AssertValidDecomposition(mesh, d, checkCertifiedConcavity: false);
            Assert.All(d.Pieces, p => Assert.True(p.ConcavityCertified));
            Assert.True(d.MaxConcavity <= d.ConcavityThreshold * d.ReferenceScale);
        }

        // =====================================================================
        // 2. Passenger slightly outside the host's convex hull (0.25 * tau margin)
        // =====================================================================

        [Fact]
        public void PassengerSlightlyOutsideHull_AttachesWithinQuarterTau_StaysSeparateBeyond()
        {
            DMesh3 host = MakeLShape(1.0, 1.0, 0.3, 0.4); // D ≈ 1.47, tau ≈ 0.0735, 0.25*tau ≈ 0.0184

            // Case A: stud sits strictly outside CH(host) (y > 0.4) at max distance 0.010 < 0.25 * tau.
            DMesh3 nearStud = MakeBox(0.62, 0.66, 0.402, 0.410, 0.13, 0.17);
            DMesh3 meshNear = CombineSolids(host, nearStud);
            Assert.Equal(string.Empty, MeshRobustRepair.NotCleanReason(meshNear, checkSelfIntersections: true));

            var dNear = new MeshConvexDecomposition(meshNear);
            Assert.True(dNear.Compute(), dNear.Status + ": " + dNear.Error);
            Assert.Equal(ConvexDecompositionStatus.Success, dNear.Status);
            Assert.False(dNear.UsedOverlapFallback);
            Assert.Equal(1L, dNear.Counts["input_passengers"]);
            Assert.Equal(2, dNear.Hulls.Count);
            MeshConvexDecompositionOracleTests.AssertValidDecomposition(meshNear, dNear, checkCertifiedConcavity: false);

            // Case B: same stud moved to max distance 0.026 > 0.25 * tau (still < 1 % volume) must stay separate.
            DMesh3 farStud = MakeBox(0.62, 0.66, 0.418, 0.426, 0.13, 0.17);
            DMesh3 meshFar = CombineSolids(host, farStud);
            Assert.Equal(string.Empty, MeshRobustRepair.NotCleanReason(meshFar, checkSelfIntersections: true));

            var dFar = new MeshConvexDecomposition(meshFar);
            Assert.True(dFar.Compute(), dFar.Status + ": " + dFar.Error);
            Assert.Equal(ConvexDecompositionStatus.Success, dFar.Status);
            Assert.False(dFar.UsedOverlapFallback);
            Assert.Equal(0L, dFar.Counts["input_passengers"]);
            Assert.Equal(3, dFar.Hulls.Count);
            MeshConvexDecompositionOracleTests.AssertValidDecomposition(meshFar, dFar, checkCertifiedConcavity: false);
        }

        // =====================================================================
        // 3. Passenger cut in two + unhosted passenger becomes its own piece
        // =====================================================================

        [Fact]
        public void PassengerCutInTwo_ReattachesOnBothSides_AndUnhostedBecomesOwnPiece()
        {
            // Part A: two disjoint thin passenger bars resting on y > 0.4 (within 0.25 * tau of CH(L)),
            // straddling x = 0.3 and z = 0.3 respectively so whichever arm cut the search picks cuts a passenger bar in two.
            DMesh3 host = MakeLShape(1.2, 0.8, 0.3, 0.4);
            DMesh3 barAcrossX = MakeBox(0.15, 0.45, 0.402, 0.408, 0.05, 0.12);
            DMesh3 barAcrossZ = MakeBox(0.05, 0.12, 0.402, 0.408, 0.15, 0.45);
            DMesh3 meshCut = CombineSolids(host, barAcrossX, barAcrossZ);
            Assert.Equal(string.Empty, MeshRobustRepair.NotCleanReason(meshCut, checkSelfIntersections: true));

            // Direct exact cut along x = 0.3 splits barAcrossX into two halves and re-attaches each half to its arm.
            var attached = MeshConvexDecomposition.AttachPassengersFull(
                MeshConvexDecomposition.SplitCavityAwareSolids(meshCut), margin: 0.02, out int initPass);
            Assert.Equal(2, initPass);
            Assert.Single(attached);
            long attempts = 0;
            var planeX = new List<MeshConvexDecomposition.CuttingPlane> {
                new MeshConvexDecomposition.CuttingPlane(Vector3d.AxisX, 0.3, 0.0)
            };
            bool cutOk = MeshConvexDecomposition.TryCommitExactCut(
                attached[0], planeX, volumeWeight: 1.0,
                out List<DMesh3> negComps, out List<DMesh3> posComps, out _, out string err,
                ref attempts, pastFilms: false, usePassengers: true, passengerMargin: 0.02);
            Assert.True(cutOk, err);
            Assert.Single(negComps);
            Assert.Single(posComps);
            double origVol = MeshConvexDecomposition.SignedVolume(meshCut);
            double cutVol = MeshConvexDecomposition.SignedVolume(negComps[0]) + MeshConvexDecomposition.SignedVolume(posComps[0]);
            Assert.True(Math.Abs(cutVol - origVol) < 1e-6 * origVol, $"cutVol {cutVol} != origVol {origVol}");

            // End-to-end Compute() with MaxHulls = 2 succeeds only because both cut passenger halves re-attach.
            var dCut = new MeshConvexDecomposition(meshCut) { MaxHulls = 2 };
            Assert.True(dCut.Compute(), dCut.Status + ": " + dCut.Error);
            Assert.Equal(ConvexDecompositionStatus.Success, dCut.Status);
            Assert.False(dCut.UsedOverlapFallback);
            Assert.Equal(2L, dCut.Counts["input_passengers"]);
            Assert.Equal(2, dCut.Hulls.Count);
            MeshConvexDecompositionOracleTests.AssertValidDecomposition(meshCut, dCut, checkCertifiedConcavity: false);

            // Part B: passenger sits inside CH(L) in the concave bay, far (> 0.25 * tau) from both cut arms;
            // after the L is cut, it has no host on its side and must become its own standalone piece (3 hulls).
            DMesh3 hostBay = MakeLShape(1.0, 1.0, 0.3, 0.4);
            DMesh3 floatingStud = MakeBox(0.56, 0.60, 0.18, 0.22, 0.56, 0.60);
            DMesh3 meshBay = CombineSolids(hostBay, floatingStud);
            Assert.Equal(string.Empty, MeshRobustRepair.NotCleanReason(meshBay, checkSelfIntersections: true));

            var dBay = new MeshConvexDecomposition(meshBay);
            Assert.True(dBay.Compute(), dBay.Status + ": " + dBay.Error);
            Assert.Equal(ConvexDecompositionStatus.Success, dBay.Status);
            Assert.False(dBay.UsedOverlapFallback);
            Assert.Equal(1L, dBay.Counts["input_passengers"]);
            Assert.Equal(3, dBay.Hulls.Count);
            MeshConvexDecompositionOracleTests.AssertValidDecomposition(meshBay, dBay, checkCertifiedConcavity: false);
            // Part C: tagged passenger re-attachment when cutting shrinks the host piece so passenger > 1 % of that sub-piece
            // (verifies tagged Step-A re-attachment, not just Step-B volume-ratio attachment).
            // Asymmetric L: large base x in [0, 4], z in [0, 1], y in [0, 1] (Vol=4.0)
            // plus small tab arm x in [0, 0.3], z in [1.0, 1.4], y in [0, 1] (Vol=0.12); total Vol = 4.12.
            DMesh3 asymHost = ExtrudeSimplePolygonXZ(new[] {
                new Vector2d(0.0, 0.0), new Vector2d(4.0, 0.0), new Vector2d(4.0, 1.0),
                new Vector2d(0.3, 1.0), new Vector2d(0.3, 1.4), new Vector2d(0.0, 1.4)
            }, 0.0, 1.0);
            // Passenger bar straddling z = 1.0 across y in [1.005, 1.035] (0.035 < 0.25*tau ≈ 0.055):
            // size 0.28 x 0.03 x 0.50 => Vol = 0.0042 (0.10 % <= 1 % of asymHost Vol 4.12).
            // After cutting at z = 1.0, the z >= 1.0 half has Vol = 0.0021 = 1.75 % > 1 % of the small arm (Vol = 0.12),
            // so only tagged Step-A re-attachment keeps it attached to the small arm.
            DMesh3 straddleBar = MakeBox(0.01, 0.29, 1.005, 1.035, 0.75, 1.25);
            DMesh3 asymMesh = CombineSolids(asymHost, straddleBar);
            Assert.Equal(string.Empty, MeshRobustRepair.NotCleanReason(asymMesh, checkSelfIntersections: true));
            var asymAttached = MeshConvexDecomposition.AttachPassengersFull(
                MeshConvexDecomposition.SplitCavityAwareSolids(asymMesh), margin: 0.05, out int asymPass);
            Assert.Equal(1, asymPass);
            Assert.Single(asymAttached);
            long attAsym = 0;
            var planeZ1 = new List<MeshConvexDecomposition.CuttingPlane> {
                new MeshConvexDecomposition.CuttingPlane(Vector3d.AxisZ, 1.0, 0.0)
            };
            Assert.True(MeshConvexDecomposition.TryCommitExactCut(
                asymAttached[0], planeZ1, volumeWeight: 1.0,
                out List<DMesh3> negAsym, out List<DMesh3> posAsym, out _, out string errAsym,
                ref attAsym, pastFilms: false, usePassengers: true, passengerMargin: 0.05), errAsym);
            Assert.Single(negAsym);
            Assert.Single(posAsym);
        }

        // =====================================================================
        // 4. V2 cut-created passenger rule: active with input passengers, off without
        // =====================================================================

        [Fact]
        public void CutCreatedPassenger_ReattachesWithInputPassengers_StaysSeparateWithout()
        {
            // Single solid with a tiny ear connected across x = 0.3 (0 input passengers):
            // cutting at x = 0.3 severs the ear onto the x >= 0.3 side within 0.25 * tau of the horizontal arm.
            DMesh3 tabSolid = MakeLShapeWithSeverableTab();
            Assert.Equal(string.Empty, MeshRobustRepair.NotCleanReason(tabSolid, checkSelfIntersections: true));

            // With 0 input passengers, V2 must NOT run: the severed ear remains a separate component on the pos side.
            var planeX = new List<MeshConvexDecomposition.CuttingPlane> {
                new MeshConvexDecomposition.CuttingPlane(Vector3d.AxisX, 0.3, 0.0)
            };
            long att0 = 0;
            Assert.True(MeshConvexDecomposition.TryCommitExactCut(
                tabSolid, planeX, volumeWeight: 1.0,
                out List<DMesh3> neg0, out List<DMesh3> pos0, out _, out string err0,
                ref att0, pastFilms: false, usePassengers: false, passengerMargin: 0.02), err0);
            Assert.Single(neg0);
            Assert.Equal(2, pos0.Count);

            // With 1 unrelated input passenger (activating V2), the cut-created tiny ear attaches to the horizontal arm.
            long att1 = 0;
            Assert.True(MeshConvexDecomposition.TryCommitExactCut(
                tabSolid, planeX, volumeWeight: 1.0,
                out List<DMesh3> neg1, out List<DMesh3> pos1, out _, out string err1,
                ref att1, pastFilms: false, usePassengers: true, passengerMargin: 0.02), err1);
            Assert.Single(neg1);
            Assert.Single(pos1);

            // End-to-end check: without input passengers, MaxHulls = 2 fails or produces 3 hulls if x = 0.3 is cut;
            // adding an unrelated input passenger lets V2 absorb the severed tab cleanly.
            DMesh3 inputStud = MakeBox(0.05, 0.09, 0.402, 0.408, 0.05, 0.09);
            DMesh3 withInputPass = CombineSolids(tabSolid, inputStud);
            Assert.Equal(string.Empty, MeshRobustRepair.NotCleanReason(withInputPass, checkSelfIntersections: true));
            var d = new MeshConvexDecomposition(withInputPass) { MaxHulls = 2 };
            Assert.True(d.Compute(), d.Status + ": " + d.Error);
            Assert.Equal(ConvexDecompositionStatus.Success, d.Status);
            Assert.False(d.UsedOverlapFallback);
            Assert.Equal(1L, d.Counts["input_passengers"]);
            Assert.Equal(2, d.Hulls.Count);
            MeshConvexDecompositionOracleTests.AssertValidDecomposition(withInputPass, d, checkCertifiedConcavity: false);
        }

        // =====================================================================
        // 5. Chain of passengers (A -> B -> C resolves to root host A)
        // =====================================================================

        [Fact]
        public void ChainOfPassengers_ResolvesToRootHost_AndChecksRootMargin()
        {
            // A (L-shape, Vol = 1.75) -> B (Vol = 0.0138 = 0.79 % of A) -> C (Vol = 8e-6 = 0.058 % of B).
            // B's hull is much smaller than A's hull, so C directly picks B, B picks A, and the chain resolves to A.
            DMesh3 solidA = MakeLShape(2.0, 2.0, 0.5, 1.0);
            DMesh3 solidB = MakeBox(0.55, 0.79, 0.38, 0.62, 0.55, 0.79);
            DMesh3 solidC = MakeBox(0.792, 0.812, 0.49, 0.51, 0.66, 0.68);
            DMesh3 chainMesh = CombineSolids(solidA, solidB, solidC);
            Assert.Equal(string.Empty, MeshRobustRepair.NotCleanReason(chainMesh, checkSelfIntersections: true));

            var attached = MeshConvexDecomposition.AttachPassengersFull(
                new List<DMesh3> { solidA, solidB, solidC }, margin: 0.035, out int passCount);
            Assert.Equal(2, passCount);
            DMesh3 root = Assert.Single(attached);
            double expectedVol = MeshConvexDecomposition.SignedVolume(chainMesh);
            double rootVol = MeshConvexDecomposition.SignedVolume(root);
            Assert.True(Math.Abs(rootVol - expectedVol) < 1e-6 * expectedVol, "Chain leaf C must not be lost");

            var d = new MeshConvexDecomposition(chainMesh);
            Assert.True(d.Compute(), d.Status + ": " + d.Error);
            Assert.Equal(ConvexDecompositionStatus.Success, d.Status);
            Assert.False(d.UsedOverlapFallback);
            Assert.Equal(2L, d.Counts["input_passengers"]);
            MeshConvexDecompositionOracleTests.AssertValidDecomposition(chainMesh, d, checkCertifiedConcavity: false);

            // Margin-exceeded chain: B is 0.010 outside A (<= 0.012), C is 0.009 outside B (<= 0.012),
            // but C is 0.019 outside A (> 0.012) so C must stay standalone rather than attaching to A.
            DMesh3 bigA = MakeBox(0.0, 10.0, 0.0, 10.0, 0.0, 10.0);               // Vol = 1000
            DMesh3 midB = MakeBox(10.002, 10.010, 4.0, 5.0, 4.0, 5.0);            // Vol = 0.008 (0.0008 % of A)
            DMesh3 tinyC = MakeBox(10.011, 10.019, 4.49, 4.51, 4.49, 4.51);       // Vol = 3.2e-6 (0.04 % of B)
            var resMargin = MeshConvexDecomposition.AttachPassengersFull(
                new List<DMesh3> { bigA, midB, tinyC }, margin: 0.012, out int passMargin);
            Assert.Equal(1, passMargin);
            Assert.Equal(2, resMargin.Count);
        }

        // =====================================================================
        // 6. Two large solids with overlapping hulls must stay apart
        // =====================================================================

        [Fact]
        public void TwoLargeSolidsWithOverlappingHulls_StayApart()
        {
            // A (L-shape, Vol = 0.204) and B (box, Vol = 0.02187 = 10.7 % of A > 1 %) strictly inside CH(A).
            DMesh3 solidA = MakeLShape(1.0, 1.0, 0.3, 0.4);
            DMesh3 solidB = MakeBox(0.35, 0.62, 0.05, 0.35, 0.35, 0.62);
            DMesh3 mesh = CombineSolids(solidA, solidB);
            Assert.Equal(string.Empty, MeshRobustRepair.NotCleanReason(mesh, checkSelfIntersections: true));

            var d = new MeshConvexDecomposition(mesh);
            Assert.True(d.Compute(), d.Status + ": " + d.Error);
            Assert.Equal(ConvexDecompositionStatus.Success, d.Status);
            Assert.False(d.UsedOverlapFallback);
            Assert.Equal(0L, d.Counts["input_passengers"]);
            Assert.Equal(3, d.Hulls.Count);
            MeshConvexDecompositionOracleTests.AssertValidDecomposition(mesh, d, checkCertifiedConcavity: false);
        }

        // =====================================================================
        // 7. Input without passengers: unchanged path & same hulls as before
        // =====================================================================

        [Fact]
        public void InputWithoutPassengers_TakesUnchangedPathAndSameHulls()
        {
            DMesh3 left = MakeLShape(1.0, 1.0, 0.3, 0.4);
            DMesh3 right = MakeLShape(1.0, 1.0, 0.3, 0.4);
            foreach (int vid in right.VertexIndices())
                right.SetVertex(vid, right.GetVertex(vid) + new Vector3d(2.0, 0.0, 0.0));
            DMesh3 twoSolids = CombineSolids(left, right);
            Assert.Equal(string.Empty, MeshRobustRepair.NotCleanReason(twoSolids, checkSelfIntersections: true));

            var solids = MeshConvexDecomposition.SplitCavityAwareSolids(twoSolids);
            var afterAttach = MeshConvexDecomposition.AttachPassengersFull(solids, margin: 0.05, out int passCount);
            Assert.Equal(0, passCount);
            Assert.Same(solids, afterAttach);

            var d = new MeshConvexDecomposition(twoSolids);
            Assert.True(d.Compute(), d.Status + ": " + d.Error);
            Assert.Equal(ConvexDecompositionStatus.Success, d.Status);
            Assert.False(d.UsedOverlapFallback);
            Assert.Equal(0L, d.Counts["input_passengers"]);
            Assert.Equal(4, d.Hulls.Count);
            MeshConvexDecompositionOracleTests.AssertValidDecomposition(twoSolids, d, checkCertifiedConcavity: false);

            // End-to-end check: a single-solid input (0 input passengers) with a severable tab cut along x = 0.3
            // with MergeHulls = false must keep the severed tab as a 3rd piece (V2 stays off on 0-passenger inputs).
            DMesh3 tabOnly = MakeLShapeWithSeverableTab();
            // Working frame of tabOnly (bounds x in [0, 1.2], maxDim = 1.2, center.x = 0.6, frameExp = 0): x = 0.3 => work x = -0.3.
            var dTab = new MeshConvexDecomposition(tabOnly) {
                MergeHulls = false,
                RankedPlanesTestHook = _ => new List<MeshConvexDecomposition.CuttingPlane> {
                    new MeshConvexDecomposition.CuttingPlane(Vector3d.AxisX, -0.3, 0.0)
                }
            };
            Assert.True(dTab.Compute(), dTab.Status + ": " + dTab.Error);
            Assert.Equal(0L, dTab.Counts["input_passengers"]);
            Assert.Equal(3, dTab.Hulls.Count);
            MeshConvexDecompositionOracleTests.AssertValidDecomposition(tabOnly, dTab, checkCertifiedConcavity: false);
        }

        // =====================================================================
        // 8. Reuse: second call on the same object
        // =====================================================================

        [Fact]
        public void Reuse_SecondCallOnSameObject_RepeatsBitIdenticallyAndResetsPassengerState()
        {
            DMesh3 studMesh = MakeSlabWithStuds(studsPerArm: 8);
            DMesh3 plainMesh = MakeLShape(1.0, 1.0, 0.3, 0.4);

            var d = new MeshConvexDecomposition(studMesh);
            Assert.True(d.Compute(), d.Status + ": " + d.Error);
            Assert.Equal(16L, d.Counts["input_passengers"]);

            var freshStud = new MeshConvexDecomposition(studMesh);
            Assert.True(freshStud.Compute(), freshStud.Status + ": " + freshStud.Error);
            AssertBitIdenticalHulls(freshStud, d);

            // Second call on the same instance with the same passenger mesh.
            Assert.True(d.Compute(), d.Status + ": " + d.Error);
            Assert.Equal(16L, d.Counts["input_passengers"]);
            AssertBitIdenticalHulls(freshStud, d);

            // Third call on the same instance switched to a 0-passenger mesh must reset passenger state cleanly.
            d.Mesh = plainMesh;
            Assert.True(d.Compute(), d.Status + ": " + d.Error);
            Assert.Equal(0L, d.Counts["input_passengers"]);
            var freshPlain = new MeshConvexDecomposition(plainMesh);
            Assert.True(freshPlain.Compute(), freshPlain.Status + ": " + freshPlain.Error);
            AssertBitIdenticalHulls(freshPlain, d);
        }

        // =====================================================================
        // 9. Parallel determinism: 1, 2, and 4 threads give bit-identical hulls
        // =====================================================================

        [Fact]
        public void ParallelDeterminism_OneTwoAndFourThreads_BitIdentical()
        {
            DMesh3 mesh = MakeSlabWithStuds(studsPerArm: 10);

            var d1 = new MeshConvexDecomposition(mesh) { MaxThreads = 1 };
            var d2 = new MeshConvexDecomposition(mesh) { MaxThreads = 2 };
            var d4 = new MeshConvexDecomposition(mesh) { MaxThreads = 4 };

            Assert.True(d1.Compute(), d1.Status + ": " + d1.Error);
            Assert.True(d2.Compute(), d2.Status + ": " + d2.Error);
            Assert.True(d4.Compute(), d4.Status + ": " + d4.Error);

            Assert.Equal(20L, d1.Counts["input_passengers"]);
            Assert.Equal(d1.Counts.OrderBy(k => k.Key), d2.Counts.OrderBy(k => k.Key));
            Assert.Equal(d1.Counts.OrderBy(k => k.Key), d4.Counts.OrderBy(k => k.Key));
            AssertBitIdenticalHulls(d1, d2);
            AssertBitIdenticalHulls(d1, d4);
        }

        // =====================================================================
        // 10. Power-of-two scaling and Similarity.All invariance
        // =====================================================================

        [Fact]
        public void ScaleByPowersOfTwo_AndSimilarityInvariance_PreservePassengersAndHulls()
        {
            DMesh3 mesh = MakeSlabWithStuds(studsPerArm: 4); // 8 studs, fast across all transforms
            var d0 = new MeshConvexDecomposition(mesh);
            Assert.True(d0.Compute(), d0.Status + ": " + d0.Error);
            Assert.Equal(ConvexDecompositionStatus.Success, d0.Status);
            Assert.Equal(8L, d0.Counts["input_passengers"]);
            MeshConvexDecompositionOracleTests.AssertValidDecomposition(mesh, d0, checkCertifiedConcavity: false);

            foreach (int exp in new[] { 5, -5 }) {
                DMesh3 scaled = ScalePow2(mesh, exp);
                var ds = new MeshConvexDecomposition(scaled);
                Assert.True(ds.Compute(), $"exp={exp}: {ds.Status}: {ds.Error}");
                Assert.Equal(8L, ds.Counts["input_passengers"]);
                AssertBitIdenticalHulls(d0, ds, scaleExpAtoB: exp);
            }

            foreach (Similarity sim in Similarity.All()) {
                DMesh3 transformed = Invariance.Transformed(mesh, sim);
                var dt = new MeshConvexDecomposition(transformed);
                Assert.True(dt.Compute(), $"{sim.Name}: {dt.Status}: {dt.Error}");
                Assert.False(dt.UsedOverlapFallback, sim.Name);
                Assert.Equal(8L, dt.Counts["input_passengers"]);
                MeshConvexDecompositionOracleTests.AssertValidDecomposition(transformed, dt, checkCertifiedConcavity: false);

                if (sim.IsExact) {
                    Assert.Equal(d0.Hulls.Count, dt.Hulls.Count);
                    for (int i = 0; i < dt.Hulls.Count; ++i) {
                        DMesh3 mapped = Invariance.MappedBack(dt.Hulls[i], sim);
                        Assert.Equal(d0.Hulls[i].VertexCount, mapped.VertexCount);
                        Assert.Equal(d0.Hulls[i].TriangleCount, mapped.TriangleCount);
                        foreach (int vid in d0.Hulls[i].VertexIndices())
                            Assert.Equal(d0.Hulls[i].GetVertex(vid), mapped.GetVertex(vid));
                    }
                }
            }
        }
    }
}
