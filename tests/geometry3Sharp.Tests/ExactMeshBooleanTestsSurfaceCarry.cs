// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Linq;
using System.Numerics;
using System.Threading;
using g3;
using gs;
using Xunit;
using Ops = g3.ExactMeshBoolean.Operations;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// #2409 lever 1: same-patch threshold carry before carried_crossings in ExactMeshBoolean.trace_open_winding
    /// (strict lazy-chi variant V1-full: preserves the materialized ancestor chain's far points/re-seeds and
    /// bit-identical output). Procedural inputs only.
    /// </summary>
    public class ExactMeshBooleanTestsSurfaceCarry
    {
        const int S = 400;

        static BigInteger Q(double v)
        {
            BigInteger m; int e;
            ExactPoint3.Decompose(v, out m, out e);
            if (m.IsZero == false && e + S < 0)
                throw new ArgumentException("Q: " + v + " needs a larger scale S");
            return m.IsZero ? BigInteger.Zero : (m << (e + S));
        }

        static DMesh3 OpenBox(Vector3d min, Vector3d max, int edgeVertices, bool openTop)
        {
            DMesh3 m = new GridBox3Generator() {
                Box = new Box3d(new AxisAlignedBox3d(min, max)),
                EdgeVertices = edgeVertices
            }.Generate().MakeDMesh();
            double cutZ = openTop ? max.z : min.z;
            foreach (int t in m.TriangleIndices().ToArray()) {
                double cz = m.GetTriCentroid(t).z;
                if (openTop ? cz > cutZ - 1e-9 : cz < cutZ + 1e-9)
                    m.RemoveTriangle(t, true, false);
            }
            return m;
        }

        static DMesh3 ClosedBox(Vector3d min, Vector3d max, int edgeVertices)
        {
            return new GridBox3Generator() {
                Box = new Box3d(new AxisAlignedBox3d(min, max)),
                EdgeVertices = edgeVertices
            }.Generate().MakeDMesh();
        }

        static ExactMeshBoolean NewOp(DMesh3 a, DMesh3 b, Ops op, bool surfaceCarry = true)
        {
            return new ExactMeshBoolean(new DMesh3(a), new DMesh3(b), op) {
                AllowOpenMeshes = true,
                AntipodalMaxBoundarySegments = 20000,
                PerPatchOpenWinding = true,
                TracedOpenWinding = true,
                TracedAcrossEdges = true,
                TracedSurfaceCarry = surfaceCarry
            };
        }

        static void AssertValidOpenResult(ExactMeshBoolean r, string what)
        {
            Assert.True(r.Status == ExactMeshBoolean.BooleanStatus.Success, $"{what}: {r.Status} {r.Error}");
            Assert.True(r.Result != null && r.Result.TriangleCount > 0, $"{what}: empty result");
            Assert.True(Invariance.AllFinite(r.Result), $"{what}: non-finite output");
            Assert.True(r.RoundingClean, $"{what}: rounding not clean");
            MeshRobustRepair.Defects defects = MeshRobustRepair.FindDefects(r.Result, false);
            MeshRobustRepair.Defects allowed = MeshRobustRepair.Defects.NotClosed | MeshRobustRepair.Defects.DegenerateTriangles;
            Assert.Equal(MeshRobustRepair.Defects.None, defects & ~allowed);
        }

        [Fact]
        public void MidpointToCentroidBound_CoversExactDistanceAndGuardsOverflowAndNaN()
        {
            var rng = new Random(17);
            int checkedCount = 0;
            for (int trial = 0; trial < 400; ++trial) {
                double ext = Math.Pow(2, 5 + rng.Next(40));
                Vector3d c = new Vector3d(rng.NextDouble() - 0.5, rng.NextDouble() - 0.5, rng.NextDouble() - 0.5) * ext;
                Vector3d u, v, w;
                if (trial % 4 == 0) {
                    // skinny sliver along X with tiny height along Y
                    u = c + new Vector3d(-ext, 0, 0);
                    v = c + new Vector3d(ext, 0, 0);
                    w = c + new Vector3d(0, ext * 1e-6, 0);
                } else {
                    u = c + new Vector3d(rng.NextDouble() - 0.5, rng.NextDouble() - 0.5, rng.NextDouble() - 0.5) * ext;
                    v = c + new Vector3d(rng.NextDouble() - 0.5, rng.NextDouble() - 0.5, rng.NextDouble() - 0.5) * ext;
                    w = c + new Vector3d(rng.NextDouble() - 0.5, rng.NextDouble() - 0.5, rng.NextDouble() - 0.5) * ext;
                }
                double eu = (trial % 5 == 0) ? 0 : rng.NextDouble() * 1e-9 * ext;
                double ev = (trial % 5 == 0) ? 0 : rng.NextDouble() * 1e-9 * ext;
                double ew = (trial % 5 == 0) ? 0 : rng.NextDouble() * 1e-9 * ext;
                double err = eu + ev + ew;

                double bound = ExactMeshBoolean.midpoint_to_centroid_bound(u, v, w, err);
                Assert.True(bound >= 0 && double.IsNaN(bound) == false, $"trial {trial}: invalid bound {bound}");

                // Worst-case exact perturbation within eu, ev, ew per coordinate
                BigInteger[] pu = { Q(u.x) + Q(rng.Next(2) == 0 ? eu : -eu), Q(u.y) + Q(rng.Next(2) == 0 ? eu : -eu), Q(u.z) + Q(rng.Next(2) == 0 ? eu : -eu) };
                BigInteger[] pv = { Q(v.x) + Q(rng.Next(2) == 0 ? ev : -ev), Q(v.y) + Q(rng.Next(2) == 0 ? ev : -ev), Q(v.z) + Q(rng.Next(2) == 0 ? ev : -ev) };
                BigInteger[] pw = { Q(w.x) + Q(rng.Next(2) == 0 ? ew : -ew), Q(w.y) + Q(rng.Next(2) == 0 ? ew : -ew), Q(w.z) + Q(rng.Next(2) == 0 ? ew : -ew) };
                BigInteger vx = (pu[0] - pw[0]) + (pv[0] - pw[0]);
                BigInteger vy = (pu[1] - pw[1]) + (pv[1] - pw[1]);
                BigInteger vz = (pu[2] - pw[2]) + (pv[2] - pw[2]);
                // Exact |V / 6|^2 <= bound^2  <=>  V_x^2 + V_y^2 + V_z^2 <= (6 * bound)^2 (in Q-scaled integers)
                BigInteger lhs = vx * vx + vy * vy + vz * vz;
                BigInteger rhs6 = 6 * Q(bound);
                Assert.True(lhs <= rhs6 * rhs6, $"trial {trial}: exact |m_e - c_p| exceeded bound {bound}");
                checkedCount++;
            }
            Assert.Equal(400, checkedCount);

            // Worst-case error-bound check (Class 5): u == v == w (d == 0), eu = ev = 0, ew = err > 0
            // Exact |m_e - c_p| = |((u - (w - err)) + (v - (w - err))) / 6| = 2 * sqrt(3) * err / 6 = (sqrt(3) / 3) * err.
            // Kills reducing 3.5 * err below 2 * sqrt(3) * err (~3.4641 * err).
            {
                var p0 = new Vector3d(10, 20, 30);
                double errW = 1e-3;
                double bWorst = ExactMeshBoolean.midpoint_to_centroid_bound(p0, p0, p0, errW);
                BigInteger[] pu = { Q(p0.x), Q(p0.y), Q(p0.z) };
                BigInteger[] pw = { Q(p0.x) - Q(errW), Q(p0.y) - Q(errW), Q(p0.z) - Q(errW) };
                BigInteger vx = 2 * (pu[0] - pw[0]);
                BigInteger vy = 2 * (pu[1] - pw[1]);
                BigInteger vz = 2 * (pu[2] - pw[2]);
                BigInteger lhs = vx * vx + vy * vy + vz * vz;
                BigInteger rhs6 = 6 * Q(bWorst);
                Assert.True(lhs <= rhs6 * rhs6, $"worst-case err bound {bWorst} below exact (sqrt(3)/3)*err");
            }

            // Skinny sliver tightness: long edge 100, altitude 0.01 -> exact |m_e - c_p| = 0.01 / 3 ~ 0.00333 << diam / 3 = 33.3
            double sliver = ExactMeshBoolean.midpoint_to_centroid_bound(
                new Vector3d(0, 0, 0), new Vector3d(100, 0, 0), new Vector3d(50, 0.01, 0), 0);
            Assert.True(sliver < 0.004 && sliver >= 0.01 / 3.0, $"sliver bound={sliver}");

            // Overflow / NaN guard: Inf + (-Inf) must yield +infinity, never NaN
            double huge = double.MaxValue * 0.75;
            double infBound = ExactMeshBoolean.midpoint_to_centroid_bound(
                new Vector3d(huge, 0, 0), new Vector3d(-huge, 0, 0), new Vector3d(-huge, 0, 0), 0);
            Assert.True(double.IsPositiveInfinity(infBound), $"expected +Infinity, got {infBound}");
            double nanBound = ExactMeshBoolean.midpoint_to_centroid_bound(
                new Vector3d(double.NaN, 0, 0), Vector3d.Zero, Vector3d.Zero, 0);
            Assert.True(double.IsPositiveInfinity(nanBound), $"expected +Infinity for NaN input, got {nanBound}");
        }

        [Fact]
        public void OpenMeshes_ToggleIdentity_VerifyClean_AndExercisesFastPathAndReplay()
        {
            DMesh3 a = OpenBox(new Vector3d(0, 0, 0), new Vector3d(1, 1, 1), 6, openTop: true);
            DMesh3 b = OpenBox(new Vector3d(0.35, 0.3, 0.25), new Vector3d(1.35, 1.3, 1.25), 6, openTop: false);

            foreach (Ops op in new[] { Ops.Union, Ops.Intersection, Ops.Difference }) {
                ExactMeshBoolean on = NewOp(a, b, op, surfaceCarry: true);
                Assert.True(on.Compute(), $"{op} on: {on.Error}");
                AssertValidOpenResult(on, $"{op} on");
                Assert.True(on.TracedSurfaceCarried > 0, $"{op}: expected surface carries > 0");
                Assert.True(on.TracedSurfaceReplayed > 0, $"{op}: expected lazy replays > 0");

                ExactMeshBoolean off = NewOp(a, b, op, surfaceCarry: false);
                Assert.True(off.Compute(), $"{op} off: {off.Error}");
                AssertValidOpenResult(off, $"{op} off");
                Assert.Equal(0L, off.TracedSurfaceCarried);
                Assert.Equal(0L, off.TracedSurfaceReplayed);

                Assert.Equal("", Invariance.Difference(off.Result, on.Result));
                Assert.True(on.Counts["l2_cross_steps"] < off.Counts["l2_cross_steps"],
                    $"{op}: expected fewer cross steps ({on.Counts["l2_cross_steps"]} vs {off.Counts["l2_cross_steps"]})");
                Assert.True(on.Counts["l2_direct"] <= off.Counts["l2_direct"],
                    $"{op}: expected no extra direct rays ({on.Counts["l2_direct"]} vs {off.Counts["l2_direct"]})");
                Assert.True(on.Counts["winding_plane_sides"] <= off.Counts["winding_plane_sides"],
                    $"{op}: expected <= plane sides ({on.Counts["winding_plane_sides"]} vs {off.Counts["winding_plane_sides"]})");

                ExactMeshBoolean verified = NewOp(a, b, op, surfaceCarry: true);
                verified.VerifyTracedOpenWinding = true;
                Assert.True(verified.Compute(), $"{op} verified: {verified.Error}");
                Assert.Equal(0L, verified.TracedMismatches);
                Assert.Equal("", Invariance.Difference(off.Result, verified.Result));
            }
        }

        static DMesh3 MobiusStrip(int nu, int nv, double radius, double halfWidth)
        {
            var m = new DMesh3();
            var vid = new int[nu + 1, nv + 1];
            for (int i = 0; i <= nu; ++i) {
                bool seam = (i == nu);
                double u = seam ? 0.0 : 2.0 * Math.PI * i / nu;
                double cu = Math.Cos(u), su = Math.Sin(u);
                double ch = Math.Cos(0.5 * u), sh = Math.Sin(0.5 * u);
                for (int j = 0; j <= nv; ++j) {
                    // Duplicate seam vertex positions at i == nu in reversed v order so DMesh3 accepts the
                    // same-direction seam triangles; ExactMeshArrangement welds them into one shared edge.
                    int jEff = seam ? (nv - j) : j;
                    double v = halfWidth * (2.0 * jEff / nv - 1.0);
                    double r = radius + v * ch;
                    vid[i, j] = m.AppendVertex(new Vector3d(r * cu, r * su, v * sh));
                }
            }
            for (int i = 0; i < nu; ++i) {
                for (int j = 0; j < nv; ++j) {
                    int v00 = vid[i, j];
                    int v01 = vid[i, j + 1];
                    int v10 = vid[i + 1, j];
                    int v11 = vid[i + 1, j + 1];
                    Assert.True(m.AppendTriangle(v00, v10, v11) >= 0);
                    Assert.True(m.AppendTriangle(v00, v11, v01) >= 0);
                }
            }
            return m;
        }

        [Fact]
        public void LemmaGuards_OrientationFlip_NonManifoldEdge_CoplanarStack_AndCulled()
        {
            // 1. Condition 5 (opposite half-edge direction): a wide non-orientable Mobius strip (nv = 10 so
            // interior seam triangles stay well away from the boundary rim, keeping G finite and rem > sStep)
            // cannot be oriented consistently even by AreaMajority, so its seam edge has two adjacent pieces
            // with the SAME directed half-edge orientation and opposite outward normals (w_mobius^+ jumps by 1).
            // Surface carry MUST NOT cross that seam edge.
            DMesh3 mobius = MobiusStrip(24, 10, radius: 4.0, halfWidth: 1.5);
            DMesh3 b = OpenBox(new Vector3d(2.0, -1.5, -1.5), new Vector3d(6.0, 1.5, 1.5), 4, openTop: true);

            ExactMeshBoolean onFlip = NewOp(mobius, b, Ops.Union, surfaceCarry: true);
            onFlip.VerifyTracedOpenWinding = true;
            Assert.True(onFlip.Compute(), onFlip.Error);
            Assert.Equal(0L, onFlip.TracedMismatches);
            Assert.True(onFlip.TracedSurfaceCarried > 0);

            ExactMeshBoolean offFlip = NewOp(mobius, b, Ops.Union, surfaceCarry: false);
            Assert.True(offFlip.Compute(), offFlip.Error);
            Assert.Equal("", Invariance.Difference(offFlip.Result, onFlip.Result));

            // 1b. Direct Condition 5 killer (topological): a 6-quad (12-triangle) non-orientable Mobius strip has
            // 11 spanning-tree edges in BFS from piece 0 (which touches the same-direction seam even after AreaMajority)
            // plus a single distant triangle B (0 interior edges, finite tiny G_B at A). With dirA != dirB, the
            // seam edge from piece 0 cannot be marked safe so fewer than (T - 1) edges are surface-carried; without
            // dirA != dirB, all (T - 1) spanning-tree edges are surface-carried for mesh B.
            DMesh3 mobiusSeam = MobiusStrip(6, 1, radius: 4.0, halfWidth: 0.8);
            var farTriB = new DMesh3();
            int f0 = farTriB.AppendVertex(new Vector3d(-1, -1, -20));
            int f1 = farTriB.AppendVertex(new Vector3d(2, -1, -20));
            int f2 = farTriB.AppendVertex(new Vector3d(0.5, 2, -20));
            farTriB.AppendTriangle(f0, f1, f2);
            ExactMeshBoolean onSameDir = NewOp(mobiusSeam, farTriB, Ops.Union, surfaceCarry: true);
            onSameDir.VerifyTracedOpenWinding = true;
            Assert.True(onSameDir.Compute(), onSameDir.Error);
            Assert.True(onSameDir.TracedSurfaceCarried > 0 && onSameDir.TracedSurfaceCarried < mobiusSeam.TriangleCount - 1,
                $"expected 0 < carried < {mobiusSeam.TriangleCount - 1}, got {onSameDir.TracedSurfaceCarried}");
            Assert.Equal(0L, onSameDir.TracedMismatches);

            // 2. Condition 1 (global valence 2, g1 - g0 == 2): open box A ([0, 10]^3, open top z = 10, EdgeVertices = 5)
            // and open box B ([5, 10] x [0, 10] x [-5, 5], open bottom z = -5, EdgeVertices = 5) share the exact
            // untouched input edges along x = 5, z = 0 (g1 - g0 == 4 across the two meshes, s1 - s0 == 2 for A,
            // no coplanar stack, both rims 5-10 units away so G is small, and w_B^+ jumps from 0 to 1 across x = 5).
            DMesh3 boxTouchA = OpenBox(new Vector3d(0, 0, 0), new Vector3d(10, 10, 10), 5, openTop: true);
            DMesh3 boxTouchB = OpenBox(new Vector3d(5, 0, -5), new Vector3d(10, 10, 5), 5, openTop: false);
            ExactMeshBoolean onTouch = NewOp(boxTouchA, boxTouchB, Ops.Union, surfaceCarry: true);
            onTouch.VerifyTracedOpenWinding = true;
            Assert.True(onTouch.Compute(), onTouch.Error);
            Assert.Equal(0L, onTouch.TracedMismatches);
            Assert.True(onTouch.TracedSurfaceCarried > 0);

            ExactMeshBoolean offTouch = NewOp(boxTouchA, boxTouchB, Ops.Union, surfaceCarry: false);
            Assert.True(offTouch.Compute(), offTouch.Error);
            Assert.Equal("", Invariance.Difference(offTouch.Result, onTouch.Result));

            // 2b. Direct non-manifold 3-fin edge within one mesh (s1 - s0 == 3 with !ConstraintEdges):
            // three triangles of mesh A welded along one shared edge (0,0,0)-(1,0,0) via duplicate vertex positions,
            // against distant single-triangle mesh B (0 interior edges, finite tiny G_B at A). Because s1 - s0 == 3,
            // no edge may be marked safe (TracedSurfaceCarried == 0).
            var threeFinA = new DMesh3();
            int t0a = threeFinA.AppendVertex(new Vector3d(0, 0, 0));
            int t0b = threeFinA.AppendVertex(new Vector3d(1, 0, 0));
            int t0c = threeFinA.AppendVertex(new Vector3d(0.5, 1, 0));
            threeFinA.AppendTriangle(t0a, t0b, t0c);
            int t1a = threeFinA.AppendVertex(new Vector3d(0, 0, 0));
            int t1b = threeFinA.AppendVertex(new Vector3d(1, 0, 0));
            int t1c = threeFinA.AppendVertex(new Vector3d(0.5, -1, 0));
            threeFinA.AppendTriangle(t1b, t1a, t1c);
            int t2a = threeFinA.AppendVertex(new Vector3d(0, 0, 0));
            int t2b = threeFinA.AppendVertex(new Vector3d(1, 0, 0));
            int t2c = threeFinA.AppendVertex(new Vector3d(0.5, 0, 1));
            threeFinA.AppendTriangle(t2a, t2b, t2c);
            ExactMeshBoolean onThreeFin = NewOp(threeFinA, farTriB, Ops.Union, surfaceCarry: true);
            onThreeFin.VerifyTracedOpenWinding = true;
            Assert.True(onThreeFin.Compute(), onThreeFin.Error);
            Assert.Equal(0L, onThreeFin.TracedSurfaceCarried);
            Assert.Equal(0L, onThreeFin.TracedMismatches);

            // 3. Condition 4 (stack == null): two identical coarse open boxes cut in the interior of their bottom
            // face by two identical cutter triangles so the bottom face splits into multiple pieces sharing
            // non-constraint interior edges with same_stack(stack[a], stack[bb]) == true and stack[a] != null.
            // Every piece across all 4 meshes has a non-null stack, so zero edges may be marked safe.
            DMesh3 copBox = OpenBox(new Vector3d(0, 0, 0), new Vector3d(10, 10, 10), 2, openTop: true);
            var cutterC = new DMesh3();
            int c0 = cutterC.AppendVertex(new Vector3d(3, 3, -1));
            int c1 = cutterC.AppendVertex(new Vector3d(7, 3, -1));
            int c2 = cutterC.AppendVertex(new Vector3d(5, 7, 1));
            cutterC.AppendTriangle(c0, c1, c2);
            var onStackCut = new ExactMeshBoolean(new[] { new DMesh3(copBox), new DMesh3(copBox), new DMesh3(cutterC), new DMesh3(cutterC) }, Ops.Union) {
                AllowOpenMeshes = true,
                AntipodalMaxBoundarySegments = 20000,
                PerPatchOpenWinding = true,
                TracedOpenWinding = true,
                TracedAcrossEdges = true,
                TracedSurfaceCarry = true,
                VerifyTracedOpenWinding = true
            };
            Assert.True(onStackCut.Compute(), onStackCut.Error);
            Assert.Equal(0L, onStackCut.TracedSurfaceCarried);
            Assert.Equal(0L, onStackCut.TracedMismatches);

            // 3b. Condition 3/4 mismatch (M3b killer: stack mismatch on a flat non-constraint seam):
            // 2-triangle flat square flatA sharing interior diagonal e = (0,0,0)-(1,1,0) with opposite half-edge
            // directions, plus copyOneB consisting of an exact coplanar copy of one triangle of flatA, plus distant
            // open triangle farTriB (0 interior edges, tiny finite G at flatA). In ExactMeshArrangement,
            // meets_only_at_shared leaves e out of ConstraintEdges, so at e: s1 - s0 == 2 for flatA, dirA != dirB,
            // stack[a] == null, stack[bb] != null, same_stack == false. Marking e safe despite the stack mismatch
            // (M3b) would carry farTriB's winding across e (TracedSurfaceCarried >= 1); valid code carries 0.
            var flatA = new DMesh3();
            int fa0 = flatA.AppendVertex(new Vector3d(0, 0, 0));
            int fa1 = flatA.AppendVertex(new Vector3d(1, 0, 0));
            int fa2 = flatA.AppendVertex(new Vector3d(1, 1, 0));
            int fa3 = flatA.AppendVertex(new Vector3d(0, 1, 0));
            flatA.AppendTriangle(fa0, fa1, fa2);
            flatA.AppendTriangle(fa0, fa2, fa3);
            var copyOneB = new DMesh3();
            int cb0 = copyOneB.AppendVertex(new Vector3d(0, 0, 0));
            int cb1 = copyOneB.AppendVertex(new Vector3d(1, 1, 0));
            int cb2 = copyOneB.AppendVertex(new Vector3d(0, 1, 0));
            copyOneB.AppendTriangle(cb0, cb1, cb2);
            var onStackMismatch = new ExactMeshBoolean(new[] { new DMesh3(flatA), new DMesh3(copyOneB), new DMesh3(farTriB) }, Ops.Union) {
                AllowOpenMeshes = true,
                AntipodalMaxBoundarySegments = 20000,
                PerPatchOpenWinding = true,
                TracedOpenWinding = true,
                TracedAcrossEdges = true,
                TracedSurfaceCarry = true,
                VerifyTracedOpenWinding = true
            };
            Assert.True(onStackMismatch.Compute(), onStackMismatch.Error);
            Assert.Equal(0L, onStackMismatch.TracedSurfaceCarried);
            Assert.Equal(0L, onStackMismatch.TracedMismatches);

            var offStackMismatch = new ExactMeshBoolean(new[] { new DMesh3(flatA), new DMesh3(copyOneB), new DMesh3(farTriB) }, Ops.Union) {
                AllowOpenMeshes = true,
                AntipodalMaxBoundarySegments = 20000,
                PerPatchOpenWinding = true,
                TracedOpenWinding = true,
                TracedAcrossEdges = true,
                TracedSurfaceCarry = false
            };
            Assert.True(offStackMismatch.Compute(), offStackMismatch.Error);
            Assert.Equal("", Invariance.Difference(offStackMismatch.Result, onStackMismatch.Result));

            DMesh3 copA = OpenBox(new Vector3d(0, 0, 0), new Vector3d(1, 1, 1), 5, openTop: true);

            DMesh3 copB = OpenBox(new Vector3d(0.3, 0.3, 0), new Vector3d(1.0, 1.3, 0.8), 5, openTop: true);
            ExactMeshBoolean onCop = NewOp(copA, copB, Ops.Union, surfaceCarry: true);
            onCop.VerifyTracedOpenWinding = true;
            Assert.True(onCop.Compute(), onCop.Error);
            AssertValidOpenResult(onCop, "coplanar on");
            Assert.Equal(0L, onCop.TracedMismatches);
            Assert.True(onCop.TracedSurfaceCarried > 0);

            ExactMeshBoolean offCop = NewOp(copA, copB, Ops.Union, surfaceCarry: false);
            Assert.True(offCop.Compute(), offCop.Error);
            Assert.Equal("", Invariance.Difference(offCop.Result, onCop.Result));

            // 4. Condition 6 (arr.CulledCount == 0): closed MeshA minus open MeshB with triangles outside MeshA
            // so CullOutsideA culls triangles of MeshB -> safeSurfaceEdges disabled (TracedSurfaceCarried == 0).
            DMesh3 closedA = ClosedBox(new Vector3d(0, 0, 0), new Vector3d(1, 1, 1), 4);
            DMesh3 farOpenB = OpenBox(new Vector3d(0.5, 0.5, 0.5), new Vector3d(3.0, 3.0, 3.0), 6, openTop: true);
            ExactMeshBoolean onCulled = NewOp(closedA, farOpenB, Ops.Difference, surfaceCarry: true);
            onCulled.VerifyTracedOpenWinding = true;
            Assert.True(onCulled.Compute(), onCulled.Error);
            AssertValidOpenResult(onCulled, "culled difference");
            Assert.True(onCulled.Counts["t3a_culled"] > 0, "expected culled triangles to exercise Condition 6");
            Assert.Equal(0L, onCulled.TracedSurfaceCarried);
            Assert.Equal(0L, onCulled.TracedMismatches);

            ExactMeshBoolean offCulled = NewOp(closedA, farOpenB, Ops.Difference, surfaceCarry: false);
            Assert.True(offCulled.Compute(), offCulled.Error);
            Assert.Equal("", Invariance.Difference(offCulled.Result, onCulled.Result));

            // 5. Boundary segment-count guard (SurfaceCarryMaxBoundarySegments): default is 20000 (Class 6 pin),
            // surface carry runs per open mesh j when segments.Length / 2 <= cap, and is disabled when > cap.
            DMesh3 capSmall = OpenBox(new Vector3d(0, 0, 0), new Vector3d(1, 1, 1), 4, openTop: true);
            DMesh3 capLarge = OpenBox(new Vector3d(0.35, 0.3, 0.25), new Vector3d(1.35, 1.3, 1.25), 7, openTop: false);
            Assert.Equal(20000, new ExactMeshBoolean(new DMesh3(capSmall), new DMesh3(capLarge), Ops.Union).SurfaceCarryMaxBoundarySegments);

            ExactMeshBoolean capRef = NewOp(capSmall, capLarge, Ops.Union, surfaceCarry: false);
            Assert.True(capRef.Compute(), capRef.Error);
            int smallSegs = capRef.OpenBoundarySegments[0], largeSegs = capRef.OpenBoundarySegments[1];
            Assert.True(smallSegs > 0 && smallSegs < largeSegs, $"expected 0 < smallSegs < largeSegs, got {smallSegs} vs {largeSegs}");

            ExactMeshBoolean bothEnabled = NewOp(capSmall, capLarge, Ops.Union, surfaceCarry: true);
            bothEnabled.SurfaceCarryMaxBoundarySegments = largeSegs;
            Assert.True(bothEnabled.Compute(), bothEnabled.Error);
            Assert.True(bothEnabled.TracedSurfaceCarried > 0, $"expected carries at exact large cap {largeSegs}");
            Assert.Equal("", Invariance.Difference(capRef.Result, bothEnabled.Result));

            ExactMeshBoolean bothDisabled = NewOp(capSmall, capLarge, Ops.Union, surfaceCarry: true);
            bothDisabled.SurfaceCarryMaxBoundarySegments = smallSegs - 1;
            Assert.True(bothDisabled.Compute(), bothDisabled.Error);
            Assert.Equal(0L, bothDisabled.TracedSurfaceCarried);
            Assert.Equal(0L, bothDisabled.TracedSurfaceReplayed);
            Assert.Equal("", Invariance.Difference(capRef.Result, bothDisabled.Result));

            // Mixed per-mesh useSurfaceJ transitions in both orders (true -> false and false -> true).
            // Per-mesh carry counts assert > 0 for the small mesh and 0 for the large mesh (kills G_wrongmesh).
            foreach (bool smallFirst in new[] { true, false }) {
                DMesh3 firstMesh = smallFirst ? capSmall : capLarge;
                DMesh3 secondMesh = smallFirst ? capLarge : capSmall;
                int smallIdx = smallFirst ? 0 : 1, largeIdx = smallFirst ? 1 : 0;
                ExactMeshBoolean mixed = NewOp(firstMesh, secondMesh, Ops.Union, surfaceCarry: true);
                mixed.SurfaceCarryMaxBoundarySegments = smallSegs;
                mixed.VerifyTracedOpenWinding = true;
                Assert.True(mixed.Compute(), $"mixed smallFirst={smallFirst}: {mixed.Error}");
                Assert.Equal(0L, mixed.TracedMismatches);
                Assert.NotNull(mixed.TracedSurfaceCarriedPerMesh);
                Assert.True(mixed.TracedSurfaceCarriedPerMesh[smallIdx] > 0,
                    $"mixed smallFirst={smallFirst}: expected small mesh carries > 0, got {mixed.TracedSurfaceCarriedPerMesh[smallIdx]}");
                Assert.Equal(0L, mixed.TracedSurfaceCarriedPerMesh[largeIdx]);
                Assert.Equal(mixed.TracedSurfaceCarried, mixed.TracedSurfaceCarriedPerMesh[smallIdx]);
                Assert.True(mixed.TracedSurfaceCarried > 0 && mixed.TracedSurfaceCarried < bothEnabled.TracedSurfaceCarried,
                    $"mixed smallFirst={smallFirst}: expected 0 < {mixed.TracedSurfaceCarried} < {bothEnabled.TracedSurfaceCarried}");

                ExactMeshBoolean mixedRef = NewOp(firstMesh, secondMesh, Ops.Union, surfaceCarry: false);
                Assert.True(mixedRef.Compute(), $"mixedRef smallFirst={smallFirst}: {mixedRef.Error}");
                Assert.Null(mixedRef.TracedSurfaceCarriedPerMesh);
                Assert.Equal("", Invariance.Difference(mixedRef.Result, mixed.Result));
            }
        }

        [Fact]
        public void BentDihedralFold_StraightChordCrossesOtherMesh_SurfacePathMatchesReference()
        {
            // Open V-fold mesh A whose two wings meet at a sharp dihedral angle (~20 deg) along y-axis;
            // open box B protrudes between the two wings WITHOUT touching the crease edge, so the straight
            // centroid-to-centroid chord across the crease intersects B while the surface path stays outside B.
            var foldA = new DMesh3();
            int nx = 4, ny = 5;
            var gridL = new int[nx + 1, ny + 1];
            var gridR = new int[nx + 1, ny + 1];
            for (int iy = 0; iy <= ny; ++iy) {
                double y = (double)iy / ny;
                int vCrease = foldA.AppendVertex(new Vector3d(0, y, 0));
                gridL[0, iy] = vCrease;
                gridR[0, iy] = vCrease;
                for (int ix = 1; ix <= nx; ++ix) {
                    double t = (double)ix / nx;
                    gridL[ix, iy] = foldA.AppendVertex(new Vector3d(-0.18 * t, y, t));
                    gridR[ix, iy] = foldA.AppendVertex(new Vector3d(0.18 * t, y, t));
                }
            }
            for (int iy = 0; iy < ny; ++iy) {
                for (int ix = 0; ix < nx; ++ix) {
                    // Consistent orientation across crease: crease edge (0, iy) -> (0, iy+1) on right, reversed on left
                    foldA.AppendTriangle(gridR[ix, iy], gridR[ix + 1, iy], gridR[ix + 1, iy + 1]);
                    foldA.AppendTriangle(gridR[ix, iy], gridR[ix + 1, iy + 1], gridR[ix, iy + 1]);
                    foldA.AppendTriangle(gridL[ix, iy], gridL[ix, iy + 1], gridL[ix + 1, iy + 1]);
                    foldA.AppendTriangle(gridL[ix, iy], gridL[ix + 1, iy + 1], gridL[ix + 1, iy]);
                }
            }
            // Open box B sits inside the V-gap at z in [0.15, 0.9] (clear of crease z = 0) and also cuts the wings
            DMesh3 boxB = OpenBox(new Vector3d(-0.08, 0.15, 0.15), new Vector3d(0.08, 0.85, 0.95), 4, openTop: true);

            ExactMeshBoolean on = NewOp(foldA, boxB, Ops.Union, surfaceCarry: true);
            on.VerifyTracedOpenWinding = true;
            Assert.True(on.Compute(), on.Error);
            AssertValidOpenResult(on, "bent dihedral fold");
            Assert.Equal(0L, on.TracedMismatches);
            Assert.True(on.TracedSurfaceCarried > 0);

            ExactMeshBoolean off = NewOp(foldA, boxB, Ops.Union, surfaceCarry: false);
            Assert.True(off.Compute(), off.Error);
            Assert.Equal("", Invariance.Difference(off.Result, on.Result));
        }

        [Fact]
        public void Determinism_Reuse_SerialEqualsParallel_AndSimilarityInvariance()
        {
            DMesh3 a = OpenBox(new Vector3d(0, 0, 0), new Vector3d(1, 1, 1), 5, openTop: true);
            DMesh3 b = OpenBox(new Vector3d(0.35, 0.25, 0.2), new Vector3d(1.35, 1.25, 1.2), 5, openTop: false);

            // 1. Reuse on the same instance (Compute twice + toggle off on third call)
            ExactMeshBoolean op = NewOp(a, b, Ops.Union, surfaceCarry: true);
            Assert.True(op.Compute(), op.Error);
            AssertValidOpenResult(op, "first Compute");
            DMesh3 first = new DMesh3(op.Result);
            long carried1 = op.TracedSurfaceCarried;
            long replayed1 = op.TracedSurfaceReplayed;
            Assert.True(carried1 > 0);

            Assert.True(op.Compute(), op.Error);
            Assert.Equal("", Invariance.Difference(first, op.Result));
            Assert.Equal(carried1, op.TracedSurfaceCarried);
            Assert.Equal(replayed1, op.TracedSurfaceReplayed);

            op.TracedSurfaceCarry = false;
            Assert.True(op.Compute(), op.Error);
            Assert.Equal("", Invariance.Difference(first, op.Result));
            Assert.Equal(0L, op.TracedSurfaceCarried);
            Assert.Equal(0L, op.TracedSurfaceReplayed);
            Assert.Null(op.TracedSurfaceCarriedPerMesh);

            // 2. Serial == Parallel (bit-identical mesh AND counters)
            ExactMeshBoolean serial = NewOp(a, b, Ops.Union, surfaceCarry: true);
            bool prevSerial = gParallel.SerialOnThisThread;
            gParallel.SerialOnThisThread = true;
            try {
                Assert.True(serial.Compute(), serial.Error);
            } finally {
                gParallel.SerialOnThisThread = prevSerial;
            }
            Assert.Equal("", Invariance.Difference(first, serial.Result));
            Assert.Equal(carried1, serial.TracedSurfaceCarried);
            Assert.Equal(replayed1, serial.TracedSurfaceReplayed);
            Assert.Equal(op.Counts["l2_direct"], serial.Counts["l2_direct"]);

            // 3. Similarity invariance (2^k exact transforms bit-identical; non-exact transforms valid and matching off)
            foreach (Similarity sim in Similarity.All()) {
                DMesh3 ta = Invariance.Transformed(a, sim);
                DMesh3 tb = Invariance.Transformed(b, sim);
                ExactMeshBoolean r = NewOp(ta, tb, Ops.Union, surfaceCarry: true);
                Assert.True(r.Compute(), $"{sim.Name}: {r.Error}");
                AssertValidOpenResult(r, sim.Name);
                Assert.True(r.TracedSurfaceCarried > 0, $"{sim.Name}: expected surface carries > 0");
                if (sim.IsExact) {
                    DMesh3 back = Invariance.MappedBack(r.Result, sim);
                    Assert.Equal("", Invariance.Difference(first, back));
                } else {
                    ExactMeshBoolean rOff = NewOp(ta, tb, Ops.Union, surfaceCarry: false);
                    Assert.True(rOff.Compute(), $"{sim.Name} off: {rOff.Error}");
                    Assert.Equal("", Invariance.Difference(rOff.Result, r.Result));
                }
            }
        }

        [Fact]
        public void Cancellation_PreAndInFlight_LeavesCountersZero_AndReuseRecovers()
        {
            DMesh3 a = OpenBox(new Vector3d(0, 0, 0), new Vector3d(1, 1, 1), 5, openTop: true);
            DMesh3 b = OpenBox(new Vector3d(0.35, 0.25, 0.2), new Vector3d(1.35, 1.25, 1.2), 5, openTop: false);

            // 1. Pre-cancelled
            var cts = new CancellationTokenSource();
            cts.Cancel();
            ExactMeshBoolean op = NewOp(a, b, Ops.Union, surfaceCarry: true);
            op.Cancellation = cts.Token;
            Assert.False(op.Compute());
            Assert.Equal(ExactMeshBoolean.BooleanStatus.Cancelled, op.Status);
            Assert.Equal(0L, op.TracedSurfaceCarried);
            Assert.Equal(0L, op.TracedSurfaceReplayed);
            Assert.Null(op.TracedSurfaceCarriedPerMesh);

            // Reuse after pre-cancellation must recover cleanly
            op.Cancellation = CancellationToken.None;
            Assert.True(op.Compute(), op.Error);
            AssertValidOpenResult(op, "post-cancel reuse");
            Assert.True(op.TracedSurfaceCarried > 0);

            ExactMeshBoolean fresh = NewOp(a, b, Ops.Union, surfaceCarry: false);
            Assert.True(fresh.Compute(), fresh.Error);
            Assert.Equal("", Invariance.Difference(fresh.Result, op.Result));

            // 2. Mid-compute cancellation triggered after Patches > 0 (classification.firsts) using sub-ms
            // Stopwatch + SpinWait (same pattern as ExactBooleanCoverageRound2Tests): every attempt must either
            // cancel cleanly with Result == null and TracedSurfaceCarried == TracedSurfaceReplayed == 0 (and
            // recover identically on reuse), or complete with the exact reference result and counters.
            DMesh3 aDense = OpenBox(new Vector3d(0, 0, 0), new Vector3d(1, 1, 1), 16, openTop: true);
            DMesh3 bDense = OpenBox(new Vector3d(0.35, 0.25, 0.2), new Vector3d(1.35, 1.25, 1.2), 16, openTop: false);
            ExactMeshBoolean probe = NewOp(aDense, bDense, Ops.Union, surfaceCarry: true);
            Assert.True(probe.Compute(), probe.Error);
            Assert.True(probe.TracedSurfaceCarried > 0);

            int cancelledCount = 0;
            foreach (int delayMs in new[] { 0, 2, 5, 10, 20, 40 }) {
                using (var flightCts = new CancellationTokenSource()) {
                    ExactMeshBoolean inFlight = NewOp(aDense, bDense, Ops.Union, surfaceCarry: true);
                    inFlight.Cancellation = flightCts.Token;
                    int stop = 0;
                    TimeSpan delay = TimeSpan.FromMilliseconds(delayMs);
                    var watcher = new Thread(() => {
                        while (Volatile.Read(ref stop) == 0) {
                            if (inFlight.Patches > 0) {
                                var sw = Stopwatch.StartNew();
                                while (sw.Elapsed < delay && Volatile.Read(ref stop) == 0)
                                    Thread.SpinWait(20);
                                flightCts.Cancel();
                                return;
                            }
                            Thread.SpinWait(20);
                        }
                    }) { IsBackground = true };
                    watcher.Start();
                    bool ok = inFlight.Compute();
                    Volatile.Write(ref stop, 1);
                    watcher.Join();

                    if (ok == false) {
                        cancelledCount++;
                        Assert.Equal(ExactMeshBoolean.BooleanStatus.Cancelled, inFlight.Status);
                        Assert.Null(inFlight.Result);
                        Assert.Equal(0L, inFlight.TracedSurfaceCarried);
                        Assert.Equal(0L, inFlight.TracedSurfaceReplayed);
                        Assert.Null(inFlight.TracedSurfaceCarriedPerMesh);
                        // Reuse after mid-compute cancellation must recover cleanly with identical result & counters
                        inFlight.Cancellation = CancellationToken.None;
                        Assert.True(inFlight.Compute(), inFlight.Error);
                        AssertValidOpenResult(inFlight, $"post-in-flight-cancel reuse ({delayMs} ms)");
                    } else {
                        Assert.Equal(ExactMeshBoolean.BooleanStatus.Success, inFlight.Status);
                    }
                    Assert.Equal("", Invariance.Difference(probe.Result, inFlight.Result));
                    Assert.Equal(probe.TracedSurfaceCarried, inFlight.TracedSurfaceCarried);
                    Assert.Equal(probe.TracedSurfaceReplayed, inFlight.TracedSurfaceReplayed);
                }
            }
            Assert.True(cancelledCount > 0, "expected at least one mid-compute cancellation after Patches > 0");
        }
    }
}
