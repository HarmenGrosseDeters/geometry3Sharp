// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Direct tests of <see cref="DeformerCrossingChecker"/> covering early work-limit abort + immediate fallback
    /// on tilted long-triangle tubes, hub-vertex fallback, and multi-pose sequences (below and above the parallel
    /// box-fill threshold of 8,192 triangles) against <see cref="MeshRepairMetrics.HasSelfIntersections(DMesh3)"/>.
    /// </summary>
    public class DeformerCrossingCheckerTests
    {
        static DMesh3 MakeTiltedOpenTube(int targetTris, bool addCrossing)
        {
            int segs = Math.Max(8, targetTris / 2);
            double L = 100.0, r = 1.0;
            var m = new DMesh3();
            var axis = new Vector3d(0.577, 0.577, 0.577).Normalized;
            var u = new Vector3d(1, -1, 0).Normalized;
            var v = axis.Cross(u).Normalized;
            var ring0 = new int[segs];
            var ring1 = new int[segs];
            for (int i = 0; i < segs; i++) {
                double th = 2.0 * Math.PI * i / segs;
                Vector3d rad = r * (Math.Cos(th) * u + Math.Sin(th) * v);
                ring0[i] = m.AppendVertex(rad);
                ring1[i] = m.AppendVertex(rad + L * axis);
            }
            for (int i = 0; i < segs; i++) {
                int j = (i + 1) % segs;
                m.AppendTriangle(ring0[i], ring0[j], ring1[j]);
                m.AppendTriangle(ring0[i], ring1[j], ring1[i]);
            }
            if (addCrossing) {
                int a = m.AppendVertex(-2 * u + 0.5 * L * axis);
                int b = m.AppendVertex(2 * u + 0.5 * L * axis);
                int c = m.AppendVertex(2 * v + 0.55 * L * axis);
                m.AppendTriangle(a, b, c);
            }
            return m;
        }

        [Theory]
        [InlineData(8000, false)]
        [InlineData(8000, true)]
        [InlineData(32000, false)]
        public void TiltedOpenTube_AbortsSlowJoinAndFallsBackInSameCall(int targetTris, bool crossing)
        {
            DMesh3 tube = MakeTiltedOpenTube(targetTris, crossing);
            // Slightly move one vertex so CheckCore runs the plain tree join instead of the unmoved fast return.
            DMesh3 deformed = new DMesh3(tube, true);
            deformed.SetVertex(0, deformed.GetVertex(0) + new Vector3d(1e-6, 0, 0));
            bool expected = MeshRepairMetrics.HasSelfIntersections(deformed);
            Assert.Equal(crossing, expected);

            var checker = new DeformerCrossingChecker(tube);
            Assert.False(checker.UsingFallback);

            var verdict = checker.Check(deformed);
            Assert.Equal(crossing ? DeformerCrossingChecker.Verdict.InputIntersects : DeformerCrossingChecker.Verdict.Clean, verdict);
            Assert.True(checker.UsingFallback);
            // Work count (not wall-clock time): must stop shortly after WorkLimitFactor * n rather than running quadratic join.
            long workLimit = Math.Max(4096L, DeformerCrossingChecker.WorkLimitFactor * tube.TriangleCount);
            Assert.True(checker.LastJoinWork <= 2 * workLimit,
                $"LastJoinWork={checker.LastJoinWork} exceeded 2 * workLimit={2 * workLimit} on {tube.TriangleCount} tris");
        }

        [Fact]
        public void HubVertex_UsesFallbackImmediately()
        {
            int spokes = MeshRepairMetrics.HubDegree + 4;
            var m = new DMesh3();
            int hub = m.AppendVertex(Vector3d.Zero);
            var ring = new int[spokes];
            for (int i = 0; i < spokes; i++) {
                double th = 2.0 * Math.PI * i / spokes;
                ring[i] = m.AppendVertex(new Vector3d(Math.Cos(th), Math.Sin(th), 0));
            }
            for (int i = 0; i < spokes; i++)
                m.AppendTriangle(hub, ring[i], ring[(i + 1) % spokes]);

            var checker = new DeformerCrossingChecker(m);
            Assert.True(checker.UsingFallback);
            Assert.Equal(DeformerCrossingChecker.Verdict.Clean, checker.Check(m));

            var crossed = new DMesh3(m, true);
            int a = ring[0];
            crossed.SetVertex(a, new Vector3d(0.0, 0.0, 0.0));
            // Create a genuine crossing by moving a non-adjacent triangle through the fan.
            var moved = new DMesh3(m, true);
            moved.SetVertex(ring[spokes / 2], new Vector3d(0.2, 0.1, 0.0));
            moved.SetVertex(ring[spokes / 2 + 1], new Vector3d(-0.2, -0.1, 0.2));
            bool expectedSi = MeshRepairMetrics.HasSelfIntersections(moved);
            var expectedVerdict = expectedSi ? DeformerCrossingChecker.Verdict.Intersects : DeformerCrossingChecker.Verdict.Clean;
            Assert.Equal(expectedVerdict, checker.Check(moved));
        }

        // Builds a clean mesh with a stationary grid (>= targetTris triangles), plus:
        // - two loose triangles (m1, m2) far away that can be moved to pierce each other (moved-moved pair),
        // - one loose triangle (ca, cb, cc) where cc appears ONLY as corner .c of that single triangle,
        //   positioned near a stationary target wall (wa, wb, wc) so moving ONLY cc pierces the wall,
        // - one loose triangle (da, db, dc) that can be collapsed onto a stationary triangle without piercing it.
        static DMesh3 BuildMultiPoseMesh(
            int targetTris,
            out int[] m1, out int[] m2,
            out int ca, out int cb, out int cc,
            out int da, out int db, out int dc,
            out Vector3d wallCenter,
            out Vector3d degenTarget)
        {
            // GridBox3Generator with EdgeVertices = k produces 12 * (k-1)^2 triangles.
            int k = Math.Max(4, (int)Math.Ceiling(Math.Sqrt(targetTris / 12.0)) + 1);
            DMesh3 m = new GridBox3Generator {
                Box = new Box3d(new Vector3d(0, 0, 0), new Vector3d(1, 1, 1)),
                EdgeVertices = k
            }.Generate().MakeDMesh();

            // Two isolated triangles for the (moved, moved) crossing pose (far from the box).
            m1 = new[] {
                m.AppendVertex(new Vector3d(20, 0, 0)),
                m.AppendVertex(new Vector3d(22, 0, 0)),
                m.AppendVertex(new Vector3d(21, 2, 0))
            };
            m.AppendTriangle(m1[0], m1[1], m1[2]);
            m2 = new[] {
                m.AppendVertex(new Vector3d(25, 0, 0)),
                m.AppendVertex(new Vector3d(27, 0, 0)),
                m.AppendVertex(new Vector3d(26, 2, 0))
            };
            m.AppendTriangle(m2[0], m2[1], m2[2]);

            // Stationary wall for corner-c-only test (far from box and moved pair).
            int wa = m.AppendVertex(new Vector3d(40, 0, -2));
            int wb = m.AppendVertex(new Vector3d(40, 4, -2));
            int wc = m.AppendVertex(new Vector3d(40, 2, 4));
            m.AppendTriangle(wa, wb, wc);
            wallCenter = new Vector3d(40, 2, 0.2);

            // Triangle whose vertex cc appears ONLY in slot .c of this one triangle.
            ca = m.AppendVertex(new Vector3d(38, 1.5, 0));
            cb = m.AppendVertex(new Vector3d(38, 2.5, 0));
            cc = m.AppendVertex(new Vector3d(39, 2.0, 0.5));
            int cTid = m.AppendTriangle(ca, cb, cc);
            Index3i cTri = m.GetTriangle(cTid);
            Assert.Equal(cc, cTri.c);

            // Triangle to be collapsed to a degenerate segment sitting directly on a stationary triangle's face.
            int sa = m.AppendVertex(new Vector3d(60, 0, 0));
            int sb = m.AppendVertex(new Vector3d(64, 0, 0));
            int sc = m.AppendVertex(new Vector3d(62, 4, 0));
            m.AppendTriangle(sa, sb, sc);
            degenTarget = new Vector3d(62, 1, 0);

            da = m.AppendVertex(new Vector3d(60, 0, 3));
            db = m.AppendVertex(new Vector3d(62, 0, 3));
            dc = m.AppendVertex(new Vector3d(61, 2, 3));
            m.AppendTriangle(da, db, dc);

            return m;
        }

        [Theory]
        [InlineData(200)]   // serial box-fill path (< 8,192 triangles)
        [InlineData(9000)]  // parallel box-fill path (>= 8,192 triangles)
        public void SingleChecker_MultiPoseSequence_MatchesOracleAndKillsAllMutants(int targetTris)
        {
            DMesh3 rest = BuildMultiPoseMesh(
                targetTris, out int[] m1, out int[] m2,
                out int ca, out int cb, out int cc,
                out int da, out int db, out int dc,
                out Vector3d wallCenter, out Vector3d degenTarget);
            if (targetTris >= 8192) Assert.True(rest.TriangleCount >= 8192);
            else Assert.True(rest.TriangleCount < 8192);
            Assert.False(MeshRepairMetrics.HasSelfIntersections(rest));

            var checker = new DeformerCrossingChecker(rest);

            // Pose 1: crosses -> caches restState = Clean (activates moved-only shortcut on all subsequent poses).
            DMesh3 pose1 = new DMesh3(rest, true);
            pose1.SetVertex(m1[0], new Vector3d(21, -0.2, -1));
            pose1.SetVertex(m1[1], new Vector3d(21, 1.5, -1));
            pose1.SetVertex(m1[2], new Vector3d(21, 0.5, 2));
            pose1.SetVertex(m2[0], new Vector3d(20, 0.5, 0));
            pose1.SetVertex(m2[1], new Vector3d(22, 0.5, 0));
            pose1.SetVertex(m2[2], new Vector3d(21, 1.0, 1));
            Assert.True(MeshRepairMetrics.HasSelfIntersections(pose1));
            Assert.Equal(DeformerCrossingChecker.Verdict.Intersects, checker.Check(pose1));

            // Pose 2: moved part crosses itself (< 25% moved, stationary geometry untouched).
            DMesh3 pose2 = new DMesh3(rest, true);
            pose2.SetVertex(m1[0], new Vector3d(21, -0.1, -1));
            pose2.SetVertex(m1[1], new Vector3d(21, 1.4, -1));
            pose2.SetVertex(m1[2], new Vector3d(21, 0.6, 2));
            pose2.SetVertex(m2[0], new Vector3d(20, 0.4, 0));
            pose2.SetVertex(m2[1], new Vector3d(22, 0.4, 0));
            pose2.SetVertex(m2[2], new Vector3d(21, 0.9, 1));
            Assert.True(MeshRepairMetrics.HasSelfIntersections(pose2));
            Assert.Equal(DeformerCrossingChecker.Verdict.Intersects, checker.Check(pose2));

            // Pose 3: crosses ONLY through corner c (ca and cb remain at rest positions).
            DMesh3 pose3 = new DMesh3(rest, true);
            pose3.SetVertex(cc, wallCenter + new Vector3d(2.0, 0, 0));
            Assert.Equal(rest.GetVertex(ca), pose3.GetVertex(ca));
            Assert.Equal(rest.GetVertex(cb), pose3.GetVertex(cb));
            Assert.True(MeshRepairMetrics.HasSelfIntersections(pose3));
            Assert.Equal(DeformerCrossingChecker.Verdict.Intersects, checker.Check(pose3));

            // Pose 4: collapsed (degenerate) triangle sitting directly on a stationary face -> must stay Clean.
            DMesh3 pose4 = new DMesh3(rest, true);
            pose4.SetVertex(da, degenTarget);
            pose4.SetVertex(db, degenTarget + new Vector3d(1, 0, 0));
            pose4.SetVertex(dc, degenTarget + new Vector3d(0.5, 0, 0)); // collinear => degenerate
            Assert.False(MeshRepairMetrics.HasSelfIntersections(pose4));
            Assert.Equal(DeformerCrossingChecker.Verdict.Clean, checker.Check(pose4));

            // Pose 5: unmoved clean rest pose -> Clean.
            Assert.Equal(DeformerCrossingChecker.Verdict.Clean, checker.Check(rest));
            Assert.False(checker.UsingFallback);
        }

        [Fact]
        public void CrossingRestMesh_UnmovedPoseStillReportsInputIntersects()
        {
            DMesh3 rest = BuildMultiPoseMesh(
                200, out int[] m1, out int[] m2,
                out _, out _, out _, out _, out _, out _, out _, out _);
            // Make rest pose intersect via m1 & m2.
            rest.SetVertex(m1[0], new Vector3d(21, -0.2, -1));
            rest.SetVertex(m1[1], new Vector3d(21, 1.5, -1));
            rest.SetVertex(m1[2], new Vector3d(21, 0.5, 2));
            rest.SetVertex(m2[0], new Vector3d(20, 0.5, 0));
            rest.SetVertex(m2[1], new Vector3d(22, 0.5, 0));
            rest.SetVertex(m2[2], new Vector3d(21, 1.0, 1));
            Assert.True(MeshRepairMetrics.HasSelfIntersections(rest));

            var checker = new DeformerCrossingChecker(rest);

            // Pose 1: moved pose -> caches restState = InputIntersects.
            DMesh3 moved = new DMesh3(rest, true);
            moved.SetVertex(m1[0], new Vector3d(21, -0.3, -1));
            Assert.Equal(DeformerCrossingChecker.Verdict.InputIntersects, checker.Check(moved));

            // Pose 2: unmoved crossing rest pose -> must still report InputIntersects, never Clean.
            Assert.Equal(DeformerCrossingChecker.Verdict.InputIntersects, checker.Check(rest));
        }

        [Fact]
        public void DegenerateTriangleCheck_RejectsUnskippedZeroAreaTriangle()
        {
            // Direct regression guard for IsDegenerate skip on a single-call checker (before restState is cached):
            // a collapsed triangle lying directly on a clean triangle must report Clean, not Intersects.
            DMesh3 m = new DMesh3();
            int a = m.AppendVertex(new Vector3d(0, 0, 0));
            int b = m.AppendVertex(new Vector3d(4, 0, 0));
            int c = m.AppendVertex(new Vector3d(2, 4, 0));
            m.AppendTriangle(a, b, c);
            int d = m.AppendVertex(new Vector3d(1, 1, 2));
            int e = m.AppendVertex(new Vector3d(2, 1, 2));
            int f = m.AppendVertex(new Vector3d(3, 1, 2));
            m.AppendTriangle(d, e, f);

            var checker = new DeformerCrossingChecker(m);
            DMesh3 pose = new DMesh3(m, true);
            pose.SetVertex(d, new Vector3d(1, 1, 0));
            pose.SetVertex(e, new Vector3d(2, 1, 0));
            pose.SetVertex(f, new Vector3d(3, 1, 0));
            Assert.False(MeshRepairMetrics.HasSelfIntersections(pose));
            Assert.Equal(DeformerCrossingChecker.Verdict.Clean, checker.Check(pose));
        }

        // two boxes in one mesh, the second `apart` to the right of the first
        static DMesh3 TwoBoxes(double apart)
        {
            var mesh = new DMesh3();
            for (int k = 0; k < 2; ++k) {
                var box = new GridBox3Generator { Box = new Box3d(new Vector3d(k * apart, 0.1 * k, 0.2 * k), new Vector3d(0.5, 0.5, 0.5)), EdgeVertices = 6, NoSharedVertices = false };
                MeshEditor.Append(mesh, box.Generate().MakeDMesh());
            }
            return mesh;
        }

        static DMesh3 Moved(DMesh3 mesh, Func<int, bool> which, Vector3d by)
        {
            var result = new DMesh3(mesh);
            foreach (int v in mesh.VertexIndices())
                if (which(v))
                    result.SetVertex(v, mesh.GetVertex(v) + by);
            return result;
        }

        // the crossing of the input is gone in the first pose, so it is not known at the second call, which moves only one vertex elsewhere
        [Fact]
        public void LocalDragOnACrossingInput_AfterAPoseWithoutTheCrossing_StillReportsIt()
        {
            DMesh3 rest = TwoBoxes(0.8);
            int half = rest.MaxVertexID / 2;
            var checker = new DeformerCrossingChecker(rest);
            Assert.Equal(DeformerCrossingChecker.Verdict.Clean, checker.Check(Moved(rest, v => v >= half, new Vector3d(3, 0, 0))));
            Assert.Equal(DeformerCrossingChecker.Verdict.InputIntersects, checker.Check(Moved(rest, v => v == 0, new Vector3d(-0.01, -0.01, -0.01))));
        }

        // the boxes of the tree follow every pose: the crossing of the second pose is far from the first one
        [Fact]
        public void SecondPoseFarFromTheFirst_IsFound()
        {
            DMesh3 rest = TwoBoxes(5);
            int half = rest.MaxVertexID / 2;
            var checker = new DeformerCrossingChecker(rest);
            Assert.Equal(DeformerCrossingChecker.Verdict.Clean, checker.Check(Moved(rest, v => v >= half, new Vector3d(1, 0, 0))));
            Assert.Equal(DeformerCrossingChecker.Verdict.Intersects, checker.Check(Moved(rest, v => v >= half, new Vector3d(-4.2, 0, 0))));
            Assert.Equal(DeformerCrossingChecker.Verdict.Clean, checker.Check(Moved(rest, v => v >= half, new Vector3d(1, 0, 0))));
        }
    }
}
