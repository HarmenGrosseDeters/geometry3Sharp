using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// #2733: MeshRobustRepair.Apply() returns true only when ResultReason is "" and NotCleanReason(Mesh, CheckSelfIntersections) is "".
    /// Covers the Solidify fallback (WrapPartNotKept and WrapTooCoarse), the split PassThrough union check
    /// (open boundary + closed non-degenerate self-intersection), ExactResolve outside-range rounding guards,
    /// Similarity.All() + 2^k invariance, reuse, and serial/parallel determinism.
    /// Uses only symbols present on base so new-tests-on-base compiles and runs every test here.
    /// </summary>
    public class MeshRobustRepairCleanReturnTests : IClassFixture<MeshRobustRepairCleanReturnTests.IdentityReproFixture>
    {
        public sealed class IdentityReproFixture
        {
            public readonly MeshRobustRepair IdentityRepro;
            /// <summary> the result of Apply() of the shared run (asserted by the tests that read it, not here: an assertion in a fixture constructor reports as a fixture failure of every test of the class) </summary>
            public readonly bool IdentityApplied;
            public IdentityReproFixture()
            {
                IdentityRepro = ReproRepair(PlatesAndSphereScene());
                IdentityApplied = MeshRobustRepairTests.WithUnrepairedContour(() => IdentityRepro.Apply());
            }
        }

        readonly IdentityReproFixture fixture;
        public MeshRobustRepairCleanReturnTests(IdentityReproFixture fixture) { this.fixture = fixture; }

        static DMesh3 Sphere(double radius, Vector3d center, int subdivisions = 8)
        {
            var g = new Sphere3Generator_NormalizedCube { Radius = radius, EdgeVertices = subdivisions };
            g.Generate();
            DMesh3 m = g.MakeDMesh();
            MeshTransforms.Translate(m, center);
            return m;
        }

        static DMesh3 Box(Vector3d center, double halfExtent)
        {
            var g = new TrivialBox3Generator { Box = new Box3d(center, new Vector3d(halfExtent, halfExtent, halfExtent)), NoSharedVertices = false };
            g.Generate();
            return g.MakeDMesh();
        }

        // Procedural #2733 repro: ThinPlates(6) (self-intersecting solidify under WithUnrepairedContour) plus a separated sphere.
        // At SolidifyResolution=32 the sphere spans >16 coarse cells (so SolidifyTooCoarse does not fire), while WrapRelativeAlpha=6
        // makes alpha coarse enough that WrapPartNotKept rejects the wrap, forcing the unclean solidify return path.
        static DMesh3 PlatesAndSphereScene()
        {
            DMesh3 m = MeshRobustRepairTests.ThinPlates(6);
            MeshEditor.Append(m, Sphere(0.9, new Vector3d(3.2, 0, 0), 8));
            return m;
        }

        static MeshRobustRepair ReproRepair(DMesh3 input, int wrapThreads = 0)
        {
            return new MeshRobustRepair(input) { WrapInput = MeshRobustRepair.InputWraps.None,
                PassThroughCleanParts = false,
                ExactResolve = false,
                SolidifyResolution = 32,
                WrapRelativeAlpha = 6,
                WrapRelativeOffset = 60,
                WrapMaxThreads = wrapThreads,
                NoClusterRepair = true
            };
        }

        [Fact]
        public void UncleanSolidify_WrapPartNotKept_ReturnsFalse()
        {
            MeshRobustRepair r = ReproRepair(PlatesAndSphereScene());
            bool ok = MeshRobustRepairTests.WithUnrepairedContour(() => r.Apply());

            Assert.False(ok);
            Assert.Equal(MeshRobustRepair.ResultPaths.Solidify, r.ResultPath);
            Assert.True(r.UsedSolidify);
            Assert.False(r.UsedAlphaWrap);
            Assert.Equal(MeshRobustRepair.WrapPartNotKept, r.WrapReason);
            // SolidifyTooCoarse must NOT be the reason: only self-intersections makes this fail on master (#2733)
            Assert.Equal("self-intersections", r.SolidifyReason);
            Assert.Equal("self-intersections", r.ResultReason);
            Assert.Equal("self-intersections", MeshRobustRepair.NotCleanReason(r.Mesh, true));
            Assert.True(r.Mesh.IsClosed());
            Assert.True(r.Mesh.Vertices().All(v => v.IsFinite));
        }

        [Fact]
        public void UncleanSolidify_WrapTooCoarse_ReturnsFalse()
        {
            // ThinPlates(6) joined to a chain of 30 overlapping unit cubes: 42 connected components (<= 64) with
            // combined diagonal > 13 * largestComponentDiag (triggers WrapTooCoarse), while the overlapping boxes
            // form 1 separable AABB part so SolidifyTooCoarse does not fire (kills O4).
            DMesh3 scene = MeshRobustRepairTests.ThinPlates(6);
            for (int i = 0; i < 30; ++i)
                MeshEditor.Append(scene, Box(new Vector3d(1.3 + i * 0.68, 0.5, 0.5), 0.35));
            var r = new MeshRobustRepair(scene) { WrapInput = MeshRobustRepair.InputWraps.None,
                RepairF = m => new DMesh3(m),
                PassThroughCleanParts = false,
                ExactResolve = false,
                SolidifyResolution = 72,
                WrapRelativeAlpha = 10,
                WrapRelativeOffset = 100,
                NoClusterRepair = true
            };
            bool ok = MeshRobustRepairTests.WithUnrepairedContour(() => r.Apply());

            Assert.False(ok);
            Assert.Equal(MeshRobustRepair.ResultPaths.Solidify, r.ResultPath);
            Assert.True(r.UsedSolidify);
            Assert.False(r.UsedAlphaWrap);
            Assert.Equal(MeshRobustRepair.WrapTooCoarse, r.WrapReason);
            Assert.Equal("self-intersections", r.SolidifyReason);
            Assert.Equal("self-intersections", r.ResultReason);
            Assert.Equal("self-intersections", MeshRobustRepair.NotCleanReason(r.Mesh, true));
            Assert.True(r.Mesh.IsClosed());
            Assert.True(r.Mesh.Vertices().All(v => v.IsFinite));
        }

        [Fact]
        public void PassThroughUnion_UncleanRest_RefusesWithDefectReason()
        {
            DMesh3 MakeScene()
            {
                DMesh3 cleanPart = Sphere(1.0, Vector3d.Zero, 6);
                DMesh3 openPart = Sphere(0.6, new Vector3d(6, 0, 0), 6);
                openPart.RemoveTriangle(openPart.TriangleIndices().First(), true, false);
                MeshEditor.Append(cleanPart, openPart);
                return cleanPart;
            }

            // Subcase A: union is unclean ("not closed"), whole-scene fallback recovers cleanly
            bool hookedA = false;
            var recover = new MeshRobustRepair(MakeScene());
            recover.PassThroughTestHook = (m) => {
                if (hookedA) return;
                hookedA = true;
                m.RemoveTriangle(m.TriangleIndices().First(), true, false);
            };
            Assert.True(recover.Apply(), recover.ResultReason);
            Assert.True(hookedA);
            Assert.True(recover.PassThroughFellBack);
            Assert.Equal(0, recover.PassedThroughTriangles);
            Assert.Equal("", recover.ResultReason);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(recover.Mesh, true));
            Assert.True(recover.Mesh.IsClosed());
            Assert.True(recover.Mesh.Vertices().All(v => v.IsFinite));

            // Subcase B: union is unclean ("not closed") and whole-scene fallback does not succeed ->
            // refuses with "not closed" (not ScaleDisparity)
            bool hookedB = false;
            MeshRobustRepair refuse = null;
            refuse = new MeshRobustRepair(MakeScene());
            refuse.PassThroughTestHook = (m) => {
                if (hookedB) return;
                hookedB = true;
                m.RemoveTriangle(m.TriangleIndices().First(), true, false);
            };
            refuse.CancelF = () => refuse.PassThroughFellBack;
            bool ok = refuse.Apply();
            Assert.False(ok);
            Assert.True(hookedB);
            Assert.True(refuse.PassThroughFellBack);
            Assert.Equal("not closed", refuse.ResultReason);
            Assert.Equal("not closed", MeshRobustRepair.NotCleanReason(refuse.Mesh, true));

            // Subcase C: union is closed and non-degenerate but self-intersecting (one vertex pushed through opposite wall; kills R2-M7)
            bool hookedC = false;
            MeshRobustRepair refuseSi = null;
            refuseSi = new MeshRobustRepair(MakeScene());
            refuseSi.PassThroughTestHook = (m) => {
                if (hookedC) return;
                hookedC = true;
                Vector3d c = m.GetBounds().Center;
                int v0 = m.VertexIndices().First();
                Vector3d p = m.GetVertex(v0);
                m.SetVertex(v0, c - 1.5 * (p - c));
            };
            refuseSi.CancelF = () => refuseSi.PassThroughFellBack;
            bool okSi = refuseSi.Apply();
            Assert.False(okSi);
            Assert.True(hookedC);
            Assert.True(refuseSi.PassThroughFellBack);
            Assert.Equal("self-intersections", refuseSi.ResultReason);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(refuseSi.Mesh, false));
            Assert.Equal("self-intersections", MeshRobustRepair.NotCleanReason(refuseSi.Mesh, true));
            Assert.True(refuseSi.Mesh.IsClosed());
            Assert.True(refuseSi.Mesh.Vertices().All(v => v.IsFinite));
        }

        static DMesh3 ExtrudeXZ(Vector2d[] poly, double y0, double y1)
        {
            var m = new DMesh3();
            int n = poly.Length;
            int[] v0 = new int[n], v1 = new int[n];
            for (int i = 0; i < n; ++i) {
                v0[i] = m.AppendVertex(new Vector3d(poly[i].x, y0, poly[i].y));
                v1[i] = m.AppendVertex(new Vector3d(poly[i].x, y1, poly[i].y));
            }
            for (int i = 1; i + 1 < n; ++i) {
                m.AppendTriangle(v0[0], v0[i], v0[i + 1]);
                m.AppendTriangle(v1[0], v1[i + 1], v1[i]);
            }
            for (int i = 0; i < n; ++i) {
                int j = (i + 1) % n;
                m.AppendTriangle(v0[i], v1[i], v1[j]);
                m.AppendTriangle(v0[i], v1[j], v0[j]);
            }
            if (MeshMeasurements.VolumeArea(m, m.TriangleIndices(), m.GetVertex).x < 0)
                m.ReverseOrientation(false);
            return m;
        }

        [Fact]
        public void ExactResolve_OutsideRoundingRange_FirstRounding_StillScansIntersections()
        {
            // Scale 2^210 (~1.6e63) is inside MeshRobustRepair.CoordinatesInRange (2^400)
            // but outside MeshRoundingRepair's range (2^200), so MeshRoundingRepair exits early
            // with OutsideRange = true and RemainingIntersections = 0 without scanning.
            // Exact binary dyadic V-valley: p1 and p2 meet at 90 degrees at x = 0.5 with exact
            // z = 1 + (2/3)*ulp (strictly below B's bottom ridge at z = 1 + ulp), rounding up
            // to z = 1 + ulp and creating 20 self-intersecting pairs with zero degenerate triangles
            // (editedAfterRounding == false) and no coincident vertices (separated.Count == 0).
            // resolve_exactly must not trust first.RemainingIntersections == 0.
            const double ulp = 2.220446049250313e-16;
            DMesh3 p1 = ExtrudeXZ(new[] {
                new Vector2d(0.0, 0.0), new Vector2d(0.75, 0.0), new Vector2d(0.75, 1.25 + ulp), new Vector2d(0.0, 0.5)
            }, 0.0, 1.0);
            DMesh3 p2 = ExtrudeXZ(new[] {
                new Vector2d(0.25, 0.0), new Vector2d(1.0, 0.0), new Vector2d(1.0, 0.5), new Vector2d(0.25, 1.25 + ulp)
            }, 0.0, 1.0);
            DMesh3 b = ExtrudeXZ(new[] {
                new Vector2d(0.5, 1.0 + ulp), new Vector2d(0.75, 1.5), new Vector2d(0.75, 1.75), new Vector2d(0.25, 1.75), new Vector2d(0.25, 1.5)
            }, 0.25, 0.75);
            DMesh3 scene = new DMesh3(p1);
            MeshEditor.Append(scene, p2);
            MeshEditor.Append(scene, b);
            MeshRepairMetrics.ScaleVertices(scene, Math.Pow(2, 210));
            var r = new MeshRobustRepair(scene) {
                RepairF = m => new DMesh3(m),
                NoWorkingFrame = true,
                ExactResolveRounds = 1,
                SkipSolidifyForTests = true,
                AlphaWrapFallback = false,
                NoClusterRepair = true
            };
            bool ok = r.Apply();
            Assert.NotNull(r.ExactResolveRounding);
            Assert.True(r.ExactResolveRounding.OutsideRange);
            Assert.Null(r.SeparatedRounding);
            Assert.False(ok);
            Assert.False(r.UsedExactResolve);
            Assert.Equal("self-intersections", r.ExactResolveReason);
            Assert.True(r.ExactResolveSelfIntersections.Count > 0 && r.ExactResolveSelfIntersections[0] > 0);
        }

        [Fact]
        public void ExactResolve_OutsideRoundingRange_SeparatedRounding_StillScansIntersections()
        {
            // Two cubes touching at a single corner with SeparateFraction = 0 keep coincident distinct vertices
            // (separated.Count > 0, so SeparatedRounding runs). At scale 2^210 (> 2^200), SeparatedRounding exits
            // early with OutsideRange = true and RemainingIntersections = 0 without scanning; resolve_exactly must
            // still call MeshRepairMetrics.SelfIntersections(res) and reject the contacting result.
            double scale = Math.Pow(2, 210);
            DMesh3 m = Box(new Vector3d(0, 0, 0), 0.5);
            MeshEditor.Append(m, Box(new Vector3d(1, 1, 1), 0.5));
            MeshRepairMetrics.ScaleVertices(m, scale);
            var r = new MeshRobustRepair(m) {
                NoWorkingFrame = true,
                PassThroughCleanParts = false,
                SeparateFraction = 0,
                ExactResolveRounds = 1,
                SkipSolidifyForTests = true,
                AlphaWrapFallback = false,
                NoClusterRepair = true
            };
            bool ok = r.Apply();
            Assert.NotNull(r.SeparatedRounding);
            Assert.True(r.SeparatedRounding.OutsideRange);
            Assert.False(ok);
            Assert.False(r.UsedExactResolve);
            Assert.Equal("self-intersections", r.ExactResolveReason);
            Assert.True(r.ExactResolveSelfIntersections.Count > 0 && r.ExactResolveSelfIntersections[0] > 0);
        }

        public static IEnumerable<object[]> AllFrames() => Similarity.Names();

        [Theory]
        [MemberData(nameof(AllFrames))]
        public void UncleanSolidify_WrapPartNotKept_Invariance(string frameName)
        {
            Similarity sim = Similarity.ByName(frameName);
            MeshRobustRepair r0 = fixture.IdentityRepro;
            Assert.False(fixture.IdentityApplied);
            Assert.Equal("self-intersections", r0.ResultReason);
            MeshRobustRepair r = ReproRepair(Invariance.Transformed(PlatesAndSphereScene(), sim));
            bool ok = MeshRobustRepairTests.WithUnrepairedContour(() => r.Apply());
            string nc = MeshRobustRepair.NotCleanReason(r.Mesh, true);
            Assert.Equal(nc == "" && r.ResultReason == "", ok);
            if (sim.IsExact) {
                Assert.False(ok);
                Assert.Equal(r0.ResultPath, r.ResultPath);
                Assert.Equal(r0.WrapReason, r.WrapReason);
                Assert.Equal(r0.SolidifyReason, r.SolidifyReason);
                Assert.Equal(r0.ResultReason, r.ResultReason);
                Assert.Equal("", Invariance.Difference(r0.Mesh, Invariance.MappedBack(r.Mesh, sim)));
            }
        }

        [Fact]
        public void Reuse_RefusedThenClean_AndBackToRefused()
        {
            DMesh3 repro = PlatesAndSphereScene();
            MeshRobustRepair r = ReproRepair(new DMesh3(repro));
            bool ok1 = MeshRobustRepairTests.WithUnrepairedContour(() => r.Apply());
            Assert.False(ok1);
            Assert.Equal(MeshRobustRepair.WrapPartNotKept, r.WrapReason);
            Assert.Equal("self-intersections", r.ResultReason);
            DMesh3 firstMesh = new DMesh3(r.Mesh);

            // Reuse same instance on a cleanable open sphere
            DMesh3 openSphere = Sphere(1.0, Vector3d.Zero, 6);
            openSphere.RemoveTriangle(openSphere.TriangleIndices().First(), true, false);
            r.Mesh = openSphere;
            bool ok2 = r.Apply();
            Assert.True(ok2, r.ResultReason);
            Assert.Equal("", r.ResultReason);
            Assert.Equal("", r.WrapReason);
            Assert.Equal("", r.SolidifyReason);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(r.Mesh, true));
            Assert.True(r.Mesh.IsClosed());
            Assert.True(r.Mesh.Vertices().All(v => v.IsFinite));

            // Reuse same instance again on the #2733 repro -> bit-identical to run 1
            r.Mesh = new DMesh3(repro);
            bool ok3 = MeshRobustRepairTests.WithUnrepairedContour(() => r.Apply());
            Assert.False(ok3);
            Assert.Equal(MeshRobustRepair.WrapPartNotKept, r.WrapReason);
            Assert.Equal("self-intersections", r.ResultReason);
            Assert.Equal("", Invariance.Difference(firstMesh, r.Mesh));
        }

        [Fact]
        public void UncleanSolidify_WrapPartNotKept_DeterministicAcrossThreads()
        {
            DMesh3 scene = PlatesAndSphereScene();
            MeshRobustRepair r1 = ReproRepair(new DMesh3(scene), wrapThreads: 0);
            MeshRobustRepair r2 = ReproRepair(new DMesh3(scene), wrapThreads: 0);
            MeshRobustRepair rSerial = ReproRepair(new DMesh3(scene), wrapThreads: 1);

            Assert.False(MeshRobustRepairTests.WithUnrepairedContour(() => r1.Apply()));
            Assert.False(MeshRobustRepairTests.WithUnrepairedContour(() => r2.Apply()));
            Assert.False(MeshRobustRepairTests.WithUnrepairedContour(() => rSerial.Apply()));

            Assert.Equal(r1.ResultReason, r2.ResultReason);
            Assert.Equal(r1.WrapReason, r2.WrapReason);
            Assert.Equal("", Invariance.Difference(r1.Mesh, r2.Mesh));

            Assert.Equal(r1.ResultReason, rSerial.ResultReason);
            Assert.Equal(r1.WrapReason, rSerial.WrapReason);
            Assert.Equal("", Invariance.Difference(r1.Mesh, rSerial.Mesh));
        }
    }
}
