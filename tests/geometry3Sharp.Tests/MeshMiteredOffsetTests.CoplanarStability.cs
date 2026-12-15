using System;
using System.Linq;
using System.Reflection;
using System.Threading;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Regression tests for #2345 (MeshMiteredOffset coplanar cleanup stability: targeted lock-and-retry on
    /// localized candidate self-intersections instead of binary all-or-nothing rollback).
    /// </summary>
    public class MeshMiteredOffsetTests_CoplanarStability
    {
        static readonly FieldInfo RetryCountField =
            typeof(MeshMiteredOffset).GetField("SimplifySelfIntersectionRetries", BindingFlags.Instance | BindingFlags.NonPublic);
        static readonly FieldInfo AttemptHookField =
            typeof(MeshMiteredOffset).GetField("SimplifyAttemptHook", BindingFlags.Instance | BindingFlags.NonPublic);
        static readonly FieldInfo ConvexC1CornersField =
            typeof(MeshMiteredOffset).GetField("ConvexC1CornersEnabled", BindingFlags.Instance | BindingFlags.NonPublic);

        // Read/write new internal test fields via FieldInfo so this file compiles cleanly against base master
        // in new_tests_on_base.py (returning 0 when the field does not exist on base, and the exact value on head).
        static int RetryCount(MeshMiteredOffset op) => RetryCountField != null ? (int)RetryCountField.GetValue(op) : 0;

        static void SetAttemptHook(MeshMiteredOffset op, Func<DMesh3, int, DMesh3> hook)
        {
            Assert.NotNull(AttemptHookField);
            AttemptHookField.SetValue(op, hook);
        }

        static void SetC1Enabled(MeshMiteredOffset op, bool enabled)
        {
            if (ConvexC1CornersField != null)
                ConvexC1CornersField.SetValue(op, enabled);
            // the #2345 legacy-corner reproducers need the offsets as they were before the per-plane face rule (#2363), which no longer self-intersects on attempt 0 there
            if (!enabled) {
                op.PerPlaneFacesEnabled = false;
                // (and in the input order the reproducers were found with: in the canonical order (#2764) these inputs need no retry, so the lock-and-retry path would go untested)
                op.CanonicalInputOrderEnabled = false;
            }
        }

        /// <summary>
        /// Deterministic PortableMath rotated 10x6 UV sphere (100 tris, ~0.4 s) that reproduces #2345 on master
        /// (after #2373): attempt 0 produces a localized self-intersection and master reverts all-or-nothing
        /// (~3,100+ tris), whereas targeted lock-and-retry recovers in 1 retry (~308 tris, >1,300 verts removed).
        /// </summary>
        static DMesh3 PortableRotatedSphere10x6()
        {
            const int slices = 10, stacks = 6;
            const double r = 1.0;
            var m = new DMesh3();
            int south = m.AppendVertex(new Vector3d(0, 0, -r));
            int north = m.AppendVertex(new Vector3d(0, 0, r));
            var ring = new int[stacks - 1, slices];
            for (int st = 1; st < stacks; ++st) {
                double phi = -0.5 * Math.PI + Math.PI * st / stacks;
                double cp = PortableMath.Cos(phi), sp = PortableMath.Sin(phi);
                for (int i = 0; i < slices; ++i) {
                    double th = 2.0 * Math.PI * i / slices;
                    ring[st - 1, i] = m.AppendVertex(new Vector3d(
                        r * cp * PortableMath.Cos(th),
                        r * cp * PortableMath.Sin(th),
                        r * sp));
                }
            }
            for (int i = 0; i < slices; ++i) {
                int j = (i + 1) % slices;
                m.AppendTriangle(south, ring[0, j], ring[0, i]);
                m.AppendTriangle(north, ring[stacks - 2, i], ring[stacks - 2, j]);
                for (int st = 0; st < stacks - 2; ++st) {
                    m.AppendTriangle(ring[st, i], ring[st, j], ring[st + 1, j]);
                    m.AppendTriangle(ring[st, i], ring[st + 1, j], ring[st + 1, i]);
                }
            }

            Vector3d axis = new Vector3d(1, 2, 3).Normalized;
            double halfRad = (29.0 * Math.PI / 180.0) * 0.5;
            double s = PortableMath.Sin(halfRad), c = PortableMath.Cos(halfRad);
            var q = new Quaterniond(axis.x * s, axis.y * s, axis.z * s, c);
            foreach (int vid in m.VertexIndices())
                m.SetVertex(vid, q * m.GetVertex(vid));
            return m;
        }

        /// <summary>
        /// Builds a closed, 2-manifold, non-degenerate box matching <paramref name="bounds"/> whose +Z face has a
        /// tiny twisted Z-fold self-intersection centered at x = midX + (attempt - 1) * 0.15 * L.
        /// Volume and vertex-distance perturbation are O(1e-6 * L) so volume and distance checks pass; ONLY the
        /// exact self-intersection check (NotCleanReason) rejects it, and each attempt has distinct crossing vertices.
        /// </summary>
        static DMesh3 MakeSelfIntersectingBox(AxisAlignedBox3d bounds, int attempt)
        {
            double x0 = bounds.Min.x, x3 = bounds.Max.x;
            double y0 = bounds.Min.y, y1 = bounds.Max.y;
            double z0 = bounds.Min.z, z1 = bounds.Max.z;
            double L = x3 - x0;
            double cx = 0.5 * (x0 + x3) + (attempt - 1) * 0.15 * L;
            double eps = 1e-3 * L;
            double h = 1e-6 * L;

            var m = new DMesh3();
            int c0 = m.AppendVertex(new Vector3d(x0, y0, z0));
            int c3 = m.AppendVertex(new Vector3d(x3, y0, z0));
            int d0 = m.AppendVertex(new Vector3d(x0, y1, z0));
            int d3 = m.AppendVertex(new Vector3d(x3, y1, z0));

            int a0 = m.AppendVertex(new Vector3d(x0, y0, z1));
            int a1 = m.AppendVertex(new Vector3d(cx + eps, y0, z1 + h));
            int a2 = m.AppendVertex(new Vector3d(cx - eps, y0, z1 - h));
            int a3 = m.AppendVertex(new Vector3d(x3, y0, z1));

            int b0 = m.AppendVertex(new Vector3d(x0, y1, z1));
            int b1 = m.AppendVertex(new Vector3d(cx + eps, y1, z1 - h));
            int b2 = m.AppendVertex(new Vector3d(cx - eps, y1, z1 + h));
            int b3 = m.AppendVertex(new Vector3d(x3, y1, z1));

            // Bottom (-Z)
            m.AppendTriangle(c0, d0, d3);
            m.AppendTriangle(c0, d3, c3);
            // Left (-X)
            m.AppendTriangle(c0, a0, b0);
            m.AppendTriangle(c0, b0, d0);
            // Right (+X)
            m.AppendTriangle(c3, d3, b3);
            m.AppendTriangle(c3, b3, a3);
            // Front (-Y): simple 6-gon c0 -> c3 -> a3 -> a2 -> a1 -> a0
            m.AppendTriangle(c0, c3, a3);
            m.AppendTriangle(c0, a3, a2);
            m.AppendTriangle(c0, a2, a0);
            m.AppendTriangle(a0, a2, a1);
            // Back (+Y): simple 6-gon d0 -> b0 -> b1 -> b2 -> b3 -> d3
            m.AppendTriangle(d0, b3, d3);
            m.AppendTriangle(d0, b1, b3);
            m.AppendTriangle(d0, b0, b1);
            m.AppendTriangle(b1, b2, b3);
            // Top (+Z): 3 quads forming a twisted Z-fold; quad 0 crosses quad 2 transversely near y = midY
            m.AppendTriangle(a0, a1, b1);
            m.AppendTriangle(a0, b1, b0);
            m.AppendTriangle(a1, a2, b2);
            m.AppendTriangle(a1, b2, b1);
            m.AppendTriangle(a2, a3, b3);
            m.AppendTriangle(a2, b3, b2);
            return m;
        }

        static readonly Lazy<DMesh3> Sphere3_16Input = new Lazy<DMesh3>(() => {
            var chain = PipelineChain.Parse("sphere 3 16 | Remesh 997324");
            DMesh3 m = PipelineFuzzer.BuildInput(chain);
            foreach (var st in chain.Steps) {
                PipelineStep impl = PipelineFuzzer.AllSteps.First(s => s.Name == st.Name);
                FuzzStepResult r = impl.Run(new DMesh3(m), new Random(st.Seed));
                Assert.NotNull(r.Mesh);
                m = r.Mesh;
            }
            return m;
        });

        static (double d, double ml) Sphere3_16Params(DMesh3 m)
        {
            var rng = new Random(664940);
            _ = rng.Next(2); // Outward
            double frac = 0.01 + 0.05 * rng.NextDouble();
            double ml = 2.0 + 3.0 * rng.NextDouble();
            return (m.CachedBounds.MaxDim * frac, ml);
        }

        static DMesh3 ShiftByUlps(DMesh3 src, int ulps)
        {
            var copy = new DMesh3(src);
            if (ulps == 0)
                return copy;
            double delta = ulps * copy.CachedBounds.MaxDim * 1.1102230246251565e-16;
            foreach (int vid in copy.VertexIndices()) {
                Vector3d p = copy.GetVertex(vid);
                copy.SetVertex(vid, new Vector3d(p.x + delta, p.y - delta, p.z + 2.0 * delta));
            }
            return copy;
        }

        static void AssertCleanClosedSolid(DMesh3 res, string label)
        {
            Assert.NotNull(res);
            Assert.True(res.TriangleCount > 0, $"{label}: empty result");
            Assert.True(res.IsClosed(), $"{label}: result not closed");
            Assert.True(Invariance.AllFinite(res), $"{label}: non-finite coordinates");
            Assert.Equal("", MeshRobustRepair.NotCleanReason(res, checkSelfIntersections: true));
            double vol = MeshMeasurements.VolumeArea(res, res.TriangleIndices(), res.GetVertex).x;
            Assert.True(vol > 0.0, $"{label}: expected positive volume, got {vol}");
        }

        [Fact]
        public void RotatedSphere10x6_TargetedLockAndRetry_SimplifiesCleanlyInsteadOfReverting()
        {
            // Fast (~0.4 s) PortableMath reproducer (after #2373): C1 strictly-convex corners drop raw bloat so attempt 0
            // succeeds cleanly (RetryCount == 0); disabling C1 reproduces the #2345 attempt-0 self-intersection where
            // targeted lock-and-retry recovers in 1 retry removing > 1,200 redundant vertices cleanly.
            DMesh3 sph = PortableRotatedSphere10x6();
            var op = new MeshMiteredOffset {
                Mesh = new DMesh3(sph),
                Mode = MeshMiteredOffset.OffsetModes.Outward,
                Distance = 0.04,
                MiterLimit = 3.0,
                SafeRounding = true,
                SimplifyFlatRegions = true
            };
            Assert.True(op.Compute() && op.Status == MeshMiteredOffset.OffsetStatus.Success, op.Error);
            AssertCleanClosedSolid(op.Result, "rotSphere10x6 C1");
            Assert.False(op.SimplifyReverted, "rotSphere10x6 C1 should simplify cleanly");
            Assert.Equal(0, RetryCount(op));
            Assert.True(op.Result.TriangleCount <= 500,
                $"expected simplified sphere <= 500 tris, got {op.Result.TriangleCount}");

            var opLegacy = new MeshMiteredOffset {
                Mesh = new DMesh3(sph),
                Mode = MeshMiteredOffset.OffsetModes.Outward,
                Distance = 0.04,
                MiterLimit = 3.0,
                SafeRounding = true,
                SimplifyFlatRegions = true
            };
            SetC1Enabled(opLegacy, false);
            Assert.True(opLegacy.Compute() && opLegacy.Status == MeshMiteredOffset.OffsetStatus.Success, opLegacy.Error);
            AssertCleanClosedSolid(opLegacy.Result, "rotSphere10x6 legacy");
            Assert.False(opLegacy.SimplifyReverted, "rotSphere10x6 should recover via targeted lock-and-retry");
            Assert.Equal(1, RetryCount(opLegacy));
            Assert.True(opLegacy.SimplifyVerticesRemoved > 1200,
                $"expected > 1200 redundant vertices removed, got {opLegacy.SimplifyVerticesRemoved}");
            Assert.True(opLegacy.Result.TriangleCount <= 500,
                $"expected simplified sphere <= 500 tris, got {opLegacy.Result.TriangleCount}");
        }

        [Fact]
        public void RetryExhaustion_RevertsCleanlyAfterMaxRetries()
        {
            // Kills mutant B5 (skipping final NotCleanReason after retries): when every attempt including attempt 2
            // (MaxSelfIntersectionRetries) still self-intersects with valid volume and offset distances, the final
            // NotCleanReason check must reject the candidate and revert cleanly to the unsimplified boolean result.
            DMesh3 box = QuadBooleanScenarioShapes.Box(Vector3d.Zero, Vector3d.One, 2);
            var op = new MeshMiteredOffset {
                Mesh = new DMesh3(box),
                Mode = MeshMiteredOffset.OffsetModes.Outward,
                Distance = 0.1,
                MiterLimit = 4.0,
                SafeRounding = true,
                SimplifyFlatRegions = true
            };
            SetAttemptHook(op, (cand, attempt) => {
                DMesh3 bad = MakeSelfIntersectingBox(cand.CachedBounds, attempt);
                Assert.Equal("self-intersections", MeshRobustRepair.NotCleanReason(bad, checkSelfIntersections: true));
                return bad;
            });
            Assert.True(op.Compute() && op.Status == MeshMiteredOffset.OffsetStatus.Success, op.Error);
            AssertCleanClosedSolid(op.Result, "retry exhaustion reverted result");
            Assert.True(op.SimplifyReverted, "must revert when attempt MaxSelfIntersectionRetries still self-intersects");
            Assert.Equal(2, RetryCount(op));
            Assert.Equal(0, op.SimplifyVerticesRemoved);
        }

        [Fact]
        public void SafeRoundingDisabled_DoesNotRetrySelfIntersectingCandidate()
        {
            // Kills mutant B8 (removing !SafeRounding guard from retry loop): even when attempt 0 is cleanly
            // self-intersecting (NotCleanReason == "self-intersections", zero degenerate triangles), SafeRounding=false
            // must break immediately with RetryCount == 0 instead of running the retry loop.
            DMesh3 box = QuadBooleanScenarioShapes.Box(Vector3d.Zero, Vector3d.One, 2);
            int hookCalls = 0;
            var op = new MeshMiteredOffset {
                Mesh = new DMesh3(box),
                Mode = MeshMiteredOffset.OffsetModes.Outward,
                Distance = 0.1,
                MiterLimit = 4.0,
                SafeRounding = false,
                SimplifyFlatRegions = true
            };
            SetAttemptHook(op, (cand, attempt) => {
                hookCalls++;
                DMesh3 bad = MakeSelfIntersectingBox(cand.CachedBounds, attempt);
                Assert.Equal("self-intersections", MeshRobustRepair.NotCleanReason(bad, checkSelfIntersections: true));
                return bad;
            });
            Assert.True(op.Compute() && op.Status == MeshMiteredOffset.OffsetStatus.Success, op.Error);
            Assert.NotNull(op.Result);
            Assert.True(op.Result.TriangleCount > 0);
            Assert.True(op.Result.IsClosed());
            Assert.True(Invariance.AllFinite(op.Result));
            Assert.False(op.SimplifyReverted);
            Assert.Equal(1, hookCalls);
            Assert.Equal(0, RetryCount(op));
        }

        /// <summary>
        /// Variant of <see cref="MakeSelfIntersectingBox"/> where the twisted Z-fold sits at cx = midX - 0.15 * L
        /// and Quad 2 (higher triangle IDs -> fb in SelfIntersectionPairs) is fanned from the +Z face center
        /// pCenter = (midX, midY, z1). Thus pCenter appears ONLY in fb (never in fa), and on a 4x4 subdivided box
        /// none of pCenter's 1-ring neighbors are box corners, so every triangle touching pCenter matches only 1 of 3
        /// vertices in extraLockedPositions.
        /// </summary>
        static DMesh3 MakeSelfIntersectingBoxWithFbVertex(AxisAlignedBox3d bounds, Vector3d pCenter)
        {
            double x0 = bounds.Min.x, x3 = bounds.Max.x;
            double y0 = bounds.Min.y, y1 = bounds.Max.y;
            double z0 = bounds.Min.z, z1 = bounds.Max.z;
            double L = x3 - x0;
            double midX = 0.5 * (x0 + x3);
            double cx = midX - 0.15 * L;
            double eps = 1e-3 * L;
            double h = 1e-6 * L;

            var m = new DMesh3();
            int c0 = m.AppendVertex(new Vector3d(x0, y0, z0));
            int c3 = m.AppendVertex(new Vector3d(x3, y0, z0));
            int d0 = m.AppendVertex(new Vector3d(x0, y1, z0));
            int d3 = m.AppendVertex(new Vector3d(x3, y1, z0));

            int a0 = m.AppendVertex(new Vector3d(x0, y0, z1));
            int a1 = m.AppendVertex(new Vector3d(cx + eps, y0, z1 + h));
            int a2 = m.AppendVertex(new Vector3d(cx - eps, y0, z1 - h));
            int a3 = m.AppendVertex(new Vector3d(x3, y0, z1));

            int b0 = m.AppendVertex(new Vector3d(x0, y1, z1));
            int b1 = m.AppendVertex(new Vector3d(cx + eps, y1, z1 - h));
            int b2 = m.AppendVertex(new Vector3d(cx - eps, y1, z1 + h));
            int b3 = m.AppendVertex(new Vector3d(x3, y1, z1));
            int pc = m.AppendVertex(pCenter);

            // Bottom (-Z), Left (-X), Right (+X), Front (-Y), Back (+Y)
            m.AppendTriangle(c0, d0, d3);
            m.AppendTriangle(c0, d3, c3);
            m.AppendTriangle(c0, a0, b0);
            m.AppendTriangle(c0, b0, d0);
            m.AppendTriangle(c3, d3, b3);
            m.AppendTriangle(c3, b3, a3);
            m.AppendTriangle(c0, c3, a3);
            m.AppendTriangle(c0, a3, a2);
            m.AppendTriangle(c0, a2, a0);
            m.AppendTriangle(a0, a2, a1);
            m.AppendTriangle(d0, b3, d3);
            m.AppendTriangle(d0, b1, b3);
            m.AppendTriangle(d0, b0, b1);
            m.AppendTriangle(b1, b2, b3);
            // Top (+Z): Quad 0 (lower IDs -> fa, no pCenter), Quad 1, then Quad 2 fanned from pCenter (higher IDs -> fb)
            m.AppendTriangle(a0, a1, b1);
            m.AppendTriangle(a0, b1, b0);
            m.AppendTriangle(a1, a2, b2);
            m.AppendTriangle(a1, b2, b1);
            m.AppendTriangle(pc, b2, a2);
            m.AppendTriangle(pc, a2, a3);
            m.AppendTriangle(pc, a3, b3);
            m.AppendTriangle(pc, b3, b2);
            return m;
        }

        static bool HasVertexNear(DMesh3 mesh, Vector3d target, double tol)
        {
            double tolSq = tol * tol;
            foreach (int vid in mesh.VertexIndices()) {
                if (mesh.GetVertex(vid).DistanceSquared(target) <= tolSq)
                    return true;
            }
            return false;
        }

        /// <summary>
        /// Closed 22-triangle unit box [-0.5, 0.5]^3 whose +Z face has an interior ring at (+-0.25, +-0.25, 0.5)
        /// surrounding a center vertex nudged to (0, 0, 0.5 + 1e-9). Its 1-ring is completely disjoint from the 8 box
        /// corners, its 4e-9 rad slope keeps it in the +Z coplanar patch, ExactMeshBoolean keeps the vertex (Orient3d != 0),
        /// and CoplanarSimplifier removes it when unlocked (1e-9 &lt;&lt; planTol).
        /// </summary>
        static DMesh3 MakeBumpedUnitBox()
        {
            var m = new DMesh3();
            int b00 = m.AppendVertex(new Vector3d(-0.5, -0.5, -0.5));
            int b10 = m.AppendVertex(new Vector3d(0.5, -0.5, -0.5));
            int b11 = m.AppendVertex(new Vector3d(0.5, 0.5, -0.5));
            int b01 = m.AppendVertex(new Vector3d(-0.5, 0.5, -0.5));
            int t00 = m.AppendVertex(new Vector3d(-0.5, -0.5, 0.5));
            int t10 = m.AppendVertex(new Vector3d(0.5, -0.5, 0.5));
            int t11 = m.AppendVertex(new Vector3d(0.5, 0.5, 0.5));
            int t01 = m.AppendVertex(new Vector3d(-0.5, 0.5, 0.5));
            int r00 = m.AppendVertex(new Vector3d(-0.25, -0.25, 0.5));
            int r10 = m.AppendVertex(new Vector3d(0.25, -0.25, 0.5));
            int r11 = m.AppendVertex(new Vector3d(0.25, 0.25, 0.5));
            int r01 = m.AppendVertex(new Vector3d(-0.25, 0.25, 0.5));
            int cen = m.AppendVertex(new Vector3d(0.0, 0.0, 0.5 + 1e-9));

            // Bottom (-Z) and 4 sides
            m.AppendTriangle(b00, b01, b11); m.AppendTriangle(b00, b11, b10);
            m.AppendTriangle(b00, b10, t10); m.AppendTriangle(b00, t10, t00);
            m.AppendTriangle(b10, b11, t11); m.AppendTriangle(b10, t11, t10);
            m.AppendTriangle(b11, b01, t01); m.AppendTriangle(b11, t01, t11);
            m.AppendTriangle(b01, b00, t00); m.AppendTriangle(b01, t00, t01);
            // Top (+Z): outer frame + inner 4-triangle fan around cen
            m.AppendTriangle(t00, t10, r10); m.AppendTriangle(t00, r10, r00);
            m.AppendTriangle(t10, t11, r11); m.AppendTriangle(t10, r11, r10);
            m.AppendTriangle(t11, t01, r01); m.AppendTriangle(t11, r01, r11);
            m.AppendTriangle(t01, t00, r00); m.AppendTriangle(t01, r00, r01);
            m.AppendTriangle(cen, r00, r10);
            m.AppendTriangle(cen, r10, r11);
            m.AppendTriangle(cen, r11, r01);
            m.AppendTriangle(cen, r01, r00);
            return m;
        }

        [Fact]
        public void RetryLocking_LocksBothIntersectingTrianglesAndPartialVertexMatches()
        {
            // Kills mutants B3 (lock only fa's vertices, ignoring fb) and B7 (lock only triangles whose ALL 3 vertices
            // appear in extraLockedPositions). Injecting a crossing pair on attempt 0 where pCenter belongs ONLY to fb
            // (not fa) and none of pCenter's 1-ring neighbors are locked forces retry 1 to preserve pCenter iff both
            // fb's vertices are collected (kills B3) and any-vertex-match || locks its 1-ring (kills B7).
            DMesh3 box = MakeBumpedUnitBox();
            Vector3d topCenterIn = new Vector3d(0.0, 0.0, 0.5);

            var unsimplified = new MeshMiteredOffset {
                Mesh = new DMesh3(box),
                Mode = MeshMiteredOffset.OffsetModes.Outward,
                Distance = 0.1,
                MiterLimit = 4.0,
                SafeRounding = true,
                SimplifyFlatRegions = false
            };
            Assert.True(unsimplified.Compute() && unsimplified.Status == MeshMiteredOffset.OffsetStatus.Success, unsimplified.Error);
            AxisAlignedBox3d wb = unsimplified.Result.CachedBounds;
            Vector3d pCenterWorld = Vector3d.Zero;
            bool foundCenter = false;
            foreach (int vid in unsimplified.Result.VertexIndices()) {
                Vector3d p = unsimplified.Result.GetVertex(vid);
                if (Math.Abs(p.x - topCenterIn.x) < 1e-9 && Math.Abs(p.y - topCenterIn.y) < 1e-9 && p.z > wb.Max.z - 1e-6) {
                    pCenterWorld = p;
                    foundCenter = true;
                    break;
                }
            }
            Assert.True(foundCenter, "precondition: +Z center vertex exists before cleanup");

            var plain = new MeshMiteredOffset {
                Mesh = new DMesh3(box),
                Mode = MeshMiteredOffset.OffsetModes.Outward,
                Distance = 0.1,
                MiterLimit = 4.0,
                SafeRounding = true,
                SimplifyFlatRegions = true
            };
            Assert.True(plain.Compute() && plain.Status == MeshMiteredOffset.OffsetStatus.Success, plain.Error);
            Assert.False(HasVertexNear(plain.Result, pCenterWorld, 1e-12), "precondition: +Z center vertex is removed without lock");

            var op = new MeshMiteredOffset {
                Mesh = new DMesh3(box),
                Mode = MeshMiteredOffset.OffsetModes.Outward,
                Distance = 0.1,
                MiterLimit = 4.0,
                SafeRounding = true,
                SimplifyFlatRegions = true
            };
            SetAttemptHook(op, (cand, attempt) => {
                if (attempt > 0)
                    return cand;
                AxisAlignedBox3d cb = cand.CachedBounds;
                // Unit box [-0.5, 0.5]^3 runs in an identity work frame (origin == 0, scaleExp == 0), so
                // pCenterWorld is bit-identical to the work-frame vertex position without any affine roundtrip.
                Assert.Equal(wb.Min.x, cb.Min.x);
                Assert.Equal(wb.Max.x, cb.Max.x);
                Assert.Equal(wb.Min.z, cb.Min.z);
                Vector3d pcWork = pCenterWorld;
                DMesh3 bad = MakeSelfIntersectingBoxWithFbVertex(cb, pcWork);
                Assert.Equal("self-intersections", MeshRobustRepair.NotCleanReason(bad, checkSelfIntersections: true));
                var pairs = MeshRepairMetrics.SelfIntersectionPairs(bad);
                Assert.True(pairs.Count > 0);
                // Verify precondition that pcWork appears ONLY in fb (higher triangle ID), never in fa.
                bool inFa = false, inFb = false;
                foreach (var p in pairs) {
                    Index3i fa = bad.GetTriangle(p.a);
                    Index3i fb = bad.GetTriangle(p.b);
                    if (bad.GetVertex(fa.a).DistanceSquared(pcWork) < 1e-18
                        || bad.GetVertex(fa.b).DistanceSquared(pcWork) < 1e-18
                        || bad.GetVertex(fa.c).DistanceSquared(pcWork) < 1e-18)
                        inFa = true;
                    if (bad.GetVertex(fb.a).DistanceSquared(pcWork) < 1e-18
                        || bad.GetVertex(fb.b).DistanceSquared(pcWork) < 1e-18
                        || bad.GetVertex(fb.c).DistanceSquared(pcWork) < 1e-18)
                        inFb = true;
                }
                Assert.False(inFa, "precondition: pCenter must not appear in fa");
                Assert.True(inFb, "precondition: pCenter must appear in fb");
                return bad;
            });
            Assert.True(op.Compute() && op.Status == MeshMiteredOffset.OffsetStatus.Success, op.Error);
            AssertCleanClosedSolid(op.Result, "fb partial-match lock");
            Assert.False(op.SimplifyReverted);
            Assert.Equal(1, RetryCount(op));
            Assert.True(HasVertexNear(op.Result, pCenterWorld, 1e-12),
                "pCenter from fb must remain locked in retry 1 (kills B3 and B7)");
        }

        [Fact]
        public void RetryLoopCancellation_CancelsCleanlyAndAllowsReuse()
        {
            // Exercises mid-loop cancellation during targeted lock-and-retry verification (Class 7):
            // cancelling inside attempt 0 must return Cancelled with null Result, and reusing the same
            // instance afterwards with a fresh token and no hook must succeed cleanly.
            DMesh3 box = QuadBooleanScenarioShapes.Box(Vector3d.Zero, Vector3d.One, 2);
            using var cts = new CancellationTokenSource();
            var op = new MeshMiteredOffset {
                Mesh = new DMesh3(box),
                Mode = MeshMiteredOffset.OffsetModes.Outward,
                Distance = 0.1,
                MiterLimit = 4.0,
                SafeRounding = true,
                SimplifyFlatRegions = true,
                Cancellation = cts.Token
            };
            SetAttemptHook(op, (cand, attempt) => {
                cts.Cancel();
                return MakeSelfIntersectingBox(cand.CachedBounds, attempt);
            });
            Assert.False(op.Compute());
            Assert.Equal(MeshMiteredOffset.OffsetStatus.Cancelled, op.Status);
            Assert.Null(op.Result);

            // Reuse after cancellation
            SetAttemptHook(op, null);
            op.Cancellation = CancellationToken.None;
            op.Mesh = new DMesh3(box);
            Assert.True(op.Compute() && op.Status == MeshMiteredOffset.OffsetStatus.Success, op.Error);
            AssertCleanClosedSolid(op.Result, "reused after retry cancellation");
            Assert.Equal(0, RetryCount(op));
            Assert.False(op.SimplifyReverted);
        }

        /// <summary>
        /// Builds a closed, 2-manifold, non-degenerate box matching <paramref name="bounds"/> whose +Z face contains
        /// <paramref name="pleats"/> overlapping forward/backward pleated sheets that cross transversely along y ≈ midY.
        /// Each forward-backward sheet pair crosses in 4 triangle pairs (opposite quad diagonals), so pleats = 75 gives
        /// &gt; 22,500 self-intersection pairs (&gt; SolidBooleanPipeline.FinalCheckPairCap = 20,000) with only ~1,220
        /// triangles.
        /// </summary>
        static DMesh3 MakeOverCapSelfIntersectingBox(AxisAlignedBox3d bounds, int pleats = 75)
        {
            double x0 = bounds.Min.x, x3 = bounds.Max.x;
            double y0 = bounds.Min.y, y1 = bounds.Max.y;
            double z0 = bounds.Min.z, z1 = bounds.Max.z;
            double L = x3 - x0;
            double midX = 0.5 * (x0 + x3);
            double midZ = 0.5 * (z0 + z1);
            double eps = 0.2 * L;
            double delta = 0.02 * L;
            double h = 1e-4 * L;
            double dz = 1e-7 * L;

            var m = new DMesh3();
            int c0 = m.AppendVertex(new Vector3d(x0, y0, z0));
            int c3 = m.AppendVertex(new Vector3d(x3, y0, z0));
            int d0 = m.AppendVertex(new Vector3d(x0, y1, z0));
            int d3 = m.AppendVertex(new Vector3d(x3, y1, z0));
            int pFront = m.AppendVertex(new Vector3d(midX, y0, midZ));
            int pBack = m.AppendVertex(new Vector3d(midX, y1, midZ));

            // Top polyline vertices on y = y0 (front) and y = y1 (back):
            // 0: x0; then for each pleat k = 0..pleats-1:
            //   left-up (cx-eps, -h..+h), right-up (cx+eps, -h..+h),
            //   right-down (cx+eps+delta, +h..-h), left-down (cx-eps-delta, +h..-h);
            // final: x3.
            int nTop = 2 + 4 * pleats;
            var a = new int[nTop];
            var b = new int[nTop];
            a[0] = m.AppendVertex(new Vector3d(x0, y0, z1));
            b[0] = m.AppendVertex(new Vector3d(x0, y1, z1));
            for (int k = 0; k < pleats; ++k) {
                double zOff = (k + 1) * dz;
                int idx = 1 + 4 * k;
                // Forward planar sheet: slopes UP in y (-h at y0 -> +h at y1)
                a[idx] = m.AppendVertex(new Vector3d(midX - eps, y0, z1 - h + zOff));
                b[idx] = m.AppendVertex(new Vector3d(midX - eps, y1, z1 + h + zOff));
                a[idx + 1] = m.AppendVertex(new Vector3d(midX + eps, y0, z1 - h + zOff));
                b[idx + 1] = m.AppendVertex(new Vector3d(midX + eps, y1, z1 + h + zOff));
                // Backward planar sheet: slopes DOWN in y (+h at y0 -> -h at y1)
                a[idx + 2] = m.AppendVertex(new Vector3d(midX + eps + delta, y0, z1 + h + zOff));
                b[idx + 2] = m.AppendVertex(new Vector3d(midX + eps + delta, y1, z1 - h + zOff));
                a[idx + 3] = m.AppendVertex(new Vector3d(midX - eps - delta, y0, z1 + h + zOff));
                b[idx + 3] = m.AppendVertex(new Vector3d(midX - eps - delta, y1, z1 - h + zOff));
            }
            a[nTop - 1] = m.AppendVertex(new Vector3d(x3, y0, z1));
            b[nTop - 1] = m.AppendVertex(new Vector3d(x3, y1, z1));

            // Bottom (-Z), Left (-X), Right (+X)
            m.AppendTriangle(c0, d0, d3);
            m.AppendTriangle(c0, d3, c3);
            m.AppendTriangle(c0, a[0], b[0]);
            m.AppendTriangle(c0, b[0], d0);
            m.AppendTriangle(c3, d3, b[nTop - 1]);
            m.AppendTriangle(c3, b[nTop - 1], a[nTop - 1]);

            // Top (+Z) pleated ribbon: use opposite diagonals on forward vs backward sheets so every
            // forward/backward pair intersects in 4 triangle pairs.
            for (int i = 0; i < nTop - 1; ++i) {
                bool isBackward = i >= 3 && ((i - 3) % 4 == 0);
                if (isBackward) {
                    m.AppendTriangle(a[i], a[i + 1], b[i]);
                    m.AppendTriangle(a[i + 1], b[i + 1], b[i]);
                } else {
                    m.AppendTriangle(a[i], a[i + 1], b[i + 1]);
                    m.AppendTriangle(a[i], b[i + 1], b[i]);
                }
            }

            // Front (-Y) fan from pFront around loop c0 -> c3 -> a[nTop-1] -> ... -> a[0] -> c0
            m.AppendTriangle(pFront, c0, c3);
            m.AppendTriangle(pFront, c3, a[nTop - 1]);
            for (int i = nTop - 1; i > 0; --i)
                m.AppendTriangle(pFront, a[i], a[i - 1]);
            m.AppendTriangle(pFront, a[0], c0);

            // Back (+Y) fan from pBack around loop d0 -> b[0] -> ... -> b[nTop-1] -> d3 -> d0
            m.AppendTriangle(pBack, d3, d0);
            m.AppendTriangle(pBack, d0, b[0]);
            for (int i = 0; i < nTop - 1; ++i)
                m.AppendTriangle(pBack, b[i], b[i + 1]);
            m.AppendTriangle(pBack, b[nTop - 1], d3);

            return m;
        }

        [Fact]
        public void SelfIntersectionPairCapBailout_RevertsCleanlyWithoutRetrying()
        {
            // Kills mutant M9 (removing or inverting siPairs.Count > SolidBooleanPipeline.FinalCheckPairCap):
            // when attempt 0 has > FinalCheckPairCap self-intersection pairs, the retry loop must bail out
            // immediately without launching retry 1 and revert cleanly to the unsimplified boolean result.
            DMesh3 box = QuadBooleanScenarioShapes.Box(Vector3d.Zero, Vector3d.One, 2);
            int hookCalls = 0;
            var op = new MeshMiteredOffset {
                Mesh = new DMesh3(box),
                Mode = MeshMiteredOffset.OffsetModes.Outward,
                Distance = 0.1,
                MiterLimit = 4.0,
                SafeRounding = true,
                SimplifyFlatRegions = true
            };
            SetAttemptHook(op, (cand, attempt) => {
                hookCalls++;
                DMesh3 bad = MakeOverCapSelfIntersectingBox(cand.CachedBounds, pleats: 75);
                Assert.Equal("self-intersections", MeshRobustRepair.NotCleanReason(bad, checkSelfIntersections: true));
                var pairs = MeshRepairMetrics.SelfIntersectionPairsAtMost(bad, SolidBooleanPipeline.FinalCheckPairCap);
                Assert.True(pairs.Count > SolidBooleanPipeline.FinalCheckPairCap,
                    $"precondition: expected > {SolidBooleanPipeline.FinalCheckPairCap} SI pairs, got {pairs.Count}");
                return bad;
            });
            Assert.True(op.Compute() && op.Status == MeshMiteredOffset.OffsetStatus.Success, op.Error);
            AssertCleanClosedSolid(op.Result, "pair-cap bailout reverted result");
            Assert.True(op.SimplifyReverted, "must revert cleanly when SI pairs exceed FinalCheckPairCap");
            Assert.Equal(1, hookCalls);
            Assert.Equal(0, RetryCount(op));
            Assert.Equal(0, op.SimplifyVerticesRemoved);
        }

        [Fact]
        public void RotatedSphere10x6_SubUlpShifts_StaySimplifiedWithoutRollback()
        {
            DMesh3 sph = PortableRotatedSphere10x6();
            foreach (int ulp in new[] { 0, 1, -1 }) {
                var op = new MeshMiteredOffset {
                    Mesh = ShiftByUlps(sph, ulp),
                    Mode = MeshMiteredOffset.OffsetModes.Outward,
                    Distance = 0.04,
                    MiterLimit = 3.0,
                    SafeRounding = true,
                    SimplifyFlatRegions = true
                };
                Assert.True(op.Compute() && op.Status == MeshMiteredOffset.OffsetStatus.Success,
                    $"ulp={ulp}: {op.Status} {op.Error}");
                AssertCleanClosedSolid(op.Result, $"rotSphere10x6 C1 ulp={ulp}");
                Assert.False(op.SimplifyReverted, $"ulp={ulp}: unexpected full rollback");
                Assert.True(op.SimplifyVerticesRemoved > 300,
                    $"ulp={ulp}: expected > 300 vertices removed, got {op.SimplifyVerticesRemoved}");
                Assert.True(op.Result.TriangleCount <= 550,
                    $"ulp={ulp}: expected <= 550 tris, got {op.Result.TriangleCount}");
            }

            var opLeg = new MeshMiteredOffset {
                Mesh = ShiftByUlps(sph, 0),
                Mode = MeshMiteredOffset.OffsetModes.Outward,
                Distance = 0.04,
                MiterLimit = 3.0,
                SafeRounding = true,
                SimplifyFlatRegions = true
            };
            SetC1Enabled(opLeg, false);
            Assert.True(opLeg.Compute() && opLeg.Status == MeshMiteredOffset.OffsetStatus.Success,
                $"legacy ulp=0: {opLeg.Status} {opLeg.Error}");
            AssertCleanClosedSolid(opLeg.Result, "rotSphere10x6 legacy ulp=0");
            Assert.False(opLeg.SimplifyReverted, "legacy ulp=0: unexpected full rollback");
            Assert.True(opLeg.SimplifyVerticesRemoved > 1200,
                $"legacy ulp=0: expected > 1200 vertices removed, got {opLeg.SimplifyVerticesRemoved}");
            Assert.True(opLeg.Result.TriangleCount <= 550,
                $"legacy ulp=0: expected <= 550 tris, got {opLeg.Result.TriangleCount}");
        }

        static readonly Lazy<(DMesh3 mesh, double vol)> RotSphere10x6Ref = new Lazy<(DMesh3, double)>(() => {
            DMesh3 sph = PortableRotatedSphere10x6();
            var refOp = new MeshMiteredOffset {
                Mesh = sph,
                Mode = MeshMiteredOffset.OffsetModes.Outward,
                Distance = 0.04,
                MiterLimit = 3.0,
                SafeRounding = true,
                SimplifyFlatRegions = true
            };
            Assert.True(refOp.Compute() && refOp.Status == MeshMiteredOffset.OffsetStatus.Success, refOp.Error);
            AssertCleanClosedSolid(refOp.Result, "ref");
            double vol = MeshMeasurements.VolumeArea(refOp.Result, refOp.Result.TriangleIndices(), refOp.Result.GetVertex).x;
            return (refOp.Result, vol);
        });

        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void TargetedLockAndRetry_SimilarityAll_CleanAndPow2BitIdentical(string frameName)
        {
            Similarity frame = Similarity.ByName(frameName);
            const double baseD = 0.04;
            const double ml = 3.0;
            var (refMesh, refVol) = RotSphere10x6Ref.Value;

            DMesh3 sph = PortableRotatedSphere10x6();
            DMesh3 transformed = Invariance.Transformed(sph, frame);
            var op = new MeshMiteredOffset {
                Mesh = transformed,
                Mode = MeshMiteredOffset.OffsetModes.Outward,
                Distance = baseD * frame.Scale,
                MiterLimit = ml,
                SafeRounding = true,
                SimplifyFlatRegions = true
            };
            Assert.True(op.Compute() && op.Status == MeshMiteredOffset.OffsetStatus.Success,
                $"{frame.Name}: {op.Status} {op.Error}");
            AssertCleanClosedSolid(op.Result, frame.Name);
            Assert.False(op.SimplifyReverted, $"{frame.Name}: unexpected full rollback");
            Assert.True(op.Result.TriangleCount <= 650,
                $"{frame.Name}: expected <= 650 tris (vs ~3100 unsimplified), got {op.Result.TriangleCount}");

            DMesh3 mappedBack = Invariance.MappedBack(op.Result, frame);
            if (frame.IsExact) {
                Assert.Equal("", Invariance.Difference(refMesh, mappedBack));
            } else {
                double vol = MeshMeasurements.VolumeArea(mappedBack, mappedBack.TriangleIndices(), mappedBack.GetVertex).x;
                Assert.True(Math.Abs(vol - refVol) <= 1e-4 * refVol,
                    $"{frame.Name}: volume {vol:R} vs ref {refVol:R}");
            }
        }

        [Fact]
        public void TargetedLockAndRetry_DeterminismSerialEqualityReuseAndBudget()
        {
            DMesh3 sph = PortableRotatedSphere10x6();
            DMesh3 box = QuadBooleanScenarioShapes.Box(Vector3d.Zero, Vector3d.One, 2);

            // Parallel reference (legacy corners on sph exercise #2345 targeted lock-and-retry)
            var opPar = new MeshMiteredOffset {
                Mesh = new DMesh3(sph),
                Mode = MeshMiteredOffset.OffsetModes.Outward,
                Distance = 0.04,
                MiterLimit = 3.0
            };
            SetC1Enabled(opPar, false);
            Assert.True(opPar.Compute() && opPar.Status == MeshMiteredOffset.OffsetStatus.Success, opPar.Error);
            AssertCleanClosedSolid(opPar.Result, "parallel");
            Assert.True(RetryCount(opPar) >= 1);

            // Serial must match parallel bit-for-bit
            gParallel.SerialOnThisThread = true;
            var opSer = new MeshMiteredOffset {
                Mesh = new DMesh3(sph),
                Mode = MeshMiteredOffset.OffsetModes.Outward,
                Distance = 0.04,
                MiterLimit = 3.0
            };
            SetC1Enabled(opSer, false);
            try {
                Assert.True(opSer.Compute() && opSer.Status == MeshMiteredOffset.OffsetStatus.Success, opSer.Error);
            } finally {
                gParallel.SerialOnThisThread = false;
            }
            Assert.Equal("", Invariance.Difference(opPar.Result, opSer.Result));
            Assert.Equal(RetryCount(opPar), RetryCount(opSer));

            // Reuse same instance across sph (C1=false) -> box (C1=true, retries reset to 0) -> sph (C1=false, bit-identical)
            var reusable = new MeshMiteredOffset {
                Mesh = new DMesh3(sph),
                Mode = MeshMiteredOffset.OffsetModes.Outward,
                Distance = 0.04,
                MiterLimit = 3.0
            };
            SetC1Enabled(reusable, false);
            Assert.True(reusable.Compute() && reusable.Status == MeshMiteredOffset.OffsetStatus.Success, reusable.Error);
            Assert.Equal("", Invariance.Difference(opPar.Result, reusable.Result));

            reusable.Mesh = new DMesh3(box);
            reusable.Distance = 0.1;
            SetC1Enabled(reusable, true);
            Assert.True(reusable.Compute() && reusable.Status == MeshMiteredOffset.OffsetStatus.Success, reusable.Error);
            AssertCleanClosedSolid(reusable.Result, "reused box");
            Assert.Equal(0, RetryCount(reusable));
            Assert.False(reusable.SimplifyReverted);

            reusable.Mesh = new DMesh3(sph);
            reusable.Distance = 0.04;
            SetC1Enabled(reusable, false);
            Assert.True(reusable.Compute() && reusable.Status == MeshMiteredOffset.OffsetStatus.Success, reusable.Error);
            Assert.Equal("", Invariance.Difference(opPar.Result, reusable.Result));

            // Budget exhaustion during attempt 0: stops safely with work <= budget.
            var tinyBudget = new MeshMiteredOffset {
                Mesh = new DMesh3(sph),
                Mode = MeshMiteredOffset.OffsetModes.Outward,
                Distance = 0.04,
                MiterLimit = 3.0,
                SimplifyWorkBudget = 16
            };
            SetC1Enabled(tinyBudget, false);
            Assert.True(tinyBudget.Compute() && tinyBudget.Status == MeshMiteredOffset.OffsetStatus.Success, tinyBudget.Error);
            AssertCleanClosedSolid(tinyBudget.Result, "tiny budget");
            Assert.True(tinyBudget.SimplifyWorkCount <= 16);
            Assert.Equal(0, RetryCount(tinyBudget));
            Assert.False(tinyBudget.SimplifyReverted);

            // Mid-retry budget exhaustion: capture attempt-0 work via SimplifyResultHook (which bypasses retry),
            // then run with budgets (a) exact attempt-0 work (must not launch retry or increment retries), and
            // (b) attempt-0 work + 16 (enters retry 1, runs out of budget mid-retry, and cleanly sets SimplifyReverted).
            var attempt0Probe = new MeshMiteredOffset {
                Mesh = new DMesh3(sph),
                Mode = MeshMiteredOffset.OffsetModes.Outward,
                Distance = 0.04,
                MiterLimit = 3.0,
                SimplifyResultHook = c => c
            };
            SetC1Enabled(attempt0Probe, false);
            Assert.True(attempt0Probe.Compute() && attempt0Probe.Status == MeshMiteredOffset.OffsetStatus.Success, attempt0Probe.Error);
            long attempt0Work = attempt0Probe.SimplifyWorkCount;
            Assert.True(attempt0Work > 0 && attempt0Work < opPar.SimplifyWorkCount,
                $"expected 0 < attempt0Work ({attempt0Work}) < fullWork ({opPar.SimplifyWorkCount})");

            // (a) Budget equals attempt-0 work: must break before scanning SelfIntersectionPairs or incrementing retries.
            var exactAttempt0Budget = new MeshMiteredOffset {
                Mesh = new DMesh3(sph),
                Mode = MeshMiteredOffset.OffsetModes.Outward,
                Distance = 0.04,
                MiterLimit = 3.0,
                SimplifyWorkBudget = attempt0Work
            };
            SetC1Enabled(exactAttempt0Budget, false);
            Assert.True(exactAttempt0Budget.Compute() && exactAttempt0Budget.Status == MeshMiteredOffset.OffsetStatus.Success, exactAttempt0Budget.Error);
            AssertCleanClosedSolid(exactAttempt0Budget.Result, "exact attempt0 budget");
            Assert.True(exactAttempt0Budget.SimplifyWorkCount <= attempt0Work);
            Assert.Equal(0, RetryCount(exactAttempt0Budget));
            Assert.True(exactAttempt0Budget.SimplifyReverted);
            Assert.Equal(0, exactAttempt0Budget.SimplifyVerticesRemoved);

            // (b) Budget allows retry 1 to start (remBudget = 16) but exhausts inside retry 1's patch build:
            // kills remBudget = budget, totalWork = workCount, and missing SimplifyReverted rollback on retry abort.
            long midRetryCap = attempt0Work + 16;
            var midRetryBudget = new MeshMiteredOffset {
                Mesh = new DMesh3(sph),
                Mode = MeshMiteredOffset.OffsetModes.Outward,
                Distance = 0.04,
                MiterLimit = 3.0,
                SimplifyWorkBudget = midRetryCap
            };
            SetC1Enabled(midRetryBudget, false);
            Assert.True(midRetryBudget.Compute() && midRetryBudget.Status == MeshMiteredOffset.OffsetStatus.Success, midRetryBudget.Error);
            AssertCleanClosedSolid(midRetryBudget.Result, "mid-retry budget");
            Assert.True(midRetryBudget.SimplifyWorkCount > attempt0Work && midRetryBudget.SimplifyWorkCount <= midRetryCap,
                $"work {midRetryBudget.SimplifyWorkCount} expected in ({attempt0Work}, {midRetryCap}]");
            Assert.Equal(1, RetryCount(midRetryBudget));
            Assert.True(midRetryBudget.SimplifyReverted, "retry aborting out of budget must mark SimplifyReverted");
            Assert.Equal(0, midRetryBudget.SimplifyVerticesRemoved);
        }

        // Tagged Slow because Remesh 997324 + 19k-triangle MiteredOffset runs ~5-7 s per case on 2-core CI runners.
        [Theory, Trait("Category", "Slow")]
        [InlineData(0)]
        [InlineData(1)]
        [InlineData(-1)]
        public void Sphere3_16_SubUlpShifts_SimplifyCleanlyWithoutAllOrNothingRollback(int ulpShift)
        {
            // Issue #2345 reported probe: sphere 3 16 | Remesh 997324 | MiteredOffset 664940 produces 4-8 localized
            // candidate self-intersections out of ~4060 simplified triangles and rolled back all-or-nothing to
            // ~19100 triangles (4.7x swing across +-1 ULP shifts). With bounded targeted lock-and-retry, only the
            // offending 1-ring neighborhoods stay locked and the simplified mesh stays clean at ~4060-4200 triangles.
            // (Retry count is not pinned here because ScenarioInputs.BumpySphere uses system libm trig, which can
            // differ by 1 ULP on Windows CRT; retry count is pinned on PortableMath rotSphere10x6 above.)
            DMesh3 input = ShiftByUlps(Sphere3_16Input.Value, ulpShift);
            var (d, ml) = Sphere3_16Params(input);
            var op = new MeshMiteredOffset {
                Mesh = input,
                Mode = MeshMiteredOffset.OffsetModes.Outward,
                Distance = d,
                MiterLimit = ml,
                SafeRounding = true,
                SimplifyFlatRegions = true
            };
            Assert.True(op.Compute() && op.Status == MeshMiteredOffset.OffsetStatus.Success,
                $"ulp={ulpShift}: {op.Status} {op.Error}");
            AssertCleanClosedSolid(op.Result, $"sphere3_16 ulp={ulpShift}");
            Assert.False(op.SimplifyReverted, $"ulp={ulpShift}: unexpected full rollback");
            Assert.True(op.SimplifyVerticesRemoved > 5000,
                $"ulp={ulpShift}: expected > 5000 redundant vertices removed, got {op.SimplifyVerticesRemoved}");
            Assert.InRange(op.Result.TriangleCount, 3500, 5500);
        }
    }
}
