using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// TerrainSafetyLines.DistanceGuaranteed (#1833): Success says the lines were drawn, not that they keep the distance. The flag does:
    /// true for Horizontal, for Guaranteed only if Certified, never for AlongSurface (not even with the MeasureAlongSurface measurement).
    /// </summary>
    public class TerrainSafetyDistanceGuaranteedTests
    {
        // a flat n x n grid of 1 m cells, the source at the centre vertex
        static DMesh3 Flat(int n, out int v0)
        {
            var m = new DMesh3();
            for (int j = 0; j < n; ++j) for (int i = 0; i < n; ++i) m.AppendVertex(new Vector3d(i, j, 0));
            for (int j = 0; j + 1 < n; ++j)
                for (int i = 0; i + 1 < n; ++i) { int p = j * n + i; m.AppendTriangle(p, p + 1, p + n + 1); m.AppendTriangle(p, p + n + 1, p + n); }
            v0 = (n / 2) * n + n / 2;
            return m;
        }

        // the #1833 terrain (a rough 81 x 81 grid), where Guaranteed is not certified by default
        static DMesh3 Rough(out int v0)
        {
            var rnd = new Random(5);
            double a = rnd.NextDouble() * 6, b = rnd.NextDouble() * 6, c = rnd.NextDouble() * 6;
            int n = 81; var m = new DMesh3();
            for (int j = 0; j < n; ++j) for (int i = 0; i < n; ++i) m.AppendVertex(new Vector3d(i, j, 3 * Math.Sin(.9 * i + a) * Math.Cos(.8 * j + b) + 1.5 * Math.Sin(2.1 * i + 1.3 * j + c)));
            for (int j = 0; j + 1 < n; ++j)
                for (int i = 0; i + 1 < n; ++i) { int p = j * n + i; m.AppendTriangle(p, p + 1, p + n + 1); m.AppendTriangle(p, p + n + 1, p + n); }
            v0 = (n / 2) * n + n / 2;
            return m;
        }

        static TerrainSafetyLines Make(DMesh3 t, int v0, double d, TerrainSafetyLines.Modes mode, double scale = 1)
        {
            var sl = new TerrainSafetyLines(t, new[] { new List<Vector3d> { t.GetVertex(v0) } }, d) { Mode = mode };
            sl.Tolerance = 0.01 * scale; sl.ExcessTolerance = double.PositiveInfinity;
            return sl;
        }

        [Fact]
        public void Horizontal_IsGuaranteed()
        {
            DMesh3 t = Flat(21, out int v0);
            var sl = Make(t, v0, 5, TerrainSafetyLines.Modes.Horizontal);
            Assert.True(sl.Compute());
            Assert.NotEmpty(sl.Lines);
            Assert.True(sl.DistanceGuaranteed);
        }

        [Fact]
        public void Guaranteed_IsGuaranteedOnlyIfCertified()
        {
            DMesh3 t = Flat(21, out int v0);
            var sl = Make(t, v0, 5, TerrainSafetyLines.Modes.Guaranteed);
            Assert.True(sl.Compute());
            Assert.True(sl.Certified);
            Assert.True(sl.DistanceGuaranteed);
            // the #1833 terrain with the default ExcessTolerance: Success, not certified, no guarantee (the safe side holds: MinLineDistance >= SafetyDistance)
            DMesh3 rough = Rough(out int r0);
            var rl = new TerrainSafetyLines(rough, new[] { new List<Vector3d> { rough.GetVertex(r0) } }, 5) { Mode = TerrainSafetyLines.Modes.Guaranteed };
            Assert.True(rl.Compute());
            Assert.Equal(TerrainSafetyLines.Statuses.Success, rl.Status);
            Assert.False(rl.Certified);
            Assert.False(rl.DistanceGuaranteed);
            Assert.True(rl.MinLineDistance >= 5);
        }

        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void AlongSurface_IsNeverGuaranteed_AlsoWithTheMeasurement(bool measure)
        {
            DMesh3 rough = Rough(out int v0);
            var sl = new TerrainSafetyLines(rough, new[] { new List<Vector3d> { rough.GetVertex(v0) } }, 12.0) { Mode = TerrainSafetyLines.Modes.AlongSurface, MeasureAlongSurface = measure };
            Assert.True(sl.Compute());
            Assert.Equal(TerrainSafetyLines.Statuses.Success, sl.Status);
            Assert.NotEmpty(sl.Lines);
            Assert.False(sl.DistanceGuaranteed);
            if (measure) Assert.True(sl.AlongSurfaceMeasured && sl.LinePointsBelowSafetyDistance > 0);   // the #1833 repro: lines inside the distance
        }

        [Fact]
        public void AlongSurface_OnAFlatMesh_IsNeverGuaranteed()
        {
            // a flat plane, where the measurement finds the line a little inside the distance too: still false when it finds none
            DMesh3 flat = Flat(41, out int f0);
            var fl = new TerrainSafetyLines(flat, new[] { new List<Vector3d> { flat.GetVertex(f0) } }, 6.0) { Mode = TerrainSafetyLines.Modes.AlongSurface, MeasureAlongSurface = true, SafetyMargin = 3 };
            Assert.True(fl.Compute());
            Assert.False(fl.DistanceGuaranteed);
        }

        [Fact]
        public void Flag_FollowsTheLastCompute()
        {
            DMesh3 t = Flat(21, out int v0);
            var sl = Make(t, v0, 5, TerrainSafetyLines.Modes.Horizontal);
            Assert.False(sl.DistanceGuaranteed);        // before Compute
            Assert.True(sl.Compute()); Assert.True(sl.DistanceGuaranteed);
            Assert.True(sl.Compute()); Assert.True(sl.DistanceGuaranteed);      // twice
            sl.Mode = TerrainSafetyLines.Modes.AlongSurface;
            Assert.True(sl.Compute()); Assert.False(sl.DistanceGuaranteed);     // another mode
            sl.Mode = TerrainSafetyLines.Modes.Horizontal;
            Assert.True(sl.Compute()); Assert.True(sl.DistanceGuaranteed);
            sl.SafetyDistance = -1;                                             // an invalid Compute clears it
            Assert.False(sl.Compute());
            Assert.False(sl.DistanceGuaranteed);
            // Guaranteed with RequireCertified that fails (the rough terrain): no flag
            DMesh3 rough = Rough(out int r0);
            var rl = new TerrainSafetyLines(rough, new[] { new List<Vector3d> { rough.GetVertex(r0) } }, 5) { Mode = TerrainSafetyLines.Modes.Guaranteed, RequireCertified = true };
            Assert.False(rl.Compute());
            Assert.Equal(TerrainSafetyLines.Statuses.NotCertified, rl.Status);
            Assert.False(rl.DistanceGuaranteed);
        }

        public static IEnumerable<object[]> Frames() => Similarity.Names();

        // the flat plane in every frame: the flag of each mode is the same (rotated planes tilt, the distance is measured on them)
        [Theory]
        [MemberData(nameof(Frames))]
        public void Flag_IsInvariantUnderSimilarities(string name)
        {
            Similarity s = Similarity.ByName(name);
            DMesh3 t = Flat(21, out int v0);
            DMesh3 moved = Invariance.Transformed(t, s);
            foreach (var mode in new[] { TerrainSafetyLines.Modes.Horizontal, TerrainSafetyLines.Modes.Guaranteed, TerrainSafetyLines.Modes.AlongSurface }) {
                var a = Make(t, v0, 5, mode);
                var b = Make(moved, v0, 5 * s.Scale, mode, s.Scale);
                Assert.True(a.Compute());
                bool ok = b.Compute();
                if (!ok) { Assert.False(b.DistanceGuaranteed); continue; }   // (a frame that rounds the terrain too far is refused, with no flag)
                Assert.Equal(a.DistanceGuaranteed, b.DistanceGuaranteed);
                Assert.Equal(mode != TerrainSafetyLines.Modes.AlongSurface, b.DistanceGuaranteed);
            }
        }

        [Fact]
        public void UnsplitEdge_TwoTrianglePouch_RefusesWithNotCertifiedAndReason()
        {
            // A closed two-triangle pouch where SplitEdge always returns Failed_InvalidNeighbourhood:
            // Horizontal mode previously ignored the failed splits and returned Success + DistanceGuaranteed = true
            // with chords cutting well inside SafetyDistance - Tolerance (#4691).
            var pouch = new DMesh3();
            pouch.AppendVertex(new Vector3d(0, 0, 0));
            pouch.AppendVertex(new Vector3d(20, 0, 0));
            pouch.AppendVertex(new Vector3d(0, 20, 0));
            pouch.AppendTriangle(0, 1, 2);
            pouch.AppendTriangle(0, 2, 1);

            // 1. Horizontal mode: chord cuts to distance ~0.707 < 1.0 - 0.01 -> NotCertified, DistanceGuaranteed = false.
            var sl = new TerrainSafetyLines(pouch, new[] { new List<Vector3d> { new Vector3d(0, 0, 0) } }, 1.0) {
                Mode = TerrainSafetyLines.Modes.Horizontal,
                Tolerance = 0.01
            };
            Assert.False(sl.Compute());
            Assert.Equal(TerrainSafetyLines.Statuses.NotCertified, sl.Status);
            Assert.False(sl.DistanceGuaranteed);
            Assert.NotEmpty(sl.Lines); // kept for inspection
            Assert.Contains("Failed_InvalidNeighbourhood", sl.Error);

            // 2. Horizontal mode: source strictly inside the unsplit pouch (all 3 vertices > 1.0 away -> missed contour).
            var slMissed = new TerrainSafetyLines(pouch, new[] { new List<Vector3d> { new Vector3d(5, 5, 0) } }, 1.0) {
                Mode = TerrainSafetyLines.Modes.Horizontal,
                Tolerance = 0.01
            };
            Assert.False(slMissed.Compute());
            Assert.Equal(TerrainSafetyLines.Statuses.NotCertified, slMissed.Status);
            Assert.False(slMissed.DistanceGuaranteed);
            Assert.Contains("Failed_InvalidNeighbourhood", slMissed.Error);

            // 3. Guaranteed mode: cites Failed_InvalidNeighbourhood (not "internal error") and refuses missed contours.
            var slG = new TerrainSafetyLines(pouch, new[] { new List<Vector3d> { new Vector3d(0, 0, 0) } }, 1.0) {
                Mode = TerrainSafetyLines.Modes.Guaranteed,
                Tolerance = 0.01
            };
            Assert.False(slG.Compute());
            Assert.Equal(TerrainSafetyLines.Statuses.NotCertified, slG.Status);
            Assert.False(slG.DistanceGuaranteed);
            Assert.Contains("Failed_InvalidNeighbourhood", slG.Error);
            Assert.DoesNotContain("internal error", slG.Error);

            var slGMissed = new TerrainSafetyLines(pouch, new[] { new List<Vector3d> { new Vector3d(5, 5, 0) } }, 1.0) {
                Mode = TerrainSafetyLines.Modes.Guaranteed,
                Tolerance = 0.01
            };
            Assert.False(slGMissed.Compute());
            Assert.Equal(TerrainSafetyLines.Statuses.NotCertified, slGMissed.Status);
            Assert.False(slGMissed.DistanceGuaranteed);
            Assert.Contains("Failed_InvalidNeighbourhood", slGMissed.Error);

            // 4. Reuse on a valid terrain clears unsplit-edge state and succeeds cleanly on the same instance.
            DMesh3 flat = Flat(21, out _);
            sl.Terrain = flat;
            Assert.True(sl.Compute(), sl.Error);
            Assert.Equal(TerrainSafetyLines.Statuses.Success, sl.Status);
            Assert.True(sl.DistanceGuaranteed);
            Assert.Null(sl.Error);
        }

        [Fact]
        public void HighValenceHub_AlternateEdgeSplitUnblocksRefinement_KeepsHorizontalDistance()
        {
            // Hub vertex 0 has 32,765 incident triangles (rawRefCount == 32,766 > 32,764), so SplitEdge on the long
            // rim edge (a, b) opposite vertex 0 initially fails with Failed_HitValenceLimit. Splitting another edge of
            // triangle (0, a, b) replaces vertex 0 with a low-valence midpoint, unblocking (a, b) so the safety distance holds.
            var mesh = new DMesh3();
            int hub = mesh.AppendVertex(new Vector3d(0, 0, 0));
            int va = mesh.AppendVertex(new Vector3d(2, -5, 0));
            int vb = mesh.AppendVertex(new Vector3d(2, 5, 0));
            mesh.AppendTriangle(hub, va, vb);

            const int fanTris = 32764; // total triangles on hub = 32765 (rawRefCount = 32766)
            int prev = vb;
            for (int i = 1; i < fanTris; ++i) {
                double ang = 0.5 * Math.PI + Math.PI * i / fanTris;
                int v = mesh.AppendVertex(new Vector3d(2.0 * Math.Cos(ang), 5.0 * Math.Sin(ang), 0));
                mesh.AppendTriangle(hub, prev, v);
                prev = v;
            }
            mesh.AppendTriangle(hub, prev, va);

            int rimEdge = mesh.FindEdge(va, vb);
            Assert.True(rimEdge >= 0);
            Assert.Equal(MeshResult.Failed_HitValenceLimit, new DMesh3(mesh).SplitEdge(rimEdge, out _));

            Vector3d source = new Vector3d(2, 0, 0);
            const double D = 0.5;
            const double tol = 0.01;
            var sl = new TerrainSafetyLines(mesh, new[] { new List<Vector3d> { source } }, D) {
                Mode = TerrainSafetyLines.Modes.Horizontal,
                Tolerance = tol
            };
            Assert.True(sl.Compute(), sl.Error);
            Assert.Equal(TerrainSafetyLines.Statuses.Success, sl.Status);
            Assert.True(sl.DistanceGuaranteed);
            Assert.NotEmpty(sl.Lines);

            // Verify every line point lies on radius D and every chord stays >= D - tol from the source.
            foreach (var line in sl.Lines) {
                for (int i = 0; i < line.Count; ++i)
                    Assert.InRange(Math.Abs(line[i].xy.Distance(source.xy) - D), 0.0, 1e-6);
                for (int i = 0; i + 1 < line.Count; ++i) {
                    double segDist = Math.Sqrt(new Segment2d(line[i].xy, line[i + 1].xy).DistanceSquared(source.xy));
                    Assert.True(segDist >= D - tol - 1e-9, $"chord too close: {segDist} < {D - tol}");
                }
            }
        }

        static DMesh3 MakePouch(Vector3d a, Vector3d b, Vector3d c)
        {
            var m = new DMesh3();
            m.AppendVertex(a);
            m.AppendVertex(b);
            m.AppendVertex(c);
            m.AppendTriangle(0, 1, 2);
            m.AppendTriangle(0, 2, 1);
            return m;
        }

        [Theory]
        [InlineData(TerrainSafetyLines.Modes.Horizontal)]
        [InlineData(TerrainSafetyLines.Modes.Guaranteed)]
        public void UnsplitEdge_SecondSourceInCutTriangle_RefusesInBothModes(TerrainSafetyLines.Modes mode)
        {
            // Case (a): doubled triangle on (0,0,0), (20,2,0), (20,-2,0), SafetyDistance 1, Tolerance 0.05.
            // A second source at (0,0,0) draws a contour near corner 0 while leaving the rest of the unsplit triangle
            // outside; the safe part still contains (15,0,0) or (15,1.5,0) and must refuse with NotCertified.
            DMesh3 pouch = MakePouch(new Vector3d(0, 0, 0), new Vector3d(20, 2, 0), new Vector3d(20, -2, 0));
            foreach (Vector3d target in new[] { new Vector3d(15, 0, 0), new Vector3d(15, 1.5, 0) }) {
                var alone = new TerrainSafetyLines(pouch, new[] { new List<Vector3d> { target } }, 1.0) {
                    Mode = mode,
                    Tolerance = 0.05
                };
                Assert.False(alone.Compute());
                Assert.Equal(TerrainSafetyLines.Statuses.NotCertified, alone.Status);
                Assert.False(alone.DistanceGuaranteed);
                Assert.Contains("Failed_InvalidNeighbourhood", alone.Error);

                var withCorner = new TerrainSafetyLines(pouch, new[] {
                    new List<Vector3d> { target },
                    new List<Vector3d> { new Vector3d(0, 0, 0) }
                }, 1.0) {
                    Mode = mode,
                    Tolerance = 0.05
                };
                Assert.False(withCorner.Compute());
                Assert.Equal(TerrainSafetyLines.Statuses.NotCertified, withCorner.Status);
                Assert.False(withCorner.DistanceGuaranteed);
                Assert.NotEmpty(withCorner.Lines);
                Assert.Contains("Failed_InvalidNeighbourhood", withCorner.Error);
            }
        }

        [Fact]
        public void UnsplitEdge_SafePartThreshold_UsesPromisedDistanceNotContourLevel()
        {
            // Case (b): pouch (0,0,0), (20,0,0), (0,20,0), SafetyDistance 1, Tolerance 0.01,
            // source at (10,10,0) + d * (1,1,0)/sqrt(2) at exact distance d from the unsplit hypotenuse.
            DMesh3 pouch = MakePouch(new Vector3d(0, 0, 0), new Vector3d(20, 0, 0), new Vector3d(0, 20, 0));
            Vector3d mid = new Vector3d(10, 10, 0);
            Vector3d dir = new Vector3d(1, 1, 0) / Math.Sqrt(2.0);

            foreach (double d in new[] { 0.9905, 0.995, 0.9999 }) {
                var sl = new TerrainSafetyLines(pouch, new[] { new List<Vector3d> { mid + d * dir } }, 1.0) {
                    Mode = TerrainSafetyLines.Modes.Horizontal,
                    Tolerance = 0.01
                };
                Assert.True(sl.Compute(), $"Horizontal d={d}: {sl.Error}");
                Assert.Equal(TerrainSafetyLines.Statuses.Success, sl.Status);
                Assert.True(sl.DistanceGuaranteed);
            }
            {
                var sl = new TerrainSafetyLines(pouch, new[] { new List<Vector3d> { mid + 0.98 * dir } }, 1.0) {
                    Mode = TerrainSafetyLines.Modes.Horizontal,
                    Tolerance = 0.01
                };
                Assert.False(sl.Compute());
                Assert.Equal(TerrainSafetyLines.Statuses.NotCertified, sl.Status);
                Assert.False(sl.DistanceGuaranteed);
            }
            // Infinite Tolerance in Horizontal uses minAllowed = 0.5 * sqrt(3) * D (~0.8660254).
            {
                var slOk = new TerrainSafetyLines(pouch, new[] { new List<Vector3d> { mid + 0.87 * dir } }, 1.0) {
                    Mode = TerrainSafetyLines.Modes.Horizontal,
                    Tolerance = double.PositiveInfinity
                };
                Assert.True(slOk.Compute(), slOk.Error);
                Assert.True(slOk.DistanceGuaranteed);

                var slBad = new TerrainSafetyLines(pouch, new[] { new List<Vector3d> { mid + 0.86 * dir } }, 1.0) {
                    Mode = TerrainSafetyLines.Modes.Horizontal,
                    Tolerance = double.PositiveInfinity
                };
                Assert.False(slBad.Compute());
                Assert.Equal(TerrainSafetyLines.Statuses.NotCertified, slBad.Status);
                Assert.False(slBad.DistanceGuaranteed);
            }

            foreach (double d in new[] { 1.0001, 1.005, 1.0099 }) {
                var sl = new TerrainSafetyLines(pouch, new[] { new List<Vector3d> { mid + d * dir } }, 1.0) {
                    Mode = TerrainSafetyLines.Modes.Guaranteed,
                    Tolerance = 0.01
                };
                Assert.True(sl.Compute(), $"Guaranteed d={d}: {sl.Error}");
                Assert.Equal(TerrainSafetyLines.Statuses.Success, sl.Status);
                Assert.True(sl.Certified);
                Assert.True(sl.DistanceGuaranteed);
            }
            {
                var sl = new TerrainSafetyLines(pouch, new[] { new List<Vector3d> { mid + 0.995 * dir } }, 1.0) {
                    Mode = TerrainSafetyLines.Modes.Guaranteed,
                    Tolerance = 0.01
                };
                Assert.False(sl.Compute());
                Assert.Equal(TerrainSafetyLines.Statuses.NotCertified, sl.Status);
                Assert.False(sl.DistanceGuaranteed);
            }
        }

        [Fact]
        public void UnsplitEdge_SafePartThreshold_AtMapCoordinates()
        {
            // Case (c): Case (b) shifted to UTM coordinates (632000, 5712000), with d >= 0.001 away from each limit.
            Vector3d shift = new Vector3d(632000.0, 5712000.0, 0.0);
            DMesh3 pouch = MakePouch(shift, shift + new Vector3d(20, 0, 0), shift + new Vector3d(0, 20, 0));
            Vector3d mid = shift + new Vector3d(10, 10, 0);
            Vector3d dir = new Vector3d(1, 1, 0) / Math.Sqrt(2.0);

            foreach (double d in new[] { 0.991, 0.995, 0.999 }) {
                var sl = new TerrainSafetyLines(pouch, new[] { new List<Vector3d> { mid + d * dir } }, 1.0) {
                    Mode = TerrainSafetyLines.Modes.Horizontal,
                    Tolerance = 0.01
                };
                Assert.True(sl.Compute(), $"UTM Horizontal d={d}: {sl.Error}");
                Assert.Equal(TerrainSafetyLines.Statuses.Success, sl.Status);
                Assert.True(sl.DistanceGuaranteed);
            }
            foreach (double d in new[] { 0.98, 0.989 }) {
                var sl = new TerrainSafetyLines(pouch, new[] { new List<Vector3d> { mid + d * dir } }, 1.0) {
                    Mode = TerrainSafetyLines.Modes.Horizontal,
                    Tolerance = 0.01
                };
                Assert.False(sl.Compute());
                Assert.Equal(TerrainSafetyLines.Statuses.NotCertified, sl.Status);
                Assert.False(sl.DistanceGuaranteed);
            }

            foreach (double d in new[] { 1.001, 1.005, 1.009 }) {
                var sl = new TerrainSafetyLines(pouch, new[] { new List<Vector3d> { mid + d * dir } }, 1.0) {
                    Mode = TerrainSafetyLines.Modes.Guaranteed,
                    Tolerance = 0.01
                };
                Assert.True(sl.Compute(), $"UTM Guaranteed d={d}: {sl.Error}");
                Assert.Equal(TerrainSafetyLines.Statuses.Success, sl.Status);
                Assert.True(sl.Certified);
                Assert.True(sl.DistanceGuaranteed);
            }
            foreach (double d in new[] { 0.995, 0.999 }) {
                var sl = new TerrainSafetyLines(pouch, new[] { new List<Vector3d> { mid + d * dir } }, 1.0) {
                    Mode = TerrainSafetyLines.Modes.Guaranteed,
                    Tolerance = 0.01
                };
                Assert.False(sl.Compute());
                Assert.Equal(TerrainSafetyLines.Statuses.NotCertified, sl.Status);
                Assert.False(sl.DistanceGuaranteed);
            }
        }
    }
}
