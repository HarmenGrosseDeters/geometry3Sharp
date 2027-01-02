using System;
using System.Collections.Generic;
using System.Linq;
using System.Threading.Tasks;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Regression tests for hull-domain exterior sliver peeling on <see cref="QualityMesh2"/> (issue #4502, decision D13).
    /// Uses only the pre-existing public API so every defect test compiles and fails on <c>origin/master</c>.
    /// </summary>
    public class QualityMesh2HullSliverTests
    {
        static double MinTriangleAngleDeg(Vector2d a, Vector2d b, Vector2d c)
        {
            double l0 = (b - c).LengthSquared, l1 = (c - a).LengthSquared, l2 = (a - b).LengthSquared;
            double cross = Math.Abs((b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x));
            double s0 = cross / Math.Sqrt(l1 * l2);
            double s1 = cross / Math.Sqrt(l0 * l2);
            double s2 = cross / Math.Sqrt(l0 * l1);
            double sMin = Math.Min(s0, Math.Min(s1, s2));
            return Math.Asin(Math.Max(0.0, Math.Min(1.0, sMin))) * (180.0 / Math.PI);
        }

        static double MaxTriangleAngleDeg(Vector2d a, Vector2d b, Vector2d c)
        {
            double Ang(Vector2d p, Vector2d q, Vector2d r)
            {
                Vector2d u = q - p, v = r - p;
                double d = u.Dot(v) / Math.Sqrt(u.LengthSquared * v.LengthSquared);
                return Math.Acos(Math.Max(-1.0, Math.Min(1.0, d))) * (180.0 / Math.PI);
            }
            return Math.Max(Ang(a, b, c), Math.Max(Ang(b, c, a), Ang(c, a, b)));
        }

        static void AssertCleanMesh(ConstrainedMesh2 mesh, double minAngleDeg = 20.0)
        {
            Assert.NotNull(mesh);
            Assert.True(mesh.TriangleCount > 0, "expected non-empty mesh");
            for (int i = 0; i < mesh.Vertices.Count; ++i) {
                Vector2d v = mesh.Vertices[i];
                Assert.True(!double.IsNaN(v.x) && !double.IsInfinity(v.x) && !double.IsNaN(v.y) && !double.IsInfinity(v.y), "non-finite vertex " + i);
            }
            var exempted = new HashSet<int>(mesh.InputAngleExemptedTriangles);
            Assert.Equal(mesh.BadTriangles.Count, exempted.Count);
            for (int t = 0; t < mesh.TriangleCount; ++t) {
                var tri = mesh.Triangles[t];
                Vector2d a = mesh.Vertices[tri.a], b = mesh.Vertices[tri.b], c = mesh.Vertices[tri.c];
                Assert.True(ExactPredicates.Orient2d(a, b, c) > 0, "non-positive triangle " + t);
                if (!exempted.Contains(t)) {
                    double ang = MinTriangleAngleDeg(a, b, c);
                    Assert.True(ang >= minAngleDeg - 1e-6, $"unexempted triangle {t} has min angle {ang:F4} < {minAngleDeg}");
                }
            }
        }

        /// <summary>Closed square [0,100]^2 given as plain Points+Segments with a float32-jittered bottom side (y = 1e-4, L/h = 1e6).</summary>
        internal static ConstrainedMesh2Input JitteredFlatSideInput()
        {
            var input = new ConstrainedMesh2Input();
            input.Points.Add(new Vector2d(0, 0));
            input.Points.Add(new Vector2d(25, 1e-4));
            input.Points.Add(new Vector2d(50, 2e-4));
            input.Points.Add(new Vector2d(75, 1e-4));
            input.Points.Add(new Vector2d(100, 0));
            input.Points.Add(new Vector2d(100, 100));
            input.Points.Add(new Vector2d(0, 100));
            int n = input.Points.Count;
            for (int i = 0; i < n; ++i)
                input.Segments.Add(new Mesh2Segment(i, (i + 1) % n));
            return input;
        }

        /// <summary>Two-prong fork given as plain Points+Segments: top hull chord bridges a deep slot and skips a non-incident 1e-4 step on each prong.</summary>
        internal static ConstrainedMesh2Input BridgeAcrossForkInput()
        {
            var input = new ConstrainedMesh2Input();
            input.Points.Add(new Vector2d(0, 0));
            input.Points.Add(new Vector2d(100, 0));
            input.Points.Add(new Vector2d(100, 100));
            input.Points.Add(new Vector2d(85, 100 - 1e-4));
            input.Points.Add(new Vector2d(70, 100 - 2e-4));
            input.Points.Add(new Vector2d(70, 40));
            input.Points.Add(new Vector2d(30, 40));
            input.Points.Add(new Vector2d(30, 100 - 2e-4));
            input.Points.Add(new Vector2d(15, 100 - 1e-4));
            input.Points.Add(new Vector2d(0, 100));
            int n = input.Points.Count;
            for (int i = 0; i < n; ++i)
                input.Segments.Add(new Mesh2Segment(i, (i + 1) % n));
            return input;
        }

        /// <summary>Curved circular rim with four multi-segment shallow inward chordal bays (L/h > 20,000) given as plain Points+Segments.</summary>
        internal static ConstrainedMesh2Input CurvedRimInput()
        {
            var input = new ConstrainedMesh2Input();
            const int n = 60;
            const double r = 50.0;
            var pts = new Vector2d[n];
            for (int i = 0; i < n; ++i) {
                double theta = 2.0 * Math.PI * i / n;
                pts[i] = new Vector2d(r * Math.Cos(theta), r * Math.Sin(theta));
            }
            // Four shallow multi-segment bays recessed slightly inside the chord (k-1) -> (k+3)
            foreach (int k in new[] { 4, 19, 34, 49 }) {
                Vector2d a = pts[k - 1], b = pts[k + 3];
                Vector2d dir = (b - a).Normalized;
                Vector2d inward = new Vector2d(-dir.y, dir.x); // CCW ring: left of a -> b points inward
                pts[k] = a + 0.25 * (b - a) + 2e-4 * inward;
                pts[k + 1] = a + 0.50 * (b - a) + 3e-4 * inward;
                pts[k + 2] = a + 0.75 * (b - a) + 2e-4 * inward;
            }
            input.Points.AddRange(pts);
            for (int i = 0; i < n; ++i)
                input.Segments.Add(new Mesh2Segment(i, (i + 1) % n));
            return input;
        }

        /// <summary>Open polyline (not a closed loop) with a non-incident exterior hull strip along the open base (L/h = 5e5) and an open segment on the right hull.</summary>
        internal static ConstrainedMesh2Input OpenOutlineWithStripInput()
        {
            var input = new ConstrainedMesh2Input();
            input.Points.Add(new Vector2d(0, 0));
            input.Points.Add(new Vector2d(25, 1e-4));
            input.Points.Add(new Vector2d(50, 2e-4));
            input.Points.Add(new Vector2d(75, 1e-4));
            input.Points.Add(new Vector2d(100, 0));
            input.Points.Add(new Vector2d(50, 60));
            input.Points.Add(new Vector2d(25, 35));
            input.Segments.Add(new Mesh2Segment(0, 1));
            input.Segments.Add(new Mesh2Segment(1, 2));
            input.Segments.Add(new Mesh2Segment(2, 3));
            input.Segments.Add(new Mesh2Segment(3, 4));
            input.Segments.Add(new Mesh2Segment(4, 5)); // open segment lying on the hull
            input.Segments.Add(new Mesh2Segment(5, 6));
            return input;
        }

        /// <summary>Closed square [0,100]^2 given as plain Points+Segments with a thin double wall (gap 5e-4, L/h = 1.6e5) strictly inside.</summary>
        internal static ConstrainedMesh2Input ThinDoubleWallInsideInput(bool alsoWithExteriorSliver = false)
        {
            var input = new ConstrainedMesh2Input();
            if (alsoWithExteriorSliver) {
                input.Points.Add(new Vector2d(0, 0));
                input.Points.Add(new Vector2d(50, 1e-4));
                input.Points.Add(new Vector2d(100, 0));
                input.Points.Add(new Vector2d(100, 100));
                input.Points.Add(new Vector2d(0, 100));
                for (int i = 0; i < 5; ++i) input.Segments.Add(new Mesh2Segment(i, (i + 1) % 5));
            } else {
                input.Points.Add(new Vector2d(0, 0));
                input.Points.Add(new Vector2d(100, 0));
                input.Points.Add(new Vector2d(100, 100));
                input.Points.Add(new Vector2d(0, 100));
                for (int i = 0; i < 4; ++i) input.Segments.Add(new Mesh2Segment(i, (i + 1) % 4));
            }
            int b = input.Points.Count;
            input.Points.Add(new Vector2d(10, 50));
            input.Points.Add(new Vector2d(90, 50));
            input.Points.Add(new Vector2d(10, 50.0005));
            input.Points.Add(new Vector2d(90, 50.0005));
            input.Segments.Add(new Mesh2Segment(b, b + 1));
            input.Segments.Add(new Mesh2Segment(b + 2, b + 3));
            return input;
        }

        [Fact]
        public void JitteredFlatSide_PlainSegments_ReachesAngleGoal()
        {
            var input = JitteredFlatSideInput();
            QualityMesh2.Refiner.CheckTagsForTests = true;
            try {
                var res = new QualityMesh2 { MinAngle = 20, SteinerLimit = 4000 }.Compute(input);
                Assert.Equal(Triangulation2Status.Success, res.Status);
                Assert.False(res.Mesh.SteinerLimitReached);
                Assert.Contains(res.Diagnostics, d => d.IndexOf("hull slivers peeled", StringComparison.OrdinalIgnoreCase) >= 0);
                AssertCleanMesh(res.Mesh, 20.0);
            } finally {
                QualityMesh2.Refiner.CheckTagsForTests = false;
            }
        }

        [Fact]
        public void BridgeAcrossFork_PlainSegments_ReachesAngleGoal_AndKeepsSlot()
        {
            var input = BridgeAcrossForkInput();
            QualityMesh2.Refiner.CheckTagsForTests = true;
            try {
                var res = new QualityMesh2 { MinAngle = 20, SteinerLimit = 4000 }.Compute(input);
                Assert.Equal(Triangulation2Status.Success, res.Status);
                Assert.False(res.Mesh.SteinerLimitReached);
                Assert.Contains(res.Diagnostics, d => d.IndexOf("hull slivers peeled", StringComparison.OrdinalIgnoreCase) >= 0);
                AssertCleanMesh(res.Mesh, 20.0);
                // The deep central slot (50, 70) between the prongs must still be covered by the mesh.
                Assert.True(res.Mesh.TryLocate(new Vector2d(50, 70), out int slotTri) && slotTri >= 0);
            } finally {
                QualityMesh2.Refiner.CheckTagsForTests = false;
            }
        }

        [Fact]
        public void CurvedRim_PlainSegments_ReachesAngleGoal()
        {
            var input = CurvedRimInput();
            var res = new QualityMesh2 { MinAngle = 20, SteinerLimit = 5000 }.Compute(input);
            Assert.Equal(Triangulation2Status.Success, res.Status);
            Assert.False(res.Mesh.SteinerLimitReached);
            Assert.Contains(res.Diagnostics, d => d.IndexOf("hull slivers peeled", StringComparison.OrdinalIgnoreCase) >= 0);
            AssertCleanMesh(res.Mesh, 20.0);
        }

        [Fact]
        public void OpenOutlineWithStrip_ReachesAngleGoal_AndPreservesAllInput()
        {
            var input = OpenOutlineWithStripInput();
            QualityMesh2.Refiner.CheckTagsForTests = true;
            try {
                var res = new QualityMesh2 { MinAngle = 20, SteinerLimit = 4000 }.Compute(input);
                Assert.Equal(Triangulation2Status.Success, res.Status);
                Assert.False(res.Mesh.SteinerLimitReached);
                Assert.Contains(res.Diagnostics, d => d.IndexOf("hull slivers peeled", StringComparison.OrdinalIgnoreCase) >= 0);
                AssertCleanMesh(res.Mesh, 20.0);
                // Every input vertex must appear in at least one triangle.
                var used = new bool[res.Mesh.Vertices.Count];
                foreach (var tri in res.Mesh.Triangles) { used[tri.a] = true; used[tri.b] = true; used[tri.c] = true; }
                for (int i = 0; i < input.Points.Count; ++i)
                    Assert.True(used[res.Mesh.InputToVertex[i]], "input point " + i + " dropped");
            } finally {
                QualityMesh2.Refiner.CheckTagsForTests = false;
            }
        }

        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void ThinDoubleWallInsideShape_StillReportsPointLimit(bool alsoWithExteriorSliver)
        {
            var input = ThinDoubleWallInsideInput(alsoWithExteriorSliver);
            var res = new QualityMesh2 { MinAngle = 20, SteinerLimit = 2000 }.Compute(input);
            Assert.Equal(Triangulation2Status.PointLimit, res.Status);
            Assert.True(res.Mesh.SteinerLimitReached);
            Assert.DoesNotContain(res.Diagnostics, d => d.IndexOf("hull slivers peeled", StringComparison.OrdinalIgnoreCase) >= 0);
            Assert.Contains(res.Diagnostics, d => d.IndexOf("steiner limit reached", StringComparison.OrdinalIgnoreCase) >= 0);
        }

        [Fact]
        public void Refine_UnrefinedCdtWithHullSliver_ReachesAngleGoal()
        {
            var input = JitteredFlatSideInput();
            var cdt = new ConstrainedDelaunayMesh2().Compute(input);
            Assert.Equal(Triangulation2Status.Success, cdt.Status);

            var refined = new QualityMesh2 { MinAngle = 20, SteinerLimit = 4000 }.Refine(cdt.Mesh);
            Assert.Equal(Triangulation2Status.Success, refined.Status);
            Assert.False(refined.Mesh.SteinerLimitReached);
            Assert.Contains(refined.Diagnostics, d => d.IndexOf("hull slivers peeled", StringComparison.OrdinalIgnoreCase) >= 0);
            AssertCleanMesh(refined.Mesh, 20.0);
        }

        [Fact]
        public void OptionsInteraction_MaxArea_MaxAngle_SizeFunction_LockedSegments()
        {
            // MaxArea
            var resArea = new QualityMesh2 { MinAngle = 20, MaxArea = 50.0, SteinerLimit = 4000 }.Compute(JitteredFlatSideInput());
            Assert.Equal(Triangulation2Status.Success, resArea.Status);
            AssertCleanMesh(resArea.Mesh, 20.0);
            for (int t = 0; t < resArea.Mesh.TriangleCount; ++t) {
                var tri = resArea.Mesh.Triangles[t];
                Vector2d a = resArea.Mesh.Vertices[tri.a], b = resArea.Mesh.Vertices[tri.b], c = resArea.Mesh.Vertices[tri.c];
                double area = 0.5 * Math.Abs((b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x));
                Assert.True(area <= 50.0 + 1e-9, $"triangle {t} area {area} > 50");
            }

            // MaxAngle
            var resMaxAng = new QualityMesh2 { MinAngle = 20, MaxAngle = 115.0, SteinerLimit = 4000 }.Compute(JitteredFlatSideInput());
            Assert.Equal(Triangulation2Status.Success, resMaxAng.Status);
            Assert.False(resMaxAng.Mesh.SteinerLimitReached);
            Assert.Empty(resMaxAng.Mesh.BadTriangles);
            for (int t = 0; t < resMaxAng.Mesh.TriangleCount; ++t) {
                var tri = resMaxAng.Mesh.Triangles[t];
                double maxA = MaxTriangleAngleDeg(resMaxAng.Mesh.Vertices[tri.a], resMaxAng.Mesh.Vertices[tri.b], resMaxAng.Mesh.Vertices[tri.c]);
                Assert.True(maxA <= 115.0 + 1e-5, $"triangle {t} max angle {maxA} > 115");
            }

            // SizeFunction
            var resSize = new QualityMesh2 { MinAngle = 20, SizeFunction = (x, y) => 20.0, SteinerLimit = 4000 }.Compute(JitteredFlatSideInput());
            Assert.Equal(Triangulation2Status.Success, resSize.Status);
            AssertCleanMesh(resSize.Mesh, 20.0);
            for (int t = 0; t < resSize.Mesh.TriangleCount; ++t) {
                var tri = resSize.Mesh.Triangles[t];
                Vector2d a = resSize.Mesh.Vertices[tri.a], b = resSize.Mesh.Vertices[tri.b], c = resSize.Mesh.Vertices[tri.c];
                double maxL = Math.Sqrt(Math.Max((b - a).LengthSquared, Math.Max((c - b).LengthSquared, (a - c).LengthSquared)));
                Assert.True(maxL <= 20.0 + 1e-7, $"triangle {t} edge {maxL} > 20");
            }

            // Locked segments: all input segments locked must remain unsplit while peeling exterior sliver cleanly
            var lockedIn = JitteredFlatSideInput();
            for (int i = 0; i < lockedIn.Segments.Count; ++i) {
                var s = lockedIn.Segments[i];
                lockedIn.Segments[i] = new Mesh2Segment(s.A, s.B, s.Marker, locked: true);
            }
            var resLocked = new QualityMesh2 { MinAngle = 20, SteinerLimit = 4000 }.Compute(lockedIn);
            Assert.Equal(Triangulation2Status.Success, resLocked.Status);
            Assert.False(resLocked.Mesh.SteinerLimitReached);
            // Every locked input segment must appear as a single unsplit subsegment with its exact endpoints.
            var subEdges = new HashSet<long>();
            foreach (var sub in resLocked.Mesh.Subsegments) {
                int u = Math.Min(sub.A, sub.B), w = Math.Max(sub.A, sub.B);
                subEdges.Add(((long)u << 32) | (uint)w);
            }
            foreach (var seg in lockedIn.Segments) {
                int u = Math.Min(resLocked.Mesh.InputToVertex[seg.A], resLocked.Mesh.InputToVertex[seg.B]);
                int w = Math.Max(resLocked.Mesh.InputToVertex[seg.A], resLocked.Mesh.InputToVertex[seg.B]);
                Assert.Contains(((long)u << 32) | (uint)w, subEdges);
            }
        }

        [Fact]
        public void SimilarityAll2D_Reuse_AndRepeatedRuns_Deterministic()
        {
            var baseInput = BridgeAcrossForkInput();
            var mesher = new QualityMesh2 { MinAngle = 20, SteinerLimit = 4000 };

            // Reuse one instance across peeling -> working -> PointLimit -> peeling
            var r1 = mesher.Compute(baseInput);
            Assert.Equal(Triangulation2Status.Success, r1.Status);
            AssertCleanMesh(r1.Mesh, 20.0);

            var plainSq = new ConstrainedMesh2Input();
            plainSq.Points.AddRange(new[] { new Vector2d(0, 0), new Vector2d(10, 0), new Vector2d(10, 10), new Vector2d(0, 10) });
            for (int i = 0; i < 4; ++i) plainSq.Segments.Add(new Mesh2Segment(i, (i + 1) % 4));
            var rWork = mesher.Compute(plainSq);
            Assert.Equal(Triangulation2Status.Success, rWork.Status);
            Assert.DoesNotContain(rWork.Diagnostics, d => d.IndexOf("hull slivers peeled", StringComparison.OrdinalIgnoreCase) >= 0);

            var rLim = mesher.Compute(ThinDoubleWallInsideInput());
            Assert.Equal(Triangulation2Status.PointLimit, rLim.Status);
            Assert.DoesNotContain(rLim.Diagnostics, d => d.IndexOf("hull slivers peeled", StringComparison.OrdinalIgnoreCase) >= 0);

            var r2 = mesher.Compute(baseInput);
            Assert.Equal(r1.Status, r2.Status);
            Assert.Equal(r1.Mesh.Vertices, r2.Mesh.Vertices);
            Assert.Equal(r1.Mesh.Triangles, r2.Mesh.Triangles);
            Assert.Equal(r1.Diagnostics, r2.Diagnostics);

            // Repeated parallel runs match serial bit for bit
            var par = new ConstrainedTriangulation2Result[4];
            Parallel.For(0, 4, i => par[i] = new QualityMesh2 { MinAngle = 20, SteinerLimit = 4000 }.Compute(baseInput));
            for (int i = 0; i < 4; ++i) {
                Assert.Equal(r1.Mesh.Vertices, par[i].Mesh.Vertices);
                Assert.Equal(r1.Mesh.Triangles, par[i].Mesh.Triangles);
            }

            // Similarity.All2D(): exact 2^k scales match bit for bit; all frames succeed cleanly
            foreach (var sim in Similarity.All2D()) {
                var moved = new ConstrainedMesh2Input();
                foreach (var p in baseInput.Points) moved.Points.Add(sim.Apply2d(p));
                moved.Segments.AddRange(baseInput.Segments);

                var res = mesher.Compute(moved);
                Assert.Equal(Triangulation2Status.Success, res.Status);
                Assert.False(res.Mesh.SteinerLimitReached, sim.Name);
                AssertCleanMesh(res.Mesh, 20.0);
                if (sim.IsExact) {
                    Assert.Equal(r1.Mesh.Vertices.Select(p => new Vector2d(p.x * sim.Scale, p.y * sim.Scale)), res.Mesh.Vertices);
                    Assert.Equal(r1.Mesh.Triangles, res.Mesh.Triangles);
                }
            }
        }
    }
}
