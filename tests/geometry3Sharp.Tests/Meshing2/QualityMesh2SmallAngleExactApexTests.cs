using System;
using System.Linq;
using System.Threading.Tasks;
using g3;
using Meshing2Acceptance;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Regression tests for the exact shared-endpoint apex fix in <c>QualityMesh2.Refiner.PairOf</c> (issue #4502)
    /// and the non-breaking <c>SteinerLimitReached</c> diagnostic on <see cref="ConstrainedTriangulation2Result.Diagnostics"/>.
    /// </summary>
    public class QualityMesh2SmallAngleExactApexTests
    {
        /// <summary>
        /// Builds the shared-endpoint cascade input from the #4516 review: segments (1, 0) and (2, 0) both end at (0, 0),
        /// forming a tiny angle whose <c>t1</c> parameter rounds outside <c>[0, 1]</c> on the old code (cascading to ~10,000 tris
        /// and hitting <c>SteinerLimit = 5000</c>), whereas <c>MeetKind == 1</c> stops cleanly in a few hundred triangles.
        /// </summary>
        static Mesh2Input SharedEndpointCascadeInput(double x3, double y3, int steinerLimit = 5000)
        {
            var input = new Mesh2Input {
                X = new[] { 0.0, 100.0, x3, 0.0, 0.0 },
                Y = new[] { 0.0, 10.0, y3, 60.0, -60.0 },
                MinAngleDeg = 20,
                ConstrainedQuality = true,
                SteinerLimit = steinerLimit
            };
            input.Segments.Add(new SegmentInput(1, 0));
            input.Segments.Add(new SegmentInput(2, 0));
            return input;
        }

        [Theory]
        [InlineData(37.0, 10.0 * 0.37 + 1e-5)]   // old: 10,004 tris + limit; new: 201 tris
        [InlineData(80.0, 8.001)]                // old: 9,990 tris + limit; new: 137 tris
        [InlineData(70.0, 7.0000001)]            // old: 9,995 tris + limit; new: 288 tris
        public void SharedEndpoint_TinyAngle_StopsWithoutBlowUp(double x3, double y3)
        {
            var raw = SharedEndpointCascadeInput(x3, y3);
            var input = ConstrainedDelaunayMesh2Candidate.Convert(raw);
            var res = new QualityMesh2 { MinAngle = 20, Conforming = false, SteinerLimit = 5000 }.Compute(input);

            Assert.Equal(Triangulation2Status.Success, res.Status);
            Assert.False(res.Mesh.SteinerLimitReached, $"({x3}, {y3}) hit SteinerLimit");
            Assert.True(res.Mesh.TriangleCount < 500, $"unexpected triangle count: {res.Mesh.TriangleCount}");
            Assert.DoesNotContain(res.Diagnostics, d => d.Contains("steiner limit reached", StringComparison.OrdinalIgnoreCase));
            Assert.Equal(res.Mesh.BadTriangles.Count, res.Mesh.InputAngleExemptedTriangles.Count);

            var o = new QualityMesh2Candidate().Run(raw);
            Assert.Equal(Mesh2Status.Success, o.Status);
            Assert.False(o.SteinerLimitReached);
            var report = Oracle.Check(raw, o, new OracleExpect { Milestone = Milestone.M3 });
            Assert.True(report.Ok, report.ToString());
        }

        [Fact]
        public void ConformingMode_TinySharedEndpoint_StopsWithoutBlowUp()
        {
            // (100.0, 10.001) has t1 = t2 = 1.0000000000003553 > 1, so the old code cascades to SteinerLimit;
            // the fix stops cleanly in 85 triangles (all 29 bad triangles exempt).
            var raw = SharedEndpointCascadeInput(100.0, 10.001, steinerLimit: 5000);
            raw.ConstrainedQuality = false;
            raw.Conforming = true;
            var o = new QualityMesh2Candidate().Run(raw);
            Assert.Equal(Mesh2Status.Success, o.Status);
            Assert.False(o.SteinerLimitReached);
            Assert.True(o.Triangles.Length < 1000, "unexpected cascade: " + o.Triangles.Length);
            var report = Oracle.Check(raw, o, new OracleExpect { Milestone = Milestone.M3 });
            Assert.True(report.Ok, report.ToString());
        }

        [Fact]
        public void SharedEndpoint_TinyAngle_Similarity_All2D_Reuse_AndDeterminism()
        {
            var baseInput = ConstrainedDelaunayMesh2Candidate.Convert(SharedEndpointCascadeInput(37.0, 10.0 * 0.37 + 1e-5));
            var mesher = new QualityMesh2 { MinAngle = 20, Conforming = false, SteinerLimit = 5000 };
            var first = mesher.Compute(baseInput);
            var second = mesher.Compute(baseInput);

            Assert.Equal(Triangulation2Status.Success, first.Status);
            Assert.False(first.Mesh.SteinerLimitReached);
            Assert.True(first.Mesh.TriangleCount < 500, "unexpected triangle count: " + first.Mesh.TriangleCount);
            Assert.Equal(first.Mesh.Vertices, second.Mesh.Vertices);
            Assert.Equal(first.Mesh.Triangles, second.Mesh.Triangles);

            // Parallel == serial determinism
            var par = new ConstrainedTriangulation2Result[4];
            Parallel.For(0, 4, i => par[i] = new QualityMesh2 { MinAngle = 20, Conforming = false, SteinerLimit = 5000 }.Compute(baseInput));
            for (int i = 0; i < 4; ++i) {
                Assert.Equal(first.Mesh.Vertices, par[i].Mesh.Vertices);
                Assert.Equal(first.Mesh.Triangles, par[i].Mesh.Triangles);
            }

            // Similarity.All2D(): exact 2^k scales match bit for bit; all frames stop cleanly without hitting Steiner limit
            foreach (var s in Similarity.All2D()) {
                var ex = s.Rotation * Vector3d.AxisX;
                double norm = Math.Sqrt(ex.x * ex.x + ex.y * ex.y), cos = ex.x / norm, sin = ex.y / norm;
                var moved = new ConstrainedMesh2Input();
                foreach (var p in baseInput.Points)
                    moved.Points.Add(new Vector2d(s.Scale * (cos * p.x - sin * p.y) + s.Translation.x, s.Scale * (sin * p.x + cos * p.y) + s.Translation.y));
                moved.Segments.AddRange(baseInput.Segments);

                var res = mesher.Compute(moved);
                Assert.Equal(Triangulation2Status.Success, res.Status);
                Assert.False(res.Mesh.SteinerLimitReached, s.Name);
                Assert.True(res.Mesh.TriangleCount < 600, s.Name + ": " + res.Mesh.TriangleCount);
                if (s.IsExact) {
                    Assert.Equal(first.Mesh.Vertices.Select(v => new Vector2d(v.x * s.Scale, v.y * s.Scale)), res.Mesh.Vertices);
                    Assert.Equal(first.Mesh.Triangles, res.Mesh.Triangles);
                }
            }
        }

        /// <summary>
        /// Pins the exact <c>sharedEnd</c> apex (M2 half of the <c>PairOf</c> fix) where segments (1, 0) and (2, 0)
        /// both end at vertex 0 at ~1e-9..1e-12 rad with nearby vertices: 64 triangles with the exact shared endpoint,
        /// 56 triangles when mutant M2 reverts to <c>t1 * d1</c>.
        /// </summary>
        [Fact]
        public void SharedEndpoint_M2ExactApex_Pinned()
        {
            var raw = new Mesh2Input {
                X = new[] {
                    380960.5, 380992.31457038794, 380987.7246123143,
                    380905.3308961182, 381014.1981283044, 380961.03956943273,
                    380961.3075456125, 380962.0401720919, 380962.8048917289,
                    380961.24956370785, 380961.6218338438, 380960.63696831104,
                    380960.70503321337
                },
                Y = new[] {
                    5710405.25, 5710474.032625679, 5710464.109204926,
                    5710428.837496198, 5710378.482276589, 5710406.416541049,
                    5710406.995901545, 5710408.579829044, 5710410.233141469,
                    5710406.8705455335, 5710407.675388004, 5710405.546123441,
                    5710405.693278743
                },
                MinAngleDeg = 20,
                ConstrainedQuality = true,
                SteinerLimit = 3000
            };
            raw.Segments.Add(new SegmentInput(1, 0));
            raw.Segments.Add(new SegmentInput(2, 0));

            var input = ConstrainedDelaunayMesh2Candidate.Convert(raw);
            var res = new QualityMesh2 { MinAngle = 20, Conforming = false, SteinerLimit = 3000 }.Compute(input);
            Assert.Equal(Triangulation2Status.Success, res.Status);
            Assert.False(res.Mesh.SteinerLimitReached);
            Assert.Equal(64, res.Mesh.TriangleCount);

            var o = new QualityMesh2Candidate().Run(raw);
            Assert.Equal(Mesh2Status.Success, o.Status);
            Assert.False(o.SteinerLimitReached);
            Assert.Equal(64, o.Triangles.Length);
            var report = Oracle.Check(raw, o, new OracleExpect { Milestone = Milestone.M3 });
            Assert.True(report.Ok, report.ToString());
        }

        [Fact]
        public void SteinerLimitReached_EmitsDiagnostic_AndClearsOnReuse()
        {
            var input = new ConstrainedMesh2Input();
            input.Points.AddRange(new[] { new Vector2d(0, 0), new Vector2d(10, 0), new Vector2d(10, 0.3), new Vector2d(0, 0.3) });
            for (int i = 0; i < 4; ++i) input.Segments.Add(new Mesh2Segment(i, (i + 1) % 4, 0, false));

            var mesher = new QualityMesh2 { MinAngle = 30, SteinerLimit = 2 };
            var limited = mesher.Compute(input);
            Assert.Equal(Triangulation2Status.PointLimit, limited.Status);
            Assert.True(limited.Mesh.SteinerLimitReached);
            Assert.Contains(limited.Diagnostics, d => d.Contains("steiner limit reached", StringComparison.OrdinalIgnoreCase));

            // Reuse on the same instance without hitting the limit clears the diagnostic
            mesher.SteinerLimit = null;
            var ok = mesher.Compute(input);
            Assert.Equal(Triangulation2Status.Success, ok.Status);
            Assert.False(ok.Mesh.SteinerLimitReached);
            Assert.DoesNotContain(ok.Diagnostics, d => d.Contains("steiner limit reached", StringComparison.OrdinalIgnoreCase));
        }
    }
}
