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
    /// and the non-breaking <c>SteinerLimitReached</c> diagnostic / <see cref="ConstrainedTriangulation2Result.QualityMet"/> property.
    /// </summary>
    public class QualityMesh2SmallAngleExactApexTests
    {
        /// <summary>
        /// Builds a hull domain where a segment shares vertex 0 with a hull edge at <paramref name="angleDeg"/> degrees,
        /// placed at (<paramref name="offsetX"/>, <paramref name="offsetY"/>). At tiny angles and large offsets, computing
        /// the intersection parameter <c>t1 = (ox * d2y - oy * d2x) / cross</c> in doubles can lose accuracy and round
        /// outside <c>[0, 1]</c>, so <c>MeetKind == 1</c> must supply the exact shared endpoint and set <c>pair.Small = true</c>.
        /// </summary>
        static Mesh2Input TinySharedEndpointHullCorner(double angleDeg, double offsetX, double offsetY, int steinerLimit = 5000)
        {
            double rad = angleDeg * Math.PI / 180.0;
            double len = 100.0;
            double segLen = 80.0;
            // Base hull edge along +X, third hull point far in +Y so only the corner at vertex 0 is tiny.
            var input = new Mesh2Input {
                X = new[] { offsetX, offsetX + len, offsetX, offsetX + segLen * Math.Cos(rad) },
                Y = new[] { offsetY, offsetY, offsetY + 60.0, offsetY + segLen * Math.Sin(rad) },
                MinAngleDeg = 20,
                ConstrainedQuality = true,
                SteinerLimit = steinerLimit
            };
            input.Segments.Add(new SegmentInput(0, 3));
            return input;
        }

        [Theory]
        [InlineData(0.0005, 100000.0, 100000.0)]
        [InlineData(0.005, 380960.0, 5710405.0)]
        public void SharedEndpoint_TinyAngleAtLargeOffset_StopsWithoutBlowUp(double angleDeg, double ox, double oy)
        {
            var raw = TinySharedEndpointHullCorner(angleDeg, ox, oy);
            var input = ConstrainedDelaunayMesh2Candidate.Convert(raw);
            var res = new QualityMesh2 { MinAngle = 20, Conforming = false, SteinerLimit = 5000 }.Compute(input);

            Assert.Equal(Triangulation2Status.Success, res.Status);
            Assert.False(res.Mesh.SteinerLimitReached, $"angle={angleDeg} hit SteinerLimit at ({ox}, {oy})");
            Assert.True(res.QualityMet);
            Assert.True(res.Mesh.TriangleCount < 200, $"unexpected triangle count: {res.Mesh.TriangleCount}");
            Assert.DoesNotContain(res.Diagnostics, d => d.Contains("steiner limit reached", StringComparison.OrdinalIgnoreCase));
            Assert.Equal(res.Mesh.BadTriangles.Count, res.Mesh.InputAngleExemptedTriangles.Count);

            var o = new QualityMesh2Candidate().Run(raw);
            Assert.Equal(Mesh2Status.Success, o.Status);
            Assert.False(o.SteinerLimitReached);
            var report = Oracle.Check(raw, o, new OracleExpect { Milestone = Milestone.M3 });
            Assert.True(report.Ok, report.ToString());
        }

        /// <summary>
        /// Segments directed INTO the shared endpoint B = (0, 60): on the top hull edge, CCW runs A1 = (100, 60) -&gt; B = (0, 60),
        /// and the segment runs A2 -&gt; B at 0.01 degrees. In doubles, t1 = (ox * d2y - oy * d2x) / cross rounds to 1.0000000000000002 (&gt; 1),
        /// so without MeetKind == 1 setting pair.Small = true, SpansSmallAngle misses the corner and cascades.
        /// </summary>
        [Fact]
        public void SharedEndpoint_T1RoundsPastOne_StopsWithoutBlowUp()
        {
            double rad = 0.01 * Math.PI / 180.0;
            var raw = new Mesh2Input {
                X = new[] { 0.0, 100.0, 0.0, 80.0 * Math.Cos(rad) },
                Y = new[] { 60.0, 60.0, 0.0, 60.0 - 80.0 * Math.Sin(rad) },
                MinAngleDeg = 20,
                ConstrainedQuality = true,
                SteinerLimit = 20000
            };
            raw.Segments.Add(new SegmentInput(3, 0));
            var input = ConstrainedDelaunayMesh2Candidate.Convert(raw);
            var res = new QualityMesh2 { MinAngle = 20, Conforming = false, SteinerLimit = 20000 }.Compute(input);
            Assert.Equal(Triangulation2Status.Success, res.Status);
            Assert.False(res.Mesh.SteinerLimitReached);
            Assert.True(res.QualityMet);
            Assert.True(res.Mesh.TriangleCount < 200, "unexpected cascade: " + res.Mesh.TriangleCount);
            Assert.Equal(res.Mesh.BadTriangles.Count, res.Mesh.InputAngleExemptedTriangles.Count);

            var o = new QualityMesh2Candidate().Run(raw);
            Assert.Equal(Mesh2Status.Success, o.Status);
            Assert.False(o.SteinerLimitReached);
            var report = Oracle.Check(raw, o, new OracleExpect { Milestone = Milestone.M3 });
            Assert.True(report.Ok, report.ToString());
        }

        [Fact]
        public void SharedEndpoint_TinyAngle_Similarity_All2D_Reuse_AndDeterminism()
        {
            var baseInput = ConstrainedDelaunayMesh2Candidate.Convert(TinySharedEndpointHullCorner(0.0005, 0.0, 0.0));
            var mesher = new QualityMesh2 { MinAngle = 20, Conforming = false, SteinerLimit = 5000 };
            var first = mesher.Compute(baseInput);
            var second = mesher.Compute(baseInput);

            Assert.Equal(Triangulation2Status.Success, first.Status);
            Assert.False(first.Mesh.SteinerLimitReached);
            Assert.True(first.QualityMet);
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
                Assert.True(res.QualityMet, s.Name);
                Assert.True(res.Mesh.TriangleCount < 200, s.Name + ": " + res.Mesh.TriangleCount);
                if (s.IsExact) {
                    Assert.Equal(first.Mesh.Vertices.Select(v => new Vector2d(v.x * s.Scale, v.y * s.Scale)), res.Mesh.Vertices);
                    Assert.Equal(first.Mesh.Triangles, res.Mesh.Triangles);
                }
            }
        }

        [Fact]
        public void SteinerLimitReached_EmitsDiagnostic_AndSetsQualityMetFalse()
        {
            var input = new ConstrainedMesh2Input();
            input.Points.AddRange(new[] { new Vector2d(0, 0), new Vector2d(10, 0), new Vector2d(10, 0.3), new Vector2d(0, 0.3) });
            for (int i = 0; i < 4; ++i) input.Segments.Add(new Mesh2Segment(i, (i + 1) % 4, 0, false));

            var mesher = new QualityMesh2 { MinAngle = 30, SteinerLimit = 2 };
            var limited = mesher.Compute(input);
            Assert.Equal(Triangulation2Status.Success, limited.Status);
            Assert.True(limited.Mesh.SteinerLimitReached);
            Assert.False(limited.QualityMet);
            Assert.Contains(limited.Diagnostics, d => d.Contains("steiner limit reached", StringComparison.OrdinalIgnoreCase));

            // Reuse on the same instance without hitting the limit clears the diagnostic and restores QualityMet
            mesher.SteinerLimit = null;
            var ok = mesher.Compute(input);
            Assert.Equal(Triangulation2Status.Success, ok.Status);
            Assert.False(ok.Mesh.SteinerLimitReached);
            Assert.True(ok.QualityMet);
            Assert.DoesNotContain(ok.Diagnostics, d => d.Contains("steiner limit reached", StringComparison.OrdinalIgnoreCase));
        }

        [Fact]
        public void ConformingMode_TinySharedEndpoint_AlsoStopsCleanly()
        {
            var raw = TinySharedEndpointHullCorner(0.005, 100000.0, 100000.0, steinerLimit: 20000);
            raw.ConstrainedQuality = false;
            raw.Conforming = true;
            var o = new QualityMesh2Candidate().Run(raw);
            Assert.Equal(Mesh2Status.Success, o.Status);
            Assert.False(o.SteinerLimitReached);
            var report = Oracle.Check(raw, o, new OracleExpect { Milestone = Milestone.M3 });
            Assert.True(report.Ok, report.ToString());
        }
    }
}
