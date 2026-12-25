using System;
using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntG3.OpenContract
{
    public class PolyLine2dOpenContractTests
    {
        static bool IsFinite(double v)
        {
            return !double.IsNaN(v) && !double.IsInfinity(v);
        }

        static bool IsFinite(Vector2d v)
        {
            return IsFinite(v.x) && IsFinite(v.y);
        }

        [Fact]
        public void TrimStart_NegativeDistance_ShouldNotExtendPolyline()
        {
            var pline = new PolyLine2d(new[] { new Vector2d(0, 0), new Vector2d(10, 0) });

            bool ok = pline.TrimStart(-2.0);

            Assert.True(!ok || pline.ArcLength <= 10.0,
                $"Expected TrimStart(-2) not to extend polyline beyond 10, got ok={ok}, ArcLength={pline.ArcLength}, Start=({pline.Start.x},{pline.Start.y}).");
        }

        [Fact]
        public void TrimEnd_NegativeDistance_ShouldNotExtendPolyline()
        {
            var pline = new PolyLine2d(new[] { new Vector2d(0, 0), new Vector2d(10, 0) });

            bool ok = pline.TrimEnd(-2.0);

            Assert.True(!ok || pline.ArcLength <= 10.0,
                $"Expected TrimEnd(-2) not to extend polyline beyond 10, got ok={ok}, ArcLength={pline.ArcLength}, End=({pline.End.x},{pline.End.y}).");
        }

        [Fact]
        public void Trim_NegativeDistance_ShouldNotExtendPolyline()
        {
            var pline = new PolyLine2d(new[] { new Vector2d(0, 0), new Vector2d(10, 0) });

            bool ok = pline.Trim(-2.0);

            Assert.True(!ok || pline.ArcLength <= 10.0,
                $"Expected Trim(-2) not to extend polyline beyond 10, got ok={ok}, ArcLength={pline.ArcLength}.");
        }

        [Fact]
        public void TrimStart_NaNDistance_ShouldReturnFalseAndPreservePolyline()
        {
            var pline = new PolyLine2d(new[] { new Vector2d(0, 0), new Vector2d(10, 0) });

            bool ok = pline.TrimStart(double.NaN);

            Assert.False(ok, $"Expected TrimStart(NaN) to return false, got true with Start=({pline.Start.x},{pline.Start.y}).");
            Assert.True(IsFinite(pline.Start));
        }

        [Fact]
        public void TrimEnd_NaNDistance_ShouldReturnFalseAndPreservePolyline()
        {
            var pline = new PolyLine2d(new[] { new Vector2d(0, 0), new Vector2d(10, 0) });

            bool ok = pline.TrimEnd(double.NaN);

            Assert.False(ok, $"Expected TrimEnd(NaN) to return false, got true with End=({pline.End.x},{pline.End.y}).");
            Assert.True(IsFinite(pline.End));
        }

        [Fact]
        public void Trim_NaNDistance_ShouldReturnFalseAndPreservePolyline()
        {
            var pline = new PolyLine2d(new[] { new Vector2d(0, 0), new Vector2d(10, 0) });

            bool ok = pline.Trim(double.NaN);

            Assert.False(ok, $"Expected Trim(NaN) to return false, got true with Start=({pline.Start.x},{pline.Start.y}).");
            Assert.True(IsFinite(pline.Start) && IsFinite(pline.End));
        }

        [Fact]
        public void Simplify_NegativeClusterTol_ShouldNotClusterVertices()
        {
            var pline = new PolyLine2d(new[]
            {
                new Vector2d(0, 0),
                new Vector2d(1, 0),
                new Vector2d(1, 5),
                new Vector2d(2, 5)
            });

            pline.Simplify(clusterTol: -10.0, lineDeviationTol: 0.0);

            Assert.Equal(4, pline.VertexCount);
        }

        [Fact]
        public void Simplify_SimplifyStraightLinesFalse_ShouldPreserveCollinearVertices()
        {
            var pline = new PolyLine2d(new[]
            {
                new Vector2d(0, 0),
                new Vector2d(1, 0),
                new Vector2d(2, 0),
                new Vector2d(3, 0)
            });

            pline.Simplify(clusterTol: 0.0, lineDeviationTol: 0.01, bSimplifyStraightLines: false);

            Assert.Equal(4, pline.VertexCount);
        }

        [Fact]
        public void GetTangent_SingleVertexPolyline_ShouldNotThrow()
        {
            var pline = new PolyLine2d(new[] { new Vector2d(1, 2) });

            Vector2d t = pline.GetTangent(0);

            Assert.Equal(Vector2d.Zero, t);
        }

        [Fact]
        public void GetTangent_RepeatedStartVertex_ShouldReturnOutgoingDirection()
        {
            var pline = new PolyLine2d(new[]
            {
                new Vector2d(0, 0),
                new Vector2d(0, 0),
                new Vector2d(1, 0)
            });

            Vector2d t = pline.GetTangent(0);

            Assert.Equal(new Vector2d(1, 0), t);
        }

        [Fact]
        public void VertexOffset_SingleVertexPolyline_ShouldNotThrow()
        {
            var pline = new PolyLine2d(new[] { new Vector2d(1, 2) });

            pline.VertexOffset(1.0);

            Assert.Equal(new Vector2d(1, 2), pline[0]);
        }

        [Fact]
        public void DistanceSquared_NaNPoint_ShouldReturnNaNNotMaxValue()
        {
            var pline = new PolyLine2d(new[] { new Vector2d(0, 0), new Vector2d(1, 0) });

            double d2 = pline.DistanceSquared(new Vector2d(double.NaN, 0));

            Assert.True(double.IsNaN(d2),
                $"Expected NaN for DistanceSquared(NaN, 0), got {d2}.");
        }

        [Fact]
        public void PolyLine2DCurve_TangentT_SingleVertexPolyline_ShouldNotThrow()
        {
            var curve = new PolyLine2DCurve
            {
                Polyline = new PolyLine2d(new[] { new Vector2d(1, 2) })
            };

            Vector2d t = curve.TangentT(0.0);

            Assert.Equal(Vector2d.Zero, t);
        }

        [Fact]
        public void PolyLine2DCurve_TangentT_NaN_ShouldReturnNaN()
        {
            var curve = new PolyLine2DCurve
            {
                Polyline = new PolyLine2d(new[] { new Vector2d(0, 0), new Vector2d(1, 0) })
            };

            Vector2d t = curve.TangentT(double.NaN);

            Assert.True(double.IsNaN(t.x) && double.IsNaN(t.y),
                $"Expected NaN tangent for TangentT(NaN), got ({t.x}, {t.y}).");
        }

        [Fact]
        public void PolyLine2DCurve_SampleArcLength_NaN_ShouldReturnNaN()
        {
            var curve = new PolyLine2DCurve
            {
                Polyline = new PolyLine2d(new[] { new Vector2d(0, 0), new Vector2d(1, 0) })
            };

            Vector2d p = curve.SampleArcLength(double.NaN);

            Assert.True(double.IsNaN(p.x) && double.IsNaN(p.y),
                $"Expected NaN point for SampleArcLength(NaN), got ({p.x}, {p.y}).");
        }

        [Fact]
        public void PolyLine2DCurve_SampleT_SingleVertex_NaN_ShouldReturnNaN()
        {
            var curve = new PolyLine2DCurve
            {
                Polyline = new PolyLine2d(new[] { new Vector2d(1, 2) })
            };

            Vector2d p = curve.SampleT(double.NaN);

            Assert.True(double.IsNaN(p.x) && double.IsNaN(p.y),
                $"Expected NaN point for SampleT(NaN) on 1-vertex polyline, got ({p.x}, {p.y}).");
        }

        [Fact]
        public void MakeBoxSpiral_ZeroLength_ShouldNotCreateLongSpiral()
        {
            PolyLine2d spiral = PolyLine2d.MakeBoxSpiral(Vector2d.Zero, len: 0.0, spacing: 2.0);

            Assert.True(spiral.ArcLength == 0.0,
                $"Expected ArcLength=0 for len=0, got ArcLength={spiral.ArcLength} (VertexCount={spiral.VertexCount}).");
        }
    }
}
