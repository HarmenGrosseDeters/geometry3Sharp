using System;
using System.Collections.Generic;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    public class MeshWeightsTests
    {
        // Asymmetric 1-ring around vertex 0 (lifted slightly out of plane) so all centroids differ from Vi.
        static DMesh3 AsymmetricFan(double scale = 1.0, Vector3d? offset = null)
        {
            Vector3d t = offset ?? Vector3d.Zero;
            var m = new DMesh3();
            int v0 = m.AppendVertex(t + scale * new Vector3d(0.15, 0.25, -0.1));
            Vector3d[] ring = {
                new Vector3d(1.0, 0.0, 0.0),
                new Vector3d(0.4, 0.1, 0.9),
                new Vector3d(-0.8, -0.05, 0.7),
                new Vector3d(-1.3, 0.08, -0.4),
                new Vector3d(0.2, -0.1, -1.1),
            };
            int[] rv = new int[ring.Length];
            for (int i = 0; i < ring.Length; ++i)
                rv[i] = m.AppendVertex(t + scale * ring[i]);
            for (int i = 0; i < ring.Length; ++i)
                m.AppendTriangle(v0, rv[i], rv[(i + 1) % ring.Length]);
            return m;
        }

        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void AllSimilarities_PreserveCentroidsAndVoronoiArea(string name)
        {
            Similarity s = Similarity.ByName(name);
            DMesh3 orig = AsymmetricFan();
            Vector3d origOne = MeshWeights.OneRingCentroid(orig, 0);
            Vector3d origCot = MeshWeights.CotanCentroid(orig, 0);
            Vector3d origMvc = MeshWeights.MeanValueCentroid(orig, 0);
            double origArea = MeshWeights.VoronoiArea(orig, 0);

            Assert.True(origOne.Distance(orig.GetVertex(0)) > 1e-2);
            Assert.True(origCot.Distance(orig.GetVertex(0)) > 1e-2);
            Assert.True(origMvc.Distance(orig.GetVertex(0)) > 1e-2);
            Assert.True(origArea > 0.1);

            DMesh3 transformed = Invariance.Transformed(orig, s);
            Vector3d gotOne = MeshWeights.OneRingCentroid(transformed, 0);
            Vector3d gotCot = MeshWeights.CotanCentroid(transformed, 0);
            Vector3d gotMvc = MeshWeights.MeanValueCentroid(transformed, 0);
            double gotArea = MeshWeights.VoronoiArea(transformed, 0);

            if (s.IsExact) {
                Assert.Equal(s.Apply(origOne), gotOne);
                Assert.Equal(s.Apply(origCot), gotCot);
                Assert.Equal(s.Apply(origMvc), gotMvc);
                Assert.Equal(origArea * s.Scale * s.Scale, gotArea);
            } else {
                double tol = Math.Max(1e-12, 64 * s.Resolution(2.0));
                Assert.True(s.Inverse(gotOne).Distance(origOne) <= tol, $"{name} OneRing err={s.Inverse(gotOne).Distance(origOne)} tol={tol}");
                Assert.True(s.Inverse(gotCot).Distance(origCot) <= tol, $"{name} Cotan err={s.Inverse(gotCot).Distance(origCot)} tol={tol}");
                Assert.True(s.Inverse(gotMvc).Distance(origMvc) <= tol, $"{name} MeanValue err={s.Inverse(gotMvc).Distance(origMvc)} tol={tol}");
                double areaRelErr = Math.Abs(gotArea / (s.Scale * s.Scale) - origArea) / origArea;
                double areaRelTol = Math.Max(1e-10, 64 * s.Resolution(2.0));
                Assert.True(areaRelErr <= areaRelTol, $"{name} VoronoiArea relErr={areaRelErr} tol={areaRelTol}");
            }
        }

        [Theory]
        [InlineData(1e-300)]
        [InlineData(1e-160)]
        [InlineData(1e-12)]
        [InlineData(1e12)]
        [InlineData(1e160)]
        [InlineData(1e300)]
        public void ExtremeScales_CentroidsScaleLinearlyAndStayFinite(double scale)
        {
            DMesh3 unit = AsymmetricFan(1.0);
            Vector3d refOne = MeshWeights.OneRingCentroid(unit, 0);
            Vector3d refCot = MeshWeights.CotanCentroid(unit, 0);
            Vector3d refMvc = MeshWeights.MeanValueCentroid(unit, 0);

            DMesh3 scaled = AsymmetricFan(scale);
            Vector3d gotOne = MeshWeights.OneRingCentroid(scaled, 0);
            Vector3d gotCot = MeshWeights.CotanCentroid(scaled, 0);
            Vector3d gotMvc = MeshWeights.MeanValueCentroid(scaled, 0);

            Assert.True(gotOne.IsFinite);
            Assert.True(gotCot.IsFinite);
            Assert.True(gotMvc.IsFinite);

            Assert.True((gotOne / scale).Distance(refOne) < 1e-12, $"OneRing at {scale}: {gotOne / scale} vs {refOne}");
            Assert.True((gotCot / scale).Distance(refCot) < 1e-12, $"Cotan at {scale}: {gotCot / scale} vs {refCot}");
            Assert.True((gotMvc / scale).Distance(refMvc) < 1e-12, $"MeanValue at {scale}: {gotMvc / scale} vs {refMvc}");
        }

        [Theory]
        [InlineData(1e-150)]
        [InlineData(1e-12)]
        [InlineData(1e12)]
        [InlineData(1e150)]
        public void ExtremeScales_VoronoiAreaScalesQuadratically(double scale)
        {
            DMesh3 unit = AsymmetricFan(1.0);
            double refArea = MeshWeights.VoronoiArea(unit, 0);

            DMesh3 scaled = AsymmetricFan(scale);
            double gotArea = MeshWeights.VoronoiArea(scaled, 0);

            Assert.True(MathUtil.IsFinite(gotArea) && gotArea > 0, $"area={gotArea} at scale={scale}");
            double scaledBack = (gotArea / scale) / scale;
            double relErr = Math.Abs(scaledBack - refArea) / refArea;
            Assert.True(relErr < 1e-12, $"VoronoiArea at {scale}: relErr={relErr}");
        }

        [Fact]
        public void UtmOffsetWithLargeMixedSignCotanWeights_AvoidsCatastrophicCancellation()
        {
            // Sharp acute + obtuse triangles give large opposing cotan weights (|w_ij| ~ 1e3, wSum ~ 1).
            // Summing w_ij * Vj in absolute UTM coordinates loses ~3-4 extra digits vs offset summation.
            DMesh3 BuildMesh(Vector3d offset)
            {
                var m = new DMesh3();
                int v0 = m.AppendVertex(offset + new Vector3d(0.0, 0.0, 0.0));
                int v1 = m.AppendVertex(offset + new Vector3d(1.0, 0.0, 0.0));
                int v2 = m.AppendVertex(offset + new Vector3d(0.5, 0.005, 0.0)); // very obtuse opposite v0-v1
                int v3 = m.AppendVertex(offset + new Vector3d(-1.0, 0.0, 0.0));
                int v4 = m.AppendVertex(offset + new Vector3d(0.0, -1.0, 0.0));
                m.AppendTriangle(v0, v1, v2);
                m.AppendTriangle(v0, v2, v3);
                m.AppendTriangle(v0, v3, v4);
                m.AppendTriangle(v0, v4, v1);
                return m;
            }

            Vector3d utm = new Vector3d(632117.25, 5712043.5, 113.75);
            DMesh3 local = BuildMesh(Vector3d.Zero);
            DMesh3 shifted = BuildMesh(utm);

            Vector3d localCot = MeshWeights.CotanCentroid(local, 0);
            Vector3d shiftedCot = MeshWeights.CotanCentroid(shifted, 0);
            // ULP at 5.7e6 is ~1.3e-9; offset-based sum stays within ~1e-8 (absolute sum drifts by ~1e-5).
            double err = (shiftedCot - utm).Distance(localCot);
            Assert.True(err < 1e-7, $"UTM cotan cancellation error={err}");

            Vector3d localMvc = MeshWeights.MeanValueCentroid(local, 0);
            Vector3d shiftedMvc = MeshWeights.MeanValueCentroid(shifted, 0);
            Assert.True((shiftedMvc - utm).Distance(localMvc) < 1e-7);
        }

        [Fact]
        public void MeanValueCentroid_180DegreeDegenerateTriangle_StaysFiniteAndDoesNotOverflow()
        {
            // Vertex 0 lies strictly on the segment between v1 and v2 (180 deg angle in triangle (0,1,2)).
            var m = new DMesh3();
            int v0 = m.AppendVertex(new Vector3d(1e6, 2e6, 0));
            int v1 = m.AppendVertex(new Vector3d(1e6 + 1, 2e6, 0));
            int v2 = m.AppendVertex(new Vector3d(1e6 - 1, 2e6, 0));
            int v3 = m.AppendVertex(new Vector3d(1e6, 2e6 + 1, 0));
            m.AppendTriangle(v0, v1, v2);
            m.AppendTriangle(v0, v2, v3);
            m.AppendTriangle(v0, v3, v1);

            Vector3d mvc = MeshWeights.MeanValueCentroid(m, v0);
            Assert.True(mvc.IsFinite, $"Expected finite centroid, got {mvc}");
            Assert.Equal(m.GetVertex(v0), mvc);

            Vector3d cot = MeshWeights.CotanCentroid(m, v0);
            Assert.True(cot.IsFinite);
            Assert.Equal(m.GetVertex(v0), cot);
        }

        [Fact]
        public void CoincidentAndNonFiniteNeighbors_ReturnFiniteAndKeepUpstreamSkip()
        {
            DMesh3 m = AsymmetricFan(1.0);
            Vector3d v0 = m.GetVertex(0);

            // Coincident neighbor: MeanValueCentroid keeps skipping the coincident edge (like upstream),
            // CotanCentroid aborts to v0, VoronoiArea skips degenerate triangles without NaN.
            DMesh3 coinc = new DMesh3(m);
            coinc.SetVertex(1, v0);
            Vector3d mvcCoinc = MeshWeights.MeanValueCentroid(coinc, 0);
            Assert.True(mvcCoinc.IsFinite);
            Assert.True(mvcCoinc.Distance(v0) > 1e-2, "Expected coincident edge to be skipped as in upstream");
            Assert.Equal(v0, MeshWeights.CotanCentroid(coinc, 0));
            Assert.True(MathUtil.IsFinite(MeshWeights.VoronoiArea(coinc, 0)));

            // NaN neighbor
            DMesh3 nanMesh = new DMesh3(m);
            nanMesh.SetVertex(1, new Vector3d(double.NaN, 0, 0));
            Assert.Equal(v0, MeshWeights.OneRingCentroid(nanMesh, 0));
            Assert.Equal(v0, MeshWeights.CotanCentroid(nanMesh, 0));
            Assert.Equal(v0, MeshWeights.MeanValueCentroid(nanMesh, 0));
            Assert.True(MathUtil.IsFinite(MeshWeights.VoronoiArea(nanMesh, 0)));

            // Isolated vertex
            var iso = new DMesh3();
            int vi = iso.AppendVertex(new Vector3d(3, 4, 5));
            Assert.Equal(new Vector3d(3, 4, 5), MeshWeights.OneRingCentroid(iso, vi));
            Assert.Equal(new Vector3d(3, 4, 5), MeshWeights.CotanCentroid(iso, vi));
            Assert.Equal(new Vector3d(3, 4, 5), MeshWeights.MeanValueCentroid(iso, vi));
            Assert.Equal(0.0, MeshWeights.VoronoiArea(iso, vi));
        }

        [Fact]
        public void VectorTanHalfAngle_AccurateForSmallAndNearPi_KeepsNonUnitUpstreamValues()
        {
            double smallTheta = 1e-10;
            Vector3d a = Vector3d.AxisX;
            Vector3d bSmall = new Vector3d(Math.Cos(smallTheta), Math.Sin(smallTheta), 0);
            double gotSmall = MeshWeights.VectorTanHalfAngle(a, bSmall);
            Assert.True(Math.Abs(gotSmall - Math.Tan(smallTheta * 0.5)) < 1e-22, $"small angle tan(t/2)={gotSmall}");

            double nearPi = Math.PI - 1e-10;
            Vector3d bNearPi = new Vector3d(Math.Cos(nearPi), Math.Sin(nearPi), 0);
            double gotNearPi = MeshWeights.VectorTanHalfAngle(a, bNearPi);
            Assert.True(Math.Abs(gotNearPi - Math.Tan(nearPi * 0.5)) / Math.Tan(nearPi * 0.5) < 1e-6);

            // Non-unit inputs must keep the exact upstream Sqrt(Clamp((1 - dot)/(1 + dot), 0, MaxValue)) values.
            Vector3d nuA = new Vector3d(0.5, 0.25, 0.0);
            Vector3d nuB = new Vector3d(0.6, 0.1, 0.0);
            double dot = nuA.Dot(nuB);
            double expectedNu = Math.Sqrt(MathUtil.Clamp((1 - dot) / (1 + dot), 0, double.MaxValue));
            Assert.Equal(expectedNu, MeshWeights.VectorTanHalfAngle(nuA, nuB));
            Assert.Equal(1.0, MeshWeights.VectorTanHalfAngle(Vector3d.AxisX, Vector3d.Zero));

            Assert.True(MathUtil.IsFinite(MeshWeights.VectorTanHalfAngle(a, -a)));
            Assert.Equal(0.0, MeshWeights.VectorTanHalfAngle(new Vector3d(double.NaN, 0, 0), a));
        }

        [Fact]
        public void MixedExponentCoordinates_DoNotFlushTinyComponentsToZero()
        {
            // B1 counterexample 1: right triangle with large shared x=1e151 and tiny z=1e-170.
            var tri = new DMesh3();
            int a = tri.AppendVertex(new Vector3d(1e151, 0, 0));
            int b = tri.AppendVertex(new Vector3d(1e151, 1e100, 0));
            int c = tri.AppendVertex(new Vector3d(1e151, 0, 1e-170));
            tri.AppendTriangle(a, b, c);
            double area = MeshWeights.VoronoiArea(tri, a);
            Assert.True(MathUtil.IsFinite(area) && Math.Abs(area - 0.25e-70) / 0.25e-70 < 1e-12, $"expected 0.25e-70, got {area}");

            // B1 counterexample 2: planar 1-ring at y=1e-200 with x around 1e151.
            var ring = new DMesh3();
            int v0 = ring.AppendVertex(new Vector3d(1e151, 1e-200, 0));
            int[] rv = {
                ring.AppendVertex(new Vector3d(1e151 + 1e140, 1e-200, 0)),
                ring.AppendVertex(new Vector3d(1e151, 1e-200, 1e140)),
                ring.AppendVertex(new Vector3d(1e151 - 1e140, 1e-200, 0)),
                ring.AppendVertex(new Vector3d(1e151, 1e-200, -1e140)),
            };
            for (int i = 0; i < 4; ++i)
                ring.AppendTriangle(v0, rv[i], rv[(i + 1) % 4]);

            Assert.Equal(1e-200, MeshWeights.OneRingCentroid(ring, v0).y);
            Assert.Equal(1e-200, MeshWeights.CotanCentroid(ring, v0).y);
            Assert.Equal(1e-200, MeshWeights.MeanValueCentroid(ring, v0).y);
        }
    }
}
