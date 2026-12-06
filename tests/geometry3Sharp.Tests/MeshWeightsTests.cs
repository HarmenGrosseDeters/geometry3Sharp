using System;
using System.Collections.Generic;
using System.Linq;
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
        public void ExtremeOverflowAndDegenerateFallbacks_KillEveryFallbackMutant()
        {
            // OneRingCentroid overflow fallback: at offset (1e308, 1e308, 1e308), summing 5 neighbors (~5e308)
            // overflows double.MaxValue to +Infinity on master.
            Vector3d hugeOff = new Vector3d(1e308, 1e308, 1e308);
            DMesh3 hugeOneRing = AsymmetricFan(1e307, hugeOff);
            Vector3d gotOneHuge = MeshWeights.OneRingCentroid(hugeOneRing, 0);
            Assert.True(gotOneHuge.IsFinite, $"OneRingCentroid overflowed at 1e308 offset: {gotOneHuge}");
            Vector3d refOne = MeshWeights.OneRingCentroid(AsymmetricFan(1.0), 0);
            Assert.True(((gotOneHuge - hugeOff) / 1e307).Distance(refOne) < 1e-11);

            // VoronoiArea obtuse overflow fallback: obtuse triangle with edges ~1e100 has finite area 0.5e200
            // (Voronoi area 0.25e200), but Vij.Cross(Vik).Length = sqrt(1e400) = +Infinity on master.
            var obtuseHuge = new DMesh3();
            int oa = obtuseHuge.AppendVertex(Vector3d.Zero);
            int ob = obtuseHuge.AppendVertex(new Vector3d(1e100, 0, 0));
            int oc = obtuseHuge.AppendVertex(new Vector3d(-1e100, 1e100, 0));
            obtuseHuge.AppendTriangle(oa, ob, oc);
            double gotObtuseArea = MeshWeights.VoronoiArea(obtuseHuge, oa);
            Assert.True(MathUtil.IsFinite(gotObtuseArea) && Math.Abs(gotObtuseArea - 0.25e200) / 0.25e200 < 1e-12,
                $"Expected 0.25e200, got {gotObtuseArea}");

            // CotanCentroid opp_v2 overflow fallback: edge (v0,v1) has opp_v1 with LengthSquared=0.89e308 (passes upstream)
            // and opp_v2 with LengthSquared=2.5e308 (overflows Normalized to Zero on master -> aborts to v0).
            var opp2Mesh = new DMesh3();
            int v0 = opp2Mesh.AppendVertex(Vector3d.Zero);
            int v1 = opp2Mesh.AppendVertex(new Vector3d(1e154, 0, 0));
            int v2 = opp2Mesh.AppendVertex(new Vector3d(0.5e154, 0.8e154, 0));
            int v3 = opp2Mesh.AppendVertex(new Vector3d(0.5e154, -1.5e154, 0));
            opp2Mesh.AppendTriangle(v0, v1, v2);   // opp_v1 = v2 (0.89e308 < MaxValue)
            opp2Mesh.AppendTriangle(v1, v0, v3);   // opp_v2 = v3 (2.5e308 -> +Infinity)
            Vector3d gotCotOpp2 = MeshWeights.CotanCentroid(opp2Mesh, v0);
            Assert.True(gotCotOpp2.IsFinite && gotCotOpp2.Distance(Vector3d.Zero) > 1e153,
                $"Expected non-zero cotan centroid on opp_v2 overflow mesh, got {gotCotOpp2}");

            // MeanValueCentroid on scaled path with coincident neighbor must skip the coincident edge (not abort to Vi).
            DMesh3 coincTiny = AsymmetricFan(1e-12);
            Vector3d tinyV0 = coincTiny.GetVertex(0);
            coincTiny.SetVertex(1, tinyV0);
            Vector3d gotMvcTinyCoinc = MeshWeights.MeanValueCentroid(coincTiny, 0);
            Assert.True(gotMvcTinyCoinc.IsFinite && gotMvcTinyCoinc.Distance(tinyV0) > 1e-14,
                $"Expected scaled MeanValueCentroid to skip coincident edge, got {gotMvcTinyCoinc}");

            // MeanValueCentroid at edges 1e-7, 2e6, and ECEF in um (5e12, edges 1e6) must stay bit-for-bit on upstream path.
            foreach (var (s, off) in new[] { (1e-7, Vector3d.Zero), (2e6, Vector3d.Zero), (1e6, new Vector3d(5e12, 4e12, 3e12)) }) {
                DMesh3 m = AsymmetricFan(s, off);
                Vector3d Vi = m.GetVertex(0);
                Vector3d vSum = Vector3d.Zero;
                double wSum = 0;
                int vj = -1, o1 = -1, o2 = -1, t1 = -1, t2 = -1;
                foreach (int eid in m.VtxEdgesItr(0)) {
                    o2 = -1;
                    m.GetVtxNbrhood(eid, 0, ref vj, ref o1, ref o2, ref t1, ref t2);
                    Vector3d Vj = m.GetVertex(vj);
                    Vector3d vVj = Vj - Vi;
                    double len = vVj.Normalize();
                    double w = MeshWeights.VectorTanHalfAngle(vVj, (m.GetVertex(o1) - Vi).Normalized);
                    if (o2 != -1)
                        w += MeshWeights.VectorTanHalfAngle(vVj, (m.GetVertex(o2) - Vi).Normalized);
                    w /= len;
                    vSum += w * Vj;
                    wSum += w;
                }
                Assert.Equal(vSum / wSum, MeshWeights.MeanValueCentroid(m, 0));
            }
        }

        [Fact]
        public void UtmOffsetWithLargeMixedSignCotanWeights_StaysAccurate()
        {
            DMesh3 BuildMesh(Vector3d offset)
            {
                var m = new DMesh3();
                int v0 = m.AppendVertex(offset + new Vector3d(0.0, 0.0, 0.0));
                int v1 = m.AppendVertex(offset + new Vector3d(1.0, 0.0, 0.0));
                int v2 = m.AppendVertex(offset + new Vector3d(0.5, 0.005, 0.0));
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
            double err = (shiftedCot - utm).Distance(localCot);
            Assert.True(err < 1e-7, $"UTM cotan error={err}");

            Vector3d localMvc = MeshWeights.MeanValueCentroid(local, 0);
            Vector3d shiftedMvc = MeshWeights.MeanValueCentroid(shifted, 0);
            Assert.True((shiftedMvc - utm).Distance(localMvc) < 1e-7);
        }

        [Fact]
        public void MeanValueCentroid_180DegreeDegenerateTriangle_StaysFiniteAndDoesNotOverflow()
        {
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
        public void VectorTanHalfAngle_AccurateForSmallAndNearPi_PinsUpstreamGateAndNonUnitValues()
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

            // Unit vectors with cosAngle = 0.95 (between 0.9 and 0.999999999999) must match upstream bit-for-bit
            // (kills loosening the 0.999999999999 gate to 0.9).
            Vector3d uMid = new Vector3d(0.95, Math.Sqrt(1.0 - 0.95 * 0.95), 0.0);
            double midCos = a.Dot(uMid);
            double expectedMid = Math.Sqrt(MathUtil.Clamp((1 - midCos) / (1 + midCos), 0, double.MaxValue));
            Assert.Equal(BitConverter.DoubleToInt64Bits(expectedMid), BitConverter.DoubleToInt64Bits(MeshWeights.VectorTanHalfAngle(a, uMid)));

            // Non-unit vectors whose dot exceeds 0.999999999999 must still match upstream bit-for-bit
            // (kills removing the near-unit length guard).
            Vector3d nuHighA = new Vector3d(2.0, 0.0, 0.0);
            Vector3d nuHighB = new Vector3d(0.49999999999975, 0.01, 0.0);
            double dotHigh = nuHighA.Dot(nuHighB);
            Assert.True(dotHigh > 0.999999999999);
            double expectedHigh = Math.Sqrt(MathUtil.Clamp((1 - dotHigh) / (1 + dotHigh), 0, double.MaxValue));
            Assert.Equal(BitConverter.DoubleToInt64Bits(expectedHigh), BitConverter.DoubleToInt64Bits(MeshWeights.VectorTanHalfAngle(nuHighA, nuHighB)));
            Assert.Equal(1.0, MeshWeights.VectorTanHalfAngle(Vector3d.AxisX, Vector3d.Zero));

            Assert.True(MathUtil.IsFinite(MeshWeights.VectorTanHalfAngle(a, -a)));
            // Upstream returns NaN for NaN inputs.
            Assert.True(double.IsNaN(MeshWeights.VectorTanHalfAngle(new Vector3d(double.NaN, 0, 0), a)));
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

        [Fact]
        public void VoronoiArea_NearRightTinyAngleAndScaledObtuseOther_ExactAndKillMutants()
        {
            // Item 3a: near-90 deg + tiny angle clamps VectorCot in upstream (7e-7 relative error);
            // the (a1 == 0 && a2 == 0) fallback recovers the exact Voronoi area to ~1e-17.
            DMesh3 grid = new GriddedRectGenerator() { EdgeVertices = 5 }.Generate().MakeDMesh();
            grid.SetVertex(6, new Vector3d(1e-6, 3e-7, 0));
            double area = MeshWeights.VoronoiArea(grid, 6);
            Assert.True(Math.Abs(area - 0.046875073250985965) < 1e-15, $"expected 0.046875073250985965, got {area:R}");

            // Item 3b: scaled Voronoi obtuse-at-another-vertex (0.25 * triArea = 0.125 * dblAreaMant).
            // Kills changing 0.125 -> 0.25 in VoronoiTriangleAreaScaled.
            double scale = Math.Pow(2.0, -500);
            var obtuse = new DMesh3();
            int vi = obtuse.AppendVertex(Vector3d.Zero);
            int vj = obtuse.AppendVertex(new Vector3d(scale, 0, 0));
            int vk = obtuse.AppendVertex(new Vector3d(2.0 * scale, scale, 0)); // angle at vj is 135 deg (obtuse), triArea = 0.5 * scale^2
            obtuse.AppendTriangle(vi, vj, vk);
            double expected = 0.125 * scale * scale; // 0.25 * (0.5 * scale^2)
            double got = MeshWeights.VoronoiArea(obtuse, vi);
            Assert.True(Math.Abs(got - expected) / expected < 1e-14, $"expected {expected:R}, got {got:R}");
        }

        [Theory]
        [InlineData(1e-9)]
        [InlineData(1e-17)]
        public void MeanValueCentroid_SingleNearDuplicateNeighborAtUnitScale_MatchesUpstreamSkip(double offset)
        {
            // 5x5 grid with one neighbor of the center moved 1e-9 or 1e-17 away at unit scale.
            // Upstream skips that single edge (len < ZeroTolerance) and uses VectorTanHalfAngle(vVj, Zero) == 1
            // when the 1e-17 neighbor appears as an opposite vertex; must stay on the upstream path bit-identically.
            DMesh3 grid = new GriddedRectGenerator() { EdgeVertices = 5 }.Generate().MakeDMesh();
            int center = grid.VertexIndices().First(v => grid.GetVertex(v).Length < 1e-9);
            int nbr = grid.VtxVerticesItr(center).First();
            Vector3d vc = grid.GetVertex(center);
            grid.SetVertex(nbr, vc + new Vector3d(offset, 0, 0));

            // Compute upstream reference directly (skipping len_vVj < ZeroTolerance).
            Vector3d vSum = Vector3d.Zero;
            double wSum = 0;
            int v_j = DMesh3.InvalidID, opp1 = DMesh3.InvalidID, opp2 = DMesh3.InvalidID, t1 = DMesh3.InvalidID, t2 = DMesh3.InvalidID;
            foreach (int eid in grid.VtxEdgesItr(center)) {
                opp1 = opp2 = DMesh3.InvalidID;
                grid.GetVtxNbrhood(eid, center, ref v_j, ref opp1, ref opp2, ref t1, ref t2);
                Vector3d Vj = grid.GetVertex(v_j);
                Vector3d vVj = Vj - vc;
                double len = vVj.Normalize();
                if (len < MathUtil.ZeroTolerance) continue;
                double w = MeshWeights.VectorTanHalfAngle(vVj, (grid.GetVertex(opp1) - vc).Normalized);
                if (opp2 != DMesh3.InvalidID)
                    w += MeshWeights.VectorTanHalfAngle(vVj, (grid.GetVertex(opp2) - vc).Normalized);
                w /= len;
                vSum += w * Vj;
                wSum += w;
            }
            Vector3d expected = vSum / wSum;
            Vector3d actual = MeshWeights.MeanValueCentroid(grid, center);
            Assert.Equal(expected, actual);
        }
    }
}
