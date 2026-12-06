using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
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

        static ulong HashMeshVertices(DMesh3 m)
        {
            ulong h = 14695981039346656037UL;
            foreach (int vid in m.VertexIndices()) {
                Vector3d v = m.GetVertex(vid);
                h = (h ^ (ulong)BitConverter.DoubleToInt64Bits(v.x)) * 1099511628211UL;
                h = (h ^ (ulong)BitConverter.DoubleToInt64Bits(v.y)) * 1099511628211UL;
                h = (h ^ (ulong)BitConverter.DoubleToInt64Bits(v.z)) * 1099511628211UL;
            }
            return h;
        }

        // Exact copy of the pre-#2215 master MeanValueCentroid fast path (absolute 1e-8 / 2.22e-16 cutoffs),
        // used to prove bit-for-bit identity on ordinary meshes and to demonstrate master's scale-flip defects.
        static Vector3d MasterMeanValueCentroid(DMesh3 mesh, int v_i)
        {
            Vector3d Vi = mesh.GetVertex(v_i);
            if (!Vi.IsFinite)
                return Vi;
            Vector3d vSum = Vector3d.Zero;
            double wSum = 0;
            bool hasNonCoincident = false;
            int v_j = DMesh3.InvalidID, opp_v1 = DMesh3.InvalidID, opp_v2 = DMesh3.InvalidID;
            int t1 = DMesh3.InvalidID, t2 = DMesh3.InvalidID;
            foreach (int eid in mesh.VtxEdgesItr(v_i)) {
                opp_v1 = DMesh3.InvalidID;
                opp_v2 = DMesh3.InvalidID;
                mesh.GetVtxNbrhood(eid, v_i, ref v_j, ref opp_v1, ref opp_v2, ref t1, ref t2);
                if (opp_v1 == DMesh3.InvalidID)
                    return Vi;
                Vector3d Vj = mesh.GetVertex(v_j);
                Vector3d Vo1 = mesh.GetVertex(opp_v1);
                if (!Vj.IsFinite || !Vo1.IsFinite)
                    return Vi;
                Vector3d dVj = Vj - Vi;
                if (dVj == Vector3d.Zero)
                    continue;
                hasNonCoincident = true;
                Vector3d vVj = dVj;
                double len_vVj = vVj.Normalize();
                if (len_vVj < MathUtil.ZeroTolerance)
                    continue;
                Vector3d vVdelta = (Vo1 - Vi).Normalized;
                double w_ij = MeshWeights.VectorTanHalfAngle(vVj, vVdelta);
                if (opp_v2 != DMesh3.InvalidID) {
                    Vector3d Vo2 = mesh.GetVertex(opp_v2);
                    if (!Vo2.IsFinite)
                        return Vi;
                    Vector3d vVgamma = (Vo2 - Vi).Normalized;
                    w_ij += MeshWeights.VectorTanHalfAngle(vVj, vVgamma);
                }
                w_ij /= len_vVj;
                vSum += w_ij * Vj;
                wSum += w_ij;
            }
            if (!hasNonCoincident || !MathUtil.IsFinite(wSum) || wSum < MathUtil.ZeroTolerance || !vSum.IsFinite)
                return Vi;
            return vSum / wSum;
        }

        static void AssertBitEqual(Vector3d expected, Vector3d actual, string context)
        {
            Assert.True(
                BitConverter.DoubleToInt64Bits(expected.x) == BitConverter.DoubleToInt64Bits(actual.x) &&
                BitConverter.DoubleToInt64Bits(expected.y) == BitConverter.DoubleToInt64Bits(actual.y) &&
                BitConverter.DoubleToInt64Bits(expected.z) == BitConverter.DoubleToInt64Bits(actual.z),
                $"{context}: expected {expected:R} != actual {actual:R}");
        }

        [Fact]
        public void MeanValueCentroid_OrdinaryMeshesAndCallers_BitIdenticalToMaster()
        {
            DMesh3 MakeSphere() => new Sphere3Generator_NormalizedCube { Radius = 1.0, EdgeVertices = 6 }.Generate().MakeDMesh();
            DMesh3 MakeTorus() => ScenarioInputs.ContouredTorus(new ScenarioInputs.TorusImplicit { R = 1.0, r = 0.35 }, 2.6 / 8.0);
            DMesh3 MakeRemeshedCyl() {
                DMesh3 m = new CappedCylinderGenerator { BaseRadius = 1.0f, TopRadius = 1.0f, Height = 2.0f, Slices = 12 }.Generate().MakeDMesh();
                var r = new Remesher(m) { SmoothType = Remesher.SmoothTypes.Uniform };
                r.SetTargetEdgeLength(0.35);
                for (int i = 0; i < 3; ++i) r.BasicRemeshPass();
                return m;
            }

            Vector3d utm = new Vector3d(632117.25, 5712043.5, 113.75);
            double[] originScales = { Math.Pow(2.0, -10), Math.Pow(2.0, -5), 1.0, Math.Pow(2.0, 5), Math.Pow(2.0, 10) };
            double[] utmScales = { Math.Pow(2.0, -10), 1.0, Math.Pow(2.0, 10) };

            // Pinned master (origin/master 8fb8c315) hashes at scale 1 (origin and UTM):
            var pinned = new Dictionary<(string, string), (ulong mvc, ulong smooth)> {
                { ("sphere", "origin"), (0x69D209C590387555UL, 0x6E225793FE1366C2UL) },
                { ("sphere", "utm"), (0x128BF3F649651054UL, 0x61AF8C5009821BECUL) },
                { ("torus", "origin"), (0x0DB060B4565AFEE0UL, 0xF5E95E8D9FACB9EDUL) },
                { ("torus", "utm"), (0x47FA31FBCA4E352AUL, 0x72EF21573A4372BDUL) },
                { ("remeshed_cyl", "origin"), (0xD0CEA78D3FE10652UL, 0xA41FCC68133BAB75UL) },
                { ("remeshed_cyl", "utm"), (0x00324A79CAA681C3UL, 0x0DC437CBB9AA2868UL) },
            };

            foreach (var (name, factory) in new (string, Func<DMesh3>)[] {
                ("sphere", MakeSphere), ("torus", MakeTorus), ("remeshed_cyl", MakeRemeshedCyl) }) {
                foreach (var (frameName, offset, scales) in new[] {
                    ("origin", Vector3d.Zero, originScales), ("utm", utm, utmScales) }) {
                    foreach (double scale in scales) {
                        DMesh3 m = factory();
                        if (scale != 1.0) MeshTransforms.Scale(m, scale);
                        if (offset != Vector3d.Zero) MeshTransforms.Translate(m, offset);

                        ulong hMvc = 14695981039346656037UL;
                        foreach (int vid in m.VertexIndices()) {
                            Vector3d got = MeshWeights.MeanValueCentroid(m, vid);
                            Vector3d master = MasterMeanValueCentroid(m, vid);
                            AssertBitEqual(master, got, $"{name} {frameName} scale={scale} vid={vid}");
                            hMvc = (hMvc ^ (ulong)BitConverter.DoubleToInt64Bits(got.x)) * 1099511628211UL;
                            hMvc = (hMvc ^ (ulong)BitConverter.DoubleToInt64Bits(got.y)) * 1099511628211UL;
                            hMvc = (hMvc ^ (ulong)BitConverter.DoubleToInt64Bits(got.z)) * 1099511628211UL;
                        }

                        // One MeshIterativeSmooth (MeanValue) pass must match the master formula bit-for-bit.
                        const double alpha = 0.25;
                        DMesh3 smActual = new DMesh3(m);
                        var op = new MeshIterativeSmooth(smActual, smActual.VertexIndices().ToArray(), true) {
                            Alpha = alpha, Rounds = 1, SmoothType = MeshIterativeSmooth.SmoothTypes.MeanValue
                        };
                        Assert.True(op.Smooth());

                        DMesh3 smMaster = new DMesh3(m);
                        var masterPos = new Dictionary<int, Vector3d>();
                        foreach (int vid in m.VertexIndices()) {
                            Vector3d v = m.GetVertex(vid);
                            Vector3d c = MasterMeanValueCentroid(m, vid);
                            masterPos[vid] = (1.0 - alpha) * v + alpha * c;
                        }
                        foreach (var kv in masterPos)
                            smMaster.SetVertex(kv.Key, kv.Value);

                        Assert.Equal("", Invariance.Difference(smMaster, smActual));
                        if (scale == 1.0) {
                            var exp = pinned[(name, frameName)];
                            Assert.Equal(exp.mvc, hMvc);
                            Assert.Equal(exp.smooth, HashMeshVertices(smActual));
                        }
                    }
                }
            }

            // Library callers Remesher and RemesherPro (SmoothType = MeanValue) on an ordinary mesh stay bit-identical to master.
            DMesh3 rm1 = MakeSphere();
            var rem1 = new Remesher(rm1) { SmoothType = Remesher.SmoothTypes.MeanValue, SmoothSpeedT = 0.25 };
            rem1.SetTargetEdgeLength(0.35);
            rem1.BasicRemeshPass();
            Assert.Equal(0x0868904E35115DECUL, HashMeshVertices(rm1));

            DMesh3 rm2 = MakeSphere();
            var rem2 = new RemesherPro(rm2) { SmoothType = Remesher.SmoothTypes.MeanValue, SmoothSpeedT = 0.25 };
            rem2.SetTargetEdgeLength(0.35);
            rem2.FastestRemesh();
            Assert.Equal(0xC92AE5B155C8D896UL, HashMeshVertices(rm2));

            // Determinism and reuse: repeated calls and serial vs parallel runs match bit-for-bit.
            DMesh3 detBase = MakeSphere();
            DMesh3 det1 = new DMesh3(detBase), det2 = new DMesh3(detBase), detSerial = new DMesh3(detBase);
            var smoothOp = new MeshIterativeSmooth(det1, det1.VertexIndices().ToArray(), true) {
                Alpha = 0.2, Rounds = 2, SmoothType = MeshIterativeSmooth.SmoothTypes.MeanValue
            };
            Assert.True(smoothOp.Smooth());
            Assert.True(new MeshIterativeSmooth(det2, det2.VertexIndices().ToArray(), true) {
                Alpha = 0.2, Rounds = 2, SmoothType = MeshIterativeSmooth.SmoothTypes.MeanValue
            }.Smooth());
            ScenarioParts.Serial(() => new MeshIterativeSmooth(detSerial, detSerial.VertexIndices().ToArray(), true) {
                Alpha = 0.2, Rounds = 2, SmoothType = MeshIterativeSmooth.SmoothTypes.MeanValue
            }.Smooth());
            Assert.Equal("", Invariance.Difference(det1, det2));
            Assert.Equal("", Invariance.Difference(det1, detSerial));
        }

        [Fact]
        public void MeanValueCentroid_Reproducer2215_InvariantOverAllSimilarities()
        {
            // 1. Pipeline chain from #2215: cylinder 3 0 | MiteredOffset 784685 | Smooth 522324.
            PipelineChain c1 = PipelineChain.Parse("cylinder 3 0 | MiteredOffset 784685 | Smooth 522324");
            Assert.Null(PipelineFuzzer.Run(c1, new PipelineOptions { ForcedFrame = "scale 2^-10", ForcedStep = "Smooth" }));

            // Also test the exact pre-#2178 sliver mesh from MiteredOffset 784685 (SimplifyFlatRegions = false,
            // 206 triangles, minEdge ~2.43e-6 which crossed absolute 1e-8 under 2^-10 on master) over Similarity.All().
            DMesh3 cyl = PipelineFuzzer.BuildInput(c1);
            var rngO = new Random(784685);
            bool outward = rngO.Next(2) == 0;
            double frac = 0.01 + 0.05 * rngO.NextDouble();
            double miterLimit = 2.0 + 3.0 * rngO.NextDouble();
            var off = new MeshMiteredOffset {
                Mesh = new DMesh3(cyl),
                Mode = outward ? MeshMiteredOffset.OffsetModes.Outward : MeshMiteredOffset.OffsetModes.Inward,
                Distance = cyl.CachedBounds.MaxDim * frac,
                MiterLimit = miterLimit,
                SafeRounding = true,
                SimplifyFlatRegions = false,
                MaxPieces = 150000
            };
            Assert.True(off.Compute());
            DMesh3 sliverMesh = off.Result;
            Assert.NotNull(sliverMesh);

            var rngS = new Random(522324);
            double alpha = 0.1 + 0.3 * rngS.NextDouble();
            int rounds = 1 + rngS.Next(5);
            var stype = (MeshIterativeSmooth.SmoothTypes)rngS.Next(3);
            Assert.Equal(MeshIterativeSmooth.SmoothTypes.MeanValue, stype);

            DMesh3 RunSmooth(DMesh3 input)
            {
                DMesh3 work = new DMesh3(input);
                var op = new MeshIterativeSmooth(work, work.VertexIndices().ToArray(), true) {
                    Alpha = alpha, Rounds = rounds, SmoothType = stype
                };
                Assert.True(op.Smooth());
                return work;
            }

            DMesh3 baseSliver = RunSmooth(sliverMesh);
            Assert.True(baseSliver.IsClosed());
            foreach (int vid in baseSliver.VertexIndices())
                Assert.True(baseSliver.GetVertex(vid).IsFinite);

            foreach (Similarity s in Similarity.All()) {
                DMesh3 moved = Invariance.Transformed(sliverMesh, s);
                DMesh3 smoothed = RunSmooth(moved);
                Assert.Equal(sliverMesh.TriangleCount, smoothed.TriangleCount);
                Assert.True(smoothed.IsClosed(), $"{s.Name}: result not closed");
                foreach (int vid in smoothed.VertexIndices())
                    Assert.True(smoothed.GetVertex(vid).IsFinite, $"{s.Name}: non-finite vertex {vid}");
                DMesh3 back = Invariance.MappedBack(smoothed, s);
                if (s.IsExact) {
                    Assert.Equal("", Invariance.Difference(baseSliver, back));
                } else {
                    double maxDiff = 0;
                    foreach (int vid in baseSliver.VertexIndices())
                        maxDiff = Math.Max(maxDiff, baseSliver.GetVertex(vid).Distance(back.GetVertex(vid)));
                    Assert.True(maxDiff < 1e-4, $"{s.Name}: max vertex diff {maxDiff}");
                }
            }
        }

        [Fact]
        public void MeanValueCentroid_Seed1007505Utm_InvariantOverAllSimilarities()
        {
            // Seed 1007505 (long chain with FarOffset to UTM and Smooth 767079): failed on master under scale 2^-10.
            // Run the prefix once up to step 14 (Smooth 767079) and verify Smooth 767079 over every frame of Similarity.All()
            // (including scale 2^-10 and scale 2^10 bit-for-bit).
            PipelineChain c1007505 = PipelineFuzzer.GenerateLong(1007505);
            DMesh3 utmInput = PipelineFuzzer.BuildInput(c1007505);
            int smoothIdx = -1;
            for (int i = 0; i < c1007505.Steps.Count; ++i) {
                if (c1007505.Steps[i].Name == "Smooth" && c1007505.Steps[i].Seed == 767079) {
                    smoothIdx = i;
                    break;
                }
                FuzzStepResult sr = PipelineFuzzer.FindStep(c1007505.Steps[i].Name, PipelineFuzzer.AllSteps)
                    .Run(new DMesh3(utmInput), new Random(c1007505.Steps[i].Seed));
                if (!sr.Skipped && sr.Mesh != null)
                    utmInput = sr.Mesh;
            }
            Assert.True(smoothIdx >= 0);
            Assert.True(utmInput.CachedBounds.Center.y > 5e6, "Expected UTM-shifted mesh entering Smooth 767079");

            PipelineStep smoothStep = PipelineFuzzer.FindStep("Smooth", PipelineFuzzer.AllSteps);
            FuzzStepResult utmBase = smoothStep.Run(new DMesh3(utmInput), new Random(767079));
            Assert.Null(utmBase.Error);
            Assert.NotNull(utmBase.Mesh);

            foreach (Similarity s in Similarity.All()) {
                DMesh3 moved = Invariance.Transformed(utmInput, s);
                FuzzStepResult r = smoothStep.Run(moved, new Random(767079));
                Assert.Null(r.Error);
                Assert.NotNull(r.Mesh);
                Assert.Equal(utmInput.TriangleCount, r.Mesh.TriangleCount);
                foreach (int vid in r.Mesh.VertexIndices())
                    Assert.True(r.Mesh.GetVertex(vid).IsFinite, $"1007505 {s.Name}: non-finite vertex {vid}");
                if (s.IsExact) {
                    DMesh3 back = Invariance.MappedBack(r.Mesh, s);
                    Assert.Equal("", Invariance.Difference(utmBase.Mesh, back));
                }
            }
        }

        // Helper: 5-neighbor fan where neighbor 0 is placed at a configurable offset/length along +X,
        // and neighbors 1..4 are at O(1) distance (L_max = sqrt(1 + 0.04) ~ 1.0198 at scale 1).
        static DMesh3 SliverNeighborFan(double sliverLen, double scale = 1.0, Vector3d? offset = null)
        {
            Vector3d t = offset ?? Vector3d.Zero;
            var m = new DMesh3();
            int v0 = m.AppendVertex(t);
            Vector3d[] ring = {
                new Vector3d(sliverLen, 0.0, 0.0),
                new Vector3d(0.4, 0.9, 0.1),
                new Vector3d(-0.8, 0.6, -0.05),
                new Vector3d(-1.0, -0.2, 0.08),
                new Vector3d(0.2, -0.9, -0.1),
            };
            int[] rv = new int[ring.Length];
            for (int i = 0; i < ring.Length; ++i)
                rv[i] = m.AppendVertex(t + scale * ring[i]);
            for (int i = 0; i < ring.Length; ++i)
                m.AppendTriangle(v0, rv[i], rv[(i + 1) % ring.Length]);
            return m;
        }

        // Helper: 3-triangle narrow-angle fan where every angle at v0 is ~2*epsAngle radians (so tan(theta/2) ~ epsAngle).
        // All edges have length ~1 at scale 1, so wSum * L_max ~ 6 * epsAngle.
        static DMesh3 NarrowAngleFan(double epsAngle, double scale = 1.0, Vector3d? offset = null)
        {
            Vector3d t = offset ?? Vector3d.Zero;
            var m = new DMesh3();
            int v0 = m.AppendVertex(t);
            double c = Math.Cos(epsAngle), s = Math.Sin(epsAngle);
            int v1 = m.AppendVertex(t + scale * new Vector3d(1.0, 0.0, 0.0));
            int v2 = m.AppendVertex(t + scale * new Vector3d(c, s, 0.0));
            int v3 = m.AppendVertex(t + scale * new Vector3d(c, 0.0, s));
            m.AppendTriangle(v0, v1, v2);
            m.AppendTriangle(v0, v2, v3);
            m.AppendTriangle(v0, v3, v1);
            return m;
        }

        [Fact]
        public void MeanValueCentroid_ScaleRelativeThresholds_FixAllMasterDefects()
        {
            double sDown = Math.Pow(2.0, -10);
            double sUp = Math.Pow(2.0, 10);

            // Defect 1: edge < 1e-8 * L_max and > 1e-8 at large scale (2^10).
            // At scale 1: sliverLen = 1e-10 < 1e-8 (skipped). At scale 2^10: 1.024e-7 >= 1e-8 (master kept it!).
            {
                DMesh3 m1 = SliverNeighborFan(1e-10, 1.0);
                DMesh3 mUp = SliverNeighborFan(1e-10, sUp);
                DMesh3 mDown = SliverNeighborFan(1e-10, sDown);
                // Show master flipped branch between scale 1 and scale 2^10:
                Assert.NotEqual(MasterMeanValueCentroid(m1, 0) * sUp, MasterMeanValueCentroid(mUp, 0));
                // New implementation is bit-identical across 2^-10, 1, 2^10:
                Vector3d c1 = MeshWeights.MeanValueCentroid(m1, 0);
                AssertBitEqual(c1 * sUp, MeshWeights.MeanValueCentroid(mUp, 0), "Defect 1 scale 2^10");
                AssertBitEqual(c1 * sDown, MeshWeights.MeanValueCentroid(mDown, 0), "Defect 1 scale 2^-10");
                AssertBitEqual(MasterMeanValueCentroid(m1, 0), c1, "Defect 1 matches master at unit scale");
            }

            // Defect 2: edge >= 1e-8 * L_max and < 1e-8 at small scale (2^-10).
            // At scale 1: sliverLen = 5e-6 >= 1e-8 (kept). At scale 2^-10: 4.88e-9 < 1e-8 (master skipped it!).
            {
                DMesh3 m1 = SliverNeighborFan(5e-6, 1.0);
                DMesh3 mDown = SliverNeighborFan(5e-6, sDown);
                DMesh3 mUp = SliverNeighborFan(5e-6, sUp);
                // Show master flipped branch between scale 1 and scale 2^-10:
                Assert.NotEqual(MasterMeanValueCentroid(m1, 0) * sDown, MasterMeanValueCentroid(mDown, 0));
                // New implementation is bit-identical across 2^-10, 1, 2^10:
                Vector3d c1 = MeshWeights.MeanValueCentroid(m1, 0);
                AssertBitEqual(c1 * sDown, MeshWeights.MeanValueCentroid(mDown, 0), "Defect 2 scale 2^-10");
                AssertBitEqual(c1 * sUp, MeshWeights.MeanValueCentroid(mUp, 0), "Defect 2 scale 2^10");
                AssertBitEqual(MasterMeanValueCentroid(m1, 0), c1, "Defect 2 matches master at unit scale");
            }

            // Defect 3a: wSum near old absolute 1e-8 cutoff (above relWeightTol: wSum * L_max ~ 2e-6 >= 1e-8).
            // At scale 2^10, wSum ~ 2e-9 < 1e-8 so master aborted/jumped to scaled fallback; now bit-identical across scales!
            {
                double eps = 5e-7; // tan(eps/2) ~ 2.5e-7, 3 edges -> wSum * L_max ~ 1.8e-6 >= 1e-8
                DMesh3 m1 = NarrowAngleFan(eps, 1.0);
                DMesh3 mDown = NarrowAngleFan(eps, sDown);
                DMesh3 mUp = NarrowAngleFan(eps, sUp);
                // Master aborted to Vi at scale 2^10 while moving away from Vi at scale 1:
                Assert.NotEqual(Vector3d.Zero, MasterMeanValueCentroid(m1, 0));
                Assert.Equal(Vector3d.Zero, MasterMeanValueCentroid(mUp, 0));
                Vector3d c1 = MeshWeights.MeanValueCentroid(m1, 0);
                Assert.True(c1.Length > 0.5);
                AssertBitEqual(c1 * sDown, MeshWeights.MeanValueCentroid(mDown, 0), "Defect 3a scale 2^-10");
                AssertBitEqual(c1 * sUp, MeshWeights.MeanValueCentroid(mUp, 0), "Defect 3a scale 2^10");
                AssertBitEqual(MasterMeanValueCentroid(m1, 0), c1, "Defect 3a matches master at unit scale");
            }

            // Defect 3b: finite, non-underflowed wSum with wSum * L_max < 1e-8 returns Vi directly at every scale
            // (including extreme scale 2^-500), matching upstream 1.0.324 at unit scale.
            {
                double eps = 5e-10; // wSum * L_max ~ 1.8e-9 < 1e-8
                DMesh3 m1 = NarrowAngleFan(eps, 1.0);
                DMesh3 mDown = NarrowAngleFan(eps, sDown);
                DMesh3 mUp = NarrowAngleFan(eps, sUp);
                DMesh3 mTiny = NarrowAngleFan(eps, Math.Pow(2.0, -500));
                // Master moved at scale 2^-10 (wSum ~ 1.8e-6 >= 1e-8) and returned Vi at scale 1:
                Assert.NotEqual(Vector3d.Zero, MasterMeanValueCentroid(mDown, 0));
                Assert.Equal(Vector3d.Zero, MasterMeanValueCentroid(m1, 0));
                // New implementation returns Vi at all scales:
                Assert.Equal(m1.GetVertex(0), MeshWeights.MeanValueCentroid(m1, 0));
                Assert.Equal(mDown.GetVertex(0), MeshWeights.MeanValueCentroid(mDown, 0));
                Assert.Equal(mUp.GetVertex(0), MeshWeights.MeanValueCentroid(mUp, 0));
                Assert.Equal(mTiny.GetVertex(0), MeshWeights.MeanValueCentroid(mTiny, 0));
            }

            // Defect 4a & 4b: opposite-vertex dDelta / dGamma length crossing absolute MathUtil.Epsilon (2.22e-16).
            // Neighbor 0 is skipped as a short edge (< 1e-8 * L_max), and appears as opp_v2 of edge (0,1) and opp_v1 of edge (0,4).
            {
                // 4a: len = 1e-15 at scale 1 (> 2.22e-16), becomes 9.77e-19 <= 2.22e-16 at scale 2^-10.
                DMesh3 m1 = SliverNeighborFan(1e-15, 1.0);
                DMesh3 mDown = SliverNeighborFan(1e-15, sDown);
                Assert.NotEqual(MasterMeanValueCentroid(m1, 0) * sDown, MasterMeanValueCentroid(mDown, 0));
                Vector3d c1 = MeshWeights.MeanValueCentroid(m1, 0);
                AssertBitEqual(c1 * sDown, MeshWeights.MeanValueCentroid(mDown, 0), "Defect 4a scale 2^-10");
                AssertBitEqual(MasterMeanValueCentroid(m1, 0), c1, "Defect 4a matches master at unit scale");

                // 4b: len = 1e-17 at scale 1 (<= 2.22e-16), becomes 1.024e-14 > 2.22e-16 at scale 2^10.
                DMesh3 m1b = SliverNeighborFan(1e-17, 1.0);
                DMesh3 mUpb = SliverNeighborFan(1e-17, sUp);
                Assert.NotEqual(MasterMeanValueCentroid(m1b, 0) * sUp, MasterMeanValueCentroid(mUpb, 0));
                Vector3d c1b = MeshWeights.MeanValueCentroid(m1b, 0);
                AssertBitEqual(c1b * sUp, MeshWeights.MeanValueCentroid(mUpb, 0), "Defect 4b scale 2^10");
                AssertBitEqual(MasterMeanValueCentroid(m1b, 0), c1b, "Defect 4b matches master at unit scale");
            }

            // Scaled path consistency: at extreme scales (2^-500, 2^500), a sliver < 1e-8 * L_max is skipped
            // identically to unit scale (matching fast path up to floating-point rounding).
            {
                DMesh3 mUnit = SliverNeighborFan(1e-10, 1.0);
                Vector3d cUnit = MeshWeights.MeanValueCentroid(mUnit, 0);
                foreach (double extreme in new[] { Math.Pow(2.0, -500), Math.Pow(2.0, 500) }) {
                    DMesh3 mExt = SliverNeighborFan(1e-10, extreme);
                    Vector3d cExt = MeshWeights.MeanValueCentroid(mExt, 0);
                    Assert.True(cExt.IsFinite);
                    Assert.True((cExt / extreme).Distance(cUnit) < 1e-12, $"Extreme scale {extreme} mismatch");
                }
            }
        }

        [Fact]
        public void MeanValueCentroid_KillsFirstEdgeAndRelativeFactorMutants()
        {
            // Mutant M2: swapping L_max for the first incident edge's length.
            // Build a fan whose FIRST edge in VtxEdgesItr(0) has length 1e-3, longest edge has length 1.0,
            // and a third edge has length 5e-9 (below 1e-8 * 1.0 = 1e-8, above 1e-8 * 1e-3 = 1e-11).
            {
                var m = new DMesh3();
                int v0 = m.AppendVertex(Vector3d.Zero);
                int v1 = m.AppendVertex(new Vector3d(1e-3, 0.0, 0.0));    // first edge (0,1): len = 1e-3
                int v2 = m.AppendVertex(new Vector3d(0.0, 5e-9, 0.0));    // short edge (0,2): len = 5e-9
                int v3 = m.AppendVertex(new Vector3d(-1.0, 0.3, 0.1));    // long edge (0,3): len > 1.0
                int v4 = m.AppendVertex(new Vector3d(-0.2, -1.0, -0.1));  // long edge (0,4): len > 1.0
                m.AppendTriangle(v0, v1, v2);
                m.AppendTriangle(v0, v2, v3);
                m.AppendTriangle(v0, v3, v4);
                m.AppendTriangle(v0, v4, v1);

                // Verify iteration order truly puts the 1e-3 edge first:
                int firstEid = m.VtxEdgesItr(v0).First();
                Index2i fev = m.GetEdgeV(firstEid);
                double firstLen = m.GetVertex(fev.a).Distance(m.GetVertex(fev.b));
                Assert.True(firstLen < 2e-3, $"Expected first edge len ~1e-3, got {firstLen}");

                // With true L_max (~1.048), edge (0,2) of length 5e-9 < 1e-8 * L_max MUST be skipped,
                // so centroid moves far from v0 (toward v1, v3, v4); keeping 5e-9 gives huge weight ~2e8 pulling to ~0.
                Vector3d got = MeshWeights.MeanValueCentroid(m, v0);
                Assert.True(got.Length > 1e-4, $"Expected 5e-9 edge skipped via L_max (not pulled by firstEdgeLen), got {got}");
            }

            // Mutants M3a/M3b: changing relEdgeTol (1e-8 -> 1e-6 or 1e-10).
            {
                // Edge length 3.5e-8 * L_max: KEPT at 1e-8, SKIPPED if loosened to 1e-6.
                DMesh3 kept = SliverNeighborFan(3.5e-8, 1.0);
                Vector3d cKept = MeshWeights.MeanValueCentroid(kept, 0);
                // When the 3.5e-8 edge is kept, its weight (~1 / 3.5e-8 ~ 3e7) dominates and pulls centroid very close to 0.
                Assert.True(cKept.Length < 1e-5, $"Expected 3.5e-8 edge kept (kills 1e-8 -> 1e-6), got len={cKept.Length}");

                // Edge length 3e-9 * L_max: SKIPPED at 1e-8, KEPT if tightened to 1e-10.
                DMesh3 skipped = SliverNeighborFan(3e-9, 1.0);
                Vector3d cSkipped = MeshWeights.MeanValueCentroid(skipped, 0);
                // When the 3e-9 edge is skipped, centroid is the O(1) average of the remaining neighbors (len > 0.05).
                Assert.True(cSkipped.Length > 0.05, $"Expected 3e-9 edge skipped (kills 1e-8 -> 1e-10), got len={cSkipped.Length}");
            }

            // Mutants M3c/M3d: changing relWeightTol (1e-8 -> 1e-6 or 1e-10) and M4 (returning scaled fallback instead of Vi).
            {
                // wSum * L_max ~ 3.4e-8 >= 1e-8 -> moves away from Vi (kills 1e-8 -> 1e-6).
                DMesh3 above = NarrowAngleFan(1e-8, 1.0); // 3 edges * ~2*tan(0.5e-8) ~ 3.4e-8
                Vector3d cAbove = MeshWeights.MeanValueCentroid(above, 0);
                Assert.True(cAbove.Length > 0.5, $"Expected moved centroid for wSum*L_max ~ 3.4e-8 (kills 1e-8 -> 1e-6), got {cAbove}");

                // wSum * L_max ~ 3.4e-9 < 1e-8 -> returns exact Vi (kills 1e-8 -> 1e-10 and kills scaled fallback).
                DMesh3 below = NarrowAngleFan(1e-9, 1.0);
                Assert.Equal(below.GetVertex(0), MeshWeights.MeanValueCentroid(below, 0));
            }
        }
    }
}
