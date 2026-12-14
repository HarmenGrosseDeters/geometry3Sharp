using System;
using System.Collections.Generic;
using Xunit;
using g3;
using gs;

namespace geometry3Sharp.Tests
{
    public class HeatGeodesicTriageTests
    {
        static void AssertBitEqual(double expected, double actual)
        {
            Assert.Equal(
                BitConverter.DoubleToInt64Bits(expected),
                BitConverter.DoubleToInt64Bits(actual));
        }

        static DMesh3 TransformBy(DMesh3 mesh, Similarity s)
        {
            return Invariance.Transformed(mesh, s);
        }

        // Closed manifold [0, 1] x [0, 1] x [0, L] bar with a dense fine band z in [0, 0.2] and long triangles z in [0.2, L].
        // Exercises non-uniform CAD aspect ratios (#2750 cause H2) where meanEdge << L.
        static DMesh3 BuildNonUniformCadBar(int fineRings = 12, double fineEnd = 0.2, double totalLength = 10.0)
        {
            var zs = new List<double>();
            for (int i = 0; i <= fineRings; ++i)
                zs.Add(fineEnd * i / fineRings);
            zs.Add(totalLength);

            var mesh = new DMesh3();
            int nRings = zs.Count;
            var ringVerts = new int[nRings][];
            for (int r = 0; r < nRings; ++r) {
                double z = zs[r];
                ringVerts[r] = new[] {
                    mesh.AppendVertex(new Vector3d(0.0, 0.0, z)),
                    mesh.AppendVertex(new Vector3d(1.0, 0.0, z)),
                    mesh.AppendVertex(new Vector3d(1.0, 1.0, z)),
                    mesh.AppendVertex(new Vector3d(0.0, 1.0, z))
                };
            }
            for (int r = 0; r < nRings - 1; ++r) {
                int[] a = ringVerts[r];
                int[] b = ringVerts[r + 1];
                for (int e = 0; e < 4; ++e) {
                    int en = (e + 1) & 3;
                    mesh.AppendTriangle(a[e], a[en], b[e]);
                    mesh.AppendTriangle(a[en], b[en], b[e]);
                }
            }
            // Bottom cap (z = 0) and top cap (z = totalLength), consistently oriented outward.
            mesh.AppendTriangle(ringVerts[0][0], ringVerts[0][2], ringVerts[0][1]);
            mesh.AppendTriangle(ringVerts[0][0], ringVerts[0][3], ringVerts[0][2]);
            int top = nRings - 1;
            mesh.AppendTriangle(ringVerts[top][0], ringVerts[top][1], ringVerts[top][2]);
            mesh.AppendTriangle(ringVerts[top][0], ringVerts[top][2], ringVerts[top][3]);
            return mesh;
        }

        // Smooth closed procedural torus centered at origin.
        static DMesh3 BuildTorus(int nu, int nv, double majorR, double minorR)
        {
            var mesh = new DMesh3();
            var vid = new int[nu, nv];
            for (int i = 0; i < nu; ++i) {
                double theta = 2.0 * Math.PI * i / nu;
                double ct = Math.Cos(theta), st = Math.Sin(theta);
                for (int j = 0; j < nv; ++j) {
                    double phi = 2.0 * Math.PI * j / nv;
                    double cp = Math.Cos(phi), sp = Math.Sin(phi);
                    double r = majorR + minorR * cp;
                    vid[i, j] = mesh.AppendVertex(new Vector3d(r * ct, r * st, minorR * sp));
                }
            }
            for (int i = 0; i < nu; ++i) {
                int inx = (i + 1) % nu;
                for (int j = 0; j < nv; ++j) {
                    int jnx = (j + 1) % nv;
                    mesh.AppendTriangle(vid[i, j], vid[inx, j], vid[inx, jnx]);
                    mesh.AppendTriangle(vid[i, j], vid[inx, jnx], vid[i, jnx]);
                }
            }
            return mesh;
        }

        static double MeanEdgeLength(DMesh3 mesh)
        {
            double sum = 0;
            int cnt = 0;
            foreach (int eid in mesh.EdgeIndices()) {
                Index2i ev = mesh.GetEdgeV(eid);
                sum += (mesh.GetVertex(ev.a) - mesh.GetVertex(ev.b)).Length;
                ++cnt;
            }
            return cnt > 0 ? sum / cnt : 0;
        }

        [Fact]
        public void AnalyticCanary_UnitSphere_ConvergesAndIsScaleInvariant()
        {
            int[] resolutions = { 8, 16, 32 };
            var meanRels = new double[resolutions.Length];
            var maxRels = new double[resolutions.Length];

            DMesh3 sphere16 = null;
            int src16 = -1;
            double[] dist16 = null;

            for (int k = 0; k < resolutions.Length; ++k) {
                DMesh3 sphere = new Sphere3Generator_NormalizedCube { Radius = 1.0, EdgeVertices = resolutions[k] }.Generate().MakeDMesh();
                Assert.True(sphere.CheckValidity());
                Assert.True(sphere.IsClosed());

                int src = -1;
                double bestZ = double.NegativeInfinity;
                foreach (int v in sphere.VertexIndices()) {
                    double z = sphere.GetVertex(v).z;
                    if (z > bestZ) { bestZ = z; src = v; }
                }

                var heat = new MeshGeodesicDistance(sphere);
                Assert.True(heat.Compute(new[] { src }));
                Assert.Equal(0.0, heat.Distance[src]);

                double sumRel = 0, maxRel = 0;
                int nCmp = 0;
                Vector3d pSrc = sphere.GetVertex(src).Normalized;
                foreach (int v in sphere.VertexIndices()) {
                    double d = heat.Distance[v];
                    Assert.True(MathUtil.IsFinite(d) && d >= 0.0, $"Non-finite/negative sphere distance {d}");
                    double cosAngle = Math.Max(-1.0, Math.Min(1.0, pSrc.Dot(sphere.GetVertex(v).Normalized)));
                    double exact = Math.Acos(cosAngle);
                    if (exact > 0.2) {
                        double rel = Math.Abs(d - exact) / exact;
                        sumRel += rel;
                        maxRel = Math.Max(maxRel, rel);
                        ++nCmp;
                    }
                }
                meanRels[k] = sumRel / nCmp;
                maxRels[k] = maxRel;

                if (resolutions[k] == 16) {
                    sphere16 = sphere;
                    src16 = src;
                    dist16 = (double[])heat.Distance.Clone();
                }
            }

            Assert.True(meanRels[2] < meanRels[1], $"Expected convergence ev=16 ({meanRels[1]:E3}) -> ev=32 ({meanRels[2]:E3})");
            Assert.True(meanRels[1] < meanRels[0], $"Expected convergence ev=8 ({meanRels[0]:E3}) -> ev=16 ({meanRels[1]:E3})");
            Assert.True(meanRels[2] < 0.02, $"Unit sphere ev=32 mean rel error {meanRels[2]:P2}");
            Assert.True(maxRels[2] < 0.06, $"Unit sphere ev=32 max rel error {maxRels[2]:P2}");

            // Reuse & Determinism on ev=16
            var reusable = new MeshGeodesicDistance(sphere16);
            Assert.True(reusable.Compute(new[] { src16 }));
            int altSrc = (src16 + 17) % sphere16.MaxVertexID;
            Assert.True(reusable.Compute(new[] { altSrc }));
            Assert.True(reusable.Compute(new[] { src16 }));
            foreach (int v in sphere16.VertexIndices())
                AssertBitEqual(dist16[v], reusable.Distance[v]);

            // Similarity.All()
            foreach (Similarity s in Similarity.All()) {
                DMesh3 transformed = TransformBy(sphere16, s);
                var gs = new MeshGeodesicDistance(transformed);
                Assert.True(gs.Compute(new[] { src16 }));
                foreach (int v in sphere16.VertexIndices()) {
                    double normalized = gs.Distance[v] / s.Scale;
                    if (s.IsExact) {
                        AssertBitEqual(dist16[v], normalized);
                    } else {
                        double diff = Math.Abs(normalized - dist16[v]);
                        double tol = s == Similarity.RotatedUtmMillimetre ? 0.01 : 1e-4;
                        Assert.True(diff < tol, $"{s.Name} sphere mismatch {diff:E3}");
                    }
                }
            }
        }

        [Fact]
        public void NonUniformCadBar_IntrinsicRefineRemovesUnderestimation()
        {
            DMesh3 bar = BuildNonUniformCadBar();
            Assert.True(bar.CheckValidity());
            Assert.True(bar.IsClosed());

            int src = 0; // corner at z = 0
            Vector3d pSrc = bar.GetVertex(src);
            double diag = bar.GetBounds().Diagonal.Length;

            var poly = new PolyhedralGeodesicDistance(bar);
            Assert.Equal(PolyhedralGeodesicStatus.Ok, poly.Compute(new[] { src }));

            var heatDefault = new MeshGeodesicDistance(bar) { IntrinsicRefine = false };
            Assert.True(heatDefault.Compute(new[] { src }));

            var heatRefined = new MeshGeodesicDistance(bar) { IntrinsicRefine = true };
            Assert.True(heatRefined.Compute(new[] { src }));
            Assert.NotNull(heatRefined.Refinement);
            Assert.True(heatRefined.Refinement.InsertedVertices > 0);

            // Verify far end (z = 10): default heat severely underestimates below Euclidean lower bound,
            // while opt-in IntrinsicRefine removes the underestimation and tracks polyhedral closely.
            double maxDefEuclidGap = 0, maxRefEuclidGap = 0, maxRefPolyRel = 0;
            foreach (int v in bar.VertexIndices()) {
                double dDef = heatDefault.Distance[v];
                double dRef = heatRefined.Distance[v];
                double dPoly = poly.Distance[v];
                Assert.True(MathUtil.IsFinite(dDef) && dDef >= 0.0);
                Assert.True(MathUtil.IsFinite(dRef) && dRef >= 0.0);

                double euclid = (bar.GetVertex(v) - pSrc).Length;
                if (euclid > 5.0) {
                    maxDefEuclidGap = Math.Max(maxDefEuclidGap, (euclid - dDef) / euclid);
                    maxRefEuclidGap = Math.Max(maxRefEuclidGap, (euclid - dRef) / diag);
                    maxRefPolyRel = Math.Max(maxRefPolyRel, Math.Abs(dRef - dPoly) / dPoly);
                }
            }

            Assert.True(maxDefEuclidGap > 0.20, $"Expected severe CAD underestimation on default, got {maxDefEuclidGap:P2}");
            Assert.True(maxRefEuclidGap < 0.015, $"Expected IntrinsicRefine to eliminate below-Euclid gap, got {maxRefEuclidGap:E3}");
            Assert.True(maxRefPolyRel < 0.08 && maxRefPolyRel < 0.5 * maxDefEuclidGap,
                $"Expected IntrinsicRefine within 8% (and <0.5x default gap {maxDefEuclidGap:P2}) of polyhedral on far cap, got {maxRefPolyRel:P2}");

            // Similarity invariance on IntrinsicRefine path
            foreach (Similarity s in Similarity.All()) {
                DMesh3 mT = TransformBy(bar, s);
                var ht = new MeshGeodesicDistance(mT) { IntrinsicRefine = true };
                Assert.True(ht.Compute(new[] { src }));
                // Coplanar quad diagonals of BuildNonUniformCadBar have exact zero area-Delaunay margin; 1e7-shifted
                // RotatedUtmMillimetre rounding flips intrinsic edge flips differently, bounded by one bar cross-section.
                double tol = s == Similarity.RotatedUtmMillimetre ? 0.05 * diag : 1e-4 * diag;
                foreach (int v in bar.VertexIndices()) {
                    double norm = ht.Distance[v] / s.Scale;
                    if (s.IsExact) {
                        AssertBitEqual(heatRefined.Distance[v], norm);
                    } else {
                        double diff = Math.Abs(norm - heatRefined.Distance[v]);
                        Assert.True(diff < tol, $"{s.Name} divergence {diff:E3}");
                    }
                }
            }
        }

        [Fact]
        public void ThinTorus_DocumentsHeatOverestimateEnvelopeVsPolyhedral()
        {
            DMesh3 torus = BuildTorus(nu: 64, nv: 24, majorR: 1.0, minorR: 0.08);
            Assert.True(torus.CheckValidity());
            Assert.True(torus.IsClosed());

            double meanEdge = MeanEdgeLength(torus);
            int src = 0;

            var poly = new PolyhedralGeodesicDistance(torus);
            Assert.Equal(PolyhedralGeodesicStatus.Ok, poly.Compute(new[] { src }));

            var heat1 = new MeshGeodesicDistance(torus);
            var heat2 = new MeshGeodesicDistance(torus);
            Assert.True(heat1.Compute(new[] { src }));
            Assert.True(heat2.Compute(new[] { src }));

            int outsideFlatBand = 0, cmp = 0;
            double maxRel = 0;
            foreach (int v in torus.VertexIndices()) {
                AssertBitEqual(heat1.Distance[v], heat2.Distance[v]);
                double dh = heat1.Distance[v];
                double dp = poly.Distance[v];
                Assert.True(MathUtil.IsFinite(dh) && dh >= 0.0);
                if (dp > 0.1) {
                    ++cmp;
                    if (Math.Abs(dh - dp) > 0.02 * dp + 0.5 * meanEdge) ++outsideFlatBand;
                    maxRel = Math.Max(maxRel, Math.Abs(dh - dp) / dp);
                }
            }

            // Documents #2750 smooth curved/thin-feature regime: a clean smooth closed thin torus (r/R=0.08)
            // already exceeds the flat-surface 2% + 0.5*meanEdge band (>1% of vertices) while remaining finite and bounded.
            double outsideFrac = (double)outsideFlatBand / cmp;
            Assert.True(outsideFrac > 0.05, $"Expected smooth thin torus outside-band > 5%, got {outsideFrac:P2}");
            Assert.True(maxRel < 0.35, $"Thin torus max relative discrepancy unexpectedly huge: {maxRel:P2}");
        }
    }
}
