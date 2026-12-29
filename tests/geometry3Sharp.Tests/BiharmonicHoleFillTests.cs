// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    public class BiharmonicHoleFillTests
    {
        static DMesh3 SphereHole(double cosCut, int edgeVertices = 16)
        {
            var g = new Sphere3Generator_NormalizedCube { Radius = 1.0, EdgeVertices = edgeVertices };
            DMesh3 m = g.Generate().MakeDMesh();
            foreach (int t in m.TriangleIndices().ToList())
                if (m.GetTriCentroid(t).Normalized.z > cosCut)
                    m.RemoveTriangle(t, true, false);
            return m;
        }

        static DMesh3 GraphSurfaceHole(int gridN, double holeRadius, Func<double, double, double> zFunc)
        {
            var m = new DMesh3();
            int[,] vid = new int[gridN + 1, gridN + 1];
            for (int j = 0; j <= gridN; ++j)
                for (int i = 0; i <= gridN; ++i) {
                    double x = -1.0 + 2.0 * i / gridN;
                    double y = -1.0 + 2.0 * j / gridN;
                    vid[i, j] = m.AppendVertex(new Vector3d(x, y, zFunc(x, y)));
                }
            for (int j = 0; j < gridN; ++j)
                for (int i = 0; i < gridN; ++i) {
                    m.AppendTriangle(vid[i, j], vid[i + 1, j], vid[i + 1, j + 1]);
                    m.AppendTriangle(vid[i, j], vid[i + 1, j + 1], vid[i, j + 1]);
                }
            double r2 = holeRadius * holeRadius;
            foreach (int t in m.TriangleIndices().ToList()) {
                Vector3d c = m.GetTriCentroid(t);
                if (c.x * c.x + c.y * c.y < r2)
                    m.RemoveTriangle(t, true, false);
            }
            return m;
        }

        static DMesh3 Annulus(int n)
        {
            var m = new DMesh3();
            int[] inner = new int[n], outer = new int[n];
            for (int i = 0; i < n; ++i) {
                double a = 2.0 * Math.PI * i / n;
                inner[i] = m.AppendVertex(new Vector3d(Math.Cos(a), Math.Sin(a), 0));
                outer[i] = m.AppendVertex(new Vector3d(2.0 * Math.Cos(a), 2.0 * Math.Sin(a), 0));
            }
            for (int i = 0; i < n; ++i) {
                int j = (i + 1) % n;
                m.AppendTriangle(outer[i], outer[j], inner[j]);
                m.AppendTriangle(outer[i], inner[j], inner[i]);
            }
            return m;
        }

        static EdgeLoop SmallestLoop(DMesh3 m)
        {
            var loops = new MeshBoundaryLoops(m);
            Assert.True(loops.Count > 0);
            return loops.Loops.OrderBy(l => l.VertexCount).First();
        }

        static EdgeLoop InnerLoop(DMesh3 m)
        {
            var loops = new MeshBoundaryLoops(m);
            Assert.Equal(2, loops.Count);
            return loops.Loops.OrderBy(l => l.Vertices.Average(v => m.GetVertex(v).Length)).First();
        }

        static double MeanLoopEdgeLength(DMesh3 m, EdgeLoop loop)
        {
            double sum = 0;
            for (int i = 0; i < loop.EdgeCount; ++i) {
                Index2i ev = m.GetEdgeV(loop.Edges[i]);
                sum += m.GetVertex(ev.a).Distance(m.GetVertex(ev.b));
            }
            return sum / loop.EdgeCount;
        }

        static (double maxErr, double rmsErr) PatchSurfaceError(DMesh3 m, int[] tris, Func<Vector3d, double> signedDist)
        {
            var verts = new HashSet<int>();
            foreach (int t in tris) {
                Index3i tv = m.GetTriangle(t);
                verts.Add(tv.a); verts.Add(tv.b); verts.Add(tv.c);
            }
            double maxE = 0, sum2 = 0;
            int count = 0;
            foreach (int v in verts) {
                double e = Math.Abs(signedDist(m.GetVertex(v)));
                if (e > maxE) maxE = e;
                sum2 += e * e;
                count++;
            }
            foreach (int t in tris) {
                double e = Math.Abs(signedDist(m.GetTriCentroid(t)));
                if (e > maxE) maxE = e;
                sum2 += e * e;
                count++;
            }
            return (maxE, Math.Sqrt(sum2 / Math.Max(1, count)));
        }

        static double MaxSeamDihedralDeg(DMesh3 m, int[] patchTris)
        {
            var set = new HashSet<int>(patchTris);
            double maxDeg = 0;
            foreach (int tid in patchTris) {
                Index3i te = m.GetTriEdges(tid);
                for (int j = 0; j < 3; ++j) {
                    Index2i et = m.GetEdgeT(te[j]);
                    int other = (et.a == tid) ? et.b : et.a;
                    if (other == DMesh3.InvalidID || set.Contains(other))
                        continue;
                    double deg = BiharmonicHoleFill.NormalAngleR(
                        BiharmonicHoleFill.UnitTriNormal(m, tid),
                        BiharmonicHoleFill.UnitTriNormal(m, other)) * MathUtil.Rad2Deg;
                    if (deg > maxDeg) maxDeg = deg;
                }
            }
            return maxDeg;
        }

        [Theory]
        [InlineData(0.75)]
        [InlineData(0.42)]
        public void SphereCap_ReconstructsCurvatureBetterThanMinimalAndSmoothed(double cosCut)
        {
            DMesh3 src = SphereHole(cosCut);
            Func<Vector3d, double> dist = p => p.Length - 1.0;

            DMesh3 mMin = new DMesh3(src);
            var fMin = new MinimalHoleFill(mMin, SmallestLoop(mMin));
            Assert.True(fMin.Apply());
            var errMin = PatchSurfaceError(mMin, fMin.FillTriangles, dist);
            double seamMin = MaxSeamDihedralDeg(mMin, fMin.FillTriangles);

            DMesh3 mSmooth = new DMesh3(src);
            EdgeLoop lSmooth = SmallestLoop(mSmooth);
            var fSmooth = new SmoothedHoleFill(mSmooth, lSmooth) {
                TargetEdgeLength = MeanLoopEdgeLength(mSmooth, lSmooth),
                ConstrainToHoleInterior = true
            };
            Assert.True(fSmooth.Apply());
            var errSmooth = PatchSurfaceError(mSmooth, fSmooth.FillTriangles, dist);
            double seamSmooth = MaxSeamDihedralDeg(mSmooth, fSmooth.FillTriangles);

            DMesh3 mBih = new DMesh3(src);
            var fBih = new BiharmonicHoleFill(mBih, SmallestLoop(mBih));
            Assert.True(fBih.Apply(), fBih.FailureReason);
            Assert.Equal("", fBih.FailureReason);
            Assert.NotEmpty(fBih.FillTriangles);
            Assert.NotEmpty(fBih.FillVertices);
            Assert.True(mBih.CheckValidity(false, FailMode.ReturnOnly));
            Assert.True(mBih.IsClosed());
            Assert.True(Invariance.AllFinite(mBih));
            Assert.Equal(0, MeshRepairMetrics.SelfIntersections(mBih));

            var errBih = PatchSurfaceError(mBih, fBih.FillTriangles, dist);
            double seamBih = MaxSeamDihedralDeg(mBih, fBih.FillTriangles);

            // C^1 biharmonic fairing must beat both MinimalHoleFill and SmoothedHoleFill on curvature error & seam angle
            Assert.True(errBih.maxErr < errMin.maxErr * 0.4, $"maxErr {errBih.maxErr:F5} vs Minimal {errMin.maxErr:F5}");
            Assert.True(errBih.maxErr < errSmooth.maxErr * 0.85, $"maxErr {errBih.maxErr:F5} vs Smoothed {errSmooth.maxErr:F5}");
            Assert.True(errBih.rmsErr < errSmooth.rmsErr * 0.75, $"rmsErr {errBih.rmsErr:F5} vs Smoothed {errSmooth.rmsErr:F5}");
            Assert.True(seamBih < seamMin * 0.45, $"seam {seamBih:F1} vs Minimal {seamMin:F1}");
            Assert.True(seamBih < seamSmooth, $"seam {seamBih:F1} vs Smoothed {seamSmooth:F1}");
        }

        [Fact]
        public void ParaboloidAndSaddle_ReconstructSmoothlyWithC1Continuity()
        {
            // Paraboloid dome: z = -0.5 * (x^2 + y^2)
            DMesh3 par = GraphSurfaceHole(24, 0.45, (x, y) => -0.5 * (x * x + y * y));
            Func<Vector3d, double> parDist = p => p.z - (-0.5 * (p.x * p.x + p.y * p.y));
            var fPar = new BiharmonicHoleFill(par, SmallestLoop(par));
            Assert.True(fPar.Apply(), fPar.FailureReason);
            Assert.True(par.CheckValidity(false, FailMode.ReturnOnly));
            Assert.True(Invariance.AllFinite(par));
            Assert.Equal(0, MeshRepairMetrics.SelfIntersections(par));
            var parErr = PatchSurfaceError(par, fPar.FillTriangles, parDist);
            Assert.True(parErr.maxErr < 0.015, $"paraboloid maxErr too large: {parErr.maxErr:F5}");
            Assert.True(MaxSeamDihedralDeg(par, fPar.FillTriangles) < 6.0);

            // Hyperbolic saddle: z = 0.4 * (x^2 - y^2) — biharmonic should reconstruct almost exactly
            DMesh3 sadSrc = GraphSurfaceHole(24, 0.45, (x, y) => 0.4 * (x * x - y * y));
            Func<Vector3d, double> sadDist = p => p.z - 0.4 * (p.x * p.x - p.y * p.y);

            DMesh3 sadSmooth = new DMesh3(sadSrc);
            EdgeLoop ls = SmallestLoop(sadSmooth);
            var fSmooth = new SmoothedHoleFill(sadSmooth, ls) {
                TargetEdgeLength = MeanLoopEdgeLength(sadSmooth, ls),
                ConstrainToHoleInterior = true
            };
            Assert.True(fSmooth.Apply());
            var errSmooth = PatchSurfaceError(sadSmooth, fSmooth.FillTriangles, sadDist);

            DMesh3 sadBih = new DMesh3(sadSrc);
            var fSad = new BiharmonicHoleFill(sadBih, SmallestLoop(sadBih));
            Assert.True(fSad.Apply(), fSad.FailureReason);
            Assert.True(sadBih.CheckValidity(false, FailMode.ReturnOnly));
            Assert.True(Invariance.AllFinite(sadBih));
            Assert.Equal(0, MeshRepairMetrics.SelfIntersections(sadBih));
            var sadErr = PatchSurfaceError(sadBih, fSad.FillTriangles, sadDist);
            Assert.True(sadErr.maxErr < 0.002, $"saddle maxErr too large: {sadErr.maxErr:F5}");
            Assert.True(sadErr.maxErr < errSmooth.maxErr * 0.3, $"saddle biharmonic {sadErr.maxErr:F5} vs Smoothed {errSmooth.maxErr:F5}");
        }

        // the fill is remeshed without the gap rules that RegionRemesher has on by default (#4607): with them its vertices keep to the first, flat patch, and the fill gets other triangles
        [Fact]
        public void TheFillIsRemeshedWithoutTheGapRules()
        {
            DMesh3 m = SphereHole(0.42);
            var fill = new BiharmonicHoleFill(m, SmallestLoop(m));
            Assert.True(fill.Apply(), fill.FailureReason);
            Assert.Equal(662, fill.FillTriangles.Length);
        }

        [Fact]
        public void PlanarHole_StaysExactInPlane()
        {
            DMesh3 m = Annulus(12);
            var fill = new BiharmonicHoleFill(m, InnerLoop(m));
            Assert.True(fill.Apply(), fill.FailureReason);
            Assert.True(m.CheckValidity(false, FailMode.ReturnOnly));
            Assert.True(Invariance.AllFinite(m));
            Assert.Equal(0, MeshRepairMetrics.SelfIntersections(m));
            Assert.NotEmpty(fill.FillVertices);
            foreach (int vid in fill.FillVertices)
                Assert.True(Math.Abs(m.GetVertex(vid).z) < 1e-12, $"planar interior vertex drifted to z={m.GetVertex(vid).z}");
            foreach (int tid in fill.FillTriangles)
                Assert.True(Math.Abs(BiharmonicHoleFill.UnitTriNormal(m, tid).z - 1.0) < 1e-12);
        }

        [Fact]
        public void TriangleHole_3Vertices_FillsCleanlyDefaultAndSubdivided()
        {
            DMesh3 m1 = Annulus(3);
            var f1 = new BiharmonicHoleFill(m1, InnerLoop(m1));
            Assert.True(f1.Apply(), f1.FailureReason);
            Assert.Single(f1.FillTriangles);
            Assert.Empty(f1.FillVertices);
            Assert.True(m1.CheckValidity(false, FailMode.ReturnOnly));
            Assert.True(Invariance.AllFinite(m1));
            Assert.Equal(0, MeshRepairMetrics.SelfIntersections(m1));

            DMesh3 m2 = Annulus(3);
            var f2 = new BiharmonicHoleFill(m2, InnerLoop(m2)) { TargetEdgeLength = 0.5 };
            Assert.True(f2.Apply(), f2.FailureReason);
            Assert.True(f2.FillTriangles.Length > 1);
            Assert.NotEmpty(f2.FillVertices);
            Assert.True(m2.CheckValidity(false, FailMode.ReturnOnly));
            Assert.True(Invariance.AllFinite(m2));
            Assert.Equal(0, MeshRepairMetrics.SelfIntersections(m2));
        }

        [Fact]
        public void FairIterations_TwoBeatsOneOnCurvedCap()
        {
            DMesh3 src = SphereHole(0.42);
            Func<Vector3d, double> dist = p => p.Length - 1.0;

            DMesh3 m1 = new DMesh3(src);
            var f1 = new BiharmonicHoleFill(m1, SmallestLoop(m1)) { FairIterations = 1 };
            Assert.True(f1.Apply(), f1.FailureReason);
            Assert.True(Invariance.AllFinite(m1));
            Assert.Equal(0, MeshRepairMetrics.SelfIntersections(m1));
            var e1 = PatchSurfaceError(m1, f1.FillTriangles, dist);

            DMesh3 m2 = new DMesh3(src);
            var f2 = new BiharmonicHoleFill(m2, SmallestLoop(m2)) { FairIterations = 2 };
            Assert.True(f2.Apply(), f2.FailureReason);
            Assert.True(Invariance.AllFinite(m2));
            Assert.Equal(0, MeshRepairMetrics.SelfIntersections(m2));
            var e2 = PatchSurfaceError(m2, f2.FillTriangles, dist);

            Assert.True(e2.rmsErr < e1.rmsErr, $"2 iterations ({e2.rmsErr:F5}) should improve on 1 ({e1.rmsErr:F5})");
        }

        [Fact]
        public void SimilarityInvariance_AllTransforms_ClosedManifoldSmooth()
        {
            DMesh3 baseMesh = SphereHole(0.75, 12);
            EdgeLoop baseLoop = SmallestLoop(baseMesh);
            AxisAlignedBox3d loopBounds = AxisAlignedBox3d.Empty;
            foreach (int v in baseLoop.Vertices)
                loopBounds.Contain(baseMesh.GetVertex(v));
            double holeSize = loopBounds.DiagonalLength;

            DMesh3 refMesh = new DMesh3(baseMesh);
            var fRef = new BiharmonicHoleFill(refMesh, SmallestLoop(refMesh));
            Assert.True(fRef.Apply(), fRef.FailureReason);

            foreach (Similarity sim in Similarity.All()) {
                DMesh3 m = new DMesh3(baseMesh);
                foreach (int vid in m.VertexIndices())
                    m.SetVertex(vid, sim.Apply(m.GetVertex(vid)));
                var f = new BiharmonicHoleFill(m, SmallestLoop(m));
                Assert.True(f.Apply(), $"{sim.Name}: {f.FailureReason}");
                Assert.True(m.CheckValidity(false, FailMode.ReturnOnly), sim.Name);
                Assert.True(m.IsClosed(), sim.Name);
                Assert.True(Invariance.AllFinite(m), sim.Name);
                Assert.Equal(0, MeshRepairMetrics.SelfIntersections(m));

                if (sim.IsExact) {
                    Assert.Equal(fRef.FillTriangles.Length, f.FillTriangles.Length);
                    Assert.Equal(fRef.FillVertices.Length, f.FillVertices.Length);
                    Assert.Equal(
                        fRef.FillTriangles.Select(t => refMesh.GetTriangle(t)).ToArray(),
                        f.FillTriangles.Select(t => m.GetTriangle(t)).ToArray());
                    for (int i = 0; i < fRef.FillVertices.Length; ++i)
                        Assert.Equal(refMesh.GetVertex(fRef.FillVertices[i]), sim.Inverse(m.GetVertex(f.FillVertices[i])));
                } else {
                    // Non-power-of-two frames can take a slightly different discrete remesh split decision, so assert
                    // an absolute error bound relative to the hole size rather than a ratio to the reference run.
                    var invErr = PatchSurfaceError(m, f.FillTriangles, p => sim.Inverse(p).Length - 1.0);
                    Assert.True(invErr.maxErr < 0.035 * holeSize,
                        $"{sim.Name}: maxErr {invErr.maxErr:F5} ({invErr.maxErr / holeSize:F4} * holeSize)");
                    Assert.True(invErr.rmsErr < 0.015 * holeSize,
                        $"{sim.Name}: rmsErr {invErr.rmsErr:F5} ({invErr.rmsErr / holeSize:F4} * holeSize)");
                }
            }
        }

        [Theory]
        [InlineData(-200)]
        [InlineData(-100)]
        [InlineData(100)]
        [InlineData(200)]
        public void ExtremePowerOfTwoScales_BitIdentical(int exponent)
        {
            double scale = Math.Pow(2.0, exponent);
            double invScale = Math.Pow(2.0, -exponent);

            DMesh3 m0 = SphereHole(0.75, 12);
            DMesh3 m1 = new DMesh3(m0);
            foreach (int v in m1.VertexIndices())
                m1.SetVertex(v, m1.GetVertex(v) * scale);

            var f0 = new BiharmonicHoleFill(m0, SmallestLoop(m0));
            var f1 = new BiharmonicHoleFill(m1, SmallestLoop(m1));
            Assert.True(f0.Apply(), f0.FailureReason);
            Assert.True(f1.Apply(), f1.FailureReason);

            Assert.Equal(f0.FillTriangles.Length, f1.FillTriangles.Length);
            Assert.Equal(f0.FillVertices.Length, f1.FillVertices.Length);
            Assert.Equal(
                f0.FillTriangles.Select(t => m0.GetTriangle(t)).ToArray(),
                f1.FillTriangles.Select(t => m1.GetTriangle(t)).ToArray());
            for (int i = 0; i < f0.FillVertices.Length; ++i) {
                Vector3d p0 = m0.GetVertex(f0.FillVertices[i]);
                Vector3d p1 = m1.GetVertex(f1.FillVertices[i]) * invScale;
                Assert.Equal(p0, p1);
            }
            Assert.True(m1.CheckValidity(false, FailMode.ReturnOnly));
            Assert.True(m1.IsClosed());
            Assert.True(Invariance.AllFinite(m1));
            Assert.Equal(0, MeshRepairMetrics.SelfIntersections(m1));
        }

        [Fact]
        public void UtmOffset_PreservesCurvatureAccuracy()
        {
            Vector3d utm = new Vector3d(5700000.0, 350000.0, 1200.0);
            DMesh3 m0 = SphereHole(0.75, 12);
            DMesh3 mUtm = new DMesh3(m0);
            foreach (int v in mUtm.VertexIndices())
                mUtm.SetVertex(v, mUtm.GetVertex(v) + utm);

            var f0 = new BiharmonicHoleFill(m0, SmallestLoop(m0));
            var fUtm = new BiharmonicHoleFill(mUtm, SmallestLoop(mUtm));
            Assert.True(f0.Apply(), f0.FailureReason);
            Assert.True(fUtm.Apply(), fUtm.FailureReason);
            Assert.True(mUtm.CheckValidity(false, FailMode.ReturnOnly));
            Assert.True(mUtm.IsClosed());
            Assert.True(Invariance.AllFinite(mUtm));
            Assert.Equal(0, MeshRepairMetrics.SelfIntersections(mUtm));

            var err0 = PatchSurfaceError(m0, f0.FillTriangles, p => p.Length - 1.0);
            var errUtm = PatchSurfaceError(mUtm, fUtm.FillTriangles, p => (p - utm).Length - 1.0);
            Assert.True(Math.Abs(errUtm.maxErr - err0.maxErr) < 0.005 && Math.Abs(errUtm.rmsErr - err0.rmsErr) < 0.003,
                $"UTM maxErr {errUtm.maxErr:F5} (rms {errUtm.rmsErr:F5}) vs origin {err0.maxErr:F5} (rms {err0.rmsErr:F5})");
        }

        [Fact]
        public void ReuseAndDeterminism_BitIdenticalAndNoStateLeak()
        {
            DMesh3 s1 = SphereHole(0.75, 12);
            DMesh3 s2 = GraphSurfaceHole(18, 0.45, (x, y) => 0.4 * (x * x - y * y));

            DMesh3 ref1 = new DMesh3(s1);
            var fRef1 = new BiharmonicHoleFill(ref1, SmallestLoop(ref1));
            Assert.True(fRef1.Apply(), fRef1.FailureReason);

            DMesh3 ref2 = new DMesh3(s2);
            var fRef2 = new BiharmonicHoleFill(ref2, SmallestLoop(ref2));
            Assert.True(fRef2.Apply(), fRef2.FailureReason);

            // Reuse one instance across run 1, a failing repeat on the already-filled loop, and run 2
            DMesh3 m1 = new DMesh3(s1);
            EdgeLoop l1 = SmallestLoop(m1);
            var reused = new BiharmonicHoleFill(m1, l1);
            Assert.True(reused.Apply(), reused.FailureReason);
            Assert.Equal(
                fRef1.FillTriangles.Select(t => ref1.GetTriangle(t)).ToArray(),
                reused.FillTriangles.Select(t => m1.GetTriangle(t)).ToArray());
            Assert.Equal(
                fRef1.FillVertices.Select(v => ref1.GetVertex(v)).ToArray(),
                reused.FillVertices.Select(v => m1.GetVertex(v)).ToArray());

            // Repeating on the now-filled loop fails cleanly and clears outputs
            Assert.False(reused.Apply());
            Assert.NotEqual("", reused.FailureReason);
            Assert.Empty(reused.FillTriangles);
            Assert.Empty(reused.FillVertices);

            // Second distinct mesh matches a fresh instance bit-for-bit
            DMesh3 m2 = new DMesh3(s2);
            reused.Mesh = m2;
            reused.FillLoop = SmallestLoop(m2);
            Assert.True(reused.Apply(), reused.FailureReason);
            Assert.Equal("", reused.FailureReason);
            Assert.Equal(
                fRef2.FillTriangles.Select(t => ref2.GetTriangle(t)).ToArray(),
                reused.FillTriangles.Select(t => m2.GetTriangle(t)).ToArray());
            Assert.Equal(
                fRef2.FillVertices.Select(v => ref2.GetVertex(v)).ToArray(),
                reused.FillVertices.Select(v => m2.GetVertex(v)).ToArray());
        }

        [Fact]
        public void IntersectingObstacle_RefusedWithFullAtomicRollback()
        {
            DMesh3 m = Annulus(8);
            m.EnableTriangleGroups(5);
            int p0 = m.AppendVertex(new Vector3d(-0.2, -0.2, -0.5));
            int p1 = m.AppendVertex(new Vector3d(0.2, -0.2, -0.5));
            int p2 = m.AppendVertex(new Vector3d(0.0, 0.2, -0.5));
            int p3 = m.AppendVertex(new Vector3d(0.0, 0.0, 1.0));
            m.AppendTriangle(p0, p2, p1, 9);
            m.AppendTriangle(p0, p1, p3, 9);
            m.AppendTriangle(p1, p2, p3, 9);
            m.AppendTriangle(p2, p0, p3, 9);

            var trisBefore = m.TriangleIndices().ToDictionary(t => t, t => (m.GetTriangle(t), m.GetTriangleGroup(t)));
            var vertsBefore = m.VertexIndices().ToDictionary(v => v, v => m.GetVertex(v));

            var fill = new BiharmonicHoleFill(m, InnerLoop(m));
            Assert.False(fill.Apply());
            Assert.Contains("intersects", fill.FailureReason);
            Assert.Empty(fill.FillTriangles);
            Assert.Empty(fill.FillVertices);

            Assert.Equal(trisBefore.Count, m.TriangleCount);
            Assert.Equal(vertsBefore.Count, m.VertexCount);
            foreach (var kv in trisBefore) {
                Assert.True(m.IsTriangle(kv.Key));
                Assert.Equal(kv.Value.Item1, m.GetTriangle(kv.Key));
                Assert.Equal(kv.Value.Item2, m.GetTriangleGroup(kv.Key));
            }
            foreach (var kv in vertsBefore) {
                Assert.True(m.IsVertex(kv.Key));
                Assert.Equal(kv.Value, m.GetVertex(kv.Key));
            }
            Assert.True(m.CheckValidity(false, FailMode.ReturnOnly));

            // With CheckFill = false, the same mesh fills
            var uncheckedFill = new BiharmonicHoleFill(m, InnerLoop(m)) { CheckFill = false };
            Assert.True(uncheckedFill.Apply(), uncheckedFill.FailureReason);
            Assert.NotEmpty(uncheckedFill.FillTriangles);
        }

        [Fact]
        public void PreExistingSelfIntersectionInsidePatchBox_DoesNotBlockCleanFill()
        {
            // Two intersecting triangles floating above z = 0.5 (inside patchBox XY, disjoint from the z = 0 fill).
            // Fast fill-vs-mesh checking must NOT reject the fill due to input-vs-input intersections.
            DMesh3 m = Annulus(8);
            int a0 = m.AppendVertex(new Vector3d(-0.3, 0, 0.5));
            int a1 = m.AppendVertex(new Vector3d(0.3, 0, 0.5));
            int a2 = m.AppendVertex(new Vector3d(0, 0.3, 0.5));
            m.AppendTriangle(a0, a1, a2);
            int b0 = m.AppendVertex(new Vector3d(0, -0.1, 0.2));
            int b1 = m.AppendVertex(new Vector3d(0, 0.2, 0.2));
            int b2 = m.AppendVertex(new Vector3d(0, 0.05, 0.8));
            m.AppendTriangle(b0, b1, b2);
            Assert.True(MeshRepairMetrics.SelfIntersections(m) >= 1);

            EdgeLoop inner = new MeshBoundaryLoops(m).Loops
                .First(l => l.VertexCount == 8 && Math.Abs(m.GetVertex(l.Vertices[0]).Length - 1.0) < 0.01);
            var fill = new BiharmonicHoleFill(m, inner);
            Assert.True(fill.Apply(), fill.FailureReason);
            Assert.NotEmpty(fill.FillTriangles);
            Assert.True(m.CheckValidity(false, FailMode.ReturnOnly));
        }

        [Theory]
        [InlineData(0)]
        [InlineData(-60)]
        [InlineData(-200)]
        [InlineData(200)]
        public void PureSeamFold_RefusedAtExtremeScales(int exponent)
        {
            double scale = Math.Pow(2.0, exponent);
            var m = new DMesh3();
            int a = m.AppendVertex(new Vector3d(0, 0, 0) * scale);
            int b = m.AppendVertex(new Vector3d(1, 0, 0) * scale);
            int c = m.AppendVertex(new Vector3d(0, 1, 0) * scale);
            m.AppendTriangle(a, b, c);
            EdgeLoop loop = new MeshBoundaryLoops(m).Loops[0];

            var fill = new BiharmonicHoleFill(m, loop);
            Assert.False(fill.Apply());
            Assert.Contains("folds", fill.FailureReason);
            Assert.Equal(1, m.TriangleCount);
            Assert.Equal(3, m.VertexCount);
        }

        [Theory]
        [InlineData(0)]
        [InlineData(-60)]
        [InlineData(-200)]
        [InlineData(200)]
        public void KnifeEdgeWedge_AcceptedByFillIsSoundAtExtremeScales(int exponent)
        {
            // Sharp 177.14-degree wedge next to the seam (z = -0.05): inputSharpest raises limit to 175 deg.
            // Seam fold at ~173.4 deg (> 170 deg, < 175 deg) requires scale-safe UnitTriNormal for both seam and inputSharpest.
            double scale = Math.Pow(2.0, exponent);
            var m = new DMesh3();
            int v0 = m.AppendVertex(new Vector3d(0, 0, 0) * scale);
            int v1 = m.AppendVertex(new Vector3d(1, 0, 0) * scale);
            int v2 = m.AppendVertex(new Vector3d(0.5, 0.05, 0.05) * scale);
            int a1 = m.AppendVertex(new Vector3d(0.5, 1.0, 0.0) * scale);
            int b1 = m.AppendVertex(new Vector3d(0.5, 1.0, -0.05) * scale);
            // top face (v0, v1, a1) has +z normal; bottom face (v1, v0, b1) has ~-z normal -> 177.14 deg edge on (v0, v1)
            m.AppendTriangle(v0, v1, a1);
            m.AppendTriangle(v1, v0, b1);
            // fill triangle on seam edge (v1, a1) tilted ~173.4 deg against (v0, v1, a1) -> > 170 deg, < 175 deg
            int fillTid = m.AppendTriangle(v1, v2, a1);
            Assert.True(fillTid >= 0);

            double seamDeg = BiharmonicHoleFill.NormalAngleR(
                BiharmonicHoleFill.UnitTriNormal(m, 0),
                BiharmonicHoleFill.UnitTriNormal(m, fillTid)) * MathUtil.Rad2Deg;
            Assert.InRange(seamDeg, 170.5, 174.9);
            Assert.True(BiharmonicHoleFill.fill_is_sound(m, new List<int> { fillTid }),
                $"scale 2^{exponent}: sharp knife-edge seam ({seamDeg:F2} deg) should be accepted");
        }

        [Fact]
        public void VertexNormalsPreservedAndPopulatedForNewVertices()
        {
            DMesh3 m = SphereHole(0.75, 12);
            MeshNormals.QuickCompute(m);
            Assert.True(m.HasVertexNormals);
            var oldNormals = m.VertexIndices().ToDictionary(v => v, v => m.GetVertexNormal(v));

            var fill = new BiharmonicHoleFill(m, SmallestLoop(m));
            Assert.True(fill.Apply(), fill.FailureReason);
            Assert.NotEmpty(fill.FillVertices);

            foreach (var kv in oldNormals)
                Assert.Equal(kv.Value, m.GetVertexNormal(kv.Key));
            foreach (int vid in fill.FillVertices) {
                Vector3f n = m.GetVertexNormal(vid);
                Assert.True(n.IsFinite);
                Assert.InRange(n.Length, 0.99f, 1.01f);
            }
        }

        [Fact]
        public void RemeshRoundsZero_FillsWithoutAddingInteriorVertices()
        {
            DMesh3 m = SphereHole(0.75, 12);
            int vertsBefore = m.VertexCount;
            var fill = new BiharmonicHoleFill(m, SmallestLoop(m)) { RemeshRounds = 0 };
            Assert.True(fill.Apply(), fill.FailureReason);
            Assert.Empty(fill.FillVertices);
            Assert.Equal(vertsBefore, m.VertexCount);
            Assert.True(m.IsClosed());
            Assert.True(m.CheckValidity(false, FailMode.ReturnOnly));
        }

        [Fact]
        public void InvalidInputsAndOptions_RefusedWithoutMutatingMesh()
        {
            DMesh3 a6 = Annulus(6);
            EdgeLoop l6 = InnerLoop(a6);
            int tBefore = a6.TriangleCount, vBefore = a6.VertexCount;

            // Null mesh / null loop
            Assert.False(new BiharmonicHoleFill(null, l6).Apply());
            Assert.False(new BiharmonicHoleFill(a6, null).Apply());

            // Bad options
            Assert.False(new BiharmonicHoleFill(a6, l6) { TargetEdgeLength = -1 }.Apply());
            Assert.False(new BiharmonicHoleFill(a6, l6) { TargetEdgeLength = double.NaN }.Apply());
            Assert.False(new BiharmonicHoleFill(a6, l6) { TargetEdgeLength = double.PositiveInfinity }.Apply());
            Assert.False(new BiharmonicHoleFill(a6, l6) { RemeshRounds = -1 }.Apply());
            Assert.False(new BiharmonicHoleFill(a6, l6) { FairIterations = 0 }.Apply());
            Assert.False(new BiharmonicHoleFill(a6, l6) { MaxFillTriangles = 0 }.Apply());
            // TargetEdgeLength far too small for MaxFillTriangles -> clean pre-check refusal even with RemeshRounds = 1, no OOM
            var fCap = new BiharmonicHoleFill(a6, l6) { TargetEdgeLength = 1e-6, MaxFillTriangles = 500, RemeshRounds = 1 };
            Assert.False(fCap.Apply());
            Assert.Contains("TargetEdgeLength would exceed MaxFillTriangles", fCap.FailureReason);

            // Bad loops: < 3 verts, repeated vert, non-existent vert, chord (non-boundary), reversed orientation
            int[] v6 = l6.Vertices;
            Assert.False(new BiharmonicHoleFill(a6, new EdgeLoop(a6, new[] { v6[0], v6[1] }, new int[0], false)).Apply());
            Assert.False(new BiharmonicHoleFill(a6, new EdgeLoop(a6, new[] { v6[0], v6[1], v6[0], v6[2] }, new int[0], false)).Apply());
            Assert.False(new BiharmonicHoleFill(a6, new EdgeLoop(a6, new[] { v6[0], v6[1], 999999 }, new int[0], false)).Apply());
            Assert.False(new BiharmonicHoleFill(a6, new EdgeLoop(a6, new[] { v6[0], v6[2], v6[4] }, new int[0], false)).Apply());
            EdgeLoop rev = EdgeLoop.FromVertices(a6, Enumerable.Reverse(v6).ToArray(), false);
            var fRev = new BiharmonicHoleFill(a6, rev);
            Assert.False(fRev.Apply());
            Assert.Contains("orientation", fRev.FailureReason);

            Assert.Equal(tBefore, a6.TriangleCount);
            Assert.Equal(vBefore, a6.VertexCount);

            // Non-finite loop vertex
            DMesh3 nanMesh = Annulus(4);
            EdgeLoop lNan = InnerLoop(nanMesh);
            nanMesh.SetVertex(lNan.Vertices[0], new Vector3d(double.NaN, 0, 0));
            Assert.False(new BiharmonicHoleFill(nanMesh, lNan).Apply());

            // Degenerate all-coincident loop + collar
            DMesh3 coinc = Annulus(4);
            foreach (int vid in coinc.VertexIndices())
                coinc.SetVertex(vid, new Vector3d(1, 2, 3));
            var fCoinc = new BiharmonicHoleFill(coinc, InnerLoop(coinc));
            Assert.False(fCoinc.Apply());
            Assert.Contains("degenerate", fCoinc.FailureReason);

            // Overflowing extent (+/- 1e308)
            DMesh3 ovf = Annulus(4);
            EdgeLoop lOvf = InnerLoop(ovf);
            ovf.SetVertex(lOvf.Vertices[0], new Vector3d(-1e308, 0, 0));
            ovf.SetVertex(lOvf.Vertices[1], new Vector3d(1e308, 0, 0));
            var fOvf = new BiharmonicHoleFill(ovf, lOvf);
            Assert.False(fOvf.Apply());
            Assert.Contains("overflow", fOvf.FailureReason);
        }

        [Fact]
        public void NonFiniteCollarVertex_RefusedWithoutThrowingOrMutating()
        {
            // B1: an exterior collar vertex that is NaN or +Inf must return false cleanly (never throw EdgeLoop.FromVertices)
            foreach (double bad in new[] { double.NaN, double.PositiveInfinity }) {
                DMesh3 m = Annulus(6);
                EdgeLoop inner = InnerLoop(m);
                var loopSet = new HashSet<int>(inner.Vertices);
                int outerVid = m.VertexIndices().First(v => !loopSet.Contains(v));
                m.SetVertex(outerVid, new Vector3d(bad, 0, 0));
                int tBefore = m.TriangleCount, vBefore = m.VertexCount;

                var fill = new BiharmonicHoleFill(m, inner);
                Assert.False(fill.Apply());
                Assert.Contains("collar vertex is not finite", fill.FailureReason);
                Assert.Empty(fill.FillTriangles);
                Assert.Empty(fill.FillVertices);
                Assert.Equal(tBefore, m.TriangleCount);
                Assert.Equal(vBefore, m.VertexCount);
            }
        }

        [Fact]
        public void DegenerateCollinearLoop_RefusedByCheckFill()
        {
            // B2: a collinear 3-vertex loop produces a zero-area triangle; CheckFill must reject it and roll back
            DMesh3 m3 = Annulus(3);
            EdgeLoop l3 = InnerLoop(m3);
            m3.SetVertex(l3.Vertices[0], new Vector3d(0, 0, 0));
            m3.SetVertex(l3.Vertices[1], new Vector3d(0.5, 0, 0));
            m3.SetVertex(l3.Vertices[2], new Vector3d(1, 0, 0));
            int tBefore = m3.TriangleCount, vBefore = m3.VertexCount;

            var f3 = new BiharmonicHoleFill(m3, l3);
            Assert.False(f3.Apply());
            Assert.Contains("degenerate", f3.FailureReason);
            Assert.Equal(tBefore, m3.TriangleCount);
            Assert.Equal(vBefore, m3.VertexCount);

            // Coincident 4-vertex loop inside a non-coincident collar with explicit TargetEdgeLength > 0
            DMesh3 m4 = Annulus(4);
            EdgeLoop l4 = InnerLoop(m4);
            foreach (int v in l4.Vertices)
                m4.SetVertex(v, Vector3d.Zero);
            int t4Before = m4.TriangleCount, v4Before = m4.VertexCount;
            var f4 = new BiharmonicHoleFill(m4, l4) { TargetEdgeLength = 0.5 };
            Assert.False(f4.Apply());
            Assert.Equal(t4Before, m4.TriangleCount);
            Assert.Equal(v4Before, m4.VertexCount);
        }

        [Fact]
        public void FillVsFillIntersection_RejectedByFillIsSound()
        {
            // Two fill triangles that pierce each other (disjoint from any non-fill mesh triangles)
            var m = new DMesh3();
            int a0 = m.AppendVertex(new Vector3d(-1, 0, 0));
            int a1 = m.AppendVertex(new Vector3d(1, 0, 0));
            int a2 = m.AppendVertex(new Vector3d(0, 1, 0));
            int t0 = m.AppendTriangle(a0, a1, a2);

            int b0 = m.AppendVertex(new Vector3d(0, 0.2, -1));
            int b1 = m.AppendVertex(new Vector3d(0, 0.2, 1));
            int b2 = m.AppendVertex(new Vector3d(0, 0.8, 0));
            int t1 = m.AppendTriangle(b0, b1, b2);

            Assert.False(BiharmonicHoleFill.fill_is_sound(m, new List<int> { t0, t1 }));
        }

        [Fact]
        public void ExistingChordEdgeAndOpenBoundaryCorner_HandledCleanly()
        {
            // 1a. Existing chord lying in the z=0 plane of a flat annulus hole touches the planar fill:
            // CheckFill must catch the axis-flat touching intersection (closed AABB prefilter) and roll back;
            // with CheckFill = false, topology still stays manifold (no non-manifold edge on the chord).
            foreach (int rounds in new[] { 0, 6 }) {
                DMesh3 m = Annulus(6);
                EdgeLoop inner = InnerLoop(m);
                int va = inner.Vertices[0], vb = inner.Vertices[3];
                int apex = m.AppendVertex(new Vector3d(0, 0, 1.5));
                m.AppendTriangle(va, vb, apex);
                Assert.NotEqual(DMesh3.InvalidID, m.FindEdge(va, vb));
                int tBefore = m.TriangleCount, vBefore = m.VertexCount;

                var checkedFill = new BiharmonicHoleFill(m, inner) { RemeshRounds = rounds };
                Assert.False(checkedFill.Apply());
                Assert.Equal(tBefore, m.TriangleCount);
                Assert.Equal(vBefore, m.VertexCount);

                var uncheckedFill = new BiharmonicHoleFill(m, inner) { RemeshRounds = rounds, CheckFill = false };
                Assert.True(uncheckedFill.Apply(), $"rounds={rounds}: {uncheckedFill.FailureReason}");
                Assert.True(m.CheckValidity(false, FailMode.ReturnOnly));
                Assert.True(Invariance.AllFinite(m));
            }

            // 1b. Existing chord strictly below a curved sphere cap: biharmonic dome rises above the chord -> succeeds with 0 SI
            {
                DMesh3 cap = SphereHole(0.55, 12);
                EdgeLoop capLoop = SmallestLoop(cap);
                int va = capLoop.Vertices[0], vb = capLoop.Vertices[capLoop.VertexCount / 2];
                int centerV = cap.AppendVertex(Vector3d.Zero);
                cap.AppendTriangle(va, vb, centerV);
                Assert.NotEqual(DMesh3.InvalidID, cap.FindEdge(va, vb));

                var fill = new BiharmonicHoleFill(cap, capLoop);
                Assert.True(fill.Apply(), fill.FailureReason);
                Assert.True(cap.CheckValidity(false, FailMode.ReturnOnly));
                Assert.True(Invariance.AllFinite(cap));
                Assert.Equal(0, MeshRepairMetrics.SelfIntersections(cap));
            }

            // 2. Hole sharing a vertex with an outer open boundary (open 1-ring -> C^0 fallback at that vertex)
            var openCorner = new DMesh3();
            int[,] gv = new int[4, 4];
            for (int j = 0; j < 4; ++j)
                for (int i = 0; i < 4; ++i)
                    gv[i, j] = openCorner.AppendVertex(new Vector3d(i, j, 0.1 * (i * i - j * j)));
            for (int j = 0; j < 3; ++j)
                for (int i = 0; i < 3; ++i) {
                    if (i == 1 && j == 1) continue; // central 4-vertex hole
                    openCorner.AppendTriangle(gv[i, j], gv[i + 1, j], gv[i + 1, j + 1]);
                    openCorner.AppendTriangle(gv[i, j], gv[i + 1, j + 1], gv[i, j + 1]);
                }
            // Remove corner quad (0,0) so vertex gv[1,1] of the inner hole lies on the outer open boundary too
            foreach (int tid in openCorner.TriangleIndices().ToList()) {
                Vector3d c = openCorner.GetTriCentroid(tid);
                if (c.x < 1.0 && c.y < 1.0) openCorner.RemoveTriangle(tid, true, false);
            }
            EdgeLoop hLoop = new MeshBoundaryLoops(openCorner).Loops.OrderBy(l => l.VertexCount).First();
            Assert.Equal(4, hLoop.VertexCount);
            var fOpen = new BiharmonicHoleFill(openCorner, hLoop) { TargetEdgeLength = 0.4 };
            Assert.True(fOpen.Apply(), fOpen.FailureReason);
            Assert.True(openCorner.CheckValidity(false, FailMode.ReturnOnly));
            Assert.True(Invariance.AllFinite(openCorner));
            Assert.Equal(0, MeshRepairMetrics.SelfIntersections(openCorner));
        }

        [Fact]
        public void MixedScaleHoleOnLargeCollar_PreservesCurvatureAndMassScaling()
        {
            // B5: tiny rectangular hole (width 2e-5, height 2e-5) on a parabolic cylinder z = -0.5 * x^2 whose
            // 1-ring collar connects DIRECTLY to exterior vertices at y = +/- 1.0 (1e5x collar-to-hole ratio inside local!).
            // Normalized patch triangle areas are ~1e-13..1e-15; patch-relative massFloor must not clamp them flat.
            var m = new DMesh3();
            double h = 1e-5;
            double[] xs = { -2 * h, -h, 0, h, 2 * h };
            double[] ys = { -1.0, -h, 0, h, 1.0 };
            int[,] vid = new int[5, 5];
            Func<double, double> zF = x => -0.5 * x * x;
            for (int j = 0; j < 5; ++j)
                for (int i = 0; i < 5; ++i)
                    vid[i, j] = m.AppendVertex(new Vector3d(xs[i], ys[j], zF(xs[i])));
            for (int j = 0; j < 4; ++j)
                for (int i = 0; i < 4; ++i) {
                    // Leave central 2x2 cells (i in {1,2}, j in {1,2}) open -> 8-vertex hole touching y=+/-1.0 in its 1-ring collar!
                    if (i >= 1 && i <= 2 && j >= 1 && j <= 2) continue;
                    m.AppendTriangle(vid[i, j], vid[i + 1, j], vid[i + 1, j + 1]);
                    m.AppendTriangle(vid[i, j], vid[i + 1, j + 1], vid[i, j + 1]);
                }

            EdgeLoop inner = new MeshBoundaryLoops(m).Loops.OrderBy(l => l.VertexCount).First();
            Assert.Equal(8, inner.VertexCount);
            var fill = new BiharmonicHoleFill(m, inner) { TargetEdgeLength = 0.5 * h };
            Assert.True(fill.Apply(), fill.FailureReason);
            Assert.NotEmpty(fill.FillVertices);
            Assert.True(m.CheckValidity(false, FailMode.ReturnOnly));
            Assert.True(Invariance.AllFinite(m));
            Assert.Equal(0, MeshRepairMetrics.SelfIntersections(m));
            var err = PatchSurfaceError(m, fill.FillTriangles, p => p.z - zF(p.x));
            Assert.True(err.maxErr < 1e-10, $"mixed-scale parabolic-cylinder error too large: {err.maxErr:E3}");
        }

        [Fact]
        public void MaxFillTriangles_EnforcedOnInitialLoopAndDuringRemesh()
        {
            // 1. Initial loop alone exceeds MaxFillTriangles (n - 2 > MaxFillTriangles)
            DMesh3 a12 = Annulus(12);
            var fInit = new BiharmonicHoleFill(a12, InnerLoop(a12)) { MaxFillTriangles = 8 };
            Assert.False(fInit.Apply());
            Assert.Contains("initial triangulation exceeds MaxFillTriangles", fInit.FailureReason);

            // 2. Passes pre-check estimate (~160), then exceeds MaxFillTriangles during remesh passes (~308)
            DMesh3 m = SphereHole(0.75, 16);
            EdgeLoop loop = SmallestLoop(m);
            var fMid = new BiharmonicHoleFill(m, loop) { MaxFillTriangles = 240 };
            int tBefore = m.TriangleCount, vBefore = m.VertexCount;
            Assert.False(fMid.Apply());
            Assert.Contains("remeshed patch exceeded MaxFillTriangles", fMid.FailureReason);
            Assert.Equal(tBefore, m.TriangleCount);
            Assert.Equal(vBefore, m.VertexCount);
        }

        // these tests assert on wall time: they run while no other test runs (WallClockCollection). The class inside has the
        // name of the outer one, so the name filters of the checks (`+BiharmonicHoleFillTests.`) still select them
        public class WallClock
        {
            [Collection(geometry3Sharp.Tests.WallClockCollection.Name)]
            public class BiharmonicHoleFillTests
            {
                [Fact]
                public void LargeCurvedHole_FillsWithinTimeBound()
                {
                    DMesh3 m = SphereHole(0.6, 20);
                    EdgeLoop loop = SmallestLoop(m);
                    Assert.True(loop.VertexCount >= 60, $"expected >= 60 loop vertices, got {loop.VertexCount}");
                    var sw = Stopwatch.StartNew();
                    var fill = new BiharmonicHoleFill(m, loop);
                    Assert.True(fill.Apply(), fill.FailureReason);
                    sw.Stop();
                    Assert.True(m.CheckValidity(false, FailMode.ReturnOnly));
                    Assert.True(m.IsClosed());
                    Assert.True(Invariance.AllFinite(m));
                    Assert.Equal(0, MeshRepairMetrics.SelfIntersections(m));
                    Assert.True(sw.ElapsedMilliseconds < 5000, $"large curved hole ({loop.VertexCount} verts) took {sw.ElapsedMilliseconds} ms");
                }
            }
        }

        [Fact]
        public void RemeshBackPropropagate_DoesNotSpuriouslySplitUnmodifiedLoopChords()
        {
            // Regression test for R42: RegionRemesher.BackPropropagate() calls RepairPossibleNonManifoldEdges()
            // before removing cur_base_tris, so an unsplit chord from MinimalHoleFill looks like a pre-existing
            // edge of local and gets spuriously midpoint-split even when BasicRemeshPass made zero splits.
            // With TargetEdgeLength = 10 (far larger than the unit-radius quad hole's diagonal ~2), RemeshRounds = 1
            // should leave the 2-triangle minimal fill unsplit (0 interior vertices), matching RemeshRounds = 0.
            DMesh3 m0 = Annulus(4);
            var f0 = new BiharmonicHoleFill(m0, InnerLoop(m0)) { RemeshRounds = 0 };
            Assert.True(f0.Apply(), f0.FailureReason);
            Assert.Equal(2, f0.FillTriangles.Length);
            Assert.Empty(f0.FillVertices);

            DMesh3 m1 = Annulus(4);
            var f1 = new BiharmonicHoleFill(m1, InnerLoop(m1)) { RemeshRounds = 1, TargetEdgeLength = 10.0 };
            Assert.True(f1.Apply(), f1.FailureReason);
            Assert.True(m1.CheckValidity(false, FailMode.ReturnOnly));
            Assert.Equal(0, MeshRepairMetrics.SelfIntersections(m1));
            Assert.Equal(2, f1.FillTriangles.Length);
            Assert.Empty(f1.FillVertices);

            // Also check a 6-gon hole with large TargetEdgeLength: MinimalHoleFill has 3 interior chords and
            // 4 triangles; remesh with TargetEdgeLength = 10 must not spuriously split those 3 chords.
            DMesh3 m6 = Annulus(6);
            var f6 = new BiharmonicHoleFill(m6, InnerLoop(m6)) { RemeshRounds = 1, TargetEdgeLength = 10.0 };
            Assert.True(f6.Apply(), f6.FailureReason);
            Assert.True(m6.CheckValidity(false, FailMode.ReturnOnly));
            Assert.Equal(0, MeshRepairMetrics.SelfIntersections(m6));
            Assert.Equal(4, f6.FillTriangles.Length);
            Assert.Empty(f6.FillVertices);

            // Conversely, when a submesh interior chord genuinely collides with an exterior edge (owned by a
            // triangle outside patchTris), split_external_chords must split ONLY that exterior chord so
            // BackPropropagate(false) succeeds with a valid manifold mesh while leaving ordinary patch chords intact.
            DMesh3 mExt = Annulus(4);
            EdgeLoop lExt = InnerLoop(mExt);
            var initFill = new MinimalHoleFill(mExt, lExt);
            Assert.True(initFill.Apply());
            int[] initTris = initFill.FillTriangles;
            Assert.Equal(2, initTris.Length);
            // Find the diagonal chosen by MinimalHoleFill and attach an exterior triangle on the OTHER diagonal.
            int diagEdge = mExt.EdgeIndices().First(e => {
                if (mExt.IsBoundaryEdge(e)) return false;
                Index2i et = mExt.GetEdgeT(e);
                return (et.a == initTris[0] && et.b == initTris[1]) || (et.a == initTris[1] && et.b == initTris[0]);
            });
            Index2i diagV = mExt.GetEdgeV(diagEdge);
            int[] otherDiag = lExt.Vertices.Where(v => v != diagV.a && v != diagV.b).ToArray();
            Assert.Equal(2, otherDiag.Length);
            int apex = mExt.AppendVertex(new Vector3d(0, 0, 1.5));
            mExt.AppendTriangle(otherDiag[0], otherDiag[1], apex);
            Assert.NotEqual(DMesh3.InvalidID, mExt.FindEdge(otherDiag[0], otherDiag[1]));

            var rem = new RegionRemesher(mExt, initTris) { MinTriangleQuality = 0 };
            // Flip the single interior diagonal in SubMesh so it now matches the exterior chord (otherDiag[0], otherDiag[1]).
            int subDiag = rem.Region.SubMesh.EdgeIndices().First(e => !rem.Region.SubMesh.IsBoundaryEdge(e));
            Assert.Equal(MeshResult.Ok, rem.Region.SubMesh.FlipEdge(subDiag, out _));
            Assert.Equal(1, BiharmonicHoleFill.split_external_chords(rem, mExt, initTris));
            Assert.True(rem.BackPropropagate(bAllowSubmeshRepairs: false));
            Assert.True(mExt.CheckValidity(false, FailMode.ReturnOnly));
            Assert.Equal(4, rem.CurrentBaseTriangles.Length);
        }

        [Fact]
        public void ExplicitTargetEdgeLength_ScalesWithMeshAndMatchesBitIdenticallyOnPowerOfTwoScales()
        {
            // Kills M11 (normTarget = TargetEdgeLength * scale -> TargetEdgeLength): explicit TargetEdgeLength must
            // be multiplied by the local normalization power-of-two scale across both 2^k and non-2^k scales.
            const double baseTarget = 0.12;
            DMesh3 baseMesh = SphereHole(0.75, 12);
            EdgeLoop baseLoop = SmallestLoop(baseMesh);
            AxisAlignedBox3d loopBounds = AxisAlignedBox3d.Empty;
            foreach (int v in baseLoop.Vertices)
                loopBounds.Contain(baseMesh.GetVertex(v));
            double holeSize = loopBounds.DiagonalLength;

            DMesh3 refMesh = new DMesh3(baseMesh);
            var fRef = new BiharmonicHoleFill(refMesh, SmallestLoop(refMesh)) { TargetEdgeLength = baseTarget };
            Assert.True(fRef.Apply(), fRef.FailureReason);
            Assert.NotEmpty(fRef.FillVertices);
            Assert.True(refMesh.IsClosed() && refMesh.CheckValidity(false, FailMode.ReturnOnly));
            Assert.True(Invariance.AllFinite(refMesh));
            Assert.Equal(0, MeshRepairMetrics.SelfIntersections(refMesh));

            // Exact power-of-two scales (2^10 and 2^-10) must match the unscaled run bit for bit.
            foreach (int exp in new[] { -10, 10 }) {
                double s = Math.Pow(2.0, exp);
                double invS = Math.Pow(2.0, -exp);
                DMesh3 m = new DMesh3(baseMesh);
                foreach (int vid in m.VertexIndices())
                    m.SetVertex(vid, m.GetVertex(vid) * s);
                var f = new BiharmonicHoleFill(m, SmallestLoop(m)) { TargetEdgeLength = baseTarget * s };
                Assert.True(f.Apply(), $"scale 2^{exp}: {f.FailureReason}");
                Assert.True(m.IsClosed() && m.CheckValidity(false, FailMode.ReturnOnly), $"scale 2^{exp}");
                Assert.True(Invariance.AllFinite(m), $"scale 2^{exp}");
                Assert.Equal(0, MeshRepairMetrics.SelfIntersections(m));
                Assert.Equal(fRef.FillTriangles.Length, f.FillTriangles.Length);
                Assert.Equal(fRef.FillVertices.Length, f.FillVertices.Length);
                Assert.Equal(
                    fRef.FillTriangles.Select(t => refMesh.GetTriangle(t)).ToArray(),
                    f.FillTriangles.Select(t => m.GetTriangle(t)).ToArray());
                for (int i = 0; i < fRef.FillVertices.Length; ++i)
                    Assert.Equal(refMesh.GetVertex(fRef.FillVertices[i]), m.GetVertex(f.FillVertices[i]) * invS);
            }

            // Non-power-of-two scales (1e-3 and 1000) with TargetEdgeLength scaled accordingly.
            foreach (double s in new[] { 1e-3, 1000.0 }) {
                DMesh3 m = new DMesh3(baseMesh);
                foreach (int vid in m.VertexIndices())
                    m.SetVertex(vid, m.GetVertex(vid) * s);
                var f = new BiharmonicHoleFill(m, SmallestLoop(m)) { TargetEdgeLength = baseTarget * s };
                Assert.True(f.Apply(), $"scale {s}: {f.FailureReason}");
                Assert.NotEmpty(f.FillVertices);
                Assert.True(m.IsClosed() && m.CheckValidity(false, FailMode.ReturnOnly), $"scale {s}");
                Assert.True(Invariance.AllFinite(m), $"scale {s}");
                Assert.Equal(0, MeshRepairMetrics.SelfIntersections(m));
                Assert.InRange(f.FillTriangles.Length, (int)(fRef.FillTriangles.Length * 0.75), (int)(fRef.FillTriangles.Length * 1.35));
                var err = PatchSurfaceError(m, f.FillTriangles, p => (p / s).Length - 1.0);
                Assert.True(err.maxErr < 0.035 * holeSize, $"scale {s}: maxErr {err.maxErr:F5}");
                Assert.True(err.rmsErr < 0.015 * holeSize, $"scale {s}: rmsErr {err.rmsErr:F5}");
            }
        }

        [Fact]
        public void StationarityResidualCheck_RefusesLargeResidualAndLeavesMeshUnchanged()
        {
            // Kills M12 (stationarity residual check in solve_biharmonic): a solve whose post-solve relative
            // stationarity residual exceeds MaxStationarityResidual (1e-6) or is non-finite must return false
            // with "biharmonic linear solve failed" and leave the input mesh completely unchanged.
            DMesh3 m = SphereHole(0.75, 12);
            m.EnableTriangleGroups(3);
            var trisBefore = m.TriangleIndices().ToDictionary(t => t, t => (m.GetTriangle(t), m.GetTriangleGroup(t)));
            var vertsBefore = m.VertexIndices().ToDictionary(v => v, v => m.GetVertex(v));

            // 1. Large finite residual (~1e-3 > 1e-6) on a free vertex: must refuse and leave mesh unchanged.
            var fillLarge = new BiharmonicHoleFill(m, SmallestLoop(m)) {
                PostSolvePerturbForTests = pos => pos[pos.Length - 1] += new Vector3d(0, 0, 1e-3)
            };
            Assert.False(fillLarge.Apply());
            Assert.Equal("biharmonic linear solve failed", fillLarge.FailureReason);
            Assert.Empty(fillLarge.FillTriangles);
            Assert.Empty(fillLarge.FillVertices);
            Assert.Equal(trisBefore.Count, m.TriangleCount);
            Assert.Equal(vertsBefore.Count, m.VertexCount);
            foreach (var kv in trisBefore) {
                Assert.True(m.IsTriangle(kv.Key));
                Assert.Equal(kv.Value.Item1, m.GetTriangle(kv.Key));
                Assert.Equal(kv.Value.Item2, m.GetTriangleGroup(kv.Key));
            }
            foreach (var kv in vertsBefore) {
                Assert.True(m.IsVertex(kv.Key));
                Assert.Equal(kv.Value, m.GetVertex(kv.Key));
            }
            Assert.True(m.CheckValidity(false, FailMode.ReturnOnly));

            // 2. Non-finite residual: must also refuse cleanly without mutating the mesh.
            var fillNan = new BiharmonicHoleFill(m, SmallestLoop(m)) {
                PostSolvePerturbForTests = pos => pos[pos.Length - 1] = new Vector3d(double.NaN, 0, 0)
            };
            Assert.False(fillNan.Apply());
            Assert.Equal("biharmonic linear solve failed", fillNan.FailureReason);
            Assert.Empty(fillNan.FillTriangles);
            Assert.Empty(fillNan.FillVertices);
            Assert.Equal(trisBefore.Count, m.TriangleCount);
            Assert.Equal(vertsBefore.Count, m.VertexCount);

            // 3. Tiny perturbation well below MaxStationarityResidual (1e-10 << 1e-6): must succeed cleanly.
            var fillSmall = new BiharmonicHoleFill(m, SmallestLoop(m)) {
                PostSolvePerturbForTests = pos => pos[pos.Length - 1] += new Vector3d(0, 0, 1e-10)
            };
            Assert.True(fillSmall.Apply(), fillSmall.FailureReason);
            Assert.True(m.IsClosed() && m.CheckValidity(false, FailMode.ReturnOnly));
            Assert.True(Invariance.AllFinite(m));
            Assert.Equal(0, MeshRepairMetrics.SelfIntersections(m));
        }

        [Fact]
        public void CotangentClamp_KeepsSolveConditionedWithNeedleAndObtuseInteriorTriangles()
        {
            // Kills M8 (removing the +/- MaxCotangent clamp in half_cot):
            // 1. Acute needle triangle touching free interior vertices (angle ~1e-8 -> unclamped cot ~ +1e8):
            //    without the +MaxCotangent clamp, L^T M^-1 L loses conditioning and SparseCholesky.Factorize() fails.
            const double delta = 1e-8;
            var locAcute = new DMesh3();
            int b0 = locAcute.AppendVertex(new Vector3d(-1, -1, 0));
            int b1 = locAcute.AppendVertex(new Vector3d(1, -1, 0));
            int b2 = locAcute.AppendVertex(new Vector3d(1, 1, 0));
            int b3 = locAcute.AppendVertex(new Vector3d(-1, 1, 0));
            int f0 = locAcute.AppendVertex(new Vector3d(0, 0, 0));
            int f1 = locAcute.AppendVertex(new Vector3d(delta, 0, 0));
            int f2 = locAcute.AppendVertex(new Vector3d(delta, delta, 0));
            locAcute.AppendTriangle(f0, f1, f2);
            locAcute.AppendTriangle(b0, b1, f0);
            locAcute.AppendTriangle(b1, f1, f0);
            locAcute.AppendTriangle(b1, b2, f1);
            locAcute.AppendTriangle(b2, f2, f1);
            locAcute.AppendTriangle(b2, b3, f2);
            locAcute.AppendTriangle(b3, f0, f2);
            locAcute.AppendTriangle(b3, b0, f0);
            int e0 = locAcute.AppendVertex(new Vector3d(-2, -2, 0.4));
            int e1 = locAcute.AppendVertex(new Vector3d(2, -2, -0.4));
            int e2 = locAcute.AppendVertex(new Vector3d(2, 2, 0.4));
            int e3 = locAcute.AppendVertex(new Vector3d(-2, 2, -0.4));
            int[] B = { b0, b1, b2, b3 };
            int[] E = { e0, e1, e2, e3 };
            for (int i = 0; i < 4; ++i) {
                int j = (i + 1) % 4;
                locAcute.AppendTriangle(E[i], E[j], B[j]);
                locAcute.AppendTriangle(E[i], B[j], B[i]);
            }
            Assert.True(BiharmonicHoleFill.solve_biharmonic(locAcute, new HashSet<int>(B), new List<int> { f0, f1, f2 }, 1));
            foreach (int fv in new[] { f0, f1, f2 }) {
                Vector3d p = locAcute.GetVertex(fv);
                Assert.True(p.IsFinite);
                Assert.InRange(p.Length, 0.0, 2.0);
            }

            // 2. Obtuse cap triangle touching free interior vertices (angle pi - O(obtuseDelta) -> unclamped cot ~ -2.5e9):
            //    without the -MaxCotangent clamp, L^T M^-1 L likewise fails factorization.
            const double obtuseDelta = 1e-10;
            var locObtuse = new DMesh3();
            int ob0 = locObtuse.AppendVertex(new Vector3d(-1, -1, 0));
            int ob1 = locObtuse.AppendVertex(new Vector3d(1, -1, 0));
            int ob2 = locObtuse.AppendVertex(new Vector3d(1, 1, 0));
            int ob3 = locObtuse.AppendVertex(new Vector3d(-1, 1, 0));
            int of0 = locObtuse.AppendVertex(new Vector3d(-0.5, 0, 0));
            int of1 = locObtuse.AppendVertex(new Vector3d(0.5, 0, 0));
            int of2 = locObtuse.AppendVertex(new Vector3d(0.0, obtuseDelta, 0)); // angle at of2 is pi - 4*obtuseDelta -> cot ~ -2.5e9
            locObtuse.AppendTriangle(of0, of1, of2);
            locObtuse.AppendTriangle(ob0, ob1, of0);
            locObtuse.AppendTriangle(ob1, of1, of0);
            locObtuse.AppendTriangle(ob1, ob2, of1);
            locObtuse.AppendTriangle(ob2, of2, of1);
            locObtuse.AppendTriangle(ob2, ob3, of2);
            locObtuse.AppendTriangle(ob3, of0, of2);
            locObtuse.AppendTriangle(ob3, ob0, of0);
            int oe0 = locObtuse.AppendVertex(new Vector3d(-2, -2, 0.4));
            int oe1 = locObtuse.AppendVertex(new Vector3d(2, -2, -0.4));
            int oe2 = locObtuse.AppendVertex(new Vector3d(2, 2, 0.4));
            int oe3 = locObtuse.AppendVertex(new Vector3d(-2, 2, -0.4));
            int[] OB = { ob0, ob1, ob2, ob3 };
            int[] OE = { oe0, oe1, oe2, oe3 };
            for (int i = 0; i < 4; ++i) {
                int j = (i + 1) % 4;
                locObtuse.AppendTriangle(OE[i], OE[j], OB[j]);
                locObtuse.AppendTriangle(OE[i], OB[j], OB[i]);
            }
            Assert.True(BiharmonicHoleFill.solve_biharmonic(locObtuse, new HashSet<int>(OB), new List<int> { of0, of1, of2 }, 1));
            foreach (int fv in new[] { of0, of1, of2 }) {
                Vector3d p = locObtuse.GetVertex(fv);
                Assert.True(p.IsFinite);
                Assert.InRange(p.Length, 0.0, 2.0);
            }
        }

        [Fact]
        public void SeamFoldBetween170And179Degrees_RefusedWithMeshUnchanged()
        {
            // Kills M13 (seam limit 179.9 instead of 170.0): a manifold 3-vertex hole whose smooth collar folds back
            // over the hole at ~174.3 degrees (inputSharpest < 15 deg, so limit = MaxSeamAngleDeg = 170 deg) with
            // zero self-intersections and non-degenerate triangles must be rejected strictly by the seam-angle check.
            var m = new DMesh3();
            int[] innerV = new int[3], outerV = new int[3];
            for (int i = 0; i < 3; ++i) {
                double a = 2.0 * Math.PI * i / 3.0;
                innerV[i] = m.AppendVertex(new Vector3d(Math.Cos(a), Math.Sin(a), 0));
                outerV[i] = m.AppendVertex(new Vector3d(0.4 * Math.Cos(a), 0.4 * Math.Sin(a), 0.03));
            }
            for (int i = 0; i < 3; ++i) {
                int j = (i + 1) % 3;
                m.AppendTriangle(innerV[i], innerV[j], outerV[j]);
                m.AppendTriangle(innerV[i], outerV[j], outerV[i]);
            }
            EdgeLoop loop = new MeshBoundaryLoops(m).Loops
                .OrderByDescending(l => l.Vertices.Average(v => m.GetVertex(v).xy.Length)).First();
            int tBefore = m.TriangleCount, vBefore = m.VertexCount;

            var fChecked = new BiharmonicHoleFill(m, loop) { RemeshRounds = 0 };
            Assert.False(fChecked.Apply());
            Assert.Contains("folds", fChecked.FailureReason);
            Assert.Empty(fChecked.FillTriangles);
            Assert.Empty(fChecked.FillVertices);
            Assert.Equal(tBefore, m.TriangleCount);
            Assert.Equal(vBefore, m.VertexCount);
            Assert.True(m.CheckValidity(false, FailMode.ReturnOnly));

            // Confirm with CheckFill = false that the patch is non-degenerate, manifold, and intersection-free,
            // with seam dihedral strictly in (171, 178) degrees (so 170 rejects it and 179.9 would accept it).
            DMesh3 mUnchecked = new DMesh3(m);
            EdgeLoop loopU = new MeshBoundaryLoops(mUnchecked).Loops
                .OrderByDescending(l => l.Vertices.Average(v => mUnchecked.GetVertex(v).xy.Length)).First();
            var fUnchecked = new BiharmonicHoleFill(mUnchecked, loopU) { RemeshRounds = 0, CheckFill = false };
            Assert.True(fUnchecked.Apply(), fUnchecked.FailureReason);
            Assert.True(mUnchecked.CheckValidity(false, FailMode.ReturnOnly));
            Assert.Equal(0, MeshRepairMetrics.SelfIntersections(mUnchecked));
            double seamDeg = MaxSeamDihedralDeg(mUnchecked, fUnchecked.FillTriangles);
            Assert.InRange(seamDeg, 171.0, 178.0);

            // Also check the upper cap (180 - SeamMarginDeg * 0.5 = 175 deg) on a sharp knife-edge collar:
            // seam dihedral ~176.6 deg (> 175 deg, < 179.9 deg) must be refused even when inputSharpest ~ 177.1 deg.
            var sharp = new DMesh3();
            int sv0 = sharp.AppendVertex(new Vector3d(0, 0, 0));
            int sv1 = sharp.AppendVertex(new Vector3d(1, 0, 0));
            int sv2 = sharp.AppendVertex(new Vector3d(0.5, 0.05, 0.025));
            int sa1 = sharp.AppendVertex(new Vector3d(0.5, 1.0, 0.0));
            int sb1 = sharp.AppendVertex(new Vector3d(0.5, 1.0, -0.05));
            sharp.AppendTriangle(sv0, sv1, sa1);
            sharp.AppendTriangle(sv1, sv0, sb1);
            int sharpFill = sharp.AppendTriangle(sv1, sv2, sa1);
            Assert.True(sharpFill >= 0);
            double sharpSeamDeg = BiharmonicHoleFill.NormalAngleR(
                BiharmonicHoleFill.UnitTriNormal(sharp, 0),
                BiharmonicHoleFill.UnitTriNormal(sharp, sharpFill)) * MathUtil.Rad2Deg;
            Assert.InRange(sharpSeamDeg, 175.5, 179.0);
            Assert.False(BiharmonicHoleFill.fill_is_sound(sharp, new List<int> { sharpFill }));
        }

        [Fact]
        public void LargeLoop_DefaultTargetExceedsMaxFillTriangles_ExplicitTargetSucceeds()
        {
            // A circular loop of 160 vertices exceeds MaxFillTriangles = 4096 under the default mean-loop-edge target,
            // and succeeds cleanly with an explicit larger TargetEdgeLength. A 501-vertex loop also succeeds with an
            // explicit TargetEdgeLength (BiharmonicHoleFill uses MinimalHoleFill, not LiepaHoleFill's 500-vertex cap).
            DMesh3 m160Default = Annulus(160);
            int t160 = m160Default.TriangleCount, v160 = m160Default.VertexCount;
            var f160Default = new BiharmonicHoleFill(m160Default, InnerLoop(m160Default));
            Assert.False(f160Default.Apply());
            Assert.Contains("TargetEdgeLength would exceed MaxFillTriangles", f160Default.FailureReason);
            Assert.Equal(t160, m160Default.TriangleCount);
            Assert.Equal(v160, m160Default.VertexCount);

            DMesh3 m160Explicit = Annulus(160);
            var f160Explicit = new BiharmonicHoleFill(m160Explicit, InnerLoop(m160Explicit)) { TargetEdgeLength = 0.25 };
            Assert.True(f160Explicit.Apply(), f160Explicit.FailureReason);
            Assert.True(m160Explicit.CheckValidity(false, FailMode.ReturnOnly));
            Assert.True(Invariance.AllFinite(m160Explicit));
            Assert.Equal(0, MeshRepairMetrics.SelfIntersections(m160Explicit));

            DMesh3 m501 = Annulus(501);
            var f501 = new BiharmonicHoleFill(m501, InnerLoop(m501)) { TargetEdgeLength = 0.25 };
            Assert.True(f501.Apply(), f501.FailureReason);
            Assert.True(m501.CheckValidity(false, FailMode.ReturnOnly));
            Assert.True(Invariance.AllFinite(m501));
            Assert.Equal(0, MeshRepairMetrics.SelfIntersections(m501));
        }
    }
}
