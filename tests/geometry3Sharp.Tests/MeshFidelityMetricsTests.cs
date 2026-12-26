using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// MeshFidelityMetrics (F-score, normal consistency, Edge Chamfer), TriangleQualityStatistics and
    /// MeshTopologySummary: analytic cases, and the cases Hausdorff distance and volume IoU do not see
    /// (lifted half, reversed patch, bevelled edge, closed handle).
    /// </summary>
    public class MeshFidelityMetricsTests : IClassFixture<MeshFidelityMetricsTests.StalledFixture>
    {
        // n x n grid of quads in [x0, x1] x [0, 1] at height z, normal +z
        static DMesh3 Plate(double x0, double x1, double z, int n)
        {
            var m = new DMesh3();
            for (int j = 0; j <= n; ++j)
                for (int i = 0; i <= n; ++i)
                    m.AppendVertex(new Vector3d(x0 + (x1 - x0) * i / n, (double)j / n, z));
            for (int j = 0; j < n; ++j)
                for (int i = 0; i < n; ++i) {
                    int a = j * (n + 1) + i, b = a + 1, c = a + n + 1, d = c + 1;
                    m.AppendTriangle(a, b, d);
                    m.AppendTriangle(a, d, c);
                }
            return m;
        }

        static DMesh3 Sphere(double r, int edgeVertices = 30)
        {
            return new Sphere3Generator_NormalizedCube() { Radius = r, EdgeVertices = edgeVertices }.Generate().MakeDMesh();
        }

        static DMesh3 Torus(double R, double r, int nu, int nv)
        {
            var m = new DMesh3();
            for (int i = 0; i < nu; ++i)
                for (int j = 0; j < nv; ++j) {
                    double u = 2 * Math.PI * i / nu, v = 2 * Math.PI * j / nv;
                    m.AppendVertex(new Vector3d((R + r * Math.Cos(v)) * Math.Cos(u), (R + r * Math.Cos(v)) * Math.Sin(u), r * Math.Sin(v)));
                }
            for (int i = 0; i < nu; ++i)
                for (int j = 0; j < nv; ++j) {
                    int a = i * nv + j, b = ((i + 1) % nu) * nv + j, c = ((i + 1) % nu) * nv + (j + 1) % nv, d = i * nv + (j + 1) % nv;
                    m.AppendTriangle(a, b, c);
                    m.AppendTriangle(a, c, d);
                }
            return m;
        }

        // convex polyhedron from its faces (vertex indices, counter-clockwise seen from outside), fan triangulated
        static DMesh3 Polyhedron(Vector3d[] verts, int[][] faces)
        {
            var m = new DMesh3();
            foreach (var v in verts) m.AppendVertex(v);
            foreach (var f in faces)
                for (int k = 1; k + 1 < f.Length; ++k)
                    Assert.True(m.AppendTriangle(f[0], f[k], f[k + 1]) >= 0);
            return m;
        }

        static DMesh3 Cube()
        {
            var v = new[] { new Vector3d(0, 0, 0), new Vector3d(1, 0, 0), new Vector3d(1, 1, 0), new Vector3d(0, 1, 0),
                            new Vector3d(0, 0, 1), new Vector3d(1, 0, 1), new Vector3d(1, 1, 1), new Vector3d(0, 1, 1) };
            return Polyhedron(v, new[] {
                new[] { 0, 3, 2, 1 }, new[] { 4, 5, 6, 7 }, new[] { 0, 1, 5, 4 },
                new[] { 3, 7, 6, 2 }, new[] { 0, 4, 7, 3 }, new[] { 1, 2, 6, 5 } });
        }

        // the unit cube with its edge at y = 1, z = 1 bevelled: cut by the plane y + z = 2 - c
        static DMesh3 BevelledCube(double c)
        {
            var v = new[] { new Vector3d(0, 0, 0), new Vector3d(1, 0, 0), new Vector3d(1, 1, 0), new Vector3d(0, 1, 0),
                            new Vector3d(0, 0, 1), new Vector3d(1, 0, 1),
                            new Vector3d(0, 1, 1 - c), new Vector3d(1, 1, 1 - c), new Vector3d(0, 1 - c, 1), new Vector3d(1, 1 - c, 1) };
            return Polyhedron(v, new[] {
                new[] { 0, 3, 2, 1 },               // z = 0
                new[] { 0, 1, 5, 4 },               // y = 0
                new[] { 3, 6, 7, 2 },               // y = 1
                new[] { 4, 5, 9, 8 },               // z = 1
                new[] { 8, 9, 7, 6 },               // bevel
                new[] { 0, 4, 8, 6, 3 },            // x = 0
                new[] { 1, 2, 7, 9, 5 } });         // x = 1
        }

        // all outputs as numbers, for bit-exact comparisons
        static List<double> Values(MeshFidelityMetrics f)
        {
            var v = new List<double> { f.Size, f.DistanceMeshToReference, f.DistanceReferenceToMesh, f.Chamfer, f.NormalConsistency,
                f.SharpEdgeLengthReference, f.SharpEdgeLengthMesh, f.EdgeDistanceMeshToReference, f.EdgeDistanceReferenceToMesh, f.EdgeChamfer,
                (double)f.TopologyChanges };
            foreach (var a in new[] { f.Precision, f.Recall, f.FScore, f.EdgePrecision, f.EdgeRecall, f.EdgeFScore })
                v.AddRange(a);
            foreach (var n in new[] { f.NormalsMeshToReference, f.NormalsReferenceToMesh })
                v.AddRange(new[] { n.Samples, n.MeanAbsCos, n.MeanAngle, n.MatchedSamples, n.ReversedFraction });
            foreach (var q in new[] { f.ReferenceQuality, f.MeshQuality }) {
                v.AddRange(new double[] { q.Triangles, q.Degenerate, q.MinAngleBelow30, q.MinAngleBelow10, q.MinAngleBelow1, q.MaxAngleAbove90,
                    q.MaxAngleAbove160, q.AspectRatioAbove13, q.ScaledJacobianBelow05, q.ConditionAbove13 });
                foreach (var d in new[] { q.MinAngle, q.MaxAngle, q.AspectRatio, q.ScaledJacobian, q.Condition })
                    v.AddRange(new[] { d.Worst, d.Worst1Percent, d.Worst5Percent, d.Median });
            }
            foreach (var t in new[] { f.ReferenceTopology, f.MeshTopology })
                v.AddRange(new double[] { t.Components, t.Vertices, t.Edges, t.Triangles, t.BoundaryEdges, t.BoundaryLoops, t.BowtieVertices,
                    t.ClosedComponents, t.EulerCharacteristic, t.Genus });
            v.AddRange(new[] { f.MaxDistanceMeshToReference, f.MaxDistanceReferenceToMesh, f.OuterShare, f.OuterDistanceReferenceToMesh, f.OuterMaxDistanceReferenceToMesh });
            v.AddRange(f.OuterRecall);
            v.AddRange(f.OuterFScore);
            v.AddRange(f.OuterEdgeRecall);
            v.Add(f.OuterEdgeShare);
            v.AddRange(new[] { f.VolumeIoU, f.VolumeMissing, f.VolumeExtra, f.OuterVolumeIoU, f.OuterVolumeMissing, f.OuterVolumeExtra, f.OuterFaceShare,
                f.OuterFaceRounds, f.OuterFacesConverged ? 1 : 0 });
            foreach (var c in new[] { f.CurvatureMeshToReference, f.CurvatureReferenceToMesh })
                v.AddRange(new[] { c.Samples, c.MeanError, c.GaussianError, c.MeanAbs, c.GaussianAbs });
            v.AddRange(new[] { f.MeanCurvatureError, f.GaussianCurvatureError, f.MeanCurvatureDistance, f.GaussianCurvatureDistance,
                f.TotalAbsMeanCurvatureReference, f.TotalAbsMeanCurvatureMesh, f.TotalAbsGaussianCurvatureReference, f.TotalAbsGaussianCurvatureMesh });
            return v;
        }

        static void AssertBitEqual(List<double> a, List<double> b)
        {
            Assert.Equal(a.Count, b.Count);
            for (int i = 0; i < a.Count; ++i)
                Assert.True(a[i].Equals(b[i]), $"value {i}: {a[i]:R} vs {b[i]:R}");
        }

        // as Run with a tenth of the surface and edge samples and a fifth of the volume samples (the defaults are 50 000, 10 000 and
        // 100 000; the volume samples are the 81 % of a Compute): for the tests whose subject is not the accuracy of the sampled
        // estimates, with tolerances that the smaller (fixed-seed, deterministic) sampling meets
        static MeshFidelityMetrics RunFewSamples(DMesh3 reference, DMesh3 mesh, params double[] thresholds)
        {
            var f = new MeshFidelityMetrics(reference, mesh) { SurfaceSamples = 5000, EdgeSamples = 1000, VolumeSamples = 20000 };
            if (thresholds.Length > 0) f.RelativeThresholds = thresholds;
            Assert.True(f.Compute());
            return f;
        }

        static MeshFidelityMetrics Run(DMesh3 reference, DMesh3 mesh, params double[] thresholds)
        {
            var f = new MeshFidelityMetrics(reference, mesh);
            if (thresholds.Length > 0) f.RelativeThresholds = thresholds;
            Assert.True(f.Compute());
            return f;
        }


        [Fact]
        public void Defaults_AreTheDocumentedSampleCounts()
        {
            // (the tests above use fewer samples where the accuracy of the estimates is not their subject: the defaults stay pinned here)
            var f = new MeshFidelityMetrics(Cube(), Cube());
            Assert.Equal(50000, f.SurfaceSamples);
            Assert.Equal(10000, f.EdgeSamples);
            Assert.Equal(100000, f.VolumeSamples);
        }

        [Fact]
        public void IdenticalMeshes_PerfectScores()
        {
            DMesh3 m = BevelledCube(0.1);
            var f = new MeshFidelityMetrics(m, new DMesh3(m)) { SurfaceSamples = 5000, EdgeSamples = 1000, VolumeSamples = 0, Curvature = false };
            Assert.True(f.Compute());
            for (int k = 0; k < f.FScore.Length; ++k) {
                Assert.Equal(1.0, f.FScore[k]);
                Assert.Equal(1.0, f.EdgeFScore[k]);
            }
            // (distances from squared distances: rounding noise about 1e-8 of the size)
            Assert.True(f.Chamfer < 1e-7, $"{f.Chamfer}");
            Assert.True(f.EdgeChamfer < 1e-7, $"{f.EdgeChamfer}");
            Assert.True(f.NormalConsistency > 1 - 1e-9, $"{f.NormalConsistency}");
            Assert.Equal(0.0, f.NormalsMeshToReference.ReversedFraction);
            Assert.Equal(MeshTopologySummary.Changes.None, f.TopologyChanges);
        }

        [Fact]
        public void LiftedHalf_FScoreAnalytic()
        {
            // reference: the unit square; mesh: its left half, and the right half lifted by delta. Within tau < delta:
            // precision = 1/2 (the lifted half is delta away), recall = 1/2 + tau (the reference's strip of width
            // tau right of x = 1/2 is within tau of the left half's edge). Hausdorff is only delta.
            const double delta = 0.02, tau = 0.01;
            DMesh3 reference = Plate(0, 1, 0, 40);
            DMesh3 mesh = Plate(0, 0.5, 0, 20);
            MeshEditor.Append(mesh, Plate(0.5, 1, delta, 20));
            double diag = Math.Sqrt(2);
            var f = new MeshFidelityMetrics(reference, mesh) { RelativeThresholds = new[] { tau / diag, 2 * delta / diag }, VolumeSamples = 0, Curvature = false };
            Assert.True(f.Compute());
            Assert.Equal(diag, f.Size, 12);
            Assert.InRange(f.Precision[0], 0.5 - 2e-3, 0.5 + 2e-3);
            Assert.InRange(f.Recall[0], 0.5 + tau - 2e-3, 0.5 + tau + 2e-3);
            double expectedF = 2 * 0.5 * (0.5 + tau) / (1 + tau);
            Assert.InRange(f.FScore[0], expectedF - 2e-3, expectedF + 2e-3);
            Assert.Equal(1.0, f.FScore[1]);
            // mean distance of the mesh: delta on half of it
            Assert.InRange(f.DistanceMeshToReference * diag, 0.5 * delta - 1e-4, 0.5 * delta + 1e-4);
        }

        [Fact]
        public void ConcentricSpheres_FScoreStepsAtTheGap()
        {
            // radii 1 and 1.02: every distance is 0.02 up to the tessellation (sag below 1e-3)
            DMesh3 a = Sphere(1, 40), b = Sphere(1.02, 40);
            Vector3d centroid;
            double diag = MeshFidelityMetrics.SizeOf(a, out centroid);
            var f = new MeshFidelityMetrics(a, b) { RelativeThresholds = new[] { 0.015 / diag, 0.025 / diag }, VolumeSamples = 0, Curvature = false };
            Assert.True(f.Compute());
            Assert.Equal(0.0, f.FScore[0]);
            Assert.Equal(1.0, f.FScore[1]);
            Assert.InRange(f.Chamfer * diag, 0.019, 0.021);
            Assert.True(f.NormalConsistency > 0.999);
            Assert.Equal(0.0, f.EdgeChamfer);     // no sharp edges on either
            Assert.Equal(0.0, f.SharpEdgeLengthMesh);
            Assert.True(double.IsNaN(f.EdgeRecall[0]));
        }

        [Fact]
        public void ReversedPatch_SharedAsArea_HausdorffBlind()
        {
            DMesh3 reference = Sphere(1, 30);
            DMesh3 mesh = new DMesh3(reference);
            double flipped = 0, total = 0;
            foreach (int tid in mesh.TriangleIndices().ToArray()) {
                double area = mesh.GetTriArea(tid);
                total += area;
                if (mesh.GetTriCentroid(tid).z > 0.5) {
                    mesh.ReverseTriOrientation(tid);
                    flipped += area;
                }
            }
            double share = flipped / total;
            Assert.InRange(share, 0.2, 0.3);
            var f = new MeshFidelityMetrics(reference, mesh) { SurfaceSamples = 20000, EdgeSamples = 1000, VolumeSamples = 0, Curvature = false };
            Assert.True(f.Compute());
            Assert.InRange(f.NormalsMeshToReference.ReversedFraction, share - 0.01, share + 0.01);
            Assert.InRange(f.NormalsReferenceToMesh.ReversedFraction, share - 0.01, share + 0.01);
            // the surfaces are the same: Hausdorff 0, F-score 1, |cos| 1
            Assert.Equal(1.0, f.FScore[0]);
            Assert.True(f.NormalConsistency > 1 - 1e-6, $"{f.NormalConsistency}");
            var h = new MeshHausdorffDistance(reference, mesh);
            Assert.True(h.Compute());
            Assert.True(h.LowerBound < 1e-6 && h.UpperBound < 1e-3, $"{h.UpperBound}");
            // the patch's border is not a crease: no sharp edges from the orientation flip
            Assert.Equal(0.0, f.SharpEdgeLengthMesh);
        }

        [Fact]
        public void TiltedFacets_NormalAngleAnalytic_NotReversed()
        {
            // a zigzag over the unit square, facets tilted by 70 degrees, amplitude within the largest threshold: every
            // sample of the zigzag sees the plate's normal at 70 degrees (cos 0.342), none is reversed
            const double p = 0.005, angle = 70;
            double h = 0.5 * p * Math.Tan(angle * MathUtil.Deg2Rad);
            int n = (int)Math.Round(2 / p);
            var zig = new DMesh3();
            for (int i = 0; i <= n; ++i) {
                double x = (double)i / n, z = (i % 2 == 0) ? 0 : h;
                zig.AppendVertex(new Vector3d(x, 0, z));
                zig.AppendVertex(new Vector3d(x, 1, z));
            }
            for (int i = 0; i < n; ++i) {
                int a = 2 * i, b = 2 * i + 2, c = 2 * i + 3, d = 2 * i + 1;
                zig.AppendTriangle(a, b, c);
                zig.AppendTriangle(a, c, d);
            }
            DMesh3 plate = Plate(0, 1, 0, 10);
            var f = RunFewSamples(plate, zig, 0.005, 0.02);
            Assert.Equal(f.NormalsMeshToReference.Samples, f.NormalsMeshToReference.MatchedSamples);
            Assert.Equal(0.0, f.NormalsMeshToReference.ReversedFraction);
            Assert.Equal(Math.Cos(angle * MathUtil.Deg2Rad), f.NormalsMeshToReference.MeanAbsCos, 6);
            Assert.Equal(angle, f.NormalsMeshToReference.MeanAngle, 4);
            Assert.Equal(0.0, f.NormalsReferenceToMesh.ReversedFraction);
        }

        [Fact]
        public void SegmentTree_EqualsBruteForce()
        {
            // random segments of mixed lengths, and query points inside and outside their bounds
            var rnd = new Random(3);
            var segments = new List<Vector3d>();
            for (int i = 0; i < 3000; ++i) {
                var a = new Vector3d(rnd.NextDouble(), rnd.NextDouble(), rnd.NextDouble());
                double len = (i % 10 == 0) ? 0.5 : 0.01;
                segments.Add(a);
                segments.Add(a + len * new Vector3d(rnd.NextDouble() - 0.5, rnd.NextDouble() - 0.5, rnd.NextDouble() - 0.5));
            }
            var tree = new SegmentTree3(segments);
            for (int k = 0; k < 2000; ++k) {
                var q = new Vector3d(1.6 * rnd.NextDouble() - 0.3, 1.6 * rnd.NextDouble() - 0.3, 1.6 * rnd.NextDouble() - 0.3);
                double best = double.MaxValue;
                for (int j = 0; j < segments.Count; j += 2)
                    best = Math.Min(best, SegmentTree3.segment_distance_sqr(q, segments[j], segments[j + 1]));
                Assert.Equal(best, tree.NearestDistanceSqr(q));
            }
            Assert.True(double.IsPositiveInfinity(new SegmentTree3(new List<Vector3d>()).NearestDistanceSqr(Vector3d.Zero)));
        }

        [Fact]
        public void SharpEdges_CubeAndBevelledCube_Lengths()
        {
            double degenerate = 1e-24;
            List<Vector3d> cube = MeshFidelityMetrics.SharpEdges(Cube(), 30, degenerate);
            Assert.Equal(24, cube.Count);
            Assert.Equal(12, Length(cube), 12);
            const double c = 0.1;
            List<Vector3d> bevel = MeshFidelityMetrics.SharpEdges(BevelledCube(c), 30, degenerate);
            // 7 unchanged edges, 4 shortened by c, the 2 long bevel edges and the 2 end edges of length c sqrt(2)
            Assert.Equal(15 * 2, bevel.Count);
            Assert.Equal(13 - 4 * c + 2 * Math.Sqrt(2) * c, Length(bevel), 12);
            // boundary edges are not sharp: an open plate has none
            Assert.Empty(MeshFidelityMetrics.SharpEdges(Plate(0, 1, 0, 4), 30, degenerate));
            // the bevel's 45 degree edges are not sharp at a 50 degree threshold
            Assert.Equal(13 * 2, MeshFidelityMetrics.SharpEdges(BevelledCube(c), 50, degenerate).Count);
            // a triangle soup (no shared vertices) has the same sharp edges
            DMesh3 soup = new DMesh3();
            DMesh3 welded = BevelledCube(c);
            foreach (int tid in welded.TriangleIndices()) {
                Index3i t = welded.GetTriangle(tid);
                int a = soup.AppendVertex(welded.GetVertex(t.a)), b = soup.AppendVertex(welded.GetVertex(t.b)), d = soup.AppendVertex(welded.GetVertex(t.c));
                soup.AppendTriangle(a, b, d);
            }
            Assert.Equal(bevel, MeshFidelityMetrics.SharpEdges(soup, 30, degenerate));
            // with an inconsistently oriented face the edges stay the same (the flip is not a crease)
            DMesh3 flippedFace = BevelledCube(c);
            flippedFace.ReverseTriOrientation(flippedFace.TriangleIndices().First());
            Assert.Equal(Length(bevel), Length(MeshFidelityMetrics.SharpEdges(flippedFace, 30, degenerate)), 12);
        }

        // over every edge of m a triangle with two corners at one position: the first and last, the first two or the last two
        static DMesh3 WithCollapsedTriangles(DMesh3 m, int which)
        {
            var r = new DMesh3(m);
            foreach (int eid in m.EdgeIndices()) {
                Index2i e = m.GetEdgeV(eid);
                int a = r.AppendVertex(m.GetVertex(e.a)), b = r.AppendVertex(m.GetVertex(e.b)), c = r.AppendVertex(m.GetVertex(which == 2 ? e.b : e.a));
                if (which == 1)
                    r.AppendTriangle(a, c, b);
                else
                    r.AppendTriangle(a, b, c);
            }
            return r;
        }

        [Fact]
        public void SharpEdges_ACollapsedTriangleChangesNothing()
        {
            // it covers nothing, but has its one edge twice: each edge with such a triangle counted as shared by more than two triangles, and so as sharp
            DMesh3 plate = Plate(0, 1, 0, 4), bevelled = BevelledCube(0.1);
            foreach (Similarity s in Similarity.All()) {
                DMesh3 p = Invariance.Transformed(plate, s), b = Invariance.Transformed(bevelled, s);
                double height = 1e-5 * s.Scale;
                List<Vector3d> clean = MeshFidelityMetrics.SharpEdges(b, 30, height);
                Assert.Equal(30, clean.Count);
                for (int which = 0; which < 3; ++which) {
                    Assert.Empty(MeshFidelityMetrics.SharpEdges(WithCollapsedTriangles(p, which), 30, height));
                    Assert.Equal(clean, MeshFidelityMetrics.SharpEdges(WithCollapsedTriangles(b, which), 30, height));
                }
                // (stored first, before the triangles it lies on)
                DMesh3 first = new DMesh3();
                Index3i t0 = b.GetTriangle(b.TriangleIndices().First());
                first.AppendTriangle(first.AppendVertex(b.GetVertex(t0.a)), first.AppendVertex(b.GetVertex(t0.b)), first.AppendVertex(b.GetVertex(t0.b)));
                MeshEditor.Append(first, b);
                Assert.Equal(Length(clean) / s.Scale, Length(MeshFidelityMetrics.SharpEdges(first, 30, height)) / s.Scale, 9);
            }
            // the whole measure: a flat plate against the same plate with collapsed triangles (EdgeChamfer was infinite)
            var f = new MeshFidelityMetrics(plate, WithCollapsedTriangles(plate, 0)) { SurfaceSamples = 500, EdgeSamples = 500, VolumeSamples = 0, OuterSurface = false, Curvature = false };
            Assert.True(f.Compute());
            Assert.Equal(0, f.SharpEdgeLengthMesh);
            Assert.Equal(0, f.EdgeChamfer);
        }

        [Fact]
        public void SharpEdges_NormalsOfAnEdgeWithASliver()
        {
            // three faces at the edge from 0 to z, one of them a sliver: the edge is sharp; the normal is that of the first face alone if the
            // sliver is the second one, zero if it is the first, the unit sum of the first two if it is the last
            var corners = new[] { new Vector3d(0, -1, 0), new Vector3d(1e-8, 0, 0.5), new Vector3d(1, 0, 0) };
            Func<int[], Vector3d> normal = order => {
                var m = new DMesh3();
                foreach (int k in order)
                    m.AppendTriangle(m.AppendVertex(Vector3d.Zero), m.AppendVertex(Vector3d.AxisZ), m.AppendVertex(corners[k]));
                var normals = new List<Vector3d>();
                Assert.Equal(2, MeshFidelityMetrics.SharpEdges(m, 30, 1e-5, normals).Count);
                return Assert.Single(normals);
            };
            Assert.Equal(Vector3d.AxisX, normal(new[] { 0, 1, 2 }));
            Assert.Equal(Vector3d.Zero, normal(new[] { 1, 0, 2 }));
            Vector3d both = normal(new[] { 0, 2, 1 });
            Assert.Equal(1, both.Length, 12);
            Assert.True(both.Distance(Vector3d.AxisX) > 0.5);
        }

        [Fact]
        public void SharpEdges_NotAtSlivers()
        {
            // a flat triangle and a needle hinged on its edge, tilted by 45 degrees: sharp, unless the needle is
            // narrower than the minimum height (its normal then comes from rounding, not from a feature)
            foreach (double h in new[] { 1e-2, 1e-7 }) {
                var m = new DMesh3();
                int a = m.AppendVertex(new Vector3d(0, 0, 0)), b = m.AppendVertex(new Vector3d(1, 0, 0));
                int c = m.AppendVertex(new Vector3d(0.5, -1, 0));
                int d = m.AppendVertex(new Vector3d(0.5, h * Math.Sqrt(0.5), h * Math.Sqrt(0.5)));
                m.AppendTriangle(a, b, c);
                m.AppendTriangle(b, a, d);
                List<Vector3d> e = MeshFidelityMetrics.SharpEdges(m, 30, 1e-5);
                Assert.Equal(h > 1e-5 ? 2 : 0, e.Count);
            }
        }

        static double Length(List<Vector3d> e)
        {
            double s = 0;
            for (int i = 0; i < e.Count; i += 2) s += e[i].Distance(e[i + 1]);
            return s;
        }

        // the Edge Chamfer distance by brute force: midpoint quadrature over the segments, exact distances to all
        // segments of the other set
        static double BruteEdgeDistance(List<Vector3d> from, List<Vector3d> to, int perUnit)
        {
            double sum = 0, length = 0;
            for (int i = 0; i < from.Count; i += 2) {
                double l = from[i].Distance(from[i + 1]);
                int n = Math.Max(1, (int)(l * perUnit));
                for (int k = 0; k < n; ++k) {
                    Vector3d p = from[i] + ((k + 0.5) / n) * (from[i + 1] - from[i]);
                    double best = double.MaxValue;
                    for (int j = 0; j < to.Count; j += 2)
                        best = Math.Min(best, SegmentTree3.segment_distance_sqr(p, to[j], to[j + 1]));
                    sum += Math.Sqrt(best) * (l / n);
                }
                length += l;
            }
            return sum / length;
        }

        [Fact]
        public void BevelledEdge_EdgeChamferMatchesBruteForce_HausdorffAndIoUBlind()
        {
            // a bevel of 0.02 on one of the 12 edges: Hausdorff 0.014 (0.8% of the diagonal) and IoU 0.9998 pass the
            // benchmark criterion, but the edge is gone: the Edge Chamfer distance and edge recall see it
            const double c = 0.02;
            DMesh3 cube = Cube(), bevel = BevelledCube(c);
            double diag = Math.Sqrt(3);
            var f = new MeshFidelityMetrics(cube, bevel) { SurfaceSamples = 5000, EdgeSamples = 40000, VolumeSamples = 0, Curvature = false, RelativeThresholds = new[] { 0.001, 0.005, 0.01 } };
            Assert.True(f.Compute());
            List<Vector3d> ec = MeshFidelityMetrics.SharpEdges(cube, 30, 1e-24), eb = MeshFidelityMetrics.SharpEdges(bevel, 30, 1e-24);
            double toBevel = BruteEdgeDistance(ec, eb, 20000), toCube = BruteEdgeDistance(eb, ec, 20000);
            Assert.InRange(f.EdgeDistanceReferenceToMesh * diag, toBevel * 0.98, toBevel * 1.02);
            Assert.InRange(f.EdgeDistanceMeshToReference * diag, toCube * 0.98, toCube * 1.02);
            Assert.InRange(f.EdgeChamfer, 0.5 * (toBevel + toCube) / diag * 0.98, 0.5 * (toBevel + toCube) / diag * 1.02);
            // the lost edge is 1/12 of the cube's edges, its points are at least c / sqrt(2) from the bevel's edges
            Assert.InRange(1 - f.EdgeRecall[0], 1.0 / 12 * 0.9, 1.0 / 12 * 1.1);
            Assert.True(f.FScore[2] > 0.99);
            double missing, extra;
            Assert.True(MeshRepairMetrics.VolumeIoU(cube, bevel, out missing, out extra) > 0.99);
            var h = new MeshHausdorffDistance(cube, bevel);
            Assert.True(h.Compute());
            Assert.True(h.UpperBound / diag < 0.01);
        }

        [Fact]
        public void EdgesLost_EdgeChamferInfinite()
        {
            // the sphere has no sharp edges: all of the cube's are lost
            DMesh3 cube = Cube();
            DMesh3 sphere = Sphere(0.5, 20);
            MeshTransforms.Translate(sphere, new Vector3d(0.5, 0.5, 0.5));
            var f = new MeshFidelityMetrics(cube, sphere) { SurfaceSamples = 500, EdgeSamples = 500, VolumeSamples = 0, Curvature = false };
            Assert.True(f.Compute());
            Assert.True(double.IsPositiveInfinity(f.EdgeChamfer));
            Assert.True(double.IsPositiveInfinity(f.EdgeDistanceReferenceToMesh));
            Assert.True(double.IsNaN(f.EdgeDistanceMeshToReference));
            Assert.Equal(0.0, f.EdgeRecall[2]);
            Assert.True(double.IsNaN(f.EdgePrecision[2]));
        }

        [Fact]
        public void TriangleQuality_VerdictValues()
        {
            double minA, maxA, ar, sj, cond;
            // equilateral: all metrics at their optimum
            TriangleQualityStatistics.Measure(new Vector3d(0, 0, 0), new Vector3d(1, 0, 0), new Vector3d(0.5, Math.Sqrt(3) / 2, 0), out minA, out maxA, out ar, out sj, out cond);
            Assert.Equal(60, minA, 10); Assert.Equal(60, maxA, 10);
            Assert.Equal(1, ar, 12); Assert.Equal(1, sj, 12); Assert.Equal(1, cond, 12);
            // right isosceles: aspect (sqrt 2 + 1) / sqrt 3, condition 2 / sqrt 3, scaled Jacobian 2 / sqrt 3 sin 45
            TriangleQualityStatistics.Measure(new Vector3d(0, 0, 0), new Vector3d(1, 0, 0), new Vector3d(0, 1, 0), out minA, out maxA, out ar, out sj, out cond);
            Assert.Equal(45, minA, 10); Assert.Equal(90, maxA, 10);
            Assert.Equal((Math.Sqrt(2) + 1) / Math.Sqrt(3), ar, 12);
            Assert.Equal(2 / Math.Sqrt(3), cond, 12);
            Assert.Equal(2 / Math.Sqrt(3) * Math.Sqrt(0.5), sj, 12);
            // collinear: angles 0, 0, 180
            TriangleQualityStatistics.Measure(new Vector3d(0, 0, 0), new Vector3d(1, 0, 0), new Vector3d(2, 0, 0), out minA, out maxA, out ar, out sj, out cond);
            Assert.Equal(0, minA); Assert.Equal(180, maxA, 10);
            Assert.True(double.IsPositiveInfinity(ar)); Assert.True(double.IsPositiveInfinity(cond)); Assert.Equal(0, sj);
            // coincident corners
            TriangleQualityStatistics.Measure(Vector3d.Zero, Vector3d.Zero, new Vector3d(1, 0, 0), out minA, out maxA, out ar, out sj, out cond);
            Assert.Equal(0, minA); Assert.Equal(180, maxA); Assert.Equal(0, sj);
        }

        [Fact]
        public void TriangleQuality_DistributionAndCounts()
        {
            // a plate of right isosceles triangles plus one sliver and one degenerate triangle
            DMesh3 m = Plate(0, 1, 0, 10);
            int a = m.AppendVertex(new Vector3d(3, 0, 0)), b = m.AppendVertex(new Vector3d(4, 0, 0)), c = m.AppendVertex(new Vector3d(3.5, 0.001, 0));
            m.AppendTriangle(a, b, c);
            int d = m.AppendVertex(new Vector3d(5, 0, 0)), e = m.AppendVertex(new Vector3d(6, 0, 0)), g = m.AppendVertex(new Vector3d(7, 0, 0));
            m.AppendTriangle(d, e, g);
            var q = TriangleQualityStatistics.Compute(m);
            Assert.Equal(202, q.Triangles);
            Assert.Equal(1, q.Degenerate);
            Assert.Equal(0, q.MinAngle.Worst);
            Assert.Equal(45, q.MinAngle.Median, 10);
            Assert.Equal(45, q.MinAngle.Worst5Percent, 10);
            Assert.True(q.AspectRatio.Worst == double.PositiveInfinity);
            Assert.Equal((Math.Sqrt(2) + 1) / Math.Sqrt(3), q.AspectRatio.Median, 12);
            Assert.Equal(2, q.MinAngleBelow1);
            Assert.Equal(2, q.MinAngleBelow10);
            Assert.Equal(2, q.MinAngleBelow30);
            Assert.Equal(2, q.MaxAngleAbove160);
            Assert.Equal(202, q.AspectRatioAbove13);
            Assert.Equal(2, q.ScaledJacobianBelow05);
        }

        [Fact]
        public void Topology_GenusLoopsComponents()
        {
            var sphere = MeshTopologySummary.Compute(Sphere(1, 10));
            Assert.Equal(1, sphere.Components); Assert.Equal(2, sphere.EulerCharacteristic); Assert.Equal(0, sphere.Genus);
            Assert.Equal(1, sphere.ClosedComponents); Assert.Equal(0, sphere.BoundaryLoops);
            var torus = MeshTopologySummary.Compute(Torus(2, 0.5, 24, 12));
            Assert.Equal(0, torus.EulerCharacteristic); Assert.Equal(1, torus.Genus);
            var cyl = MeshTopologySummary.Compute(new OpenCylinderGenerator() { Slices = 16 }.Generate().MakeDMesh());
            Assert.Equal(2, cyl.BoundaryLoops); Assert.Equal(0, cyl.Genus); Assert.Equal(0, cyl.ClosedComponents);
            DMesh3 two = Torus(2, 0.5, 48, 24);
            DMesh3 s = Sphere(1, 10);
            MeshTransforms.Translate(s, new Vector3d(10, 0, 0));
            MeshEditor.Append(two, s);
            var both = MeshTopologySummary.Compute(two);
            Assert.Equal(2, both.Components); Assert.Equal(1, both.Genus);
            Assert.Equal(48 * 24 * 2, both.ComponentList[0].Triangles);       // largest first
            Assert.Equal(1, both.ComponentList[0].Genus);
            Assert.Equal(0, both.ComponentList[1].Genus);
            // changes
            Assert.Equal(MeshTopologySummary.Changes.HandlesClosed, MeshTopologySummary.Compare(torus, sphere));
            Assert.Equal(MeshTopologySummary.Changes.HandlesCreated, MeshTopologySummary.Compare(sphere, torus));
            Assert.Equal(MeshTopologySummary.Changes.ComponentsLost | MeshTopologySummary.Changes.HandlesClosed, MeshTopologySummary.Compare(both, sphere));
            Assert.Equal(MeshTopologySummary.Changes.BoundaryLoopsRemoved, MeshTopologySummary.Compare(cyl, sphere));
            // two boundary loops through one bowtie vertex count as one (documented)
            DMesh3 bow = new DMesh3();
            int c0 = bow.AppendVertex(Vector3d.Zero);
            int[] v = new int[4];
            v[0] = bow.AppendVertex(new Vector3d(1, 0, 0)); v[1] = bow.AppendVertex(new Vector3d(1, 1, 0));
            v[2] = bow.AppendVertex(new Vector3d(-1, 0, 0)); v[3] = bow.AppendVertex(new Vector3d(-1, -1, 0));
            bow.AppendTriangle(c0, v[0], v[1]); bow.AppendTriangle(c0, v[2], v[3]);
            var bt = MeshTopologySummary.Compute(bow);
            Assert.Equal(2, bt.Components); Assert.Equal(2, bt.BoundaryLoops); Assert.Equal(1, bt.BowtieVertices);
            // in one component: a 3 x 3 grid without its center and corner quad, the hole touching the outer boundary
            // at a bowtie vertex: one boundary loop counted (two when split there), genus 1/2 (documented)
            DMesh3 ring = new DMesh3();
            for (int j = 0; j <= 3; ++j)
                for (int i = 0; i <= 3; ++i)
                    ring.AppendVertex(new Vector3d(i, j, 0));
            for (int j = 0; j < 3; ++j)
                for (int i = 0; i < 3; ++i) {
                    if ((i == 1 && j == 1) || (i == 0 && j == 0)) continue;
                    int a = j * 4 + i;
                    ring.AppendTriangle(a, a + 1, a + 5);
                    ring.AppendTriangle(a, a + 5, a + 4);
                }
            var rt = MeshTopologySummary.Compute(ring);
            Assert.Equal(1, rt.Components); Assert.Equal(1, rt.BowtieVertices); Assert.Equal(1, rt.BoundaryLoops);
            Assert.Equal(0.5, rt.Genus);
            // a handle moved between components (two tori to a sphere and a genus 2 part): same total genus,
            // other genera of the components, both flags
            Func<double[], MeshTopologySummary> summary = (genera) => {
                var t = new MeshTopologySummary() { Components = genera.Length };
                foreach (double g in genera) {
                    t.Genus += g;
                    t.ComponentList.Add(new MeshTopologySummary.ComponentTopology() { Genus = g });
                }
                return t;
            };
            Assert.Equal(MeshTopologySummary.Changes.HandlesClosed | MeshTopologySummary.Changes.HandlesCreated,
                MeshTopologySummary.Compare(summary(new double[] { 1, 1 }), summary(new double[] { 2, 0 })));
            Assert.Equal(MeshTopologySummary.Changes.None, MeshTopologySummary.Compare(summary(new double[] { 1, 0 }), summary(new double[] { 0, 1 })));
        }

        [Fact]
        public void TorusVsSphere_HandleClosedFlagged()
        {
            // a torus with a tiny hole against a sphere (eg a solidify at coarse resolution that fills the hole)
            DMesh3 torus = Torus(1, 0.97, 32, 24);
            DMesh3 sphere = Sphere(1.97, 20);
            var f = new MeshFidelityMetrics(torus, sphere) { SurfaceSamples = 200, EdgeSamples = 100, VolumeSamples = 0, Curvature = false };
            Assert.True(f.Compute());
            Assert.True((f.TopologyChanges & MeshTopologySummary.Changes.HandlesClosed) != 0);
            Assert.Equal(1, f.ReferenceTopology.Genus);
            Assert.Equal(0, f.MeshTopology.Genus);
        }

        static DMesh3 Box(Vector3d min, Vector3d max)
        {
            return new TrivialBox3Generator() { Box = new Box3d(0.5 * (min + max), 0.5 * (max - min)) }.Generate().MakeDMesh();
        }

        // quad in the plane given by origin and two edge vectors, normal u x v (flip: reversed)
        static DMesh3 Quad(Vector3d o, Vector3d u, Vector3d v, int n, bool flip)
        {
            var m = new DMesh3();
            for (int j = 0; j <= n; ++j)
                for (int i = 0; i <= n; ++i)
                    m.AppendVertex(o + ((double)i / n) * u + ((double)j / n) * v);
            for (int j = 0; j < n; ++j)
                for (int i = 0; i < n; ++i) {
                    int a = j * (n + 1) + i, b = a + 1, c = a + n + 1, d = c + 1;
                    if (flip) { m.AppendTriangle(a, d, b); m.AppendTriangle(a, c, d); }
                    else { m.AppendTriangle(a, b, d); m.AppendTriangle(a, d, c); }
                }
            return m;
        }

        [Fact]
        public void OuterSurface_LeavesOutInteriorFacesAndDoubleSidedFins()
        {
            // reference: a box with a single face inside it, a nested shell inside it, and a double-sided fin outside
            // (two coincident opposite quads); the repair to the solid drops all three: recall and the sampled
            // Hausdorff distance see them as lost, the outer surface measures do not
            DMesh3 box = Box(Vector3d.Zero, Vector3d.One);
            DMesh3 reference = new DMesh3(box);
            DMesh3 inner = Quad(new Vector3d(0.2, 0.2, 0.3), new Vector3d(0.6, 0, 0), new Vector3d(0, 0.6, 0), 6, false);
            DMesh3 shell = Box(new Vector3d(0.3, 0.3, 0.55), new Vector3d(0.7, 0.7, 0.85));
            DMesh3 finA = Quad(new Vector3d(1, 0.5, 0), new Vector3d(0.5, 0, 0), new Vector3d(0, 0, 1), 5, false);
            DMesh3 finB = Quad(new Vector3d(1, 0.5, 0), new Vector3d(0.5, 0, 0), new Vector3d(0, 0, 1), 5, true);
            foreach (var part in new[] { inner, shell, finA, finB }) MeshEditor.Append(reference, part);
            // inner face 0.6 x 0.6; shell 0.4 x 0.4 top and bottom, 0.4 x 0.3 sides; fin 2 x 0.5 x 1
            double boxArea = 6, otherArea = 0.36 + (2 * 0.16 + 4 * 0.12) + 1.0;
            var f = new MeshFidelityMetrics(reference, box) { SurfaceSamples = 5000, EdgeSamples = 1000, VolumeSamples = 0, Curvature = false };
            Assert.True(f.Compute());
            Assert.True(f.Recall[2] < 0.9);
            Assert.True(f.MaxDistanceReferenceToMesh * f.Size > 0.2);
            Assert.InRange(f.OuterShare, boxArea / (boxArea + otherArea) - 0.01, boxArea / (boxArea + otherArea) + 0.01);
            for (int k = 0; k < f.OuterRecall.Length; ++k) {
                Assert.Equal(1.0, f.OuterRecall[k]);
                Assert.Equal(1.0, f.OuterFScore[k]);
            }
            Assert.True(f.OuterMaxDistanceReferenceToMesh < 1e-6);
            // an open sheet and a cavity wall are outer
            DMesh3 sheet = Plate(0, 1, 0, 10);
            var fs = new MeshFidelityMetrics(sheet, new DMesh3(sheet)) { SurfaceSamples = 5000, EdgeSamples = 1000, VolumeSamples = 0, Curvature = false };
            Assert.True(fs.Compute());
            Assert.Equal(1.0, fs.OuterShare);
            DMesh3 cavity = new DMesh3(box);
            DMesh3 hole = Box(new Vector3d(0.3, 0.3, 0.3), new Vector3d(0.7, 0.7, 0.7));
            foreach (int tid in hole.TriangleIndices().ToArray()) hole.ReverseTriOrientation(tid);
            MeshEditor.Append(cavity, hole);
            var fc = new MeshFidelityMetrics(cavity, new DMesh3(cavity)) { SurfaceSamples = 5000, EdgeSamples = 1000, VolumeSamples = 0, Curvature = false };
            Assert.True(fc.Compute());
            Assert.InRange(fc.OuterShare, 0.995, 1.0);
            // off: the outer measures stay NaN
            var off = new MeshFidelityMetrics(reference, box) { OuterSurface = false, SurfaceSamples = 200, EdgeSamples = 100, VolumeSamples = 0, Curvature = false };
            Assert.True(off.Compute());
            Assert.True(double.IsNaN(off.OuterShare) && double.IsNaN(off.OuterRecall[0]) && double.IsNaN(off.OuterFScore[0]));
        }

        [Fact]
        public void OuterEdges_LeaveOutEdgesInsideTheSolid()
        {
            // two overlapping boxes against their union: the edges of the second box inside the first are gone, but
            // not lost (inside the solid); 4 of the 20 units of edge length are inside
            DMesh3 a = Box(Vector3d.Zero, Vector3d.One), b = Box(new Vector3d(0.5, 0.25, 0.25), new Vector3d(1.5, 0.75, 0.75));
            var union = new ExactMeshBoolean(a, b, ExactMeshBoolean.Operations.Union);
            Assert.True(union.Compute());
            DMesh3 reference = new DMesh3(a);
            MeshEditor.Append(reference, b);
            var f = new MeshFidelityMetrics(reference, union.Result) { SurfaceSamples = 200, EdgeSamples = 20000, VolumeSamples = 0, Curvature = false };
            Assert.True(f.Compute());
            Assert.InRange(f.OuterEdgeShare, 0.8 - 0.01, 0.8 + 0.01);
            Assert.True(f.EdgeRecall[2] < 0.9);
            for (int k = 0; k < f.OuterEdgeRecall.Length; ++k)
                Assert.Equal(1.0, f.OuterEdgeRecall[k]);
            var off = new MeshFidelityMetrics(reference, union.Result) { OuterSurface = false, SurfaceSamples = 200, EdgeSamples = 200, VolumeSamples = 0, Curvature = false };
            Assert.True(off.Compute());
            Assert.True(double.IsNaN(off.OuterEdgeShare) && double.IsNaN(off.OuterEdgeRecall[0]));
        }

        [Fact]
        public void OuterSurface_DuplicateShells()
        {
            // a box appended twice (coincident, same orientation; winding number 0 outside, 2 inside): all outer
            DMesh3 box = Box(Vector3d.Zero, Vector3d.One);
            DMesh3 twice = new DMesh3(box);
            MeshEditor.Append(twice, box);
            var f = RunFewSamples(twice, box);
            Assert.Equal(1.0, f.OuterShare);
            Assert.Equal(1.0, f.OuterEdgeShare);
            Assert.Equal(1.0, f.OuterRecall[0]);
        }

        [Fact]
        public void OuterVolumeIoU_InteriorShellAndLayers_EqualsShellFree()
        {
            // a closed box with an interior shell (same orientation, winding number 2 inside it) and two stacked interior
            // layers facing down (below both, their winding numbers add to about -0.8, so the box's solid gets a hole
            // there), against the box itself (the repair to the solid): the whole reference's solid misses the region
            // under the layers, the solid of its outer faces is the box's, sample for sample
            DMesh3 box = Box(Vector3d.Zero, Vector3d.One);
            DMesh3 reference = new DMesh3(box);
            MeshEditor.Append(reference, Box(new Vector3d(0.6, 0.6, 0.6), new Vector3d(0.9, 0.9, 0.9)));
            MeshEditor.Append(reference, Quad(new Vector3d(0.1, 0.1, 0.5), new Vector3d(0, 0.8, 0), new Vector3d(0.8, 0, 0), 4, false));
            MeshEditor.Append(reference, Quad(new Vector3d(0.1, 0.1, 0.4), new Vector3d(0, 0.8, 0), new Vector3d(0.8, 0, 0), 4, false));
            Assert.True(MeshAnalysisNormals.TriNormal(reference, reference.TriangleCount - 1).z < -0.99);
            var withInterior = RunFewSamples(reference, box);
            var shellFree = RunFewSamples(new DMesh3(box), box);
            Assert.Equal(1.0, shellFree.VolumeIoU);
            Assert.Equal(1.0, shellFree.OuterVolumeIoU);
            Assert.Equal(1.0, shellFree.OuterFaceShare);
            // the interior distorts the winding number solid: about 2 % of the box missing
            Assert.InRange(withInterior.VolumeIoU, 0.9, 0.995);
            Assert.Equal(0.0, withInterior.VolumeMissing);
            Assert.InRange(withInterior.VolumeExtra, 0.005, 0.1);
            Assert.Equal(shellFree.OuterVolumeIoU, withInterior.OuterVolumeIoU);
            Assert.Equal(0.0, withInterior.OuterVolumeMissing);
            Assert.Equal(0.0, withInterior.OuterVolumeExtra);
            // outer faces: the box (area 6 of 6 + 0.54 + 2 * 0.64). The shell and the upper layer go in the first round; the
            // part of the lower layer under the upper one passes the rule of OuterSurface then (the upper layer lowers its
            // mean winding number below 0.75), and goes in the second
            Assert.Equal(6 / (6 + 0.54 + 1.28), withInterior.OuterFaceShare, 9);

            // the same with the box open (a quad of its top missing): the solids of the open box are the same with and
            // without the interior, the whole one is not
            DMesh3 open = Quad(Vector3d.Zero, new Vector3d(0, 1, 0), new Vector3d(1, 0, 0), 4, false);
            foreach (var side in new[] {
                Quad(Vector3d.Zero, new Vector3d(1, 0, 0), new Vector3d(0, 0, 1), 4, false),
                Quad(new Vector3d(0, 1, 0), new Vector3d(0, 0, 1), new Vector3d(1, 0, 0), 4, false),
                Quad(Vector3d.Zero, new Vector3d(0, 0, 1), new Vector3d(0, 1, 0), 4, false),
                Quad(new Vector3d(1, 0, 0), new Vector3d(0, 1, 0), new Vector3d(0, 0, 1), 4, false) })
                MeshEditor.Append(open, side);
            DMesh3 top = Quad(new Vector3d(0, 0, 1), new Vector3d(1, 0, 0), new Vector3d(0, 1, 0), 4, false);
            foreach (int tid in top.TriangleIndices().ToArray())
                if (top.GetTriCentroid(tid).x > 0.5 && top.GetTriCentroid(tid).x < 0.75 && top.GetTriCentroid(tid).y > 0.5 && top.GetTriCentroid(tid).y < 0.75)
                    top.RemoveTriangle(tid);
            MeshEditor.Append(open, top);
            DMesh3 openInterior = new DMesh3(open);
            MeshEditor.Append(openInterior, Box(new Vector3d(0.6, 0.6, 0.6), new Vector3d(0.9, 0.9, 0.9)));
            MeshEditor.Append(openInterior, Quad(new Vector3d(0.1, 0.1, 0.5), new Vector3d(0, 0.8, 0), new Vector3d(0.8, 0, 0), 4, false));
            MeshEditor.Append(openInterior, Quad(new Vector3d(0.1, 0.1, 0.4), new Vector3d(0, 0.8, 0), new Vector3d(0.8, 0, 0), 4, false));
            var o1 = RunFewSamples(openInterior, box);
            var o0 = RunFewSamples(open, box);
            Assert.Equal(o0.OuterVolumeIoU, o1.OuterVolumeIoU);
            Assert.True(o1.VolumeIoU < o0.VolumeIoU - 0.005, $"{o1.VolumeIoU} vs {o0.VolumeIoU}");
            Assert.InRange(o0.OuterVolumeIoU, 0.99, 1.0);
        }

        [Fact]
        public void OuterVolumeIoU_OverlappingPartsAndSheets()
        {
            // overlapping closed boxes against their union: the faces inside the other box are left out, the ones that
            // cross it are kept, and the outer faces still enclose the union
            DMesh3 a = Box(Vector3d.Zero, Vector3d.One), b = Box(new Vector3d(0.5, 0.25, 0.25), new Vector3d(1.5, 0.75, 0.75));
            var union = new ExactMeshBoolean(a, b, ExactMeshBoolean.Operations.Union);
            Assert.True(union.Compute());
            DMesh3 reference = new DMesh3(a);
            MeshEditor.Append(reference, b);
            var f = new MeshFidelityMetrics(reference, union.Result) { SurfaceSamples = 200, EdgeSamples = 100, VolumeSamples = 20000, Curvature = false };
            Assert.True(f.Compute());
            Assert.True(f.VolumeIoU > 0.995, $"{f.VolumeIoU}");
            Assert.True(f.OuterVolumeIoU > 0.99, $"{f.OuterVolumeIoU}");
            Assert.True(f.OuterFaceShare < 1, $"{f.OuterFaceShare}");
            // a double-sided fin on the box adds no volume, its faces are not outer
            DMesh3 finned = Box(Vector3d.Zero, Vector3d.One);
            MeshEditor.Append(finned, Quad(new Vector3d(1, 0.5, 0), new Vector3d(0.5, 0, 0), new Vector3d(0, 0, 1), 5, false));
            MeshEditor.Append(finned, Quad(new Vector3d(1, 0.5, 0), new Vector3d(0.5, 0, 0), new Vector3d(0, 0, 1), 5, true));
            var ff = new MeshFidelityMetrics(finned, Box(Vector3d.Zero, Vector3d.One)) { SurfaceSamples = 200, EdgeSamples = 100, VolumeSamples = 5000, Curvature = false };
            Assert.True(ff.Compute());
            Assert.Equal(1.0, ff.OuterVolumeIoU);
            Assert.Equal(6.0 / 7.0, ff.OuterFaceShare, 9);
            // an open sheet encloses nothing: NaN, also for the outer faces (all of them)
            DMesh3 sheet = Plate(0, 1, 0, 10);
            var fs = new MeshFidelityMetrics(sheet, new DMesh3(sheet)) { SurfaceSamples = 200, EdgeSamples = 100, VolumeSamples = 5000, Curvature = false };
            Assert.True(fs.Compute());
            Assert.True(double.IsNaN(fs.VolumeIoU) && double.IsNaN(fs.VolumeMissing) && double.IsNaN(fs.OuterVolumeIoU));
            Assert.Equal(1.0, fs.OuterFaceShare);
            // a solid that the mesh misses entirely, and off switches
            DMesh3 far = Box(new Vector3d(5, 5, 5), new Vector3d(6, 6, 6));
            var fm = new MeshFidelityMetrics(a, far) { SurfaceSamples = 200, EdgeSamples = 100, VolumeSamples = 100000, Curvature = false, RelativeThresholds = new[] { 0.01 } };
            Assert.True(fm.Compute());
            Assert.Equal(0.0, fm.VolumeIoU);
            Assert.Equal(1.0, fm.VolumeMissing);
            Assert.InRange(fm.VolumeExtra, 0.95, 1.05);       // the same volume, sampled
            Assert.Equal(0.0, fm.OuterVolumeIoU);
            var off = new MeshFidelityMetrics(reference, union.Result) { SurfaceSamples = 200, EdgeSamples = 100, VolumeSamples = 0, Curvature = false };
            Assert.True(off.Compute());
            Assert.True(double.IsNaN(off.VolumeIoU) && double.IsNaN(off.OuterVolumeIoU) && double.IsNaN(off.OuterFaceShare));
            var noOuter = new MeshFidelityMetrics(reference, union.Result) { SurfaceSamples = 200, EdgeSamples = 100, VolumeSamples = 20000, Curvature = false, OuterSurface = false };
            Assert.True(noOuter.Compute());
            Assert.Equal(f.VolumeIoU, noOuter.VolumeIoU);
            Assert.True(double.IsNaN(noOuter.OuterVolumeIoU) && double.IsNaN(noOuter.OuterFaceShare));
        }

        [Fact]
        public void VolumeIoU_SameAsMeshRepairMetrics()
        {
            // the same samples as MeshRepairMetrics.VolumeIoU (a mesh at the origin, so the local copies are the meshes)
            DMesh3 reference = Sphere(1, 16), mesh = Sphere(1.05, 12);
            Vector3d center;
            MeshFidelityMetrics.SizeOf(reference, out center);
            MeshTransforms.Translate(reference, -center);
            MeshTransforms.Translate(mesh, -center);
            var f = new MeshFidelityMetrics(reference, mesh) { SurfaceSamples = 100, EdgeSamples = 100, Curvature = false };
            Assert.True(f.Compute());
            double missing, extra;
            double iou = MeshRepairMetrics.VolumeIoU(reference, mesh, out missing, out extra);
            Assert.Equal(iou, f.VolumeIoU);
            Assert.Equal(missing, f.VolumeMissing);
            Assert.Equal(extra, f.VolumeExtra);
            // about (1 / 1.05)^3
            Assert.InRange(f.VolumeIoU, 0.85, 0.88);
        }

        static MeshFidelityMetrics RunCurvature(DMesh3 reference, DMesh3 mesh, params double[] thresholds)
        {
            // Volume sampling has its own random sequence. These checks use the default curvature sampling.
            var f = new MeshFidelityMetrics(reference, mesh) { VolumeSamples = 0 };
            if (thresholds.Length > 0) f.RelativeThresholds = thresholds;
            Assert.True(f.Compute());
            return f;
        }

        [Fact]
        public void Curvature_IdenticalAndScaledSpheres()
        {
            DMesh3 sphere = MeshCurvatureTests.Icosphere(1, 3);
            var same = RunCurvature(sphere, new DMesh3(sphere));
            Assert.True(same.MeanCurvatureError < 1e-9 && same.GaussianCurvatureError < 1e-9, $"{same.MeanCurvatureError} {same.GaussianCurvatureError}");
            // (other samples on the same surface)
            Assert.True(same.MeanCurvatureDistance < 1e-6 && same.GaussianCurvatureDistance < 1e-5, $"{same.MeanCurvatureDistance} {same.GaussianCurvatureDistance}");
            Assert.Equal(same.SurfaceSamples, same.CurvatureMeshToReference.Samples);
            // H * Size = 2, K * Size^2 = 4 on a sphere (Size = its diameter)
            Assert.Equal(2, same.CurvatureMeshToReference.MeanAbs, 3);
            Assert.InRange(same.CurvatureMeshToReference.GaussianAbs, 3.96, 4.04);
            // total |H| A_M / Size = 4 pi r^2 / r / 2r = 2 pi; total |deficit| = 4 pi
            // (of the polyhedron's area, H = 1 within 3e-5)
            double area = sphere.TriangleIndices().Sum(t => sphere.GetTriArea(t));
            Assert.InRange(area / 2, 2 * Math.PI * 0.99, 2 * Math.PI);
            Assert.Equal(area / 2, same.TotalAbsMeanCurvatureReference, 3);
            Assert.Equal(4 * Math.PI, same.TotalAbsGaussianCurvatureReference, 9);
            // a larger sphere (radius 1.1): H * Size 2 / 1.1, K * Size^2 4 / 1.21, everywhere (threshold 10 %, so the
            // samples are matched)
            DMesh3 large = MeshCurvatureTests.Icosphere(1.1, 4);
            var fl = RunCurvature(MeshCurvatureTests.Icosphere(1, 4), large, 0.1);
            double dh = 2 - 2 / 1.1, dk = 4 - 4 / 1.21;
            // (within the discretization error of K at 2562 vertices, 0.15 %)
            Assert.InRange(fl.MeanCurvatureDistance, dh * 0.999, dh * 1.001);
            Assert.InRange(fl.MeanCurvatureError, dh * 0.999, dh * 1.001);
            Assert.InRange(fl.GaussianCurvatureDistance, dk * 0.99, dk * 1.01);
            Assert.InRange(fl.GaussianCurvatureError, dk * 0.99, dk * 1.01);
        }

        [Fact]
        public void Curvature_RefinedSpheresConverge()
        {
            DMesh3 sphere = MeshCurvatureTests.Icosphere(1, 3);
            // a sphere against its refinement: small differences (the discretization error of both), shrinking with the
            // refinement by about 4 (second order)
            var r4 = RunCurvature(sphere, MeshCurvatureTests.Icosphere(1, 4));
            var r45 = RunCurvature(MeshCurvatureTests.Icosphere(1, 4), MeshCurvatureTests.Icosphere(1, 5));
            Assert.True(r4.MeanCurvatureError < 2e-3 && r4.GaussianCurvatureError < 0.05, $"{r4.MeanCurvatureError} {r4.GaussianCurvatureError}");
            Assert.True(r45.GaussianCurvatureError < r4.GaussianCurvatureError / 3, $"{r45.GaussianCurvatureError} {r4.GaussianCurvatureError}");
            Assert.True(r45.GaussianCurvatureDistance < r4.GaussianCurvatureDistance / 3, $"{r45.GaussianCurvatureDistance} {r4.GaussianCurvatureDistance}");
            Assert.True(r45.MeanCurvatureError < r4.MeanCurvatureError / 3, $"{r45.MeanCurvatureError} {r4.MeanCurvatureError}");
            // an ellipsoid (z * 1.3) differs far more than the refinement
            DMesh3 ellipsoid = MeshCurvatureTests.Icosphere(1, 4);
            MeshTransforms.Scale(ellipsoid, new Vector3d(1, 1, 1.3), Vector3d.Zero);
            var fe = RunCurvature(sphere, ellipsoid, 0.2);
            Assert.True(fe.MeanCurvatureError > 50 * r4.MeanCurvatureError, $"{fe.MeanCurvatureError} vs {r4.MeanCurvatureError}");
            Assert.True(fe.GaussianCurvatureDistance > 10 * r4.GaussianCurvatureDistance, $"{fe.GaussianCurvatureDistance} vs {r4.GaussianCurvatureDistance}");
        }

        [Fact]
        public void Curvature_PlaneAndCylinder_OpenAndDegenerate()
        {
            // a plane remeshed: H = K = 0 on both; only the interior vertices count (boundary not Valid)
            Func<DMesh3, DMesh3, MeshFidelityMetrics> runCurv = (r, m) => {
                var fm = new MeshFidelityMetrics(r, m) { SurfaceSamples = 10000, EdgeSamples = 100, VolumeSamples = 0 };
                Assert.True(fm.Compute());
                return fm;
            };
            var plane = runCurv(Plate(0, 1, 0, 10), Plate(0, 1, 0, 7));
            Assert.True(plane.MeanCurvatureError < 1e-9 && plane.GaussianCurvatureError < 1e-9);
            Assert.True(plane.MeanCurvatureDistance < 1e-9 && plane.GaussianCurvatureDistance < 1e-9);
            Assert.True(plane.CurvatureMeshToReference.Samples > 0.9 * plane.SurfaceSamples);
            Assert.Equal(0, plane.TotalAbsGaussianCurvatureReference, 9);
            // a cylinder of radius 1 and height 3 at two resolutions: K = 0, H = 1 / 2 (H * Size = Size / 2)
            DMesh3 c1 = MeshCurvatureTests.Cylinder(1, 3, 64, 32), c2 = MeshCurvatureTests.Cylinder(1, 3, 48, 40);
            var fc = runCurv(c1, c2);
            Assert.True(fc.GaussianCurvatureError < 1e-6, $"{fc.GaussianCurvatureError}");
            Assert.True(fc.MeanCurvatureError < 2e-3 * fc.CurvatureMeshToReference.MeanAbs, $"{fc.MeanCurvatureError}");
            Assert.Equal(0.5 * fc.Size, fc.CurvatureMeshToReference.MeanAbs, 2);
            // a mesh made only of degenerate triangles has no surface to sample (false), one with a few degenerate
            // triangles gives finite values
            DMesh3 withSliver = new DMesh3(c1);
            int eid = withSliver.EdgeIndices().First(e => withSliver.IsBoundaryEdge(e) == false);
            Index2i ev = withSliver.GetEdgeV(eid);
            DMesh3.EdgeSplitInfo info;
            Assert.Equal(MeshResult.Ok, withSliver.SplitEdge(eid, out info));
            withSliver.SetVertex(info.vNew, withSliver.GetVertex(ev.a));
            var fd = runCurv(c1, withSliver);
            Assert.True(MathUtil.IsFinite(fd.MeanCurvatureError) && MathUtil.IsFinite(fd.GaussianCurvatureError)
                && MathUtil.IsFinite(fd.MeanCurvatureDistance) && MathUtil.IsFinite(fd.GaussianCurvatureDistance));
            // off: NaN
            var off = new MeshFidelityMetrics(c1, c2) { SurfaceSamples = 100, EdgeSamples = 100, Curvature = false, VolumeSamples = 0 };
            Assert.True(off.Compute());
            Assert.True(double.IsNaN(off.MeanCurvatureError) && double.IsNaN(off.TotalAbsMeanCurvatureMesh) && off.CurvatureMeshToReference == null);
        }

        [Fact]
        public void Curvature_OnlyMatchedSamplesCompared()
        {
            // the reference has a flat plate far from the sphere that the mesh lost: its samples have no counterpart
            // (the F-score shows the loss) and are not compared, so the errors stay those of the sphere; the
            // distributions see the plate's zeros
            DMesh3 sphere = MeshCurvatureTests.Icosphere(1, 3);
            DMesh3 reference = new DMesh3(sphere);
            MeshEditor.Append(reference, Plate(4, 6, 0, 12));
            var f = RunFewSamples(reference, new DMesh3(sphere));
            // (plate area 2 of 2 + 12.5)
            Assert.InRange(f.CurvatureReferenceToMesh.Samples, 0.82 * f.SurfaceSamples, 0.9 * f.SurfaceSamples);
            Assert.Equal(f.SurfaceSamples, f.CurvatureMeshToReference.Samples);
            Assert.True(f.MeanCurvatureError < 1e-9 && f.GaussianCurvatureError < 1e-9, $"{f.MeanCurvatureError} {f.GaussianCurvatureError}");
            Assert.True(f.MeanCurvatureDistance > 0.1, $"{f.MeanCurvatureDistance}");
        }

        [Theory]
        [InlineData(5)]
        [InlineData(15)]
        [InlineData(20)]
        public void OuterVolumeIoU_ManyStackedLayers_KeepsTheBox(int n)
        {
            // a box with N stacked interior layers facing down: in the first round the layers lower the winding numbers
            // so much that faces of the box look interior; they come back once the layers are gone
            DMesh3 box = Box(Vector3d.Zero, Vector3d.One);
            DMesh3 reference = new DMesh3(box);
            for (int l = 0; l < n; ++l)
                MeshEditor.Append(reference, Quad(new Vector3d(0.1, 0.1, 0.1 + 0.8 * l / n), new Vector3d(0, 0.8, 0), new Vector3d(0.8, 0, 0), 2, false));
            var f = new MeshFidelityMetrics(reference, box) { SurfaceSamples = 100, EdgeSamples = 100, VolumeSamples = 2000, Curvature = false };
            Assert.True(f.Compute());
            Assert.True(f.OuterFacesConverged, $"{n}: {f.OuterFaceRounds} rounds");
            Assert.Equal(6 / (6 + n * 0.64), f.OuterFaceShare, 9);
            Assert.Equal(1.0, f.OuterVolumeIoU);
            Assert.True(f.VolumeIoU < 0.99, $"{n}: {f.VolumeIoU}");
        }

        [Fact]
        public void OuterFaces_CancelIsAskedBetweenRounds()
        {
            // #2818: the classification of the outer faces runs up to MaxOuterFaceRounds rounds, each a tree build and 8 winding numbers per face left; CancelF was asked
            // only between the stages of Compute, so a cancel during the rounds was not seen until they were all done (more than 14 minutes on a 424k face reference).
            // 15 stacked layers need many rounds; a cancel once 2 rounds are done stops the third before it starts
            DMesh3 box = Box(Vector3d.Zero, Vector3d.One);
            DMesh3 reference = new DMesh3(box);
            for (int l = 0; l < 15; ++l)
                MeshEditor.Append(reference, Quad(new Vector3d(0.1, 0.1, 0.1 + 0.8 * l / 15), new Vector3d(0, 0.8, 0), new Vector3d(0.8, 0, 0), 2, false));
            var full = new MeshFidelityMetrics(reference, box) { SurfaceSamples = 100, EdgeSamples = 100, VolumeSamples = 2000, Curvature = false };
            Assert.True(full.Compute());
            Assert.True(full.OuterFaceRounds > 3, $"{full.OuterFaceRounds} rounds");
            MeshFidelityMetrics f = null;
            int mostRounds = 0;     // (a cancelled Compute() clears its outputs, so the rounds are read where the cancel is asked)
            f = new MeshFidelityMetrics(reference, box) { SurfaceSamples = 100, EdgeSamples = 100, VolumeSamples = 2000, Curvature = false,
                CancelF = () => { mostRounds = Math.Max(mostRounds, f.OuterFaceRounds); return f.OuterFaceRounds >= 2; } };
            Assert.False(f.Compute());
            Assert.Equal(2, mostRounds);
            // not cancelled: the same result as before, bit for bit
            var again = new MeshFidelityMetrics(reference, box) { SurfaceSamples = 100, EdgeSamples = 100, VolumeSamples = 2000, Curvature = false, CancelF = () => false };
            Assert.True(again.Compute());
            Assert.Equal(full.OuterVolumeIoU, again.OuterVolumeIoU);
            Assert.Equal(full.OuterFaceRounds, again.OuterFaceRounds);
        }

        [Fact]
        public void OuterFaces_CancelIsAskedInsideARound()
        {
            // #2818: besides the start of a round, CancelF is asked after the judging of the round (before its removals), so a cancel costs one phase of a round,
            // not a whole round; seen as a second poll while the round counter still shows the same round
            DMesh3 box = Box(Vector3d.Zero, Vector3d.One);
            DMesh3 reference = new DMesh3(box);
            for (int l = 0; l < 15; ++l)
                MeshEditor.Append(reference, Quad(new Vector3d(0.1, 0.1, 0.1 + 0.8 * l / 15), new Vector3d(0, 0.8, 0), new Vector3d(0.8, 0, 0), 2, false));
            MeshFidelityMetrics f = null;
            var pollsAtRound = new Dictionary<int, int>();
            f = new MeshFidelityMetrics(reference, box) { SurfaceSamples = 100, EdgeSamples = 100, VolumeSamples = 2000, Curvature = false,
                CancelF = () => { int r = f.OuterFaceRounds; pollsAtRound[r] = pollsAtRound.TryGetValue(r, out int n) ? n + 1 : 1; return false; } };
            Assert.True(f.Compute());
            Assert.True(f.OuterFaceRounds > 3);
            // round 2 is polled at its start (counter 1, after round 1) and after its judging (counter 2)
            Assert.True(pollsAtRound[1] >= 2, $"{pollsAtRound[1]} polls with one round done");
            Assert.True(pollsAtRound[2] >= 2, $"{pollsAtRound[2]} polls with two rounds done");
            // a cancel at the poll after the judging of round 2 stops before the removals of that round: the rounds are not more than 2
            int seen = 0, most = 0;
            MeshFidelityMetrics g = null;
            g = new MeshFidelityMetrics(reference, box) { SurfaceSamples = 100, EdgeSamples = 100, VolumeSamples = 2000, Curvature = false,
                CancelF = () => { most = Math.Max(most, g.OuterFaceRounds); if (g.OuterFaceRounds == 2) seen++; return g.OuterFaceRounds == 2 && seen >= 1; } };
            Assert.False(g.Compute());
            Assert.Equal(2, most);
        }

        static DMesh3 StackedLayers(out DMesh3 box)
        {
            box = Box(Vector3d.Zero, Vector3d.One);
            DMesh3 reference = new DMesh3(box);
            for (int l = 0; l < 15; ++l)
                MeshEditor.Append(reference, Quad(new Vector3d(0.1, 0.1, 0.1 + 0.8 * l / 15), new Vector3d(0, 0.8, 0), new Vector3d(0.8, 0, 0), 2, false));
            return reference;
        }

        [Fact]
        public void OuterFaces_CancelInTheRedoPassStopsBeforeTheRedoJudging()
        {
            // #2818: the poll before a redo pass (inside the pass loop) is told apart from the poll after the judging by the faces judged again:
            // without a cancel, the first poll with 2 rounds done is before round 2's redo faces are judged, the second one after it. A cancel at
            // either (true once, false after) is the last poll: nothing is judged or asked after it, and Compute() fails (it went on and returned true)
            DMesh3 reference = StackedLayers(out DMesh3 box);
            Func<int, List<long>> run = (cancelAtPoll) => {
                var judged = new List<long>();      // faces judged again until each poll with 2 or more rounds done
                MeshFidelityMetrics f = null;
                f = new MeshFidelityMetrics(reference, box) { SurfaceSamples = 100, EdgeSamples = 100, VolumeSamples = 2000, Curvature = false,
                    CancelF = () => {
                        if (f.OuterFaceRounds >= 2)
                            judged.Add(f.OuterFaceRedoFaces);
                        return f.OuterFaceRounds == 2 && judged.Count == cancelAtPoll;
                    } };
                Assert.Equal(cancelAtPoll == 0, f.Compute());
                Assert.Equal(cancelAtPoll == 0, f.OuterFacesConverged);
                return judged;
            };
            List<long> whole = run(0);
            Assert.True(whole.Count > 2 && whole[1] > whole[0], $"{whole[1]} vs {whole[0]} faces judged again");
            Assert.Equal(whole.Take(1), run(1));
            Assert.Equal(whole.Take(2), run(2));
        }

        [Fact]
        public void OuterFaces_CancelledInstance_ComputesAgainLikeAFreshOne()
        {
            // reuse (#2818): a cancelled Compute() leaves nothing behind (the counters and the outer face state are reset at the entry)
            DMesh3 reference = StackedLayers(out DMesh3 box);
            Func<MeshFidelityMetrics> make = () => new MeshFidelityMetrics(reference, box) { SurfaceSamples = 100, EdgeSamples = 100, VolumeSamples = 2000, Curvature = false };
            MeshFidelityMetrics fresh = make();
            Assert.True(fresh.Compute());
            MeshFidelityMetrics f = null;
            f = make();
            f.CancelF = () => f.OuterFaceRounds >= 2;
            Assert.False(f.Compute());
            f.CancelF = () => false;
            Assert.True(f.Compute());
            Assert.Equal(fresh.OuterVolumeIoU, f.OuterVolumeIoU);
            Assert.Equal(fresh.OuterFaceRounds, f.OuterFaceRounds);
            Assert.Equal(fresh.OuterFaceRedoFaces, f.OuterFaceRedoFaces);
            Assert.Equal(fresh.OuterFaceShare, f.OuterFaceShare);
            Assert.Equal(fresh.OuterFacesConverged, f.OuterFacesConverged);
            Assert.Equal(fresh.OuterFaceRemovedIds, f.OuterFaceRemovedIds);
        }

        [Fact]
        public void OuterFaces_CancelAfterTheJudging_WithoutTheIncrementalPath()
        {
            // OuterFaceIncremental = false has no redo passes: the poll after the judging is the only one inside a round
            DMesh3 reference = StackedLayers(out DMesh3 box);
            MeshFidelityMetrics f = null;
            int most = 0;
            f = new MeshFidelityMetrics(reference, box) { SurfaceSamples = 100, EdgeSamples = 100, VolumeSamples = 2000, Curvature = false, OuterFaceIncremental = false,
                CancelF = () => { most = Math.Max(most, f.OuterFaceRounds); return f.OuterFaceRounds == 2; } };
            Assert.False(f.Compute());
            Assert.Equal(2, most);
        }

        [Fact]
        public void OuterFaces_CancelIsAskedInsideTheFirstRound()
        {
            // #2818: the first round judges every face of the reference (8 winding numbers each) in one parallel loop, which a cancel could not stop: on a
            // thin-walled reference of 424k faces it ran about 80 s past a 60 s budget. The loop now runs in chunks with a poll before each but the first
            DMesh3 reference = Sphere(1.0, 40);     // 9,126 faces: three chunks of 4096
            int polls = 0;
            MeshFidelityMetrics f = null;
            f = new MeshFidelityMetrics(reference, new DMesh3(reference)) { SurfaceSamples = 100, EdgeSamples = 100, VolumeSamples = 100, Curvature = false,
                CancelF = () => { if (f.OuterFaceRounds == 1 && f.OuterFaceRemovedIds == null) ++polls; return false; } };
            Assert.True(f.Compute());
            Assert.True(polls >= 3, $"{polls} polls in the first round");
            // a cancel at the first of them leaves the round unfinished
            int seen = 0;
            f.CancelF = () => f.OuterFaceRounds == 1 && ++seen == 1;
            f.Compute();
            Assert.False(f.OuterFacesConverged);
        }

        // the polls inside the outer-face classification of StackedLayers (132 faces) with the given chunk sizes; a single true at poll cancelAt
        static MeshFidelityMetrics ChunkRun(int judge, int update, int redo, int cancelAt, out int polls)
        {
            return ChunkRun(judge, update, redo, cancelAt, out polls, out _);
        }

        static MeshFidelityMetrics ChunkRun(int judge, int update, int redo, int cancelAt, out int polls, out bool ok)
        {
            DMesh3 reference = StackedLayers(out DMesh3 box);
            int n = 0;
            MeshFidelityMetrics f = null;
            f = new MeshFidelityMetrics(reference, box) { SurfaceSamples = 100, EdgeSamples = 100, VolumeSamples = 100, Curvature = false,
                JudgeChunk = judge, UpdateChunk = update, RedoChunk = redo,
                CancelF = () => f.OuterFaceRounds >= 1 && f.OuterFaceRemovedIds == null && ++n == cancelAt };
            ok = f.Compute();
            polls = n;
            return f;
        }

        [Theory]
        [InlineData(16, int.MaxValue, int.MaxValue)]        // first round
        [InlineData(int.MaxValue, 16, int.MaxValue)]        // incremental update
        [InlineData(int.MaxValue, int.MaxValue, 16)]        // judging again
        public void OuterFaces_ASingleCancel_FailsTheComputation(int judge, int update, int redo)
        {
            // CancelF that returns true once (eg one that takes a request off a queue): the classification stopped, but Compute() went on and returned true
            ChunkRun(judge, update, redo, 0, out int polls);
            Assert.True(polls > 2);
            for (int at = 1; at <= polls; at += at < 8 ? 1 : 7) {
                bool ok;
                MeshFidelityMetrics f = ChunkRun(judge, update, redo, at, out _, out ok);
                Assert.False(ok, $"cancel at poll {at} of {polls}");
                Assert.True(double.IsNaN(f.Size));
                Assert.Null(f.Precision);
                Assert.Null(f.OuterFaceRemovedIds);
                // the next run on the same instance does not remember the cancel
                f.CancelF = () => false;
                Assert.True(f.Compute());
                Assert.True(f.OuterFacesConverged);
            }
        }

        [Fact]
        public void OuterFaceRemovedIds_AreThoseOfTheReference_AlsoIfItIsWelded()
        {
            // a box inside a box, two triangles of each reversed, with unused ids, a triangle that the weld collapses and a copy of a triangle:
            // the reference is judged as a welded copy, whose ids the output had
            DMesh3 inner = Box(new Vector3d(2, 2, 2), new Vector3d(8, 8, 8)), outer = Box(Vector3d.Zero, new Vector3d(10, 10, 10));
            foreach (Similarity s in Similarity.All()) {
                var reference = new DMesh3();
                var expected = new List<int>();
                Func<Vector3d, Vector3d, Vector3d, int> loose = (a, b, c) => reference.AppendTriangle(reference.AppendVertex(a), reference.AppendVertex(b), reference.AppendVertex(c));
                int gap = reference.AppendTriangle(reference.AppendVertex(Vector3d.Zero), reference.AppendVertex(Vector3d.AxisX), reference.AppendVertex(Vector3d.AxisY));
                // (the copy of a triangle of the inner box, stored before it: the original is then the third triangle at its edges, and the weld leaves it out)
                Index3i copied = inner.GetTriangle(4);
                foreach (DMesh3 part in new[] { outer, inner }) {
                    int copy = part == inner ? loose(s.Apply(inner.GetVertex(copied.a)), s.Apply(inner.GetVertex(copied.b)), s.Apply(inner.GetVertex(copied.c))) : -1;
                    int[] vid = part.VertexIndices().Select(v => reference.AppendVertex(s.Apply(part.GetVertex(v)))).ToArray();
                    foreach (int tid in part.TriangleIndices()) {
                        Index3i t = part.GetTriangle(tid);
                        // (one triangle of the inner box has vertices of its own, so that the weld has something to do)
                        int id = part == inner && tid == 4 ? loose(reference.GetVertex(vid[t.a]), reference.GetVertex(vid[t.b]), reference.GetVertex(vid[t.c]))
                            : reference.AppendTriangle(vid[t.a], vid[t.b], vid[t.c]);
                        if (part == inner && tid != 4)
                            expected.Add(id);
                        else if (part == inner)
                            expected.Insert(0, copy);
                        if (tid == 3)       // (collapses: not judged, and so not listed)
                            loose(reference.GetVertex(vid[t.a]), reference.GetVertex(vid[t.b]), reference.GetVertex(vid[t.a]));
                    }
                }
                foreach (int k in new[] { 1, 6 }) {
                    reference.ReverseTriOrientation(expected[k + 1]);
                    reference.ReverseTriOrientation(k + 1);
                }
                reference.RemoveTriangle(gap);
                var f = new MeshFidelityMetrics(reference, Invariance.Transformed(outer, s)) { SurfaceSamples = 200, EdgeSamples = 200, VolumeSamples = 500, Curvature = false };
                Assert.True(f.Compute(), s.Name);
                Assert.True(f.OuterFacesConverged, s.Name);
                Assert.Equal(expected, f.OuterFaceRemovedIds);
            }
        }

        [Theory]
        [InlineData(16, int.MaxValue, int.MaxValue)]        // first round
        [InlineData(int.MaxValue, 16, int.MaxValue)]        // incremental update
        [InlineData(int.MaxValue, int.MaxValue, 16)]        // judging again
        public void OuterFaces_CancelBetweenTheChunksOfEachLoop_LeavesTheClassificationUnfinished(int judge, int update, int redo)
        {
            // #2818: each chunked loop polls between its chunks, and a single true at any poll of the classification stops it (not converged)
            ChunkRun(int.MaxValue, int.MaxValue, int.MaxValue, 0, out int whole);
            MeshFidelityMetrics full = ChunkRun(judge, update, redo, 0, out int polls);
            Assert.True(full.OuterFacesConverged);
            Assert.True(polls > whole, $"{polls} polls in chunks, {whole} in one piece");
            for (int at = 1; at <= polls; ++at)
                Assert.False(ChunkRun(judge, update, redo, at, out _).OuterFacesConverged, $"cancel at poll {at} of {polls}");
        }

        [Fact]
        public void ChunkedLoops_ParallelEqualsSerial()
        {
            // the outer-face loops and the volume sampling run in chunks (#2818): the same result in parallel and in series, on two chunks and more
            DMesh3 reference = Sphere(1.0, 16);
            MeshEditor.Append(reference, Sphere(0.5, 16));
            Func<bool, MeshFidelityMetrics> run = (parallel) => {
                var f = new MeshFidelityMetrics(reference, Sphere(1.0, 10)) { SurfaceSamples = 100, EdgeSamples = 100, VolumeSamples = 20000, Curvature = false, Parallel = parallel,
                    JudgeChunk = 256, UpdateChunk = 256, RedoChunk = 256 };
                Assert.True(f.Compute());
                return f;
            };
            MeshFidelityMetrics p = run(true), q = run(false);
            Assert.Equal(q.OuterFaceRemovedIds, p.OuterFaceRemovedIds);
            Assert.Equal(q.VolumeIoU, p.VolumeIoU);
            Assert.Equal(q.OuterVolumeIoU, p.OuterVolumeIoU);
            Assert.Equal(q.OuterFaceRedoFaces, p.OuterFaceRedoFaces);
        }

        [Fact]
        public void VolumeSampling_ASingleCancel_FailsAndTheInstanceComputesAgain()
        {
            // #2818: CancelF true only once, at any one of the polls (those between the sample chunks among them): never a successful run with a wrong IoU
            DMesh3 box = Box(Vector3d.Zero, Vector3d.One);
            var f = new MeshFidelityMetrics(box, new DMesh3(box)) { SurfaceSamples = 100, EdgeSamples = 100, VolumeSamples = 40000, Curvature = false };
            int total = 0;
            f.CancelF = () => { ++total; return false; };
            Assert.True(f.Compute());
            for (int at = 1; at <= total; ++at) {
                int n = 0;
                f.CancelF = () => ++n == at;
                if (f.Compute()) {      // (a single true at a poll between outer-face rounds only ends the classification)
                    Assert.Equal(1.0, f.VolumeIoU);
                    Assert.True(double.IsNaN(f.OuterVolumeIoU) || f.OuterVolumeIoU == 1.0, $"poll {at}: {f.OuterVolumeIoU}");
                }
                f.CancelF = () => false;
                Assert.True(f.Compute());
                Assert.Equal(1.0, f.VolumeIoU);
                Assert.Equal(1.0, f.OuterVolumeIoU);
            }
        }

        [Fact]
        public void VolumeSampling_CancelIsAskedBetweenItsChunks()
        {
            // #2818: the volume samples are winding numbers too (100k on each solid), not cancellable before: more samples now mean more polls
            DMesh3 box = Box(Vector3d.Zero, Vector3d.One);
            Func<int, int> polls = (samples) => {
                int n = 0;
                var f = new MeshFidelityMetrics(box, new DMesh3(box)) { SurfaceSamples = 100, EdgeSamples = 100, VolumeSamples = samples, Curvature = false,
                    OuterSurface = false, CancelF = () => { ++n; return false; } };
                Assert.True(f.Compute());
                Assert.Equal(1.0, f.VolumeIoU);
                return n;
            };
            Assert.True(polls(100000) >= polls(1000) + 20, $"{polls(100000)} against {polls(1000)}");
        }

        [Trait("Category", "Slow")]
        [Fact]
        public void OuterVolumeIoU_NotConverged_NaN()
        {
            // 70 stacked layers need more than MaxOuterFaceRounds rounds (about 1.5 per layer): the faces of an unfinished
            // classification are not reported as a solid
            DMesh3 box = Box(Vector3d.Zero, Vector3d.One);
            DMesh3 reference = new DMesh3(box);
            for (int l = 0; l < 70; ++l)
                MeshEditor.Append(reference, Quad(new Vector3d(0.1, 0.1, 0.1 + 0.8 * l / 70), new Vector3d(0, 0.8, 0), new Vector3d(0.8, 0, 0), 2, false));
            var f = new MeshFidelityMetrics(reference, box) { SurfaceSamples = 100, EdgeSamples = 100, VolumeSamples = 2000, Curvature = false };
            Assert.True(f.Compute());
            Assert.False(f.OuterFacesConverged);
            Assert.Equal(MeshFidelityMetrics.MaxOuterFaceRounds, f.OuterFaceRounds);
            Assert.True(double.IsNaN(f.OuterVolumeIoU) && double.IsNaN(f.OuterVolumeMissing) && double.IsNaN(f.OuterVolumeExtra));
            Assert.True(f.VolumeIoU < 0.99);
        }

        // a finely tessellated box with N stacked interior layers of 1 triangle each: a round removes about 1 face of
        // about 4.8k, so the rounds stall (4 rounds remove less than 0.1 % of the faces left)
        static DMesh3 StalledReference(int layers, out DMesh3 box, int side = 20)
        {
            box = new DMesh3();
            Vector3d[] axes = { Vector3d.AxisX, Vector3d.AxisY, Vector3d.AxisZ };
            for (int a = 0; a < 3; ++a)
                for (int sd = 0; sd < 2; ++sd) {
                    Vector3d u = axes[(a + 1) % 3], v = axes[(a + 2) % 3], o = axes[a] * sd;
                    MeshEditor.Append(box, Quad(o, sd == 0 ? v : u, sd == 0 ? u : v, side, false));
                }
            DMesh3 reference = new DMesh3(box);
            for (int l = 0; l < layers; ++l)
            {
                // one triangle per layer, facing down as the quads of the other tests
                var tri = new DMesh3();
                double z = 0.1 + 0.8 * l / layers;
                tri.AppendTriangle(tri.AppendVertex(new Vector3d(0.1, 0.1, z)), tri.AppendVertex(new Vector3d(0.1, 0.9, z)), tri.AppendVertex(new Vector3d(0.9, 0.9, z)));
                MeshEditor.Append(reference, tri);
            }
            return reference;
        }

        [Fact]
        public void OuterVolumeIoU_StalledRounds_StopEarlyNotConverged()
        {
            // 60 layers need about 90 rounds (more than MaxOuterFaceRounds) at about 1 face of 4.8k per round: the
            // classification stops after the 4 rounds of the stall window (OuterFaceStallRounds) instead of running to the cap
            DMesh3 reference = stalled.Reference, box = stalled.Box;
            var f = new MeshFidelityMetrics(reference, box) { SurfaceSamples = 100, EdgeSamples = 100, VolumeSamples = 200, Curvature = false };
            Assert.True(f.Compute());
            Assert.False(f.OuterFacesConverged);
            Assert.InRange(f.OuterFaceRounds, 4, 8);
            Assert.True(double.IsNaN(f.OuterVolumeIoU) && double.IsNaN(f.OuterVolumeMissing) && double.IsNaN(f.OuterVolumeExtra));
            Assert.InRange(f.OuterFaceShare, 0.9, 1.0);
            // reuse: the second computation gives the same
            int rounds = f.OuterFaceRounds;
            double share = f.OuterFaceShare;
            Assert.True(f.Compute());
            Assert.Equal(rounds, f.OuterFaceRounds);
            Assert.Equal(share, f.OuterFaceShare);
            Assert.False(f.OuterFacesConverged);
            // determinism: serial equals parallel
            var serial = new MeshFidelityMetrics(reference, box) { SurfaceSamples = 100, EdgeSamples = 100, VolumeSamples = 200, Curvature = false, Parallel = false };
            Assert.True(serial.Compute());
            Assert.Equal(rounds, serial.OuterFaceRounds);
            Assert.Equal(share, serial.OuterFaceShare);
        }

        [Fact]
        public void OuterVolumeIoU_BelowTheStallShare_RunsOn()
        {
            // 12 layers on a box of 2352 faces: 4 rounds of 1 face are 0.17 % of the faces left, above the share of
            // 0.1 %, so the rounds do not stall after 4..8 rounds and run past round 8 to completion
            DMesh3 reference = StalledReference(12, out DMesh3 box, 14);
            var f = new MeshFidelityMetrics(reference, box) { SurfaceSamples = 100, EdgeSamples = 100, VolumeSamples = 200, Curvature = false };
            Assert.True(f.Compute());
            Assert.True(f.OuterFacesConverged);
            Assert.True(f.OuterFaceRounds > 8, $"{f.OuterFaceRounds}");
        }

        [Fact]
        public void OuterVolumeIoU_LargeReferenceWithBigLayers_Converges()
        {
            // 1728 box faces and 10 layers of 72 faces: a round removes about 4 % of the faces left, no stall
            DMesh3 box = new DMesh3();
            Vector3d[] axes = { Vector3d.AxisX, Vector3d.AxisY, Vector3d.AxisZ };
            for (int a = 0; a < 3; ++a)
                for (int sd = 0; sd < 2; ++sd)
                    MeshEditor.Append(box, Quad(axes[a] * sd, sd == 0 ? axes[(a + 2) % 3] : axes[(a + 1) % 3], sd == 0 ? axes[(a + 1) % 3] : axes[(a + 2) % 3], 12, false));
            DMesh3 reference = new DMesh3(box);
            for (int l = 0; l < 10; ++l)
                MeshEditor.Append(reference, Quad(new Vector3d(0.1, 0.1, 0.1 + 0.8 * l / 10), new Vector3d(0, 0.8, 0), new Vector3d(0.8, 0, 0), 6, false));
            var f = new MeshFidelityMetrics(reference, box) { SurfaceSamples = 100, EdgeSamples = 100, VolumeSamples = 500, Curvature = false };
            Assert.True(f.Compute());
            Assert.True(f.OuterFacesConverged, $"{f.OuterFaceRounds} rounds");
            Assert.Equal(1.0, f.OuterVolumeIoU);
        }

        // the stalled reference and the invariance baseline: computed once in the class fixture (outside the time of the rows, #1928)
        public sealed class StalledFixture
        {
            public readonly DMesh3 Reference, Box;
            public readonly MeshFidelityMetrics Identity;
            public readonly DMesh3 InvarianceReference, InvarianceMesh;
            public readonly MeshFidelityMetrics InvarianceIdentity;
            public StalledFixture()
            {
                Reference = StalledReference(60, out Box);
                Identity = new MeshFidelityMetrics(Reference, Box) { SurfaceSamples = 100, EdgeSamples = 100, VolumeSamples = 200, Curvature = false };
                Assert.True(Identity.Compute());
                Assert.False(Identity.OuterFacesConverged);
                Pair(out InvarianceReference, out InvarianceMesh);
                InvarianceIdentity = new MeshFidelityMetrics(InvarianceReference, InvarianceMesh) { SurfaceSamples = 20000, EdgeSamples = 5000 };
                Assert.True(InvarianceIdentity.Compute());
                Assert.True(InvarianceIdentity.NormalsMeshToReference.ReversedFraction > 0.01);
                Assert.InRange(InvarianceIdentity.OuterShare, 0.5, 0.95);
                Assert.InRange(InvarianceIdentity.OuterEdgeShare, 0.5, 0.95);
            }
        }

        readonly StalledFixture stalled;
        public MeshFidelityMetricsTests(StalledFixture stalled) { this.stalled = stalled; }

        // (a row per similarity, #1928: the loop over Similarity.All() took 4 s alone in one test; the identity result comes from the class fixture)
        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void OuterVolumeIoU_StalledRounds_InvariantUnderSimilarityAll(string name)
        {
            DMesh3 reference = stalled.Reference, box = stalled.Box;
            MeshFidelityMetrics baseF = stalled.Identity;
            Similarity s = Similarity.ByName(name);
            if (s == Similarity.Identity) {
                Assert.False(baseF.OuterFacesConverged, s.Name);
                Assert.True(double.IsNaN(baseF.OuterVolumeIoU), s.Name);
                return;
            }
            {
                var f = new MeshFidelityMetrics(Invariance.Transformed(reference, s), Invariance.Transformed(box, s)) { SurfaceSamples = 100, EdgeSamples = 100, VolumeSamples = 200, Curvature = false };
                Assert.True(f.Compute(), s.Name);
                Assert.False(f.OuterFacesConverged, s.Name);
                Assert.True(double.IsNaN(f.OuterVolumeIoU), s.Name);
                if (s.IsExact) {
                    Assert.Equal(baseF.OuterFaceRounds, f.OuterFaceRounds);
                    Assert.Equal(baseF.OuterFaceShare, f.OuterFaceShare);
                } else {
                    // rounding can move a face between rounds
                    Assert.InRange(f.OuterFaceRounds, 4, 8);
                    Assert.Equal(baseF.OuterFaceShare, f.OuterFaceShare, 2);
                }
            }
        }

        [Fact]
        public void OuterVolumeIoU_SlowButFinishingRounds_StillConverge()
        {
            // 40 layers of 2 faces on a box of 12 faces: a round removes 2 of about 90 faces left, far above the stall
            // share, and the rounds end by themselves (the 60 layers of the stall test, on the same box, would not)
            DMesh3 box = Box(Vector3d.Zero, Vector3d.One);
            DMesh3 reference = new DMesh3(box);
            for (int l = 0; l < 40; ++l)
                MeshEditor.Append(reference, Quad(new Vector3d(0.1, 0.1, 0.1 + 0.8 * l / 40), new Vector3d(0, 0.8, 0), new Vector3d(0.8, 0, 0), 1, false));
            var f = new MeshFidelityMetrics(reference, box) { SurfaceSamples = 100, EdgeSamples = 100, VolumeSamples = 2000, Curvature = false };
            Assert.True(f.Compute());
            Assert.True(f.OuterFacesConverged);
            Assert.True(f.OuterFaceRounds > 4);
            Assert.Equal(1.0, f.OuterVolumeIoU);
        }

        [Fact]
        public void OuterFaceIncremental_SameFacesAsTheOptOut_FewerJudgements()
        {
            // stacked interior layers (many rounds): the incremental update (the default) keeps the faces of the opt-out, and the faces
            // judged again after the first round are fewer than the face-rounds of the opt-out
            foreach (int n in new[] { 5, 40 }) {
                DMesh3 box = Box(Vector3d.Zero, Vector3d.One);
                DMesh3 reference = new DMesh3(box);
                for (int l = 0; l < n; ++l)
                    MeshEditor.Append(reference, Quad(new Vector3d(0.1, 0.1, 0.1 + 0.8 * l / n), new Vector3d(0, 0.8, 0), new Vector3d(0.8, 0, 0), 2, false));
                var d = new MeshFidelityMetrics(reference, box) { OuterFaceIncremental = false, SurfaceSamples = 100, EdgeSamples = 100, VolumeSamples = 500, Curvature = false };
                Assert.True(d.Compute());
                var inc = new MeshFidelityMetrics(reference, box) { SurfaceSamples = 100, EdgeSamples = 100, VolumeSamples = 500, Curvature = false };
                Assert.True(inc.Compute());
                Assert.Equal(d.OuterFaceRemovedIds, inc.OuterFaceRemovedIds);
                Assert.Equal(d.OuterFaceRounds, inc.OuterFaceRounds);
                Assert.Equal(d.OuterFaceShare, inc.OuterFaceShare);
                Assert.Equal(d.OuterVolumeIoU, inc.OuterVolumeIoU);
                Assert.True(d.OuterFacesConverged && inc.OuterFacesConverged);
                Assert.True(d.OuterFaceRemovedIds.Length >= 8 * n);
                Assert.True(inc.OuterFaceRedoFaces > 0 && d.OuterFaceRedoFaces == 0);   // the default path is the incremental one
                if (n == 40)
                    Assert.True(inc.OuterFaceRedoFaces < inc.OuterFaceRounds * reference.TriangleCount / 2, $"{inc.OuterFaceRedoFaces}");
                // reuse
                Assert.True(inc.Compute());
                Assert.Equal(d.OuterFaceRemovedIds, inc.OuterFaceRemovedIds);
            }
        }

        [Fact]
        public void OuterFaceIncremental_SerialEqualsParallel_RepeatedRuns()
        {
            DMesh3 box = Box(Vector3d.Zero, Vector3d.One);
            DMesh3 reference = new DMesh3(box);
            for (int l = 0; l < 24; ++l)
                MeshEditor.Append(reference, Quad(new Vector3d(0.1, 0.1, 0.1 + 0.8 * l / 24), new Vector3d(0, 0.8, 0), new Vector3d(0.8, 0, 0), 2, false));
            MeshFidelityMetrics Make(bool parallel) => new MeshFidelityMetrics(reference, box) { Parallel = parallel, SurfaceSamples = 100, EdgeSamples = 100, VolumeSamples = 500, Curvature = false };
            var p0 = Make(true); Assert.True(p0.Compute());
            var s0 = Make(false); Assert.True(s0.Compute());
            Assert.Equal(p0.OuterFaceRemovedIds, s0.OuterFaceRemovedIds);
            Assert.Equal(p0.OuterFaceRounds, s0.OuterFaceRounds);
            Assert.Equal(p0.OuterFaceRedoFaces, s0.OuterFaceRedoFaces);
            Assert.Equal(p0.OuterFaceShare, s0.OuterFaceShare);
            for (int k = 0; k < 3; ++k) {
                var r = Make(true); Assert.True(r.Compute());
                Assert.Equal(p0.OuterFaceRemovedIds, r.OuterFaceRemovedIds);
                Assert.Equal(p0.OuterFaceRedoFaces, r.OuterFaceRedoFaces);
            }
            Assert.True(p0.OuterFaceRemovedIds.SequenceEqual(p0.OuterFaceRemovedIds.OrderBy(x => x)));
            var off = new MeshFidelityMetrics(reference, box) { OuterSurface = false, SurfaceSamples = 100, EdgeSamples = 100, VolumeSamples = 0, Curvature = false };
            Assert.True(off.Compute());
            Assert.Null(off.OuterFaceRemovedIds);
        }

        [Fact]
        public void OuterFaceIncremental_DefaultIsOn_AndInvariantUnderSimilarityAll()
        {
            Assert.True(new MeshFidelityMetrics(new DMesh3(), new DMesh3()).OuterFaceIncremental);
            DMesh3 box = Box(Vector3d.Zero, Vector3d.One);
            DMesh3 reference = new DMesh3(box);
            for (int l = 0; l < 12; ++l)
                MeshEditor.Append(reference, Quad(new Vector3d(0.1, 0.1, 0.1 + 0.8 * l / 12), new Vector3d(0, 0.8, 0), new Vector3d(0.8, 0, 0), 2, false));
            var baseF = new MeshFidelityMetrics(reference, box) { SurfaceSamples = 100, EdgeSamples = 100, VolumeSamples = 500, Curvature = false };
            Assert.True(baseF.Compute());
            Assert.True(baseF.OuterFacesConverged);
            foreach (Similarity s in Similarity.All()) {
                if (s == Similarity.Identity) continue;
                var f = new MeshFidelityMetrics(Invariance.Transformed(reference, s), Invariance.Transformed(box, s)) { SurfaceSamples = 100, EdgeSamples = 100, VolumeSamples = 500, Curvature = false };
                Assert.True(f.Compute(), s.Name);
                Assert.Equal(baseF.OuterFaceRemovedIds, f.OuterFaceRemovedIds);
                if (s.IsExact) {
                    Assert.Equal(baseF.OuterFaceRounds, f.OuterFaceRounds);
                    Assert.Equal(baseF.OuterFaceShare, f.OuterFaceShare);
                    Assert.Equal(baseF.OuterFaceRedoFaces, f.OuterFaceRedoFaces);
                }
            }
        }

        [Fact]
        public void OuterFaceIncremental_OptOut_PinnedGolden()
        {
            // OuterFaceIncremental = false is the code path before #1009: pinned values of a stack of 12 interior layers (taken from
            // master before the default changed), exact; the default path gives the same faces (the test above)
            DMesh3 box = Box(Vector3d.Zero, Vector3d.One);
            DMesh3 reference = new DMesh3(box);
            for (int l = 0; l < 12; ++l)
                MeshEditor.Append(reference, Quad(new Vector3d(0.1, 0.1, 0.1 + 0.8 * l / 12), new Vector3d(0, 0.8, 0), new Vector3d(0.8, 0, 0), 2, false));
            var f = new MeshFidelityMetrics(reference, box) { OuterFaceIncremental = false, SurfaceSamples = 2000, EdgeSamples = 500, VolumeSamples = 2000, Curvature = false };
            Assert.True(f.Compute());
            Assert.Equal(0L, f.OuterFaceRedoFaces);
            Assert.Equal(15, f.OuterFaceRounds);
            Assert.Equal(96, f.OuterFaceRemovedIds.Length);
            Assert.Equal(5712L, f.OuterFaceRemovedIds.Sum(x => (long)x));
            Assert.Equal(4601572671895748891L, BitConverter.DoubleToInt64Bits(f.OuterFaceShare));
            Assert.Equal(4607182418800017408L, BitConverter.DoubleToInt64Bits(f.OuterVolumeIoU));
        }

        [Fact]
        public void VolumeIoU_InsideOutReference_Oriented()
        {
            // an inside-out sphere encloses the sphere (as MeshRepairMetrics.VolumeIoU sees it), not nothing
            DMesh3 sphere = MeshCurvatureTests.Icosphere(1, 3);
            DMesh3 inverted = new DMesh3(sphere);
            foreach (int tid in inverted.TriangleIndices().ToArray()) inverted.ReverseTriOrientation(tid);
            Vector3d center;
            MeshFidelityMetrics.SizeOf(inverted, out center);
            MeshTransforms.Translate(inverted, -center);
            MeshTransforms.Translate(sphere, -center);
            var f = Run(inverted, sphere);
            double missing, extra;
            Assert.Equal(MeshRepairMetrics.VolumeIoU(inverted, sphere, out missing, out extra), f.VolumeIoU);
            Assert.Equal(1.0, f.VolumeIoU);
            Assert.Equal(1.0, f.OuterVolumeIoU);
            Assert.Equal(1.0, f.OuterFaceShare);
        }

        [Fact]
        public void VolumeIoU_OpenReference_OrientedByItsBoundsCenter()
        {
            // an open bowl (the half x < 0 of the unit sphere, outward, open at x = 0) and three copies of a closed box at
            // x in [-3, -2]. The signed volume (MeshMeasurements.VolumeArea, flux along x) about a point p is about
            // 5.08 + pi p.x: positive about the bounds center (x = -1.5), negative about the area centroid (x about -2,
            // pulled towards the boxes). Reversed by the centroid's sign, the reference would enclose nothing of the mesh
            // (here the same mesh); WindingContouring.OrientedCopy decides by the bounds center
            DMesh3 sphere = MeshCurvatureTests.Icosphere(1, 3);
            DMesh3 reference = new DMesh3();
            var map = new Dictionary<int, int>();
            foreach (int tid in sphere.TriangleIndices()) {
                Index3i t = sphere.GetTriangle(tid);
                if (sphere.GetTriCentroid(tid).x > 0) continue;
                Index3i n = Index3i.Zero;
                for (int j = 0; j < 3; ++j) {
                    int v;
                    if (map.TryGetValue(t[j], out v) == false) map[t[j]] = v = reference.AppendVertex(sphere.GetVertex(t[j]));
                    n[j] = v;
                }
                reference.AppendTriangle(n);
            }
            for (int k = 0; k < 3; ++k)
                MeshEditor.Append(reference, Box(new Vector3d(-3, -0.5, -0.5), new Vector3d(-2, 0.5, 0.5)));
            Vector3d centroid;
            MeshFidelityMetrics.SizeOf(reference, out centroid);
            Vector3d bc = MeshRepairMetrics.TriangleBounds(reference).Center;
            Func<Vector3d, double> volume = (p) => MeshMeasurements.VolumeArea(reference, reference.TriangleIndices(), (v) => reference.GetVertex(v) - p).x;
            Assert.True(volume(bc) > 0 && volume(centroid) < 0, $"{volume(bc)} {volume(centroid)}");
            var f = new MeshFidelityMetrics(reference, new DMesh3(reference)) { SurfaceSamples = 200, EdgeSamples = 100, VolumeSamples = 5000, Curvature = false };
            Assert.True(f.Compute());
            Assert.Equal(1.0, f.VolumeIoU);
            Assert.Equal(0.0, f.VolumeMissing);
        }

        [Fact]
        public void VolumeIoU_SolidTooSmallToHit_Zero()
        {
            // a tiny box inside a huge one: no sample hits the tiny solid, but it is there: 0 (as MeshRepairMetrics), not
            // NaN (which means "encloses nothing")
            DMesh3 tiny = Box(new Vector3d(-0.005, -0.005, -0.005), new Vector3d(0.005, 0.005, 0.005));
            DMesh3 huge = Box(new Vector3d(-100, -100, -100), new Vector3d(100, 100, 100));
            var f = Run(tiny, huge, 0.01);
            double missing, extra;
            Assert.Equal(MeshRepairMetrics.VolumeIoU(tiny, huge, out missing, out extra), f.VolumeIoU);
            Assert.Equal(0.0, f.VolumeIoU);
            Assert.True(double.IsNaN(f.VolumeMissing) && double.IsNaN(f.VolumeExtra));
            Assert.Equal(0.0, f.OuterVolumeIoU);
        }

        [Fact]
        public void CurvatureInterpolation_CornerFallbackAndOverflow()
        {
            var m = new DMesh3();
            m.AppendVertex(Vector3d.Zero); m.AppendVertex(new Vector3d(1, 0, 0)); m.AppendVertex(new Vector3d(0, 1, 0));
            m.AppendTriangle(0, 1, 2);
            var c = new MeshCurvature() { Valid = new[] { false, true, true }, Mean = new[] { 9.0, 1, 3 }, Gaussian = new[] { 9.0, 2, 4 } };
            double h, k;
            // at the corner of a vertex without a value: the mean of the others
            Assert.True(CurvatureAgreement.interpolate(m, c, 0, new Vector3d(1, 0, 0), out h, out k));
            Assert.Equal(2, h);
            Assert.Equal(3, k);
            Assert.True(CurvatureAgreement.interpolate(m, c, 0, new Vector3d(0.5, 0.5, 0), out h, out k));
            Assert.Equal(1, h);
            c.Valid = new[] { false, false, false };
            Assert.False(CurvatureAgreement.interpolate(m, c, 0, new Vector3d(0.2, 0.3, 0.5), out h, out k));
            // values whose normalization overflows (K 1e300 times Size^2 1e20) are left out, not infinite
            c = new MeshCurvature() { Valid = new[] { true, true, true }, Mean = new[] { 1.0, 1, 1 }, Gaussian = new[] { 1e300, 1e300, 1e300 } };
            var samples = new[] { new MeshFidelityMetrics.SurfaceSample() { Tid = 0, Bary = new Vector3d(0.2, 0.3, 0.5), ClosestTid = 0, ClosestBary = new Vector3d(0.2, 0.3, 0.5) } };
            double[] hs, ks;
            var r = CurvatureAgreement.Compute(samples, m, c, m, c, 1e10, 1, out hs, out ks);
            Assert.Equal(0, r.Samples);
            Assert.Empty(ks);
            Assert.True(double.IsNaN(r.GaussianError));
        }

        [Fact]
        public void Wasserstein1_Analytic()
        {
            Assert.Equal(0.0, MeshFidelityMetrics.Wasserstein1(new[] { 1.0, 2, 3 }, new[] { 3.0, 1, 2 }));
            Assert.Equal(0.5, MeshFidelityMetrics.Wasserstein1(new[] { 0.0, 1 }, new[] { 0.5, 1.5 }), 15);
            // a point mass against a uniform pair: |0 - 1| / 2 + |2 - 1| / 2
            Assert.Equal(1.0, MeshFidelityMetrics.Wasserstein1(new[] { 1.0 }, new[] { 0.0, 2 }), 15);
            Assert.True(double.IsNaN(MeshFidelityMetrics.Wasserstein1(new double[0], new[] { 1.0 })));
            // gaps beyond double.MaxValue: no NaN from 0 * infinity, no overflow of a finite result
            Assert.Equal(0.0, MeshFidelityMetrics.Wasserstein1(new[] { -1e308, 1e308 }, new[] { -1e308, 1e308 }));
            Assert.Equal(4.5e307, MeshFidelityMetrics.Wasserstein1(new[] { -1e308, 1e308 }, new[] { -1e308, 1e307 }), 1e294);
        }

        [Fact]
        public void NothingToSample_ReturnsFalse()
        {
            Assert.False(new MeshFidelityMetrics(Cube(), Cube()) { SurfaceSamples = 0 }.Compute());
            Assert.False(new MeshFidelityMetrics(Cube(), Cube()) { EdgeSamples = 0 }.Compute());
            // the mesh has only triangles below 1e-12 of the reference's size squared
            DMesh3 tiny = Cube();
            MeshTransforms.Scale(tiny, 1e-7);
            var f = new MeshFidelityMetrics(Cube(), tiny);
            Assert.False(f.Compute());
            Assert.Null(f.FScore);
            Assert.Null(f.MeshTopology);
        }

        [Fact]
        public void Cancel_AtAnyPoint_ClearsAllOutputs()
        {
            DMesh3 reference, mesh;
            Pair(out reference, out mesh);
            int total = 0;
            // (fewer samples than the defaults: the cancel points are at the stage boundaries, the same with any positive count, and the
            // test computes once per point; #1928)
            const int surface = 500, edge = 200, volume = 500;
            var counting = new MeshFidelityMetrics(reference, mesh) { SurfaceSamples = surface, EdgeSamples = edge, VolumeSamples = volume, CancelF = () => { total++; return false; } };
            Assert.True(counting.Compute());
            Assert.True(total >= 4);
            for (int stop = 1; stop <= total; ++stop) {
                int calls = 0;
                var f = new MeshFidelityMetrics(reference, mesh) { SurfaceSamples = surface, EdgeSamples = edge, VolumeSamples = volume, CancelF = () => ++calls >= stop };
                Assert.False(f.Compute());
                Assert.True(double.IsNaN(f.Size) && double.IsNaN(f.Chamfer) && double.IsNaN(f.EdgeChamfer) && double.IsNaN(f.OuterShare));
                Assert.True(f.FScore == null && f.OuterRecall == null && f.EdgeRecall == null && f.OuterEdgeRecall == null && f.NormalsMeshToReference == null);
                Assert.True(double.IsNaN(f.OuterEdgeShare));
                Assert.True(f.MeshQuality == null && f.ReferenceQuality == null && f.MeshTopology == null && f.ReferenceTopology == null);
                Assert.Equal(MeshTopologySummary.Changes.None, f.TopologyChanges);
            }
        }

        // Slow: two measures at the default sample counts, whose F-score the test compares exactly, 2.6 s alone (#1928)
        [Trait("Category", "Slow")]
        [Fact]
        public void Soup_SameSurfaceMeasuresAsWelded()
        {
            // documented: weld soups first; the surface measures stay close, the topology does not
            DMesh3 welded = Sphere(1, 20);
            DMesh3 soup = new DMesh3();
            foreach (int tid in welded.TriangleIndices()) {
                Index3i t = welded.GetTriangle(tid);
                soup.AppendTriangle(soup.AppendVertex(welded.GetVertex(t.a)), soup.AppendVertex(welded.GetVertex(t.b)), soup.AppendVertex(welded.GetVertex(t.c)));
            }
            DMesh3 other = Sphere(1.01, 24);
            var a = new MeshFidelityMetrics(welded, other) { VolumeSamples = 0, Curvature = false };
            Assert.True(a.Compute());
            var b = new MeshFidelityMetrics(soup, other) { VolumeSamples = 0, Curvature = false };
            Assert.True(b.Compute());
            Assert.Equal(a.FScore[1], b.FScore[1]);
            Assert.InRange(b.NormalConsistency, a.NormalConsistency - 1e-3, a.NormalConsistency + 1e-3);
            Assert.Equal(a.SharpEdgeLengthReference, b.SharpEdgeLengthReference);
            Assert.Equal(welded.TriangleCount, b.ReferenceTopology.Components);
        }

        [Fact]
        public void EmptyOrNonFinite_ReturnsFalse()
        {
            var f = new MeshFidelityMetrics(Cube(), new DMesh3());
            Assert.False(f.Compute());
            Assert.True(double.IsNaN(f.Chamfer));
            Assert.Null(f.FScore);
            DMesh3 bad = Cube();
            bad.SetVertex(0, new Vector3d(double.NaN, 0, 0));
            f = new MeshFidelityMetrics(bad, Cube());
            Assert.False(f.Compute());
            // a reference without extent
            DMesh3 point = new DMesh3();
            int a = point.AppendVertex(Vector3d.One), b = point.AppendVertex(Vector3d.One), c = point.AppendVertex(Vector3d.One);
            point.AppendTriangle(a, b, c);
            f = new MeshFidelityMetrics(point, Cube());
            Assert.False(f.Compute());
            Assert.True(double.IsNaN(f.Size));
        }

        // a mesh with features, curvature, a reversed patch and a different tessellation than the reference
        static void Pair(out DMesh3 reference, out DMesh3 mesh)
        {
            reference = BevelledCube(0.1);
            DMesh3 s1 = Sphere(0.3, 12);
            MeshTransforms.Translate(s1, new Vector3d(2, 0.5, 0.5));
            MeshEditor.Append(reference, s1);
            // inner geometry, so that the outer surface and edge classification is part of the comparisons: a face
            // inside the bevelled cube and a box overlapping it (its part inside is inner)
            MeshEditor.Append(reference, Quad(new Vector3d(0.2, 0.2, 0.4), new Vector3d(0.6, 0, 0), new Vector3d(0, 0.6, 0), 4, false));
            MeshEditor.Append(reference, Box(new Vector3d(0.7, 0.3, 0.3), new Vector3d(1.3, 0.6, 0.6)));
            mesh = Cube();
            DMesh3 s2 = Sphere(0.31, 16);
            MeshTransforms.Translate(s2, new Vector3d(2, 0.5, 0.52));
            foreach (int tid in s2.TriangleIndices().ToArray())
                if (s2.GetTriCentroid(tid).z > 0.7) s2.ReverseTriOrientation(tid);
            MeshEditor.Append(mesh, s2);
        }

        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void Invariance_SimilarityAll(string name)
        {
            DMesh3 reference = stalled.InvarianceReference, mesh = stalled.InvarianceMesh;
            MeshFidelityMetrics baseF = stalled.InvarianceIdentity;
            Similarity s = Similarity.ByName(name);
            if (s == Similarity.Identity)
                return;
            List<double> expected = Values(baseF);
            var f = new MeshFidelityMetrics(Invariance.Transformed(reference, s), Invariance.Transformed(mesh, s)) { SurfaceSamples = 20000, EdgeSamples = 5000 };
            Assert.True(f.Compute(), s.Name);
            List<double> got = Values(f);
            // the size is in mesh units
            got[0] /= s.Scale;
            if (s.IsExact) {
                AssertBitEqual(expected, got);
                return;
            }
            Assert.Equal(expected.Count, got.Count);
            // the normal agreement block of Values: Samples, MeanAbsCos, MeanAngle, MatchedSamples, ReversedFraction
            int normals = 11 + 6 * baseF.RelativeThresholds.Length;
            // OuterFaceRounds (after it: OuterFacesConverged, 2 x 5 curvature agreement values, 8 curvature values): which
            // faces a round removes depends on means near the round's threshold, so rounding can split or merge rounds;
            // the faces kept in the end (OuterFaceShare, OuterVolumeIoU) are compared
            int rounds = expected.Count - 20;
            for (int i = 0; i < expected.Count; ++i) {
                double x = expected[i], y = got[i];
                if (i == rounds) continue;
                if (double.IsNaN(x) || double.IsInfinity(x)) { Assert.True(x.Equals(y), $"{s}: value {i}: {x} vs {y}"); continue; }
                // shares can move by a few samples whose distance is at a threshold; counts by a few elements
                double tol = 2e-3 * Math.Max(1, Math.Abs(x));
                // the normal at a closest point jumps where a sample is equally close to two faces (here: samples on
                // the cube's faces in the planes of the bevelled cube's faces, next to the bevel): about 0.1% of
                // the samples get another normal by rounding, up to 90 degrees
                if (i == normals + 2 || i == normals + 7) tol = 0.2;
                if (i == normals + 1 || i == normals + 6) tol = 4e-3;
                Assert.True(Math.Abs(x - y) <= tol, $"{s}: value {i}: {x:R} vs {y:R}");
            }
        }

        // Multiple 256-sample parallel blocks with non-zero trailing partial blocks per stage (4000 = 15*256+160, 1000 = 3*256+232; #1928)
        static MeshFidelityMetrics Fewer(DMesh3 reference, DMesh3 mesh, bool parallel = true, int seed = -1)
        {
            var f = new MeshFidelityMetrics(reference, mesh) { SurfaceSamples = 4000, EdgeSamples = 1000, VolumeSamples = 4000, Parallel = parallel };
            if (seed >= 0) f.Seed = seed;
            return f;
        }

        [Fact]
        public void Determinism_ParallelEqualsSerial_RepeatedRuns()
        {
            DMesh3 reference, mesh;
            Pair(out reference, out mesh);
            var p = Fewer(reference, mesh);
            Assert.True(p.Compute());
            var s = Fewer(reference, mesh, parallel: false);
            Assert.True(s.Compute());
            AssertBitEqual(Values(p), Values(s));
            for (int k = 0; k < 3; ++k) {
                var r = Fewer(reference, mesh);
                Assert.True(r.Compute());
                AssertBitEqual(Values(p), Values(r));
            }
            // another seed gives other samples, but about the same values
            var other = Fewer(reference, mesh, seed: 7);
            Assert.True(other.Compute());
            Assert.NotEqual(p.Chamfer, other.Chamfer);
            Assert.InRange(other.Chamfer, p.Chamfer * 0.95, p.Chamfer * 1.05);
        }

        [Fact]
        public void Reuse_SecondComputeEqualsFreshInstance()
        {
            DMesh3 reference, mesh;
            Pair(out reference, out mesh);
            DMesh3 other = BevelledCube(0.05);
            var f = Fewer(reference, mesh);
            Assert.True(f.Compute());
            List<double> first = Values(f);
            Assert.True(f.Compute());
            AssertBitEqual(first, Values(f));
            f.Mesh = other;
            Assert.True(f.Compute());
            var fresh = Fewer(reference, other);
            Assert.True(fresh.Compute());
            AssertBitEqual(Values(fresh), Values(f));
            // without the volume IoUs, their outputs (also the rounds) are reset
            var noVolume = Fewer(reference, other);
            noVolume.VolumeSamples = 0;
            Assert.True(f.OuterFaceRounds > 0 && f.OuterFacesConverged);
            f.VolumeSamples = 0;
            Assert.True(f.Compute());
            Assert.True(noVolume.Compute());
            AssertBitEqual(Values(noVolume), Values(f));
            Assert.Equal(0, f.OuterFaceRounds);
            Assert.False(f.OuterFacesConverged);
            Assert.True(double.IsNaN(f.OuterVolumeIoU) && double.IsNaN(f.VolumeIoU));
            // a failing compute clears the outputs of the previous one
            f.Mesh = new DMesh3();
            Assert.False(f.Compute());
            Assert.Null(f.FScore);
            Assert.Null(f.MeshTopology);
            Assert.True(double.IsNaN(f.EdgeChamfer));
        }
    }
}
