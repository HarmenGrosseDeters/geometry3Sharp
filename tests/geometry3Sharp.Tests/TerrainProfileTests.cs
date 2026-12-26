// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    public class TerrainProfileTests
    {
        static DMesh3 GridMesh(int nx, int ny, double dx, Func<int, int, double> zFn, Func<int, int, bool> skipCell = null)
        {
            var mesh = new DMesh3();
            var vid = new int[nx, ny];
            for (int j = 0; j < ny; ++j)
                for (int i = 0; i < nx; ++i)
                    vid[i, j] = mesh.AppendVertex(new Vector3d(i * dx, j * dx, zFn(i, j)));
            for (int j = 0; j < ny - 1; ++j)
                for (int i = 0; i < nx - 1; ++i) {
                    if (skipCell != null && skipCell(i, j)) continue;
                    int a = vid[i, j], b = vid[i + 1, j], c = vid[i + 1, j + 1], d = vid[i, j + 1];
                    mesh.AppendTriangle(a, b, c);
                    mesh.AppendTriangle(a, c, d);
                }
            return mesh;
        }

        [Fact]
        public void SlopedPlane_EveryEdgeCrossingAndPathVertexSampledExactly()
        {
            // z = 2*x + 3*y on [0, 4] x [0, 4]
            DMesh3 plane = GridMesh(5, 5, 1.0, (i, j) => 2.0 * i + 3.0 * j);
            var path = new List<Vector2d> {
                new Vector2d(0.25, 0.5),
                new Vector2d(3.75, 0.5),
                new Vector2d(3.75, 3.25)
            };

            var tp = new TerrainProfile(plane) { Path = path };
            Assert.True(tp.Compute());
            Assert.Equal(TerrainProfileStatus.Ok, tp.Status);
            Assert.Empty(tp.Gaps);
            Assert.Equal(3.5 + 2.75, tp.TotalLength, 12);

            // Segment 1: y = 0.5 from x = 0.25 to x = 3.75 crosses:
            //   x = 0.5 (diag of cell 0), x = 1, 1.5, 2, 2.5, 3, 3.5 -> 7 crossings + 2 endpoints = 9 samples.
            // Segment 2: x = 3.75 from y = 0.5 to y = 3.25 crosses:
            //   y = 0.75 (diag of cell (3,0)), y = 1, 1.75, 2, 2.75, 3 -> 6 crossings + end (start shared) = 7 more samples -> 16 total.
            Assert.Equal(16, tp.Samples.Count);
            for (int i = 0; i < tp.Samples.Count; ++i) {
                TerrainProfileSample s = tp.Samples[i];
                Assert.Equal(2.0 * s.Point.x + 3.0 * s.Point.y, s.Point.z, 12);
                if (i > 0)
                    Assert.True(s.Station > tp.Samples[i - 1].Station, "Stations must strictly increase on continuous terrain");
            }
            Assert.Equal(0.0, tp.Samples[0].Station, 12);
            Assert.Equal(3.5, tp.Samples[8].Station, 12); // bend vertex (3.75, 0.5)
            Assert.Equal(6.25, tp.Samples[tp.Samples.Count - 1].Station, 12);
        }

        [Fact]
        public void ThroughMeshVertices_AndAlongMeshEdges_SingleSamplePerVertex()
        {
            DMesh3 tin = GridMesh(5, 5, 1.0, (i, j) => i * i + 2.0 * j);

            // Walk diagonally right through mesh vertices (0,0) -> (4,4) along diagonals (0,0)-(1,1)-...-(4,4).
            var diag = new TerrainProfile(tin) {
                Path = new[] { new Vector2d(0, 0), new Vector2d(4, 4) }
            };
            Assert.True(diag.Compute());
            Assert.Empty(diag.Gaps);
            Assert.Equal(5, diag.Samples.Count);
            for (int k = 0; k <= 4; ++k) {
                Assert.Equal(k * Math.Sqrt(2.0), diag.Samples[k].Station, 12);
                Assert.Equal(new Vector3d(k, k, k * k + 2.0 * k), diag.Samples[k].Point);
            }

            // Walk along horizontal mesh edge row y = 2 from x = 0 to x = 4.
            var horiz = new TerrainProfile(tin) {
                Path = new[] { new Vector2d(0, 2), new Vector2d(4, 2) }
            };
            Assert.True(horiz.Compute());
            Assert.Empty(horiz.Gaps);
            Assert.Equal(5, horiz.Samples.Count);
            for (int k = 0; k <= 4; ++k) {
                Assert.Equal((double)k, horiz.Samples[k].Station, 12);
                Assert.Equal(new Vector3d(k, 2.0, k * k + 4.0), horiz.Samples[k].Point);
            }
        }

        [Fact]
        public void VerticalWall_EmitsTwoSamplesAtExactSameStation()
        {
            // Left shelf x in [0, 5] at z = 2; vertical wall at x = 5; right shelf x in [5, 10] at z = 9; y in [0, 4].
            var m = new DMesh3();
            int a0 = m.AppendVertex(new Vector3d(0, 0, 2));
            int a1 = m.AppendVertex(new Vector3d(0, 4, 2));
            int l0 = m.AppendVertex(new Vector3d(5, 0, 2));
            int l1 = m.AppendVertex(new Vector3d(5, 4, 2));
            int h0 = m.AppendVertex(new Vector3d(5, 0, 9));
            int h1 = m.AppendVertex(new Vector3d(5, 4, 9));
            int b0 = m.AppendVertex(new Vector3d(10, 0, 9));
            int b1 = m.AppendVertex(new Vector3d(10, 4, 9));

            m.AppendTriangle(a0, l0, l1);
            m.AppendTriangle(a0, l1, a1);
            m.AppendTriangle(l0, h0, h1);
            m.AppendTriangle(l0, h1, l1);
            m.AppendTriangle(h0, b0, b1);
            m.AppendTriangle(h0, b1, h1);

            // Forward: z jumps from 2 to 9 at station 5.0
            var fwd = new TerrainProfile(m) {
                Path = new[] { new Vector2d(0, 1.5), new Vector2d(10, 1.5) }
            };
            Assert.True(fwd.Compute());
            Assert.Empty(fwd.Gaps);
            var atWall = fwd.Samples.Where(s => s.Station == 5.0).ToList();
            Assert.Equal(2, atWall.Count);
            Assert.Equal(2.0, atWall[0].Point.z);
            Assert.Equal(9.0, atWall[1].Point.z);

            // Reverse: z drops from 9 to 2 at station 5.0
            var rev = new TerrainProfile(m) {
                Path = new[] { new Vector2d(10, 1.5), new Vector2d(0, 1.5) }
            };
            Assert.True(rev.Compute());
            Assert.Empty(rev.Gaps);
            var revWall = rev.Samples.Where(s => s.Station == 5.0).ToList();
            Assert.Equal(2, revWall.Count);
            Assert.Equal(9.0, revWall[0].Point.z);
            Assert.Equal(2.0, revWall[1].Point.z);
        }

        [Fact]
        public void HolesAndOutsidePath_ReportExactGapsAndNeverGuessHeights()
        {
            // Terrain on [0, 6] x [0, 6] with interior hole [2, 4] x [2, 4] removed.
            DMesh3 tin = GridMesh(7, 7, 1.0, (i, j) => 10.0 + i,
                skipCell: (i, j) => i >= 2 && i < 4 && j >= 2 && j < 4);

            // Path: (-2, 3) -> (8, 3) -> (8, 5) -> (5, 5)
            // Segment 1 (len 10): outside [-2,0] => gap [0, 2]; terrain [0,2]; hole [2,4] => gap [4, 6]; terrain [4,6]; outside [6,8] => gap [8, 10]
            // Segment 2 (len 2): completely outside => merges into gap [8, 12]
            // Segment 3 (len 3): outside from (8,5) to (6,5) => merges into gap [8, 14]; terrain [6,5] -> [5,5] (stations [14, 15])
            var tp = new TerrainProfile(tin) {
                Path = new[] {
                    new Vector2d(-2, 3),
                    new Vector2d(8, 3),
                    new Vector2d(8, 5),
                    new Vector2d(5, 5)
                }
            };
            Assert.True(tp.Compute());
            Assert.Equal(3, tp.Gaps.Count);
            Assert.Equal(0.0, tp.Gaps[0].StartStation, 12);
            Assert.Equal(2.0, tp.Gaps[0].EndStation, 12);
            Assert.Equal(4.0, tp.Gaps[1].StartStation, 12);
            Assert.Equal(6.0, tp.Gaps[1].EndStation, 12);
            Assert.Equal(8.0, tp.Gaps[2].StartStation, 12);
            Assert.Equal(14.0, tp.Gaps[2].EndStation, 12);

            // No sample may lie strictly inside any gap.
            foreach (var s in tp.Samples) {
                foreach (var g in tp.Gaps)
                    Assert.False(s.Station > g.StartStation && s.Station < g.EndStation);
            }
        }

        [Fact]
        public void BoundaryCornerGraze_EmitsSingleSampleBetweenTwoGaps()
        {
            DMesh3 tin = GridMesh(3, 3, 1.0, (i, j) => 5.0);
            // Diagonal path passing outside [0,2]^2 except grazing corner (0,0) at station sqrt(2).
            var tp = new TerrainProfile(tin) {
                Path = new[] { new Vector2d(-1, 1), new Vector2d(1, -1) }
            };
            Assert.True(tp.Compute());
            Assert.Single(tp.Samples);
            Assert.Equal(Math.Sqrt(2.0), tp.Samples[0].Station, 12);
            Assert.Equal(new Vector3d(0, 0, 5.0), tp.Samples[0].Point);
            Assert.Equal(2, tp.Gaps.Count);
            Assert.Equal(0.0, tp.Gaps[0].StartStation, 12);
            Assert.Equal(Math.Sqrt(2.0), tp.Gaps[0].EndStation, 12);
            Assert.Equal(Math.Sqrt(2.0), tp.Gaps[1].StartStation, 12);
            Assert.Equal(2.0 * Math.Sqrt(2.0), tp.Gaps[1].EndStation, 12);
        }

        [Fact]
        public void ExactOrient2d_NearGrazingEdge_ResolvesWithoutTolerance()
        {
            // Single triangle (0,0)-(1,0)-(1,1) with z = x + 2*y.
            var tin = new DMesh3();
            int a = tin.AppendVertex(new Vector3d(0, 0, 0));
            int b = tin.AppendVertex(new Vector3d(1, 0, 1));
            int c = tin.AppendVertex(new Vector3d(1, 1, 3));
            tin.AppendTriangle(a, b, c);

            double eps = 1e-13;
            // Passes strictly outside vertex (0,0) by +eps in y -> must miss completely!
            var miss = new TerrainProfile(tin) {
                Path = new[] { new Vector2d(-1, eps), new Vector2d(1, 1.0 + eps) }
            };
            Assert.True(miss.Compute());
            Assert.Empty(miss.Samples);
            Assert.Single(miss.Gaps);

            // Passes strictly inside by -eps in y -> must hit with two samples!
            var hit = new TerrainProfile(tin) {
                Path = new[] { new Vector2d(-1, -eps), new Vector2d(1, 1.0 - eps) }
            };
            Assert.True(hit.Compute());
            Assert.Equal(2, hit.Samples.Count);
            Assert.Equal(1, hit.Gaps.Count);
        }

        [Fact]
        public void ShuffledTrianglesAndVertices_AndPowerOfTwoScaling_AreBitIdentical()
        {
            DMesh3 baseMesh = GridMesh(7, 7, 1.0, (i, j) => 0.3 * i + 0.7 * j + Math.Sin(i + j));
            var path = new[] {
                new Vector2d(-0.5, 1.0),
                new Vector2d(3.0, 3.0), // hits interior mesh vertex (3,3)
                new Vector2d(6.5, 4.25)
            };
            var tpBase = new TerrainProfile(baseMesh) { Path = path };
            Assert.True(tpBase.Compute());

            // Shuffled vertices + triangles + mixed winding
            var rng = new Random(3842);
            int[] vPerm = Enumerable.Range(0, baseMesh.VertexCount).OrderBy(_ => rng.Next()).ToArray();
            var invV = new int[vPerm.Length];
            var shuffled = new DMesh3();
            for (int i = 0; i < vPerm.Length; ++i)
                invV[vPerm[i]] = shuffled.AppendVertex(baseMesh.GetVertex(vPerm[i]));
            int[] tOrder = baseMesh.TriangleIndices().OrderBy(_ => rng.Next()).ToArray();
            for (int k = 0; k < tOrder.Length; ++k) {
                Index3i t = baseMesh.GetTriangle(tOrder[k]);
                if ((k & 1) == 0) shuffled.AppendTriangle(invV[t.a], invV[t.b], invV[t.c]);
                else shuffled.AppendTriangle(invV[t.a], invV[t.c], invV[t.b]);
            }
            var tpShuf = new TerrainProfile(shuffled) { Path = path };
            Assert.True(tpShuf.Compute());
            AssertProfilesBitIdentical(tpBase, tpShuf, 1.0);

            // Power-of-two scaling
            foreach (int exp in new[] { -5, 4, 11 }) {
                double s = Math.Pow(2.0, exp);
                double inv = Math.Pow(2.0, -exp);
                var scaled = new DMesh3(baseMesh);
                foreach (int vid in scaled.VertexIndices())
                    scaled.SetVertex(vid, scaled.GetVertex(vid) * s);
                var scaledPath = path.Select(p => p * s).ToArray();
                var tpScaled = new TerrainProfile(scaled) { Path = scaledPath };
                Assert.True(tpScaled.Compute());
                AssertProfilesBitIdentical(tpBase, tpScaled, inv);
            }
        }

        [Fact]
        public void UpAxis_YAndX_MatchPermutedZUpBitIdentically()
        {
            DMesh3 zMesh = GridMesh(5, 5, 1.0, (i, j) => 1.5 * i + 0.5 * j);
            var path = new[] { new Vector2d(0.5, 0.5), new Vector2d(3.5, 2.5) };
            var tpZ = new TerrainProfile(zMesh) { Path = path, UpAxis = TerrainUpAxis.Z };
            Assert.True(tpZ.Compute());

            // Y-up: original (x, y, z) = (v, h, u)
            var yMesh = new DMesh3(zMesh);
            foreach (int vid in yMesh.VertexIndices()) {
                Vector3d p = zMesh.GetVertex(vid);
                yMesh.SetVertex(vid, new Vector3d(p.y, p.z, p.x));
            }
            var tpY = new TerrainProfile(yMesh) { Path = path, UpAxis = TerrainUpAxis.Y };
            Assert.True(tpY.Compute());
            Assert.Equal(tpZ.Samples.Count, tpY.Samples.Count);
            for (int i = 0; i < tpZ.Samples.Count; ++i) {
                Assert.Equal(tpZ.Samples[i].Station, tpY.Samples[i].Station);
                Vector3d zp = tpZ.Samples[i].Point;
                Assert.Equal(new Vector3d(zp.y, zp.z, zp.x), tpY.Samples[i].Point);
            }

            // X-up: original (x, y, z) = (h, u, v)
            var xMesh = new DMesh3(zMesh);
            foreach (int vid in xMesh.VertexIndices()) {
                Vector3d p = zMesh.GetVertex(vid);
                xMesh.SetVertex(vid, new Vector3d(p.z, p.x, p.y));
            }
            var tpX = new TerrainProfile(xMesh) { Path = path, UpAxis = TerrainUpAxis.X };
            Assert.True(tpX.Compute());
            Assert.Equal(tpZ.Samples.Count, tpX.Samples.Count);
            for (int i = 0; i < tpZ.Samples.Count; ++i) {
                Assert.Equal(tpZ.Samples[i].Station, tpX.Samples[i].Station);
                Vector3d zp = tpZ.Samples[i].Point;
                Assert.Equal(new Vector3d(zp.z, zp.x, zp.y), tpX.Samples[i].Point);
            }
        }

        [Fact]
        public void InvalidInputs_NonHeightField_ReuseAndCancellation()
        {
            DMesh3 good = GridMesh(4, 4, 1.0, (i, j) => (double)(i + j));

            // Null/short path
            var tpShort = new TerrainProfile(good) { Path = new[] { new Vector2d(0, 0) } };
            Assert.False(tpShort.Compute());
            Assert.Equal(TerrainProfileStatus.InvalidInput, tpShort.Status);

            // Non-finite path coordinate
            var tpNan = new TerrainProfile(good) { Path = new[] { new Vector2d(0, 0), new Vector2d(double.NaN, 1) } };
            Assert.False(tpNan.Compute());
            Assert.Equal(TerrainProfileStatus.NonFiniteCoordinate, tpNan.Status);

            // Overhang -> NotHeightField
            var over = new DMesh3();
            int a = over.AppendVertex(new Vector3d(0, 0, 0));
            int b = over.AppendVertex(new Vector3d(4, 0, 0));
            int c = over.AppendVertex(new Vector3d(0, 4, 0));
            int d = over.AppendVertex(new Vector3d(1, 1, 5));
            int e = over.AppendVertex(new Vector3d(5, 1, 5));
            int f = over.AppendVertex(new Vector3d(1, 5, 5));
            over.AppendTriangle(a, b, c);
            over.AppendTriangle(d, e, f);
            var tpOver = new TerrainProfile(over) { Path = new[] { new Vector2d(0, 0), new Vector2d(2, 2) } };
            Assert.False(tpOver.Compute());
            Assert.Equal(TerrainProfileStatus.NotHeightField, tpOver.Status);

            // Compute twice, cancel, reuse
            var tp = new TerrainProfile(good) { Path = new[] { new Vector2d(0.5, 0.5), new Vector2d(2.5, 2.5) } };
            Assert.True(tp.Compute());
            var snapSamples = tp.Samples.ToArray();

            tp.CancelF = () => true;
            Assert.False(tp.Compute());
            Assert.Equal(TerrainProfileStatus.Cancelled, tp.Status);
            Assert.Empty(tp.Samples);

            tp.CancelF = () => false;
            Assert.True(tp.Compute());
            Assert.Equal(snapSamples.Length, tp.Samples.Count);
            for (int i = 0; i < snapSamples.Length; ++i) {
                Assert.Equal(snapSamples[i].Station, tp.Samples[i].Station);
                Assert.Equal(snapSamples[i].Point, tp.Samples[i].Point);
            }
        }

        [Fact]
        public void CloseCrossings_ExactBigIntegerOrdering_AndMonotonicStations_KillsM5AndFinding1()
        {
            // Two disjoint triangles crossing y = 0 at t1 = 0.5 and t2 = 0.5 + 2^-50 (within cancellation margin!),
            // where triangle 1 has a long nearly-parallel edge inducing cancellation in double.
            // CompareParam must order t1 < t2 via ExactParamFraction AND bpStation must stay monotonic with a gap!
            var m = new DMesh3();
            double delta = Math.Pow(2.0, -48); // ~3.55e-15 (inside combined double error bound!)
            // Triangle 1: x - y <= 0.5 everywhere; crosses y = 0 along slanted edge at exact x = 0.5.
            int t1a = m.AppendVertex(new Vector3d(0.0, 0.0, 2.0));
            int t1b = m.AppendVertex(new Vector3d(0.5 - 1e-6, -1e-6, 2.0));
            int t1c = m.AppendVertex(new Vector3d(0.5 + 1e-6, 1e-6, 2.0));
            m.AppendTriangle(t1a, t1b, t1c);

            // Triangle 2: x - y >= 0.5 + delta everywhere -> strictly separated by line x - y = 0.5 + delta/2,
            // crossing y = 0 along parallel slanted edge at exact x = 0.5 + delta!
            int t2a = m.AppendVertex(new Vector3d(1.0, 0.0, 5.0));
            int t2b = m.AppendVertex(new Vector3d(0.5 + 1e-6 + delta, 1e-6, 5.0));
            int t2c = m.AppendVertex(new Vector3d(0.5 - 1e-6 + delta, -1e-6, 5.0));
            m.AppendTriangle(t2a, t2b, t2c);

            var tp = new TerrainProfile(m) { Path = new[] { new Vector2d(0.0, 0.0), new Vector2d(1.0, 0.0) } };
            Assert.True(tp.Compute(), $"Unexpected failure: {tp.Status}: {tp.Message}");
            Assert.Equal(4, tp.Samples.Count);
            Assert.Single(tp.Gaps);
            Assert.True(tp.Gaps[0].EndStation > tp.Gaps[0].StartStation);
            for (int i = 1; i < tp.Samples.Count; ++i)
                Assert.True(tp.Samples[i].Station >= tp.Samples[i - 1].Station, "Stations must never decrease");
            Assert.Equal(2.0, tp.Samples[1].Point.z);
            Assert.Equal(5.0, tp.Samples[2].Point.z);
        }

        [Fact]
        public void DisjointOverlappingAabbTriangles_SeparatedOnlyBySecondTriangle_Succeeds_KillsM6()
        {
            var m = new DMesh3();
            int a0 = m.AppendVertex(new Vector3d(0, 0, 1));
            int a1 = m.AppendVertex(new Vector3d(2, 1, 2));
            int a2 = m.AppendVertex(new Vector3d(0, 2, 1));
            int b0 = m.AppendVertex(new Vector3d(2.05, 0, 3));
            int b1 = m.AppendVertex(new Vector3d(3, 0, 4));
            int b2 = m.AppendVertex(new Vector3d(2.05, 2, 3));
            m.AppendTriangle(a0, a1, a2);
            m.AppendTriangle(b0, b1, b2);

            var tp = new TerrainProfile(m) { Path = new[] { new Vector2d(0.5, 1.0), new Vector2d(2.5, 1.0) } };
            Assert.True(tp.Compute());
            Assert.Single(tp.Gaps);
            Assert.Equal(2.0, tp.Gaps[0].StartStation - 0.0 + 0.5, 12);
        }

        [Fact]
        public void InteriorPointInNonPlanarTriangle_ShuffledVertexOrder_BitIdentical_KillsM10()
        {
            // Single skewed triangle with irrational/non-dyadic vertex coordinates so interior height
            // via QuadtreeGeometry2d.Height depends on vertex ordering unless canonicalized.
            Vector3d v0 = new Vector3d(0.1, 0.3, 1.7);
            Vector3d v1 = new Vector3d(3.7, 0.9, 11.3);
            Vector3d v2 = new Vector3d(1.3, 4.1, 5.9);
            var path = new[] { new Vector2d(1.37, 1.73), new Vector2d(2.11, 1.29) };

            var m1 = new DMesh3();
            m1.AppendVertex(v0); m1.AppendVertex(v1); m1.AppendVertex(v2);
            m1.AppendTriangle(0, 1, 2);

            var m2 = new DMesh3();
            m2.AppendVertex(v1); m2.AppendVertex(v2); m2.AppendVertex(v0);
            m2.AppendTriangle(0, 1, 2);

            var m3 = new DMesh3();
            m3.AppendVertex(v2); m3.AppendVertex(v1); m3.AppendVertex(v0); // CW
            m3.AppendTriangle(0, 1, 2);

            var p1 = new TerrainProfile(m1) { Path = path }; Assert.True(p1.Compute());
            var p2 = new TerrainProfile(m2) { Path = path }; Assert.True(p2.Compute());
            var p3 = new TerrainProfile(m3) { Path = path }; Assert.True(p3.Compute());
            AssertProfilesBitIdentical(p1, p2, 1.0);
            AssertProfilesBitIdentical(p1, p3, 1.0);
        }

        [Fact]
        public void PathAlongVerticalWallSeam_AndZeroLengthAtWallFoot_Deterministic_KillsM11AndFinding6()
        {
            // Left shelf x in [0, 5] at z = 2; right shelf x in [5, 10] at z = 9; vertical wall at x = 5, y in [0, 4].
            DMesh3 BuildWall(bool reverseOrder)
            {
                var m = new DMesh3();
                int a0 = m.AppendVertex(new Vector3d(0, 0, 2));
                int a1 = m.AppendVertex(new Vector3d(0, 4, 2));
                int l0 = m.AppendVertex(new Vector3d(5, 0, 2));
                int l1 = m.AppendVertex(new Vector3d(5, 4, 2));
                int h0 = m.AppendVertex(new Vector3d(5, 0, 9));
                int h1 = m.AppendVertex(new Vector3d(5, 4, 9));
                int b0 = m.AppendVertex(new Vector3d(10, 0, 9));
                int b1 = m.AppendVertex(new Vector3d(10, 4, 9));
                if (!reverseOrder) {
                    m.AppendTriangle(a0, l0, l1); m.AppendTriangle(a0, l1, a1);
                    m.AppendTriangle(l0, h0, h1); m.AppendTriangle(l0, h1, l1);
                    m.AppendTriangle(h0, b0, b1); m.AppendTriangle(h0, b1, h1);
                } else {
                    m.AppendTriangle(h0, b1, h1); m.AppendTriangle(h0, b0, b1);
                    m.AppendTriangle(l0, h1, l1); m.AppendTriangle(l0, h0, h1);
                    m.AppendTriangle(a0, l1, a1); m.AppendTriangle(a0, l0, l1);
                }
                return m;
            }

            // Walking directly ALONG vertical wall seam x = 5: must deterministically pick top-of-wall height (9.0) regardless of triangle order.
            var seamPath = new[] { new Vector2d(5.0, 0.5), new Vector2d(5.0, 3.5) };
            var pFwd = new TerrainProfile(BuildWall(false)) { Path = seamPath };
            var pRev = new TerrainProfile(BuildWall(true)) { Path = seamPath };
            Assert.True(pFwd.Compute());
            Assert.True(pRev.Compute());
            AssertProfilesBitIdentical(pFwd, pRev, 1.0);
            Assert.All(pFwd.Samples, s => Assert.Equal(9.0, s.Point.z));

            // Arriving at foot of vertical wall from low shelf followed by a zero-length segment must NOT inject a spurious upper-shelf jump!
            var footPath = new[] { new Vector2d(0.0, 1.5), new Vector2d(5.0, 1.5), new Vector2d(5.0, 1.5) };
            var pFoot = new TerrainProfile(BuildWall(false)) { Path = footPath };
            Assert.True(pFoot.Compute());
            Assert.All(pFoot.Samples, s => Assert.Equal(2.0, s.Point.z));
        }

        [Fact]
        public void ExtremePowerOfTwoScaling_SimilarityAll2D_MidRunCancel_Reuse_AndSerialParallel()
        {
            DMesh3 baseMesh = GridMesh(7, 7, 1.0, (i, j) => 0.4 * i + 0.6 * j + Math.Sin(i * 0.7));
            var basePath = new[] { new Vector2d(0.25, 0.75), new Vector2d(3.0, 3.0), new Vector2d(5.75, 4.5) };
            var tpBase = new TerrainProfile(baseMesh) { Path = basePath };
            Assert.True(tpBase.Compute());

            // Extreme 2^-500 and 2^+500 scaling must be bit-identical (Finding 2).
            foreach (int exp in new[] { -500, 500 }) {
                double s = Math.Pow(2.0, exp);
                double inv = Math.Pow(2.0, -exp);
                var scaled = new DMesh3(baseMesh);
                foreach (int vid in scaled.VertexIndices())
                    scaled.SetVertex(vid, scaled.GetVertex(vid) * s);
                var tpScaled = new TerrainProfile(scaled) { Path = basePath.Select(p => p * s).ToArray() };
                Assert.True(tpScaled.Compute());
                AssertProfilesBitIdentical(tpBase, tpScaled, inv);
            }

            // Similarity.All2D()
            foreach (Similarity sim in Similarity.All2D()) {
                var tm = new DMesh3(baseMesh);
                foreach (int vid in tm.VertexIndices())
                    tm.SetVertex(vid, sim.Apply(tm.GetVertex(vid)));
                var tPath = basePath.Select(p => sim.Apply2d(p)).ToArray();
                var tpSim = new TerrainProfile(tm) { Path = tPath };
                Assert.True(tpSim.Compute(), $"Failed on {sim.Name}: {tpSim.Status}");
                Assert.Equal(tpBase.Gaps.Count, tpSim.Gaps.Count);
                if (sim.IsExact) {
                    AssertProfilesBitIdentical(tpBase, tpSim, 1.0 / sim.Scale);
                } else {
                    double tol = 1e4 * sim.Resolution(10.0);
                    Assert.Equal(tpBase.TotalLength, tpSim.TotalLength / sim.Scale, 6);
                    Assert.True(Math.Abs(tpSim.Samples[0].Point.z - sim.Apply(tpBase.Samples[0].Point).z) <= tol * sim.Scale);
                }
            }

            // Mid-run stateful cancellation (race-free inside HasPlanOverlap) + CancelF = null + cross-mesh reuse + serial/parallel
            DMesh3 medium = GridMesh(35, 35, 1.0, (i, j) => i + 0.5 * j);
            int polls = 0;
            var tpCancel = new TerrainProfile(medium) {
                Path = new[] { new Vector2d(0.5, 0.5), new Vector2d(30.5, 30.5) },
                CancelF = () => ++polls > 2
            };
            Assert.False(tpCancel.Compute());
            Assert.Equal(TerrainProfileStatus.Cancelled, tpCancel.Status);
            Assert.Empty(tpCancel.Samples);

            bool prevSerial = gParallel.SerialOnThisThread;
            try {
                gParallel.SerialOnThisThread = true;
                var tpSer = new TerrainProfile(medium) { Path = new[] { new Vector2d(0.5, 0.5), new Vector2d(30.5, 30.5) }, CancelF = null };
                Assert.True(tpSer.Compute());
                gParallel.SerialOnThisThread = false;
                var tpPar = new TerrainProfile(medium) { Path = new[] { new Vector2d(0.5, 0.5), new Vector2d(30.5, 30.5) }, CancelF = null };
                Assert.True(tpPar.Compute());
                AssertProfilesBitIdentical(tpSer, tpPar, 1.0);
            } finally {
                gParallel.SerialOnThisThread = prevSerial;
            }
        }

        static void AssertProfilesBitIdentical(TerrainProfile a, TerrainProfile b, double invScale)
        {
            Assert.Equal(BitConverter.DoubleToInt64Bits(a.TotalLength), BitConverter.DoubleToInt64Bits(b.TotalLength * invScale));
            Assert.Equal(a.Samples.Count, b.Samples.Count);
            for (int i = 0; i < a.Samples.Count; ++i) {
                Assert.Equal(BitConverter.DoubleToInt64Bits(a.Samples[i].Station),
                    BitConverter.DoubleToInt64Bits(b.Samples[i].Station * invScale));
                Vector3d pa = a.Samples[i].Point;
                Vector3d pb = b.Samples[i].Point * invScale;
                Assert.Equal(BitConverter.DoubleToInt64Bits(pa.x), BitConverter.DoubleToInt64Bits(pb.x));
                Assert.Equal(BitConverter.DoubleToInt64Bits(pa.y), BitConverter.DoubleToInt64Bits(pb.y));
                Assert.Equal(BitConverter.DoubleToInt64Bits(pa.z), BitConverter.DoubleToInt64Bits(pb.z));
            }
            Assert.Equal(a.Gaps.Count, b.Gaps.Count);
            for (int i = 0; i < a.Gaps.Count; ++i) {
                Assert.Equal(BitConverter.DoubleToInt64Bits(a.Gaps[i].StartStation),
                    BitConverter.DoubleToInt64Bits(b.Gaps[i].StartStation * invScale));
                Assert.Equal(BitConverter.DoubleToInt64Bits(a.Gaps[i].EndStation),
                    BitConverter.DoubleToInt64Bits(b.Gaps[i].EndStation * invScale));
            }
        }

        [Fact]
        public void PathAlongAnEdgeWithATJunction_FollowsTheHigherSide()
        {
            // one triangle above the path with the edge (0, 0)-(4, 0), two below it that meet at (2, 0) and lie lower there
            var m = new DMesh3();
            foreach (var v in new[] { new Vector3d(0, 0, 0), new Vector3d(4, 0, 4), new Vector3d(2, 3, 1), new Vector3d(2, 0, 1), new Vector3d(2, -3, 0) }) m.AppendVertex(v);
            m.AppendTriangle(0, 1, 2); m.AppendTriangle(0, 4, 3); m.AppendTriangle(3, 4, 1);
            var p = new TerrainProfile(m) { Path = new[] { new Vector2d(0, 0), new Vector2d(4, 0) } };
            Assert.True(p.Compute(), p.Message);
            Assert.Equal(new[] { new Vector3d(0, 0, 0), new Vector3d(2, 0, 2), new Vector3d(4, 0, 4) }, p.Samples.Select(x => x.Point));
        }

        [Fact]
        public void FurtherPaths_OnOneInstance_SeeEveryChangeOfTheTerrain()
        {
            var m = new DMesh3();
            foreach (var v in new[] { new Vector3d(0, 0, 1), new Vector3d(4, 0, 2), new Vector3d(4, 4, 3), new Vector3d(0, 4, 5) }) m.AppendVertex(v);
            m.AppendTriangle(0, 1, 2); m.AppendTriangle(0, 2, 3);
            var kept = new TerrainProfile(m);
            var paths = new[] { new[] { new Vector2d(-1, 1), new Vector2d(5, 2) }, new[] { new Vector2d(1, -1), new Vector2d(2, 5) } };
            void Check(TerrainUpAxis up)
            {
                foreach (Vector2d[] path in paths) {
                    kept.Path = path; kept.UpAxis = up;
                    var fresh = new TerrainProfile(kept.Terrain) { Path = path, UpAxis = up };
                    Assert.Equal(fresh.Compute(), kept.Compute());
                    Assert.Equal(fresh.Status, kept.Status);
                    Assert.Equal(fresh.Samples, kept.Samples);
                    Assert.Equal(fresh.Gaps, kept.Gaps);
                }
            }
            Check(TerrainUpAxis.Z);
            Check(TerrainUpAxis.Y);
            Check(TerrainUpAxis.Z);
            m.SetVertex(2, new Vector3d(4, 4, 9));
            Check(TerrainUpAxis.Z);
            m.SetVertex(1, new Vector3d(1, 3, 2));       // folded over: not a height field
            Check(TerrainUpAxis.Z);
            Assert.Equal(TerrainProfileStatus.NotHeightField, kept.Status);
            m.SetVertex(1, new Vector3d(4, 0, 2));
            Check(TerrainUpAxis.Z);
            Assert.NotEmpty(kept.Samples);
            m.RemoveTriangle(1);
            Check(TerrainUpAxis.Z);
            // another terrain with the same time stamp
            DMesh3 Triangle(double z)
            {
                var t = new DMesh3();
                t.AppendTriangle(t.AppendVertex(new Vector3d(0, 0, z)), t.AppendVertex(new Vector3d(4, 0, 2)), t.AppendVertex(new Vector3d(0, 4, 3)));
                return t;
            }
            DMesh3 low = Triangle(1), high = Triangle(7);
            Assert.Equal(low.ShapeTimestamp, high.ShapeTimestamp);
            kept.Terrain = low;
            Check(TerrainUpAxis.Z);
            kept.Terrain = high;
            Check(TerrainUpAxis.Z);
        }
    }
}
