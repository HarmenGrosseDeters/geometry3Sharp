using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// 2.5D dual contouring of terrain (eg open-pit mines): one vertex per quadtree cell, placed by a QEF of
    /// the input planes, so break lines stay sharp; flat regions merge into large cells.
    /// </summary>
    public class TerrainDualContouringTests
    {
        // regular grid over [x0,x1] x [y0,y1] with n x n vertices, z = h(x,y)
        static DMesh3 Heightfield(Func<double, double, double> h, double x0, double y0, double x1, double y1, int n)
        {
            DMesh3 mesh = new DMesh3();
            int[,] vid = new int[n, n];
            for (int j = 0; j < n; ++j)
                for (int i = 0; i < n; ++i) {
                    double x = x0 + (x1 - x0) * i / (n - 1), y = y0 + (y1 - y0) * j / (n - 1);
                    vid[i, j] = mesh.AppendVertex(new Vector3d(x, y, h(x, y)));
                }
            for (int j = 0; j + 1 < n; ++j)
                for (int i = 0; i + 1 < n; ++i) {
                    mesh.AppendTriangle(vid[i, j], vid[i + 1, j], vid[i + 1, j + 1]);
                    mesh.AppendTriangle(vid[i, j], vid[i + 1, j + 1], vid[i, j + 1]);
                }
            return mesh;
        }

        // a jittered point cloud (3 m spacing, the cloud of a LiDAR ground scan) over rolling hills with benches: 15 m steps whose faces are 4 m wide (75 degrees)
        static List<Vector3d> BenchedCloud(int seed, double w, double spacing)
        {
            var rnd = new Random(seed);
            var pts = new List<Vector3d>();
            for (double x = -w / 2; x <= w / 2; x += spacing)
                for (double y = -w / 2; y <= w / 2; y += spacing) {
                    double px = x + (rnd.NextDouble() - 0.5) * spacing * 0.9, py = y + (rnd.NextDouble() - 0.5) * spacing * 0.9;
                    double z = 8 * Math.Sin(px / 90) * Math.Cos(py / 130) + 3 * Math.Sin(px / 17 + py / 23);
                    double r = Math.Sqrt((px - 60) * (px - 60) + (py + 40) * (py + 40)), b = Math.Floor(r / 40), f = r / 40 - b;
                    z -= 15 * b + (f > 0.9 ? 15 * (f - 0.9) / 0.1 : 0);
                    pts.Add(new Vector3d(px, py, z));
                }
            return pts;
        }

        // #2974: the last step dropped the smaller triangle of each overlapping pair and left its area uncovered (hole in the footprint, not reported)
        [Fact]
        public void BenchedPointCloud_LeavesNoHolesInTheFootprint()
        {
            double w = 500, sp = 3;
            var pts = BenchedCloud(4, w, sp);
            var t = new TerrainDualContouring(pts) { Tolerance = 0.05, GridResolution = 256 };
            Assert.True(t.Compute());
            var tree = new DMeshAABBTree3(t.Result, true);
            int miss = 0, total = 0;
            for (double x = -w / 2 + 1.5 * sp; x <= w / 2 - 1.5 * sp; x += 2)
                for (double y = -w / 2 + 1.5 * sp; y <= w / 2 - 1.5 * sp; y += 2) {
                    ++total;
                    if (tree.FindNearestHitTriangle(new Ray3d(new Vector3d(x, y, 1e4), new Vector3d(0, 0, -1))) == DMesh3.InvalidID) ++miss;
                }
            Assert.Equal(0, miss);
            Assert.Equal(0, t.RemovedTriangles);
            Assert.True(t.SmoothedLeaves > 0);                     // the folds were found and the cells smoothed, not dropped
            Assert.Empty(TerrainVolumeDifference.XYOverlapPairs(t.Result));
        }

        // flat noisy clouds with 10 % missing returns: folds that need a second round of smoothing (spacing 2 m) and a smoothed vertex that stays in its cell (spacing 3 m)
        [Theory]
        [InlineData(2.0)]
        [InlineData(3.0)]
        public void NoisyPointCloud_FoldsAreSmoothedNotDropped(double sp)
        {
            var rnd = new Random(2 * 7);
            var pts = new List<Vector3d>();
            for (double x = -150; x <= 150; x += sp)
                for (double y = -150; y <= 150; y += sp) {
                    double px = x + (rnd.NextDouble() - 0.5) * sp * 0.9, py = y + (rnd.NextDouble() - 0.5) * sp * 0.9;
                    if (rnd.NextDouble() < 0.1) continue;
                    pts.Add(new Vector3d(px, py, 8 * Math.Sin(px / 90) * Math.Cos(py / 130) + 3 * Math.Sin(px / 17 + py / 23) + 0.15 * (rnd.NextDouble() - 0.5)));
                }
            var t = new TerrainDualContouring(pts) { Tolerance = 0.05, GridResolution = 200 };
            Assert.True(t.Compute());
            Assert.True(t.SmoothedLeaves > 0);
            Assert.Equal(0, t.RemovedTriangles);
            Assert.Empty(TerrainVolumeDifference.XYOverlapPairs(t.Result));
        }

        static TerrainDualContouring CloudWithVoid(double spacing, double voidSide)
        {
            var rnd = new Random(3);
            var pts = new List<Vector3d>();
            for (double x = -100; x <= 100; x += spacing)
                for (double y = -100; y <= 100; y += spacing) {
                    double px = x + (rnd.NextDouble() - 0.5) * spacing * 0.9, py = y + (rnd.NextDouble() - 0.5) * spacing * 0.9;
                    if (Math.Abs(px) < voidSide / 2 && Math.Abs(py) < voidSide / 2) continue;
                    pts.Add(new Vector3d(px, py, 3 * Math.Sin(px / 30) + 2 * Math.Cos(py / 25)));
                }
            var t = new TerrainDualContouring(pts) { Tolerance = 0.05, GridResolution = 200 };
            Assert.True(t.Compute());
            return t;
        }

        // #2974: an interior void of the cloud is reported (the guide's rule: voids up to about 8 spacings are bridged by the fit, wider ones leave a gap in the middle)
        [Theory]
        [InlineData(1.0, 8.0, false)]
        [InlineData(1.0, 25.0, true)]
        [InlineData(2.0, 16.0, false)]
        [InlineData(2.0, 32.0, true)]
        public void InteriorVoid_IsReportedOrBridgedByTheRule(double spacing, double side, bool reported)
        {
            TerrainDualContouring t = CloudWithVoid(spacing, side);
            if (!reported) {
                Assert.Equal(0, t.GapCells);
                Assert.Empty(t.Gaps);
                return;
            }
            Assert.True(t.GapCells > 0);
            Assert.True(t.GapArea > 0 && t.GapArea < side * side);
            double cell = Math.Sqrt(t.GapArea / t.GapCells);
            Assert.InRange(cell, 0.9, 1.1);                          // the finest cell: 200 / GridResolution
            Assert.True(t.Gaps[0].Width * t.Gaps[0].Height >= t.GapArea);
            AxisAlignedBox2d g = t.Gaps[0];
            Assert.True(g.Center.Distance(Vector2d.Zero) < 3 * spacing);        // the void's middle
            Assert.True(g.Width < side && g.Height < side && g.Width > 0.5 * side);
            // no triangle over the middle of the gap
            var tree = new DMeshAABBTree3(t.Result, true);
            Assert.Equal(DMesh3.InvalidID, tree.FindNearestHitTriangle(new Ray3d(new Vector3d(g.Center.x, g.Center.y, 1e4), new Vector3d(0, 0, -1))));
            // the reported boxes lie inside the cloud's bounds (a gap is interior) and the report is reset by a second Compute()
            Assert.True(g.Min.x > -100 && g.Max.x < 100 && g.Min.y > -100 && g.Max.y < 100);
            int cells = t.GapCells, boxes = t.Gaps.Count;
            double area = t.GapArea;
            Assert.True(t.Compute());
            Assert.Equal(cells, t.GapCells);
            Assert.Equal(boxes, t.Gaps.Count);
            Assert.Equal(area, t.GapArea);
        }

        // a round cloud with two voids of different size: the outside (corners, edge) is no gap, the largest gap is first
        [Fact]
        public void RoundCloudWithTwoVoids_ReportsOnlyTheVoids_LargestFirst()
        {
            var rnd = new Random(5);
            var pts = new List<Vector3d>();
            for (double x = -100; x <= 100; x += 1)
                for (double y = -100; y <= 100; y += 1) {
                    double px = x + (rnd.NextDouble() - 0.5) * 0.9, py = y + (rnd.NextDouble() - 0.5) * 0.9;
                    if (px * px + py * py > 95 * 95) continue;
                    if (Math.Abs(px + 40) < 6 && Math.Abs(py + 30) < 6) continue;      // 12 m void
                    if (Math.Abs(px - 30) < 11 && Math.Abs(py - 35) < 11) continue;    // 22 m void
                    pts.Add(new Vector3d(px, py, 3 * Math.Sin(px / 30) + 2 * Math.Cos(py / 25)));
                }
            var t = new TerrainDualContouring(pts) { Tolerance = 0.05, GridResolution = 100 };       // cells of 2 m
            Assert.True(t.Compute());
            Assert.InRange(Math.Sqrt(t.GapArea / t.GapCells), 1.8, 2.2);                             // GapArea = cells x cell^2
            Assert.True(t.Gaps.Count >= 2);
            Assert.True(t.Gaps[0].Center.Distance(new Vector2d(30, 35)) < 3);              // the 22 m void first (found last in scan order)
            for (int k = 1; k < t.Gaps.Count; ++k) {                                       // the 12 m void leaves a few small pieces in its middle
                Assert.True(t.Gaps[k].Center.Distance(new Vector2d(-40, -30)) < 6);
                Assert.True(t.Gaps[k].Width * t.Gaps[k].Height <= t.Gaps[k - 1].Width * t.Gaps[k - 1].Height);
            }
            Assert.True(t.Gaps[0].Width * t.Gaps[0].Height > 10 * t.Gaps[1].Width * t.Gaps[1].Height / 2);
            Assert.True(t.GapCells < 700);                           // the corners outside the disc (about 5000 cells) are not gaps
        }

        // a no-data notch cut into an edge of the cloud (data on both sides and below it) is outside, not an interior gap: it is reached only through the
        // border seeds of its own side
        [Theory]
        [InlineData(0)]
        [InlineData(1)]
        [InlineData(2)]
        [InlineData(3)]
        public void NotchAtAnEdge_IsNoGap(int side)
        {
            var rnd = new Random(11);
            var pts = new List<Vector3d>();
            for (double x = -100; x <= 100; x += 1)
                for (double y = -100; y <= 100; y += 1) {
                    double px = x + (rnd.NextDouble() - 0.5) * 0.9, py = y + (rnd.NextDouble() - 0.5) * 0.9;
                    double u = (side == 0 || side == 1) ? px : py, v = (side == 0) ? py : (side == 1) ? -py : (side == 2) ? px : -px;
                    if (Math.Abs(u) < 30 && v > 50) continue;
                    pts.Add(new Vector3d(px, py, 3 * Math.Sin(px / 30) + 2 * Math.Cos(py / 25)));
                }
            var t = new TerrainDualContouring(pts) { Tolerance = 0.05, GridResolution = 200 };
            Assert.True(t.Compute());
            Assert.Equal(0, t.GapCells);
            Assert.Empty(t.Gaps);
        }

        // two separated voids: GapCells is the sum over the gaps (not the last one)
        [Fact]
        public void TwoVoids_GapCellsIsTheSum()
        {
            var rnd = new Random(6);
            var pts = new List<Vector3d>();
            for (double x = -100; x <= 100; x += 1)
                for (double y = -100; y <= 100; y += 1) {
                    double px = x + (rnd.NextDouble() - 0.5) * 0.9, py = y + (rnd.NextDouble() - 0.5) * 0.9;
                    if (Math.Abs(px + 50) < 13 && Math.Abs(py) < 13) continue;
                    if (Math.Abs(px - 50) < 13 && Math.Abs(py) < 13) continue;
                    pts.Add(new Vector3d(px, py, 3 * Math.Sin(px / 30) + 2 * Math.Cos(py / 25)));
                }
            var t = new TerrainDualContouring(pts) { Tolerance = 0.05, GridResolution = 200 };
            Assert.True(t.Compute());
            Assert.Equal(2, t.Gaps.Count);
            double cell = Math.Sqrt(t.GapArea / t.GapCells);
            double boxCells = t.Gaps[0].Width * t.Gaps[0].Height / (cell * cell);
            Assert.True(t.GapCells > 1.5 * 0.8 * boxCells);
        }

        // the report in the 2^k frames: the same cells, boxes (mapped back) and area (scaled by s^2)
        [Fact]
        public void GapReport_Pow2Frames_Identical()
        {
            var pts = new List<Vector3d>();
            var rnd = new Random(3);
            for (double x = -100; x <= 100; x += 1)
                for (double y = -100; y <= 100; y += 1) {
                    double px = x + (rnd.NextDouble() - 0.5) * 0.9, py = y + (rnd.NextDouble() - 0.5) * 0.9;
                    if (Math.Abs(px) < 12.5 && Math.Abs(py) < 12.5) continue;
                    pts.Add(new Vector3d(px, py, 3 * Math.Sin(px / 30) + 2 * Math.Cos(py / 25)));
                }
            var a = new TerrainDualContouring(pts) { Tolerance = 0.05, GridResolution = 200 };
            Assert.True(a.Compute());
            Assert.True(a.GapCells > 0);
            foreach (Similarity sim in Similarity.All()) {
                if (!sim.IsExact) continue;
                var moved = new List<Vector3d>();
                foreach (Vector3d p in pts) moved.Add(sim.Apply(p));
                var b = new TerrainDualContouring(moved) { Tolerance = 0.05 * sim.Scale, GridResolution = 200 };
                Assert.True(b.Compute(), sim.Name);
                Assert.Equal(a.GapCells, b.GapCells);
                Assert.Equal(a.Gaps.Count, b.Gaps.Count);
                Assert.Equal(a.GapArea * sim.Scale * sim.Scale, b.GapArea);
            }
        }

        // no void: nothing reported (the outer boundary of a cloud is not a gap)
        [Fact]
        public void CompleteCloud_ReportsNoGap()
        {
            TerrainDualContouring t = CloudWithVoid(2.0, 0.0);
            Assert.Equal(0, t.GapCells);
            Assert.Equal(0.0, t.GapArea);
            Assert.Empty(t.Gaps);
        }

        // the fold smoothing depends on the cloud only through the grid: the 2^k frames give the same mesh bit for bit, mapped back
        [Fact]
        public void BenchedPointCloud_Pow2Frames_BitIdentical()
        {
            var pts = BenchedCloud(4, 200, 3);
            var t0 = new TerrainDualContouring(pts) { Tolerance = 0.05, GridResolution = 128 };
            Assert.True(t0.Compute());
            foreach (Similarity sim in Similarity.All()) {
                if (!sim.IsExact) continue;
                var moved = new List<Vector3d>();
                foreach (Vector3d p in pts) moved.Add(sim.Apply(p));
                var t = new TerrainDualContouring(moved) { Tolerance = 0.05 * sim.Scale, GridResolution = 128 };
                Assert.True(t.Compute(), sim.Name);
                Assert.True(t0.SmoothedLeaves > 0);
                Assert.Equal(t0.SmoothedLeaves, t.SmoothedLeaves);
                Assert.Equal(t0.RemovedTriangles, t.RemovedTriangles);
                Assert.Equal("", Invariance.Difference(t0.Result, Invariance.MappedBack(t.Result, sim)));
            }
        }

        static List<Vector3d> NoisyCloud(double sp)
        {
            var rnd = new Random(2 * 7);
            var pts = new List<Vector3d>();
            for (double x = -150; x <= 150; x += sp)
                for (double y = -150; y <= 150; y += sp) {
                    double px = x + (rnd.NextDouble() - 0.5) * sp * 0.9, py = y + (rnd.NextDouble() - 0.5) * sp * 0.9;
                    if (rnd.NextDouble() < 0.1) continue;
                    pts.Add(new Vector3d(px, py, 8 * Math.Sin(px / 90) * Math.Cos(py / 130) + 3 * Math.Sin(px / 17 + py / 23) + 0.15 * (rnd.NextDouble() - 0.5)));
                }
            return pts;
        }

        // reuse (the smoothing keeps state) and repeated runs (vertices are filled by a parallel loop): the same mesh each time
        [Fact]
        public void FoldSmoothing_ReuseAndRepeatedRuns_Identical()
        {
            var pts = NoisyCloud(3.0);
            var t = new TerrainDualContouring(pts) { Tolerance = 0.05, GridResolution = 200 };
            Assert.True(t.Compute());
            Assert.True(t.SmoothedLeaves > 0);
            DMesh3 first = new DMesh3(t.Result);
            int smoothed = t.SmoothedLeaves;
            for (int k = 0; k < 3; ++k) {
                Assert.True(t.Compute());
                Assert.Equal(smoothed, t.SmoothedLeaves);
                Assert.Equal("", Invariance.Difference(first, t.Result));
                var fresh = new TerrainDualContouring(pts) { Tolerance = 0.05, GridResolution = 200 };
                Assert.True(fresh.Compute());
                Assert.Equal("", Invariance.Difference(first, fresh.Result));
            }
        }

        // serial (as given, backwards, two permutations) equals parallel on a cloud with folds
        [Fact]
        public void FoldSmoothing_SerialAndPermutedOrder_EqualParallel()
        {
            var pts = NoisyCloud(3.0);
            var par = new TerrainDualContouring(pts) { Tolerance = 0.05, GridResolution = 200 };
            Assert.True(par.Compute());
            Assert.True(par.SmoothedLeaves > 0);
            foreach (int order in new[] { 0, -1, 7, 12345 }) {
                gParallel.SerialOnThisThread = true; gParallel.SerialOrderOnThisThread = order;
                try {
                    var ser = new TerrainDualContouring(pts) { Tolerance = 0.05, GridResolution = 200 };
                    Assert.True(ser.Compute());
                    Assert.Equal(par.SmoothedLeaves, ser.SmoothedLeaves);
                    Assert.Equal("", Invariance.Difference(par.Result, ser.Result));
                } finally { gParallel.SerialOnThisThread = false; gParallel.SerialOrderOnThisThread = 0; }
            }
        }

        // a smoothed vertex is the mean of its cell's samples, so it lies inside its cell (a shifted vertex would not)
        [Fact]
        public void SmoothedVertices_StayInsideTheirCell()
        {
            var t = new TerrainDualContouring(NoisyCloud(3.0)) { Tolerance = 0.05, GridResolution = 200 };
            Assert.True(t.Compute());
            Assert.True(t.SmoothedLeaves > 0);
            Assert.True(t.SmoothedVerticesInsideCells());
        }

        static DMesh3 Soup(DMesh3 m)
        {
            DMesh3 soup = new DMesh3();
            foreach (int tid in m.TriangleIndices()) {
                Index3i t = m.GetTriangle(tid);
                soup.AppendTriangle(soup.AppendVertex(m.GetVertex(t.a)), soup.AppendVertex(m.GetVertex(t.b)), soup.AppendVertex(m.GetVertex(t.c)));
            }
            return soup;
        }

        // open pit: flat bottom (rectangle 2a x 2b), benches of slope + berm, flat ground; rotated about z
        static double Pit(double x, double y, double angleDeg = 17)
        {
            double c = Math.Cos(angleDeg * MathUtil.Deg2Rad), s = Math.Sin(angleDeg * MathUtil.Deg2Rad);
            double u = c * x + s * y, v = -s * x + c * y;
            double r = Math.Max(Math.Abs(u) - 30, Math.Abs(v) - 15);    // distance out of the bottom rectangle
            double z = -40;
            const double slope = 8, berm = 6, height = 10;             // bench: 8 m wide face rising 10 m, 6 m berm
            for (int bench = 0; bench < 4; ++bench) {
                if (r <= 0) return z;
                double face = Math.Min(r, slope);
                z += height * face / slope;
                r -= slope;
                if (r <= 0) return z;
                r -= berm;
            }
            return z;
        }

        // height of a mesh at (x,y) by a vertical ray, NaN if missed
        static double HeightAt(DMeshAABBTree3 spatial, double x, double y)
        {
            AxisAlignedBox3d b = spatial.Mesh.CachedBounds;
            Ray3d ray = new Ray3d(new Vector3d(x, y, b.Max.z + 1), -Vector3d.AxisZ);
            int tid = spatial.FindNearestHitTriangle(ray);
            if (tid < 0) return double.NaN;
            IntrRay3Triangle3 intr = MeshQueries.TriangleIntersection(spatial.Mesh, tid, ray);
            return intr.Find() ? ray.PointAt(intr.RayParameter).z : double.NaN;
        }

        static void AssertCleanTerrain(DMesh3 m)
        {
            Assert.True(m.CheckValidity(false, FailMode.ReturnOnly));
            Assert.Empty(MeshIterators.BowtieVertices(m));
            Assert.DoesNotContain(m.VertexIndices(), v => m.GetVtxEdgeCount(v) == 0);    // no unused vertices
            foreach (int tid in m.TriangleIndices())
                Assert.True(m.GetTriNormal(tid).z > 0, $"triangle {tid} faces down");
            var comps = new MeshConnectedComponents(m);
            comps.FindConnectedT();
            Assert.Equal(1, comps.Count);
        }

        static double MinDistanceXY(DMesh3 m, Vector2d p)
        {
            return m.VertexIndices().Min(v => m.GetVertex(v).xy.Distance(p));
        }


        [Fact]
        public void TiltedPlane_FewTriangles_ExactHeights_CornersKept()
        {
            Func<double, double, double> h = (x, y) => 0.3 * x - 0.2 * y + 5;
            DMesh3 input = Heightfield(h, 0, 0, 100, 60, 121);
            var tdc = new TerrainDualContouring(input) { GridResolution = 64 };
            Assert.True(tdc.Compute());
            DMesh3 result = tdc.Result;

            AssertCleanTerrain(result);
            // the boundary ring stays at the finest resolution (to keep the outline), the inside merges
            var uniform = new TerrainDualContouring(input) { GridResolution = 64, Adaptive = false };
            Assert.True(uniform.Compute());
            Assert.True(result.TriangleCount < 0.25 * uniform.Result.TriangleCount, $"{result.TriangleCount} vs {uniform.Result.TriangleCount} triangles");
            foreach (int vid in result.VertexIndices()) {
                Vector3d v = result.GetVertex(vid);
                Assert.True(Math.Abs(v.z - h(v.x, v.y)) < 1e-6, $"vertex {v} off the plane");
            }
            foreach (Vector2d c in new[] { new Vector2d(0, 0), new Vector2d(100, 0), new Vector2d(100, 60), new Vector2d(0, 60) })
                Assert.True(MinDistanceXY(result, c) < 1e-6, $"corner {c} lost");
            var loops = new MeshBoundaryLoops(result);
            Assert.Single(loops.Loops);
        }

        [Fact]
        public void OpenPit_BreakLinesStaySharp()
        {
            DMesh3 input = Heightfield((x, y) => Pit(x, y), -100, -100, 100, 100, 401);
            var inputSpatial = new DMeshAABBTree3(input, true);

            Func<bool, (double rms, double max, int tris)> run = (useQEF) => {
                var tdc = new TerrainDualContouring(input) { GridResolution = 100, UseQEF = useQEF };
                Assert.True(tdc.Compute());
                DMesh3 result = tdc.Result;
                AssertCleanTerrain(result);
                var spatial = new DMeshAABBTree3(result, true);
                var rnd = new Random(3);
                double sum = 0, max = 0; int n = 0;
                for (int i = 0; i < 20000; ++i) {
                    double x = rnd.NextDouble() * 190 - 95, y = rnd.NextDouble() * 190 - 95;
                    double d = Math.Abs(HeightAt(spatial, x, y) - HeightAt(inputSpatial, x, y));
                    Assert.False(double.IsNaN(d));
                    sum += d * d; max = Math.Max(max, d); n++;
                }
                return (Math.Sqrt(sum / n), max, result.TriangleCount);
            };
            var dc = run(true);
            var plain = run(false);
            // cell size 2 m: averaged vertices round the 10 m benches off, QEF vertices sit on the break lines
            Assert.True(dc.rms < 0.3 * plain.rms, $"rms {dc.rms:F3} vs {plain.rms:F3} without QEF");
            Assert.True(dc.max < 0.5, $"max error {dc.max:F3} m");
            Assert.True(dc.tris < 0.05 * input.TriangleCount, $"{dc.tris} triangles");
        }

        [Fact]
        public void MessyInput_StillCleanTerrain()
        {
            DMesh3 grid = Heightfield((x, y) => Pit(x, y), -100, -100, 100, 100, 201);
            // a hole of about 6 m
            foreach (int tid in grid.TriangleIndices().ToArray())
                if (grid.GetTriCentroid(tid).xy.Distance(new Vector2d(60, 60)) < 3)
                    grid.RemoveTriangle(tid, true, false);
            DMesh3 input = Soup(grid);
            var rnd = new Random(5);
            foreach (int tid in input.TriangleIndices().ToArray()) {
                if (rnd.NextDouble() < 0.2)
                    input.ReverseTriOrientation(tid);
                if (rnd.NextDouble() < 0.1) {      // overlapping duplicate slightly above
                    Index3i t = input.GetTriangle(tid);
                    Vector3d up = 1e-4 * Vector3d.AxisZ;
                    input.AppendTriangle(input.AppendVertex(input.GetVertex(t.a) + up), input.AppendVertex(input.GetVertex(t.b) + up), input.AppendVertex(input.GetVertex(t.c) + up));
                }
            }

            var tdc = new TerrainDualContouring(input) { GridResolution = 100 };
            Assert.True(tdc.Compute());
            DMesh3 result = tdc.Result;
            AssertCleanTerrain(result);
            var loops = new MeshBoundaryLoops(result);
            Assert.Equal(2, loops.Loops.Count);    // outer ring and the hole
        }

        [Fact]
        public void LShapedFootprint_OuterRingAndCornersKept()
        {
            DMesh3 input = Heightfield((x, y) => 0.05 * x + 0.02 * y, 0, 0, 80, 80, 81);
            foreach (int tid in input.TriangleIndices().ToArray()) {
                Vector3d c = input.GetTriCentroid(tid);
                if (c.x > 40 && c.y > 40)
                    input.RemoveTriangle(tid, true, false);
            }
            MeshTransforms.Rotate(input, Vector3d.Zero, Quaterniond.AxisAngleD(Vector3d.AxisZ, 30));
            var inputLoops = new MeshBoundaryLoops(input);
            Assert.Single(inputLoops.Loops);

            var tdc = new TerrainDualContouring(input) { GridResolution = 64 };
            Assert.True(tdc.Compute());
            DMesh3 result = tdc.Result;
            AssertCleanTerrain(result);

            var rot = Quaterniond.AxisAngleD(Vector3d.AxisZ, 30);
            foreach (Vector2d c in new[] { new Vector2d(0, 0), new Vector2d(80, 0), new Vector2d(80, 40), new Vector2d(40, 40), new Vector2d(40, 80), new Vector2d(0, 80) }) {
                Vector2d rc = (rot * new Vector3d(c.x, c.y, 0)).xy;
                Assert.True(MinDistanceXY(result, rc) < 1e-6, $"corner {c} lost");
            }
            // every boundary vertex of the result lies on the input boundary
            var boundary = inputLoops.Loops[0];
            var polygon = new Polygon2d(boundary.Vertices.Select(v => input.GetVertex(v).xy));
            foreach (int vid in result.VertexIndices())
                if (result.IsBoundaryVertex(vid))
                    Assert.True(Math.Sqrt(polygon.DistanceSquared(result.GetVertex(vid).xy)) < 1e-6);
        }

        // ground points of the pit: jittered grid, noise
        [Fact]
        public void IsolatedVertexAtTheOrigin_DoesNotChangeTheGrid()
        {
            Vector3d utm = new Vector3d(632000, 5712000, 100);
            DMesh3 plane = Heightfield((x, y) => 0.1 * x, 0, 0, 100, 100, 21);
            MeshTransforms.Translate(plane, utm);
            var a = new TerrainDualContouring(plane) { GridResolution = 50 };
            Assert.True(a.Compute());
            DMesh3 withOrphan = new DMesh3(plane);
            withOrphan.AppendVertex(Vector3d.Zero);      // eg a broken import
            var b = new TerrainDualContouring(withOrphan) { GridResolution = 50 };
            Assert.True(b.Compute());
            Assert.Equal(a.Result.TriangleCount, b.Result.TriangleCount);
            Assert.Equal(a.FinestCells, b.FinestCells);
            AssertCleanTerrain(b.Result);
            // the plane, not pulled towards the stray vertex at the origin
            foreach (int v in b.Result.VertexIndices()) {
                Vector3d p = b.Result.GetVertex(v) - utm;
                Assert.Equal(0.1 * p.x, p.z, 6);
            }
        }

        [Fact]
        public void InvalidParameters_Fail()
        {
            DMesh3 plane = Heightfield((x, y) => 0.1 * x, 0, 0, 10, 10, 11);
            Assert.False(new TerrainDualContouring(plane) { SamplesPerCell = 0 }.Compute());
            Assert.False(new TerrainDualContouring(plane) { CellSize = 1e-6 }.Compute());      // 1e14 cells
            // larger than the terrain: no cell has four sampled neighbours (the old check, false or some
            // triangles, could not fail: Compute returns whether there are triangles)
            Assert.False(new TerrainDualContouring(plane) { CellSize = 100 }.Compute());
        }

        [Fact]
        public void PointCloud_NonFinitePointsAreSkipped()
        {
            var points = PitPoints(1.0, 0.02, Vector3d.Zero);
            var tdc0 = new TerrainDualContouring(points) { CellSize = 2 };
            Assert.True(tdc0.Compute());
            points.Add(new Vector3d(double.NaN, 5, 5));
            points.Add(new Vector3d(5, double.PositiveInfinity, 5));
            var tdc = new TerrainDualContouring(points) { CellSize = 2 };
            Assert.True(tdc.Compute());
            Assert.Equal(tdc0.Result.TriangleCount, tdc.Result.TriangleCount);
            // the non-finite points must not reach the result
            AssertCleanTerrain(tdc.Result);
            Assert.True(tdc.Result.Vertices().All(v => v.IsFinite));
        }

        [Fact]
        public void PointCloud_SmallPointRadiusOverALargeArea()
        {
            // 65 km across with PointRadius = 1 m: 4e9 bins of the point radius overflowed (OverflowException)
            var points = PitPoints(2.0, 0, Vector3d.Zero);
            points.Add(new Vector3d(65535, 65535, 0));
            var far = new TerrainDualContouring(points) { PointRadius = 1, GridResolution = 64 };
            far.Compute();      // the pit is smaller than a cell: no result, but no exception

            // more bins of the point radius than 4x the points: larger bins, the same samples. Plane z = 0.1 x
            // + 0.05 y sampled every 2 m, PointRadius 0.9 (fitted within up to 4 x 0.9 m)
            var plane = new List<Vector3d>();
            for (int i = 0; i <= 50; ++i)
                for (int j = 0; j <= 50; ++j)
                    plane.Add(new Vector3d(2 * i, 2 * j, 0.1 * 2 * i + 0.05 * 2 * j));
            var tdc = new TerrainDualContouring(plane) { PointRadius = 0.9, CellSize = 4 };
            Assert.True(tdc.Compute());
            // the whole cloud is sampled (up to about a cell at its border)
            AxisAlignedBox3d rb = tdc.Result.CachedBounds;
            Assert.True(rb.Min.x < 5 && rb.Min.y < 5 && rb.Max.x > 95 && rb.Max.y > 95, rb.ToString());
            double areaXY = tdc.Result.TriangleIndices().Sum(tid => Math.Abs(tdc.Result.GetTriNormal(tid).z) * tdc.Result.GetTriArea(tid));
            Assert.True(areaXY > 0.9 * 100 * 100, $"{areaXY} m^2 covered");
            foreach (int vid in tdc.Result.VertexIndices()) {
                Vector3d v = tdc.Result.GetVertex(vid);
                Assert.Equal(0.1 * v.x + 0.05 * v.y, v.z, 6);
            }
        }

        static List<Vector3d> PitPoints(double spacing, double noise, Vector3d offset, int seed = 1)
        {
            var rnd = new Random(seed);
            var pts = new List<Vector3d>();
            for (double x = -100; x <= 100; x += spacing)
                for (double y = -100; y <= 100; y += spacing) {
                    double px = x + (rnd.NextDouble() - 0.5) * spacing, py = y + (rnd.NextDouble() - 0.5) * spacing;
                    pts.Add(offset + new Vector3d(px, py, Pit(px, py) + noise * (rnd.NextDouble() - 0.5)));
                }
            return pts;
        }

        static (double rms, double p99) ErrorToPit(DMesh3 result, Vector3d offset)
        {
            var spatial = new DMeshAABBTree3(result, true);
            var rnd = new Random(3);
            var errs = new List<double>();
            for (int i = 0; i < 20000; ++i) {
                double x = rnd.NextDouble() * 180 - 90, y = rnd.NextDouble() * 180 - 90;
                double z = HeightAt(spatial, offset.x + x, offset.y + y);
                Assert.False(double.IsNaN(z));
                errs.Add(Math.Abs(z - offset.z - Pit(x, y)));
            }
            errs.Sort();
            return (Math.Sqrt(errs.Average(e => e * e)), errs[(int)(0.99 * errs.Count)]);
        }

        [Fact]
        public void PointCloud_OpenPit_BreakLinesStaySharp()
        {
            List<Vector3d> points = PitPoints(0.5, 0.02, Vector3d.Zero);
            Func<bool, (double, double, int)> run = (qef) => {
                var tdc = new TerrainDualContouring(points) { GridResolution = 100, UseQEF = qef };
                Assert.True(tdc.Compute());
                AssertCleanTerrain(tdc.Result);
                var e = ErrorToPit(tdc.Result, Vector3d.Zero);
                return (e.Item1, e.Item2, tdc.Result.TriangleCount);
            };
            var dc = run(true);
            var plain = run(false);
            Assert.True(dc.Item1 < 0.5 * plain.Item1, $"rms {dc.Item1:F3} vs {plain.Item1:F3} without QEF");
            Assert.True(dc.Item2 < 0.5, $"p99 error {dc.Item2:F3} m");
            Assert.True(dc.Item3 < 0.1 * points.Count, $"{dc.Item3} triangles for {points.Count} points");
        }

        [Fact]
        public void PointCloud_UtmCoordinates()
        {
            Vector3d offset = new Vector3d(632000, 5712000, 100);
            var tdc = new TerrainDualContouring(PitPoints(0.5, 0.02, offset)) { GridResolution = 100 };
            Assert.True(tdc.Compute());
            AssertCleanTerrain(tdc.Result);
            double rms = ErrorToPit(tdc.Result, offset).Item1;
            Assert.True(rms < 0.1);
            // the same points at the origin: the same result (rms 0.02 m both)
            var tdc0 = new TerrainDualContouring(PitPoints(0.5, 0.02, Vector3d.Zero)) { GridResolution = 100 };
            Assert.True(tdc0.Compute());
            Assert.Equal(tdc0.Result.TriangleCount, tdc.Result.TriangleCount);
            Assert.True(Math.Abs(rms - ErrorToPit(tdc0.Result, Vector3d.Zero).Item1) < 1e-6);
        }

        [Fact]
        public void PointCloud_GroundFilterThenTerrain()
        {
            // LiDAR survey of the pit with trucks on the floor: filter the ground, then build the terrain
            List<Vector3d> points = PitPoints(0.5, 0.02, Vector3d.Zero, 5);
            var rnd = new Random(9);
            for (int t = 0; t < 4; ++t) {
                double cx = -20 + 12 * t, cy = rnd.NextDouble() * 10 - 5;      // on the pit floor (|u|<30, |v|<15)
                for (double x = cx - 3; x <= cx + 3; x += 0.5)
                    for (double y = cy - 2; y <= cy + 2; y += 0.5)
                        points.Add(new Vector3d(x, y, Pit(x, y) + 4));
            }
            var csf = new ClothSimulationFilter(points) { ClothResolution = 1.0 };
            Assert.True(csf.Compute());
            var ground = points.Where((p, i) => csf.IsGround[i]).ToList();
            var tdc = new TerrainDualContouring(ground) { GridResolution = 100 };
            Assert.True(tdc.Compute());
            AssertCleanTerrain(tdc.Result);
            Assert.True(ErrorToPit(tdc.Result, Vector3d.Zero).Item2 < 0.5, "trucks left in the terrain");
        }

        [Fact]
        public void UtmCoordinates_SameAccuracy()
        {
            Vector3d offset = new Vector3d(632000, 5712000, 100);
            DMesh3 input = Heightfield((x, y) => Pit(x, y) + offset.z, offset.x - 100, offset.y - 100, offset.x + 100, offset.y + 100, 201);
            // Pit is centred at the origin: evaluate it in local coordinates
            foreach (int vid in input.VertexIndices()) {
                Vector3d v = input.GetVertex(vid);
                input.SetVertex(vid, new Vector3d(v.x, v.y, Pit(v.x - offset.x, v.y - offset.y) + offset.z));
            }
            var tdc = new TerrainDualContouring(input) { GridResolution = 100 };
            Assert.True(tdc.Compute());
            DMesh3 result = tdc.Result;
            AssertCleanTerrain(result);
            // the same input at the origin gives the same result: an absolute bound against the input (0.5 m,
            // it is 0.26 m) would hide a UTM-only loss of precision
            DMesh3 local = new DMesh3(input);
            MeshTransforms.Translate(local, -offset);
            var tdc0 = new TerrainDualContouring(local) { GridResolution = 100 };
            Assert.True(tdc0.Compute());
            Assert.Equal(tdc0.Result.TriangleCount, result.TriangleCount);
            var spatial = new DMeshAABBTree3(result, true);
            var spatial0 = new DMeshAABBTree3(tdc0.Result, true);
            var inputSpatial = new DMeshAABBTree3(input, true);
            var rnd = new Random(9);
            double max = 0, maxDiff = 0;
            for (int i = 0; i < 5000; ++i) {
                double x = rnd.NextDouble() * 190 - 95, y = rnd.NextDouble() * 190 - 95;
                double z = HeightAt(spatial, offset.x + x, offset.y + y);
                max = Math.Max(max, Math.Abs(z - HeightAt(inputSpatial, offset.x + x, offset.y + y)));
                maxDiff = Math.Max(maxDiff, Math.Abs(z - offset.z - HeightAt(spatial0, x, y)));
            }
            Assert.True(max < 0.5, $"max error {max:F3} m");
            Assert.True(maxDiff < 1e-6, $"{maxDiff} m between the UTM and the origin result");
        }
        [Fact]
        public void MergedCells_NoOverlappingTrianglesInXY()
        {
            // rough polyhedral terrain (random planes, 17 cm noise): a merged cell's vertex sat far from
            // the corners its dual triangles fan around and covered a neighbour's vertex. 5 overlapping
            // triangle pairs here, 24 on 12 km^2 of a real open pit: not a height field, so
            // TerrainVolumeDifference refused the result
            var rnd = new Random(167);
            var planes2 = Enumerable.Range(0, 15).Select(_ => new Vector3d(rnd.NextDouble() * 1.6 - 0.8, rnd.NextDouble() * 1.6 - 0.8, rnd.NextDouble() * 40)).ToList();
            var planes = Enumerable.Range(0, 25).Select(_ => new Vector3d(rnd.NextDouble() * 1.2 - 0.6, rnd.NextDouble() * 1.2 - 0.6, rnd.NextDouble() * 40)).ToList();
            double noise = rnd.NextDouble() * 0.4;
            DMesh3 mesh = Heightfield((x, y) => planes.Max(p => p.x * (x - 60) + p.y * (y - 60) + p.z) + planes2.Min(p => p.x * (x - 60) + p.y * (y - 60) + p.z)
                + noise * (rnd.NextDouble() - 0.5), 0, 0, 120, 120, 121);

            var tdc = new TerrainDualContouring(mesh) { CellSize = 1, Tolerance = 0.2 };
            Assert.True(tdc.Compute());
            Assert.Equal(0, TerrainVolumeDifference.XYOverlaps(tdc.Result));
            Assert.True(tdc.SplitLeaves > 0);
            Assert.True(tdc.Result.TriangleCount < mesh.TriangleCount / 2);
            // usable for volumes against the input
            var vd = new TerrainVolumeDifference(mesh, tdc.Result);
            Assert.True(vd.Compute());
            // no bias: the net volume is 0.15 mm times the area here
            Assert.True(Math.Abs(vd.NetVolume) < 0.002 * vd.OverlapArea, $"net {vd.NetVolume} over {vd.OverlapArea}");
        }
    }
}
