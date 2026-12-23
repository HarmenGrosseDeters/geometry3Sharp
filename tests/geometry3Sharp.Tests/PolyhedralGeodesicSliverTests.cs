using System;
using System.Collections.Generic;
using System.Linq;
using System.Threading.Tasks;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// PolyhedralGeodesicDistance next to slivers (#1792). A source vertex inside a ring of vertices 1e-7 from it (the edges at the
    /// source split there), as MarchingCubes leaves at grid corners (#1599): before the fix the angle term of the frame change at those
    /// near ends inflated the windows' xi to the size of the mesh, rule 4 then collapsed windows whose origin was far off the edge's line,
    /// and the run returned Ok with distances up to 17 % too long, or ran into WindowLimit. On a flat convex domain the exact distance is
    /// the straight one, which the tests check (the domain stays convex: the ring is inside the square).
    /// </summary>
    public class PolyhedralGeodesicSliverTests
    {
        // an n x n grid on [0, 1]^2 (z = 0; the centre vertex raised by hc), the edges at the centre vertex split rho from it
        internal static DMesh3 Fan(int n, double rho, double hc)
        {
            var m = new DMesh3(); int[,] id = new int[n + 1, n + 1]; int c = n / 2;
            for (int j = 0; j <= n; j++)
                for (int i = 0; i <= n; i++)
                    id[i, j] = m.AppendVertex(new Vector3d((double)i / n, (double)j / n, (i == c && j == c) ? hc : 0));
            for (int j = 0; j < n; j++)
                for (int i = 0; i < n; i++) { m.AppendTriangle(id[i, j], id[i + 1, j], id[i + 1, j + 1]); m.AppendTriangle(id[i, j], id[i + 1, j + 1], id[i, j + 1]); }
            int cv = id[c, c];
            foreach (int nb in m.VtxVerticesItr(cv).ToList()) {
                int e = m.FindEdge(cv, nb); double L = m.GetVertex(cv).Distance(m.GetVertex(nb));
                if (m.SplitEdge(e, out var info) == MeshResult.Ok) {
                    Vector3d pc = m.GetVertex(cv), pn = m.GetVertex(nb), q = pc + (pn - pc) * (rho / L);
                    q.z = 0;
                    m.SetVertex(info.vNew, q);
                }
            }
            return m;
        }

        static DMesh3 Moved(DMesh3 m, Vector3d axis, double angle, double scale, Vector3d t)
        {
            var R = Matrix3d.AxisAngleD(axis, angle);
            var r = new DMesh3(m);
            foreach (int v in r.VertexIndices()) r.SetVertex(v, scale * (R * r.GetVertex(v)) + t);
            return r;
        }

        // the rotations of the pinned far-translated planes, stored (#2093, review B1): Matrix3d.AxisAngleD's sin and cos may differ in the last bit
        // between runtimes (windows-net10, net48), and one ulp of a rotation entry changes the window counts of these planes in 37 of 180 trials;
        // the entries are AxisAngleD(axis, angle) of each plane's InlineData, as linux net10.0 computed them on 2026-12-06, written as round-trip
        // literals, so every runtime builds the same mesh bit for bit (the rest of Moved, products and sums, is the same everywhere)
        static readonly Dictionary<int, double[]> FarPlaneRotation = new Dictionary<int, double[]> {
            [65] = new double[] { -0.04236738794148637, 0.12605703584897804, 0.9911178679410361, 0.9921173341204383, 0.1224038568521093, 0.026841966498052316, -0.1179330308979204, 0.9844424409485288, -0.13024930204240015 },
            [22] = new double[] { 0.9087784961937776, 0.31160472541488426, -0.2775322322810284, -0.21045556796776166, 0.9165833328815325, 0.33997565765088056, 0.36031943989624404, -0.2505543633283932, 0.8985501723609876 },
            [1000] = new double[] { 0.9798077009589239, 0.02186710094742661, 0.19874279619081323, 0.03337649353326726, 0.9621661256321031, -0.27041145753375867, -0.19713670084743692, 0.2715845661709499, 0.9420079323427829 },
            [1002] = new double[] { 0.5300187750975265, -0.7837097053075354, 0.32385057642513704, 0.8411578733961352, 0.534266735725082, -0.08374059422619586, -0.1073942739060543, 0.3167935493415882, 0.9423949899207602 },
            [1018] = new double[] { 0.8539551235521726, -0.3413530474206475, 0.3927324075953382, 0.367648155245266, 0.9299228213608108, 0.00885326251176663, -0.3682329166488873, 0.1368270562753825, 0.919610175980707 },
            [1025] = new double[] { 0.9897978227723758, 0.1284907108519928, -0.06156628346598539, -0.12571707772726617, 0.9909521454689076, 0.047000656998443226, 0.06704838851740583, -0.03878121472205812, 0.9969957527401512 },
            [1036] = new double[] { 0.4629739137215406, -0.722710713711984, 0.5131709067155642, 0.7904255497544997, 0.5986177671264418, 0.12993929034687704, -0.40110173959814277, 0.3454648942605716, 0.8483934236690405 },
            [1038] = new double[] { -0.9802734251677057, -0.09160137571834208, 0.1751376597893265, 0.18741680155360918, -0.14942519945289479, 0.9708486247937305, -0.0627610898996329, 0.9845208467752065, 0.1636451889290984 },
            [2064] = new double[] { 0.701819033056444, 0.38342262031115065, -0.6003641720434765, -0.12078836756395889, 0.8946358964285207, 0.4301590206920822, 0.7020400381039189, -0.22937677967760467, 0.674185492163529 }
        };

        // x moved by d ulps (d = -1, 0, 1) away from or towards zero along its sign; net48 has no Math.BitIncrement (the entries are nonzero)
        static double Ulps(double x, int d) => d == 0 ? x : BitConverter.Int64BitsToDouble(BitConverter.DoubleToInt64Bits(x) + (x > 0 ? d : -d));

        static DMesh3 MovedStored(DMesh3 m, double[] rotation, double scale, Vector3d t)
        {
            var R = new Matrix3d(rotation);
            var r = new DMesh3(m);
            foreach (int v in r.VertexIndices()) r.SetVertex(v, scale * (R * r.GetVertex(v)) + t);
            return r;
        }

        // the largest |Distance - straight distance| relative to the extent
        static double StraightError(DMesh3 m, PolyhedralGeodesicDistance g, int src, out double below)
        {
            Vector3d ps = m.GetVertex(src); double ext = m.CachedBounds.MaxDim, worst = 0; below = 0;
            foreach (int v in m.VertexIndices()) {
                double e = (g.Distance[v] - m.GetVertex(v).Distance(ps)) / ext;
                worst = Math.Max(worst, Math.Abs(e)); below = Math.Min(below, e);
            }
            return worst;
        }

        // seeds of a random-frame sweep (ring 1e-8 .. 1e-4, random rotation with tilt, scale 1e-2 .. 1e2, translation up to 1e3) on which master
        // returned Ok with distances 2.6 % to 17 % too long (master: worst 0.17 of the extent over 300 seeds, 27 seeds above 1e-3; the fix: 4.1e-13)
        [Theory]
        [InlineData(111, 8, 3.807600447731311E-08, 0.38239654075484186, 0.88943077848981, 0.25037127609560456, 144.61340229241802, 3.2135096347469725, 78.79577022104789, 33.88414064341567, 4.550688745277218, 40)]
        [InlineData(270, 8, 4.1482749091768004E-08, 0.30438836042747003, 0.9155539546799889, 0.26288530218730316, 227.53048275948058, 0.05384566106254981, 261.2809828347304, 283.06155274886584, 117.21645363224405, 40)]
        [InlineData(292, 8, 4.552290397489365E-08, 0.8879556606519249, 0.4068047673455591, 0.21458011553060868, 222.4040767468531, 0.7187396109503041, 134.37320216358046, 320.8976598783564, 111.86177686233266, 40)]
        [InlineData(47, 11, 3.237029041618893E-08, 0.5996016086950943, 0.7362434903676138, 0.31372509262341186, 294.4089006327134, 0.0689860841692238, 698.2016850980048, 670.9492303310233, 451.3063711943493, 65)]
        [InlineData(143, 9, 3.2333139102669986E-08, 0.23521872808974262, 0.6925526278586409, 0.681940618823908, 27.694460706643046, 0.11224188578131143, 89.50877958853381, 241.48650987406035, 48.33507601649843, 44)]
        [InlineData(268, 17, 2.6627894450155075E-08, 0.14629275613336704, 0.6863168669110102, 0.712437778122664, 205.13864115119847, 0.020010453127457452, 146.9462333823928, 41.98860996352967, 147.14822247635374, 152)]
        public void RingSweep_SeedsWrongOnMaster_GiveTheStraightDistance(int seed, int n, double rho, double ax, double ay, double az, double angle, double scale, double tx, double ty, double tz, int src)
        {
            DMesh3 m = Moved(Fan(n, rho, 0), new Vector3d(ax, ay, az), angle, scale, new Vector3d(tx, ty, tz));
            // a flat ring keeps the angle term at its pins (the documented limit (3)): seed 268 needs more than the default 64 windows per vertex
            var g = new PolyhedralGeodesicDistance(m) { SecondAttempt = false, MaxWindows = 400L * m.VertexCount };
            Assert.Equal(PolyhedralGeodesicStatus.Ok, g.Compute(new[] { src }));
            double err = StraightError(m, g, src, out double below);
            Assert.True(err <= 1e-11, $"seed {seed}: |Distance - straight| up to {err} of the extent");
        }

        // flat planes far from the origin (|t| / scale 2300 and 3700, ring 1e-2): input rounding leaves origins about 1e-13 off grid lines,
        // whose openings, charged 2 errU, grew xi to the size of the mesh with a sound rule 4 (> 2000 and 780 windows per vertex); the charge of
        // the opening (GEODESICS.md A.7 (e)) keeps them at 15.6 and 18.0, below master's 21.7 and 27.2
        [Theory]
        //
        // These are also the planes on which rule 4' (GEODESICS.md A.7) collapses windows: their origins lie within xi, but beyond the
        // position error, of an edge's line, next to a pseudo-source q that the window reaches. The window and merge counts are pinned, with
        // MaxDistance infinite (4' allowed: 6318 / 1009 and 6778 / 798) and finite but above every distance (4' not allowed, the same distances:
        // 6248 / 1000 and 6581 / 771), so that a change of any of 4''s conditions shows in the counts (the mutants of these conditions
        // survived the shard geodesic-polyhedral-4 before, #1965 (c)); on seed 22 the condition on q is tried 22 times and holds 7 times
        [InlineData(65, 19, 0.01132418515222342, 0.5626082961930673, 0.6515882700927421, 0.5088267203403154, 121.67540744025045, 0.23198727057016724, 112.32634197868829, 248.69789178284827, 466.07221684885513, 298, 5027, 619, 6382, 1037)]      // #3424: was 4914 / 607. #2228: was 6248 (finite MaxDistance: an emission carries the overshoot bound of its accepted values, 3 more windows)
        [InlineData(22, 18, 0.010189041001810246, 0.5823961720363715, 0.6290660237510265, 0.5148695335319952, 329.53691704642813, 0.031412663655304054, 26.108679643981052, 83.98935012422785, 77.27570644102416, 328, 5895, 649, 6558, 779)]      // #3424: was 5881. #3218: was 6944 / 6718 (a merge adds the turn dp / R, not dp / h)
        // planes of a random far-translated sweep (#1965 (c): Random(4), the index first) on which rule 4' is tried most (32 to 95 times)
        [InlineData(1000, 17, 1.132403023599177E-08, 0.8074104595411955, 0.5897409439312351, 0.017145520539531764, 19.611367685539353, 1.2438315515065717, 448.9154845703931, 472.4165547976347, 748.7088482588106, 78, 3761, 378, 5203, 606)]      // #3346: was 3954 / 402
        [InlineData(1002, 16, 2.62995129610214E-05, 0.23176690564420696, 0.24953748922866725, 0.9402207947698039, 59.77876366105804, 0.9015758184271385, 302.54831272296065, 663.835540722979, 506.9544736793984, 267, 3691, 443, 4380, 580)]      // #3424: was 3688 (a child at the end of the edge is kept)
        [InlineData(1018, 15, 0.0022596446874074373, 0.12212217153981894, 0.7261700628713276, 0.6765820090778732, 31.59812725689175, 1.6070376815132899, 172.78770598247075, 575.2160817269311, 743.2284065257891, 215, 3019, 300, 4118, 543)]
        [InlineData(1025, 16, 6.228916291193492E-07, 0.28831699647586617, 0.43228009817507584, 0.8544046033729465, 351.4447456558443, 0.26005559611664203, 173.03887762736477, 729.3458318940111, 236.82688746453584, 92, 3130, 403, 3492, 449)]      // #3346: was 3163 / 405
        [InlineData(1036, 10, 2.245947943009429E-05, 0.12101446114646669, 0.5133506628702561, 0.8496037883178836, 62.93554497088098, 1.273566965394626, 351.5712741536886, 889.0751772043645, 894.8357458667996, 69, 943, 120, 1030, 135)]
        [InlineData(1038, 19, 1.4747908424742375E-08, 0.037261634979590716, 0.6483581370329685, 0.7604231037401389, 169.4284967004454, 3.136974782074103, 60.67030134642045, 761.8551411488351, 772.1469214987694, 116, 6463, 596, 8904, 1049)]      // #3346: was 6536 / 601 (copies of one window are absorbed). #2228: was 8976 (as above, 1 more window)
        // a plane of a second sweep (Random(1965), index 64) on which a window collapses at the end q of the parent edge that is not P's: it kills
        // the three ways of mapping q to its parameter wrongly (q == pv forced true, `left ? xc : L` forced to xc, == turned into !=), which change
        // the counts to 541 / 60 (#1965 (c))
        [InlineData(2064, 8, 5.717281996193409E-07, 0.4270228642436348, 0.843254264451406, 0.3264563047295618, 309.44373795271093, 1.2906886131294266, 947.8226848634996, 724.7508604660401, 521.3471048145309, 82, 443, 56, 487, 66)]      // #3346: was 496
        public void FarTranslatedPlane_StaysWithinMastersWindows(int seed, int n, double rho, double ax, double ay, double az, double angle, double scale, double tx, double ty, double tz, int src,
            long windows, long merges, long windowsFinite, long mergesFinite)
        {
            // (the rotation from its stored entries, FarPlaneRotation: the counts are exact only for one mesh; ax .. angle record where it came from)
            DMesh3 m = MovedStored(Fan(n, rho, 0), FarPlaneRotation[seed], scale, new Vector3d(tx, ty, tz));
            var g = new PolyhedralGeodesicDistance(m) { SecondAttempt = false };
            Assert.Equal(PolyhedralGeodesicStatus.Ok, g.Compute(new[] { src }));
            double perVertex = (double)g.Windows / m.VertexCount;
            Assert.True(perVertex <= 24, $"seed {seed}: {perVertex} windows per vertex (measured 15.6 / 18.0, master 21.7 / 27.2)");
            // merged windows may move a distance by up to 2e-12 of the extent (class remarks): measured 1.8e-13 on such planes
            Assert.True(StraightError(m, g, src, out _) <= 1e-11, $"seed {seed}");
            Assert.Equal((windows, merges), (g.Windows, g.Merges));
            // a finite MaxDistance above every distance: rule 4' is off, the distances are the same
            var f = new PolyhedralGeodesicDistance(m) { SecondAttempt = false, MaxDistance = 1e9 };
            Assert.Equal(PolyhedralGeodesicStatus.Ok, f.Compute(new[] { src }));
            Assert.Equal((windowsFinite, mergesFinite), (f.Windows, f.Merges));
            foreach (int v in m.VertexIndices()) Assert.True(Math.Abs(f.Distance[v] - g.Distance[v]) <= 1e-11 * m.CachedBounds.MaxDim, $"seed {seed}: vertex {v}");
        }

        // the pins above hold for one mesh; one ulp of a rotation entry moves the counts (review of #2093: 37 of 180 trials). What must hold for
        // every such mesh is the result: Ok and the straight distance within the class's bound. So each pinned plane is rebuilt with each of its
        // nine stored rotation entries moved by -1, 0 or +1 ulp at random, three times, and checked against that bound, not against counts
        [Fact]
        public void FarTranslatedPlane_OneUlpOfTheRotation_KeepsTheDistances()
        {
            var planes = new (int seed, int n, double rho, double scale, Vector3d t, int src)[] {
                (65, 19, 0.01132418515222342, 0.23198727057016724, new Vector3d(112.32634197868829, 248.69789178284827, 466.07221684885513), 298),
                (1038, 19, 1.4747908424742375E-08, 3.136974782074103, new Vector3d(60.67030134642045, 761.8551411488351, 772.1469214987694), 116),
                (2064, 8, 5.717281996193409E-07, 1.2906886131294266, new Vector3d(947.8226848634996, 724.7508604660401, 521.3471048145309), 82) };
            var rnd = new Random(2093);
            foreach (var (seed, n, rho, scale, t, src) in planes)
                for (int trial = 0; trial < 3; ++trial) {
                    double[] R = (double[])FarPlaneRotation[seed].Clone();
                    for (int k = 0; k < 9; ++k) R[k] = Ulps(R[k], rnd.Next(3) - 1);
                    DMesh3 m = MovedStored(Fan(n, rho, 0), R, scale, t);
                    var g = new PolyhedralGeodesicDistance(m) { SecondAttempt = false };
                    Assert.Equal(PolyhedralGeodesicStatus.Ok, g.Compute(new[] { src }));
                    Assert.True(StraightError(m, g, src, out _) <= 1e-11, $"seed {seed}, trial {trial}");
                }
        }

        // a tilted pyramid fan: the source is the apex 3e-8 above a ring 1e-7 wide; master ran into WindowLimit at the default budget
        // (348 windows per vertex at 24 x 24, more than 20 s at 32 x 32); the fix: 19.8 and 25.9 windows per vertex
        static DMesh3 PyramidFan(int n) => Moved(Fan(n, 1e-7, 3e-8), new Vector3d(1, 2, 3).Normalized, 37, 1, Vector3d.Zero);

        [Fact]
        public void PyramidFan_SourceAtASliverApex_IsOkWithinTheDefaultBudget()
        {
            int n = 24; DMesh3 m = PyramidFan(n); int src = (n / 2) * (n + 1) + n / 2;
            var g = new PolyhedralGeodesicDistance(m) { SecondAttempt = false };
            Assert.Equal(PolyhedralGeodesicStatus.Ok, g.Compute(new[] { src }));
            Assert.True(g.Windows <= 30L * m.VertexCount, $"{(double)g.Windows / m.VertexCount} windows per vertex");
            // never below the straight distance; above it at most by the detour over the pyramid (its height, twice)
            Vector3d ps = m.GetVertex(src);
            foreach (int v in m.VertexIndices()) {
                double d = g.Distance[v], s = m.GetVertex(v).Distance(ps);
                Assert.True(d >= s * (1 - 5e-15) - 1e-15 && d <= s + 2 * 3e-8 + 1e-12, $"vertex {v}: {d} against the straight {s}");
            }
        }

        // MarchingCubes of a torus through grid nodes (R = 1, r = 0.4, CubeSize 0.1): vertex 0 lies on a grid-corner sliver fan (#1599);
        // master: 218 windows per vertex, WindowLimit at the default budget; the fix: 25.3 (29.6 before the review of 2026-11-29, 41.7 before each end opened by its own error,
        // #1850, when vertex 4 lay 2.9e-10 of the extent below its straight distance; now every vertex is within 2e-17 of the extent)
        [Fact]
        public void MarchingCubesTorus_SourceOnAGridCornerSliver_IsOkWithinTheDefaultBudget()
        {
            var torus = new Torus();
            var mc = new MarchingCubes { Implicit = torus, Bounds = torus.Bounds(), CubeSize = 0.1 };
            mc.Generate();
            DMesh3 m = mc.Mesh;
            var g = new PolyhedralGeodesicDistance(m) { SecondAttempt = false };
            Assert.Equal(PolyhedralGeodesicStatus.Ok, g.Compute(new[] { 0 }));
            Assert.True(g.Windows <= 36L * m.VertexCount, $"{(double)g.Windows / m.VertexCount} windows per vertex");
            Vector3d ps = m.GetVertex(0); double ext = m.CachedBounds.MaxDim;
            foreach (int v in m.VertexIndices())
                Assert.True(g.Distance[v] >= m.GetVertex(v).Distance(ps) - 1e-14 * ext, $"vertex {v}: {g.Distance[v]} below the straight distance");
            // and never too long (the failure of #1792): a FlipOut geodesic is a real surface path, so its length bounds the distance from above
            // (the certified oracle would take minutes on this sliver mesh); 20 targets spread over the torus
            int checkedPaths = 0;
            foreach (int v in m.VertexIndices().Where(v => v % (m.MaxVertexID / 20) == 7)) {
                var path = new MeshGeodesicPath(m);
                if (path.Compute(0, v) != GeodesicPathStatus.Success) continue;
                Assert.True(g.Distance[v] <= path.Length * (1 + 1e-12) + 1e-15, $"vertex {v}: {g.Distance[v]:R} longer than the path {path.Length:R}");
                ++checkedPaths;
            }
            Assert.True(checkedPaths >= 15, $"{checkedPaths} paths");
        }

        // #1850: the vertex two sliver edges from the source (vertex 4; 2e-7 straight, sqrt(6) 1e-7 along the surface) got 1.992e-7 with the
        // larger end opening on both ends of a child: its short end opened by the long end's error and reached the vertex, whose distance
        // then was the window's unrealised straight unfolding, 18.7 % short. The certified oracle on the source's 2-ring (31 vertices: a
        // path that leaves it is at least 0.1 long) checks the whole 2-ring against its bounds, to 1e-12 of the extent, and the sliver cluster
        // also inside the whole torus. A window opened past its real rays (both end crossings at one vertex) handed its
        // descendants an origin that was not realised, within its xi: with the opening of 86681aa40 vertex 18 was 1.9e-8 short (xi level; this test
        // allowed 1e-7 of the extent there and passed), vertex 17 was 6.4e-8 short on master before #1792; the later commits of #1866 made both exact.
        [Fact]
        public void MarchingCubesTorus_TheSliverClusterMatchesTheCertifiedOracle()
        {
            var torus = new Torus();
            var mc = new MarchingCubes { Implicit = torus, Bounds = torus.Bounds(), CubeSize = 0.1 };
            mc.Generate();
            DMesh3 m = mc.Mesh;
            var ring = new HashSet<int> { 0 };
            for (int k = 0; k < 2; ++k) foreach (int v in ring.ToList()) foreach (int nb in m.VtxVerticesItr(v)) ring.Add(nb);
            var tris = new HashSet<int>(); foreach (int v in ring) foreach (int t in m.VtxTrianglesItr(v)) tris.Add(t);
            var sub = new DSubmesh3(m, tris); DMesh3 sm = sub.SubMesh; int s0 = sub.MapVertexToSubmesh(0);
            var orc = new ExactMeshGeodesicDistance(sm);
            Assert.Equal(ExactMeshGeodesicDistance.Result.Ok, orc.Compute(new[] { s0 }));
            var gs = new PolyhedralGeodesicDistance(sm) { SecondAttempt = false }; var gm = new PolyhedralGeodesicDistance(m) { SecondAttempt = false };
            Assert.Equal(PolyhedralGeodesicStatus.Ok, gs.Compute(new[] { s0 }));
            Assert.Equal(PolyhedralGeodesicStatus.Ok, gm.Compute(new[] { 0 }));
            double ext = sm.CachedBounds.MaxDim, tol = 1e-12 * ext;
            foreach (int v in sm.VertexIndices()) {
                Assert.True(gs.Distance[v] >= orc.Lower[v] - tol && gs.Distance[v] <= orc.Upper[v] + tol, $"2-ring vertex {v}: {gs.Distance[v]:R} outside [{orc.Lower[v]:R}, {orc.Upper[v]:R}]");
                if (orc.Upper[v] >= 0.05) continue;         // the cluster: its distances do not depend on the rest of the torus
                int w = sub.MapVertexToBaseMesh(v);
                Assert.True(gm.Distance[w] >= orc.Lower[v] - tol && gm.Distance[w] <= orc.Upper[v] + tol, $"torus vertex {w}: {gm.Distance[w]:R} outside [{orc.Lower[v]:R}, {orc.Upper[v]:R}]");
            }
            Assert.True(orc.Upper[sub.MapVertexToSubmesh(4)] > 2.4e-7);     // the case of #1850 is in the cluster
        }

        // thin flat strips (2 x 2h, aspect 1e5 to 1e9; the documented limit (2)): master answered Ok with wrong distances on 97 of these 180 runs
        // and PartiallyReached with wrong ones on 15 (the collapse of #1792 also lost the strip's rays). Now every Ok is exact (a flat
        // rectangle: the straight distance) and the rest end in WindowLimit (the near-parallel windows neither merge nor prune); none is
        // PartiallyReached, so the old status is not kept: master reached it only through the lost rays
        [Fact]
        public void ThinStrips_AreExactOrWindowLimit_NeverAWrongAnswer()
        {
            int ok = 0, runs = 0;
            foreach (double h in new[] { 1e-5, 1e-6, 1e-7, 1e-8, 1e-9 })
                foreach (int nx in new[] { 5, 7, 9 })
                    foreach (int ny in new[] { 3, 5, 9 })
                        foreach (bool alt in new[] { true, false }) {
                            var m = new DMesh3();
                            for (int j = 0; j < ny; ++j) for (int i = 0; i < nx; ++i) m.AppendVertex(new Vector3d(-1 + 2.0 * i / (nx - 1), -h + 2 * h * j / (ny - 1), 0));
                            for (int j = 0; j < ny - 1; ++j)
                                for (int i = 0; i < nx - 1; ++i) {
                                    int a = j * nx + i, b = a + 1, c = a + nx, d = c + 1;
                                    if (!alt || ((i + j) & 1) == 0) { m.AppendTriangle(a, b, d); m.AppendTriangle(a, d, c); } else { m.AppendTriangle(a, b, c); m.AppendTriangle(b, d, c); }
                                }
                            foreach (int src in new[] { 0, (ny / 2) * nx + nx / 2 }) {
                                var g = new PolyhedralGeodesicDistance(m) { SecondAttempt = false };
                                var st = g.Compute(new[] { src });
                                string what = $"h={h} {nx}x{ny} alt={alt} src={src}: {st}";
                                Assert.True(st == PolyhedralGeodesicStatus.Ok || st == PolyhedralGeodesicStatus.WindowLimit, what);
                                ++runs;
                                if (st != PolyhedralGeodesicStatus.Ok) continue;
                                ++ok;
                                Vector3d ps = m.GetVertex(src);
                                foreach (int v in m.VertexIndices())
                                    Assert.True(Math.Abs(g.Distance[v] - m.GetVertex(v).Distance(ps)) <= 1e-12 * 2, $"{what}: vertex {v} {g.Distance[v]:R} vs {m.GetVertex(v).Distance(ps):R}");
                            }
                        }
            Assert.Equal(180, runs);
            Assert.True(ok >= 115, $"{ok} of {runs} runs Ok");      // measured 122 (140 before #1936: the exact end openings of the grazing rays are wider)
        }

        sealed class Torus : BoundedImplicitFunction3d
        {
            public AxisAlignedBox3d Bounds() => new AxisAlignedBox3d(new Vector3d(-1.7, -1.7, -0.7), new Vector3d(1.7, 1.7, 0.7));
            public double Value(ref Vector3d p) { double q = Math.Sqrt(p.x * p.x + p.y * p.y) - 1; return Math.Sqrt(q * q + p.z * p.z) - 0.4; }
        }

        public static IEnumerable<object[]> Frames() => Similarity.Names();

        // the pyramid fan in every frame: 2^k scales give the same bits, the others the same distances up to the rounding of the frame
        [Theory]
        [MemberData(nameof(Frames))]
        public void PyramidFan_IsInvariant(string name)
        {
            Similarity s = Similarity.ByName(name);
            int n = 16; DMesh3 a = PyramidFan(n), b = Invariance.Transformed(a, s); int src = (n / 2) * (n + 1) + n / 2;
            var ga = new PolyhedralGeodesicDistance(a) { SecondAttempt = false }; var gb = new PolyhedralGeodesicDistance(b) { SecondAttempt = false };
            Assert.Equal(PolyhedralGeodesicStatus.Ok, ga.Compute(new[] { src }));
            var sb = gb.Compute(new[] { src });
            if (sb == PolyhedralGeodesicStatus.DegenerateTriangles) {
                // at UTM in millimetres the 1e-7 ring (1e-10 m) is below the rounding of the coordinates: the moved input itself is degenerate
                Assert.True(b.TriangleIndices().Any(t => b.GetTriArea(t) == 0 || MathUtil.Area(b.GetVertex(b.GetTriangle(t).a), b.GetVertex(b.GetTriangle(t).b), b.GetVertex(b.GetTriangle(t).c)) < 1e-300), name);
                return;
            }
            Assert.Equal(PolyhedralGeodesicStatus.Ok, sb);
            if (s.IsExact) {
                foreach (int v in a.VertexIndices()) Assert.Equal(ga.Distance[v] * s.Scale, gb.Distance[v]);
                Assert.Equal(ga.Windows, gb.Windows);
            } else {
                double tol = 1e-12 + 64 * s.Resolution(2);
                foreach (int v in a.VertexIndices())
                    Assert.True(Math.Abs(gb.Distance[v] / s.Scale - ga.Distance[v]) <= tol, $"{name} vertex {v}: {gb.Distance[v] / s.Scale} vs {ga.Distance[v]}");
            }
        }

        // serial by design (one Compute per instance): repeated runs and runs on separate instances in parallel threads give the same bits
        [Fact]
        public void PyramidFan_RepeatedAndConcurrentRuns_SameBits()
        {
            int n = 16; DMesh3 m = PyramidFan(n); int src = (n / 2) * (n + 1) + n / 2;
            var g = new PolyhedralGeodesicDistance(m) { SecondAttempt = false };
            Assert.Equal(PolyhedralGeodesicStatus.Ok, g.Compute(new[] { src }));
            double[] first = (double[])g.Distance.Clone(); long windows = g.Windows;
            Assert.Equal(PolyhedralGeodesicStatus.Ok, g.Compute(new[] { src }));
            Assert.Equal(first, g.Distance);
            Assert.Equal(windows, g.Windows);
            var results = new double[4][];
            Parallel.For(0, 4, k => { var gk = new PolyhedralGeodesicDistance(m) { SecondAttempt = false }; gk.Compute(new[] { src }); results[k] = gk.Distance; });
            foreach (var r in results) Assert.Equal(first, r);
        }
    }
}
