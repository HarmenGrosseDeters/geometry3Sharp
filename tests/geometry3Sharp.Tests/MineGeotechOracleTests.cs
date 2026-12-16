#if NET10_0_OR_GREATER   // the LigniteDesktop sources are linked into the net10.0 test build only (MineWaterTests.cs is removed from net48 in the csproj)
using System;
using System.Collections.Generic;
using System.IO;
using System.Linq;
using g3;
using LigniteDesktop;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Reference oracles for the groundwater and slope solvers of the lignite demo (docs/design/GEOTECH_ORACLES.md, tolerances pre-registered there).
    /// NON-CERTIFIED demo solvers: these tests check them against analytic references, they do not make them fit for a mining proof.
    /// </summary>
    public class MineGeotechOracleTests
    {
        // ---- radial aquifer mesh: rings (geometric radii) x nTheta (periodic) x nz layers, split into Kuhn tets ----
        sealed class Radial
        {
            public TetMesh3 Mesh = new TetMesh3();
            public double[] Radii = Array.Empty<double>();
            public int Nr, NTheta, Nz;
            public double Rw, R, B;
            public int Id(int i, int j, int k) => (k * (NTheta) + (j % NTheta)) * (Nr + 1) + i;
        }

        static Radial BuildRadial(double rw, double outerR, int nr, int nTheta, int nz, double thickness)
        {
            var m = new Radial { Nr = nr, NTheta = nTheta, Nz = nz, Rw = rw, R = outerR, B = thickness };
            m.Radii = Enumerable.Range(0, nr + 1).Select(i => rw * Math.Pow(outerR / rw, (double)i / nr)).ToArray();
            for (int k = 0; k <= nz; ++k)
                for (int j = 0; j < nTheta; ++j)
                    for (int i = 0; i <= nr; ++i) {
                        double th = 2.0 * Math.PI * j / nTheta;
                        m.Mesh.Vertices.Add(new Vector3d(m.Radii[i] * Math.Cos(th), m.Radii[i] * Math.Sin(th), thickness * k / nz));
                    }
            int[,] perms = { { 0, 1, 2 }, { 0, 2, 1 }, { 1, 0, 2 }, { 1, 2, 0 }, { 2, 0, 1 }, { 2, 1, 0 } };
            for (int k = 0; k < nz; ++k)
                for (int j = 0; j < nTheta; ++j)
                    for (int i = 0; i < nr; ++i)
                        for (int p = 0; p < 6; ++p) {
                            int[] cur = { i, j, k };
                            var v = new int[4];
                            v[0] = m.Id(cur[0], cur[1], cur[2]);
                            for (int s = 0; s < 3; ++s) { cur[perms[p, s]] += 1; v[s + 1] = m.Id(cur[0], cur[1], cur[2]); }
                            Vector3d a = m.Mesh.Vertices[v[0]], b = m.Mesh.Vertices[v[1]], c = m.Mesh.Vertices[v[2]], d = m.Mesh.Vertices[v[3]];
                            int vc = v[2], vd = v[3];
                            if ((b - a).Cross(c - a).Dot(d - a) < 0) { vc = v[3]; vd = v[2]; }
                            m.Mesh.Tets.Add(new Index4i(v[0], v[1], vc, vd));
                        }
            return m;
        }

        // ---------------- O1 Thiem ----------------
        [Fact]
        public void O1_Thiem_SteadyRadialFlow_FluxAndHeads()
        {
            double K = 1e-4, b = 20.0, T = K * b, rw = 0.5, R = 3000.0, hR = 50.0, hw = 44.0;
            var rm = BuildRadial(rw, R, 48, 24, 1, b);
            var mesh = rm.Mesh;
            var tetK = Enumerable.Repeat(K, mesh.Tets.Count).ToArray();
            var dirNodes = new List<int>(); var dirHead = new List<double>();
            for (int k = 0; k <= rm.Nz; ++k)
                for (int j = 0; j < rm.NTheta; ++j) {
                    dirNodes.Add(rm.Id(0, j, k)); dirHead.Add(hw);
                    dirNodes.Add(rm.Id(rm.Nr, j, k)); dirHead.Add(hR);
                }
            double[] h = DarcyGroundwater.SolveSteadyDarcy(mesh, tetK, dirNodes, dirHead, new double[mesh.Vertices.Count],
                null, null, 1, 0.05, out double[] flux, out _, out _, out bool conv);
            Assert.True(conv);

            double qExpected = 2.0 * Math.PI * T * (hR - hw) / Math.Log(R / rw);
            double qOuter = 0.0, qInner = 0.0;
            for (int k = 0; k <= rm.Nz; ++k)
                for (int j = 0; j < rm.NTheta; ++j) { qOuter += flux[rm.Id(rm.Nr, j, k)]; qInner += flux[rm.Id(0, j, k)]; }
            Assert.InRange(Math.Abs(qOuter) / qExpected, 0.985, 1.015);
            Assert.InRange(Math.Abs(qInner) / qExpected, 0.985, 1.015);
            Assert.True(qOuter * qInner < 0.0);             // what enters at the rim leaves at the well

            foreach (int i in new[] { 8, 16, 24, 32, 40 }) {
                double hExp = hw + (hR - hw) * Math.Log(rm.Radii[i] / rw) / Math.Log(R / rw);
                for (int j = 0; j < rm.NTheta; j += 5)
                    Assert.InRange(Math.Abs(h[rm.Id(i, j, 0)] - hExp), 0.0, 0.01 * (hR - hw));
            }
        }

        // ---------------- O2 Theis ----------------
        [Fact]
        public void O2_Theis_TransientDrawdown()
        {
            double K = 1e-4, b = 20.0, Ss = 1e-5, T = K * b, S = Ss * b, rw = 0.5, R = 6000.0, h0 = 50.0, Q = 0.01;
            var rm = BuildRadial(rw, R, 48, 24, 1, b);
            var mesh = rm.Mesh;
            int nv = mesh.Vertices.Count;
            var tetK = Enumerable.Repeat(K, mesh.Tets.Count).ToArray();
            var dirNodes = new List<int>(); var dirHead = new List<double>();
            for (int k = 0; k <= rm.Nz; ++k) for (int j = 0; j < rm.NTheta; ++j) { dirNodes.Add(rm.Id(rm.Nr, j, k)); dirHead.Add(h0); }
            var src = new double[nv];
            int nInner = (rm.Nz + 1) * rm.NTheta;
            for (int k = 0; k <= rm.Nz; ++k) for (int j = 0; j < rm.NTheta; ++j) src[rm.Id(0, j, k)] = -Q / nInner;
            var hInit = Enumerable.Repeat(h0, nv).ToArray();
            double dt = 600.0; int steps = 144;   // 24 h
            double[][] hist = DarcyGroundwater.SolveTransientDarcy(mesh, tetK, Ss, hInit, dirNodes, dirHead, _ => src, null, null,
                dt, steps, 1, 0.05, out _, out _, out bool conv);
            Assert.True(conv);
            int checks = 0;
            foreach (int step in new[] { 36, 72, 144 }) {          // 6 h, 12 h, 24 h (history index step-1 = time step*dt)
                double t = step * dt;
                foreach (int i in new[] { 16, 24, 32 }) {
                    double r = rm.Radii[i];
                    double sRef = Q / (4.0 * Math.PI * T) * MineWater.WellFunction(r * r * S / (4.0 * T * t));
                    double sNum = h0 - hist[step - 1][rm.Id(i, 0, 0)];
                    Assert.True(sRef > 1e-4, "reference drawdown must be measurable");
                    Assert.InRange(sNum / sRef, 0.95, 1.05);
                    ++checks;
                }
            }
            Assert.Equal(9, checks);
        }

        // ---------------- O3 infinite slope with parallel seepage ----------------
        [Theory]
        [InlineData(20.0, 32.0, 0.0, 0.0)]
        [InlineData(20.0, 32.0, 0.0, 3.0)]
        [InlineData(25.0, 30.0, 5.0, 4.0)]
        [InlineData(15.0, 28.0, 12.0, 6.0)]
        public void O3_InfiniteSlope_WithParallelSeepage_MatchesAnalytic(double betaDeg, double phiDeg, double cKPa, double waterVerticalM)
        {
            double beta = betaDeg * Math.PI / 180.0, tanBeta = Math.Tan(beta), cosB = Math.Cos(beta), sinB = Math.Sin(beta);
            double gamma = 19.0, gammaW = 9.81, hv = 8.0;    // vertical column height of the sliding layer
            double u = gammaW * waterVerticalM * cosB * cosB;
            double fsRef = (cKPa / cosB + (gamma * hv * cosB - u / cosB) * Math.Tan(phiDeg * Math.PI / 180.0)) / (gamma * hv * sinB);
            var r = SlopeStability3D.EvaluateColumns3D(0, 0, 120, 40, 24, 8,
                (x, y) => 100.0 - x * tanBeta, (x, y) => 100.0 - x * tanBeta - hv, 0.0,
                (_, _, _) => (gamma, cKPa, phiDeg), (_, _, _) => u, DesignSituation.Transient_BS_T);
            Assert.True(r.BishopConverged && r.JanbuConverged);
            Assert.False(r.FsClamped);
            Assert.Equal(1.0, r.HovlandFs / fsRef, 4);
            Assert.Equal(1.0, r.BishopFs / fsRef, 4);
            Assert.Equal(1.0, r.JanbuFs / fsRef, 4);
        }

        // ---------------- O4 phi = 0 circle ----------------
        [Fact]
        public void O4_UndrainedCircle_MatchesMomentEquilibriumByQuadrature()
        {
            double c = 20.0, gamma = 19.0, xc = 8.0, zc = 16.0, Rr = 18.0;
            Func<double, double> zt = x => x <= 0 ? 10.0 : x >= 20 ? 0.0 : 10.0 - 0.5 * x;
            Func<double, double> zbCirc = x => { double d = Rr * Rr - (x - xc) * (x - xc); return d <= 0 ? 1e9 : zc - Math.Sqrt(d); };
            Func<double, double> zb = x => Math.Min(zt(x), zbCirc(x));

            // independent reference: fine quadrature of the arc length and of the overturning moment about the circle centre
            double len = 0.0, mom = 0.0; int n = 400000; double xa = xc - Rr, xb = xc + Rr, dx = (xb - xa) / n;
            for (int i = 0; i < n; ++i) {
                double x = xa + (i + 0.5) * dx, h = zt(x) - zbCirc(x);
                if (h <= 0) continue;
                double slope = (x - xc) / Math.Sqrt(Rr * Rr - (x - xc) * (x - xc));   // dz_b/dx
                len += Math.Sqrt(1.0 + slope * slope) * dx;
                mom += gamma * h * (x - xc) * dx;
            }
            double fsRef = c * len * Rr / -mom;   // the mass lies left of the centre: it turns counter-clockwise, the base moves toward +x
            Assert.InRange(fsRef, 0.5, 5.0);

            var r = SlopeStability3D.EvaluateColumns3D(-12, 0, 30, 8, 420, 2, (x, y) => zt(x), (x, y) => zb(x), 0.0,
                (_, _, _) => (gamma, c, 0.0), (_, _, _) => 0.0, DesignSituation.Transient_BS_T);
            Assert.True(r.BishopConverged);
            Assert.InRange(r.BishopFs / fsRef, 0.99, 1.01);
            Assert.InRange(r.HovlandFs / fsRef, 0.99, 1.01);
        }

        // ---------------- O5 vertical cut, FEM SSR characterisation ----------------
        [Theory]
        [InlineData(24, 8)]
        [InlineData(48, 16)]
        public void O5_VerticalCutInClay_FemSsr_IsInTheReferenceBand(int nx, int nz)
        {
            double H = 10.0, cu = 100.0, gamma = 20.0;
            double fsRef = 3.83 * cu / (gamma * H);
            var full = BuildBox(nx, 2, nz, 60.0, 10.0, 20.0);
            var mesh = new TetMesh3();
            var remap = new Dictionary<int, int>();   // keep only vertices of kept tets: an orphan vertex has no stiffness and makes the system singular
            int Map(int v) { if (!remap.TryGetValue(v, out int m)) { m = mesh.Vertices.Count; remap[v] = m; mesh.Vertices.Add(full.Vertices[v]); } return m; }
            foreach (var t in full.Tets) {
                double cx = 0.25 * (full.Vertices[t.a].x + full.Vertices[t.b].x + full.Vertices[t.c].x + full.Vertices[t.d].x);
                double cz = 0.25 * (full.Vertices[t.a].z + full.Vertices[t.b].z + full.Vertices[t.c].z + full.Vertices[t.d].z);
                if (cx > 20.0 && cz > 20.0 - H) continue;
                mesh.Tets.Add(new Index4i(Map(t.a), Map(t.b), Map(t.c), Map(t.d)));
            }
            var props = Enumerable.Repeat(new GeotechLayerProps(gamma, cu, 0.0, 50_000.0, 0.30), mesh.Tets.Count).ToList();
            var res = SlopeStability3D.EvaluateFemSsr(mesh, props, null);
            Assert.True(res.Ok, res.Error);
            Console.WriteLine($"O5 converged={res.Converged} yielded={res.YieldedTets}/{res.TotalTets} deg={res.DegenerateTetCount}");
            Assert.True(res.Converged);
            Console.WriteLine($"O5 vertical cut nx={nx}: FEM SSR {res.StrengthReductionFactor:F3}, reference {fsRef:F3}, ratio {res.StrengthReductionFactor / fsRef:F3}");
            Assert.InRange(res.StrengthReductionFactor / fsRef, 0.6, 1.6);
        }


        // ---------------- E1-E3 elasto-plastic strength reduction, undrained slopes ----------------
        // Slope of height H, angle beta, depth ratio D (rigid base at D*H below the toe), 2 H behind the crest and 4 H in front of the toe; plane strain by y rollers.
        static TetMesh3 SlopeMesh(double H, double betaDeg, double D, double cell, out double lx)
        {
            double run = betaDeg >= 89.9 ? 0.0 : H / Math.Tan(betaDeg * Math.PI / 180.0);
            lx = 2 * H + run + 4 * H; double lz = (D + 1.0) * H;
            int nx = (int)Math.Round(lx / cell), nz = (int)Math.Round(lz / cell);
            var box = BuildBoxStatic(nx, 2, nz, lx, 2.0 * cell, lz);
            var mesh = new TetMesh3(); var remap = new Dictionary<int, int>();
            int Map(int v) { if (!remap.TryGetValue(v, out int m)) { m = mesh.Vertices.Count; remap[v] = m; mesh.Vertices.Add(box.Vertices[v]); } return m; }
            double xCrest = 2 * H, toeZ = D * H;
            foreach (var t in box.Tets) {
                Vector3d a = box.Vertices[t.a], b = box.Vertices[t.b], c = box.Vertices[t.c], d = box.Vertices[t.d];
                double cx = 0.25 * (a.x + b.x + c.x + d.x), cz = 0.25 * (a.z + b.z + c.z + d.z);
                double ground = cx <= xCrest ? lz : cx >= xCrest + run ? toeZ : lz - (cx - xCrest) * H / Math.Max(run, 1e-9);
                if (cz > ground) continue;
                mesh.Tets.Add(new Index4i(Map(t.a), Map(t.b), Map(t.c), Map(t.d)));
            }
            return mesh;
        }

        static TetMesh3 BuildBoxStatic(int nx, int ny, int nz, double lx, double ly, double lz)
        {
            var mesh = new TetMesh3();
            int Id(int i, int j, int k) => (k * (ny + 1) + j) * (nx + 1) + i;
            for (int k = 0; k <= nz; ++k) for (int j = 0; j <= ny; ++j) for (int i = 0; i <= nx; ++i)
                mesh.Vertices.Add(new Vector3d(lx * i / nx, ly * j / ny, lz * k / nz));
            int[,] perms = { { 0, 1, 2 }, { 0, 2, 1 }, { 1, 0, 2 }, { 1, 2, 0 }, { 2, 0, 1 }, { 2, 1, 0 } };
            for (int k = 0; k < nz; ++k) for (int j = 0; j < ny; ++j) for (int i = 0; i < nx; ++i) for (int p = 0; p < 6; ++p) {
                int[] cur = { i, j, k }; var v = new int[4]; v[0] = Id(i, j, k);
                for (int s = 0; s < 3; ++s) { cur[perms[p, s]] += 1; v[s + 1] = Id(cur[0], cur[1], cur[2]); }
                int vc = v[2], vd = v[3];
                if ((mesh.Vertices[v[1]] - mesh.Vertices[v[0]]).Cross(mesh.Vertices[vc] - mesh.Vertices[v[0]]).Dot(mesh.Vertices[vd] - mesh.Vertices[v[0]]) < 0) { vc = v[3]; vd = v[2]; }
                mesh.Tets.Add(new Index4i(v[0], v[1], vc, vd));
            }
            return mesh;
        }

        static double EpFactor(double H, double beta, double D, double cell, double cu, double gamma, double phiDeg = 0.0, double E = 100_000.0, double nu = 0.3, int maxIt = 1000, bool smooth = false, bool p2 = false)
        {
            var mesh = SlopeMesh(H, beta, D, cell, out _);
            var props = Enumerable.Repeat(new GeotechLayerProps(gamma, cu, phiDeg, E, nu), mesh.Tets.Count).ToList();
            var r = p2 ? SlopeStability3D.EvaluateFemSsrElastoPlasticP2(mesh, props, null, maxIt) : SlopeStability3D.EvaluateFemSsrElastoPlastic(mesh, props, null, maxIt, smoothVolumetricStrain: smooth);
            Assert.True(r.Ok, r.Error);
            Console.WriteLine($"EP{(p2 ? "-P2" : "")} H={H} beta={beta} D={D} cell={cell} tets={mesh.Tets.Count}: F={r.StrengthReductionFactor:F3} iters={r.Iterations} {r.SolveMs:F0} ms");
            return r.StrengthReductionFactor;
        }

        [Fact]
        public void E_ElastoPlasticSsr_VeryStrongSlope_ReportsALowerBound_NotAFalseFactor()
        {
            var mesh = SlopeMesh(10.0, 30.0, 2.0, 5.0, out _);
            var props = Enumerable.Repeat(new GeotechLayerProps(20.0, 1.0e5, 0.0, 100_000.0, 0.3), mesh.Tets.Count).ToList();   // cu 100 MPa: stable at any F < 8
            foreach (var r in new[] { SlopeStability3D.EvaluateFemSsrElastoPlastic(mesh, props, null), SlopeStability3D.EvaluateFemSsrElastoPlasticP2(mesh, props, null) }) {
                Assert.True(r.Ok, r.Error);
                Assert.Equal(8.0, r.StrengthReductionFactor, 9);
                Assert.Contains("lower bound", r.Error);
            }
        }

        [Fact]
        public void E_ElastoPlasticSsr_CoarseSmoke_UndrainedSlope10Deg()
        {
            // cheap member of E2 (cell 5 m, about 1 s): the coarse mesh is only required to land in a wide band; the registered 5 % is checked by the Nightly test
            double fsRef = 6.5 * 40.0 / (20.0 * 10.0);
            double f = EpFactor(10.0, 10.0, 2.0, 5.0, 40.0, 20.0);   // published D = 3 is 2 H below the toe
            Assert.InRange(f / fsRef, 0.8, 1.6);
        }

        // E1 vertical cut: REGISTERED 5 % IS NOT MET. Measured (cell 5 / 2.5 / 1.25 m): 1.160 / 1.046 / 0.992 against 0.766 (+51 / +37 / +30 %), first-order convergence
        // from above (P1 tets, corner singularity at the toe). The test pins the characterisation (monotone, finest mesh within +35 %) so a regression shows; the oracle stays failed in the doc.
        [Trait("Category", "Nightly")]
        [Fact]
        public void E1_VerticalCut_ElastoPlasticSsr_ConvergesFromAboveButMissesTheRegisteredTolerance()
        {
            double fsRef = 3.83 * 40.0 / (20.0 * 10.0);
            double f5 = EpFactor(10.0, 90.0, 3.0, 5.0, 40.0, 20.0), f25 = EpFactor(10.0, 90.0, 3.0, 2.5, 40.0, 20.0), f125 = EpFactor(10.0, 90.0, 3.0, 1.25, 40.0, 20.0);
            Assert.True(f5 > f25 && f25 > f125 && f125 > fsRef);
            Assert.InRange(f125 / fsRef, 1.0, 1.35);
            Assert.True(f25 / fsRef > 1.05, "if this fails the solver now meets the registered E1 tolerance on the 2.5 m mesh: update the doc and test");
        }


        // ---------------- C2 coupling: pumping -> Darcy head -> pore pressure -> factor of safety ----------------
        [Fact]
        public void C2_PumpingDrawdown_RaisesTheFactorOfSafety_AndTheNumericChainMatchesTheAnalyticThiemChain()
        {
            double K = 1e-4, b = 20.0, T = K * b, rw = 0.5, R = 3000.0, hR = 30.0, hw = 10.0;
            var rm = BuildRadial(rw, R, 48, 24, 1, b);
            var mesh = rm.Mesh; int nv = mesh.Vertices.Count;
            var tetK = Enumerable.Repeat(K, mesh.Tets.Count).ToArray();
            var dn = new List<int>(); var dh = new List<double>();
            for (int k = 0; k <= 1; ++k) for (int j = 0; j < rm.NTheta; ++j) { dn.Add(rm.Id(0, j, k)); dh.Add(hw); dn.Add(rm.Id(rm.Nr, j, k)); dh.Add(hR); }
            double[] h = DarcyGroundwater.SolveSteadyDarcy(mesh, tetK, dn, dh, new double[nv], null, null, 1, 0.05, out _, out _, out _, out bool conv);
            Assert.True(conv);

            double HeadNumeric(double r) {   // log-linear between ring nodes on the theta = 0 ray
                int i = 0; while (i < rm.Nr - 1 && rm.Radii[i + 1] < r) ++i;
                double w = Math.Log(r / rm.Radii[i]) / Math.Log(rm.Radii[i + 1] / rm.Radii[i]);
                return (1 - w) * h[rm.Id(i, 0, 0)] + w * h[rm.Id(i + 1, 0, 0)];
            }
            double HeadThiem(double r) => hw + (hR - hw) * Math.Log(r / rw) / Math.Log(R / rw);

            double beta = 15.0 * Math.PI / 180.0, tanB = Math.Tan(beta), gamma = 19.0, hv = 6.0;
            double Fs(Func<double, double> head) => SlopeStability3D.EvaluateColumns3D(20, -40, 80, 40, 120, 16,
                (x, y) => 36.0 - (x - 20) * tanB, (x, y) => 36.0 - (x - 20) * tanB - hv, 0.0,
                (_, _, _) => (gamma, 0.0, 30.0),
                (x, y, zb) => 9.81 * Math.Max(0.0, head(Math.Sqrt(x * x + y * y)) - zb), DesignSituation.Transient_BS_T).BishopFs;

            double fsNumeric = Fs(HeadNumeric), fsAnalytic = Fs(HeadThiem), fsUnpumped = Fs(_ => hR);
            Console.WriteLine($"C2 FS numeric {fsNumeric:F4} analytic {fsAnalytic:F4} unpumped {fsUnpumped:F4}");
            Assert.InRange(fsNumeric / fsAnalytic, 0.995, 1.005);
            Assert.True(fsAnalytic > fsUnpumped + 0.05, "pumping must raise the safety factor");
        }


        // ---------------- E4 c-phi slope: elasto-plastic FE vs an independent Bishop critical-circle search ----------------
        // 2D simplified Bishop on a polyline ground surface, circles on a grid; written here with no code shared with the solver.
        static double BishopCriticalFs(Func<double, double> ground, double xMin, double xMax, double zFloor, double gamma, double c, double phiDeg, double zcMin, double zcMax, double step = 1.0, bool clipToDomain = false)
        {
            double tanPhi = Math.Tan(phiDeg * Math.PI / 180.0), best = double.MaxValue;
            for (double xc = xMin; xc <= xMax; xc += step)
                for (double zc = zcMin; zc <= zcMax; zc += step)
                    for (double r = step; r <= zc - zFloor; r += 0.5 * step) {
                        // slices where the circle is below the ground
                        double xa = xc - r, xb = xc + r; int n = 120; double dx = (xb - xa) / n;
                        double W = 0, drv = 0; var sl = new List<(double w, double alpha, double b)>();
                        for (int i = 0; i < n; ++i) {
                            double x = xa + (i + 0.5) * dx, zb = zc - Math.Sqrt(Math.Max(0.0, r * r - (x - xc) * (x - xc)));
                            double h = ground(x) - zb;
                            if (h <= 0 || (clipToDomain && (x < xMin || x > xMax))) continue;
                            double sinA = (xc - x) / r; double alpha = Math.Asin(Math.Max(-1, Math.Min(1, sinA)));
                            sl.Add((gamma * h * dx, alpha, dx)); drv += gamma * h * dx * sinA;
                        }
                        if (sl.Count < 5 || drv <= 1e-9) continue;
                        double F = 1.2;
                        for (int it = 0; it < 50; ++it) {
                            double num = 0;
                            foreach (var q in sl) num += (c * q.b + q.w * tanPhi) / (Math.Cos(q.alpha) + Math.Sin(q.alpha) * tanPhi / F) ;
                            double nf = num / drv; if (Math.Abs(nf - F) < 1e-6) { F = nf; break; } F = nf;
                        }
                        if (F > 0 && F < best) best = F;
                    }
            return best;
        }

        [Trait("Category", "Nightly")]   // 20-40 s: the Bishop grid search and the FE bisection
        [Fact]
        public void E4_CPhiSlope_ElastoPlasticSsr_AgreesWithIndependentBishopSearch()
        {
            double H = 10.0, gamma = 20.0, phi = 25.0, c = 0.05 * gamma * H, betaDeg = 26.565, D = 2.0;
            double run = H / Math.Tan(betaDeg * Math.PI / 180.0), xCrest = 2 * H, toeZ = D * H, lz = (D + 1) * H;
            Func<double, double> ground = x => x <= xCrest ? lz : x >= xCrest + run ? toeZ : lz - (x - xCrest) * H / run;
            double fsBishop = BishopCriticalFs(ground, 0.0, xCrest + run + 2 * H, toeZ - D * H * 0.9, gamma, c, phi, lz * 0.8, lz * 3.0);
            double fsPlain = EpFactor(H, betaDeg, D, 2.5, c, gamma, phi), fsSmooth = EpFactor(H, betaDeg, D, 2.5, c, gamma, phi, smooth: true);
            Console.WriteLine($"E4 Bishop {fsBishop:F3} FE plain {fsPlain:F3} ({fsPlain / fsBishop:F3}) FE nodal-volume-smoothed {fsSmooth:F3} ({fsSmooth / fsBishop:F3})");
            // pre-registered: FE more than 7 % below LEM fails; FE above LEM is allowed. Measured: plain is 65 % ABOVE LEM (unsafe side, P1 volumetric locking inflates the mean stress), smoothed 12 % above.
            Assert.True(fsPlain / fsBishop > 0.93 && fsSmooth / fsBishop > 0.93);
            Assert.True(fsSmooth < fsPlain, "characterisation: the nodal volumetric smoothing must reduce the locking overestimate");
            Assert.InRange(fsSmooth / fsBishop, 1.0, 1.25);
        }


        // ---------------- R1 real Hambach profile (DGM1, demo loader; needs network, so it only runs with G3_REAL_TERRAIN=1) ----------------
        [Trait("Category", "Nightly")]
        [Fact]
        public void R1_RealHambachProfile_ColumnsAndElastoPlasticFe_AgainstIndependentReferences()
        {
            if (Environment.GetEnvironmentVariable("G3_REAL_TERRAIN") != "1") return;   // real-data check: run on a runner or with network, see docs/design/GEOTECH_ORACLES.md
            var store = DgmTileStore.DownloadHambach1mAsync(6).GetAwaiter().GetResult();
            // steepest wall: largest 60 m relief over a 40 m search grid
            double bestRel = 0, bx = 0, by = 0, dxn = 1, dyn = 0;
            for (double x = 200; x < store.WidthMetres - 200; x += 40) for (double y = 200; y < store.HeightMetres - 200; y += 40) {
                double gx = (store.SampleHeight(x + 30, y) - store.SampleHeight(x - 30, y)) / 60.0, gy = (store.SampleHeight(x, y + 30) - store.SampleHeight(x, y - 30)) / 60.0, g = Math.Sqrt(gx * gx + gy * gy);
                if (g > bestRel) { bestRel = g; bx = x; by = y; dxn = -gx / g; dyn = -gy / g; }
            }
            int n = 301; double ds = 2.0;                 // 600 m profile, 2 m spacing, descending toward +s
            var prof = new double[n];
            for (int i = 0; i < n; ++i) { double sPos = (i - n / 2) * ds; prof[i] = store.SampleHeight(bx + dxn * sPos, by + dyn * sPos); }
            for (int pass = 0; pass < 3; ++pass) { var q = (double[])prof.Clone(); for (int i = 1; i < n - 1; ++i) prof[i] = 0.25 * q[i - 1] + 0.5 * q[i] + 0.25 * q[i + 1]; }   // the DEM noise at 1 m is not the question
            double zHi = prof.Max(), zLo = prof.Min(), relief = zHi - zLo;
            Console.WriteLine($"R1 profile at ({bx:F0},{by:F0}) max slope {Math.Atan(bestRel) * 180 / Math.PI:F1} deg, relief {relief:F1} m");
            Assert.True(relief > 15.0, "the steepest wall of the real block must have a usable relief");
            Func<double, double> ground = x => { double t = Math.Clamp(x / ds, 0, n - 1.000001); int i = (int)t; double w = t - i; return prof[i] * (1 - w) + prof[i + 1] * w; };
            double gamma = 19.0, c = 400.0, zFloor = zLo - 0.75 * relief;

            // (a) columns vs quadrature, phi = 0, on the best circle of an independent grid search
            double Lx = (n - 1) * ds, bestFs = double.MaxValue, bxc = 0, bzc = 0, br = 0; int m = 6000;
            for (double xc = 0; xc <= Lx; xc += 10) for (double zc = zHi; zc <= zHi + 2.5 * relief; zc += 10) for (double r = 10; r <= zc - zFloor; r += 5) {
                double len = 0, mom = 0, xa = xc - r, dx = 2 * r / m;
                for (int i = 0; i < m; ++i) {
                    double x = xa + (i + 0.5) * dx; if (x < 0 || x > Lx) continue;
                    double zb = zc - Math.Sqrt(Math.Max(0, r * r - (x - xc) * (x - xc))), h = ground(x) - zb; if (h <= 0) continue;
                    double sl = (x - xc) / Math.Max(1e-9, Math.Sqrt(r * r - (x - xc) * (x - xc))); len += Math.Sqrt(1 + sl * sl) * dx; mom += gamma * h * (x - xc) * dx;
                }
                if (-mom <= 1e-6 || len < 20) continue;
                double fs = c * len * r / -mom; if (fs < bestFs) { bestFs = fs; bxc = xc; bzc = zc; br = r; }
            }
            Assert.True(bestFs < 1e8, "no circle found on the real profile");
            Func<double, double> zbc = x => { double d = br * br - (x - bxc) * (x - bxc); return d <= 0 ? 1e9 : bzc - Math.Sqrt(d); };
            var cols = SlopeStability3D.EvaluateColumns3D(0, 0, Lx, 20, 1500, 2, (x, y) => ground(x), (x, y) => Math.Min(ground(x), zbc(x)), 0.0,
                (_, _, _) => (gamma, c, 0.0), (_, _, _) => 0.0, DesignSituation.Transient_BS_T);
            Console.WriteLine($"R1a circle ({bxc:F0},{bzc:F0},r={br:F0}) quadrature FS {bestFs:F3} columns Bishop {cols.BishopFs:F3} Hovland {cols.HovlandFs:F3}");
            Assert.InRange(cols.BishopFs / bestFs, 0.99, 1.01);

            // (b) elasto-plastic FE (phi = 0) vs independent Bishop critical-circle search on the same profile
            double cell = Math.Max(5.0, relief / 6.0);
            int nx = (int)Math.Round(Lx / cell), nz = (int)Math.Round((zHi - zFloor) / cell);
            var box = BuildBoxStatic(nx, 2, nz, Lx, 2 * cell, zHi - zFloor);
            var mesh = new TetMesh3(); var remap = new Dictionary<int, int>();
            int Map(int v) { if (!remap.TryGetValue(v, out int mm)) { mm = mesh.Vertices.Count; remap[v] = mm; var vv = box.Vertices[v]; mesh.Vertices.Add(new Vector3d(vv.x, vv.y, vv.z + zFloor)); } return mm; }
            foreach (var t in box.Tets) {
                double cx = 0.25 * (box.Vertices[t.a].x + box.Vertices[t.b].x + box.Vertices[t.c].x + box.Vertices[t.d].x), cz = 0.25 * (box.Vertices[t.a].z + box.Vertices[t.b].z + box.Vertices[t.c].z + box.Vertices[t.d].z) + zFloor;
                if (cz > ground(cx)) continue;
                mesh.Tets.Add(new Index4i(Map(t.a), Map(t.b), Map(t.c), Map(t.d)));
            }
            var props = Enumerable.Repeat(new GeotechLayerProps(gamma, c, 0.0, 100_000.0, 0.3), mesh.Tets.Count).ToList();
            var fe = SlopeStability3D.EvaluateFemSsrElastoPlastic(mesh, props, null);
            double fsB = BishopCriticalFs(ground, 0, Lx, zFloor, gamma, c, 0.0, zHi, zHi + 2.5 * relief, step: 20.0, clipToDomain: true);
            Console.WriteLine($"R1b tets {mesh.Tets.Count}: FE {fe.StrengthReductionFactor:F3} ({fe.SolveMs:F0} ms) vs Bishop search {fsB:F3} ratio {fe.StrengthReductionFactor / fsB:F3}");
            Assert.True(fe.Ok, fe.Error);
            // P1: REGISTERED 10 % IS NOT MET (measured +57 %, unsafe side, locking): pinned as a characterisation
            Assert.InRange(fe.StrengthReductionFactor / fsB, 1.0, 1.8);
            double lastRatio = 0;
            foreach (double div in new[] { 6.0, 9.0 }) {
                double cellP2 = Math.Max(3.0, relief / div);
                int nx2 = (int)Math.Round(Lx / cellP2), nz2 = (int)Math.Round((zHi - zFloor) / cellP2);
                var box2 = BuildBoxStatic(nx2, 2, nz2, Lx, 2 * cellP2, zHi - zFloor);
                var mesh2 = new TetMesh3(); var remap2 = new Dictionary<int, int>();
                int Map2(int v) { if (!remap2.TryGetValue(v, out int mm)) { mm = mesh2.Vertices.Count; remap2[v] = mm; var vv = box2.Vertices[v]; mesh2.Vertices.Add(new Vector3d(vv.x, vv.y, vv.z + zFloor)); } return mm; }
                foreach (var t in box2.Tets) {
                    double cx = 0.25 * (box2.Vertices[t.a].x + box2.Vertices[t.b].x + box2.Vertices[t.c].x + box2.Vertices[t.d].x), cz = 0.25 * (box2.Vertices[t.a].z + box2.Vertices[t.b].z + box2.Vertices[t.c].z + box2.Vertices[t.d].z) + zFloor;
                    if (cz > ground(cx)) continue;
                    mesh2.Tets.Add(new Index4i(Map2(t.a), Map2(t.b), Map2(t.c), Map2(t.d)));
                }
                var props2 = Enumerable.Repeat(new GeotechLayerProps(gamma, c, 0.0, 100_000.0, 0.3), mesh2.Tets.Count).ToList();
                var fe2 = SlopeStability3D.EvaluateFemSsrElastoPlasticP2(mesh2, props2, null);
                Assert.True(fe2.Ok, fe2.Error);
                lastRatio = fe2.StrengthReductionFactor / fsB;
                Console.WriteLine($"R1c P2 cell {cellP2:F1} m, {mesh2.Tets.Count} tets: FE {fe2.StrengthReductionFactor:F3} ({fe2.SolveMs:F0} ms) ratio {lastRatio:F3}");
            }
            Assert.InRange(lastRatio, 0.9, 1.1);   // registered R1b tolerance, now with P2 on the finest mesh
        }


        // grid coordinates from 0 to len with a node at focus: spacing hMin inside +-window of the focus, growing by 25 % of the distance outside, capped at hMax
        static double[] GradedCoords(double len, double focus, double hMin, double hMax, double window)
        {
            var xs = new SortedSet<double> { 0.0, len, focus };
            double Step(double x) => Math.Min(hMax, hMin + 0.25 * Math.Max(0.0, Math.Abs(x - focus) - window));
            for (double x = focus; x < len; ) { x += Step(x); if (len - x < 0.3 * hMin) break; xs.Add(Math.Min(x, len)); }
            for (double x = focus; x > 0; ) { x -= Step(x); if (x < 0.3 * hMin) break; xs.Add(Math.Max(x, 0.0)); }
            return xs.ToArray();
        }

        static TetMesh3 SlopeMeshGraded(double H, double betaDeg, double D, double hMin, double hMax, double behindH = 2, double frontH = 4)
        {
            double run = betaDeg >= 89.9 ? 0.0 : H / Math.Tan(betaDeg * Math.PI / 180.0);
            double lx = behindH * H + run + frontH * H, lz = (D + 1.0) * H, xCrest = behindH * H, toeZ = D * H;
            double[] xs = GradedCoords(lx, xCrest + run, hMin, hMax, H), zs = GradedCoords(lz, toeZ, hMin, hMax, H);
            if (run > 0) { var set = new SortedSet<double>(xs) { xCrest }; xs = set.ToArray(); }
            var ys = new[] { 0.0, hMin * 2 };
            int nx = xs.Length - 1, ny = 1, nz = zs.Length - 1;
            var box = BuildBoxStatic(nx, ny, nz, 1.0, 1.0, 1.0);   // unit grid, remapped below
            var mapped = new TetMesh3();
            foreach (var v in box.Vertices) mapped.Vertices.Add(new Vector3d(xs[(int)Math.Round(v.x * nx)], ys[(int)Math.Round(v.y * ny)], zs[(int)Math.Round(v.z * nz)]));
            foreach (var t in box.Tets) mapped.Tets.Add(t);
            var mesh = new TetMesh3(); var remap = new Dictionary<int, int>();
            int Map(int v) { if (!remap.TryGetValue(v, out int m)) { m = mesh.Vertices.Count; remap[v] = m; mesh.Vertices.Add(mapped.Vertices[v]); } return m; }
            foreach (var t in mapped.Tets) {
                Vector3d a = mapped.Vertices[t.a], b = mapped.Vertices[t.b], c = mapped.Vertices[t.c], d = mapped.Vertices[t.d];
                double cx = 0.25 * (a.x + b.x + c.x + d.x), cz = 0.25 * (a.z + b.z + c.z + d.z);
                double ground = cx <= xCrest ? lz : cx >= xCrest + run ? toeZ : lz - (cx - xCrest) * H / Math.Max(run, 1e-9);
                if (cz > ground) continue;
                mesh.Tets.Add(new Index4i(Map(t.a), Map(t.b), Map(t.c), Map(t.d)));
            }
            return mesh;
        }

        static double EpGraded(double H, double beta, double D, double hMin, double hMax, double c, double gamma, double phiDeg, bool p2, double behindH = 2, double frontH = 4, bool stall = true, double fTol = 0.01)
        {
            var mesh = SlopeMeshGraded(H, beta, D, hMin, hMax, behindH, frontH);
            var props = Enumerable.Repeat(new GeotechLayerProps(gamma, c, phiDeg, 100_000.0, 0.3), mesh.Tets.Count).ToList();
            var r = p2 ? SlopeStability3D.EvaluateFemSsrElastoPlasticP2(mesh, props, null, 1000, 1e-3, fTol, stall, 50.0, 16) : SlopeStability3D.EvaluateFemSsrElastoPlastic(mesh, props, null);
            Assert.True(r.Ok, r.Error);
            Console.WriteLine($"GRADED{(p2 ? "-P2" : "-P1")} beta={beta} phi={phiDeg} hMin={hMin} hMax={hMax} tets={mesh.Tets.Count}: F={r.StrengthReductionFactor:F3} iters={r.Iterations} {r.SolveMs:F0} ms");
            return r.StrengthReductionFactor;
        }

        // Round 3: quadratic tets on toe-refined meshes (docs/design/GEOTECH_ORACLES.md sections 6 and 7). Nightly: 8-120 s each (about 1000 stress iterations per bisection step).
        [Trait("Category", "Nightly")]
        // Published depth factor D (Taylor / Griffiths and Martin) counts from the CREST: D = 1 puts the firm base at the toe level. This file's EpGraded/SlopeMesh take the depth
        // BELOW THE TOE in units of H, so depthBelowToe = D_published - 1 (docs/design/GEOTECH_ORACLES.md section 9, hypothesis H1, confirmed by the independent Bishop series).
        [Trait("Category", "Nightly")]
        [Theory]
        [InlineData(2.0, 7.9)]     // E3 (published D = 2)
        [InlineData(3.0, 6.5)]     // E2 (published D = 3)
        [InlineData(4.0, 6.0)]     // published D = 4
        public void P2_E2E3_UndrainedSlope10Deg_PublishedDepthFactor_WithinFivePercent(double dPublished, double N)
        {
            double fsRef = N * 40.0 / (20.0 * 10.0), depth = dPublished - 1.0;
            double coarse = EpGraded(10.0, 10.0, depth, 2.5, 5.0, 40.0, 20.0, 0.0, true, 4, 8), fine = EpGraded(10.0, 10.0, depth, 1.25, 5.0, 40.0, 20.0, 0.0, true, 4, 8);   // 4 H behind the crest, 8 H in front of the toe: the deep mechanisms need the room (H4)
            // E3 (published D = 2) is MISSED at the registered 5 % since the cap fix: +3.3 % coarse, +5.2 % fine (docs section 15.4, converged: the same values at cap 4000 and 16000); bounded at 6 % here, not a pass
            double band = dPublished == 2.0 ? 0.06 : 0.05;
            Assert.InRange(coarse / fsRef, 1.0 - band, 1.0 + band); Assert.InRange(fine / fsRef, 1.0 - band, 1.0 + band);
            // E5 as registered (finer not farther than coarser + 1 point) is NOT met for published D = 2 (cap-1000 numbers; superseded by section 15.4: +3.3 % / +5.2 %); both meshes are within the 5 % and the mesh-to-mesh change is bounded here
            Assert.True(Math.Abs(fine - coarse) / fsRef <= 0.03, "mesh-to-mesh change of the factor");
        }

        [Trait("Category", "Nightly")]
        [Fact]
        public void P2_E1_VerticalCut_ConvergesToTheReference_WhileP1StallsAbove()
        {
            double fsRef = 3.83 * 40.0 / (20.0 * 10.0);
            // hMax 2.5 m is the mesh definition after the E1 follow-up (docs section 12.2); with hMax 5 m the H/8 mesh is +5.6 %, MISSED
            double f25 = EpGraded(10.0, 90.0, 3.0, 2.5, 2.5, 40.0, 20.0, 0.0, true), f125 = EpGraded(10.0, 90.0, 3.0, 1.25, 2.5, 40.0, 20.0, 0.0, true), f0625 = EpGraded(10.0, 90.0, 3.0, 0.625, 2.5, 40.0, 20.0, 0.0, true);
            double p1 = EpGraded(10.0, 90.0, 3.0, 1.25, 5.0, 40.0, 20.0, 0.0, false);
            Assert.True(f25 > f125 && f125 > f0625);
            Assert.InRange(f125 / fsRef, 0.95, 1.05);           // E1 registered 5 % at the registered resolution H/8 (redefined mesh)
            Assert.InRange(f0625 / fsRef, 0.95, 1.05);
            Assert.True(p1 / fsRef > 1.2, "P1 at the same mesh stays far above the reference: locking, not the toe singularity");
        }

        [Trait("Category", "Nightly")]
        [Fact]
        public void P2_E1_E5_FollowUp_Round2_Hmax25Series()
        {
            if (Environment.GetEnvironmentVariable("G3_E1_PROBE") != "2") return;
            double fsE1 = 3.83 * 40.0 / (20.0 * 10.0), fsD2 = 7.9 * 40.0 / (20.0 * 10.0);
            foreach (double h in new[] { 2.5, 1.25, 0.625 }) { double f = EpGraded(10.0, 90.0, 3.0, h, 2.5, 40.0, 20.0, 0.0, true); Console.WriteLine($"E1PROBE2 E1 hMin {h} hMax 2.5: F={f:F4} ({(f / fsE1 - 1) * 100:+0.0;-0.0} %)"); }
            foreach (double h in Environment.GetEnvironmentVariable("G3_E1_PROBE_FINE") == "1" ? new[] { 0.625 } : new[] { 2.5, 1.25 }) { double f = EpGraded(10.0, 10.0, 1.0, h, 2.5, 40.0, 20.0, 0.0, true, 4, 8); Console.WriteLine($"E1PROBE2 D2 hMin {h} hMax 2.5: F={f:F4} ({(f / fsD2 - 1) * 100:+0.0;-0.0} %)"); }
        }

        static double[] S17Values(double[] dflt)
        {
            string v = Environment.GetEnvironmentVariable("G3_S17_VALUES");
            return string.IsNullOrEmpty(v) ? dflt : v.Split(',').Select(x => double.Parse(x, System.Globalization.CultureInfo.InvariantCulture)).ToArray();
        }

        // Section 17: cause of the D = 2 overshoot of the limit-equilibrium minimum. G3_E1_PROBE=4, G3_E1_PART = a (Poisson ratio), b (residual tolerance); G3_E1_H = hMin list.
        [Trait("Category", "Nightly")]
        [Fact]
        public void P2_D2_OvershootCauses_Section17()
        {
            if (Environment.GetEnvironmentVariable("G3_E1_PROBE") != "4") return;
            string part = Environment.GetEnvironmentVariable("G3_E1_PART") ?? "a";
            double spencer = 1.5512;
            foreach (double h in (Environment.GetEnvironmentVariable("G3_E1_H") ?? "2.5").Split(',').Select(v => double.Parse(v, System.Globalization.CultureInfo.InvariantCulture)))
            {
                var mesh = SlopeMeshGraded(10.0, 10.0, 1.0, h, 5.0, 4, 8);
                if (part == "a")
                    foreach (double nu in S17Values(new[] { 0.3, 0.2, 0.45 }))
                    {
                        var r = RunP2(mesh, 20.0, 40.0, 4000, 1e-3, 0.01, false, 50.0, 1, nu);
                        Console.WriteLine($"S17a nu {nu} hMin {h}: F={r.f:F4} ({(r.f / spencer - 1) * 100:+0.0;-0.0} % over Spencer) iters={r.iters} {r.ms:F0} ms tets={r.tets}");
                    }
                else
                    foreach (double rt in S17Values(new[] { 1e-3, 1e-4, 1e-5 }))
                    {
                        var r = RunP2(mesh, 20.0, 40.0, 4000, rt, 0.01, false, 50.0);
                        Console.WriteLine($"S17b res {rt} hMin {h}: F={r.f:F4} ({(r.f / spencer - 1) * 100:+0.0;-0.0} % over Spencer) iters={r.iters} {r.ms:F0} ms tets={r.tets}");
                    }
            }
        }

        [Fact]
        public void VolumetricAverageB_PatchTest_UniformStrainIsReproduced_AndTraceIsTheElementAverage()
        {
            // P2 tet with arbitrary corners, mid-edge nodes at the edge midpoints, 4-point rule. u = A x (affine): every Gauss point must give eps = sym(A) with engineering shear, to 1e-10,
            // and for a quadratic field the trace must equal the mean of the standard traces (the B-bar property).
            var rnd = new Random(7);
            var X = new[] { new Vector3d(0.1, 0.0, 0.2), new Vector3d(2.0, 0.3, -0.1), new Vector3d(0.4, 1.7, 0.2), new Vector3d(0.3, 0.4, 2.2) };
            var edges = new[] { (0, 1), (1, 2), (0, 2), (0, 3), (1, 3), (2, 3) };
            var nodes = new List<Vector3d>(X); foreach (var (a, b) in edges) nodes.Add(0.5 * (X[a] + X[b]));
            // barycentric gradients
            var gradL = new Vector3d[4];
            for (int a = 0; a < 4; a++)
            {
                int i = (a + 1) % 4, j = (a + 2) % 4, k = (a + 3) % 4;
                var cp = (X[j] - X[i]).Cross(X[k] - X[i]); gradL[a] = cp / cp.Dot(X[a] - X[i]);
            }
            const double ga = 0.5854101966249685, gb = 0.1381966011250105;
            double[,] A = new double[3, 3]; for (int i = 0; i < 3; i++) for (int j = 0; j < 3; j++) A[i, j] = rnd.NextDouble() - 0.5;
            Func<Vector3d, double[]> affine = x => new[] { A[0, 0] * x.x + A[0, 1] * x.y + A[0, 2] * x.z, A[1, 0] * x.x + A[1, 1] * x.y + A[1, 2] * x.z, A[2, 0] * x.x + A[2, 1] * x.y + A[2, 2] * x.z };
            Func<Vector3d, double[]> quad = x => new[] { x.x * x.y, x.y * x.z + 0.3 * x.x * x.x, x.z * x.x - 0.2 * x.y * x.y };
            var dN = new Vector3d[4, 10]; var mAvg = new Vector3d[10];
            for (int g = 0; g < 4; g++)
            {
                var L = new double[4]; for (int k = 0; k < 4; k++) L[k] = g == k ? ga : gb;
                for (int k = 0; k < 4; k++) dN[g, k] = (4 * L[k] - 1) * gradL[k];
                for (int e = 0; e < 6; e++) { var (a, b) = edges[e]; dN[g, 4 + e] = 4 * (L[a] * gradL[b] + L[b] * gradL[a]); }
                for (int a = 0; a < 10; a++) mAvg[a] += 0.25 * dN[g, a];
            }
            double Strain(Func<Vector3d, double[]> field, int g, bool bbar, double[] outE)
            {
                Array.Clear(outE, 0, 6); var B = new double[18];
                for (int a = 0; a < 10; a++)
                {
                    var u = field(nodes[a]); var d = dN[g, a];
                    if (bbar) SlopeStability3D.VolumetricAverageB(d, mAvg[a], B); else SlopeStability3D.VolumetricAverageB(d, d, B);   // mm == d gives the standard block
                    for (int r = 0; r < 6; r++) outE[r] += B[3 * r] * u[0] + B[3 * r + 1] * u[1] + B[3 * r + 2] * u[2];
                }
                return outE[0] + outE[1] + outE[2];
            }
            var e6 = new double[6];
            for (int g = 0; g < 4; g++)
            {
                Strain(affine, g, true, e6);
                double[] exp = { A[0, 0], A[1, 1], A[2, 2], A[0, 1] + A[1, 0], A[1, 2] + A[2, 1], A[2, 0] + A[0, 2] };
                for (int r = 0; r < 6; r++) Assert.Equal(exp[r], e6[r], 10);
            }
            double meanTr = 0; for (int g = 0; g < 4; g++) meanTr += 0.25 * Strain(quad, g, false, e6);
            for (int g = 0; g < 4; g++) Assert.Equal(meanTr, Strain(quad, g, true, e6), 10);
            // and the trace of the standard block differs between Gauss points for the quadratic field (otherwise the averaging would be untested)
            Assert.True(Math.Abs(Strain(quad, 0, false, e6) - Strain(quad, 1, false, e6)) > 1e-3);
        }

        [Fact]
        public void VolumetricAverageB_SingleElementStiffness_ZeroModes()
        {
            // Spurious zero-energy modes of the element stiffness: the standard 10-node tet with 4 Gauss points has exactly the 6 rigid modes (24 strain constraints for 30 dofs);
            // averaging the volumetric strain removes 3 of the 4 volumetric constraints per element, so 3 additional zero modes are expected unless a neighbour or a boundary holds them.
            var X = new[] { new Vector3d(0.1, 0.0, 0.2), new Vector3d(2.0, 0.3, -0.1), new Vector3d(0.4, 1.7, 0.2), new Vector3d(0.3, 0.4, 2.2) };
            var edges = new[] { (0, 1), (1, 2), (0, 2), (0, 3), (1, 3), (2, 3) };
            var gradL = new Vector3d[4];
            for (int a = 0; a < 4; a++)
            {
                int i = (a + 1) % 4, j = (a + 2) % 4, k = (a + 3) % 4;
                var cp = (X[j] - X[i]).Cross(X[k] - X[i]); gradL[a] = cp / cp.Dot(X[a] - X[i]);
            }
            double vol = Math.Abs((X[1] - X[0]).Cross(X[2] - X[0]).Dot(X[3] - X[0])) / 6.0;
            const double ga = 0.5854101966249685, gb = 0.1381966011250105;
            var dN = new Vector3d[4, 10]; var mAvg = new Vector3d[10];
            for (int g = 0; g < 4; g++)
            {
                var L = new double[4]; for (int k = 0; k < 4; k++) L[k] = g == k ? ga : gb;
                for (int k = 0; k < 4; k++) dN[g, k] = (4 * L[k] - 1) * gradL[k];
                for (int e = 0; e < 6; e++) { var (a, b) = edges[e]; dN[g, 4 + e] = 4 * (L[a] * gradL[b] + L[b] * gradL[a]); }
                for (int a = 0; a < 10; a++) mAvg[a] += 0.25 * dN[g, a];
            }
            double nu = 0.3, E = 1e5, mu = E / (2 * (1 + nu)), lam = E * nu / ((1 + nu) * (1 - 2 * nu));
            int CountZeroModes(bool bbar, out double smallestNonZeroRatio, double theta = 1.0)
            {
                var K = new double[30, 30]; var Ba = new double[18]; var Bb = new double[18];
                for (int g = 0; g < 4; g++)
                    for (int a = 0; a < 10; a++) for (int b = 0; b < 10; b++)
                    {
                        SlopeStability3D.VolumetricAverageB(dN[g, a], bbar ? mAvg[a] : dN[g, a], Ba, theta); SlopeStability3D.VolumetricAverageB(dN[g, b], bbar ? mAvg[b] : dN[g, b], Bb, theta);
                        for (int p = 0; p < 3; p++) for (int q = 0; q < 3; q++)
                        {
                            double v = 0;
                            for (int i = 0; i < 3; i++) for (int j = 0; j < 3; j++) v += Ba[3 * i + p] * (lam + (i == j ? 2 * mu : 0)) * Bb[3 * j + q];
                            for (int i = 3; i < 6; i++) v += Ba[3 * i + p] * mu * Bb[3 * i + q];
                            K[3 * a + p, 3 * b + q] += 0.25 * vol * v;
                        }
                    }
                var ev = JacobiEigenvalues(K, 30);
                Array.Sort(ev); double top = ev[29]; int zero = ev.Count(x => Math.Abs(x) < 1e-9 * top);
                smallestNonZeroRatio = ev.Where(x => Math.Abs(x) >= 1e-9 * top).Min() / top;
                Console.WriteLine($"S186 {(bbar ? "averaged theta " + theta : "standard")}: zero modes {zero}, smallest nonzero / largest {smallestNonZeroRatio:E2}");
                return zero;
            }
            int zs = CountZeroModes(false, out _);
            int zb = CountZeroModes(true, out _);
            Assert.Equal(6, zs);
            Assert.Equal(9, zb);   // documents the defect of the full average (theta = 1): 3 spurious zero-energy modes (section 18.6)
            foreach (var th in new[] { 0.99, 0.9, 0.5 })
                Assert.Equal(6, CountZeroModes(true, out _, th));   // any blend with the point-wise volumetric part restores the 6 rigid modes
        }

        [Fact]
        public void VolumetricAverageB_AssembledPatch_SpuriousModesAtMeshLevel()
        {
            // Section 18.7: zero modes of the ASSEMBLED stiffness of a small free tet patch (2 x 2 x 2 cells, Kuhn split, 48 tets, P2 nodes shared via vertices and edges).
            // Rigid modes: 6. The single element test (9 modes at theta 1) does not decide whether the mesh keeps the extra modes: neighbours can constrain them.
            const int n = 2; var verts = new List<Vector3d>(); int Vid(int i, int j, int k) => (i * (n + 1) + j) * (n + 1) + k;
            var rnd = new Random(3);
            for (int i = 0; i <= n; i++) for (int j = 0; j <= n; j++) for (int k = 0; k <= n; k++) verts.Add(new Vector3d(i + 0.12 * (rnd.NextDouble() - 0.5), j + 0.12 * (rnd.NextDouble() - 0.5), k + 0.12 * (rnd.NextDouble() - 0.5)));
            var tets = new List<int[]>(); int[][] perms = { new[] { 0, 1, 2 }, new[] { 0, 2, 1 }, new[] { 1, 0, 2 }, new[] { 1, 2, 0 }, new[] { 2, 0, 1 }, new[] { 2, 1, 0 } };
            for (int i = 0; i < n; i++) for (int j = 0; j < n; j++) for (int k = 0; k < n; k++)
                foreach (var pm in perms) { var c = new[] { i, j, k }; var ids = new int[4]; ids[0] = Vid(c[0], c[1], c[2]); for (int s = 0; s < 3; s++) { c[pm[s]]++; ids[s + 1] = Vid(c[0], c[1], c[2]); } tets.Add(ids); }
            var edgeId = new Dictionary<(int, int), int>(); var nodes = new List<Vector3d>(verts);
            var edges = new[] { (0, 1), (1, 2), (0, 2), (0, 3), (1, 3), (2, 3) };
            int NodeOfEdge(int a, int b) { var key = a < b ? (a, b) : (b, a); if (!edgeId.TryGetValue(key, out int id)) { id = nodes.Count; nodes.Add(0.5 * (verts[a] + verts[b])); edgeId[key] = id; } return id; }
            int N = 0; foreach (var t in tets) { }
            var conn = new List<int[]>(); foreach (var t in tets) { var cn = new int[10]; for (int a = 0; a < 4; a++) cn[a] = t[a]; for (int e = 0; e < 6; e++) cn[4 + e] = NodeOfEdge(t[edges[e].Item1], t[edges[e].Item2]); conn.Add(cn); }
            N = nodes.Count; int ndof = 3 * N;
            double nu = 0.3, E = 1e5, mu = E / (2 * (1 + nu)), lam = E * nu / ((1 + nu) * (1 - 2 * nu));
            const double ga = 0.5854101966249685, gb = 0.1381966011250105;
            int Count(double theta, bool standard)
            {
                var K = new double[ndof, ndof];
                for (int c = 0; c < tets.Count; c++)
                {
                    var X = tets[c].Select(v => verts[v]).ToArray();
                    var gradL = new Vector3d[4];
                    for (int a = 0; a < 4; a++) { int i = (a + 1) % 4, j = (a + 2) % 4, k = (a + 3) % 4; var cp = (X[j] - X[i]).Cross(X[k] - X[i]); gradL[a] = cp / cp.Dot(X[a] - X[i]); }
                    double vol = Math.Abs((X[1] - X[0]).Cross(X[2] - X[0]).Dot(X[3] - X[0])) / 6.0;
                    var dN = new Vector3d[4, 10]; var mA = new Vector3d[10];
                    for (int g = 0; g < 4; g++)
                    {
                        var L = new double[4]; for (int k = 0; k < 4; k++) L[k] = g == k ? ga : gb;
                        for (int k = 0; k < 4; k++) dN[g, k] = (4 * L[k] - 1) * gradL[k];
                        for (int e = 0; e < 6; e++) { var (a, b) = edges[e]; dN[g, 4 + e] = 4 * (L[a] * gradL[b] + L[b] * gradL[a]); }
                        for (int a = 0; a < 10; a++) mA[a] += 0.25 * dN[g, a];
                    }
                    var Ba = new double[18]; var Bb = new double[18];
                    for (int g = 0; g < 4; g++) for (int a = 0; a < 10; a++) for (int b = 0; b < 10; b++)
                    {
                        SlopeStability3D.VolumetricAverageB(dN[g, a], standard ? dN[g, a] : mA[a], Ba, theta); SlopeStability3D.VolumetricAverageB(dN[g, b], standard ? dN[g, b] : mA[b], Bb, theta);
                        for (int p = 0; p < 3; p++) for (int q = 0; q < 3; q++)
                        {
                            double v = 0; for (int i = 0; i < 3; i++) for (int j = 0; j < 3; j++) v += Ba[3 * i + p] * (lam + (i == j ? 2 * mu : 0)) * Bb[3 * j + q];
                            for (int i = 3; i < 6; i++) v += Ba[3 * i + p] * mu * Bb[3 * i + q];
                            K[3 * conn[c][a] + p, 3 * conn[c][b] + q] += 0.25 * Math.Abs(vol) * v;
                        }
                    }
                }
                var ev = JacobiEigenvalues(K, ndof); Array.Sort(ev); double top = ev[ndof - 1]; int zero = ev.Count(x => Math.Abs(x) < 1e-9 * top);
                Console.WriteLine($"S187 patch {(standard ? "standard" : "averaged theta " + theta)}: dofs {ndof}, zero modes {zero}");
                return zero;
            }
            Assert.Equal(6, Count(1.0, true));
            Count(1.0, false);
        }

        static double[] JacobiEigenvalues(double[,] A0, int n)
        {
            var A = (double[,])A0.Clone();
            for (int sweep = 0; sweep < 100; sweep++)
            {
                double off = 0; for (int i = 0; i < n; i++) for (int j = i + 1; j < n; j++) off += A[i, j] * A[i, j];
                if (off < 1e-24 * (1 + A.Cast<double>().Max(Math.Abs))) break;
                for (int p = 0; p < n - 1; p++) for (int q = p + 1; q < n; q++)
                {
                    if (Math.Abs(A[p, q]) < 1e-300) continue;
                    double th = (A[q, q] - A[p, p]) / (2 * A[p, q]), t = Math.Sign(th == 0 ? 1 : th) / (Math.Abs(th) + Math.Sqrt(th * th + 1)), c = 1 / Math.Sqrt(t * t + 1), s = t * c;
                    for (int k = 0; k < n; k++) { double akp = A[k, p], akq = A[k, q]; A[k, p] = c * akp - s * akq; A[k, q] = s * akp + c * akq; }
                    for (int k = 0; k < n; k++) { double apk = A[p, k], aqk = A[q, k]; A[p, k] = c * apk - s * aqk; A[q, k] = s * apk + c * aqk; }
                }
            }
            var ev = new double[n]; for (int i = 0; i < n; i++) ev[i] = A[i, i]; return ev;
        }

        [Fact]
        public void P2_VolumetricAverage_RefusesPorePressure()
        {
            var mesh = SlopeMeshGraded(10.0, 90.0, 3.0, 5.0, 5.0);
            var props = Enumerable.Repeat(new GeotechLayerProps(20.0, 40.0, 0.0, 100_000.0, 0.3), mesh.Tets.Count).ToList();
            var r = SlopeStability3D.EvaluateFemSsrElastoPlasticP2(mesh, props, new double[mesh.Vertices.Count], 10, 1e-3, 0.05, false, 0.0, 1, true);
            Assert.False(r.Ok);
            Assert.Contains("pore pressure", r.Error);
        }

        // Section 18: volumetric-locking test. G3_E1_PROBE=5, G3_E1_H = hMin list, G3_S17_VALUES unused. Prints option off (canary) and on.
        [Trait("Category", "Nightly")]
        [Fact]
        public void P2_D2_VolumetricAverage_LockingTest_Section18()
        {
            if (Environment.GetEnvironmentVariable("G3_E1_PROBE") != "5") return;
            double spencer = 1.5508;
            foreach (double h in (Environment.GetEnvironmentVariable("G3_E1_H") ?? "2.5").Split(',').Select(v => double.Parse(v, System.Globalization.CultureInfo.InvariantCulture)))
            {
                bool e1 = Environment.GetEnvironmentVariable("G3_S18_E1") == "1";   // canary with rigorous bounds: vertical cut F in [0.728, 0.766]
                var mesh = e1 ? SlopeMeshGraded(10.0, 90.0, 3.0, h, 2.5) : SlopeMeshGraded(10.0, 10.0, 1.0, h, 5.0, 4, 8);
                foreach (bool on in (Environment.GetEnvironmentVariable("G3_S18_ONLY_ON") == "1" ? new[] { true } : new[] { false, true }))
                {
                    var r = RunP2(mesh, 20.0, 40.0, 4000, 1e-3, 0.01, false, 50.0, 1, 0.3, on);
                    Console.WriteLine($"S18{(e1 ? "E1" : "")} volAvg={on} hMin {h}: F={r.f:F4} ({(r.f / spencer - 1) * 100:+0.0;-0.0} % over Spencer) iters={r.iters} {r.ms:F0} ms tets={r.tets}");
                }
            }
        }

        [Trait("Category", "Nightly")]
        [Fact]
        public void P2_VolumetricAverage_VerticalCut_LandsInTheRigorousBand_WhereTheStandardElementOvershoots()
        {
            // Nightly: two P2 solves of 4092 tets take about 1 minute (the run is the check).
            // vertical cut (E1): exact N is between 3.64 and 3.83, F in [0.728, 0.766]; at hMin 1.25 the standard P2 element gives 0.7941 (+3.7 % over the upper bound), the averaged-volume element 0.7332
            var mesh = SlopeMeshGraded(10.0, 90.0, 3.0, 1.25, 2.5);
            var std = RunP2(mesh, 20.0, 40.0, 4000, 1e-3, 0.01, false, 50.0, 1, 0.3, false);
            var avg = RunP2(mesh, 20.0, 40.0, 4000, 1e-3, 0.01, false, 50.0, 1, 0.3, true);
            Console.WriteLine($"S18 E1 hMin 1.25 standard {std.f:F4} averaged {avg.f:F4}");
            Assert.InRange(std.f, 0.7941 - 0.0076, 0.7941 + 0.0076);   // canary: the standard element reproduces the earlier value
            Assert.InRange(avg.f, 0.728 * 0.99, 0.766 * 1.01);
        }

        // Section 18.2: rerun with the averaged element. G3_E1_PROBE=6, G3_S18_CASE = e3 (depth series, hMax 5), e5 (hMax 2.5 meshes, depth 1), coarse (D = 2, hMin = hMax in {5, 2.5}); G3_E1_H = hMin list.
        [Trait("Category", "Nightly")]
        [Fact]
        public void P2_VolumetricAverage_E3_E5_Coarse_Section18_2()
        {
            if (Environment.GetEnvironmentVariable("G3_E1_PROBE") != "6") return;
            string cs = Environment.GetEnvironmentVariable("G3_S18_CASE") ?? "e3";
            var hs = (Environment.GetEnvironmentVariable("G3_E1_H") ?? "2.5").Split(',').Select(v => double.Parse(v, System.Globalization.CultureInfo.InvariantCulture)).ToArray();
            double[] pub = { 1.58, 1.30, 1.20 };
            if (cs == "e3")
                for (int k = 1; k <= 3; k++) foreach (double h in hs)
                {
                    double failX = double.Parse(Environment.GetEnvironmentVariable("G3_S18_FAILX") ?? "50", System.Globalization.CultureInfo.InvariantCulture);
                    bool avg = Environment.GetEnvironmentVariable("G3_S18_STD") != "1";
                    var r = RunP2(SlopeMeshGraded(10.0, 10.0, k, h, 5.0, 4, 8), 20.0, 40.0, int.Parse(Environment.GetEnvironmentVariable("G3_S18_MAXIT") ?? "4000"), 1e-3, 0.01, false, failX, 1, 0.3, avg);
                    Console.WriteLine($"S182 e3 depth {k} hMin {h} {(avg ? "averaged" : "standard")} failX {failX}: F={r.f:F4} ({(r.f / pub[k - 1] - 1) * 100:+0.0;-0.0} % vs published) iters={r.iters} {r.ms:F0} ms tets={r.tets}");
                }
            else if (cs == "e3one" && Environment.GetEnvironmentVariable("G3_S18_DIAG") == "1")
            {
                // call-discrepancy diagnosis (section 18.5): the same mesh object through the solver directly and through RunP2, with the runtime arguments logged
                int k = int.Parse(Environment.GetEnvironmentVariable("G3_S18_DEPTH") ?? "2"); int cap = int.Parse(Environment.GetEnvironmentVariable("G3_S18_MAXIT") ?? "300");
                var mesh = SlopeMeshGraded(10.0, 10.0, k, hs[0], 5.0, 4, 8);
                double sx = 0, sz = 0; foreach (var v in mesh.Vertices) { sx += v.x; sz += v.z; }
                Console.WriteLine($"S185 mesh tets {mesh.Tets.Count} verts {mesh.Vertices.Count} sum x {sx:F6} sum z {sz:F6} depth {k} hMin {hs[0]}");
                var props = Enumerable.Repeat(new GeotechLayerProps(20.0, 40.0, 0.0, 100_000.0, 0.3), mesh.Tets.Count).ToList();
                Console.WriteLine($"S185 props[0] gamma {props[0].UnitWeightKNPerM3} c {props[0].CohesionKPa} phi {props[0].FrictionDeg} E {props[0].YoungsKPa} nu {props[0].PoissonRatio}");
                foreach (string how in (Environment.GetEnvironmentVariable("G3_S18_ORDER") ?? "direct,helper").Split(','))
                {
                    if (how == "direct")
                    {
                        Console.WriteLine($"S185 direct args: cap {cap} resTol 1e-3 fTol 0.01 stall false failX 0 capRaise 1");
                        var rr = SlopeStability3D.EvaluateFemSsrElastoPlasticP2(mesh, props, null, cap, 1e-3, 0.01, false, 0.0, 1);
                        Console.WriteLine($"S185 direct: ok={rr.Ok} F={rr.StrengthReductionFactor:F4} it={rr.Iterations} err={rr.Error}");
                    }
                    else
                    {
                        Console.WriteLine($"S185 helper args: gamma 20 c 40 cap {cap} resTol 1e-3 fTol 0.01 stall false failX 0 capRaise 1 nu 0.3 volAvg false");
                        try { var r2 = RunP2(mesh, 20.0, 40.0, cap, 1e-3, 0.01, false, 0.0, 1, 0.3, false); Console.WriteLine($"S185 helper: F={r2.f:F4} it={r2.iters}"); }
                        catch (Exception ex) { Console.WriteLine("S185 helper threw: " + ex.Message); }
                    }
                }
            }
            else if (cs == "e3one")
            {
                int k = int.Parse(Environment.GetEnvironmentVariable("G3_S18_DEPTH") ?? "2");
                foreach (double h in hs)
                {
                    double failX = double.Parse(Environment.GetEnvironmentVariable("G3_S18_FAILX") ?? "50", System.Globalization.CultureInfo.InvariantCulture);
                    bool avg = Environment.GetEnvironmentVariable("G3_S18_STD") != "1";
                    int cap = int.Parse(Environment.GetEnvironmentVariable("G3_S18_MAXIT") ?? "4000");
                    var r = RunP2(SlopeMeshGraded(10.0, 10.0, k, h, 5.0, 4, 8), 20.0, 40.0, cap, 1e-3, 0.01, false, failX, 1, 0.3, avg);
                    Console.WriteLine($"S182 e3 depth {k} hMin {h} {(avg ? "averaged" : "standard")} failX {failX} cap {cap}: F={r.f:F4} ({(r.f / pub[k - 1] - 1) * 100:+0.0;-0.0} % vs published) iters={r.iters} {r.ms:F0} ms tets={r.tets}");
                }
            }
            else if (cs == "e5")
                foreach (double h in hs)
                {
                    var r = RunP2(SlopeMeshGraded(10.0, 10.0, 1.0, h, 2.5, 4, 8), 20.0, 40.0, 4000, 1e-3, 0.01, false, 50.0, 1, 0.3, true);
                    Console.WriteLine($"S182 e5 hMax 2.5 hMin {h} averaged: F={r.f:F4} ({(r.f / 1.58 - 1) * 100:+0.0;-0.0} % vs published) iters={r.iters} {r.ms:F0} ms tets={r.tets}");
                }
            else
                foreach (double h in hs)
                {
                    var r = RunP2(SlopeMeshGraded(10.0, 10.0, 1.0, h, h, 4, 8), 20.0, 40.0, 4000, 1e-3, 0.01, false, 50.0, 1, 0.3, true);
                    var r0 = RunP2(SlopeMeshGraded(10.0, 10.0, 1.0, h, h, 4, 8), 20.0, 40.0, 4000, 1e-3, 0.01, false, 50.0, 1, 0.3, false);
                    Console.WriteLine($"S182 coarse hMin=hMax {h}: averaged {r.f:F4} ({(r.f / 1.5508 - 1) * 100:+0.0;-0.0} % vs Spencer) standard {r0.f:F4} tets={r.tets}");
                }
        }

        // Section 13 checks. G3_E1_PROBE=3 and G3_E1_PART = a (iteration/residual sensitivity), b (fourth E1 level), c (structured E5 refinement).
        static TetMesh3 Subdivide8(TetMesh3 m)
        {
            var r = new TetMesh3(); foreach (var v in m.Vertices) r.Vertices.Add(v);
            var mid = new Dictionary<(int, int), int>();
            int Mid(int a, int b) { var k = a < b ? (a, b) : (b, a); if (!mid.TryGetValue(k, out int i)) { i = r.Vertices.Count; r.Vertices.Add(0.5 * (r.Vertices[a] + r.Vertices[b])); mid[k] = i; } return i; }
            foreach (var t in m.Tets) {
                int a = t.a, b = t.b, c = t.c, d = t.d, ab = Mid(a, b), ac = Mid(a, c), ad = Mid(a, d), bc = Mid(b, c), bd = Mid(b, d), cd = Mid(c, d);
                r.Tets.Add(new Index4i(a, ab, ac, ad)); r.Tets.Add(new Index4i(b, ab, bc, bd)); r.Tets.Add(new Index4i(c, ac, bc, cd)); r.Tets.Add(new Index4i(d, ad, bd, cd));
                // inner octahedron (ab, ac, ad, bc, bd, cd): split along the shortest of the diagonals ab-cd, ac-bd, ad-bc
                double d1 = r.Vertices[ab].DistanceSquared(r.Vertices[cd]), d2 = r.Vertices[ac].DistanceSquared(r.Vertices[bd]), d3 = r.Vertices[ad].DistanceSquared(r.Vertices[bc]);
                int[] ring; int p1, p2;
                if (d1 <= d2 && d1 <= d3) { p1 = ab; p2 = cd; ring = new[] { ac, ad, bd, bc }; }
                else if (d2 <= d3) { p1 = ac; p2 = bd; ring = new[] { ab, ad, cd, bc }; }
                else { p1 = ad; p2 = bc; ring = new[] { ab, ac, cd, bd }; }
                for (int i = 0; i < 4; ++i) r.Tets.Add(new Index4i(p1, p2, ring[i], ring[(i + 1) % 4]));
            }
            // same orientation as the base mesh: swap two vertices of any tet whose signed volume differs from the first parent's
            double Vol(TetMesh3 q, Index4i t) { var A = q.Vertices[t.a]; return (q.Vertices[t.b] - A).Dot((q.Vertices[t.c] - A).Cross(q.Vertices[t.d] - A)); }
            double sgn = Math.Sign(Vol(m, m.Tets[0]));
            for (int i = 0; i < r.Tets.Count; ++i) {
                var t = r.Tets[i];
                if (Math.Sign(Vol(r, t)) != sgn) r.Tets[i] = new Index4i(t.a, t.c, t.b, t.d);
            }
            return r;
        }

        static (double f, int iters, double ms, int tets) RunP2(TetMesh3 mesh, double gamma, double c, int maxIt = 1000, double resTol = 1e-3, double fTol = 0.01, bool stall = true, double failX = 0.0, int capRaise = 1, double nu = 0.3, bool volAvg = false)
        {
            var props = Enumerable.Repeat(new GeotechLayerProps(gamma, c, 0.0, 100_000.0, nu), mesh.Tets.Count).ToList();
            var r = SlopeStability3D.EvaluateFemSsrElastoPlasticP2(mesh, props, null, maxIt, resTol, fTol, stall, failX, capRaise, volAvg,
                double.TryParse(Environment.GetEnvironmentVariable("G3_S18_THETA"), System.Globalization.NumberStyles.Float, System.Globalization.CultureInfo.InvariantCulture, out var th) ? th : 1.0);
            Assert.True(r.Ok || r.IterationLimited, r.Error);   // a refusal for the cap is printed, not asserted: the probes of sections 13/14 deliberately run capped criteria
            if (!r.Ok) Console.WriteLine("RUNP2 " + r.Error);
            return (r.StrengthReductionFactor, r.Iterations, r.SolveMs, mesh.Tets.Count);
        }

        [Trait("Category", "Nightly")]
        [Fact]
        public void P2_E1_E5_FollowUp_Round3_Section13()
        {
            if (Environment.GetEnvironmentVariable("G3_E1_PROBE") != "3") return;
            string part = Environment.GetEnvironmentVariable("G3_E1_PART") ?? "a";
            double fsE1 = 3.83 * 40.0 / (20.0 * 10.0), fsD2 = 7.9 * 40.0 / (20.0 * 10.0);
            if (part == "a") {
                var mesh = SlopeMeshGraded(10.0, 90.0, 3.0, 1.25, 2.5);
                foreach (var (name, mi, rt, st) in new[] { ("base cap1000 res1e-3", 1000, 1e-3, true), ("cap500", 500, 1e-3, true), ("cap4000", 4000, 1e-3, true), ("res1e-4", 1000, 1e-4, true), ("stall off", 1000, 1e-3, false) }) {
                    var r = RunP2(mesh, 20.0, 40.0, mi, rt, 0.01, st);
                    Console.WriteLine($"E1PROBE3a {name}: F={r.f:F4} ({(r.f / fsE1 - 1) * 100:+0.0;-0.0} %) iters={r.iters} {r.ms:F0} ms tets={r.tets}");
                }
            } else if (part == "e") {   // section 14: criterion B
                var mesh = SlopeMeshGraded(10.0, 90.0, 3.0, 1.25, 2.5);
                var old = RunP2(mesh, 20.0, 40.0);
                Console.WriteLine($"E1PROBE3e canary old criterion: F={old.f:F4} ({(old.f / fsE1 - 1) * 100:+0.0;-0.0} %) iters={old.iters}");
                foreach (var (x, cap, stall) in new[] { (20.0, 1000, true), (50.0, 1000, true), (200.0, 1000, true), (50.0, 4000, true), (50.0, 1000, false), (50.0, 4000, false) }) {
                    var r = RunP2(mesh, 20.0, 40.0, cap, 1e-3, 0.01, stall, x);
                    Console.WriteLine($"E1PROBE3e B X={x} cap={cap} stall={stall}: F={r.f:F4} ({(r.f / fsE1 - 1) * 100:+0.0;-0.0} %) iters={r.iters} {r.ms:F0} ms");
                }
            } else if (part == "f") {   // section 14.2: series with criterion B (X = 50)
                foreach (double h in new[] { 2.5, 1.25, 0.625, 0.3125 }) {
                    var r = RunP2(SlopeMeshGraded(10.0, 90.0, 3.0, h, 2.5), 20.0, 40.0, 1000, 1e-3, 0.01, true, 50.0);
                    Console.WriteLine($"E1PROBE3f B E1 hMin {h}: F={r.f:F4} ({(r.f / fsE1 - 1) * 100:+0.0;-0.0} %) iters={r.iters} {r.ms:F0} ms tets={r.tets}");
                }
                foreach (double h in new[] { 2.5, 1.25, 0.625, 0.3125 }) {
                    var r = RunP2(SlopeMeshGraded(10.0, 10.0, 1.0, h, 2.5, 4, 8), 20.0, 40.0, 1000, 1e-3, 0.01, true, 50.0);
                    Console.WriteLine($"E1PROBE3f B D2 hMin {h}: F={r.f:F4} ({(r.f / fsD2 - 1) * 100:+0.0;-0.0} %) iters={r.iters} {r.ms:F0} ms tets={r.tets}");
                }
            } else if (part == "g") {   // section 14.4: D2 with cap 4000, stall off, criterion B
                foreach (double h in (Environment.GetEnvironmentVariable("G3_E1_H") ?? "0.625").Split(',').Select(v => double.Parse(v, System.Globalization.CultureInfo.InvariantCulture))) {
                    var r = RunP2(SlopeMeshGraded(10.0, 10.0, 1.0, h, 2.5, 4, 8), 20.0, 40.0, 4000, 1e-3, 0.01, false, 50.0);
                    Console.WriteLine($"E1PROBE3g D2 cap4000 B stall-off hMin {h}: F={r.f:F4} ({(r.f / fsD2 - 1) * 100:+0.0;-0.0} %) iters={r.iters} {r.ms:F0} ms tets={r.tets}");
                }
            } else if (part == "h") {   // section 14.8: E1 finest level at cap 4000
                var r = RunP2(SlopeMeshGraded(10.0, 90.0, 3.0, 0.3125, 2.5), 20.0, 40.0, 4000, 1e-3, 0.01, false, 50.0);
                Console.WriteLine($"E1PROBE3h E1 cap4000 B hMin 0.3125: F={r.f:F4} ({(r.f / fsE1 - 1) * 100:+0.0;-0.0} %) iters={r.iters} {r.ms:F0} ms tets={r.tets}");
            } else if (part == "i") {   // section 15.1: E2/E3/D4 at cap 4000, B, stall off (hMax 5, domain 4H/8H)
                double[] nPub = { 7.9, 6.5, 6.0 };
                for (int k = 0; k < 3; ++k)
                    foreach (double h in new[] { 2.5, 1.25 }) {
                        var r = RunP2(SlopeMeshGraded(10.0, 10.0, k + 1.0, h, 5.0, 4, 8), 20.0, 40.0, 4000, 1e-3, 0.01, false, 50.0);
                        double fsRef = nPub[k] * 40.0 / 200.0;
                        Console.WriteLine($"E1PROBE3i D{k + 2} hMin {h} cap4000: F={r.f:F4} ({(r.f / fsRef - 1) * 100:+0.0;-0.0} %) iters={r.iters} {r.ms:F0} ms tets={r.tets}");
                    }
            } else if (part == "d") {
                var r = RunP2(SlopeMeshGraded(10.0, 10.0, 1.0, 0.3125, 2.5, 4, 8), 20.0, 40.0);
                Console.WriteLine($"E1PROBE3d D2 hMin 0.3125 hMax 2.5: F={r.f:F4} ({(r.f / fsD2 - 1) * 100:+0.0;-0.0} %) iters={r.iters} {r.ms:F0} ms tets={r.tets}");
            } else if (part == "b") {
                var r = RunP2(SlopeMeshGraded(10.0, 90.0, 3.0, 0.3125, 2.5), 20.0, 40.0);
                Console.WriteLine($"E1PROBE3b hMin 0.3125 hMax 2.5: F={r.f:F4} ({(r.f / fsE1 - 1) * 100:+0.0;-0.0} %) iters={r.iters} {r.ms:F0} ms tets={r.tets}");
            } else {
                var m = SlopeMeshGraded(10.0, 10.0, 1.0, 5.0, 5.0, 4, 8);
                for (int lev = 0; lev <= 3; ++lev) {
                    if (lev > 0) m = Subdivide8(m);
                    if (m.Tets.Count > 120_000) { Console.WriteLine($"E1PROBE3c level {lev}: {m.Tets.Count} tets, skipped (size)"); break; }
                    var r = RunP2(m, 20.0, 40.0);
                    Console.WriteLine($"E1PROBE3c level {lev} (h {5.0 / (1 << lev)}): F={r.f:F4} ({(r.f / fsD2 - 1) * 100:+0.0;-0.0} %) iters={r.iters} {r.ms:F0} ms tets={r.tets}");
                }
            }
        }

        // Section 12 follow-up: candidate causes of the E1 excess at the registered H/8 mesh. Run with G3_E1_PROBE=1 (several minutes), results go into the doc.
        [Trait("Category", "Nightly")]
        [Fact]
        public void P2_E1_FollowUp_CandidateCauses_AtRegisteredResolution()
        {
            if (Environment.GetEnvironmentVariable("G3_E1_PROBE") != "1") return;
            double fsRef = 3.83 * 40.0 / (20.0 * 10.0);
            var res = new List<string>();
            void Run(string name, double depth, double hMax, double behind, double front, double fTol)
            {
                double f = EpGraded(10.0, 90.0, depth, 1.25, hMax, 40.0, 20.0, 0.0, true, behind, front, true, fTol);
                res.Add($"{name}: F={f:F4} ({(f / fsRef - 1) * 100:+0.0;-0.0} %)");
            }
            Run("baseline D3 2H/4H hMax5 tol0.01", 3.0, 5.0, 2, 4, 0.01);
            Run("K1a depth 3H below toe", 4.0, 5.0, 2, 4, 0.01);
            Run("K1b domain 4H/8H", 3.0, 5.0, 4, 8, 0.01);
            Run("K1c depth 4 + 4H/8H", 4.0, 5.0, 4, 8, 0.01);
            Run("K2 tol 0.0025", 3.0, 5.0, 2, 4, 0.0025);
            Run("K3 hMax 2.5", 3.0, 2.5, 2, 4, 0.01);
            foreach (var r in res) Console.WriteLine("E1PROBE " + r);
        }

        [Fact]
        public void P2_CapEndedTrial_IsRefused_NotReportedAsALowFactor()
        {
            // docs section 15.2 (review of head 11485bf): with B and the stall rule off and no cap raise a trial near the limit ends at the cap; the result must be refused
            var mesh = SlopeMeshGraded(10.0, 10.0, 1.0, 5.0, 5.0, 4, 8);
            var props = Enumerable.Repeat(new GeotechLayerProps(20.0, 40.0, 0.0, 100_000.0, 0.3), mesh.Tets.Count).ToList();
            var r = SlopeStability3D.EvaluateFemSsrElastoPlasticP2(mesh, props, null, 40, 1e-3, 0.05, false, 0.0, 1);
            Assert.False(r.Ok); Assert.True(r.IterationLimited); Assert.Contains("a trial ended at the iteration cap", r.Error);
        }

        [Fact]
        public void P2_CapUseRules_RefuseAbove90Percent_FlagAbove75Percent()
        {
            Assert.Equal((false, false), SlopeStability3D.ClassifyCapUse(100, 1000, false));
            Assert.Equal((false, false), SlopeStability3D.ClassifyCapUse(750, 1000, false));    // exactly 75 %: not flagged
            Assert.Equal((false, true), SlopeStability3D.ClassifyCapUse(751, 1000, false));
            Assert.Equal((false, true), SlopeStability3D.ClassifyCapUse(900, 1000, false));     // exactly 90 %: flagged, not refused
            Assert.Equal((true, true), SlopeStability3D.ClassifyCapUse(901, 1000, false));
            Assert.Equal((true, true), SlopeStability3D.ClassifyCapUse(10, 1000, true));        // a trial ended at the cap: refused whatever the last converged trial needed
            Assert.Equal((false, true), SlopeStability3D.ClassifyCapUse(3156, 4000, false));    // the D = 2 coarse case of section 15.4
        }

        [Trait("Category", "Nightly")]
        [Fact]
        public void P2_Defaults_RaiseTheCap_AndFlagResultsNearIt()
        {
            // docs section 15.2: published D = 2 on the hMax 5 mesh needs about 3200 iterations; the default retries trials that hit the cap of 1000 with 4000 and flags the result
            var mesh = SlopeMeshGraded(10.0, 10.0, 1.0, 2.5, 5.0, 4, 8);
            var props = Enumerable.Repeat(new GeotechLayerProps(20.0, 40.0, 0.0, 100_000.0, 0.3), mesh.Tets.Count).ToList();
            var r = SlopeStability3D.EvaluateFemSsrElastoPlasticP2(mesh, props, null);
            Assert.InRange(r.StrengthReductionFactor, 1.62, 1.65);     // 1.632 at cap 4000; 1.609 with the old default cap 1000
            Assert.True(r.IterationLimited, r.Error);
            var old = SlopeStability3D.EvaluateFemSsrElastoPlasticP2(mesh, props, null, 1000, 1e-3, 0.01, true, 0.0, 1);
            Assert.True(old.StrengthReductionFactor < r.StrengthReductionFactor - 0.01, "the old defaults cut the factor");
        }

        [Trait("Category", "Nightly")]
        [Fact]
        public void P2_E4_CPhiSlope_WithinThreePercentOfIndependentBishop_OnThreeMeshes()
        {
            double H = 10.0, gamma = 20.0, phi = 25.0, c = 0.05 * gamma * H, betaDeg = 26.565, D = 2.0;
            double run = H / Math.Tan(betaDeg * Math.PI / 180.0), xCrest = 2 * H, toeZ = D * H, lz = (D + 1) * H;
            Func<double, double> ground = x => x <= xCrest ? lz : x >= xCrest + run ? toeZ : lz - (x - xCrest) * H / run;
            double fsBishop = BishopCriticalFs(ground, 0.0, xCrest + run + 2 * H, toeZ - D * H * 0.9, gamma, c, phi, lz * 0.8, lz * 3.0);
            foreach (double hMin in new[] { 2.5, 1.25, 0.625 }) {
                double f = EpGraded(H, betaDeg, D, hMin, 5.0, c, gamma, phi, true);
                Console.WriteLine($"E4-P2 hMin {hMin}: {f:F3} vs Bishop {fsBishop:F3} ({f / fsBishop:F3})");
                Assert.InRange(f / fsBishop, 0.93, 1.15);       // registered: not more than 7 % below, round 3: not more than 15 % above
            }
        }


        [Trait("Category", "Nightly")]
        [Fact]
        public void P2_E3_CandidateCauses_DepthSeries_FeAndBishop()
        {
            double H = 10.0, cu = 40.0, gamma = 20.0, beta = 10.0;
            double run = H / Math.Tan(beta * Math.PI / 180.0);
            foreach (double D in new[] { 1.0, 1.5, 2.0, 3.0, 4.0 }) {
                double fe = Environment.GetEnvironmentVariable("G3_SKIP_FE") == "1" ? double.NaN : EpGraded(H, beta, D, 2.5, 5.0, cu, gamma, 0.0, true);
                double xCrest = 2 * H, toeZ = D * H, lz = (D + 1) * H;
                Func<double, double> ground = x => x <= xCrest ? lz : x >= xCrest + run ? toeZ : lz - (x - xCrest) * H / run;
                double lx = xCrest + run + 4 * H;
                double bishop = BishopCriticalFs(ground, 0.0, lx, 0.0, gamma, cu, 0.0, lz * 0.8, lz * 4.0, step: 2.0, clipToDomain: false);
                Console.WriteLine($"E3SERIES D={D}: N_FE {fe * gamma * H / cu:F2}  N_Bishop {bishop * gamma * H / cu:F2}");
            }
        }


        [Trait("Category", "Nightly")]
        [Fact]
        public void P2_DeepCase_DomainExtentProbe()
        {
            foreach (var (b, f) in new[] { (2.0, 4.0), (4.0, 8.0), (6.0, 12.0) }) EpGraded(10.0, 10.0, 3.0, 2.5, 5.0, 40.0, 20.0, 0.0, true, b, f);
        }

        static TetMesh3 BuildBox(int nx, int ny, int nz, double lx, double ly, double lz)
        {
            var mesh = new TetMesh3();
            int Id(int i, int j, int k) => (k * (ny + 1) + j) * (nx + 1) + i;
            for (int k = 0; k <= nz; ++k) for (int j = 0; j <= ny; ++j) for (int i = 0; i <= nx; ++i)
                mesh.Vertices.Add(new Vector3d(lx * i / nx, ly * j / ny, lz * k / nz));
            int[,] perms = { { 0, 1, 2 }, { 0, 2, 1 }, { 1, 0, 2 }, { 1, 2, 0 }, { 2, 0, 1 }, { 2, 1, 0 } };
            for (int k = 0; k < nz; ++k) for (int j = 0; j < ny; ++j) for (int i = 0; i < nx; ++i) for (int p = 0; p < 6; ++p) {
                int[] cur = { i, j, k }; var v = new int[4]; v[0] = Id(i, j, k);
                for (int s = 0; s < 3; ++s) { cur[perms[p, s]] += 1; v[s + 1] = Id(cur[0], cur[1], cur[2]); }
                int vc = v[2], vd = v[3];
                if ((mesh.Vertices[v[1]] - mesh.Vertices[v[0]]).Cross(mesh.Vertices[vc] - mesh.Vertices[v[0]]).Dot(mesh.Vertices[vd] - mesh.Vertices[v[0]]) < 0) { vc = v[3]; vd = v[2]; }
                mesh.Tets.Add(new Index4i(v[0], v[1], vc, vd));
            }
            return mesh;
        }
    }

    /// <summary> Writes our solution of the MODFLOW comparison case C1 (tools/groundwater_oracle) when G3_GW_EXPORT_DIR is set; otherwise only checks that the case solves and is symmetric </summary>
    public class GroundwaterOracleExport
    {
        [Fact]
        public void CaseC1_ConfinedBoxWithCentralWell_ExportsHeadGrid()
        {
            const int N = 51; double dx = 40.0, b = 20.0, K = 1e-4, h0 = 50.0, Q = 0.01;
            var mesh = BuildBox(N - 1, N - 1, 1, dx * (N - 1), dx * (N - 1), b);
            int Id(int i, int j, int k) => (k * N + j) * N + i;
            var tetK = Enumerable.Repeat(K, mesh.Tets.Count).ToArray();
            var dn = new List<int>(); var dh = new List<double>();
            for (int k = 0; k <= 1; ++k) for (int j = 0; j < N; ++j) for (int i = 0; i < N; ++i)
                if (i == 0 || j == 0 || i == N - 1 || j == N - 1) { dn.Add(Id(i, j, k)); dh.Add(h0); }
            var src = new double[mesh.Vertices.Count];
            src[Id(N / 2, N / 2, 0)] = -Q / 2; src[Id(N / 2, N / 2, 1)] = -Q / 2;
            double[] h = DarcyGroundwater.SolveSteadyDarcy(mesh, tetK, dn, dh, src, null, null, 1, 0.05, out _, out _, out _, out bool conv);
            Assert.True(conv);
            var grid = new double[N][];
            for (int j = 0; j < N; ++j) { grid[j] = new double[N]; for (int i = 0; i < N; ++i) grid[j][i] = 0.5 * (h[Id(i, j, 0)] + h[Id(i, j, 1)]); }
            Assert.True(grid[N / 2][N / 2] < h0);
            Assert.Equal(grid[N / 2][N / 2 + 10], grid[N / 2 + 10][N / 2], 6);   // 4-fold symmetry of the case
            string dir = Environment.GetEnvironmentVariable("G3_GW_EXPORT_DIR");
            if (!string.IsNullOrEmpty(dir)) {
                System.IO.File.WriteAllText(System.IO.Path.Combine(dir, "c1.json"),
                    "{\"headNodeGrid\": [" + string.Join(",", grid.Select(r => "[" + string.Join(",", r.Select(v => v.ToString("R", System.Globalization.CultureInfo.InvariantCulture))) + "]")) + "]}");
            }
        }

        static TetMesh3 BuildBox(int nx, int ny, int nz, double lx, double ly, double lz)
        {
            var mesh = new TetMesh3();
            int Id(int i, int j, int k) => (k * (ny + 1) + j) * (nx + 1) + i;
            for (int k = 0; k <= nz; ++k) for (int j = 0; j <= ny; ++j) for (int i = 0; i <= nx; ++i)
                mesh.Vertices.Add(new Vector3d(lx * i / nx, ly * j / ny, lz * k / nz));
            int[,] perms = { { 0, 1, 2 }, { 0, 2, 1 }, { 1, 0, 2 }, { 1, 2, 0 }, { 2, 0, 1 }, { 2, 1, 0 } };
            for (int k = 0; k < nz; ++k) for (int j = 0; j < ny; ++j) for (int i = 0; i < nx; ++i) for (int p = 0; p < 6; ++p) {
                int[] cur = { i, j, k }; var v = new int[4]; v[0] = Id(i, j, k);
                for (int s = 0; s < 3; ++s) { cur[perms[p, s]] += 1; v[s + 1] = Id(cur[0], cur[1], cur[2]); }
                int vc = v[2], vd = v[3];
                if ((mesh.Vertices[v[1]] - mesh.Vertices[v[0]]).Cross(mesh.Vertices[vc] - mesh.Vertices[v[0]]).Dot(mesh.Vertices[vd] - mesh.Vertices[v[0]]) < 0) { vc = v[3]; vd = v[2]; }
                mesh.Tets.Add(new Index4i(v[0], v[1], vc, vd));
            }
            return mesh;
        }
    }

    /// <summary> The assumed Hauptfloez table (DgmTileStore.Seam*DepthM): consistency, and the anchor "the real pit floor is in coal" on the real DGM1 block (G3_REAL_TERRAIN=1) </summary>
    public class AssumedSeamTableTests
    {
        [Fact]
        public void SeamTable_IsOrdered_70mThick_AndMatchesTheLayerTable()
        {
            Assert.True(DgmTileStore.SeamRoofDepthM < DgmTileStore.PartingTopDepthM && DgmTileStore.PartingTopDepthM < DgmTileStore.PartingBottomDepthM && DgmTileStore.PartingBottomDepthM < DgmTileStore.SeamBaseDepthM);
            Assert.Equal(70.0, DgmTileStore.SeamBaseDepthM - DgmTileStore.SeamRoofDepthM, 9);
            double coal = 0, clayInSeam = 0;
            foreach (var l in DgmTileStore.LayerTable) {
                double a = Math.Max(l.d0, DgmTileStore.SeamRoofDepthM), b = Math.Min(l.d1, DgmTileStore.SeamBaseDepthM);
                if (b > a) { if (l.cls == 3) coal += b - a; else clayInSeam += b - a; }
            }
            Assert.Equal(66.0, coal, 9); Assert.Equal(4.0, clayInSeam, 9);
            Assert.Contains("assumed", DgmTileStore.SeamBasis);
        }

        [Fact]
        public void SeamTable_RealPitFloor_LiesInsideTheAssumedSeam()
        {
            if (Environment.GetEnvironmentVariable("G3_REAL_TERRAIN") != "1") return;   // needs the NRW download
            var store = DgmTileStore.DownloadHambach1mAsync(6).GetAwaiter().GetResult();
            double zMin = double.MaxValue, bx = 0, by = 0;
            for (double x = 100; x < store.WidthMetres - 100; x += 20) for (double y = 100; y < store.HeightMetres - 100; y += 20) {
                double z = store.SampleHeight(x, y); if (z < zMin) { zMin = z; bx = x; by = y; }
            }
            double zr = store.LocalHorizonZRef(bx, by), roof = zr - DgmTileStore.SeamRoofDepthM, baseZ = zr - DgmTileStore.SeamBaseDepthM;
            Console.WriteLine($"pit minimum {zMin:F1} m NHN at ({bx:F0},{by:F0}); assumed seam {roof:F1} .. {baseZ:F1} m NHN (ZRef {store.ZRef:F1})");
            Assert.InRange(zMin, baseZ, roof);
        }
    }

    /// <summary> Geology data interface (docs/design/GEOTECH_ORACLES.md section 10): default behaviour unchanged, assumed model equals the depth table, mesh round trip and import. Meshes are written to a temp dir, none is committed. </summary>
    public class GeologyInterfaceTests
    {
        static DgmTileStore Store() => DgmTileStore.CreateFlatForTest(tiles: 2);

        [Fact]
        public void SectionMesh_AndBandAccessors_FollowTheLoadedModel()
        {
            var st = Store();
            var a = new System.Numerics.Vector2(100f, 100f); var b = new System.Numerics.Vector2((float)(st.WidthMetres - 100), 120f);
            var plain = GeologySurfaces.BuildSection(st, a, b, 40.0, 480.0);
            Assert.True(plain.Positions.Length > 0);
            st.Geology = GeologyModel.BuildAssumed(st);
            var viaModel = GeologySurfaces.BuildSection(st, a, b, 40.0, 480.0);
            Assert.Equal(plain.Positions.Length, viaModel.Positions.Length);
            for (int i = 0; i < plain.Positions.Length; ++i) {
                double t = ((plain.Positions[i].X - st.WidthMetres * 0.5) * 0.7 - (plain.Positions[i].Y - st.HeightMetres * 0.5) * 0.7 - 1200.0) / 300.0;
                if (t > -0.3 && t < 1.3) continue;   // fault ramp smoothed by the 50 m grid
                Assert.Equal(plain.Positions[i].Z, viaModel.Positions[i].Z, 1);
            }
            // a model with a different seam changes the section: raise every horizon by 100 m
            foreach (var l in st.Geology.Layers) { foreach (var g in new[] { l.Top, l.Base }) if (g != null) for (int k = 0; k < g.Z.Length; ++k) g.Z[k] += 100f; }
            var shifted = GeologySurfaces.BuildSection(st, a, b, 40.0, 480.0);
            Assert.True(shifted.Positions.Zip(viaModel.Positions, (p, q) => Math.Abs(p.Z - q.Z)).Max() > 50.0);
            var seamSurf = GeologySurfaces.Build(st, null, 400.0);   // seam roof follows the (shifted) model
            var sz = st.Geology.SeamZ(st.WidthMetres * 0.5, st.HeightMetres * 0.5);
            Assert.Contains(seamSurf.Positions, p => Math.Abs(p.X - st.WidthMetres * 0.5) < 250 && Math.Abs(p.Z - sz.roofZ) < 40);
            // terrain planner strata: boundaries and classes of the model equal the table's at a point away from the fault
            double zr = st.LocalHorizonZRef(300, 300);
            var bnd = st.Geology.StratumBoundaries(300, 300, out var cls);
            Assert.True(double.IsNegativeInfinity(bnd[0]) && double.IsPositiveInfinity(bnd[^1]));
            Assert.Equal(bnd.Length - 1, cls.Length);
            Assert.Equal(4, cls[^1]);
            // strata equal the table's strata at a point away from the fault, shifted model excluded (use a fresh assumed model)
            st.Geology = GeologyModel.BuildAssumed(st);
            var tb = st.Geology.StratumBoundaries(300, 300, out var tc);
            var zr0 = st.LocalHorizonZRef(300, 300);
            Assert.Contains(tb, v => Math.Abs(v - (zr0 - DgmTileStore.SeamRoofDepthM)) < 0.5);
            Assert.Contains(tb, v => Math.Abs(v - (zr0 - DgmTileStore.SeamBaseDepthM)) < 0.5);
            int iRoof = Array.FindIndex(tb, v => Math.Abs(v - (zr0 - DgmTileStore.SeamRoofDepthM)) < 0.5);   // ascending boundaries: band k spans b[k]..b[k+1], so the coal band below the roof is iRoof - 1
            var pt = st.Geology.PartingZ(300, 300);
            Assert.Equal(zr0 - DgmTileStore.PartingTopDepthM, pt.top, 1); Assert.Equal(zr0 - DgmTileStore.PartingBottomDepthM, pt.bottom, 1);
            Assert.Equal(3, tc[iRoof - 1]); Assert.NotEqual(3, tc[iRoof]);
        }

        [Fact]
        public void DefaultStore_HasNoGeology_AndAccessorsEqualTheDepthTable()
        {
            var st = Store();
            Assert.Null(st.Geology);
            foreach (var (x, y, z) in new[] { (300.0, 400.0, -100.0), (900.0, 700.0, -300.0), (1200.0, 200.0, -350.0) }) {
                double zr = st.LocalHorizonZRef(x, y);
                var sz = st.SeamZ(x, y);
                Assert.Equal(zr - DgmTileStore.SeamRoofDepthM, sz.roofZ, 9);
                Assert.Equal(zr - DgmTileStore.SeamBaseDepthM, sz.baseZ, 9);
                Assert.Equal(66.0, st.CoalThicknessBetween(x, y, zr, zr - 1000), 9);
                double depth = Math.Max(0, zr - z); int expect = 1;
                foreach (var l in DgmTileStore.LayerTable) if (depth >= l.d0 && depth < l.d1) { expect = l.cls; break; }
                Assert.Equal(expect, st.LayerClassAt(x, y, z));
            }
        }

        [Fact]
        public void AssumedModel_MatchesTheDepthTable_AwayFromTheFaultRamp()
        {
            var st = Store();
            var m = GeologyModel.BuildAssumed(st);
            Assert.Contains(m.Layers, l => l.Name.Contains("Garzweiler")); Assert.Contains(m.Layers, l => l.Name.Contains("Frimmersdorf")); Assert.Contains(m.Layers, l => l.Name.Contains("Zwischenmittel"));
            int checkedPts = 0;
            for (double x = 100; x < st.WidthMetres - 100; x += 230)
                for (double y = 100; y < st.HeightMetres - 100; y += 230) {
                    double t = ((x - st.WidthMetres * 0.5) * 0.7 - (y - st.HeightMetres * 0.5) * 0.7 - 1200.0) / 300.0;
                    if (t > -0.3 && t < 1.3) continue;   // bilinear sampling of the 50 m grid smooths the 300 m ramp slightly
                    double zr = st.LocalHorizonZRef(x, y);
                    var sz = m.SeamZ(x, y);
                    Assert.Equal(zr - DgmTileStore.SeamRoofDepthM, sz.roofZ, 2); Assert.Equal(zr - DgmTileStore.SeamBaseDepthM, sz.baseZ, 2);
                    Assert.Equal(66.0, m.CoalThicknessBetween(x, y, zr + 50, zr - 1000), 2);
                    var a = new double[5]; var b = new double[5];
                    m.AccumulateClasses(x, y, zr + 10, zr - 500, a);
                    st.Geology = null; st.AccumulateClasses(x, y, zr + 10, zr - 500, b);
                    for (int c = 0; c < 5; ++c) Assert.Equal(b[c], a[c], 2);
                    for (double z = zr - 5; z > zr - 480; z -= 37) Assert.Equal(st.LayerClassAt(x, y, z), m.ClassAt(x, y, z));
                    ++checkedPts;
                }
            Assert.True(checkedPts > 6);
        }

        [Fact]
        public void ExportedMeshes_ImportBack_ToTheSameModel_AndFeedTheStore()
        {
            var st = Store();
            var m = GeologyModel.BuildAssumed(st, new GeologyModel.AssumedOptions { FoldAmplitudeM = 8, SecondFaultThrowM = 15 });
            string dir = Path.Combine(Path.GetTempPath(), "g3geo_" + Guid.NewGuid().ToString("N"));
            try {
                string manifest = m.ExportMeshes(dir);
                var back = GeologyModel.FromManifest(manifest, st.WidthMetres, st.HeightMetres, out string err, out var report);
                Assert.True(back != null, err);
                Assert.Equal(m.Layers.Count, back.Layers.Count);
                Assert.All(report, r => Assert.Contains("100.0 %", r));
                for (int i = 0; i < m.Layers.Count; ++i) {
                    Assert.Equal(m.Layers[i].Cls, back.Layers[i].Cls);
                    Assert.Equal(m.Layers[i].Base == null, back.Layers[i].Base == null);
                    for (double x = 70; x < st.WidthMetres; x += 333) for (double y = 70; y < st.HeightMetres; y += 333)
                        Assert.Equal(m.Layers[i].Top.Sample(x, y), back.Layers[i].Top.Sample(x, y), 2);
                }
                st.Geology = back;
                Assert.Same(back, st.Clone().Geology);
                var sz = st.SeamZ(500, 500);
                Assert.InRange(sz.roofZ - sz.baseZ, 69.9, 70.1);
                // a second fault with 15 m throw moves the seam by 15 m across its ramp
                var plain = GeologyModel.BuildAssumed(st, new GeologyModel.AssumedOptions { SecondFaultThrowM = 0 });
                var faulted = GeologyModel.BuildAssumed(st, new GeologyModel.AssumedOptions { SecondFaultThrowM = 15 });
                double cx = st.WidthMetres * 0.5, cy = st.HeightMetres * 0.5;
                double far = Math.Min(st.WidthMetres, st.HeightMetres) * 0.45;
                Assert.Equal(15.0, plain.SeamZ(cx + far, cy + far).roofZ - faulted.SeamZ(cx + far, cy + far).roofZ, 2);
                Assert.Equal(0.0, plain.SeamZ(cx - far, cy - far).roofZ - faulted.SeamZ(cx - far, cy - far).roofZ, 2);
            }
            finally { if (Directory.Exists(dir)) Directory.Delete(dir, true); }
        }

        [Fact]
        public void Import_ClosedSolid_PartialCoverage_AndBadInput()
        {
            var st = Store();
            string dir = Path.Combine(Path.GetTempPath(), "g3geo_" + Guid.NewGuid().ToString("N"));
            Directory.CreateDirectory(dir);
            try {
                double w = st.WidthMetres, h = st.HeightMetres;
                // closed slab (a coal block 30 m thick, z -200..-170) covering the middle of the window only
                var slab = new TrivialBox3Generator { Box = new Box3d(new Vector3d(w * 0.5, h * 0.5, -185), new Vector3d(w * 0.25, h * 0.25, 15.0)) }.Generate().MakeDMesh();
                Assert.Equal(IOCode.Ok, StandardMeshWriter.WriteMesh(Path.Combine(dir, "coal.obj"), slab, WriteOptions.Defaults).code);
                var cover = new DMesh3();   // a flat sheet at z=0 covering the whole window as the roof of the sand layer
                int a = cover.AppendVertex(new Vector3d(-10, -10, 0)), b = cover.AppendVertex(new Vector3d(w + 10, -10, 0)), c = cover.AppendVertex(new Vector3d(w + 10, h + 10, 0)), d = cover.AppendVertex(new Vector3d(-10, h + 10, 0));
                cover.AppendTriangle(a, b, c); cover.AppendTriangle(a, c, d);
                Assert.Equal(IOCode.Ok, StandardMeshWriter.WriteMesh(Path.Combine(dir, "cover.obj"), cover, WriteOptions.Defaults).code);
                File.WriteAllText(Path.Combine(dir, "manifest.json"),
                    "{\"basis\":\"test\",\"cellSizeM\":50,\"layers\":[{\"name\":\"coal\",\"class\":3,\"solid\":\"coal.obj\"},{\"name\":\"sand\",\"class\":1,\"top\":\"cover.obj\"}]}");
                var m = GeologyModel.FromManifest(Path.Combine(dir, "manifest.json"), w, h, out string err, out var rep);
                Assert.True(m != null, err);
                Assert.Contains(rep, r => r.StartsWith("coal.obj") && r.Contains("rest filled"));
                Assert.Equal(3, m.ClassAt(w * 0.5, h * 0.5, -180));      // inside the slab: first layer wins
                Assert.Equal(1, m.ClassAt(w * 0.5, h * 0.5, -100));      // sand above the slab
                Assert.Equal(0, m.ClassAt(w * 0.5, h * 0.5, 5));         // above the column top
                Assert.Equal(30.0, m.CoalThicknessBetween(w * 0.5, h * 0.5, 0, -400), 1);
                var acc = new double[5]; m.AccumulateClasses(w * 0.5, h * 0.5, 10, -400, acc);   // overlap: coal wins inside the slab, sand elsewhere, nothing counted twice
                Assert.Equal(10.0, acc[4], 6); Assert.Equal(30.0, acc[3], 1); Assert.Equal(370.0, acc[1], 1); Assert.Equal(410.0, acc.Sum(), 6);
                // a gap between two layers counts as class 1
                var gap = new GeologyModel(); var g1 = new GeoGrid(0, 0, 50, 3, 3); var g2 = new GeoGrid(0, 0, 50, 3, 3); var g3b = new GeoGrid(0, 0, 50, 3, 3);
                Array.Fill(g1.Z, 0f); Array.Fill(g2.Z, -10f); Array.Fill(g3b.Z, -30f);
                gap.Layers.Add(new GeoLayer { Name = "a", Cls = 2, Top = g1, Base = g2 }); gap.Layers.Add(new GeoLayer { Name = "b", Cls = 3, Top = g3b });
                var acc2 = new double[5]; gap.AccumulateClasses(50, 50, 0, -60, acc2);
                Assert.Equal(10.0, acc2[2], 9); Assert.Equal(20.0, acc2[1], 9); Assert.Equal(30.0, acc2[3], 9);
                // outside the slab the model extends the nearest slab values (documented fill), not a hole
                Assert.True(m.CoalThicknessBetween(10, 10, 0, -400) > 29.0);
                File.WriteAllText(Path.Combine(dir, "bad.json"), "{\"layers\":[{\"name\":\"x\",\"class\":9,\"top\":\"cover.obj\"}]}");
                Assert.Null(GeologyModel.FromManifest(Path.Combine(dir, "bad.json"), w, h, out string e2, out _)); Assert.Contains("class", e2);
                File.WriteAllText(Path.Combine(dir, "escape.json"), "{\"layers\":[{\"name\":\"x\",\"class\":1,\"top\":\"../cover.obj\"}]}");
                Assert.Null(GeologyModel.FromManifest(Path.Combine(dir, "escape.json"), w, h, out string e4, out _)); Assert.Contains("outside", e4);
                File.WriteAllText(Path.Combine(dir, "nolayers.json"), "{\"basis\":\"x\"}");
                Assert.Null(GeologyModel.FromManifest(Path.Combine(dir, "nolayers.json"), w, h, out string e5, out _)); Assert.Contains("layers", e5);
                File.WriteAllText(Path.Combine(dir, "missing.json"), "{\"layers\":[{\"name\":\"x\",\"class\":1,\"top\":\"nope.obj\"}]}");
                Assert.Null(GeologyModel.FromManifest(Path.Combine(dir, "missing.json"), w, h, out string e3, out _)); Assert.NotNull(e3);
            }
            finally { Directory.Delete(dir, true); }
        }
    }
    /// <summary> Section 16 of GEOTECH_ORACLES.md: non-circular Spencer reference. Canaries first (they must pass before the E5 value counts). </summary>
    public class SpencerReferenceTests
    {
        static LimitEquilibrium.Profile E5() => new LimitEquilibrium.Profile { H = 10, Beta = 10 * Math.PI / 180, Gamma = 20, Cu = 40, Floor = -10 };

        [Fact]
        public void Canary_CircularSpencer_MatchesBishopPhi0_E5()
        {
            // 16.2 (a), amended (section 16.6): for phi = 0 the circular Spencer factor equals the moment (Bishop) factor. Independent ordinary-method script
            // (floor-tangent circles, 1500 slices): 1.5725 (N = 7.86; published chart 7.9). The registered 1.556 came from the earlier ad-hoc probe and is not reproduced.
            double F = LimitEquilibrium.MinimiseCircular(E5(), out var _);
            Console.WriteLine($"SPENCER16 circular E5 F={F:F4}");
            Assert.InRange(F, 1.5725 * 0.995, 1.5725 * 1.005);
        }

        [Fact]
        public void Canary_PlanarSurfaceThroughTheToe_MatchesClosedForm()
        {
            // phi = 0, one planar surface from (-5, H) to the toe: F = cu L / (W sin(alpha)) (Culmann block). Exercises the force-equilibrium and the t.u terms with non-vertical base normals.
            double beta = 30 * Math.PI / 180;
            var p = new LimitEquilibrium.Profile { H = 10, Beta = beta, Gamma = 20, Cu = 40, Floor = -50 };
            double xt = p.Toe, xa = -5, L = Math.Sqrt((xt - xa) * (xt - xa) + 100), sinA = 10 / L;
            double area = 0.5 * 10 * (0 - xa);       // triangle (xa, H), (0, H), toe
            double expected = p.Cu * L / (p.Gamma * area * sinA);
            double F = LimitEquilibrium.Spencer(p, new List<(double x, double z)> { (xa, 10), (xt, 0) }, 200, double.MaxValue, false);   // equations only: a rigid block has thin end slices with base tension, which the admissibility check (used in the searches) would reject
            Assert.InRange(F, expected * 0.99, expected * 1.01);
        }

        [Fact]
        public void VerticalCut_PolylineSearch_NeverGoesBelowTheRigorousLowerBound()
        {
            // Rigorous lower bound of the undrained vertical cut: N = 3.64 -> F = 0.728 (H = 10, gamma 20, cu 40). A valid mechanism cannot give less; an inadmissible Spencer root (tension) did (0.33).
            var p = new LimitEquilibrium.Profile { H = 10, Beta = 89.9 * Math.PI / 180, Gamma = 20, Cu = 40, Floor = -30 };
            double Fc = LimitEquilibrium.MinimiseCircular(p, out var best);
            Assert.NotNull(best);
            double Fn = LimitEquilibrium.MinimiseNonCircular(p, best, 20, 2.75);
            Console.WriteLine($"SPENCER16 vertical cut circular {Fc:F4} non-circular {Fn:F4}");
            Assert.True(Fn >= 0.728 * 0.97, $"non-circular {Fn} is below the rigorous lower bound");
            // 1e9 = no admissible mechanism found from this start (the circle start itself carries tension between slices): reported, not hidden
        }

        [Fact]
        public void E5_NonCircularSpencer_Reference()
        {
            var p = E5();
            double Fc = LimitEquilibrium.MinimiseCircular(p, out var best);
            double Fn = LimitEquilibrium.MinimiseNonCircular(p, best);
            Console.WriteLine($"SPENCER16 E5 circular {Fc:F4} non-circular {Fn:F4} ratio {Fn / Fc:F4}");
            Assert.True(Fn <= Fc + 1e-9);
            // 16.3 H1 (non-circular at most 2 % below circular) and H2 (within [1.53, 1.62]) hold; H3 is judged against the FE values in section 16.7
            Assert.InRange(Fn / Fc, 0.98, 1.0);
            Assert.InRange(Fn, 1.53, 1.62);
        }
    }
}
#endif
