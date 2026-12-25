using System;
using System.Collections.Generic;
using System.Globalization;
using g3;
using gs;
using Xunit;
using Xunit.Abstractions;

namespace geometry3Sharp.Tests.BugHuntG6.T4
{
    /// <summary>
    /// Checker calibration tests for Bug Hunt Wave T4 (MeshOffset &amp; MeshMiteredOffset):
    /// 1. 20 known-answer cases (0 / 20 false alarms) covering sphere, box, merging boxes,
    ///    vanishing wall, closing hollow, open-cavity hollow, miter rule &amp; bevel clamping,
    ///    DoubleSided open sheet &amp; closed shell, rotated L-prism, and UTM coordinates.
    /// 2. Planted-fault test harness (5 faults in 5 different library files, run in a private
    ///    temporary worktree, including &lt; 0.5% missing-area patch and 1% of distance position shift).
    /// </summary>
    public class T4CheckerCalibrationTests
    {
        readonly ITestOutputHelper output;
        public T4CheckerCalibrationTests(ITestOutputHelper output) { this.output = output; }

        static DMesh3 CopyPlain(DMesh3 src)
        {
            var m = new DMesh3(false, false, false, false);
            var map = new Dictionary<int, int>(src.VertexCount);
            foreach (int v in src.VertexIndices()) map[v] = m.AppendVertex(src.GetVertex(v));
            foreach (int t in src.TriangleIndices()) {
                Index3i tv = src.GetTriangle(t);
                m.AppendTriangle(map[tv.a], map[tv.b], map[tv.c]);
            }
            return m;
        }

        static DMesh3 MakeBox(Vector3d min, Vector3d max, int subdiv = 2)
        {
            var gen = new GridBox3Generator { Box = new Box3d(0.5 * (min + max), 0.5 * (max - min)), EdgeVertices = subdiv };
            return CopyPlain(gen.Generate().MakeDMesh());
        }

        static DMesh3 MakeSphere(Vector3d center, double radius, int edgeVerts = 6)
        {
            var gen = new Sphere3Generator_NormalizedCube { Radius = radius, EdgeVertices = edgeVerts };
            DMesh3 m = CopyPlain(gen.Generate().MakeDMesh());
            foreach (int v in m.VertexIndices()) m.SetVertex(v, m.GetVertex(v) + center);
            return m;
        }

        static DMesh3 MakeHollowBox(Vector3d outerMin, Vector3d outerMax, Vector3d innerMin, Vector3d innerMax)
        {
            DMesh3 outer = MakeBox(outerMin, outerMax);
            DMesh3 inner = MakeBox(innerMin, innerMax);
            inner.ReverseOrientation();
            MeshEditor.Append(outer, inner);
            return outer;
        }

        static DMesh3 MakePrism(Vector2d[] poly, double z0, double z1, int[,] capTris)
        {
            var m = new DMesh3(false, false, false, false);
            int n = poly.Length;
            int[] bot = new int[n], top = new int[n];
            for (int i = 0; i < n; ++i) {
                bot[i] = m.AppendVertex(new Vector3d(poly[i].x, poly[i].y, z0));
                top[i] = m.AppendVertex(new Vector3d(poly[i].x, poly[i].y, z1));
            }
            for (int i = 0; i < n; ++i) {
                int j = (i + 1) % n;
                m.AppendTriangle(bot[i], bot[j], top[j]);
                m.AppendTriangle(bot[i], top[j], top[i]);
            }
            for (int i = 0; i < capTris.GetLength(0); ++i) {
                m.AppendTriangle(top[capTris[i, 0]], top[capTris[i, 1]], top[capTris[i, 2]]);
                m.AppendTriangle(bot[capTris[i, 0]], bot[capTris[i, 2]], bot[capTris[i, 1]]);
            }
            return m;
        }

        static DMesh3 MakeLPrism()
        {
            var poly = new[] {
                new Vector2d(0, 0), new Vector2d(3, 0), new Vector2d(3, 1.5),
                new Vector2d(1.5, 1.5), new Vector2d(1.5, 3), new Vector2d(0, 3)
            };
            int[,] caps = { { 0, 1, 2 }, { 0, 2, 3 }, { 0, 3, 4 }, { 0, 4, 5 } };
            return MakePrism(poly, 0.0, 2.0, caps);
        }

        static DMesh3 MakeAcuteWedge(double halfAngleDeg = 8.0, double length = 4.0, double height = 2.0)
        {
            double halfW = length * Math.Tan(halfAngleDeg * Math.PI / 180.0);
            var poly = new[] { new Vector2d(0, 0), new Vector2d(length, -halfW), new Vector2d(length, halfW) };
            int[,] caps = { { 0, 1, 2 } };
            return MakePrism(poly, 0.0, height, caps);
        }

        static DMesh3 MakeRectSheet(double w, double h, int subdiv = 3)
        {
            var m = new DMesh3(false, false, false, false);
            int[,] v = new int[subdiv, subdiv];
            for (int i = 0; i < subdiv; ++i)
                for (int j = 0; j < subdiv; ++j)
                    v[i, j] = m.AppendVertex(new Vector3d(w * i / (subdiv - 1), h * j / (subdiv - 1), 0.0));
            for (int i = 0; i < subdiv - 1; ++i)
                for (int j = 0; j < subdiv - 1; ++j) {
                    m.AppendTriangle(v[i, j], v[i + 1, j], v[i + 1, j + 1]);
                    m.AppendTriangle(v[i, j], v[i + 1, j + 1], v[i, j + 1]);
                }
            return m;
        }

        static DMesh3 RotateShift(DMesh3 src, Vector3d axis, double deg, Vector3d shift)
        {
            Matrix3d r = Matrix3d.AxisAngleD(axis.Normalized, deg);
            var m = new DMesh3(src);
            foreach (int v in m.VertexIndices()) m.SetVertex(v, r * m.GetVertex(v) + shift);
            return m;
        }

        static string CheckMO(string name, DMesh3 input, double dist, double expectedVol, double volRelTol, int expectedComps = -1, double relCell = 0.25)
        {
            var op = new MeshOffset(input, dist) { RelativeCellSize = relCell };
            bool ok = op.Compute();
            if (!ok || op.ResultStatus != MeshOffset.Status.Success)
                return $"{name}: Compute failed ({op.ResultStatus})";
            double diag = new T4IndependentOracle.TriMeshData(input).Diag;
            var lim = T4IndependentOracle.MethodLimits.ForMeshOffset(op, diag);
            string err = T4IndependentOracle.VerifyOffsetResult(input, op.Result, lim);
            if (err != "") return $"{name}: {err}";
            double vol = T4IndependentOracle.SignedVolume(op.Result);
            if (expectedVol > 0 && Math.Abs(vol - expectedVol) > volRelTol * expectedVol)
                return $"{name}: vol={vol:G7} vs expected={expectedVol:G7} (relErr={Math.Abs(vol - expectedVol) / expectedVol:G4} > {volRelTol})";
            if (expectedComps > 0) {
                int comps = T4IndependentOracle.Components(op.Result, new T4IndependentOracle.TriMeshData(op.Result)).Count;
                if (comps != expectedComps)
                    return $"{name}: comps={comps} != expected={expectedComps}";
            }
            return "";
        }

        static string CheckMMO(
            string name, DMesh3 input, MeshMiteredOffset.OffsetModes mode, double dist,
            double expectedVol, double volRelTol, int expectedComps = -1, double miterLimit = 4.0, bool inputIsOpen = false)
        {
            var op = new MeshMiteredOffset { Mesh = input, Mode = mode, Distance = dist, MiterLimit = miterLimit };
            bool ok = op.Compute();
            if (!ok || op.Status != MeshMiteredOffset.OffsetStatus.Success)
                return $"{name}: Compute failed ({op.Status}: {op.Error})";
            double diag = new T4IndependentOracle.TriMeshData(input).Diag;
            var lim = T4IndependentOracle.MethodLimits.ForMeshMiteredOffset(op, diag);
            string err = T4IndependentOracle.VerifyOffsetResult(input, op.Result, lim, inputIsOpen: inputIsOpen);
            if (err != "") return $"{name}: {err}";
            double vol = T4IndependentOracle.SignedVolume(op.Result);
            if (expectedVol > 0 && Math.Abs(vol - expectedVol) > volRelTol * expectedVol)
                return $"{name}: vol={vol:G7} vs expected={expectedVol:G7} (relErr={Math.Abs(vol - expectedVol) / expectedVol:G4} > {volRelTol})";
            if (expectedComps > 0) {
                int comps = T4IndependentOracle.Components(op.Result, new T4IndependentOracle.TriMeshData(op.Result)).Count;
                if (comps != expectedComps)
                    return $"{name}: comps={comps} != expected={expectedComps}";
            }
            return "";
        }

        [Fact]
        public void Calibration_01_TwentyKnownT4Cases_ZeroFalseAlarms()
        {
            var failures = new List<string>();
            void Run(string label, Func<string> fn) {
                var sw = System.Diagnostics.Stopwatch.StartNew();
                string e = fn();
                output.WriteLine($"[KA] {label} ({sw.ElapsedMilliseconds} ms): {(e == "" ? "PASS" : "FAIL -> " + e)}");
                if (e != "") failures.Add(e);
            }

            // 1. MeshOffset sphere outward (r=2, d=+0.4 -> polyhedral r_eff + 0.4)
            Run("01_MO_SphereOutward", () => {
                DMesh3 s = MakeSphere(Vector3d.Zero, 2.0, 5);
                double rEff = Math.Pow(3.0 * T4IndependentOracle.SignedVolume(s) / (4.0 * Math.PI), 1.0 / 3.0);
                return CheckMO("01", s, +0.4, (4.0 / 3.0) * Math.PI * Math.Pow(rEff + 0.4, 3), 0.04, 1);
            });

            // 2. MeshOffset sphere inward (r=2, d=-0.5 -> polyhedral r_eff - 0.5)
            Run("02_MO_SphereInward", () => {
                DMesh3 s = MakeSphere(Vector3d.Zero, 2.0, 5);
                double rEff = Math.Pow(3.0 * T4IndependentOracle.SignedVolume(s) / (4.0 * Math.PI), 1.0 / 3.0);
                return CheckMO("02", s, -0.5, (4.0 / 3.0) * Math.PI * Math.Pow(rEff - 0.5, 3), 0.05, 1);
            });

            // 3. MeshOffset box outward ([0,2]^3, d=+0.3 -> rounded box exact vol = 8 + 24*d + 6*pi*d^2 + 4/3*pi*d^3)
            Run("03_MO_BoxOutward", () => {
                double d = 0.3;
                double vExp = 8.0 + 24.0 * d + 6.0 * Math.PI * d * d + (4.0 / 3.0) * Math.PI * d * d * d;
                return CheckMO("03", MakeBox(Vector3d.Zero, new Vector3d(2, 2, 2)), +d, vExp, 0.03, 1);
            });

            // 4. MeshOffset box inward ([0,2]^3, d=-0.25 -> [0.25,1.75]^3, vol=3.375)
            Run("04_MO_BoxInward", () =>
                CheckMO("04", MakeBox(Vector3d.Zero, new Vector3d(2, 2, 2)), -0.25, 3.375, 0.03, 1));

            // 5. MeshOffset two boxes that MERGE when grown (gap 0.3, d=+0.25 -> 1 component!)
            Run("05_MO_TwoBoxesMerge", () => {
                DMesh3 m = MakeBox(new Vector3d(0, 0, 0), new Vector3d(2, 2, 2));
                MeshEditor.Append(m, MakeBox(new Vector3d(2.3, 0, 0), new Vector3d(4.3, 2, 2)));
                return CheckMO("05", m, +0.25, -1, 0.05, expectedComps: 1);
            });

            // 6. MeshOffset wall that VANISHES when shrunk (thickness 0.4, d=-0.3 -> Empty!)
            Run("06_MO_WallVanishes", () => {
                DMesh3 wall = MakeBox(new Vector3d(0, 0, 0), new Vector3d(4, 4, 0.4));
                var op = new MeshOffset(wall, -0.3);
                bool ok = op.Compute();
                if (ok || op.ResultStatus != MeshOffset.Status.Empty)
                    return $"06: expected Empty, got ok={ok} Status={op.ResultStatus}";
                return T4IndependentOracle.VerifyEmptyClaim(wall, 0.3, 1e-4);
            });

            // 7. MeshOffset hollow box whose cavity CLOSES when grown (cavity [0.75,1.25]^3 radius 0.25, d=+0.35 -> 1 shell!)
            Run("07_MO_HollowCloses", () => {
                DMesh3 h = MakeHollowBox(new Vector3d(0, 0, 0), new Vector3d(2, 2, 2), new Vector3d(0.75, 0.75, 0.75), new Vector3d(1.25, 1.25, 1.25));
                return CheckMO("07", h, +0.35, -1, 0.05, expectedComps: 1);
            });

            // 8. MeshOffset hollow box whose cavity stays open (cavity [0.5,1.5]^3 radius 0.5, d=+0.2 -> 2 shells!)
            Run("08_MO_HollowStaysOpen", () => {
                DMesh3 h = MakeHollowBox(new Vector3d(0, 0, 0), new Vector3d(2, 2, 2), new Vector3d(0.5, 0.5, 0.5), new Vector3d(1.5, 1.5, 1.5));
                return CheckMO("08", h, +0.2, -1, 0.05, expectedComps: 2);
            });

            // 9. MeshOffset rotated L-prism outward (odd rotation 37.3 deg)
            Run("09_MO_RotatedLPrismOutward", () => {
                DMesh3 lp = RotateShift(MakeLPrism(), new Vector3d(1, 2, 3), 37.3, new Vector3d(-5, 7, 2));
                return CheckMO("09", lp, +0.3, -1, 0.05, expectedComps: 1);
            });

            // 10. MeshOffset box at UTM coordinates (x = 500000)
            Run("10_MO_UtmBoxOutward", () => {
                DMesh3 b = MakeBox(new Vector3d(500000, 500000, 100), new Vector3d(500002, 500002, 102));
                double d = 0.3;
                double vExp = 8.0 + 24.0 * d + 6.0 * Math.PI * d * d + (4.0 / 3.0) * Math.PI * d * d * d;
                return CheckMO("10", b, +d, vExp, 0.03, 1);
            });

            // 11. MeshMiteredOffset Outward box ([0,2]^3, d=0.3 -> exact sharp box 2.6^3 = 17.576!)
            Run("11_MMO_BoxOutward", () =>
                CheckMMO("11", MakeBox(Vector3d.Zero, new Vector3d(2, 2, 2)), MeshMiteredOffset.OffsetModes.Outward, 0.3, 17.576, 1e-4, 1));

            // 12. MeshMiteredOffset Inward box ([0,2]^3, d=0.25 -> exact sharp box 1.5^3 = 3.375!)
            Run("12_MMO_BoxInward", () =>
                CheckMMO("12", MakeBox(Vector3d.Zero, new Vector3d(2, 2, 2)), MeshMiteredOffset.OffsetModes.Inward, 0.25, 3.375, 1e-4, 1));

            // 13. MeshMiteredOffset Outward two boxes that MERGE (gap 0.3, d=0.25 -> exact sharp box 4.8 x 2.5 x 2.5 = 30.0!)
            Run("13_MMO_TwoBoxesMerge", () => {
                DMesh3 m = MakeBox(new Vector3d(0, 0, 0), new Vector3d(2, 2, 2));
                MeshEditor.Append(m, MakeBox(new Vector3d(2.3, 0, 0), new Vector3d(4.3, 2, 2)));
                return CheckMMO("13", m, MeshMiteredOffset.OffsetModes.Outward, 0.25, 30.0, 1e-4, 1);
            });

            // 14. MeshMiteredOffset Inward wall that VANISHES (thickness 0.4, d=0.3 -> Compute()==true, Status==Empty!)
            Run("14_MMO_WallVanishes", () => {
                DMesh3 wall = MakeBox(new Vector3d(0, 0, 0), new Vector3d(4, 4, 0.4));
                var op = new MeshMiteredOffset { Mesh = wall, Mode = MeshMiteredOffset.OffsetModes.Inward, Distance = 0.3 };
                bool ok = op.Compute();
                if (!ok || op.Status != MeshMiteredOffset.OffsetStatus.Empty)
                    return $"14: expected ok=true & Empty, got ok={ok} Status={op.Status}";
                return T4IndependentOracle.VerifyEmptyClaim(wall, 0.3, 1e-4);
            });

            // 15. MeshMiteredOffset Outward hollow box whose cavity CLOSES (cavity [1.5,2.5]^3, d=0.6 -> exact box 5.2^3 = 140.608, 1 shell!)
            Run("15_MMO_HollowCloses", () => {
                DMesh3 h = MakeHollowBox(new Vector3d(0, 0, 0), new Vector3d(4, 4, 4), new Vector3d(1.5, 1.5, 1.5), new Vector3d(2.5, 2.5, 2.5));
                return CheckMMO("15", h, MeshMiteredOffset.OffsetModes.Outward, 0.6, 140.608, 1e-4, 1);
            });

            // 16. MeshMiteredOffset Outward sharp 16-deg wedge with MiterLimit=2.0 bevel clamp!
            Run("16_MMO_AcuteWedgeBevelClamp", () => {
                DMesh3 w = MakeAcuteWedge(8.0, 4.0, 2.0);
                return CheckMMO("16", w, MeshMiteredOffset.OffsetModes.Outward, 0.2, -1, 1e-3, 1, miterLimit: 2.0);
            });

            // 17. MeshMiteredOffset Outward sphere (r=2, d=0.3, 48-tri sphere)
            Run("17_MMO_SphereOutward", () => {
                DMesh3 s = MakeSphere(Vector3d.Zero, 2.0, 3);
                return CheckMMO("17", s, MeshMiteredOffset.OffsetModes.Outward, 0.3, -1, 0.05, 1, miterLimit: 4.0);
            });

            // 18. MeshMiteredOffset Inward L-prism (non-convex reflex edge)
            Run("18_MMO_LPrismInward", () =>
                CheckMMO("18", MakeLPrism(), MeshMiteredOffset.OffsetModes.Inward, 0.2, -1, 1e-3, 1));

            // 19. MeshMiteredOffset DoubleSided open flat sheet ([0,2]x[0,2], d=0.15 -> exact box vol = 1.2!)
            Run("19_MMO_DoubleSidedOpenSheet", () =>
                CheckMMO("19", MakeRectSheet(2.0, 2.0, 3), MeshMiteredOffset.OffsetModes.DoubleSided, 0.15, 1.2, 1e-4, 1, inputIsOpen: true));

            // 20. MeshMiteredOffset DoubleSided closed cube ([0,2]^3, d=0.2 -> exact hollow shell 2.4^3 - 1.6^3 = 9.728, 2 shells!)
            Run("20_MMO_DoubleSidedClosedCube", () =>
                CheckMMO("20", MakeBox(Vector3d.Zero, new Vector3d(2, 2, 2)), MeshMiteredOffset.OffsetModes.DoubleSided, 0.2, 9.728, 1e-4, 2));

            output.WriteLine($"[T4 Calibration] 20 known-answer cases complete: false alarms = {failures.Count}/20");
            Assert.Empty(failures);
        }

        /// <summary>
        /// Probes 5 representative scenarios (1 per planted fault file) and prints exact clean-vs-faulty
        /// metrics plus the independent oracle verdict. Used during private planted-fault calibration.
        /// </summary>
        [Fact]
        public void Calibration_02_PlantedFaultTargets_CleanBaseline()
        {
            // Fault Target 1 (MeshOffset.cs): distance error on box outward (default cell)
            {
                DMesh3 box = MakeBox(Vector3d.Zero, new Vector3d(2, 2, 2));
                var op = new MeshOffset(box, +0.4) { RelativeCellSize = 0.25 };
                Assert.True(op.Compute());
                double diag = new T4IndependentOracle.TriMeshData(box).Diag;
                var lim = T4IndependentOracle.MethodLimits.ForMeshOffset(op, diag);
                string err = T4IndependentOracle.VerifyOffsetResult(box, op.Result, lim);
                double maxX = double.NegativeInfinity;
                foreach (int v in op.Result.VertexIndices()) maxX = Math.Max(maxX, op.Result.GetVertex(v).x);
                output.WriteLine($"[PF1 MeshOffset dist] vol={T4IndependentOracle.SignedVolume(op.Result):F6} maxX={maxX:F6} bandDev={op.BandDeviation:G5} cert={op.BandCertified} oracle='{err}'");
                Assert.Equal("", err);
            }

            // Fault Target 2 (MeshOffsetMissing.cs): small missing patch (< 0.5% of area) on thin secondary part recovered by RefineMissingSurface
            {
                // Big box [0,4]x[0,4]x[0,2] (inset -0.3 -> area ~42.2) + thin small box [5,5.75]x[0,0.75]x[0,0.64]
                // (inset -0.3 leaves 0.15x0.15x0.04 chip of area ~0.069 = 0.16% of total area, thinner than cell=0.075!)
                DMesh3 m = MakeBox(new Vector3d(0, 0, 0), new Vector3d(4, 4, 2));
                MeshEditor.Append(m, MakeBox(new Vector3d(5.0, 0.0, 0.0), new Vector3d(5.75, 0.75, 0.64)));
                var op = new MeshOffset(m, -0.3) { RelativeCellSize = 0.25 };
                Assert.True(op.Compute());
                double diag = new T4IndependentOracle.TriMeshData(m).Diag;
                var lim = T4IndependentOracle.MethodLimits.ForMeshOffset(op, diag);
                string err = T4IndependentOracle.VerifyOffsetResult(m, op.Result, lim, maxMissingSamplesPerTri: 10);
                int comps = T4IndependentOracle.Components(op.Result, new T4IndependentOracle.TriMeshData(op.Result)).Count;
                output.WriteLine($"[PF2 MeshOffsetMissing <0.5% area] comps={comps} area={T4IndependentOracle.SurfaceArea(op.Result):F4} vol={T4IndependentOracle.SignedVolume(op.Result):F4} refineFactor={op.MissingRefineFactor} surfComplete={op.SurfaceComplete} cert={op.BandCertified} oracle='{err}'");
                Assert.Equal("", err);
            }

            // Fault Target 3 (MeshMiteredOffset.cs): 1% of distance position shift on box outward (exact sharp box)
            {
                DMesh3 box = MakeBox(Vector3d.Zero, new Vector3d(2, 2, 2));
                var op = new MeshMiteredOffset { Mesh = box, Mode = MeshMiteredOffset.OffsetModes.Outward, Distance = 0.4 };
                Assert.True(op.Compute());
                double diag = new T4IndependentOracle.TriMeshData(box).Diag;
                var lim = T4IndependentOracle.MethodLimits.ForMeshMiteredOffset(op, diag);
                string err = T4IndependentOracle.VerifyOffsetResult(box, op.Result, lim);
                double maxX = double.NegativeInfinity;
                foreach (int v in op.Result.VertexIndices()) maxX = Math.Max(maxX, op.Result.GetVertex(v).x);
                output.WriteLine($"[PF3 MeshMiteredOffset 1% pos] vol={T4IndependentOracle.SignedVolume(op.Result):F6} maxX={maxX:F6} oracle='{err}'");
                Assert.Equal("", err);
            }

            // Fault Target 4 (MeshMiteredOffset.EdgeWedges.cs): broken/missing convex edge wedge on acute wedge
            {
                DMesh3 w = MakeAcuteWedge(12.0, 4.0, 2.0);
                var op = new MeshMiteredOffset { Mesh = w, Mode = MeshMiteredOffset.OffsetModes.Outward, Distance = 0.25, MiterLimit = 2.0 };
                Assert.True(op.Compute());
                double diag = new T4IndependentOracle.TriMeshData(w).Diag;
                var lim = T4IndependentOracle.MethodLimits.ForMeshMiteredOffset(op, diag);
                string err = T4IndependentOracle.VerifyOffsetResult(w, op.Result, lim);
                output.WriteLine($"[PF4 EdgeWedges] vol={T4IndependentOracle.SignedVolume(op.Result):F6} area={T4IndependentOracle.SurfaceArea(op.Result):F4} oracle='{err}'");
                Assert.Equal("", err);
            }

            // Fault Target 5 (MeshMiteredOffset.ConvexInset.cs): broken inward convex inset (wrong inset distance / side)
            {
                DMesh3 box = MakeBox(Vector3d.Zero, new Vector3d(4, 4, 4));
                var op = new MeshMiteredOffset { Mesh = box, Mode = MeshMiteredOffset.OffsetModes.Inward, Distance = 0.5 };
                Assert.True(op.Compute());
                double diag = new T4IndependentOracle.TriMeshData(box).Diag;
                var lim = T4IndependentOracle.MethodLimits.ForMeshMiteredOffset(op, diag);
                string err = T4IndependentOracle.VerifyOffsetResult(box, op.Result, lim);
                output.WriteLine($"[PF5 ConvexInset] vol={T4IndependentOracle.SignedVolume(op.Result):F6} oracle='{err}'");
                Assert.Equal("", err);
            }
        }
    }
}
