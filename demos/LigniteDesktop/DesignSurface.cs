using System;
using System.Collections.Generic;
using System.Globalization;
using System.Linq;
using System.Numerics;
using System.Text;

namespace LigniteDesktop
{
    /// <summary> How a <see cref="DesignSurface"/> combines with existing ground when computing targets and cut/fill. </summary>
    public enum DesignSurfaceKind
    {
        /// <summary> Excavation only: effective target is <c>min(existing, raw)</c>; never prescribes fill. </summary>
        CutOnly,
        /// <summary> Embankment/dump only: effective target is <c>max(existing, raw)</c>; never prescribes cut. </summary>
        FillOnly,
        /// <summary> General grading surface: raw target everywhere (both cut and fill allowed). </summary>
        Mixed
    }

    /// <summary>
    /// Provenance record for a <see cref="DesignSurface"/>. Records the rule inputs that generated the surface so
    /// validation can confirm the target was derived from rules and never from the held-out comparison epoch (e.g. E2 / 2025).
    /// </summary>
    public sealed class DesignSurfaceProvenance
    {
        public string Source { get; init; } = "Custom";
        public string BaseEpochName { get; init; } = "procedural";
        /// <summary> Must stay false for any surface validated against a future survey epoch. </summary>
        public bool UsesFutureEpoch { get; init; }
        public double FloorZ { get; init; }
        public int BenchCount { get; init; }
        public double BenchHeightM { get; init; }
        public double BatterDeg { get; init; }
        public double WorkingBermM { get; init; }
        public double FinalWallBermM { get; init; }
        public double MiningDirectionRad { get; init; }
        public string Note { get; init; } = "";
    }

    /// <summary>
    /// Rule parameters for a directional benched pit design: working berms on the advancing face (Abbauseite)
    /// and narrower final-wall berms on the opposite side, using eccentric strictly-nested convex benches.
    /// Every bench face keeps the exact batter angle (never steeper) and every berm is flat.
    /// </summary>
    public sealed class DirectionalPitParameters
    {
        public PitDesignParameters Base { get; set; } = new PitDesignParameters();
        /// <summary> Azimuth (radians, +X = 0, +Y = pi/2) toward which the working side advances. </summary>
        public double MiningDirectionRad { get; set; } = 0.0;
        /// <summary>
        /// Berm width on the final (non-working) wall side in metres.
        /// 0 = derive from <see cref="PitDesignParameters.RampWidthM"/> (or <see cref="PitSlopeSizing.MinBerm"/> when site layers are passed).
        /// Must satisfy RampWidthM &lt;= FinalWallBermM &lt;= WorkingBermM.
        /// </summary>
        public double FinalWallBermM { get; set; } = 0.0;
    }

    /// <summary> One bench of a directional eccentric pit design. </summary>
    public sealed class DirectionalBench
    {
        public int Index;               // 1-based from bottom
        public double ToeZ, CrestZ;
        public double ShiftX, ShiftY;   // bench-floor centre offset along mining direction
        public double ToeD, CrestD;     // signed distance relative to shifted floor outline
        public double BermAtWorkingM, BermAtFinalM;
    }

    /// <summary>
    /// Rule-based target surface for cut-to-design earthworks. Wraps either a symmetric <see cref="PitDesign"/>,
    /// a directional working/final-wall eccentric bench stack, or a custom pure height callback.
    /// All outputs are NON-CERTIFIED design aids.
    /// </summary>
    public sealed class DesignSurface
    {
        readonly Func<double, double, double> _rawZ;
        readonly Func<double, double, double> _existingZ;

        public string Name { get; }
        public DesignSurfaceKind Kind { get; }
        public DesignSurfaceProvenance Provenance { get; }
        public PitDesign SymmetricDesign { get; }
        public PitFloor Floor { get; }
        public double WallRunM { get; }
        public double TanBatter { get; }
        public double WorkingBermM { get; }
        public double FinalWallBermM { get; }
        public double ShiftPerBenchM { get; }
        public double MidBermM { get; }
        public double MiningDirectionRad { get; }
        public double TopZ { get; }
        public IReadOnlyList<DirectionalBench> Benches { get; }
        public IReadOnlyList<string> Issues { get; }
        public bool Valid => Issues.Count == 0;

        DesignSurface(
            string name,
            DesignSurfaceKind kind,
            DesignSurfaceProvenance provenance,
            Func<double, double, double> rawZ,
            Func<double, double, double> existingZ,
            PitDesign symmetricDesign,
            PitFloor floor,
            double wallRunM,
            double tanBatter,
            double workingBermM,
            double finalWallBermM,
            double shiftPerBenchM,
            double midBermM,
            double miningDirectionRad,
            double topZ,
            List<DirectionalBench> benches,
            List<string> issues)
        {
            Name = name;
            Kind = kind;
            Provenance = provenance;
            _rawZ = rawZ;
            _existingZ = existingZ;
            SymmetricDesign = symmetricDesign;
            Floor = floor;
            WallRunM = wallRunM;
            TanBatter = tanBatter;
            WorkingBermM = workingBermM;
            FinalWallBermM = finalWallBermM;
            ShiftPerBenchM = shiftPerBenchM;
            MidBermM = midBermM;
            MiningDirectionRad = miningDirectionRad;
            TopZ = topZ;
            Benches = benches ?? new List<DirectionalBench>();
            Issues = issues ?? new List<string>();
        }

        /// <summary> Raw design elevation before clamping against existing ground. </summary>
        public double RawZ(double x, double y) => _rawZ(x, y);

        /// <summary>
        /// Effective target elevation at (x, y) applying <see cref="Kind"/>:
        /// CutOnly returns min(existing, raw), FillOnly returns max(existing, raw), Mixed returns raw.
        /// </summary>
        public double TargetZ(double x, double y)
        {
            double r = _rawZ(x, y);
            if (!double.IsFinite(r)) return r;
            if (_existingZ == null || Kind == DesignSurfaceKind.Mixed) return r;
            double e = _existingZ(x, y);
            if (!double.IsFinite(e)) return double.NaN;
            return Kind == DesignSurfaceKind.CutOnly ? Math.Min(e, r) : Math.Max(e, r);
        }

        /// <summary> Target elevation at integer sample column (gx, gy), matching <see cref="DgmTileStore.CellHeight"/> cell centres (gx + 0.5, gy + 0.5). </summary>
        public double TargetAtCell(int gx, int gy) => TargetZ(gx + 0.5, gy + 0.5);

        /// <summary>
        /// Signed distance to the shifted floor of 1-based bench <paramref name="benchIndex"/>.
        /// Returns NaN if this surface is not a bench-stack design.
        /// </summary>
        public double BenchSignedDistance(int benchIndex, double x, double y)
        {
            if (Floor == null || benchIndex < 1 || benchIndex > Benches.Count) return double.NaN;
            var b = Benches[benchIndex - 1];
            return Floor.SignedDistance(x - b.ShiftX, y - b.ShiftY);
        }

        /// <summary>
        /// Centreline of a bench wall toe/offset contour for 1-based bench <paramref name="benchIndex"/> over [theta0, theta1].
        /// Uses the bench's shifted floor frame so eccentric directional pits keep exact stand-off on every azimuth.
        /// </summary>
        public List<Vector2> BenchLine(int benchIndex, double d, double theta0, double theta1, double stepM = 10.0)
        {
            var pts = new List<Vector2>();
            if (Floor == null || benchIndex < 1 || benchIndex > Benches.Count) return pts;
            var b = Benches[benchIndex - 1];
            double cx = Floor.Cx + b.ShiftX, cy = Floor.Cy + b.ShiftY;
            double sd0 = Floor.SignedDistance(Floor.Cx, Floor.Cy);
            if (!(sd0 < d)) return pts;
            double lo = theta0, hi = theta1;
            if (!(hi > lo)) return pts;
            // estimate arc length to pick sample count
            double rEst = Math.Max(10.0, Floor.MaxVertexDistance + Math.Max(0.0, d));
            int segs = Math.Max(2, (int)Math.Ceiling((hi - lo) * rEst / Math.Max(2.0, stepM)));
            for (int i = 0; i <= segs; ++i) {
                double th = lo + (hi - lo) * i / segs;
                double ux = Math.Cos(th), uy = Math.Sin(th);
                double a = 0.0, zhi = Floor.MaxVertexDistance + Math.Max(d, 0.0) + 10.0;
                for (int it = 0; it < 64; ++it) {
                    double mid = 0.5 * (a + zhi);
                    if (Floor.SignedDistance(Floor.Cx + mid * ux, Floor.Cy + mid * uy) < d) a = mid; else zhi = mid;
                }
                double t = 0.5 * (a + zhi);
                pts.Add(new Vector2((float)(cx + t * ux), (float)(cy + t * uy)));
            }
            return pts;
        }

        /// <summary> Adapter wrapping an existing symmetric <see cref="PitDesign"/>. </summary>
        public static DesignSurface FromPitDesign(
            PitDesign design,
            Func<double, double, double> existingZ = null,
            DesignSurfaceKind kind = DesignSurfaceKind.CutOnly,
            string baseEpochName = "procedural",
            string name = "SymmetricPitDesign")
        {
            if (design == null) throw new ArgumentNullException(nameof(design));
            var issues = new List<string>(design.Issues);
            var benches = new List<DirectionalBench>(design.Benches.Count);
            foreach (var b in design.Benches) {
                benches.Add(new DirectionalBench {
                    Index = b.Index, ToeZ = b.ToeZ, CrestZ = b.CrestZ,
                    ShiftX = 0.0, ShiftY = 0.0,
                    ToeD = b.ToeD, CrestD = b.CrestD,
                    BermAtWorkingM = design.BermWidthM, BermAtFinalM = design.BermWidthM
                });
            }
            var prov = new DesignSurfaceProvenance {
                Source = "PitDesign",
                BaseEpochName = baseEpochName ?? "procedural",
                UsesFutureEpoch = false,
                FloorZ = design.P.FloorZ,
                BenchCount = design.P.BenchCount,
                BenchHeightM = design.P.BenchHeightM,
                BatterDeg = design.P.BatterDeg,
                WorkingBermM = design.BermWidthM,
                FinalWallBermM = design.BermWidthM,
                MiningDirectionRad = 0.0,
                Note = design.Valid ? "" : string.Join("; ", design.Issues)
            };
            return new DesignSurface(
                name, kind, prov, design.DesignZ, existingZ, design, design.Floor,
                design.WallRunM, design.TanBatter, design.BermWidthM, design.BermWidthM,
                0.0, design.BermWidthM, 0.0, design.TopZ, benches, issues);
        }

        /// <summary>
        /// Creates a directional benched pit design surface using eccentric strictly-nested convex benches.
        /// At every bench step, the floor contour shifts by <c>0.5 * (WorkingBerm - FinalWallBerm)</c> along
        /// <see cref="DirectionalPitParameters.MiningDirectionRad"/> and expands outward by
        /// <c>WallRun + 0.5 * (WorkingBerm + FinalWallBerm)</c>.
        /// Result:
        /// - Advancing side (+miningDir): exact working berm (<see cref="WorkingBermM"/>).
        /// - Final-wall side (-miningDir): exact final-wall berm (<see cref="FinalWallBermM"/>).
        /// - Every wall face has exact slope <c>tan(BatterDeg)</c> (never steeper), every berm is flat,
        ///   and benches strictly nest by at least <see cref="FinalWallBermM"/>.
        /// </summary>
        public static DesignSurface FromDirectionalRules(
            PitFloor floor,
            DirectionalPitParameters dp,
            Func<double, double, double> existingZ = null,
            DesignSurfaceKind kind = DesignSurfaceKind.CutOnly,
            string baseEpochName = "procedural",
            string name = "DirectionalPitDesign")
        {
            if (floor == null) throw new ArgumentNullException(nameof(floor));
            dp ??= new DirectionalPitParameters();
            var p = dp.Base ?? new PitDesignParameters();
            var issues = new List<string>();

            if (p.BenchCount < 1) issues.Add("BenchCount must be at least 1");
            if (!double.IsFinite(p.BenchHeightM) || !(p.BenchHeightM > 0.0)) issues.Add("bench height must be finite and positive");
            else if (p.BenchHeightM > p.Spec.Reach + 1e-9) issues.Add($"bench height {p.BenchHeightM:F1} m exceeds the wheel's reach {p.Spec.Reach:F0} m");
            else if (p.BenchHeightM > p.Spec.MaxBench + 1e-9) issues.Add($"bench height {p.BenchHeightM:F1} m exceeds the machine's maximum bench {p.Spec.MaxBench:F1} m");
            if (!double.IsFinite(p.BatterDeg) || !(p.BatterDeg > 5.0 && p.BatterDeg < 80.0)) issues.Add("batter angle out of range");
            if (!double.IsFinite(p.FloorZ)) issues.Add("floor elevation must be finite");
            if (!double.IsFinite(dp.MiningDirectionRad)) issues.Add("mining direction must be finite");
            if (!double.IsFinite(p.BermWidthM) || p.BermWidthM < 0.0) issues.Add("working berm width must be finite and non-negative");
            if (!double.IsFinite(dp.FinalWallBermM) || dp.FinalWallBermM < 0.0) issues.Add("final-wall berm width must be finite and non-negative");

            double tanB = double.IsFinite(p.BatterDeg) ? Math.Tan(p.BatterDeg * Math.PI / 180.0) : double.NaN;
            double wallRun = double.IsFinite(tanB) && tanB > 1e-9 && double.IsFinite(p.BenchHeightM) ? p.BenchHeightM / tanB : double.PositiveInfinity;
            double minWorking = PitDesign.WorkingBerm(p, out _, out double beltOffset);
            double workBerm = double.IsFinite(p.BermWidthM) && p.BermWidthM > 0.0 ? p.BermWidthM : minWorking;
            if (!p.FinalWall && workBerm < minWorking - 1e-9)
                issues.Add($"working berm {workBerm:F1} m is below the machine minimum {minWorking:F1} m");

            double finalBerm = double.IsFinite(dp.FinalWallBermM) && dp.FinalWallBermM > 0.0 ? dp.FinalWallBermM : Math.Min(workBerm, p.RampWidthM);
            if (!double.IsFinite(finalBerm) || finalBerm < p.RampWidthM - 1e-9)
                issues.Add($"final-wall berm {finalBerm:F1} m is narrower than the ramp {p.RampWidthM:F1} m");
            if (!double.IsFinite(finalBerm) || finalBerm > workBerm + 1e-9)
                issues.Add($"final-wall berm {finalBerm:F1} m exceeds working berm {workBerm:F1} m");

            double inscribed = -floor.SignedDistance(floor.Cx, floor.Cy);
            if (inscribed < beltOffset + 30.0)
                issues.Add($"the floor is too small: inscribed radius {inscribed:F0} m must exceed belt offset + 30 m = {beltOffset + 30.0:F0} m");

            // Bench-scale stability check (same rule as PitDesign: physically impossible faces are refused)
            if (double.IsFinite(p.BatterDeg) && p.BatterDeg > 5.0 && p.BatterDeg < 80.0 && double.IsFinite(p.BenchHeightM) && p.BenchHeightM > 0.0) {
                var benchFs = p.BenchFs ?? PitSlopeSizing.DefaultBenchFs(p);
                for (int b = 1; b <= Math.Max(1, p.BenchCount); ++b) {
                    double toeZ = p.FloorZ + (b - 1) * p.BenchHeightM;
                    double fs = benchFs(toeZ, p.BatterDeg);
                    if (!(fs >= p.MinBenchFs)) {
                        issues.Add($"bench {b} face at {p.BatterDeg:F1} deg has factor of safety {fs:F2} below {p.MinBenchFs:F2}: unstable");
                        break;
                    }
                }
            }
            if (!p.FinalWall && double.IsFinite(wallRun) && double.IsFinite(p.BenchHeightM) && double.IsFinite(workBerm)) {
                double workCycle = wallRun + workBerm;
                double slopeDeg = Math.Atan2(p.BenchHeightM, workCycle) * 180.0 / Math.PI;
                if (slopeDeg > p.BeltMaxGradeDeg + 1e-9)
                    issues.Add($"working slope belt grade {slopeDeg:F1} deg exceeds {p.BeltMaxGradeDeg:F0} deg: widen the berm");
            }

            double dir = dp.MiningDirectionRad;
            double ux = Math.Cos(dir), uy = Math.Sin(dir);
            double midBerm = 0.5 * (workBerm + finalBerm);
            double delta = 0.5 * (workBerm - finalBerm);
            double cycle = wallRun + midBerm;
            int nb = Math.Max(1, p.BenchCount);
            double topZ = p.FloorZ + nb * p.BenchHeightM;

            var benches = new List<DirectionalBench>(nb);
            for (int b = 0; b < nb; ++b) {
                double toeD = b * cycle;
                benches.Add(new DirectionalBench {
                    Index = b + 1,
                    ToeZ = p.FloorZ + b * p.BenchHeightM,
                    CrestZ = p.FloorZ + (b + 1) * p.BenchHeightM,
                    ShiftX = b * delta * ux,
                    ShiftY = b * delta * uy,
                    ToeD = toeD,
                    CrestD = toeD + wallRun,
                    BermAtWorkingM = workBerm,
                    BermAtFinalM = finalBerm
                });
            }

            // Copy arrays so RawZ does not depend on external mutation of parameters
            var bArr = benches.ToArray();
            double floorZ = p.FloorZ, benchH = p.BenchHeightM;
            double RawEval(double x, double y)
            {
                for (int b = 0; b < bArr.Length; ++b) {
                    var bn = bArr[b];
                    double d = floor.SignedDistance(x - bn.ShiftX, y - bn.ShiftY);
                    if (d <= bn.ToeD) return bn.ToeZ;
                    if (d <= bn.CrestD) return bn.ToeZ + (d - bn.ToeD) * tanB;
                }
                var last = bArr[bArr.Length - 1];
                double dLast = floor.SignedDistance(x - last.ShiftX, y - last.ShiftY);
                double dTopOuter = last.CrestD + midBerm;
                if (dLast <= dTopOuter) return topZ;
                return topZ + (dLast - dTopOuter) * tanB;
            }

            var prov = new DesignSurfaceProvenance {
                Source = "DirectionalPitRules",
                BaseEpochName = baseEpochName ?? "procedural",
                UsesFutureEpoch = false,
                FloorZ = floorZ,
                BenchCount = nb,
                BenchHeightM = benchH,
                BatterDeg = p.BatterDeg,
                WorkingBermM = workBerm,
                FinalWallBermM = finalBerm,
                MiningDirectionRad = dir,
                Note = issues.Count == 0 ? "" : string.Join("; ", issues)
            };

            return new DesignSurface(
                name, kind, prov, RawEval, existingZ, null, floor,
                wallRun, tanB, workBerm, finalBerm, delta, midBerm, dir, topZ, benches, issues);
        }

        /// <summary>
        /// Creates a rule-based directional pit design directly from a <see cref="DgmTileStore"/> (epoch E0 only)
        /// using the existing pit floor/rim contour fit (<see cref="PitFit"/>) and optional seam base callback.
        /// Never reads any future survey epoch.
        /// </summary>
        public static DesignSurface FromTerrainRules(
            DgmTileStore store,
            DirectionalPitParameters dp,
            double cellM = 25.0,
            Func<double, double, double> seamBaseZ = null,
            bool narrowDown = false,
            double minFitShare = 0.9,
            double minWindowShare = 0.9,
            string baseEpochName = "E0")
        {
            if (store == null) throw new ArgumentNullException(nameof(store));
            dp ??= new DirectionalPitParameters();
            var p = (dp.Base ?? new PitDesignParameters()).Clone();
            Func<double, double, double> sample = (x, y) => store.SampleHeight(x, y);
            var fit = PitFit.FromTerrain(sample, 0.0, 0.0, store.WidthMetres, store.HeightMetres, cellM, p, minFitShare, minWindowShare, seamBaseZ, narrowDown);
            if (!fit.Ok) {
                var bad = new List<string> { "PitFit failed: " + fit.Note };
                var prov = new DesignSurfaceProvenance {
                    Source = "DirectionalPitRules",
                    BaseEpochName = baseEpochName ?? "E0",
                    UsesFutureEpoch = false,
                    Note = bad[0]
                };
                return new DesignSurface("UnfittedDirectionalPit", DesignSurfaceKind.CutOnly, prov,
                    sample, sample, null, null,
                    0, 0, 0, 0, 0, 0, dp.MiningDirectionRad, 0, new List<DirectionalBench>(), bad);
            }
            p.FloorZ = fit.DesignFloorZ;
            p.BenchCount = Math.Max(1, fit.BenchCount);
            var dpResolved = new DirectionalPitParameters {
                Base = p,
                MiningDirectionRad = dp.MiningDirectionRad,
                FinalWallBermM = dp.FinalWallBermM
            };
            return FromDirectionalRules(fit.Floor, dpResolved, sample, DesignSurfaceKind.CutOnly, baseEpochName);
        }

        /// <summary> Creates a custom pure design surface (for procedural tests, grading pads, or dump surfaces). </summary>
        public static DesignSurface FromFunction(
            Func<double, double, double> rawZ,
            DesignSurfaceKind kind = DesignSurfaceKind.CutOnly,
            Func<double, double, double> existingZ = null,
            string name = "CustomDesignSurface",
            string baseEpochName = "procedural",
            double floorZ = 0.0)
        {
            if (rawZ == null) throw new ArgumentNullException(nameof(rawZ));
            var prov = new DesignSurfaceProvenance {
                Source = "Custom",
                BaseEpochName = baseEpochName ?? "procedural",
                UsesFutureEpoch = false,
                FloorZ = floorZ
            };
            return new DesignSurface(name, kind, prov, rawZ, existingZ, null, null,
                0, 0, 0, 0, 0, 0, 0, floorZ, new List<DirectionalBench>(), new List<string>());
        }

        /// <summary>
        /// Helper returning a new <see cref="DesignSurface"/> identical to this one except bound to a fresh
        /// <paramref name="existingZ"/> source (e.g., to evaluate CutOnly against a translated store).
        /// </summary>
        public DesignSurface WithExisting(Func<double, double, double> existingZ)
            => new DesignSurface(Name, Kind, Provenance, _rawZ, existingZ, SymmetricDesign, Floor,
                WallRunM, TanBatter, WorkingBermM, FinalWallBermM, ShiftPerBenchM, MidBermM, MiningDirectionRad,
                TopZ, Benches.ToList(), Issues.ToList());

        /// <summary> Adapts this surface as a column target callback for <see cref="SurveyReconciliation.Reconcile"/>. </summary>
        public Func<int, int, double> ToReconciliationPlan() => (gx, gy) => TargetAtCell(gx, gy);

        /// <summary> Computes the gridded cut/fill difference between <paramref name="current"/> and this design over [x0, y0]..[x1, y1]. </summary>
        public CutFillGrid ComputeCutFill(Func<double, double, double> current, double x0, double y0, double x1, double y1, double cellM, double onTargetTolM = 0.05)
            => CutFillGrid.Compute(current, TargetZ, x0, y0, x1, y1, cellM, onTargetTolM);

        /// <summary> Computes the gridded cut/fill difference over the whole <paramref name="store"/>. </summary>
        public CutFillGrid ComputeCutFill(DgmTileStore store, double cellM, double onTargetTolM = 0.05)
        {
            if (store == null) throw new ArgumentNullException(nameof(store));
            return CutFillGrid.Compute((x, y) => store.SampleHeight(x, y), TargetZ, 0.0, 0.0, store.WidthMetres, store.HeightMetres, cellM, onTargetTolM);
        }

        /// <summary> Independent exact cut/fill reconciliation via <see cref="SurveyReconciliation"/> (over = dug below target, under = still above target). </summary>
        public SurveyReport ReconcileExact(DgmTileStore store, bool withReference = true, (int cx0, int cy0, int cx1, int cy1)? chunkRange = null, bool computeUntouched = false)
        {
            if (store == null) throw new ArgumentNullException(nameof(store));
            List<(string name, double lo, double hi)> bands = null;
            if (Benches.Count > 0) {
                bands = new List<(string, double, double)>();
                bands.Add(("below floor", double.NegativeInfinity, Benches[0].ToeZ));
                foreach (var b in Benches) bands.Add(("bench " + b.Index, b.ToeZ, b.CrestZ));
                bands.Add(("above top", Benches[Benches.Count - 1].CrestZ, double.PositiveInfinity));
            }
            return SurveyReconciliation.Reconcile(store, ToReconciliationPlan(), bands, computeUntouched: computeUntouched, withReference: withReference, chunkRange: chunkRange);
        }
    }

    /// <summary>
    /// Gridded cut/fill difference map (<c>delta = current - target</c>) inside the Lignite demo.
    /// Positive delta means material must be cut; negative delta means fill (or over-excavation when CutOnly).
    /// Provides volumes, cell counts, extrema, and overlap metrics (IoU) for non-circular epoch diagnostics.
    /// </summary>
    public sealed class CutFillGrid
    {
        public double X0 { get; private set; }
        public double Y0 { get; private set; }
        public double CellM { get; private set; }
        public int Nx { get; private set; }
        public int Ny { get; private set; }
        public double OnTargetTolM { get; private set; }
        /// <summary> Signed height difference <c>current - target</c> at each cell centre (NaN if either surface is non-finite). </summary>
        public double[] DeltaZ { get; private set; }
        /// <summary> Total volume where current &gt; target (m3). </summary>
        public double CutM3 { get; private set; }
        /// <summary> Total volume where target &gt; current (m3). </summary>
        public double FillM3 { get; private set; }
        /// <summary> Cut minus fill (m3). </summary>
        public double NetM3 => CutM3 - FillM3;
        public int CutCells { get; private set; }
        public int FillCells { get; private set; }
        public int OnTargetCells { get; private set; }
        public int InvalidCells { get; private set; }
        public double MaxCutM { get; private set; }
        public double MaxFillM { get; private set; }

        public double DeltaAt(int ix, int iy) => DeltaZ[ix + iy * Nx];
        public (double X, double Y) CellCenter(int ix, int iy) => (X0 + (ix + 0.5) * CellM, Y0 + (iy + 0.5) * CellM);

        public static CutFillGrid Compute(
            Func<double, double, double> current,
            Func<double, double, double> target,
            double x0, double y0, double x1, double y1,
            double cellM,
            double onTargetTolM = 0.05)
        {
            if (current == null) throw new ArgumentNullException(nameof(current));
            if (target == null) throw new ArgumentNullException(nameof(target));
            if (!double.IsFinite(cellM) || !(cellM > 0.0)) throw new ArgumentOutOfRangeException(nameof(cellM));
            if (!double.IsFinite(x0) || !double.IsFinite(y0) || !double.IsFinite(x1) || !double.IsFinite(y1) || !(x1 > x0) || !(y1 > y0))
                throw new ArgumentException("window must be finite and have positive extent");
            if (!double.IsFinite(onTargetTolM) || onTargetTolM < 0.0) throw new ArgumentOutOfRangeException(nameof(onTargetTolM));

            long nxL = Math.Max(1L, (long)Math.Floor((x1 - x0) / cellM));
            long nyL = Math.Max(1L, (long)Math.Floor((y1 - y0) / cellM));
            if (nxL > int.MaxValue || nyL > int.MaxValue) throw new ArgumentOutOfRangeException(nameof(cellM), "grid dimensions exceed supported range");
            int nx = (int)nxL, ny = (int)nyL;
            int totalCells = checked(nx * ny);
            var g = new CutFillGrid {
                X0 = x0, Y0 = y0, CellM = cellM, Nx = nx, Ny = ny, OnTargetTolM = onTargetTolM,
                DeltaZ = new double[totalCells]
            };
            double area = cellM * cellM;
            double cut = 0.0, fill = 0.0, maxCut = 0.0, maxFill = 0.0;
            int cutN = 0, fillN = 0, onN = 0, invN = 0;

            for (int iy = 0; iy < ny; ++iy) {
                double y = y0 + (iy + 0.5) * cellM;
                for (int ix = 0; ix < nx; ++ix) {
                    double x = x0 + (ix + 0.5) * cellM;
                    double c = current(x, y);
                    double t = target(x, y);
                    int idx = ix + iy * nx;
                    if (!double.IsFinite(c) || !double.IsFinite(t)) {
                        g.DeltaZ[idx] = double.NaN;
                        invN++;
                        continue;
                    }
                    double d = c - t;
                    g.DeltaZ[idx] = d;
                    if (d > 0.0) {
                        cut += d * area;
                        if (d > maxCut) maxCut = d;
                    } else if (d < 0.0) {
                        fill += (-d) * area;
                        if (-d > maxFill) maxFill = -d;
                    }
                    if (d > g.OnTargetTolM) cutN++;
                    else if (d < -g.OnTargetTolM) fillN++;
                    else onN++;
                }
            }
            g.CutM3 = cut;
            g.FillM3 = fill;
            g.MaxCutM = maxCut;
            g.MaxFillM = maxFill;
            g.CutCells = cutN;
            g.FillCells = fillN;
            g.OnTargetCells = onN;
            g.InvalidCells = invN;
            return g;
        }

        /// <summary>
        /// Volumetric intersection-over-union of the cut regions (<c>delta &gt; thresholdM</c>) between two aligned grids.
        /// Used in Phase 2 to compare predicted rule-based cut vs. actual epoch cut (E0 - E2) without circularity.
        /// Note: subsurface geology in the demo is synthetic geology, so spatial IoU against 2025 (E2) is not a real-world mine-plan benchmark.
        /// Returns 1.0 when both cut volumes are zero, 0.0 when only one cuts.
        /// </summary>
        public static double CutVolumeIoU(CutFillGrid a, CutFillGrid b, double thresholdM = 0.0)
        {
            if (a == null) throw new ArgumentNullException(nameof(a));
            if (b == null) throw new ArgumentNullException(nameof(b));
            if (a.Nx != b.Nx || a.Ny != b.Ny || a.X0 != b.X0 || a.Y0 != b.Y0 || a.CellM != b.CellM)
                throw new ArgumentException("grids must have matching dimensions, origin, and cell size");
            if (!double.IsFinite(thresholdM) || thresholdM < 0.0) throw new ArgumentOutOfRangeException(nameof(thresholdM));
            double inter = 0.0, union = 0.0;
            for (int i = 0; i < a.DeltaZ.Length; ++i) {
                double da = a.DeltaZ[i], db = b.DeltaZ[i];
                if (!double.IsFinite(da) || !double.IsFinite(db)) continue;
                double ca = da > thresholdM ? da : 0.0;
                double cb = db > thresholdM ? db : 0.0;
                inter += Math.Min(ca, cb);
                union += Math.Max(ca, cb);
            }
            return union > 0.0 ? inter / union : 1.0;
        }

        /// <summary>
        /// Progress summary relative to an initial grid: fraction of initial cut volume removed and any new over-cut.
        /// </summary>
        public (double RemovedFraction, double RemainingCutM3, double OverCutM3) ProgressFrom(CutFillGrid initial)
        {
            if (initial == null) throw new ArgumentNullException(nameof(initial));
            double frac = initial.CutM3 > 0.0 ? Math.Clamp(1.0 - CutM3 / initial.CutM3, -10.0, 1.0) : 1.0;
            return (frac, CutM3, FillM3);
        }

        public string Summary()
            => string.Format(CultureInfo.InvariantCulture,
                "CutFillGrid {0}x{1} @{2:F1} m: cut {3:F1} m3 ({4} cells, max {5:F2} m), fill/over {6:F1} m3 ({7} cells, max {8:F2} m), on-target {9} cells",
                Nx, Ny, CellM, CutM3, CutCells, MaxCutM, FillM3, FillCells, MaxFillM, OnTargetCells);
    }
}
