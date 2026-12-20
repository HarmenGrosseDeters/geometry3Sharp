using System;
using System.Collections.Generic;
using System.Globalization;
using System.Text;

namespace LigniteDesktop
{
    /// <summary>
    /// Economic parameters for ultimate pit limit optimization (Lerchs &amp; Grossmann 1965).
    /// Values are expressed in bank cubic metres (bcm) and metric tonnes.
    /// All outputs are non-certified engineering planning diagnostics.
    /// </summary>
    public sealed class PitEconomics
    {
        public double CoalPricePerTonne { get; init; } = 12.0;
        public double CoalDensityTPerM3 { get; init; } = 1.3;
        public double CoalMiningCostPerM3 { get; init; } = 2.0;
        public double WasteCostPerM3 { get; init; } = 2.0;
        public double HaulCostPerM3Per100mDepth { get; init; } = 0.0;
        /// <summary> Datum elevation for depth-dependent haul cost; NaN uses the maximum terrain elevation in the model. </summary>
        public double ReferenceZ { get; init; } = double.NaN;

        /// <summary> Gross coal revenue per bank m³ at revenue factor 1.0. </summary>
        public double CoalRevenuePerM3 => CoalPricePerTonne * CoalDensityTPerM3;

        /// <summary> Net value per bank m³ of coal before stripping (gross revenue minus coal mining cost). </summary>
        public double CoalNetValuePerM3 => CoalRevenuePerM3 - CoalMiningCostPerM3;

        /// <summary> Break-even stripping ratio (m³ waste per m³ coal) at datum depth and revenue factor 1.0. </summary>
        public double BreakEvenStripRatio => WasteCostPerM3 > 0.0
            ? CoalNetValuePerM3 / WasteCostPerM3
            : (CoalNetValuePerM3 > 0.0 ? double.PositiveInfinity : 0.0);

        /// <summary> Constructs economics directly from a target break-even stripping ratio (m³ waste / m³ coal). </summary>
        public static PitEconomics FromBreakEvenStripRatio(
            double breakEvenStripRatio,
            double wasteCostPerM3 = 1.0,
            double coalDensityTPerM3 = 1.3,
            double haulCostPerM3Per100mDepth = 0.0)
        {
            if (!double.IsFinite(breakEvenStripRatio) || breakEvenStripRatio < 0.0)
                throw new ArgumentOutOfRangeException(nameof(breakEvenStripRatio));
            if (!double.IsFinite(wasteCostPerM3) || !(wasteCostPerM3 > 0.0))
                throw new ArgumentOutOfRangeException(nameof(wasteCostPerM3));
            if (!double.IsFinite(coalDensityTPerM3) || !(coalDensityTPerM3 > 0.0))
                throw new ArgumentOutOfRangeException(nameof(coalDensityTPerM3));
            if (!double.IsFinite(haulCostPerM3Per100mDepth) || haulCostPerM3Per100mDepth < 0.0)
                throw new ArgumentOutOfRangeException(nameof(haulCostPerM3Per100mDepth));

            return new PitEconomics {
                CoalPricePerTonne = (breakEvenStripRatio * wasteCostPerM3) / coalDensityTPerM3,
                CoalDensityTPerM3 = coalDensityTPerM3,
                CoalMiningCostPerM3 = 0.0,
                WasteCostPerM3 = wasteCostPerM3,
                HaulCostPerM3Per100mDepth = haulCostPerM3Per100mDepth
            };
        }

        public void Validate()
        {
            if (!double.IsFinite(CoalPricePerTonne) || CoalPricePerTonne < 0.0)
                throw new ArgumentOutOfRangeException(nameof(CoalPricePerTonne));
            if (!double.IsFinite(CoalDensityTPerM3) || !(CoalDensityTPerM3 > 0.0))
                throw new ArgumentOutOfRangeException(nameof(CoalDensityTPerM3));
            if (!double.IsFinite(CoalMiningCostPerM3) || CoalMiningCostPerM3 < 0.0)
                throw new ArgumentOutOfRangeException(nameof(CoalMiningCostPerM3));
            if (!double.IsFinite(WasteCostPerM3) || WasteCostPerM3 < 0.0)
                throw new ArgumentOutOfRangeException(nameof(WasteCostPerM3));
            if (!double.IsFinite(HaulCostPerM3Per100mDepth) || HaulCostPerM3Per100mDepth < 0.0)
                throw new ArgumentOutOfRangeException(nameof(HaulCostPerM3Per100mDepth));
            if (!double.IsNaN(ReferenceZ) && !double.IsFinite(ReferenceZ))
                throw new ArgumentOutOfRangeException(nameof(ReferenceZ));
        }
    }

    /// <summary>
    /// Overall slope angle constraint (degrees from horizontal) for Lerchs–Grossmann precedence cones.
    /// Supports both uniform slopes and azimuth-dependent slopes (Khalokakaie 1999/2000).
    /// </summary>
    public sealed class PitSlopeRule
    {
        readonly Func<double, double> _angleDeg;
        public string Description { get; }

        PitSlopeRule(Func<double, double> angleDeg, string description)
        {
            _angleDeg = angleDeg;
            Description = description;
        }

        /// <summary> Uniform overall slope angle in all azimuth directions. </summary>
        public static PitSlopeRule Uniform(double slopeDeg)
        {
            if (!double.IsFinite(slopeDeg) || slopeDeg <= 1.0 || slopeDeg >= 89.0)
                throw new ArgumentOutOfRangeException(nameof(slopeDeg), "slope angle must be in (1, 89) degrees");
            return new PitSlopeRule(_ => slopeDeg, string.Format(CultureInfo.InvariantCulture, "uniform {0:F1} deg", slopeDeg));
        }

        /// <summary>
        /// Smooth directional slope varying from <paramref name="workingSlopeDeg"/> on the advancing wall
        /// (+<paramref name="miningDirectionRad"/>) to <paramref name="finalWallSlopeDeg"/> on the rear wall (-direction).
        /// Azimuth follows standard math angle: 0 = +X (east), +pi/2 = +Y (north).
        /// </summary>
        public static PitSlopeRule Directional(double workingSlopeDeg, double finalWallSlopeDeg, double miningDirectionRad)
        {
            if (!double.IsFinite(workingSlopeDeg) || workingSlopeDeg <= 1.0 || workingSlopeDeg >= 89.0)
                throw new ArgumentOutOfRangeException(nameof(workingSlopeDeg), "slope angle must be in (1, 89) degrees");
            if (!double.IsFinite(finalWallSlopeDeg) || finalWallSlopeDeg <= 1.0 || finalWallSlopeDeg >= 89.0)
                throw new ArgumentOutOfRangeException(nameof(finalWallSlopeDeg), "slope angle must be in (1, 89) degrees");
            if (!double.IsFinite(miningDirectionRad))
                throw new ArgumentOutOfRangeException(nameof(miningDirectionRad));

            double lo = Math.Min(workingSlopeDeg, finalWallSlopeDeg);
            double hi = Math.Max(workingSlopeDeg, finalWallSlopeDeg);
            return new PitSlopeRule(
                az => {
                    double t = 0.5 * (1.0 + Math.Cos(az - miningDirectionRad));
                    return Math.Clamp(finalWallSlopeDeg + (workingSlopeDeg - finalWallSlopeDeg) * t, lo, hi);
                },
                string.Format(CultureInfo.InvariantCulture, "directional work={0:F1} final={1:F1} deg dir={2:F1} deg",
                    workingSlopeDeg, finalWallSlopeDeg, miningDirectionRad * 180.0 / Math.PI));
        }

        /// <summary> Custom azimuth-dependent slope rule (<c>atan2(dy, dx)</c> in radians -> degrees). </summary>
        public static PitSlopeRule Custom(Func<double, double> slopeDegAtAzimuth, string description = "custom")
        {
            if (slopeDegAtAzimuth == null) throw new ArgumentNullException(nameof(slopeDegAtAzimuth));
            return new PitSlopeRule(az => {
                double deg = slopeDegAtAzimuth(az);
                if (!double.IsFinite(deg) || deg <= 1.0 || deg >= 89.0)
                    throw new InvalidOperationException($"custom slope rule returned invalid angle {deg} at azimuth {az}");
                return deg;
            }, description ?? "custom");
        }

        /// <summary> Slope angle (degrees) for a wall rising along horizontal offset direction (<c>dx</c>, <c>dy</c>). </summary>
        public double AngleDeg(double azimuthRad) => _angleDeg(azimuthRad);
    }

    /// <summary> Minimal non-dominated precedence offset (<c>dx</c>, <c>dy</c>, <c>dk &gt;= 1</c>). </summary>
    public readonly struct ConeOffset : IEquatable<ConeOffset>
    {
        public readonly int Dx, Dy, Dk;
        public ConeOffset(int dx, int dy, int dk) { Dx = dx; Dy = dy; Dk = dk; }
        public bool Equals(ConeOffset other) => Dx == other.Dx && Dy == other.Dy && Dk == other.Dk;
        public override bool Equals(object obj) => obj is ConeOffset o && Equals(o);
        public override int GetHashCode() => HashCode.Combine(Dx, Dy, Dk);
        public override string ToString() => $"({Dx},{Dy},{Dk})";
    }

    /// <summary>
    /// Regular 3D block model for ultimate pit limit optimization.
    /// Stores active blocks below the starting terrain surface <c>E0</c> (never reads future epochs).
    /// </summary>
    public sealed class BlockModel3D
    {
        public double X0 { get; init; }
        public double Y0 { get; init; }
        public double Z0 { get; init; }
        public double CellM { get; init; }
        public double BenchHeightM { get; init; }
        public int Nx { get; init; }
        public int Ny { get; init; }
        public int Nz { get; init; }
        public string BaseEpochName { get; init; } = "procedural";
        public PitEconomics Economics { get; init; }

        /// <summary> Starting terrain elevation per column (<c>ix + iy * Nx</c>). </summary>
        public double[] ExistingZ { get; init; }

        /// <summary> True for columns that may not be mined (e.g. protected infrastructure or boundary margins). </summary>
        public bool[] ForbiddenColumn { get; init; }

        /// <summary> Bank m³ of coal (class 3) per cell (<c>ix + Nx * (iy + Ny * iz)</c>); NaN for air/missing. </summary>
        public double[] CoalM3 { get; init; }

        /// <summary> Bank m³ of waste (non-coal) per cell. </summary>
        public double[] WasteM3 { get; init; }

        /// <summary> Depth below <see cref="PitEconomics.ReferenceZ"/> datum (m, clamped &gt;= 0) per cell. </summary>
        public double[] DepthM { get; init; }

        /// <summary> Optional direct block values (used by <see cref="FromValues"/>; overrides revenue/cost calculation). </summary>
        public double[] DirectValue { get; init; }

        public int TotalCells => checked(Nx * Ny * Nz);
        public int CellIndex(int ix, int iy, int iz) => ix + Nx * (iy + Ny * iz);
        public int ColIndex(int ix, int iy) => ix + iy * Nx;

        /// <summary> Evaluates net economic value of cell <paramref name="idx"/> at the given revenue factor. </summary>
        public double ValueAt(int idx, double revenueFactor)
        {
            if (DirectValue != null) {
                if (revenueFactor != 1.0)
                    throw new ArgumentException("revenueFactor must be 1.0 for DirectValue models built with FromValues", nameof(revenueFactor));
                return DirectValue[idx];
            }
            double c = CoalM3[idx], w = WasteM3[idx];
            if (!double.IsFinite(c) || !double.IsFinite(w)) return double.NaN;
            double v = c + w;
            if (v <= 0.0) return 0.0;
            double haul = Economics.HaulCostPerM3Per100mDepth * (DepthM[idx] / 100.0) * v;
            double coalNet = Economics.CoalRevenuePerM3 * revenueFactor - Economics.CoalMiningCostPerM3;
            return c * coalNet - w * Economics.WasteCostPerM3 - haul;
        }

        /// <summary> Builds a 3D block model directly from an explicit array of net block values (for exact oracle tests). </summary>
        public static BlockModel3D FromValues(
            int nx, int ny, int nz,
            double cellM, double benchHeightM,
            double[] values,
            double x0 = 0.0, double y0 = 0.0, double z0 = 0.0,
            double[] existingZ = null,
            bool[] forbiddenColumn = null,
            string baseEpochName = "procedural")
        {
            if (nx <= 0 || ny <= 0 || nz <= 0) throw new ArgumentOutOfRangeException(nameof(nx), "grid dimensions must be positive");
            if (!double.IsFinite(cellM) || !(cellM > 0.0)) throw new ArgumentOutOfRangeException(nameof(cellM));
            if (!double.IsFinite(benchHeightM) || !(benchHeightM > 0.0)) throw new ArgumentOutOfRangeException(nameof(benchHeightM));
            if (!double.IsFinite(x0) || !double.IsFinite(y0) || !double.IsFinite(z0)) throw new ArgumentException("origin must be finite");
            int total = checked(nx * ny * nz);
            if (values == null || values.Length != total) throw new ArgumentException("values length must equal nx*ny*nz");
            var ex = existingZ ?? new double[nx * ny];
            if (existingZ == null) {
                double top = z0 + nz * benchHeightM;
                Array.Fill(ex, top);
            } else if (ex.Length != nx * ny) {
                throw new ArgumentException("existingZ length must equal nx*ny");
            }
            if (forbiddenColumn != null && forbiddenColumn.Length != nx * ny)
                throw new ArgumentException("forbiddenColumn length must equal nx*ny");

            return new BlockModel3D {
                X0 = x0, Y0 = y0, Z0 = z0,
                CellM = cellM, BenchHeightM = benchHeightM,
                Nx = nx, Ny = ny, Nz = nz,
                BaseEpochName = baseEpochName ?? "procedural",
                ExistingZ = (double[])ex.Clone(),
                ForbiddenColumn = forbiddenColumn != null ? (bool[])forbiddenColumn.Clone() : new bool[nx * ny],
                DirectValue = (double[])values.Clone()
            };
        }

        /// <summary> Builds a 3D block model from a <see cref="DgmTileStore"/> and its attached or default geology model. </summary>
        public static BlockModel3D FromStore(
            DgmTileStore store,
            double cellM,
            double benchHeightM,
            PitEconomics economics,
            Func<double, double, bool> keepOut = null,
            double baseZ = double.NaN,
            string baseEpochName = "E0")
        {
            if (store == null) throw new ArgumentNullException(nameof(store));
            return FromCallbacks(
                (x, y) => store.SampleHeight(x, y),
                (x, y, zTop, zBot) => store.CoalThicknessBetween(x, y, zTop, zBot),
                (x, y) => store.SeamZ(x, y).baseZ,
                0.0, 0.0, store.WidthMetres, store.HeightMetres,
                cellM, benchHeightM, economics, keepOut, baseZ, double.NaN, baseEpochName);
        }

        /// <summary> Builds a 3D block model from general terrain and geology callbacks (strictly pre-dig epoch only). </summary>
        public static BlockModel3D FromCallbacks(
            Func<double, double, double> existingZ,
            Func<double, double, double, double, double> coalThicknessBetween,
            Func<double, double, double> seamBaseZ,
            double x0, double y0, double x1, double y1,
            double cellM, double benchHeightM,
            PitEconomics economics,
            Func<double, double, bool> keepOut = null,
            double zMinOverride = double.NaN,
            double zMaxOverride = double.NaN,
            string baseEpochName = "procedural")
        {
            if (existingZ == null) throw new ArgumentNullException(nameof(existingZ));
            if (coalThicknessBetween == null) throw new ArgumentNullException(nameof(coalThicknessBetween));
            if (economics == null) throw new ArgumentNullException(nameof(economics));
            economics.Validate();
            if (!double.IsFinite(cellM) || !(cellM > 0.0)) throw new ArgumentOutOfRangeException(nameof(cellM));
            if (!double.IsFinite(benchHeightM) || !(benchHeightM > 0.0)) throw new ArgumentOutOfRangeException(nameof(benchHeightM));
            if (!double.IsFinite(x0) || !double.IsFinite(y0) || !double.IsFinite(x1) || !double.IsFinite(y1) || !(x1 > x0) || !(y1 > y0))
                throw new ArgumentException("domain must be finite and have positive extent");

            double nxD = Math.Floor((x1 - x0) / cellM);
            double nyD = Math.Floor((y1 - y0) / cellM);
            if (!double.IsFinite(nxD) || !double.IsFinite(nyD) || nxD > int.MaxValue || nyD > int.MaxValue)
                throw new ArgumentOutOfRangeException(nameof(cellM), "grid dimensions overflow");
            int nx = Math.Max(1, (int)nxD);
            int ny = Math.Max(1, (int)nyD);
            var ex = new double[checked(nx * ny)];
            var forb = new bool[ex.Length];

            double zMin = double.PositiveInfinity, zMax = double.NegativeInfinity;
            for (int iy = 0; iy < ny; ++iy) {
                double y = y0 + (iy + 0.5) * cellM;
                for (int ix = 0; ix < nx; ++ix) {
                    double x = x0 + (ix + 0.5) * cellM;
                    int col = ix + iy * nx;
                    double z = existingZ(x, y);
                    ex[col] = z;
                    if (keepOut != null && keepOut(x, y)) forb[col] = true;
                    if (!double.IsFinite(z)) { forb[col] = true; continue; }
                    if (z > zMax) zMax = z;
                    if (z < zMin) zMin = z;
                    if (seamBaseZ != null) {
                        double sb = seamBaseZ(x, y);
                        if (double.IsFinite(sb) && sb < zMin) zMin = sb;
                    }
                }
            }
            if (double.IsFinite(zMinOverride)) zMin = zMinOverride;
            if (double.IsFinite(zMaxOverride)) zMax = zMaxOverride;
            if (!double.IsFinite(zMin) || !double.IsFinite(zMax) || zMax <= zMin)
                throw new ArgumentException("no finite elevation range in domain");

            double z0 = Math.Floor(zMin / benchHeightM) * benchHeightM;
            double zTop = Math.Ceiling(zMax / benchHeightM) * benchHeightM;
            double nzD = Math.Round((zTop - z0) / benchHeightM);
            if (!double.IsFinite(nzD) || nzD > int.MaxValue)
                throw new ArgumentOutOfRangeException(nameof(benchHeightM), "vertical dimensions overflow");
            int nz = Math.Max(1, (int)nzD);
            int total = checked(nx * ny * nz);
            double area = cellM * cellM;
            double refZ = double.IsNaN(economics.ReferenceZ) ? zMax : economics.ReferenceZ;

            var coal = new double[total];
            var waste = new double[total];
            var depth = new double[total];
            Array.Fill(coal, double.NaN);
            Array.Fill(waste, double.NaN);

            for (int iy = 0; iy < ny; ++iy) {
                double y = y0 + (iy + 0.5) * cellM;
                for (int ix = 0; ix < nx; ++ix) {
                    double x = x0 + (ix + 0.5) * cellM;
                    int col = ix + iy * nx;
                    double surf = ex[col];
                    if (!double.IsFinite(surf)) continue;
                    for (int iz = 0; iz < nz; ++iz) {
                        double bz0 = z0 + iz * benchHeightM;
                        double bz1 = bz0 + benchHeightM;
                        if (bz0 >= surf) break; // air block above starting terrain
                        double top = Math.Min(bz1, surf);
                        double h = top - bz0;
                        if (h <= 0.0) continue;
                        double ch = coalThicknessBetween(x, y, top, bz0);
                        if (!double.IsFinite(ch)) ch = 0.0;
                        ch = Math.Clamp(ch, 0.0, h);
                        int idx = ix + nx * (iy + ny * iz);
                        coal[idx] = ch * area;
                        waste[idx] = (h - ch) * area;
                        depth[idx] = Math.Max(0.0, refZ - 0.5 * (bz0 + top));
                    }
                }
            }

            return new BlockModel3D {
                X0 = x0, Y0 = y0, Z0 = z0,
                CellM = cellM, BenchHeightM = benchHeightM,
                Nx = nx, Ny = ny, Nz = nz,
                BaseEpochName = baseEpochName ?? "procedural",
                Economics = economics,
                ExistingZ = ex,
                ForbiddenColumn = forb,
                CoalM3 = coal,
                WasteM3 = waste,
                DepthM = depth
            };
        }
    }

    /// <summary>
    /// Result of a Lerchs–Grossmann / Picard maximum-weight closure solve on a regular 3D block model
    /// with discretised slope cones (truncated to <c>maxConeLevels</c> vertical steps) and integer-rounded block weights.
    /// </summary>
    public sealed class UltimatePitShellResult
    {
        public int Nx { get; init; }
        public int Ny { get; init; }
        public int Nz { get; init; }
        public double X0 { get; init; }
        public double Y0 { get; init; }
        public double Z0 { get; init; }
        public double CellM { get; init; }
        public double BenchHeightM { get; init; }
        public double RevenueFactor { get; init; }
        public string BaseEpochName { get; init; } = "";
        public string SlopeDescription { get; init; } = "";
        public IReadOnlyList<ConeOffset> Offsets { get; init; }

        public bool[] Selected { get; init; }
        public double[] ShellZ { get; init; }
        public double[] ExistingZ { get; init; }

        public int ActiveBlocks { get; init; }
        public int PrunedBlocks { get; init; }
        public int ForbiddenBlocks { get; init; }
        public int SelectedBlocks { get; init; }
        public long ArcCount { get; init; }

        public double TotalValue { get; init; }
        public double CoalVolumeM3 { get; init; }
        public double WasteVolumeM3 { get; init; }
        public double CoalTonnes { get; init; }
        public double CutVolumeM3 { get; init; }
        public double StrippingRatio => CoalVolumeM3 > 0.0 ? WasteVolumeM3 / CoalVolumeM3 : double.PositiveInfinity;

        public double ScaleFactor { get; init; }
        public long TotalPositiveScaled { get; init; }
        public long MinCutScaled { get; init; }
        public long SelectedScaled { get; init; }
        public double MaxQuantizationErrorBound { get; init; }
        public bool ClosureFeasible { get; init; }
        public bool DualityExact { get; init; }
        /// <summary>
        /// True when the closure satisfies every precedence arc in <see cref="Offsets"/> and Dinic's own max-flow equals
        /// the min-cut on the integer-rounded network. Optimality relative to unrounded <c>double</c> weights is bounded
        /// by at most <c>2 * MaxQuantizationErrorBound</c>, and slopes are enforced by the discretised <see cref="Offsets"/> cone.
        /// </summary>
        public bool SolverSelfCheckPassed => ClosureFeasible && DualityExact;

        public bool IsMined(int ix, int iy, int iz)
        {
            if (ix < 0 || ix >= Nx || iy < 0 || iy >= Ny || iz < 0 || iz >= Nz) return false;
            return Selected[ix + Nx * (iy + Ny * iz)];
        }

        int TryColIndex(double x, double y)
        {
            if (!double.IsFinite(x) || !double.IsFinite(y)) return -1;
            double fx = Math.Floor((x - X0) / CellM);
            double fy = Math.Floor((y - Y0) / CellM);
            if (!double.IsFinite(fx) || !double.IsFinite(fy) || fx < 0.0 || fy < 0.0 || fx >= Nx || fy >= Ny) return -1;
            return (int)fx + (int)fy * Nx;
        }

        /// <summary> Cell-aligned shell elevation at (<paramref name="x"/>, <paramref name="y"/>); NaN outside model bounds. </summary>
        public double SampleShellZ(double x, double y)
        {
            int col = TryColIndex(x, y);
            return col >= 0 ? ShellZ[col] : double.NaN;
        }

        /// <summary> Wraps the solved pit shell as a <see cref="DesignSurface"/> for cut/fill, scheduling, and epoch checks. </summary>
        public DesignSurface ToDesignSurface(Func<double, double, double> existingZ = null, string name = "UltimatePitShell")
        {
            var ex = existingZ ?? ((x, y) => {
                int col = TryColIndex(x, y);
                return col >= 0 ? ExistingZ[col] : double.NaN;
            });
            return DesignSurface.FromFunction(
                SampleShellZ,
                DesignSurfaceKind.CutOnly,
                ex,
                name: name,
                baseEpochName: BaseEpochName,
                floorZ: Z0);
        }

        public string Summary()
        {
            var ci = CultureInfo.InvariantCulture;
            return string.Format(ci,
                "UltimatePitShell rf={0:F2} [{1}] blocks={2} (active={3}, pruned={4}, forb={5}, arcs={6}) selfCheck={7} value={8:F0} cut={9:F0} m3 coal={10:F0} m3 ({11:F0} t) waste={12:F0} m3 SR={13:F2}",
                RevenueFactor, SlopeDescription, SelectedBlocks, ActiveBlocks, PrunedBlocks, ForbiddenBlocks, ArcCount,
                SolverSelfCheckPassed, TotalValue, CutVolumeM3, CoalVolumeM3, CoalTonnes, WasteVolumeM3, StrippingRatio);
        }
    }

    /// <summary>
    /// Ultimate pit limit solver using Lerchs &amp; Grossmann (1965) precedence closure reduced via
    /// Picard (1976) to minimum s-t cut, solved with iterative Dinic (1970) max-flow on scaled 64-bit integer capacities.
    /// Every returned solution runs an internal self-check (<see cref="UltimatePitShellResult.SolverSelfCheckPassed"/>)
    /// verifying closure feasibility on the discretised cone and strong duality of Dinic's own flow on the integer-rounded weights.
    /// </summary>
    public static class UltimatePitShellSolver
    {
        const long CapacityBudget = 1L << 56;
        public const int MaxActiveNodes = 500_000;
        public const long MaxArcs = 20_000_000L;
        const long InfCapacity = 1L << 60;

        public const int MaxConeRadiusCells = 20;

        /// <summary>
        /// Builds a minimal non-dominated set of precedence offsets (<c>dx, dy, dk &gt;= 1</c>) enforcing
        /// <see cref="PitSlopeRule"/> up to <paramref name="maxConeLevels"/> vertical steps.
        /// Because the stencil is discretised on the regular grid and truncated at <paramref name="maxConeLevels"/>,
        /// walls taller than <paramref name="maxConeLevels"/> benches enforce the transitive hull of those offsets
        /// (check or increase <paramref name="maxConeLevels"/> when tighter azimuth accuracy is needed on deep pits).
        /// Always includes vertical offset <c>(0, 0, 1)</c> so overhangs are impossible.
        /// Throws <see cref="ArgumentOutOfRangeException"/> if the required horizontal stencil radius exceeds <see cref="MaxConeRadiusCells"/>.
        /// </summary>
        public static List<ConeOffset> BuildConeOffsets(double cellM, double benchHeightM, PitSlopeRule slope, int maxConeLevels = 4)
        {
            if (!double.IsFinite(cellM) || !(cellM > 0.0)) throw new ArgumentOutOfRangeException(nameof(cellM));
            if (!double.IsFinite(benchHeightM) || !(benchHeightM > 0.0)) throw new ArgumentOutOfRangeException(nameof(benchHeightM));
            if (slope == null) throw new ArgumentNullException(nameof(slope));
            if (maxConeLevels < 1 || maxConeLevels > 16) throw new ArgumentOutOfRangeException(nameof(maxConeLevels));

            // Find the horizontal radius bounding all candidate offsets up to maxConeLevels (0.25 deg resolution).
            double maxReach = 0.0;
            for (int a = 0; a < 1440; ++a) {
                double rad = slope.AngleDeg(a * Math.PI / 720.0) * Math.PI / 180.0;
                double r = (maxConeLevels * benchHeightM) / Math.Tan(rad);
                if (!double.IsFinite(r) || r < 0.0)
                    throw new ArgumentOutOfRangeException(nameof(slope), "slope reach is not finite");
                if (r > maxReach) maxReach = r;
            }
            double maxRD = Math.Ceiling(maxReach / cellM) + 1.0;
            if (!double.IsFinite(maxRD) || maxRD > MaxConeRadiusCells)
                throw new ArgumentOutOfRangeException(nameof(cellM),
                    $"cone stencil radius {maxRD:F0} exceeds maximum supported {MaxConeRadiusCells} cells; increase cellM, steepen slope, or lower maxConeLevels");
            int maxR = Math.Max(1, (int)maxRD);

            // Enumerate all required (dx, dy, dk) tuples sorted by ascending dk, then distance.
            var candidates = new List<ConeOffset>();
            for (int dk = 1; dk <= maxConeLevels; ++dk) {
                double zRise = dk * benchHeightM;
                for (int dy = -maxR; dy <= maxR; ++dy) {
                    for (int dx = -maxR; dx <= maxR; ++dx) {
                        if (dx == 0 && dy == 0) continue;
                        double dist = Math.Sqrt((double)(dx * dx + dy * dy)) * cellM;
                        double az = Math.Atan2(dy, dx);
                        double tanS = Math.Tan(slope.AngleDeg(az) * Math.PI / 180.0);
                        double reach = zRise / tanS;
                        if (dist <= reach * (1.0 + 1e-12))
                            candidates.Add(new ConeOffset(dx, dy, dk));
                    }
                }
            }

            // Sort deterministically: ascending dk, then ascending dx^2+dy^2, dy, dx.
            candidates.Sort((a, b) => {
                int c = a.Dk.CompareTo(b.Dk);
                if (c != 0) return c;
                c = (a.Dx * a.Dx + a.Dy * a.Dy).CompareTo(b.Dx * b.Dx + b.Dy * b.Dy);
                if (c != 0) return c;
                c = a.Dy.CompareTo(b.Dy);
                return c != 0 ? c : a.Dx.CompareTo(b.Dx);
            });

            // Keep an offset unless it can be composed from already-kept offsets staying inside the axis-aligned
            // box between (0,0) and (dx,dy) — guaranteeing grid-boundary feasibility on every rectangular domain.
            var kept = new List<ConeOffset> { new ConeOffset(0, 0, 1) };
            var minBox = new Dictionary<(int x, int y), int>();
            var queue = new Queue<(int x, int y, int k)>();

            bool IsBoxReachable(int tx, int ty, int tk)
            {
                int xLo = Math.Min(0, tx), xHi = Math.Max(0, tx);
                int yLo = Math.Min(0, ty), yHi = Math.Max(0, ty);
                minBox.Clear();
                minBox[(0, 0)] = 0;
                queue.Clear();
                queue.Enqueue((0, 0, 0));
                while (queue.Count > 0) {
                    var (cx, cy, ck) = queue.Dequeue();
                    if (ck > minBox[(cx, cy)]) continue;
                    for (int i = 1; i < kept.Count; ++i) {
                        var o = kept[i];
                        int nx = cx + o.Dx, ny = cy + o.Dy, nk = ck + o.Dk;
                        if (nk > tk || nx < xLo || nx > xHi || ny < yLo || ny > yHi) continue;
                        if (nx == tx && ny == ty) return true;
                        if (!minBox.TryGetValue((nx, ny), out int prev) || nk < prev) {
                            minBox[(nx, ny)] = nk;
                            queue.Enqueue((nx, ny, nk));
                        }
                    }
                }
                return false;
            }

            foreach (var cand in candidates) {
                if (cand.Dx == 0 && cand.Dy == 0) continue;
                if (IsBoxReachable(cand.Dx, cand.Dy, cand.Dk)) continue;
                kept.Add(cand);
            }

            return kept;
        }

        /// <summary> Checks whether a boolean block selection satisfies all precedence offsets (ignoring inactive air blocks when <paramref name="active"/> is provided). </summary>
        public static bool CheckSlopeClosure(int nx, int ny, int nz, bool[] selected, IReadOnlyList<ConeOffset> offsets, bool[] active = null)
        {
            if (selected == null || offsets == null) return false;
            for (int iz = 0; iz < nz; ++iz) {
                for (int iy = 0; iy < ny; ++iy) {
                    for (int ix = 0; ix < nx; ++ix) {
                        if (!selected[ix + nx * (iy + ny * iz)]) continue;
                        for (int k = 0; k < offsets.Count; ++k) {
                            var o = offsets[k];
                            int jx = ix + o.Dx, jy = iy + o.Dy, jz = iz + o.Dk;
                            if (jx < 0 || jx >= nx || jy < 0 || jy >= ny || jz < 0 || jz >= nz) continue;
                            int jidx = jx + nx * (jy + ny * jz);
                            if (active != null && !active[jidx]) continue;
                            if (!selected[jidx]) return false;
                        }
                    }
                }
            }
            return true;
        }

        /// <summary> Solves a sequence of nested pit shells across ascending revenue factors (Whittle / LG parameterization). </summary>
        public static List<UltimatePitShellResult> SolveNested(
            BlockModel3D model, PitSlopeRule slope, IReadOnlyList<double> revenueFactors, int maxConeLevels = 4)
        {
            if (revenueFactors == null) throw new ArgumentNullException(nameof(revenueFactors));
            var list = new List<UltimatePitShellResult>(revenueFactors.Count);
            foreach (double rf in revenueFactors)
                list.Add(Solve(model, slope, rf, maxConeLevels));
            return list;
        }

        /// <summary> Solves the exact ultimate pit shell for <paramref name="model"/> under <paramref name="slope"/>. </summary>
        public static UltimatePitShellResult Solve(
            BlockModel3D model, PitSlopeRule slope, double revenueFactor = 1.0, int maxConeLevels = 4)
        {
            if (model == null) throw new ArgumentNullException(nameof(model));
            if (slope == null) throw new ArgumentNullException(nameof(slope));
            if (!double.IsFinite(revenueFactor) || revenueFactor < 0.0)
                throw new ArgumentOutOfRangeException(nameof(revenueFactor));

            int nx = model.Nx, ny = model.Ny, nz = model.Nz;
            int total = checked(nx * ny * nz);
            var offsets = BuildConeOffsets(model.CellM, model.BenchHeightM, slope, maxConeLevels);

            // 1. Identify active cells (below terrain) and forbidden cells (keep-out / missing-data columns + downward cones).
            //    Open-air cells above finite terrain act as 0-weight pass-through nodes so pruned offset transitivity
            //    holds across valleys, trenches, and existing pits (Findings #1 and #2).
            var active = new bool[total];
            var values = new double[total];
            var forbidden = new bool[total];
            int activeCount = 0;

            for (int iz = 0; iz < nz; ++iz) {
                for (int iy = 0; iy < ny; ++iy) {
                    for (int ix = 0; ix < nx; ++ix) {
                        int col = ix + iy * nx;
                        int idx = ix + nx * (iy + ny * iz);
                        if (model.ForbiddenColumn[col]) forbidden[idx] = true;
                        double v = model.ValueAt(idx, revenueFactor);
                        if (!double.IsFinite(v)) continue;
                        active[idx] = true;
                        values[idx] = v;
                        activeCount++;
                    }
                }
            }

            // Propagate forbidden flags downward through ALL cells (active, air, and missing-data columns):
            // any block whose upward cone touches a forbidden block is unmineable.
            var q = new Queue<int>();
            for (int i = 0; i < total; ++i)
                if (forbidden[i]) q.Enqueue(i);
            while (q.Count > 0) {
                int idx = q.Dequeue();
                int ix = idx % nx;
                int tmp = idx / nx;
                int iy = tmp % ny;
                int iz = tmp / ny;
                for (int k = 0; k < offsets.Count; ++k) {
                    var o = offsets[k];
                    int px = ix - o.Dx, py = iy - o.Dy, pz = iz - o.Dk;
                    if (px < 0 || px >= nx || py < 0 || py >= ny || pz < 0 || pz >= nz) continue;
                    int pidx = px + nx * (py + ny * pz);
                    if (forbidden[pidx]) continue;
                    forbidden[pidx] = true;
                    q.Enqueue(pidx);
                }
            }

            int forbiddenCount = 0;
            for (int i = 0; i < total; ++i)
                if (active[i] && forbidden[i]) forbiddenCount++;

            // 2. Exact positive-cone pruning: keep every non-forbidden cell (active or 0-weight air pass-through)
            //    reachable upward from at least one positive mineable block.
            var keep = new bool[total];
            for (int i = 0; i < total; ++i) {
                if (active[i] && !forbidden[i] && values[i] > 0.0) {
                    keep[i] = true;
                    q.Enqueue(i);
                }
            }
            while (q.Count > 0) {
                int idx = q.Dequeue();
                int ix = idx % nx;
                int tmp = idx / nx;
                int iy = tmp % ny;
                int iz = tmp / ny;
                for (int k = 0; k < offsets.Count; ++k) {
                    var o = offsets[k];
                    int qx = ix + o.Dx, qy = iy + o.Dy, qz = iz + o.Dk;
                    if (qx < 0 || qx >= nx || qy < 0 || qy >= ny || qz < 0 || qz >= nz) continue;
                    int qidx = qx + nx * (qy + ny * qz);
                    if (keep[qidx]) continue;
                    keep[qidx] = true;
                    q.Enqueue(qidx);
                }
            }

            // 3. Assign compact sequential node IDs in strict (iz, iy, ix) order for full determinism.
            var nodeOf = new int[total];
            Array.Fill(nodeOf, -1);
            var cellOf = new List<int>();
            double sumAbsPos = 0.0, sumAbsNeg = 0.0;
            int keptActive = 0;
            for (int i = 0; i < total; ++i) {
                if (!keep[i]) continue;
                nodeOf[i] = cellOf.Count;
                cellOf.Add(i);
                if (!active[i]) continue; // 0-weight air pass-through
                keptActive++;
                if (values[i] > 0.0) sumAbsPos += values[i];
                else sumAbsNeg += -values[i];
            }

            if (!double.IsFinite(sumAbsPos) || !double.IsFinite(sumAbsNeg))
                throw new OverflowException("block economic values overflow finite floating-point range");

            int nNodes = cellOf.Count;
            if (nNodes > MaxActiveNodes)
                throw new ArgumentOutOfRangeException(nameof(model), $"active network node count {nNodes} exceeds MaxActiveNodes ({MaxActiveNodes})");
            int prunedCount = activeCount - keptActive;
            var selected = new bool[total];

            if (nNodes == 0 || sumAbsPos <= 0.0) {
                return BuildResult(model, slope, revenueFactor, offsets, selected, activeCount, prunedCount,
                    forbiddenCount, 0L, 1.0, 0L, 0L, 0L, 0.0, true, true);
            }

            // 4. Exact scaled-integer capacity factor with guaranteed no-overflow headroom (no silent underflow to zero).
            double denom = Math.Max(sumAbsPos, sumAbsNeg);
            double realScale = CapacityBudget / denom;
            if (!double.IsFinite(realScale) || !(realScale > 0.0))
                throw new OverflowException($"cannot scale block values safely (denom={denom})");

            var scaledW = new long[nNodes];
            long totalPosScaled = 0;
            checked {
                for (int u = 0; u < nNodes; ++u) {
                    int idx = cellOf[u];
                    if (!active[idx]) { scaledW[u] = 0L; continue; }
                    double prod = values[idx] * realScale;
                    if (!double.IsFinite(prod))
                        throw new OverflowException($"scaled block value overflowed at cell {idx}");
                    long qw = (long)Math.Round(prod, MidpointRounding.AwayFromZero);
                    scaledW[u] = qw;
                    if (qw > 0) totalPosScaled += qw;
                }
            }
            if (totalPosScaled == 0)
                throw new OverflowException("positive block values underflowed to zero after scaling");
            if (totalPosScaled >= InfCapacity)
                throw new OverflowException($"scaled positive block value {totalPosScaled} exceeds flow capacity sentinel");

            // 5. Build Picard (1976) s-t cut network and solve with iterative Dinic (1970).
            int src = nNodes;
            int snk = nNodes + 1;
            var flow = new IterativeDinic(nNodes + 2);
            long arcCount = 0;

            for (int u = 0; u < nNodes; ++u) {
                long qw = scaledW[u];
                if (qw > 0) flow.AddEdge(src, u, qw);
                else if (qw < 0) flow.AddEdge(u, snk, -qw);

                int idx = cellOf[u];
                int ix = idx % nx;
                int tmp = idx / nx;
                int iy = tmp % ny;
                int iz = tmp / ny;
                for (int k = 0; k < offsets.Count; ++k) {
                    var o = offsets[k];
                    int qx = ix + o.Dx, qy = iy + o.Dy, qz = iz + o.Dk;
                    if (qx < 0 || qx >= nx || qy < 0 || qy >= ny || qz < 0 || qz >= nz) continue;
                    int qidx = qx + nx * (qy + ny * qz);
                    int v = nodeOf[qidx];
                    if (v < 0) continue;
                    if (arcCount >= MaxArcs)
                        throw new InvalidOperationException($"precedence arc count exceeds MaxArcs ({MaxArcs}); coarsen grid or reduce maxConeLevels");
                    flow.AddEdge(u, v, InfCapacity);
                    arcCount++;
                }
            }

            long minCut = flow.MaxFlow(src, snk);
            var reachable = flow.ReachableFromSource(src);

            var selectedWithAir = new bool[total];
            long selectedScaled = 0;
            for (int u = 0; u < nNodes; ++u) {
                if (!reachable[u]) continue;
                int idx = cellOf[u];
                selectedWithAir[idx] = true;
                if (active[idx]) selected[idx] = true;
                selectedScaled += scaledW[u];
            }

            // 6. Internal self-check: closure feasibility (including pass-through air cells) and Dinic own-flow duality
            //    on the integer-rounded network.
            bool feasible = CheckSlopeClosure(nx, ny, nz, selectedWithAir, offsets);
            bool duality = minCut <= totalPosScaled && minCut < InfCapacity && selectedScaled == totalPosScaled - minCut;
            if (!feasible || !duality) {
                throw new InvalidOperationException(
                    $"UltimatePitShell self-check failed: feasible={feasible}, duality={duality}, " +
                    $"selectedScaled={selectedScaled}, totalPos={totalPosScaled}, minCut={minCut}");
            }

            double quantErrBound = 0.5 * keptActive / realScale;
            return BuildResult(model, slope, revenueFactor, offsets, selected, activeCount, prunedCount,
                forbiddenCount, arcCount, realScale, totalPosScaled, minCut, selectedScaled, quantErrBound, feasible, duality);
        }

        static UltimatePitShellResult BuildResult(
            BlockModel3D model, PitSlopeRule slope, double rf, List<ConeOffset> offsets,
            bool[] selected, int activeCount, int prunedCount, int forbiddenCount, long arcCount,
            double scale, long totalPosScaled, long minCutScaled, long selectedScaled, double quantErrBound,
            bool feasible, bool duality)
        {
            int nx = model.Nx, ny = model.Ny, nz = model.Nz;
            var shellZ = new double[nx * ny];
            int selBlocks = 0;
            double totalVal = 0.0, coalM3 = 0.0, wasteM3 = 0.0, cutM3 = 0.0;
            double area = model.CellM * model.CellM;
            double density = model.Economics?.CoalDensityTPerM3 ?? 0.0;

            for (int iy = 0; iy < ny; ++iy) {
                for (int ix = 0; ix < nx; ++ix) {
                    int col = ix + iy * nx;
                    double ex = model.ExistingZ[col];
                    double z = ex;
                    for (int iz = 0; iz < nz; ++iz) {
                        int idx = ix + nx * (iy + ny * iz);
                        if (!selected[idx]) continue;
                        selBlocks++;
                        double v = model.ValueAt(idx, rf);
                        if (double.IsFinite(v)) totalVal += v;
                        if (model.CoalM3 != null) {
                            double c = model.CoalM3[idx], w = model.WasteM3[idx];
                            if (double.IsFinite(c)) coalM3 += c;
                            if (double.IsFinite(w)) wasteM3 += w;
                        }
                        double bz0 = model.Z0 + iz * model.BenchHeightM;
                        if (bz0 < z) z = bz0;
                    }
                    shellZ[col] = z;
                    if (double.IsFinite(ex) && double.IsFinite(z) && ex > z)
                        cutM3 += (ex - z) * area;
                }
            }

            return new UltimatePitShellResult {
                Nx = nx, Ny = ny, Nz = nz,
                X0 = model.X0, Y0 = model.Y0, Z0 = model.Z0,
                CellM = model.CellM, BenchHeightM = model.BenchHeightM,
                RevenueFactor = rf,
                BaseEpochName = model.BaseEpochName,
                SlopeDescription = slope.Description,
                Offsets = offsets,
                Selected = selected,
                ShellZ = shellZ,
                ExistingZ = (double[])model.ExistingZ.Clone(),
                ActiveBlocks = activeCount,
                PrunedBlocks = prunedCount,
                ForbiddenBlocks = forbiddenCount,
                SelectedBlocks = selBlocks,
                ArcCount = arcCount,
                TotalValue = totalVal,
                CoalVolumeM3 = coalM3,
                WasteVolumeM3 = wasteM3,
                CoalTonnes = coalM3 * density,
                CutVolumeM3 = cutM3,
                ScaleFactor = scale,
                TotalPositiveScaled = totalPosScaled,
                MinCutScaled = minCutScaled,
                SelectedScaled = selectedScaled,
                MaxQuantizationErrorBound = quantErrBound,
                ClosureFeasible = feasible,
                DualityExact = duality
            };
        }

        /// <summary>
        /// Iterative Dinic (1970) max-flow / min-cut solver using flat adjacency lists and an explicit DFS stack
        /// (no recursion, so deep precedence networks cannot overflow the stack).
        /// </summary>
        sealed class IterativeDinic
        {
            readonly int _n;
            readonly int[] _head;
            int[] _to = new int[64];
            int[] _next = new int[64];
            long[] _cap = new long[64];
            int _edgeCount;
            readonly int[] _level;
            readonly int[] _cur;
            readonly int[] _queue;

            public IterativeDinic(int n)
            {
                _n = n;
                _head = new int[n];
                Array.Fill(_head, -1);
                _level = new int[n];
                _cur = new int[n];
                _queue = new int[n];
            }

            void EnsureCapacity(int need)
            {
                if (need <= _to.Length) return;
                long sz = _to.Length;
                while (sz < need) sz <<= 1;
                if (sz > Array.MaxLength) sz = need <= Array.MaxLength ? Array.MaxLength : throw new OutOfMemoryException("edge array exceeds Array.MaxLength");
                int newLen = (int)sz;
                Array.Resize(ref _to, newLen);
                Array.Resize(ref _next, newLen);
                Array.Resize(ref _cap, newLen);
            }

            public void AddEdge(int u, int v, long capacity)
            {
                EnsureCapacity(_edgeCount + 2);
                int e = _edgeCount;
                _to[e] = v; _cap[e] = capacity; _next[e] = _head[u]; _head[u] = e;
                _to[e + 1] = u; _cap[e + 1] = 0L; _next[e + 1] = _head[v]; _head[v] = e + 1;
                _edgeCount += 2;
            }

            bool Bfs(int s, int t)
            {
                Array.Fill(_level, -1);
                _level[s] = 0;
                int qh = 0, qt = 0;
                _queue[qt++] = s;
                while (qh < qt) {
                    int u = _queue[qh++];
                    int lu = _level[u] + 1;
                    for (int e = _head[u]; e != -1; e = _next[e]) {
                        if (_cap[e] <= 0) continue;
                        int v = _to[e];
                        if (_level[v] != -1) continue;
                        _level[v] = lu;
                        if (v == t) return true;
                        _queue[qt++] = v;
                    }
                }
                return _level[t] != -1;
            }

            public long MaxFlow(int s, int t)
            {
                long flow = 0;
                var stkNode = new int[_n];
                var stkEdge = new int[_n];

                while (Bfs(s, t)) {
                    Array.Copy(_head, _cur, _n);
                    while (true) {
                        int sp = 0;
                        stkNode[0] = s;
                        stkEdge[0] = -1;
                        bool found = false;

                        while (sp >= 0) {
                            int u = stkNode[sp];
                            if (u == t) { found = true; break; }
                            int e = _cur[u];
                            int lu = _level[u];
                            while (e != -1) {
                                int v = _to[e];
                                if (_cap[e] > 0 && _level[v] == lu + 1) break;
                                e = _next[e];
                            }
                            _cur[u] = e;
                            if (e == -1) {
                                _level[u] = -1; // dead end in this level graph
                                sp--;
                            } else {
                                sp++;
                                stkNode[sp] = _to[e];
                                stkEdge[sp] = e;
                            }
                        }

                        if (!found) break;

                        long push = long.MaxValue;
                        for (int i = 1; i <= sp; ++i) {
                            long c = _cap[stkEdge[i]];
                            if (c < push) push = c;
                        }
                        for (int i = 1; i <= sp; ++i) {
                            int e = stkEdge[i];
                            _cap[e] -= push;
                            _cap[e ^ 1] += push;
                        }
                        flow += push;
                    }
                }
                return flow;
            }

            public bool[] ReachableFromSource(int s)
            {
                var vis = new bool[_n];
                int qh = 0, qt = 0;
                vis[s] = true;
                _queue[qt++] = s;
                while (qh < qt) {
                    int u = _queue[qh++];
                    for (int e = _head[u]; e != -1; e = _next[e]) {
                        if (_cap[e] <= 0) continue;
                        int v = _to[e];
                        if (vis[v]) continue;
                        vis[v] = true;
                        _queue[qt++] = v;
                    }
                }
                return vis;
            }
        }
    }
}
