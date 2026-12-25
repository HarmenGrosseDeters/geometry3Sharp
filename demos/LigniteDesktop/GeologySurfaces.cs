using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Linq;
using System.Numerics;
using System.Threading;
using g3;
using gs;

namespace LigniteDesktop
{
    /// <summary> One horizon of the deposit: a surface at a fixed depth below the tilted, faulted reference horizon of <see cref="DgmTileStore.LocalHorizonZRef"/> </summary>
    public sealed class GeoSurfaceDef
    {
        public string Name;
        public double DepthM;
        public Vector3 Color;
        /// <summary> where the depth comes from: a published figure or an assumption of this demo </summary>
        public string Basis;
    }

    public sealed class SubsurfaceMesh
    {
        public Vector3[] Positions = Array.Empty<Vector3>();
        public Vector3[] Colors = Array.Empty<Vector3>();
        public uint[] Indices = Array.Empty<uint>();
    }

    /// <summary>
    /// Procedural subsurface surfaces of the deposit (no data files): the roof and the base of the main seam (Hauptfloez), the two sides of the clay parting
    /// (Zwischenmittel) and the base of the Quaternary cover. Depths are those of the demo's layer table (<c>DgmTileStore.Layers</c>), which approximates the
    /// Lower Rhine lignite succession; they are not surveyed Hambach horizons. Published anchors: Quaternary gravel and sand 10-12 m, Tertiary sands about
    /// 300 m with clay layers, one main seam about 60-70 m thick (steinkern.de excursion report on the Hambach pit), lowest point 411 m below the rim
    /// (de.wikipedia.org/wiki/Tagebau_Hambach). The seam roof depth (anchored so that the real pit floor lies in coal, see DgmTileStore.SeamRoofDepthM), the 4 m parting and the sub-layer sequence are assumptions of this demo. The surfaces follow the regional dip and the Erftsprung-style throw of
    /// <see cref="DgmTileStore.LocalHorizonZRef"/>, so the throw of the fault shows as a step.
    /// </summary>
    public static class GeologySurfaces
    {
        public static readonly GeoSurfaceDef[] Defs = {
            new GeoSurfaceDef { Name = "Base of the Quaternary (overburden cover)", DepthM = 12.0,  Color = new Vector3(0.55f, 0.75f, 0.30f), Basis = "published: Quaternary 10-12 m" },
            new GeoSurfaceDef { Name = "Seam roof (main seam top)",          DepthM = DgmTileStore.SeamRoofDepthM, Color = new Vector3(0.95f, 0.70f, 0.10f), Basis = DgmTileStore.SeamBasis },
            new GeoSurfaceDef { Name = "Parting top",                 DepthM = DgmTileStore.PartingTopDepthM, Color = new Vector3(0.25f, 0.75f, 0.85f), Basis = "assumed" },
            new GeoSurfaceDef { Name = "Parting bottom",                DepthM = DgmTileStore.PartingBottomDepthM, Color = new Vector3(0.25f, 0.75f, 0.85f), Basis = "assumed" },
            new GeoSurfaceDef { Name = "Seam base (main seam bottom)",        DepthM = DgmTileStore.SeamBaseDepthM, Color = new Vector3(0.80f, 0.30f, 0.20f), Basis = DgmTileStore.SeamBasis },
        };

        internal static Vector3 ClassColor(int cls) => cls switch {
            0 => new Vector3(0.55f, 0.45f, 0.30f),   // loess / topsoil
            1 => new Vector3(0.85f, 0.78f, 0.52f),   // sand / gravel
            2 => new Vector3(0.52f, 0.52f, 0.58f),   // clay / silt
            3 => new Vector3(0.10f, 0.09f, 0.08f),   // lignite
            _ => new Vector3(0.6f, 0.6f, 0.6f)
        };

        /// <summary>
        /// A vertical section (curtain) along the line <paramref name="a"/> to <paramref name="b"/>: for every sample the layers of the layer table between the
        /// terrain and <paramref name="maxDepthM"/> below the reference horizon, coloured by material class, so the seam, its parting and the fault step show in profile.
        /// </summary>
        public static SubsurfaceMesh BuildSection(DgmTileStore store, Vector2 a, Vector2 b, double stepM = 10.0, double maxDepthM = 480.0)
        {
            var mesh = new SubsurfaceMesh();
            if (store == null || store.Tiles == null) return mesh;
            double len = Vector2.Distance(a, b);
            int n = Math.Max(1, (int)Math.Ceiling(len / Math.Max(1.0, stepM)));
            var pos = new List<Vector3>(); var col = new List<Vector3>(); var idx = new List<uint>();
            double Wc(double v, double max) => Math.Clamp(v, 0.0, max - 1e-3);
            int bands = store.LayerBandCount;
            for (int i = 0; i <= n; ++i) {
                float t = (float)i / n;
                double x = Wc(a.X + (b.X - a.X) * t, store.WidthMetres), y = Wc(a.Y + (b.Y - a.Y) * t, store.HeightMetres);
                double zref = store.LocalHorizonZRef(x, y), zt = store.SampleHeight(x, y);
                // every column holds every layer (a band the terrain has cut away has zero height), so band k always lies next to band k
                for (int k = 0; k < bands; ++k) {
                    var l = store.LayerBand(k, x, y);
                    double zTopL = Math.Min(l.zTop, zt);
                    double zBotL = Math.Min(zTopL, Math.Max(l.zBot, zref - maxDepthM));
                    pos.Add(new Vector3((float)x, (float)y, (float)zTopL)); col.Add(ClassColor(l.cls));
                    pos.Add(new Vector3((float)x, (float)y, (float)zBotL)); col.Add(ClassColor(l.cls));
                }
            }
            for (int i = 0; i < n; ++i)
                for (int k = 0; k < bands; ++k) {
                    uint t0 = (uint)(i * bands * 2 + 2 * k), b0 = t0 + 1, t1 = t0 + (uint)(bands * 2), b1 = t1 + 1;
                    idx.Add(t0); idx.Add(b0); idx.Add(b1);
                    idx.Add(t0); idx.Add(b1); idx.Add(t1);
                }
            mesh.Positions = pos.ToArray(); mesh.Colors = col.ToArray(); mesh.Indices = idx.ToArray();
            return mesh;
        }

        /// <summary> Grid meshes of every surface in <paramref name="defs"/> over the whole store, <paramref name="stepM"/> metres between vertices (0 = about 200 cells per side) </summary>
        public static SubsurfaceMesh Build(DgmTileStore store, IReadOnlyList<GeoSurfaceDef> defs = null, double stepM = 0)
        {
            var mesh = new SubsurfaceMesh();
            if (store == null || store.Tiles == null) return mesh;
            defs ??= Defs;
            double w = store.WidthMetres, h = store.HeightMetres;
            if (stepM <= 0) stepM = Math.Max(25.0, Math.Max(w, h) / 200.0);
            int nx = Math.Max(2, (int)Math.Ceiling(w / stepM) + 1), ny = Math.Max(2, (int)Math.Ceiling(h / stepM) + 1);
            var pos = new List<Vector3>(); var col = new List<Vector3>(); var idx = new List<uint>();
            foreach (var d in defs) {
                uint b0 = (uint)pos.Count;
                for (int j = 0; j < ny; ++j) {
                    double y = h * j / (ny - 1);
                    for (int i = 0; i < nx; ++i) {
                        double x = w * i / (nx - 1);
                        double zS = store.LocalHorizonZRef(x, y) - d.DepthM;
                        if (store.Geology != null) {   // seam roof and base follow the loaded model; the other surfaces keep the depth table
                            if (d.DepthM == DgmTileStore.SeamRoofDepthM) zS = store.Geology.SeamZ(x, y).roofZ;
                            else if (d.DepthM == DgmTileStore.SeamBaseDepthM) zS = store.Geology.SeamZ(x, y).baseZ;
                            else if (d.DepthM == DgmTileStore.PartingTopDepthM) { var pz = store.Geology.PartingZ(x, y); if (!double.IsNaN(pz.top)) zS = pz.top; }
                            else if (d.DepthM == DgmTileStore.PartingBottomDepthM) { var pz = store.Geology.PartingZ(x, y); if (!double.IsNaN(pz.bottom)) zS = pz.bottom; }
                            else if (d.DepthM == 12.0 && store.Geology.Layers[0].Base != null) zS = store.Geology.Layers[0].Base.Sample(x, y);
                        }
                        pos.Add(new Vector3((float)x, (float)y, (float)zS));
                        col.Add(d.Color);
                    }
                }
                for (int j = 0; j + 1 < ny; ++j)
                    for (int i = 0; i + 1 < nx; ++i) {
                        uint a = b0 + (uint)(j * nx + i), b = a + 1, c = a + (uint)nx, e = c + 1;
                        idx.Add(a); idx.Add(b); idx.Add(e);
                        idx.Add(a); idx.Add(e); idx.Add(c);
                    }
            }
            mesh.Positions = pos.ToArray(); mesh.Colors = col.ToArray(); mesh.Indices = idx.ToArray();
            return mesh;
        }

        /// <summary>
        /// Vertical section coloured either by geological lithology (default) or by an interpolated coal quality field inside the seam layers.
        /// Falls back to lithology when <paramref name="qualityModel"/> is null, failed (<c>!Ok</c>), or has no valid boreholes.
        /// When <paramref name="darcyOrNull"/> has a solved 3D head field, appends a bright cyan Darcy phreatic ribbon along the section.
        /// </summary>
        public static SubsurfaceMesh BuildQualitySection(
            DgmTileStore store, Vector2 a, Vector2 b, SeamTetBlockModel qualityModel,
            QualityOverlayField field, double stepM = 10.0, double maxDepthM = 480.0,
            DarcyResult darcyOrNull = null)
        {
            SubsurfaceMesh mesh;
            if (qualityModel == null || !qualityModel.Ok || qualityModel.Boreholes.Count == 0 || field == QualityOverlayField.Lithology) {
                mesh = BuildSection(store, a, b, stepM, maxDepthM);
            } else {
                mesh = new SubsurfaceMesh();
                if (store == null || store.Tiles == null) return mesh;
                double len = Vector2.Distance(a, b);
                int n = Math.Max(1, (int)Math.Ceiling(len / Math.Max(1.0, stepM)));
                var pos = new List<Vector3>(); var col = new List<Vector3>(); var idx = new List<uint>();
                double Wc(double v, double max) => Math.Clamp(v, 0.0, max - 1e-3);
                int bands = store.LayerBandCount;
                for (int i = 0; i <= n; ++i) {
                    float t = (float)i / n;
                    double x = Wc(a.X + (b.X - a.X) * t, store.WidthMetres), y = Wc(a.Y + (b.Y - a.Y) * t, store.HeightMetres);
                    double zref = store.LocalHorizonZRef(x, y), zt = store.SampleHeight(x, y);
                    for (int kb = 0; kb < bands; ++kb) {
                        var l = store.LayerBand(kb, x, y);
                        double zTopL = Math.Min(l.zTop, zt);
                        double zBotL = Math.Min(zTopL, Math.Max(l.zBot, zref - maxDepthM));
                        Vector3 cTop = ClassColor(l.cls), cBot = cTop;
                        if (l.cls == 3 && zTopL > zBotL + 1e-3) {
                            if (SeamBlockModelBuilder.TryInterpolateIdw(qualityModel.Boreholes, new Vector3d(x, y, zTopL),
                                    out double calTop, out double ashTop, out double sulTop, out CoalQualityClass clsTop, out _))
                                cTop = SeamBlockModelBuilder.QualityColor(field, calTop, ashTop, sulTop, clsTop);
                            if (SeamBlockModelBuilder.TryInterpolateIdw(qualityModel.Boreholes, new Vector3d(x, y, zBotL),
                                    out double calBot, out double ashBot, out double sulBot, out CoalQualityClass clsBot, out _))
                                cBot = SeamBlockModelBuilder.QualityColor(field, calBot, ashBot, sulBot, clsBot);
                        }
                        pos.Add(new Vector3((float)x, (float)y, (float)zTopL)); col.Add(cTop);
                        pos.Add(new Vector3((float)x, (float)y, (float)zBotL)); col.Add(cBot);
                    }
                }
                for (int i = 0; i < n; ++i)
                    for (int k = 0; k < bands; ++k) {
                        uint t0 = (uint)(i * bands * 2 + 2 * k), b0 = t0 + 1, t1 = t0 + (uint)(bands * 2), b1 = t1 + 1;
                        idx.Add(t0); idx.Add(b0); idx.Add(b1);
                        idx.Add(t0); idx.Add(b1); idx.Add(t1);
                    }
                mesh.Positions = pos.ToArray(); mesh.Colors = col.ToArray(); mesh.Indices = idx.ToArray();
            }

            AppendPhreaticRibbon(store, a, b, stepM, maxDepthM, darcyOrNull, mesh);
            return mesh;
        }

        /// <summary>
        /// Appends bright cyan front/back phreatic surface ribbons from Darcy heads (NON-CERTIFIED / synthetic demo estimate only).
        /// </summary>
        static void AppendPhreaticRibbon(
            DgmTileStore store, Vector2 a, Vector2 b, double stepM, double maxDepthM,
            DarcyResult darcy, SubsurfaceMesh mesh)
        {
            if (store == null || store.Tiles == null || mesh == null ||
                darcy?.Mesh == null || darcy.HeadM == null ||
                darcy.Mesh.Vertices.Count == 0 || darcy.HeadM.Length != darcy.Mesh.Vertices.Count)
                return;

            double dx = b.X - a.X, dy = b.Y - a.Y;
            double len = Math.Sqrt(dx * dx + dy * dy);
            if (len < 1e-3) return;

            float nx = (float)(-dy / len) * 0.85f;
            float ny = (float)(dx / len) * 0.85f;
            int n = Math.Max(1, (int)Math.Ceiling(len / Math.Max(1.0, stepM)));
            var pos = new List<Vector3>(mesh.Positions ?? Array.Empty<Vector3>());
            var col = new List<Vector3>(mesh.Colors ?? Array.Empty<Vector3>());
            var idx = new List<uint>(mesh.Indices ?? Array.Empty<uint>());

            var phreaticColor = new Vector3(0.08f, 0.96f, 1.0f);
            double Wc(double v, double max) => Math.Clamp(v, 0.0, Math.Max(0.0, max - 1e-3));

            double SampleHead(double x, double y, double fallback)
            {
                double wSum = 0.0, hSum = 0.0;
                for (int i = 0; i < darcy.Mesh.Vertices.Count; ++i) {
                    Vector3d v = darcy.Mesh.Vertices[i];
                    double ddx = v.x - x, ddy = v.y - y;
                    double w = 1.0 / (ddx * ddx + ddy * ddy + 25.0);
                    wSum += w;
                    hSum += w * darcy.HeadM[i];
                }
                double hVal = wSum > 0.0 ? hSum / wSum : fallback;
                return !double.IsNaN(hVal) && !double.IsInfinity(hVal) ? hVal : fallback;
            }

            // Build front (+perp) and back (-perp) 4 m ribbons so the phreatic surface stands clear of the section faces
            for (int side = -1; side <= 1; side += 2) {
                float ox = side * nx, oy = side * ny;
                uint baseV = (uint)pos.Count;
                for (int i = 0; i <= n; ++i) {
                    float t = (float)i / n;
                    double x = Wc(a.X + dx * t, store.WidthMetres);
                    double y = Wc(a.Y + dy * t, store.HeightMetres);
                    double zref = store.LocalHorizonZRef(x, y);
                    double zt = store.SampleHeight(x, y);
                    double head = Math.Clamp(SampleHead(x, y, darcy.FarFieldHeadZ), zref - maxDepthM, zt + 0.5);
                    pos.Add(new Vector3((float)x + ox, (float)y + oy, (float)(head + 2.0))); col.Add(phreaticColor);
                    pos.Add(new Vector3((float)x + ox, (float)y + oy, (float)(head - 2.0))); col.Add(phreaticColor);
                }
                for (int i = 0; i < n; ++i) {
                    uint t0 = baseV + (uint)(2 * i), b0 = t0 + 1, t1 = t0 + 2, b1 = t1 + 1;
                    idx.Add(t0); idx.Add(b0); idx.Add(b1);
                    idx.Add(t0); idx.Add(b1); idx.Add(t1);
                }
            }
            mesh.Positions = pos.ToArray();
            mesh.Colors = col.ToArray();
            mesh.Indices = idx.ToArray();
        }
    }

    public enum CoalQualityClass
    {
        HighGrade = 0,
        Standard = 1,
        LowGrade = 2,
        Waste = 3
    }

    public enum QualityOverlayField
    {
        Lithology = 0,
        CalorificValue = 1,
        AshPercent = 2,
        SulphurPercent = 3,
        QualityClass = 4
    }

    public enum SeamBlockModelStatus
    {
        Ok = 0,
        InvalidInput = 1,
        BooleanFailed = 2,
        TetrahedralizationFailed = 3,
        VolumeDriftExceeded = 4,
        NoBoreholes = 5
    }

    public sealed class BoreholeSample
    {
        public string Name { get; set; } = "";
        public double X { get; set; }
        public double Y { get; set; }
        public double Z { get; set; }
        public double CalorificMJPerKg { get; set; }
        public double AshPercent { get; set; }
        public double SulphurPercent { get; set; }
        /// <summary> Derived consistently from calorific value, ash, and sulphur thresholds. </summary>
        public CoalQualityClass Class => SeamBlockModelBuilder.Classify(CalorificMJPerKg, AshPercent, SulphurPercent);
    }

    public sealed class TetQualityRecord
    {
        public Vector3d Centroid { get; set; }
        public double VolumeM3 { get; set; }
        public double Tonnes { get; set; }
        public double CalorificMJPerKg { get; set; }
        public double AshPercent { get; set; }
        public double SulphurPercent { get; set; }
        public CoalQualityClass Class { get; set; }
    }

    public sealed class QualityClassSummary
    {
        public CoalQualityClass Class { get; set; }
        public int WholeTetCount { get; set; }
        public double WholeVolumeM3 { get; set; }
        public double WholeTonnes { get; set; }
        public int RemainingTetCount { get; set; }
        public double RemainingVolumeM3 { get; set; }
        public double RemainingTonnes { get; set; }
        public double MeanCalorificMJPerKg { get; set; }
        public double MeanAshPercent { get; set; }
        public double MeanSulphurPercent { get; set; }
    }

    public sealed class SeamTetBlockModel
    {
        public SeamBlockModelStatus Status { get; set; } = SeamBlockModelStatus.Ok;
        public bool Ok => Status == SeamBlockModelStatus.Ok;
        public string Error { get; set; } = "";
        /// <summary> Always true for procedurally generated borehole models in this demo (not a resource estimate). </summary>
        public bool Synthetic { get; set; } = true;
        public int Seed { get; set; }
        /// <summary> Assumed in-bank lignite density from <see cref="DgmTileStore.ClassDensity"/>[3] (1.3 t/m³; demo as-received basis for MJ/kg). </summary>
        public double DensityTPerM3 { get; set; } = 1.3;
        public List<BoreholeSample> Boreholes { get; } = new List<BoreholeSample>();
        public List<TetMesh3> WholeMeshes { get; } = new List<TetMesh3>();
        public List<TetMesh3> RemainingMeshes { get; } = new List<TetMesh3>();
        public List<TetQualityRecord> WholeRecords { get; } = new List<TetQualityRecord>();
        public List<TetQualityRecord> RemainingRecords { get; } = new List<TetQualityRecord>();
        public List<QualityClassSummary> ByClass { get; } = new List<QualityClassSummary>();
        /// <summary> Closed surface mesh volume before alpha-wrap (exact prism / exact boolean result). </summary>
        public double WholeSurfaceVolumeM3 { get; set; }
        /// <summary> Closed surface mesh volume after exact boolean pit cut (used for tonnes to avoid alpha-wrap noise). </summary>
        public double RemainingSurfaceVolumeM3 { get; set; }
        public double WholeTetVolumeM3 { get; set; }
        public double RemainingTetVolumeM3 { get; set; }
        public double MaxVolumeDriftPercent { get; set; }
        public double VolumeDriftTolerancePercent { get; set; } = 15.0;
        public bool VolumeDriftFlagged => MaxVolumeDriftPercent > 10.0;
        public double WholeTotalVolumeM3 { get; set; }
        public double WholeTotalTonnes { get; set; }
        public double RemainingTotalVolumeM3 { get; set; }
        public double RemainingTotalTonnes { get; set; }
        public double MinedOutVolumeM3 => Math.Max(0.0, WholeTotalVolumeM3 - RemainingTotalVolumeM3);
        public double MinedOutTonnes => Math.Max(0.0, WholeTotalTonnes - RemainingTotalTonnes);
        public double BooleanMs { get; set; }
        public double TetMs { get; set; }
        public double MinDihedralDeg { get; set; } = 180.0;
        public double MaxDihedralDeg { get; set; }
        public double WorstRadiusEdge { get; set; }
        public bool BooleanClean { get; set; } = true;
        public List<string> ValidityIssues { get; } = new List<string>();
        public List<string> Diagnostics { get; } = new List<string>();

        public (double Calorific, double Ash, double Sulphur, CoalQualityClass Class) EvaluateAt(Vector3d p, double power = SeamBlockModelBuilder.DefaultIdwPower)
            => SeamBlockModelBuilder.InterpolateIdw(Boreholes, p, power);
    }

    /// <summary>
    /// Builds constrained tetrahedral block models of the lignite seam and subtracts the active pit void with <see cref="ExactMeshBoolean"/>
    /// to quantify in-ground coal tonnes by quality class from synthetic boreholes. Outputs are synthetic demo figures, not a resource estimate.
    /// </summary>
    public static class SeamBlockModelBuilder
    {
        /// <summary> Vertical distance multiplier in IDW so horizontal continuity along stratified coal seams outweighs vertical separation. </summary>
        public const double VerticalAnisotropyWeight = 2.5;
        /// <summary> Default IDW distance exponent. </summary>
        public const double DefaultIdwPower = 3.5;

        static bool IsFinite(double v) => !double.IsNaN(v) && !double.IsInfinity(v);
        public static CoalQualityClass Classify(double calorificMJPerKg, double ashPercent, double sulphurPercent)
        {
            if (ashPercent > 25.0 || calorificMJPerKg < 6.5) return CoalQualityClass.Waste;
            if (calorificMJPerKg >= 10.5 && ashPercent <= 10.0 && sulphurPercent <= 0.6) return CoalQualityClass.HighGrade;
            if (calorificMJPerKg >= 8.5 && ashPercent <= 18.0 && sulphurPercent <= 1.2) return CoalQualityClass.Standard;
            return CoalQualityClass.LowGrade;
        }

        public static Vector3 QualityColor(QualityOverlayField field, double cal, double ash, double sul, CoalQualityClass cls)
        {
            static Vector3 Ramp(double t, Vector3 low, Vector3 mid, Vector3 high)
            {
                float u = (float)Math.Clamp(t, 0.0, 1.0);
                return u < 0.5f
                    ? Vector3.Lerp(low, mid, u * 2f)
                    : Vector3.Lerp(mid, high, (u - 0.5f) * 2f);
            }
            return field switch {
                QualityOverlayField.CalorificValue => Ramp((cal - 6.0) / 6.5, new Vector3(0.75f, 0.18f, 0.15f), new Vector3(0.95f, 0.78f, 0.18f), new Vector3(0.15f, 0.80f, 0.35f)),
                QualityOverlayField.AshPercent => Ramp(ash / 28.0, new Vector3(0.15f, 0.78f, 0.40f), new Vector3(0.95f, 0.75f, 0.20f), new Vector3(0.72f, 0.22f, 0.20f)),
                QualityOverlayField.SulphurPercent => Ramp(sul / 1.8, new Vector3(0.18f, 0.75f, 0.85f), new Vector3(0.95f, 0.75f, 0.20f), new Vector3(0.85f, 0.18f, 0.55f)),
                QualityOverlayField.QualityClass => cls switch {
                    CoalQualityClass.HighGrade => new Vector3(0.12f, 0.82f, 0.35f),
                    CoalQualityClass.Standard => new Vector3(0.92f, 0.76f, 0.18f),
                    CoalQualityClass.LowGrade => new Vector3(0.90f, 0.42f, 0.15f),
                    _ => new Vector3(0.55f, 0.22f, 0.25f)
                },
                _ => new Vector3(0.10f, 0.09f, 0.08f)
            };
        }

        public static List<BoreholeSample> GenerateSyntheticBoreholes(
            double x0, double y0, double x1, double y1,
            Func<double, double, (double zTop, double zBot)> seamRangeFn,
            int count, int seed)
        {
            var rng = new Random(seed);
            int n = Math.Max(3, count);
            var list = new List<BoreholeSample>(n);
            double dx = Math.Max(1.0, x1 - x0), dy = Math.Max(1.0, y1 - y0);
            for (int i = 0; i < n; ++i) {
                double u = (i + 0.15 + 0.7 * rng.NextDouble()) / n;
                double v = 0.1 + 0.8 * rng.NextDouble();
                double x = x0 + dx * u, y = y0 + dy * v;
                var (zt, zb) = seamRangeFn(x, y);
                double depthFrac = 0.15 + 0.7 * rng.NextDouble();
                double z = zb + (zt - zb) * depthFrac;

                // smooth regional gradient across deposit + stronger local variability so all 4 coal classes occur
                double spatial = Math.Sin(u * Math.PI * 1.6) * Math.Cos(v * Math.PI * 1.3);
                double cal = Math.Clamp(9.6 + 2.4 * spatial + (rng.NextDouble() - 0.5) * 4.2 - (depthFrac - 0.5) * 1.2, 5.4, 12.8);
                double ash = Math.Clamp(13.5 - 6.0 * spatial + (rng.NextDouble() - 0.5) * 13.0 + (depthFrac > 0.45 && depthFrac < 0.60 ? 5.0 : 0.0), 3.0, 29.5);
                double sul = Math.Clamp(0.62 - 0.22 * spatial + (rng.NextDouble() - 0.5) * 0.90, 0.15, 1.85);
                list.Add(new BoreholeSample {
                    Name = $"BH-{i + 1:D2}",
                    X = x, Y = y, Z = z,
                    CalorificMJPerKg = cal,
                    AshPercent = ash,
                    SulphurPercent = sul
                });
            }
            return list;
        }

        /// <summary>
        /// Anisotropic 3D inverse-distance-weighted (IDW) interpolation of coal quality parameters.
        /// Uses <see cref="VerticalAnisotropyWeight"/> (2.5x Z weight for horizontal seam continuity) and <paramref name="power"/> (default 3.5).
        /// Returns <c>false</c> with an error message when boreholes are empty/null or inputs contain non-finite values.
        /// </summary>
        public static bool TryInterpolateIdw(
            IReadOnlyList<BoreholeSample> samples, Vector3d p,
            out double calorific, out double ash, out double sulphur, out CoalQualityClass qualityClass, out string error,
            double power = DefaultIdwPower)
        {
            calorific = double.NaN; ash = double.NaN; sulphur = double.NaN;
            qualityClass = CoalQualityClass.Waste;
            error = "";
            if (samples == null || samples.Count == 0) {
                error = "Borehole sample list is empty.";
                return false;
            }
            if (!IsFinite(p.x) || !IsFinite(p.y) || !IsFinite(p.z) || !IsFinite(power) || power <= 0.0) {
                error = "Query point or IDW power is non-finite or non-positive.";
                return false;
            }

            double wSum = 0.0, cSum = 0.0, aSum = 0.0, sSum = 0.0;
            foreach (var b in samples) {
                if (b == null || !IsFinite(b.X) || !IsFinite(b.Y) || !IsFinite(b.Z) ||
                    !IsFinite(b.CalorificMJPerKg) || !IsFinite(b.AshPercent) || !IsFinite(b.SulphurPercent)) {
                    error = "Borehole sample is null or contains non-finite coordinates or assay values.";
                    return false;
                }
                double ddx = p.x - b.X, ddy = p.y - b.Y, ddz = (p.z - b.Z) * VerticalAnisotropyWeight;
                double d2 = ddx * ddx + ddy * ddy + ddz * ddz;
                if (d2 < 1e-8) {
                    calorific = b.CalorificMJPerKg; ash = b.AshPercent; sulphur = b.SulphurPercent;
                    qualityClass = Classify(calorific, ash, sulphur);
                    return true;
                }
                double w = 1.0 / Math.Pow(d2, 0.5 * power);
                wSum += w;
                cSum += w * b.CalorificMJPerKg;
                aSum += w * b.AshPercent;
                sSum += w * b.SulphurPercent;
            }
            if (!(wSum > 0.0) || !IsFinite(wSum) || !IsFinite(cSum) || !IsFinite(aSum) || !IsFinite(sSum)) {
                error = "IDW weight sum overflowed or became non-finite.";
                return false;
            }
            calorific = cSum / wSum; ash = aSum / wSum; sulphur = sSum / wSum;
            qualityClass = Classify(calorific, ash, sulphur);
            return true;
        }

        /// <summary> Interpolates coal quality via <see cref="TryInterpolateIdw"/> and throws <see cref="ArgumentException"/> on invalid inputs. </summary>
        public static (double Calorific, double Ash, double Sulphur, CoalQualityClass Class) InterpolateIdw(
            IReadOnlyList<BoreholeSample> samples, Vector3d p, double power = DefaultIdwPower)
        {
            if (!TryInterpolateIdw(samples, p, out double cal, out double ash, out double sul, out CoalQualityClass cls, out string err, power))
                throw new ArgumentException(err, nameof(samples));
            return (cal, ash, sul, cls);
        }

        /// <summary> Builds a closed, outward-oriented 2-manifold surface mesh between zBotFn(x,y) and zTopFn(x,y) over [x0,x1] x [y0,y1]. </summary>
        public static DMesh3 BuildPrismMesh(
            double x0, double y0, double x1, double y1,
            Func<double, double, double> zBotFn, Func<double, double, double> zTopFn,
            int nx, int ny, double minThickness = 0.5)
        {
            nx = Math.Max(1, nx); ny = Math.Max(1, ny);
            var mesh = new DMesh3();
            var top = new int[nx + 1, ny + 1];
            var bot = new int[nx + 1, ny + 1];
            for (int j = 0; j <= ny; ++j) {
                double y = y0 + (y1 - y0) * j / ny;
                for (int i = 0; i <= nx; ++i) {
                    double x = x0 + (x1 - x0) * i / nx;
                    double zb = zBotFn(x, y);
                    double zt = Math.Max(zb + minThickness, zTopFn(x, y));
                    top[i, j] = mesh.AppendVertex(new Vector3d(x, y, zt));
                    bot[i, j] = mesh.AppendVertex(new Vector3d(x, y, zb));
                }
            }
            // top (+Z outward) and bottom (-Z outward)
            for (int j = 0; j < ny; ++j)
                for (int i = 0; i < nx; ++i) {
                    mesh.AppendTriangle(top[i, j], top[i + 1, j], top[i + 1, j + 1]);
                    mesh.AppendTriangle(top[i, j], top[i + 1, j + 1], top[i, j + 1]);
                    mesh.AppendTriangle(bot[i, j], bot[i + 1, j + 1], bot[i + 1, j]);
                    mesh.AppendTriangle(bot[i, j], bot[i, j + 1], bot[i + 1, j + 1]);
                }
            // front wall y=y0 (-Y outward) and back wall y=y1 (+Y outward)
            for (int i = 0; i < nx; ++i) {
                mesh.AppendTriangle(top[i, 0], bot[i, 0], bot[i + 1, 0]);
                mesh.AppendTriangle(top[i, 0], bot[i + 1, 0], top[i + 1, 0]);
                mesh.AppendTriangle(top[i, ny], top[i + 1, ny], bot[i + 1, ny]);
                mesh.AppendTriangle(top[i, ny], bot[i + 1, ny], bot[i, ny]);
            }
            // left wall x=x0 (-X outward) and right wall x=x1 (+X outward)
            for (int j = 0; j < ny; ++j) {
                mesh.AppendTriangle(top[0, j], top[0, j + 1], bot[0, j + 1]);
                mesh.AppendTriangle(top[0, j], bot[0, j + 1], bot[0, j]);
                mesh.AppendTriangle(top[nx, j], bot[nx, j], bot[nx, j + 1]);
                mesh.AppendTriangle(top[nx, j], bot[nx, j + 1], top[nx, j + 1]);
            }
            return mesh;
        }

        static DMesh3 SubtractPit(DMesh3 seamSolid, DMesh3 pitSolid, List<string> diagnostics, string tag, out bool clean, out bool succeeded, out double elapsedMs)
        {
            clean = true;
            succeeded = false;
            var sw = Stopwatch.StartNew();
            if (seamSolid == null || pitSolid == null || seamSolid.TriangleCount == 0 || pitSolid.TriangleCount == 0) {
                sw.Stop();
                elapsedMs = sw.Elapsed.TotalMilliseconds;
                diagnostics.Add($"{tag} ExactMeshBoolean skipped: empty input solid.");
                return null;
            }
            // BooleanHealthLog.Current (null in normal runs) records the call: status, reason if not clean, time, triangles, volumes
            var done = BooleanHealthLog.Run(BooleanHealthLog.Current, "seam-block", "pit-void", seamSolid, pitSolid, ExactMeshBoolean.Operations.Difference, double.NaN,
                out var op, out _);
            bool ok = done != null;
            sw.Stop();
            elapsedMs = sw.Elapsed.TotalMilliseconds;
            clean = op.RoundingClean;

            if (!ok || op.Result == null) {
                diagnostics.Add($"{tag} ExactMeshBoolean failed ({op.Status}: {op.Error}) on {seamSolid.TriangleCount}+{pitSolid.TriangleCount} tris in {elapsedMs:F0} ms.");
                return null;
            }
            if (!op.RoundingClean)
                diagnostics.Add($"{tag} ExactMeshBoolean SafeRounding not clean on {seamSolid.TriangleCount}+{pitSolid.TriangleCount} -> {op.Result.TriangleCount} tris ({elapsedMs:F0} ms).");
            if (elapsedMs > 1500.0)
                diagnostics.Add($"{tag} ExactMeshBoolean slow: {elapsedMs:F0} ms on {seamSolid.TriangleCount}+{pitSolid.TriangleCount} tris -> {op.Result.TriangleCount} tris.");
            succeeded = true;
            return op.Result;
        }

        static double ClosedMeshVolume(DMesh3 mesh)
        {
            double v = 0.0;
            foreach (int tid in mesh.TriangleIndices()) {
                Index3i t = mesh.GetTriangle(tid);
                Vector3d a = mesh.GetVertex(t.a), b = mesh.GetVertex(t.b), c = mesh.GetVertex(t.c);
                v += a.Cross(b).Dot(c) / 6.0;
            }
            return Math.Abs(v);
        }

        static TetMesh3 TetrahedralizeSolid(
            DMesh3 solid, double zScale, int targetTets, double relAlpha, double relOffset,
            List<string> diagnostics, string tag, out double surfVol, out double tetVol, out double driftPercent, out double elapsedMs)
        {
            elapsedMs = 0.0;
            surfVol = 0.0;
            tetVol = 0.0;
            driftPercent = 0.0;
            if (solid == null || solid.TriangleCount == 0) return null;

            surfVol = ClosedMeshVolume(solid);
            DMesh3 input = Math.Abs(zScale - 1.0) < 1e-9 ? solid : new DMesh3(solid);
            if (Math.Abs(zScale - 1.0) >= 1e-9) {
                foreach (int vid in input.VertexIndices()) {
                    Vector3d v = input.GetVertex(vid);
                    input.SetVertex(vid, new Vector3d(v.x, v.y, v.z * zScale));
                }
            }

            var sw = Stopwatch.StartNew();
            var tetGen = new MeshTetrahedralization(input) {
                RelativeAlpha = relAlpha,
                RelativeOffset = relOffset,
                TargetTetCount = targetTets,
                CreaseAngleDegrees = 30.0
            };
            bool ok = tetGen.Compute();
            sw.Stop();
            elapsedMs = sw.Elapsed.TotalMilliseconds;

            // (a slab scaled in z at a fixed tet count: used as it is, the volume error is named)
            bool follows = tetGen.Status != MeshTetrahedralization.TetStatus.InputNotFollowed;
            if (!follows) diagnostics.Add($"{tag} {tetGen.Error}");
            if ((!ok && follows) || tetGen.Result == null || tetGen.Result.Tets.Count == 0) {
                diagnostics.Add($"{tag} MeshTetrahedralization failed ({tetGen.Status}: {tetGen.Error}) on {solid.VertexCount}v/{solid.TriangleCount}t in {elapsedMs:F0} ms.");
                return null;
            }

            TetMesh3 result = tetGen.Result;
            if (Math.Abs(zScale - 1.0) >= 1e-9) {
                for (int i = 0; i < result.Vertices.Count; ++i) {
                    Vector3d v = result.Vertices[i];
                    result.Vertices[i] = new Vector3d(v.x, v.y, v.z / zScale);
                }
                diagnostics.Add($"{tag} Z-scale {zScale:F1}x used during alpha-wrap/tet due to thin-slab aspect ratio ({solid.TriangleCount} tris -> {result.Tets.Count} tets).");
            }
            int inverted = 0;
            foreach (Index4i t in result.Tets) {
                double sv = (result.Vertices[t.b] - result.Vertices[t.a]).Cross(result.Vertices[t.c] - result.Vertices[t.a]).Dot(result.Vertices[t.d] - result.Vertices[t.a]) / 6.0;
                if (sv <= 0.0) ++inverted;
                tetVol += Math.Abs(sv);
            }
            if (inverted > 0)
                diagnostics.Add($"{tag} inverted or degenerate tets (signed vol <= 0): {inverted}/{result.Tets.Count}.");
            driftPercent = surfVol > 1e-6 ? Math.Abs(tetVol - surfVol) / surfVol * 100.0 : 0.0;
            if (driftPercent > 1.0)
                diagnostics.Add($"{tag} alpha-wrap tet volume drift {(tetVol - surfVol) / surfVol * 100.0:+0.0;-0.0}% ({surfVol:F0} -> {tetVol:F0} m³) on {solid.TriangleCount} tris -> {result.Tets.Count} tets.");
            if (elapsedMs > 2000.0)
                diagnostics.Add($"{tag} MeshTetrahedralization slow: {elapsedMs:F0} ms for {solid.TriangleCount} tris -> {result.Tets.Count} tets.");

            return result;
        }

        static bool AppendRecordsAndMeasure(
            TetMesh3 tetMesh, SeamTetBlockModel model, bool isRemaining, string tag)
        {
            if (tetMesh == null || tetMesh.Tets.Count == 0) return true;

            string invalid = TetMeshQuality.NotValidReason(tetMesh);
            if (invalid != null) {
                model.ValidityIssues.Add($"{tag}: {invalid}");
                model.Diagnostics.Add($"{tag} TetMeshQuality.NotValidReason ({tetMesh.Tets.Count} tets): {invalid}");
            }

            int badDih = 0;
            double localMin = 180.0, localMax = 0.0;
            for (int c = 0; c < tetMesh.Tets.Count; ++c) {
                Index4i t = tetMesh.Tets[c];
                Vector3d a = tetMesh.Vertices[t.a], b = tetMesh.Vertices[t.b], vc = tetMesh.Vertices[t.c], d = tetMesh.Vertices[t.d];
                double vol = Math.Abs((b - a).Cross(vc - a).Dot(d - a) / 6.0);
                if (vol <= 0.0) continue;

                TetMeshQuality.Measure(a, b, vc, d, out double re, out double mind, out double maxd);
                if (mind < localMin) localMin = mind;
                if (maxd > localMax) localMax = maxd;
                if (mind < model.MinDihedralDeg) model.MinDihedralDeg = mind;
                if (maxd > model.MaxDihedralDeg) model.MaxDihedralDeg = maxd;
                if (IsFinite(re) && re > model.WorstRadiusEdge) model.WorstRadiusEdge = re;
                if (mind < 5.0 || maxd > 170.0) ++badDih;

                Vector3d cent = 0.25 * (a + b + vc + d);
                if (!TryInterpolateIdw(model.Boreholes, cent, out double cal, out double ash, out double sul, out CoalQualityClass cls, out string err)) {
                    model.Status = SeamBlockModelStatus.InvalidInput;
                    model.Error = err;
                    model.Diagnostics.Add($"{tag} IDW failed: {err}");
                    return false;
                }
                double tonnes = vol * model.DensityTPerM3;
                var rec = new TetQualityRecord {
                    Centroid = cent, VolumeM3 = vol, Tonnes = tonnes,
                    CalorificMJPerKg = cal, AshPercent = ash, SulphurPercent = sul, Class = cls
                };
                if (isRemaining) model.RemainingRecords.Add(rec);
                else model.WholeRecords.Add(rec);
            }
            if (badDih > 0)
                model.Diagnostics.Add($"{tag} poor dihedral angles (<5° or >170°): {badDih}/{tetMesh.Tets.Count} tets (min {localMin:F2}°, max {localMax:F2}°).");
            return true;
        }

        static void AggregateSummaries(SeamTetBlockModel model)
        {
            model.ByClass.Clear();
            double wholeTetVol = model.WholeRecords.Sum(r => r.VolumeM3);
            double remTetVol = model.RemainingRecords.Sum(r => r.VolumeM3);
            model.WholeTetVolumeM3 = wholeTetVol;
            model.RemainingTetVolumeM3 = remTetVol;

            // Volume comes from the closed surface mesh (not the noisy alpha-wrap tet sum), while quality class shares come from the tets.
            double wholeTargetVol = model.WholeSurfaceVolumeM3 > 0.0 ? model.WholeSurfaceVolumeM3 : wholeTetVol;
            double remTargetVol = model.RemainingSurfaceVolumeM3 > 0.0 ? model.RemainingSurfaceVolumeM3 : remTetVol;
            double wholeScale = wholeTetVol > 0.0 ? wholeTargetVol / wholeTetVol : 0.0;
            double remScale = remTetVol > 0.0 ? remTargetVol / remTetVol : 0.0;

            model.WholeTotalVolumeM3 = wholeTargetVol;
            model.WholeTotalTonnes = wholeTargetVol * model.DensityTPerM3;
            model.RemainingTotalVolumeM3 = remTargetVol;
            model.RemainingTotalTonnes = remTargetVol * model.DensityTPerM3;

            foreach (CoalQualityClass cls in Enum.GetValues(typeof(CoalQualityClass))) {
                var w = model.WholeRecords.Where(r => r.Class == cls).ToList();
                var rem = model.RemainingRecords.Where(r => r.Class == cls).ToList();
                var meanSrc = rem.Count > 0 ? rem : w;
                double wSum = meanSrc.Sum(r => r.VolumeM3);
                double wClassVol = w.Sum(r => r.VolumeM3) * wholeScale;
                double rClassVol = rem.Sum(r => r.VolumeM3) * remScale;
                model.ByClass.Add(new QualityClassSummary {
                    Class = cls,
                    WholeTetCount = w.Count,
                    WholeVolumeM3 = wClassVol,
                    WholeTonnes = wClassVol * model.DensityTPerM3,
                    RemainingTetCount = rem.Count,
                    RemainingVolumeM3 = rClassVol,
                    RemainingTonnes = rClassVol * model.DensityTPerM3,
                    MeanCalorificMJPerKg = wSum > 0 ? meanSrc.Sum(r => r.CalorificMJPerKg * r.VolumeM3) / wSum : 0.0,
                    MeanAshPercent = wSum > 0 ? meanSrc.Sum(r => r.AshPercent * r.VolumeM3) / wSum : 0.0,
                    MeanSulphurPercent = wSum > 0 ? meanSrc.Sum(r => r.SulphurPercent * r.VolumeM3) / wSum : 0.0
                });
            }
        }

        /// <summary>
        /// Builds and evaluates a tet block model on a procedural box seam (used for exact-volume unit tests and benchmarks).
        /// Returns an explicit <see cref="SeamTetBlockModel.Status"/> and <see cref="SeamTetBlockModel.Error"/> on failure.
        /// </summary>
        public static SeamTetBlockModel BuildForBoxSeam(
            double x0, double y0, double x1, double y1, double zBot, double zTop,
            DMesh3 pitCutSolid = null, IReadOnlyList<BoreholeSample> boreholes = null,
            int seed = 42, int targetTets = 400, double densityTPerM3 = 1.3, double maxVolumeDriftPercent = 15.0)
        {
            var model = new SeamTetBlockModel {
                Seed = seed,
                DensityTPerM3 = densityTPerM3,
                Synthetic = true,
                VolumeDriftTolerancePercent = maxVolumeDriftPercent
            };
            if (!IsFinite(x0) || !IsFinite(y0) || !IsFinite(x1) || !IsFinite(y1) || !IsFinite(zBot) || !IsFinite(zTop) ||
                !(x1 > x0) || !(y1 > y0) || !(zTop > zBot) || !IsFinite(densityTPerM3) || !(densityTPerM3 > 0.0)) {
                model.Status = SeamBlockModelStatus.InvalidInput;
                model.Error = "Box seam bounds and density must be finite and strictly positive.";
                return model;
            }
            if (boreholes != null) {
                if (boreholes.Count == 0) {
                    model.Status = SeamBlockModelStatus.NoBoreholes;
                    model.Error = "At least one borehole sample is required.";
                    return model;
                }
                model.Boreholes.AddRange(boreholes);
            } else {
                model.Boreholes.AddRange(GenerateSyntheticBoreholes(x0, y0, x1, y1, (_, _) => (zTop, zBot), 8, seed));
            }

            DMesh3 wholeMesh = BuildPrismMesh(x0, y0, x1, y1, (_, _) => zBot, (_, _) => zTop, 2, 2);
            double thickness = Math.Max(0.5, zTop - zBot);
            double span = Math.Max(x1 - x0, y1 - y0);
            double zScale = span / thickness > 30.0 ? Math.Min(20.0, span / (thickness * 12.0)) : 1.0;

            TetMesh3 wholeTet = TetrahedralizeSolid(wholeMesh, zScale, targetTets, 24.0, 1600.0, model.Diagnostics, "BoxSeam-Whole",
                out double wholeSurfV, out _, out double wholeDrift, out double tWhole);
            model.TetMs += tWhole;
            if (wholeTet == null) {
                model.Status = SeamBlockModelStatus.TetrahedralizationFailed;
                model.Error = model.Diagnostics.LastOrDefault() ?? "Whole seam tetrahedralization failed.";
                AggregateSummaries(model);
                return model;
            }
            model.WholeSurfaceVolumeM3 += wholeSurfV;
            model.MaxVolumeDriftPercent = Math.Max(model.MaxVolumeDriftPercent, wholeDrift);
            model.WholeMeshes.Add(wholeTet);
            if (!AppendRecordsAndMeasure(wholeTet, model, false, "BoxSeam-Whole")) {
                AggregateSummaries(model);
                return model;
            }

            bool clean = true, subOk = true;
            double tBool = 0.0;
            DMesh3 remMesh = pitCutSolid != null
                ? SubtractPit(wholeMesh, pitCutSolid, model.Diagnostics, "BoxSeam-Rem", out clean, out subOk, out tBool)
                : new DMesh3(wholeMesh);
            model.BooleanClean = clean;
            model.BooleanMs += tBool;
            if (!subOk || remMesh == null) {
                model.Status = SeamBlockModelStatus.BooleanFailed;
                model.Error = model.Diagnostics.LastOrDefault() ?? "ExactMeshBoolean pit subtraction failed.";
                AggregateSummaries(model);
                return model;
            }

            if (remMesh.TriangleCount > 0) {
                double remSurfV = ClosedMeshVolume(remMesh);
                if (remSurfV > 1e-3) {
                    TetMesh3 remTet = TetrahedralizeSolid(remMesh, zScale, targetTets, 24.0, 1600.0, model.Diagnostics, "BoxSeam-Rem",
                        out _, out _, out double remDrift, out double tRem);
                    model.TetMs += tRem;
                    if (remTet == null) {
                        model.Status = SeamBlockModelStatus.TetrahedralizationFailed;
                        model.Error = model.Diagnostics.LastOrDefault() ?? "Remaining seam tetrahedralization failed.";
                        AggregateSummaries(model);
                        return model;
                    }
                    model.RemainingSurfaceVolumeM3 += remSurfV;
                    model.MaxVolumeDriftPercent = Math.Max(model.MaxVolumeDriftPercent, remDrift);
                    model.RemainingMeshes.Add(remTet);
                    if (!AppendRecordsAndMeasure(remTet, model, true, "BoxSeam-Rem")) {
                        AggregateSummaries(model);
                        return model;
                    }
                }
            }

            AggregateSummaries(model);
            if (model.Ok && IsFinite(model.VolumeDriftTolerancePercent) && model.MaxVolumeDriftPercent > model.VolumeDriftTolerancePercent) {
                model.Status = SeamBlockModelStatus.VolumeDriftExceeded;
                model.Error = $"Alpha-wrap tet volume drift {model.MaxVolumeDriftPercent:F1}% exceeds tolerance {model.VolumeDriftTolerancePercent:F1}%.";
            }
            return model;
        }

        /// <summary>
        /// Builds the constrained tet block model for both synthetic Hambach lignite benches (380-405 m and 409-445 m below the reference horizon)
        /// and subtracts the active pit surface using <see cref="ExactMeshBoolean"/>.
        /// Note: seam horizons are sampled on at most a 12x12 grid (smearing the fault step slightly), and the pit void uses a 5-point minimum filter
        /// (biasing pit removal conservatively upward). Coal tonnes use closed surface volumes (1.3 t/m³ assumed in-bank lignite density).
        /// </summary>
        public static SeamTetBlockModel BuildForTerrain(DgmTileStore store, int seed = 42, int boreholeCount = 16, int targetTetsPerBench = 900, double maxVolumeDriftPercent = double.PositiveInfinity)
        {
            var model = new SeamTetBlockModel {
                Seed = seed,
                DensityTPerM3 = DgmTileStore.ClassDensity[3],
                Synthetic = true,
                VolumeDriftTolerancePercent = maxVolumeDriftPercent
            };
            if (store == null || store.Tiles == null) {
                model.Status = SeamBlockModelStatus.InvalidInput;
                model.Error = "Terrain store is null or has no loaded tiles.";
                return model;
            }
            if (boreholeCount < 1) {
                model.Status = SeamBlockModelStatus.NoBoreholes;
                model.Error = "boreholeCount must be at least 1.";
                return model;
            }

            double w = store.WidthMetres, h = store.HeightMetres;
            int gridN = Math.Min(12, Math.Max(4, (int)Math.Round(Math.Max(w, h) / 1600.0) + 4));

            model.Boreholes.AddRange(GenerateSyntheticBoreholes(0.0, 0.0, w, h, (x, y) => {
                var sz = store.SeamZ(x, y);
                return (sz.roofZ, sz.baseZ);
            }, boreholeCount, seed));

            double zAirTop = Math.Max(store.ZMax, store.ZRef) + 200.0;
            int pitN = Math.Max(gridN, 28);
            double cellSpan = Math.Max(w, h) / pitN;
            double MinPitZ(double x, double y)
            {
                double m = store.SampleHeight(x, y);
                double r = cellSpan * 0.35;
                if (r > 5.0) {
                    m = Math.Min(m, store.SampleHeight(Math.Clamp(x - r, 0, w - 1), y));
                    m = Math.Min(m, store.SampleHeight(Math.Clamp(x + r, 0, w - 1), y));
                    m = Math.Min(m, store.SampleHeight(x, Math.Clamp(y - r, 0, h - 1)));
                    m = Math.Min(m, store.SampleHeight(x, Math.Clamp(y + r, 0, h - 1)));
                }
                return m;
            }
            DMesh3 pitVoid = BuildPrismMesh(0.0, 0.0, w, h, MinPitZ, (_, _) => zAirTop, pitN, pitN, minThickness: 1.0);

            var benches = new (string name, double dTop, double dBot)[] {
                ("UpperSeam(assumed)", DgmTileStore.SeamRoofDepthM, DgmTileStore.PartingTopDepthM),
                ("LowerSeam(assumed)", DgmTileStore.PartingBottomDepthM, DgmTileStore.SeamBaseDepthM)
            };

            double span = Math.Max(w, h);
            foreach (var bench in benches) {
                double benchThickness = Math.Max(1.0, bench.dBot - bench.dTop);
                double zScale = span / benchThickness > 12.0
                    ? Math.Clamp(span / (benchThickness * 10.0), 1.0, 20.0)
                    : 1.0;

                DMesh3 seamSolid = BuildPrismMesh(0.0, 0.0, w, h,
                    (x, y) => store.LocalHorizonZRef(x, y) - bench.dBot,
                    (x, y) => store.LocalHorizonZRef(x, y) - bench.dTop,
                    gridN, gridN, minThickness: 1.0);

                TetMesh3 wholeTet = TetrahedralizeSolid(seamSolid, zScale, targetTetsPerBench, 40.0, 1600.0, model.Diagnostics, $"{bench.name}-Whole",
                    out double wSurfV, out _, out double wDrift, out double tW);
                model.TetMs += tW;
                if (wholeTet == null) {
                    model.Status = SeamBlockModelStatus.TetrahedralizationFailed;
                    model.Error = model.Diagnostics.LastOrDefault() ?? $"{bench.name} whole-seam tetrahedralization failed.";
                    AggregateSummaries(model);
                    return model;
                }
                model.WholeSurfaceVolumeM3 += wSurfV;
                model.MaxVolumeDriftPercent = Math.Max(model.MaxVolumeDriftPercent, wDrift);
                model.WholeMeshes.Add(wholeTet);
                if (!AppendRecordsAndMeasure(wholeTet, model, false, $"{bench.name}-Whole")) {
                    AggregateSummaries(model);
                    return model;
                }

                DMesh3 remSolid = SubtractPit(seamSolid, pitVoid, model.Diagnostics, $"{bench.name}-Cut", out bool clean, out bool subOk, out double tB);
                model.BooleanMs += tB;
                model.BooleanClean &= clean;
                if (!subOk || remSolid == null) {
                    model.Status = SeamBlockModelStatus.BooleanFailed;
                    model.Error = model.Diagnostics.LastOrDefault() ?? $"{bench.name} pit boolean failed.";
                    AggregateSummaries(model);
                    return model;
                }

                if (remSolid.TriangleCount > 0) {
                    double rSurfV = ClosedMeshVolume(remSolid);
                    if (rSurfV > 1e-3) {
                        TetMesh3 remTet = TetrahedralizeSolid(remSolid, zScale, targetTetsPerBench, 40.0, 1600.0, model.Diagnostics, $"{bench.name}-Rem",
                            out _, out _, out double rDrift, out double tR);
                        model.TetMs += tR;
                        if (remTet == null) {
                            model.Status = SeamBlockModelStatus.TetrahedralizationFailed;
                            model.Error = model.Diagnostics.LastOrDefault() ?? $"{bench.name} remaining-seam tetrahedralization failed.";
                            AggregateSummaries(model);
                            return model;
                        }
                        model.RemainingSurfaceVolumeM3 += rSurfV;
                        model.MaxVolumeDriftPercent = Math.Max(model.MaxVolumeDriftPercent, rDrift);
                        model.RemainingMeshes.Add(remTet);
                        if (!AppendRecordsAndMeasure(remTet, model, true, $"{bench.name}-Rem")) {
                            AggregateSummaries(model);
                            return model;
                        }
                    }
                }
            }

            AggregateSummaries(model);
            if (model.Ok && IsFinite(model.VolumeDriftTolerancePercent) && model.MaxVolumeDriftPercent > model.VolumeDriftTolerancePercent) {
                model.Status = SeamBlockModelStatus.VolumeDriftExceeded;
                model.Error = $"Alpha-wrap tet volume drift {model.MaxVolumeDriftPercent:F1}% exceeds tolerance {model.VolumeDriftTolerancePercent:F1}%.";
            }
            return model;
        }
    }
    // ======================================================================================================================================
    // Digital-twin data interfaces. The demo never needs real data to run: every interface has a procedural implementation below. Real data
    // (belt axes, a deposit modelled as triangulated horizons with its faults, quality values) is plugged in by implementing the same interface.
    // Nothing here reads a file; a reader for a concrete format is the job of whoever owns the data.
    // ======================================================================================================================================

    /// <summary> Axis of one belt as a polyline in the terrain frame (metres) </summary>
    public sealed class BeltRouteData
    {
        public string Name = "";
        public List<Vector2> Polyline = new List<Vector2>();
        /// <summary> 0 = the demo default of the belt class </summary>
        public double CapacityBankM3PerHour;
        public string Source = "";
    }

    public interface IBeltRouteSource { IReadOnlyList<BeltRouteData> GetBeltRoutes(); }

    /// <summary> Belt axes given directly, for tests, examples or a reader of any file format </summary>
    public sealed class ListBeltRouteSource : IBeltRouteSource
    {
        readonly List<BeltRouteData> _routes;
        public ListBeltRouteSource(IEnumerable<BeltRouteData> routes) { _routes = routes.ToList(); }
        public IReadOnlyList<BeltRouteData> GetBeltRoutes() => _routes;
    }

    /// <summary> What importing a belt axis found and did </summary>
    public sealed class BeltImportReport
    {
        public string Name = "";
        public bool Accepted;
        public string Reason = "";
        public double LengthM;
        /// <summary> steepest gradient (degrees) of the ground along the axis before grading, and of the graded corridor </summary>
        public double GroundGradeDeg, GradedGradeDeg;
        public double CutM3, FillM3;
    }

    public static class BeltRouteImport
    {
        /// <summary>
        /// Checks every axis (at least two distinct finite points, inside the terrain, no gap longer than 400 m), measures the ground gradient along it and, when
        /// <paramref name="grade"/> is true, grades a belt corridor with <see cref="TerrainPlanner.GradeBeltLine"/> (earthworks are booked in the store).
        /// The belts are not wired into the material flow: the topology of a mine is a decision of the plan; this is the check and the earthwork of real axes.
        /// </summary>
        public static List<BeltImportReport> Check(DgmTileStore store, IBeltRouteSource source, bool grade = false)
        {
            var list = new List<BeltImportReport>();
            foreach (var r in source.GetBeltRoutes()) {
                var rep = new BeltImportReport { Name = r.Name };
                list.Add(rep);
                var pts = r.Polyline ?? new List<Vector2>();
                if (pts.Count < 2) { rep.Reason = "fewer than two points"; continue; }
                if (pts.Any(p => float.IsNaN(p.X) || float.IsNaN(p.Y) || float.IsInfinity(p.X) || float.IsInfinity(p.Y))) { rep.Reason = "non-finite point"; continue; }
                if (pts.Any(p => p.X < 0 || p.Y < 0 || p.X > store.WidthMetres || p.Y > store.HeightMetres)) { rep.Reason = "outside the terrain"; continue; }
                double len = 0.0; bool gap = false;
                for (int i = 1; i < pts.Count; ++i) { double d = Vector2.Distance(pts[i], pts[i - 1]); len += d; if (d > 400.0) gap = true; }
                if (len < 1.0) { rep.Reason = "zero length"; continue; }
                if (gap) { rep.Reason = "a segment is longer than 400 m (axis points missing)"; continue; }
                rep.LengthM = len;
                rep.GroundGradeDeg = TerrainPlanner.MaxGradeDeg(store, pts, TerrainPlanner.GradeBaselineM);
                rep.GradedGradeDeg = rep.GroundGradeDeg;
                if (grade) {
                    double c0 = store.EarthworkCutM3, f0 = store.EarthworkFillM3;
                    TerrainPlanner.GradeBeltLine(store, pts, TerrainPlanner.BeltMaxGradeDeg);
                    rep.CutM3 = store.EarthworkCutM3 - c0; rep.FillM3 = store.EarthworkFillM3 - f0;
                    rep.GradedGradeDeg = TerrainPlanner.MaxGradeDeg(store, pts, TerrainPlanner.GradeBaselineM);
                }
                rep.Accepted = true;
            }
            return list;
        }
    }

    /// <summary> One horizon of an imported deposit: a triangulated surface, single valued over (x, y) (a fault shows as a step of the surface) </summary>
    public sealed class DepositHorizon
    {
        public string Name = "";
        public DMesh3 Surface;
        public string Basis = "";
        TriangleQuadtree2d _index;

        /// <summary> Height of the horizon above (x, y), the highest where triangles lie above each other; false outside the surface </summary>
        public bool TryZ(double x, double y, out double z)
        {
            z = 0.0;
            if (Surface == null) return false;
            if (_index == null) {
                var triangles = new List<Triangle3d>(Surface.TriangleCount);
                foreach (int t in Surface.TriangleIndices()) {
                    Index3i tri = Surface.GetTriangle(t);
                    triangles.Add(new Triangle3d(Surface.GetVertex(tri.a), Surface.GetVertex(tri.b), Surface.GetVertex(tri.c)));
                }
                _index = new TriangleQuadtree2d(triangles);
            }
            var hits = new List<QuadtreeHeightHit2d>();
            _index.QueryHeights(new Vector2d(x, y), hits, 1e-6);
            if (hits.Count == 0) return false;
            z = hits[0].Height;
            foreach (var h in hits) z = Math.Max(z, h.Height);
            return true;
        }

        /// <summary> A regular triangle grid over a rectangle with heights from <paramref name="zFn"/> (a procedural horizon, or a gridded survey) </summary>
        public static DepositHorizon FromGrid(string name, double x0, double y0, double x1, double y1, double stepM, Func<double, double, double> zFn, string basis = "")
        {
            int nx = Math.Max(2, (int)Math.Ceiling((x1 - x0) / stepM) + 1), ny = Math.Max(2, (int)Math.Ceiling((y1 - y0) / stepM) + 1);
            var m = new DMesh3();
            for (int j = 0; j < ny; ++j)
                for (int i = 0; i < nx; ++i) {
                    double x = x0 + (x1 - x0) * i / (nx - 1), y = y0 + (y1 - y0) * j / (ny - 1);
                    m.AppendVertex(new Vector3d(x, y, zFn(x, y)));
                }
            for (int j = 0; j + 1 < ny; ++j)
                for (int i = 0; i + 1 < nx; ++i) {
                    int a = j * nx + i, b = a + 1, c = a + nx, d = c + 1;
                    m.AppendTriangle(a, b, d); m.AppendTriangle(a, d, c);
                }
            return new DepositHorizon { Name = name, Surface = m, Basis = basis };
        }
    }

    /// <summary> A fault as the model gives it (trace and throw); informational, the horizons already carry the step </summary>
    public sealed class DepositFault
    {
        public string Name = "";
        public List<Vector2> Trace = new List<Vector2>();
        public double ThrowM;
        public string Basis = "";
    }

    public interface IDepositSource
    {
        IReadOnlyList<DepositHorizon> Horizons { get; }
        IReadOnlyList<DepositFault> Faults { get; }
        /// <summary> What the data is: "synthetic" for procedural, a survey name otherwise. Shown with every result. </summary>
        string Provenance { get; }
    }

    public static class DepositNames { public const string SeamRoof = "Seam roof", SeamBase = "Seam base"; }

    /// <summary> The deposit given directly by its horizons </summary>
    public sealed class ListDepositSource : IDepositSource
    {
        readonly List<DepositHorizon> _h; readonly List<DepositFault> _f;
        public ListDepositSource(IEnumerable<DepositHorizon> horizons, IEnumerable<DepositFault> faults = null, string provenance = "imported")
        { _h = horizons.ToList(); _f = (faults ?? Enumerable.Empty<DepositFault>()).ToList(); Provenance = provenance; }
        public IReadOnlyList<DepositHorizon> Horizons => _h;
        public IReadOnlyList<DepositFault> Faults => _f;
        public string Provenance { get; }
        public DepositHorizon Find(string name) => _h.FirstOrDefault(x => x.Name == name);
    }

    /// <summary> The procedural deposit of the demo (roof and base of the main seam, with the dip and the fault step of the reference horizon), as triangulated horizons </summary>
    public static class ProceduralDeposit
    {
        public static ListDepositSource Create(DgmTileStore store, double stepM = 50.0)
        {
            double w = store.WidthMetres, h = store.HeightMetres;
            var roof = GeologySurfaces.Defs.First(d => d.Name.StartsWith("Seam roof")); var bas = GeologySurfaces.Defs.First(d => d.Name.StartsWith("Seam base"));
            return new ListDepositSource(new[] {
                DepositHorizon.FromGrid(DepositNames.SeamRoof, 0, 0, w, h, stepM, (x, y) => store.LocalHorizonZRef(x, y) - roof.DepthM, roof.Basis),
                DepositHorizon.FromGrid(DepositNames.SeamBase, 0, 0, w, h, stepM, (x, y) => store.LocalHorizonZRef(x, y) - bas.DepthM, bas.Basis)
            }, provenance: "synthetic (procedural horizons of the demo layer table)");
        }
    }

    /// <summary> Coal quality at a point of the deposit (calorific value MJ/kg, ash %, sulphur %) </summary>
    public interface ICoalQualitySource
    {
        bool TrySample(double x, double y, double z, out double calorificMJPerKg, out double ashPercent, out double sulphurPercent);
        string Provenance { get; }
    }

    /// <summary> Quality interpolated from borehole samples (synthetic ones from <see cref="SeamBlockModelBuilder.GenerateSyntheticBoreholes"/>, or measured ones) </summary>
    public sealed class BoreholeQualitySource : ICoalQualitySource
    {
        readonly IReadOnlyList<BoreholeSample> _bh;
        public BoreholeQualitySource(IReadOnlyList<BoreholeSample> boreholes, string provenance = "synthetic boreholes") { _bh = boreholes; Provenance = provenance; }
        public string Provenance { get; }
        public bool TrySample(double x, double y, double z, out double cal, out double ash, out double sul)
        {
            cal = ash = sul = 0.0;
            if (_bh == null || _bh.Count == 0) return false;
            var q = SeamBlockModelBuilder.InterpolateIdw(_bh.ToList(), new Vector3d(x, y, z));
            cal = q.Calorific; ash = q.Ash; sul = q.Sulphur;
            return true;
        }
    }

    // ======================================================================================================================================
    // Pit design and sequencing: the overburden to move and the coal to win for every advance cut of a pit, from the deposit and the terrain.
    // ======================================================================================================================================

    public sealed class PitCut
    {
        public int Index;
        public double X0, X1;
        public double OverburdenBankM3, CoalBankM3, CoalTonnes;
        /// <summary> overburden bank m3 per coal bank m3; infinity when the cut holds no coal </summary>
        public double StrippingRatio => CoalBankM3 > 1e-9 ? OverburdenBankM3 / CoalBankM3 : double.PositiveInfinity;
        public double MeanCalorificMJPerKg, MeanAshPercent, MeanSulphurPercent;
        /// <summary> days to move the cut at <c>nameplate x operating factor</c> of the machines given to <see cref="PitSequencer.Plan"/> </summary>
        public double Days;
        public double CumulativeCoalTonnes, CumulativeDays;
        /// <summary> tonnes-weighted calorific value of everything mined up to and including this cut </summary>
        public double CumulativeMeanCalorificMJPerKg;
    }

    public sealed class PitSequence
    {
        public List<PitCut> Cuts = new List<PitCut>();
        public double TotalOverburdenBankM3, TotalCoalBankM3, TotalCoalTonnes, TotalDays;
        public double StrippingRatio => TotalCoalBankM3 > 1e-9 ? TotalOverburdenBankM3 / TotalCoalBankM3 : double.PositiveInfinity;
        public string DepositProvenance = "", QualityProvenance = "";
        public bool Certified => false;
        public string Disclaimer => "NON-CERTIFIED demo figures; not a resource estimate and not a mine plan.";
    }

    public static class PitSequencer
    {
        public const double DefaultDensityTPerM3 = 1.3;

        /// <summary>
        /// Splits the rectangle [x0,x1] x [y0,y1] into <paramref name="cuts"/> strips along x (the advance direction, ascending) and, per strip, integrates over cells of
        /// <paramref name="cellM"/>: overburden = terrain above the seam roof, coal = between roof and base (clipped by the terrain), quality sampled at mid seam and weighted by volume.
        /// Machine capacity (loose m3 per hour, swell 1.25) times the operating factor gives the duration. Horizons are found by name <see cref="DepositNames"/>.
        /// </summary>
        public static PitSequence Plan(DgmTileStore terrain, IDepositSource deposit, ICoalQualitySource quality, double x0, double y0, double x1, double y1, int cuts,
            double cellM = 25.0, double machineCapacityLooseM3PerHour = 0.0, double operatingFactor = 1.0, double densityTPerM3 = DefaultDensityTPerM3)
        {
            var roof = deposit.Horizons.FirstOrDefault(h => h.Name == DepositNames.SeamRoof);
            var bas = deposit.Horizons.FirstOrDefault(h => h.Name == DepositNames.SeamBase);
            if (roof == null || bas == null) throw new ArgumentException("the deposit needs the horizons '" + DepositNames.SeamRoof + "' and '" + DepositNames.SeamBase + "'");
            if (cuts < 1 || x1 <= x0 || y1 <= y0 || cellM <= 0) throw new ArgumentException("invalid area or cut count");
            var seq = new PitSequence { DepositProvenance = deposit.Provenance, QualityProvenance = quality?.Provenance ?? "none" };
            double wCut = (x1 - x0) / cuts, cumTonnes = 0.0, cumCalT = 0.0, cumDays = 0.0;
            double bankPerHour = machineCapacityLooseM3PerHour > 0 ? machineCapacityLooseM3PerHour / SpreaderAgent.SwellFactor * Math.Max(1e-9, operatingFactor) : 0.0;
            for (int c = 0; c < cuts; ++c) {
                var cut = new PitCut { Index = c, X0 = x0 + c * wCut, X1 = x0 + (c + 1) * wCut };
                int nx = Math.Max(1, (int)Math.Round(wCut / cellM)), ny = Math.Max(1, (int)Math.Round((y1 - y0) / cellM));
                double dx = wCut / nx, dy = (y1 - y0) / ny, dA = dx * dy, sCal = 0, sAsh = 0, sSul = 0, sW = 0;
                for (int j = 0; j < ny; ++j)
                    for (int i = 0; i < nx; ++i) {
                        double x = cut.X0 + (i + 0.5) * dx, y = y0 + (j + 0.5) * dy;
                        if (!roof.TryZ(x, y, out double zr) || !bas.TryZ(x, y, out double zb)) continue;
                        double zt = terrain.SampleHeight(x, y);
                        cut.OverburdenBankM3 += Math.Max(0.0, zt - zr) * dA;
                        double top = Math.Min(zt, zr), th = Math.Max(0.0, top - zb);
                        if (th <= 0) continue;
                        cut.CoalBankM3 += th * dA;
                        if (quality != null && quality.TrySample(x, y, zb + th * 0.5, out double cal, out double ash, out double sul)) { double wv = th * dA; sCal += cal * wv; sAsh += ash * wv; sSul += sul * wv; sW += wv; }
                    }
                cut.CoalTonnes = cut.CoalBankM3 * densityTPerM3;
                if (sW > 0) { cut.MeanCalorificMJPerKg = sCal / sW; cut.MeanAshPercent = sAsh / sW; cut.MeanSulphurPercent = sSul / sW; }
                cut.Days = bankPerHour > 0 ? (cut.OverburdenBankM3 + cut.CoalBankM3) / bankPerHour / 24.0 : 0.0;
                cumTonnes += cut.CoalTonnes; cumCalT += cut.MeanCalorificMJPerKg * cut.CoalTonnes; cumDays += cut.Days;
                cut.CumulativeCoalTonnes = cumTonnes; cut.CumulativeDays = cumDays;
                cut.CumulativeMeanCalorificMJPerKg = cumTonnes > 0 ? cumCalT / cumTonnes : 0.0;
                seq.Cuts.Add(cut);
                seq.TotalOverburdenBankM3 += cut.OverburdenBankM3; seq.TotalCoalBankM3 += cut.CoalBankM3; seq.TotalCoalTonnes += cut.CoalTonnes; seq.TotalDays += cut.Days;
            }
            return seq;
        }
    }


    /// <summary> Regular grid of elevations (m NHN) over the demo window; nodes at X0 + i*Cell, Y0 + j*Cell, bilinear sampling, clamped at the border. </summary>
    public sealed class GeoGrid
    {
        public double X0, Y0, Cell;
        public int Nx, Ny;
        public float[] Z;

        public GeoGrid(double x0, double y0, double cell, int nx, int ny) { X0 = x0; Y0 = y0; Cell = cell; Nx = nx; Ny = ny; Z = new float[nx * ny]; }

        public double Sample(double x, double y)
        {
            double fx = Math.Clamp((x - X0) / Cell, 0.0, Nx - 1.0), fy = Math.Clamp((y - Y0) / Cell, 0.0, Ny - 1.0);
            int i = Math.Min((int)fx, Nx - 2), j = Math.Min((int)fy, Ny - 2);
            if (i < 0) i = 0; if (j < 0) j = 0;
            double tx = fx - i, ty = fy - j;
            int i1 = Math.Min(i + 1, Nx - 1), j1 = Math.Min(j + 1, Ny - 1);
            double a = Z[j * Nx + i], b = Z[j * Nx + i1], c = Z[j1 * Nx + i], d = Z[j1 * Nx + i1];
            return (a * (1 - tx) + b * tx) * (1 - ty) + (c * (1 - tx) + d * tx) * ty;
        }

        /// <summary> the grid as a triangle surface (two triangles per cell, z up) </summary>
        public DMesh3 ToMesh()
        {
            var m = new DMesh3();
            for (int j = 0; j < Ny; ++j) for (int i = 0; i < Nx; ++i) m.AppendVertex(new Vector3d(X0 + i * Cell, Y0 + j * Cell, Z[j * Nx + i]));
            for (int j = 0; j + 1 < Ny; ++j)
                for (int i = 0; i + 1 < Nx; ++i) {
                    int v00 = j * Nx + i, v10 = v00 + 1, v01 = v00 + Nx, v11 = v01 + 1;
                    m.AppendTriangle(v00, v10, v11); m.AppendTriangle(v00, v11, v01);
                }
            return m;
        }
    }

    /// <summary> One layer of the column: <see cref="Top"/> above <see cref="Base"/> (null base = down to the floor of the model), material class 0..4 (see <see cref="DgmTileStore.ClassDensity"/>; 3 = coal). </summary>
    public sealed class GeoLayer
    {
        public string Name;
        public int Cls;
        public GeoGrid Top, Base;
    }

    /// <summary>
    /// Geology of the demo as layers between height grids. Primary data path: triangle meshes (OBJ/STL/PLY via the g3 readers) listed in a manifest JSON
    /// (<see cref="FromManifest"/>); the assumed model of the demo is generated procedurally (<see cref="BuildAssumed"/>) and can be written in the same
    /// form (<see cref="ExportMeshes"/>), so better data replaces the files and no code. Details: docs/internal/design/GEOTECH_ORACLES.md section 10.
    /// </summary>
    public sealed class GeologyModel
    {
        public const double FloorBelowM = 1500.0;
        public string Basis = "";
        public List<string> Notes = new List<string>();
        public List<GeoLayer> Layers = new List<GeoLayer>();

        /// <summary> highest layer top at x, y (the column top); NaN without layers </summary>
        public double ColumnTop(double x, double y)
        {
            double t = double.NegativeInfinity;
            foreach (var l in Layers) t = Math.Max(t, l.Top.Sample(x, y));
            return Layers.Count == 0 ? double.NaN : t;
        }

        double BaseOf(GeoLayer l, double x, double y) => l.Base != null ? l.Base.Sample(x, y) : l.Top.Sample(x, y) - FloorBelowM;

        /// <summary> class of the point; above the column top 0 (topsoil), in a gap between layers 1 (sand/gravel) </summary>
        public int ClassAt(double x, double y, double z)
        {
            if (z > ColumnTop(x, y)) return 0;
            foreach (var l in Layers)
                if (z <= l.Top.Sample(x, y) && z > BaseOf(l, x, y)) return l.Cls;
            return 1;
        }

        /// <summary> top, bottom and class of layer k at x, y </summary>
        public (double zTop, double zBot, int cls) Band(int k, double x, double y)
        {
            var l = Layers[k];
            return (l.Top.Sample(x, y), BaseOf(l, x, y), l.Cls);
        }

        /// <summary> strata of the column at x, y as the terrain planner wants them: ascending boundaries (first -inf, last +inf) and the class of each band between them; above the column top class 4, gaps class 1 </summary>
        public double[] StratumBoundaries(double x, double y, out int[] bandClass)
        {
            var cuts = new SortedSet<double>();
            foreach (var l in Layers) { cuts.Add(l.Top.Sample(x, y)); cuts.Add(BaseOf(l, x, y)); }
            var b = new List<double> { double.NegativeInfinity }; b.AddRange(cuts); b.Add(double.PositiveInfinity);
            double top = ColumnTop(x, y);
            var cls = new int[b.Count - 1];
            for (int i = 0; i < cls.Length; ++i) {
                double lo = b[i], hi = b[i + 1];
                double mid = double.IsNegativeInfinity(lo) ? hi - 1.0 : double.IsPositiveInfinity(hi) ? lo + 1.0 : 0.5 * (lo + hi);
                cls[i] = mid > top ? 4 : ClassAt(x, y, mid);
            }
            bandClass = cls;
            return b.ToArray();
        }

        /// <summary> top and bottom of the first non-coal layer that lies between two coal layers (the parting), NaN if there is none </summary>
        public (double top, double bottom) PartingZ(double x, double y)
        {
            int first = Layers.FindIndex(l => l.Cls == 3), last = Layers.FindLastIndex(l => l.Cls == 3);
            for (int i = first + 1; first >= 0 && i < last; ++i)
                if (Layers[i].Cls != 3) return (Layers[i].Top.Sample(x, y), BaseOf(Layers[i], x, y));
            return (double.NaN, double.NaN);
        }

        public (double roofZ, double baseZ) SeamZ(double x, double y)
        {
            double roof = double.NaN, bas = double.NaN;
            foreach (var l in Layers) {
                if (l.Cls != 3) continue;
                double t = l.Top.Sample(x, y), b = BaseOf(l, x, y);
                roof = double.IsNaN(roof) ? t : Math.Max(roof, t);
                bas = double.IsNaN(bas) ? b : Math.Min(bas, b);
            }
            return (roof, bas);
        }

        /// <summary> thickness of coal (class 3) between zBottom and zTop; same accounting as <see cref="AccumulateClasses"/> (first layer wins where layers overlap) </summary>
        public double CoalThicknessBetween(double x, double y, double zTop, double zBottom)
        {
            var acc = new double[5];
            AccumulateClasses(x, y, zTop, zBottom, acc);
            return acc[3];
        }

        /// <summary> adds the thickness of each class between zBottom and zTop to dst (the first layer wins where layers overlap); above the column top class 4 (dump, hill, forest), gaps and below the layers class 1 </summary>
        public void AccumulateClasses(double x, double y, double zTop, double zBottom, double[] dst, double horizonJitterM = 0.0)
        {
            if (zTop <= zBottom) return;
            var cuts = new List<double> { zTop, zBottom };
            double top = ColumnTop(x, y) + horizonJitterM;
            if (top > zBottom && top < zTop) cuts.Add(top);
            foreach (var l in Layers) {
                double t = l.Top.Sample(x, y) + horizonJitterM, b = BaseOf(l, x, y) + horizonJitterM;
                if (t > zBottom && t < zTop) cuts.Add(t);
                if (b > zBottom && b < zTop) cuts.Add(b);
            }
            cuts.Sort((p, q) => q.CompareTo(p));
            for (int k = 0; k + 1 < cuts.Count; ++k) {
                double a = cuts[k], b = cuts[k + 1], mid = 0.5 * (a + b);
                if (a - b <= 0) continue;
                int cls = 1;
                if (mid > top) cls = 4;
                else foreach (var l in Layers)
                    if (mid <= l.Top.Sample(x, y) + horizonJitterM && mid > BaseOf(l, x, y) + horizonJitterM) { cls = l.Cls; break; }
                dst[cls] += a - b;
            }
        }

        /// <summary>
        /// Closed solid of layer <paramref name="k"/>: the top grid surface, the base grid surface (reversed) and the four side walls at the window
        /// border, outward oriented, sharing vertices (a layer without base goes down to <see cref="FloorBelowM"/>). Top and base use the same grid
        /// diagonals, so the solid is exactly the union of the triangular prisms between them. Where the thickness is zero the two surfaces coincide
        /// (a pinch-out): those vertices are merged, and a top and base triangle that both collapse onto the same three vertices are dropped together, so the result stays manifold.
        /// </summary>
        public DMesh3 BuildLayerSolid(int k)
        {
            var l = Layers[k];
            var top = l.Top; int nx = top.Nx, ny = top.Ny;
            var mesh = new DMesh3();
            var vt = new int[nx * ny]; var vb = new int[nx * ny];
            for (int j = 0; j < ny; ++j)
                for (int i = 0; i < nx; ++i) {
                    int q = j * nx + i; double x = top.X0 + i * top.Cell, y = top.Y0 + j * top.Cell;
                    double zt = top.Z[q], zb = l.Base != null ? l.Base.Z[q] : zt - FloorBelowM;
                    vt[q] = mesh.AppendVertex(new Vector3d(x, y, zt));
                    vb[q] = zb < zt ? mesh.AppendVertex(new Vector3d(x, y, zb)) : vt[q];
                }
            void Tri(int a, int b, int c) { if (a != b && b != c && a != c) mesh.AppendTriangle(a, b, c); }
            for (int j = 0; j + 1 < ny; ++j)
                for (int i = 0; i + 1 < nx; ++i) {
                    int q00 = j * nx + i, q10 = q00 + 1, q01 = q00 + nx, q11 = q01 + 1;
                    bool P(int q) => vt[q] == vb[q];
                    if (!(P(q00) && P(q10) && P(q11))) { Tri(vt[q00], vt[q10], vt[q11]); Tri(vb[q00], vb[q11], vb[q10]); }
                    if (!(P(q00) && P(q11) && P(q01))) { Tri(vt[q00], vt[q11], vt[q01]); Tri(vb[q00], vb[q01], vb[q11]); }
                }
            for (int i = 0; i + 1 < nx; ++i) {          // y = min wall (normal -y) and y = max wall (+y)
                int a = i, b = i + 1, c = (ny - 1) * nx + i, d = c + 1;
                Tri(vt[a], vb[a], vb[b]); Tri(vt[a], vb[b], vt[b]);
                Tri(vt[c], vt[d], vb[d]); Tri(vt[c], vb[d], vb[c]);
            }
            for (int j = 0; j + 1 < ny; ++j) {          // x = min wall (-x) and x = max wall (+x)
                int a = j * nx, b = (j + 1) * nx, c = j * nx + nx - 1, d = (j + 1) * nx + nx - 1;
                Tri(vt[a], vt[b], vb[b]); Tri(vt[a], vb[b], vb[a]);
                Tri(vt[c], vb[c], vb[d]); Tri(vt[c], vb[d], vt[d]);
            }
            return mesh;
        }

        // ---------------------------------------------------------------- mesh import

        /// <summary> vertical ray cast of a triangle mesh onto the grid nodes: highest and lowest z per node (NaN where the mesh does not cover the node) </summary>
        public static void Rasterise(DMesh3 mesh, GeoGrid like, out float[] zMax, out float[] zMin, out double coverage)
        {
            int n = like.Nx * like.Ny;
            zMax = new float[n]; zMin = new float[n];
            Array.Fill(zMax, float.NaN); Array.Fill(zMin, float.NaN);
            int hit = 0;
            foreach (int t in mesh.TriangleIndices()) {
                mesh.GetTriVertices(t, ref _a, ref _b, ref _c);
                double det = (_b.y - _c.y) * (_a.x - _c.x) + (_c.x - _b.x) * (_a.y - _c.y);
                if (Math.Abs(det) < 1e-12) continue;   // vertical triangle
                int i0 = Math.Max(0, (int)Math.Ceiling((Math.Min(_a.x, Math.Min(_b.x, _c.x)) - like.X0) / like.Cell - 1e-9));
                int i1 = Math.Min(like.Nx - 1, (int)Math.Floor((Math.Max(_a.x, Math.Max(_b.x, _c.x)) - like.X0) / like.Cell + 1e-9));
                int j0 = Math.Max(0, (int)Math.Ceiling((Math.Min(_a.y, Math.Min(_b.y, _c.y)) - like.Y0) / like.Cell - 1e-9));
                int j1 = Math.Min(like.Ny - 1, (int)Math.Floor((Math.Max(_a.y, Math.Max(_b.y, _c.y)) - like.Y0) / like.Cell + 1e-9));
                const double eps = -1e-7;
                for (int j = j0; j <= j1; ++j)
                    for (int i = i0; i <= i1; ++i) {
                        double px = like.X0 + i * like.Cell, py = like.Y0 + j * like.Cell;
                        double l1 = ((_b.y - _c.y) * (px - _c.x) + (_c.x - _b.x) * (py - _c.y)) / det;
                        double l2 = ((_c.y - _a.y) * (px - _c.x) + (_a.x - _c.x) * (py - _c.y)) / det;
                        double l3 = 1.0 - l1 - l2;
                        if (l1 < eps || l2 < eps || l3 < eps) continue;
                        float z = (float)(l1 * _a.z + l2 * _b.z + l3 * _c.z);
                        int k = j * like.Nx + i;
                        if (float.IsNaN(zMax[k])) { zMax[k] = z; zMin[k] = z; ++hit; }
                        else { if (z > zMax[k]) zMax[k] = z; if (z < zMin[k]) zMin[k] = z; }
                    }
            }
            coverage = n == 0 ? 0 : (double)hit / n;
        }
        [ThreadStatic] static Vector3d _a, _b, _c;

        /// <summary> fills NaN nodes with the mean of valid neighbours, repeatedly (nearest-value extension); false if no node is valid </summary>
        public static bool FillNoData(float[] z, int nx, int ny)
        {
            if (!z.Any(v => !float.IsNaN(v))) return false;
            while (true) {
                var fill = new List<(int k, float v)>();
                for (int j = 0; j < ny; ++j)
                    for (int i = 0; i < nx; ++i) {
                        int k = j * nx + i;
                        if (!float.IsNaN(z[k])) continue;
                        double s = 0; int c = 0;
                        if (i > 0 && !float.IsNaN(z[k - 1])) { s += z[k - 1]; ++c; }
                        if (i + 1 < nx && !float.IsNaN(z[k + 1])) { s += z[k + 1]; ++c; }
                        if (j > 0 && !float.IsNaN(z[k - nx])) { s += z[k - nx]; ++c; }
                        if (j + 1 < ny && !float.IsNaN(z[k + nx])) { s += z[k + nx]; ++c; }
                        if (c > 0) fill.Add((k, (float)(s / c)));
                    }
                if (fill.Count == 0) return true;
                foreach (var f in fill) z[f.k] = f.v;
            }
        }

        /// <summary>
        /// Reads a manifest <c>{"basis": "...", "cellSizeM": 50, "layers": [{"name": "...", "class": 3, "top": "a.obj", "base": "b.obj"} | {"name": "...", "class": 1, "solid": "c.obj"}]}</c>
        /// (mesh paths relative to the manifest; coordinates are the demo's local x east, y north, z NHN). A <c>top</c> surface without <c>base</c> goes down to the floor; a closed
        /// <c>solid</c> gives top = highest and base = lowest z per node (no overhangs). Faults are part of the surfaces (a throw is a step in the mesh). Grid window: x 0..width, y 0..height.
        /// Layers listed first win where they overlap. Returns null and fills <paramref name="error"/> on failure; <paramref name="report"/> lists coverage per mesh.
        /// </summary>
        public static GeologyModel FromManifest(string manifestPath, double widthM, double heightM, out string error, out List<string> report)
        {
            var rep = new List<string>(); report = rep; error = null;
            try {
                var root = System.Text.Json.Nodes.JsonNode.Parse(System.IO.File.ReadAllText(manifestPath));
                string dir = System.IO.Path.GetDirectoryName(System.IO.Path.GetFullPath(manifestPath));
                double cell = root["cellSizeM"] != null ? (double)root["cellSizeM"] : 50.0;
                if (!(cell >= 1.0 && cell <= 1000.0)) throw new InvalidOperationException("cellSizeM must be 1..1000");
                if (root["layers"] == null) throw new InvalidOperationException("manifest has no \"layers\" array");
                int nx = (int)Math.Ceiling(widthM / cell) + 1, ny = (int)Math.Ceiling(heightM / cell) + 1;
                var like = new GeoGrid(0, 0, cell, nx, ny);
                var model = new GeologyModel { Basis = (string)root["basis"] ?? "imported" };
                var cache = new Dictionary<string, (float[] max, float[] min)>();
                (float[] max, float[] min) Load(string rel)
                {
                    if (cache.TryGetValue(rel, out var r)) return r;
                    string full = System.IO.Path.GetFullPath(System.IO.Path.Combine(dir, rel));
                    if (System.IO.Path.GetRelativePath(dir, full).StartsWith("..", StringComparison.Ordinal) || System.IO.Path.IsPathRooted(System.IO.Path.GetRelativePath(dir, full))) throw new InvalidOperationException("mesh path outside the manifest folder: " + rel);
                    var mesh = StandardMeshReader.ReadMesh(full);
                    if (mesh == null || mesh.TriangleCount == 0) throw new InvalidOperationException("cannot read mesh " + rel);
                    Rasterise(mesh, like, out var zmax, out var zmin, out double cov);
                    rep.Add($"{rel}: {mesh.TriangleCount} triangles, covers {cov * 100:F1} % of the {nx}x{ny} grid nodes" + (cov < 1.0 ? " (rest filled from neighbours)" : ""));
                    if (cov < 0.05) throw new InvalidOperationException($"mesh {rel} covers only {cov * 100:F1} % of the window");
                    if (!FillNoData(zmax, nx, ny) || !FillNoData(zmin, nx, ny)) throw new InvalidOperationException("mesh " + rel + " does not cover the window");
                    return cache[rel] = (zmax, zmin);
                }
                foreach (var ln in root["layers"].AsArray()) {
                    if (ln["class"] == null) throw new InvalidOperationException("layer without \"class\"");
                    if (ln["solid"] == null && ln["top"] == null) throw new InvalidOperationException("layer needs \"top\" or \"solid\"");
                    var layer = new GeoLayer { Name = (string)ln["name"] ?? "layer", Cls = (int)ln["class"] };
                    if (layer.Cls < 0 || layer.Cls > 4) throw new InvalidOperationException("class must be 0..4 in layer " + layer.Name);
                    GeoGrid G(float[] z) => new GeoGrid(0, 0, cell, nx, ny) { Z = (float[])z.Clone() };
                    if (ln["solid"] != null) { var s = Load((string)ln["solid"]); layer.Top = G(s.max); layer.Base = G(s.min); }
                    else {
                        layer.Top = G(Load((string)ln["top"]).max);
                        if (ln["base"] != null) layer.Base = G(Load((string)ln["base"]).max);
                    }
                    if (layer.Base != null) {
                        int bad = 0;
                        for (int k = 0; k < layer.Base.Z.Length; ++k) if (layer.Base.Z[k] > layer.Top.Z[k]) { layer.Base.Z[k] = layer.Top.Z[k]; ++bad; }
                        if (bad > 0) rep.Add($"{layer.Name}: base above top at {bad} nodes, clamped to zero thickness");
                    }
                    model.Layers.Add(layer);
                }
                if (model.Layers.Count == 0) throw new InvalidOperationException("no layers");
                if (!model.Layers.Any(l => l.Cls == 3)) rep.Add("note: no coal layer (class 3): SeamZ is NaN and the mine plan sees no coal");
                return model;
            }
            catch (Exception e) { error = e.Message; return null; }
        }

        // ---------------------------------------------------------------- assumed model

        public sealed class AssumedOptions
        {
            public double CellM = 50.0;
            /// <summary> amplitude of a gentle sinusoidal fold of all horizons (0 = none); wavelength FoldWavelengthM, axis along x+y </summary>
            public double FoldAmplitudeM = 0.0, FoldWavelengthM = 2500.0;
            /// <summary> vertical throw of a second linear fault (downthrown to the south-east, 0 = none), 150 m wide ramp, strike along x-y </summary>
            public double SecondFaultThrowM = 0.0, SecondFaultOffsetM = 800.0;
        }

        /// <summary>
        /// The demo's ASSUMED geology as layers: the depth table of <see cref="DgmTileStore"/> below the tilted, faulted reference horizon, with the two coal layers named
        /// after the Garzweiler (upper) and Frimmersdorf (lower) seams and the clay parting (Zwischenmittel) between them; the Morken seam is split off and not workable
        /// (Clostermann 2024) and is not modelled. Optional fold and second fault. Not surveyed data; replace through <see cref="FromManifest"/>.
        /// </summary>
        public static GeologyModel BuildAssumed(DgmTileStore store, AssumedOptions o = null)
        {
            o ??= new AssumedOptions();
            double w = store.WidthMetres, h = store.HeightMetres, cx = w * 0.5, cy = h * 0.5;
            int nx = (int)Math.Ceiling(w / o.CellM) + 1, ny = (int)Math.Ceiling(h / o.CellM) + 1;
            var zref = new GeoGrid(0, 0, o.CellM, nx, ny);
            for (int j = 0; j < ny; ++j)
                for (int i = 0; i < nx; ++i) {
                    double x = i * o.CellM, y = j * o.CellM, z = store.LocalHorizonZRef(x, y);
                    if (o.FoldAmplitudeM != 0) z += o.FoldAmplitudeM * Math.Sin(2 * Math.PI * ((x - cx) + (y - cy)) * 0.7071 / o.FoldWavelengthM);
                    if (o.SecondFaultThrowM != 0) z -= o.SecondFaultThrowM * Math.Clamp(((x - cx) * 0.7 + (y - cy) * 0.7 + o.SecondFaultOffsetM) / 150.0, 0.0, 1.0);
                    zref.Z[j * nx + i] = (float)z;
                }
            GeoGrid At(double depth) { var g = new GeoGrid(0, 0, o.CellM, nx, ny); for (int k = 0; k < g.Z.Length; ++k) g.Z[k] = (float)(zref.Z[k] - depth); return g; }
            var m = new GeologyModel { Basis = DgmTileStore.SeamBasis };
            m.Notes.Add("ASSUMED geology: depth table below the tilted, faulted reference horizon; not surveyed data");
            m.Notes.Add("Morken seam not modelled (split off, not workable; Clostermann 2024)");
            var table = DgmTileStore.LayerTable;
            var grids = new List<GeoGrid> { At(table[0].d0) };
            for (int i = 0; i < table.Count; ++i) if (i + 1 < table.Count) grids.Add(At(table[i].d1));
            int bandNo = 0;
            for (int i = 0; i < table.Count; ++i) {
                var (d0, d1, cls) = table[i];
                string name = cls == 3 ? (d0 < DgmTileStore.PartingTopDepthM ? "Seam Garzweiler (assumed)" : "Seam Frimmersdorf (assumed)")
                            : d0 == DgmTileStore.PartingTopDepthM ? "Zwischenmittel (assumed)" : $"Overburden band {++bandNo} (assumed, class {cls})";
                m.Layers.Add(new GeoLayer { Name = name, Cls = cls, Top = grids[i], Base = i + 1 < table.Count ? grids[i + 1] : null });
            }
            return m;
        }

        /// <summary> writes the layers as OBJ surfaces (one per horizon) plus manifest.json into <paramref name="dir"/> and returns the manifest path; for the assumed model this is the file form of the same data </summary>
        public string ExportMeshes(string dir)
        {
            System.IO.Directory.CreateDirectory(dir);
            var files = new Dictionary<GeoGrid, string>();
            string File(GeoGrid g)
            {
                if (files.TryGetValue(g, out var f)) return f;
                f = $"horizon_{files.Count:D2}.obj";
                var res = StandardMeshWriter.WriteMesh(System.IO.Path.Combine(dir, f), g.ToMesh(), WriteOptions.Defaults);
                if (res.code != IOCode.Ok) throw new System.IO.IOException("cannot write " + f);
                return files[g] = f;
            }
            var arr = new System.Text.Json.Nodes.JsonArray();
            foreach (var l in Layers) {
                var n = new System.Text.Json.Nodes.JsonObject { ["name"] = l.Name, ["class"] = l.Cls, ["top"] = File(l.Top) };
                if (l.Base != null) n["base"] = File(l.Base);
                arr.Add(n);
            }
            var root = new System.Text.Json.Nodes.JsonObject { ["basis"] = Basis, ["cellSizeM"] = Layers[0].Top.Cell, ["layers"] = arr };
            string path = System.IO.Path.Combine(dir, "manifest.json");
            System.IO.File.WriteAllText(path, root.ToJsonString(new System.Text.Json.JsonSerializerOptions { WriteIndented = true }));
            return path;
        }
    }

    /// <summary>
    /// UV-parameterised 3D surface mesh extracted from an exact-Boolean cut chunk, generated via <see cref="UVAtlasGenerator"/>.
    /// </summary>
    public sealed class ExactCutAtlasMesh
    {
        public bool Ok;
        public UVAtlasStatus Status;
        public int ChartCount;
        public double Coverage;
        public Vector3[] Positions = Array.Empty<Vector3>();
        public Vector3[] Normals = Array.Empty<Vector3>();
        public Vector2[] UVs = Array.Empty<Vector2>();
        public uint[] Indices = Array.Empty<uint>();
    }

    /// <summary>
    /// Extracts exposed 3D cut faces from <see cref="ExactDigWorld"/> chunks, parameterises them with
    /// <see cref="UVAtlasGenerator"/>, and synthesises a deterministic rock/bucket-wheel detail texture.
    /// </summary>
    public static class ExactCutAtlasBuilder
    {
        /// <summary>
        /// Extracts the exposed cut-surface triangles of an exact-dig chunk solid, excluding the 4 vertical
        /// chunk seam walls and the flat bottom plane at <paramref name="zMin"/>.
        /// When <paramref name="store"/> is provided, only triangles touching fresh excavated cells are kept.
        /// </summary>
        public static DMesh3 ExtractExposedCutSurface(
            DMesh3 chunkSolid, int x0, int x1, int y0, int y1, double zMin, DgmTileStore store = null)
        {
            var surface = new DMesh3();
            if (chunkSolid == null || chunkSolid.TriangleCount == 0) return surface;

            const double wallEps = 1e-4;
            const double botEps = 1e-3;
            double wx0 = x0 + 0.5, wx1 = x1 + 0.5, wy0 = y0 + 0.5, wy1 = y1 + 0.5;
            var vmap = new Dictionary<int, int>();

            bool IsFreshCutCell(double wx, double wy)
            {
                if (store == null || store.Tiles == null) return true;
                int ix = Math.Clamp((int)Math.Floor(wx), 0, store.TilesX * DgmTileStore.TileSize - 1);
                int iy = Math.Clamp((int)Math.Floor(wy), 0, store.TilesY * DgmTileStore.TileSize - 1);
                ushort raw = store.RawCell(ix, iy);
                if ((raw & 1u) == 0u) return false;
                if (store.Original == null) return true;
                ushort origRaw = store.Original.RawCell(ix, iy);
                double dz = ((raw >> 1) - (origRaw >> 1)) / 32767.0 * (store.ZMax - store.ZMin);
                return dz < -0.05;
            }

            foreach (int tid in chunkSolid.TriangleIndices()) {
                Index3i t = chunkSolid.GetTriangle(tid);
                Vector3d a = chunkSolid.GetVertex(t.a);
                Vector3d b = chunkSolid.GetVertex(t.b);
                Vector3d c = chunkSolid.GetVertex(t.c);

                // Exclude flat bottom and 4 vertical chunk seam walls (sample centres lie at x0+0.5 .. x1+0.5, y0+0.5 .. y1+0.5)
                if (a.z <= zMin + botEps && b.z <= zMin + botEps && c.z <= zMin + botEps) continue;
                if (Math.Abs(a.x - wx0) <= wallEps && Math.Abs(b.x - wx0) <= wallEps && Math.Abs(c.x - wx0) <= wallEps) continue;
                if (Math.Abs(a.x - wx1) <= wallEps && Math.Abs(b.x - wx1) <= wallEps && Math.Abs(c.x - wx1) <= wallEps) continue;
                if (Math.Abs(a.y - wy0) <= wallEps && Math.Abs(b.y - wy0) <= wallEps && Math.Abs(c.y - wy0) <= wallEps) continue;
                if (Math.Abs(a.y - wy1) <= wallEps && Math.Abs(b.y - wy1) <= wallEps && Math.Abs(c.y - wy1) <= wallEps) continue;

                Vector3d cross = (b - a).Cross(c - a);
                if (cross.LengthSquared < 1e-10) continue;

                if (store != null) {
                    double mx = (a.x + b.x + c.x) / 3.0;
                    double my = (a.y + b.y + c.y) / 3.0;
                    if (!IsFreshCutCell(mx, my)
                        && !IsFreshCutCell(a.x, a.y)
                        && !IsFreshCutCell(b.x, b.y)
                        && !IsFreshCutCell(c.x, c.y))
                        continue;
                }

                int MapVertex(int srcId, Vector3d p)
                {
                    if (!vmap.TryGetValue(srcId, out int dstId)) {
                        dstId = surface.AppendVertex(p);
                        vmap[srcId] = dstId;
                    }
                    return dstId;
                }

                int va = MapVertex(t.a, a);
                int vb = MapVertex(t.b, b);
                int vc = MapVertex(t.c, c);
                if (va != vb && vb != vc && vc != va)
                    surface.AppendTriangle(va, vb, vc);
            }
            return surface;
        }

        /// <summary>
        /// Builds a packed, overlap-free UV atlas for an extracted cut surface using <see cref="UVAtlasGenerator"/>.
        /// </summary>
        public static ExactCutAtlasMesh BuildAtlas(DMesh3 surfaceMesh)
        {
            var result = new ExactCutAtlasMesh();
            if (surfaceMesh == null || surfaceMesh.TriangleCount == 0) {
                result.Status = UVAtlasStatus.InvalidMesh;
                return result;
            }

            // Centre the input mesh around its vertex bounding-box centre before parameterisation so UVAtlasGenerator
            // sees identical local coordinates regardless of world/UTM offset (translation invariance + numerical stability).
            AxisAlignedBox3d bounds = AxisAlignedBox3d.Empty;
            foreach (int vid in surfaceMesh.VertexIndices()) {
                Vector3d v = surfaceMesh.GetVertex(vid);
                if (!double.IsFinite(v.x) || !double.IsFinite(v.y) || !double.IsFinite(v.z)) {
                    result.Status = UVAtlasStatus.InvalidMesh;
                    return result;
                }
                bounds.Contain(v);
            }
            Vector3d origin = bounds.Center;
            var centered = new DMesh3(surfaceMesh);
            foreach (int vid in centered.VertexIndices())
                centered.SetVertex(vid, centered.GetVertex(vid) - origin);

            var gen = new UVAtlasGenerator(centered) {
                Method = UVAtlasGenerator.Methods.Charts,
                MaxAreaDistortion = 0.25,
                MaxConformalDistortion = 1.2,
                MaxNormalAngle = 50.0,
                MaxCharts = 32,
                Padding = 0.01,
                Pack = true
            };
            gen.Compute();

            result.Status = gen.Status;
            result.ChartCount = gen.ChartCount;
            result.Coverage = gen.Coverage;
            if (gen.AtlasMesh == null || gen.UV == null
                || gen.Status == UVAtlasStatus.Failed
                || gen.Status == UVAtlasStatus.InvalidMesh
                || gen.Status == UVAtlasStatus.InvalidInput)
                return result;

            DMesh3 atlas = gen.AtlasMesh;
            int maxV = atlas.MaxVertexID;
            var remap = new int[maxV];
            Array.Fill(remap, -1);

            var posList = new List<Vector3>(atlas.VertexCount);
            var nrmAccum = new List<Vector3d>(atlas.VertexCount);
            var uvList = new List<Vector2>(atlas.VertexCount);

            foreach (int vid in atlas.VertexIndices()) {
                Vector3d p = atlas.GetVertex(vid) + origin;
                Vector2d uv = vid < gen.UV.Length ? gen.UV[vid] : Vector2d.Zero;
                if (!double.IsFinite(p.x) || !double.IsFinite(p.y) || !double.IsFinite(p.z)
                    || !double.IsFinite(uv.x) || !double.IsFinite(uv.y))
                    return result;
                remap[vid] = posList.Count;
                posList.Add(new Vector3((float)p.x, (float)p.y, (float)p.z));
                nrmAccum.Add(Vector3d.Zero);
                uvList.Add(new Vector2((float)Math.Clamp(uv.x, 0.0, 1.0), (float)Math.Clamp(uv.y, 0.0, 1.0)));
            }

            var idxList = new List<uint>(atlas.TriangleCount * 3);
            foreach (int tid in atlas.TriangleIndices()) {
                Index3i t = atlas.GetTriangle(tid);
                int ia = remap[t.a], ib = remap[t.b], ic = remap[t.c];
                if (ia < 0 || ib < 0 || ic < 0) continue;
                Vector3d pa = atlas.GetVertex(t.a);
                Vector3d pb = atlas.GetVertex(t.b);
                Vector3d pc = atlas.GetVertex(t.c);
                Vector3d fn = (pb - pa).Cross(pc - pa);
                if (fn.LengthSquared < 1e-14) continue;
                nrmAccum[ia] += fn;
                nrmAccum[ib] += fn;
                nrmAccum[ic] += fn;
                idxList.Add((uint)ia);
                idxList.Add((uint)ib);
                idxList.Add((uint)ic);
            }

            if (idxList.Count == 0) return result;

            var normals = new Vector3[posList.Count];
            for (int i = 0; i < posList.Count; ++i) {
                Vector3d n = nrmAccum[i];
                double len = n.Length;
                normals[i] = len > 1e-12
                    ? new Vector3((float)(n.x / len), (float)(n.y / len), (float)(n.z / len))
                    : Vector3.UnitZ;
            }

            result.Ok = true;
            result.Positions = posList.ToArray();
            result.Normals = normals;
            result.UVs = uvList.ToArray();
            result.Indices = idxList.ToArray();
            return result;
        }

        /// <summary>
        /// Generates a deterministic procedural RGBA8 rock-grain and curved bucket-wheel striation detail map.
        /// RGB stores neutral albedo modulation centred around 224/255; alpha stores subtle micro-roughness/cavity.
        /// </summary>
        public static byte[] GenerateCutFaceTextureRgba(int size = 512)
        {
            if (size < 16 || size > 2048) throw new ArgumentOutOfRangeException(nameof(size));
            var pixels = new byte[size * size * 4];

            static double Hash(int x, int y)
            {
                uint h = (uint)(x * 374761393 + y * 668265263);
                h = (h ^ (h >> 13)) * 1274126177u;
                return ((h ^ (h >> 16)) & 0xFFFFu) / 65535.0;
            }

            static double SmoothNoise(double x, double y, int period)
            {
                double fx = Math.Floor(x), fy = Math.Floor(y);
                int ix = ((int)fx % period + period) % period;
                int iy = ((int)fy % period + period) % period;
                int ix1 = (ix + 1) % period;
                int iy1 = (iy + 1) % period;
                double tx = x - fx, ty = y - fy;
                tx = tx * tx * (3.0 - 2.0 * tx);
                ty = ty * ty * (3.0 - 2.0 * ty);
                double a = Hash(ix, iy), b = Hash(ix1, iy);
                double c = Hash(ix, iy1), d = Hash(ix1, iy1);
                return (a + (b - a) * tx) + ((c + (d - c) * tx) - (a + (b - a) * tx)) * ty;
            }

            for (int y = 0; y < size; ++y) {
                double v = (double)y / size;
                for (int x = 0; x < size; ++x) {
                    double u = (double)x / size;
                    double n1 = SmoothNoise(u * 16.0, v * 16.0, 16);
                    double n2 = SmoothNoise(u * 48.0, v * 48.0, 48);
                    double n3 = SmoothNoise(u * 96.0, v * 96.0, 96);
                    double grain = 0.50 * n1 + 0.32 * n2 + 0.18 * n3;

                    // Subtle horizontal mineral bedding + gently curved bucket-wheel tooth rib grooves
                    double bedding = Math.Sin(2.0 * Math.PI * (v * 18.0 + (n1 - 0.5) * 0.45));
                    double wheelGroove = Math.Sin(2.0 * Math.PI * (v * 34.0 + Math.Sin(2.0 * Math.PI * u * 2.0) * 0.65));
                    double mod = 0.88 + 0.16 * (grain - 0.5) + 0.055 * bedding + 0.045 * wheelGroove;

                    double r = Math.Clamp(mod * 1.01, 0.62, 1.12);
                    double g = Math.Clamp(mod * 0.99, 0.60, 1.10);
                    double b = Math.Clamp(mod * 0.96, 0.58, 1.08);
                    double cav = Math.Clamp(0.5 + 0.35 * wheelGroove + 0.25 * (grain - 0.5), 0.0, 1.0);

                    int o = (y * size + x) * 4;
                    pixels[o + 0] = (byte)Math.Clamp((int)Math.Round(r * 226.0), 0, 255);
                    pixels[o + 1] = (byte)Math.Clamp((int)Math.Round(g * 226.0), 0, 255);
                    pixels[o + 2] = (byte)Math.Clamp((int)Math.Round(b * 226.0), 0, 255);
                    pixels[o + 3] = (byte)Math.Clamp((int)Math.Round(cav * 255.0), 0, 255);
                }
            }
            return pixels;
        }
    }

    /// <summary> Immutable flat vertex/index buffer batch of merged UV-atlas exact-cut chunks ready for a single GPU draw call. </summary>
    public sealed class CutAtlasBatch
    {
        public readonly Vector3[] Positions;
        public readonly Vector3[] Normals;
        public readonly Vector2[] UVs;
        public readonly uint[] Indices;

        public CutAtlasBatch(Vector3[] positions, Vector3[] normals, Vector2[] uvs, uint[] indices)
        {
            Positions = positions;
            Normals = normals;
            UVs = uvs;
            Indices = indices;
        }
    }

    /// <summary> Immutable batched GPU-ready snapshot of all built UV-atlas exact-cut chunks, published via volatile swap. </summary>
    public sealed class BatchedCutAtlasSnapshot
    {
        public static readonly BatchedCutAtlasSnapshot Empty = new BatchedCutAtlasSnapshot(0, 0, 0, 0, 0, Array.Empty<CutAtlasBatch>());

        public readonly long Epoch;
        public readonly long Version;
        public readonly int ChunkCount;
        public readonly int ChartCount;
        public readonly int TriangleCount;
        public readonly CutAtlasBatch[] Batches;

        public BatchedCutAtlasSnapshot(long epoch, long version, int chunkCount, int chartCount, int triangleCount, CutAtlasBatch[] batches)
        {
            Epoch = epoch;
            Version = version;
            ChunkCount = chunkCount;
            ChartCount = chartCount;
            TriangleCount = triangleCount;
            Batches = batches ?? Array.Empty<CutAtlasBatch>();
        }
    }

    /// <summary>
    /// Low-priority background worker that runs <see cref="ExactCutAtlasBuilder.BuildAtlas"/> on private
    /// extracted cut-surface meshes submitted by the simulation worker, coalesces repeated edits to the same
    /// chunk, and publishes immutable merged <see cref="BatchedCutAtlasSnapshot"/> batches for the render thread.
    /// Neither the render thread nor the simulation worker ever blocks waiting for UV-atlas generation.
    /// </summary>
    public sealed class CutAtlasWorker : IDisposable
    {
        public const int DefaultMaxVerticesPerBatch = 120_000;
        public const int MaxRetriesPerChunk = 1;

        readonly struct PendingSurface
        {
            public readonly ulong Hash;
            public readonly DMesh3 Surface;
            public readonly int RetriesRemaining;
            public PendingSurface(ulong hash, DMesh3 surface, int retriesRemaining = MaxRetriesPerChunk)
            {
                Hash = hash;
                Surface = surface;
                RetriesRemaining = retriesRemaining;
            }
        }

        readonly object _queueLock = new object();
        readonly object _snapshotLock = new object();
        readonly Dictionary<(int Cx, int Cy), PendingSurface> _pending = new Dictionary<(int, int), PendingSurface>();
        readonly Queue<(int Cx, int Cy)> _pendingOrder = new Queue<(int, int)>();
        readonly HashSet<(int Cx, int Cy)> _pendingRemovals = new HashSet<(int, int)>();
        readonly ManualResetEventSlim _wakeEvent = new ManualResetEventSlim(false);
        readonly Thread _thread;

        // Owned exclusively by the worker thread (or test thread when startThread == false)
        readonly Dictionary<(int Cx, int Cy), ExactCutAtlasMesh> _built = new Dictionary<(int, int), ExactCutAtlasMesh>();
        readonly int _maxVerticesPerBatch;
        readonly int _maxChunksPerPublish;
        readonly Func<DMesh3, ExactCutAtlasMesh> _buildAtlas;

        long _epoch = 1;
        long _version;
        long _workerEpoch = 1;
        long _failedChunkCount;
        volatile bool _disposed;
        BatchedCutAtlasSnapshot _latestSnapshot = BatchedCutAtlasSnapshot.Empty;

        public BatchedCutAtlasSnapshot LatestSnapshot => Volatile.Read(ref _latestSnapshot);
        public long Epoch => Interlocked.Read(ref _epoch);
        public long FailedChunkCount => Interlocked.Read(ref _failedChunkCount);
        public int PendingCount { get { lock (_queueLock) return _pending.Count; } }

        public CutAtlasWorker(
            bool startThread = true,
            int maxVerticesPerBatch = DefaultMaxVerticesPerBatch,
            int maxChunksPerPublish = 8,
            Func<DMesh3, ExactCutAtlasMesh> buildAtlas = null)
        {
            if (maxVerticesPerBatch < 3) throw new ArgumentOutOfRangeException(nameof(maxVerticesPerBatch));
            if (maxChunksPerPublish < 1) throw new ArgumentOutOfRangeException(nameof(maxChunksPerPublish));
            _maxVerticesPerBatch = maxVerticesPerBatch;
            _maxChunksPerPublish = maxChunksPerPublish;
            _buildAtlas = buildAtlas ?? ExactCutAtlasBuilder.BuildAtlas;

            if (startThread) {
                _thread = new Thread(RunLoop) {
                    IsBackground = true,
                    Name = "LigniteCutAtlasWorker",
                    Priority = ThreadPriority.Lowest
                };
                _thread.Start();
            }
        }

        /// <summary>
        /// Invalidates all queued and built chunks (e.g. on loading a new terrain) and publishes an empty snapshot
        /// under a new epoch so in-flight background work from the previous terrain is discarded.
        /// </summary>
        public long Reset()
        {
            long newEpoch;
            lock (_snapshotLock) {
                newEpoch = Interlocked.Increment(ref _epoch);
                long ver = Interlocked.Increment(ref _version);
                Volatile.Write(ref _latestSnapshot, new BatchedCutAtlasSnapshot(newEpoch, ver, 0, 0, 0, Array.Empty<CutAtlasBatch>()));
            }
            lock (_queueLock) {
                _pending.Clear();
                _pendingOrder.Clear();
                _pendingRemovals.Clear();
                if (!_disposed) _wakeEvent.Set();
            }
            return newEpoch;
        }

        /// <summary>
        /// Non-blocking submission of private exposed cut surfaces (coalesced per chunk key) and removed chunk keys.
        /// Submissions from a stale epoch are ignored.
        /// </summary>
        public void SubmitChunkDelta(
            long epoch,
            IReadOnlyList<(int Cx, int Cy, ulong Hash, DMesh3 Surface)> changed,
            IReadOnlyList<(int Cx, int Cy)> removed)
        {
            if (_disposed || epoch != Interlocked.Read(ref _epoch)) return;
            lock (_queueLock) {
                if (_disposed || epoch != Interlocked.Read(ref _epoch)) return;
                bool any = false;
                if (removed != null) {
                    for (int i = 0; i < removed.Count; ++i) {
                        var k = removed[i];
                        _pending.Remove(k);
                        _pendingRemovals.Add(k);
                        any = true;
                    }
                }
                if (changed != null) {
                    for (int i = 0; i < changed.Count; ++i) {
                        var item = changed[i];
                        var k = (item.Cx, item.Cy);
                        _pendingRemovals.Remove(k);
                        if (!_pending.ContainsKey(k))
                            _pendingOrder.Enqueue(k);
                        _pending[k] = new PendingSurface(item.Hash, item.Surface);
                        any = true;
                    }
                }
                if (any && !_disposed) _wakeEvent.Set();
            }
        }

        /// <summary>
        /// Deterministically merges a dictionary of built chunk atlases into immutable GPU draw batches sorted by (Cy, Cx).
        /// </summary>
        public static BatchedCutAtlasSnapshot BuildBatchedSnapshot(
            long epoch, long version, IReadOnlyDictionary<(int Cx, int Cy), ExactCutAtlasMesh> chunks,
            int maxVerticesPerBatch = DefaultMaxVerticesPerBatch)
        {
            if (maxVerticesPerBatch < 3) throw new ArgumentOutOfRangeException(nameof(maxVerticesPerBatch));
            if (chunks == null || chunks.Count == 0)
                return new BatchedCutAtlasSnapshot(epoch, version, 0, 0, 0, Array.Empty<CutAtlasBatch>());

            var keys = new List<(int Cx, int Cy)>(chunks.Count);
            foreach (var kv in chunks) {
                var m = kv.Value;
                if (m != null && m.Ok && m.Positions != null && m.Normals != null && m.UVs != null && m.Indices != null
                    && m.Positions.Length > 0 && m.Normals.Length == m.Positions.Length && m.UVs.Length == m.Positions.Length
                    && m.Indices.Length > 0)
                    keys.Add(kv.Key);
            }
            if (keys.Count == 0)
                return new BatchedCutAtlasSnapshot(epoch, version, 0, 0, 0, Array.Empty<CutAtlasBatch>());

            keys.Sort((a, b) => a.Cy != b.Cy ? a.Cy.CompareTo(b.Cy) : a.Cx.CompareTo(b.Cx));

            var batches = new List<CutAtlasBatch>();
            var pos = new List<Vector3>();
            var nrm = new List<Vector3>();
            var uvs = new List<Vector2>();
            var idx = new List<uint>();

            int totalChunks = 0, totalCharts = 0, totalTris = 0;

            void Flush()
            {
                if (idx.Count == 0) return;
                batches.Add(new CutAtlasBatch(pos.ToArray(), nrm.ToArray(), uvs.ToArray(), idx.ToArray()));
                pos.Clear(); nrm.Clear(); uvs.Clear(); idx.Clear();
            }

            foreach (var k in keys) {
                var m = chunks[k];
                int vc = m.Positions.Length;
                if (vc == 0 || m.Indices.Length == 0) continue;
                if (pos.Count > 0 && (long)pos.Count + vc > maxVerticesPerBatch)
                    Flush();

                uint baseV = (uint)pos.Count;
                pos.AddRange(m.Positions);
                nrm.AddRange(m.Normals);
                uvs.AddRange(m.UVs);
                for (int i = 0; i < m.Indices.Length; ++i)
                    idx.Add(baseV + m.Indices[i]);

                ++totalChunks;
                totalCharts += m.ChartCount;
                totalTris += m.Indices.Length / 3;
            }
            Flush();

            return new BatchedCutAtlasSnapshot(epoch, version, totalChunks, totalCharts, totalTris, batches.ToArray());
        }

        /// <summary> Processes one coalesced batch of queued chunks synchronously (for deterministic unit tests). </summary>
        public bool DrainOnceForTest() => ProcessOneBatch();

        bool ProcessOneBatch()
        {
            long epoch = Interlocked.Read(ref _epoch);
            if (_workerEpoch != epoch) {
                _built.Clear();
                _workerEpoch = epoch;
            }

            var work = new List<((int Cx, int Cy) Key, PendingSurface Item)>(_maxChunksPerPublish);
            List<(int Cx, int Cy)> removals = null;

            lock (_queueLock) {
                if (epoch != Interlocked.Read(ref _epoch)) return true;
                if (_pendingRemovals.Count > 0) {
                    removals = new List<(int, int)>(_pendingRemovals);
                    _pendingRemovals.Clear();
                }
                while (work.Count < _maxChunksPerPublish && _pendingOrder.Count > 0) {
                    var k = _pendingOrder.Dequeue();
                    if (_pending.TryGetValue(k, out var item)) {
                        _pending.Remove(k);
                        work.Add((k, item));
                    }
                }
            }

            if (work.Count == 0 && removals == null) return false;

            bool changed = false;
            if (removals != null) {
                foreach (var k in removals)
                    if (_built.Remove(k)) changed = true;
            }

            foreach (var (key, item) in work) {
                if (_disposed || epoch != Interlocked.Read(ref _epoch)) {
                    _built.Clear();
                    return true;
                }
                if (item.Surface == null || item.Surface.TriangleCount == 0) {
                    if (_built.Remove(key)) changed = true;
                    continue;
                }
                ExactCutAtlasMesh atlas;
                try {
                    atlas = _buildAtlas(item.Surface);
                } catch (Exception ex) {
                    Interlocked.Increment(ref _failedChunkCount);
                    System.Diagnostics.Trace.WriteLine($"LigniteDesktop CutAtlasWorker chunk ({key.Cx},{key.Cy}) build error: {ex}");
                    if (item.RetriesRemaining > 0 && !_disposed && epoch == Interlocked.Read(ref _epoch)) {
                        lock (_queueLock) {
                            if (!_disposed && epoch == Interlocked.Read(ref _epoch)
                                && !_pending.ContainsKey(key) && !_pendingRemovals.Contains(key)) {
                                _pendingOrder.Enqueue(key);
                                _pending[key] = new PendingSurface(item.Hash, item.Surface, item.RetriesRemaining - 1);
                                _wakeEvent.Set();
                            }
                        }
                    } else if (_built.Remove(key)) {
                        // Retries exhausted: evict any stale geometry from an older hash rather than leaving it on screen.
                        changed = true;
                    }
                    continue;
                }
                if (_disposed || epoch != Interlocked.Read(ref _epoch)) {
                    _built.Clear();
                    return true;
                }
                if (atlas != null && atlas.Ok && atlas.Indices != null && atlas.Indices.Length > 0) {
                    _built[key] = atlas;
                    changed = true;
                } else {
                    if (atlas == null || !atlas.Ok) Interlocked.Increment(ref _failedChunkCount);
                    if (_built.Remove(key)) changed = true;
                }
            }

            if (changed && !_disposed && epoch == Interlocked.Read(ref _epoch)) {
                var snap = BuildBatchedSnapshot(epoch, 0, _built, _maxVerticesPerBatch);
                lock (_snapshotLock) {
                    if (!_disposed && epoch == Interlocked.Read(ref _epoch)) {
                        long ver = Interlocked.Increment(ref _version);
                        Volatile.Write(ref _latestSnapshot, new BatchedCutAtlasSnapshot(
                            snap.Epoch, ver, snap.ChunkCount, snap.ChartCount, snap.TriangleCount, snap.Batches));
                    }
                }
            }
            return true;
        }

        void RunLoop()
        {
            while (!_disposed) {
                bool didWork = false;
                try {
                    didWork = ProcessOneBatch();
                } catch (Exception ex) {
                    System.Diagnostics.Trace.WriteLine("LigniteDesktop CutAtlasWorker error: " + ex);
                }
                if (!didWork && !_disposed) {
                    try {
                        _wakeEvent.Wait(40);
                        _wakeEvent.Reset();
                    } catch (ObjectDisposedException) {
                        return;
                    }
                }
            }
        }

        public void Dispose()
        {
            lock (_queueLock) {
                if (_disposed) return;
                _disposed = true;
                _wakeEvent.Set();
            }
            if (_thread != null && _thread.IsAlive && Environment.CurrentManagedThreadId != _thread.ManagedThreadId)
                _thread.Join(2000);
            lock (_queueLock) {
                _wakeEvent.Dispose();
            }
        }
    }
}
