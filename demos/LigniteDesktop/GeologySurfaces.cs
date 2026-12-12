using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Linq;
using System.Numerics;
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
    /// (de.wikipedia.org/wiki/Tagebau_Hambach). The seam roof at 380 m, the 4 m parting and the sub-layer sequence are assumptions of this demo. The surfaces follow the regional dip and the Erftsprung-style throw of
    /// <see cref="DgmTileStore.LocalHorizonZRef"/>, so the throw of the fault shows as a step.
    /// </summary>
    public static class GeologySurfaces
    {
        public static readonly GeoSurfaceDef[] Defs = {
            new GeoSurfaceDef { Name = "Base of the Quaternary (overburden cover)", DepthM = 12.0,  Color = new Vector3(0.55f, 0.75f, 0.30f), Basis = "published: Quaternary 10-12 m" },
            new GeoSurfaceDef { Name = "Seam roof (main seam top)",          DepthM = 380.0, Color = new Vector3(0.95f, 0.70f, 0.10f), Basis = "assumed (published: Tertiary sands about 300 m, pit 411 m deep)" },
            new GeoSurfaceDef { Name = "Parting top",                 DepthM = 405.0, Color = new Vector3(0.25f, 0.75f, 0.85f), Basis = "assumed" },
            new GeoSurfaceDef { Name = "Parting bottom",                DepthM = 409.0, Color = new Vector3(0.25f, 0.75f, 0.85f), Basis = "assumed" },
            new GeoSurfaceDef { Name = "Seam base (main seam bottom)",        DepthM = 445.0, Color = new Vector3(0.80f, 0.30f, 0.20f), Basis = "assumed (published: seam about 60-70 m thick, 65 m here)" },
        };

        static Vector3 ClassColor(int cls) => cls switch {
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
            int bands = DgmTileStore.LayerTable.Count;
            for (int i = 0; i <= n; ++i) {
                float t = (float)i / n;
                double x = Wc(a.X + (b.X - a.X) * t, store.WidthMetres), y = Wc(a.Y + (b.Y - a.Y) * t, store.HeightMetres);
                double zref = store.LocalHorizonZRef(x, y), zt = store.SampleHeight(x, y);
                // every column holds every layer (a band the terrain has cut away has zero height), so band k always lies next to band k
                foreach (var l in DgmTileStore.LayerTable) {
                    double zTopL = Math.Min(zref - l.d0, zt);
                    double zBotL = Math.Min(zTopL, zref - Math.Min(l.d1, maxDepthM));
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
                        pos.Add(new Vector3((float)x, (float)y, (float)(store.LocalHorizonZRef(x, y) - d.DepthM)));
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
        /// </summary>
        public static SubsurfaceMesh BuildQualitySection(
            DgmTileStore store, Vector2 a, Vector2 b, SeamTetBlockModel qualityModel,
            QualityOverlayField field, double stepM = 10.0, double maxDepthM = 480.0)
        {
            if (qualityModel == null || field == QualityOverlayField.Lithology)
                return BuildSection(store, a, b, stepM, maxDepthM);

            var mesh = new SubsurfaceMesh();
            if (store == null || store.Tiles == null) return mesh;
            double len = Vector2.Distance(a, b);
            int n = Math.Max(1, (int)Math.Ceiling(len / Math.Max(1.0, stepM)));
            var pos = new List<Vector3>(); var col = new List<Vector3>(); var idx = new List<uint>();
            double Wc(double v, double max) => Math.Clamp(v, 0.0, max - 1e-3);
            int bands = DgmTileStore.LayerTable.Count;
            for (int i = 0; i <= n; ++i) {
                float t = (float)i / n;
                double x = Wc(a.X + (b.X - a.X) * t, store.WidthMetres), y = Wc(a.Y + (b.Y - a.Y) * t, store.HeightMetres);
                double zref = store.LocalHorizonZRef(x, y), zt = store.SampleHeight(x, y);
                foreach (var l in DgmTileStore.LayerTable) {
                    double zTopL = Math.Min(zref - l.d0, zt);
                    double zBotL = Math.Min(zTopL, zref - Math.Min(l.d1, maxDepthM));
                    Vector3 cTop = ClassColor(l.cls), cBot = cTop;
                    if (l.cls == 3 && zTopL > zBotL + 1e-3) {
                        var (calTop, ashTop, sulTop, clsTop) = qualityModel.EvaluateAt(new Vector3d(x, y, zTopL));
                        var (calBot, ashBot, sulBot, clsBot) = qualityModel.EvaluateAt(new Vector3d(x, y, zBotL));
                        cTop = SeamBlockModelBuilder.QualityColor(field, calTop, ashTop, sulTop, clsTop);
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
            return mesh;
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

    public sealed class BoreholeSample
    {
        public string Name { get; set; } = "";
        public double X { get; set; }
        public double Y { get; set; }
        public double Z { get; set; }
        public double CalorificMJPerKg { get; set; }
        public double AshPercent { get; set; }
        public double SulphurPercent { get; set; }
        public CoalQualityClass Class { get; set; }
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
        public int Seed { get; set; }
        public double DensityTPerM3 { get; set; } = 1.3;
        public List<BoreholeSample> Boreholes { get; } = new List<BoreholeSample>();
        public List<TetMesh3> WholeMeshes { get; } = new List<TetMesh3>();
        public List<TetMesh3> RemainingMeshes { get; } = new List<TetMesh3>();
        public List<TetQualityRecord> WholeRecords { get; } = new List<TetQualityRecord>();
        public List<TetQualityRecord> RemainingRecords { get; } = new List<TetQualityRecord>();
        public List<QualityClassSummary> ByClass { get; } = new List<QualityClassSummary>();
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

        public (double Calorific, double Ash, double Sulphur, CoalQualityClass Class) EvaluateAt(Vector3d p, double power = 3.5)
            => SeamBlockModelBuilder.InterpolateIdw(Boreholes, p, power);
    }

    /// <summary>
    /// Builds constrained tetrahedral block models of the lignite seam and subtracts the active pit void with <see cref="ExactMeshBoolean"/>
    /// to quantify in-ground coal tonnes by quality class.
    /// </summary>
    public static class SeamBlockModelBuilder
    {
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
                    SulphurPercent = sul,
                    Class = Classify(cal, ash, sul)
                });
            }
            return list;
        }

        public static (double Calorific, double Ash, double Sulphur, CoalQualityClass Class) InterpolateIdw(
            IReadOnlyList<BoreholeSample> samples, Vector3d p, double power = 3.5)
        {
            if (samples == null || samples.Count == 0)
                return (9.5, 12.0, 0.6, CoalQualityClass.Standard);

            double wSum = 0.0, cSum = 0.0, aSum = 0.0, sSum = 0.0;
            foreach (var b in samples) {
                double ddx = p.x - b.X, ddy = p.y - b.Y, ddz = (p.z - b.Z) * 2.5;
                double d2 = ddx * ddx + ddy * ddy + ddz * ddz;
                if (d2 < 1e-8) return (b.CalorificMJPerKg, b.AshPercent, b.SulphurPercent, Classify(b.CalorificMJPerKg, b.AshPercent, b.SulphurPercent));
                double w = 1.0 / Math.Pow(d2, 0.5 * power);
                wSum += w;
                cSum += w * b.CalorificMJPerKg;
                aSum += w * b.AshPercent;
                sSum += w * b.SulphurPercent;
            }
            double cal = cSum / wSum, ash = aSum / wSum, sul = sSum / wSum;
            return (cal, ash, sul, Classify(cal, ash, sul));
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

        static DMesh3 SubtractPit(DMesh3 seamSolid, DMesh3 pitSolid, List<string> diagnostics, string tag, out bool clean, out double elapsedMs)
        {
            clean = true;
            var sw = Stopwatch.StartNew();
            var op = new ExactMeshBoolean(seamSolid, pitSolid, ExactMeshBoolean.Operations.Difference) { SafeRounding = true };
            bool ok = op.Compute();
            sw.Stop();
            elapsedMs = sw.Elapsed.TotalMilliseconds;
            clean = op.RoundingClean;

            if (!ok) {
                diagnostics.Add($"{tag} ExactMeshBoolean failed ({op.Status}: {op.Error}) on {seamSolid.TriangleCount}+{pitSolid.TriangleCount} tris in {elapsedMs:F0} ms.");
                return new DMesh3(seamSolid);
            }
            if (!op.RoundingClean)
                diagnostics.Add($"{tag} ExactMeshBoolean SafeRounding not clean on {seamSolid.TriangleCount}+{pitSolid.TriangleCount} -> {op.Result?.TriangleCount ?? 0} tris ({elapsedMs:F0} ms).");
            if (elapsedMs > 1500.0)
                diagnostics.Add($"{tag} ExactMeshBoolean slow: {elapsedMs:F0} ms on {seamSolid.TriangleCount}+{pitSolid.TriangleCount} tris -> {op.Result?.TriangleCount ?? 0} tris.");
            return op.Result ?? new DMesh3();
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
            List<string> diagnostics, string tag, out double elapsedMs)
        {
            elapsedMs = 0.0;
            if (solid == null || solid.TriangleCount == 0) return null;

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

            if (!ok || tetGen.Result == null || tetGen.Result.Tets.Count == 0) {
                diagnostics.Add($"{tag} MeshTetrahedralization failed ({tetGen.Status}: {tetGen.Error}) on {solid.VertexCount}v/{solid.TriangleCount}t in {elapsedMs:F0} ms.");
                return null;
            }

            double surfVol = ClosedMeshVolume(solid);
            TetMesh3 result = tetGen.Result;
            if (Math.Abs(zScale - 1.0) >= 1e-9) {
                for (int i = 0; i < result.Vertices.Count; ++i) {
                    Vector3d v = result.Vertices[i];
                    result.Vertices[i] = new Vector3d(v.x, v.y, v.z / zScale);
                }
                diagnostics.Add($"{tag} Z-scale {zScale:F1}x used during alpha-wrap/tet due to thin-slab aspect ratio ({solid.TriangleCount} tris -> {result.Tets.Count} tets).");
            }
            double tetVol = 0.0;
            foreach (Index4i t in result.Tets)
                tetVol += Math.Abs((result.Vertices[t.b] - result.Vertices[t.a]).Cross(result.Vertices[t.c] - result.Vertices[t.a]).Dot(result.Vertices[t.d] - result.Vertices[t.a]) / 6.0);
            if (surfVol > 1e-6 && Math.Abs(tetVol - surfVol) / surfVol > 0.01)
                diagnostics.Add($"{tag} wrap volume drift {(tetVol - surfVol) / surfVol * 100.0:+0.0;-0.0}% ({surfVol:F0} -> {tetVol:F0} m³) on {solid.TriangleCount} tris -> {result.Tets.Count} tets.");
            if (elapsedMs > 2000.0)
                diagnostics.Add($"{tag} MeshTetrahedralization slow: {elapsedMs:F0} ms for {solid.TriangleCount} tris -> {result.Tets.Count} tets.");

            return result;
        }

        static void AppendRecordsAndMeasure(
            TetMesh3 tetMesh, SeamTetBlockModel model, bool isRemaining, string tag)
        {
            if (tetMesh == null || tetMesh.Tets.Count == 0) return;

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
                if (double.IsFinite(re) && re > model.WorstRadiusEdge) model.WorstRadiusEdge = re;
                if (mind < 5.0 || maxd > 170.0) ++badDih;

                Vector3d cent = 0.25 * (a + b + vc + d);
                var (cal, ash, sul, cls) = InterpolateIdw(model.Boreholes, cent);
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
        }

        static void AggregateSummaries(SeamTetBlockModel model)
        {
            model.ByClass.Clear();
            model.WholeTotalVolumeM3 = model.WholeRecords.Sum(r => r.VolumeM3);
            model.WholeTotalTonnes = model.WholeRecords.Sum(r => r.Tonnes);
            model.RemainingTotalVolumeM3 = model.RemainingRecords.Sum(r => r.VolumeM3);
            model.RemainingTotalTonnes = model.RemainingRecords.Sum(r => r.Tonnes);

            foreach (CoalQualityClass cls in Enum.GetValues(typeof(CoalQualityClass))) {
                var w = model.WholeRecords.Where(r => r.Class == cls).ToList();
                var rem = model.RemainingRecords.Where(r => r.Class == cls).ToList();
                var meanSrc = rem.Count > 0 ? rem : w;
                double wSum = meanSrc.Sum(r => r.VolumeM3);
                model.ByClass.Add(new QualityClassSummary {
                    Class = cls,
                    WholeTetCount = w.Count,
                    WholeVolumeM3 = w.Sum(r => r.VolumeM3),
                    WholeTonnes = w.Sum(r => r.Tonnes),
                    RemainingTetCount = rem.Count,
                    RemainingVolumeM3 = rem.Sum(r => r.VolumeM3),
                    RemainingTonnes = rem.Sum(r => r.Tonnes),
                    MeanCalorificMJPerKg = wSum > 0 ? meanSrc.Sum(r => r.CalorificMJPerKg * r.VolumeM3) / wSum : 0.0,
                    MeanAshPercent = wSum > 0 ? meanSrc.Sum(r => r.AshPercent * r.VolumeM3) / wSum : 0.0,
                    MeanSulphurPercent = wSum > 0 ? meanSrc.Sum(r => r.SulphurPercent * r.VolumeM3) / wSum : 0.0
                });
            }
        }

        /// <summary>
        /// Builds and evaluates a tet block model on a procedural box seam (used for exact-volume unit tests and benchmarks).
        /// </summary>
        public static SeamTetBlockModel BuildForBoxSeam(
            double x0, double y0, double x1, double y1, double zBot, double zTop,
            DMesh3 pitCutSolid = null, IReadOnlyList<BoreholeSample> boreholes = null,
            int seed = 42, int targetTets = 400, double densityTPerM3 = 1.3)
        {
            var model = new SeamTetBlockModel { Seed = seed, DensityTPerM3 = densityTPerM3 };
            if (boreholes != null) model.Boreholes.AddRange(boreholes);
            else model.Boreholes.AddRange(GenerateSyntheticBoreholes(x0, y0, x1, y1, (_, _) => (zTop, zBot), 8, seed));

            DMesh3 wholeMesh = BuildPrismMesh(x0, y0, x1, y1, (_, _) => zBot, (_, _) => zTop, 2, 2);
            double thickness = Math.Max(0.5, zTop - zBot);
            double span = Math.Max(x1 - x0, y1 - y0);
            double zScale = span / thickness > 30.0 ? Math.Min(20.0, span / (thickness * 12.0)) : 1.0;

            TetMesh3 wholeTet = TetrahedralizeSolid(wholeMesh, zScale, targetTets, 24.0, 1600.0, model.Diagnostics, "BoxSeam-Whole", out double tWhole);
            model.TetMs += tWhole;
            if (wholeTet != null) {
                model.WholeMeshes.Add(wholeTet);
                AppendRecordsAndMeasure(wholeTet, model, false, "BoxSeam-Whole");
            }

            bool clean = true;
            double tBool = 0.0;
            DMesh3 remMesh = pitCutSolid != null
                ? SubtractPit(wholeMesh, pitCutSolid, model.Diagnostics, "BoxSeam-Rem", out clean, out tBool)
                : new DMesh3(wholeMesh);
            model.BooleanClean = clean;
            model.BooleanMs += tBool;

            if (remMesh != null && remMesh.TriangleCount > 0) {
                TetMesh3 remTet = TetrahedralizeSolid(remMesh, zScale, targetTets, 24.0, 1600.0, model.Diagnostics, "BoxSeam-Rem", out double tRem);
                model.TetMs += tRem;
                if (remTet != null) {
                    model.RemainingMeshes.Add(remTet);
                    AppendRecordsAndMeasure(remTet, model, true, "BoxSeam-Rem");
                }
            }

            AggregateSummaries(model);
            return model;
        }

        /// <summary>
        /// Builds the constrained tet block model for both Hambach lignite benches (380-405 m and 409-445 m below the reference horizon)
        /// and subtracts the active pit surface using <see cref="ExactMeshBoolean"/>.
        /// </summary>
        public static SeamTetBlockModel BuildForTerrain(DgmTileStore store, int seed = 42, int boreholeCount = 16, int targetTetsPerBench = 900)
        {
            var model = new SeamTetBlockModel { Seed = seed, DensityTPerM3 = DgmTileStore.ClassDensity[3] };
            if (store == null || store.Tiles == null) return model;

            double w = store.WidthMetres, h = store.HeightMetres;
            int gridN = Math.Min(12, Math.Max(4, (int)Math.Round(Math.Max(w, h) / 1600.0) + 4));

            model.Boreholes.AddRange(GenerateSyntheticBoreholes(0.0, 0.0, w, h, (x, y) => {
                double zref = store.LocalHorizonZRef(x, y);
                return (zref - 380.0, zref - 445.0);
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
                ("UpperSeam(380-405m)", 380.0, 405.0),
                ("LowerSeam(409-445m)", 409.0, 445.0)
            };

            double zScale = Math.Max(w, h) > 2500.0 ? Math.Clamp(Math.Max(w, h) / (30.0 * 18.0), 1.0, 20.0) : 1.0;

            foreach (var bench in benches) {
                DMesh3 seamSolid = BuildPrismMesh(0.0, 0.0, w, h,
                    (x, y) => store.LocalHorizonZRef(x, y) - bench.dBot,
                    (x, y) => store.LocalHorizonZRef(x, y) - bench.dTop,
                    gridN, gridN, minThickness: 1.0);

                TetMesh3 wholeTet = TetrahedralizeSolid(seamSolid, zScale, targetTetsPerBench, 40.0, 1600.0, model.Diagnostics, $"{bench.name}-Whole", out double tW);
                model.TetMs += tW;
                if (wholeTet != null) {
                    model.WholeMeshes.Add(wholeTet);
                    AppendRecordsAndMeasure(wholeTet, model, false, $"{bench.name}-Whole");
                }

                DMesh3 remSolid = SubtractPit(seamSolid, pitVoid, model.Diagnostics, $"{bench.name}-Cut", out bool clean, out double tB);
                model.BooleanMs += tB;
                model.BooleanClean &= clean;

                if (remSolid != null && remSolid.TriangleCount > 0) {
                    TetMesh3 remTet = TetrahedralizeSolid(remSolid, zScale, targetTetsPerBench, 40.0, 1600.0, model.Diagnostics, $"{bench.name}-Rem", out double tR);
                    model.TetMs += tR;
                    if (remTet != null) {
                        model.RemainingMeshes.Add(remTet);
                        AppendRecordsAndMeasure(remTet, model, true, $"{bench.name}-Rem");
                    }
                }
            }

            AggregateSummaries(model);
            return model;
        }
    }
}
