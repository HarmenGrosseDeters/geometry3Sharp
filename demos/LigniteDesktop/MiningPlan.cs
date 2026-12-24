using System;
using System.Collections.Generic;
using System.Globalization;
using System.Numerics;
using G3Demos.Demos;

namespace LigniteDesktop
{
    /// <summary>
    /// Abbauverfahren of a bucket-wheel excavator (names after the German mining literature; the angles and widths follow the full-block / half-block description:
    /// the undercarriage stands parallel to the face for stability, the superstructure is slewed about 90 degrees to the undercarriage and swings over a block of 45 to 100 m).
    /// </summary>
    public enum MiningMethod
    {
        /// <summary> Vollblock parallel: undercarriage parallel to the face, superstructure 90 deg to the side, wide swing to both sides, then a crawler step along the face </summary>
        FullBlockParallel,
        /// <summary> Halbblock (Seitenblock): same stand, but the swing covers only the half in travel direction; short crawler steps </summary>
        HalfBlockParallel,
        /// <summary> Strossenschnitt im Fahren: wheel boom fixed at 90 deg, the machine creeps along the face in small steps (simplified continuous cut) </summary>
        ContinuousParallel,
        /// <summary> Frontalschnitt / Kreissichelschnitt: undercarriage points into the face, swing about the axis, crawler step = cut depth into the material </summary>
        FrontalSickle
    }

    public enum CutKind { High, Deep, HighDeep }

    public sealed class MiningOptions
    {
        public MiningMethod Method = MiningMethod.FullBlockParallel;
        public CutKind Kind = CutKind.High;
        public bool FaceRight = true;         // the face lies to the right of the marked line (machine on the left); for the frontal cut: next block to the right
        public int Slices = 1;                // parallel passes, each cuts one depth further into the face
        public bool Pendel = true;            // alternate the direction of the passes
        public float SweepTotalDeg = 80f;
        public float CutDepth = 6f;           // Schnitttiefe: thickness of the crescent at the middle of the swing (m)
        public float HighWindow = 30f;        // cut height above the standing level (m)
        /// <summary>
        /// Planned cut blocks (docs/design/LIGNITE_CUT_AND_FLOW_CONCEPT.md, option C step B): each terrace is checked once, before it is cut, against the exact
        /// chunk solids (<see cref="CutBlockPlan.FootprintMaxZ"/>); a reachable terrace is cut with a column cutter whose top lies above all its ground, so no strip
        /// can leave a roof and none is pulled back; an unreachable terrace is skipped whole at plan time. Off: the reactive per-strip pullback.
        /// </summary>
        public bool PlannedBlocks = true;
        /// <summary>
        /// Optional cut-to-design target surface elevation (m). When set, each strip's cutter floor is clipped up to
        /// <c>max(sliceFloor, max targetZ in footprint)</c> and strips already at or below the target (+ tolerance) are skipped as air.
        /// Null by default: existing heuristic/bench modes are unchanged.
        /// </summary>
        public Func<double, double, double> TargetSurfaceZ;
        /// <summary> Vertical tolerance (m) for treating a cut-to-design strip as already at/below target (air). </summary>
        public double TargetFloorToleranceM = 0.05;
        public float DeepWindow = 8f;         // cut depth below the standing level (m)
        public float BatterDeg = 38f;         // Arbeitsboeschung (Rhenish overburden 35-42 deg; coal up to 48-55 deg)
        public int Terraces = 0;              // 0 = automatic from the wheel diameter
        public bool TopDown = true;           // Scheibenabbau / Fallschnitt (top to bottom) — real-world BWE default
        public bool BothDirections = true;    // cut in both slewing directions
        public ExcavatorSpec Spec = ExcavatorSpec.Bagger288;
    }

    public sealed class Station
    {
        public Vector2 Pivot;
        public float Axis;           // world direction of the middle of the swing
        public float Lo, Hi;         // swing range [Axis - Lo, Axis + Hi]
        public float TravelHeading;  // wanted heading of the undercarriage
    }

    public sealed class MiningPass
    {
        public List<Station> Stations = new List<Station>();
        public string Name = "";
    }

    public static class MiningPlan
    {
        const float Deg = MathF.PI / 180f;

        public static float StandOff(MiningOptions o) => (float)(o.Spec.Reach + o.Spec.Wheel * 0.5) - o.CutDepth;
        public static float OuterRadius(MiningOptions o) => (float)(o.Spec.Reach + o.Spec.Wheel * 0.5);
        public static float InnerRadius(MiningOptions o) => (float)(o.Spec.Reach - o.Spec.Wheel * 0.5);
        /// <summary>
        /// Inner carving clearance radius just outside the crawler undercarriage (~16-20 m).
        /// Sweeping from ClearanceRadius to OuterRadius clears irregular DGM1 toe bumps and bench spurs
        /// that would otherwise survive as islands inside the hollow InnerRadius ring.
        /// </summary>
        public static float ClearanceRadius(MiningOptions o) => MathF.Min(InnerRadius(o), MathF.Max(14f, (float)o.Spec.Width * 0.45f));

        static float Wrap(float a) { while (a > MathF.PI) a -= 2 * MathF.PI; while (a < -MathF.PI) a += 2 * MathF.PI; return a; }

        public static List<MiningPass> Build(IList<Vector2> marks, MiningOptions o)
        {
            var passes = new List<MiningPass>();
            if (marks.Count < 2) return passes;
            var line = TerrainPlanner.Resample(TerrainPlanner.Chaikin(new List<Vector2>(marks), 2), 2f);
            int n = line.Count;
            if (n < 2) return passes;
            var tan = new Vector2[n];
            for (int i = 0; i < n; ++i) {
                Vector2 d = line[Math.Min(n - 1, i + 1)] - line[Math.Max(0, i - 1)];
                tan[i] = d.LengthSquared() > 1e-8f ? Vector2.Normalize(d) : new Vector2(1, 0);
            }
            var cum = new float[n];
            for (int i = 1; i < n; ++i) cum[i] = cum[i - 1] + Vector2.Distance(line[i - 1], line[i]);
            float total = cum[n - 1];

            float rOut = OuterRadius(o), t = Math.Max(1f, o.CutDepth);
            float D = StandOff(o);
            float thetaMax = MathF.Acos(Math.Clamp(D / rOut, 0.05f, 1f));
            float userHalf = Math.Clamp(o.SweepTotalDeg * 0.5f, 2f, 85f) * Deg;
            float cover = MathF.Min(userHalf, thetaMax);

            void At(float s, out Vector2 p, out Vector2 tg)
            {
                s = Math.Clamp(s, 0, total);
                int lo = 0, hi = n - 1;
                while (hi - lo > 1) { int mid = (lo + hi) / 2; if (cum[mid] <= s) lo = mid; else hi = mid; }
                float seg = cum[hi] - cum[lo];
                float u = seg > 1e-6f ? (s - cum[lo]) / seg : 0;
                p = Vector2.Lerp(line[lo], line[hi], u);
                tg = Vector2.Normalize(Vector2.Lerp(tan[lo], tan[hi], u) + new Vector2(1e-6f, 0));
            }

            if (o.Method == MiningMethod.FrontalSickle) {
                float width = MathF.Max(6f, 0.85f * 2f * D * MathF.Tan(cover));
                float step = MathF.Max(2f, t);
                for (int k = 0; k < Math.Max(1, o.Slices); ++k) {
                    var pass = new MiningPass { Name = $"Block {k + 1}" };
                    for (float s = 0; ; s += step) {
                        float ss = MathF.Min(s, total);
                        At(ss, out Vector2 p, out Vector2 tg);
                        Vector2 side = o.FaceRight ? new Vector2(tg.Y, -tg.X) : new Vector2(-tg.Y, tg.X);
                        p += side * (k * width);
                        float axis = MathF.Atan2(tg.Y, tg.X);
                        pass.Stations.Add(new Station { Pivot = p - tg * D, Axis = axis, Lo = userHalf, Hi = userHalf, TravelHeading = axis });
                        if (ss >= total) break;
                    }
                    passes.Add(pass);
                }
                return passes;
            }

            float stepAlong, loA, hiA;
            switch (o.Method) {
                case MiningMethod.HalfBlockParallel: stepAlong = Math.Clamp(0.45f * D * MathF.Tan(cover), 6f, 12f); loA = hiA = 0; break;
                case MiningMethod.ContinuousParallel: stepAlong = 3f; loA = hiA = 2.5f * Deg; break;
                default: stepAlong = Math.Clamp(0.45f * 2f * D * MathF.Tan(cover), 8f, 18f); loA = hiA = userHalf; break;
            }

            for (int k = 0; k < Math.Max(1, o.Slices); ++k) {
                bool reversed = o.Pendel && (k % 2 == 1);
                var pass = new MiningPass { Name = $"Scheibe {k + 1}" + (reversed ? " (zurück)" : "") };
                var sList = new List<float>();
                for (float s = 0; s < total; s += stepAlong) sList.Add(s);
                sList.Add(total);
                if (reversed) sList.Reverse();
                foreach (float s in sList) {
                    At(s, out Vector2 p, out Vector2 tg);
                    Vector2 nf = o.FaceRight ? new Vector2(tg.Y, -tg.X) : new Vector2(-tg.Y, tg.X);
                    Vector2 face = p + nf * (k * t);
                    Vector2 travel = reversed ? -tg : tg;
                    float axis = MathF.Atan2(nf.Y, nf.X);
                    float heading = MathF.Atan2(travel.Y, travel.X);
                    float lo = loA, hi = hiA;
                    if (o.Method == MiningMethod.HalfBlockParallel) {
                        float forward = Wrap(heading - axis);
                        if (forward > 0) { lo = 0; hi = userHalf; } else { lo = userHalf; hi = 0; }
                    }
                    pass.Stations.Add(new Station { Pivot = face - nf * D, Axis = axis, Lo = lo, Hi = hi, TravelHeading = heading });
                }
                passes.Add(pass);
            }
            return passes;
        }

        public static string Describe(MiningMethod m) => m switch {
            MiningMethod.FullBlockParallel => "Vollblock parallel: Fahrwerk parallel zur Böschung, Oberwagen 90° geschwenkt, breiter Schwenk (Blockbreite 45–100 m), dann Fahrschritt entlang der Böschung.",
            MiningMethod.HalfBlockParallel => "Halbblock (Seitenblock): Schwenk nur in Fahrtrichtung, kürzere Fahrschritte – für selektiven Abbau.",
            MiningMethod.ContinuousParallel => "Strossenschnitt im Fahren (vereinfacht): Ausleger fest 90° zum Fahrwerk, Bagger kriecht in kleinen Schritten an der Böschung entlang.",
            _ => "Frontalschnitt (Kreissichelschnitt): Fahrwerk zeigt in die Böschung, Schwenk um die Fahrwerksachse, Fahrschritt = Schnitttiefe in das Material."
        };
    }

    public enum UiLanguage
    {
        En,
        De
    }

    /// <summary>Terrain clipmap: a 1 m centre mesh and rings of doubling spacing around it.</summary>
    public static class ClipmapLayout
    {
        public const int RingCells = 128;
        public const int DefaultFineRadius = 64;

        public static int CenterCells(int fineRadius) => 2 * fineRadius;

        /// <summary>Vertex spacings to draw, centre (1 m) first; rings that lie inside the centre mesh are left out.</summary>
        public static List<float> Steps(int fineRadius, float maxExtent)
        {
            var steps = new List<float> { 1f };
            float st = 1f;
            for (int i = 1; RingCells / 2 * st < maxExtent && i < 12; ++i) {
                st *= 2f;
                if (RingCells / 2 * st > fineRadius) steps.Add(st);
            }
            return steps;
        }
    }

    /// <summary> the main window's size before it is maximized: the wanted size, cut to the work area of the screen (both in device independent units), so that un-maximizing leaves the title bar on screen </summary>
    public static class WindowFit
    {
        public static (double Width, double Height) Size(double wantedWidth, double wantedHeight, double workWidth, double workHeight)
            => (Math.Min(wantedWidth, workWidth), Math.Min(wantedHeight, workHeight));
    }

    /// <summary>
    /// Bilingual UI dictionary (English / German) supporting live runtime switching across the WPF panel,
    /// camera bookmarks bar, color legend HUD, and MCP status responses.
    /// </summary>
    public static class UiStrings
    {
        public static UiLanguage Current { get; set; } = UiLanguage.En;

        static readonly Dictionary<string, (string En, string De)> Table = new Dictionary<string, (string En, string De)>(StringComparer.Ordinal) {
            ["WindowTitle"] = ("geometry3Sharp — Hambach Open-Pit 1 m (DirectX 11)", "geometry3Sharp — Tagebau Hambach 1 m (DirectX 11)"),
            ["HeaderTitle"] = ("HAMBACH OPEN-PIT · 1 m DGM1", "TAGEBAU HAMBACH · 1 m DGM1"),
            ["HeaderSubtitle"] = ("DirectX 11 Real-Time Sim · Synthetic Geology · Conveyor Net", "DirectX 11 Echtzeit-Simulation · Synthetische Geologie · Bandnetz"),
            ["LangBtnEn"] = ("EN | de", "en | DE"),
            ["LangTooltip"] = ("Switch UI language between English and German", "UI-Sprache live zwischen Englisch und Deutsch umschalten"),
            ["UiZoomInTip"] = ("Increase UI font & panel scale", "Schrift- und Panel-Größe erhöhen"),
            ["UiZoomOutTip"] = ("Decrease UI font & panel scale", "Schrift- und Panel-Größe verringern"),
            ["SidebarHideBtn"] = ("Hide panel", "Panel ausblenden"),
            ["SidebarShowBtn"] = ("Show panel", "Panel einblenden"),

            ["TabTerrain"] = ("Terrain", "Gelände"),
            ["TabMining"] = ("Mining", "Abbau"),
            ["TabGeotech"] = ("Geotech", "Geotechnik"),
            ["TabDeposit"] = ("Deposit", "Lagerstätte"),
            ["TabBalance"] = ("Balance", "Bilanz"),
            ["SlopeExpander"] = ("3D Slope Stability (RfS / DIN 4084 — NON-CERTIFIED)", "3D-Böschungsstandsicherheit (RfS / DIN 4084 — NICHT ZERTIFIZIERT)"),
            ["SlopeInspectBtn"] = ("Inspect clicked slope", "Angeklickte Böschung prüfen"),

            ["KpiExcavated"] = ("EXCAVATED (BANK)", "ABGETRAGEN (BANK)"),
            ["KpiCoal"] = ("COAL -> POWER PLANT", "KOHLE -> KRAFTWERK"),
            ["KpiSpoil"] = ("SPOIL IN TERRAIN (LOOSE)", "KIPPE IM GELÄNDE (LOSE)"),
            ["KpiBelt"] = ("BELT THROUGHPUT", "BANDDURCHSATZ"),

            ["TerrainExpander"] = ("Terrain & Deposit View", "Gelände & Lagerstätten-Ansicht"),
            ["Region6"] = ("6 x 6 km (36 tiles)", "6 x 6 km (36 Kacheln)"),
            ["Region10"] = ("10 x 10 km (100 tiles)", "10 x 10 km (100 Kacheln)"),
            ["Region20"] = ("20 x 20 km (400 tiles)", "20 x 20 km (400 Kacheln)"),
            ["LoadTerrainBtn"] = ("Load Hambach Pit", "Tagebau Hambach laden"),
            ["OpenGeoTiffBtn"] = ("Open GeoTIFF (DGM1 tiles) ...", "GeoTIFF öffnen (DGM1-Kacheln) ..."),
            ["ShaderLabel"] = ("Shading Mode", "Darstellung (Shader)"),
            ["ShaderStrata"] = ("Synthetic Geological Strata (modelled)", "Synthetische Schichten (modelliert)"),
            ["ShaderSeam"] = ("Deposit: Seam Depth & Synthetic Erftsprung", "Lagerstätte: Flöz-Tiefe & synthetischer Erftsprung"),
            ["ShaderContours"] = ("Elevation Contours (20 m) + Strata", "Höhenlinien (20 m) + Schichten"),
            ["ShaderDelta"] = ("Cut / fill vs. original DGM (ΔZ)", "Abtrag / Auftrag gegenüber Original-DGM (ΔZ)"),
            ["ShaderSlope"] = ("Slope angle classes (6 / 16 / 22 / 35°)", "Böschungswinkel-Klassen (6 / 16 / 22 / 35°)"),
            ["TerrainAoShadowCheck"] = ("Terrain shadows & ambient occlusion", "Geländeschatten & Ambient Occlusion"),
            ["CutAtlasCheck"] = ("3D cut faces (UV atlas)", "3D-Schnittflächen (UV-Atlas)"),
            ["SubsurfaceCheck"] = ("Seam surfaces below the terrain (x-ray view)", "Flöz-Horizonte unter Gelände (Röntgenansicht)"),
            ["SectionCheck"] = ("Vertical section through the deposit", "Vertikalschnitt durch die Lagerstätte"),
            ["SectionYCheck"] = ("Section runs north-south (otherwise west-east)", "Schnitt Nord–Süd (sonst West–Ost)"),
            ["CutOpenCheck"] = ("Cut the ground open at the section line", "Gelände an der Schnittlinie aufschneiden"),
            ["StatusReady"] = ("Ready. Load the terrain first.", "Bereit. Zuerst das Gelände laden."),

            ["PlansExpander"] = ("Plans (save & load)", "Pläne (Speichern & Laden)"),
            ["PlanNameTooltip"] = ("Plan name: letters, digits, _ - .", "Planname: Buchstaben, Ziffern, _ - ."),
            ["SavePlanBtn"] = ("Save plan", "Plan speichern"),
            ["LoadPlanBtn"] = ("Load plan", "Plan laden"),
            ["RefreshPlansBtn"] = ("Refresh list", "Liste aktualisieren"),
            ["ComparePlansBtn"] = ("Compare baseline vs. current", "Pläne vergleichen (Basis vs. Aktuell)"),
            ["PlanStorageNote"] = ("Files are kept in the user folder (LocalAppData/LigniteDesktop/plans); terrain is referenced by id only.", "Dateien liegen im Benutzerordner (LocalAppData/LigniteDesktop/plans); das Gelände wird nur über ID referenziert."),

            ["AutoExpander"] = ("Auto & Semi-Auto Operation (Multi-Bagger & Spreaders)", "Auto- & Halbautomatik-Betrieb (Mehrere Bagger & Absetzer)"),
            ["AutoExcCountFmt"] = ("Excavators: {0:F0}", "Anzahl Bagger: {0:F0}"),
            ["AutoSpreaderCountFmt"] = ("Spreaders: {0:F0}", "Anzahl Absetzer: {0:F0}"),
            ["VolumeAlphaFmt"] = ("Planned zone opacity: {0:F0}%", "Markierungs-Deckkraft: {0:F0}%"),
            ["AutoStartBtn"] = ("Auto-Plan & Start", "Auto-Plan & Start"),
            ["SemiAutoStartBtn"] = ("Semi-Auto (Zones)", "Halbautomatisch (Umringe)"),
            ["OptimizeCoalBtn"] = ("Coal Optimization (Monte Carlo)", "Kohle-Optimierung (Monte Carlo)"),
            ["AutoStopBtn"] = ("Stop", "Stopp"),
            ["ClearZonesBtn"] = ("Clear zones", "Umringe löschen"),
            ["ZoneInfoFmt"] = ("Zones: Cut {0} pts · Dump {1} pts (set in Interaction Mode).", "Umringe: Abbau {0} Pkt · Kippe {1} Pkt (im Bedienmodus setzen)."),
            ["AutoReadyText"] = ("Auto mode ready (once terrain is loaded).", "Auto-Betrieb bereit (nach Gelände-Laden)."),

            ["ModeExpander"] = ("Interaction Mode (Left-Click Terrain)", "Bedienmodus (Linksklick im Gelände)"),
            ["ModeDrive"] = ("Drive — move excavator to point (with bench ramps)", "Fahren — Bagger zum Punkt fahren (inkl. Rampen)"),
            ["ModeSingle"] = ("Single Cut — cut one block at this point", "Einzelschnitt — ein Block an diesem Punkt"),
            ["ModePath"] = ("Mark Path — set bench crest line, then Execute", "Pfad markieren — Böschungslinie setzen, dann Ausführen"),
            ["ModeDump"] = ("Set Dump Bench — points for spreader conveyor line", "Kippstrosse setzen — Punkte für Absetzer-Bandlinie"),
            ["ModeExcZone"] = ("Set Cut Zone — polygon corners for mining area", "Abbau-Umring setzen — Eckpunkte für Abbaugebiet"),
            ["ModeDumpZone"] = ("Set Dump Zone — polygon corners for dumping area", "Kipp-Umring setzen — Eckpunkte für Kippgebiet"),
            ["ModeWell"] = ("Place / Drag Wells — click terrain to place, drag to move", "Brunnen setzen — Klick platziert, Ziehen verschiebt"),
            ["ModeSlopeInspect"] = ("Inspect Slope (3D) — click any slope for Bishop Fs (NON-CERTIFIED)", "Böschung prüfen (3D) — Klick zeigt Bishop Fs (NICHT ZERTIFIZIERT)"),
            ["ModePlaceExcavator"] = ("Place Excavator — click any bench to relocate Bagger & Strossenband", "Bagger platzieren — Klick versetzt Bagger & Strossenband auf diese Sohle"),
            ["ModePlaceSpreader"] = ("Place Spreader — click any dump bench to relocate Absetzer & Kippenband", "Absetzer platzieren — Klick versetzt Absetzer & Kippstrossenband auf diese Sohle"),

            ["WaterExpander"] = ("Water Management & Darcy 3D (Wells & Pumps)", "Wasserhaltung & Darcy 3D (Brunnen & Pumpen)"),
            ["WellsHeader"] = ("Wells (click terrain in Well mode to place, drag to move):", "Brunnen (im Brunnen-Modus klicken/ziehen):"),
            ["WellDepthLabel"] = ("Depth (m)", "Tiefe (m)"),
            ["WellScreenTopLabel"] = ("Screen top (m)", "Filter OK (m)"),
            ["WellScreenBotLabel"] = ("Screen bot (m)", "Filter UK (m)"),
            ["WellQLabel"] = ("Well Q (m³/h)", "Brunnen Q (m³/h)"),
            ["WellStartDayLabel"] = ("Start day", "Starttag"),
            ["ApplyWellBtn"] = ("Apply well", "Brunnen übernehmen"),
            ["DeleteWellBtn"] = ("Delete well", "Brunnen löschen"),
            ["PumpsHeader"] = ("Pumps (assigned to a well or to Pit sump):", "Pumpen (Brunnen oder Restwasser-Sumpf zugewiesen):"),
            ["PumpCapLabel"] = ("Capacity (m³/h)", "Leistung (m³/h)"),
            ["PumpOnCheck"] = ("On", "Ein"),
            ["PumpAssignLabel"] = ("Assigned to", "Zugewiesen an"),
            ["AddPumpBtn"] = ("Add pump", "Pumpe hinzufügen"),
            ["ApplyPumpBtn"] = ("Apply pump", "Pumpe übernehmen"),
            ["DeletePumpBtn"] = ("Delete pump", "Pumpe löschen"),
            ["EffLabel"] = ("Efficiency (0.05..1)", "Wirkungsgrad (0.05..1)"),
            ["HorizonLabel"] = ("Horizon (days)", "Horizont (Tage)"),
            ["EvalWaterBtn"] = ("Evaluate water", "Wasser berechnen"),
            ["SolveDarcyBtn"] = ("Solve Darcy 3D", "Darcy 3D lösen"),
            ["SolveTransientBtn"] = ("Solve Transient", "Instationär lösen"),
            ["ClearWaterBtn"] = ("Clear overlay", "Overlay löschen"),
            ["KSandLabel"] = ("K Sand (m/s)", "kf Sand (m/s)"),
            ["KClayLabel"] = ("K Clay (m/s)", "kf Ton (m/s)"),
            ["KCoalLabel"] = ("K Coal (m/s)", "kf Kohle (m/s)"),
            ["WaterTableCheck"] = ("Water table surface (Darcy)", "Grundwasserspiegel (Darcy)"),
            ["DrawdownCheck"] = ("Drawdown map (Darcy)", "Absenkungskarte (Darcy)"),
            ["FaultBarrierCheck"] = ("Synthetic Erftsprung fault barrier", "Synthetische Erftsprung-Störungsbarriere"),
            ["PumpCurveCheck"] = ("Pump H-Q curve", "Pumpen-Kennlinie (H-Q)"),
            ["WaterMetricsEmpty"] = ("No water calculation yet.", "Noch keine Wasserberechnung."),
            ["SlopeHeader"] = ("3D Slope Stability (RfS / DIN 4084 / EC7 GEO-3 — NON-CERTIFIED)", "3D-Böschungsstandsicherheit (RfS / DIN 4084 / EC7 GEO-3 — NICHT ZERTIFIZIERT)"),
            ["SlopeSitLabel"] = ("Design situation (DIN 1054 GEO-3)", "Bemessungssituation (DIN 1054 GEO-3)"),
            ["SlopeSitP"] = ("BS-P Permanent (gamma = 1.25)", "BS-P Ständig (gamma = 1.25)"),
            ["SlopeSitT"] = ("BS-T Transient (gamma = 1.15)", "BS-T Vorübergehend (gamma = 1.15)"),
            ["SlopeSitA"] = ("BS-A Accidental (gamma = 1.10)", "BS-A Außergewöhnlich (gamma = 1.10)"),
            ["EvalSlopeBtn"] = ("Evaluate 3D slope & SSR", "3D-Böschung & SSR prüfen"),
            ["ShowSlipCheck"] = ("Show 3D slip surface", "3D-Gleitfläche anzeigen"),
            ["SlopeEmptyText"] = ("No slope stability evaluation yet (NON-CERTIFIED).", "Noch keine Böschungsprüfung (NICHT ZERTIFIZIERT)."),

            ["QualityExpander"] = ("Tet Block Model & Coal Quality", "Tet-Blockmodell & Kohlequalität"),
            ["SeedLabel"] = ("Seed", "Seed"),
            ["BoreholesLabel"] = ("Boreholes", "Bohrungen"),
            ["BuildQualityBtn"] = ("Build tet block model (seam minus pit)", "Tet-Blockmodell bauen (Flöz minus Grube)"),
            ["QualityFieldLabel"] = ("Section overlay field", "Schnitt-Farbfeld"),
            ["QualityFieldLitho"] = ("Lithology (strata)", "Lithologie (Schichten)"),
            ["QualityFieldCal"] = ("Calorific value (MJ/kg)", "Heizwert (MJ/kg)"),
            ["QualityFieldAsh"] = ("Ash content (%)", "Aschegehalt (%)"),
            ["QualityFieldSul"] = ("Sulphur content (%)", "Schwefelgehalt (%)"),
            ["QualityFieldClass"] = ("Coal quality class", "Kohlequalitätsklasse"),
            ["QualityEmptyText"] = ("No tet block model built yet.", "Noch kein Tet-Blockmodell berechnet."),

            ["LifecycleExpander"] = ("Mine Lifecycle (Sequencing, Subsidence & Pit Lake)", "Tagebau-Lebenszyklus (Sequenz, Senkung & Restsee)"),
            ["EvalLifecycleBtn"] = ("Evaluate sequencing, subsidence & pit lake", "Sequenz, Senkung & Restsee berechnen"),
            ["EvalCoupledBtn"] = ("Evaluate coupled hydro-slope schedule", "Gekoppelten Hydro-Böschungs-Zeitplan prüfen"),
            ["ShowPitLakeCheck"] = ("Show 3D pit lake surface", "3D-Restsee-Oberfläche anzeigen"),
            ["ShowPitLakeBackfillCheck"] = ("Show shore backfill (Verkippung)", "Uferverkippung anzeigen"),
            ["PitLakeYearFmt"] = ("Pit lake year: {0:F0} yr", "Restsee-Jahr: {0:F0} J."),
            ["PitLakeYearDetailFmt"] = ("Year {0} · Water {1:F1} m · Backfill {2:F1} m NHN ({3:F0} Mm³)", "Jahr {0} · Wasser {1:F1} m · Verkippung {2:F1} m NHN ({3:F0} Mio. m³)"),
            ["ShowSubsidenceCheck"] = ("Show subsidence contour drape", "Senkungs-Overlay anzeigen"),
            ["LifecycleEmptyText"] = ("No mine lifecycle evaluation yet.", "Noch keine Lebenszyklus-Auswertung."),

            ["TexturesCheck"] = ("Aerial photo overlay (NRW DOP)", "Luftbild-Overlay (NRW DOP)"),
            ["MaterialsCheck"] = ("Material textures (sand, gravel, soil, clay, coal)", "Materialtexturen (Sand, Kies, Boden, Ton, Kohle)"),
            ["DeriveMaterialsFromOrthoCheck"] = ("Derive materials from aerial photo (instead of CC0)", "Materialien aus Luftbild ableiten (statt CC0)"),
            ["ClipOsmCheck"] = ("Clip terrain to OSM Hambach outline (+250 m)", "Gelände auf OSM-Umring Hambach begrenzen (+250 m)"),
            ["ScanLidarBtn"] = ("Scan NRW 3D LiDAR (real tile)", "NRW 3D-LiDAR scannen (echte Kachel)"),
            ["ShowScanCheck"] = ("Show 3D LiDAR surface", "3D-LiDAR-Fläche anzeigen"),
            ["ScanWireCheck"] = ("Wireframe", "Drahtgitter"),
            ["FocusScanBtn"] = ("Focus scan", "Scan fokussieren"),
            ["ClearScanBtn"] = ("Clear scan", "Scan leeren"),

            ["MultiStoreyDarcyCheck"] = ("Multi-storey stratified mesh (3 clay aquitards)", "Mehrstockwerk-Netz (3 Ton-Grundwasserhemmer)"),
            ["Post2030ReboundCheck"] = ("Post-2030 rebound (pump ramp-down)", "Nach-2030-Wiederanstieg (Pumpenrückbau)"),
            ["ShowNrwGaugesCheck"] = ("Show NRW gauges (3D pins)", "NRW-Pegel anzeigen (3D-Nadeln)"),
            ["LoadNrwGaugesBtn"] = ("Load NRW gauges (OpenHygrisC)", "NRW-Pegel laden (OpenHygrisC)"),
            ["OsmWellGalleryBtn"] = ("OSM Rim Gallery (20 wells)", "OSM-Randgalerie (20 Brunnen)"),
            ["RunGwSweepBtn"] = ("Run 7-Scenario Sweep", "7-Szenarien-Sensitivität"),
            ["RunHydroEconBtn"] = ("Hydro-Economics (EUR/kWh)", "Hydro-Ökonomie (EUR/kWh)"),
            ["RunLakeFillBtn"] = ("Coupled Lake Fill (40 yr)", "Gekoppelte Seeflutung (40 J.)"),
            ["RankWellDispatchBtn"] = ("Rank Well Dispatch", "Brunnen-Effizienz-Ranking"),
            ["ApplyCurtailBtn"] = ("Curtail Bottom 20% (A/B)", "Untere 20% abschalten (A/B)"),
            ["RunEpexDispatchBtn"] = ("EPEX Tariff Dispatch", "EPEX-Stromtarif-Fahrplan"),
            ["RunSulfateTransportBtn"] = ("Sulfate Transport (40 yr)", "Sulfat-/Eisentransport (40 J.)"),
            ["ImportWellsCsvBtn"] = ("Import Wells (CSV)", "Brunnen importieren (CSV)"),
            ["ExportWellsBtn"] = ("Export Wells (CSV/.wel)", "Brunnen exportieren (CSV/.wel)"),
            ["ShowLakeFillBackfillCheck"] = ("Show 3D shore backfill (Verkippung)", "3D-Uferverkippung anzeigen"),

            ["CertTerrainExpander"] = ("Slope Geometry Design (geometry certified, not a stability proof)", "Böschungsgeometrie (Geometrie zertifiziert, kein Standsicherheitsnachweis)"),
            ["CertDirLabel"] = ("Operation", "Betriebsart"),
            ["CertDirCut"] = ("Cut pit (upward slope)", "Tagebau-Einschnitt (Böschung aufwärts)"),
            ["CertDirFill"] = ("Fill dump (downward cone)", "Kippe / Schüttung (Böschung abwärts)"),
            ["CertDirAuto"] = ("Mixed platform (cut + fill)", "Plattform gemischt (Abtrag + Auftrag)"),
            ["CertUndoBtn"] = ("Undo last bake", "Letztes Einbauen rückgängig"),
            ["CertSlopeDegLabel"] = ("Face slope (°)", "Böschung (°)"),
            ["CertBenchHLabel"] = ("Bench height (m)", "Strossenhöhe (m)"),
            ["CertBermWLabel"] = ("Berm width (m)", "Bermenbreite (m)"),
            ["CertRampCheck"] = ("Include R1 haul ramp", "R1-Transportrampe einbauen"),
            ["CertRampGradeLabel"] = ("Ramp grade (%)", "Rampenneigung (%)"),
            ["CertSafetyDistLabel"] = ("Crest setback (m)", "Sicherheitsabstand (m)"),
            ["CertDesignBtn"] = ("Compute slope geometry", "Böschungsgeometrie berechnen"),
            ["CertApplyBtn"] = ("Apply to terrain", "Auf Gelände anwenden"),
            ["CertClearBtn"] = ("Clear overlay", "Overlay löschen"),
            ["CertEmptyText"] = ("Uses Cut/Dump Zone polygon (or pit floor octagon) with TerrainGridTin, TerrainSlopeDesign, TerrainCellVolumes (3D strata) & TerrainSafetyLines. " + DemoLabels.CertifiedSlopeScopeEn, "Nutzt Abbau-/Kipp-Umring (oder Gruben-Achteck) mit TerrainGridTin, TerrainSlopeDesign, TerrainCellVolumes (3D-Schichten) & TerrainSafetyLines. " + DemoLabels.CertifiedSlopeScopeDe),

            ["BaggerExpander"] = ("Excavator Spec", "Bagger-Typ"),
            ["MethodExpander"] = ("Cutting Method", "Abbauverfahren"),
            ["MethodLabel"] = ("Method", "Verfahren"),
            ["Method0"] = ("Full-block parallel (Standard)", "Vollblock parallel (Standard)"),
            ["Method1"] = ("Half-block parallel (Side block)", "Halbblock parallel (Seitenblock)"),
            ["Method2"] = ("Terrace pass while driving (Fixed wheel 90°)", "Strossenschnitt im Fahren (Rad fest 90°)"),
            ["Method3"] = ("Frontal sickle cut (Into slope)", "Frontalschnitt / Kreissichel (in die Böschung)"),
            ["KindLabel"] = ("Cut height vs. crawler level", "Schnittart (Höhe zur Standebene)"),
            ["Kind0"] = ("High cut (Above bench floor)", "Hochschnitt (Material über dem Planum)"),
            ["Kind1"] = ("Deep cut (Below bench floor)", "Tiefschnitt (unter dem Planum)"),
            ["Kind2"] = ("High & Deep cut (Two-pass mode)", "Hoch- und Tiefschnitt (Zweischnittbetrieb)"),
            ["SideLabel"] = ("Slope side along path", "Böschung liegt von der Pfadrichtung aus"),
            ["Side0"] = ("Right (Excavator left of path)", "rechts (Bagger links vom Pfad)"),
            ["Side1"] = ("Left (Excavator right of path)", "links (Bagger rechts vom Pfad)"),
            ["OrderLabel"] = ("Terrace sequence", "Schnittfolge der Terrassen"),
            ["Order0"] = ("Terrace cut (bottom to top)", "Terrassenschnitt (unten nach oben)"),
            ["Order1"] = ("Drop cut (top to bottom)", "Fallschnitt (oben nach unten)"),
            ["SweepFmt"] = ("Total swing arc: {0:F0}°", "Schwenkbereich gesamt: {0:F0}°"),
            ["DepthFmt"] = ("Cut depth (center sickle): {0:F1} m", "Schnitttiefe (Sichel in der Mitte): {0:F1} m"),
            ["BatterFmt"] = ("Working slope batter: {0:F0}°", "Arbeitsböschung: {0:F0}°"),
            ["HighFmt"] = ("Cut height above floor: {0:F0} m", "Schnitthöhe über Planum: {0:F0} m"),
            ["DeepFmt"] = ("Cut depth below floor: {0:F0} m", "Schnitttiefe unter Planum: {0:F0} m"),
            ["SlicesFmt"] = ("Parallel slices: {0:F0}", "Scheiben (Parallelschnitte): {0:F0}"),
            ["TerraceFmt"] = ("Terraces per swing (0 = auto): {0:F0}", "Terrassen je Schwenk (0 = automatisch): {0:F0}"),
            ["BothCheck"] = ("Cut in both swing directions", "in beide Schwenkrichtungen schneiden"),
            ["DumpFallbackCheck"] = ("Dump spoil behind excavator (fallback)", "Abraum hinter dem Bagger verkippen (Fallback)"),
            ["PendelCheck"] = ("Alternate slice direction", "Scheiben pendeln"),

            ["ConveyorExpander"] = ("Conveyor Belt Net & Spreader", "Bandanlage & Absetzer"),
            ["ConveyorEnabledCheck"] = ("Conveyor transport (7.5 m/s) & spreader active", "Bandtransport (7,5 m/s) & Absetzer aktiv"),
            ["DumpModeLabel"] = ("Dumping mode (Spreader)", "Verkippungsart (Absetzer)"),
            ["DumpMode0"] = ("Low dump (below bench into pit)", "Tiefschüttung (unter Planum in die Grube)"),
            ["DumpMode1"] = ("High dump (above bench / recultivation)", "Hochschüttung (über Planum / Rekultivierung)"),
            ["DumpMode2"] = ("Fan slewing dump along BSW", "Schwenkbetrieb (Fächerkippe entlang BSW)"),
            ["DumpLiftFmt"] = ("Target lift relative to BSW level: {0:F0} m", "Zielniveau relativ zum BSW-Planum: {0:F0} m"),
            ["DumpArcFmt"] = ("Spreader swing arc: ±{0:F0}°", "Absetzer-Schwenkwinkel: ±{0:F0}°"),
            ["DumpSideCheck"] = ("Discharge right of dump bench", "Abwurf rechts von der Kippstrosse"),
            ["ShiftConveyorBtn"] = ("Shift dump belt (+30 m)", "Bandrücken (+30 m)"),
            ["ClearDumpBtn"] = ("Clear dump line", "Kippstrosse löschen"),

            ["PathExpander"] = ("Path / Execute", "Pfad / Ausführen"),
            ["ExecuteBtn"] = ("Execute", "Ausführen"),
            ["StopBtn"] = ("Stop", "Stopp"),
            ["UndoBtn"] = ("Undo point", "Letzter Punkt weg"),
            ["ClearPathBtn"] = ("Clear path", "Pfad löschen"),
            ["PathInit"] = ("Mark Path mode: place points along bench crest.", "Modus „Pfad markieren“: Punkte entlang der Böschung setzen."),

            ["TravelExpander"] = ("Undercarriage & Time", "Fahrwerk & Zeit"),
            ["MaxSlopeFmt"] = ("Max drivable grade: {0:F0}° (1:10 ≈ 6°)", "max. befahrbare Steigung: {0:F0}° (1:10 ≈ 6°)"),
            ["MinRadiusFmt"] = ("Min turning radius: {0:F0} m", "min. Kurvenradius: {0:F0} m"),
            ["TimeScaleFmt"] = ("Time-lapse: x{0:F0} (real: 2–10 m/min)", "Zeitraffer: x{0:F0} (echt: 2–10 m/min Fahrt)"),
            ["TimelapseCheck"] = ("Time-lapse drive with chase camera", "Fahrt im Zeitraffer mit Verfolgerkamera"),
            ["TimelapseDurFmt"] = ("Full drive in {0:F0} s", "ganze Fahrt in {0:F0} s"),

            ["CamExpander"] = ("Camera", "Kamera"),
            ["CamOverview"] = ("Overview", "Übersicht"),
            ["CamPit"] = ("Pit", "Grube"),
            ["CamBagger"] = ("Excavator (F)", "Bagger (F)"),
            ["CamTop"] = ("Top-down", "Draufsicht"),
            ["FollowCheck"] = ("Follow excavator", "Bagger folgen"),
            ["CamHelp"] = ("LMB: orbit · RMB/MMB: pan · Wheel: zoom · WASD/QE: move · F: focus", "Linke Maus: drehen · Rechte/mittlere: verschieben · Rad: Zoom · WASD/QE: bewegen · F: Bagger"),

            ["StatsExpander"] = ("Material Statistics & Telemetry", "Material-Statistik & Telemetrie"),

            ["BookmarkOverview"] = ("Overview", "Übersicht"),
            ["BookmarkBagger1"] = ("Bagger 1", "Bagger 1"),
            ["BookmarkBagger2"] = ("Bagger 2", "Bagger 2"),
            ["BookmarkAbsetzer1"] = ("Absetzer 1", "Absetzer 1"),
            ["BookmarkBandverteiler"] = ("Distributor", "Bandverteiler"),
            ["BookmarkDeepestPit"] = ("Deepest Pit", "Tiefster Punkt"),
            ["LegendBtn"] = ("Legend", "Legende"),
            ["LegendTitle"] = ("GEOLOGY, QUALITY & OVERLAY LEGEND", "GEOLOGIE-, QUALITÄTS- & OVERLAY-LEGENDE"),
            ["LegendLoess"] = ("Topsoil / Loess", "Mutterboden / Löss"),
            ["LegendSand"] = ("Sand / Gravel", "Sand / Kies"),
            ["LegendClay"] = ("Clay / Silt / Parting", "Ton / Schluff / Zwischenmittel"),
            ["LegendCoal"] = ("Hauptflöz Lignite", "Hauptflöz Braunkohle"),
            ["LegendHigh"] = ("HighGrade Coal", "Kohle HighGrade"),
            ["LegendStd"] = ("Standard Coal", "Kohle Standard"),
            ["LegendLow"] = ("LowGrade / Waste", "Kohle LowGrade / Abfall"),
            ["LegendWaterTable"] = ("Darcy Water Table / Phreatic (NON-CERTIFIED / synthetic)", "Darcy-Grundwasserspiegel (NICHT ZERTIFIZIERT / synthetisch)"),
            ["LegendDrawdown"] = ("Drawdown / Slip Surface", "Absenkung / Gleitfläche"),
            ["LegendPitLake"] = ("Post-Mining Pit Lake", "Restsee (Rekultivierung)"),

            ["EgoExpander"] = ("Ego Mode (Direct Excavator Control)", "Ego-Modus (Direkte Baggersteuerung)"),
            ["EgoTakeOverBtn"] = ("Take Over (Cab)", "Übernehmen (Kabine)"),
            ["EgoReleaseBtn"] = ("Release to Auto (Esc)", "An Auto übergeben (Esc)"),
            ["EgoCameraBtnFmt"] = ("Camera: {0} (C)", "Kamera: {0} (C)"),
            ["EgoWheelOnBtn"] = ("Wheel: ON (Space)", "Schaufelrad: AN (Leertaste)"),
            ["EgoWheelOffBtn"] = ("Wheel: OFF (Space)", "Schaufelrad: AUS (Leertaste)"),
            ["EgoFunSpeedLabelFmt"] = ("Fun-speed time scale (time only): {0:F0}x", "Zeitraffer-Faktor (nur Zeit): {0:F0}x"),
            ["EgoIgnoreBreakdownsCheck"] = ("Ignore breakdowns while driving", "Störungen beim Selbstfahren ignorieren"),
            ["EgoReallyFunCheck"] = ("REALLY Fun Mode (no limits: drive & dig anywhere, no belt)", "REALLY Fun Mode (keine Limits: überall fahren & baggern, ohne Band)"),
            ["EgoKeyHint"] = ("W/S: drive · A/D: steer · ←/→: slew · ↑/↓: boom · Space: wheel · Shift: half rate · Mouse drag/wheel: look & zoom · C: camera · Esc: release", "W/S: Fahren · A/D: Lenken · ←/→: Schwenken · ↑/↓: Ausleger · Leertaste: Rad · Shift: halbe Geschw. · Maus ziehen/Rad: Kamera drehen & zoomen · C: Kamera · Esc: Freigeben"),
        };

        public static string Get(string key, UiLanguage? lang = null)
        {
            UiLanguage target = lang ?? Current;
            if (Table.TryGetValue(key, out var pair))
                return target == UiLanguage.De ? pair.De : pair.En;
            return key;
        }

        public static string Format(string key, params object[] args)
            => string.Format(CultureInfo.CurrentCulture, Get(key), args);

        public static IReadOnlyList<string> ValidateCompleteness()
        {
            var missing = new List<string>();
            if (Table.Count == 0) {
                missing.Add("<empty>");
                return missing;
            }
            foreach (var kv in Table) {
                if (string.IsNullOrWhiteSpace(kv.Value.En)) missing.Add($"{kv.Key}:En");
                if (string.IsNullOrWhiteSpace(kv.Value.De)) missing.Add($"{kv.Key}:De");
            }
            return missing;
        }
    }

    /// <summary> Wording of claims the demo may make. One place, so the UI, the MCP tools and the tests say the same thing. </summary>
    public static class DemoLabels
    {
        /// <summary> Seam shift assumed by the sensitivity study of <see cref="SliceOptimizer"/> (uniform in +/- this many metres). </summary>
        public const double SensitivityShiftM = 6.0;

        public const string CertifiedSlopeScopeEn =
            "Geometry certified only: every slope triangle is verified exactly to be no steeper than the specified face angle, and the composite surface lies within the stated tolerance of the ideal cut/fill surface. "
            + "This is not a geotechnical stability proof: strength, groundwater and failure mechanisms are not assessed.";

        public const string CertifiedSlopeScopeDe =
            "Nur die Geometrie ist zertifiziert: jedes Böschungsdreieck ist exakt als nicht steiler als der vorgegebene Böschungswinkel geprüft, und die Gesamtfläche liegt innerhalb der angegebenen Toleranz um die ideale Abtrags-/Auftragsfläche. "
            + "Das ist kein geotechnischer Standsicherheitsnachweis: Scherfestigkeit, Grundwasser und Versagensmechanismen werden nicht bewertet.";

        public const string SensitivityStudyEn =
            "Sensitivity study, not a calibrated uncertainty: 25 draws of a seam shift assumed uniform within +/-6 m; P10/P50/P90 are percentiles of those draws only.";

        public const string SensitivityStudyDe =
            "Sensitivitätsstudie, keine kalibrierte Unsicherheit: 25 Ziehungen einer angenommenen, gleichverteilten Flözverschiebung von +/-6 m; P10/P50/P90 sind nur Perzentile dieser Ziehungen.";
    }

    /// <summary>
    /// Face advance and dump bench cycle as a parameterised model (owner's calculation of 2026-12-14; NOT a source: the equipment classes are published, the rest are explicit assumptions).
    /// Published: bucket-wheel excavator classes of 100,000, 200,000 and 240,000 m3 per day at the Rhenish mines. Assumed, with the ranges the owner gave: slice height 15 to 30 m,
    /// utilisation 70 to 85 %, swell 1.25 to 1.35, dump strip 25 m high and 60 m wide (limited by the spreader's reach). Bench length (330 m) and the advance per pass (6 m) are the demo's own geometry.
    /// </summary>
    public sealed class FaceAdvanceModel
    {
        /// <summary> Sets the cut geometry of <paramref name="o"/> from the model: the slice height is the window (High: HighWindow, Deep: DeepWindow, both: HighWindow = slice minus DeepWindow) and the advance per pass is the cut depth. </summary>
        public void ApplyTo(MiningOptions o)
        {
            if (o == null) return;
            if (o.Kind == CutKind.High) o.HighWindow = (float)SliceHeightM;
            else if (o.Kind == CutKind.Deep) o.DeepWindow = (float)SliceHeightM;
            else o.HighWindow = (float)Math.Max(1.0, SliceHeightM - o.DeepWindow);
            o.CutDepth = (float)AdvancePerPassM;
        }
        /// <summary> Machine travel the model implies per Mm3 of bank volume: one pass of the whole bench length per <see cref="VolumePerPassM3"/> (km per Mm3). </summary>
        public double ModelTravelKmPerMm3 => BenchLengthM / 1000.0 / VolumePerPassM3 * 1e6;
        public double BenchLengthM { get; set; } = 330.0;
        public double AdvancePerPassM { get; set; } = 6.0;
        /// <summary> range 15 to 30 m </summary>
        public double SliceHeightM { get; set; } = 20.0;
        /// <summary> bank m3 per day: 100,000, 200,000 or 240,000 (published classes) </summary>
        public double NominalBankM3PerDay { get; set; } = 200_000.0;
        /// <summary> range 0.70 to 0.85 </summary>
        public double Utilisation { get; set; } = 0.80;
        /// <summary> range 1.25 to 1.35 (the demo's spreader and belt books use the fixed 1.25, the lower end) </summary>
        public double Swell { get; set; } = 1.30;
        public double DumpHeightM { get; set; } = 25.0;
        public double DumpWidthM { get; set; } = 60.0;

        public double VolumePerPassM3 => BenchLengthM * AdvancePerPassM * SliceHeightM;
        public double BankPerMetreOfBenchM3 => AdvancePerPassM * SliceHeightM;
        public double EffectiveBankM3PerDay => NominalBankM3PerDay * Utilisation;
        public double PassesPerDay => EffectiveBankM3PerDay / VolumePerPassM3;
        public double HoursPerPass => 24.0 / PassesPerDay;
        public double AdvanceMPerDay => PassesPerDay * AdvancePerPassM;
        /// <summary> metres driven along the bench per day (every pass drives the whole bench length once) </summary>
        public double TravelKmPerDay => PassesPerDay * BenchLengthM / 1000.0;
        public double LooseM3PerPass => VolumePerPassM3 * Swell;
        public double DumpStripCapacityLooseM3 => BenchLengthM * DumpHeightM * DumpWidthM;
        public double DaysToFillDumpStrip => DumpStripCapacityLooseM3 / (EffectiveBankM3PerDay * Swell);
        public double PassesToFillDumpStrip => DumpStripCapacityLooseM3 / LooseM3PerPass;

        /// <summary> Metres of bench driven per day that this model predicts for a machine that really delivers <paramref name="bankM3PerDay"/>, given the volume per metre the demo's own cut geometry gives. </summary>
        public static double TravelKmPerDayFor(double bankM3PerDay, double bankM3PerMetreOfBench) => bankM3PerMetreOfBench > 0 ? bankM3PerDay / bankM3PerMetreOfBench / 1000.0 : 0.0;
    }

    /// <summary> One broken physical invariant found by <see cref="MineInvariants"/>. </summary>
    public readonly struct InvariantViolation
    {
        public readonly string Id; public readonly string Message;
        public InvariantViolation(string id, string message) { Id = id; Message = message; }
        public override string ToString() => Id + ": " + Message;
    }

    /// <summary>
    /// The physical invariants of the mine model (design note MINE_DIGITAL_TWIN section 16). The enforcement sits where the state changes (a refused travel step, an interlock, a clipped cut);
    /// this class is the independent check of the result: one method per invariant, each returning null or the first violation, so a test can break exactly one rule.
    /// Not certified: the limits are the sourced or assumed values named in the design note.
    /// </summary>
    public static class MineInvariants
    {
        /// <summary>
        /// I3: no undercut or overhang in the terrain. Enforced in the dig itself (<see cref="ExactDigWorld"/> refuses a cut whose result would leave ground hanging over it; the height-field
        /// dig cannot make one); this is the independent state check of every chunk built so far (<see cref="ExactDigWorld.WorldOverhangColumns"/>, columns whose vertical line crosses the solid more than once).
        /// </summary>
        public static string NoOverhang(DgmTileStore store)
        {
            if (store?.ExactWorld == null) return null;
            int n = store.ExactWorld.WorldOverhangColumns();
            return n == 0 ? null : $"{n} 1 m2 columns of the terrain have empty space under ground";
        }

        /// <summary> Runs every check; <paramref name="hours"/> is the simulated time the machines have run. </summary>
        public static List<InvariantViolation> Check(AutoMineCoordinator coord, DgmTileStore store, ConveyorNetwork net, double hours)
        {
            var list = new List<InvariantViolation>();
            void Add(string id, string msg) { if (msg != null) list.Add(new InvariantViolation(id, msg)); }
            Add("I1", CrawlerGrade(coord) ?? CrawlerGradeOnTheGround(coord, store));
            Add("I1", SpreaderCrawlerGrade(coord));
            Add("I2", BeltGeometry(net, store));
            Add("I2b", BridgeIncline(net, store));
            Add("I9", RoadAndRampEarthwork(coord, store));
            Add("I4", MassConservation(coord, store, net));
            Add("I5", Capacity(coord, hours));
            Add("I6", StandOnPlanum(coord));
            Add("I7", FiniteNonNegative(store));
            Add("I8", SpoilPlaced(coord));
            Add("I3", NoOverhang(store));
            return list;
        }

        /// <summary> I1: no machine drove steeper than the spec limit (grade and cross slope) and no step was taken that broke it. </summary>
        public static string CrawlerGrade(AutoMineCoordinator coord)
        {
            foreach (var u in coord.Excavators) {
                double lim = (u.Spec?.MaxTravelGradeDeg ?? 3.18) + TerrainPlanner.GradeToleranceDeg;
                double crossLim = (u.Spec?.MaxTravelCrossSlopeDeg ?? u.Spec?.MaxTravelGradeDeg ?? 3.18) + TerrainPlanner.GradeToleranceDeg;
                if (u.GradeViolations > 0 || u.MaxCrawlerGradeDeg > lim) return $"{u.Id}: grade {u.MaxCrawlerGradeDeg:F2} deg, {u.GradeViolations} violations (limit {lim:F2})";
                if (u.MaxCrossSlopeDeg > crossLim) return $"{u.Id}: cross slope {u.MaxCrossSlopeDeg:F2} deg (limit {crossLim:F2})";
            }
            return null;
        }

        /// <summary>
        /// I1 independent of the machine's own bookkeeping: the grade of the path the machine has just driven, measured on the terrain as it is now (every pair of positions 0.5 to 1 baseline apart).
        /// Weak point: ground changed behind the machine after it passed (belt grading, dozers) shows here too.
        /// </summary>
        public static string CrawlerGradeOnTheGround(AutoMineCoordinator coord, DgmTileStore store) => CrawlerGradeOnTheGround(coord.Excavators, store);
        public static string CrawlerGradeOnTheGround(AutoExcavatorUnit unit, DgmTileStore store) => CrawlerGradeOnTheGround(new[] { unit }, store);
        static string CrawlerGradeOnTheGround(IEnumerable<AutoExcavatorUnit> units, DgmTileStore store)
        {
            foreach (var u in units) {
                double lim = (u.Spec?.MaxTravelGradeDeg ?? 3.18) + TerrainPlanner.GradeToleranceDeg;
                var t = u.RecentTravel;
                double baseline = TerrainPlanner.GradeBaselineM;
                for (int i = 0; i < t.Count; ++i)
                    for (int j = i + 1; j < t.Count; ++j) {
                        double ds = t[j].arc - t[i].arc;
                        if (ds < baseline * 0.5 || ds > baseline + 1e-9) continue;
                        double g = Math.Atan(Math.Abs(store.SampleHeight(t[j].pos.X, t[j].pos.Y) - store.SampleHeight(t[i].pos.X, t[i].pos.Y)) / ds) * 180.0 / Math.PI;
                        if (g > lim) return $"{u.Id}: {g:F2} deg over {ds:F1} m on the ground it has just driven (limit {lim:F2})";
                    }
            }
            return null;
        }

        /// <summary> I1 for the spreaders: the BSW rail and the crawler path were never driven steeper than <see cref="SpreaderAgent.CrawlerGradeLimitDeg"/> (measured on the ground between poses over <see cref="SpreaderAgent.CrawlerGradeBaselineM"/> or more). </summary>
        public static string SpreaderCrawlerGrade(AutoMineCoordinator coord)
        {
            double lim = SpreaderAgent.CrawlerGradeLimitDeg;
            foreach (var (sid, _, agent, _) in coord.Spreaders)
                if (agent.MaxBswGradeDeg > lim || agent.MaxCrawlerPathGradeDeg > lim)
                    return $"{sid}: BSW grade {agent.MaxBswGradeDeg:F2} deg, crawler path grade {agent.MaxCrawlerPathGradeDeg:F2} deg (limit {lim:F2})";
            return null;
        }

        /// <summary> I2: every belt line is within the belt grade limit and starts and ends at its nodes. </summary>
        public static string BeltGeometry(ConveyorNetwork net, DgmTileStore store)
        {
            double limit = TerrainPlanner.BeltMaxGradeDeg + TerrainPlanner.GradeToleranceDeg;
            foreach (var seg in net.Segments) {
                if (!ConveyorNetwork.IsGroundBelt(seg)) continue;
                double g = TerrainPlanner.MaxGradeDeg(store, seg.Points);
                if (g > limit) return $"{seg.Name}: incline {g:F1} deg (limit {limit:F1})";
                if (Vector2.Distance(seg.Points[0], seg.From.Position) > 1f) return $"{seg.Name}: start gap {Vector2.Distance(seg.Points[0], seg.From.Position):F1} m";
                // a belt into a BSW node ends at the start of that spreader's dump bench (the BSW itself runs along the bench), every other belt ends at its node
                Vector2 expectEnd = seg.To.Position;
                foreach (var kv in net.BswBySpreaderId)
                    if (kv.Value == seg.To && net.DumpBenchBySpreaderId.TryGetValue(kv.Key, out var bench) && bench.Points.Count > 0) expectEnd = bench.Points[0];
                if (Vector2.Distance(seg.Points[seg.Points.Count - 1], expectEnd) > 1f) return $"{seg.Name}: end gap {Vector2.Distance(seg.Points[seg.Points.Count - 1], expectEnd):F1} m";
            }
            foreach (var kv in net.DumpBenchBySpreaderId)   // the dump benches are no registered lines (no belt ground): checked here at the belt limit all the same
                if (kv.Value.Points != null && kv.Value.Points.Count >= 2) {
                    double gb = TerrainPlanner.MaxGradeDeg(store, kv.Value.Points);
                    if (gb > limit) return $"{kv.Value.Name}: dump bench incline {gb:F1} deg (limit {limit:F1})";
                }
            string unrepaired = store.FirstUnrepairedLine();   // a registered line (also a dump bench) that a repair could not bring under the limit
            if (unrepaired != null) return "belt line above its limit after the repairs: " + unrepaired;
            return null;
        }

        /// <summary>
        /// I2b: the bridges that machines carry (BSW to spreader, loader bridge) are within the belt incline limit between the ground heights under their ends.
        /// Their ends follow the machines, so only the machine moves can enforce it; this is the independent check.
        /// </summary>
        public static string BridgeIncline(ConveyorNetwork net, DgmTileStore store)
        {
            double tan = Math.Tan((TerrainPlanner.BeltMaxGradeDeg + TerrainPlanner.GradeToleranceDeg) * Math.PI / 180.0);
            foreach (var seg in net.Segments) {
                if (seg.From == seg.To && !seg.Name.StartsWith("Beladegeraet")) continue;
                if (!(seg.Name.StartsWith("Beladegeraet") || seg.Name.StartsWith("BSW ->")) || seg.Points == null || seg.Points.Count < 2) continue;
                Vector2 a = seg.Points[0], b = seg.Points[seg.Points.Count - 1];
                double len = Vector2.Distance(a, b);
                if (len < 1.0) continue;
                double dz = Math.Abs(store.SampleHeight(a.X, a.Y) - store.SampleHeight(b.X, b.Y));
                if (dz / len > tan) return $"{seg.Name}: height difference {dz:F1} m over {len:F1} m";
            }
            return null;
        }

        /// <summary>
        /// I9: roads and ramps stay within their earthwork caps (the planner refuses a design above the cap; a 1.5 factor allows for estimate against what was really graded). Their grade is I1
        /// (what was driven) and the planner contract (what was designed).
        /// </summary>
        public static string RoadAndRampEarthwork(AutoMineCoordinator coord, DgmTileStore store)
        {
            int roads = 0, ramps = 0;
            foreach (var u in coord.Excavators) { roads += u.AccessRoadsBuilt; ramps += u.RampsBuilt; }
            if (store.EarthworkBySource.TryGetValue("road", out var r) && r.cut + r.fill > roads * TerrainPlanner.MaxRoadEarthworkM3 * 1.5 + 1.0) return $"road earthwork {r.cut + r.fill:F0} m3 for {roads} roads";
            if (store.EarthworkBySource.TryGetValue("ramp", out var m) && m.cut + m.fill > ramps * TerrainPlanner.MaxRampEarthworkM3 * 1.5 + 1.0) return $"ramp earthwork {m.cut + m.fill:F0} m3 for {ramps} ramps";
            return null;
        }

        /// <summary> I4: the belt, spreader, dump and coal books close, and nothing was booked as an unplaced deviation. </summary>
        public static string MassConservation(AutoMineCoordinator coord, DgmTileStore store, ConveyorNetwork net)
        {
            var rep = MassBalanceReport.Build(store, net, System.Linq.Enumerable.Select(coord.Spreaders, x => x.agent), coord.RunBaseline);
            if (!rep.Closes()) return "the material books do not close";
            return null;
        }

        /// <summary> I5: no excavator dug more than nameplate capacity times the time it ran (a step of reserve allowed). </summary>
        public static string Capacity(AutoMineCoordinator coord, double hours)
        {
            foreach (var u in coord.Excavators) {
                if (u.Spec == null || u.Spec.CapacityLooseM3PerHour <= 0) continue;
                double bound = u.Spec.CapacityLooseM3PerHour / SpreaderAgent.SwellFactor * hours * 1.02 + u.Spec.CapacityLooseM3PerHour / SpreaderAgent.SwellFactor * 0.05;
                if (u.ExcavatedBankM3 > bound) return $"{u.Id}: dug {u.ExcavatedBankM3:F0} bank m3, nameplate bound {bound:F0}";
            }
            return null;
        }

        /// <summary> I6: every Auto-mode station started on a planum (height range under the footprint within <see cref="AutoExcavatorUnit.StandRangeLimitM"/>). Skips units currently in <see cref="ControlMode.Manual"/>. </summary>
        public static string StandOnPlanum(AutoMineCoordinator coord)
        {
            foreach (var u in coord.Excavators)
                if (u.ControlMode != ControlMode.Manual && u.MaxStandRangeM > AutoExcavatorUnit.StandRangeLimitM + 1e-6) return $"{u.Id}: stand range {u.MaxStandRangeM:F2} m";
            return null;
        }

        /// <summary> I7: heights are finite and the volume books are not negative. </summary>
        public static string FiniteNonNegative(DgmTileStore store)
        {
            double w = store.WidthMetres, h = store.HeightMetres;
            for (double y = 5.0; y < h; y += 97.0)
                for (double x = 5.0; x < w; x += 97.0)
                    if (!float.IsFinite(store.SampleHeight(x, y))) return "a height is not finite";
            foreach (double v in new[] { store.EarthworkCutM3, store.EarthworkFillM3, store.SpoilLooseM3, store.RemovedWithoutBeltM3, store.ExcavatedM3 })
                if (!double.IsFinite(v) || v < 0.0) return "a volume book is negative or not finite";
            foreach (double v in store.RemovedByClass) if (v < 0.0 || double.IsNaN(v)) return "removed volume is negative";
            return null;
        }

        /// <summary> I8: what the spreaders booked as dumped is what the terrain received (rounding only). </summary>
        public static string SpoilPlaced(AutoMineCoordinator coord)
        {
            foreach (var (id, _, agent, _) in coord.Spreaders) {
                double dev = Math.Abs(agent.DumpDeviationLooseM3);
                if (dev > 0.02 * Math.Max(1.0, agent.DumpedLooseM3)) return $"{id}: dumped {agent.DumpedLooseM3:F0}, deviation {agent.DumpDeviationLooseM3:F0} loose m3";
            }
            return null;
        }
    }
}
