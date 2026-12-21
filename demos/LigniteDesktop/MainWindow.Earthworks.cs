using System;
using System.IO;
using System.Linq;
using System.Text.Json;
using System.Text.Json.Nodes;
using System.Threading.Tasks;

namespace LigniteDesktop
{
    public partial class MainWindow
    {
        EarthworksSliceReport _lastEarthworksSlice;
        EarthworksOverlayMode _earthworksOverlayMode = EarthworksOverlayMode.PlannedVsActual;

        async Task<McpToolResult> ExecuteEvaluateEarthworksSliceMcpToolAsync(JsonObject args)
        {
            if (_store == null) return new McpToolResult { Text = "Terrain not loaded yet.", IsError = true };
            if (!McpArgValidation.TryGetOptionalFiniteDouble(args, "cellM", 50.0, out double cellM, out string err)
                || !McpArgValidation.TryGetOptionalFiniteDouble(args, "benchHeightM", 25.0, out double benchH, out err)
                || !McpArgValidation.TryGetOptionalInt(args, "benchCount", 3, out int benchCount, out err)
                || !McpArgValidation.TryGetOptionalFiniteDouble(args, "batterDeg", 26.0, out double batterDeg, out err)
                || !McpArgValidation.TryGetOptionalFiniteDouble(args, "bermWidthM", 0.0, out double bermW, out err)
                || !McpArgValidation.TryGetOptionalFiniteDouble(args, "finalWallBermM", 0.0, out double finalBermW, out err)
                || !McpArgValidation.TryGetOptionalFiniteDouble(args, "miningDirectionDeg", 0.0, out double dirDeg, out err)
                || !McpArgValidation.TryGetNullableFiniteDouble(args, "floorZ", out double? floorZOpt, out err)
                || !McpArgValidation.TryGetOptionalFiniteDouble(args, "periodCutBudgetM3", 0.0, out double budgetM3, out err)
                || !McpArgValidation.TryGetOptionalFiniteDouble(args, "noiseBandM", 0.7, out double noiseBandM, out err)
                || !McpArgValidation.TryGetOptionalFiniteDouble(args, "vegThresholdM", 2.0, out double vegThrM, out err)
                || !McpArgValidation.TryGetOptionalBool(args, "useCopernicusComparison", false, out bool useCop, out err)
                || !McpArgValidation.TryGetOptionalBool(args, "showDesignSurface", true, out bool showDesign, out err)
                || !McpArgValidation.TryGetOptionalBool(args, "showPushbackPhases", true, out bool showPush, out err)
                || !McpArgValidation.TryGetOptionalBool(args, "showRadarOverlay", true, out bool showRadar, out err)
                || !McpArgValidation.TryGetOptionalString(args, "overlayMode", "PlannedVsActual", out string modeStr, out err))
                return new McpToolResult { Text = err, IsError = true };

            if (!Enum.TryParse<EarthworksOverlayMode>(modeStr ?? "PlannedVsActual", true, out EarthworksOverlayMode mode)
                || !Enum.IsDefined(typeof(EarthworksOverlayMode), mode))
                return new McpToolResult { Text = $"Invalid overlayMode '{modeStr}'. Allowed: ChangeClass, SignedDelta, PlannedVsActual.", IsError = true };

            var copy = CloneLiveStore();
            if (copy == null) return new McpToolResult { Text = "Terrain snapshot failed.", IsError = true };

            Func<double, double, double> epochE2 = null;
            string e2Name = "none";
            if (useCop) {
                try {
                    CopernicusDem.Utm32ToLonLat(copy.OriginEasting + copy.WidthMetres * 0.5, copy.OriginNorthing + copy.HeightMetres * 0.5, out double lon, out double lat);
                    var dem = await CopernicusDem.DownloadAsync(lon, lat);
                    if (dem != null) {
                        epochE2 = (x, y) => dem.SampleUtm(copy.OriginEasting + x, copy.OriginNorthing + y);
                        e2Name = "Copernicus_GLO30";
                    }
                } catch (Exception ex) {
                    return new McpToolResult { Text = "Failed to load comparison epoch: " + ex.Message, IsError = true };
                }
            }

            var opts = new EarthworksSliceOptions {
                EpochE0Name = "LoadedTerrain_E0",
                EpochE2Name = e2Name,
                CellM = Math.Clamp(cellM, 10.0, 500.0),
                BenchHeightM = Math.Clamp(benchH, 5.0, 50.0),
                BenchCount = Math.Clamp(benchCount, 1, 10),
                BatterDeg = Math.Clamp(batterDeg, 10.0, 70.0),
                BermWidthM = Math.Max(0.0, bermW),
                FinalWallBermM = Math.Max(0.0, finalBermW),
                MiningDirectionDeg = dirDeg,
                FloorZ = floorZOpt ?? double.NaN,
                PeriodCutBudgetM3 = Math.Max(0.0, budgetM3),
                NoiseBandM = Math.Max(0.0, noiseBandM),
                VegBuildingThresholdM = Math.Max(0.1, vegThrM),
                OverlayMode = mode,
                BuildOverlays = true
            };

            EarthworksSliceReport rep;
            try {
                rep = await Task.Run(() => EarthworksSliceRunner.Evaluate(
                    (x, y) => copy.SampleHeight(x, y),
                    0.0, 0.0, copy.WidthMetres, copy.HeightMetres, opts, epochE2));
            } catch (Exception ex) when (ex is ArgumentException || ex is InvalidOperationException) {
                return new McpToolResult { Text = ex.Message, IsError = true };
            }

            _lastEarthworksSlice = rep;
            _earthworksOverlayMode = mode;
            Viewport.SetDesignSurface(rep.DesignSurfaceOverlay);
            Viewport.SetPushbackPhases(rep.PushbackPhasesOverlay);
            Viewport.SetRadarOverlay(rep.RadarOverlay);
            Viewport.ShowDesignSurface = showDesign && rep.DesignSurfaceOverlay?.Indices.Length > 0;
            Viewport.ShowPushbackPhases = showPush && rep.PushbackPhasesOverlay?.Indices.Length > 0;
            Viewport.ShowRadarOverlay = showRadar && rep.RadarOverlay?.Indices.Length > 0;
            Say(rep.Summary());

            return new McpToolResult {
                Text = JsonSerializer.Serialize(new {
                    certified = rep.Certified,
                    nonCertified = rep.NonCertified,
                    syntheticGeology = rep.SyntheticGeology,
                    disclaimer = rep.Disclaimer,
                    summary = rep.Summary(),
                    rep.Nx,
                    rep.Ny,
                    rep.CellM,
                    rep.DesignName,
                    rep.DesignFloorZ,
                    rep.DesignOk,
                    rep.DesignIssues,
                    rep.PlannedCutM3,
                    rep.PlannedFillM3,
                    rep.PlannedNetM3,
                    rep.PushbackCount,
                    rep.PushbackTotalCutM3,
                    rep.PushbackAllClosureFeasible,
                    phases = rep.Phases,
                    rep.HasActualEpoch,
                    rep.EpochE0Name,
                    rep.EpochE2Name,
                    rep.ActualCutM3,
                    rep.ActualFillM3,
                    rep.ActualNetM3,
                    rep.RadarThresholdM,
                    rep.RadarMaskedFraction,
                    rep.RadarStableP5M,
                    rep.RadarStableP95M,
                    rep.RadarStableP95AbsM,
                    rep.RadarVerdict,
                    plannedVsActualCutIoU = double.IsFinite(rep.PlannedVsActualCutIoU) ? rep.PlannedVsActualCutIoU : (double?)null,
                    overlayMode = mode.ToString(),
                    showDesignSurface = Viewport.ShowDesignSurface,
                    showPushbackPhases = Viewport.ShowPushbackPhases,
                    showRadarOverlay = Viewport.ShowRadarOverlay,
                    rep.OverlayBuildMs,
                    rep.TotalMs
                }, MetricsJson)
            };
        }

        McpToolResult ExecuteSetEarthworksOverlayTool(JsonObject args)
        {
            if (args["overlayMode"] != null) {
                if (!McpArgValidation.TryGetString(args, "overlayMode", out string modeStr, out string modeErr))
                    return new McpToolResult { Text = modeErr, IsError = true };
                if (!Enum.TryParse<EarthworksOverlayMode>(modeStr, true, out EarthworksOverlayMode mode)
                    || !Enum.IsDefined(typeof(EarthworksOverlayMode), mode))
                    return new McpToolResult { Text = $"Invalid overlayMode '{modeStr}'. Allowed: ChangeClass, SignedDelta, PlannedVsActual.", IsError = true };
                _earthworksOverlayMode = mode;
                if (_lastEarthworksSlice?.RadarResult != null && _store != null) {
                    var rep = _lastEarthworksSlice;
                    var e0Grid = new double[rep.Nx * rep.Ny];
                    for (int iy = 0; iy < rep.Ny; ++iy) {
                        double cy = rep.Y0 + (iy + 0.5) * rep.CellM;
                        int row = iy * rep.Nx;
                        for (int ix = 0; ix < rep.Nx; ++ix)
                            e0Grid[row + ix] = _store.SampleHeight(rep.X0 + (ix + 0.5) * rep.CellM, cy);
                    }
                    var radarOv = EarthworksSliceRunner.BuildRadarOverlay(rep.RadarResult, rep.PlannedCutFill, e0Grid, mode);
                    Viewport.SetRadarOverlay(radarOv);
                }
            }
            if (args["showDesignSurface"] != null) Viewport.ShowDesignSurface = args["showDesignSurface"].GetValue<bool>();
            if (args["showPushbackPhases"] != null) Viewport.ShowPushbackPhases = args["showPushbackPhases"].GetValue<bool>();
            if (args["showRadarOverlay"] != null) Viewport.ShowRadarOverlay = args["showRadarOverlay"].GetValue<bool>();

            return new McpToolResult {
                Text = JsonSerializer.Serialize(new {
                    hasSlice = _lastEarthworksSlice != null,
                    nonCertified = true,
                    syntheticGeology = true,
                    showDesignSurface = Viewport.ShowDesignSurface,
                    showPushbackPhases = Viewport.ShowPushbackPhases,
                    showRadarOverlay = Viewport.ShowRadarOverlay,
                    overlayMode = _earthworksOverlayMode.ToString()
                }, MetricsJson)
            };
        }
    }
}
