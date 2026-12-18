using System;
using System.Collections.Generic;
using System.Globalization;
using System.Linq;
using System.Text.Json;
using System.Text.Json.Nodes;
using System.Threading.Tasks;
using System.Windows;

namespace LigniteDesktop
{
    /// <summary> Survey reconciliation (issue 2958): the as-mined ground against the planned strips by exact Boolean, per period and per height band; button and MCP tool <c>reconcile_survey</c> </summary>
    public partial class MainWindow
    {
        SurveyPlan _surveyPlan;
        (double over, double under)? _surveyPrev;
        bool _surveyRunning;

        /// <summary> from <see cref="InstallStore"/>: every applied cut of this ground adds its nominal strip to the plan </summary>
        void SurveyOnStoreInstalled()
        {
            _surveyPrev = null;
            if (_store?.Original == null) { _surveyPlan = null; return; }
            var plan = new SurveyPlan(_store.Original);
            _surveyPlan = plan;
            _store.DigLogged += plan.AddCut;
        }

        /// <summary> one reconciliation of the cumulative plan against the ground now; the period is what changed since the last call </summary>
        async Task<(SurveyReport report, double periodOver, double periodUnder, int strips)> RunSurveyAsync()
        {
            DgmTileStore snapshot; SurveyPlan plan;
            using (AcquireSimExclusive()) { snapshot = _store?.Clone(); plan = _surveyPlan?.Snapshot(); }
            if (snapshot == null || plan == null || plan.Cuts == 0) return (null, 0, 0, 0);
            var bands = new List<(string name, double lo, double hi)>();
            double zLo = double.MaxValue, zHi = double.MinValue;
            foreach (var r in snapshot.DigLog) if (!r.Refused) { zLo = Math.Min(zLo, r.FloorZ); zHi = Math.Max(zHi, r.FloorZ); }
            if (zLo > zHi) { zLo = zHi = snapshot.SampleHeight(snapshot.WidthMetres / 2, snapshot.HeightMetres / 2); }
            for (double z = Math.Floor(zLo / 6.0) * 6.0; z <= zHi + 1e-9; z += 6.0) bands.Add((string.Format(CultureInfo.InvariantCulture, "bench z {0:F0}", z), z - 3.0, z + 3.0));
            bands[0] = (bands[0].name, double.NegativeInfinity, bands[0].hi);
            bands[^1] = (bands[^1].name, bands[^1].lo, double.PositiveInfinity);
            var range = plan.ChunkRange(ExactDigWorld.ChunkCells);
            var rep = await Task.Run(() => SurveyReconciliation.Reconcile(snapshot, plan.Height, bands, chunkRange: range));
            double dOver = rep.OverM3 - (_surveyPrev?.over ?? 0), dUnder = rep.UnderM3 - (_surveyPrev?.under ?? 0);
            _surveyPrev = (rep.OverM3, rep.UnderM3);
            return (rep, dOver, dUnder, plan.Cuts);
        }

        async void SurveyReconcile_Click(object sender, RoutedEventArgs e)
        {
            if (_surveyRunning) return;
            _surveyRunning = true;
            try {
                Say("Survey reconciliation running ...");
                var (rep, dO, dU, n) = await RunSurveyAsync();
                if (rep == null) { Say("Survey reconciliation: no cuts yet (run the plan first)."); return; }
                Say(string.Format(CultureInfo.InvariantCulture, "Survey: over-excavation {0:F0} m3, under-excavation {1:F0} m3 (this period {2:+0;-0} / {3:+0;-0}), {4} planned strips, {5} chunks, {6} failed (counted at the prism-reference value), {7:F1} s",
                    rep.OverM3, rep.UnderM3, dO, dU, n, rep.ChunksComputed, rep.ChunksFailed, rep.TotalMs / 1000.0));
            } catch (Exception ex) { Say("Survey reconciliation failed: " + ex.Message); }
            finally { _surveyRunning = false; }
        }

        async Task<McpToolResult> ExecuteSurveyMcpToolAsync()
        {
            if (_store == null) return new McpToolResult { Text = "Terrain not loaded yet.", IsError = true };
            if (_surveyRunning) return new McpToolResult { Text = "A survey reconciliation is already running.", IsError = true };
            _surveyRunning = true;
            try {
                var (rep, dO, dU, n) = await RunSurveyAsync();
                if (rep == null) return new McpToolResult { Text = "No cuts yet: nothing to reconcile.", IsError = true };
                return new McpToolResult { Text = JsonSerializer.Serialize(new {
                    plannedStrips = n,
                    overExcavationM3 = rep.OverM3, underExcavationM3 = rep.UnderM3,
                    periodOverM3 = dO, periodUnderM3 = dU,
                    note = "over = plan stays, survey gone (e.g. batter wedge beyond the planned wall); under = survey still above the plan. Cumulative since the ground was loaded; period = since the previous call.",
                    bands = rep.Bands.Select(b => new { b.Name, zLo = double.IsInfinity(b.ZLo) ? (double?)null : b.ZLo, zHi = double.IsInfinity(b.ZHi) ? (double?)null : b.ZHi, overM3 = b.OverM3, underM3 = b.UnderM3 }),
                    chunksComputed = rep.ChunksComputed, chunksFailed = rep.ChunksFailed, seconds = rep.TotalMs / 1000.0, slowestChunkSeconds = rep.MaxChunkMs / 1000.0,
                    failures = rep.Chunks.Where(c => c.Failure.Length > 0).Take(20).Select(c => new { c.Cx, c.Cy, c.Failure }),
                    failureNote = rep.ChunksFailed > 0 ? "a failed chunk is counted with its prism-reference value in the totals, not in the bands" : null }) };
            } catch (Exception ex) { return new McpToolResult { Text = "Survey reconciliation failed: " + ex.Message, IsError = true }; }
            finally { _surveyRunning = false; }
        }
    }
}
