using System;
using System.Collections.Generic;
using System.Linq;
using System.Numerics;
using System.Threading;

namespace LigniteDesktop
{
    public partial class MainWindow
    {
        sealed class SimRenderSnapshot
        {
            public long Version;
            public long OverlayVersion;
            public bool IsAutoActive;
            public bool ShowHeroExcavator;
            public List<ExcavatorPose> Excavators;
            public List<SpreaderPose> Spreaders;
            public List<HopperPose> Hoppers;
            public List<BridgePose> Bridges;

            public bool HasOverlay;
            public List<OverlayRod> OverlayRods;
            public List<OverlayBox> OverlayBoxes;
            public List<OverlaySector> OverlaySectors;
            public List<OverlayBox> OverlayVolBoxes;
            public bool HasConveyorGeometry;
            public long ConveyorTopologyVersion;
            public long VolumeOverlayKey;
            public List<(List<Vector2> pts, bool isShiftable, bool isCoal)> ConveyorFlights;
            public Vector3? BandverteilerPos;
            public bool HasConveyorFlow;

            public string AutoStatusText;
            public string MaterialText;
            public string DigSummary;
            public string HudBunkerText;
            public double ExcavatedM3;
            public double CoalDeliveredBankM3;
            public double SpoilLooseM3;
            public double BeltThroughputM3PerH;
            public double LastStepMs;
        }

        SimulationWorker<SimRenderSnapshot> _simWorker;
        long _appliedSimVersion = -1;
        long _appliedOverlayVersion = -1;
        long _appliedConveyorVersion = -1;
        long _appliedVolumeOverlayKey = long.MinValue;
        double _uiTelemetryTimer;
        volatile bool _conveyorEnabled = true;
        volatile float _heroExcX, _heroExcY, _heroExcYaw;
        MiningOptions _cachedManualOptions = new MiningOptions();

        void InitSimulationWorker()
        {
            _simWorker = new SimulationWorker<SimRenderSnapshot>(
                isActive: IsBackgroundSimActive,
                getStore: () => _store,
                stepSimulation: StepSimulationOnWorker,
                buildSnapshot: BuildSimSnapshotOnWorker);
        }

        bool IsBackgroundSimActive()
        {
            if (_store == null) return false;
            if (_auto.IsActive) return true;
            if (_auto.FreezesBelts) return false;
            return _conveyorEnabled && _conveyor.Segments.Count > 0;
        }

        void StepSimulationOnWorker(float simDt, float realDt, HashSet<int> touchedTiles)
        {
            var store = _store;
            if (store == null) return;

            if (_auto.IsActive) {
                if (store.DigMode == DigMode.ExactBoolean) {
                    // Run 1 bounded substep per worker tick (each excavator capped to 1 volume-bounded Boolean <= ~1100 m3)
                    // so pose/tile snapshots stream smoothly at ~8-15 Hz without surging conveyor interlock buffers.
                    float cappedSimDt = MathF.Min(simDt, 180f);
                    _auto.Step(cappedSimDt, realDt, store, _conveyor, out var stepTiles, ResolveCoalAssayAt);
                    foreach (int t in stepTiles) touchedTiles.Add(t);
                } else {
                    int subSteps = Math.Clamp((int)MathF.Ceiling(simDt / 6f), 1, 32);
                    float subDt = simDt / subSteps;
                    float subRealDt = realDt / subSteps;
                    for (int s = 0; s < subSteps; ++s) {
                        _auto.Step(subDt, subRealDt, store, _conveyor, out var stepTiles, ResolveCoalAssayAt);
                        foreach (int t in stepTiles) touchedTiles.Add(t);
                    }
                }
                return;
            }

            if (_auto.FreezesBelts || !_conveyorEnabled || _conveyor.Segments.Count == 0) return;

            int mSub = Math.Clamp((int)MathF.Ceiling(simDt / 6f), 1, 32);
            float mSubDt = simDt / mSub;
            _conveyor.UpdateExcavatorTail(store, new Vector2(_heroExcX, _heroExcY), _heroExcYaw);
            for (int s = 0; s < mSub; ++s) {
                _conveyor.Step(mSubDt, _spreader);
                _spreader.Step(mSubDt, store, _conveyor.DumpBenchSegment, out var stepTiles);
                foreach (int t in stepTiles) touchedTiles.Add(t);
            }
            _conveyor.UpdateBswAndSpreader(store, _spreader.BswPos, _spreader.Pos);
        }

        SimRenderSnapshot BuildSimSnapshotOnWorker(bool includeOverlay, long version, long overlayVersion, double lastStepMs)
        {
            var store = _store;
            if (store == null) return null;

            BuildMachinePosesData(store, _conveyorEnabled,
                out bool showHero, out var autoExcs, out var spreaders, out var hoppers, out var bridges);

            bool de = UiStrings.Current == UiLanguage.De;
            string autoStatus = _auto.IsActive
                ? string.Join(" · ", _auto.Excavators.Select(e => {
                    string stateTag = e.IsBlockedDownstream ? (de ? " [Band voll]" : " [Belt full]")
                        : (e.Availability != null && !e.Availability.IsUp) ? (de ? " [Wartung]" : " [Maint]")
                        : e.Phase == ExcavatorPhase.Bandruecken ? (de ? " [Bandrücken]" : " [Shift]")
                        : e.Phase == ExcavatorPhase.Advancing ? (de ? " [Fahrt]" : " [Move]")
                        : "";
                    return $"{e.Label}->{e.AssignedSpreaderId} (S{e.TerraceIndex + 1}/{e.TerraceCount}, {e.ExcavatedBankM3:N0} m³, {e.BeltShiftCount}x shift){stateTag}";
                }))
                : null;

            var snap = new SimRenderSnapshot {
                Version = version,
                OverlayVersion = overlayVersion,
                IsAutoActive = _auto.IsActive,
                ShowHeroExcavator = showHero,
                Excavators = autoExcs,
                Spreaders = spreaders,
                Hoppers = hoppers,
                Bridges = bridges,
                AutoStatusText = autoStatus,
                MaterialText = BuildMaterialTextCore(store, _conveyorEnabled),
                DigSummary = store.DigSummary(),
                HudBunkerText = de
                    ? $"Weiche: {_conveyor.LastFlopGateState} ({_conveyor.FlopGateSwitchCount}x) · Bunker: {_conveyor.Bunker.StoredTonnes:N0} t ({_conveyor.Bunker.MeanCalorificMJPerKg:F1} MJ/kg)"
                    : $"Gate: {_conveyor.LastFlopGateState} ({_conveyor.FlopGateSwitchCount}x) · Bunker: {_conveyor.Bunker.StoredTonnes:N0} t ({_conveyor.Bunker.MeanCalorificMJPerKg:F1} MJ/kg)",
                ExcavatedM3 = store.ExcavatedM3,
                CoalDeliveredBankM3 = _conveyor.CoalDeliveredBankM3,
                SpoilLooseM3 = store.SpoilLooseM3,
                BeltThroughputM3PerH = _conveyor.CurrentThroughputM3PerHour,
                LastStepMs = lastStepMs
            };

            if (includeOverlay) {
                BuildOverlayGeometryData(store, _conveyorEnabled, Volatile.Read(ref _cachedManualOptions),
                    out var rods, out var boxes, out var sectors, out var volBoxes,
                    out bool hasConvGeom, out var convFlights, out var bvPos, out bool hasFlow);
                long volKey = 17;
                foreach (var ex in _auto.Excavators)
                    volKey = volKey * 31 + (ex.StationIndex * 16 + ex.TerraceIndex + ex.BeltShiftCount * 1024);
                foreach (var (_, _, ag, _) in _auto.Spreaders)
                    volKey = volKey * 31 + (int)ag.Mode;
                volKey = volKey * 31 + _conveyor.TopologyVersion;

                snap.HasOverlay = true;
                snap.OverlayRods = rods;
                snap.OverlayBoxes = boxes;
                snap.OverlaySectors = sectors;
                snap.OverlayVolBoxes = volBoxes;
                snap.VolumeOverlayKey = volKey;
                snap.HasConveyorGeometry = hasConvGeom;
                snap.ConveyorTopologyVersion = _conveyor.TopologyVersion;
                snap.ConveyorFlights = convFlights;
                snap.BandverteilerPos = bvPos;
                snap.HasConveyorFlow = hasFlow;
            }

            return snap;
        }

        void BuildMachinePosesData(
            DgmTileStore store,
            bool conveyorEnabled,
            out bool showHero,
            out List<ExcavatorPose> autoExcs,
            out List<SpreaderPose> spreaders,
            out List<HopperPose> hoppers,
            out List<BridgePose> bridges)
        {
            bool hasAutoFleet = _auto.IsActive || _auto.HasMachines;
            bool showConveyor = conveyorEnabled || hasAutoFleet;
            showHero = !hasAutoFleet;

            autoExcs = new List<ExcavatorPose>(_auto.Excavators.Count);
            if (hasAutoFleet) {
                foreach (var ex in _auto.Excavators)
                    autoExcs.Add(new ExcavatorPose(ex.Pos, ex.Z, ex.Yaw, ex.BoomSlew, ex.BoomPitch, ex.WheelSpin, ex.IsCuttingNow));
            }

            spreaders = new List<SpreaderPose>();
            bridges = new List<BridgePose>();
            if (showConveyor) {
                if (hasAutoFleet) {
                    foreach (var (_, _, agent, _) in _auto.Spreaders) {
                        spreaders.Add(new SpreaderPose(agent.Pos, agent.Z, agent.Yaw, agent.BoomSlew, agent.BoomPitch, agent.BswPos, agent.BswZ, agent.BswHeading));
                        bridges.Add(new BridgePose(
                            new Vector3(agent.BswPos.X, agent.BswPos.Y, (float)agent.BswZ + 9.5f),
                            new Vector3(agent.Pos.X, agent.Pos.Y, (float)agent.Z + 11.5f)));
                    }
                } else if (_conveyor.Segments.Count > 0) {
                    spreaders.Add(new SpreaderPose(_spreader.Pos, _spreader.Z, _spreader.Yaw, _spreader.BoomSlew, _spreader.BoomPitch, _spreader.BswPos, _spreader.BswZ, _spreader.BswHeading));
                    bridges.Add(new BridgePose(
                        new Vector3(_spreader.BswPos.X, _spreader.BswPos.Y, (float)_spreader.BswZ + 9.5f),
                        new Vector3(_spreader.Pos.X, _spreader.Pos.Y, (float)_spreader.Z + 11.5f)));
                }
            }

            hoppers = new List<HopperPose>();
            if (showConveyor) {
                foreach (var kvp in _conveyor.HopperByExcavatorId) {
                    float hdg = 0f;
                    if (_conveyor.FaceBenchByExcavatorId.TryGetValue(kvp.Key, out var bench)) {
                        double d = _conveyor.HopperDistanceByExcavatorId.TryGetValue(kvp.Key, out double hd) ? hd : 0.0;
                        hdg = bench.TangentAt(d);
                    }
                    hoppers.Add(new HopperPose(kvp.Value.Position, kvp.Value.ElevationM, hdg));
                }
                foreach (var kvp in _conveyor.LoaderBridgeByExcavatorId) {
                    if (!_conveyor.LoaderBridgeConnectedById.TryGetValue(kvp.Key, out bool conn) || !conn) continue;
                    var seg = kvp.Value;
                    if (seg.Points.Count < 2) continue;
                    Vector2 p0 = seg.Points[0], p1 = seg.Points[1];
                    bridges.Add(new BridgePose(
                        new Vector3(p0.X, p0.Y, store.SampleHeight(p0.X, p0.Y) + 12.0f),
                        new Vector3(p1.X, p1.Y, store.SampleHeight(p1.X, p1.Y) + 8.5f)));
                }
            }
        }

        void ApplySnapshotTelemetryToUi(SimRenderSnapshot snap)
        {
            if (snap == null) return;
            bool de = UiStrings.Current == UiLanguage.De;
            string cur = _lastCursor.HasValue && _store != null
                ? $"E {_store.OriginEasting + _lastCursor.Value.X:F0}  N {_store.OriginNorthing + _lastCursor.Value.Y:F0}  Z {_lastCursor.Value.Z:F1} m"
                : "-";
            double t = Viewport.SimSeconds;
            string sim = $"{(int)(t / 3600):D2}:{(int)(t % 3600 / 60):D2}:{(int)(t % 60):D2}";
            string pos = _store != null
                ? $"x {Viewport.ExcX:F0}  y {Viewport.ExcY:F0}  z {Viewport.ExcZ:F1}  {(de ? "Kurs" : "Hdg")} {Viewport.ExcYaw * 180 / Math.PI:F0}°"
                : "-";
            string tilt = de
                ? $"Neigung {Viewport.ExcPitch * 180 / Math.PI:F1}°  Quer {Viewport.ExcRoll * 180 / Math.PI:F1}°"
                : $"Pitch {Viewport.ExcPitch * 180 / Math.PI:F1}°  Roll {Viewport.ExcRoll * 180 / Math.PI:F1}°";

            if (MaterialText != null) MaterialText.Text = snap.MaterialText ?? "";
            if (TelemetryText != null)
                TelemetryText.Text = de
                    ? $"FPS: {_lastFps} (Sim-Thread: {snap.LastStepMs:F0} ms)\nCursor: {cur}\nBagger: {pos}\n{tilt}\nSimulationszeit: {sim}\nAbgetragen: {snap.ExcavatedM3:N0} m³\nAbbau: {snap.DigSummary}"
                    : $"FPS: {_lastFps} (Sim thread: {snap.LastStepMs:F0} ms)\nCursor: {cur}\nExcavator: {pos}\n{tilt}\nSim time: {sim}\nExcavated: {snap.ExcavatedM3:N0} m³\nDigging: {snap.DigSummary}";
            if (KpiExcavated != null) KpiExcavated.Text = $"{snap.ExcavatedM3:N0} m³";
            if (KpiCoal != null) KpiCoal.Text = $"{snap.CoalDeliveredBankM3:N0} m³";
            if (KpiSpoil != null) KpiSpoil.Text = $"{snap.SpoilLooseM3:N0} m³";
            if (KpiBelt != null) KpiBelt.Text = $"{snap.BeltThroughputM3PerH:N0} m³/h";
            if (HudBunkerText != null) HudBunkerText.Text = snap.HudBunkerText ?? "";
            if (AutoStatusText != null && snap.IsAutoActive && !string.IsNullOrEmpty(snap.AutoStatusText))
                AutoStatusText.Text = snap.AutoStatusText;
        }
    }
}
