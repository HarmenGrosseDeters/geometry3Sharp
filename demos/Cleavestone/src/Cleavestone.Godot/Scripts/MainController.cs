using System;
using System.Collections.Generic;
using System.IO;
using System.Linq;
using Cleavestone.Core.Geometry;
using Cleavestone.Core.Rules;
using g3;
using Godot;

namespace Cleavestone.Godot.Scripts;

public enum VerbMode
{
    Move = 1,
    Attack = 2,
    Dig = 3,
    Raise = 4,
    Blast = 5,
    Cut = 6,
    Freeze = 7,
    Ignite = 8,
    Shock = 9,
    Push = 0,
    Reinforce = 10,
    Overwatch = 11,
    SpringCut = 12,
    HeroSpecial = 13,
    TectonicSurge = 14
}

public partial class MainController : Node3D
{
    private CampaignState _campaign = CampaignState.StartNewCampaign();
    private GameState _game = null!;
    private readonly Dictionary<MaterialKind, MeshInstance3D> _terrainNodes = new();
    private MeshInstance3D _gridNode = null!;
    private MeshInstance3D _fireMarkersNode = null!;
    private MeshInstance3D _steamCloudNode = null!;
    private MeshInstance3D _scorchOverlayNode = null!;
    private MeshInstance3D _frostOverlayNode = null!;
    private MeshInstance3D _shockArcsNode = null!;
    private MeshInstance3D _trapsNode = null!;
    private Node3D _naturalTrapsRoot = null!;
    private MeshInstance3D _lensOverlayNode = null!;
    private MeshInstance3D _uvAtlasOverlayNode = null!;
    private MeshInstance3D _previewNode = null!;

    private string _uvLensCacheKey = "";
    private ArrayMesh? _uvLensCachedTriMesh;
    private ArrayMesh? _uvLensCachedSeamLines;
    private MeshInstance3D _previewCollapseNode = null!;
    private MeshInstance3D _previewFloodNode = null!;
    private Node3D _dynamicLightsRoot = null!;
    private readonly List<OmniLight3D> _fireLights = new();
    private UnitVisualizer _unitVisualizer = null!;
    private AnimationManager _anim = null!;
    private ProceduralAudio _audio = null!;
    private HudController _hud = null!;
    private EnvironmentDresser _dresser = null!;

    private ProceduralSkyMaterial _skyMat = null!;
    private global::Godot.Environment _worldEnv = null!;
    private DirectionalLight3D _sunLight = null!;
    private DirectionalLight3D _fillLight = null!;
    private DirectionalLight3D _rimLight = null!;
    private ArenaPreset? _activeAtmospherePreset;

    private VerbMode _verbMode = VerbMode.Move;
    private TacticalLensMode _lensMode = TacticalLensMode.None;
    private int _cutawayTierIndex;
    private static readonly float[] CutawayHeights = { 999f, 12.0f, 7.2f, 2.6f };
    private string? _actionErrorBannerText;
    private float _actionErrorTimer;
    private bool _raiseAsRamp;
    private RampFacing _raiseFacing = RampFacing.PosX;
    private CutOrientation _cutOrientation = CutOrientation.NorthSouth;
    private GridCoord? _hoveredCell;
    private ConsequencePreview? _cachedPreview;
    private GridCoord? _previewCacheCell;
    private VerbMode _previewCacheVerb;
    private bool _previewCacheRamp;
    private RampFacing _previewCacheFacing;
    private CutOrientation _previewCacheCut;

    private bool _inReplay;
    private GameState? _liveGameBackup;
    private int _replayIndex;
    private bool _replayPlaying;
    private float _replayTimer;
    private float _ambienceClock;

    private Camera3D _camera = null!;
    private Vector3 _camTarget = new(14.5f, 0.8f, 14.5f);
    private float _camYawDeg = -42.0f;
    private float _camPitchDeg = 38.0f;
    private float _camDistance = 28.0f;
    private bool _orbitDragging;
    private bool _overviewActive;
    private Vector3 _savedCamTarget = new(14.5f, 0.8f, 14.5f);
    private float _savedCamDistance = 28.0f;
    private float _savedCamPitchDeg = 38.0f;

    private string? _captureStepPath;
    private string? _demoState;
    private int _captureFramesRemaining = -1;

    private static string SaveDirectory => ProjectSettings.GlobalizePath("user://");
    private static string SaveFilePath => ProjectSettings.GlobalizePath("user://cleavestone_save.json");
    private static string ReportFilePath => ProjectSettings.GlobalizePath("user://geometry3sharp_report.md");

    public override void _Ready()
    {
        ParseCliArgs();
        SetupEnvironmentAndLighting();
        SetupCamera();

        _campaign = CampaignState.StartNewCampaign();
        _game = _campaign.CreateCurrentMissionState();

        SetupTerrainVisuals();
        _dynamicLightsRoot = new Node3D { Name = "DynamicLights" };
        AddChild(_dynamicLightsRoot);

        _unitVisualizer = new UnitVisualizer(this);
        _anim = new AnimationManager(this);
        _dresser = new EnvironmentDresser(this);
        _audio = new ProceduralAudio(this, startMuted: !string.IsNullOrEmpty(_captureStepPath));
        SetupHud();

        ApplyDemoStateIfRequested();

        if (string.IsNullOrEmpty(_captureStepPath) && string.IsNullOrEmpty(_demoState))
        {
            _hud.SetTitleVisible(true, SaveLoadSystem.ListSlots(SaveDirectory));
        }

        RefreshAllVisuals(instantUnits: true);

        if (!string.IsNullOrEmpty(_captureStepPath))
        {
            _captureFramesRemaining = 4;
        }
    }

    private void SetupHud()
    {
        _hud = new HudController(this);
        _hud.VerbSelected += mode => { _verbMode = mode; InvalidatePreviewCache(); _audio.Play(SoundCue.UiClick); RefreshAllVisuals(); };
        _hud.RotateRequested += () => { RotateActiveTool(); InvalidatePreviewCache(); _audio.Play(SoundCue.UiClick); RefreshAllVisuals(); };
        _hud.UndoRequested += UndoLastAction;
        _hud.EndTurnRequested += EndTurn;
        _hud.DashRequested += ExecuteDash;
        _hud.OverviewToggled += ToggleOverview;
        _hud.MinimapPanRequested += pos =>
        {
            _overviewActive = false;
            _camTarget = new Vector3(
                Mathf.Clamp(pos.X, 0f, _game.World.Width),
                _camTarget.Y,
                Mathf.Clamp(pos.Y, 0f, _game.World.Depth));
            UpdateCameraTransform();
            RefreshAllVisuals();
        };
        _hud.RestartRequested += StartNewCampaign;
        _hud.ContinueRequested += () => { _audio.Play(SoundCue.UiClick); RefreshAllVisuals(); };
        _hud.PresetSelected += StartStandalonePreset;
        _hud.SaveRequested += SaveMatch;
        _hud.LoadRequested += LoadMatch;
        _hud.SaveSlotRequested += SaveToSlot;
        _hud.LoadSlotRequested += LoadFromSlot;
        _hud.MuteToggled += ToggleMute;
        _hud.UpgradeChosen += AdvanceCampaignWithUpgrade;
        _hud.LensCycleRequested += CycleLensMode;
        _hud.ProfilerToggleRequested += () => { _hud.ToggleProfiler(); RefreshAllVisuals(); };
        _hud.ExportReportRequested += ExportProfilerReport;
        _hud.LaunchSkirmishRequested += LaunchSkirmish;
        _hud.EnterReplayRequested += EnterReplayMode;
        _hud.ExitReplayRequested += ExitReplayMode;
        _hud.ReplayStepRequested += StepReplay;
        _hud.ReplayPlayToggleRequested += ToggleReplayPlay;
        _hud.ReturnToTitleRequested += () => _hud.SetTitleVisible(true, SaveLoadSystem.ListSlots(SaveDirectory));
    }

    private void CenterCameraOnWorld()
    {
        _overviewActive = false;
        _camTarget = new Vector3(_game.World.Width * 0.5f, 1.0f, _game.World.Depth * 0.5f);
        _camDistance = _game.World.Width > 36 ? _game.World.Width * 0.90f : 28.0f;
        _camPitchDeg = _game.World.Width > 36 ? 44.0f : 38.0f;
        UpdateCameraTransform();
    }

    private void StartNewCampaign()
    {
        ExitReplayIfActive();
        _campaign = CampaignState.StartNewCampaign();
        _game = _campaign.CreateCurrentMissionState();
        ResetTransientState();
        CenterCameraOnWorld();
        _audio.Play(SoundCue.UiClick);
        RefreshAllVisuals(instantUnits: true);
    }

    private void LaunchSkirmish(SkirmishConfig config)
    {
        ExitReplayIfActive();
        _game = GameState.CreateSkirmish(config);
        ResetTransientState();
        CenterCameraOnWorld();
        _audio.Play(SoundCue.UiClick);
        RefreshAllVisuals(instantUnits: true);
    }

    private void AdvanceCampaignWithUpgrade(UpgradeKind upgrade)
    {
        ExitReplayIfActive();
        _campaign.CompleteCurrentMission(_game, upgrade);
        _game = _campaign.CreateCurrentMissionState();
        ResetTransientState();
        CenterCameraOnWorld();
        _audio.Play(SoundCue.Victory);
        RefreshAllVisuals(instantUnits: true);
    }

    private void StartStandalonePreset(ArenaPreset preset)
    {
        ExitReplayIfActive();
        if (preset == ArenaPreset.CustomSkirmish)
        {
            _game = GameState.CreateSkirmish(new SkirmishConfig(1337));
        }
        else
        {
            int mIdx = CampaignState.Missions
                .Select((m, idx) => (m.Preset, idx))
                .Where(x => x.Preset == preset)
                .Select(x => x.idx)
                .DefaultIfEmpty(0)
                .First();
            _campaign = new CampaignState { CurrentMissionIndex = mIdx };
            _game = _campaign.CreateCurrentMissionState();
        }
        ResetTransientState();
        CenterCameraOnWorld();
        RefreshAllVisuals(instantUnits: true);
    }

    private void ResetTransientState()
    {
        _verbMode = VerbMode.Move;
        _actionErrorBannerText = null;
        _actionErrorTimer = 0f;
        _hoveredCell = null;
        InvalidatePreviewCache();
        _anim.ClearAll();
        _unitVisualizer.ClearAnimations();
        ElementalSimulation.LastShockArcs.Clear();
    }

    private void InvalidatePreviewCache()
    {
        _cachedPreview = null;
        _previewCacheCell = null;
    }

    private void CycleLensMode()
    {
        _lensMode = (TacticalLensMode)(((int)_lensMode + 1) % 5);
        _audio.Play(SoundCue.UiClick);
        RefreshAllVisuals();
    }

    private void SaveMatch()
    {
        SaveLoadSystem.SaveToFile(SaveFilePath, _game, _campaign);
        _game.Log("Game saved (F5).");
        _audio.Play(SoundCue.UiClick);
        RefreshAllVisuals();
    }

    private void LoadMatch()
    {
        if (!File.Exists(SaveFilePath))
        {
            _game.Log("No save file found.");
            RefreshAllVisuals();
            return;
        }
        var (loadedState, loadedCampaign) = SaveLoadSystem.LoadFromFile(SaveFilePath);
        _game = loadedState;
        if (loadedCampaign != null)
            _campaign = loadedCampaign;
        ResetTransientState();
        CenterCameraOnWorld();
        _game.Log("Save loaded (F9).");
        _audio.Play(SoundCue.UiClick);
        RefreshAllVisuals(instantUnits: true);
    }

    private void SaveToSlot(int slot)
    {
        SaveLoadSystem.SaveToSlot(SaveDirectory, slot, _game, _campaign);
        _game.Log($"Saved to Slot {slot}.");
        _audio.Play(SoundCue.UiClick);
        _hud.RefreshPauseSlots(SaveLoadSystem.ListSlots(SaveDirectory));
        RefreshAllVisuals();
    }

    private void LoadFromSlot(int slot)
    {
        string path = SaveLoadSystem.GetSlotPath(SaveDirectory, slot);
        if (!File.Exists(path)) return;
        var (loadedState, loadedCampaign) = SaveLoadSystem.LoadFromSlot(SaveDirectory, slot);
        _game = loadedState;
        if (loadedCampaign != null)
            _campaign = loadedCampaign;
        ExitReplayIfActive();
        ResetTransientState();
        CenterCameraOnWorld();
        _game.Log($"Loaded Slot {slot}.");
        _audio.Play(SoundCue.UiClick);
        RefreshAllVisuals(instantUnits: true);
    }

    private void ExportProfilerReport()
    {
        var counts = Enum.GetValues<MaterialKind>().ToDictionary(
            m => m,
            m => m == MaterialKind.Water ? _game.World.WaterMesh.TriangleCount : _game.World.CountMaterialTriangles(m));
        string md = _game.World.Log.FormatMarkdownReport(counts);
        File.WriteAllText(ReportFilePath, md);
        _game.Log("Exported geometry3Sharp telemetry report.");
        _audio.Play(SoundCue.UiClick);
        RefreshAllVisuals();
    }

    private void ToggleMute()
    {
        _audio.Muted = !_audio.Muted;
        _audio.UpdateAmbience(_game.World.FireCells.Count, _game.World.WaterMesh.TriangleCount > 0);
        RefreshAllVisuals();
    }

    private void EnterReplayMode()
    {
        if (_game.ReplayFramesJson.Count == 0) return;
        _liveGameBackup = _game;
        _inReplay = true;
        _replayPlaying = false;
        _replayTimer = 0f;
        _replayIndex = 0;
        ApplyReplayFrame(_replayIndex);
    }

    private void ExitReplayIfActive()
    {
        if (!_inReplay) return;
        ExitReplayMode();
    }

    private void ExitReplayMode()
    {
        if (!_inReplay) return;
        _inReplay = false;
        _replayPlaying = false;
        if (_liveGameBackup != null)
        {
            _game = _liveGameBackup;
            _liveGameBackup = null;
        }
        _hud.SetReplayUi(false, 0, 1, false);
        RefreshAllVisuals(instantUnits: true);
    }

    private void StepReplay(int delta)
    {
        if (!_inReplay || _liveGameBackup == null) return;
        JumpToReplayFrame(_replayIndex + delta);
    }

    private void JumpToReplayFrame(int targetIdx)
    {
        if (!_inReplay || _liveGameBackup == null) return;
        int count = _liveGameBackup.ReplayFramesJson.Count;
        if (count == 0) return;
        _replayIndex = Math.Clamp(targetIdx, 0, count - 1);
        ApplyReplayFrame(_replayIndex);
    }

    private void ToggleReplayPlay()
    {
        if (!_inReplay) return;
        _replayPlaying = !_replayPlaying;
        int count = _liveGameBackup?.ReplayFramesJson.Count ?? 1;
        _hud.SetReplayUi(true, _replayIndex, count, _replayPlaying);
    }

    private void ApplyReplayFrame(int idx)
    {
        if (_liveGameBackup == null || idx < 0 || idx >= _liveGameBackup.ReplayFramesJson.Count)
            return;
        var (frameState, _) = SaveLoadSystem.DeserializeFromJson(_liveGameBackup.ReplayFramesJson[idx]);
        _game = frameState;
        ResetTransientState();
        _hud.SetReplayUi(true, idx, _liveGameBackup.ReplayFramesJson.Count, _replayPlaying);
        RefreshAllVisuals(instantUnits: true);
    }

    private void ApplyDemoStateIfRequested()
    {
        if (_demoState == "p4_title_skirmish")
        {
            _campaign = CampaignState.StartNewCampaign();
            _campaign.CurrentMissionIndex = 3; // Sunken Spire backdrop
            _game = _campaign.CreateCurrentMissionState();
            _hud.SetTitleVisible(true, SaveLoadSystem.ListSlots(SaveDirectory));
            _camTarget = new Vector3(15.0f, 1.0f, 15.0f);
            _camDistance = 26.0f;
            UpdateCameraTransform();
        }
        else if (_demoState == "p4_lenses_preview")
        {
            _campaign = CampaignState.StartNewCampaign();
            _game = _campaign.CreateCurrentMissionState();
            var kael = _game.GetUnit("kael")!;
            kael.Position = new GridCoord(6, 15);
            kael.Ap = 6;
            _game.SnapAllUnitsToSurface();
            _game.SelectedUnitId = "kael";
            _lensMode = TacticalLensMode.ContoursAndFlood;
            _verbMode = VerbMode.Dig;
            _hoveredCell = new GridCoord(7, 15); // Hover dike to preview flooding!
            _hud.SetProfilerVisible(true);
            _camTarget = new Vector3(11.5f, 0.4f, 13.5f);
            _camDistance = 21.0f;
            UpdateCameraTransform();
        }
        else if (_demoState == "p4_boss_colossus")
        {
            _campaign = CampaignState.StartNewCampaign();
            _campaign.AppliedUpgrades.Add(UpgradeKind.ExtraBlastCharge);
            _campaign.AppliedUpgrades.Add(UpgradeKind.OverchargedElements);
            _campaign.CurrentMissionIndex = 3;
            _game = _campaign.CreateCurrentMissionState();
            var kael = _game.GetUnit("kael")!;
            kael.Position = new GridCoord(11, 15);
            var mira = _game.GetUnit("mira")!;
            mira.Position = new GridCoord(9, 15);
            _game.SnapAllUnitsToSurface();
            _game.World.FireCells.Add((12, 12));
            _game.SelectedUnitId = "kael";
            _verbMode = VerbMode.HeroSpecial;
            _hoveredCell = new GridCoord(12, 12);
            _game.DrainEvents();
            _anim.SpawnFloatingText(new Vector3(15.5f, 6.0f, 15.5f), "COLOSSUS: ARMORED!", AnimationManager.ColorFromTag("gold"), persistForCapture: true);
            _camTarget = new Vector3(14.5f, 1.4f, 15.0f);
            _camDistance = 22.0f;
            UpdateCameraTransform();
        }
        else if (_demoState == "p4_replay_scrubber")
        {
            _campaign = CampaignState.StartNewCampaign();
            _game = _campaign.CreateCurrentMissionState();
            var mira = _game.GetUnit("mira")!;
            mira.Position = new GridCoord(7, 13);
            mira.Ap = 10;
            _game.SnapAllUnitsToSurface();
            TerrainActions.Dig(_game, "kael", new GridCoord(7, 15));
            TerrainActions.Cut(_game, "mira", new GridCoord(9, 13), CutOrientation.NorthSouth);
            EnterReplayMode();
            JumpToReplayFrame(int.MaxValue);
            _camTarget = new Vector3(12.5f, 0.8f, 14.0f);
            _camDistance = 24.0f;
            UpdateCameraTransform();
        }
        else if (_demoState == "p3_campaign_action")
        {
            _campaign = CampaignState.StartNewCampaign();
            _campaign.AppliedUpgrades.Add(UpgradeKind.ExtraBlastCharge);
            _campaign.AppliedUpgrades.Add(UpgradeKind.OverchargedElements);
            _campaign.CurrentMissionIndex = 1;
            _game = _campaign.CreateCurrentMissionState();

            var kael = _game.GetUnit("kael")!;
            kael.Position = new GridCoord(13, 9);
            _game.SnapAllUnitsToSurface();
            kael.Ap = 12;
            TerrainActions.Blast(_game, "kael", new GridCoord(15, 9));
            TerrainActions.Dig(_game, "kael", new GridCoord(12, 7));

            var mira = _game.GetUnit("mira")!;
            mira.Position = new GridCoord(10, 12);
            _game.SnapAllUnitsToSurface();
            var crag2 = _game.GetUnit("crag2")!;
            crag2.Position = new GridCoord(12, 10);
            crag2.IsWet = true;
            _game.SnapAllUnitsToSurface();
            ElementalSimulation.Shock(_game, "kael", new GridCoord(12, 10));

            _game.DrainEvents();
            _anim.SpawnFloatingText(new Vector3(15.5f, 2.2f, 9.5f), "BEACON SHATTERED!", AnimationManager.ColorFromTag("gold"), persistForCapture: true);
            _anim.SpawnFloatingText(new Vector3(12.5f, 1.0f, 10.5f), "-4 STUN!", AnimationManager.ColorFromTag("cyan"), persistForCapture: true);

            EnemyAI.PlanIntents(_game);
            _game.SelectedUnitId = "kael";
            _camTarget = new Vector3(14.0f, 0.5f, 12.5f);
            _camDistance = 23.0f;
            UpdateCameraTransform();
        }
        else if (_demoState == "p3_upgrade_modal")
        {
            _campaign = CampaignState.StartNewCampaign();
            _game = _campaign.CreateCurrentMissionState();
            foreach (var e in _game.AliveEnemies.ToList())
                e.Hp = 0;
            _game.EvaluateVictoryDefeat();
            _camTarget = new Vector3(14.5f, 1.0f, 14.5f);
            _camDistance = 27.0f;
            UpdateCameraTransform();
        }
        else if (_demoState == "p5_citadel_overview")
        {
            _campaign = CampaignState.StartNewCampaign();
            _campaign.CurrentMissionIndex = 4; // Iron Aqueduct Citadel (60x60)
            _game = _campaign.CreateCurrentMissionState();
            _lensMode = TacticalLensMode.ContoursAndFlood;
            _game.SelectedUnitId = "kael";
            _camTarget = new Vector3(30.0f, 1.5f, 30.0f);
            _camDistance = 76.0f;
            _camPitchDeg = 46.0f;
            _camYawDeg = -35.0f;
            UpdateCameraTransform();
        }
        else if (_demoState == "p5_aqueduct_breach")
        {
            _campaign = CampaignState.StartNewCampaign();
            _campaign.CurrentMissionIndex = 4;
            _game = _campaign.CreateCurrentMissionState();
            var kael = _game.GetUnit("kael")!;
            kael.Position = new GridCoord(23, 19);
            kael.Ap = 12;
            _game.SnapAllUnitsToSurface();
            TerrainActions.Blast(_game, "kael", new GridCoord(25, 19));
            var enemy = _game.GetUnit("crag4");
            if (enemy != null && enemy.IsAlive)
            {
                enemy.IsWet = true;
                ElementalSimulation.Shock(_game, "kael", enemy.Position);
            }
            _game.DrainEvents();
            _anim.SpawnAqueductCascade(new Vector3(25.5f, 4.5f, 19.5f));
            _anim.SpawnFloatingText(new Vector3(25.5f, 5.2f, 19.5f), "AQUEDUCT BREACHED!", AnimationManager.ColorFromTag("cyan"), persistForCapture: true);
            _game.SelectedUnitId = "kael";
            _camTarget = new Vector3(26.0f, 1.8f, 23.0f);
            _camDistance = 34.0f;
            _camPitchDeg = 38.0f;
            _camYawDeg = -40.0f;
            UpdateCameraTransform();
        }
        else if (_demoState == "p5_heroes_vertical")
        {
            _campaign = CampaignState.StartNewCampaign();
            _campaign.CurrentMissionIndex = 4;
            _game = _campaign.CreateCurrentMissionState();
            var vex = _game.GetUnit("vex")!;
            vex.Position = new GridCoord(14, 15);
            vex.Ap = 8;
            var orin = _game.GetUnit("orin")!;
            orin.Position = new GridCoord(14, 23);
            orin.Ap = 8;
            _game.SnapAllUnitsToSurface();

            TerrainActions.Grapple(_game, "vex", new GridCoord(21, 19));
            TerrainActions.SpireBridge(_game, "orin", new GridCoord(17, 23), CutOrientation.EastWest);
            _game.DrainEvents();

            _anim.SpawnGrappleLine(new Vector3(14.5f, 1.0f, 15.5f), new Vector3(21.5f, 5.4f, 19.5f));
            _anim.SpawnFloatingText(new Vector3(21.5f, 5.8f, 19.5f), "VEX GRAPPLE!", AnimationManager.ColorFromTag("cyan"), persistForCapture: true);
            _anim.SpawnFloatingText(new Vector3(17.5f, 1.2f, 23.5f), "ORIN SPIRE BRIDGE!", AnimationManager.ColorFromTag("gold"), persistForCapture: true);
            _game.SelectedUnitId = "orin";
            _verbMode = VerbMode.HeroSpecial;
            _hoveredCell = new GridCoord(17, 26);
            _camTarget = new Vector3(18.5f, 1.5f, 20.5f);
            _camDistance = 26.0f;
            _camPitchDeg = 38.0f;
            _camYawDeg = -42.0f;
            UpdateCameraTransform();
        }
        else if (_demoState == "p6_uv_atlas_lens")
        {
            _campaign = CampaignState.StartNewCampaign();
            _game = _campaign.CreateCurrentMissionState();
            var kael = _game.GetUnit("kael")!;
            kael.Position = new GridCoord(15, 17);
            kael.Ap = 12;
            _game.SnapAllUnitsToSurface();
            TerrainActions.Blast(_game, "kael", new GridCoord(17, 17));
            TerrainActions.Dig(_game, "kael", new GridCoord(14, 17));
            _game.DrainEvents();
            _lensMode = TacticalLensMode.UvAtlasCharts;
            _hud.SetProfilerVisible(true);
            _game.SelectedUnitId = "kael";
            _camTarget = new Vector3(14.5f, 1.0f, 14.5f);
            _camDistance = 23.0f;
            _camPitchDeg = 40.0f;
            _camYawDeg = -42.0f;
            UpdateCameraTransform();
        }
        else if (_demoState == "p6_tectonic_biharmonic")
        {
            _campaign = CampaignState.StartNewCampaign();
            _game = _campaign.CreateCurrentMissionState();
            var kael = _game.GetUnit("kael")!;
            kael.Position = new GridCoord(6, 15);
            kael.Ap = 12;
            _game.SnapAllUnitsToSurface();
            TerrainActions.TectonicSurge(_game, "kael", new GridCoord(11, 18));
            MeshDeformationOps.DeformComponentAtCellArap(_game.World, MaterialKind.Wood, new GridCoord(12, 13), sagMeters: 0.36);
            MeshDeformationOps.DeformComponentAtCellArap(_game.World, MaterialKind.Stone, new GridCoord(17, 17), sagMeters: 0.0, leanOffset: new Vector3d(0.35, 0.0, 0.18), twistRadians: 0.20);
            _game.World.RebuildAllTrees();
            _game.SnapAllUnitsToSurface();
            _game.DrainEvents();
            _anim.SpawnFloatingText(new Vector3(11.5f, 2.2f, 18.5f), "BIHARMONIC SURGE!", AnimationManager.ColorFromTag("gold"), persistForCapture: true);
            _anim.SpawnFloatingText(new Vector3(12.5f, 1.4f, 13.0f), "ARAP BRIDGE SAG!", AnimationManager.ColorFromTag("cyan"), persistForCapture: true);
            _game.SelectedUnitId = "kael";
            _verbMode = VerbMode.TectonicSurge;
            _hoveredCell = new GridCoord(7, 18);
            _camTarget = new Vector3(12.5f, 0.8f, 15.0f);
            _camDistance = 17.5f;
            _camPitchDeg = 35.0f;
            _camYawDeg = -22.0f;
            UpdateCameraTransform();
        }
        else if (_demoState == "p6_colossus_arap_uv")
        {
            _campaign = CampaignState.StartNewCampaign();
            _campaign.CurrentMissionIndex = 3; // The Sunken Spire
            _game = _campaign.CreateCurrentMissionState();
            var col = _game.GetUnit("colossus")!;
            col.IsStaggered = true;
            col.Hp = 18;
            var kael = _game.GetUnit("kael")!;
            kael.Position = new GridCoord(11, 15);
            _game.SnapAllUnitsToSurface();
            _game.DrainEvents();
            _anim.SpawnFloatingText(new Vector3(15.5f, 6.2f, 15.5f), "ARAP RECOIL + UV RUNES!", AnimationManager.ColorFromTag("cyan"), persistForCapture: true);
            _game.SelectedUnitId = "kael";
            _camTarget = new Vector3(15.2f, 2.5f, 15.2f);
            _camDistance = 11.5f;
            _camPitchDeg = 32.0f;
            _camYawDeg = -32.0f;
            UpdateCameraTransform();
        }
        else if (_demoState == "p7_spire_cavern")
        {
            _campaign = CampaignState.StartNewCampaign();
            _campaign.CurrentMissionIndex = 5; // Vertical Spire Cavern (24m vertical relief)
            _game = _campaign.CreateCurrentMissionState();
            var kael = _game.GetUnit("kael")!;
            kael.Position = new GridCoord(13, 19);
            kael.FloorLayer = 1;
            kael.WorldY = 4.0;
            kael.Ap = 10;
            var vex = _game.GetUnit("vex")!;
            vex.Position = new GridCoord(9, 13);
            var orin = _game.GetUnit("orin")!;
            orin.Position = new GridCoord(12, 16);
            _game.SnapAllUnitsToSurface();
            ElementalSimulation.Ignite(_game, "orin", new GridCoord(14, 15));
            _game.DrainEvents();
            _anim.SpawnFloatingText(new Vector3(14.5f, 5.2f, 19.5f), "MULTI-FLOOR VIADUCT + TUNNEL!", AnimationManager.ColorFromTag("cyan"), persistForCapture: true);
            _anim.SpawnFloatingText(new Vector3(22.6f, 10.9f, 14.5f), "ROCKFALL TRAP!", AnimationManager.ColorFromTag("orange"), persistForCapture: true);
            _game.SelectedUnitId = "kael";
            _camTarget = new Vector3(22.0f, 5.2f, 19.0f);
            _camDistance = 36.0f;
            _camPitchDeg = 34.0f;
            _camYawDeg = -38.0f;
            UpdateCameraTransform();
        }
    }

    private void ParseCliArgs()
    {
        string[] args = OS.GetCmdlineUserArgs();
        for (int i = 0; i < args.Length; i++)
        {
            if (args[i] == "--capture-step" && i + 1 < args.Length)
                _captureStepPath = args[++i];
            else if (args[i] == "--demo-state" && i + 1 < args.Length)
                _demoState = args[++i];
        }
    }

    private void SetupEnvironmentAndLighting()
    {
        _skyMat = new ProceduralSkyMaterial
        {
            SkyTopColor = new Color(0.14f, 0.28f, 0.48f),
            SkyHorizonColor = new Color(0.48f, 0.58f, 0.72f),
            GroundBottomColor = new Color(0.06f, 0.08f, 0.12f),
            GroundHorizonColor = new Color(0.22f, 0.28f, 0.36f),
            SunAngleMax = 28.0f,
            SunCurve = 0.16f
        };
        _worldEnv = new global::Godot.Environment
        {
            BackgroundMode = global::Godot.Environment.BGMode.Sky,
            Sky = new Sky { SkyMaterial = _skyMat },
            AmbientLightSource = global::Godot.Environment.AmbientSource.Sky,
            AmbientLightEnergy = 0.56f,
            AmbientLightSkyContribution = 0.85f,
            TonemapMode = global::Godot.Environment.ToneMapper.Aces,
            TonemapExposure = 0.92f,
            TonemapWhite = 1.25f,
            GlowEnabled = true,
            GlowIntensity = 0.44f,
            GlowStrength = 0.80f,
            GlowBloom = 0.12f,
            GlowHdrThreshold = 1.10f,
            AdjustmentEnabled = true,
            AdjustmentContrast = 1.06f,
            AdjustmentSaturation = 1.10f,
            SsaoEnabled = true,
            SsaoRadius = 1.25f,
            SsaoIntensity = 1.35f,
            SsilEnabled = true,
            SsilRadius = 3.5f,
            SsilIntensity = 1.15f,
            SdfgiEnabled = true,
            SdfgiUseOcclusion = true,
            SdfgiMinCellSize = 0.42f,
            SdfgiCascades = 4,
            VolumetricFogEnabled = true,
            VolumetricFogDensity = 0.0055f,
            VolumetricFogAlbedo = new Color(0.76f, 0.84f, 0.94f),
            FogEnabled = true,
            FogMode = global::Godot.Environment.FogModeEnum.Depth,
            FogLightColor = new Color(0.45f, 0.56f, 0.70f),
            FogLightEnergy = 0.70f,
            FogDepthBegin = 44f,
            FogDepthEnd = 185f,
            FogDepthCurve = 1.1f
        };
        AddChild(new WorldEnvironment { Environment = _worldEnv });

        _sunLight = new DirectionalLight3D
        {
            LightEnergy = 1.05f,
            LightColor = new Color(1.0f, 0.95f, 0.88f),
            ShadowEnabled = true,
            DirectionalShadowMaxDistance = 148f,
            ShadowBlur = 1.6f,
            ShadowBias = 0.03f,
            DirectionalShadowBlendSplits = true,
            RotationDegrees = new Vector3(-48f, 34f, 0f)
        };
        AddChild(_sunLight);

        _fillLight = new DirectionalLight3D
        {
            LightEnergy = 0.46f,
            LightColor = new Color(0.68f, 0.82f, 1.0f),
            RotationDegrees = new Vector3(-35f, -142f, 0f)
        };
        AddChild(_fillLight);

        _rimLight = new DirectionalLight3D
        {
            LightEnergy = 0.34f,
            LightColor = new Color(0.95f, 0.86f, 0.75f),
            RotationDegrees = new Vector3(-22f, 148f, 0f)
        };
        AddChild(_rimLight);
    }

    private void ApplyArenaAtmosphere(ArenaPreset preset)
    {
        if (_activeAtmospherePreset == preset)
            return;
        _activeAtmospherePreset = preset;

        switch (preset)
        {
            case ArenaPreset.FrozenCauseway:
                _skyMat.SkyTopColor = new Color(0.11f, 0.22f, 0.40f);
                _skyMat.SkyHorizonColor = new Color(0.55f, 0.68f, 0.82f);
                _sunLight.LightColor = new Color(0.90f, 0.96f, 1.0f);
                _sunLight.LightEnergy = 0.98f;
                _worldEnv.FogLightColor = new Color(0.54f, 0.68f, 0.82f);
                break;

            case ArenaPreset.FloodedQuarry:
                _skyMat.SkyTopColor = new Color(0.18f, 0.32f, 0.52f);
                _skyMat.SkyHorizonColor = new Color(0.66f, 0.56f, 0.44f);
                _sunLight.LightColor = new Color(1.0f, 0.91f, 0.78f);
                _sunLight.LightEnergy = 1.10f;
                _worldEnv.FogLightColor = new Color(0.56f, 0.54f, 0.50f);
                break;

            case ArenaPreset.SunkenSpire:
                _skyMat.SkyTopColor = new Color(0.10f, 0.16f, 0.30f);
                _skyMat.SkyHorizonColor = new Color(0.36f, 0.40f, 0.52f);
                _sunLight.LightColor = new Color(0.96f, 0.86f, 0.78f);
                _sunLight.LightEnergy = 0.96f;
                _worldEnv.FogLightColor = new Color(0.34f, 0.40f, 0.52f);
                break;

            case ArenaPreset.IronAqueductCitadel:
                _skyMat.SkyTopColor = new Color(0.12f, 0.26f, 0.48f);
                _skyMat.SkyHorizonColor = new Color(0.54f, 0.62f, 0.74f);
                _sunLight.LightColor = new Color(1.0f, 0.94f, 0.85f);
                _sunLight.LightEnergy = 1.06f;
                _worldEnv.FogLightColor = new Color(0.46f, 0.56f, 0.70f);
                _worldEnv.FogDepthBegin = 54f;
                _worldEnv.FogDepthEnd = 210f;
                break;

            case ArenaPreset.SpireCavern:
                _skyMat.SkyTopColor = new Color(0.08f, 0.14f, 0.28f);
                _skyMat.SkyHorizonColor = new Color(0.52f, 0.42f, 0.36f);
                _sunLight.LightColor = new Color(1.0f, 0.88f, 0.74f);
                _sunLight.LightEnergy = 1.18f;
                _worldEnv.FogLightColor = new Color(0.38f, 0.42f, 0.54f);
                _worldEnv.VolumetricFogAlbedo = new Color(0.68f, 0.66f, 0.78f);
                _worldEnv.FogDepthBegin = 48f;
                _worldEnv.FogDepthEnd = 190f;
                break;

            default:
                _skyMat.SkyTopColor = new Color(0.14f, 0.28f, 0.48f);
                _skyMat.SkyHorizonColor = new Color(0.48f, 0.58f, 0.72f);
                _sunLight.LightColor = new Color(1.0f, 0.95f, 0.88f);
                _sunLight.LightEnergy = 1.05f;
                _worldEnv.FogLightColor = new Color(0.46f, 0.56f, 0.68f);
                _worldEnv.FogDepthBegin = 42f;
                _worldEnv.FogDepthEnd = 180f;
                break;
        }
    }

    private void SetupCamera()
    {
        _camera = new Camera3D { Fov = 42f, Near = 0.1f, Far = 260f };
        AddChild(_camera);
        UpdateCameraTransform();
    }

    private void UpdateCameraTransform()
    {
        float yawRad = Mathf.DegToRad(_camYawDeg);
        float pitchRad = Mathf.DegToRad(_camPitchDeg);
        var offset = new Vector3(
            Mathf.Sin(yawRad) * Mathf.Cos(pitchRad),
            Mathf.Sin(pitchRad),
            Mathf.Cos(yawRad) * Mathf.Cos(pitchRad)
        ) * _camDistance;

        Vector3 shake = _anim != null ? _anim.CurrentCameraShakeOffset : Vector3.Zero;
        _camera.GlobalPosition = _camTarget + offset + shake;
        _camera.LookAt(_camTarget + shake * 0.5f, Vector3.Up);
    }

    private void SetupTerrainVisuals()
    {
        foreach (MaterialKind kind in Enum.GetValues<MaterialKind>())
        {
            var mi = new MeshInstance3D
            {
                Name = $"Terrain_{kind}",
                MaterialOverride = ProceduralMaterials.CreateTerrainMaterial(kind)
            };
            AddChild(mi);
            _terrainNodes[kind] = mi;
        }

        _gridNode = new MeshInstance3D
        {
            Name = "GridOverlay",
            MaterialOverride = new StandardMaterial3D
            {
                ShadingMode = BaseMaterial3D.ShadingModeEnum.Unshaded,
                VertexColorUseAsAlbedo = true,
                Transparency = BaseMaterial3D.TransparencyEnum.Alpha
            },
            CastShadow = GeometryInstance3D.ShadowCastingSetting.Off
        };
        AddChild(_gridNode);

        _scorchOverlayNode = new MeshInstance3D
        {
            Name = "ScorchOverlay",
            MaterialOverride = ProceduralMaterials.CreateScorchOverlayMaterial(),
            CastShadow = GeometryInstance3D.ShadowCastingSetting.Off
        };
        AddChild(_scorchOverlayNode);

        _frostOverlayNode = new MeshInstance3D
        {
            Name = "FrostOverlay",
            MaterialOverride = ProceduralMaterials.CreateFrostOverlayMaterial(),
            CastShadow = GeometryInstance3D.ShadowCastingSetting.Off
        };
        AddChild(_frostOverlayNode);

        _steamCloudNode = new MeshInstance3D
        {
            Name = "SteamClouds",
            MaterialOverride = ProceduralMaterials.CreateSteamMaterial(),
            CastShadow = GeometryInstance3D.ShadowCastingSetting.Off
        };
        AddChild(_steamCloudNode);

        _fireMarkersNode = new MeshInstance3D
        {
            Name = "FireMarkers",
            MaterialOverride = ProceduralMaterials.CreateFlameMaterial(),
            CastShadow = GeometryInstance3D.ShadowCastingSetting.Off
        };
        AddChild(_fireMarkersNode);

        _shockArcsNode = new MeshInstance3D
        {
            Name = "ShockArcs",
            MaterialOverride = new StandardMaterial3D
            {
                ShadingMode = BaseMaterial3D.ShadingModeEnum.Unshaded,
                AlbedoColor = new Color(0.55f, 0.92f, 1.0f, 0.95f),
                EmissionEnabled = true,
                Emission = new Color(0.4f, 0.85f, 1.0f),
                EmissionEnergyMultiplier = 2.5f
            },
            CastShadow = GeometryInstance3D.ShadowCastingSetting.Off
        };
        AddChild(_shockArcsNode);

        _trapsNode = new MeshInstance3D
        {
            Name = "SpringTraps",
            MaterialOverride = new StandardMaterial3D
            {
                ShadingMode = BaseMaterial3D.ShadingModeEnum.Unshaded,
                AlbedoColor = new Color(1.0f, 0.58f, 0.12f, 0.95f)
            },
            CastShadow = GeometryInstance3D.ShadowCastingSetting.Off
        };
        AddChild(_trapsNode);

        _naturalTrapsRoot = new Node3D { Name = "NaturalTrapsAndSlicks" };
        AddChild(_naturalTrapsRoot);

        _lensOverlayNode = new MeshInstance3D
        {
            Name = "TacticalLensOverlay",
            MaterialOverride = new StandardMaterial3D
            {
                ShadingMode = BaseMaterial3D.ShadingModeEnum.Unshaded,
                VertexColorUseAsAlbedo = true,
                Transparency = BaseMaterial3D.TransparencyEnum.Alpha
            },
            CastShadow = GeometryInstance3D.ShadowCastingSetting.Off
        };
        AddChild(_lensOverlayNode);

        _uvAtlasOverlayNode = new MeshInstance3D
        {
            Name = "UvAtlasOverlay",
            MaterialOverride = new StandardMaterial3D
            {
                ShadingMode = BaseMaterial3D.ShadingModeEnum.Unshaded,
                VertexColorUseAsAlbedo = true,
                Transparency = BaseMaterial3D.TransparencyEnum.Alpha
            },
            CastShadow = GeometryInstance3D.ShadowCastingSetting.Off
        };
        AddChild(_uvAtlasOverlayNode);

        _previewNode = new MeshInstance3D
        {
            Name = "GhostPreview",
            MaterialOverride = new StandardMaterial3D
            {
                ShadingMode = BaseMaterial3D.ShadingModeEnum.Unshaded,
                AlbedoColor = new Color(0.25f, 0.95f, 0.65f, 0.42f),
                Transparency = BaseMaterial3D.TransparencyEnum.Alpha,
                CullMode = BaseMaterial3D.CullModeEnum.Disabled
            },
            CastShadow = GeometryInstance3D.ShadowCastingSetting.Off
        };
        AddChild(_previewNode);

        _previewCollapseNode = new MeshInstance3D
        {
            Name = "CollapsePreview",
            MaterialOverride = new StandardMaterial3D
            {
                ShadingMode = BaseMaterial3D.ShadingModeEnum.Unshaded,
                AlbedoColor = new Color(1.0f, 0.22f, 0.18f, 0.50f),
                Transparency = BaseMaterial3D.TransparencyEnum.Alpha,
                CullMode = BaseMaterial3D.CullModeEnum.Disabled
            },
            CastShadow = GeometryInstance3D.ShadowCastingSetting.Off
        };
        AddChild(_previewCollapseNode);

        _previewFloodNode = new MeshInstance3D
        {
            Name = "FloodPreview",
            MaterialOverride = new StandardMaterial3D
            {
                ShadingMode = BaseMaterial3D.ShadingModeEnum.Unshaded,
                AlbedoColor = new Color(0.18f, 0.85f, 1.0f, 0.52f),
                Transparency = BaseMaterial3D.TransparencyEnum.Alpha,
                CullMode = BaseMaterial3D.CullModeEnum.Disabled
            },
            CastShadow = GeometryInstance3D.ShadowCastingSetting.Off
        };
        AddChild(_previewFloodNode);
    }

    private void ProcessGameEvents(bool instant)
    {
        var events = _game.DrainEvents();
        foreach (var ev in events)
        {
            switch (ev)
            {
                case MoveEvent mv:
                    if (!instant) _unitVisualizer.EnqueuePath(mv.UnitId, mv.Path, mv.PathHeights);
                    _audio.Play(SoundCue.Step);
                    break;

                case AttackEvent atk:
                    _anim.SpawnShotTracer(
                        new Vector3((float)atk.From.x, (float)atk.From.y, (float)atk.From.z),
                        new Vector3((float)atk.To.x, (float)atk.To.y, (float)atk.To.z),
                        new Color(1.0f, 0.90f, 0.35f));
                    _audio.Play(SoundCue.Shot);
                    break;

                case OverwatchEvent ow:
                    _anim.SpawnShotTracer(
                        new Vector3((float)ow.From.x, (float)ow.From.y, (float)ow.From.z),
                        new Vector3((float)ow.To.x, (float)ow.To.y, (float)ow.To.z),
                        new Color(1.0f, 0.95f, 0.25f));
                    _audio.Play(SoundCue.Overwatch);
                    break;

                case TrapTriggeredEvent:
                    _anim.TriggerShake(0.16f, 0.20f);
                    _audio.Play(SoundCue.SpringTrap);
                    break;

                case TerrainEditEvent te:
                    switch (te.Kind)
                    {
                        case "Dig":
                            _anim.TriggerShake(0.10f, 0.14f);
                            _audio.Play(SoundCue.Dig);
                            break;
                        case "Raise":
                            _audio.Play(SoundCue.Raise);
                            break;
                        case "Blast":
                            _anim.SpawnBlastRing(new Vector3((float)te.Center.x, (float)te.Center.y, (float)te.Center.z));
                            if (!instant) _anim.SpawnDebrisBurst(new Vector3((float)te.Center.x, (float)te.Center.y, (float)te.Center.z), te.Material, 8);
                            _audio.Play(SoundCue.Blast);
                            break;
                        case "Cut":
                            _anim.TriggerShake(0.14f, 0.18f);
                            if (!instant) _anim.SpawnDebrisBurst(new Vector3((float)te.Center.x, (float)te.Center.y, (float)te.Center.z), te.Material, 5);
                            _audio.Play(SoundCue.Cut);
                            break;
                        case "Reinforce":
                            _audio.Play(SoundCue.Reinforce);
                            break;
                        case "Tremor":
                            _anim.TriggerShake(0.28f, 0.35f);
                            _anim.SpawnFlashLight(new Vector3((float)te.Center.x, (float)te.Center.y + 0.5f, (float)te.Center.z), new Color(1.0f, 0.72f, 0.2f), 4.0f, 8.0f, 0.35f);
                            if (!instant) _anim.SpawnDebrisBurst(new Vector3((float)te.Center.x, (float)te.Center.y, (float)te.Center.z), MaterialKind.Stone, 7);
                            _audio.Play(SoundCue.Tremor);
                            break;
                        case "SpireBridge":
                            _audio.Play(SoundCue.Raise);
                            break;
                        case "TectonicSurge":
                            _anim.TriggerShake(0.24f, 0.28f);
                            _anim.SpawnFlashLight(new Vector3((float)te.Center.x, (float)te.Center.y + 0.5f, (float)te.Center.z), new Color(1.0f, 0.80f, 0.28f), 3.8f, 7.5f, 0.32f);
                            _audio.Play(SoundCue.Tremor);
                            break;
                    }
                    break;

                case AqueductBreachEvent abe:
                    _anim.SpawnAqueductCascade(new Vector3((float)abe.Origin.x, (float)abe.Origin.y, (float)abe.Origin.z));
                    _anim.TriggerShake(0.32f, 0.45f);
                    _audio.Play(SoundCue.WaterSplash);
                    break;

                case GrappleEvent ge:
                    _anim.SpawnGrappleLine(
                        new Vector3((float)ge.From.x, (float)ge.From.y, (float)ge.From.z),
                        new Vector3((float)ge.To.x, (float)ge.To.y, (float)ge.To.z));
                    _audio.Play(SoundCue.PhaseSwap);
                    break;

                case ChunkFallEvent cf:
                    if (!instant)
                    {
                        _anim.SpawnFallingChunk(
                            cf.MeshBeforeDrop,
                            cf.Material,
                            cf.DropDistance,
                            new Vector3((float)cf.LandingCenter.x, (float)cf.LandingCenter.y, (float)cf.LandingCenter.z));
                    }
                    _audio.Play(SoundCue.Collapse);
                    break;

                case RubbleShatterEvent rs:
                    _anim.SpawnFlashLight(new Vector3((float)rs.Center.x, (float)rs.Center.y + 0.5f, (float)rs.Center.z), new Color(1.0f, 0.65f, 0.25f), 3.0f, 6.0f, 0.28f);
                    if (!instant) _anim.SpawnDebrisBurst(new Vector3((float)rs.Center.x, (float)rs.Center.y, (float)rs.Center.z), rs.Material, 8);
                    _audio.Play(SoundCue.RubbleShatter);
                    break;

                case BoulderRollEvent br:
                    _anim.TriggerShake(0.26f, 0.35f);
                    if (!instant && br.Path.Count > 0)
                        _anim.SpawnDebrisBurst(new Vector3((float)br.Path[^1].x, (float)br.Path[^1].y, (float)br.Path[^1].z), MaterialKind.Stone, 8);
                    _audio.Play(SoundCue.Collapse);
                    break;

                case SinkholeCollapseEvent sc:
                    _anim.TriggerShake(0.22f, 0.28f);
                    if (!instant) _anim.SpawnDebrisBurst(new Vector3((float)sc.Center.x, (float)sc.Center.y, (float)sc.Center.z), MaterialKind.Earth, 7);
                    _audio.Play(SoundCue.Collapse);
                    break;

                case GeyserEruptEvent ge2:
                    _anim.SpawnBlastRing(new Vector3((float)ge2.Origin.x, (float)ge2.Origin.y + 0.2f, (float)ge2.Origin.z), 1.8f);
                    _anim.TriggerShake(0.18f, 0.22f);
                    _audio.Play(SoundCue.WaterSplash);
                    break;

                case PillarToppleEvent pt:
                    _anim.TriggerShake(0.28f, 0.36f);
                    if (!instant)
                    {
                        var impact = pt.HingeOrigin + pt.FallDirection * 2.0;
                        _anim.SpawnDebrisBurst(new Vector3((float)impact.x, (float)impact.y, (float)impact.z), MaterialKind.Stone, 9);
                    }
                    _audio.Play(SoundCue.Collapse);
                    break;

                case PushEvent pe:
                    if (!instant) _unitVisualizer.EnqueueStep(pe.TargetId, pe.To, pe.ToY);
                    _anim.TriggerShake(0.12f, 0.16f);
                    _audio.Play(SoundCue.Push);
                    break;

                case ElementEvent ee:
                    _audio.Play(ee.Kind switch
                    {
                        "Flood" => SoundCue.WaterSplash,
                        "Freeze" => SoundCue.Freeze,
                        "Ignite" or "Steam" => SoundCue.Ignite,
                        "Shock" => SoundCue.Shock,
                        _ => SoundCue.UiClick
                    });
                    if (ee.Kind == "Shock")
                    {
                        _anim.TriggerShake(0.16f, 0.20f);
                        _anim.SpawnFlashLight(new Vector3((float)ee.Center.x, (float)ee.Center.y + 0.6f, (float)ee.Center.z), new Color(0.35f, 0.90f, 1.0f), 4.5f, 9.0f, 0.30f);
                    }
                    break;

                case HazardEvent:
                    _anim.TriggerShake(0.22f, 0.28f);
                    break;

                case FloatingTextEvent ft:
                    _anim.SpawnFloatingText(
                        new Vector3((float)ft.WorldPos.x, (float)ft.WorldPos.y, (float)ft.WorldPos.z),
                        ft.Text,
                        AnimationManager.ColorFromTag(ft.ColorTag));
                    break;
            }
        }

        if (_game.Phase == TurnPhase.Victory) _audio.Play(SoundCue.Victory);
        else if (_game.Phase == TurnPhase.Defeat) _audio.Play(SoundCue.Defeat);
    }

    private void RefreshAllVisuals(bool instantUnits = false)
    {
        ApplyArenaAtmosphere(_game.Preset);
        float wl = (float)_game.World.WaterLevel;
        float cutMaxY = CutawayHeights[Math.Clamp(_cutawayTierIndex, 0, CutawayHeights.Length - 1)];
        foreach (var kv in _terrainNodes)
        {
            DMesh3 layerMesh = kv.Key == MaterialKind.Water
                ? _game.World.WaterMesh
                : _game.World.ExtractMaterialMesh(kv.Key);
            kv.Value.Mesh = MeshConverter.ToGodotArrayMesh(layerMesh);
            if (kv.Value.MaterialOverride is ShaderMaterial sm)
            {
                sm.SetShaderParameter("u_water_level", wl);
                sm.SetShaderParameter("u_cutaway_max_y", cutMaxY);
            }
        }

        _gridNode.Mesh = GridOverlayRenderer.BuildSurfaceGridMesh(_game);
        _scorchOverlayNode.Mesh = MeshConverter.ToGodotArrayMesh(_game.World.ScorchOverlay);
        _frostOverlayNode.Mesh = MeshConverter.ToGodotArrayMesh(_game.World.FrostOverlay);
        _steamCloudNode.Mesh = BuildSteamCloudsMesh();
        _fireMarkersNode.Mesh = BuildFireMarkersMesh();
        _shockArcsNode.Mesh = BuildShockArcsMesh();
        _trapsNode.Mesh = BuildTrapsMesh();
        SyncNaturalTrapVisuals();
        EnsureUvAtlasLensCache();
        _uvAtlasOverlayNode.Mesh = _lensMode == TacticalLensMode.UvAtlasCharts ? _uvLensCachedTriMesh : null;
        _lensOverlayNode.Mesh = BuildLensMesh();
        _dresser.Rebuild(_game);
        SyncDynamicLights();
        _unitVisualizer.Sync(_game, showReachable: _verbMode == VerbMode.Move, showLosLines: true, _hoveredCell, _verbMode, instantUnits);
        UpdateGhostPreview();
        _audio.UpdateAmbience(_game.World.FireCells.Count, _game.World.WaterMesh.TriangleCount > 0);
        _hud.Refresh(_game, _campaign, _verbMode, _lensMode, _raiseAsRamp, _raiseFacing, _cutOrientation, _hoveredCell, _cachedPreview, _audio.Muted, new Vector2(_camTarget.X, _camTarget.Z), _actionErrorBannerText);
    }

    private void SyncDynamicLights()
    {
        foreach (Node ch in _dynamicLightsRoot.GetChildren())
            ch.QueueFree();
        _fireLights.Clear();

        int fireBudget = 0;
        foreach (var (fx, fz) in _game.World.FireCells)
        {
            if (fireBudget++ >= 6) break;
            double y = _game.World.TryGetTopSolidSurface(fx + 0.5, fz + 0.5, out var h) ? h.Y : 0.0;
            var fl = new OmniLight3D
            {
                Position = new Vector3(fx + 0.5f, (float)y + 0.85f, fz + 0.5f),
                LightColor = new Color(1.0f, 0.52f, 0.14f),
                LightEnergy = 2.2f,
                OmniRange = 5.5f,
                ShadowEnabled = false
            };
            _dynamicLightsRoot.AddChild(fl);
            _fireLights.Add(fl);
        }

        foreach (var bc in _game.World.BeaconCells)
        {
            if (!_game.IsBeaconIntact(bc) || !_game.World.TryGetTopSolidSurface(bc.X + 0.5, bc.Z + 0.5, out var bh))
                continue;
            _dynamicLightsRoot.AddChild(new OmniLight3D
            {
                Position = new Vector3(bc.X + 0.5f, (float)bh.Y + 0.8f, bc.Z + 0.5f),
                LightColor = new Color(0.35f, 0.85f, 1.0f),
                LightEnergy = 2.0f,
                OmniRange = 6.0f,
                ShadowEnabled = false
            });
        }

        var colossus = _game.GetUnit("colossus");
        if (colossus != null && colossus.IsAlive)
        {
            _dynamicLightsRoot.AddChild(new OmniLight3D
            {
                Position = new Vector3(colossus.Position.X + 0.5f, (float)colossus.WorldY + 3.3f, colossus.Position.Z + 1.5f),
                LightColor = colossus.IsStaggered ? new Color(0.35f, 0.85f, 1.0f) : new Color(1.0f, 0.65f, 0.18f),
                LightEnergy = 1.05f,
                OmniRange = 7.0f,
                ShadowEnabled = false
            });
        }
    }

    private ArrayMesh? BuildTrapsMesh()
    {
        if (_game.SpringTraps.Count == 0) return null;
        var verts = new List<Vector3>();
        foreach (var tr in _game.SpringTraps)
        {
            double y = _game.World.TryGetTopSolidSurface(tr.Cell.X + 0.5, tr.Cell.Z + 0.5, out var h) ? h.Y + 0.06 : 0.1;
            var c = new Vector3(tr.Cell.X + 0.5f, (float)y, tr.Cell.Z + 0.5f);
            float r = 0.38f;
            verts.Add(c + new Vector3(-r, 0, 0)); verts.Add(c + new Vector3(0, 0, -r));
            verts.Add(c + new Vector3(0, 0, -r)); verts.Add(c + new Vector3(r, 0, 0));
            verts.Add(c + new Vector3(r, 0, 0)); verts.Add(c + new Vector3(0, 0, r));
            verts.Add(c + new Vector3(0, 0, r)); verts.Add(c + new Vector3(-r, 0, 0));
            if (tr.Orientation == CutOrientation.NorthSouth)
            {
                verts.Add(c + new Vector3(0, 0.02f, -0.45f)); verts.Add(c + new Vector3(0, 0.02f, 0.45f));
            }
            else
            {
                verts.Add(c + new Vector3(-0.45f, 0.02f, 0)); verts.Add(c + new Vector3(0.45f, 0.02f, 0));
            }
        }
        var mesh = new ArrayMesh();
        var arrays = new global::Godot.Collections.Array();
        arrays.Resize((int)Mesh.ArrayType.Max);
        arrays[(int)Mesh.ArrayType.Vertex] = verts.ToArray();
        mesh.AddSurfaceFromArrays(Mesh.PrimitiveType.Lines, arrays);
        return mesh;
    }

    private void SyncNaturalTrapVisuals()
    {
        foreach (Node ch in _naturalTrapsRoot.GetChildren())
            ch.QueueFree();

        TerrainWorld w = _game.World;
        var boulderMat = new StandardMaterial3D { AlbedoColor = new Color(0.46f, 0.44f, 0.40f), Roughness = 0.84f, Metallic = 0.08f };
        foreach (var b in w.Boulders)
        {
            if (b.Settled) continue;
            DMesh3 rock = TerrainMeshOps.CreateFacetedRock(new g3.Vector3d(0, 0, 0), b.Radius, b.Seed);
            _naturalTrapsRoot.AddChild(new MeshInstance3D
            {
                Mesh = MeshConverter.ToGodotArrayMesh(rock),
                Position = new Vector3((float)b.Position.x, (float)b.Position.y, (float)b.Position.z),
                MaterialOverride = boulderMat
            });
        }

        var sinkMat = new StandardMaterial3D
        {
            ShadingMode = BaseMaterial3D.ShadingModeEnum.Unshaded,
            AlbedoColor = new Color(0.95f, 0.65f, 0.22f, 0.80f),
            Transparency = BaseMaterial3D.TransparencyEnum.Alpha
        };
        foreach (var sk in w.Sinkholes)
        {
            if (sk.Collapsed) continue;
            _naturalTrapsRoot.AddChild(new MeshInstance3D
            {
                Mesh = new TorusMesh { InnerRadius = 0.30f, OuterRadius = 0.42f, Rings = 12, RingSegments = 6 },
                Position = new Vector3(sk.Cell.X + 0.5f, (float)sk.SurfaceY + 0.05f, sk.Cell.Z + 0.5f),
                MaterialOverride = sinkMat,
                CastShadow = GeometryInstance3D.ShadowCastingSetting.Off
            });
        }

        foreach (var gy in w.Geysers)
        {
            var coneMat = new StandardMaterial3D
            {
                AlbedoColor = gy.IsPrimed ? new Color(0.32f, 0.90f, 1.0f) : new Color(0.35f, 0.32f, 0.30f),
                EmissionEnabled = gy.IsPrimed,
                Emission = new Color(0.24f, 0.85f, 1.0f),
                EmissionEnergyMultiplier = gy.IsPrimed ? 2.4f : 0f,
                Roughness = 0.72f
            };
            _naturalTrapsRoot.AddChild(new MeshInstance3D
            {
                Mesh = new CylinderMesh { TopRadius = 0.24f, BottomRadius = 0.42f, Height = 0.22f, RadialSegments = 10 },
                Position = new Vector3(gy.Cell.X + 0.5f, (float)gy.SurfaceY + 0.09f, gy.Cell.Z + 0.5f),
                MaterialOverride = coneMat
            });
        }

        var oilMat = new StandardMaterial3D
        {
            AlbedoColor = new Color(0.06f, 0.05f, 0.08f, 0.92f),
            Metallic = 0.35f,
            Roughness = 0.08f,
            Transparency = BaseMaterial3D.TransparencyEnum.Alpha
        };
        foreach (var (ox, oz) in w.OilCells)
        {
            double oy = w.TryGetTopSolidSurface(ox + 0.5, oz + 0.5, out var oh) ? oh.Y + 0.035 : 0.04;
            _naturalTrapsRoot.AddChild(new MeshInstance3D
            {
                Mesh = new CylinderMesh { TopRadius = 0.44f, BottomRadius = 0.46f, Height = 0.03f, RadialSegments = 12 },
                Position = new Vector3(ox + 0.5f, (float)oy, oz + 0.5f),
                MaterialOverride = oilMat,
                CastShadow = GeometryInstance3D.ShadowCastingSetting.Off
            });
        }
    }

    private ArrayMesh? BuildLensMesh()
    {
        if (_lensMode == TacticalLensMode.None)
            return null;

        var verts = new List<Vector3>();
        var colors = new List<Color>();

        if (_lensMode == TacticalLensMode.ContoursAndFlood)
        {
            var segs = TerrainAnalysis.ComputeIsoContours(_game.World, 0.5);
            foreach (var seg in segs)
            {
                Color col = seg.IsWaterline
                    ? new Color(0.18f, 0.95f, 1.0f, 0.95f)
                    : new Color(1.0f, 0.84f, 0.32f, 0.65f);
                verts.Add(new Vector3((float)seg.A.x, (float)seg.A.y + 0.03f, (float)seg.A.z));
                verts.Add(new Vector3((float)seg.B.x, (float)seg.B.y + 0.03f, (float)seg.B.z));
                colors.Add(col);
                colors.Add(col);
            }
        }
        else if (_lensMode == TacticalLensMode.StructuralStress)
        {
            var stressed = TerrainAnalysis.ComputeStructuralStressMap(_game.World, 1.25);
            foreach (var sc in stressed)
            {
                Color col = sc.Thickness < 0.85
                    ? new Color(1.0f, 0.22f, 0.22f, 0.95f)
                    : new Color(1.0f, 0.62f, 0.14f, 0.90f);
                float x0 = sc.Cell.X + 0.06f, x1 = sc.Cell.X + 0.94f;
                float z0 = sc.Cell.Z + 0.06f, z1 = sc.Cell.Z + 0.94f;
                float y = (float)sc.WorldPos.y + 0.12f;
                verts.Add(new Vector3(x0, y, z0)); verts.Add(new Vector3(x1, y, z0));
                verts.Add(new Vector3(x1, y, z0)); verts.Add(new Vector3(x1, y, z1));
                verts.Add(new Vector3(x1, y, z1)); verts.Add(new Vector3(x0, y, z1));
                verts.Add(new Vector3(x0, y, z1)); verts.Add(new Vector3(x0, y, z0));
                for (int k = 0; k < 8; k++) colors.Add(col);
            }
        }
        else if (_lensMode == TacticalLensMode.UvAtlasCharts)
        {
            return _uvLensCachedSeamLines;
        }
        else if (_lensMode == TacticalLensMode.DangerLos)
        {
            var enemies = _game.AliveEnemies.ToList();
            int step = _game.World.Width > 36 ? 3 : 2;
            for (int gx = 2; gx < _game.World.Width - 2; gx += step)
            {
                for (int gz = 2; gz < _game.World.Depth - 2; gz += step)
                {
                    var cell = new GridCoord(gx, gz);
                    var info = _game.GetCellInfo(cell);
                    if (!info.Exists || !info.Walkable) continue;
                    int threats = 0;
                    foreach (var e in enemies)
                    {
                        if (e.Position.EuclideanDistance(cell) <= GameState.AttackRange &&
                            LineOfSight.EvaluateCells(_game.World, e.Position, e.WorldY, cell, info.Y).HasLineOfSight)
                            threats++;
                    }
                    Color col = threats == 0
                        ? new Color(0.25f, 0.90f, 0.45f, 0.55f)
                        : (threats == 1 ? new Color(1.0f, 0.78f, 0.20f, 0.75f) : new Color(1.0f, 0.20f, 0.20f, 0.92f));
                    float y = (float)info.Y + 0.07f;
                    var p0 = new Vector3(gx + 0.15f, y, gz + 0.15f);
                    var p1 = new Vector3(gx + 0.85f, y, gz + 0.85f);
                    var p2 = new Vector3(gx + 0.85f, y, gz + 0.15f);
                    var p3 = new Vector3(gx + 0.15f, y, gz + 0.85f);
                    verts.Add(p0); verts.Add(p1); colors.Add(col); colors.Add(col);
                    verts.Add(p2); verts.Add(p3); colors.Add(col); colors.Add(col);
                }
            }
        }

        if (verts.Count == 0)
            return null;

        var mesh = new ArrayMesh();
        var arrays = new global::Godot.Collections.Array();
        arrays.Resize((int)Mesh.ArrayType.Max);
        arrays[(int)Mesh.ArrayType.Vertex] = verts.ToArray();
        arrays[(int)Mesh.ArrayType.Color] = colors.ToArray();
        mesh.AddSurfaceFromArrays(Mesh.PrimitiveType.Lines, arrays);
        return mesh;
    }

    private void EnsureUvAtlasLensCache()
    {
        if (_lensMode != TacticalLensMode.UvAtlasCharts)
            return;

        string key = $"{_game.Preset}:{_game.Seed}:{_game.TerrainEditsCount}:{_game.World.CountMaterialTriangles(MaterialKind.Stone)}:{_game.World.CountMaterialTriangles(MaterialKind.Wood)}";
        if (_uvLensCacheKey == key && _uvLensCachedTriMesh != null)
            return;

        _uvLensCacheKey = key;
        var triSt = new SurfaceTool();
        triSt.Begin(Mesh.PrimitiveType.Triangles);
        var seamVerts = new List<Vector3>();
        var seamColors = new List<Color>();

        foreach (MaterialKind mat in new[] { MaterialKind.Stone, MaterialKind.Wood })
        {
            DMesh3 src = _game.World.ExtractMaterialMesh(mat);
            if (src.TriangleCount == 0 || src.TriangleCount > 1400)
                continue;

            UvAtlasBundle bundle = MeshDeformationOps.BuildUvAtlas(src, mat, $"UVAtlas:{mat}", _game.World.Log);
            if (bundle.AtlasMesh.TriangleCount == 0)
                continue;

            var am = MeshConverter.ToGodotArrayMeshWithAtlasUvs(
                bundle.AtlasMesh, bundle.Uvs, bundle.TriangleChart, colorByChart: true, normalLift: 0.022f);
            var arr = am.SurfaceGetArrays(0);
            var v = (Vector3[])arr[(int)Mesh.ArrayType.Vertex];
            var n = (Vector3[])arr[(int)Mesh.ArrayType.Normal];
            var c = (Color[])arr[(int)Mesh.ArrayType.Color];
            var idx = (int[])arr[(int)Mesh.ArrayType.Index];
            for (int i = 0; i < idx.Length; i++)
            {
                int vi = idx[i];
                triSt.SetNormal(n[vi]);
                triSt.SetColor(c[vi]);
                triSt.AddVertex(v[vi]);
            }

            MeshConverter.AppendUvSeamLines(bundle.AtlasMesh, seamVerts, seamColors, new Color(1.0f, 1.0f, 1.0f, 0.96f), lift: 0.042f);
        }

        _uvLensCachedTriMesh = triSt.Commit();
        if (seamVerts.Count > 0)
        {
            var seamMesh = new ArrayMesh();
            var arrays = new global::Godot.Collections.Array();
            arrays.Resize((int)Mesh.ArrayType.Max);
            arrays[(int)Mesh.ArrayType.Vertex] = seamVerts.ToArray();
            arrays[(int)Mesh.ArrayType.Color] = seamColors.ToArray();
            seamMesh.AddSurfaceFromArrays(Mesh.PrimitiveType.Lines, arrays);
            _uvLensCachedSeamLines = seamMesh;
        }
        else
        {
            _uvLensCachedSeamLines = null;
        }
    }

    private ArrayMesh? BuildSteamCloudsMesh()
    {
        if (_game.World.SteamClouds.Count == 0) return null;
        var st = new SurfaceTool();
        st.Begin(Mesh.PrimitiveType.Triangles);
        var puffMesh = new SphereMesh { Radius = 0.44f, Height = 0.72f, RadialSegments = 10, Rings = 5 };
        var offsets = new[]
        {
            new Vector3(0.32f, 0.35f, 0.34f),
            new Vector3(0.68f, 0.42f, 0.42f),
            new Vector3(0.45f, 0.48f, 0.68f),
            new Vector3(0.50f, 0.85f, 0.50f),
            new Vector3(0.52f, 1.32f, 0.48f)
        };
        foreach (var (sx, sz) in _game.World.SteamClouds.Keys)
        {
            double y = _game.World.TryGetWaterSurface(sx + 0.5, sz + 0.5, out double wy)
                ? wy
                : (_game.World.TryGetTopSolidSurface(sx + 0.5, sz + 0.5, out var h) ? h.Y : 0.0);

            var arr = puffMesh.GetMeshArrays();
            var verts = (Vector3[])arr[(int)Mesh.ArrayType.Vertex];
            var norms = (Vector3[])arr[(int)Mesh.ArrayType.Normal];
            var indices = (int[])arr[(int)Mesh.ArrayType.Index];
            foreach (var off in offsets)
            {
                Vector3 center = new(sx + off.X, (float)y + off.Y, sz + off.Z);
                for (int i = 0; i < indices.Length; i++)
                {
                    int vi = indices[i];
                    st.SetNormal(norms[vi]);
                    st.AddVertex(verts[vi] + center);
                }
            }
        }
        return st.Commit();
    }

    private void UpdateGhostPreview()
    {
        _previewCollapseNode.Mesh = null;
        _previewFloodNode.Mesh = null;

        if (_hoveredCell == null || _game.Phase != TurnPhase.PlayerTurn || _inReplay)
        {
            _previewNode.Mesh = null;
            _cachedPreview = null;
            return;
        }

        GridCoord cell = _hoveredCell.Value;
        Unit? sel = _game.GetUnit(_game.SelectedUnitId);
        if (sel == null)
        {
            _previewNode.Mesh = null;
            _cachedPreview = null;
            return;
        }

        DMesh3? ghost = null;
        bool inRange = true;
        double bonusRange = _game.ElementBonusRange;
        switch (_verbMode)
        {
            case VerbMode.Dig:
                inRange = sel.Position.EuclideanDistance(cell) <= TerrainActions.DigRange && sel.Ap >= TerrainActions.DigApCost;
                ghost = TerrainActions.BuildDigTool(_game.World, cell, out _, out var hitMat);
                inRange = inRange && MaterialProperties.IsDiggable(hitMat);
                break;
            case VerbMode.Raise:
                int raiseCost = (_raiseAsRamp && _game.EarthReserve < 2.0) ? TerrainActions.RaiseRampApCost : TerrainActions.RaiseWallApCost;
                inRange = sel.Position.EuclideanDistance(cell) <= TerrainActions.RaiseRange && sel.Ap >= raiseCost && _game.GetAliveUnitAt(cell) == null;
                ghost = TerrainActions.BuildRaiseTool(_game.World, cell, _raiseAsRamp, _raiseFacing);
                break;
            case VerbMode.Blast:
                inRange = sel.Position.EuclideanDistance(cell) <= TerrainActions.BlastRange && sel.Ap >= TerrainActions.BlastApCost && sel.BlastCharges > 0;
                ghost = TerrainActions.BuildBlastTool(_game.World, cell, out _);
                break;
            case VerbMode.Cut:
                inRange = sel.Position.EuclideanDistance(cell) <= TerrainActions.CutRange && sel.Ap >= TerrainActions.CutApCost;
                ghost = TerrainActions.BuildCutTool(_game.World, cell, _cutOrientation);
                break;
            case VerbMode.Freeze:
                inRange = sel.Position.EuclideanDistance(cell) <= ElementalSimulation.FreezeRange + bonusRange && sel.Ap >= ElementalSimulation.FreezeApCost;
                ghost = ElementalSimulation.BuildFreezeTool(_game.World, cell);
                break;
            case VerbMode.Ignite:
                inRange = sel.Position.EuclideanDistance(cell) <= ElementalSimulation.IgniteRange + bonusRange && sel.Ap >= ElementalSimulation.IgniteApCost;
                double iy = _game.World.TryGetTopSolidSurface(cell.X + 0.5, cell.Z + 0.5, out var ih) ? ih.Y : 0.0;
                ghost = TerrainMeshOps.CreateBox(cell.X + 0.05, iy + 0.02, cell.Z + 0.05, cell.X + 0.95, iy + 0.95, cell.Z + 0.95);
                break;
            case VerbMode.Shock:
                inRange = sel.Position.EuclideanDistance(cell) <= ElementalSimulation.ShockRange + bonusRange && sel.Ap >= ElementalSimulation.ShockApCost;
                double sy = _game.World.TryGetTopSolidSurface(cell.X + 0.5, cell.Z + 0.5, out var sh) ? sh.Y : 0.0;
                ghost = TerrainMeshOps.CreateBox(cell.X + 0.15, sy + 0.02, cell.Z + 0.15, cell.X + 0.85, sy + 1.65, cell.Z + 0.85);
                break;
            case VerbMode.Push:
                inRange = sel.Position.EuclideanDistance(cell) <= TerrainActions.PushRange && sel.Ap >= TerrainActions.PushApCost && _game.GetAliveUnitAt(cell) != null;
                double py = _game.World.TryGetTopSolidSurface(cell.X + 0.5, cell.Z + 0.5, out var ph) ? ph.Y : 0.0;
                ghost = TerrainMeshOps.CreateBox(cell.X + 0.1, py + 0.05, cell.Z + 0.1, cell.X + 0.9, py + 1.4, cell.Z + 0.9);
                break;
            case VerbMode.Reinforce:
            case VerbMode.SpringCut:
                double uy = _game.World.TryGetTopSolidSurface(cell.X + 0.5, cell.Z + 0.5, out var uh) ? uh.Y : 0.0;
                ghost = TerrainMeshOps.CreateBox(cell.X + 0.08, uy + 0.02, cell.Z + 0.08, cell.X + 0.92, uy + 0.45, cell.Z + 0.92);
                break;
            case VerbMode.TectonicSurge:
                inRange = sel.Position.EuclideanDistance(cell) <= TerrainActions.TectonicSurgeRange &&
                          sel.Ap >= TerrainActions.TectonicSurgeApCost &&
                          _game.GetAliveUnitAt(cell) == null;
                ghost = TerrainActions.BuildTectonicSurgeTool(_game.World, cell);
                break;
            case VerbMode.HeroSpecial:
                if (sel.Archetype == UnitArchetype.Ranger)
                {
                    inRange = sel.Position.EuclideanDistance(cell) <= TerrainActions.GrappleRange && sel.Ap >= TerrainActions.GrappleApCost;
                    double gy = _game.World.TryGetTopSolidSurface(cell.X + 0.5, cell.Z + 0.5, out var gh) ? gh.Y : 0.0;
                    ghost = TerrainMeshOps.CreateBox(cell.X + 0.12, gy + 0.02, cell.Z + 0.12, cell.X + 0.88, gy + 1.2, cell.Z + 0.88);
                }
                else if (sel.Archetype == UnitArchetype.Geomancer)
                {
                    inRange = sel.Position.EuclideanDistance(cell) <= TerrainActions.SpireBridgeRange && sel.Ap >= TerrainActions.SpireBridgeApCost;
                    ghost = TerrainActions.BuildSpireBridgeTool(_game.World, sel, cell, _cutOrientation);
                }
                else
                {
                    double hy = _game.World.TryGetTopSolidSurface(cell.X + 0.5, cell.Z + 0.5, out var hh) ? hh.Y : 0.0;
                    ghost = TerrainMeshOps.CreateBox(cell.X + 0.08, hy + 0.02, cell.Z + 0.08, cell.X + 0.92, hy + 0.45, cell.Z + 0.92);
                }
                break;
        }

        if (ghost == null || ghost.TriangleCount == 0)
        {
            _previewNode.Mesh = null;
        }
        else
        {
            if (_previewNode.MaterialOverride is StandardMaterial3D mat)
            {
                mat.AlbedoColor = inRange
                    ? new Color(0.20f, 0.95f, 0.65f, 0.44f)
                    : new Color(0.95f, 0.25f, 0.22f, 0.40f);
            }
            _previewNode.Mesh = MeshConverter.ToGodotArrayMesh(ghost);
        }

        PreviewVerb? pVerb = _verbMode switch
        {
            VerbMode.Dig => PreviewVerb.Dig,
            VerbMode.Raise => PreviewVerb.Raise,
            VerbMode.Blast => PreviewVerb.Blast,
            VerbMode.Cut => PreviewVerb.Cut,
            VerbMode.Freeze => PreviewVerb.Freeze,
            VerbMode.Ignite => PreviewVerb.Ignite,
            VerbMode.Shock => PreviewVerb.Shock,
            VerbMode.Push => PreviewVerb.Push,
            VerbMode.Reinforce => PreviewVerb.Reinforce,
            VerbMode.SpringCut => PreviewVerb.SpringCut,
            VerbMode.TectonicSurge => PreviewVerb.TectonicSurge,
            VerbMode.HeroSpecial => sel.Archetype switch
            {
                UnitArchetype.Vanguard => PreviewVerb.Tremor,
                UnitArchetype.Sapper => PreviewVerb.PhaseSwap,
                UnitArchetype.Ranger => PreviewVerb.Grapple,
                UnitArchetype.Geomancer => PreviewVerb.SpireBridge,
                _ => PreviewVerb.Tremor
            },
            _ => null
        };

        if (pVerb.HasValue && inRange)
        {
            if (_previewCacheCell != cell || _previewCacheVerb != _verbMode ||
                _previewCacheRamp != _raiseAsRamp || _previewCacheFacing != _raiseFacing ||
                _previewCacheCut != _cutOrientation || _cachedPreview == null)
            {
                _cachedPreview = ActionPreviewSimulator.Simulate(
                    _game, sel.Id, pVerb.Value, cell, _raiseAsRamp, _raiseFacing, _cutOrientation);
                _previewCacheCell = cell;
                _previewCacheVerb = _verbMode;
                _previewCacheRamp = _raiseAsRamp;
                _previewCacheFacing = _raiseFacing;
                _previewCacheCut = _cutOrientation;
            }

            if (_cachedPreview.Valid)
            {
                if (_cachedPreview.CollapsingChunks.Count > 0)
                {
                    DMesh3 combinedCollapse = TerrainMeshOps.CombineComponents(_cachedPreview.CollapsingChunks);
                    _previewCollapseNode.Mesh = MeshConverter.ToGodotArrayMesh(combinedCollapse);
                }
                if (_cachedPreview.NewFloodedCells.Count > 0)
                {
                    var st = new SurfaceTool();
                    st.Begin(Mesh.PrimitiveType.Triangles);
                    float wy = (float)_game.World.WaterLevel + 0.04f;
                    foreach (var fc in _cachedPreview.NewFloodedCells)
                    {
                        var a = new Vector3(fc.X + 0.05f, wy, fc.Z + 0.05f);
                        var b = new Vector3(fc.X + 0.95f, wy, fc.Z + 0.05f);
                        var c = new Vector3(fc.X + 0.95f, wy, fc.Z + 0.95f);
                        var d = new Vector3(fc.X + 0.05f, wy, fc.Z + 0.95f);
                        st.AddVertex(a); st.AddVertex(c); st.AddVertex(b);
                        st.AddVertex(a); st.AddVertex(d); st.AddVertex(c);
                    }
                    _previewFloodNode.Mesh = st.Commit();
                }
            }
        }
        else
        {
            _cachedPreview = null;
        }
    }

    private ArrayMesh? BuildFireMarkersMesh()
    {
        if (_game.World.FireCells.Count == 0 && _game.World.BurningOilCells.Count == 0) return null;
        var st = new SurfaceTool();
        st.Begin(Mesh.PrimitiveType.Triangles);
        foreach (var (fx, fz) in _game.World.FireCells.Concat(_game.World.BurningOilCells.Keys).Distinct())
        {
            double y = _game.World.TryGetTopSolidSurface(fx + 0.5, fz + 0.5, out var h) ? h.Y : 0.0;
            Vector3 c = new(fx + 0.5f, (float)y + 0.05f, fz + 0.5f);
            float r = 0.36f;
            float hTop = 0.72f;
            Vector3 p0 = c + new Vector3(-r, 0, -r);
            Vector3 p1 = c + new Vector3(r, 0, -r);
            Vector3 p2 = c + new Vector3(r, 0, r);
            Vector3 p3 = c + new Vector3(-r, 0, r);
            Vector3 tip = c + new Vector3(0, hTop, 0);
            st.AddVertex(p0); st.AddVertex(tip); st.AddVertex(p1);
            st.AddVertex(p1); st.AddVertex(tip); st.AddVertex(p2);
            st.AddVertex(p2); st.AddVertex(tip); st.AddVertex(p3);
            st.AddVertex(p3); st.AddVertex(tip); st.AddVertex(p0);
        }
        return st.Commit();
    }

    private ArrayMesh? BuildShockArcsMesh()
    {
        if (ElementalSimulation.LastShockArcs.Count == 0) return null;
        var mesh = new ArrayMesh();
        var verts = new List<Vector3>();
        foreach (var arc in ElementalSimulation.LastShockArcs)
        {
            var a = new Vector3((float)arc.From.x, (float)arc.From.y, (float)arc.From.z);
            var b = new Vector3((float)arc.To.x, (float)arc.To.y, (float)arc.To.z);
            var mid = (a + b) * 0.5f + new Vector3(0.18f, 0.35f, -0.15f);
            verts.Add(a); verts.Add(mid);
            verts.Add(mid); verts.Add(b);
        }
        var arrays = new global::Godot.Collections.Array();
        arrays.Resize((int)Mesh.ArrayType.Max);
        arrays[(int)Mesh.ArrayType.Vertex] = verts.ToArray();
        mesh.AddSurfaceFromArrays(Mesh.PrimitiveType.Lines, arrays);
        return mesh;
    }

    public override void _Process(double delta)
    {
        float dt = (float)delta;
        _ambienceClock += dt;
        HandleCameraInput(dt);
        _anim.Update(dt);
        _dresser.Update(dt);
        _unitVisualizer.UpdateMovement(dt);
        if (_anim.CurrentCameraShakeOffset.LengthSquared() > 0f)
            UpdateCameraTransform();

        if (_fireLights.Count > 0)
        {
            for (int i = 0; i < _fireLights.Count; i++)
                _fireLights[i].LightEnergy = 2.0f + 0.5f * Mathf.Sin(_ambienceClock * 11f + i * 1.7f);
        }

        if (_actionErrorTimer > 0f)
        {
            _actionErrorTimer -= dt;
            if (_actionErrorTimer <= 0f)
            {
                _actionErrorBannerText = null;
                _hud.Refresh(_game, _campaign, _verbMode, _lensMode, _raiseAsRamp, _raiseFacing, _cutOrientation, _hoveredCell, _cachedPreview, _audio.Muted, new Vector2(_camTarget.X, _camTarget.Z), null);
            }
        }

        if (_inReplay && _replayPlaying && _liveGameBackup != null)
        {
            _replayTimer += dt;
            if (_replayTimer >= 0.9f)
            {
                _replayTimer = 0f;
                if (_replayIndex + 1 < _liveGameBackup.ReplayFramesJson.Count)
                    StepReplay(1);
                else
                {
                    _replayPlaying = false;
                    _hud.SetReplayUi(true, _replayIndex, _liveGameBackup.ReplayFramesJson.Count, false);
                }
            }
        }

        if (_captureFramesRemaining > 0)
        {
            _captureFramesRemaining--;
            if (_captureFramesRemaining == 0 && !string.IsNullOrEmpty(_captureStepPath))
            {
                string? dir = Path.GetDirectoryName(_captureStepPath);
                if (!string.IsNullOrEmpty(dir))
                    Directory.CreateDirectory(dir);

                GetViewport().GetTexture().GetImage().SavePng(_captureStepPath);
                GD.Print($"Captured screenshot ({_demoState ?? "default"})");
                GetTree().Quit();
            }
        }
    }

    private void HandleCameraInput(float dt)
    {
        float panSpeed = (_game.World.Width > 36 ? 26f : 14f) * dt;
        var forward = new Vector3(-Mathf.Sin(Mathf.DegToRad(_camYawDeg)), 0, -Mathf.Cos(Mathf.DegToRad(_camYawDeg))).Normalized();
        var right = new Vector3(forward.Z, 0, -forward.X);

        bool moved = false;
        if (Input.IsKeyPressed(Key.W) || Input.IsKeyPressed(Key.Up)) { _camTarget += forward * panSpeed; moved = true; }
        if (Input.IsKeyPressed(Key.S) || Input.IsKeyPressed(Key.Down)) { _camTarget -= forward * panSpeed; moved = true; }
        if (Input.IsKeyPressed(Key.D) || Input.IsKeyPressed(Key.Right)) { _camTarget += right * panSpeed; moved = true; }
        if (Input.IsKeyPressed(Key.A) || Input.IsKeyPressed(Key.Left)) { _camTarget -= right * panSpeed; moved = true; }
        if (Input.IsKeyPressed(Key.Q)) { _camYawDeg -= 65f * dt; moved = true; }
        if (Input.IsKeyPressed(Key.E)) { _camYawDeg += 65f * dt; moved = true; }

        if (moved)
        {
            _camTarget.X = Mathf.Clamp(_camTarget.X, 0f, _game.World.Width);
            _camTarget.Z = Mathf.Clamp(_camTarget.Z, 0f, _game.World.Depth);
            UpdateCameraTransform();
        }
    }

    public override void _UnhandledInput(InputEvent @event)
    {
        if (@event is InputEventKey key && key.Pressed && !key.Echo)
        {
            if (key.Keycode == Key.Escape && !_hud.IsTitleVisible)
            {
                _hud.TogglePause(SaveLoadSystem.ListSlots(SaveDirectory));
                return;
            }
            if (_hud.IsTitleVisible || _hud.IsPauseVisible)
                return;

            if (key.Keycode == Key.Key1) { SelectHeroSlot(0); }
            else if (key.Keycode == Key.Key2) { SelectHeroSlot(1); }
            else if (key.Keycode == Key.Key3) { SelectHeroSlot(2); }
            else if (key.Keycode == Key.Key4) { SelectHeroSlot(3); }
            else if (key.Keycode == Key.Key5) { SelectHeroSlot(4); }
            else if (key.Keycode == Key.F)
            {
                Unit? sel = _game.GetUnit(_game.SelectedUnitId);
                if (HeroLoadouts.HasVerb(sel, CombatVerb.HeroSpecial))
                {
                    _verbMode = VerbMode.HeroSpecial;
                    InvalidatePreviewCache();
                    RefreshAllVisuals();
                }
            }
            else if (key.Keycode == Key.G) { ExecuteDash(); }
            else if (key.Keycode == Key.C) { ToggleOverview(); }
            else if (key.Keycode == Key.L) { CycleLensMode(); }
            else if (key.Keycode == Key.Pageup)
            {
                _cutawayTierIndex = Math.Max(0, _cutawayTierIndex - 1);
                RefreshAllVisuals();
            }
            else if (key.Keycode == Key.Pagedown)
            {
                _cutawayTierIndex = Math.Min(CutawayHeights.Length - 1, _cutawayTierIndex + 1);
                RefreshAllVisuals();
            }
            else if (key.Keycode == Key.F3) { _hud.ToggleProfiler(); RefreshAllVisuals(); }
            else if (key.Keycode == Key.R) { RotateActiveTool(); InvalidatePreviewCache(); RefreshAllVisuals(); }
            else if (key.Keycode == Key.Z) { UndoLastAction(); }
            else if (key.Keycode == Key.F5) { SaveMatch(); }
            else if (key.Keycode == Key.F9) { LoadMatch(); }
            else if (key.Keycode == Key.M) { ToggleMute(); }
            else if (key.Keycode == Key.H) { _hud.ToggleTutorial(); }
            else if (key.Keycode == Key.Tab) { CycleSelectedUnit(); }
            else if (key.Keycode == Key.Space) { EndTurn(); }
        }
        else if (@event is InputEventMouseButton mb)
        {
            float maxDist = Math.Max(52f, _game.World.Width * 1.45f);
            if (mb.ButtonIndex == MouseButton.Left && mb.Pressed && !_hud.IsTitleVisible && !_hud.IsPauseVisible && !_inReplay)
                HandleLeftClick(mb.Position);
            else if (mb.ButtonIndex == MouseButton.Right)
                _orbitDragging = mb.Pressed;
            else if (mb.ButtonIndex == MouseButton.WheelUp && mb.Pressed)
            {
                _camDistance = Mathf.Clamp(_camDistance - 2.6f, 10f, maxDist);
                UpdateCameraTransform();
            }
            else if (mb.ButtonIndex == MouseButton.WheelDown && mb.Pressed)
            {
                _camDistance = Mathf.Clamp(_camDistance + 2.6f, 10f, maxDist);
                UpdateCameraTransform();
            }
        }
        else if (@event is InputEventMouseMotion mm)
        {
            if (_orbitDragging)
            {
                _camYawDeg -= mm.Relative.X * 0.35f;
                _camPitchDeg = Mathf.Clamp(_camPitchDeg + mm.Relative.Y * 0.30f, 18f, 75f);
                UpdateCameraTransform();
            }
            else if (_captureStepPath == null && !_hud.IsTitleVisible && !_hud.IsPauseVisible && !_inReplay)
            {
                GridCoord? picked = TryPickCell(mm.Position, out GridCoord cell) ? cell : null;
                if (picked != _hoveredCell)
                {
                    _hoveredCell = picked;
                    _unitVisualizer.Sync(_game, showReachable: _verbMode == VerbMode.Move, showLosLines: true, _hoveredCell, _verbMode);
                    UpdateGhostPreview();
                    _hud.Refresh(_game, _campaign, _verbMode, _lensMode, _raiseAsRamp, _raiseFacing, _cutOrientation, _hoveredCell, _cachedPreview, _audio.Muted, new Vector2(_camTarget.X, _camTarget.Z), _actionErrorBannerText);
                }
            }
        }
    }

    private void SelectHeroSlot(int slotIndex)
    {
        Unit? sel = _game.GetUnit(_game.SelectedUnitId);
        if (sel == null) return;
        var loadout = HeroLoadouts.GetLoadout(sel.Archetype);
        if (slotIndex < 0 || slotIndex >= loadout.Count) return;

        _verbMode = CombatToVerb(loadout[slotIndex]);
        InvalidatePreviewCache();
        RefreshAllVisuals();
    }

    private void ClampVerbToSelectedHero()
    {
        Unit? sel = _game.GetUnit(_game.SelectedUnitId);
        if (sel != null && !HeroLoadouts.HasVerb(sel, VerbToCombat(_verbMode)))
            _verbMode = VerbMode.Move;
    }

    private static CombatVerb VerbToCombat(VerbMode mode) => mode switch
    {
        VerbMode.Move => CombatVerb.Move,
        VerbMode.Attack => CombatVerb.Attack,
        VerbMode.Dig => CombatVerb.Dig,
        VerbMode.Raise => CombatVerb.Raise,
        VerbMode.Blast => CombatVerb.Blast,
        VerbMode.Cut => CombatVerb.Cut,
        VerbMode.Freeze => CombatVerb.Freeze,
        VerbMode.Ignite => CombatVerb.Ignite,
        VerbMode.Shock => CombatVerb.Shock,
        VerbMode.Push => CombatVerb.Push,
        VerbMode.Reinforce => CombatVerb.Reinforce,
        VerbMode.Overwatch => CombatVerb.Overwatch,
        VerbMode.SpringCut => CombatVerb.SpringCut,
        VerbMode.TectonicSurge => CombatVerb.TectonicSurge,
        VerbMode.HeroSpecial => CombatVerb.HeroSpecial,
        _ => CombatVerb.Move
    };

    private static VerbMode CombatToVerb(CombatVerb verb) => verb switch
    {
        CombatVerb.Move => VerbMode.Move,
        CombatVerb.Attack => VerbMode.Attack,
        CombatVerb.Dig => VerbMode.Dig,
        CombatVerb.Raise => VerbMode.Raise,
        CombatVerb.Blast => VerbMode.Blast,
        CombatVerb.Cut => VerbMode.Cut,
        CombatVerb.Freeze => VerbMode.Freeze,
        CombatVerb.Ignite => VerbMode.Ignite,
        CombatVerb.Shock => VerbMode.Shock,
        CombatVerb.Push => VerbMode.Push,
        CombatVerb.Reinforce => VerbMode.Reinforce,
        CombatVerb.Overwatch => VerbMode.Overwatch,
        CombatVerb.SpringCut => VerbMode.SpringCut,
        CombatVerb.TectonicSurge => VerbMode.TectonicSurge,
        CombatVerb.HeroSpecial => VerbMode.HeroSpecial,
        _ => VerbMode.Move
    };

    private void RecordActionFeedback(ActionResult res)
    {
        if (!res.Success)
        {
            _actionErrorBannerText = res.Message.StartsWith("Action failed", StringComparison.OrdinalIgnoreCase)
                ? res.Message
                : $"Action failed: {res.Message}";
            _actionErrorTimer = 3.5f;
        }
        else
        {
            _actionErrorBannerText = null;
            _actionErrorTimer = 0f;
        }
    }

    private void ExecuteDash()
    {
        if (_inReplay || _game.SelectedUnitId == null) return;
        var res = _game.Dash(_game.SelectedUnitId);
        GD.Print(res.Message);
        RecordActionFeedback(res);
        InvalidatePreviewCache();
        ProcessGameEvents(instant: !string.IsNullOrEmpty(_captureStepPath));
        RefreshAllVisuals();
    }

    private void ToggleOverview()
    {
        if (!_overviewActive)
        {
            _savedCamTarget = _camTarget;
            _savedCamDistance = _camDistance;
            _savedCamPitchDeg = _camPitchDeg;
            _camTarget = new Vector3(_game.World.Width * 0.5f, 1.0f, _game.World.Depth * 0.5f);
            _camDistance = Math.Max(46f, _game.World.Width * 1.28f);
            _camPitchDeg = 62f;
            _overviewActive = true;
        }
        else
        {
            _camTarget = _savedCamTarget;
            _camDistance = _savedCamDistance;
            _camPitchDeg = _savedCamPitchDeg;
            _overviewActive = false;
        }
        _audio.Play(SoundCue.UiClick);
        UpdateCameraTransform();
        RefreshAllVisuals();
    }

    private void UndoLastAction()
    {
        if (!_inReplay && _game.Undo())
        {
            InvalidatePreviewCache();
            _unitVisualizer.ClearAnimations();
            _audio.Play(SoundCue.UiClick);
            RefreshAllVisuals(instantUnits: true);
        }
    }

    private void RotateActiveTool()
    {
        bool isGeomancerSpecial = _verbMode == VerbMode.HeroSpecial &&
            _game.GetUnit(_game.SelectedUnitId)?.Archetype == UnitArchetype.Geomancer;
        if (_verbMode is VerbMode.Cut or VerbMode.SpringCut || isGeomancerSpecial)
            _cutOrientation = _cutOrientation == CutOrientation.NorthSouth ? CutOrientation.EastWest : CutOrientation.NorthSouth;
        else
            CycleRaiseShape();
    }

    private void CycleRaiseShape()
    {
        if (!_raiseAsRamp)
        {
            _raiseAsRamp = true;
            _raiseFacing = RampFacing.PosX;
        }
        else if (_raiseFacing == RampFacing.NegZ)
        {
            _raiseAsRamp = false;
        }
        else
        {
            _raiseFacing = (RampFacing)((int)_raiseFacing + 1);
        }
    }

    private void EndTurn()
    {
        if (_inReplay) return;
        InvalidatePreviewCache();
        _game.EndPlayerTurn(EnemyAI.ExecuteEnemyTurn);
        ClampVerbToSelectedHero();
        ProcessGameEvents(instant: !string.IsNullOrEmpty(_captureStepPath));
        RefreshAllVisuals();
    }

    private void CycleSelectedUnit()
    {
        var players = _game.AlivePlayers.ToList();
        if (players.Count == 0) return;
        int idx = players.FindIndex(u => u.Id == _game.SelectedUnitId);
        var nextUnit = players[(idx + 1) % players.Count];
        _game.SelectedUnitId = nextUnit.Id;
        ClampVerbToSelectedHero();
        if (_game.World.Width > 36)
        {
            _overviewActive = false;
            _camTarget = new Vector3(nextUnit.Position.X + 0.5f, (float)nextUnit.WorldY + 0.8f, nextUnit.Position.Z + 0.5f);
            UpdateCameraTransform();
        }
        InvalidatePreviewCache();
        _audio.Play(SoundCue.UiClick);
        RefreshAllVisuals();
    }

    private void HandleLeftClick(Vector2 screenPos)
    {
        if (_game.Phase != TurnPhase.PlayerTurn || _game.SelectedUnitId == null) return;
        if (!TryPickCell(screenPos, out GridCoord cell)) return;

        var clickedUnit = _game.GetAliveUnitAt(cell);
        if (clickedUnit != null && clickedUnit.Team == Team.Player && _verbMode == VerbMode.Move)
        {
            _game.SelectedUnitId = clickedUnit.Id;
            ClampVerbToSelectedHero();
            InvalidatePreviewCache();
            _audio.Play(SoundCue.UiClick);
            RefreshAllVisuals();
            return;
        }

        Unit? selected = _game.GetUnit(_game.SelectedUnitId);
        if (!HeroLoadouts.HasVerb(selected, VerbToCombat(_verbMode)))
        {
            RecordActionFeedback(new ActionResult(false, $"{selected?.Name ?? "Unit"} does not have {_verbMode} in combat loadout."));
            RefreshAllVisuals();
            return;
        }
        ActionResult res = _verbMode switch
        {
            VerbMode.Move when clickedUnit != null && clickedUnit.Team == Team.Enemy =>
                _game.Attack(_game.SelectedUnitId, clickedUnit.Id),
            VerbMode.Move => _game.MoveUnit(_game.SelectedUnitId, cell),
            VerbMode.Attack when clickedUnit != null && clickedUnit.Team == Team.Enemy =>
                _game.Attack(_game.SelectedUnitId, clickedUnit.Id),
            VerbMode.Attack => new ActionResult(false, "Click an enemy unit to attack."),
            VerbMode.Dig => TerrainActions.Dig(_game, _game.SelectedUnitId, cell),
            VerbMode.Raise => TerrainActions.Raise(_game, _game.SelectedUnitId, cell, _raiseAsRamp, _raiseFacing),
            VerbMode.Blast => TerrainActions.Blast(_game, _game.SelectedUnitId, cell),
            VerbMode.Cut => TerrainActions.Cut(_game, _game.SelectedUnitId, cell, _cutOrientation),
            VerbMode.Freeze => ElementalSimulation.Freeze(_game, _game.SelectedUnitId, cell),
            VerbMode.Ignite => ElementalSimulation.Ignite(_game, _game.SelectedUnitId, cell),
            VerbMode.Shock => ElementalSimulation.Shock(_game, _game.SelectedUnitId, cell),
            VerbMode.Push => TerrainActions.Push(_game, _game.SelectedUnitId, cell),
            VerbMode.Reinforce => TerrainActions.Reinforce(_game, _game.SelectedUnitId, cell),
            VerbMode.Overwatch => _game.SetOverwatch(_game.SelectedUnitId),
            VerbMode.SpringCut => TerrainActions.SetSpringCut(_game, _game.SelectedUnitId, cell, _cutOrientation),
            VerbMode.TectonicSurge => TerrainActions.TectonicSurge(_game, _game.SelectedUnitId, cell),
            VerbMode.HeroSpecial => selected?.Archetype switch
            {
                UnitArchetype.Vanguard => TerrainActions.Tremor(_game, _game.SelectedUnitId, cell),
                UnitArchetype.Sapper => TerrainActions.PhaseSwap(_game, _game.SelectedUnitId, cell),
                UnitArchetype.Ranger => TerrainActions.Grapple(_game, _game.SelectedUnitId, cell),
                UnitArchetype.Geomancer => TerrainActions.SpireBridge(_game, _game.SelectedUnitId, cell, _cutOrientation),
                _ => new ActionResult(false, "No hero special available.")
            },
            _ => new ActionResult(false, "Unknown verb.")
        };

        GD.Print(res.Message);
        RecordActionFeedback(res);
        InvalidatePreviewCache();
        ProcessGameEvents(instant: !string.IsNullOrEmpty(_captureStepPath));
        RefreshAllVisuals();
    }

    private bool TryPickCell(Vector2 screenPos, out GridCoord cell)
    {
        Vector3 orig = _camera.ProjectRayOrigin(screenPos);
        Vector3 dir = _camera.ProjectRayNormal(screenPos);
        var ray = new Ray3d(new Vector3d(orig.X, orig.Y, orig.Z), new Vector3d(dir.X, dir.Y, dir.Z));

        if (_game.World.RaycastAnySolid(ray, 280.0, out double hitDist, out _))
        {
            Vector3d pt = ray.PointAt(hitDist);
            int gx = Math.Clamp((int)Math.Floor(pt.x), 1, _game.World.Width - 2);
            int gz = Math.Clamp((int)Math.Floor(pt.z), 1, _game.World.Depth - 2);
            cell = new GridCoord(gx, gz);
            return true;
        }

        cell = default;
        return false;
    }
}