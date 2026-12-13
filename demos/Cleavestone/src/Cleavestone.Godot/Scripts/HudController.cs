using System;
using System.Collections.Generic;
using System.Globalization;
using System.Linq;
using Cleavestone.Core.Geometry;
using Cleavestone.Core.Rules;
using Godot;

namespace Cleavestone.Godot.Scripts;

public enum TacticalLensMode
{
    None = 0,
    ContoursAndFlood = 1,
    StructuralStress = 2,
    DangerLos = 3,
    UvAtlasCharts = 4
}

public sealed class HudController
{
    private readonly CanvasLayer _layer;
    private readonly PanelContainer _topPanel;
    private readonly PanelContainer _leftPanel;
    private readonly PanelContainer _intentPanel;
    private readonly PanelContainer _rightPanel;
    private readonly PanelContainer _bottomPanel;
    private readonly PanelContainer _utilityPanel;
    private readonly Label _headerLabel;
    private readonly Label _telemetryLabel;
    private readonly Label _unitLabel;
    private readonly Label _intentsLabel;
    private readonly Label _logLabel;
    private readonly Label _modeDetailLabel;
    private readonly Label _previewBannerLabel;
    private readonly PanelContainer _previewBanner;
    private readonly PanelContainer _endBanner;
    private readonly Label _endBannerLabel;
    private readonly VBoxContainer _upgradeButtonsBox;
    private readonly Button _playAgainButton;
    private readonly Button _watchReplayButton;
    private readonly PanelContainer _tutorialPanel;
    private readonly PanelContainer _titleOverlay;
    private readonly VBoxContainer _titleSlotButtonsBox;
    private readonly PanelContainer _pauseModal;
    private readonly VBoxContainer _pauseSlotsBox;
    private readonly PanelContainer _profilerPanel;
    private readonly Label _profilerLabel;
    private readonly PanelContainer _replayBar;
    private readonly Label _replayFrameLabel;
    private readonly Button _replayPlayButton;
    private readonly OptionButton _presetSelector;
    private readonly Button _muteButton;
    private readonly Button _lensButton;
    private readonly Dictionary<VerbMode, Button> _verbButtons = new();

    private readonly PanelContainer _minimapPanel;
    private readonly TextureRect _minimapRect;
    private Image? _minimapImage;
    private ImageTexture? _minimapTexture;
    private byte[]? _minimapBaseBytes;
    private string _minimapCacheKey = "";
    private int _minimapWorldWidth = 30;
    private int _minimapWorldDepth = 30;

    private SpinBox _skSeedSpin = null!;
    private HSlider _skWaterSlider = null!;
    private Label _skWaterLabel = null!;
    private OptionButton _skElevOpt = null!;
    private SpinBox _skBridgesSpin = null!;
    private SpinBox _skEnemiesSpin = null!;
    private OptionButton _skObjOpt = null!;
    private OptionButton _skSizeOpt = null!;
    private OptionButton _skComplexityOpt = null!;
    private CheckBox _skAqueductCheck = null!;
    private CheckBox _skColossusCheck = null!;

    public bool IsTitleVisible => _titleOverlay.Visible;
    public bool IsPauseVisible => _pauseModal.Visible;

    public event Action<VerbMode>? VerbSelected;
    public event Action? RotateRequested;
    public event Action? UndoRequested;
    public event Action? EndTurnRequested;
    public event Action? DashRequested;
    public event Action? OverviewToggled;
    public event Action<Vector2>? MinimapPanRequested;
    public event Action? RestartRequested;
    public event Action? ContinueRequested;
    public event Action<ArenaPreset>? PresetSelected;
    public event Action? SaveRequested;
    public event Action? LoadRequested;
    public event Action<int>? SaveSlotRequested;
    public event Action<int>? LoadSlotRequested;
    public event Action? MuteToggled;
    public event Action<UpgradeKind>? UpgradeChosen;
    public event Action? LensCycleRequested;
    public event Action? ProfilerToggleRequested;
    public event Action? ExportReportRequested;
    public event Action<SkirmishConfig>? LaunchSkirmishRequested;
    public event Action? EnterReplayRequested;
    public event Action? ExitReplayRequested;
    public event Action<int>? ReplayStepRequested;
    public event Action? ReplayPlayToggleRequested;
    public event Action? ReturnToTitleRequested;

    public HudController(Node parent)
    {
        _layer = new CanvasLayer { Name = "TacticalHud" };
        parent.AddChild(_layer);

        // Tutorial Panel (center-left)
        _tutorialPanel = CreatePanel(new Vector2(346, 260), new Vector2(620, 420));
        _tutorialPanel.Visible = false;
        _layer.AddChild(_tutorialPanel);
        var tutBox = new VBoxContainer();
        _tutorialPanel.AddChild(tutBox);
        var tutText = new Label
        {
            AutowrapMode = TextServer.AutowrapMode.WordSmart,
            Text =
                "CLEAVESTONE — TACTICAL TERRAIN GUIDE\n" +
                "CAMPAIGN: 6 missions (culminating in Iron Aqueduct Citadel & Vertical Spire Cavern) + Upgrades.\n" +
                "COMBAT BAR [1-5]: Each hero brings 5 signature terrain/combat verbs (plus +2 AP on env kills).\n" +
                "HIGH GROUND: >=1.5m higher grants +1 dmg & +2m range; shooting uphill takes -1 dmg & -1.5m range.\n" +
                "UTILITY BAR: R Rotate | Z Undo | G Dash | C Bird's-Eye | Space End Turn | L Lens | F3 Prof\n" +
                "4 HEROES [5/F]: Kael=Tremor | Mira=Phase Swap | Vex=Grapple | Orin=Spire Bridge\n" +
                "AQUEDUCT & BOSS: Break Sluice (25,19) or piers to flood canyon! Break Beacons to weaken Colossus.\n" +
                "MENUS: F5/F9 Quick Save/Load | Esc Pause & Slots 1-3 | M Mute | PgUp/PgDn Floor Cutaway"
        };
        tutText.AddThemeFontSizeOverride("font_size", 14);
        tutBox.AddChild(tutText);
        var closeTut = new Button { Text = "Close [H]" };
        closeTut.Pressed += () => _tutorialPanel.Visible = false;
        tutBox.AddChild(closeTut);

        // Top Bar
        _topPanel = CreatePanel(new Vector2(12, 10), new Vector2(1416, 48));
        _layer.AddChild(_topPanel);
        var topRow = new HBoxContainer();
        topRow.AddThemeConstantOverride("separation", 4);
        _topPanel.AddChild(topRow);

        _headerLabel = new Label
        {
            Text = "CLEAVESTONE | Mission 1/6",
            TextOverrunBehavior = TextServer.OverrunBehavior.TrimEllipsis
        };
        _headerLabel.AddThemeFontSizeOverride("font_size", 15);
        _headerLabel.SizeFlagsHorizontal = Control.SizeFlags.ExpandFill;
        topRow.AddChild(_headerLabel);

        _telemetryLabel = new Label { Text = "Bool: --" };
        _telemetryLabel.AddThemeFontSizeOverride("font_size", 12);
        _telemetryLabel.Modulate = new Color(0.75f, 0.90f, 1.0f);
        topRow.AddChild(_telemetryLabel);

        _lensButton = new Button { Text = "Lens [L]: Off" };
        _lensButton.Pressed += () => LensCycleRequested?.Invoke();
        topRow.AddChild(_lensButton);

        var profBtn = new Button { Text = "Prof [F3]" };
        profBtn.Pressed += () => ProfilerToggleRequested?.Invoke();
        topRow.AddChild(profBtn);

        _presetSelector = new OptionButton();
        _presetSelector.AddItem("Timber Gorge", (int)ArenaPreset.TimberGorge);
        _presetSelector.AddItem("Flooded Quarry", (int)ArenaPreset.FloodedQuarry);
        _presetSelector.AddItem("Frozen Causeway", (int)ArenaPreset.FrozenCauseway);
        _presetSelector.AddItem("The Sunken Spire", (int)ArenaPreset.SunkenSpire);
        _presetSelector.AddItem("Custom Skirmish", (int)ArenaPreset.CustomSkirmish);
        _presetSelector.AddItem("5: Citadel 60x60", (int)ArenaPreset.IronAqueductCitadel);
        _presetSelector.AddItem("6: Spire Cavern (24m)", (int)ArenaPreset.SpireCavern);
        _presetSelector.ItemSelected += idx => PresetSelected?.Invoke((ArenaPreset)_presetSelector.GetItemId((int)idx));
        topRow.AddChild(_presetSelector);

        var saveBtn = new Button { Text = "F5" };
        saveBtn.Pressed += () => SaveRequested?.Invoke();
        topRow.AddChild(saveBtn);

        var loadBtn = new Button { Text = "F9" };
        loadBtn.Pressed += () => LoadRequested?.Invoke();
        topRow.AddChild(loadBtn);

        _muteButton = new Button { Text = "SFX [M]" };
        _muteButton.Pressed += () => MuteToggled?.Invoke();
        topRow.AddChild(_muteButton);

        var helpBtn = new Button { Text = "Help" };
        helpBtn.Pressed += () => _tutorialPanel.Visible = !_tutorialPanel.Visible;
        topRow.AddChild(helpBtn);

        var menuBtn = new Button { Text = "Menu" };
        menuBtn.Pressed += () => ReturnToTitleRequested?.Invoke();
        topRow.AddChild(menuBtn);

        // Left Panel
        _leftPanel = CreatePanel(new Vector2(12, 64), new Vector2(324, 470));
        _layer.AddChild(_leftPanel);
        _unitLabel = new Label { AutowrapMode = TextServer.AutowrapMode.WordSmart };
        _unitLabel.AddThemeFontSizeOverride("font_size", 14);
        _leftPanel.AddChild(_unitLabel);

        // Right Upper Panel: Enemy Intents
        _intentPanel = CreatePanel(new Vector2(1078, 64), new Vector2(350, 172));
        _layer.AddChild(_intentPanel);
        _intentsLabel = new Label { AutowrapMode = TextServer.AutowrapMode.WordSmart };
        _intentsLabel.AddThemeFontSizeOverride("font_size", 14);
        _intentsLabel.Modulate = new Color(1.0f, 0.78f, 0.55f);
        _intentPanel.AddChild(_intentsLabel);

        // Right Lower Panel: Combat Log
        _rightPanel = CreatePanel(new Vector2(1078, 246), new Vector2(350, 272));
        _layer.AddChild(_rightPanel);
        _logLabel = new Label { AutowrapMode = TextServer.AutowrapMode.WordSmart };
        _logLabel.AddThemeFontSizeOverride("font_size", 13);
        _rightPanel.AddChild(_logLabel);

        // Interactive Tactical Minimap (Bottom-Right)
        _minimapPanel = CreatePanel(new Vector2(1190, 528), new Vector2(238, 244));
        _layer.AddChild(_minimapPanel);
        var mmBox = new VBoxContainer();
        mmBox.AddThemeConstantOverride("separation", 3);
        _minimapPanel.AddChild(mmBox);
        var mmLbl = new Label { Text = "MINIMAP [Click Pan | C View]", HorizontalAlignment = HorizontalAlignment.Center };
        mmLbl.AddThemeFontSizeOverride("font_size", 12);
        mmLbl.Modulate = new Color(0.75f, 0.90f, 1.0f);
        mmBox.AddChild(mmLbl);
        _minimapRect = new TextureRect
        {
            CustomMinimumSize = new Vector2(206, 202),
            ExpandMode = TextureRect.ExpandModeEnum.IgnoreSize,
            StretchMode = TextureRect.StretchModeEnum.Scale,
            MouseFilter = Control.MouseFilterEnum.Stop
        };
        _minimapRect.GuiInput += OnMinimapGuiInput;
        mmBox.AddChild(_minimapRect);

        // Live Consequence Preview Banner (center bottom)
        _previewBanner = CreatePanel(new Vector2(346, 728), new Vector2(722, 46));
        _previewBanner.Visible = false;
        _layer.AddChild(_previewBanner);
        _previewBannerLabel = new Label
        {
            HorizontalAlignment = HorizontalAlignment.Center,
            AutowrapMode = TextServer.AutowrapMode.WordSmart
        };
        _previewBannerLabel.AddThemeFontSizeOverride("font_size", 15);
        _previewBannerLabel.Modulate = new Color(0.45f, 0.96f, 0.88f);
        _previewBanner.AddChild(_previewBannerLabel);

        // Bottom Combat Bar (strictly the active hero's 4-5 combat verbs)
        _bottomPanel = CreatePanel(new Vector2(12, 780), new Vector2(854, 110));
        _layer.AddChild(_bottomPanel);
        var bottomVBox = new VBoxContainer();
        bottomVBox.AddThemeConstantOverride("separation", 4);
        _bottomPanel.AddChild(bottomVBox);

        _modeDetailLabel = new Label { Text = "Mode: Move" };
        _modeDetailLabel.AddThemeFontSizeOverride("font_size", 15);
        _modeDetailLabel.Modulate = new Color(0.95f, 0.90f, 0.65f);
        bottomVBox.AddChild(_modeDetailLabel);

        var verbRow = new HBoxContainer();
        verbRow.AddThemeConstantOverride("separation", 6);
        bottomVBox.AddChild(verbRow);

        AddVerbButton(verbRow, VerbMode.Move, "1 Move");
        AddVerbButton(verbRow, VerbMode.Attack, "2 Shoot");
        AddVerbButton(verbRow, VerbMode.Dig, "Dig");
        AddVerbButton(verbRow, VerbMode.Raise, "Raise");
        AddVerbButton(verbRow, VerbMode.Blast, "Blast");
        AddVerbButton(verbRow, VerbMode.Cut, "Cut");
        AddVerbButton(verbRow, VerbMode.Freeze, "Freeze");
        AddVerbButton(verbRow, VerbMode.Ignite, "Ignite");
        AddVerbButton(verbRow, VerbMode.Shock, "Shock");
        AddVerbButton(verbRow, VerbMode.Push, "Push");
        AddVerbButton(verbRow, VerbMode.Reinforce, "Reinf");
        AddVerbButton(verbRow, VerbMode.Overwatch, "Overw");
        AddVerbButton(verbRow, VerbMode.SpringCut, "Trap");
        AddVerbButton(verbRow, VerbMode.TectonicSurge, "Surge");
        AddVerbButton(verbRow, VerbMode.HeroSpecial, "Skill");

        // Separate Utility & Turn Control Panel (moved off the combat verb bar)
        _utilityPanel = CreatePanel(new Vector2(876, 780), new Vector2(552, 110));
        _layer.AddChild(_utilityPanel);
        var utilVBox = new VBoxContainer();
        utilVBox.AddThemeConstantOverride("separation", 4);
        _utilityPanel.AddChild(utilVBox);

        var utilHeader = new Label { Text = "UTILITY & TURN CONTROLS" };
        utilHeader.AddThemeFontSizeOverride("font_size", 13);
        utilHeader.Modulate = new Color(0.72f, 0.86f, 0.98f);
        utilVBox.AddChild(utilHeader);

        var utilRow = new HBoxContainer();
        utilRow.AddThemeConstantOverride("separation", 6);
        utilVBox.AddChild(utilRow);

        var rotateBtn = new Button { Text = "R Rot" };
        rotateBtn.Pressed += () => RotateRequested?.Invoke();
        utilRow.AddChild(rotateBtn);

        var undoBtn = new Button { Text = "Z Undo" };
        undoBtn.Pressed += () => UndoRequested?.Invoke();
        utilRow.AddChild(undoBtn);

        var dashBtn = new Button { Text = "G Dash" };
        dashBtn.Modulate = new Color(0.55f, 0.92f, 1.0f);
        dashBtn.Pressed += () => DashRequested?.Invoke();
        utilRow.AddChild(dashBtn);

        var viewBtn = new Button { Text = "C View" };
        viewBtn.Pressed += () => OverviewToggled?.Invoke();
        utilRow.AddChild(viewBtn);

        var endTurnBtn = new Button { Text = "Space End Turn" };
        endTurnBtn.Modulate = new Color(1.0f, 0.85f, 0.45f);
        endTurnBtn.Pressed += () => EndTurnRequested?.Invoke();
        utilRow.AddChild(endTurnBtn);

        // F3 Geometry Profiler Panel
        _profilerPanel = CreatePanel(new Vector2(346, 64), new Vector2(620, 380));
        _profilerPanel.Visible = false;
        _layer.AddChild(_profilerPanel);
        var profBox = new VBoxContainer();
        _profilerPanel.AddChild(profBox);
        _profilerLabel = new Label { AutowrapMode = TextServer.AutowrapMode.WordSmart };
        _profilerLabel.AddThemeFontSizeOverride("font_size", 13);
        _profilerLabel.SizeFlagsVertical = Control.SizeFlags.ExpandFill;
        profBox.AddChild(_profilerLabel);
        var profActions = new HBoxContainer();
        var exportBtn = new Button { Text = "Export Report (user://)" };
        exportBtn.Pressed += () => ExportReportRequested?.Invoke();
        profActions.AddChild(exportBtn);
        var closeProfBtn = new Button { Text = "Close [F3]" };
        closeProfBtn.Pressed += () => _profilerPanel.Visible = false;
        profActions.AddChild(closeProfBtn);
        profBox.AddChild(profActions);

        // Battle Replay Bar
        _replayBar = CreatePanel(new Vector2(360, 680), new Vector2(720, 56));
        _replayBar.Visible = false;
        _layer.AddChild(_replayBar);
        var repRow = new HBoxContainer();
        repRow.AddThemeConstantOverride("separation", 10);
        _replayBar.AddChild(repRow);
        var prevBtn = new Button { Text = "<< Prev" };
        prevBtn.Pressed += () => ReplayStepRequested?.Invoke(-1);
        repRow.AddChild(prevBtn);
        _replayPlayButton = new Button { Text = "Play" };
        _replayPlayButton.Pressed += () => ReplayPlayToggleRequested?.Invoke();
        repRow.AddChild(_replayPlayButton);
        var nextBtn = new Button { Text = "Next >>" };
        nextBtn.Pressed += () => ReplayStepRequested?.Invoke(1);
        repRow.AddChild(nextBtn);
        _replayFrameLabel = new Label
        {
            Text = "Replay Frame 1/1",
            SizeFlagsHorizontal = Control.SizeFlags.ExpandFill,
            HorizontalAlignment = HorizontalAlignment.Center
        };
        repRow.AddChild(_replayFrameLabel);
        var exitRepBtn = new Button { Text = "Exit Replay" };
        exitRepBtn.Pressed += () => ExitReplayRequested?.Invoke();
        repRow.AddChild(exitRepBtn);

        // Victory / Upgrade / Defeat Center Modal
        _endBanner = CreatePanel(new Vector2(420, 240), new Vector2(600, 320));
        _endBanner.Visible = false;
        _layer.AddChild(_endBanner);
        var bannerBox = new VBoxContainer();
        bannerBox.AddThemeConstantOverride("separation", 8);
        _endBanner.AddChild(bannerBox);

        _endBannerLabel = new Label
        {
            HorizontalAlignment = HorizontalAlignment.Center,
            AutowrapMode = TextServer.AutowrapMode.WordSmart
        };
        _endBannerLabel.AddThemeFontSizeOverride("font_size", 18);
        bannerBox.AddChild(_endBannerLabel);

        _upgradeButtonsBox = new VBoxContainer();
        _upgradeButtonsBox.AddThemeConstantOverride("separation", 6);
        bannerBox.AddChild(_upgradeButtonsBox);

        var endFooter = new HBoxContainer();
        endFooter.AddThemeConstantOverride("separation", 10);
        bannerBox.AddChild(endFooter);

        _playAgainButton = new Button { Text = "Start New Campaign", SizeFlagsHorizontal = Control.SizeFlags.ExpandFill };
        _playAgainButton.Pressed += () => RestartRequested?.Invoke();
        endFooter.AddChild(_playAgainButton);

        _watchReplayButton = new Button { Text = "Watch Battle Replay" };
        _watchReplayButton.Pressed += () => EnterReplayRequested?.Invoke();
        endFooter.AddChild(_watchReplayButton);

        // Pause / Save Slots Modal (Esc)
        _pauseModal = CreatePanel(new Vector2(410, 170), new Vector2(620, 490));
        _pauseModal.Visible = false;
        _layer.AddChild(_pauseModal);
        var pauseBox = new VBoxContainer();
        pauseBox.AddThemeConstantOverride("separation", 8);
        _pauseModal.AddChild(pauseBox);
        var pauseTitle = new Label { Text = "PAUSED — SAVE / LOAD SLOTS", HorizontalAlignment = HorizontalAlignment.Center };
        pauseTitle.AddThemeFontSizeOverride("font_size", 19);
        pauseBox.AddChild(pauseTitle);
        _pauseSlotsBox = new VBoxContainer();
        _pauseSlotsBox.AddThemeConstantOverride("separation", 6);
        pauseBox.AddChild(_pauseSlotsBox);
        var pMute = new Button { Text = "Toggle Audio Mute [M]" };
        pMute.Pressed += () => MuteToggled?.Invoke();
        pauseBox.AddChild(pMute);
        var pTitle = new Button { Text = "Return to Title Screen" };
        pTitle.Pressed += () => { _pauseModal.Visible = false; ReturnToTitleRequested?.Invoke(); };
        pauseBox.AddChild(pTitle);
        var pResume = new Button { Text = "Resume [Esc]" };
        pResume.Pressed += () => _pauseModal.Visible = false;
        pauseBox.AddChild(pResume);

        // Title Screen & Skirmish Builder Overlay
        _titleOverlay = CreatePanel(new Vector2(210, 56), new Vector2(1020, 770));
        _titleOverlay.Visible = false;
        _layer.AddChild(_titleOverlay);
        var tMain = new VBoxContainer();
        tMain.AddThemeConstantOverride("separation", 10);
        _titleOverlay.AddChild(tMain);

        var tHeader = new Label
        {
            Text = "CLEAVESTONE",
            HorizontalAlignment = HorizontalAlignment.Center
        };
        tHeader.AddThemeFontSizeOverride("font_size", 36);
        tHeader.Modulate = new Color(0.45f, 0.92f, 1.0f);
        tMain.AddChild(tHeader);

        var tSub = new Label
        {
            Text = "Exact-Geometry Turn-Based Tactics on geometry3Sharp",
            HorizontalAlignment = HorizontalAlignment.Center
        };
        tSub.AddThemeFontSizeOverride("font_size", 16);
        tMain.AddChild(tSub);

        var tCols = new HBoxContainer();
        tCols.AddThemeConstantOverride("separation", 18);
        tMain.AddChild(tCols);

        // Left Column: Campaign & Save Slots
        var colCampaign = new VBoxContainer { SizeFlagsHorizontal = Control.SizeFlags.ExpandFill };
        colCampaign.AddThemeConstantOverride("separation", 8);
        tCols.AddChild(colCampaign);

        var cLbl = new Label { Text = "CAMPAIGN (6 MISSIONS)" };
        cLbl.AddThemeFontSizeOverride("font_size", 17);
        colCampaign.AddChild(cLbl);

        var contBtn = new Button { Text = "Continue / Play Current Match" };
        contBtn.Modulate = new Color(0.55f, 0.95f, 0.70f);
        contBtn.Pressed += () => { SetTitleVisible(false); ContinueRequested?.Invoke(); };
        colCampaign.AddChild(contBtn);

        var newCampBtn = new Button { Text = "New Campaign (Timber Gorge -> Spire Cavern)" };
        newCampBtn.Pressed += () => { SetTitleVisible(false); RestartRequested?.Invoke(); };
        colCampaign.AddChild(newCampBtn);

        var slotsHeader = new Label { Text = "SAVE SLOTS:" };
        slotsHeader.AddThemeFontSizeOverride("font_size", 15);
        colCampaign.AddChild(slotsHeader);
        _titleSlotButtonsBox = new VBoxContainer();
        _titleSlotButtonsBox.AddThemeConstantOverride("separation", 6);
        colCampaign.AddChild(_titleSlotButtonsBox);

        var howBtn = new Button { Text = "How to Play [H]" };
        howBtn.Pressed += () => _tutorialPanel.Visible = !_tutorialPanel.Visible;
        colCampaign.AddChild(howBtn);

        // Right Column: Custom Skirmish & Daily Seed
        var colSkirmish = new VBoxContainer { SizeFlagsHorizontal = Control.SizeFlags.ExpandFill };
        colSkirmish.AddThemeConstantOverride("separation", 6);
        tCols.AddChild(colSkirmish);

        var sLbl = new Label { Text = "CUSTOM SKIRMISH GENERATOR" };
        sLbl.AddThemeFontSizeOverride("font_size", 17);
        colSkirmish.AddChild(sLbl);

        var seedRow = new HBoxContainer();
        seedRow.AddChild(new Label { Text = "Seed: ", SizeFlagsHorizontal = Control.SizeFlags.ExpandFill });
        _skSeedSpin = new SpinBox { MinValue = 1, MaxValue = 99999999, Value = 1337, Step = 1 };
        seedRow.AddChild(_skSeedSpin);
        var dailyBtn = new Button { Text = "Daily Seed" };
        dailyBtn.Pressed += ApplyDailySeedToSkirmishControls;
        seedRow.AddChild(dailyBtn);
        colSkirmish.AddChild(seedRow);

        _skWaterLabel = new Label { Text = "Water Ratio: 35%" };
        colSkirmish.AddChild(_skWaterLabel);
        _skWaterSlider = new HSlider { MinValue = 0.15, MaxValue = 0.60, Step = 0.05, Value = 0.35 };
        _skWaterSlider.ValueChanged += val => _skWaterLabel.Text = $"Water Ratio: {(int)Math.Round(val * 100)}%";
        colSkirmish.AddChild(_skWaterSlider);

        var sizeRow = new HBoxContainer();
        sizeRow.AddChild(new Label { Text = "Arena Size: ", SizeFlagsHorizontal = Control.SizeFlags.ExpandFill });
        _skSizeOpt = new OptionButton();
        _skSizeOpt.AddItem("30 x 30 m (Standard)", 30);
        _skSizeOpt.AddItem("48 x 48 m (Large)", 48);
        _skSizeOpt.AddItem("60 x 60 m (Megastructure)", 60);
        sizeRow.AddChild(_skSizeOpt);
        colSkirmish.AddChild(sizeRow);

        var compRow = new HBoxContainer();
        compRow.AddChild(new Label { Text = "Complexity: ", SizeFlagsHorizontal = Control.SizeFlags.ExpandFill });
        _skComplexityOpt = new OptionButton();
        _skComplexityOpt.AddItem("1 (Open)", 1);
        _skComplexityOpt.AddItem("2 (Balanced)", 2);
        _skComplexityOpt.AddItem("3 (Fortified Citadel)", 3);
        _skComplexityOpt.Selected = 1;
        compRow.AddChild(_skComplexityOpt);
        colSkirmish.AddChild(compRow);

        var elevRow = new HBoxContainer();
        elevRow.AddChild(new Label { Text = "Elevation Tiers: ", SizeFlagsHorizontal = Control.SizeFlags.ExpandFill });
        _skElevOpt = new OptionButton();
        _skElevOpt.AddItem("1 Tier (Shallow)", 1);
        _skElevOpt.AddItem("2 Tiers (Cliff)", 2);
        _skElevOpt.AddItem("3 Tiers (Citadel)", 3);
        _skElevOpt.Selected = 1;
        elevRow.AddChild(_skElevOpt);
        colSkirmish.AddChild(elevRow);

        var brRow = new HBoxContainer();
        brRow.AddChild(new Label { Text = "Crossings/Bridges: ", SizeFlagsHorizontal = Control.SizeFlags.ExpandFill });
        _skBridgesSpin = new SpinBox { MinValue = 1, MaxValue = 4, Value = 2 };
        brRow.AddChild(_skBridgesSpin);
        colSkirmish.AddChild(brRow);

        var enRow = new HBoxContainer();
        enRow.AddChild(new Label { Text = "Enemies: ", SizeFlagsHorizontal = Control.SizeFlags.ExpandFill });
        _skEnemiesSpin = new SpinBox { MinValue = 2, MaxValue = 10, Value = 4 };
        enRow.AddChild(_skEnemiesSpin);
        colSkirmish.AddChild(enRow);

        var objRow = new HBoxContainer();
        objRow.AddChild(new Label { Text = "Objective: ", SizeFlagsHorizontal = Control.SizeFlags.ExpandFill });
        _skObjOpt = new OptionButton();
        _skObjOpt.AddItem("Eliminate or Extract", (int)MissionObjective.EliminateOrExtract);
        _skObjOpt.AddItem("Destroy Stone Beacons", (int)MissionObjective.DestroyStoneBeacons);
        _skObjOpt.AddItem("Siege Citadel (Beacons + Colossus)", (int)MissionObjective.SiegeCitadel);
        objRow.AddChild(_skObjOpt);
        colSkirmish.AddChild(objRow);

        var featRow = new HBoxContainer();
        _skAqueductCheck = new CheckBox { Text = "Elevated Aqueduct", SizeFlagsHorizontal = Control.SizeFlags.ExpandFill };
        _skColossusCheck = new CheckBox { Text = "Colossus Boss", SizeFlagsHorizontal = Control.SizeFlags.ExpandFill };
        featRow.AddChild(_skAqueductCheck);
        featRow.AddChild(_skColossusCheck);
        colSkirmish.AddChild(featRow);

        var launchBtn = new Button { Text = "Launch Procedural Skirmish" };
        launchBtn.Modulate = new Color(1.0f, 0.85f, 0.35f);
        launchBtn.Pressed += () =>
        {
            var cfg = BuildSkirmishConfigFromUi();
            SetTitleVisible(false);
            LaunchSkirmishRequested?.Invoke(cfg);
        };
        colSkirmish.AddChild(launchBtn);
    }

    private void ApplyDailySeedToSkirmishControls()
    {
        var daily = SkirmishConfig.CreateDailySeed(DateOnly.FromDateTime(DateTime.Now));
        _skSeedSpin.Value = daily.Seed;
        _skWaterSlider.Value = daily.WaterRatio;
        _skSizeOpt.Selected = Math.Max(0, _skSizeOpt.GetItemIndex(daily.MapSize));
        _skComplexityOpt.Selected = Math.Clamp(daily.Complexity - 1, 0, 2);
        _skElevOpt.Selected = Math.Clamp(daily.ElevationTiers - 1, 0, 2);
        _skBridgesSpin.Value = daily.BridgeCount;
        _skEnemiesSpin.Value = daily.EnemyCount;
        _skObjOpt.Selected = Math.Max(0, _skObjOpt.GetItemIndex((int)daily.Objective));
        _skAqueductCheck.ButtonPressed = daily.IncludeAqueduct;
        _skColossusCheck.ButtonPressed = daily.IncludeColossus;
    }

    private SkirmishConfig BuildSkirmishConfigFromUi() => new(
        Seed: (int)_skSeedSpin.Value,
        WaterRatio: _skWaterSlider.Value,
        ElevationTiers: _skElevOpt.GetSelectedId(),
        BridgeCount: (int)_skBridgesSpin.Value,
        EnemyCount: (int)_skEnemiesSpin.Value,
        Objective: (MissionObjective)_skObjOpt.GetSelectedId(),
        MapSize: _skSizeOpt.GetSelectedId(),
        Complexity: _skComplexityOpt.GetSelectedId(),
        IncludeAqueduct: _skAqueductCheck.ButtonPressed,
        IncludeColossus: _skColossusCheck.ButtonPressed);

    public void SetTitleVisible(bool visible, List<SaveSlotMetadata>? slots = null)
    {
        _titleOverlay.Visible = visible;
        bool hudVisible = !visible;
        _topPanel.Visible = hudVisible;
        _leftPanel.Visible = hudVisible;
        _intentPanel.Visible = hudVisible;
        _rightPanel.Visible = hudVisible;
        _bottomPanel.Visible = hudVisible;
        _utilityPanel.Visible = hudVisible;
        _minimapPanel.Visible = hudVisible;
        if (visible)
            _previewBanner.Visible = false;

        if (visible && slots != null)
        {
            foreach (Node ch in _titleSlotButtonsBox.GetChildren()) ch.QueueFree();
            foreach (var slot in slots)
            {
                var btn = new Button { Text = $"Load Slot {slot.Slot}: {slot.Summary}", Disabled = !slot.Exists };
                int s = slot.Slot;
                btn.Pressed += () => { SetTitleVisible(false); LoadSlotRequested?.Invoke(s); };
                _titleSlotButtonsBox.AddChild(btn);
            }
        }
    }

    public void TogglePause(List<SaveSlotMetadata> slots)
    {
        _pauseModal.Visible = !_pauseModal.Visible;
        if (_pauseModal.Visible)
            RefreshPauseSlots(slots);
    }

    public void HidePause() => _pauseModal.Visible = false;

    public void RefreshPauseSlots(List<SaveSlotMetadata> slots)
    {
        foreach (Node ch in _pauseSlotsBox.GetChildren()) ch.QueueFree();
        foreach (var slot in slots)
        {
            var row = new HBoxContainer();
            row.AddThemeConstantOverride("separation", 6);
            var lbl = new Label { Text = $"Slot {slot.Slot}: {slot.Summary}", SizeFlagsHorizontal = Control.SizeFlags.ExpandFill };
            lbl.AddThemeFontSizeOverride("font_size", 15);
            row.AddChild(lbl);
            int s = slot.Slot;
            var saveBtn = new Button { Text = "Save" };
            saveBtn.Pressed += () => SaveSlotRequested?.Invoke(s);
            row.AddChild(saveBtn);
            var loadBtn = new Button { Text = "Load", Disabled = !slot.Exists };
            loadBtn.Pressed += () => { _pauseModal.Visible = false; LoadSlotRequested?.Invoke(s); };
            row.AddChild(loadBtn);
            _pauseSlotsBox.AddChild(row);
        }
    }

    public void ToggleProfiler() => _profilerPanel.Visible = !_profilerPanel.Visible;
    public void SetProfilerVisible(bool visible) => _profilerPanel.Visible = visible;
    public void ToggleTutorial() => _tutorialPanel.Visible = !_tutorialPanel.Visible;
    public void SetTutorialVisible(bool visible) => _tutorialPanel.Visible = visible;

    public void SetReplayUi(bool active, int frameIdx, int frameCount, bool playing)
    {
        _replayBar.Visible = active;
        if (active)
        {
            _replayFrameLabel.Text = $"Replay Frame {frameIdx + 1} / {Math.Max(1, frameCount)}";
            _replayPlayButton.Text = playing ? "Pause" : "Play";
        }
    }

    private void AddVerbButton(HBoxContainer row, VerbMode mode, string text)
    {
        var btn = new Button { Text = text, ToggleMode = true };
        btn.Pressed += () => VerbSelected?.Invoke(mode);
        row.AddChild(btn);
        _verbButtons[mode] = btn;
    }

    private static CombatVerb ToCombatVerb(VerbMode mode) => mode switch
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

    private static string GetShortVerbLabel(VerbMode mode, UnitArchetype arch) => mode switch
    {
        VerbMode.Move => "Move",
        VerbMode.Attack => "Shoot",
        VerbMode.Dig => "Dig",
        VerbMode.Raise => "Raise",
        VerbMode.Blast => "Blast",
        VerbMode.Cut => "Cut",
        VerbMode.Freeze => "Freeze",
        VerbMode.Ignite => "Ignite",
        VerbMode.Shock => "Shock",
        VerbMode.Push => "Push",
        VerbMode.Reinforce => "Reinf",
        VerbMode.Overwatch => "Overw",
        VerbMode.SpringCut => "Trap",
        VerbMode.TectonicSurge => "Surge",
        VerbMode.HeroSpecial => arch switch
        {
            UnitArchetype.Vanguard => "Tremor",
            UnitArchetype.Sapper => "Swap",
            UnitArchetype.Ranger => "Grapple",
            UnitArchetype.Geomancer => "Bridge",
            _ => "Skill"
        },
        _ => mode.ToString()
    };

    private static readonly Theme UiTheme = BuildUiTheme();

    private static Theme BuildUiTheme()
    {
        var theme = new Theme
        {
            DefaultFontSize = 15
        };
        var btnNormal = new StyleBoxFlat
        {
            BgColor = new Color(0.11f, 0.14f, 0.20f, 0.92f),
            BorderColor = new Color(0.28f, 0.38f, 0.52f, 0.85f),
            BorderWidthLeft = 1,
            BorderWidthRight = 1,
            BorderWidthTop = 1,
            BorderWidthBottom = 1,
            CornerRadiusTopLeft = 4,
            CornerRadiusTopRight = 4,
            CornerRadiusBottomLeft = 4,
            CornerRadiusBottomRight = 4,
            ContentMarginLeft = 8,
            ContentMarginRight = 8,
            ContentMarginTop = 5,
            ContentMarginBottom = 5
        };
        var btnHover = (StyleBoxFlat)btnNormal.Duplicate();
        btnHover.BgColor = new Color(0.17f, 0.23f, 0.34f, 0.96f);
        btnHover.BorderColor = new Color(0.45f, 0.78f, 0.96f, 0.95f);

        var btnPressed = (StyleBoxFlat)btnNormal.Duplicate();
        btnPressed.BgColor = new Color(0.14f, 0.36f, 0.52f, 0.98f);
        btnPressed.BorderColor = new Color(0.32f, 0.92f, 1.0f, 1.0f);

        theme.SetStylebox("normal", "Button", btnNormal);
        theme.SetStylebox("hover", "Button", btnHover);
        theme.SetStylebox("pressed", "Button", btnPressed);
        theme.SetStylebox("normal", "OptionButton", btnNormal);
        theme.SetStylebox("hover", "OptionButton", btnHover);
        return theme;
    }

    private static PanelContainer CreatePanel(Vector2 pos, Vector2 size)
    {
        var panel = new PanelContainer { Position = pos, Size = size, Theme = UiTheme };
        panel.AddThemeStyleboxOverride("panel", new StyleBoxFlat
        {
            BgColor = new Color(0.06f, 0.08f, 0.12f, 0.86f),
            BorderColor = new Color(0.34f, 0.48f, 0.66f, 0.88f),
            BorderWidthLeft = 1,
            BorderWidthRight = 1,
            BorderWidthTop = 1,
            BorderWidthBottom = 1,
            CornerRadiusBottomLeft = 7,
            CornerRadiusBottomRight = 7,
            CornerRadiusTopLeft = 7,
            CornerRadiusTopRight = 7,
            ShadowColor = new Color(0f, 0f, 0f, 0.45f),
            ShadowSize = 6,
            ContentMarginLeft = 10,
            ContentMarginRight = 10,
            ContentMarginTop = 7,
            ContentMarginBottom = 7
        });
        return panel;
    }

    public void Refresh(
        GameState state,
        CampaignState campaign,
        VerbMode activeMode,
        TacticalLensMode lensMode,
        bool raiseAsRamp,
        RampFacing raiseFacing,
        CutOrientation cutOrientation,
        GridCoord? hoveredCell,
        ConsequencePreview? preview,
        bool audioMuted,
        Vector2? camTargetXZ = null,
        string? actionError = null)
    {
        int presetIdx = _presetSelector.GetItemIndex((int)state.Preset);
        if (presetIdx >= 0)
            _presetSelector.Selected = presetIdx;
        _muteButton.Text = audioMuted ? "Muted [M]" : "SFX [M]";
        _lensButton.Text = lensMode switch
        {
            TacticalLensMode.ContoursAndFlood => "Lens [L]: Contours",
            TacticalLensMode.StructuralStress => "Lens [L]: Stress",
            TacticalLensMode.DangerLos => "Lens [L]: Danger",
            TacticalLensMode.UvAtlasCharts => "Lens [L]: UV Atlas",
            _ => "Lens [L]: Off"
        };

        string phaseText = state.Phase switch
        {
            TurnPhase.PlayerTurn => "Player Turn",
            TurnPhase.EnemyTurn => "Enemy Turn",
            TurnPhase.Victory => "VICTORY!",
            TurnPhase.Defeat => "DEFEAT",
            _ => state.Phase.ToString()
        };
        string objText = state.Objective switch
        {
            MissionObjective.DestroyStoneBeacons => $"Beacons: {state.CountRemainingBeacons()}/{state.World.BeaconCells.Count}",
            MissionObjective.DefeatColossus => $"Colossus HP: {state.GetUnit("colossus")?.Hp ?? 0}/{state.GetUnit("colossus")?.MaxHp ?? 24}",
            MissionObjective.SiegeCitadel => $"Beacons:{state.CountRemainingBeacons()}/{state.World.BeaconCells.Count} Colossus:{state.GetUnit("colossus")?.Hp ?? 0}HP",
            _ => $"Enemies: {state.AliveEnemies.Count()}/{state.Units.Count(u => u.Team == Team.Enemy)}"
        };

        string headerPrefix = state.Preset == ArenaPreset.CustomSkirmish
            ? $"Skirmish {state.World.Width}x{state.World.Depth} (Seed {state.Seed})"
            : $"Mission {campaign.CurrentMissionIndex + 1}/{campaign.TotalMissions}: {state.Preset}";
        _headerLabel.Text = $"CLEAVESTONE | {headerPrefix} | Turn {state.TurnNumber} | {phaseText} | {objText}";

        var inv = CultureInfo.InvariantCulture;
        var lastBool = state.World.Log.LastRecord;
        _telemetryLabel.Text = lastBool != null
            ? string.Create(inv, $"Bool:{lastBool.ElapsedMs:F1}ms ({lastBool.OutputTris}t) H2O:{state.World.WaterLevel:F2}m")
            : string.Create(inv, $"H2O:{state.World.WaterLevel:F2}m");

        Unit? sel = state.GetUnit(state.SelectedUnitId);
        if (sel != null)
        {
            string status = "";
            if (sel.IsWet) status += "WET ";
            if (sel.IsOnFire) status += "FIRE ";
            if (sel.IsStunned) status += "STUNNED ";
            if (sel.IsOverwatch) status += "OVERWATCH ";
            if (status == "") status = "Ready";

            if (!string.IsNullOrEmpty(sel.Archetype.ToString()))
            {
                var loadout = HeroLoadouts.GetLoadout(sel.Archetype);
                foreach (var (mode, btn) in _verbButtons)
                {
                    CombatVerb cv = ToCombatVerb(mode);
                    int slotIdx = HeroLoadouts.GetSlotIndex(sel.Archetype, cv);
                    btn.Visible = slotIdx >= 0;
                    if (slotIdx >= 0)
                    {
                        btn.Text = $"{slotIdx + 1} {GetShortVerbLabel(mode, sel.Archetype)}";
                    }
                }
            }

            string upgText = campaign.AppliedUpgrades.Count == 0
                ? "None"
                : string.Join(", ", campaign.AppliedUpgrades);

            string hazardText = state.ActiveHazard == HazardKind.None
                ? "None"
                : $"{state.ActiveHazard} ({state.HazardCountdown}t)";

            string aqueductText = double.IsNaN(state.World.UpperWaterLevel)
                ? ""
                : (state.World.AqueductBreached
                    ? "\nAqueduct: BREACHED (Canyon Flooded!)"
                    : $"\nAqueduct: INTACT ({state.World.UpperWaterVolume:F0}m3 @ +4.8m)");

            int blastLeft = state.GetAvailableBlastCharges(sel);
            string blastTag = state.SquadBlastPool >= 0 ? $"{blastLeft} (Squad)" : $"{blastLeft}";
            string dashCd = sel.DashCooldown == 0 ? "Ready" : $"CD {sel.DashCooldown}t";

            _unitLabel.Text =
                $"SELECTED: {sel.Name} ({sel.Position} L{Math.Max(0, sel.FloorLayer)} Y={sel.WorldY:F1}m)\n" +
                $"HP: {sel.Hp}/{sel.MaxHp}   AP: {sel.Ap}/{sel.MaxAp}   Dash[G]: {dashCd}\n" +
                string.Create(inv, $"Blasts: {blastTag}   Earth: {state.EarthReserve:F1} m3\n") +
                $"Status: {status} | Hazard: {hazardText}" +
                aqueductText +
                $"\nUpgrades: {upgText}\n\n" +
                "SQUAD:\n" +
                string.Join("\n", state.Units.Where(u => u.Team == Team.Player)
                    .Select(u => $"  {u.Name}: {(u.IsAlive ? $"{u.Hp}/{u.MaxHp}HP {u.Ap}AP ({state.GetAvailableBlastCharges(u)}B)" : "DOWN")}")) +
                "\n\nMATERIALS & TRAPS:\n" +
                "  Earth: Dig/Tunnel/Raise | Wood: Burns/Cuts\n" +
                "  Stone: Blast/Cut/Topple  | Ice: Slide/Floes\n" +
                $"  PgUp/PgDn: Cutaway | Oil:{state.World.OilCells.Count} | Traps:{state.SpringTraps.Count}";
        }

        int intentCount = state.PendingEnemyIntents.Count;
        string intentLines = string.Join("\n", state.PendingEnemyIntents.Take(5).Select(i => "  " + i.Summary));
        if (intentCount > 5)
            intentLines += $"\n  (+{intentCount - 5} more enemies)";
        _intentsLabel.Text = intentCount == 0
            ? "ENEMY INTENTS: None"
            : "ENEMY INTENTS (Next Turn):\n" + intentLines;

        _logLabel.Text = "COMBAT LOG:\n" + string.Join("\n", state.CombatLog.TakeLast(8));

        if (!string.IsNullOrEmpty(actionError) && !_titleOverlay.Visible)
        {
            _previewBanner.Visible = true;
            _previewBannerLabel.Text = actionError;
            _previewBannerLabel.Modulate = new Color(1.0f, 0.36f, 0.32f);
        }
        else if (preview != null && preview.Valid && !_titleOverlay.Visible)
        {
            _previewBanner.Visible = true;
            _previewBannerLabel.Text = "PREVIEW CASCADE: " + preview.Summary;
            _previewBannerLabel.Modulate = preview.CollapsingChunks.Count > 0 || preview.UnitImpacts.Any(i => i.Lethal)
                ? new Color(1.0f, 0.72f, 0.32f)
                : new Color(0.45f, 0.96f, 0.88f);
        }
        else
        {
            _previewBanner.Visible = false;
        }

        string hoverInfo = "";
        if (hoveredCell.HasValue && state.World.TryGetTopSolidSurface(hoveredCell.Value.X + 0.5, hoveredCell.Value.Z + 0.5, out var hHit))
        {
            double wDepth = hHit.Material == MaterialKind.Ice ? 0.0 : state.World.GetWaterDepthAboveSurface(hoveredCell.Value.X + 0.5, hoveredCell.Value.Z + 0.5, hHit.Y);
            string extra = wDepth > 0.05 ? string.Create(inv, $" [Water {wDepth:F1}m]") : (state.World.SteamClouds.ContainsKey((hoveredCell.Value.X, hoveredCell.Value.Z)) ? " [STEAM]" : "");
            hoverInfo = string.Create(inv, $" | Hover {hoveredCell.Value}: {hHit.Material} Y={hHit.Y:F2}m{extra}");
        }

        string raiseDesc = raiseAsRamp ? $"Ramp ({raiseFacing}, {(state.EarthReserve >= 2.0 ? "2AP+Reserve" : "3AP")})" : "Wall (1x1x2m, 2AP)";
        string specialDesc = sel?.Archetype switch
        {
            UnitArchetype.Vanguard => "[5/F] Tremor (3AP, 5m — snaps thin supports & staggers Colossus)",
            UnitArchetype.Sapper => "[5/F] Phase Swap (2AP, 6m — swap positions via LOS)",
            UnitArchetype.Ranger => "[5/F] Grapple (2AP, 9m — scale high cliffs/citadel)",
            UnitArchetype.Geomancer => $"[5/F] Spire Bridge {cutOrientation} (2AP, 6m — 3x1m stone slab, R rotate)",
            _ => "[5/F] Hero Special"
        };
        int activeSlot = sel != null ? HeroLoadouts.GetSlotIndex(sel.Archetype, ToCombatVerb(activeMode)) + 1 : 0;
        string slotTag = activeSlot > 0 ? $"[{activeSlot}] " : "";
        string shootRange = sel?.Archetype == UnitArchetype.Ranger ? "11m" : "8m";
        _modeDetailLabel.Text = (activeMode switch
        {
            VerbMode.Move => $"{slotTag}Move (Click cyan tile or enemy to shoot)",
            VerbMode.Attack => $"{slotTag}Shoot (2AP, {shootRange} base, +1 dmg/+2m High Ground)",
            VerbMode.Dig => $"{slotTag}Dig (2AP, 5m — 1m pit, harvests Earth Reserve)",
            VerbMode.Raise => $"{slotTag}Raise {raiseDesc} (R rotate)",
            VerbMode.Blast => $"{slotTag}Blast (4AP, 6m — 2m sphere cuts Stone & staggers)",
            VerbMode.Cut => $"{slotTag}Cut {cutOrientation} (3AP, 5m — R rotate)",
            VerbMode.Freeze => $"{slotTag}Freeze (2AP, 6m — 3x3 water -> Ice)",
            VerbMode.Ignite => $"{slotTag}Ignite (2AP, 6m — burns Wood / Water -> Steam)",
            VerbMode.Shock => $"{slotTag}Shock (3AP, 7m — chains 7 hops in Water)",
            VerbMode.Push => $"{slotTag}Push (2AP, adj — slam/drop, slides on Ice/Slopes)",
            VerbMode.Reinforce => $"{slotTag}Reinforce (2AP, 5m — MeshOffset shell)",
            VerbMode.Overwatch => $"{slotTag}Overwatch (2AP — click any cell to arm reaction shot)",
            VerbMode.SpringCut => $"{slotTag}Spring-Cut Trap {cutOrientation} (2AP, Wood/Ice)",
            VerbMode.TectonicSurge => $"{slotTag}Tectonic Surge (2AP, 6m — Biharmonic hill + Colossus stagger)",
            VerbMode.HeroSpecial => specialDesc,
            _ => ""
        }) + $" | Undo:{state.UndoCount}{hoverInfo}";

        foreach (var (mode, btn) in _verbButtons)
            btn.ButtonPressed = mode == activeMode;

        if (_profilerPanel.Visible)
        {
            RefreshProfiler(state);
        }

        UpdateMinimap(state, camTargetXZ);
        RefreshEndBanner(state, campaign);
    }

    private void OnMinimapGuiInput(InputEvent ev)
    {
        if (ev is InputEventMouseButton mb && mb.Pressed && mb.ButtonIndex == MouseButton.Left)
        {
            Vector2 sz = _minimapRect.Size;
            if (sz.X > 1f && sz.Y > 1f)
            {
                float u = Math.Clamp(mb.Position.X / sz.X, 0f, 1f);
                float v = Math.Clamp(mb.Position.Y / sz.Y, 0f, 1f);
                MinimapPanRequested?.Invoke(new Vector2(u * _minimapWorldWidth, v * _minimapWorldDepth));
            }
        }
    }

    private void UpdateMinimap(GameState state, Vector2? camTargetXZ)
    {
        var world = state.World;
        int w = Math.Max(1, world.Width);
        int d = Math.Max(1, world.Depth);
        _minimapWorldWidth = w;
        _minimapWorldDepth = d;

        if (_minimapImage == null || _minimapImage.GetWidth() != w || _minimapImage.GetHeight() != d)
        {
            _minimapImage = Image.CreateEmpty(w, d, false, Image.Format.Rgba8);
            _minimapTexture = ImageTexture.CreateFromImage(_minimapImage);
            _minimapRect.Texture = _minimapTexture;
            _minimapBaseBytes = new byte[w * d * 4];
            _minimapCacheKey = "";
        }

        string cacheKey = $"{state.Preset}:{state.Seed}:{w}:{d}:{state.TerrainEditsCount}:{Math.Round(world.WaterLevel, 2)}:{world.AqueductBreached}";
        if (_minimapCacheKey != cacheKey || _minimapBaseBytes == null)
        {
            _minimapCacheKey = cacheKey;
            _minimapBaseBytes = new byte[w * d * 4];
            for (int z = 0; z < d; z++)
            {
                for (int x = 0; x < w; x++)
                {
                    int idx = (z * w + x) * 4;
                    float r = 0.14f, g = 0.16f, b = 0.20f;
                    if (world.TryGetTopSolidSurface(x + 0.5, z + 0.5, out var hit))
                    {
                        double wDepth = hit.Material == MaterialKind.Ice ? 0.0 : world.GetWaterDepthAboveSurface(x + 0.5, z + 0.5, hit.Y);
                        bool hasUpperWater = !world.AqueductBreached && !double.IsNaN(world.UpperWaterLevel) && hit.Y > 3.2 &&
                            world.WaterMesh.TriangleCount > 0 && world.WaterMesh.CachedBounds.Contains(new g3.Vector3d(x + 0.5, 4.7, z + 0.5));
                        if (wDepth > 0.05 || hasUpperWater)
                        {
                            r = 0.14f; g = 0.50f; b = 0.88f;
                        }
                        else
                        {
                            (r, g, b) = hit.Material switch
                            {
                                MaterialKind.Earth => (0.44f, 0.34f, 0.22f),
                                MaterialKind.Stone => (0.54f, 0.56f, 0.62f),
                                MaterialKind.Wood => (0.64f, 0.44f, 0.20f),
                                MaterialKind.Bedrock => (0.24f, 0.25f, 0.28f),
                                MaterialKind.Ice => (0.68f, 0.90f, 0.98f),
                                _ => (0.35f, 0.35f, 0.35f)
                            };
                            float shade = Math.Clamp(0.70f + (float)hit.Y * 0.085f, 0.55f, 1.35f);
                            r = Math.Clamp(r * shade, 0f, 1f);
                            g = Math.Clamp(g * shade, 0f, 1f);
                            b = Math.Clamp(b * shade, 0f, 1f);
                        }
                    }
                    _minimapBaseBytes[idx] = (byte)(r * 255f);
                    _minimapBaseBytes[idx + 1] = (byte)(g * 255f);
                    _minimapBaseBytes[idx + 2] = (byte)(b * 255f);
                    _minimapBaseBytes[idx + 3] = 255;
                }
            }
        }

        byte[] frame = (byte[])_minimapBaseBytes.Clone();

        void PaintCell(int cx, int cz, byte cr, byte cg, byte cb)
        {
            if (cx < 0 || cx >= w || cz < 0 || cz >= d) return;
            int i = (cz * w + cx) * 4;
            frame[i] = cr;
            frame[i + 1] = cg;
            frame[i + 2] = cb;
            frame[i + 3] = 255;
        }

        foreach (var (sx, sz) in world.SteamClouds.Keys)
            PaintCell(sx, sz, 220, 232, 240);
        foreach (var (fx, fz) in world.FireCells)
            PaintCell(fx, fz, 255, 130, 35);
        var ez = world.ExitZone;
        for (int ezx = ez.MinX; ezx <= ez.MaxX; ezx++)
            for (int ezz = ez.MinZ; ezz <= ez.MaxZ; ezz++)
                PaintCell(ezx, ezz, 60, 255, 110);
        if (!world.AqueductBreached)
        {
            foreach (var tc in world.AqueductTriggerCells)
                PaintCell(tc.X, tc.Z, 255, 195, 45);
        }
        foreach (var bCell in world.BeaconCells)
        {
            if (state.IsBeaconIntact(bCell))
                PaintCell(bCell.X, bCell.Z, 235, 85, 235);
        }

        foreach (var u in state.Units.Where(u => u.IsAlive))
        {
            bool isSel = u.Id == state.SelectedUnitId;
            (byte ur, byte ug, byte ub) = u.Team == Team.Player
                ? (isSel ? ((byte)255, (byte)255, (byte)255) : ((byte)45, (byte)235, (byte)255))
                : (u.Archetype == UnitArchetype.Colossus ? ((byte)255, (byte)155, (byte)30) : ((byte)255, (byte)55, (byte)55));
            PaintCell(u.Position.X, u.Position.Z, ur, ug, ub);
            if (w >= 44 || u.Archetype == UnitArchetype.Colossus || isSel)
            {
                PaintCell(u.Position.X + 1, u.Position.Z, ur, ug, ub);
                PaintCell(u.Position.X, u.Position.Z + 1, ur, ug, ub);
            }
        }

        if (camTargetXZ.HasValue)
        {
            int tx = Math.Clamp((int)Math.Round(camTargetXZ.Value.X), 0, w - 1);
            int tz = Math.Clamp((int)Math.Round(camTargetXZ.Value.Y), 0, d - 1);
            PaintCell(tx, tz, 255, 255, 180);
            PaintCell(tx - 1, tz, 255, 255, 180);
            PaintCell(tx + 1, tz, 255, 255, 180);
            PaintCell(tx, tz - 1, 255, 255, 180);
            PaintCell(tx, tz + 1, 255, 255, 180);
        }

        _minimapImage.SetData(w, d, false, Image.Format.Rgba8, frame);
        _minimapTexture!.Update(_minimapImage);
    }

    private void RefreshProfiler(GameState state)
    {
        var inv = CultureInfo.InvariantCulture;
        var log = state.World.Log;
        string matSummary = string.Join("  ",
            new[] { MaterialKind.Earth, MaterialKind.Stone, MaterialKind.Wood, MaterialKind.Water, MaterialKind.Ice, MaterialKind.Bedrock }
                .Select(m => $"{m}:{(m == MaterialKind.Water ? state.World.WaterMesh.TriangleCount : state.World.CountMaterialTriangles(m))}t"));
        string recent = string.Join("\n", log.Records.TakeLast(10).Select(r =>
            string.Create(inv, $"  {r.OperationType,-24} | {r.Material,-7} | {r.ElapsedMs,6:F2}ms | out:{r.OutputTris,5}t | {r.Status}{(r.UsedRobustRepair ? " [Repair]" : "")}")));
        _profilerLabel.Text =
            "GEOMETRY3SHARP LIVE PROFILER [F3]\n" +
            $"Meshes: {matSummary}\n" +
            string.Create(inv, $"Ops: {log.Records.Count} | Mean: {log.MeanElapsedMs:F2}ms | Max: {log.MaxElapsedMs:F2}ms | Issues: {log.Issues.Count}\n\n") +
            "RECENT OPERATIONS:\n" + recent;
    }

    private void RefreshEndBanner(GameState state, CampaignState campaign)
    {
        foreach (Node child in _upgradeButtonsBox.GetChildren())
            child.QueueFree();

        if (state.Phase == TurnPhase.Victory)
        {
            _endBanner.Visible = true;
            _watchReplayButton.Visible = state.ReplayFramesJson.Count > 1;
            if (state.Preset != ArenaPreset.CustomSkirmish && campaign.CurrentMissionIndex + 1 < campaign.TotalMissions)
            {
                _endBannerLabel.Text =
                    $"MISSION {campaign.CurrentMissionIndex + 1}/{campaign.TotalMissions} COMPLETE!\n" +
                    $"{state.VictoryReason}\n\n" +
                    "Choose a Squad Upgrade for the next mission:";

                foreach (UpgradeKind upg in campaign.GetAvailableUpgradeChoices())
                {
                    var btn = new Button
                    {
                        Text = $"Deploy Next Mission + {CampaignState.DescribeUpgrade(upg)}"
                    };
                    btn.Modulate = new Color(0.65f, 0.95f, 0.85f);
                    btn.Pressed += () => UpgradeChosen?.Invoke(upg);
                    _upgradeButtonsBox.AddChild(btn);
                }
                _playAgainButton.Visible = false;
            }
            else
            {
                _endBannerLabel.Text =
                    (state.Preset == ArenaPreset.CustomSkirmish ? "SKIRMISH VICTORY!\n" : "CAMPAIGN VICTORY!\n") +
                    $"{state.VictoryReason}\n\n" +
                    $"Total Turns: {campaign.TotalTurns + state.TurnNumber} | Edits: {campaign.TotalTerrainEdits + state.TerrainEditsCount} | Collapses: {campaign.TotalCollapses + state.CollapsesCount}";
                _playAgainButton.Text = "Start New Campaign";
                _playAgainButton.Visible = true;
            }
        }
        else if (state.Phase == TurnPhase.Defeat)
        {
            _endBanner.Visible = true;
            _watchReplayButton.Visible = state.ReplayFramesJson.Count > 1;
            _endBannerLabel.Text = $"DEFEAT\n{state.VictoryReason}";
            _playAgainButton.Text = "Retry Campaign";
            _playAgainButton.Visible = true;
        }
        else
        {
            _endBanner.Visible = false;
        }
    }
}