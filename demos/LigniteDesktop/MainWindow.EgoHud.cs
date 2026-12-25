using System.Diagnostics;
using System.Windows.Media;

namespace LigniteDesktop
{
    public partial class MainWindow
    {
        EgoMessageHold _egoHold = new EgoMessageHold();
        readonly Stopwatch _egoHoldClock = Stopwatch.StartNew();

        /// <summary> Puts the reason why the machine is not doing what the keys say on screen, in the frame in which it applies, and marks its place. </summary>
        void ShowEgoReason(EgoPoseHandoff pose)
        {
            string reason = Viewport.EgoKeysNotReaching ? EgoReasons.KeysNotReaching : pose?.LocalRefusalReason;
            if (!_auto.IsActive) {
                string error = _simWorker?.LastError;
                reason = EgoReasons.SimStopped + (string.IsNullOrEmpty(error) ? "" : " (" + error + ")");
            } else if (_auto.LastManualStep.RefusalReason?.StartsWith(EgoReasons.CutFailedPrefix, System.StringComparison.Ordinal) == true) {
                reason = _auto.LastManualStep.RefusalReason;
            }
            reason = _egoHold.Update(reason, pose?.RefusalSpot, _egoHoldClock.Elapsed.TotalSeconds);
            Viewport.SetRefusalMarker(_egoHold.Spot);
            if (EgoHudRefusalText == null) return;
            string text = EgoReasons.Text(reason, UiStrings.Current == UiLanguage.De);
            if (text.Length > 0) text = "⚠ " + text;
            if (EgoHudRefusalText.Text == text) return;
            EgoHudRefusalText.Text = text;
            EgoHudRefusalText.ToolTip = text.Length > 0 ? text : null;
            EgoHudRefusalText.Foreground = Brushes.Salmon;
        }

        void ClearEgoReason()
        {
            _egoHold = new EgoMessageHold();
            Viewport.SetRefusalMarker(null);
            if (EgoHudRefusalText != null) EgoHudRefusalText.Text = "";
        }
    }
}
