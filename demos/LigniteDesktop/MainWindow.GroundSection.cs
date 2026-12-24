using System;
using System.Collections.Generic;
using System.Numerics;
using System.Threading.Tasks;
using System.Windows;

namespace LigniteDesktop
{
    /// <summary> "Cut the ground open": hides the ground in front of the section line and shows the layers in the cut face (geometry: <see cref="GroundSection"/>). </summary>
    public partial class MainWindow
    {
        DgmTileStore _cutStore;
        long _cutGen;
        DateTime _cutAt;
        bool _cutRunning, _cutDirty;

        bool CutOpen => CutOpenCheck?.IsChecked == true;

        /// <summary> the check box: on switching it on, the line goes through the lowest point of the ground, which is the pit floor </summary>
        void CutOpen_Clicked(object sender, RoutedEventArgs e)
        {
            if (CutOpen && _store != null) {
                bool alongY = SectionAlongYCheck.IsChecked == true;
                double bestX = 0, bestY = 0, best = double.MaxValue;
                using (AcquireSimExclusive()) {
                    for (double y = 12.5; y < _store.HeightMetres; y += 25)
                        for (double x = 12.5; x < _store.WidthMetres; x += 25) {
                            double z = _store.SampleHeight(x, y);
                            // gaps in the loaded data are filled with the lowest height (ZMin + 30): they are not the pit floor
                            if (z < best && z > _store.ZMin + 30.05) { best = z; bestX = x; bestY = y; }
                        }
                }
                double position = best < double.MaxValue ? 100.0 * (alongY ? bestX / _store.WidthMetres : bestY / _store.HeightMetres) : SectionSlider.Value;
                if (position != SectionSlider.Value) { SectionSlider.Value = position; return; }   // the slider cuts
            }
            Section_Changed(null, null);
        }

        /// <summary> computes the cut face off the UI thread from a copy of the terrain; a change while it runs starts it again afterwards </summary>
        async void UpdateGroundCut()
        {
            if (!CutOpen || _store == null) {
                Viewport.ClearGroundCut();
                _cutStore = null;
                return;
            }
            if (_cutRunning) { _cutDirty = true; return; }
            _cutRunning = true;
            _cutDirty = false;
            try {
                var store = _store;
                var copy = CloneLiveStore();
                var original = store.Original;
                _cutStore = store; _cutGen = copy.TotalTileWriteGen; _cutAt = DateTime.UtcNow;
                bool alongY = SectionAlongYCheck.IsChecked == true;
                float w = (float)copy.WidthMetres, h = (float)copy.HeightMetres, f = (float)(SectionSlider.Value / 100.0);
                Vector2 a = alongY ? new Vector2(f * w, 0f) : new Vector2(0f, f * h);
                Vector2 b = alongY ? new Vector2(f * w, h) : new Vector2(w, f * h);
                double step = Math.Clamp(Vector2.Distance(a, b) / 1000.0, 2.0, 10.0);
                var section = await Task.Run(() => GroundSection.Compute(copy, original, a, b, step));
                if (CutOpen && ReferenceEquals(store, _store)) {
                    Viewport.SetGroundCut(ToDisplay(section), alongY ? Vector2.UnitX : Vector2.UnitY, alongY ? f * w : f * h);
                    if (section.Refused > 0) StatusText.Text = $"Cut face incomplete: {section.Refused} pieces refused ({section.Error})";
                }
            } catch (Exception ex) {
                Viewport.ClearGroundCut();
                StatusText.Text = "Cutting the ground open failed: " + ex.Message;
            } finally {
                _cutRunning = false;
            }
            if (_cutDirty) UpdateGroundCut();
        }

        /// <summary> per frame: new terrain, or digging and dumping since the last cut (then at most every 2 s) </summary>
        void RefreshGroundCut()
        {
            if (!CutOpen || _store == null) return;
            if (_cutStore != null && !ReferenceEquals(_cutStore, _store)) Viewport.ClearGroundCut();   // the face of the old terrain
            if (_cutRunning) return;
            if (!ReferenceEquals(_cutStore, _store) || _store.TotalTileWriteGen != _cutGen && DateTime.UtcNow - _cutAt > TimeSpan.FromSeconds(2))
                UpdateGroundCut();
        }

        static SubsurfaceMesh ToDisplay(GroundSection section)
        {
            var pos = new List<Vector3>(); var col = new List<Vector3>(); var idx = new List<uint>();
            foreach (var face in section.Faces) {
                var color = face.Class == 4 ? new Vector3(0.62f, 0.50f, 0.40f) : GeologySurfaces.ClassColor(face.Class);   // 4: dumped
                foreach (int t in face.Mesh.TriangleIndices()) {
                    var tri = face.Mesh.GetTriangle(t);
                    foreach (int v in new[] { tri.a, tri.b, tri.c }) {
                        var p = face.Mesh.GetVertex(v);
                        idx.Add((uint)pos.Count);
                        pos.Add(new Vector3((float)p.x, (float)p.y, (float)p.z));
                        col.Add(color);
                    }
                }
            }
            return new SubsurfaceMesh { Positions = pos.ToArray(), Colors = col.ToArray(), Indices = idx.ToArray() };
        }
    }
}
