using System;
using System.Collections.Generic;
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
        public float DeepWindow = 8f;         // cut depth below the standing level (m)
        public float BatterDeg = 55f;         // Arbeitsboeschung
        public int Terraces = 0;              // 0 = automatic from the wheel diameter
        public bool TopDown = false;          // Fallschnitt (top to bottom) instead of Terrassenschnitt (bottom to top)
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
                case MiningMethod.HalfBlockParallel: stepAlong = MathF.Max(5f, 0.85f * D * MathF.Tan(cover)); loA = hiA = 0; break;
                case MiningMethod.ContinuousParallel: stepAlong = 3f; loA = hiA = 2.5f * Deg; break;
                default: stepAlong = MathF.Max(6f, 0.85f * 2f * D * MathF.Tan(cover)); loA = hiA = userHalf; break;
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
}
