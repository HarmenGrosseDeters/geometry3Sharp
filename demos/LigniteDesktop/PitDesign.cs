using System;
using System.Collections.Generic;
using System.Linq;
using System.Numerics;
using G3Demos.Demos;

namespace LigniteDesktop
{
    /// <summary> A point in metres (double precision; the design is computed in double, only the adapters to the demo's <see cref="Vector2"/> lists round) </summary>
    public readonly struct PitPoint
    {
        public readonly double X, Y, Z;
        public PitPoint(double x, double y, double z) { X = x; Y = y; Z = z; }
        public double PlanDistance(in PitPoint o) => Math.Sqrt((X - o.X) * (X - o.X) + (Y - o.Y) * (Y - o.Y));
        public bool SameAs(in PitPoint o) => X == o.X && Y == o.Y && Z == o.Z;
    }

    /// <summary> Convex pit floor outline (counter-clockwise polygon) with a signed distance: negative inside, positive outside </summary>
    public sealed class PitFloor
    {
        readonly double[] _x, _y;
        public double Cx { get; }
        public double Cy { get; }
        public int Count => _x.Length;
        public IReadOnlyList<(double X, double Y)> Vertices { get { var v = new List<(double, double)>(_x.Length); for (int i = 0; i < _x.Length; ++i) v.Add((_x[i], _y[i])); return v; } }
        public double MaxVertexDistance { get; }

        public PitFloor(IReadOnlyList<(double X, double Y)> ccw, double cx, double cy)
        {
            if (ccw == null || ccw.Count < 3) throw new ArgumentException("a floor needs at least 3 vertices");
            _x = new double[ccw.Count]; _y = new double[ccw.Count];
            double area2 = 0;
            for (int i = 0; i < ccw.Count; ++i) { _x[i] = ccw[i].X; _y[i] = ccw[i].Y; }
            for (int i = 0; i < _x.Length; ++i) { int j = (i + 1) % _x.Length; area2 += _x[i] * _y[j] - _x[j] * _y[i]; }
            if (!(area2 > 0)) throw new ArgumentException("the floor polygon must be counter-clockwise");
            for (int i = 0; i < _x.Length; ++i) {
                int j = (i + 1) % _x.Length, k = (i + 2) % _x.Length;
                if ((_x[j] - _x[i]) * (_y[k] - _y[j]) - (_y[j] - _y[i]) * (_x[k] - _x[j]) < -1e-9) throw new ArgumentException("the floor polygon must be convex");
            }
            Cx = cx; Cy = cy;
            double m = 0;
            for (int i = 0; i < _x.Length; ++i) m = Math.Max(m, Math.Sqrt((_x[i] - cx) * (_x[i] - cx) + (_y[i] - cy) * (_y[i] - cy)));
            MaxVertexDistance = m;
        }

        public static PitFloor Ellipse(double cx, double cy, double a, double b, int n = 96, double rotationRad = 0)
        {
            var v = new List<(double, double)>(n);
            double cr = Math.Cos(rotationRad), sr = Math.Sin(rotationRad);
            for (int i = 0; i < n; ++i) {
                double t = 2 * Math.PI * i / n;
                double ex = a * Math.Cos(t), ey = b * Math.Sin(t);
                v.Add((cx + ex * cr - ey * sr, cy + ex * sr + ey * cr));
            }
            return new PitFloor(v, cx, cy);
        }

        public double SignedDistance(double x, double y)
        {
            double best = double.MaxValue;
            bool inside = true;
            int n = _x.Length;
            for (int i = 0, j = n - 1; i < n; j = i++) {
                double ax = _x[j], ay = _y[j], bx = _x[i], by = _y[i];
                double ex = bx - ax, ey = by - ay;
                double l2 = ex * ex + ey * ey;
                double t = l2 > 0 ? Math.Clamp(((x - ax) * ex + (y - ay) * ey) / l2, 0.0, 1.0) : 0.0;
                double px = ax + t * ex - x, py = ay + t * ey - y;
                double d2 = px * px + py * py;
                if (d2 < best) best = d2;
                // counter-clockwise: the interior is on the left of every edge (convex polygon)
                if (ex * (y - ay) - ey * (x - ax) < 0) inside = false;
            }
            double d = Math.Sqrt(best);
            return inside ? -d : d;
        }
    }

    /// <summary>
    /// Parameters of a generic benched pit. Every value is a named input, none is a claim about a real mine; "assumed" marks a value without a public source.
    /// All outputs derived from this design are NOT CERTIFIED.
    /// </summary>
    public sealed class PitDesignParameters
    {
        /// <summary> bench (single slope) height; default = the demo's high cut of 30 m; the design refuses more than <see cref="ExcavatorSpec.MaxBench"/> (1.8 wheel diameters) </summary>
        public double BenchHeightM = 30.0;
        /// <summary> batter of the bench wall; 26 deg is the default that holds a 30 m face in the weakest in-situ layer of the demo (sand, wet, Fs 1.36; the demo's 38 deg excavator default does not: Fs 0.82). Use PitSlopeSizing.MaxStableBatter for the layers of a site. </summary>
        public double BatterDeg = 26.0;
        /// <summary> berm width; 0 = the working minimum derived from the machine (stand-off + half machine width + belt clearance) </summary>
        public double BermWidthM = 0.0;
        /// <summary> a final (non-working) wall: the working-berm minimum does not apply, the ramp width stays the lower bound </summary>
        public bool FinalWall;
        /// <summary> optional bench-scale stability: factor of safety of one bench face from its toe height and batter (see PitSlopeSizing.BenchFsFunction); null = not checked </summary>
        public Func<double, double, double> BenchFs;   // null: the default, the weakest in-situ class of the demo (0-3), pore ratio 0.25 (a design is always checked)
        /// <summary> a bench face below this factor of safety is refused (the demo's GEO-3 permanent factor) </summary>
        public double MinBenchFs = 1.25;
        public PitDesignParameters Clone() => (PitDesignParameters)MemberwiseClone();
        public double BeltClearanceM = 8.0;     // assumed: machine side to belt axis
        public double BeltWidthM = 3.0;         // assumed
        public double BermEdgeClearanceM = 4.0; // assumed: belt axis side to the berm's inner edge
        public double RampWidthM = 48.0;        // machine width 46 m + 2 m (Bagger 288, published 46 m)
        /// <summary> crawler travel limit; 1:18 = 3.18 deg, see MINE_DIGITAL_TWIN.md section 5 (one web source, internally inconsistent) </summary>
        public double RampMaxGradeDeg = 3.18;
        public double RampDesignFraction = 0.9; // ramps are built at 90 % of the limit
        public double BeltMaxGradeDeg = 16.0;   // design value below the published 18 deg for elevating belts
        public double SliceDepthM = 6.0;        // = MiningOptions.CutDepth
        public double FloorZ = 0.0;
        public int BenchCount = 4;
        public double RampStartAngleRad = 0.0;
        public double ConnectorAngleRad = Math.PI;
        public double VertexSpacingM = 20.0;    // belt ring and ramp vertex spacing
        public ExcavatorSpec Spec = ExcavatorSpec.Bagger288;
    }

    public sealed class PitBench
    {
        public int Index;            // 1 = lowest bench; bench b removes the slab between ToeZ and CrestZ
        public double ToeZ, CrestZ;
        public double ToeD, CrestD;  // signed distance to the floor outline of the wall's toe and crest
        public double StandD;        // machine pivot line (toe side of the berm)
        public double BeltD;         // belt axis on the berm
    }

    public sealed class PitRamp
    {
        public int Bench;
        public PitPoint[] Centreline;
        public double WidthM;
        public double DesignGradeDeg;
        public double StartTheta, EndTheta;
        public double LengthM;
        public double CutM3, FillM3;   // against the final stair surface; the fill is temporary
    }

    public sealed class PitBeltSegment
    {
        public int From, To;         // node ids
        public int Ring;             // ring index (0-based, ring r lies at the berm of bench r + 1) or -1 for a connector
        public bool IsConnector => Ring < 0;
        public int ConnectorFromRing;
    }

    public sealed class PitBeltNetwork
    {
        public List<PitPoint> Nodes { get; } = new List<PitPoint>();
        public List<PitBeltSegment> Segments { get; } = new List<PitBeltSegment>();
        /// <summary> node ids of ring r in angle order; the first and the last entry are the same node (closed ring) </summary>
        public List<int[]> Rings { get; } = new List<int[]>();
        public List<double> RingTheta { get; } = new List<double>();
        public int OutletNode { get; set; } = -1;   // top ring node at the connector angle: the belt chain's exit toward the rim bunker

        public double SegmentGradeDeg(PitBeltSegment s)
        {
            var a = Nodes[s.From]; var b = Nodes[s.To];
            double l = a.PlanDistance(b);
            return Math.Atan2(Math.Abs(b.Z - a.Z), l) * 180.0 / Math.PI;
        }

        public double MaxGradeDeg()
        {
            double m = 0;
            foreach (var s in Segments) m = Math.Max(m, SegmentGradeDeg(s));
            return m;
        }
    }

    /// <summary>
    /// A generic benched open pit around a convex floor: benches of equal height with a wall at the working batter and a berm of working width, a haul ramp
    /// per bench that climbs at a fixed grade along the wall (a spiral), a level belt ring on every berm and one straight slope belt between two rings.
    /// The geometry is exact in the sense that the wall slope, the berm widths and the ramp grade hold by construction; the tests measure them independently.
    /// </summary>
    public sealed class PitDesign
    {
        public PitDesignParameters P { get; }
        public PitFloor Floor { get; }
        public double BermWidthM { get; private set; }
        public double WallRunM { get; private set; }
        public double CycleM => WallRunM + BermWidthM;
        public double StandOffM { get; private set; }
        public double BeltOffsetM { get; private set; }
        public double MinWorkingBermM { get; private set; }
        public double TanBatter { get; private set; }
        public List<PitBench> Benches { get; } = new List<PitBench>();
        public List<PitRamp> Ramps { get; } = new List<PitRamp>();
        public PitBeltNetwork Belts { get; } = new PitBeltNetwork();
        public List<string> Issues { get; } = new List<string>();
        public bool Valid => Issues.Count == 0;
        public double TopZ => P.FloorZ + P.BenchCount * P.BenchHeightM;

        PitDesign(PitFloor floor, PitDesignParameters p) { Floor = floor; P = p; }

        public static MiningOptions OptionsFor(PitDesignParameters p, int slices = 1) => new MiningOptions {
            Method = MiningMethod.FullBlockParallel, Kind = CutKind.High, FaceRight = true, Slices = Math.Max(1, slices), Pendel = true,
            CutDepth = (float)p.SliceDepthM, HighWindow = (float)p.BenchHeightM, DeepWindow = 0f, BatterDeg = (float)p.BatterDeg, Spec = p.Spec
        };

        /// <summary> the least berm in which the machine stands at its stand-off from the face and the belt runs beside it </summary>
        public static double WorkingBerm(PitDesignParameters p, out double standOff, out double beltOffset)
        {
            standOff = MiningPlan.StandOff(OptionsFor(p));
            beltOffset = standOff + p.Spec.Width * 0.5 + p.BeltClearanceM;
            return Math.Max(beltOffset + p.BeltWidthM * 0.5 + p.BermEdgeClearanceM, p.Spec.MinBerm);
        }

        public static PitDesign Create(PitFloor floor, PitDesignParameters p)
        {
            var d = new PitDesign(floor, p ?? new PitDesignParameters());
            d.Build();
            return d;
        }

        void Build()
        {
            if (P.BenchCount < 1) Issues.Add("BenchCount must be at least 1");
            if (P.BenchHeightM > P.Spec.Reach + 1e-9) Issues.Add($"bench height {P.BenchHeightM:F1} m exceeds the wheel's reach {P.Spec.Reach:F0} m");
            if (P.BenchHeightM > P.Spec.MaxBench + 1e-9) Issues.Add($"bench height {P.BenchHeightM:F1} m exceeds the machine's maximum bench {P.Spec.MaxBench:F1} m");
            if (P.BatterDeg <= 5 || P.BatterDeg >= 80) Issues.Add("batter angle out of range");
            TanBatter = Math.Tan(P.BatterDeg * Math.PI / 180.0);
            WallRunM = P.BenchHeightM / TanBatter;
            MinWorkingBermM = WorkingBerm(P, out double stand, out double belt);
            StandOffM = stand; BeltOffsetM = belt;
            BermWidthM = P.BermWidthM > 0 ? P.BermWidthM : MinWorkingBermM;   // FinalWall without a width: the working berm
            if (!P.FinalWall && BermWidthM < MinWorkingBermM - 1e-9) Issues.Add($"berm width {BermWidthM:F1} m is below the working minimum {MinWorkingBermM:F1} m");
            if (BermWidthM < P.RampWidthM) Issues.Add("berm narrower than the ramp");
            double inscribed = -Floor.SignedDistance(Floor.Cx, Floor.Cy);
            if (inscribed < BeltOffsetM + 30.0) Issues.Add($"the floor is too small: its inscribed radius {inscribed:F0} m must exceed belt offset + 30 m = {BeltOffsetM + 30.0:F0} m");
            if (Issues.Count > 0 && P.BenchCount < 1) return;

            {   // bench-scale stability is always checked (physically impossible states are never allowed)
                var benchFs = P.BenchFs ?? PitSlopeSizing.DefaultBenchFs(P);
                // a single bench face is unstable regardless of the overall slope: refuse it (physically impossible state)
                for (int b = 1; b <= Math.Max(1, P.BenchCount); ++b) {
                    double toeZ = P.FloorZ + (b - 1) * P.BenchHeightM;
                    double fs = benchFs(toeZ, P.BatterDeg);
                    if (!(fs >= P.MinBenchFs)) { Issues.Add($"bench {b} face at {P.BatterDeg:F0} deg has factor of safety {fs:F2} below {P.MinBenchFs:F2}: unstable"); break; }
                }
            }
            for (int b = 1; b <= Math.Max(1, P.BenchCount); ++b) {
                double toeD = (b - 1) * CycleM;
                Benches.Add(new PitBench {
                    Index = b, ToeZ = P.FloorZ + (b - 1) * P.BenchHeightM, CrestZ = P.FloorZ + b * P.BenchHeightM,
                    ToeD = toeD, CrestD = toeD + WallRunM, StandD = toeD - StandOffM, BeltD = toeD - BeltOffsetM
                });
            }
            if (inscribed < BeltOffsetM + 30.0) return;
            BuildRamps();
            BuildBelts();
            if (CycleM <= 0 || Math.Atan2(P.BenchHeightM, CycleM) * 180.0 / Math.PI > P.BeltMaxGradeDeg + 1e-9)
                Issues.Add($"the slope belt between two berms would be {Math.Atan2(P.BenchHeightM, CycleM) * 180.0 / Math.PI:F1} deg, above {P.BeltMaxGradeDeg:F0} deg: widen the berm");
        }

        /// <summary> design surface of the benches as a function of the signed distance to the floor (the "stair") </summary>
        public double StairZ(double d)
        {
            if (d <= 0) return P.FloorZ;
            int n = P.BenchCount;
            double cycle = CycleM;
            int k = (int)Math.Floor(d / cycle);
            if (k < n) {
                double r = d - k * cycle;
                double zBase = P.FloorZ + k * P.BenchHeightM;
                return r <= WallRunM ? zBase + r * TanBatter : zBase + P.BenchHeightM;
            }
            // above the last berm the final wall continues at the batter
            double dTopBerm = (n - 1) * cycle + WallRunM + BermWidthM;
            double zTop = P.FloorZ + n * P.BenchHeightM;
            return d <= dTopBerm ? zTop : zTop + (d - dTopBerm) * TanBatter;
        }

        public double DesignZ(double x, double y) => StairZ(Floor.SignedDistance(x, y));

        /// <summary> the point at angle theta around the floor centre where the signed distance equals d (null if the level set is not reached from the centre) </summary>
        public PitPoint? PointAt(double theta, double d, double z = 0.0)
        {
            double ux = Math.Cos(theta), uy = Math.Sin(theta);
            double sd0 = Floor.SignedDistance(Floor.Cx, Floor.Cy);
            if (!(sd0 < d)) return null;
            double lo = 0, hi = Floor.MaxVertexDistance + Math.Max(d, 0) + 10.0;
            for (int i = 0; i < 64; ++i) {
                double mid = 0.5 * (lo + hi);
                if (Floor.SignedDistance(Floor.Cx + mid * ux, Floor.Cy + mid * uy) < d) lo = mid; else hi = mid;
            }
            double t = 0.5 * (lo + hi);
            return new PitPoint(Floor.Cx + t * ux, Floor.Cy + t * uy, z);
        }

        double RadiusAt(double theta, double d) { var p = PointAt(theta, d); return p.HasValue ? Math.Sqrt((p.Value.X - Floor.Cx) * (p.Value.X - Floor.Cx) + (p.Value.Y - Floor.Cy) * (p.Value.Y - Floor.Cy)) : 1.0; }

        void BuildRamps()
        {
            double g = Math.Tan(P.RampMaxGradeDeg * P.RampDesignFraction * Math.PI / 180.0);
            double theta = P.RampStartAngleRad;
            foreach (var b in Benches) {
                var pts = new List<PitPoint>();
                double z = b.ToeZ, d = b.ToeD;
                var p0 = PointAt(theta, d, z);
                if (!p0.HasValue) { Issues.Add($"ramp {b.Index}: start point not reachable"); return; }
                pts.Add(p0.Value);
                double theta0 = theta, length = 0;
                PitPoint prev = p0.Value;
                int guard = 0;
                while (z < b.CrestZ - 1e-9 && guard++ < 100000) {
                    double zNew = Math.Min(z + g * P.VertexSpacingM, b.CrestZ);
                    double dNew = b.ToeD + (zNew - b.ToeZ) / TanBatter;
                    double target = (zNew - z) / g;     // planar length that gives exactly the design grade
                    double r = Math.Max(RadiusAt(theta, dNew), 1.0);
                    double hiA = Math.Max(target / r, 1e-6), loA = 0;
                    PitPoint? q = null;
                    while (true) {
                        q = PointAt(theta + hiA, dNew, zNew);
                        if (!q.HasValue) { Issues.Add($"ramp {b.Index}: path leaves the design"); return; }
                        if (prev.PlanDistance(q.Value) >= target) break;
                        if (hiA > 1.0) { Issues.Add($"ramp {b.Index}: no point at the design grade within one radian of the last point"); return; }
                        loA = hiA; hiA *= 2;
                    }
                    for (int it = 0; it < 60; ++it) {
                        double mid = 0.5 * (loA + hiA);
                        var qm = PointAt(theta + mid, dNew, zNew);
                        if (!qm.HasValue) { Issues.Add($"ramp {b.Index}: path leaves the design"); return; }
                        if (prev.PlanDistance(qm.Value) < target) loA = mid; else hiA = mid;
                    }
                    q = PointAt(theta + hiA, dNew, zNew);
                    theta += hiA; z = zNew; d = dNew;
                    length += prev.PlanDistance(q.Value);
                    prev = q.Value;
                    pts.Add(prev);
                }
                if (z < b.CrestZ - 1e-9) { Issues.Add($"ramp {b.Index}: did not reach the crest height"); return; }
                var ramp = new PitRamp {
                    Bench = b.Index, Centreline = pts.ToArray(), WidthM = P.RampWidthM,
                    DesignGradeDeg = Math.Atan(g) * 180.0 / Math.PI, StartTheta = theta0, EndTheta = theta, LengthM = length
                };
                MeasureRampEarthwork(ramp, b);
                Ramps.Add(ramp);
            }
        }

        // cross-sections of the ramp surface against the final stair (the ledge is centred on the wall line, so cut and fill are of similar size)
        void MeasureRampEarthwork(PitRamp r, PitBench b)
        {
            const double du = 1.0;
            double cut = 0, fill = 0;
            for (int i = 1; i < r.Centreline.Length; ++i) {
                var a = r.Centreline[i - 1]; var c = r.Centreline[i];
                double ds = a.PlanDistance(c);
                double zr = 0.5 * (a.Z + c.Z);
                double dc = b.ToeD + (zr - b.ToeZ) / TanBatter;
                for (double u = -r.WidthM / 2 + du / 2; u < r.WidthM / 2; u += du) {
                    double diff = zr - StairZ(dc + u);
                    if (diff > 0) fill += diff * ds * du; else cut += -diff * ds * du;
                }
            }
            r.CutM3 = cut; r.FillM3 = fill;
        }

        void BuildBelts()
        {
            int rings = Benches.Count + 1;       // one ring per bench berm plus the collector ring on the top berm
            double rMax = Math.Max(1.0, RadiusAt(0, (Benches.Count) * CycleM - BeltOffsetM));
            double perim = 2 * Math.PI * rMax;
            int n = Math.Max(72, (int)Math.Ceiling(perim / Math.Max(2.0, P.VertexSpacingM)));
            for (int r = 0; r < rings; ++r) {
                double d = r * CycleM - BeltOffsetM;
                double z = P.FloorZ + r * P.BenchHeightM;
                var ids = new int[n + 1];
                for (int i = 0; i < n; ++i) {
                    double th = 2 * Math.PI * i / n;
                    var pt = PointAt(th, d, z);
                    if (!pt.HasValue) { Issues.Add($"belt ring {r}: not reachable at angle index {i}"); return; }
                    Belts.Nodes.Add(pt.Value);
                    ids[i] = Belts.Nodes.Count - 1;
                }
                ids[n] = ids[0];
                Belts.Rings.Add(ids);
                for (int i = 0; i < n; ++i) Belts.Segments.Add(new PitBeltSegment { From = ids[i], To = ids[i + 1], Ring = r });
            }
            // the slope belts: radial, between the same angle index of two rings, sharing the ring nodes (node continuity)
            int m = (int)Math.Round(((P.ConnectorAngleRad % (2 * Math.PI)) + 2 * Math.PI) % (2 * Math.PI) / (2 * Math.PI) * n) % n;
            for (int r = 0; r + 1 < rings; ++r)
                Belts.Segments.Add(new PitBeltSegment { From = Belts.Rings[r][m], To = Belts.Rings[r + 1][m], Ring = -1, ConnectorFromRing = r });
            Belts.OutletNode = Belts.Rings[rings - 1][m];
            for (int r = 0; r < rings; ++r) Belts.RingTheta.Add(2 * Math.PI * m / n);
        }

        /// <summary> the crawler haul route from the floor to the top berm: ramp, level radial hop over the berm, next ramp; vertices at most <paramref name="stepM"/> apart </summary>
        public List<PitPoint> HaulRoute(double stepM = 8.0)
        {
            var route = new List<PitPoint>();
            for (int i = 0; i < Ramps.Count; ++i) {
                var c = Ramps[i].Centreline;
                if (route.Count > 0) {
                    // the hop from the previous ramp's top to this ramp's toe: both lie on the same ray, at the same height
                    var a = route[route.Count - 1]; var b = c[0];
                    int k = Math.Max(1, (int)Math.Ceiling(a.PlanDistance(b) / stepM));
                    for (int j = 1; j < k; ++j) route.Add(new PitPoint(a.X + (b.X - a.X) * j / k, a.Y + (b.Y - a.Y) * j / k, a.Z));
                }
                route.AddRange(c);
            }
            return route;
        }

        /// <summary> steepest gradient of a polyline over a travel baseline (as the T1 check measures it) </summary>
        public static double MaxGradeDeg(IReadOnlyList<PitPoint> line, double baselineM = 6.0)
        {
            double max = 0;
            for (int i = 0; i < line.Count; ++i) {
                double acc = 0; int j = i;
                while (j + 1 < line.Count && acc < baselineM) { acc += line[j].PlanDistance(line[j + 1]); ++j; }
                if (acc < baselineM * 0.5) continue;
                max = Math.Max(max, Math.Atan2(Math.Abs(line[j].Z - line[i].Z), acc) * 180.0 / Math.PI);
            }
            return max;
        }

        /// <summary> the face line of a bench between two angles at a given signed distance (counter-clockwise: the face lies to the right, the machine on the left) </summary>
        public List<Vector2> BenchLine(double d, double theta0, double theta1, double stepM = 10.0)
        {
            var line = new List<Vector2>();
            var p0 = PointAt(theta0, d);
            if (!p0.HasValue) return line;
            double r = Math.Max(1.0, Math.Sqrt((p0.Value.X - Floor.Cx) * (p0.Value.X - Floor.Cx) + (p0.Value.Y - Floor.Cy) * (p0.Value.Y - Floor.Cy)));
            int n = Math.Max(2, (int)Math.Ceiling(Math.Abs(theta1 - theta0) * r / stepM) + 1);
            for (int i = 0; i < n; ++i) {
                var p = PointAt(theta0 + (theta1 - theta0) * i / (n - 1), d);
                if (p.HasValue) line.Add(new Vector2((float)p.Value.X, (float)p.Value.Y));
            }
            return line;
        }
    }

    /// <summary> A pit floor and bench levels derived from a terrain: the existing pit's contour, so the design widens the pit from its present face </summary>
    public sealed class PitFitResult
    {
        public PitFloor Floor;
        /// <summary> FloorZ = the contour level of the floor outline (with narrowDown: the level of the rim, whose floor lies inside it); the design floor is <see cref="DesignFloorZ"/> (use that one for PitDesignParameters.FloorZ) </summary>
        public double FloorZ, ContourLevel, MinZ, HighZ, InscribedM;
        /// <summary> height of the design floor: the contour level, or lower when a seam base is given (the design then deepens the floor to the seam base) </summary>
        public double DesignFloorZ;
        public int BenchCount;
        /// <summary> share of the floor polygon (grid samples) where the terrain is at most 1 m above the floor level </summary>
        public double FloorFitShare;
        public bool ReachesWindowEdge;
        /// <summary> empty when the fit is usable; otherwise why it is not (no floor, poor hull, pit cut by the window, design leaves the window) </summary>
        public string Note = "";
        public bool Ok => Floor != null && Note.Length == 0;
        public int UncappedBenchCount;
        public double WindowShare;

        /// <summary> lowers the bench count until the design's plan area to the top crest lies at least <paramref name="minShare"/> inside the window (the final wall then continues at the batter) </summary>
        internal void CapBenches(double x0, double y0, double x1, double y1, PitDesignParameters p, double minShare)
        {
            UncappedBenchCount = BenchCount;
            double run = p.BenchHeightM / Math.Tan(p.BatterDeg * Math.PI / 180.0);
            double cycle = run + PitDesign.WorkingBerm(p, out _, out _);
            double Share(int n)
            {
                double dTop = (n - 1) * cycle + run, ext = dTop + Floor.MaxVertexDistance + 100;
                double step = Math.Max(50.0, ext / 150.0);
                int tot = 0, ins = 0;
                for (double y = Floor.Cy - ext; y < Floor.Cy + ext; y += step) for (double x = Floor.Cx - ext; x < Floor.Cx + ext; x += step) {
                    if (Floor.SignedDistance(x, y) > dTop) continue;
                    ++tot; if (x >= x0 && y >= y0 && x < x1 && y < y1) ++ins;
                }
                return tot > 0 ? (double)ins / tot : 0;
            }
            // the share falls as benches are added: the largest count that still holds the share (binary search; 1 bench if none does)
            int lo = 1, hi = BenchCount, bestN = 1;
            while (lo <= hi) {
                int mid = (lo + hi) / 2;
                if (Share(mid) >= minShare) { bestN = mid; lo = mid + 1; } else hi = mid - 1;
            }
            BenchCount = bestN;
            WindowShare = Share(bestN);
            if (WindowShare < minShare) Note = $"the design leaves the window: {WindowShare:P0} of its plan area inside with {bestN} bench(es)";
            else if (ReachesWindowEdge) Note = "the pit contour reaches the window edge: the pit is cut by the window";
        }
    }

    public static class PitFit
    {
        /// <summary>
        /// Finds the deepest cell of the window, floods the terrain at or below a rising level from it, and takes the convex hull of the flooded cells as the floor,
        /// at the first level where the largest inscribed circle holds the machine's stand-off and belt (belt offset + 60 m).
        /// </summary>
        public static PitFitResult FromTerrain(Func<double, double, double> terrain, double x0, double y0, double x1, double y1, double cellM, PitDesignParameters p, double minFitShare = 0.9, double minWindowShare = 0.9, Func<double, double, double> seamBaseZ = null, bool narrowDown = false)
            // narrowDown (needs seamBaseZ): the flooded hull is taken as the rim, the floor lies the stair's run inside it; a rim that reaches the window edge is not accepted. Without seamBaseZ it only adds the edge rule.
        {
            p ??= new PitDesignParameters();
            int nx = (int)Math.Floor((x1 - x0) / cellM), ny = (int)Math.Floor((y1 - y0) / cellM);
            var z = new double[nx * ny];
            double minZ = double.MaxValue, maxZ = double.MinValue; int seed = 0;
            for (int j = 0; j < ny; ++j) for (int i = 0; i < nx; ++i) {
                double v = terrain(x0 + (i + 0.5) * cellM, y0 + (j + 0.5) * cellM);
                if (double.IsNaN(v) || double.IsInfinity(v)) v = double.MaxValue;   // no data: never the deepest cell, never flooded
                z[i + j * nx] = v;
                if (v < minZ) { minZ = v; seed = i + j * nx; }
                if (v > maxZ && v < double.MaxValue) maxZ = v;
            }
            if (nx <= 0 || ny <= 0 || cellM <= 0 || minZ == double.MaxValue) return new PitFitResult { Note = "empty window or no data" };
            PitDesign.WorkingBerm(p, out _, out double beltOffset);
            double need = beltOffset + 60.0;
            PitFitResult best = null;
            for (double level = minZ + 5.0; level < maxZ; level += 5.0) {
                var inRegion = new bool[nx * ny];
                var queue = new Queue<int>(); queue.Enqueue(seed); inRegion[seed] = true;
                bool edge = false; int count = 0;
                var pts = new List<(double, double)>();
                while (queue.Count > 0) {
                    int c = queue.Dequeue(); int i = c % nx, j = c / nx; ++count;
                    if (i == 0 || j == 0 || i == nx - 1 || j == ny - 1) edge = true;
                    pts.Add((x0 + (i + 0.5) * cellM, y0 + (j + 0.5) * cellM));
                    for (int k = 0; k < 4; ++k) {
                        int ii = i + (k == 0 ? 1 : k == 1 ? -1 : 0), jj = j + (k == 2 ? 1 : k == 3 ? -1 : 0);
                        if (ii < 0 || jj < 0 || ii >= nx || jj >= ny) continue;
                        int cc = ii + jj * nx;
                        if (!inRegion[cc] && z[cc] <= level) { inRegion[cc] = true; queue.Enqueue(cc); }
                    }
                }
                if (count < 12) continue;
                if (narrowDown && edge) break;   // a rim that leaves the window is not the pit's rim: higher levels only get worse
                var hull = ConvexHull(pts);
                if (hull.Count < 3) continue;
                double cx = 0, cy = 0; foreach (var h in hull) { cx += h.Item1; cy += h.Item2; }
                var probe = new PitFloor(hull, cx / hull.Count, cy / hull.Count);
                // the pole: the point of the hull farthest from its outline (coarse search, then a finer one around it)
                double bx = probe.Cx, by = probe.Cy, bd = -probe.SignedDistance(bx, by);
                for (double step = cellM * 4; step >= cellM / 2; step /= 2)
                    for (int g = 0; g < 3; ++g)
                        for (int a = -8; a <= 8; ++a) for (int b = -8; b <= 8; ++b) {
                            double qx = bx + a * step, qy = by + b * step, d = -probe.SignedDistance(qx, qy);
                            if (d > bd) { bd = d; bx = qx; by = qy; }
                        }
                if (bd < need) continue;
                var floor = new PitFloor(hull, bx, by);
                var rim = floor; int narrowBenches = 0; double narrowFloorZ = double.NaN;
                if (narrowDown && seamBaseZ != null && double.IsFinite(seamBaseZ(probe.Cx, probe.Cy))) {
                    if (!NarrowFloor(hull, level, seamBaseZ, p, cellM, need, probe.Cx, probe.Cy, out var nf, out int nb, out double zs)) continue;
                    floor = nf; narrowBenches = nb; narrowFloorZ = zs; bd = -nf.SignedDistance(nf.Cx, nf.Cy);
                }
                int inside = 0, fit = 0;
                for (int j = 0; j < ny; ++j) for (int i = 0; i < nx; ++i) {
                    double qx = x0 + (i + 0.5) * cellM, qy = y0 + (j + 0.5) * cellM;
                    if (rim.SignedDistance(qx, qy) >= 0) continue;
                    ++inside; if (z[i + j * nx] <= level + 1.0) ++fit;
                }
                double designFloor = level;
                if (seamBaseZ != null) { double sb = seamBaseZ(floor.Cx, floor.Cy); if (double.IsFinite(sb) && sb < designFloor) designFloor = sb; }
                if (narrowBenches > 0) designFloor = Math.Min(narrowFloorZ, level);   // a seam base above the rim level never raises the floor
                var res = new PitFitResult {
                    Floor = floor, FloorZ = level, DesignFloorZ = designFloor, ContourLevel = level, MinZ = minZ, HighZ = maxZ, InscribedM = bd,
                    BenchCount = narrowBenches > 0 ? narrowBenches : Math.Max(1, (int)Math.Ceiling((maxZ - designFloor) / p.BenchHeightM)),
                    FloorFitShare = inside > 0 ? (double)fit / inside : 0, ReachesWindowEdge = edge
                };
                // the hull of a non-convex contour overshoots: take the first level whose hull fits, else the best one seen
                if (res.FloorFitShare >= minFitShare) { res.CapBenches(x0, y0, x1, y1, p, minWindowShare); return res; }
                if (best == null || res.FloorFitShare > best.FloorFitShare) best = res;
            }
            if (best != null) { best.CapBenches(x0, y0, x1, y1, p, minWindowShare); best.Note = $"no level reaches a floor fit of {minFitShare:P0}; best {best.FloorFitShare:P1}"; return best; }
            return new PitFitResult { MinZ = minZ, HighZ = maxZ, Note = "no level gives a floor that holds the machine" };
        }

        /// <summary> the floor of a narrowing design: the rim hull moved inward by the stair's run, with the seam base found over that floor (see FromTerrain); false if the floor does not hold the machine </summary>
        public static bool NarrowFloor(IReadOnlyList<(double X, double Y)> hull, double level, Func<double, double, double> seamBaseZ, PitDesignParameters p, double cellM, double need, double cx, double cy,
            out PitFloor floor, out int benches, out double seamZ)
        {
            floor = null; benches = 0; seamZ = double.NaN;
            double zs = seamBaseZ(cx, cy); PitFloor nf = null; int nb = 0;
            if (!double.IsFinite(zs)) return false;
            for (int it = 0; it < 6; ++it) {
                nb = Math.Max(1, (int)Math.Ceiling((level - zs) / p.BenchHeightM));
                double run = (nb - 1) * StairCycle(p) + p.BenchHeightM / Math.Tan(p.BatterDeg * Math.PI / 180.0);
                var inner = OffsetInward(hull, run);
                if (inner == null) return false;
                PoleOf(inner, cellM, out double ix, out double iy, out double id);
                if (id < need) return false;
                nf = new PitFloor(inner, ix, iy);
                // the seam base over the floor: its minimum at the pole, the centre and the vertices (non-finite samples are ignored)
                double zmin = double.PositiveInfinity;
                void Sample(double sx, double sy) { double v = seamBaseZ(sx, sy); if (double.IsFinite(v)) zmin = Math.Min(zmin, v); }
                Sample(ix, iy); Sample(nf.Cx, nf.Cy); foreach (var v in nf.Vertices) Sample(v.X, v.Y);
                if (double.IsInfinity(zmin)) break;                         // no finite sample: keep the centre value
                int need2 = Math.Max(1, (int)Math.Ceiling((level - zmin) / p.BenchHeightM));
                // a deeper seam over the floor needs more benches (and a smaller floor): go on; a shallower one keeps nb, whose crest then lies at or above the rim,
                // which costs nothing (the design is min(terrain, stair))
                if (need2 <= nb) { zs = Math.Min(zs, zmin); break; }
                zs = zmin;
            }
            if (nf == null) return false;
            floor = nf; benches = nb; seamZ = zs; return true;
        }

        static double StairCycle(PitDesignParameters p) => p.BenchHeightM / Math.Tan(p.BatterDeg * Math.PI / 180.0) + (p.BermWidthM > 0 ? p.BermWidthM : PitDesign.WorkingBerm(p, out _, out _));

        /// <summary> the point of the polygon farthest from its outline (coarse search, then finer ones around it) </summary>
        static void PoleOf(IReadOnlyList<(double X, double Y)> poly, double cellM, out double bx, out double by, out double bd)
        {
            double cx = 0, cy = 0; foreach (var h in poly) { cx += h.X; cy += h.Y; }
            var probe = new PitFloor(poly, cx / poly.Count, cy / poly.Count);
            double px = probe.Cx, py = probe.Cy, pd = -probe.SignedDistance(px, py);
            for (double step = cellM * 4; step >= cellM / 2; step /= 2)
                for (int g = 0; g < 3; ++g)
                    for (int a = -8; a <= 8; ++a) for (int b = -8; b <= 8; ++b) {
                        double qx = px + a * step, qy = py + b * step, d = -probe.SignedDistance(qx, qy);
                        if (d > pd) { pd = d; px = qx; py = qy; }
                    }
            bx = px; by = py; bd = pd;
        }

        /// <summary> convex CCW polygon moved inward by d (every edge shifted, polygon clipped by the shifted half-planes); null if nothing is left </summary>
        public static List<(double X, double Y)> OffsetInward(IReadOnlyList<(double X, double Y)> poly, double d)
        {
            var cur = poly.ToList();
            int n = poly.Count;
            for (int i = 0; i < n && cur.Count >= 3; ++i) {
                var a = poly[i]; var b = poly[(i + 1) % n];
                double ex = b.X - a.X, ey = b.Y - a.Y, len = Math.Sqrt(ex * ex + ey * ey);
                if (len < 1e-12) continue;
                double nx = -ey / len, ny = ex / len;                 // left normal: inward for a CCW polygon
                double S(double x, double y) => (x - a.X) * nx + (y - a.Y) * ny - d;   // >= 0 inside the shifted half-plane
                var next = new List<(double X, double Y)>();
                for (int k = 0; k < cur.Count; ++k) {
                    var p0 = cur[k]; var p1 = cur[(k + 1) % cur.Count];
                    double s0 = S(p0.X, p0.Y), s1 = S(p1.X, p1.Y);
                    if (s0 >= 0) next.Add(p0);
                    if ((s0 >= 0) != (s1 >= 0)) { double t = s0 / (s0 - s1); next.Add((p0.X + t * (p1.X - p0.X), p0.Y + t * (p1.Y - p0.Y))); }
                }
                cur = next;
            }
            if (cur.Count < 3) return null;
            double area2 = 0; for (int i = 0; i < cur.Count; ++i) { var u = cur[i]; var v = cur[(i + 1) % cur.Count]; area2 += u.X * v.Y - v.X * u.Y; }
            return area2 > 1e-6 ? cur : null;
        }

        /// <summary> convex hull (counter-clockwise) of a point set </summary>
        public static List<(double X, double Y)> HullOf(IEnumerable<(double X, double Y)> pts) => ConvexHull(pts.ToList()).Select(q => (q.Item1, q.Item2)).ToList();

        static List<(double, double)> ConvexHull(List<(double X, double Y)> pts)
        {
            var s = pts.Distinct().OrderBy(q => q.X).ThenBy(q => q.Y).ToList();
            if (s.Count < 3) return s;
            double Cross((double X, double Y) o, (double X, double Y) a, (double X, double Y) b) => (a.X - o.X) * (b.Y - o.Y) - (a.Y - o.Y) * (b.X - o.X);
            var h = new List<(double X, double Y)>();
            foreach (var q in s) { while (h.Count >= 2 && Cross(h[h.Count - 2], h[h.Count - 1], q) <= 0) h.RemoveAt(h.Count - 1); h.Add(q); }
            int lower = h.Count + 1;
            for (int i = s.Count - 2; i >= 0; --i) { var q = s[i]; while (h.Count >= lower && Cross(h[h.Count - 2], h[h.Count - 1], q) <= 0) h.RemoveAt(h.Count - 1); h.Add(q); }
            h.RemoveAt(h.Count - 1);
            return h.Select(q => (q.X, q.Y)).ToList();
        }
    }
}
