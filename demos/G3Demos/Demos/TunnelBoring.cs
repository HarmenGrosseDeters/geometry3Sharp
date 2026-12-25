using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Linq;
using g3;
using gs;

namespace G3Demos.Demos
{
    /// <summary>
    /// A convex cutter profile of the tunnel boring machine: a counter-clockwise polygon in the section plane (u, v). Only + - * / and correctly rounded
    /// square roots are used, so the bits are the same natively and in the browser.
    /// </summary>
    public sealed class TunnelProfile
    {
        public readonly Vector2d[] Points;
        public TunnelProfile(IEnumerable<Vector2d> points) { Points = points.ToArray(); }

        /// <summary> a regular n-gon of radius r from the exact rational circle (<see cref="Shapes.Circle"/>) </summary>
        public static TunnelProfile Regular(int n, double radius)
        {
            var p = new Vector2d[n];
            for (int i = 0; i < n; ++i) { Vector2d c = Shapes.Circle((double)i / n); p[i] = new Vector2d(radius * c.x, radius * c.y); }
            return new TunnelProfile(p);
        }

        public double MaxRadius { get { double m = 0; foreach (Vector2d p in Points) m = Math.Max(m, Math.Sqrt(p.x * p.x + p.y * p.y)); return m; } }

        /// <summary> the polygon area (shoelace) </summary>
        public double Area { get { double a = 0; for (int i = 0; i < Points.Length; ++i) { Vector2d p = Points[i], q = Points[(i + 1) % Points.Length]; a += p.x * q.y - q.x * p.y; } return a / 2; } }

        /// <summary> true when every edge of this polygon points the same way as the matching edge of <paramref name="outer"/> (an offset beyond the inradius flips them) </summary>
        public bool KeepsOrientationOf(TunnelProfile outer)
        {
            int n = Points.Length;
            for (int i = 0; i < n; ++i) {
                Vector2d a = Points[(i + 1) % n] - Points[i], b = outer.Points[(i + 1) % n] - outer.Points[i];
                if (a.x * b.x + a.y * b.y <= 0) return false;
            }
            return Area > 0;
        }

        /// <summary> The mitered inward offset by <paramref name="t"/>: every edge moves by t along its inward normal and the corners follow the miter (each vertex moves by t / (1 + n1.n2) * (n1 + n2)). For a convex polygon this is exactly the polygon offset; it must stay non-degenerate (t below the inradius) </summary>
        public TunnelProfile OffsetInward(double t)
        {
            int n = Points.Length;
            var normals = new Vector2d[n];                      // inward normal of edge i (from point i to i+1), counter-clockwise polygon: left of the edge
            for (int i = 0; i < n; ++i) {
                Vector2d e = Points[(i + 1) % n] - Points[i];
                double len = Math.Sqrt(e.x * e.x + e.y * e.y);
                normals[i] = new Vector2d(-e.y / len, e.x / len);
            }
            var o = new Vector2d[n];
            for (int i = 0; i < n; ++i) {
                Vector2d n1 = normals[(i + n - 1) % n], n2 = normals[i];
                double k = t / (1 + (n1.x * n2.x + n1.y * n2.y));
                o[i] = new Vector2d(Points[i].x + k * (n1.x + n2.x), Points[i].y + k * (n1.y + n2.y));
            }
            return new TunnelProfile(o);
        }
    }

    /// <summary> splines and rotation-minimizing frames for the boring machine; no trigonometry </summary>
    public static class TunnelSpline
    {
        /// <summary> uniform Catmull-Rom spline through the control points (end points repeated), <paramref name="sub"/> samples per span; sub should be a power of two so that t is exact </summary>
        public static List<Vector3d> Sample(IList<Vector3d> ctrl, int sub)
        {
            var res = new List<Vector3d>();
            int n = ctrl.Count;
            for (int s = 0; s + 1 < n; ++s) {
                Vector3d p0 = ctrl[Math.Max(0, s - 1)], p1 = ctrl[s], p2 = ctrl[s + 1], p3 = ctrl[Math.Min(n - 1, s + 2)];
                for (int j = 0; j < sub; ++j) {
                    double t = (double)j / sub, t2 = t * t, t3 = t2 * t;
                    Vector3d a = 2 * p1;
                    Vector3d b = p2 - p0;
                    Vector3d c = 2 * p0 - 5 * p1 + 4 * p2 - p3;
                    Vector3d d = -1 * p0 + 3 * p1 - 3 * p2 + p3;
                    res.Add(0.5 * (a + b * t + c * t2 + d * t3));
                }
            }
            res.Add(ctrl[n - 1]);
            return res;
        }

        public static double Len(Vector3d v) => Math.Sqrt(v.x * v.x + v.y * v.y + v.z * v.z);
        public static Vector3d Unit(Vector3d v) { double l = Len(v); return new Vector3d(v.x / l, v.y / l, v.z / l); }
        public static double Dot(Vector3d a, Vector3d b) => a.x * b.x + a.y * b.y + a.z * b.z;
        public static Vector3d Cross(Vector3d a, Vector3d b) => new Vector3d(a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x);

        /// <summary> points at the arc lengths 0, step, 2 step, ... along the polyline (the last partial piece is dropped) </summary>
        public static List<Vector3d> Resample(IList<Vector3d> poly, double step)
        {
            var res = new List<Vector3d> { poly[0] };
            double need = step;                                 // arc length still to walk to the next sample
            Vector3d cur = poly[0];
            for (int i = 1; i < poly.Count; ++i) {
                Vector3d target = poly[i];
                double seg = Len(target - cur);
                while (seg >= need && seg > 0) {
                    cur = cur + (target - cur) * (need / seg);
                    res.Add(cur);
                    seg = Len(target - cur);
                    need = step;
                }
                need -= seg;
                cur = target;
            }
            return res;
        }
    }

    /// <summary> the section frames of a path: the point, the unit tangent and a rotation-minimizing pair (u, w) in the section plane </summary>
    public sealed class TunnelFrames
    {
        public readonly Vector3d[] P, T, U, W;
        public readonly double MaxBendOffsetRatio;              // max over segments of (miter shifts at the profile radius) / segment length; below 1 the neighbouring section planes do not cross inside the profile

        public TunnelFrames(IList<Vector3d> path, double maxRadius)
        {
            int n = path.Count;
            P = path.ToArray(); T = new Vector3d[n]; U = new Vector3d[n]; W = new Vector3d[n];
            var seg = new Vector3d[n - 1];
            var segUnit = new Vector3d[n - 1];
            for (int i = 0; i + 1 < n; ++i) { seg[i] = P[i + 1] - P[i]; segUnit[i] = TunnelSpline.Unit(seg[i]); }
            T[0] = segUnit[0]; T[n - 1] = segUnit[n - 2];
            var tilt = new double[n];                           // tan(half the turn angle) at each section
            for (int i = 1; i + 1 < n; ++i) {
                Vector3d sum = segUnit[i - 1] + segUnit[i];
                T[i] = TunnelSpline.Unit(sum);
                tilt[i] = TunnelSpline.Len(segUnit[i] - segUnit[i - 1]) / TunnelSpline.Len(sum);
            }
            double worst = 0;
            for (int i = 0; i + 1 < n; ++i) worst = Math.Max(worst, maxRadius * (tilt[i] + tilt[i + 1]) / TunnelSpline.Len(seg[i]));
            MaxBendOffsetRatio = worst;
            // initial frame: the world z axis projected into the section plane (x axis if the path starts vertical)
            Vector3d up = Math.Abs(T[0].z) > 0.9 ? new Vector3d(1, 0, 0) : new Vector3d(0, 0, 1);
            Vector3d u0 = TunnelSpline.Unit(up - TunnelSpline.Dot(up, T[0]) * T[0]);
            U[0] = u0; W[0] = TunnelSpline.Cross(T[0], u0);
            for (int i = 0; i + 1 < n; ++i) {
                // double reflection (Wang et al. 2008): rotation-minimizing frame
                Vector3d v1 = seg[i]; double c1 = TunnelSpline.Dot(v1, v1);
                Vector3d rL = U[i] - (2 / c1) * TunnelSpline.Dot(v1, U[i]) * v1;
                Vector3d tL = T[i] - (2 / c1) * TunnelSpline.Dot(v1, T[i]) * v1;
                Vector3d v2 = T[i + 1] - tL; double c2 = TunnelSpline.Dot(v2, v2);
                Vector3d r1 = c2 > 0 ? rL - (2 / c2) * TunnelSpline.Dot(v2, rL) * v2 : rL;
                U[i + 1] = r1; W[i + 1] = TunnelSpline.Cross(T[i + 1], r1);
            }
        }

        public int Count => P.Length;

        public Vector3d Place(int section, Vector2d q) => P[section] + U[section] * q.x + W[section] * q.y;
    }

    public sealed class RingOutcome
    {
        public int Ring;
        public bool Ok;
        public string Status = "";
        public long Ms;
        public int Touched;
        public double Removed;                                  // volume change of the touched chunks (exact Booleans, floating point sums)
        public double CutterVolume, LiningVolume;
        public double Rock, Ore, Water;                         // the split of Removed when the world has a geology
        public List<int> GeoChanged = new List<int>();
        public bool ChunksSound = true;
    }

    /// <summary>
    /// The tunnel boring machine (docs/internal/design/TUNNEL_DIGGER_GAME.md section 4e): a cutter profile swept along a Catmull-Rom spline. The path is resampled
    /// at <c>RingLength / SubSegments</c> arc length; a ring is <c>SubSegments</c> segments, so there is a ring every <c>RingLength</c> (1 unit = 1 m). Each advance digs
    /// one ring's swept solid (one exact Boolean per touched chunk) and builds the segment lining of that ring as the shell between the cutter profile and its
    /// inward offset (the lining stays flush with the wall). Adjacent rings share their section vertices bit for bit, so the cutter of ring k+1 starts exactly
    /// on the face the cutter of ring k ended with.
    /// </summary>
    public sealed class TunnelBore
    {
        public readonly GameWorld Game;
        public readonly TunnelProfile Cut, Inner;
        public readonly TunnelFrames Frames;
        public readonly int SubSegments;
        public readonly double RingLength;
        public int Rings { get; }
        public int Advanced;
        public int Failed;
        public double Removed, LiningVolume;
        public readonly List<DMesh3> Linings = new List<DMesh3>();
        /// <summary> the solid dug by a ring (a test can replace it, eg by a mesh the Boolean refuses, to exercise the failure path) </summary>
        public Func<int, DMesh3> CutterSource;
        public string Reason { get; private set; } = "";

        public bool Valid => Reason.Length == 0;

        public TunnelBore(GameWorld game, IList<Vector3d> control, TunnelProfile cut, double liningThickness, double ringLength = 1.0, int subSegments = 2)
        {
            Game = game; Cut = cut; RingLength = ringLength; SubSegments = subSegments;
            Inner = cut.OffsetInward(liningThickness);
            List<Vector3d> fine = TunnelSpline.Sample(control, 16);
            List<Vector3d> path = TunnelSpline.Resample(fine, ringLength / subSegments);
            Rings = (path.Count - 1) / subSegments;
            if (Rings < 1) { Reason = "the path is shorter than one ring"; Frames = null; return; }
            path = path.GetRange(0, Rings * subSegments + 1);
            Frames = new TunnelFrames(path, cut.MaxRadius);
            if (Frames.MaxBendOffsetRatio >= 0.9) Reason = "the bend is too tight for the cutter profile";
            else if (!Inner.KeepsOrientationOf(cut)) Reason = "the lining is thicker than the profile";
        }

        /// <summary> the swept solid of ring k: a closed tube over the sections k*Sub .. (k+1)*Sub with a fan cap at each end </summary>
        public DMesh3 CutterOfRing(int k) => Loft(k, null);

        /// <summary> the lining of ring k: the shell between the profile and its inward offset, closed by two annular end faces </summary>
        public DMesh3 LiningOfRing(int k) => Loft(k, Inner);

        DMesh3 Loft(int ring, TunnelProfile hole)
        {
            int s0 = ring * SubSegments, s1 = s0 + SubSegments, n = Cut.Points.Length, m = s1 - s0 + 1;
            var mesh = new DMesh3();
            int[,] outer = new int[m, n];
            int[,] inner = hole == null ? null : new int[m, n];
            for (int s = 0; s < m; ++s)
                for (int i = 0; i < n; ++i) {
                    outer[s, i] = mesh.AppendVertex(Frames.Place(s0 + s, Cut.Points[i]));
                    if (hole != null) inner[s, i] = mesh.AppendVertex(Frames.Place(s0 + s, hole.Points[i]));
                }
            for (int s = 0; s + 1 < m; ++s)
                for (int i = 0; i < n; ++i) {
                    int j = (i + 1) % n;
                    mesh.AppendTriangle(outer[s, i], outer[s, j], outer[s + 1, j]);
                    mesh.AppendTriangle(outer[s, i], outer[s + 1, j], outer[s + 1, i]);
                    if (hole != null) {
                        mesh.AppendTriangle(inner[s, i], inner[s + 1, j], inner[s, j]);
                        mesh.AppendTriangle(inner[s, i], inner[s + 1, i], inner[s + 1, j]);
                    }
                }
            for (int end = 0; end < 2; ++end) {
                int s = end == 0 ? 0 : m - 1;
                if (hole == null) {
                    int c = mesh.AppendVertex(Frames.P[s0 + s]);
                    for (int i = 0; i < n; ++i) {
                        int j = (i + 1) % n;
                        if (end == 0) mesh.AppendTriangle(c, outer[s, j], outer[s, i]); else mesh.AppendTriangle(c, outer[s, i], outer[s, j]);
                    }
                } else {
                    for (int i = 0; i < n; ++i) {
                        int j = (i + 1) % n;
                        if (end == 0) { mesh.AppendTriangle(outer[s, i], inner[s, j], outer[s, j]); mesh.AppendTriangle(outer[s, i], inner[s, i], inner[s, j]); }
                        else { mesh.AppendTriangle(outer[s, i], outer[s, j], inner[s, j]); mesh.AppendTriangle(outer[s, i], inner[s, j], inner[s, i]); }
                    }
                }
            }
            if (Shapes.Volume(mesh) < 0) mesh.ReverseOrientation();
            return mesh;
        }

        /// <summary> digs the next ring and builds its lining; a failed chunk Boolean is an error (the ring is counted as failed and no lining is built) </summary>
        public RingOutcome Advance()
        {
            var o = new RingOutcome { Ring = Advanced };
            if (!Valid) { o.Status = Reason; return o; }
            if (Advanced >= Rings) { o.Status = "the path is finished"; return o; }
            DMesh3 cutter = (CutterSource ?? CutterOfRing)(Advanced);
            o.CutterVolume = Shapes.Volume(cutter);
            var sw = Stopwatch.StartNew();
            DigOutcome d = Game.DigCutter(cutter);
            o.Ms = sw.ElapsedMilliseconds;
            o.Touched = d.Touched.Count; o.Ok = d.Ok; o.ChunksSound = d.ChunksSound; o.Status = d.Status;
            o.Removed = d.Removed; o.Rock = d.Rock; o.Ore = d.Ore; o.Water = d.Water; o.GeoChanged = d.GeoChanged;
            if (d.Ok) {
                DMesh3 lining = LiningOfRing(Advanced);
                o.LiningVolume = Shapes.Volume(lining);
                Linings.Add(lining);
                Removed += o.Removed; LiningVolume += o.LiningVolume;
                ++Advanced;
            } else ++Failed;
            return o;
        }

        /// <summary> draw buffers of a lining ring; rings alternate in colour so that the ring every metre is visible </summary>
        public RenderMesh RenderLining(int ring)
        {
            DMesh3 m = Linings[ring];
            var pos = new List<float>(); var col = new List<float>(); var ind = new List<int>();
            bool odd = (ring & 1) == 1;
            float r = odd ? 0.62f : 0.78f, g = odd ? 0.64f : 0.80f, b = odd ? 0.68f : 0.84f;
            var map = new Dictionary<int, int>();
            foreach (int tid in m.TriangleIndices()) {
                Index3i t = m.GetTriangle(tid);
                foreach (int vid in new[] { t.a, t.b, t.c }) {
                    if (!map.TryGetValue(vid, out int k)) {
                        Vector3d v = m.GetVertex(vid);
                        k = map.Count; map[vid] = k;
                        pos.Add((float)v.x); pos.Add((float)v.y); pos.Add((float)v.z);
                        col.Add(r); col.Add(g); col.Add(b);
                    }
                    ind.Add(k);
                }
            }
            return new RenderMesh { positions = pos.ToArray(), indices = ind.ToArray(), colors = col.ToArray() };
        }
    }

    /// <summary> a scripted boring run on a fresh world, for the browser check and the native host (Probe case "tbm") </summary>
    public static class TunnelBoreScript
    {
        public sealed class Params { public int Rings = 8; public double Chunk = 4; public double Radius = 0.75; public int Sides = 12; public double Lining = 0.125; }

        public static Vector3d[] DefaultPath => new[] {
            new Vector3d(-0.5, 8, 4.5), new Vector3d(2, 8, 4.5), new Vector3d(6, 10, 4), new Vector3d(10, 10, 3.5), new Vector3d(14, 7, 4), new Vector3d(17, 7, 4.5) };

        public static string Run(string json) => CultureScope.Invariant(() => RunCore(json));

        static string RunCore(string json)
        {
            var p = System.Text.Json.JsonSerializer.Deserialize<Params>(json, new System.Text.Json.JsonSerializerOptions { IncludeFields = true, PropertyNameCaseInsensitive = true }) ?? new Params();
            if (p.Rings < 1 || p.Sides < 3 || !(p.Chunk > 0) || !(p.Radius > 0) || p.Lining < 0) return "tbm invalid parameters: Rings >= 1, Sides >= 3, Chunk > 0, Radius > 0, Lining >= 0";
            var g = new GameWorld(16, 16, 8, p.Chunk);
            var bore = new TunnelBore(g, DefaultPath, TunnelProfile.Regular(p.Sides, p.Radius), p.Lining);
            if (!bore.Valid) return "tbm invalid: " + bore.Reason;
            int unsound = 0;
            var ms = new List<long>();
            for (int i = 0; i < p.Rings && bore.Advanced < bore.Rings; ++i) {
                RingOutcome o = bore.Advance();
                ms.Add(o.Ms);
                if (!o.Ok || !o.ChunksSound) ++unsound;
            }
            var sorted = ms.OrderBy(v => v).ToList();
            return $"tbm rings={bore.Advanced}/{bore.Rings} failed={bore.Failed} unsound={unsound} median={sorted[sorted.Count / 2]} max={sorted[sorted.Count - 1]} removed={bore.Removed:G12} lining={bore.LiningVolume:G12} tris={g.World.TriangleCount} chain={g.Chain:x16} out={g.WorldHash()} liningHash={Shapes.Hash(bore.Linings.ToArray())}";
        }
    }
}
