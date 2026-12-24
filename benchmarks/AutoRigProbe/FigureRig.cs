using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;

/// <summary>
/// Spike (issue #3714): joints of a humanoid from its surface alone. x right, y forward, z up, standing, arms away from the body.
/// The five ends are maxima of the surface distance from the trunk. Arms are walked by the level curves of the distance from the hand and
/// end where the ball around their axis changes; legs are followed in horizontal sections up to the crotch or into a skirt.
/// Lengths the shape does not show come from human body shares (Drillis and Contini 1966, as fractions of the height).
/// </summary>
public sealed class FigureRig
{
    // adjusted on the development figures, whose arms and hands differ from the body shares
    const double HandShare = 0.32, ElbowAt = 0.47, HipOfShoulder = 0.68;
    const double UpperArm = 0.186, Forearm = 0.146, AnkleUp = 0.055, NeckAbove = 0.04, TrunkShare = 0.65, KneeUp = 0.285, HipUp = 0.530, ShoulderUp = 0.818;
    public readonly Dictionary<string, Vector3d> Joints = new Dictionary<string, Vector3d>();
    public readonly List<string> Notes = new List<string>();

    public static Dictionary<string, Vector3d> Baseline(AxisAlignedBox3d box)
    {
        double h = box.Depth, z0 = box.Min.z;
        Vector3d c = box.Center;
        var d = new Dictionary<string, Vector3d>();
        foreach (var (side, s) in new[] { ("Left", -1), ("Right", 1) }) {
            d[side + "Shoulder"] = new Vector3d(c.x + s * 0.129 * h, c.y, z0 + ShoulderUp * h);
            d[side + "Elbow"] = new Vector3d(c.x + s * 0.17 * h, c.y, z0 + (ShoulderUp - UpperArm) * h);
            d[side + "Wrist"] = new Vector3d(c.x + s * 0.20 * h, c.y, z0 + (ShoulderUp - UpperArm - Forearm) * h);
            d[side + "Hip"] = new Vector3d(c.x + s * 0.052 * h, c.y, z0 + HipUp * h);
            d[side + "Knee"] = new Vector3d(c.x + s * 0.06 * h, c.y, z0 + KneeUp * h);
            d[side + "Ankle"] = new Vector3d(c.x + s * 0.07 * h, c.y, z0 + 0.039 * h);
        }
        d["NeckBase"] = new Vector3d(c.x, c.y, z0 + 0.85 * h);
        return d;
    }

    struct Ring { public double S, Length, Near; public Vector3d Centre; }

    public bool Compute(DMesh3 mesh)
    {
        Joints.Clear(); Notes.Clear();
        var box = mesh.CachedBounds;
        double h = box.Depth, z0 = box.Min.z, cx = box.Center.x;

        var trunk = new Vector3d(cx, box.Center.y, z0 + 0.55 * h);
        int seed = mesh.VertexIndices().OrderBy(v => (mesh.GetVertex(v) - trunk).LengthSquared).First();
        var geo = new MeshGeodesicDistance(mesh);
        if (!geo.Compute(new[] { seed })) return false;
        var ends = Peaks(mesh, geo.Distance, 0.05 * h);
        Notes.Add("ends " + ends.Count);

        var tips = new Dictionary<string, int>();
        var armRings = new Dictionary<string, List<Ring>>();
        foreach (var (side, s) in new[] { ("Left", -1), ("Right", 1) }) {
            var feet = ends.Where(v => { var p = mesh.GetVertex(v); return p.z < z0 + 0.2 * h && s * (p.x - cx) > 0; }).ToList();
            var hands = ends.Where(v => { var p = mesh.GetVertex(v); return p.z > z0 + 0.2 * h && s * (p.x - cx) > 0.08 * h; }).ToList();
            if (feet.Count == 0) { Notes.Add(side + " foot end not found"); return false; }
            if (hands.Count == 0) { Notes.Add(side + " hand end not found"); return false; }
            tips[side + "Foot"] = feet.OrderByDescending(v => geo.Distance[v]).First();
            tips[side + "Hand"] = hands.OrderByDescending(v => s * mesh.GetVertex(v).x).First();
        }

        var tree = new DMeshAABBTree3(mesh, true);
        foreach (var (side, s) in new[] { ("Left", -1), ("Right", 1) }) {
            var arm = Walk(mesh, geo, tips[side + "Hand"], h, cx);
            if (arm.Count < 8) { Notes.Add(side + " arm too short"); return false; }
            armRings[side] = arm;
            Joints[side + "Shoulder"] = Shoulder(mesh, tree, arm, h, cx, s);
            var tip = mesh.GetVertex(tips[side + "Hand"]);
            // the wrist is a clear waist behind the hand, if the shape shows one; otherwise a share of the arm
            double reach = tip.Distance(Joints[side + "Shoulder"]);
            double From(Ring r) => r.Centre.Distance(tip) / reach;
            Ring at = arm.OrderBy(r => Math.Abs(From(r) - HandShare)).First();
            var waists = Enumerable.Range(2, Math.Max(0, arm.Count - 4)).Where(i => From(arm[i]) > 0.18 && From(arm[i]) < 0.5
                && arm[i].Length <= arm[i - 1].Length && arm[i].Length <= arm[i + 1].Length
                && arm[i].Length < 0.7 * arm.Take(i).Max(r => r.Length)).ToList();
            if (waists.Count > 0) at = arm[waists[0]];
            Joints[side + "Wrist"] = at.Centre;
        }
        // an arm that touches the body joins it early and low: then the other side, mirrored, is the better one
        var l = Joints["LeftShoulder"]; var rr = Joints["RightShoulder"];
        if (Math.Abs(l.z - rr.z) > 0.05 * h) {
            string low = l.z < rr.z ? "Left" : "Right", high = low == "Left" ? "Right" : "Left";
            foreach (var joint in new[] { "Shoulder", "Wrist" }) Joints[low + joint] = Mirror(Joints[high + joint], cx);
            armRings[low] = armRings[high].Select(r => { r.Centre = Mirror(r.Centre, cx); return r; }).ToList();
            Notes.Add(low + " arm mirrored");
        }
        foreach (var side in new[] { "Left", "Right" })
            Joints[side + "Elbow"] = OnCentreLine(Joints[side + "Shoulder"], Joints[side + "Wrist"], ElbowAt, armRings[side]);
        double shoulderZ = (Joints["LeftShoulder"].z + Joints["RightShoulder"].z) / 2;

        if (!Legs(mesh, h, z0, cx, shoulderZ)) return false;

        // both sides together: what was read alike on both is averaged
        foreach (var joint in new[] { "Shoulder", "Elbow", "Wrist", "Hip", "Knee", "Ankle" }) {
            Vector3d a = Joints["Left" + joint], b = Mirror(Joints["Right" + joint], cx);
            if (a.Distance(b) > 0.03 * h) continue;
            Joints["Left" + joint] = (a + b) / 2;
            Joints["Right" + joint] = Mirror((a + b) / 2, cx);
        }
        Joints["NeckBase"] = (Joints["LeftShoulder"] + Joints["RightShoulder"]) / 2 + new Vector3d(0, 0, NeckAbove * h);
        return true;
    }

    static Vector3d Mirror(Vector3d p, double cx) => new Vector3d(2 * cx - p.x, p.y, p.z);

    /// <summary>
    /// The axis of the upper arm runs on into the body. The shoulder is where the ball around the axis stops having the arm's radius:
    /// it shrinks under the top of the shoulder (hanging arm) or grows into the trunk. An arm held out sideways ends at the latest at
    /// a fixed share of the trunk's half width, because there the trunk may be no thicker than the arm.
    /// </summary>
    Vector3d Shoulder(DMesh3 mesh, DMeshAABBTree3 tree, List<Ring> arm, double h, double cx, int s)
    {
        double end = arm[arm.Count - 1].S;
        Vector3d Mean(double from, double to) {
            var some = arm.Where(r => r.S >= from * end && r.S <= to * end).ToList();
            if (some.Count == 0) some.Add(arm.OrderBy(r => Math.Abs(r.S - (from + to) / 2 * end)).First());
            return some.Aggregate(Vector3d.Zero, (sum, r) => sum + r.Centre) / some.Count;
        }
        Vector3d a = Mean(0.5, 0.6), b = Mean(0.78, 0.88), way = (b - a).Normalized;
        double Ball(Vector3d q) {
            double r = q.Distance(MeshQueries.TriangleDistance(mesh, tree.FindNearestTriangle(q), q).TriangleClosest);
            return tree.IsInside(q) ? r : -r;
        }
        double known = (a - b).Length, step = 0.005 * h;
        var radii = new List<double>();
        for (double t = Math.Max(0, known - 0.06 * h); t <= known; t += step) radii.Add(Ball(a + way * t));
        radii.Sort();
        double own = radii[radii.Count / 2], deepest = double.NegativeInfinity;
        bool sideways = Math.Abs(way.x) > Math.Abs(way.z);
        if (sideways) {
            double under = b.z - 1.3 * arm.Where(r => r.S > 0.5 * end && r.S < 0.88 * end).Average(r => r.Length) / (2 * Math.PI);
            var trunk = Sections.At(mesh, under).Where(c => c.Area > 0 && c.MinX < cx && c.MaxX > cx).ToList();
            if (trunk.Count > 0) deepest = TrunkShare * trunk.Max(c => s > 0 ? c.MaxX - cx : cx - c.MinX);
        }
        var p = b;
        for (double t = known; t < known + 0.35 * h; t += step) {
            var q = a + way * t;
            double r = Ball(q);
            if (r < 0.85 * own || (sideways && r > 1.3 * own) || s * (q.x - cx) < deepest) break;
            p = q;
        }
        return p;
    }

    /// <summary>
    /// The legs in horizontal sections. A leg whose section swells at once has entered a coat or skirt, and so have two legs that join in
    /// a section far larger than both; otherwise the section where they join is the crotch.
    /// </summary>
    bool Legs(DMesh3 mesh, double h, double z0, double cx, double shoulderZ)
    {
        var tracks = new[] { new List<(double Z, Sections.Loop L)>(), new List<(double Z, Sections.Loop L)>() };
        bool covered = false;
        int lobes = 0;
        double join = double.NaN, shell = double.PositiveInfinity;
        for (double q = 0.06; q < 0.6 && double.IsNaN(join) && !covered; q += 0.01) {
            var loops = Sections.At(mesh, z0 + q * h, cx).Where(c => c.Area > 5e-4 * h * h).ToList();
            var now = new Sections.Loop[2];
            for (int k = 0; k < 2; k++) {
                int s = k == 0 ? -1 : 1;
                if (tracks[k].Count == 0) {
                    var feet = loops.Where(c => s * (c.Centre.x - cx) > 0).OrderByDescending(c => c.Area).ToList();
                    if (feet.Count == 0) { Notes.Add("no separate legs"); return false; }
                    now[k] = feet[0];
                } else {
                    var last = tracks[k][tracks[k].Count - 1].L;
                    var over = loops.Where(c => c.MinX < last.Centre.x && c.MaxX > last.Centre.x && c.MinY < last.Centre.y && c.MaxY > last.Centre.y).ToList();
                    // out of a big shoe the leg starts anywhere above it
                    if (over.Count == 0 && q < 0.2) over = loops.Where(c => s * (c.Centre.x - cx) > 0).OrderBy(c => c.Centre.Distance(last.Centre)).Take(1).ToList();
                    if (over.Count == 0) { covered = true; break; }
                    now[k] = over.OrderBy(c => Math.Abs(Math.Log(c.Area / last.Area))).First();
                }
            }
            if (covered) break;
            bool one = now[0].MaxX > cx + 0.02 * h && now[1].MinX < cx - 0.02 * h && Math.Abs(now[0].Area - now[1].Area) < 1e-9 * h * h;
            // one leg alone runs into something that reaches around both: a skirt
            if (!one && tracks[0].Count > 0 && (now[0].MaxX > now[1].Centre.x || now[1].MinX < now[0].Centre.x)) { covered = true; break; }
            if (one) {
                // legs that only touch are still two lobes with a neck between them: go on until the middle is filled
                if (now[0].Middle < 0.6 * (now[0].MaxY - now[0].MinY) && tracks[0].Count > 0) { lobes++; if (lobes < 25) continue; }
                double before = tracks.Sum(t => t.Skip(t.Count - 4).Select(c => c.L.Area).DefaultIfEmpty(0).Max());
                if (before == 0) { Notes.Add("no separate legs"); return false; }
                // legs that end in the shell of a skirt around them are not a crotch either
                if (now[0].Area > 1.7 * before || now[0].MaxX - now[0].MinX > 0.9 * shell) covered = true; else join = z0 + q * h;
                break;
            }
            for (int k = 0; k < 2; k++) tracks[k].Add((z0 + q * h, now[k]));
            shell = loops.Where(c => c.MinX < now[0].MinX - 0.01 * h && c.MaxX > now[1].MaxX + 0.01 * h).Select(c => c.MaxX - c.MinX).DefaultIfEmpty(double.PositiveInfinity).Min();
        }
        // a boot top swells and shrinks again; a coat swells and stays
        int enters = int.MaxValue;
        foreach (var t in tracks)
            for (int i = 2; i < t.Count; i++) {
                double legArea = t[i - 2].L.Area;
                if (t[i - 2].Z < z0 + 0.12 * h) continue; // a foot or an ankle, from which every leg widens
                if (t[i].L.Area > 1.5 * legArea && t.Skip(i).Min(c => c.L.Area) > 1.4 * legArea && i < t.Count - 4) { enters = Math.Min(enters, i - 2); break; }
            }
        if (enters < int.MaxValue) {
            covered = true; join = double.NaN;
            foreach (var t in tracks) if (t.Count > enters + 1) t.RemoveRange(enters + 1, t.Count - enters - 1);
        }
        if (covered || double.IsNaN(join)) {
            Notes.Add($"legs covered above {(tracks[0][tracks[0].Count - 1].Z - z0) / h:0.00}");
        } else Notes.Add($"crotch {(join - z0) / h:0.00}");
        for (int k = 0; k < 2; k++) {
            string side = k == 0 ? "Left" : "Right";
            var t = tracks[k];
            var top = t[t.Count - 1].L;
            // the hip joint lies 0.4 leg widths above the crotch
            double hipZ = double.IsNaN(join) ? z0 + (shoulderZ - z0) * HipOfShoulder : join + 0.4 * (top.MaxX - top.MinX);
            var hip = double.IsNaN(join) ? new Vector3d(cx + 0.75 * (top.Centre.x - cx), top.Centre.y, hipZ) : new Vector3d(top.Centre.x, top.Centre.y, hipZ);
            var thin = t.Where(c => c.Z < z0 + 0.2 * h).OrderBy(c => c.L.Area).First().L;
            var ankle = new Vector3d(thin.Centre.x, thin.Centre.y, z0 + AnkleUp * h);
            var knee = (hip + ankle) * 0.5;
            if (knee.z <= t[t.Count - 1].Z) { var c = t.OrderBy(x => Math.Abs(x.Z - knee.z)).First().L.Centre; knee = new Vector3d(c.x, c.y, knee.z); }
            Joints[side + "Hip"] = hip; Joints[side + "Knee"] = knee; Joints[side + "Ankle"] = ankle;
        }
        return true;
    }

    /// <summary>The point at a share of the way from one joint to the next, moved across onto the limb's centre line (limbs rest bent).</summary>
    static Vector3d OnCentreLine(Vector3d from, Vector3d to, double share, List<Ring> rings)
    {
        Vector3d p = from + (to - from) * share, way = (to - from).Normalized;
        var c = rings.OrderBy(r => Math.Abs((r.Centre - p).Dot(way))).First().Centre;
        var across = (c - p) - way * (c - p).Dot(way);
        return across.Length < 0.3 * (to - from).Length ? p + across : p;
    }

    /// <summary>Maxima of d whose superlevel set lives at least the given height before it joins a higher one.</summary>
    static List<int> Peaks(DMesh3 mesh, double[] d, double persistence)
    {
        var parent = new int[mesh.MaxVertexID];
        var best = new int[mesh.MaxVertexID];
        var seen = new bool[mesh.MaxVertexID];
        int Find(int x) { while (parent[x] != x) x = parent[x] = parent[parent[x]]; return x; }
        var found = new List<int>();
        foreach (int v in mesh.VertexIndices().Where(v => !double.IsNaN(d[v])).OrderByDescending(v => d[v]).ThenBy(v => v)) {
            parent[v] = v; best[v] = v; seen[v] = true;
            foreach (int u in mesh.VtxVerticesItr(v)) {
                if (!seen[u]) continue;
                int a = Find(u), b = Find(v);
                if (a == b) continue;
                if (d[best[a]] < d[best[b]]) { var t = a; a = b; b = t; }
                if (best[b] != v && d[best[b]] - d[v] >= persistence) found.Add(best[b]);
                parent[b] = a;
            }
        }
        foreach (int v in mesh.VertexIndices()) if (seen[v] && Find(v) == v) found.Add(best[v]);
        return found;
    }

    /// <summary>Level curves of the distance from the tip, until the arm joins the trunk.</summary>
    static List<Ring> Walk(DMesh3 mesh, MeshGeodesicDistance geo, int tip, double h, double cx)
    {
        var rings = new List<Ring>();
        if (!geo.Compute(new[] { tip })) return rings;
        var d = geo.Distance;
        double side = Math.Sign(mesh.GetVertex(tip).x - cx);
        var prev = mesh.GetVertex(tip);
        for (double s = 0.02 * h; s < 0.75 * h; s += 0.01 * h) {
            var segments = new List<(int E0, int E1, Vector3d P0, Vector3d P1)>();
            foreach (int t in mesh.TriangleIndices()) {
                var tri = mesh.GetTriangle(t);
                var te = mesh.GetTriEdges(t);
                int e0 = -1; Vector3d p0 = default;
                for (int k = 0; k < 3; k++) {
                    int a = tri[k], b = tri[(k + 1) % 3];
                    if ((d[a] < s) == (d[b] < s)) continue;
                    var p = Vector3d.Lerp(mesh.GetVertex(a), mesh.GetVertex(b), (s - d[a]) / (d[b] - d[a]));
                    if (e0 < 0) { e0 = te[k]; p0 = p; } else segments.Add((e0, te[k], p0, p));
                }
            }
            var parent = new Dictionary<int, int>();
            int Find(int x) { if (!parent.TryGetValue(x, out int q)) { parent[x] = x; return x; } while (parent[x] != x) x = parent[x] = parent[parent[x]]; return x; }
            foreach (var g in segments) parent[Find(g.E0)] = Find(g.E1);
            var loops = segments.GroupBy(g => Find(g.E0)).Select(group => {
                double length = 0, near = double.MaxValue;
                var sum = Vector3d.Zero;
                foreach (var g in group) {
                    double len = g.P0.Distance(g.P1);
                    length += len; sum += (g.P0 + g.P1) * (0.5 * len);
                    near = Math.Min(near, side * (g.P0.x - cx));
                }
                return new Ring { S = s, Length = length, Near = near, Centre = sum / length };
            }).Where(r => r.Length > 0).ToList();
            if (loops.Count == 0) break;
            var ring = loops.OrderBy(r => r.Centre.DistanceSquared(prev)).First();
            if (s > 0.2 * h && ring.Near < 0) break;
            rings.Add(ring);
            prev = ring.Centre;
        }
        // the arm has joined the trunk where its curve grows beyond anything the arm itself had and keeps growing (a sleeve only starts)
        for (int i = 4; i < rings.Count; i++) {
            if (rings[i].S < 0.15 * h || rings[i].Length < 1.4 * rings.Take(i - 3).Max(r => r.Length)) continue;
            if (i + 4 < rings.Count && (rings[i + 4].Length < 1.25 * rings[i].Length || rings[i + 2].Length < 1.1 * rings[i].Length)) continue;
            return rings.Take(i).ToList();
        }
        return rings;
    }
}
