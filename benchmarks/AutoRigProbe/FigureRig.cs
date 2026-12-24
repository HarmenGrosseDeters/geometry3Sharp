using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;

/// <summary>
/// Spike (issue #3714): joints of a humanoid from its surface alone. x right, y forward, z up, standing, arms away from the body.
/// The five ends are maxima of the surface distance from the trunk; each limb is walked by the level curves of the distance from its end.
/// Lengths the shape does not show come from human body shares (Drillis and Contini 1966, as fractions of the height).
/// </summary>
public sealed class FigureRig
{
    const double UpperArm = 0.186, Forearm = 0.146, Hand = 0.108, AboveArmpit = 0.07, AnkleUp = 0.039, KneeUp = 0.285, HipUp = 0.530, ShoulderUp = 0.818;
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
            d[side + "Ankle"] = new Vector3d(c.x + s * 0.07 * h, c.y, z0 + AnkleUp * h);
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
            var hands = ends.Where(v => { var p = mesh.GetVertex(v); return p.z > z0 + 0.2 * h && p.z < z0 + 0.75 * h && s * (p.x - cx) > 0.08 * h; }).ToList();
            if (feet.Count == 0) { Notes.Add(side + " foot end not found"); return false; }
            if (hands.Count == 0) { Notes.Add(side + " hand end not found"); return false; }
            tips[side + "Foot"] = feet.OrderByDescending(v => geo.Distance[v]).First();
            tips[side + "Hand"] = hands.OrderByDescending(v => geo.Distance[v]).First();
        }

        foreach (var (side, s) in new[] { ("Left", -1), ("Right", 1) }) {
            // arm
            var arm = Walk(mesh, geo, tips[side + "Hand"], h, cx, 0.2 * h, 1.4);
            if (arm.Count < 8) { Notes.Add(side + " arm too short"); return false; }
            Ring root = arm[arm.Count - 1];
            var shoulder = root.Centre + new Vector3d(0, 0, AboveArmpit * h);
            // the wrist is a waist of the arm near the hand, if the shape shows one
            Ring at = arm.OrderBy(r => Math.Abs(r.S - Hand * h)).First();
            var waists = Enumerable.Range(1, arm.Count - 2).Where(i => arm[i].S > 0.06 * h && arm[i].S < 0.14 * h
                && arm[i].Length < arm[i - 1].Length && arm[i].Length < arm[i + 1].Length).ToList();
            if (waists.Count > 0) at = arm[waists.OrderBy(i => arm[i].Length).First()];
            Joints[side + "Shoulder"] = shoulder;
            Joints[side + "Wrist"] = at.Centre;

            // leg
            var leg = Walk(mesh, geo, tips[side + "Foot"], h, cx, 0.2 * h, 0);
            if (leg.Count < 8) { Notes.Add(side + " leg too short"); return false; }
            Ring crotch = leg[leg.Count - 1];
            var ankleRing = leg.OrderBy(r => Math.Abs(r.Centre.z - (z0 + AnkleUp * h)) + 0.2 * r.S).First();
            var ankle = new Vector3d(ankleRing.Centre.x, ankleRing.Centre.y, z0 + AnkleUp * h);
            bool hidden = crotch.Centre.z < z0 + 0.38 * h;
            if (hidden) Notes.Add(side + " leg hidden above " + ((crotch.Centre.z - z0) / h).ToString("0.00"));
            // a visible crotch is the height of the hip joints; under a skirt only the body share is left
            double hipZ = hidden ? z0 + HipUp * h : crotch.Centre.z;
            var hip = new Vector3d(hidden ? ankle.x * 0.75 + cx * 0.25 : crotch.Centre.x, hidden ? ankle.y : crotch.Centre.y, hipZ);
            Joints[side + "Hip"] = hip;
            Joints[side + "Ankle"] = ankle;
            Joints[side + "Knee"] = OnCentreLine((hip + ankle) * 0.5, leg);
            armRings[side] = arm;
        }
        // an arm that touches the body joins it early and low: then the other side, mirrored, is the better shoulder
        var l = Joints["LeftShoulder"]; var rr = Joints["RightShoulder"];
        if (Math.Abs(l.z - rr.z) > 0.05 * h) {
            string low = l.z < rr.z ? "Left" : "Right";
            string high = low == "Left" ? "Right" : "Left";
            foreach (var joint in new[] { "Shoulder", "Wrist" }) {
                var good = Joints[high + joint];
                Joints[low + joint] = new Vector3d(2 * cx - good.x, good.y, good.z);
            }
            Notes.Add(low + " arm mirrored");
            l = Joints["LeftShoulder"]; rr = Joints["RightShoulder"];
        }
        foreach (var side in new[] { "Left", "Right" })
            Joints[side + "Elbow"] = OnCentreLine(Joints[side + "Shoulder"] + (Joints[side + "Wrist"] - Joints[side + "Shoulder"]) * (UpperArm / (UpperArm + Forearm)), armRings[side]);
        Joints["NeckBase"] = new Vector3d((l.x + rr.x) / 2, (l.y + rr.y) / 2, (l.z + rr.z) / 2 + (0.85 - ShoulderUp) * h);
        return true;
    }

    /// <summary>A joint of a bent limb lies on the limb's centre line, not on the straight line between its neighbours: take the
    /// line's x and y at the joint's height, unless the line passes too far from it to belong to this limb.</summary>
    static Vector3d OnCentreLine(Vector3d joint, List<Ring> rings)
    {
        var at = rings.OrderBy(r => Math.Abs(r.Centre.z - joint.z)).First().Centre;
        double length = rings[rings.Count - 1].S;
        return (at - joint).Length < 0.2 * length ? new Vector3d(at.x, at.y, joint.z) : joint;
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

    /// <summary>Level curves of the distance from the tip, until the curve reaches the middle of the body or joins it.</summary>
    static List<Ring> Walk(DMesh3 mesh, MeshGeodesicDistance geo, int tip, double h, double cx, double freeUntil, double swell)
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
            // an arm ends where its curve grows far beyond anything the arm itself had: there it has joined the trunk
            if (s > freeUntil && (ring.Near < 0 || (rings.Count > 3 && ring.Length > (swell > 0 ? swell * rings.Take(rings.Count - 3).Max(r => r.Length) : 1.5 * rings[rings.Count - 1].Length)))) break;
            rings.Add(ring);
            prev = ring.Centre;
        }
        return rings;
    }
}
