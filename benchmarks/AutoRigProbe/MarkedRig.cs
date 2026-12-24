using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Linq;
using g3;

/// <summary>
/// The 17 bones of a figure from a few points a person marked in its front picture (issue #3714). x right, y forward, z up.
/// One point per line, "Name across up [forward]", as shares of the figure's height: across from the middle of the bounding box, up from
/// the floor. Without the third number the point goes to the middle between the front and the back of the thickest part at that
/// place. Points of the right side that are missing are mirrored at the line "Middle across".
/// </summary>
public sealed class MarkedRig
{
    public static readonly string[] Names = {
        "Hips", "Spine", "Chest", "Neck", "Head",
        "LeftUpperArm", "LeftForearm", "LeftHand", "LeftThigh", "LeftShin", "LeftFoot",
        "RightUpperArm", "RightForearm", "RightHand", "RightThigh", "RightShin", "RightFoot" };

    public readonly Dictionary<string, Vector3d> Joints = new Dictionary<string, Vector3d>();
    public readonly Segment3d[] Bones = new Segment3d[17];

    /// <param name="box">of the figure as given; the marks are shares of it</param>
    /// <param name="body">its closed surface</param>
    public MarkedRig(string path, AxisAlignedBox3d box, DMeshAABBTree3 body)
    {
        double h = box.Depth, middle = 0;
        bool neckGiven = false;
        foreach (string line in File.ReadAllLines(path)) {
            var f = line.Split(new[] { ' ' }, StringSplitOptions.RemoveEmptyEntries);
            if (f.Length == 0 || f[0].StartsWith("#")) continue;
            var x = f.Skip(1).Select(s => double.Parse(s, CultureInfo.InvariantCulture)).ToArray();
            if (f[0] == "Middle") { middle = box.Center.x + x[0] * h; continue; }
            var p = new Vector3d(box.Center.x + x[0] * h, 0, box.Min.z + x[1] * h);
            p.y = x.Length > 2 ? box.Center.y + x[2] * h : Depth(body, p, box);
            Joints[f[0]] = p;
            if (f[0] == "NeckBase") neckGiven = x.Length > 2;
        }
        // chin, collar and hood hide the depth of the neck; the shoulders show it
        if (!neckGiven) { var p = Joints["NeckBase"]; p.y = Joints["LeftShoulder"].y; Joints["NeckBase"] = p; }
        foreach (string left in Joints.Keys.Where(k => k.StartsWith("Left")).ToList()) {
            string right = "Right" + left.Substring(4);
            if (!Joints.ContainsKey(right)) { var p = Joints[left]; Joints[right] = new Vector3d(2 * middle - p.x, p.y, p.z); }
        }

        Vector3d J(string n) => Joints[n];
        void Set(string n, Vector3d a, Vector3d b) => Bones[Array.IndexOf(Names, n)] = new Segment3d(a, b);
        Vector3d hips = (J("LeftHip") + J("RightHip")) / 2, neck = J("NeckBase");
        Set("Hips", hips, Vector3d.Lerp(hips, neck, 0.25));
        Set("Spine", Vector3d.Lerp(hips, neck, 0.25), Vector3d.Lerp(hips, neck, 0.55));
        Set("Chest", Vector3d.Lerp(hips, neck, 0.55), neck);
        var top = new Vector3d(neck.x, neck.y, box.Max.z);
        Set("Neck", neck, Vector3d.Lerp(neck, top, 0.2));
        Set("Head", Vector3d.Lerp(neck, top, 0.2), top);
        foreach (string s in new[] { "Left", "Right" }) {
            Set(s + "UpperArm", J(s + "Shoulder"), J(s + "Elbow"));
            Set(s + "Forearm", J(s + "Elbow"), J(s + "Wrist"));
            Set(s + "Hand", J(s + "Wrist"), J(s + "Wrist") + (J(s + "Wrist") - J(s + "Elbow")).Normalized * (0.06 * h));
            Set(s + "Thigh", J(s + "Hip"), J(s + "Knee"));
            Set(s + "Shin", J(s + "Knee"), J(s + "Ankle"));
            Set(s + "Foot", J(s + "Ankle"), J(s + "Toe"));
        }
    }

    static double Depth(DMeshAABBTree3 body, Vector3d p, AxisAlignedBox3d box)
    {
        var ray = new Ray3d(new Vector3d(p.x, box.Min.y - box.Depth, p.z), Vector3d.AxisY);
        var hits = new List<int>();
        body.FindAllHitTriangles(ray, hits);
        var at = hits.Select(t => MeshQueries.TriangleIntersection(body.Mesh, t, ray).RayParameter).OrderBy(t => t).ToList();
        double best = 0, y = box.Center.y;
        for (int i = 0; i + 1 < at.Count; i += 2)
            if (at[i + 1] - at[i] > best) { best = at[i + 1] - at[i]; y = ray.Origin.y + (at[i] + at[i + 1]) / 2; }
        if (best == 0) throw new InvalidDataException("a marked point lies beside the figure");
        return y;
    }
}
