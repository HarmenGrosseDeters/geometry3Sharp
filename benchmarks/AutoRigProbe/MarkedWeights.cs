using System;
using System.Collections.Generic;
using System.Linq;
using g3;

/// <summary>
/// What MeshSkinWeights cannot know about the 17 bones of MarkedRig: which belong to one limb, how wide the trunk is, and which pieces of
/// the figure are hair, hoods or sleeves.
/// </summary>
public static class MarkedWeights
{
    const int Head = 4; // hips, spine, chest, neck, head; then two arms and two legs of three bones each
    static readonly double[] TrunkCuts = { 0, 0.25, 0.55, 1 }; // hips, spine, chest between hips and shoulders, as in MarkedRig
    static int Limb(int bone) => bone < 5 ? 0 : 1 + (bone - 5) / 3;

    public static MeshSkinWeights Create(DMesh3 figure, MarkedRig rig, DMesh3 body = null)
    {
        Vector3d lh = rig.Joints["LeftHip"], rh = rig.Joints["RightHip"], ls = rig.Joints["LeftShoulder"], rs = rig.Joints["RightShoulder"];
        var areas = new IReadOnlyList<Triangle3d>[17];
        for (int b = 0; b < 3; b++) {
            Vector3d a = Vector3d.Lerp(lh, ls, TrunkCuts[b]), c = Vector3d.Lerp(rh, rs, TrunkCuts[b]);
            Vector3d d = Vector3d.Lerp(lh, ls, TrunkCuts[b + 1]), e = Vector3d.Lerp(rh, rs, TrunkCuts[b + 1]);
            areas[b] = new[] { new Triangle3d(a, c, e), new Triangle3d(a, e, d) };
        }
        return new MeshSkinWeights(figure, rig.Bones) {
            BoneGroups = Enumerable.Range(0, 17).Select(Limb).ToArray(), BoneAreas = areas, AllowedBones = Pieces(figure, rig, areas), ClosedMesh = body };
    }

    /// <summary>
    /// A separate piece that reaches the head but no forearm or shin (long hair, a hood, a helmet) gets no limb bones, although it may lie
    /// on the shoulders. One that reaches a single forearm or shin, but neither the head nor the middle (an arm stuck into the body), gets no
    /// trunk bones.
    /// </summary>
    static Func<int, int, bool> Pieces(DMesh3 figure, MarkedRig rig, IReadOnlyList<Triangle3d>[] areas)
    {
        double h = figure.CachedBounds.Depth, cx = rig.Joints["NeckBase"].x;
        var parent = Enumerable.Range(0, figure.MaxVertexID).ToArray();
        int Find(int x) { while (parent[x] != x) x = parent[x] = parent[parent[x]]; return x; }
        var place = new Dictionary<Vector3d, int>(); // corners split at texture seams belong to one piece
        foreach (int v in figure.VertexIndices()) { var p = figure.GetVertex(v); if (place.TryGetValue(p, out int u)) parent[Find(v)] = Find(u); else place[p] = v; }
        foreach (int t in figure.TriangleIndices()) { var x = figure.GetTriangle(t); parent[Find(x.b)] = Find(x.a); parent[Find(x.c)] = Find(x.a); }
        var head = new HashSet<int>(); var limbs = new Dictionary<int, HashSet<int>>(); var middle = new HashSet<int>(); var side = new Dictionary<int, int>();
        foreach (int v in figure.VertexIndices()) {
            var p = figure.GetVertex(v);
            int piece = Find(v);
            var far = rig.Bones.Select(b => b.NearestPoint(p).Distance(p)).ToArray();
            for (int b = 0; b < 3; b++) foreach (var t in areas[b]) far[b] = Math.Min(far[b], Math.Sqrt(new DistPoint3Triangle3(p, t).GetSquared()));
            if (far[Head] <= far.Min()) head.Add(piece);
            if (!limbs.TryGetValue(piece, out var reached)) limbs[piece] = reached = new HashSet<int>();
            for (int b = 6; b < 17; b += 3) if (Math.Min(far[b], far[b + 1]) < 0.05 * h) reached.Add(Limb(b));
            int s = Math.Sign(p.x - cx);
            if (side.TryGetValue(piece, out int other) && s != other) middle.Add(piece); else side[piece] = s;
        }
        var only = new int[figure.MaxVertexID]; // -1 all bones, 0 trunk and head, else this limb
        foreach (int v in figure.VertexIndices()) {
            int piece = Find(v);
            bool one = limbs[piece].Count == 1 && !head.Contains(piece) && !middle.Contains(piece);
            only[v] = one ? limbs[piece].First() : head.Contains(piece) && limbs[piece].Count == 0 ? 0 : -1;
        }
        return (v, b) => only[v] < 0 || Limb(b) == only[v];
    }
}
