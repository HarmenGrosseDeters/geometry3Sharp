using System;
using System.Collections.Generic;
using g3;

// TEMPORARY diagnostic (#2404, not for master): the default remesh recipe with a count of newly folded triangles per stage. A triangle is folded when its normal
// is opposite (cos < -0.5) to the normal of the input triangle nearest to its centroid.
class BirthRemesher : Remesher
{
    public DMesh3 Input; public DMeshAABBTree3 Tree;
    public Dictionary<string, int> Births = new Dictionary<string, int>();
    public Dictionary<string, int> Removed = new Dictionary<string, int>();
    public BirthRemesher(DMesh3 m) : base(m) { }
    bool Fold(int t)
    {
        int nt = Tree.FindNearestTriangle(mesh.GetTriCentroid(t));
        return nt != DMesh3.InvalidID && mesh.GetTriNormal(t).Dot(Input.GetTriNormal(nt)) < -0.5;
    }
    HashSet<int> FoldSet() { var h = new HashSet<int>(); foreach (int t in mesh.TriangleIndices()) if (Fold(t)) h.Add(t); return h; }
    void Add(Dictionary<string, int> d, string k, int n) { if (n > 0) d[k] = (d.TryGetValue(k, out int v) ? v : 0) + n; }

    protected override ProcessResult ProcessEdge(int edgeID)
    {
        if (!mesh.IsEdge(edgeID)) return base.ProcessEdge(edgeID);
        Index2i ev = mesh.GetEdgeV(edgeID);
        var ring = new HashSet<int>();
        foreach (int v in new[] { ev.a, ev.b }) foreach (int t in mesh.VtxTrianglesItr(v)) ring.Add(t);
        int before = 0; foreach (int t in ring) if (Fold(t)) before++;
        ProcessResult r = base.ProcessEdge(edgeID);
        if (r == ProcessResult.Ok_Collapsed || r == ProcessResult.Ok_Flipped || r == ProcessResult.Ok_Split) {
            var ring2 = new HashSet<int>();
            foreach (int v in new[] { ev.a, ev.b }) if (mesh.IsVertex(v)) foreach (int t in mesh.VtxTrianglesItr(v)) ring2.Add(t);
            int after = 0; foreach (int t in ring2) if (Fold(t)) after++;
            if (after > before) Add(Births, r.ToString(), after - before);
            if (after < before) Add(Removed, r.ToString(), before - after);
        }
        return r;
    }
    HashSet<int> mark;
    protected override void begin_smooth() { mark = FoldSet(); }
    protected override void end_smooth() { int n = 0; foreach (int t in mesh.TriangleIndices()) if (!mark.Contains(t) && Fold(t)) n++; Add(Births, "smooth", n); }
    protected override void begin_project() { mark = FoldSet(); }
    protected override void end_project() { int n = 0; foreach (int t in mesh.TriangleIndices()) if (!mark.Contains(t) && Fold(t)) n++; Add(Births, "project", n); }
}
