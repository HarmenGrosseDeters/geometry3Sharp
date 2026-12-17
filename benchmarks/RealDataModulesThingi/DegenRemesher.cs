using System;
using System.Collections.Generic;
using g3;

// TEMPORARY diagnostic (#2664, not for master): the default remesh recipe (MinTriangleQuality 0.2, no guard) with a count of newly degenerate triangles per stage.
// Degenerate = area below 1e-12 diag^2 (the limit of MeshRobustRepair.NotCleanReason). Edge operations are attributed by the ring of the edge's ends before and after.
class DegenRemesher : Remesher
{
    public double Limit;
    public Dictionary<string, int> Births = new Dictionary<string, int>();
    public Dictionary<string, int> Examples = new Dictionary<string, int>();
    public int Pass;
    public DegenRemesher(DMesh3 m, double diag) : base(m) { Limit = 1e-12 * diag * diag; }
    bool Deg(int t) => mesh.GetTriArea(t) < Limit;
    void Add(string k, int n) { if (n > 0) { Births[k] = (Births.TryGetValue(k, out int v) ? v : 0) + n; if (!Births.ContainsKey("first_" + k)) Births["first_" + k] = Pass; } }
    protected override ProcessResult ProcessEdge(int edgeID)
    {
        if (!mesh.IsEdge(edgeID)) return base.ProcessEdge(edgeID);
        Index2i ev = mesh.GetEdgeV(edgeID);
        bool aCrease = mesh.GetEdgeT(edgeID).b == DMesh3.InvalidID;
        var ring = new HashSet<int>();
        foreach (int v in new[] { ev.a, ev.b }) foreach (int t in mesh.VtxTrianglesItr(v)) ring.Add(t);
        int before = 0; foreach (int t in ring) if (Deg(t)) before++;
        ProcessResult r = base.ProcessEdge(edgeID);
        if (r == ProcessResult.Ok_Collapsed || r == ProcessResult.Ok_Flipped || r == ProcessResult.Ok_Split) {
            var ring2 = new HashSet<int>();
            foreach (int v in new[] { ev.a, ev.b }) if (mesh.IsVertex(v)) foreach (int t in mesh.VtxTrianglesItr(v)) ring2.Add(t);
            int after = 0; foreach (int t in ring2) if (Deg(t)) after++;
            if (after > before) Add(r.ToString(), after - before);
        }
        return r;
    }
    HashSet<int> mark;
    HashSet<int> DegSet() { var h = new HashSet<int>(); foreach (int t in mesh.TriangleIndices()) if (Deg(t)) h.Add(t); return h; }
    protected override void begin_smooth() { mark = DegSet(); }
    protected override void end_smooth() { int n = 0; foreach (int t in mesh.TriangleIndices()) if (!mark.Contains(t) && Deg(t)) n++; Add("smooth", n); }
    protected override void begin_project() { mark = DegSet(); }
    protected override void end_project() { int n = 0; foreach (int t in mesh.TriangleIndices()) if (!mark.Contains(t) && Deg(t)) n++; Add("project", n); }
}
