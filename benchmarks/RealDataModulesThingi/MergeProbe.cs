using System; using System.Collections.Generic; using System.Diagnostics; using System.Linq; using g3; using gs;
// probe #3288, never merged: the same welds with the old and the new MergeEdges
static class MergeProbe {
  static int Duplicates(DMesh3 m) { var s = new HashSet<(int, int)>(); int n = 0; foreach (int e in m.EdgeIndices()) { Index2i v = m.GetEdgeV(e); if (!s.Add((v.a, v.b))) n++; } return n; }
  static bool Same(DMesh3 a, DMesh3 b) => a.VertexIndices().SequenceEqual(b.VertexIndices()) && a.TriangleIndices().SequenceEqual(b.TriangleIndices()) && a.EdgeIndices().SequenceEqual(b.EdgeIndices())
     && a.VertexIndices().All(v => a.GetVertex(v) == b.GetVertex(v)) && a.TriangleIndices().All(t => a.GetTriangle(t) == b.GetTriangle(t) && a.GetTriEdges(t) == b.GetTriEdges(t)) && a.EdgeIndices().All(e => a.GetEdge(e) == b.GetEdge(e));
  static DMesh3 Soup(DMesh3 m) { var s = new DMesh3(); foreach (int t in m.TriangleIndices()) { Index3i v = m.GetTriangle(t); s.AppendTriangle(s.AppendVertex(m.GetVertex(v.a)), s.AppendVertex(m.GetVertex(v.b)), s.AppendVertex(m.GetVertex(v.c))); } return s; }
  static DMesh3 Example() { var m = new DMesh3(); double[] p = { 0,0,0, 1,0,0, 0,0,.1, 1,0,.1, .5,1,0, .5,-1,0, 2,-1,0, 2,1,0, 2,0,1, 2,0,-1 }; for (int i = 0; i < 30; i += 3) m.AppendVertex(new Vector3d(p[i], p[i + 1], p[i + 2]));
    int[] t = { 0,1,4, 3,2,5, 1,6,8, 1,8,7, 3,7,9, 3,9,6 }; for (int i = 0; i < 18; i += 3) m.AppendTriangle(t[i], t[i + 1], t[i + 2]); return m; }
  public static void Run(DMesh3 mesh, double diag, Dictionary<string, object> row) {
    foreach (bool legacy in new[] { true, false }) { DMesh3 x = Example(); DMesh3.UseLegacyMerge = legacy; x.MergeEdges(x.FindEdge(0, 1), x.FindEdge(2, 3), out _); row["canary_" + (legacy ? "old" : "new") + "_duplicates"] = Duplicates(x); }
    if (mesh.TriangleCount > 300000) { row["too_large"] = true; return; }
    int border = mesh.BoundaryEdgeIndices().Count(); row["border"] = border;
    Arm("soup", () => Soup(mesh), m => new MergeCoincidentEdges(m).Apply(), row);
    Arm("soupwide", () => Soup(mesh), m => new MergeCoincidentEdges(m) { MergeDistance = 1e-3 * diag }.Apply(), row);
    if (border > 0) {
      Arm("open", () => new DMesh3(mesh), m => new MergeCoincidentEdges(m).Apply(), row);
      Arm("openwide", () => new DMesh3(mesh), m => new MergeCoincidentEdges(m) { MergeDistance = 1e-3 * diag }.Apply(), row);
      if (mesh.TriangleCount < 60000) Arm("autorepair", () => new DMesh3(mesh), m => new MeshAutoRepair(m).Apply(), row);
    }
  }
  static void Arm(string key, Func<DMesh3> make, Action<DMesh3> weld, Dictionary<string, object> row) {
    DMesh3 a = make(), b = make(); string err = "";
    DMesh3.UseLegacyMerge = true; var w = Stopwatch.StartNew(); try { weld(a); } catch (Exception e) { err = "old " + e.GetType().Name; } row[key + "_old_ms"] = w.ElapsedMilliseconds;
    DMesh3.UseLegacyMerge = false; DMesh3.ProbeOk = DMesh3.ProbeSeveral = DMesh3.ProbeAcross = DMesh3.ProbeSameOrientation = 0;
    w.Restart(); try { weld(b); } catch (Exception e) { err += " new " + e.GetType().Name; } row[key + "_new_ms"] = w.ElapsedMilliseconds;
    row[key + "_merges"] = DMesh3.ProbeOk; row[key + "_several"] = DMesh3.ProbeSeveral; row[key + "_across"] = DMesh3.ProbeAcross; row[key + "_sameorientation"] = DMesh3.ProbeSameOrientation;
    row[key + "_same"] = Same(a, b); row[key + "_old_duplicates"] = Duplicates(a); row[key + "_new_duplicates"] = Duplicates(b);
    row[key + "_old_border"] = a.BoundaryEdgeIndices().Count(); row[key + "_new_border"] = b.BoundaryEdgeIndices().Count(); row[key + "_error"] = err;
  }
}
