// PROBE (#1047 lane P1, never merged): dump of a boolean result for the sign-preserving-rounding paper. With
// BOOLCMP_P1_DUMP=<dir>, the first run of each case, operation and side writes one JSON file: per vertex of Result its
// doubles (round-trip strings) and its exact point (X, Y, Z, W as decimal strings; absent where the repair created the
// vertex), and the triangles. Read only: nothing of the boolean changes, so the hashes stay the same. The files hold
// geometry and stay local (never committed, never posted).
using System;
using System.Collections.Generic;
using System.IO;
using System.Text;
using g3;

static class P1Dump
{
    public static void Write(string dir, string caseName, string run, ExactMeshBoolean boolean)
    {
        if (string.IsNullOrEmpty(dir) || boolean == null || boolean.Result == null)
            return;
        Directory.CreateDirectory(dir);
        string name = Path.GetFileName(caseName.TrimEnd('/', '\\')) + "__" + run + ".json";
        var m = boolean.Result;
        var ex = boolean.ResultExactVertices;
        var sb = new StringBuilder();
        var inv = System.Globalization.CultureInfo.InvariantCulture;
        sb.Append("{\"case\":\"").Append(Path.GetFileName(caseName.TrimEnd('/', '\\'))).Append("\",\"run\":\"").Append(run).Append("\"");
        sb.Append(",\"safe\":").Append(boolean.SafeRounding ? "true" : "false");
        if (boolean.Rounding != null)
            sb.Append(",\"remaining_degenerate\":").Append(boolean.Rounding.RemainingDegenerate)
              .Append(",\"remaining_intersections\":").Append(boolean.Rounding.RemainingIntersections)
              .Append(",\"initial_intersections\":").Append(boolean.Rounding.InitialIntersections)
              .Append(",\"limit_reached\":").Append(boolean.Rounding.EvaluationLimitReached ? "true" : "false");
        sb.Append(",\"vertices\":[");
        bool first = true;
        int maxV = m.MaxVertexID;
        for (int v = 0; v < maxV; ++v) {
            if (!first) sb.Append(',');
            first = false;
            if (!m.IsVertex(v)) { sb.Append("null"); continue; }
            Vector3d p = m.GetVertex(v);
            sb.Append("{\"p\":[\"").Append(p.x.ToString("R", inv)).Append("\",\"").Append(p.y.ToString("R", inv)).Append("\",\"").Append(p.z.ToString("R", inv)).Append("\"]");
            if (ex != null && v < ex.Length && !ex[v].W.IsZero)
                sb.Append(",\"e\":[\"").Append(ex[v].X.ToString()).Append("\",\"").Append(ex[v].Y.ToString()).Append("\",\"").Append(ex[v].Z.ToString()).Append("\",\"").Append(ex[v].W.ToString()).Append("\"]");
            sb.Append('}');
        }
        sb.Append("],\"triangles\":[");
        first = true;
        foreach (int t in m.TriangleIndices()) {
            if (!first) sb.Append(',');
            first = false;
            Index3i tri = m.GetTriangle(t);
            sb.Append('[').Append(tri.a).Append(',').Append(tri.b).Append(',').Append(tri.c).Append(']');
        }
        sb.Append("]}");
        File.WriteAllText(Path.Combine(dir, name), sb.ToString());
    }
}
