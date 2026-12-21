using System;
using System.Collections.Generic;

namespace g3
{
    // probe #2749 (never merged): signed volume (sum of det/6 about the origin) deltas of the remesher's operations, per stage
    public static class VolProbe
    {
        public static bool On;
        public static string Stage = ""; public static double S0;
        public static Dictionary<string, double> D = new Dictionary<string, double>();
        public static double Vol(DMesh3 m)
        {
            double s = 0;
            foreach (int t in m.TriangleIndices()) {
                Index3i tr = m.GetTriangle(t);
                Vector3d a = m.GetVertex(tr.a), b = m.GetVertex(tr.b), c = m.GetVertex(tr.c);
                s += a.Dot(b.Cross(c));
            }
            return s / 6.0;
        }
        public static int OldMax = int.MaxValue;      // vertex ids below this are vertices of the model before the fill
        public static Dictionary<string, double> D2 = new Dictionary<string, double>();     // raw sums (counts, correlation sums), not normalised
        public static void Add2(string k, double v) { k = Stage + "|" + k; D2[k] = (D2.TryGetValue(k, out double o) ? o : 0) + v; }
        public class Snap { public int N; public Vector3d[] P, Nrm; public double[] A; public double[] H; }
        public static Snap Snapshot(DMesh3 m)
        {
            int n = m.MaxVertexID; var sn = new Snap { N = n, P = new Vector3d[n], Nrm = new Vector3d[n], A = new double[n], H = new double[n] };
            foreach (int t in m.TriangleIndices()) {
                Index3i tr = m.GetTriangle(t);
                Vector3d a = m.GetVertex(tr.a), b = m.GetVertex(tr.b), c = m.GetVertex(tr.c);
                Vector3d nn = (b - a).Cross(c - a);     // twice the area times the normal
                double ar = 0.5 * nn.Length;
                for (int j = 0; j < 3; ++j) { sn.Nrm[tr[j]] += nn; sn.A[tr[j]] += ar / 3.0; }
            }
            foreach (int v in m.VertexIndices()) {
                sn.P[v] = m.GetVertex(v);
                double l = sn.Nrm[v].Length; if (l > 0) sn.Nrm[v] /= l;
                Vector3d cen = Vector3d.Zero; int k = 0;
                foreach (int nb in m.VtxVerticesItr(v)) { cen += m.GetVertex(nb); k++; }
                sn.H[v] = k > 0 ? ((cen / k) - sn.P[v]).Dot(sn.Nrm[v]) : 0;       // > 0: the neighbours' centroid is on the normal side (a dent), < 0: a bump
            }
            return sn;
        }
        public static HashSet<int> OldSet = new HashSet<int>();     // ids of vertices of the model that are still the original vertices (a collapse removes its vertex from the set: ids are reused)
        public static bool IsOld(int v) { return OldSet.Contains(v); }
        // the volume (sum of det/6) of the triangles around v
        static double FanVol(DMesh3 m, int v)
        {
            double s = 0;
            foreach (int t in m.VtxTrianglesItr(v)) {
                Index3i tr = m.GetTriangle(t);
                Vector3d a = m.GetVertex(tr.a), b = m.GetVertex(tr.b), c = m.GetVertex(tr.c);
                s += a.Dot(b.Cross(c)) / 6.0;
            }
            return s;
        }
        // exact attribution: the moves are replayed one vertex at a time from the old positions (in id order); the volume changes of the single moves add up to the change
        // of the pass exactly, whatever the order. The mesh is back at the new positions afterwards.
        public static void SmoothDone(DMesh3 m, Snap sn)
        {
            var moved = new List<int>(); var newPos = new Dictionary<int, Vector3d>();
            foreach (int v in m.VertexIndices()) {
                if (v >= sn.N) continue;
                Vector3d np = m.GetVertex(v);
                if ((np - sn.P[v]).LengthSquared == 0) continue;
                moved.Add(v); newPos[v] = np;
            }
            foreach (int v in moved) m.SetVertex(v, sn.P[v]);
            foreach (int v in moved) {
                double before = FanVol(m, v);
                m.SetVertex(v, newPos[v]);
                double dv = FanVol(m, v) - before;
                Vector3d d = newPos[v] - sn.P[v];
                double dn = d.Dot(sn.Nrm[v]), h = sn.H[v];
                string cls = (IsOld(v) ? "old" : "new") + "_" + (h < 0 ? "bump" : "dent");
                Add("sm_dv_" + cls, dv);
                Add("sm_dnA_" + cls, dn * sn.A[v]);
                Add2("sm_n_" + cls, 1);
                Add2("cor_N", 1); Add2("cor_d", dn); Add2("cor_H", h); Add2("cor_dd", dn * dn); Add2("cor_HH", h * h); Add2("cor_dH", dn * h);
                Add2("sm_tan2", d.LengthSquared - dn * dn);
            }
        }
        public static void Add(string op, double dv)
        {
            string k = Stage + "|" + op;
            D[k] = (D.TryGetValue(k, out double o) ? o : 0) + dv;
        }
    }
}
