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
        public static void Add(string op, double dv)
        {
            string k = Stage + "|" + op;
            D[k] = (D.TryGetValue(k, out double o) ? o : 0) + dv;
        }
    }
}
