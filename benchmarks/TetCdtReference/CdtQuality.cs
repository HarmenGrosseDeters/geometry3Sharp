using System;
using System.Collections.Generic;
using System.Globalization;

namespace TetCdtReference
{
    /// <summary>Quality of the exact CDT (#2736, "would an exact CDT be a usable tet mesh?"): the smallest dihedral angle of the cells inside the solid.
    /// Doubles only, a measurement and no decision of the reference: inside = winding number of the cell centroid over the input triangles above 0.5 in magnitude.</summary>
    static class CdtQuality
    {
        public static string Row(string id, IList<Pt> points, IList<(int a, int b, int c)> tris, IList<int[]> cells)
        {
            var p = new double[points.Count][];
            for (int i = 0; i < points.Count; i++) p[i] = new[] { (double)points[i].X / (double)points[i].W, (double)points[i].Y / (double)points[i].W, (double)points[i].Z / (double)points[i].W };
            var angles = new List<double>();
            foreach (var cell in cells)
            {
                if (cell[0] < 4 || cell[1] < 4 || cell[2] < 4 || cell[3] < 4) continue;   // far points
                var g = new double[3];
                foreach (int v in cell) for (int k = 0; k < 3; k++) g[k] += p[v][k] / 4;
                double w = 0;
                foreach (var t in tris) w += SolidAngle(g, p[t.a + 4], p[t.b + 4], p[t.c + 4]);
                if (Math.Abs(w / (4 * Math.PI)) > 0.5) angles.Add(MinDihedral(p[cell[0]], p[cell[1]], p[cell[2]], p[cell[3]]));
            }
            angles.Sort();
            var inv = CultureInfo.InvariantCulture;
            if (angles.Count == 0) return "quality," + id + ",0,,,";
            int below = 0; while (below < angles.Count && angles[below] < 5) below++;
            return "quality," + id + "," + angles.Count + "," + angles[0].ToString("G4", inv) + "," + angles[angles.Count / 100].ToString("G4", inv) + "," + ((double)below / angles.Count).ToString("G4", inv);
        }

        /// <summary>The cells inside the solid (the same test as Row) in doubles: "v x y z" and "t a b c d" lines (#3297, read by TetMeshBenchmark `tetfile`).</summary>
        public static void Export(string path, IList<Pt> points, IList<(int a, int b, int c)> tris, IList<int[]> cells)
        {
            var p = new double[points.Count][];
            for (int i = 0; i < points.Count; i++) p[i] = points[i].ToDouble();
            var inv = CultureInfo.InvariantCulture;
            var ids = new Dictionary<int, int>(); var v = new System.Text.StringBuilder(); var t = new System.Text.StringBuilder();
            int Id(int i) { if (!ids.TryGetValue(i, out int k)) { ids[i] = k = ids.Count; v.AppendLine("v " + p[i][0].ToString("R", inv) + " " + p[i][1].ToString("R", inv) + " " + p[i][2].ToString("R", inv)); } return k; }
            foreach (var cell in cells)
            {
                if (cell[0] < 4 || cell[1] < 4 || cell[2] < 4 || cell[3] < 4) continue;
                var g = new double[3];
                foreach (int c in cell) for (int k = 0; k < 3; k++) g[k] += p[c][k] / 4;
                double w = 0;
                foreach (var tri in tris) w += SolidAngle(g, p[tri.a + 4], p[tri.b + 4], p[tri.c + 4]);
                if (Math.Abs(w / (4 * Math.PI)) > 0.5) t.AppendLine("t " + Id(cell[0]) + " " + Id(cell[1]) + " " + Id(cell[2]) + " " + Id(cell[3]));
            }
            System.IO.File.WriteAllText(path, v.ToString() + t.ToString());
        }

        static double[] Sub(double[] a, double[] b) { return new[] { a[0] - b[0], a[1] - b[1], a[2] - b[2] }; }
        static double Dot(double[] a, double[] b) { return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]; }
        static double[] Cross(double[] a, double[] b) { return new[] { a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0] }; }

        static double SolidAngle(double[] q, double[] a, double[] b, double[] c)
        {
            var x = Sub(a, q); var y = Sub(b, q); var z = Sub(c, q);
            double lx = Math.Sqrt(Dot(x, x)), ly = Math.Sqrt(Dot(y, y)), lz = Math.Sqrt(Dot(z, z));
            return 2 * Math.Atan2(Dot(x, Cross(y, z)), lx * ly * lz + Dot(x, y) * lz + Dot(y, z) * lx + Dot(z, x) * ly);
        }

        /// <summary>Smallest dihedral angle in degrees; 0 for a degenerate tetrahedron.</summary>
        public static double MinDihedral(double[] a, double[] b, double[] c, double[] d)
        {
            var v = new[] { a, b, c, d };
            double min = 180;
            for (int i = 0; i < 4; i++)
                for (int j = i + 1; j < 4; j++)
                {
                    int k = 0; while (k == i || k == j) k++;
                    int l = 6 - i - j - k;
                    var e = Sub(v[j], v[i]);
                    var n1 = Cross(e, Sub(v[k], v[i])); var n2 = Cross(e, Sub(v[l], v[i]));
                    double len = Math.Sqrt(Dot(n1, n1) * Dot(n2, n2));
                    if (!(len > 0)) return 0;
                    min = Math.Min(min, Math.Acos(Math.Max(-1, Math.Min(1, Dot(n1, n2) / len))) * 180 / Math.PI);
                }
            return min;
        }
    }
}
