using System;
using System.Collections.Generic;
using System.Numerics;
using g3;
using gs;

namespace LigniteDesktop
{
    /// <summary> The ground cut open along a vertical plane: flat faces in that plane, one mesh per piece of one material class. No display code. </summary>
    public sealed class GroundSection
    {
        public sealed class Face
        {
            /// <summary> material class, see <see cref="DgmTileStore.ClassNames"/>; 4 also covers everything dumped above the original ground </summary>
            public int Class;
            public DMesh3 Mesh;
        }

        public readonly List<Face> Faces = new List<Face>();

        /// <summary> pieces of ground that <see cref="SolidPlaneCut"/> refused: their faces are missing </summary>
        public int Refused;
        public string Error = "";

        /// <summary> pieces thinner than this at a sample count as absent there (m) </summary>
        public const double MinThicknessM = 0.01;

        /// <summary>
        /// Cuts the ground open along the vertical plane through <paramref name="a"/> and <paramref name="b"/>, from the terrain down to
        /// <paramref name="depthM"/> below the reference horizon. The ground next to the line is built as closed solids, one per layer (samples every
        /// <paramref name="stepM"/> metres along the line, <paramref name="halfWidthM"/> to both sides), and each is cut with <see cref="SolidPlaneCut"/>; the cut faces are the result.
        /// Ground above <paramref name="original"/> (the terrain as loaded, may be null) is dumped material.
        /// </summary>
        public static GroundSection Compute(DgmTileStore store, DgmTileStore original, Vector2 a, Vector2 b, double stepM = 5.0, double depthM = 480.0, double halfWidthM = 0.5)
        {
            var result = new GroundSection();
            if (store == null || store.Tiles == null) return result;
            double ux = b.X - a.X, uy = b.Y - a.Y, length = Math.Sqrt(ux * ux + uy * uy);
            if (!(length > 1e-3)) return result;
            ux /= length; uy /= length;
            double vx = -uy, vy = ux;   // across the plane, to the left of a -> b

            int columns = Math.Max(1, (int)Math.Ceiling(length / Math.Max(0.5, stepM))) + 1;
            int bands = store.LayerBandCount;
            // the heights that bound the pieces of one sample column: floor, ground, original ground, and every layer top and base
            int levels = 3 + 2 * bands;
            var z = new double[2][][];
            var px = new double[2][];
            var py = new double[2][];
            var orig = new double[2][];
            for (int row = 0; row < 2; ++row) {
                z[row] = new double[columns][];
                px[row] = new double[columns]; py[row] = new double[columns]; orig[row] = new double[columns];
                double off = (row == 0 ? -1 : 1) * halfWidthM;
                for (int i = 0; i < columns; ++i) {
                    double s = length * i / (columns - 1);
                    double x = a.X + ux * s + vx * off, y = a.Y + uy * s + vy * off;
                    double ground = store.SampleHeight(x, y);
                    double floor = Math.Min(store.LocalHorizonZRef(x, y) - depthM, ground - 10.0);
                    double o = original != null ? Math.Clamp(original.SampleHeight(x, y), floor, ground) : ground;
                    var v = new double[levels];
                    v[0] = floor; v[1] = ground; v[2] = o;
                    for (int k = 0; k < bands; ++k) {
                        var band = store.LayerBand(k, x, y);
                        v[3 + 2 * k] = Math.Clamp(band.zTop, floor, ground);
                        v[4 + 2 * k] = Math.Clamp(band.zBot, floor, ground);
                    }
                    Array.Sort(v);   // sorted rank j is continuous along the line, also where horizons cross each other or the ground
                    z[row][i] = v; px[row][i] = x; py[row][i] = y; orig[row][i] = o;
                }
            }

            double Thickness(int row, int i, int j) => z[row][i][j + 1] - z[row][i][j];
            bool ColumnEmpty(int i, int j) => Thickness(0, i, j) < MinThicknessM && Thickness(1, i, j) < MinThicknessM;
            int CellClass(int i, int j)
            {
                double x = 0.25 * (px[0][i] + px[0][i + 1] + px[1][i] + px[1][i + 1]), y = 0.25 * (py[0][i] + py[0][i + 1] + py[1][i] + py[1][i + 1]);
                double zm = 0, o = 0;
                for (int row = 0; row < 2; ++row)
                    for (int c = i; c <= i + 1; ++c) { zm += 0.125 * (z[row][c][j] + z[row][c][j + 1]); o += 0.25 * orig[row][c]; }
                return zm > o ? 4 : store.LayerClassAt(x, y, zm);
            }

            var normal = new Vector3d(vx, vy, 0);
            var origin = new Vector3d(a.X, a.Y, 0);
            for (int j = 0; j + 1 < levels; ++j) {
                int start = -1, cls = 0;
                for (int i = 0; i < columns; ++i) {
                    bool cell = i + 1 < columns && !(ColumnEmpty(i, j) && ColumnEmpty(i + 1, j));
                    int c = cell ? CellClass(i, j) : -1;
                    // a run of cells ends where the class changes or the piece pinches out
                    if (start >= 0 && (!cell || c != cls || ColumnEmpty(i, j))) {
                        CutRun(result, z, px, py, j, start, i, cls, origin, normal);
                        start = -1;
                    }
                    if (cell && start < 0) { start = i; cls = c; }
                }
            }
            return result;
        }

        /// <summary> closed solid of the piece between the levels j and j+1 over the columns first..last, cut in the plane </summary>
        static void CutRun(GroundSection result, double[][][] z, double[][] px, double[][] py, int j, int first, int last, int cls, Vector3d origin, Vector3d normal)
        {
            int n = last - first + 1;
            var mesh = new DMesh3();
            mesh.EnableTriangleGroups();
            var top = new int[2 * n]; var bottom = new int[2 * n];
            for (int row = 0; row < 2; ++row)
                for (int i = 0; i < n; ++i) {
                    int c = first + i, q = row * n + i;
                    double zb = z[row][c][j], zt = z[row][c][j + 1];
                    bottom[q] = mesh.AppendVertex(new Vector3d(px[row][c], py[row][c], zb));
                    top[q] = zt - zb < MinThicknessM ? bottom[q] : mesh.AppendVertex(new Vector3d(px[row][c], py[row][c], zt));
                }
            void Tri(int a, int b, int c) { if (a != b && b != c && a != c) mesh.AppendTriangle(a, b, c, 0); }
            bool Pinched(int q) => top[q] == bottom[q];
            for (int i = 0; i + 1 < n; ++i) {
                int q00 = i, q10 = i + 1, q01 = n + i, q11 = n + i + 1;
                if (Pinched(q00) && Pinched(q11) && !Pinched(q10) && !Pinched(q01)) {
                    // top and bottom would both run along the pinched diagonal q00-q11 (four triangles on one edge): take the other one
                    Tri(top[q00], top[q10], top[q01]); Tri(bottom[q00], bottom[q01], bottom[q10]);
                    Tri(top[q10], top[q11], top[q01]); Tri(bottom[q10], bottom[q01], bottom[q11]);
                } else {
                    if (!(Pinched(q00) && Pinched(q10) && Pinched(q11))) { Tri(top[q00], top[q10], top[q11]); Tri(bottom[q00], bottom[q11], bottom[q10]); }
                    if (!(Pinched(q00) && Pinched(q11) && Pinched(q01))) { Tri(top[q00], top[q11], top[q01]); Tri(bottom[q00], bottom[q01], bottom[q11]); }
                }
                // side walls of the two rows
                Tri(top[q00], bottom[q00], bottom[q10]); Tri(top[q00], bottom[q10], top[q10]);
                Tri(top[q01], top[q11], bottom[q11]); Tri(top[q01], bottom[q11], bottom[q01]);
            }
            // end walls
            Tri(top[0], top[n], bottom[n]); Tri(top[0], bottom[n], bottom[0]);
            Tri(top[n - 1], bottom[n - 1], bottom[2 * n - 1]); Tri(top[n - 1], bottom[2 * n - 1], top[2 * n - 1]);

            var cut = new SolidPlaneCut(mesh, origin, normal) { ComputeRemoved = false };
            if (!cut.Compute()) {
                ++result.Refused;
                result.Error = cut.Error;
                return;
            }
            var half = cut.Kept;
            var face = new DMesh3();
            var map = new Dictionary<int, int>();
            int Vertex(int v)
            {
                if (!map.TryGetValue(v, out int nv)) map[v] = nv = face.AppendVertex(half.GetVertex(v));
                return nv;
            }
            foreach (int t in half.TriangleIndices()) {
                if (half.GetTriangleGroup(t) != cut.CutGroupID) continue;
                var tv = half.GetTriangle(t);
                face.AppendTriangle(Vertex(tv.a), Vertex(tv.b), Vertex(tv.c));
            }
            if (face.TriangleCount > 0) result.Faces.Add(new Face { Class = cls, Mesh = face });
        }
    }
}
