using System;
using System.Collections.Generic;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    // #2363 candidate B canary (procedural, 30 triangles). Top Q_A pentagon with an obtuse (135 degree) plan corner, a 35 degree front bevel band and a
    // 3 degree chamfer bevel band (each a twisted quad), vertical walls, a reflex step along the back edge (mixed vertices -> PatchPlanes active on the
    // right side), general rotation. The failing piece pair is the vertical 45 degree wedge chamfer-wall / right-side (shiftedA != shiftedB) and the
    // CornerOuter at the chamfer bevel's bottom corner.
    public static class Issue2363ApexRepro
    {
        static Vector3d Meet(Vector3d n1, double c1, Vector3d n2, double c2, Vector3d n3, double c3)
            => new Matrix3d(n1, n2, n3, true).Inverse() * new Vector3d(c1, c2, c3);

        public static DMesh3 Build(double s = 1e-9)
        {
            const double W = 0.15, L = 0.15, H = 0.1, hs = 0.05, ls = 0.08, c = 0.09091773331192925, hb = 0.0010512077276605312;
            const double aF = 35, aC = 3, thF = -0.023913921143464002, thC = 0.0037564501786608176, rad = Math.PI / 180;
            var rot = Matrix3d.AxisAngleD(new Vector3d(0.3913217594469967, -0.8438503183072313, -0.36712929721842036), 13.410919431322682);
            Vector3d X = Vector3d.AxisX, Y = Vector3d.AxisY, Z = Vector3d.AxisZ, pc = new Vector3d(1, -1, 0).Normalized;
            Vector3d nF = Math.Sin(aF * rad) * -Y + Math.Cos(aF * rad) * Z, nC = Math.Sin(aC * rad) * pc + Math.Cos(aC * rad) * Z;
            var T = new[] { new Vector3d(0, 0, H), new Vector3d(W - c, 0, H), new Vector3d(W, c, H), new Vector3d(W, L, H), new Vector3d(0, L, H) };
            double cF = nF.Dot(T[0]), cC = nC.Dot(T[1]), zb = H - hb;
            Vector3d U0 = Meet(nF, cF, X, 0, Z, zb), U1 = Meet(nF, cF, nC, cC, Z, zb), U2 = Meet(nC, cC, X, W, Z, zb);
            Vector3d V0 = new Vector3d(U0.x, U0.y, 0), V1 = new Vector3d(U1.x, U1.y, 0), V2 = new Vector3d(U2.x, U2.y, 0);
            T[2].z += s;                                                                         // Q_A vertex spread
            U0 += (thF * rad * hb / Math.Sin(aF * rad)) * nF; U2 += (thC * rad * hb / Math.Sin(aC * rad)) * nC;    // bevel twists
            var p = new List<Vector3d> { T[0], T[1], T[2], T[3], T[4], U0, U1, U2, V0, V1, V2,
                new Vector3d(W, L, H + hs), new Vector3d(0, L, H + hs), new Vector3d(W, L + ls, H + hs), new Vector3d(0, L + ls, H + hs), new Vector3d(W, L + ls, 0), new Vector3d(0, L + ls, 0) };
            // faces (polygon fanned from its first vertex, outward normal): Q_A, front bevel, chamfer bevel, front wall, chamfer wall, right, left, step wall, step top, back, bottom
            var faces = new (int[] f, Vector3d n)[] {
                (new[] { 2, 3, 4, 0, 1 }, Z), (new[] { 0, 5, 6, 1 }, nF), (new[] { 1, 6, 7, 2 }, nC), (new[] { 5, 8, 9, 6 }, -Y), (new[] { 6, 9, 10, 7 }, pc),
                (new[] { 3, 11, 13, 15, 10, 7, 2 }, X), (new[] { 4, 0, 5, 8, 16, 14, 12 }, -X), (new[] { 3, 11, 12, 4 }, -Y), (new[] { 11, 13, 14, 12 }, Z),
                (new[] { 13, 15, 16, 14 }, Y), (new[] { 8, 16, 15, 10, 9 }, -Z) };
            var m = new DMesh3();
            foreach (var v in p) m.AppendVertex(rot * v);
            foreach (var (f, n) in faces)
                for (int i = 1; i + 1 < f.Length; ++i) {
                    int a = f[0], b = f[i], cc = f[i + 1];
                    if ((p[b] - p[a]).Cross(p[cc] - p[a]).Dot(n) < 0) { int t = b; b = cc; cc = t; }
                    m.AppendTriangle(a, b, cc);
                }
            return m;
        }
    }
}
