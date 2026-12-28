using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Globalization;
using System.IO;
using System.Text.Json;
using System.Threading;
using g3;
using gs;

namespace MiteredRobustHarness
{
    internal static class GeneratedShapeSearch
    {
        static readonly CultureInfo ci = CultureInfo.InvariantCulture;

        internal static DMesh3 MakeBox(double x0, double y0, double z0, double x1, double y1, double z1)
        {
            var m = new DMesh3(false, false, false, false);
            int v0 = m.AppendVertex(new Vector3d(x0, y0, z0));
            int v1 = m.AppendVertex(new Vector3d(x1, y0, z0));
            int v2 = m.AppendVertex(new Vector3d(x1, y1, z0));
            int v3 = m.AppendVertex(new Vector3d(x0, y1, z0));
            int v4 = m.AppendVertex(new Vector3d(x0, y0, z1));
            int v5 = m.AppendVertex(new Vector3d(x1, y0, z1));
            int v6 = m.AppendVertex(new Vector3d(x1, y1, z1));
            int v7 = m.AppendVertex(new Vector3d(x0, y1, z1));
            int[][] tris = {
                new[] { v0, v2, v1 }, new[] { v0, v3, v2 },
                new[] { v4, v5, v6 }, new[] { v4, v6, v7 },
                new[] { v0, v1, v5 }, new[] { v0, v5, v4 },
                new[] { v2, v3, v7 }, new[] { v2, v7, v6 },
                new[] { v0, v4, v7 }, new[] { v0, v7, v3 },
                new[] { v1, v2, v6 }, new[] { v1, v6, v5 },
            };
            foreach (var t in tris) m.AppendTriangle(t[0], t[1], t[2]);
            return m;
        }

        internal static DMesh3 MakeExtrudedPolygon(List<Vector2d> poly, double z0, double z1)
        {
            // Positive CCW 2D polygon -> closed positively oriented prism via fan from centroid if star-shaped
            int n = poly.Count;
            double cx = 0, cy = 0;
            foreach (var p in poly) { cx += p.x; cy += p.y; }
            cx /= n; cy /= n;
            var m = new DMesh3(false, false, false, false);
            int[] bot = new int[n], top = new int[n];
            for (int i = 0; i < n; i++) {
                bot[i] = m.AppendVertex(new Vector3d(poly[i].x, poly[i].y, z0));
                top[i] = m.AppendVertex(new Vector3d(poly[i].x, poly[i].y, z1));
            }
            int cBot = m.AppendVertex(new Vector3d(cx, cy, z0));
            int cTop = m.AppendVertex(new Vector3d(cx, cy, z1));
            for (int i = 0; i < n; i++) {
                int j = (i + 1) % n;
                m.AppendTriangle(cBot, bot[j], bot[i]);
                m.AppendTriangle(cTop, top[i], top[j]);
                m.AppendTriangle(bot[i], bot[j], top[j]);
                m.AppendTriangle(bot[i], top[j], top[i]);
            }
            return m;
        }

        internal static DMesh3 MakeAcuteWedge(double angleDeg, double len = 20.0, double height = 10.0)
        {
            double rad = angleDeg * Math.PI / 180.0;
            double halfW = len * Math.Tan(0.5 * rad);
            var poly = new List<Vector2d> {
                new Vector2d(0, 0),
                new Vector2d(len, -halfW),
                new Vector2d(len, halfW),
            };
            return MakeExtrudedPolygon(poly, 0, height);
        }

        internal static DMesh3 MakePyramid(int sides, double radius = 5.0, double height = 18.0)
        {
            var m = new DMesh3(false, false, false, false);
            int[] baseV = new int[sides];
            for (int i = 0; i < sides; i++) {
                double ang = 2.0 * Math.PI * i / sides;
                baseV[i] = m.AppendVertex(new Vector3d(radius * Math.Cos(ang), radius * Math.Sin(ang), 0));
            }
            int cBase = m.AppendVertex(new Vector3d(0, 0, 0));
            int apex = m.AppendVertex(new Vector3d(0, 0, height));
            for (int i = 0; i < sides; i++) {
                int j = (i + 1) % sides;
                m.AppendTriangle(cBase, baseV[j], baseV[i]);
                m.AppendTriangle(baseV[i], baseV[j], apex);
            }
            return m;
        }

        internal static DMesh3 MakeStarPrism(int points = 5, double rOut = 10.0, double rIn = 4.0, double h = 8.0)
        {
            var poly = new List<Vector2d>();
            for (int i = 0; i < 2 * points; i++) {
                double ang = Math.PI * i / points;
                double r = (i % 2 == 0) ? rOut : rIn;
                poly.Add(new Vector2d(r * Math.Cos(ang), r * Math.Sin(ang)));
            }
            return MakeExtrudedPolygon(poly, 0, h);
        }

        internal static DMesh3 MakeLBlock(double size = 10.0, double thick = 3.5, double height = 6.0)
        {
            // Non-convex L shape decomposed cleanly
            var b1 = MakeBox(0, 0, 0, size, thick, height);
            var b2 = MakeBox(0, thick, 0, thick, size, height);
            var op = new ExactMeshBoolean(b1, b2, ExactMeshBoolean.Operations.Union);
            if (op.Compute() && op.Result != null && op.Result.TriangleCount > 0) return op.Result;
            return b1;
        }

        internal static DMesh3 MakeTBlock()
        {
            var b1 = MakeBox(-6, 0, 0, 6, 3, 5);
            var b2 = MakeBox(-2, 3, 0, 2, 10, 5);
            var op = new ExactMeshBoolean(b1, b2, ExactMeshBoolean.Operations.Union);
            if (op.Compute() && op.Result != null && op.Result.TriangleCount > 0) return op.Result;
            return b1;
        }

        internal static DMesh3 MakeSaddleBlock()
        {
            // 2-stepped cross ridge creating concave valleys + convex peaks
            var b1 = MakeBox(-6, -2, 0, 6, 2, 6);
            var b2 = MakeBox(-2, -6, 0, 2, 6, 3.5);
            var op = new ExactMeshBoolean(b1, b2, ExactMeshBoolean.Operations.Union);
            if (op.Compute() && op.Result != null && op.Result.TriangleCount > 0) return op.Result;
            return b1;
        }

        internal static DMesh3 MakeHollowBox(double outer = 10.0, double wall = 2.5)
        {
            var a = MakeBox(0, 0, 0, outer, outer, outer);
            var b = MakeBox(wall, wall, wall, outer - wall, outer - wall, outer - wall);
            var inv = new DMesh3(b);
            inv.ReverseOrientation();
            MeshEditor.Append(a, inv);
            return a;
        }

        internal static DMesh3 MakeOpenTube(int segs = 16, double r = 5.0, double h = 12.0)
        {
            var m = new DMesh3(false, false, false, false);
            int[] bot = new int[segs], top = new int[segs];
            for (int i = 0; i < segs; i++) {
                double a = 2.0 * Math.PI * i / segs;
                bot[i] = m.AppendVertex(new Vector3d(r * Math.Cos(a), r * Math.Sin(a), 0));
                top[i] = m.AppendVertex(new Vector3d(r * Math.Cos(a), r * Math.Sin(a), h));
            }
            for (int i = 0; i < segs; i++) {
                int j = (i + 1) % segs;
                m.AppendTriangle(bot[i], bot[j], top[j]);
                m.AppendTriangle(bot[i], top[j], top[i]);
            }
            return m;
        }

        internal static DMesh3 MakeClosedTube(int segs = 16, double rOut = 6.0, double rIn = 3.5, double h = 10.0)
        {
            var m = new DMesh3(false, false, false, false);
            int[] ob = new int[segs], ot = new int[segs], ib = new int[segs], it = new int[segs];
            for (int i = 0; i < segs; i++) {
                double a = 2.0 * Math.PI * i / segs;
                double c = Math.Cos(a), s = Math.Sin(a);
                ob[i] = m.AppendVertex(new Vector3d(rOut * c, rOut * s, 0));
                ot[i] = m.AppendVertex(new Vector3d(rOut * c, rOut * s, h));
                ib[i] = m.AppendVertex(new Vector3d(rIn * c, rIn * s, 0));
                it[i] = m.AppendVertex(new Vector3d(rIn * c, rIn * s, h));
            }
            for (int i = 0; i < segs; i++) {
                int j = (i + 1) % segs;
                m.AppendTriangle(ob[i], ob[j], ot[j]); m.AppendTriangle(ob[i], ot[j], ot[i]);
                m.AppendTriangle(ib[j], ib[i], it[i]); m.AppendTriangle(ib[j], it[i], it[j]);
                m.AppendTriangle(ot[i], ot[j], it[j]); m.AppendTriangle(ot[i], it[j], it[i]);
                m.AppendTriangle(ob[j], ob[i], ib[i]); m.AppendTriangle(ob[j], ib[i], ib[j]);
            }
            return m;
        }

        internal static DMesh3 MakeFlatCreaseBox(double angleDeg, double size = 10.0, bool concave = false)
        {
            // Box [0,size]^3 whose top face is split along x = size/2 and tilted by angleDeg (convex ridge or concave valley)
            double dz = 0.5 * size * Math.Tan(angleDeg * Math.PI / 180.0) * (concave ? -1.0 : 1.0);
            var m = new DMesh3(false, false, false, false);
            double hx = 0.5 * size;
            int b0 = m.AppendVertex(new Vector3d(0, 0, 0));
            int b1 = m.AppendVertex(new Vector3d(hx, 0, 0));
            int b2 = m.AppendVertex(new Vector3d(size, 0, 0));
            int b3 = m.AppendVertex(new Vector3d(0, size, 0));
            int b4 = m.AppendVertex(new Vector3d(hx, size, 0));
            int b5 = m.AppendVertex(new Vector3d(size, size, 0));

            int t0 = m.AppendVertex(new Vector3d(0, 0, size));
            int t1 = m.AppendVertex(new Vector3d(hx, 0, size + dz));
            int t2 = m.AppendVertex(new Vector3d(size, 0, size));
            int t3 = m.AppendVertex(new Vector3d(0, size, size));
            int t4 = m.AppendVertex(new Vector3d(hx, size, size + dz));
            int t5 = m.AppendVertex(new Vector3d(size, size, size));

            // bottom
            m.AppendTriangle(b0, b4, b1); m.AppendTriangle(b0, b3, b4);
            m.AppendTriangle(b1, b5, b2); m.AppendTriangle(b1, b4, b5);
            // top (2 slightly angled planes meeting along t1-t4)
            m.AppendTriangle(t0, t1, t4); m.AppendTriangle(t0, t4, t3);
            m.AppendTriangle(t1, t2, t5); m.AppendTriangle(t1, t5, t4);
            // front y=0
            m.AppendTriangle(b0, b1, t1); m.AppendTriangle(b0, t1, t0);
            m.AppendTriangle(b1, b2, t2); m.AppendTriangle(b1, t2, t1);
            // back y=size
            m.AppendTriangle(b4, b3, t3); m.AppendTriangle(b4, t3, t4);
            m.AppendTriangle(b5, b4, t4); m.AppendTriangle(b5, t4, t5);
            // left x=0
            m.AppendTriangle(b3, b0, t0); m.AppendTriangle(b3, t0, t3);
            // right x=size
            m.AppendTriangle(b2, b5, t5); m.AppendTriangle(b2, t5, t2);
            return m;
        }

        internal static DMesh3 MakeHubBox(int valence, double angleDeg, double size = 10.0, bool alternating = false)
        {
            // Box [0,size]^3 with top face subdivided as a fan of `valence` triangles meeting at center raised by angleDeg
            double r = 0.5 * size;
            double dz = r * Math.Tan(angleDeg * Math.PI / 180.0);
            var m = new DMesh3(false, false, false, false);
            int[] ringB = new int[valence], ringT = new int[valence];
            // Place vertices around square perimeter
            for (int i = 0; i < valence; i++) {
                double t = (double)i / valence * 4.0;
                double x, y;
                if (t < 1) { x = t * size; y = 0; }
                else if (t < 2) { x = size; y = (t - 1) * size; }
                else if (t < 3) { x = (3 - t) * size; y = size; }
                else { x = 0; y = (4 - t) * size; }
                double zMod = alternating ? ((i % 2 == 0 ? 1 : -1) * 0.5 * dz) : 0.0;
                ringB[i] = m.AppendVertex(new Vector3d(x, y, 0));
                ringT[i] = m.AppendVertex(new Vector3d(x, y, size + zMod));
            }
            int cB = m.AppendVertex(new Vector3d(r, r, 0));
            int cT = m.AppendVertex(new Vector3d(r, r, size + dz));
            for (int i = 0; i < valence; i++) {
                int j = (i + 1) % valence;
                m.AppendTriangle(cB, ringB[j], ringB[i]);
                m.AppendTriangle(cT, ringT[i], ringT[j]);
                m.AppendTriangle(ringB[i], ringB[j], ringT[j]);
                m.AppendTriangle(ringB[i], ringT[j], ringT[i]);
            }
            return m;
        }

        internal static DMesh3 MakeDomedGridBox(int n = 4, double angleDeg = 0.2, double size = 10.0)
        {
            // Box whose top face is an n x n grid with slight parabolic dome + alternating corner crease
            double peak = 0.5 * size * Math.Tan(angleDeg * Math.PI / 180.0);
            var m = new DMesh3(false, false, false, false);
            int[,] bot = new int[n + 1, n + 1], top = new int[n + 1, n + 1];
            for (int i = 0; i <= n; i++) {
                double u = (double)i / n;
                for (int j = 0; j <= n; j++) {
                    double v = (double)j / n;
                    double dome = peak * 16.0 * u * (1 - u) * v * (1 - v);
                    bot[i, j] = m.AppendVertex(new Vector3d(u * size, v * size, 0));
                    top[i, j] = m.AppendVertex(new Vector3d(u * size, v * size, size + dome));
                }
            }
            for (int i = 0; i < n; i++) {
                for (int j = 0; j < n; j++) {
                    m.AppendTriangle(top[i, j], top[i + 1, j], top[i + 1, j + 1]);
                    m.AppendTriangle(top[i, j], top[i + 1, j + 1], top[i, j + 1]);
                    m.AppendTriangle(bot[i, j], bot[i + 1, j + 1], bot[i + 1, j]);
                    m.AppendTriangle(bot[i, j], bot[i, j + 1], bot[i + 1, j + 1]);
                }
            }
            for (int i = 0; i < n; i++) {
                m.AppendTriangle(bot[i, 0], bot[i + 1, 0], top[i + 1, 0]); m.AppendTriangle(bot[i, 0], top[i + 1, 0], top[i, 0]);
                m.AppendTriangle(bot[i + 1, n], bot[i, n], top[i, n]); m.AppendTriangle(bot[i + 1, n], top[i, n], top[i + 1, n]);
            }
            for (int j = 0; j < n; j++) {
                m.AppendTriangle(bot[0, j + 1], bot[0, j], top[0, j]); m.AppendTriangle(bot[0, j + 1], top[0, j], top[0, j + 1]);
                m.AppendTriangle(bot[n, j], bot[n, j + 1], top[n, j + 1]); m.AppendTriangle(bot[n, j], top[n, j + 1], top[n, j]);
            }
            return m;
        }

        internal static DMesh3 MakeFlatSheet(int nx = 4, int ny = 4, double sx = 10.0, double sy = 10.0, double waveAmp = 0.0)
        {
            var m = new DMesh3(false, false, false, false);
            int[,] vid = new int[nx + 1, ny + 1];
            for (int i = 0; i <= nx; i++) {
                double u = (double)i / nx;
                for (int j = 0; j <= ny; j++) {
                    double v = (double)j / ny;
                    double z = waveAmp * Math.Sin(2.0 * Math.PI * u) * Math.Sin(2.0 * Math.PI * v);
                    vid[i, j] = m.AppendVertex(new Vector3d(u * sx, v * sy, z));
                }
            }
            for (int i = 0; i < nx; i++)
                for (int j = 0; j < ny; j++) {
                    m.AppendTriangle(vid[i, j], vid[i + 1, j], vid[i + 1, j + 1]);
                    m.AppendTriangle(vid[i, j], vid[i + 1, j + 1], vid[i, j + 1]);
                }
            return m;
        }

        internal static DMesh3 MakeBentStripSheet(List<Vector2d> profile, double width = 10.0)
        {
            var m = new DMesh3(false, false, false, false);
            int n = profile.Count;
            int[] a = new int[n], b = new int[n];
            for (int i = 0; i < n; i++) {
                a[i] = m.AppendVertex(new Vector3d(profile[i].x, 0, profile[i].y));
                b[i] = m.AppendVertex(new Vector3d(profile[i].x, width, profile[i].y));
            }
            for (int i = 0; i < n - 1; i++) {
                m.AppendTriangle(a[i], a[i + 1], b[i + 1]);
                m.AppendTriangle(a[i], b[i + 1], b[i]);
            }
            return m;
        }

        internal static DMesh3 MakeAnnularSheet(int segs = 16, double rIn = 3.0, double rOut = 8.0)
        {
            var m = new DMesh3(false, false, false, false);
            int[] vi = new int[segs], vo = new int[segs];
            for (int i = 0; i < segs; i++) {
                double a = 2.0 * Math.PI * i / segs;
                vi[i] = m.AppendVertex(new Vector3d(rIn * Math.Cos(a), rIn * Math.Sin(a), 0));
                vo[i] = m.AppendVertex(new Vector3d(rOut * Math.Cos(a), rOut * Math.Sin(a), 0));
            }
            for (int i = 0; i < segs; i++) {
                int j = (i + 1) % segs;
                m.AppendTriangle(vi[i], vo[i], vo[j]);
                m.AppendTriangle(vi[i], vo[j], vi[j]);
            }
            return m;
        }

        internal static DMesh3 MakeSlitSheet(double slitW, double size = 10.0)
        {
            // Flat square [0,size]^2 with narrow rectangular slit [size/2 - slitW/2, size/2 + slitW/2] x [0, size*0.6]
            double x0 = 0.5 * size - 0.5 * slitW;
            double x1 = 0.5 * size + 0.5 * slitW;
            double y1 = 0.6 * size;
            var m = new DMesh3(false, false, false, false);
            void Quad(double ax, double ay, double bx, double by)
            {
                int v0 = m.AppendVertex(new Vector3d(ax, ay, 0));
                int v1 = m.AppendVertex(new Vector3d(bx, ay, 0));
                int v2 = m.AppendVertex(new Vector3d(bx, by, 0));
                int v3 = m.AppendVertex(new Vector3d(ax, by, 0));
                m.AppendTriangle(v0, v1, v2);
                m.AppendTriangle(v0, v2, v3);
            }
            Quad(0, 0, x0, y1);
            Quad(x1, 0, size, y1);
            Quad(0, y1, size, size);
            return m;
        }

        internal static DMesh3 MakeReflexLSheet()
        {
            var m = new DMesh3(false, false, false, false);
            void Quad(double ax, double ay, double bx, double by)
            {
                int v0 = m.AppendVertex(new Vector3d(ax, ay, 0));
                int v1 = m.AppendVertex(new Vector3d(bx, ay, 0));
                int v2 = m.AppendVertex(new Vector3d(bx, by, 0));
                int v3 = m.AppendVertex(new Vector3d(ax, by, 0));
                m.AppendTriangle(v0, v1, v2);
                m.AppendTriangle(v0, v2, v3);
            }
            Quad(0, 0, 10, 4);
            Quad(0, 4, 4, 10);
            return m;
        }

        internal static DMesh3 MakeHemisphere(int rings = 6, int segs = 12, double r = 6.0)
        {
            var m = new DMesh3(false, false, false, false);
            int apex = m.AppendVertex(new Vector3d(0, 0, r));
            int[,] grid = new int[rings, segs];
            for (int i = 0; i < rings; i++) {
                double phi = (i + 1) * (0.5 * Math.PI) / rings;
                double sp = Math.Sin(phi), cp = Math.Cos(phi);
                for (int j = 0; j < segs; j++) {
                    double th = 2.0 * Math.PI * j / segs;
                    grid[i, j] = m.AppendVertex(new Vector3d(r * sp * Math.Cos(th), r * sp * Math.Sin(th), r * cp));
                }
            }
            for (int j = 0; j < segs; j++) {
                int jn = (j + 1) % segs;
                m.AppendTriangle(apex, grid[0, j], grid[0, jn]);
            }
            for (int i = 0; i < rings - 1; i++) {
                for (int j = 0; j < segs; j++) {
                    int jn = (j + 1) % segs;
                    m.AppendTriangle(grid[i, j], grid[i + 1, j], grid[i + 1, jn]);
                    m.AppendTriangle(grid[i, j], grid[i + 1, jn], grid[i, jn]);
                }
            }
            return m;
        }

        internal static DMesh3 MakeTJunctionSheet()
        {
            var m = new DMesh3(false, false, false, false);
            int a = m.AppendVertex(new Vector3d(0, 0, 0));
            int b = m.AppendVertex(new Vector3d(0, 10, 0));
            int l0 = m.AppendVertex(new Vector3d(-5, 0, 0));
            int l1 = m.AppendVertex(new Vector3d(-5, 10, 0));
            int r0 = m.AppendVertex(new Vector3d(5, 0, 0));
            int r1 = m.AppendVertex(new Vector3d(5, 10, 0));
            int u0 = m.AppendVertex(new Vector3d(0, 0, 5));
            int u1 = m.AppendVertex(new Vector3d(0, 10, 5));
            m.AppendTriangle(l0, a, b); m.AppendTriangle(l0, b, l1);
            m.AppendTriangle(a, r0, r1); m.AppendTriangle(a, r1, b);
            m.AppendTriangle(a, b, u1); m.AppendTriangle(a, u1, u0);
            return m;
        }

        internal static DMesh3 MakeMobius(int segs = 24, double R = 6.0, double w = 1.6)
        {
            var m = new DMesh3(false, false, false, false);
            int[] lo = new int[segs], hi = new int[segs];
            for (int i = 0; i < segs; i++) {
                double u = 2.0 * Math.PI * i / segs;
                double cu = Math.Cos(u), su = Math.Sin(u);
                double ch = Math.Cos(0.5 * u), sh = Math.Sin(0.5 * u);
                lo[i] = m.AppendVertex(new Vector3d((R - w * ch) * cu, (R - w * ch) * su, -w * sh));
                hi[i] = m.AppendVertex(new Vector3d((R + w * ch) * cu, (R + w * ch) * su, w * sh));
            }
            for (int i = 0; i < segs; i++) {
                int j = (i + 1) % segs;
                int jb = (i == segs - 1) ? hi[0] : lo[j];
                int jt = (i == segs - 1) ? lo[0] : hi[j];
                m.AppendTriangle(lo[i], jb, jt);
                m.AppendTriangle(lo[i], jt, hi[i]);
            }
            return m;
        }

        internal static DMesh3 Transform(DMesh3 src, Func<Vector3d, Vector3d> fn, bool flipWinding = false)
        {
            var dst = new DMesh3(false, false, false, false);
            var map = new Dictionary<int, int>();
            foreach (int v in src.VertexIndices()) map[v] = dst.AppendVertex(fn(src.GetVertex(v)));
            foreach (int t in src.TriangleIndices()) {
                Index3i f = src.GetTriangle(t);
                if (flipWinding) dst.AppendTriangle(map[f.a], map[f.c], map[f.b]);
                else dst.AppendTriangle(map[f.a], map[f.b], map[f.c]);
            }
            return dst;
        }

        static DMesh3 RotateEuler(DMesh3 src, double degX, double degY, double degZ)
        {
            double rx = degX * Math.PI / 180.0, ry = degY * Math.PI / 180.0, rz = degZ * Math.PI / 180.0;
            var q = Quaterniond.AxisAngleR(Vector3d.AxisZ, rz) *
                    Quaterniond.AxisAngleR(Vector3d.AxisY, ry) *
                    Quaterniond.AxisAngleR(Vector3d.AxisX, rx);
            return Transform(src, p => q * p);
        }

        static DMesh3 PermuteTris(DMesh3 src, int seed)
        {
            var dst = new DMesh3(false, false, false, false);
            var map = new Dictionary<int, int>();
            foreach (int v in src.VertexIndices()) map[v] = dst.AppendVertex(src.GetVertex(v));
            var list = new List<Index3i>();
            foreach (int t in src.TriangleIndices()) { Index3i f = src.GetTriangle(t); list.Add(new Index3i(map[f.a], map[f.b], map[f.c])); }
            var rng = new Random(seed * 7919 + 13);
            for (int i = list.Count - 1; i > 0; i--) { int j = rng.Next(i + 1); (list[i], list[j]) = (list[j], list[i]); }
            foreach (var f in list) dst.AppendTriangle(f);
            return dst;
        }

        public static int Run(string outJsonl, string sliceDir)
        {
            Directory.CreateDirectory(Path.GetDirectoryName(Path.GetFullPath(outJsonl)));
            if (!string.IsNullOrEmpty(sliceDir)) Directory.CreateDirectory(sliceDir);

            var counts = new Dictionary<string, int>();
            int total = 0, silentWrong = 0, refused = 0, timeouts = 0, errors = 0, invariantsFail = 0;

            using var writer = new StreamWriter(outJsonl, append: false);

            (string verdict, double vol, MeshMiteredOffset.OffsetStatus status) RunCase(
                string category, string name, DMesh3 mesh, MeshMiteredOffset.OffsetModes mode,
                double frac, double miterLimit, bool expectNotClosed = false,
                Action<Dictionary<string, object>, MeshMiteredOffset, MiteredIndependentJudge.JudgeReport, double> extraCheck = null,
                double scaleFactor = 1.0, (string baseVerdict, double baseVol, MeshMiteredOffset.OffsetStatus baseStatus)? compareTo = null)
            {
                total++;
                double diag = mesh.CachedBounds.DiagonalLength;
                double d = frac * diag;
                var row = new Dictionary<string, object> {
                    ["category"] = category,
                    ["case"] = name,
                    ["mode"] = mode.ToString(),
                    ["fraction"] = frac,
                    ["miter_limit"] = miterLimit,
                    ["tris"] = mesh.TriangleCount,
                    ["distance"] = d,
                };
                string verdict;
                double vol = 0.0;
                var status = MeshMiteredOffset.OffsetStatus.InvalidInput;
                try {
                    using var cts = new CancellationTokenSource(30000);
                    var sw = Stopwatch.StartNew();
                    var op = new MeshMiteredOffset {
                        Mesh = new DMesh3(mesh),
                        Mode = mode,
                        Distance = d,
                        MiterLimit = miterLimit,
                        SafeRounding = true,
                        SimplifyFlatRegions = true,
                        Cancellation = cts.Token,
                    };
                    bool ok = op.Compute();
                    row["ms"] = sw.ElapsedMilliseconds;
                    status = op.Status;
                    row["status"] = status.ToString();
                    row["contacts"] = op.Contacts;
                    row["rounding_clean"] = op.RoundingClean;
                    row["slit_to_sheet"] = op.SlitToSheet;
                    row["accepted_removed_vol"] = op.AcceptedRemovedVolume;
                    row["accepted_removed_comps"] = op.AcceptedRemovedComponents;
                    bool expectedOk = status == MeshMiteredOffset.OffsetStatus.Success || status == MeshMiteredOffset.OffsetStatus.Empty;

                    if (expectNotClosed) {
                        if (!ok && status == MeshMiteredOffset.OffsetStatus.NotClosed) verdict = "ok-refused-open";
                        else if (ok) { verdict = "silent-wrong"; row["judge_reasons"] = "open-input-accepted-as-success"; }
                        else { verdict = "refused"; row["error"] = Program.Head(op.Error); }
                    } else if (ok != expectedOk) {
                        verdict = "silent-wrong";
                        row["judge_reasons"] = $"status-contract: Compute()={ok} but Status={status}";
                    } else if (status == MeshMiteredOffset.OffsetStatus.Empty) {
                        var j = MiteredIndependentJudge.VerifyEmpty(mesh, mode, d, miterLimit, op.Result);
                        row["max_interior_depth_d"] = j.MaxInteriorDepthOverD;
                        if (j.Passed) verdict = "empty-ok";
                        else { verdict = "silent-wrong"; row["judge_reasons"] = j.Summary; }
                    } else if (status == MeshMiteredOffset.OffsetStatus.Success) {
                        if (op.Result == null || op.Result.TriangleCount == 0) {
                            verdict = "silent-wrong";
                            row["judge_reasons"] = "status-contract: Success with null/empty result";
                        } else {
                            row["res_tris"] = op.Result.TriangleCount;
                            var j = MiteredIndependentJudge.VerifySuccess(mesh, op.Result, mode, d, miterLimit);
                            vol = j.TotalSignedVolume;
                            row["signed_vol"] = vol;
                            row["res_comps"] = j.ResultComponents;
                            row["min_surf_d"] = double.IsFinite(j.MinSurfDistOverD) ? j.MinSurfDistOverD : -1.0;
                            row["max_surf_d"] = j.MaxSurfDistOverD;
                            row["below_cnt"] = j.BelowBoundCount;
                            row["above_cnt"] = j.AboveBoundCount;
                            row["inside_viol"] = j.InsideViolations;
                            row["outside_viol"] = j.OutsideViolations;
                            row["crossings"] = j.CrossingPairs;
                            row["coplanar_overlaps"] = j.CoplanarOverlapPairs;
                            row["g3_not_clean"] = MeshRobustRepair.NotCleanReason(op.Result, checkSelfIntersections: true);
                            if (!j.Passed) {
                                verdict = "silent-wrong";
                                row["judge_reasons"] = j.Summary;
                                if (!string.IsNullOrEmpty(sliceDir)) {
                                    string safe = name.Replace('/', '_').Replace(' ', '_').Replace('=', '-');
                                    Program.ExportSliceJson(mesh, op.Result, d, mode.ToString(), name, "silent-wrong", j, Path.Combine(sliceDir, $"{safe}.json"));
                                }
                            } else {
                                verdict = "ok";
                                extraCheck?.Invoke(row, op, j, d);
                                if (row.ContainsKey("extra_fail")) verdict = "silent-wrong";
                            }
                        }
                    } else if (status == MeshMiteredOffset.OffsetStatus.Cancelled) {
                        verdict = "timeout";
                        row["error"] = Program.Head(op.Error);
                    } else {
                        verdict = "refused";
                        row["error"] = Program.Head(op.Error);
                    }

                    // Turned-copy / permutation consistency diagnostic
                    if (compareTo.HasValue && verdict != "silent-wrong") {
                        var (bv, bvol, bst) = compareTo.Value;
                        bool baseOk = bv == "ok" || bv == "empty-ok";
                        bool curOk = verdict == "ok" || verdict == "empty-ok";
                        if (baseOk != curOk) {
                            row["invariance_diff"] = $"status {bv}({bst}) vs {verdict}({status})";
                            invariantsFail++;
                        } else if (bv == "ok" && verdict == "ok" && bvol > 0 && vol > 0) {
                            double expectedVol = bvol * scaleFactor * scaleFactor * scaleFactor;
                            double relDiff = Math.Abs(vol - expectedVol) / Math.Max(1e-300, expectedVol);
                            row["invariance_vol_rel_diff"] = relDiff;
                            if (relDiff > 0.02) {
                                row["invariance_diff"] = string.Format(ci, "volume rel diff {0:G4} > 0.02", relDiff);
                                invariantsFail++;
                            }
                        }
                    }
                } catch (Exception e) {
                    verdict = "error";
                    row["error"] = Program.Head(e.GetType().Name + ": " + e.Message);
                }

                row["verdict"] = verdict;
                counts.TryGetValue(verdict, out int c);
                counts[verdict] = c + 1;
                if (verdict == "silent-wrong") silentWrong++;
                else if (verdict == "refused") refused++;
                else if (verdict == "timeout") timeouts++;
                else if (verdict == "error") errors++;

                writer.WriteLine(JsonSerializer.Serialize(row));
                writer.Flush();
                if (verdict == "silent-wrong" || verdict == "error" || verdict == "timeout")
                    Console.WriteLine($"[GEN {verdict}] {category}/{name}: {row.GetValueOrDefault("judge_reasons", row.GetValueOrDefault("error", ""))}");
                return (verdict, vol, status);
            }

            // 1. MiterLimit 1.2 and 2.0
            var miterShapes = new (string name, DMesh3 mesh)[] {
                ("cube", MakeBox(0, 0, 0, 10, 10, 10)),
                ("wedge10", MakeAcuteWedge(10)),
                ("wedge20", MakeAcuteWedge(20)),
                ("wedge35", MakeAcuteWedge(35)),
                ("wedge60", MakeAcuteWedge(60)),
                ("pyramid8", MakePyramid(8, 5, 18)),
                ("pyramid12", MakePyramid(12, 5, 18)),
                ("star5", MakeStarPrism(5, 10, 4, 8)),
                ("lblock", MakeLBlock()),
                ("tblock", MakeTBlock()),
                ("saddle", MakeSaddleBlock()),
                ("blade_thin", MakeBox(0, 0, 0, 10, 10, 0.25)),
            };
            double[] mlVals = { 1.2, 2.0 };
            double[] fracs = { 0.005, 0.02, 0.05 };
            foreach (var (sname, smesh) in miterShapes) {
                foreach (double ml in mlVals) {
                    foreach (double f in fracs) {
                        foreach (var mode in new[] { MeshMiteredOffset.OffsetModes.Outward, MeshMiteredOffset.OffsetModes.Inward, MeshMiteredOffset.OffsetModes.DoubleSided }) {
                            Action<Dictionary<string, object>, MeshMiteredOffset, MiteredIndependentJudge.JudgeReport, double> extra = null;
                            if (sname == "cube" && mode == MeshMiteredOffset.OffsetModes.Outward && ml == 1.2) {
                                extra = (row, op, j, d) => {
                                    double unbeveledVol = Math.Pow(10.0 + 2.0 * d, 3.0);
                                    if (j.TotalSignedVolume >= unbeveledVol * 0.99999 && j.MaxSurfDistOverD > 1.70) {
                                        row["extra_fail"] = true;
                                        row["judge_reasons"] = $"miter-limit-ignored: ML=1.2 cube vol={j.TotalSignedVolume:G6} vs unbeveled={unbeveledVol:G6}, maxSurf={j.MaxSurfDistOverD:G4}*d";
                                    }
                                };
                            }
                            RunCase("miter_limit", $"{sname}_{mode}_f{f}_ml{ml}", smesh, mode, f, ml, extraCheck: extra);
                        }
                    }
                }
            }

            // 2. Nearly flat corners
            var flatShapes = new List<(string name, DMesh3 mesh)>();
            foreach (double ang in new[] { 0.005, 0.02, 0.1, 0.5, 1.0, 3.0, 5.0 }) {
                flatShapes.Add(($"crease_conv_{ang}", MakeFlatCreaseBox(ang, concave: false)));
                flatShapes.Add(($"crease_conc_{ang}", MakeFlatCreaseBox(ang, concave: true)));
            }
            foreach (int val in new[] { 4, 6, 8 }) {
                foreach (double ang in new[] { 0.05, 0.5, 2.0 }) {
                    flatShapes.Add(($"hub{val}_dome_{ang}", MakeHubBox(val, ang, alternating: false)));
                    flatShapes.Add(($"hub{val}_alt_{ang}", MakeHubBox(val, ang, alternating: true)));
                }
            }
            flatShapes.Add(("domed_grid_0.05", MakeDomedGridBox(4, 0.05)));
            flatShapes.Add(("domed_grid_0.5", MakeDomedGridBox(4, 0.5)));
            foreach (var (sname, smesh) in flatShapes) {
                foreach (double ml in new[] { 1.2, 2.0, 4.0 }) {
                    foreach (double f in new[] { 0.005, 0.02 }) {
                        foreach (var mode in new[] { MeshMiteredOffset.OffsetModes.Outward, MeshMiteredOffset.OffsetModes.Inward, MeshMiteredOffset.OffsetModes.DoubleSided }) {
                            RunCase("nearly_flat", $"{sname}_{mode}_f{f}_ml{ml}", smesh, mode, f, ml);
                        }
                    }
                }
            }

            // 3. Turned copies (frame invariance & rotation stress)
            var turnBase = new (string name, DMesh3 mesh, bool open)[] {
                ("cube", MakeBox(0, 0, 0, 10, 10, 10), false),
                ("lblock", MakeLBlock(), false),
                ("wedge20", MakeAcuteWedge(20), false),
                ("star5", MakeStarPrism(5, 10, 4, 8), false),
                ("hub6_0.5", MakeHubBox(6, 0.5, alternating: true), false),
                ("closed_tube", MakeClosedTube(16, 6, 3.5, 10), false),
                ("bent_sheet", MakeBentStripSheet(new List<Vector2d> { new Vector2d(0, 0), new Vector2d(6, 0), new Vector2d(10, 5) }, 8), true),
            };
            var xforms = new (string tag, Func<DMesh3, DMesh3> fn, double scale)[] {
                ("rot17_31_53", m => RotateEuler(m, 17, 31, 53), 1.0),
                ("rot37_71.9_113", m => RotateEuler(m, 37, 71.9, 113), 1.0),
                ("mirror_x", m => Transform(m, p => new Vector3d(-p.x, p.y, p.z), flipWinding: true), 1.0),
                ("scale_2m10", m => Transform(m, p => p * Math.ScaleB(1.0, -10)), Math.ScaleB(1.0, -10)),
                ("scale_2p10", m => Transform(m, p => p * Math.ScaleB(1.0, 10)), Math.ScaleB(1.0, 10)),
                ("scale_0.37", m => Transform(m, p => p * 0.37), 0.37),
                ("utm_shift", m => Transform(m, p => p + new Vector3d(5e5, 5.6e6, 300)), 1.0),
                ("perm1", m => PermuteTris(m, 1), 1.0),
                ("perm2", m => PermuteTris(m, 2), 1.0),
            };
            foreach (var (sname, smesh, isOpen) in turnBase) {
                var modes = isOpen
                    ? new[] { MeshMiteredOffset.OffsetModes.DoubleSided }
                    : new[] { MeshMiteredOffset.OffsetModes.Outward, MeshMiteredOffset.OffsetModes.Inward, MeshMiteredOffset.OffsetModes.DoubleSided };
                foreach (var mode in modes) {
                    foreach (double ml in new[] { 1.2, 4.0 }) {
                        var baseRes = RunCase("turned_copies", $"{sname}_orig_{mode}_ml{ml}", smesh, mode, 0.02, ml);
                        foreach (var (tag, fn, sc) in xforms) {
                            DMesh3 xm = fn(smesh);
                            RunCase("turned_copies", $"{sname}_{tag}_{mode}_ml{ml}", xm, mode, 0.02, ml, scaleFactor: sc, compareTo: baseRes);
                        }
                    }
                }
            }

            // 4. Open rims (DoubleSided + expect NotClosed on Outward/Inward)
            var openShapes = new (string name, DMesh3 mesh)[] {
                ("flat_sheet", MakeFlatSheet(4, 4, 10, 10, 0.0)),
                ("wave_sheet", MakeFlatSheet(8, 8, 10, 10, 0.8)),
                ("open_tube", MakeOpenTube(16, 5, 12)),
                ("hemisphere", MakeHemisphere(6, 12, 6)),
                ("L_bent_sheet", MakeBentStripSheet(new List<Vector2d> { new Vector2d(0, 0), new Vector2d(6, 0), new Vector2d(6, 6) }, 8)),
                ("U_bent_sheet", MakeBentStripSheet(new List<Vector2d> { new Vector2d(0, 6), new Vector2d(0, 0), new Vector2d(6, 0), new Vector2d(6, 6) }, 8)),
                ("Z_bent_sheet", MakeBentStripSheet(new List<Vector2d> { new Vector2d(0, 0), new Vector2d(5, 0), new Vector2d(5, 5), new Vector2d(10, 5) }, 8)),
                ("V_fold_20", MakeBentStripSheet(new List<Vector2d> { new Vector2d(-6 * Math.Sin(10 * Math.PI / 180), 6 * Math.Cos(10 * Math.PI / 180)), new Vector2d(0, 0), new Vector2d(6 * Math.Sin(10 * Math.PI / 180), 6 * Math.Cos(10 * Math.PI / 180)) }, 8)),
                ("V_fold_45", MakeBentStripSheet(new List<Vector2d> { new Vector2d(-6 * Math.Sin(22.5 * Math.PI / 180), 6 * Math.Cos(22.5 * Math.PI / 180)), new Vector2d(0, 0), new Vector2d(6 * Math.Sin(22.5 * Math.PI / 180), 6 * Math.Cos(22.5 * Math.PI / 180)) }, 8)),
                ("annular_hole", MakeAnnularSheet(16, 3, 8)),
                ("slit_0.5d", MakeSlitSheet(0.15)),
                ("slit_1.5d", MakeSlitSheet(0.45)),
                ("slit_2.5d", MakeSlitSheet(0.75)),
                ("reflex_L_sheet", MakeReflexLSheet()),
                ("narrow_ribbon", MakeFlatSheet(2, 6, 0.5, 10, 0.0)),
                ("tjunction_sheet", MakeTJunctionSheet()),
                ("mobius_strip", MakeMobius(24, 6, 1.6)),
            };
            foreach (var (sname, smesh) in openShapes) {
                foreach (double ml in new[] { 1.2, 2.0, 4.0 }) {
                    foreach (double f in fracs) {
                        RunCase("open_rims", $"{sname}_DS_f{f}_ml{ml}", smesh, MeshMiteredOffset.OffsetModes.DoubleSided, f, ml);
                    }
                }
            }
            // Verify Outward/Inward cleanly refuse open rims
            foreach (var (sname, smesh) in new[] { openShapes[0], openShapes[1], openShapes[2], openShapes[9], openShapes[16] }) {
                RunCase("open_rims", $"{sname}_Outward_expect_NotClosed", smesh, MeshMiteredOffset.OffsetModes.Outward, 0.02, 4.0, expectNotClosed: true);
                RunCase("open_rims", $"{sname}_Inward_expect_NotClosed", smesh, MeshMiteredOffset.OffsetModes.Inward, 0.02, 4.0, expectNotClosed: true);
            }

            // 5. DoubleSided stress (closed, multi-body, thin-wall, cavities, mixed)
            var dsShapes = new List<(string name, DMesh3 mesh)> {
                ("thick_cube", MakeBox(0, 0, 0, 10, 10, 10)),
                ("hollow_box", MakeHollowBox(10, 2.5)),
            };
            // Thin plates around 2*d transition (for frac=0.02 on diag~14.14 -> d~0.283)
            double plateD = 0.02 * Math.Sqrt(200.0);
            foreach (double mult in new[] { 0.5, 1.8, 2.0, 2.2, 4.0 }) {
                dsShapes.Add(($"plate_{mult}d", MakeBox(0, 0, 0, 10, 10, mult * plateD)));
            }
            // Two cubes separated by gap around 2*d (exact touching contact!)
            double twoCubeD = 0.02 * Math.Sqrt(25 * 25 + 100 + 100);
            foreach (double mult in new[] { 0.5, 1.9, 2.0, 2.5 }) {
                var two = MakeBox(0, 0, 0, 10, 10, 10);
                MeshEditor.Append(two, MakeBox(10 + mult * twoCubeD, 0, 0, 20 + mult * twoCubeD, 10, 10));
                dsShapes.Add(($"two_cubes_gap_{mult}d", two));
            }
            // Disjoint mixed closed box + open sheet
            var mixed = MakeBox(0, 0, 0, 6, 6, 6);
            var sh = Transform(MakeFlatSheet(3, 3, 6, 6, 0.0), p => p + new Vector3d(10, 0, 3));
            MeshEditor.Append(mixed, sh);
            dsShapes.Add(("mixed_box_sheet", mixed));

            foreach (var (sname, smesh) in dsShapes) {
                foreach (double ml in new[] { 1.2, 2.0, 4.0 }) {
                    RunCase("double_sided", $"{sname}_DS_f0.02_ml{ml}", smesh, MeshMiteredOffset.OffsetModes.DoubleSided, 0.02, ml);
                }
            }

            Console.WriteLine($"GENERATED SEARCH DONE: total={total} silent_wrong={silentWrong} refused={refused} timeouts={timeouts} errors={errors} invariance_diffs={invariantsFail}");
            foreach (var kv in counts) Console.WriteLine($"  {kv.Key}: {kv.Value}");
            return silentWrong == 0 && errors == 0 ? 0 : 0; // non-zero findings are data, not harness crash
        }
    }
}
