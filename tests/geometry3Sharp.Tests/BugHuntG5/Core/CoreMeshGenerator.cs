using System;
using System.Collections.Generic;
using g3;
using BugHuntG5.CoreChecker;

namespace g3.Tests.BugHuntG5.Core
{
    public static class CoreMeshGenerator
    {
        public static RawMesh ToRawMesh(DMesh3 mesh)
        {
            if (mesh == null || mesh.TriangleCount == 0)
                return new RawMesh(new double[0], new int[0]);
            var vidMap = new Dictionary<int, int>(mesh.VertexCount);
            var verts = new List<double>(mesh.VertexCount * 3);
            foreach (int vid in mesh.VertexIndices())
            {
                vidMap[vid] = verts.Count / 3;
                Vector3d p = mesh.GetVertex(vid);
                verts.Add(p.x);
                verts.Add(p.y);
                verts.Add(p.z);
            }
            var tris = new List<int>(mesh.TriangleCount * 3);
            foreach (int tid in mesh.TriangleIndices())
            {
                Index3i t = mesh.GetTriangle(tid);
                tris.Add(vidMap[t.a]);
                tris.Add(vidMap[t.b]);
                tris.Add(vidMap[t.c]);
            }
            return new RawMesh(verts.ToArray(), tris.ToArray());
        }

        public static DMesh3 MakeBox(double cx, double cy, double cz, double sx, double sy, double sz)
        {
            double hx = 0.5 * sx, hy = 0.5 * sy, hz = 0.5 * sz;
            DMesh3 m = new DMesh3();
            int v0 = m.AppendVertex(new Vector3d(cx - hx, cy - hy, cz - hz));
            int v1 = m.AppendVertex(new Vector3d(cx + hx, cy - hy, cz - hz));
            int v2 = m.AppendVertex(new Vector3d(cx + hx, cy + hy, cz - hz));
            int v3 = m.AppendVertex(new Vector3d(cx - hx, cy + hy, cz - hz));
            int v4 = m.AppendVertex(new Vector3d(cx - hx, cy - hy, cz + hz));
            int v5 = m.AppendVertex(new Vector3d(cx + hx, cy - hy, cz + hz));
            int v6 = m.AppendVertex(new Vector3d(cx + hx, cy + hy, cz + hz));
            int v7 = m.AppendVertex(new Vector3d(cx - hx, cy + hy, cz + hz));

            m.AppendTriangle(v0, v2, v1); m.AppendTriangle(v0, v3, v2);
            m.AppendTriangle(v4, v5, v6); m.AppendTriangle(v4, v6, v7);
            m.AppendTriangle(v0, v1, v5); m.AppendTriangle(v0, v5, v4);
            m.AppendTriangle(v2, v3, v7); m.AppendTriangle(v2, v7, v6);
            m.AppendTriangle(v0, v4, v7); m.AppendTriangle(v0, v7, v3);
            m.AppendTriangle(v1, v2, v6); m.AppendTriangle(v1, v6, v5);
            return m;
        }

        public static DMesh3 MakeSubdividedBox(double cx, double cy, double cz, double sx, double sy, double sz, int divs)
        {
            var gen = new GridBox3Generator
            {
                Box = new Box3d(new Vector3d(cx, cy, cz), new Vector3d(0.5 * sx, 0.5 * sy, 0.5 * sz)),
                EdgeVertices = Math.Max(2, divs + 1)
            };
            gen.Generate();
            return gen.MakeDMesh();
        }

        public static DMesh3 MakeSphere(double cx, double cy, double cz, double radius, int slices = 16, int stacks = 12)
        {
            var gen = new Sphere3Generator_NormalizedCube
            {
                Radius = radius,
                EdgeVertices = Math.Max(4, slices / 2)
            };
            gen.Generate();
            DMesh3 m = gen.MakeDMesh();
            MeshTransforms.Translate(m, new Vector3d(cx, cy, cz));
            return m;
        }

        public static DMesh3 MakeCylinder(double cx, double cy, double cz, double radius, double height, int slices = 20)
        {
            var gen = new CappedCylinderGenerator
            {
                BaseRadius = (float)radius,
                TopRadius = (float)radius,
                Height = (float)height,
                Slices = slices
            };
            gen.Generate();
            DMesh3 m = gen.MakeDMesh();
            MeshTransforms.Translate(m, new Vector3d(cx, cy - 0.5 * height, cz));
            return m;
        }

        public static DMesh3 MakeLBracket(double scale = 1.0)
        {
            DMesh3 a = MakeBox(0.5 * scale, 0.15 * scale, 0.5 * scale, 1.0 * scale, 0.3 * scale, 1.0 * scale);
            DMesh3 b = MakeBox(0.15 * scale, 0.5 * scale, 0.5 * scale, 0.3 * scale, 1.0 * scale, 1.0 * scale);
            var op = new ExactMeshBoolean(a, b, ExactMeshBoolean.Operations.Union);
            op.Compute();
            return op.Result;
        }

        public static DMesh3 MakeHollowBox(double outerSize, double innerSize)
        {
            DMesh3 outer = MakeBox(0, 0, 0, outerSize, outerSize, outerSize);
            DMesh3 inner = MakeBox(0, 0, 0, innerSize, innerSize, innerSize);
            inner.ReverseOrientation();
            DMesh3 m = new DMesh3(outer);
            MeshEditor.Append(m, inner);
            return m;
        }

        public static DMesh3 MakeTorus(double majorR = 1.0, double minorR = 0.3, int majSteps = 20, int minSteps = 12)
        {
            DMesh3 m = new DMesh3();
            int[,] grid = new int[majSteps, minSteps];
            for (int i = 0; i < majSteps; ++i)
            {
                double u = 2.0 * Math.PI * i / majSteps;
                double cu = Math.Cos(u), su = Math.Sin(u);
                for (int j = 0; j < minSteps; ++j)
                {
                    double v = 2.0 * Math.PI * j / minSteps;
                    double r = majorR + minorR * Math.Cos(v);
                    grid[i, j] = m.AppendVertex(new Vector3d(r * cu, r * su, minorR * Math.Sin(v)));
                }
            }
            for (int i = 0; i < majSteps; ++i)
            {
                int inxt = (i + 1) % majSteps;
                for (int j = 0; j < minSteps; ++j)
                {
                    int jnxt = (j + 1) % minSteps;
                    m.AppendTriangle(grid[i, j], grid[inxt, j], grid[inxt, jnxt]);
                    m.AppendTriangle(grid[i, j], grid[inxt, jnxt], grid[i, jnxt]);
                }
            }
            return m;
        }

        public static DMesh3 MakeStarPrism(int points = 5, double outerR = 1.0, double innerR = 0.35, double height = 0.6)
        {
            DMesh3 m = new DMesh3();
            int n = points * 2;
            int[] bot = new int[n];
            int[] top = new int[n];
            for (int i = 0; i < n; ++i)
            {
                double ang = 2.0 * Math.PI * i / n;
                double r = (i % 2 == 0) ? outerR : innerR;
                bot[i] = m.AppendVertex(new Vector3d(r * Math.Cos(ang), r * Math.Sin(ang), -0.5 * height));
                top[i] = m.AppendVertex(new Vector3d(r * Math.Cos(ang), r * Math.Sin(ang), 0.5 * height));
            }
            int cBot = m.AppendVertex(new Vector3d(0, 0, -0.5 * height));
            int cTop = m.AppendVertex(new Vector3d(0, 0, 0.5 * height));
            for (int i = 0; i < n; ++i)
            {
                int nxt = (i + 1) % n;
                m.AppendTriangle(cBot, bot[nxt], bot[i]);
                m.AppendTriangle(cTop, top[i], top[nxt]);
                m.AppendTriangle(bot[i], bot[nxt], top[nxt]);
                m.AppendTriangle(bot[i], top[nxt], top[i]);
            }
            return m;
        }

        public static DMesh3 TransformCopy(DMesh3 src, Quaterniond rot, Vector3d trans, double scale = 1.0)
        {
            DMesh3 m = new DMesh3(src);
            foreach (int vid in m.VertexIndices())
            {
                Vector3d p = m.GetVertex(vid) * scale;
                m.SetVertex(vid, rot * p + trans);
            }
            return m;
        }

        public static DMesh3 NormalizeToUnitBox(DMesh3 src)
        {
            DMesh3 m = new DMesh3(src);
            AxisAlignedBox3d box = m.CachedBounds;
            Vector3d c = box.Center;
            double maxDim = Math.Max(1e-30, Math.Max(box.Width, Math.Max(box.Height, box.Depth)));
            double s = 1.0 / maxDim;
            foreach (int vid in m.VertexIndices())
                m.SetVertex(vid, (m.GetVertex(vid) - c) * s);
            return m;
        }

        public static DMesh3 AddHoleDefect(DMesh3 src, int removeCount = 1)
        {
            DMesh3 m = new DMesh3(src);
            int removed = 0;
            var toRemove = new List<int>();
            foreach (int tid in m.TriangleIndices())
            {
                toRemove.Add(tid);
                if (++removed >= removeCount) break;
            }
            for (int i = 0; i < toRemove.Count; ++i)
                m.RemoveTriangle(toRemove[i], bRemoveIsolatedVertices: false);
            return m;
        }

        public static DMesh3 AddDoubledFacesDefect(DMesh3 src, bool oppositeOrientation)
        {
            DMesh3 m = new DMesh3();
            var verts = new Dictionary<int, int>();
            foreach (int vid in src.VertexIndices())
                verts[vid] = m.AppendVertex(src.GetVertex(vid));
            var dupVerts = new Dictionary<int, int>();
            foreach (int vid in src.VertexIndices())
                dupVerts[vid] = m.AppendVertex(src.GetVertex(vid));
            foreach (int tid in src.TriangleIndices())
            {
                Index3i t = src.GetTriangle(tid);
                m.AppendTriangle(verts[t.a], verts[t.b], verts[t.c]);
                if (oppositeOrientation)
                    m.AppendTriangle(dupVerts[t.a], dupVerts[t.c], dupVerts[t.b]);
                else
                    m.AppendTriangle(dupVerts[t.a], dupVerts[t.b], dupVerts[t.c]);
            }
            return m;
        }

        public static DMesh3 AddFlippedPartDefect(DMesh3 src, bool flipWholeComponent)
        {
            DMesh3 m = new DMesh3(src);
            if (flipWholeComponent)
            {
                DMesh3 second = MakeBox(1.5, 0, 0, 0.5, 0.5, 0.5);
                second.ReverseOrientation();
                MeshEditor.Append(m, second);
                return m;
            }
            var soup = new DMesh3();
            int idx = 0;
            foreach (int tid in src.TriangleIndices())
            {
                Index3i t = src.GetTriangle(tid);
                int a = soup.AppendVertex(src.GetVertex(t.a));
                int b = soup.AppendVertex(src.GetVertex(t.b));
                int c = soup.AppendVertex(src.GetVertex(t.c));
                if (idx % 5 == 0) soup.AppendTriangle(a, c, b);
                else soup.AppendTriangle(a, b, c);
                idx++;
            }
            return soup;
        }

        public static DMesh3 MakeThinWallShape(double wallThickness = 1e-3)
        {
            DMesh3 main = MakeBox(0, 0, 0, 1.0, 1.0, 1.0);
            DMesh3 fin = MakeBox(0.5 + 0.25, 0, 0, 0.5, wallThickness, 0.8);
            var op = new ExactMeshBoolean(main, fin, ExactMeshBoolean.Operations.Union);
            op.Compute();
            return op.Result;
        }

        public static DMesh3 MakeNeedleTrianglesBox(double needleEps = 1e-5)
        {
            DMesh3 m = MakeSubdividedBox(0, 0, 0, 1.0, 1.0, 1.0, 3);
            foreach (int vid in m.VertexIndices())
            {
                Vector3d p = m.GetVertex(vid);
                if (Math.Abs(p.z - 0.5) < 1e-9 && p.x > 0.0 && p.x < 0.4 && Math.Abs(p.y) < 0.4)
                {
                    p.x = 0.5 - needleEps;
                    m.SetVertex(vid, p);
                    break;
                }
            }
            return m;
        }

        public static DMesh3 MakeSelfIntersectingOverlap()
        {
            DMesh3 a = MakeBox(0, 0, 0, 1.0, 1.0, 1.0);
            DMesh3 b = MakeBox(0.35, 0.25, 0.15, 0.9, 0.8, 0.7);
            MeshEditor.Append(a, b);
            return a;
        }

        public static List<Tuple<string, DMesh3>> BuildEverydayDefectSuite()
        {
            return new List<Tuple<string, DMesh3>>
            {
                Tuple.Create("defect_hole_single_tri", AddHoleDefect(MakeSubdividedBox(0, 0, 0, 1, 1, 1, 3), 1)),
                Tuple.Create("defect_hole_patch_4tri", AddHoleDefect(MakeSubdividedBox(0, 0, 0, 1, 1, 1, 4), 4)),
                Tuple.Create("defect_doubled_same", AddDoubledFacesDefect(MakeBox(0, 0, 0, 1, 1, 1), false)),
                Tuple.Create("defect_doubled_opposite", AddDoubledFacesDefect(MakeBox(0, 0, 0, 1, 1, 1), true)),
                Tuple.Create("defect_flipped_component", AddFlippedPartDefect(MakeBox(0, 0, 0, 1, 1, 1), true)),
                Tuple.Create("defect_flipped_soup_patches", AddFlippedPartDefect(MakeSubdividedBox(0, 0, 0, 1, 1, 1, 2), false)),
                Tuple.Create("defect_thin_wall_1e3", MakeThinWallShape(1e-3)),
                Tuple.Create("defect_thin_wall_1e4", MakeThinWallShape(1e-4)),
                Tuple.Create("defect_needle_tris_1e5", MakeNeedleTrianglesBox(1e-5)),
                Tuple.Create("defect_self_intersecting_pair", MakeSelfIntersectingOverlap()),
                Tuple.Create("defect_hollow_outward_inner", MakeOutwardHollowBox())
            };
        }

        private static DMesh3 MakeOutwardHollowBox()
        {
            DMesh3 outer = MakeBox(0, 0, 0, 2.0, 2.0, 2.0);
            DMesh3 inner = MakeBox(0, 0, 0, 1.0, 1.0, 1.0);
            MeshEditor.Append(outer, inner);
            return outer;
        }
    }
}
