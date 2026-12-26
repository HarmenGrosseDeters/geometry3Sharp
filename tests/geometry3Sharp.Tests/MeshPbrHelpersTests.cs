using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    public class MeshPbrHelpersTests
    {
        // ---- Procedural test helpers (no mesh files, net48-compatible) ----

        static DMesh3 MakeTexturedQuad(bool mirrorU = false, double zOffset = 0.0)
        {
            var m = new DMesh3();
            m.EnableVertexNormals(Vector3f.AxisZ);
            m.EnableVertexUVs(Vector2f.Zero);
            int v0 = m.AppendVertex(new NewVertexInfo(new Vector3d(0, 0, zOffset), Vector3f.AxisZ, Vector3f.One, new Vector2f(0, 0)));
            int v1 = m.AppendVertex(new NewVertexInfo(new Vector3d(1, 0, zOffset), Vector3f.AxisZ, Vector3f.One, new Vector2f(mirrorU ? -1 : 1, 0)));
            int v2 = m.AppendVertex(new NewVertexInfo(new Vector3d(1, 1, zOffset), Vector3f.AxisZ, Vector3f.One, new Vector2f(mirrorU ? -1 : 1, 1)));
            int v3 = m.AppendVertex(new NewVertexInfo(new Vector3d(0, 1, zOffset), Vector3f.AxisZ, Vector3f.One, new Vector2f(0, 1)));
            m.AppendTriangle(v0, v1, v2);
            m.AppendTriangle(v0, v2, v3);
            return m;
        }

        // Two quads sharing the vertical edge x = 0: left quad has mirrored UVs, right quad has standard UVs.
        static DMesh3 MakeMirroredSeamMesh(out Vector2d[] cornerUvs)
        {
            var m = new DMesh3();
            m.EnableVertexNormals(Vector3f.AxisZ);
            m.EnableVertexUVs(Vector2f.Zero);
            int v0 = m.AppendVertex(new Vector3d(-1, 0, 0));
            int v1 = m.AppendVertex(new Vector3d(0, 0, 0));
            int v2 = m.AppendVertex(new Vector3d(1, 0, 0));
            int v3 = m.AppendVertex(new Vector3d(-1, 1, 0));
            int v4 = m.AppendVertex(new Vector3d(0, 1, 0));
            int v5 = m.AppendVertex(new Vector3d(1, 1, 0));
            for (int v = 0; v < 6; ++v)
                m.SetVertexNormal(v, Vector3f.AxisZ);

            // Standard right quad (t0, t1) and mirrored left quad (t2, t3) sharing edge (v1, v4) with identical UVs on seam.
            int t0 = m.AppendTriangle(v1, v2, v5);
            int t1 = m.AppendTriangle(v1, v5, v4);
            int t2 = m.AppendTriangle(v0, v1, v4);
            int t3 = m.AppendTriangle(v0, v4, v3);

            cornerUvs = new Vector2d[m.MaxTriangleID * 3];
            // Right quad: u in [0, 1]
            SetTriUv(cornerUvs, t0, new Vector2d(0, 0), new Vector2d(1, 0), new Vector2d(1, 1));
            SetTriUv(cornerUvs, t1, new Vector2d(0, 0), new Vector2d(1, 1), new Vector2d(0, 1));
            // Left quad: mirrored across u = 0 so shared seam (v1, v4) keeps identical UVs (0,0)-(0,1) while winding flips.
            SetTriUv(cornerUvs, t2, new Vector2d(1, 0), new Vector2d(0, 0), new Vector2d(0, 1));
            SetTriUv(cornerUvs, t3, new Vector2d(1, 0), new Vector2d(0, 1), new Vector2d(1, 1));
            return m;
        }

        static void SetTriUv(Vector2d[] uvs, int tid, Vector2d a, Vector2d b, Vector2d c)
        {
            uvs[3 * tid] = a;
            uvs[3 * tid + 1] = b;
            uvs[3 * tid + 2] = c;
        }

        // UV-mapped normalized-cube sphere with 6 disjoint atlas faces arranged in a 3x2 grid with padding.
        static DMesh3 MakeAtlasCubeSphere(int subdiv, double radius)
        {
            var m = new DMesh3();
            m.EnableVertexNormals(Vector3f.AxisY);
            m.EnableVertexUVs(Vector2f.Zero);

            double cellW = 1.0 / 3.0;
            double cellH = 0.5;
            double pad = 0.04;

            // Six outward-oriented cube faces: (normal, uAxis, vAxis) with uAxis x vAxis = normal.
            Vector3d[] normals = {
                new Vector3d(1, 0, 0), new Vector3d(-1, 0, 0),
                new Vector3d(0, 1, 0), new Vector3d(0, -1, 0),
                new Vector3d(0, 0, 1), new Vector3d(0, 0, -1)
            };
            Vector3d[] uAxes = {
                new Vector3d(0, 0, -1), new Vector3d(0, 0, 1),
                new Vector3d(1, 0, 0),  new Vector3d(1, 0, 0),
                new Vector3d(1, 0, 0),  new Vector3d(-1, 0, 0)
            };
            Vector3d[] vAxes = {
                new Vector3d(0, 1, 0),  new Vector3d(0, 1, 0),
                new Vector3d(0, 0, -1), new Vector3d(0, 0, 1),
                new Vector3d(0, 1, 0),  new Vector3d(0, 1, 0)
            };

            for (int f = 0; f < 6; ++f) {
                int col = f % 3;
                int row = f / 3;
                double u0 = col * cellW + pad * cellW;
                double u1 = (col + 1) * cellW - pad * cellW;
                double v0 = row * cellH + pad * cellH;
                double v1 = (row + 1) * cellH - pad * cellH;

                int baseVid = m.MaxVertexID;
                for (int j = 0; j <= subdiv; ++j) {
                    double tv = (double)j / subdiv;
                    double sy = tv * 2.0 - 1.0;
                    for (int i = 0; i <= subdiv; ++i) {
                        double tu = (double)i / subdiv;
                        double sx = tu * 2.0 - 1.0;
                        Vector3d cubeP = normals[f] + sx * uAxes[f] + sy * vAxes[f];
                        Vector3d dir = cubeP.Normalized;
                        Vector2f uv = new Vector2f((float)(u0 + tu * (u1 - u0)), (float)(v0 + tv * (v1 - v0)));
                        m.AppendVertex(new NewVertexInfo(dir * radius, (Vector3f)dir, Vector3f.One, uv));
                    }
                }
                int stride = subdiv + 1;
                for (int j = 0; j < subdiv; ++j) {
                    for (int i = 0; i < subdiv; ++i) {
                        int a = baseVid + j * stride + i;
                        int b = a + 1;
                        int c = a + stride + 1;
                        int d = a + stride;
                        m.AppendTriangle(a, b, c);
                        m.AppendTriangle(a, c, d);
                    }
                }
            }
            return m;
        }

        // Open hemispherical bowl with normals pointing INWARD into the cavity (z <= 0).
        static DMesh3 MakeConcaveBowl(int rings, int slices, double radius)
        {
            var m = new DMesh3();
            m.EnableVertexNormals(Vector3f.AxisZ);
            m.EnableVertexUVs(Vector2f.Zero);

            for (int r = 0; r <= rings; ++r) {
                double fr = (double)r / rings;
                double phi = fr * (Math.PI * 0.5); // 0 (bottom) to pi/2 (rim)
                double z = -radius * Math.Cos(phi);
                double rad = radius * Math.Sin(phi);
                for (int s = 0; s <= slices; ++s) {
                    double fs = (double)s / slices;
                    double theta = fs * Math.PI * 2.0;
                    double x = rad * Math.Cos(theta);
                    double y = rad * Math.Sin(theta);
                    Vector3d p = new Vector3d(x, y, z);
                    Vector3d nIn = (-p).Normalized;
                    double u = 0.08 + 0.84 * (0.5 + 0.5 * (x / radius));
                    double v = 0.08 + 0.84 * (0.5 + 0.5 * (y / radius));
                    m.AppendVertex(new NewVertexInfo(p, (Vector3f)nIn, Vector3f.One, new Vector2f((float)u, (float)v)));
                }
            }
            int stride = slices + 1;
            for (int r = 0; r < rings; ++r) {
                for (int s = 0; s < slices; ++s) {
                    int a = r * stride + s;
                    int b = a + 1;
                    int c = a + stride + 1;
                    int d = a + stride;
                    if (r == 0) {
                        // Avoid degenerate pole triangles with identical positions by keeping tiny radius above zero.
                        m.AppendTriangle(a, c, b);
                        m.AppendTriangle(a, d, c);
                    } else {
                        m.AppendTriangle(a, c, b);
                        m.AppendTriangle(a, d, c);
                    }
                }
            }
            // Lift bottom ring slightly off exact pole to avoid zero-area cap while keeping smooth inward bowl.
            for (int s = 0; s <= slices; ++s) {
                double fs = (double)s / slices;
                double theta = fs * Math.PI * 2.0;
                double eps = 0.05 * radius;
                Vector3d p = new Vector3d(eps * Math.Cos(theta), eps * Math.Sin(theta), -Math.Sqrt(radius * radius - eps * eps));
                m.SetVertex(s, p);
                m.SetVertexNormal(s, (Vector3f)(-p).Normalized);
            }
            return m;
        }

        // Flat UV-mapped grid over [-1, 1]^2 with height z = f(x, y).
        static DMesh3 MakeHeightGrid(int n, Func<double, double, double> heightFn)
        {
            var m = new DMesh3();
            m.EnableVertexUVs(Vector2f.Zero);
            for (int j = 0; j <= n; ++j) {
                double tv = (double)j / n;
                double y = tv * 2.0 - 1.0;
                for (int i = 0; i <= n; ++i) {
                    double tu = (double)i / n;
                    double x = tu * 2.0 - 1.0;
                    double z = heightFn(x, y);
                    int vid = m.AppendVertex(new Vector3d(x, y, z));
                    m.SetVertexUV(vid, new Vector2f((float)(0.05 + 0.90 * tu), (float)(0.05 + 0.90 * tv)));
                }
            }
            int stride = n + 1;
            for (int j = 0; j < n; ++j) {
                for (int i = 0; i < n; ++i) {
                    int a = j * stride + i;
                    int b = a + 1;
                    int c = a + stride + 1;
                    int d = a + stride;
                    m.AppendTriangle(a, b, c);
                    m.AppendTriangle(a, c, d);
                }
            }
            MeshNormals.QuickCompute(m);
            return m;
        }

        static DMesh3 MakeScaledCopy(DMesh3 src, double scale, Vector3d offset)
        {
            var dst = new DMesh3(src);
            foreach (int vid in dst.VertexIndices())
                dst.SetVertex(vid, dst.GetVertex(vid) * scale + offset);
            return dst;
        }

        static int[] ShuffleTriangles(int[] indices, int seed)
        {
            var copy = (int[])indices.Clone();
            int triCount = copy.Length / 3;
            var rng = new Random(seed);
            for (int i = triCount - 1; i > 0; --i) {
                int j = rng.Next(i + 1);
                for (int k = 0; k < 3; ++k) {
                    int t = copy[3 * i + k];
                    copy[3 * i + k] = copy[3 * j + k];
                    copy[3 * j + k] = t;
                }
            }
            return copy;
        }

        // ---- MeshTangents Tests ----

        [Fact]
        public void MeshTangents_Orthonormal_OnQuadCylinderAndSphere()
        {
            DMesh3[] meshes = {
                MakeTexturedQuad(),
                new CappedCylinderGenerator { Slices = 16, NoSharedVertices = true }.Generate().MakeDMesh(),
                MakeAtlasCubeSphere(4, 1.0)
            };

            foreach (DMesh3 mesh in meshes) {
                var mt = new MeshTangents(mesh);
                Assert.True(mt.Compute(), mt.Error);
                Assert.Equal(MeshTangentsStatus.Success, mt.Status);

                foreach (int tid in mesh.TriangleIndices()) {
                    for (int k = 0; k < 3; ++k) {
                        Vector4f t = mt.GetCornerTangent(tid, k);
                        Vector3d n = mt.ResolvedCornerNormals[3 * tid + k];
                        Assert.True(MathUtil.IsFinite(t.x) && MathUtil.IsFinite(t.y) && MathUtil.IsFinite(t.z) && MathUtil.IsFinite(t.w));
                        double tLen = Math.Sqrt(t.x * t.x + t.y * t.y + t.z * t.z);
                        Assert.InRange(Math.Abs(tLen - 1.0), 0.0, 1e-6);
                        double dot = t.x * n.x + t.y * n.y + t.z * n.z;
                        Assert.InRange(Math.Abs(dot), 0.0, 1e-6);
                        Assert.True(t.w == 1.0f || t.w == -1.0f);
                    }
                }
            }
        }

        [Fact]
        public void MeshTangents_MirroredUvIsland_FlipsHandednessAndSplitsSeam()
        {
            DMesh3 mesh = MakeMirroredSeamMesh(out Vector2d[] cornerUvs);
            var mt = new MeshTangents(mesh) { CornerUVs = cornerUvs };
            Assert.True(mt.Compute(), mt.Error);

            // Right quad (tid 0, 1) has standard winding (+1); left quad (tid 2, 3) is mirrored (-1).
            Assert.Equal(1.0f, mt.GetCornerTangent(0, 0).w);
            Assert.Equal(1.0f, mt.GetCornerTangent(1, 2).w);
            Assert.Equal(-1.0f, mt.GetCornerTangent(2, 1).w);
            Assert.Equal(-1.0f, mt.GetCornerTangent(3, 1).w);

            // Shared seam vertices (v1, v4) have identical position, UV, and normal, yet opposite handedness -> MUST split!
            MeshRenderLayout layout = mt.BuildRenderReadyLayout();
            Assert.True(layout.VertexCount >= mesh.VertexCount + 2, $"expected seam split, got {layout.VertexCount} vs {mesh.VertexCount}");
            Assert.Equal(mesh.TriangleCount, layout.TriangleCount);
            Assert.Equal(layout.VertexCount * 4, layout.Tangents.Length);
            Assert.Equal(layout.TriangleCount * 3, layout.Indices.Length);

            // Check reconstructed bitangent aligns with +Y on both islands.
            for (int v = 0; v < layout.VertexCount; ++v) {
                Vector3d n = new Vector3d(layout.Normals[v].x, layout.Normals[v].y, layout.Normals[v].z);
                Vector3d t = new Vector3d(layout.Tangents[4 * v], layout.Tangents[4 * v + 1], layout.Tangents[4 * v + 2]);
                float sign = layout.Tangents[4 * v + 3];
                Vector3d b = sign * n.Cross(t);
                Assert.True(b.y > 0.99, $"bitangent should point +Y on both islands, got {b}");
            }
        }

        [Fact]
        public void MeshTangents_CylinderSeamAndCube_SplitVertexLayout()
        {
            // Welded-position UV seam cylinder built via CornerUVs.
            DMesh3 cyl = new CappedCylinderGenerator { Slices = 12, NoSharedVertices = false }.Generate().MakeDMesh();
            var cornerUvs = new Vector2d[cyl.MaxTriangleID * 3];
            foreach (int tid in cyl.TriangleIndices()) {
                Index3i tv = cyl.GetTriangle(tid);
                double[] angs = new double[3];
                for (int k = 0; k < 3; ++k) {
                    Vector3d p = cyl.GetVertex(tv[k]);
                    angs[k] = (Math.Atan2(p.z, p.x) + Math.PI) / (2.0 * Math.PI);
                    cornerUvs[3 * tid + k] = new Vector2d(angs[k], p.y);
                }
                // Unwrap seam triangles spanning 0..1.
                if (angs.Max() - angs.Min() > 0.5) {
                    for (int k = 0; k < 3; ++k) {
                        if (cornerUvs[3 * tid + k].x < 0.5)
                            cornerUvs[3 * tid + k].x += 1.0;
                    }
                }
            }
            var mt = new MeshTangents(cyl) { CornerUVs = cornerUvs };
            Assert.True(mt.Compute(), mt.Error);
            MeshRenderLayout layout = mt.BuildRenderReadyLayout();
            Assert.True(layout.VertexCount > cyl.VertexCount);
            Assert.Equal(cyl.TriangleCount, layout.TriangleCount);
            Assert.Equal(layout.VertexCount * 4, layout.Tangents.Length);
            Assert.Equal(layout.VertexCount, layout.Positions.Length);
            Assert.Equal(layout.VertexCount, layout.PositionsF.Length);
            Assert.Equal(layout.VertexCount, layout.Normals.Length);
            Assert.Equal(layout.VertexCount, layout.UVs.Length);

            for (int v = 0; v < layout.VertexCount; ++v) {
                float tx = layout.Tangents[4 * v], ty = layout.Tangents[4 * v + 1], tz = layout.Tangents[4 * v + 2], tw = layout.Tangents[4 * v + 3];
                Vector3f n = layout.Normals[v];
                Assert.InRange(Math.Abs(Math.Sqrt(tx * tx + ty * ty + tz * tz) - 1.0), 0.0, 1e-6);
                Assert.InRange(Math.Abs(tx * n.x + ty * n.y + tz * n.z), 0.0, 1e-6);
                Assert.True(tw == 1.0f || tw == -1.0f);
            }
        }

        [Fact]
        public void MeshTangents_DegenerateUvAnd3DTriangles_FallbackWithoutNaN()
        {
            var m = new DMesh3();
            m.EnableVertexUVs(Vector2f.Zero);
            int v0 = m.AppendVertex(new Vector3d(0, 0, 0));
            int v1 = m.AppendVertex(new Vector3d(1, 0, 0));
            int v2 = m.AppendVertex(new Vector3d(0, 1, 0));
            int v3 = m.AppendVertex(new Vector3d(2, 0, 0));
            // Collinear UV triangle.
            m.SetVertexUV(v0, new Vector2f(0, 0));
            m.SetVertexUV(v1, new Vector2f(0.5f, 0));
            m.SetVertexUV(v2, new Vector2f(1.0f, 0));
            m.SetVertexUV(v3, new Vector2f(1.0f, 0));
            m.AppendTriangle(v0, v1, v2);
            // Collinear 3D triangle.
            m.AppendTriangle(v1, v3, v2);
            int v4 = m.AppendVertex(new Vector3d(0.5, 0, 0));
            m.SetVertexUV(v4, new Vector2f(0.25f, 0.5f));
            m.AppendTriangle(v0, v4, v1);

            var mt = new MeshTangents(m);
            Assert.True(mt.Compute(), mt.Error);
            Assert.True(mt.DegenerateTriangleCount >= 2);
            foreach (int tid in m.TriangleIndices()) {
                for (int k = 0; k < 3; ++k) {
                    Vector4f t = mt.GetCornerTangent(tid, k);
                    Vector3d n = mt.ResolvedCornerNormals[3 * tid + k];
                    Assert.True(MathUtil.IsFinite(t.x) && MathUtil.IsFinite(t.y) && MathUtil.IsFinite(t.z) && MathUtil.IsFinite(t.w));
                    Assert.InRange(Math.Abs(Math.Sqrt(t.x * t.x + t.y * t.y + t.z * t.z) - 1.0), 0.0, 1e-6);
                    Assert.InRange(Math.Abs(t.x * n.x + t.y * n.y + t.z * n.z), 0.0, 1e-6);
                }
            }
        }

        [Fact]
        public void MeshTangents_ExtremeScalesAndFarOrigin_AndSimilarityInvariance()
        {
            DMesh3 baseMesh = MakeAtlasCubeSphere(3, 1.0);
            var mtBase = new MeshTangents(baseMesh);
            Assert.True(mtBase.Compute(), mtBase.Error);

            double[] extremeScales = { Math.Pow(2.0, -540), Math.Pow(2.0, 540) };
            foreach (double sc in extremeScales) {
                DMesh3 scaled = MakeScaledCopy(baseMesh, sc, Vector3d.Zero);
                var mtScaled = new MeshTangents(scaled);
                Assert.True(mtScaled.Compute(), mtScaled.Error);
                Assert.Equal(mtBase.CornerTangents, mtScaled.CornerTangents);
            }

            DMesh3 far = MakeScaledCopy(baseMesh, 1.0, new Vector3d(1e8, -5e7, 2e7));
            var mtFar = new MeshTangents(far);
            Assert.True(mtFar.Compute(), mtFar.Error);
            for (int i = 0; i < mtBase.CornerTangents.Length; ++i) {
                Vector4f a = mtBase.CornerTangents[i];
                Vector4f b = mtFar.CornerTangents[i];
                Assert.InRange(Math.Sqrt((a.x - b.x) * (a.x - b.x) + (a.y - b.y) * (a.y - b.y) + (a.z - b.z) * (a.z - b.z)), 0.0, 1e-5);
                Assert.Equal(a.w, b.w);
            }

            foreach (Similarity s in Similarity.All()) {
                DMesh3 tr = Invariance.Transformed(baseMesh, s);
                var mtTr = new MeshTangents(tr);
                Assert.True(mtTr.Compute(), mtTr.Error);
                if (s.IsExact) {
                    Assert.Equal(mtBase.CornerTangents, mtTr.CornerTangents);
                } else {
                    for (int i = 0; i < mtBase.CornerTangents.Length; ++i) {
                        Vector4f a = mtBase.CornerTangents[i];
                        Vector3d rotA = s.ApplyDirection(new Vector3d(a.x, a.y, a.z));
                        Vector4f b = mtTr.CornerTangents[i];
                        double err = (rotA - new Vector3d(b.x, b.y, b.z)).Length;
                        Assert.InRange(err, 0.0, 1e-4);
                        Assert.Equal(a.w, b.w);
                    }
                }
            }
        }

        [Fact]
        public void MeshTangents_ReuseCancellationAndParallelDeterminism()
        {
            DMesh3 meshA = MakeTexturedQuad();
            DMesh3 meshB = MakeAtlasCubeSphere(4, 1.0);

            // Parallel vs serial bit-identical + order adversary.
            var mtPar = new MeshTangents(meshB) { Parallel = true };
            var mtSer = new MeshTangents(meshB) { Parallel = false };
            Assert.True(mtPar.Compute());
            Assert.True(mtSer.Compute());
            Assert.Equal(mtSer.CornerTangents, mtPar.CornerTangents);

            // Reuse after A -> B matches fresh B.
            var reused = new MeshTangents(meshA);
            Assert.True(reused.Compute());
            reused.Mesh = meshB;
            Assert.True(reused.Compute());
            Assert.Equal(mtSer.CornerTangents, reused.CornerTangents);

            // Mid-loop cancellation then clean reuse.
            int checks = 0;
            reused.Cancel = new ProgressCancel(() => ++checks >= 2);
            Assert.False(reused.Compute());
            Assert.Equal(MeshTangentsStatus.Cancelled, reused.Status);
            Assert.Empty(reused.CornerTangents);
            reused.Cancel = null;
            Assert.True(reused.Compute());
            Assert.Equal(mtSer.CornerTangents, reused.CornerTangents);

            // Invalid inputs.
            Assert.False(new MeshTangents { Mesh = null }.Compute());
            Assert.False(new MeshTangents(new DMesh3()).Compute());
            var noUv = new DMesh3();
            int a = noUv.AppendVertex(new Vector3d(0, 0, 0));
            int b = noUv.AppendVertex(new Vector3d(1, 0, 0));
            int c = noUv.AppendVertex(new Vector3d(0, 1, 0));
            noUv.AppendTriangle(a, b, c);
            Assert.False(new MeshTangents(noUv).Compute());
        }

        // ---- MeshLayoutOptimizer Tests ----

        [Fact]
        public void MeshLayoutOptimizer_ForsythReducesAcmrBelow075_AndPreservesAttributes()
        {
            DMesh3 sphere = new Sphere3Generator_NormalizedCube { Radius = 1.0, EdgeVertices = 25 }.Generate().MakeDMesh();
            sphere.EnableVertexColors(Vector3f.One);
            sphere.EnableVertexUVs(Vector2f.Zero);
            sphere.EnableTriangleGroups(0);
            foreach (int vid in sphere.VertexIndices()) {
                Vector3d p = sphere.GetVertex(vid);
                sphere.SetVertexColor(vid, new Vector3f((float)(p.x * 0.5 + 0.5), (float)(p.y * 0.5 + 0.5), (float)(p.z * 0.5 + 0.5)));
                sphere.SetVertexUV(vid, new Vector2f((float)(p.x * 0.5 + 0.5), (float)(p.z * 0.5 + 0.5)));
            }
            foreach (int tid in sphere.TriangleIndices())
                sphere.SetTriangleGroup(tid, tid % 7);

            // Shuffle triangle order via fresh DMesh3 so before ACMR is clearly poor.
            var origIds = sphere.TriangleIndices().ToArray();
            var rng = new Random(42);
            for (int i = origIds.Length - 1; i > 0; --i) {
                int j = rng.Next(i + 1);
                int tmp = origIds[i]; origIds[i] = origIds[j]; origIds[j] = tmp;
            }
            var scrambled = new DMesh3();
            scrambled.EnableVertexNormals(Vector3f.AxisY);
            scrambled.EnableVertexUVs(Vector2f.Zero);
            scrambled.EnableVertexColors(Vector3f.One);
            scrambled.EnableTriangleGroups(0);
            foreach (int vid in sphere.VertexIndices())
                scrambled.AppendVertex(sphere, vid);
            foreach (int tid in origIds)
                scrambled.AppendTriangle(sphere.GetTriangle(tid), sphere.GetTriangleGroup(tid));

            var opt = new MeshLayoutOptimizer(scrambled) { CacheSize = 32, OptimizeVertexFetch = true };
            Assert.True(opt.Compute(), opt.Error);
            Assert.Equal(MeshLayoutOptimizerStatus.Success, opt.Status);
            Assert.NotNull(opt.ResultMesh);

            Assert.True(opt.AfterStats.AcmrLru < 0.75, $"expected ACMR < 0.75, got {opt.AfterStats.AcmrLru}");
            Assert.True(opt.AfterStats.AcmrLru < opt.BeforeStats.AcmrLru * 0.5);
            Assert.True(opt.AfterStats.AtvrLru < opt.BeforeStats.AtvrLru);
            Assert.True(opt.AfterStats.AcmrFifo < opt.BeforeStats.AcmrFifo);

            // Check exact mesh preservation (closed, manifold, attributes, exact triangle tuples).
            DMesh3 res = opt.ResultMesh!;
            Assert.Equal(scrambled.VertexCount, res.VertexCount);
            Assert.Equal(scrambled.TriangleCount, res.TriangleCount);
            Assert.True(res.IsClosed());
            Assert.True(res.HasVertexNormals && res.HasVertexUVs && res.HasVertexColors && res.HasTriangleGroups);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(res));

            // Sequential first-use vertex fetch locality check.
            var seen = new bool[res.VertexCount];
            int nextExpected = 0;
            for (int i = 0; i < opt.ResultIndices.Length; ++i) {
                int v = opt.ResultIndices[i];
                if (!seen[v]) {
                    Assert.Equal(nextExpected, v);
                    seen[v] = true;
                    nextExpected++;
                }
            }
            Assert.Equal(res.VertexCount, nextExpected);

            // Verify every output triangle matches its exact source triangle positions, normals, UVs, colors, and group.
            for (int i = 0; i < res.TriangleCount; ++i) {
                int srcTid = opt.NewToOldTriangle[i];
                Assert.Equal(scrambled.GetTriangleGroup(srcTid), res.GetTriangleGroup(i));
                Index3i st = scrambled.GetTriangle(srcTid);
                Index3i dt = res.GetTriangle(i);
                for (int k = 0; k < 3; ++k) {
                    Assert.Equal(scrambled.GetVertex(st[k]), res.GetVertex(dt[k]));
                    Assert.Equal(scrambled.GetVertexNormal(st[k]), res.GetVertexNormal(dt[k]));
                    Assert.Equal(scrambled.GetVertexUV(st[k]), res.GetVertexUV(dt[k]));
                    Assert.Equal(scrambled.GetVertexColor(st[k]), res.GetVertexColor(dt[k]));
                }
            }
        }

        [Fact]
        public void MeshLayoutOptimizer_RawIndicesBoundsDeterminismReuseAndCancellation()
        {
            DMesh3 sphere = new Sphere3Generator_NormalizedCube { Radius = 1.0, EdgeVertices = 12 }.Generate().MakeDMesh();
            var raw = new int[sphere.TriangleCount * 3];
            int p = 0;
            foreach (int tid in sphere.TriangleIndices()) {
                Index3i tv = sphere.GetTriangle(tid);
                raw[p++] = tv.a; raw[p++] = tv.b; raw[p++] = tv.c;
            }
            int[] shuffled = ShuffleTriangles(raw, 99);

            // Boundary cache sizes 4 and 128 succeed; 3 and 129 fail.
            Assert.Equal(MeshLayoutOptimizerStatus.Success,
                MeshLayoutOptimizer.OptimizeIndices(shuffled, sphere.MaxVertexID, out _, out _, cacheSize: 4));
            Assert.Equal(MeshLayoutOptimizerStatus.Success,
                MeshLayoutOptimizer.OptimizeIndices(shuffled, sphere.MaxVertexID, out int[] opt128, out _, cacheSize: 128));
            Assert.Equal(shuffled.Length, opt128.Length);
            Assert.Equal(MeshLayoutOptimizerStatus.InvalidInput,
                MeshLayoutOptimizer.OptimizeIndices(shuffled, sphere.MaxVertexID, out _, out _, cacheSize: 3));
            Assert.Equal(MeshLayoutOptimizerStatus.InvalidInput,
                MeshLayoutOptimizer.OptimizeIndices(shuffled, sphere.MaxVertexID, out _, out _, cacheSize: 129));
            Assert.Equal(MeshLayoutOptimizerStatus.InvalidInput,
                MeshLayoutOptimizer.OptimizeIndices(new[] { 0, 1 }, 2, out _, out _));
            Assert.Equal(MeshLayoutOptimizerStatus.InvalidInput,
                MeshLayoutOptimizer.OptimizeIndices(new[] { 0, 1, 5 }, 3, out _, out _));

            // Repeated runs and instance reuse match bit-for-bit.
            var optA = new MeshLayoutOptimizer();
            optA.SetIndices(raw, sphere.MaxVertexID);
            Assert.True(optA.Compute());
            optA.SetIndices(shuffled, sphere.MaxVertexID);
            Assert.True(optA.Compute());

            var fresh = new MeshLayoutOptimizer();
            fresh.SetIndices(shuffled, sphere.MaxVertexID);
            Assert.True(fresh.Compute());
            Assert.Equal(fresh.ResultIndices, optA.ResultIndices);
            Assert.Equal(fresh.OldToNewVertex, optA.OldToNewVertex);

            // Mid-loop cancellation then reuse.
            int checks = 0;
            optA.Cancel = new ProgressCancel(() => ++checks >= 2);
            Assert.False(optA.Compute());
            Assert.Equal(MeshLayoutOptimizerStatus.Cancelled, optA.Status);
            Assert.Empty(optA.ResultIndices);
            optA.Cancel = null;
            Assert.True(optA.Compute());
            Assert.Equal(fresh.ResultIndices, optA.ResultIndices);

            // Similarity invariance (index order independent of 3D transform).
            foreach (Similarity s in Similarity.All()) {
                DMesh3 tr = Invariance.Transformed(sphere, s);
                var trOpt = new MeshLayoutOptimizer(tr);
                Assert.True(trOpt.Compute());
                var refOpt = new MeshLayoutOptimizer(sphere);
                Assert.True(refOpt.Compute());
                Assert.Equal(refOpt.ResultIndices, trOpt.ResultIndices);
            }
        }

        // ---- MeshAttributeBaker Tests ----

        [Fact]
        public void MeshAttributeBaker_SphereNormalMapAccuracy_AndOpenGLvsDirectXFlip()
        {
            DMesh3 low = MakeAtlasCubeSphere(1, 1.0);
            DMesh3 high = new Sphere3Generator_NormalizedCube { Radius = 1.0, EdgeVertices = 16 }.Generate().MakeDMesh();
            MeshNormals.QuickCompute(high);

            // Tilted plane high-poly guarantees non-zero green channel so OpenGL vs DirectX flip is strictly tested.
            DMesh3 flatLow = MakeTexturedQuad(false, 0.0);
            DMesh3 tiltedHigh = MakeHeightGrid(8, (x, y) => 0.25 * y);

            var glBaker = new MeshAttributeBaker(tiltedHigh, flatLow) {
                Width = 32,
                Height = 32,
                DilationPixels = 0,
                NormalConvention = NormalMapConvention.OpenGL,
                Channels = BakeChannels.TangentSpaceNormal | BakeChannels.ObjectSpaceNormal
            };
            Assert.True(glBaker.Compute(), glBaker.Error);
            Assert.True(glBaker.CoveredTexelCount > 500);

            var dxBaker = new MeshAttributeBaker(tiltedHigh, flatLow) {
                Width = 32,
                Height = 32,
                DilationPixels = 0,
                NormalConvention = NormalMapConvention.DirectX,
                Channels = BakeChannels.TangentSpaceNormal
            };
            Assert.True(dxBaker.Compute(), dxBaker.Error);

            double maxGreenAbs = 0.0;
            for (int i = 0; i < glBaker.CoverageMask.Length; ++i) {
                if (!glBaker.CoverageMask[i])
                    continue;
                int b = 3 * i;
                Assert.Equal(glBaker.TangentSpaceNormals[b], dxBaker.TangentSpaceNormals[b]);
                Assert.Equal(-glBaker.TangentSpaceNormals[b + 1], dxBaker.TangentSpaceNormals[b + 1]);
                Assert.Equal(glBaker.TangentSpaceNormals[b + 2], dxBaker.TangentSpaceNormals[b + 2]);
                if (Math.Abs(glBaker.TangentSpaceNormals[b + 1]) > maxGreenAbs)
                    maxGreenAbs = Math.Abs(glBaker.TangentSpaceNormals[b + 1]);
            }
            Assert.True(maxGreenAbs > 0.2, $"expected strong green slope component, got {maxGreenAbs}");

            // High-poly sphere baked onto low-poly atlas cube-sphere: object-space normal matches analytic radial direction.
            var sphereBaker = new MeshAttributeBaker(high, low) {
                Width = 64,
                Height = 64,
                CageOffset = 0.4,
                DilationPixels = 2,
                Channels = BakeChannels.TangentSpaceNormal | BakeChannels.ObjectSpaceNormal
            };
            Assert.True(sphereBaker.Compute(), sphereBaker.Error);
            Assert.True(sphereBaker.CoveredTexelCount > 1500);
            Assert.True(sphereBaker.DilatedTexelCount > 0);
            for (int i = 0; i < sphereBaker.CoverageMask.Length; ++i) {
                if (!sphereBaker.CoverageMask[i]) continue;
                int b = 3 * i;
                float nx = sphereBaker.TangentSpaceNormals[b], ny = sphereBaker.TangentSpaceNormals[b + 1], nz = sphereBaker.TangentSpaceNormals[b + 2];
                Assert.InRange(Math.Abs(Math.Sqrt(nx * nx + ny * ny + nz * nz) - 1.0), 0.0, 1e-5);
                Assert.True(nz > 0.4f, $"expected outward tangent-space z, got {nz}");
            }

            // RGBA8 encoding check.
            byte[] rgba = sphereBaker.EncodeTangentSpaceNormalsRgba8();
            Assert.Equal(64 * 64 * 4, rgba.Length);
        }

        [Fact]
        public void MeshAttributeBaker_AmbientOcclusion_ConcaveDarkerThanConvex()
        {
            DMesh3 convex = MakeAtlasCubeSphere(3, 1.0);
            DMesh3 concave = MakeConcaveBowl(10, 24, 1.0);

            var convexBake = new MeshAttributeBaker(convex, convex) {
                Width = 32,
                Height = 32,
                DilationPixels = 0,
                AoSampleCount = 24,
                AoMaxDistance = 2.0,
                Channels = BakeChannels.AmbientOcclusion
            };
            var concaveBake = new MeshAttributeBaker(concave, concave) {
                Width = 32,
                Height = 32,
                DilationPixels = 0,
                AoSampleCount = 24,
                AoMaxDistance = 2.0,
                Channels = BakeChannels.AmbientOcclusion
            };
            Assert.True(convexBake.Compute(), convexBake.Error);
            Assert.True(concaveBake.Compute(), concaveBake.Error);

            double meanConvex = MeanCovered(convexBake.AmbientOcclusion, convexBake.CoverageMask);
            double meanConcave = MeanCovered(concaveBake.AmbientOcclusion, concaveBake.CoverageMask);
            Assert.True(meanConvex > 0.9, $"expected convex sphere AO near 1, got {meanConvex}");
            Assert.True(meanConcave < meanConvex - 0.15, $"expected concave bowl darker: concave={meanConcave}, convex={meanConvex}");
            Assert.Equal(32 * 32 * 4, concaveBake.EncodeAoRgba8().Length);
        }

        [Fact]
        public void MeshAttributeBaker_SignedHeightAndCurvature_AndGutterDilation()
        {
            DMesh3 flatLow = MakeHeightGrid(2, (x, y) => 0.0);
            DMesh3 bumpHigh = MakeHeightGrid(4, (x, y) => 0.15);
            DMesh3 dipHigh = MakeHeightGrid(4, (x, y) => -0.10);

            var bumpBake = new MeshAttributeBaker(bumpHigh, flatLow) {
                Width = 24,
                Height = 24,
                CageOffset = 0.0,
                DilationPixels = 4,
                Channels = BakeChannels.SignedHeight | BakeChannels.Curvature
            };
            var dipBake = new MeshAttributeBaker(dipHigh, flatLow) {
                Width = 24,
                Height = 24,
                CageOffset = 0.3,
                DilationPixels = 0,
                Channels = BakeChannels.SignedHeight
            };
            Assert.True(bumpBake.Compute(), bumpBake.Error);
            Assert.True(dipBake.Compute(), dipBake.Error);

            double meanBump = MeanCovered(bumpBake.SignedHeight, bumpBake.CoverageMask);
            double meanDip = MeanCovered(dipBake.SignedHeight, dipBake.CoverageMask);
            Assert.InRange(meanBump, 0.149, 0.151);
            Assert.InRange(meanDip, -0.101, -0.099);
            Assert.True(bumpBake.DilatedTexelCount > 0);
            Assert.Equal(0, dipBake.DilatedTexelCount);

            // Check curvature signs: convex sphere > 0, concave bowl < 0, flat plane ~ 0, symmetric saddle ~ 0.
            DMesh3 sphere = MakeAtlasCubeSphere(4, 1.0);
            DMesh3 bowl = MakeConcaveBowl(10, 24, 1.0);
            DMesh3 saddle = MakeHeightGrid(12, (x, y) => 0.3 * (x * x - y * y));

            var cSphere = BakeCurvature(sphere);
            var cBowl = BakeCurvature(bowl);
            var cFlat = BakeCurvature(flatLow);
            var cSaddle = BakeCurvature(saddle);

            Assert.True(cSphere > 0.5, $"expected positive curvature on convex sphere, got {cSphere}");
            Assert.True(cBowl < -0.5, $"expected negative curvature on concave bowl, got {cBowl}");
            Assert.InRange(Math.Abs(cFlat), 0.0, 1e-4);
            Assert.True(Math.Abs(cSaddle) < Math.Abs(cSphere) * 0.25, $"expected near-zero mean curvature on symmetric saddle, got {cSaddle}");
        }

        static double BakeCurvature(DMesh3 mesh)
        {
            var baker = new MeshAttributeBaker(mesh, mesh) {
                Width = 24,
                Height = 24,
                DilationPixels = 0,
                Channels = BakeChannels.Curvature
            };
            Assert.True(baker.Compute(), baker.Error);
            return MeanCovered(baker.Curvature, baker.CoverageMask);
        }

        [Fact]
        public void MeshAttributeBaker_SimilarityExtremeScalesReuseCancellationAndParallel()
        {
            DMesh3 low = MakeAtlasCubeSphere(2, 1.0);
            DMesh3 high = MakeAtlasCubeSphere(4, 1.0);

            var ser = new MeshAttributeBaker(high, low) {
                Width = 32,
                Height = 32,
                SuperSampling = 2,
                DilationPixels = 2,
                AoSampleCount = 8,
                Parallel = false,
                Channels = BakeChannels.All
            };
            var par = new MeshAttributeBaker(high, low) {
                Width = 32,
                Height = 32,
                SuperSampling = 2,
                DilationPixels = 2,
                AoSampleCount = 8,
                Parallel = true,
                Channels = BakeChannels.All
            };
            Assert.True(ser.Compute(), ser.Error);
            Assert.True(par.Compute(), par.Error);
            Assert.Equal(ser.CoverageMask, par.CoverageMask);
            Assert.Equal(ser.TangentSpaceNormals, par.TangentSpaceNormals);
            Assert.Equal(ser.ObjectSpaceNormals, par.ObjectSpaceNormals);
            Assert.Equal(ser.AmbientOcclusion, par.AmbientOcclusion);
            Assert.Equal(ser.SignedHeight, par.SignedHeight);
            Assert.Equal(ser.Curvature, par.Curvature);

            // Extreme 2^k scales (2^-540, 2^540) are bit-identical for dimensionless channels;
            // float32 SignedHeight is compared after unscaling where 2^k fits in float32 range.
            double[] pow2Scales = { Math.Pow(2.0, -540), Math.Pow(2.0, 540), 1.0 / 1024.0, 1024.0 };
            foreach (double sc in pow2Scales) {
                var b = new MeshAttributeBaker(MakeScaledCopy(high, sc, Vector3d.Zero), MakeScaledCopy(low, sc, Vector3d.Zero)) {
                    Width = 32,
                    Height = 32,
                    SuperSampling = 2,
                    DilationPixels = 2,
                    AoSampleCount = 8,
                    Channels = BakeChannels.All
                };
                Assert.True(b.Compute(), b.Error);
                Assert.Equal(ser.CoverageMask, b.CoverageMask);
                Assert.Equal(ser.TangentSpaceNormals, b.TangentSpaceNormals);
                Assert.Equal(ser.ObjectSpaceNormals, b.ObjectSpaceNormals);
                Assert.Equal(ser.AmbientOcclusion, b.AmbientOcclusion);
                Assert.Equal(ser.Curvature, b.Curvature);
                if (sc >= 1.0 / 1024.0 && sc <= 1024.0) {
                    for (int i = 0; i < ser.SignedHeight.Length; ++i)
                        Assert.Equal(ser.SignedHeight[i], (float)(b.SignedHeight[i] / sc));
                }
            }

            // Far-from-origin (1e8) bake remains finite and matches local unit normals/AO.
            var farOffset = new Vector3d(1e8, -5e7, 2e7);
            var farBaker = new MeshAttributeBaker(MakeScaledCopy(high, 1.0, farOffset), MakeScaledCopy(low, 1.0, farOffset)) {
                Width = 32,
                Height = 32,
                DilationPixels = 2,
                AoSampleCount = 8,
                Channels = BakeChannels.All
            };
            Assert.True(farBaker.Compute(), farBaker.Error);
            Assert.True(farBaker.CoveredTexelCount > 200);
            for (int i = 0; i < farBaker.TangentSpaceNormals.Length; ++i)
                Assert.True(MathUtil.IsFinite(farBaker.TangentSpaceNormals[i]));
            for (int i = 0; i < farBaker.AmbientOcclusion.Length; ++i)
                Assert.True(MathUtil.IsFinite(farBaker.AmbientOcclusion[i]));

            // Similarity.All invariance check.
            foreach (Similarity s in Similarity.All()) {
                var sb = new MeshAttributeBaker(Invariance.Transformed(high, s), Invariance.Transformed(low, s)) {
                    Width = 24,
                    Height = 24,
                    DilationPixels = 0,
                    AoSampleCount = 8,
                    Channels = BakeChannels.TangentSpaceNormal | BakeChannels.AmbientOcclusion | BakeChannels.Curvature
                };
                Assert.True(sb.Compute(), $"{s.Name}: {sb.Error}");
                Assert.True(sb.CoveredTexelCount > 100);
                if (s.IsExact) {
                    var refB = new MeshAttributeBaker(high, low) {
                        Width = 24,
                        Height = 24,
                        DilationPixels = 0,
                        AoSampleCount = 8,
                        Channels = BakeChannels.TangentSpaceNormal | BakeChannels.AmbientOcclusion | BakeChannels.Curvature
                    };
                    Assert.True(refB.Compute());
                    Assert.Equal(refB.TangentSpaceNormals, sb.TangentSpaceNormals);
                    Assert.Equal(refB.AmbientOcclusion, sb.AmbientOcclusion);
                    Assert.Equal(refB.Curvature, sb.Curvature);
                }
            }

            // Reuse matches fresh instance, and mid-loop cancellation leaves instance reusable.
            var reused = new MeshAttributeBaker(MakeTexturedQuad(), MakeTexturedQuad()) { Width = 8, Height = 8, DilationPixels = 0 };
            Assert.True(reused.Compute());
            reused.HighPoly = high;
            reused.LowPoly = low;
            reused.Width = 32;
            reused.Height = 32;
            reused.SuperSampling = 2;
            reused.DilationPixels = 2;
            reused.AoSampleCount = 8;
            reused.Channels = BakeChannels.All;
            Assert.True(reused.Compute());
            Assert.Equal(ser.TangentSpaceNormals, reused.TangentSpaceNormals);

            int checks = 0;
            reused.Cancel = new ProgressCancel(() => ++checks >= 3);
            Assert.False(reused.Compute());
            Assert.Equal(MeshAttributeBakerStatus.Cancelled, reused.Status);
            Assert.Empty(reused.TangentSpaceNormals);
            reused.Cancel = null;
            Assert.True(reused.Compute());
            Assert.Equal(ser.TangentSpaceNormals, reused.TangentSpaceNormals);

            // Validation caps.
            Assert.False(new MeshAttributeBaker(high, low) { Width = MeshAttributeBaker.MaxResolution + 1, Height = 8 }.Compute());
            Assert.False(new MeshAttributeBaker(high, low) { Width = 8, Height = 8, SuperSampling = 3 }.Compute());
            Assert.False(new MeshAttributeBaker(high, low) { Width = 8, Height = 8, AoSampleCount = 0, Channels = BakeChannels.AmbientOcclusion }.Compute());
            Assert.False(new MeshAttributeBaker(high, low) { Width = 8, Height = 8, AoSampleCount = MeshAttributeBaker.MaxAoSampleCount + 1, Channels = BakeChannels.AmbientOcclusion }.Compute());
            Assert.False(new MeshAttributeBaker(high, low) { Width = 8, Height = 8, DilationPixels = MeshAttributeBaker.MaxDilationPixels + 1 }.Compute());
            Assert.False(new MeshAttributeBaker(high, low) { Width = 8, Height = 8, CageOffset = -0.1 }.Compute());
        }

        static double MeanCovered(float[] values, bool[] mask)
        {
            double sum = 0.0;
            int count = 0;
            for (int i = 0; i < mask.Length; ++i) {
                if (mask[i]) {
                    sum += values[i];
                    count++;
                }
            }
            Assert.True(count > 0, "expected at least one covered texel");
            return sum / count;
        }
    }
}
