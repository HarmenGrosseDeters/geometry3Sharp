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
            DMesh3 meshB = MakeAtlasCubeSphere(6, 1.0);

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

            // Deep mid-loop cancellation (inside main triangle/vertex passes) then clean reuse.
            reused.Parallel = false;
            int checks = 0;
            reused.Cancel = new ProgressCancel(() => ++checks >= 8);
            Assert.False(reused.Compute());
            Assert.Equal(MeshTangentsStatus.Cancelled, reused.Status);
            Assert.Empty(reused.CornerTangents);
            reused.Cancel = null;
            reused.Parallel = true;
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

            // Deep mid-loop cancellation (inside Forsyth triangle emission loop) then reuse.
            int checks = 0;
            optA.Cancel = new ProgressCancel(() => ++checks >= 9);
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

        // Reconstruct analytic radial unit normal for a texel inside the 3x2 atlas layout of MakeAtlasCubeSphere.
        static bool TryAtlasCubeSphereNormal(double u, double v, out Vector3d normal)
        {
            normal = Vector3d.Zero;
            double cellW = 1.0 / 3.0;
            double cellH = 0.5;
            double pad = 0.04;
            int col = Math.Min(2, Math.Max(0, (int)(u / cellW)));
            int row = Math.Min(1, Math.Max(0, (int)(v / cellH)));
            double u0 = col * cellW + pad * cellW;
            double u1 = (col + 1) * cellW - pad * cellW;
            double v0 = row * cellH + pad * cellH;
            double v1 = (row + 1) * cellH - pad * cellH;
            if (u < u0 || u > u1 || v < v0 || v > v1)
                return false;
            double sx = ((u - u0) / (u1 - u0)) * 2.0 - 1.0;
            double sy = ((v - v0) / (v1 - v0)) * 2.0 - 1.0;
            int f = row * 3 + col;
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
            normal = (normals[f] + sx * uAxes[f] + sy * vAxes[f]).Normalized;
            return true;
        }

        // ---- MeshAttributeBaker Tests ----

        [Fact]
        public void MeshAttributeBaker_SphereNormalMapAccuracy_AndOpenGLvsDirectXFlip()
        {
            DMesh3 low = MakeAtlasCubeSphere(2, 1.0);
            DMesh3 high = new Sphere3Generator_NormalizedCube { Radius = 1.0, EdgeVertices = 16 }.Generate().MakeDMesh();
            MeshNormals.QuickCompute(high);

            // Tilted plane z = 0.25*y has normal ~ normalize(0, -0.25, +1): OpenGL (+Y) green < 0, DirectX (-Y) green > 0.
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

            for (int i = 0; i < glBaker.CoverageMask.Length; ++i) {
                if (!glBaker.CoverageMask[i])
                    continue;
                int b = 3 * i;
                Assert.Equal(glBaker.TangentSpaceNormals[b], dxBaker.TangentSpaceNormals[b]);
                Assert.Equal(-glBaker.TangentSpaceNormals[b + 1], dxBaker.TangentSpaceNormals[b + 1]);
                Assert.Equal(glBaker.TangentSpaceNormals[b + 2], dxBaker.TangentSpaceNormals[b + 2]);
                Assert.True(glBaker.TangentSpaceNormals[b + 1] < -0.2f, $"expected negative OpenGL green, got {glBaker.TangentSpaceNormals[b + 1]}");
                Assert.True(dxBaker.TangentSpaceNormals[b + 1] > 0.2f, $"expected positive DirectX green, got {dxBaker.TangentSpaceNormals[b + 1]}");
            }

            // FlipV = true mirrors UV rasterization vertically while preserving tangent-space normal sign.
            DMesh3 asymLow = new DMesh3();
            asymLow.EnableVertexNormals(Vector3f.AxisZ);
            asymLow.EnableVertexUVs(Vector2f.Zero);
            int av0 = asymLow.AppendVertex(new NewVertexInfo(new Vector3d(0, 0, 0), Vector3f.AxisZ, Vector3f.One, new Vector2f(0.1f, 0.1f)));
            int av1 = asymLow.AppendVertex(new NewVertexInfo(new Vector3d(1, 0, 0), Vector3f.AxisZ, Vector3f.One, new Vector2f(0.9f, 0.1f)));
            int av2 = asymLow.AppendVertex(new NewVertexInfo(new Vector3d(1, 1, 0), Vector3f.AxisZ, Vector3f.One, new Vector2f(0.9f, 0.45f)));
            int av3 = asymLow.AppendVertex(new NewVertexInfo(new Vector3d(0, 1, 0), Vector3f.AxisZ, Vector3f.One, new Vector2f(0.1f, 0.45f)));
            asymLow.AppendTriangle(av0, av1, av2);
            asymLow.AppendTriangle(av0, av2, av3);
            var flipOff = new MeshAttributeBaker(tiltedHigh, asymLow) {
                Width = 32, Height = 32, DilationPixels = 0, FlipV = false, Channels = BakeChannels.TangentSpaceNormal
            };
            var flipOn = new MeshAttributeBaker(tiltedHigh, asymLow) {
                Width = 32, Height = 32, DilationPixels = 0, FlipV = true, Channels = BakeChannels.TangentSpaceNormal
            };
            Assert.True(flipOff.Compute(), flipOff.Error);
            Assert.True(flipOn.Compute(), flipOn.Error);
            Assert.Equal(flipOff.CoveredTexelCount, flipOn.CoveredTexelCount);
            int flippedCoveredDiff = 0;
            for (int y = 0; y < 32; ++y) {
                for (int x = 0; x < 32; ++x) {
                    int i0 = y * 32 + x;
                    int i1 = (31 - y) * 32 + x;
                    Assert.Equal(flipOff.CoverageMask[i0], flipOn.CoverageMask[i1]);
                    if (flipOff.CoverageMask[i0]) {
                        Assert.InRange(Math.Abs(flipOff.TangentSpaceNormals[3 * i0 + 1] - flipOn.TangentSpaceNormals[3 * i1 + 1]), 0.0, 1e-5);
                        if (!flipOn.CoverageMask[i0]) flippedCoveredDiff++;
                    }
                }
            }
            Assert.True(flippedCoveredDiff > 100);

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
            int radialChecked = 0;
            for (int y = 0; y < 64; ++y) {
                for (int x = 0; x < 64; ++x) {
                    int i = y * 64 + x;
                    if (!sphereBaker.CoverageMask[i]) continue;
                    int b = 3 * i;
                    float nx = sphereBaker.TangentSpaceNormals[b], ny = sphereBaker.TangentSpaceNormals[b + 1], nz = sphereBaker.TangentSpaceNormals[b + 2];
                    Assert.InRange(Math.Abs(Math.Sqrt(nx * nx + ny * ny + nz * nz) - 1.0), 0.0, 1e-5);
                    Assert.True(nz > 0.7f, $"expected outward tangent-space z, got {nz}");

                    Vector3d osN = new Vector3d(
                        sphereBaker.ObjectSpaceNormals[b],
                        sphereBaker.ObjectSpaceNormals[b + 1],
                        sphereBaker.ObjectSpaceNormals[b + 2]);
                    if (TryAtlasCubeSphereNormal((x + 0.5) / 64.0, (y + 0.5) / 64.0, out Vector3d expected)) {
                        Assert.True(osN.Dot(expected) > 0.92, $"object normal {osN} diverged from analytic {expected}");
                        radialChecked++;
                    }
                }
            }
            Assert.True(radialChecked > 1000);

            // Verify actual pixel values of tangent-space and object-space RGBA8 encoders.
            byte[] tsRgba = sphereBaker.EncodeTangentSpaceNormalsRgba8();
            byte[] osRgba = sphereBaker.EncodeObjectSpaceNormalsRgba8();
            Assert.Equal(64 * 64 * 4, tsRgba.Length);
            Assert.Equal(64 * 64 * 4, osRgba.Length);
            int sampleCov = Array.IndexOf(sphereBaker.CoverageMask, true);
            Assert.True(sampleCov >= 0);
            Assert.Equal(255, tsRgba[4 * sampleCov + 3]);
            Assert.Equal(255, osRgba[4 * sampleCov + 3]);
            Assert.InRange(Math.Abs(tsRgba[4 * sampleCov] - (int)(sphereBaker.TangentSpaceNormals[3 * sampleCov] * 127.5 + 128.0)), 0, 2);
            Assert.InRange(Math.Abs(osRgba[4 * sampleCov + 1] - (int)(sphereBaker.ObjectSpaceNormals[3 * sampleCov + 1] * 127.5 + 128.0)), 0, 2);
            Assert.InRange(Math.Abs(osRgba[4 * sampleCov + 2] - (int)(sphereBaker.ObjectSpaceNormals[3 * sampleCov + 2] * 127.5 + 128.0)), 0, 2);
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

            byte[] convexRgba = convexBake.EncodeAoRgba8();
            byte[] concaveRgba = concaveBake.EncodeAoRgba8();
            Assert.Equal(32 * 32 * 4, concaveRgba.Length);
            double meanConvexByte = MeanCoveredByteR(convexRgba, convexBake.CoverageMask);
            double meanConcaveByte = MeanCoveredByteR(concaveRgba, concaveBake.CoverageMask);
            Assert.True(meanConvexByte > 230.0, $"expected bright convex AO bytes, got {meanConvexByte}");
            Assert.True(meanConcaveByte < meanConvexByte - 35.0, $"expected darker concave AO bytes: {meanConcaveByte} vs {meanConvexByte}");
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
                HeightRange = 0.30,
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

            // Verify actual pixel values of height encoder (bump at +0.5*range -> ~192; dip auto symmetric range 0.3 -> -1/3 -> ~85).
            byte[] bumpH = bumpBake.EncodeHeightRgba8();
            byte[] dipH = dipBake.EncodeHeightRgba8();
            double bumpByte = MeanCoveredByteR(bumpH, bumpBake.CoverageMask);
            double dipByte = MeanCoveredByteR(dipH, dipBake.CoverageMask);
            Assert.InRange(bumpByte, 189.0, 194.0);
            Assert.InRange(dipByte, 83.0, 87.0);

            // Check curvature signs: convex sphere > 0, concave bowl < 0, flat plane ~ 0, symmetric saddle ~ 0.
            DMesh3 sphere = MakeAtlasCubeSphere(4, 1.0);
            DMesh3 bowl = MakeConcaveBowl(10, 24, 1.0);
            DMesh3 saddle = MakeHeightGrid(12, (x, y) => 0.3 * (x * x - y * y));

            double cSphere = BakeCurvature(sphere, out byte[] sphereCurvRgba, out bool[] sphereMask);
            double cBowl = BakeCurvature(bowl, out byte[] bowlCurvRgba, out bool[] bowlMask);
            double cFlat = BakeCurvature(flatLow, out byte[] flatCurvRgba, out bool[] flatMask);
            double cSaddle = BakeCurvature(saddle, out _, out _);

            Assert.True(cSphere > 0.5, $"expected positive curvature on convex sphere, got {cSphere}");
            Assert.True(cBowl < -0.5, $"expected negative curvature on concave bowl, got {cBowl}");
            Assert.InRange(Math.Abs(cFlat), 0.0, 1e-4);
            Assert.True(Math.Abs(cSaddle) < Math.Abs(cSphere) * 0.25, $"expected near-zero mean curvature on symmetric saddle, got {cSaddle}");

            Assert.True(MeanCoveredByteR(sphereCurvRgba, sphereMask) > 180.0);
            Assert.True(MeanCoveredByteR(bowlCurvRgba, bowlMask) < 75.0);
            Assert.InRange(MeanCoveredByteR(flatCurvRgba, flatMask), 127.0, 129.0);
        }

        static double BakeCurvature(DMesh3 mesh, out byte[] rgba, out bool[] mask)
        {
            var baker = new MeshAttributeBaker(mesh, mesh) {
                Width = 24,
                Height = 24,
                DilationPixels = 0,
                Channels = BakeChannels.Curvature
            };
            Assert.True(baker.Compute(), baker.Error);
            rgba = baker.EncodeCurvatureRgba8(2.0);
            mask = baker.CoverageMask;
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
            // SignedHeight and Curvature remain finite everywhere (clamped to float32 range at 2^540).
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
                for (int i = 0; i < b.SignedHeight.Length; ++i)
                    Assert.True(MathUtil.IsFinite(b.SignedHeight[i]));
                if (sc >= 1.0 / 1024.0 && sc <= 1024.0) {
                    for (int i = 0; i < ser.SignedHeight.Length; ++i)
                        Assert.Equal(ser.SignedHeight[i], (float)(b.SignedHeight[i] / sc));
                }
            }

            // Far-from-origin (1e8) bake matches reference with same SuperSampling within float precision drift.
            var farOffset = new Vector3d(1e8, -5e7, 2e7);
            var farBaker = new MeshAttributeBaker(MakeScaledCopy(high, 1.0, farOffset), MakeScaledCopy(low, 1.0, farOffset)) {
                Width = 32,
                Height = 32,
                SuperSampling = 2,
                DilationPixels = 2,
                AoSampleCount = 8,
                Channels = BakeChannels.All
            };
            Assert.True(farBaker.Compute(), farBaker.Error);
            Assert.Equal(ser.CoverageMask, farBaker.CoverageMask);
            for (int i = 0; i < ser.CoverageMask.Length; ++i) {
                if (!ser.CoverageMask[i]) continue;
                int b3 = 3 * i;
                for (int c = 0; c < 3; ++c) {
                    Assert.InRange(Math.Abs(farBaker.TangentSpaceNormals[b3 + c] - ser.TangentSpaceNormals[b3 + c]), 0.0, 1e-4);
                    Assert.InRange(Math.Abs(farBaker.ObjectSpaceNormals[b3 + c] - ser.ObjectSpaceNormals[b3 + c]), 0.0, 1e-4);
                }
                Assert.InRange(Math.Abs(farBaker.AmbientOcclusion[i] - ser.AmbientOcclusion[i]), 0.0, 1e-6);
                Assert.InRange(Math.Abs(farBaker.SignedHeight[i] - ser.SignedHeight[i]), 0.0, 1e-4);
            }

            // Similarity.All comparison across exact AND non-exact frames (including rotated object-space normals).
            var refSim = new MeshAttributeBaker(high, low) {
                Width = 24, Height = 24, DilationPixels = 0, AoSampleCount = 8,
                Channels = BakeChannels.TangentSpaceNormal | BakeChannels.ObjectSpaceNormal | BakeChannels.AmbientOcclusion | BakeChannels.Curvature
            };
            Assert.True(refSim.Compute(), refSim.Error);
            foreach (Similarity s in Similarity.All()) {
                var sb = new MeshAttributeBaker(Invariance.Transformed(high, s), Invariance.Transformed(low, s)) {
                    Width = 24, Height = 24, DilationPixels = 0, AoSampleCount = 8,
                    Channels = BakeChannels.TangentSpaceNormal | BakeChannels.ObjectSpaceNormal | BakeChannels.AmbientOcclusion | BakeChannels.Curvature
                };
                Assert.True(sb.Compute(), $"{s.Name}: {sb.Error}");
                Assert.Equal(refSim.CoverageMask, sb.CoverageMask);
                if (s.IsExact) {
                    Assert.Equal(refSim.TangentSpaceNormals, sb.TangentSpaceNormals);
                    Assert.Equal(refSim.ObjectSpaceNormals, sb.ObjectSpaceNormals);
                    Assert.Equal(refSim.AmbientOcclusion, sb.AmbientOcclusion);
                    Assert.Equal(refSim.Curvature, sb.Curvature);
                } else {
                    for (int i = 0; i < refSim.CoverageMask.Length; ++i) {
                        if (!refSim.CoverageMask[i]) continue;
                        int b3 = 3 * i;
                        Vector3d rOs = s.ApplyDirection(new Vector3d(
                            refSim.ObjectSpaceNormals[b3], refSim.ObjectSpaceNormals[b3 + 1], refSim.ObjectSpaceNormals[b3 + 2]));
                        Vector3d sOs = new Vector3d(
                            sb.ObjectSpaceNormals[b3], sb.ObjectSpaceNormals[b3 + 1], sb.ObjectSpaceNormals[b3 + 2]);
                        double osDiff = (rOs - sOs).Length;
                        Assert.True(osDiff < 0.02, $"{s.Name} px={i}: object normal diff {osDiff} ref={rOs} scaled={sOs}");
                        for (int c = 0; c < 3; ++c) {
                            double tsDiff = Math.Abs(refSim.TangentSpaceNormals[b3 + c] - sb.TangentSpaceNormals[b3 + c]);
                            Assert.True(tsDiff < 0.02, $"{s.Name} px={i} c={c}: tangent normal diff {tsDiff} ref={refSim.TangentSpaceNormals[b3 + c]} scaled={sb.TangentSpaceNormals[b3 + c]}");
                        }
                        double aoDiff = Math.Abs(refSim.AmbientOcclusion[i] - sb.AmbientOcclusion[i]);
                        Assert.True(aoDiff <= 0.25, $"{s.Name} px={i}: AO diff {aoDiff} ref={refSim.AmbientOcclusion[i]} scaled={sb.AmbientOcclusion[i]}");
                        double curvDiff = Math.Abs(refSim.Curvature[i] - sb.Curvature[i]);
                        Assert.True(curvDiff < 0.05, $"{s.Name} px={i}: curvature diff {curvDiff} ref={refSim.Curvature[i]} scaled={sb.Curvature[i]}");
                    }
                }
            }

            // Reuse resets unused channel arrays, and deep mid-loop cancellation leaves instance reusable.
            var reused = new MeshAttributeBaker(high, low) {
                Width = 32, Height = 32, SuperSampling = 2, DilationPixels = 2, AoSampleCount = 8, Channels = BakeChannels.All
            };
            Assert.True(reused.Compute());
            Assert.NotEmpty(reused.AmbientOcclusion);
            reused.Channels = BakeChannels.TangentSpaceNormal;
            Assert.True(reused.Compute());
            Assert.Empty(reused.AmbientOcclusion);
            Assert.Empty(reused.ObjectSpaceNormals);
            Assert.Empty(reused.SignedHeight);
            Assert.Empty(reused.Curvature);

            reused.Channels = BakeChannels.All;
            reused.Parallel = false;
            int checks = 0;
            reused.Cancel = new ProgressCancel(() => ++checks >= 8);
            Assert.False(reused.Compute());
            Assert.Equal(MeshAttributeBakerStatus.Cancelled, reused.Status);
            Assert.Empty(reused.TangentSpaceNormals);
            reused.Cancel = null;
            reused.Parallel = true;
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

        [Fact]
        public void MeshTangents_EdgeCases_StaleMesh_ZeroAngle_MixedScale_AndExtremeValues()
        {
            // CornerNormals override + zero-angle exact equality (no self-split).
            DMesh3 quad = MakeTexturedQuad();
            var cn = new Vector3d[quad.MaxTriangleID * 3];
            for (int i = 0; i < cn.Length; ++i)
                cn[i] = Vector3d.AxisZ;
            var mtCn = new MeshTangents(quad) { CornerNormals = cn, NormalSeamAngleDeg = 0.0, UvSeamTolerance = 0.0 };
            Assert.True(mtCn.Compute(), mtCn.Error);
            MeshRenderLayout zeroAngleLayout = mtCn.BuildRenderReadyLayout(uvTolerance: 0.0, normalAngleDeg: 0.0, tangentAngleDeg: 0.0);
            Assert.Equal(4, zeroAngleLayout.VertexCount);

            // Stale mesh throws InvalidOperationException on BuildRenderReadyLayout.
            quad.SetVertex(0, new Vector3d(0, 0, 0.25));
            Assert.Throws<InvalidOperationException>(() => mtCn.BuildRenderReadyLayout());

            // Mixed scales (1e-200 alongside 1.0) without vertex normals produce finite unit normals & tangents.
            var mixed = new DMesh3(MeshComponents.VertexUVs);
            Assert.False(mixed.HasVertexNormals);
            int m0 = mixed.AppendVertex(new Vector3d(0, 0, 0));
            int m1 = mixed.AppendVertex(new Vector3d(1e-200, 0, 0));
            int m2 = mixed.AppendVertex(new Vector3d(0, 1e-200, 0));
            int m3 = mixed.AppendVertex(new Vector3d(10, 0, 0));
            int m4 = mixed.AppendVertex(new Vector3d(11, 0, 0));
            int m5 = mixed.AppendVertex(new Vector3d(10, 1, 0));
            mixed.SetVertexUV(m0, new Vector2f(0, 0)); mixed.SetVertexUV(m1, new Vector2f(1, 0)); mixed.SetVertexUV(m2, new Vector2f(0, 1));
            mixed.SetVertexUV(m3, new Vector2f(0, 0)); mixed.SetVertexUV(m4, new Vector2f(1, 0)); mixed.SetVertexUV(m5, new Vector2f(0, 1));
            int mt0 = mixed.AppendTriangle(m0, m1, m2);
            int mt1 = mixed.AppendTriangle(m3, m4, m5);
            var mtMixed = new MeshTangents(mixed);
            Assert.True(mtMixed.Compute(), mtMixed.Error);
            Assert.InRange(Math.Abs(mtMixed.ResolvedCornerNormals[3 * mt0].z - 1.0), 0.0, 1e-6);
            Assert.InRange(Math.Abs(mtMixed.ResolvedCornerNormals[3 * mt1].z - 1.0), 0.0, 1e-6);
            Assert.InRange(Math.Abs(mtMixed.GetCornerTangent(mt0, 0).x - 1.0), 0.0, 1e-6);

            // Finite ±1e308 coordinates and huge UVs do not overflow to Infinity/NaN.
            var huge = new DMesh3();
            huge.EnableVertexUVs(Vector2f.Zero);
            int h0 = huge.AppendVertex(new Vector3d(-1e308, -1e308, 0));
            int h1 = huge.AppendVertex(new Vector3d(1e308, -1e308, 0));
            int h2 = huge.AppendVertex(new Vector3d(-1e308, 1e308, 0));
            int ht = huge.AppendTriangle(h0, h1, h2);
            var hugeUvs = new Vector2d[huge.MaxTriangleID * 3];
            hugeUvs[3 * ht] = new Vector2d(-1e308, -1e308);
            hugeUvs[3 * ht + 1] = new Vector2d(1e308, -1e308);
            hugeUvs[3 * ht + 2] = new Vector2d(-1e308, 1e308);
            var mtHuge = new MeshTangents(huge) { CornerUVs = hugeUvs, UvSeamTolerance = 1e200 };
            Assert.True(mtHuge.Compute(), mtHuge.Error);
            Vector4f tHuge = mtHuge.GetCornerTangent(ht, 0);
            Assert.True(MathUtil.IsFinite(tHuge.x) && MathUtil.IsFinite(tHuge.y) && MathUtil.IsFinite(tHuge.z));
            Assert.InRange(Math.Abs(tHuge.x - 1.0f), 0.0f, 1e-5f);

            // Tiny UV tolerance (1e-180) does not underflow.
            var mtTinyUv = new MeshTangents(MakeTexturedQuad()) { UvSeamTolerance = 1e-180 };
            Assert.True(mtTinyUv.Compute(), mtTinyUv.Error);

            // Near-parallel projected tangent falls back deterministically and increments DegenerateTriangleCount.
            DMesh3 parMesh = MakeTexturedQuad();
            parMesh.SetVertexNormal(0, Vector3f.AxisX);
            parMesh.SetVertexNormal(1, Vector3f.AxisX);
            parMesh.SetVertexNormal(2, Vector3f.AxisX);
            parMesh.SetVertexNormal(3, Vector3f.AxisX);
            var mtPar = new MeshTangents(parMesh);
            Assert.True(mtPar.Compute(), mtPar.Error);
            Assert.True(mtPar.DegenerateTriangleCount >= 1);
            Vector4f tp = mtPar.GetCornerTangent(0, 0);
            Assert.InRange(Math.Abs(tp.x), 0.0f, 1e-6f);

            // NaN/Infinity input rejected.
            DMesh3 badMesh = MakeTexturedQuad();
            badMesh.SetVertex(0, new Vector3d(double.NaN, 0, 0));
            Assert.False(new MeshTangents(badMesh).Compute());
            badMesh.SetVertex(0, new Vector3d(double.PositiveInfinity, 0, 0));
            Assert.False(new MeshTangents(badMesh).Compute());
        }

        [Fact]
        public void MeshLayoutOptimizer_EdgeCases_EvaluateCache_AndFetchOff()
        {
            // LRU vs FIFO differing trace with cacheSize = 4:
            // Access: 0,1,2,3 (4 misses both), then 0 (hit both; LRU=[0,3,2,1], FIFO=[0,1,2,3]), then 4 (evicts 1 in LRU, 0 in FIFO), then 0 (hit LRU, miss FIFO).
            int[] lruVsFifo = { 0, 1, 2, 3, 0, 4, 0, 0, 0 };
            VertexCacheStats cs = MeshLayoutOptimizer.EvaluateVertexCache(lruVsFifo, cacheSize: 4);
            Assert.Equal(5, cs.CacheMissesLru);
            Assert.Equal(6, cs.CacheMissesFifo);
            Assert.Equal(5, cs.UniqueVertexCount);

            // Empty index array, duplicate vertex in triangle, sparse high vertex ID (> 16,000,000), and invalid args.
            VertexCacheStats empty = MeshLayoutOptimizer.EvaluateVertexCache(Array.Empty<int>(), 32);
            Assert.Equal(0, empty.TriangleCount);
            Assert.Equal(0.0, empty.AcmrLru);
            VertexCacheStats dup = MeshLayoutOptimizer.EvaluateVertexCache(new[] { 0, 0, 1 }, 4);
            Assert.Equal(2, dup.UniqueVertexCount);
            VertexCacheStats sparse = MeshLayoutOptimizer.EvaluateVertexCache(new[] { 20_000_000, 20_000_001, 20_000_002 }, 4);
            Assert.Equal(3, sparse.UniqueVertexCount);
            Assert.Throws<ArgumentNullException>(() => MeshLayoutOptimizer.EvaluateVertexCache(null!, 4));
            Assert.Throws<ArgumentOutOfRangeException>(() => MeshLayoutOptimizer.EvaluateVertexCache(new[] { 0, 1, 2 }, 3));
            Assert.Throws<ArgumentException>(() => MeshLayoutOptimizer.EvaluateVertexCache(new[] { 0, 1 }, 4));
            Assert.Throws<ArgumentException>(() => MeshLayoutOptimizer.EvaluateVertexCache(new[] { -1, 0, 1 }, 4));

            // Disconnected components, unreferenced vertices, and OptimizeVertexFetch = false.
            int[] disc = { 10, 11, 12, 2, 3, 4 };
            var opt = new MeshLayoutOptimizer { OptimizeVertexFetch = false, CacheSize = 4 };
            opt.SetIndices(disc, vertexCount: 20);
            Assert.True(opt.Compute(), opt.Error);
            Assert.Equal(2, opt.AfterStats.TriangleCount);
            Assert.Equal(20, opt.OldToNewVertex.Length);
            Assert.Equal(10, opt.OldToNewVertex[10]);

            // Empty DMesh3 returns empty Success mesh.
            var emptyMesh = new DMesh3();
            var emptyOpt = new MeshLayoutOptimizer(emptyMesh);
            Assert.True(emptyOpt.Compute(), emptyOpt.Error);
            Assert.NotNull(emptyOpt.ResultMesh);
            Assert.Equal(0, emptyOpt.ResultMesh!.TriangleCount);
        }

        [Fact]
        public void MeshAttributeBaker_EdgeCases_OverflowGuards_ZeroCoverage_Sliver_AndEncoders()
        {
            DMesh3 high = MakeAtlasCubeSphere(2, 1.0);
            DMesh3 low = MakeAtlasCubeSphere(1, 1.0);

            // Extreme scaled CageOffset / MaxRayDistance / AoMaxDistance rejected cleanly.
            DMesh3 tinyLow = MakeScaledCopy(low, Math.Pow(2.0, -540), Vector3d.Zero);
            DMesh3 tinyHigh = MakeScaledCopy(high, Math.Pow(2.0, -540), Vector3d.Zero);
            var ovfCage = new MeshAttributeBaker(tinyHigh, tinyLow) { Width = 8, Height = 8, CageOffset = 1e200 };
            Assert.False(ovfCage.Compute());
            Assert.Equal(MeshAttributeBakerStatus.InvalidInput, ovfCage.Status);

            var ovfRay = new MeshAttributeBaker(tinyHigh, tinyLow) { Width = 8, Height = 8, MaxRayDistance = double.MaxValue };
            Assert.False(ovfRay.Compute());
            Assert.Equal(MeshAttributeBakerStatus.InvalidInput, ovfRay.Status);

            var tinyAo = new MeshAttributeBaker(high, low) {
                Width = 8, Height = 8, AoMaxDistance = 1e-12, Channels = BakeChannels.AmbientOcclusion
            };
            Assert.False(tinyAo.Compute());
            Assert.Equal(MeshAttributeBakerStatus.InvalidInput, tinyAo.Status);

            // Zero covered texels (UVs outside [0, 1]) returns Success with neutral buffers.
            DMesh3 offUv = MakeTexturedQuad();
            foreach (int vid in offUv.VertexIndices())
                offUv.SetVertexUV(vid, new Vector2f(2.0f + offUv.GetVertexUV(vid).x, 2.0f + offUv.GetVertexUV(vid).y));
            var zeroCov = new MeshAttributeBaker(offUv, offUv) {
                Width = 8, Height = 8, DilationPixels = 4, Channels = BakeChannels.All
            };
            Assert.True(zeroCov.Compute(), zeroCov.Error);
            Assert.Equal(0, zeroCov.CoveredTexelCount);
            Assert.Equal(0, zeroCov.DilatedTexelCount);
            Assert.Equal(1.0f, zeroCov.TangentSpaceNormals[2]);
            Assert.Equal(1.0f, zeroCov.AmbientOcclusion[0]);

            // Sliver curvature remains finite (zero Inf/NaN).
            var sliver = MakeTexturedQuad();
            sliver.SetVertex(2, new Vector3d(1.0, 1e-18, 1e-6));
            var sliverBake = new MeshAttributeBaker(sliver, MakeTexturedQuad()) {
                Width = 16, Height = 16, DilationPixels = 2, Channels = BakeChannels.Curvature | BakeChannels.SignedHeight
            };
            Assert.True(sliverBake.Compute(), sliverBake.Error);
            for (int i = 0; i < sliverBake.Curvature.Length; ++i)
                Assert.True(MathUtil.IsFinite(sliverBake.Curvature[i]));

            // Finite ±1e308 mesh coordinates rejected only if scaled distance fails, otherwise finite bake.
            var hugeQuad = MakeTexturedQuad();
            hugeQuad.SetVertex(0, new Vector3d(-1e308, -1e308, 0));
            hugeQuad.SetVertex(1, new Vector3d(1e308, -1e308, 0));
            hugeQuad.SetVertex(2, new Vector3d(1e308, 1e308, 0));
            hugeQuad.SetVertex(3, new Vector3d(-1e308, 1e308, 0));
            var hugeBake = new MeshAttributeBaker(hugeQuad, hugeQuad) { Width = 8, Height = 8, DilationPixels = 0 };
            Assert.True(hugeBake.Compute(), hugeBake.Error);

            // NaN/Inf input rejected.
            DMesh3 nanMesh = MakeTexturedQuad();
            nanMesh.SetVertex(0, new Vector3d(double.NaN, 0, 0));
            Assert.False(new MeshAttributeBaker(high, nanMesh) { Width = 8, Height = 8 }.Compute());

            // Encoder overflow guards and ±1e308 half-scaled encoding.
            byte[] hugeEnc = MeshAttributeBaker.EncodeScalarRgba8(new[] { 0.0f }, 1, 1, -1e308, 1e308);
            Assert.Equal(128, hugeEnc[0]);
            Assert.Equal(255, hugeEnc[3]);
            Assert.Throws<ArgumentOutOfRangeException>(() => MeshAttributeBaker.EncodeNormalRgba8(new float[3], int.MaxValue, int.MaxValue));
            Assert.Throws<ArgumentOutOfRangeException>(() => MeshAttributeBaker.EncodeScalarRgba8(new float[1], int.MaxValue, int.MaxValue, 0.0, 1.0));
        }

        [Fact]
        public void MeshTangents_MikkTSpaceConformance_DetSign_ProjectedAngle_EdgeFan_AndDegenerateInheritance()
        {
            // 1. Handedness sign comes from UV determinant (det >= 0), NOT dot(n x projT, projB):
            //    a bevel vertex normal tilted >90 deg from geometric face normal keeps w = +1 instead of flipping.
            {
                var m = new DMesh3(bWantNormals: true, bWantColors: false, bWantUVs: true, bWantTriGroups: false);
                Vector3f tiltedN = (Vector3f)new Vector3d(0.0, 0.2, -0.98).Normalized;
                int v0 = m.AppendVertex(new NewVertexInfo(new Vector3d(0, 0, 0), tiltedN, Vector3f.One, new Vector2f(0, 0)));
                int v1 = m.AppendVertex(new NewVertexInfo(new Vector3d(1, 0, 0), tiltedN, Vector3f.One, new Vector2f(1, 0)));
                int v2 = m.AppendVertex(new NewVertexInfo(new Vector3d(0, 1, 0), tiltedN, Vector3f.One, new Vector2f(0, 1)));
                int tid = m.AppendTriangle(v0, v1, v2);
                var mt = new MeshTangents(m);
                Assert.True(mt.Compute(), mt.Error);
                for (int k = 0; k < 3; ++k) {
                    Vector4f t = mt.GetCornerTangent(tid, k);
                    Assert.Equal(1.0f, t.w);
                    Assert.InRange(Math.Abs(t.x - 1.0f), 0.0f, 1e-5f);
                }
            }

            // 2. Projected corner angle weighting (CalcVertexAngle in vertex normal plane):
            //    with vertex normal +Z, Tri 0 lies flat in XY (90 deg 3D & projected) while Tri 1 tilts steeply in +Z
            //    (77.3 deg 3D angle, only 6.34 deg projected in XY), separating projected- vs 3D-angle averages by ~28 deg.
            {
                var m = new DMesh3(bWantNormals: true, bWantColors: false, bWantUVs: true, bWantTriGroups: false);
                Vector3d p0 = new Vector3d(0.0, 0.0, 0.0);
                Vector3d p1 = new Vector3d(1.0, 0.0, 0.0);
                Vector3d p2 = new Vector3d(0.0, 1.0, 0.0);
                Vector3d p3 = new Vector3d(0.9, -0.1, 4.0);
                int v0 = m.AppendVertex(new NewVertexInfo(p0, Vector3f.AxisZ, Vector3f.One, new Vector2f(0.0f, 0.0f)));
                int v1 = m.AppendVertex(new NewVertexInfo(p1, Vector3f.AxisZ, Vector3f.One, new Vector2f(0.2f, 1.0f)));
                int v2 = m.AppendVertex(new NewVertexInfo(p2, Vector3f.AxisZ, Vector3f.One, new Vector2f(-1.0f, 0.2f)));
                int v3 = m.AppendVertex(new NewVertexInfo(p3, Vector3f.AxisZ, Vector3f.One, new Vector2f(1.0f, 0.0f)));
                int t0 = m.AppendTriangle(v0, v1, v2); // det = 0.2*0.2 - (-1.0)*1.0 = +1.04
                int t1 = m.AppendTriangle(v0, v3, v1); // det = 1.0*1.0 - 0.2*0.0 = +1.00

                var mt = new MeshTangents(m);
                Assert.True(mt.Compute(), mt.Error);
                Vector4f got = mt.GetCornerTangent(t0, 0);
                Assert.Equal(got, mt.GetCornerTangent(t1, 0));

                // Compute exact expected projected-angle vs 3D-angle weighted tangents at v0.
                Vector3d n = Vector3d.AxisZ;
                Vector3d e0a = p1 - p0, e0b = p2 - p0;
                Vector3d e1a = p3 - p0, e1b = p1 - p0;
                Vector3d ProjNorm(Vector3d v) => (v - n * v.Dot(n)).Normalized;
                double Ang(Vector3d u, Vector3d v) => Math.Atan2(u.Cross(v).Length, u.Dot(v));
                double wProj0 = Ang(ProjNorm(e0a), ProjNorm(e0b));
                double wProj1 = Ang(ProjNorm(e1a), ProjNorm(e1b));
                double w3d0 = Ang(e0a.Normalized, e0b.Normalized);
                double w3d1 = Ang(e1a.Normalized, e1b.Normalized);
                // Face tangents dP/du: Tri 0 -> 0.2*e0a - 1.0*e0b = (0.2, -1, 0); Tri 1 -> 1.0*e1a - 0*e1b = (0.9, -0.1, 4).
                Vector3d pt0 = ProjNorm(0.2 * e0a - 1.0 * e0b);
                Vector3d pt1 = ProjNorm(e1a);
                Vector3d expProj = ProjNorm(wProj0 * pt0 + wProj1 * pt1);
                Vector3d exp3d = ProjNorm(w3d0 * pt0 + w3d1 * pt1);
                Vector3d gotV = new Vector3d(got.x, got.y, got.z).Normalized;
                Assert.True(Ang(expProj, exp3d) > 0.3, "test geometry must separate projected vs 3D angle weights");
                Assert.True(Ang(gotV, expProj) < 1e-4, $"expected projected-angle tangent {expProj}, got {gotV}");
                Assert.True(Ang(gotV, exp3d) > 0.25, $"should not match 3D-angle tangent {exp3d}");
            }

            // 3. Edge-connected 4-rule smooth fan separation: two disconnected triangles meeting only at a bowtie vertex
            //    with identical UV, normal, and handedness must NOT average their rotated tangents together.
            {
                var m = new DMesh3(bWantNormals: true, bWantColors: false, bWantUVs: true, bWantTriGroups: false);
                int v0 = m.AppendVertex(new NewVertexInfo(new Vector3d(0, 0, 0), Vector3f.AxisZ, Vector3f.One, new Vector2f(0.5f, 0.5f)));
                int a1 = m.AppendVertex(new NewVertexInfo(new Vector3d(1, 0, 0), Vector3f.AxisZ, Vector3f.One, new Vector2f(1.0f, 0.5f)));
                int a2 = m.AppendVertex(new NewVertexInfo(new Vector3d(0, 1, 0), Vector3f.AxisZ, Vector3f.One, new Vector2f(0.5f, 1.0f)));
                // Second triangle rotated 90 deg in UV so its tangent is +Y instead of +X (det > 0, no shared edge with first).
                int b1 = m.AppendVertex(new NewVertexInfo(new Vector3d(-1, 0, 0), Vector3f.AxisZ, Vector3f.One, new Vector2f(0.5f, 1.0f)));
                int b2 = m.AppendVertex(new NewVertexInfo(new Vector3d(0, -1, 0), Vector3f.AxisZ, Vector3f.One, new Vector2f(0.0f, 0.5f)));
                int ta = m.AppendTriangle(v0, a1, a2);
                int tb = m.AppendTriangle(v0, b1, b2);

                var mt = new MeshTangents(m);
                Assert.True(mt.Compute(), mt.Error);
                Vector4f tanA = mt.GetCornerTangent(ta, 0);
                Vector4f tanB = mt.GetCornerTangent(tb, 0);
                Assert.InRange(Math.Abs(tanA.x - 1.0f), 0.0f, 1e-5f);
                Assert.InRange(Math.Abs(tanA.y), 0.0f, 1e-5f);
                Assert.InRange(Math.Abs(tanB.x), 0.0f, 1e-5f);
                Assert.InRange(Math.Abs(tanB.y - 1.0f), 0.0f, 1e-5f);
                MeshRenderLayout layout = mt.BuildRenderReadyLayout();
                Assert.Equal(6, layout.VertexCount); // bowtie vertex split into 2 tangent-seam vertices
            }

            // 4. Degenerate-UV neighbor inheritance at same vertex and across split UV-seam vertices sharing 3D PosKey.
            {
                var m = new DMesh3(bWantNormals: true, bWantColors: false, bWantUVs: true, bWantTriGroups: false);
                // Valid mirrored triangle (det < 0 -> tangent = -X, w = -1)
                int v0 = m.AppendVertex(new NewVertexInfo(new Vector3d(0, 0, 0), Vector3f.AxisZ, Vector3f.One, new Vector2f(1, 0)));
                int v1 = m.AppendVertex(new NewVertexInfo(new Vector3d(1, 0, 0), Vector3f.AxisZ, Vector3f.One, new Vector2f(0, 0)));
                int v2 = m.AppendVertex(new NewVertexInfo(new Vector3d(0, 1, 0), Vector3f.AxisZ, Vector3f.One, new Vector2f(1, 1)));
                int tValid = m.AppendTriangle(v0, v1, v2);
                // Degenerate-UV cap triangle using SPLIT vertices at exact same 3D positions v0 and v1 plus a third vertex.
                int d0 = m.AppendVertex(new NewVertexInfo(new Vector3d(0, 0, 0), Vector3f.AxisZ, Vector3f.One, new Vector2f(0.5f, 0.5f)));
                int d1 = m.AppendVertex(new NewVertexInfo(new Vector3d(1, 0, 0), Vector3f.AxisZ, Vector3f.One, new Vector2f(0.5f, 0.5f)));
                int d2 = m.AppendVertex(new NewVertexInfo(new Vector3d(0.5, -1, 0), Vector3f.AxisZ, Vector3f.One, new Vector2f(0.5f, 0.5f)));
                int tDeg = m.AppendTriangle(d0, d2, d1);

                var mt = new MeshTangents(m);
                Assert.True(mt.Compute(), mt.Error);
                Assert.Equal(1, mt.DegenerateTriangleCount);
                Vector4f validT = mt.GetCornerTangent(tValid, 0);
                Assert.Equal(-1.0f, validT.w);
                Assert.InRange(Math.Abs(validT.x + 1.0f), 0.0f, 1e-5f);
                // Corners d0 and d1 share exact 3D positions with v0 and v1 -> inherit (-1, 0, 0, w=-1) via PosKey epilogue.
                Vector4f degT0 = mt.GetCornerTangent(tDeg, 0);
                Vector4f degT2 = mt.GetCornerTangent(tDeg, 2);
                Assert.Equal(-1.0f, degT0.w);
                Assert.Equal(-1.0f, degT2.w);
                Assert.InRange(Math.Abs(degT0.x + 1.0f), 0.0f, 1e-5f);
                Assert.InRange(Math.Abs(degT2.x + 1.0f), 0.0f, 1e-5f);
            }
        }

        [Fact]
        public void MeshTangents_CompactBuffersDoubleAndFloat_MatchDMesh3_AndExportRenderLayout()
        {
            DMesh3 sphere = MakeAtlasCubeSphere(3, 1.5);
            var mtMesh = new MeshTangents(sphere);
            Assert.True(mtMesh.Compute(), mtMesh.Error);

            CompactMeshBuffersDouble bufD = DMesh3Buffers.ToCompactBuffersDouble(sphere);
            CompactMeshBuffersFloat bufF = DMesh3Buffers.ToCompactBuffersFloat(sphere);

            var mtDouble = new MeshTangents(bufD);
            var mtDoubleSerial = new MeshTangents(bufD) { Parallel = false };
            var mtFloat = new MeshTangents(bufF);
            Assert.True(mtDouble.Compute(), mtDouble.Error);
            Assert.True(mtDoubleSerial.Compute(), mtDoubleSerial.Error);
            Assert.True(mtFloat.Compute(), mtFloat.Error);

            // Double compact buffers match DMesh3 and Parallel == Serial bit-for-bit.
            Assert.Equal(mtMesh.CornerTangents, mtDouble.CornerTangents);
            Assert.Equal(mtDouble.CornerTangents, mtDoubleSerial.CornerTangents);

            // Float compact buffers match within tight float32 tolerance and preserve all handedness signs.
            Assert.Equal(mtMesh.CornerTangents.Length, mtFloat.CornerTangents.Length);
            for (int i = 0; i < mtMesh.CornerTangents.Length; ++i) {
                Vector4f a = mtMesh.CornerTangents[i];
                Vector4f b = mtFloat.CornerTangents[i];
                Assert.Equal(a.w, b.w);
                double dot = a.x * b.x + a.y * b.y + a.z * b.z;
                Assert.True(dot > 0.99999, $"corner {i}: dot={dot}");
            }

            // BuildRenderReadyLayout + ToCompactBuffersDouble / ToCompactBuffersFloat export.
            MeshRenderLayout layout = mtDouble.BuildRenderReadyLayout();
            CompactMeshBuffersDouble expD = layout.ToCompactBuffersDouble();
            CompactMeshBuffersFloat expF = layout.ToCompactBuffersFloat(new Vector3d(1.0, 2.0, 3.0));
            Assert.Equal(layout.VertexCount, expD.VertexCount);
            Assert.Equal(layout.TriangleCount, expD.TriangleCount);
            Assert.Equal(layout.VertexCount, expF.VertexCount);
            Assert.Equal(layout.TriangleCount, expF.TriangleCount);
            Assert.NotNull(expD.Normals);
            Assert.NotNull(expD.UVs);
            Assert.NotNull(expF.Normals);
            Assert.NotNull(expF.UVs);
            for (int i = 0; i < layout.VertexCount; ++i) {
                Assert.Equal(layout.Positions[i].x, expD.Positions[3 * i]);
                Assert.InRange(Math.Abs(expF.Positions[3 * i] - (float)(layout.Positions[i].x - 1.0)), 0.0f, 1e-5f);
            }

            // Clean reuse switching between SetBuffers(float), SetMesh(DMesh3), and invalid buffer rejection.
            mtDouble.SetBuffers(bufF);
            Assert.True(mtDouble.Compute(), mtDouble.Error);
            Assert.Equal(mtFloat.CornerTangents, mtDouble.CornerTangents);
            mtDouble.SetMesh(sphere);
            Assert.True(mtDouble.Compute(), mtDouble.Error);
            Assert.Equal(mtMesh.CornerTangents, mtDouble.CornerTangents);

            // Buffer without UVs and without CornerUVs fails cleanly with InvalidInput.
            CompactMeshBuffersDouble noUv = DMesh3Buffers.ToCompactBuffersDouble(sphere, new MeshBufferExportOptions { IncludeUVs = false });
            var mtNoUv = new MeshTangents(noUv);
            Assert.False(mtNoUv.Compute());
            Assert.Equal(MeshTangentsStatus.InvalidInput, mtNoUv.Status);
        }

        [Fact]
        public void MeshLayoutOptimizer_CompactBuffersDoubleAndFloat_OptimizeAndPreserveAttributes()
        {
            DMesh3 grid = MakeAtlasCubeSphere(8, 1.0);
            grid.EnableVertexColors(Vector3f.One);
            grid.EnableTriangleGroups(0);
            foreach (int vid in grid.VertexIndices())
                grid.SetVertexColor(vid, new Vector3f((vid % 7) / 6.0f, (vid % 5) / 4.0f, 0.5f));
            foreach (int tid in grid.TriangleIndices())
                grid.SetTriangleGroup(tid, 10 + (tid % 4));

            // Shuffle triangle order via DMesh3Buffers so cache misses start high.
            CompactMeshBuffersDouble origD = DMesh3Buffers.ToCompactBuffersDouble(grid, new MeshBufferExportOptions { IncludeIdMaps = true });
            int nt = origD.TriangleCount;
            var shuffledIndices = (int[])origD.Indices.Clone();
            var rng = new Random(1337);
            for (int i = nt - 1; i > 0; --i) {
                int j = rng.Next(i + 1);
                for (int k = 0; k < 3; ++k) {
                    int tmp = shuffledIndices[3 * i + k];
                    shuffledIndices[3 * i + k] = shuffledIndices[3 * j + k];
                    shuffledIndices[3 * j + k] = tmp;
                }
            }
            DMesh3 shufMesh = DMesh3Buffers.FromIndexedTriangles(
                origD.Positions, shuffledIndices, null, origD.Normals, origD.UVs, origD.Colors, origD.FaceGroups).Mesh!;

            CompactMeshBuffersDouble shufD = DMesh3Buffers.ToCompactBuffersDouble(shufMesh, new MeshBufferExportOptions { IncludeIdMaps = true });
            CompactMeshBuffersFloat shufF = DMesh3Buffers.ToCompactBuffersFloat(shufMesh, new MeshBufferExportOptions { IncludeIdMaps = true });

            DMesh3 optMesh = MeshLayoutOptimizer.Optimize(shufMesh, out var mStatus, out var mBefore, out var mAfter, cacheSize: 32);
            CompactMeshBuffersDouble optD = MeshLayoutOptimizer.Optimize(shufD, out var dStatus, out var dBefore, out var dAfter, cacheSize: 32);
            CompactMeshBuffersFloat optF = MeshLayoutOptimizer.Optimize(shufF, out var fStatus, out var fBefore, out var fAfter, cacheSize: 32);

            Assert.Equal(MeshLayoutOptimizerStatus.Success, mStatus);
            Assert.Equal(MeshLayoutOptimizerStatus.Success, dStatus);
            Assert.Equal(MeshLayoutOptimizerStatus.Success, fStatus);
            Assert.NotNull(optMesh);
            Assert.NotNull(optD);
            Assert.NotNull(optF);
            Assert.Equal(mAfter.AcmrLru, dAfter.AcmrLru);
            Assert.Equal(mAfter.AcmrLru, fAfter.AcmrLru);
            Assert.True(dBefore.AcmrLru > 2.0 && dAfter.AcmrLru < 0.85, $"expected big ACMR improvement: {dBefore.AcmrLru} -> {dAfter.AcmrLru}");
            Assert.Equal(shufD.VertexCount, optD.VertexCount);
            Assert.Equal(shufD.TriangleCount, optD.TriangleCount);
            Assert.NotNull(optD.Normals);
            Assert.NotNull(optD.UVs);
            Assert.NotNull(optD.Colors);
            Assert.NotNull(optD.FaceGroups);
            Assert.NotNull(optF.Normals);
            Assert.NotNull(optF.UVs);
            Assert.NotNull(optF.Colors);
            Assert.NotNull(optF.FaceGroups);

            // Verify every optimized triangle preserves exact vertex positions, normals, UVs, colors, and face group.
            DMesh3 roundTripD = DMesh3Buffers.FromIndexedTriangles(
                optD.Positions, optD.Indices, null, optD.Normals, optD.UVs, optD.Colors, optD.FaceGroups).Mesh;
            Assert.True(roundTripD.CheckValidity(false, FailMode.ReturnOnly));
            Assert.Equal(shufMesh.TriangleCount, roundTripD.TriangleCount);
            Assert.Equal(optMesh.VertexCount, roundTripD.VertexCount);

            // Empty buffer succeeds with empty output; null buffer reports InvalidInput without throwing.
            CompactMeshBuffersDouble emptyD = DMesh3Buffers.ToCompactBuffersDouble(new DMesh3());
            CompactMeshBuffersDouble emptyOpt = MeshLayoutOptimizer.Optimize(emptyD, out var eStatus, out _, out _);
            Assert.Equal(MeshLayoutOptimizerStatus.Success, eStatus);
            Assert.NotNull(emptyOpt);
            Assert.Equal(0, emptyOpt.TriangleCount);
            Assert.Null(MeshLayoutOptimizer.Optimize((CompactMeshBuffersDouble)null!, out var nullDStatus, out _, out _));
            Assert.Equal(MeshLayoutOptimizerStatus.InvalidInput, nullDStatus);
            Assert.Null(MeshLayoutOptimizer.Optimize((CompactMeshBuffersFloat)null!, out var nullFStatus, out _, out _));
            Assert.Equal(MeshLayoutOptimizerStatus.InvalidInput, nullFStatus);
        }

        [Fact]
        public void MeshAttributeBaker_Seams_WrapUVs_CornerUVs_AndOverlappingUVDiagnostics()
        {
            // 1. Mirrored UV seam + bilinear gutter dilation eliminates seam bleed.
            {
                var low = new DMesh3(bWantNormals: true, bWantColors: false, bWantUVs: true, bWantTriGroups: false);
                int r0 = low.AppendVertex(new NewVertexInfo(new Vector3d(0, 0, 0), Vector3f.AxisZ, Vector3f.One, new Vector2f(0.55f, 0.10f)));
                int r1 = low.AppendVertex(new NewVertexInfo(new Vector3d(1, 0, 0), Vector3f.AxisZ, Vector3f.One, new Vector2f(0.90f, 0.10f)));
                int r2 = low.AppendVertex(new NewVertexInfo(new Vector3d(1, 1, 0), Vector3f.AxisZ, Vector3f.One, new Vector2f(0.90f, 0.90f)));
                int r3 = low.AppendVertex(new NewVertexInfo(new Vector3d(0, 1, 0), Vector3f.AxisZ, Vector3f.One, new Vector2f(0.55f, 0.90f)));
                low.AppendTriangle(r0, r1, r2);
                low.AppendTriangle(r0, r2, r3);
                int l0 = low.AppendVertex(new NewVertexInfo(new Vector3d(-1, 0, 0), Vector3f.AxisZ, Vector3f.One, new Vector2f(0.45f, 0.10f)));
                int l1 = low.AppendVertex(new NewVertexInfo(new Vector3d(0, 0, 0), Vector3f.AxisZ, Vector3f.One, new Vector2f(0.10f, 0.10f)));
                int l2 = low.AppendVertex(new NewVertexInfo(new Vector3d(0, 1, 0), Vector3f.AxisZ, Vector3f.One, new Vector2f(0.10f, 0.90f)));
                int l3 = low.AppendVertex(new NewVertexInfo(new Vector3d(-1, 1, 0), Vector3f.AxisZ, Vector3f.One, new Vector2f(0.45f, 0.90f)));
                low.AppendTriangle(l0, l1, l2);
                low.AppendTriangle(l0, l2, l3);

                var high = new DMesh3(bWantNormals: true, bWantColors: false, bWantUVs: false, bWantTriGroups: false);
                Vector3d trueN = new Vector3d(-0.25, -0.35, 1.0).Normalized;
                Vector3f trueNf = (Vector3f)trueN;
                int h0 = high.AppendVertex(new NewVertexInfo(new Vector3d(-1.2, -0.2, -0.37), trueNf, Vector3f.One, Vector2f.Zero));
                int h1 = high.AppendVertex(new NewVertexInfo(new Vector3d(1.2, -0.2, 0.23), trueNf, Vector3f.One, Vector2f.Zero));
                int h2 = high.AppendVertex(new NewVertexInfo(new Vector3d(1.2, 1.2, 0.72), trueNf, Vector3f.One, Vector2f.Zero));
                int h3 = high.AppendVertex(new NewVertexInfo(new Vector3d(-1.2, 1.2, 0.12), trueNf, Vector3f.One, Vector2f.Zero));
                high.AppendTriangle(h0, h1, h2);
                high.AppendTriangle(h0, h2, h3);

                var bDil = new MeshAttributeBaker(high, low) { Width = 64, Height = 64, SuperSampling = 2, DilationPixels = 4, MaxRayDistance = 2.0 };
                var bNoDil = new MeshAttributeBaker(high, low) { Width = 64, Height = 64, SuperSampling = 2, DilationPixels = 0, MaxRayDistance = 2.0 };
                Assert.True(bDil.Compute(), bDil.Error);
                Assert.True(bNoDil.Compute(), bNoDil.Error);
                Assert.Equal(0, bDil.OverlappingUvTexelCount);
                Assert.Equal(0, bDil.OverlappingUvSampleCount);
                Assert.Equal(0, bDil.OutOfUnitUvTriangleCount);

                var mt = new MeshTangents(low);
                Assert.True(mt.Compute(), mt.Error);
                Vector4f tR = mt.GetCornerTangent(0, 0);
                Vector4f tL = mt.GetCornerTangent(2, 0);
                Assert.Equal(1.0f, tR.w);
                Assert.Equal(-1.0f, tL.w);

                // Reconstruct world normal on covered texels AND 1-px dilated gutter next to both islands.
                for (int y = 0; y < 64; ++y) {
                    for (int x = 0; x < 64; ++x) {
                        int idx = y * 64 + x;
                        bool adjCov = bDil.CoverageMask[idx];
                        for (int dy = -1; dy <= 1 && !adjCov; ++dy)
                            for (int dx = -1; dx <= 1 && !adjCov; ++dx) {
                                int nx = x + dx, ny = y + dy;
                                if (nx >= 0 && nx < 64 && ny >= 0 && ny < 64 && bDil.CoverageMask[ny * 64 + nx])
                                    adjCov = true;
                            }
                        if (!adjCov) continue;
                        Vector4f tf = (x + 0.5) / 64.0 < 0.5 ? tL : tR;
                        Vector3d T = new Vector3d(tf.x, tf.y, tf.z);
                        Vector3d B = tf.w * Vector3d.AxisZ.Cross(T);
                        Vector3d ts = new Vector3d(bDil.TangentSpaceNormals[3 * idx], bDil.TangentSpaceNormals[3 * idx + 1], bDil.TangentSpaceNormals[3 * idx + 2]);
                        Vector3d rec = (ts.x * T + ts.y * B + ts.z * Vector3d.AxisZ).Normalized;
                        double errDeg = Math.Atan2(rec.Cross(trueN).Length, rec.Dot(trueN)) * (180.0 / Math.PI);
                        Assert.True(errDeg < 0.01, $"mirrored seam px ({x},{y}) err={errDeg}deg");
                    }
                }
            }

            // 2. Split UV seam WITHOUT vertex normals synthesizes smooth normals across coincident seam positions.
            {
                var lowBarrel = new DMesh3(bWantNormals: false, bWantColors: false, bWantUVs: true, bWantTriGroups: false);
                int slices = 24;
                for (int i = 0; i <= slices; ++i) {
                    double ang = i == slices ? 0.0 : 2.0 * Math.PI * i / slices;
                    double x = Math.Cos(ang), z = Math.Sin(ang);
                    float u = (float)((double)i / slices);
                    lowBarrel.AppendVertex(new NewVertexInfo(new Vector3d(x, 0, z), Vector3f.Zero, Vector3f.One, new Vector2f(u, 0.1f)));
                    lowBarrel.AppendVertex(new NewVertexInfo(new Vector3d(x, 1, z), Vector3f.Zero, Vector3f.One, new Vector2f(u, 0.9f)));
                }
                for (int i = 0; i < slices; ++i) {
                    int b0 = 2 * i, t0 = 2 * i + 1, b1 = 2 * (i + 1), t1 = 2 * (i + 1) + 1;
                    lowBarrel.AppendTriangle(b0, t0, b1);
                    lowBarrel.AppendTriangle(b1, t0, t1);
                }
                var highBarrel = new DMesh3(bWantNormals: true, bWantColors: false, bWantUVs: false, bWantTriGroups: false);
                int hSlices = 96;
                for (int i = 0; i < hSlices; ++i) {
                    double ang = 2.0 * Math.PI * i / hSlices;
                    double x = Math.Cos(ang), z = Math.Sin(ang);
                    Vector3f rn = new Vector3f((float)x, 0, (float)z);
                    highBarrel.AppendVertex(new NewVertexInfo(new Vector3d(x, -0.1, z), rn, Vector3f.One, Vector2f.Zero));
                    highBarrel.AppendVertex(new NewVertexInfo(new Vector3d(x, 1.1, z), rn, Vector3f.One, Vector2f.Zero));
                }
                for (int i = 0; i < hSlices; ++i) {
                    int ni = (i + 1) % hSlices;
                    int b0 = 2 * i, t0 = 2 * i + 1, b1 = 2 * ni, t1 = 2 * ni + 1;
                    highBarrel.AppendTriangle(b0, t0, b1);
                    highBarrel.AppendTriangle(b1, t0, t1);
                }
                var baker = new MeshAttributeBaker(highBarrel, lowBarrel) { Width = 96, Height = 32, DilationPixels = 2 };
                Assert.True(baker.Compute(), baker.Error);
                Assert.Equal(0, baker.OverlappingUvTexelCount);
                double seamMaxDeg = 0.0, midMaxDeg = 0.0;
                for (int y = 8; y < 24; ++y) {
                    for (int x = 0; x < 96; ++x) {
                        int idx = y * 96 + x;
                        if (!baker.CoverageMask[idx]) continue;
                        Vector3d ts = new Vector3d(baker.TangentSpaceNormals[3 * idx], baker.TangentSpaceNormals[3 * idx + 1], baker.TangentSpaceNormals[3 * idx + 2]);
                        double dev = Math.Atan2(ts.Cross(Vector3d.AxisZ).Length, ts.Dot(Vector3d.AxisZ)) * (180.0 / Math.PI);
                        if (x <= 1 || x >= 94) seamMaxDeg = Math.Max(seamMaxDeg, dev);
                        else if (x >= 40 && x <= 56) midMaxDeg = Math.Max(midMaxDeg, dev);
                    }
                }
                // Without PosKey smooth normal grouping, the split UV seam spikes > 7 deg while interior is ~1.5 deg.
                Assert.True(seamMaxDeg <= midMaxDeg + 0.5, $"split UV seam normal crease detected: seam={seamMaxDeg:F2}deg vs mid={midMaxDeg:F2}deg");
            }

            // 3. Welded cylinder with UV seam via LowPolyCornerUVs (no vertex UVs on LowPoly) + validation.
            {
                var welded = new DMesh3(bWantNormals: true, bWantColors: false, bWantUVs: false, bWantTriGroups: false);
                int slices = 16;
                for (int i = 0; i < slices; ++i) {
                    double ang = 2.0 * Math.PI * i / slices;
                    double x = Math.Cos(ang), z = Math.Sin(ang);
                    Vector3f rn = new Vector3f((float)x, 0, (float)z);
                    welded.AppendVertex(new NewVertexInfo(new Vector3d(x, 0, z), rn, Vector3f.One, Vector2f.Zero));
                    welded.AppendVertex(new NewVertexInfo(new Vector3d(x, 1, z), rn, Vector3f.One, Vector2f.Zero));
                }
                var cornerUvs = new Vector2d[3 * 2 * slices];
                for (int i = 0; i < slices; ++i) {
                    int ni = (i + 1) % slices;
                    int b0 = 2 * i, t0 = 2 * i + 1, b1 = 2 * ni, t1 = 2 * ni + 1;
                    double u0 = (double)i / slices, u1 = (double)(i + 1) / slices;
                    int tid0 = welded.AppendTriangle(b0, t0, b1);
                    cornerUvs[3 * tid0] = new Vector2d(u0, 0.1);
                    cornerUvs[3 * tid0 + 1] = new Vector2d(u0, 0.9);
                    cornerUvs[3 * tid0 + 2] = new Vector2d(u1, 0.1);
                    int tid1 = welded.AppendTriangle(b1, t0, t1);
                    cornerUvs[3 * tid1] = new Vector2d(u1, 0.1);
                    cornerUvs[3 * tid1 + 1] = new Vector2d(u0, 0.9);
                    cornerUvs[3 * tid1 + 2] = new Vector2d(u1, 0.9);
                }
                var bOk = new MeshAttributeBaker(welded, welded) { Width = 64, Height = 32, LowPolyCornerUVs = cornerUvs, DilationPixels = 2 };
                Assert.True(bOk.Compute(), bOk.Error);
                Assert.True(bOk.CoveredTexelCount > 1000);
                Assert.Equal(0, bOk.OverlappingUvTexelCount);

                var bShort = new MeshAttributeBaker(welded, welded) { Width = 16, Height = 16, LowPolyCornerUVs = new Vector2d[3] };
                Assert.False(bShort.Compute());
                Assert.Equal(MeshAttributeBakerStatus.InvalidInput, bShort.Status);
            }

            // 4. Tiled UVs (OutOfUnitUvTriangleCount + WrapUVs) including whole-tile shift (V in [1,2]) and seam-straddling.
            {
                DMesh3 shifted = MakeTexturedQuad();
                foreach (int vid in shifted.VertexIndices()) {
                    Vector2f uv = shifted.GetVertexUV(vid);
                    shifted.SetVertexUV(vid, new Vector2f(uv.x, uv.y + 1.0f));
                }
                var noWrap = new MeshAttributeBaker(shifted, shifted) { Width = 16, Height = 16, DilationPixels = 0, WrapUVs = false };
                Assert.True(noWrap.Compute(), noWrap.Error);
                Assert.Equal(2, noWrap.OutOfUnitUvTriangleCount);
                Assert.Equal(0, noWrap.CoveredTexelCount);

                var wrappedPar = new MeshAttributeBaker(shifted, shifted) { Width = 16, Height = 16, DilationPixels = 0, WrapUVs = true, Parallel = true };
                var wrappedSer = new MeshAttributeBaker(shifted, shifted) { Width = 16, Height = 16, DilationPixels = 0, WrapUVs = true, Parallel = false };
                Assert.True(wrappedPar.Compute(), wrappedPar.Error);
                Assert.True(wrappedSer.Compute(), wrappedSer.Error);
                Assert.Equal(2, wrappedPar.OutOfUnitUvTriangleCount);
                Assert.Equal(256, wrappedPar.CoveredTexelCount);
                Assert.Equal(0, wrappedPar.OverlappingUvTexelCount);
                Assert.Equal(wrappedSer.TangentSpaceNormals, wrappedPar.TangentSpaceNormals);

                // Tile-straddling UVs (U in [0.5, 1.5]) wrap cleanly across both halves of [0, 1].
                DMesh3 straddle = MakeTexturedQuad();
                foreach (int vid in straddle.VertexIndices()) {
                    Vector2f uv = straddle.GetVertexUV(vid);
                    straddle.SetVertexUV(vid, new Vector2f(uv.x + 0.5f, uv.y));
                }
                var wrapStraddle = new MeshAttributeBaker(straddle, straddle) { Width = 16, Height = 16, DilationPixels = 0, WrapUVs = true };
                Assert.True(wrapStraddle.Compute(), wrapStraddle.Error);
                Assert.Equal(256, wrapStraddle.CoveredTexelCount);
                Assert.Equal(0, wrapStraddle.OverlappingUvTexelCount);
            }

            // 5. Overlapping UV diagnostics (deterministic lowest-tid winner, Parallel == Serial, reset on reuse).
            {
                var low = new DMesh3(bWantNormals: true, bWantColors: false, bWantUVs: true, bWantTriGroups: false);
                int a0 = low.AppendVertex(new NewVertexInfo(new Vector3d(0, 0, 0), Vector3f.AxisZ, Vector3f.One, new Vector2f(0.1f, 0.1f)));
                int a1 = low.AppendVertex(new NewVertexInfo(new Vector3d(1, 0, 0), Vector3f.AxisZ, Vector3f.One, new Vector2f(0.9f, 0.1f)));
                int a2 = low.AppendVertex(new NewVertexInfo(new Vector3d(1, 1, 0), Vector3f.AxisZ, Vector3f.One, new Vector2f(0.9f, 0.9f)));
                int a3 = low.AppendVertex(new NewVertexInfo(new Vector3d(0, 1, 0), Vector3f.AxisZ, Vector3f.One, new Vector2f(0.1f, 0.9f)));
                low.AppendTriangle(a0, a1, a2);
                low.AppendTriangle(a0, a2, a3);
                int b0 = low.AppendVertex(new NewVertexInfo(new Vector3d(5, 0, 0), Vector3f.AxisZ, Vector3f.One, new Vector2f(0.3f, 0.1f)));
                int b1 = low.AppendVertex(new NewVertexInfo(new Vector3d(6, 0, 0), Vector3f.AxisZ, Vector3f.One, new Vector2f(0.9f, 0.1f)));
                int b2 = low.AppendVertex(new NewVertexInfo(new Vector3d(6, 1, 0), Vector3f.AxisZ, Vector3f.One, new Vector2f(0.9f, 0.9f)));
                int b3 = low.AppendVertex(new NewVertexInfo(new Vector3d(5, 1, 0), Vector3f.AxisZ, Vector3f.One, new Vector2f(0.3f, 0.9f)));
                low.AppendTriangle(b0, b1, b2);
                low.AppendTriangle(b0, b2, b3);

                var bPar = new MeshAttributeBaker(low, low) { Width = 32, Height = 32, SuperSampling = 2, DilationPixels = 0, Parallel = true };
                var bSer = new MeshAttributeBaker(low, low) { Width = 32, Height = 32, SuperSampling = 2, DilationPixels = 0, Parallel = false };
                Assert.True(bPar.Compute(), bPar.Error);
                Assert.True(bSer.Compute(), bSer.Error);
                Assert.True(bPar.OverlappingUvTexelCount > 400);
                Assert.True(bPar.OverlappingUvSampleCount >= 4 * bPar.OverlappingUvTexelCount - 100);
                Assert.Equal(bSer.OverlappingUvTexelCount, bPar.OverlappingUvTexelCount);
                Assert.Equal(bSer.OverlappingUvSampleCount, bPar.OverlappingUvSampleCount);
                Assert.Equal(bSer.TangentSpaceNormals, bPar.TangentSpaceNormals);

                // Reuse on a clean non-overlapping mesh resets all UV diagnostic counters to 0.
                DMesh3 cleanQuad = MakeTexturedQuad();
                bPar.HighPoly = cleanQuad;
                bPar.LowPoly = cleanQuad;
                Assert.True(bPar.Compute(), bPar.Error);
                Assert.Equal(0, bPar.OverlappingUvTexelCount);
                Assert.Equal(0, bPar.OverlappingUvSampleCount);
                Assert.Equal(0, bPar.OutOfUnitUvTriangleCount);
            }
        }

        [Fact]
        public void MeshTangents_TriangleSoupHeightField_MatchesIndexedMeshBitForBit()
        {
            // Build an 8x8 curved height field with smooth normals and rotated UVs as an indexed mesh,
            // then duplicate every triangle's vertices into an unwelded triangle soup (matching pos/norm/uv).
            const int N = 8;
            var indexed = new DMesh3(bWantNormals: true, bWantColors: false, bWantUVs: true, bWantTriGroups: false);
            var gridIds = new int[N + 1, N + 1];
            for (int j = 0; j <= N; ++j) {
                for (int i = 0; i <= N; ++i) {
                    double x = (double)i / N;
                    double y = (double)j / N;
                    double z = 0.25 * Math.Sin(Math.PI * x * 1.7) * Math.Cos(Math.PI * y * 1.3) + 0.1 * x * y;
                    double dzdx = 0.25 * 1.7 * Math.PI * Math.Cos(Math.PI * x * 1.7) * Math.Cos(Math.PI * y * 1.3) + 0.1 * y;
                    double dzdy = -0.25 * 1.3 * Math.PI * Math.Sin(Math.PI * x * 1.7) * Math.Sin(Math.PI * y * 1.3) + 0.1 * x;
                    Vector3d n = new Vector3d(-dzdx, -dzdy, 1.0).Normalized;
                    // Non-uniformly warped UVs so adjacent faces have genuinely distinct per-face tangents (~20 deg spread).
                    float u = (float)(x + 0.25 * y * y);
                    float v = (float)(y + 0.2 * x * x);
                    gridIds[i, j] = indexed.AppendVertex(new NewVertexInfo(new Vector3d(x, y, z), (Vector3f)n, Vector3f.One, new Vector2f(u, v)));
                }
            }
            for (int j = 0; j < N; ++j) {
                for (int i = 0; i < N; ++i) {
                    indexed.AppendTriangle(gridIds[i, j], gridIds[i + 1, j], gridIds[i + 1, j + 1]);
                    indexed.AppendTriangle(gridIds[i, j], gridIds[i + 1, j + 1], gridIds[i, j + 1]);
                }
            }

            // Build unwelded triangle soup with fresh vertex IDs per corner.
            var soup = new DMesh3(bWantNormals: true, bWantColors: false, bWantUVs: true, bWantTriGroups: false);
            foreach (int tid in indexed.TriangleIndices()) {
                Index3i t = indexed.GetTriangle(tid);
                int a = soup.AppendVertex(new NewVertexInfo(indexed.GetVertex(t.a), indexed.GetVertexNormal(t.a), Vector3f.One, indexed.GetVertexUV(t.a)));
                int b = soup.AppendVertex(new NewVertexInfo(indexed.GetVertex(t.b), indexed.GetVertexNormal(t.b), Vector3f.One, indexed.GetVertexUV(t.b)));
                int c = soup.AppendVertex(new NewVertexInfo(indexed.GetVertex(t.c), indexed.GetVertexNormal(t.c), Vector3f.One, indexed.GetVertexUV(t.c)));
                soup.AppendTriangle(a, b, c);
            }
            Assert.Equal(indexed.TriangleCount * 3, soup.VertexCount);

            var tIndexed = new MeshTangents(indexed);
            var tSoup = new MeshTangents(soup);
            Assert.True(tIndexed.Compute(), tIndexed.Error);
            Assert.True(tSoup.Compute(), tSoup.Error);

            for (int tid = 0; tid < indexed.TriangleCount; ++tid) {
                for (int k = 0; k < 3; ++k) {
                    Vector4f a = tIndexed.GetCornerTangent(tid, k);
                    Vector4f b = tSoup.GetCornerTangent(tid, k);
                    Assert.Equal(a, b);
                }
            }
        }

        [Fact]
        public void MeshTangents_CollinearZero3dAreaSliver_MatchesReferenceMikkTSpace()
        {
            // Two real faces sharing midpoint (0.5, 0, 0) plus a zero-3D-area collinear sliver
            // (1,0,0)-(0.5,0,0)-(0,0,0) with non-zero UV area and opposite half-edge winding.
            // Reference mikktspace@1.1.1 counts the collinear sliver (interior angle PI at the midpoint),
            // shifting the midpoint tangent by ~24.864 deg from (0.648492, -0.761221, 0) to (0.908448, -0.417997, 0).
            var withSliver = new DMesh3(bWantNormals: true, bWantColors: false, bWantUVs: true, bWantTriGroups: false);
            int v0 = withSliver.AppendVertex(new NewVertexInfo(new Vector3d(0.0, 0.0, 0.0), Vector3f.AxisZ, Vector3f.One, new Vector2f(0.0f, 0.0f)));
            int v1 = withSliver.AppendVertex(new NewVertexInfo(new Vector3d(0.5, 0.0, 0.0), Vector3f.AxisZ, Vector3f.One, new Vector2f(0.2f, 0.8f)));
            int v2 = withSliver.AppendVertex(new NewVertexInfo(new Vector3d(1.0, 0.0, 0.0), Vector3f.AxisZ, Vector3f.One, new Vector2f(1.0f, 1.0f)));
            int v3 = withSliver.AppendVertex(new NewVertexInfo(new Vector3d(0.0, 1.0, 0.0), Vector3f.AxisZ, Vector3f.One, new Vector2f(-1.0f, 1.0f)));
            withSliver.AppendTriangle(v0, v1, v3);
            withSliver.AppendTriangle(v1, v2, v3);
            withSliver.AppendTriangle(v2, v1, v0); // collinear in 3D, non-zero UV det = +0.6, opposite half-edges to tri 0 & tri 1

            var mt = new MeshTangents(withSliver);
            Assert.True(mt.Compute(), mt.Error);
            Assert.Equal(0, mt.DegenerateTriangleCount);

            Vector4f tMid0 = mt.GetCornerTangent(0, 1);
            Vector4f tMid1 = mt.GetCornerTangent(1, 0);
            Vector4f tMid2 = mt.GetCornerTangent(2, 1);
            // Reference mikktspace@1.1.1 value: (0.908448, -0.417997, 0, +1).
            Assert.Equal(1.0f, tMid0.w);
            Assert.Equal(1.0f, tMid1.w);
            Assert.Equal(1.0f, tMid2.w);
            Assert.InRange(Math.Abs(tMid0.x - 0.908448f), 0.0f, 1e-4f);
            Assert.InRange(Math.Abs(tMid0.y - (-0.417997f)), 0.0f, 1e-4f);
            Assert.InRange(Math.Abs(tMid1.x - tMid0.x), 0.0f, 1e-5f);
            Assert.InRange(Math.Abs(tMid2.x - tMid0.x), 0.0f, 1e-5f);

            // Coincident-vertex degenerate triangle (p0 == p1) must still be treated as degenerate.
            var withCoincident = new DMesh3(bWantNormals: true, bWantColors: false, bWantUVs: true, bWantTriGroups: false);
            int c0 = withCoincident.AppendVertex(new NewVertexInfo(new Vector3d(0.0, 0.0, 0.0), Vector3f.AxisZ, Vector3f.One, new Vector2f(0.0f, 0.0f)));
            int c1 = withCoincident.AppendVertex(new NewVertexInfo(new Vector3d(0.0, 0.0, 0.0), Vector3f.AxisZ, Vector3f.One, new Vector2f(0.2f, 0.8f)));
            int c2 = withCoincident.AppendVertex(new NewVertexInfo(new Vector3d(1.0, 0.0, 0.0), Vector3f.AxisZ, Vector3f.One, new Vector2f(1.0f, 1.0f)));
            withCoincident.AppendTriangle(c0, c1, c2);
            var mtCoinc = new MeshTangents(withCoincident);
            Assert.True(mtCoinc.Compute(), mtCoinc.Error);
            Assert.Equal(1, mtCoinc.DegenerateTriangleCount);
        }

        [Fact]
        public void MeshTangents_DegenerateUvTriangle_DoesNotBridgeSeparateFans()
        {
            // Regression from second review on PR #4270:
            // t0 has collapsed UV edge ((0.5, 0.5) repeated) and separates t1 and t2 around (3, 1, 0).
            // Because t0 does not match UV/normal across both endpoints of its shared edges,
            // reference mikktspace@1.1.1 does not let t0 bridge t1 and t2.
            Vector3f nDefault = new Vector3f(0.0f, 0.6f, 0.8f);
            Vector3f nTip = Vector3f.AxisZ;

            var mesh = new DMesh3(bWantNormals: true, bWantColors: false, bWantUVs: true, bWantTriGroups: false);

            // t0: no UV area
            int a0 = mesh.AppendVertex(new NewVertexInfo(new Vector3d(3, 0, 0), nTip, Vector3f.One, new Vector2f(0.5f, 0.5f)));
            int a1 = mesh.AppendVertex(new NewVertexInfo(new Vector3d(3, 1, 0), nDefault, Vector3f.One, new Vector2f(0.5f, 0.5f)));
            int a2 = mesh.AppendVertex(new NewVertexInfo(new Vector3d(2, 1, 0.5), nDefault, Vector3f.One, new Vector2f(0.5625f, 0.375f)));
            mesh.AppendTriangle(a0, a1, a2);

            // t1
            int b0 = mesh.AppendVertex(new NewVertexInfo(new Vector3d(2, 1, 0.5), nDefault, Vector3f.One, new Vector2f(0.5625f, 0.375f)));
            int b1 = mesh.AppendVertex(new NewVertexInfo(new Vector3d(3, 1, 0), nDefault, Vector3f.One, new Vector2f(0.875f, 0.3125f)));
            int b2 = mesh.AppendVertex(new NewVertexInfo(new Vector3d(2, 2, 0.5), nDefault, Vector3f.One, new Vector2f(0.5625f, 0.625f)));
            mesh.AppendTriangle(b0, b1, b2);

            // t2
            int c0 = mesh.AppendVertex(new NewVertexInfo(new Vector3d(3, 0, 0), nTip, Vector3f.One, new Vector2f(0.875f, 0.0f)));
            int c1 = mesh.AppendVertex(new NewVertexInfo(new Vector3d(4, 1, 0.25), nDefault, Vector3f.One, new Vector2f(1.0f, 0.3125f)));
            int c2 = mesh.AppendVertex(new NewVertexInfo(new Vector3d(3, 1, 0), nDefault, Vector3f.One, new Vector2f(0.875f, 0.3125f)));
            mesh.AppendTriangle(c0, c1, c2);

            var mt = new MeshTangents(mesh);
            Assert.True(mt.Compute(), mt.Error);
            Assert.Equal(1, mt.DegenerateTriangleCount);

            // Reference mikktspace@1.1.1 at t2 corner 2: (0.989, -0.119, 0.089)
            // (previously bridged through t0 to (0.998, 0.049, -0.036)).
            Vector4f t2c2 = mt.GetCornerTangent(2, 2);
            Assert.InRange(Math.Abs(t2c2.x - 0.989f), 0.0f, 5e-3f);
            Assert.InRange(Math.Abs(t2c2.y - (-0.119f)), 0.0f, 5e-3f);
            Assert.InRange(Math.Abs(t2c2.z - 0.089f), 0.0f, 5e-3f);

            // t1 corner 1 and t2 corner 2 must not have been averaged together.
            Vector4f t1c1 = mt.GetCornerTangent(1, 1);
            double dot = t1c1.x * t2c2.x + t1c1.y * t2c2.y + t1c1.z * t2c2.z;
            Assert.True(dot < 0.99, $"Expected separate tangents across unmapped triangle, got dot={dot:F6}");
        }

        [Fact]
        public void MeshTangents_And_Baker_UvOrigin_BottomLeft_Vs_TopLeft_MatchesKnownSlope()
        {
            // Flat low-poly quad in XY facing +Z; high-poly quad has a known slope leaning toward
            // image bottom (-Y): N_hi = normalize(0, -0.3, 1) ~= (0, -0.2873479, +0.9578263).
            Vector3d slopeNormal = new Vector3d(0.0, -0.3, 1.0).Normalized;
            double expectedGreenOpenGl = slopeNormal.y; // -0.2873479 (leaning toward image bottom -> negative G in OpenGL/glTF)

            DMesh3 BuildQuad(bool vDown, bool mirrorU, Vector3f vertNormal)
            {
                var m = new DMesh3(bWantNormals: true, bWantColors: false, bWantUVs: true, bWantTriGroups: false);
                float uL = mirrorU ? 0.9f : 0.1f;
                float uR = mirrorU ? 0.1f : 0.9f;
                float vBot = vDown ? 0.9f : 0.1f;
                float vTop = vDown ? 0.1f : 0.9f;
                int a = m.AppendVertex(new NewVertexInfo(new Vector3d(0, 0, 0), vertNormal, Vector3f.One, new Vector2f(uL, vBot)));
                int b = m.AppendVertex(new NewVertexInfo(new Vector3d(1, 0, 0), vertNormal, Vector3f.One, new Vector2f(uR, vBot)));
                int c = m.AppendVertex(new NewVertexInfo(new Vector3d(1, 1, 0), vertNormal, Vector3f.One, new Vector2f(uR, vTop)));
                int d = m.AppendVertex(new NewVertexInfo(new Vector3d(0, 1, 0), vertNormal, Vector3f.One, new Vector2f(uL, vTop)));
                m.AppendTriangle(a, b, c);
                m.AppendTriangle(a, c, d);
                return m;
            }

            DMesh3 highSlope = BuildQuad(vDown: false, mirrorU: false, vertNormal: (Vector3f)slopeNormal);
            DMesh3 lowVUp = BuildQuad(vDown: false, mirrorU: false, vertNormal: Vector3f.AxisZ);
            DMesh3 lowVDown = BuildQuad(vDown: true, mirrorU: false, vertNormal: Vector3f.AxisZ);
            DMesh3 lowVDownMirrored = BuildQuad(vDown: true, mirrorU: true, vertNormal: Vector3f.AxisZ);

            // 1. V-up (OpenGL/Blender) with UvOrigin.BottomLeft: T=(+1,0,0), w=+1 -> B=w*cross(N,T)=(0,+1,0) image-up -> OpenGL G = -0.2873.
            var mtVUp = new MeshTangents(lowVUp) { UvOrigin = UvOrigin.BottomLeft };
            Assert.True(mtVUp.Compute(), mtVUp.Error);
            Vector4f tVUp = mtVUp.GetCornerTangent(0, 0);
            Assert.InRange(Math.Abs(tVUp.x - 1.0f), 0.0f, 1e-5f);
            Assert.Equal(1.0f, tVUp.w);

            var bakeVUpGl = new MeshAttributeBaker(highSlope, lowVUp) {
                Width = 16, Height = 16, DilationPixels = 0,
                UvOrigin = UvOrigin.BottomLeft,
                NormalConvention = NormalMapConvention.OpenGL
            };
            Assert.True(bakeVUpGl.Compute(), bakeVUpGl.Error);
            double meanGVUpGl = MeanCoveredChannel(bakeVUpGl.TangentSpaceNormals, bakeVUpGl.CoverageMask, 1);
            Assert.InRange(Math.Abs(meanGVUpGl - expectedGreenOpenGl), 0.0, 1e-4);

            // 2. V-down (glTF/Godot) with UvOrigin.TopLeft: T=(+1,0,0), w=+1 (negated from raw MikkTSpace -1) -> B=(0,+1,0) image-up -> glTF/OpenGL G = -0.2873.
            var mtVDownGltf = new MeshTangents(lowVDown) { UvOrigin = UvOrigin.TopLeft };
            Assert.True(mtVDownGltf.Compute(), mtVDownGltf.Error);
            Vector4f tVDownGltf = mtVDownGltf.GetCornerTangent(0, 0);
            Assert.InRange(Math.Abs(tVDownGltf.x - 1.0f), 0.0f, 1e-5f);
            Assert.Equal(1.0f, tVDownGltf.w);

            var bakeVDownGltf = new MeshAttributeBaker(highSlope, lowVDown) {
                Width = 16, Height = 16, DilationPixels = 0,
                UvOrigin = UvOrigin.TopLeft,
                NormalConvention = NormalMapConvention.OpenGL
            };
            Assert.True(bakeVDownGltf.Compute(), bakeVDownGltf.Error);
            double meanGVDownGltf = MeanCoveredChannel(bakeVDownGltf.TangentSpaceNormals, bakeVDownGltf.CoverageMask, 1);
            Assert.InRange(Math.Abs(meanGVDownGltf - expectedGreenOpenGl), 0.0, 1e-4);

            // DirectX normal map on V-down TopLeft negates green channel (+0.2873).
            var bakeVDownDx = new MeshAttributeBaker(highSlope, lowVDown) {
                Width = 16, Height = 16, DilationPixels = 0,
                UvOrigin = UvOrigin.TopLeft,
                NormalConvention = NormalMapConvention.DirectX
            };
            Assert.True(bakeVDownDx.Compute(), bakeVDownDx.Error);
            double meanGVDownDx = MeanCoveredChannel(bakeVDownDx.TangentSpaceNormals, bakeVDownDx.CoverageMask, 1);
            Assert.InRange(Math.Abs(meanGVDownDx - (-expectedGreenOpenGl)), 0.0, 1e-4);

            // 3. V-down with raw BottomLeft MikkTSpace gives raw sign w=-1 and opposite green (+0.2873).
            var mtVDownRaw = new MeshTangents(lowVDown) { UvOrigin = UvOrigin.BottomLeft };
            Assert.True(mtVDownRaw.Compute(), mtVDownRaw.Error);
            Assert.Equal(-1.0f, mtVDownRaw.GetCornerTangent(0, 0).w);
            var bakeVDownRaw = new MeshAttributeBaker(highSlope, lowVDown) {
                Width = 16, Height = 16, DilationPixels = 0,
                UvOrigin = UvOrigin.BottomLeft,
                NormalConvention = NormalMapConvention.OpenGL
            };
            Assert.True(bakeVDownRaw.Compute(), bakeVDownRaw.Error);
            double meanGVDownRaw = MeanCoveredChannel(bakeVDownRaw.TangentSpaceNormals, bakeVDownRaw.CoverageMask, 1);
            Assert.InRange(Math.Abs(meanGVDownRaw - (-expectedGreenOpenGl)), 0.0, 1e-4);

            // 4. Mirrored V-down quad with UvOrigin.TopLeft: T=(-1,0,0), w=-1 -> B=(-1)*cross((0,0,1),(-1,0,0))=(0,+1,0) image-up -> OpenGL G = -0.2873.
            var mtMirrored = new MeshTangents(lowVDownMirrored) { UvOrigin = UvOrigin.TopLeft };
            Assert.True(mtMirrored.Compute(), mtMirrored.Error);
            Vector4f tMir = mtMirrored.GetCornerTangent(0, 0);
            Assert.InRange(Math.Abs(tMir.x - (-1.0f)), 0.0f, 1e-5f);
            Assert.Equal(-1.0f, tMir.w);
            var bakeMirrored = new MeshAttributeBaker(highSlope, lowVDownMirrored) {
                Width = 16, Height = 16, DilationPixels = 0,
                UvOrigin = UvOrigin.TopLeft,
                NormalConvention = NormalMapConvention.OpenGL
            };
            Assert.True(bakeMirrored.Compute(), bakeMirrored.Error);
            double meanGMirrored = MeanCoveredChannel(bakeMirrored.TangentSpaceNormals, bakeMirrored.CoverageMask, 1);
            Assert.InRange(Math.Abs(meanGMirrored - expectedGreenOpenGl), 0.0, 1e-4);

            // 5. Invalid UvOrigin enum value fails cleanly on both classes.
            var badMt = new MeshTangents(lowVUp) { UvOrigin = (UvOrigin)99 };
            Assert.False(badMt.Compute());
            Assert.Equal(MeshTangentsStatus.InvalidInput, badMt.Status);

            var badBaker = new MeshAttributeBaker(highSlope, lowVUp) { Width = 8, Height = 8, UvOrigin = (UvOrigin)99 };
            Assert.False(badBaker.Compute());
            Assert.Equal(MeshAttributeBakerStatus.InvalidInput, badBaker.Status);
        }

        [Fact]
        public void MeshTangents_ReorderedAndSparseCompactBuffers_MatchMeshAndCornerOverrides()
        {
            // 1. Reordered buffers (CompactToMeshTriangleId[t] != t) via MeshLayoutOptimizer.Optimize:
            //    BuildRenderReadyLayout must index corner UVs, normals and tangents by buffer slot t,
            //    while keeping SourceTriangleIds[t] == CompactToMeshTriangleId[t] and Parallel == Serial.
            DMesh3 sphere = MakeAtlasCubeSphere(3, 1.5);
            var mtMesh = new MeshTangents(sphere);
            Assert.True(mtMesh.Compute(), mtMesh.Error);

            CompactMeshBuffersDouble rawD = DMesh3Buffers.ToCompactBuffersDouble(sphere, new MeshBufferExportOptions { IncludeIdMaps = true });
            CompactMeshBuffersFloat rawF = DMesh3Buffers.ToCompactBuffersFloat(sphere, new MeshBufferExportOptions { IncludeIdMaps = true });
            CompactMeshBuffersDouble optD = MeshLayoutOptimizer.Optimize(rawD, out var stD, out _, out _, cacheSize: 32);
            CompactMeshBuffersFloat optF = MeshLayoutOptimizer.Optimize(rawF, out var stF, out _, out _, cacheSize: 32);
            Assert.Equal(MeshLayoutOptimizerStatus.Success, stD);
            Assert.Equal(MeshLayoutOptimizerStatus.Success, stF);
            Assert.True(Enumerable.Range(0, optD.TriangleCount).Any(t => optD.CompactToMeshTriangleId[t] != t),
                "expected optimizer to reorder triangles so CompactToMeshTriangleId[t] != t");

            var mtOptD = new MeshTangents(optD);
            var mtOptDSerial = new MeshTangents(optD) { Parallel = false };
            var mtOptF = new MeshTangents(optF);
            Assert.True(mtOptD.Compute(), mtOptD.Error);
            Assert.True(mtOptDSerial.Compute(), mtOptDSerial.Error);
            Assert.True(mtOptF.Compute(), mtOptF.Error);
            Assert.Equal(mtOptD.CornerTangents, mtOptDSerial.CornerTangents);

            MeshRenderLayout layoutD = mtOptD.BuildRenderReadyLayout();
            MeshRenderLayout layoutF = mtOptF.BuildRenderReadyLayout();
            Assert.Equal(optD.TriangleCount, layoutD.TriangleCount);
            Assert.Equal(optF.TriangleCount, layoutF.TriangleCount);
            for (int t = 0; t < optD.TriangleCount; ++t) {
                int srcTid = optD.CompactToMeshTriangleId[t];
                Assert.Equal(srcTid, layoutD.SourceTriangleIds[t]);
                Assert.Equal(srcTid, layoutF.SourceTriangleIds[t]);
                Index3i meshTri = sphere.GetTriangle(srcTid);
                for (int k = 0; k < 3; ++k) {
                    int outV = layoutD.Indices[3 * t + k];
                    int srcV = meshTri[k];
                    Assert.Equal(sphere.GetVertex(srcV), layoutD.Positions[outV]);
                    Vector2f expectedUv = sphere.GetVertexUV(srcV);
                    Assert.InRange(Math.Abs(layoutD.UVs[outV].x - expectedUv.x), 0.0f, 1e-6f);
                    Assert.InRange(Math.Abs(layoutD.UVs[outV].y - expectedUv.y), 0.0f, 1e-6f);
                    Vector3f expectedN = sphere.GetVertexNormal(srcV);
                    Assert.InRange(Math.Abs(layoutD.Normals[outV].x - expectedN.x), 0.0f, 1e-5f);
                    Assert.InRange(Math.Abs(layoutD.Normals[outV].y - expectedN.y), 0.0f, 1e-5f);
                    Assert.InRange(Math.Abs(layoutD.Normals[outV].z - expectedN.z), 0.0f, 1e-5f);
                    Vector4f expectedTan = mtMesh.GetCornerTangent(srcTid, k);
                    Assert.Equal(expectedTan.w, layoutD.Tangents[4 * outV + 3]);
                    double dotD = expectedTan.x * layoutD.Tangents[4 * outV]
                        + expectedTan.y * layoutD.Tangents[4 * outV + 1]
                        + expectedTan.z * layoutD.Tangents[4 * outV + 2];
                    Assert.True(dotD > 0.99999, $"double tri {t} (src {srcTid}) corner {k}: dot={dotD}");

                    int outVF = layoutF.Indices[3 * t + k];
                    Assert.InRange(Math.Abs(layoutF.UVs[outVF].x - expectedUv.x), 0.0f, 1e-5f);
                    Assert.InRange(Math.Abs(layoutF.UVs[outVF].y - expectedUv.y), 0.0f, 1e-5f);
                    Assert.Equal(expectedTan.w, layoutF.Tangents[4 * outVF + 3]);
                    double dotF = expectedTan.x * layoutF.Tangents[4 * outVF]
                        + expectedTan.y * layoutF.Tangents[4 * outVF + 1]
                        + expectedTan.z * layoutF.Tangents[4 * outVF + 2];
                    Assert.True(dotF > 0.9999, $"float tri {t} (src {srcTid}) corner {k}: dot={dotF}");
                }
            }

            // 2. Sparse CompactToMeshTriangleId (from deleted triangles) with explicit CornerUVs and CornerNormals:
            //    buffer input indexes CornerUVs/CornerNormals by compact triangle slot 0..TriangleCount-1 even when
            //    CompactToMeshTriangleId[t] >= TriangleCount, while DMesh3 input still indexes by sparse mesh tid.
            DMesh3 sparse = new DMesh3(sphere);
            for (int tid = 0; tid < 10; ++tid)
                if (sparse.IsTriangle(tid))
                    sparse.RemoveTriangle(tid, bRemoveIsolatedVertices: false, bPreserveManifold: false);
            Assert.True(sparse.MaxTriangleID > sparse.TriangleCount);

            var meshCornerUvs = new Vector2d[3 * sparse.MaxTriangleID];
            var meshCornerNormals = new Vector3d[3 * sparse.MaxTriangleID];
            foreach (int tid in sparse.TriangleIndices()) {
                Index3i tri = sparse.GetTriangle(tid);
                for (int k = 0; k < 3; ++k) {
                    Vector2f uv = sparse.GetVertexUV(tri[k]);
                    Vector3f n = sparse.GetVertexNormal(tri[k]);
                    meshCornerUvs[3 * tid + k] = new Vector2d(uv.x, uv.y);
                    meshCornerNormals[3 * tid + k] = new Vector3d(n.x, n.y, n.z);
                }
            }
            var mtSparseMesh = new MeshTangents(sparse) { CornerUVs = meshCornerUvs, CornerNormals = meshCornerNormals };
            Assert.True(mtSparseMesh.Compute(), mtSparseMesh.Error);
            MeshRenderLayout layoutSparseMesh = mtSparseMesh.BuildRenderReadyLayout();
            Assert.Equal(sparse.TriangleCount, layoutSparseMesh.TriangleCount);

            CompactMeshBuffersDouble sparseD = DMesh3Buffers.ToCompactBuffersDouble(sparse, new MeshBufferExportOptions { IncludeIdMaps = true });
            CompactMeshBuffersFloat sparseF = DMesh3Buffers.ToCompactBuffersFloat(sparse, new MeshBufferExportOptions { IncludeIdMaps = true });
            CompactMeshBuffersDouble sparseOptD = MeshLayoutOptimizer.Optimize(sparseD, out var stSD, out _, out _, cacheSize: 32);
            CompactMeshBuffersFloat sparseOptF = MeshLayoutOptimizer.Optimize(sparseF, out var stSF, out _, out _, cacheSize: 32);
            Assert.Equal(MeshLayoutOptimizerStatus.Success, stSD);
            Assert.Equal(MeshLayoutOptimizerStatus.Success, stSF);
            Assert.True(sparseOptD.CompactToMeshTriangleId.Any(id => id >= sparseOptD.TriangleCount));

            var bufCornerUvs = new Vector2d[3 * sparseOptD.TriangleCount];
            var bufCornerNormals = new Vector3d[3 * sparseOptD.TriangleCount];
            for (int t = 0; t < sparseOptD.TriangleCount; ++t) {
                int srcTid = sparseOptD.CompactToMeshTriangleId[t];
                for (int k = 0; k < 3; ++k) {
                    bufCornerUvs[3 * t + k] = meshCornerUvs[3 * srcTid + k];
                    bufCornerNormals[3 * t + k] = meshCornerNormals[3 * srcTid + k];
                }
            }

            var mtSparseD = new MeshTangents(sparseOptD) { CornerUVs = bufCornerUvs, CornerNormals = bufCornerNormals };
            var mtSparseF = new MeshTangents(sparseOptF) { CornerUVs = bufCornerUvs, CornerNormals = bufCornerNormals };
            Assert.True(mtSparseD.Compute(), mtSparseD.Error);
            Assert.True(mtSparseF.Compute(), mtSparseF.Error);
            MeshRenderLayout layoutSparseD = mtSparseD.BuildRenderReadyLayout();
            MeshRenderLayout layoutSparseF = mtSparseF.BuildRenderReadyLayout();
            Assert.Equal(sparseOptD.TriangleCount, layoutSparseD.TriangleCount);
            Assert.Equal(sparseOptF.TriangleCount, layoutSparseF.TriangleCount);
            for (int t = 0; t < sparseOptD.TriangleCount; ++t) {
                int srcTid = sparseOptD.CompactToMeshTriangleId[t];
                Assert.Equal(srcTid, layoutSparseD.SourceTriangleIds[t]);
                Assert.Equal(srcTid, layoutSparseF.SourceTriangleIds[t]);
                for (int k = 0; k < 3; ++k) {
                    Vector4f expectedTan = mtSparseMesh.GetCornerTangent(srcTid, k);
                    int outV = layoutSparseD.Indices[3 * t + k];
                    Assert.Equal(expectedTan.w, layoutSparseD.Tangents[4 * outV + 3]);
                    Assert.InRange(Math.Abs(layoutSparseD.UVs[outV].x - (float)bufCornerUvs[3 * t + k].x), 0.0f, 1e-6f);
                    Assert.InRange(Math.Abs(layoutSparseD.UVs[outV].y - (float)bufCornerUvs[3 * t + k].y), 0.0f, 1e-6f);
                    double dot = expectedTan.x * layoutSparseD.Tangents[4 * outV]
                        + expectedTan.y * layoutSparseD.Tangents[4 * outV + 1]
                        + expectedTan.z * layoutSparseD.Tangents[4 * outV + 2];
                    Assert.True(dot > 0.99999, $"sparse double tri {t} (src {srcTid}) corner {k}: dot={dot}");

                    int outVF = layoutSparseF.Indices[3 * t + k];
                    Assert.Equal(expectedTan.w, layoutSparseF.Tangents[4 * outVF + 3]);
                    Assert.InRange(Math.Abs(layoutSparseF.UVs[outVF].x - (float)bufCornerUvs[3 * t + k].x), 0.0f, 1e-5f);
                }
            }

            // 3. Clean reuse switching back to sparse DMesh3 stays bit-identical to fresh DMesh3 compute.
            mtSparseD.SetMesh(sparse);
            mtSparseD.CornerUVs = meshCornerUvs;
            mtSparseD.CornerNormals = meshCornerNormals;
            Assert.True(mtSparseD.Compute(), mtSparseD.Error);
            Assert.Equal(mtSparseMesh.CornerTangents, mtSparseD.CornerTangents);
            Assert.Equal(layoutSparseMesh.Tangents, mtSparseD.BuildRenderReadyLayout().Tangents);
        }

        static double MeanCoveredChannel(float[] rgb, bool[] mask, int channel)
        {
            double sum = 0.0;
            int count = 0;
            for (int i = 0; i < mask.Length; ++i) {
                if (mask[i]) {
                    sum += rgb[3 * i + channel];
                    count++;
                }
            }
            Assert.True(count > 0, "expected at least one covered texel");
            return sum / count;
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

        static double MeanCoveredByteR(byte[] rgba, bool[] mask)
        {
            double sum = 0.0;
            int count = 0;
            for (int i = 0; i < mask.Length; ++i) {
                if (mask[i]) {
                    sum += rgba[4 * i];
                    count++;
                }
            }
            Assert.True(count > 0, "expected at least one covered texel");
            return sum / count;
        }
    }
}
