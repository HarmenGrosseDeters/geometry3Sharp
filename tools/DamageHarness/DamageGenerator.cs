using System;
using System.Collections.Generic;
using g3;

namespace DamageStudy
{
    public sealed class DamagedCase
    {
        public DMesh3 DamagedMesh;
        public RawMesh AddedBody;
        public bool[] DeletedRefTriMask;
        public bool HasHoleDamage;
        public double ActualDamageShare;
        public double MaxVertexJitter;
        public int AffectedTris;
    }

    public static class DamageGenerator
    {
        public static RawMesh ToRawMesh(DMesh3 mesh)
        {
            if (mesh == null || mesh.TriangleCount == 0)
                return new RawMesh(new double[0], new double[0], new double[0], new int[0], new int[0], new int[0]);

            int vCap = mesh.MaxVertexID;
            int[] vMap = new int[vCap];
            for (int i = 0; i < vCap; ++i) vMap[i] = -1;

            int vCount = 0;
            foreach (int vid in mesh.VertexIndices())
                vMap[vid] = vCount++;

            double[] vx = new double[vCount];
            double[] vy = new double[vCount];
            double[] vz = new double[vCount];
            foreach (int vid in mesh.VertexIndices())
            {
                int idx = vMap[vid];
                Vector3d p = mesh.GetVertex(vid);
                vx[idx] = p.x; vy[idx] = p.y; vz[idx] = p.z;
            }

            int tCount = mesh.TriangleCount;
            int[] ta = new int[tCount];
            int[] tb = new int[tCount];
            int[] tc = new int[tCount];
            int ti = 0;
            foreach (int tid in mesh.TriangleIndices())
            {
                Index3i t = mesh.GetTriangle(tid);
                ta[ti] = vMap[t.a];
                tb[ti] = vMap[t.b];
                tc[ti] = vMap[t.c];
                ti++;
            }
            return new RawMesh(vx, vy, vz, ta, tb, tc);
        }

        public static DMesh3 FromRawMesh(RawMesh r)
        {
            var m = new DMesh3();
            for (int i = 0; i < r.VertexCount; ++i)
                m.AppendVertex(new Vector3d(r.Vx[i], r.Vy[i], r.Vz[i]));
            for (int t = 0; t < r.TriCount; ++t)
                m.AppendTriangle(r.Ta[t], r.Tb[t], r.Tc[t]);
            return m;
        }

        public static uint HashSeed(int baseSeed, int modelId, int typeIdx, int levelIdx)
        {
            unchecked
            {
                uint h = 2166136261u;
                h = (h ^ (uint)baseSeed) * 16777619u;
                h = (h ^ (uint)modelId) * 16777619u;
                h = (h ^ (uint)typeIdx) * 16777619u;
                h = (h ^ (uint)levelIdx) * 16777619u;
                return h == 0 ? 1u : h;
            }
        }

        static double TriArea(RawMesh m, int t)
        {
            int a = m.Ta[t], b = m.Tb[t], c = m.Tc[t];
            double e1x = m.Vx[b] - m.Vx[a], e1y = m.Vy[b] - m.Vy[a], e1z = m.Vz[b] - m.Vz[a];
            double e2x = m.Vx[c] - m.Vx[a], e2y = m.Vy[c] - m.Vy[a], e2z = m.Vz[c] - m.Vz[a];
            double nx = e1y * e2z - e1z * e2y;
            double ny = e1z * e2x - e1x * e2z;
            double nz = e1x * e2y - e1y * e2x;
            return 0.5 * Math.Sqrt(nx * nx + ny * ny + nz * nz);
        }

        static List<int>[] BuildTriEdgeAdjacency(RawMesh m)
        {
            var adj = new List<int>[m.TriCount];
            for (int t = 0; t < m.TriCount; ++t) adj[t] = new List<int>(3);
            var edgeOwner = new Dictionary<long, int>(m.TriCount * 3);
            for (int t = 0; t < m.TriCount; ++t)
            {
                int[] vs = { m.Ta[t], m.Tb[t], m.Tc[t] };
                for (int k = 0; k < 3; ++k)
                {
                    int u = vs[k], v = vs[(k + 1) % 3];
                    long key = u < v ? (((long)u << 32) | (uint)v) : (((long)v << 32) | (uint)u);
                    int other;
                    if (edgeOwner.TryGetValue(key, out other))
                    {
                        adj[t].Add(other);
                        adj[other].Add(t);
                    }
                    else
                    {
                        edgeOwner[key] = t;
                    }
                }
            }
            return adj;
        }

        static bool[] SelectBfsPatch(RawMesh m, double targetShare, Random rng, out double actualArea, out int count)
        {
            var adj = BuildTriEdgeAdjacency(m);
            bool[] sel = new bool[m.TriCount];
            double targetArea = targetShare * m.TotalArea;
            actualArea = 0.0;
            count = 0;
            if (m.TriCount == 0) return sel;

            int start = rng.Next(m.TriCount);
            var q = new Queue<int>();
            sel[start] = true;
            q.Enqueue(start);
            actualArea += TriArea(m, start);
            count = 1;

            while (q.Count > 0 && actualArea < targetArea)
            {
                int cur = q.Dequeue();
                var nbrs = adj[cur];
                for (int i = 0; i < nbrs.Count && actualArea < targetArea; ++i)
                {
                    int nb = nbrs[i];
                    if (!sel[nb])
                    {
                        sel[nb] = true;
                        q.Enqueue(nb);
                        actualArea += TriArea(m, nb);
                        count++;
                    }
                }
            }
            return sel;
        }

        static bool[] SelectScattered(RawMesh m, double targetShare, Random rng, out double actualArea, out int count)
        {
            bool[] sel = new bool[m.TriCount];
            int[] order = new int[m.TriCount];
            for (int i = 0; i < order.Length; ++i) order[i] = i;
            for (int i = order.Length - 1; i > 0; --i)
            {
                int j = rng.Next(i + 1);
                int tmp = order[i]; order[i] = order[j]; order[j] = tmp;
            }

            double targetArea = targetShare * m.TotalArea;
            actualArea = 0.0;
            count = 0;
            bool[] vertUsed = new bool[m.VertexCount];

            for (int i = 0; i < order.Length && actualArea < targetArea; ++i)
            {
                int t = order[i];
                int a = m.Ta[t], b = m.Tb[t], c = m.Tc[t];
                if (vertUsed[a] || vertUsed[b] || vertUsed[c]) continue;
                sel[t] = true;
                vertUsed[a] = vertUsed[b] = vertUsed[c] = true;
                actualArea += TriArea(m, t);
                count++;
            }

            for (int i = 0; i < order.Length && actualArea < targetArea; ++i)
            {
                int t = order[i];
                if (sel[t]) continue;
                sel[t] = true;
                actualArea += TriArea(m, t);
                count++;
            }
            return sel;
        }

        static bool[] SelectCutoutWall(RawMesh m, double targetShare, Random rng, out double actualArea, out int count)
        {
            bool[] sel = new bool[m.TriCount];
            actualArea = 0.0;
            count = 0;
            if (m.TriCount == 0) return sel;

            double nx = rng.NextDouble() * 2.0 - 1.0;
            double ny = rng.NextDouble() * 2.0 - 1.0;
            double nz = rng.NextDouble() * 2.0 - 1.0;
            double nlen = Math.Sqrt(nx * nx + ny * ny + nz * nz);
            if (nlen < 1e-6) { nx = 1; ny = 0; nz = 0; nlen = 1; }
            nx /= nlen; ny /= nlen; nz /= nlen;

            int seedTri = rng.Next(m.TriCount);
            double px = (m.Vx[m.Ta[seedTri]] + m.Vx[m.Tb[seedTri]] + m.Vx[m.Tc[seedTri]]) / 3.0;
            double py = (m.Vy[m.Ta[seedTri]] + m.Vy[m.Tb[seedTri]] + m.Vy[m.Tc[seedTri]]) / 3.0;
            double pz = (m.Vz[m.Ta[seedTri]] + m.Vz[m.Tb[seedTri]] + m.Vz[m.Tc[seedTri]]) / 3.0;

            double[] dist = new double[m.TriCount];
            int[] idx = new int[m.TriCount];
            for (int t = 0; t < m.TriCount; ++t)
            {
                double cx = (m.Vx[m.Ta[t]] + m.Vx[m.Tb[t]] + m.Vx[m.Tc[t]]) / 3.0;
                double cy = (m.Vy[m.Ta[t]] + m.Vy[m.Tb[t]] + m.Vy[m.Tc[t]]) / 3.0;
                double cz = (m.Vz[m.Ta[t]] + m.Vz[m.Tb[t]] + m.Vz[m.Tc[t]]) / 3.0;
                dist[t] = Math.Abs((cx - px) * nx + (cy - py) * ny + (cz - pz) * nz);
                idx[t] = t;
            }
            Array.Sort(dist, idx);

            double targetArea = targetShare * m.TotalArea;
            for (int i = 0; i < idx.Length && actualArea < targetArea; ++i)
            {
                int t = idx[i];
                sel[t] = true;
                actualArea += TriArea(m, t);
                count++;
            }
            return sel;
        }

        static RawMesh BuildOverlappingBox(RawMesh m, double targetShare, Random rng)
        {
            int seedTri = rng.Next(m.TriCount);
            double cx = (m.Vx[m.Ta[seedTri]] + m.Vx[m.Tb[seedTri]] + m.Vx[m.Tc[seedTri]]) / 3.0;
            double cy = (m.Vy[m.Ta[seedTri]] + m.Vy[m.Tb[seedTri]] + m.Vy[m.Tc[seedTri]]) / 3.0;
            double cz = (m.Vz[m.Ta[seedTri]] + m.Vz[m.Tb[seedTri]] + m.Vz[m.Tc[seedTri]]) / 3.0;

            double side = Math.Sqrt(Math.Max(1e-12, targetShare * m.TotalArea / 6.0));
            double minSide = 0.02 * m.Diag;
            double maxSide = 0.55 * m.Diag;
            if (side < minSide) side = minSide;
            if (side > maxSide) side = maxSide;

            var gen = new TrivialBox3Generator
            {
                Box = new Box3d(Vector3d.Zero, new Vector3d(side * 0.5, side * 0.5, side * 0.5)),
                NoSharedVertices = false
            };
            DMesh3 box = gen.Generate().MakeDMesh();
            Vector3d axis = new Vector3d(rng.NextDouble() * 2 - 1, rng.NextDouble() * 2 - 1, rng.NextDouble() * 2 - 1);
            if (axis.LengthSquared < 1e-6) axis = new Vector3d(0.37, 0.71, 0.59);
            axis.Normalize();
            double angleDeg = 17.0 + rng.NextDouble() * 55.0;
            MeshTransforms.Rotate(box, Vector3d.Zero, Quaterniond.AxisAngleD(axis, angleDeg));
            MeshTransforms.Translate(box, new Vector3d(cx, cy, cz));
            return ToRawMesh(box);
        }

        public static DamagedCase ApplyDamage(RawMesh clean, string damageType, double targetShare, uint seed, int modelIdx)
        {
            var rng = new Random((int)seed);
            var res = new DamagedCase();

            if (damageType == "patch_hole")
            {
                bool[] del = SelectBfsPatch(clean, targetShare, rng, out double area, out int cnt);
                res.DamagedMesh = BuildWithMask(clean, del, null, null, null, null, null);
                res.DeletedRefTriMask = del;
                res.HasHoleDamage = true;
                res.ActualDamageShare = area / clean.TotalArea;
                res.AffectedTris = cnt;
                return res;
            }

            if (damageType == "scattered_holes")
            {
                bool[] del = SelectScattered(clean, targetShare, rng, out double area, out int cnt);
                res.DamagedMesh = BuildWithMask(clean, del, null, null, null, null, null);
                res.DeletedRefTriMask = del;
                res.HasHoleDamage = true;
                res.ActualDamageShare = area / clean.TotalArea;
                res.AffectedTris = cnt;
                return res;
            }

            if (damageType == "cutout_wall")
            {
                bool[] del = SelectCutoutWall(clean, targetShare, rng, out double area, out int cnt);
                res.DamagedMesh = BuildWithMask(clean, del, null, null, null, null, null);
                res.DeletedRefTriMask = del;
                res.HasHoleDamage = true;
                res.ActualDamageShare = area / clean.TotalArea;
                res.AffectedTris = cnt;
                return res;
            }

            if (damageType == "flipped_tris")
            {
                double area; int cnt;
                bool[] flip = (modelIdx % 2 == 0)
                    ? SelectScattered(clean, targetShare, rng, out area, out cnt)
                    : SelectBfsPatch(clean, targetShare, rng, out area, out cnt);
                res.DamagedMesh = BuildWithMask(clean, null, flip, null, null, null, null);
                res.ActualDamageShare = area / clean.TotalArea;
                res.AffectedTris = cnt;
                return res;
            }

            if (damageType == "moved_verts")
            {
                bool[] patch = SelectBfsPatch(clean, targetShare, rng, out double area, out int cnt);
                double maxJitter;
                Vector3d[] moved = ComputeMovedVertices(clean, patch, rng, out maxJitter);
                res.DamagedMesh = BuildWithMask(clean, null, null, moved, null, null, null);
                res.ActualDamageShare = area / clean.TotalArea;
                res.MaxVertexJitter = maxJitter;
                res.AffectedTris = cnt;
                return res;
            }

            if (damageType == "overlapping_body")
            {
                RawMesh box = BuildOverlappingBox(clean, targetShare, rng);
                DMesh3 combined = FromRawMesh(clean);
                AppendRaw(combined, box);
                res.DamagedMesh = combined;
                res.AddedBody = box;
                res.ActualDamageShare = box.TotalArea / clean.TotalArea;
                res.AffectedTris = box.TriCount;
                return res;
            }

            if (damageType == "doubled_tris")
            {
                bool[] dup = SelectScattered(clean, targetShare, rng, out double area, out int cnt);
                res.DamagedMesh = BuildWithMask(clean, null, null, null, dup, null, rng);
                res.ActualDamageShare = area / clean.TotalArea;
                res.AffectedTris = cnt;
                return res;
            }

            if (damageType == "t_junctions")
            {
                bool[] split = SelectScattered(clean, targetShare, rng, out double area, out int cnt);
                res.DamagedMesh = BuildWithMask(clean, null, null, null, null, split, null);
                res.ActualDamageShare = area / clean.TotalArea;
                res.AffectedTris = cnt;
                return res;
            }

            if (damageType == "mix_patch_flip")
            {
                bool[] del = SelectBfsPatch(clean, targetShare, rng, out double a1, out int c1);
                bool[] flip = SelectScattered(clean, targetShare, rng, out double a2, out int c2);
                res.DamagedMesh = BuildWithMask(clean, del, flip, null, null, null, null);
                res.DeletedRefTriMask = del;
                res.HasHoleDamage = true;
                res.ActualDamageShare = (a1 + a2) / clean.TotalArea;
                res.AffectedTris = c1 + c2;
                return res;
            }

            if (damageType == "mix_scat_tjunc")
            {
                bool[] del = SelectScattered(clean, targetShare, rng, out double a1, out int c1);
                bool[] split = SelectScattered(clean, targetShare, rng, out double a2, out int c2);
                res.DamagedMesh = BuildWithMask(clean, del, null, null, null, split, null);
                res.DeletedRefTriMask = del;
                res.HasHoleDamage = true;
                res.ActualDamageShare = (a1 + a2) / clean.TotalArea;
                res.AffectedTris = c1 + c2;
                return res;
            }

            if (damageType == "mix_move_double")
            {
                bool[] patch = SelectBfsPatch(clean, targetShare, rng, out double a1, out int c1);
                Vector3d[] moved = ComputeMovedVertices(clean, patch, rng, out double maxJ);
                bool[] dup = SelectScattered(clean, targetShare, rng, out double a2, out int c2);
                res.DamagedMesh = BuildWithMask(clean, null, null, moved, dup, null, rng);
                res.ActualDamageShare = (a1 + a2) / clean.TotalArea;
                res.MaxVertexJitter = maxJ;
                res.AffectedTris = c1 + c2;
                return res;
            }

            if (damageType == "mix_overlap_flip")
            {
                RawMesh box = BuildOverlappingBox(clean, targetShare, rng);
                bool[] flip = SelectScattered(clean, targetShare, rng, out double a2, out int c2);
                DMesh3 m = BuildWithMask(clean, null, flip, null, null, null, null);
                AppendRaw(m, box);
                res.DamagedMesh = m;
                res.AddedBody = box;
                res.ActualDamageShare = (box.TotalArea + a2) / clean.TotalArea;
                res.AffectedTris = box.TriCount + c2;
                return res;
            }

            throw new ArgumentException("Unknown damageType: " + damageType);
        }

        static Vector3d[] ComputeMovedVertices(RawMesh clean, bool[] patch, Random rng, out double maxActualJitter)
        {
            bool[] selVert = new bool[clean.VertexCount];
            double[] minEdge = new double[clean.VertexCount];
            for (int i = 0; i < minEdge.Length; ++i) minEdge[i] = double.PositiveInfinity;

            for (int t = 0; t < clean.TriCount; ++t)
            {
                int a = clean.Ta[t], b = clean.Tb[t], c = clean.Tc[t];
                if (patch[t]) selVert[a] = selVert[b] = selVert[c] = true;
                UpdateMinEdge(clean, a, b, minEdge);
                UpdateMinEdge(clean, b, c, minEdge);
                UpdateMinEdge(clean, c, a, minEdge);
            }

            Vector3d[] pos = new Vector3d[clean.VertexCount];
            double baseAmp = 0.008 * clean.Diag;
            maxActualJitter = 0.0;
            for (int v = 0; v < clean.VertexCount; ++v)
            {
                Vector3d p = new Vector3d(clean.Vx[v], clean.Vy[v], clean.Vz[v]);
                if (selVert[v])
                {
                    double dx = rng.NextDouble() * 2.0 - 1.0;
                    double dy = rng.NextDouble() * 2.0 - 1.0;
                    double dz = rng.NextDouble() * 2.0 - 1.0;
                    double len = Math.Sqrt(dx * dx + dy * dy + dz * dz);
                    if (len < 1e-9) { dx = 1; dy = 0; dz = 0; len = 1; }
                    double amp = Math.Min(baseAmp, double.IsInfinity(minEdge[v]) ? baseAmp : 2.0 * minEdge[v]);
                    double mag = amp * (0.4 + 0.6 * rng.NextDouble());
                    p = new Vector3d(p.x + dx / len * mag, p.y + dy / len * mag, p.z + dz / len * mag);
                    if (mag > maxActualJitter) maxActualJitter = mag;
                }
                pos[v] = p;
            }
            return pos;
        }

        static void UpdateMinEdge(RawMesh m, int u, int v, double[] minEdge)
        {
            double dx = m.Vx[u] - m.Vx[v], dy = m.Vy[u] - m.Vy[v], dz = m.Vz[u] - m.Vz[v];
            double d = Math.Sqrt(dx * dx + dy * dy + dz * dz);
            if (d > 0)
            {
                if (d < minEdge[u]) minEdge[u] = d;
                if (d < minEdge[v]) minEdge[v] = d;
            }
        }

        static DMesh3 BuildWithMask(
            RawMesh clean,
            bool[] deleteMask,
            bool[] flipMask,
            Vector3d[] customVerts,
            bool[] doubleMask,
            bool[] tJuncMask,
            Random rng)
        {
            var m = new DMesh3();
            for (int v = 0; v < clean.VertexCount; ++v)
            {
                Vector3d p = customVerts != null ? customVerts[v] : new Vector3d(clean.Vx[v], clean.Vy[v], clean.Vz[v]);
                m.AppendVertex(p);
            }

            int dupToggle = 0;
            for (int t = 0; t < clean.TriCount; ++t)
            {
                if (deleteMask != null && deleteMask[t]) continue;
                int a = clean.Ta[t], b = clean.Tb[t], c = clean.Tc[t];
                if (flipMask != null && flipMask[t])
                {
                    int tmp = b; b = c; c = tmp;
                }

                if (tJuncMask != null && tJuncMask[t])
                {
                    Vector3d pa = m.GetVertex(a), pb = m.GetVertex(b), pc = m.GetVertex(c);
                    int mab = m.AppendVertex(0.5 * (pa + pb));
                    int mbc = m.AppendVertex(0.5 * (pb + pc));
                    int mca = m.AppendVertex(0.5 * (pc + pa));
                    m.AppendTriangle(a, mab, mca);
                    m.AppendTriangle(mab, b, mbc);
                    m.AppendTriangle(mca, mbc, c);
                    m.AppendTriangle(mab, mbc, mca);
                }
                else
                {
                    int tid = m.AppendTriangle(a, b, c);
                    if (tid < 0)
                    {
                        int a2 = m.AppendVertex(m.GetVertex(a));
                        int b2 = m.AppendVertex(m.GetVertex(b));
                        int c2 = m.AppendVertex(m.GetVertex(c));
                        m.AppendTriangle(a2, b2, c2);
                    }
                }

                if (doubleMask != null && doubleMask[t])
                {
                    int a2 = m.AppendVertex(m.GetVertex(a));
                    int b2 = m.AppendVertex(m.GetVertex(b));
                    int c2 = m.AppendVertex(m.GetVertex(c));
                    if ((dupToggle++ & 1) == 0)
                        m.AppendTriangle(a2, c2, b2);
                    else
                        m.AppendTriangle(a2, b2, c2);
                }
            }
            return m;
        }

        static void AppendRaw(DMesh3 dst, RawMesh src)
        {
            int[] map = new int[src.VertexCount];
            for (int i = 0; i < src.VertexCount; ++i)
                map[i] = dst.AppendVertex(new Vector3d(src.Vx[i], src.Vy[i], src.Vz[i]));
            for (int t = 0; t < src.TriCount; ++t)
                dst.AppendTriangle(map[src.Ta[t]], map[src.Tb[t]], map[src.Tc[t]]);
        }
    }
}
