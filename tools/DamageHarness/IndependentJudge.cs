using System;
using System.Collections.Generic;
using System.Numerics;

namespace DamageStudy
{
    public sealed class RawMesh
    {
        public readonly double[] Vx;
        public readonly double[] Vy;
        public readonly double[] Vz;
        public readonly int[] Ta;
        public readonly int[] Tb;
        public readonly int[] Tc;
        public readonly int VertexCount;
        public readonly int TriCount;
        public readonly double MinX, MinY, MinZ, MaxX, MaxY, MaxZ, Diag;
        public readonly double TotalArea;
        public readonly double SignedVolume;
        public readonly bool AllFinite;
        public readonly int DegenerateTris;

        public RawMesh(double[] vx, double[] vy, double[] vz, int[] ta, int[] tb, int[] tc)
        {
            Vx = vx; Vy = vy; Vz = vz;
            Ta = ta; Tb = tb; Tc = tc;
            VertexCount = vx.Length;
            TriCount = ta.Length;

            bool finite = true;
            double minX = double.PositiveInfinity, minY = double.PositiveInfinity, minZ = double.PositiveInfinity;
            double maxX = double.NegativeInfinity, maxY = double.NegativeInfinity, maxZ = double.NegativeInfinity;
            for (int i = 0; i < VertexCount; ++i)
            {
                double x = vx[i], y = vy[i], z = vz[i];
                if (double.IsNaN(x) || double.IsInfinity(x) ||
                    double.IsNaN(y) || double.IsInfinity(y) ||
                    double.IsNaN(z) || double.IsInfinity(z))
                {
                    finite = false;
                    continue;
                }
                if (x < minX) minX = x; if (x > maxX) maxX = x;
                if (y < minY) minY = y; if (y > maxY) maxY = y;
                if (z < minZ) minZ = z; if (z > maxZ) maxZ = z;
            }
            AllFinite = finite && VertexCount > 0 && TriCount > 0;
            if (!AllFinite || double.IsInfinity(minX))
            {
                MinX = MinY = MinZ = MaxX = MaxY = MaxZ = Diag = TotalArea = SignedVolume = 0;
                DegenerateTris = TriCount;
                return;
            }
            MinX = minX; MinY = minY; MinZ = minZ;
            MaxX = maxX; MaxY = maxY; MaxZ = maxZ;
            double dx = maxX - minX, dy = maxY - minY, dz = maxZ - minZ;
            Diag = Math.Sqrt(dx * dx + dy * dy + dz * dz);
            double cx = 0.5 * (minX + maxX), cy = 0.5 * (minY + maxY), cz = 0.5 * (minZ + maxZ);

            double areaSum = 0.0, areaComp = 0.0;
            double volSum = 0.0, volComp = 0.0;
            double degThresh = 1e-18 * Diag * Diag;
            int degen = 0;

            for (int t = 0; t < TriCount; ++t)
            {
                int a = ta[t], b = tb[t], c = tc[t];
                if (a == b || b == c || c == a) { degen++; continue; }
                double ax = vx[a] - cx, ay = vy[a] - cy, az = vz[a] - cz;
                double bx = vx[b] - cx, by = vy[b] - cy, bz = vz[b] - cz;
                double cxp = vx[c] - cx, cyp = vy[c] - cy, czp = vz[c] - cz;

                double e1x = bx - ax, e1y = by - ay, e1z = bz - az;
                double e2x = cxp - ax, e2y = cyp - ay, e2z = czp - az;
                double nx = e1y * e2z - e1z * e2y;
                double ny = e1z * e2x - e1x * e2z;
                double nz = e1x * e2y - e1y * e2x;
                double area = 0.5 * Math.Sqrt(nx * nx + ny * ny + nz * nz);
                if (area <= degThresh || double.IsNaN(area))
                    degen++;
                NeumaierAdd(ref areaSum, ref areaComp, area);

                double bcx = by * czp - bz * cyp;
                double bcy = bz * cxp - bx * czp;
                double bcz = bx * cyp - by * cxp;
                double v6 = ax * bcx + ay * bcy + az * bcz;
                NeumaierAdd(ref volSum, ref volComp, v6);
            }
            DegenerateTris = degen;
            TotalArea = areaSum + areaComp;
            SignedVolume = (volSum + volComp) / 6.0;
        }

        public static void NeumaierAdd(ref double sum, ref double comp, double value)
        {
            double t = sum + value;
            if (Math.Abs(sum) >= Math.Abs(value))
                comp += (sum - t) + value;
            else
                comp += (value - t) + sum;
            sum = t;
        }
    }

    public sealed class RawBvh
    {
        struct Node
        {
            public double MinX, MinY, MinZ, MaxX, MaxY, MaxZ;
            public int Left, Right;
            public int Start, Count;
        }

        readonly RawMesh _m;
        readonly int[] _order;
        readonly Node[] _nodes;
        readonly int _nodeCount;

        public RawBvh(RawMesh m)
        {
            _m = m;
            int n = m.TriCount;
            _order = new int[n];
            for (int i = 0; i < n; ++i) _order[i] = i;
            if (n == 0)
            {
                _nodes = new Node[0];
                _nodeCount = 0;
                return;
            }
            _nodes = new Node[Math.Max(1, 2 * n)];
            int nextNode = 0;
            Build(0, n, ref nextNode);
            _nodeCount = nextNode;
        }

        int Build(int start, int count, ref int nextNode)
        {
            int idx = nextNode++;
            double minX = double.PositiveInfinity, minY = double.PositiveInfinity, minZ = double.PositiveInfinity;
            double maxX = double.NegativeInfinity, maxY = double.NegativeInfinity, maxZ = double.NegativeInfinity;
            double cMinX = double.PositiveInfinity, cMinY = double.PositiveInfinity, cMinZ = double.PositiveInfinity;
            double cMaxX = double.NegativeInfinity, cMaxY = double.NegativeInfinity, cMaxZ = double.NegativeInfinity;

            for (int i = start; i < start + count; ++i)
            {
                int t = _order[i];
                int a = _m.Ta[t], b = _m.Tb[t], c = _m.Tc[t];
                double ax = _m.Vx[a], ay = _m.Vy[a], az = _m.Vz[a];
                double bx = _m.Vx[b], by = _m.Vy[b], bz = _m.Vz[b];
                double cx = _m.Vx[c], cy = _m.Vy[c], cz = _m.Vz[c];

                double tMinX = Math.Min(ax, Math.Min(bx, cx));
                double tMaxX = Math.Max(ax, Math.Max(bx, cx));
                double tMinY = Math.Min(ay, Math.Min(by, cy));
                double tMaxY = Math.Max(ay, Math.Max(by, cy));
                double tMinZ = Math.Min(az, Math.Min(bz, cz));
                double tMaxZ = Math.Max(az, Math.Max(bz, cz));

                if (tMinX < minX) minX = tMinX; if (tMaxX > maxX) maxX = tMaxX;
                if (tMinY < minY) minY = tMinY; if (tMaxY > maxY) maxY = tMaxY;
                if (tMinZ < minZ) minZ = tMinZ; if (tMaxZ > maxZ) maxZ = tMaxZ;

                double mx = (ax + bx + cx) * (1.0 / 3.0);
                double my = (ay + by + cy) * (1.0 / 3.0);
                double mz = (az + bz + cz) * (1.0 / 3.0);
                if (mx < cMinX) cMinX = mx; if (mx > cMaxX) cMaxX = mx;
                if (my < cMinY) cMinY = my; if (my > cMaxY) cMaxY = my;
                if (mz < cMinZ) cMinZ = mz; if (mz > cMaxZ) cMaxZ = mz;
            }

            _nodes[idx].MinX = minX; _nodes[idx].MinY = minY; _nodes[idx].MinZ = minZ;
            _nodes[idx].MaxX = maxX; _nodes[idx].MaxY = maxY; _nodes[idx].MaxZ = maxZ;

            if (count <= 8)
            {
                _nodes[idx].Left = -1;
                _nodes[idx].Right = -1;
                _nodes[idx].Start = start;
                _nodes[idx].Count = count;
                return idx;
            }

            double ex = cMaxX - cMinX, ey = cMaxY - cMinY, ez = cMaxZ - cMinZ;
            int axis = ex >= ey && ex >= ez ? 0 : (ey >= ez ? 1 : 2);
            double pivot = axis == 0 ? 0.5 * (cMinX + cMaxX) : (axis == 1 ? 0.5 * (cMinY + cMaxY) : 0.5 * (cMinZ + cMaxZ));

            int iL = start, iR = start + count - 1;
            while (iL <= iR)
            {
                int t = _order[iL];
                double cv = axis == 0
                    ? (_m.Vx[_m.Ta[t]] + _m.Vx[_m.Tb[t]] + _m.Vx[_m.Tc[t]]) * (1.0 / 3.0)
                    : (axis == 1
                        ? (_m.Vy[_m.Ta[t]] + _m.Vy[_m.Tb[t]] + _m.Vy[_m.Tc[t]]) * (1.0 / 3.0)
                        : (_m.Vz[_m.Ta[t]] + _m.Vz[_m.Tb[t]] + _m.Vz[_m.Tc[t]]) * (1.0 / 3.0));
                if (cv < pivot) { iL++; }
                else
                {
                    int tmp = _order[iL]; _order[iL] = _order[iR]; _order[iR] = tmp;
                    iR--;
                }
            }

            int leftCount = iL - start;
            if (leftCount == 0 || leftCount == count)
                leftCount = count / 2;

            _nodes[idx].Start = -1;
            _nodes[idx].Count = 0;
            _nodes[idx].Left = Build(start, leftCount, ref nextNode);
            _nodes[idx].Right = Build(start + leftCount, count - leftCount, ref nextNode);
            return idx;
        }

        public double NearestDistanceSq(double px, double py, double pz)
        {
            if (_nodeCount == 0) return double.PositiveInfinity;
            double best = double.PositiveInfinity;
            int[] stack = new int[128];
            int sp = 0;
            stack[sp++] = 0;
            while (sp > 0)
            {
                int ni = stack[--sp];
                Node n = _nodes[ni];
                if (BoxDistSq(px, py, pz, n) >= best) continue;
                if (n.Left < 0)
                {
                    int end = n.Start + n.Count;
                    for (int i = n.Start; i < end; ++i)
                    {
                        int t = _order[i];
                        double d2 = PointTriangleDistSq(px, py, pz, _m, t);
                        if (d2 < best) best = d2;
                    }
                }
                else
                {
                    double dL = BoxDistSq(px, py, pz, _nodes[n.Left]);
                    double dR = BoxDistSq(px, py, pz, _nodes[n.Right]);
                    if (dL < dR)
                    {
                        if (dR < best) stack[sp++] = n.Right;
                        if (dL < best) stack[sp++] = n.Left;
                    }
                    else
                    {
                        if (dL < best) stack[sp++] = n.Left;
                        if (dR < best) stack[sp++] = n.Right;
                    }
                }
            }
            return best;
        }

        static double BoxDistSq(double px, double py, double pz, Node n)
        {
            double dx = px < n.MinX ? n.MinX - px : (px > n.MaxX ? px - n.MaxX : 0.0);
            double dy = py < n.MinY ? n.MinY - py : (py > n.MaxY ? py - n.MaxY : 0.0);
            double dz = pz < n.MinZ ? n.MinZ - pz : (pz > n.MaxZ ? pz - n.MaxZ : 0.0);
            return dx * dx + dy * dy + dz * dz;
        }

        static double PointTriangleDistSq(double px, double py, double pz, RawMesh m, int t)
        {
            int ia = m.Ta[t], ib = m.Tb[t], ic = m.Tc[t];
            double ax = m.Vx[ia], ay = m.Vy[ia], az = m.Vz[ia];
            double bx = m.Vx[ib], by = m.Vy[ib], bz = m.Vz[ib];
            double cx = m.Vx[ic], cy = m.Vy[ic], cz = m.Vz[ic];

            double abx = bx - ax, aby = by - ay, abz = bz - az;
            double acx = cx - ax, acy = cy - ay, acz = cz - az;
            double apx = px - ax, apy = py - ay, apz = pz - az;

            double d1 = abx * apx + aby * apy + abz * apz;
            double d2 = acx * apx + acy * apy + acz * apz;
            if (d1 <= 0.0 && d2 <= 0.0)
                return apx * apx + apy * apy + apz * apz;

            double bpx = px - bx, bpy = py - by, bpz = pz - bz;
            double d3 = abx * bpx + aby * bpy + abz * bpz;
            double d4 = acx * bpx + acy * bpy + acz * bpz;
            if (d3 >= 0.0 && d4 <= d3)
                return bpx * bpx + bpy * bpy + bpz * bpz;

            double vc = d1 * d4 - d3 * d2;
            if (vc <= 0.0 && d1 >= 0.0 && d3 <= 0.0)
            {
                double v = d1 / (d1 - d3);
                double qx = ax + v * abx - px, qy = ay + v * aby - py, qz = az + v * abz - pz;
                return qx * qx + qy * qy + qz * qz;
            }

            double cpx = px - cx, cpy = py - cy, cpz = pz - cz;
            double d5 = abx * cpx + aby * cpy + abz * cpz;
            double d6 = acx * cpx + acy * cpy + acz * cpz;
            if (d6 >= 0.0 && d5 <= d6)
                return cpx * cpx + cpy * cpy + cpz * cpz;

            double vb = d5 * d2 - d1 * d6;
            if (vb <= 0.0 && d2 >= 0.0 && d6 <= 0.0)
            {
                double w = d2 / (d2 - d6);
                double qx = ax + w * acx - px, qy = ay + w * acy - py, qz = az + w * acz - pz;
                return qx * qx + qy * qy + qz * qz;
            }

            double va = d3 * d6 - d5 * d4;
            if (va <= 0.0 && (d4 - d3) >= 0.0 && (d5 - d6) >= 0.0)
            {
                double w = (d4 - d3) / ((d4 - d3) + (d5 - d6));
                double qx = bx + w * (cx - bx) - px, qy = by + w * (cy - by) - py, qz = bz + w * (cz - bz) - pz;
                return qx * qx + qy * qy + qz * qz;
            }

            double denom = 1.0 / (va + vb + vc);
            double v2 = vb * denom;
            double w2 = vc * denom;
            double rx = ax + abx * v2 + acx * w2 - px;
            double ry = ay + aby * v2 + acy * w2 - py;
            double rz = az + abz * v2 + acz * w2 - pz;
            return rx * rx + ry * ry + rz * rz;
        }

        static readonly double[,] RayDirs = new double[,]
        {
            { 0.8213649172, 0.4171928311, 0.3891145632 },
            { -0.3127481923, 0.8914328176, 0.3279269451 },
            { 0.4519283741, -0.5283194712, 0.7187761938 },
            { -0.7318291452, -0.2194817234, 0.6451773284 },
            { 0.1928374651, 0.6718293412, -0.7151492817 }
        };

        public bool IsInside(double ox, double oy, double oz, int rayCount = 3, int excludeComp = -1, int[] triComp = null)
        {
            if (_nodeCount == 0) return false;
            if (ox < _nodes[0].MinX || ox > _nodes[0].MaxX ||
                oy < _nodes[0].MinY || oy > _nodes[0].MaxY ||
                oz < _nodes[0].MinZ || oz > _nodes[0].MaxZ)
                return false;

            int votesIn = 0;
            int validRays = 0;
            for (int r = 0; r < 5 && validRays < rayCount; ++r)
            {
                double dx = RayDirs[r, 0], dy = RayDirs[r, 1], dz = RayDirs[r, 2];
                int hits = CastRayCount(ox, oy, oz, dx, dy, dz, excludeComp, triComp, out bool grazing);
                if (grazing && r < 4) continue;
                validRays++;
                if ((hits & 1) == 1) votesIn++;
            }
            return votesIn * 2 > validRays;
        }

        public int CountEnclosingComponents(double ox, double oy, double oz, int excludeComp, int[] triComp, int compCount)
        {
            if (_nodeCount == 0) return 0;
            int[] hitsPerComp = new int[compCount];
            int[] oddVotes = new int[compCount];
            int validRays = 0;
            for (int r = 0; r < 5 && validRays < 3; ++r)
            {
                Array.Clear(hitsPerComp, 0, compCount);
                bool grazing = CastRayPerComponent(ox, oy, oz, RayDirs[r, 0], RayDirs[r, 1], RayDirs[r, 2], excludeComp, triComp, hitsPerComp);
                if (grazing && r < 4) continue;
                validRays++;
                for (int c = 0; c < compCount; ++c)
                    if ((hitsPerComp[c] & 1) == 1) oddVotes[c]++;
            }
            int enclosing = 0;
            for (int c = 0; c < compCount; ++c)
                if (c != excludeComp && oddVotes[c] * 2 > validRays)
                    enclosing++;
            return enclosing;
        }

        int CastRayCount(double ox, double oy, double oz, double dx, double dy, double dz, int excludeComp, int[] triComp, out bool grazing)
        {
            grazing = false;
            int hits = 0;
            double invDx = 1.0 / dx, invDy = 1.0 / dy, invDz = 1.0 / dz;
            int[] stack = new int[128];
            int sp = 0;
            stack[sp++] = 0;
            while (sp > 0)
            {
                Node n = _nodes[stack[--sp]];
                if (!RayIntersectsBox(ox, oy, oz, invDx, invDy, invDz, n)) continue;
                if (n.Left < 0)
                {
                    int end = n.Start + n.Count;
                    for (int i = n.Start; i < end; ++i)
                    {
                        int t = _order[i];
                        if (triComp != null && triComp[t] == excludeComp) continue;
                        int hit = RayTriangleHit(ox, oy, oz, dx, dy, dz, _m, t);
                        if (hit < 0) grazing = true;
                        else if (hit > 0) hits++;
                    }
                }
                else
                {
                    stack[sp++] = n.Left;
                    stack[sp++] = n.Right;
                }
            }
            return hits;
        }

        bool CastRayPerComponent(double ox, double oy, double oz, double dx, double dy, double dz, int excludeComp, int[] triComp, int[] hitsPerComp)
        {
            bool grazing = false;
            double invDx = 1.0 / dx, invDy = 1.0 / dy, invDz = 1.0 / dz;
            int[] stack = new int[128];
            int sp = 0;
            stack[sp++] = 0;
            while (sp > 0)
            {
                Node n = _nodes[stack[--sp]];
                if (!RayIntersectsBox(ox, oy, oz, invDx, invDy, invDz, n)) continue;
                if (n.Left < 0)
                {
                    int end = n.Start + n.Count;
                    for (int i = n.Start; i < end; ++i)
                    {
                        int t = _order[i];
                        int c = triComp[t];
                        if (c == excludeComp) continue;
                        int hit = RayTriangleHit(ox, oy, oz, dx, dy, dz, _m, t);
                        if (hit < 0) grazing = true;
                        else if (hit > 0) hitsPerComp[c]++;
                    }
                }
                else
                {
                    stack[sp++] = n.Left;
                    stack[sp++] = n.Right;
                }
            }
            return grazing;
        }

        static bool RayIntersectsBox(double ox, double oy, double oz, double invDx, double invDy, double invDz, Node n)
        {
            double tx1 = (n.MinX - ox) * invDx;
            double tx2 = (n.MaxX - ox) * invDx;
            double tmin = Math.Min(tx1, tx2);
            double tmax = Math.Max(tx1, tx2);

            double ty1 = (n.MinY - oy) * invDy;
            double ty2 = (n.MaxY - oy) * invDy;
            tmin = Math.Max(tmin, Math.Min(ty1, ty2));
            tmax = Math.Min(tmax, Math.Max(ty1, ty2));

            double tz1 = (n.MinZ - oz) * invDz;
            double tz2 = (n.MaxZ - oz) * invDz;
            tmin = Math.Max(tmin, Math.Min(tz1, tz2));
            tmax = Math.Min(tmax, Math.Max(tz1, tz2));

            return tmax >= Math.Max(0.0, tmin);
        }

        static int RayTriangleHit(double ox, double oy, double oz, double dx, double dy, double dz, RawMesh m, int t)
        {
            int ia = m.Ta[t], ib = m.Tb[t], ic = m.Tc[t];
            double ax = m.Vx[ia], ay = m.Vy[ia], az = m.Vz[ia];
            double e1x = m.Vx[ib] - ax, e1y = m.Vy[ib] - ay, e1z = m.Vz[ib] - az;
            double e2x = m.Vx[ic] - ax, e2y = m.Vy[ic] - ay, e2z = m.Vz[ic] - az;

            double px = dy * e2z - dz * e2y;
            double py = dz * e2x - dx * e2z;
            double pz = dx * e2y - dy * e2x;
            double det = e1x * px + e1y * py + e1z * pz;
            if (Math.Abs(det) < 1e-14) return 0;

            double invDet = 1.0 / det;
            double tx = ox - ax, ty = oy - ay, tz = oz - az;
            double u = (tx * px + ty * py + tz * pz) * invDet;
            if (u < -1e-9 || u > 1.0 + 1e-9) return 0;

            double qx = ty * e1z - tz * e1y;
            double qy = tz * e1x - tx * e1z;
            double qz = tx * e1y - ty * e1x;
            double v = (dx * qx + dy * qy + dz * qz) * invDet;
            if (v < -1e-9 || u + v > 1.0 + 1e-9) return 0;

            double dist = (e2x * qx + e2y * qy + e2z * qz) * invDet;
            if (dist <= 1e-11) return 0;

            double w = 1.0 - u - v;
            if (u < 1e-8 || v < 1e-8 || w < 1e-8) return -1;
            return 1;
        }

        public int CountSelfIntersections(int stopAt = 1)
        {
            if (_nodeCount == 0) return 0;
            int hits = 0;
            double eps = Math.Max(1e-12, _m.Diag * 1e-10);
            var stack = new Stack<long>();
            stack.Push(0);
            while (stack.Count > 0 && hits < stopAt)
            {
                long pair = stack.Pop();
                int a = (int)(pair >> 32);
                int b = (int)(uint)pair;
                Node na = _nodes[a], nb = _nodes[b];
                if (!BoxesOverlap(na, nb)) continue;

                if (na.Left < 0 && nb.Left < 0)
                {
                    if (a == b)
                    {
                        for (int i = na.Start; i < na.Start + na.Count && hits < stopAt; ++i)
                        {
                            int t1 = _order[i];
                            for (int j = i + 1; j < na.Start + na.Count && hits < stopAt; ++j)
                            {
                                if (TrianglesCross(_m, t1, _order[j], eps))
                                    hits++;
                            }
                        }
                    }
                    else
                    {
                        for (int i = na.Start; i < na.Start + na.Count && hits < stopAt; ++i)
                        {
                            int t1 = _order[i];
                            for (int j = nb.Start; j < nb.Start + nb.Count && hits < stopAt; ++j)
                            {
                                if (TrianglesCross(_m, t1, _order[j], eps))
                                    hits++;
                            }
                        }
                    }
                }
                else if (a == b)
                {
                    stack.Push(((long)na.Left << 32) | (uint)na.Left);
                    stack.Push(((long)na.Right << 32) | (uint)na.Right);
                    stack.Push(((long)na.Left << 32) | (uint)na.Right);
                }
                else if (na.Left < 0)
                {
                    stack.Push(((long)a << 32) | (uint)nb.Left);
                    stack.Push(((long)a << 32) | (uint)nb.Right);
                }
                else if (nb.Left < 0)
                {
                    stack.Push(((long)na.Left << 32) | (uint)b);
                    stack.Push(((long)na.Right << 32) | (uint)b);
                }
                else
                {
                    stack.Push(((long)na.Left << 32) | (uint)nb.Left);
                    stack.Push(((long)na.Left << 32) | (uint)nb.Right);
                    stack.Push(((long)na.Right << 32) | (uint)nb.Left);
                    stack.Push(((long)na.Right << 32) | (uint)nb.Right);
                }
            }
            return hits;
        }

        static bool BoxesOverlap(Node a, Node b)
        {
            return a.MinX <= b.MaxX && a.MaxX >= b.MinX &&
                   a.MinY <= b.MaxY && a.MaxY >= b.MinY &&
                   a.MinZ <= b.MaxZ && a.MaxZ >= b.MinZ;
        }

        static bool TrianglesCross(RawMesh m, int t1, int t2, double eps)
        {
            int a1 = m.Ta[t1], b1 = m.Tb[t1], c1 = m.Tc[t1];
            int a2 = m.Ta[t2], b2 = m.Tb[t2], c2 = m.Tc[t2];
            int shared = 0;
            if (a1 == a2 || a1 == b2 || a1 == c2) shared++;
            if (b1 == a2 || b1 == b2 || b1 == c2) shared++;
            if (c1 == a2 || c1 == b2 || c1 == c2) shared++;
            if (shared >= 2) return false;

            if (shared == 1)
            {
                int opp1u, opp1v, opp2u, opp2v;
                if (a1 == a2 || a1 == b2 || a1 == c2) { opp1u = b1; opp1v = c1; }
                else if (b1 == a2 || b1 == b2 || b1 == c2) { opp1u = c1; opp1v = a1; }
                else { opp1u = a1; opp1v = b1; }

                if (a2 == a1 || a2 == b1 || a2 == c1) { opp2u = b2; opp2v = c2; }
                else if (b2 == a1 || b2 == b1 || b2 == c1) { opp2u = c2; opp2v = a2; }
                else { opp2u = a2; opp2v = b2; }

                return SegmentPiercesTriangleStrict(m, opp1u, opp1v, t2, eps) ||
                       SegmentPiercesTriangleStrict(m, opp2u, opp2v, t1, eps);
            }

            if (SegmentPiercesTriangleStrict(m, a1, b1, t2, eps) ||
                SegmentPiercesTriangleStrict(m, b1, c1, t2, eps) ||
                SegmentPiercesTriangleStrict(m, c1, a1, t2, eps) ||
                SegmentPiercesTriangleStrict(m, a2, b2, t1, eps) ||
                SegmentPiercesTriangleStrict(m, b2, c2, t1, eps) ||
                SegmentPiercesTriangleStrict(m, c2, a2, t1, eps))
                return true;

            return false;
        }

        static bool SegmentPiercesTriangleStrict(RawMesh m, int u, int v, int t, double eps)
        {
            double ox = m.Vx[u], oy = m.Vy[u], oz = m.Vz[u];
            double dx = m.Vx[v] - ox, dy = m.Vy[v] - oy, dz = m.Vz[v] - oz;

            int ia = m.Ta[t], ib = m.Tb[t], ic = m.Tc[t];
            double ax = m.Vx[ia], ay = m.Vy[ia], az = m.Vz[ia];
            double e1x = m.Vx[ib] - ax, e1y = m.Vy[ib] - ay, e1z = m.Vz[ib] - az;
            double e2x = m.Vx[ic] - ax, e2y = m.Vy[ic] - ay, e2z = m.Vz[ic] - az;

            double px = dy * e2z - dz * e2y;
            double py = dz * e2x - dx * e2z;
            double pz = dx * e2y - dy * e2x;
            double det = e1x * px + e1y * py + e1z * pz;
            if (Math.Abs(det) < 1e-18) return false;

            double invDet = 1.0 / det;
            double tx = ox - ax, ty = oy - ay, tz = oz - az;
            double bu = (tx * px + ty * py + tz * pz) * invDet;
            if (bu <= 1e-7 || bu >= 1.0 - 1e-7) return false;

            double qx = ty * e1z - tz * e1y;
            double qy = tz * e1x - tx * e1z;
            double qz = tx * e1y - ty * e1x;
            double bv = (dx * qx + dy * qy + dz * qz) * invDet;
            if (bv <= 1e-7 || bu + bv >= 1.0 - 1e-7) return false;

            double s = (e2x * qx + e2y * qy + e2z * qz) * invDet;
            double segLen = Math.Sqrt(dx * dx + dy * dy + dz * dz);
            double margin = segLen > 0 ? Math.Min(1e-4, eps / segLen) : 1e-4;
            if (!(s > margin && s < 1.0 - margin)) return false;

            return ExactSegmentPiercesTriangleStrict(m, u, v, ia, ib, ic);
        }

        static void DecomposeDouble(double x, out BigInteger mant, out int exp)
        {
            if (x == 0.0) { mant = BigInteger.Zero; exp = 0; return; }
            long bits = BitConverter.DoubleToInt64Bits(x);
            bool neg = bits < 0;
            int rawExp = (int)((bits >> 52) & 0x7FFL);
            long frac = bits & 0xFFFFFFFFFFFFFL;
            if (rawExp == 0)
            {
                mant = neg ? -new BigInteger(frac) : new BigInteger(frac);
                exp = -1074;
            }
            else
            {
                long full = (1L << 52) | frac;
                mant = neg ? -new BigInteger(full) : new BigInteger(full);
                exp = rawExp - 1075;
            }
        }

        static int ExactOrient3dSign(
            double ax, double ay, double az,
            double bx, double by, double bz,
            double cx, double cy, double cz,
            double dx, double dy, double dz)
        {
            double[] vals = { ax, ay, az, bx, by, bz, cx, cy, cz, dx, dy, dz };
            BigInteger[] m = new BigInteger[12];
            int[] e = new int[12];
            int minE = int.MaxValue;
            for (int i = 0; i < 12; ++i)
            {
                DecomposeDouble(vals[i], out m[i], out e[i]);
                if (!m[i].IsZero && e[i] < minE) minE = e[i];
            }
            if (minE == int.MaxValue) return 0;
            for (int i = 0; i < 12; ++i)
            {
                if (!m[i].IsZero && e[i] > minE)
                    m[i] <<= (e[i] - minE);
            }
            BigInteger adx = m[0] - m[9], ady = m[1] - m[10], adz = m[2] - m[11];
            BigInteger bdx = m[3] - m[9], bdy = m[4] - m[10], bdz = m[5] - m[11];
            BigInteger cdx = m[6] - m[9], cdy = m[7] - m[10], cdz = m[8] - m[11];

            BigInteger det =
                adx * (bdy * cdz - bdz * cdy) -
                ady * (bdx * cdz - bdz * cdx) +
                adz * (bdx * cdy - bdy * cdx);
            return det.Sign;
        }

        static bool ExactSegmentPiercesTriangleStrict(RawMesh m, int u, int v, int a, int b, int c)
        {
            double ux = m.Vx[u], uy = m.Vy[u], uz = m.Vz[u];
            double vx = m.Vx[v], vy = m.Vy[v], vz = m.Vz[v];
            double ax = m.Vx[a], ay = m.Vy[a], az = m.Vz[a];
            double bx = m.Vx[b], by = m.Vy[b], bz = m.Vz[b];
            double cx = m.Vx[c], cy = m.Vy[c], cz = m.Vz[c];

            int ou = ExactOrient3dSign(ax, ay, az, bx, by, bz, cx, cy, cz, ux, uy, uz);
            int ov = ExactOrient3dSign(ax, ay, az, bx, by, bz, cx, cy, cz, vx, vy, vz);
            if (ou == 0 || ov == 0 || ou == ov) return false;

            int s1 = ExactOrient3dSign(ux, uy, uz, vx, vy, vz, ax, ay, az, bx, by, bz);
            int s2 = ExactOrient3dSign(ux, uy, uz, vx, vy, vz, bx, by, bz, cx, cy, cz);
            int s3 = ExactOrient3dSign(ux, uy, uz, vx, vy, vz, cx, cy, cz, ax, ay, az);
            if (s1 == 0 || s2 == 0 || s3 == 0) return false;
            return (s1 > 0 && s2 > 0 && s3 > 0) || (s1 < 0 && s2 < 0 && s3 < 0);
        }
    }

    public sealed class TopologySummary
    {
        public bool AllFinite;
        public int DegenerateTris;
        public int BoundaryEdges;
        public int NonManifoldEdges;
        public int SelfIntersections;
        public int Bodies;
        public int Hollows;
        public bool OrientationConsistent;
        public double SignedVolume;
    }

    public enum JudgeVerdict
    {
        Right,
        Wrong,
        Unclear
    }

    public sealed class JudgeResult
    {
        public JudgeVerdict Verdict;
        public string Reasons;
        public TopologySummary RepTopo;
        public int RefBodies;
        public int RefHollows;
        public double RefVolume;
        public double RepVolume;
        public double RelVolError;
        public double RefToRepFarShare;
        public double UndamagedRefToRepFarShare;
        public double RepToRefFarShare;
        public double RepFarOutsideHoleShare;
        public double InOutIoU;
        public double NearSurfaceDisagree;
    }

    public static class IndependentJudge
    {
        public static TopologySummary AnalyzeTopology(RawMesh m, RawBvh bvh)
        {
            var s = new TopologySummary
            {
                AllFinite = m.AllFinite,
                DegenerateTris = m.DegenerateTris,
                SignedVolume = m.SignedVolume
            };
            if (!m.AllFinite || m.TriCount == 0)
                return s;

            var dirEdges = new Dictionary<long, int>(m.TriCount * 3);
            int nonManifold = 0;
            for (int t = 0; t < m.TriCount; ++t)
            {
                int a = m.Ta[t], b = m.Tb[t], c = m.Tc[t];
                AddDirEdge(dirEdges, a, b, ref nonManifold);
                AddDirEdge(dirEdges, b, c, ref nonManifold);
                AddDirEdge(dirEdges, c, a, ref nonManifold);
            }
            int boundary = 0;
            foreach (var kv in dirEdges)
            {
                int u = (int)(kv.Key >> 32);
                int v = (int)(uint)kv.Key;
                long rev = ((long)v << 32) | (uint)u;
                if (!dirEdges.ContainsKey(rev))
                    boundary++;
            }
            s.BoundaryEdges = boundary;
            s.NonManifoldEdges = nonManifold;
            s.SelfIntersections = bvh.CountSelfIntersections(1);

            int[] vertToComp = new int[m.VertexCount];
            for (int i = 0; i < vertToComp.Length; ++i) vertToComp[i] = -1;
            var adj = new List<int>[m.VertexCount];
            for (int t = 0; t < m.TriCount; ++t)
            {
                int a = m.Ta[t], b = m.Tb[t], c = m.Tc[t];
                AddAdj(adj, a, b); AddAdj(adj, b, c); AddAdj(adj, c, a);
            }
            int compCount = 0;
            var queue = new Queue<int>();
            for (int v = 0; v < m.VertexCount; ++v)
            {
                if (vertToComp[v] >= 0 || adj[v] == null) continue;
                vertToComp[v] = compCount;
                queue.Enqueue(v);
                while (queue.Count > 0)
                {
                    int cur = queue.Dequeue();
                    var nbrs = adj[cur];
                    for (int i = 0; i < nbrs.Count; ++i)
                    {
                        int nb = nbrs[i];
                        if (vertToComp[nb] < 0)
                        {
                            vertToComp[nb] = compCount;
                            queue.Enqueue(nb);
                        }
                    }
                }
                compCount++;
            }

            int[] triComp = new int[m.TriCount];
            double[] compVol = new double[compCount];
            double[] compVolC = new double[compCount];
            int[] maxXVert = new int[compCount];
            double[] maxXVal = new double[compCount];
            for (int c = 0; c < compCount; ++c) { maxXVert[c] = -1; maxXVal[c] = double.NegativeInfinity; }

            double cx = 0.5 * (m.MinX + m.MaxX), cy = 0.5 * (m.MinY + m.MaxY), cz = 0.5 * (m.MinZ + m.MaxZ);
            for (int t = 0; t < m.TriCount; ++t)
            {
                int a = m.Ta[t], b = m.Tb[t], cc = m.Tc[t];
                int comp = vertToComp[a];
                triComp[t] = comp;
                double ax = m.Vx[a] - cx, ay = m.Vy[a] - cy, az = m.Vz[a] - cz;
                double bx = m.Vx[b] - cx, by = m.Vy[b] - cy, bz = m.Vz[b] - cz;
                double cxp = m.Vx[cc] - cx, cyp = m.Vy[cc] - cy, czp = m.Vz[cc] - cz;
                double v6 = ax * (by * czp - bz * cyp) + ay * (bz * cxp - bx * czp) + az * (bx * cyp - by * cxp);
                RawMesh.NeumaierAdd(ref compVol[comp], ref compVolC[comp], v6);
                CheckMaxX(m, a, comp, maxXVert, maxXVal);
                CheckMaxX(m, b, comp, maxXVert, maxXVal);
                CheckMaxX(m, cc, comp, maxXVert, maxXVal);
            }

            int bodies = 0, hollows = 0;
            bool orientOk = true;
            for (int c = 0; c < compCount; ++c)
            {
                double vc = (compVol[c] + compVolC[c]) / 6.0;
                int depth = 0;
                if (compCount > 1 && maxXVert[c] >= 0)
                {
                    int mv = maxXVert[c];
                    depth = bvh.CountEnclosingComponents(m.Vx[mv], m.Vy[mv], m.Vz[mv], c, triComp, compCount);
                }
                if ((depth & 1) == 0)
                {
                    bodies++;
                    if (vc <= 0.0) orientOk = false;
                }
                else
                {
                    hollows++;
                    if (vc >= 0.0) orientOk = false;
                }
            }
            s.Bodies = bodies;
            s.Hollows = hollows;
            s.OrientationConsistent = orientOk && m.SignedVolume > 0.0;
            return s;
        }

        static void CheckMaxX(RawMesh m, int v, int comp, int[] maxXVert, double[] maxXVal)
        {
            if (m.Vx[v] > maxXVal[comp]) { maxXVal[comp] = m.Vx[v]; maxXVert[comp] = v; }
        }

        static void AddDirEdge(Dictionary<long, int> dict, int u, int v, ref int nonManifold)
        {
            long key = ((long)u << 32) | (uint)v;
            int cnt;
            if (dict.TryGetValue(key, out cnt)) { dict[key] = cnt + 1; nonManifold++; }
            else dict[key] = 1;
        }

        static void AddAdj(List<int>[] adj, int u, int v)
        {
            if (adj[u] == null) adj[u] = new List<int>(6);
            if (adj[v] == null) adj[v] = new List<int>(6);
            adj[u].Add(v);
            adj[v].Add(u);
        }

        struct SurfaceSample
        {
            public double X, Y, Z;
            public double Nx, Ny, Nz;
            public bool Damaged;
        }

        static List<SurfaceSample> SampleSurface(RawMesh m, int count, bool[] damagedTriMask, uint seed)
        {
            var samples = new List<SurfaceSample>(count);
            if (m.TriCount == 0 || m.TotalArea <= 0) return samples;

            double[] cdf = new double[m.TriCount];
            double acc = 0.0;
            for (int t = 0; t < m.TriCount; ++t)
            {
                int a = m.Ta[t], b = m.Tb[t], c = m.Tc[t];
                double e1x = m.Vx[b] - m.Vx[a], e1y = m.Vy[b] - m.Vy[a], e1z = m.Vz[b] - m.Vz[a];
                double e2x = m.Vx[c] - m.Vx[a], e2y = m.Vy[c] - m.Vy[a], e2z = m.Vz[c] - m.Vz[a];
                double nx = e1y * e2z - e1z * e2y;
                double ny = e1z * e2x - e1x * e2z;
                double nz = e1x * e2y - e1y * e2x;
                acc += 0.5 * Math.Sqrt(nx * nx + ny * ny + nz * nz);
                cdf[t] = acc;
            }
            if (acc <= 0) return samples;

            var rng = new Random((int)seed);
            for (int i = 0; i < count; ++i)
            {
                double u = ((i + rng.NextDouble()) / count) * acc;
                int idx = Array.BinarySearch(cdf, u);
                if (idx < 0) idx = ~idx;
                if (idx >= m.TriCount) idx = m.TriCount - 1;

                double r1 = Math.Sqrt(rng.NextDouble());
                double r2 = rng.NextDouble();
                double wa = 1.0 - r1;
                double wb = r1 * (1.0 - r2);
                double wc = r1 * r2;

                int a = m.Ta[idx], b = m.Tb[idx], c = m.Tc[idx];
                double e1x = m.Vx[b] - m.Vx[a], e1y = m.Vy[b] - m.Vy[a], e1z = m.Vz[b] - m.Vz[a];
                double e2x = m.Vx[c] - m.Vx[a], e2y = m.Vy[c] - m.Vy[a], e2z = m.Vz[c] - m.Vz[a];
                double nx = e1y * e2z - e1z * e2y;
                double ny = e1z * e2x - e1x * e2z;
                double nz = e1x * e2y - e1y * e2x;
                double nlen = Math.Sqrt(nx * nx + ny * ny + nz * nz);
                if (nlen > 0) { nx /= nlen; ny /= nlen; nz /= nlen; }

                samples.Add(new SurfaceSample
                {
                    X = wa * m.Vx[a] + wb * m.Vx[b] + wc * m.Vx[c],
                    Y = wa * m.Vy[a] + wb * m.Vy[b] + wc * m.Vy[c],
                    Z = wa * m.Vz[a] + wb * m.Vz[b] + wc * m.Vz[c],
                    Nx = nx, Ny = ny, Nz = nz,
                    Damaged = damagedTriMask != null && damagedTriMask[idx]
                });
            }
            return samples;
        }

        static double Halton(int index, int b)
        {
            double f = 1.0, r = 0.0;
            while (index > 0)
            {
                f /= b;
                r += f * (index % b);
                index /= b;
            }
            return r;
        }

        public static JudgeResult Judge(
            RawMesh refMesh,
            RawBvh refBvh,
            TopologySummary refTopo,
            RawMesh repMesh,
            RawMesh addedBody,
            RawBvh addedBvh,
            bool[] deletedTriMask,
            bool hasHoleDamage,
            double maxVertexJitter,
            uint seed,
            int damagedComponents = 0)
        {
            var res = new JudgeResult();
            var reasons = new List<string>();

            var repBvh = new RawBvh(repMesh);
            var repTopo = AnalyzeTopology(repMesh, repBvh);
            res.RepTopo = repTopo;
            res.RepVolume = repMesh.SignedVolume;

            bool isUnion = addedBody != null && addedBvh != null;
            double refMinX = isUnion ? Math.Min(refMesh.MinX, addedBody.MinX) : refMesh.MinX;
            double refMinY = isUnion ? Math.Min(refMesh.MinY, addedBody.MinY) : refMesh.MinY;
            double refMinZ = isUnion ? Math.Min(refMesh.MinZ, addedBody.MinZ) : refMesh.MinZ;
            double refMaxX = isUnion ? Math.Max(refMesh.MaxX, addedBody.MaxX) : refMesh.MaxX;
            double refMaxY = isUnion ? Math.Max(refMesh.MaxY, addedBody.MaxY) : refMesh.MaxY;
            double refMaxZ = isUnion ? Math.Max(refMesh.MaxZ, addedBody.MaxZ) : refMesh.MaxZ;
            double diag = Math.Sqrt(
                (refMaxX - refMinX) * (refMaxX - refMinX) +
                (refMaxY - refMinY) * (refMaxY - refMinY) +
                (refMaxZ - refMinZ) * (refMaxZ - refMinZ));

            double refVol = refMesh.SignedVolume;
            if (isUnion)
            {
                double ox0 = Math.Max(refMesh.MinX, addedBody.MinX);
                double oy0 = Math.Max(refMesh.MinY, addedBody.MinY);
                double oz0 = Math.Max(refMesh.MinZ, addedBody.MinZ);
                double ox1 = Math.Min(refMesh.MaxX, addedBody.MaxX);
                double oy1 = Math.Min(refMesh.MaxY, addedBody.MaxY);
                double oz1 = Math.Min(refMesh.MaxZ, addedBody.MaxZ);
                double overlapVol = 0.0;
                if (ox1 > ox0 && oy1 > oy0 && oz1 > oz0)
                {
                    int nOv = 16384;
                    int inBoth = 0;
                    for (int i = 1; i <= nOv; ++i)
                    {
                        double px = ox0 + Halton(i, 2) * (ox1 - ox0);
                        double py = oy0 + Halton(i, 3) * (oy1 - oy0);
                        double pz = oz0 + Halton(i, 5) * (oz1 - oz0);
                        if (addedBvh.IsInside(px, py, pz, 3) && refBvh.IsInside(px, py, pz, 3))
                            inBoth++;
                    }
                    overlapVol = ((double)inBoth / nOv) * (ox1 - ox0) * (oy1 - oy0) * (oz1 - oz0);
                }
                refVol = refMesh.SignedVolume + addedBody.SignedVolume - overlapVol;
            }
            res.RefVolume = refVol;
            res.RefBodies = refTopo.Bodies;
            res.RefHollows = refTopo.Hollows;

            if (!repTopo.AllFinite || repMesh.TriCount == 0) reasons.Add("empty_or_nonfinite");
            if (repTopo.DegenerateTris > 0) reasons.Add("degenerate_tris=" + repTopo.DegenerateTris);
            if (repTopo.BoundaryEdges > 0) reasons.Add("open_boundary_edges=" + repTopo.BoundaryEdges);
            if (repTopo.NonManifoldEdges > 0) reasons.Add("nonmanifold_edges=" + repTopo.NonManifoldEdges);
            if (repTopo.SelfIntersections > 0) reasons.Add("self_intersections");
            if (!repTopo.OrientationConsistent) reasons.Add("inverted_orientation");

            bool hardMeshValid = reasons.Count == 0;
            if (!hardMeshValid)
            {
                res.Verdict = JudgeVerdict.Wrong;
                res.Reasons = string.Join(";", reasons);
                return res;
            }

            double delMinX = double.PositiveInfinity, delMinY = double.PositiveInfinity, delMinZ = double.PositiveInfinity;
            double delMaxX = double.NegativeInfinity, delMaxY = double.NegativeInfinity, delMaxZ = double.NegativeInfinity;
            if (deletedTriMask != null)
            {
                for (int t = 0; t < refMesh.TriCount; ++t)
                {
                    if (!deletedTriMask[t]) continue;
                    int[] vs = { refMesh.Ta[t], refMesh.Tb[t], refMesh.Tc[t] };
                    for (int k = 0; k < 3; ++k)
                    {
                        double x = refMesh.Vx[vs[k]], y = refMesh.Vy[vs[k]], z = refMesh.Vz[vs[k]];
                        if (x < delMinX) delMinX = x; if (x > delMaxX) delMaxX = x;
                        if (y < delMinY) delMinY = y; if (y > delMaxY) delMaxY = y;
                        if (z < delMinZ) delMinZ = z; if (z > delMaxZ) delMaxZ = z;
                    }
                }
            }
            double holePad = 0.02 * diag;

            double surfTol = Math.Max(0.01 * diag, 1.5 * maxVertexJitter);
            double surfTolSq = surfTol * surfTol;

            var refSamples = SampleSurface(refMesh, 4096, deletedTriMask, seed ^ 0x1234567u);
            if (isUnion)
            {
                var filtered = new List<SurfaceSample>(refSamples.Count);
                for (int i = 0; i < refSamples.Count; ++i)
                {
                    var s = refSamples[i];
                    if (!addedBvh.IsInside(s.X, s.Y, s.Z, 3))
                        filtered.Add(s);
                }
                int addCount = Math.Max(512, (int)(4096.0 * addedBody.TotalArea / Math.Max(1e-12, refMesh.TotalArea)));
                if (addCount > 4096) addCount = 4096;
                var addSamples = SampleSurface(addedBody, addCount, null, seed ^ 0x7654321u);
                for (int i = 0; i < addSamples.Count; ++i)
                {
                    var s = addSamples[i];
                    if (!refBvh.IsInside(s.X, s.Y, s.Z, 3))
                        filtered.Add(s);
                }
                refSamples = filtered;
            }

            int refFarAll = 0, refUndamCount = 0, refUndamFar = 0;
            for (int i = 0; i < refSamples.Count; ++i)
            {
                var s = refSamples[i];
                double d2 = repBvh.NearestDistanceSq(s.X, s.Y, s.Z);
                bool far = d2 > surfTolSq;
                if (far) refFarAll++;
                if (!s.Damaged)
                {
                    refUndamCount++;
                    if (far) refUndamFar++;
                }
            }
            res.RefToRepFarShare = refSamples.Count > 0 ? (double)refFarAll / refSamples.Count : 0.0;
            res.UndamagedRefToRepFarShare = refUndamCount > 0 ? (double)refUndamFar / refUndamCount : 0.0;

            var repSamples = SampleSurface(repMesh, 4096, null, seed ^ 0x9E3779Bu);
            int repFar = 0, repFarOutsideHole = 0;
            for (int i = 0; i < repSamples.Count; ++i)
            {
                var s = repSamples[i];
                double d2 = refBvh.NearestDistanceSq(s.X, s.Y, s.Z);
                if (isUnion)
                {
                    double d2b = addedBvh.NearestDistanceSq(s.X, s.Y, s.Z);
                    if (d2b < d2) d2 = d2b;
                }
                if (d2 > surfTolSq)
                {
                    repFar++;
                    bool inHoleBox = hasHoleDamage && !double.IsInfinity(delMinX) &&
                        s.X >= delMinX - holePad && s.X <= delMaxX + holePad &&
                        s.Y >= delMinY - holePad && s.Y <= delMaxY + holePad &&
                        s.Z >= delMinZ - holePad && s.Z <= delMaxZ + holePad;
                    if (!inHoleBox) repFarOutsideHole++;
                }
            }
            res.RepToRefFarShare = repSamples.Count > 0 ? (double)repFar / repSamples.Count : 0.0;
            res.RepFarOutsideHoleShare = repSamples.Count > 0 ? (double)repFarOutsideHole / repSamples.Count : 0.0;

            res.RelVolError = refVol > 0 ? Math.Abs(repMesh.SignedVolume - refVol) / refVol : 1.0;

            double pad = 0.02 * diag;
            double bx0 = refMinX - pad, by0 = refMinY - pad, bz0 = refMinZ - pad;
            double bx1 = refMaxX + pad, by1 = refMaxY + pad, bz1 = refMaxZ + pad;
            int nVol = 4096;
            int inter = 0, uni = 0;
            for (int i = 1; i <= nVol; ++i)
            {
                double px = bx0 + Halton(i, 2) * (bx1 - bx0);
                double py = by0 + Halton(i, 3) * (by1 - by0);
                double pz = bz0 + Halton(i, 5) * (bz1 - bz0);
                bool inRef = refBvh.IsInside(px, py, pz, 3) || (isUnion && addedBvh.IsInside(px, py, pz, 3));
                bool inRep = repBvh.IsInside(px, py, pz, 3);
                if (inRef && inRep) inter++;
                if (inRef || inRep) uni++;
            }
            res.InOutIoU = uni > 0 ? (double)inter / uni : 1.0;

            int nearCount = Math.Min(2048, refSamples.Count);
            int nearDisagree = 0;
            var nrng = new Random((int)(seed ^ 0x55AA55AAu));
            for (int i = 0; i < nearCount; ++i)
            {
                var s = refSamples[(i * refSamples.Count) / nearCount];
                double sign = (i & 1) == 0 ? 1.0 : -1.0;
                double off = sign * (0.004 + 0.016 * nrng.NextDouble()) * diag;
                if (maxVertexJitter > 0) off = sign * Math.Max(Math.Abs(off), 1.5 * maxVertexJitter);
                double px = s.X + off * s.Nx, py = s.Y + off * s.Ny, pz = s.Z + off * s.Nz;
                bool inRef = refBvh.IsInside(px, py, pz, 3) || (isUnion && addedBvh.IsInside(px, py, pz, 3));
                bool inRep = repBvh.IsInside(px, py, pz, 3);
                if (inRef != inRep) nearDisagree++;
            }
            res.NearSurfaceDisagree = nearCount > 0 ? (double)nearDisagree / nearCount : 0.0;

            double jitterVolBound = maxVertexJitter > 0 ? maxVertexJitter * refMesh.TotalArea / Math.Max(1e-12, refVol) : 0.0;
            double volTol = maxVertexJitter > 0 ? Math.Max(0.01, Math.Min(0.05, 1.5 * jitterVolBound)) : 0.01;
            double iouTol = maxVertexJitter > 0 ? Math.Max(0.85, 0.98 - 1.5 * jitterVolBound) : 0.98;

            bool bodyMismatch = !isUnion && repTopo.Bodies != refTopo.Bodies;
            bool hollowMismatch = !isUnion && repTopo.Hollows != refTopo.Hollows;
            if (isUnion && repTopo.Bodies > refTopo.Bodies + 1) bodyMismatch = true;
            if (isUnion && repTopo.Bodies < 1) bodyMismatch = true;

            if (bodyMismatch) reasons.Add("bodies=" + repTopo.Bodies + "_vs_" + refTopo.Bodies);
            if (hollowMismatch) reasons.Add("hollows=" + repTopo.Hollows + "_vs_" + refTopo.Hollows);
            if (res.UndamagedRefToRepFarShare > 0.005) reasons.Add("undam_lost=" + res.UndamagedRefToRepFarShare.ToString("F4"));
            if (!hasHoleDamage && res.RefToRepFarShare > 0.005) reasons.Add("ref_far=" + res.RefToRepFarShare.ToString("F4"));
            if (res.RepToRefFarShare > 0.005) reasons.Add("rep_far=" + res.RepToRefFarShare.ToString("F4"));
            if (res.RelVolError > volTol) reasons.Add("vol_err=" + res.RelVolError.ToString("F4"));
            if (res.InOutIoU < iouTol) reasons.Add("iou=" + res.InOutIoU.ToString("F4"));

            if (reasons.Count == 0)
            {
                res.Verdict = JudgeVerdict.Right;
                res.Reasons = "ok";
                return res;
            }

            bool splitExplainsBodies = !bodyMismatch || (damagedComponents > refTopo.Bodies && repTopo.Bodies >= refTopo.Bodies && repTopo.Bodies <= damagedComponents);
            if (hasHoleDamage &&
                res.UndamagedRefToRepFarShare <= 0.005 &&
                res.RepFarOutsideHoleShare <= 0.005 &&
                res.InOutIoU >= 0.70 &&
                splitExplainsBodies &&
                !hollowMismatch)
            {
                bool holeAmbiguous = (res.RepToRefFarShare <= 0.005 || res.RepFarOutsideHoleShare <= 0.1 * res.RepToRefFarShare);
                if (holeAmbiguous)
                {
                    res.Verdict = JudgeVerdict.Unclear;
                    res.Reasons = "ambiguous_hole_closure:" + string.Join(";", reasons);
                    return res;
                }
            }

            res.Verdict = JudgeVerdict.Wrong;
            res.Reasons = string.Join(";", reasons);
            return res;
        }

        public static int CountConnectedComponents(RawMesh m)
        {
            if (m == null || m.TriCount == 0) return 0;
            int[] vertToComp = new int[m.VertexCount];
            for (int i = 0; i < vertToComp.Length; ++i) vertToComp[i] = -1;
            var adj = new List<int>[m.VertexCount];
            for (int t = 0; t < m.TriCount; ++t)
            {
                int a = m.Ta[t], b = m.Tb[t], c = m.Tc[t];
                AddAdj(adj, a, b); AddAdj(adj, b, c); AddAdj(adj, c, a);
            }
            int compCount = 0;
            var queue = new Queue<int>();
            for (int v = 0; v < m.VertexCount; ++v)
            {
                if (vertToComp[v] >= 0 || adj[v] == null) continue;
                vertToComp[v] = compCount;
                queue.Enqueue(v);
                while (queue.Count > 0)
                {
                    int cur = queue.Dequeue();
                    var nbrs = adj[cur];
                    for (int i = 0; i < nbrs.Count; ++i)
                    {
                        int nb = nbrs[i];
                        if (vertToComp[nb] < 0)
                        {
                            vertToComp[nb] = compCount;
                            queue.Enqueue(nb);
                        }
                    }
                }
                compCount++;
            }
            return compCount;
        }
    }
}
