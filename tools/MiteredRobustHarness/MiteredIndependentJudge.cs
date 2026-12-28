using System;
using System.Collections.Generic;
using System.Globalization;
using System.Numerics;
using g3;
using gs;

namespace MiteredRobustHarness
{
    /// <summary>
    /// Standalone independent verifier for MeshMiteredOffset.
    /// Operates purely on raw double[]/int[] arrays with zero calls to g3 spatial trees,
    /// winding approximations, exact predicates, booleans, or MeshRobustRepair.
    /// </summary>
    internal static class MiteredIndependentJudge
    {
        const double DoubleEps = 2.2204460492503131e-16; // 2^-52

        internal sealed class JudgeReport
        {
            public bool Passed => Reasons.Count == 0;
            public List<string> Reasons = new List<string>();
            public bool InputClosed;
            public int OpenRimEdges;
            public int ResultComponents;
            public double TotalSignedVolume;
            public double MinSurfDistOverD = double.PositiveInfinity;
            public double MaxSurfDistOverD;
            public int BelowBoundCount;
            public int AboveBoundCount;
            public int InsideViolations;
            public int OutsideViolations;
            public int CrossingPairs;
            public int CoplanarOverlapPairs;
            public int DegenerateTris;
            public int SurfaceSamples;
            public int VolumeSamples;
            public int RimExempted;
            public double MaxInteriorDepthOverD;
            public double WorstDistX, WorstDistY, WorstDistZ;
            public bool HasWorstDist;
            public bool IsEmptyResult;
            public int ZoneViolations;
            public double MaxZoneFailDistOverD;
            public bool IsSpike;
            public string WorstZoneFeature = "";

            public void AddReason(string tag, string detail)
            {
                if (Reasons.Count < 16)
                    Reasons.Add(string.IsNullOrEmpty(detail) ? tag : $"{tag}: {detail}");
            }

            public string Summary => Passed ? "ok" : string.Join("; ", Reasons);
        }

        internal struct Vec3
        {
            public double X, Y, Z;
            public Vec3(double x, double y, double z) { X = x; Y = y; Z = z; }
            public static Vec3 operator +(Vec3 a, Vec3 b) => new Vec3(a.X + b.X, a.Y + b.Y, a.Z + b.Z);
            public static Vec3 operator -(Vec3 a, Vec3 b) => new Vec3(a.X - b.X, a.Y - b.Y, a.Z - b.Z);
            public static Vec3 operator *(double s, Vec3 a) => new Vec3(s * a.X, s * a.Y, s * a.Z);
            public static double Dot(Vec3 a, Vec3 b) => a.X * b.X + a.Y * b.Y + a.Z * b.Z;
            public static Vec3 Cross(Vec3 a, Vec3 b) => new Vec3(a.Y * b.Z - a.Z * b.Y, a.Z * b.X - a.X * b.Z, a.X * b.Y - a.Y * b.X);
            public double LenSq => X * X + Y * Y + Z * Z;
            public double Len => Math.Sqrt(LenSq);
            public bool IsFinite => double.IsFinite(X) && double.IsFinite(Y) && double.IsFinite(Z);
        }

        internal struct Box3
        {
            public double MinX, MinY, MinZ, MaxX, MaxY, MaxZ;
            public static Box3 Empty => new Box3 {
                MinX = double.PositiveInfinity, MinY = double.PositiveInfinity, MinZ = double.PositiveInfinity,
                MaxX = double.NegativeInfinity, MaxY = double.NegativeInfinity, MaxZ = double.NegativeInfinity
            };
            public void Expand(double x, double y, double z)
            {
                if (x < MinX) MinX = x; if (x > MaxX) MaxX = x;
                if (y < MinY) MinY = y; if (y > MaxY) MaxY = y;
                if (z < MinZ) MinZ = z; if (z > MaxZ) MaxZ = z;
            }
            public void Expand(Box3 o)
            {
                if (o.MinX < MinX) MinX = o.MinX; if (o.MaxX > MaxX) MaxX = o.MaxX;
                if (o.MinY < MinY) MinY = o.MinY; if (o.MaxY > MaxY) MaxY = o.MaxY;
                if (o.MinZ < MinZ) MinZ = o.MinZ; if (o.MaxZ > MaxZ) MaxZ = o.MaxZ;
            }
            public bool Overlaps(Box3 o) =>
                MinX <= o.MaxX && MaxX >= o.MinX &&
                MinY <= o.MaxY && MaxY >= o.MinY &&
                MinZ <= o.MaxZ && MaxZ >= o.MinZ;
            public double DistSq(double x, double y, double z)
            {
                double dx = x < MinX ? MinX - x : (x > MaxX ? x - MaxX : 0.0);
                double dy = y < MinY ? MinY - y : (y > MaxY ? y - MaxY : 0.0);
                double dz = z < MinZ ? MinZ - z : (z > MaxZ ? z - MaxZ : 0.0);
                return dx * dx + dy * dy + dz * dz;
            }
            public double Diag
            {
                get {
                    double dx = MaxX - MinX, dy = MaxY - MinY, dz = MaxZ - MinZ;
                    return Math.Sqrt(dx * dx + dy * dy + dz * dz);
                }
            }
            public double MaxAbs => Math.Max(
                Math.Max(Math.Abs(MinX), Math.Abs(MaxX)),
                Math.Max(Math.Max(Math.Abs(MinY), Math.Abs(MaxY)), Math.Max(Math.Abs(MinZ), Math.Abs(MaxZ))));
            public Vec3 Center => new Vec3(0.5 * (MinX + MaxX), 0.5 * (MinY + MaxY), 0.5 * (MinZ + MaxZ));
            public Box3 Expanded(double pad) => new Box3 {
                MinX = MinX - pad, MinY = MinY - pad, MinZ = MinZ - pad,
                MaxX = MaxX + pad, MaxY = MaxY + pad, MaxZ = MaxZ + pad
            };
        }

        internal sealed class RawMesh
        {
            public readonly double[] Vx, Vy, Vz;
            public readonly int[] T0, T1, T2;
            public readonly bool[] VertUsed;
            public readonly Box3 Bounds;
            public readonly bool AllFinite;
            public readonly int TriCount;
            public readonly int VertCount;

            public RawMesh(double[] vx, double[] vy, double[] vz, int[] t0, int[] t1, int[] t2)
            {
                Vx = vx; Vy = vy; Vz = vz;
                T0 = t0; T1 = t1; T2 = t2;
                VertCount = vx.Length;
                TriCount = t0.Length;
                VertUsed = new bool[VertCount];
                var b = Box3.Empty;
                bool finite = true;
                for (int i = 0; i < TriCount; i++) {
                    int a = t0[i], c = t1[i], d = t2[i];
                    VertUsed[a] = VertUsed[c] = VertUsed[d] = true;
                    double ax = vx[a], ay = vy[a], az = vz[a];
                    double bx = vx[c], by = vy[c], bz = vz[c];
                    double cx = vx[d], cy = vy[d], cz = vz[d];
                    if (!double.IsFinite(ax) || !double.IsFinite(ay) || !double.IsFinite(az) ||
                        !double.IsFinite(bx) || !double.IsFinite(by) || !double.IsFinite(bz) ||
                        !double.IsFinite(cx) || !double.IsFinite(cy) || !double.IsFinite(cz))
                        finite = false;
                    else {
                        b.Expand(ax, ay, az);
                        b.Expand(bx, by, bz);
                        b.Expand(cx, cy, cz);
                    }
                }
                Bounds = b;
                AllFinite = finite;
            }

            public static RawMesh FromDMesh3(DMesh3 m)
            {
                var map = new Dictionary<int, int>(m.VertexCount);
                var vx = new List<double>(m.VertexCount);
                var vy = new List<double>(m.VertexCount);
                var vz = new List<double>(m.VertexCount);
                var t0 = new List<int>(m.TriangleCount);
                var t1 = new List<int>(m.TriangleCount);
                var t2 = new List<int>(m.TriangleCount);
                int MapV(int vid)
                {
                    if (!map.TryGetValue(vid, out int idx)) {
                        Vector3d p = m.GetVertex(vid);
                        idx = vx.Count;
                        vx.Add(p.x); vy.Add(p.y); vz.Add(p.z);
                        map[vid] = idx;
                    }
                    return idx;
                }
                foreach (int tid in m.TriangleIndices()) {
                    Index3i tri = m.GetTriangle(tid);
                    t0.Add(MapV(tri.a));
                    t1.Add(MapV(tri.b));
                    t2.Add(MapV(tri.c));
                }
                return new RawMesh(vx.ToArray(), vy.ToArray(), vz.ToArray(), t0.ToArray(), t1.ToArray(), t2.ToArray());
            }

            public Vec3 GetV(int idx) => new Vec3(Vx[idx], Vy[idx], Vz[idx]);

            public RawMesh Subset(List<int> triIndices)
            {
                int n = triIndices.Count;
                var nt0 = new int[n];
                var nt1 = new int[n];
                var nt2 = new int[n];
                for (int i = 0; i < n; i++) {
                    int t = triIndices[i];
                    nt0[i] = T0[t]; nt1[i] = T1[t]; nt2[i] = T2[t];
                }
                return new RawMesh(Vx, Vy, Vz, nt0, nt1, nt2);
            }
        }

        internal sealed class RawBvh
        {
            struct Node
            {
                public Box3 Box;
                public int Left, Right; // if Count > 0, Left = start in Order, Count = tri count
                public int Count;
            }

            public readonly RawMesh Mesh;
            readonly Node[] nodes;
            readonly int[] order;
            readonly Box3[] triBoxes;
            int nodeCount;

            static readonly Vec3[] RayDirs = {
                Normalize(new Vec3(0.731892341, 0.517482913, 0.443412871)),
                Normalize(new Vec3(-0.421738912, 0.789123456, 0.446342109)),
                Normalize(new Vec3(0.314159265, -0.618033988, 0.720624113)),
            };

            static Vec3 Normalize(Vec3 v)
            {
                double l = v.Len;
                return new Vec3(v.X / l, v.Y / l, v.Z / l);
            }

            public RawBvh(RawMesh mesh)
            {
                Mesh = mesh;
                int n = mesh.TriCount;
                order = new int[n];
                triBoxes = new Box3[n];
                for (int i = 0; i < n; i++) {
                    order[i] = i;
                    int a = mesh.T0[i], b = mesh.T1[i], c = mesh.T2[i];
                    var bx = Box3.Empty;
                    bx.Expand(mesh.Vx[a], mesh.Vy[a], mesh.Vz[a]);
                    bx.Expand(mesh.Vx[b], mesh.Vy[b], mesh.Vz[b]);
                    bx.Expand(mesh.Vx[c], mesh.Vy[c], mesh.Vz[c]);
                    triBoxes[i] = bx;
                }
                nodes = new Node[Math.Max(1, 2 * n)];
                if (n > 0) Build(0, n);
            }

            int Build(int start, int count)
            {
                int id = nodeCount++;
                var bx = Box3.Empty;
                for (int i = start; i < start + count; i++)
                    bx.Expand(triBoxes[order[i]]);
                if (count <= 4) {
                    nodes[id] = new Node { Box = bx, Left = start, Right = -1, Count = count };
                    return id;
                }
                double dx = bx.MaxX - bx.MinX, dy = bx.MaxY - bx.MinY, dz = bx.MaxZ - bx.MinZ;
                int axis = dx >= dy && dx >= dz ? 0 : (dy >= dz ? 1 : 2);
                int mid = start + count / 2;
                Array.Sort(order, start, count, Comparer<int>.Create((i, j) => {
                    Box3 bi = triBoxes[i], bj = triBoxes[j];
                    double ci = axis == 0 ? bi.MinX + bi.MaxX : (axis == 1 ? bi.MinY + bi.MaxY : bi.MinZ + bi.MaxZ);
                    double cj = axis == 0 ? bj.MinX + bj.MaxX : (axis == 1 ? bj.MinY + bj.MaxY : bj.MinZ + bj.MaxZ);
                    return ci.CompareTo(cj);
                }));
                int left = Build(start, mid - start);
                int right = Build(mid, start + count - mid);
                nodes[id] = new Node { Box = bx, Left = left, Right = right, Count = 0 };
                return id;
            }

            public double MinDistSq(double px, double py, double pz)
            {
                if (nodeCount == 0) return double.PositiveInfinity;
                double best = double.PositiveInfinity;
                int[] stack = new int[128];
                int sp = 0;
                stack[sp++] = 0;
                while (sp > 0) {
                    int id = stack[--sp];
                    ref Node nd = ref nodes[id];
                    if (nd.Box.DistSq(px, py, pz) >= best) continue;
                    if (nd.Count > 0) {
                        for (int i = nd.Left; i < nd.Left + nd.Count; i++) {
                            int t = order[i];
                            double d2 = DistPointToTriangleSq(px, py, pz, t);
                            if (d2 < best) best = d2;
                        }
                    } else {
                        int l = nd.Left, r = nd.Right;
                        double dl = nodes[l].Box.DistSq(px, py, pz);
                        double dr = nodes[r].Box.DistSq(px, py, pz);
                        if (dl < dr) {
                            if (dr < best) stack[sp++] = r;
                            if (dl < best) stack[sp++] = l;
                        } else {
                            if (dl < best) stack[sp++] = l;
                            if (dr < best) stack[sp++] = r;
                        }
                    }
                }
                return best;
            }

            public double MinDist(Vec3 p) => Math.Sqrt(Math.Max(0.0, MinDistSq(p.X, p.Y, p.Z)));

            // Ericson, Real-Time Collision Detection §5.1.5
            double DistPointToTriangleSq(double px, double py, double pz, int t)
            {
                int ia = Mesh.T0[t], ib = Mesh.T1[t], ic = Mesh.T2[t];
                double ax = Mesh.Vx[ia], ay = Mesh.Vy[ia], az = Mesh.Vz[ia];
                double bx = Mesh.Vx[ib], by = Mesh.Vy[ib], bz = Mesh.Vz[ib];
                double cx = Mesh.Vx[ic], cy = Mesh.Vy[ic], cz = Mesh.Vz[ic];

                double abx = bx - ax, aby = by - ay, abz = bz - az;
                double acx = cx - ax, acy = cy - ay, acz = cz - az;
                double apx = px - ax, apy = py - ay, apz = pz - az;
                double d1 = abx * apx + aby * apy + abz * apz;
                double d2 = acx * apx + acy * apy + acz * apz;
                if (d1 <= 0.0 && d2 <= 0.0) return apx * apx + apy * apy + apz * apz;

                double bpx = px - bx, bpy = py - by, bpz = pz - bz;
                double d3 = abx * bpx + aby * bpy + abz * bpz;
                double d4 = acx * bpx + acy * bpy + acz * bpz;
                if (d3 >= 0.0 && d4 <= d3) return bpx * bpx + bpy * bpy + bpz * bpz;

                double vc = d1 * d4 - d3 * d2;
                if (vc <= 0.0 && d1 >= 0.0 && d3 <= 0.0) {
                    double v = d1 / (d1 - d3);
                    double qx = ax + v * abx - px, qy = ay + v * aby - py, qz = az + v * abz - pz;
                    return qx * qx + qy * qy + qz * qz;
                }

                double cpx = px - cx, cpy = py - cy, cpz = pz - cz;
                double d5 = abx * cpx + aby * cpy + abz * cpz;
                double d6 = acx * cpx + acy * cpy + acz * cpz;
                if (d6 >= 0.0 && d5 <= d6) return cpx * cpx + cpy * cpy + cpz * cpz;

                double vb = d5 * d2 - d1 * d6;
                if (vb <= 0.0 && d2 >= 0.0 && d6 <= 0.0) {
                    double w = d2 / (d2 - d6);
                    double qx = ax + w * acx - px, qy = ay + w * acy - py, qz = az + w * acz - pz;
                    return qx * qx + qy * qy + qz * qz;
                }

                double va = d3 * d6 - d5 * d4;
                if (va <= 0.0 && (d4 - d3) >= 0.0 && (d5 - d6) >= 0.0) {
                    double w = (d4 - d3) / ((d4 - d3) + (d5 - d6));
                    double qx = bx + w * (cx - bx) - px, qy = by + w * (cy - by) - py, qz = bz + w * (cz - bz) - pz;
                    return qx * qx + qy * qy + qz * qz;
                }

                double denom = 1.0 / (va + vb + vc);
                double vv = vb * denom;
                double ww = vc * denom;
                double rx = ax + abx * vv + acx * ww - px;
                double ry = ay + aby * vv + acy * ww - py;
                double rz = az + abz * vv + acz * ww - pz;
                return rx * rx + ry * ry + rz * rz;
            }

            public bool IsInside(Vec3 p)
            {
                if (nodeCount == 0) return false;
                if (p.X < Mesh.Bounds.MinX || p.X > Mesh.Bounds.MaxX ||
                    p.Y < Mesh.Bounds.MinY || p.Y > Mesh.Bounds.MaxY ||
                    p.Z < Mesh.Bounds.MinZ || p.Z > Mesh.Bounds.MaxZ)
                    return false;

                int votesIn = 0;
                bool uncertain = false;
                for (int r = 0; r < RayDirs.Length; r++) {
                    int parity = RayParity(p, RayDirs[r], out bool graze);
                    if (graze) { uncertain = true; break; }
                    if ((parity & 1) != 0) votesIn++;
                }
                if (!uncertain && (votesIn == 0 || votesIn == RayDirs.Length))
                    return votesIn == RayDirs.Length;
                return SolidAngleWinding(p) > 0.5;
            }

            int RayParity(Vec3 o, Vec3 d, out bool graze)
            {
                graze = false;
                double invX = 1.0 / d.X, invY = 1.0 / d.Y, invZ = 1.0 / d.Z;
                int hits = 0;
                int[] stack = new int[128];
                int sp = 0;
                stack[sp++] = 0;
                while (sp > 0) {
                    int id = stack[--sp];
                    ref Node nd = ref nodes[id];
                    if (!RayHitsBox(o, invX, invY, invZ, nd.Box)) continue;
                    if (nd.Count > 0) {
                        for (int i = nd.Left; i < nd.Left + nd.Count; i++) {
                            int t = order[i];
                            int ia = Mesh.T0[t], ib = Mesh.T1[t], ic = Mesh.T2[t];
                            double ax = Mesh.Vx[ia], ay = Mesh.Vy[ia], az = Mesh.Vz[ia];
                            double e1x = Mesh.Vx[ib] - ax, e1y = Mesh.Vy[ib] - ay, e1z = Mesh.Vz[ib] - az;
                            double e2x = Mesh.Vx[ic] - ax, e2y = Mesh.Vy[ic] - ay, e2z = Mesh.Vz[ic] - az;
                            double hx = d.Y * e2z - d.Z * e2y;
                            double hy = d.Z * e2x - d.X * e2z;
                            double hz = d.X * e2y - d.Y * e2x;
                            double det = e1x * hx + e1y * hy + e1z * hz;
                            double scale = (Math.Abs(e1x) + Math.Abs(e1y) + Math.Abs(e1z)) * (Math.Abs(e2x) + Math.Abs(e2y) + Math.Abs(e2z));
                            if (Math.Abs(det) <= 1e-12 * Math.Max(1e-300, scale)) {
                                // Parallel ray: only mark graze if origin lies near the triangle plane
                                double sx0 = o.X - ax, sy0 = o.Y - ay, sz0 = o.Z - az;
                                double nx = e1y * e2z - e1z * e2y, ny = e1z * e2x - e1x * e2z, nz = e1x * e2y - e1y * e2x;
                                double nlen = Math.Sqrt(nx * nx + ny * ny + nz * nz);
                                if (nlen > 0 && Math.Abs(sx0 * nx + sy0 * ny + sz0 * nz) <= 1e-9 * nlen * (1 + Math.Abs(sx0) + Math.Abs(sy0) + Math.Abs(sz0))) {
                                    graze = true;
                                    return 0;
                                }
                                continue;
                            }
                            double invDet = 1.0 / det;
                            double sx = o.X - ax, sy = o.Y - ay, sz = o.Z - az;
                            double u = invDet * (sx * hx + sy * hy + sz * hz);
                            if (u < -1e-7 || u > 1.0 + 1e-7) continue;
                            double qx = sy * e1z - sz * e1y;
                            double qy = sz * e1x - sx * e1z;
                            double qz = sx * e1y - sy * e1x;
                            double v = invDet * (d.X * qx + d.Y * qy + d.Z * qz);
                            if (v < -1e-7 || u + v > 1.0 + 1e-7) continue;
                            double tt = invDet * (e2x * qx + e2y * qy + e2z * qz);
                            if (tt < -1e-9) continue;
                            if (tt < 1e-9 || u < 1e-7 || v < 1e-7 || u + v > 1.0 - 1e-7) {
                                graze = true;
                                return 0;
                            }
                            hits++;
                        }
                    } else {
                        stack[sp++] = nd.Left;
                        stack[sp++] = nd.Right;
                    }
                }
                return hits;
            }

            static bool RayHitsBox(Vec3 o, double invX, double invY, double invZ, Box3 b)
            {
                double t1 = (b.MinX - o.X) * invX, t2 = (b.MaxX - o.X) * invX;
                double tmin = Math.Min(t1, t2), tmax = Math.Max(t1, t2);
                double t3 = (b.MinY - o.Y) * invY, t4 = (b.MaxY - o.Y) * invY;
                tmin = Math.Max(tmin, Math.Min(t3, t4));
                tmax = Math.Min(tmax, Math.Max(t3, t4));
                double t5 = (b.MinZ - o.Z) * invZ, t6 = (b.MaxZ - o.Z) * invZ;
                tmin = Math.Max(tmin, Math.Min(t5, t6));
                tmax = Math.Min(tmax, Math.Max(t5, t6));
                return tmax >= Math.Max(0.0, tmin);
            }

            // Exact analytical van Oosterom–Strackee solid angle winding number (zero multipole approximation).
            public double SolidAngleWinding(Vec3 p)
            {
                double sum = 0.0;
                for (int i = 0; i < Mesh.TriCount; i++) {
                    int ia = Mesh.T0[i], ib = Mesh.T1[i], ic = Mesh.T2[i];
                    double ax = Mesh.Vx[ia] - p.X, ay = Mesh.Vy[ia] - p.Y, az = Mesh.Vz[ia] - p.Z;
                    double bx = Mesh.Vx[ib] - p.X, by = Mesh.Vy[ib] - p.Y, bz = Mesh.Vz[ib] - p.Z;
                    double cx = Mesh.Vx[ic] - p.X, cy = Mesh.Vy[ic] - p.Y, cz = Mesh.Vz[ic] - p.Z;
                    double la = Math.Sqrt(ax * ax + ay * ay + az * az);
                    double lb = Math.Sqrt(bx * bx + by * by + bz * bz);
                    double lc = Math.Sqrt(cx * cx + cy * cy + cz * cz);
                    if (la == 0 || lb == 0 || lc == 0) continue;
                    double det = ax * (by * cz - bz * cy) - ay * (bx * cz - bz * cx) + az * (bx * cy - by * cx);
                    double denom = la * lb * lc + (ax * bx + ay * by + az * bz) * lc + (bx * cx + by * cy + bz * cz) * la + (cx * ax + cy * ay + cz * az) * lb;
                    sum += 2.0 * Math.Atan2(det, denom);
                }
                return sum / (4.0 * Math.PI);
            }

            public void QuerySelfOverlaps(Action<int, int> onPair, Func<bool> stop)
            {
                if (nodeCount == 0) return;
                // Iterative pair traversal
                var stack = new Stack<(int a, int b)>(256);
                stack.Push((0, 0));
                while (stack.Count > 0 && !stop()) {
                    var (a, b) = stack.Pop();
                    ref Node na = ref nodes[a];
                    ref Node nb = ref nodes[b];
                    if (a != b && !na.Box.Overlaps(nb.Box)) continue;
                    if (na.Count > 0 && nb.Count > 0) {
                        if (a == b) {
                            for (int i = na.Left; i < na.Left + na.Count; i++) {
                                int ti = order[i];
                                Box3 bi = triBoxes[ti];
                                for (int j = i + 1; j < na.Left + na.Count; j++) {
                                    int tj = order[j];
                                    if (bi.Overlaps(triBoxes[tj])) {
                                        if (ti < tj) onPair(ti, tj); else onPair(tj, ti);
                                        if (stop()) return;
                                    }
                                }
                            }
                        } else {
                            for (int i = na.Left; i < na.Left + na.Count; i++) {
                                int ti = order[i];
                                Box3 bi = triBoxes[ti];
                                for (int j = nb.Left; j < nb.Left + nb.Count; j++) {
                                    int tj = order[j];
                                    if (bi.Overlaps(triBoxes[tj])) {
                                        if (ti < tj) onPair(ti, tj); else onPair(tj, ti);
                                        if (stop()) return;
                                    }
                                }
                            }
                        }
                    } else if (a == b) {
                        int l = na.Left, r = na.Right;
                        stack.Push((l, l));
                        stack.Push((r, r));
                        stack.Push((l, r));
                    } else if (na.Count > 0) {
                        stack.Push((a, nb.Left));
                        stack.Push((a, nb.Right));
                    } else if (nb.Count > 0) {
                        stack.Push((na.Left, b));
                        stack.Push((na.Right, b));
                    } else {
                        stack.Push((na.Left, nb.Left));
                        stack.Push((na.Left, nb.Right));
                        stack.Push((na.Right, nb.Left));
                        stack.Push((na.Right, nb.Right));
                    }
                }
            }
        }

        internal sealed class SegmentBvh
        {
            struct Seg { public Vec3 A, B; public Box3 Box; }
            struct Node { public Box3 Box; public int Left, Right, Count; }
            readonly Seg[] segs;
            readonly int[] order;
            readonly Node[] nodes;
            int nodeCount;

            public SegmentBvh(List<(Vec3 a, Vec3 b)> list)
            {
                int n = list.Count;
                segs = new Seg[n];
                order = new int[n];
                for (int i = 0; i < n; i++) {
                    var (a, b) = list[i];
                    var bx = Box3.Empty;
                    bx.Expand(a.X, a.Y, a.Z);
                    bx.Expand(b.X, b.Y, b.Z);
                    segs[i] = new Seg { A = a, B = b, Box = bx };
                    order[i] = i;
                }
                nodes = new Node[Math.Max(1, 2 * n)];
                if (n > 0) Build(0, n);
            }

            int Build(int start, int count)
            {
                int id = nodeCount++;
                var bx = Box3.Empty;
                for (int i = start; i < start + count; i++) bx.Expand(segs[order[i]].Box);
                if (count <= 4) {
                    nodes[id] = new Node { Box = bx, Left = start, Right = -1, Count = count };
                    return id;
                }
                double dx = bx.MaxX - bx.MinX, dy = bx.MaxY - bx.MinY, dz = bx.MaxZ - bx.MinZ;
                int axis = dx >= dy && dx >= dz ? 0 : (dy >= dz ? 1 : 2);
                int mid = start + count / 2;
                Array.Sort(order, start, count, Comparer<int>.Create((i, j) => {
                    Box3 bi = segs[i].Box, bj = segs[j].Box;
                    double ci = axis == 0 ? bi.MinX + bi.MaxX : (axis == 1 ? bi.MinY + bi.MaxY : bi.MinZ + bi.MaxZ);
                    double cj = axis == 0 ? bj.MinX + bj.MaxX : (axis == 1 ? bj.MinY + bj.MaxY : bj.MinZ + bj.MaxZ);
                    return ci.CompareTo(cj);
                }));
                int l = Build(start, mid - start);
                int r = Build(mid, start + count - mid);
                nodes[id] = new Node { Box = bx, Left = l, Right = r, Count = 0 };
                return id;
            }

            public double MinDist(Vec3 p)
            {
                if (nodeCount == 0) return double.PositiveInfinity;
                double best = double.PositiveInfinity;
                int[] stack = new int[128];
                int sp = 0;
                stack[sp++] = 0;
                while (sp > 0) {
                    ref Node nd = ref nodes[stack[--sp]];
                    if (nd.Box.DistSq(p.X, p.Y, p.Z) >= best) continue;
                    if (nd.Count > 0) {
                        for (int i = nd.Left; i < nd.Left + nd.Count; i++) {
                            ref Seg s = ref segs[order[i]];
                            double abx = s.B.X - s.A.X, aby = s.B.Y - s.A.Y, abz = s.B.Z - s.A.Z;
                            double len2 = abx * abx + aby * aby + abz * abz;
                            double t = len2 > 0 ? Math.Clamp(((p.X - s.A.X) * abx + (p.Y - s.A.Y) * aby + (p.Z - s.A.Z) * abz) / len2, 0.0, 1.0) : 0.0;
                            double dx = p.X - (s.A.X + t * abx), dy = p.Y - (s.A.Y + t * aby), dz = p.Z - (s.A.Z + t * abz);
                            double d2 = dx * dx + dy * dy + dz * dz;
                            if (d2 < best) best = d2;
                        }
                    } else {
                        int l = nd.Left, r = nd.Right;
                        double dl = nodes[l].Box.DistSq(p.X, p.Y, p.Z);
                        double dr = nodes[r].Box.DistSq(p.X, p.Y, p.Z);
                        if (dl < dr) {
                            if (dr < best) stack[sp++] = r;
                            if (dl < best) stack[sp++] = l;
                        } else {
                            if (dl < best) stack[sp++] = l;
                            if (dr < best) stack[sp++] = r;
                        }
                    }
                }
                return Math.Sqrt(Math.Max(0.0, best));
            }
        }

        // Exact IEEE-754 double to BigInteger mantissa * 2^exp.
        readonly struct ExactFloat
        {
            public readonly BigInteger M;
            public readonly int E;
            public ExactFloat(BigInteger m, int e) { M = m; E = e; }
            public static ExactFloat FromDouble(double x)
            {
                if (x == 0.0) return new ExactFloat(BigInteger.Zero, 0);
                long bits = BitConverter.DoubleToInt64Bits(x);
                bool neg = bits < 0;
                int expBits = (int)((bits >> 52) & 0x7FF);
                long frac = bits & ((1L << 52) - 1);
                BigInteger m;
                int e;
                if (expBits == 0) {
                    m = frac;
                    e = -1074;
                } else {
                    m = frac | (1L << 52);
                    e = expBits - 1075;
                }
                if (neg) m = -m;
                return new ExactFloat(m, e);
            }
        }

        struct ExactPt
        {
            public BigInteger X, Y, Z;
            public ExactPt(BigInteger x, BigInteger y, BigInteger z) { X = x; Y = y; Z = z; }
        }

        static ExactPt[] ToExactScaled(params Vec3[] pts)
        {
            var fx = new ExactFloat[pts.Length];
            var fy = new ExactFloat[pts.Length];
            var fz = new ExactFloat[pts.Length];
            int minE = int.MaxValue;
            for (int i = 0; i < pts.Length; i++) {
                fx[i] = ExactFloat.FromDouble(pts[i].X);
                fy[i] = ExactFloat.FromDouble(pts[i].Y);
                fz[i] = ExactFloat.FromDouble(pts[i].Z);
                if (!fx[i].M.IsZero && fx[i].E < minE) minE = fx[i].E;
                if (!fy[i].M.IsZero && fy[i].E < minE) minE = fy[i].E;
                if (!fz[i].M.IsZero && fz[i].E < minE) minE = fz[i].E;
            }
            if (minE == int.MaxValue) minE = 0;
            var res = new ExactPt[pts.Length];
            for (int i = 0; i < pts.Length; i++) {
                BigInteger x = fx[i].M.IsZero ? BigInteger.Zero : (fx[i].M << (fx[i].E - minE));
                BigInteger y = fy[i].M.IsZero ? BigInteger.Zero : (fy[i].M << (fy[i].E - minE));
                BigInteger z = fz[i].M.IsZero ? BigInteger.Zero : (fz[i].M << (fz[i].E - minE));
                res[i] = new ExactPt(x, y, z);
            }
            return res;
        }

        static int Orient3dSign(Vec3 a, Vec3 b, Vec3 c, Vec3 d)
        {
            // Fast conservative floating-point filter
            double adx = a.X - d.X, ady = a.Y - d.Y, adz = a.Z - d.Z;
            double bdx = b.X - d.X, bdy = b.Y - d.Y, bdz = b.Z - d.Z;
            double cdx = c.X - d.X, cdy = c.Y - d.Y, cdz = c.Z - d.Z;
            double bdxcdy = bdx * cdy, cdxbdy = cdx * bdy;
            double cdxady = cdx * ady, adxcdy = adx * cdy;
            double adxbdy = adx * bdy, bdxady = bdx * ady;
            double det = adz * (bdxcdy - cdxbdy) + bdz * (cdxady - adxcdy) + cdz * (adxbdy - bdxady);
            double permanent =
                (Math.Abs(bdxcdy) + Math.Abs(cdxbdy)) * Math.Abs(adz) +
                (Math.Abs(cdxady) + Math.Abs(adxcdy)) * Math.Abs(bdz) +
                (Math.Abs(adxbdy) + Math.Abs(bdxady)) * Math.Abs(cdz);
            double errBound = 1.0e-12 * permanent;
            if (double.IsFinite(det) && double.IsFinite(errBound) && errBound > 0 && Math.Abs(det) > errBound)
                return det > 0 ? 1 : -1;

            ExactPt[] ep = ToExactScaled(a, b, c, d);
            BigInteger eax = ep[0].X - ep[3].X, eay = ep[0].Y - ep[3].Y, eaz = ep[0].Z - ep[3].Z;
            BigInteger ebx = ep[1].X - ep[3].X, eby = ep[1].Y - ep[3].Y, ebz = ep[1].Z - ep[3].Z;
            BigInteger ecx = ep[2].X - ep[3].X, ecy = ep[2].Y - ep[3].Y, ecz = ep[2].Z - ep[3].Z;
            BigInteger edet = eax * (eby * ecz - ebz * ecy) - eay * (ebx * ecz - ebz * ecx) + eaz * (ebx * ecy - eby * ecx);
            return edet.Sign;
        }

        static BigInteger Orient2dExact(BigInteger ax, BigInteger ay, BigInteger bx, BigInteger by, BigInteger cx, BigInteger cy)
            => (bx - ax) * (cy - ay) - (by - ay) * (cx - ax);

        static bool SamePos(Vec3 a, Vec3 b) => a.X == b.X && a.Y == b.Y && a.Z == b.Z;

        // Exact triangle-triangle intersection beyond shared boundary positions.
        // Returns 0 = none/contact-only, 1 = strict crossing, 2 = coplanar positive-area overlap.
        static int CheckTriPair(Vec3 p0, Vec3 p1, Vec3 p2, Vec3 q0, Vec3 q1, Vec3 q2)
        {
            // Plane of P: signs of Q vertices
            int sq0 = Orient3dSign(p0, p1, p2, q0);
            int sq1 = Orient3dSign(p0, p1, p2, q1);
            int sq2 = Orient3dSign(p0, p1, p2, q2);
            if (sq0 > 0 && sq1 > 0 && sq2 > 0) return 0;
            if (sq0 < 0 && sq1 < 0 && sq2 < 0) return 0;

            if (sq0 == 0 && sq1 == 0 && sq2 == 0) {
                return CheckCoplanarOverlapExact(p0, p1, p2, q0, q1, q2) ? 2 : 0;
            }

            // Plane of Q: signs of P vertices
            int sp0 = Orient3dSign(q0, q1, q2, p0);
            int sp1 = Orient3dSign(q0, q1, q2, p1);
            int sp2 = Orient3dSign(q0, q1, q2, p2);
            if (sp0 > 0 && sp1 > 0 && sp2 > 0) return 0;
            if (sp0 < 0 && sp1 < 0 && sp2 < 0) return 0;

            // Count exact shared vertex positions
            bool q0Shared = SamePos(q0, p0) || SamePos(q0, p1) || SamePos(q0, p2);
            bool q1Shared = SamePos(q1, p0) || SamePos(q1, p1) || SamePos(q1, p2);
            bool q2Shared = SamePos(q2, p0) || SamePos(q2, p1) || SamePos(q2, p2);
            int shared = (q0Shared ? 1 : 0) + (q1Shared ? 1 : 0) + (q2Shared ? 1 : 0);
            if (shared >= 2) return 0; // non-coplanar triangles sharing an edge cannot cross

            // Exact intersection intervals along L = nP x nQ
            ExactPt[] ep = ToExactScaled(p0, p1, p2, q0, q1, q2);
            ExactPt A0 = ep[0], A1 = ep[1], A2 = ep[2], B0 = ep[3], B1 = ep[4], B2 = ep[5];
            var np = CrossExact(Sub(A1, A0), Sub(A2, A0));
            var nq = CrossExact(Sub(B1, B0), Sub(B2, B0));
            var dir = CrossExact(np, nq);
            if (dir.X.IsZero && dir.Y.IsZero && dir.Z.IsZero) return 0; // parallel non-coplanar

            // Pick dominant axis of L
            BigInteger ax = BigInteger.Abs(dir.X), ay = BigInteger.Abs(dir.Y), az = BigInteger.Abs(dir.Z);
            int axis = ax >= ay && ax >= az ? 0 : (ay >= az ? 1 : 2);
            BigInteger Coord(ExactPt p) => axis == 0 ? p.X : (axis == 1 ? p.Y : p.Z);

            // Signed distances (exact integers) of P to plane Q, and Q to plane P
            BigInteger dp0 = DotExact(Sub(A0, B0), nq), dp1 = DotExact(Sub(A1, B0), nq), dp2 = DotExact(Sub(A2, B0), nq);
            BigInteger dq0 = DotExact(Sub(B0, A0), np), dq1 = DotExact(Sub(B1, A0), np), dq2 = DotExact(Sub(B2, A0), np);

            var (pMinN, pMinD, pMaxN, pMaxD) = IntersectTriPlaneInterval(Coord(A0), Coord(A1), Coord(A2), dp0, dp1, dp2);
            var (qMinN, qMinD, qMaxN, qMaxD) = IntersectTriPlaneInterval(Coord(B0), Coord(B1), Coord(B2), dq0, dq1, dq2);

            // Strict interior overlap of intervals: max(pMin, qMin) < min(pMax, qMax)
            bool pMinGtQMin = CompareFrac(pMinN, pMinD, qMinN, qMinD) > 0;
            BigInteger loN = pMinGtQMin ? pMinN : qMinN, loD = pMinGtQMin ? pMinD : qMinD;
            bool pMaxLtQMax = CompareFrac(pMaxN, pMaxD, qMaxN, qMaxD) < 0;
            BigInteger hiN = pMaxLtQMax ? pMaxN : qMaxN, hiD = pMaxLtQMax ? pMaxD : qMaxD;
            int cmp = CompareFrac(loN, loD, hiN, hiD);
            if (cmp < 0) return 1; // positive-length intersection segment!
            // Single point intersection: only a crossing if it lies strictly inside a face (not a shared vertex/edge contact)
            if (cmp == 0 && shared == 0) {
                // Only flag if point strictly pierces the interior of one triangle (all 3 same-side? No, already handled).
                // A single non-shared vertex touching the interior of another face is a valid face-vertex contact ONLY if not crossing.
                // Check strict edge piercing: one edge strictly straddles plane (both signs != 0) AND hits strict interior.
                bool pStraddles = (dp0.Sign > 0 || dp1.Sign > 0 || dp2.Sign > 0) && (dp0.Sign < 0 || dp1.Sign < 0 || dp2.Sign < 0);
                bool qStraddles = (dq0.Sign > 0 || dq1.Sign > 0 || dq2.Sign > 0) && (dq0.Sign < 0 || dq1.Sign < 0 || dq2.Sign < 0);
                if (pStraddles && qStraddles) return 1;
            }
            return 0;
        }

        static ExactPt Sub(ExactPt a, ExactPt b) => new ExactPt(a.X - b.X, a.Y - b.Y, a.Z - b.Z);
        static ExactPt CrossExact(ExactPt a, ExactPt b) => new ExactPt(a.Y * b.Z - a.Z * b.Y, a.Z * b.X - a.X * b.Z, a.X * b.Y - a.Y * b.X);
        static BigInteger DotExact(ExactPt a, ExactPt b) => a.X * b.X + a.Y * b.Y + a.Z * b.Z;

        static int CompareFrac(BigInteger n1, BigInteger d1, BigInteger n2, BigInteger d2)
        {
            if (d1.Sign < 0) { n1 = -n1; d1 = -d1; }
            if (d2.Sign < 0) { n2 = -n2; d2 = -d2; }
            return (n1 * d2).CompareTo(n2 * d1);
        }

        static (BigInteger minN, BigInteger minD, BigInteger maxN, BigInteger maxD) IntersectTriPlaneInterval(
            BigInteger c0, BigInteger c1, BigInteger c2, BigInteger d0, BigInteger d1, BigInteger d2)
        {
            var pts = new List<(BigInteger n, BigInteger d)>(4);
            if (d0.IsZero) pts.Add((c0, BigInteger.One));
            if (d1.IsZero) pts.Add((c1, BigInteger.One));
            if (d2.IsZero) pts.Add((c2, BigInteger.One));
            void Edge(BigInteger ca, BigInteger cb, BigInteger da, BigInteger db)
            {
                if (da.Sign * db.Sign < 0) {
                    BigInteger denom = da - db;
                    BigInteger num = ca * denom - (ca - cb) * da; // = cb * da - ca * db
                    pts.Add((num, denom));
                }
            }
            Edge(c0, c1, d0, d1);
            Edge(c1, c2, d1, d2);
            Edge(c2, c0, d2, d0);
            var min = pts[0];
            var max = pts[0];
            for (int i = 1; i < pts.Count; i++) {
                if (CompareFrac(pts[i].n, pts[i].d, min.n, min.d) < 0) min = pts[i];
                if (CompareFrac(pts[i].n, pts[i].d, max.n, max.d) > 0) max = pts[i];
            }
            return (min.n, min.d, max.n, max.d);
        }

        static bool CheckCoplanarOverlapExact(Vec3 p0, Vec3 p1, Vec3 p2, Vec3 q0, Vec3 q1, Vec3 q2)
        {
            ExactPt[] ep = ToExactScaled(p0, p1, p2, q0, q1, q2);
            var np = CrossExact(Sub(ep[1], ep[0]), Sub(ep[2], ep[0]));
            BigInteger ax = BigInteger.Abs(np.X), ay = BigInteger.Abs(np.Y), az = BigInteger.Abs(np.Z);
            if (ax.IsZero && ay.IsZero && az.IsZero) return false;
            int drop = ax >= ay && ax >= az ? 0 : (ay >= az ? 1 : 2);
            (BigInteger x, BigInteger y) Proj(ExactPt p) => drop == 0 ? (p.Y, p.Z) : (drop == 1 ? (p.X, p.Z) : (p.X, p.Y));

            var a = new[] { Proj(ep[0]), Proj(ep[1]), Proj(ep[2]) };
            var b = new[] { Proj(ep[3]), Proj(ep[4]), Proj(ep[5]) };
            if (Orient2dExact(a[0].x, a[0].y, a[1].x, a[1].y, a[2].x, a[2].y).Sign < 0) (a[1], a[2]) = (a[2], a[1]);
            if (Orient2dExact(b[0].x, b[0].y, b[1].x, b[1].y, b[2].x, b[2].y).Sign < 0) (b[1], b[2]) = (b[2], b[1]);
            if (Orient2dExact(a[0].x, a[0].y, a[1].x, a[1].y, a[2].x, a[2].y).IsZero ||
                Orient2dExact(b[0].x, b[0].y, b[1].x, b[1].y, b[2].x, b[2].y).IsZero)
                return false;

            // 2D SAT on open interiors: positive-area overlap iff NO edge of A or B weakly separates the other triangle.
            bool Separates((BigInteger x, BigInteger y)[] tri, (BigInteger x, BigInteger y)[] other)
            {
                for (int i = 0; i < 3; i++) {
                    var u = tri[i];
                    var v = tri[(i + 1) % 3];
                    bool allLe = true;
                    for (int j = 0; j < 3; j++) {
                        if (Orient2dExact(u.x, u.y, v.x, v.y, other[j].x, other[j].y).Sign > 0) {
                            allLe = false;
                            break;
                        }
                    }
                    if (allLe) return true;
                }
                return false;
            }
            return !Separates(a, b) && !Separates(b, a);
        }

        static double Halton(int index, int b)
        {
            double f = 1.0, r = 0.0;
            int i = index;
            while (i > 0) {
                f /= b;
                r += f * (i % b);
                i /= b;
            }
            return r;
        }

        static double UnitScale(Box3 box)
        {
            double span = Math.Max(box.MaxX - box.MinX, Math.Max(box.MaxY - box.MinY, box.MaxZ - box.MinZ));
            if (!double.IsFinite(span) || span <= 0) return 1.0;
            double lo = Math.ScaleB(1.0, -100), hi = Math.ScaleB(1.0, 100);
            if (span >= lo && span <= hi) return 1.0;
            int exp = Math.ILogB(span);
            return Math.ScaleB(1.0, -exp);
        }

        static Vec3 ScaledDiff(Vec3 p, Vec3 q, double s)
        {
            double dx = p.X - q.X, dy = p.Y - q.Y, dz = p.Z - q.Z;
            if (Math.Abs(dx) <= double.MaxValue && Math.Abs(dy) <= double.MaxValue && Math.Abs(dz) <= double.MaxValue)
                return new Vec3(s * dx, s * dy, s * dz);
            return new Vec3(s * p.X - s * q.X, s * p.Y - s * q.Y, s * p.Z - s * q.Z);
        }

        struct PosKey : IEquatable<PosKey>
        {
            public readonly long X, Y, Z;
            public PosKey(Vec3 p)
            {
                X = BitConverter.DoubleToInt64Bits(p.X + 0.0);
                Y = BitConverter.DoubleToInt64Bits(p.Y + 0.0);
                Z = BitConverter.DoubleToInt64Bits(p.Z + 0.0);
            }
            public bool Equals(PosKey o) => X == o.X && Y == o.Y && Z == o.Z;
            public override bool Equals(object obj) => obj is PosKey o && Equals(o);
            public override int GetHashCode() => HashCode.Combine(X, Y, Z);
        }

        public static void AnalyzeInputClosure(RawMesh input, out bool closed, out List<(Vec3 a, Vec3 b)> openRimSegments)
        {
            var posId = new Dictionary<PosKey, int>(input.VertCount);
            int[] vidToPid = new int[input.VertCount];
            var pidPos = new List<Vec3>(input.VertCount);
            for (int v = 0; v < input.VertCount; v++) {
                if (!input.VertUsed[v]) continue;
                Vec3 p = input.GetV(v);
                var k = new PosKey(p);
                if (!posId.TryGetValue(k, out int pid)) {
                    pid = pidPos.Count;
                    posId[k] = pid;
                    pidPos.Add(p);
                }
                vidToPid[v] = pid;
            }
            var dirCount = new Dictionary<(int, int), int>(input.TriCount * 2);
            void AddDir(int u, int v)
            {
                if (u == v) return;
                var key = (u, v);
                dirCount.TryGetValue(key, out int c);
                dirCount[key] = c + 1;
            }
            for (int t = 0; t < input.TriCount; t++) {
                int a = vidToPid[input.T0[t]], b = vidToPid[input.T1[t]], c = vidToPid[input.T2[t]];
                AddDir(a, b); AddDir(b, c); AddDir(c, a);
            }
            closed = true;
            openRimSegments = new List<(Vec3, Vec3)>();
            var seenUndir = new HashSet<(int, int)>();
            foreach (var kv in dirCount) {
                var (u, v) = kv.Key;
                dirCount.TryGetValue((v, u), out int rev);
                if (rev != kv.Value) {
                    closed = false;
                    var uk = u < v ? (u, v) : (v, u);
                    if (seenUndir.Add(uk))
                        openRimSegments.Add((pidPos[u], pidPos[v]));
                }
            }
        }

        // Tight local-geometry allowed zone Z^s(M, d, miterLimit) built purely from input triangles, convex edges,
        // and convex-fan vertex corners (no reliance on library offset planes, normals, or spatial trees).
        internal sealed class ZoneIndex
        {
            const byte KindPrism = 0, KindWedge = 1, KindCorner = 2;

            struct ZonePrim
            {
                public byte Kind;
                public int Index;
                public Box3 Box;
            }

            struct Prism
            {
                public Vec3 A, B, C, N;
            }

            struct Wedge
            {
                public Vec3 U, EHat, N1, N2, B1, B2, M;
                public double Length;
            }

            struct Corner
            {
                public Vec3 V;
                public double Radius;
                public Vec3[] Normals;
            }

            struct BvhNode
            {
                public Box3 Box;
                public int Left, Right, Count;
            }

            readonly double d, miterLimit, slack;
            readonly List<Prism> prisms = new List<Prism>();
            readonly List<Wedge> wedges = new List<Wedge>();
            readonly List<Corner> corners = new List<Corner>();
            readonly ZonePrim[] prims;
            readonly int[] order;
            readonly BvhNode[] nodes;
            int nodeCount;

            static bool TryNormalize(Vec3 v, out Vec3 u)
            {
                double ls = v.LenSq;
                if (!(ls > 0.0) || !double.IsFinite(ls)) { u = new Vec3(0, 0, 0); return false; }
                double inv = 1.0 / Math.Sqrt(ls);
                u = new Vec3(v.X * inv, v.Y * inv, v.Z * inv);
                return u.IsFinite;
            }

            static double PointTriDistSq(Vec3 p, Vec3 a, Vec3 b, Vec3 c)
            {
                Vec3 ab = b - a, ac = c - a, ap = p - a;
                double d1 = Vec3.Dot(ab, ap), d2 = Vec3.Dot(ac, ap);
                if (d1 <= 0.0 && d2 <= 0.0) return ap.LenSq;
                Vec3 bp = p - b;
                double d3 = Vec3.Dot(ab, bp), d4 = Vec3.Dot(ac, bp);
                if (d3 >= 0.0 && d4 <= d3) return bp.LenSq;
                double vc = d1 * d4 - d3 * d2;
                if (vc <= 0.0 && d1 >= 0.0 && d3 <= 0.0) {
                    double v = d1 / (d1 - d3);
                    return (p - (a + v * ab)).LenSq;
                }
                Vec3 cp = p - c;
                double d5 = Vec3.Dot(ab, cp), d6 = Vec3.Dot(ac, cp);
                if (d6 >= 0.0 && d5 <= d6) return cp.LenSq;
                double vb = d5 * d2 - d1 * d6;
                if (vb <= 0.0 && d2 >= 0.0 && d6 <= 0.0) {
                    double w = d2 / (d2 - d6);
                    return (p - (a + w * ac)).LenSq;
                }
                double va = d3 * d6 - d5 * d4;
                if (va <= 0.0 && (d4 - d3) >= 0.0 && (d5 - d6) >= 0.0) {
                    double w = (d4 - d3) / ((d4 - d3) + (d5 - d6));
                    return (p - (b + w * (c - b))).LenSq;
                }
                double denom = 1.0 / (va + vb + vc);
                double vv = vb * denom, ww = vc * denom;
                return (p - (a + vv * ab + ww * ac)).LenSq;
            }

            // Minimum enclosing spherical cap maximizing min_i (u . n_i) over all original fan normals.
            static double ComputeCapCosPhi(List<Vec3> origNormals, out Vec3 bestU)
            {
                bestU = origNormals[0];
                if (origNormals.Count == 1) return 1.0;

                double[] degSteps = { 0.1, 0.5, 1.0, 2.0 };
                List<Vec3> dedup = null;
                double marginRad = 0.1 * Math.PI / 180.0;
                foreach (double deg in degSteps) {
                    double cosTol = Math.Cos(deg * Math.PI / 180.0);
                    dedup = new List<Vec3>(origNormals.Count);
                    for (int i = 0; i < origNormals.Count; i++) {
                        Vec3 n = origNormals[i];
                        bool found = false;
                        for (int j = 0; j < dedup.Count; j++) {
                            if (Vec3.Dot(n, dedup[j]) > cosTol) { found = true; break; }
                        }
                        if (!found) dedup.Add(n);
                    }
                    marginRad = deg * Math.PI / 180.0;
                    if (dedup.Count <= 28) break;
                }

                // If still very large (extreme fan), keep up to 28 farthest-point normals for triple search,
                // always scoring min dot against ALL origNormals.
                List<Vec3> cand = dedup;
                if (cand.Count > 28) {
                    var picked = new List<Vec3>(28) { dedup[0] };
                    while (picked.Count < 28) {
                        int bestIdx = -1;
                        double lowestMaxDot = 2.0;
                        for (int i = 0; i < dedup.Count; i++) {
                            double maxD = -2.0;
                            for (int j = 0; j < picked.Count; j++) {
                                double dd = Vec3.Dot(dedup[i], picked[j]);
                                if (dd > maxD) maxD = dd;
                            }
                            if (maxD < lowestMaxDot) { lowestMaxDot = maxD; bestIdx = i; }
                        }
                        if (bestIdx < 0) break;
                        picked.Add(dedup[bestIdx]);
                    }
                    cand = picked;
                }

                Vec3 localBestU = origNormals[0];
                double bestMinDot = -2.0;
                void TryDir(Vec3 dir)
                {
                    if (!TryNormalize(dir, out Vec3 u)) return;
                    double minD = 2.0;
                    for (int i = 0; i < origNormals.Count; i++) {
                        double dd = Vec3.Dot(u, origNormals[i]);
                        if (dd < minD) {
                            minD = dd;
                            if (minD <= bestMinDot) return;
                        }
                    }
                    if (minD > bestMinDot) { bestMinDot = minD; localBestU = u; }
                }

                int m = cand.Count;
                for (int i = 0; i < m; i++) TryDir(cand[i]);
                for (int i = 0; i < m; i++)
                    for (int j = i + 1; j < m; j++)
                        TryDir(cand[i] + cand[j]);
                for (int i = 0; i < m; i++) {
                    Vec3 ni = cand[i];
                    for (int j = i + 1; j < m; j++) {
                        Vec3 e1 = cand[j] - ni;
                        for (int k = j + 1; k < m; k++) {
                            Vec3 c = Vec3.Cross(e1, cand[k] - ni);
                            if (c.LenSq > 1e-24) {
                                TryDir(c);
                                TryDir((-1.0) * c);
                            }
                        }
                    }
                }
                bestU = localBestU;
                if (bestMinDot >= 1.0) return Math.Cos(marginRad);
                if (bestMinDot <= -1.0) return -1.0;
                double phi = Math.Acos(bestMinDot) + marginRad;
                return phi >= Math.PI ? -1.0 : Math.Cos(phi);
            }

            public ZoneIndex(RawMesh input, double side, double distance, double miterLimit, double slack)
            {
                d = distance;
                this.miterLimit = miterLimit;
                this.slack = slack;
                double maxCornerRadius = Math.Sqrt(3.0) * miterLimit * d;
                double maxWedgeRadius = Math.Sqrt(miterLimit * miterLimit + 1.0) * d;

                // Weld vertices by exact position so topology matches geometric adjacency on STL-style meshes.
                var posId = new Dictionary<PosKey, int>(input.VertCount);
                var pidPos = new List<Vec3>(input.VertCount);
                var vidToPid = new int[input.VertCount];
                for (int v = 0; v < input.VertCount; v++) {
                    if (!input.VertUsed[v]) { vidToPid[v] = -1; continue; }
                    Vec3 p = input.GetV(v);
                    var k = new PosKey(p);
                    if (!posId.TryGetValue(k, out int pid)) {
                        pid = pidPos.Count;
                        posId[k] = pid;
                        pidPos.Add(p);
                    }
                    vidToPid[v] = pid;
                }

                int nv = pidPos.Count;
                int nt = input.TriCount;
                var fPids = new (int a, int b, int c)[nt];
                var fNorm = new Vec3[nt];
                var fValid = new bool[nt];
                var edgeFaces = new Dictionary<long, List<(int tri, int u, int v, int opp)>>(nt * 2);
                long KeyUndir(int u, int v) => u < v ? (((long)u << 32) | (uint)v) : (((long)v << 32) | (uint)u);

                var primList = new List<ZonePrim>(nt * 2);
                var vTris = new List<int>[nv];

                for (int t = 0; t < nt; t++) {
                    int pa = vidToPid[input.T0[t]], pb = vidToPid[input.T1[t]], pc = vidToPid[input.T2[t]];
                    if (pa == pb || pb == pc || pc == pa) continue;
                    Vec3 a = pidPos[pa], b = pidPos[pb], c = pidPos[pc];
                    Vec3 cr = Vec3.Cross(b - a, c - a);
                    if (!TryNormalize(cr, out Vec3 nf)) continue;
                    Vec3 n = side * nf;
                    fPids[t] = (pa, pb, pc);
                    fNorm[t] = n;
                    fValid[t] = true;

                    // 1. Face prism
                    var bx = Box3.Empty;
                    bx.Expand(a.X, a.Y, a.Z); bx.Expand(b.X, b.Y, b.Z); bx.Expand(c.X, c.Y, c.Z);
                    Vec3 a2 = a + d * n, b2 = b + d * n, c2 = c + d * n;
                    bx.Expand(a2.X, a2.Y, a2.Z); bx.Expand(b2.X, b2.Y, b2.Z); bx.Expand(c2.X, c2.Y, c2.Z);
                    primList.Add(new ZonePrim { Kind = KindPrism, Index = prisms.Count, Box = bx.Expanded(slack) });
                    prisms.Add(new Prism { A = a, B = b, C = c, N = n });

                    // Track vertex -> valid triangles
                    if (vTris[pa] == null) vTris[pa] = new List<int>(6);
                    if (vTris[pb] == null) vTris[pb] = new List<int>(6);
                    if (vTris[pc] == null) vTris[pc] = new List<int>(6);
                    vTris[pa].Add(t); vTris[pb].Add(t); vTris[pc].Add(t);

                    // Track edges
                    void AddEdge(int u, int v, int opp)
                    {
                        long key = KeyUndir(u, v);
                        if (!edgeFaces.TryGetValue(key, out var list)) {
                            list = new List<(int, int, int, int)>(2);
                            edgeFaces[key] = list;
                        }
                        list.Add((t, u, v, opp));
                    }
                    AddEdge(pa, pb, pc);
                    AddEdge(pb, pc, pa);
                    AddEdge(pc, pa, pb);
                }

                // 2. Convex edge wedges & per-vertex edge classification
                var vHasConvex = new bool[nv];
                var isConvexEdge = new Dictionary<long, bool>(edgeFaces.Count);
                var isSplitterEdge = new Dictionary<long, bool>(edgeFaces.Count);
                double coplanarDot = 1.0 - 1e-12;
                foreach (var kv in edgeFaces) {
                    var list = kv.Value;
                    if (list.Count != 2) {
                        isSplitterEdge[kv.Key] = true;
                        continue;
                    }
                    var f0 = list[0];
                    var f1 = list[1];
                    // Require consistent opposing orientation on the manifold edge.
                    if (f0.u == f1.u && f0.v == f1.v) {
                        isSplitterEdge[kv.Key] = true;
                        continue;
                    }
                    Vec3 n1 = fNorm[f0.tri], n2 = fNorm[f1.tri];
                    double nd = Vec3.Dot(n1, n2);
                    if (nd >= coplanarDot) continue;

                    Vec3 pu = pidPos[f0.u], pv = pidPos[f0.v];
                    Vec3 pw1 = pidPos[f0.opp], pw2 = pidPos[f1.opp];
                    // On side s, edge is convex iff each opposing vertex lies behind the other face's side-s plane.
                    double s1 = Vec3.Dot(pw2 - pu, n1);
                    double s2 = Vec3.Dot(pw1 - pu, n2);
                    if (s1 <= 1e-12 * Math.Max(1.0, (pw2 - pu).Len) && s2 <= 1e-12 * Math.Max(1.0, (pw1 - pu).Len)) {
                        isConvexEdge[kv.Key] = true;
                        vHasConvex[f0.u] = true;
                        vHasConvex[f0.v] = true;

                        if (!TryNormalize(pv - pu, out Vec3 eHat)) continue;
                        double len = (pv - pu).Len;
                        if (!TryNormalize(Vec3.Cross(n1, eHat), out Vec3 b1)) continue;
                        if (Vec3.Dot(pw1 - pu, b1) < 0.0) b1 = (-1.0) * b1;
                        if (!TryNormalize(Vec3.Cross(n2, eHat), out Vec3 b2)) continue;
                        if (Vec3.Dot(pw2 - pu, b2) < 0.0) b2 = (-1.0) * b2;

                        Vec3 sumN = n1 + n2;
                        Vec3 sumB = (-1.0) * (b1 + b2);
                        Vec3 mRaw = sumN.LenSq >= sumB.LenSq ? sumN : sumB;
                        if (!TryNormalize(mRaw, out Vec3 mE)) continue;

                        double halfCos = Math.Sqrt(Math.Max(1e-12, 0.5 * (1.0 + nd)));
                        double re = Math.Min(d / halfCos, maxWedgeRadius);
                        var wbx = Box3.Empty;
                        wbx.Expand(pu.X, pu.Y, pu.Z);
                        wbx.Expand(pv.X, pv.Y, pv.Z);
                        primList.Add(new ZonePrim { Kind = KindWedge, Index = wedges.Count, Box = wbx.Expanded(re + slack) });
                        wedges.Add(new Wedge { U = pu, EHat = eHat, N1 = n1, N2 = n2, B1 = b1, B2 = b2, M = mE, Length = len });
                    } else {
                        isSplitterEdge[kv.Key] = true;
                    }
                }

                // 3. Vertex corners (split umbrella at reflex/non-manifold/open edges into maximal convex fans)
                for (int v = 0; v < nv; v++) {
                    if (!vHasConvex[v] || vTris[v] == null || vTris[v].Count < 2) continue;
                    var incident = vTris[v];
                    var triSet = new HashSet<int>(incident);
                    var visited = new HashSet<int>();
                    Vec3 pv = pidPos[v];

                    foreach (int seed in incident) {
                        if (!visited.Add(seed)) continue;
                        var fan = new List<int>();
                        var q = new Queue<int>();
                        q.Enqueue(seed);
                        bool fanHasConvex = false;
                        while (q.Count > 0) {
                            int t = q.Dequeue();
                            fan.Add(t);
                            var (pa, pb, pc) = fPids[t];
                            int o1 = pa == v ? pb : (pb == v ? pc : pa);
                            int o2 = pa == v ? pc : (pb == v ? pa : pb);
                            void Step(int other)
                            {
                                long ek = KeyUndir(v, other);
                                if (isSplitterEdge.ContainsKey(ek)) return;
                                if (isConvexEdge.ContainsKey(ek)) fanHasConvex = true;
                                if (!edgeFaces.TryGetValue(ek, out var ef)) return;
                                foreach (var item in ef) {
                                    if (item.tri != t && triSet.Contains(item.tri) && visited.Add(item.tri))
                                        q.Enqueue(item.tri);
                                }
                            }
                            Step(o1);
                            Step(o2);
                        }
                        if (!fanHasConvex || fan.Count < 2) continue;
                        var norms = new List<Vec3>(fan.Count);
                        foreach (int ft in fan) norms.Add(fNorm[ft]);
                        double cosPhi = ComputeCapCosPhi(norms, out _);
                        double rM = cosPhi > 1e-6 ? Math.Min(d / cosPhi, maxCornerRadius) : maxCornerRadius;
                        var cbx = Box3.Empty;
                        cbx.Expand(pv.X, pv.Y, pv.Z);
                        primList.Add(new ZonePrim { Kind = KindCorner, Index = corners.Count, Box = cbx.Expanded(rM + slack) });
                        corners.Add(new Corner { V = pv, Radius = rM, Normals = norms.ToArray() });
                    }
                }

                prims = primList.ToArray();
                order = new int[prims.Length];
                for (int i = 0; i < prims.Length; i++) order[i] = i;
                nodes = new BvhNode[Math.Max(1, 2 * prims.Length)];
                if (prims.Length > 0) Build(0, prims.Length);
            }

            int Build(int start, int count)
            {
                int id = nodeCount++;
                var bx = Box3.Empty;
                for (int i = start; i < start + count; i++)
                    bx.Expand(prims[order[i]].Box);
                if (count <= 4) {
                    nodes[id] = new BvhNode { Box = bx, Left = start, Right = -1, Count = count };
                    return id;
                }
                double dx = bx.MaxX - bx.MinX, dy = bx.MaxY - bx.MinY, dz = bx.MaxZ - bx.MinZ;
                int axis = dx >= dy && dx >= dz ? 0 : (dy >= dz ? 1 : 2);
                int mid = start + count / 2;
                Array.Sort(order, start, count, Comparer<int>.Create((i, j) => {
                    Box3 bi = prims[i].Box, bj = prims[j].Box;
                    double ci = axis == 0 ? bi.MinX + bi.MaxX : (axis == 1 ? bi.MinY + bi.MaxY : bi.MinZ + bi.MaxZ);
                    double cj = axis == 0 ? bj.MinX + bj.MaxX : (axis == 1 ? bj.MinY + bj.MaxY : bj.MinZ + bj.MaxZ);
                    return ci.CompareTo(cj);
                }));
                int left = Build(start, mid - start);
                int right = Build(mid, start + count - mid);
                nodes[id] = new BvhNode { Box = bx, Left = left, Right = right, Count = 0 };
                return id;
            }

            bool ContainsPrim(in ZonePrim zp, Vec3 p)
            {
                if (zp.Kind == KindPrism) {
                    Prism pr = prisms[zp.Index];
                    double h = Vec3.Dot(p - pr.A, pr.N);
                    if (h < -slack || h > d + slack) return false;
                    Vec3 pProj = p - h * pr.N;
                    return PointTriDistSq(pProj, pr.A, pr.B, pr.C) <= slack * slack;
                }
                if (zp.Kind == KindWedge) {
                    Wedge w = wedges[zp.Index];
                    Vec3 dp = p - w.U;
                    double t = Vec3.Dot(dp, w.EHat);
                    if (t < -slack || t > w.Length + slack) return false;
                    Vec3 q = dp - t * w.EHat;
                    return Vec3.Dot(q, w.N1) <= d + slack
                        && Vec3.Dot(q, w.N2) <= d + slack
                        && Vec3.Dot(q, w.B1) <= slack
                        && Vec3.Dot(q, w.B2) <= slack
                        && Vec3.Dot(q, w.M) <= miterLimit * d + slack;
                }
                Corner c = corners[zp.Index];
                Vec3 dv = p - c.V;
                double rLim = c.Radius + slack;
                if (dv.LenSq > rLim * rLim) return false;
                Vec3[] ns = c.Normals;
                for (int i = 0; i < ns.Length; i++) {
                    if (Vec3.Dot(dv, ns[i]) > d + slack) return false;
                }
                return true;
            }

            public bool Contains(Vec3 p)
            {
                if (nodeCount == 0) return false;
                int[] stack = new int[128];
                int sp = 0;
                stack[sp++] = 0;
                while (sp > 0) {
                    ref BvhNode nd = ref nodes[stack[--sp]];
                    ref Box3 b = ref nd.Box;
                    if (p.X < b.MinX || p.X > b.MaxX || p.Y < b.MinY || p.Y > b.MaxY || p.Z < b.MinZ || p.Z > b.MaxZ)
                        continue;
                    if (nd.Count > 0) {
                        for (int i = nd.Left; i < nd.Left + nd.Count; i++) {
                            if (ContainsPrim(in prims[order[i]], p)) return true;
                        }
                    } else {
                        stack[sp++] = nd.Left;
                        stack[sp++] = nd.Right;
                    }
                }
                return false;
            }
        }

        static List<List<int>> GetInputComponents(RawMesh input)
        {
            var uf = new int[input.VertCount];
            for (int i = 0; i < uf.Length; i++) uf[i] = i;
            int Find(int x)
            {
                while (uf[x] != x) { uf[x] = uf[uf[x]]; x = uf[x]; }
                return x;
            }
            void Union(int a, int b)
            {
                int ra = Find(a), rb = Find(b);
                if (ra != rb) uf[ra] = rb;
            }
            // Also weld identical positions so disconnected STL shards of the same solid stay grouped
            var posId = new Dictionary<PosKey, int>(input.VertCount);
            for (int v = 0; v < input.VertCount; v++) {
                if (!input.VertUsed[v]) continue;
                var k = new PosKey(input.GetV(v));
                if (posId.TryGetValue(k, out int first)) Union(v, first);
                else posId[k] = v;
            }
            for (int t = 0; t < input.TriCount; t++) {
                Union(input.T0[t], input.T1[t]);
                Union(input.T1[t], input.T2[t]);
            }
            var map = new Dictionary<int, List<int>>();
            for (int t = 0; t < input.TriCount; t++) {
                int r = Find(input.T0[t]);
                if (!map.TryGetValue(r, out var list)) { list = new List<int>(); map[r] = list; }
                list.Add(t);
            }
            return new List<List<int>>(map.Values);
        }

        static string DescribeNearestFeature(RawMesh input, RawBvh inBvh, Vec3 p)
        {
            // Scan input triangles near p (fallback diagnostic only, called at most once per failing mesh).
            double bestD2 = double.PositiveInfinity;
            int bestT = -1;
            for (int t = 0; t < input.TriCount; t++) {
                Vec3 a = input.GetV(input.T0[t]), b = input.GetV(input.T1[t]), c = input.GetV(input.T2[t]);
                Vec3 ctr = (1.0 / 3.0) * (a + b + c);
                double d2 = (p - ctr).LenSq;
                if (d2 < bestD2) { bestD2 = d2; bestT = t; }
            }
            if (bestT < 0) return "";
            Vec3 pa = input.GetV(input.T0[bestT]), pb = input.GetV(input.T1[bestT]), pc = input.GetV(input.T2[bestT]);
            Vec3 n = Vec3.Cross(pb - pa, pc - pa);
            double nl = n.Len;
            if (nl == 0) return $"t={bestT}(degen)";
            n = (1.0 / nl) * n;
            return string.Format(CultureInfo.InvariantCulture, "near_t={0} n=({1:F2},{2:F2},{3:F2})", bestT, n.X, n.Y, n.Z);
        }

        public static JudgeReport VerifyEmpty(
            DMesh3 inputMesh,
            MeshMiteredOffset.OffsetModes mode,
            double distance,
            double miterLimit,
            DMesh3 resultMesh)
        {
            var rep = new JudgeReport { IsEmptyResult = true };
            if (mode != MeshMiteredOffset.OffsetModes.Inward)
                rep.AddReason("false-empty-mode", $"Empty returned for mode {mode}");
            if (resultMesh != null && resultMesh.TriangleCount > 0)
                rep.AddReason("empty-nonempty-result", $"Empty returned with {resultMesh.TriangleCount} triangles");
            if (inputMesh == null || inputMesh.TriangleCount == 0) {
                rep.AddReason("empty-input", "input mesh null or empty");
                return rep;
            }

            RawMesh input = RawMesh.FromDMesh3(inputMesh);
            if (!input.AllFinite) {
                rep.AddReason("non-finite-input", "input has non-finite coords");
                return rep;
            }
            AnalyzeInputClosure(input, out bool inClosed, out _);
            rep.InputClosed = inClosed;
            if (!inClosed) {
                rep.AddReason("false-empty-open-input", "Empty returned on open input");
                return rep;
            }

            var inBvh = new RawBvh(input);
            double maxAbs = input.Bounds.MaxAbs;
            double ulpSlack = 64.0 * maxAbs * DoubleEps;
            double roundTol = Math.Max(1e-4 * distance, ulpSlack);
            double tolFrac = 0.02;
            double slack = tolFrac * distance + roundTol;
            var zNeg = new ZoneIndex(input, -1.0, distance, miterLimit, slack);
            double maxDepth = 0.0;
            bool foundDeep = false;

            void TestPt(Vec3 p)
            {
                rep.VolumeSamples++;
                if (!inBvh.IsInside(p)) return;
                double dist = inBvh.MinDist(p);
                if (dist > maxDepth) maxDepth = dist;
                if (dist > distance + slack && !zNeg.Contains(p)) {
                    rep.ZoneViolations++;
                    if (dist / distance > rep.MaxZoneFailDistOverD) rep.MaxZoneFailDistOverD = dist / distance;
                    if (!foundDeep) {
                        foundDeep = true;
                        rep.AddReason("false-empty-interior", string.Format(CultureInfo.InvariantCulture, "interior point at {0:G4}*d outside allowed inward zone", dist / distance));
                    }
                }
            }

            TestPt(input.Bounds.Center);
            var inComps = GetInputComponents(input);
            foreach (var comp in inComps) {
                Box3 cbx = Box3.Empty;
                foreach (int t in comp) {
                    Vec3 a = input.GetV(input.T0[t]), b = input.GetV(input.T1[t]), c = input.GetV(input.T2[t]);
                    cbx.Expand(a.X, a.Y, a.Z); cbx.Expand(b.X, b.Y, b.Z); cbx.Expand(c.X, c.Y, c.Z);
                }
                TestPt(cbx.Center);
                int strideC = Math.Max(1, comp.Count / 16);
                double[] mults = { 1.1, 1.5, 2.0, 4.0, 6.0 };
                for (int i = 0; i < comp.Count; i += strideC) {
                    int t = comp[i];
                    Vec3 a = input.GetV(input.T0[t]), b = input.GetV(input.T1[t]), c = input.GetV(input.T2[t]);
                    Vec3 n = Vec3.Cross(b - a, c - a);
                    double nl = n.Len;
                    if (nl == 0) continue;
                    n = (1.0 / nl) * n;
                    Vec3 ctr = (1.0 / 3.0) * (a + b + c);
                    for (int m = 0; m < mults.Length; m++) {
                        Vec3 p = ctr - (mults[m] * distance) * n;
                        if (p.X >= input.Bounds.MinX && p.X <= input.Bounds.MaxX &&
                            p.Y >= input.Bounds.MinY && p.Y <= input.Bounds.MaxY &&
                            p.Z >= input.Bounds.MinZ && p.Z <= input.Bounds.MaxZ)
                            TestPt(p);
                    }
                }
            }
            for (int i = 1; i <= 4096; i++) {
                double fx = Halton(i, 2), fy = Halton(i, 3), fz = Halton(i, 5);
                var p = new Vec3(
                    input.Bounds.MinX + fx * (input.Bounds.MaxX - input.Bounds.MinX),
                    input.Bounds.MinY + fy * (input.Bounds.MaxY - input.Bounds.MinY),
                    input.Bounds.MinZ + fz * (input.Bounds.MaxZ - input.Bounds.MinZ));
                TestPt(p);
            }
            rep.MaxInteriorDepthOverD = distance > 0 ? maxDepth / distance : 0.0;
            return rep;
        }

        public static JudgeReport VerifySuccess(
            DMesh3 inputMesh,
            DMesh3 resultMesh,
            MeshMiteredOffset.OffsetModes mode,
            double distance,
            double miterLimit,
            bool skipSelfIntersection = false)
        {
            var rep = new JudgeReport();
            if (inputMesh == null || inputMesh.TriangleCount == 0) {
                rep.AddReason("empty-input", "input null/empty");
                return rep;
            }
            if (resultMesh == null || resultMesh.TriangleCount == 0) {
                rep.AddReason("empty-result", "Success returned null/empty mesh");
                return rep;
            }

            RawMesh input = RawMesh.FromDMesh3(inputMesh);
            RawMesh res = RawMesh.FromDMesh3(resultMesh);

            if (!res.AllFinite) {
                rep.AddReason("non-finite", "result contains NaN/Inf coordinate");
                return rep;
            }

            // 1. Edge manifold & closed check on vertex IDs
            var dirEdges = new Dictionary<long, int>(res.TriCount * 3);
            var undirEdges = new Dictionary<long, List<int>>(res.TriCount * 2);
            long KeyDir(int u, int v) => ((long)u << 32) | (uint)v;
            long KeyUndir(int u, int v) => u < v ? (((long)u << 32) | (uint)v) : (((long)v << 32) | (uint)u);

            int openEdges = 0, nonManifoldEdges = 0, badWindingEdges = 0;
            for (int t = 0; t < res.TriCount; t++) {
                int a = res.T0[t], b = res.T1[t], c = res.T2[t];
                if (a == b || b == c || c == a) {
                    rep.DegenerateTris++;
                    continue;
                }
                void AddE(int u, int v)
                {
                    long kd = KeyDir(u, v);
                    dirEdges.TryGetValue(kd, out int dc);
                    dirEdges[kd] = dc + 1;
                    long ku = KeyUndir(u, v);
                    if (!undirEdges.TryGetValue(ku, out var list)) {
                        list = new List<int>(2);
                        undirEdges[ku] = list;
                    }
                    list.Add(t);
                }
                AddE(a, b); AddE(b, c); AddE(c, a);
            }
            foreach (var kv in undirEdges) {
                int cnt = kv.Value.Count;
                if (cnt == 1) openEdges++;
                else if (cnt > 2) nonManifoldEdges++;
                else {
                    int u = (int)(kv.Key >> 32), v = (int)(kv.Key & 0xFFFFFFFF);
                    dirEdges.TryGetValue(KeyDir(u, v), out int d1);
                    dirEdges.TryGetValue(KeyDir(v, u), out int d2);
                    if (d1 != 1 || d2 != 1) badWindingEdges++;
                }
            }
            if (openEdges > 0) rep.AddReason("not-closed", $"{openEdges} boundary edges");
            if (nonManifoldEdges > 0) rep.AddReason("non-manifold-edge", $"{nonManifoldEdges} non-manifold edges");
            if (badWindingEdges > 0) rep.AddReason("inconsistent-winding", $"{badWindingEdges} misoriented edges");

            // 2. Vertex-manifold (bowtie) check on vertex IDs
            var vTris = new List<int>[res.VertCount];
            for (int t = 0; t < res.TriCount; t++) {
                for (int k = 0; k < 3; k++) {
                    int v = k == 0 ? res.T0[t] : (k == 1 ? res.T1[t] : res.T2[t]);
                    if (vTris[v] == null) vTris[v] = new List<int>(6);
                    vTris[v].Add(t);
                }
            }
            int bowties = 0;
            for (int v = 0; v < res.VertCount; v++) {
                var list = vTris[v];
                if (list == null || list.Count <= 1) continue;
                var seen = new HashSet<int> { list[0] };
                var q = new Queue<int>();
                q.Enqueue(list[0]);
                while (q.Count > 0) {
                    int t = q.Dequeue();
                    int a = res.T0[t], b = res.T1[t], c = res.T2[t];
                    int o1 = a == v ? b : (b == v ? c : a);
                    int o2 = a == v ? c : (b == v ? a : b);
                    foreach (int nb in undirEdges[KeyUndir(v, o1)]) if (seen.Add(nb)) q.Enqueue(nb);
                    foreach (int nb in undirEdges[KeyUndir(v, o2)]) if (seen.Add(nb)) q.Enqueue(nb);
                }
                if (seen.Count != list.Count) bowties++;
            }
            if (bowties > 0) rep.AddReason("bowtie-vertex", $"{bowties} bowtie vertices");

            // 3. Degenerate triangle check (1e-12 * diag^2, power-of-two scaled outside [2^-100, 2^100])
            double s = UnitScale(res.Bounds);
            Vec3 bMin = new Vec3(res.Bounds.MinX, res.Bounds.MinY, res.Bounds.MinZ);
            Vec3 bMax = new Vec3(res.Bounds.MaxX, res.Bounds.MaxY, res.Bounds.MaxZ);
            double sDiag = ScaledDiff(bMax, bMin, s).Len;
            double areaEps = 1e-12 * sDiag * sDiag;
            for (int t = 0; t < res.TriCount; t++) {
                Vec3 a = res.GetV(res.T0[t]), b = res.GetV(res.T1[t]), c = res.GetV(res.T2[t]);
                double area = 0.5 * Vec3.Cross(ScaledDiff(b, a, s), ScaledDiff(c, a, s)).Len;
                if (!(area >= areaEps)) rep.DegenerateTris++;
            }
            if (rep.DegenerateTris > 0) rep.AddReason("degenerate-tri", $"{rep.DegenerateTris} tris < 1e-12 diag^2");

            // 4. Connected components & contact-safe nesting orientation
            var compId = new int[res.TriCount];
            Array.Fill(compId, -1);
            var comps = new List<List<int>>();
            if (nonManifoldEdges == 0) {
                var q = new Queue<int>();
                for (int t = 0; t < res.TriCount; t++) {
                    if (compId[t] >= 0) continue;
                    int cid = comps.Count;
                    var tris = new List<int>();
                    compId[t] = cid;
                    q.Enqueue(t);
                    while (q.Count > 0) {
                        int cur = q.Dequeue();
                        tris.Add(cur);
                        int a = res.T0[cur], b = res.T1[cur], c = res.T2[cur];
                        void Enq(int u, int v)
                        {
                            foreach (int nb in undirEdges[KeyUndir(u, v)]) {
                                if (compId[nb] < 0) { compId[nb] = cid; q.Enqueue(nb); }
                            }
                        }
                        Enq(a, b); Enq(b, c); Enq(c, a);
                    }
                    comps.Add(tris);
                }
            } else {
                comps.Add(new List<int>(res.TriCount));
                for (int t = 0; t < res.TriCount; t++) comps[0].Add(t);
            }
            rep.ResultComponents = comps.Count;

            var compMeshes = new RawMesh[comps.Count];
            var compBvhs = new RawBvh[comps.Count];
            var compVols = new double[comps.Count];
            double totalVol = 0.0;
            for (int k = 0; k < comps.Count; k++) {
                compMeshes[k] = res.Subset(comps[k]);
                Vec3 ctr = compMeshes[k].Bounds.Center;
                double v6 = 0.0;
                for (int i = 0; i < compMeshes[k].TriCount; i++) {
                    Vec3 a = compMeshes[k].GetV(compMeshes[k].T0[i]) - ctr;
                    Vec3 b = compMeshes[k].GetV(compMeshes[k].T1[i]) - ctr;
                    Vec3 c = compMeshes[k].GetV(compMeshes[k].T2[i]) - ctr;
                    v6 += Vec3.Dot(a, Vec3.Cross(b, c));
                }
                compVols[k] = v6 / 6.0;
                totalVol += compVols[k];
            }
            rep.TotalSignedVolume = totalVol;
            if (totalVol <= 0.0)
                rep.AddReason("inverted-orientation", string.Format(CultureInfo.InvariantCulture, "total signed volume {0:G4} <= 0", totalVol));

            if (openEdges == 0 && nonManifoldEdges == 0 && badWindingEdges == 0 && comps.Count > 1) {
                for (int k = 0; k < comps.Count; k++) compBvhs[k] = new RawBvh(compMeshes[k]);
                double contactClear = 1e-6 * Math.Max(1e-300, res.Bounds.Diag);
                for (int k = 0; k < comps.Count; k++) {
                    if (Math.Abs(compVols[k]) == 0.0) {
                        rep.AddReason("zero-volume-component", $"component {k} has zero volume");
                        continue;
                    }
                    // Pick up to 5 interior/non-contact face centroids of component k
                    RawMesh mk = compMeshes[k];
                    int step = Math.Max(1, mk.TriCount / 12);
                    int depth = -1;
                    int tested = 0;
                    for (int i = 0; i < mk.TriCount && tested < 5; i += step) {
                        Vec3 ctr = (1.0 / 3.0) * (mk.GetV(mk.T0[i]) + mk.GetV(mk.T1[i]) + mk.GetV(mk.T2[i]));
                        bool nearOther = false;
                        int dCount = 0;
                        for (int j = 0; j < comps.Count; j++) {
                            if (j == k) continue;
                            if (ctr.X < compMeshes[j].Bounds.MinX - contactClear || ctr.X > compMeshes[j].Bounds.MaxX + contactClear ||
                                ctr.Y < compMeshes[j].Bounds.MinY - contactClear || ctr.Y > compMeshes[j].Bounds.MaxY + contactClear ||
                                ctr.Z < compMeshes[j].Bounds.MinZ - contactClear || ctr.Z > compMeshes[j].Bounds.MaxZ + contactClear)
                                continue;
                            double dist = compBvhs[j].MinDist(ctr);
                            if (dist <= contactClear) { nearOther = true; break; }
                            if (compBvhs[j].IsInside(ctr)) dCount++;
                        }
                        if (nearOther) continue;
                        tested++;
                        if (depth < 0) depth = dCount;
                    }
                    if (depth >= 0) {
                        bool expectPositive = (depth % 2) == 0;
                        if (expectPositive && compVols[k] < 0)
                            rep.AddReason("inverted-component", $"outer comp {k} (depth {depth}) has negative volume");
                        else if (!expectPositive && compVols[k] > 0)
                            rep.AddReason("inverted-cavity", $"cavity comp {k} (depth {depth}) has positive volume");
                    }
                }
            }

            // 5. Exact self-intersection (strict crossing + coplanar positive-area overlap, contact-safe)
            var resBvh = new RawBvh(res);
            if (!skipSelfIntersection) {
                int crossCnt = 0, copCnt = 0;
                const int maxReport = 5;
                resBvh.QuerySelfOverlaps((ti, tj) => {
                    Vec3 p0 = res.GetV(res.T0[ti]), p1 = res.GetV(res.T1[ti]), p2 = res.GetV(res.T2[ti]);
                    Vec3 q0 = res.GetV(res.T0[tj]), q1 = res.GetV(res.T1[tj]), q2 = res.GetV(res.T2[tj]);
                    // Skip exact vertex-ID adjacent pairs when they share an edge or vertex on a valid manifold (can only overlap if coplanar folded)
                    int r = CheckTriPair(p0, p1, p2, q0, q1, q2);
                    if (r == 1) crossCnt++;
                    else if (r == 2) copCnt++;
                }, () => crossCnt + copCnt >= maxReport);
                rep.CrossingPairs = crossCnt;
                rep.CoplanarOverlapPairs = copCnt;
                if (crossCnt > 0) rep.AddReason("self-intersection-crossing", $"{crossCnt} crossing pair(s)");
                if (copCnt > 0) rep.AddReason("self-intersection-coplanar", $"{copCnt} coplanar overlap pair(s)");
            }

            // 6. Surface distance bounds (vertices + centroids + edge midpoints)
            AnalyzeInputClosure(input, out bool inClosed, out var openRimEdges);
            rep.InputClosed = inClosed;
            rep.OpenRimEdges = openRimEdges.Count;
            if ((mode == MeshMiteredOffset.OffsetModes.Outward || mode == MeshMiteredOffset.OffsetModes.Inward) && !inClosed)
                rep.AddReason("open-input-accepted", $"mode {mode} accepted open input with {openRimEdges.Count} rim edges");

            var inBvh = new RawBvh(input);
            SegmentBvh rimBvh = (mode == MeshMiteredOffset.OffsetModes.DoubleSided && !inClosed && openRimEdges.Count > 0)
                ? new SegmentBvh(openRimEdges)
                : null;

            double tolFrac = 0.02;
            double maxAbs = Math.Max(input.Bounds.MaxAbs, res.Bounds.MaxAbs);
            double ulpSlack = 64.0 * maxAbs * DoubleEps;
            double roundTol = Math.Max(1e-4 * distance, ulpSlack);
            double slack = tolFrac * distance + roundTol;
            double minAllowed = Math.Max(0.0, (1.0 - tolFrac) * distance - roundTol);
            double rimCollar = 1.10 * distance + roundTol;

            ZoneIndex zPos = (mode == MeshMiteredOffset.OffsetModes.Outward || mode == MeshMiteredOffset.OffsetModes.DoubleSided)
                ? new ZoneIndex(input, +1.0, distance, miterLimit, slack) : null;
            ZoneIndex zNeg = (mode == MeshMiteredOffset.OffsetModes.Inward || mode == MeshMiteredOffset.OffsetModes.DoubleSided)
                ? new ZoneIndex(input, -1.0, distance, miterLimit, slack) : null;

            bool IsInAllowedZone(Vec3 p, double distToInput)
            {
                if (distToInput <= distance + slack) return true;
                if (zPos != null && zPos.Contains(p)) return true;
                if (zNeg != null && zNeg.Contains(p)) return true;
                return false;
            }

            double minDistSeen = double.PositiveInfinity;
            double maxDistSeen = 0.0;
            int sideViolations = 0;
            void CheckSurfPt(Vec3 p)
            {
                rep.SurfaceSamples++;
                double dist = inBvh.MinDist(p);
                if (!double.IsFinite(dist)) {
                    rep.AddReason("non-finite-dist", "surface distance not finite");
                    return;
                }
                if (dist > maxDistSeen)
                    maxDistSeen = dist;

                if (dist < minAllowed) {
                    if (rimBvh != null && rimBvh.MinDist(p) <= rimCollar) {
                        rep.RimExempted++;
                        return;
                    }
                    if (dist < minDistSeen) {
                        minDistSeen = dist;
                        rep.WorstDistX = p.X; rep.WorstDistY = p.Y; rep.WorstDistZ = p.Z;
                        rep.HasWorstDist = true;
                    }
                    rep.BelowBoundCount++;
                } else {
                    if (dist < minDistSeen)
                        minDistSeen = dist;
                    if (inClosed && (mode == MeshMiteredOffset.OffsetModes.Outward || mode == MeshMiteredOffset.OffsetModes.Inward)) {
                        bool inIn = inBvh.IsInside(p);
                        if (mode == MeshMiteredOffset.OffsetModes.Outward && inIn) sideViolations++;
                        else if (mode == MeshMiteredOffset.OffsetModes.Inward && !inIn) sideViolations++;
                    }
                }

                if (!IsInAllowedZone(p, dist)) {
                    rep.AboveBoundCount++;
                    rep.ZoneViolations++;
                    rep.IsSpike = true;
                    double ratio = dist / distance;
                    if (ratio > rep.MaxZoneFailDistOverD) {
                        rep.MaxZoneFailDistOverD = ratio;
                        rep.WorstDistX = p.X; rep.WorstDistY = p.Y; rep.WorstDistZ = p.Z;
                        rep.HasWorstDist = true;
                        rep.WorstZoneFeature = DescribeNearestFeature(input, inBvh, p);
                    }
                }
            }

            for (int v = 0; v < res.VertCount; v++) {
                if (res.VertUsed[v]) CheckSurfPt(res.GetV(v));
            }
            for (int t = 0; t < res.TriCount; t++) {
                Vec3 a = res.GetV(res.T0[t]), b = res.GetV(res.T1[t]), c = res.GetV(res.T2[t]);
                CheckSurfPt((1.0 / 3.0) * (a + b + c));
                CheckSurfPt(0.5 * (a + b));
                CheckSurfPt(0.5 * (b + c));
                CheckSurfPt(0.5 * (c + a));
            }
            rep.MinSurfDistOverD = double.IsFinite(minDistSeen) ? minDistSeen / distance : double.NaN;
            rep.MaxSurfDistOverD = maxDistSeen / distance;
            if (rep.BelowBoundCount > 0)
                rep.AddReason("dist-below-bound", string.Format(CultureInfo.InvariantCulture, "{0} sample(s), min={1:G4}*d < {2:G4}*d", rep.BelowBoundCount, rep.MinSurfDistOverD, minAllowed / distance));
            if (rep.AboveBoundCount > 0)
                rep.AddReason("zone-above-bound", string.Format(CultureInfo.InvariantCulture, "{0} sample(s), max={1:G4}*d outside allowed zone ({2})", rep.AboveBoundCount, rep.MaxZoneFailDistOverD, rep.WorstZoneFeature));
            if (sideViolations > 0)
                rep.AddReason("wrong-side-surface", $"{sideViolations} surface sample(s) on wrong side of input");

            // 7. Volumetric containment & cavity check using tight local-geometry zone
            void CheckVolPt(Vec3 p)
            {
                rep.VolumeSamples++;
                double distIn = inBvh.MinDist(p);
                bool inIn = inClosed && inBvh.IsInside(p);
                bool inRes = resBvh.IsInside(p);
                double distRim = rimBvh != null ? rimBvh.MinDist(p) : double.PositiveInfinity;
                bool inZone = IsInAllowedZone(p, distIn);

                if (mode == MeshMiteredOffset.OffsetModes.Outward) {
                    if ((inIn || distIn < minAllowed) && !inRes)
                        rep.InsideViolations++;
                    else if (!inIn && !inZone && inRes)
                        rep.OutsideViolations++;
                } else if (mode == MeshMiteredOffset.OffsetModes.Inward) {
                    if ((!inIn || distIn < minAllowed) && inRes)
                        rep.OutsideViolations++;
                    else if (inIn && !inZone && !inRes)
                        rep.InsideViolations++;
                } else { // DoubleSided
                    if (distIn < minAllowed && (inClosed || distRim > rimCollar) && !inRes)
                        rep.InsideViolations++;
                    else if (!inZone && (inClosed || distRim > rimCollar) && inRes)
                        rep.OutsideViolations++;
                }
            }

            // A. Targeted normal probes across every connected component (at least 8 tris/component, up to ~1,500 total)
            var inComps = GetInputComponents(input);
            int globalStride = Math.Max(1, input.TriCount / 1500);
            double[] outMults = { 1.05, 1.5, 3.0 };
            foreach (var comp in inComps) {
                int cStride = Math.Max(1, Math.Min(globalStride, comp.Count / 8));
                for (int i = 0; i < comp.Count; i += cStride) {
                    int t = comp[i];
                    Vec3 a = input.GetV(input.T0[t]), b = input.GetV(input.T1[t]), c = input.GetV(input.T2[t]);
                    Vec3 n = Vec3.Cross(b - a, c - a);
                    double nl = n.Len;
                    if (nl == 0) continue;
                    n = (1.0 / nl) * n;
                    Vec3 ctr = (1.0 / 3.0) * (a + b + c);
                    if (mode == MeshMiteredOffset.OffsetModes.Outward) {
                        CheckVolPt(ctr + (0.5 * distance) * n);
                        for (int m = 0; m < outMults.Length; m++)
                            CheckVolPt(ctr + (outMults[m] * distance) * n);
                    } else if (mode == MeshMiteredOffset.OffsetModes.Inward) {
                        CheckVolPt(ctr - (0.5 * distance) * n);
                        for (int m = 0; m < outMults.Length; m++)
                            CheckVolPt(ctr - (outMults[m] * distance) * n);
                    } else {
                        CheckVolPt(ctr + (0.5 * distance) * n);
                        CheckVolPt(ctr - (0.5 * distance) * n);
                        for (int m = 0; m < outMults.Length; m++) {
                            CheckVolPt(ctr + (outMults[m] * distance) * n);
                            CheckVolPt(ctr - (outMults[m] * distance) * n);
                        }
                    }
                }
            }

            // B. Stratified Halton probes in input.Bounds (2048) and expanded result.Bounds (2048)
            Box3 expRes = res.Bounds.Expanded(2.0 * distance);
            for (int i = 1; i <= 2048; i++) {
                double fx = Halton(i, 2), fy = Halton(i, 3), fz = Halton(i, 5);
                CheckVolPt(new Vec3(
                    input.Bounds.MinX + fx * (input.Bounds.MaxX - input.Bounds.MinX),
                    input.Bounds.MinY + fy * (input.Bounds.MaxY - input.Bounds.MinY),
                    input.Bounds.MinZ + fz * (input.Bounds.MaxZ - input.Bounds.MinZ)));
            }
            for (int i = 2049; i <= 4096; i++) {
                double fx = Halton(i, 2), fy = Halton(i, 3), fz = Halton(i, 5);
                CheckVolPt(new Vec3(
                    expRes.MinX + fx * (expRes.MaxX - expRes.MinX),
                    expRes.MinY + fy * (expRes.MaxY - expRes.MinY),
                    expRes.MinZ + fz * (expRes.MaxZ - expRes.MinZ)));
            }

            if (rep.InsideViolations > 0)
                rep.AddReason("containment-missing", $"{rep.InsideViolations} must-be-inside violation(s)");
            if (rep.OutsideViolations > 0)
                rep.AddReason("containment-extra", $"{rep.OutsideViolations} must-be-outside violation(s)");

            return rep;
        }
    }
}
