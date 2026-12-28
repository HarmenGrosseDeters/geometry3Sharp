using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Numerics;
using System.Threading;
using g3;

namespace gs
{
    public partial class SolidBooleanPipeline
    {
        /// <summary>
        /// Non-mutating O(V + T) welded-edge diagnosis of a single mesh.
        /// Uses a direct DMesh3 edge fast path for clean closed manifold meshes and an open-addressing welded-edge
        /// scan (plus degree-2 manifold orientation BFS only when disagreeing edges exist) for open, unwelded, or
        /// flipped inputs. Deterministic and invariant across <c>Similarity.All()</c>.
        /// </summary>
        internal static SolidBooleanInputDiagnosis DiagnoseInput(DMesh3 mesh, int index)
        {
            if (mesh == null)
                return new SolidBooleanInputDiagnosis { Index = index, IsNull = true, Finite = false };

            var d = new SolidBooleanInputDiagnosis {
                Index = index,
                VertexCount = mesh.VertexCount,
                TriangleCount = mesh.TriangleCount,
                Finite = true
            };

            long workSteps = 0;
            int maxV = mesh.MaxVertexID;
            int maxT = mesh.MaxTriangleID;
            int tCount = mesh.TriangleCount;

            // Pass 1+2: single vertex pass checking finiteness of all vertices (matching ExactMeshBoolean.all_finite)
            // and accumulating bounds / coordinate range over triangle-referenced vertices (GetVtxEdgeCount > 0).
            const double RoundingRangeMin = 6.2230152778611417e-61;   // 2^-200 (MeshRoundingRepair)
            const double RoundingRangeMax = 1.6069380442589903e60;    // 2^200  (MeshRoundingRepair)
            const double MinNormalDouble = 2.2250738585072014e-308;   // 2^-1022

            double minX = double.PositiveInfinity, minY = double.PositiveInfinity, minZ = double.PositiveInfinity;
            double maxX = double.NegativeInfinity, maxY = double.NegativeInfinity, maxZ = double.NegativeInfinity;
            double maxAbs = 0;
            double minPos = double.PositiveInfinity;
            bool hasSubnormal = false;

            for (int vid = 0; vid < maxV; ++vid) {
                if (!mesh.IsVertex(vid))
                    continue;
                workSteps++;
                Vector3d p = mesh.GetVertex(vid);
                if (!IsFinite(p.x) || !IsFinite(p.y) || !IsFinite(p.z)) {
                    d.Finite = false;
                    d.NonFiniteVertexId = vid;
                    d.WorkSteps = workSteps;
                    return d;
                }
                if (tCount == 0 || mesh.GetVtxEdgeCount(vid) == 0)
                    continue;
                if (p.x < minX) minX = p.x; if (p.x > maxX) maxX = p.x;
                if (p.y < minY) minY = p.y; if (p.y > maxY) maxY = p.y;
                if (p.z < minZ) minZ = p.z; if (p.z > maxZ) maxZ = p.z;
                double ax = Math.Abs(p.x), ay = Math.Abs(p.y), az = Math.Abs(p.z);
                if (ax > 0) {
                    if (ax < MinNormalDouble) hasSubnormal = true;
                    if (ax < minPos) minPos = ax;
                    if (ax > maxAbs) maxAbs = ax;
                }
                if (ay > 0) {
                    if (ay < MinNormalDouble) hasSubnormal = true;
                    if (ay < minPos) minPos = ay;
                    if (ay > maxAbs) maxAbs = ay;
                }
                if (az > 0) {
                    if (az < MinNormalDouble) hasSubnormal = true;
                    if (az < minPos) minPos = az;
                    if (az > maxAbs) maxAbs = az;
                }
            }

            if (tCount == 0) {
                d.Closed = true;
                d.ClosedIgnoringOrientation = true;
                d.WorkSteps = workSteps;
                return d;
            }

            d.MaxAbsCoordinate = maxAbs;
            d.MinPositiveCoordinate = double.IsPositiveInfinity(minPos) ? 0 : minPos;
            d.HasSubnormalCoordinates = hasSubnormal;
            d.OutsideRoundingRange = hasSubnormal || (maxAbs > 0 && (maxAbs < RoundingRangeMin || maxAbs > RoundingRangeMax));

            bool hasSubWitness = false;
            Vector3d subWitness = Vector3d.Zero;
            bool hasMaxWitness = false;
            Vector3d maxWitness = Vector3d.Zero;
            if (d.OutsideRoundingRange) {
                for (int tid = 0; tid < maxT; ++tid) {
                    if (!mesh.IsTriangle(tid))
                        continue;
                    Index3i tv = mesh.GetTriangle(tid);
                    for (int k = 0; k < 3; ++k) {
                        Vector3d p = mesh.GetVertex(k == 0 ? tv.a : (k == 1 ? tv.b : tv.c));
                        double ax = Math.Abs(p.x), ay = Math.Abs(p.y), az = Math.Abs(p.z);
                        if (!hasSubWitness && ((ax > 0 && ax < MinNormalDouble) || (ay > 0 && ay < MinNormalDouble) || (az > 0 && az < MinNormalDouble))) {
                            hasSubWitness = true;
                            subWitness = p;
                        }
                        if (!hasMaxWitness && (ax == maxAbs || ay == maxAbs || az == maxAbs)) {
                            hasMaxWitness = true;
                            maxWitness = p;
                        }
                    }
                    if ((!hasSubnormal || hasSubWitness) && hasMaxWitness)
                        break;
                }
            }

            double cx = 0.5 * minX + 0.5 * maxX, cy = 0.5 * minY + 0.5 * maxY, cz = 0.5 * minZ + 0.5 * maxZ;
            double hx = 0.5 * maxX - 0.5 * minX, hy = 0.5 * maxY - 0.5 * minY, hz = 0.5 * maxZ - 0.5 * minZ;
            double halfSpan = Math.Max(hx, Math.Max(hy, hz));
            int shift = halfSpan > 0 ? -CeilLog2(halfSpan) - 1 : 0;
            bool directSub = IsFinite(maxX - minX) && IsFinite(maxY - minY) && IsFinite(maxZ - minZ);
            // Exact power-of-two multiplier (bit-identical to ExactPoint3.ScaleB for normal exponents)
            double scale = (shift >= -1020 && shift <= 1020) ? ExactPoint3.ScaleB(1.0, shift) : 0;
            double scx = ExactPoint3.ScaleB(cx, shift), scy = ExactPoint3.ScaleB(cy, shift), scz = ExactPoint3.ScaleB(cz, shift);

            if (halfSpan > 0) {
                double shx = ExactPoint3.ScaleB(hx, shift), shy = ExactPoint3.ScaleB(hy, shift), shz = ExactPoint3.ScaleB(hz, shift);
                d.BoundingExtent = ExactPoint3.ScaleB(2.0 * Math.Sqrt(shx * shx + shy * shy + shz * shz), -shift);
            }

            // Pass 3: signed volume and surface area in the centered, power-of-two scaled frame
            int firstTid = -1;
            double vol6Norm = 0;
            double area2Norm = 0;
            if (directSub && scale > 0) {
                for (int tid = 0; tid < maxT; ++tid) {
                    if (!mesh.IsTriangle(tid))
                        continue;
                    workSteps++;
                    if (firstTid < 0)
                        firstTid = tid;
                    Index3i tv = mesh.GetTriangle(tid);
                    Vector3d a = mesh.GetVertex(tv.a), b = mesh.GetVertex(tv.b), c = mesh.GetVertex(tv.c);
                    double ax = (a.x - cx) * scale, ay = (a.y - cy) * scale, az = (a.z - cz) * scale;
                    double bx = (b.x - cx) * scale, by = (b.y - cy) * scale, bz = (b.z - cz) * scale;
                    double cxv = (c.x - cx) * scale, cyv = (c.y - cy) * scale, czv = (c.z - cz) * scale;
                    double e1x = bx - ax, e1y = by - ay, e1z = bz - az;
                    double e2x = cxv - ax, e2y = cyv - ay, e2z = czv - az;
                    double nx = e1y * e2z - e1z * e2y;
                    double ny = e1z * e2x - e1x * e2z;
                    double nz = e1x * e2y - e1y * e2x;
                    area2Norm += Math.Sqrt(nx * nx + ny * ny + nz * nz);
                    vol6Norm += ax * nx + ay * ny + az * nz;
                }
            } else {
                for (int tid = 0; tid < maxT; ++tid) {
                    if (!mesh.IsTriangle(tid))
                        continue;
                    workSteps++;
                    if (firstTid < 0)
                        firstTid = tid;
                    Index3i tv = mesh.GetTriangle(tid);
                    Vector3d a = mesh.GetVertex(tv.a), b = mesh.GetVertex(tv.b), c = mesh.GetVertex(tv.c);
                    double ax, ay, az, bx, by, bz, cxv, cyv, czv;
                    if (directSub) {
                        ax = ExactPoint3.ScaleB(a.x - cx, shift); ay = ExactPoint3.ScaleB(a.y - cy, shift); az = ExactPoint3.ScaleB(a.z - cz, shift);
                        bx = ExactPoint3.ScaleB(b.x - cx, shift); by = ExactPoint3.ScaleB(b.y - cy, shift); bz = ExactPoint3.ScaleB(b.z - cz, shift);
                        cxv = ExactPoint3.ScaleB(c.x - cx, shift); cyv = ExactPoint3.ScaleB(c.y - cy, shift); czv = ExactPoint3.ScaleB(c.z - cz, shift);
                    } else {
                        ax = ExactPoint3.ScaleB(a.x, shift) - scx; ay = ExactPoint3.ScaleB(a.y, shift) - scy; az = ExactPoint3.ScaleB(a.z, shift) - scz;
                        bx = ExactPoint3.ScaleB(b.x, shift) - scx; by = ExactPoint3.ScaleB(b.y, shift) - scy; bz = ExactPoint3.ScaleB(b.z, shift) - scz;
                        cxv = ExactPoint3.ScaleB(c.x, shift) - scx; cyv = ExactPoint3.ScaleB(c.y, shift) - scy; czv = ExactPoint3.ScaleB(c.z, shift) - scz;
                    }
                    double e1x = bx - ax, e1y = by - ay, e1z = bz - az;
                    double e2x = cxv - ax, e2y = cyv - ay, e2z = czv - az;
                    double nx = e1y * e2z - e1z * e2y;
                    double ny = e1z * e2x - e1x * e2z;
                    double nz = e1x * e2y - e1y * e2x;
                    area2Norm += Math.Sqrt(nx * nx + ny * ny + nz * nz);
                    vol6Norm += ax * nx + ay * ny + az * nz;
                }
            }
            d.SurfaceArea = ExactPoint3.ScaleB(0.5 * area2Norm, -2 * shift);
            d.SignedVolume = ExactPoint3.ScaleB(vol6Norm / 6.0, -3 * shift);

            // Pass 4: Fast path for clean closed consistently-oriented welded meshes (O(E), skips vertex/edge welding!)
            bool fastClosedConsistent = true;
            int maxE = mesh.MaxEdgeID;
            for (int eid = 0; eid < maxE; ++eid) {
                if (!mesh.IsEdge(eid))
                    continue;
                workSteps++;
                Index2i et = mesh.GetEdgeT(eid);
                if (et.b == DMesh3.InvalidID) { fastClosedConsistent = false; break; }
                Index2i ev = mesh.GetEdgeV(eid);
                if (triRuns(mesh.GetTriangle(et.a), ev.a, ev.b) == triRuns(mesh.GetTriangle(et.b), ev.a, ev.b)) {
                    fastClosedConsistent = false;
                    break;
                }
            }

            double bndLenNorm = 0;
            bool hasBndWitness = false;
            Vector3d bndWitness = Vector3d.Zero;
            bool hasFlipWitness = false;
            Vector3d flipWitness = Vector3d.Zero;
            bool anyNonOrientable = false;

            if (fastClosedConsistent) {
                d.Closed = true;
                d.ClosedIgnoringOrientation = true;
            } else {
                // General O(V + T) open-addressing welded-vertex & welded-edge scan (handles unwelded STL soups, holes, sheets, flipped faces)
                const int MaxPow2 = 1 << 30;
                var pos = new int[maxV];
                var xs = new double[maxV];
                var ys = new double[maxV];
                var zs = new double[maxV];
                long needV = 2L * mesh.VertexCount;
                if (needV > MaxPow2)
                    throw new InvalidOperationException("Mesh vertex count exceeds DiagnoseInput open-addressing table capacity.");
                int vCap = 16;
                while (vCap < needV)
                    vCap <<= 1;
                int vMask = vCap - 1;
                var vTable = new int[vCap];     // original vid + 1; 0 = empty
                var weldedCoords = new Vector3d[mesh.VertexCount];
                int numWelded = 0;

                foreach (int vid in mesh.VertexIndices()) {
                    Vector3d v = mesh.GetVertex(vid);
                    double vx = v.x == 0 ? 0 : v.x, vy = v.y == 0 ? 0 : v.y, vz = v.z == 0 ? 0 : v.z;
                    xs[vid] = vx; ys[vid] = vy; zs[vid] = vz;
                    long hxBits = BitConverter.DoubleToInt64Bits(vx);
                    long hyBits = BitConverter.DoubleToInt64Bits(vy);
                    long hzBits = BitConverter.DoubleToInt64Bits(vz);
                    ulong h = (ulong)hxBits * 11400714819323198485UL ^ (ulong)hyBits * 14029467366897019727UL ^ (ulong)hzBits * 1609587929392839161UL;
                    int slot = (int)((h ^ (h >> 33)) & (ulong)vMask);
                    while (true) {
                        workSteps++;
                        int existing = vTable[slot] - 1;
                        if (existing < 0) {
                            vTable[slot] = vid + 1;
                            pos[vid] = numWelded;
                            weldedCoords[numWelded] = new Vector3d(vx, vy, vz);
                            numWelded++;
                            break;
                        }
                        if (xs[existing] == vx && ys[existing] == vy && zs[existing] == vz) {
                            pos[vid] = pos[existing];
                            break;
                        }
                        slot = (slot + 1) & vMask;
                    }
                }

                // Compact triangle list (ascending tid) + open-addressing undirected welded edge table (<= 50% load factor even on disjoint soups)
                var wTris = new Index3i[tCount];
                var triIds = new int[tCount];
                long needSlots = 6L * tCount;
                if (needSlots > MaxPow2)
                    throw new InvalidOperationException("Mesh triangle count exceeds DiagnoseInput open-addressing edge table capacity.");
                int eCap = 16;
                while (eCap < needSlots)
                    eCap <<= 1;
                int eMask = eCap - 1;
                var eKeys = new long[eCap];         // (((long)u << 32) | (uint)v) + 1; 0 = empty
                var eCount = new int[eCap];
                var eDirSum = new int[eCap];
                var eTri0 = new int[eCap];
                var eTri1 = new int[eCap];
                var eFirstTriEdge = new int[eCap];  // compact ti * 3 + localEdge (for Similarity-invariant witness selection)

                int ti = 0;
                foreach (int tid in mesh.TriangleIndices()) {
                    Index3i tv = mesh.GetTriangle(tid);
                    int wa = pos[tv.a], wb = pos[tv.b], wc = pos[tv.c];
                    wTris[ti] = new Index3i(wa, wb, wc);
                    triIds[ti] = tid;
                    for (int k = 0; k < 3; ++k) {
                        int a = k == 0 ? wa : (k == 1 ? wb : wc);
                        int b = k == 0 ? wb : (k == 1 ? wc : wa);
                        if (a == b)
                            continue;
                        bool fwd = a < b;
                        int u = fwd ? a : b;
                        int v = fwd ? b : a;
                        long key = (((long)u << 32) | (uint)v) + 1L;
                        ulong kh = (ulong)key * 11400714819323198485UL;
                        int slot = (int)((kh ^ (kh >> 32)) & (ulong)eMask);
                        while (true) {
                            workSteps++;
                            long cur = eKeys[slot];
                            if (cur == 0) {
                                eKeys[slot] = key;
                                eCount[slot] = 1;
                                eDirSum[slot] = fwd ? 1 : -1;
                                eTri0[slot] = ti;
                                eTri1[slot] = -1;
                                eFirstTriEdge[slot] = ti * 3 + k;
                                break;
                            }
                            if (cur == key) {
                                int cnt = ++eCount[slot];
                                eDirSum[slot] += fwd ? 1 : -1;
                                if (cnt == 2)
                                    eTri1[slot] = ti;
                                break;
                            }
                            slot = (slot + 1) & eMask;
                        }
                    }
                    ti++;
                }

                bool allBalanced = true;
                bool allEven = true;
                bool anyDisagreeingDeg2 = false;
                int bndEdges = 0;
                int bestBndOrder = int.MaxValue;
                int bestFlipOrder = int.MaxValue;
                int[] bndParent = null;
                int bndLoops = 0;

                for (int slot = 0; slot < eCap; ++slot) {
                    long key = eKeys[slot];
                    if (key == 0)
                        continue;
                    workSteps++;
                    int cnt = eCount[slot];
                    int dir = eDirSum[slot];
                    if (dir != 0)
                        allBalanced = false;
                    long raw = key - 1L;
                    int u = (int)(raw >> 32);
                    int v = (int)(raw & 0xFFFFFFFFL);
                    if ((cnt & 1) != 0) {
                        allEven = false;
                        bndEdges++;
                        Vector3d pu = weldedCoords[u], pv = weldedCoords[v];
                        double dx, dy, dz;
                        if (directSub) {
                            dx = ExactPoint3.ScaleB(pv.x - pu.x, shift);
                            dy = ExactPoint3.ScaleB(pv.y - pu.y, shift);
                            dz = ExactPoint3.ScaleB(pv.z - pu.z, shift);
                        } else {
                            dx = ExactPoint3.ScaleB(pv.x, shift) - ExactPoint3.ScaleB(pu.x, shift);
                            dy = ExactPoint3.ScaleB(pv.y, shift) - ExactPoint3.ScaleB(pu.y, shift);
                            dz = ExactPoint3.ScaleB(pv.z, shift) - ExactPoint3.ScaleB(pu.z, shift);
                        }
                        bndLenNorm += Math.Sqrt(dx * dx + dy * dy + dz * dz);
                        if (bndParent == null) {
                            bndParent = new int[numWelded];
                            for (int i = 0; i < numWelded; ++i)
                                bndParent[i] = -1;
                        }
                        if (bndParent[u] < 0) { bndParent[u] = u; bndLoops++; }
                        if (bndParent[v] < 0) { bndParent[v] = v; bndLoops++; }
                        int ru = ufFind(bndParent, u), rv = ufFind(bndParent, v);
                        if (ru != rv) {
                            bndParent[ru] = rv;
                            bndLoops--;
                        }
                        int order = eFirstTriEdge[slot];
                        if (order < bestBndOrder) {
                            bestBndOrder = order;
                            hasBndWitness = true;
                            bndWitness = new Vector3d(0.5 * pu.x + 0.5 * pv.x, 0.5 * pu.y + 0.5 * pv.y, 0.5 * pu.z + 0.5 * pv.z);
                        }
                    } else if (cnt == 2 && dir != 0) {
                        anyDisagreeingDeg2 = true;
                        int order = eFirstTriEdge[slot];
                        if (order < bestFlipOrder) {
                            bestFlipOrder = order;
                            hasFlipWitness = true;
                            Vector3d pu = weldedCoords[u], pv = weldedCoords[v];
                            flipWitness = new Vector3d(0.5 * pu.x + 0.5 * pv.x, 0.5 * pu.y + 0.5 * pv.y, 0.5 * pu.z + 0.5 * pv.z);
                        }
                    }
                }

                d.Closed = allBalanced;
                d.ClosedIgnoringOrientation = allEven;
                d.BoundaryEdgeCount = bndEdges;
                d.BoundaryLoopCount = bndLoops;
                d.BoundaryLength = bndEdges > 0 ? ExactPoint3.ScaleB(bndLenNorm, -shift) : 0;
                d.BoundaryLengthRatio = (bndLenNorm > 0 && area2Norm > 0) ? (bndLenNorm / Math.Sqrt(0.5 * area2Norm)) : 0;

                if (anyDisagreeingDeg2) {
                    // Linear O(T) degree-2 manifold component BFS (mirrors ExactMeshBoolean.oriented without mutating input)
                    var adjTri = new int[3 * tCount];
                    var adjFlip = new bool[3 * tCount];
                    for (int i = 0; i < adjTri.Length; ++i)
                        adjTri[i] = -1;
                    var adjDeg = new byte[tCount];

                    for (int slot = 0; slot < eCap; ++slot) {
                        if (eKeys[slot] == 0 || eCount[slot] != 2)
                            continue;
                        int t0 = eTri0[slot], t1 = eTri1[slot];
                        if (t0 == t1 || t1 < 0)
                            continue;
                        bool flip = eDirSum[slot] != 0;
                        int d0 = adjDeg[t0];
                        if (d0 < 3) {
                            adjTri[3 * t0 + d0] = t1;
                            adjFlip[3 * t0 + d0] = flip;
                            adjDeg[t0] = (byte)(d0 + 1);
                        }
                        int d1 = adjDeg[t1];
                        if (d1 < 3) {
                            adjTri[3 * t1 + d1] = t0;
                            adjFlip[3 * t1 + d1] = flip;
                            adjDeg[t1] = (byte)(d1 + 1);
                        }
                    }

                    // Per-triangle normalized area for area-majority side selection
                    var triAreaNorm = new double[tCount];
                    for (int i = 0; i < tCount; ++i) {
                        Index3i wt = wTris[i];
                        Vector3d a = weldedCoords[wt.a], b = weldedCoords[wt.b], c = weldedCoords[wt.c];
                        double e1x, e1y, e1z, e2x, e2y, e2z;
                        if (directSub) {
                            e1x = ExactPoint3.ScaleB(b.x - a.x, shift); e1y = ExactPoint3.ScaleB(b.y - a.y, shift); e1z = ExactPoint3.ScaleB(b.z - a.z, shift);
                            e2x = ExactPoint3.ScaleB(c.x - a.x, shift); e2y = ExactPoint3.ScaleB(c.y - a.y, shift); e2z = ExactPoint3.ScaleB(c.z - a.z, shift);
                        } else {
                            double ax = ExactPoint3.ScaleB(a.x, shift), ay = ExactPoint3.ScaleB(a.y, shift), az = ExactPoint3.ScaleB(a.z, shift);
                            e1x = ExactPoint3.ScaleB(b.x, shift) - ax; e1y = ExactPoint3.ScaleB(b.y, shift) - ay; e1z = ExactPoint3.ScaleB(b.z, shift) - az;
                            e2x = ExactPoint3.ScaleB(c.x, shift) - ax; e2y = ExactPoint3.ScaleB(c.y, shift) - ay; e2z = ExactPoint3.ScaleB(c.z, shift) - az;
                        }
                        double nx = e1y * e2z - e1z * e2y;
                        double ny = e1z * e2x - e1x * e2z;
                        double nz = e1x * e2y - e1y * e2x;
                        triAreaNorm[i] = Math.Sqrt(nx * nx + ny * ny + nz * nz);
                    }

                    var side = new sbyte[tCount];
                    var queue = new int[tCount];
                    int totalFlips = 0;
                    for (int seed = 0; seed < tCount; ++seed) {
                        if (side[seed] != 0)
                            continue;
                        int qh = 0, qt = 0;
                        bool orientable = true;
                        side[seed] = 1;
                        queue[qt++] = seed;
                        double areaPos = 0, areaNeg = 0;
                        int cntPos = 0, cntNeg = 0;
                        while (qh < qt) {
                            workSteps++;
                            int cur = queue[qh++];
                            sbyte s = side[cur];
                            if (s > 0) { areaPos += triAreaNorm[cur]; cntPos++; }
                            else { areaNeg += triAreaNorm[cur]; cntNeg++; }
                            int deg = adjDeg[cur];
                            int baseIdx = 3 * cur;
                            for (int e = 0; e < deg; ++e) {
                                int nb = adjTri[baseIdx + e];
                                sbyte expected = adjFlip[baseIdx + e] ? (sbyte)(-s) : s;
                                if (side[nb] == 0) {
                                    side[nb] = expected;
                                    queue[qt++] = nb;
                                } else if (side[nb] != expected) {
                                    orientable = false;
                                }
                            }
                        }
                        if (!orientable) {
                            anyNonOrientable = true;
                            continue;
                        }
                        if (cntNeg > 0) {
                            // Match ExactMeshBoolean.oriented tie margin so equal-area splits are rotation-invariant
                            bool invert = areaNeg - areaPos > 1e-9 * (areaNeg + areaPos);
                            totalFlips += invert ? cntPos : cntNeg;
                        }
                    }
                    if (anyNonOrientable) {
                        d.ClosedIgnoringOrientation = false;
                        d.InconsistentOrientationFlipCount = 0;
                    } else {
                        d.InconsistentOrientationFlipCount = totalFlips;
                    }
                }
                d.HasInconsistentOrientation = d.ClosedIgnoringOrientation && !d.Closed;
            }

            // Inside-out check for closed meshes via ExactPredicates.VolumeSign (certified filter + exact BigInteger fallback)
            if (d.Closed && tCount > 0)
                d.IsInsideOut = exactVolumeSignOf(mesh, ref workSteps) < 0;

            // Overflow/underflow-safe volume thickness 2*|V|/A in the normalized frame (reused for ThinInputs parity)
            double volThickness = area2Norm > 0 ? ExactPoint3.ScaleB(2.0 * Math.Abs(vol6Norm / 6.0) / (0.5 * area2Norm), -shift) : 0;
            d.VolumeThickness = volThickness;

            // Estimated thickness (2*|V|/A for closed, width 2*A/L for open; computed in normalized frame for bit-exact 2^k scaling)
            if (d.Closed) {
                d.EstimatedThickness = volThickness;
            } else if (bndLenNorm > 0) {
                d.EstimatedThickness = ExactPoint3.ScaleB(2.0 * (0.5 * area2Norm) / bndLenNorm, -shift);
            } else {
                d.EstimatedThickness = volThickness;
            }

            // Deterministic, Similarity-invariant 3D witness point
            if (hasBndWitness && IsFiniteVec(bndWitness)) {
                d.HasWitnessPoint = true;
                d.WitnessPoint = bndWitness;
            } else if ((d.HasInconsistentOrientation || anyNonOrientable) && hasFlipWitness && IsFiniteVec(flipWitness)) {
                d.HasWitnessPoint = true;
                d.WitnessPoint = flipWitness;
            } else if (d.IsInsideOut && firstTid >= 0) {
                Index3i tv = mesh.GetTriangle(firstTid);
                Vector3d a = mesh.GetVertex(tv.a), b = mesh.GetVertex(tv.b), c = mesh.GetVertex(tv.c);
                Vector3d w = directSub
                    ? new Vector3d(a.x + (b.x - a.x) / 3.0 + (c.x - a.x) / 3.0,
                                   a.y + (b.y - a.y) / 3.0 + (c.y - a.y) / 3.0,
                                   a.z + (b.z - a.z) / 3.0 + (c.z - a.z) / 3.0)
                    : new Vector3d(a.x / 3.0 + b.x / 3.0 + c.x / 3.0,
                                   a.y / 3.0 + b.y / 3.0 + c.y / 3.0,
                                   a.z / 3.0 + b.z / 3.0 + c.z / 3.0);
                if (IsFiniteVec(w)) {
                    d.HasWitnessPoint = true;
                    d.WitnessPoint = w;
                }
            } else if (d.OutsideRoundingRange && (hasSubWitness || hasMaxWitness)) {
                Vector3d w = hasSubWitness ? subWitness : maxWitness;
                if (IsFiniteVec(w)) {
                    d.HasWitnessPoint = true;
                    d.WitnessPoint = w;
                }
            }

            d.WorkSteps = workSteps;
            return d;
        }

        void ensureInputDiagnostics()
        {
            if (Report.InputDiagnostics.Count > 0 || Inputs == null)
                return;
            for (int i = 0; i < Inputs.Count; ++i)
                Report.InputDiagnostics.Add(DiagnoseInput(Inputs[i], i));
        }

        static SolidBooleanRemediation makeRemediation(string actionId, RemediationRiskClass risk, bool requiresIntent, int targetInput, string assumption,
            Dictionary<string, string> delta = null, Dictionary<string, double> metrics = null, bool hasWitness = false, Vector3d witness = default(Vector3d))
        {
            return new SolidBooleanRemediation {
                ActionId = actionId,
                Risk = risk,
                RequiresIntentConfirmation = requiresIntent,
                TargetInput = targetInput,
                ParameterDelta = delta ?? new Dictionary<string, string>(),
                Assumption = assumption ?? "",
                Metrics = metrics ?? new Dictionary<string, double>(),
                HasWitnessPoint = hasWitness && IsFiniteVec(witness),
                WitnessPoint = (hasWitness && IsFiniteVec(witness)) ? witness : Vector3d.Zero
            };
        }

        void populateRemediations()
        {
            var inv = System.Globalization.CultureInfo.InvariantCulture;
            var list = new List<SolidBooleanRemediation>();
            Report.Remediations = list;

            if (Status != PipelineStatus.Success) {
                switch (Status) {
                    case PipelineStatus.InvalidInput:
                        if (nonFiniteInputIndex >= 0) {
                            list.Add(makeRemediation("fix_non_finite_coordinates", RemediationRiskClass.InspectOnly, false, nonFiniteInputIndex,
                                "Input mesh contains NaN or Infinity vertex coordinates; replace or remove non-finite vertices before running the boolean.",
                                metrics: new Dictionary<string, double> { { "vertex_id", nonFiniteVertexId } }));
                        } else if (invalidOptionTag == "multiple_reduction_criteria") {
                            list.Add(makeRemediation("use_single_reduction_criterion", RemediationRiskClass.GeometryPreserving, false, -1,
                                "Specify at most one reduction criterion (clear the conflicting reduction fields).",
                                delta: new Dictionary<string, string> {
                                    { "TargetTriangleCount", "0" },
                                    { "TargetFraction", "0" },
                                    { "MinEdgeLength", "0" },
                                    { "MaxQuadricError", "0" }
                                }));
                        } else if (invalidOptionTag == "pair_contacts_two_sided") {
                            list.Add(makeRemediation("disable_two_sided_deviation_for_pair_contacts", RemediationRiskClass.GeometryPreserving, false, -1,
                                "Use one-sided MaxDeviation so PairContacts can collapse contact lines together.",
                                delta: new Dictionary<string, string> { { "MaxDeviationTwoSided", "false" } }));
                            list.Add(makeRemediation("disable_pair_contacts", RemediationRiskClass.GeometryPreserving, false, -1,
                                "Keep MaxDeviationTwoSided by switching PairContacts and PairContactsMode off.",
                                delta: new Dictionary<string, string> { { "PairContacts", "false" }, { "PairContactsMode", "Off" } }));
                        } else if (invalidOptionTag == "no_inputs" || invalidOptionTag == "null_input") {
                            list.Add(makeRemediation("provide_valid_inputs", RemediationRiskClass.InspectOnly, false, invalidInputSlot,
                                "Provide a non-empty list of non-null DMesh3 inputs."));
                        } else {
                            list.Add(makeRemediation("fix_invalid_parameter", RemediationRiskClass.InspectOnly, false, invalidInputSlot,
                                "Fix the invalid pipeline option (" + (string.IsNullOrEmpty(Error) ? invalidOptionTag : Error) + ")."));
                        }
                        break;

                    case PipelineStatus.OpenInput: {
                        ensureInputDiagnostics();
                        var openTargets = new List<SolidBooleanInputDiagnosis>();
                        for (int i = 0; i < Report.InputDiagnostics.Count; ++i) {
                            SolidBooleanInputDiagnosis diag = Report.InputDiagnostics[i];
                            if (!diag.IsNull && !diag.Closed && !statedSheet(i)
                                && !(Orientation != ExactMeshBoolean.OrientationModes.Refuse && diag.ClosedIgnoringOrientation))
                                openTargets.Add(diag);
                        }
                        if (openTargets.Count == 0 && lastOpenRepairFailedInput >= 0 && lastOpenRepairFailedInput < Report.InputDiagnostics.Count)
                            openTargets.Add(Report.InputDiagnostics[lastOpenRepairFailedInput]);

                        if (openTargets.Count == 0) {
                            list.Add(makeRemediation("inspect_open_boundary", RemediationRiskClass.InspectOnly, false, -1,
                                "Inspect and close open boundary loops on the input mesh before running the boolean."));
                        } else {
                            foreach (SolidBooleanInputDiagnosis diag in openTargets) {
                                var m = new Dictionary<string, double> {
                                    { "boundary_edges", diag.BoundaryEdgeCount },
                                    { "boundary_loops", diag.BoundaryLoopCount }
                                };
                                if (IsFinite(diag.BoundaryLength))
                                    m["boundary_length"] = diag.BoundaryLength;
                                if (IsFinite(diag.BoundaryLengthRatio))
                                    m["boundary_length_ratio"] = diag.BoundaryLengthRatio;
                                if (Operation == ExactMeshBoolean.Operations.Difference && diag.Index > 0) {
                                    list.Add(makeRemediation("set_input_role_sheet", RemediationRiskClass.IntentDependent, true, diag.Index,
                                        "Treat open tool input " + diag.Index + " as an oriented cutting surface (ExactMeshBoolean.InputRole.Sheet) for Difference.",
                                        delta: new Dictionary<string, string> { { "InputRoles", "Sheet" } },
                                        metrics: m, hasWitness: diag.HasWitnessPoint, witness: diag.WitnessPoint));
                                }
                                if (InputRepair != InputRepairModes.AutoRepair) {
                                    list.Add(makeRemediation("set_input_repair_auto", RemediationRiskClass.IntentDependent, true, diag.Index,
                                        "Assume input " + diag.Index + " is a solid with small holes and close it on a copy via MeshAutoRepair.",
                                        delta: new Dictionary<string, string> { { "InputRepair", "AutoRepair" } },
                                        metrics: m, hasWitness: diag.HasWitnessPoint, witness: diag.WitnessPoint));
                                }
                                if (InputRepair != InputRepairModes.AutoRepairThenRobust) {
                                    list.Add(makeRemediation("set_input_repair_robust", RemediationRiskClass.IntentDependent, true, diag.Index,
                                        "Assume input " + diag.Index + " is a damaged solid and allow MeshAutoRepair followed by MeshRobustRepair fallback.",
                                        delta: new Dictionary<string, string> { { "InputRepair", "AutoRepairThenRobust" } },
                                        metrics: m, hasWitness: diag.HasWitnessPoint, witness: diag.WitnessPoint));
                                }
                                if (InputRepair != InputRepairModes.ThickenOpenSheet) {
                                    list.Add(makeRemediation("thicken_open_sheet", RemediationRiskClass.IntentDependent, true, diag.Index,
                                        "Assume input " + diag.Index + " is a thin sheet-metal/CAD shell and thicken it into a closed double-sided mitered solid.",
                                        delta: new Dictionary<string, string> { { "InputRepair", "ThickenOpenSheet" } },
                                        metrics: m, hasWitness: diag.HasWitnessPoint, witness: diag.WitnessPoint));
                                }
                                if (InputRepair != InputRepairModes.Refuse) {
                                    list.Add(makeRemediation("inspect_open_boundary", RemediationRiskClass.InspectOnly, false, diag.Index,
                                        "Configured repair (" + InputRepair + ") could not produce a valid closed solid for input " + diag.Index + "; inspect or close the open boundary explicitly.",
                                        metrics: m, hasWitness: diag.HasWitnessPoint, witness: diag.WitnessPoint));
                                }
                            }
                        }
                        break;
                    }

                    case PipelineStatus.InconsistentOrientation: {
                        ensureInputDiagnostics();
                        SolidBooleanInputDiagnosis target = null;
                        for (int i = 0; i < Report.InputDiagnostics.Count; ++i) {
                            SolidBooleanInputDiagnosis diag = Report.InputDiagnostics[i];
                            if (diag.HasInconsistentOrientation || diag.InconsistentOrientationFlipCount > 0) {
                                target = diag;
                                break;
                            }
                        }
                        int targetIdx = target != null ? target.Index : -1;
                        var m = new Dictionary<string, double>();
                        if (target != null)
                            m["flipped_triangles"] = target.InconsistentOrientationFlipCount;
                        bool hw = target != null && target.HasWitnessPoint;
                        Vector3d wp = target != null ? target.WitnessPoint : Vector3d.Zero;
                        if (Orientation != ExactMeshBoolean.OrientationModes.ByNesting) {
                            list.Add(makeRemediation("orient_by_nesting", RemediationRiskClass.IntentDependent, true, targetIdx,
                                "Assume embedded closed shells and derive outward/cavity orientations automatically by component nesting.",
                                delta: new Dictionary<string, string> { { "Orientation", "ByNesting" } },
                                metrics: m, hasWitness: hw, witness: wp));
                        }
                        if (Orientation != ExactMeshBoolean.OrientationModes.AreaMajority) {
                            list.Add(makeRemediation("orient_by_area_majority", RemediationRiskClass.IntentDependent, true, targetIdx,
                                "Reorient minority flipped triangles per component to match the area-majority winding direction.",
                                delta: new Dictionary<string, string> { { "Orientation", "AreaMajority" } },
                                metrics: m, hasWitness: hw, witness: wp));
                        }
                        if (list.Count == 0) {
                            list.Add(makeRemediation("inspect_inconsistent_orientation", RemediationRiskClass.InspectOnly, false, targetIdx,
                                "Input orientation could not be resolved with Orientation = " + Orientation + "; inspect disagreeing or non-manifold edges.",
                                metrics: m, hasWitness: hw, witness: wp));
                        }
                        break;
                    }

                    case PipelineStatus.InsideOutInput: {
                        ensureInputDiagnostics();
                        int targetIdx = -1;
                        if (lastInsideOutInputs != null && lastInsideOutInputs.Count > 0)
                            targetIdx = lastInsideOutInputs[0];
                        else {
                            for (int i = 0; i < Report.InputDiagnostics.Count; ++i)
                                if (Report.InputDiagnostics[i].IsInsideOut) { targetIdx = i; break; }
                        }
                        SolidBooleanInputDiagnosis target = (targetIdx >= 0 && targetIdx < Report.InputDiagnostics.Count) ? Report.InputDiagnostics[targetIdx] : null;
                        var m = new Dictionary<string, double> { { "inside_out_cells", Report.InsideOutCells } };
                        if (Report.InsideOutUndecided > 0)
                            m["inside_out_undecided"] = Report.InsideOutUndecided;
                        bool hw = target != null && target.HasWitnessPoint;
                        Vector3d wp = target != null ? target.WitnessPoint : Vector3d.Zero;
                        if (Orientation != ExactMeshBoolean.OrientationModes.ByNesting) {
                            list.Add(makeRemediation("orient_by_nesting", RemediationRiskClass.IntentDependent, true, targetIdx,
                                "Assume the surface encloses a solid and flip inward-pointing embedded shells outward via Orientation = ByNesting.",
                                delta: new Dictionary<string, string> { { "Orientation", "ByNesting" } },
                                metrics: m, hasWitness: hw, witness: wp));
                        }
                        list.Add(makeRemediation("allow_inside_out_inputs", RemediationRiskClass.IntentDependent, true, targetIdx,
                            "Use inside-out input shells as given (winding-number semantics; negative shells contribute empty/reversed interiors).",
                            delta: new Dictionary<string, string> { { "AllowInsideOutInputs", "true" } },
                            metrics: m, hasWitness: hw, witness: wp));
                        break;
                    }

                    case PipelineStatus.DoubledInput: {
                        SolidBooleanDoubledInput d = Report.DoubledInputs.Find(x => x.Parts > 0);
                        list.Add(makeRemediation("read_one_side", RemediationRiskClass.IntentDependent, true, d.Index,
                            "Assume the surface stored with both sides encloses a solid and use the side that faces out of it via DoubledPartsMode = ReadOneSide.",
                            delta: new Dictionary<string, string> { { "DoubledPartsMode", "ReadOneSide" } },
                            metrics: new Dictionary<string, double> { { "parts", d.Parts }, { "triangles", d.Triangles }, { "volume", d.Volume } }));
                        break;
                    }

                    case PipelineStatus.ThinInput: {
                        SolidBooleanThinInput first = Report.ThinInputs.Count > 0 ? Report.ThinInputs[0] : null;
                        int targetIdx = first != null ? first.Index : -1;
                        var m = new Dictionary<string, double> { { "min_thickness", MinThickness } };
                        if (first != null) {
                            if (IsFinite(first.Thickness)) m["thickness"] = first.Thickness;
                            if (IsFinite(first.Area)) m["area"] = first.Area;
                            if (IsFinite(first.Volume)) m["volume"] = first.Volume;
                        }
                        list.Add(makeRemediation("treat_thin_inputs_as_empty", RemediationRiskClass.IntentDependent, true, targetIdx,
                            "Treat inputs thinner than MinThickness as empty solids.",
                            delta: new Dictionary<string, string> { { "ThinInputs", "TreatAsEmpty" } },
                            metrics: m));
                        list.Add(makeRemediation("keep_thin_inputs", RemediationRiskClass.IntentDependent, true, targetIdx,
                            "Keep thin inputs in the boolean while still listing them in Report.ThinInputs.",
                            delta: new Dictionary<string, string> { { "ThinInputs", "Keep" } },
                            metrics: m));
                        list.Add(makeRemediation("disable_min_thickness", RemediationRiskClass.GeometryPreserving, false, targetIdx,
                            "Disable the MinThickness threshold so all inputs participate unchanged.",
                            delta: new Dictionary<string, string> { { "MinThickness", "0" } },
                            metrics: m));
                        break;
                    }

                    case PipelineStatus.BooleanFailed: {
                        if (BooleanStatus == ExactMeshBoolean.BooleanStatus.RoundingNotClean) {
                            var m = new Dictionary<string, double> {
                                { "remaining_intersections", lastRoundingRemainingIntersections },
                                { "remaining_degenerate", lastRoundingRemainingDegenerate },
                                { "remaining_false_contacts", lastRoundingRemainingFalseContacts },
                                { "remaining_crossed_contacts", lastRoundingRemainingCrossedContacts }
                            };
                            if (lastRoundingOutsideRange || lastRoundingScaleNotFinite) {
                                ensureInputDiagnostics();
                                bool hw = lastRoundingHasDefectAt;
                                Vector3d wp = lastRoundingDefectAt;
                                int targetIdx = -1;
                                if (!hw) {
                                    for (int i = 0; i < Report.InputDiagnostics.Count; ++i) {
                                        if (Report.InputDiagnostics[i].OutsideRoundingRange) {
                                            targetIdx = i;
                                            hw = Report.InputDiagnostics[i].HasWitnessPoint;
                                            wp = Report.InputDiagnostics[i].WitnessPoint;
                                            break;
                                        }
                                    }
                                }
                                list.Add(makeRemediation("rescale_inputs_into_rounding_range", RemediationRiskClass.InspectOnly, false, targetIdx,
                                    "Rescale and recentre the inputs so coordinates are non-subnormal and max magnitude lies in [2^-200, 2^200] before running with SafeRounding.",
                                    metrics: m, hasWitness: hw, witness: wp));
                            } else {
                                if (InputGrid == 0 && (AutomaticSteps & (AutomaticStepModes.Grid | AutomaticStepModes.GridAfterRoundingNotClean)) == 0) {
                                    list.Add(makeRemediation("enable_grid_after_rounding", RemediationRiskClass.BoundedGeometryChange, false, -1,
                                        "Allow automatic snapping to the data-derived power-of-two grid when strict rounding cannot resolve near-coincident slivers.",
                                        delta: new Dictionary<string, string> { { "AutomaticSteps", "GridAfterRoundingNotClean" } },
                                        metrics: m, hasWitness: lastRoundingHasDefectAt, witness: lastRoundingDefectAt));
                                }
                                double suggestedGrid = Inputs != null ? DataGrid(Inputs) : 0;
                                if (suggestedGrid > 0 && IsFinite(suggestedGrid) && InputGrid < suggestedGrid) {
                                    var mGrid = new Dictionary<string, double>(m) { { "suggested_grid", suggestedGrid } };
                                    list.Add(makeRemediation("snap_inputs_to_grid", RemediationRiskClass.BoundedGeometryChange, false, -1,
                                        "Snap near-coincident input vertices onto an explicit power-of-two grid before the exact boolean (moves each coordinate by at most half the grid).",
                                        delta: new Dictionary<string, string> { { "InputGrid", suggestedGrid.ToString("R", inv) } },
                                        metrics: mGrid, hasWitness: lastRoundingHasDefectAt, witness: lastRoundingDefectAt));
                                }
                                list.Add(makeRemediation("inspect_rounding_defect", RemediationRiskClass.InspectOnly, false, -1,
                                    "Inspect the remaining rounding defect at the reported witness location.",
                                    metrics: m, hasWitness: lastRoundingHasDefectAt, witness: lastRoundingDefectAt));
                            }
                        } else if (BooleanStatus == ExactMeshBoolean.BooleanStatus.BudgetExceeded) {
                            list.Add(makeRemediation("increase_max_pieces", RemediationRiskClass.GeometryPreserving, false, -1,
                                "Raise ExactMeshBoolean.MaxPieces via ConfigureBoolean if the dense intersection piece count is expected.",
                                delta: new Dictionary<string, string> { { "ConfigureBoolean", "MaxPieces" } }));
                        } else if (BooleanStatus == ExactMeshBoolean.BooleanStatus.SheetRefused) {
                            int targetIdx = refusedInput;
                            if (SheetReason == ExactMeshBoolean.SheetRefusal.RimInsideWorkpiece) {
                                if (SheetExtension == SheetExtensionModes.Off) {
                                    list.Add(makeRemediation("enable_sheet_extension", RemediationRiskClass.BoundedGeometryChange, true, targetIdx,
                                        "Extend the short cutting sheet rim straight to the workpiece surface (up to 5% of sheet diagonal) via MeshSheetExtension.",
                                        delta: new Dictionary<string, string> { { "SheetExtension", "StatedSheets" } },
                                        hasWitness: lastSheetHasWitnessPoint, witness: lastSheetWitnessPoint));
                                }
                                if (InputGrid == 0 && (AutomaticSteps & AutomaticStepModes.Grid) == 0) {
                                    list.Add(makeRemediation("enable_automatic_grid", RemediationRiskClass.BoundedGeometryChange, false, targetIdx,
                                        "Snap the workpiece and cutting sheet onto the data-derived power-of-two grid to close sub-cell rim gaps.",
                                        delta: new Dictionary<string, string> { { "AutomaticSteps", "Grid" } },
                                        hasWitness: lastSheetHasWitnessPoint, witness: lastSheetWitnessPoint));
                                }
                                list.Add(makeRemediation("inspect_sheet_rim", RemediationRiskClass.InspectOnly, false, targetIdx,
                                    "Inspect the cutting sheet rim that ends inside the workpiece at the witness point.",
                                    hasWitness: lastSheetHasWitnessPoint, witness: lastSheetWitnessPoint));
                            } else if (SheetReason == ExactMeshBoolean.SheetRefusal.UncutComponents) {
                                list.Add(makeRemediation("set_uncut_side_outside", RemediationRiskClass.IntentDependent, true, targetIdx,
                                    "Assume components of the first input untouched by the cutting sheet lie outside the tool (keep them).",
                                    delta: new Dictionary<string, string> { { "UncutSide", "Outside" } }));
                                list.Add(makeRemediation("set_uncut_side_inside", RemediationRiskClass.IntentDependent, true, targetIdx,
                                    "Assume components of the first input untouched by the cutting sheet lie inside the tool (remove them).",
                                    delta: new Dictionary<string, string> { { "UncutSide", "Inside" } }));
                            } else {
                                list.Add(makeRemediation("inspect_sheet_refusal", RemediationRiskClass.InspectOnly, false, targetIdx,
                                    "Cutting sheet was refused (" + SheetReason + "); inspect the sheet topology/orientation or state InputRoles = Solid if it is not a cutting sheet.",
                                    hasWitness: lastSheetHasWitnessPoint, witness: lastSheetWitnessPoint));
                            }
                        } else {
                            list.Add(makeRemediation("inspect_boolean_failure", RemediationRiskClass.InspectOnly, false, -1,
                                "Exact boolean failed (" + BooleanStatus + "): " + (Error ?? "")));
                        }
                        break;
                    }

                    case PipelineStatus.VerificationFailed: {
                        if ((failedVerificationChecks & VerificationModes.InputIntentGuard) != 0) {
                            if (Report.InputsWithWindingOutsideZeroOne.Count > 0) {
                                foreach (int idx in Report.InputsWithWindingOutsideZeroOne) {
                                    if (Orientation != ExactMeshBoolean.OrientationModes.ByNesting) {
                                        list.Add(makeRemediation("orient_by_nesting", RemediationRiskClass.IntentDependent, true, idx,
                                            "Input " + idx + " has cells with winding number outside {0, 1} (e.g. an outward cavity wall); Orientation = ByNesting reorients embedded nested shells.",
                                            delta: new Dictionary<string, string> { { "Orientation", "ByNesting" } }));
                                    } else {
                                        list.Add(makeRemediation("inspect_winding_outside_zero_one", RemediationRiskClass.InspectOnly, false, idx,
                                            "Input " + idx + " still has cells with winding number outside {0, 1} under Orientation = ByNesting (e.g. self-overlapping shells); inspect the input geometry."));
                                    }
                                }
                            }
                            if (failedIntentEmptyAfterRounding) {
                                list.Add(makeRemediation("inspect_empty_after_rounding", RemediationRiskClass.InspectOnly, false, -1,
                                    "Exact result was non-empty but rounding or thin-solid filtering removed all components.",
                                    metrics: new Dictionary<string, double> {
                                        { "rounding_removed", Report.RoundingRemoved.Count },
                                        { "removed_thin_solids", Report.RemovedThinSolids.Count }
                                    }));
                            }
                        }
                        if ((failedVerificationChecks & VerificationModes.NoInventedSurface) != 0) {
                            list.Add(makeRemediation("inspect_invented_surface", RemediationRiskClass.InspectOnly, false, -1,
                                "Result contains surface farther than tolerance from all original inputs (typically from hole filling or wrapping).",
                                metrics: new Dictionary<string, double> {
                                    { "invented_surface_share", Report.InventedSurfaceShare },
                                    { "invented_triangles", Report.InventedTriangles },
                                    { "max_invented_surface_share", MaxInventedSurfaceShare }
                                }));
                        }
                        if ((failedVerificationChecks & (VerificationModes.RoundingVolume | VerificationModes.ExactQuantities)) != 0) {
                            list.Add(makeRemediation("inspect_rounding_volume_change", RemediationRiskClass.InspectOnly, false, -1,
                                "Post-rounding volume deviated beyond MaxRoundingVolumeChange relative to pre-rounding/exact volume.",
                                metrics: new Dictionary<string, double> {
                                    { "rounding_volume_change", Report.RoundingVolumeChange },
                                    { "max_rounding_volume_change", MaxRoundingVolumeChange }
                                }));
                        }
                        if ((failedVerificationChecks & VerificationModes.TopologyPreservation) != 0) {
                            list.Add(makeRemediation("inspect_topology_change", RemediationRiskClass.InspectOnly, false, -1,
                                "Connected components or Euler characteristic changed across exact, rounded, or reduced stages.",
                                metrics: new Dictionary<string, double> {
                                    { "exact_components", Report.ExactComponents },
                                    { "rounded_components", Report.RoundedComponents },
                                    { "reduced_components", Report.ReducedComponents },
                                    { "exact_euler", Report.ExactEulerCharacteristic },
                                    { "rounded_euler", Report.RoundedEulerCharacteristic },
                                    { "reduced_euler", Report.ReducedEulerCharacteristic }
                                }));
                        }
                        if (list.Count == 0) {
                            list.Add(makeRemediation("inspect_verification_failure", RemediationRiskClass.InspectOnly, false, -1,
                                "Verification refused the result: " + (Error ?? "")));
                        }
                        break;
                    }

                    case PipelineStatus.Cancelled:
                        list.Add(makeRemediation("retry_without_cancellation", RemediationRiskClass.GeometryPreserving, false, -1,
                            "Operation was cancelled; retry with a longer timeout or an uncancelled CancellationToken."));
                        break;

                    default:
                        list.Add(makeRemediation("inspect_pipeline_status", RemediationRiskClass.InspectOnly, false, -1,
                            "Pipeline did not complete (" + Status + ")."));
                        break;
                }
                return;
            }

            // Status == Success: emit actionable warnings (never suppress clean success, never mutate Result)
            if (Report.InputsWithWindingOutsideZeroOne.Count > 0) {
                foreach (int idx in Report.InputsWithWindingOutsideZeroOne) {
                    if (Orientation != ExactMeshBoolean.OrientationModes.ByNesting) {
                        list.Add(makeRemediation("orient_by_nesting", RemediationRiskClass.IntentDependent, true, idx,
                            "Input " + idx + " has cells with winding number outside {0, 1} (e.g. an outward cavity wall or self-overlapping shells); Orientation = ByNesting reorients embedded nested shells.",
                            delta: new Dictionary<string, string> { { "Orientation", "ByNesting" } }));
                    } else {
                        list.Add(makeRemediation("inspect_winding_outside_zero_one", RemediationRiskClass.InspectOnly, false, idx,
                            "Input " + idx + " has cells with winding number outside {0, 1} even with Orientation = ByNesting (e.g. self-overlapping shells); inspect the input geometry."));
                    }
                }
            }

            if (Report.ResultKind == SolidBooleanResultKind.EmptyAfterRounding) {
                list.Add(makeRemediation("inspect_empty_after_rounding", RemediationRiskClass.InspectOnly, false, -1,
                    "Exact boolean was non-empty, but rounding or thin-solid filtering removed all remaining components.",
                    metrics: new Dictionary<string, double> {
                        { "rounding_removed", Report.RoundingRemoved.Count },
                        { "removed_thin_solids", Report.RemovedThinSolids.Count }
                    }));
            }

            if (Report.ResultKind == SolidBooleanResultKind.SolidWithContacts) {
                var m = new Dictionary<string, double> { { "contacts_result", Report.ContactsResult } };
                if (SeparateSelfContacts <= 0) {
                    double diag = Result != null && Result.TriangleCount > 0 ? Result.GetBounds().DiagonalLength : 0;
                    double suggestedSep = (diag > 0 && IsFinite(diag)) ? ExactPoint3.ScaleB(1.0, CeilLog2(diag) - 18) : 1e-5;
                    if (suggestedSep > 0 && IsFinite(suggestedSep)) {
                        list.Add(makeRemediation("separate_self_contacts", RemediationRiskClass.BoundedGeometryChange, false, -1,
                            "Separate coincident self-contact vertices into their own solid fans by a small bounded distance.",
                            delta: new Dictionary<string, string> { { "SeparateSelfContacts", suggestedSep.ToString("R", inv) } },
                            metrics: m));
                    } else {
                        list.Add(makeRemediation("inspect_self_contacts", RemediationRiskClass.InspectOnly, false, -1,
                            "Result has touching self-contacts at an extreme coordinate scale; inspect or rescale the mesh before separating contacts.",
                            metrics: m));
                    }
                } else {
                    list.Add(makeRemediation("inspect_self_contacts", RemediationRiskClass.InspectOnly, false, -1,
                        "Touching self-contacts remain even with SeparateSelfContacts enabled; inspect the contact geometry or increase SeparateSelfContacts.",
                        metrics: m));
                }
                if (Report.StopReason != SolidBooleanStopReason.NotReduced && Report.StopReason != SolidBooleanStopReason.Contacts
                    && PairContactsMode == PairContactsModes.Off && !PairContacts && !(MaxDeviation > 0 && MaxDeviationTwoSided)) {
                    list.Add(makeRemediation("enable_pair_contacts_auto", RemediationRiskClass.BoundedGeometryChange, false, -1,
                        "Enable PairContactsMode = Auto so reduction collapses touching contact edges together.",
                        delta: new Dictionary<string, string> { { "PairContactsMode", "Auto" } },
                        metrics: m));
                }
            } else if (Report.ResultKind == SolidBooleanResultKind.SolidNotClean) {
                list.Add(makeRemediation("inspect_not_clean_result", RemediationRiskClass.InspectOnly, false, -1,
                    "Result failed the final cleanliness check (" + Report.NotCleanReason + ").",
                    metrics: new Dictionary<string, double> {
                        { "self_intersecting_triangles", Report.SelfIntersectingTriangles },
                        { "contacts_result", Report.ContactsResult }
                    }));
            }

            if (Report.ThinComponentsKept > 0) {
                double diag = Result != null && Result.TriangleCount > 0 ? Result.GetBounds().DiagonalLength : 0;
                double suggestedMinT = (diag > 0 && IsFinite(diag)) ? ExactPoint3.ScaleB(1.0, CeilLog2(diag) - 14) : 1e-4;
                if (suggestedMinT > 0 && IsFinite(suggestedMinT)) {
                    list.Add(makeRemediation("filter_thin_solids", RemediationRiskClass.BoundedGeometryChange, true, -1,
                        "Set MinThickness to remove thin sliver components kept by SafeRounding if they are unwanted artifacts.",
                        delta: new Dictionary<string, string> { { "MinThickness", suggestedMinT.ToString("R", inv) } },
                        metrics: new Dictionary<string, double> { { "thin_components_kept", Report.ThinComponentsKept } }));
                } else {
                    list.Add(makeRemediation("inspect_thin_components_kept", RemediationRiskClass.InspectOnly, false, -1,
                        "SafeRounding kept thin sliver components at an extreme coordinate scale; inspect or rescale before filtering with MinThickness.",
                        metrics: new Dictionary<string, double> { { "thin_components_kept", Report.ThinComponentsKept } }));
                }
            }

            if (Report.StopReason != SolidBooleanStopReason.NotReduced
                && Report.StopReason != SolidBooleanStopReason.TargetReached
                && Report.StopReason != SolidBooleanStopReason.EmptyResult) {
                var m = new Dictionary<string, double> {
                    { "result_triangles", Report.ResultTriangles },
                    { "target_triangles", Report.TargetTriangles },
                    { "blocked_by_guard", Report.BlockedByGuard },
                    { "blocked_by_deviation", Report.BlockedByDeviation },
                    { "blocked_by_quality", Report.BlockedByQuality },
                    { "blocked_by_topology", Report.BlockedByTopology },
                    { "blocked_at_contacts", Report.BlockedAtContacts }
                };
                if (Report.StopReason == SolidBooleanStopReason.Contacts && PairContactsMode == PairContactsModes.Off && !PairContacts && !(MaxDeviation > 0 && MaxDeviationTwoSided)) {
                    list.Add(makeRemediation("enable_pair_contacts_auto", RemediationRiskClass.BoundedGeometryChange, false, -1,
                        "Reduction stopped at touching contacts; enable PairContactsMode = Auto to collapse paired contact edges.",
                        delta: new Dictionary<string, string> { { "PairContactsMode", "Auto" } },
                        metrics: m));
                } else if (Report.StopReason == SolidBooleanStopReason.DeviationBound) {
                    double relaxed = MaxDeviation > 0 ? 2.0 * MaxDeviation : 0;
                    if (relaxed > 0 && IsFinite(relaxed)) {
                        list.Add(makeRemediation("relax_max_deviation", RemediationRiskClass.BoundedGeometryChange, true, -1,
                            "Reduction stopped at MaxDeviation; increase MaxDeviation if larger geometric deviation is acceptable.",
                            delta: new Dictionary<string, string> { { "MaxDeviation", relaxed.ToString("R", inv) } },
                            metrics: m));
                    } else {
                        list.Add(makeRemediation("inspect_reduction_stop", RemediationRiskClass.InspectOnly, false, -1,
                            "Reduction stopped at MaxDeviation (" + Report.StopDetail + "); disable MaxDeviation or inspect the geometry.",
                            metrics: m));
                    }
                } else if (Report.StopReason == SolidBooleanStopReason.TriangleQuality) {
                    list.Add(makeRemediation("relax_min_triangle_quality", RemediationRiskClass.BoundedGeometryChange, true, -1,
                        "Reduction stopped at MinTriangleQuality; lower MinTriangleQuality if thinner triangles are acceptable.",
                        delta: new Dictionary<string, string> { { "MinTriangleQuality", "0" } },
                        metrics: m));
                } else {
                    list.Add(makeRemediation("inspect_reduction_stop", RemediationRiskClass.InspectOnly, false, -1,
                        "Reduction stopped before reaching its target (" + Report.StopReason + "): " + Report.StopDetail,
                        metrics: m));
                }
            }

            // Advisory input coordinate-range diagnostics when Diagnose() populated InputDiagnostics
            for (int i = 0; i < Report.InputDiagnostics.Count; ++i) {
                SolidBooleanInputDiagnosis diag = Report.InputDiagnostics[i];
                if (!diag.IsNull && diag.Finite && diag.OutsideRoundingRange) {
                    list.Add(makeRemediation("rescale_inputs_into_rounding_range", RemediationRiskClass.InspectOnly, false, diag.Index,
                        "Input " + diag.Index + " has coordinates outside SafeRounding's [2^-200, 2^200] normal range; rescale/recentre if SafeRounding is enabled.",
                        metrics: new Dictionary<string, double> {
                            { "max_abs_coordinate", diag.MaxAbsCoordinate },
                            { "min_positive_coordinate", diag.MinPositiveCoordinate }
                        },
                        hasWitness: diag.HasWitnessPoint, witness: diag.WitnessPoint));
                }
            }

            // Advisory sheet-role remediation when Diagnose() accepts unstated open Difference tool(s) via the automatic sheet route
            if (lastAutoSheetDiagInputs != null) {
                foreach (int idx in lastAutoSheetDiagInputs) {
                    if (idx < 0 || idx >= Report.InputDiagnostics.Count)
                        continue;
                    SolidBooleanInputDiagnosis diag = Report.InputDiagnostics[idx];
                    var m = new Dictionary<string, double> {
                        { "boundary_edges", diag.BoundaryEdgeCount },
                        { "boundary_loops", diag.BoundaryLoopCount }
                    };
                    if (IsFinite(diag.BoundaryLength))
                        m["boundary_length"] = diag.BoundaryLength;
                    if (IsFinite(diag.BoundaryLengthRatio))
                        m["boundary_length_ratio"] = diag.BoundaryLengthRatio;
                    list.Add(makeRemediation("set_input_role_sheet", RemediationRiskClass.IntentDependent, true, diag.Index,
                        "Open Difference tool input " + diag.Index + " has no stated InputRoles entry and will be tried via the automatic sheet route; state InputRoles = Sheet explicitly to lock sheet behavior, or Solid if it is a broken solid.",
                        delta: new Dictionary<string, string> { { "InputRoles", "Sheet" } },
                        metrics: m, hasWitness: diag.HasWitnessPoint, witness: diag.WitnessPoint));
                }
            }
        }
    }
}
