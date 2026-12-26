using System;
using System.Collections.Generic;
using g3;

namespace geometry3Sharp.Tests.BugHuntG6.WaveA
{
    /// <summary>
    /// 100% independent geometric/topological checker for Wave A (MeshRobustRepair & MeshAutoRepair).
    /// Shares ZERO predicates, spatial trees, winding numbers, or mesh metrics with geometry3Sharp:
    /// reads only raw vertex coordinates and triangle vertex triples from DMesh3.
    /// </summary>
    public static class WaveAIndependentChecker
    {
        public readonly struct V3
        {
            public readonly double X, Y, Z;
            public V3(double x, double y, double z) { X = x; Y = y; Z = z; }
            public static V3 operator +(V3 a, V3 b) => new V3(a.X + b.X, a.Y + b.Y, a.Z + b.Z);
            public static V3 operator -(V3 a, V3 b) => new V3(a.X - b.X, a.Y - b.Y, a.Z - b.Z);
            public static V3 operator *(V3 a, double s) => new V3(a.X * s, a.Y * s, a.Z * s);
            public static double Dot(V3 a, V3 b) => a.X * b.X + a.Y * b.Y + a.Z * b.Z;
            public static V3 Cross(V3 a, V3 b) => new V3(
                a.Y * b.Z - a.Z * b.Y,
                a.Z * b.X - a.X * b.Z,
                a.X * b.Y - a.Y * b.X);
            public double LenSq => X * X + Y * Y + Z * Z;
            public double Len => Math.Sqrt(LenSq);
            public bool IsFinite => double.IsFinite(X) && double.IsFinite(Y) && double.IsFinite(Z);
            public override string ToString() => $"({X:G6},{Y:G6},{Z:G6})";
        }

        public sealed class RawMesh
        {
            public V3[] Verts = Array.Empty<V3>();
            public (int A, int B, int C)[] Tris = Array.Empty<(int, int, int)>();
            public V3 Min, Max;
            public double Diag;
            public double TotalArea;
            public double SignedVolume;
            public bool AllFinite = true;
            public bool ValidIndices = true;
        }

        public sealed class TopologyReport
        {
            public int VertexCount;
            public int TriangleCount;
            public bool AllFinite;
            public int DegenerateTriangles;
            public int DuplicateTriangles;
            public int BoundaryEdges;
            public int NonManifoldEdges;
            public int InconsistentEdges;
            public int BowtieVertices;
            public int ShellCount;
            public int OuterShellCount;
            public int HollowShellCount;
            public int InsideOutOuterShells;
            public double SignedVolume;
            public double TotalArea;
            public List<double> ShellVolumes = new List<double>();

            public bool IsClosedManifoldOriented =>
                AllFinite && TriangleCount > 0 && DegenerateTriangles == 0 && DuplicateTriangles == 0 &&
                BoundaryEdges == 0 && NonManifoldEdges == 0 && InconsistentEdges == 0 &&
                BowtieVertices == 0 && InsideOutOuterShells == 0 && SignedVolume > 0;

            public string FirstDefect()
            {
                if (!AllFinite) return "non-finite vertex";
                if (TriangleCount == 0) return "empty mesh";
                if (DuplicateTriangles > 0) return $"duplicate triangles ({DuplicateTriangles})";
                if (DegenerateTriangles > 0) return $"degenerate triangles ({DegenerateTriangles})";
                if (BoundaryEdges > 0) return $"not closed ({BoundaryEdges} boundary half-edges)";
                if (NonManifoldEdges > 0) return $"non-manifold edges ({NonManifoldEdges})";
                if (InconsistentEdges > 0) return $"inconsistent edge orientation ({InconsistentEdges})";
                if (BowtieVertices > 0) return $"bowtie vertices ({BowtieVertices})";
                if (InsideOutOuterShells > 0) return $"inside-out outer shells ({InsideOutOuterShells})";
                if (SignedVolume <= 0) return $"non-positive signed volume ({SignedVolume:G6})";
                return "";
            }
        }

        public interface IAnalyticSolid
        {
            string Name { get; }
            string Family { get; }
            double ExactVolume { get; }
            int ExpectedParts { get; }
            int ExpectedHollows { get; }
            V3 Min { get; }
            V3 Max { get; }
            double Diag { get; }
            bool IsInside(V3 p);
            double SignedDistance(V3 p);
            IReadOnlyList<V3> MustBeInsidePoints { get; }
            IReadOnlyList<V3> MustBeOutsidePoints { get; }
            RawMesh UndamagedRaw { get; }
        }

        public sealed class SolidCheckResult
        {
            public bool Passed;
            public string FailureReason = "";
            public TopologyReport Topo = new TopologyReport();
            public double RelVolError;
            public double VolumeIoU;
            public int MustInsideFailed;
            public int MustOutsideFailed;
            public double OutToOracleP95Frac;
            public double OutToOracleMaxFrac;
            public double OracleToOutLostShare;
            public int OuterShells;
            public int HollowShells;
        }

        public sealed class ThingiVerdict
        {
            public bool Flagged;
            public string Category = "OK";
            public string Detail = "";
            public TopologyReport OutTopo = new TopologyReport();
            public int VisibleSamples;
            public double LostVisibleShare;
            public double LostVisibleP95Frac;
            public double AddedSurfaceShare;
            public double AddedP95Frac;
            public double AddedMaxFrac;
            public double MedianOutToInFrac;
            public double BBoxGrowthFrac;
            public double OutArea;
            public double InArea;
            public double OutVolume;
            public double InVolume;
        }

        public static RawMesh ExtractRaw(DMesh3 mesh)
        {
            var raw = new RawMesh();
            if (mesh == null || mesh.TriangleCount == 0) return raw;

            var vidMap = new Dictionary<int, int>(mesh.VertexCount);
            var verts = new List<V3>(mesh.VertexCount);
            var tris = new List<(int, int, int)>(mesh.TriangleCount);

            double minX = double.PositiveInfinity, minY = double.PositiveInfinity, minZ = double.PositiveInfinity;
            double maxX = double.NegativeInfinity, maxY = double.NegativeInfinity, maxZ = double.NegativeInfinity;

            foreach (int tid in mesh.TriangleIndices())
            {
                Index3i t = mesh.GetTriangle(tid);
                int ia = MapVert(mesh, t.a, vidMap, verts, ref raw.AllFinite, ref minX, ref minY, ref minZ, ref maxX, ref maxY, ref maxZ);
                int ib = MapVert(mesh, t.b, vidMap, verts, ref raw.AllFinite, ref minX, ref minY, ref minZ, ref maxX, ref maxY, ref maxZ);
                int ic = MapVert(mesh, t.c, vidMap, verts, ref raw.AllFinite, ref minX, ref minY, ref minZ, ref maxX, ref maxY, ref maxZ);
                if (ia < 0 || ib < 0 || ic < 0) { raw.ValidIndices = false; continue; }
                tris.Add((ia, ib, ic));
            }

            raw.Verts = verts.ToArray();
            raw.Tris = tris.ToArray();
            if (verts.Count == 0 || !raw.AllFinite) return raw;

            raw.Min = new V3(minX, minY, minZ);
            raw.Max = new V3(maxX, maxY, maxZ);
            raw.Diag = (raw.Max - raw.Min).Len;

            V3 c = (raw.Min + raw.Max) * 0.5;
            double volSum = 0, volComp = 0;
            double areaSum = 0, areaComp = 0;
            for (int i = 0; i < raw.Tris.Length; ++i)
            {
                var (a, b, d) = raw.Tris[i];
                V3 va = raw.Verts[a] - c;
                V3 vb = raw.Verts[b] - c;
                V3 vd = raw.Verts[d] - c;
                double v6 = V3.Dot(va, V3.Cross(vb, vd));
                KahanAdd(ref volSum, ref volComp, v6);

                double area = 0.5 * V3.Cross(vb - va, vd - va).Len;
                KahanAdd(ref areaSum, ref areaComp, area);
            }
            raw.SignedVolume = volSum / 6.0;
            raw.TotalArea = areaSum;
            return raw;
        }

        static int MapVert(
            DMesh3 m, int vid, Dictionary<int, int> map, List<V3> verts,
            ref bool allFinite,
            ref double minX, ref double minY, ref double minZ,
            ref double maxX, ref double maxY, ref double maxZ)
        {
            if (map.TryGetValue(vid, out int idx)) return idx;
            Vector3d p = m.GetVertex(vid);
            var v = new V3(p.x, p.y, p.z);
            if (!v.IsFinite) allFinite = false;
            else
            {
                if (v.X < minX) minX = v.X; if (v.X > maxX) maxX = v.X;
                if (v.Y < minY) minY = v.Y; if (v.Y > maxY) maxY = v.Y;
                if (v.Z < minZ) minZ = v.Z; if (v.Z > maxZ) maxZ = v.Z;
            }
            idx = verts.Count;
            verts.Add(v);
            map[vid] = idx;
            return idx;
        }

        static void KahanAdd(ref double sum, ref double comp, double value)
        {
            double y = value - comp;
            double t = sum + y;
            comp = (t - sum) - y;
            sum = t;
        }

        public static ulong HashRawMesh(RawMesh raw)
        {
            ulong h = 14695981039346656037UL;
            void Mix(ulong x) { h ^= x; h *= 1099511628211UL; }
            Mix((ulong)raw.Verts.Length);
            Mix((ulong)raw.Tris.Length);
            Mix((ulong)BitConverter.DoubleToInt64Bits(Math.Round(raw.SignedVolume, 9)));
            Mix((ulong)BitConverter.DoubleToInt64Bits(Math.Round(raw.TotalArea, 9)));
            // Also hash position-independent geometric moments (order-independent)
            V3 c = raw.Verts.Length > 0 ? (raw.Min + raw.Max) * 0.5 : new V3(0, 0, 0);
            double m2 = 0;
            for (int i = 0; i < raw.Verts.Length; ++i) m2 += (raw.Verts[i] - c).LenSq;
            Mix((ulong)BitConverter.DoubleToInt64Bits(Math.Round(m2, 7)));
            return h;
        }

        // =========================================================================
        // Independent Uniform 3D Grid Spatial Index (zero library spatial classes)
        // =========================================================================
        public sealed class UniformTriGrid
        {
            readonly RawMesh _m;
            readonly int _nx, _ny, _nz;
            readonly double _ox, _oy, _oz, _invCx, _invCy, _invCz;
            readonly List<int>[] _cells;
            readonly V3[] _triMin, _triMax;

            public UniformTriGrid(RawMesh m, int targetRes = 24)
            {
                _m = m;
                int nT = m.Tris.Length;
                _triMin = new V3[nT];
                _triMax = new V3[nT];
                if (nT == 0 || !m.AllFinite)
                {
                    _nx = _ny = _nz = 1;
                    _cells = new[] { new List<int>() };
                    _invCx = _invCy = _invCz = 1;
                    return;
                }

                double pad = Math.Max(m.Diag * 1e-4, 1e-9);
                _ox = m.Min.X - pad; _oy = m.Min.Y - pad; _oz = m.Min.Z - pad;
                double sx = (m.Max.X - m.Min.X) + 2 * pad;
                double sy = (m.Max.Y - m.Min.Y) + 2 * pad;
                double sz = (m.Max.Z - m.Min.Z) + 2 * pad;
                double maxS = Math.Max(sx, Math.Max(sy, sz));
                int res = Math.Clamp((int)Math.Cbrt(Math.Max(nT, 8)) * 2, 8, targetRes);
                double cellSize = Math.Max(maxS / res, 1e-12);
                _nx = Math.Clamp((int)Math.Ceiling(sx / cellSize), 1, res);
                _ny = Math.Clamp((int)Math.Ceiling(sy / cellSize), 1, res);
                _nz = Math.Clamp((int)Math.Ceiling(sz / cellSize), 1, res);
                _invCx = _nx / sx;
                _invCy = _ny / sy;
                _invCz = _nz / sz;

                _cells = new List<int>[_nx * _ny * _nz];
                for (int i = 0; i < nT; ++i)
                {
                    var (a, b, c) = m.Tris[i];
                    V3 va = m.Verts[a], vb = m.Verts[b], vc = m.Verts[c];
                    V3 tmin = new V3(Math.Min(va.X, Math.Min(vb.X, vc.X)), Math.Min(va.Y, Math.Min(vb.Y, vc.Y)), Math.Min(va.Z, Math.Min(vb.Z, vc.Z)));
                    V3 tmax = new V3(Math.Max(va.X, Math.Max(vb.X, vc.X)), Math.Max(va.Y, Math.Max(vb.Y, vc.Y)), Math.Max(va.Z, Math.Max(vb.Z, vc.Z)));
                    _triMin[i] = tmin; _triMax[i] = tmax;

                    int ix0 = ClampX(tmin.X), ix1 = ClampX(tmax.X);
                    int iy0 = ClampY(tmin.Y), iy1 = ClampY(tmax.Y);
                    int iz0 = ClampZ(tmin.Z), iz1 = ClampZ(tmax.Z);
                    for (int iz = iz0; iz <= iz1; ++iz)
                        for (int iy = iy0; iy <= iy1; ++iy)
                            for (int ix = ix0; ix <= ix1; ++ix)
                            {
                                int cid = (iz * _ny + iy) * _nx + ix;
                                (_cells[cid] ??= new List<int>(4)).Add(i);
                            }
                }
            }

            int ClampX(double x) => Math.Clamp((int)Math.Floor((x - _ox) * _invCx), 0, _nx - 1);
            int ClampY(double y) => Math.Clamp((int)Math.Floor((y - _oy) * _invCy), 0, _ny - 1);
            int ClampZ(double z) => Math.Clamp((int)Math.Floor((z - _oz) * _invCz), 0, _nz - 1);

            public double DistanceToPoint(V3 p)
            {
                if (_m.Tris.Length == 0) return double.PositiveInfinity;
                int px = ClampX(p.X), py = ClampY(p.Y), pz = ClampZ(p.Z);
                double bestSq = double.PositiveInfinity;
                var visited = new HashSet<int>();
                int maxR = Math.Max(_nx, Math.Max(_ny, _nz));

                for (int r = 0; r <= maxR; ++r)
                {
                    if (bestSq < double.PositiveInfinity && r > 0)
                    {
                        double minRingDist = MinDistToCellShell(p, px, py, pz, r);
                        if (minRingDist * minRingDist >= bestSq) break;
                    }
                    int ix0 = Math.Max(0, px - r), ix1 = Math.Min(_nx - 1, px + r);
                    int iy0 = Math.Max(0, py - r), iy1 = Math.Min(_ny - 1, py + r);
                    int iz0 = Math.Max(0, pz - r), iz1 = Math.Min(_nz - 1, pz + r);
                    for (int iz = iz0; iz <= iz1; ++iz)
                        for (int iy = iy0; iy <= iy1; ++iy)
                            for (int ix = ix0; ix <= ix1; ++ix)
                            {
                                if (r > 0 && ix > px - r && ix < px + r && iy > py - r && iy < py + r && iz > pz - r && iz < pz + r)
                                    continue;
                                var list = _cells[(iz * _ny + iy) * _nx + ix];
                                if (list == null) continue;
                                for (int k = 0; k < list.Count; ++k)
                                {
                                    int ti = list[k];
                                    if (!visited.Add(ti)) continue;
                                    if (BoxDistSq(p, _triMin[ti], _triMax[ti]) >= bestSq) continue;
                                    var (a, b, c) = _m.Tris[ti];
                                    double dsq = DistSqPointTri(p, _m.Verts[a], _m.Verts[b], _m.Verts[c]);
                                    if (dsq < bestSq) bestSq = dsq;
                                }
                            }
                }
                return Math.Sqrt(bestSq);
            }

            double MinDistToCellShell(V3 p, int px, int py, int pz, int r)
            {
                double cx = 1.0 / _invCx, cy = 1.0 / _invCy, cz = 1.0 / _invCz;
                double dx = Math.Max(0, Math.Min(p.X - (_ox + (px - r + 1) * cx), (_ox + (px + r) * cx) - p.X));
                double dy = Math.Max(0, Math.Min(p.Y - (_oy + (py - r + 1) * cy), (_oy + (py + r) * cy) - p.Y));
                double dz = Math.Max(0, Math.Min(p.Z - (_oz + (pz - r + 1) * cz), (_oz + (pz + r) * cz) - p.Z));
                return Math.Min(dx, Math.Min(dy, dz));
            }

            static double BoxDistSq(V3 p, V3 mn, V3 mx)
            {
                double dx = p.X < mn.X ? mn.X - p.X : (p.X > mx.X ? p.X - mx.X : 0);
                double dy = p.Y < mn.Y ? mn.Y - p.Y : (p.Y > mx.Y ? p.Y - mx.Y : 0);
                double dz = p.Z < mn.Z ? mn.Z - p.Z : (p.Z > mx.Z ? p.Z - mx.Z : 0);
                return dx * dx + dy * dy + dz * dz;
            }

            static readonly V3[] ParityRays = new[]
            {
                Normalize(new V3(1.0, 0.3713906763541, 0.1961161351382)),
                Normalize(new V3(0.2425356250363, 1.0, 0.4170288281141)),
                Normalize(new V3(0.3162277660168, 0.2182178902360, 1.0))
            };

            static readonly V3[] VisibilityRays = BuildVisibilityRays();
            static V3[] BuildVisibilityRays()
            {
                var dirs = new List<V3>
                {
                    new V3(1,0,0), new V3(-1,0,0), new V3(0,1,0), new V3(0,-1,0), new V3(0,0,1), new V3(0,0,-1)
                };
                for (int sx = -1; sx <= 1; sx += 2)
                    for (int sy = -1; sy <= 1; sy += 2)
                        for (int sz = -1; sz <= 1; sz += 2)
                            dirs.Add(Normalize(new V3(sx, sy, sz)));
                return dirs.ToArray();
            }

            static V3 Normalize(V3 v) => v * (1.0 / v.Len);

            /// <summary>Independent 3-ray parity inside/outside test for closed meshes.</summary>
            public bool IsInsideParity(V3 p)
            {
                if (_m.Tris.Length == 0) return false;
                if (p.X < _m.Min.X || p.X > _m.Max.X || p.Y < _m.Min.Y || p.Y > _m.Max.Y || p.Z < _m.Min.Z || p.Z > _m.Max.Z)
                    return false;
                int votes = 0;
                for (int r = 0; r < ParityRays.Length; ++r)
                {
                    if ((CountRayHits(p, ParityRays[r], -1, 0) & 1) == 1) votes++;
                }
                return votes >= 2;
            }

            /// <summary>Returns true if at least one of 14 exterior rays from p escapes the mesh unobstructed.</summary>
            public bool IsVisibleFromOutside(V3 p, int ownTriIdx)
            {
                double tMin = Math.Max(_m.Diag * 1e-4, 1e-9);
                for (int r = 0; r < VisibilityRays.Length; ++r)
                {
                    if (!RayHitsAny(p, VisibilityRays[r], ownTriIdx, tMin))
                        return true;
                }
                return false;
            }

            int CountRayHits(V3 o, V3 d, int skipTri, double tMin)
            {
                if (!RayIntersectsGridBox(o, d, out double tEnter, out double tExit)) return 0;
                double tStart = Math.Max(tMin, tEnter);
                if (tStart > tExit) return 0;

                int count = 0;
                var tested = new HashSet<int>();
                TraverseDDA(o, d, tStart, tExit, (ti) =>
                {
                    if (ti == skipTri || !tested.Add(ti)) return false;
                    var (a, b, c) = _m.Tris[ti];
                    if (RayTriIntersect(o, d, _m.Verts[a], _m.Verts[b], _m.Verts[c], tMin, out _))
                        count++;
                    return false;
                });
                return count;
            }

            bool RayHitsAny(V3 o, V3 d, int skipTri, double tMin)
            {
                if (!RayIntersectsGridBox(o, d, out double tEnter, out double tExit)) return false;
                double tStart = Math.Max(tMin, tEnter);
                if (tStart > tExit) return false;

                bool hit = false;
                var tested = new HashSet<int>();
                TraverseDDA(o, d, tStart, tExit, (ti) =>
                {
                    if (ti == skipTri || !tested.Add(ti)) return false;
                    var (a, b, c) = _m.Tris[ti];
                    if (RayTriIntersect(o, d, _m.Verts[a], _m.Verts[b], _m.Verts[c], tMin, out _))
                    {
                        hit = true;
                        return true;
                    }
                    return false;
                });
                return hit;
            }

            bool RayIntersectsGridBox(V3 o, V3 d, out double tEnter, out double tExit)
            {
                double x1 = _ox + _nx / _invCx, y1 = _oy + _ny / _invCy, z1 = _oz + _nz / _invCz;
                tEnter = 0.0; tExit = double.PositiveInfinity;
                if (!ClipAxis(o.X, d.X, _ox, x1, ref tEnter, ref tExit)) return false;
                if (!ClipAxis(o.Y, d.Y, _oy, y1, ref tEnter, ref tExit)) return false;
                if (!ClipAxis(o.Z, d.Z, _oz, z1, ref tEnter, ref tExit)) return false;
                return tExit >= tEnter;
            }

            static bool ClipAxis(double o, double d, double mn, double mx, ref double t0, ref double t1)
            {
                if (Math.Abs(d) < 1e-15) return o >= mn && o <= mx;
                double inv = 1.0 / d;
                double a = (mn - o) * inv, b = (mx - o) * inv;
                if (a > b) (a, b) = (b, a);
                if (a > t0) t0 = a;
                if (b < t1) t1 = b;
                return t0 <= t1;
            }

            void TraverseDDA(V3 o, V3 d, double tStart, double tExit, Func<int, bool> onTri)
            {
                V3 start = o + d * tStart;
                int ix = ClampX(start.X), iy = ClampY(start.Y), iz = ClampZ(start.Z);
                int stepX = d.X > 0 ? 1 : (d.X < 0 ? -1 : 0);
                int stepY = d.Y > 0 ? 1 : (d.Y < 0 ? -1 : 0);
                int stepZ = d.Z > 0 ? 1 : (d.Z < 0 ? -1 : 0);
                double cx = 1.0 / _invCx, cy = 1.0 / _invCy, cz = 1.0 / _invCz;

                double tMaxX = stepX != 0 ? ((_ox + (ix + (stepX > 0 ? 1 : 0)) * cx) - o.X) / d.X : double.PositiveInfinity;
                double tMaxY = stepY != 0 ? ((_oy + (iy + (stepY > 0 ? 1 : 0)) * cy) - o.Y) / d.Y : double.PositiveInfinity;
                double tMaxZ = stepZ != 0 ? ((_oz + (iz + (stepZ > 0 ? 1 : 0)) * cz) - o.Z) / d.Z : double.PositiveInfinity;
                double tDeltaX = stepX != 0 ? Math.Abs(cx / d.X) : double.PositiveInfinity;
                double tDeltaY = stepY != 0 ? Math.Abs(cy / d.Y) : double.PositiveInfinity;
                double tDeltaZ = stepZ != 0 ? Math.Abs(cz / d.Z) : double.PositiveInfinity;

                int maxSteps = _nx + _ny + _nz + 4;
                for (int s = 0; s < maxSteps; ++s)
                {
                    var list = _cells[(iz * _ny + iy) * _nx + ix];
                    if (list != null)
                    {
                        for (int k = 0; k < list.Count; ++k)
                            if (onTri(list[k])) return;
                    }
                    double tNext;
                    if (tMaxX <= tMaxY && tMaxX <= tMaxZ) { tNext = tMaxX; ix += stepX; tMaxX += tDeltaX; }
                    else if (tMaxY <= tMaxZ) { tNext = tMaxY; iy += stepY; tMaxY += tDeltaY; }
                    else { tNext = tMaxZ; iz += stepZ; tMaxZ += tDeltaZ; }
                    if (tNext > tExit || ix < 0 || ix >= _nx || iy < 0 || iy >= _ny || iz < 0 || iz >= _nz)
                        break;
                }
            }
        }

        // Exact Moller-Trumbore ray-triangle intersection (independent)
        static bool RayTriIntersect(V3 o, V3 d, V3 v0, V3 v1, V3 v2, double tMin, out double t)
        {
            t = 0;
            V3 e1 = v1 - v0, e2 = v2 - v0;
            V3 h = V3.Cross(d, e2);
            double det = V3.Dot(e1, h);
            if (Math.Abs(det) < 1e-15) return false;
            double invDet = 1.0 / det;
            V3 s = o - v0;
            double u = invDet * V3.Dot(s, h);
            if (u < 0.0 || u > 1.0) return false;
            V3 q = V3.Cross(s, e1);
            double v = invDet * V3.Dot(d, q);
            if (v < 0.0 || u + v > 1.0) return false;
            t = invDet * V3.Dot(e2, q);
            return t > tMin;
        }

        // Exact Ericson closest-point-on-triangle squared distance (independent)
        public static double DistSqPointTri(V3 p, V3 a, V3 b, V3 c)
        {
            V3 ab = b - a, ac = c - a, ap = p - a;
            double d1 = V3.Dot(ab, ap), d2 = V3.Dot(ac, ap);
            if (d1 <= 0 && d2 <= 0) return (p - a).LenSq;

            V3 bp = p - b;
            double d3 = V3.Dot(ab, bp), d4 = V3.Dot(ac, bp);
            if (d3 >= 0 && d4 <= d3) return (p - b).LenSq;

            double vc = d1 * d4 - d3 * d2;
            if (vc <= 0 && d1 >= 0 && d3 <= 0)
            {
                double v = d1 / (d1 - d3);
                return (p - (a + ab * v)).LenSq;
            }

            V3 cp = p - c;
            double d5 = V3.Dot(ab, cp), d6 = V3.Dot(ac, cp);
            if (d6 >= 0 && d5 <= d6) return (p - c).LenSq;

            double vb = d5 * d2 - d1 * d6;
            if (vb <= 0 && d2 >= 0 && d6 <= 0)
            {
                double w = d2 / (d2 - d6);
                return (p - (a + ac * w)).LenSq;
            }

            double va = d3 * d6 - d5 * d4;
            if (va <= 0 && (d4 - d3) >= 0 && (d5 - d6) >= 0)
            {
                double w = (d4 - d3) / ((d4 - d3) + (d5 - d6));
                return (p - (b + (c - b) * w)).LenSq;
            }

            double denom = 1.0 / (va + vb + vc);
            double vCoord = vb * denom;
            double wCoord = vc * denom;
            V3 closest = a + ab * vCoord + ac * wCoord;
            return (p - closest).LenSq;
        }

        // =========================================================================
        // Independent Topology & Shell Analysis
        // =========================================================================
        public static TopologyReport CheckTopology(RawMesh m)
        {
            var rep = new TopologyReport
            {
                VertexCount = m.Verts.Length,
                TriangleCount = m.Tris.Length,
                AllFinite = m.AllFinite && m.ValidIndices,
                SignedVolume = m.SignedVolume,
                TotalArea = m.TotalArea
            };
            if (!rep.AllFinite || m.Tris.Length == 0) return rep;

            double areaEps = 1e-12 * m.Diag * m.Diag;
            var dirEdges = new Dictionary<(int, int), int>(m.Tris.Length * 3);
            var undirEdgeTris = new Dictionary<(int, int), List<int>>(m.Tris.Length * 2);
            var vertTris = new List<int>[m.Verts.Length];
            var seenTris = new HashSet<(int, int, int)>(m.Tris.Length);

            for (int ti = 0; ti < m.Tris.Length; ++ti)
            {
                var (a, b, c) = m.Tris[ti];
                int s0 = a, s1 = b, s2 = c;
                if (s0 > s1) (s0, s1) = (s1, s0);
                if (s1 > s2) (s1, s2) = (s2, s1);
                if (s0 > s1) (s0, s1) = (s1, s0);
                if (!seenTris.Add((s0, s1, s2))) rep.DuplicateTriangles++;

                double area = 0.5 * V3.Cross(m.Verts[b] - m.Verts[a], m.Verts[c] - m.Verts[a]).Len;
                if (area <= areaEps || a == b || b == c || c == a) rep.DegenerateTriangles++;

                AddEdge(a, b, ti); AddEdge(b, c, ti); AddEdge(c, a, ti);
                (vertTris[a] ??= new List<int>(6)).Add(ti);
                (vertTris[b] ??= new List<int>(6)).Add(ti);
                (vertTris[c] ??= new List<int>(6)).Add(ti);
            }

            void AddEdge(int u, int v, int ti)
            {
                dirEdges.TryGetValue((u, v), out int cnt);
                dirEdges[(u, v)] = cnt + 1;
                var key = u < v ? (u, v) : (v, u);
                if (!undirEdgeTris.TryGetValue(key, out var list)) { list = new List<int>(2); undirEdgeTris[key] = list; }
                list.Add(ti);
            }

            foreach (var kv in undirEdgeTris)
            {
                int u = kv.Key.Item1, v = kv.Key.Item2;
                int n = kv.Value.Count;
                if (n == 1) rep.BoundaryEdges++;
                else if (n > 2) rep.NonManifoldEdges++;
                else
                {
                    dirEdges.TryGetValue((u, v), out int fwd);
                    dirEdges.TryGetValue((v, u), out int rev);
                    if (fwd != 1 || rev != 1) rep.InconsistentEdges++;
                }
            }

            // Bowtie vertex check: incident triangles of each vertex must form 1 connected fan via shared edges
            for (int v = 0; v < m.Verts.Length; ++v)
            {
                var tris = vertTris[v];
                if (tris == null || tris.Count <= 1) continue;
                var set = new HashSet<int>(tris);
                var visited = new HashSet<int> { tris[0] };
                var q = new Queue<int>();
                q.Enqueue(tris[0]);
                while (q.Count > 0)
                {
                    int cur = q.Dequeue();
                    var (a, b, c) = m.Tris[cur];
                    int o1 = a == v ? b : a;
                    int o2 = a == v ? c : (b == v ? c : b);
                    EnqueueShared(v, o1);
                    EnqueueShared(v, o2);
                }
                if (visited.Count < tris.Count) rep.BowtieVertices++;

                void EnqueueShared(int x, int y)
                {
                    var key = x < y ? (x, y) : (y, x);
                    if (!undirEdgeTris.TryGetValue(key, out var adj)) return;
                    foreach (int nt in adj)
                        if (set.Contains(nt) && visited.Add(nt)) q.Enqueue(nt);
                }
            }

            // Shell decomposition via BFS across manifold shared edges
            var triShell = new int[m.Tris.Length];
            Array.Fill(triShell, -1);
            var shellTris = new List<List<int>>();
            var shellMins = new List<V3>();
            var shellMaxs = new List<V3>();
            var shellVols = new List<double>();
            V3 center = (m.Min + m.Max) * 0.5;

            for (int ti = 0; ti < m.Tris.Length; ++ti)
            {
                if (triShell[ti] != -1) continue;
                int sid = shellTris.Count;
                var list = new List<int>();
                var q = new Queue<int>();
                triShell[ti] = sid; q.Enqueue(ti);
                double volSum = 0, volComp = 0;
                double mnX = double.PositiveInfinity, mnY = double.PositiveInfinity, mnZ = double.PositiveInfinity;
                double mxX = double.NegativeInfinity, mxY = double.NegativeInfinity, mxZ = double.NegativeInfinity;

                while (q.Count > 0)
                {
                    int cur = q.Dequeue();
                    list.Add(cur);
                    var (a, b, c) = m.Tris[cur];
                    V3 va = m.Verts[a], vb = m.Verts[b], vc = m.Verts[c];
                    UpdateBox(va); UpdateBox(vb); UpdateBox(vc);
                    KahanAdd(ref volSum, ref volComp, V3.Dot(va - center, V3.Cross(vb - center, vc - center)));

                    EnqueueEdge(a, b); EnqueueEdge(b, c); EnqueueEdge(c, a);
                }

                void UpdateBox(V3 p)
                {
                    if (p.X < mnX) mnX = p.X; if (p.X > mxX) mxX = p.X;
                    if (p.Y < mnY) mnY = p.Y; if (p.Y > mxY) mxY = p.Y;
                    if (p.Z < mnZ) mnZ = p.Z; if (p.Z > mxZ) mxZ = p.Z;
                }
                void EnqueueEdge(int x, int y)
                {
                    var key = x < y ? (x, y) : (y, x);
                    if (!undirEdgeTris.TryGetValue(key, out var adj)) return;
                    foreach (int nt in adj)
                        if (triShell[nt] == -1) { triShell[nt] = sid; q.Enqueue(nt); }
                }

                shellTris.Add(list);
                shellMins.Add(new V3(mnX, mnY, mnZ));
                shellMaxs.Add(new V3(mxX, mxY, mxZ));
                shellVols.Add(volSum / 6.0);
            }

            rep.ShellCount = shellTris.Count;
            rep.ShellVolumes = shellVols;
            double volEps = 1e-12 * m.Diag * m.Diag * m.Diag;

            // Classify shells: positive volume = outer part; negative volume = hollow ONLY if nested inside a larger positive shell
            for (int s = 0; s < shellTris.Count; ++s)
            {
                if (shellVols[s] > volEps)
                {
                    rep.OuterShellCount++;
                }
                else if (shellVols[s] < -volEps)
                {
                    // Pick a vertex of shell s and check if strictly inside bbox of any strictly larger positive shell
                    var (a, b, c) = m.Tris[shellTris[s][0]];
                    V3 sample = (m.Verts[a] + m.Verts[b] + m.Verts[c]) * (1.0 / 3.0);
                    bool nested = false;
                    for (int o = 0; o < shellTris.Count; ++o)
                    {
                        if (o == s || shellVols[o] <= Math.Abs(shellVols[s])) continue;
                        V3 omn = shellMins[o], omx = shellMaxs[o];
                        if (sample.X >= omn.X && sample.X <= omx.X &&
                            sample.Y >= omn.Y && sample.Y <= omx.Y &&
                            sample.Z >= omn.Z && sample.Z <= omx.Z)
                        {
                            // Exact ray-parity test against shell o alone
                            if (IsPointInsideShell(m, shellTris[o], sample)) { nested = true; break; }
                        }
                    }
                    if (nested) rep.HollowShellCount++;
                    else rep.InsideOutOuterShells++;
                }
            }

            return rep;
        }

        static bool IsPointInsideShell(RawMesh m, List<int> shellTris, V3 p)
        {
            V3[] rays = {
                new V3(0.922, 0.342, 0.181),
                new V3(0.219, 0.903, 0.377),
                new V3(0.296, 0.204, 0.933)
            };
            int votes = 0;
            for (int r = 0; r < 3; ++r)
            {
                int hits = 0;
                for (int i = 0; i < shellTris.Count; ++i)
                {
                    var (a, b, c) = m.Tris[shellTris[i]];
                    if (RayTriIntersect(p, rays[r], m.Verts[a], m.Verts[b], m.Verts[c], 0, out _)) hits++;
                }
                if ((hits & 1) == 1) votes++;
            }
            return votes >= 2;
        }

        // =========================================================================
        // Area-Weighted Surface Sampling (deterministic, independent)
        // =========================================================================
        public static List<(V3 Pos, int TriIdx)> SampleSurface(RawMesh m, int count, int seed)
        {
            var res = new List<(V3, int)>(count);
            if (m.Tris.Length == 0 || m.TotalArea <= 0) return res;
            double[] cdf = new double[m.Tris.Length];
            double acc = 0;
            for (int i = 0; i < m.Tris.Length; ++i)
            {
                var (a, b, c) = m.Tris[i];
                acc += 0.5 * V3.Cross(m.Verts[b] - m.Verts[a], m.Verts[c] - m.Verts[a]).Len;
                cdf[i] = acc;
            }
            if (acc <= 0) return res;
            var rng = new Random(seed);
            for (int k = 0; k < count; ++k)
            {
                double u = ((k + rng.NextDouble()) / count) * acc;
                int ti = Array.BinarySearch(cdf, u);
                if (ti < 0) ti = ~ti;
                if (ti >= m.Tris.Length) ti = m.Tris.Length - 1;
                double r1 = Math.Sqrt(rng.NextDouble());
                double r2 = rng.NextDouble();
                var (a, b, c) = m.Tris[ti];
                V3 pos = m.Verts[a] * (1.0 - r1) + m.Verts[b] * (r1 * (1.0 - r2)) + m.Verts[c] * (r1 * r2);
                res.Add((pos, ti));
            }
            return res;
        }

        // =========================================================================
        // Judge Repaired Mesh Against Known Analytic Solid (Wave A Part 1 + Step 2)
        // =========================================================================
        public static SolidCheckResult CheckAgainstSolid(
            DMesh3 repaired,
            IAnalyticSolid solid,
            bool requireCleanTopology = true,
            double relVolTol = 0.02,
            double minIoU = 0.95,
            double maxSurfP95Frac = 0.02,
            double maxSurfPeakFrac = 0.06,
            double maxLostSurfaceShare = 0.03,
            bool checkPartAndHollowCounts = true,
            int seed = 1337)
        {
            var res = new SolidCheckResult();
            RawMesh raw = ExtractRaw(repaired);
            res.Topo = CheckTopology(raw);
            res.OuterShells = res.Topo.OuterShellCount;
            res.HollowShells = res.Topo.HollowShellCount;

            if (!res.Topo.AllFinite || res.Topo.TriangleCount == 0)
            {
                res.Passed = false;
                res.FailureReason = res.Topo.FirstDefect();
                return res;
            }

            if (requireCleanTopology && !res.Topo.IsClosedManifoldOriented)
            {
                res.Passed = false;
                res.FailureReason = $"topology: {res.Topo.FirstDefect()}";
                return res;
            }

            // 1. Volume check
            res.RelVolError = Math.Abs(raw.SignedVolume - solid.ExactVolume) / Math.Max(solid.ExactVolume, 1e-12);
            if (raw.SignedVolume <= 0)
            {
                res.Passed = false;
                res.FailureReason = $"inverted/non-positive volume: {raw.SignedVolume:G6} vs expected {solid.ExactVolume:G6}";
                return res;
            }

            var grid = new UniformTriGrid(raw);

            // 2. Explicit inside/outside point witnesses (catches lost parts, filled hollows, bridged gaps)
            if (res.Topo.BoundaryEdges == 0)
            {
                foreach (var p in solid.MustBeInsidePoints)
                    if (!grid.IsInsideParity(p)) res.MustInsideFailed++;
                foreach (var p in solid.MustBeOutsidePoints)
                    if (grid.IsInsideParity(p)) res.MustOutsideFailed++;
            }

            // 3. Random inside/outside IoU across padded bounding box
            int nPts = 512;
            var rng = new Random(seed);
            V3 pad = (solid.Max - solid.Min) * 0.05 + new V3(1e-4, 1e-4, 1e-4);
            V3 bmn = solid.Min - pad, bmx = solid.Max + pad;
            int bothIn = 0, unionIn = 0;
            for (int i = 0; i < nPts; ++i)
            {
                var p = new V3(
                    bmn.X + rng.NextDouble() * (bmx.X - bmn.X),
                    bmn.Y + rng.NextDouble() * (bmx.Y - bmn.Y),
                    bmn.Z + rng.NextDouble() * (bmx.Z - bmn.Z));
                bool expIn = solid.IsInside(p);
                bool actIn = grid.IsInsideParity(p);
                if (expIn && actIn) bothIn++;
                if (expIn || actIn) unionIn++;
            }
            res.VolumeIoU = unionIn > 0 ? (double)bothIn / unionIn : 1.0;

            // 4. Surface distance: repaired -> analytic oracle SDF
            var outSamples = SampleSurface(raw, 400, seed + 1);
            var outDists = new double[outSamples.Count];
            double maxOutDist = 0;
            for (int i = 0; i < outSamples.Count; ++i)
            {
                double d = Math.Abs(solid.SignedDistance(outSamples[i].Pos));
                outDists[i] = d;
                if (d > maxOutDist) maxOutDist = d;
            }
            Array.Sort(outDists);
            double p95Out = outDists.Length > 0 ? outDists[(int)(0.95 * (outDists.Length - 1))] : 0;
            res.OutToOracleP95Frac = p95Out / Math.Max(solid.Diag, 1e-12);
            res.OutToOracleMaxFrac = maxOutDist / Math.Max(solid.Diag, 1e-12);

            // 5. Surface distance: undamaged oracle surface -> repaired mesh (lost surface share)
            var refSamples = SampleSurface(solid.UndamagedRaw, 400, seed + 2);
            double distThresh = Math.Max(maxSurfP95Frac * solid.Diag, 1e-9);
            int lostCount = 0;
            for (int i = 0; i < refSamples.Count; ++i)
            {
                double d = grid.DistanceToPoint(refSamples[i].Pos);
                if (d > distThresh) lostCount++;
            }
            res.OracleToOutLostShare = refSamples.Count > 0 ? (double)lostCount / refSamples.Count : 0;

            // Evaluate failure reasons in clear diagnostic priority order
            var errs = new List<string>();
            if (res.RelVolError > relVolTol)
                errs.Add($"volume err={res.RelVolError:P2} (actual={raw.SignedVolume:G6}, expected={solid.ExactVolume:G6})");
            if (res.MustInsideFailed > 0)
                errs.Add($"lost solid interior ({res.MustInsideFailed}/{solid.MustBeInsidePoints.Count} MustBeInside points outside)");
            if (res.MustOutsideFailed > 0)
                errs.Add($"filled void/gap ({res.MustOutsideFailed}/{solid.MustBeOutsidePoints.Count} MustBeOutside points inside)");
            if (res.Topo.BoundaryEdges == 0 && res.VolumeIoU < minIoU)
                errs.Add($"low point-in-solid IoU={res.VolumeIoU:F3} (< {minIoU:F2})");
            if (res.OutToOracleP95Frac > maxSurfP95Frac || res.OutToOracleMaxFrac > maxSurfPeakFrac)
                errs.Add($"surface deviation out->oracle p95={res.OutToOracleP95Frac:P2} max={res.OutToOracleMaxFrac:P2}");
            if (res.OracleToOutLostShare > maxLostSurfaceShare)
                errs.Add($"lost surface share={res.OracleToOutLostShare:P1} (> {maxLostSurfaceShare:P0})");
            if (checkPartAndHollowCounts && res.Topo.BoundaryEdges == 0)
            {
                if (res.OuterShells != solid.ExpectedParts)
                    errs.Add($"outer parts={res.OuterShells} != expected {solid.ExpectedParts}");
                if (res.HollowShells != solid.ExpectedHollows)
                    errs.Add($"hollows={res.HollowShells} != expected {solid.ExpectedHollows}");
            }

            res.Passed = errs.Count == 0;
            res.FailureReason = string.Join("; ", errs);
            return res;
        }

        // =========================================================================
        // Independent Thingi10K Visible-Surface Judge (Wave A Part 2)
        // =========================================================================
        public static ThingiVerdict JudgeThingi10K(DMesh3 input, DMesh3 output, bool requireCleanTopology = true, int seed = 20261228)
        {
            var v = new ThingiVerdict();
            RawMesh rawIn = ExtractRaw(input);
            RawMesh rawOut = ExtractRaw(output);
            v.OutTopo = CheckTopology(rawOut);
            v.InArea = rawIn.TotalArea;
            v.OutArea = rawOut.TotalArea;
            v.InVolume = rawIn.SignedVolume;
            v.OutVolume = rawOut.SignedVolume;

            if (!v.OutTopo.AllFinite || v.OutTopo.TriangleCount == 0)
            {
                v.Flagged = true; v.Category = "EmptyOrNonFinite"; v.Detail = v.OutTopo.FirstDefect();
                return v;
            }
            if (requireCleanTopology && !v.OutTopo.IsClosedManifoldOriented)
            {
                v.Flagged = true; v.Category = "NotClean"; v.Detail = v.OutTopo.FirstDefect();
                return v;
            }

            double diag = Math.Max(rawIn.Diag, 1e-12);
            var inGrid = new UniformTriGrid(rawIn, 28);
            var outGrid = new UniformTriGrid(rawOut, 28);

            // 1. Visible input surface -> output distance (detects lost visible surface)
            var inSamples = SampleSurface(rawIn, 1200, seed);
            var visDists = new List<double>(inSamples.Count);
            double thresh = 0.02 * diag;
            int lostVis = 0;
            for (int i = 0; i < inSamples.Count; ++i)
            {
                if (!inGrid.IsVisibleFromOutside(inSamples[i].Pos, inSamples[i].TriIdx)) continue;
                double d = outGrid.DistanceToPoint(inSamples[i].Pos);
                visDists.Add(d);
                if (d > thresh) lostVis++;
            }
            v.VisibleSamples = visDists.Count;
            if (visDists.Count > 0)
            {
                visDists.Sort();
                v.LostVisibleShare = (double)lostVis / visDists.Count;
                v.LostVisibleP95Frac = visDists[(int)(0.95 * (visDists.Count - 1))] / diag;
            }

            // 2. Output surface -> input distance (detects added surface & thickening)
            var outSamples = SampleSurface(rawOut, 1200, seed + 17);
            var outDists = new double[outSamples.Count];
            int added = 0;
            double maxAdd = 0;
            for (int i = 0; i < outSamples.Count; ++i)
            {
                double d = inGrid.DistanceToPoint(outSamples[i].Pos);
                outDists[i] = d;
                if (d > thresh) added++;
                if (d > maxAdd) maxAdd = d;
            }
            if (outDists.Length > 0)
            {
                Array.Sort(outDists);
                v.AddedSurfaceShare = (double)added / outDists.Length;
                v.AddedP95Frac = outDists[(int)(0.95 * (outDists.Length - 1))] / diag;
                v.AddedMaxFrac = maxAdd / diag;
                v.MedianOutToInFrac = outDists[outDists.Length / 2] / diag;
            }

            // Bounding-box expansion fraction (thickening indicator)
            double growX = Math.Max(0, rawIn.Min.X - rawOut.Min.X) + Math.Max(0, rawOut.Max.X - rawIn.Max.X);
            double growY = Math.Max(0, rawIn.Min.Y - rawOut.Min.Y) + Math.Max(0, rawOut.Max.Y - rawIn.Max.Y);
            double growZ = Math.Max(0, rawIn.Min.Z - rawOut.Min.Z) + Math.Max(0, rawOut.Max.Z - rawIn.Max.Z);
            v.BBoxGrowthFrac = Math.Max(growX, Math.Max(growY, growZ)) / diag;

            // Classify significant visible surface loss, addition, or thickening
            if (v.LostVisibleShare > 0.05 || v.LostVisibleP95Frac > 0.04)
            {
                v.Flagged = true; v.Category = "LostVisibleSurface";
                v.Detail = $"lostVis={v.LostVisibleShare:P1} (p95={v.LostVisibleP95Frac:P2}), added={v.AddedSurfaceShare:P1}";
            }
            else if (v.MedianOutToInFrac > 0.008 && (v.BBoxGrowthFrac > 0.015 || v.AddedSurfaceShare > 0.10))
            {
                v.Flagged = true; v.Category = "ThickenedSurface";
                v.Detail = $"medianOutToIn={v.MedianOutToInFrac:P2}, bboxGrow={v.BBoxGrowthFrac:P2}, added={v.AddedSurfaceShare:P1}";
            }
            else if (v.AddedSurfaceShare > 0.05 || v.AddedP95Frac > 0.04)
            {
                v.Flagged = true; v.Category = "AddedSurface";
                v.Detail = $"added={v.AddedSurfaceShare:P1} (p95={v.AddedP95Frac:P2}, max={v.AddedMaxFrac:P2}), lostVis={v.LostVisibleShare:P1}";
            }

            return v;
        }
    }
}
