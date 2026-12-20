// Exact-integer primal polyhedral complex and hex transition scheme installer.
// Algorithm ported from mlivesu/cinolib:
//   - include/cinolib/hex_transition_orient.h, hex_transition_orient.cpp
//   - include/cinolib/hex_transition_install.h, hex_transition_install.cpp
// Commit: b042a267eb4d9da309e836cdad9c969cd674734d
// Reference: Livesu, Pitzalis, Cherchi (2021), "Optimal Dual Schemes for Adaptive Grid Based Hexmeshing",
//            ACM Transactions on Graphics 41(2).
//
// Copyright(C) 2016-2021: Marco Livesu, Luca Pitzalis (MIT License)
//
// Permission is hereby granted, free of charge, to any person obtaining a
// copy of this software and associated documentation files (the "Software"),
// to deal in the Software without restriction, including without limitation
// the rights to use, copy, modify, merge, publish, distribute, sublicense,
// and/or sell copies of the Software, and to permit persons to whom the
// Software is furnished to do so, subject to the following conditions:
//
// The above copyright notice and this permission notice shall be included in
// all copies or substantial portions of the Software.
//
// THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
// IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
// FITNESS FOR A PARTICULAR PURPOSE AND NON INFRINGEMENT. IN NO EVENT SHALL THE
// AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
// LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING
// FROM, OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS
// IN THE SOFTWARE.

using System;
using System.Collections.Generic;
using System.Linq;

namespace HexMeshSpike
{
    public static class Dir
    {
        public const int PlusX = 10;
        public const int PlusY = 11;
        public const int PlusZ = 12;
        public const int MinusX = 13;
        public const int MinusY = 14;
        public const int MinusZ = 15;
    }

    public readonly struct Int3x3
    {
        public readonly int M00, M01, M02;
        public readonly int M10, M11, M12;
        public readonly int M20, M21, M22;

        public Int3x3(int m00, int m01, int m02, int m10, int m11, int m12, int m20, int m21, int m22)
        {
            M00 = m00; M01 = m01; M02 = m02;
            M10 = m10; M11 = m11; M12 = m12;
            M20 = m20; M21 = m21; M22 = m22;
        }

        public static readonly Int3x3 Identity = new Int3x3(1, 0, 0, 0, 1, 0, 0, 0, 1);

        public int Det =>
            M00 * (M11 * M22 - M12 * M21)
          - M01 * (M10 * M22 - M12 * M20)
          + M02 * (M10 * M21 - M11 * M20);

        public Int3 ApplyCentered(Int3 p)
        {
            int x = p.X - 10, y = p.Y - 10, z = p.Z - 10;
            return new Int3(
                M00 * x + M01 * y + M02 * z + 10,
                M10 * x + M11 * y + M12 * z + 10,
                M20 * x + M21 * y + M22 * z + 10);
        }

        // Exact 90-degree rotations around +X, +Y, +Z (right-hand rule matching cinolib::mat3d::ROT_3D)
        public static Int3x3 Mul(Int3x3 a, Int3x3 b) => new Int3x3(
            a.M00 * b.M00 + a.M01 * b.M10 + a.M02 * b.M20,
            a.M00 * b.M01 + a.M01 * b.M11 + a.M02 * b.M21,
            a.M00 * b.M02 + a.M01 * b.M12 + a.M02 * b.M22,
            a.M10 * b.M00 + a.M11 * b.M10 + a.M12 * b.M20,
            a.M10 * b.M01 + a.M11 * b.M11 + a.M12 * b.M21,
            a.M10 * b.M02 + a.M11 * b.M12 + a.M12 * b.M22,
            a.M20 * b.M00 + a.M21 * b.M10 + a.M22 * b.M20,
            a.M20 * b.M01 + a.M21 * b.M11 + a.M22 * b.M21,
            a.M20 * b.M02 + a.M21 * b.M12 + a.M22 * b.M22);

        public static Int3x3 RotX90() => new Int3x3(1, 0, 0, 0, 0, -1, 0, 1, 0);
        public static Int3x3 RotXNeg90() => new Int3x3(1, 0, 0, 0, 0, 1, 0, -1, 0);
        public static Int3x3 RotX180() => new Int3x3(1, 0, 0, 0, -1, 0, 0, 0, -1);
        public static Int3x3 RotY90() => new Int3x3(0, 0, 1, 0, 1, 0, -1, 0, 0);
        public static Int3x3 RotYNeg90() => new Int3x3(0, 0, -1, 0, 1, 0, 1, 0, 0);
        public static Int3x3 RotY180() => new Int3x3(-1, 0, 0, 0, 1, 0, 0, 0, -1);
        public static Int3x3 RotZ90() => new Int3x3(0, -1, 0, 1, 0, 0, 0, 0, 1);
        public static Int3x3 RotZNeg90() => new Int3x3(0, 1, 0, -1, 0, 0, 0, 0, 1);
        public static Int3x3 RotZ180() => new Int3x3(-1, 0, 0, 0, -1, 0, 0, 0, 1);

        // Reflect keeps axes present in string, flips absent axes (matching cinolib::reflect).
        public static Int3x3 ReflectKeep(string keep)
        {
            int sx = keep.IndexOf('x') >= 0 ? 1 : -1;
            int sy = keep.IndexOf('y') >= 0 ? 1 : -1;
            int sz = keep.IndexOf('z') >= 0 ? 1 : -1;
            return new Int3x3(sx, 0, 0, 0, sy, 0, 0, 0, sz);
        }
    }

    public readonly struct FaceVertKey : IEquatable<FaceVertKey>
    {
        private readonly int _count;
        private readonly int _a, _b, _c, _d;
        private readonly int[] _extra;
        private readonly int _hash;

        public FaceVertKey(IReadOnlyList<int> verts)
        {
            int n = verts.Count;
            _count = n;
            if (n == 3)
            {
                int a = verts[0], b = verts[1], c = verts[2];
                if (a > b) { int t = a; a = b; b = t; }
                if (b > c) { int t = b; b = c; c = t; }
                if (a > b) { int t = a; a = b; b = t; }
                _a = a; _b = b; _c = c; _d = 0;
                _extra = null;
                unchecked
                {
                    _hash = (((3 * 397) ^ a) * 397 ^ b) * 397 ^ c;
                }
            }
            else if (n == 4)
            {
                int a = verts[0], b = verts[1], c = verts[2], d = verts[3];
                if (a > b) { int t = a; a = b; b = t; }
                if (c > d) { int t = c; c = d; d = t; }
                if (a > c) { int t = a; a = c; c = t; }
                if (b > d) { int t = b; b = d; d = t; }
                if (b > c) { int t = b; b = c; c = t; }
                _a = a; _b = b; _c = c; _d = d;
                _extra = null;
                unchecked
                {
                    int h = (((4 * 397) ^ a) * 397 ^ b) * 397 ^ c;
                    _hash = (h * 397) ^ d;
                }
            }
            else
            {
                _a = _b = _c = _d = 0;
                _extra = new int[n];
                for (int i = 0; i < n; i++) _extra[i] = verts[i];
                Array.Sort(_extra);
                var h = new HashCode();
                h.Add(n);
                for (int i = 0; i < n; i++) h.Add(_extra[i]);
                _hash = h.ToHashCode();
            }
        }

        public bool Equals(FaceVertKey o)
        {
            if (_count != o._count) return false;
            if (_count == 3) return _a == o._a && _b == o._b && _c == o._c;
            if (_count == 4) return _a == o._a && _b == o._b && _c == o._c && _d == o._d;
            if (_extra == null || o._extra == null) return _extra == o._extra;
            for (int i = 0; i < _count; i++)
                if (_extra[i] != o._extra[i]) return false;
            return true;
        }

        public override bool Equals(object o) => o is FaceVertKey k && Equals(k);
        public override int GetHashCode() => _hash;
    }

    /// <summary>
    /// Exact-integer primal polyhedral mesh used to assemble balanced octree leaves
    /// and install Livesu-Pitzalis-Cherchi (2021) dual transition schemes without floating-point tolerances.
    /// </summary>
    public sealed class IntPrimalMesh
    {
        public readonly List<Int3> Verts = new List<Int3>();
        public readonly Dictionary<Int3, int> VertMap = new Dictionary<Int3, int>();

        public readonly List<int[]> Faces = new List<int[]>();
        public readonly Dictionary<FaceVertKey, int> FaceMap = new Dictionary<FaceVertKey, int>();

        public readonly List<(int a, int b)> Edges = new List<(int a, int b)>();
        public readonly Dictionary<EdgeKey, int> EdgeMap = new Dictionary<EdgeKey, int>();

        public readonly List<int[]> PolyFaces = new List<int[]>();
        public readonly List<bool[]> PolyWinding = new List<bool[]>();
        public readonly List<int> PolyLabels = new List<int>();
        public readonly List<bool> PolyAlive = new List<bool>();
        public readonly List<Int3> PolyMin = new List<Int3>();
        public readonly List<int> PolySize = new List<int>(); // exact integer edge length (multiple of 20)
        public readonly Dictionary<FaceVertKey, int> PolyFaceSetMap = new Dictionary<FaceVertKey, int>();

        // Incidence (rebuilt lazily or maintained on add)
        public readonly List<List<int>> V2P = new List<List<int>>();
        public readonly List<List<int>> V2E = new List<List<int>>();
        public readonly List<List<int>> E2P = new List<List<int>>();
        public readonly List<List<int>> F2P = new List<List<int>>();
        public readonly List<List<int>> F2E = new List<List<int>>();
        public readonly List<List<int>> P2V = new List<List<int>>();
        public readonly List<List<int>> P2E = new List<List<int>>();
        public readonly List<HashSet<int>> V2V = new List<HashSet<int>>();
        public readonly List<HashSet<int>> P2P = new List<HashSet<int>>();

        public int GetOrAddVert(Int3 p)
        {
            if (VertMap.TryGetValue(p, out int id)) return id;
            id = Verts.Count;
            Verts.Add(p);
            VertMap[p] = id;
            V2P.Add(new List<int>());
            V2E.Add(new List<int>());
            V2V.Add(new HashSet<int>());
            return id;
        }

        public int FindVert(Int3 p) => VertMap.TryGetValue(p, out int id) ? id : -1;

        public int GetOrAddEdge(int a, int b)
        {
            var ek = new EdgeKey(a, b);
            if (EdgeMap.TryGetValue(ek, out int id)) return id;
            id = Edges.Count;
            Edges.Add((ek.A, ek.B));
            EdgeMap[ek] = id;
            E2P.Add(new List<int>());
            V2E[ek.A].Add(id);
            V2E[ek.B].Add(id);
            V2V[ek.A].Add(ek.B);
            V2V[ek.B].Add(ek.A);
            return id;
        }

        public int FindEdge(int a, int b) => EdgeMap.TryGetValue(new EdgeKey(a, b), out int id) ? id : -1;

        public int GetOrAddFace(int[] fverts)
        {
            var key = new FaceVertKey(fverts);
            if (FaceMap.TryGetValue(key, out int id)) return id;
            id = Faces.Count;
            Faces.Add((int[])fverts.Clone());
            FaceMap[key] = id;
            F2P.Add(new List<int>());
            var fe = new List<int>(fverts.Length);
            for (int i = 0; i < fverts.Length; i++)
                fe.Add(GetOrAddEdge(fverts[i], fverts[(i + 1) % fverts.Length]));
            F2E.Add(fe);
            return id;
        }

        public int FindFace(int[] fverts) => FaceMap.TryGetValue(new FaceVertKey(fverts), out int id) ? id : -1;

        public int AddPoly(int[] faces, bool[] winding, int label, Int3 minCorner = default, int size = 0)
        {
            var pk = new FaceVertKey(faces);
            if (PolyFaceSetMap.TryGetValue(pk, out int existing)) return existing;
            int pid = PolyFaces.Count;
            PolyFaces.Add((int[])faces.Clone());
            PolyWinding.Add((bool[])winding.Clone());
            PolyLabels.Add(label);
            PolyAlive.Add(true);
            PolyMin.Add(minCorner);
            PolySize.Add(size);
            PolyFaceSetMap[pk] = pid;

            var vset = new HashSet<int>();
            var eset = new HashSet<int>();
            var pset = new HashSet<int>();
            foreach (int fid in faces)
            {
                foreach (int other in F2P[fid])
                {
                    pset.Add(other);
                    P2P[other].Add(pid);
                }
                F2P[fid].Add(pid);
                foreach (int vid in Faces[fid]) vset.Add(vid);
                foreach (int eid in F2E[fid]) eset.Add(eid);
            }
            var pv = vset.ToList();
            var pe = eset.ToList();
            P2V.Add(pv);
            P2E.Add(pe);
            P2P.Add(pset);
            foreach (int vid in pv) V2P[vid].Add(pid);
            foreach (int eid in pe) E2P[eid].Add(pid);
            return pid;
        }

        public void AddCube(Int3 minCorner, int size, int label)
        {
            int x0 = minCorner.X, y0 = minCorner.Y, z0 = minCorner.Z;
            int x1 = x0 + size, y1 = y0 + size, z1 = z0 + size;
            int v0 = GetOrAddVert(new Int3(x0, y0, z0));
            int v1 = GetOrAddVert(new Int3(x1, y0, z0));
            int v2 = GetOrAddVert(new Int3(x1, y1, z0));
            int v3 = GetOrAddVert(new Int3(x0, y1, z0));
            int v4 = GetOrAddVert(new Int3(x0, y0, z1));
            int v5 = GetOrAddVert(new Int3(x1, y0, z1));
            int v6 = GetOrAddVert(new Int3(x1, y1, z1));
            int v7 = GetOrAddVert(new Int3(x0, y1, z1));

            int f0 = GetOrAddFace(new[] { v0, v3, v2, v1 });
            int f1 = GetOrAddFace(new[] { v4, v5, v6, v7 });
            int f2 = GetOrAddFace(new[] { v0, v1, v5, v4 });
            int f3 = GetOrAddFace(new[] { v2, v3, v7, v6 });
            int f4 = GetOrAddFace(new[] { v0, v4, v7, v3 });
            int f5 = GetOrAddFace(new[] { v1, v2, v6, v5 });
            AddPoly(new[] { f0, f1, f2, f3, f4, f5 }, new[] { true, true, true, true, true, true }, label, minCorner, size);
        }

        /// <summary>Remove dead polys and compact vertex/edge/face/poly incidence cleanly for dualization.</summary>
        public IntPrimalMesh BuildAliveCompact(HashSet<int> deadPolys)
        {
            var m = new IntPrimalMesh();
            for (int pid = 0; pid < PolyFaces.Count; pid++)
            {
                if (!PolyAlive[pid] || deadPolys.Contains(pid)) continue;
                var oldFaces = PolyFaces[pid];
                var oldW = PolyWinding[pid];
                var nf = new int[oldFaces.Length];
                for (int i = 0; i < oldFaces.Length; i++)
                {
                    var fv = Faces[oldFaces[i]];
                    var nfv = new int[fv.Length];
                    for (int k = 0; k < fv.Length; k++)
                        nfv[k] = m.GetOrAddVert(Verts[fv[k]]);
                    nf[i] = m.GetOrAddFace(nfv);
                }
                m.AddPoly(nf, oldW, PolyLabels[pid], PolyMin[pid], PolySize[pid]);
            }
            return m;
        }

        public int EdgeLengthSq(int eid)
        {
            var (a, b) = Edges[eid];
            Int3 d = Verts[b] - Verts[a];
            return Math.Abs(d.X) + Math.Abs(d.Y) + Math.Abs(d.Z); // L1 length is exact for axis-aligned edges
        }

        public int EdgeOrientation(int vid, int eid)
        {
            var (a, b) = Edges[eid];
            int other = (a == vid) ? b : a;
            Int3 d = Verts[other] - Verts[vid];
            if (d.X > 0 && d.Y == 0 && d.Z == 0) return Dir.PlusX;
            if (d.X < 0 && d.Y == 0 && d.Z == 0) return Dir.MinusX;
            if (d.Y > 0 && d.X == 0 && d.Z == 0) return Dir.PlusY;
            if (d.Y < 0 && d.X == 0 && d.Z == 0) return Dir.MinusY;
            if (d.Z > 0 && d.X == 0 && d.Y == 0) return Dir.PlusZ;
            if (d.Z < 0 && d.X == 0 && d.Y == 0) return Dir.MinusZ;
            throw new InvalidOperationException($"Non-axis-aligned primal edge from {Verts[vid]} to {Verts[other]}");
        }

        public bool PolyContainsVert(int pid, int vid) => P2V[pid].Contains(vid);
        public bool PolyContainsEdge(int pid, int eid) => P2E[pid].Contains(eid);
        public bool FaceContainsVert(int fid, int vid)
        {
            var fv = Faces[fid];
            for (int i = 0; i < fv.Length; i++) if (fv[i] == vid) return true;
            return false;
        }

        public int PolySharedFace(int p0, int p1)
        {
            foreach (int fid in PolyFaces[p0])
            {
                if (F2P[fid].Contains(p1)) return fid;
            }
            return -1;
        }

        public bool VertIsOnSurface(int vid)
        {
            foreach (int eid in V2E[vid])
                if (E2P[eid].Count < 4) return true;
            foreach (int pid in V2P[vid])
            {
                foreach (int fid in PolyFaces[pid])
                {
                    if (F2P[fid].Count == 1 && FaceContainsVert(fid, vid))
                        return true;
                }
            }
            return false;
        }

        /// <summary>Single-pass classification of boundary primal vertices (avoids per-vertex nested incidence scans).</summary>
        public bool[] ComputeSurfaceVerts()
        {
            var onSurf = new bool[Verts.Count];
            for (int eid = 0; eid < Edges.Count; eid++)
            {
                if (E2P[eid].Count < 4)
                {
                    var (a, b) = Edges[eid];
                    onSurf[a] = true;
                    onSurf[b] = true;
                }
            }
            for (int fid = 0; fid < Faces.Count; fid++)
            {
                if (F2P[fid].Count == 1)
                {
                    var fv = Faces[fid];
                    for (int i = 0; i < fv.Length; i++)
                        onSurf[fv[i]] = true;
                }
            }
            return onSurf;
        }

        /// <summary>Order the polys incident to an interior edge cyclically around the edge.</summary>
        public bool TryGetEdgeOrderedPolyRing(int eid, out List<int> ring)
        {
            var polys = E2P[eid];
            ring = new List<int>(polys.Count);
            if (polys.Count == 0) return false;
            var polySet = new HashSet<int>(polys);
            int cur = polys[0];
            ring.Add(cur);
            int prev = -1;
            while (ring.Count < polys.Count)
            {
                int next = -1;
                foreach (int fid in PolyFaces[cur])
                {
                    if (!F2E[fid].Contains(eid)) continue;
                    var fp = F2P[fid];
                    if (fp.Count != 2) return false;
                    int other = (fp[0] == cur) ? fp[1] : fp[0];
                    if (other != prev && polySet.Contains(other))
                    {
                        next = other;
                        break;
                    }
                }
                if (next < 0 || next == ring[0]) return false;
                prev = cur;
                cur = next;
                ring.Add(cur);
            }
            // Verify closure back to ring[0]
            bool closed = false;
            foreach (int fid in PolyFaces[cur])
            {
                if (!F2E[fid].Contains(eid)) continue;
                var fp = F2P[fid];
                if (fp.Count == 2 && (fp[0] == ring[0] || fp[1] == ring[0]))
                {
                    closed = true;
                    break;
                }
            }
            return closed;
        }
    }

    public enum SchemeType
    {
        FlatS,
        ConcS,
        CornS,
        ConvS,
    }

    public sealed class SchemeInfo
    {
        public HexTransition Type;
        public SchemeType SchemeType;
        public int UnitScale; // cellSize / 20
        public List<Int3> TVerts = new List<Int3>();
        public Dictionary<int, bool> Cuts = new Dictionary<int, bool>();
        public List<int> Orientations = new List<int>();
    }

    public static class TransitionInstaller
    {
        static int FindMinRef(IntPrimalMesh m, int vid)
        {
            int minRef = int.MaxValue;
            foreach (int pid in m.V2P[vid])
                if (m.PolyLabels[pid] < minRef) minRef = m.PolyLabels[pid];
            return minRef;
        }

        static int FindMaxRef(IntPrimalMesh m, int vid)
        {
            int maxRef = -1;
            foreach (int pid in m.V2P[vid])
                if (m.PolyLabels[pid] > maxRef) maxRef = m.PolyLabels[pid];
            return maxRef;
        }

        static Int3 MidPoint(Int3 a, Int3 b) => new Int3((a.X + b.X) / 2, (a.Y + b.Y) / 2, (a.Z + b.Z) / 2);

        static int[] GetTransitionVertsDirection(IntPrimalMesh m, bool[] tVerts)
        {
            var dirs = new int[m.Verts.Count];
            for (int vid = 0; vid < m.Verts.Count; vid++)
            {
                if (!tVerts[vid]) continue;
                if (m.V2P[vid].Count == 8)
                {
                    int maxLen = 0;
                    foreach (int eid in m.V2E[vid])
                    {
                        if (m.E2P[eid].Count == 4)
                        {
                            int len = m.EdgeLengthSq(eid);
                            if (len > maxLen)
                            {
                                maxLen = len;
                                dirs[vid] = m.EdgeOrientation(vid, eid);
                            }
                        }
                    }
                }
                else
                {
                    int maxLen = 0;
                    foreach (int eid in m.V2E[vid])
                    {
                        var (a, b) = m.Edges[eid];
                        Int3 mid = MidPoint(m.Verts[a], m.Verts[b]);
                        int len = m.EdgeLengthSq(eid);
                        if (len > maxLen && m.FindVert(mid) < 0)
                        {
                            maxLen = len;
                            dirs[vid] = m.EdgeOrientation(vid, eid);
                        }
                    }
                }
            }
            return dirs;
        }

        static int FindMiddleVid(IntPrimalMesh m, int v0, int v1)
        {
            Int3 mid = MidPoint(m.Verts[v0], m.Verts[v1]);
            foreach (int adjV in m.V2V[v0])
                if (m.Verts[adjV] == mid) return adjV;
            return -1;
        }

        static void MarkConcaveVert(IntPrimalMesh m, int[] tVerts, int[] tDirs, Dictionary<int, SchemeInfo> poly2scheme)
        {
            int minRef = FindMinRef(m, tVerts[0]);
            var cluster = new HashSet<int>();
            foreach (int vid in tVerts)
                foreach (int pid in m.V2P[vid])
                    if (m.PolyLabels[pid] == minRef) cluster.Add(pid);

            var flats = new HashSet<int>(cluster);
            int concave = -1;
            int concVert = -1;
            var adjsV = new List<int>();

            foreach (int pid in cluster)
            {
                if (m.PolyContainsVert(pid, tVerts[0]) &&
                    m.PolyContainsVert(pid, tVerts[1]) &&
                    m.PolyContainsVert(pid, tVerts[2]))
                {
                    concave = pid;
                    var rem = new HashSet<int>(m.P2V[pid]);
                    foreach (int tv in tVerts)
                    {
                        foreach (int av in m.V2V[tv])
                            if (m.PolyContainsVert(pid, av)) rem.Remove(av);
                        rem.Remove(tv);
                    }
                    if (rem.Count != 1)
                        throw new InvalidOperationException($"MarkConcaveVert: expected 1 remaining corner, got {rem.Count}");
                    concVert = rem.First();
                    foreach (int av in m.V2V[concVert])
                        if (m.PolyContainsVert(concave, av)) adjsV.Add(av);
                    if (adjsV.Count != 3)
                        throw new InvalidOperationException($"MarkConcaveVert: expected 3 adj corners, got {adjsV.Count}");
                    break;
                }
            }
            if (concave < 0) return;

            var v2cut = new Dictionary<int, bool>();
            if (!poly2scheme.TryGetValue(concave, out var existing) ||
                existing.Type == HexTransition.Flat ||
                existing.Type == HexTransition.Flat_Convex ||
                existing.Type == HexTransition.Vert_side ||
                existing.Type == HexTransition.Vert_side_WB)
            {
                var info = new SchemeInfo
                {
                    Type = HexTransition.Vert_center,
                    UnitScale = m.PolySize[concave] / TransitionSchemesData.GridScale,
                    SchemeType = SchemeType.CornS,
                };
                int numCuts = 0;
                foreach (int vid in adjsV)
                {
                    int eid = m.FindEdge(concVert, vid);
                    int ori = m.EdgeOrientation(concVert, eid);
                    if (ori > Dir.PlusZ) ori -= 3;

                    int midVid = FindMiddleVid(m, vid, concVert);
                    if (midVid < 0) throw new InvalidOperationException("MarkConcaveVert: missing middle vertex");
                    var refs = new HashSet<int>();
                    foreach (int adj in m.V2P[midVid]) refs.Add(m.PolyLabels[adj]);

                    if (refs.Count > 1)
                    {
                        numCuts++;
                        v2cut[vid] = true;
                        info.Cuts[ori] = true;
                    }
                    else
                    {
                        v2cut[vid] = false;
                        info.Cuts[ori] = false;
                    }
                }
                if (numCuts == 1) info.Type = HexTransition.Vert_center_WB_1;
                else if (numCuts == 2) info.Type = HexTransition.Vert_center_WB_2;
                else if (numCuts == 3) info.Type = HexTransition.Vert_center_WB_3;

                info.Orientations.Add(tDirs[tVerts[0]]);
                info.Orientations.Add(tDirs[tVerts[1]]);
                info.Orientations.Add(tDirs[tVerts[2]]);
                info.TVerts.Add(m.Verts[concVert]);
                poly2scheme[concave] = info;
            }
            flats.Remove(concave);

            int lateralY = Dir.MinusY;
            if (tDirs[tVerts[0]] == Dir.PlusY || tDirs[tVerts[1]] == Dir.PlusY || tDirs[tVerts[2]] == Dir.PlusY)
                lateralY = Dir.PlusY;

            // Sides
            foreach (int pid in m.P2P[concave])
            {
                bool canAssign = !poly2scheme.TryGetValue(pid, out var q) ||
                    (q.SchemeType == SchemeType.CornS &&
                     q.Type != HexTransition.Vert_center &&
                     q.Type != HexTransition.Vert_center_WB_1 &&
                     q.Type != HexTransition.Vert_center_WB_2 &&
                     q.Type != HexTransition.Vert_center_WB_3);
                if (canAssign)
                {
                    var info = new SchemeInfo
                    {
                        SchemeType = SchemeType.CornS,
                        UnitScale = m.PolySize[pid] / TransitionSchemesData.GridScale,
                    };
                    foreach (var kv in v2cut)
                    {
                        if (!m.PolyContainsVert(pid, kv.Key)) continue;
                        bool isCut = false;
                        foreach (int vid in m.V2V[kv.Key])
                        {
                            if (!m.PolyContainsVert(pid, vid)) continue;
                            int midVid = FindMiddleVid(m, kv.Key, vid);
                            if (midVid < 0) continue;
                            var refs = new HashSet<int>();
                            foreach (int adj in m.V2P[midVid]) refs.Add(m.PolyLabels[adj]);
                            if (refs.Count > 1) { isCut = true; break; }
                        }
                        info.Type = isCut ? HexTransition.Vert_side_WB : HexTransition.Vert_side;
                    }

                    int sf = m.PolySharedFace(pid, concave);
                    if (sf >= 0)
                    {
                        foreach (int vid in m.Faces[sf])
                        {
                            if (vid == tVerts[0] || vid == tVerts[1] || vid == tVerts[2])
                                info.Orientations.Add(tDirs[vid]);
                            else
                            {
                                int currRef = m.PolyLabels[pid];
                                var refs = new HashSet<int>();
                                foreach (int adj in m.V2P[vid])
                                    if (m.PolyLabels[adj] >= currRef) refs.Add(m.PolyLabels[adj]);
                                if (refs.Count >= 2) info.TVerts.Add(m.Verts[vid]);
                            }
                        }
                    }
                    info.Orientations.Add(lateralY);
                    if (info.Orientations.Count >= 3 && info.TVerts.Count >= 1)
                        poly2scheme[pid] = info;
                }
                flats.Remove(pid);
            }

            // Flats
            foreach (int pid in flats)
            {
                if (poly2scheme.ContainsKey(pid)) continue;
                var info = new SchemeInfo
                {
                    Type = HexTransition.Flat,
                    SchemeType = SchemeType.CornS,
                    UnitScale = m.PolySize[pid] / TransitionSchemesData.GridScale,
                };
                if (m.PolyContainsVert(pid, tVerts[0]))
                {
                    info.Orientations.Add(tDirs[tVerts[0]]);
                    info.Orientations.Add(tDirs[tVerts[1]]);
                    info.Orientations.Add(tDirs[tVerts[2]]);
                    info.TVerts.Add(m.Verts[tVerts[0]]);
                }
                else if (m.PolyContainsVert(pid, tVerts[1]))
                {
                    info.Orientations.Add(tDirs[tVerts[1]]);
                    info.Orientations.Add(tDirs[tVerts[0]]);
                    info.Orientations.Add(tDirs[tVerts[2]]);
                    info.TVerts.Add(m.Verts[tVerts[1]]);
                }
                else if (m.PolyContainsVert(pid, tVerts[2]))
                {
                    info.Orientations.Add(tDirs[tVerts[2]]);
                    info.Orientations.Add(tDirs[tVerts[0]]);
                    info.Orientations.Add(tDirs[tVerts[1]]);
                    info.TVerts.Add(m.Verts[tVerts[2]]);
                }
                poly2scheme[pid] = info;
            }
        }

        static void MarkConcaveEdge(IntPrimalMesh m, int[] tVerts, int[] tDirs, Dictionary<int, SchemeInfo> poly2scheme)
        {
            var inter = new List<int>();
            foreach (int v in m.V2V[tVerts[0]])
                if (m.V2V[tVerts[1]].Contains(v)) inter.Add(v);
            if (inter.Count == 0 || inter.Count > 2) return;

            int refLvl = 0;
            foreach (int pid in m.V2P[tVerts[0]])
            {
                if (m.PolyContainsVert(pid, tVerts[1])) { refLvl = m.PolyLabels[pid]; break; }
            }

            int concEdgeVid = -1;
            foreach (int vid in inter)
            {
                var refs = new HashSet<int>();
                foreach (int pid in m.V2P[vid])
                    if (refLvl <= m.PolyLabels[pid]) refs.Add(m.PolyLabels[pid]);
                if (refs.Count == 2 || refs.Count == 3) { concEdgeVid = vid; break; }
            }
            if (concEdgeVid < 0) return;

            var concaves = new List<int>();
            int minRef = FindMinRef(m, concEdgeVid);

            foreach (int pid in m.V2P[concEdgeVid])
            {
                if (!m.PolyContainsVert(pid, tVerts[0]) || !m.PolyContainsVert(pid, tVerts[1])) continue;
                if (m.PolyLabels[pid] != minRef) continue;
                if (!poly2scheme.TryGetValue(pid, out var q) || q.Type == HexTransition.Flat || q.Type == HexTransition.Flat_Convex)
                {
                    int orient = -1;
                    int eidToCheck = -1;
                    foreach (int eid in m.V2E[concEdgeVid])
                    {
                        if (!m.PolyContainsEdge(pid, eid)) continue;
                        int eo = m.EdgeOrientation(concEdgeVid, eid);
                        if (eo != tDirs[tVerts[0]] && eo != tDirs[tVerts[1]])
                        {
                            orient = eo;
                            eidToCheck = eid;
                            break;
                        }
                    }
                    if (eidToCheck < 0) continue;
                    var (ea, eb) = m.Edges[eidToCheck];
                    int midVid = FindMiddleVid(m, concEdgeVid, ea == concEdgeVid ? eb : ea);
                    bool isNested = false;
                    if (midVid >= 0)
                    {
                        var refs = new HashSet<int>();
                        foreach (int adj in m.V2P[midVid]) refs.Add(m.PolyLabels[adj]);
                        isNested = refs.Count > 1;
                    }

                    concaves.Add(pid);
                    var info = new SchemeInfo
                    {
                        Type = isNested ? HexTransition.Edge_WB : HexTransition.Edge,
                        UnitScale = m.PolySize[pid] / TransitionSchemesData.GridScale,
                        SchemeType = SchemeType.ConcS,
                    };
                    info.TVerts.Add(m.Verts[concEdgeVid]);
                    info.Orientations.Add(orient);
                    poly2scheme[pid] = info;
                }
            }

            for (int i = 0; i < 2; i++)
            {
                foreach (int pid in m.V2P[tVerts[i]])
                {
                    if (m.PolyContainsVert(pid, concEdgeVid) || m.PolyLabels[pid] != minRef) continue;
                    if (poly2scheme.ContainsKey(pid)) continue;
                    var info = new SchemeInfo
                    {
                        Type = HexTransition.Flat,
                        UnitScale = m.PolySize[pid] / TransitionSchemesData.GridScale,
                        SchemeType = SchemeType.ConcS,
                    };
                    foreach (int adj in m.P2P[pid])
                    {
                        if (m.PolyContainsVert(adj, tVerts[i])) continue;
                        if (poly2scheme.TryGetValue(adj, out var q) &&
                            (q.Type == HexTransition.Edge_WB || q.Type == HexTransition.Edge ||
                             q.Type == HexTransition.Vert_side || q.Type == HexTransition.Vert_side_WB ||
                             q.Type == HexTransition.Flat_Convex))
                        {
                            info.Type = HexTransition.Flat_Convex;
                        }
                    }
                    info.TVerts.Add(m.Verts[tVerts[i]]);
                    info.Orientations.Add(tDirs[tVerts[i]]);
                    info.Orientations.Add(tDirs[tVerts[(i + 1) & 1]]);
                    poly2scheme[pid] = info;
                }
            }

            foreach (int concave in concaves)
            {
                foreach (int adj in m.P2P[concave])
                {
                    if (m.PolyContainsVert(adj, tVerts[0]) || m.PolyContainsVert(adj, tVerts[1])) continue;
                    if (poly2scheme.TryGetValue(adj, out var q) && q.Type == HexTransition.Flat)
                        q.Type = HexTransition.Flat_Convex;
                }
            }
        }

        static void MarkConvex(IntPrimalMesh m, int[] tVerts, int[] tDirs, Dictionary<int, SchemeInfo> poly2scheme)
        {
            int convEdgeVert = tVerts[2];
            int minRef = FindMinRef(m, convEdgeVert);
            var adj1 = new HashSet<int>(m.V2P[tVerts[0]]);
            foreach (int p in m.V2P[tVerts[1]])
                if (adj1.Contains(p)) return;

            foreach (int pid in m.V2P[convEdgeVert])
            {
                if (m.PolyLabels[pid] != minRef) continue;
                if (m.PolyContainsVert(pid, tVerts[0]) || m.PolyContainsVert(pid, tVerts[1])) continue;

                int orient = -1;
                foreach (int eid in m.V2E[convEdgeVert])
                {
                    if (!m.PolyContainsEdge(pid, eid)) continue;
                    int eo = m.EdgeOrientation(convEdgeVert, eid);
                    if (eo != tDirs[tVerts[0]] && eo != tDirs[tVerts[1]]) { orient = eo; break; }
                }
                if (orient < 0) continue;

                if (!poly2scheme.TryGetValue(pid, out var q))
                {
                    var info = new SchemeInfo
                    {
                        Type = HexTransition.Convex_1,
                        SchemeType = SchemeType.ConvS,
                        UnitScale = m.PolySize[pid] / TransitionSchemesData.GridScale,
                    };
                    info.Cuts[orient] = true;
                    info.TVerts.Add(m.Verts[convEdgeVert]);
                    info.Orientations.Add(orient);
                    poly2scheme[pid] = info;
                }
                else if (q.Type == HexTransition.Convex_1)
                {
                    q.Type = HexTransition.Convex_2;
                    q.Cuts[orient] = true;
                    q.TVerts.Add(m.Verts[convEdgeVert]);
                }
                else if (q.Type == HexTransition.Convex_2)
                {
                    q.Type = HexTransition.Convex_3;
                    q.Cuts[orient] = true;
                    q.TVerts.Add(m.Verts[convEdgeVert]);
                }
            }
        }

        static void MarkFlat(IntPrimalMesh m, int tVert, int[] tDirs, Dictionary<int, SchemeInfo> poly2scheme)
        {
            int minRef = FindMinRef(m, tVert);
            foreach (int pid in m.V2P[tVert])
            {
                if (m.PolyLabels[pid] != minRef) continue;
                if (!poly2scheme.TryGetValue(pid, out var q))
                {
                    var info = new SchemeInfo
                    {
                        Type = HexTransition.Flat,
                        UnitScale = m.PolySize[pid] / TransitionSchemesData.GridScale,
                        SchemeType = SchemeType.FlatS,
                    };
                    info.Orientations.Add(tDirs[tVert]);
                    info.TVerts.Add(m.Verts[tVert]);
                    poly2scheme[pid] = info;
                }
                else if (q.Type == HexTransition.Flat || q.Type == HexTransition.Convex_1 ||
                         q.Type == HexTransition.Convex_2 || q.Type == HexTransition.Convex_3)
                {
                    var info = new SchemeInfo
                    {
                        Type = HexTransition.Flat_Convex,
                        UnitScale = m.PolySize[pid] / TransitionSchemesData.GridScale,
                        SchemeType = SchemeType.FlatS,
                    };
                    info.Orientations.Add(tDirs[tVert]);
                    info.TVerts.Add(m.Verts[tVert]);
                    poly2scheme[pid] = info;

                    foreach (int adj in m.P2P[pid])
                    {
                        if (poly2scheme.TryGetValue(adj, out var aq) && aq.Type == HexTransition.Flat &&
                            (aq.SchemeType == SchemeType.ConcS || aq.SchemeType == SchemeType.CornS))
                        {
                            aq.Type = HexTransition.Flat_Convex;
                        }
                    }
                }
            }
        }

        static void CutFlats(IntPrimalMesh m, Dictionary<int, SchemeInfo> poly2scheme)
        {
            var queue = new Queue<int>(poly2scheme.Keys);
            while (queue.Count > 0)
            {
                int id = queue.Dequeue();
                var info = poly2scheme[id];
                if (info.Type == HexTransition.Flat_Convex)
                {
                    foreach (int adj in m.P2P[id])
                    {
                        if (poly2scheme.TryGetValue(adj, out var aq) && aq.Type == HexTransition.Flat &&
                            (aq.SchemeType == SchemeType.ConcS || aq.SchemeType == SchemeType.CornS))
                        {
                            if (info.TVerts[0] != aq.TVerts[0])
                            {
                                aq.Type = HexTransition.Flat_Convex;
                                queue.Enqueue(adj);
                            }
                        }
                    }
                }
                if (info.Type == HexTransition.Flat && info.SchemeType == SchemeType.CornS)
                {
                    int numAdjConcLat = 0;
                    foreach (int adj in m.P2P[id])
                    {
                        if (poly2scheme.TryGetValue(adj, out var aq) &&
                            (aq.Type == HexTransition.Vert_side || aq.Type == HexTransition.Vert_side_WB))
                        {
                            numAdjConcLat++;
                        }
                    }
                    if (numAdjConcLat > 2)
                    {
                        info.Type = HexTransition.Flat_Convex;
                        queue.Enqueue(id);
                    }
                }
            }
        }

        static Int3[] TransformAndPlace(TransitionSchemeDef def, Int3x3 mat, Int3 polyMin, int unitScale)
        {
            var outV = new Int3[def.Verts.Length];
            for (int i = 0; i < def.Verts.Length; i++)
            {
                Int3 p = mat.ApplyCentered(def.Verts[i]);
                outV[i] = new Int3(polyMin.X + p.X * unitScale, polyMin.Y + p.Y * unitScale, polyMin.Z + p.Z * unitScale);
            }
            return outV;
        }

        static bool TryMatchReflections(TransitionSchemeDef def, Int3x3 baseMat, Int3 polyMin, int unitScale, Int3 targetV0, out Int3x3 found)
        {
            string[] keeps = { "x", "y", "z", "xy", "xz", "yz" };
            foreach (string k in keeps)
            {
                var m = Int3x3.Mul(Int3x3.ReflectKeep(k), baseMat);
                Int3 p0 = m.ApplyCentered(def.Verts[0]);
                var placed0 = new Int3(polyMin.X + p0.X * unitScale, polyMin.Y + p0.Y * unitScale, polyMin.Z + p0.Z * unitScale);
                if (placed0 == targetV0) { found = m; return true; }
            }
            found = baseMat;
            return false;
        }

        static bool TryMatchAllCubeSymmetries(TransitionSchemeDef def, Int3 polyMin, int unitScale,
                                               Func<Int3[], bool> predicate, out Int3x3 found)
        {
            // All 48 orthogonal signed-permutation matrices (O_h); proper rotations checked first.
            int[][] perms =
            {
                new[]{0,1,2}, new[]{0,2,1}, new[]{1,0,2}, new[]{1,2,0}, new[]{2,0,1}, new[]{2,1,0}
            };
            var test = new Int3[def.Verts.Length];
            for (int pass = 0; pass < 2; pass++)
            {
                bool wantProper = (pass == 0);
                foreach (var pm in perms)
                {
                    for (int s0 = -1; s0 <= 1; s0 += 2)
                    for (int s1 = -1; s1 <= 1; s1 += 2)
                    for (int s2 = -1; s2 <= 1; s2 += 2)
                    {
                        var rows = new int[3, 3];
                        rows[0, pm[0]] = s0;
                        rows[1, pm[1]] = s1;
                        rows[2, pm[2]] = s2;
                        var m = new Int3x3(
                            rows[0,0], rows[0,1], rows[0,2],
                            rows[1,0], rows[1,1], rows[1,2],
                            rows[2,0], rows[2,1], rows[2,2]);
                        if ((m.Det > 0) != wantProper) continue;
                        for (int i = 0; i < def.Verts.Length; i++)
                        {
                            Int3 p = m.ApplyCentered(def.Verts[i]);
                            test[i] = new Int3(polyMin.X + p.X * unitScale, polyMin.Y + p.Y * unitScale, polyMin.Z + p.Z * unitScale);
                        }
                        if (predicate(test)) { found = m; return true; }
                    }
                }
            }
            found = Int3x3.Identity;
            return false;
        }

        static Int3x3 OrientSchemeExact(TransitionSchemeDef def, SchemeInfo info, Int3 polyMin)
        {
            int s = info.UnitScale;
            Int3x3 mat = Int3x3.Identity;
            bool HasCut(int d) => info.Cuts.TryGetValue(d, out bool b) && b;

            Int3 Place(int vid, Int3x3 m)
            {
                Int3 p = m.ApplyCentered(def.Verts[vid]);
                return new Int3(polyMin.X + p.X * s, polyMin.Y + p.Y * s, polyMin.Z + p.Z * s);
            }

            if (info.Type == HexTransition.Flat || info.Type == HexTransition.Flat_Convex)
            {
                if (info.SchemeType == SchemeType.FlatS)
                {
                    mat = info.Orientations[0] switch
                    {
                        Dir.PlusY => Int3x3.Identity,
                        Dir.PlusX => Int3x3.RotZNeg90(),
                        Dir.PlusZ => Int3x3.RotX90(),
                        Dir.MinusX => Int3x3.RotZ90(),
                        Dir.MinusY => Int3x3.RotZ180(),
                        Dir.MinusZ => Int3x3.RotXNeg90(),
                        _ => Int3x3.Identity
                    };
                }
                else if (info.SchemeType == SchemeType.ConcS)
                {
                    int o0 = info.Orientations[0], o1 = info.Orientations[1];
                    switch (o0)
                    {
                        case Dir.PlusX:
                            mat = Int3x3.RotZNeg90();
                            if (o1 == Dir.PlusZ) mat = Int3x3.Mul(Int3x3.RotXNeg90(), mat);
                            else if (o1 == Dir.MinusY) mat = Int3x3.Mul(Int3x3.RotX180(), mat);
                            else if (o1 == Dir.MinusZ) mat = Int3x3.Mul(Int3x3.RotX90(), mat);
                            break;
                        case Dir.PlusY:
                            if (o1 == Dir.PlusZ) mat = Int3x3.RotY90();
                            else if (o1 == Dir.MinusX) mat = Int3x3.RotY180();
                            else if (o1 == Dir.MinusZ) mat = Int3x3.RotYNeg90();
                            break;
                        case Dir.PlusZ:
                            mat = Int3x3.RotX90();
                            if (o1 == Dir.PlusY) mat = Int3x3.Mul(Int3x3.RotZNeg90(), mat);
                            else if (o1 == Dir.MinusX) mat = Int3x3.Mul(Int3x3.RotZ180(), mat);
                            else if (o1 == Dir.MinusY) mat = Int3x3.Mul(Int3x3.RotZ90(), mat);
                            break;
                        case Dir.MinusX:
                            mat = Int3x3.RotZ90();
                            if (o1 == Dir.PlusZ) mat = Int3x3.Mul(Int3x3.RotX90(), mat);
                            else if (o1 == Dir.MinusY) mat = Int3x3.Mul(Int3x3.RotX180(), mat);
                            else if (o1 == Dir.MinusZ) mat = Int3x3.Mul(Int3x3.RotXNeg90(), mat);
                            break;
                        case Dir.MinusY:
                            mat = Int3x3.RotZ180();
                            if (o1 == Dir.MinusZ) mat = Int3x3.Mul(Int3x3.RotY90(), mat);
                            else if (o1 == Dir.PlusX) mat = Int3x3.Mul(Int3x3.RotY180(), mat);
                            else if (o1 == Dir.PlusZ) mat = Int3x3.Mul(Int3x3.RotYNeg90(), mat);
                            break;
                        case Dir.MinusZ:
                            mat = Int3x3.RotXNeg90();
                            if (o1 == Dir.MinusY) mat = Int3x3.Mul(Int3x3.RotZNeg90(), mat);
                            else if (o1 == Dir.PlusX) mat = Int3x3.Mul(Int3x3.RotZ180(), mat);
                            else if (o1 == Dir.PlusY) mat = Int3x3.Mul(Int3x3.RotZ90(), mat);
                            break;
                    }
                }
                else if (info.SchemeType == SchemeType.CornS)
                {
                    int o0 = info.Orientations[0];
                    int o1 = info.Orientations[1], o2 = info.Orientations[2];
                    if (o1 > o2) (o1, o2) = (o2, o1);
                    switch (o0)
                    {
                        case Dir.PlusX:
                            mat = Int3x3.Mul(Int3x3.ReflectKeep("xz"), Int3x3.RotZNeg90());
                            if (o1 == Dir.PlusY && o2 == Dir.MinusZ) mat = Int3x3.Mul(Int3x3.ReflectKeep("xy"), mat);
                            else if (o1 == Dir.PlusZ && o2 == Dir.MinusY) mat = Int3x3.Mul(Int3x3.ReflectKeep("xz"), mat);
                            else if (o1 == Dir.MinusY && o2 == Dir.MinusZ) mat = Int3x3.Mul(Int3x3.ReflectKeep("xz"), Int3x3.Mul(Int3x3.ReflectKeep("xy"), mat));
                            break;
                        case Dir.PlusY:
                            mat = Int3x3.Mul(Int3x3.ReflectKeep("xy"), Int3x3.RotY90());
                            if (o1 == Dir.PlusX && o2 == Dir.MinusZ) mat = Int3x3.Mul(Int3x3.ReflectKeep("xy"), mat);
                            else if (o1 == Dir.MinusX && o2 == Dir.MinusZ) mat = Int3x3.Mul(Int3x3.ReflectKeep("y"), mat);
                            else if (o1 == Dir.PlusZ && o2 == Dir.MinusX) mat = Int3x3.Mul(Int3x3.ReflectKeep("yz"), mat);
                            break;
                        case Dir.PlusZ:
                            mat = Int3x3.Mul(Int3x3.ReflectKeep("xz"), Int3x3.RotX90());
                            if (o1 == Dir.PlusY && o2 == Dir.MinusX) mat = Int3x3.Mul(Int3x3.ReflectKeep("yz"), mat);
                            else if (o1 == Dir.PlusX && o2 == Dir.MinusY) mat = Int3x3.Mul(Int3x3.ReflectKeep("xz"), mat);
                            else if (o1 == Dir.MinusX && o2 == Dir.MinusY) mat = Int3x3.Mul(Int3x3.ReflectKeep("xz"), Int3x3.Mul(Int3x3.ReflectKeep("yz"), mat));
                            break;
                        case Dir.MinusX:
                            mat = Int3x3.RotZ90();
                            if (o1 == Dir.PlusY && o2 == Dir.MinusZ) mat = Int3x3.Mul(Int3x3.ReflectKeep("xy"), mat);
                            else if (o1 == Dir.PlusZ && o2 == Dir.MinusY) mat = Int3x3.Mul(Int3x3.ReflectKeep("xz"), mat);
                            else if (o1 == Dir.MinusY && o2 == Dir.MinusZ) mat = Int3x3.Mul(Int3x3.ReflectKeep("xz"), Int3x3.Mul(Int3x3.ReflectKeep("yz"), mat));
                            break;
                        case Dir.MinusY:
                            mat = Int3x3.Mul(Int3x3.ReflectKeep("xz"), Int3x3.Mul(Int3x3.ReflectKeep("xy"), Int3x3.RotY90()));
                            if (o1 == Dir.PlusX && o2 == Dir.MinusZ) mat = Int3x3.Mul(Int3x3.ReflectKeep("xy"), mat);
                            else if (o1 == Dir.MinusX && o2 == Dir.MinusZ) mat = Int3x3.Mul(Int3x3.ReflectKeep("y"), mat);
                            else if (o1 == Dir.PlusZ && o2 == Dir.MinusX) mat = Int3x3.Mul(Int3x3.ReflectKeep("yz"), mat);
                            break;
                        case Dir.MinusZ:
                            mat = Int3x3.RotXNeg90();
                            if (o1 == Dir.PlusY && o2 == Dir.MinusX) mat = Int3x3.Mul(Int3x3.ReflectKeep("yz"), mat);
                            else if (o1 == Dir.PlusX && o2 == Dir.MinusY) mat = Int3x3.Mul(Int3x3.ReflectKeep("xz"), mat);
                            else if (o1 == Dir.MinusX && o2 == Dir.MinusY) mat = Int3x3.Mul(Int3x3.ReflectKeep("xz"), Int3x3.Mul(Int3x3.ReflectKeep("yz"), mat));
                            break;
                    }
                }
                if (Place(0, mat) != info.TVerts[0] && TryMatchReflections(def, mat, polyMin, s, info.TVerts[0], out var refMat))
                    mat = refMat;
                return mat;
            }

            if (info.Type == HexTransition.Convex_1)
            {
                mat = info.Orientations[0] switch
                {
                    Dir.PlusY => Int3x3.Identity,
                    Dir.PlusX => Int3x3.RotZNeg90(),
                    Dir.PlusZ => Int3x3.RotX90(),
                    Dir.MinusX => Int3x3.RotZ90(),
                    Dir.MinusY => Int3x3.RotZ180(),
                    Dir.MinusZ => Int3x3.RotXNeg90(),
                    _ => Int3x3.Identity
                };
                if (Place(0, mat) != info.TVerts[0] && TryMatchReflections(def, mat, polyMin, s, info.TVerts[0], out var refMat))
                    mat = refMat;
                return mat;
            }

            if (info.Type == HexTransition.Convex_2)
            {
                bool Matches(Int3 v0, Int3 v4) =>
                    (info.TVerts[0] == v0 && info.TVerts[1] == v4) ||
                    (info.TVerts[0] == v4 && info.TVerts[1] == v0);
                if (Matches(Place(0, mat), Place(4, mat))) return mat;
                if (TryMatchAllCubeSymmetries(def, polyMin, s, v => Matches(v[0], v[4]), out var sym))
                    return sym;
                throw new InvalidOperationException("Failed to orient Convex_2 scheme");
            }

            if (info.Type == HexTransition.Convex_3)
            {
                if (HasCut(Dir.PlusX) && HasCut(Dir.PlusY) && HasCut(Dir.PlusZ)) mat = Int3x3.RotY180();
                else if (HasCut(Dir.PlusX) && HasCut(Dir.PlusZ) && HasCut(Dir.MinusY)) mat = Int3x3.Mul(Int3x3.RotY180(), Int3x3.RotXNeg90());
                else if (HasCut(Dir.PlusZ) && HasCut(Dir.MinusX) && HasCut(Dir.MinusY)) mat = Int3x3.Mul(Int3x3.RotZ90(), Int3x3.RotY90());
                else if (HasCut(Dir.PlusX) && HasCut(Dir.MinusY) && HasCut(Dir.MinusZ)) mat = Int3x3.Mul(Int3x3.RotY180(), Int3x3.RotX180());
                else if (HasCut(Dir.PlusX) && HasCut(Dir.PlusY) && HasCut(Dir.MinusZ)) mat = Int3x3.RotYNeg90();
                else if (HasCut(Dir.PlusY) && HasCut(Dir.PlusZ) && HasCut(Dir.MinusX)) mat = Int3x3.RotX90();
                else if (HasCut(Dir.MinusX) && HasCut(Dir.MinusY) && HasCut(Dir.MinusZ)) mat = Int3x3.RotZ90();
                else mat = Int3x3.Identity;
                return mat;
            }

            if (info.Type == HexTransition.Edge || info.Type == HexTransition.Edge_WB)
            {
                mat = Int3x3.ReflectKeep("xz");
                switch (info.Orientations[0])
                {
                    case Dir.PlusY: mat = Int3x3.Mul(Int3x3.ReflectKeep("xz"), mat); break;
                    case Dir.PlusX: mat = Int3x3.Mul(Int3x3.ReflectKeep("yz"), Int3x3.Mul(Int3x3.RotZNeg90(), mat)); break;
                    case Dir.PlusZ: mat = Int3x3.Mul(Int3x3.ReflectKeep("xy"), Int3x3.Mul(Int3x3.RotX90(), mat)); break;
                    case Dir.MinusX: mat = Int3x3.Mul(Int3x3.ReflectKeep("yz"), Int3x3.Mul(Int3x3.RotZ90(), mat)); break;
                    case Dir.MinusY: mat = Int3x3.Mul(Int3x3.ReflectKeep("xz"), Int3x3.Mul(Int3x3.RotZ180(), mat)); break;
                    case Dir.MinusZ: mat = Int3x3.Mul(Int3x3.ReflectKeep("xy"), Int3x3.Mul(Int3x3.RotXNeg90(), mat)); break;
                }
                if (Place(0, mat) != info.TVerts[0] && TryMatchReflections(def, mat, polyMin, s, info.TVerts[0], out var refMat))
                    mat = refMat;
                return mat;
            }

            if (info.Type == HexTransition.Vert_center || info.Type == HexTransition.Vert_center_WB_1 ||
                info.Type == HexTransition.Vert_center_WB_2 || info.Type == HexTransition.Vert_center_WB_3)
            {
                var oris = info.Orientations.OrderBy(x => x).ToArray();
                if (info.Type == HexTransition.Vert_center_WB_1)
                {
                    if (HasCut(Dir.PlusX)) mat = Int3x3.Mul(Int3x3.RotY90(), Int3x3.RotZ90());
                    else if (HasCut(Dir.PlusY)) mat = Int3x3.Mul(Int3x3.RotYNeg90(), Int3x3.RotXNeg90());
                }
                else if (info.Type == HexTransition.Vert_center_WB_2)
                {
                    if (HasCut(Dir.PlusX) && HasCut(Dir.PlusY)) mat = Int3x3.Mul(Int3x3.RotZ90(), Int3x3.RotX90());
                    else if (HasCut(Dir.PlusY) && HasCut(Dir.PlusZ)) mat = Int3x3.Mul(Int3x3.RotYNeg90(), Int3x3.RotXNeg90());
                }

                if (oris[0] == Dir.PlusX && oris[1] == Dir.PlusY && oris[2] == Dir.MinusZ) mat = Int3x3.Mul(Int3x3.ReflectKeep("xy"), mat);
                else if (oris[0] == Dir.PlusY && oris[1] == Dir.MinusX && oris[2] == Dir.MinusZ) mat = Int3x3.Mul(Int3x3.ReflectKeep("y"), mat);
                else if (oris[0] == Dir.PlusY && oris[1] == Dir.PlusZ && oris[2] == Dir.MinusX) mat = Int3x3.Mul(Int3x3.ReflectKeep("yz"), mat);
                else if (oris[0] == Dir.PlusX && oris[1] == Dir.PlusZ && oris[2] == Dir.MinusY) mat = Int3x3.Mul(Int3x3.ReflectKeep("xz"), mat);
                else if (oris[0] == Dir.PlusX && oris[1] == Dir.MinusY && oris[2] == Dir.MinusZ) mat = Int3x3.Mul(Int3x3.ReflectKeep("xy"), Int3x3.Mul(Int3x3.ReflectKeep("xz"), mat));
                else if (oris[0] == Dir.MinusX && oris[1] == Dir.MinusY && oris[2] == Dir.MinusZ) mat = Int3x3.Mul(Int3x3.ReflectKeep("y"), Int3x3.Mul(Int3x3.ReflectKeep("xz"), mat));
                else if (oris[0] == Dir.PlusZ && oris[1] == Dir.MinusX && oris[2] == Dir.MinusY) mat = Int3x3.Mul(Int3x3.ReflectKeep("yz"), Int3x3.Mul(Int3x3.ReflectKeep("xz"), mat));
                return mat;
            }

            // Vert_side / Vert_side_WB
            {
                int tvIdx = (info.Type == HexTransition.Vert_side_WB) ? 0 : 2;
                if (info.Type == HexTransition.Vert_side_WB)
                    mat = Int3x3.Mul(Int3x3.RotY90(), Int3x3.RotZ90());

                int o0 = info.Orientations[0], o1 = info.Orientations[1], o2 = info.Orientations[2];
                if (o0 > o1) (o0, o1) = (o1, o0);

                if (o0 == Dir.PlusX && o1 == Dir.PlusY)
                {
                    mat = Int3x3.Mul(Int3x3.RotX90(), Int3x3.Mul(Int3x3.RotY90(), mat));
                    if (Place(tvIdx, mat) != info.TVerts[0]) mat = Int3x3.Mul(Int3x3.ReflectKeep("xy"), mat);
                }
                else if (o0 == Dir.PlusX && o1 == Dir.PlusZ)
                {
                    if (o2 == Dir.MinusY) mat = Int3x3.Mul(Int3x3.ReflectKeep("xz"), mat);
                }
                else if (o0 == Dir.PlusX && o1 == Dir.MinusY)
                {
                    mat = Int3x3.Mul(Int3x3.ReflectKeep("xz"), Int3x3.Mul(Int3x3.RotX90(), Int3x3.Mul(Int3x3.RotY90(), mat)));
                    if (Place(tvIdx, mat) != info.TVerts[0]) mat = Int3x3.Mul(Int3x3.ReflectKeep("xy"), mat);
                }
                else if (o0 == Dir.PlusX && o1 == Dir.MinusZ)
                {
                    mat = Int3x3.Mul(Int3x3.ReflectKeep("xy"), mat);
                    if (o2 == Dir.MinusY) mat = Int3x3.Mul(Int3x3.ReflectKeep("xz"), mat);
                }
                else if (o0 == Dir.PlusY && o1 == Dir.PlusZ)
                {
                    mat = Int3x3.Mul(Int3x3.RotZNeg90(), Int3x3.Mul(Int3x3.RotYNeg90(), mat));
                    if (Place(tvIdx, mat) != info.TVerts[0]) mat = Int3x3.Mul(Int3x3.ReflectKeep("yz"), mat);
                }
                else if (o0 == Dir.PlusY && o1 == Dir.MinusX)
                {
                    mat = Int3x3.Mul(Int3x3.ReflectKeep("yz"), Int3x3.Mul(Int3x3.RotX90(), Int3x3.Mul(Int3x3.RotY90(), mat)));
                    if (Place(tvIdx, mat) != info.TVerts[0]) mat = Int3x3.Mul(Int3x3.ReflectKeep("xy"), mat);
                }
                else if (o0 == Dir.PlusY && o1 == Dir.MinusZ)
                {
                    mat = Int3x3.Mul(Int3x3.ReflectKeep("xy"), Int3x3.Mul(Int3x3.RotZNeg90(), Int3x3.Mul(Int3x3.RotYNeg90(), mat)));
                    if (Place(tvIdx, mat) != info.TVerts[0]) mat = Int3x3.Mul(Int3x3.ReflectKeep("yz"), mat);
                }
                else if (o0 == Dir.PlusZ && o1 == Dir.MinusX)
                {
                    mat = Int3x3.Mul(Int3x3.ReflectKeep("yz"), mat);
                    if (o2 == Dir.MinusY) mat = Int3x3.Mul(Int3x3.ReflectKeep("xz"), mat);
                }
                else if (o0 == Dir.PlusZ && o1 == Dir.MinusY)
                {
                    mat = Int3x3.Mul(Int3x3.ReflectKeep("xz"), Int3x3.Mul(Int3x3.RotZNeg90(), Int3x3.Mul(Int3x3.RotYNeg90(), mat)));
                    if (Place(tvIdx, mat) != info.TVerts[0]) mat = Int3x3.Mul(Int3x3.ReflectKeep("yz"), mat);
                }
                else if (o0 == Dir.MinusX && o1 == Dir.MinusY)
                {
                    mat = Int3x3.Mul(Int3x3.ReflectKeep("yz"), Int3x3.Mul(Int3x3.ReflectKeep("xz"), Int3x3.Mul(Int3x3.RotX90(), Int3x3.Mul(Int3x3.RotY90(), mat))));
                    if (Place(tvIdx, mat) != info.TVerts[0]) mat = Int3x3.Mul(Int3x3.ReflectKeep("xy"), mat);
                }
                else if (o0 == Dir.MinusX && o1 == Dir.MinusZ)
                {
                    mat = Int3x3.Mul(Int3x3.ReflectKeep("y"), mat);
                    if (o2 == Dir.MinusY) mat = Int3x3.Mul(Int3x3.ReflectKeep("xz"), mat);
                }
                else if (o0 == Dir.MinusY && o1 == Dir.MinusZ)
                {
                    mat = Int3x3.Mul(Int3x3.ReflectKeep("xy"), Int3x3.Mul(Int3x3.ReflectKeep("xz"), Int3x3.Mul(Int3x3.RotZNeg90(), Int3x3.Mul(Int3x3.RotYNeg90(), mat))));
                    if (Place(tvIdx, mat) != info.TVerts[0]) mat = Int3x3.Mul(Int3x3.ReflectKeep("yz"), mat);
                }
                return mat;
            }
        }

        public static IntPrimalMesh Install(IntPrimalMesh mIn, bool[] transitionVerts, out int schemesInstalled)
        {
            var m = mIn;
            int[] tDirs = GetTransitionVertsDirection(m, transitionVerts);

            var flats = new HashSet<int>();
            var concaves = new SortedSet<string>();
            var concaveList = new List<int[]>();
            var corners = new SortedSet<string>();
            var cornerList = new List<int[]>();
            var convexSet = new SortedSet<string>();
            var convexList = new List<int[]>();
            var notFlats = new HashSet<int>();

            static string Key2(int a, int b) => $"{a},{b}";
            static string Key3(int a, int b, int c) => $"{a},{b},{c}";

            for (int pid = 0; pid < m.PolyFaces.Count; pid++)
            {
                var sv = new List<int>();
                foreach (int vid in m.P2V[pid])
                    if (transitionVerts[vid]) sv.Add(vid);
                sv.Sort();

                bool flatCond = sv.Count == 1 || (sv.Count == 2 && m.FindEdge(sv[0], sv[1]) >= 0);
                if (flatCond)
                {
                    foreach (int v in sv)
                        if (!notFlats.Contains(v)) flats.Add(v);
                }
                else if (sv.Count == 2)
                {
                    if (m.FindEdge(sv[0], sv[1]) >= 0) continue;
                    foreach (int fid in m.PolyFaces[pid])
                    {
                        if (m.FaceContainsVert(fid, sv[0]) && m.FaceContainsVert(fid, sv[1]) &&
                            FindMaxRef(m, sv[0]) == FindMaxRef(m, sv[1]))
                        {
                            string k = Key2(sv[0], sv[1]);
                            if (concaves.Add(k)) concaveList.Add(new[] { sv[0], sv[1] });
                            foreach (int v in sv) { notFlats.Add(v); flats.Remove(v); }
                            break;
                        }
                    }
                }
                else if (sv.Count == 3)
                {
                    string k = Key3(sv[0], sv[1], sv[2]);
                    if (corners.Add(k)) cornerList.Add(new[] { sv[0], sv[1], sv[2] });
                    foreach (int v in sv) { notFlats.Add(v); flats.Remove(v); }
                }
            }

            for (int vid = 0; vid < m.Verts.Count; vid++)
            {
                if (transitionVerts[vid]) continue;
                var adjT = new List<int>();
                foreach (int av in m.V2V[vid])
                    if (transitionVerts[av]) adjT.Add(av);
                if (adjT.Count == 3)
                {
                    int mx = 0;
                    foreach (int v in adjT) mx = Math.Max(FindMaxRef(m, v), mx);
                    for (int i = 0; i < 3; i++)
                    {
                        if (FindMaxRef(m, adjT[i]) != mx) { adjT.RemoveAt(i); break; }
                    }
                }
                if (adjT.Count == 2 && tDirs[adjT[0]] != tDirs[adjT[1]])
                {
                    adjT.Sort();
                    if (!concaves.Contains(Key2(adjT[0], adjT[1])))
                    {
                        string k = Key3(adjT[0], adjT[1], vid);
                        if (convexSet.Add(k)) convexList.Add(new[] { adjT[0], adjT[1], vid });
                    }
                }
            }

            var poly2scheme = new Dictionary<int, SchemeInfo>();
            foreach (var c in cornerList) MarkConcaveVert(m, c, tDirs, poly2scheme);
            foreach (var c in concaveList) MarkConcaveEdge(m, c, tDirs, poly2scheme);
            foreach (var c in convexList) MarkConvex(m, c, tDirs, poly2scheme);
            foreach (int f in flats.OrderBy(x => x)) MarkFlat(m, f, tDirs, poly2scheme);

            CutFlats(m, poly2scheme);
            schemesInstalled = poly2scheme.Count;

            var deadPolys = new HashSet<int>(poly2scheme.Keys);

            // Merge schemes into a fresh copy of alive original polys + scheme polys
            foreach (var kv in poly2scheme.OrderBy(x => x.Key))
            {
                int origPid = kv.Key;
                var info = kv.Value;
                var def = TransitionSchemesData.Get(info.Type);
                Int3x3 mat = OrientSchemeExact(def, info, m.PolyMin[origPid]);
                Int3[] placed = TransformAndPlace(def, mat, m.PolyMin[origPid], info.UnitScale);
                bool flipW = mat.Det < 0;

                var vIds = new int[placed.Length];
                for (int i = 0; i < placed.Length; i++) vIds[i] = m.GetOrAddVert(placed[i]);

                var fIds = new int[def.Faces.Length];
                for (int fi = 0; fi < def.Faces.Length; fi++)
                {
                    var sf = def.Faces[fi];
                    var mf = new int[sf.Length];
                    for (int k = 0; k < sf.Length; k++) mf[k] = vIds[sf[k]];
                    fIds[fi] = m.GetOrAddFace(mf);
                }

                for (int pi = 0; pi < def.Polys.Length; pi++)
                {
                    var sp = def.Polys[pi];
                    var sw = def.Winding[pi];
                    var mp = new int[sp.Length];
                    var mw = new bool[sw.Length];
                    for (int k = 0; k < sp.Length; k++)
                    {
                        mp[k] = fIds[sp[k]];
                        mw[k] = flipW ? !sw[k] : sw[k];
                    }
                    m.AddPoly(mp, mw, m.PolyLabels[origPid]);
                }
            }

            return m.BuildAliveCompact(deadPolys);
        }
    }
}
