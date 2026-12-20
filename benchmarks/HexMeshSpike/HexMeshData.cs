// Verdict hex quality metrics ported from mlivesu/cinolib (include/cinolib/quality_hex.cpp)
// Commit: b042a267eb4d9da309e836cdad9c969cd674734d
// Reference: Stimpson et al. (2007), "The Verdict Geometric Quality Library", Sandia SAND2007-1751.
//
// Copyright(C) 2016: Marco Livesu (MIT License)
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
using g3;

namespace HexMeshSpike
{
    public sealed class SpikeHexMesh
    {
        public readonly List<Vector3d> Vertices = new List<Vector3d>();
        // Standard hex vertex ordering (matching cinolib / VTK_HEXAHEDRON):
        // bottom quad (0,1,2,3) CCW viewed from outside (-Z normal for axis-aligned cube),
        // top quad (4,5,6,7) CCW viewed from outside (+Z normal).
        // Corner subtets (p_a, p_b, p_c, p_origin) with Orient3d(p_a, p_b, p_c, p_origin) > 0:
        //   0: (1, 3, 4, 0)  1: (2, 0, 5, 1)  2: (3, 1, 6, 2)  3: (0, 2, 7, 3)
        //   4: (7, 5, 0, 4)  5: (4, 6, 1, 5)  6: (5, 7, 2, 6)  7: (6, 4, 3, 7)
        public readonly List<int[]> Hexes = new List<int[]>();

        // Local face ordering: outward CCW when viewed from outside a positively oriented hex.
        public static readonly int[][] LocalFaces = new int[][]
        {
            new[] { 0, 3, 2, 1 }, // -Z
            new[] { 4, 5, 6, 7 }, // +Z
            new[] { 0, 1, 5, 4 }, // -Y
            new[] { 2, 3, 7, 6 }, // +Y
            new[] { 0, 4, 7, 3 }, // -X
            new[] { 1, 2, 6, 5 }, // +X
        };

        public static readonly int[][] CornerTets = new int[][]
        {
            new[] { 1, 3, 4, 0 },
            new[] { 2, 0, 5, 1 },
            new[] { 3, 1, 6, 2 },
            new[] { 0, 2, 7, 3 },
            new[] { 7, 5, 0, 4 },
            new[] { 4, 6, 1, 5 },
            new[] { 5, 7, 2, 6 },
            new[] { 6, 4, 3, 7 },
        };

        public static readonly int[][] LocalEdges = new int[][]
        {
            new[] { 0, 1 }, new[] { 1, 2 }, new[] { 2, 3 }, new[] { 3, 0 },
            new[] { 4, 5 }, new[] { 5, 6 }, new[] { 6, 7 }, new[] { 7, 4 },
            new[] { 0, 4 }, new[] { 1, 5 }, new[] { 2, 6 }, new[] { 3, 7 },
        };

        // 5-tet decomposition of a standard hex (matching parity across opposite faces isn't needed for volume sum;
        // for conforming volume check we compute both 5-tet and 6-tet decompositions).
        public static readonly int[][] FiveTets = new int[][]
        {
            new[] { 1, 3, 4, 0 },
            new[] { 3, 1, 6, 2 },
            new[] { 4, 6, 1, 5 },
            new[] { 6, 4, 3, 7 },
            new[] { 3, 4, 6, 1 }, // center tet: det([3-1,4-1,6-1]) = det([-1,1,0],[-1,0,1],[0,1,1]) = +2
        };

        public static readonly int[][] SixTets = new int[][]
        {
            new[] { 1, 2, 6, 0 },
            new[] { 1, 6, 5, 0 },
            new[] { 2, 3, 6, 0 },
            new[] { 3, 7, 6, 0 },
            new[] { 4, 5, 6, 0 },
            new[] { 4, 6, 7, 0 },
        };

        public int NumVertices => Vertices.Count;
        public int NumHexes => Hexes.Count;

        public SpikeHexMesh Clone()
        {
            var c = new SpikeHexMesh();
            c.Vertices.AddRange(Vertices);
            foreach (var h in Hexes)
                c.Hexes.Add((int[])h.Clone());
            return c;
        }

        public double HexVolume(int hid)
        {
            var h = Hexes[hid];
            double v = 0.0;
            // Sum 6-tet decomposition around vertex 0 (wait: exact sum of trilinear hex faces via divergence theorem is even better:
            // sum over 6 quads split consistently into 12 triangles around centroid).
            Vector3d c = Vector3d.Zero;
            for (int i = 0; i < 8; i++) c += Vertices[h[i]];
            c *= 0.125;
            for (int f = 0; f < 6; f++)
            {
                var lf = LocalFaces[f];
                Vector3d p0 = Vertices[h[lf[0]]], p1 = Vertices[h[lf[1]]], p2 = Vertices[h[lf[2]]], p3 = Vertices[h[lf[3]]];
                Vector3d fc = 0.25 * (p0 + p1 + p2 + p3);
                v += TetVol(c, p0, p1, fc) + TetVol(c, p1, p2, fc) + TetVol(c, p2, p3, fc) + TetVol(c, p3, p0, fc);
            }
            return v;
        }

        public double TotalVolume()
        {
            double sum = 0.0;
            for (int i = 0; i < Hexes.Count; i++) sum += HexVolume(i);
            return sum;
        }

        static double TetVol(in Vector3d o, in Vector3d a, in Vector3d b, in Vector3d c)
        {
            return (a - o).Dot((b - o).Cross(c - o)) / 6.0;
        }

        public static bool EnsurePositiveOrientation(int[] h, IReadOnlyList<Vector3d> verts)
        {
            // Check average signed corner volume; if negative, swap bottom/top (0..3 <-> 4..7)
            double vol = 0.0;
            for (int i = 0; i < 8; i++)
            {
                var ct = CornerTets[i];
                var a = verts[h[ct[0]]] - verts[h[ct[3]]];
                var b = verts[h[ct[1]]] - verts[h[ct[3]]];
                var c = verts[h[ct[2]]] - verts[h[ct[3]]];
                vol += a.Dot(b.Cross(c));
            }
            if (vol < 0.0)
            {
                for (int i = 0; i < 4; i++)
                {
                    int tmp = h[i];
                    h[i] = h[i + 4];
                    h[i + 4] = tmp;
                }
                return true;
            }
            return false;
        }

        /// <summary>
        /// Extract closed outward boundary quad skin as a triangulated DMesh3 (2 triangles per boundary quad).
        /// Uses canonical diagonal split (lowest global vertex id on quad) so splitting is deterministic.
        /// </summary>
        public DMesh3 ExtractBoundaryDMesh3(out int boundaryQuadCount, out List<int[]> boundaryQuads)
        {
            var faceMap = new Dictionary<QuadKey, (int count, int[] verts)>();
            for (int hid = 0; hid < Hexes.Count; hid++)
            {
                var h = Hexes[hid];
                for (int f = 0; f < 6; f++)
                {
                    var lf = LocalFaces[f];
                    int a = h[lf[0]], b = h[lf[1]], c = h[lf[2]], d = h[lf[3]];
                    var key = new QuadKey(a, b, c, d);
                    if (faceMap.TryGetValue(key, out var cur))
                        faceMap[key] = (cur.count + 1, cur.verts);
                    else
                        faceMap[key] = (1, new[] { a, b, c, d });
                }
            }

            boundaryQuads = new List<int[]>();
            foreach (var kv in faceMap)
            {
                if (kv.Value.count == 1)
                    boundaryQuads.Add(kv.Value.verts);
            }
            boundaryQuadCount = boundaryQuads.Count;

            var mesh = new DMesh3();
            var vmap = new Dictionary<int, int>();
            int GetV(int v)
            {
                if (!vmap.TryGetValue(v, out int nv))
                {
                    nv = mesh.AppendVertex(Vertices[v]);
                    vmap[v] = nv;
                }
                return nv;
            }

            foreach (var q in boundaryQuads)
            {
                // Rotate so smallest vertex id is first for deterministic diagonal choice
                int best = 0;
                for (int i = 1; i < 4; i++)
                    if (q[i] < q[best]) best = i;
                int a = GetV(q[best]);
                int b = GetV(q[(best + 1) & 3]);
                int c = GetV(q[(best + 2) & 3]);
                int d = GetV(q[(best + 3) & 3]);
                mesh.AppendTriangle(a, b, c);
                mesh.AppendTriangle(a, c, d);
            }
            return mesh;
        }
    }

    public readonly struct QuadKey : IEquatable<QuadKey>
    {
        public readonly int A, B, C, D; // sorted ascending
        public QuadKey(int a, int b, int c, int d)
        {
            if (a > b) (a, b) = (b, a);
            if (c > d) (c, d) = (d, c);
            if (a > c) (a, c) = (c, a);
            if (b > d) (b, d) = (d, b);
            if (b > c) (b, c) = (c, b);
            A = a; B = b; C = c; D = d;
        }
        public bool Equals(QuadKey o) => A == o.A && B == o.B && C == o.C && D == o.D;
        public override bool Equals(object o) => o is QuadKey q && Equals(q);
        public override int GetHashCode() => HashCode.Combine(A, B, C, D);
    }

    public readonly struct EdgeKey : IEquatable<EdgeKey>
    {
        public readonly int A, B;
        public EdgeKey(int a, int b)
        {
            if (a <= b) { A = a; B = b; }
            else { A = b; B = a; }
        }
        public bool Equals(EdgeKey o) => A == o.A && B == o.B;
        public override bool Equals(object o) => o is EdgeKey e && Equals(e);
        public override int GetHashCode() => HashCode.Combine(A, B);
    }

    public sealed class SurfaceTopologyStats
    {
        public int Components;
        public int Shells;
        public int EulerCharacteristic;
        public bool IsClosedManifold;
    }

    public static class MeshStatsHelper
    {
        public static SurfaceTopologyStats ComputeSurfaceStats(DMesh3 mesh)
        {
            var stats = new SurfaceTopologyStats();
            if (mesh.TriangleCount == 0) return stats;

            // Check closed edge-manifold & vertex-manifold
            bool ok = mesh.IsClosed() && mesh.CheckValidity(false, FailMode.ReturnOnly);
            if (ok)
            {
                foreach (int eid in mesh.EdgeIndices())
                {
                    var tris = mesh.GetEdgeT(eid);
                    if (tris.b == DMesh3.InvalidID) { ok = false; break; }
                }
            }
            if (ok)
            {
                foreach (int vid in mesh.VertexIndices())
                {
                    if (mesh.IsBoundaryVertex(vid)) { ok = false; break; }
                    // Check single fan of triangles around vertex
                    int tCount = 0;
                    foreach (int tid in mesh.VtxTrianglesItr(vid)) tCount++;
                    if (tCount == 0) continue;
                    int firstT = -1;
                    foreach (int tid in mesh.VtxTrianglesItr(vid)) { firstT = tid; break; }
                    var visited = new HashSet<int> { firstT };
                    var q = new Queue<int>();
                    q.Enqueue(firstT);
                    while (q.Count > 0)
                    {
                        int t = q.Dequeue();
                        Index3i te = mesh.GetTriEdges(t);
                        for (int k = 0; k < 3; k++)
                        {
                            int eid = te[k];
                            var ev = mesh.GetEdgeV(eid);
                            if (ev.a != vid && ev.b != vid) continue;
                            var et = mesh.GetEdgeT(eid);
                            int nt = (et.a == t) ? et.b : et.a;
                            if (nt != DMesh3.InvalidID && visited.Add(nt)) q.Enqueue(nt);
                        }
                    }
                    if (visited.Count != tCount) { ok = false; break; }
                }
            }
            stats.IsClosedManifold = ok;

            // Count shells (connected components of surface triangles)
            var tVis = new HashSet<int>();
            int shells = 0;
            var outerSigns = new List<double>();
            foreach (int seed in mesh.TriangleIndices())
            {
                if (!tVis.Add(seed)) continue;
                shells++;
                double signedVol = 0.0;
                var q = new Queue<int>();
                q.Enqueue(seed);
                while (q.Count > 0)
                {
                    int t = q.Dequeue();
                    Index3i tv = mesh.GetTriangle(t);
                    Vector3d a = mesh.GetVertex(tv.a), b = mesh.GetVertex(tv.b), c = mesh.GetVertex(tv.c);
                    signedVol += a.Dot(b.Cross(c)) / 6.0;
                    Index3i te = mesh.GetTriEdges(t);
                    for (int k = 0; k < 3; k++)
                    {
                        var et = mesh.GetEdgeT(te[k]);
                        if (et.a != DMesh3.InvalidID && tVis.Add(et.a)) q.Enqueue(et.a);
                        if (et.b != DMesh3.InvalidID && tVis.Add(et.b)) q.Enqueue(et.b);
                    }
                }
                outerSigns.Add(signedVol);
            }
            stats.Shells = shells;
            // For a clean closed orientable solid, outer shells have positive signed volume and cavities have negative signed volume.
            int posShells = 0;
            foreach (double v in outerSigns) if (v > 0) posShells++;
            stats.Components = posShells > 0 ? posShells : shells;
            stats.EulerCharacteristic = mesh.VertexCount - mesh.EdgeCount + mesh.TriangleCount;
            return stats;
        }

        public static double ComputeSignedVolume(DMesh3 mesh)
        {
            double vol = 0.0;
            foreach (int tid in mesh.TriangleIndices())
            {
                Index3i tv = mesh.GetTriangle(tid);
                Vector3d a = mesh.GetVertex(tv.a), b = mesh.GetVertex(tv.b), c = mesh.GetVertex(tv.c);
                vol += a.Dot(b.Cross(c)) / 6.0;
            }
            return vol;
        }
    }

    public sealed class HexQualityReport
    {
        public double MinSJ;
        public double AvgSJ;
        public double P01SJ;
        public double P05SJ;
        public int NumInverted;
        public int NumIrregularInteriorEdges;
        public int NumInteriorEdges;
        public int NumBoundaryQuads;
    }

    public static class HexQualityMetrics
    {
        static void HexEdges(in Vector3d p0, in Vector3d p1, in Vector3d p2, in Vector3d p3,
                             in Vector3d p4, in Vector3d p5, in Vector3d p6, in Vector3d p7,
                             Vector3d[] L, bool normalized)
        {
            L[0] = p1 - p0; L[4] = p4 - p0; L[8] = p5 - p4;
            L[1] = p2 - p1; L[5] = p5 - p1; L[9] = p6 - p5;
            L[2] = p3 - p2; L[6] = p6 - p2; L[10] = p7 - p6;
            L[3] = p3 - p0; L[7] = p7 - p3; L[11] = p7 - p4;
            if (normalized)
            {
                for (int i = 0; i < 12; i++)
                {
                    double len = L[i].Length;
                    if (len > 0.0) L[i] /= len;
                }
            }
        }

        static void HexPrincipalAxes(in Vector3d p0, in Vector3d p1, in Vector3d p2, in Vector3d p3,
                                     in Vector3d p4, in Vector3d p5, in Vector3d p6, in Vector3d p7,
                                     Vector3d[] X, bool normalized)
        {
            X[0] = (p1 - p0) + (p2 - p3) + (p5 - p4) + (p6 - p7);
            X[1] = (p3 - p0) + (p2 - p1) + (p7 - p4) + (p6 - p5);
            X[2] = (p4 - p0) + (p5 - p1) + (p6 - p2) + (p7 - p3);
            if (normalized)
            {
                for (int i = 0; i < 3; i++)
                {
                    double len = X[i].Length;
                    if (len > 0.0) X[i] /= len;
                }
            }
        }

        static double Det(in Vector3d c0, in Vector3d c1, in Vector3d c2)
        {
            return c0.Dot(c1.Cross(c2));
        }

        /// <summary>Verdict hex_scaled_jacobian (SAND2007-1751, ported from MIT cinolib).</summary>
        public static double ScaledJacobian(IReadOnlyList<Vector3d> verts, int[] h)
        {
            Vector3d p0 = verts[h[0]], p1 = verts[h[1]], p2 = verts[h[2]], p3 = verts[h[3]];
            Vector3d p4 = verts[h[4]], p5 = verts[h[5]], p6 = verts[h[6]], p7 = verts[h[7]];
            Vector3d[] L = new Vector3d[12];
            Vector3d[] X = new Vector3d[3];
            HexEdges(p0, p1, p2, p3, p4, p5, p6, p7, L, true);
            HexPrincipalAxes(p0, p1, p2, p3, p4, p5, p6, p7, X, true);

            double msj = double.MaxValue;
            msj = Math.Min(msj, Det(L[0], L[3], L[4]));
            msj = Math.Min(msj, Det(L[1], -L[0], L[5]));
            msj = Math.Min(msj, Det(L[2], -L[1], L[6]));
            msj = Math.Min(msj, Det(-L[3], -L[2], L[7]));
            msj = Math.Min(msj, Det(L[11], L[8], -L[4]));
            msj = Math.Min(msj, Det(-L[8], L[9], -L[5]));
            msj = Math.Min(msj, Det(-L[9], L[10], -L[6]));
            msj = Math.Min(msj, Det(-L[10], -L[11], -L[7]));
            msj = Math.Min(msj, Det(X[0], X[1], X[2]));

            if (msj > 1.0001) return -1.0;
            return msj;
        }

        public static HexQualityReport Evaluate(SpikeHexMesh mesh)
        {
            var rep = new HexQualityReport();
            int nh = mesh.NumHexes;
            if (nh == 0) return rep;

            var sjs = new double[nh];
            double sum = 0.0;
            int inv = 0;
            for (int i = 0; i < nh; i++)
            {
                double sj = ScaledJacobian(mesh.Vertices, mesh.Hexes[i]);
                sjs[i] = sj;
                sum += sj;
                if (sj <= 0.0) inv++;
            }
            Array.Sort(sjs);
            rep.MinSJ = sjs[0];
            rep.AvgSJ = sum / nh;
            rep.P01SJ = Percentile(sjs, 0.01);
            rep.P05SJ = Percentile(sjs, 0.05);
            rep.NumInverted = inv;

            // Count boundary quads and interior edge valence (regular interior hex edge has valence 4).
            var faceCounts = new Dictionary<QuadKey, int>();
            var edgeHexCount = new Dictionary<EdgeKey, int>();
            for (int hid = 0; hid < nh; hid++)
            {
                var h = mesh.Hexes[hid];
                for (int f = 0; f < 6; f++)
                {
                    var lf = SpikeHexMesh.LocalFaces[f];
                    var fk = new QuadKey(h[lf[0]], h[lf[1]], h[lf[2]], h[lf[3]]);
                    faceCounts[fk] = faceCounts.TryGetValue(fk, out int c) ? c + 1 : 1;
                }
                for (int e = 0; e < 12; e++)
                {
                    var le = SpikeHexMesh.LocalEdges[e];
                    var ek = new EdgeKey(h[le[0]], h[le[1]]);
                    edgeHexCount[ek] = edgeHexCount.TryGetValue(ek, out int c) ? c + 1 : 1;
                }
            }

            var boundaryEdges = new HashSet<EdgeKey>();
            int bq = 0;
            foreach (var kv in faceCounts)
            {
                if (kv.Value == 1) bq++;
            }
            rep.NumBoundaryQuads = bq;

            // Collect boundary edges directly from boundary quads
            for (int hid = 0; hid < nh; hid++)
            {
                var h = mesh.Hexes[hid];
                for (int f = 0; f < 6; f++)
                {
                    var lf = SpikeHexMesh.LocalFaces[f];
                    var fk = new QuadKey(h[lf[0]], h[lf[1]], h[lf[2]], h[lf[3]]);
                    if (faceCounts[fk] == 1)
                    {
                        for (int k = 0; k < 4; k++)
                            boundaryEdges.Add(new EdgeKey(h[lf[k]], h[lf[(k + 1) & 3]]));
                    }
                }
            }

            int intEdges = 0, irreg = 0;
            foreach (var kv in edgeHexCount)
            {
                if (boundaryEdges.Contains(kv.Key)) continue;
                intEdges++;
                if (kv.Value != 4) irreg++;
            }
            rep.NumInteriorEdges = intEdges;
            rep.NumIrregularInteriorEdges = irreg;
            return rep;
        }

        static double Percentile(double[] sorted, double p)
        {
            if (sorted.Length == 0) return 0.0;
            if (sorted.Length == 1) return sorted[0];
            double idx = p * (sorted.Length - 1);
            int lo = (int)Math.Floor(idx);
            int hi = Math.Min(sorted.Length - 1, lo + 1);
            double t = idx - lo;
            return sorted[lo] * (1.0 - t) + sorted[hi] * t;
        }
    }

    /// <summary>
    /// Independent exact validity oracle for SpikeHexMesh.
    /// Does NOT share geometry or topology construction code with the mesher.
    /// </summary>
    public static class HexMeshOracle
    {
        public static string NotValidReason(SpikeHexMesh mesh, SurfaceTopologyStats expectedTopo = null)
        {
            if (mesh == null) return "null mesh";
            if (mesh.NumHexes == 0) return "zero hexes";
            int nv = mesh.NumVertices;
            for (int i = 0; i < nv; i++)
            {
                Vector3d v = mesh.Vertices[i];
                if (!double.IsFinite(v.x) || !double.IsFinite(v.y) || !double.IsFinite(v.z))
                    return $"non-finite vertex {i}: ({v.x},{v.y},{v.z})";
            }

            var faceMap = new Dictionary<QuadKey, (int count, int[] firstOriented, int firstHex)>();
            var usedVerts = new HashSet<int>();

            for (int hid = 0; hid < mesh.NumHexes; hid++)
            {
                var h = mesh.Hexes[hid];
                if (h == null || h.Length != 8) return $"hex {hid} has invalid length";
                for (int i = 0; i < 8; i++)
                {
                    if (h[i] < 0 || h[i] >= nv) return $"hex {hid} vertex index out of range: {h[i]}";
                    for (int j = i + 1; j < 8; j++)
                        if (h[i] == h[j]) return $"hex {hid} has duplicate vertex {h[i]}";
                    usedVerts.Add(h[i]);
                }

                // Exact Orient3d on all 8 corner tets (all must be strictly positive)
                for (int c = 0; c < 8; c++)
                {
                    var ct = SpikeHexMesh.CornerTets[c];
                    Vector3d pa = mesh.Vertices[h[ct[0]]];
                    Vector3d pb = mesh.Vertices[h[ct[1]]];
                    Vector3d pc = mesh.Vertices[h[ct[2]]];
                    Vector3d pd = mesh.Vertices[h[ct[3]]];
                    int s = ExactPredicates.Orient3d(pd, pa, pb, pc);
                    if (s <= 0)
                        return $"hex {hid} corner {c} has non-positive Orient3d={s}";
                }

                // Exact Orient3d on Verdict's 9th principal-axes subtet + positive ScaledJacobian
                {
                    Vector3d p0 = mesh.Vertices[h[0]], p1 = mesh.Vertices[h[1]], p2 = mesh.Vertices[h[2]], p3 = mesh.Vertices[h[3]];
                    Vector3d p4 = mesh.Vertices[h[4]], p5 = mesh.Vertices[h[5]], p6 = mesh.Vertices[h[6]], p7 = mesh.Vertices[h[7]];
                    Vector3d x0 = (p1 - p0) + (p2 - p3) + (p5 - p4) + (p6 - p7);
                    Vector3d x1 = (p3 - p0) + (p2 - p1) + (p7 - p4) + (p6 - p5);
                    Vector3d x2 = (p4 - p0) + (p5 - p1) + (p6 - p2) + (p7 - p3);
                    int s9 = ExactPredicates.Orient3d(Vector3d.Zero, x0, x1, x2);
                    if (s9 <= 0)
                        return $"hex {hid} principal axes subtet has non-positive Orient3d={s9}";
                    double sj = HexQualityMetrics.ScaledJacobian(mesh.Vertices, h);
                    if (!double.IsFinite(sj) || sj <= 0.0)
                        return $"hex {hid} has non-positive Verdict ScaledJacobian={sj}";
                }

                // Quad pairing & opposite orientation check
                for (int f = 0; f < 6; f++)
                {
                    var lf = SpikeHexMesh.LocalFaces[f];
                    int a = h[lf[0]], b = h[lf[1]], c = h[lf[2]], d = h[lf[3]];
                    var key = new QuadKey(a, b, c, d);
                    int[] cur = new[] { a, b, c, d };
                    if (!faceMap.TryGetValue(key, out var entry))
                    {
                        faceMap[key] = (1, cur, hid);
                    }
                    else
                    {
                        if (entry.count >= 2)
                            return $"non-manifold internal quad shared by >=3 hexes (hex {entry.firstHex}, {hid})";
                        if (!AreOppositeCyclic(entry.firstOriented, cur))
                            return $"internal quad shared by hex {entry.firstHex} and hex {hid} does not have opposite orientation";
                        faceMap[key] = (entry.count + 1, entry.firstOriented, entry.firstHex);
                    }
                }
            }

            // Build boundary quad graph and verify closed edge-manifold + vertex-manifold + shells/components/chi
            var boundaryQuads = new List<int[]>();
            var edgeToBoundaryQuads = new Dictionary<EdgeKey, List<int>>();
            var edgeDirCount = new Dictionary<(int, int), int>();
            var vtxToBoundaryQuads = new Dictionary<int, List<int>>();

            foreach (var kv in faceMap)
            {
                if (kv.Value.count != 1) continue;
                int qid = boundaryQuads.Count;
                var q = kv.Value.firstOriented;
                boundaryQuads.Add(q);
                for (int k = 0; k < 4; k++)
                {
                    int u = q[k], v = q[(k + 1) & 3];
                    var ek = new EdgeKey(u, v);
                    if (!edgeToBoundaryQuads.TryGetValue(ek, out var list))
                    {
                        list = new List<int>(2);
                        edgeToBoundaryQuads[ek] = list;
                    }
                    list.Add(qid);
                    edgeDirCount[(u, v)] = edgeDirCount.TryGetValue((u, v), out int dc) ? dc + 1 : 1;

                    if (!vtxToBoundaryQuads.TryGetValue(u, out var vlist))
                    {
                        vlist = new List<int>(4);
                        vtxToBoundaryQuads[u] = vlist;
                    }
                    vlist.Add(qid);
                }
            }

            if (boundaryQuads.Count == 0) return "no boundary quads";

            foreach (var kv in edgeToBoundaryQuads)
            {
                if (kv.Value.Count != 2)
                    return $"boundary edge ({kv.Key.A},{kv.Key.B}) has {kv.Value.Count} incident boundary quads (expected 2)";
            }
            foreach (var kv in edgeDirCount)
            {
                if (kv.Value != 1 || !edgeDirCount.TryGetValue((kv.Key.Item2, kv.Key.Item1), out int rev) || rev != 1)
                    return $"boundary skin orientation mismatch on edge ({kv.Key.Item1},{kv.Key.Item2})";
            }

            // Boundary vertex-manifold check: incident boundary quads form a single edge-connected fan
            foreach (var kv in vtxToBoundaryQuads)
            {
                int vid = kv.Key;
                var qlist = kv.Value;
                var qset = new HashSet<int>(qlist);
                var visited = new HashSet<int> { qlist[0] };
                var bfs = new Queue<int>();
                bfs.Enqueue(qlist[0]);
                while (bfs.Count > 0)
                {
                    int cur = bfs.Dequeue();
                    var q = boundaryQuads[cur];
                    for (int k = 0; k < 4; k++)
                    {
                        int u = q[k], v = q[(k + 1) & 3];
                        if (u != vid && v != vid) continue;
                        var ek = new EdgeKey(u, v);
                        foreach (int nb in edgeToBoundaryQuads[ek])
                        {
                            if (qset.Contains(nb) && visited.Add(nb))
                                bfs.Enqueue(nb);
                        }
                    }
                }
                if (visited.Count != qlist.Count)
                    return $"boundary vertex {vid} is non-manifold (pinched: {visited.Count}/{qlist.Count} quads connected)";
            }

            // Boundary shells & Euler characteristic
            var qVis = new HashSet<int>();
            int shells = 0;
            int posShells = 0;
            for (int seed = 0; seed < boundaryQuads.Count; seed++)
            {
                if (!qVis.Add(seed)) continue;
                shells++;
                double signedVol = 0.0;
                var bfs = new Queue<int>();
                bfs.Enqueue(seed);
                while (bfs.Count > 0)
                {
                    int cur = bfs.Dequeue();
                    var q = boundaryQuads[cur];
                    Vector3d p0 = mesh.Vertices[q[0]], p1 = mesh.Vertices[q[1]], p2 = mesh.Vertices[q[2]], p3 = mesh.Vertices[q[3]];
                    signedVol += p0.Dot(p1.Cross(p2)) / 6.0 + p0.Dot(p2.Cross(p3)) / 6.0;
                    for (int k = 0; k < 4; k++)
                    {
                        var ek = new EdgeKey(q[k], q[(k + 1) & 3]);
                        foreach (int nb in edgeToBoundaryQuads[ek])
                            if (qVis.Add(nb)) bfs.Enqueue(nb);
                    }
                }
                if (signedVol > 0) posShells++;
            }

            int chi = vtxToBoundaryQuads.Count - edgeToBoundaryQuads.Count + boundaryQuads.Count;
            if (expectedTopo != null)
            {
                if (posShells != expectedTopo.Components)
                    return $"component mismatch: got {posShells}, expected {expectedTopo.Components}";
                if (shells != expectedTopo.Shells)
                    return $"shell mismatch: got {shells}, expected {expectedTopo.Shells}";
                if (chi != expectedTopo.EulerCharacteristic)
                    return $"Euler characteristic mismatch: got {chi}, expected {expectedTopo.EulerCharacteristic}";
            }

            // Hex volume check (must be strictly positive on every hex)
            for (int hid = 0; hid < mesh.NumHexes; hid++)
            {
                double v = mesh.HexVolume(hid);
                if (!double.IsFinite(v) || v <= 0.0)
                    return $"hex {hid} has non-positive volume {v}";
            }

            return null;
        }

        static bool AreOppositeCyclic(int[] a, int[] b)
        {
            // Find a[0] in b; reversed b must match a cyclically
            int idx = -1;
            for (int i = 0; i < 4; i++) if (b[i] == a[0]) { idx = i; break; }
            if (idx < 0) return false;
            for (int i = 0; i < 4; i++)
            {
                if (a[i] != b[(idx - i + 4) & 3]) return false;
            }
            return true;
        }

        static SpikeHexMesh MakeUnitCube()
        {
            var m = new SpikeHexMesh();
            m.Vertices.AddRange(new[]
            {
                new Vector3d(0,0,0), new Vector3d(1,0,0), new Vector3d(1,1,0), new Vector3d(0,1,0),
                new Vector3d(0,0,1), new Vector3d(1,0,1), new Vector3d(1,1,1), new Vector3d(0,1,1),
            });
            m.Hexes.Add(new[] { 0, 1, 2, 3, 4, 5, 6, 7 });
            return m;
        }

        /// <summary>Self-test: oracle must accept a valid hex and reject each broken mutant.</summary>
        public static (bool ok, string detail) RunSelfTest()
        {
            var valid = MakeUnitCube();
            string r0 = NotValidReason(valid, new SurfaceTopologyStats { Components = 1, Shells = 1, EulerCharacteristic = 2 });
            if (r0 != null) return (false, $"valid unit cube rejected: {r0}");

            // Mutant 1: inverted hex (swap bottom and top)
            var m1 = MakeUnitCube();
            m1.Hexes[0] = new[] { 4, 5, 6, 7, 0, 1, 2, 3 };
            if (NotValidReason(m1) == null) return (false, "inverted hex was NOT rejected");

            // Mutant 2: single corner pushed through opposite face (degenerate/inverted corner)
            var m2 = MakeUnitCube();
            m2.Vertices[6] = new Vector3d(0, 0, 0);
            if (NotValidReason(m2) == null) return (false, "collapsed corner hex was NOT rejected");

            // Mutant 3: NaN vertex
            var m3 = MakeUnitCube();
            m3.Vertices[0] = new Vector3d(double.NaN, 0, 0);
            if (NotValidReason(m3) == null) return (false, "NaN vertex was NOT rejected");

            // Mutant 4: duplicate vertex index
            var m4 = MakeUnitCube();
            m4.Hexes[0] = new[] { 0, 0, 2, 3, 4, 5, 6, 7 };
            if (NotValidReason(m4) == null) return (false, "duplicate vertex index was NOT rejected");

            // Mutant 5: two adjacent hexes with wrong orientation on shared quad
            var m5 = MakeUnitCube();
            m5.Vertices.AddRange(new[]
            {
                new Vector3d(2,0,0), new Vector3d(2,1,0), new Vector3d(2,0,1), new Vector3d(2,1,1),
            });
            m5.Hexes.Add(new[] { 1, 8, 9, 2, 5, 10, 11, 6 });
            if (NotValidReason(m5) != null) return (false, $"valid 2-hex pair rejected: {NotValidReason(m5)}");

            // Flip vertex 8..11 wrong way -> duplicate edge/orientation or negative Orient3d
            m5.Hexes[1] = new[] { 5, 10, 11, 6, 1, 8, 9, 2 };
            if (NotValidReason(m5) == null) return (false, "flipped neighbor hex was NOT rejected");

            // Mutant 6: vertex-pinched boundary (two cubes touching only at vertex 6)
            var m6 = MakeUnitCube();
            m6.Vertices.AddRange(new[]
            {
                new Vector3d(2,1,1), new Vector3d(2,2,1), new Vector3d(1,2,1),
                new Vector3d(1,1,2), new Vector3d(2,1,2), new Vector3d(2,2,2), new Vector3d(1,2,2),
            });
            m6.Hexes.Add(new[] { 6, 8, 9, 10, 11, 12, 13, 14 });
            if (NotValidReason(m6) == null) return (false, "vertex-pinched hex mesh was NOT rejected");

            // Mutant 7: all 8 corner tets strictly positive (min det = +2), but 9th principal-axes subtet negative (det = -32)
            var m7 = new SpikeHexMesh();
            m7.Vertices.AddRange(new[]
            {
                new Vector3d(1, -1, 2), new Vector3d(-1, 0, 0), new Vector3d(0, 1, 2), new Vector3d(-1, 2, -2),
                new Vector3d(2, -1, -1), new Vector3d(0, 0, 0), new Vector3d(-1, 1, 3), new Vector3d(-1, 1, 1),
            });
            m7.Hexes.Add(new[] { 0, 1, 2, 3, 4, 5, 6, 7 });
            string r7 = NotValidReason(m7);
            if (r7 == null || !r7.Contains("principal axes"))
                return (false, $"Mutant 7 (9th subtet negative) was NOT rejected by principal axes check: {r7 ?? "accepted"}");

            return (true, "all 8 oracle self-tests passed");
        }
    }
}
