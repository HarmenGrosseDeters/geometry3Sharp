// Reusable benchmark-side CSR, coloring, and tet-record cache for gs.VolumetricMeshUntangler.
// Matches VolumetricMeshUntangler.cs floating-point operations, constants, ordering, and exact guards line-for-line
// so repeated calls on the same hex mesh topology are bit-identical without rebuilding CSR/coloring/tets each call.
// Strictly benchmark-only (zero library edits).

using System;
using System.Collections.Generic;
using System.Threading.Tasks;
using g3;
using gs;

namespace VolumetricUntanglerBenchmark
{
    internal enum UntanglerPinKind
    {
        AllFree,
        BndPinned,
        IntPinned,
        Custom
    }

    internal sealed class ReusableHexUntanglerSession
    {
        struct TetRecord
        {
            public int V0, V1, V2, V3;
            public int ElemId;
            public double M00, M11, M22;
        }

        struct TetRef
        {
            public int TetIdx;
            public int Role;
        }

        readonly int _nv;
        readonly int _nh;
        readonly int _numTets;
        readonly IReadOnlyList<int[]> _hexes;
        readonly bool[] _used;
        readonly int _firstUsed;

        // Prebuilt CSR incidence arrays & tet topology (allocated ONCE per mesh).
        readonly TetRecord[] _tets;
        readonly int[] _vtxTetCounts;
        readonly int[] _vtxTetStart;
        readonly TetRef[] _flatTets;
        readonly int[] _vtxElemStart;
        readonly int[] _flatElems;

        // Precomputed deterministic greedy colorings for the 3 repeated pin masks.
        readonly int[] _allFreeColorOf;
        readonly List<int>[] _allFreeColorLists;
        readonly int[] _bndPinnedColorOf;
        readonly List<int>[] _bndPinnedColorLists;
        readonly int[] _intPinnedColorOf;
        readonly List<int>[] _intPinnedColorLists;

        // Reusable scratch buffers.
        readonly Vector3d[] _x;
        readonly Vector3d[] _targetX;
        readonly double[] _localEdge;
        readonly double[] _hexRestLen;
        readonly bool[] _invalidElem;
        readonly Vector3d[] _xStageStart;
        readonly bool[] _activeVtxBuf;
        readonly bool[] _nextVtxBuf;
        readonly List<int> _activeColorBuf = new List<int>();
        readonly int[] _colorOfTmp;
        readonly HashSet<int> _usedColorsTmp = new HashSet<int>();

        static readonly int[][] LocalEdges = {
            new[] { 0, 1 }, new[] { 1, 2 }, new[] { 2, 3 }, new[] { 3, 0 },
            new[] { 4, 5 }, new[] { 5, 6 }, new[] { 6, 7 }, new[] { 7, 4 },
            new[] { 0, 4 }, new[] { 1, 5 }, new[] { 2, 6 }, new[] { 3, 7 }
        };

        static readonly int[][] CornerTets = {
            new[] { 1, 3, 4, 0 },
            new[] { 2, 0, 5, 1 },
            new[] { 3, 1, 6, 2 },
            new[] { 0, 2, 7, 3 },
            new[] { 7, 5, 0, 4 },
            new[] { 4, 6, 1, 5 },
            new[] { 5, 7, 2, 6 },
            new[] { 6, 4, 3, 7 }
        };

        public ReusableHexUntanglerSession(int nv, IReadOnlyList<int[]> hexes, bool[] isBnd)
        {
            _nv = nv;
            _nh = hexes.Count;
            _numTets = _nh * 8;
            _hexes = hexes;
            _used = new bool[nv];

            int firstUsed = -1;
            for (int hid = 0; hid < _nh; hid++) {
                int[] h = hexes[hid];
                for (int i = 0; i < 8; i++) _used[h[i]] = true;
            }
            for (int i = 0; i < nv; i++) {
                if (_used[i]) { firstUsed = i; break; }
            }
            _firstUsed = firstUsed;

            _tets = new TetRecord[_numTets];
            for (int hid = 0; hid < _nh; hid++) {
                int[] h = hexes[hid];
                for (int c = 0; c < 8; c++) {
                    int[] ct = CornerTets[c];
                    int idx = hid * 8 + c;
                    _tets[idx] = new TetRecord {
                        V0 = h[ct[3]], V1 = h[ct[0]], V2 = h[ct[1]], V3 = h[ct[2]],
                        ElemId = hid
                    };
                }
            }

            _vtxTetCounts = new int[nv];
            for (int ti = 0; ti < _numTets; ti++) {
                TetRecord tr = _tets[ti];
                _vtxTetCounts[tr.V0]++;
                _vtxTetCounts[tr.V1]++;
                _vtxTetCounts[tr.V2]++;
                _vtxTetCounts[tr.V3]++;
            }
            _vtxTetStart = new int[nv + 1];
            for (int i = 0; i < nv; i++) _vtxTetStart[i + 1] = _vtxTetStart[i] + _vtxTetCounts[i];
            _flatTets = new TetRef[_vtxTetStart[nv]];
            var tetCursor = (int[])_vtxTetStart.Clone();
            for (int ti = 0; ti < _numTets; ti++) {
                TetRecord tr = _tets[ti];
                _flatTets[tetCursor[tr.V0]++] = new TetRef { TetIdx = ti, Role = 0 };
                _flatTets[tetCursor[tr.V1]++] = new TetRef { TetIdx = ti, Role = 1 };
                _flatTets[tetCursor[tr.V2]++] = new TetRef { TetIdx = ti, Role = 2 };
                _flatTets[tetCursor[tr.V3]++] = new TetRef { TetIdx = ti, Role = 3 };
            }

            var vtxElemCounts = new int[nv];
            for (int eid = 0; eid < _nh; eid++) {
                int[] h = hexes[eid];
                for (int k = 0; k < 8; k++) vtxElemCounts[h[k]]++;
            }
            _vtxElemStart = new int[nv + 1];
            for (int i = 0; i < nv; i++) _vtxElemStart[i + 1] = _vtxElemStart[i] + vtxElemCounts[i];
            _flatElems = new int[_vtxElemStart[nv]];
            var elemCursor = (int[])_vtxElemStart.Clone();
            for (int eid = 0; eid < _nh; eid++) {
                int[] h = hexes[eid];
                for (int k = 0; k < 8; k++) _flatElems[elemCursor[h[k]]++] = eid;
            }

            // Precompute the 3 fixed deterministic greedy colorings.
            var allFree = new bool[nv];
            BuildColoring(allFree, out _allFreeColorOf, out _allFreeColorLists);
            BuildColoring(isBnd, out _bndPinnedColorOf, out _bndPinnedColorLists);
            var intPins = new bool[nv];
            for (int i = 0; i < nv; i++) intPins[i] = !isBnd[i];
            BuildColoring(intPins, out _intPinnedColorOf, out _intPinnedColorLists);

            _x = new Vector3d[nv];
            _targetX = new Vector3d[nv];
            _localEdge = new double[nv];
            _hexRestLen = new double[_nh];
            _invalidElem = new bool[_nh];
            _xStageStart = new Vector3d[nv];
            _activeVtxBuf = new bool[nv];
            _nextVtxBuf = new bool[nv];
            _colorOfTmp = new int[nv];
        }

        void BuildColoring(bool[] pinned, out int[] colorOf, out List<int>[] colorLists)
        {
            colorOf = new int[_nv];
            BuildColoringInto(pinned, colorOf);
            int maxColor = -1;
            for (int vid = 0; vid < _nv; vid++)
                if (colorOf[vid] > maxColor) maxColor = colorOf[vid];
            int numColors = maxColor + 1;
            colorLists = new List<int>[numColors];
            for (int c = 0; c < numColors; c++) colorLists[c] = new List<int>();
            for (int vid = 0; vid < _nv; vid++) {
                if (colorOf[vid] >= 0) colorLists[colorOf[vid]].Add(vid);
            }
        }

        void BuildColoringInto(bool[] pinned, int[] colorOf)
        {
            for (int i = 0; i < _nv; i++) colorOf[i] = -1;
            for (int vid = 0; vid < _nv; vid++) {
                if (!_used[vid] || pinned[vid] || _vtxTetCounts[vid] == 0) continue;
                _usedColorsTmp.Clear();
                for (int ei = _vtxElemStart[vid]; ei < _vtxElemStart[vid + 1]; ei++) {
                    int[] h = _hexes[_flatElems[ei]];
                    for (int k = 0; k < 8; k++) {
                        int c = colorOf[h[k]];
                        if (c >= 0) _usedColorsTmp.Add(c);
                    }
                }
                int chosen = 0;
                while (_usedColorsTmp.Contains(chosen)) chosen++;
                colorOf[vid] = chosen;
            }
        }

        public Vector3d[] Run(
            Vector3d[] inputVerts,
            bool[] pinned,
            UntanglerPinKind pinKind,
            Vector3d[] targets,
            double targetWeight,
            double shapeWeight,
            int maxStages,
            int sweepsPerStage,
            int polishSweeps,
            bool enableParallel,
            Func<bool> cancelF,
            bool knownValid,
            out int stagesUsed,
            out int sweepsUsed,
            out bool cancelled)
        {
            stagesUsed = 0;
            sweepsUsed = 0;
            cancelled = false;
            if (_firstUsed < 0) return (Vector3d[])inputVerts.Clone();

            const double minEps = 1e-12;

            // Exact shift-and-power-of-two scale frame over used vertices only (matches VolumetricMeshUntangler).
            Vector3d origin = inputVerts[_firstUsed];
            double extent = 0.0;
            for (int i = 0; i < _nv; i++) {
                if (!_used[i]) continue;
                Vector3d d = inputVerts[i] - origin;
                double m = Math.Max(Math.Abs(d.x), Math.Max(Math.Abs(d.y), Math.Abs(d.z)));
                if (m > extent) extent = m;
            }
            if (!(extent > 0.0) || !IsFinite(extent))
                return (Vector3d[])inputVerts.Clone();
            int scaleExp = PowerScaleExp(extent);

            for (int i = 0; i < _nv; i++) {
                if (_used[i]) _x[i] = ScaleVec(inputVerts[i] - origin, -scaleExp);
            }

            bool hasTargets = targets != null && targetWeight > 0.0;
            if (hasTargets) {
                for (int i = 0; i < _nv; i++) {
                    if (!_used[i] || pinned[i]) continue;
                    _targetX[i] = ScaleVec(targets[i] - origin, -scaleExp);
                }
            }

            // Compute characteristic edge length (normalized) and per-vertex local edge length.
            for (int i = 0; i < _nv; i++) _localEdge[i] = double.MaxValue;
            double edgeLenSum = 0.0;
            long edgeLenCount = 0;
            for (int hid = 0; hid < _nh; hid++) {
                int[] h = _hexes[hid];
                double hSum = 0.0;
                for (int e = 0; e < 12; e++) {
                    int[] le = LocalEdges[e];
                    int a = h[le[0]], b = h[le[1]];
                    double len = (_x[b] - _x[a]).Length;
                    hSum += len;
                    edgeLenSum += len;
                    edgeLenCount++;
                    if (len > 0.0) {
                        if (len < _localEdge[a]) _localEdge[a] = len;
                        if (len < _localEdge[b]) _localEdge[b] = len;
                    }
                }
                _hexRestLen[hid] = hSum / 12.0;
            }

            double charLen = edgeLenCount > 0 ? edgeLenSum / edgeLenCount : 0.1;
            if (!(charLen > 0.0) || !IsFinite(charLen)) charLen = 0.1;
            for (int i = 0; i < _nv; i++) {
                if (_localEdge[i] == double.MaxValue || !(_localEdge[i] > 0.0))
                    _localEdge[i] = charLen;
            }
            double minHexLen = 1e-6 * charLen;
            for (int hid = 0; hid < _nh; hid++) {
                if (!(_hexRestLen[hid] > minHexLen)) _hexRestLen[hid] = charLen;
                double invS = 1.0 / _hexRestLen[hid];
                int baseIdx = hid * 8;
                for (int c = 0; c < 8; c++) {
                    _tets[baseIdx + c].M00 = invS;
                    _tets[baseIdx + c].M11 = invS;
                    _tets[baseIdx + c].M22 = invS;
                }
            }

            // Select precomputed coloring or compute custom coloring using prebuilt CSR.
            int[] colorOf;
            List<int>[] colorLists;
            if (pinKind == UntanglerPinKind.AllFree) {
                colorOf = _allFreeColorOf;
                colorLists = _allFreeColorLists;
            } else if (pinKind == UntanglerPinKind.BndPinned) {
                colorOf = _bndPinnedColorOf;
                colorLists = _bndPinnedColorLists;
            } else if (pinKind == UntanglerPinKind.IntPinned) {
                colorOf = _intPinnedColorOf;
                colorLists = _intPinnedColorLists;
            } else {
                BuildColoringInto(pinned, _colorOfTmp);
                colorOf = _colorOfTmp;
                int maxColor = -1;
                for (int vid = 0; vid < _nv; vid++)
                    if (colorOf[vid] > maxColor) maxColor = colorOf[vid];
                int nc = maxColor + 1;
                colorLists = new List<int>[nc];
                for (int c = 0; c < nc; c++) colorLists[c] = new List<int>();
                for (int vid = 0; vid < _nv; vid++)
                    if (colorOf[vid] >= 0) colorLists[colorOf[vid]].Add(vid);
            }
            int numColors = colorLists.Length;

            Vector3d ToWorld(int i, in Vector3d xi)
            {
                return (!_used[i] || pinned[i]) ? inputVerts[i] : origin + ScaleVec(xi, scaleExp);
            }

            bool AllIncidentElemsValid(int vid, in Vector3d cand)
            {
                Vector3d candW = ToWorld(vid, cand);
                if (!IsFinite(candW)) return false;
                for (int ei = _vtxElemStart[vid]; ei < _vtxElemStart[vid + 1]; ei++) {
                    int[] h = _hexes[_flatElems[ei]];
                    Vector3d p0 = h[0] == vid ? candW : ToWorld(h[0], _x[h[0]]);
                    Vector3d p1 = h[1] == vid ? candW : ToWorld(h[1], _x[h[1]]);
                    Vector3d p2 = h[2] == vid ? candW : ToWorld(h[2], _x[h[2]]);
                    Vector3d p3 = h[3] == vid ? candW : ToWorld(h[3], _x[h[3]]);
                    Vector3d p4 = h[4] == vid ? candW : ToWorld(h[4], _x[h[4]]);
                    Vector3d p5 = h[5] == vid ? candW : ToWorld(h[5], _x[h[5]]);
                    Vector3d p6 = h[6] == vid ? candW : ToWorld(h[6], _x[h[6]]);
                    Vector3d p7 = h[7] == vid ? candW : ToWorld(h[7], _x[h[7]]);
                    if (!HexMeshQuality.IsHexValid(p0, p1, p2, p3, p4, p5, p6, p7, out _))
                        return false;
                }
                return true;
            }

            int CountInvalidWorking(out double minDet, bool[] invalidElemMask)
            {
                if (invalidElemMask != null) Array.Clear(invalidElemMask, 0, invalidElemMask.Length);
                minDet = double.MaxValue;
                int bad = 0;
                for (int ti = 0; ti < _numTets; ti++) {
                    TetRecord tr = _tets[ti];
                    Vector3d e0 = _x[tr.V1] - _x[tr.V0];
                    Vector3d e1 = _x[tr.V2] - _x[tr.V0];
                    Vector3d e2 = _x[tr.V3] - _x[tr.V0];
                    Vector3d j0 = e0 * tr.M00;
                    Vector3d j1 = e1 * tr.M11;
                    Vector3d j2 = e2 * tr.M22;
                    double det = j0.Dot(j1.Cross(j2));
                    if (det < minDet) minDet = det;
                }
                for (int hid = 0; hid < _nh; hid++) {
                    int[] h = _hexes[hid];
                    if (!HexMeshQuality.IsHexValid(
                        ToWorld(h[0], _x[h[0]]), ToWorld(h[1], _x[h[1]]), ToWorld(h[2], _x[h[2]]), ToWorld(h[3], _x[h[3]]),
                        ToWorld(h[4], _x[h[4]]), ToWorld(h[5], _x[h[5]]), ToWorld(h[6], _x[h[6]]), ToWorld(h[7], _x[h[7]]),
                        out _)) {
                        bad++;
                        if (invalidElemMask != null) invalidElemMask[hid] = true;
                    }
                }
                return bad;
            }

            void UpdateVertex(int vid, double eps, bool strictExactGuard)
            {
                int ts = _vtxTetStart[vid], te = _vtxTetStart[vid + 1];
                if (ts == te) return;

                double theta = shapeWeight;
                Vector3d p = _x[vid];
                double curE = 0.0;
                double gx = 0.0, gy = 0.0, gz = 0.0;
                double h00 = 0.0, h01 = 0.0, h02 = 0.0, h11 = 0.0, h12 = 0.0, h22 = 0.0;

                for (int i = ts; i < te; i++) {
                    TetRef tr = _flatTets[i];
                    TetRecord rec = _tets[tr.TetIdx];
                    EvalTetEnergyGradHess(rec, tr.Role, _x[rec.V0], _x[rec.V1], _x[rec.V2], _x[rec.V3], eps, theta,
                        out double eTet, out Vector3d g, out double th00, out double th01, out double th02, out double th11, out double th12, out double th22);
                    if (!IsFinite(eTet)) {
                        curE = double.PositiveInfinity;
                        continue;
                    }
                    curE += eTet;
                    gx += g.x; gy += g.y; gz += g.z;
                    h00 += th00; h01 += th01; h02 += th02;
                    h11 += th11; h12 += th12; h22 += th22;
                }

                Vector3d tgt = hasTargets ? _targetX[vid] : Vector3d.Zero;
                double invL2 = 0.0;
                if (hasTargets) {
                    double le = _localEdge[vid];
                    invL2 = 1.0 / (le * le + 1e-30);
                    double dx = p.x - tgt.x, dy = p.y - tgt.y, dz = p.z - tgt.z;
                    curE += 0.5 * targetWeight * (dx * dx + dy * dy + dz * dz) * invL2;
                    double w = targetWeight * invL2;
                    gx += w * dx; gy += w * dy; gz += w * dz;
                    h00 += w; h11 += w; h22 += w;
                }

                double gNorm = Math.Sqrt(gx * gx + gy * gy + gz * gz);
                if (!IsFinite(gNorm) || gNorm <= 1e-14) return;

                double trace = h00 + h11 + h22;
                double damp = Math.Max(1e-9, 1e-4 * Math.Abs(trace));
                Vector3d step;
                if (!SolveSym3x3(h00 + damp, h01, h02, h11 + damp, h12, h22 + damp, -gx, -gy, -gz, out step) ||
                    (step.x * gx + step.y * gy + step.z * gz) >= 0.0) {
                    double invH = 1.0 / Math.Max(1e-12, trace / 3.0 + damp);
                    step = new Vector3d(-gx * invH, -gy * invH, -gz * invH);
                }

                double maxMove = 0.5 * _localEdge[vid];
                double sLen = step.Length;
                if (!IsFinite(sLen) || sLen <= 1e-15) return;
                if (sLen > maxMove) step *= (maxMove / sLen);

                double alpha = 1.0;
                for (int ls = 0; ls < 10; ls++) {
                    Vector3d cand = p + alpha * step;
                    if (!IsFinite(cand)) { alpha *= 0.5; continue; }
                    if (strictExactGuard && !AllIncidentElemsValid(vid, cand)) { alpha *= 0.5; continue; }

                    double newE = 0.0;
                    bool ok = true;
                    for (int i = ts; i < te; i++) {
                        TetRef tr = _flatTets[i];
                        TetRecord rec = _tets[tr.TetIdx];
                        Vector3d p0 = tr.Role == 0 ? cand : _x[rec.V0];
                        Vector3d p1 = tr.Role == 1 ? cand : _x[rec.V1];
                        Vector3d p2 = tr.Role == 2 ? cand : _x[rec.V2];
                        Vector3d p3 = tr.Role == 3 ? cand : _x[rec.V3];
                        double eTet = EvalTetEnergy(rec, p0, p1, p2, p3, eps, theta);
                        if (!IsFinite(eTet)) { ok = false; break; }
                        newE += eTet;
                    }
                    if (ok && hasTargets) {
                        Vector3d d = cand - tgt;
                        newE += 0.5 * targetWeight * d.LengthSquared * invL2;
                    }
                    if (ok && newE <= curE + 1e-12) {
                        _x[vid] = cand;
                        return;
                    }
                    alpha *= 0.5;
                }
            }

            bool[] BuildActiveVertexMask(bool[] invalidElemMask, int rings)
            {
                Array.Clear(_activeVtxBuf, 0, _nv);
                for (int eid = 0; eid < _nh; eid++) {
                    if (!invalidElemMask[eid]) continue;
                    int[] h = _hexes[eid];
                    for (int k = 0; k < 8; k++) _activeVtxBuf[h[k]] = true;
                }
                if (rings <= 0) return _activeVtxBuf;
                for (int r = 0; r < rings; r++) {
                    Array.Copy(_activeVtxBuf, _nextVtxBuf, _nv);
                    for (int eid = 0; eid < _nh; eid++) {
                        int[] h = _hexes[eid];
                        bool hit = false;
                        for (int k = 0; k < 8; k++) if (_activeVtxBuf[h[k]]) { hit = true; break; }
                        if (hit) {
                            for (int k = 0; k < 8; k++) _nextVtxBuf[h[k]] = true;
                        }
                    }
                    Array.Copy(_nextVtxBuf, _activeVtxBuf, _nv);
                }
                return _activeVtxBuf;
            }

            void SweepAllColors(double eps, bool strictExactGuard, bool[] activeMask)
            {
                for (int c = 0; c < numColors; c++) {
                    List<int> list = colorLists[c];
                    if (activeMask != null) {
                        _activeColorBuf.Clear();
                        for (int i = 0; i < list.Count; i++) {
                            int vid = list[i];
                            if (activeMask[vid]) _activeColorBuf.Add(vid);
                        }
                        list = _activeColorBuf;
                    }
                    int count = list.Count;
                    if (count == 0) continue;
                    if (enableParallel && count >= 32) {
                        Parallel.For(0, count, idx => UpdateVertex(list[idx], eps, strictExactGuard));
                    } else {
                        for (int idx = 0; idx < count; idx++)
                            UpdateVertex(list[idx], eps, strictExactGuard);
                    }
                }
            }

            int badWork = 0;
            if (!knownValid || maxStages > 0) {
                badWork = CountInvalidWorking(out double minDetStart, _invalidElem);
                double epsStart = Math.Max(1e-3, Math.Sqrt(Math.Max(0.0, -minDetStart)) * 0.5);
                if (epsStart < minEps) epsStart = minEps;

                // Phase 1: Regularized continuation while any element is invalid.
                if (badWork > 0 && numColors > 0 && maxStages > 0) {
                    double eps = epsStart;
                    double stagDispThresh = 1e-4 * charLen;
                    int bestBadWork = badWork;
                    double bestMinDet = minDetStart;
                    int stagnantStages = 0;

                    for (int stage = 0; stage < maxStages; stage++) {
                        if (cancelF != null && cancelF()) { cancelled = true; break; }
                        for (int i = 0; i < _nv; i++)
                            if (colorOf[i] >= 0) _xStageStart[i] = _x[i];

                        bool[] activeMask = (stage >= 2 && (stage & 3) != 0 && (long)badWork * 4L < _nh)
                            ? BuildActiveVertexMask(_invalidElem, 2)
                            : null;
                        bool usedActiveMask = activeMask != null;

                        stagesUsed++;
                        for (int sw = 0; sw < sweepsPerStage; sw++) {
                            if (cancelF != null && cancelF()) { cancelled = true; break; }
                            SweepAllColors(eps, false, activeMask);
                            sweepsUsed++;
                        }
                        if (cancelled) break;
                        badWork = CountInvalidWorking(out double minDetNow, _invalidElem);
                        if (badWork == 0) break;

                        bool[] badVerts = BuildActiveVertexMask(_invalidElem, 0);
                        double maxBadDisp = 0.0;
                        for (int i = 0; i < _nv; i++) {
                            if (colorOf[i] < 0 || !badVerts[i]) continue;
                            Vector3d d = _x[i] - _xStageStart[i];
                            double mx = Math.Max(Math.Abs(d.x), Math.Max(Math.Abs(d.y), Math.Abs(d.z)));
                            if (mx > maxBadDisp) maxBadDisp = mx;
                        }

                        bool improvedBad = badWork < bestBadWork;
                        if (improvedBad) bestBadWork = badWork;
                        bool improvedDet = bestMinDet < -1e-2 && minDetNow > bestMinDet * 0.90;
                        if (improvedDet || (bestMinDet < 0.0 && minDetNow >= 0.0)) bestMinDet = minDetNow;

                        if (!improvedBad && !improvedDet && (bestMinDet < 0.0 || maxBadDisp <= stagDispThresh)) {
                            stagnantStages++;
                            if (stagnantStages >= 3 && !usedActiveMask) break;
                        } else {
                            stagnantStages = 0;
                        }
                        eps = Math.Max(minEps, Math.Min(eps * 0.5, Math.Sqrt(Math.Max(0.0, -minDetNow)) * 0.25 + minEps));
                    }
                }
            }

            // Phase 2: Exact-guarded polish once all elements are valid.
            if (!cancelled && badWork == 0 && numColors > 0) {
                for (int sw = 0; sw < polishSweeps; sw++) {
                    if (cancelF != null && cancelF()) { cancelled = true; break; }
                    SweepAllColors(0.0, true, null);
                    sweepsUsed++;
                }
            }

            if (cancelled) return null;

            // Restore exact world coordinates (pinned and unused vertices keep exact original doubles).
            var outVerts = new Vector3d[_nv];
            for (int i = 0; i < _nv; i++) {
                outVerts[i] = (!_used[i] || pinned[i]) ? inputVerts[i] : origin + ScaleVec(_x[i], scaleExp);
            }
            return outVerts;
        }

        static bool IsFinite(double v) => Math.Abs(v) <= double.MaxValue;
        static bool IsFinite(in Vector3d v) => IsFinite(v.x) && IsFinite(v.y) && IsFinite(v.z);

        static Vector3d ScaleVec(in Vector3d v, int exp)
        {
            return new Vector3d(
                ExactPoint3.ScaleB(v.x, exp),
                ExactPoint3.ScaleB(v.y, exp),
                ExactPoint3.ScaleB(v.z, exp));
        }

        static int PowerScaleExp(double extent)
        {
            long bits = BitConverter.DoubleToInt64Bits(extent);
            int rawExp = (int)((bits >> 52) & 0x7FFL);
            long mant = bits & ((1L << 52) - 1L);
            if (rawExp == 0) {
                if (mant == 0L) return 0;
                int e = -1022;
                while ((mant & (1L << 52)) == 0) { mant <<= 1; e--; }
                return mant == (1L << 52) ? e : e + 1;
            }
            int exp = rawExp - 1023;
            return mant == 0 ? exp : exp + 1;
        }

        static double DeterministicCbrtPositive(double x)
        {
            double y = g3.CoreMathPort.CoreMath.Exp(g3.CoreMathPort.CoreMath.Log(x) * (1.0 / 3.0));
            for (int i = 0; i < 2; i++) {
                double y3 = y * y * y;
                double num = y3 + 2.0 * x;
                double den = 2.0 * y3 + x;
                if (den > 0.0 && IsFinite(num) && IsFinite(den))
                    y *= num / den;
            }
            return y;
        }

        static bool SolveSym3x3(
            double a00, double a01, double a02, double a11, double a12, double a22,
            double b0, double b1, double b2, out Vector3d x)
        {
            double c00 = a11 * a22 - a12 * a12;
            double c01 = a02 * a12 - a01 * a22;
            double c02 = a01 * a12 - a02 * a11;
            double det = a00 * c00 + a01 * c01 + a02 * c02;
            if (!IsFinite(det) || Math.Abs(det) <= 1e-24) {
                x = Vector3d.Zero;
                return false;
            }
            double invDet = 1.0 / det;
            double c11 = a00 * a22 - a02 * a02;
            double c12 = a01 * a02 - a00 * a12;
            double c22 = a00 * a11 - a01 * a01;
            x = new Vector3d(
                (c00 * b0 + c01 * b1 + c02 * b2) * invDet,
                (c01 * b0 + c11 * b1 + c12 * b2) * invDet,
                (c02 * b0 + c12 * b1 + c22 * b2) * invDet);
            return IsFinite(x);
        }

        static void EvalChi(double det, double eps, out double r, out double chi)
        {
            if (eps <= 0.0) { r = det; chi = det; return; }
            double a = Math.Abs(det);
            double b = 2.0 * eps;
            double m = a > b ? a : b;
            double sa = a / m;
            double sb = b / m;
            r = m * Math.Sqrt(sa * sa + sb * sb);
            chi = det >= 0.0 ? 0.5 * (det + r) : (2.0 * eps * eps) / (r - det);
        }

        static double EvalTetEnergy(
            in TetRecord rec, in Vector3d p0, in Vector3d p1, in Vector3d p2, in Vector3d p3,
            double eps, double theta)
        {
            Vector3d e0 = p1 - p0;
            Vector3d e1 = p2 - p0;
            Vector3d e2 = p3 - p0;
            Vector3d j0 = e0 * rec.M00;
            Vector3d j1 = e1 * rec.M11;
            Vector3d j2 = e2 * rec.M22;
            double det = j0.Dot(j1.Cross(j2));
            if (eps <= 0.0 && det <= 0.0) return double.PositiveInfinity;
            EvalChi(det, eps, out _, out double chi);
            if (!(chi > 1e-30) || !IsFinite(chi)) return double.PositiveInfinity;
            double frob2 = j0.LengthSquared + j1.LengthSquared + j2.LengthSquared;
            double cb = DeterministicCbrtPositive(chi);
            double chi23 = cb * cb;
            double invChi = 1.0 / chi;
            return theta * (frob2 / (3.0 * chi23)) + (1.0 - theta) * ((1.0 + det * det) * 0.5 * invChi);
        }

        static void EvalTetEnergyGradHess(
            in TetRecord rec, int role,
            in Vector3d p0, in Vector3d p1, in Vector3d p2, in Vector3d p3,
            double eps, double theta,
            out double energy, out Vector3d grad,
            out double h00, out double h01, out double h02,
            out double h11, out double h12, out double h22)
        {
            Vector3d e0 = p1 - p0;
            Vector3d e1 = p2 - p0;
            Vector3d e2 = p3 - p0;
            Vector3d j0 = e0 * rec.M00;
            Vector3d j1 = e1 * rec.M11;
            Vector3d j2 = e2 * rec.M22;

            Vector3d c0 = j1.Cross(j2);
            Vector3d c1 = j2.Cross(j0);
            Vector3d c2 = j0.Cross(j1);
            double det = j0.Dot(c0);

            if (eps <= 0.0 && det <= 0.0) {
                energy = double.PositiveInfinity;
                grad = Vector3d.Zero;
                h00 = h11 = h22 = 1.0;
                h01 = h02 = h12 = 0.0;
                return;
            }
            EvalChi(det, eps, out double r, out double chi);
            if (!(chi > 1e-30) || !IsFinite(chi)) {
                energy = double.PositiveInfinity;
                grad = Vector3d.Zero;
                h00 = h11 = h22 = 1.0;
                h01 = h02 = h12 = 0.0;
                return;
            }

            double dchi = eps <= 0.0 ? 1.0 : (chi / r);
            double epsOverR = eps <= 0.0 ? 0.0 : (eps / r);
            double ddchi = eps <= 0.0 ? 0.0 : (2.0 * epsOverR * epsOverR / r);

            double frob2 = j0.LengthSquared + j1.LengthSquared + j2.LengthSquared;
            double cb = DeterministicCbrtPositive(chi);
            double chi23 = cb * cb;
            double invChi = 1.0 / chi;

            energy = theta * (frob2 / (3.0 * chi23)) + (1.0 - theta) * ((1.0 + det * det) * 0.5 * invChi);

            double eF = theta / (3.0 * chi23);
            double eD = theta * (-(2.0 / 9.0) * frob2 * invChi / chi23 * dchi)
                      + (1.0 - theta) * (det * invChi - (1.0 + det * det) * 0.5 * invChi * invChi * dchi);
            double eFd = -(2.0 / 9.0) * theta * invChi / chi23 * dchi;
            double eDd = theta * frob2 * (2.0 / 9.0) * ((5.0 / 3.0) * dchi * dchi * invChi * invChi / chi23 - ddchi * invChi / chi23)
                       + (1.0 - theta) * (invChi - 2.0 * det * dchi * invChi * invChi
                                          + (1.0 + det * det) * (dchi * dchi * invChi * invChi * invChi - 0.5 * ddchi * invChi * invChi));

            double w0 = 0.0, w1 = 0.0, w2 = 0.0;
            if (role == 1) w0 = rec.M00;
            else if (role == 2) w1 = rec.M11;
            else if (role == 3) w2 = rec.M22;
            else { w0 = -rec.M00; w1 = -rec.M11; w2 = -rec.M22; }

            Vector3d u = w0 * j0 + w1 * j1 + w2 * j2;
            Vector3d v = w0 * c0 + w1 * c1 + w2 * c2;
            grad = 2.0 * eF * u + eD * v;

            double a = 2.0 * eF * (w0 * w0 + w1 * w1 + w2 * w2);
            double b = 2.0 * eFd;
            double cPos = Math.Max(eDd, b * b * u.LengthSquared / (a + 1e-30));

            h00 = a + 2.0 * b * u.x * v.x + cPos * v.x * v.x;
            h11 = a + 2.0 * b * u.y * v.y + cPos * v.y * v.y;
            h22 = a + 2.0 * b * u.z * v.z + cPos * v.z * v.z;
            h01 = b * (u.x * v.y + u.y * v.x) + cPos * v.x * v.y;
            h02 = b * (u.x * v.z + u.z * v.x) + cPos * v.x * v.z;
            h12 = b * (u.y * v.z + u.z * v.y) + cPos * v.y * v.z;
        }
    }
}
