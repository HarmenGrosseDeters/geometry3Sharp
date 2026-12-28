using System;
using System.Collections.Generic;
using System.Numerics;
using System.Runtime.CompilerServices;

// Coupled rounding: the state of the coupled complex
namespace g3
{
    public partial class ExactMeshPartition
    {
        internal sealed class CoupledComplexState
        {
            public ExactMeshPartition Owner;
            public Vector3d[] Pos;
            public Vector3d[] OrigPos;
            public int[] VComp;
            public double[] CompMaxAbs;
            public double[] CompDiag;
            public double[] AreaDiag;
            public List<int>[] MergedVerts;
            // #2205: the fans of the exact complex the coupled rounding started from (null: no comparison, as for a test state)
            public ExactComplexFans ExactFans;
            // the crossings of the vertex or pair whose move is searched
            public readonly PairOrder Pairs = new PairOrder();

            public Index3i[] Tris;
            public int[] Sheets;
            public TriangleProvenance[] Prov;
            public List<Index2i> SheetKeys;
            public int[] ShellBack;
            public int[] ShellFront;

            public List<int>[] VertTris;
            public List<CoupledShell> Shells;
            public List<int>[] VertShells;
            public TriangleBoxTree Tree;
            public bool[] TriDead;

            // Deterministic work counters
            public int TotalSingleEvals;
            public int TotalJointEvals;
            public int TotalJointProbes;
            public int TotalCollapses;
            public int TotalCollapseAttempts;
            public int TotalSingleMoves;
            public int TotalPairMoves;
            public int AntiTunnelRejects;
            public long TotalShellVolTriEvals;

            /// <summary> index of the incident triangle whose sweep was rejected last at the corner (or pair) in hand, -1: none yet (swept_order) </summary>
            public int LastSweptReject = -1;
            /// <summary> places rejected by the sweep of that triangle alone, before their defects were counted </summary>
            public int SweptRejectsFirst;
            /// <summary> for tests: remember no rejected sweep </summary>
            internal bool ForgetSweepForTest;

            public const int MaxDiscreteCandidatesPerVertex = 512;
            public const int MaxTotalSingleEvals = 32768;
            public const int MaxJointProbesPerPair = 8192;
            public const int MaxTotalJointProbes = 131072;
            public const int MaxJointEvalsPerPair = 128;
            public const int MaxTotalJointEvals = 2048;
            public const int MaxTotalCollapseAttempts = 4096;

            public void RebuildAdjacencyAndTree()
            {
                int nV = Pos.Length;
                int nT = Tris.Length;
                TriDead = new bool[nT];
                VertTris = build_vert_tris(nV, Tris);

                for (int s = 0; s < Shells.Count; ++s) {
                    Shells[s].FlatTris.Clear();
                    Shells[s].SortedVerts.Clear();
                }
                for (int ti = 0; ti < nT; ++ti) {
                    int sb = ShellBack[ti];
                    if (sb >= 0) Shells[sb].FlatTris.Add(ti);
                    int sf = ShellFront[ti];
                    if (sf >= 0) Shells[sf].FlatTris.Add(ti);
                }

                VertShells = new List<int>[nV];
                for (int v = 0; v < nV; ++v) VertShells[v] = new List<int>();
                for (int s = 0; s < Shells.Count; ++s)
                    RebuildSingleShellCache(s, addToVertShells: true);

                Tree = Owner.build_padded_tri_tree(Pos, OrigPos, VComp, CompMaxAbs, CompDiag, Tris);
            }

            public void RebuildSingleShellCache(int s, bool addToVertShells)
            {
                var sh = Shells[s];
                sh.SortedVerts.Clear();
                sh.LiveTriCount = sh.FlatTris.Count;
                sh.VertToTris = new Dictionary<int, List<int>>();
                sh.HasExactVol6 = false;
                sh.ExactVol6 = ExactDyadic.Zero;

                var vSeen = new HashSet<int>();
                for (int k = 0; k < sh.FlatTris.Count; ++k) {
                    int ti = sh.FlatTris[k];
                    Index3i t = Tris[ti];
                    if (vSeen.Add(t.a)) sh.SortedVerts.Add(t.a);
                    if (vSeen.Add(t.b)) sh.SortedVerts.Add(t.b);
                    if (vSeen.Add(t.c)) sh.SortedVerts.Add(t.c);
                    AddShellVertTri(sh.VertToTris, t.a, ti);
                    AddShellVertTri(sh.VertToTris, t.b, ti);
                    AddShellVertTri(sh.VertToTris, t.c, ti);
                }
                sh.SortedVerts.Sort();
                int nSV = sh.SortedVerts.Count;
                if (addToVertShells) {
                    for (int k = 0; k < nSV; ++k)
                        add_sorted_unique(VertShells[sh.SortedVerts[k]], s);
                }

                if (sh.FlatTris.Count == 0 || nSV < 4) {
                    sh.Origin = Vector3d.Zero;
                    sh.VolInterval = new ExactInterval(0.0, 0.0);
                    return;
                }

                sh.Origin = OrigPos[sh.SortedVerts[0]];
                var sum = new ExactInterval(0.0, 0.0);
                for (int k = 0; k < sh.FlatTris.Count; ++k) {
                    Index3i ot = OrientedShellTri(sh, sh.FlatTris[k]);
                    sum = sum + tri_vol6_interval(Pos[ot.a], Pos[ot.b], Pos[ot.c], sh.Origin);
                }
                sh.VolInterval = sum;
                TotalShellVolTriEvals += sh.FlatTris.Count;
            }

            static void AddShellVertTri(Dictionary<int, List<int>> map, int gv, int ti)
            {
                List<int> list;
                if (!map.TryGetValue(gv, out list)) {
                    list = new List<int>(6);
                    map[gv] = list;
                }
                if (list.Count == 0 || list[list.Count - 1] != ti)
                    list.Add(ti);
            }

            // Without cap flips, the only topology edit is edge collapse dropV -> keepV obeying within_orig_bounds,
            // which is transitive over MergedVerts; thus the initial D2-padded TriangleBoxTree stays conservatively
            // valid across chained collapses and only tombstoned TriDead entries need filtering.
            public void QueryTree(AxisAlignedBox3d box, List<int> outBuf)
            {
                outBuf.Clear();
                Tree.Query(box, outBuf);
                int w = 0;
                for (int i = 0; i < outBuf.Count; ++i) {
                    int ti = outBuf[i];
                    if (!TriDead[ti]) outBuf[w++] = ti;
                }
                while (outBuf.Count > w) outBuf.RemoveAt(outBuf.Count - 1);
            }

            public void CompactDeadTriangles()
            {
                int deadCount = 0;
                for (int ti = 0; ti < Tris.Length; ++ti)
                    if (TriDead[ti]) deadCount++;
                if (deadCount == 0) return;

                int newCount = Tris.Length - deadCount;
                var keptTris = new Index3i[newCount];
                var keptSheets = new int[newCount];
                var keptProv = Prov != null ? new TriangleProvenance[newCount] : null;
                var keptSB = new int[newCount];
                var keptSF = new int[newCount];
                int w = 0;
                for (int ti = 0; ti < Tris.Length; ++ti) {
                    if (TriDead[ti]) continue;
                    keptTris[w] = Tris[ti];
                    keptSheets[w] = Sheets[ti];
                    if (keptProv != null) keptProv[w] = Prov[ti];
                    keptSB[w] = ShellBack[ti];
                    keptSF[w] = ShellFront[ti];
                    w++;
                }
                Tris = keptTris;
                Sheets = keptSheets;
                if (keptProv != null) Prov = keptProv;
                ShellBack = keptSB;
                ShellFront = keptSF;
            }

            public Index3i OrientedShellTri(CoupledShell sh, int flatTriIdx)
            {
                Index3i t = Tris[flatTriIdx];
                return SheetKeys[Sheets[flatTriIdx]].a == sh.MaterialId ? t : new Index3i(t.a, t.c, t.b);
            }

            public ExactDyadic ShellExactVol6Fresh(CoupledShell sh)
            {
                ExactDyadic sum = ExactDyadic.Zero;
                for (int k = 0; k < sh.FlatTris.Count; ++k) {
                    int ti = sh.FlatTris[k];
                    if (TriDead != null && TriDead[ti]) continue;
                    Index3i ot = OrientedShellTri(sh, ti);
                    sum = sum + det3_exact_dyadic(Pos[ot.a], Pos[ot.b], Pos[ot.c], sh.Origin);
                }
                return sum;
            }

            ExactDyadic EnsureExactVol6(CoupledShell sh)
            {
                if (!sh.HasExactVol6) {
                    sh.ExactVol6 = ShellExactVol6Fresh(sh);
                    sh.HasExactVol6 = true;
                    TotalShellVolTriEvals += sh.LiveTriCount;
                }
                return sh.ExactVol6;
            }

            // O(1) fast path via interval enclosure, exact lazy BigInteger fallback only if interval straddles 0.
            public int ShellVolumeSignCurrent(CoupledShell sh)
            {
                if (sh.LiveTriCount < 4) return 0;
                int s = sh.VolInterval.Sign();
                if (s == 1 || s == -1) return s;
                return EnsureExactVol6(sh).Sign;
            }

            // O(deg(u) + deg(v)) incremental exact shell volume sign for a 1V or 2V candidate move.
            // State.Pos currently holds the CANDIDATE positions at movedU (and movedV >= 0), while oldU / oldV
            // hold the committed positions reflected in sh.VolInterval / sh.ExactVol6.
            public int ShellVolumeSignAfterMove(CoupledShell sh, int movedU, Vector3d oldU, int movedV, Vector3d oldV)
            {
                if (sh.LiveTriCount < 4) return 0;
                List<int> listU = null, listV = null;
                if (movedU >= 0) sh.VertToTris.TryGetValue(movedU, out listU);
                if (movedV >= 0) sh.VertToTris.TryGetValue(movedV, out listV);
                if ((listU == null || listU.Count == 0) && (listV == null || listV.Count == 0))
                    return ShellVolumeSignCurrent(sh);

                Vector3d orig = sh.Origin;
                var deltaInt = new ExactInterval(0.0, 0.0);
                int starCount = 0;
                if (listU != null) {
                    for (int k = 0; k < listU.Count; ++k) {
                        int ti = listU[k];
                        if (TriDead[ti]) continue;
                        Index3i ot = OrientedShellTri(sh, ti);
                        Vector3d oa = ot.a == movedU ? oldU : (ot.a == movedV ? oldV : Pos[ot.a]);
                        Vector3d ob = ot.b == movedU ? oldU : (ot.b == movedV ? oldV : Pos[ot.b]);
                        Vector3d oc = ot.c == movedU ? oldU : (ot.c == movedV ? oldV : Pos[ot.c]);
                        deltaInt = deltaInt + (tri_vol6_interval(Pos[ot.a], Pos[ot.b], Pos[ot.c], orig) - tri_vol6_interval(oa, ob, oc, orig));
                        starCount++;
                    }
                }
                if (listV != null) {
                    for (int k = 0; k < listV.Count; ++k) {
                        int ti = listV[k];
                        if (TriDead[ti]) continue;
                        Index3i ot = OrientedShellTri(sh, ti);
                        if (movedU >= 0 && (ot.a == movedU || ot.b == movedU || ot.c == movedU)) continue;
                        Vector3d oa = ot.a == movedV ? oldV : Pos[ot.a];
                        Vector3d ob = ot.b == movedV ? oldV : Pos[ot.b];
                        Vector3d oc = ot.c == movedV ? oldV : Pos[ot.c];
                        deltaInt = deltaInt + (tri_vol6_interval(Pos[ot.a], Pos[ot.b], Pos[ot.c], orig) - tri_vol6_interval(oa, ob, oc, orig));
                        starCount++;
                    }
                }
                TotalShellVolTriEvals += starCount;

                int fs = (sh.VolInterval + deltaInt).Sign();
                if (fs == 1 || fs == -1) return fs;

                // Interval undecided (near-zero / inverted shell): exact O(deg) BigInteger delta over the same star.
                // Temporarily restore Pos[movedU]/Pos[movedV] if EnsureExactVol6 has to initialize sh.ExactVol6 lazily.
                ExactDyadic baseExact;
                if (sh.HasExactVol6) {
                    baseExact = sh.ExactVol6;
                } else {
                    Vector3d candU = movedU >= 0 ? Pos[movedU] : default(Vector3d);
                    Vector3d candV = movedV >= 0 ? Pos[movedV] : default(Vector3d);
                    if (movedU >= 0) Pos[movedU] = oldU;
                    if (movedV >= 0) Pos[movedV] = oldV;
                    baseExact = EnsureExactVol6(sh);
                    if (movedU >= 0) Pos[movedU] = candU;
                    if (movedV >= 0) Pos[movedV] = candV;
                }

                ExactDyadic deltaEx = ExactDyadic.Zero;
                if (listU != null) {
                    for (int k = 0; k < listU.Count; ++k) {
                        int ti = listU[k];
                        if (TriDead[ti]) continue;
                        Index3i ot = OrientedShellTri(sh, ti);
                        Vector3d oa = ot.a == movedU ? oldU : (ot.a == movedV ? oldV : Pos[ot.a]);
                        Vector3d ob = ot.b == movedU ? oldU : (ot.b == movedV ? oldV : Pos[ot.b]);
                        Vector3d oc = ot.c == movedU ? oldU : (ot.c == movedV ? oldV : Pos[ot.c]);
                        deltaEx = deltaEx + (det3_exact_dyadic(Pos[ot.a], Pos[ot.b], Pos[ot.c], orig)
                            - det3_exact_dyadic(oa, ob, oc, orig));
                    }
                }
                if (listV != null) {
                    for (int k = 0; k < listV.Count; ++k) {
                        int ti = listV[k];
                        if (TriDead[ti]) continue;
                        Index3i ot = OrientedShellTri(sh, ti);
                        if (movedU >= 0 && (ot.a == movedU || ot.b == movedU || ot.c == movedU)) continue;
                        Vector3d oa = ot.a == movedV ? oldV : Pos[ot.a];
                        Vector3d ob = ot.b == movedV ? oldV : Pos[ot.b];
                        Vector3d oc = ot.c == movedV ? oldV : Pos[ot.c];
                        deltaEx = deltaEx + (det3_exact_dyadic(Pos[ot.a], Pos[ot.b], Pos[ot.c], orig)
                            - det3_exact_dyadic(oa, ob, oc, orig));
                    }
                }
                return (baseExact + deltaEx).Sign;
            }

            // O(deg) incremental commit for a 1V or 2V move. Pos still holds oldU/oldV on entry; updates Pos and shells.
            public void CommitMoveToShells(int movedU, Vector3d newU, int movedV, Vector3d newV, List<int> affectedShells)
            {
                Vector3d oldU = movedU >= 0 ? Pos[movedU] : default(Vector3d);
                Vector3d oldV = movedV >= 0 ? Pos[movedV] : default(Vector3d);
                if (movedU >= 0) Pos[movedU] = newU;
                if (movedV >= 0) Pos[movedV] = newV;

                for (int si = 0; si < affectedShells.Count; ++si) {
                    var sh = Shells[affectedShells[si]];
                    if (sh.LiveTriCount < 4) continue;
                    List<int> listU = null, listV = null;
                    if (movedU >= 0) sh.VertToTris.TryGetValue(movedU, out listU);
                    if (movedV >= 0) sh.VertToTris.TryGetValue(movedV, out listV);
                    Vector3d orig = sh.Origin;
                    var deltaInt = new ExactInterval(0.0, 0.0);
                    ExactDyadic deltaEx = ExactDyadic.Zero;
                    bool updateEx = sh.HasExactVol6;

                    if (listU != null) {
                        for (int k = 0; k < listU.Count; ++k) {
                            int ti = listU[k];
                            if (TriDead[ti]) continue;
                            Index3i ot = OrientedShellTri(sh, ti);
                            Vector3d oa = ot.a == movedU ? oldU : (ot.a == movedV ? oldV : Pos[ot.a]);
                            Vector3d ob = ot.b == movedU ? oldU : (ot.b == movedV ? oldV : Pos[ot.b]);
                            Vector3d oc = ot.c == movedU ? oldU : (ot.c == movedV ? oldV : Pos[ot.c]);
                            deltaInt = deltaInt + (tri_vol6_interval(Pos[ot.a], Pos[ot.b], Pos[ot.c], orig) - tri_vol6_interval(oa, ob, oc, orig));
                            if (updateEx)
                                deltaEx = deltaEx + (det3_exact_dyadic(Pos[ot.a], Pos[ot.b], Pos[ot.c], orig)
                                    - det3_exact_dyadic(oa, ob, oc, orig));
                        }
                    }
                    if (listV != null) {
                        for (int k = 0; k < listV.Count; ++k) {
                            int ti = listV[k];
                            if (TriDead[ti]) continue;
                            Index3i ot = OrientedShellTri(sh, ti);
                            if (movedU >= 0 && (ot.a == movedU || ot.b == movedU || ot.c == movedU)) continue;
                            Vector3d oa = ot.a == movedV ? oldV : Pos[ot.a];
                            Vector3d ob = ot.b == movedV ? oldV : Pos[ot.b];
                            Vector3d oc = ot.c == movedV ? oldV : Pos[ot.c];
                            deltaInt = deltaInt + (tri_vol6_interval(Pos[ot.a], Pos[ot.b], Pos[ot.c], orig) - tri_vol6_interval(oa, ob, oc, orig));
                            if (updateEx)
                                deltaEx = deltaEx + (det3_exact_dyadic(Pos[ot.a], Pos[ot.b], Pos[ot.c], orig)
                                    - det3_exact_dyadic(oa, ob, oc, orig));
                        }
                    }
                    sh.VolInterval = sh.VolInterval + deltaInt;
                    if (updateEx) sh.ExactVol6 = sh.ExactVol6 + deltaEx;
                }
            }

            // O(deg(dropV)) exact shell volume sign check for collapsing dropV -> keepV.
            public bool ShellCollapseKeepsVolume(CoupledShell sh, int dropV, int keepV)
            {
                List<int> listD;
                if (!sh.VertToTris.TryGetValue(dropV, out listD) || listD.Count == 0)
                    return sh.LiveTriCount >= 4 && ShellVolumeSignCurrent(sh) == sh.ExpectedSign;

                int removed = 0;
                Vector3d orig = sh.Origin;
                Vector3d keepP = Pos[keepV];
                var deltaInt = new ExactInterval(0.0, 0.0);
                int starCount = 0;
                for (int k = 0; k < listD.Count; ++k) {
                    int ti = listD[k];
                    if (TriDead[ti]) continue;
                    Index3i ot = OrientedShellTri(sh, ti);
                    int na = ot.a == dropV ? keepV : ot.a;
                    int nb = ot.b == dropV ? keepV : ot.b;
                    int nc = ot.c == dropV ? keepV : ot.c;
                    ExactInterval oldI = tri_vol6_interval(Pos[ot.a], Pos[ot.b], Pos[ot.c], orig);
                    if (na == nb || nb == nc || nc == na) {
                        removed++;
                        deltaInt = deltaInt - oldI;
                    } else {
                        Vector3d pa = ot.a == dropV ? keepP : Pos[ot.a];
                        Vector3d pb = ot.b == dropV ? keepP : Pos[ot.b];
                        Vector3d pc = ot.c == dropV ? keepP : Pos[ot.c];
                        deltaInt = deltaInt + (tri_vol6_interval(pa, pb, pc, orig) - oldI);
                    }
                    starCount++;
                }
                TotalShellVolTriEvals += starCount;
                if (sh.LiveTriCount - removed < 4) return false;

                int fs = (sh.VolInterval + deltaInt).Sign();
                if (fs == 1 || fs == -1) return fs == sh.ExpectedSign;

                ExactDyadic baseExact = EnsureExactVol6(sh);
                ExactDyadic deltaEx = ExactDyadic.Zero;
                for (int k = 0; k < listD.Count; ++k) {
                    int ti = listD[k];
                    if (TriDead[ti]) continue;
                    Index3i ot = OrientedShellTri(sh, ti);
                    int na = ot.a == dropV ? keepV : ot.a;
                    int nb = ot.b == dropV ? keepV : ot.b;
                    int nc = ot.c == dropV ? keepV : ot.c;
                    ExactDyadic oldE = det3_exact_dyadic(Pos[ot.a], Pos[ot.b], Pos[ot.c], orig);
                    if (na == nb || nb == nc || nc == na) {
                        deltaEx = deltaEx - oldE;
                    } else {
                        Vector3d pa = ot.a == dropV ? keepP : Pos[ot.a];
                        Vector3d pb = ot.b == dropV ? keepP : Pos[ot.b];
                        Vector3d pc = ot.c == dropV ? keepP : Pos[ot.c];
                        deltaEx = deltaEx + (det3_exact_dyadic(pa, pb, pc, orig) - oldE);
                    }
                }
                return (baseExact + deltaEx).Sign == sh.ExpectedSign;
            }

            // O(deg(dropV)) incremental update of shell volumes, live counts, and VertToTris BEFORE Tris/TriDead are mutated.
            public void UpdateShellsBeforeCollapse(int dropV, int keepV, List<int> affectedShells)
            {
                Vector3d keepP = Pos[keepV];
                for (int si = 0; si < affectedShells.Count; ++si) {
                    var sh = Shells[affectedShells[si]];
                    List<int> listD;
                    if (!sh.VertToTris.TryGetValue(dropV, out listD) || listD.Count == 0) continue;

                    Vector3d orig = sh.Origin;
                    var deltaInt = new ExactInterval(0.0, 0.0);
                    ExactDyadic deltaEx = ExactDyadic.Zero;
                    bool updateEx = sh.HasExactVol6;
                    int removed = 0;

                    for (int k = 0; k < listD.Count; ++k) {
                        int ti = listD[k];
                        if (TriDead[ti]) continue;
                        Index3i ot = OrientedShellTri(sh, ti);
                        int na = ot.a == dropV ? keepV : ot.a;
                        int nb = ot.b == dropV ? keepV : ot.b;
                        int nc = ot.c == dropV ? keepV : ot.c;
                        ExactInterval oldI = tri_vol6_interval(Pos[ot.a], Pos[ot.b], Pos[ot.c], orig);
                        if (na == nb || nb == nc || nc == na) {
                            removed++;
                            deltaInt = deltaInt - oldI;
                            if (updateEx)
                                deltaEx = deltaEx - det3_exact_dyadic(Pos[ot.a], Pos[ot.b], Pos[ot.c], orig);
                        } else {
                            Vector3d pa = ot.a == dropV ? keepP : Pos[ot.a];
                            Vector3d pb = ot.b == dropV ? keepP : Pos[ot.b];
                            Vector3d pc = ot.c == dropV ? keepP : Pos[ot.c];
                            deltaInt = deltaInt + (tri_vol6_interval(pa, pb, pc, orig) - oldI);
                            if (updateEx)
                                deltaEx = deltaEx + (det3_exact_dyadic(pa, pb, pc, orig)
                                    - det3_exact_dyadic(Pos[ot.a], Pos[ot.b], Pos[ot.c], orig));
                            AddShellVertTri(sh.VertToTris, keepV, ti);
                        }
                    }
                    sh.VolInterval = sh.VolInterval + deltaInt;
                    if (updateEx) sh.ExactVol6 = sh.ExactVol6 + deltaEx;
                    sh.LiveTriCount -= removed;
                    sh.VertToTris.Remove(dropV);
                    add_sorted_unique(VertShells[keepV], affectedShells[si]);
                }
            }

            // Independent exact VolumeSign evaluation from scratch for the final certification gate (never trusts incremental cache).
            public int ShellVolumeSignFresh(CoupledShell sh)
            {
                var liveTris = new List<Index3i>(sh.LiveTriCount > 0 ? sh.LiveTriCount : 0);
                for (int k = 0; k < sh.FlatTris.Count; ++k) {
                    int ti = sh.FlatTris[k];
                    if (TriDead != null && TriDead[ti]) continue;
                    liveTris.Add(OrientedShellTri(sh, ti));
                }
                if (liveTris.Count < 4) return 0;
                AxisAlignedBox3d ignored;
                return exact_volume_sign_of_tris(Pos, liveTris, out ignored);
            }

            public double VertD2(int v) { return Owner.vert_d2_bound(v, VComp, CompMaxAbs, CompDiag); }

            public double VertUlp(int v)
            {
                Vector3d oPos = OrigPos[v];
                double maxAbsCoord = MathUtil.MaxExact(Math.Abs(oPos.x), MathUtil.MaxExact(Math.Abs(oPos.y), Math.Abs(oPos.z)));
                double step = ulp_exact(maxAbsCoord);
                double cDiag = CompDiag[VComp[v]];
                if (cDiag > 0 && is_finite(cDiag)) {
                    double diagStep = ExactMeshBoolean.ldexp_exact(1.0, ExactMeshBoolean.ilogb_pos(cDiag) - 52);
                    if (diagStep > step) step = diagStep;
                }
                return step;
            }

            public bool WithinBounds(int v, Vector3d cand)
            {
                return Owner.within_orig_bounds(v, cand, OrigPos, VComp, CompMaxAbs, CompDiag, MergedVerts);
            }
        }
    }
}
