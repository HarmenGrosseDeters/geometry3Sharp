using System;
using System.Collections.Generic;
using System.Numerics;
using System.Runtime.CompilerServices;

namespace g3
{
    public sealed partial class ExactMeshPartition
    {
        /// <summary>
        /// Enables complex-aware coupled multi-sheet rounding escalation (default <c>true</c>).
        /// Escalation starts only when the baseline Policy R2 pass (plus optional thin-cell absorption) is not
        /// <see cref="RoundingClean"/>, and replaces the baseline output only when the escalated result passes all
        /// exact certification gates (global audit, rounded orientations, unrounded shell volume sign, exact
        /// cross-material nesting, swept-tetrahedron anti-tunneling, and vertex drift bounds). Setting this property
        /// to <c>false</c> disables escalation and restores the previous baseline-only behavior bit-for-bit.
        /// On escalation success, <see cref="SharedThreeWitnesses"/> is empty (and <c>partition_shared3_witnesses</c>
        /// is not recorded) while internal <c>MaxRoundingBound</c> retains the baseline Policy R2 bound (escalation
        /// enforces the same per-vertex drift bound). When escalation runs and fails to certify a clean complex, the
        /// baseline outputs, witnesses, status, and error are preserved unchanged while diagnostic
        /// <c>partition_coupled_*</c> counts and the <c>coupled_escalation</c> phase timer record the attempt.
        /// </summary>
        public bool EnableCoupledEscalation { get; set; } = true;

        internal bool ForceEscalationBuildFailureForTest { get; set; }

        RoundingSheetSnapshot lastEscSnap;

        sealed class RoundingSheetSnapshot
        {
            public List<Index2i> SheetKeys;
            public List<Index3i>[] SheetExactTris;
            public List<Index3i>[] SheetGlobalTris;
            public List<int>[] SheetSources;
            public List<bool>[] SheetFlipped;
            public Vector3d[] OrigPos;
            public int[] VertComp;
            public double[] CompMaxAbs;
            public double[] CompDiag;
            public double[] AreaDiag;
            public double[] SheetFloor;
        }

        // ==================== Exact Dyadic Det3 & Incremental Shell Volume (uses g3.ExactDyadic) ====================

        static void track_min_exp(double v, ref int minExp, ref bool any)
        {
            if (v == 0.0) return;
            ExactPoint3.Decompose(v, out BigInteger m, out int e);
            if (!m.IsZero) {
                if (!any || e < minExp) minExp = e;
                any = true;
            }
        }

        static BigInteger to_int_at_exp(double v, int minExp)
        {
            if (v == 0.0) return BigInteger.Zero;
            ExactPoint3.Decompose(v, out BigInteger m, out int e);
            if (m.IsZero) return BigInteger.Zero;
            return m << (e - minExp);
        }

        // Exact det(a - o, b - o, c - o) = (c - o) . ((a - o) x (b - o)) as g3.ExactDyadic, matching ExactPredicates.VolumeSign.
        internal static ExactDyadic det3_exact_dyadic(Vector3d a, Vector3d b, Vector3d c, Vector3d o)
        {
            if ((a.x == b.x && a.y == b.y && a.z == b.z) ||
                (b.x == c.x && b.y == c.y && b.z == c.z) ||
                (c.x == a.x && c.y == a.y && c.z == a.z))
                return ExactDyadic.Zero;

            int minExp = 0;
            bool any = false;
            track_min_exp(a.x, ref minExp, ref any); track_min_exp(a.y, ref minExp, ref any); track_min_exp(a.z, ref minExp, ref any);
            track_min_exp(b.x, ref minExp, ref any); track_min_exp(b.y, ref minExp, ref any); track_min_exp(b.z, ref minExp, ref any);
            track_min_exp(c.x, ref minExp, ref any); track_min_exp(c.y, ref minExp, ref any); track_min_exp(c.z, ref minExp, ref any);
            track_min_exp(o.x, ref minExp, ref any); track_min_exp(o.y, ref minExp, ref any); track_min_exp(o.z, ref minExp, ref any);
            if (!any) return ExactDyadic.Zero;

            BigInteger ox = to_int_at_exp(o.x, minExp), oy = to_int_at_exp(o.y, minExp), oz = to_int_at_exp(o.z, minExp);
            BigInteger ux = to_int_at_exp(a.x, minExp) - ox, uy = to_int_at_exp(a.y, minExp) - oy, uz = to_int_at_exp(a.z, minExp) - oz;
            BigInteger vx = to_int_at_exp(b.x, minExp) - ox, vy = to_int_at_exp(b.y, minExp) - oy, vz = to_int_at_exp(b.z, minExp) - oz;
            BigInteger wx = to_int_at_exp(c.x, minExp) - ox, wy = to_int_at_exp(c.y, minExp) - oy, wz = to_int_at_exp(c.z, minExp) - oz;

            BigInteger det = wx * (uy * vz - uz * vy) + wy * (uz * vx - ux * vz) + wz * (ux * vy - uy * vx);
            return det.IsZero ? ExactDyadic.Zero : new ExactDyadic(det, 3 * minExp);
        }

        [MethodImpl(JitHints.Optimize)]
        static ExactInterval tri_vol6_interval(Vector3d a, Vector3d b, Vector3d c, Vector3d o)
        {
            if ((a.x == b.x && a.y == b.y && a.z == b.z) ||
                (b.x == c.x && b.y == c.y && b.z == c.z) ||
                (c.x == a.x && c.y == a.y && c.z == a.z))
                return new ExactInterval(0.0, 0.0);
            ExactInterval ux = ExactInterval.Of(a.x) - ExactInterval.Of(o.x);
            ExactInterval uy = ExactInterval.Of(a.y) - ExactInterval.Of(o.y);
            ExactInterval uz = ExactInterval.Of(a.z) - ExactInterval.Of(o.z);
            ExactInterval vx = ExactInterval.Of(b.x) - ExactInterval.Of(o.x);
            ExactInterval vy = ExactInterval.Of(b.y) - ExactInterval.Of(o.y);
            ExactInterval vz = ExactInterval.Of(b.z) - ExactInterval.Of(o.z);
            ExactInterval wx = ExactInterval.Of(c.x) - ExactInterval.Of(o.x);
            ExactInterval wy = ExactInterval.Of(c.y) - ExactInterval.Of(o.y);
            ExactInterval wz = ExactInterval.Of(c.z) - ExactInterval.Of(o.z);
            return wx * (uy * vz - uz * vy) + wy * (uz * vx - ux * vz) + wz * (ux * vy - uy * vx);
        }

        // ==================== Lexicographic Defect Tuple & Shell Data Model ====================

        struct DefectTuple
        {
            public int InvShells;
            public int Shared3;
            public int Crossings;
            public int Degen;

            public bool IsZero { get { return InvShells == 0 && Shared3 == 0 && Crossings == 0 && Degen == 0; } }

            public bool IsStrictlyBetterThan(DefectTuple other)
            {
                if (InvShells != other.InvShells) return InvShells < other.InvShells;
                if (Shared3 != other.Shared3) return Shared3 < other.Shared3;
                if (Crossings != other.Crossings) return Crossings < other.Crossings;
                return Degen < other.Degen;
            }
        }

        internal sealed class CoupledShell
        {
            public int MaterialId;
            public int ExpectedSign;    // Ground truth from exact unrounded arrangement (+1 outer, -1 cavity)
            public List<int> FlatTris;  // Active complex triangle indices belonging to this shell
            public List<int> SortedVerts;
            public int LiveTriCount;
            public Vector3d Origin;     // Fixed translation origin for interval & exact incremental 6*V
            public Dictionary<int, List<int>> VertToTris; // O(deg) star lookup per vertex in this shell
            public ExactInterval VolInterval;
            public ExactDyadic ExactVol6;
            public bool HasExactVol6;
        }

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

        // ==================== Entry Point for Internal Coupled Rounding Escalation ====================

        [MethodImpl(JitHints.Optimize)]
        bool run_coupled_rounding_pipeline(
            ExactMeshArrangement arr,
            List<Index2i> sheetKeys,
            List<Index3i>[] sheetExactTris,
            List<Index3i>[] sheetGlobalTris,
            List<int>[] sheetSources,
            List<bool>[] sheetFlipped,
            Vector3d[] origPos,
            int[] vertComp,
            double[] compMaxAbs,
            double[] compDiag,
            double[] areaDiag,
            out Vector3d[] outPos,
            out Index3i[] outTris,
            out int[] outSheets,
            out TriangleProvenance[] outProv,
            out bool isClean,
            out List<SharedThreeHit> sharedThreeHits)
        {
            outPos = origPos;
            outTris = new Index3i[0];
            outSheets = new int[0];
            outProv = null;
            isClean = false;
            sharedThreeHits = new List<SharedThreeHit>();

            if (is_coupled_cancelled()) return cancelled();

            int numSheets = sheetKeys.Count;
            var allTris = new List<Index3i>();
            var allExactTris = new List<Index3i>();
            var allSheets = new List<int>();
            var allProv = TrackFaceProvenance ? new List<TriangleProvenance>() : null;
            for (int s = 0; s < numSheets; ++s) {
                var gTris = sheetGlobalTris[s];
                var eTris = sheetExactTris[s];
                for (int i = 0; i < gTris.Count; ++i) {
                    allTris.Add(gTris[i]);
                    allExactTris.Add(eTris[i]);
                    allSheets.Add(s);
                    if (TrackFaceProvenance)
                        allProv.Add(provenance_of(arr, sheetSources[s][i], sheetFlipped[s][i]));
                }
            }

            // (#2205: the arrangement point of each global vertex id, for the exact fans of the certification)
            var globalToExact = new int[origPos.Length];
            for (int i = 0; i < allTris.Count; ++i) {
                globalToExact[allTris[i].a] = allExactTris[i].a;
                globalToExact[allTris[i].b] = allExactTris[i].b;
                globalToExact[allTris[i].c] = allExactTris[i].c;
            }

            int[] shellBack, shellFront;
            List<CoupledShell> shells = build_unrounded_ground_truth_shells(
                arr, allExactTris, allTris, allSheets, sheetKeys, out shellBack, out shellFront);

            // Propagate enclosing outer-shell compDiag onto nested cavity shells of the same material for the
            // 1e-12 * diag^2 area floor (matching MeshRobustRepair.NotCleanReason) while keeping CompDiag immutable.
            double[] effCompDiag = (double[])areaDiag.Clone();
            propagate_enclosing_cavity_diags(shells, allTris, origPos, vertComp, compDiag, effCompDiag);

            var state = new CoupledComplexState {
                Owner = this,
                Pos = (Vector3d[])origPos.Clone(),
                OrigPos = (Vector3d[])origPos.Clone(),
                VComp = (int[])vertComp.Clone(),
                CompMaxAbs = (double[])compMaxAbs.Clone(),
                CompDiag = (double[])compDiag.Clone(),
                AreaDiag = effCompDiag,
                MergedVerts = new List<int>[origPos.Length],
                ExactFans = new ExactComplexFans(arr, globalToExact, allTris.ToArray(), allSheets.ToArray(), sheetKeys),
                Tris = allTris.ToArray(),
                Sheets = allSheets.ToArray(),
                Prov = allProv != null ? allProv.ToArray() : null,
                SheetKeys = sheetKeys,
                ShellBack = shellBack,
                ShellFront = shellFront,
                Shells = shells
            };
            state.ExactFans.Merged = state.MergedVerts;
            state.RebuildAdjacencyAndTree();

            List<int> degenTris;
            List<Index2i> crossingPairs;
            audit_global(state.Pos, state.Tris, state.Sheets, sheetKeys, state.VComp, state.AreaDiag,
                out degenTris, out crossingPairs, out sharedThreeHits);
            List<int> invShells = find_inverted_shells(state);

            // Phase A: Resolve genuinely exact defects first (inverted shells, crossings, exact collinearities).
            if (invShells.Count > 0 || crossingPairs.Count > 0 || has_any_exact_degen(state, degenTris)) {
                run_coupled_phase(state, includeAreaFloor: false, maxPasses: 4);
                if (is_coupled_cancelled()) return cancelled();
            }

            // Phase B: Complex-aware edge collapses on area-floor slivers (refuses shared=3, crossings, inversion, tunneling).
            drain_complex_aware_collapses(state);
            if (is_coupled_cancelled()) return cancelled();

            // Phase C: Full-audit residual resolution (1V/2V discrete coupled moves followed by collapse drain).
            // Across all 952 DevSet276 + BlindSet200 runs, 0/139 escalated solves required a second outer iteration.
            audit_global(state.Pos, state.Tris, state.Sheets, sheetKeys, state.VComp, state.AreaDiag,
                out degenTris, out crossingPairs, out sharedThreeHits);
            invShells = find_inverted_shells(state);
            if (degenTris.Count > 0 || crossingPairs.Count > 0 || sharedThreeHits.Count > 0 || invShells.Count > 0) {
                run_coupled_phase(state, includeAreaFloor: true, maxPasses: 3);
                if (is_coupled_cancelled()) return cancelled();
                drain_complex_aware_collapses(state);
                if (is_coupled_cancelled()) return cancelled();
            }
            if (is_coupled_cancelled()) return cancelled();

            inc_count("partition_coupled_joint_evals", state.TotalJointEvals);
            inc_count("partition_coupled_joint_probes", state.TotalJointProbes);
            inc_count("partition_coupled_collapses", state.TotalCollapses);
            inc_count("partition_coupled_collapse_attempts", state.TotalCollapseAttempts);
            inc_count("partition_coupled_1v_moves", state.TotalSingleMoves);
            inc_count("partition_coupled_2v_moves", state.TotalPairMoves);
            inc_count("partition_coupled_antitunnel_rejects", state.AntiTunnelRejects);
            inc_count("partition_coupled_shell_vol_tris", state.TotalShellVolTriEvals);

            outPos = state.Pos;
            outTris = state.Tris;
            outSheets = state.Sheets;
            outProv = state.Prov;
            isClean = certify_final_coupled_state(state, sheetKeys, out sharedThreeHits);
            return true;
        }

        // Final independent exact certification gate (global audit, Layer 2 rounded orientations, fresh unrounded
        // shell volume signs ignoring the incremental cache, cross-material nesting, and hard-cap vertex drift bounds).
        internal bool TestCertifyFinalCoupledState(
            CoupledComplexState state, List<Index2i> sheetKeys, out int sharedThreeCount)
        {
            bool ok = certify_final_coupled_state(state, sheetKeys, out List<SharedThreeHit> hits);
            sharedThreeCount = hits != null ? hits.Count : 0;
            return ok;
        }

        bool certify_final_coupled_state(
            CoupledComplexState state, List<Index2i> sheetKeys, out List<SharedThreeHit> sharedThreeHits)
        {
            List<int> degenTris;
            List<Index2i> crossingPairs;
            audit_global(state.Pos, state.Tris, state.Sheets, sheetKeys, state.VComp, state.AreaDiag,
                out degenTris, out crossingPairs, out sharedThreeHits);
            audit_rounded_orientations(state.Pos, state.Tris, state.Sheets, sheetKeys, state.ExactFans,
                out lastInvertedMaterials, out lastInvertedShellBoxes, out _, out _, out lastPinchBoxes);
            List<int> finalInvShells = find_inverted_shells_fresh(state);

            bool crossNestOk = true;
            if (degenTris.Count == 0 && crossingPairs.Count == 0 && sharedThreeHits.Count == 0
                && lastInvertedMaterials.Count == 0 && finalInvShells.Count == 0) {
                crossNestOk = audit_cross_material_nesting(state.Pos, state.Tris, state.Sheets, sheetKeys);
                if (!crossNestOk)
                    inc_count("partition_coupled_nesting_violations");
            }

            // Hard-cap displacement audit over all active vertices (Reference Rule over MergedVerts).
            bool boundsOk = true;
            var usedVerts = new bool[state.Pos.Length];
            for (int ti = 0; ti < state.Tris.Length; ++ti) {
                Index3i t = state.Tris[ti];
                usedVerts[t.a] = true; usedVerts[t.b] = true; usedVerts[t.c] = true;
            }
            for (int gv = 0; gv < state.Pos.Length; ++gv) {
                if (usedVerts[gv] && !state.WithinBounds(gv, state.Pos[gv])) { boundsOk = false; break; }
            }

            return degenTris.Count == 0 && crossingPairs.Count == 0 && sharedThreeHits.Count == 0
                && lastInvertedMaterials.Count == 0 && finalInvShells.Count == 0 && crossNestOk && boundsOk;
        }

        static List<int> collect_sorted_materials(List<Index2i> sheetKeys)
        {
            var matList = new List<int>();
            for (int s = 0; s < sheetKeys.Count; ++s) {
                if (sheetKeys[s].a > 0) add_sorted_unique(matList, sheetKeys[s].a);
                if (sheetKeys[s].b > 0) add_sorted_unique(matList, sheetKeys[s].b);
            }
            return matList;
        }

        static void propagate_enclosing_cavity_diags(
            List<CoupledShell> shells, List<Index3i> allTris, Vector3d[] origPos, int[] vertComp,
            double[] compDiag, double[] effCompDiag)
        {
            int nS = shells.Count;
            if (nS <= 1) return;
            var shBoxes = new AxisAlignedBox3d[nS];
            var shComp = new int[nS];
            for (int s = 0; s < nS; ++s) {
                var sh = shells[s];
                shBoxes[s] = AxisAlignedBox3d.Empty;
                shComp[s] = -1;
                for (int k = 0; k < sh.FlatTris.Count; ++k) {
                    Index3i t = allTris[sh.FlatTris[k]];
                    if (shComp[s] < 0) shComp[s] = vertComp[t.a];
                    shBoxes[s].Contain(origPos[t.a]);
                    shBoxes[s].Contain(origPos[t.b]);
                    shBoxes[s].Contain(origPos[t.c]);
                }
            }
            for (int c = 0; c < nS; ++c) {
                if (shells[c].ExpectedSign >= 0 || shComp[c] < 0) continue;
                int mat = shells[c].MaterialId, cc = shComp[c];
                for (int o = 0; o < nS; ++o) {
                    if (o == c || shells[o].ExpectedSign <= 0 || shells[o].MaterialId != mat || shComp[o] < 0) continue;
                    double outerDiag = compDiag[shComp[o]];
                    if (boxes_intersect(shBoxes[o], shBoxes[c]) && outerDiag > effCompDiag[cc])
                        effCompDiag[cc] = outerDiag;
                }
            }
        }

        bool is_coupled_cancelled() { return Cancellation.IsCancellationRequested; }

        // ==================== Ground-Truth Exact Unrounded Shell Builder ====================

        static List<CoupledShell> build_unrounded_ground_truth_shells(
            ExactMeshArrangement arr,
            List<Index3i> allExactTris,
            List<Index3i> allGlobalTris,
            List<int> allSheets,
            List<Index2i> sheetKeys,
            out int[] shellBack,
            out int[] shellFront)
        {
            int nT = allGlobalTris.Count;
            shellBack = new int[nT];
            shellFront = new int[nT];
            for (int i = 0; i < nT; ++i) { shellBack[i] = -1; shellFront[i] = -1; }

            var shells = new List<CoupledShell>();
            if (nT == 0 || sheetKeys.Count == 0) return shells;

            var matList = collect_sorted_materials(sheetKeys);
            int nm = matList.Count;
            var matToIdx = new Dictionary<int, int>(nm);
            var matFlatIds = new List<int>[nm];
            var matGlobalTris = new List<Index3i>[nm];
            var matExactTris = new List<Index3i>[nm];
            var matIsBack = new List<bool>[nm];
            for (int mi = 0; mi < nm; ++mi) {
                matToIdx[matList[mi]] = mi;
                matFlatIds[mi] = new List<int>();
                matGlobalTris[mi] = new List<Index3i>();
                matExactTris[mi] = new List<Index3i>();
                matIsBack[mi] = new List<bool>();
            }

            for (int ti = 0; ti < nT; ++ti) {
                Index2i sk = sheetKeys[allSheets[ti]];
                Index3i gt = allGlobalTris[ti], et = allExactTris[ti];
                if (sk.a > 0) {
                    int mi = matToIdx[sk.a];
                    matFlatIds[mi].Add(ti); matGlobalTris[mi].Add(gt); matExactTris[mi].Add(et); matIsBack[mi].Add(true);
                }
                if (sk.b > 0) {
                    int mi = matToIdx[sk.b];
                    matFlatIds[mi].Add(ti);
                    matGlobalTris[mi].Add(new Index3i(gt.a, gt.c, gt.b));
                    matExactTris[mi].Add(new Index3i(et.a, et.c, et.b));
                    matIsBack[mi].Add(false);
                }
            }

            for (int mi = 0; mi < nm; ++mi) {
                int m = matList[mi];
                var mGlobal = matGlobalTris[mi];
                var mExact = matExactTris[mi];
                var mFlat = matFlatIds[mi];
                var mBack = matIsBack[mi];
                int mn = mGlobal.Count;
                if (mn == 0) continue;

                var triParent = new int[mn];
                for (int i = 0; i < mn; ++i) triParent[i] = i;

                long[] edgeKeys; int[] edgeTri;
                ExactMeshEdgeGroups.GroupEdges(mn, (idx) => mGlobal[idx], out edgeKeys, out edgeTri);

                var groupList = new List<int>();
                for (int g0 = 0, g1; g0 < edgeKeys.Length; g0 = g1) {
                    long key = edgeKeys[g0];
                    g1 = g0 + 1;
                    while (g1 < edgeKeys.Length && edgeKeys[g1] == key) g1++;
                    int u = (int)(key >> 32), v = (int)(key & 0xFFFFFFFFL);
                    groupList.Clear();
                    for (int g = g0; g < g1; ++g)
                        if (groupList.Count == 0 || groupList[groupList.Count - 1] != edgeTri[g])
                            groupList.Add(edgeTri[g]);

                    if (groupList.Count == 2) {
                        int ta = groupList[0], tb = groupList[1];
                        if (tri_runs(mGlobal[ta], u, v) != tri_runs(mGlobal[tb], u, v))
                            uf_union(triParent, ta, tb);
                    } else if (groupList.Count > 2) {
                        int eu = exact_corner_for_global(mExact[groupList[0]], mGlobal[groupList[0]], u);
                        int ev = exact_corner_for_global(mExact[groupList[0]], mGlobal[groupList[0]], v);
                        var ro = ExactMeshBoolean.radial_order(arr, mExact, groupList, eu, ev, false);
                        int cLen = ro.Pieces.Length;
                        var used = new bool[cLen];
                        for (int k = 0; k < cLen; ++k) {
                            if (ro.Direction[k] <= 0 || used[k]) continue;
                            int prev = (k - 1 + cLen) % cLen;
                            if (ro.Direction[prev] < 0 && !used[prev]) {
                                uf_union(triParent, ro.Pieces[k], ro.Pieces[prev]);
                                used[k] = true; used[prev] = true;
                            }
                        }
                    }
                }

                var rootToLocal = new Dictionary<int, int>();
                var localExact = new List<List<Index3i>>();
                var localIdxs = new List<List<int>>();
                for (int i = 0; i < mn; ++i) {
                    int r = uf_find(triParent, i);
                    int sid;
                    if (!rootToLocal.TryGetValue(r, out sid)) {
                        sid = localExact.Count;
                        rootToLocal[r] = sid;
                        localExact.Add(new List<Index3i>());
                        localIdxs.Add(new List<int>());
                    }
                    localExact[sid].Add(mExact[i]);
                    localIdxs[sid].Add(i);
                }

                for (int s = 0; s < localExact.Count; ++s) {
                    int expSign = compute_unrounded_shell_volume_sign(arr, localExact[s]);
                    // Valid closed exact arrangement shells always have non-zero exact signed volume (+1 outer, -1 cavity);
                    // if a degenerate/open unrounded shell ever yields 0, require +1 so a 0-volume rounded shell never certifies clean.
                    if (expSign == 0) expSign = 1;
                    int gid = shells.Count;
                    var idxs = localIdxs[s];
                    var sh = new CoupledShell {
                        MaterialId = m,
                        ExpectedSign = expSign,
                        FlatTris = new List<int>(idxs.Count),
                        SortedVerts = new List<int>()
                    };
                    for (int k = 0; k < idxs.Count; ++k) {
                        int li = idxs[k];
                        int flatTi = mFlat[li];
                        sh.FlatTris.Add(flatTi);
                        if (mBack[li]) shellBack[flatTi] = gid; else shellFront[flatTi] = gid;
                    }
                    shells.Add(sh);
                }
            }
            return shells;
        }

        internal static int compute_unrounded_shell_volume_sign(ExactMeshArrangement arr, List<Index3i> exactTris, bool forceExact = false)
        {
            if (exactTris.Count == 0) return 0;

            int originId = exactTris[0].a;
            var usedPts = new List<int>();
            var seenPt = new HashSet<int>();
            for (int k = 0; k < exactTris.Count; ++k) {
                Index3i t = exactTris[k];
                if (arr.ComparePoints(t.a, originId) < 0) originId = t.a;
                if (arr.ComparePoints(t.b, originId) < 0) originId = t.b;
                if (arr.ComparePoints(t.c, originId) < 0) originId = t.c;
                if (seenPt.Add(t.a)) usedPts.Add(t.a);
                if (seenPt.Add(t.b)) usedPts.Add(t.b);
                if (seenPt.Add(t.c)) usedPts.Add(t.c);
            }
            var points = new Dictionary<int, ExactPoint3>(usedPts.Count);
            foreach (int pid in usedPts) points[pid] = arr.Exact(pid);
            return exact_shell_volume_sign(points, usedPts, originId, exactTris, forceExact);
        }

        // the sign of the volume in a closed shell, exact. points: the exact point of each of its vertices (usedPts), originId: the one to sum from
        static int exact_shell_volume_sign(Dictionary<int, ExactPoint3> points, List<int> usedPts, int originId, List<Index3i> exactTris, bool forceExact)
        {
            ExactPoint3 origin = points[originId];

            long normExp = long.MinValue;
            var diffs = new Dictionary<int, (BigInteger dx, BigInteger dy, BigInteger dz, BigInteger den)>(usedPts.Count);
            for (int k = 0; k < usedPts.Count; ++k) {
                int pid = usedPts[k];
                ExactPoint3 ep = points[pid];
                BigInteger dx = ep.X * origin.W - origin.X * ep.W;
                BigInteger dy = ep.Y * origin.W - origin.Y * ep.W;
                BigInteger dz = ep.Z * origin.W - origin.Z * ep.W;
                BigInteger den = ep.W * origin.W;
                if (den.Sign < 0) { dx = -dx; dy = -dy; dz = -dz; den = -den; }
                diffs[pid] = (dx, dy, dz, den);
                long mx = Math.Max(ExactPoint3.BitLength(BigInteger.Abs(dx)),
                          Math.Max(ExactPoint3.BitLength(BigInteger.Abs(dy)), ExactPoint3.BitLength(BigInteger.Abs(dz))));
                if (mx > 0) {
                    long e = mx - ExactPoint3.BitLength(den) + 1;
                    if (e > normExp) normExp = e;
                }
            }
            if (normExp == long.MinValue) return 0;

            if (!forceExact) {
                int shiftExp = clamp_exp(-normExp);
                var ptIv = new Dictionary<int, ExactInterval3>(usedPts.Count);
                for (int k = 0; k < usedPts.Count; ++k) {
                    int pid = usedPts[k];
                    var d = diffs[pid];
                    ptIv[pid] = new ExactInterval3(
                        enclose_rational(d.dx, d.den, shiftExp),
                        enclose_rational(d.dy, d.den, shiftExp),
                        enclose_rational(d.dz, d.den, shiftExp));
                }
                ExactInterval v6Iv = ExactInterval.Of(0);
                for (int k = 0; k < exactTris.Count; ++k) {
                    Index3i t = exactTris[k];
                    ExactInterval3 p0 = ptIv[t.a], p1 = ptIv[t.b], p2 = ptIv[t.c];
                    v6Iv = v6Iv + p0.Dot((p1 - p0).Cross(p2 - p0));
                }
                if (v6Iv.Lo > 0.0) return 1;
                if (v6Iv.Hi < 0.0) return -1;
            }

            // Fallback (#2153 item 3, Lever 2): balanced pairwise ExactRational.Sum.
            var terms = new List<ExactRational>(exactTris.Count);
            for (int k = 0; k < exactTris.Count; ++k) {
                Index3i t = exactTris[k];
                var d0 = diffs[t.a]; var d1 = diffs[t.b]; var d2 = diffs[t.c];
                BigInteger tNum =
                    d0.dx * (d1.dy * d2.dz - d1.dz * d2.dy)
                    - d0.dy * (d1.dx * d2.dz - d1.dz * d2.dx)
                    + d0.dz * (d1.dx * d2.dy - d1.dy * d2.dx);
                if (!tNum.IsZero)
                    terms.Add(ExactRational.Create(tNum, d0.den * d1.den * d2.den));
            }
            return ExactRational.Sum(terms).Sign;
        }

        // ==================== Unified Defect Evaluator & Two-Layer Anti-Tunneling ====================

        static bool has_any_exact_degen(CoupledComplexState state, List<int> degenTris)
        {
            for (int i = 0; i < degenTris.Count; ++i)
                if (is_tri_degen_mode(state, degenTris[i], includeAreaFloor: false)) return true;
            return false;
        }

        static List<int> find_inverted_shells(CoupledComplexState state)
        {
            var inv = new List<int>();
            for (int s = 0; s < state.Shells.Count; ++s) {
                var sh = state.Shells[s];
                if (sh.LiveTriCount > 0 && state.ShellVolumeSignCurrent(sh) != sh.ExpectedSign)
                    inv.Add(s);
            }
            return inv;
        }

        static List<int> find_inverted_shells_fresh(CoupledComplexState state)
        {
            var inv = new List<int>();
            for (int s = 0; s < state.Shells.Count; ++s) {
                var sh = state.Shells[s];
                if (sh.LiveTriCount > 0 && state.ShellVolumeSignFresh(sh) != sh.ExpectedSign)
                    inv.Add(s);
            }
            return inv;
        }

        static bool is_tri_degen_mode(CoupledComplexState state, int ti, bool includeAreaFloor)
        {
            Index3i t = state.Tris[ti];
            if (t.a == t.b || t.b == t.c || t.c == t.a) return true;
            Vector3d a = state.Pos[t.a], b = state.Pos[t.b], c = state.Pos[t.c];
            var tri = new Triangle3d(a, b, c);
            if (ExactTriangleIntersection.IsDegenerate(ref tri)) return true;
            return includeAreaFloor && is_area_degenerate_tri(a, b, c, state.AreaDiag[state.VComp[t.a]]);
        }

        struct NearTrisCache
        {
            public List<int> Ids;
            public List<Index3i> Idx;
            public List<Triangle3d> Tri;
            public List<AxisAlignedBox3d> Box;
            public List<bool> Exempt;
        }

        static NearTrisCache precompute_nearby_tris(CoupledComplexState state, List<int> nearby, HashSet<int> exemptTris)
        {
            int n = nearby.Count;
            var cache = new NearTrisCache {
                Ids = new List<int>(n), Idx = new List<Index3i>(n), Tri = new List<Triangle3d>(n),
                Box = new List<AxisAlignedBox3d>(n), Exempt = new List<bool>(n)
            };
            for (int q = 0; q < n; ++q) {
                int tj = nearby[q];
                if (state.TriDead != null && state.TriDead[tj]) continue;
                Index3i tB = state.Tris[tj];
                Vector3d ba = state.Pos[tB.a], bb = state.Pos[tB.b], bc = state.Pos[tB.c];
                var triB = new Triangle3d(ba, bb, bc);
                if (ExactTriangleIntersection.IsDegenerate(ref triB)) continue;
                var boxB = new AxisAlignedBox3d(ba); boxB.Contain(bb); boxB.Contain(bc);
                cache.Ids.Add(tj); cache.Idx.Add(tB); cache.Tri.Add(triB); cache.Box.Add(boxB);
                cache.Exempt.Add(exemptTris != null && exemptTris.Contains(tj));
            }
            return cache;
        }

        // Unified local defect evaluator: supports both full witness collection (hasTarget == false) and lossless
        // lexicographic early-abort against beatTarget (hasTarget == true) using precomputed nearby triangles.
        static DefectTuple evaluate_local_defects(
            CoupledComplexState state, bool includeAreaFloor,
            List<int> inc, List<int> shellsToCheck, NearTrisCache near,
            Triangle3d[] incTri, AxisAlignedBox3d[] incBox, bool[] incExactDeg,
            bool hasTarget, DefectTuple beatTarget, List<Index2i> crossWitnesses,
            int movedU = -1, Vector3d oldU = default(Vector3d), int movedV = -1, Vector3d oldV = default(Vector3d))
        {
            crossWitnesses?.Clear();
            var tup = new DefectTuple();
            int incCount = inc.Count;
            if (incCount == 0) return tup;

            // 1. Check InvShells first (highest lexicographic priority; O(1)/O(deg) incremental exact volume sign).
            for (int k = 0; k < shellsToCheck.Count; ++k) {
                var sh = state.Shells[shellsToCheck[k]];
                if (sh.LiveTriCount == 0) continue;
                int vSign = movedU >= 0
                    ? state.ShellVolumeSignAfterMove(sh, movedU, oldU, movedV, oldV)
                    : state.ShellVolumeSignCurrent(sh);
                if (vSign != sh.ExpectedSign) {
                    tup.InvShells++;
                    if (hasTarget && tup.InvShells > beatTarget.InvShells) return tup;
                }
            }
            bool sameInv = hasTarget && (tup.InvShells == beatTarget.InvShells);

            // 2. Incident degeneracies.
            for (int k = 0; k < incCount; ++k) {
                Index3i t = state.Tris[inc[k]];
                Vector3d pa = state.Pos[t.a], pb = state.Pos[t.b], pc = state.Pos[t.c];
                var tri = new Triangle3d(pa, pb, pc);
                bool exDeg = t.a == t.b || t.b == t.c || t.c == t.a || ExactTriangleIntersection.IsDegenerate(ref tri);
                incTri[k] = tri; incExactDeg[k] = exDeg;
                var b = new AxisAlignedBox3d(pa); b.Contain(pb); b.Contain(pc);
                incBox[k] = b;
                if (exDeg || (includeAreaFloor && is_area_degenerate_tri(pa, pb, pc, state.AreaDiag[state.VComp[t.a]]))) {
                    tup.Degen++;
                    if (sameInv && beatTarget.Shared3 == 0 && beatTarget.Crossings == 0 && tup.Degen >= beatTarget.Degen)
                        return tup;
                }
            }

            // 3. Incident vs incident.
            for (int k = 0; k < incCount; ++k) {
                int ti = inc[k];
                Index3i tA = state.Tris[ti];
                for (int k2 = k + 1; k2 < incCount; ++k2) {
                    int tj = inc[k2];
                    Index3i tB = state.Tris[tj];
                    if (shares_all_three(tA, tB)) {
                        tup.Shared3++;
                        if (sameInv && tup.Shared3 > beatTarget.Shared3) return tup;
                        continue;
                    }
                    if (incExactDeg[k] || incExactDeg[k2] || !boxes_intersect(incBox[k], incBox[k2])) continue;
                    if (TriangleTriangleFilter.IntersectsBeyondShared(tA, ref incTri[k], tB, ref incTri[k2])) {
                        tup.Crossings++;
                        crossWitnesses?.Add(new Index2i(ti, tj));
                        if (sameInv && tup.Shared3 == beatTarget.Shared3 &&
                            (tup.Crossings > beatTarget.Crossings || (tup.Crossings == beatTarget.Crossings && tup.Degen >= beatTarget.Degen)))
                            return tup;
                    }
                }
            }

            // 4. Incident vs cached non-degenerate nearby triangles (nearby excludes moved-vertex triangles, so shared=3 is impossible).
            int nearCount = near.Idx.Count;
            for (int k = 0; k < incCount; ++k) {
                if (incExactDeg[k]) continue;
                int ti = inc[k];
                Index3i tA = state.Tris[ti];
                AxisAlignedBox3d bA = incBox[k];
                for (int q = 0; q < nearCount; ++q) {
                    if (!boxes_intersect(bA, near.Box[q])) continue;
                    Index3i tB = near.Idx[q];
                    Triangle3d triB = near.Tri[q];
                    if (TriangleTriangleFilter.IntersectsBeyondShared(tA, ref incTri[k], tB, ref triB)) {
                        tup.Crossings++;
                        crossWitnesses?.Add(new Index2i(ti, near.Ids[q]));
                        if (sameInv && tup.Shared3 == beatTarget.Shared3 &&
                            (tup.Crossings > beatTarget.Crossings || (tup.Crossings == beatTarget.Crossings && tup.Degen >= beatTarget.Degen)))
                            return tup;
                    }
                }
            }
            return tup;
        }

        static List<int> collect_nearby_for_verts(CoupledComplexState state, List<int> inc, int u, int v)
        {
            var box = new AxisAlignedBox3d(state.Pos[u]);
            if (v >= 0) box.Contain(state.Pos[v]);
            for (int vi = 0; vi < 2; ++vi) {
                int vid = vi == 0 ? u : v;
                if (vid < 0) continue;
                double d2 = state.VertD2(vid);
                if (d2 > 0 && is_finite(d2)) {
                    AxisAlignedBox3d db = expand_box(new AxisAlignedBox3d(state.OrigPos[vid]), d2);
                    box.Contain(db.Min); box.Contain(db.Max);
                }
            }
            for (int k = 0; k < inc.Count; ++k) {
                Index3i t = state.Tris[inc[k]];
                box.Contain(state.Pos[t.a]); box.Contain(state.Pos[t.b]); box.Contain(state.Pos[t.c]);
            }
            var qBuf = new List<int>(64);
            state.QueryTree(box, qBuf);
            var nearby = new List<int>(qBuf.Count);
            for (int q = 0; q < qBuf.Count; ++q) {
                int tj = qBuf[q];
                Index3i tB = state.Tris[tj];
                if (tB.a == u || tB.b == u || tB.c == u) continue;
                if (v >= 0 && (tB.a == v || tB.b == v || tB.c == v)) continue;
                nearby.Add(tj);
            }
            return nearby;
        }

        // Layer 1 Anti-Tunneling: exact swept-tetrahedron check against all non-exempt nearby triangles.
        // See docs/internal/design/EXACT_PARTITION_COUPLED_ROUNDING.md Theorem 3 for why excluding {id0, id1, idA, idB}
        // from point_in_closed_tet when id1 = keepV loses zero tunneling cases (shares_all_three + IntersectsBeyondShared).
        static bool passes_swept_antitunnel_single(
            CoupledComplexState state, int v, int destVid, Vector3d oldP, Vector3d newP, NearTrisCache near)
        {
            if (oldP.x == newP.x && oldP.y == newP.y && oldP.z == newP.z) return true;
            var inc = state.VertTris[v];
            if (inc == null || inc.Count == 0 || near.Idx.Count == 0) return true;
            for (int k = 0; k < inc.Count; ++k) {
                Index3i tA = state.Tris[inc[k]];
                int a = (tA.a == v) ? tA.b : (tA.b == v ? tA.c : tA.a);
                int b = (tA.a == v) ? tA.c : (tA.b == v ? tA.a : tA.b);
                if (destVid >= 0 && (a == destVid || b == destVid)) continue;
                if (!swept_tet_clear(state, v, destVid, a, b, oldP, newP, state.Pos[a], state.Pos[b], near))
                    return false;
            }
            return true;
        }

        static bool passes_swept_antitunnel_pair(
            CoupledComplexState state, int u, int v, Vector3d oldU, Vector3d newU, Vector3d oldV, Vector3d newV,
            List<int> incPair, NearTrisCache near, HashSet<int> incExempt)
        {
            var vOnlyAtOld = new NearTrisCache {
                Ids = new List<int>(), Idx = new List<Index3i>(), Tri = new List<Triangle3d>(),
                Box = new List<AxisAlignedBox3d>(), Exempt = new List<bool>()
            };
            var uOnlyAtNew = new NearTrisCache {
                Ids = new List<int>(), Idx = new List<Index3i>(), Tri = new List<Triangle3d>(),
                Box = new List<AxisAlignedBox3d>(), Exempt = new List<bool>()
            };
            for (int k = 0; k < incPair.Count; ++k) {
                int ti = incPair[k];
                if (incExempt != null && incExempt.Contains(ti)) continue;
                Index3i t = state.Tris[ti];
                bool hasU = (t.a == u || t.b == u || t.c == u);
                bool hasV = (t.a == v || t.b == v || t.c == v);
                if (hasV && !hasU) {
                    Vector3d pa = t.a == v ? oldV : state.Pos[t.a];
                    Vector3d pb = t.b == v ? oldV : state.Pos[t.b];
                    Vector3d pc = t.c == v ? oldV : state.Pos[t.c];
                    var tri = new Triangle3d(pa, pb, pc);
                    if (!ExactTriangleIntersection.IsDegenerate(ref tri)) {
                        var box = new AxisAlignedBox3d(pa); box.Contain(pb); box.Contain(pc);
                        vOnlyAtOld.Ids.Add(ti); vOnlyAtOld.Idx.Add(t); vOnlyAtOld.Tri.Add(tri);
                        vOnlyAtOld.Box.Add(box); vOnlyAtOld.Exempt.Add(false);
                    }
                } else if (hasU && !hasV) {
                    Vector3d pa = t.a == u ? newU : state.Pos[t.a];
                    Vector3d pb = t.b == u ? newU : state.Pos[t.b];
                    Vector3d pc = t.c == u ? newU : state.Pos[t.c];
                    var tri = new Triangle3d(pa, pb, pc);
                    if (!ExactTriangleIntersection.IsDegenerate(ref tri)) {
                        var box = new AxisAlignedBox3d(pa); box.Contain(pb); box.Contain(pc);
                        // Map u -> -1 so Step 2 shared-triangle swept tets (idA = -1 at newU) match shared vertex IDs.
                        Index3i mapped = new Index3i(t.a == u ? -1 : t.a, t.b == u ? -1 : t.b, t.c == u ? -1 : t.c);
                        uOnlyAtNew.Ids.Add(ti); uOnlyAtNew.Idx.Add(mapped); uOnlyAtNew.Tri.Add(tri);
                        uOnlyAtNew.Box.Add(box); uOnlyAtNew.Exempt.Add(false);
                    }
                }
            }

            if (near.Idx.Count == 0 && vOnlyAtOld.Idx.Count == 0 && uOnlyAtNew.Idx.Count == 0) return true;
            for (int k = 0; k < incPair.Count; ++k) {
                Index3i tA = state.Tris[incPair[k]];
                bool hasU = (tA.a == u || tA.b == u || tA.c == u);
                bool hasV = (tA.a == v || tA.b == v || tA.c == v);
                if (hasU && !hasV) {
                    int a = (tA.a == u) ? tA.b : (tA.b == u ? tA.c : tA.a);
                    int b = (tA.a == u) ? tA.c : (tA.b == u ? tA.a : tA.b);
                    if (near.Idx.Count > 0 && !swept_tet_clear(state, u, -1, a, b, oldU, newU, state.Pos[a], state.Pos[b], near)) return false;
                    if (vOnlyAtOld.Idx.Count > 0 && !swept_tet_clear(state, u, -1, a, b, oldU, newU, state.Pos[a], state.Pos[b], vOnlyAtOld)) return false;
                } else if (hasV && !hasU) {
                    int a = (tA.a == v) ? tA.b : (tA.b == v ? tA.c : tA.a);
                    int b = (tA.a == v) ? tA.c : (tA.b == v ? tA.a : tA.b);
                    if (near.Idx.Count > 0 && !swept_tet_clear(state, v, -2, a, b, oldV, newV, state.Pos[a], state.Pos[b], near)) return false;
                    if (uOnlyAtNew.Idx.Count > 0 && !swept_tet_clear(state, v, -2, a, b, oldV, newV, state.Pos[a], state.Pos[b], uOnlyAtNew)) return false;
                } else if (hasU && hasV) {
                    int w = tA.a ^ tA.b ^ tA.c ^ u ^ v;
                    Vector3d pw = state.Pos[w];
                    if (near.Idx.Count > 0 && !swept_tet_clear(state, u, -1, v, w, oldU, newU, oldV, pw, near)) return false;
                    if (vOnlyAtOld.Idx.Count > 0 && !swept_tet_clear(state, u, -1, v, w, oldU, newU, oldV, pw, vOnlyAtOld)) return false;
                    if (near.Idx.Count > 0 && !swept_tet_clear(state, v, -2, -1, w, oldV, newV, newU, pw, near)) return false;
                    if (uOnlyAtNew.Idx.Count > 0 && !swept_tet_clear(state, v, -2, -1, w, oldV, newV, newU, pw, uOnlyAtNew)) return false;
                }
            }
            return true;
        }

        // Direct internal entry point for unit-testing swept-tetrahedron tunneling rejection.
        internal static bool TestSweptTetClear(
            int id0, int id1, int idA, int idB,
            Vector3d p0, Vector3d p1, Vector3d pa, Vector3d pb,
            Index3i tB, Triangle3d triB)
        {
            var boxB = new AxisAlignedBox3d(triB.V0); boxB.Contain(triB.V1); boxB.Contain(triB.V2);
            var near = new NearTrisCache {
                Ids = new List<int> { 0 }, Idx = new List<Index3i> { tB }, Tri = new List<Triangle3d> { triB },
                Box = new List<AxisAlignedBox3d> { boxB }, Exempt = new List<bool> { false }
            };
            return swept_tet_clear(null, id0, id1, idA, idB, p0, p1, pa, pb, near);
        }

        // Direct internal entry point for unit-testing Layer 2 shell-based cross-material nesting audit.
        internal static bool TestAuditCrossMaterialNesting(
            Vector3d[] pos, Index3i[] tris, int[] sheets, List<Index2i> sheetKeys)
        {
            return audit_cross_material_nesting(pos, tris, sheets, sheetKeys);
        }

        // Direct internal entry point for unit-testing complex-aware edge collapse gates (including ShellCollapseKeepsVolume).
        internal bool TestTryCollapse(
            Vector3d[] pos, Index3i[] tris, int[] sheets, List<Index2i> sheetKeys,
            int dtIdx, int shellMatId, int expectedSign, double compDiag)
        {
            int nV = pos.Length;
            int nT = tris.Length;
            var vComp = new int[nV];
            var shellBack = new int[nT];
            var shellFront = new int[nT];
            for (int ti = 0; ti < nT; ++ti) {
                Index2i sk = sheetKeys[sheets[ti]];
                shellBack[ti] = sk.a == shellMatId ? 0 : -1;
                shellFront[ti] = sk.b == shellMatId ? 0 : -1;
            }
            var sh = new CoupledShell {
                MaterialId = shellMatId,
                ExpectedSign = expectedSign,
                FlatTris = new List<int>(nT),
                SortedVerts = new List<int>(nV)
            };
            double maxAbs = 0.0;
            for (int v = 0; v < nV; ++v) {
                maxAbs = MathUtil.MaxExact(maxAbs, MathUtil.MaxExact(Math.Abs(pos[v].x), MathUtil.MaxExact(Math.Abs(pos[v].y), Math.Abs(pos[v].z))));
            }
            var state = new CoupledComplexState {
                Owner = this,
                Pos = (Vector3d[])pos.Clone(),
                OrigPos = (Vector3d[])pos.Clone(),
                VComp = vComp,
                CompMaxAbs = new[] { maxAbs },
                CompDiag = new[] { compDiag },
                AreaDiag = new[] { compDiag },
                MergedVerts = new List<int>[nV],
                Tris = (Index3i[])tris.Clone(),
                Sheets = (int[])sheets.Clone(),
                SheetKeys = sheetKeys,
                ShellBack = shellBack,
                ShellFront = shellFront,
                Shells = new List<CoupledShell> { sh }
            };
            state.RebuildAdjacencyAndTree();
            var queryBuf = new List<int>(32);
            var worklist = new Queue<int>();
            var inQueue = new bool[nT];
            return try_complex_aware_edge_collapse(state, dtIdx, queryBuf, worklist, inQueue);
        }

        static bool swept_tet_clear(
            CoupledComplexState state, int id0, int id1, int idA, int idB,
            Vector3d p0, Vector3d p1, Vector3d pa, Vector3d pb, NearTrisCache near)
        {
            if (p0.x == p1.x && p0.y == p1.y && p0.z == p1.z) return true;
            var tetBox = new AxisAlignedBox3d(p0);
            tetBox.Contain(p1); tetBox.Contain(pa); tetBox.Contain(pb);
            int tetOrient = ExactPredicates.Orient3d(p0, p1, pa, pb);

            var sideA = new Triangle3d(p0, p1, pa);
            var sideB = new Triangle3d(p0, p1, pb);
            bool sideADeg = ExactTriangleIntersection.IsDegenerate(ref sideA);
            bool sideBDeg = ExactTriangleIntersection.IsDegenerate(ref sideB);
            var idxSideA = new Index3i(id0, id1, idA);
            var idxSideB = new Index3i(id0, id1, idB);

            int nearCount = near.Idx.Count;
            for (int q = 0; q < nearCount; ++q) {
                if (near.Exempt != null && near.Exempt[q]) continue;
                if (!boxes_intersect(tetBox, near.Box[q])) continue;
                Index3i tB = near.Idx[q];
                Triangle3d triB = near.Tri[q];

                if ((!sideADeg && TriangleTriangleFilter.IntersectsBeyondShared(idxSideA, ref sideA, tB, ref triB))
                    || (!sideBDeg && TriangleTriangleFilter.IntersectsBeyondShared(idxSideB, ref sideB, tB, ref triB))) {
                    if (state != null) state.AntiTunnelRejects++;
                    return false;
                }
                if (tetOrient != 0) {
                    if ((tB.a != id0 && tB.a != id1 && tB.a != idA && tB.a != idB && point_in_closed_tet(triB.V0, p0, p1, pa, pb, tetOrient))
                        || (tB.b != id0 && tB.b != id1 && tB.b != idA && tB.b != idB && point_in_closed_tet(triB.V1, p0, p1, pa, pb, tetOrient))
                        || (tB.c != id0 && tB.c != id1 && tB.c != idA && tB.c != idB && point_in_closed_tet(triB.V2, p0, p1, pa, pb, tetOrient))) {
                        if (state != null) state.AntiTunnelRejects++;
                        return false;
                    }
                }
            }
            return true;
        }

        static bool point_in_closed_tet(Vector3d p, Vector3d a, Vector3d b, Vector3d c, Vector3d d, int tetOrient)
        {
            int s0 = ExactPredicates.Orient3d(a, b, c, p);
            if (s0 != 0 && s0 != tetOrient) return false;
            int s1 = ExactPredicates.Orient3d(b, a, d, p);
            if (s1 != 0 && s1 != tetOrient) return false;
            int s2 = ExactPredicates.Orient3d(c, b, d, p);
            if (s2 != 0 && s2 != tetOrient) return false;
            int s3 = ExactPredicates.Orient3d(a, c, d, p);
            return s3 == 0 || s3 == tetOrient;
        }

        static HashSet<int> build_exempt_tris(CoupledComplexState state, List<Index2i> initialCrossWit, List<int> trisToCheck)
        {
            var exempt = new HashSet<int>();
            if (initialCrossWit != null) {
                for (int i = 0; i < initialCrossWit.Count; ++i) {
                    exempt.Add(initialCrossWit[i].a);
                    exempt.Add(initialCrossWit[i].b);
                }
            }
            var shellStatus = new byte[state.Shells.Count];
            for (int q = 0; q < trisToCheck.Count; ++q) {
                int tj = trisToCheck[q];
                int sb = state.ShellBack[tj], sf = state.ShellFront[tj];
                if (sb >= 0 && shellStatus[sb] == 0) {
                    var sh = state.Shells[sb];
                    shellStatus[sb] = (sh.LiveTriCount > 0 && state.ShellVolumeSignCurrent(sh) != sh.ExpectedSign) ? (byte)2 : (byte)1;
                }
                if (sf >= 0 && shellStatus[sf] == 0) {
                    var sh = state.Shells[sf];
                    shellStatus[sf] = (sh.LiveTriCount > 0 && state.ShellVolumeSignCurrent(sh) != sh.ExpectedSign) ? (byte)2 : (byte)1;
                }
                if ((sb >= 0 && shellStatus[sb] == 2) || (sf >= 0 && shellStatus[sf] == 2))
                    exempt.Add(tj);
            }
            return exempt;
        }

        static void track_min_exp_vec(Vector3d p, ref int minExp, ref bool any)
        {
            track_min_exp_coord(p.x, ref minExp, ref any);
            track_min_exp_coord(p.y, ref minExp, ref any);
            track_min_exp_coord(p.z, ref minExp, ref any);
        }

        static void track_min_exp_coord(double v, ref int minExp, ref bool any)
        {
            if (v == 0.0) return;
            ExactPoint3.Decompose(v, out BigInteger m, out int e);
            if (!m.IsZero) {
                if (!any || e < minExp) minExp = e;
                any = true;
            }
        }

        static BigInteger coord_to_int(double v, int minExp)
        {
            if (v == 0.0) return BigInteger.Zero;
            ExactPoint3.Decompose(v, out BigInteger m, out int e);
            return m.IsZero ? BigInteger.Zero : (m << (e - minExp));
        }

        // Exact SoS sign of Orient2d((py, pz), (qy, qz), (eps, eps^2)) for infinitesimal 0 < eps^2 << eps << 1.
        static int sos_yz_edge_sign(BigInteger py, BigInteger pz, BigInteger qy, BigInteger qz)
        {
            int s = (py * qz - pz * qy).Sign;
            if (s != 0) return s;
            s = (pz - qz).Sign;
            if (s != 0) return s;
            return (qy - py).Sign;
        }

        // S2: Exact rational barycentre c = (pos[t.a] + pos[t.b] + pos[t.c]) / 3 +X perturbed ray-parity test
        // against shell triangles using exact BigInteger arithmetic (zero double rounding of the sample point).
        static bool try_exact_barycentre_ray_parity(Vector3d[] pos, Index3i sampleTri, List<Index3i> shell, out int hits)
        {
            hits = 0;
            Vector3d pa = pos[sampleTri.a], pb = pos[sampleTri.b], pc = pos[sampleTri.c];
            double sMinX = MathUtil.MinExact(pa.x, MathUtil.MinExact(pb.x, pc.x));
            double sMinY = MathUtil.MinExact(pa.y, MathUtil.MinExact(pb.y, pc.y));
            double sMaxY = MathUtil.MaxExact(pa.y, MathUtil.MaxExact(pb.y, pc.y));
            double sMinZ = MathUtil.MinExact(pa.z, MathUtil.MinExact(pb.z, pc.z));
            double sMaxZ = MathUtil.MaxExact(pa.z, MathUtil.MaxExact(pb.z, pc.z));

            for (int i = 0; i < shell.Count; ++i) {
                Index3i qt = shell[i];
                Vector3d qa = pos[qt.a], qb = pos[qt.b], qc = pos[qt.c];
                if (MathUtil.MaxExact(qa.x, MathUtil.MaxExact(qb.x, qc.x)) < sMinX) continue;
                if (MathUtil.MaxExact(qa.y, MathUtil.MaxExact(qb.y, qc.y)) < sMinY ||
                    MathUtil.MinExact(qa.y, MathUtil.MinExact(qb.y, qc.y)) > sMaxY) continue;
                if (MathUtil.MaxExact(qa.z, MathUtil.MaxExact(qb.z, qc.z)) < sMinZ ||
                    MathUtil.MinExact(qa.z, MathUtil.MinExact(qb.z, qc.z)) > sMaxZ) continue;

                int minExp = 0;
                bool any = false;
                track_min_exp_vec(pa, ref minExp, ref any);
                track_min_exp_vec(pb, ref minExp, ref any);
                track_min_exp_vec(pc, ref minExp, ref any);
                track_min_exp_vec(qa, ref minExp, ref any);
                track_min_exp_vec(qb, ref minExp, ref any);
                track_min_exp_vec(qc, ref minExp, ref any);
                if (!any) return false;

                BigInteger sx = coord_to_int(pa.x, minExp) + coord_to_int(pb.x, minExp) + coord_to_int(pc.x, minExp);
                BigInteger sy = coord_to_int(pa.y, minExp) + coord_to_int(pb.y, minExp) + coord_to_int(pc.y, minExp);
                BigInteger sz = coord_to_int(pa.z, minExp) + coord_to_int(pb.z, minExp) + coord_to_int(pc.z, minExp);

                BigInteger ax = 3 * coord_to_int(qa.x, minExp) - sx;
                BigInteger ay = 3 * coord_to_int(qa.y, minExp) - sy;
                BigInteger az = 3 * coord_to_int(qa.z, minExp) - sz;
                BigInteger bx = 3 * coord_to_int(qb.x, minExp) - sx;
                BigInteger by = 3 * coord_to_int(qb.y, minExp) - sy;
                BigInteger bz = 3 * coord_to_int(qb.z, minExp) - sz;
                BigInteger cx = 3 * coord_to_int(qc.x, minExp) - sx;
                BigInteger cy = 3 * coord_to_int(qc.y, minExp) - sy;
                BigInteger cz = 3 * coord_to_int(qc.z, minExp) - sz;

                BigInteger ux = bx - ax, uy = by - ay, uz = bz - az;
                BigInteger vx = cx - ax, vy = cy - ay, vz = cz - az;
                BigInteger nx = uy * vz - uz * vy;
                BigInteger ny = uz * vx - ux * vz;
                BigInteger nz = ux * vy - uy * vx;
                if (nx.IsZero && ny.IsZero && nz.IsZero) continue;

                BigInteger planeVal = nx * ax + ny * ay + nz * az;
                if (nx.IsZero) {
                    if (planeVal.IsZero) {
                        // Exact barycentre lies on supporting plane of an X-parallel triangle: check closed 2D containment.
                        BigInteger e0, e1, e2;
                        int domSign;
                        if (BigInteger.Abs(ny) >= BigInteger.Abs(nz)) {
                            domSign = ny.Sign;
                            e0 = az * bx - ax * bz; e1 = bz * cx - bx * cz; e2 = cz * ax - cx * az;
                        } else {
                            domSign = nz.Sign;
                            e0 = ax * by - ay * bx; e1 = bx * cy - by * cx; e2 = cx * ay - cy * ax;
                        }
                        if (e0.Sign * domSign >= 0 && e1.Sign * domSign >= 0 && e2.Sign * domSign >= 0)
                            return false; // AtOrigin
                    }
                    continue;
                }

                int nxSign = nx.Sign;
                if (planeVal.IsZero) {
                    BigInteger e0 = ay * bz - az * by;
                    BigInteger e1 = by * cz - bz * cy;
                    BigInteger e2 = cy * az - cz * ay;
                    if (e0.Sign * nxSign >= 0 && e1.Sign * nxSign >= 0 && e2.Sign * nxSign >= 0)
                        return false; // AtOrigin
                }

                if (sos_yz_edge_sign(ay, az, by, bz) == nxSign &&
                    sos_yz_edge_sign(by, bz, cy, cz) == nxSign &&
                    sos_yz_edge_sign(cy, cz, ay, az) == nxSign) {
                    if (planeVal.Sign * nxSign > 0)
                        hits++;
                }
            }
            return true;
        }

        // Layer 2 Final Cross-Material Non-Overlap Audit: partitions each material m1 into closed 2-manifold shells
        // (matching audit_rounded_orientations so pinch-connected shells are never merged) and verifies that for every
        // distinct material m2 != m1, no shell of m1 lies strictly inside m2 (exact ray parity on off-boundary vertices,
        // with exact rational triangle barycentre fallback and conservative refusal if uncertifiable).
        static bool audit_cross_material_nesting(Vector3d[] pos, Index3i[] tris, int[] sheets, List<Index2i> sheetKeys)
        {
            if (tris.Length == 0 || sheetKeys.Count == 0) return true;
            var matList = collect_sorted_materials(sheetKeys);
            int nm = matList.Count;
            if (nm <= 1) return true;

            var matToIdx = new Dictionary<int, int>(nm);
            var matTris = new List<Index3i>[nm];
            var matOtherMat = new List<int>[nm];
            var matVerts = new HashSet<int>[nm];
            var matBoxes = new AxisAlignedBox3d[nm];
            for (int mi = 0; mi < nm; ++mi) {
                matToIdx[matList[mi]] = mi;
                matTris[mi] = new List<Index3i>();
                matOtherMat[mi] = new List<int>();
                matVerts[mi] = new HashSet<int>();
                matBoxes[mi] = AxisAlignedBox3d.Empty;
            }
            for (int ti = 0; ti < tris.Length; ++ti) {
                Index2i sk = sheetKeys[sheets[ti]];
                Index3i t = tris[ti];
                if (sk.a > 0) {
                    int mi = matToIdx[sk.a];
                    matTris[mi].Add(t); matOtherMat[mi].Add(sk.b);
                    matVerts[mi].Add(t.a); matVerts[mi].Add(t.b); matVerts[mi].Add(t.c);
                    matBoxes[mi].Contain(pos[t.a]); matBoxes[mi].Contain(pos[t.b]); matBoxes[mi].Contain(pos[t.c]);
                }
                if (sk.b > 0) {
                    int mi = matToIdx[sk.b];
                    matTris[mi].Add(new Index3i(t.a, t.c, t.b)); matOtherMat[mi].Add(sk.a);
                    matVerts[mi].Add(t.a); matVerts[mi].Add(t.b); matVerts[mi].Add(t.c);
                    matBoxes[mi].Contain(pos[t.a]); matBoxes[mi].Contain(pos[t.b]); matBoxes[mi].Contain(pos[t.c]);
                }
            }

            var groupList = new List<int>();
            for (int m1i = 0; m1i < nm; ++m1i) {
                var m1Tris = matTris[m1i];
                var m1Other = matOtherMat[m1i];
                int nT1 = m1Tris.Count;
                if (nT1 == 0) continue;

                // Split m1 into closed 2-manifold shells via half-edge & exact radial pairing (never merging pinch vertices).
                var triParent = new int[nT1];
                for (int i = 0; i < nT1; ++i) triParent[i] = i;
                long[] edgeKeys; int[] edgeTri;
                ExactMeshEdgeGroups.GroupEdges(nT1, (t) => m1Tris[t], out edgeKeys, out edgeTri);
                for (int g0 = 0, g1; g0 < edgeKeys.Length; g0 = g1) {
                    long key = edgeKeys[g0];
                    g1 = g0 + 1;
                    while (g1 < edgeKeys.Length && edgeKeys[g1] == key) g1++;
                    int u = (int)(key >> 32), v = (int)(key & 0xFFFFFFFFL);
                    groupList.Clear();
                    for (int g = g0; g < g1; ++g)
                        if (groupList.Count == 0 || groupList[groupList.Count - 1] != edgeTri[g])
                            groupList.Add(edgeTri[g]);
                    if (groupList.Count == 2) {
                        int ta = groupList[0], tb = groupList[1];
                        if (tri_runs(m1Tris[ta], u, v) != tri_runs(m1Tris[tb], u, v))
                            uf_union(triParent, ta, tb);
                    } else if (groupList.Count > 2) {
                        pair_nonmanifold_shell_edge(pos, m1Tris, groupList, u, v, triParent);
                    }
                }

                var rootToShell = new Dictionary<int, List<int>>();
                var shellRoots = new List<int>();
                for (int i = 0; i < nT1; ++i) {
                    int r = uf_find(triParent, i);
                    List<int> lst;
                    if (!rootToShell.TryGetValue(r, out lst)) {
                        lst = new List<int>();
                        rootToShell[r] = lst;
                        shellRoots.Add(r);
                    }
                    lst.Add(i);
                }

                for (int si = 0; si < shellRoots.Count; ++si) {
                    var sTris = rootToShell[shellRoots[si]];
                    var sBox = AxisAlignedBox3d.Empty;
                    for (int k = 0; k < sTris.Count; ++k) {
                        Index3i t = m1Tris[sTris[k]];
                        sBox.Contain(pos[t.a]); sBox.Contain(pos[t.b]); sBox.Contain(pos[t.c]);
                    }
                    for (int m2i = 0; m2i < nm; ++m2i) {
                        if (m2i == m1i || !boxes_intersect(sBox, matBoxes[m2i])) continue;
                        int m2Id = matList[m2i];
                        bool tested = false;
                        bool hasOffBoundaryGeometry = false;
                        var seen = new HashSet<int>();
                        for (int k = 0; k < sTris.Count && !tested; ++k) {
                            Index3i t = m1Tris[sTris[k]];
                            for (int corner = 0; corner < 3; ++corner) {
                                int gv = corner == 0 ? t.a : (corner == 1 ? t.b : t.c);
                                if (!seen.Add(gv) || matVerts[m2i].Contains(gv)) continue;
                                hasOffBoundaryGeometry = true;
                                Vector3d p = pos[gv];
                                if (!box_contains(matBoxes[m2i], p)) { tested = true; break; }
                                int hits;
                                if (try_exact_ray_parity(pos, p, matTris[m2i], out hits)) {
                                    if ((hits & 1) == 1) return false;
                                    tested = true;
                                    break;
                                }
                            }
                        }
                        // Fallback when every vertex of the shell lies on ∂m2: test exact rational barycentres
                        // (pos[a] + pos[b] + pos[c]) / 3 of triangles not on sheet (m1, m2).
                        if (!tested) {
                            for (int k = 0; k < sTris.Count && !tested; ++k) {
                                int idx = sTris[k];
                                if (m1Other[idx] == m2Id) continue;
                                hasOffBoundaryGeometry = true;
                                Index3i t = m1Tris[idx];
                                int hits;
                                if (try_exact_barycentre_ray_parity(pos, t, matTris[m2i], out hits)) {
                                    if ((hits & 1) == 1) return false;
                                    tested = true;
                                    break;
                                }
                            }
                        }
                        if (hasOffBoundaryGeometry && !tested)
                            return false;
                    }
                }
            }
            return true;
        }

        // ==================== Phase Driver (1V + Coupled 2V Discrete Joint Stage) ====================

        bool run_coupled_phase(CoupledComplexState state, bool includeAreaFloor, int maxPasses)
        {
            bool anyChangedOverall = false;
            var blockerVerts = new List<int>();
            var blockerPairs = new List<Index2i>();
            int coupledRoundsUsed = 0;

            for (int pass = 0; pass < maxPasses; ++pass) {
                if (is_coupled_cancelled()) return anyChangedOverall;

                List<int> degenTris; List<Index2i> crossingPairs; List<SharedThreeHit> s3Hits;
                audit_global(state.Pos, state.Tris, state.Sheets, state.SheetKeys, state.VComp, state.AreaDiag,
                    out degenTris, out crossingPairs, out s3Hits);
                List<int> invShells = find_inverted_shells(state);

                var activeDegens = new List<int>();
                for (int i = 0; i < degenTris.Count; ++i)
                    if (is_tri_degen_mode(state, degenTris[i], includeAreaFloor))
                        activeDegens.Add(degenTris[i]);

                if (invShells.Count == 0 && crossingPairs.Count == 0 && activeDegens.Count == 0)
                    break;

                var activeVerts = new List<int>();
                var defectVertSet = new HashSet<int>();
                void AddDefectVert(int vid) { if (defectVertSet.Add(vid)) activeVerts.Add(vid); }

                for (int i = 0; i < invShells.Count; ++i) {
                    var sv = state.Shells[invShells[i]].SortedVerts;
                    for (int k = 0; k < sv.Count; ++k) AddDefectVert(sv[k]);
                }
                for (int i = 0; i < activeDegens.Count; ++i) {
                    Index3i t = state.Tris[activeDegens[i]];
                    AddDefectVert(t.a); AddDefectVert(t.b); AddDefectVert(t.c);
                }
                for (int i = 0; i < crossingPairs.Count; ++i) {
                    Index3i ta = state.Tris[crossingPairs[i].a], tb = state.Tris[crossingPairs[i].b];
                    AddDefectVert(ta.a); AddDefectVert(ta.b); AddDefectVert(ta.c);
                    AddDefectVert(tb.a); AddDefectVert(tb.b); AddDefectVert(tb.c);
                }
                if (pass > 0)
                    for (int i = 0; i < blockerVerts.Count; ++i) AddDefectVert(blockerVerts[i]);

                // Strict total order on distinct vertex IDs by (VertShells[v].Count, v).
                activeVerts.Sort((a, b) => {
                    int c = state.VertShells[a].Count.CompareTo(state.VertShells[b].Count);
                    return c != 0 ? c : a.CompareTo(b);
                });

                blockerPairs.Clear();
                bool anyMovedThisPass = false;
                for (int vi = 0; vi < activeVerts.Count; ++vi) {
                    if (is_coupled_cancelled()) return anyChangedOverall;
                    if (state.TotalSingleEvals >= CoupledComplexState.MaxTotalSingleEvals) break;
                    if (try_move_single_vertex_discrete(state, activeVerts[vi], includeAreaFloor, blockerVerts, blockerPairs)) {
                        anyMovedThisPass = true;
                        anyChangedOverall = true;
                        state.TotalSingleMoves++;
                    }
                }

                // Coupled 2-vertex 26x26 discrete joint_stage (multi-material analogue of #1465).
                if ((!anyMovedThisPass || pass >= 1) && coupledRoundsUsed < 3
                    && state.TotalJointEvals < CoupledComplexState.MaxTotalJointEvals
                    && state.TotalJointProbes < CoupledComplexState.MaxTotalJointProbes) {
                    audit_global(state.Pos, state.Tris, state.Sheets, state.SheetKeys, state.VComp, state.AreaDiag,
                        out degenTris, out crossingPairs, out s3Hits);
                    invShells = find_inverted_shells(state);
                    activeDegens.Clear();
                    for (int i = 0; i < degenTris.Count; ++i)
                        if (is_tri_degen_mode(state, degenTris[i], includeAreaFloor))
                            activeDegens.Add(degenTris[i]);

                    if (invShells.Count > 0 || crossingPairs.Count > 0 || activeDegens.Count > 0) {
                        coupledRoundsUsed++;
                        var candPairs = collect_coupled_pairs(state, invShells, crossingPairs, activeDegens, blockerPairs);
                        for (int pi = 0; pi < candPairs.Count; ++pi) {
                            if (is_coupled_cancelled()) return anyChangedOverall;
                            if (state.TotalJointEvals >= CoupledComplexState.MaxTotalJointEvals
                                || state.TotalJointProbes >= CoupledComplexState.MaxTotalJointProbes) break;
                            if (try_move_pair_discrete(state, candPairs[pi].a, candPairs[pi].b, includeAreaFloor)) {
                                anyMovedThisPass = true;
                                anyChangedOverall = true;
                                state.TotalPairMoves++;
                            }
                        }
                    }
                }
                if (!anyMovedThisPass) break;
            }
            return anyChangedOverall;
        }

        static List<Index2i> collect_coupled_pairs(
            CoupledComplexState state,
            List<int> invShells, List<Index2i> crossingPairs, List<int> activeDegens, List<Index2i> blockerPairs)
        {
            var seen = new HashSet<long>(EdgeKeyComparer.Instance);
            var pairs = new List<Index2i>(24);
            void AddPair(int a, int b)
            {
                if (a == b || pairs.Count >= 24) return;
                int lo = a < b ? a : b, hi = a < b ? b : a;
                if (seen.Add(((long)lo << 32) | (uint)hi)) pairs.Add(new Index2i(lo, hi));
            }

            for (int i = 0; i < blockerPairs.Count; ++i) AddPair(blockerPairs[i].a, blockerPairs[i].b);
            for (int i = 0; i < activeDegens.Count; ++i) {
                Index3i t = state.Tris[activeDegens[i]];
                AddPair(t.a, t.b); AddPair(t.b, t.c); AddPair(t.c, t.a);
            }
            for (int i = 0; i < invShells.Count; ++i) {
                var verts = state.Shells[invShells[i]].SortedVerts;
                int lim = verts.Count < 12 ? verts.Count : 12;
                for (int a = 0; a < lim; ++a)
                    for (int b = a + 1; b < lim; ++b)
                        AddPair(verts[a], verts[b]);
            }
            for (int i = 0; i < crossingPairs.Count; ++i) {
                Index3i ta = state.Tris[crossingPairs[i].a], tb = state.Tris[crossingPairs[i].b];
                int[] va = { ta.a, ta.b, ta.c }, vb = { tb.a, tb.b, tb.c };
                for (int a = 0; a < 3; ++a)
                    for (int b = 0; b < 3; ++b)
                        AddPair(va[a], vb[b]);
            }
            return pairs;
        }

        // ==================== Complex-Aware Edge Collapses (O(deg) FIFO Drain) ====================

        internal bool drain_complex_aware_collapses(CoupledComplexState state)
        {
            int nT = state.Tris.Length;
            if (nT == 0 || is_coupled_cancelled()) return false;

            var worklist = new Queue<int>();
            var inQueue = new bool[nT];
            for (int ti = 0; ti < nT; ++ti) {
                if ((ti & 63) == 0 && is_coupled_cancelled()) return false;
                if (is_tri_degen_mode(state, ti, includeAreaFloor: true)) {
                    worklist.Enqueue(ti);
                    inQueue[ti] = true;
                }
            }
            if (worklist.Count == 0) return false;

            bool anyCollapsed = false;
            var queryBuf = new List<int>(64);
            int edits = 0;
            while (worklist.Count > 0 && edits < 512
                && state.TotalCollapseAttempts < CoupledComplexState.MaxTotalCollapseAttempts) {
                if (is_coupled_cancelled()) return anyCollapsed;
                int dtIdx = worklist.Dequeue();
                inQueue[dtIdx] = false;
                if (state.TriDead[dtIdx] || !is_tri_degen_mode(state, dtIdx, includeAreaFloor: true)) continue;
                if (try_complex_aware_edge_collapse(state, dtIdx, queryBuf, worklist, inQueue)) {
                    anyCollapsed = true;
                    edits++;
                }
            }

            if (anyCollapsed && !is_coupled_cancelled()) {
                state.CompactDeadTriangles();
                state.RebuildAdjacencyAndTree();
            }
            return anyCollapsed;
        }

        internal static bool try_complex_aware_edge_collapse(
            CoupledComplexState state, int dtIdx, List<int> queryBuf, Queue<int> worklist, bool[] inQueue)
        {
            Index3i dt = state.Tris[dtIdx];
            double cDiag = state.AreaDiag[state.VComp[dt.a]];
            if (!(cDiag > 0) || !is_finite(cDiag)) return false;

            int[] eu = { dt.a, dt.b, dt.c }, ev = { dt.b, dt.c, dt.a };
            double[] elen = {
                dist_safe(state.Pos[eu[0]], state.Pos[ev[0]]),
                dist_safe(state.Pos[eu[1]], state.Pos[ev[1]]),
                dist_safe(state.Pos[eu[2]], state.Pos[ev[2]])
            };
            int[] eOrd = { 0, 1, 2 };
            if (elen[eOrd[0]] > elen[eOrd[1]]) { int tmp = eOrd[0]; eOrd[0] = eOrd[1]; eOrd[1] = tmp; }
            if (elen[eOrd[1]] > elen[eOrd[2]]) { int tmp = eOrd[1]; eOrd[1] = eOrd[2]; eOrd[2] = tmp; }
            if (elen[eOrd[0]] > elen[eOrd[1]]) { int tmp = eOrd[0]; eOrd[0] = eOrd[1]; eOrd[1] = tmp; }

            for (int ei = 0; ei < 3; ++ei) {
                int u = eu[eOrd[ei]], v = ev[eOrd[ei]];
                if (u == v) continue;
                int lo = u < v ? u : v, hi = u < v ? v : u;

                for (int dirTry = 0; dirTry < 2; ++dirTry) {
                    if (state.TotalCollapseAttempts >= CoupledComplexState.MaxTotalCollapseAttempts)
                        return false;
                    state.TotalCollapseAttempts++;

                    int keepV = dirTry == 0 ? lo : hi;
                    int dropV = dirTry == 0 ? hi : lo;
                    if (!state.WithinBounds(dropV, state.Pos[keepV])) continue;

                    List<int> incK = state.VertTris[keepV], incD = state.VertTris[dropV];
                    if (incK == null || incD == null) continue;

                    var combined = new List<int>(incK.Count + incD.Count);
                    var triSet = new HashSet<int>();
                    for (int k = 0; k < incK.Count; ++k) if (triSet.Add(incK[k])) combined.Add(incK[k]);
                    for (int k = 0; k < incD.Count; ++k) if (triSet.Add(incD[k])) combined.Add(incD[k]);

                    if (!check_per_sheet_link_condition(keepV, dropV, combined, state.Tris, state.Sheets))
                        continue;

                    int beforeDeg = 0;
                    for (int k = 0; k < combined.Count; ++k)
                        if (is_tri_degen_mode(state, combined[k], includeAreaFloor: true)) beforeDeg++;

                    var newTris = new List<Index3i>(combined.Count);
                    int removedCount = 0;
                    for (int k = 0; k < combined.Count; ++k) {
                        Index3i t = state.Tris[combined[k]];
                        int a = t.a == dropV ? keepV : t.a, b = t.b == dropV ? keepV : t.b, c = t.c == dropV ? keepV : t.c;
                        if (a == b || b == c || c == a) { removedCount++; continue; }
                        newTris.Add(new Index3i(a, b, c));
                    }
                    if (removedCount == 0) continue;

                    bool ok = true;
                    int afterDeg = 0;
                    for (int p = 0; p < newTris.Count && ok; ++p) {
                        Index3i nt = newTris[p];
                        var triA = new Triangle3d(state.Pos[nt.a], state.Pos[nt.b], state.Pos[nt.c]);
                        if (ExactTriangleIntersection.IsDegenerate(ref triA)) { ok = false; break; }
                        if (is_area_degenerate_tri(state.Pos[nt.a], state.Pos[nt.b], state.Pos[nt.c], cDiag)) afterDeg++;
                        for (int q = p + 1; q < newTris.Count; ++q)
                            if (shares_all_three(nt, newTris[q])) { ok = false; break; }
                    }
                    if (!ok || afterDeg >= beforeDeg) continue;

                    var ringBox = AxisAlignedBox3d.Empty;
                    for (int p = 0; p < newTris.Count; ++p) {
                        Index3i nt = newTris[p];
                        ringBox.Contain(state.Pos[nt.a]); ringBox.Contain(state.Pos[nt.b]); ringBox.Contain(state.Pos[nt.c]);
                    }
                    if (newTris.Count > 0) state.QueryTree(ringBox, queryBuf); else queryBuf.Clear();

                    for (int p = 0; p < newTris.Count && ok; ++p) {
                        Index3i tA = newTris[p];
                        var triA = new Triangle3d(state.Pos[tA.a], state.Pos[tA.b], state.Pos[tA.c]);
                        var boxA = new AxisAlignedBox3d(triA.V0); boxA.Contain(triA.V1); boxA.Contain(triA.V2);
                        for (int q = p + 1; q < newTris.Count; ++q) {
                            Index3i tB = newTris[q];
                            var triB = new Triangle3d(state.Pos[tB.a], state.Pos[tB.b], state.Pos[tB.c]);
                            if (TriangleTriangleFilter.IntersectsBeyondShared(tA, ref triA, tB, ref triB)) { ok = false; break; }
                        }
                        for (int q = 0; q < queryBuf.Count && ok; ++q) {
                            int ext = queryBuf[q];
                            if (triSet.Contains(ext)) continue;
                            Index3i tB = state.Tris[ext];
                            if (shares_all_three(tA, tB)) { ok = false; break; }
                            var triB = new Triangle3d(state.Pos[tB.a], state.Pos[tB.b], state.Pos[tB.c]);
                            var boxB = new AxisAlignedBox3d(triB.V0); boxB.Contain(triB.V1); boxB.Contain(triB.V2);
                            if (!boxes_intersect(boxA, boxB) || ExactTriangleIntersection.IsDegenerate(ref triB)) continue;
                            if (TriangleTriangleFilter.IntersectsBeyondShared(tA, ref triA, tB, ref triB)) { ok = false; break; }
                        }
                    }
                    if (!ok) continue;

                    var nearbyDrop = collect_nearby_for_verts(state, incD, dropV, -1);
                    var nearDrop = precompute_nearby_tris(state, nearbyDrop, build_exempt_tris(state, null, nearbyDrop));
                    if (!passes_swept_antitunnel_single(state, dropV, keepV, state.Pos[dropV], state.Pos[keepV], nearDrop))
                        continue;

                    var affectedShells = new List<int>();
                    for (int k = 0; k < state.VertShells[keepV].Count; ++k) add_sorted_unique(affectedShells, state.VertShells[keepV][k]);
                    for (int k = 0; k < state.VertShells[dropV].Count; ++k) add_sorted_unique(affectedShells, state.VertShells[dropV][k]);

                    for (int si = 0; si < affectedShells.Count && ok; ++si) {
                        var sh = state.Shells[affectedShells[si]];
                        if (!state.ShellCollapseKeepsVolume(sh, dropV, keepV)) { ok = false; break; }
                    }
                    if (!ok) continue;

                    // Commit collapse in-place in O(deg) (incremental shell volume & VertToTris update before mutating Tris/TriDead;
                    // full compaction + AABB rebuild runs once after drain_complex_aware_collapses).
                    state.UpdateShellsBeforeCollapse(dropV, keepV, affectedShells);

                    if (state.MergedVerts[keepV] == null) state.MergedVerts[keepV] = new List<int>();
                    state.MergedVerts[keepV].Add(dropV);
                    if (state.MergedVerts[dropV] != null) {
                        for (int k = 0; k < state.MergedVerts[dropV].Count; ++k)
                            state.MergedVerts[keepV].Add(state.MergedVerts[dropV][k]);
                        state.MergedVerts[dropV] = null;
                    }

                    int[] dropSnapshot = incD.ToArray();
                    for (int k = 0; k < dropSnapshot.Length; ++k) {
                        int ti = dropSnapshot[k];
                        Index3i oldT = state.Tris[ti];
                        int a = oldT.a == dropV ? keepV : oldT.a, b = oldT.b == dropV ? keepV : oldT.b, c = oldT.c == dropV ? keepV : oldT.c;
                        if (a == b || b == c || c == a) {
                            state.TriDead[ti] = true;
                            state.VertTris[oldT.a].Remove(ti); state.VertTris[oldT.b].Remove(ti); state.VertTris[oldT.c].Remove(ti);
                        } else {
                            state.Tris[ti] = new Index3i(a, b, c);
                            state.VertTris[keepV].Add(ti);
                        }
                    }
                    state.VertTris[dropV].Clear();
                    state.VertShells[dropV].Clear();

                    var keepRing = state.VertTris[keepV];
                    for (int k = 0; k < keepRing.Count; ++k) {
                        int ti = keepRing[k];
                        if (!state.TriDead[ti] && !inQueue[ti] && is_tri_degen_mode(state, ti, includeAreaFloor: true)) {
                            worklist.Enqueue(ti);
                            inQueue[ti] = true;
                        }
                    }

                    state.TotalCollapses++;
                    return true;
                }
            }
            return false;
        }

        // ==================== Discrete 1-Vertex & Coupled 26x26 2-Vertex Movers ====================

        static bool try_move_single_vertex_discrete(
            CoupledComplexState state, int v, bool includeAreaFloor,
            List<int> blockerVerts, List<Index2i> blockerPairs)
        {
            if (state.TotalSingleEvals >= CoupledComplexState.MaxTotalSingleEvals) return false;
            List<int> inc = state.VertTris[v];
            if (inc == null || inc.Count == 0) return false;
            List<int> vShells = state.VertShells[v];
            var nearby = collect_nearby_for_verts(state, inc, v, -1);

            int incCount = inc.Count;
            var incTri = new Triangle3d[incCount];
            var incBox = new AxisAlignedBox3d[incCount];
            var incExactDeg = new bool[incCount];
            var near = precompute_nearby_tris(state, nearby, null);

            var crossWit = new List<Index2i>();
            DefectTuple curDef = evaluate_local_defects(state, includeAreaFloor, inc, vShells, near,
                incTri, incBox, incExactDeg, hasTarget: false, default(DefectTuple), crossWit);
            if (curDef.IsZero) return false;

            for (int i = 0; i < crossWit.Count; ++i) {
                Index3i tB = state.Tris[crossWit[i].b];
                if (tB.a != v && tB.b != v && tB.c != v) {
                    add_sorted_unique(blockerVerts, tB.a); add_sorted_unique(blockerVerts, tB.b); add_sorted_unique(blockerVerts, tB.c);
                    blockerPairs.Add(new Index2i(v, tB.a)); blockerPairs.Add(new Index2i(v, tB.b)); blockerPairs.Add(new Index2i(v, tB.c));
                }
            }

            double maxStep = ExactMeshBoolean.ldexp_exact(state.VertD2(v), -1); // 0.5 * D2, exact pow2
            double baseStep = state.VertUlp(v);
            if (!(baseStep > 0) || !is_finite(baseStep) || !(maxStep > 0)) return false;

            var exempt = build_exempt_tris(state, crossWit, nearby);
            for (int q = 0; q < near.Ids.Count; ++q)
                near.Exempt[q] = exempt.Contains(near.Ids[q]);

            Vector3d curPos = state.Pos[v];
            DefectTuple bestDef = curDef;
            Vector3d bestPos = curPos;

            int ownerCap = state.Owner.MaxRoundingCandidatesPerVertex;
            int vertCap = (ownerCap > 0 && ownerCap < CoupledComplexState.MaxDiscreteCandidatesPerVertex)
                ? ownerCap : CoupledComplexState.MaxDiscreteCandidatesPerVertex;

            int evals = 0;
            double step = baseStep;
            for (int sIdx = 0; sIdx < 48 && step <= maxStep; ++sIdx) {
                bool foundZero = false;
                for (int di = 0; di < Directions26.Length; ++di) {
                    if (evals >= vertCap || state.TotalSingleEvals >= CoupledComplexState.MaxTotalSingleEvals) break;
                    Vector3d dir = Directions26[di];
                    Vector3d cand = new Vector3d(curPos.x + dir.x * step, curPos.y + dir.y * step, curPos.z + dir.z * step);
                    if (cand.x == curPos.x && cand.y == curPos.y && cand.z == curPos.z) continue;
                    if (!is_finite_vec(cand) || !state.WithinBounds(v, cand)) continue;
                    evals++;
                    state.TotalSingleEvals++;

                    state.Pos[v] = cand;
                    DefectTuple cDef = evaluate_local_defects(state, includeAreaFloor, inc, vShells, near,
                        incTri, incBox, incExactDeg, hasTarget: true, bestDef, null,
                        movedU: v, oldU: curPos);
                    state.Pos[v] = curPos;

                    if (cDef.IsStrictlyBetterThan(bestDef)
                        && passes_swept_antitunnel_single(state, v, -1, curPos, cand, near)) {
                        bestDef = cDef; bestPos = cand;
                        if (bestDef.IsZero) { foundZero = true; break; }
                    }
                }
                if (foundZero || evals >= vertCap || state.TotalSingleEvals >= CoupledComplexState.MaxTotalSingleEvals) break;
                double nextStep = ExactMeshBoolean.ldexp_exact(step, 1);
                if (nextStep <= step || !is_finite(nextStep)) break;
                step = nextStep;
            }

            if (bestDef.IsStrictlyBetterThan(curDef)) {
                state.CommitMoveToShells(v, bestPos, -1, default(Vector3d), vShells);
                return true;
            }
            return false;
        }

        // Coupled 2-vertex 26x26 discrete joint_stage with precomputed nearby cache and lossless early-abort.
        static bool try_move_pair_discrete(CoupledComplexState state, int u, int v, bool includeAreaFloor)
        {
            var incPair = new List<int>();
            var vtU = state.VertTris[u];
            if (vtU != null) for (int k = 0; k < vtU.Count; ++k) add_sorted_unique(incPair, vtU[k]);
            var vtV = state.VertTris[v];
            if (vtV != null) for (int k = 0; k < vtV.Count; ++k) add_sorted_unique(incPair, vtV[k]);
            var pairShells = new List<int>();
            for (int k = 0; k < state.VertShells[u].Count; ++k) add_sorted_unique(pairShells, state.VertShells[u][k]);
            for (int k = 0; k < state.VertShells[v].Count; ++k) add_sorted_unique(pairShells, state.VertShells[v][k]);
            var nearby = collect_nearby_for_verts(state, incPair, u, v);

            int incCount = incPair.Count;
            var incTri = new Triangle3d[incCount];
            var incBox = new AxisAlignedBox3d[incCount];
            var incExactDeg = new bool[incCount];
            var near = precompute_nearby_tris(state, nearby, null);

            var crossWit = new List<Index2i>();
            DefectTuple curDef = evaluate_local_defects(state, includeAreaFloor, incPair, pairShells, near,
                incTri, incBox, incExactDeg, hasTarget: false, default(DefectTuple), crossWit);
            if (curDef.IsZero) return false;

            double maxRu = ExactMeshBoolean.ldexp_exact(state.VertD2(u), -1);
            double maxRv = ExactMeshBoolean.ldexp_exact(state.VertD2(v), -1);
            if (!(maxRu > 0) || !(maxRv > 0)) return false;

            double[] stepsU = build_joint_step_levels(state.VertUlp(u), maxRu);
            double[] stepsV = build_joint_step_levels(state.VertUlp(v), maxRv);
            int nLevels = stepsU.Length < stepsV.Length ? stepsU.Length : stepsV.Length;

            var exempt = build_exempt_tris(state, crossWit, nearby);
            for (int q = 0; q < near.Ids.Count; ++q)
                near.Exempt[q] = exempt.Contains(near.Ids[q]);
            var incExempt = build_exempt_tris(state, crossWit, incPair);

            Vector3d curU = state.Pos[u], curV = state.Pos[v];
            DefectTuple bestDef = curDef;
            Vector3d bestU = curU, bestV = curV;

            int pairProbes = 0, pairEvals = 0;
            bool needDegenImprove = (curDef.InvShells == 0 && curDef.Crossings == 0 && curDef.Degen > 0);
            int firstInvShell = -1;
            if (curDef.InvShells > 0) {
                for (int si = 0; si < pairShells.Count; ++si) {
                    var sh = state.Shells[pairShells[si]];
                    if (sh.LiveTriCount > 0 && state.ShellVolumeSignCurrent(sh) != sh.ExpectedSign) { firstInvShell = pairShells[si]; break; }
                }
            }

            // Round 0: equal power-of-two levels (lu == lv), smallest step first; Round 1: spread |lu - lv| <= 2.
            for (int round = 0; round < 2; ++round) {
                for (int sum = 0; sum <= 2 * (nLevels - 1); ++sum) {
                    for (int lu = 0; lu < nLevels; ++lu) {
                        int lv = sum - lu;
                        if (lv < 0 || lv >= nLevels) continue;
                        if (round == 0 ? (lu != lv) : (lu == lv || Math.Abs(lu - lv) > 2)) continue;

                        double su = stepsU[lu], sv = stepsV[lv];
                        for (int duIdx = 0; duIdx < Directions26.Length; ++duIdx) {
                            Vector3d du = Directions26[duIdx];
                            Vector3d pu = new Vector3d(curU.x + du.x * su, curU.y + du.y * su, curU.z + du.z * su);
                            if (pu.x == curU.x && pu.y == curU.y && pu.z == curU.z) continue;
                            if (!is_finite_vec(pu) || !state.WithinBounds(u, pu)) continue;

                            for (int dvIdx = 0; dvIdx < Directions26.Length; ++dvIdx) {
                                if (pairProbes >= CoupledComplexState.MaxJointProbesPerPair
                                    || pairEvals >= CoupledComplexState.MaxJointEvalsPerPair
                                    || state.TotalJointEvals >= CoupledComplexState.MaxTotalJointEvals
                                    || state.TotalJointProbes >= CoupledComplexState.MaxTotalJointProbes)
                                    goto DoneSearch;

                                Vector3d dv = Directions26[dvIdx];
                                Vector3d pw = new Vector3d(curV.x + dv.x * sv, curV.y + dv.y * sv, curV.z + dv.z * sv);
                                if (pw.x == curV.x && pw.y == curV.y && pw.z == curV.z) continue;
                                if (!is_finite_vec(pw) || !state.WithinBounds(v, pw)) continue;

                                pairProbes++;
                                state.TotalJointProbes++;
                                state.Pos[u] = pu; state.Pos[v] = pw;

                                if (needDegenImprove) {
                                    int deg = 0;
                                    for (int k = 0; k < incCount; ++k) {
                                        if (is_tri_degen_mode(state, incPair[k], includeAreaFloor)) {
                                            deg++;
                                            if (deg >= bestDef.Degen) break;
                                        }
                                    }
                                    if (deg >= bestDef.Degen) { state.Pos[u] = curU; state.Pos[v] = curV; continue; }
                                } else if (firstInvShell >= 0) {
                                    var sh = state.Shells[firstInvShell];
                                    if (state.ShellVolumeSignAfterMove(sh, u, curU, v, curV) != sh.ExpectedSign) { state.Pos[u] = curU; state.Pos[v] = curV; continue; }
                                }

                                pairEvals++;
                                state.TotalJointEvals++;
                                DefectTuple cDef = evaluate_local_defects(state, includeAreaFloor, incPair, pairShells, near,
                                    incTri, incBox, incExactDeg, hasTarget: true, bestDef, null,
                                    movedU: u, oldU: curU, movedV: v, oldV: curV);
                                state.Pos[u] = curU; state.Pos[v] = curV;

                                if (cDef.IsStrictlyBetterThan(bestDef)
                                    && passes_swept_antitunnel_pair(state, u, v, curU, pu, curV, pw, incPair, near, incExempt)) {
                                    bestDef = cDef; bestU = pu; bestV = pw;
                                    if (bestDef.IsZero) goto DoneSearch;
                                }
                            }
                        }
                    }
                }
            }

        DoneSearch:
            if (bestDef.IsStrictlyBetterThan(curDef)) {
                state.CommitMoveToShells(u, bestU, v, bestV, pairShells);
                return true;
            }
            return false;
        }

        static double[] build_joint_step_levels(double ulp, double maxR)
        {
            var list = new List<double>(10);
            double s = ExactMeshBoolean.ldexp_exact(ulp, 1);
            for (int k = 0; k < 4 && s <= maxR; ++k) {
                list.Add(s);
                s = ExactMeshBoolean.ldexp_exact(s, 2);
            }
            double big = ExactMeshBoolean.ldexp_exact(maxR, -5);
            for (int k = 0; k < 6; ++k) {
                if (big > 0 && big <= maxR && (list.Count == 0 || big > list[list.Count - 1]))
                    list.Add(big);
                big = ExactMeshBoolean.ldexp_exact(big, 1);
            }
            if (list.Count == 0 || list[list.Count - 1] < maxR)
                list.Add(maxR);
            return list.ToArray();
        }
    }
}
