// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using g3;

// Tet improver: the local hill climb and the compound rescue passes
namespace gs
{
    internal partial class TetMeshImprover
    {
        bool any_bad() { for (int id = 0; id < tets.Count; ++id) if (alive[id] && scan_quality(id) < TargetDegrees) return true; return false; }
        bool within_compound_bad_cap()
        {
            int n = 0, cap = RescueCompoundMaxBadTets;
            for (int id = 0; id < tets.Count; ++id) {
                if (!alive[id] || !(scan_quality(id) < TargetDegrees)) continue;
                if (cap <= 0) return true;
                if (++n > cap) return false;
            }
            return n > 0;
        }

        // ---- rescue-only transactional compound pass (Klingner & Shewchuk 2007, sec. 4.2-4.3) ----
        // O(cavity) copy-on-write undo journal: records only vertices, tets, boundary faces, free-stack ops,
        // and grid appends touched during a single compound trial (zero full-mesh copies or O(V)/O(T) scans).

        struct VertBackup { public Vector3d pos; public int ver; public List<int> vtets, vfaces; }

        sealed class CompoundJournal
        {
            public int posCount0, verCount0, marginCount0, tetCount0, bfaceCount0;
            public int[] extraVer0;
            public double[] extraMargin0;
            public double cell0;
            public long guardTrips0;
            public Dictionary<string, long> counts0;
            public readonly Dictionary<int, VertBackup> savedVerts = new Dictionary<int, VertBackup>();
            public readonly Dictionary<int, (Index4i tet, bool alive)> savedTets = new Dictionary<int, (Index4i, bool)>();
            public readonly Dictionary<int, Index3i> savedBfaces = new Dictionary<int, Index3i>();
            public readonly List<(bool popped, int id)> freeOps = new List<(bool, int)>();
            public readonly List<List<int>> gridAppends = new List<List<int>>();

            public CompoundJournal(TetMeshImprover imp)
            {
                posCount0 = imp.pos.Count; verCount0 = imp.ver.Count; marginCount0 = imp.slideMargin.Count;
                tetCount0 = imp.tets.Count; bfaceCount0 = imp.bfaces.Count;
                extraVer0 = verCount0 > posCount0 ? new int[verCount0 - posCount0] : Array.Empty<int>();
                for (int i = 0; i < extraVer0.Length; ++i) extraVer0[i] = imp.ver[posCount0 + i];
                extraMargin0 = marginCount0 > posCount0 ? new double[marginCount0 - posCount0] : Array.Empty<double>();
                for (int i = 0; i < extraMargin0.Length; ++i) extraMargin0[i] = imp.slideMargin[posCount0 + i];
                cell0 = imp.cell; guardTrips0 = imp.guardTrips;
                counts0 = new Dictionary<string, long>(imp.Counts);
            }

            public void SaveVert(int v, Vector3d oldPos, TetMeshImprover imp)
            {
                if (v >= posCount0 || savedVerts.ContainsKey(v)) return;
                savedVerts[v] = new VertBackup { pos = oldPos, ver = v < imp.ver.Count ? imp.ver[v] : 0, vtets = new List<int>(imp.vtets[v]), vfaces = new List<int>(imp.vfaces[v]) };
            }

            public void SaveTet(int id, TetMeshImprover imp) { if (id < tetCount0 && !savedTets.ContainsKey(id)) savedTets[id] = (imp.tets[id], imp.alive[id]); }

            public void RecordSplit(List<(int, List<int>, int)> vtetsSnap, List<(int, List<int>)> vfacesSnap, List<(int f, Index3i t)> faceLog,
                List<(int id, Index4i t, bool added, bool fromFree)> splitTetLog, List<List<int>> splitGridLog, TetMeshImprover imp)
            {
                foreach (var (x, oldVtets, oldVer) in vtetsSnap) {
                    if (x >= posCount0 || savedVerts.ContainsKey(x)) continue;
                    List<int> oldVf = null;
                    for (int i = 0; i < vfacesSnap.Count; ++i) if (vfacesSnap[i].Item1 == x) { oldVf = vfacesSnap[i].Item2; break; }
                    savedVerts[x] = new VertBackup { pos = imp.pos[x], ver = oldVer, vtets = new List<int>(oldVtets), vfaces = new List<int>(oldVf ?? imp.vfaces[x]) };
                }
                foreach (var (f, oldFace) in faceLog) if (f < bfaceCount0 && !savedBfaces.ContainsKey(f)) savedBfaces[f] = oldFace;
                foreach (var (id, t, added, fromFree) in splitTetLog) {
                    if (!added) { if (id < tetCount0 && !savedTets.ContainsKey(id)) savedTets[id] = (t, true); freeOps.Add((false, id)); }
                    // dead free-list slot: its old Index4i is never read while alive[id] == false
                    else if (fromFree) { if (id < tetCount0 && !savedTets.ContainsKey(id)) savedTets[id] = (default(Index4i), false); freeOps.Add((true, id)); }
                }
                if (cell0 != 0) gridAppends.AddRange(splitGridLog);
            }
        }

        void restore_meta_on_noop(CompoundJournal j)
        {
            if (ver.Count > j.verCount0) ver.RemoveRange(j.verCount0, ver.Count - j.verCount0);
            for (int i = 0; i < j.extraVer0.Length; ++i) ver[j.posCount0 + i] = j.extraVer0[i];
            if (slideMargin.Count > j.marginCount0) slideMargin.RemoveRange(j.marginCount0, slideMargin.Count - j.marginCount0);
            for (int i = 0; i < j.extraMargin0.Length; ++i) slideMargin[j.posCount0 + i] = j.extraMargin0[i];
            Counts.Clear(); foreach (var kv in j.counts0) Counts[kv.Key] = kv.Value;
            if (visitCapSpent) Counts["work_cap_reached"] = 1;
            guardTrips = j.guardTrips0;
            // boundary grid is built lazily from orig on demand, so resetting cell == 0 restores the exact pre-trial state
            if (j.cell0 == 0 && cell != 0) { cell = 0; grid.Clear(); bigFaces.Clear(); }
        }

        void rollback_journal(CompoundJournal j)
        {
            if (pos.Count > j.posCount0) {
                int n = pos.Count - j.posCount0;
                pos.RemoveRange(j.posCount0, n); orig.RemoveRange(j.posCount0, n);
                vtets.RemoveRange(j.posCount0, n); vfaces.RemoveRange(j.posCount0, n); boundaryVertex.RemoveRange(j.posCount0, n);
            }
            restore_meta_on_noop(j);
            foreach (var kv in j.savedVerts) {
                int v = kv.Key; VertBackup sv = kv.Value;
                pos[v] = sv.pos; if (v < j.verCount0) ver[v] = sv.ver;
                vtets[v].Clear(); vtets[v].AddRange(sv.vtets);
                vfaces[v].Clear(); vfaces[v].AddRange(sv.vfaces);
            }
            int prevTetCount = tets.Count;
            if (tets.Count > j.tetCount0) { int n = tets.Count - j.tetCount0; tets.RemoveRange(j.tetCount0, n); alive.RemoveRange(j.tetCount0, n); }
            foreach (var kv in j.savedTets) { tets[kv.Key] = kv.Value.tet; alive[kv.Key] = kv.Value.alive; }
            for (int k = j.freeOps.Count - 1; k >= 0; --k) { var (popped, id) = j.freeOps[k]; if (popped) free.Push(id); else free.Pop(); }
            if (qualityCache.Length > 0) {
                for (int tid = j.tetCount0; tid < prevTetCount && tid < qualityCache.Length; ++tid) qualityCache[tid].Valid = false;
                foreach (int tid in j.savedTets.Keys) if (tid < qualityCache.Length) qualityCache[tid].Valid = false;
                foreach (var kv in j.savedVerts) foreach (int tid in kv.Value.vtets) if (tid < qualityCache.Length) qualityCache[tid].Valid = false;
            }
            if (j.cell0 != 0) for (int k = j.gridAppends.Count - 1; k >= 0; --k) { var l = j.gridAppends[k]; l.RemoveAt(l.Count - 1); }
            for (int f = bfaces.Count - 1; f >= j.bfaceCount0; --f) { Index3i bf = bfaces[f]; boundaryFaces.Remove(key(bf.a, bf.b, bf.c)); }
            if (bfaces.Count > j.bfaceCount0) bfaces.RemoveRange(j.bfaceCount0, bfaces.Count - j.bfaceCount0);
            foreach (var kv in j.savedBfaces) { Index3i cur = bfaces[kv.Key]; boundaryFaces.Remove(key(cur.a, cur.b, cur.c)); }
            foreach (var kv in j.savedBfaces) { Index3i old = kv.Value; bfaces[kv.Key] = old; boundaryFaces.Add(key(old.a, old.b, old.c)); }
        }

        static int ilogb_pos(double x)
        {
            long bits = BitConverter.DoubleToInt64Bits(x);
            int exp = (int)((bits >> 52) & 0x7FF) - 1023;
            if (exp == -1023) { bits = BitConverter.DoubleToInt64Bits(x * 18014398509481984.0); exp = (int)((bits >> 52) & 0x7FF) - 1023 - 54; }
            return exp;
        }

        // Scale edge differences by a common power of two before squaring so seed ordering never overflows or underflows
        // at extreme finite scales and is bit-identical across all 2^k scales.
        static double scaled_dist2(Vector3d a, Vector3d b, int shift)
        {
            double dx = ExactPoint3.ScaleB(a.x - b.x, shift), dy = ExactPoint3.ScaleB(a.y - b.y, shift), dz = ExactPoint3.ScaleB(a.z - b.z, shift);
            return dx * dx + dy * dy + dz * dz;
        }

        long total_ops() { return Counts["edge_removals"] + Counts["face_removals"] + Counts["smooth_moves"] + Counts["boundary_moves"] + ins_count(); }

        double quality_at(Vector3d a, Vector3d b, Vector3d c, Vector3d d)
        {
            if (!objective_on()) return Quality(a, b, c, d);
            if (!dihedral_range(a, b, c, d, out double mn, out double mx)) return InvalidObjective;
            return Math.Min(mn, TargetDegrees + (MaxDihedralDegrees - mx));
        }

        void local_hill_climb(HashSet<int> localVerts, int maxPasses)
        {
            int localVisits = 0;
            for (int pass = 0; pass < maxPasses && localVisits < RescueCompoundMaxLocalVisits && !CancelF() && !visitCapSpent; ++pass) {
                var seen = new HashSet<int>();
                var bad = new List<(double q, int id)>();
                foreach (int v in localVerts) {
                    if (v >= vtets.Count) continue;
                    foreach (int tid in vtets[v]) {
                        if (!alive[tid] || !seen.Add(tid)) continue;
                        double q = scan_quality(tid);
                        if (q < TargetDegrees) bad.Add((q, tid));
                    }
                }
                if (bad.Count == 0) break;
                bad.Sort();
                long before = total_ops();
                foreach (var (_, tid) in bad) {
                    if (CancelF() || localVisits >= RescueCompoundMaxLocalVisits) break;
                    if (!alive[tid] || quality(tid) >= TargetDegrees) continue;
                    if (MaxVisits > 0 && visits >= MaxVisits) { Counts["work_cap_reached"] = 1; visitCapSpent = true; break; }
                    visits++; localVisits++;
                    Index4i cur = tets[tid]; int v0 = pos.Count; long op0 = total_ops();
                    improve(tid);
                    if (total_ops() > op0 && localVerts.Count < MaxCompoundLocalVerts) {
                        for (int i = 0; i < 4 && localVerts.Count < MaxCompoundLocalVerts; ++i) {
                            int u = cur[i]; localVerts.Add(u);
                            foreach (int nt in vtets[u]) { Index4i qt = tets[nt]; for (int k = 0; k < 4 && localVerts.Count < MaxCompoundLocalVerts; ++k) localVerts.Add(qt[k]); }
                        }
                        for (int nv = v0; nv < pos.Count && localVerts.Count < MaxCompoundLocalVerts; ++nv) {
                            localVerts.Add(nv);
                            foreach (int nt in vtets[nv]) { Index4i qt = tets[nt]; for (int k = 0; k < 4 && localVerts.Count < MaxCompoundLocalVerts; ++k) localVerts.Add(qt[k]); }
                        }
                    }
                }
                if (visitCapSpent || total_ops() == before) break;
            }
        }

        bool compound_improved(CompoundJournal j)
        {
            var touched = new HashSet<int>();
            foreach (int tid in j.savedTets.Keys) touched.Add(tid);
            for (int tid = j.tetCount0; tid < tets.Count; ++tid) touched.Add(tid);
            foreach (var kv in j.savedVerts) {
                foreach (int tid in kv.Value.vtets) touched.Add(tid);
                if (kv.Key < vtets.Count) foreach (int tid in vtets[kv.Key]) touched.Add(tid);
            }
            for (int v = j.posCount0; v < pos.Count; ++v) foreach (int tid in vtets[v]) touched.Add(tid);

            Vector3d posBefore(int u) { return j.savedVerts.TryGetValue(u, out VertBackup sv) ? sv.pos : pos[u]; }

            bool guardOn = objective_on() && MaxDihedralGuard, hasBefore = false, hasAfter = false;
            double beforeWorst = 180, afterWorst = 180, beforeMinDih = TargetDegrees, afterMinDih = 180;
            foreach (int tid in touched) {
                bool inBefore = tid < j.tetCount0 && (j.savedTets.TryGetValue(tid, out var st) ? st.alive : alive[tid]);
                Index4i bt = inBefore ? (j.savedTets.TryGetValue(tid, out var st2) ? st2.tet : tets[tid]) : default;
                bool inAfter = tid < alive.Count && alive[tid];
                Index4i at = inAfter ? tets[tid] : default;
                if (inBefore && inAfter && at == bt && pos[at.a] == posBefore(at.a) && pos[at.b] == posBefore(at.b) && pos[at.c] == posBefore(at.c) && pos[at.d] == posBefore(at.d))
                    continue;
                if (inBefore) {
                    hasBefore = true;
                    Vector3d pa = posBefore(bt.a), pb = posBefore(bt.b), pc = posBefore(bt.c), pd = posBefore(bt.d);
                    beforeWorst = Math.Min(beforeWorst, quality_at(pa, pb, pc, pd));
                    if (guardOn) beforeMinDih = Math.Min(beforeMinDih, Quality(pa, pb, pc, pd));
                }
                if (inAfter) {
                    hasAfter = true;
                    double aq = quality_at(pos[at.a], pos[at.b], pos[at.c], pos[at.d]);
                    if (double.IsNaN(aq) || invalid_q(aq)) return false;
                    afterWorst = Math.Min(afterWorst, aq);
                    if (guardOn) afterMinDih = Math.Min(afterMinDih, Quality(pos[at.a], pos[at.b], pos[at.c], pos[at.d]));
                }
            }
            if (!hasBefore || !hasAfter) return false;
            if (guardOn && afterMinDih < beforeMinDih) return false;
            return afterWorst > beforeWorst;
        }

        List<(bool isSplit, int a, int b)> compound_seeds(int id)
        {
            Index4i t = tets[id];
            double maxDelta = 0;
            for (int i = 0; i < 4; ++i) for (int j = i + 1; j < 4; ++j) {
                Vector3d d = pos[t[i]] - pos[t[j]];
                maxDelta = Math.Max(maxDelta, Math.Max(Math.Abs(d.x), Math.Max(Math.Abs(d.y), Math.Abs(d.z))));
            }
            int shift = maxDelta > 0 && !double.IsInfinity(maxDelta) ? -ilogb_pos(maxDelta) : 0;

            var seeds = new List<(bool isSplit, int a, int b)>();
            if (Insertion) {
                var e = new List<(double, int, int)>(6);
                for (int i = 0; i < 4; ++i) for (int j = i + 1; j < 4; ++j) e.Add((-scaled_dist2(pos[t[i]], pos[t[j]], shift), t[i], t[j]));
                e.Sort();
                foreach (var (_, a, b) in e) seeds.Add((true, a, b));
            }
            if (Contraction) {
                var e = new List<(double, int, int)>(6);
                for (int i = 0; i < 4; ++i) for (int j = i + 1; j < 4; ++j) e.Add((scaled_dist2(pos[t[i]], pos[t[j]], shift), t[i], t[j]));
                e.Sort();
                foreach (var (_, a, b) in e) { if (!boundaryVertex[a]) seeds.Add((false, a, b)); if (!boundaryVertex[b]) seeds.Add((false, b, a)); }
            }
            return seeds;
        }

        /// <summary> (tests) called with true before a compound trial and with false after its rollback </summary>
        internal Action<bool> CompoundTrialForTest;

        bool try_compound_tet(int id, ref long attempts)
        {
            Index4i t = tets[id];
            var seeds = compound_seeds(id);
            if (seeds.Count == 0) return false;

            foreach (var (isSplit, a, b) in seeds) {
                if (CancelF() || visitCapSpent) break;
                if (MaxVisits > 0 && visits >= MaxVisits) { Counts["work_cap_reached"] = 1; visitCapSpent = true; break; }
                visits++;
                CompoundTrialForTest?.Invoke(true);
                var journal = new CompoundJournal(this);
                compoundJournal = journal; ignoreSplitFailed = true;
                bool seeded;
                try {
                    allowQualityDip = true;
                    try { seeded = isSplit ? try_split(a, b) : try_contract(a, b); }
                    finally { allowQualityDip = false; }
                    if (!seeded) { restore_meta_on_noop(journal); continue; }
                    attempts++;
                    var localVerts = new HashSet<int> { t.a, t.b, t.c, t.d };
                    foreach (int v in journal.savedVerts.Keys) localVerts.Add(v);
                    for (int v = journal.posCount0; v < pos.Count; ++v) localVerts.Add(v);
                    local_hill_climb(localVerts, RescueCompoundLocalPasses);
                    if (!CancelF() && compound_improved(journal)) return true;
                    rollback_journal(journal);
                    CompoundTrialForTest?.Invoke(false);
                } finally { compoundJournal = null; ignoreSplitFailed = false; }
            }
            return false;
        }

        void run_compound_rescue()
        {
            long passes = 0, attempts = 0, accepted = 0;
            for (int pass = 0; pass < RescueCompoundPasses && !CancelF() && !visitCapSpent; ++pass) {
                var bad = new List<(double q, int id)>();
                for (int id = 0; id < tets.Count; ++id) if (alive[id]) { double q = scan_quality(id); if (q < TargetDegrees) bad.Add((q, id)); }
                if (bad.Count == 0) break;
                bad.Sort();
                passes++;
                long acceptedBefore = accepted;
                foreach (var (_, id) in bad) {
                    if (CancelF() || visitCapSpent) break;
                    if (!alive[id] || quality(id) >= TargetDegrees) continue;
                    if (MaxVisits > 0 && visits >= MaxVisits) { Counts["work_cap_reached"] = 1; visitCapSpent = true; break; }
                    if (try_compound_tet(id, ref attempts)) accepted++;
                }
                if (accepted == acceptedBefore) break;
            }
            Counts["rescue_compound_passes"] = (Counts.TryGetValue("rescue_compound_passes", out long cp) ? cp : 0) + passes;
            Counts["rescue_compound_attempts"] = (Counts.TryGetValue("rescue_compound_attempts", out long ca) ? ca : 0) + attempts;
            Counts["rescue_compound_accepted"] = (Counts.TryGetValue("rescue_compound_accepted", out long ck) ? ck : 0) + accepted;
        }
    }
}
