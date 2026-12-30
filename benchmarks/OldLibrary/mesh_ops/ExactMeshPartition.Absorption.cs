using System;
using System.Collections.Generic;
using System.Globalization;
using System.Numerics;
using System.Runtime.CompilerServices;
using System.Threading;

namespace g3
{
    // absorption of thin defect cells
    public sealed partial class ExactMeshPartition
    {
        // Certified 4-ulp thin-cell absorption predicate (§3.3 req 5): requires strictly positive exact signed volume
        // (volSign > 0, excluding unbounded exterior void and inward cavity shells), strictly positive area lower bound,
        // and certified upper bound Hi(2 * |V| / A) <= 4 * ulp(cellMaxAbs).
        internal static bool IsCellThicknessAbsorbable(int volSign, ExactInterval volIv, ExactInterval areaIv, double cellMaxAbs)
        {
            if (volSign <= 0 || !(areaIv.Lo > 0))
                return false;
            double absVHi = MathUtil.MaxExact(Math.Abs(volIv.Lo), Math.Abs(volIv.Hi));
            ExactInterval absVIv = new ExactInterval(0.0, absVHi);
            ExactInterval thickIv = (ExactInterval.Of(2.0) * absVIv) / areaIv;
            double thresh = 4.0 * ulp_exact(cellMaxAbs);
            return !(double.IsNaN(thickIv.Hi) || double.IsInfinity(thickIv.Hi) || thickIv.Hi > thresh);
        }

        // Certified 4-ulp thin-cell absorption for shared=3 collapsed cells, inverted rounded shells, and remaining
        // degenerate/crossing defect sheets (§3.3 req 5, B1, #2077).
        // Operates on the persistent initial ExactMeshCells and mutates cellMat in place so AbsorbedCells IDs stay unique.
        bool try_absorb_thin_defect_cells(
            ExactMeshArrangement arr,
            List<KeptPiece> initialPieces,
            ExactMeshCells cells,
            int[] cellMat,
            Vector3d[] roundedPos,
            List<SharedThreeHit> hits,
            List<int> invertedMaterials,
            List<AxisAlignedBox3d> invertedShellBoxes,
            List<DefectSheetBox> defectSheetBoxes,
            List<int> absorbedList,
            out List<KeptPiece> nextKept)
        {
            nextKept = null;
            int numCells = cells.CellCount;

            // Union adjacent original cells that currently share the same material (from prior absorption passes)
            // so every active merged group has a strictly closed boundary for exact divergence volume integration.
            var cellGroup = new int[numCells];
            for (int c = 0; c < numCells; ++c)
                cellGroup[c] = c;
            for (int k = 0; k < initialPieces.Count; ++k) {
                int cf = cells.Cell[2 * k];
                int cb = cells.Cell[2 * k + 1];
                if (cellMat[cf] == cellMat[cb])
                    uf_union(cellGroup, cf, cb);
            }

            // Collect currently active boundary pieces per merged group root, plus indexed lookup by sheet key and material
            // so candidate discovery runs in O(cells + hits * local_degree) rather than O(hits * cells).
            var cellPieceIds = new List<int>[numCells];
            var cellPieceOutward = new List<bool>[numCells];
            var cellPieceSheet = new List<Index2i>[numCells];
            for (int c = 0; c < numCells; ++c) {
                cellPieceIds[c] = new List<int>();
                cellPieceOutward[c] = new List<bool>();
                cellPieceSheet[c] = new List<Index2i>();
            }
            var sheetToGroups = new Dictionary<long, List<int>>(EdgeKeyComparer.Instance);
            var matToGroups = new Dictionary<int, List<int>>();
            for (int k = 0; k < initialPieces.Count; ++k) {
                int cf = cells.Cell[2 * k];
                int cb = cells.Cell[2 * k + 1];
                int mf = cellMat[cf];
                int mb = cellMat[cb];
                if (mf == mb) continue;
                int gf = uf_find(cellGroup, cf);
                int gb = uf_find(cellGroup, cb);
                Index2i sheetKey = mb > mf ? new Index2i(mb, mf) : new Index2i(mf, mb);
                long skLong = ((long)sheetKey.a << 32) | (uint)sheetKey.b;
                // Initial piece normal points from cb into cf: outward from gb, inward to gf.
                cellPieceIds[gb].Add(k);
                cellPieceOutward[gb].Add(true);
                cellPieceSheet[gb].Add(sheetKey);
                cellPieceIds[gf].Add(k);
                cellPieceOutward[gf].Add(false);
                cellPieceSheet[gf].Add(sheetKey);

                List<int> sg;
                if (!sheetToGroups.TryGetValue(skLong, out sg))
                    sheetToGroups[skLong] = sg = new List<int>(4);
                add_sorted_unique(sg, gb);
                add_sorted_unique(sg, gf);

                List<int> mgB;
                if (!matToGroups.TryGetValue(mb, out mgB))
                    matToGroups[mb] = mgB = new List<int>(4);
                add_sorted_unique(mgB, gb);
                List<int> mgF;
                if (!matToGroups.TryGetValue(mf, out mgF))
                    matToGroups[mf] = mgF = new List<int>(4);
                add_sorted_unique(mgF, gf);
            }

            // Precompute rounded bounding boxes of merged cell groups on demand (padded by each cell's own component D2)
            // so only groups spatially incident to an actual colliding shared=3 face, inverted shell, or defect sheet are evaluated.
            var cellHasBox = new bool[numCells];
            var cellBoxes = new AxisAlignedBox3d[numCells];
            var cellMaxAbsCache = new double[numCells];

            void EnsureCellBox(int g)
            {
                if (cellHasBox[g]) return;
                cellHasBox[g] = true;
                var cellPts = new List<int>();
                var cellPtSet = new HashSet<int>();
                var cPieces = cellPieceIds[g];
                for (int k = 0; k < cPieces.Count; ++k) {
                    Index3i t = initialPieces[cPieces[k]].Tri;
                    if (cellPtSet.Add(t.a)) cellPts.Add(t.a);
                    if (cellPtSet.Add(t.b)) cellPts.Add(t.b);
                    if (cellPtSet.Add(t.c)) cellPts.Add(t.c);
                }
                Vector3d[] rPts = arr.PointsToVectors(cellPts);
                var box = AxisAlignedBox3d.Empty;
                double maxA = 0;
                double cellPad = 0;
                for (int k = 0; k < rPts.Length; ++k) {
                    Vector3d p = rPts[k];
                    box.Contain(p);
                    double ma = MathUtil.MaxExact(Math.Abs(p.x), MathUtil.MaxExact(Math.Abs(p.y), Math.Abs(p.z)));
                    if (ma > maxA) maxA = ma;
                    double pb;
                    if (lastExactPtBound.TryGetValue(cellPts[k], out pb) && is_finite(pb) && pb > cellPad)
                        cellPad = pb;
                }
                if (cellPad > 0 && is_finite(cellPad) && box.Min.x <= box.Max.x)
                    box = expand_box(box, cellPad);
                cellBoxes[g] = box;
                cellMaxAbsCache[g] = maxA;
            }

            // 1. Identify candidate merged group roots incident to colliding shared=3 (SheetA, SheetB) pairs.
            var candGroups = new List<int>();
            var candSheetPairs = new Dictionary<int, List<Index2i>>();
            for (int h = 0; h < hits.Count; ++h) {
                SharedThreeHit hit = hits[h];
                Index2i sA = hit.SheetA, sB = hit.SheetB;
                long skA = ((long)sA.a << 32) | (uint)sA.b;
                long skB = ((long)sB.a << 32) | (uint)sB.b;
                // (groupsB initialised: Stryker's mutants of the condition below would otherwise not compile, CS0165)
                List<int> groupsA, groupsB = null;
                if (!sheetToGroups.TryGetValue(skA, out groupsA) || !sheetToGroups.TryGetValue(skB, out groupsB))
                    continue;
                var hitBox = new AxisAlignedBox3d(roundedPos[hit.A]);
                hitBox.Contain(roundedPos[hit.B]);
                hitBox.Contain(roundedPos[hit.C]);

                var common = new List<int>(2);
                if (sA.a == sB.a || sA.a == sB.b) add_sorted_unique(common, sA.a);
                if (sA.b == sB.a || sA.b == sB.b) add_sorted_unique(common, sA.b);

                // Intersect sorted lists groupsA and groupsB in O(|groupsA| + |groupsB|).
                int ia = 0, ib = 0;
                while (ia < groupsA.Count && ib < groupsB.Count) {
                    int ga = groupsA[ia], gb = groupsB[ib];
                    if (ga < gb) { ia++; continue; }
                    if (gb < ga) { ib++; continue; }
                    ia++; ib++;
                    int g = ga;
                    int gm = cellMat[g];
                    bool matMatch = false;
                    for (int ci = 0; ci < common.Count; ++ci)
                        if (common[ci] == gm) { matMatch = true; break; }
                    if (!matMatch || cellPieceIds[g].Count == 0)
                        continue;
                    EnsureCellBox(g);
                    if (!boxes_intersect(cellBoxes[g], hitBox))
                        continue;
                    add_sorted_unique(candGroups, g);
                    List<Index2i> sp;
                    if (!candSheetPairs.TryGetValue(g, out sp))
                        candSheetPairs[g] = sp = new List<Index2i>();
                    sp.Add(sA);
                    sp.Add(sB);
                }
            }

            // 2. Also add candidate merged group roots for inverted / zero-volume rounded material shells (B1):
            // only cells whose exact thickness is <= 4 * ulp(cellMaxAbs) are ever absorbed.
            if (invertedMaterials != null && invertedShellBoxes != null && invertedMaterials.Count > 0) {
                for (int imi = 0; imi < invertedMaterials.Count; ++imi) {
                    int m = invertedMaterials[imi];
                    List<int> mGroups;
                    if (!matToGroups.TryGetValue(m, out mGroups))
                        continue;
                    for (int gi = 0; gi < mGroups.Count; ++gi) {
                        int g = mGroups[gi];
                        if (cellPieceIds[g].Count == 0) continue;
                        EnsureCellBox(g);
                        bool hitsInvBox = false;
                        for (int bi = 0; bi < invertedShellBoxes.Count; ++bi) {
                            if (boxes_intersect(cellBoxes[g], invertedShellBoxes[bi])) {
                                hitsInvBox = true;
                                break;
                            }
                        }
                        if (!hitsInvBox) continue;
                        add_sorted_unique(candGroups, g);
                        List<Index2i> sp;
                        if (!candSheetPairs.TryGetValue(g, out sp))
                            candSheetPairs[g] = sp = new List<Index2i>();
                        var cSheets = cellPieceSheet[g];
                        for (int k = 0; k < cSheets.Count; ++k)
                            sp.Add(cSheets[k]);
                    }
                }
            }

            // 3. Also add candidate merged group roots incident to sheets with remaining degenerate triangles or
            // crossing pairs (#2077); only cells whose exact thickness is <= 4 * ulp(cellMaxAbs) are ever absorbed.
            for (int di = 0; di < defectSheetBoxes.Count; ++di) {
                DefectSheetBox dsb = defectSheetBoxes[di];
                long skLong = ((long)dsb.Sheet.a << 32) | (uint)dsb.Sheet.b;
                List<int> sGroups;
                if (!sheetToGroups.TryGetValue(skLong, out sGroups))
                    continue;
                for (int gi = 0; gi < sGroups.Count; ++gi) {
                    int g = sGroups[gi];
                    EnsureCellBox(g);
                    if (!boxes_intersect(cellBoxes[g], dsb.Box))
                        continue;
                    add_sorted_unique(candGroups, g);
                    List<Index2i> sp;
                    if (!candSheetPairs.TryGetValue(g, out sp)) {
                        candSheetPairs[g] = sp = new List<Index2i>();
                        var cSheets = cellPieceSheet[g];
                        for (int k = 0; k < cSheets.Count; ++k)
                            sp.Add(cSheets[k]);
                    }
                }
            }

            bool absorbedAny = false;
            var newCellMat = (int[])cellMat.Clone();
            var absorbedGroups = new bool[numCells];
            var absorbedSet = new HashSet<int>();
            for (int i = 0; i < absorbedList.Count; ++i)
                absorbedSet.Add(absorbedList[i]);

            for (int ci = 0; ci < candGroups.Count; ++ci) {
                int g = candGroups[ci];
                int curMat = newCellMat[g];
                if (curMat < 0) continue;

                // Defer if an adjacent group was already absorbed in this pass so two touching sub-4-ulp cells
                // cannot swap materials in one pass without making progress (#2077).
                bool adjAbsorbed = false;
                var cPieces = cellPieceIds[g];
                for (int k = 0; k < cPieces.Count; ++k) {
                    int pk = cPieces[k];
                    int gf = uf_find(cellGroup, cells.Cell[2 * pk]);
                    int gb = uf_find(cellGroup, cells.Cell[2 * pk + 1]);
                    int otherG = (gf == g) ? gb : gf;
                    if (absorbedGroups[otherG]) {
                        adjAbsorbed = true;
                        break;
                    }
                }
                if (adjAbsorbed)
                    continue;

                // Compute certified exact absorbability for closed region group g.
                EnsureCellBox(g);
                double cellMaxAbs = cellMaxAbsCache[g];
                bool decidedByInterval;
                bool absorbable = compute_cell_exact_volume_and_area(
                    arr, initialPieces, cPieces, cellPieceOutward[g],
                    cellMaxAbs, ForceExactCellVolume, out decidedByInterval);
                if (decidedByInterval)
                    CellVolumeIntervalDecided++;
                else
                    CellVolumeExactFallback++;
                if (!absorbable)
                    continue; // exterior/zero-volume, undecided, or exceeds 4-ulp threshold -> never absorb!

                // Collect N(g): distinct neighbor materials across candidate incident sheets (excluding curMat).
                var nbrMats = new List<int>();
                var sp = candSheetPairs[g];
                for (int k = 0; k < sp.Count; ++k) {
                    if (sp[k].a != curMat) add_sorted_unique(nbrMats, sp[k].a);
                    if (sp[k].b != curMat) add_sorted_unique(nbrMats, sp[k].b);
                }
                if (nbrMats.Count == 0)
                    continue;

                int targetMat = pick_absorption_target(arr, initialPieces, cPieces, cellPieceSheet[g], curMat, nbrMats, cellMaxAbs);
                for (int c = 0; c < numCells; ++c) {
                    if (uf_find(cellGroup, c) != g) continue;
                    newCellMat[c] = targetMat;
                    if (absorbedSet.Add(c))
                        absorbedList.Add(c);
                }
                absorbedGroups[g] = true;
                absorbedAny = true;
            }

            if (!absorbedAny)
                return false;

            // Commit updated cell materials into persistent cellMat and rebuild active kept pieces from initialPieces.
            for (int c = 0; c < numCells; ++c)
                cellMat[c] = newCellMat[c];

            nextKept = new List<KeptPiece>(initialPieces.Count);
            for (int k = 0; k < initialPieces.Count; ++k) {
                int fm = cellMat[cells.Cell[2 * k]];
                int bm = cellMat[cells.Cell[2 * k + 1]];
                if (fm == bm) continue;
                var kp = initialPieces[k];
                if (fm > bm) {
                    int tmp = bm; bm = fm; fm = tmp;
                    kp.Tri = new Index3i(kp.Tri.a, kp.Tri.c, kp.Tri.b);
                    kp.Flipped = !kp.Flipped;
                }
                kp.BackMat = bm;
                kp.FrontMat = fm;
                nextKept.Add(kp);
            }
            return true;
        }

        int pick_absorption_target(ExactMeshArrangement arr, List<KeptPiece> pieces, List<int> cPieces, List<Index2i> cSheets,
            int curMat, List<int> nbrMats, double cellMaxAbs)
        {
            if (Rule == PartitionMaterialRule.LowestIndexWins) {
                for (int i = 0; i < nbrMats.Count; ++i)
                    if (nbrMats[i] > 0) return nbrMats[i];
                return 0;
            }
            if (Rule == PartitionMaterialRule.HighestIndexWins) {
                for (int i = nbrMats.Count - 1; i >= 0; --i)
                    if (nbrMats[i] > 0) return nbrMats[i];
                return 0;
            }
            // ExactOccupancyMask / Custom: largest shared interface area in power-of-two normalized double frame;
            // equal-area ties broken by smallest non-zero material ID (0 only when all neighbors are 0).
            int normShift = (cellMaxAbs > 0 && is_finite(cellMaxAbs)) ? -ExactMeshBoolean.ilogb_pos(cellMaxAbs) : 0;
            var areaByMat = new double[nbrMats.Count];
            var triIds = new List<int>(3) { 0, 0, 0 };
            for (int k = 0; k < cPieces.Count; ++k) {
                Index2i sk = cSheets[k];
                int other = (sk.a == curMat) ? sk.b : sk.a;
                int idx = -1;
                for (int j = 0; j < nbrMats.Count; ++j)
                    if (nbrMats[j] == other) { idx = j; break; }
                if (idx < 0) continue;
                var kp = pieces[cPieces[k]];
                triIds[0] = kp.Tri.a; triIds[1] = kp.Tri.b; triIds[2] = kp.Tri.c;
                Vector3d[] pts = arr.PointsToVectors(triIds);
                Vector3d a = scale_vec_pow2(pts[0], normShift);
                Vector3d b = scale_vec_pow2(pts[1], normShift);
                Vector3d c = scale_vec_pow2(pts[2], normShift);
                areaByMat[idx] += 0.5 * (b - a).Cross(c - a).Length;
            }
            int bestMat = -1;
            double bestArea = -1.0;
            for (int i = 0; i < nbrMats.Count; ++i) {
                int m = nbrMats[i];
                if (m == 0) continue;
                if (bestMat < 0 || areaByMat[i] > bestArea || (areaByMat[i] == bestArea && m < bestMat)) {
                    bestMat = m;
                    bestArea = areaByMat[i];
                }
            }
            return bestMat >= 0 ? bestMat : 0;
        }

        static Vector3d scale_vec_pow2(Vector3d v, int shift)
        {
            if (shift == 0) return v;
            return new Vector3d(
                ExactMeshBoolean.ldexp_exact(v.x, shift),
                ExactMeshBoolean.ldexp_exact(v.y, shift),
                ExactMeshBoolean.ldexp_exact(v.z, shift));
        }

        static SharedThreeWitness[] build_shared_three_witnesses(Vector3d[] pos, List<SharedThreeHit> hits)
        {
            if (hits.Count == 0) return new SharedThreeWitness[0];
            var list = new List<SharedThreeWitness>(hits.Count);
            for (int i = 0; i < hits.Count; ++i) {
                var h = hits[i];
                list.Add(new SharedThreeWitness(pos[h.A], pos[h.B], pos[h.C], h.SheetA, h.SheetB));
            }
            list.Sort((x, y) => {
                int c = compare_sheet_key(x.SheetA, y.SheetA); if (c != 0) return c;
                c = compare_sheet_key(x.SheetB, y.SheetB); if (c != 0) return c;
                c = compare_vec(x.A, y.A); if (c != 0) return c;
                c = compare_vec(x.B, y.B); if (c != 0) return c;
                return compare_vec(x.C, y.C);
            });
            return list.ToArray();
        }

        // the inverted shells' boxes and the pinch boxes (#2205): the regions where thin-cell absorption looks for candidates
        List<AxisAlignedBox3d> defect_shell_boxes()
        {
            var boxes = new List<AxisAlignedBox3d>(lastInvertedShellBoxes.Count + lastPinchBoxes.Count);
            for (int i = 0; i < lastInvertedShellBoxes.Count; ++i) boxes.Add(lastInvertedShellBoxes[i]);
            for (int i = 0; i < lastPinchBoxes.Count; ++i) boxes.Add(lastPinchBoxes[i]);
            return boxes;
        }

        static int compare_vec(Vector3d a, Vector3d b)
        {
            int c = a.x.CompareTo(b.x); if (c != 0) return c;
            c = a.y.CompareTo(b.y); if (c != 0) return c;
            return a.z.CompareTo(b.z);
        }
    }
}
