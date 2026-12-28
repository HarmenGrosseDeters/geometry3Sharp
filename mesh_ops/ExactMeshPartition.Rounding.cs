using System;
using System.Collections.Generic;
using System.Globalization;
using System.Numerics;
using System.Runtime.CompilerServices;
using System.Threading;

namespace g3
{
    // the rounding pipeline: per-sheet simplification, rounding repair and audit
    public sealed partial class ExactMeshPartition
    {
        /// <summary> a repair of one sheet: what went in, and the result </summary>
        internal sealed class SheetRepair
        {
            readonly Vector3d[] points;
            readonly Index3i[] tris;
            readonly bool[] isFixed;
            readonly double maxDisplacement, tolerance;

            public DMesh3 Repaired;
            public bool Clean, OutsideRange, ScaleNotFinite;
            public double MaxLength;

            public SheetRepair(DMesh3 sheet, bool[] isFixed, double maxDisplacement, double tolerance)
            {
                points = new Vector3d[sheet.MaxVertexID];
                for (int v = 0; v < points.Length; ++v) points[v] = sheet.GetVertex(v);
                tris = new Index3i[sheet.MaxTriangleID];
                for (int t = 0; t < tris.Length; ++t) tris[t] = sheet.GetTriangle(t);
                this.isFixed = isFixed;
                this.maxDisplacement = maxDisplacement;
                this.tolerance = tolerance;
            }

            /// <summary> all that a rounding asks the repair for after its run </summary>
            public void Take(MeshRoundingRepair repair, bool clean)
            {
                Repaired = repair.Mesh;
                Clean = clean;
                OutsideRange = repair.OutsideRange;
                ScaleNotFinite = repair.ScaleNotFinite;
                MaxLength = repair.MaxLength;
            }

            public bool IsFor(DMesh3 sheet, bool[] nowFixed, double displacement, double absolute)
            {
                if (sheet.MaxVertexID != points.Length || sheet.MaxTriangleID != tris.Length || nowFixed.Length != isFixed.Length
                    || displacement != maxDisplacement || absolute != tolerance) return false;
                for (int v = 0; v < points.Length; ++v)
                    if (!(sheet.GetVertex(v) == points[v])) return false;
                for (int v = 0; v < isFixed.Length; ++v)
                    if (nowFixed[v] != isFixed[v]) return false;
                for (int t = 0; t < tris.Length; ++t) {
                    Index3i a = sheet.GetTriangle(t), b = tris[t];
                    if (a.a != b.a || a.b != b.b || a.c != b.c) return false;
                }
                return true;
            }
        }

        /// <summary>
        /// The repairs of the sheets in the last rounding, in their order. The repair depends on nothing but its input, so the next rounding takes the result of
        /// a sheet that comes again as it was. Both go through the sheets in the same order, with few put in or left out.
        /// </summary>
        internal sealed class SheetRepairs
        {
            // how far a sheet can have moved in the order
            const int Reach = 64;

            List<SheetRepair> before = new List<SheetRepair>(), now = new List<SheetRepair>();
            int next;

            public int Reused;

            public void Start(bool forgetAll = false)
            {
                before = forgetAll ? new List<SheetRepair>() : now;
                now = new List<SheetRepair>();
                next = 0;
            }

            public SheetRepair Find(DMesh3 sheet, bool[] isFixed, double maxDisplacement, double tolerance)
            {
                for (int i = next; i < before.Count && i < next + Reach; ++i) {
                    if (!before[i].IsFor(sheet, isFixed, maxDisplacement, tolerance)) continue;
                    next = i + 1;
                    ++Reused;
                    now.Add(before[i]);
                    return before[i];
                }
                return null;
            }

            public void Add(SheetRepair repair) { now.Add(repair); }
        }

        // The triangles of a repaired sheet with the vertices of the complex. The sheet has a copy of a contact vertex for each of its fans there, and the repair can
        // join two copies by an edge. They are one vertex again here, so the triangles at that edge have no area and no boundary, and they go.
        internal static void add_sheet(DMesh3 mesh, int[] toFinal, int sheet, TriangleProvenance[] prov, List<Index3i> tris, List<int> sheets, List<TriangleProvenance> provs)
        {
            for (int tid = 0; tid < mesh.MaxTriangleID; ++tid) {
                if (!mesh.IsTriangle(tid)) continue;
                Index3i t = mesh.GetTriangle(tid);
                t = new Index3i(toFinal[t.a], toFinal[t.b], toFinal[t.c]);
                if (t.a == t.b || t.b == t.c || t.c == t.a) continue;
                tris.Add(t);
                sheets.Add(sheet);
                if (prov != null) provs.Add(prov[tid]);
            }
        }

        // Per-sheet simplification, Stage 1 manifold split + MeshRoundingRepair, global exact audit, and Stage 2 Policy R2.
        bool run_rounding_pipeline(
            ExactMeshArrangement arr,
            List<KeptPiece> keptPieces,
            out List<Index2i> sheetKeys,
            out Vector3d[] outPos,
            out Index3i[] outTris,
            out int[] outSheets,
            out TriangleProvenance[] outProv,
            out bool isClean,
            out List<SharedThreeHit> sharedThreeHits,
            out double maxBound)
        {
            sheetKeys = new List<Index2i>();
            outPos = new Vector3d[0];
            outTris = new Index3i[0];
            outSheets = new int[0];
            outProv = null;
            isClean = false;
            sharedThreeHits = new List<SharedThreeHit>();
            maxBound = 0;
            lastStage1FailureReason = null;
            floorViolated = false;
            r2FloorDiag = null;
            lastInvertedMaterials = new List<int>();
            lastInvertedShellBoxes = new List<AxisAlignedBox3d>();
            lastPinchBoxes = new List<AxisAlignedBox3d>();
            lastTouchingCandidateMaterials = new List<int>();
            lastTouchingCandidateBoxes = new List<AxisAlignedBox3d>();
            lastExactPtBound = null;
            lastDefectSheetBoxes = new List<DefectSheetBox>();
            lastEscSnap = null;
            lastSpots = null;
            sheetRepairs.Start(WithoutSheetReuseForTest);

            // Group kept pieces by sorted (BackMat, FrontMat) sheet keys.
            var sheetKeyMap = new Dictionary<long, int>(EdgeKeyComparer.Instance);
            for (int i = 0; i < keptPieces.Count; ++i) {
                long key = ((long)keptPieces[i].BackMat << 32) | (uint)keptPieces[i].FrontMat;
                if (!sheetKeyMap.ContainsKey(key)) {
                    sheetKeyMap[key] = 0;
                    sheetKeys.Add(new Index2i(keptPieces[i].BackMat, keptPieces[i].FrontMat));
                }
            }
            sheetKeys.Sort((a, b) => {
                int c = a.a.CompareTo(b.a);
                return c != 0 ? c : a.b.CompareTo(b.b);
            });
            for (int s = 0; s < sheetKeys.Count; ++s)
                sheetKeyMap[((long)sheetKeys[s].a << 32) | (uint)sheetKeys[s].b] = s;

            int numSheets = sheetKeys.Count;
            var sheetExactTris = new List<Index3i>[numSheets];
            var sheetSources = new List<int>[numSheets];
            var sheetFlipped = new List<bool>[numSheets];
            for (int s = 0; s < numSheets; ++s) {
                sheetExactTris[s] = new List<Index3i>();
                sheetSources[s] = new List<int>();
                sheetFlipped[s] = new List<bool>();
            }
            for (int i = 0; i < keptPieces.Count; ++i) {
                var kp = keptPieces[i];
                int s = sheetKeyMap[((long)kp.BackMat << 32) | (uint)kp.FrontMat];
                sheetExactTris[s].Add(kp.Tri);
                sheetSources[s].Add(kp.SourceArrTri);
                sheetFlipped[s].Add(kp.Flipped);
            }

            // Per-sheet exact planar simplification (§3.2 step 6).
            // Pin both original input vertices and any exact point shared across >= 2 sheets (including 0D pinch contacts)
            // so per-sheet simplification can never delete a shared vertex and introduce a T-junction.
            if (SimplifyFlatRegions) {
                int nExactPts = arr.PointCount;
                var keepPt = new bool[nExactPts];
                var ptFirstSheet = new int[nExactPts];
                for (int p = 0; p < nExactPts; ++p) {
                    keepPt[p] = arr.KindOf(p) == ExactMeshArrangement.PointKind.Input;
                    ptFirstSheet[p] = -1;
                }
                for (int s = 0; s < numSheets; ++s) {
                    var tris = sheetExactTris[s];
                    for (int i = 0; i < tris.Count; ++i) {
                        Index3i t = tris[i];
                        mark_vert_sheet(ptFirstSheet, keepPt, t.a, s);
                        mark_vert_sheet(ptFirstSheet, keepPt, t.b, s);
                        mark_vert_sheet(ptFirstSheet, keepPt, t.c, s);
                    }
                }
                for (int s = 0; s < numSheets; ++s) {
                    if (Cancellation.IsCancellationRequested)
                        return cancelled();
                    var simplify = new ExactPlanarSimplify(arr, sheetExactTris[s], sheetSources[s], sheetFlipped[s]);
                    if (TrackFaceProvenance) {
                        simplify.EnablePreserveSources();
                        simplify.Run(keepPt);
                        sheetExactTris[s] = simplify.Result(out sheetSources[s], out sheetFlipped[s]);
                    } else {
                        simplify.Run(keepPt);
                        sheetExactTris[s] = simplify.Result();
                    }
                }
            }

            // Collect all distinct exact arrangement point IDs used across all sheets and order canonically by ComparePoints.
            var usedPts = new List<int>();
            var usedSet = new HashSet<int>();
            for (int s = 0; s < numSheets; ++s) {
                var tris = sheetExactTris[s];
                for (int i = 0; i < tris.Count; ++i) {
                    Index3i t = tris[i];
                    if (usedSet.Add(t.a)) usedPts.Add(t.a);
                    if (usedSet.Add(t.b)) usedPts.Add(t.b);
                    if (usedSet.Add(t.c)) usedPts.Add(t.c);
                }
            }
            usedPts.Sort((a, b) => arr.ComparePoints(a, b));
            int nGlobal = usedPts.Count;
            var exactToGlobal = new Dictionary<int, int>(nGlobal);
            for (int g = 0; g < nGlobal; ++g)
                exactToGlobal[usedPts[g]] = g;

            Vector3d[] origPos = arr.PointsToVectors(usedPts);

            // Remap per-sheet triangles to canonical global vertex IDs and mark seam/junction vertices.
            var sheetGlobalTris = new List<Index3i>[numSheets];
            var vertSheetFirst = new int[nGlobal];
            var isSeam = new bool[nGlobal];
            for (int g = 0; g < nGlobal; ++g)
                vertSheetFirst[g] = -1;

            for (int s = 0; s < numSheets; ++s) {
                var srcTris = sheetExactTris[s];
                var gTris = new List<Index3i>(srcTris.Count);
                for (int i = 0; i < srcTris.Count; ++i) {
                    Index3i t = srcTris[i];
                    int ga = exactToGlobal[t.a], gb = exactToGlobal[t.b], gc = exactToGlobal[t.c];
                    gTris.Add(new Index3i(ga, gb, gc));
                    mark_vert_sheet(vertSheetFirst, isSeam, ga, s);
                    mark_vert_sheet(vertSheetFirst, isSeam, gb, s);
                    mark_vert_sheet(vertSheetFirst, isSeam, gc, s);
                }
                // Any open boundary edge (count == 1) or self-contact non-manifold edge (count > 2) marks its endpoints as seam vertices.
                long[] eKeys;
                int[] eTris;
                ExactMeshEdgeGroups.GroupEdges(gTris.Count, (ti) => gTris[ti], out eKeys, out eTris);
                for (int g0 = 0, g1; g0 < eKeys.Length; g0 = g1) {
                    long key = eKeys[g0];
                    g1 = g0 + 1;
                    while (g1 < eKeys.Length && eKeys[g1] == key) g1++;
                    if (g1 - g0 != 2) {
                        int u = (int)(key >> 32), v = (int)(key & 0xFFFFFFFFL);
                        isSeam[u] = true;
                        isSeam[v] = true;
                    }
                }
                sheetGlobalTris[s] = gTris;
            }

            // Compute connected components of the whole complex for per-component compDiag and compMaxAbs (§3.3 reqs 2 & 4).
            var compParent = new int[nGlobal];
            for (int g = 0; g < nGlobal; ++g) compParent[g] = g;
            for (int s = 0; s < numSheets; ++s) {
                var gTris = sheetGlobalTris[s];
                for (int i = 0; i < gTris.Count; ++i) {
                    Index3i t = gTris[i];
                    uf_union(compParent, t.a, t.b);
                    uf_union(compParent, t.a, t.c);
                }
            }
            var rootToComp = new int[nGlobal];
            for (int g = 0; g < nGlobal; ++g) rootToComp[g] = -1;
            var vertComp = new int[nGlobal];
            int numComps = 0;
            for (int g = 0; g < nGlobal; ++g) {
                int r = uf_find(compParent, g);
                if (rootToComp[r] < 0) rootToComp[r] = numComps++;
                vertComp[g] = rootToComp[r];
            }
            var compBox = new AxisAlignedBox3d[numComps];
            var compMaxAbs = new double[numComps];
            for (int c = 0; c < numComps; ++c)
                compBox[c] = AxisAlignedBox3d.Empty;
            for (int g = 0; g < nGlobal; ++g) {
                int c = vertComp[g];
                Vector3d p = origPos[g];
                compBox[c].Contain(p);
                double ma = MathUtil.MaxExact(Math.Abs(p.x), MathUtil.MaxExact(Math.Abs(p.y), Math.Abs(p.z)));
                if (ma > compMaxAbs[c]) compMaxAbs[c] = ma;
            }
            // Compute per-component bounding boxes, compMaxAbs, compDiag, and per-point D2 bounds (§3.3 reqs 2 & 4).
            var compDiag = new double[numComps];
            var compD2 = new double[numComps];
            for (int c = 0; c < numComps; ++c) {
                double d = box_diag(compBox[c]);
                compDiag[c] = d;
                double rel = is_finite(d) ? RoundingMaxDisplacement * d : 0.0;
                double d2 = MathUtil.MaxExact(rel, 256.0 * ulp_exact(compMaxAbs[c]));
                compD2[c] = d2;
                if (d2 > maxBound) maxBound = d2;
            }
            double[] sheetFloor = null;
            double[] areaDiag = AreaUnionMaterials == null ? compDiag
                : area_floor_diags(origPos, sheetGlobalTris, sheetKeys, vertComp, compDiag, AreaUnionMaterials, out sheetFloor);
            lastExactPtBound = new Dictionary<int, double>(nGlobal);
            for (int g = 0; g < nGlobal; ++g)
                lastExactPtBound[usedPts[g]] = compD2[vertComp[g]];

            // Build flat global triangle / vertex arrays (with Stage 1 per-sheet repair when SafeRounding == true).
            var workPosList = new List<Vector3d>(nGlobal);
            var origPosList = new List<Vector3d>(nGlobal);
            var vertCompList = new List<int>(nGlobal);
            var isSeamList = new List<bool>(nGlobal);
            for (int g = 0; g < nGlobal; ++g) {
                workPosList.Add(origPos[g]);
                origPosList.Add(origPos[g]);
                vertCompList.Add(vertComp[g]);
                isSeamList.Add(isSeam[g]);
            }
            var allTris = new List<Index3i>();
            var allSheets = new List<int>();
            var allProv = TrackFaceProvenance ? new List<TriangleProvenance>() : null;

            var phaseLapMs = new Dictionary<string, long>();
            var phaseLapBytes = new Dictionary<string, long>();
            var stageClock = new PhaseClock(phaseLapMs, phaseLapBytes);

            if (!SafeRounding) {
                for (int s = 0; s < numSheets; ++s) {
                    var gTris = sheetGlobalTris[s];
                    for (int i = 0; i < gTris.Count; ++i) {
                        allTris.Add(gTris[i]);
                        allSheets.Add(s);
                        if (TrackFaceProvenance)
                            allProv.Add(provenance_of(arr, sheetSources[s][i], sheetFlipped[s][i]));
                    }
                }
            } else {
                // Stage 1: Per-(sheet, component) manifold decomposition + MeshRoundingRepair with FixedHard = true (§3.3 req 2).
                var sheetComps = new List<int>();
                var compSlot = new int[numComps];
                for (int c = 0; c < numComps; ++c) compSlot[c] = -1;
                for (int s = 0; s < numSheets; ++s) {
                    if (Cancellation.IsCancellationRequested)
                        return cancelled();

                    var gTris = sheetGlobalTris[s];
                    if (gTris.Count == 0)
                        continue;

                    sheetComps.Clear();
                    for (int i = 0; i < gTris.Count; ++i) {
                        int c = vertComp[gTris[i].a];
                        if (compSlot[c] < 0) {
                            compSlot[c] = sheetComps.Count;
                            sheetComps.Add(c);
                        }
                    }
                    bool splitByComp = sheetComps.Count > 1;
                    List<Index3i>[] bucketExact = null;
                    List<Index3i>[] bucketGlobal = null;
                    List<int>[] bucketSrc = null;
                    if (splitByComp) {
                        int kComps = sheetComps.Count;
                        bucketExact = new List<Index3i>[kComps];
                        bucketGlobal = new List<Index3i>[kComps];
                        bucketSrc = new List<int>[kComps];
                        for (int ci = 0; ci < kComps; ++ci) {
                            bucketExact[ci] = new List<Index3i>();
                            bucketGlobal[ci] = new List<Index3i>();
                            bucketSrc[ci] = new List<int>();
                        }
                        var fullExact = sheetExactTris[s];
                        for (int i = 0; i < gTris.Count; ++i) {
                            int slot = compSlot[vertComp[gTris[i].a]];
                            bucketExact[slot].Add(fullExact[i]);
                            bucketGlobal[slot].Add(gTris[i]);
                            bucketSrc[slot].Add(i);
                        }
                    }
                    for (int ci = 0; ci < sheetComps.Count; ++ci)
                        compSlot[sheetComps[ci]] = -1;

                    bool sheetHadUnclean = false;
                    for (int ci = 0; ci < sheetComps.Count; ++ci) {
                        int compId = sheetComps[ci];
                        List<Index3i> subExactTris = splitByComp ? bucketExact[ci] : sheetExactTris[s];
                        List<Index3i> subGlobalTris = splitByComp ? bucketGlobal[ci] : gTris;
                        List<int> subSrcIdx = splitByComp ? bucketSrc[ci] : null;

                        DMesh3 sheetMesh = build_manifold_sheet_mesh(
                            arr, subExactTris, subGlobalTris, origPos, isSeam,
                            out List<int> localToGlobal, out bool[] localFixed, out int[] localTriToInputIdx);

                        // Compute sub-sheet's largest connected component diagonal for Stage 1 relative-term alignment.
                        double sheetDiag = largest_component_diag(sheetMesh);
                        double cDiag = compDiag[compId];

                        Index3i[] beforeTris = null;
                        TriangleProvenance[] beforeProv = null;
                        int maxSheetT = sheetMesh.MaxTriangleID;
                        if (TrackFaceProvenance) {
                            beforeTris = new Index3i[maxSheetT];
                            beforeProv = new TriangleProvenance[maxSheetT];
                            for (int tid = 0; tid < maxSheetT; ++tid) {
                                beforeTris[tid] = new Index3i(-1, -1, -1);
                                beforeProv[tid] = TriangleProvenance.None;
                            }
                            for (int tid = 0; tid < maxSheetT; ++tid) {
                                if (!sheetMesh.IsTriangle(tid)) continue;
                                beforeTris[tid] = sheetMesh.GetTriangle(tid);
                                int localIdx = localTriToInputIdx[tid];
                                int srcIdx = splitByComp ? subSrcIdx[localIdx] : localIdx;
                                beforeProv[tid] = provenance_of(arr, sheetSources[s][srcIdx], sheetFlipped[s][srcIdx]);
                            }
                        }

                        bool[] fixedArr = localFixed;
                        var repair = new MeshRoundingRepair(sheetMesh) {
                            SharedPositionsTouch = true,
                            FixedHard = true,
                            FixedVertexF = (lv) => lv >= 0 && lv < fixedArr.Length && fixedArr[lv],
                            UlpFactor = 256
                        };
                        if (RoundingMaxDisplacement == 0 || cDiag == 0) {
                            repair.MaxDisplacement = 0;
                            repair.AbsoluteTolerance = 0;
                        } else if (sheetDiag > 0 && is_finite(cDiag)) {
                            double scaledDisp = RoundingMaxDisplacement * (cDiag / sheetDiag);
                            if (is_finite(scaledDisp)) {
                                repair.MaxDisplacement = scaledDisp;
                                repair.AbsoluteTolerance = 0;
                            } else {
                                repair.MaxDisplacement = 0;
                                repair.AbsoluteTolerance = RoundingMaxDisplacement * cDiag;
                            }
                        } else {
                            repair.MaxDisplacement = 0;
                            repair.AbsoluteTolerance = is_finite(cDiag) ? RoundingMaxDisplacement * cDiag : 0;
                        }
                        // (after an absorption of thin cells most sheets come again as they were)
                        SheetRepair done = sheetRepairs.Find(sheetMesh, localFixed, repair.MaxDisplacement, repair.AbsoluteTolerance);
                        if (done == null) {
                            done = new SheetRepair(sheetMesh, localFixed, repair.MaxDisplacement, repair.AbsoluteTolerance);
                            bool sheetClean = repair.Apply() || repair.IsClean;
                            if (Cancellation.IsCancellationRequested)
                                return cancelled();
                            done.Take(repair, sheetClean);
                            sheetRepairs.Add(done);
                        }
                        sheetMesh = done.Repaired;
                        if (done.OutsideRange) {
                            lastStage1FailureReason = "Stage 1 MeshRoundingRepair did not run: coordinates outside supported range [2^-200, 2^200]";
                            Counts["partition_outside_range"] = 1;
                        } else if (done.ScaleNotFinite) {
                            lastStage1FailureReason = "Stage 1 MeshRoundingRepair did not run: non-finite component scale";
                            Counts["partition_scale_not_finite"] = 1;
                        } else if (!done.Clean) {
                            sheetHadUnclean = true;
                        }

                        TriangleProvenance[] sheetProv = null;
                        if (TrackFaceProvenance)
                            sheetProv = ExactMeshBoolean.RederiveProvenance(sheetMesh, Inputs, beforeTris, beforeProv, done.MaxLength);

                        // Map repaired local vertices back to global vertex IDs (seam vertices keep exact shared globalVid;
                        // interior vertices update workPosList or append newly created vertices from Stage 1 splits).
                        var localToFinal = new int[sheetMesh.MaxVertexID];
                        for (int lv = 0; lv < localToFinal.Length; ++lv)
                            localToFinal[lv] = -1;

                        int afterMaxT = sheetMesh.MaxTriangleID;
                        for (int tid = 0; tid < afterMaxT; ++tid) {
                            if (!sheetMesh.IsTriangle(tid)) continue;
                            Index3i t = sheetMesh.GetTriangle(tid);
                            for (int k = 0; k < 3; ++k) {
                                int lv = k == 0 ? t.a : (k == 1 ? t.b : t.c);
                                if (localToFinal[lv] >= 0) continue;
                                Vector3d pos = sheetMesh.GetVertex(lv);
                                if (lv < localToGlobal.Count && localToGlobal[lv] >= 0) {
                                    int gv = localToGlobal[lv];
                                    if (lv < fixedArr.Length && fixedArr[lv]) {
                                        // Fixed seam vertex: stays shared across all incident sheets.
                                        localToFinal[lv] = gv;
                                    } else {
                                        // Strictly interior vertex of sheet s: update its position in place.
                                        workPosList[gv] = pos;
                                        localToFinal[lv] = gv;
                                    }
                                } else {
                                    // New interior vertex inserted by MeshRoundingRepair inside (sheet s, compId).
                                    int ngv = workPosList.Count;
                                    workPosList.Add(pos);
                                    origPosList.Add(pos);
                                    vertCompList.Add(compId);
                                    isSeamList.Add(false);
                                    localToFinal[lv] = ngv;
                                }
                            }
                        }
                        add_sheet(sheetMesh, localToFinal, s, sheetProv, allTris, allSheets, allProv);
                    }
                    if (sheetHadUnclean && (lastStage1FailureReason is null))
                        Counts["partition_stage1_unclean_sheets"] = Counts.TryGetValue("partition_stage1_unclean_sheets", out long curUnclean) ? curUnclean + 1 : 1;
                }
            }
            stageClock.Lap("stage1");
            add_phase_ms("stage1", phaseLapMs["stage1"]);

            Vector3d[] workPos = workPosList.ToArray();
            Vector3d[] baseOrigPos = origPosList.ToArray();
            int[] vComp = vertCompList.ToArray();
            Index3i[] trisArr = allTris.ToArray();
            int[] sheetsArr = allSheets.ToArray();
            TriangleProvenance[] provArr = TrackFaceProvenance ? allProv.ToArray() : null;

            // Global Exact Audit (§3.3 req 3).
            // (#3219: kept for the retry below, only where a floor differs from the component's)
            bool floorRaised = false;
            for (int c = 0; c < numComps; ++c) floorRaised |= areaDiag[c] > compDiag[c];
            Vector3d[] stage1Pos = floorRaised && SafeRounding ? (Vector3d[])workPos.Clone() : null;
            Index3i[] stage1Tris = stage1Pos != null ? (Index3i[])trisArr.Clone() : null;
            int[] stage1Sheets = stage1Pos != null ? (int[])sheetsArr.Clone() : null;
            TriangleProvenance[] stage1Prov = stage1Pos != null && provArr != null ? (TriangleProvenance[])provArr.Clone() : null;
            List<int> degenTris;
            List<Index2i> crossingPairs;
            audit_global(workPos, trisArr, sheetsArr, sheetKeys, vComp, compDiag, crossingMemory, out degenTris, out crossingPairs, out sharedThreeHits);
            stageClock.Lap("audit");
            add_phase_ms("audit", phaseLapMs["audit"]);
            // If Stage 1 could not run (OutsideRange / ScaleNotFinite), never report clean or run Policy R2 on out-of-range coordinates.
            if (!(lastStage1FailureReason is null)) {
                outPos = workPos;
                outTris = trisArr;
                outSheets = sheetsArr;
                outProv = provArr;
                isClean = false;
                return true;
            }

            // Stage 2: Policy R2 coupled seam-vertex moves + coupled junction-edge collapse (§3.3 req 4).
            // (#2205: its merge classes, survivor id -> the ids merged into it; null when it does not run)
            List<int>[] r2Merged = null;
            if (SafeRounding && (degenTris.Count > 0 || crossingPairs.Count > 0)) {
                run_policy_r2(workPos, baseOrigPos, vComp, compMaxAbs, compDiag,
                    ref trisArr, ref sheetsArr, ref provArr, sheetKeys,
                    ref degenTris, ref crossingPairs, ref sharedThreeHits);
                r2Merged = r2MergedVerts;
                r2MergedVerts = null;
                stageClock.Lap("policy_r2");
                add_phase_ms("policy_r2", phaseLapMs["policy_r2"]);
                if (Cancellation.IsCancellationRequested)
                    return cancelled();
            }

            // #3219: no defect by the component floors but a triangle below the floor of an extracted mesh (several components): run
            // Stage 2 once more with that floor. Only such results change (one that the orientation audit below rejects too, which was
            // not clean anyway). The retry replaces the first result only if it passes every audit, the orientation audit included, and
            // meets the per-sheet floor; else the first result stays and RoundingClean says that it is not clean.
            if (sheetFloor != null && degenTris.Count == 0 && crossingPairs.Count == 0 && sharedThreeHits.Count == 0
                && below_area_floor(workPos, trisArr, sheetsArr, vComp, compDiag, sheetFloor)) {
                floorViolated = true;
                if (stage1Pos != null) {
                    audit_global(stage1Pos, stage1Tris, stage1Sheets, sheetKeys, vComp, areaDiag, crossingMemory,
                        out List<int> retryDegen, out List<Index2i> retryCrossing, out List<SharedThreeHit> retryShared);
                    Index3i[] retryTris = stage1Tris;
                    int[] retrySheets = stage1Sheets;
                    TriangleProvenance[] retryProv = stage1Prov;
                    r2FloorDiag = areaDiag;
                    run_policy_r2(stage1Pos, baseOrigPos, vComp, compMaxAbs, compDiag,
                        ref retryTris, ref retrySheets, ref retryProv, sheetKeys,
                        ref retryDegen, ref retryCrossing, ref retryShared);
                    r2FloorDiag = null;
                    List<int>[] retryMerged = r2MergedVerts;
                    r2MergedVerts = null;
                    stageClock.Lap("policy_r2");
                    add_phase_ms("policy_r2", phaseLapMs["policy_r2"]);
                    if (Cancellation.IsCancellationRequested)
                        return cancelled();
                    // (judged by the component floors and the per-sheet floor, not by the component floors that Policy R2 worked with:
                    // those are stricter for a sheet that is in no large mesh)
                    audit_global(stage1Pos, retryTris, retrySheets, sheetKeys, vComp, compDiag, crossingMemory,
                        out retryDegen, out retryCrossing, out retryShared);
                    if (retryDegen.Count == 0 && retryCrossing.Count == 0 && retryShared.Count == 0
                        && !below_area_floor(stage1Pos, retryTris, retrySheets, vComp, compDiag, sheetFloor)) {
                        ExactComplexFans retryFans = ExactComplexFans.OfSheets(arr, usedPts, sheetGlobalTris, sheetKeys);
                        retryFans.Merged = retryMerged;
                        audit_rounded_orientations(stage1Pos, retryTris, retrySheets, sheetKeys, retryFans,
                            out List<int> retryInverted, out _, out _, out _, out _);
                        if (retryInverted.Count == 0) {
                            workPos = stage1Pos;
                            trisArr = retryTris;
                            sheetsArr = retrySheets;
                            provArr = retryProv;
                            sharedThreeHits = retryShared;
                            r2Merged = retryMerged;
                            floorViolated = false;
                        }
                    }
                }
            }

            // Exact post-rounding orientation audit (B1) on the final rounded coordinates.
            // (#2205: the exact complex is the one before Stage 1, with SafeRounding = false the same complex, so no pinch is made there)
            ExactComplexFans exactFans = null;
            if (SafeRounding) {
                exactFans = ExactComplexFans.OfSheets(arr, usedPts, sheetGlobalTris, sheetKeys);
                exactFans.Merged = r2Merged;
            }
            var places = new List<(int[] Vertices, bool Shell)>();
            audit_rounded_orientations(workPos, trisArr, sheetsArr, sheetKeys, exactFans,
                out lastInvertedMaterials, out lastInvertedShellBoxes,
                out lastTouchingCandidateMaterials, out lastTouchingCandidateBoxes, out lastPinchBoxes, places);
            stageClock.Lap("audit");
            add_phase_ms("audit", phaseLapMs["audit"]);

            // Collect sheet keys + bounding boxes for remaining degenerate triangles and crossing pairs (#2077).
            // Guarded by SafeRounding so SafeRounding=false never triggers Step 3 defect-sheet absorption even if
            // shared=3 or inverted shells also enter try_absorb_thin_defect_cells.
            if (SafeRounding) {
                for (int i = 0; i < degenTris.Count; ++i)
                    add_defect_tri_box(lastDefectSheetBoxes, sheetKeys, sheetsArr, trisArr, workPos, degenTris[i]);
                for (int i = 0; i < crossingPairs.Count; ++i) {
                    Index2i cp = crossingPairs[i];
                    add_defect_tri_box(lastDefectSheetBoxes, sheetKeys, sheetsArr, trisArr, workPos, cp.a);
                    add_defect_tri_box(lastDefectSheetBoxes, sheetKeys, sheetsArr, trisArr, workPos, cp.b);
                }
            }

            outPos = workPos;
            outTris = trisArr;
            outSheets = sheetsArr;
            outProv = provArr;
            isClean = degenTris.Count == 0 && crossingPairs.Count == 0 && sharedThreeHits.Count == 0 && lastInvertedMaterials.Count == 0;
            if (lastTouchingCandidateBoxes.Count > 0)
                Counts["partition_touching_cavities"] = lastTouchingCandidateBoxes.Count;
            // (#4397: a clean result whose rounding made a contact along a side gets the last step too)
            List<(int[] Vertices, bool Shell)> sides = isClean && exactFans != null ? exactFans.AllSidesMade(trisArr, sheetsArr, sheetKeys) : null;
            bool onlySides = sides != null && sides.Count > 0;
            if ((!isClean || onlySides) && SafeRounding && EnableCoupledEscalation && (lastStage1FailureReason is null)) {
                if (!isClean) lastEscSnap = new RoundingSheetSnapshot {
                    SheetKeys = sheetKeys,
                    SheetExactTris = sheetExactTris,
                    SheetGlobalTris = sheetGlobalTris,
                    SheetSources = sheetSources,
                    SheetFlipped = sheetFlipped,
                    OrigPos = origPos,
                    VertComp = vertComp,
                    CompMaxAbs = compMaxAbs,
                    CompDiag = compDiag,
                    AreaDiag = areaDiag,
                    SheetFloor = sheetFloor
                };
                lastSpots = new TinySpots {
                    Owner = this, Pos = workPos, OrigPos = baseOrigPos, VComp = vComp, CompMaxAbs = compMaxAbs, CompDiag = compDiag, SheetFloor = sheetFloor,
                    Fans = exactFans, Tris = trisArr, Sheets = sheetsArr, Prov = provArr, SheetKeys = sheetKeys, OnlySides = onlySides,
                    WithoutMoreStepsForTest = WithoutMoreStepsForTest,
                    Degenerate = degenTris, Crossing = crossingPairs, Double = sharedThreeHits, Places = onlySides ? sides : places
                };
            }
            return true;
        }

        static void add_defect_tri_box(List<DefectSheetBox> list, List<Index2i> sheetKeys, int[] sheets, Index3i[] tris, Vector3d[] pos, int ti)
        {
            Index3i t = tris[ti];
            var box = new AxisAlignedBox3d(pos[t.a]);
            box.Contain(pos[t.b]);
            box.Contain(pos[t.c]);
            list.Add(new DefectSheetBox { Sheet = sheetKeys[sheets[ti]], Box = box });
        }
    }
}
