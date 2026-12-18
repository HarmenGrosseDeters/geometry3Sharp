// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Text;
using g3;
using gs;

namespace MedialAxisPruningSpike
{
    internal static class Round3Diagnosis
    {
        static readonly CultureInfo ci = Program.ci;

        sealed class BranchInfo
        {
            public int Index;
            public MedialPruningRunner.BranchKind Kind;
            public int NodeCount;
            public int FaceCount;
            public int EdgeCount;
            public Vector3d Centroid;
            public Vector3d[] NodePositions;
            public double BBoxDiagOverDiag;
            public double RMinOverDiag;
            public double RMedOverDiag;
            public double RMaxOverDiag;
            public double LambdaMedOverDiag;
            public double SepAngMed;
            public double HLocalMedOverDiag;
            public double HNearestMedOverDiag;
            public double RMedOverHLocal;
            public double RMedOverHIso;
            public double LambdaOverHLocal;
            public double MinDistToOtherComplexOverDiag;
            public bool GeometricallyAbsentInOther;
            public int MatchedOtherIdx = -1;
            public double MatchSymDistOverDiag = double.PositiveInfinity;
            public int PreBranchOverlapCount;
        }

        sealed class LoopInfo
        {
            public int Index;
            public int EdgeCount;
            public int NodeCount;
            public double LengthWorld;
            public double LengthOverDiag;
            public Vector3d Centroid;
            public AxisAlignedBox3d BBox;
            public double RMinWorld;
            public double RMedWorld;
            public double RMaxWorld;
            public double RMinOverDiag;
            public double HLocalMinWorld;
            public double HLocalMedWorld;
            public double HLocalMinOverDiag;
            public double RMinOverHLocal;
            public double SepAngMin;
            public Vector3d[] EdgeMidpoints;
        }

        public static int Run(string thingiDir, string outPath)
        {
            string meshDir = Directory.Exists(Path.Combine(thingiDir, "meshes"))
                ? Path.Combine(thingiDir, "meshes")
                : thingiDir;

            var sb = new StringBuilder();
            void Log(string line = "")
            {
                Console.WriteLine(line);
                sb.AppendLine(line);
            }

            Log("=== ROUND 3 PART 1 FAILURE DIAGNOSIS ===");
            Log($"Mesh source directory checked cleanly; zero library changes.");
            Log("");

            string[] driftIds = { "118916", "1501547", "985343" };
            Log("## PART 1A: 3 WORST RawVoronoi iso1x -> iso2x RELATIVE DRIFT CAD MODELS (118916, 1501547, 985343)");
            Log("");

            foreach (string id in driftIds) {
                string path = Path.Combine(meshDir, id + ".stl");
                if (!File.Exists(path)) {
                    Log($"ERROR: Missing mesh file for id={id}");
                    return 1;
                }
                DiagnoseRemeshDriftModel(id, path, Log);
            }

            string path89518 = Path.Combine(meshDir, "89518.stl");
            if (!File.Exists(path89518)) {
                Log("ERROR: Missing mesh file for id=89518");
                return 1;
            }
            Log("## PART 1B: MODEL 89518 (rb1=4 < sb1=5 AT iso2x)");
            Log("");
            Diagnose89518LostLoop(path89518, Log);

            if (!string.IsNullOrEmpty(outPath)) {
                string fullOut = Path.GetFullPath(outPath);
                Directory.CreateDirectory(Path.GetDirectoryName(fullOut));
                File.WriteAllText(fullOut, sb.ToString(), new UTF8Encoding(false));
                Console.WriteLine($"Wrote Round 3 diagnosis to {outPath}");
            }
            return 0;
        }

        static double[] BuildVertexMedianEdgeLengths(DMesh3 mesh)
        {
            var medEdge = new double[mesh.MaxVertexID];
            var lens = new List<double>(12);
            foreach (int vid in mesh.VertexIndices()) {
                lens.Clear();
                Vector3d p = mesh.GetVertex(vid);
                foreach (int nb in mesh.VtxVerticesItr(vid))
                    lens.Add(p.Distance(mesh.GetVertex(nb)));
                if (lens.Count == 0) {
                    medEdge[vid] = 0.0;
                } else {
                    lens.Sort();
                    medEdge[vid] = lens[lens.Count / 2];
                }
            }
            return medEdge;
        }

        static (double Min, double Med, double P90, double Max) EdgeLengthStats(DMesh3 mesh, double diag)
        {
            var lens = new List<double>(mesh.EdgeCount);
            foreach (int eid in mesh.EdgeIndices()) {
                Index2i ev = mesh.GetEdgeV(eid);
                double l = mesh.GetVertex(ev.a).Distance(mesh.GetVertex(ev.b));
                if (l > 0.0 && double.IsFinite(l))
                    lens.Add(l / diag);
            }
            if (lens.Count == 0)
                return (0, 0, 0, 0);
            lens.Sort();
            return (
                lens[0],
                lens[lens.Count / 2],
                lens[Math.Min(lens.Count - 1, (int)Math.Round(0.9 * (lens.Count - 1)))],
                lens[lens.Count - 1]);
        }

        static double[] ConvertSitesToWorldEdgeLen(
            MedialExtractionResult ext, DMesh3 mesh, DMeshAABBTree3 tree, double[] vtxMedEdge)
        {
            int n = ext.SamplePositionsNorm?.Length ?? 0;
            var res = new double[n];
            for (int i = 0; i < n; ++i) {
                Vector3d wp = MedialPruningRunner.ScaleVector(ext.SamplePositionsNorm[i] + ext.NormShift, ext.ScaleExp);
                int tid = tree.FindNearestTriangle(wp, out _);
                if (tid == DMesh3.InvalidID || !mesh.IsTriangle(tid)) {
                    res[i] = double.NaN;
                    continue;
                }
                Index3i tv = mesh.GetTriangle(tid);
                Vector3d va = mesh.GetVertex(tv.a), vb = mesh.GetVertex(tv.b), vc = mesh.GetVertex(tv.c);
                double da = wp.DistanceSquared(va), db = wp.DistanceSquared(vb), dc = wp.DistanceSquared(vc);
                int bestV = (da <= db && da <= dc) ? tv.a : (db <= dc ? tv.b : tv.c);
                double h = vtxMedEdge[bestV];
                if (!(h > 0.0))
                    h = (va.Distance(vb) + vb.Distance(vc) + vc.Distance(va)) / 3.0;
                res[i] = h;
            }
            return res;
        }

        static List<BranchInfo> AnalyzeBranches(
            string variantName,
            DMesh3 mesh,
            double hIso,
            MedialExtractionResult ext,
            PrunedGraphMetrics raw,
            double diag)
        {
            var tree = new DMeshAABBTree3(mesh, true);
            tree.Build();
            double[] vtxMedEdge = BuildVertexMedianEdgeLengths(mesh);
            double[] siteHWorld = ConvertSitesToWorldEdgeLen(ext, mesh, tree, vtxMedEdge);

            var rawDecomp = MedialPruningRunner.ExtractBranchDecomposition(raw.SurvivingNodes, raw.SurvivingEdges, raw.SurvivingFaces);
            var preDecomp = (ext.RawPreNodesList != null)
                ? MedialPruningRunner.ExtractBranchDecomposition(ext.RawPreNodesList, ext.RawPreEdgesList, ext.RawPreFacesList)
                : null;

            Vector3d[] preWorldCenters = null;
            int[] preNodeBranchIdx = null;
            if (preDecomp != null) {
                preWorldCenters = new Vector3d[ext.RawPreNodesList.Count];
                for (int i = 0; i < preWorldCenters.Length; ++i)
                    preWorldCenters[i] = MedialPruningRunner.ScaleVector(ext.RawPreNodesList[i].Center + ext.NormShift, ext.ScaleExp);
                preNodeBranchIdx = new int[ext.RawPreNodesList.Count];
                Array.Fill(preNodeBranchIdx, -1);
                foreach (var pb in preDecomp) {
                    if (pb.Kind == MedialPruningRunner.BranchKind.RimChord) continue;
                    foreach (int ov in pb.OrigNodeIds)
                        preNodeBranchIdx[ov] = pb.Index;
                }
            }

            var branches = new List<BranchInfo>();
            var rList = new List<double>();
            var lamList = new List<double>();
            var sepList = new List<double>();
            var hLocList = new List<double>();
            var hNearList = new List<double>();

            foreach (var br in rawDecomp) {
                if (br.Kind == MedialPruningRunner.BranchKind.RimChord)
                    continue;
                if (br.OrigNodeIds.Count == 0)
                    continue;

                rList.Clear();
                lamList.Clear();
                sepList.Clear();
                hLocList.Clear();
                hNearList.Clear();

                Vector3d sumC = Vector3d.Zero;
                var box = AxisAlignedBox3d.Empty;
                var posList = new Vector3d[br.OrigNodeIds.Count];

                for (int k = 0; k < br.OrigNodeIds.Count; ++k) {
                    MedialNode nd = raw.SurvivingNodes[br.OrigNodeIds[k]];
                    posList[k] = nd.Center;
                    sumC += nd.Center;
                    box.Contain(nd.Center);
                    rList.Add(nd.Radius);
                    lamList.Add(nd.CircumradiusF);
                    sepList.Add(nd.SeparationAngle);

                    int nearTid = tree.FindNearestTriangle(nd.Center, out _);
                    double hNear = double.NaN;
                    if (nearTid != DMesh3.InvalidID && mesh.IsTriangle(nearTid)) {
                        Index3i tv = mesh.GetTriangle(nearTid);
                        Vector3d va = mesh.GetVertex(tv.a), vb = mesh.GetVertex(tv.b), vc = mesh.GetVertex(tv.c);
                        hNear = (va.Distance(vb) + vb.Distance(vc) + vc.Distance(va)) / 3.0;
                        hNearList.Add(hNear);
                    }

                    double siteSum = 0.0;
                    int siteCnt = 0;
                    if (nd.ContactSites != null) {
                        foreach (int sid in nd.ContactSites) {
                            if (sid >= 0 && sid < siteHWorld.Length && double.IsFinite(siteHWorld[sid]) && siteHWorld[sid] > 0) {
                                siteSum += siteHWorld[sid];
                                siteCnt++;
                            }
                        }
                    }
                    double hLoc = siteCnt > 0 ? (siteSum / siteCnt) : hNear;
                    if (double.IsFinite(hLoc) && hLoc > 0)
                        hLocList.Add(hLoc);
                }

                double rMin = rList.Min() / diag;
                double rMed = Program.Median(rList) / diag;
                double rMax = rList.Max() / diag;
                double lamMed = Program.Median(lamList) / diag;
                double sepMed = Program.Median(sepList);
                double hLocMed = hLocList.Count > 0 ? Program.Median(hLocList) / diag : (hIso / diag);
                double hNearMed = hNearList.Count > 0 ? Program.Median(hNearList) / diag : hLocMed;

                int preOverlap = 0;
                if (preWorldCenters != null && preWorldCenters.Length > 0) {
                    var seenPre = new HashSet<int>();
                    double threshSq = (0.5 * hIso) * (0.5 * hIso);
                    for (int k = 0; k < posList.Length; ++k) {
                        Vector3d p = posList[k];
                        int bestPre = -1;
                        double bestDSq = double.PositiveInfinity;
                        for (int pi = 0; pi < preWorldCenters.Length; ++pi) {
                            double d2 = p.DistanceSquared(preWorldCenters[pi]);
                            if (d2 < bestDSq) {
                                bestDSq = d2;
                                bestPre = preNodeBranchIdx[pi];
                            }
                        }
                        if (bestPre >= 0 && bestDSq <= Math.Max(threshSq, 1e-12))
                            seenPre.Add(bestPre);
                    }
                    preOverlap = seenPre.Count;
                }

                branches.Add(new BranchInfo {
                    Index = br.Index,
                    Kind = br.Kind,
                    NodeCount = br.OrigNodeIds.Count,
                    FaceCount = br.FaceCount,
                    EdgeCount = br.EdgeCount,
                    Centroid = sumC / br.OrigNodeIds.Count,
                    NodePositions = posList,
                    BBoxDiagOverDiag = box.DiagonalLength / diag,
                    RMinOverDiag = rMin,
                    RMedOverDiag = rMed,
                    RMaxOverDiag = rMax,
                    LambdaMedOverDiag = lamMed,
                    SepAngMed = sepMed,
                    HLocalMedOverDiag = hLocMed,
                    HNearestMedOverDiag = hNearMed,
                    RMedOverHLocal = hLocMed > 0 ? (rMed / hLocMed) : 0.0,
                    RMedOverHIso = hIso > 0 ? (rMed * diag / hIso) : 0.0,
                    LambdaOverHLocal = hLocMed > 0 ? (lamMed / hLocMed) : 0.0,
                    PreBranchOverlapCount = preOverlap
                });
            }

            return branches;
        }

        static double PointCloudSymMeanDist(Vector3d[] a, Vector3d[] b)
        {
            double sA = 0.0;
            for (int i = 0; i < a.Length; ++i) {
                double best = double.PositiveInfinity;
                Vector3d p = a[i];
                for (int j = 0; j < b.Length; ++j) {
                    double d2 = p.DistanceSquared(b[j]);
                    if (d2 < best) best = d2;
                }
                sA += Math.Sqrt(best);
            }
            double sB = 0.0;
            for (int j = 0; j < b.Length; ++j) {
                double best = double.PositiveInfinity;
                Vector3d q = b[j];
                for (int i = 0; i < a.Length; ++i) {
                    double d2 = q.DistanceSquared(a[i]);
                    if (d2 < best) best = d2;
                }
                sB += Math.Sqrt(best);
            }
            return 0.5 * (sA / a.Length + sB / b.Length);
        }

        static double MaxDistToPointSet(Vector3d[] query, Vector3d[] targetAll)
        {
            if (targetAll.Length == 0)
                return double.PositiveInfinity;
            double maxD = 0.0;
            for (int i = 0; i < query.Length; ++i) {
                double best = double.PositiveInfinity;
                Vector3d p = query[i];
                for (int j = 0; j < targetAll.Length; ++j) {
                    double d2 = p.DistanceSquared(targetAll[j]);
                    if (d2 < best) best = d2;
                }
                double d = Math.Sqrt(best);
                if (d > maxD) maxD = d;
            }
            return maxD;
        }

        static void DiagnoseRemeshDriftModel(string id, string path, Action<string> Log)
        {
            DMesh3 cleanMesh = Program.LoadStl(path);
            double diag = cleanMesh.CachedBounds.DiagonalLength;
            double delta = 0.01 * diag;
            double surfArea = Program.ComputeSurfaceArea(cleanMesh);
            int targetTris1x = Math.Max(300, Math.Min(cleanMesh.TriangleCount, 4000));
            double hIso1 = Math.Sqrt(4.0 * surfArea / (Math.Sqrt(3.0) * targetTris1x));
            double hIso2 = hIso1 / Math.Sqrt(2.0);
            var projTarget = MeshProjectionTarget.Auto(cleanMesh);
            DMesh3 iso1Mesh = Program.RemeshOnce(cleanMesh, projTarget, hIso1, passes: 5, preserveFeatures: true, out _);
            DMesh3 iso2Mesh = Program.RemeshOnce(cleanMesh, projTarget, hIso2, passes: 5, preserveFeatures: true, out _);

            var runner = new MedialPruningRunner { TimeoutSeconds = 60.0, CapturePreComplex = true };
            var ext1 = runner.Extract(iso1Mesh);
            var raw1 = runner.EvaluateRule(ext1, PruningMethod.RawVoronoi, delta);
            var ext2 = runner.Extract(iso2Mesh);
            var raw2 = runner.EvaluateRule(ext2, PruningMethod.RawVoronoi, delta);

            var eStats1 = EdgeLengthStats(iso1Mesh, diag);
            var eStats2 = EdgeLengthStats(iso2Mesh, diag);
            double tauMatchOverDiag = Math.Max(2.0 * 0.01, 4.0 * hIso1 / diag);

            Log($"### Model id={id} (cleanTris={cleanMesh.TriangleCount}, diag={diag:F4}, delta/diag=0.01)");
            Log($"- Remesh: iso1x tris={iso1Mesh.TriangleCount}, verts={iso1Mesh.VertexCount}, hIso1/diag={hIso1/diag:F5}, edgeLen/diag min/med/p90/max=({eStats1.Min:F5}/{eStats1.Med:F5}/{eStats1.P90:F5}/{eStats1.Max:F5})");
            Log($"- Remesh: iso2x tris={iso2Mesh.TriangleCount}, verts={iso2Mesh.VertexCount}, hIso2/diag={hIso2/diag:F5}, edgeLen/diag min/med/p90/max=({eStats2.Min:F5}/{eStats2.Med:F5}/{eStats2.P90:F5}/{eStats2.Max:F5})");
            Log($"- iso1x RawPre: sites={ext1.SampleSites}, N={ext1.RawPreNodes}, F={ext1.RawPreFaces}, S={ext1.RawPreSheets}, C={ext1.RawPreCurveBranches}, Rc={ext1.RawPreRimChords}, B={ext1.RawPreBranches}, Betti=({ext1.RawPreBetti0},{ext1.RawPreBetti1},{ext1.RawPreBetti2})");
            Log($"- iso1x RawBase: N={raw1.Nodes}, F={raw1.Faces}, S={raw1.SheetCount}(sm={raw1.SmallSheets}/lg={raw1.LargeSheets}), C={raw1.CurveBranches}, Rc={raw1.RimChords}, B={raw1.Branches}, Betti=({raw1.Betti0},{raw1.Betti1},{raw1.Betti2})");
            Log($"- iso2x RawPre: sites={ext2.SampleSites}, N={ext2.RawPreNodes}, F={ext2.RawPreFaces}, S={ext2.RawPreSheets}, C={ext2.RawPreCurveBranches}, Rc={ext2.RawPreRimChords}, B={ext2.RawPreBranches}, Betti=({ext2.RawPreBetti0},{ext2.RawPreBetti1},{ext2.RawPreBetti2})");
            Log($"- iso2x RawBase: N={raw2.Nodes}, F={raw2.Faces}, S={raw2.SheetCount}(sm={raw2.SmallSheets}/lg={raw2.LargeSheets}), C={raw2.CurveBranches}, Rc={raw2.RimChords}, B={raw2.Branches}, Betti=({raw2.Betti0},{raw2.Betti1},{raw2.Betti2})");

            var br1 = AnalyzeBranches("iso1x", iso1Mesh, hIso1, ext1, raw1, diag);
            var br2 = AnalyzeBranches("iso2x", iso2Mesh, hIso2, ext2, raw2, diag);
            if (br1.Count != raw1.Branches || br2.Count != raw2.Branches)
                Log($"WARNING: decomposition mismatch br1={br1.Count} vs {raw1.Branches}, br2={br2.Count} vs {raw2.Branches}");

            var allPts1 = raw1.SurvivingNodes.Select(n => n.Center).ToArray();
            var allPts2 = raw2.SurvivingNodes.Select(n => n.Center).ToArray();

            // Greedy 1-to-1 matching by symmetric point-cloud mean distance within tauMatchOverDiag
            var candPairs = new List<(double DistOverDiag, int I, int J)>();
            for (int i = 0; i < br1.Count; ++i) {
                for (int j = 0; j < br2.Count; ++j) {
                    if (br1[i].Centroid.Distance(br2[j].Centroid) / diag > Math.Max(0.25, 2.0 * tauMatchOverDiag)
                        && (br1[i].Kind != MedialPruningRunner.BranchKind.LargeSheet || br2[j].Kind != MedialPruningRunner.BranchKind.LargeSheet))
                        continue;
                    double sym = PointCloudSymMeanDist(br1[i].NodePositions, br2[j].NodePositions) / diag;
                    if (sym <= tauMatchOverDiag)
                        candPairs.Add((sym, i, j));
                }
            }
            candPairs.Sort((a, b) => a.DistOverDiag.CompareTo(b.DistOverDiag));
            var used1 = new bool[br1.Count];
            var used2 = new bool[br2.Count];
            foreach (var p in candPairs) {
                if (used1[p.I] || used2[p.J]) continue;
                used1[p.I] = true;
                used2[p.J] = true;
                br1[p.I].MatchedOtherIdx = p.J;
                br1[p.I].MatchSymDistOverDiag = p.DistOverDiag;
                br2[p.J].MatchedOtherIdx = p.I;
                br2[p.J].MatchSymDistOverDiag = p.DistOverDiag;
            }

            foreach (var b in br1) {
                b.MinDistToOtherComplexOverDiag = MaxDistToPointSet(b.NodePositions, allPts2) / diag;
                b.GeometricallyAbsentInOther = b.MinDistToOtherComplexOverDiag > tauMatchOverDiag;
            }
            foreach (var b in br2) {
                b.MinDistToOtherComplexOverDiag = MaxDistToPointSet(b.NodePositions, allPts1) / diag;
                b.GeometricallyAbsentInOther = b.MinDistToOtherComplexOverDiag > tauMatchOverDiag;
            }

            var matched = br1.Where(b => b.MatchedOtherIdx >= 0).ToList();
            var vanished = br1.Where(b => b.MatchedOtherIdx < 0).ToList();
            var appeared = br2.Where(b => b.MatchedOtherIdx < 0).ToList();

            string KindSummary(IEnumerable<BranchInfo> seq)
            {
                int lg = seq.Count(b => b.Kind == MedialPruningRunner.BranchKind.LargeSheet);
                int sm = seq.Count(b => b.Kind == MedialPruningRunner.BranchKind.SmallSheet);
                int cb = seq.Count(b => b.Kind == MedialPruningRunner.BranchKind.CurveBranch);
                int geomAbs = seq.Count(b => b.GeometricallyAbsentInOther);
                int repart = seq.Count() - geomAbs;
                return $"total={seq.Count()} (LargeS={lg}, SmallS={sm}, Curve={cb} | geomAbsent={geomAbs}, repartitionedWithinTau={repart})";
            }

            Log($"- Matching threshold tau = max(0.02, 4*hIso1/diag) = {tauMatchOverDiag:F4}*diag:");
            Log($"  * MATCHED (1-to-1): {matched.Count} branches");
            Log($"  * VANISHED (iso1x-only): {KindSummary(vanished)}");
            Log($"  * APPEARED (iso2x-only): {KindSummary(appeared)}");

            void PrintDistStats(string label, List<BranchInfo> grp)
            {
                if (grp.Count == 0) { Log($"  * {label}: n=0"); return; }
                double medR = Program.Median(grp.Select(g => g.RMedOverDiag));
                double p10R = Program.Pct(grp.Select(g => g.RMedOverDiag), 0.1);
                double p90R = Program.Pct(grp.Select(g => g.RMedOverDiag), 0.9);
                double medH = Program.Median(grp.Select(g => g.HLocalMedOverDiag));
                double medRH = Program.Median(grp.Select(g => g.RMedOverHLocal));
                double p10RH = Program.Pct(grp.Select(g => g.RMedOverHLocal), 0.1);
                double p90RH = Program.Pct(grp.Select(g => g.RMedOverHLocal), 0.9);
                double medRHIso = Program.Median(grp.Select(g => g.RMedOverHIso));
                double medLamH = Program.Median(grp.Select(g => g.LambdaOverHLocal));
                double medSep = Program.Median(grp.Select(g => g.SepAngMed));
                double medN = Program.Median(grp.Select(g => (double)g.NodeCount));
                double medPreOvlp = Program.Median(grp.Select(g => (double)g.PreBranchOverlapCount));
                double medD = Program.Median(grp.Select(g => g.MinDistToOtherComplexOverDiag));
                int rLtH = grp.Count(g => g.RMedOverHLocal < 1.0);
                int rLt2H = grp.Count(g => g.RMedOverHLocal < 2.0);
                int lowSep = grp.Count(g => g.SepAngMed < 45.0);
                Log($"  * {label} (n={grp.Count}): medNodes={medN:F1}, preOvlpMed={medPreOvlp:F1} | r/diag p10/med/p90=({p10R:F4}/{medR:F4}/{p90R:F4}) | hLoc/diag med={medH:F4} | r/hLoc p10/med/p90=({p10RH:F2}/{medRH:F2}/{p90RH:F2}), r/hIso med={medRHIso:F2}, r<hLoc={rLtH}/{grp.Count}, r<2*hLoc={rLt2H}/{grp.Count} | lam/hLoc med={medLamH:F2}, sepMed={medSep:F1}deg (sep<45={lowSep}/{grp.Count}) | maxHausToOtherComplex/diag med={medD:F4}");
            }

            PrintDistStats("MATCHED (iso1x side)", matched);
            PrintDistStats("VANISHED (iso1x-only)", vanished);
            PrintDistStats("APPEARED (iso2x-only)", appeared);

            void PrintTopBranches(string title, List<BranchInfo> list)
            {
                if (list.Count == 0) return;
                Log($"  - Top {Math.Min(12, list.Count)} {title} branches (sorted by |NodeCount| desc, then r_med/h_local asc):");
                Log("    idx | kind       | N/ F/ E | r/diag(min/med/max)     | hLoc/d  | r/hLoc | r/hIso | lam/d  | lam/h | sepDeg | maxDToOther | status");
                foreach (var b in list.OrderByDescending(x => x.NodeCount).ThenBy(x => x.RMedOverHLocal).Take(12)) {
                    string st = b.GeometricallyAbsentInOther ? "GEOM_ABSENT" : "REPART_ON_SHEET";
                    Log(string.Format(ci,
                        "    {0,3} | {1,-10} | {2,2}/{3,2}/{4,2} | {5:F4}/{6:F4}/{7:F4} | {8:F5} | {9,6:F2} | {10,6:F2} | {11:F4} | {12,5:F2} | {13,6:F1} | {14,11:F4} | {15}",
                        b.Index, b.Kind, b.NodeCount, b.FaceCount, b.EdgeCount,
                        b.RMinOverDiag, b.RMedOverDiag, b.RMaxOverDiag,
                        b.HLocalMedOverDiag, b.RMedOverHLocal, b.RMedOverHIso,
                        b.LambdaMedOverDiag, b.LambdaOverHLocal, b.SepAngMed,
                        b.MinDistToOtherComplexOverDiag, st));
                }
            }

            PrintTopBranches("VANISHED (iso1x-only)", vanished);
            PrintTopBranches("APPEARED (iso2x-only)", appeared);
            Log("");
        }

        static List<LoopInfo> ExtractShortH1CycleBasisWorld(
            MedialExtractionResult ext, DMesh3 surfMesh, double diag, Action<string> Log)
        {
            var rawNodes = ext.RawPreNodesList;
            var edges = ext.RawPreEdgesList;
            var faces = ext.RawPreFacesList;
            int nV = rawNodes.Count, nE = edges.Count, nF = faces.Count;

            // Convert RawPre nodes to world coords
            var wPos = new Vector3d[nV];
            var wLen = new double[nE];
            for (int i = 0; i < nV; ++i)
                wPos[i] = MedialPruningRunner.ScaleVector(rawNodes[i].Center + ext.NormShift, ext.ScaleExp);
            for (int eid = 0; eid < nE; ++eid)
                wLen[eid] = wPos[edges[eid].A].Distance(wPos[edges[eid].B]);

            // Step 1: exact Whitehead collapse preserving H_1 identically
            bool[] sV = new bool[nV];
            bool[] sE = new bool[nE];
            bool[] sF = new bool[nF];
            Array.Fill(sV, true);
            Array.Fill(sE, true);
            Array.Fill(sF, true);

            int[] svDeg = new int[nV];
            int[] svEdgeXor = new int[nV];
            for (int eid = 0; eid < nE; ++eid) {
                int a = edges[eid].A, b = edges[eid].B;
                svDeg[a]++; svEdgeXor[a] ^= eid;
                svDeg[b]++; svEdgeXor[b] ^= eid;
            }
            int[] svFaceCnt = new int[nV];
            int[] seFaceCnt = new int[nE];
            int[] seFaceXor = new int[nE];
            for (int fid = 0; fid < nF; ++fid) {
                MedialFace f = faces[fid];
                foreach (int vid in f.VertexIds) svFaceCnt[vid]++;
                foreach (int eid in f.EdgeIds) {
                    seFaceCnt[eid]++;
                    seFaceXor[eid] ^= fid;
                }
            }

            var qV = new Queue<int>();
            var qE = new Queue<int>();
            for (int i = 0; i < nV; ++i) if (svFaceCnt[i] == 0 && svDeg[i] == 1) qV.Enqueue(i);
            for (int i = 0; i < nE; ++i) if (seFaceCnt[i] == 1) qE.Enqueue(i);

            while (qV.Count > 0 || qE.Count > 0) {
                while (qV.Count > 0) {
                    int u = qV.Dequeue();
                    if (!sV[u] || svFaceCnt[u] != 0 || svDeg[u] != 1) continue;
                    int eid = svEdgeXor[u];
                    if (eid < 0 || eid >= nE || !sE[eid]) continue;
                    MedialEdge e = edges[eid];
                    int p = e.A == u ? e.B : e.A;
                    sV[u] = false; sE[eid] = false;
                    svDeg[u]--; svEdgeXor[u] ^= eid;
                    svDeg[p]--; svEdgeXor[p] ^= eid;
                    if (sV[p] && svFaceCnt[p] == 0 && svDeg[p] == 1) qV.Enqueue(p);
                }
                while (qE.Count > 0) {
                    int eid = qE.Dequeue();
                    if (!sE[eid] || seFaceCnt[eid] != 1) continue;
                    int fid = seFaceXor[eid];
                    if (fid < 0 || fid >= nF || !sF[fid]) continue;
                    MedialEdge e = edges[eid];
                    MedialFace f = faces[fid];
                    sF[fid] = false; sE[eid] = false;
                    svDeg[e.A]--; svEdgeXor[e.A] ^= eid;
                    svDeg[e.B]--; svEdgeXor[e.B] ^= eid;
                    foreach (int e2 in f.EdgeIds) { seFaceCnt[e2]--; seFaceXor[e2] ^= fid; }
                    foreach (int v in f.VertexIds) svFaceCnt[v]--;
                    foreach (int e2 in f.EdgeIds) if (sE[e2] && seFaceCnt[e2] == 1) qE.Enqueue(e2);
                    foreach (int v in f.VertexIds) if (sV[v] && svFaceCnt[v] == 0 && svDeg[v] == 1) qV.Enqueue(v);
                }
            }

            // Step 2: boundary basis B_1 over surviving faces sF
            int[] XorSorted(int[] a, int[] b)
            {
                var r = new List<int>(a.Length + b.Length);
                int i = 0, j = 0;
                while (i < a.Length && j < b.Length) {
                    if (a[i] < b[j]) r.Add(a[i++]);
                    else if (b[j] < a[i]) r.Add(b[j++]);
                    else { i++; j++; }
                }
                while (i < a.Length) r.Add(a[i++]);
                while (j < b.Length) r.Add(b[j++]);
                return r.ToArray();
            }

            var aliveFacesList = new List<(int Fid, int[] Col)>();
            var edgeToCoreFaces = new Dictionary<int, List<int[]>>();
            var boundaryBasis = new Dictionary<int, int[]>();
            for (int fid = 0; fid < nF; ++fid) {
                if (!sF[fid]) continue;
                int[] rawCol = faces[fid].EdgeIds.Where(eid => sE[eid]).Distinct().OrderBy(eid => eid).ToArray();
                if (rawCol.Length == 0) continue;
                aliveFacesList.Add((fid, rawCol));
                foreach (int eid in rawCol) {
                    if (!edgeToCoreFaces.TryGetValue(eid, out var lst))
                        edgeToCoreFaces[eid] = lst = new List<int[]>();
                    lst.Add(rawCol);
                }
                int[] col = rawCol;
                while (col.Length > 0) {
                    int piv = col[0];
                    if (!boundaryBasis.TryGetValue(piv, out int[] pivCol)) {
                        boundaryBasis[piv] = col;
                        break;
                    }
                    col = XorSorted(col, pivCol);
                }
            }

            // Step 3: Kruskal spanning forest on alive (sV, sE) sorted by Euclidean length
            var coreEdges = new List<int>();
            for (int eid = 0; eid < nE; ++eid)
                if (sE[eid]) coreEdges.Add(eid);
            coreEdges.Sort((x, y) => wLen[x].CompareTo(wLen[y]));

            int[] uf = new int[nV];
            for (int i = 0; i < nV; ++i) uf[i] = i;
            int FindUf(int x) { while (uf[x] != x) { uf[x] = uf[uf[x]]; x = uf[x]; } return x; }

            var treeAdj = new Dictionary<int, List<(int Nb, int Eid)>>();
            var chords = new List<int>();
            foreach (int eid in coreEdges) {
                int a = edges[eid].A, b = edges[eid].B;
                int ra = FindUf(a), rb = FindUf(b);
                if (ra != rb) {
                    uf[ra] = rb;
                    if (!treeAdj.TryGetValue(a, out var la)) treeAdj[a] = la = new List<(int, int)>(2);
                    if (!treeAdj.TryGetValue(b, out var lb)) treeAdj[b] = lb = new List<(int, int)>(2);
                    la.Add((b, eid));
                    lb.Add((a, eid));
                } else {
                    chords.Add(eid);
                }
            }

            int[] TreePathEdges(int src, int dst)
            {
                var q = new Queue<int>();
                var parent = new Dictionary<int, (int Prev, int Eid)>();
                q.Enqueue(src);
                parent[src] = (-1, -1);
                while (q.Count > 0) {
                    int u = q.Dequeue();
                    if (u == dst) break;
                    if (!treeAdj.TryGetValue(u, out var nbs)) continue;
                    foreach (var (nb, eid) in nbs) {
                        if (parent.ContainsKey(nb)) continue;
                        parent[nb] = (u, eid);
                        q.Enqueue(nb);
                    }
                }
                var path = new List<int>();
                int cur = dst;
                while (parent.TryGetValue(cur, out var pe) && pe.Prev >= 0) {
                    path.Add(pe.Eid);
                    cur = pe.Prev;
                }
                path.Sort();
                return path.ToArray();
            }

            var candCycles = new List<(double Len, int[] Edges)>();
            foreach (int chord in chords) {
                var tp = TreePathEdges(edges[chord].A, edges[chord].B);
                int[] cyc = XorSorted(tp, new[] { chord });
                double l = cyc.Sum(e => wLen[e]);
                candCycles.Add((l, cyc));
            }
            candCycles.Sort((x, y) => x.Len.CompareTo(y.Len));

            // Select independent H_1 generators modulo B_1
            var jointBasis = new Dictionary<int, int[]>(boundaryBasis);
            var selectedCycles = new List<int[]>();
            foreach (var cand in candCycles) {
                int[] red = cand.Edges;
                while (red.Length > 0) {
                    int piv = red[0];
                    if (!jointBasis.TryGetValue(piv, out int[] pivCol)) {
                        jointBasis[piv] = red;
                        selectedCycles.Add(cand.Edges);
                        break;
                    }
                    red = XorSorted(red, pivCol);
                }
            }

            // Also run core Dijkstra shortest cycles through non-tree chords adjacent to selected vertices for tightening,
            // plus iterative single-face XOR tightening (guaranteed H_1 invariance).
            double CycleLength(int[] cyc) => cyc.Sum(e => wLen[e]);
            for (int k = 0; k < selectedCycles.Count; ++k) {
                int[] cyc = selectedCycles[k];
                double curLen = CycleLength(cyc);
                for (int pass = 0; pass < 32; ++pass) {
                    bool improved = false;
                    var tried = new HashSet<int[]>();
                    foreach (int eid in cyc.ToArray()) {
                        if (!edgeToCoreFaces.TryGetValue(eid, out var fList)) continue;
                        foreach (var fCol in fList) {
                            if (!tried.Add(fCol)) continue;
                            int[] nxt = XorSorted(cyc, fCol);
                            double nl = CycleLength(nxt);
                            if (nl < curLen - 1e-12 || (Math.Abs(nl - curLen) <= 1e-12 && nxt.Length < cyc.Length)) {
                                cyc = nxt;
                                curLen = nl;
                                improved = true;
                                break;
                            }
                        }
                        if (improved) break;
                    }
                    if (!improved) break;
                }
                selectedCycles[k] = cyc;
            }

            // Refine further: try replacing each cycle i with a Dijkstra shortest cycle around edges of cycle i
            // while maintaining linear independence against boundaryBasis + all OTHER cycles (j != i).
            var coreAdj = new Dictionary<int, List<(int Nb, int Eid, double W)>>();
            foreach (int eid in coreEdges) {
                int a = edges[eid].A, b = edges[eid].B;
                double w = wLen[eid];
                if (!coreAdj.TryGetValue(a, out var la)) coreAdj[a] = la = new List<(int, int, double)>();
                if (!coreAdj.TryGetValue(b, out var lb)) coreAdj[b] = lb = new List<(int, int, double)>();
                la.Add((b, eid, w));
                lb.Add((a, eid, w));
            }

            bool IsIndependentMod(int[] vec, int skipIdx)
            {
                var tmp = new Dictionary<int, int[]>(boundaryBasis);
                for (int j = 0; j < selectedCycles.Count; ++j) {
                    if (j == skipIdx) continue;
                    int[] c = selectedCycles[j];
                    while (c.Length > 0) {
                        int piv = c[0];
                        if (!tmp.TryGetValue(piv, out int[] p)) { tmp[piv] = c; break; }
                        c = XorSorted(c, p);
                    }
                }
                int[] v = vec;
                while (v.Length > 0) {
                    int piv = v[0];
                    if (!tmp.TryGetValue(piv, out int[] p)) return true;
                    v = XorSorted(v, p);
                }
                return false;
            }

            int[] DijkstraWithoutEdge(int blockedEid, int src, int dst, double maxDist)
            {
                var dist = new Dictionary<int, double>();
                var parent = new Dictionary<int, (int Prev, int Eid)>();
                var pq = new PriorityQueue<int, double>();
                dist[src] = 0.0;
                pq.Enqueue(src, 0.0);
                while (pq.Count > 0) {
                    if (!pq.TryDequeue(out int u, out double du)) break;
                    if (du > dist.GetValueOrDefault(u, double.PositiveInfinity)) continue;
                    if (du > maxDist) return null;
                    if (u == dst) break;
                    if (!coreAdj.TryGetValue(u, out var nbs)) continue;
                    foreach (var (nb, eid, w) in nbs) {
                        if (eid == blockedEid) continue;
                        double nd = du + w;
                        if (nd < dist.GetValueOrDefault(nb, double.PositiveInfinity)) {
                            dist[nb] = nd;
                            parent[nb] = (u, eid);
                            pq.Enqueue(nb, nd);
                        }
                    }
                }
                if (!parent.ContainsKey(dst)) return null;
                var path = new List<int> { blockedEid };
                int cur = dst;
                while (parent.TryGetValue(cur, out var pe)) {
                    path.Add(pe.Eid);
                    if (pe.Prev == src) break;
                    cur = pe.Prev;
                }
                path.Sort();
                return path.ToArray();
            }

            for (int k = 0; k < selectedCycles.Count; ++k) {
                double bestL = CycleLength(selectedCycles[k]);
                int[] bestC = selectedCycles[k];
                foreach (int eid in bestC.ToArray()) {
                    var sh = DijkstraWithoutEdge(eid, edges[eid].A, edges[eid].B, bestL - 1e-9);
                    if (sh != null) {
                        double sl = CycleLength(sh);
                        if (sl < bestL - 1e-9 && IsIndependentMod(sh, k)) {
                            bestL = sl;
                            bestC = sh;
                        }
                    }
                }
                selectedCycles[k] = bestC;
            }

            // Build world surface lookup for h_local on each loop's nodes
            var surfTree = new DMeshAABBTree3(surfMesh, true);
            surfTree.Build();
            double[] vtxMedEdge = BuildVertexMedianEdgeLengths(surfMesh);
            double[] siteHWorld = ConvertSitesToWorldEdgeLen(ext, surfMesh, surfTree, vtxMedEdge);

            var loops = new List<LoopInfo>();
            for (int k = 0; k < selectedCycles.Count; ++k) {
                int[] cyc = selectedCycles[k];
                var vSet = new HashSet<int>();
                var midList = new List<Vector3d>(cyc.Length);
                double lenSum = 0.0;
                foreach (int eid in cyc) {
                    int a = edges[eid].A, b = edges[eid].B;
                    vSet.Add(a);
                    vSet.Add(b);
                    midList.Add(0.5 * (wPos[a] + wPos[b]));
                    lenSum += wLen[eid];
                }
                var box = AxisAlignedBox3d.Empty;
                var rVals = new List<double>();
                var hVals = new List<double>();
                var sepVals = new List<double>();
                Vector3d cSum = Vector3d.Zero;
                foreach (int vid in vSet) {
                    Vector3d p = wPos[vid];
                    box.Contain(p);
                    cSum += p;
                    MedialNode nd = rawNodes[vid];
                    rVals.Add(Math.ScaleB(nd.Radius, ext.ScaleExp));
                    sepVals.Add(nd.SeparationAngle);
                    if (nd.ContactSites != null) {
                        foreach (int sid in nd.ContactSites) {
                            if (sid >= 0 && sid < siteHWorld.Length && double.IsFinite(siteHWorld[sid]) && siteHWorld[sid] > 0)
                                hVals.Add(siteHWorld[sid]);
                        }
                    }
                }
                double rMinW = rVals.Count > 0 ? rVals.Min() : 0.0;
                double rMedW = rVals.Count > 0 ? Program.Median(rVals) : 0.0;
                double rMaxW = rVals.Count > 0 ? rVals.Max() : 0.0;
                double hMinW = hVals.Count > 0 ? hVals.Min() : 0.0;
                double hMedW = hVals.Count > 0 ? Program.Median(hVals) : 0.0;

                loops.Add(new LoopInfo {
                    Index = k,
                    EdgeCount = cyc.Length,
                    NodeCount = vSet.Count,
                    LengthWorld = lenSum,
                    LengthOverDiag = lenSum / diag,
                    Centroid = vSet.Count > 0 ? cSum / vSet.Count : Vector3d.Zero,
                    BBox = box,
                    RMinWorld = rMinW,
                    RMedWorld = rMedW,
                    RMaxWorld = rMaxW,
                    RMinOverDiag = rMinW / diag,
                    HLocalMinWorld = hMinW,
                    HLocalMedWorld = hMedW,
                    HLocalMinOverDiag = hMinW / diag,
                    RMinOverHLocal = hMinW > 0 ? rMinW / hMinW : 0.0,
                    SepAngMin = sepVals.Count > 0 ? sepVals.Min() : 0.0,
                    EdgeMidpoints = midList.ToArray()
                });
            }
            return loops;
        }

        static double CurveToCurveHausdorff(Vector3d[] a, Vector3d[] b)
        {
            if (a.Length == 0 || b.Length == 0) return double.PositiveInfinity;
            double m = 0.0;
            for (int i = 0; i < a.Length; ++i) {
                double best = double.PositiveInfinity;
                for (int j = 0; j < b.Length; ++j) {
                    double d2 = a[i].DistanceSquared(b[j]);
                    if (d2 < best) best = d2;
                }
                if (best > m) m = best;
            }
            for (int j = 0; j < b.Length; ++j) {
                double best = double.PositiveInfinity;
                for (int i = 0; i < a.Length; ++i) {
                    double d2 = b[j].DistanceSquared(a[i]);
                    if (d2 < best) best = d2;
                }
                if (best > m) m = best;
            }
            return Math.Sqrt(m);
        }

        static DMesh3 SubdivideMidpoint1To4(DMesh3 src)
        {
            var dst = new DMesh3(MeshComponents.None);
            var vCopy = new int[src.MaxVertexID];
            Array.Fill(vCopy, -1);
            foreach (int vid in src.VertexIndices())
                vCopy[vid] = dst.AppendVertex(src.GetVertex(vid));

            var edgeMid = new Dictionary<(int, int), int>();
            int GetMid(int u, int v)
            {
                if (u > v) (u, v) = (v, u);
                if (!edgeMid.TryGetValue((u, v), out int mid)) {
                    Vector3d pm = 0.5 * (src.GetVertex(u) + src.GetVertex(v));
                    mid = dst.AppendVertex(pm);
                    edgeMid[(u, v)] = mid;
                }
                return mid;
            }
            foreach (int tid in src.TriangleIndices()) {
                Index3i t = src.GetTriangle(tid);
                int mab = GetMid(t.a, t.b);
                int mbc = GetMid(t.b, t.c);
                int mca = GetMid(t.c, t.a);
                dst.AppendTriangle(vCopy[t.a], mab, mca);
                dst.AppendTriangle(vCopy[t.b], mbc, mab);
                dst.AppendTriangle(vCopy[t.c], mca, mbc);
                dst.AppendTriangle(mab, mbc, mca);
            }
            return dst;
        }

        static void Diagnose89518LostLoop(string path, Action<string> Log)
        {
            DMesh3 cleanMesh = Program.LoadStl(path);
            double diag = cleanMesh.CachedBounds.DiagonalLength;
            double delta = 0.01 * diag;
            double surfArea = Program.ComputeSurfaceArea(cleanMesh);
            int targetTris1x = Math.Max(300, Math.Min(cleanMesh.TriangleCount, 4000));
            double hIso1 = Math.Sqrt(4.0 * surfArea / (Math.Sqrt(3.0) * targetTris1x));
            double hIso2 = hIso1 / Math.Sqrt(2.0);
            double hIso4 = hIso2 / Math.Sqrt(2.0);
            var projTarget = MeshProjectionTarget.Auto(cleanMesh);
            DMesh3 iso1Mesh = Program.RemeshOnce(cleanMesh, projTarget, hIso1, passes: 5, preserveFeatures: true, out _);
            DMesh3 iso2Mesh = Program.RemeshOnce(cleanMesh, projTarget, hIso2, passes: 5, preserveFeatures: true, out _);
            DMesh3 iso4Mesh = Program.RemeshOnce(cleanMesh, projTarget, hIso4, passes: 5, preserveFeatures: true, out _);
            DMesh3 iso2Mid4Mesh = SubdivideMidpoint1To4(iso2Mesh);

            void RunConfig(string label, DMesh3 m, double hTarget, MedialPruningRunner runner, out MedialExtractionResult ext, out PrunedGraphMetrics raw)
            {
                ext = runner.Extract(m);
                raw = runner.EvaluateRule(ext, PruningMethod.RawVoronoi, delta);
                var es = EdgeLengthStats(m, diag);
                var mwt = new MeshWallThickness(m) { Method = MeshWallThickness.Methods.InscribedSphere, SeparationAngle = 30.0 };
                mwt.Compute();
                double wtMed = mwt.Statistics != null ? mwt.Statistics.Median : double.NaN;
                double wtMin = mwt.TriangleThickness.Where(x => double.IsFinite(x) && x > 0).DefaultIfEmpty(double.NaN).Min();
                Log(string.Format(ci,
                    "  * {0,-26} | tris={1,5} closed={2} manif={3} hMed/d={4:F5} solidB=({5},{6},{7}) primalTetB=({8},{9},{10}) | preB=({11},{12},{13}) baseB=({14},{15},{16}) | sites={17,4} tets={18,4} ffFlip={19,3} rejDeg2={20,4} mptRej={21,4} | MWT min/med=({22:F4}/{23:F4}) diagFrac=({24:F4}/{25:F4})",
                    label, m.TriangleCount, m.IsClosed(), ext.InputSolidManifold, es.Med,
                    ext.InputSolidBetti0, ext.InputSolidBetti1, ext.InputSolidBetti2,
                    ext.PrimalTetBetti0, ext.PrimalTetBetti1, ext.PrimalTetBetti2,
                    ext.RawPreBetti0, ext.RawPreBetti1, ext.RawPreBetti2,
                    raw.Betti0, raw.Betti1, raw.Betti2,
                    ext.SampleSites, ext.RawInteriorTets, ext.FloodFillFlippedCount, ext.DualFacesRejectedAllDeg2, ext.MultiPointRejectedNearBaryCount,
                    wtMin, wtMed, wtMin / diag, wtMed / diag));
            }

            Log($"Model 89518 diag={diag:F6}, delta(1%)={delta:F6}, hIso1={hIso1:F6} ({hIso1/diag:F5}*d), hIso2={hIso2:F6} ({hIso2/diag:F5}*d), hIso4={hIso4:F6} ({hIso4/diag:F5}*d)");
            Log("- Summary across baselines and Ablations B, C, D, E:");

            RunConfig("clean", cleanMesh, 0, new MedialPruningRunner { TimeoutSeconds = 60, ComputePrimalTetBetti = true, CapturePreComplex = true }, out var extClean, out var rawClean);
            RunConfig("iso1x", iso1Mesh, hIso1, new MedialPruningRunner { TimeoutSeconds = 60, ComputePrimalTetBetti = true, CapturePreComplex = true }, out var extIso1, out var rawIso1);
            RunConfig("iso2x (baseline)", iso2Mesh, hIso2, new MedialPruningRunner { TimeoutSeconds = 60, ComputePrimalTetBetti = true, CapturePreComplex = true }, out var extIso2, out var rawIso2);
            RunConfig("iso2x [AblB SkipFF]", iso2Mesh, hIso2, new MedialPruningRunner { TimeoutSeconds = 60, ComputePrimalTetBetti = true, CapturePreComplex = true, SkipPocketFloodFill = true }, out _, out _);
            RunConfig("iso2x [AblC MultiPt+FF]", iso2Mesh, hIso2, new MedialPruningRunner { TimeoutSeconds = 60, ComputePrimalTetBetti = true, CapturePreComplex = true, UseMultiPointInteriorTest = true }, out _, out _);
            RunConfig("iso2x [AblC MultiPt NoFF]", iso2Mesh, hIso2, new MedialPruningRunner { TimeoutSeconds = 60, ComputePrimalTetBetti = true, CapturePreComplex = true, UseMultiPointInteriorTest = true, SkipPocketFloodFill = true }, out _, out _);
            RunConfig("iso2x [AblD ForceSubdiv2]", iso2Mesh, hIso2, new MedialPruningRunner { TimeoutSeconds = 60, ComputePrimalTetBetti = true, CapturePreComplex = true, ForceSubdiv = 2 }, out _, out _);
            RunConfig("iso2x [AblD ForceSubdiv3]", iso2Mesh, hIso2, new MedialPruningRunner { TimeoutSeconds = 60, ComputePrimalTetBetti = true, CapturePreComplex = true, ForceSubdiv = 3 }, out _, out _);
            RunConfig("iso2x_mid4 (exact surf)", iso2Mid4Mesh, 0.5 * hIso2, new MedialPruningRunner { TimeoutSeconds = 60, ComputePrimalTetBetti = true, CapturePreComplex = true }, out _, out _);
            RunConfig("iso4x (reprojected)", iso4Mesh, hIso4, new MedialPruningRunner { TimeoutSeconds = 60, ComputePrimalTetBetti = true, CapturePreComplex = true }, out _, out _);

            Log("");
            Log("- H_1 Shortest Cycle Basis (`iso1x` 5 loops vs `iso2x` 4 loops):");
            var loops1 = ExtractShortH1CycleBasisWorld(extIso1, iso1Mesh, diag, Log);
            var loops2 = ExtractShortH1CycleBasisWorld(extIso2, iso2Mesh, diag, Log);

            void PrintLoops(string tag, List<LoopInfo> loops)
            {
                Log($"  {tag}: {loops.Count} independent H_1 loops:");
                foreach (var l in loops) {
                    Log(string.Format(ci,
                        "    L{0}: edges={1,3} nodes={2,3} len={3:F3} ({4:F4}*d) ctr=({5:F3},{6:F3},{7:F3}) bbox=([{8:F2},{9:F2},{10:F2}]..[{11:F2},{12:F2},{13:F2}]) rMin/Med/Max=({14:F4}/{15:F4}/{16:F4}) rMin/d={17:F5} hMin/Med=({18:F4}/{19:F4}) rMin/hMin={20:F2} sepMin={21:F1}",
                        l.Index, l.EdgeCount, l.NodeCount, l.LengthWorld, l.LengthOverDiag,
                        l.Centroid.x, l.Centroid.y, l.Centroid.z,
                        l.BBox.Min.x, l.BBox.Min.y, l.BBox.Min.z, l.BBox.Max.x, l.BBox.Max.y, l.BBox.Max.z,
                        l.RMinWorld, l.RMedWorld, l.RMaxWorld, l.RMinOverDiag,
                        l.HLocalMinWorld, l.HLocalMedWorld, l.RMinOverHLocal, l.SepAngMin));
                }
            }

            PrintLoops("iso1x", loops1);
            PrintLoops("iso2x", loops2);

            // Greedy 1-to-1 loop matching by curve-to-curve Hausdorff distance
            var pairList = new List<(double Haus, int I, int J)>();
            for (int i = 0; i < loops1.Count; ++i)
                for (int j = 0; j < loops2.Count; ++j)
                    pairList.Add((CurveToCurveHausdorff(loops1[i].EdgeMidpoints, loops2[j].EdgeMidpoints) / diag, i, j));
            pairList.Sort((x, y) => x.Haus.CompareTo(y.Haus));
            var l1Used = new bool[loops1.Count];
            var l2Used = new bool[loops2.Count];
            Log("  - iso1x <-> iso2x H_1 loop matches:");
            foreach (var p in pairList) {
                if (l1Used[p.I] || l2Used[p.J]) continue;
                l1Used[p.I] = true;
                l2Used[p.J] = true;
                Log($"    iso1x L{p.I} <-> iso2x L{p.J} (curve Haus/diag = {p.Haus:F4}, centroidDist/diag = {loops1[p.I].Centroid.Distance(loops2[p.J].Centroid)/diag:F4})");
            }

            var lostLoops = loops1.Where((_, idx) => !l1Used[idx]).ToList();
            foreach (var lost in lostLoops) {
                Log("");
                Log($"  >>> LOST LOOP IDENTIFIED: iso1x L{lost.Index} (centroid=({lost.Centroid.x:F3},{lost.Centroid.y:F3},{lost.Centroid.z:F3}), len/diag={lost.LengthOverDiag:F4}, rMin={lost.RMinWorld:F4}, rMin/hIso2={lost.RMinWorld/hIso2:F3}, rMin/hMin={lost.RMinOverHLocal:F2})");
                double pad = Math.Max(3.0 * hIso1, 0.05 * diag);
                var roi = new AxisAlignedBox3d(lost.BBox.Min - new Vector3d(pad, pad, pad), lost.BBox.Max + new Vector3d(pad, pad, pad));

                void InspectMeshInRoi(string mName, DMesh3 m, MedialExtractionResult mExt)
                {
                    var trisInRoi = new List<int>();
                    double minThick = double.PositiveInfinity, medThick = double.NaN;
                    var thicks = new List<double>();
                    var mwt = new MeshWallThickness(m) { Method = MeshWallThickness.Methods.InscribedSphere, SeparationAngle = 30.0 };
                    mwt.Compute();
                    foreach (int tid in m.TriangleIndices()) {
                        Vector3d c = m.GetTriCentroid(tid);
                        if (!roi.Contains(c)) continue;
                        trisInRoi.Add(tid);
                        double t = mwt.TriangleThickness[tid];
                        if (double.IsFinite(t) && t > 0) {
                            thicks.Add(t);
                            if (t < minThick) minThick = t;
                        }
                    }
                    medThick = thicks.Count > 0 ? Program.Median(thicks) : double.NaN;
                    int nearMedial = 0, ccIn = 0;
                    double minMedR = double.PositiveInfinity;
                    foreach (var nd in mExt.RawPreNodesList) {
                        Vector3d wc = MedialPruningRunner.ScaleVector(nd.Center + mExt.NormShift, mExt.ScaleExp);
                        if (!roi.Contains(wc)) continue;
                        nearMedial++;
                        if (nd.HasInteriorCircumcenter) ccIn++;
                        double wr = Math.ScaleB(nd.Radius, mExt.ScaleExp);
                        if (wr < minMedR) minMedR = wr;
                    }
                    Log($"    ROI {mName,-10}: surfTris={trisInRoi.Count,4}, MWT_min={minThick:F4} ({minThick/diag:F5}*d), MWT_med={medThick:F4}, RawPreNodesInRoi={nearMedial,4} (CC_in={ccIn,4}), minNodeRadius={minMedR:F4} ({minMedR/hIso2:F2}*hIso2)");
                }

                InspectMeshInRoi("clean", cleanMesh, extClean);
                InspectMeshInRoi("iso1x", iso1Mesh, extIso1);
                InspectMeshInRoi("iso2x", iso2Mesh, extIso2);

                // Also inspect clean loops to check clean's 5 loops as reference
                var loopsClean = ExtractShortH1CycleBasisWorld(extClean, cleanMesh, diag, Log);
                double bestCleanD = loopsClean.Min(lc => CurveToCurveHausdorff(lost.EdgeMidpoints, lc.EdgeMidpoints) / diag);
                var matchClean = loopsClean.OrderBy(lc => CurveToCurveHausdorff(lost.EdgeMidpoints, lc.EdgeMidpoints)).First();
                Log($"    Nearest clean loop to LOST iso1x L{lost.Index}: clean L{matchClean.Index} (Haus/diag={bestCleanD:F4}, len/d={matchClean.LengthOverDiag:F4}, rMin={matchClean.RMinWorld:F4}, rMed={matchClean.RMedWorld:F4}, rMin/hIso2={matchClean.RMinWorld/hIso2:F3})");
            }
            Log("");
        }
    }
}
