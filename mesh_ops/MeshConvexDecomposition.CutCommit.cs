// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Threading;
using g3;

// Convex decomposition: the exact cut of a piece, its checks and the working frame
namespace gs
{
    public partial class MeshConvexDecomposition
    {
        // Farthest a repaired half may reach out of its convex hull, in units of the piece diagonal: below the contact tolerance of
        // the overlap test (1e-9 of the input's hull diameter).
        const double MaxCutCrossing = 1e-10;

        internal static bool TryCommitExactCut(
            DMesh3 piece,
            List<CuttingPlane> ranked,
            double volumeWeight,
            out List<DMesh3> negComps,
            out List<DMesh3> posComps,
            out int usedIndex,
            out string lastError,
            ref long exactCutAttempts,
            bool pastFilms = false,
            bool usePassengers = false,
            double passengerMargin = 0.0)
        {
            // The first plane that cuts with both halves within their hulls (MaxCutCrossing); if none of the first planes does, the
            // first that cuts at all.
            const int maxPlanes = 4;
            negComps = posComps = null;
            usedIndex = -1;
            lastError = null;
            int localAttempts = 0;
            double limit = MaxCutCrossing * UsedBounds(piece).DiagonalLength;
            for (int k = 0, first = 0; k < maxPlanes && (k == 0 || first < ranked.Count); ++k) {
                List<CuttingPlane> rest = k == 0 ? ranked : ranked.GetRange(first, ranked.Count - first);
                if (!TryCommitExactCutAnyCrossing(piece, rest, volumeWeight, out var nc, out var pc, out int index, out string err,
                        out double crossing, ref localAttempts, ref exactCutAttempts, pastFilms, usePassengers, passengerMargin)) {
                    if (k == 0)
                        lastError = err;
                    break;
                }
                if (k == 0 || crossing <= limit) {
                    negComps = nc;
                    posComps = pc;
                    usedIndex = first + index;
                }
                if (crossing <= limit)
                    break;
                first += index + 1;
            }
            return usedIndex >= 0;
        }

        const int MaxExactCutsPerSplit = 64;

        static bool TryCommitExactCutAnyCrossing(
            DMesh3 piece,
            List<CuttingPlane> ranked,
            double volumeWeight,
            out List<DMesh3> negComps,
            out List<DMesh3> posComps,
            out int usedIndex,
            out string lastError,
            out double crossing,
            ref int localAttempts,
            ref long exactCutAttempts,
            bool pastFilms,
            bool usePassengers,
            double passengerMargin)
        {
            if (!TryCommitExactCutAtPlane(piece, ranked, volumeWeight, out negComps, out posComps, out usedIndex, out lastError, out crossing, ref localAttempts, ref exactCutAttempts, usePassengers, passengerMargin))
                return false;
            if (!pastFilms)
                return true;
            // The corners of a face can lie further from its plane than the moved cuts reach (a slightly twisted or tilted face). Then a cut along it takes off
            // a film or a flat wedge, whose rounded corners make hulls overlap later. A cut just past the film leaves it on its part.
            double pieceVol = SignedVolume(piece);
            double diag = UsedBounds(piece).DiagonalLength;
            CuttingPlane cp = ranked[usedIndex];
            for (int side = 1; side >= -1; side -= 2) {
                double height = 0.0;
                foreach (DMesh3 film in side > 0 ? posComps : negComps) {
                    if (SignedVolume(film) > FilmShare * pieceVol) continue;
                    foreach (int vid in film.VertexIndices())
                        height = Math.Max(height, side * (film.GetVertex(vid).Dot(cp.Normal) - cp.Offset));
                }
                if (height <= 0.0 || height > MaxFilmHeight * diag || localAttempts >= MaxExactCutsPerSplit)
                    continue;
                // (the limit on moved is a safeguard: no input is known where a cut past a film crosses further)
                if (TryNudgedCut(piece, cp.Normal, cp.Offset + side * (height + 1e-6 * diag), 1e-7 * pieceVol, out var nc, out var pc, out _, out double moved, ref localAttempts, ref exactCutAttempts, usePassengers, passengerMargin)
                    && moved <= Math.Max(crossing, MaxCutCrossing * diag) && !HasFilm(nc, pieceVol) && !HasFilm(pc, pieceVol) && !JoinsParts(nc, pc, negComps, posComps, pieceVol)) {
                    negComps = nc;
                    posComps = pc;
                    crossing = moved;
                    break;
                }
            }
            return true;
        }

        // Share of the volume below which a part of a cut is a film, and the largest height of one that a moved cut leaves on its part (in diagonals of the
        // piece: well below the default threshold of 0.05).
        const double FilmShare = 1e-5;
        const double MaxFilmHeight = 0.01;

        static bool LeavesFilm(DMesh3 piece, List<DMesh3> nc, List<DMesh3> pc)
        {
            double pieceVol = SignedVolume(piece);
            return HasFilm(nc, pieceVol) || HasFilm(pc, pieceVol);
        }

        static bool HasFilm(List<DMesh3> parts, double pieceVol) => parts.Exists(m => SignedVolume(m) <= FilmShare * pieceVol);

        static bool TryCommitExactCutAtPlane(
            DMesh3 piece,
            List<CuttingPlane> ranked,
            double volumeWeight,
            out List<DMesh3> negComps,
            out List<DMesh3> posComps,
            out int usedIndex,
            out string lastError,
            out double crossing,
            ref int localAttempts,
            ref long exactCutAttempts,
            bool usePassengers,
            double passengerMargin)
        {
            const int maxAttemptsPerSplit = MaxExactCutsPerSplit;
            crossing = 0.0;
            negComps = null;
            posComps = null;
            usedIndex = -1;
            lastError = "no candidate planes";
            double diag = Math.Max(UsedBounds(piece).DiagonalLength, 1e-12);
            double pieceVol = SignedVolume(piece);
            double minSolidVol = 1e-7 * Math.Max(pieceVol, 1e-30);
            double[] mags = { 1e-6, 1e-5, 1e-4 };

            for (int i = 0; i < ranked.Count; ++i) {
                if (localAttempts >= maxAttemptsPerSplit) {
                    lastError = $"exceeded per-split exact-cut attempt cap ({maxAttemptsPerSplit})";
                    return false;
                }
                CuttingPlane cp = ranked[i];

                // On rotated concave-edge face planes with grazing float rounding, step toward the void side first
                // so the coplanar face is cleared cleanly instead of slicing a thin wafer off the adjacent wall.
                if (cp.IsConcaveEdge && cp.VoidSide != 0 && HasGrazingVertex(piece, cp.Normal, cp.Offset, diag)) {
                    double voidOff = cp.Offset + cp.VoidSide * 1e-6 * diag;
                    if (TryNudgedCut(piece, cp.Normal, voidOff, minSolidVol, out var ncV, out var pcV, out string errV, out crossing, ref localAttempts, ref exactCutAttempts, usePassengers, passengerMargin)) {
                        negComps = ncV;
                        posComps = pcV;
                        usedIndex = i;
                        lastError = null;
                        return true;
                    }
                    lastError = errV;
                    if (localAttempts >= maxAttemptsPerSplit) {
                        lastError = $"exceeded per-split exact-cut attempt cap ({maxAttemptsPerSplit})";
                        return false;
                    }
                }

                // First try the exact un-nudged plane (zero change on exact/axis-aligned cuts).
                localAttempts++;
                exactCutAttempts++;
                if (ExactPlaneCut(piece, cp.Normal, cp.Offset, out DMesh3 neg0, out DMesh3 pos0, out bool nonSplit, out string err0, out double cross0)) {
                    var nc0 = SplitAndReattachHalf(neg0, piece.HasTriangleGroups, usePassengers, passengerMargin);
                    var pc0 = SplitAndReattachHalf(pos0, piece.HasTriangleGroups, usePassengers, passengerMargin);
                    if (ValidateCutSides(nc0, pc0, minSolidVol, out lastError)) {
                        if (cp.IsConcaveEdge) {
                            double sc0 = ScoreCutComponents(nc0, pc0, volumeWeight);
                            if (sc0 > 1e-4 * diag) {
                                double delta = 1e-6 * diag;
                                List<DMesh3> ncP = null, pcP = null, ncM = null, pcM = null;
                                double crP = 0.0, crM = 0.0;
                                bool okP = localAttempts < maxAttemptsPerSplit && TryNudgedCut(piece, cp.Normal, cp.Offset + delta, minSolidVol, out ncP, out pcP, out _, out crP, ref localAttempts, ref exactCutAttempts, usePassengers, passengerMargin);
                                bool okM = localAttempts < maxAttemptsPerSplit && TryNudgedCut(piece, cp.Normal, cp.Offset - delta, minSolidVol, out ncM, out pcM, out _, out crM, ref localAttempts, ref exactCutAttempts, usePassengers, passengerMargin);
                                double bestSc = double.PositiveInfinity;
                                List<DMesh3> bestNc = null, bestPc = null;
                                if (okP && !JoinsParts(ncP, pcP, nc0, pc0, pieceVol)) {
                                    double scP = ScoreCutComponents(ncP, pcP, volumeWeight);
                                    if (scP < bestSc) { bestSc = scP; bestNc = ncP; bestPc = pcP; crossing = crP; }
                                }
                                if (okM && !JoinsParts(ncM, pcM, nc0, pc0, pieceVol)) {
                                    double scM = ScoreCutComponents(ncM, pcM, volumeWeight);
                                    if (scM < bestSc) { bestSc = scM; bestNc = ncM; bestPc = pcM; crossing = crM; }
                                }
                                if (bestNc != null && bestSc < 0.92 * sc0) {
                                    negComps = bestNc;
                                    posComps = bestPc;
                                    usedIndex = i;
                                    lastError = null;
                                    return true;
                                }
                            }
                        }
                        crossing = cross0;
                        negComps = nc0;
                        posComps = pc0;
                        usedIndex = i;
                        lastError = null;
                        return true;
                    }
                } else {
                    lastError = err0;
                    if (nonSplit)
                        continue; // non-splitting plane; try next ranked candidate immediately
                }

                // Compare symmetric (+mag, -mag) nudges so grazing rotated coplanar cuts step to the convex side.
                for (int mi = 0; mi < mags.Length; ++mi) {
                    if (localAttempts >= maxAttemptsPerSplit) {
                        lastError = $"exceeded per-split exact-cut attempt cap ({maxAttemptsPerSplit})";
                        return false;
                    }
                    double delta = mags[mi] * diag;
                    bool okP = TryNudgedCut(piece, cp.Normal, cp.Offset + delta, minSolidVol, out var ncP, out var pcP, out string errP, out double crP, ref localAttempts, ref exactCutAttempts, usePassengers, passengerMargin);
                    List<DMesh3> ncM = null, pcM = null;
                    string errM = null;
                    double crM = 0.0;
                    bool okM = localAttempts < maxAttemptsPerSplit && TryNudgedCut(piece, cp.Normal, cp.Offset - delta, minSolidVol, out ncM, out pcM, out errM, out crM, ref localAttempts, ref exactCutAttempts, usePassengers, passengerMargin);
                    if (okP && okM) {
                        double scP = ScoreCutComponents(ncP, pcP, volumeWeight);
                        double scM = ScoreCutComponents(ncM, pcM, volumeWeight);
                        int cmp = scP.CompareTo(scM);
                        bool pickPlus = cmp < 0 || (cmp == 0 && (ncP.Count + pcP.Count) <= (ncM.Count + pcM.Count));
                        crossing = pickPlus ? crP : crM;
                        negComps = pickPlus ? ncP : ncM;
                        posComps = pickPlus ? pcP : pcM;
                        usedIndex = i;
                        lastError = null;
                        return true;
                    }
                    if (okP) {
                        crossing = crP;
                        negComps = ncP;
                        posComps = pcP;
                        usedIndex = i;
                        lastError = null;
                        return true;
                    }
                    if (okM) {
                        crossing = crM;
                        negComps = ncM;
                        posComps = pcM;
                        usedIndex = i;
                        lastError = null;
                        return true;
                    }
                    lastError = errM ?? errP;
                }
            }
            return false;
        }

        static bool TryNudgedCut(
            DMesh3 piece, Vector3d normal, double offset, double minSolidVol,
            out List<DMesh3> nc, out List<DMesh3> pc, out string error, out double crossing,
            ref int localAttempts, ref long exactCutAttempts,
            bool usePassengers, double passengerMargin)
        {
            nc = null;
            pc = null;
            localAttempts++;
            exactCutAttempts++;
            if (!ExactPlaneCut(piece, normal, offset, out DMesh3 neg, out DMesh3 pos, out _, out error, out crossing))
                return false;
            var negList = SplitAndReattachHalf(neg, piece.HasTriangleGroups, usePassengers, passengerMargin);
            var posList = SplitAndReattachHalf(pos, piece.HasTriangleGroups, usePassengers, passengerMargin);
            if (!ValidateCutSides(negList, posList, minSolidVol, out error))
                return false;
            nc = negList;
            pc = posList;
            return true;
        }

        static bool ValidateCutSides(List<DMesh3> nc, List<DMesh3> pc, double minSolidVol, out string error)
        {
            if (nc.Count == 0 || pc.Count == 0) {
                error = "exact cut produced an empty solid half";
                return false;
            }
            for (int k = 0; k < nc.Count; ++k)
                if (!ValidateCutComponent(nc[k], minSolidVol, out error)) return false;
            for (int k = 0; k < pc.Count; ++k)
                if (!ValidateCutComponent(pc[k], minSolidVol, out error)) return false;
            error = null;
            return true;
        }

        // Does a cut moved by a rounding step leave parts joined that the cut at the plane itself separates? The plane lies in a face then, and the
        // moved cut leaves a film of that face under them. The score adds up the parts, so it prefers one joined part to many clean ones.
        // Films (FilmShare) are not counted: a moved cut is there to avoid such films.
        internal static bool JoinsParts(List<DMesh3> nc, List<DMesh3> pc, List<DMesh3> nc0, List<DMesh3> pc0, double pieceVol)
        {
            int Count(List<DMesh3> parts) => parts.FindAll(m => SignedVolume(m) > FilmShare * pieceVol).Count;
            return Count(nc) < Count(nc0) || Count(pc) < Count(pc0);
        }

        static double ScoreCutComponents(List<DMesh3> nc, List<DMesh3> pc, double volumeWeight)
        {
            double worst = 0.0;
            double sum = 0.0;
            for (int k = 0; k < nc.Count; ++k) {
                double c = ComputeProbeConcavity(ProbePiece.FromDMesh(nc[k]), volumeWeight, 128, computeHb: true, computeDir2: false).Concavity;
                if (c > worst) worst = c;
                sum += c;
            }
            for (int k = 0; k < pc.Count; ++k) {
                double c = ComputeProbeConcavity(ProbePiece.FromDMesh(pc[k]), volumeWeight, 128, computeHb: true, computeDir2: false).Concavity;
                if (c > worst) worst = c;
                sum += c;
            }
            return worst + 0.5 * sum;
        }

        static bool HasGrazingVertex(DMesh3 piece, Vector3d normal, double offset, double diag)
        {
            double tol = 1e-11 * diag;
            foreach (int vid in UsedVertexIdsSorted(piece)) {
                double d = Math.Abs(piece.GetVertex(vid).Dot(normal) - offset);
                if (d > 0.0 && d < tol)
                    return true;
            }
            return false;
        }

        // The hull without its flat triangles (area as in MeshRobustRepair.NotCleanReason, relative to the hull's diagonal). The exact hull
        // keeps a vertex that lies on an edge between two others up to rounding, and the triangle there has no usable normal. For such a
        // middle vertex (at most 1e-8 diagonals from the edge) the other hull vertices are moved out from their centre by twice that
        // distance, at least 1e-9 diagonals, so that it comes inside, and the hull is computed again. The given vertices stay in the point
        // set, so the new hull contains the given one exactly. The new hull is used only if it has fewer flat triangles and no more
        // vertices (far from the origin the rounding of the moved vertices can make it worse). moved: how far the new hull can reach out
        // of the given one (0: the given hull is returned). unitExp: the exponent of the work frame, so that lengths are about 1.
        internal static ConvexHull3 LeaveOutFlatVertices(ConvexHull3 hull, int unitExp, out double moved)
        {
            moved = 0.0;
            var given = hull.HullVertices;
            Vector3d origin = given[0];
            Func<Vector3d, Vector3d> unit = v => {
                Vector3d d = v - origin;
                return new Vector3d(ExactPoint3.ScaleB(d.x, -unitExp), ExactPoint3.ScaleB(d.y, -unitExp), ExactPoint3.ScaleB(d.z, -unitExp));
            };
            var middles = new HashSet<Vector3d>();
            ConvexHull3 current = hull;
            double reach = 0.0;                     // in unit lengths
            int flatBefore = 0;
            for (int round = 0; round <= 4; ++round) {
                DMesh3 m = current.Result;
                AxisAlignedBox3d box = AxisAlignedBox3d.Empty;
                foreach (Vector3d v in current.HullVertices)
                    box.Contain(unit(v));
                double diag = box.DiagonalLength;
                var drop = new HashSet<Vector3d>();
                double highest = 0.0;
                int flat = 0;
                foreach (int tid in m.TriangleIndices()) {
                    Index3i t = m.GetTriangle(tid);
                    Vector3d a = m.GetVertex(t.a), b = m.GetVertex(t.b), c = m.GetVertex(t.c);
                    Vector3d ua = unit(a), ub = unit(b), uc = unit(c);
                    double twice = (ub - ua).Cross(uc - ua).Length;
                    if (!(0.5 * twice < 1e-12 * diag * diag))
                        continue;
                    flat++;
                    // the middle vertex is opposite to the longest edge
                    double ab = ua.Distance(ub), bc = ub.Distance(uc), ca = uc.Distance(ua);
                    Vector3d middle = c;
                    double longest = ab;
                    if (bc > longest) { middle = a; longest = bc; }
                    if (ca > longest) { middle = b; longest = ca; }
                    if (!(twice / longest <= 1e-8 * diag))
                        continue;
                    drop.Add(middle);
                    highest = Math.Max(highest, twice / longest);
                }
                if (round == 0)
                    flatBefore = flat;
                if (round == 4 || drop.Count == 0) {
                    if (current == hull || flat >= flatBefore || current.HullVertices.Length > given.Length)
                        return hull;
                    break;
                }
                middles.UnionWith(drop);

                var kept = new List<Vector3d>();
                Vector3d sum = Vector3d.Zero;
                foreach (Vector3d v in current.HullVertices) {
                    if (middles.Contains(v))
                        continue;
                    kept.Add(v);
                    sum += unit(v);
                }
                if (kept.Count == 0)
                    return hull;
                Vector3d centre = sum / kept.Count;
                double step = Math.Max(1e-9 * diag, 2.0 * highest);
                var points = new List<Vector3d>(given);
                double farthest = 0.0;
                foreach (Vector3d v in kept) {
                    Vector3d away = unit(v) - centre;
                    Vector3d d = away * (step / away.Length);
                    Vector3d w = v + new Vector3d(ExactPoint3.ScaleB(d.x, unitExp), ExactPoint3.ScaleB(d.y, unitExp), ExactPoint3.ScaleB(d.z, unitExp));
                    // how far the vertex went as it is stored: far from the origin the rounding is not small against the step
                    farthest = Math.Max(farthest, unit(w).Distance(unit(v)));
                    points.Add(w);
                }
                var next = new ConvexHull3(points) { BuildMesh = true, MergeCoplanarFaces = true };
                if (!next.Compute() || next.Result == null)
                    return hull;
                current = next;
                reach += farthest;
            }
            // (the factor covers the rounding of the distances)
            moved = ExactPoint3.ScaleB(reach, unitExp) * (1.0 + 1e-12);
            return current;
        }

        internal static bool IsHullConvexAndClean(DMesh3 hull)
        {
            if (hull == null || hull.TriangleCount < 4)
                return false;
            if (!ConvexHull3.IsClosedMeshConvex(hull))
                return false;
            var defects = MeshRobustRepair.FindDefects(hull, checkSelfIntersections: true);
            return (defects & ~MeshRobustRepair.Defects.DegenerateTriangles) == MeshRobustRepair.Defects.None;
        }

        static bool ValidateCutComponent(DMesh3 comp, double minSolidVol, out string error)
        {
            double v = SignedVolume(comp);
            if (v < minSolidVol) {
                error = $"grazing cut produced dust component (volume {v:G3} < {minSolidVol:G3})";
                return false;
            }
            var ch = new ConvexHull3(comp) { BuildMesh = true, MergeCoplanarFaces = true };
            if (!ch.Compute() || ch.Result == null) {
                error = "component convex hull failed: " + ch.Error;
                return false;
            }
            if (!IsHullConvexAndClean(ch.Result)) {
                var defects = MeshRobustRepair.FindDefects(ch.Result, checkSelfIntersections: true) & ~MeshRobustRepair.Defects.DegenerateTriangles;
                error = "component hull not convex/clean: " + defects;
                return false;
            }
            error = null;
            return true;
        }

        // Separate edge-connected shells; keep negative-volume inner cavities attached to their smallest
        // enclosing positive-volume shell (exact ray parity via DMeshAABBTree3 winding number).
        internal static List<DMesh3> SplitCavityAwareSolids(DMesh3 mesh)
        {
            var shells = ExtractConnectedShells(mesh);
            if (shells.Count <= 1)
                return shells;

            var posShells = new List<(DMesh3 Mesh, double Vol, AxisAlignedBox3d Bounds, DMeshAABBTree3 Tree)>();
            var negShells = new List<(DMesh3 Mesh, double Vol, Vector3d SamplePt)>();

            for (int i = 0; i < shells.Count; ++i) {
                DMesh3 s = shells[i];
                double v = SignedVolume(s);
                if (v > 0.0) {
                    posShells.Add((s, v, UsedBounds(s), null));
                } else if (v < 0.0) {
                    int firstVid = UsedVertexIdsSorted(s)[0];
                    negShells.Add((s, v, s.GetVertex(firstVid)));
                }
            }

            if (negShells.Count == 0) {
                var result = new List<DMesh3>(posShells.Count);
                for (int i = 0; i < posShells.Count; ++i)
                    result.Add(posShells[i].Mesh);
                return result;
            }

            // Attach each cavity to its smallest-volume enclosing positive shell. All owners are found first: attaching changes the
            // mesh of the owner, and its tree cannot be asked about the next cavity then.
            var owners = new int[negShells.Count];
            for (int ni = 0; ni < negShells.Count; ++ni) {
                Vector3d q = negShells[ni].SamplePt;
                int bestOwner = -1;
                double bestVol = double.PositiveInfinity;
                for (int pi = 0; pi < posShells.Count; ++pi) {
                    var ps = posShells[pi];
                    if (ps.Vol >= bestVol || !ps.Bounds.Contains(q))
                        continue;
                    if (ps.Tree == null) {
                        ps.Tree = new DMeshAABBTree3(ps.Mesh, autoBuild: true);
                        posShells[pi] = ps;
                    }
                    if (ps.Tree.WindingNumber(q) > 0.5) {
                        bestVol = ps.Vol;
                        bestOwner = pi;
                    }
                }
                owners[ni] = bestOwner;
            }
            for (int ni = 0; ni < negShells.Count; ++ni) {
                if (owners[ni] >= 0) {
                    DMesh3 dst = posShells[owners[ni]].Mesh;
                    DMesh3 src = negShells[ni].Mesh;
                    if (dst.HasTriangleGroups)
                        AppendMeshWithGroup(dst, src, overrideGroup: -1);
                    else
                        MeshEditor.Append(dst, src);
                }
            }

            var outSolids = new List<DMesh3>(posShells.Count);
            for (int i = 0; i < posShells.Count; ++i)
                outSolids.Add(posShells[i].Mesh);
            return outSolids;
        }

        static List<DMesh3> ExtractConnectedShells(DMesh3 mesh)
        {
            var comps = new MeshConnectedComponents(mesh);
            comps.FindConnectedT();
            int n = comps.Count;
            var list = new List<DMesh3>(n);
            if (n <= 1) {
                if (mesh.TriangleCount > 0)
                    list.Add(new DMesh3(mesh));
                return list;
            }
            bool keepGroups = mesh.HasTriangleGroups;
            for (int i = 0; i < n; ++i) {
                int[] tris = comps[i].Indices;
                var sub = DMesh3.WithoutNormals();
                if (keepGroups)
                    sub.EnableTriangleGroups(0);
                var map = new Dictionary<int, int>();
                for (int k = 0; k < tris.Length; ++k) {
                    Index3i t = mesh.GetTriangle(tris[k]);
                    int a = MapSub(t.a), b = MapSub(t.b), c = MapSub(t.c);
                    if (keepGroups)
                        sub.AppendTriangle(a, b, c, mesh.GetTriangleGroup(tris[k]));
                    else
                        sub.AppendTriangle(a, b, c);
                }
                list.Add(sub);

                int MapSub(int v)
                {
                    if (map.TryGetValue(v, out int nv)) return nv;
                    nv = sub.AppendVertex(mesh.GetVertex(v));
                    map[v] = nv;
                    return nv;
                }
            }
            return list;
        }

        // Passenger rule (#4710): a solid with at most 1 % of a host solid's volume whose vertices all lie inside
        // the host's convex hull or at most 0.25 * tau outside it travels with that host as one piece.
        const double PassengerVolumeShare = 0.01;
        const double PassengerMarginShare = 0.25;
        const int HostTriangleGroup = 0;
        const int PassengerTriangleGroup = 1;
        const int CutCapTriangleGroup = 2;

        static void AppendMeshWithGroup(DMesh3 dst, DMesh3 src, int overrideGroup)
        {
            bool useGroups = dst.HasTriangleGroups;
            var map = new Dictionary<int, int>(src.VertexCount);
            foreach (int tid in src.TriangleIndices()) {
                Index3i t = src.GetTriangle(tid);
                int a = MapV(t.a), b = MapV(t.b), c = MapV(t.c);
                if (useGroups) {
                    int g = overrideGroup >= 0 ? overrideGroup : (src.HasTriangleGroups ? src.GetTriangleGroup(tid) : HostTriangleGroup);
                    dst.AppendTriangle(a, b, c, g);
                } else {
                    dst.AppendTriangle(a, b, c);
                }
            }

            int MapV(int v)
            {
                if (map.TryGetValue(v, out int nv)) return nv;
                nv = dst.AppendVertex(src.GetVertex(v));
                map[v] = nv;
                return nv;
            }
        }

        static bool IsPassengerComponent(DMesh3 comp)
        {
            if (!comp.HasTriangleGroups)
                return false;
            int g0 = 0, g1 = 0;
            foreach (int tid in comp.TriangleIndices()) {
                int g = comp.GetTriangleGroup(tid);
                if (g == HostTriangleGroup) g0++;
                else if (g == PassengerTriangleGroup) g1++;
            }
            return g1 > 0 && g0 == 0;
        }

        static bool HasHostAndPassengerTriangles(DMesh3 comp)
        {
            if (!comp.HasTriangleGroups)
                return false;
            bool hasHost = false, hasPass = false;
            foreach (int tid in comp.TriangleIndices()) {
                int g = comp.GetTriangleGroup(tid);
                if (g == HostTriangleGroup) hasHost = true;
                else if (g == PassengerTriangleGroup) hasPass = true;
                if (hasHost && hasPass)
                    return true;
            }
            return false;
        }

        sealed class HostHullInfo
        {
            public DMesh3 Mesh;
            public double Vol;
            public AxisAlignedBox3d Box;
            public ConvexHull3 Hull;
            public double HullVol;
            public Vector3d[] FacetNormals;
            public Vector3d[] FacetOrigins;
            public Vector3d[] FacetTriA, FacetTriB, FacetTriC;
            public bool HasNeedleFacet;
            public DMeshAABBTree3 HullTree;
            public bool HullComputed;

            public bool EnsureHull()
            {
                if (HullComputed)
                    return Hull != null;
                HullComputed = true;
                var ch = new ConvexHull3(Mesh) { BuildMesh = true, MergeCoplanarFaces = true };
                if (!ch.Compute() || ch.Result == null || ch.HullFacets == null || ch.HullFacets.Length < 4)
                    return false;
                Hull = ch;
                HullVol = ch.Volume;
                Vector3d[] verts = ch.HullVertices;
                int nF = ch.HullFacets.Length;
                var nList = new List<Vector3d>(nF);
                var origList = new List<Vector3d>(nF);
                var taList = new List<Vector3d>(nF);
                var tbList = new List<Vector3d>(nF);
                var tcList = new List<Vector3d>(nF);
                for (int fi = 0; fi < nF; ++fi) {
                    int[] f = ch.HullFacets[fi];
                    Vector3d p0 = verts[f[0]];
                    double bestSin = 0.0;
                    int bestK = 0;
                    Vector3d bestCross = Vector3d.Zero;
                    for (int k = 1; k + 1 < f.Length; ++k) {
                        Vector3d e1 = verts[f[k]] - p0;
                        Vector3d e2 = verts[f[k + 1]] - p0;
                        Vector3d cr = e1.Cross(e2);
                        double len = cr.Length;
                        double denom = e1.Length * e2.Length;
                        if (denom > 0.0 && len / denom > bestSin) {
                            bestSin = len / denom;
                            bestK = k;
                            bestCross = cr;
                        }
                    }
                    if (bestK == 0) {
                        for (int k = 1; k + 1 < f.Length && bestK == 0; ++k)
                            if (!AreCollinear(p0, verts[f[k]], verts[f[k + 1]]))
                                bestK = k;
                        if (bestK == 0)
                            continue;
                    }
                    taList.Add(p0);
                    tbList.Add(verts[f[bestK]]);
                    tcList.Add(verts[f[bestK + 1]]);
                    if (bestSin >= 1e-6) {
                        Vector3d n = bestCross / bestCross.Length;
                        nList.Add(n);
                        origList.Add(p0);
                    } else {
                        HasNeedleFacet = true;
                    }
                }
                FacetNormals = nList.ToArray();
                FacetOrigins = origList.ToArray();
                FacetTriA = taList.ToArray();
                FacetTriB = tbList.ToArray();
                FacetTriC = tcList.ToArray();
                return true;
            }

            public bool ContainsWithinMargin(DMesh3 cand, AxisAlignedBox3d candBox, double margin)
            {
                AxisAlignedBox3d exp = Box;
                exp.Expand(margin);
                if (candBox.Min.x < exp.Min.x || candBox.Max.x > exp.Max.x ||
                    candBox.Min.y < exp.Min.y || candBox.Max.y > exp.Max.y ||
                    candBox.Min.z < exp.Min.z || candBox.Max.z > exp.Max.z)
                    return false;
                if (!EnsureHull())
                    return false;
                double diag = Math.Max(Box.DiagonalLength, 1e-12);
                double safeIn = -1e-9 * diag;
                double safeOut = margin + 1e-9 * Math.Max(margin, diag);
                foreach (int vid in cand.VertexIndices()) {
                    if (cand.GetVtxTriangleCount(vid) == 0)
                        continue;
                    Vector3d v = cand.GetVertex(vid);
                    double maxSigned = double.NegativeInfinity;
                    for (int f = 0; f < FacetNormals.Length; ++f) {
                        double d = FacetNormals[f].Dot(v - FacetOrigins[f]);
                        if (d > maxSigned) maxSigned = d;
                    }
                    if (maxSigned > safeOut)
                        return false;
                    if (!HasNeedleFacet && maxSigned <= safeIn)
                        continue;
                    bool strictlyInsideOrOn = true;
                    for (int f = 0; f < FacetTriA.Length; ++f) {
                        if (ExactPredicates.Orient3d(FacetTriA[f], FacetTriB[f], FacetTriC[f], v) > 0) {
                            strictlyInsideOrOn = false;
                            break;
                        }
                    }
                    if (strictlyInsideOrOn)
                        continue;
                    if (margin <= 0.0)
                        return false;
                    if (HullTree == null)
                        HullTree = new DMeshAABBTree3(Hull.Result, autoBuild: true);
                    int nearestTid = HullTree.FindNearestTriangle(v, out double distSq);
                    if (nearestTid == DMesh3.InvalidID || distSq > margin * margin)
                        return false;
                }
                return true;
            }
        }

        // Full passenger rule (input and after cuts when the input has passengers): solid j is a passenger of host i iff
        // Vol(j) <= 0.01 * Vol(i) and every vertex of j lies inside CH(i) or at most `margin` (0.25 * tau) outside it.
        // Tie-break: smallest HullVol(i), then lower index i. Chains resolve to the root non-passenger host
        // (verified within `margin`, otherwise smallest directly qualifying non-passenger host).
        internal static List<DMesh3> AttachPassengersFull(List<DMesh3> solids, double margin, out int passengerCount)
        {
            passengerCount = 0;
            int n = solids.Count;
            if (n <= 1)
                return solids;

            var infos = new HostHullInfo[n];
            for (int i = 0; i < n; ++i) {
                infos[i] = new HostHullInfo {
                    Mesh = solids[i],
                    Vol = SignedVolume(solids[i]),
                    Box = UsedBounds(solids[i])
                };
            }

            var hostOf = new int[n];
            for (int j = 0; j < n; ++j)
                hostOf[j] = -1;

            for (int j = 0; j < n; ++j) {
                if (infos[j].Vol <= 0.0)
                    continue;
                int bestHost = -1;
                double bestHVol = double.PositiveInfinity;
                for (int i = 0; i < n; ++i) {
                    if (i == j || infos[i].Vol <= 0.0 || infos[j].Vol > PassengerVolumeShare * infos[i].Vol)
                        continue;
                    AxisAlignedBox3d exp = infos[i].Box;
                    exp.Expand(margin);
                    AxisAlignedBox3d bj = infos[j].Box;
                    if (bj.Min.x < exp.Min.x || bj.Max.x > exp.Max.x ||
                        bj.Min.y < exp.Min.y || bj.Max.y > exp.Max.y ||
                        bj.Min.z < exp.Min.z || bj.Max.z > exp.Max.z)
                        continue;
                    if (!infos[i].EnsureHull())
                        continue;
                    if (infos[i].HullVol > bestHVol || (infos[i].HullVol == bestHVol && i > bestHost))
                        continue;
                    if (infos[i].ContainsWithinMargin(solids[j], bj, margin)) {
                        bestHost = i;
                        bestHVol = infos[i].HullVol;
                    }
                }
                hostOf[j] = bestHost;
            }

            // Resolve chains to root non-passenger hosts (acyclic because Vol > 0 strictly increases by >= 100x).
            var rootHost = new int[n];
            for (int j = 0; j < n; ++j) {
                int h = hostOf[j];
                if (h < 0) {
                    rootHost[j] = -1;
                    continue;
                }
                int r = h;
                while (hostOf[r] >= 0)
                    r = hostOf[r];
                if (r != h && !infos[r].ContainsWithinMargin(solids[j], infos[j].Box, margin)) {
                    // Fallback: smallest directly qualifying non-passenger host
                    int alt = -1;
                    double altVol = double.PositiveInfinity;
                    for (int i = 0; i < n; ++i) {
                        if (hostOf[i] >= 0 || i == j || infos[i].Vol <= 0.0 || infos[j].Vol > PassengerVolumeShare * infos[i].Vol)
                            continue;
                        if (!infos[i].EnsureHull()) continue;
                        if (infos[i].HullVol > altVol || (infos[i].HullVol == altVol && i > alt)) continue;
                        if (infos[i].ContainsWithinMargin(solids[j], infos[j].Box, margin)) {
                            alt = i;
                            altVol = infos[i].HullVol;
                        }
                    }
                    r = alt;
                }
                rootHost[j] = r;
                if (r >= 0)
                    passengerCount++;
            }

            if (passengerCount == 0)
                return solids;

            // Assemble combined host meshes (only hosts with >= 1 attached passenger get TriangleGroups enabled).
            var attachedByHost = new List<int>[n];
            for (int j = 0; j < n; ++j) {
                int r = rootHost[j];
                if (r >= 0) {
                    if (attachedByHost[r] == null) attachedByHost[r] = new List<int>();
                    attachedByHost[r].Add(j);
                }
            }

            var result = new List<DMesh3>(n - passengerCount);
            for (int i = 0; i < n; ++i) {
                if (rootHost[i] >= 0)
                    continue;
                if (attachedByHost[i] == null) {
                    result.Add(solids[i]);
                } else {
                    DMesh3 comb = new DMesh3(solids[i]);
                    if (!comb.HasTriangleGroups)
                        comb.EnableTriangleGroups(HostTriangleGroup);
                    foreach (int pj in attachedByHost[i])
                        AppendMeshWithGroup(comb, solids[pj], overrideGroup: PassengerTriangleGroup);
                    result.Add(comb);
                }
            }
            return result;
        }

        static List<DMesh3> SplitAndReattachHalf(DMesh3 half, bool parentHadGroups, bool usePassengers, double passengerMargin)
        {
            var comps = SplitCavityAwareSolids(half);
            if (!usePassengers)
                return comps;

            if (comps.Count <= 1) {
                if (comps.Count == 1 && comps[0].HasTriangleGroups && !HasHostAndPassengerTriangles(comps[0]))
                    comps[0].DiscardTriangleGroups();
                return comps;
            }

            // Step A: separate tagged passenger pieces (group 1) from host pieces (group 0 / untagged)
            // and re-attach each tagged passenger to the host on this side whose hull contains it within margin.
            var hosts = new List<DMesh3>();
            var passPieces = new List<DMesh3>();
            if (parentHadGroups) {
                for (int i = 0; i < comps.Count; ++i) {
                    if (IsPassengerComponent(comps[i]))
                        passPieces.Add(comps[i]);
                    else
                        hosts.Add(comps[i]);
                }
            } else {
                hosts.AddRange(comps);
            }

            var afterStepA = new List<DMesh3>(hosts.Count + passPieces.Count);
            if (passPieces.Count > 0 && hosts.Count > 0) {
                var hostInfos = new HostHullInfo[hosts.Count];
                for (int i = 0; i < hosts.Count; ++i) {
                    hostInfos[i] = new HostHullInfo {
                        Mesh = hosts[i],
                        Vol = SignedVolume(hosts[i]),
                        Box = UsedBounds(hosts[i])
                    };
                }
                var attached = new List<DMesh3>[hosts.Count];
                var standalone = new List<DMesh3>();

                for (int p = 0; p < passPieces.Count; ++p) {
                    DMesh3 pm = passPieces[p];
                    AxisAlignedBox3d pb = UsedBounds(pm);
                    int bestH = -1;
                    double bestHVol = double.PositiveInfinity;
                    for (int h = 0; h < hosts.Count; ++h) {
                        AxisAlignedBox3d exp = hostInfos[h].Box;
                        exp.Expand(passengerMargin);
                        if (pb.Min.x < exp.Min.x || pb.Max.x > exp.Max.x ||
                            pb.Min.y < exp.Min.y || pb.Max.y > exp.Max.y ||
                            pb.Min.z < exp.Min.z || pb.Max.z > exp.Max.z)
                            continue;
                        if (!hostInfos[h].EnsureHull())
                            continue;
                        if (hostInfos[h].HullVol > bestHVol || (hostInfos[h].HullVol == bestHVol && h > bestH))
                            continue;
                        if (hostInfos[h].ContainsWithinMargin(pm, pb, passengerMargin)) {
                            bestH = h;
                            bestHVol = hostInfos[h].HullVol;
                        }
                    }
                    if (bestH >= 0) {
                        if (attached[bestH] == null) attached[bestH] = new List<DMesh3>();
                        attached[bestH].Add(pm);
                    } else {
                        pm.DiscardTriangleGroups();
                        standalone.Add(pm);
                    }
                }

                for (int h = 0; h < hosts.Count; ++h) {
                    if (attached[h] == null) {
                        if (hosts[h].HasTriangleGroups)
                            hosts[h].DiscardTriangleGroups();
                        afterStepA.Add(hosts[h]);
                    } else {
                        DMesh3 comb = new DMesh3(hosts[h]);
                        if (!comb.HasTriangleGroups)
                            comb.EnableTriangleGroups(HostTriangleGroup);
                        else {
                            // Normalize host + host-cap triangles to HostTriangleGroup before appending passengers.
                            foreach (int tid in comb.TriangleIndices())
                                comb.SetTriangleGroup(tid, HostTriangleGroup);
                        }
                        foreach (DMesh3 pm in attached[h])
                            AppendMeshWithGroup(comb, pm, overrideGroup: PassengerTriangleGroup);
                        afterStepA.Add(comb);
                    }
                }
                afterStepA.AddRange(standalone);
            } else {
                for (int i = 0; i < hosts.Count; ++i) {
                    if (hosts[i].HasTriangleGroups)
                        hosts[i].DiscardTriangleGroups();
                    afterStepA.Add(hosts[i]);
                }
                for (int i = 0; i < passPieces.Count; ++i) {
                    passPieces[i].DiscardTriangleGroups();
                    afterStepA.Add(passPieces[i]);
                }
            }

            if (afterStepA.Count <= 1)
                return afterStepA;

            // Step B: also apply the full passenger rule to all cut-created components on this side.
            return AttachPassengersFull(afterStepA, passengerMargin, out _);
        }

        static double ComputeHullDiameter(Vector3d[] hullVerts)
        {
            double maxDistSq = 0.0;
            for (int i = 0; i < hullVerts.Length; ++i) {
                Vector3d a = hullVerts[i];
                for (int j = i + 1; j < hullVerts.Length; ++j) {
                    double dSq = a.DistanceSquared(hullVerts[j]);
                    if (dSq > maxDistSq)
                        maxDistSq = dSq;
                }
            }
            return Math.Sqrt(maxDistSq);
        }

        // Exact IEEE-754 base-2 exponent (netstandard2.0 compatible replacement for Math.ILogB).
        internal static int BinaryExponent(double x)
        {
            double ax = Math.Abs(x);
            long bits = BitConverter.DoubleToInt64Bits(ax);
            int expBits = (int)((bits >> 52) & 0x7FFL);
            if (expBits == 0) {
                // Subnormal: normalize by multiplying by 2^64
                bits = BitConverter.DoubleToInt64Bits(ax * 18446744073709551616.0);
                return (int)((bits >> 52) & 0x7FFL) - 1023 - 64;
            }
            return expBits - 1023;
        }

        static DMesh3 ToWorkingFrame(DMesh3 src, Vector3d center, int frameExp)
        {
            var dst = DMesh3.WithoutNormals();
            var map = new Dictionary<int, int>(src.VertexCount);
            foreach (int tid in src.TriangleIndices()) {
                Index3i t = src.GetTriangle(tid);
                dst.AppendTriangle(MapV(t.a), MapV(t.b), MapV(t.c));
            }
            return dst;

            int MapV(int vid)
            {
                if (map.TryGetValue(vid, out int nv)) return nv;
                Vector3d p = src.GetVertex(vid);
                nv = dst.AppendVertex(new Vector3d(
                    ExactPoint3.ScaleB(p.x - center.x, -frameExp),
                    ExactPoint3.ScaleB(p.y - center.y, -frameExp),
                    ExactPoint3.ScaleB(p.z - center.z, -frameExp)));
                map[vid] = nv;
                return nv;
            }
        }

        static DMesh3 FromWorkingFrame(DMesh3 src, Vector3d center, int frameExp)
        {
            var dst = DMesh3.WithoutNormals();
            var map = new Dictionary<int, int>(src.VertexCount);
            foreach (int tid in src.TriangleIndices()) {
                Index3i t = src.GetTriangle(tid);
                dst.AppendTriangle(MapV(t.a), MapV(t.b), MapV(t.c));
            }
            return dst;

            int MapV(int vid)
            {
                if (map.TryGetValue(vid, out int nv)) return nv;
                Vector3d p = src.GetVertex(vid);
                nv = dst.AppendVertex(new Vector3d(
                    ExactPoint3.ScaleB(p.x, frameExp) + center.x,
                    ExactPoint3.ScaleB(p.y, frameExp) + center.y,
                    ExactPoint3.ScaleB(p.z, frameExp) + center.z));
                map[vid] = nv;
                return nv;
            }
        }

        static string CanonicalMeshKey(DMesh3 m)
        {
            AxisAlignedBox3d b = UsedBounds(m);
            Vector3d c = b.Center;
            return string.Format(System.Globalization.CultureInfo.InvariantCulture,
                "{0:D8}:{1:R}:{2:R}:{3:R}", m.TriangleCount, c.x, c.y, c.z);
        }

        internal static double SignedVolume(DMesh3 mesh)
        {
            AxisAlignedBox3d b = UsedBounds(mesh);
            if (b.Max.x < b.Min.x) return 0.0;
            Vector3d o = b.Center;
            double v6 = 0.0;
            foreach (int tid in mesh.TriangleIndices()) {
                Index3i t = mesh.GetTriangle(tid);
                Vector3d a = mesh.GetVertex(t.a) - o;
                Vector3d c = mesh.GetVertex(t.b) - o;
                Vector3d d = mesh.GetVertex(t.c) - o;
                v6 += a.Dot(c.Cross(d));
            }
            return v6 / 6.0;
        }
    }
}
