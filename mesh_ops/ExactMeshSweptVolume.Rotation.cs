// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using g3.CoreMathPort;
using System.Threading;
using gs;

namespace g3
{
    // The sweep of a tool that turns: docs/algorithms/SWEPT_VOLUME_ALGORITHM.md. All lengths in the work frame: the way and the tool scaled by a power of two to an extent of about 1.
    public partial class ExactMeshSweptVolume
    {
        // positions of the tool and of hull points are multiples of this: a corner and a tangent point move by less than one of it
        const double PositionGrid = 1.0 / (1L << 44);
        // a face that moves outwards by less than this share of the way slides in its own plane
        const double SlidingFace = 1e-12;
        // hulls that one sweep may have: far beyond what the union manages in minutes
        const int MostHulls = 200000;
        const double SmallestTolerance = 1e-6;
        // solids per union, and steps per block: section 9 of the document has the measurements
        const int UnionGroup = 8, BlockSteps = 8;
        // corners of the tool at step positions that are looked for in the result
        const int MostCheckedCorners = 20000;
        // each hull reaches back by this share of the tolerance into what lies behind it, else equal faces of two solids leave gaps of a last digit
        const double OverlapShare = 1.0 / 32;

        internal bool KeepAllPiecesForTests;
        internal Func<Vector3d[], int, int, Vector3d[]> HullPointsForTests;
        internal int LosePartsForTests;         // so many unions of a try, the first ones, say that they lost a solid part
        int partsToLose;
        internal int WorkExponent;              // of the last run: the work frame is the caller's times 2^-WorkExponent
        internal int LargestStepCount;
        internal int SurfacePieceCount;
        internal int Attempts;

        // one pair of poses: the motion, and the pieces that can be met first in it
        sealed class SweepLeg
        {
            public ScrewMotion Motion;
            public List<int> Pieces;
            public int Steps;
        }

        bool compute_poses(StageProgressReporter rep)
        {
            var poses = new List<Frame3d>();
            foreach (Frame3d f in Poses) {
                Quaterniond q = f.Rotation;
                double most = Math.Max(Math.Max(Math.Abs(q.x), Math.Abs(q.y)), Math.Max(Math.Abs(q.z), Math.Abs(q.w)));
                if (!MathUtil.IsFinite(most) || most == 0 || !MathUtil.IsFinite(f.Origin.x) || !MathUtil.IsFinite(f.Origin.y) || !MathUtil.IsFinite(f.Origin.z))
                    return fail(SweepStatus.InvalidInput, "a pose is not finite or has a zero rotation");
                q = new Quaterniond(q.x / most, q.y / most, q.z / most, q.w / most);
                double length = q.Length;
                // (a unit quaternion stays as it is, bit for bit)
                if (Math.Abs(f.Rotation.Length - 1) < 1e-15)
                    q = f.Rotation;
                else
                    q = new Quaterniond(q.x / length, q.y / length, q.z / length, q.w / length);
                poses.Add(new Frame3d(canon_pos(f.Origin), q));
            }
            if (poses.Count == 0)
                return fail(SweepStatus.InvalidInput, "poses list is empty");
            if (!(Tolerance >= SmallestTolerance && Tolerance <= 1))
                return fail(SweepStatus.InvalidParameters, "Tolerance must be in [" + SmallestTolerance + ", 1]");

            bool turns = false;
            foreach (Frame3d f in poses)
                turns |= !same_rotation(f.Rotation, poses[0].Rotation);
            if (!turns)
                return compute_unturned(poses);
            if (TrackSegmentGroups)
                return fail(SweepStatus.InvalidParameters, "TrackSegmentGroups is not available for poses that turn");
            return compute_turning(poses, rep);
        }

        static bool same_rotation(Quaterniond p, Quaterniond q)
        {
            return (p.x == q.x && p.y == q.y && p.z == q.z && p.w == q.w) || (p.x == -q.x && p.y == -q.y && p.z == -q.z && p.w == -q.w);
        }

        // poses that only move the tool: the exact way with waypoints, for the tool turned once
        bool compute_unturned(List<Frame3d> poses)
        {
            DMesh3 tool = Tool;
            IReadOnlyList<Vector3d> waypoints = Waypoints;
            double turnedBy = 0;
            try {
                Quaterniond q = poses[0].Rotation;
                if (Tool != null && !(q.x == 0 && q.y == 0 && q.z == 0)) {
                    Tool = new DMesh3(Tool);
                    double most = 0;
                    foreach (int vid in Tool.VertexIndices()) {
                        Vector3d v = Tool.GetVertex(vid);
                        if (Tool.GetVtxEdgeCount(vid) > 0)
                            most = Math.Max(most, max_abs(v));
                        Tool.SetVertex(vid, q * v);
                    }
                    turnedBy = 16 * ulp_of(most);
                }
                var way = new Vector3d[poses.Count];
                for (int i = 0; i < way.Length; ++i)
                    way[i] = poses[i].Origin;
                Waypoints = way;
                bool ok = compute_waypoints();
                if (ok)
                    MaxExcess = MaxRoundingDrift = MaxRoundingDrift + turnedBy;
                return ok;
            } finally {
                Tool = tool;
                Waypoints = waypoints;
            }
        }

        bool compute_turning(List<Frame3d> poses, StageProgressReporter rep)
        {
            // R0: the tool in its own work frame
            IReadOnlyList<Vector3d> waypoints = Waypoints;
            List<Vector3d> vertsOrig;
            List<Index3i> tris;
            AxisAlignedBox3d toolBox, pathBox;
            List<Vector3d> way;
            SweepStatus status;
            string error;
            Vector3d originTool, unusedPath, unusedWorld;
            int toolExp;
            Vector3d[] verts, workPath;
            bool resolved;
            try {
                Waypoints = new Vector3d[] { Vector3d.Zero };
                if (!validate_and_collect(out vertsOrig, out tris, out toolBox, out way, out pathBox, out status, out error)
                    || !compute_work_frame(vertsOrig, tris, toolBox, way, pathBox, out originTool, out unusedPath, out unusedWorld, out toolExp, out verts, out workPath, out status, out error)
                    || !prepare_work_tool(ref verts, ref tris, out resolved, out status, out error))
                    return fail(status, error);
            } finally {
                Waypoints = waypoints;
            }
            // (with the waypoint 0 the frame moves the tool by its own origin or, if that is not exact, not at all)

            // the frame of the way: its extent, and an origin only if it lies far away
            double reach = 0;
            foreach (Vector3d v in verts) reach = Math.Max(reach, v.Length);
            reach = ExactPoint3.ScaleB(reach, toolExp);
            var center = new Vector3d[poses.Count];
            var box = AxisAlignedBox3d.Empty;
            double mostWorld = max_abs(originTool);
            for (int i = 0; i < center.Length; ++i) {
                center[i] = poses[i].Rotation * originTool + poses[i].Origin;
                box.Contain(center[i]);
                mostWorld = Math.Max(mostWorld, Math.Max(max_abs(poses[i].Origin), max_abs(center[i])) + reach);
            }
            double extent = safe_box_extent(box) + 2 * reach;
            if (!MathUtil.IsFinite(mostWorld) || !MathUtil.IsFinite(extent) || extent < MinExtent || extent > MaxExtent)
                return fail(SweepStatus.InvalidInput, "swept extent is outside the supported range [2^-900, 2^900]");
            int exp = WorkExponent = pow2_exp(extent) + 1;
            double toolDiag = ExactPoint3.ScaleB(safe_box_diag(toolBox), -exp);
            if (!(toolDiag > 1e-7))
                return fail(SweepStatus.InvalidInput, "the tool is too small for its way: less than 1e-7 of the extent");
            double worldStep = ExactPoint3.ScaleB(4 * ulp_of(mostWorld), -exp);
            if (!(worldStep < 1e-3 * Tolerance * toolDiag))
                return fail(SweepStatus.InvalidInput, "the poses are too far from the origin for the tolerance: coordinates cannot resolve it");
            Vector3d originWorld = Vector3d.Zero;
            Vector3d mid = scale_vec(center[0], -exp);
            if (max_abs(mid) > 4)
                originWorld = scale_vec(new Vector3d(Math.Round(mid.x), Math.Round(mid.y), Math.Round(mid.z)), exp);
            for (int i = 0; i < center.Length; ++i)
                center[i] = scale_vec(center[i] - originWorld, -exp);
            for (int i = 0; i < verts.Length; ++i)
                verts[i] = scale_vec(verts[i], toolExp - exp);
            if (rep != null)
                rep.CompleteStage("validate", 2);
            if (is_cancelled())
                return fail(SweepStatus.Cancelled, "cancelled");

            // R1: pieces, from the tool as given (turned, its flat faces would not be flat any more)
            if (rep != null)
                rep.BeginStage("surface_pieces");
            bool convex;
            List<ExactMeshMinkowskiSum.SurfacePiece> pieces = tool_pieces(verts, tris, out convex);
            if (is_cancelled())
                return fail(SweepStatus.Cancelled, "cancelled while the surface was divided into pieces");
            if (pieces == null)
                return fail(SweepStatus.Failed, "a part of the tool's surface is in no convex piece");
            SurfacePieceCount = pieces.Count;

            // R2, R3: motions and front pieces
            var legs = new List<SweepLeg>();
            double farthestWay = 0;
            for (int i = 0; i + 1 < poses.Count; ++i) {
                if (same_rotation(poses[i].Rotation, poses[i + 1].Rotation) && exact_vec_eq(center[i], center[i + 1]))
                    continue;
                var leg = new SweepLeg();
                if (!ScrewMotion.Between(poses[i].Rotation, center[i], poses[i + 1].Rotation, center[i + 1], out leg.Motion))
                    return fail(SweepStatus.InvalidInput, "poses " + i + " and " + (i + 1) + " differ by a half turn: its direction is not clear, add a pose between them");
                leg.Pieces = front_pieces(pieces, leg.Motion, out double fastest);
                farthestWay = Math.Max(farthestWay, fastest);
                legs.Add(leg);
            }
            SegmentCount = legs.Count;
            if (legs.Count == 0)
                return fail(SweepStatus.Failed, "no motion between the poses");

            // R4: steps
            if (rep != null)
                rep.BeginStage("steps");
            double worst = 0, overlap = OverlapShare * Tolerance * toolDiag;
            foreach (SweepLeg leg in legs) {
                double excess = choose_steps(leg, pieces, Tolerance * toolDiag - overlap) + overlap;
                if (is_cancelled())
                    return fail(SweepStatus.Cancelled, "cancelled while the steps were chosen");
                worst = Math.Max(worst, excess);
            }

            // R5 to R7. What fails in the clean-up after rounding is tried once more with one step more per motion: other walls, a smaller excess. A result that touches itself is no
            // failure (Contacts)
            DMesh3 result = null;
            double drift = 0;
            for (Attempts = 1; ; ++Attempts) {
                if (unite_and_check(pieces, convex, legs, Attempts - 1, overlap, verts, tris, originWorld, exp, toolBox, rep, out result, out drift))
                    break;
                if (Status != SweepStatus.Failed || Attempts == 2)
                    return false;
            }
            drift += 2 * PositionGrid + SlidingFace * farthestWay + worldStep + ExactPoint3.ScaleB(preparedDrift, toolExp - exp);
            MaxRoundingDrift = ExactPoint3.ScaleB(drift, exp);
            MaxExcess = ExactPoint3.ScaleB(worst + drift, exp);
            Result = result;
            Status = SweepStatus.Success;
            Error = null;
            return true;
        }

        List<ExactMeshMinkowskiSum.SurfacePiece> tool_pieces(Vector3d[] verts, List<Index3i> tris, out bool convex)
        {
            convex = false;
            DMesh3 tool = build_unwelded_mesh(verts, tris);
            try {
                List<ExactMeshMinkowskiSum.SurfacePiece> pieces = ExactMeshMinkowskiSum.ConvexSurfacePieces(tool, Cancellation);
                if (pieces == null || !ConvexHull3.IsClosedMeshConvex(tool, Cancellation))
                    return pieces;
                convex = true;
                var whole = new ExactMeshMinkowskiSum.SurfacePiece { Corners = verts };
                foreach (ExactMeshMinkowskiSum.SurfacePiece p in pieces)
                    whole.Faces.AddRange(p.Faces);
                return new List<ExactMeshMinkowskiSum.SurfacePiece> { whole };
            } catch (OperationCanceledException) {
                return null;
            }
        }

        // the pieces with a face that moves outwards at one of its corners. The velocity is linear over a face and, seen from the tool, the same during the whole motion
        internal List<int> front_pieces(List<ExactMeshMinkowskiSum.SurfacePiece> pieces, ScrewMotion motion, out double fastest)
        {
            fastest = 0;
            foreach (ExactMeshMinkowskiSum.SurfacePiece p in pieces)
                foreach (Vector3d x in p.Corners)
                    fastest = Math.Max(fastest, motion.VelocityAtStart(motion.Start * x + motion.From).Length);
            var front = new List<int>();
            for (int i = 0; i < pieces.Count; ++i) {
                bool outwards = KeepAllPiecesForTests;
                foreach (ExactMeshMinkowskiSum.SurfaceFace f in pieces[i].Faces) {
                    Vector3d n = motion.Start * f.Normal;
                    for (int j = 0; j < f.Corners.Length && !outwards; ++j)
                        outwards = n.Dot(motion.VelocityAtStart(motion.Start * f.Corners[j] + motion.From)) > SlidingFace * fastest;
                }
                if (outwards)
                    front.Add(i);
            }
            return front;
        }

        // the smallest number of steps with which every hull of the leg keeps the bound; returns the largest bound
        double choose_steps(SweepLeg leg, List<ExactMeshMinkowskiSum.SurfacePiece> pieces, double most)
        {
            int count = leg.Pieces.Count;
            var length = new double[count];
            var radius = new double[count];
            for (int i = 0; i < count; ++i) {
                if (is_cancelled())
                    return 0;
                Vector3d[] corners = pieces[leg.Pieces[i]].Corners;
                var x = new Vector3d[corners.Length];
                for (int j = 0; j < x.Length; ++j)
                    x[j] = leg.Motion.Start * corners[j] + leg.Motion.From;
                leg.Motion.Measure(x, out length[i], out radius[i]);
            }
            Func<int, double> bound = n => {
                double e = 0;
                for (int i = 0; i < count; ++i)
                    e = Math.Max(e, leg.Motion.ExcessBound(length[i], radius[i], n));
                return e * (1 + 1e-12);
            };
            int low = leg.Motion.LeastSteps, high = low;
            while (bound(high) > most && high < MostHulls) {
                low = high + 1;
                high *= 2;
            }
            while (low < high) {
                int half = low + (high - low) / 2;
                if (bound(half) > most) low = half + 1;
                else high = half;
            }
            leg.Steps = high;
            return bound(high);
        }

        static Vector3d on_grid(Vector3d v)
        {
            return canon_pos(new Vector3d(Math.Round(v.x / PositionGrid) * PositionGrid, Math.Round(v.y / PositionGrid) * PositionGrid, Math.Round(v.z / PositionGrid) * PositionGrid));
        }

        bool unite_and_check(
            List<ExactMeshMinkowskiSum.SurfacePiece> pieces, bool convex, List<SweepLeg> legs, int moreSteps, double overlap, Vector3d[] verts, List<Index3i> tris,
            Vector3d originWorld, int exp, AxisAlignedBox3d toolBox, StageProgressReporter rep, out DMesh3 mesh, out double drift)
        {
            mesh = null;
            drift = 0;
            Status = SweepStatus.NotComputed;
            long hullCount = 0;
            LargestStepCount = 0;
            foreach (SweepLeg leg in legs) {
                hullCount += (long)leg.Pieces.Count * (leg.Steps + moreSteps);
                LargestStepCount = Math.Max(LargestStepCount, leg.Steps + moreSteps);
            }
            if (hullCount > MostHulls)
                return fail(SweepStatus.BudgetExceeded, "the sweep needs " + hullCount + " hulls, more than " + MostHulls + ": use a larger Tolerance or a tool with fewer triangles");

            DMesh3 start = null;
            if (!convex) {
                var at = new Vector3d[verts.Length];
                for (int i = 0; i < at.Length; ++i)
                    at[i] = on_grid(legs[0].Motion.Start * verts[i] + legs[0].Motion.From);
                start = build_unwelded_mesh(at, tris);
            }

            bool lost;
            DMesh3 res = unite(start, pieces, legs, moreSteps, overlap, rep, out drift, out lost);
            if (res == null)
                return false;
            if (lost)
                return fail(SweepStatus.Failed, "rounding lost a closed part of the sweep");
            if (rep != null) {
                rep.BeginStage("finalize", 1);
                if (is_cancelled())
                    return fail(SweepStatus.Cancelled, "cancelled");
            }
            if (!covers_corners(res, legs, moreSteps, verts, drift + 4 * PositionGrid))
                return Status == SweepStatus.Cancelled ? false : fail(SweepStatus.Failed, "a corner of the moving tool lies outside the result");
            // (the whole result is checked there, whatever the unions said)
            if (!check_and_place(ref res, SafeRounding, originWorld, exp, toolBox))
                return false;
            drift += ExactPoint3.ScaleB(worldRepairDrift, -exp);
            if (rep != null)
                rep.CompleteStage("finalize", 1);
            if (is_cancelled())
                return fail(SweepStatus.Cancelled, "cancelled");
            mesh = res;
            return true;
        }

        // a hull that covers the way of a convex piece in one step. No mesh and no failure: it has no volume
        Part step_hull(Vector3d[] corners, ScrewMotion motion, int k, int n, double overlap)
        {
            motion.Pose(k, n, out Quaterniond q0, out Vector3d o0);
            motion.Pose(k + 1, n, out Quaterniond q1, out Vector3d o1);
            motion.Pose(k - 1, n, out Quaterniond qb, out Vector3d ob);
            var points = new List<Vector3d>(4 * corners.Length + 1);
            Vector3d middle = Vector3d.Zero, back = Vector3d.Zero;
            foreach (Vector3d c in corners) {
                Vector3d p0 = q0 * c + o0, p1 = q1 * c + o1;
                points.Add(on_grid(p0));
                points.Add(on_grid(p1));
                int more = motion.TangentPoints(p0, p1, n, PositionGrid, out Vector3d low, out Vector3d high);
                if (more > 0) points.Add(on_grid(low));
                if (more > 1) points.Add(on_grid(high));
                middle += p0 / corners.Length;
                back += (qb * c + ob) / corners.Length;
            }
            // the overlap: one point behind the middle of the piece, towards where it came from
            Vector3d behind = back - middle;
            if (behind.Length > PositionGrid)
                points.Add(on_grid(middle + Math.Min(OverlapShare, overlap / behind.Length) * behind));
            var hull = new ConvexHull3(HullPointsForTests == null ? points : new List<Vector3d>(HullPointsForTests(points.ToArray(), k, n)));
            if (hull.Compute() && hull.Dimension == 3)
                return new Part { Mesh = hull.Result, Clean = true, Failure = SweepStatus.Success };           // (the exact hull of its points has no crossing)
            if (hull.Status == ConvexHull3.HullStatus.Degenerate || hull.Status == ConvexHull3.HullStatus.Success)
                return new Part { Failure = SweepStatus.Success };
            return new Part { Failure = SweepStatus.Failed, Error = "a hull could not be built: " + hull.Status };
        }

        // neighbours in the order are neighbours in space: halves along the longest side, down to single pieces
        static void sort_by_place(List<int> index, int from, int count, Vector3d[] place)
        {
            if (count < 2)
                return;
            var box = AxisAlignedBox3d.Empty;
            for (int i = from; i < from + count; ++i)
                box.Contain(place[index[i]]);
            int axis = box.Width >= box.Height && box.Width >= box.Depth ? 0 : box.Height >= box.Depth ? 1 : 2;
            index.Sort(from, count, Comparer<int>.Create((p, q) => {
                int c = place[p][axis].CompareTo(place[q][axis]);
                return c != 0 ? c : p.CompareTo(q);
            }));
            int half = 1;
            while (2 * half < count)
                half *= 2;
            sort_by_place(index, from, half, place);
            sort_by_place(index, from + half, count - half, place);
        }

        // a solid of a union, and what the union said that made it. (Not the union itself: it holds its whole arrangement, and a level has thousands)
        struct Part
        {
            public DMesh3 Mesh;
            public bool Clean, Lost;
            public double Drift;
            public SweepStatus Failure;         // Success: none
            public string Error;
        }

        // one union to compute: solids from..from+count-1 of a block
        struct UnionJob
        {
            public int Block, From, Count;
        }

        // BlockSteps steps of a leg: hulls by piece, then by step
        sealed class SweepBlock
        {
            public SweepLeg Leg;
            public int FirstStep, Steps, StepsOfLeg;
            public List<int> Order;
        }

        // R6: hulls and their unions. Every block of steps is united by itself, neighbouring pieces first, then the blocks and the tool at its start in the order of the way: so the parts
        // of the last unions are solids and not thin shells. drift: the sum over the levels of the largest drift on each
        DMesh3 unite(DMesh3 start, List<ExactMeshMinkowskiSum.SurfacePiece> pieces, List<SweepLeg> legs, int moreSteps, double overlap, StageProgressReporter rep,
            out double drift, out bool lost)
        {
            lost = false;
            drift = 0;
            partsToLose = LosePartsForTests;
            var blocks = new List<SweepBlock>();
            foreach (SweepLeg leg in legs) {
                var order = new List<int>(leg.Pieces);
                var place = new Vector3d[pieces.Count];
                foreach (int p in order) {
                    foreach (Vector3d c in pieces[p].Corners)
                        place[p] += c / pieces[p].Corners.Length;
                }
                sort_by_place(order, 0, order.Count, place);
                int n = leg.Steps + moreSteps;
                for (int k = 0; k < n && order.Count > 0; k += BlockSteps)
                    blocks.Add(new SweepBlock { Leg = leg, FirstStep = k, Steps = Math.Min(BlockSteps, n - k), StepsOfLeg = n, Order = order });
            }

            var sizes = new List<int>();
            foreach (SweepBlock b in blocks)
                sizes.Add(b.Order.Count * b.Steps);
            int total = count_unions(sizes, start != null), done = 0;
            if (rep != null)
                rep.BeginStage("union", Math.Max(1, total));

            // the first level builds its hulls itself, so that they never exist all at once
            int hulls = 0;
            List<Part>[] parts = unite_level(sizes, (b, i) => {
                SweepBlock block = blocks[b];
                Part h = step_hull(pieces[block.Order[i / block.Steps]].Corners, block.Leg.Motion, block.FirstStep + i % block.Steps, block.StepsOfLeg, overlap);
                if (h.Mesh != null)
                    Interlocked.Increment(ref hulls);
                return h;
            }, rep, ref done, total, ref drift, ref lost);
            HullCount = hulls;
            while (parts != null && Array.Exists(parts, l => l.Count > 1))
                parts = unite_level(parts, rep, ref done, total, ref drift, ref lost);
            if (parts == null)
                return null;

            var rest = new List<Part>();
            if (start != null)
                rest.Add(new Part { Mesh = start, Clean = false, Failure = SweepStatus.Success });
            foreach (List<Part> l in parts)
                rest.AddRange(l);
            parts = new List<Part>[] { rest };
            while (parts != null && parts[0].Count > 1)
                parts = unite_level(parts, rep, ref done, total, ref drift, ref lost);
            if (parts == null)
                return null;
            if (parts[0].Count == 0) {
                fail(SweepStatus.Failed, "the sweep has no volume");
                return null;
            }
            if (rep != null)
                rep.CompleteStage("union", Math.Max(1, total));
            return parts[0][0].Mesh;
        }

        static int count_unions(List<int> sizes, bool withStart)
        {
            int total = 0, last = withStart ? 1 : 0;
            foreach (int size in sizes) {
                int n = size;
                do {
                    n = (n + UnionGroup - 1) / UnionGroup;
                    total += n;
                } while (n > 1);
                last += n;
            }
            for (; last > 1; total += last)
                last = (last + UnionGroup - 1) / UnionGroup;
            return total;
        }

        List<Part>[] unite_level(List<Part>[] parts, StageProgressReporter rep, ref int done, int total, ref double drift, ref bool lost)
        {
            var sizes = new List<int>();
            foreach (List<Part> l in parts)
                sizes.Add(l.Count);
            return unite_level(sizes, (b, i) => parts[b][i], rep, ref done, total, ref drift, ref lost);
        }

        // one level: in every block, the unions of UnionGroup solids after another. null: failed or cancelled (Status is set)
        List<Part>[] unite_level(List<int> sizes, Func<int, int, Part> solid, StageProgressReporter rep, ref int done, int total, ref double drift, ref bool lost)
        {
            var jobs = new List<UnionJob>();
            for (int b = 0; b < sizes.Count; ++b)
                for (int i = 0; i < sizes[b]; i += UnionGroup)
                    jobs.Add(new UnionJob { Block = b, From = i, Count = Math.Min(UnionGroup, sizes[b] - i) });
            var united = new Part[jobs.Count];
            int finished = done;
            Action<int> one = j => {
                if (Cancellation.IsCancellationRequested)
                    return;
                var group = new List<Part>(jobs[j].Count);
                for (int i = 0; i < jobs[j].Count; ++i) {
                    Part p = solid(jobs[j].Block, jobs[j].From + i);
                    if (p.Mesh != null)
                        group.Add(p);
                    else if (p.Failure != SweepStatus.Success) {
                        united[j] = p;
                        return;
                    }
                }
                if (group.Count == 1)
                    united[j] = new Part { Mesh = group[0].Mesh, Clean = group[0].Clean, Failure = SweepStatus.Success };
                else if (group.Count > 1)
                    united[j] = union_of(group);
                if (rep != null)
                    rep.ReportParallelStep("union", ref finished, Math.Max(1, total));
            };
            if (jobs.Count < 4) {
                // few large unions: each on all cores
                for (int j = 0; j < jobs.Count; ++j)
                    one(j);
            } else
                gParallel.ForRange(jobs.Count, j => {
                    bool before = gParallel.SerialOnThisThread;
                    gParallel.SerialOnThisThread = true;
                    try {
                        one(j);
                    } finally {
                        gParallel.SerialOnThisThread = before;
                    }
                });
            if (is_cancelled()) {
                fail(SweepStatus.Cancelled, "cancelled during the union");
                return null;
            }
            done += jobs.Count;

            var result = new List<Part>[sizes.Count];
            for (int b = 0; b < result.Length; ++b)
                result[b] = new List<Part>();
            double level = 0;
            for (int j = 0; j < jobs.Count; ++j) {
                if (united[j].Mesh == null && united[j].Failure == SweepStatus.NotComputed)
                    continue;               // only flat hulls
                if (united[j].Failure != SweepStatus.Success) {
                    fail(united[j].Failure, united[j].Error);
                    return null;
                }
                level = Math.Max(level, united[j].Drift);
                lost |= united[j].Lost;
                result[jobs[j].Block].Add(united[j]);
            }
            drift += level + PositionRounding;
            return result;
        }

        // coordinates of the work frame are below 8: the largest rounding of a new point to doubles
        const double PositionRounding = 1.0 / (1L << 50);

        // Parts that the clean-up after rounding removed although the coordinates resolve them: a thin hollow that is filled takes nothing away from the sweep, and no point in it is farther
        // from its walls than the radius of a ball of its volume, or half the smallest side of its box. false: a solid part is gone
        internal static bool only_hollows(MeshRoundingRepair rounding, ref double drift)
        {
            foreach (MeshRoundingRepair.RemovedComponentInfo part in rounding.RemovedComponentInfos) {
                if (!part.Resolvable)
                    continue;
                if (part.Reason == MeshRoundingRepair.RemovalReasons.NotMeasured || !(part.Volume < 0))
                    return false;
                double side = Math.Min(part.Bounds.Width, Math.Min(part.Bounds.Height, part.Bounds.Depth));
                drift = Math.Max(drift, Math.Min(0.5 * side, CoreMath.Exp(CoreMath.Log(3 * -part.Volume / (4 * Math.PI)) / 3)));
            }
            return true;
        }

        Part union_of(List<Part> group)
        {
            var solids = new DMesh3[group.Count];
            var clean = new bool[group.Count];
            for (int i = 0; i < solids.Length; ++i) {
                solids[i] = group[i].Mesh;
                clean[i] = group[i].Clean;
            }
            var op = track_boolean(new ExactMeshBoolean(solids, ExactMeshBoolean.Operations.Union) {
                ReadOneSide = false, RefuseInsideOutInputs = false,
                CertifiedInputs = clean,
                SafeRounding = SafeRounding,
                // (what one union leaves, the next one can cure; the end is checked)
                StrictRounding = false,
                SimplifyFlatRegions = SimplifyFlatRegions,
                RoundingRetryOrders = RepairRetryOrders,
                AllowOpenMeshes = false,
                Orientation = ExactMeshBoolean.OrientationModes.Refuse,
                MaxPieces = MaxPieces,
                Cancellation = Cancellation
            });
            op.Compute();
            var part = new Part { Mesh = op.Result, Clean = op.RoundingClean, Failure = SweepStatus.Success };
            if (op.Status != ExactMeshBoolean.BooleanStatus.Success || op.Result == null || op.Result.TriangleCount == 0) {
                part.Failure = op.Status == ExactMeshBoolean.BooleanStatus.Success ? SweepStatus.Failed : map_boolean_status(op.Status);
                part.Error = op.Error ?? "the union of the hulls is empty";
            } else if (op.Rounding != null) {
                part.Drift = op.Rounding.MaxDrift;
                part.Lost = (LosePartsForTests > 0 && Interlocked.Decrement(ref partsToLose) >= 0) || (op.Rounding.RemovedResolvable > 0 && !only_hollows(op.Rounding, ref part.Drift));
            }
            return part;
        }

        // a check that shares nothing with the construction: the corners of the tool at the ends of the steps lie in the result, or outside by no more than reach
        bool covers_corners(DMesh3 res, List<SweepLeg> legs, int moreSteps, Vector3d[] verts, double reach)
        {
            long all = 0;
            foreach (SweepLeg leg in legs)
                all += (long)(leg.Steps + moreSteps) * verts.Length;
            long stride = 1 + all / MostCheckedCorners;
            var tree = new DMeshAABBTree3(res, true);
            tree.FastWindingNumber(Vector3d.Zero);
            var points = new List<Vector3d>();
            long next = 0, at = 0;
            foreach (SweepLeg leg in legs)
                for (int k = 1; k <= leg.Steps + moreSteps; ++k, at += verts.Length) {
                    if (next >= at + verts.Length)
                        continue;
                    leg.Motion.Pose(k, leg.Steps + moreSteps, out Quaterniond q, out Vector3d o);
                    for (; next < at + verts.Length; next += stride)
                        points.Add(q * verts[next - at] + o);
                }
            int outside = 0;
            gParallel.ForRange(points.Count, i => {
                if (Volatile.Read(ref outside) != 0 || Cancellation.IsCancellationRequested || tree.FastWindingNumber(points[i]) > 0.9)
                    return;
                int t = tree.FindNearestTriangle(points[i], 2 * reach);
                if (t == DMesh3.InvalidID ? tree.FastWindingNumber(points[i]) < 0.5 : !within(res, t, points[i], reach) && tree.FastWindingNumber(points[i]) < 0.5)
                    Interlocked.Exchange(ref outside, 1);
            });
            if (is_cancelled())
                return fail(SweepStatus.Cancelled, "cancelled during the check of the result");
            return outside == 0;
        }

        static bool within(DMesh3 mesh, int t, Vector3d p, double reach)
        {
            return MeshQueries.TriangleDistance(mesh, t, p).DistanceSquared <= reach * reach;
        }
    }
}
