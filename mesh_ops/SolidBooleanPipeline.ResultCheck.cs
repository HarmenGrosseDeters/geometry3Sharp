using System;
using System.Collections.Generic;
using System.Linq;
using System.Threading;
using g3;

namespace gs
{
    public partial class SolidBooleanPipeline
    {
        /// <summary>
        /// The check of a result against the inputs as given, by sample points (#1786): which share of the solid that the operation on the inputs should give is on the wrong
        /// side in the result. It decides the mark of RepairOnRefusal, because a repair that reads its input wrongly cannot see that in its own volume comparison.
        /// </summary>
        internal sealed partial class ResultCheck
        {
            /// <summary> the points in the solid that the operation should give, and the points where the result differs from it (missing and added) </summary>
            public int Solid, Wrong;
            /// <summary>
            /// The same for the file's own word on open patches that contradict themselves: Reading orients such a patch, as the repair does, and the two may agree on a solid where the file as given
            /// has none. Counted only where the winding numbers of all inputs are close to whole numbers; 0 if Reading changed no open patch
            /// </summary>
            public int FileSolid, FileWrong;
            /// <summary> the points in the solid by any of the three (reading, file, result), and those of them that are clear by the file: its word counts only where at least a third are (44 % on the real
            /// pair that showed the fault). With fewer, what is left is noise of turned triangles </summary>
            public int FileAny, FileClear;
            /// <summary>
            /// The points where the winding numbers of all inputs as given are close to whole numbers, so that nobody reads them in another way: those in the solid of the operation, those where the
            /// result differs, and those of them that are missing although an input runs the other way around them (its winding number is negative: a part that is inside out, not one that is lost)
            /// </summary>
            public int ClearSolid, ClearWrong, ClearInsideOut;
            /// <summary> whether what is wrong at the clear points alone is certainly more than maxShare of the whole solid, clear or not </summary>
            public bool ClearlyExceeds(double maxShare) { return Bound(Math.Max(Solid, ClearSolid), ClearWrong, -1) > maxShare; }
            /// <summary> what is wrong at the clear points, as a share of the whole solid, clear or not </summary>
            public double ClearShare { get { return (double)ClearWrong / Math.Max(1, Math.Max(Solid, ClearSolid)); } }
            /// <summary> the operation gives nothing because the boxes of the inputs have no common volume: no point is needed to know that </summary>
            public bool NothingByBoxes;
            /// <summary>
            /// Wrong / Solid; 1 if points differ and none is in the solid that should be. NaN (not measured) if no point is in either: the solid is empty or too thin for
            /// the samples, and the two cannot be told apart
            /// </summary>
            public double Share { get { return Solid > 0 ? (double)Wrong / Solid : Wrong > 0 ? 1 : NothingByBoxes ? 0 : double.NaN; } }

            // the samples of the first round (each further round doubles their number) and the most in all; the limit of the interval of the share (Wilson, 3 sigma)
            internal const int FirstSamples = 4096, MaxSamples = 1 << 16;
            const double Z = 3;

            /// <summary> whether an error above maxShare was found or cannot be excluded although points differ, or the file as given contradicts the result by more than that </summary>
            public bool Exceeds(double maxShare)
            {
                return Wrong > 0 && (Share > maxShare || Upper() > maxShare) || FileExceeds(maxShare);
            }

            bool FileExceeds(double maxShare) { return 3 * FileClear >= FileAny && Bound(FileSolid, FileWrong, -1) > maxShare; }

            /// <summary> the larger of Share and the share by the file's own word, that one only where it exceeds maxShare </summary>
            public double Error(double maxShare)
            {
                double file = FileExceeds(maxShare) ? Math.Min(1, (double)FileWrong / Math.Max(1, FileSolid)) : 0;
                return file > 0 && !(Share >= file) ? file : Share;
            }

            /// <summary> all points taken, those of a first set that decided nothing included </summary>
            internal int Sampled;

            /// <summary>
            /// whether the points say anything: an error was seen, or enough points are in the solid to exclude one above maxShare. Not where the solid is empty or so thin that
            /// it got too few of them
            /// </summary>
            public bool Decides(double maxShare)
            {
                return Wrong > 0 || NothingByBoxes || Upper() <= maxShare || FileExceeds(maxShare);
            }

            // the ends of the Wilson interval of the share
            double Upper() { return Bound(Solid, Wrong, 1); }
            double Lower() { return Bound(Solid, Wrong, -1); }
            static double Bound(int solid, int wrong, int sign)
            {
                if (solid == 0)
                    return sign > 0 || wrong > 0 ? 1 : 0;
                double n = solid, p = Math.Min(1, wrong / n), z2 = Z * Z;
                return (p + z2 / (2 * n) + sign * Z * Math.Sqrt(p * (1 - p) / n + z2 / (4 * n * n))) / (1 + z2 / n);
            }

            /// <summary> the parts of the inputs as given that the result lost: a solid that is missing, or a hollow space that is filled, however small it is (see LostPartsOf) </summary>
            public int LostParts;

            /// <summary> null if it was cancelled. shareOnly: does not look for lost parts. stopIfWrong: nor where the clear points show an error (ClearlyExceeds). untilClear: goes on until those decide, unless the most samples would not be enough. refine: once
            /// more with points only where the solid can be (Cells), where those of the whole region leave open whether the error is above maxShare </summary>
            public static ResultCheck Run(List<DMesh3> given, ExactMeshBoolean.Operations op, DMesh3 result, double maxShare, CancellationToken cancel, bool serial = false, bool stopIfWrong = false, bool untilClear = false, bool shareOnly = false,
                int fastTerms = WindingNumber.FastTerms, bool refine = false)
            {
                var check = new ResultCheck();
                var inputs = new List<Func<Vector3d, bool>>();
                var read = new List<DMesh3>();
                var windings = new List<WindingNumber>();
                var fileWindings = new List<WindingNumber>();
                bool contradicts = false;
                var boxes = new List<AxisAlignedBox3d>();
                for (int i = 0; i < given.Count; ++i) {
                    DMesh3 m = Reading(given[i], out DMesh3 file);
                    var w = new WindingNumber(m, fastTerms);
                    fileWindings.Add(file == m ? w : new WindingNumber(file, fastTerms));
                    contradicts |= file != m;
                    read.Add(m);
                    windings.Add(w);
                    inputs.Add(p => Math.Abs(w.At(p)) >= 0.5);
                    // (a tool of a Difference has no part of the solid outside the first input)
                    if (op != ExactMeshBoolean.Operations.Difference || i == 0)
                        AddBoxes(m, boxes);
                }
                if (op == ExactMeshBoolean.Operations.Intersection) {
                    // (the solid lies in the box of every input)
                    AxisAlignedBox3d common = MeshRepairMetrics.TriangleBounds(given[0]);
                    for (int i = 1; i < given.Count; ++i)
                        common = common.Intersect(MeshRepairMetrics.TriangleBounds(given[i]));
                    boxes.Clear();
                    if (common.Volume > 0)
                        boxes.Add(common);
                    else
                        check.NothingByBoxes = true;
                }
                if (result.TriangleCount > 0)
                    AddBoxes(result, boxes);
                if (boxes.Count == 0)
                    return check;
                var resultWinding = new WindingNumber(result, fastTerms);
                Func<Vector3d, bool> resultInside = Inside(resultWinding);
                Func<Vector3d, bool> expected = p => Expected(inputs, op, p);
                var region = new MeshRepairMetrics.SampleRegion(boxes, true);
                if (!check.Sample(region.Next, given.Count, op, expected, resultInside, fileWindings, contradicts, maxShare, untilClear, cancel, serial, refine))
                    return null;
                // (with FirstSamples points or more in the solid the share is known well: it is near the limit, and more points say the same)
                if (refine && check.LeavesOpen(maxShare) && check.Solid + check.Wrong < FirstSamples) {
                    var bodies = new List<Cells.Body>();
                    for (int i = 0; i < read.Count; ++i) {
                        WindingNumber w = windings[i], file = fileWindings[i];
                        bodies.Add(new Cells.Body { Mesh = read[i], At = p => Cells.KindOf(w.At(p, true), file == w ? 0 : file.At(p, true)) });
                    }
                    bodies.Add(new Cells.Body { Mesh = result, At = p => Cells.KindOf(resultWinding.At(p, true), 0) });
                    Cells cells = Cells.Of(bodies, op, boxes, cancel, serial);
                    if (cells == null)
                        return null;
                    if (cells.Corners.Count == 0)
                        check.NothingByBoxes = check.Solid + check.Wrong == 0;
                    else {
                        // (all counts anew: each set of points is spread evenly over a region that holds the whole solid)
                        check = new ResultCheck { Sampled = check.Sampled };
                        if (!check.Sample(cells.Next, given.Count, op, expected, resultInside, fileWindings, contradicts, maxShare, untilClear, cancel, serial))
                            return null;
                    }
                }
                if (shareOnly || stopIfWrong && check.ClearlyExceeds(maxShare))
                    return check;
                check.LostParts = LostPartsOf(read, windings, inputs, op, resultInside, cancel, serial);
                return check.LostParts < 0 ? null : check;
            }

            // neither an error above maxShare nor that there is none is shown yet
            bool LeavesOpen(double maxShare) { return !NothingByBoxes && !FileExceeds(maxShare) && Lower() <= maxShare && Upper() > maxShare; }

            // counts points of next until they decide. false for a cancel
            bool Sample(Func<Random, Vector3d> next, int inputCount, ExactMeshBoolean.Operations op, Func<Vector3d, bool> expected, Func<Vector3d, bool> resultInside, List<WindingNumber> fileWindings,
                bool contradicts, double maxShare, bool untilClear, CancellationToken cancel, bool serial, bool giveUp = false)
            {
                ResultCheck check = this;
                var rnd = new Random(1);
                for (int done = 0, count = FirstSamples; done < MaxSamples; done += count, count = done) {
                    if (cancel.IsCancellationRequested)
                        return false;
                    var pts = new Vector3d[count];
                    for (int k = 0; k < count; ++k)
                        pts[k] = next(rnd);
                    var cls = new byte[count];
                    gParallel.BlockStartEnd(0, count - 1, (start, end) => {
                        var file = new double[inputCount];
                        for (int k = start; k <= end; ++k) {
                            bool clear = true, negative = false;
                            for (int i = 0; i < file.Length; ++i) {
                                file[i] = fileWindings[i].At(pts[k], true);
                                clear &= Clear(file[i]);
                                negative |= file[i] <= -0.5;
                            }
                            bool byFile = Expected(file.Length, op, i => Math.Abs(file[i]) >= 0.5);
                            cls[k] = (byte)((contradicts ? expected(pts[k]) : byFile) ? 1 : 0);
                            cls[k] |= (byte)((resultInside(pts[k]) ? 2 : 0) | (clear ? 4 : 0) | (byFile ? 8 : 0) | (negative ? 16 : 0));
                        }
                    }, 256, serial);
                    check.Sampled += count;
                    foreach (byte c in cls) {
                        check.Solid += c & 1;
                        check.Wrong += (c & 3) == 1 || (c & 3) == 2 ? 1 : 0;
                        bool byFile = (c & 8) != 0, inResult = (c & 2) != 0;
                        if ((c & 4) != 0) {
                            check.ClearSolid += byFile ? 1 : 0;
                            check.ClearWrong += byFile != inResult ? 1 : 0;
                            check.ClearInsideOut += byFile && !inResult && (c & 16) != 0 ? 1 : 0;
                        }
                        if (!contradicts)
                            continue;
                        check.FileAny += (c & 11) != 0 ? 1 : 0;
                        if ((c & 4) != 0) {
                            check.FileClear += (c & 11) != 0 ? 1 : 0;
                            check.FileSolid += byFile ? 1 : 0;
                            check.FileWrong += byFile != inResult ? 1 : 0;
                        }
                    }
                    // (giveUp: so few in the solid that even all points could not exclude an error above maxShare. The cells find the solid)
                    if (giveUp && done == 0 && (check.Solid + check.Wrong) * (double)(MaxSamples / count) * maxShare < Z * Z)
                        break;
                    if (untilClear && !check.ClearlyExceeds(maxShare) && Bound(check.ClearSolid, check.ClearWrong, 1) > maxShare
                        && (check.ClearWrong > 0 || Bound(check.ClearSolid * (MaxSamples / (done + count)), 0, 1) <= maxShare))
                        continue;
                    // (no point in the solid yet says nothing, unless the result has points there: then all of it is wrong)
                    if (check.Solid + check.Wrong > 0 && (check.Lower() > maxShare || check.Upper() <= maxShare && (!contradicts || 3 * check.FileClear < check.FileAny || check.FileExceeds(maxShare) || Bound(check.FileSolid, check.FileWrong, 1) <= maxShare)))
                        break;
                }
                return true;
            }

            // near an open boundary, and at an open sheet, nobody can say whether a point is inside
            static bool Clear(double w) { return Math.Abs(w - Math.Round(w)) <= WindingNumber.ClearDistance; }

            static bool Expected(List<Func<Vector3d, bool>> inputs, ExactMeshBoolean.Operations op, Vector3d p) { return Expected(inputs.Count, op, i => inputs[i](p)); }
            static bool Expected(int inputs, ExactMeshBoolean.Operations op, Func<int, bool> solid)
            {
                bool first = solid(0);
                if (op == ExactMeshBoolean.Operations.Union) {
                    for (int i = 1; i < inputs && !first; ++i)
                        first = solid(i);
                    return first;
                }
                for (int i = 1; i < inputs && first; ++i)
                    first = solid(i) == (op == ExactMeshBoolean.Operations.Intersection);
                return first;
            }

            // The share of the whole solid does not show a small part that is gone or a small hollow space that is filled, and a cut opens it. So every part of the inputs is looked at by itself:
            // of the points where the part decides whether the operation gives solid (with it and without it the answer differs), more than a quarter are wrong in the result. A part inside other
            // solid material, or cut away, decides nothing. Dust, a part of which the rounding may move all vertices to one point, is left out. Returns -1 if it was cancelled
            internal const int PartSamples = 64, PartSampleBudget = 1 << 18;
            static int LostPartsOf(List<DMesh3> read, List<WindingNumber> windings, List<Func<Vector3d, bool>> inputs, ExactMeshBoolean.Operations op, Func<Vector3d, bool> resultInside,
                CancellationToken cancel, bool serial)
            {
                var parts = new List<(int input, Group group)>();
                double dust = 2 * PartDust * ExtentOf(read);
                for (int i = 0; i < read.Count; ++i)
                    foreach (Group g in Groups(read[i], true))
                        if (g.Box.DiagonalLength > dust)
                            parts.Add((i, g));
                if (parts.Count == 0)
                    return 0;
                int samples = Math.Max(8, Math.Min(PartSamples, PartSampleBudget / parts.Count));
                List<int>[] twins = Twins(parts.ConvertAll(p => p.group.Box), MaxBoxTests);
                var lost = new bool[parts.Count];
                gParallel.BlockStartEnd(0, parts.Count - 1, (start, end) => {
                    for (int k = start; k <= end && !cancel.IsCancellationRequested; ++k)
                        lost[k] = IsLost(read, parts, k, twins[k], samples, windings, op, resultInside);
                }, 1, serial);
                if (cancel.IsCancellationRequested)
                    return -1;
                // (a group whose own parts are lost is not counted once more)
                var seen = new HashSet<List<int>>();
                int count = 0;
                for (int pass = 0; pass < 2; ++pass)
                    for (int k = 0; k < lost.Length; ++k)
                        if (lost[k] && pass == (parts[k].group.Parts.Count == 1 ? 0 : 1) && !parts[k].group.Parts.Exists(p => seen.Contains(p))) {
                            count++;
                            seen.UnionWith(parts[k].group.Parts);
                        }
                return count;
            }

            // (a part's diagonal that is dust, as a share of the inputs' extent: the default bound of the rounding)
            const double PartDust = 1e-5;

            /// <summary>
            /// for each box the others that are the same within 1 % of its diagonal (null: none): a solid that is there twice, in one input or in two. One copy alone changes nothing. At most MaxTwins
            /// for each, and after maxTests tests no more are looked for
            /// </summary>
            internal const int MaxTwins = 16;
            internal static List<int>[] Twins(List<AxisAlignedBox3d> boxes, long maxTests)
            {
                var twins = new List<int>[boxes.Count];
                var order = new List<int>();
                for (int k = 0; k < boxes.Count; ++k)
                    order.Add(k);
                order.Sort((a, b) => boxes[a].Min.x != boxes[b].Min.x ? boxes[a].Min.x.CompareTo(boxes[b].Min.x) : a.CompareTo(b));
                for (int i = 0; i < order.Count; ++i) {
                    AxisAlignedBox3d a = boxes[order[i]];
                    double near = 0.01 * a.DiagonalLength;
                    for (int j = i + 1; j < order.Count && maxTests > 0; ++j, --maxTests) {
                        AxisAlignedBox3d b = boxes[order[j]];
                        if (b.Min.x - a.Min.x > near)
                            break;
                        if ((a.Min - b.Min).MaxAbs > near || (a.Max - b.Max).MaxAbs > near)
                            continue;
                        List<int> ta = twins[order[i]] = twins[order[i]] ?? new List<int>(), tb = twins[order[j]] = twins[order[j]] ?? new List<int>();
                        if (ta.Count < MaxTwins)
                            ta.Add(order[j]);
                        if (tb.Count < MaxTwins)
                            tb.Add(order[i]);
                    }
                }
                return twins;
            }

            static List<int> TrianglesOf(Group g)
            {
                var tris = new List<int>();
                foreach (List<int> p in g.Parts)
                    tris.AddRange(p);
                return tris;
            }

            static bool IsLost(List<DMesh3> read, List<(int input, Group group)> parts, int k, List<int> twins, int samples, List<WindingNumber> windings, ExactMeshBoolean.Operations op,
                Func<Vector3d, bool> resultInside)
            {
                int input = parts[k].input;
                DMesh3 m = read[input];
                Group g = parts[k].group;
                List<int> tris = TrianglesOf(g);
                var rnd = new Random(k);
                // (the winding numbers of the part and of its twins)
                Func<int, List<int>, WindingNumber> windingOf = (i, t) => t.Count == read[i].TriangleCount ? windings[i] : new WindingNumber(new DSubmesh3(read[i], t).SubMesh, windings[i].MinTerms);
                WindingNumber own = windingOf(input, tris);
                var others = new List<(int input, WindingNumber winding)>();
                if (twins != null) {
                    // (the groups first, and nothing twice: a group and its own part are both in the list)
                    var taken = new HashSet<List<int>>(g.Parts);
                    foreach (int t in twins.OrderByDescending(t => parts[t].group.Parts.Count))
                        if (!parts[t].group.Parts.Exists(p => taken.Contains(p))) {
                            taken.UnionWith(parts[t].group.Parts);
                            others.Add((parts[t].input, windingOf(parts[t].input, TrianglesOf(parts[t].group))));
                        }
                }
                // (a part that is closed encloses what it encloses, however thin its wall is)
                double least = g.Closed ? 0 : g.Parts.Count == 1 ? 1.0 / 16 : 1.0 / 4;
                int seen = 0, body = 0, decides = 0, wrong = 0;
                // (more points where one is wrong: a part of which little shows. Stopped as soon as the answer is clear, because the winding number of a file with many open edges takes long)
                for (; seen < (wrong > 0 ? MoreSamples : 1) * samples; ++seen) {
                    if (wrong > 0 && seen % 16 == 0 && (least == 0 || Bound(seen, body, -1) > least) && Bound(body, decides, -1) > LeastShown && Bound(decides, wrong, -1) > LostShare)
                        return true;
                    Vector3d p;
                    // (half of them between two points of its surface: a thin part across its box gets points inside too)
                    if ((seen & 1) == 0) {
                        Vector3d a = surfacePoint(m, tris, rnd), b = surfacePoint(m, tris, rnd);
                        p = a + rnd.NextDouble() * (b - a);
                    } else {
                        Vector3d d = g.Box.Diagonal;
                        p = g.Box.Min + new Vector3d(d.x * rnd.NextDouble(), d.y * rnd.NextDouble(), d.z * rnd.NextDouble());
                    }
                    // (in it: where its winding number is clear and not 0)
                    bool shows = Decides(p, input, own, others, windings, op, out bool inPart, out bool expected);
                    body += inPart ? 1 : 0;
                    if (!shows)
                        continue;
                    decides++;
                    wrong += expected != resultInside(p) ? 1 : 0;
                }
                // (a part of which almost nothing shows is as good as hidden: a repair may move a surface by as much)
                // (and where open sheets meet or bend, a wedge between them looks like a body (not for a closed part); the solid of a group whose parts are open by themselves fills more of it)
                return wrong > LostShare * decides && decides >= LeastShown * body && body >= least * seen;
            }

            /// <summary>
            /// whether p is in the part (inPart) and the part decides there whether the operation gives solid (expected): without the part, and without its twins (others), the answer differs. The numbers
            /// may be off by their bounds; where these add up to a doubt it is asked again with the full sums
            /// </summary>
            internal static bool Decides(Vector3d p, int input, WindingNumber own, List<(int input, WindingNumber winding)> others, List<WindingNumber> windings, ExactMeshBoolean.Operations op,
                out bool inPart, out bool expected)
            {
                expected = false;
                // (in it: where its winding number is clear and not 0)
                double part = own.At(p, true, out double partBound);
                inPart = Math.Abs(part) >= 0.5 && Clear(part);
                if (!inPart)
                    return false;
                double[] all = new double[windings.Count], rest = new double[windings.Count], slack = new double[windings.Count];
                for (bool exact = false; ; exact = true) {
                    bool sure = true;
                    for (int i = 0; i < all.Length; ++i)
                        all[i] = double.NaN;
                    Array.Clear(rest, 0, rest.Length);
                    Array.Clear(slack, 0, slack.Length);
                    rest[input] = exact ? own.Exact(p) : part;
                    slack[input] = partBound;
                    // (a twin that faces the other way is the other side of a thin wall)
                    foreach (var t in others) {
                        double bound = 0, w = exact ? t.winding.Exact(p) : t.winding.At(p, false, out bound);
                        sure &= bound == 0 || Math.Abs(w) > bound;
                        if (w > 0 == part > 0) {
                            rest[t.input] += w;
                            slack[t.input] += bound;
                        }
                    }
                    Func<int, double> whole = i => {
                        if (double.IsNaN(all[i])) {
                            double bound = 0;
                            all[i] = exact ? windings[i].Exact(p) : windings[i].At(p, false, out bound);
                            slack[i] += bound;
                        }
                        return all[i];
                    };
                    Func<int, bool> with = i => Math.Abs(whole(i)) >= 0.5, without = i => {
                        if (rest[i] == 0)
                            return with(i);
                        double left = Math.Abs(whole(i) - rest[i]);
                        sure &= slack[i] == 0 || Math.Abs(left - 0.5) > slack[i];
                        return left >= 0.5;
                    };
                    bool shows = with(input) != without(input);
                    if (shows) {
                        expected = Expected(all.Length, op, with);
                        shows = expected != Expected(all.Length, op, without);
                    }
                    if (sure || exact)
                        return shows;
                }
            }

            // the share of what shows of a part that must be missing, and the share of the part that must show
            const double LostShare = 0.25, LeastShown = 0.02;
            internal const int MoreSamples = 8;

            static Vector3d surfacePoint(DMesh3 m, List<int> tris, Random rnd)
            {
                Index3i v = m.GetTriangle(tris[rnd.Next(tris.Count)]);
                double a = rnd.NextDouble(), b = rnd.NextDouble();
                if (a + b > 1) {
                    a = 1 - a;
                    b = 1 - b;
                }
                Vector3d o = m.GetVertex(v.a);
                return o + a * (m.GetVertex(v.b) - o) + b * (m.GetVertex(v.c) - o);
            }

            // inside: a winding number that is not 0 (rounded), so an inside-out part counts as the solid it encloses, and a cavity inside a part with the other orientation is outside
            static Func<Vector3d, bool> Inside(WindingNumber w) { return p => Math.Abs(w.At(p)) >= 0.5; }

            // the boxes that the samples come from: one for each part, so that a small part far from the others gets its points too. The parts are taken by position. Parts
            // that are open by themselves (the pieces of a surface whose corners do not match) enclose something only together: those whose boxes meet share one box. Fewer
            // than four triangles enclose nothing and get no box, so loose triangles take no points from the solids. They look for each other a little farther (LooseReach of their size), because
            // the faces of one solid may not touch
            internal static void AddBoxes(DMesh3 m, List<AxisAlignedBox3d> boxes)
            {
                foreach (Group g in Groups(m, false))
                    boxes.Add(g.Box);
            }

            // singles: with the open parts of a group by themselves too (a leaf that is almost closed, among hundreds that meet)
            internal static List<Group> Groups(DMesh3 m, bool singles)
            {
                int[] vid = Weld(m);
                List<Group> open = new List<Group>(), groups = new List<Group>();
                foreach (List<int> part in Parts(m, vid)) {
                    var g = new Group { Box = AxisAlignedBox3d.Empty, Triangles = part.Count, Parts = new List<List<int>> { part } };
                    var odd = new HashSet<Index2i>();
                    foreach (int t in part) {
                        g.Box.Contain(m.GetTriBounds(t));
                        for (int e = 0; e < 3; ++e) {
                            Index2i k = edgeOf(m, vid, 3 * t + e);
                            if (k.a != k.b && !odd.Remove(k))
                                odd.Add(k);
                        }
                    }
                    double size = g.Size = g.Box.DiagonalLength;
                    g.Flat = isFlat(m, part, size);
                    g.Box.Expand(0.01 * size);
                    g.Reach = g.Box;
                    if (g.Triangles < 4)
                        g.Reach.Expand(LooseReach * size);
                    g.Closed = odd.Count == 0;
                    if (!g.Closed)
                        open.Add(g);
                    else if (g.Triangles >= 4)
                        groups.Add(g);
                }
                if (singles)
                    foreach (Group g in open)
                        if (g.Triangles >= 4)
                            groups.Add(new Group { Box = g.Box, Triangles = g.Triangles, Parts = g.Parts });
                List<Group> merged = Merged(open, MaxBoxTests);
                foreach (Group g in merged)
                    if (g.Triangles >= 4 && !(singles && g.Parts.Count == 1))
                        groups.Add(g);
                List<Group> flat = singles ? open.FindAll(g => g.Triangles >= 4 && g.Flat) : new List<Group>();
                if (flat.Count > 1) {
                    // (once more the flat ones alone, looking farther: the walls of a box with gaps between them, also beside a larger body. Beside the groups above, not in their place: in a
                    // larger group a lost part shows less)
                    foreach (Group g in flat)
                        g.Reach.Expand(LooseReach * g.Size);
                    var known = new HashSet<(List<int>, int)>(merged.ConvertAll(g => (first(g), g.Parts.Count)));
                    foreach (Group g in Merged(flat, MaxBoxTests))
                        if (g.Parts.Count > 1 && !known.Contains((first(g), g.Parts.Count)))
                            groups.Add(g);
                }
                return groups;
            }

            // the part of a group that comes first in the file (the parts of a mesh share no triangle)
            static List<int> first(Group g)
            {
                List<int> f = g.Parts[0];
                foreach (List<int> p in g.Parts)
                    if (p[0] < f[0])
                        f = p;
                return f;
            }

            // all corners within FlatShare of the size from the plane of the largest triangle
            const double FlatShare = 0.01;
            static bool isFlat(DMesh3 m, List<int> part, double size)
            {
                int largest = part[0];
                double area = -1;
                foreach (int t in part) {
                    double a = m.GetTriArea(t);
                    if (a > area) {
                        area = a;
                        largest = t;
                    }
                }
                Vector3d o = m.GetTriCentroid(largest), n = m.GetTriNormal(largest);
                foreach (int t in part) {
                    Index3i v = m.GetTriangle(t);
                    for (int k = 0; k < 3; ++k)
                        if (!(Math.Abs((m.GetVertex(v[k]) - o).Dot(n)) <= FlatShare * size))
                            return false;
                }
                return true;
            }

            internal sealed class Group
            {
                public AxisAlignedBox3d Box, Reach;      // (Reach: meets others; Box: gets the samples)
                public int Triangles;
                public bool Closed;                      // (by position)
                public bool Flat;                        // (one part: a plane sheet, which encloses nothing by itself)
                public double Size;                      // (one part: the diagonal of its box)
                public List<List<int>> Parts = new List<List<int>>();
                /// <summary> the groups that this one took in, while groups are being merged </summary>
                public List<Group> Joined;

                // the parts of all groups in it: its own first, then those of each group in turn. Once at the end, because a group can grow by one part at a time, a hundred thousand times
                public void TakeJoined()
                {
                    if (Joined == null)
                        return;
                    var parts = new List<List<int>>();
                    var left = new Stack<Group>();
                    left.Push(this);
                    while (left.Count > 0) {
                        Group g = left.Pop();
                        parts.AddRange(g.Parts);
                        for (int i = (g.Joined == null ? 0 : g.Joined.Count) - 1; i >= 0; --i)
                            left.Push(g.Joined[i]);
                    }
                    Parts = parts;
                    Joined = null;
                }
            }

            // the boxes that meet joined into one. After maxTests tests the rest is taken as one group
            internal const double LooseReach = 0.25;
            internal const long MaxBoxTests = 20000000;
            internal static List<Group> Merged(List<Group> groups, long maxTests)
            {
                // (a pass can leave groups that meet: a box that has grown can meet one that was tested or done before)
                for (int before = int.MaxValue; groups.Count < before && maxTests > 0 || before == int.MaxValue; ) {
                    before = groups.Count;
                    groups = MergedOnce(groups, ref maxTests);
                }
                return groups;
            }

            // one pass along x: a group that ends before the next box begins is done
            static List<Group> MergedOnce(List<Group> groups, ref long maxTests)
            {
                var order = new List<Group>(groups);
                order.Sort((a, b) => a.Reach.Min.CompareTo(b.Reach.Min));
                var done = new List<Group>();
                var active = new List<Group>();
                foreach (Group next in order) {
                    var g = new Group { Box = next.Box, Reach = next.Reach, Triangles = next.Triangles, Parts = new List<List<int>>(next.Parts) };
                    int kept = 0;
                    for (int i = 0; i < active.Count; ++i) {
                        Group h = active[i];
                        if (maxTests-- <= 0 || h.Reach.Intersects(g.Reach)) {
                            g.Box.Contain(h.Box);
                            g.Reach.Contain(h.Reach);
                            g.Triangles += h.Triangles;
                            (g.Joined = g.Joined ?? new List<Group>()).Add(h);
                        } else if (h.Reach.Max.x < next.Reach.Min.x)
                            done.Add(h);
                        else
                            active[kept++] = h;
                    }
                    active.RemoveRange(kept, active.Count - kept);
                    active.Add(g);
                }
                done.AddRange(active);
                foreach (Group g in done)
                    g.TakeJoined();
                return done;
            }

            static int find(int[] root, int i)
            {
                while (root[i] != i)
                    i = root[i] = root[root[i]];
                return i;
            }

            // for every vertex the number of its position (-0 is 0)
            internal static int[] Weld(DMesh3 m)
            {
                var id = new Dictionary<Vector3d, int>();
                var vid = new int[m.MaxVertexID];
                var zero = new Vector3d(0.0, 0.0, 0.0);
                foreach (int v in m.VertexIndices()) {
                    Vector3d p = m.GetVertex(v) + zero;
                    int k;
                    if (!id.TryGetValue(p, out k))
                        id[p] = k = id.Count;
                    vid[v] = k;
                }
                return vid;
            }

            // the triangles connected over common edges, by position (so a triangle soup has the parts of the same mesh with shared vertices), in the order of their first triangle
            internal static List<List<int>> Parts(DMesh3 m, int[] vid)
            {
                var root = new int[m.MaxTriangleID];
                for (int t = 0; t < root.Length; ++t)
                    root[t] = t;
                var first = new Dictionary<Index2i, int>();
                foreach (int t in m.TriangleIndices())
                    for (int e = 0; e < 3; ++e) {
                        Index2i k = edgeOf(m, vid, 3 * t + e);
                        int u;
                        if (k.a == k.b)
                            continue;
                        if (!first.TryGetValue(k, out u))
                            first[k] = t;
                        else
                            root[find(root, t)] = find(root, u);
                    }
                var at = new Dictionary<int, int>();
                var parts = new List<List<int>>();
                foreach (int t in m.TriangleIndices()) {
                    int r = find(root, t), p;
                    if (!at.TryGetValue(r, out p)) {
                        at[r] = p = parts.Count;
                        parts.Add(new List<int>());
                    }
                    parts[p].Add(t);
                }
                return parts;
            }

            /// <summary> the parts of a mesh by position, oriented as Reading does: the box and the volume (without sign) of each </summary>
            internal static List<(AxisAlignedBox3d box, double volume, int triangles)> PartsOf(DMesh3 mesh)
            {
                DMesh3 m = Reading(mesh);
                var result = new List<(AxisAlignedBox3d, double, int)>();
                foreach (List<int> part in Parts(m, Weld(m))) {
                    var box = AxisAlignedBox3d.Empty;
                    foreach (int t in part)
                        box.Contain(m.GetTriBounds(t));
                    // (from the centre of the part, not from the origin: a small part far away, or one with a hole)
                    Vector3d c = box.Center;
                    double volume = 0;
                    foreach (int t in part) {
                        Index3i v = m.GetTriangle(t);
                        volume += (m.GetVertex(v.a) - c).Dot((m.GetVertex(v.b) - c).Cross(m.GetVertex(v.c) - c)) / 6;
                    }
                    result.Add((box, Math.Abs(volume), part.Count));
                }
                return result;
            }

            /// <summary>
            /// The input as it is read: the mesh itself, or a copy where a patch (triangles connected over edges with two triangles, by position, so a triangle soup too) runs such an edge twice in the
            /// same direction. The winding number of such a patch means nothing, so it is oriented consistently, in the orientation that most of its area has. All other patches keep the orientation
            /// that the file gives them. (Not the oriented copy of MeshRobustRepair: the check must not share the reading of the repair that it checks)
            /// </summary>
            internal static DMesh3 Reading(DMesh3 m) { return Reading(m, out _); }

            /// <summary> file: the same with every open patch as the file gives it (its own word, see FileSolid); the reading itself if no open patch was changed </summary>
            internal static DMesh3 Reading(DMesh3 m, out DMesh3 file)
            {
                int[] vid = Weld(m);
                // the sides (triangle * 3 + corner) at an edge; -1: more than two
                var at = new Dictionary<Index2i, Index2i>();
                foreach (int t in m.TriangleIndices())
                    for (int e = 0; e < 3; ++e) {
                        Index2i k = edgeOf(m, vid, 3 * t + e), sides;
                        if (k.a == k.b)
                            continue;
                        if (!at.TryGetValue(k, out sides))
                            at[k] = new Index2i(3 * t + e, -1);
                        else
                            at[k] = sides.a >= 0 && sides.b < 0 ? new Index2i(sides.a, 3 * t + e) : new Index2i(-1, -1);
                    }
                var flip = new bool[m.MaxTriangleID];
                var seen = new bool[m.MaxTriangleID];
                var patch = new List<int>();
                DMesh3 read = null, closed = null;
                bool openChanged = false;
                foreach (int t0 in m.TriangleIndices()) {
                    if (seen[t0])
                        continue;
                    patch.Clear();
                    patch.Add(t0);
                    seen[t0] = true;
                    double kept = 0, turned = 0;
                    bool open = false;
                    for (int i = 0; i < patch.Count; ++i) {
                        int t = patch[i];
                        if (flip[t])
                            turned += m.GetTriArea(t);
                        else
                            kept += m.GetTriArea(t);
                        for (int e = 0; e < 3; ++e) {
                            Index2i k = edgeOf(m, vid, 3 * t + e), sides;
                            if (k.a == k.b)
                                continue;
                            sides = at[k];
                            if (sides.b < 0) {
                                open |= sides.a >= 0;
                                continue;
                            }
                            int other = sides.a == 3 * t + e ? sides.b : sides.a, u = other / 3;
                            if (seen[u])
                                continue;
                            seen[u] = true;
                            flip[u] = flip[t] ^ (startOf(m, vid, 3 * t + e) == startOf(m, vid, other));
                            patch.Add(u);
                        }
                    }
                    bool most = turned > kept;
                    foreach (int t in patch)
                        if (flip[t] != most) {
                            read = read ?? new DMesh3(m);
                            read.ReverseTriOrientation(t);
                            openChanged |= open;
                            if (!open) {
                                closed = closed ?? new DMesh3(m);
                                closed.ReverseTriOrientation(t);
                            }
                        }
                }
                read = read ?? m;
                file = openChanged ? closed ?? m : read;
                return read;
            }

            static int startOf(DMesh3 m, int[] vid, int side) { return vid[m.GetTriangle(side / 3)[side % 3]]; }

            static Index2i edgeOf(DMesh3 m, int[] vid, int side)
            {
                Index3i t = m.GetTriangle(side / 3);
                int a = vid[t[side % 3]], b = vid[t[(side % 3 + 1) % 3]];
                return new Index2i(Math.Min(a, b), Math.Max(a, b));
            }
        }
    }
}
