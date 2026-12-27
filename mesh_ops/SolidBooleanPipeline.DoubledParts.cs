using System;
using System.Collections.Generic;
using System.Diagnostics;
using g3;

namespace gs
{
    /// <summary> an input of SolidBooleanPipeline that has solid parts stored with both sides of every triangle (SolidBooleanPipeline.DoubledPartsMode) </summary>
    public sealed class SolidBooleanDoubledInput
    {
        /// <summary> index of the input </summary>
        public int Index;
        /// <summary> the parts (triangles connected over edges), and those of them that have a small opening (SolidBooleanPipeline.OpenShare up to 0.45) </summary>
        public int Parts, OpenParts;
        /// <summary>
        /// parts inside another one, shut in between others, or in a hollow space of the file: the file does not say whether they are solids or the walls of hollow spaces (a room that is cut out as a block
        /// and the rest around it has the same triangles as a solid with both sides in the room). Read as solids
        /// </summary>
        public int NestedParts;
        /// <summary>
        /// a part with an opening consists of walls that meet in edges of more than two triangles, so it is a guess which side of a wall faces out; or a closed space between touching solids has walls
        /// with both sides, but others that speak for a hollow space, so it stays empty as in the input as given (also with Parts 0): it can be a solid; or, beside a wall that is split at some corners only, a wall would have to face both ways, or a block is left out. A result with it is marked where one side is read
        /// (SolidBooleanReport.RepairVolumeNotConfirmed)
        /// </summary>
        public bool UnclearSides;
        /// <summary> triangles that belong to the second side of the parts </summary>
        public int Triangles;
        /// <summary> the volume that the parts enclose, each by itself, which the winding number of the input as given does not see </summary>
        public double Volume;
        /// <summary> the run used a copy of the input with one side of every part </summary>
        public bool ReadOneSide;
    }

    /// <summary>
    /// with RepairOnRefusal: an input with closed parts that are inside out while the file as a whole is not, eg a mirrored copy of a part. A boolean would lose them, so the run uses a copy with
    /// these parts turned. The wall of a hollow space runs that way too, but lies in the solid around it, and stays. Where a file has a part that may be either, nothing in it is turned: a refusal
    /// repairs the file, and a result that is not checked against the repair, or has such a part that lies partly in the others, is marked (SolidBooleanReport.RepairVolumeNotConfirmed)
    /// </summary>
    public sealed class SolidBooleanTurnedInput
    {
        /// <summary> index of the input </summary>
        public int Index;
        /// <summary> how many parts were turned, and their triangles </summary>
        public int Parts, Triangles;
        /// <summary> closed inside-out parts that may be solids or walls of hollow spaces, eg one that comes out of the body, or two walls that lie over each other. With one of them nothing is turned, except where all but a short end of it is in the body </summary>
        public int UnclearParts;
        // (of these, those that are partly in the solid of the other parts: no check after the boolean can tell what they are)
        internal int PartsBetween;
        /// <summary> the volume they enclose, each by itself </summary>
        public double Volume;
    }

    public partial class SolidBooleanPipeline
    {
        /// <summary> what happens to an input with solid parts that are stored with both sides of every triangle </summary>
        public enum DoubledPartsModes
        {
            /// <summary> the input is used as given. The two sides cancel, so the part is not there for the boolean; Report.DoubledInputs names the input. With RepairOnRefusal a repair can still read it as a solid; the result is then marked </summary>
            Report = 0,
            /// <summary> Compute() fails with Status DoubledInput </summary>
            Refuse = 1,
            /// <summary> the run uses a copy with one side of every such part, the one that faces out of it (default) </summary>
            ReadOneSide = 2
        }

        /// <summary>
        /// Files made for renderers that draw front faces only store a surface with both sides: every triangle twice, with the same corners and opposite orientation. The winding
        /// numbers of the two sides add up to 0, so such a solid is empty for a boolean: missing from a Union, and nothing is left of it in an Intersection (#3729).
        /// By default one side is read. Report.DoubledInputs lists these inputs in every mode. An input with the role Sheet is not looked at
        /// </summary>
        public DoubledPartsModes DoubledPartsMode = DoubledPartsModes.ReadOneSide;

        // (above it a doubled part is a sheet seen from both sides, eg a leaf. The default of RepairOnRefusalMaxOpenShare: half a sphere has 0.5)
        internal const double DoubledMaxOpenShare = 0.45;

        // The inputs with a copy in place of each one that has doubled parts or, with turn, inside-out parts beside others (TurnedParts), or null if there is none; found and turned name them
        List<DMesh3> readParts(bool oneSide, bool turn, List<SolidBooleanDoubledInput> found, List<SolidBooleanTurnedInput> turned)
        {
            List<DMesh3> given = Inputs, read = null;
            for (int i = 0; given != null && i < given.Count && !Cancellation.IsCancellationRequested; ++i) {
                if (given[i] == null || statedSheet(i))
                    continue;
                DMesh3 copy = null;
                SolidBooleanDoubledInput d = null;
                SolidBooleanTurnedInput u = null;
                SolidBooleanRepairCache kept = oneSide || turn ? keptFor(given[i], false) : null;
                bool cached = kept != null && kept.FindReading(given[i], turn, oneSide, out copy, out d, out u);
                if (!cached) {
                    DoubledParts parts = DoubledParts.Find(given[i], DoubledMaxOpenShare);
                    if (parts != null)
                        d = DoubledEntry(i, parts, oneSide && parts.Any);
                    if (d != null && d.ReadOneSide)
                        copy = parts.OneSide(given[i]);
                    if (turn) {
                        List<List<int>> inward = TurnedParts.Find(copy ?? given[i], out double volume, out int unclear, out int between);
                        if (unclear > 0)
                            u = new SolidBooleanTurnedInput { UnclearParts = unclear, PartsBetween = between };
                        if (inward != null) {
                            u = new SolidBooleanTurnedInput { Parts = inward.Count, Volume = volume, UnclearParts = unclear, PartsBetween = between };
                            foreach (List<int> part in inward)
                                u.Triangles += part.Count;
                            copy = TurnedParts.Turned(copy ?? given[i], inward);
                        }
                    }
                    // (without a cache of the caller only a copy is worth keeping: its repair is found by it)
                    if ((oneSide || turn) && (RepairOnRefusalCache != null || copy != null))
                        keptFor(given[i], true)?.AddReading(given[i], turn, oneSide, copy, d, u);
                }
                if (d != null) {
                    d.Index = i;
                    found.Add(d);
                }
                if (u != null) {
                    u.Index = i;
                    turned.Add(u);
                }
                if (copy != null) {
                    read = read ?? new List<DMesh3>(given);
                    read[i] = copy;
                }
            }
            return read;
        }

        // (the triangle counts of the report are those of the inputs as given)
        void countAsGiven(List<SolidBooleanDoubledInput> found)
        {
            foreach (SolidBooleanDoubledInput d in found)
                if (d.ReadOneSide && Report.InputTriangles != null && d.Index < Report.InputTriangles.Length)
                    Report.InputTriangles[d.Index] = Inputs[d.Index].TriangleCount;
        }

        // Diagnose() on the inputs as Compute() reads them: a doubled part with an opening is an open input there
        bool diagnoseRoute()
        {
            var found = new List<SolidBooleanDoubledInput>();
            List<DMesh3> given = Inputs, read = readParts(DoubledPartsMode == DoubledPartsModes.ReadOneSide, false, found, new List<SolidBooleanTurnedInput>());
            bool ok;
            try {
                if (read != null)
                    Inputs = read;
                ok = diagnoseAsRead(found);
            } finally {
                Inputs = given;
            }
            Report.DoubledInputs = found;
            countAsGiven(found);
            return ok;
        }

        // ResultProvenance names the triangles of the read copies: where the reading turned one, Reversed is set about the caller's triangle
        void reversedAsGiven(List<DMesh3> read)
        {
            for (int t = 0; ResultProvenance != null && t < ResultProvenance.Length; ++t) {
                TriangleProvenance p = ResultProvenance[t];
                if (p.IsValid == false || read[p.MeshIndex] == Inputs[p.MeshIndex])
                    continue;
                Index3i g = Inputs[p.MeshIndex].GetTriangle(p.SourceTriangle), r = read[p.MeshIndex].GetTriangle(p.SourceTriangle);
                // (a copy keeps the vertex ids and their order, except where the reading turned the triangle)
                if (r.a == g.a && r.b == g.b && r.c == g.c)
                    continue;
                p.Reversed = !p.Reversed;
                ResultProvenance[t] = p;
            }
        }

        // The route with the doubled parts of the inputs read by one side, where the mode asks for it, and with RepairOnRefusal the inside-out parts turned
        bool computeRoute(Stopwatch total)
        {
            var found = new List<SolidBooleanDoubledInput>();
            var turned = new List<SolidBooleanTurnedInput>();
            bool oneSide = DoubledPartsMode == DoubledPartsModes.ReadOneSide;
            // (not where the caller wants inside-out parts as they are, or oriented by nesting)
            bool turn = RepairOnRefusal && !AllowInsideOutInputs && Orientation != ExactMeshBoolean.OrientationModes.ByNesting;
            List<DMesh3> given = Inputs, read = readParts(oneSide, turn, found, turned);
            readDoubled = found;
            readTurned = turned;
            dustRefused = false;
            bool refuse = found.Exists(d => d.Parts > 0) && DoubledPartsMode == DoubledPartsModes.Refuse;
            bool done;
            try {
                if (read != null)
                    Inputs = read;
                done = refuse ? refuseDoubled(found, total) : computeRouteAsRead(total);
                if (done) {
                    reportOtherDifferences(Inputs);
                    if (lookForFilledHollows)
                        findFilledHollows();
                }
            } finally {
                Inputs = given;
            }
            if (read != null)
                reversedAsGiven(read);
            Report.DoubledInputs = found;
            Report.TurnedInputs = turned;
            // (a report that is kept does not keep the copies)
            foreach (SolidBooleanInputRepair r in Report.RepairedInputs)
                r.Copy = null;
            Report.RepairResultRefused |= !done && dustRefused;
            Report.RepairVolumeNotConfirmed |= done && readingNotConfirmed(Report.RepairedInputs);
            if (read != null) {
                var steps = new List<SolidBooleanRouteStep>();
                foreach (SolidBooleanDoubledInput d in found.FindAll(x => x.ReadOneSide))
                    steps.Add(new SolidBooleanRouteStep { Name = "ReadOneSide", Input = d.Index, Reason = "input " + d.Index + " has " + doubledText(d),
                        Change = "the run uses a copy with the side that faces out of the part" });
                foreach (SolidBooleanTurnedInput u in turned.FindAll(x => x.Parts > 0))
                    steps.Add(new SolidBooleanRouteStep { Name = "TurnParts", Input = u.Index, Reason = "input " + u.Index + " has " + u.Parts + " closed part(s) that are inside out beside others that are not (" + u.Triangles + " triangles)",
                        Change = "the run uses a copy with these parts turned" });
                countAsGiven(found);
                route.InsertRange(0, steps);
            }
            return done;
        }

        bool refuseDoubled(List<SolidBooleanDoubledInput> found, Stopwatch total)
        {
            Result = null;
            ResultProvenance = null;
            BooleanStatus = ExactMeshBoolean.BooleanStatus.NotComputed;
            SheetReason = ExactMeshBoolean.SheetRefusal.None;
            route = new List<SolidBooleanRouteStep>();
            Report = new SolidBooleanReport { Route = route };
            resetRemediationContext();
            // (wrong options and coordinates that are not finite are refused first, as in every other run)
            if (!validateOptions(total) || !allInputsFinite(total))
                return false;
            return fail(PipelineStatus.DoubledInput, doubledError(found), total);
        }

        internal static SolidBooleanDoubledInput DoubledEntry(int i, DoubledParts parts, bool oneSide)
        {
            return new SolidBooleanDoubledInput { Index = i, Parts = parts.Parts, OpenParts = parts.Open, NestedParts = parts.Nested, UnclearSides = parts.Unclear, Triangles = parts.Drop.Count, Volume = parts.Volume, ReadOneSide = oneSide };
        }

        // (an entry without such a part, Parts 0, only says that the sides of a part are unclear: it is not refused)
        static string doubledError(List<SolidBooleanDoubledInput> found)
        {
            found = found.FindAll(d => d.Parts > 0);
            return "input " + found[0].Index + " has " + doubledText(found[0]) + (found.Count > 1 ? " (and " + (found.Count - 1) + " more input(s))" : "")
                + ": the winding number of both sides is 0, so the boolean would take the part as empty (DoubledPartsMode)";
        }

        static string doubledText(SolidBooleanDoubledInput d)
        {
            return d.Parts + " part(s) stored with both sides of every triangle (" + d.Triangles + " triangles twice)";
        }
    }
}
