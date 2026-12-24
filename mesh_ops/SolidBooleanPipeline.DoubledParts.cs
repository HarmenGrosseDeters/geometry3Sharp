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
        /// <summary> parts inside another one, or shut in between others: the file does not say whether they are solids or the walls of hollow spaces. Read as solids </summary>
        public int NestedParts;
        /// <summary>
        /// a part with an opening consists of walls that meet in edges of more than two triangles, so it is a guess which side of a wall faces out; or a closed space between touching solids has walls
        /// with both sides, but too few of them to take it for a solid, so it is left empty (also with Parts 0). A result with it is marked where one side is read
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
            /// <summary> the input is used as given. The two sides cancel, so the part is not there for the boolean; Report.DoubledInputs names the input (default) </summary>
            Report = 0,
            /// <summary> Compute() fails with Status DoubledInput </summary>
            Refuse = 1,
            /// <summary> the run uses a copy with one side of every such part, the one that faces out of it </summary>
            ReadOneSide = 2
        }

        /// <summary>
        /// Files made for renderers that draw front faces only store a surface with both sides: every triangle twice, with the same corners and opposite orientation. The winding
        /// numbers of the two sides add up to 0, so such a solid is empty for a boolean: missing from a Union, and nothing is left of it in an Intersection (#3729).
        /// Report.DoubledInputs lists these inputs in every mode. With RepairOnRefusal the mode Report acts as ReadOneSide. An input with the role Sheet is not looked at
        /// </summary>
        public DoubledPartsModes DoubledPartsMode = DoubledPartsModes.Report;

        // (above it a doubled part is a sheet seen from both sides, eg a leaf. The default of RepairOnRefusalMaxOpenShare: half a sphere has 0.5)
        internal const double DoubledMaxOpenShare = 0.45;

        // The route with the doubled parts of the inputs read by one side, where the mode asks for it, and with RepairOnRefusal the inside-out parts turned (TurnedParts)
        bool computeRoute(Stopwatch total)
        {
            var found = new List<SolidBooleanDoubledInput>();
            var turned = new List<SolidBooleanTurnedInput>();
            List<DMesh3> given = Inputs, read = null;
            bool oneSide = DoubledPartsMode == DoubledPartsModes.ReadOneSide || (DoubledPartsMode == DoubledPartsModes.Report && RepairOnRefusal);
            // (not where the caller wants inside-out parts as they are, or oriented by nesting)
            bool turn = RepairOnRefusal && !AllowInsideOutInputs && Orientation != ExactMeshBoolean.OrientationModes.ByNesting;
            for (int i = 0; given != null && i < given.Count && !Cancellation.IsCancellationRequested; ++i) {
                if (given[i] == null || statedSheet(i))
                    continue;
                DMesh3 copy = null;
                SolidBooleanDoubledInput d = null;
                SolidBooleanTurnedInput u = null;
                bool cached = (oneSide || turn) && RepairOnRefusalCache != null && RepairOnRefusalCache.FindReading(given[i], turn, oneSide, out copy, out d, out u);
                if (!cached) {
                    DoubledParts parts = DoubledParts.Find(given[i], DoubledMaxOpenShare);
                    if (parts != null)
                        d = entryOf(i, parts, oneSide && parts.Any);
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
                    if (oneSide || turn)
                        RepairOnRefusalCache?.AddReading(given[i], turn, oneSide, copy, d, u);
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
            bool refuse = found.Exists(d => d.Parts > 0) && DoubledPartsMode == DoubledPartsModes.Refuse;
            bool done;
            try {
                if (read != null)
                    Inputs = read;
                done = refuse ? refuseDoubled(found, total) : computeRouteAsRead(total);
            } finally {
                Inputs = given;
            }
            Report.DoubledInputs = found;
            Report.TurnedInputs = turned;
            Report.RepairVolumeNotConfirmed |= done && oneSide && found.Exists(d => d.UnclearSides);
            // (where the input was repaired, the checks of the repaired copy have compared the result with the file, except for a part that may be either)
            Report.RepairVolumeNotConfirmed |= done && turned.Exists(u => u.PartsBetween > 0 || (u.UnclearParts > 0 && !Report.RepairedInputs.Exists(r => r.Index == u.Index)));
            if (read != null) {
                var steps = new List<SolidBooleanRouteStep>();
                foreach (SolidBooleanDoubledInput d in found.FindAll(x => x.ReadOneSide)) {
                    steps.Add(new SolidBooleanRouteStep { Name = "ReadOneSide", Input = d.Index, Reason = "input " + d.Index + " has " + doubledText(d),
                        Change = "the run uses a copy with the side that faces out of the part" });
                    if (Report.InputTriangles != null && d.Index < Report.InputTriangles.Length)
                        Report.InputTriangles[d.Index] = given[d.Index].TriangleCount;
                }
                foreach (SolidBooleanTurnedInput u in turned.FindAll(x => x.Parts > 0))
                    steps.Add(new SolidBooleanRouteStep { Name = "TurnParts", Input = u.Index, Reason = "input " + u.Index + " has " + u.Parts + " closed part(s) that are inside out beside others that are not (" + u.Triangles + " triangles)",
                        Change = "the run uses a copy with these parts turned" });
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
            return fail(PipelineStatus.DoubledInput, doubledError(found), total);
        }

        // (Diagnose: which inputs, nothing is read)
        List<SolidBooleanDoubledInput> findDoubled()
        {
            var found = new List<SolidBooleanDoubledInput>();
            for (int i = 0; i < Inputs.Count && !Cancellation.IsCancellationRequested; ++i) {
                DoubledParts parts = statedSheet(i) ? null : DoubledParts.Find(Inputs[i], DoubledMaxOpenShare);
                if (parts != null)
                    found.Add(entryOf(i, parts, false));
            }
            return found;
        }

        static SolidBooleanDoubledInput entryOf(int i, DoubledParts parts, bool oneSide)
        {
            return new SolidBooleanDoubledInput { Index = i, Parts = parts.Parts, OpenParts = parts.Open, NestedParts = parts.Nested, UnclearSides = parts.Unclear, Triangles = parts.Drop.Count, Volume = parts.Volume, ReadOneSide = oneSide };
        }

        static string doubledError(List<SolidBooleanDoubledInput> found)
        {
            return "input " + found[0].Index + " has " + doubledText(found[0]) + (found.Count > 1 ? " (and " + (found.Count - 1) + " more input(s))" : "")
                + ": the winding number of both sides is 0, so the boolean would take the part as empty (DoubledPartsMode)";
        }

        static string doubledText(SolidBooleanDoubledInput d)
        {
            return d.Parts + " part(s) stored with both sides of every triangle (" + d.Triangles + " triangles twice)";
        }
    }
}
