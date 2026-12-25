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
        /// with both sides, but others that speak for a hollow space, so it stays empty as in the input as given (also with Parts 0): it can be a solid. A result with it is marked where one side is read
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

        // The inputs with a copy with one side in place of each one that has doubled parts, or null if none is read; found names all inputs with such parts
        List<DMesh3> readDoubled(bool oneSide, List<SolidBooleanDoubledInput> found)
        {
            List<DMesh3> given = Inputs, read = null;
            for (int i = 0; given != null && i < given.Count && !Cancellation.IsCancellationRequested; ++i) {
                if (given[i] == null || statedSheet(i))
                    continue;
                DMesh3 copy = null;
                SolidBooleanDoubledInput d = oneSide && RepairOnRefusalCache != null ? RepairOnRefusalCache.FindOneSide(given[i], out copy) : null;
                if (d == null) {
                    DoubledParts parts = DoubledParts.Find(given[i], DoubledMaxOpenShare);
                    if (parts == null)
                        continue;
                    d = DoubledEntry(i, parts, oneSide && parts.Any);
                    if (d.ReadOneSide) {
                        copy = parts.OneSide(given[i]);
                        RepairOnRefusalCache?.AddOneSide(given[i], copy, d);
                    }
                }
                d.Index = i;
                found.Add(d);
                if (d.ReadOneSide) {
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
            List<DMesh3> given = Inputs, read = readDoubled(DoubledPartsMode == DoubledPartsModes.ReadOneSide, found);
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

        // The route with the doubled parts of the inputs read by one side, where the mode asks for it
        bool computeRoute(Stopwatch total)
        {
            var found = new List<SolidBooleanDoubledInput>();
            bool oneSide = DoubledPartsMode == DoubledPartsModes.ReadOneSide;
            List<DMesh3> given = Inputs, read = readDoubled(oneSide, found);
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
            Report.RepairVolumeNotConfirmed |= done && oneSide && found.Exists(d => d.UnclearSides);
            if (read != null) {
                var steps = new List<SolidBooleanRouteStep>();
                foreach (SolidBooleanDoubledInput d in found.FindAll(x => x.ReadOneSide))
                    steps.Add(new SolidBooleanRouteStep { Name = "ReadOneSide", Input = d.Index, Reason = "input " + d.Index + " has " + doubledText(d),
                        Change = "the run uses a copy with the side that faces out of the part" });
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
            return fail(PipelineStatus.DoubledInput, doubledError(found), total);
        }

        internal static SolidBooleanDoubledInput DoubledEntry(int i, DoubledParts parts, bool oneSide)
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
