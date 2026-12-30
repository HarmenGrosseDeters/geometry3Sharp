using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Linq;
using System.Threading;
using g3;

namespace gs
{
    public partial class SolidBooleanPipeline
    {
        // RepairOnRefusal: the running Compute() may look for closed parts to turn (TurnedParts). The search takes longer than the boolean of a solid with hollow spaces, so
        // it comes after the first run, and only where that one can have such a part
        bool turnSearch;
        // the self-intersecting pairs that the last boolean found in its inputs, -1 where that is not known
        int selfPairs = -1;
        // what the route says where a run with parts turned took the place of an answer without them
        string turnedChange;
        // (tests: look for such parts after every run; the steps "search", "turned run" and "run as given")
        internal bool TurnSearchAlwaysForTests;
        internal Action<string> TurnStepsForTests;

        // Whether an input can have an inside-out part after computeRoute0. A refused run: yes. With an answer, the boolean has found no negative winding number in front of a surface. That says
        // everything about a surface that no other one crosses; where they cross, one side can be hidden: such a part in another one leaves a dent
        bool mayHavePartsToTurn(bool answered)
        {
            if (TurnSearchAlwaysForTests || !answered || selfPairs != 0 || route.Count > 0 || Report.RepairedInputs.Count > 0)
                return true;
            // (a Difference does not look at crossings outside the first input, an Intersection at none outside another one)
            for (int i = Operation == ExactMeshBoolean.Operations.Union ? Inputs.Count : Operation == ExactMeshBoolean.Operations.Difference ? 1 : 0; i < Inputs.Count; ++i)
                if (Inputs[i] != null && !isSheet(i) && insideOutPartMayCross(Inputs[i]))
                    return true;
            return false;
        }

        // the run once more with the parts turned, if there are any. An answer of the first run gives way to another one only with a mark, and stays if there is no other
        bool turnedRun(Stopwatch total, bool answered)
        {
            TurnStepsForTests?.Invoke("search");
            List<DMesh3> asRead = Inputs, turned = turnParts();
            if (turned == null || Cancellation.IsCancellationRequested)
                return answered;
            DMesh3 first = answered ? Result : null;
            Inputs = turned;
            TurnStepsForTests?.Invoke("turned run");
            bool done = computeRoute0(total);
            if (!answered || Status == PipelineStatus.Cancelled)
                return done;
            if (done) {
                // (turning only adds to an input, so a result of the same volume is the same solid; in a Difference with parts turned on both sides, one piece can come and another one of the same
                // volume and area go)
                bool bothSides = Operation == ExactMeshBoolean.Operations.Difference && readTurned.Any(u => u.Index == 0 && u.Parts > 0) && readTurned.Any(u => u.Index > 0 && u.Parts > 0);
                bool same = sameSolid(first, Result);
                if (bothSides || !same)
                    turnedChange = "; as given, the inputs " + (same ? "can " : "") + "have another result: there these parts are missing, and take away what they cover of the others";
                return true;
            }
            Inputs = asRead;
            TurnStepsForTests?.Invoke("run as given");
            // (named, and marked, as parts that may be meant as they are)
            foreach (SolidBooleanTurnedInput u in readTurned) {
                u.UnclearParts += u.Parts;
                u.Parts = u.Triangles = 0;
                u.Volume = 0;
            }
            return computeRoute0(total);
        }

        // the inputs with a copy in place of each one that has parts to turn, or null if there is none; readTurned names them, and those with parts that may be either
        List<DMesh3> turnParts()
        {
            List<DMesh3> read = null;
            for (int i = 0; i < Inputs.Count && !Cancellation.IsCancellationRequested; ++i) {
                DMesh3 mesh = Inputs[i], copy = null;
                if (mesh == null || statedSheet(i))
                    continue;
                SolidBooleanTurnedInput u = null;
                SolidBooleanRepairCache kept = keptFor(mesh, false);
                if (kept == null || !kept.FindReading(mesh, true, false, out copy, out _, out u)) {
                    List<List<int>> inward = partsToTurn(mesh, out double volume, out int unclear, out int between);
                    if (unclear > 0 || inward != null)
                        u = new SolidBooleanTurnedInput { UnclearParts = unclear, PartsBetween = between };
                    if (inward != null) {
                        u.Parts = inward.Count;
                        u.Volume = volume;
                        u.Triangles = inward.Sum(part => part.Count);
                        copy = TurnedParts.Turned(mesh, inward);
                    }
                    if (RepairOnRefusalCache != null || copy != null)
                        keptFor(mesh, true)?.AddReading(mesh, true, false, copy, null, u);
                }
                if (u != null) {
                    u.Index = i;
                    readTurned.Add(u);
                }
                if (copy != null) {
                    read = read ?? new List<DMesh3>(Inputs);
                    read[i] = copy;
                }
            }
            return read;
        }

        static bool sameSolid(DMesh3 a, DMesh3 b)
        {
            if (a == null || b == null || a.TriangleCount == 0 || b.TriangleCount == 0)
                return (a == null || a.TriangleCount == 0) == (b == null || b.TriangleCount == 0);
            MeasureInput(a, out double volumeA, out double areaA);
            MeasureInput(b, out double volumeB, out double areaB);
            return Math.Abs(areaA - areaB) <= 1e-9 * areaA && Math.Abs(volumeA - volumeB) <= 1e-9 * areaA * Math.Sqrt(areaA);
        }

        // whether a component of negative volume may meet another one (or there is a component with an open edge: then nothing is said). A hollow space in its solid does not
        static bool insideOutPartMayCross(DMesh3 mesh)
        {
            if (!mesh.IsClosed())
                return true;
            int[][] parts = componentsOf(mesh);
            var inward = new List<int[]>();
            var boxes = new List<AxisAlignedBox3d>();
            var isInward = new bool[mesh.MaxTriangleID];
            foreach (int[] part in parts) {
                Vector3d o = mesh.GetVertex(mesh.GetTriangle(part[0]).a);
                double volume = 0;
                AxisAlignedBox3d box = AxisAlignedBox3d.Empty;
                foreach (int t in part) {
                    Index3i i = mesh.GetTriangle(t);
                    Vector3d a = mesh.GetVertex(i.a), b = mesh.GetVertex(i.b), c = mesh.GetVertex(i.c);
                    volume += (a - o).Dot((b - o).Cross(c - o));
                    box.Contain(a); box.Contain(b); box.Contain(c);
                }
                if (volume > 0)
                    continue;
                foreach (int t in part)
                    isInward[t] = true;
                inward.Add(part);
                boxes.Add(box);
            }
            if (inward.Count == 0)
                return false;
            int[] order = Enumerable.Range(0, boxes.Count).OrderBy(k => boxes[k].Min.x).ToArray();
            for (int k = 0; k < order.Length; ++k)
                for (int j = k + 1; j < order.Length && boxes[order[j]].Min.x <= boxes[order[k]].Max.x; ++j)
                    if (boxes[order[k]].Intersects(boxes[order[j]]))
                        return true;
            DMesh3 walls = new DMesh3(mesh), others = new DMesh3(mesh);
            foreach (int t in mesh.TriangleIndices())
                (isInward[t] ? others : walls).RemoveTriangle(t, false, false);
            return new DMeshAABBTree3(others, true).TestIntersection(new DMeshAABBTree3(walls, true));
        }
    }
}
