using System;
using System.Collections.Generic;
using g3;

namespace gs
{
    /// <summary>
    /// The repairs of earlier runs with SolidBooleanPipeline.RepairOnRefusal, by input mesh, for further runs with the same meshes (SolidBooleanPipeline.RepairOnRefusalCache).
    /// An entry stands for one mesh object in the state it had: it is not used after a change that DMesh3.Timestamp counts. A change through the raw buffers
    /// (eg DMesh3.VerticesBuffer) does not count there; call Clear() after one. The cache keeps the meshes and their repaired copies alive, at most Capacity of them (the
    /// oldest goes first). It may be shared by pipelines on several threads; two that need the same repair at the same time may both compute it
    /// </summary>
    public sealed class SolidBooleanRepairCache
    {
        internal sealed class Entry
        {
            public readonly DMesh3 Input;
            public readonly int Timestamp;
            public readonly bool NewSurface;        // (MeshRobustRepair.NewSurfaceFallback of the repair)
            // the repaired copy, or why the repair was refused. Booleans do not change their inputs; RepairedTimestamp guards the copy all the same
            public DMesh3 Repaired;
            public int RepairedTimestamp;
            public MeshRobustRepair.ResultPaths Path;
            public double VolumeIoU;
            public int UnclearShellsFilled;
            public List<MeshRobustRepairHollows.ShellPoints> UnclearShellPoints, OtherFilledShellPoints;
            public int WallsAcrossBodies, WallsUnderAHole, DoubtfulHollowSpaces;
            public bool HollowSpacesPutBack;
            public int OpenPartsLost;
            public double OpenPartsLostAreaShare;
            public SolidBooleanInputRepair.LossesOfRepair Losses;
            public string Refused;
            public SolidBooleanPipeline.CopyDifference Difference;

            public Entry(DMesh3 input, bool newSurface = true)
            {
                Input = input;
                NewSurface = newSurface;
                Timestamp = input.Timestamp;
            }
        }

        readonly List<Entry> entries = new List<Entry>();

        /// <summary> how many input meshes the cache keeps, at least 1 </summary>
        public readonly int Capacity;

        /// <summary> a cache for at most capacity input meshes </summary>
        public SolidBooleanRepairCache(int capacity = 8)
        {
            if (capacity < 1)
                throw new ArgumentOutOfRangeException("capacity");
            Capacity = capacity;
        }

        /// <summary> how many input meshes the cache holds </summary>
        public int Count { get { lock (entries) return entries.Count; } }

        /// <summary> forget all repairs </summary>
        public void Clear()
        {
            lock (entries) {
                entries.Clear();
                readings.Clear();
            }
        }

        // how a run reads an input before the boolean (SolidBooleanPipeline.DoubledPartsMode, TurnedInputs): the entries above are found by the mesh, so a copy has to be the same one in every run
        sealed class Reading
        {
            public DMesh3 Input, Copy;      // (Copy null: the input is used as given)
            public int Timestamp, CopyTimestamp;
            public bool Turn, OneSide;
            public SolidBooleanDoubledInput Doubled;
            public SolidBooleanTurnedInput Turned;
        }

        readonly List<Reading> readings = new List<Reading>();

        internal bool FindReading(DMesh3 mesh, bool turn, bool oneSide, out DMesh3 copy, out SolidBooleanDoubledInput doubled, out SolidBooleanTurnedInput turned)
        {
            lock (entries) {
                Reading e = readings.Find(x => ReferenceEquals(x.Input, mesh) && x.Timestamp == mesh.Timestamp && x.Turn == turn && x.OneSide == oneSide && (x.Copy == null || x.CopyTimestamp == x.Copy.Timestamp));
                copy = e?.Copy;
                doubled = clone(e?.Doubled);
                turned = clone(e?.Turned);
                return e != null;
            }
        }

        internal void AddReading(DMesh3 mesh, bool turn, bool oneSide, DMesh3 copy, SolidBooleanDoubledInput doubled, SolidBooleanTurnedInput turned)
        {
            lock (entries) {
                readings.RemoveAll(x => ReferenceEquals(x.Input, mesh) && ((x.Turn == turn && x.OneSide == oneSide) || x.Timestamp != mesh.Timestamp));
                readings.Add(new Reading { Input = mesh, Timestamp = mesh.Timestamp, Copy = copy, CopyTimestamp = copy == null ? 0 : copy.Timestamp, Turn = turn, OneSide = oneSide,
                    Doubled = clone(doubled), Turned = clone(turned) });
                if (readings.Count > 2 * Capacity)        // (a run can ask for one with its parts turned and one without)
                    readings.RemoveAt(0);
            }
        }

        // (a report belongs to its run)
        static SolidBooleanDoubledInput clone(SolidBooleanDoubledInput d)
        {
            return d == null ? null : new SolidBooleanDoubledInput { Index = d.Index, Parts = d.Parts, OpenParts = d.OpenParts, NestedParts = d.NestedParts, UnclearSides = d.UnclearSides, Triangles = d.Triangles, Volume = d.Volume, ReadOneSide = d.ReadOneSide };
        }

        static SolidBooleanTurnedInput clone(SolidBooleanTurnedInput u)
        {
            return u == null ? null : new SolidBooleanTurnedInput { Index = u.Index, Parts = u.Parts, UnclearParts = u.UnclearParts, PartsBetween = u.PartsBetween, Triangles = u.Triangles, Volume = u.Volume };
        }

        internal Entry Find(DMesh3 mesh, bool newSurface = true)
        {
            lock (entries)
                return entries.Find(e => ReferenceEquals(e.Input, mesh) && e.NewSurface == newSurface && e.Timestamp == mesh.Timestamp && (e.Repaired == null || e.RepairedTimestamp == e.Repaired.Timestamp));
        }

        internal void Add(Entry entry)
        {
            lock (entries) {
                entries.RemoveAll(e => ReferenceEquals(e.Input, entry.Input));
                entries.Add(entry);
                if (entries.Count > Capacity)
                    entries.RemoveAt(0);
            }
        }
    }
}
