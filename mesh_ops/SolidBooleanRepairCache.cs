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
            // the repaired copy, or why the repair was refused. Booleans do not change their inputs; RepairedTimestamp guards the copy all the same
            public DMesh3 Repaired;
            public int RepairedTimestamp;
            public MeshRobustRepair.ResultPaths Path;
            public double VolumeIoU;
            public int UnclearShellsFilled;
            public bool HollowSpacesPutBack;
            public int OpenPartsLost;
            public double OpenPartsLostAreaShare;
            public string Refused;

            public Entry(DMesh3 input)
            {
                Input = input;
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
            lock (entries)
                entries.Clear();
        }

        internal Entry Find(DMesh3 mesh)
        {
            lock (entries)
                return entries.Find(e => ReferenceEquals(e.Input, mesh) && e.Timestamp == mesh.Timestamp && (e.Repaired == null || e.RepairedTimestamp == e.Repaired.Timestamp));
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
