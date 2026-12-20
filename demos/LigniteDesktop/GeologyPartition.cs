using System;
using System.Collections.Generic;
using g3;

namespace LigniteDesktop
{
    /// <summary>
    /// Demo-layer result of partitioning closed geology/dump solids via the library's
    /// <see cref="ExactMeshPartition"/>. Preserves exact volume intervals and rounding status honestly
    /// without swallowing <see cref="PartitionStatus.RoundingNotClean"/> or <see cref="PartitionStatus.OpenInput"/>.
    /// </summary>
    public sealed class GeologyPartitionResult
    {
        public PartitionStatus Status { get; init; }
        public string Error { get; init; } = "";
        public bool RoundingClean { get; init; }
        public int SharedThreeWitnessCount { get; init; }
        public int AbsorbedCellCount { get; init; }
        public IReadOnlyList<string> MaterialNames { get; init; }
        public IReadOnlyDictionary<int, MaterialVolumeInterval> ExactVolumes { get; init; }
        public IReadOnlyDictionary<int, DMesh3> MaterialMeshes { get; init; }
        public bool Ok => Status == PartitionStatus.Success && RoundingClean;
    }

    /// <summary>
    /// Thin demo adapter over <see cref="ExactMeshPartition"/> for arbitrary closed, intersecting, or
    /// fault-offset geology/dump solids (e.g. overburden, seam, interburden, backfill dump).
    /// Note: for regular-grid <see cref="GeologyModel"/> columns without arbitrary intersecting meshes,
    /// prefer the faster conforming 2.5D layered prism-to-tet mesher (<c>LayeredTetMesher</c>, #3118).
    /// </summary>
    public static class GeologyPartition
    {
        /// <summary>
        /// Partitions arbitrary closed solids using <see cref="ExactMeshPartition"/> (zero changes to library code).
        /// Material IDs are 1-based for solid materials (<c>0</c> = void): under <see cref="PartitionMaterialRule.LowestIndexWins"/>
        /// and <see cref="PartitionMaterialRule.HighestIndexWins"/>, input solid <c>i</c> maps to ID <c>i + 1</c>;
        /// under <see cref="PartitionMaterialRule.ExactOccupancyMask"/>, IDs are <c>1..K</c> in lexicographic occupancy order;
        /// under <see cref="PartitionMaterialRule.Custom"/>, pass <paramref name="materialOf"/> (must map <c>0..0</c> to <c>0</c>).
        /// </summary>
        public static GeologyPartitionResult Compute(
            IReadOnlyList<DMesh3> solids,
            IReadOnlyList<string> materialNames = null,
            PartitionMaterialRule rule = PartitionMaterialRule.LowestIndexWins,
            bool strictRounding = true,
            bool absorbThinCells = true,
            long maxPieces = 0,
            Func<int[], int> materialOf = null)
        {
            if (solids == null || solids.Count == 0)
                throw new ArgumentException("At least one closed solid mesh is required.", nameof(solids));
            if (materialNames != null && materialNames.Count != solids.Count)
                throw new ArgumentException("materialNames count must match solids count.", nameof(materialNames));

            var names = new string[solids.Count];
            for (int i = 0; i < solids.Count; ++i) {
                if (solids[i] == null) throw new ArgumentException($"Solid {i} is null.", nameof(solids));
                names[i] = materialNames != null ? (materialNames[i] ?? $"Material{i}") : $"Material{i}";
            }

            var part = new ExactMeshPartition(solids) {
                Rule = rule,
                MaterialOf = materialOf,
                StrictRounding = strictRounding,
                AbsorbThinCells = absorbThinCells,
                MaxPieces = maxPieces
            };
            part.Compute();

            var extracted = new Dictionary<int, DMesh3>();
            if (part.Status == PartitionStatus.Success) {
                foreach (var kv in part.ExactMaterialVolumes) {
                    if (kv.Key <= 0) continue; // 0 = void across all PartitionMaterialRule modes
                    var m = part.ExtractMaterial(kv.Key);
                    if (m != null && m.TriangleCount > 0)
                        extracted[kv.Key] = m;
                }
            }

            return new GeologyPartitionResult {
                Status = part.Status,
                Error = part.Error ?? "",
                RoundingClean = part.RoundingClean,
                SharedThreeWitnessCount = part.SharedThreeWitnesses?.Count ?? 0,
                AbsorbedCellCount = part.AbsorbedCells?.Count ?? 0,
                MaterialNames = names,
                ExactVolumes = new Dictionary<int, MaterialVolumeInterval>(part.ExactMaterialVolumes),
                MaterialMeshes = extracted
            };
        }

        /// <summary> Builds closed solids from a <see cref="GeologyModel"/> (via <see cref="GeologyModel.BuildLayerSolid"/>) and partitions them. </summary>
        public static GeologyPartitionResult ComputeFromModel(
            GeologyModel model,
            IReadOnlyList<int> layerIndices = null,
            PartitionMaterialRule rule = PartitionMaterialRule.LowestIndexWins,
            bool strictRounding = true,
            bool absorbThinCells = true,
            long maxPieces = 0,
            Func<int[], int> materialOf = null)
        {
            if (model == null) throw new ArgumentNullException(nameof(model));
            if (model.Layers == null || model.Layers.Count == 0)
                throw new ArgumentException("Geology model has no layers.", nameof(model));

            var solids = new List<DMesh3>();
            var names = new List<string>();
            if (layerIndices == null) {
                for (int k = 0; k < model.Layers.Count; ++k) {
                    var layer = model.Layers[k] ?? throw new ArgumentException($"Layer {k} is null.", nameof(model));
                    if (layer.Top == null) throw new ArgumentException($"Layer {k} has null Top grid.", nameof(model));
                    solids.Add(model.BuildLayerSolid(k));
                    names.Add(layer.Name ?? $"Layer{k}");
                }
            } else {
                foreach (int k in layerIndices) {
                    if (k < 0 || k >= model.Layers.Count) throw new ArgumentOutOfRangeException(nameof(layerIndices));
                    var layer = model.Layers[k] ?? throw new ArgumentException($"Layer {k} is null.", nameof(model));
                    if (layer.Top == null) throw new ArgumentException($"Layer {k} has null Top grid.", nameof(model));
                    solids.Add(model.BuildLayerSolid(k));
                    names.Add(layer.Name ?? $"Layer{k}");
                }
            }
            return Compute(solids, names, rule, strictRounding, absorbThinCells, maxPieces, materialOf);
        }
    }
}
