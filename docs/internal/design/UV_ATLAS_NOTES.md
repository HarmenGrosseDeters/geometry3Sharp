# UV atlas: notes for maintainers

The paper is [UV_ATLAS_ALGORITHM.md](../../algorithms/UV_ATLAS_ALGORITHM.md). Last checked against commit `f30fc4b172`.

## Traps

- **Scale.** The flatteners and the packer have thresholds for edges of unit size, so everything is computed on a scaled copy. New thresholds belong there.
- **Large components** are segmented by local growing, which is faster but can need more charts. If that does not give `Success`, everything runs again with whole-mesh growing; only successful atlases can differ.
- **Float UVs.** The exact checks are on the doubles; tiny or sliver triangles can fold when rounded to float.
- **Mirrored charts.** xatlas returns charts of either handedness; to judge them, swap two corners per mirrored chart, do not mirror the UVs (charts sit inside each other's boxes).
- **Cone early stop.** Abandoning after 12 cones when the stretch is above 6 times the limit cut no accepted attempt on 250 real meshes; it saves about 40 % of the wasted cone time.
