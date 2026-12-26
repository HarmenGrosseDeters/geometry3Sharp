# UV maps: success rate on real meshes

Question and method: issue 3930, the pre-registration of the R8 follow-up. Run by `.github/workflows/real-data-run.yml`
(`kind=bench`, `target=UvRateRealData`, `usgs=0`). Each mesh: the default UV atlas, and boundary first and cone flattening on
its largest part, judged by `Judge.cs` and `Program.cs` (no library geometry code in the judge).

With the argument `compare`: the default atlas without and with the distance split of #4205, with a hash of the UVs, coverage and seam length.
