# UV maps: success rate on real meshes

Question and method: issue 3930, the pre-registration of the R8 follow-up. Run by `.github/workflows/real-data-run.yml`
(`kind=bench`, `target=UvRateRealData`, `usgs=0`). Each mesh: the default UV atlas, and boundary first and cone flattening on
its largest part, judged by `Judge.cs` and `Program.cs` (no library geometry code in the judge).
