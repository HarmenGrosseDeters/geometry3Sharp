# RepairDamageStudy

How often does `MeshRobustRepair` give the right solid back after known damage? Issue #4098, comment 8118740663.

40 random clean Thingi10K solids get 46 kinds of damage each: holes, turned, moved and doubled triangles, an overlapping body, T-junctions and mixtures, on 0.1 to 50 % of the
surface. The undamaged model is the right answer. A repair may take 30 s.

The generator, the judge and the table of the study are on the branch `bughunt-g5-damage` (`tools/DamageHarness`, commit `8a5e6c1f84267b20bee5e1b9d67939b6a7b3353e`). The judge uses
none of our code. This folder only plans the shards and sums up the rows.

On GitHub: `.github/workflows/repair-damage-study.yml` (manual). `arms` takes one to three versions of the library as `name:commit`. All of them repair the same files on the same
machine, one after the other. The summary compares each with the first and lists every right result that got lost.

The table of a run holds a model id, the damage, the time, the verdict and shares. No model is uploaded.

- Times near 30 s: a case can be right in one run and over the limit in the next. Look at the time of both versions before calling it a loss.
- Turned triangles are spread out for every second model of the list and in one patch for the others. The list here follows the study's table, whose order can differ from the study's
  own list. So a run compares its versions with each other, not single cases with that table.
