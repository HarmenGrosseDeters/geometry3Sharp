# Tet meshes within a tolerance of the input (`MeshTetrahedralization.SurfaceTolerance`)

Issue #2964. Owner decision 2026-12-23: build it in as an option, off by default, tried first, with the alpha wrap as the fallback.

## 1. Steps

All in the frame where the bounding box diagonal is in [1, 2) (scaled by a power of two and back), so a scaled input gives the same bits. `d` is `SurfaceTolerance` times the diagonal.

1. **Refuse at once** what cannot work: no triangles, a coordinate that is not finite, more than `SurfaceToleranceMaxTriangles` triangles, an open surface.
2. **Enclosed cavities** are dropped with `FillEnclosedCavities`; otherwise they stay empty.
3. **Join parts that cross** or touch with `ExactMeshBoolean.Resolve`. The result is the reference surface for all distances below. Refuse if it is open, as with a loose sheet.
   - The joining keeps what has a positive winding number and drops what has a negative one: a part that is stored inside out. The same joining of the reversed surface gives exactly the dropped rest. Refuse unless every triangle of it is certified to lie within `d` of the reference surface.
   - Of 27 real models 12 cross themselves. 7 of them have no such rest, 4 one within `d` (at most 0.0002 of the diagonal, from rounding and small folds), 1 one of about `d`.
4. **Simplify** with `Reducer` within 0.8 `d`, both ways, without new crossings. Its normal check is off (`EdgeFlipTolerance = -1`): at needle triangles it kept edges far shorter than the tolerance.
5. **Even out** the triangles with `RemeshQualityPass` within `d`. More than 5,000 vertices left: refuse.
6. **Exact tets** of that surface with `KeepInputSurface` ([TET_KEEP_SURFACE.md](TET_KEEP_SURFACE.md)). A tet that rounding makes flat goes to the improvement, and the exact final check decides.
7. **Improve**; points on the boundary may move by at most `d` from their first place, and every moved boundary triangle is certified to lie within `d` of the reference surface (`TriangleDeviationBounds.IsWithin`).
8. **Judge** against the input as for the wrap: valid, at most 1 % of the tets below 5°, `MaxVolumeError`, `RequireSameTopology`, `MaxRelativeDistance`. Always, also with these off: no vertex on the outside of the input may be more than 2 `d` from the tets. The steps before compare with the surface of step 3; this one compares with the input as given, a second net under the check of step 3.
   - **Volumes by exact booleans.** The wrap covers a closed input, so its volume error is the difference of the volumes. The boundary here lies on both sides of the input, and lost and added volume cancel in that difference. So the error is `(|tets \ input| + |input \ tets|) / |input|`, both from the volume of the exact intersection (`TetMeshFidelity.MeasureVolumesExactly`). A boolean that does not finish gives `NaN`, which starts the wrap.
   - Found on real models: 650186 has 6.9 % extra and 2.3 % missing volume, and the difference said 4.6 %; 79202 is 7.0 % off. About 1 s per model.

Any refusal starts the wrap as if the option were off. Cancelling does not.

**Finishing run (`FinishSurfaceTolerance`, off by default).** After all checks have passed, one more run of the improver on the result, in the same scaled frame, without the stop at 1 % below 5 degrees and with a stall stop of 3 passes. The first run leaves flat tets for two reasons: it adds no points once that 1 % is reached and ends three passes later, and surface points count their movement from their first position. A new run starts both again; the envelope check still bounds the surface. The mesh is used only if it passes the checks again and the 1 % target of step 7, its smallest angle is not smaller and no more tets are below 5 degrees.

## 2. Work limits

Counts, not time, so that the result does not depend on the machine: triangles (step 1), vertices (step 5), 12,000 edge splits (or fewer with `KeepSurfaceMaxEdgeSplits`) and 4e9 steps of the exact mesher (its input check included; a step takes 10 to 90 ns, so at most some minutes), without a second try (step 6), at most `max(100000, 15 x tets)` visits of the improvement, and never more than 300,000 (step 7; `FinishSurfaceTolerance` runs the improvement once more with the same limits). The real models measured reached 5° with 2 to 14 visits per tet of the start, below 200,000 in all.

Two changes made the improvement about 5 times faster on the models measured (own machine):

- **Refused moves are remembered.** A boundary point whose neighbourhood did not change since its last refused move is not tried again. The tets are the same bit for bit; 26 s became 10 s on model 723901 and 144 s became 55 s on 1129081.
- **Polishing ends** once the 5° target is reached and three passes in a row improve nothing. The target is never lost by it; 55 s became 25 s on 1129081 (its 1st percentile 5.4° instead of 5.7°).

## 3. Measurements

- **100 random models** (Thingi10K, registered before, run 51226754760, #2964 comment 7978417583) with the trial code: 69 meshes, the wrap alone 77, either of them 89. 94 of the 100 are solvable by any of the three meshers compared. The registered bar was 75 % of those; the route reached 73.4 % and **missed it**, which is why it is an option with a fallback and not a replacement.
- **Tets:** median 7.8 times fewer than the wrap. **Time:** median 36 s against 4 s.
- **Why it refused:** open inputs, work limit, facet recovery, parts that touch, volume of thin parts, angles.
- **100 unused random models with the library** (run 51366309297, #2964, volumes judged by exact booleans): 88 solved, the defaults 86, none lost. The registered bar of 5 more was **missed**. 65 came from this route, all right, with 7.9 times fewer tets at the median (6 of 62 have more).
- **Quality there:** median distance 0.10 % of the diagonal against 0.78 %, volume error 1.1 % against 3.0 %, 1st percentile of the angles about 8.5° against 11.6°. Time 13 s against 4 s at the median, at most 180 s.
- **An earlier 100** (run 51340832638) had shown the fault in the volume check (step 8): 3 of 61 route meshes were above 5 %. With the check as it is now it gives 85 against 79.

## 4. Limits

- The certificate of step 7 goes from the tets to the input. The other way it is measured at the vertices of the input and limited to 2 `d`. Shapes built for it reached 1.8 `d` (a fin about as thick as the tolerance); 0.105 % was the largest on the real models checked here at a tolerance of 0.1 %.
- A thin or bent wall can lose volume on one side and gain it on the other: both may move by `d`. The volume check adds the two, and above the limit the wrap starts.
- No parallel path in the exact part.

## 5. Prior art

fTetWild (Hu et al., 2020) moves the surface within an envelope and always gives a mesh; here the start is an exact mesh of a simplified surface. Paper only.
