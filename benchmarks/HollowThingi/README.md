# Hollow spaces on real files (#3248)

Does `MeshRobustRepair` keep the empty space that a file stores inside inner shells? The judge (`Program.cs`) is independent of
the library's own report: it samples points inside each inner shell and reads the file and the result by the nonzero winding number.
An inner shell is `hollow` (faces against the shell around it, the file is empty inside), `same` (faces the same way) or
`unclear-mixed`. `HollowThingi plant` must pass before a run counts.

One run compares several library versions (arms) on the same models. Workflow: `repair-fidelity-thingi.yml` on the branch of
this benchmark. Locally (at most 10 models, deleted afterwards):

```
sh benchmarks/HollowThingi/run_arms.sh <dir> master=master
python3 -I benchmarks/RepairFidelityThingi/thingi_fidelity.py plan <dir>/cases.jsonl --ids 196125,96453
python3 -I benchmarks/RepairFidelityThingi/thingi_fidelity.py fetch <dir>/data <dir>/cases.jsonl
python3 -I benchmarks/HollowThingi/hollow_thingi.py run <dir>/cases.jsonl <dir>/data <dir>/rows.jsonl $(cat <dir>/args)
python3 -I benchmarks/HollowThingi/hollow_thingi.py summary <dir>/rows.jsonl
```
