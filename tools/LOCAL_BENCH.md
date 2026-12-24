# Real-data runs on your own machine

`tools/local_bench.py` runs a measurement on Linux or WSL instead of on GitHub runners. It calls the same scripts as the
workflow, so the rows have the same form, and the script's `summary` reads the result file.

## Once

In the WSL terminal (not on a Windows drive: builds there are slow):

```
sudo apt-get update && sudo apt-get install -y git python3 dotnet-sdk-10.0
git clone https://github.com/HarmenGrosseDeters/geometry3Sharp.git ~/geometry3Sharp
```

`dotnet-sdk-10.0` is in the standard sources of Ubuntu 24.04. On 22.04 run this first:
`sudo apt-get install -y software-properties-common && sudo add-apt-repository -y ppa:dotnet/backports`
([Microsoft's table](https://learn.microsoft.com/en-us/dotnet/core/install/linux-ubuntu-decision)). `--check` prints the command for your system.

## A run

Each pull request that wants a run has a block to copy. It has this form:

```
cd ~/geometry3Sharp && git pull -q && python3 tools/local_bench.py <run> --ref <commit> ...
```

- Runs: `repair-fidelity` (`repair-fidelity-thingi.yml`), `hollow` (several library versions, `--arms name=commit,...`), `spatial` (spatial queries
  against brute force, #3369; one model at a time, keep other heavy work off the machine, because its times are used), `lost-surface` (the lost-surface mark, #3248).
- The canary models run first; if one is wrong, the run stops there.
- A later library version: the same command with one more `--arms` entry (same `--ref`, `--count`). Finished rows are kept.
- `--check` only checks the machine and says what is missing and how many models run at a time.
- Ctrl+C stops (closing the terminal too); the same command continues and tries again what gave no answer. Keep the laptop on mains power and switch off standby.
- At the end it prints the path of one result file in `~/g3bench/`. Upload that file. `rm -rf ~/g3bench` frees the rest.

## What it does to the machine

Each model gets 4 threads, like on a runner, and 4 logical CPUs stay free; the processes run at low priority. A model over
12 GB (`--mem-gb`) or over its time limit is stopped, and it runs once more alone at the end, so that the load of the other
models does not decide a verdict. The models are fetched into the work folder and deleted when the run ends.

## What the result file holds

Model ids, numbers, the commit, CPU model, core count, memory and the canary result. No meshes, paths, user or machine
names. A run whose canary says `INVALID RUN` does not count.

Verdicts (right or wrong, clean or not) count like a runner's. Times do not: the CPU mixes fast and slow cores, WSL cannot
pin a process to the fast ones, and a laptop throttles. `--jobs 1` with two arms (run alternately, model by model) gives a
rough comparison of two versions; speed numbers come from GitHub runners.

## Web pairs, also in Windows PowerShell

`tools/local_pairs.py` runs the repair and boolean measurement of [EndToEndBoolean](../benchmarks/EndToEndBoolean/README.md)
on random web pairs without WSL. It needs git, Python 3.12 or newer and the .NET 10 SDK, and runs from a checkout of the commit to
measure. Its docstring holds the command; the same command continues after an interruption.

Pick any folder on a drive with room. In PowerShell, with `E:\bench` as an example:

```
git clone https://github.com/HarmenGrosseDeters/geometry3Sharp.git E:\bench\src
git -C E:\bench\src checkout --detach <commit>
python -I E:\bench\src\tools\local_pairs.py --work E:\bench\run --jobs 3 --push
```

The work folder holds the models, the temporary files and the package caches; the clone holds the build output. The .NET SDK
and the settings of git stay where they are installed. A script of another run that does not set this itself needs `TEMP`,
`TMP`, `NUGET_PACKAGES`, `NUGET_HTTP_CACHE_PATH` and `DOTNET_CLI_HOME` set to folders on that drive first.
