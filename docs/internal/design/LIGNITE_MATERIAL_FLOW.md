# Lignite demo: causal material flow

Scope: `demos/LigniteDesktop` auto mine (excavators, belts, spreaders, coal bunker). **NON-CERTIFIED demo model; every parameter below is assumed, not published.** Package P2 of the 2026-12-14 realism review.

## Rules

1. **Downstream state throttles upstream.** Each belt has a buffer in front of it (`ConveyorSegment.BufferBankM3`, assumed 250 bank m3, about 2 minutes of belt capacity) and a bounded load (capacity / speed x length, plus a margin and one time step of flow so the throughput does not depend on the step). A packet that reaches the end of a belt waits there until the next stage can take it (queue below its buffer; spreader below `SpreaderAgent.BufferBankM3`, assumed 400; bunker has room). The excavator stops digging while the queue of its Strossenband holds the buffer (`ConveyorNetwork.CanAcceptCut`). The overshoot is at most one strip of the wheel.
2. **Spoil is never lost.** What `DumpTerrace` cannot place stays in the spreader (`PendingBankM3`), is dumped again after the discharge point has moved, and counts as stalled time while nothing fits. A bench that is full along its whole length (two end-to-end runs without placement) triggers the track shift. `DumpDeviationLooseM3` is height quantisation only.
3. **Machines are not at nameplate round the clock.** Excavators run at `ExcavatorPerformanceFactor` (assumed 0.85) of the published peak while up and not blocked, and follow a deterministic up/down process (`MachineAvailability`: MTBF 34 h / MTTR 6 h = 0.85 for excavators, 60 h / 8 h = 0.88 for spreaders; seeded per machine, independent of the time step). `FlowModelOptions.Nameplate` switches all of this off for A/B runs.
4. **Coal quality is sampled where the wheel cuts**: at the volume centroid of the ring sector (radius 2/3 (rOut^3 - rIn^3) / (rOut^2 - rIn^2), half way up the cut window), not at the stand (`AutoExcavatorUnit.WheelPoint`).

## Mass balance

mined = coal delivered + overburden dumped + bounded buffers (belt queues, belt load, spreader buffers) + removed without belt + dropped at rebuild. `MassBalanceReport` shows `QueuedBankM3`, `BufferCapacityBankM3` and `MaxQueueOverBufferBankM3`.

## Known limits

- Buffer sizes, availability and the 0.85 performance factor are assumptions; the time-model package calibrates them on public annual totals.
- Routing by material class sends most overburden to one spreader, which then limits the whole chain (head-of-line blocking on the shared Sammelband). That is a consequence of the given topology, not tuned.
- With a dump bench whose envelope is full and a track shift that is not allowed (not level), the mine stops; the report shows it as blocked time, not as lost volume.
