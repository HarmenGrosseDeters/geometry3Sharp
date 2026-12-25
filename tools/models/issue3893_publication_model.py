#!/usr/bin/env python3
"""
Step 2 exhaustive state-space model of the ExactMeshArrangement exact-point publication protocol
for Issue #3893 (2 writers + 2 readers).

Models:
  1. FixedPointStore + exactRef (math/FixedPoint3.cs:945-979,
     mesh_ops/ExactMeshArrangement.Points.cs:224-236, 317-333):
     - 2 writers (W0, W1) and 2 readers (R0, R1)
     - 4 topologies:
         * same_chunk_same_id:    Size=2, init_len=2, W=(id0, id0), R=(id0, id0)
         * same_chunk_distinct:   Size=2, init_len=2, W=(id0, id1), R=(id0, id1)
         * resize_same_id:        Size=1, init_len=1, W=(id0, id0), R=(id0, id0)
         * resize_distinct:       Size=1, init_len=1, W=(id0, id1), R=(id0, id1)
     - 2 memory models:
         * TSO:         x64 Total Store Order + multi-copy atomicity + CoreCLR GC write-barrier
                        ordering (array zeroing/metadata before reference publication)
         * ECMA335_RA:  Strict ECMA-335 Release-Acquire tracked via 2-writer vector clocks
                        (plain array-element reads/writes carry NO release/acquire edges)
     - 5 protocol variants:
         * as_written:           Exact C# code on master (volatile chunks, plain ch[ci],
                                 Interlocked.Increment(count), Volatile.Write/Read(exactRef))
         * hardened_canary:      Canary with Volatile.Write/Read on ch[ci] (cached local)
         * plant_wrong_order:    Known-gain #1: Volatile.Write(exactRef) BEFORE ch[ci][off] = v
         * plant_plain_exactref: Known-gain #2: plain store/load on exactRef (no Volatile)
         * plant_broken_counter: Known-gain #3: non-atomic count++ instead of Interlocked.Increment

  2. exactPoints (ExactBox fallback, r == -1, GAP #3):
     - 2 writers racing on same id=0 + 2 readers
     - as_written (plain exactPoints[id] = box, Volatile exactRef) vs hardened_canary
       (Volatile.Write/Read on exactPoints[id]) under TSO and ECMA335_RA.

Usage:
    python3 tools/models/issue3893_publication_model.py
"""

from collections import deque
from dataclasses import dataclass
import sys
import time
from typing import Dict, List, Optional, Tuple


VC = Tuple[int, int]
ZERO_VC: VC = (0, 0)


def vc_leq(a: VC, b: VC) -> bool:
    return a[0] <= b[0] and a[1] <= b[1]


def vc_join(a: VC, b: VC) -> VC:
    return (a[0] if a[0] >= b[0] else b[0], a[1] if a[1] >= b[1] else b[1])


def vc_tick(vc: VC, tid: int) -> VC:
    if tid == 0:
        return (vc[0] + 1, vc[1])
    return (vc[0], vc[1] + 1)


@dataclass
class RunResult:
    states_explored: int
    transitions: int
    elapsed_s: float
    violations: Dict[str, List[str]]
    data_races: Dict[str, List[str]]


# Writer PCs:
#   0: W_INC_OR_READ_CNT  (atomic Interlocked.Increment; or load count in plant_broken_counter)
#   1: W_STORE_CNT        (only used in plant_broken_counter: count = tmp + 1)
#   2: W_READ_CHUNKS      (ch = chunks [volatile])
#   3: W_CHECK_CHUNK      (if ci >= len(ch) or ch[ci] is None -> lock else write)
#   4: W_LOCK             (acquire growLock, reload ch = chunks)
#   5: W_GROW             (if ci >= len(ch): Array.Copy + chunks = ch = grown [volatile])
#   6: W_ALLOC_CHUNK      (if ch[ci] is None: ch[ci] = new chunk [plain or volatile])
#   7: W_UNLOCK           (release growLock)
#   8: W_WRITE_W0         (slot.w0 = val)
#   9: W_WRITE_W1         (slot.w1 = val)
#  10: W_PUB              (exactRef[id] = i + 1)
#  11: W_DONE
#
# In plant_wrong_order, the writer order after chunk is ready is:
#   W_PUB (10) -> W_WRITE_W0 (8) -> W_WRITE_W1 (9) -> W_DONE (11).
#
# Reader PCs:
#   0: R_READ_REF         (r = exactRef[id]; if 0 -> R_DONE)
#   1: R_READ_CHUNKS      (ch = chunks [volatile]; bounds check ci < len(ch))
#   2: R_READ_CHUNK_REF   (c = ch[ci] [plain or volatile]; null/uninit check)
#   3: R_READ_W0          (w0 = c[off].w0)
#   4: R_READ_W1          (w1 = c[off].w1; check value == expected)
#   5: R_DONE


def explore_fixed_point_store(
    chunk_size: int,
    init_chunks_len: int,
    writer_ids: Tuple[int, int],
    reader_ids: Tuple[int, int],
    memory_model: str,
    variant: str,
    stop_on_first_violation: bool = False,
) -> RunResult:
    assert memory_model in ("TSO", "ECMA335_RA")
    assert variant in (
        "as_written",
        "hardened_canary",
        "plant_wrong_order",
        "plant_plain_exactref",
        "plant_broken_counter",
    )

    vol_chunk_elem = (variant == "hardened_canary")
    vol_exactref = (variant != "plant_plain_exactref")
    wrong_order = (variant == "plant_wrong_order")
    broken_counter = (variant == "plant_broken_counter")

    t0 = time.monotonic()

    # Initial state representation (all immutable tuples for hashing):
    # w_state[t]: (pc, vc, slot_i, ch_table_idx, local_chunk_id)
    # r_state[t]: (pc, vc, r_val, ch_table_idx, chunk_id, w0_seen)
    # tables: tuple of outer chunk arrays; table[k] is tuple of entries: None or (chunk_id, alloc_vc, alloc_is_vol)
    # chunks_cur: (table_idx, pub_vc)
    # chunk_data: tuple of chunks; each chunk is tuple of `chunk_size` slots;
    #             each slot is ((w0_val, w0_vc), (w1_val, w1_vc))
    # exact_ref: tuple of 2 entries (for id=0, id=1): (r_val, pub_vc, pub_is_vol)
    # count: int
    # count_vc: VC
    # lock_owner: -1, 0, or 1
    # lock_vc: VC

    init_table = tuple(None for _ in range(init_chunks_len))
    init_state = (
        # w_state
        ((0, ZERO_VC, -1, -1, -1), (0, ZERO_VC, -1, -1, -1)),
        # r_state
        ((0, ZERO_VC, 0, -1, -1, -1), (0, ZERO_VC, 0, -1, -1, -1)),
        # tables
        (init_table,),
        # chunks_cur
        (0, ZERO_VC),
        # chunk_data
        (),
        # exact_ref (2 point ids: 0 and 1)
        ((0, ZERO_VC, True), (0, ZERO_VC, True)),
        # count, count_vc, lock_owner, lock_vc
        0,
        ZERO_VC,
        -1,
        ZERO_VC,
    )

    visited = {init_state}
    # parent pointers only kept up to first witness per violation/race class to bound memory
    parent: Dict[tuple, Tuple[Optional[tuple], str]] = {init_state: (None, "INIT")}
    q = deque([init_state])

    violations: Dict[str, List[str]] = {}
    data_races: Dict[str, List[str]] = {}
    transitions = 0

    def reconstruct(st: tuple, final_step: str) -> List[str]:
        trace = [final_step]
        cur = st
        while cur is not None:
            prev, label = parent[cur]
            if prev is not None:
                trace.append(label)
            cur = prev
        trace.reverse()
        return trace

    def record_violation(kind: str, st: tuple, step_desc: str) -> None:
        if kind not in violations:
            violations[kind] = reconstruct(st, step_desc)

    def record_race(kind: str, st: tuple, step_desc: str) -> None:
        if kind not in data_races:
            data_races[kind] = reconstruct(st, step_desc)

    def enqueue(nxt: tuple, cur: tuple, label: str) -> None:
        nonlocal transitions
        transitions += 1
        if nxt not in visited:
            visited.add(nxt)
            parent[nxt] = (cur, label)
            q.append(nxt)

    def empty_chunk() -> tuple:
        return tuple(((0, ZERO_VC), (0, ZERO_VC)) for _ in range(chunk_size))

    while q:
        if stop_on_first_violation and violations:
            break
        st = q.popleft()
        (
            w_states,
            r_states,
            tables,
            chunks_cur,
            chunk_data,
            exact_ref,
            count,
            count_vc,
            lock_owner,
            lock_vc,
        ) = st

        # ---- Step Writers (tid = 0, 1) ----
        for tid in (0, 1):
            pc, wvc, slot_i, ch_idx, loc_cid = w_states[tid]
            wid = writer_ids[tid]
            val = wid + 1  # payload value for point wid: 1 for id=0, 2 for id=1

            if pc == 11:
                continue

            if pc == 0:
                if not broken_counter:
                    # Atomic Interlocked.Increment(ref count) - 1
                    new_vc = vc_join(vc_tick(wvc, tid), count_vc)
                    my_i = count
                    new_ws = list(w_states)
                    new_ws[tid] = (2, new_vc, my_i, -1, -1)
                    nxt = (
                        tuple(new_ws), r_states, tables, chunks_cur, chunk_data,
                        exact_ref, count + 1, new_vc, lock_owner, lock_vc,
                    )
                    enqueue(nxt, st, f"W{tid}(id={wid}): Interlocked.Inc -> slot={my_i}")
                else:
                    # Plant #3: non-atomic read of count
                    my_i = count
                    new_ws = list(w_states)
                    new_ws[tid] = (1, wvc, my_i, -1, -1)
                    nxt = (
                        tuple(new_ws), r_states, tables, chunks_cur, chunk_data,
                        exact_ref, count, count_vc, lock_owner, lock_vc,
                    )
                    enqueue(nxt, st, f"W{tid}(id={wid}): read count={my_i} (non-atomic)")

            elif pc == 1:
                # Plant #3: non-atomic store count = slot_i + 1
                new_ws = list(w_states)
                new_ws[tid] = (2, wvc, slot_i, -1, -1)
                nxt = (
                    tuple(new_ws), r_states, tables, chunks_cur, chunk_data,
                    exact_ref, slot_i + 1, count_vc, lock_owner, lock_vc,
                )
                enqueue(nxt, st, f"W{tid}(id={wid}): write count={slot_i + 1} (non-atomic)")

            elif pc == 2:
                # ch = chunks (volatile read -> acquire chunks_cur.pub_vc)
                cur_tidx, cur_pvc = chunks_cur
                new_vc = vc_join(wvc, cur_pvc) if memory_model == "ECMA335_RA" else wvc
                new_ws = list(w_states)
                new_ws[tid] = (3, new_vc, slot_i, cur_tidx, -1)
                nxt = (
                    tuple(new_ws), r_states, tables, chunks_cur, chunk_data,
                    exact_ref, count, count_vc, lock_owner, lock_vc,
                )
                enqueue(nxt, st, f"W{tid}: ch = chunks (table#{cur_tidx}, len={len(tables[cur_tidx])})")

            elif pc == 3:
                # if ci >= ch.Length || ch[ci] == null -> enter growLock, else skip lock
                ci = slot_i // chunk_size
                tbl = tables[ch_idx]
                if ci >= len(tbl):
                    new_ws = list(w_states)
                    new_ws[tid] = (4, wvc, slot_i, ch_idx, -1)
                    nxt = (
                        tuple(new_ws), r_states, tables, chunks_cur, chunk_data,
                        exact_ref, count, count_vc, lock_owner, lock_vc,
                    )
                    enqueue(nxt, st, f"W{tid}: ci={ci} >= len={len(tbl)} -> need growLock")
                else:
                    entry = tbl[ci]
                    if entry is None:
                        new_ws = list(w_states)
                        new_ws[tid] = (4, wvc, slot_i, ch_idx, -1)
                        nxt = (
                            tuple(new_ws), r_states, tables, chunks_cur, chunk_data,
                            exact_ref, count, count_vc, lock_owner, lock_vc,
                        )
                        enqueue(nxt, st, f"W{tid}: ch[{ci}] == null -> need growLock")
                    else:
                        cid, alloc_vc, alloc_is_vol = entry
                        next_pc = 10 if wrong_order else 8
                        if memory_model == "TSO":
                            # On x64 TSO + GC write barrier: non-null ch[ci] is fully initialized
                            new_ws = list(w_states)
                            new_ws[tid] = (next_pc, wvc, slot_i, ch_idx, cid)
                            nxt = (
                                tuple(new_ws), r_states, tables, chunks_cur, chunk_data,
                                exact_ref, count, count_vc, lock_owner, lock_vc,
                            )
                            enqueue(nxt, st, f"W{tid}: fast-path ch[{ci}]=chunk#{cid} (skip lock)")
                        else:
                            # ECMA335_RA
                            if vol_chunk_elem and alloc_is_vol:
                                new_vc = vc_join(wvc, alloc_vc)
                                new_ws = list(w_states)
                                new_ws[tid] = (next_pc, new_vc, slot_i, ch_idx, cid)
                                nxt = (
                                    tuple(new_ws), r_states, tables, chunks_cur, chunk_data,
                                    exact_ref, count, count_vc, lock_owner, lock_vc,
                                )
                                enqueue(nxt, st, f"W{tid}: Volatile.Read ch[{ci}]=chunk#{cid} (skip lock)")
                            else:
                                # Plain read of ch[ci]
                                if vc_leq(alloc_vc, wvc):
                                    new_ws = list(w_states)
                                    new_ws[tid] = (next_pc, wvc, slot_i, ch_idx, cid)
                                    nxt = (
                                        tuple(new_ws), r_states, tables, chunks_cur, chunk_data,
                                        exact_ref, count, count_vc, lock_owner, lock_vc,
                                    )
                                    enqueue(nxt, st, f"W{tid}: plain ch[{ci}]=chunk#{cid} (hb ok, skip lock)")
                                else:
                                    # Formal ECMA-335 data race on ch[ci]!
                                    record_race(
                                        "ECMA335_RACE_WRITER_CHUNK_REF",
                                        st,
                                        f"W{tid}: plain read ch[{ci}]=chunk#{cid} without hb (alloc_vc={alloc_vc}, wvc={wvc})",
                                    )
                                    record_violation(
                                        "UNINIT_CHUNK_ON_WRITER",
                                        st,
                                        f"W{tid}: plain read ch[{ci}] saw uninitialized chunk#{cid} without ECMA-335 hb",
                                    )
                                    # Branch 1: sees stale null -> enters lock
                                    new_ws1 = list(w_states)
                                    new_ws1[tid] = (4, wvc, slot_i, ch_idx, -1)
                                    enqueue(
                                        (tuple(new_ws1), r_states, tables, chunks_cur, chunk_data,
                                         exact_ref, count, count_vc, lock_owner, lock_vc),
                                        st,
                                        f"W{tid}: plain ch[{ci}] saw stale null (race) -> lock",
                                    )
                                    # Branch 2: sees cid WITHOUT acquiring alloc_vc -> skips lock!
                                    new_ws2 = list(w_states)
                                    new_ws2[tid] = (next_pc, wvc, slot_i, ch_idx, cid)
                                    enqueue(
                                        (tuple(new_ws2), r_states, tables, chunks_cur, chunk_data,
                                         exact_ref, count, count_vc, lock_owner, lock_vc),
                                        st,
                                        f"W{tid}: plain ch[{ci}]=chunk#{cid} (no hb acquire, skip lock)",
                                    )

            elif pc == 4:
                # Acquire growLock + reload ch = chunks (volatile)
                if lock_owner == -1:
                    cur_tidx, cur_pvc = chunks_cur
                    new_vc = vc_join(vc_join(wvc, lock_vc), cur_pvc) if memory_model == "ECMA335_RA" else wvc
                    new_ws = list(w_states)
                    new_ws[tid] = (5, new_vc, slot_i, cur_tidx, -1)
                    nxt = (
                        tuple(new_ws), r_states, tables, chunks_cur, chunk_data,
                        exact_ref, count, count_vc, tid, lock_vc,
                    )
                    enqueue(nxt, st, f"W{tid}: lock(growLock), reload ch=table#{cur_tidx}")

            elif pc == 5:
                # If ci >= ch.Length: allocate grown, Array.Copy, chunks = ch = grown (volatile)
                ci = slot_i // chunk_size
                tbl = tables[ch_idx]
                if ci >= len(tbl):
                    n = len(tbl)
                    while n <= ci:
                        n *= 2
                    grown = tbl + tuple(None for _ in range(n - len(tbl)))
                    new_tidx = len(tables)
                    new_tables = tables + (grown,)
                    new_vc = vc_tick(wvc, tid) if memory_model == "ECMA335_RA" else wvc
                    new_ws = list(w_states)
                    new_ws[tid] = (6, new_vc, slot_i, new_tidx, -1)
                    nxt = (
                        tuple(new_ws), r_states, new_tables, (new_tidx, new_vc), chunk_data,
                        exact_ref, count, count_vc, lock_owner, lock_vc,
                    )
                    enqueue(nxt, st, f"W{tid}: grow chunks -> table#{new_tidx} (len={n}, volatile write)")
                else:
                    new_ws = list(w_states)
                    new_ws[tid] = (6, wvc, slot_i, ch_idx, -1)
                    nxt = (
                        tuple(new_ws), r_states, tables, chunks_cur, chunk_data,
                        exact_ref, count, count_vc, lock_owner, lock_vc,
                    )
                    enqueue(nxt, st, f"W{tid}: no resize needed (ci={ci} < len={len(tbl)})")

            elif pc == 6:
                # If ch[ci] == null: ch[ci] = new FixedPoint3[Size] (plain in as_written; volatile in canary)
                ci = slot_i // chunk_size
                tbl = tables[ch_idx]
                if tbl[ci] is None:
                    new_cid = len(chunk_data)
                    new_chunk_data = chunk_data + (empty_chunk(),)
                    new_vc = vc_tick(wvc, tid) if memory_model == "ECMA335_RA" else wvc
                    new_tbl = list(tbl)
                    new_tbl[ci] = (new_cid, new_vc, vol_chunk_elem)
                    new_tables = list(tables)
                    new_tables[ch_idx] = tuple(new_tbl)
                    new_ws = list(w_states)
                    new_ws[tid] = (7, new_vc, slot_i, ch_idx, new_cid)
                    nxt = (
                        tuple(new_ws), r_states, tuple(new_tables), chunks_cur, new_chunk_data,
                        exact_ref, count, count_vc, lock_owner, lock_vc,
                    )
                    tag = "Volatile.Write" if vol_chunk_elem else "plain write"
                    enqueue(nxt, st, f"W{tid}: ch[{ci}] = new chunk#{new_cid} ({tag})")
                else:
                    cid = tbl[ci][0]
                    new_ws = list(w_states)
                    new_ws[tid] = (7, wvc, slot_i, ch_idx, cid)
                    nxt = (
                        tuple(new_ws), r_states, tables, chunks_cur, chunk_data,
                        exact_ref, count, count_vc, lock_owner, lock_vc,
                    )
                    enqueue(nxt, st, f"W{tid}: ch[{ci}] already allocated (chunk#{cid})")

            elif pc == 7:
                # Release growLock
                new_vc = vc_tick(wvc, tid) if memory_model == "ECMA335_RA" else wvc
                new_lock_vc = vc_join(lock_vc, new_vc) if memory_model == "ECMA335_RA" else lock_vc
                next_pc = 10 if wrong_order else 8
                new_ws = list(w_states)
                new_ws[tid] = (next_pc, new_vc, slot_i, ch_idx, loc_cid)
                nxt = (
                    tuple(new_ws), r_states, tables, chunks_cur, chunk_data,
                    exact_ref, count, count_vc, -1, new_lock_vc,
                )
                enqueue(nxt, st, f"W{tid}: unlock(growLock)")

            elif pc == 8:
                # Write word 0 of FixedPoint3 into ch[ci][off]
                # Note: in as_written, line 974 re-reads ch[ci] (which is guaranteed equal to loc_cid once non-null)
                off = slot_i % chunk_size
                new_vc = vc_tick(wvc, tid) if memory_model == "ECMA335_RA" else wvc
                ch_slots = list(chunk_data[loc_cid])
                (prev_w0, prev_w0_vc), w1_pair = ch_slots[off]
                if prev_w0 != 0 and memory_model == "ECMA335_RA" and not vc_leq(prev_w0_vc, wvc):
                    record_race("WRITE_WRITE_SLOT_RACE", st, f"W{tid}: concurrent overwrite of chunk#{loc_cid}[{off}].w0")
                ch_slots[off] = ((val, new_vc), w1_pair)
                new_chunk_data = list(chunk_data)
                new_chunk_data[loc_cid] = tuple(ch_slots)
                new_ws = list(w_states)
                new_ws[tid] = (9, new_vc, slot_i, ch_idx, loc_cid)
                nxt = (
                    tuple(new_ws), r_states, tables, chunks_cur, tuple(new_chunk_data),
                    exact_ref, count, count_vc, lock_owner, lock_vc,
                )
                enqueue(nxt, st, f"W{tid}(id={wid}): chunk#{loc_cid}[{off}].w0 = {val}")

            elif pc == 9:
                # Write word 1 of FixedPoint3 into ch[ci][off]
                off = slot_i % chunk_size
                new_vc = vc_tick(wvc, tid) if memory_model == "ECMA335_RA" else wvc
                ch_slots = list(chunk_data[loc_cid])
                w0_pair, (prev_w1, prev_w1_vc) = ch_slots[off]
                if prev_w1 != 0 and memory_model == "ECMA335_RA" and not vc_leq(prev_w1_vc, wvc):
                    record_race("WRITE_WRITE_SLOT_RACE", st, f"W{tid}: concurrent overwrite of chunk#{loc_cid}[{off}].w1")
                ch_slots[off] = (w0_pair, (val, new_vc))
                new_chunk_data = list(chunk_data)
                new_chunk_data[loc_cid] = tuple(ch_slots)
                next_pc = 11 if wrong_order else 10
                new_ws = list(w_states)
                new_ws[tid] = (next_pc, new_vc, slot_i, ch_idx, loc_cid)
                nxt = (
                    tuple(new_ws), r_states, tables, chunks_cur, tuple(new_chunk_data),
                    exact_ref, count, count_vc, lock_owner, lock_vc,
                )
                enqueue(nxt, st, f"W{tid}(id={wid}): chunk#{loc_cid}[{off}].w1 = {val}")

            elif pc == 10:
                # Publish exactRef[wid] = slot_i + 1
                new_vc = vc_tick(wvc, tid) if memory_model == "ECMA335_RA" else wvc
                new_er = list(exact_ref)
                new_er[wid] = (slot_i + 1, new_vc, vol_exactref)
                next_pc = 8 if wrong_order else 11
                new_ws = list(w_states)
                new_ws[tid] = (next_pc, new_vc, slot_i, ch_idx, loc_cid)
                nxt = (
                    tuple(new_ws), r_states, tables, chunks_cur, chunk_data,
                    tuple(new_er), count, count_vc, lock_owner, lock_vc,
                )
                tag = "Volatile.Write" if vol_exactref else "plain write"
                enqueue(nxt, st, f"W{tid}(id={wid}): {tag} exactRef[{wid}] = {slot_i + 1}")

        # ---- Step Readers (rtid = 0, 1) ----
        for rtid in (0, 1):
            pc, rvc, r_val, r_tidx, r_cid, w0_seen = r_states[rtid]
            rid = reader_ids[rtid]
            expected_val = rid + 1

            if pc == 5:
                continue

            if pc == 0:
                # r = exactRef[rid]
                er_val, er_vc, er_is_vol = exact_ref[rid]
                if er_val == 0:
                    # Miss path (reader would fall through to compute/publish; already modeled by writers)
                    # Only take R_DONE on miss if we want to finish cleanly, wait: keep miss enabled so
                    # readers can finish before writers publish, while readers can ALSO wait until published.
                    new_rs = list(r_states)
                    new_rs[rtid] = (5, rvc, 0, -1, -1, -1)
                    nxt = (
                        w_states, tuple(new_rs), tables, chunks_cur, chunk_data,
                        exact_ref, count, count_vc, lock_owner, lock_vc,
                    )
                    enqueue(nxt, st, f"R{rtid}(id={rid}): exactRef[{rid}] == 0 (miss)")
                else:
                    if memory_model == "TSO":
                        new_rs = list(r_states)
                        new_rs[rtid] = (1, rvc, er_val, -1, -1, -1)
                        nxt = (
                            w_states, tuple(new_rs), tables, chunks_cur, chunk_data,
                            exact_ref, count, count_vc, lock_owner, lock_vc,
                        )
                        enqueue(nxt, st, f"R{rtid}(id={rid}): exactRef[{rid}] == {er_val}")
                    else:
                        if vol_exactref and er_is_vol:
                            new_vc = vc_join(rvc, er_vc)
                            new_rs = list(r_states)
                            new_rs[rtid] = (1, new_vc, er_val, -1, -1, -1)
                            nxt = (
                                w_states, tuple(new_rs), tables, chunks_cur, chunk_data,
                                exact_ref, count, count_vc, lock_owner, lock_vc,
                            )
                            enqueue(nxt, st, f"R{rtid}(id={rid}): Volatile.Read exactRef[{rid}] == {er_val} (acq {er_vc})")
                        else:
                            # Plain exactRef read (Plant #2): does NOT acquire er_vc!
                            record_race("ECMA335_RACE_EXACTREF", st, f"R{rtid}(id={rid}): plain read exactRef[{rid}] == {er_val}")
                            new_rs = list(r_states)
                            new_rs[rtid] = (1, rvc, er_val, -1, -1, -1)
                            nxt = (
                                w_states, tuple(new_rs), tables, chunks_cur, chunk_data,
                                exact_ref, count, count_vc, lock_owner, lock_vc,
                            )
                            enqueue(nxt, st, f"R{rtid}(id={rid}): plain read exactRef[{rid}] == {er_val} (NO acq)")

            elif pc == 1:
                # ch = chunks (volatile read) + bounds check ci < len(ch)
                cur_tidx, cur_pvc = chunks_cur
                new_vc = vc_join(rvc, cur_pvc) if memory_model == "ECMA335_RA" else rvc
                ci = (r_val - 1) // chunk_size
                tbl = tables[cur_tidx]
                if ci >= len(tbl):
                    record_violation(
                        "INDEX_OUT_OF_RANGE",
                        st,
                        f"R{rtid}(id={rid}): r={r_val} -> ci={ci} >= chunks.Length={len(tbl)}",
                    )
                    new_rs = list(r_states)
                    new_rs[rtid] = (5, new_vc, r_val, cur_tidx, -1, -1)
                    enqueue(
                        (w_states, tuple(new_rs), tables, chunks_cur, chunk_data,
                         exact_ref, count, count_vc, lock_owner, lock_vc),
                        st,
                        f"R{rtid}: OOB ci={ci}",
                    )
                else:
                    new_rs = list(r_states)
                    new_rs[rtid] = (2, new_vc, r_val, cur_tidx, -1, -1)
                    enqueue(
                        (w_states, tuple(new_rs), tables, chunks_cur, chunk_data,
                         exact_ref, count, count_vc, lock_owner, lock_vc),
                        st,
                        f"R{rtid}(id={rid}): ch = chunks (table#{cur_tidx})",
                    )

            elif pc == 2:
                # c = ch[ci]
                ci = (r_val - 1) // chunk_size
                entry = tables[r_tidx][ci]
                if entry is None:
                    record_violation(
                        "NULL_CHUNK_REF",
                        st,
                        f"R{rtid}(id={rid}): ch[{ci}] is null for r={r_val}",
                    )
                    new_rs = list(r_states)
                    new_rs[rtid] = (5, rvc, r_val, r_tidx, -1, -1)
                    enqueue(
                        (w_states, tuple(new_rs), tables, chunks_cur, chunk_data,
                         exact_ref, count, count_vc, lock_owner, lock_vc),
                        st,
                        f"R{rtid}: NRE ch[{ci}]",
                    )
                else:
                    cid, alloc_vc, alloc_is_vol = entry
                    if memory_model == "TSO":
                        new_rs = list(r_states)
                        new_rs[rtid] = (3, rvc, r_val, r_tidx, cid, -1)
                        enqueue(
                            (w_states, tuple(new_rs), tables, chunks_cur, chunk_data,
                             exact_ref, count, count_vc, lock_owner, lock_vc),
                            st,
                            f"R{rtid}(id={rid}): ch[{ci}] == chunk#{cid}",
                        )
                    else:
                        if vol_chunk_elem and alloc_is_vol:
                            new_vc = vc_join(rvc, alloc_vc)
                            new_rs = list(r_states)
                            new_rs[rtid] = (3, new_vc, r_val, r_tidx, cid, -1)
                            enqueue(
                                (w_states, tuple(new_rs), tables, chunks_cur, chunk_data,
                                 exact_ref, count, count_vc, lock_owner, lock_vc),
                                st,
                                f"R{rtid}(id={rid}): Volatile.Read ch[{ci}] == chunk#{cid}",
                            )
                        else:
                            if vc_leq(alloc_vc, rvc):
                                new_rs = list(r_states)
                                new_rs[rtid] = (3, rvc, r_val, r_tidx, cid, -1)
                                enqueue(
                                    (w_states, tuple(new_rs), tables, chunks_cur, chunk_data,
                                     exact_ref, count, count_vc, lock_owner, lock_vc),
                                    st,
                                    f"R{rtid}(id={rid}): plain ch[{ci}] == chunk#{cid} (hb ok)",
                                )
                            else:
                                # Under strict ECMA-335, alloc_vc does NOT happen-before rvc!
                                record_race(
                                    "ECMA335_RACE_READER_CHUNK_REF",
                                    st,
                                    f"R{rtid}(id={rid}): plain read ch[{ci}] without hb (alloc_vc={alloc_vc}, rvc={rvc})",
                                )
                                record_violation(
                                    "ECMA335_NULL_OR_UNINIT_CHUNK",
                                    st,
                                    f"R{rtid}(id={rid}): plain read ch[{ci}] lacks ECMA-335 hb from chunk#{cid} allocation (alloc_vc={alloc_vc}, rvc={rvc})",
                                )
                                # Also continue exploring reading payload words to check if foreign-id is ever reachable!
                                new_rs = list(r_states)
                                new_rs[rtid] = (3, rvc, r_val, r_tidx, cid, -1)
                                enqueue(
                                    (w_states, tuple(new_rs), tables, chunks_cur, chunk_data,
                                     exact_ref, count, count_vc, lock_owner, lock_vc),
                                    st,
                                    f"R{rtid}(id={rid}): plain ch[{ci}] == chunk#{cid} (no hb, continue)",
                                )

            elif pc == 3:
                # Read word 0 of slot
                off = (r_val - 1) % chunk_size
                (w0_val, w0_vc), _ = chunk_data[r_cid][off]
                possible_w0 = [w0_val]
                if memory_model == "ECMA335_RA" and w0_val != 0 and not vc_leq(w0_vc, rvc):
                    record_race(
                        "ECMA335_RACE_PAYLOAD_W0",
                        st,
                        f"R{rtid}(id={rid}): read chunk#{r_cid}[{off}].w0 without hb (w0_vc={w0_vc}, rvc={rvc})",
                    )
                    possible_w0 = [0, w0_val]
                for obs_w0 in possible_w0:
                    new_rs = list(r_states)
                    new_rs[rtid] = (4, rvc, r_val, r_tidx, r_cid, obs_w0)
                    enqueue(
                        (w_states, tuple(new_rs), tables, chunks_cur, chunk_data,
                         exact_ref, count, count_vc, lock_owner, lock_vc),
                        st,
                        f"R{rtid}(id={rid}): read chunk#{r_cid}[{off}].w0 -> {obs_w0}",
                    )

            elif pc == 4:
                # Read word 1 of slot and check invariant!
                off = (r_val - 1) % chunk_size
                _, (w1_val, w1_vc) = chunk_data[r_cid][off]
                possible_w1 = [w1_val]
                if memory_model == "ECMA335_RA" and w1_val != 0 and not vc_leq(w1_vc, rvc):
                    record_race(
                        "ECMA335_RACE_PAYLOAD_W1",
                        st,
                        f"R{rtid}(id={rid}): read chunk#{r_cid}[{off}].w1 without hb (w1_vc={w1_vc}, rvc={rvc})",
                    )
                    possible_w1 = [0, w1_val]
                for obs_w1 in possible_w1:
                    if w0_seen == 0 and obs_w1 == 0:
                        record_violation(
                            "ZERO_POINT",
                            st,
                            f"R{rtid}(id={rid}): observed (0, 0) at slot {r_val - 1} (expected ({expected_val}, {expected_val}))",
                        )
                    elif w0_seen != obs_w1:
                        record_violation(
                            "TORN_POINT",
                            st,
                            f"R{rtid}(id={rid}): observed torn ({w0_seen}, {obs_w1}) at slot {r_val - 1} (expected ({expected_val}, {expected_val}))",
                        )
                    elif w0_seen != expected_val:
                        record_violation(
                            "FOREIGN_ID_POINT",
                            st,
                            f"R{rtid}(id={rid}): observed complete foreign point ({w0_seen}, {obs_w1}) at slot {r_val - 1} (expected ({expected_val}, {expected_val}))",
                        )
                    new_rs = list(r_states)
                    new_rs[rtid] = (5, rvc, r_val, r_tidx, r_cid, w0_seen)
                    enqueue(
                        (w_states, tuple(new_rs), tables, chunks_cur, chunk_data,
                         exact_ref, count, count_vc, lock_owner, lock_vc),
                        st,
                        f"R{rtid}(id={rid}): read chunk#{r_cid}[{off}].w1 -> {obs_w1} (pair=({w0_seen},{obs_w1}))",
                    )

    return RunResult(
        states_explored=len(visited),
        transitions=transitions,
        elapsed_s=time.monotonic() - t0,
        violations=violations,
        data_races=data_races,
    )


def explore_exact_points_fallback(memory_model: str, hardened: bool) -> RunResult:
    """
    Secondary model for GAP #3 (exactPoints[id] = new ExactBox(x), r == -1):
    2 writers (W0, W1) racing on same id=0 + 2 readers (R0, R1) reading id=0.
    """
    t0 = time.monotonic()
    # w_state[t]: (pc, vc, box_id)  pc: 0=construct box, 1=store exactPoints[0], 2=Volatile.Write exactRef[0]=-1, 3=done
    # r_state[t]: (pc, vc, box_id)  pc: 0=Volatile.Read exactRef[0], 1=read exactPoints[0], 2=read box.P, 3=done
    # boxes: tuple of (val, ctor_vc)
    # exact_points_slot: None or (box_id, store_vc, is_vol)
    # exact_ref_slot: (r_val, pub_vc)
    init_state = (
        ((0, ZERO_VC, -1), (0, ZERO_VC, -1)),
        ((0, ZERO_VC, -1), (0, ZERO_VC, -1)),
        (),
        None,
        (0, ZERO_VC),
    )
    visited = {init_state}
    parent: Dict[tuple, Tuple[Optional[tuple], str]] = {init_state: (None, "INIT")}
    q = deque([init_state])
    violations: Dict[str, List[str]] = {}
    data_races: Dict[str, List[str]] = {}
    transitions = 0

    def reconstruct(st: tuple, final_step: str) -> List[str]:
        trace = [final_step]
        cur = st
        while cur is not None:
            prev, label = parent[cur]
            if prev is not None:
                trace.append(label)
            cur = prev
        trace.reverse()
        return trace

    def enqueue(nxt: tuple, cur: tuple, label: str) -> None:
        nonlocal transitions
        transitions += 1
        if nxt not in visited:
            visited.add(nxt)
            parent[nxt] = (cur, label)
            q.append(nxt)

    while q:
        st = q.popleft()
        w_states, r_states, boxes, ep_slot, er_slot = st

        for tid in (0, 1):
            pc, wvc, bid = w_states[tid]
            if pc == 3:
                continue
            if pc == 0:
                new_vc = vc_tick(wvc, tid) if memory_model == "ECMA335_RA" else wvc
                new_bid = len(boxes)
                new_boxes = boxes + ((1, new_vc),)
                new_ws = list(w_states)
                new_ws[tid] = (1, new_vc, new_bid)
                enqueue(
                    (tuple(new_ws), r_states, new_boxes, ep_slot, er_slot),
                    st,
                    f"W{tid}: box#{new_bid} = new ExactBox(id=0)",
                )
            elif pc == 1:
                new_vc = vc_tick(wvc, tid) if memory_model == "ECMA335_RA" else wvc
                new_ws = list(w_states)
                new_ws[tid] = (2, new_vc, bid)
                tag = "Volatile.Write" if hardened else "plain store"
                enqueue(
                    (tuple(new_ws), r_states, boxes, (bid, new_vc, hardened), er_slot),
                    st,
                    f"W{tid}: {tag} exactPoints[0] = box#{bid}",
                )
            elif pc == 2:
                new_vc = vc_tick(wvc, tid) if memory_model == "ECMA335_RA" else wvc
                new_ws = list(w_states)
                new_ws[tid] = (3, new_vc, bid)
                enqueue(
                    (tuple(new_ws), r_states, boxes, ep_slot, (-1, new_vc)),
                    st,
                    f"W{tid}: Volatile.Write exactRef[0] = -1",
                )

        for rtid in (0, 1):
            pc, rvc, rbid = r_states[rtid]
            if pc == 3:
                continue
            if pc == 0:
                er_val, er_vc = er_slot
                if er_val == 0:
                    new_rs = list(r_states)
                    new_rs[rtid] = (3, rvc, -1)
                    enqueue((w_states, tuple(new_rs), boxes, ep_slot, er_slot), st, f"R{rtid}: exactRef[0]==0 (miss)")
                else:
                    new_vc = vc_join(rvc, er_vc) if memory_model == "ECMA335_RA" else rvc
                    new_rs = list(r_states)
                    new_rs[rtid] = (1, new_vc, -1)
                    enqueue((w_states, tuple(new_rs), boxes, ep_slot, er_slot), st, f"R{rtid}: Volatile.Read exactRef[0]==-1")
            elif pc == 1:
                if ep_slot is None:
                    if "NULL_EXACTBOX" not in violations:
                        violations["NULL_EXACTBOX"] = reconstruct(st, f"R{rtid}: exactPoints[0] == null")
                    new_rs = list(r_states)
                    new_rs[rtid] = (3, rvc, -1)
                    enqueue((w_states, tuple(new_rs), boxes, ep_slot, er_slot), st, f"R{rtid}: NRE")
                else:
                    bid, store_vc, is_vol = ep_slot
                    if memory_model == "ECMA335_RA" and hardened and is_vol:
                        new_vc = vc_join(rvc, store_vc)
                    else:
                        new_vc = rvc
                    new_rs = list(r_states)
                    new_rs[rtid] = (2, new_vc, bid)
                    enqueue((w_states, tuple(new_rs), boxes, ep_slot, er_slot), st, f"R{rtid}: read exactPoints[0] -> box#{bid}")
            elif pc == 2:
                val, ctor_vc = boxes[rbid]
                if memory_model == "ECMA335_RA" and not vc_leq(ctor_vc, rvc):
                    if "ECMA335_UNSAFE_EXACTBOX_PUBLICATION" not in data_races:
                        data_races["ECMA335_UNSAFE_EXACTBOX_PUBLICATION"] = reconstruct(
                            st,
                            f"R{rtid}: reads box#{rbid}.P without hb from W's ctor (ctor_vc={ctor_vc}, rvc={rvc})",
                        )
                    if "UNINIT_EXACTBOX_FIELDS" not in violations:
                        violations["UNINIT_EXACTBOX_FIELDS"] = reconstruct(
                            st,
                            f"R{rtid}: reads box#{rbid}.P without ECMA-335 hb (ctor_vc={ctor_vc}, rvc={rvc})",
                        )
                new_rs = list(r_states)
                new_rs[rtid] = (3, rvc, rbid)
                enqueue((w_states, tuple(new_rs), boxes, ep_slot, er_slot), st, f"R{rtid}: read box#{rbid}.P -> {val}")

    return RunResult(
        states_explored=len(visited),
        transitions=transitions,
        elapsed_s=time.monotonic() - t0,
        violations=violations,
        data_races=data_races,
    )


def main() -> int:
    t_total = time.monotonic()
    topologies = [
        ("same_chunk_same_id", 2, 2, (0, 0), (0, 0)),
        ("same_chunk_distinct", 2, 2, (0, 1), (0, 1)),
        ("resize_same_id", 1, 1, (0, 0), (0, 0)),
        ("resize_distinct", 1, 1, (0, 1), (0, 1)),
    ]
    variants = [
        "as_written",
        "hardened_canary",
        "plant_wrong_order",
        "plant_plain_exactref",
        "plant_broken_counter",
    ]
    models = ["TSO", "ECMA335_RA"]

    print("=== STEP 2: Exhaustive Publication Protocol Model (2 Writers, 2 Readers) ===")
    print(f"{'Variant':<21} {'Model':<10} {'Topology':<20} {'States':>9} {'Trans':>10} {'Time':>7}  Violations / Races")
    print("-" * 115)

    all_ok = True
    sample_traces: Dict[str, List[str]] = {}

    for variant in variants:
        for mm in models:
            for topo_name, csize, init_len, wids, rids in topologies:
                res = explore_fixed_point_store(csize, init_len, wids, rids, mm, variant)
                v_keys = sorted(res.violations.keys())
                r_keys = sorted(res.data_races.keys())
                summary = f"V={v_keys} R={r_keys}" if (v_keys or r_keys) else "CLEAN (0 violations, 0 races)"
                print(
                    f"{variant:<21} {mm:<10} {topo_name:<20} "
                    f"{res.states_explored:>9} {res.transitions:>10} {res.elapsed_s:>6.2f}s  {summary}"
                )
                for vk, trace in res.violations.items():
                    key = f"{variant}/{mm}/{topo_name}/{vk}"
                    if key not in sample_traces:
                        sample_traces[key] = trace

                # Judge strictly against pre-registered checks & kill rules:
                if variant == "hardened_canary":
                    if v_keys or r_keys:
                        print(f"  [KILL RULE TRIGGERED] hardened_canary not clean: {summary}")
                        all_ok = False
                elif variant == "as_written":
                    if "FOREIGN_ID_POINT" in v_keys:
                        print(f"  [H-MODEL FALSIFIED] foreign-id point found in as_written!")
                        all_ok = False
                    if mm == "TSO" and (v_keys or r_keys):
                        print(f"  [H-MODEL FALSIFIED] TSO violation in as_written: {summary}")
                        all_ok = False
                elif variant == "plant_wrong_order":
                    if not ({"ZERO_POINT", "TORN_POINT"} & set(v_keys)):
                        print(f"  [KILL RULE TRIGGERED] plant_wrong_order not detected!")
                        all_ok = False
                elif variant == "plant_plain_exactref":
                    if mm == "ECMA335_RA" and not ({"ZERO_POINT", "TORN_POINT"} & set(v_keys)):
                        print(f"  [KILL RULE TRIGGERED] plant_plain_exactref not detected under ECMA335_RA!")
                        all_ok = False
                elif variant == "plant_broken_counter":
                    if topo_name.endswith("distinct") and "FOREIGN_ID_POINT" not in v_keys:
                        print(f"  [KILL RULE TRIGGERED] plant_broken_counter did not detect FOREIGN_ID_POINT!")
                        all_ok = False

    print("\n=== Secondary Model: GAP #3 exactPoints Fallback (r == -1, 2 Writers same id + 2 Readers) ===")
    for hardened in (False, True):
        label = "hardened_canary" if hardened else "as_written"
        for mm in models:
            res = explore_exact_points_fallback(mm, hardened)
            v_keys = sorted(res.violations.keys())
            r_keys = sorted(res.data_races.keys())
            summary = f"V={v_keys} R={r_keys}" if (v_keys or r_keys) else "CLEAN (0 violations, 0 races)"
            print(
                f"{label:<21} {mm:<10} {'fallback_same_id':<20} "
                f"{res.states_explored:>9} {res.transitions:>10} {res.elapsed_s:>6.2f}s  {summary}"
            )
            if hardened and (v_keys or r_keys):
                all_ok = False
            for vk, trace in res.violations.items():
                sample_traces[f"fallback_{label}/{mm}/{vk}"] = trace

    print("\n=== Representative Counterexample Traces ===")
    interesting = [
        "as_written/ECMA335_RA/same_chunk_distinct/ECMA335_NULL_OR_UNINIT_CHUNK",
        "plant_wrong_order/TSO/same_chunk_same_id/ZERO_POINT",
        "plant_plain_exactref/ECMA335_RA/same_chunk_same_id/TORN_POINT",
        "plant_broken_counter/TSO/same_chunk_distinct/FOREIGN_ID_POINT",
        "fallback_as_written/ECMA335_RA/UNINIT_EXACTBOX_FIELDS",
    ]
    for key in interesting:
        if key in sample_traces:
            print(f"\n--- {key} ({len(sample_traces[key])} steps) ---")
            for step in sample_traces[key]:
                print(f"  {step}")

    total_s = time.monotonic() - t_total
    print(f"\nTotal model-checking runtime: {total_s:.2f}s | Pre-registered checks passed: {all_ok}")
    return 0 if all_ok else 1


if __name__ == "__main__":
    sys.exit(main())
