# Time-sync fixes for car_can_app (catalog v0.8)

**Status (Nov 16): all three applied by Aniket**, plus two more he found in `tsync.c` (corrections
counted twice; one late stamp passing the outlier filter). His `tsync.c`/`tsync.h` replace the diff
below, which is kept for the record only. `pi_node/shared/` has his updated files.

Found while porting the Pi to v0.8. Fixes 1 and 2 are in `aniket_tsync_fixes.diff` (66 lines:
`src/raft/tsync.c` plus a new simulator scenario 4b). Verified on the Pi: with the original `tsync.c`
the new scenario fails; with the patch it and all ten existing scenarios pass.

Apply from the folder that contains `car_can_app/`:
```
git apply aniket_tsync_fixes.diff        # or: patch -p1 < aniket_tsync_fixes.diff
```

## 1. A follower's clock jumps by multiples of 5.12 s (serious)
`find_rx()` matches a buffered REF arrival by cycle number only. The cycle is 8 bits, so it wraps every
256 REFs (5.12 s). When a node stops receiving REFs on a bus, the old entries stay in `rx[bus][4]`,
and after each wrap one of them matches again, so the follower pairs a stamp with a receive time from
5.12 s x k earlier. The first is skipped as an outlier; the second in a row steps the clock.

Seen in the simulator: drivetrain off bus A for 60 s -> its global time jumped by 56.3 s (11 wraps).
Checkoff 4 ("pull any one node's A jumper") can trigger it; blink and PPS timing would go wild.

Fix: `find_rx()` takes the current receive time and only matches entries from the last 3 REF periods.

## 2. A follower off bus A barely syncs while the leader is on both buses
The leader stamps bus A whenever its A link is up. A follower without bus A gets the REF only on B,
and nobody relays it (the leader has a B link), so it never has a copy on the stamp bus. In the
simulator it got 32 sync samples in 60 s, all of them the bad matches from fix 1.

Fix: the leader alternates the stamp bus (A on even cycles, B on odd, falling back to the other one).
The follower then pairs every other REF: 1502 samples in 60 s, spread 66 us.

## 3. The CAN dedup throws away half the sync samples (canbus.c, not in the diff)
`canbus_send_raft()` sends identical bytes on both buses, so `raft_duplicate()` drops whichever copy
arrives second, before `tsync_on_ref()` sees it. tsync can only pair the copy on the stamp bus; when
the other bus's copy wins the race, that sample is lost. In the simulator only 249-274 of 500 REFs
produced a sample on a healthy bus.

Fix (dispatch_fn in canbus.c): for a REF, call `raft_node_post_frame()` for every copy, marked
first/duplicate; in raft_node.c call `raft_on_frame()` only for the first copy and `tsync_on_ref()`
for every copy from the current leader. The Pi already does this (`pi_node.c`, tick thread).

## For the simulator
`tests/sim.c` never measured time sync with a follower cut off one bus while the leader stays on both,
which is why fixes 1 and 2 were not caught. Scenario 4b in the diff adds that.

## Nov 16, second round: Nucleos hang ~140 ms after the Pi's first REF (found on the bench)
Bench run with the Lab 5 build: both Nucleos ACK the Pi's first APPENDs, then stop transmitting
~140 ms after the first REF, steering reboots (FORCE seq back to 0 at 0.85 s), ACKs the catch-up,
and both go silent for good. The shared code is not at fault on its own: `tests/sim.c` with the
Pi's clock offset at 1.7e9 us (its real uptime) still passes everything.

Cause: `blink.c` and `pps.c` compute `edge_g` from global time, sleep, then re-read
`edge_l = local_for_global(edge_g)` and spin `while (local < edge_l)` in a cooperative thread. When a
REF steps the clock between those two reads, the old edge maps far away:
- step forward (Nucleo up 5 s, Pi global 1683 s): `tsync_local_for_global()` returns a negative
  `l` cast to `uint64_t` = 1.8e19 us; the spin never ends (repro on the Pi: "585611 years");
- step backward (Nucleo up longer than the Pi, e.g. checkoff 1 cold start): the edge lands that
  many seconds in the future and the thread spins that long.
Either way nothing else runs, heartbeats stop, and the watchdog resets the board.

Fixes:
1. `blink.c`, `pps.c`: after re-reading `edge_l`, if it is more than ~2 x EDGE_WAKE_EARLY_US away
   (or already well in the past), `continue` and recompute the edge instead of spinning. Cap the
   spin regardless (e.g. give up after 2 x EDGE_WAKE_EARLY_US).
2. `tsync_local_for_global()` (shared): clamp a negative result to 0 instead of wrapping.
3. Worth a simulator check: step a follower's clock both ways and assert no edge wait > 1 ms.
