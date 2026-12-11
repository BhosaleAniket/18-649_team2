# Lab 5 Raft message catalog (DRAFT v0.1, Team 2)

Extends the Lab 3 catalog (`lab_3/car_can_app/car_can_app/src/catalog.h`). Same conventions:
standard 11-bit ID, DLC 8, every frame sent on bus A and bus B, little-endian, unused bytes 0.
Byte 0: low nibble = 4-bit sequence counter (one counter per ID and sender, de-duplicated by
(ID, sender, seq) exactly as in Lab 3, so the existing relay logic keeps working). High nibble =
flags; **new in Lab 5: bit 0 = REPLAYED** (set on an entry that was held and re-sent), others 0.

New rule for all Lab 5 frames: **byte 7 = sender node id**, so `cat_source()` is just `data[7]`.

Node ids: 1 = cockpit (Pi), 2 = steering, 3 = drivetrain. Bus ids: 1 = A, 2 = B (matches
`CANLINK_X_Y`, Y = 1 or 2).

## Frames

Lower ID wins arbitration. REF sits above CTRL so the time stamp is delayed by as little as
possible; Raft traffic sits between FAULT and the heartbeats.

| ID | Name | Rate | Bytes 1..7 |
|---|---|---|---|
| 0x008 | REF | 20 ms, leader only | [1-4] master time, us, u32 · [5-6] cycle counter u16 (+1 per REF) · [7] master id |
| 0x030 | REQ_VOTE | on election only | [1-2] term u16 · [3-4] last log index u16 · [5-6] last log term u16 · [7] candidate id |
| 0x031 | VOTE | reply | [1-2] term u16 · [3] granted (0/1) · [4] candidate voted for · [7] voter id |
| 0x032 | APPEND | 100 ms, leader only, empty heartbeat | [1-2] term u16 · [3-4] leader commit index u16 · [5-6] leader last index u16 · [7] leader id |
| 0x033 | APPEND_ACK | per entry; for a heartbeat only if the follower is behind | [1-2] term u16 · [3-4] match index u16 · [5] success (0/1) · [7] follower id |
| 0x034 | MEMBER | one per membership change | log entry, see below |
| 0x035 | EVENT | one per application event | log entry, see below |
| 0x036 | REPORT | client to leader, retried until committed | [1] entry type · [2] arg · [3-4] report id u16 · [7] reporter id |
| 0x037 | REDIRECT | follower reply to a REPORT | [1] current leader id (0 = unknown) · [2-3] report id echoed · [7] follower id |

Lab 3 IDs are unchanged (CTRL 0x010, FAULT 0x020, HB 0x100-0x102, BLINK 0x200, FORCE 0x300).

### Log entry frames (MEMBER 0x034 and EVENT 0x035, identical layout)
`[1] term low byte · [2-3] index u16 · [4] type · [5] arg · [6] previous entry's term low byte · [7] leader id`

MEMBER carries types 0x00-0x0F, EVENT carries 0x10 and above; a receiver drops a frame whose
type does not match its ID. An empty APPEND is the heartbeat; a non-empty append is one of these
frames. The previous term byte is the AppendEntries consistency check (previous index = index - 1).

| Type | Name | Arg | State machine effect |
|---|---|---|---|
| 0x00 | NOP | 0 | none (leader's first entry after election, commits older terms) |
| 0x01 | COCKPIT_OK | 0 | leave failure mode |
| 0x02 | COCKPIT_ERROR | 0 | enter failure mode |
| 0x03 | NODE_UP | node X | addNode(X) |
| 0x04 | NODE_DOWN | node X | dropNode(X) |
| 0x05 | LINK_UP | (X << 4) \| Y | addLink(X, Y) |
| 0x06 | LINK_DOWN | (X << 4) \| Y | dropLink(X, Y) |
| 0x10 | EVENT | (origin << 4) \| code (0..15) | application event, logged only (the "held event" of the checkoff) |

Example: steering loses its bus 1 link = MEMBER, type 0x06, arg 0x21.

## Behaviour that goes with the bytes
- **Heartbeat / election timer.** The config's `heartbeat_ms` (20) is the REF period. Any REF from
  the node a follower believes is leader resets its election timer: timeout =
  `missed_heartbeats x 20 ms + U(0, 39 ms)` = 60-99 ms. The 100 ms APPEND carries term and commit
  index. Any frame with a higher term makes a node step down. (Assumption, see open questions.)
- **Write path.** A client sends REPORT to the leader; the leader appends, sends MEMBER/EVENT,
  followers ACK, the leader commits at a majority (N/2+1 = 2) and publishes the commit index in the
  next APPEND. A follower that gets a REPORT answers REDIRECT. The leader drops a REPORT whose
  (reporter, report id) it has already appended, so retries never create duplicate entries.
- **Catch-up and replay.** A follower whose ACK shows it behind is fed entries from `match + 1`,
  paced (about one per 2 ms) so CTRL/BLINK are not starved. Entries the leader held while the
  cockpit was away are re-sent with REPLAYED set; each is applied once, by index.
- **Time sync.** REF is sent on both buses; followers use the first copy (dedup). A follower sets
  `follower_clock = master_time + frame_time`, where frame_time is the CAN transmission time of
  one 8-byte frame at 500 kbit/s (about 0.22 ms with stuffing). The drift ratio comes from two
  consecutive REFs (cycle counter must differ by exactly 1, otherwise skip that pair). The cycle
  counter also shows how many REFs were missed.
- **Relay.** Relaying works as before on the wire: the relayed copy is bit-for-bit identical, so
  dedup stops loops. What changes in Lab 5 is who relays (decided by the routing table).

## Bus load check (500 kbit/s, about 0.22 ms per frame, each frame sent on both buses)
Per 100 ms, steady state: CTRL 5, HB 15, BLINK about 1, REF 5, APPEND 1 = about 27 frames per bus,
about 6 ms of 100 ms = about 6 % before relaying, about 12 % with a full relay. Election, replay
and catch-up bursts are short and paced. Comfortable.

## Known limits of this encoding
- Entry term is 8 bits (wraps after 256 elections) and the previous-term check is 8 bits. Votes and
  APPEND carry the full 16-bit term. Fine for a lab, state it in the report.
- Index is 16 bits, enough for `log_size` = 30000.
- Time stamp is 32 bits of microseconds: wraps after about 71 minutes. Followers handle it by
  differencing, not by absolute compare.
- REF carries no term. A deposed leader that keeps sending REF is ignored once a follower has
  seen a higher term in an APPEND (up to 100 ms).

## Open questions (need a team decision before coding)
1. APPEND at 100 ms (checkoff step 2) vs `heartbeat_ms` = 20 ms: this draft makes REF the 20 ms
   liveness heartbeat and APPEND the 100 ms Raft heartbeat. Confirm.
2. Do the ID numbers (0x008, 0x030-0x037) clash with anything the TAs' `candump` filter or the
   Lab 5 proxy expects? The PDF gives names only.
3. The STM32 side is written by another teammate (confirmed). This file is the contract between the
   Pi and the Nucleos: any change to an ID, a byte position or an entry type must be agreed with
   them and bumped in the version line at the top, not changed on one side only.
