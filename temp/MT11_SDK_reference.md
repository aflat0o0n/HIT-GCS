# UniPod MT11 — Ethernet SDK control reference

Pod under test: hardware ID `8A02240216`, firmware `060001891101008a00000000`.

**Everything here was measured against that pod during integration, not
taken from a manufacturer document.** Reebot does not publish an SDK
protocol document; the 89-page user manual has no command reference. So
this file distinguishes three confidence levels, and the distinction
matters — treating an assumption as fact is what caused the camera
configuration problems recorded at the end.

| Mark | Meaning |
|---|---|
| **VERIFIED** | Observed on this pod, repeatably |
| **LIKELY** | Standard SIYI SDK, and this pod answers the ID, but the effect was not confirmed |
| **UNKNOWN** | The pod answers, but what it does is not established |

---

## 1. Transport

| Property | Value |
|---|---|
| Address | `192.168.144.25` (primary), `192.168.144.80` (secondary) |
| SDK port | `37260`, **UDP** |
| Video | RTSP on port `8554`, separate from the SDK |

UDP has no handshake, so a socket "connecting" proves nothing. Liveness
must be judged on replies arriving, not on the socket opening.

Measured link quality on direct Ethernet: mean RTT **0.45 ms**, p95 0.56 ms,
600/600 replies over 60 s at 10 Hz.

---

## 2. Frame format — VERIFIED

```
 0..1   STX        0x55 0x66
 2      CTRL       bit0 = need_ack, bit1 = this frame is an ack
 3..4   DATA_LEN   uint16, little endian
 5..6   SEQ        uint16, little endian
 7      CMD_ID     uint8
 8..    DATA       DATA_LEN bytes
 last2  CRC16      uint16 LE, CRC16/XMODEM over every preceding byte
```

CRC is **CRC16/XMODEM**: polynomial `0x1021`, initial value `0x0000`, no
final XOR, appended little-endian. This implementation reproduces nine
published SIYI example frames byte for byte, and this pod accepts frames
it generates.

Worked example — rotate at yaw 100, pitch 100:

```
55 66 01 02 00 00 00 07 64 64 3d cf
│  │  │  │     │     │  │     └─ CRC16
│  │  │  │     │     │  └─ data: two int8 speeds
│  │  │  │     │     └─ cmd 0x07
│  │  │  │     └─ seq 0
│  │  │  └─ data length 2
│  │  └─ ctrl: need ack
└──┴─ STX
```

### Parsing notes

A bad CRC means the length field is untrustworthy too, so a resync must
advance past the STX only — skipping `DATA_LEN` bytes will eat a real
frame sitting behind a spurious `0x5566`.

---

## 3. Command IDs observed answering on this pod

Sixteen IDs replied. Everything else in `0x00`–`0x3F` was silent.

| ID | Function | Confidence | Reply seen |
|---|---|---|---|
| `0x01` | Firmware version | VERIFIED | 12 bytes |
| `0x02` | Hardware ID | VERIFIED | 12 bytes, ASCII |
| `0x04` | Auto focus | LIKELY | `01` |
| `0x05` | Manual zoom | LIKELY | (silent on this pod) |
| `0x06` | Manual focus | LIKELY | `01` |
| `0x07` | Rotate (speed) | VERIFIED | `01` |
| `0x08` | Centre | LIKELY | `00` |
| `0x0A` | Gimbal config | VERIFIED | 8 bytes |
| `0x0C` | Photo / video / mode | LIKELY | — |
| `0x0D` | Attitude | VERIFIED | 12 bytes |
| `0x0E` | Set angle | VERIFIED | — |
| `0x0F` | Absolute zoom | LIKELY | `01` |
| `0x10` | Get image mode | VERIFIED | `00 02` |
| `0x11` | Set image mode | VERIFIED | accepts 0, 2, 3 only |
| `0x16` | Max zoom | VERIFIED | `a5 01` |
| `0x18` | — | UNKNOWN | `03 07` |
| `0x1A` | — | UNKNOWN | `03` |
| `0x31` | — | UNKNOWN | `00` |
| `0x32` | — | UNKNOWN | `00` |
| `0x37` | — | UNKNOWN | `00` |

`0x00` (heartbeat in the SIYI SDK) never replies on this pod. Link
liveness must therefore be judged on attitude replies instead.

---

## 4. Attitude — `0x0D` — VERIFIED

Send with an empty payload. The reply is **six int16, little endian, in
tenths of a degree**:

```
yaw, pitch, roll, yaw_rate, pitch_rate, roll_rate
```

The first three are angles; **the last three are rates**. This matters
more than it sounds: rates swing far harder than any angle while the
gimbal is moving and return to zero at rest, so any attempt to identify
axes by "which field changed most" will pick a rate every time.

### Axis mapping on this pod

| Axis | Field | Scale | Offset | Level reading (raw) |
|---|---|---|---|---|
| Yaw | `f0` | 0.1 | 0.0 | 0 |
| Pitch | `f1` | 0.1 | −179.9 | −1799 |
| Roll | `f2` | 0.1 | 0.0 | 0 |

**Pitch does not read zero when level — it reads −179.9.** Its zero sits
right on the ±180 wrap boundary, which has two consequences:

1. Displayed angles must be wrapped to ±180 after the offset, or 90°
   down shows as +269.8 instead of −90.2.
2. Any comparison of two angles must be wrapped too. Plain subtraction
   turns a 0.2° wobble at the boundary into a 359.8° jump.

Roll sits at exactly 0.0 essentially always, because the gimbal is
stabilised and cancels roll. That is correct behaviour, not a dead field.

---

## 5. Gimbal control

### Rotate — `0x07` — VERIFIED

Two int8 speeds, −100..100: yaw then pitch. Speed control, not position:
the gimbal keeps slewing until told otherwise, so `(0, 0)` is required
to stop. Note that rotation speed decreases as zoom increases.

### Set angle — `0x0E` — VERIFIED

Two int16, tenths of a degree: yaw then pitch.

**Angles are in the display frame, where level is zero — not the raw
frame.** Established empirically: commanding −90 produced a display
reading of −90.2 while the raw field moved from −1799 to +899. Feeding
raw values back applies the offset twice and the pod clamps to its limit
instead of going where it was told.

Documented control range: pitch −90° to +20°, yaw 360°×N unlimited.
Structural limits are wider: pitch −120° to +60°, roll −60° to +60°.

Open loop. The pod accepts the command and slews, but nothing corrects
what the stabiliser does on the way — closing the loop by re-reading
attitude and re-commanding is worthwhile for repeatable pointing.

### Centre — `0x08` — LIKELY

One byte, `0x01`.

### Motion mode — `0x0C` — LIKELY

The SIYI SDK carries modes on the photo/video command rather than one of
its own: `3` = Lock, `4` = Follow, `5` = FPV. Not confirmed on this pod.

These describe how the gimbal reacts to the **aircraft**, not to
anything in the picture. Follow means yaw stays aligned with the
airframe nose — it does not track a target. On a stationary bench pod,
Follow correctly appears to do nothing.

Lock mode is unavailable in Nose Mode, and AI recognition forces Lock
mode while enabled.

---

## 6. Camera

### Image mode — `0x10` get, `0x11` set — VERIFIED, partially

`0x10` returns two bytes. This pod's factory value is `00 02`.

`0x11` on this pod accepts **only 0, 2 and 3**. Values 1, 4, 5, 6 and 7
are rejected — the ack returns the mode unchanged. Observed results:

| Value | Result | Picture |
|---|---|---|
| 0 | `00 02` | thermal, colour palette |
| 2 | `02 00` | thermal, monochrome |
| 3 | `03 02` | split view |

The nine-value table published for the SIYI ZT30 and ZR30 does **not**
apply here. Those models expose wide-angle as a selectable view; the
MT11 does not. The user manual consistently describes three views —
zoom, thermal, dual-view, with file suffixes Z, I and C.

### Wide angle vs zoom camera

The MT11 has two visible-light cameras but exposes them as one view. The
manual's 8K capture logic implies the handover point:

- 1× to 3.3× → wide-angle camera (84° DFOV)
- 3.3× to 11× → zoom camera at current magnification
- above 11× → zoom camera capped at 11× optically, digital beyond

So the wide-angle camera should be reachable by setting zoom low, not by
selecting a view. **This was not reproducible on the test pod** — see
section 8.

### Zoom — `0x05` manual, `0x0F` absolute, `0x16` max

`0x16` returns `a5 01` → **165.1×**, which matches the specification:
11× optical, 165× hybrid.

`0x0F` takes two bytes: whole part, then tenths. `1.0×` is `01 00`.

There are **two independent zoom mechanisms**. The manual states the
absolute zoom level does not change when using standard zoom, so a pod
can be at absolute 1.0× while standard zoom is elevated. Setting one
does not reset the other.

### Focus — `0x04` auto, `0x06` manual — LIKELY

Manual focus is a **direction**, not a position: `+1` runs the lens one
way, `-1` the other, `0` stops. Reaching an end requires repeated
pulses. A direction command with no stop leaves the lens travelling.

---

## 7. Gimbal config — `0x0A` — partially decoded

Returns 8 bytes. This pod, at rest: `00 00 00 02 01 02 00 00`.

Byte offsets are **not confirmed**. Mode and recording state are in
there somewhere; index 4 (`01`) decodes plausibly as Follow, and index 5
is an equally plausible candidate. Verify by watching which byte changes
when the mode is switched from the app before relying on it.

---

## 8. Known unknowns, and a warning

### Not established

- `0x18`, `0x1A`, `0x31`, `0x32`, `0x37` — the pod answers all five, and
  what they control is unknown.
- Laser rangefinder, AI tracking boxes, thermal spot/box temperature,
  target coordinates — all MT11-specific, no IDs known. These have no
  SIYI precedent to borrow from.
- How the wide-angle camera is selected.

### What not to do

During this integration, command IDs `0x00`–`0x3F` were swept with
**empty payloads** to discover which existed. Ten answered, including
`0x06` (manual focus), `0x07` (rotate), `0x08` (centre) and `0x0F`
(absolute zoom). The pod's camera configuration has not returned to its
prior state since, and the picture is soft at all distances.

Attempted and ineffective: ISP parameter restore, auto focus, manual
focus driven both directions, zoom to 1.0×, image modes 0/2/3, and a
power cycle.

Two lessons worth carrying into any further protocol work:

1. **Record the working state before changing anything.** Read and save
   every gettable value — `0x10`, `0x16`, `0x0A` — before writing.
2. **Never send a setter with an empty payload.** A command that expects
   a direction or a position, given nothing, does something undefined
   and there may be no inverse.

The correct source for the remaining unknowns is Reebot's SDK protocol
document: `info@reebot.com`, +86 400-097-0971.
