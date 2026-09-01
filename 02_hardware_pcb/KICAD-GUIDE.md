# KiCad, the short version

Written for this project specifically. You're in the **PCB Editor** (pcbnew) — the
window you already have open. There is a separate program for schematics; this
project barely uses it (see the warning at the bottom).

---

## 0. Read this before you touch anything

**Never use Tools → "Update PCB from Schematic" (F8) in this project.**

This project's schematic file is *empty* — all 30 components live only in the PCB
file. F8 syncs the PCB to match the schematic, so pressing it would offer to
**delete every component on your board**. If a dialog ever appears listing your
parts under "Delete", press Cancel.

---

## 1. Opening the smaller board

In your open PCB Editor window: **File → Open…** → pick `Drone_small.kicad_pcb`.

Your original `Drone.kicad_pcb` is untouched. Nothing you do to the new file can
hurt it.

---

## 2. The five things you actually need to navigate

| What | How |
|---|---|
| Zoom | Mouse scroll wheel |
| Pan | Hold middle mouse button and drag |
| Fit the whole board on screen | `Home` |
| Cancel whatever you're doing | `Esc` |
| Undo | `Ctrl+Z` |

If you ever feel lost: press `Esc`, then `Home`. That resets you.

---

## 3. Moving parts around

Click a part once to select it, then:

| Key | Does |
|---|---|
| `M` | **Move** — the part follows your mouse; click to drop it |
| `R` | **Rotate** 90° |
| `F` | **Flip** to the other side of the board |
| `E` | **Edit properties** (opens a dialog) |
| `Delete` | Delete it |
| `D` | **Drag** — moves it *and* stretches the attached wires |

`M` vs `D` matters: `M` leaves the copper tracks behind (they stay put and now
point at nothing). `D` drags the tracks along with the part. When nudging a
placed part, `D` is usually what you want.

The **grid** controls how far things jump when you move them. It's the dropdown
in the top toolbar reading `0.5000 mm`. For fine placement set it to `0.1 mm`.

---

## 4. Making the board outline bigger or smaller

The board's physical shape is four lines on the **Edge.Cuts** layer — the outer
rectangle you can see.

1. In the **Appearance** panel on the right, click `Edge.Cuts` to make it the
   active layer.
2. Click one of the four outline lines to select it.
3. Press `E` and type exact start/end coordinates, **or** press `M` and drag it.

Do all four sides, and they must meet exactly at the corners — a gap in
Edge.Cuts means the board house can't tell where to cut, and DRC will complain.

Right now the outline is a 40 mm square: corners at (100, 100) and (140, 140).

---

## 5. Copper: tracks, vias, and the ground plane

**To draw a track:** press `X`, click the pad you're starting from, click to
place corners, double-click to finish. Press `Esc` to bail out.

**While drawing:** `V` drops a via and switches you to the other side of the
board, so you can pass underneath an obstacle.

**To delete a track:** click it and press `Delete`. To delete a whole connection
at once, hover over it and press `Delete` repeatedly, or select and use
`Edit → Delete`.

**The two coloured floods** (the "zones") are power planes: the front is `VBAT`,
the back is `GND`. You don't wire to them — any pad on that net connects
automatically when the zone is filled.

| Key | Does |
|---|---|
| `B` | **Fill all zones** — do this after moving anything |
| `Ctrl+B` | Unfill all zones (makes it easier to see tracks underneath) |

If you move parts and the board looks wrong, press `B` first.

---

## 6. Checking your work — the most important button

**Inspect → Design Rules Checker**, then click **Run DRC**.

This is the button that tells you whether the board is manufacturable. It checks
that nothing is too close together, nothing is unconnected, and everything fits.

Two numbers matter:

- **Violations** — clearance problems, things overlapping.
- **Unconnected items** — pads that *should* be joined by a track but aren't.
  This is the one that produces a dead board.

`Drone_small.kicad_pcb` currently reports **0 and 0**. Get back to 0 and 0 before
you ever send a board out to be made.

Double-clicking any error in the list jumps the view straight to the problem.

Tip: tick **Refill all zones before performing DRC** in that dialog, so you're
always checking the current state.

---

## 7. Seeing it in 3D

Press `Alt+3`, or **View → 3D Viewer**. Drag to rotate, scroll to zoom.

Genuinely useful for spotting parts that physically collide — like a tall
capacitor sitting where a connector needs to plug in.

---

## 8. Sending it to a board house

**File → Fabrication Outputs → Gerbers (.gbr)…** then also
**File → Fabrication Outputs → Drill Files (.drl)…**

Zip the whole output folder and upload that. (There's already a `gerbers/`
folder in this project from the old 65 mm board — don't send that one by
mistake, it's the big version.)

---

## 9. If you want to shrink a board yourself next time

The order that works:

1. **Decide the outline first.** Draw the Edge.Cuts rectangle at the size you
   want. Now you know what you're fitting into.
2. **Place the parts that can't move.** Connectors that must sit at an edge,
   mounting holes that must match a frame, the big module. Everything else
   works around those.
3. **Group parts that belong together.** All five components of one motor driver
   should be a tight cluster — the resistor next to the transistor it drives,
   not across the board. Short groups mean short tracks mean less area.
4. **Then route.** Press `X` and connect the pads. Watch the thin "ratsnest"
   lines — each one is a connection you still owe.
5. **Press `B`, then run DRC.** Repeat until 0 and 0.

The single biggest space win is step 3. The old 65 mm layout spread each motor
driver in a long horizontal line; the new one stacks each into a ~10 × 12 mm
block against the board edge. Same components, same circuit, far less board.

---

## 10. Where things are in the new layout

```
        IMU header (J3) across the top
   H1 ┌──────────────────────────────┐ H2
      │  Q1 R1 R5  │        │  R2 R6 Q2  │
  J4 ─┤   motor 1  │ XIAO   │  motor 2   ├─ J5
      │  D1        │ ESP32  │        D2  │
      │            │  -S3   │            │
      │  D3        │ J1  J2 │        D4  │
  J6 ─┤   motor 3  │        │  motor 4   ├─ J7
      │  Q3 R3 R7  │        │  R4 R8 Q4  │
   H3 └──── J8   C1    C2 ──────────────┘ H4
              battery + bulk caps
```

Motor mapping (also printed on the back of the board):

| Connector | Motor | Driven by XIAO pin |
|---|---|---|
| J4 | M1, front-left | D0 |
| J5 | M2, front-right | D1 |
| J6 | M3, rear-left | D2 |
| J7 | M4, rear-right | D3 |
