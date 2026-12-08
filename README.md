# Intensity-Seeking Vehicle over TCP/UDP (C)

A vehicle moves on a 2-D grid toward **maximum intensity**, **never returns to a cell it has visited**, and gets all its sensor data and move commands over **TCP or UDP** sockets. It is written in portable C99 (Windows/Winsock and Linux/macOS/POSIX), and all memory is sized and allocated at run time.

## Problem

| Requirement | How it is met |
|---|---|
| Move only if intensity is higher | Greedy steepest ascent: go to the brightest neighbour (8 directions), only if it is **strictly** brighter |
| Once moved, never return | Strictly increasing intensity makes revisiting impossible. The vehicle also keeps a `visited[]` array, and the server rejects any repeat visit |
| Move with an optimised value | `greedy`: reaches the peak by steepest ascent. `dp`: forward-only drive that collects the **maximum total intensity** (dynamic programming, O(R·C)) |
| Intensity is user-defined | `I(r,c) = Σ P_k / (1 + d_k² / S)`: inverse-square fall-off from point sources. A map can also be loaded from a file |
| Data over TCP/UDP | Client/server text protocol, same logic over both transports |
| Dynamic, not static | Grid size is chosen at run time with `malloc`. Data arrives at run time over the network |

## Architecture

```
 +--------------------------+     TCP or UDP      +---------------------------+
 |  WORLD / SENSOR SERVER   | <-----------------> |   VEHICLE CONTROLLER      |
 |  - owns intensity map    |   SENSE / MOVE /    |   - greedy or DP strategy |
 |  - answers sensor reads  |   ROW / START ...   |   - own visited[] memory  |
 |  - enforces no-return    |                     |   - retries on UDP loss   |
 +--------------------------+                     +---------------------------+
```

### Protocol (one text line per message, each starting with a sequence number)

| Request | Reply |
|---|---|
| `seq HELLO` | `seq MAP R C` |
| `seq START r c` | `seq OK I` |
| `seq SENSE` | `seq SENSE v0 … v8` (3×3 block, `-1` = outside the map) |
| `seq MOVE r c` | `seq OK I` or `seq DENY <reason>` (not adjacent / outside / no-return rule) |
| `seq ROW r` | `seq ROW v0 … v(C-1)` |
| `seq BYE` | `seq BYE` (the server prints the path driven) |

**TCP vs UDP handling**
- TCP delivers a byte stream, so each message ends with `\n`, and the sender loops until every byte has been sent.
- UDP is unreliable: replies carry sequence numbers, the client waits 2 s and retries 3 times, it ignores replies to older requests, and a repeated `MOVE` is safe to apply again.

## Build

```bash
# Windows (MinGW)
gcc -std=c99 -Wall -O2 vehicle.c -o vehicle.exe -lws2_32
# Linux / macOS
gcc -std=c99 -Wall -O2 vehicle.c -o vehicle
# or simply
make
```

## Run

Two terminals:
```bash
./vehicle server 9000 tcp 10 10 7                 # port proto rows cols [seed]
./vehicle client 127.0.0.1 9000 tcp 0 0 greedy    # ip port proto row col [greedy|dp]
```
Use `udp` instead of `tcp`, and `dp` instead of `greedy`, to switch. To load your own map: `./vehicle server 9000 tcp file grid.txt`

One terminal (server and client in one process over loopback):
```bash
./vehicle demo tcp 10 10 0 0 greedy 7
./vehicle demo udp 10 10 0 0 dp 7
```

## Sample output (greedy, TCP)

```
[vehicle] start (0,0) I=8708
[vehicle] move 1 -> (1,1) I=11523
[vehicle] move 2 -> (1,2) I=12129
[vehicle] STOP at (1,2) I=12129: no unvisited neighbour is brighter (peak)
[world] vehicle ended at (1,2) I=12129 | global max I=12129 at (1,2) -> GLOBAL PEAK REACHED
```

## Known limitation and how to extend it

Greedy hill-climbing can stop at a **local peak**. For example, `demo tcp 8 8 7 7 greedy 3` stops at 7666 while the global peak is 11000. Possible fixes:
- random restarts
- simulated annealing
- a full-map search (DP, A*) when the whole map is known

The same peak-seeking loop is used in practice for antenna and beam alignment, and for maximising photon count when coupling a laser into an optical fibre.

## Complexity

| Mode | Time | Memory |
|---|---|---|
| Greedy | O(steps × 8), at most R·C steps | O(R·C) |
| DP | O(R·C) | O(R·C) |
