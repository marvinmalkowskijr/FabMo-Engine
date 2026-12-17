# Running FabMo-Engine with a fake G2 board

This is a local test setup, not part of upstream FabMo-Engine. It lets the
engine and dashboard run on Windows with no controller board attached.

## Start it

```powershell
cd path\to\FabMo-Engine
.\run-fake.ps1
```

Then open:

- **Dashboard:** http://localhost/ and log in as `admin` (default password is
  in `config/user_config.js`).
- **Fake board panel:** http://127.0.0.1:8811/ shows the fake machine's
  position and state, has a START button (input 5) and toggles for inputs 1-12.

Stop it with Ctrl+C in that window.

## What the fake board does

`fake_g2.js` pretends to be a G2 board on a serial port named `fake`. It
answers every command the engine sends, runs G-code moves on a clock and
streams position reports, so jogging, jobs, pause, resume and quit all work in
the dashboard. Both G-code and ShopBot OpenSBP files run.

It is not a physics model:

- Moves run at the programmed feed with no acceleration. Rapids run at
  300 in/min.
- Inputs only change when you click them on the panel. Probes never touch
  anything, and homing just sets the axes to zero.
- Settings the engine writes to the board are stored and read back, but they
  don't change how the fake moves.

## Switching back to a real board

Edit `C:\fabmo\config\engine.json` and set `control_port_windows` to the
board's COM port, such as `"COM5"`. Any port name that doesn't start with
`fake` goes to the real serial port as before.

## Local changes in this clone

| File | Change |
|---|---|
| `fake_g2.js` | New. The fake board and its control panel. |
| `g2.js` | Port names starting with `fake` use `fake_g2.js`. |
| `engine.js` | Skips network setup when no network manager exists, as on Windows. |
| `dashboard/app_manager.js` | Lets the app search accept Windows backslash paths. |
| `run-fake.ps1` | New. Launcher using the portable Node 20. |

The engine needs Node 20. Node 24 crashes on startup. The launcher looks for
Node in this order: the `FABMO_NODE` environment variable (full path to
`node.exe`), a portable copy at `..\tools\node-v20.20.2-win-x64` beside this
repo, then whatever `node` is on the PATH.

If you rebuild the dashboard with webpack, copy the output from
`C:\fabmo\dashboard\build` into this repo's `dashboard\build` folder again.
The upstream copy script assumes the Raspberry Pi folder layout.

## Debugging

Set `FAKE_G2_TRACE` to a file path before starting to log every line between
the engine and the fake board:

```powershell
$env:FAKE_G2_TRACE = "C:\fabmo\log\fake_g2_trace.log"; .\run-fake.ps1
```

Set `FAKE_G2_PANEL_PORT` to move the panel to another port, or to `0` to turn
it off.

## Fast-forward

The fake board normally runs in real time, so a long file takes as long as it
would on the machine. To check a file quickly, use the 10x, 50x or 200x buttons
on the control panel while a job runs, or start with a speed already set:

```powershell
$env:FAKE_G2_SPEED = "50"; .\run-fake.ps1
```

Machine time then passes that many times faster than the clock. Positions and
line numbers are the same as a real-time run; only the pacing changes. Keypad
jogging always runs in real time.
