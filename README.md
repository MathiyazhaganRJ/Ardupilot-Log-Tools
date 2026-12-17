# Sharkee ArduPilot Flight Log Viewer and 3D Digital Twin

A high-performance aeronautical telemetry analysis suite, 3D digital twin visualizer, and historical flight logbook for ArduPilot DataFlash binary logs (`.bin`).

---

## Overview

The Sharkee Flight Log Viewer provides synchronized, multi-perspective aerodynamic analysis for fixed-wing and VTOL aircraft. It combines a fast `pymavlink` binary parser, a Three.js 3D trajectory and digital twin visualizer, interactive 2D geospatial satellite mapping, Garmin-style glass cockpit instrumentation, historical flight logbook analytics, and formal LaTeX parameter reports.

---

## Key Capabilities

### 1. High-Speed DataFlash Binary Parser & Oscillograph
- Direct extraction of ArduPilot telemetry messages via `pymavlink` (`ATT`, `GPS`, `POS`, `BARO`, `BAT`, `ARSP`, `XKF1`–`XKF5`, `CTUN`, `NTUN`, `TECS`, `RCOU`, `MODE`, `MSG`, `PARM`, `CMD`) with inline message and field descriptions.
- Automatic flight mode segmentation (`MANUAL`, `FBWA`, `AUTO`, `CRUISE`, `RTL`, `LOITER`, `QLOITER`, etc.), airspeed-alive airborne time, distance flown, and peak `Max AMSL` altitude.
- Interactive Plotly multi-axis oscillograph with custom formula expressions (`+ Add Expression`), `Follow Flight` vs `Free Graph` sync toggle, left-drag zoom box, right-drag pan, scroll-wheel zoom, left double-click auto-scale, and double-click Graph icon for full-screen graph mode.
- Timely autopilot controller messages (`MSGS` live ticker and timeline drawer synced to current playback timestamp with click-to-seek).

### 2. 3D Aerodynamic Flight Visualizer (Three.js)
- Smooth 3D trajectory with color-grading selector and compact legend (`Flight Mode`, `Climb Rate`, `Altitude`, `Speed`, `Temp`).
- 6-DOF aircraft attitude replay with roll, pitch, and yaw articulation (`Sharkee.glb`, `Endurance.glb`) and LXNAV glass cockpit gauges (PFD Horizon & Hawk Variometer).
- Vertical right-side floating HUD toolbar with one-click Close-All (`Q`) toggle and multiple camera modes (Orbit, Chase, Follow, Cockpit, Overhead).

### 3. Interactive Geospatial Satellite Map (Leaflet)
- Real-time GPS coordinate synchronization with ESRI World Imagery, Google Satellite, and OpenStreetMap.
- Full-resolution Leaflet Canvas track colored cleanly by `Flight Mode`, `Climb Rate`, `Altitude`, `Speed`, or `Temp` (synced with 3D view).

### 4. Logbook, Organizer, Debrief & LaTeX Reports
- Fleet-wide historical `LOGBOOK` grouped by month with ambient temperature, prevailing wind (`m/s`), density altitude, flying weight, battery specs, and **Post-Flight Debrief** (`Flight Events` + `Action Before Next Flight` lists).
- Full vehicle parameters register (`PARM`) with subsystem filter, `.param` / `.csv` export, previous-log diff, and two LaTeX report modes: **Pilot Report (2-Page)** and **Detailed Report (Full)** featuring `Field Elev`, `Max AMSL`, `Density Alt`, `Baro/Airspeed/IMU Avg Temps`, `Distance Flown`, `Wind Avg`, and Log Viewer battery mAh override.

---

## Directory Structure

```text
Ardupilot-Log-Tools/
├── app.py                   # Cross-platform standalone desktop window launcher
├── server.py                # Multi-threaded Python HTTP/API server and log cache
├── parser.py                # ArduPilot DataFlash binary log parser (pymavlink)
├── organizer.py             # Flight log organizer and cross-platform file opener
├── picker.py                # Native OS folder picker and Save-As file dialog helper
├── report_generator.py      # Formal DataFlash parameter & diff LaTeX/PDF generator
├── index.html               # Main telemetry workspace, logbook, and oscillograph UI
├── sharkee_hud.html         # 3D digital twin, PFD HUD, EIS, and atmosphere panel
├── requirements.txt         # Python package dependencies
├── Launch_Log_Viewer.bat    # Windows batch launcher
├── app_icon.ico             # Windows standalone window & taskbar icon
├── app_icon.png             # Linux / macOS standalone window & web icon
├── favicon.png              # Favicon asset
├── libs/                    # Bundled offline JS/CSS (Three.js, Plotly, Leaflet)
└── models/                  # Bundled 3D airframe models (Sharkee.glb, Endurance.glb)
```

---

## Installation

### Prerequisites
- **Python 3.9 or newer** (`python --version`)
- **pip** package manager
- **Standalone window runtime**:
  - **Windows 10 / 11**: Edge WebView2 (preinstalled) or `pywebview`, with Microsoft Edge / Chrome fallback.
  - **macOS**: Built-in Cocoa WebKit via `pywebview`, with Chrome / Edge `--app` fallback.
  - **Linux**: **Google Chrome / Chromium / Microsoft Edge** (recommended for hardware-accelerated WebGL `--app` window), or `pip install "pywebview[qt]"` (`PyQt6-WebEngine`) / WebKitGTK.

### Step 1: Clone the Repository
```bash
git clone https://github.com/MathiyazhaganRJ/Ardupilot-Log-Tools.git
cd Ardupilot-Log-Tools
```

### Step 2: Create a Virtual Environment (Recommended)
**Windows (PowerShell / CMD):**
```powershell
python -m venv .venv
.venv\Scripts\activate
```

**macOS / Linux:**
```bash
python3 -m venv .venv
source .venv/bin/activate
```

### Step 3: Install Python Dependencies
```bash
pip install -r requirements.txt
```

### Step 4: OS-Specific Extras (Optional Features)
- **Linux — Native Folder / Save-As Dialogs (`Browse...`, `Export .param`, `Export CSV`)**:
  ```bash
  sudo apt update && sudo apt install -y python3-tk
  ```
- **All OSes — `EXPORT LATEX PDF` Button (Compiled Academic PDF Reports)**:
  - Install a `pdflatex` distribution on `PATH`:
    - **Windows**: [MiKTeX](https://miktex.org/download) or TeX Live
    - **macOS**: `brew install --cask mactex-no-gui` (or BasicTeX)
    - **Linux**: `sudo apt install -y texlive-latex-base texlive-latex-recommended texlive-fonts-recommended`
  - *(Note: **`EXPORT .TEX`** and **`PRINT A4`** work without installing `pdflatex`.)*

---

## Running the Application

### Standalone Desktop Window (Default)
```bash
python server.py
```
On Windows you can also double-click `Launch_Log_Viewer.bat`.

Running `python server.py` starts the backend on port `8085` and opens a dedicated **standalone desktop software window** (no browser tabs or address bar) with the application icon (`app_icon.ico` / `app_icon.png`). Closing the window automatically shuts down the server.

### Alternate Launch Modes
```bash
python server.py --browser   # Open in your default web browser instead
python server.py --headless  # Run server only at http://localhost:8085/index.html
```

---

## Loading Logs & Configuration

1. Place ArduPilot `.bin` flight logs in one of the auto-discovered folders:
   - `ARDUPILOT_LOGS_DIR` (if set in environment)
   - `~/Desktop/Logs`
   - `./logs` or `./uploads` inside the repository folder
2. Or click **IMPORT LOG** / **BROWSE...** directly inside the app to pick any log file or folder.

### Optional Environment Variables
| Variable | Purpose |
| :--- | :--- |
| `ARDUPILOT_LOGS_DIR` | Default directory scanned for the Flight Logbook |
| `SITL_TILE_CACHE` | Optional path to local cached satellite map tiles |
| `SITL_DEM_CACHE` | Optional path to local cached Terrarium DEM elevation tiles |

---

## Quick Controls & Shortcuts

### Mouse & Plot Controls
- **Left-Click Drag (Plot)**: Box-zoom / select time region (`Double-Click Left` to auto-scale)
- **Right-Click Drag (Plot)**: Pan horizontally and vertically across the graph
- **Mouse Wheel (Plot)**: Zoom in / zoom out along the flight time axis
- **Double-Click Graph Icon**: Toggle Full-Screen Graph mode (`Single-Click` toggles split view)
- **Click on Plot or Message Row**: Seek replay, 3D model, and 2D map directly to that timestamp

### Keyboard Shortcuts *(disabled while typing in inputs/modals)*
| Key | Action |
| :--- | :--- |
| **`Space`** | Play / Pause flight log replay |
| **`Left` / `Right` Arrow** | Step replay backward / forward (`2s`) |
| **`1` / `2` / `3`** | Switch between **3D Spatial Twin**, **2D Tactical Map**, and **Logbook** |
| **`4`** | Cycle flight path color mode (`Mode` → `Climb` → `Altitude` → `Speed` → `Temp`) |
| **`C` / `E` / `H`** | Toggle **Compass**, **Engine (EIS)**, or **HUD** (PFD / Hawk Vario) |
| **`W` / `M` / `F`** | Toggle **Waypoints**, **2D/3D Topography**, or **Flight Telemetry** panel |
| **`A` / `O`** | Toggle **Atmospheric** panel or **Servo Outputs** panel |
| **`[` / `]`** | Flip LXNAV dial (**PFD Horizon** ↔ **Hawk Vario**) |
| **`Q`** | **Close All** opened tabs/panels (`Q` again to restore) |
| **`R` / `P` / `L`** | Open **Report**, open **Parameters** table, or toggle **Light / Dark** theme |
| **`Esc`** | Close active modal dialog |
