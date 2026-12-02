# Sharkee ArduPilot Flight Log Viewer and 3D Digital Twin

A high-performance aeronautical telemetry analysis suite, 3D digital twin visualizer, and historical flight logbook for ArduPilot DataFlash binary logs (`.bin`).

---

## Overview

The Sharkee Flight Log Viewer provides synchronized, multi-perspective aerodynamic analysis for fixed-wing and VTOL aircraft. It combines a fast `pymavlink` binary parser, a Three.js 3D trajectory and digital twin visualizer, interactive 2D geospatial satellite mapping, Garmin-style glass cockpit instrumentation, historical flight logbook analytics, and formal LaTeX parameter reports.

---

## Key Capabilities

### 1. High-Speed DataFlash Binary Parser & Oscillograph
- Direct extraction of ArduPilot telemetry messages via `pymavlink` (`ATT`, `GPS`, `POS`, `BARO`, `BAT`, `ARSP`, `XKF1`, `XKF2`, `CTUN`, `RCOU`, `MODE`, `MSG`, `PARM`, `CMD`).
- Automatic flight mode segmentation (`MANUAL`, `FBWA`, `AUTO`, `CRUISE`, `RTL`, `LOITER`, `QLOITER`, etc.) and airspeed-alive airborne time detection.
- Interactive Plotly multi-axis oscillograph with custom formula expressions (`CHANNEL`, `CALC`, `SIGNAL`), mouse-wheel scroll zoom in/out, and synchronized replay cursor.
- Timely autopilot controller messages (`MSGS` live ticker and timeline drawer synced to current playback timestamp with click-to-seek).

### 2. 3D Aerodynamic Flight Visualizer (Three.js)
- Ribbon corridor visualization showing true 3D spatial trajectory, altitude profile, and orientation.
- 6-DOF aircraft attitude replay with roll, pitch, and yaw articulation (`Sharkee.glb`, `Endurance.glb`).
- Multiple viewpoint modes: Orbit Camera, Chase Cam, Follow Cam, Cockpit View, and Overhead Orthographic.

### 3. Interactive Geospatial Satellite Map (Leaflet)
- Real-time GPS coordinate synchronization with satellite imagery (ESRI World Imagery, Google Satellite, OpenStreetMap, and optional local airfield tile cache).
- Ground track breadcrumbs, waypoint corridors, and home elevation anchoring.

### 4. Flight Logbook, Organizer & Parameter Reports
- Fleet-wide historical flight logbook grouped by month with ambient temperature, prevailing wind (`m/s`), density altitude, flying weight, battery specs, and flight notes.
- Full vehicle parameters register (`PARM`) with subsystem filter, `.param` / `.csv` export, previous-log diff, and formal LaTeX PDF / `.tex` / A4 print report generation.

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
- **`Space`**: Play / Pause log playback (when outside modals and text fields)
- **`Left` / `Right` Arrow**: Step playback backward / forward by 2 seconds
- **Mouse Wheel over Plot**: Zoom in / zoom out along the flight time axis (`Double-Click` to reset zoom)
- **Click anywhere on Plot or Message row**: Seek replay, 3D model, and 2D map directly to that timestamp
- **`Esc`**: Close the active modal dialog
