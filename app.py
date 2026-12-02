"""
ArduPilot Flight Log Analyser - Cross-Platform Desktop Application Launcher
Launches the flight log telemetry analyser in a dedicated standalone application window
across Windows, macOS, and Linux with the custom application icon.
"""

import os
import sys
import time
import shutil
import socket
import tempfile
import threading
import subprocess
import webbrowser

# Ensure current directory is in sys.path
BASE_DIR = os.path.dirname(os.path.abspath(__file__))
if BASE_DIR not in sys.path:
    sys.path.insert(0, BASE_DIR)

import server

APP_TITLE = "ArduPilot Flight Log Analyser"
APP_ID = "sharkee.ardupilot.loganalyser"
APP_ICON_ICO = os.path.join(BASE_DIR, "app_icon.ico")
APP_ICON_PNG = os.path.join(BASE_DIR, "app_icon.png")
PORT = getattr(server, "PORT", 8085)
URL = f"http://localhost:{PORT}/index.html"


def _set_windows_app_id():
    """Sets Windows AppUserModelID so taskbar displays app_icon.ico instead of generic Python/Edge icon."""
    if sys.platform != "win32":
        return
    try:
        import ctypes
        ctypes.windll.shell32.SetCurrentProcessExplicitAppUserModelID(APP_ID)
    except Exception:
        pass


def wait_for_server(port, timeout=5.0):
    start = time.time()
    while time.time() - start < timeout:
        try:
            with socket.create_connection(("127.0.0.1", port), timeout=0.5):
                return True
        except (OSError, ConnectionRefusedError):
            time.sleep(0.1)
    return False


def find_chromium_browser():
    """Finds Edge, Chrome, Chromium, or Brave executable on Windows, macOS, or Linux."""
    if sys.platform == "win32":
        local_app = os.environ.get("LOCALAPPDATA", "")
        candidates = [
            r"C:\Program Files (x86)\Microsoft\Edge\Application\msedge.exe",
            r"C:\Program Files\Microsoft\Edge\Application\msedge.exe",
            r"C:\Program Files\Google\Chrome\Application\chrome.exe",
            r"C:\Program Files (x86)\Google\Chrome\Application\chrome.exe",
            os.path.join(local_app, "Google", "Chrome", "Application", "chrome.exe") if local_app else "",
            r"C:\Program Files\BraveSoftware\Brave-Browser\Application\brave.exe",
        ]
        which_names = ["msedge", "chrome", "chromium", "brave"]
    elif sys.platform == "darwin":
        candidates = [
            "/Applications/Google Chrome.app/Contents/MacOS/Google Chrome",
            "/Applications/Microsoft Edge.app/Contents/MacOS/Microsoft Edge",
            "/Applications/Brave Browser.app/Contents/MacOS/Brave Browser",
            "/Applications/Chromium.app/Contents/MacOS/Chromium",
        ]
        which_names = ["google-chrome", "chromium", "microsoft-edge"]
    else:
        candidates = [
            "/usr/bin/google-chrome",
            "/usr/bin/google-chrome-stable",
            "/usr/bin/chromium",
            "/usr/bin/chromium-browser",
            "/snap/bin/chromium",
            "/usr/bin/microsoft-edge",
            "/usr/bin/microsoft-edge-stable",
            "/usr/bin/brave-browser",
        ]
        which_names = [
            "google-chrome",
            "google-chrome-stable",
            "chromium",
            "chromium-browser",
            "microsoft-edge",
            "microsoft-edge-stable",
            "brave-browser",
        ]

    for p in candidates:
        if p and os.path.exists(p):
            return p
    for name in which_names:
        found = shutil.which(name)
        if found:
            return found
    return None


def _launch_pywebview(preferred_gui=None):
    """Attempts to open a native pywebview standalone window with the custom app icon."""
    import webview

    _set_windows_app_id()
    webview.create_window(
        title=APP_TITLE,
        url=URL,
        width=1480,
        height=920,
        min_size=(1024, 680),
        text_select=True,
        zoomable=True,
        background_color="#0b0f17",
    )

    if sys.platform == "win32":
        icon_path = APP_ICON_ICO if os.path.exists(APP_ICON_ICO) else (APP_ICON_PNG if os.path.exists(APP_ICON_PNG) else None)
    else:
        icon_path = APP_ICON_PNG if os.path.exists(APP_ICON_PNG) else None

    kwargs = {}
    if icon_path:
        kwargs["icon"] = icon_path
    if preferred_gui:
        kwargs["gui"] = preferred_gui

    try:
        webview.start(**kwargs)
    except TypeError:
        # Older pywebview releases may not support 'icon' kwarg on all backends
        kwargs.pop("icon", None)
        webview.start(**kwargs)


def _launch_chromium_app():
    """
    Launches Chromium/Edge/Chrome in isolated --app mode so it opens as a standalone
    desktop window (no tabs/URL bar), inherits the page app_icon, and blocks until closed.
    """
    browser_exe = find_chromium_browser()
    if not browser_exe:
        return False

    profile_dir = os.path.join(tempfile.gettempdir(), "ardupilot_log_analyser_app_profile")
    os.makedirs(profile_dir, exist_ok=True)
    _set_windows_app_id()

    print(f"Launching standalone application window via {os.path.basename(browser_exe)} --app mode...")
    cmd = [
        browser_exe,
        f"--app={URL}",
        f"--user-data-dir={profile_dir}",
        "--window-size=1480,920",
        "--no-first-run",
        "--no-default-browser-check",
    ]
    if sys.platform.startswith("linux"):
        cmd.append("--class=ArduPilotLogAnalyser")

    proc = subprocess.Popen(cmd)
    proc.wait()
    return True


def launch_native_window(httpd):
    """
    Launches a dedicated standalone application window across Windows, macOS, and Linux:
    - Windows & macOS: pywebview native runtime first, isolated Chromium --app second.
    - Linux: isolated Chromium --app first (avoids WebKitGTK WebGL crashes on Three.js),
      then pywebview (Qt / GTK fallback).
    """
    _set_windows_app_id()

    if sys.platform.startswith("linux"):
        try:
            if _launch_chromium_app():
                return
        except Exception as e:
            print(f"Chromium --app mode could not be opened ({e}), attempting pywebview...")
        for gui_opt in ("qt", None):
            try:
                _launch_pywebview(preferred_gui=gui_opt)
                return
            except Exception as e:
                print(f"pywebview ({gui_opt or 'default'}) unavailable ({e})...")
    else:
        try:
            print("Launching native standalone application window via pywebview...")
            _launch_pywebview()
            return
        except Exception as e:
            print(f"pywebview window could not be opened ({e}), attempting Chromium --app mode...")
        try:
            if _launch_chromium_app():
                return
        except Exception as e:
            print(f"Chromium --app mode could not be opened ({e})...")

    # Last resort only if neither pywebview nor Chromium/Chrome/Edge is available
    print("Standalone window runtime not found; falling back to default web browser...")
    webbrowser.open(URL)
    try:
        while True:
            time.sleep(1)
    except KeyboardInterrupt:
        pass


def main():
    httpd = server.start_server()
    server_thread = threading.Thread(target=httpd.serve_forever, daemon=True)
    server_thread.start()

    wait_for_server(PORT)

    try:
        launch_native_window(httpd)
    finally:
        print("Application window closed. Shutting down server...")
        try:
            httpd.shutdown()
        except Exception:
            pass
        sys.exit(0)


if __name__ == "__main__":
    main()
