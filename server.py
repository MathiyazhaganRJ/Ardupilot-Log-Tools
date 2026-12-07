"""
Sharkee Flight Test Log Viewer Server
Standalone multi-threaded server providing UAV Log Viewer telemetry, SITL Sharkee 3D Visualizer, and Satellite Map.
"""

import os
import sys
import time
import json
import gzip
import math
import io
import socket
import urllib.parse
import urllib.request
from http.server import SimpleHTTPRequestHandler, ThreadingHTTPServer
import webbrowser
import threading
from PIL import Image
import parser
import organizer
import report_generator

PORT = 8085
BASE_DIR = os.path.dirname(os.path.abspath(__file__))
LOG_CACHE = {}
LOG_WIRE_CACHE = {}  # {path: (raw_json_bytes, gzip_json_bytes)}


def encode_json_pair(data):
    """Serializes response JSON safely and pre-compresses payloads over 1 KB."""
    try:
        raw_bytes = json.dumps(data, allow_nan=False).encode('utf-8')
    except (ValueError, TypeError):
        def sanitize(obj):
            if isinstance(obj, float):
                return None if (math.isnan(obj) or math.isinf(obj)) else obj
            elif isinstance(obj, dict):
                return {k: sanitize(v) for k, v in obj.items()}
            elif isinstance(obj, list):
                return [sanitize(v) for v in obj]
            return obj
        raw_bytes = json.dumps(sanitize(data), allow_nan=False).encode('utf-8')
    gz_bytes = gzip.compress(raw_bytes, compresslevel=4) if len(raw_bytes) > 1024 else None
    return raw_bytes, gz_bytes

# Local Tile & DEM Cache Directories (integrated with sibling SITL cache if present)
_SIBLING_SITL_DIR = os.path.join(os.path.dirname(BASE_DIR), "ArdupilotSITL")
_DEFAULT_TILE_CACHE = (
    os.path.join(_SIBLING_SITL_DIR, "tile_cache", "My_Home_Airfield")
    if os.path.exists(os.path.join(_SIBLING_SITL_DIR, "tile_cache", "My_Home_Airfield"))
    else os.path.join(BASE_DIR, "tile_cache", "tiles")
)
_DEFAULT_DEM_CACHE = (
    os.path.join(_SIBLING_SITL_DIR, "tile_cache", "dem")
    if os.path.exists(os.path.join(_SIBLING_SITL_DIR, "tile_cache", "dem"))
    else os.path.join(BASE_DIR, "tile_cache", "dem")
)
LOCAL_TILE_CACHE = os.environ.get("SITL_TILE_CACHE", _DEFAULT_TILE_CACHE)
SITL_DEM_CACHE = os.environ.get("SITL_DEM_CACHE", _DEFAULT_DEM_CACHE)
TOOLS_DEM_CACHE = os.path.join(BASE_DIR, 'tile_cache', 'dem')
os.makedirs(TOOLS_DEM_CACHE, exist_ok=True)


def find_or_synthesize_dem(z, x, y):
    """
    Finds or synthesizes Terrarium DEM tile for 3D elevation.
    Checks SITL cached DEM tiles, local cache, fetches remote AWS Terrarium tiles,
    or falls back to dynamic LOD parent DEM synthesis / flat sea level.
    """
    dem_z = min(z, 15)
    zoom_diff = z - dem_z
    dem_x = x >> zoom_diff
    dem_y = y >> zoom_diff

    dem_filename = f"{dem_z}_{dem_x}_{dem_y}.png"

    # 1. Exact cached DEM tile in SITL cache or Tools cache
    for d in [SITL_DEM_CACHE, TOOLS_DEM_CACHE]:
        if os.path.exists(d):
            c_file = os.path.join(d, dem_filename)
            if os.path.exists(c_file) and os.path.getsize(c_file) > 100:
                try:
                    with open(c_file, 'rb') as f:
                        return f.read(), 'image/png'
                except Exception:
                    pass

    # 2. Remote DEM fetch from AWS Terrarium if online
    try:
        url = f"https://s3.amazonaws.com/elevation-tiles-prod/terrarium/{dem_z}/{dem_x}/{dem_y}.png"
        req = urllib.request.Request(url, headers={'User-Agent': 'Mozilla/5.0'})
        with urllib.request.urlopen(req, timeout=4.0) as resp:
            if resp.status == 200:
                data = resp.read()
                if len(data) > 100:
                    try:
                        with open(os.path.join(TOOLS_DEM_CACHE, dem_filename), 'wb') as df:
                            df.write(data)
                    except Exception:
                        pass
                    return data, 'image/png'
    except Exception:
        pass

    # 3. Dynamic LOD Parent DEM Synthesis (searches parent zoom levels)
    try:
        for pz in range(dem_z - 1, max(0, dem_z - 6), -1):
            dz = dem_z - pz
            px = dem_x >> dz
            py = dem_y >> dz
            p_name = f"{pz}_{px}_{py}.png"
            p_cand = None
            for d in [SITL_DEM_CACHE, TOOLS_DEM_CACHE]:
                cand = os.path.join(d, p_name)
                if os.path.exists(cand) and os.path.getsize(cand) > 100:
                    p_cand = cand
                    break
            if p_cand:
                p_img = Image.open(p_cand)
                sub_span = 1 << dz
                sub_mask = sub_span - 1
                sub_x = dem_x & sub_mask
                sub_y = dem_y & sub_mask

                w, h = p_img.size
                crop_w = w / sub_span
                crop_h = h / sub_span

                x0 = int(round(sub_x * crop_w))
                y0 = int(round(sub_y * crop_h))
                x1 = int(round(x0 + crop_w))
                y1 = int(round(y0 + crop_h))

                cropped = p_img.crop((x0, y0, x1, y1))
                resized = cropped.resize((256, 256), Image.Resampling.NEAREST)
                out_io = io.BytesIO()
                resized.save(out_io, format='PNG')
                synth_bytes = out_io.getvalue()
                try:
                    with open(os.path.join(TOOLS_DEM_CACHE, dem_filename), 'wb') as df:
                        df.write(synth_bytes)
                except Exception:
                    pass
                return synth_bytes, 'image/png'
    except Exception:
        pass

    # 4. Universal flat 0m sea-level Terrarium tile fallback (RGB 128, 0, 0 -> 0.0m MSL)
    try:
        flat_dem = Image.new('RGB', (256, 256), color=(128, 0, 0))
        out_io = io.BytesIO()
        flat_dem.save(out_io, format='PNG')
        return out_io.getvalue(), 'image/png'
    except Exception:
        return b'', 'image/png'


class LogViewerHandler(SimpleHTTPRequestHandler):
    def __init__(self, *args, **kwargs):
        super().__init__(*args, directory=BASE_DIR, **kwargs)

    def handle(self):
        try:
            super().handle()
        except (ConnectionResetError, BrokenPipeError, ConnectionAbortedError):
            pass

    def finish(self):
        try:
            super().finish()
        except (ConnectionResetError, BrokenPipeError, ConnectionAbortedError):
            pass

    def end_headers(self):
        try:
            self.send_header('Cache-Control', 'no-cache, no-store, must-revalidate')
            self.send_header('Pragma', 'no-cache')
            self.send_header('Expires', '0')
            super().end_headers()
        except (ConnectionResetError, BrokenPipeError, ConnectionAbortedError):
            pass

    def do_GET(self):
        parsed = urllib.parse.urlparse(self.path)
        path = parsed.path
        query = urllib.parse.parse_qs(parsed.query)

        # 1. API: List Available Flight Logs (optional ?folder=<path>)
        if path == '/api/logs':
            folder = query.get('folder', [None])[0]
            logs = parser.discover_flight_logs(folder)
            active_folder = parser.get_default_logs_dir(folder)
            self._send_json({'success': True, 'logs': logs[:250], 'folder': active_folder, 'total': len(logs)})
            return

        # 2. API: Load and Parse Flight Log Telemetry
        elif path == '/api/load':
            requested_path = query.get('path', [None])[0]
            target_path = requested_path
            if not target_path or not os.path.exists(target_path):
                if requested_path:
                    self._send_json({'success': False, 'error': 'Log file not found'})
                    return
                logs = parser.discover_flight_logs()
                target_path = logs[0]['path'] if logs else None

            if not target_path or not os.path.exists(target_path):
                self._send_json({'success': True, 'empty': True, 'message': 'No log loaded'})
                return

            if target_path in LOG_WIRE_CACHE:
                raw_bytes, gz_bytes = LOG_WIRE_CACHE[target_path]
                self._send_preencoded_json(raw_bytes, gz_bytes)
                return

            if target_path in LOG_CACHE:
                payload_obj = {'success': True, 'cached': True, **LOG_CACHE[target_path]}
                raw_bytes, gz_bytes = encode_json_pair(payload_obj)
                LOG_WIRE_CACHE[target_path] = (raw_bytes, gz_bytes)
                self._send_preencoded_json(raw_bytes, gz_bytes)
                return

            try:
                res = parser.parse_flight_telemetry(target_path)
                LOG_CACHE[target_path] = res
                # Pre-encode cached response for subsequent requests while returning cached=False now
                first_raw, first_gz = encode_json_pair({'success': True, 'cached': False, **res})
                cached_raw, cached_gz = encode_json_pair({'success': True, 'cached': True, **res})
                LOG_WIRE_CACHE[target_path] = (cached_raw, cached_gz)
                self._send_preencoded_json(first_raw, first_gz)
            except Exception as e:
                self._send_json({'success': False, 'error': str(e)})
            return

        # 3. SITL Tile Server Proxy: /tiles/<z>/<x>/<y>.jpg
        elif path.startswith('/tiles/'):
            parts = path.split('/')
            if len(parts) >= 5:
                try:
                    z = parts[2]
                    x = parts[3]
                    y = parts[4].split('.')[0]
                    req_prov = (query.get('provider', ['esri'])[0] or 'esri').strip().lower()
                    if req_prov not in ('esri', 'google', 'google_hybrid'):
                        req_prov = 'esri'
                    req_mode = (query.get('mode', ['auto'])[0] or 'auto').strip().lower()
                    req_preset = (query.get('preset', ['default'])[0] or 'default').strip()

                    # Check local SITL tile cache for the requested provider first
                    tile_bytes = None
                    if req_mode != 'direct' and os.path.exists(LOCAL_TILE_CACHE):
                        search_provs = [req_prov]
                        if req_mode == 'offline':
                            search_provs.extend(p for p in ('google', 'esri', 'google_hybrid') if p != req_prov)
                        for prov in search_provs:
                            candidates = [os.path.join(LOCAL_TILE_CACHE, f"{z}_{x}_{y}_{prov}.jpg")]
                            if req_preset and req_preset != 'default':
                                safe_preset = os.path.basename(req_preset)
                                candidates.insert(0, os.path.join(LOCAL_TILE_CACHE, safe_preset, f"{z}_{x}_{y}_{prov}.jpg"))
                            for candidate in candidates:
                                if os.path.exists(candidate):
                                    with open(candidate, 'rb') as f:
                                        tile_bytes = f.read()
                                    break
                            if tile_bytes:
                                break

                    # Fetch online for the requested provider when not cached (unless offline-only)
                    if not tile_bytes and req_mode != 'offline':
                        try:
                            mt_idx = (int(x) + int(y)) % 4
                            if req_prov == 'google':
                                online_url = f"https://mt{mt_idx}.google.com/vt/lyrs=s&x={x}&y={y}&z={z}"
                            elif req_prov == 'google_hybrid':
                                online_url = f"https://mt{mt_idx}.google.com/vt/lyrs=y&x={x}&y={y}&z={z}"
                            else:
                                online_url = f"https://server.arcgisonline.com/ArcGIS/rest/services/World_Imagery/MapServer/tile/{z}/{y}/{x}"
                            req = urllib.request.Request(online_url, headers={'User-Agent': 'Mozilla/5.0'})
                            with urllib.request.urlopen(req, timeout=4.0) as resp:
                                if resp.status == 200:
                                    tile_bytes = resp.read()
                                    if os.path.exists(LOCAL_TILE_CACHE) and req_mode != 'direct':
                                        try:
                                            with open(os.path.join(LOCAL_TILE_CACHE, f"{z}_{x}_{y}_{req_prov}.jpg"), 'wb') as tf:
                                                tf.write(tile_bytes)
                                        except Exception:
                                            pass
                        except Exception:
                            pass

                    if tile_bytes:
                        self.send_response(200)
                        self.send_header('Content-Type', 'image/jpeg')
                        self.send_header('Content-Length', str(len(tile_bytes)))
                        self.send_header('Access-Control-Allow-Origin', '*')
                        self.send_header('Cache-Control', 'public, max-age=31536000')
                        self.end_headers()
                        self.wfile.write(tile_bytes)
                        return
                except Exception:
                    pass

            self.send_error(404, "Tile not found")
            return

        # 3b. DEM Elevation Tile proxy and disk caching: /dem/<z>/<x>/<y>.png
        elif path.startswith('/dem/'):
            clean_path = path.split('?')[0]
            parts = clean_path.split('/')
            if len(parts) >= 5:
                try:
                    z = int(parts[2])
                    x = int(parts[3])
                    y = int(parts[4].split('.')[0])

                    data, content_type = find_or_synthesize_dem(z, x, y)
                    if data:
                        self.send_response(200)
                        self.send_header('Content-Type', content_type)
                        self.send_header('Content-Length', str(len(data)))
                        self.send_header('Access-Control-Allow-Origin', '*')
                        self.send_header('Cache-Control', 'public, max-age=31536000')
                        self.end_headers()
                        self.wfile.write(data)
                        return
                except (ConnectionResetError, ConnectionAbortedError, BrokenPipeError):
                    return
                except Exception:
                    pass
            self.send_error(404, "DEM tile not found")
            return

        # 4. Mock SITL Endpoints for clean console operation
        elif path == '/api/waypoints':
            self._send_json({'success': True, 'waypoints': []})
            return
        elif path == '/api/list_ports':
            self._send_json({'ports': []})
            return
        elif path == '/api/cache_status':
            count = 0
            size_mb = 0.0
            if os.path.exists(LOCAL_TILE_CACHE):
                try:
                    files = os.listdir(LOCAL_TILE_CACHE)
                    count = len(files)
                    size_mb = count * 0.015  # avg 15KB per JPEG tile
                except Exception:
                    pass
            self._send_json({
                'success': True,
                'cached': True,
                'cached_count': count,
                'cached_mb': round(size_mb, 1),
                'preset_dir': LOCAL_TILE_CACHE,
                'is_online': True,
                'available_presets': ['My_Home_Airfield'],
                'preset_metadata': {
                    'My_Home_Airfield': {'tiles_cached': count, 'mb': round(size_mb, 1)}
                }
            })
            return

        # 5. API: Folder Selection (Native Windows Directory Picker)
        elif path == '/api/select_folder':
            mode = query.get('mode', ['source'])[0]
            current_dir = query.get('current', [''])[0]
            title = "Select Source Flight Logs Directory (SD Card or Folder)" if mode == 'source' else "Select Destination Directory for Organized Logs"
            print(f"[API] Launching native folder picker: mode={mode} title='{title}' current='{current_dir}'")
            selected_path = organizer.pick_folder_native(title=title, initial_dir=current_dir)
            print(f"[API] Folder picker result: '{selected_path}'")
            if selected_path:
                self._send_json({'success': True, 'path': selected_path})
            else:
                self._send_json({'success': False, 'cancelled': True})
            return

        # 5b. API: List Subdirectories for In-App Folder Navigation
        elif path == '/api/list_subfolders':
            target_dir = query.get('path', [''])[0]
            if not target_dir:
                drives = []
                for letter in 'CDEFGHIJKLMNOPQRSTUVWXYZ':
                    d = f"{letter}:\\"
                    if os.path.exists(d):
                        drives.append(d)
                self._send_json({'success': True, 'folders': drives, 'is_drives': True})
                return
            try:
                target_dir = os.path.normpath(target_dir)
                if os.path.isdir(target_dir):
                    subdirs = []
                    for entry in os.scandir(target_dir):
                        if entry.is_dir() and not entry.name.startswith('.'):
                            subdirs.append({'name': entry.name, 'path': entry.path})
                    subdirs.sort(key=lambda x: x['name'].lower())
                    self._send_json({'success': True, 'path': target_dir, 'folders': subdirs})
                else:
                    self._send_json({'success': False, 'error': 'Not a directory'})
            except Exception as e:
                self._send_json({'success': False, 'error': str(e)})
            return

        # 6. API: Flight Logbook & Meteorological Telemetry Database
        elif path in ('/api/historical_logbook', '/api/historical_atis'):
            target_folder = query.get('folder', [None])[0]
            force_param = query.get('force', ['false'])[0].lower()
            rescan = query.get('rescan', ['false'])[0].lower() in ('true', '1')
            max_logs_param = query.get('max_logs', [None])[0]
            max_logs = int(max_logs_param) if max_logs_param and max_logs_param.isdigit() else None
            if not target_folder:
                target_folder = parser.get_default_logs_dir()
                if not os.path.exists(target_folder):
                    target_folder = os.path.join(BASE_DIR, 'uploads')
            try:
                # Force is only a full purge if explicitly 'full' or 'rebuild'; otherwise rescan is incremental
                force_mode = 'full' if force_param in ('full', 'deep', 'rebuild') else False
                data = parser.get_historical_flight_logbook(target_folder, force_refresh=force_mode, max_logs=max_logs)
                self._send_json(data)
            except Exception as e:
                self._send_json({'success': False, 'error': str(e)})
            return

        # 7. API: Set / Rename Bird Name Label
        elif path == '/api/set_bird_name':
            target_path = query.get('path', [None])[0]
            bird_name = query.get('bird_name', [None])[0]
            scope = query.get('scope', ['single'])[0]
            folder = query.get('folder', [None])[0]
            if not target_path or not bird_name:
                self._send_json({'success': False, 'error': 'Missing path or bird_name parameter'})
                return
            try:
                parser.set_bird_name_label(target_path, bird_name, scope=scope, folder_path=folder)
                self._send_json({'success': True, 'bird_name': bird_name, 'scope': scope, 'path': target_path})
            except Exception as e:
                self._send_json({'success': False, 'error': str(e)})
            return

        # 7b. API: Set Flight Specs (Model Flying Weight & Battery Type) (GET)
        elif path == '/api/set_flight_specs':
            target_path = query.get('path', [None])[0]
            weight = query.get('weight', [None])[0]
            battery = query.get('battery', [None])[0]
            scope = query.get('scope', ['single'])[0]
            bird_name = query.get('bird_name', [None])[0]
            fc_name = query.get('fc_name', [None])[0]
            folder = query.get('folder', [None])[0]
            if not target_path:
                self._send_json({'success': False, 'error': 'Missing path parameter'})
                return
            try:
                parser.set_flight_specs(target_path, weight=weight, battery=battery, scope=scope, bird_name=bird_name, fc_name=fc_name, folder_path=folder)
                self._send_json({'success': True, 'path': target_path, 'weight': weight, 'battery': battery, 'scope': scope})
            except Exception as e:
                self._send_json({'success': False, 'error': str(e)})
            return

        # 8. API: Get Flight Debrief Notes
        elif path == '/api/get_flight_notes':
            target_path = query.get('path', [None])[0]
            folder = query.get('folder', [None])[0]
            if not target_path:
                self._send_json({'success': False, 'error': 'Missing path parameter'})
                return
            try:
                notes = parser.get_flight_notes_for_path(target_path, folder_path=folder)
                self._send_json({'success': True, 'path': target_path, 'notes': notes})
            except Exception as e:
                self._send_json({'success': False, 'error': str(e)})
            return

        # 9. API: Save Flight Debrief Notes (GET query support)
        elif path == '/api/save_flight_notes':
            target_path = query.get('path', [None])[0]
            folder = query.get('folder', [None])[0]
            if not target_path:
                self._send_json({'success': False, 'error': 'Missing path parameter'})
                return
            try:
                notes_payload_raw = query.get('notes_json', [None])[0]
                if notes_payload_raw:
                    notes_dict = json.loads(notes_payload_raw)
                elif 'notes_text' in query:
                    notes_dict = {
                        'notes_text': query.get('notes_text', [''])[0]
                    }
                else:
                    notes_dict = {
                        'flight_narrative': query.get('flight_narrative', [''])[0],
                        'pilot_observations': query.get('pilot_observations', [''])[0],
                        'modifications_required': query.get('modifications_required', [''])[0],
                        'battery_info': query.get('battery_info', [''])[0],
                        'flight_outcome': query.get('flight_outcome', ['Nominal'])[0],
                    }
                saved = parser.save_flight_notes_for_path(target_path, notes_dict, folder_path=folder)
                self._send_json({'success': True, 'path': target_path, 'notes': saved})
            except Exception as e:
                self._send_json({'success': False, 'error': str(e)})
            return

        # 10. API: Log Parameter Report Data & Previous Log Diff
        elif path == '/api/log_report_data':
            target_path = query.get('path', [None])[0]
            prev_param = query.get('prev_path', [None])[0]
            folder = query.get('folder', [None])[0]
            report_mode = (query.get('mode', ['detailed'])[0] or 'detailed').lower()
            batt_mah = query.get('batt_mah', [None])[0]
            if not target_path or not os.path.exists(target_path):
                self._send_json({'success': False, 'error': 'Missing or invalid flight log path'})
                return
            try:
                lb = parser.get_historical_flight_logbook(folder)
                flights = lb.get('flights', [])
                curr_meta, candidates, auto_prev_path, meta_by_path = report_generator.resolve_report_candidates(target_path, flights)
                if prev_param is None or prev_param == 'auto':
                    selected_prev = auto_prev_path
                elif prev_param.lower() == 'none' or prev_param == '':
                    selected_prev = None
                else:
                    selected_prev = prev_param
                prev_meta = meta_by_path.get(os.path.normpath(selected_prev)) if selected_prev else None
                report_data = report_generator.build_report_structure(
                    target_path,
                    prev_path=selected_prev,
                    flight_meta=curr_meta,
                    prev_meta=prev_meta,
                    report_mode=report_mode,
                    batt_override=batt_mah,
                )
                preview_html = report_generator.render_preview_html(report_data)
                self._send_json({
                    'success': True,
                    'report': report_data,
                    'preview_html': preview_html,
                    'candidates': candidates,
                    'selected_prev_path': selected_prev or '',
                    'auto_prev_path': auto_prev_path or '',
                })
            except Exception as e:
                import traceback
                traceback.print_exc()
                self._send_json({'success': False, 'error': str(e)})
            return

        # 11. API: Export Log Parameter Report as Compiled LaTeX PDF or .tex
        elif path == '/api/log_report_export':
            target_path = query.get('path', [None])[0]
            prev_param = query.get('prev_path', [None])[0]
            folder = query.get('folder', [None])[0]
            fmt = (query.get('format', ['pdf'])[0] or 'pdf').lower()
            report_mode = (query.get('mode', ['detailed'])[0] or 'detailed').lower()
            batt_mah = query.get('batt_mah', [None])[0]
            if not target_path or not os.path.exists(target_path):
                self.send_error(404, "Missing or invalid flight log path")
                return
            try:
                lb = parser.get_historical_flight_logbook(folder)
                flights = lb.get('flights', [])
                curr_meta, _, auto_prev_path, meta_by_path = report_generator.resolve_report_candidates(target_path, flights)
                if prev_param is None or prev_param == 'auto':
                    selected_prev = auto_prev_path
                elif prev_param.lower() == 'none' or prev_param == '':
                    selected_prev = None
                else:
                    selected_prev = prev_param
                prev_meta = meta_by_path.get(os.path.normpath(selected_prev)) if selected_prev else None
                report_data = report_generator.build_report_structure(
                    target_path,
                    prev_path=selected_prev,
                    flight_meta=curr_meta,
                    prev_meta=prev_meta,
                    report_mode=report_mode,
                    batt_override=batt_mah,
                )
                tex_src = report_generator.render_latex_source(report_data)
                stem = os.path.splitext(os.path.basename(target_path))[0]
                safe_stem = "".join(c if c.isalnum() or c in ('-', '_', ' ') else '_' for c in stem).strip() or "Flight_Log"
                file_suffix = "Pilot_Report" if report_mode == "pilot" else "Parameters"

                if fmt == 'tex':
                    payload = tex_src.encode('utf-8')
                    self.send_response(200)
                    self.send_header('Content-Type', 'text/plain; charset=utf-8')
                    self.send_header('Content-Disposition', f'attachment; filename="{safe_stem}_{file_suffix}.tex"')
                    self.send_header('Content-Length', str(len(payload)))
                    self.end_headers()
                    self.wfile.write(payload)
                else:
                    pdf_bytes = report_generator.compile_latex_pdf(tex_src)
                    self.send_response(200)
                    self.send_header('Content-Type', 'application/pdf')
                    self.send_header('Content-Disposition', f'attachment; filename="{safe_stem}_{file_suffix}.pdf"')
                    self.send_header('Content-Length', str(len(pdf_bytes)))
                    self.end_headers()
                    self.wfile.write(pdf_bytes)
            except Exception as e:
                import traceback
                traceback.print_exc()
                self._send_json({'success': False, 'error': str(e)})
            return

        # 12. API: Save Log Parameter Report via Native Windows Save-As Dialog
        elif path == '/api/log_report_save':
            target_path = query.get('path', [None])[0]
            prev_param = query.get('prev_path', [None])[0]
            folder = query.get('folder', [None])[0]
            fmt = (query.get('format', ['pdf'])[0] or 'pdf').lower()
            report_mode = (query.get('mode', ['detailed'])[0] or 'detailed').lower()
            batt_mah = query.get('batt_mah', [None])[0]
            if not target_path or not os.path.exists(target_path):
                self._send_json({'success': False, 'error': 'Missing or invalid flight log path'})
                return
            try:
                lb = parser.get_historical_flight_logbook(folder)
                flights = lb.get('flights', [])
                curr_meta, _, auto_prev_path, meta_by_path = report_generator.resolve_report_candidates(target_path, flights)
                if prev_param is None or prev_param == 'auto':
                    selected_prev = auto_prev_path
                elif prev_param.lower() == 'none' or prev_param == '':
                    selected_prev = None
                else:
                    selected_prev = prev_param
                prev_meta = meta_by_path.get(os.path.normpath(selected_prev)) if selected_prev else None
                report_data = report_generator.build_report_structure(
                    target_path,
                    prev_path=selected_prev,
                    flight_meta=curr_meta,
                    prev_meta=prev_meta,
                    report_mode=report_mode,
                    batt_override=batt_mah,
                )
                tex_src = report_generator.render_latex_source(report_data)
                stem = os.path.splitext(os.path.basename(target_path))[0]
                safe_stem = "".join(c if c.isalnum() or c in ('-', '_', ' ') else '_' for c in stem).strip() or "Flight_Log"

                ext = 'tex' if fmt == 'tex' else 'pdf'
                payload = tex_src.encode('utf-8') if ext == 'tex' else report_generator.compile_latex_pdf(tex_src)

                downloads_dir = os.path.join(os.path.expanduser("~"), "Downloads")
                default_dir = downloads_dir if os.path.isdir(downloads_dir) else os.path.dirname(os.path.abspath(target_path))
                file_suffix = "Pilot_Report" if report_mode == "pilot" else "Parameters"
                default_name = f"{safe_stem}_{file_suffix}.{ext}"
                save_dest = organizer.pick_save_file_native(
                    title=f"Save Parameter Report (.{ext.upper()})",
                    initial_dir=default_dir,
                    initial_file=default_name,
                    ext=ext,
                )
                if not save_dest:
                    self._send_json({'success': False, 'cancelled': True})
                    return

                with open(save_dest, 'wb') as f:
                    f.write(payload)

                try:
                    organizer.open_folder_in_explorer(save_dest)
                except Exception:
                    pass

                self._send_json({'success': True, 'saved_path': save_dest, 'filename': os.path.basename(save_dest)})
            except Exception as e:
                import traceback
                traceback.print_exc()
                self._send_json({'success': False, 'error': str(e)})
            return

        super().do_GET()

    def do_POST(self):
        parsed = urllib.parse.urlparse(self.path)
        path = parsed.path

        if path == '/api/calculate':
            length = int(self.headers.get('Content-Length', 0))
            body = self.rfile.read(length)
            try:
                req = json.loads(body.decode('utf-8'))
                target_path = req.get('path')
                t_start = float(req.get('start', 0))
                t_end = float(req.get('end', 0))
                weight_kg = float(req.get('weight_kg', 5.1))
                wing_area = float(req.get('wing_area', 0.45))

                if not target_path or target_path not in LOG_CACHE:
                    if target_path and os.path.exists(target_path):
                        LOG_CACHE[target_path] = parser.parse_flight_telemetry(target_path)
                    else:
                        self._send_json({'success': False, 'error': 'Log not parsed yet'})
                        return

                cached_data = LOG_CACHE[target_path]
                metrics = parser.compute_regime_metrics(
                    cached_data['telemetry'],
                    t_start,
                    t_end,
                    weight_kg=weight_kg,
                    wing_area_m2=wing_area
                )

                if metrics:
                    self._send_json({'success': True, 'metrics': metrics})
                else:
                    self._send_json({'success': False, 'error': 'No data in interval'})
            except Exception as e:
                self._send_json({'success': False, 'error': str(e)})
            return

        elif path == '/api/set_bird_name':
            length = int(self.headers.get('Content-Length', 0))
            body = self.rfile.read(length)
            try:
                req = json.loads(body.decode('utf-8'))
                target_path = req.get('path')
                bird_name = req.get('bird_name')
                scope = req.get('scope', 'single')
                folder = req.get('folder', None)
                if not target_path or not bird_name:
                    self._send_json({'success': False, 'error': 'Missing path or bird_name parameter'})
                    return
                parser.set_bird_name_label(target_path, bird_name, scope=scope, folder_path=folder)
                self._send_json({'success': True, 'bird_name': bird_name, 'scope': scope, 'path': target_path})
            except Exception as e:
                self._send_json({'success': False, 'error': str(e)})
            return

        # 7b. API: Set Flight Specs (Model Flying Weight & Battery Type) (POST)
        elif path == '/api/set_flight_specs':
            length = int(self.headers.get('Content-Length', 0))
            body = self.rfile.read(length)
            try:
                req = json.loads(body.decode('utf-8'))
                target_path = req.get('path')
                weight = req.get('weight')
                battery = req.get('battery')
                scope = req.get('scope', 'single')
                bird_name = req.get('bird_name')
                fc_name = req.get('fc_name')
                folder = req.get('folder', None)
                if not target_path:
                    self._send_json({'success': False, 'error': 'Missing path parameter'})
                    return
                parser.set_flight_specs(target_path, weight=weight, battery=battery, scope=scope, bird_name=bird_name, fc_name=fc_name, folder_path=folder)
                self._send_json({'success': True, 'path': target_path, 'weight': weight, 'battery': battery, 'scope': scope})
            except Exception as e:
                self._send_json({'success': False, 'error': str(e)})
            return

        elif path == '/api/save_flight_notes':
            length = int(self.headers.get('Content-Length', 0))
            body = self.rfile.read(length)
            try:
                req = json.loads(body.decode('utf-8'))
                target_path = req.get('path')
                folder = req.get('folder', None)
                notes_dict = req.get('notes')
                if not target_path or notes_dict is None:
                    self._send_json({'success': False, 'error': 'Missing path or notes parameter'})
                    return
                saved = parser.save_flight_notes_for_path(target_path, notes_dict, folder_path=folder)
                self._send_json({'success': True, 'path': target_path, 'notes': saved})
            except Exception as e:
                self._send_json({'success': False, 'error': str(e)})
            return

        elif path == '/api/upload':
            try:
                content_length = int(self.headers.get('Content-Length', 0))
                if content_length <= 0:
                    self._send_json({'success': False, 'error': 'Empty upload payload'})
                    return
                query = urllib.parse.parse_qs(parsed.query)
                filename = query.get('filename', [None])[0] or self.headers.get('X-File-Name', 'uploaded_log.bin')
                filename = os.path.basename(filename)
                upload_dir = os.path.join(BASE_DIR, 'uploads')
                os.makedirs(upload_dir, exist_ok=True)
                save_path = os.path.join(upload_dir, filename)

                bytes_left = content_length
                with open(save_path, 'wb') as f:
                    while bytes_left > 0:
                        chunk = self.rfile.read(min(bytes_left, 65536))
                        if not chunk:
                            break
                        f.write(chunk)
                        bytes_left -= len(chunk)

                res = parser.parse_flight_telemetry(save_path)
                LOG_CACHE[save_path] = res
                self._send_json({'success': True, 'path': save_path, 'filename': filename, 'cached': False, **res})
            except Exception as e:
                self._send_json({'success': False, 'error': str(e)})
            return

        # 5b. API: Upload and Organize Flight Log Stream
        elif path == '/api/organize_upload':
            try:
                content_length = int(self.headers.get('Content-Length', 0))
                if content_length <= 0:
                    self._send_json({'success': False, 'error': 'Empty upload payload'})
                    return
                query = urllib.parse.parse_qs(parsed.query)
                filename = query.get('filename', [None])[0] or self.headers.get('X-File-Name', 'flight_log.bin')
                dest_dir = query.get('dest', [None])[0] or self.headers.get('X-Dest-Folder', parser.get_default_logs_dir())
                structure = query.get('structure', ['year_month_date'])[0]
                filename = os.path.basename(filename)
                if not filename.lower().endswith('.bin'):
                    self._send_json({'success': False, 'error': f"Only .bin flight logs are supported. '{filename}' was rejected."})
                    return

                temp_dir = os.path.join(BASE_DIR, 'uploads', '_temp_org')
                os.makedirs(temp_dir, exist_ok=True)
                temp_path = os.path.join(temp_dir, filename)

                bytes_left = content_length
                with open(temp_path, 'wb') as f:
                    while bytes_left > 0:
                        chunk = self.rfile.read(min(bytes_left, 65536))
                        if not chunk:
                            break
                        f.write(chunk)
                        bytes_left -= len(chunk)

                date_obj = organizer.get_true_log_date(temp_path)
                year_str = date_obj.strftime("%Y")
                month_str = date_obj.strftime("%B")
                date_str = date_obj.strftime("%Y-%m-%d")

                if structure == "year_date":
                    target_dir = os.path.join(dest_dir, year_str, date_str)
                elif structure == "year_month":
                    target_dir = os.path.join(dest_dir, year_str, month_str)
                elif structure == "flat_date":
                    target_dir = os.path.join(dest_dir, date_str)
                else:
                    target_dir = os.path.join(dest_dir, year_str, month_str, date_str)

                os.makedirs(target_dir, exist_ok=True)
                target_path = os.path.join(target_dir, filename)
                temp_size = os.path.getsize(temp_path)

                if os.path.exists(target_path) and os.path.getsize(target_path) == temp_size:
                    os.remove(temp_path)
                    self._send_json({
                        'success': True,
                        'status': 'skipped',
                        'filename': filename,
                        'dest': target_path,
                        'date': date_str,
                        'size_mb': round(temp_size / (1024 * 1024), 2)
                    })
                else:
                    if os.path.exists(target_path):
                        base_stem, ext = os.path.splitext(filename)
                        counter = 1
                        collision_path = os.path.join(target_dir, f"{base_stem}_{counter}{ext}")
                        is_dup = False
                        while os.path.exists(collision_path):
                            if os.path.getsize(collision_path) == temp_size:
                                is_dup = True
                                target_path = collision_path
                                break
                            counter += 1
                            collision_path = os.path.join(target_dir, f"{base_stem}_{counter}{ext}")

                        if is_dup:
                            os.remove(temp_path)
                            self._send_json({
                                'success': True,
                                'status': 'skipped',
                                'filename': os.path.basename(target_path),
                                'dest': target_path,
                                'date': date_str,
                                'size_mb': round(temp_size / (1024 * 1024), 2)
                            })
                            return

                        target_path = collision_path

                    import shutil
                    shutil.move(temp_path, target_path)
                    self._send_json({
                        'success': True,
                        'status': 'copied',
                        'filename': os.path.basename(target_path),
                        'dest': target_path,
                        'date': date_str,
                        'size_mb': round(temp_size / (1024 * 1024), 2)
                    })
            except Exception as e:
                self._send_json({'success': False, 'error': str(e)})
            return

        # 6. API: Scan Source Directory for Flight Logs
        elif path == '/api/scan_source':
            try:
                length = int(self.headers.get('Content-Length', 0))
                body = self.rfile.read(length) if length > 0 else b'{}'
                req = json.loads(body.decode('utf-8'))
                source_folder = req.get('source_folder', '')
                res = organizer.scan_source_logs(source_folder)
                self._send_json(res)
            except Exception as e:
                self._send_json({'success': False, 'error': str(e)})
            return

        # 7. API: Organize Flight Logs into Year/Month/Date Hierarchies (with Live Streaming Progress)
        elif path == '/api/organize_logs':
            try:
                length = int(self.headers.get('Content-Length', 0))
                body = self.rfile.read(length) if length > 0 else b'{}'
                req = json.loads(body.decode('utf-8'))
                source_folder = req.get('source_folder', '')
                dest_folder = req.get('dest_folder', '').strip()
                structure = req.get('structure', 'year_month_date')
                mode = req.get('mode', 'copy')
                is_stream = req.get('stream', True)

                if is_stream:
                    self.send_response(200)
                    self.send_header('Content-Type', 'application/x-ndjson')
                    self.send_header('Cache-Control', 'no-cache, no-store, must-revalidate')
                    self.send_header('Access-Control-Allow-Origin', '*')
                    self.end_headers()

                    def on_progress(p_data):
                        try:
                            line = (json.dumps({'type': 'progress', **p_data}) + '\n').encode('utf-8')
                            self.wfile.write(line)
                            self.wfile.flush()
                        except Exception:
                            pass

                    res = organizer.organize_flight_logs(source_folder, dest_folder, structure=structure, mode=mode, progress_callback=on_progress)
                    try:
                        final_line = (json.dumps({'type': 'complete', **res}) + '\n').encode('utf-8')
                        self.wfile.write(final_line)
                        self.wfile.flush()
                    except Exception:
                        pass
                else:
                    res = organizer.organize_flight_logs(source_folder, dest_folder, structure=structure, mode=mode)
                    self._send_json(res)
            except Exception as e:
                try:
                    self._send_json({'success': False, 'error': str(e)})
                except Exception:
                    pass
            return

        # 8. API: Open File/Directory in Windows Explorer
        elif path == '/api/open_folder':
            try:
                length = int(self.headers.get('Content-Length', 0))
                body = self.rfile.read(length) if length > 0 else b'{}'
                req = json.loads(body.decode('utf-8'))
                folder_path = req.get('path', '').strip()
                opened = organizer.open_folder_in_explorer(folder_path)
                self._send_json({'success': opened})
            except Exception as e:
                self._send_json({'success': False, 'error': str(e)})
            return

        # 9. API: Save Text File (.param, .csv, etc.) via Native Windows Save-As Dialog
        elif path == '/api/save_text_file':
            try:
                length = int(self.headers.get('Content-Length', 0))
                body = self.rfile.read(length) if length > 0 else b'{}'
                req = json.loads(body.decode('utf-8'))
                content = req.get('content', '')
                default_name = os.path.basename(req.get('filename', 'export.txt'))
                ext = (req.get('ext', '') or os.path.splitext(default_name)[1] or 'txt').lower().lstrip('.')
                downloads_dir = os.path.join(os.path.expanduser("~"), "Downloads")
                default_dir = downloads_dir if os.path.isdir(downloads_dir) else BASE_DIR
                save_dest = organizer.pick_save_file_native(
                    title=f"Save {ext.upper()} File",
                    initial_dir=default_dir,
                    initial_file=default_name,
                    ext=ext,
                )
                if not save_dest:
                    self._send_json({'success': False, 'cancelled': True})
                    return
                with open(save_dest, 'w', encoding='utf-8', newline='') as f:
                    f.write(content)
                try:
                    organizer.open_folder_in_explorer(save_dest)
                except Exception:
                    pass
                self._send_json({'success': True, 'saved_path': save_dest, 'filename': os.path.basename(save_dest)})
            except Exception as e:
                self._send_json({'success': False, 'error': str(e)})
            return

        self.send_error(404, "Not found")

    def _send_preencoded_json(self, raw_bytes, gz_bytes):
        self.send_response(200)
        self.send_header('Content-Type', 'application/json')
        self.send_header('Access-Control-Allow-Origin', '*')
        self.send_header('Cache-Control', 'no-cache, no-store, must-revalidate')

        accept_encoding = self.headers.get('Accept-Encoding', '') if hasattr(self, 'headers') and self.headers else ''
        if gz_bytes is not None and 'gzip' in accept_encoding:
            payload = gz_bytes
            self.send_header('Content-Encoding', 'gzip')
        else:
            payload = raw_bytes

        self.send_header('Content-Length', str(len(payload)))
        self.end_headers()
        self.wfile.write(payload)

    def _send_json(self, data):
        raw_bytes, gz_bytes = encode_json_pair(data)
        self._send_preencoded_json(raw_bytes, gz_bytes)

    def log_message(self, format, *args):
        pass


def release_port(port):
    """Terminates any stale process occupying the target port on Windows, macOS, or Linux."""
    import subprocess
    if sys.platform == 'win32':
        try:
            out = subprocess.check_output(f'netstat -ano | findstr :{port}', shell=True).decode('utf-8')
            for line in out.strip().split('\n'):
                parts = line.strip().split()
                if len(parts) >= 5 and 'LISTENING' in parts:
                    pid = int(parts[-1])
                    if pid != os.getpid() and pid > 0:
                        print(f"Terminating old process on port {port} (PID {pid})...")
                        os.system(f'taskkill /F /PID {pid} >nul 2>&1')
                        time.sleep(0.5)
        except Exception:
            pass
    else:
        try:
            import signal
            out = subprocess.check_output(["lsof", "-ti", f":{port}"], stderr=subprocess.DEVNULL).decode('utf-8')
            for line in out.strip().splitlines():
                pid = int(line.strip())
                if pid != os.getpid() and pid > 0:
                    print(f"Terminating old process on port {port} (PID {pid})...")
                    os.kill(pid, signal.SIGTERM)
                    time.sleep(0.3)
        except Exception:
            pass


def background_preload_first_log():
    try:
        logs = parser.discover_flight_logs()
        if logs and logs[0]['path'] not in LOG_CACHE:
            target = logs[0]['path']
            print(f"[PRELOAD] Pre-parsing flight log: {logs[0]['filename']}...")
            res = parser.parse_flight_telemetry(target)
            LOG_CACHE[target] = res
            LOG_WIRE_CACHE[target] = encode_json_pair({'success': True, 'cached': True, **res})
            print(f"[PRELOAD] Flight log pre-cached & pre-serialized successfully.")
    except Exception as e:
        print(f"[PRELOAD] Background preload notice: {e}")


def start_server():
    release_port(PORT)
    server = ThreadingHTTPServer(("", PORT), LogViewerHandler)
    server.daemon_threads = True
    print(f"Shark Hawk Digital Twin Server listening at: http://localhost:{PORT}")
    threading.Thread(target=background_preload_first_log, daemon=True).start()
    return server


if __name__ == '__main__':
    import argparse
    parser_cli = argparse.ArgumentParser(description="ArduPilot Flight Log Analyser Server")
    parser_cli.add_argument('--browser', action='store_true', help="Open in standard browser tab instead of app window")
    parser_cli.add_argument('--headless', action='store_true', help="Run server without opening any window")
    parser_cli.add_argument('--app', action='store_true', help="Open in standalone native app window (default)")
    cli_args, _ = parser_cli.parse_known_args()

    httpd = start_server()
    server_thread = threading.Thread(target=httpd.serve_forever, daemon=True)
    server_thread.start()

    url = f"http://localhost:{PORT}/index.html"

    if cli_args.headless:
        print("Running in headless server mode. Press Ctrl+C to stop.")
        try:
            while True:
                time.sleep(1)
        except KeyboardInterrupt:
            print("Server shutdown requested.")
            httpd.shutdown()
    elif cli_args.browser:
        print(f"Opening in default browser: {url} ...")
        webbrowser.open(url)
        try:
            while True:
                time.sleep(1)
        except KeyboardInterrupt:
            print("Server shutdown requested.")
            httpd.shutdown()
    else:
        # Default mode: launch native application window
        import app
        print("Launching application window...")
        try:
            app.launch_native_window(httpd)
        finally:
            print("Application window closed. Shutting down server...")
            try:
                httpd.shutdown()
            except Exception:
                pass
            sys.exit(0)
