"""
ArduPilot DataFlash Log Parameter Report & Baseline Diff Generator
Extracts essential configured parameters, waypoints, hardware metadata, and
chronological parameter diffs against a selected baseline log, producing both
structured preview data and formal LaTeX PDF documents via MiKTeX pdflatex.
"""

import os
import re
import io
import sys
import math
import shutil
import datetime
import tempfile
import subprocess
from collections import OrderedDict

from pymavlink import mavutil
import organizer

# Thread-safe in-memory snapshot cache keyed by (normpath, mtime)
_SNAPSHOT_CACHE = {}

SERIAL_PROTOCOLS = {
    -1: "Disabled",
    1: "MAVLink1",
    2: "MAVLink2",
    3: "FrSky D",
    4: "FrSky SPort",
    5: "GPS",
    7: "Alexmos",
    8: "Gimbal",
    9: "Rangefinder",
    10: "FrSky Passthru",
    11: "Lidar360",
    13: "Beacon",
    14: "Volz",
    15: "SBus Servo",
    16: "ESC Telemetry",
    17: "Devo Tlm",
    18: "OpticalFlow",
    19: "Robotis",
    20: "NMEA Out",
    21: "WindVane",
    22: "SLCAN",
    23: "RCIN",
    24: "EFI",
    25: "LTM",
    26: "RunCam",
    27: "HoTT",
    28: "Scripting",
    29: "CRSF/ELRS",
    30: "Generator",
    31: "Winch",
    32: "MSP",
    33: "DJI FPV",
    34: "AirSpeed",
    35: "ADSB",
    36: "AHRS",
    37: "SmartAudio",
    38: "FETtec",
    39: "Torqeedo",
    40: "AIS",
    42: "MSP DisplayPort",
    43: "MAVLink HL",
    44: "IRC Tramp",
}

SERVO_FUNCTIONS = {
    0: "Disabled",
    1: "RCPassThru",
    2: "Flap",
    3: "FlapAuto",
    4: "Aileron",
    6: "Mount1Pan",
    7: "Mount1Tilt",
    8: "Mount1Roll",
    10: "CameraTrigger",
    16: "DiffSpoilerL1",
    17: "DiffSpoilerR1",
    18: "AileronInput",
    19: "Elevator",
    20: "ElevatorInput",
    21: "Rudder",
    24: "FlaperonLeft",
    25: "FlaperonRight",
    26: "GroundSteering",
    27: "Parachute",
    28: "Gripper",
    29: "LandingGear",
    30: "EngineRunEnable",
    31: "HeliRSC",
    32: "HeliTailRSC",
    33: "Motor1",
    34: "Motor2",
    35: "Motor3",
    36: "Motor4",
    37: "Motor5",
    38: "Motor6",
    39: "Motor7",
    40: "Motor8",
    70: "Throttle",
    73: "ThrottleLeft",
    74: "ThrottleRight",
    75: "TiltMotorsFront",
    76: "TiltMotorsRear",
    77: "ElevonLeft",
    78: "ElevonRight",
    79: "VTailLeft",
    80: "VTailRight",
    81: "BoostMotor",
    82: "Motor9",
    83: "Motor10",
    84: "Motor11",
    85: "Motor12",
    94: "Script1",
    95: "Script2",
    96: "Script3",
    97: "Script4",
    120: "NeoPixel1",
}
for _ch in range(1, 17):
    SERVO_FUNCTIONS[50 + _ch] = f"RCPassThru{_ch}"

PLANE_MODES = {
    0: "MANUAL", 1: "CIRCLE", 2: "STABILIZE", 3: "TRAINING", 4: "ACRO",
    5: "FBWA", 6: "FBWB", 7: "CRUISE", 8: "AUTOTUNE", 10: "AUTO",
    11: "RTL", 12: "LOITER", 13: "TAKEOFF", 14: "AVOID_ADSB", 15: "GUIDED",
    17: "QSTABILIZE", 18: "QHOVER", 19: "QLOITER", 20: "QLAND", 21: "QRTL",
    22: "QAUTOTUNE", 23: "QACRO", 24: "THERMAL", 25: "LOITER_ALT_QLAND",
}

COPTER_MODES = {
    0: "STABILIZE", 1: "ACRO", 2: "ALT_HOLD", 3: "AUTO", 4: "GUIDED",
    5: "LOITER", 6: "RTL", 7: "CIRCLE", 9: "LAND", 11: "DRIFT",
    13: "SPORT", 14: "FLIP", 15: "AUTOTUNE", 16: "POSHOLD", 17: "BRAKE",
    18: "THROW", 19: "AVOID_ADSB", 20: "GUIDED_NOGPS", 21: "SMART_RTL",
    22: "FLOWHOLD", 23: "FOLLOW", 24: "ZIGZAG", 25: "SYSTEMID",
}

RC_PROTOCOLS_MAP = {
    0: "None", 1: "All", 2: "PPM", 4: "IBUS", 8: "SBUS", 16: "SBUS_NI",
    32: "DSM", 64: "SUMD", 128: "SRXL", 256: "SRXL2", 512: "CRSF",
    1024: "ST24", 2048: "FPORT", 4096: "FPORT2", 8192: "FastSBUS",
}

RC_OPTIONS_MAP = {
    0: "DoNothing", 4: "CamTrigger", 24: "MissionReset", 29: "LandingGear",
    30: "LostSound", 31: "MotorEStop", 34: "Relay1", 41: "ArmDisarm",
    46: "RCOverride", 62: "CompassLearn", 64: "RevThrottle", 81: "Disarm",
    153: "Arm/Disarm", 154: "Arm/Disarm(Air)", 207: "FlapAuto",
    208: "FlapControl", 209: "FwdThrottle", 210: "Airbrake",
}


def _build_mav_cmd_names():
    names = {}
    try:
        enum_dict = mavutil.mavlink.enums.get("MAV_CMD", {})
        for cmd_id, entry in enum_dict.items():
            nm = getattr(entry, "name", "")
            if nm.startswith("MAV_CMD_"):
                nm = nm[len("MAV_CMD_"):]
            if nm:
                names[int(cmd_id)] = nm
    except Exception:
        pass
    names.setdefault(16, "NAV_WAYPOINT")
    names.setdefault(17, "NAV_LOITER_UNLIM")
    names.setdefault(18, "NAV_LOITER_TURNS")
    names.setdefault(19, "NAV_LOITER_TIME")
    names.setdefault(20, "NAV_RETURN_TO_LAUNCH")
    names.setdefault(21, "NAV_LAND")
    names.setdefault(22, "NAV_TAKEOFF")
    names.setdefault(84, "NAV_VTOL_TAKEOFF")
    names.setdefault(85, "NAV_VTOL_LAND")
    names.setdefault(177, "DO_JUMP")
    names.setdefault(178, "DO_CHANGE_SPEED")
    names.setdefault(183, "DO_SET_SERVO")
    names.setdefault(206, "DO_SET_CAM_TRIGG_DIST")
    return names


MAV_CMD_NAMES = _build_mav_cmd_names()


def _fmt_num(val):
    if val is None:
        return "--"
    try:
        fv = float(val)
        if math.isnan(fv) or math.isinf(fv):
            return "--"
        if abs(fv - round(fv)) < 1e-7:
            return str(int(round(fv)))
        s = f"{fv:.6f}".rstrip("0").rstrip(".")
        return s if s != "-0" else "0"
    except (TypeError, ValueError):
        return str(val)


def _num_val(val):
    try:
        fv = float(val)
        if math.isnan(fv) or math.isinf(fv):
            return 0.0
        return fv
    except (TypeError, ValueError):
        return None


def _latex_escape_prose(text):
    """Escapes special characters for standard LaTeX prose/headings."""
    if text is None:
        return ""
    s = str(text)
    repl = [
        ("\\", r"\textbackslash{}"),
        ("&", r"\&"),
        ("%", r"\%"),
        ("$", r"\$"),
        ("#", r"\#"),
        ("_", r"\_"),
        ("{", r"\{"),
        ("}", r"\}"),
        ("~", r"\textasciitilde{}"),
        ("^", r"\textasciicircum{}"),
    ]
    for a, b in repl:
        s = s.replace(a, b)
    return s


def _latex_escape_verbatim_text(text):
    """Escapes commandchars (\\, {, }) inside Verbatim commandchars=\\\\\\{\\}."""
    if text is None:
        return ""
    s = str(text)
    s = s.replace("\\", "\x00BSLASH\x00")
    s = s.replace("{", r"\{")
    s = s.replace("}", r"\}")
    s = s.replace("\x00BSLASH\x00", r"\textbackslash{}")
    return s


def _render_kv_tokens_latex(tokens):
    """Builds a Verbatim line from [(param_or_None, text_str), ...] safely."""
    out = []
    for p_name, text_part in tokens:
        if p_name:
            safe_p = _latex_escape_verbatim_text(p_name)
            safe_t = _latex_escape_verbatim_text(text_part)
            out.append(f"\\textbf{{{safe_p}}}{safe_t}")
        else:
            out.append(_latex_escape_verbatim_text(text_part))
    return "".join(out)


def _render_kv_tokens_html(tokens):
    """Builds a safe HTML preview line from [(param_or_None, text_str), ...]."""
    def _esc(s):
        return (
            str(s)
            .replace("&", "&amp;")
            .replace("<", "&lt;")
            .replace(">", "&gt;")
        )
    out = []
    for p_name, text_part in tokens:
        if p_name:
            out.append(f"<strong>{_esc(p_name)}</strong>{_esc(text_part)}")
        else:
            out.append(_esc(text_part))
    return "".join(out)


def _servo_fn_name(fn_num):
    try:
        i = int(round(float(fn_num)))
        return SERVO_FUNCTIONS.get(i, f"Func{i}")
    except Exception:
        return str(fn_num)


def _serial_proto_name(proto_num):
    try:
        i = int(round(float(proto_num)))
        return SERIAL_PROTOCOLS.get(i, f"Proto{i}")
    except Exception:
        return str(proto_num)


def _mode_name(mode_num, is_copter=False):
    try:
        i = int(round(float(mode_num)))
        table = COPTER_MODES if is_copter else PLANE_MODES
        return table.get(i, f"MODE{i}")
    except Exception:
        return str(mode_num)


def _rc_proto_desc(bitmask):
    try:
        m = int(round(float(bitmask)))
    except Exception:
        return str(bitmask)
    if m == 0:
        return "None"
    if m == 1:
        return "All"
    parts = [name for bit, name in RC_PROTOCOLS_MAP.items() if bit > 1 and (m & bit)]
    return "+".join(parts) if parts else f"Mask({m})"


def _rc_option_desc(opt_num):
    try:
        i = int(round(float(opt_num)))
        return RC_OPTIONS_MAP.get(i, f"Opt{i}")
    except Exception:
        return str(opt_num)


def extract_log_config_snapshot(file_path):
    """
    Fast scan of PARM, VER, MSG, CMD, initial BAT, and GPS home from a .bin log.
    Preserves initial, final, and firmware default values for every parameter.
    """
    if not file_path or not os.path.exists(file_path):
        raise FileNotFoundError(f"Flight log not found: {file_path}")

    norm_path = os.path.normpath(file_path)
    mtime = os.path.getmtime(norm_path)
    cache_key = (norm_path, round(mtime, 3))
    if cache_key in _SNAPSHOT_CACHE:
        return _SNAPSHOT_CACHE[cache_key]

    old_stderr = sys.stderr
    sys.stderr = io.StringIO()
    try:
        mlog = mavutil.mavlink_connection(norm_path, robust_parsing=False, notimestamps=True)
    finally:
        sys.stderr = old_stderr

    params = OrderedDict()  # name -> {'initial': val, 'final': val, 'default': def_val}
    cmds_by_seq = {}
    firmware = "ArduPlane"
    chibios = ""
    board = "Autopilot Board"
    param_space = ""
    gps_msg = ""
    rc_proto_msg = ""
    saw_chibios = False
    boot_msgs = []
    init_volt = None
    home_lat = None
    home_lng = None
    home_alt = None
    max_gps_alt = None
    gps_epoch_dt = None
    gps_epoch = datetime.datetime(1980, 1, 6)
    first_press = None
    last_press = None
    baro_temps = []
    arsp_temps = []
    imu_temps = []
    max_time_s = 0.0

    target_types = ["PARM", "VER", "MSG", "CMD", "BAT", "GPS", "BARO", "ARSP", "IMU"]

    old_stderr = sys.stderr
    sys.stderr = io.StringIO()
    try:
        while True:
            try:
                m = mlog.recv_match(type=target_types, blocking=False)
            except Exception:
                break
            if m is None:
                break

            mtype = m.get_type()
            t_us = getattr(m, "TimeUS", None)
            if t_us is not None:
                t_s = t_us / 1e6
                if t_s > max_time_s:
                    max_time_s = t_s

            if mtype == "PARM":
                pname = str(getattr(m, "Name", "") or "").strip()
                pval = getattr(m, "Value", None)
                pdef = getattr(m, "Default", None)
                if pname and pval is not None:
                    nv = _num_val(pval)
                    nd = _num_val(pdef) if pdef is not None else None
                    val_store = nv if nv is not None else pval
                    if pname not in params:
                        params[pname] = {
                            "initial": val_store,
                            "final": val_store,
                            "default": nd,
                        }
                    else:
                        params[pname]["final"] = val_store
                        if params[pname]["default"] is None and nd is not None:
                            params[pname]["default"] = nd

            elif mtype == "VER":
                fws = str(getattr(m, "FWS", "") or "").strip()
                if fws:
                    firmware = fws

            elif mtype == "MSG":
                txt = str(getattr(m, "Message", "") or "").strip()
                if not txt:
                    continue
                if len(boot_msgs) < 40:
                    boot_msgs.append(txt)
                if ("ArduPlane" in txt or "ArduCopter" in txt or "ArduRover" in txt) and "(" in txt:
                    firmware = txt
                elif "ChibiOS:" in txt:
                    chibios = txt.split("ChibiOS:", 1)[1].strip().split()[0]
                    saw_chibios = True
                elif saw_chibios:
                    toks = txt.split()
                    if toks:
                        board = toks[0]
                    saw_chibios = False
                elif any(b in txt for b in ["Cube", "Matek", "Speedy", "Pixhawk", "Kakute", "Holybro", "SITL"]):
                    toks = txt.split()
                    if toks and board == "Autopilot Board":
                        board = toks[0]
                if "Param space used:" in txt:
                    param_space = txt.split("Param space used:", 1)[1].strip()
                elif "RC Protocol:" in txt:
                    rc_proto_msg = txt.split("RC Protocol:", 1)[1].strip()
                elif "u-blox" in txt.lower() or "gps " in txt.lower():
                    if not gps_msg:
                        gps_msg = txt

            elif mtype == "CMD":
                c_num = getattr(m, "CNum", None)
                if c_num is not None:
                    c_id = int(getattr(m, "CId", 16))
                    cmds_by_seq[int(c_num)] = {
                        "seq": int(c_num),
                        "id": c_id,
                        "name": MAV_CMD_NAMES.get(c_id, f"CMD_{c_id}"),
                        "frame": int(getattr(m, "Frame", 3)),
                        "lat": float(getattr(m, "Lat", 0.0) or 0.0),
                        "lng": float(getattr(m, "Lng", 0.0) or 0.0),
                        "alt": float(getattr(m, "Alt", 0.0) or 0.0),
                        "prm1": float(getattr(m, "Prm1", 0.0) or 0.0),
                        "prm2": float(getattr(m, "Prm2", 0.0) or 0.0),
                        "prm3": float(getattr(m, "Prm3", 0.0) or 0.0),
                        "prm4": float(getattr(m, "Prm4", 0.0) or 0.0),
                    }

            elif mtype == "BAT":
                if init_volt is None:
                    v = getattr(m, "Volt", None)
                    if v is not None and 2.0 < float(v) < 100.0:
                        init_volt = round(float(v), 2)

            elif mtype == "GPS":
                st = getattr(m, "Status", 0)
                if st >= 3:
                    lat = float(getattr(m, "Lat", 0.0) or 0.0)
                    lng = float(getattr(m, "Lng", 0.0) or 0.0)
                    alt = float(getattr(m, "Alt", 0.0) or 0.0)
                    if abs(lat) > 90:
                        lat *= 1e-7
                    if abs(lng) > 180:
                        lng *= 1e-7
                    if home_lat is None and (abs(lat) > 0.001 or abs(lng) > 0.001):
                        home_lat = lat
                        home_lng = lng
                        home_alt = alt
                    if (abs(lat) > 0.001 or abs(lng) > 0.001) and (max_gps_alt is None or alt > max_gps_alt):
                        max_gps_alt = alt
                    gwk = getattr(m, "GWk", 0)
                    gms = getattr(m, "GMS", 0)
                    if gps_epoch_dt is None and gwk > 1500:
                        gps_epoch_dt = gps_epoch + datetime.timedelta(weeks=gwk, milliseconds=gms)

            elif mtype == "BARO":
                p = getattr(m, "Press", None)
                if p is not None and p > 50000:
                    if first_press is None:
                        first_press = float(p)
                    last_press = float(p)
                bt = getattr(m, "Temp", None)
                if bt is not None:
                    try:
                        btf = float(bt)
                        if -50.0 <= btf <= 120.0:
                            baro_temps.append(btf)
                    except Exception:
                        pass

            elif mtype == "ARSP":
                at = getattr(m, "Temp", None)
                if at is not None:
                    try:
                        atf = float(at)
                        if -50.0 <= atf <= 120.0:
                            arsp_temps.append(atf)
                    except Exception:
                        pass

            elif mtype == "IMU":
                inst = getattr(m, "I", 0)
                if inst in (0, None):
                    it = getattr(m, "T", None)
                    if it is not None:
                        try:
                            itf = float(it)
                            if -50.0 <= itf <= 120.0:
                                imu_temps.append(itf)
                        except Exception:
                            pass
    finally:
        try:
            mlog.close()
        except Exception:
            pass
        sys.stderr = old_stderr

    fallback_dt = organizer.get_true_log_date(norm_path)
    final_dt = gps_epoch_dt if gps_epoch_dt is not None else fallback_dt

    # Detect firmware family (ArduPlane vs ArduCopter)
    fw_family = "ARDUPILOT"
    is_copter = False
    if "ArduPlane" in firmware or "Q_ENABLE" in params or "PTCH2SRV_TCONST" in params:
        fw_family = "ARDUPLANE"
    elif "ArduCopter" in firmware or "ATC_RAT_RLL_P" in params:
        fw_family = "ARDUCOPTER"
        is_copter = True

    non_default_names = []
    in_flight_changed = []
    for p_name, info in params.items():
        v0 = info["initial"]
        v1 = info["final"]
        vd = info["default"]
        if vd is not None and isinstance(v1, (int, float)):
            if abs(float(v1) - float(vd)) > 1e-6:
                non_default_names.append(p_name)
        if isinstance(v0, (int, float)) and isinstance(v1, (int, float)):
            if abs(float(v1) - float(v0)) > 1e-6:
                in_flight_changed.append(p_name)

    snapshot = {
        "filepath": norm_path,
        "filename": os.path.basename(norm_path),
        "date_str": final_dt.strftime("%Y-%m-%d %H:%M:%S UTC"),
        "date_iso": final_dt.isoformat(),
        "firmware": firmware,
        "fw_family": fw_family,
        "is_copter": is_copter,
        "chibios": chibios or "N/A",
        "board": board,
        "param_space": param_space or "N/A",
        "gps_msg": gps_msg,
        "rc_proto_msg": rc_proto_msg,
        "init_volt": init_volt,
        "home": {
            "lat": round(home_lat, 7) if home_lat is not None else None,
            "lng": round(home_lng, 7) if home_lng is not None else None,
            "alt": round(home_alt, 1) if home_alt is not None else None,
            "max_amsl": round(max_gps_alt, 1) if max_gps_alt is not None else None,
        },
        "first_press": round(first_press, 1) if first_press is not None else None,
        "last_press": round(last_press, 1) if last_press is not None else None,
        "baro_temp_mean": round(sum(baro_temps) / len(baro_temps), 1) if baro_temps else None,
        "arsp_temp_mean": round(sum(arsp_temps) / len(arsp_temps), 1) if arsp_temps else None,
        "imu_temp_mean": round(sum(imu_temps) / len(imu_temps), 1) if imu_temps else None,
        "duration_s": round(max_time_s, 1),
        "params": params,
        "total_params": len(params),
        "non_default_names": non_default_names,
        "non_default_count": len(non_default_names),
        "in_flight_changed": in_flight_changed,
        "waypoints": [cmds_by_seq[k] for k in sorted(cmds_by_seq.keys())],
    }

    if len(_SNAPSHOT_CACHE) > 24:
        # Evict oldest entry
        first_k = next(iter(_SNAPSHOT_CACHE))
        del _SNAPSHOT_CACHE[first_k]
    _SNAPSHOT_CACHE[cache_key] = snapshot
    return snapshot


_EXCLUDED_DIFF_RE = re.compile(
    r"^(?:"
    r"INS_(?:GYR\d*OFFS|GYROFFS|ACC\d*OFFS|ACCOFFS|ACC\d*SCAL|ACCSCAL)_[XYZ]"
    r"|COMPASS_(?:OFS\d*|DIA\d*|ODI\d*|MOT\d*|SCALE\d*)(?:_[XYZ])?"
    r")$"
)


def _is_excluded_diff_param(name):
    """Excludes IMU and Compass calibration offsets from baseline comparison."""
    return bool(_EXCLUDED_DIFF_RE.match(name or ""))


def compute_param_diff(curr_snap, prev_snap):
    """
    Compares configuration, tuning, trim, and STAT_* parameters between
    curr_snap and prev_snap, excluding IMU and Compass calibration offsets.
    """
    if not prev_snap:
        return None

    cp = curr_snap["params"]
    pp = prev_snap["params"]

    changed = []
    added = []
    removed = []

    all_keys = sorted(set(cp.keys()) | set(pp.keys()))
    for k in all_keys:
        if _is_excluded_diff_param(k):
            continue
        in_c = k in cp
        in_p = k in pp
        if in_c and in_p:
            vc = cp[k]["final"]
            vp = pp[k]["final"]
            if isinstance(vc, (int, float)) and isinstance(vp, (int, float)):
                diff_num = float(vc) - float(vp)
                if abs(diff_num) > 1e-6:
                    sign = "+" if diff_num > 0 else ""
                    delta_str = f"{sign}{_fmt_num(diff_num)}"
                    changed.append({
                        "name": k,
                        "prev": _fmt_num(vp),
                        "curr": _fmt_num(vc),
                        "delta": delta_str,
                        "is_stat": k.startswith("STAT_"),
                    })
            elif str(vc) != str(vp):
                changed.append({
                    "name": k,
                    "prev": str(vp),
                    "curr": str(vc),
                    "delta": "changed",
                    "is_stat": k.startswith("STAT_"),
                })
        elif in_c and not in_p:
            added.append({
                "name": k,
                "curr": _fmt_num(cp[k]["final"]),
            })
        elif in_p and not in_c:
            removed.append({
                "name": k,
                "prev": _fmt_num(pp[k]["final"]),
            })

    return {
        "prev_filename": prev_snap["filename"],
        "prev_filepath": prev_snap["filepath"],
        "prev_date_str": prev_snap["date_str"],
        "prev_board": prev_snap["board"],
        "prev_firmware": prev_snap["firmware"],
        "changed_count": len(changed),
        "added_count": len(added),
        "removed_count": len(removed),
        "changed": changed,
        "added": added,
        "removed": removed,
    }


def _pval(snap, name, which="final"):
    info = snap["params"].get(name)
    if not info:
        return None
    return info.get(which)


def _is_non_def(snap, name):
    info = snap["params"].get(name)
    if not info:
        return False
    vd = info.get("default")
    v1 = info.get("final")
    if vd is None or v1 is None:
        return False
    try:
        return abs(float(v1) - float(vd)) > 1e-6
    except Exception:
        return False


def _format_kv_grid(snap, names, cols=2, label_width=18, val_width=15, mark_used=None, suffix_map=None, max_line_len=82):
    """Formats parameters into clean, spacious, evenly aligned fixed-width columns."""
    present = [n for n in names if n in snap["params"]]
    if not present:
        return []
    if mark_used is not None:
        mark_used.update(present)

    suffix_map = suffix_map or {}
    # Force clean 2-column spacious layout for readability unless explicitly 1 col
    eff_cols = 1 if cols == 1 else 2
    eff_label = max(label_width, 18)
    eff_val = max(val_width, 16)

    entries = []
    for p in present:
        val_str = _fmt_num(_pval(snap, p))
        if p in suffix_map and suffix_map[p]:
            val_str = f"{val_str} {suffix_map[p]}"
        pad_p = max(1, eff_label - len(p))
        eq_part = f"{' ' * pad_p}= {val_str}"
        pad_v = max(4, eff_val - len(val_str))
        entries.append((p, eq_part, " " * pad_v))

    lines = []
    cur_tokens = []
    cur_len = 0
    for idx, (p, eq_part, gap_str) in enumerate(entries):
        item_len = len(p) + len(eq_part)
        gap_needed = len(cur_tokens[-1][2]) if cur_tokens else 0
        if cur_tokens and (len(cur_tokens) >= eff_cols or (cur_len + gap_needed + item_len) > max_line_len):
            flushed = []
            for j, (tp, teq, tgap) in enumerate(cur_tokens):
                flushed.append((tp, teq + (tgap if j < len(cur_tokens) - 1 else "")))
            lines.append(flushed)
            cur_tokens = [(p, eq_part, gap_str)]
            cur_len = item_len
        else:
            cur_tokens.append((p, eq_part, gap_str))
            cur_len += gap_needed + item_len

    if cur_tokens:
        flushed = []
        for j, (tp, teq, tgap) in enumerate(cur_tokens):
            flushed.append((tp, teq + (tgap if j < len(cur_tokens) - 1 else "")))
        lines.append(flushed)
    return lines


def _summarize_airframe(snap):
    """Summarizes active airframe surface layout directly from SERVOx_FUNCTION."""
    groups = OrderedDict()
    for ch in range(1, 17):
        fn = _pval(snap, f"SERVO{ch}_FUNCTION")
        if fn is None:
            continue
        fni = int(round(float(fn)))
        if fni == 0:
            continue
        fname = _servo_fn_name(fni)
        groups.setdefault(fname, []).append(str(ch))
    if not groups:
        return "No active servo outputs assigned"
    parts = []
    for fname, chs in groups.items():
        if len(chs) == 1:
            parts.append(f"{fname} (CH{chs[0]})")
        else:
            parts.append(f"{fname} (CH{'/'.join(chs)})")
    return ", ".join(parts[:6]) + (f" (+{len(parts)-6} more)" if len(parts) > 6 else "")


def build_report_structure(curr_path, prev_path=None, flight_meta=None, prev_meta=None, report_mode="detailed", batt_override=None):
    """
    Constructs structured report sections from the active DataFlash log and
    optionally compares all parameters against prev_path.
    """
    mode = "pilot" if str(report_mode or "").lower() == "pilot" else "detailed"
    curr = extract_log_config_snapshot(curr_path)
    prev = extract_log_config_snapshot(prev_path) if (mode == "detailed" and prev_path and os.path.exists(prev_path)) else None
    diff = compute_param_diff(curr, prev) if prev else None

    # Enrich telemetry/weather metadata from parser summary if missing (e.g. uploaded standalone logs)
    meta_eff = dict(flight_meta or {})
    if meta_eff.get("density_alt_m") is None or meta_eff.get("flight_dist_km") is None or meta_eff.get("wind_spd_ms") is None:
        try:
            import parser as _parser_mod
            parsed_sum = _parser_mod.extract_flight_atis_summary(curr_path)
            if isinstance(parsed_sum, dict):
                for k_sum, v_sum in parsed_sum.items():
                    if k_sum not in meta_eff or meta_eff[k_sum] is None:
                        meta_eff[k_sum] = v_sum
        except Exception:
            pass
    if not meta_eff.get("notes"):
        try:
            import parser as _parser_mod
            meta_eff["notes"] = _parser_mod.get_flight_notes_for_path(curr_path)
        except Exception:
            pass

    used_params = set()
    sections = []

    def _fmt_viewer_battery(raw_val):
        s = str(raw_val or "").strip()
        if not s:
            return ""
        if re.fullmatch(r"\d+(?:\.\d+)?", s):
            return f"{s} mAh"
        return re.sub(r"\bmah\b", "mAh", s, flags=re.IGNORECASE)

    # Prefer explicit Log Viewer battery override or Logbook battery spec over .bin PARM BATT_CAPACITY
    viewer_batt_str = _fmt_viewer_battery(batt_override) or _fmt_viewer_battery(meta_eff.get("battery"))

    # ------------------------------------------------------------------
    # SECTION 1: AIRCRAFT & LOG SUMMARY
    # ------------------------------------------------------------------
    sec1_lines = []
    bird_lbl = meta_eff.get("bird_name") or ""
    auw_lbl = meta_eff.get("weight") or ""
    flt_str = meta_eff.get("flt_str") or ""
    met_str = meta_eff.get("met_str") or ""

    q_en = _pval(curr, "Q_ENABLE")
    used_params.add("Q_ENABLE") if "Q_ENABLE" in curr["params"] else None
    frame_desc = "QuadPlane VTOL (Q_ENABLE=1)" if q_en and int(round(q_en)) == 1 else (
        "Multicopter" if curr["is_copter"] else "Fixed-Wing (Q_ENABLE=0)"
    )

    sec1_lines.append([(None, f"Firmware  : {curr['firmware']} | ChibiOS: {curr['chibios']}")])
    meta_line = f"Airframe  : {bird_lbl or curr['board']}"
    if auw_lbl:
        meta_line += f" | AUW: {auw_lbl}"
    sec1_lines.append([(None, meta_line)])

    # Flight time & distance flown
    dist_km = meta_eff.get("flight_dist_km")
    dist_str = f"{float(dist_km):.2f} km" if isinstance(dist_km, (int, float)) else "N/A"
    flt_disp = flt_str or f"{int(curr['duration_s'] // 60):02d}m {int(curr['duration_s'] % 60):02d}s"
    flt_line = f"Flight    : Flight Time {flt_disp} | Distance Flown {dist_str}"
    if met_str:
        flt_line += f" | Power-On {met_str}"
    sec1_lines.append([(None, flt_line)])

    sec1_lines.append([
        (None, f"Board/HW  : {curr['board']} (Param space: {curr['param_space']} | {frame_desc})")
    ])
    out_summary = _summarize_airframe(curr)
    if len(out_summary) > 74 and ", " in out_summary:
        # Wrap neatly at comma boundary
        chunks = out_summary.split(", ")
        line1 = []
        line2 = []
        cur_w = 0
        for ch_s in chunks:
            if cur_w + len(ch_s) <= 72 or not line1:
                line1.append(ch_s)
                cur_w += len(ch_s) + 2
            else:
                line2.append(ch_s)
        sec1_lines.append([(None, f"Outputs   : {', '.join(line1)}")])
        if line2:
            sec1_lines.append([(None, f"            {', '.join(line2)}")])
    else:
        sec1_lines.append([(None, f"Outputs   : {out_summary}")])

    # Payload line
    payload_toks = [(None, "Payload   : ")]
    p_items = []
    payload_chk = ("RNGFND1_TYPE",) if mode == "pilot" else ("MNT1_TYPE", "CAM1_TYPE", "RNGFND1_TYPE")
    for pn in payload_chk:
        if pn in curr["params"] and _pval(curr, pn) != 0:
            used_params.add(pn)
            p_items.append((pn, f"={_fmt_num(_pval(curr, pn))}"))
    if p_items:
        for idx, it in enumerate(p_items):
            if idx > 0:
                payload_toks.append((None, ", "))
            payload_toks.append(it)
    else:
        payload_toks.append((None, "None configured (RNGFND1=0)" if mode == "pilot" else "None configured (MNT1/CAM1/RNGFND1=0)"))
    sec1_lines.append(payload_toks)

    # GPS / RC line
    gps_part = curr["gps_msg"] if curr["gps_msg"] else (
        f"GPS1_TYPE={_fmt_num(_pval(curr, 'GPS1_TYPE'))}" if "GPS1_TYPE" in curr["params"] else "GPS N/A"
    )
    rc_proto_val = _pval(curr, "RC_PROTOCOLS")
    rc_desc = _rc_proto_desc(rc_proto_val) if rc_proto_val is not None else (curr["rc_proto_msg"] or "Default")
    sec1_lines.append([
        (None, f"GPS / RC  : {gps_part[:42]} | "),
        ("RC_PROTOCOLS", f"={_fmt_num(rc_proto_val)} ({rc_desc})") if rc_proto_val is not None else (None, rc_desc),
    ])

    # Battery line (strictly uses Log Viewer configured mAh when set)
    batt_parts = []
    if curr["init_volt"] is not None:
        batt_parts.append((None, f"{curr['init_volt']:.2f} V initial"))
    if viewer_batt_str:
        used_params.add("BATT_CAPACITY")
        batt_parts.append((None, f"Pack: {viewer_batt_str}"))
    elif "BATT_CAPACITY" in curr["params"]:
        used_params.add("BATT_CAPACITY")
        batt_parts.append(("BATT_CAPACITY", f"={_fmt_num(_pval(curr, 'BATT_CAPACITY'))} mAh"))
    if "BATT_LOW_VOLT" in curr["params"]:
        used_params.add("BATT_LOW_VOLT")
        batt_parts.append(("BATT_LOW_VOLT", f"={_fmt_num(_pval(curr, 'BATT_LOW_VOLT'))} V"))
    batt_line = [(None, "Battery   : ")]
    for idx, bt in enumerate(batt_parts):
        if idx > 0:
            batt_line.append((None, " | "))
        batt_line.append(bt)
    sec1_lines.append(batt_line)

    # Field Elevation, Density Altitude, Temperatures & Average Wind
    h = curr["home"]
    elev_m = meta_eff.get("elev_m") if isinstance(meta_eff.get("elev_m"), (int, float)) else h["alt"]
    elev_ft = meta_eff.get("elev_ft") if isinstance(meta_eff.get("elev_ft"), (int, float)) else (round(elev_m * 3.28084) if elev_m is not None else None)
    da_m = meta_eff.get("density_alt_m")
    da_ft = meta_eff.get("density_alt_ft") if isinstance(meta_eff.get("density_alt_ft"), (int, float)) else (round(da_m * 3.28084) if isinstance(da_m, (int, float)) else None)

    elev_str = f"{elev_m:.0f} m ({elev_ft} ft) AMSL" if elev_m is not None else "N/A"
    max_amsl_m = h.get("max_amsl")
    max_amsl_part = f" | Max AMSL {max_amsl_m:.0f} m ({round(max_amsl_m * 3.28084)} ft)" if isinstance(max_amsl_m, (int, float)) else ""
    da_str = f"{da_m:.0f} m ({da_ft} ft)" if isinstance(da_m, (int, float)) else "N/A"
    sec1_lines.append([(None, f"Field/Env : Field Elev {elev_str}{max_amsl_part} | Density Alt {da_str}")])

    temp_parts = []
    if curr.get("baro_temp_mean") is not None:
        temp_parts.append(f"Baro Avg {curr['baro_temp_mean']:+.1f} C")
    if curr.get("arsp_temp_mean") is not None:
        temp_parts.append(f"Airspeed Avg {curr['arsp_temp_mean']:+.1f} C")
    if curr.get("imu_temp_mean") is not None:
        temp_parts.append(f"IMU Avg {curr['imu_temp_mean']:+.1f} C")
    if temp_parts:
        sec1_lines.append([(None, f"Temps     : {' | '.join(temp_parts)}")])

    w_spd = meta_eff.get("wind_spd_ms")
    w_dir = meta_eff.get("wind_dir_deg")
    if isinstance(w_spd, (int, float)) and isinstance(w_dir, (int, float)):
        cards = ["N", "NNE", "NE", "ENE", "E", "ESE", "SE", "SSE", "S", "SSW", "SW", "WSW", "W", "WNW", "NW", "NNW"]
        deg_i = int(round(w_dir)) % 360
        card_s = cards[int(round(deg_i / 22.5)) % 16]
        sec1_lines.append([(None, f"Wind Avg  : {deg_i:03d} deg ({card_s}) @ {float(w_spd):.1f} m/s")])
    elif isinstance(w_spd, (int, float)):
        sec1_lines.append([(None, f"Wind Avg  : {float(w_spd):.1f} m/s")])

    home_str = f"{h['lat']:.7f}, {h['lng']:.7f}" if h["lat"] is not None else "No 3D GPS Home"
    mis_tot = _pval(curr, "MIS_TOTAL")
    used_params.add("MIS_TOTAL") if "MIS_TOTAL" in curr["params"] else None
    sec1_lines.append([
        (None, f"Home/Plan : {home_str} | "),
        ("MIS_TOTAL", f"={_fmt_num(mis_tot)}"),
    ])

    sec1_lines.append([(None, "")])
    stat_grid = _format_kv_grid(
        curr,
        ["STAT_BOOTCNT", "STAT_FLTCNT", "STAT_FLTTIME", "STAT_RUNTIME", "STAT_DISTFLWN", "STAT_RESET"],
        cols=3, label_width=14, val_width=10, mark_used=used_params
    )
    sec1_lines.extend(stat_grid)

    sections.append({
        "num": 1,
        "id": "sec-summary",
        "title": f"AIRCRAFT & LOG SUMMARY ({curr['filename'].upper()})",
        "subtitle": (
            f"Extracted from DataFlash log ({curr['date_str']}). "
            f"{curr['non_default_count']} non-default / calibrated parameters out of {curr['total_params']} total logged parameters."
        ),
        "lines": sec1_lines,
    })

    # ------------------------------------------------------------------
    # SECTION 2: SENSORS (INS, BARO, ARSPD, COMPASS, AHRS, GPS)
    # ------------------------------------------------------------------
    sec2_lines = []
    sec2_lines.append([(None, "--- IMU / AHRS / Level Trim ---")])
    ins_names = [
        "INS_GYR_ID", "INS_ACC_ID", "INS_GYRO_FILTER", "INS_ACCEL_FILTER",
        "INS_GYR2_ID", "INS_ACC2_ID",
        "AHRS_TRIM_X", "AHRS_TRIM_Y", "AHRS_TRIM_Z",
        "AHRS_ORIENTATION", "AHRS_EKF_TYPE",
    ]
    ins_present = [p for p in ins_names if p in curr["params"] and (_is_non_def(curr, p) or p in ("INS_GYR_ID", "INS_ACC_ID", "INS_GYRO_FILTER", "INS_ACCEL_FILTER", "AHRS_TRIM_X", "AHRS_TRIM_Y", "AHRS_EKF_TYPE"))]
    sec2_lines.extend(_format_kv_grid(curr, ins_present, cols=3, label_width=16, val_width=11, mark_used=used_params))

    # Notch filter if enabled
    if _pval(curr, "INS_HNTCH_ENABLE"):
        hntch_names = sorted(k for k in curr["params"] if k.startswith("INS_HNTCH_") or k.startswith("INS_HNTC2_"))
        hntch_names = [k for k in hntch_names if _is_non_def(curr, k) or k == "INS_HNTCH_ENABLE"]
        if hntch_names:
            sec2_lines.append([(None, "--- Harmonic Notch Filter ---")])
            sec2_lines.extend(_format_kv_grid(curr, hntch_names, cols=3, label_width=17, val_width=10, mark_used=used_params))

    sec2_lines.append([(None, "")])
    sec2_lines.append([(None, "--- Barometer & Airspeed ---")])
    baro_arsp_names = [
        "BARO1_DEVID", "BARO1_GND_PRESS", "BARO_PROBE_EXT",
        "ARSPD_TYPE", "ARSPD_USE", "ARSPD_DEVID", "ARSPD_BUS", "ARSPD_PIN",
        "ARSPD_OPTIONS", "ARSPD_RATIO", "ARSPD_OFFSET",
        "AIRSPEED_CRUISE", "AIRSPEED_MIN", "AIRSPEED_MAX", "AIRSPEED_STALL",
    ]
    baro_present = [p for p in baro_arsp_names if p in curr["params"]]
    sec2_lines.extend(_format_kv_grid(curr, baro_present, cols=3, label_width=16, val_width=11, mark_used=used_params))
    if "ARSPD_OFFSET" in curr["params"]:
        a0 = _pval(curr, "ARSPD_OFFSET", "initial")
        a1 = _pval(curr, "ARSPD_OFFSET", "final")
        if abs(float(a1) - float(a0)) > 1e-5:
            sec2_lines.append([(None, f"  Note: ARSPD_OFFSET updated in log: {_fmt_num(a0)} -> {_fmt_num(a1)}")])

    sec2_lines.append([(None, "")])
    sec2_lines.append([(None, "--- Compass & GPS ---")])
    comp_gps_names = [
        "GPS1_TYPE", "GPS_AUTO_SWITCH", "GPS_GNSS_MODE", "GPS_POS1_X", "GPS_POS1_Y", "GPS_POS1_Z",
        "COMPASS_ENABLE", "COMPASS_USE", "COMPASS_USE2", "COMPASS_USE3",
        "COMPASS_DEV_ID", "COMPASS_PRIO1_ID", "COMPASS_EXTERNAL", "COMPASS_ORIENT",
        "COMPASS_DEV_ID2", "COMPASS_EXTERN2", "COMPASS_ORIENT2",
    ]
    comp_present = [p for p in comp_gps_names if p in curr["params"] and (_is_non_def(curr, p) or p in ("GPS1_TYPE", "GPS_AUTO_SWITCH", "COMPASS_DEV_ID", "COMPASS_PRIO1_ID", "COMPASS_EXTERNAL", "COMPASS_ORIENT", "COMPASS_USE2"))]
    sec2_lines.extend(_format_kv_grid(curr, comp_present, cols=3, label_width=16, val_width=11, mark_used=used_params))

    sections.append({
        "num": 2,
        "id": "sec-sensors",
        "title": "SENSORS (INS, BARO, ARSPD, COMPASS, AHRS, GPS)",
        "subtitle": "Hardware IDs, sensor filter frequencies, level trim, and navigation sensor configuration (offsets omitted).",
        "lines": sec2_lines,
    })

    # ------------------------------------------------------------------
    # SECTION 3: SERIAL PORTS, MAVLINK STREAMS, PAYLOAD & LOGGING
    # ------------------------------------------------------------------
    sec3_lines = [
        [(None, "Port     | Protocol | Baud | Role (* = modified from firmware default)")],
        [(None, "---------+----------+------+-------------------------------------------------")],
    ]
    for idx in range(0, 10):
        p_key = f"SERIAL{idx}_PROTOCOL"
        b_key = f"SERIAL{idx}_BAUD"
        if p_key not in curr["params"] and b_key not in curr["params"]:
            continue
        if p_key in curr["params"]:
            used_params.add(p_key)
        if b_key in curr["params"]:
            used_params.add(b_key)
        pv = _pval(curr, p_key)
        bv = _pval(curr, b_key)
        p_mod = "*" if _is_non_def(curr, p_key) else " "
        b_mod = "*" if _is_non_def(curr, b_key) else " "
        pv_str = f"{_fmt_num(pv)}{p_mod}".rjust(4)
        bv_str = f"{_fmt_num(bv)}{b_mod}".rjust(4)
        role = _serial_proto_name(pv) if pv is not None else "Unknown"
        if idx == 0 and pv == 2:
            role = "USB Console / MAVLink2"
        sec3_lines.append([(f"SERIAL{idx}", f"  | {pv_str}     | {bv_str} | {role}")])

    if mode != "pilot":
        sec3_lines.append([(None, "")])
        sec3_lines.append([(None, "--- Mount, Camera, Logging & Telemetry Stream Rates ---")])
        misc_io_names = [
            "MNT1_TYPE", "MNT1_RC_RATE", "CAM1_TYPE", "CAM1_OPTIONS",
            "LOG_BACKEND_TYPE", "LOG_DISARMED", "LOG_BITMASK", "RSSI_TYPE", "RSSI_ANA_PIN",
        ]
        misc_io_present = [p for p in misc_io_names if p in curr["params"] and (_is_non_def(curr, p) or p in ("LOG_BACKEND_TYPE", "LOG_DISARMED", "MNT1_TYPE", "CAM1_TYPE", "RSSI_TYPE"))]
        sec3_lines.extend(_format_kv_grid(curr, misc_io_present, cols=3, label_width=17, val_width=10, mark_used=used_params))

        stream_names = sorted(
            k for k in curr["params"]
            if (k.startswith("MAV1_") or k.startswith("MAV2_") or k.startswith("SR0_") or k.startswith("SR1_") or k.startswith("SR2_"))
            and _is_non_def(curr, k)
        )
        if stream_names:
            sec3_lines.extend(_format_kv_grid(curr, stream_names, cols=3, label_width=17, val_width=8, mark_used=used_params))

    sections.append({
        "num": 3,
        "id": "sec-serial",
        "title": "SERIAL PORTS" if mode == "pilot" else "SERIAL PORTS, MAVLINK STREAMS, PAYLOAD & LOGGING",
        "subtitle": "UART protocol mapping and baud rates." if mode == "pilot" else "UART protocol mapping, payload interfaces, DataFlash logging, and telemetry stream rates.",
        "lines": sec3_lines,
    })

    # ------------------------------------------------------------------
    # SECTION 4: RC INPUT, FLIGHT MODES, ARMING & BATTERY
    # ------------------------------------------------------------------
    sec4_lines = []
    rc_top = [
        "RC_PROTOCOLS", "FLTMODE_CH",
        "FLTMODE1", "FLTMODE2", "FLTMODE3", "FLTMODE4", "FLTMODE5", "FLTMODE6",
        "ARMING_RUDDER", "ARMING_CHECK", "ARMING_SKIPCHK",
    ]
    # Add non-default RCx_REVERSED and RCx_OPTION
    for ch in range(1, 17):
        for suf in ("REVERSED", "OPTION"):
            rn = f"RC{ch}_{suf}"
            if rn in curr["params"] and _is_non_def(curr, rn):
                rc_top.append(rn)
    batt_names = [
        "BATT_MONITOR", "BATT_CAPACITY", "BATT_ARM_VOLT", "BATT_LOW_VOLT",
        "BATT_CRT_VOLT", "BATT_VOLT_PIN", "BATT_CURR_PIN", "BATT_VOLT_MULT", "BATT_AMP_PERVLT",
        "BATT2_MONITOR", "BATT2_CAPACITY",
    ]
    batt_present = [
        p for p in batt_names
        if p in curr["params"]
        and not (viewer_batt_str and p == "BATT_CAPACITY")
        and (_is_non_def(curr, p) or p in ("BATT_MONITOR", "BATT_CAPACITY", "BATT_ARM_VOLT", "BATT_LOW_VOLT", "BATT_CRT_VOLT"))
    ]

    suffix_map4 = {}
    for fm in range(1, 7):
        fk = f"FLTMODE{fm}"
        if fk in curr["params"]:
            suffix_map4[fk] = f"({_mode_name(_pval(curr, fk), curr['is_copter'])})"
    for ch in range(1, 17):
        ok = f"RC{ch}_OPTION"
        if ok in curr["params"]:
            suffix_map4[ok] = f"({_rc_option_desc(_pval(curr, ok))})"

    rc_top_present = [p for p in rc_top if p in curr["params"] and (_is_non_def(curr, p) or p in ("RC_PROTOCOLS", "FLTMODE_CH", "FLTMODE1", "FLTMODE2", "FLTMODE3", "FLTMODE4", "FLTMODE5", "FLTMODE6", "ARMING_RUDDER"))]
    sec4_lines.extend(_format_kv_grid(curr, rc_top_present, cols=3, label_width=16, val_width=14, mark_used=used_params, suffix_map=suffix_map4))
    if batt_present:
        sec4_lines.append([(None, "")])
        sec4_lines.extend(_format_kv_grid(curr, batt_present, cols=3, label_width=16, val_width=11, mark_used=used_params))

    sec4_lines.append([(None, "")])
    sec4_lines.append([(None, "Channel |  MIN | TRIM |  MAX | Notes")])
    sec4_lines.append([(None, "--------+------+------+------+------------------------------------------")])
    fltmode_ch = int(round(_pval(curr, "FLTMODE_CH") or 5))
    for ch in range(1, 17):
        kmin, ktrim, kmax = f"RC{ch}_MIN", f"RC{ch}_TRIM", f"RC{ch}_MAX"
        if kmin not in curr["params"]:
            continue
        has_custom = any(_is_non_def(curr, x) for x in (kmin, ktrim, kmax, f"RC{ch}_REVERSED", f"RC{ch}_OPTION"))
        if ch > 8 and not has_custom:
            continue
        for x in (kmin, ktrim, kmax, f"RC{ch}_REVERSED", f"RC{ch}_OPTION"):
            if x in curr["params"]:
                used_params.add(x)
        vmin = _fmt_num(_pval(curr, kmin)).rjust(4)
        vtrim = _fmt_num(_pval(curr, ktrim)).rjust(4)
        vmax = _fmt_num(_pval(curr, kmax)).rjust(4)
        notes = []
        base_map = {1: "Roll", 2: "Pitch", 3: "Throttle", 4: "Yaw/Rudder"}
        if ch in base_map:
            notes.append(base_map[ch])
        elif ch == fltmode_ch:
            notes.append(f"Flight Mode Switch (FLTMODE_CH={fltmode_ch})")
        else:
            notes.append("Aux")
        if _pval(curr, f"RC{ch}_REVERSED") == 1:
            notes.append("REVERSED=1")
        opt = _pval(curr, f"RC{ch}_OPTION")
        if opt and int(round(opt)) != 0:
            notes.append(f"Option={_fmt_num(opt)} ({_rc_option_desc(opt)})")
        ch_lbl = f"RC{ch}".ljust(7)
        sec4_lines.append([(f"RC{ch}", f"{' ' * (7 - len(f'RC{ch}'))} | {vmin} | {vtrim} | {vmax} | {', '.join(notes)}")])

    sections.append({
        "num": 4,
        "id": "sec-rc-batt",
        "title": "RC INPUT, FLIGHT MODES, ARMING & BATTERY",
        "subtitle": "Receiver protocol, flight mode mapping, arming safety checks, battery monitor, and RC calibration.",
        "lines": sec4_lines,
    })

    # ------------------------------------------------------------------
    # SECTION 5: SERVO OUTPUTS & SURFACE MIXING
    # ------------------------------------------------------------------
    sec5_lines = []
    srv_top = [
        "SERVO_AUTO_TRIM", "SERVO_BLH_AUTO", "SERVO_BLH_MASK", "SERVO_BLH_OTYPE",
        "SERVO_BLH_BDMASK", "SERVO_DSHOT_ESC", "SERVO_DSHOT_RATE",
        "MIXING_GAIN", "FLAP_1_PERCNT", "FLAP_1_SPEED", "FLAP_2_PERCNT", "FLAP_2_SPEED",
        "PTCH_TRIM_DEG", "ELEVON_OUTPUT",
    ]
    srv_top_present = [p for p in srv_top if p in curr["params"] and (_is_non_def(curr, p) or p in ("SERVO_AUTO_TRIM", "MIXING_GAIN", "SERVO_DSHOT_ESC"))]
    if srv_top_present:
        sec5_lines.extend(_format_kv_grid(curr, srv_top_present, cols=3, label_width=17, val_width=9, mark_used=used_params))
        sec5_lines.append([(None, "")])

    sec5_lines.append([(None, "Out     | FUNCTION               |  MIN | TRIM (final)   |  MAX | REV")])
    sec5_lines.append([(None, "--------+------------------------+------+----------------+------+----")])
    max_srv_ch = 12
    for ch in range(13, 17):
        if any(_is_non_def(curr, f"SERVO{ch}_{s}") for s in ("FUNCTION", "MIN", "TRIM", "MAX", "REVERSED")):
            max_srv_ch = ch
    for ch in range(1, max_srv_ch + 1):
        kf, kmin, ktrim, kmax, krev = (
            f"SERVO{ch}_FUNCTION", f"SERVO{ch}_MIN", f"SERVO{ch}_TRIM",
            f"SERVO{ch}_MAX", f"SERVO{ch}_REVERSED"
        )
        if kf not in curr["params"]:
            continue
        for x in (kf, kmin, ktrim, kmax, krev):
            if x in curr["params"]:
                used_params.add(x)
        fn_v = _pval(curr, kf)
        fn_label = f"{_fmt_num(fn_v).rjust(3)} ({_servo_fn_name(fn_v)})"
        fn_label = fn_label[:22].ljust(22)
        vmin = _fmt_num(_pval(curr, kmin)).rjust(4)
        t0 = _pval(curr, ktrim, "initial")
        t1 = _pval(curr, ktrim, "final")
        if t0 is not None and t1 is not None and abs(float(t1) - float(t0)) > 1e-4:
            trim_str = f"{_fmt_num(t0)} ({_fmt_num(t1)})"
        else:
            trim_str = _fmt_num(t1)
        trim_str = trim_str.ljust(14)
        vmax = _fmt_num(_pval(curr, kmax)).rjust(4)
        vrev = _fmt_num(_pval(curr, krev)).rjust(2)
        pad_s = " " * (7 - len(f"SERVO{ch}"))
        sec5_lines.append([(f"SERVO{ch}", f"{pad_s} | {fn_label} | {vmin} | {trim_str} | {vmax} | {vrev}")])

    autotrim_note = ""
    srv_changed = [p for p in curr["in_flight_changed"] if p.startswith("SERVO") and p.endswith("_TRIM")]
    if srv_changed:
        autotrim_note = f"Note: In-flight trim updated {', '.join(srv_changed)} (initial (final) shown)."

    sections.append({
        "num": 5,
        "id": "sec-servos",
        "title": "SERVO OUTPUTS & SURFACE MIXING",
        "subtitle": autotrim_note or "Output channel mapping, PWM/DShot bounds, trim values, and servo reverse polarity.",
        "lines": sec5_lines,
    })

    # ------------------------------------------------------------------
    # SECTION 6: FLIGHT TUNING, ATTITUDE, NAVIGATION & TECS
    # ------------------------------------------------------------------
    sec6_lines = []
    att_prefixes = ("ROLL_LIMIT_DEG", "PTCH_LIM_", "AUTOTUNE_", "RUDD_DT_GAIN", "RLL2SRV_", "PTCH2SRV_", "YAW2SRV_", "RLL_RATE_", "PTCH_RATE_", "ATC_")
    att_names = [
        "ROLL_LIMIT_DEG", "PTCH_LIM_MIN_DEG", "PTCH_LIM_MAX_DEG", "AUTOTUNE_AXES",
        "RUDD_DT_GAIN", "RLL2SRV_TCONST", "RLL2SRV_RMAX", "PTCH2SRV_TCONST",
        "PTCH2SRV_RMAX_UP", "PTCH2SRV_RMAX_DN", "PTCH2SRV_RLL",
        "RLL_RATE_P", "RLL_RATE_I", "RLL_RATE_D", "RLL_RATE_FF", "RLL_RATE_FLTT", "RLL_RATE_FLTD",
        "PTCH_RATE_P", "PTCH_RATE_I", "PTCH_RATE_D", "PTCH_RATE_FF", "PTCH_RATE_FLTT", "PTCH_RATE_FLTD",
    ]
    if curr["is_copter"]:
        att_names = sorted(k for k in curr["params"] if k.startswith("ATC_") and _is_non_def(curr, k))[:24]
    else:
        # Include any other non-default rate/attitude params from att_prefixes
        extra_att = sorted(k for k in curr["params"] if k.startswith(att_prefixes) and k not in att_names and _is_non_def(curr, k))
        att_names.extend(extra_att[:18])
    att_present = [p for p in att_names if p in curr["params"]]
    if att_present:
        sec6_lines.append([(None, "--- Attitude & Rate Controller Tuning ---")])
        sec6_lines.extend(_format_kv_grid(curr, att_present, cols=3, label_width=17, val_width=10, mark_used=used_params))

    nav_tecs_names = [
        "NAVL1_PERIOD", "NAVL1_DAMPING", "NAVL1_LIM_BANK",
        "RTL_RADIUS", "RTL_ALTITUDE", "WP_RADIUS", "WP_LOITER_RAD",
        "THR_MIN", "THR_MAX", "THR_CRUISE", "THR_SLEWRATE",
        "TKOFF_LVL_ALT", "TKOFF_THR_MINSPD", "LAND_PF_ARSPD", "LAND_FLARE_ALT",
        "TECS_CLMB_MAX", "TECS_SINK_MIN", "TECS_SINK_MAX", "TECS_TIME_CONST",
        "TECS_THR_DAMP", "TECS_INTEG_GAIN", "TECS_VERT_ACC", "TECS_RLL2THR",
        "TECS_SPDWEIGHT", "TECS_PITCH_MAX", "TECS_PITCH_MIN", "TECS_LAND_ARSPD", "TECS_FLARE_HGT",
    ]
    extra_tecs = sorted(k for k in curr["params"] if k.startswith(("TECS_", "NAVL1_", "RTL_")) and k not in nav_tecs_names and _is_non_def(curr, k))
    nav_tecs_names.extend(extra_tecs[:12])
    nav_present = [p for p in nav_tecs_names if p in curr["params"]]
    if nav_present:
        sec6_lines.append([(None, "")])
        sec6_lines.append([(None, "--- Navigation (L1), RTL, Throttle & TECS ---")])
        sec6_lines.extend(_format_kv_grid(curr, nav_present, cols=3, label_width=17, val_width=10, mark_used=used_params))

    if q_en and int(round(q_en)) == 1:
        q_names = sorted(k for k in curr["params"] if k.startswith("Q_") and _is_non_def(curr, k))
        if q_names:
            sec6_lines.append([(None, "")])
            sec6_lines.append([(None, "--- QuadPlane VTOL Tuning (Non-Default Q_*) ---")])
            sec6_lines.extend(_format_kv_grid(curr, q_names, cols=3, label_width=17, val_width=10, mark_used=used_params))

    sections.append({
        "num": 6,
        "id": "sec-tuning",
        "title": "FLIGHT TUNING, ATTITUDE, NAVIGATION & TECS",
        "subtitle": "Attitude rate loops, L1 lateral guidance, takeoff/landing, and TECS total energy parameters.",
        "lines": sec6_lines,
    })

    # ------------------------------------------------------------------
    # SECTION 7: EKF3 & AHRS NAVIGATION FILTER PARAMETERS
    # ------------------------------------------------------------------
    sec7_lines = []
    ek3_core = [
        "AHRS_EKF_TYPE", "EK3_ENABLE", "EK3_IMU_MASK", "EK3_PRIMARY", "EK3_ERR_THRESH",
        "EK3_AFFINITY", "EK3_TAU_OUTPUT", "EK3_BETA_MASK", "EK3_LOG_LEVEL",
        "AHRS_GPS_USE", "AHRS_GPS_MINSATS", "AHRS_GPS_GAIN", "AHRS_WIND_MAX", "AHRS_RP_P", "AHRS_YAW_P",
    ]
    ek3_src = [
        "EK3_SRC1_POSXY", "EK3_SRC1_VELXY", "EK3_SRC1_POSZ", "EK3_SRC1_VELZ", "EK3_SRC1_YAW", "EK3_SRC_OPTIONS",
        "EK3_SRC2_POSXY", "EK3_SRC2_VELXY", "EK3_SRC2_POSZ", "EK3_SRC2_VELZ", "EK3_SRC2_YAW", "EK3_OPTIONS",
    ]
    ek3_rest = sorted(
        k for k in curr["params"]
        if (k.startswith("EK3_") or k.startswith("AHRS_"))
        and k not in used_params and k not in ek3_core and k not in ek3_src
    )
    ek3_core_p = [p for p in ek3_core if p in curr["params"]]
    ek3_src_p = [p for p in ek3_src if p in curr["params"]]
    if ek3_core_p:
        sec7_lines.append([(None, "--- Core Filter, IMU Lanes & AHRS ---")])
        sec7_lines.extend(_format_kv_grid(curr, ek3_core_p, cols=3, label_width=17, val_width=10, mark_used=used_params))
    if ek3_src_p:
        sec7_lines.append([(None, "")])
        sec7_lines.append([(None, "--- EKF3 Source Sets ---")])
        sec7_lines.extend(_format_kv_grid(curr, ek3_src_p, cols=3, label_width=17, val_width=10, mark_used=used_params))
    if ek3_rest:
        sec7_lines.append([(None, "")])
        sec7_lines.append([(None, "--- Gates, Noise Models, Wind & Auxiliary Sensors ---")])
        sec7_lines.extend(_format_kv_grid(curr, ek3_rest, cols=3, label_width=17, val_width=10, mark_used=used_params))

    sections.append({
        "num": 7,
        "id": "sec-ekf3",
        "title": "EKF3 & AHRS NAVIGATION FILTER PARAMETERS",
        "subtitle": f"All active EKF3 and AHRS values logged in {curr['filename']}.",
        "lines": sec7_lines,
    })

    # ------------------------------------------------------------------
    # SECTION 8: MISSION WAYPOINTS (LOG CMD EXTRACT)
    # ------------------------------------------------------------------
    sec8_lines = []
    wps = curr["waypoints"]
    if wps:
        sec8_lines.append([(None, "Seq | CId | Command          | Frame |     Lat    |     Lng    | Alt / Params")])
        sec8_lines.append([(None, "----+-----+------------------+-------+------------+------------+------------------------")])
        for wp in wps:
            seq_s = str(wp["seq"]).rjust(3)
            cid_s = str(wp["id"]).rjust(3)
            nm_s = wp["name"][:16].ljust(16)
            fr_s = str(wp["frame"]).center(5)
            has_coord = abs(wp["lat"]) > 0.0001 or abs(wp["lng"]) > 0.0001
            lat_s = f"{wp['lat']:10.7f}" if has_coord else "    -     "
            lng_s = f"{wp['lng']:10.7f}" if has_coord else "    -     "
            if wp["id"] == 177:  # DO_JUMP
                tail_s = f"Jump -> WP {int(wp['prm1'])} (Rep: {int(wp['prm2'])})"
            elif has_coord:
                fr_lbl = "Rel" if wp["frame"] == 3 else ("AMSL" if wp["frame"] == 0 else f"F{wp['frame']}")
                tail_s = f"{wp['alt']:.1f} m {fr_lbl}"
            else:
                tail_s = f"{wp['alt']:.1f} m (Home/Cmd)"
            sec8_lines.append([(None, f"{seq_s} | {cid_s} | {nm_s} | {fr_s} | {lat_s} | {lng_s} | {tail_s}")])
    else:
        sec8_lines.append([(None, "(No CMD mission waypoints logged in this DataFlash file.)")])

    sections.append({
        "num": 8,
        "id": "sec-waypoints",
        "title": "MISSION WAYPOINTS (LOG CMD EXTRACT)",
        "subtitle": f"Extracted from CMD messages (MIS_TOTAL={_fmt_num(mis_tot)}). Frame 3 = Relative Altitude above Home.",
        "lines": sec8_lines,
    })

    # ------------------------------------------------------------------
    # SECTION 9 (OPTIONAL): OTHER NON-DEFAULT PARAMETERS
    # ------------------------------------------------------------------
    other_non_def = sorted(
        k for k in curr["non_default_names"]
        if k not in used_params and not _is_excluded_diff_param(k)
    )
    next_sec_num = 9
    if other_non_def:
        sec9_lines = _format_kv_grid(curr, other_non_def, cols=3, label_width=17, val_width=10, mark_used=used_params)
        sections.append({
            "num": next_sec_num,
            "id": "sec-other-nondef",
            "title": "OTHER NON-DEFAULT / CUSTOM PARAMETERS",
            "subtitle": f"{len(other_non_def)} additional modified/calibrated parameters present in {curr['filename']} outside Sections 1-7.",
            "lines": sec9_lines,
        })
        next_sec_num += 1

    # ------------------------------------------------------------------
    # FINAL SECTION: PARAMETER CHANGES VS. PREVIOUS LOG (ALL PARAMS INCL. STAT_*)
    # ------------------------------------------------------------------
    if diff is not None:
        diff_lines = []
        prev_bird = (prev_meta or {}).get("bird_name") or prev["board"]
        diff_lines.append([(None, f"Baseline Log : {diff['prev_filename']} ({diff['prev_date_str']})")])
        diff_lines.append([(None, f"Baseline HW  : {prev_bird} | {diff['prev_firmware']}")])
        diff_lines.append([(None, f"Diff Summary : {diff['changed_count']} modified, {diff['added_count']} added, {diff['removed_count']} removed (offsets excluded)")])
        diff_lines.append([(None, "")])

        if diff["changed"]:
            diff_lines.append([(None, "Parameter               | Previous       | Current        | Delta")])
            diff_lines.append([(None, "------------------------+----------------+----------------+----------------")])
            for item in diff["changed"]:
                pn = item["name"]
                pad_n = " " * max(1, 23 - len(pn))
                ps = str(item["prev"])[:14].ljust(14)
                cs = str(item["curr"])[:14].ljust(14)
                ds = str(item["delta"])
                diff_lines.append([(pn, f"{pad_n} | {ps} | {cs} | {ds}")])
        else:
            diff_lines.append([(None, "(Identical parameter values: 0 parameters changed compared to baseline log.)")])

        if diff["added"]:
            diff_lines.append([(None, "")])
            diff_lines.append([(None, f"--- Added Parameters Present Only in {curr['filename']} ({len(diff['added'])}) ---")])
            for item in diff["added"]:
                pn = item["name"]
                pad_n = " " * max(1, 23 - len(pn))
                diff_lines.append([(pn, f"{pad_n} = {item['curr']} (NEW)")])

        if diff["removed"]:
            diff_lines.append([(None, "")])
            diff_lines.append([(None, f"--- Removed Parameters Present Only in {diff['prev_filename']} ({len(diff['removed'])}) ---")])
            for item in diff["removed"]:
                pn = item["name"]
                pad_n = " " * max(1, 23 - len(pn))
                diff_lines.append([(pn, f"{pad_n} = {item['prev']} (REMOVED)")])

        diff_subtitle = (
            f"Comparison against {diff['prev_filename']} "
            f"(includes STAT_* and all config/tuning params; excludes IMU & compass offsets)."
        )
    else:
        diff_lines = [[(None, "(No previous baseline log selected for parameter comparison.)")]]
        diff_subtitle = "Select a baseline log from the dropdown to compare parameter changes."

    sections.append({
        "num": next_sec_num,
        "id": "sec-diff",
        "title": f"PARAMETER CHANGES VS. PREVIOUS LOG ({diff['prev_filename'].upper() if diff else 'NONE'})",
        "subtitle": diff_subtitle,
        "lines": diff_lines,
    })

    # Post-Flight Debrief / Pilot Notes section
    notes_dict = meta_eff.get("notes") if isinstance(meta_eff.get("notes"), dict) else {}
    notes_lines = []
    has_any_note = False

    outcome_val = str(notes_dict.get("flight_outcome") or "").strip()
    tags_list = [str(t).strip() for t in (notes_dict.get("tags") or []) if str(t).strip()]
    if outcome_val or tags_list:
        has_any_note = True
        outcome_str = outcome_val if outcome_val else "Recorded"
        if tags_list:
            outcome_str += " | Tags: " + ", ".join(tags_list)
        notes_lines.append([(None, f"{'Flight Outcome'.ljust(15)}: {outcome_str}")])

    events_list = notes_dict.get("events") if isinstance(notes_dict.get("events"), list) else []
    if events_list:
        has_any_note = True
        ev_idx_shown = 0
        for ev in events_list:
            if isinstance(ev, str):
                ev_t, ev_txt = "", ev.strip()
            elif isinstance(ev, dict):
                ev_t = str(ev.get("time") or "").strip()
                if ev_t == "--:--":
                    ev_t = ""
                ev_txt = str(ev.get("note") or "").strip()
            else:
                continue
            if not ev_txt:
                continue
            lbl_ev = "Flight Events".ljust(15) if ev_idx_shown == 0 else " " * 15
            prefix = f"[{ev_t}] " if ev_t else "- "
            notes_lines.append([(None, f"{lbl_ev}: {prefix}{ev_txt}")])
            ev_idx_shown += 1

    act_raw = notes_dict.get("action_items") or notes_dict.get("modifications_required")
    if isinstance(act_raw, list):
        act_idx = 0
        for act in act_raw:
            act_txt = str(act or "").strip()
            if not act_txt:
                continue
            has_any_note = True
            lbl_act = "Action Items".ljust(15) if act_idx == 0 else " " * 15
            notes_lines.append([(None, f"{lbl_act}: - {act_txt}")])
            act_idx += 1
        act_raw_legacy = None
    else:
        act_raw_legacy = act_raw

    raw_note_fields = [
        ("Pilot Remarks", notes_dict.get("notes_text") or notes_dict.get("flight_narrative")),
        ("Observations", notes_dict.get("pilot_observations")),
        ("Action Items", act_raw_legacy),
        ("Battery Pack", notes_dict.get("battery_info") or notes_dict.get("battery_pack")),
    ]
    for lbl_n, val_n in raw_note_fields:
        if val_n and str(val_n).strip():
            has_any_note = True
            for sub_line in str(val_n).strip().splitlines():
                notes_lines.append([(None, f"{lbl_n.ljust(15)}: {sub_line.strip()}")])
                lbl_n = ""
    if not has_any_note:
        notes_lines.append([(None, "(No post-flight pilot notes recorded yet for this flight.)")])

    sections.append({
        "num": next_sec_num + 1,
        "id": "sec-notes",
        "title": "POST-FLIGHT DEBRIEF & PILOT NOTES",
        "subtitle": "Pilot observations, anomalies, and post-flight remarks.",
        "lines": notes_lines,
    })

    if mode == "pilot":
        # Short 2-Page Pilot Report: Summary, Serial Ports, RC Input & Flight Modes, Servo Outputs, Mission Waypoints, Pilot Notes
        pilot_keep_ids = ["sec-summary", "sec-serial", "sec-rc-batt", "sec-servos", "sec-waypoints", "sec-notes"]
        pilot_sections = []
        for idx_p, s_id in enumerate(pilot_keep_ids, 1):
            found = next((s for s in sections if s["id"] == s_id), None)
            if not found:
                continue
            s_copy = dict(found)
            s_copy["num"] = idx_p
            if s_id == "sec-rc-batt" and viewer_batt_str:
                # Keep RC & Modes compact + show viewer battery spec in Pilot Report
                s_copy["lines"] = list(s_copy["lines"])
            pilot_sections.append(s_copy)
        sections = pilot_sections

    return {
        "curr": {
            "filename": curr["filename"],
            "filepath": curr["filepath"],
            "date_str": curr["date_str"],
            "date_iso": curr["date_iso"],
            "firmware": curr["firmware"],
            "fw_family": curr["fw_family"],
            "board": curr["board"],
            "bird_name": bird_lbl,
            "total_params": curr["total_params"],
            "non_default_count": curr["non_default_count"],
            "report_mode": mode,
        },
        "prev": {
            "filename": prev["filename"],
            "filepath": prev["filepath"],
            "date_str": prev["date_str"],
            "board": prev["board"],
            "bird_name": (prev_meta or {}).get("bird_name") or "",
        } if prev else None,
        "diff_summary": {
            "changed_count": diff["changed_count"],
            "added_count": diff["added_count"],
            "removed_count": diff["removed_count"],
        } if diff else None,
        "sections": sections,
    }


def render_latex_source(report_data):
    """Generates LaTeX source matching ArduPlane_Parameters.tex typography."""
    curr = report_data["curr"]
    fw_family = curr.get("fw_family", "ARDUPLANE")
    board_short = str(curr.get("board", "FC")).upper()
    fw_ver_match = re.search(r"V\d+\.\d+\.\d+\S*", curr.get("firmware", ""))
    fw_ver = fw_ver_match.group(0) if fw_ver_match else ""
    is_pilot = curr.get("report_mode") == "pilot"
    mode_lbl = "PILOT FLIGHT REPORT" if is_pilot else "PARAMETERS"
    header_tag = f"{fw_family} {mode_lbl} ({board_short} {fw_ver})".strip()
    header_tag = _latex_escape_prose(header_tag)
    doc_title = _latex_escape_prose(f"{fw_family} {mode_lbl}")
    fv_font_cmd = r"  fontsize=\fontsize{8.5}{10.5}\selectfont," if is_pilot else r"  fontsize=\fontsize{10.0}{13.2}\selectfont,"
    sec_space_cmd = r"\titlespacing*{\section}{0pt}{6pt}{2pt}" if is_pilot else r"\titlespacing*{\section}{0pt}{14pt}{5pt}"

    parts = [
        r"\documentclass[11pt,a4paper]{article}",
        r"\usepackage[T1]{fontenc}",
        r"\usepackage[utf8]{inputenc}",
        r"\usepackage{lmodern}",
        r"\usepackage[scale=0.86,medium]{plex-mono}",
        r"\usepackage{amsmath}",
        r"\usepackage[a4paper,top=10mm,bottom=10mm,left=13mm,right=13mm,includeheadfoot,headsep=4mm,footskip=6mm]{geometry}" if is_pilot else r"\usepackage[a4paper,top=14mm,bottom=14mm,left=15mm,right=15mm,includeheadfoot,headsep=6mm,footskip=8mm]{geometry}",
        r"\usepackage{fancyvrb}",
        r"\usepackage{titlesec}",
        r"\usepackage{fancyhdr}",
        r"\usepackage{etoolbox}",
        "",
        r"\fvset{",
        fv_font_cmd,
        r"  xleftmargin=6pt,",
        r"  commandchars=\\\{\}",
        r"}",
        r"\BeforeBeginEnvironment{Verbatim}{\vspace{2pt}}" if is_pilot else r"\BeforeBeginEnvironment{Verbatim}{\vspace{3pt}}",
        r"\AfterEndEnvironment{Verbatim}{\vspace{3pt}}" if is_pilot else r"\AfterEndEnvironment{Verbatim}{\vspace{5pt}}",
        "",
        r"\titleformat{\section}",
        r"  {\normalfont\large\ttfamily\fontseries{sb}\selectfont}",
        r"  {\thesection.}{0.5em}{}",
        sec_space_cmd,
        "",
        r"\pagestyle{fancy}",
        r"\fancyhf{}",
        r"\renewcommand{\headrulewidth}{0.5pt}",
        rf"\fancyhead[L]{{\small\ttfamily {header_tag}}}",
        rf"\fancyhead[R]{{\small\ttfamily {_latex_escape_prose(curr.get('filename', ''))}}}",
        r"\fancyfoot[C]{\small\ttfamily Page \thepage}",
        "",
        r"\setlength{\parindent}{0pt}",
        r"\setlength{\parskip}{5pt}",
        r"\sloppy",
        "",
        r"\begin{document}",
        "",
        r"\begin{center}",
        rf"  {{\Large\ttfamily\fontseries{{sb}}\selectfont {doc_title}}}",
        r"\end{center}",
        r"\vspace{2pt}",
        r"\hrule",
        r"\vspace{6pt}",
        "",
    ]

    for sec in report_data["sections"]:
        sec_title = _latex_escape_prose(sec["title"])
        sec_sub = _latex_escape_prose(sec["subtitle"])
        parts.append(rf"\section{{{sec_title}}}")
        if sec_sub:
            parts.append(rf"{{\small\ttfamily {sec_sub}}}")
        parts.append(r"\begin{Verbatim}")
        for line_tokens in sec["lines"]:
            parts.append(_render_kv_tokens_latex(line_tokens))
        parts.append(r"\end{Verbatim}")
        parts.append("")

    parts.append(r"\end{document}")
    return "\n".join(parts) + "\n"


def render_preview_html(report_data):
    """Renders crisp Computer Modern / Latin Modern + monospace preview HTML for the UI modal."""
    curr = report_data["curr"]
    fw_family = curr.get("fw_family", "ARDUPLANE")

    def _esc(s):
        return (
            str(s)
            .replace("&", "&amp;")
            .replace("<", "&lt;")
            .replace(">", "&gt;")
        )

    sec_html = []
    for sec in report_data["sections"]:
        v_lines = "\n".join(_render_kv_tokens_html(lt) for lt in sec["lines"])
        sec_html.append(f"""
            <div class="lp-section" id="{_esc(sec['id'])}">
                <div class="lp-sec-heading">{sec['num']}. {_esc(sec['title'])}</div>
                {f'<div class="lp-sec-sub">{_esc(sec["subtitle"])}</div>' if sec.get("subtitle") else ''}
                <pre class="lp-verbatim">{v_lines}</pre>
            </div>
        """)

    return f"""
        <div class="lp-paper">
            <div class="lp-running-header">
                <span>{_esc(fw_family)} {'PILOT FLIGHT REPORT' if curr.get('report_mode') == 'pilot' else 'PARAMETERS'} ({_esc(curr.get('board', ''))})</span>
                <span>{_esc(curr.get('filename', ''))}</span>
            </div>
            <div class="lp-doc-title">{_esc(fw_family)} {'PILOT FLIGHT REPORT' if curr.get('report_mode') == 'pilot' else 'PARAMETERS'}</div>
            <hr class="lp-title-rule" />
            {''.join(sec_html)}
        </div>
    """


def compile_latex_pdf(tex_source):
    """Compiles LaTeX source to PDF bytes using local MiKTeX pdflatex."""
    pdflatex_bin = shutil.which("pdflatex")
    if not pdflatex_bin:
        cand = r"C:\Users\KARSHAK_Tamal\AppData\Local\Programs\MiKTeX\miktex\bin\x64\pdflatex.exe"
        if os.path.exists(cand):
            pdflatex_bin = cand
    if not pdflatex_bin:
        raise RuntimeError("pdflatex compiler not found on system PATH.")

    with tempfile.TemporaryDirectory() as tmpdir:
        tex_path = os.path.join(tmpdir, "report.tex")
        pdf_path = os.path.join(tmpdir, "report.pdf")
        with open(tex_path, "w", encoding="utf-8") as f:
            f.write(tex_source)

        last_proc = None
        for _ in range(2):
            last_proc = subprocess.run(
                [pdflatex_bin, "-interaction=nonstopmode", "report.tex"],
                cwd=tmpdir,
                capture_output=True,
                text=True,
                timeout=60,
            )

        if not os.path.exists(pdf_path):
            log_tail = (last_proc.stdout or "")[-1200:] if last_proc else "No compiler output"
            raise RuntimeError(f"pdflatex compilation failed:\n{log_tail}")

        with open(pdf_path, "rb") as f:
            return f.read()


def resolve_report_candidates(curr_path, flights_list):
    """
    Returns (curr_meta, candidates, auto_prev_path, meta_by_path) where candidates
    are valid logs sorted newest-first for the baseline comparison dropdown.
    """
    norm_curr = os.path.normpath(curr_path)
    meta_by_path = {}
    curr_meta = None

    for f in (flights_list or []):
        fp = f.get("filepath")
        if not fp:
            continue
        nfp = os.path.normpath(fp)
        meta_by_path[nfp] = f
        if nfp.lower() == norm_curr.lower():
            curr_meta = f

    if curr_meta is None:
        curr_snap = extract_log_config_snapshot(norm_curr)
        curr_date_iso = curr_snap.get("date_iso", "")
        curr_fc = curr_snap.get("board", "")
        curr_bird = ""
    else:
        curr_date_iso = curr_meta.get("date_iso", "")
        curr_fc = curr_meta.get("fc_name", "")
        curr_bird = curr_meta.get("bird_name", "")

    candidates = []
    for f in (flights_list or []):
        fp = f.get("filepath")
        if not fp:
            continue
        nfp = os.path.normpath(fp)
        if nfp.lower() == norm_curr.lower():
            continue
        same_bird = bool(curr_bird and f.get("bird_name") == curr_bird)
        same_fc = bool(curr_fc and f.get("fc_name") == curr_fc)
        candidates.append({
            "filepath": nfp,
            "filename": f.get("filename") or os.path.basename(nfp),
            "date_str": (f.get("date_str") or "").replace(" UTC", ""),
            "date_iso": f.get("date_iso") or "",
            "bird_name": f.get("bird_name") or "",
            "fc_name": f.get("fc_name") or "",
            "flight_num": f.get("flight_num"),
            "flt_str": f.get("flt_str") or "",
            "same_bird": same_bird,
            "same_fc": same_fc,
        })

    # Ensure newest-first ordering
    candidates.sort(key=lambda c: c.get("date_iso", ""), reverse=True)

    # Auto-pick immediately previous chronological flight (prefer same bird, then same FC)
    older = [c for c in candidates if curr_date_iso and c.get("date_iso", "") < curr_date_iso]
    auto_prev_path = None
    if older:
        same_bird_older = [c for c in older if c["same_bird"]]
        same_fc_older = [c for c in older if c["same_fc"]]
        if same_bird_older:
            auto_prev_path = same_bird_older[0]["filepath"]
        elif same_fc_older:
            auto_prev_path = same_fc_older[0]["filepath"]
        else:
            auto_prev_path = older[0]["filepath"]
    elif candidates:
        auto_prev_path = candidates[0]["filepath"]

    return curr_meta, candidates, auto_prev_path, meta_by_path

