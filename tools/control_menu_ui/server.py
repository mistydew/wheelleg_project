#!/usr/bin/env python3
"""Local Control Menu UI server.

This server serves the static UI and writes generated files to:
  control/control_menu_user_config.c
  control/control_menu_user_config.h
"""

from __future__ import annotations

import argparse
import json
import math
import mimetypes
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from typing import Any


UI_ROOT = Path(__file__).resolve().parent
REPO_ROOT = UI_ROOT.parents[1]
CONTROL_DIR = REPO_ROOT / "control"

FEATURES = [
    ("motor_output_enable", "CONTROL_MENU_FEATURE_MOTOR_OUTPUT"),
    ("speed_loop_enable", "CONTROL_MENU_FEATURE_SPEED_LOOP"),
    ("turn_loop_enable", "CONTROL_MENU_FEATURE_TURN_LOOP"),
    ("speed_kalman_enable", "CONTROL_MENU_FEATURE_SPEED_KALMAN"),
    ("gyro_filter_enable", "CONTROL_MENU_FEATURE_GYRO_FILTER"),
    ("pick_up_detect_enable", "CONTROL_MENU_FEATURE_PICK_UP_DETECT"),
    ("leg_balance_enable", "CONTROL_MENU_FEATURE_LEG_BALANCE"),
    ("pid_nonlinear_enable", "CONTROL_MENU_FEATURE_PID_NONLINEAR"),
    ("pid_adapt_kp_enable", "CONTROL_MENU_FEATURE_PID_ADAPT_KP"),
    ("pid_deriv_median_enable", "CONTROL_MENU_FEATURE_PID_DERIV_MEDIAN"),
    ("pid_adapt_kd_enable", "CONTROL_MENU_FEATURE_PID_ADAPT_KD"),
    ("pid_fuzzy_kd_enable", "CONTROL_MENU_FEATURE_PID_FUZZY_KD"),
]

ATTITUDE_MODES = {
    "CONTROL_MENU_ATTITUDE_COMPLEMENTARY",
    "CONTROL_MENU_ATTITUDE_EKF",
    "CONTROL_MENU_ATTITUDE_MAHONY",
}

PID_GROUPS = [
    ("balance", "CONTROL_MENU_PID_BALANCE"),
    ("speed", "CONTROL_MENU_PID_SPEED"),
    ("angle", "CONTROL_MENU_PID_ANGLE"),
    ("gyro", "CONTROL_MENU_PID_GYRO"),
    ("turn", "CONTROL_MENU_PID_TURN"),
    ("bridge_yaw", "CONTROL_MENU_PID_BRIDGE_YAW"),
]

PID_FIELDS = [
    "kp",
    "ki",
    "kd",
    "scale_kp",
    "scale_ki",
    "scale_kd",
    "output_limit",
    "integral_limit",
    "integral_reset_error_abs",
]

DEFAULT_SERVO_LIMIT = {
    "left_front_min_deg": 0.0,
    "left_front_max_deg": 180.0,
    "left_rear_min_deg": 0.0,
    "left_rear_max_deg": 180.0,
    "right_front_min_deg": 0.0,
    "right_front_max_deg": 180.0,
    "right_rear_min_deg": 0.0,
    "right_rear_max_deg": 180.0,
}

DEFAULT_TUNING = {
    "motor_smooth_rate": 0.25,
    "lpf_bypass_samples": 100.0,
    "complementary_alpha": 0.02,
    "complementary_dt": 0.005,
    "move_avg_buffer_size": 8.0,
    "kalman_p0": 0.02,
    "kalman_q": 0.01,
    "kalman_r": 0.4,
}

DEFAULT_PID = {
    "balance": {
        "kp": 300.0,
        "ki": 0.0,
        "kd": 26.0,
        "scale_kp": 1.0,
        "scale_ki": 1.0,
        "scale_kd": 1.0,
        "output_limit": 1600.0,
        "integral_limit": 200.0,
        "integral_reset_error_abs": 8.0,
    },
    "speed": {
        "kp": 1.0,
        "ki": 0.2,
        "kd": 0.0,
        "scale_kp": 1.0,
        "scale_ki": 1.0,
        "scale_kd": 1.0,
        "output_limit": 150.0,
        "integral_limit": 80.0,
        "integral_reset_error_abs": 8.0,
    },
    "angle": {
        "kp": 140.0,
        "ki": 0.0,
        "kd": 140.0,
        "scale_kp": 0.1,
        "scale_ki": 0.1,
        "scale_kd": -0.01,
        "output_limit": 1000.0,
        "integral_limit": 20.0,
        "integral_reset_error_abs": 0.0,
    },
    "gyro": {
        "kp": 800.0,
        "ki": 50.0,
        "kd": 1200.0,
        "scale_kp": 0.01,
        "scale_ki": 0.01,
        "scale_kd": 0.01,
        "output_limit": 8000.0,
        "integral_limit": 8000.0,
        "integral_reset_error_abs": 0.0,
    },
    "turn": {
        "kp": 160.0,
        "ki": 0.0,
        "kd": 120.0,
        "scale_kp": 0.1,
        "scale_ki": 1.0,
        "scale_kd": 0.1,
        "output_limit": 7000.0,
        "integral_limit": 8000.0,
        "integral_reset_error_abs": 0.0,
    },
    "bridge_yaw": {
        "kp": 300.0,
        "ki": 0.0,
        "kd": 10.0,
        "scale_kp": 0.1,
        "scale_ki": 0.1,
        "scale_kd": -0.1,
        "output_limit": 6000.0,
        "integral_limit": 14.0,
        "integral_reset_error_abs": 0.0,
    },
}


def _as_bool(value: Any, default: bool) -> bool:
    if isinstance(value, bool):
        return value
    return default


def _as_float(value: Any, default: float) -> float:
    if isinstance(value, (int, float)) and math.isfinite(float(value)):
        return float(value)
    return default


def sanitize_state(payload: dict[str, Any]) -> dict[str, Any]:
    state = payload.get("state", payload)
    if not isinstance(state, dict):
        raise ValueError("state must be an object")

    features_in = state.get("features", {})
    if not isinstance(features_in, dict):
        features_in = {}

    features = {
        key: _as_bool(features_in.get(key), key not in {"pid_fuzzy_kd_enable"})
        for key, _enum_name in FEATURES
    }

    attitude_mode = state.get("attitudeMode", "CONTROL_MENU_ATTITUDE_COMPLEMENTARY")
    if attitude_mode not in ATTITUDE_MODES:
        attitude_mode = "CONTROL_MENU_ATTITUDE_COMPLEMENTARY"

    pid_in = state.get("pid", {})
    if not isinstance(pid_in, dict):
        pid_in = {}

    servo_limit_in = state.get("servoLimit", {})
    if not isinstance(servo_limit_in, dict):
        servo_limit_in = {}
    servo_limit = {
        key: min(180.0, max(0.0, _as_float(servo_limit_in.get(key), default)))
        for key, default in DEFAULT_SERVO_LIMIT.items()
    }

    tuning_in = state.get("tuning", {})
    if not isinstance(tuning_in, dict):
        tuning_in = {}
    tuning = {
        key: _as_float(tuning_in.get(key), default)
        for key, default in DEFAULT_TUNING.items()
    }
    tuning["motor_smooth_rate"] = min(1.0, max(0.0, tuning["motor_smooth_rate"]))
    tuning["lpf_bypass_samples"] = max(0.0, round(tuning["lpf_bypass_samples"]))
    tuning["complementary_alpha"] = min(1.0, max(0.0, tuning["complementary_alpha"]))
    tuning["complementary_dt"] = max(0.0, tuning["complementary_dt"])
    tuning["move_avg_buffer_size"] = min(32.0, max(1.0, round(tuning["move_avg_buffer_size"])))
    tuning["kalman_p0"] = max(0.0, tuning["kalman_p0"])
    tuning["kalman_q"] = max(0.0, tuning["kalman_q"])
    tuning["kalman_r"] = max(0.0, tuning["kalman_r"])

    pid: dict[str, dict[str, float]] = {}
    for key, _enum_name in PID_GROUPS:
        group_in = pid_in.get(key, {})
        if not isinstance(group_in, dict):
            group_in = {}
        pid[key] = {
            field: _as_float(group_in.get(field), DEFAULT_PID[key][field])
            for field in PID_FIELDS
        }

    return {
        "features": features,
        "attitudeMode": attitude_mode,
        "servoLimit": servo_limit,
        "tuning": tuning,
        "pid": pid,
    }


def c_float(value: float) -> str:
    if not math.isfinite(value):
        value = 0.0
    if value == 0.0:
        value = 0.0
    text = f"{value:.6f}".rstrip("0").rstrip(".")
    if "." not in text:
        text += ".0"
    return f"{text}f"


def c_uint(value: float) -> str:
    if not math.isfinite(value):
        value = 0.0
    return f"{max(0, round(value))}u"


def generate_header() -> str:
    return "\n".join(
        [
            "#ifndef CONTROL_MENU_USER_CONFIG_H",
            "#define CONTROL_MENU_USER_CONFIG_H",
            "",
            "/*",
            " * User generated control-menu configuration.",
            " *",
            " * This file is written by tools/control_menu_ui.",
            " * Add control_menu_user_config.c to the IAR project, then control_menu_init()",
            " * will apply these values after the built-in defaults.",
            " */",
            "",
            "void control_menu_user_config_apply(void);",
            "",
            "#endif",
            "",
        ]
    )


def generate_source(state: dict[str, Any]) -> str:
    lines = [
        "/*",
        " * Generated by tools/control_menu_ui.",
        " * Edit from the web UI when possible; manual edits are still valid C.",
        " */",
        "",
        '#include "control_menu_user_config.h"',
        "",
        '#include "control_menu.h"',
        "",
        "void control_menu_user_config_apply(void)",
        "{",
        "    Control_Menu_t *menu;",
        "",
    ]

    for key, enum_name in FEATURES:
        lines.append(
            f"    control_menu_set_feature({enum_name}, {'1u' if state['features'][key] else '0u'});"
        )

    lines.append(f"    control_menu_set_attitude_mode({state['attitudeMode']});")
    servo_limit = state["servoLimit"]
    lines.append(
        "    control_menu_set_servo_limit("
        f"{c_float(servo_limit['left_front_min_deg'])}, "
        f"{c_float(servo_limit['left_front_max_deg'])}, "
        f"{c_float(servo_limit['left_rear_min_deg'])}, "
        f"{c_float(servo_limit['left_rear_max_deg'])}, "
        f"{c_float(servo_limit['right_front_min_deg'])}, "
        f"{c_float(servo_limit['right_front_max_deg'])}, "
        f"{c_float(servo_limit['right_rear_min_deg'])}, "
        f"{c_float(servo_limit['right_rear_max_deg'])});"
    )
    tuning = state["tuning"]
    lines.append(
        "    control_menu_set_tuning("
        f"{c_float(tuning['motor_smooth_rate'])}, "
        f"{c_uint(tuning['lpf_bypass_samples'])}, "
        f"{c_float(tuning['complementary_alpha'])}, "
        f"{c_float(tuning['complementary_dt'])}, "
        f"{c_uint(tuning['move_avg_buffer_size'])}, "
        f"{c_float(tuning['kalman_p0'])}, "
        f"{c_float(tuning['kalman_q'])}, "
        f"{c_float(tuning['kalman_r'])});"
    )
    lines.append("")

    for key, enum_name in PID_GROUPS:
        pid = state["pid"][key]
        lines.append(
            "    control_menu_set_pid_gain("
            f"{enum_name}, {c_float(pid['kp'])}, {c_float(pid['ki'])}, {c_float(pid['kd'])});"
        )
        lines.append(
            "    control_menu_set_pid_limit("
            f"{enum_name}, {c_float(pid['output_limit'])}, "
            f"{c_float(pid['integral_limit'])}, {c_float(pid['integral_reset_error_abs'])});"
        )

    lines.append("")
    lines.append("    menu = control_menu_get();")

    for key, enum_name in PID_GROUPS:
        pid = state["pid"][key]
        lines.append(f"    menu->pid[{enum_name}].scale_kp = {c_float(pid['scale_kp'])};")
        lines.append(f"    menu->pid[{enum_name}].scale_ki = {c_float(pid['scale_ki'])};")
        lines.append(f"    menu->pid[{enum_name}].scale_kd = {c_float(pid['scale_kd'])};")

    lines.append("}")
    lines.append("")
    return "\n".join(lines)


def safe_write(path: Path, content: str) -> None:
    target = path.resolve()
    control_dir = CONTROL_DIR.resolve()
    if target.parent != control_dir:
        raise ValueError(f"refusing to write outside {control_dir}")
    target.write_text(content, encoding="utf-8", newline="\n")


class ControlMenuHandler(BaseHTTPRequestHandler):
    server_version = "ControlMenuUI/1.0"

    def do_GET(self) -> None:
        if self.path == "/api/status":
            self.send_json({"ok": True, "root": str(REPO_ROOT)})
            return

        self.serve_static()

    def do_POST(self) -> None:
        if self.path != "/api/user-config":
            self.send_error(404, "Not found")
            return

        try:
            length = int(self.headers.get("Content-Length", "0"))
            body = self.rfile.read(length).decode("utf-8")
            payload = json.loads(body) if body else {}
            state = sanitize_state(payload)
            header = generate_header()
            source = generate_source(state)

            header_path = CONTROL_DIR / "control_menu_user_config.h"
            source_path = CONTROL_DIR / "control_menu_user_config.c"
            safe_write(header_path, header)
            safe_write(source_path, source)

            self.send_json(
                {
                    "ok": True,
                    "files": [str(header_path), str(source_path)],
                    "source": source,
                }
            )
        except Exception as exc:  # noqa: BLE001 - return the local-tool error to the UI.
            self.send_json({"ok": False, "error": str(exc)}, status=400)

    def serve_static(self) -> None:
        rel_path = self.path.split("?", 1)[0].lstrip("/")
        if not rel_path:
            rel_path = "index.html"

        target = (UI_ROOT / rel_path).resolve()
        if UI_ROOT.resolve() not in target.parents and target != UI_ROOT.resolve():
            self.send_error(403, "Forbidden")
            return
        if not target.is_file():
            self.send_error(404, "Not found")
            return

        content = target.read_bytes()
        mime_type = mimetypes.guess_type(target.name)[0] or "application/octet-stream"
        self.send_response(200)
        self.send_header("Content-Type", f"{mime_type}; charset=utf-8")
        self.send_header("Content-Length", str(len(content)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(content)

    def send_json(self, payload: dict[str, Any], status: int = 200) -> None:
        content = json.dumps(payload, ensure_ascii=False).encode("utf-8")
        self.send_response(status)
        self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Content-Length", str(len(content)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(content)

    def log_message(self, format: str, *args: Any) -> None:
        print(f"[{self.log_date_time_string()}] {self.address_string()} {format % args}")


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=5173)
    args = parser.parse_args()

    server = ThreadingHTTPServer((args.host, args.port), ControlMenuHandler)
    print(f"Control Menu UI: http://{args.host}:{args.port}/")
    print(f"Repo root: {REPO_ROOT}")
    server.serve_forever()


if __name__ == "__main__":
    main()
