"""Flask 上位机监控服务：提供静态前端、SSE 实时数据流与三模控制/报警 API。"""

from __future__ import annotations

import json
import os
import queue
from ipaddress import IPv4Address
from pathlib import Path
from typing import Any, Dict

from flask import Flask, Response, jsonify, request, send_from_directory

from .serial_manager import TelemetryManager

FRONTEND_DIR = Path(__file__).resolve().parent.parent / "frontend"

app = Flask(__name__, static_folder=str(FRONTEND_DIR), static_url_path="")
manager = TelemetryManager()


@app.route("/")
def index() -> Any:
    return send_from_directory(FRONTEND_DIR, "index.html")


@app.route("/api/state")
def get_state() -> Any:
    return jsonify(manager.get_snapshot())


@app.route("/api/stream")
def stream() -> Response:
    """Server-Sent Events (SSE) 10Hz 实时遥测推流。"""
    q: queue.Queue[Dict[str, Any]] = queue.Queue(maxsize=30)

    def on_frame(data: Dict[str, Any]) -> None:
        if q.full():
            try:
                q.get_nowait()
            except queue.Empty:
                pass
        q.put_nowait(data)

    manager.add_listener(on_frame)

    def event_gen():
        try:
            while True:
                data = q.get(timeout=5.0)
                yield f"data: {json.dumps(data, ensure_ascii=False)}\n\n"
        except GeneratorExit:
            pass
        except queue.Empty:
            yield ": keepalive\n\n"
        finally:
            manager.remove_listener(on_frame)

    return Response(event_gen(), mimetype="text/event-stream")


@app.route("/api/ports")
def list_ports() -> Any:
    return jsonify({
        "ports": manager.list_serial_ports(),
        "local_ips": manager.get_local_ips(),
        "mode": manager.mode,
        "linkage_mode": manager.linkage_mode,
        "port": manager.port_name,
        "wifi_port": manager.udp_listen_port,
    })


@app.route("/api/linkage", methods=["POST"])
def set_linkage_mode() -> Any:
    body = request.get_json(force=True, silent=True) or {}
    linkage_mode = body.get("mode", "off")
    try:
        applied = manager.set_linkage_mode(linkage_mode)
        return jsonify({"ok": True, "linkage_mode": applied, "mode": manager.mode})
    except ValueError as exc:
        return jsonify({"ok": False, "error": str(exc)}), 400


@app.route("/api/serial/connect", methods=["POST"])
def connect_serial() -> Any:
    body = request.get_json(force=True, silent=True) or {}
    port = body.get("port", "")
    baudrate = int(body.get("baudrate", 115200))
    if not port:
        return jsonify({"ok": False, "error": "请提供串口设备名"}), 400
    try:
        manager.connect_serial(port, baudrate)
        return jsonify({"ok": True, "mode": manager.mode, "port": manager.port_name})
    except Exception as exc:
        return jsonify({"ok": False, "error": str(exc)}), 400


@app.route("/api/serial/disconnect", methods=["POST"])
def disconnect_serial() -> Any:
    manager.disconnect_all()
    return jsonify({"ok": True, "mode": manager.mode})


@app.route("/api/wifi/start", methods=["POST"])
def start_wifi() -> Any:
    body = request.get_json(force=True, silent=True) or {}
    listen_port = int(body.get("port", 8888))
    try:
        manager.start_wifi(listen_port)
        return jsonify({
            "ok": True,
            "mode": manager.mode,
            "wifi_port": manager.udp_listen_port,
            "local_ips": manager.get_local_ips(),
        })
    except Exception as exc:
        return jsonify({"ok": False, "error": str(exc)}), 400


@app.route("/api/wifi/stop", methods=["POST"])
def stop_wifi() -> Any:
    manager.disconnect_all()
    return jsonify({"ok": True, "mode": manager.mode})


@app.route("/api/targets", methods=["POST"])
def set_targets() -> Any:
    body = request.get_json(force=True, silent=True) or {}
    manager.send_targets(
        heading=body.get("heading"),
        rpm=body.get("rpm"),
        roll=body.get("roll"),
        fin_enabled=body.get("fin_enabled"),
    )
    return jsonify({"ok": True})


@app.route("/api/pid", methods=["POST"])
def set_pid() -> Any:
    body = request.get_json(force=True, silent=True) or {}
    loop = body.get("loop", "heading")
    manager.send_pid(
        loop=loop,
        kp=float(body.get("kp", 1.0)),
        ki=float(body.get("ki", 0.0)),
        kd=float(body.get("kd", 0.0)),
        save=bool(body.get("save", False)),
    )
    return jsonify({"ok": True})


@app.route("/api/safety/arm", methods=["POST"])
def set_motor_arm() -> Any:
    body = request.get_json(force=True, silent=True) or {}
    armed = bool(body.get("armed", False))
    state = manager.set_motor_armed(armed)
    return jsonify({"ok": True, **state})


@app.route("/api/safety/estop", methods=["POST"])
def set_estop() -> Any:
    body = request.get_json(force=True, silent=True) or {}
    active = bool(body.get("active", True))
    state = manager.set_estop(active)
    return jsonify({"ok": True, **state})


@app.route("/api/servo/config")
def get_servo_config() -> Any:
    return jsonify({"ok": True, **manager.get_servo_config()})


@app.route("/api/servo/test", methods=["POST"])
def set_servo_test() -> Any:
    body = request.get_json(force=True, silent=True) or {}
    active = bool(body.get("active", False))
    rudder = body.get("rudder")
    fin = body.get("fin")
    state = manager.set_servo_test(active=active, rudder=rudder, fin=fin)
    return jsonify({"ok": True, **state})


@app.route("/api/servo/calibrate", methods=["POST"])
def calibrate_servo() -> Any:
    body = request.get_json(force=True, silent=True) or {}
    channel = body.get("channel")
    if channel not in ("rudder", "fin"):
        return jsonify({"ok": False, "error": "channel 必须为 rudder 或 fin"}), 400
    try:
        cfg = manager.update_servo_calibration(channel, body, save=bool(body.get("save", False)))
        return jsonify({"ok": True, **cfg})
    except (ValueError, TypeError) as exc:
        return jsonify({"ok": False, "error": str(exc)}), 400


@app.route("/api/config/save", methods=["POST"])
def save_config() -> Any:
    cfg = manager.save_config()
    return jsonify({"ok": True, **cfg})


@app.route("/api/config/reset", methods=["POST"])
def reset_config() -> Any:
    cfg = manager.reset_config()
    return jsonify({"ok": True, **cfg})


@app.route("/api/fault/inject", methods=["POST"])
def inject_fault() -> Any:
    body = request.get_json(force=True, silent=True) or {}
    channel = body.get("channel")
    fault_type = body.get("fault", "none")
    if not channel:
        return jsonify({"ok": False, "error": "缺少 channel 参数"}), 400
    try:
        manager.inject_fault(channel, fault_type)
        return jsonify({"ok": True})
    except ValueError as exc:
        return jsonify({"ok": False, "error": str(exc)}), 400


@app.route("/api/fault/clear", methods=["POST"])
def clear_faults() -> Any:
    manager.clear_faults()
    return jsonify({"ok": True})


@app.route("/api/scenario/inject", methods=["POST"])
def inject_scenario() -> Any:
    body = request.get_json(force=True, silent=True) or {}
    scenario = body.get("scenario", "normal")
    try:
        manager.inject_scenario(scenario)
        return jsonify({"ok": True, "scenario": scenario})
    except ValueError as exc:
        return jsonify({"ok": False, "error": str(exc)}), 400


@app.route("/api/scenario/random", methods=["POST"])
def trigger_random_scenario() -> Any:
    try:
        event = manager.trigger_random_event()
        return jsonify({"ok": True, "event": event})
    except ValueError as exc:
        return jsonify({"ok": False, "error": str(exc)}), 400


@app.route("/api/voyage/mode", methods=["POST"])
def set_voyage_mode() -> Any:
    body = request.get_json(force=True, silent=True) or {}
    mode = body.get("mode", "manual")
    try:
        manager.set_voyage_mode(mode)
        return jsonify({"ok": True, "mode": mode})
    except ValueError as exc:
        return jsonify({"ok": False, "error": str(exc)}), 400


@app.route("/api/disturbance/wave", methods=["POST"])
def trigger_wave() -> Any:
    body = request.get_json(force=True, silent=True) or {}
    manager.trigger_wave(float(body.get("magnitude", 20.0)))
    return jsonify({"ok": True})


@app.route("/api/thresholds", methods=["POST"])
def update_threshold() -> Any:
    body = request.get_json(force=True, silent=True) or {}
    channel = body.get("channel")
    if not channel:
        return jsonify({"ok": False, "error": "缺少 channel 参数"}), 400
    try:
        spec = manager.detector.update_threshold(channel, body)
        return jsonify({"ok": True, "spec": spec})
    except KeyError as exc:
        return jsonify({"ok": False, "error": str(exc)}), 404


@app.post("/api/alarms/ignore_stuck")
def ignore_stuck() -> Any:
    body = request.get_json(silent=True)
    if not isinstance(body, dict) or not isinstance(body.get("enabled"), bool):
        return jsonify(ok=False, error="enabled 必须是布尔值"), 400
    manager.set_ignore_stuck(body["enabled"])
    return jsonify(ok=True, ignore_stuck=body["enabled"])


@app.post("/api/buzzer")
def set_buzzer() -> Any:
    body = request.get_json(silent=True)
    if not isinstance(body, dict) or not isinstance(body.get("muted"), bool):
        return jsonify(ok=False, error="muted 必须是布尔值"), 400
    try:
        manager.set_buzzer_muted(body["muted"])
    except (ValueError, OSError) as exc:
        return jsonify(ok=False, error=str(exc)), 409
    return jsonify(ok=True)


@app.route("/api/alarms/ack", methods=["POST"])
def ack_alarms() -> Any:
    body = request.get_json(silent=True)
    if not isinstance(body, dict) or ("id" in body and not isinstance(body["id"], str)):
        return jsonify(ok=False, error="无效的报警请求"), 400
    count = manager.acknowledge_alarms(body.get("id"))
    if "id" in body and not count:
        return jsonify(ok=False, error="该报警已恢复或已处理"), 409
    return jsonify(ok=True, acked=count)


@app.post("/api/alarms/restore")
def restore_alarm() -> Any:
    body = request.get_json(silent=True)
    if not isinstance(body, dict) or not isinstance(body.get("id"), str):
        return jsonify(ok=False, error="缺少报警 ID"), 400
    if not manager.restore_alarm(body["id"]):
        return jsonify(ok=False, error="该项已恢复检测"), 409
    return jsonify(ok=True)


@app.route("/api/alarms/clear_log", methods=["POST"])
def clear_alarm_log() -> Any:
    manager.detector.clear_log()
    return jsonify({"ok": True})


def main() -> None:
    try:
        host = IPv4Address(os.environ.get("BOAT_HOST", "127.0.0.1"))
    except ValueError as exc:
        raise SystemExit("BOAT_HOST 必须是有效的 IPv4 地址") from exc
    port = int(os.environ.get("PORT", "5050"))
    manager.start()
    print(f"控制服务准备监听 {host}:{port}")
    if not host.is_loopback:
        print("警告：控制接口未设置身份验证，仅限可信隔离网络使用。")
    app.run(host=str(host), port=port, threaded=True)


if __name__ == "__main__":
    main()
