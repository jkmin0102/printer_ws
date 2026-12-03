#!/usr/bin/env python3

import json
import ssl
import time
import socket
import threading
import uuid

from pathlib import Path
from datetime import datetime, timezone

import paho.mqtt.client as mqtt
import rclpy

from std_msgs.msg import String
from rclpy.qos import (
    QoSProfile,
    ReliabilityPolicy,
    DurabilityPolicy
)


# ==========================================
# Configuration
# ==========================================

CONFIG_DIR = Path.home() / ".config" / "bambu_mqtt"

with (CONFIG_DIR / "h2d.json").open() as f:
    config = json.load(f)

SERIAL = config["serial_number"]
IP = config["printer_ip"]
PORT = int(config["printer_port"])

REPORT_TOPIC = f"device/{SERIAL}/report"
REQUEST_TOPIC = f"device/{SERIAL}/request"

EVENT_TOPIC = "/printer/demo/print_finished"
READY_TOPIC = "/printer/demo/bed_ready"

DEMO_ID = uuid.uuid4().hex

TARGET_Z = 320
FEED_RATE = 600


# ==========================================
# Verified H2D G-code
# ==========================================

SOUND_GCODE = """M17
M400 S1
M1006 S1
M1006 A53 B10 L99 C53 D10 M99 E53 F10 N99
M1006 A57 B10 L99 C57 D10 M99 E57 F10 N99
M1006 A0 B15 L0 C0 D15 M0 E0 F15 N0
M1006 A53 B10 L99 C53 D10 M99 E53 F10 N99
M1006 A57 B10 L99 C57 D10 M99 E57 F10 N99
M1006 A0 B15 L0 C0 D15 M0 E0 F15 N0
M1006 A48 B10 L99 C48 D10 M99 E48 F10 N99
M1006 A0 B15 L0 C0 D15 M0 E0 F15 N0
M1006 A60 B10 L99 C60 D10 M99 E60 F10 N99
M1006 W
"""

BED_GCODE = f"""M17
G90
M400
M17 S
M17 Z0.4
G1 Z{TARGET_Z} F{FEED_RATE}
M400 P100
M17 R
"""


# ==========================================
# MQTT state
# ==========================================

lock = threading.Lock()

connected = threading.Event()
subscribed = threading.Event()
status_received = threading.Event()
response_received = threading.Event()
connection_lost = threading.Event()

status = {}
response = {}

pending_sequence = None
state_received_at = 0.0


def on_connect(client, userdata, flags, rc):

    print(f"[MQTT] CONNACK={rc}", flush=True)

    if rc == 0:
        connected.set()
        client.subscribe(REPORT_TOPIC, qos=0)


def on_subscribe(client, userdata, mid, granted_qos):

    print(f"[MQTT] SUBACK={granted_qos}", flush=True)

    if granted_qos and all(q < 128 for q in granted_qos):
        subscribed.set()


def on_disconnect(client, userdata, rc):

    connected.clear()
    subscribed.clear()
    status_received.clear()
    connection_lost.set()

    print(f"[MQTT] Disconnected rc={rc}", flush=True)


def on_message(client, userdata, msg):

    global state_received_at

    if msg.retain:
        return

    try:
        data = json.loads(msg.payload.decode("utf-8"))
        report = data.get("print", {})

        if not isinstance(report, dict):
            return

        with lock:

            if "gcode_state" in report:

                old_state = status.get("gcode_state")

                status.update(report)
                state_received_at = time.monotonic()

                new_state = status.get("gcode_state")

                if new_state != old_state:
                    print(
                        f"[STATE] {old_state} -> {new_state}",
                        flush=True
                    )

                status_received.set()

            if (
                report.get("command") == "gcode_line"
                and str(report.get("sequence_id"))
                == pending_sequence
            ):
                response.clear()
                response.update(report)
                response_received.set()

    except (ValueError, TypeError, AttributeError) as e:

        print(f"[ERROR] Invalid MQTT data: {e}", flush=True)


# ==========================================
# Verify current printer state
# ==========================================

def check_printer():

    if connection_lost.is_set():
        raise RuntimeError("MQTT connection was lost")

    if not connected.is_set() or not subscribed.is_set():
        raise RuntimeError("MQTT is not connected")

    with lock:

        state = status.get("gcode_state")
        age = time.monotonic() - state_received_at

        if age > 5.0:
            raise RuntimeError("Printer status is stale")

        if state != "FINISH":
            raise RuntimeError(
                f"Expected FINISH, received {state}"
            )


# ==========================================
# Send one G-code command batch
# ==========================================

def send_gcode(client, label, gcode):

    global pending_sequence

    check_printer()

    sequence = str(time.time_ns() % 1000000000)

    with lock:
        pending_sequence = sequence
        response.clear()
        response_received.clear()

    payload = {
        "print": {
            "sequence_id": sequence,
            "command": "gcode_line",
            "param": gcode
        }
    }

    print(f"[SEND] {label}", flush=True)

    result = client.publish(
        REQUEST_TOPIC,
        json.dumps(payload),
        qos=1,
        retain=False
    )

    if result.rc != mqtt.MQTT_ERR_SUCCESS:
        raise RuntimeError(
            f"MQTT publish failed: {result.rc}"
        )

    deadline = time.monotonic() + 15.0

    while not response_received.wait(0.1):

        if connection_lost.is_set():
            raise RuntimeError("MQTT connection lost")

        if time.monotonic() >= deadline:
            raise RuntimeError(
                f"No printer response: {label}"
            )

    with lock:
        reply = dict(response)

    if (
        str(reply.get("result", "")).upper() != "SUCCESS"
        or str(reply.get("err_code", 0)) != "0"
    ):
        raise RuntimeError(
            f"Printer rejected command: {reply}"
        )

    print(f"[ACK] {label}: SUCCESS", flush=True)


# ==========================================
# ROS 2 event publisher
# ==========================================

def publish_event(publisher, event_name, **extra):

    event = {
        "event": event_name,
        "source": "demo_mqtt",
        "demo": True,
        "demo_id": DEMO_ID,
        "printer_serial": SERIAL,
        "printer_state": "FINISH",
        "target_z_mm": TARGET_Z,
        "timestamp": datetime.now(
            timezone.utc
        ).isoformat()
    }

    event.update(extra)

    msg = String()
    msg.data = json.dumps(event)

    publisher.publish(msg)

    print(f"[ROS2 PUBLISHED] {msg.data}", flush=True)


# ==========================================
# Main demo
# ==========================================

def main():

    addresses = {
        x[4][0]
        for x in socket.getaddrinfo(
            SERIAL, None, socket.AF_INET
        )
    }

    if addresses != {IP}:
        raise RuntimeError(
            f"Unexpected printer address: {addresses}"
        )

    rclpy.init()
    node = rclpy.create_node("bambu_demo_controller")

    qos = QoSProfile(
        depth=10,
        reliability=ReliabilityPolicy.RELIABLE,
        durability=DurabilityPolicy.VOLATILE
    )

    event_pub = node.create_publisher(
        String, EVENT_TOPIC, qos
    )

    ready_pub = node.create_publisher(
        String, READY_TOPIC, qos
    )

    kwargs = {"protocol": mqtt.MQTTv311}

    if hasattr(mqtt, "CallbackAPIVersion"):
        kwargs["callback_api_version"] = (
            mqtt.CallbackAPIVersion.VERSION1
        )

    client = mqtt.Client(**kwargs)

    client.username_pw_set(
        config["username"],
        config["access_code"]
    )

    tls_context = ssl.create_default_context(
        cafile=str(CONFIG_DIR / "printer.cer")
    )

    client.tls_set_context(tls_context)
    client.tls_insecure_set(False)

    client.on_connect = on_connect
    client.on_subscribe = on_subscribe
    client.on_disconnect = on_disconnect
    client.on_message = on_message

    try:

        print("[INFO] Connecting to H2D...", flush=True)

        client.connect(SERIAL, PORT, keepalive=60)
        client.loop_start()

        if not subscribed.wait(10):
            raise RuntimeError("MQTT subscription timeout")

        if not status_received.wait(10):
            raise RuntimeError("No fresh printer status")

        check_printer()

        print(f"[ROS2] Event topic: {EVENT_TOPIC}")
        print(f"[ROS2] Ready topic: {READY_TOPIC}")

        print("[INFO] Waiting for ROS 2 subscriber...")

        deadline = time.monotonic() + 60.0

        while event_pub.get_subscription_count() == 0:

            check_printer()

            if time.monotonic() >= deadline:
                raise RuntimeError(
                    "No ROS 2 event subscriber"
                )

            rclpy.spin_once(node, timeout_sec=0.2)

        print("[READY] Printer and ROS 2 subscriber ready")

        print("")
        print("Check:")
        print("- Printer homed and stopped")
        print("- Bed positioned above target Z320")
        print("- Safe bed travel and closed printer door")
        print("- Operator present at printer")
        print("")

        confirm = input(
            "Type YES to start demo: "
        ).strip()

        if confirm != "YES":
            print("[CANCELLED] No command sent")
            return

        check_printer()

        # 1. Replay the actual H2D finish sound.
        send_gcode(
            client,
            "H2D finish sound",
            SOUND_GCODE
        )

        # 2. Lower the bed to the retrieval position.
        send_gcode(
            client,
            "Lower bed to Z320",
            BED_GCODE
        )

        # 3. Publish a demo event.
        check_printer()

        if event_pub.get_subscription_count() == 0:
            raise RuntimeError(
                "ROS 2 subscriber disconnected"
            )

        publish_event(
            event_pub,
            "PRINT_FINISHED",
            bed_command_accepted=True,
            bed_ready=False
        )

        print("[DEMO] Retrieval approach event sent")
        print("")
        print("Observe the bed until it stops safely.")

        confirm = input(
            "Type READY after verifying bed stopped at retrieval position: "
        ).strip()

        if confirm == "READY":

            check_printer()

            publish_event(
                ready_pub,
                "BED_READY",
                bed_ready=True,
                verified_by="operator"
            )

            print("[SUCCESS] Demo completed")

            # Allow ROS 2 delivery before shutdown.
            for _ in range(5):
                rclpy.spin_once(node, timeout_sec=0.2)

        else:

            print("[INFO] BED_READY was not published")

    except KeyboardInterrupt:

        print("\n[STOPPED] Demo interrupted")
        print("[WARNING] Check printer motion locally")

    except (RuntimeError, OSError) as e:

        print(f"[ERROR] {e}")
        print("[WARNING] Check printer locally")
        print("[INFO] No automatic command retry")

    finally:

        client.disconnect()
        client.loop_stop()

        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
