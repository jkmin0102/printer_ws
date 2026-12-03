#!/usr/bin/env python3

import json
import ssl
import time
import socket
import threading
from pathlib import Path

import paho.mqtt.client as mqtt


# ==========================================
# Load existing printer configuration
# ==========================================

config_dir = Path.home() / ".config" / "bambu_mqtt"

with (config_dir / "h2d.json").open() as f:
    config = json.load(f)

SERIAL = config["serial_number"]
IP = config["printer_ip"]
PORT = int(config["printer_port"])

REPORT_TOPIC = f"device/{SERIAL}/report"
REQUEST_TOPIC = f"device/{SERIAL}/request"

# Only a non-motion command for the first test.
GCODE = "M17\nM400 S1\n" + 'M1006 S1\nM1006 A53 B10 L99 C53 D10 M99 E53 F10 N99\nM1006 A57 B10 L99 C57 D10 M99 E57 F10 N99\nM1006 A0 B15 L0 C0 D15 M0 E0 F15 N0\nM1006 A53 B10 L99 C53 D10 M99 E53 F10 N99\nM1006 A57 B10 L99 C57 D10 M99 E57 F10 N99\nM1006 A0 B15 L0 C0 D15 M0 E0 F15 N0\nM1006 A48 B10 L99 C48 D10 M99 E48 F10 N99\nM1006 A0 B15 L0 C0 D15 M0 E0 F15 N0\nM1006 A60 B10 L99 C60 D10 M99 E60 F10 N99\nM1006 W\n'

SEQUENCE_ID = str(int(time.time()) % 1000000000)

connected = threading.Event()
subscribed = threading.Event()
status_received = threading.Event()
response_received = threading.Event()

printer_status = {}
response = {}
status_lock = threading.Lock()


# ==========================================
# Verify printer hostname
# ==========================================

addresses = {
    x[4][0]
    for x in socket.getaddrinfo(
        SERIAL, None, socket.AF_INET
    )
}

if addresses != {IP}:
    raise RuntimeError(
        f"Unexpected hostname mapping: {addresses}"
    )


# ==========================================
# MQTT callbacks
# ==========================================

def on_connect(client, userdata, flags, rc):

    print(f"[MQTT] CONNACK={rc}", flush=True)

    if rc == 0:
        connected.set()
        client.subscribe(REPORT_TOPIC, qos=0)


def on_subscribe(client, userdata, mid, granted_qos):

    print(
        f"[MQTT] SUBACK={granted_qos}",
        flush=True
    )

    if granted_qos and all(
        qos < 128 for qos in granted_qos
    ):
        subscribed.set()


def on_disconnect(client, userdata, rc):

    connected.clear()
    subscribed.clear()

    print(
        f"[MQTT] Disconnected rc={rc}",
        flush=True
    )


def on_message(client, userdata, msg):

    try:
        data = json.loads(
            msg.payload.decode("utf-8")
        )

        report = data.get("print", {})

        if not isinstance(report, dict):
            return

        if msg.retain:
            return

        state = report.get("gcode_state")

        if state is not None:

            with status_lock:
                printer_status.update(report)
                printer_status["_received_at"] = (
                    time.monotonic()
                )

            if not status_received.is_set():

                print(
                    f"[STATE] {state}",
                    flush=True
                )

                status_received.set()

        command = report.get("command", "")
        sequence = str(
            report.get("sequence_id", "")
        )

        # Show command replies separately from
        # normal status reports.
        if (
            command == "gcode_line"
            or sequence == SEQUENCE_ID
        ):

            print(
                "[RESPONSE] "
                + json.dumps(
                    report,
                    ensure_ascii=False
                ),
                flush=True
            )

            if (
                command == "gcode_line"
                and sequence == SEQUENCE_ID
            ):
                response.update(report)
                response_received.set()

    except (ValueError, TypeError) as e:

        print(f"[ERROR] {e}", flush=True)


# ==========================================
# Configure MQTT client
# ==========================================

kwargs = {
    "protocol": mqtt.MQTTv311
}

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
    cafile=str(config_dir / "printer.cer")
)

client.tls_set_context(tls_context)
client.tls_insecure_set(False)

client.on_connect = on_connect
client.on_subscribe = on_subscribe
client.on_disconnect = on_disconnect
client.on_message = on_message


# ==========================================
# Run G-code command test
# ==========================================

try:

    print("[INFO] Connecting to H2D...")

    client.connect(
        SERIAL,
        PORT,
        keepalive=60
    )

    client.loop_start()

    if not subscribed.wait(10):
        raise RuntimeError(
            "MQTT subscription timed out"
        )

    if not status_received.wait(10):
        raise RuntimeError(
            "No fresh printer status received"
        )

    print("[INFO] Test command: H2D finish sound")
    print("[INFO] Sound test only; no axis motion or heating commanded")

    confirm = input(
        "Type YES to send the test command: "
    ).strip()

    if confirm != "YES":

        print("[CANCELLED] No command sent")

    else:

        with status_lock:
            state = printer_status.get("gcode_state")
            age = time.monotonic() - printer_status.get(
                "_received_at", 0
            )

        if not connected.is_set():
            raise RuntimeError("MQTT disconnected")

        if age > 5:
            raise RuntimeError("Printer status is stale")

        if state not in ("IDLE", "FINISH"):
            raise RuntimeError(
                f"Unsafe printer state: {state}"
            )

        payload = {
            "print": {
                "sequence_id": SEQUENCE_ID,
                "command": "gcode_line",
                "param": GCODE
            }
        }

        print(f"[SEND] {json.dumps(payload)}")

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

        deadline = time.monotonic() + 5.0

        while not result.is_published():
            if time.monotonic() >= deadline:
                break
            time.sleep(0.05)

        if result.is_published():

            print(
                "[MQTT] Broker acknowledged publication"
            )

            print(
                "[INFO] Waiting for printer response..."
            )

            if response_received.wait(15):

                print("[RESULT] Printer reply received")
                print(
                    json.dumps(
                        response,
                        indent=2,
                        ensure_ascii=False
                    )
                )

            else:

                print(
                    "[TIMEOUT] No matching printer reply"
                )

                print(
                    "[INFO] Command execution unverified"
                )

        else:

            print(
                "[ERROR] MQTT publication not confirmed"
            )

except KeyboardInterrupt:

    print("\n[INFO] Test stopped")

except (OSError, RuntimeError) as e:

    print(f"[ERROR] {e}")

finally:

    client.disconnect()
    client.loop_stop()

