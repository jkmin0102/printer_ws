import json
import ssl
import os
from datetime import datetime

import paho.mqtt.client as mqtt


# H2D connection settings
CONFIG_FILE = os.path.expanduser(
    "~/.config/bambu_mqtt/h2d.json"
)

with open(CONFIG_FILE, "r") as f:
    config = json.load(f)

PRINTER_IP = config["printer_ip"]
PRINTER_PORT = config["printer_port"]
SERIAL_NUMBER = config["serial_number"]

USERNAME = config["username"]
ACCESS_CODE = config["access_code"]

REPORT_TOPIC = f"device/{SERIAL_NUMBER}/report"

CA_FILE = os.path.expanduser(
    "~/.config/bambu_mqtt/printer.cer"
)

printer_status = {}


def on_connect(client, userdata, flags, rc):
    printer_status.clear()

    if rc == 0:
        print("[SUCCESS] Connected to H2D MQTT")
        client.subscribe(REPORT_TOPIC)
        print(f"[SUBSCRIBE] {REPORT_TOPIC}")
    else:
        print(f"[ERROR] MQTT connection failed: {rc}")
        client.disconnect()


def on_disconnect(client, userdata, rc):
    print(f"[DISCONNECTED] rc={rc}")


def on_message(client, userdata, msg):
    try:
        data = json.loads(
            msg.payload.decode("utf-8")
        )

        report = data.get("print", {})

        if not isinstance(report, dict) or not report:
            return

        previous_state = printer_status.get(
            "gcode_state"
        )

        printer_status.update(report)

        current_state = printer_status.get(
            "gcode_state"
        )

        progress = printer_status.get("mc_percent")
        remaining = printer_status.get(
            "mc_remaining_time"
        )

        nozzle_temp = printer_status.get(
            "nozzle_temper"
        )

        bed_temp = printer_status.get(
            "bed_temper"
        )

        task_name = printer_status.get(
            "subtask_name"
        )

        timestamp = datetime.now().strftime(
            "%H:%M:%S"
        )

        print(
            f"[{timestamp}] "
            f"State: {current_state} | "
            f"Progress: {progress}% | "
            f"Remaining: {remaining} min | "
            f"Nozzle: {nozzle_temp} C | "
            f"Bed: {bed_temp} C | "
            f"Task: {task_name}",
            flush=True
        )

        # Detect a new print completion.
        if (
            not msg.retain
            and previous_state == "RUNNING"
            and report.get("gcode_state") == "FINISH"
        ):
            print("=" * 60)
            print("[EVENT] PRINT FINISHED")
            print("[EVENT] Retrieval trigger detected")
            print("=" * 60, flush=True)

    except (ValueError, TypeError) as e:
        print(f"[ERROR] Invalid message: {e}")


client = mqtt.Client(
    protocol=mqtt.MQTTv311
)

client.username_pw_set(
    USERNAME,
    ACCESS_CODE
)

# Verify the printer certificate chain.
client.tls_set(
    ca_certs=CA_FILE,
    cert_reqs=ssl.CERT_REQUIRED,
    tls_version=ssl.PROTOCOL_TLS_CLIENT
)

# The printer certificate identifies its serial,
# rather than its IP address.
# Serial verification is performed in the
# preceding OpenSSL connectivity test.
client.tls_insecure_set(True)

client.on_connect = on_connect
client.on_disconnect = on_disconnect
client.on_message = on_message

print("[INFO] Connecting to H2D...")

try:
    client.connect(
        PRINTER_IP,
        PRINTER_PORT,
        keepalive=60
    )

    client.loop_forever()

except KeyboardInterrupt:
    print("\n[INFO] Test stopped")

except OSError as e:
    print(f"[ERROR] {e}")

finally:
    client.disconnect()
