#!/usr/bin/env python3

import json
import socket
import ssl
import sys

from datetime import datetime, timezone
from pathlib import Path
from queue import Empty, SimpleQueue


# ==========================================
# Print completion detector
# ==========================================

class CompletionDetector:

    def __init__(self, serial):
        self.serial = serial
        self.reset()

    def reset(self):
        self.armed = False
        self.state = None
        self.status = {}

    def feed(self, report, retained=False):

        if retained or not isinstance(report, dict):
            return None

        state = report.get("gcode_state")

        if state == "PREPARE" and self.state != "PREPARE":
            self.status.clear()

        if state == "RUNNING" and self.state not in (
            "PREPARE", "RUNNING", "PAUSE"
        ):
            self.status.clear()

        self.status.update(report)

        if state is None:
            return None

        self.state = state

        if state == "RUNNING":
            self.armed = True
            return None

        if state == "PAUSE":
            return None

        was_armed = self.armed
        self.armed = False

        if state != "FINISH" or not was_armed:
            return None

        return {
            "event": "PRINT_FINISHED",
            "source": "mqtt",
            "printer_serial": self.serial,
            "task_name": self.status.get("subtask_name"),
            "subtask_id": self.status.get("subtask_id"),
            "progress": self.status.get("mc_percent"),
            "timestamp": datetime.now(
                timezone.utc
            ).isoformat()
        }


# ==========================================
# Offline self-test
# ==========================================

def self_test():

    detector = CompletionDetector("TEST")

    # Ignore previous finished job.
    assert detector.feed({
        "gcode_state": "FINISH"
    }) is None

    # New printing job.
    assert detector.feed({
        "gcode_state": "RUNNING"
    }) is None

    # Partial status update.
    assert detector.feed({
        "mc_percent": 99
    }) is None

    # Successful completion.
    event = detector.feed({
        "gcode_state": "FINISH",
        "mc_percent": 100
    })

    assert event is not None
    print("[PASS] New print completion")

    # Ignore duplicate FINISH.
    assert detector.feed({
        "gcode_state": "FINISH"
    }) is None

    print("[PASS] Duplicate FINISH ignored")

    # Failed printing.
    detector.feed({"gcode_state": "RUNNING"})
    detector.feed({"gcode_state": "FAILED"})

    assert detector.feed({
        "gcode_state": "FINISH"
    }) is None

    print("[PASS] Failed print ignored")

    # Pause and resume.
    detector.feed({"gcode_state": "RUNNING"})
    detector.feed({"gcode_state": "PAUSE"})
    detector.feed({"gcode_state": "RUNNING"})

    assert detector.feed({
        "gcode_state": "FINISH"
    }) is not None

    print("[PASS] Pause and resume")

    # Reset after reconnect.
    detector.feed({"gcode_state": "RUNNING"})
    detector.reset()

    assert detector.feed({
        "gcode_state": "FINISH"
    }) is None

    print("[PASS] Old FINISH after reconnect ignored")

    # Ignore retained MQTT messages.
    detector.feed(
        {"gcode_state": "RUNNING"},
        retained=True
    )

    assert detector.feed({
        "gcode_state": "FINISH"
    }) is None

    print("[PASS] Retained message ignored")
    print("[SUCCESS] All detector tests passed")


# ==========================================
# ROS 2 / MQTT bridge
# ==========================================

def main():

    if "--self-test" in sys.argv:
        self_test()
        return

    import rclpy
    from std_msgs.msg import String

    from rclpy.qos import (
        QoSProfile,
        ReliabilityPolicy,
        DurabilityPolicy
    )

    simulate = "--simulate" in sys.argv

    rclpy.init(
        args=[
            arg for arg in sys.argv
            if arg != "--simulate"
        ]
    )

    node = rclpy.create_node("bambu_mqtt_bridge")

    if simulate:
        ros_topic = "/printer/test/print_finished"
    else:
        ros_topic = "/printer/print_finished"

    qos = QoSProfile(
        depth=10,
        reliability=ReliabilityPolicy.RELIABLE,
        durability=DurabilityPolicy.VOLATILE
    )

    publisher = node.create_publisher(
        String,
        ros_topic,
        qos
    )

    events = SimpleQueue()
    client = None

    def publish_events():

        while True:
            try:
                event = events.get_nowait()
            except Empty:
                return

            msg = String()
            msg.data = json.dumps(event)

            publisher.publish(msg)

            node.get_logger().info(
                "[PUBLISHED] " + msg.data
            )

    node.create_timer(0.1, publish_events)

    node.get_logger().info(
        f"ROS 2 topic: {ros_topic}"
    )

    try:

        # ==================================
        # Simulation mode
        # ==================================

        if simulate:

            sent = False

            def simulate_once():

                nonlocal sent

                if sent:
                    return

                if publisher.get_subscription_count() == 0:
                    return

                detector = CompletionDetector("TEST")

                detector.feed({
                    "gcode_state": "FINISH"
                })

                detector.feed({
                    "gcode_state": "RUNNING",
                    "subtask_name": "test_model.stl",
                    "subtask_id": "test-001"
                })

                event = detector.feed({
                    "gcode_state": "FINISH",
                    "mc_percent": 100
                })

                event["source"] = "simulation"

                events.put(event)
                sent = True

            node.create_timer(0.5, simulate_once)

        # ==================================
        # Real H2D MQTT mode
        # ==================================

        else:

            import paho.mqtt.client as mqtt

            config_dir = (
                Path.home() / ".config" / "bambu_mqtt"
            )

            with (config_dir / "h2d.json").open() as f:
                config = json.load(f)

            printer_ip = config["printer_ip"]
            serial = config["serial_number"]
            port = int(config["printer_port"])

            addresses = {
                x[4][0]
                for x in socket.getaddrinfo(
                    serial, None, socket.AF_INET
                )
            }

            if addresses != {printer_ip}:
                raise RuntimeError(
                    f"Unexpected hostname mapping: {addresses}"
                )

            report_topic = f"device/{serial}/report"

            detector = CompletionDetector(serial)

            kwargs = {
                "protocol": mqtt.MQTTv311
            }

            # Support Paho MQTT 1.x and 2.x.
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

            # Verify certificate and printer identity.
            client.tls_insecure_set(False)

            client.reconnect_delay_set(
                min_delay=1,
                max_delay=30
            )

            def on_connect(c, userdata, flags, rc):

                detector.reset()

                print(
                    f"[MQTT] CONNACK={rc}",
                    flush=True
                )

                if rc == 0:
                    c.subscribe(report_topic, qos=0)

            def on_subscribe(
                c, userdata, mid, granted_qos
            ):

                print(
                    f"[MQTT] SUBACK={granted_qos} "
                    f"{report_topic}",
                    flush=True
                )

            def on_disconnect(c, userdata, rc):

                detector.reset()

                print(
                    f"[MQTT] Disconnected rc={rc}",
                    flush=True
                )

            def on_connect_fail(c, userdata):

                print(
                    "[MQTT] Connection failed; retrying",
                    flush=True
                )

            def on_message(c, userdata, msg):

                try:
                    data = json.loads(
                        msg.payload.decode("utf-8")
                    )

                    if not isinstance(data, dict):
                        return

                    report = data.get("print")

                    old_state = detector.state

                    event = detector.feed(
                        report,
                        retained=msg.retain
                    )

                    if detector.state != old_state:
                        print(
                            f"[STATE] {old_state} -> "
                            f"{detector.state}",
                            flush=True
                        )

                    if event is not None:
                        print(
                            "[EVENT] PRINT FINISHED",
                            flush=True
                        )

                        events.put(event)

                except (ValueError, TypeError) as e:
                    print(
                        f"[ERROR] Invalid message: {e}",
                        flush=True
                    )

            client.on_connect = on_connect
            client.on_subscribe = on_subscribe
            client.on_disconnect = on_disconnect
            client.on_connect_fail = on_connect_fail
            client.on_message = on_message

            client.connect_async(
                serial,
                port,
                keepalive=60
            )

            client.loop_start()

        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    finally:

        if client is not None:
            client.disconnect()
            client.loop_stop()

        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
