"""PC-only SILS shim. Forward opaque ROS payloads, preserving per-writer order."""
import argparse
import csv
import heapq
import json
import re
import signal
import time
from pathlib import Path

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from rclpy.signals import SignalHandlerOptions
from collision_avoidance.msg import TrajectoryIntentBatch, TrajectoryIntentRefresh, TrajectoryIntentPlan, TrajectoryIntent
from rclpy.serialization import deserialize_message


def requested_ms(case, relative_s):
    if case == "fixed30":
        return 30
    if case == "fixed50":
        return 50
    if case == "burst100" and relative_s is not None and 8 <= relative_s < 25:
        return 100
    return 0


class Relay(Node):
    def __init__(self, case, logs):
        super().__init__("pc_to_pi_trajectory_fault_fixture")
        self.case, self.logs = case, logs
        self.origin = None
        self.members = {}
        self.queue, self.rows = [], []
        self.serial, self.peak = 0, 0
        self.last_due, self.outputs = {}, {}
        self.associations = {}
        qos = QoSProfile(depth=6, reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.VOLATILE)
        def callback_for(peer, suffix):
            def receive(payload):
                self.take(peer, payload, suffix)
            return receive

        self.writers = {}
        for peer in range(1, 5):
            base = f"/px4_{peer}/trajectory_intent"
            for suffix, message in [("/plan", TrajectoryIntentPlan), ("/refresh", TrajectoryIntentRefresh), ("", TrajectoryIntentBatch),
                                    ("/selected", TrajectoryIntent)]:
                topic = base + suffix
                writer = self.create_publisher(message, "/test/pc_to_pi_delay" + topic, qos)
                self.writers[peer, suffix] = writer
                self.create_subscription(message, "/common" + topic, callback_for(peer, suffix), qos, raw=True)
            self.outputs[peer] = self.writers[peer, "/refresh"]
        self.anchor_timer = self.create_timer(0.2, self.anchor)
        self.route_timer = self.create_timer(2.0, self.routes)
        self.create_timer(0.001, self.drain)

    def routes(self):
        if self.origin is None:
            return
        for peer,writer in self.outputs.items():
            self.associations[peer] = [p.node_name for p in
                self.get_subscriptions_info_by_topic(writer.topic_name)]
        if all("vtol_guidance_0" in names for names in self.associations.values()):
            self.route_timer.cancel()

    def anchor(self):
        for i in set(range(5)) - self.members.keys():
            path = self.logs / f"guidance_{i}.log"
            if not path.exists():
                continue
            with path.open("rb") as stream:
                for line in stream:
                    if b"[Formation] activated" in line or "[Formation] 활성화".encode() in line:
                        stamp = re.search(rb"\[(\d+)\.(\d+)\]", line)
                        if stamp:
                            self.members[i] = int(stamp[1])*10**9 + int(stamp[2][:9].ljust(9,b"0"))
                        break
        if len(self.members) == 5:
            self.origin = max(self.members.values())
            self.anchor_timer.cancel()

    def take(self, peer, payload, suffix):
        arrived, wall = time.monotonic_ns(), time.time_ns()
        relative = None if self.origin is None else (wall-self.origin)/1e9
        delay = requested_ms(self.case, relative)
        due = max(arrived+delay*10**6, self.last_due.get(peer, 0))
        self.last_due[peer] = due
        self.serial += 1
        if len(self.queue) >= 2048:
            raise RuntimeError("test relay queue exceeded limit")
        heapq.heappush(self.queue, (due, self.serial, peer, arrived, wall, delay, suffix, payload))
        self.peak = max(self.peak, len(self.queue))
        self.drain()

    def drain(self):
        while self.queue and self.queue[0][0] <= time.monotonic_ns():
            _, _, peer, arrived, wall, delay, suffix, payload = heapq.heappop(self.queue)
            before = time.monotonic_ns()
            self.writers[peer, suffix].publish(payload)
            # CDR encapsulation followed by the first uint64: source_timestamp_us.
            source = int.from_bytes(payload[4:12], "little" if payload[1] & 1 else "big")
            if suffix == "/plan":
                source = deserialize_message(payload, TrajectoryIntentPlan).live.source_timestamp_us
            self.rows.append((peer, source, wall, delay, before-arrived, len(payload)))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("case", choices=["control", "fixed30", "fixed50", "burst100"])
    ap.add_argument("logs", type=Path)
    ap.add_argument("output", type=Path)
    args = ap.parse_args()
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = Relay(args.case, args.logs)
    stop = []
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, lambda *_: stop.append(True))
    print("RELAY READY", flush=True)
    try:
        while not stop:
            rclpy.spin_once(node, timeout_sec=0.05)
    finally:
        with (args.output / "relay.csv").open("x") as f:
            writer = csv.writer(f)
            writer.writerow(["peer","source_us","received_pc_wall_ns","requested_ms","held_ns","cdr_bytes"])
            writer.writerows(node.rows)
        (args.output / "relay.json").write_text(json.dumps(dict(case=args.case,
            common_start_wall_ns=node.origin, peak_queue=node.peak, forwarded=len(node.rows),
            pending_at_shutdown=len(node.queue), formation_starts=node.members,
            delayed_topic_subscribers=node.associations), indent=2))
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
