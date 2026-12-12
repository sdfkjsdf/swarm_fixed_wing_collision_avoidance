"""Exercise actual DDS links on a separate, localhost-only ROS domain."""
import os
import argparse
import time
from pathlib import Path
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.serialization import serialize_message
from collision_avoidance.msg import TrajectoryIntentRefresh as Refresh
from relay import Relay, requested_ms


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument("--hold-ms",type=int,choices=[30,50],default=50)
    hold_ms=parser.parse_args().hold_ms
    assert os.environ["ROS_LOCALHOST_ONLY"]=="1" and os.environ["ROS_DOMAIN_ID"]!="0"
    assert [requested_ms("burst100",t) for t in (None,7.999,8,24.999,25)]==[0,0,100,100,0]
    rclpy.init()
    relay=Relay(f"fixed{hold_ms}",Path("/nonexistent/test_formation_logs"))
    src=Node("fixture_probe")
    ex=SingleThreadedExecutor()
    ex.add_node(relay)
    ex.add_node(src)
    writer=src.create_publisher(Refresh,"/common/px4_1/trajectory_intent/refresh",6)
    received=[]
    src.create_subscription(Refresh,"/test/pc_to_pi_delay/px4_1/trajectory_intent/refresh",received.append,6,raw=True)
    def until(check):
        end=time.monotonic()+5
        while not check() and time.monotonic()<end: ex.spin_once(timeout_sec=.01)
        assert check(), "DDS smoke timeout"
    try:
        until(lambda: writer.get_subscription_count() and relay.outputs[1].get_subscription_count())
        original=[]
        for i in range(3):
            msg=Refresh(); msg.library.source_timestamp_us=127+i
            raw=serialize_message(msg); original.append(raw); writer.publish(raw)
        until(lambda: len(received)==3)
        assert original==received, "serialized input was altered"
        assert [r[1] for r in relay.rows]==[127,128,129] and min(r[4] for r in relay.rows)>=hold_ms*1_000_000
        assert all(r[3]==hold_ms for r in relay.rows)
        print("PASS: identical CDR, source timestamp, per-peer order, fixed hold and burst boundaries")
    finally:
        ex.shutdown(); relay.destroy_node(); src.destroy_node(); rclpy.shutdown()


if __name__=="__main__":
    main()
