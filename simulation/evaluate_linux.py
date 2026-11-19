# @file evaluate_linux.py
# @brief 订阅 Gazebo 位姿和物理接触，按仿真时间写入独立评估日志。

"""Independent evaluator; the companion never imports or reads this truth file."""

import argparse
import json
import math
import re
import signal
import socket
import threading
from pathlib import Path

from gz.msgs10.contacts_pb2 import Contacts
from gz.msgs10.pose_v_pb2 import Pose_V
from gz.transport13 import Node

try:
    from simulation.contact_evaluation import PressureSwitch, armor_contact, armor_impact
except ModuleNotFoundError:
    from contact_evaluation import PressureSwitch, armor_contact, armor_impact


# 创建独占的新日志并订阅异步消息；主线程等待退出信号，取消订阅后关闭文件。
def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--world", required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--vehicle-count", type=int)
    args = parser.parse_args()
    args.output.parent.mkdir(parents=True, exist_ok=True)
    output = args.output.open("x", encoding="utf-8")
    event_output = args.output.with_name(args.output.stem + "_contacts.jsonl").open(
        "x", encoding="utf-8"
    )
    armor_output = args.output.with_name("armor_truth.jsonl").open("x", encoding="utf-8")
    config_path = args.output.parent / "map.json"
    config = (
        json.loads(config_path.read_text(encoding="utf-8"))
        if config_path.exists()
        else {}
    )
    ground_z = config.get("home_marker", {}).get("ground_z_m", 0.0)
    target = config.get("team_mission", {}).get("target")
    visual_contact = config.get("team_mission", {}).get("visual_contact", False)
    body_clearance = config.get("team_mission", {}).get("body_clearance_m", 0.0125)
    pressure = config.get("team_mission", {}).get("armor_pressure", {})
    homes = {s["id"]: s for s in config.get("spawns", []) if type(s.get("id")) is int}
    vehicle_count = (
        args.vehicle_count
        or config.get("vehicle_count")
        or len(config.get("spawns", []))
        or 4
    )
    if type(vehicle_count) is not int or vehicle_count < 1:
        raise ValueError("vehicle-count must be a positive integer")
    vehicle_ids = list(range(vehicle_count))
    last_pose = {}
    airborne = set()
    contact_times = {}
    ground_contact_until = {}
    mutex = threading.Lock()
    stop = threading.Event()
    pressure_socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    # 板端压力开关：门限和判分离时间来自地图，缺省值只在没有配置时生效。
    pressure_switch = PressureSwitch(
        min_force_n=pressure.get("min_force_n", 50.0),
        release_us=int(pressure.get("release_ms", 150) * 1000),
        weak_hold_us=int(pressure.get("weak_hold_ms", 600) * 1000),
    )
    last = -1

    # 处理世界位姿消息，以微秒时间戳按至少 20 ms 间隔记录；四元数转换得到偏航角（rad）。
    # 落地标志需要曾离地超过 0.15 m，并处于最近地面接触的有效时间内。
    def callback(message):
        nonlocal last
        stamp = message.header.stamp.sec * 1000000 + message.header.stamp.nsec // 1000
        if stamp - last < 20000:
            return
        last = stamp
        for pose in message.pose:
            # 移动装甲的真值单独记一份：俯冲精度只能对着板子真实位置才算得出来，
            # 落点日志里的 y 是估计值，拿它当基准会把估计误差算成控制误差。
            # 板子的位移在 armor 连杆上（模型位姿固定在原点），而连杆的碰撞网格用的是
            # 绝对世界坐标，所以世界 y = 连杆 y + 装甲板中心的模型内偏移。
            if pose.name == "armor" or pose.name.endswith("::armor"):
                with mutex:
                    armor_output.write(
                        json.dumps(
                            {
                                "kind": "armor_truth",
                                "link": pose.name,
                                "sim_time_us": stamp,
                                "x_m": pose.position.x,
                                "y_m": pose.position.y,
                                "z_m": pose.position.z,
                            }
                        )
                        + chr(10)
                    )
                    armor_output.flush()
            match = re.fullmatch(r"micro_(\d+)", pose.name)
            if match is None:
                continue
            vehicle = int(match.group(1))
            if vehicle not in vehicle_ids and vehicle >= vehicle_count:
                continue
            q = pose.orientation
            yaw = math.atan2(
                2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)
            )
            row = {
                "kind": "truth_evaluation_only",
                "vehicle": vehicle,
                "sim_time_us": stamp,
                "x_m": pose.position.x,
                "y_m": pose.position.y,
                "z_m": pose.position.z,
                "yaw_rad": yaw,
            }
            vehicle = row["vehicle"]
            if row["z_m"] > ground_z + 0.15:
                airborne.add(vehicle)
            row["landed"] = vehicle in airborne and stamp <= ground_contact_until.get(
                vehicle, 0
            )
            last_pose[vehicle] = row
            with mutex:
                output.write(json.dumps(row) + chr(10))
                output.flush()

    # 板端压力传感器：把板面受力送进压力开关，达标与力度不足都发事件。
    # 这是命中判定的唯一来源；机身接触只用于地面判定和日志交叉核对。
    def plate_contacts(message):
        stamp = message.header.stamp.sec * 1000000 + message.header.stamp.nsec // 1000
        for vehicle, force_n in armor_impact(message.contact).items():
            packet = pressure_switch.update(vehicle, stamp, force_n)
            if packet is None:
                continue
            pressure_socket.sendto(
                json.dumps(packet).encode("utf-8"), ("127.0.0.1", 19000 + vehicle)
            )
            with mutex:
                event_output.write(json.dumps(packet) + "\n")
                event_output.flush()

    def flush_pressure(stamp):
        """@brief 把已分离的接触事件收尾；板端传感器无接触时不一定发消息。"""
        for packet in pressure_switch.sweep(stamp):
            pressure_socket.sendto(
                json.dumps(packet).encode("utf-8"), ("127.0.0.1", 19000 + packet["vehicle"])
            )
            with mutex:
                event_output.write(json.dumps(packet) + "\n")
                event_output.flush()

    # 结合最近位姿、接触法向和接触点高度判断地面接触。
    # 移动装甲命中核对碰撞体身份；静态历史场景保留原有近基地几何标签。
    def contacts(vehicle, message):
        if not message.contact:
            return
        pose = last_pose.get(vehicle)
        if pose is None:
            return
        stamp = message.header.stamp.sec * 1000000 + message.header.stamp.nsec // 1000
        ground_contact = any(
            any(abs(n.z) > 0.7 for n in contact.normal)
            and any(p.z < pose["z_m"] - body_clearance * 0.5 for p in contact.position)
            for contact in message.contact
        )
        if ground_contact:
            ground_contact_until[vehicle] = stamp + 100000
        hit_armor = armor_contact(message.contact)
        contact_key = (vehicle, hit_armor)
        if stamp - contact_times.get(contact_key, -1000000) < 50000:
            return
        contact_times[contact_key] = stamp
        home = homes.get(vehicle)
        row = {
            "kind": "physical_contact_evaluation",
            "vehicle": vehicle,
            "sim_time_us": stamp,
            "x_m": pose["x_m"],
            "y_m": pose["y_m"],
            "z_m": pose["z_m"],
            "enemy_armor_contact": hit_armor,
            "enemy_base_contact": hit_armor
            if visual_contact
            else bool(
                target
                and math.dist(
                    [pose["x_m"], pose["y_m"], pose["z_m"]],
                    [target["x"], target["y"], target["z"]],
                )
                < 0.4
            ),
            "home_error_m": math.hypot(pose["x_m"] - home["x"], pose["y_m"] - home["y"])
            if home
            else None,
            "contacts": len(message.contact),
            "collision_pairs": [
                {"first": first, "second": second}
                for first, second in sorted({
                    (contact.collision1.name, contact.collision2.name)
                    for contact in message.contact
                })
            ],
            "ground_contact": ground_contact,
        }
        with mutex:
            event_output.write(json.dumps(row) + chr(10))
            event_output.flush()

    node = Node()
    if not node.subscribe(Pose_V, f"/world/{args.world}/dynamic_pose/info", callback):
        raise RuntimeError("Truth evaluation subscription failed")
    for vehicle in vehicle_ids:
        node.subscribe(
            Contacts,
            f"/world/{args.world}/model/micro_{vehicle}/link/base_link/sensor/body_contact/contact",
            lambda msg, i=vehicle: contacts(i, msg),
        )
    plate_topic = (
        f"/world/{args.world}/model/enemy_base_moving_armor/link/armor"
        "/sensor/armor_contact/contact"
    )
    if not node.subscribe(Contacts, plate_topic, plate_contacts):
        raise RuntimeError("Armor pressure sensor subscription failed")
    signal.signal(signal.SIGTERM, lambda *_: stop.set())
    signal.signal(signal.SIGINT, lambda *_: stop.set())
    # 板端传感器没有接触时不一定发消息，因此分离判定要靠主循环按仿真时间推进。
    while not stop.wait(0.05):
        if last >= 0:
            flush_pressure(last)
    node.unsubscribe(f"/world/{args.world}/dynamic_pose/info")
    node.unsubscribe(plate_topic)
    for vehicle in vehicle_ids:
        node.unsubscribe(
            f"/world/{args.world}/model/micro_{vehicle}/link/base_link/sensor/body_contact/contact"
        )
    with mutex:
        output.close()
        event_output.close()
        armor_output.close()
    pressure_socket.close()


if __name__ == "__main__":
    main()
