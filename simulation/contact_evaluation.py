# @file contact_evaluation.py
# @brief 装甲板压力传感器：把板面接触力换算成命中事件，力度不足不计成功。

"""独立命中核验：只有装甲板正面压力传感器测到的接触力峰值超过门限才算一次撞击。

接触身份用碰撞体名字判断，不用无人机到基地中心的距离代替命中。
力度取自 Gazebo 接触消息里的 wrench 合力，物理引擎（DART）每步填充，
因此一次接触的力度与真实撞速成正比，而不是「碰到就算」。
"""

import math
import re

# 移动装甲板所属模型与正面碰撞体；只有二者同时出现才算压力开关受力。
ARMOR_MODEL = "enemy_base_moving_armor"
ARMOR_PLATE = "armor_plate"
# 压力传感器消息里的对撞体是 scoped 名字，例如 micro_2::base_link::body_collision。
DRONE_COLLISION = re.compile(r"micro_(\d+)::")


def armor_contact(contacts):
    """@brief 判断一批接触里有没有装甲板正面。

    @param contacts gz Contacts 消息中的 contact 序列。
    @return 只要任一接触涉及装甲板正面碰撞体就返回 True。
    @note 机身撞到基地壳体、滑轨或地形都不算命中；本函数保留给机身接触日志做交叉核对，
          命中判定本身走 armor_impact 的板端力度。
    """
    for contact in contacts:
        for collision in (contact.collision1, contact.collision2):
            name = collision.name
            if ARMOR_MODEL in name and ARMOR_PLATE in name:
                return True
    return False


def armor_impact(contacts):
    """@brief 从装甲板接触传感器消息里取出每架无人机对板面的作用力合力。

    @param contacts gz Contacts 消息中的 contact 序列。
    @return {机号: 合力模长 N}；同一机号取本批消息中的最大值。
    @note 一条 contact 里每个接触点带一份 wrench，body_1 与 body_2 互为反作用力，
          模长相同，因此只累加 body_1_wrench。壳体、滑轨和地形的接触被名字过滤掉。
    """
    forces = {}
    for contact in contacts:
        first = contact.collision1.name
        second = contact.collision2.name
        plate_first = ARMOR_MODEL in first and ARMOR_PLATE in first
        plate_second = ARMOR_MODEL in second and ARMOR_PLATE in second
        if plate_first == plate_second:
            continue
        match = DRONE_COLLISION.match(second if plate_first else first)
        if match is None:
            continue
        total = [0.0, 0.0, 0.0]
        for wrench in contact.wrench:
            force = wrench.body_1_wrench.force
            total[0] += force.x
            total[1] += force.y
            total[2] += force.z
        magnitude = math.sqrt(total[0] ** 2 + total[1] ** 2 + total[2] ** 2)
        if not math.isfinite(magnitude):
            continue
        vehicle = int(match.group(1))
        forces[vehicle] = max(forces.get(vehicle, 0.0), magnitude)
    return forces


class PressureSwitch:
    """装甲板正面的压力开关。

    一次「接触事件」从接触上升沿开始，到分离（release_us 内没有新的接触力）结束；
    事件里带这一段的力峰值。峰值达到 min_force_n 才算撞击成功，
    一直没达到就在持续 weak_hold_us 之后报一次力度不足，让控制端退开重来。
    一次事件最多报两次：先报力度不足、之后力峰值才涨过门限时补报成功。
    """

    def __init__(self, min_force_n=50.0, release_us=150000, weak_hold_us=600000):
        """@param min_force_n 记为撞击成功的板面接触力门限，N，必须为正。
        @param release_us 多久没有接触力就判定分离，μs。
        @param weak_hold_us 持续接触多久仍不达标就报一次力度不足，μs。
        @note 门限按仿真里实测的力—速度关系选取：静止顶住板面约 1.8 N（等于重力），
              旧式 0.35 m/s 爬行接触约 25 N，正面命中压力面的三次实测峰值为
              212.2 / 227.6 / 238.1 N（俯冲合速约 3 m/s），约合 73 N 每 m/s。
              默认 50 N 比爬行高 2 倍、比正面命中低 4 倍，两侧都有余量。
              刚体自由落体标定（0.31 m/s→58 N，3.12 m/s→563 N）给的是刚性碰撞上界，
              机体受推力控制时接触更软，不作为主依据。
        """
        for name, value in (
            ("min_force_n", min_force_n),
            ("release_us", release_us),
            ("weak_hold_us", weak_hold_us),
        ):
            if not math.isfinite(value) or value <= 0:
                raise ValueError(f"{name} 必须为正")
        self.min_force_n = float(min_force_n)
        self.release_us = int(release_us)
        self.weak_hold_us = int(weak_hold_us)
        self.last = {}      # 最近一次收到接触力的时刻，用于判定分离。
        self.sequence = {}  # 每机的事件序号，只增不减。
        self.episode = {}   # 进行中的接触事件。

    def update(self, vehicle, stamp, force_n):
        """@brief 喂入一次板面接触力采样。

        @param vehicle 机号。
        @param stamp 采样时刻，μs；同一机的旧时刻被忽略。
        @param force_n 板面接触力合力，N；0 或负数表示没有接触。
        @return 事件字典（已达标或已判定力度不足）或 None。
        """
        if not math.isfinite(force_n):
            return None
        if force_n <= 0:
            return None  # 分离由 sweep 统一收尾，避免每个空采样都触发一次判定。
        previous = self.last.get(vehicle)
        if previous is not None and stamp <= previous:
            return None
        self.last[vehicle] = stamp
        episode = self.episode.get(vehicle)
        if episode is None:
            episode = self.episode[vehicle] = {
                "start": stamp, "peak": force_n, "qualified": False, "reported": False,
            }
        else:
            episode["peak"] = max(episode["peak"], force_n)
        return self.qualify(vehicle, stamp, episode)

    def sweep(self, stamp):
        """@brief 收尾已经分离的接触事件。

        @param stamp 当前时刻，μs。
        @return 事件字典列表；只有从未报过的接触才会在这里补报力度不足。
        @note 板端传感器在没有接触时不一定发消息，因此分离必须由调用方按时间推进判定。
        """
        events = []
        for vehicle, episode in list(self.episode.items()):
            if stamp - self.last.get(vehicle, stamp) <= self.release_us:
                continue
            del self.episode[vehicle]
            if not episode["reported"]:
                events.append(self.event(vehicle, stamp, episode, False))
        return events

    def qualify(self, vehicle, stamp, episode):
        """@brief 按当前力峰值判定这次接触是否达标。

        @return 需要上报的事件字典，或 None。
        """
        if episode["peak"] >= self.min_force_n:
            if episode["qualified"]:
                return None
            episode["qualified"] = True
            episode["reported"] = True
            return self.event(vehicle, stamp, episode, True)
        if not episode["reported"] and stamp - episode["start"] >= self.weak_hold_us:
            episode["reported"] = True
            return self.event(vehicle, stamp, episode, False)
        return None

    def event(self, vehicle, stamp, episode, qualified):
        """@brief 组装一次上报事件。

        @param qualified 力峰值是否达到门限；False 表示接触成立但力度不足。
        @return 可 JSON 序列化的事件字典。
        """
        self.sequence[vehicle] = self.sequence.get(vehicle, 0) + 1
        return {
            "schema": 1,
            "kind": "armor_pressure",
            "vehicle": vehicle,
            "sim_time_us": stamp,
            "sequence": self.sequence[vehicle],
            "pressed": True,
            "qualified": qualified,
            "force_n": round(episode["peak"], 4),
            "contact_s": round((stamp - episode["start"]) * 1e-6, 4),
            "source": "SIM_ARMOR_PRESSURE_SENSOR",
        }
