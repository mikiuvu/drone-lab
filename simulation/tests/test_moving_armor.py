import xml.etree.ElementTree as ET
import json
from pathlib import Path
from types import SimpleNamespace

import numpy as np

from simulation.contact_evaluation import PressureSwitch, armor_contact, armor_impact
from simulation.moving_armor import add_moving_armor
from simulation.base_mesh import split_region


def test_plate_has_independent_collision_and_slide(tmp_path):
    world = ET.Element("world", name="test")
    source = (
        Path(__file__).resolve().parents[1]
        / "models/terrain/rmuc_2026_sentry26/terrain_triangles.f32"
    )
    config = {"moving_armor": {"enabled": True}}
    model = add_moving_armor(world, config, tmp_path, source)
    original = np.fromfile(source, dtype="<f4").reshape(-1, 3, 3)
    report = config["moving_armor"]["partition"]
    assert report["moving_faces"] + report["fixed_faces"] == len(original)
    assert not model.findall(".//geometry/box")
    assert len(world.findall("model")) == 2
    assert model.findtext("static") == "false"
    assert model.find("link[@name='armor']/collision[@name='armor_plate']") is not None
    assert model.findtext("joint[@name='armor_slide']/axis/xyz") == "0 1 0"
    assert float(model.findtext("joint[@name='armor_slide']/axis/limit/effort")) > 0
    assert (
        model.findtext(
            ".//collision[@name='armor_plate']/surface/contact/collide_bitmask"
        )
        == "2"
    )
    assert float(model.findtext("joint[@name='armor_slide']/axis/limit/upper")) == 0.28
    assert model.find(".//visual[@name='green_dart_guide']") is not None
    assert not model.findall(".//visual[@name='original_base_logo_white']")
    assert model.findtext(".//collision[@name='armor_plate']/geometry/mesh/uri").endswith(
        "armor_hit_surface.stl"
    )
    assert model.find(".//collision[@name='carriage_housing']") is not None
    # 板面压力开关：接触传感器只认装甲板正面，并按 update_rate 发布板面受力。
    # gz 的 contact 传感器忽略 <topic>，实际话题是默认路径，因此这里不能写 <topic>。
    sensor = model.find(".//sensor[@name='armor_contact']")
    assert sensor is not None and sensor.get("type") == "contact"
    assert sensor.findtext("always_on") == "true"
    assert float(sensor.findtext("update_rate")) == 200
    assert sensor.findtext("contact/collision") == "armor_plate"
    assert sensor.find("topic") is None

    # 分色只裁分原三角形，三种材质合并后的面积应与原滑台完全相同。
    dtype = np.dtype([("normal", "<f4", (3,)), ("vertices", "<f4", (3, 3)), ("attr", "<u2")])
    def read(name):
        return np.fromfile(tmp_path / name, dtype=dtype, offset=84)["vertices"]
    def area(triangles):
        return np.linalg.norm(np.cross(triangles[:, 1] - triangles[:, 0],
                                       triangles[:, 2] - triangles[:, 0]), axis=1).sum() / 2
    blue = read("carriage_blue_surfaces.stl")
    green = read("carriage_green_guide.stl")
    body = read("carriage_body_surfaces.stl")
    assert np.isclose(area(blue) + area(green) + area(body),
                      area(read("base_original_carriage.stl")), rtol=2e-5)
    assert np.isclose(area(blue), 2 * .055 * .005, rtol=2e-4)
    assert np.isclose(np.ptp(green[:, :, 1]), .055, atol=1e-6)
    specs = json.loads((source.parents[3] / "original_armor_faces.json").read_text(encoding="utf-8"))
    center, up, normal = (np.asarray(specs[key]) for key in ("center_m", "panel_up", "panel_normal"))
    for side in (-1, 1):
        strip = blue[(blue[:, :, 1].mean(axis=1) - center[1]) * side > 0]
        assert np.isclose(np.ptp(strip @ up), .055, atol=2e-6)
        assert np.isclose(np.ptp(strip[:, :, 1]), .005, atol=2e-6)
        assert np.allclose((strip - center) @ normal, 0, atol=5e-6)


def test_surface_clip_preserves_geometry_and_winding():
    original = np.array([[[0., 0., 0.], [1., 0., 0.], [0., 1., 0.]]])
    inside, outside = split_region(original, [(np.array([1., 0., 0.]), .25),
                                              (np.array([0., 1., 0.]), .25)])
    combined = np.concatenate([inside, outside])
    normals = np.cross(combined[:, 1] - combined[:, 0], combined[:, 2] - combined[:, 0])
    assert np.all(normals[:, 2] > 0)
    assert np.isclose(normals[:, 2].sum() / 2, .5)
    assert np.all(inside[:, :, :2] >= .25 - 1e-9)


def test_base_and_rail_collisions_are_not_armor_hits():
    def contact(name):
        return SimpleNamespace(
            collision1=SimpleNamespace(name=name),
            collision2=SimpleNamespace(name="micro_0::base_link::body_collision"),
        )

    assert not armor_contact([contact("terrain::collision")])
    assert not armor_contact(
        [contact("enemy_base_moving_armor::rail::rail_collision_0")]
    )
    assert not armor_contact([contact("enemy_base_moving_armor::armor::carriage_housing")])
    assert armor_contact([contact("enemy_base_moving_armor::armor::armor_plate")])


def test_armor_impact_sums_contact_wrench_per_vehicle():
    def contact(first, second, force):
        wrench = SimpleNamespace(
            body_1_wrench=SimpleNamespace(
                force=SimpleNamespace(x=force[0], y=force[1], z=force[2])
            )
        )
        return SimpleNamespace(
            collision1=SimpleNamespace(name=first),
            collision2=SimpleNamespace(name=second),
            wrench=[wrench, wrench],
        )

    plate = "enemy_base_moving_armor::armor::armor_plate"
    forces = armor_impact(
        [
            contact(plate, "micro_1::base_link::body_collision", (30.0, 40.0, 0.0)),
            contact(plate, "micro_1::base_link::body_collision", (0.0, 0.0, 10.0)),
            contact("enemy_base_moving_armor::armor::carriage_housing",
                    "micro_2::base_link::body_collision", (900.0, 0.0, 0.0)),
            contact(plate, "enemy_base_moving_armor::armor::armor_plate", (500.0, 0.0, 0.0)),
        ]
    )
    # 两个接触点各 100 N（(30,40,0) 与 (0,0,10) 各两份），取最大合力而不是求和。
    assert set(forces) == {1}
    assert forces[1] == 100.0


def test_pressure_switch_separates_hard_hits_from_light_touches():
    switch = PressureSwitch(min_force_n=50.0, release_us=150000, weak_hold_us=600000)
    # 一次真正的撞击：力峰值越过门限，立刻报成功并带峰值。
    assert switch.update(0, 1000000, 40.0) is None
    hit = switch.update(0, 1010000, 340.0)
    assert hit["qualified"] is True and hit["force_n"] == 340.0
    # 同一次接触内的后续采样不再重复计数。
    assert switch.update(0, 1020000, 200.0) is None
    assert switch.update(0, 1030000, 0.0) is None
    assert switch.sweep(1030000 + 150001) == []

    # 旧式爬行接触（约 18 N）一直不达标，持续到 weak_hold_us 后报一次力度不足。
    assert switch.update(1, 2000000, 18.0) is None
    assert switch.update(1, 2500000, 18.0) is None
    weak = switch.update(1, 2610000, 18.0)
    assert weak["qualified"] is False and weak["force_n"] == 18.0
    # 报过之后同一次接触不再重复报。
    assert switch.update(1, 2700000, 18.0) is None
    assert switch.sweep(2700000 + 150001) == []

    # 分离后再撞一次会得到新的序号。
    assert switch.update(0, 3000000, 5.0) is None
    assert switch.sweep(3000000 + 150001)[0]["qualified"] is False
    assert switch.update(0, 4000000, 500.0)["sequence"] == 3


def test_pressure_switch_rejects_invalid_configuration():
    for kwargs in (
        {"min_force_n": 0.0},
        {"min_force_n": -1.0},
        {"min_force_n": float("nan")},
        {"release_us": 0},
        {"weak_hold_us": -5},
    ):
        try:
            PressureSwitch(**kwargs)
        except ValueError:
            continue
        raise AssertionError(f"应当拒绝 {kwargs}")
