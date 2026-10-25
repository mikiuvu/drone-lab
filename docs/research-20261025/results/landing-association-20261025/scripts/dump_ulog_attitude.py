"""@file dump_ulog_attitude.py
@brief Dump PX4 ground-truth attitude and local position from one ULog into CSV, so the
Windows-side association probe can use the recorded exposure attitude.
@note Run with the WSL venv python that has pyulog installed. Timestamps are written verbatim;
the probe declares how they are mapped onto the companion sim clock.
"""

from pathlib import Path

from pyulog import ULog

ULG_DIR = Path("/mnt/d/Robomaster code/drone/work/landing-current-20261025/wsl-px4/"
               "run_20261025_133204")
OUT = Path("/mnt/d/Robomaster code/drone/work/landing-current-20261025")


def dump(vehicle, name, columns):
    ulg = next((ULG_DIR / ("px4_%d" % vehicle) / "log/2026-10-25").glob("*.ulg"))
    dataset = next(data for data in ULog(str(ulg)).data_list if data.name == name)
    path = OUT / ("ulog-%s-v%d.csv" % (name, vehicle))
    with path.open("w", encoding="utf-8") as handle:
        handle.write(",".join(columns) + "\n")
        count = len(dataset.data["timestamp"])
        for index in range(count):
            handle.write(",".join(repr(float(dataset.data[column][index])) for column in columns) + "\n")
    print("vehicle", vehicle, name, "rows", count, "->", path)
    return dataset


def main():
    for vehicle in range(4):
        attitude = dump(vehicle, "vehicle_attitude_groundtruth",
                        ["timestamp", "q[0]", "q[1]", "q[2]", "q[3]"])
        print("vehicle", vehicle, "attitude fields:", sorted(attitude.data.keys()))
        dump(vehicle, "vehicle_local_position_groundtruth", ["timestamp", "x", "y", "z"])


if __name__ == "__main__":
    main()
