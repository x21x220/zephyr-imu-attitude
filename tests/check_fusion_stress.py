"""Verify two Fusion stalls against the serial output of the Zephyr QEMU build."""

import argparse
import re
import subprocess
from pathlib import Path


def verify(data):
    events = [
        (name.decode(), int(detail))
        for name, detail in re.findall(rb"EVENT,(TEST_FUSION_PAUSE|RING_FULL|SAMPLE_GAP),(\d+)", data)
    ]
    stats = [
        tuple(map(int, record.split(b",")))
        for record in re.findall(rb"STATS,([\d,]+)\r?\n", data)
        if len(record.split(b",")) == 9
    ]
    pose_sequences = [int(seq) for seq in re.findall(rb"DATA,(\d+),-?\d+,-?\d+,-?\d+", data)]

    expected = ["TEST_FUSION_PAUSE", "RING_FULL", "SAMPLE_GAP"] * 2
    assert [name for name, _ in events] == expected, f"Unexpected event sequence: {events}"
    skipped = [detail for name, detail in events if name == "SAMPLE_GAP"]
    assert all(count > 0 for count in skipped)
    assert len(stats) >= 22 and all(row[1] > last[1] for last, row in zip(stats, stats[1:]))
    assert stats[-1][7] == sum(skipped), (stats[-1], skipped)
    assert all(row[8] == 0 for row in stats), "UART message queue dropped a record"
    assert all(a < b for a, b in zip(pose_sequences, pose_sequences[1:]))
    assert len(pose_sequences) >= 175 and pose_sequences[-1] > 21 * 120
    print(f"Two stalls produced {skipped[0]} and {skipped[1]} dropped frames.")
    print(f"Sensor kept sampling and UART recovered through pose sequence {pose_sequences[-1]}.")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("qemu", type=Path)
    parser.add_argument("elf", type=Path)
    args = parser.parse_args()
    cmd = [
        str(args.qemu.resolve()), "-machine", "mps2-an386", "-cpu", "cortex-m4",
        "-nographic", "-monitor", "none", "-serial", "stdio", "-kernel", str(args.elf.resolve()),
    ]
    with subprocess.Popen(cmd, stdin=subprocess.DEVNULL, stdout=subprocess.PIPE,
                          stderr=subprocess.STDOUT) as emulator:
        try:
            data, _ = emulator.communicate(timeout=24)
        except subprocess.TimeoutExpired:
            emulator.kill()
            data, _ = emulator.communicate()
        else:
            raise RuntimeError(f"QEMU stopped early with code {emulator.returncode}:\n"
                               f"{data.decode(errors='replace')}")
    verify(data)


if __name__ == "__main__":
    main()
