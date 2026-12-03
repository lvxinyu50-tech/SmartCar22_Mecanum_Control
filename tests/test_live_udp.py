"""用一个本地 UDP 客户端实测真正的 --live 进程。运行前关闭 VOFA+。"""
import argparse
import math
import os
from pathlib import Path
import socket
import struct
import subprocess
import time


def receive(sock, protocol):
    packet, peer = sock.recvfrom(1024)
    assert peer == ("127.0.0.1", 1348), peer
    if protocol == "justfloat":
        assert len(packet) == 44 and packet[-4:] == bytes.fromhex("0000807f")
        channels = struct.unpack("<10f", packet[:-4])
    else:
        assert packet.endswith(b"\n")
        channels = tuple(map(float, packet.decode("ascii").strip().split(",")))
    assert len(channels) == 10 and all(map(math.isfinite, channels))
    return channels


def wait_for(sock, protocol, condition, timeout=2.0):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        channels = receive(sock, protocol)
        if condition(channels):
            return channels
    raise AssertionError("No matching telemetry before deadline")


def exercise(executable, protocol):
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as client:
        client.bind(("127.0.0.1", 1347))
        client.settimeout(3.0)
        process = subprocess.Popen([executable, "--live", "--proto", protocol],
                                   stdin=subprocess.DEVNULL, stdout=subprocess.PIPE,
                                   stderr=subprocess.STDOUT)
        def send(payload):
            client.sendto(payload, ("127.0.0.1", 1348))
        try:
            assert process.poll() is None
            receive(client, protocol)
            send(b"mode=step")
            start = time.monotonic()
            for _ in range(220):
                channels = receive(client, protocol)
                assert channels[0] == 0
            hz = 220 / (time.monotonic() - start)
            assert 85 < hz < 115, hz
            send(b"sp_kp=0.03\nsp_ki=0.29\nhd_kp=0.10\nhd_kd=0.004")
            send(b"mode=step")
            wait_for(client, protocol, lambda row: row[0] == 18 and row[1] > 15)
            send(b"mode=stop\nmode=square")
            wait_for(client, protocol, lambda row: row[0] == 0 and row[1] == 0)
            # 等编码器量化尾部消失，再显式解锁。含 NUL 和超长包应整包丢弃。
            for _ in range(80):
                receive(client, protocol)
            send(b"mode=reset")
            send(b"mode=square\x00")
            send(b"mode=square\n" + b"a" * 300)
            send(b"cmd=0.22,0,0")
            wait_for(client, protocol, lambda row: row[5] > 0.21 and row[6] > 0.18)
            send(b"mode=square")
            wait_for(client, protocol, lambda row: row[5] > 0.33)
        finally:
            process.terminate()
            output = process.communicate(timeout=3)[0].decode(errors="replace")
        for message in ("REJECT mode=step", "OK sp_kp=0.03", "OK sp_ki=0.29",
                        "OK hd_kp=0.10", "OK hd_kd=0.004", "OK mode=step",
                        "OK mode=stop", "REJECT mode=square", "OK mode=reset",
                        "OK cmd=0.22,0,0", "OK mode=square"):
            assert message in output, (message, output)
        assert output.count("REJECT datagram") >= 2, output
        assert output.count("OK mode=square") == 1, output
        print(f"{protocol}: {hz:.2f} Hz wall clock; ten channels, tuning, "
              "calibration gate, mode changes, ESTOP latch PASS")


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    executable_name = "mecanum_sim.exe" if os.name == "nt" else "mecanum_sim"
    parser.add_argument("--exe", type=Path, default=Path(__file__).resolve()
                        .parents[1] / "sim_pc" / executable_name)
    options = parser.parse_args()
    for name in ("justfloat", "firewater"):
        exercise(options.exe.resolve(), name)
