"""Exercise the production P4 timestamp decoder and CAN clock filter off-device."""

import shutil
import subprocess
from pathlib import Path

from tools.precommit_checks import compiler_environment

ROOT = Path(__file__).resolve().parents[2]


def test_s3_clock_sync(tmp_path):
    cpp = tmp_path / "s3_clock.cpp"
    cpp.write_text(
        r'''
#include <cassert>
#include "ESP32-P4/src/tasks/s3_can_rx/S3ClockSync.h"
#include "ESP32-S3/src/hal/Crc16.h"
#include "ESP32-S3/src/hal/P4ClockSync.h"

static void encode(uint8_t* dst, uint64_t us) {
    for (int i = 5; i >= 0; --i) {
        dst[i] = uint8_t(us);
        us >>= 8;
    }
}

int main() {
    constexpr uint64_t s3 = 0x1234abcdffffULL;
    uint8_t packet[49]{};
    uint8_t meta[8]{};
    encode(packet + 42, s3);
    packet[48] = meta[0] = 0xef;
    const auto crc = crc16Ccitt(packet, 49);
    meta[6] = uint8_t(crc >> 8);
    meta[7] = uint8_t(crc);
    assert(!S3ClockSync::sampleTime(packet, meta)); // legacy
    meta[5] = 1;
    assert(S3ClockSync::sampleTime(packet, meta) == s3);
    ++meta[0];
    assert(!S3ClockSync::sampleTime(packet, meta)); // wrong batch
    --meta[0];
    packet[47] ^= 1;
    assert(!S3ClockSync::sampleTime(packet, meta));

    uint8_t tactile[47 + 7]{};
    uint8_t stamp[8] = {0xff};
    encode(stamp + 1, s3 - 5000);
    memcpy(tactile + 47, stamp, 7);
    stamp[7] = uint8_t(crc16Ccitt(tactile, sizeof(tactile)));
    assert(S3ClockSync::tactileTime(tactile, 255, stamp) == s3 - 5000);
    assert(!S3ClockSync::tactileTime(tactile, 0, stamp));
    tactile[22] ^= 1;
    assert(!S3ClockSync::tactileTime(tactile, 255, stamp));

    S3ClockSync clock{};
    P4ClockSync direct{};
    uint8_t reply[8]{};
    uint8_t update[8]{};
    constexpr uint64_t p4 = 0xffffff00ULL;
    auto t = clock.align(s3, p4);
    assert(t.s3Us == s3 && !t.p4Us && !t.rttUs);
    clock.startProbe(reply, p4);
    direct.request(reply, s3 + 4000);
    encode(reply + 2, s3 + 4000);
    ++reply[1];
    assert(!clock.receiveReply(reply, p4 + 200, update));
    assert(!clock.align(s3 + 100, p4 + 300).p4Us);
    --reply[1];
    assert(clock.receiveReply(reply, p4 + 1000, update));
    assert(!clock.receiveReply(reply, p4 + 1100, update)); // duplicate
    ++update[1];
    direct.update(update, s3 + 4600);
    assert(!direct.alignedUs(s3 + 4000, s3 + 4600));
    --update[1];
    direct.update(update, s3 + 4800);
    t = clock.align(s3 + 4000, p4 + 4000);
    assert(t.p4Us == p4 + 500 && t.rttUs == 1000);
    const auto scan = clock.convert(s3 - 5000, p4 + 4000);
    assert(scan.p4Us == p4 - 8500 && clock.lastSampleUs == s3 + 4000);
    assert(scan.p4Us == direct.alignedUs(s3 - 5000, s3 + 4800));

    clock.startProbe(reply, p4 + 6000);
    direct.request(reply, s3 + 13000);
    encode(reply + 2, s3 + 13000);
    assert(clock.receiveReply(reply, p4 + 10000, update));
    direct.update(update, s3 + 15000);
    t = clock.align(s3 + 12000, p4 + 12000);
    assert(t.p4Us == p4 + 8500 && t.rttUs == 1000); // retain lower RTT
    assert(t.p4Us == direct.alignedUs(s3 + 12000, s3 + 15000) && direct.rttUs == 1000);
    auto expired = direct;
    assert(!expired.alignedUs(s3 + 1505000, s3 + 1506000));
    clock.startProbe(reply, 150);
    direct.request(reply, s3 + 16000); // P4 restarted
    assert(!direct.alignedUs(s3 + 12000, s3 + 17000));
    update[1] = reply[1];
    direct.update(update, s3 + 37000); // late
    assert(!direct.expiresUs);
    assert(!clock.align(s3 + 12000, p4 + 70000).p4Us); // backlog
    assert(!clock.align(s3 + 100000, p4 + 70001).p4Us); // future
    assert(!clock.align(s3 + 2000000, p4 + 2000000).p4Us); // expired

    clock.reset();
    clock.align(1000, 1000000);
    clock.startProbe(reply, 1000000);
    encode(reply + 2, 5000);
    assert(!clock.receiveReply(reply, 1006001, update));
    assert(!clock.align(5000, 1006500).p4Us); // too slow
    clock.startProbe(reply, 1007000);
    encode(reply + 2, 9000);
    assert(clock.receiveReply(reply, 1008000, update));
    assert(clock.align(9000, 1009000).p4Us == 1007500);
    t = clock.align(100, 1010000); // S3 restarted
    assert(t.s3Us == 100 && !t.p4Us && !t.rttUs);
}
''',
        encoding="utf-8",
    )
    env = compiler_environment()
    compiler = next(
        path for name in ("g++", "clang++", "cl")
        if (path := shutil.which(name, path=env.get("PATH")))
    )
    executable = tmp_path / "s3_clock.exe"
    crc = ROOT / "ESP32-P4/src/config/protocol/Crc16Ccitt.cpp"
    if Path(compiler).name.lower() in ("cl", "cl.exe"):
        args = [compiler, "/std:c++17", "/EHsc", "/utf-8", f"/I{ROOT}", str(cpp),
                str(crc), f"/Fe{executable}"]
    else:
        args = [compiler, "-std=c++17", f"-I{ROOT}", str(cpp), str(crc), "-o", str(executable)]
    subprocess.run(args, check=True, env=env, cwd=tmp_path, timeout=120)
    subprocess.run([str(executable)], check=True, env=env, cwd=tmp_path, timeout=10)
