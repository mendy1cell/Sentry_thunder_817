#!/usr/bin/env python3
"""Shared CRC16 helper for the bash test/QA scripts in this directory.

Single source of truth for the wire-protocol CRC16 that scripts/smoke.sh,
scripts/pty_serial_harness.sh and scripts/bridge_e2e.sh used to embed inline.
Algorithm is byte-identical to those inline copies AND to src C++ crc.cpp:

    reflected polynomial 0x8408, init 0xFFFF, no final xor.

The wire protocol is frozen — do NOT change any CRC parameter here (poly/init/
reflection/xorout). Scripts import this module by absolute file path:

    spec = importlib.util.spec_from_file_location("crc16", sys.argv[N])
    crc16 = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(crc16)

so they keep working when invoked from any CWD.
"""


def crc16_reflected(data: bytes) -> int:
    """CRC16（反射多项式 0x8408, init 0xFFFF, 无最终异或）—— 与 crc.cpp 字节级一致。"""
    crc = 0xFFFF
    for byte in data:
        crc ^= byte
        for _ in range(8):
            crc = (crc >> 1) ^ 0x8408 if crc & 1 else crc >> 1
    return crc
