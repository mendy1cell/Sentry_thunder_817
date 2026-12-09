"""Deterministic Markdown renderer for parsed MCU protocol models."""

from __future__ import annotations

from scripts.mcu_protocol_models import ProtocolSchema, Validity, WireType


def _validity(validity: Validity) -> str:
    parts: list[str] = []
    if validity.allowed is not None:
        parts.append(f"allowed={list(validity.allowed)}")
    if validity.minimum is not None:
        minimum = validity.minimum
        parts.append(f"min={int(minimum) if minimum.is_integer() else minimum}")
    if validity.maximum is not None:
        maximum = validity.maximum
        parts.append(f"max={int(maximum) if maximum.is_integer() else maximum}")
    if validity.finite is not None:
        parts.append(f"finite={validity.finite}")
    return ", ".join(parts)


def render_field_map(schema: ProtocolSchema) -> str:
    authority = schema.authority
    source_files = {source.name: source for source in authority.source_files}
    transport = schema.transport
    framing = schema.framing
    crc = framing.crc16
    lines = [
        "# MCU Field Map",
        "",
        f"Schema version: `{schema.schema_version}`.",
        "",
        (
            "This contract freezes the owner-approved deployed source implementation schema. "
            "It is not a firmware-binary version and is not captured physical serial traffic. "
            "Production remains blocked on Task 3 live device, firmware, and time identity."
        ),
        "",
        "## Authority",
        "",
        f"- Manifest: `{authority.manifest}` (Task 22)",
        f"- Authoritative Git commit: `{authority.authoritative_commit}`",
        f"- Owner assertion: {authority.owner_assertion}",
        f"- `packet.hpp` SHA-256: `{source_files['packet.hpp'].sha256}`",
        f"- `crc.cpp` SHA-256: `{source_files['crc.cpp'].sha256}`",
        f"- `rm_serial_driver.cpp` SHA-256: `{source_files['rm_serial_driver.cpp'].sha256}`",
        (
            "- ABI caveat: packed C++ layout and bit ordering were compiler-probed on this host "
            "against both byte-identical read-only `packet.hpp` trees; future codecs must use "
            "explicit byte operations, never packed-struct reinterpretation."
        ),
        "",
        "## Transport And Framing",
        "",
        (
            f"- Serial: {transport.baud_rate} baud, parity `{transport.parity}`, "
            f"stop bits `{transport.stop_bits}`, flow control `{transport.flow_control}`."
        ),
        f"- Data bits: `{transport.data_bits_status}` (no value is guessed).",
        (
            f"- Byte order: `{framing.byte_order}` integers and IEEE-754 binary32 floats; "
            "C++ `bool` occupies one byte."
        ),
        (
            f"- CRC16: `{crc.algorithm}`, init `{crc.init:#06x}`, no final XOR; "
            "reflected lookup update over every byte except the final two; checksum low byte then high byte."
        ),
        "",
        "## Packet Fields",
        "",
    ]
    for packet in schema.packets:
        lines.extend(
            [
                f"### {packet.name} (`{packet.direction}`, header `{packet.header:#04x}`, {packet.length} bytes)",
                "",
                "| Field | Offset | Bits/width | Type | Signed | Endian | Scale | Unit | Validity | Source symbol |",
                "|---|---:|---:|---|---|---|---:|---|---|---|",
            ]
        )
        for field in packet.fields:
            if field.wire_type is WireType.BITFIELD:
                if field.bit_offset is None or field.bit_width is None:
                    raise ValueError(field.name)
                bits = (
                    f"bits {field.bit_offset}..{field.bit_offset + field.bit_width - 1}"
                )
            else:
                bits = f"{field.width} B"
            validity = _validity(field.validity)
            lines.append(
                f"| `{field.name}` | {field.offset} | {bits} | `{field.wire_type}` | "
                + f"{field.signed} | `{field.endian}` | {field.scale} | `{field.unit}` | "
                + f"{validity} | `{field.source.symbol}` |"
            )
        if packet.name == "all_robot_hp":
            lines.extend(
                [
                    "",
                    (
                        "> RM2027 note: wire layout is unchanged, and enemy per-robot HP fields "
                        "are populated as `0` by the MCU (only outpost/base and ally HP are active)."
                    ),
                ]
            )
        lines.append("")
    lines.extend(
        [
            "## HERO Mapping",
            "",
            "| Destination | Status | Source | Dependency / reason |",
            "|---|---|---|---|",
        ]
    )
    mapping = schema.hero_mapping
    for entry in mapping.ros_fields:
        detail = entry.dependency or entry.reason or entry.reason_code or "none"
        source = entry.source or entry.candidate_source or "none"
        lines.append(
            f"| `{entry.destination}` | `{entry.status}` | `{source}` | {detail} |"
        )
    lines.extend(["", "### Unsupported Capabilities", ""])
    for entry in mapping.unsupported_capabilities:
        lines.append(f"- `{entry.name}`: `{entry.reason_code}`; {entry.behavior}.")
    lines.extend(["", "### Normalized Chassis Command", ""])
    for entry in mapping.chassis_twist:
        lines.append(
            f"- `{entry.source}` -> `{entry.packet_field}`: exact; "
            + "Task 7/8 enforce bounds and watchdog."
        )
    lines.extend(
        [
            "",
            (
                "Unsupported fields are not published and remain unavailable; emit the recorded diagnostic reason. "
                "Never zero/default an unsupported field and never publish a partially misleading `Refree` message "
                "before all dependencies for its mapped subset, including team color for conditional HP, are known."
            ),
            "",
        ]
    )
    return "\n".join(lines)
