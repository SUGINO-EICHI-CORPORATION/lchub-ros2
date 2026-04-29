from __future__ import annotations

from dataclasses import dataclass


@dataclass(frozen=True)
class RegisterRange:
    start: int
    end: int

    def contains_span(self, address: int, count: int) -> bool:
        last_address = address + max(count, 1) - 1
        return self.start <= address and last_address <= self.end


def parse_register_ranges(raw_ranges: list[str]) -> tuple[RegisterRange, ...]:
    parsed_ranges: list[RegisterRange] = []
    for raw_value in raw_ranges:
        value = raw_value.strip()
        if not value:
            continue
        if "-" in value:
            start_text, end_text = value.split("-", 1)
            start = int(start_text.strip(), 0)
            end = int(end_text.strip(), 0)
        else:
            start = int(value, 0)
            end = start
        if start < 0 or end < start or end > 0xFFFF:
            raise ValueError(f"invalid register range: {raw_value}")
        parsed_ranges.append(RegisterRange(start=start, end=end))
    return tuple(parsed_ranges)


def is_span_allowed(ranges: tuple[RegisterRange, ...], address: int, count: int) -> bool:
    if not ranges:
        return True
    return any(register_range.contains_span(address, count) for register_range in ranges)
