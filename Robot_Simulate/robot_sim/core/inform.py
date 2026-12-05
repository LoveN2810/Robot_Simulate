# -*- coding: utf-8 -*-
"""
Bộ xử lý ngôn ngữ lập trình INFORM (một phần con dùng cho thí nghiệm):
MOVJ, MOVL, DOUT, PULSE, TIMER, WAIT, JUMP, CALL, IF, *label, NOP, END.
Tra cứu điểm Pxxx do robot.py quản lý.
"""
from __future__ import annotations

import re

TOKEN_SPEED = re.compile(r"V\s*=\s*([0-9.]+)", re.I)


def strip_comment(line: str) -> str:
    i = line.find(";")
    return line[:i] if i >= 0 else line


class Instr:
    """Một chỉ thị INFORM."""
    __slots__ = ("lineno", "op", "line", "arg", "speed", "label", "prev_job")

    def __init__(self, lineno: int, op: str, line: str, arg: str,
                 speed: float, label: str = ""):
        self.lineno = lineno
        self.op = op            # không tên chuẩn hóa
        self.line = line.strip()
        self.arg = arg          # chuỗi tham số phía sau op
        self.speed = speed      # V= nếu ghi
        self.label = label      # cho nhãn *xxx

    def __repr__(self):
        return f"<{self.lineno} {self.line}>"


class ParseError(ValueError):
    pass


def _is_label(tok: str) -> bool:
    return tok.startswith("*")


def parse_job(text: str):
    """Nội dung văn bản chương trình → list[Instr].
    Dòng trùng lặp trắng / chú thích bị bỏ. 'NOP' '- END' bắt buộc."""
    if isinstance(text, str):
        lines_raw = text.splitlines()
    else:
        lines_raw = list(text)

    instrs = []
    for i, raw in enumerate(lines_raw, 1):
        line = strip_comment(raw).strip()
        if not line:
            continue
        toks = line.replace(",", " ").split()
        head = toks[0].upper().rstrip()

        if _is_label(head):
            label = head[1:].strip()
            if not label:
                raise ParseError(f"Dòng {i}: nhãn rỗng '*{head[1:]}'")
            instrs.append(Instr(i, "LABEL", line, label, 0.0, label))
            continue

        if head in ("NOP", "END"):
            instrs.append(Instr(i, head, line, "", 0.0))
            continue

        # bỏ dấu "/EO" hoặc "/v=..." gắn cuối dòng — bỏ cho mô phỏng
        rest = " ".join(toks[1:])
        for junk in ("/EO", "/READY", "/JAN"):
            rest = rest.replace(junk, "")
        vm = TOKEN_SPEED.search(rest)
        speed = float(vm.group(1)) if vm else None
        arg = TOKEN_SPEED.sub("", rest).strip()

        instrs.append(Instr(i, head, line, arg, speed if speed is not None else 0.0))
    return instrs
