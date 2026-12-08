#!/usr/bin/env python3
"""Tiny Uxntal subset assembler, used only to make test ROMs."""
import re, sys

OPS = "BRK INC POP NIP SWP ROT DUP OVR EQU NEQ GTH LTH JMP JCN JSR STH LDZ STZ LDR STR LDA STA DEI DEO ADD SUB MUL DIV AND ORA EOR SFT".split()

def opcode(tok):
    base = tok[:3]
    if base not in OPS or base == "BRK":
        return None
    mods = tok[3:]
    if any(c not in "2kr" for c in mods):
        return None
    v = OPS.index(base)
    if "2" in mods: v |= 0x20
    if "r" in mods: v |= 0x40
    if "k" in mods: v |= 0x80
    return v

def assemble(src):
    src = re.sub(r"\([^)]*\)", " ", src)
    toks = src.split()
    for pas in (0, 1):
        out = bytearray(0x10000)
        labels = getattr(assemble, "labels", {}) if pas else {}
        scope = ""
        ptr = 0
        hi = 0
        refs = labels
        def lab(name):
            if name.startswith("&"):
                name = scope + "/" + name[1:]
            return refs.get(name, 0)
        def emit(*bs):
            nonlocal ptr, hi
            for b in bs:
                out[ptr] = b & 0xff
                ptr += 1
            hi = max(hi, ptr)
        for t in toks:
            if t.startswith("|"): ptr = int(t[1:], 16)
            elif t.startswith("@"):
                scope = t[1:]; labels[scope] = ptr
            elif t.startswith("&"): labels[scope + "/" + t[1:]] = ptr
            elif t == "BRK": emit(0)
            elif t.startswith("#"):
                h = t[1:]
                if len(h) == 2: emit(0x80, int(h, 16))
                else: v = int(h, 16); emit(0xa0, v >> 8, v)
            elif t.startswith(";"):
                v = lab(t[1:]); emit(0xa0, v >> 8, v)
            elif t.startswith("="):
                v = lab(t[1:]); emit(v >> 8, v)
            elif t.startswith(","):
                v = lab(t[1:]) - (ptr + 3); emit(0x80, v)
            elif t.startswith("?") or t.startswith("!"):
                v = lab(t[1:]) - (ptr + 3)
                emit(0x20 if t[0] == "?" else 0x40, v >> 8, v)
            elif t.startswith('"'):
                for c in t[1:]: emit(ord(c))
            elif opcode(t) is not None: emit(opcode(t))
            elif re.fullmatch(r"[0-9a-f]{2}", t): emit(int(t, 16))
            elif re.fullmatch(r"[0-9a-f]{4}", t): v = int(t, 16); emit(v >> 8, v)
            else:  # bare word = JSI call
                v = lab(t) - (ptr + 3)
                emit(0x60, v >> 8, v)
        assemble.labels = labels
    return bytes(out[0x100:hi])

if __name__ == "__main__":
    open(sys.argv[2], "wb").write(assemble(open(sys.argv[1]).read()))
