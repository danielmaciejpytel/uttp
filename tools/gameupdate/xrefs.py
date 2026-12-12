"""Who calls a function, and who references a piece of data, in the game executable.

    python xrefs.py --db <file.sqlite> --label 251 --exe <Cyberpunk2077.exe> --calls 0x30C740 [0x...]
    python xrefs.py --db <file.sqlite> --label 251 --exe <Cyberpunk2077.exe> --refs  0x4F81E30 [0x...]

--calls  every `call rel32` / `jmp rel32` in the code section whose target is the address
--refs   every instruction in the code section with a RIP-relative operand that points at the address
         (lea / mov / cmp ... [rip+disp32]); also 8-byte pointers to it in the data sections (vtables, tables)

A candidate found by the byte scan is confirmed by decoding the function that holds it from its start: only hits
that are a real instruction are printed as "ok"; the others are printed as "unconfirmed" (no function range holds
them, or the decode does not reach them).

numpy and capstone have to be importable (set PYTHONPATH to the folder that holds them).
"""
import argparse
import os
import sqlite3
import struct
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from addr_index import PeImage, check_label, function_parts  # noqa: E402

try:
    import numpy as np
    import capstone
    from capstone import x86_const as xc
except ImportError:  # pragma: no cover
    raise SystemExit('numpy and capstone have to be importable; add their folder to PYTHONPATH')


def text_section(pe):
    for idx, name, va, vsize, rptr, rsize, chars in pe.sections:
        if name == '.text':
            return va, rptr, min(vsize, rsize)
    raise SystemExit('no .text section')


def scan_calls(pe, targets):
    """{target: [(site_rva, kind)]} for E8 / E9 rel32 whose destination is a target."""
    va, rptr, size = text_section(pe)
    buf = np.frombuffer(pe.data, dtype=np.uint8, count=size, offset=rptr)
    out = {t: [] for t in targets}
    for opcode, kind in ((0xE8, 'call'), (0xE9, 'jmp')):
        pos = np.nonzero(buf[:-4] == opcode)[0]
        rel = (buf[pos + 1].astype(np.int64) | (buf[pos + 2].astype(np.int64) << 8) | (buf[pos + 3].astype(np.int64) << 16)
               | (buf[pos + 4].astype(np.int64) << 24))
        rel = np.where(rel >= 0x80000000, rel - 0x100000000, rel)
        dest = va + pos + 5 + rel
        for t in targets:
            for p in pos[dest == t]:
                out[t].append((int(va + p), kind))
    return out


def scan_rip_refs(pe, targets):
    """{target: [disp_rva]}: positions in .text of a disp32 that reaches the target for an instruction ending 0, 1,
    2 or 4 bytes after the displacement (no immediate, imm8, imm16, imm32)."""
    va, rptr, size = text_section(pe)
    buf = np.frombuffer(pe.data, dtype=np.uint8, count=size, offset=rptr)
    n = size - 3
    disp = (buf[0:n].astype(np.int64) | (buf[1:n + 1].astype(np.int64) << 8) | (buf[2:n + 2].astype(np.int64) << 16)
            | (buf[3:n + 3].astype(np.int64) << 24))
    disp = np.where(disp >= 0x80000000, disp - 0x100000000, disp)
    base = va + np.arange(n, dtype=np.int64) + 4
    out = {t: [] for t in targets}
    for tail in (0, 1, 2, 4):
        dest = base + tail + disp
        for t in targets:
            for p in np.nonzero(dest == t)[0]:
                out[t].append(int(va + p))
    for t in out:
        out[t] = sorted(set(out[t]))
    return out


def scan_pointers(pe, targets):
    """{target: [rva]}: 8-byte little-endian pointers (image base + target) in the non-code sections."""
    out = {t: [] for t in targets}
    for idx, name, va, vsize, rptr, rsize, chars in pe.sections:
        if name in ('.text', '.rsrc', '.reloc', '.pdata'):
            continue
        size = min(vsize, rsize) & ~7
        if size <= 0:
            continue
        arr = np.frombuffer(pe.data, dtype='<u8', count=size // 8, offset=rptr)
        for t in targets:
            for i in np.nonzero(arr == pe.image_base + t)[0]:
                out[t].append(int(va + 8 * i))
    return out


class Confirm:
    def __init__(self, pe, cur, label):
        self.pe, self.cur, self.label = pe, cur, label
        self.md = capstone.Cs(capstone.CS_ARCH_X86, capstone.CS_MODE_64)
        self.md.detail = True
        self.cache = {}

    def insns_of_part(self, begin, end):
        key = (begin, end)
        if key not in self.cache:
            code = self.pe.read(begin, end - begin)
            self.cache[key] = list(self.md.disasm(code, self.pe.image_base + begin)) if code else []
        return self.cache[key]

    def find(self, rva):
        """(function begin, instruction) that covers the address, or (function begin or None, None)."""
        parts = function_parts(self.cur, self.label, rva)
        if not parts:
            return None, None
        for b, e in parts:
            if b <= rva < e:
                for insn in self.insns_of_part(b, e):
                    r = insn.address - self.pe.image_base
                    if r <= rva < r + insn.size:
                        return parts[0][0], insn
                    if r > rva:
                        break
        return parts[0][0], None

    def name(self, rva):
        rows = self.cur.execute('SELECT hash, symbol FROM sym_%s WHERE rva=?' % self.label, (rva,)).fetchall()
        return ' '.join('hash 0x%08X%s' % (h, ' ' + s if s else '') for h, s in rows)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--db', required=True)
    ap.add_argument('--label', required=True)
    ap.add_argument('--exe', required=True)
    g = ap.add_mutually_exclusive_group(required=True)
    g.add_argument('--calls', nargs='+')
    g.add_argument('--refs', nargs='+')
    a = ap.parse_args()
    label = check_label(a.label)
    pe = PeImage(a.exe)
    con = sqlite3.connect(a.db)
    cf = Confirm(pe, con.cursor(), label)
    base = pe.image_base
    if a.calls:
        targets = [int(x, 0) for x in a.calls]
        hits = scan_calls(pe, targets)
        for t in targets:
            print('== calls / jumps to 0x%X  %s' % (t, cf.name(t)))
            for site, kind in sorted(hits[t]):
                fn, insn = cf.find(site)
                ok = (insn is not None and insn.address - base == site and insn.mnemonic == kind
                      and insn.operands and insn.operands[0].type == xc.X86_OP_IMM and insn.operands[0].imm - base == t)
                where = ('in function 0x%X (+0x%X) %s' % (fn, site - fn, cf.name(fn))) if fn is not None else 'no function range'
                print('  %s 0x%X  %s  %s' % (kind, site, 'ok' if ok else 'unconfirmed', where))
            print('  %d hit(s)' % len(hits[t]))
    else:
        targets = [int(x, 0) for x in a.refs]
        hits = scan_rip_refs(pe, targets)
        ptrs = scan_pointers(pe, targets)
        for t in targets:
            print('== references to 0x%X  %s' % (t, cf.name(t)))
            shown = 0
            for disp_rva in hits[t]:
                fn, insn = cf.find(disp_rva)
                ok = False
                text = ''
                if insn is not None:
                    for op in insn.operands:
                        if op.type == xc.X86_OP_MEM and op.mem.base == xc.X86_REG_RIP \
                                and insn.address + insn.size + op.mem.disp - base == t:
                            ok = True
                    text = '%s %s' % (insn.mnemonic, insn.op_str)
                if not ok and fn is not None:
                    continue   # a byte coincidence inside a decoded function
                site = (insn.address - base) if insn is not None else disp_rva
                where = ('in function 0x%X (+0x%X) %s' % (fn, site - fn, cf.name(fn))) if fn is not None else 'no function range'
                print('  0x%X  %s  %s  %s' % (site, 'ok' if ok else 'unconfirmed', text, where))
                shown += 1
            for p in ptrs[t]:
                print('  pointer at 0x%X  %s' % (p, cf.name(p)))
            print('  %d code reference(s), %d pointer(s)' % (shown, len(ptrs[t])))
    con.close()


if __name__ == '__main__':
    main()
