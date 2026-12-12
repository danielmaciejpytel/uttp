"""Disassembly of a piece of the game executable, with the address index as annotation.

    python disasm.py --db <file.sqlite> --label 251 --exe <Cyberpunk2077.exe> --rva 0x189C120 [--count 40 | --bytes 200 | --function]

--function reads the whole function that holds the address (range from the exception directory).
--follow N   follows a leading unconditional jump N times first (thunks), printing each hop.
Call and jump targets, and RIP-relative operands, are shown as RVAs; a target that the address table of the build
lists is followed by its hash (and symbol when there is one).

The capstone package has to be importable (set PYTHONPATH to the folder that holds it).
"""
import argparse
import os
import sqlite3
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from addr_index import PeImage, check_label, function_parts, function_range  # noqa: E402

try:
    import capstone
    from capstone import x86_const as xc
except ImportError:  # pragma: no cover
    raise SystemExit('the capstone package is not importable; add its folder to PYTHONPATH')


class Annotator:
    def __init__(self, db, label):
        self.con = sqlite3.connect(db) if db else None
        self.label = check_label(label) if label else None

    def name(self, rva):
        if not self.con:
            return ''
        rows = self.con.execute('SELECT hash, symbol FROM sym_%s WHERE rva=?' % self.label, (rva,)).fetchall()
        if not rows:
            return ''
        return '  ; ' + ' | '.join('hash 0x%08X%s' % (h, ' ' + s if s else '') for h, s in rows)

    def function_range(self, rva):
        if not self.con:
            return None
        return function_range(self.con.cursor(), self.label, rva)

    def function_parts(self, rva):
        if not self.con:
            return []
        return function_parts(self.con.cursor(), self.label, rva)


def make_md():
    md = capstone.Cs(capstone.CS_ARCH_X86, capstone.CS_MODE_64)
    md.detail = True
    return md


def rip_targets(insn, base):
    """RVAs referenced by the instruction: branch targets and RIP-relative memory operands."""
    out = []
    for op in insn.operands:
        if op.type == xc.X86_OP_IMM and (insn.group(xc.X86_GRP_JUMP) or insn.group(xc.X86_GRP_CALL)):
            out.append(('branch', op.imm - base))
        elif op.type == xc.X86_OP_MEM and op.mem.base == xc.X86_REG_RIP:
            out.append(('mem', insn.address + insn.size + op.mem.disp - base))
    return out


def disassemble(pe, md, ann, rva, max_bytes, max_count, stop_at_ret=False, out=sys.stdout):
    base = pe.image_base
    code = pe.read(rva, max_bytes)
    if code is None:
        print('0x%X is not inside a section of the file' % rva, file=out)
        return []
    insns = []
    for insn in md.disasm(code, base + rva):
        r = insn.address - base
        notes = ''
        for kind, t in rip_targets(insn, base):
            notes += '  -> 0x%X%s' % (t, ann.name(t))
        print('%08X  %-24s %-8s %s%s' % (r, insn.bytes.hex(), insn.mnemonic, insn.op_str, notes), file=out)
        insns.append(insn)
        if max_count and len(insns) >= max_count:
            break
        if stop_at_ret and insn.mnemonic in ('ret', 'int3'):
            break
    return insns


def follow_thunks(pe, md, ann, rva, hops, out=sys.stdout):
    """Follows `jmp rel32` at the address up to `hops` times; returns the final RVA."""
    base = pe.image_base
    for _ in range(hops):
        code = pe.read(rva, 16)
        if not code:
            break
        first = next(md.disasm(code, base + rva), None)
        if first is None or first.mnemonic != 'jmp' or first.operands[0].type != xc.X86_OP_IMM:
            break
        target = first.operands[0].imm - base
        print('thunk 0x%X: jmp 0x%X%s' % (rva, target, ann.name(target)), file=out)
        rva = target
    return rva


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--db')
    ap.add_argument('--label')
    ap.add_argument('--exe', required=True)
    ap.add_argument('--rva', required=True)
    ap.add_argument('--count', type=int, default=0)
    ap.add_argument('--bytes', type=int, default=0)
    ap.add_argument('--function', action='store_true')
    ap.add_argument('--follow', type=int, default=0)
    a = ap.parse_args()
    pe = PeImage(a.exe)
    ann = Annotator(a.db, a.label)
    md = make_md()
    rva = int(a.rva, 0)
    if a.follow:
        rva = follow_thunks(pe, md, ann, rva, a.follow)
    print('== 0x%X%s' % (rva, ann.name(rva)))
    if a.function:
        parts = ann.function_parts(rva)
        if not parts:
            print('no function range holds 0x%X; reading up to the first ret' % rva)
            disassemble(pe, md, ann, rva, 4096, 0, stop_at_ret=True)
        else:
            print('function 0x%X..0x%X, %d range(s), %d bytes' % (parts[0][0], parts[-1][1], len(parts),
                                                                  sum(e - b for b, e in parts)))
            for b, e in parts:
                if len(parts) > 1:
                    print('-- range 0x%X..0x%X' % (b, e))
                disassemble(pe, md, ann, b, e - b, 0)
    else:
        n = a.bytes or (a.count * 15 if a.count else 160)
        disassemble(pe, md, ann, rva, n, a.count)


if __name__ == '__main__':
    main()
