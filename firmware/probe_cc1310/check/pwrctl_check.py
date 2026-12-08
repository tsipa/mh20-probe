"""Checks the stores to AON_SYSCTL PWRCTL in the compiled application (make check).

Input: GCC's optimized GIMPLE dump of app/main.c (-fdump-tree-optimized=<file>), the code after every
inlining and constant folding, just before it is turned into instructions. There, every access to a
fixed register address is a MEM[...] of a constant address, whatever macro, helper or driverlib
inline function wrote it:

    v_8 ={v} MEM[(volatile long unsigned int *)1074331648B];      a load of PWRCTL (0x40090000)
    MEM[(volatile long unsigned int *)1074331648B] ={v} _29;      a store of _29

A store "clears" the DC/DC bits when its value has bits 0 (DCDC_EN) and 2 (DCDC_ACTIVE) zero by
construction: a constant without them, an AND with such a constant (or with a value that clears), a
cast or copy of a value that clears, or a PHI whose every argument clears. Anything else can set a
DC/DC bit.

  --clear-only        every store to PWRCTL clears (BOARD_DCDC_RUNTIME 0 and 1: the F2b store);
  --set-in PREFIX     stores that do not clear are only in functions whose name starts with PREFIX
                      (BOARD_DCDC_RUNTIME 2: dcdc_hw_set), and there is at least one (positive control).

Either way the dump must hold at least one clearing store (else the format changed and the check
would prove nothing), no PWRCTL store narrower or at an offset, and no other use of the PWRCTL address
or of its bit-band alias (0x43200000..0x4320007F): an address taken into a variable or passed to a
function could be stored through without showing up here, so it fails the check.
"""
import re
import sys

PWRCTL = 0x40090000
BITBAND = range(0x43200000, 0x43200080)  # 0x42000000 + 0x00090000 * 32 + bit * 4
DCDC_BITS = 0x5

FUNC = re.compile(r'^;; Function (\S+) ')
MEM = re.compile(r'MEM\[\((?P<type>[^)]*)\)(?P<base>-?\d+)B(?: \+ (?P<off>-?\d+)B)?\]')
STORE = re.compile(r'^\s*(?P<mem>MEM\[[^\]]*\]) =(?:\{v\})? (?P<val>[^;]+);\s*$')
DEF = re.compile(r'^\s*(?P<name>[A-Za-z_.][\w.]*) = (?P<rhs>[^;]+);\s*$')
PHI = re.compile(r'^\s*# (?P<name>[A-Za-z_.][\w.]*) = PHI <(?P<args>[^>]*)>\s*$')
NUM = re.compile(r'(?<![\w.])-?\d+(?=B?\b)')


def parse(text):
    """{function: [lines]} in dump order."""
    funcs, cur = {}, None
    for line in text.splitlines():
        m = FUNC.match(line)
        if m:
            cur = m.group(1)
            funcs[cur] = []
        elif cur is not None:
            funcs[cur].append(line)
    return funcs


def literal(tok):
    tok = tok.strip()
    if re.fullmatch(r'-?\d+B?', tok):
        return int(tok.rstrip('B')) & 0xFFFFFFFF
    return None


def clears(val, defs, seen=()):
    """The value has bits 0 and 2 zero by construction."""
    val = val.strip()
    c = literal(val)
    if c is not None:
        return c & DCDC_BITS == 0
    if val in seen or val not in defs:
        return False
    rhs = defs[val]
    seen = seen + (val,)
    if isinstance(rhs, list):  # PHI
        return bool(rhs) and all(clears(a, defs, seen) for a in rhs)
    m = re.fullmatch(r'(\S+) & (\S+)', rhs)
    if m:
        return clears(m.group(1), defs, seen) or clears(m.group(2), defs, seen)
    m = re.fullmatch(r'\([^)]*\) (\S+)', rhs)  # a cast
    if m:
        return clears(m.group(1), defs, seen)
    if re.fullmatch(r'[A-Za-z_.][\w.]*|-?\d+B?', rhs):  # a copy
        return clears(rhs, defs, seen)
    return False


def check(text, set_prefix):
    errors, clearing, setting = [], [], []
    for fn, lines in parse(text).items():
        defs = {}
        for line in lines:
            m = PHI.match(line)
            if m:
                defs[m.group('name')] = [re.sub(r'\(\d+\)$', '', a.strip()) for a in m.group('args').split(',') if a.strip()]
                continue
            m = DEF.match(line)
            if m and '={v}' not in line:
                defs[m.group('name')] = m.group('rhs').strip()
        for line in lines:
            rest = line
            for mm in MEM.finditer(line):
                addr = (int(mm.group('base')) + int(mm.group('off') or 0)) & 0xFFFFFFFF
                rest = rest.replace(mm.group(0), ' ', 1)
                if addr in BITBAND:
                    errors.append('%s: PWRCTL bit-band alias accessed: %s' % (fn, line.strip()))
                    continue
                if not PWRCTL <= addr < PWRCTL + 4:
                    continue
                s = STORE.match(line)
                if not (s and s.group('mem') == mm.group(0)):
                    continue  # a load
                if addr != PWRCTL or 'char' in mm.group('type') or 'short' in mm.group('type'):
                    errors.append('%s: partial PWRCTL store: %s' % (fn, line.strip()))
                elif clears(s.group('val'), defs):
                    clearing.append(fn)
                else:
                    setting.append(fn)
                    if set_prefix is None or not fn.startswith(set_prefix):
                        errors.append('%s: a PWRCTL store that can set a DC/DC bit: %s' % (fn, line.strip()))
            for n in NUM.findall(rest):
                v = int(n) & 0xFFFFFFFF
                if PWRCTL <= v < PWRCTL + 4 or v in BITBAND:
                    errors.append('%s: the PWRCTL address used outside a load or store: %s' % (fn, line.strip()))
    if not clearing:
        errors.append('no clearing PWRCTL store found (the F2b store): the dump format changed, the check proves nothing')
    if set_prefix is not None and not setting:
        errors.append('no PWRCTL store that sets a bit in %s* (positive control)' % set_prefix)
    return errors, clearing, setting


def main(argv):
    if len(argv) != 3 or not (argv[1] == '--clear-only' or re.fullmatch(r'--set-in=\S+', argv[1])):
        print('usage: pwrctl_check.py --clear-only DUMP | --set-in=PREFIX DUMP', file=sys.stderr)
        return 2
    prefix = argv[1].split('=', 1)[1] if argv[1].startswith('--set-in=') else None
    path = argv[2]
    with open(path, encoding='utf-8', errors='replace') as f:
        errors, clearing, setting = check(f.read(), prefix)
    for e in errors:
        print('pwrctl_check: %s: %s' % (path, e), file=sys.stderr)
    if errors:
        return 1
    print('pwrctl_check: %s: %d clearing PWRCTL store(s) in %s; %s' % (
        path, len(clearing), ', '.join(sorted(set(clearing))),
        'setting store(s) only in %s' % ', '.join(sorted(set(setting))) if setting else 'no store that can set a DC/DC bit'))
    return 0


if __name__ == '__main__':
    sys.exit(main(sys.argv))
