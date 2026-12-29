#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
#
# Converts the kernel-side sequences of Samsung's Exynos 9810 system power
# modes (flexpmu_cal_system_exynos9810.h of the Galaxy S9 kernel, GPL-2.0)
# into drivers/soc/samsung/exynos9810-pm-tables.h. From the top of the tree:
#
#   python3 scripts/<this script> flexpmu_cal_system_exynos9810.h \
#           [flexpmu_cal_local_exynos9810.h] > \
#           drivers/soc/samsung/exynos9810-pm-tables.h
#
# The second header (same directory of Samsung's tree) only names the power
# domains in the comments.
#
# Only the first half of the header is read, the part inside its leading
# "#ifndef ACPM_FRAMEWORK" (the rest is the APM firmware's own sequencer and
# is not run by the kernel), and of it only the lists that stock's
# pmucal_system_init() and its SYS_SLEEP mode use: pmucal_lpm_init and
# enter_sleep, save_sleep, exit_sleep and earlywkup_sleep. Every
# PMUCAL_SEQ_DESC() row is kept, in order, with its fields evaluated:
# {type, base, offset, mask, value, cond base, cond offset, cond mask,
# cond value, name}.
#
# Two things are added, both only to pmucal_lpm_init (which the driver does
# not run unless asked):
#  - EXYNOS9810_PM_SKIP on the rows that touch the G3D, audio, shortstop,
#    PS_HOLD or DCF registers, by name or by block; the driver leaves them out
#    unless told otherwise.
#  - for a row in a block that stock only touches while one of the PMU's
#    power domains is on (a condition "<DOMAIN>_STATUS & 0xf == 0xf" on the
#    same block anywhere in the kernel-side lists), that domain's STATUS
#    offset, so that the driver does not write a block that is powered off.
#    Stock runs the list once at boot, when the bootloader has left them on.
#
# The distinct physical bases are listed with the size to map: their highest
# offset in these lists + 4 (+ 8 for WRITE_WAIT, which polls offset + 4),
# rounded up to 4 KiB.

import ast
import os
import re
import sys

LISTS = ('pmucal_lpm_init', 'enter_sleep', 'save_sleep', 'exit_sleep',
         'earlywkup_sleep')
SLEEP_LISTS = {'enter': 'enter_sleep', 'save': 'save_sleep',
               'exit': 'exit_sleep', 'early_wakeup': 'earlywkup_sleep'}

# what stock's pmucal_rae_handle_seq() and pmucal_rae_save_seq() /
# pmucal_rae_restore_seq() know (pmucal_rae.c); anything else is an error
HANDLE_TYPES = {'PMUCAL_READ', 'PMUCAL_WRITE', 'PMUCAL_COND_READ',
                'PMUCAL_COND_WRITE', 'PMUCAL_WAIT', 'PMUCAL_WRITE_WAIT',
                'PMUCAL_WRITE_RETURN', 'PMUCAL_DELAY'}
SAVE_TYPES = {'PMUCAL_READ', 'PMUCAL_COND_READ', 'PMUCAL_SAVE_RESTORE',
              'PMUCAL_COND_SAVE_RESTORE', 'PMUCAL_WAIT', 'PMUCAL_WRITE',
              'PMUCAL_CHECK_SKIP', 'PMUCAL_COND_CHECK_SKIP'}
COND_TYPES = {'PMUCAL_COND_READ', 'PMUCAL_COND_WRITE',
              'PMUCAL_COND_SAVE_RESTORE', 'PMUCAL_COND_CHECK_SKIP'}

PMU = 0x14060000

# pmucal_lpm_init rows the driver leaves out by default: (reason, test)
SKIP_RULES = (
    ('G3D', lambda r: 'G3D' in r['name'] or (r['base'] >> 16) in (0x1740, 0x1741)),
    ('AUD', lambda r: 'AUD' in r['name'] or (r['base'] >> 16) in (0x17c0, 0x17c1)),
    ('shortstop', lambda r: 'SHORTSTOP' in r['name']),
    ('PS_HOLD', lambda r: 'PS_HOLD' in r['name']),
    ('DCF', lambda r: 'DCF' in r['name'] or (r['base'] >> 16) in (0x16a0, 0x16a1)),
)


def die(msg):
    sys.stderr.write('exynos9810-pm-tables: %s\n' % msg)
    sys.exit(1)


def kernel_half(text):
    """The lines inside the header's leading #ifndef ACPM_FRAMEWORK."""
    lines = text.splitlines()
    first = next((i for i, l in enumerate(lines) if l.strip()), None)
    if first is None or lines[first].strip() != '#ifndef ACPM_FRAMEWORK':
        die('the header does not start with #ifndef ACPM_FRAMEWORK')
    depth = 0
    for i in range(first, len(lines)):
        s = lines[i].strip()
        if s.startswith('#if'):
            depth += 1
        elif s.startswith('#endif'):
            depth -= 1
            if depth == 0:
                return '\n'.join(lines[first + 1:i])
        elif s.startswith('#else') or s.startswith('#elif'):
            if depth == 1:
                return '\n'.join(lines[first + 1:i])
    die('no end to #ifndef ACPM_FRAMEWORK')


def split_args(s):
    args, depth, cur, quoted = [], 0, '', False
    for c in s:
        if quoted:
            cur += c
            if c == '"':
                quoted = False
            continue
        if c == '"':
            quoted = True
        elif c == '(':
            depth += 1
        elif c == ')':
            depth -= 1
        elif c == ',' and depth == 0:
            args.append(cur.strip())
            cur = ''
            continue
        cur += c
    args.append(cur.strip())
    return args


def evaluate(expr):
    """A C integer constant expression of the header, as a u32."""
    src = re.sub(r'\b(0[xX][0-9a-fA-F]+|\d+)[uUlL]*\b', r'\1', expr)

    def ev(n):
        if isinstance(n, ast.Expression):
            return ev(n.body)
        if isinstance(n, ast.Constant) and isinstance(n.value, int):
            return n.value
        if isinstance(n, ast.UnaryOp) and isinstance(n.op, ast.Invert):
            return ~ev(n.operand) & 0xffffffff
        if isinstance(n, ast.BinOp):
            a, b = ev(n.left), ev(n.right)
            if isinstance(n.op, ast.LShift):
                return a << b
            if isinstance(n.op, ast.BitOr):
                return a | b
            if isinstance(n.op, ast.BitAnd):
                return a & b
            if isinstance(n.op, ast.Add):
                return a + b
        die('unsupported expression: %s' % expr)

    v = ev(ast.parse(src, mode='eval'))
    if v < 0 or v > 0xffffffff:
        die('%s does not fit in 32 bits' % expr)
    return v


def parse_lists(text):
    lists = {}
    for m in re.finditer(r'struct\s+pmucal_seq\s+(\w+)\[\]\s*=\s*\{(.*?)\};',
                         text, re.S):
        rows = []
        for r in re.finditer(r'PMUCAL_SEQ_DESC\((.*?)\)\s*,?\s*$',
                             m.group(2), re.M):
            a = split_args(r.group(1))
            if len(a) != 10:
                die('%s: row with %d fields: %s' % (m.group(1), len(a), r.group(0)))
            if not re.fullmatch(r'"[A-Za-z0-9_]+"', a[1]):
                die('%s: odd name %s' % (m.group(1), a[1]))
            rows.append({
                'type': a[0], 'name': a[1][1:-1],
                'base': evaluate(a[2]), 'offset': evaluate(a[3]),
                'mask': evaluate(a[4]), 'value': evaluate(a[5]),
                'cond_base': evaluate(a[6]), 'cond_offset': evaluate(a[7]),
                'cond_mask': evaluate(a[8]), 'cond_value': evaluate(a[9]),
            })
        if len(rows) != m.group(2).count('PMUCAL_SEQ_DESC('):
            die('%s: rows not understood' % m.group(1))
        lists[m.group(1)] = rows
    return lists


def check_sleep_mode(text):
    m = re.search(r'\[SYS_SLEEP\]\s*=\s*\{(.*?)\}', text, re.S)
    if not m:
        die('no [SYS_SLEEP] entry in pmucal_lpm_list')
    for field, name in SLEEP_LISTS.items():
        if not re.search(r'\.%s\s*=\s*%s\s*,' % (field, name), m.group(1)):
            die('[SYS_SLEEP].%s is not %s' % (field, name))


def domain_names(path):
    """STATUS offset -> domain, from flexpmu_cal_local_exynos9810.h."""
    names = {}
    if not path:
        return names
    with open(path, encoding='utf-8') as f:
        for m in re.finditer(r'PMUCAL_SEQ_DESC\(PMUCAL_READ,\s*"(\w+)_STATUS",'
                             r'\s*(0x[0-9a-fA-F]+),\s*(0x[0-9a-fA-F]+),', f.read()):
            if int(m.group(2), 16) == PMU:
                names[int(m.group(3), 16)] = m.group(1)
    return names


def is_pd_cond(r):
    return (r['type'] in COND_TYPES and r['cond_base'] == PMU and
            0x4000 <= r['cond_offset'] < 0x4100 and
            r['cond_mask'] == 0xf and r['cond_value'] == 0xf)


def main():
    if len(sys.argv) not in (2, 3):
        die('usage: %s flexpmu_cal_system_exynos9810.h '
            '[flexpmu_cal_local_exynos9810.h]' % os.path.basename(__file__))
    with open(sys.argv[1], encoding='utf-8') as f:
        text = kernel_half(f.read())
    pds = domain_names(sys.argv[2] if len(sys.argv) == 3 else None)
    check_sleep_mode(text)
    lists = parse_lists(text)
    for name in LISTS:
        if name not in lists:
            die('no list %s' % name)
        allowed = SAVE_TYPES if name == 'save_sleep' else HANDLE_TYPES
        for r in lists[name]:
            if r['type'] not in allowed:
                die('%s: %s rows are not handled by stock' % (name, r['type']))
            if not r['base']:
                die('%s: %s has no base' % (name, r['name']))
            if r['type'] in COND_TYPES and not r['cond_base']:
                die('%s: %s has no condition base' % (name, r['name']))

    # blocks stock touches only while a power domain is on
    block_pd = {}
    for rows in lists.values():
        for r in rows:
            if is_pd_cond(r) and r['base'] != PMU:
                pd = block_pd.setdefault(r['base'], r['cond_offset'])
                if pd != r['cond_offset']:
                    die('block 0x%08x under two domains' % r['base'])

    for r in lists['pmucal_lpm_init']:
        r['skip'] = [why for why, test in SKIP_RULES if test(r)]
        r['pd'] = block_pd.get(r['base'], 0) if not r['skip'] else 0

    bases = {}
    for name in LISTS:
        for r in lists[name]:
            end = r['offset'] + (8 if r['type'] == 'PMUCAL_WRITE_WAIT' else 4)
            bases[r['base']] = max(bases.get(r['base'], 0), end)
            if r['type'] in COND_TYPES:
                ce = r['cond_offset'] + 4
                bases[r['cond_base']] = max(bases.get(r['cond_base'], 0), ce)

    out = []
    w = out.append
    w('/* SPDX-License-Identifier: GPL-2.0-only */')
    w('/*')
    w(' * Exynos 9810 SYS_SLEEP sequences, generated by')
    w(' * scripts/%s from Samsung\'s' % os.path.basename(__file__))
    w(' * flexpmu_cal_system_exynos9810.h (Galaxy S9 kernel, GPL-2.0), its')
    w(' * kernel-side half (#ifndef ACPM_FRAMEWORK). Do not edit.')
    w(' *')
    w(' * Rows: {type, base, offset, mask, value, cond base, cond offset,')
    w(' * cond mask, cond value, name}, then for pmucal_lpm_init only: flags')
    w(' * (EXYNOS9810_PM_SKIP: left out by default) and the PMU offset of the')
    w(' * STATUS of the power domain its block is in (0: none known).')
    w(' */')
    w('')
    w('/* the distinct physical bases and the size mapped of each */')
    w('static const struct exynos9810_pm_base exynos9810_pm_bases[] = {')
    for b in sorted(bases):
        w('\t{ 0x%08x, 0x%x },' % (b, (bases[b] + 0xfff) & ~0xfff))
    w('};')

    for name in LISTS:
        rows = lists[name]
        w('')
        w('/* %s: %d rows */' % (name, len(rows)))
        w('static const struct exynos9810_pm_seq exynos9810_pm_%s[] = {' % name)
        for r in rows:
            extra = ''
            if name == 'pmucal_lpm_init':
                if r['skip']:
                    w('\t/* skipped by default: %s */' % ', '.join(r['skip']))
                    extra = ', EXYNOS9810_PM_SKIP'
                elif r['pd']:
                    w('\t/* only while %s is on */' %
                      pds.get(r['pd'], 'PMU 0x%x' % r['pd']))
                    extra = ', 0, 0x%x' % r['pd']
            line1 = '\t{ %s, 0x%08x, 0x%x, 0x%x, 0x%x,' % (
                r['type'], r['base'], r['offset'], r['mask'], r['value'])
            line2 = '\t  0x%x, 0x%x, 0x%x, 0x%x,' % (
                r['cond_base'], r['cond_offset'], r['cond_mask'],
                r['cond_value'])
            line3 = '"%s"%s },' % (r['name'], extra)
            w(line1)
            if len((line2 + ' ' + line3).expandtabs()) <= 100:
                w(line2 + ' ' + line3)
            else:
                w(line2)
                w('\t  ' + line3)
        w('};')

    sys.stdout.write('\n'.join(out) + '\n')


if __name__ == '__main__':
    main()
