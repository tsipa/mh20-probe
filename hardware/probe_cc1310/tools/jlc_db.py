#!/usr/bin/env python3
"""Check the BOM and search parts in a local copy of the JLCPCB parts database (offline).

The database is the in-stock JLCPCB/LCSC parts SQLite file published by the jlcpcb-parts-database
project (built from yaqwsx/jlcparts, refreshed daily; parts with fewer than 5 in stock are left out, and it is not
complete: some stocked parts are missing, e.g. the E70 module C5333979; check those on jlcpcb.com):
    curl -L -C - -o jlcpcb-components.sqlite3 \\
        https://cdfer.github.io/jlcpcb-parts-database/jlcpcb-components.sqlite3

Usage:
    jlc_db.py check [BOM.csv]          every LCSC number in the BOM (default ../bom.csv) and in its
                                       Alternates column: MPN match, JLC library class (against the BOM's
                                       "JLC class" column), stock, price; parts without a number are
                                       searched by MPN. Lines with Ref "-" (cables, cell, holder) are
                                       checked too, as "extra"; PCB features (no MPN, no number) are skipped
    jlc_db.py search [options] WORDS   every word must appear in the MPN, package or description
        --basic                        only JLC basic/preferred parts
        --package TEXT                 package must contain TEXT (e.g. 0603, SOD-323)
        --limit N                      rows to print (default 25)
    jlc_db.py show C123 [...]          one block per part with all attributes

The database path comes from --db, else $JLC_DB, else ./jlcpcb-components.sqlite3.
Standard library only; the file is opened read-only.
"""
import argparse
import csv
import json
import os
import re
import sqlite3
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent


def connect(path):
    p = Path(path).expanduser()
    if not p.is_file():
        sys.exit('no database at %s (download it, see --help)' % p)
    con = sqlite3.connect('file:%s?mode=ro' % p.resolve(), uri=True)
    con.row_factory = sqlite3.Row
    return con


def cnum(value):
    m = re.fullmatch(r'C?(\d+)', str(value).strip(), re.I)
    return int(m.group(1)) if m else None


def library(row):
    if row['preferred']:
        return 'preferred'
    basic = row['basic'] if 'basic' in row.keys() else 0
    if basic or str(row['library_type']).lower() in ('base', 'basic'):
        return 'basic'
    return 'extended'


def unit_price(row):
    """First price tier. The database stores 'qty_from-qty_to:price,...' (older dumps: a JSON list)."""
    raw = row['price'] or ''
    tiers = []
    try:
        for t in json.loads(raw):
            if isinstance(t, dict) and t.get('price') is not None:
                tiers.append((t.get('qFrom') or 0, float(t['price'])))
    except ValueError:
        for m in re.finditer(r'(\d+)-(\d*):([0-9.]+)', raw):
            tiers.append((int(m.group(1)), float(m.group(3))))
    if not tiers:
        return '-'
    return '$%.4g' % min(tiers)[1]


def norm(s):
    return re.sub(r'[^A-Za-z0-9]', '', str(s or '')).upper()


def mpn_check(db_mpn, bom_mpn):
    a, b = norm(db_mpn), norm(bom_mpn)
    if not b or b == '-':
        return '-'
    if a == b:
        return 'OK'
    return 'similar' if a and (a in b or b in a) else 'MISMATCH'


def lookup(con, c):
    return con.execute('SELECT * FROM jlc_components WHERE lcsc = ?', (c,)).fetchone()


BASIC_SQL = "(c.preferred = 1 OR c.basic = 1 OR lower(c.library_type) IN ('base', 'basic'))"


def fts(con, words, limit, basic=False, package=None):
    """Every word must appear in the MPN, package or description (case-insensitive substring match;
    the published file ships with an empty full-text index, so this scans the table, ~1 s)."""
    terms = [w for w in ' '.join(words).split() if w]
    if not terms:
        return []
    sql = 'SELECT c.* FROM jlc_components c WHERE 1'
    args = []
    for t in terms:
        sql += " AND (c.mfr LIKE ? ESCAPE '\\' OR c.package LIKE ? ESCAPE '\\' OR c.description LIKE ? ESCAPE '\\')"
        pat = '%' + t.replace('\\', '\\\\').replace('%', '\\%').replace('_', '\\_') + '%'
        args += [pat, pat, pat]
    if basic:
        sql += ' AND ' + BASIC_SQL
    if package:
        sql += " AND c.package LIKE ?"
        args.append('%' + package + '%')
    sql += ' ORDER BY ' + BASIC_SQL + ' DESC, c.preferred DESC, c.stock DESC LIMIT ?'
    args.append(limit)
    return con.execute(sql, args).fetchall()


def table(rows, header):
    rows = [header] + [[str(x) for x in r] for r in rows]
    widths = [max(len(r[i]) for r in rows) for i in range(len(header))]
    for r in rows:
        print('  '.join(x.ljust(w) for x, w in zip(r, widths)).rstrip())


def brief(row):
    return ['C%d' % row['lcsc'], row['mfr'], row['package'], library(row), row['stock'], unit_price(row),
            (row['description'] or '')[:60]]


def class_check(db_class, bom_class):
    """BOM "JLC class" (Basic / Preferred / Extended ...) against the database library class."""
    b = str(bom_class or '').strip().lower()
    if not b or b == '-':
        return '-'
    return 'OK' if b.startswith(db_class) else 'BOM says %s' % bom_class.split(' (')[0]


def cmd_check(con, bom):
    with open(bom, newline='', encoding='utf-8') as f:
        rows = list(csv.DictReader(f))
    out, extra = [], 0
    for r in rows:
        ref, mpn, c = (r.get('Ref') or '').strip(), (r.get('MPN') or '').strip(), cnum(r.get('LCSC') or '')
        if ref == '-':          # bought separately, not soldered to the board
            extra += 1
            ref = 'extra%d' % extra
        cls = r.get('JLC class', '')
        items = []
        if c:
            items.append((ref, c, mpn, cls))
        elif mpn and mpn != '-' and not ref.startswith('extra'):
            hits = fts(con, [mpn], 5) or fts(con, [re.sub(r'[^A-Za-z0-9]', '', mpn)], 5)
            if not hits:
                out.append([ref, '-', mpn, '-', 'not found', '-', '-', '-', '-', '-'])
            for h in hits:
                out.append([ref, 'C%d' % h['lcsc'], mpn, h['mfr'], 'candidate', library(h), '-', h['stock'], unit_price(h), h['package']])
        for alt_mpn, alt_c in re.findall(r'([A-Za-z0-9][\w.+/-]*)\s*\((C\d+)', r.get('Alternates') or ''):
            items.append((ref + ' alt', cnum(alt_c), alt_mpn, ''))
        for iref, ic, impn, icls in items:
            row = lookup(con, ic)
            if row is None:
                out.append([iref, 'C%d' % ic, impn, '-', 'NOT IN DB', '-', '-', '-', '-', '-'])
            else:
                out.append([iref, 'C%d' % ic, impn, row['mfr'], mpn_check(row['mfr'], impn), library(row),
                            class_check(library(row), icls), row['stock'], unit_price(row), row['package']])
    table(out, ['Ref', 'LCSC', 'BOM MPN', 'JLC MPN', 'check', 'JLC library', 'BOM class', 'stock', 'price', 'package'])
    print()
    print('NOT IN DB: missing from this database snapshot (it is incomplete, and parts with fewer than 5 in stock are '
          'dropped); check on jlcpcb.com. basic/preferred parts have no loading fee.')
    print('extraN: BOM lines with Ref "-" (bought separately, not assembled). "similar": MPN with a suffix, e.g. (LF)(SN).')


def cmd_search(con, a):
    table([brief(r) for r in fts(con, a.words, a.limit, a.basic, a.package)],
          ['LCSC', 'MPN', 'package', 'library', 'stock', 'price', 'description'])


def cmd_show(con, parts):
    for p in parts:
        c = cnum(p)
        row = lookup(con, c) if c else None
        if row is None:
            print('%s: not in the database' % p)
            continue
        print('C%d  %s  (%s)' % (row['lcsc'], row['mfr'], row['manufacturer']))
        print('  package %s, %s, stock %s, price %s, %s / %s' % (row['package'], library(row), row['stock'],
                                                              unit_price(row), row['category'], row['subcategory']))
        print('  %s' % row['description'])
        try:
            attrs = json.loads(row['attributes'] or '{}')
        except ValueError:
            attrs = {}
        for k, v in (attrs.items() if isinstance(attrs, dict) else []):
            print('  %s: %s' % (k, v))
        if row['datasheet']:
            print('  datasheet: %s' % row['datasheet'])
        print()


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--db', default=os.environ.get('JLC_DB', 'jlcpcb-components.sqlite3'))
    sub = ap.add_subparsers(dest='cmd', required=True)
    c = sub.add_parser('check')
    c.add_argument('bom', nargs='?', default=str(HERE.parent / 'bom.csv'))
    s = sub.add_parser('search')
    s.add_argument('--basic', action='store_true')
    s.add_argument('--package')
    s.add_argument('--limit', type=int, default=25)
    s.add_argument('words', nargs='+')
    sh = sub.add_parser('show')
    sh.add_argument('parts', nargs='+')
    a = ap.parse_args()
    con = connect(a.db)
    if a.cmd == 'check':
        cmd_check(con, a.bom)
    elif a.cmd == 'search':
        cmd_search(con, a)
    else:
        cmd_show(con, a.parts)


if __name__ == '__main__':
    main()
