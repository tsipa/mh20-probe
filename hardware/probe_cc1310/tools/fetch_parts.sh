#!/usr/bin/env bash
# Download footprints, 3D models and datasheets of parts from the EasyEDA / LCSC library.
# It covers most common Chinese parts (the ones sold on AliExpress too), with drawings.
#
# Usage:
#   fetch_parts.sh                  download the probe board's special parts (E70-433MT14S module, SMD MCX
#                                   jack, CR2477 holder, DF13 header) and search for the related ones (other
#                                   MCX jacks, CC1310 modules, CR2477 holders, DF13 headers) and download the relevant hits
#   fetch_parts.sh search WORDS...  list matching library parts: C-number, MPN, maker, package
#   fetch_parts.sh get C123 [...]   download the given parts
#   fetch_parts.sh bom [BOM.csv]    check every LCSC number in the BOM (default ../bom.csv), including the
#                                   ones in the Alternates column and the bought items (Ref "-", as extraN):
#                                   MPN matches, stock, price, JLCPCB assembly class; board parts without
#                                   an LCSC number are searched by MPN
#
# Re-running continues where the last run stopped: parts already in index.tsv are skipped
# (FORCE=1 downloads them again).
#
# Output (next to this tools/ directory, override with OUT_DIR):
#   sources/parts/<C-number>/component.json  EasyEDA "result" object (as `easyeda download` writes)
#   sources/parts/<C-number>/model.step      3D model, when the library has one
#   sources/parts/<C-number>/datasheet.pdf   when a downloadable PDF is found
#   sources/parts/<C-number>/lcsc.json       LCSC product details (datasheet links)
#   sources/parts/search/<query>.json        raw search responses
#   sources/parts/index.tsv                  one line per downloaded part
#
# curl honours HTTPS_PROXY / https_proxy / ALL_PROXY, e.g.
#   HTTPS_PROXY=http://proxy.example:8080 ./fetch_parts.sh
# Other environment: MAX_PER_QUERY (default 8), DELAY seconds between requests (default 1.5).
set -euo pipefail
trap 'echo "fetch_parts.sh: stopped at line $LINENO: $BASH_COMMAND (exit $?)" >&2' ERR
trap 'echo; echo "fetch_parts.sh: interrupted; run it again to continue" >&2; exit 130' INT

HERE=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
OUT_DIR=${OUT_DIR:-$HERE/../sources/parts}
MAX_PER_QUERY=${MAX_PER_QUERY:-8}
DELAY=${DELAY:-1.5}
FORCE=${FORCE:-0}
UA='Mozilla/5.0 (X11; Linux x86_64) AppleWebKit/537.36 (KHTML, like Gecko) Chrome/120.0 Safari/537.36'
EASY_HDR=(-H 'Accept: application/json, text/javascript, */*; q=0.01' -H 'X-Requested-With: XMLHttpRequest'
          -H 'Origin: https://easyeda.com' -H 'Referer: https://easyeda.com/editor')
EASY_STEP=https://modules.easyeda.com/qAxj6KHrDKw4blvCG8QJPs7Y
EASY_LIB_UID=0819f05c4eef4c71ace90d822a990e87   # the LCSC library account in EasyEDA search

# Default searches: query <TAB> keep-regex <TAB> drop-regex, matched (case-insensitive) against
# "MPN | title | package" of each hit. Only kept hits are downloaded.
DEFAULT_TARGETS=(
  $'MCX-KE\t(^|[-_ |])MCX\tMMCX|BGA|SIP-|SMT-|QFN'
  $'MCX\t(^|[-_ |])MCX-?K\tMMCX|BGA|SIP-|SMT-|QFN'
  $'CC1310\tCC1310|E70\t(^|[| ])V?QFN|RGZ|RHB|RSM'
  $'E70-433\tE70\t^$'
  $'CR2477\t2477\t^$'
  $'DF13C-2P\tDF13C?-2P\t^$'
)
DEFAULT_PARTS=(C5333979 C7542041 C2979175 C116899)   # E70-433MT14S (U1), KH-MCX-KE-STM (J1), MY-2477-02 (BT1), DF13C-2P-1.25V(21) (J3/J4)

for tool in curl python3; do
  command -v "$tool" >/dev/null || { echo "missing: $tool" >&2; exit 1; }
done

# JSON handling. Downloaded files are untrusted data: python3 -I, stdlib json only.
PY=$(cat <<'EOF'
import json, re, sys, urllib.parse
US = '\x1f'
cmd, a = sys.argv[1], sys.argv[2:]
def load(p):
    with open(p, encoding='utf-8', errors='replace') as f:
        return json.load(f)
def para(r):
    return ((r.get('dataStr') or {}).get('head') or {}).get('c_para') or {}
def cnum(r):
    for v in (para(r).get('Supplier Part'), (r.get('lcsc') or {}).get('number'), (r.get('szlcsc') or {}).get('number')):
        if isinstance(v, str) and re.fullmatch(r'C\d+', v.strip()):
            return v.strip()
    return ''
def jlc(p):                       # JLCPCB assembly library class from the EasyEDA part data
    v = clean(p.get('JLCPCB Part Class'))
    return {'Basic Part': 'JLC basic', 'Extended Part': 'JLC extended', 'Preferred Part': 'JLC preferred'}.get(v, v or 'not in JLC lib')
def clean(s):
    return re.sub(r'[\t\n\x1f]+', ' ', str(s or '')).strip()
def hits(path):
    d = load(path)
    if not isinstance(d, dict) or not d.get('success'):
        sys.exit('search rejected: %s' % (d.get('message') or d.get('code') if isinstance(d, dict) else 'not JSON object'))
    return ((d.get('result') or {}).get('lists') or {}).get('lcsc') or []
if cmd == 'urlencode':
    print(urllib.parse.quote(a[0]))
elif cmd == 'search':            # search FILE [KEEP DROP] -> TSV rows: C, MPN, maker, package, JLC class, title
    keep = re.compile(a[1], re.I) if len(a) > 1 else None
    drop = re.compile(a[2], re.I) if len(a) > 2 else None
    for r in hits(a[0]):
        p = para(r)
        mpn, pkg, title = clean(p.get('Manufacturer Part')), clean(p.get('package')), clean(r.get('title'))
        key = '%s | %s | %s' % (mpn, title, pkg)
        if not cnum(r) or (keep and not keep.search(key)) or (drop and drop.search(key)):
            continue
        print('\t'.join((cnum(r), mpn, clean(p.get('Manufacturer')), pkg, jlc(p), title)))
elif cmd == 'uuid':              # uuid FILE C -> EasyEDA component uuid of the exact match
    print(next((r.get('uuid', '') for r in hits(a[0]) if cnum(r).upper() == a[1].upper()), ''))
elif cmd == 'unwrap':            # unwrap RESPONSE OUT -> C, MPN, maker, package, footprint, 3D uuid
    d = load(a[0])
    r = d.get('result') if isinstance(d, dict) else None
    if not isinstance(r, dict) or not r.get('packageDetail'):
        sys.exit('no component data: %s' % (d.get('message') or d.get('code') if isinstance(d, dict) else 'not JSON object'))
    with open(a[1], 'w', encoding='utf-8') as f:
        json.dump(r, f, indent=1, ensure_ascii=False)
    p, pk, model = para(r), r['packageDetail'], ''
    for s in ((pk.get('dataStr') or {}).get('shape') or []):
        if isinstance(s, str) and s.startswith('SVGNODE~'):
            try:
                model = json.loads(s[8:])['attrs'].get('uuid', '') or model
            except (ValueError, KeyError, TypeError, AttributeError):
                pass
    print(US.join(clean(x) for x in (cnum(r), p.get('Manufacturer Part'), p.get('Manufacturer'), p.get('package'), pk.get('title'), model)))
elif cmd == 'bomrows':           # bomrows BOM.csv -> TSV: ref, C-number or -, MPN (main parts, then alternates)
    import csv
    with open(a[0], newline='', encoding='utf-8') as f:
        rows = list(csv.DictReader(f))
    alts, extra = [], 0
    for r in rows:
        ref, mpn, c = clean(r.get('Ref')), clean(r.get('MPN')), clean(r.get('LCSC'))
        if ref == '-':           # bought items that are not soldered to the board (cables, crimp parts, cell, holder):
            extra += 1           # checked when they carry an LCSC number, skipped otherwise (any maker)
            ref = 'extra%d' % extra
            if not re.fullmatch(r'C\d+', c):
                continue
        if re.fullmatch(r'C\d+', c):
            print('\t'.join((ref, c, mpn)))
        elif mpn and mpn != '-':
            print('\t'.join((ref, '-', mpn)))
        for alt in re.findall(r'([A-Za-z0-9][\w.+/-]*)\s*\((C\d+)', r.get('Alternates') or ''):
            alts.append('\t'.join((ref + ' alt', alt[1], alt[0])))
    sys.stdout.write(''.join(x + '\n' for x in alts))
elif cmd == 'jlcclass':          # jlcclass EASYEDA-RESPONSE -> JLC class of the part ('?' if no data)
    try:
        r = load(a[0]).get('result')
    except (ValueError, OSError, AttributeError):
        r = None
    print(jlc(para(r)) if isinstance(r, dict) and r.get('dataStr') else '?')
elif cmd == 'mpnre':             # mpnre MPN -> regex that ignores separators (53048-0410 matches 530480410)
    print(''.join(re.escape(ch) if ch.isalnum() else '[^A-Za-z0-9]?' for ch in a[0].strip()))
elif cmd == 'lcscinfo':          # lcscinfo FILE BOM-MPN -> TSV: LCSC MPN, verdict, maker, stock, price at qty 1
    try:
        r = load(a[0]).get('result')
    except (ValueError, OSError, AttributeError):
        r = None
    if not isinstance(r, dict) or not r.get('productModel'):
        print('\t'.join(('-', 'NOT FOUND', '-', '-', '-')))
        sys.exit(0)
    norm = lambda s: re.sub(r'[\s_]+', '', str(s or '')).upper()
    got, want = norm(r.get('productModel')), norm(a[1])
    verdict = 'OK' if got == want else ('similar' if got and want and (got in want or want in got) else 'MISMATCH')
    price = next((p.get('usdPrice') for p in (r.get('productPriceList') or []) if isinstance(p, dict)), None)
    print('\t'.join(clean(x) for x in (r.get('productModel'), verdict, r.get('brandNameEn'), r.get('stockNumber'),
                                       '-' if price is None else '$%s' % price)))
elif cmd == 'pdfs':              # pdfs FILE... -> every PDF URL found, in file order
    seen = []
    for p in a:
        try:
            with open(p, encoding='utf-8', errors='replace') as f:
                t = f.read().replace('\\/', '/')
        except OSError:
            continue
        for u in re.findall(r'https?://[^"\'\s<>]+?\.pdf', t):
            if u not in seen:
                seen.append(u)
    sys.stdout.write(''.join(u + '\n' for u in seen))
EOF
)
py() { python3 -I -c "$PY" "$@"; }

# http OUT URL [curl args...] -> prints the HTTP status. EasyEDA answers 403/429 when it
# rate-limits; only those are retried (other hosts' 403 means access denied).
http() {
  local out=$1 url=$2 code try
  shift 2
  for try in 1 2 3; do
    code=$(curl -sS -L --compressed --connect-timeout 20 --max-time 180 -A "$UA" "$@" \
                -o "$out" -w '%{http_code}' "$url" 2>/dev/null) || code=${code:-000}
    if [[ ($code != 403 && $code != 429) || $url != https://easyeda.com/* || $try == 3 ]]; then break; fi
    echo "    EasyEDA rate limit (HTTP $code), waiting $((try * 45)) s" >&2
    sleep $((try * 45))
  done
  sleep "$DELAY"
  echo "$code"
}

search() {  # search QUERY [KEEP DROP] -> TSV rows on stdout
  local q=$1 file code
  shift
  mkdir -p "$OUT_DIR/search"
  file=$OUT_DIR/search/$(printf '%s' "$q" | tr -c 'A-Za-z0-9._-' '_').json
  code=$(http "$file" https://easyeda.com/api/components/search "${EASY_HDR[@]}" \
    -H 'Content-Type: application/x-www-form-urlencoded; charset=UTF-8' \
    --data "type=3&doctype%5B%5D=2&uid=$EASY_LIB_UID&returnListStyle=classifyarr&wd=$(py urlencode "$q")&version=6.4.7")
  if [[ $code != 200 ]]; then
    [[ $code == 000 ]] && code='000 (no connection; set HTTPS_PROXY?)'
    echo "  search '$q': HTTP $code, response in $file" >&2
    return 1
  fi
  py search "$file" "$@"
}

show() { if command -v column >/dev/null; then column -t -s $'\t'; else cat; fi; }

have() { [[ $FORCE != 1 && -s $OUT_DIR/index.tsv ]] && grep -q "^$1	" "$OUT_DIR/index.tsv"; }

get() {  # get C-NUMBER -> files in $OUT_DIR/<C>/, one line in index.tsv
  local c=$1 dir code info uuid mpn maker pkg fp model pdf note='' got=''
  local -a pdfs=()
  dir=$OUT_DIR/$c
  if have "$c"; then echo "  $c (already downloaded)"; return 0; fi
  mkdir -p "$dir"
  echo "  $c"
  code=$(http "$dir/response.json" "https://easyeda.com/api/products/$c/components?version=6.4.19.5" "${EASY_HDR[@]}")
  if [[ $code != 200 ]] || ! info=$(py unwrap "$dir/response.json" "$dir/component.json" 2>/dev/null); then
    # Fallback: find the component uuid by search, then fetch it directly.
    info=''
    code=$(http "$dir/lookup.json" https://easyeda.com/api/components/search "${EASY_HDR[@]}" \
      -H 'Content-Type: application/x-www-form-urlencoded; charset=UTF-8' \
      --data "type=3&doctype%5B%5D=2&uid=$EASY_LIB_UID&returnListStyle=classifyarr&wd=$c&version=6.4.7")
    if [[ $code == 200 ]] && uuid=$(py uuid "$dir/lookup.json" "$c" 2>/dev/null) && [[ -n $uuid ]]; then
      code=$(http "$dir/response.json" "https://easyeda.com/api/components/$uuid?version=6.4.7&uuid=$uuid&datastrid=" \
        "${EASY_HDR[@]}" -H "Referer: https://easyeda.com/editor?uuid=$uuid")
      if [[ $code == 200 ]]; then info=$(py unwrap "$dir/response.json" "$dir/component.json" 2>/dev/null) || info=''; fi
    fi
    if [[ -z $info ]]; then
      echo "    no EasyEDA footprint (HTTP $code); see $dir/response.json" >&2
      return 1
    fi
  fi
  rm -f "$dir/lookup.json"
  IFS=$'\x1f' read -r _ mpn maker pkg fp model <<<"$info"

  if [[ -n $model ]]; then
    code=$(http "$dir/model.step" "$EASY_STEP/$model")
    if [[ $code != 200 ]] || ! head -c 200 "$dir/model.step" | grep -q 'ISO-10303'; then
      rm -f "$dir/model.step"; note+="no STEP (HTTP $code); "
    fi
  else
    note+="no 3D model; "
  fi

  # Datasheet: LCSC links first (EasyEDA's own links often point at a closed bucket). An existing datasheet.pdf is
  # kept, also with FORCE=1 (it may have been added by hand, e.g. the Ebyte manual for C5333979); a download goes to
  # a temporary file and replaces nothing unless it is a PDF.
  if [[ -s $dir/datasheet.pdf ]]; then
    got=existing
  else
    http "$dir/lcsc.json" "https://wmsc.lcsc.com/ftps/wm/product/detail?productCode=$c" >/dev/null
    mapfile -t pdfs < <(py pdfs "$dir/lcsc.json" "$dir/component.json")
    for pdf in "${pdfs[@]}"; do
      code=$(http "$dir/datasheet.pdf.part" "$pdf" -H 'Accept: application/pdf,*/*')
      if [[ $code == 200 && $(head -c 4 "$dir/datasheet.pdf.part") == %PDF ]]; then
        mv -f "$dir/datasheet.pdf.part" "$dir/datasheet.pdf"
        got=$pdf
        break
      fi
      rm -f "$dir/datasheet.pdf.part"
    done
  fi
  if [[ -z $got ]]; then
    note+="no datasheet (${#pdfs[@]} links tried), see https://www.lcsc.com/product-detail/$c.html; "
  fi

  printf '%s\t%s\t%s\t%s\t%s\t%s\t%s\n' "$c" "$mpn" "$maker" "$pkg" "$fp" \
    "$( [[ -f $dir/model.step ]] && echo step )$( [[ -f $dir/datasheet.pdf ]] && echo ' pdf' )" "${note%; }" >>"$OUT_DIR/index.tsv"
  echo "    $mpn | $maker | $pkg${note:+ | ${note%; }}"
}

init_index() {
  mkdir -p "$OUT_DIR"
  [[ -s $OUT_DIR/index.tsv ]] || printf 'C\tMPN\tmaker\tpackage\tfootprint\tfiles\tnotes\n' >"$OUT_DIR/index.tsv"
}

get_all() {  # get_all C... (deduplicated, preserves order)
  local -A seen=()
  local c failed=0
  init_index
  for c in "$@"; do
    c=${c^^}
    [[ $c =~ ^C[0-9]+$ ]] || { echo "  skipping '$c': not an LCSC C-number" >&2; continue; }
    [[ -n ${seen[$c]:-} ]] && continue
    seen[$c]=1
    get "$c" || failed=$((failed + 1))
  done
  echo
  if [[ $failed == 0 ]]; then echo "Index: $OUT_DIR/index.tsv"; else echo "Index: $OUT_DIR/index.tsv ($failed failed)"; fi
  [[ $failed == 0 ]]
}

check_bom() {  # check_bom BOM.csv -> table on stdout, copy in $OUT_DIR/bom-check.tsv
  local bom=$1 ref c mpn code info rows report
  [[ -s $bom ]] || { echo "no BOM at $bom" >&2; return 1; }
  mkdir -p "$OUT_DIR/bom-check"
  report=$OUT_DIR/bom-check.tsv
  printf 'Ref\tLCSC\tBOM MPN\tLCSC MPN\tcheck\tmaker\tLCSC stock\tprice (1 pc)\tJLC assembly\n' >"$report"
  echo "Checking LCSC numbers from $bom" >&2
  while IFS=$'\t' read -r ref c mpn; do
    if [[ $c == - ]]; then
      echo "  $ref $mpn: no LCSC number, searching" >&2
      if rows=$(search "$mpn" "$(py mpnre "$mpn")" '^$'); then
        if [[ -z $rows ]]; then
          printf '%s\t-\t%s\t-\tnot in library\t-\t-\t-\t-\n' "$ref" "$mpn" >>"$report"
        else
          while IFS=$'\t' read -r hc hmpn hmaker _ hjlc _; do
            printf '%s\t%s\t%s\t%s\tcandidate\t%s\t-\t-\t%s\n' "$ref" "$hc" "$mpn" "$hmpn" "$hmaker" "$hjlc" >>"$report"
          done < <(printf '%s\n' "$rows" | sed -n "1,${MAX_PER_QUERY}p")
        fi
      else
        printf '%s\t-\t%s\t-\tsearch failed\t-\t-\t-\t-\n' "$ref" "$mpn" >>"$report"
      fi
      continue
    fi
    echo "  $ref $c $mpn" >&2
    code=$(http "$OUT_DIR/bom-check/$c.json" "https://wmsc.lcsc.com/ftps/wm/product/detail?productCode=$c")
    if [[ $code == 200 ]]; then
      info=$(py lcscinfo "$OUT_DIR/bom-check/$c.json" "$mpn")
    else
      info=$'-\tHTTP '"$code"$'\t-\t-\t-'
    fi
    code=$(http "$OUT_DIR/bom-check/$c.easyeda.json" "https://easyeda.com/api/products/$c/components?version=6.4.19.5" "${EASY_HDR[@]}")
    if [[ $code == 200 ]]; then jlc=$(py jlcclass "$OUT_DIR/bom-check/$c.easyeda.json"); else jlc="? (HTTP $code)"; fi
    printf '%s\t%s\t%s\t%s\t%s\n' "$ref" "$c" "$mpn" "$info" "$jlc" >>"$report"
  done < <(py bomrows "$bom")
  echo >&2
  show <"$report"
  echo
  echo "Saved: $report. 'similar' or MISMATCH: compare the part by hand before buying."
  echo "JLC assembly: class in the JLCPCB parts library (basic parts have no setup fee); check JLC stock on jlcpcb.com/parts."
}

case ${1:-} in
  bom)
    shift
    check_bom "${1:-$HERE/../bom.csv}" || exit 1
    ;;
  search)
    shift
    [[ $# -gt 0 ]] || { echo "usage: $0 search WORDS..." >&2; exit 2; }
    search "$*" | show
    ;;
  get)
    shift
    [[ $# -gt 0 ]] || { echo "usage: $0 get C123 [...]" >&2; exit 2; }
    get_all "$@" || exit 1
    ;;
  '')
    parts=("${DEFAULT_PARTS[@]}")
    for t in "${DEFAULT_TARGETS[@]}"; do
      IFS=$'\t' read -r q keep drop <<<"$t"
      echo "Search: $q"
      if rows=$(search "$q" "$keep" "$drop"); then
        if [[ -z $rows ]]; then echo "  nothing relevant found"; continue; fi
        printf '%s\n' "$rows" | show | sed 's/^/  /'
        mapfile -t found < <(printf '%s\n' "$rows" | cut -f1 | sed -n "1,${MAX_PER_QUERY}p")
        parts+=("${found[@]}")
      fi
    done
    echo
    echo "Downloading ${#parts[@]} parts (duplicates and finished parts skipped) into $OUT_DIR"
    get_all "${parts[@]}" || exit 1
    ;;
  -h|--help|help)
    sed -n '2,/^set -euo/p' "$0" | sed '$d; s/^# \{0,1\}//'
    ;;
  *)
    echo "unknown command '$1'; see $0 --help" >&2; exit 2
    ;;
esac
