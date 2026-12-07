"""Build actual firmware logic for WASM and run GPIO, display, recorded-IQ and probe-link tests."""
from pathlib import Path
import argparse
import importlib.util
import json
import os
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[1]
BUILD = ROOT / 'build/tests'
STATION = ROOT / 'firmware/station'
PROBE_COMMON = ROOT / 'firmware/probe_cc1310/common'

# CC1310 probe link and station: (sources, include dirs, exports). Sources ending in .c are
# compiled as C99 (the probe firmware is C), the rest as C++17. Every module links with
# --export-memory because the Python side reads and writes buffers in it.
PROBE_LINK = {
    'probe_core': ([PROBE_COMMON/'probe_core.c', ROOT/'tests/probe_core_wasm.cpp'], [STATION, PROBE_COMMON],
                   ['reset','set_param','set_cfg','get_cfg','flash_ptr','scratch_ptr','log_ptr','log_count','log_clear',
                    'erase_ptr','erase_count','now','edge','cycle','reply','init','run','step1','boot','mode','linked',
                    'trial','trig','ota_offset','stat']),
    'probe_image': ([ROOT/'tests/probe_image_wasm.cpp'], [STATION],
                    ['buf_ptr','buf_size','crc32','crc16','header_ok','image_ok','parse_field','select','trials_used',
                     'seq_valid','is_set','other_slot','slot_base','bundle_parse','bundle_field','bundle_images_ok']),
    'probe_bundle': ([ROOT/'tests/probe_bundle_wasm.cpp'], [STATION],
                     ['buf','buf_size','pbundle_parse','bundle_info','pbundle_images_ok','pimg_header_ok','pimg_image_ok',
                      'crc32','select_boot']),
    # tests/wasm_libc: the few C library functions ProbeParamText.h needs (snprintf).
    'station_link': ([ROOT/'tests/station_link_wasm.cpp'], [STATION, ROOT/'tests/wasm_libc'],
                     ['__wasm_call_ctors','rx','tx','line','bundle','flashMem','init','pair','suspend','latency','feed',
                      'poll','sync','txDone','ready','linked','contact','outputs','deadline','command','parse','arg',
                      'setBundle','clearBundle','storeBegin','storeWrite','storeFinish','storeLoad','storeAbort',
                      'flashStat','flashReset','stat']),
    'cc1101_regs': ([ROOT/'tests/cc1101_regs_wasm.cpp'], [STATION],
                    ['__wasm_call_ctors','regCount','reg','regValue','freq','rate','dev','bw','xtal','rssi','airtime',
                     'codes','buffer','mockReset','mockRx','mockState','mockOverflow','mockGlitch','mockReady',
                     'mockStuck','mockTxFill','mockTxEnd','mockStat','mockReg','mockLog','mockTx','mockClearLog',
                     'drvConfigure','drvRead','lastRssi','lastLqi','drvSend','drvCalibrate','drvRestart','drvVersion']),
    'link_sim': ([PROBE_COMMON/'probe_core.c', ROOT/'tests/link_sim_wasm.cpp'], [STATION, PROBE_COMMON],
                 ['__wasm_call_ctors','reset','set_param','get_param','start','scratch_ptr','flash_ptr','bundle_ptr',
                  'bundle_size','set_bundle','station_cmd','probe_power','station_power','station_nvs','station_request',
                  'contact_at','run','now','outputs','log_ptr','log_count','log_clear','local_probe','local_station',
                  'probe_stat','station_stat']),
}
LEGACY_CHECKS = ('outputs','decoder','service','wifi_config','search','rf_presence','display_raster','fixtures')
PROBE_CHECKS = ('probe_image','probe_core','mkimage','station_link','cc1101_regs','link_sim')

def run(args):
    subprocess.run([str(a) for a in args], cwd=ROOT, check=True)

def find_gfx(explicit, optional):
    if explicit:
        candidates = [Path(explicit)]
    else:
        base = Path.home() / 'Documents/Arduino/libraries' if os.name == 'nt' else Path.home() / 'Arduino/libraries'
        candidates = [base / 'Adafruit_GFX_Library', base / 'Adafruit_GFX_Library-1.13.0']
    for path in candidates:
        if (path / 'Adafruit_GFX.cpp').is_file():
            return path
    if optional:
        print('SKIP: display test (Adafruit GFX 1.13.0 source not found; --no-display given).', flush=True)
        return None
    raise SystemExit('Adafruit GFX 1.13.0 source required. Install the Arduino library or pass --gfx PATH '
                     '(or --no-display to skip the display test).')

def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--gfx', help='Directory containing Adafruit_GFX.cpp/h and glcdfont.c (1.13.0)')
    p.add_argument('--no-display', action='store_true',
                   help='Skip the display test with a message if the Adafruit GFX source is missing')
    p.add_argument('--assets', action='store_true', help='Also regenerate the documented LCD PNGs and wiring SVG/PNG')
    args = p.parse_args()
    gfx = find_gfx(args.gfx, args.no_display)
    spec = importlib.util.find_spec('ziglang')
    if spec is None:
        raise SystemExit('Install requirements-dev.txt first.')
    zigroot = Path(spec.origin).parent
    zig = zigroot / ('zig.exe' if os.name == 'nt' else 'zig')
    BUILD.mkdir(parents=True, exist_ok=True)
    common = [zig, 'clang', '-target', 'wasm32', '-ffreestanding', '-ffunction-sections', '-fdata-sections',
              '-isystem', zigroot/'lib/include', '-O2', '-c']
    cxx = common + ['-fno-exceptions', '-fno-rtti', '-std=c++17']
    cc = common + ['-x', 'c', '-std=c99']
    flags = cxx + ['-I', ROOT/'firmware/probe_rx']
    targets = {
        'outputs': ['levels','reset','edge','outputs','guardRefresh','guardTick','guardRunning'],
        'decoder': ['reset','edge','poll','state','link','lastMessageAt'],
        'service': ['reset','edge','poll','network','update','outputs','recovery'],
        'wifi_config': ['reset','feed','valid','mode','ssidLength','passwordLength','ssidByte','passwordByte','badStorage','displayByte'],
        'search': ['reset','frequency','phase','checked','rf','noiseValid','noiseHalfDbm','feed'],
        'rf_presence': ['reset','convert','feed','valid'],
    }
    for name, exports in targets.items():
        obj = BUILD / (name+'.o')
        run(flags + [ROOT/'tests'/(name+'_wasm.cpp'), '-o', obj])
        run([zig, 'wasm-ld', '--no-entry'] + ['--export='+e for e in exports] + [obj, '-o', BUILD/(name+'.wasm')])
    if gfx:
        displayflags = flags + ['-DARDUINO=100', '-I', ROOT/'tests/stubs', '-I', gfx, '-x', 'c++']
        run(displayflags + [gfx/'Adafruit_GFX.cpp', '-o', BUILD/'display_gfx.o'])
        run(displayflags + [ROOT/'tests/display_raster_wasm.cpp', '-o', BUILD/'display_raster.o'])
        exports = ['__wasm_call_ctors','render','preview','allocations','stripeBytes','maxHeight','framebuffer']
        run([zig, 'wasm-ld','--no-entry','--export-memory'] + ['--export='+e for e in exports] +
            [BUILD/'display_gfx.o', BUILD/'display_raster.o', '-o', BUILD/'display_raster.wasm'])
    for name, (sources, includes, exports) in PROBE_LINK.items():
        inc = [a for d in includes for a in ('-I', d)]
        objs = []
        for src in sources:
            obj = BUILD / ('%s__%s.o' % (name, src.stem))
            run((cc if src.suffix == '.c' else cxx) + ['-Wall', '-Wextra'] + inc + [src, '-o', obj])
            objs.append(obj)
        run([zig, 'wasm-ld', '--no-entry', '--export-memory'] + ['--export='+e for e in exports] +
            objs + ['-o', BUILD/(name+'.wasm')])
    checks = [c for c in LEGACY_CHECKS if gfx or c != 'display_raster'] + list(PROBE_CHECKS)
    for name in checks:
        print('Checking '+name+'...', flush=True)
        run([sys.executable, ROOT/'tests'/('verify_'+name+'.py')])
    if args.assets:
        run([sys.executable, ROOT/'scripts/generate_assets.py'])
    result = {'passed': True, 'checks': checks, 'skipped': [] if gfx else ['display_raster'],
              'gfx_source': str(gfx) if gfx else None, 'python': sys.version.split()[0],
              'scope': 'Host regression tests; machine 24V interface, full frequency acquisition, the CC1310 '
                       'probe and the CC1101 station radio on hardware remain unvalidated.'}
    (BUILD/'summary.json').write_text(json.dumps(result, indent=2)+'\n', encoding='utf-8')
    print('PASS: all regression checks%s.' % ('' if gfx else ' (display test skipped)'), flush=True)

if __name__ == '__main__':
    main()
