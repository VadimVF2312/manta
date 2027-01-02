#!/usr/bin/env python3
"""Native x86-64 JIT parity test.

Build the harness with the x64 backend:
    g++ -std=c++17 -O1 -I src tests/jit_harness.cpp src/ee/step.cpp src/ee/mmi.cpp \
        src/ee/cop2.cpp src/ee/translate_x64.cpp src/bus.cpp -o tests/jit_harness_x64.exe

then run:  python tests/jit_x64_parity.py [name-filter]

The harness runs each test program under the interpreter, then restores the initial
state and executes the generated x86-64 code natively (--native), printing both final
states. This script compares them field by field (same cases as tests/jit_parity.py).
"""
import json
import os
import struct
import subprocess
import sys
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__).replace('\\', '/'))
sys.path.insert(0, HERE)
import jit_parity as jp  # noqa: E402  (CASES, Asm, constants)

EXE = os.path.join(HERE, 'jit_harness_x64.exe' if os.name == 'nt' else 'jit_harness_x64')


def fnv1a(b):
    h = 14695981039346656037
    for x in b:
        h ^= x
        h = (h * 1099511628211) & 0xFFFFFFFFFFFFFFFF
    return h


def run_case(name, fn, cli_tmpl):
    a = jp.Asm()
    a._c1 = (bool(cli_tmpl.get('--fcr31', 0) & 0x00800000)
             if '--fcr31' in cli_tmpl else bool(cli_tmpl.get('--vpu-stat', 0) & 0x100))
    fn(a)
    if not fn.__name__.startswith('t_eret'):
        a.j(jp.STOP_PC)
        a.nop()
    words = a.assemble()
    code = b''.join(struct.pack('<I', w) for w in words)
    if len(code) > 0x1000:
        return False, f'code too large ({len(code)} bytes)'
    image = code + b'\x00' * (0x1000 - len(code)) + jp.DATA
    with tempfile.NamedTemporaryFile(delete=False, suffix='.bin') as tf:
        tf.write(image)
        binpath = tf.name
    args = [EXE, binpath, '--native']
    for k, v in cli_tmpl.items():
        if isinstance(v, tuple) and v[0] == 'label':
            v = a.base + a.labels[v[1]]
        args += [k, str(v)]
    try:
        proc = subprocess.run(args, capture_output=True, text=True, timeout=60)
    except subprocess.TimeoutExpired:
        return False, 'harness timed out (native run hung?)'
    finally:
        try:
            os.unlink(binpath)
        except OSError:
            pass
    if proc.returncode not in (0, 1) or not proc.stdout.strip().startswith('{'):
        return False, f'harness failed rc={proc.returncode}: {proc.stderr[:400]} {proc.stdout[:200]}'
    js = json.loads(proc.stdout)
    if not js['ok']:
        return False, f"interpreter error: {js['err']} (steps={js['steps']} pc={js['final']['pc']:#x})"
    exp = js['final']

    def compare(act, got_hash):
        diffs = []
        for k in ('gpr0', 'gpr1'):
            for i in range(32):
                if act[k][i] != exp[k][i]:
                    diffs.append(f'{k}[{i}] got {act[k][i]:#x} want {exp[k][i]:#x}')
        for k in ('lo', 'hi'):
            for i in range(2):
                if act[k][i] != exp[k][i]:
                    diffs.append(f'{k}[{i}] got {act[k][i]:#x} want {exp[k][i]:#x}')
        for k in ('sa', 'pc', 'stop', 'stop_pc', 'fcr31', 'vpu'):
            if act[k] != exp[k]:
                diffs.append(f'{k} got {act[k]:#x} want {exp[k]:#x}')
        for i in range(32):
            if act['cop0'][i] != exp['cop0'][i]:
                diffs.append(f'cop0[{i}] got {act["cop0"][i]:#x} want {exp["cop0"][i]:#x}')
        if str(got_hash) != str(js['data_hash']):
            diffs.append(f"data hash got {got_hash} want {js['data_hash']}")
        return diffs

    if not js['native_ok']:
        return False, f"native error: {js['native_err']} (blocks={js['native_blocks']})"
    diffs = compare(js['native'], js['native_data_hash'])
    if diffs:
        return False, 'state mismatch: ' + '; '.join(diffs[:8])
    if not js['chain_ok']:
        return False, f"chain error: {js['chain_err']} (blocks={js['chain_blocks']})"
    diffs = compare(js['chain'], js['chain_data_hash'])
    if diffs:
        return False, 'state mismatch (chained): ' + '; '.join(diffs[:8])
    return True, (f'ok ({len(js["blocks"])} blocks, {js["native_blocks"]} block runs, '
                  f'{js["chain_blocks"]} chained calls, {js["steps"]} interp steps)')


def main():
    filt = sys.argv[1] if len(sys.argv) > 1 else None
    if not os.path.exists(EXE):
        print(f'missing {EXE}; build tests/jit_harness_x64 first')
        return 2
    passed = failed = 0
    for name, fn, cli in jp.CASES:
        if filt and filt not in name:
            continue
        ok, msg = run_case(name, fn, cli)
        print(f'[{"PASS" if ok else "FAIL"}] {name}: {msg}')
        if ok:
            passed += 1
        else:
            failed += 1
    print(f'\n{passed} passed, {failed} failed')
    return 1 if failed else 0


if __name__ == '__main__':
    sys.exit(main())
