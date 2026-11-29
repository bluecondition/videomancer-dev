#!/usr/bin/env python3
"""clean_scratch.py -- delete regenerable sim/build scratch from the work folders.

    python3 scripts/clean_scratch.py                 # all work folders, files older than 24 h
    python3 scripts/clean_scratch.py --dry-run       # report only
    python3 scripts/clean_scratch.py --age 0 .vellum_work/rb_orb .vellum_work/simbuild/orb
    python3 scripts/clean_scratch.py --throttle 6    # skip if a full sweep ran in the last 6 h

Why: the WSL disk is a file on C: (ext4.vhdx) that grows and never shrinks; overnight waves filled C:
(2026-11-29: 313 GB of this scratch). Deleting here frees room inside WSL; compact the vhdx to give it back to C:.

Deletes ONLY these, and only inside work folders (videomancer-dev/.<x>_work etc., ~/<x>_work, ~/.<x>_work):
  stimulus.txt / *.stim        GHDL image-tester stimulus (rewritten on every sim)
  output.txt, rtl_*.txt, out_*.txt over 1 MB    raw sim output (the PNGs are already made from it)
  *.asc                        nextpnr place & route (the .bin is made from it)
  (hd|sd)_*.json, *.rpt.json, bitstreams/*.json   yosys netlists, nextpnr timing reports
  *.o *.cf *.lst *.vvp + ELF binaries   GHDL / iverilog compile output -- per folder, all or nothing
Never touches .bin, .vmprog, .png, .npy, .log, sources, notes, out/, build/, programs/, the SDK, .git.
Files open in a running process (a sim mid-run) are skipped.
"""
import argparse, collections, os, re, sys, time

H = '/home/ron/'
DEV = H + 'videomancer-dev/'
DEV_KEEP = {'.git', '.github', '.claude', '.vscode', '.tools-venv', '.sdk_local_patches'}
HOME_WORK_EXTRA = {'showcase', 'czartroniks_port', 'sc_prof', 'el_prof', 'el_abl', 'el_ghdl', 'rsprof',
                   'slitscan_syn', 'dc_sim', 'aurora_ghdl', 'aurora_synth', 'scratch_aw', 'scratch_grist',
                   'sw_scratch', 'k6b_kinetic_batch', 'buildlogs', '.gilt_ghdlwork', '.livewire_ghdl',
                   '.tmp_yosys', '.landscape'}
HOME_NOT_WORK = {'fm1_work'}          # FM-1 toolchains, not scratch
BAD_SEG = ('/.git/', '/node_modules/', '/site-packages/', '/venv/', '/.venv/', '/emsdk/')
NETLIST = re.compile(r'^(hd|sd)_(analog|hdmi|dual)[^/]*\.json$')
STAMP = os.path.expanduser('~/.cache/clean_scratch.stamp')


def work_area(p):
    """True if absolute path p lies inside a scratch work folder (not the folder root itself)."""
    if p.startswith(DEV):
        rest = p[len(DEV):]
        top = rest.split('/', 1)[0]
        return top.startswith('.') and top not in DEV_KEEP and '/' in rest
    if p.startswith(H):
        rest = p[len(H):]
        if '/' not in rest:
            return False
        top = rest.split('/', 1)[0]
        return top not in HOME_NOT_WORK and (top.endswith('_work') or top in HOME_WORK_EXTRA)
    return False


def default_roots():
    roots = []
    for base in (DEV, H):
        try:
            names = os.listdir(base)
        except OSError:
            continue
        for n in sorted(names):
            p = os.path.join(base, n)
            if os.path.isdir(p) and not os.path.islink(p) and work_area(p + '/x'):
                roots.append(p)
    return roots


def is_elf(p):
    try:
        with open(p, 'rb') as f:
            return f.read(4) == b'\x7fELF'
    except OSError:
        return False


def open_files():
    """Paths currently open (or executing) in any process we can see."""
    busy = set()
    for pid in os.listdir('/proc'):
        if not pid.isdigit():
            continue
        try:
            busy.add(os.readlink(f'/proc/{pid}/exe'))
        except OSError:
            pass
        try:
            fds = os.listdir(f'/proc/{pid}/fd')
        except OSError:
            continue
        for fd in fds:
            try:
                busy.add(os.readlink(f'/proc/{pid}/fd/{fd}'))
            except OSError:
                pass
    return busy


def category(p, n, e, size):
    if n == 'stimulus.txt' or e == 'stim':
        return 'sim stimulus'
    if e == 'txt' and size > 1_000_000 and (n == 'output.txt' or n.startswith('rtl_') or n.startswith('out_')):
        return 'raw sim output'
    if e == 'asc':
        return 'nextpnr .asc'
    if e == 'json' and (NETLIST.match(n) or n.endswith('.rpt.json') or '/bitstreams/' in p):
        return 'netlists + timing reports'
    return None


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('paths', nargs='*', help='folders to sweep (default: every work folder)')
    ap.add_argument('--age', type=float, default=24.0, help='only files older than this many hours (default 24)')
    ap.add_argument('--dry-run', action='store_true', help='report, delete nothing')
    ap.add_argument('--throttle', type=float, default=0.0,
                    help='full sweeps only: skip if the last one ran less than this many hours ago')
    ap.add_argument('--quiet', action='store_true', help='one summary line')
    a = ap.parse_args()

    full = not a.paths
    if full and a.throttle > 0 and not a.dry_run:
        try:
            if time.time() - os.path.getmtime(STAMP) < a.throttle * 3600:
                if not a.quiet:
                    print(f'clean_scratch: full sweep ran less than {a.throttle:g} h ago, skipped')
                return 0
        except OSError:
            pass

    roots = []
    for p in (a.paths or default_roots()):
        p = os.path.realpath(p)
        if not os.path.isdir(p):
            continue                      # a program with no sim folder etc.: nothing to do
        if not work_area(p + '/x') or any(b in p + '/' for b in BAD_SEG):
            print(f'clean_scratch: refusing {p} (not inside a work folder)', file=sys.stderr)
            return 2
        roots.append(p)

    cutoff = time.time() - a.age * 3600
    busy = open_files()
    freed = collections.Counter(); count = collections.Counter(); skipped_busy = 0
    compiled = collections.defaultdict(list)      # dir -> [(path, size, mtime)]

    def remove(p, size, cat):
        nonlocal skipped_busy
        if p in busy:
            skipped_busy += 1
            return
        if a.dry_run:
            if not a.quiet:
                print(f'would delete  {p}')
        else:
            try:
                os.remove(p)
            except OSError:
                return
        freed[cat] += size; count[cat] += 1

    for root in roots:
        for d, subdirs, files in os.walk(root):
            if any(b in d + '/' for b in BAD_SEG):
                subdirs[:] = []
                continue
            subdirs[:] = [s for s in subdirs if not os.path.islink(os.path.join(d, s))]
            for n in files:
                p = os.path.join(d, n)
                try:
                    st = os.lstat(p)
                except OSError:
                    continue
                if not os.path.isfile(p) or os.path.islink(p):
                    continue
                e = n.rsplit('.', 1)[-1].lower() if '.' in n else ''
                if e in ('o', 'cf', 'lst', 'vvp') or (e == '' and st.st_size > 4096 and is_elf(p)):
                    compiled[d].append((p, st.st_size, st.st_mtime))
                    continue
                cat = category(p, n, e, st.st_size)
                if cat and st.st_mtime < cutoff:
                    remove(p, st.st_size, cat)

    # compiled objects: a GHDL library with some .o files gone fails to link, so a folder goes all at once
    for d, items in compiled.items():
        if max(m for _, _, m in items) < cutoff and not any(p in busy for p, _, _ in items):
            for p, size, _ in items:
                remove(p, size, 'compiled sim objects')

    tot = sum(freed.values())
    verb = 'would free' if a.dry_run else 'freed'
    if a.quiet:
        print(f'clean_scratch: {verb} {tot / 1e9:.2f} GB in {sum(count.values())} files'
              + (f' ({skipped_busy} in use, kept)' if skipped_busy else ''))
    else:
        for c in sorted(freed, key=lambda c: -freed[c]):
            print(f'  {freed[c] / 1e9:7.2f} GB  {count[c]:7d} files  {c}')
        print(f'  {tot / 1e9:7.2f} GB  {verb}' + (f'   ({skipped_busy} files in use, kept)' if skipped_busy else ''))
    if full and not a.dry_run:
        os.makedirs(os.path.dirname(STAMP), exist_ok=True)
        open(STAMP, 'w').close()
    return 0


if __name__ == '__main__':
    sys.exit(main())
