"""Generate the models for the in-game additive-sequence and flat-collision tests.

Writes QC/SMD sources and compiles them into the output folder:
- expected: its `idle` is a clip authored in the final pose (the reference).
- layered: `idle` holds the base pose and adds a `subtract` sequence with addlayer. The
  compiler marks that sequence delta, so it must pose as `expected`.
- control: the same with `seqflags 0`, as compilers before v0.5.1 wrote it. It must not.
- flat: a prop whose only collision is a flat plate 30 units up; a trace must hit it.

Compare the `tip` attachment (--probe-attachment tip --pose-attachments tip). The two
rotations share an axis, so the result does not depend on their order.

usage: python tools/make_additive_test_model.py <out_dir> [compiler.exe]
"""
import subprocess
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
try:
    import decompile53 as dc
except ImportError:
    import decompile52 as dc  # this script is shared with r1-model-compiler

BONES = [{'name': 'root', 'parent': -1}, {'name': 'arm', 'parent': 0}]
BASE, ADDED = (.5, (0, 0, 20)), (.6, (4, 0, 6))  # arm: turn about z, and position / added position


def frames(turn, position):
    return [[((0, 0, 0), (0, 0, 0)), (position, (0, 0, turn))]] * 30


def box(bone, center, half):
    v = [tuple(center[a] + (half[a] if i >> a & 1 else -half[a]) for a in range(3)) for i in range(8)]
    faces = ((0, 2, 3), (0, 3, 1), (4, 5, 7), (4, 7, 6), (0, 1, 5), (0, 5, 4), (2, 6, 7), (2, 7, 3), (0, 4, 6), (0, 6, 2), (1, 3, 7), (1, 7, 5))
    return [('dev/dev_measuregeneric01', [(v[i], (0, 0, 1), (0, 0), [(bone, 1.0)]) for i in f]) for f in faces]


def main(out, compiler):
    out = Path(out).resolve()
    out.mkdir(parents=True, exist_ok=True)
    rest = frames(0, (0, 0, 20))
    dc.write_smd(out / 'body.smd', BONES, rest[:1], box(0, (0, 0, 2), (2, 2, 2)) + box(1, (10, 0, 20), (10, 1, 1)))
    dc.write_smd(out / 'rest.smd', BONES, rest)
    dc.write_smd(out / 'base.smd', BONES, frames(*BASE))
    dc.write_smd(out / 'add.smd', BONES, frames(ADDED[0], tuple(a + b for a, b in zip((0, 0, 20), ADDED[1]))))
    dc.write_smd(out / 'final.smd', BONES, frames(BASE[0] + ADDED[0], tuple(a + b for a, b in zip(BASE[1], ADDED[1]))))
    plate = [(-20, -20, 30), (20, -20, 30), (20, 20, 30), (-20, 20, 30)]
    dc.write_smd(out / 'plate.smd', BONES[:1], [rest[0][:1]],
                 [('phys', [(plate[i], (0, 0, 1), (0, 0), [(0, 1.0)]) for i in t]) for t in ((0, 1, 2), (0, 2, 3))])
    dc.write_smd(out / 'flatbody.smd', BONES[:1], [rest[0][:1]], box(0, (0, 0, 30), (20, 20, .5)))
    head = '$modelname "r2c_test/%s.mdl"\n$body body "%s.smd"\n'
    arm = head + '$attachment "tip" "arm" 20 0 0 rotate 0 0 0\n$bonemerge "arm"\n'
    layer = '$sequence rest "rest.smd"\n$sequence add { "add.smd" subtract rest 0 %s }\n$sequence idle { "base.smd" addlayer "add" }\n'
    sources = {
        'expected': arm % ('expected', 'body') + '$sequence idle "final.smd"\n',
        'layered': arm % ('layered', 'body') + layer % '',
        'control': arm % ('control', 'body') + layer % 'seqflags 0',
        'flat': head % ('flat', 'flatbody') + '$attachment "tip" "root" 0 0 30 rotate 0 0 0\n$sequence idle "flatbody.smd"\n$collisionmodel "plate.smd" { $mass 10 }\n',
    }
    for name, text in sources.items():
        qc = out / (name + '.qc')
        qc.write_text(text)
        subprocess.run([compiler, '-quiet', '-o', str(out / (name + '.mdl')), str(qc)], check=True)
        print(out / (name + '.mdl'))


if __name__ == '__main__':
    root = Path(__file__).resolve().parents[1]
    main(sys.argv[1], sys.argv[2] if len(sys.argv) > 2 else str(next((root / 'build').glob('r*studiomdl.exe'))))
