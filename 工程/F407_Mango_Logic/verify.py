"""Run offline host tests; optional --arm-gcc compiles the portable Cortex-M4 library."""
import argparse
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile

ROOT = Path(__file__).resolve().parent

def run(argv, cwd, **env):
    print('+', ' '.join(map(str, argv)), flush=True)
    subprocess.run(list(map(str, argv)), cwd=cwd, check=True,
                   env=dict(os.environ, PYTHONDONTWRITEBYTECODE='1', **env))

def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument('--cc', default=shutil.which('cc') or shutil.which('gcc'))
    cli.add_argument('--lcc', type=Path, default=Path('D:/MATLAB/R2024b/sys/lcc64/lcc64'))
    cli.add_argument('--arm-gcc', type=Path)
    args = cli.parse_args()
    with tempfile.TemporaryDirectory(prefix='mangocontrol_') as td:
        work = Path(td)
        for src in (*ROOT.glob('*.h'), *ROOT.glob('*.c')):
            shutil.copy2(src, work / src.name)
        shutil.copytree(ROOT / 'tests', work / 'tests')
        suites = {'nav':['nav'], 'arms':['arms'], 'base':['base_bus','motor_can','nav'],
                  'mission':['mission','wire','pc_pick','nav','arms','bench_profile']}
        if (work/'tests/test_loop.c').is_file():
            suites['loop'] = [p.stem for p in sorted(work.glob('*.c'))]
        for test, lib in suites.items():
            srcs = [n+'.c' for n in lib] + ['tests/test_'+test+'.c']
            exe = work / ('run_'+test+('.exe' if os.name=='nt' else ''))
            if args.cc:
                cc = [args.cc, 'cc'] if Path(args.cc).stem == 'zig' else [args.cc]
                run([*cc,'-std=c11','-Wall','-Wextra','-I.',*srcs,'-lm','-o',exe], work)
            else:
                compiler = args.lcc / 'bin/lcc64.exe'
                if not compiler.is_file():
                    raise SystemExit('Set --cc to a native C11 compiler or --lcc to MATLAB lcc64.')
                for src in srcs:
                    run([compiler, '-noregistrylookup', '-I'+str(args.lcc/'include64'), '-I.',src], work)
                objects=[str(Path(s).with_suffix('.obj')) for s in srcs]
                run([args.lcc/'bin/lcclnk64.exe','-L'+str(args.lcc/'lib64'),
                     '-subsystem','console','-o',exe,*objects],work)
            run([exe],work)
        if args.arm_gcc:
            for src in sorted(work.glob('*.c')):
                run([args.arm_gcc,'-std=c11','-mcpu=cortex-m4','-mthumb','-mfpu=fpv4-sp-d16',
                     '-mfloat-abi=hard','-Os','-Wall','-Wextra','-Werror','-c',src.name],work)
        mission_exe=work/('run_mission.exe' if os.name=='nt' else 'run_mission')
        run([sys.executable,'-B','-m','unittest','discover','-s','tests','-p','test_*.py','-v'],
            ROOT,MANGO_PICK_TEST_EXE=str(mission_exe))

if __name__ == '__main__':
    main()

