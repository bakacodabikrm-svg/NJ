"""Build GCC firmware from vendored HAL/CMSIS, without CubeMX regeneration."""
from pathlib import Path
import argparse,json,os,shutil,subprocess,sys,hashlib
ROOT=Path(__file__).resolve().parents[1]
INCLUDES=['Core/Inc','App/Inc','Drivers/STM32F4xx_HAL_Driver/Inc',
 'Drivers/STM32F4xx_HAL_Driver/Inc/Legacy','Drivers/CMSIS/Include','Drivers/CMSIS/Device/ST/STM32F4xx/Include']
def sources():
 return sorted((ROOT/'Core/Src').glob('*.c'))+sorted((ROOT/'App/Src').glob('*.c'))+sorted((ROOT/'Drivers/STM32F4xx_HAL_Driver/Src').glob('*.c'))
def main():
 sys.stdout.reconfigure(encoding='utf-8',errors='replace');sys.stderr.reconfigure(encoding='utf-8',errors='replace')
 p=argparse.ArgumentParser();p.add_argument('--gcc',default=os.environ.get('ARM_GCC',shutil.which('arm-none-eabi-gcc') or r'D:\and\bin\arm-none-eabi-gcc.exe'))
 p.add_argument('--define',action='append',default=[]);p.add_argument('--out',default='Build/GCC')
 a=p.parse_args();out=ROOT/a.out;out.mkdir(parents=True,exist_ok=True)
 gcc=Path(a.gcc);suffix='.exe' if gcc.suffix=='.exe' else ''
 if not gcc.is_file():raise SystemExit(f'GNU Arm GCC missing: {gcc}')
 if not (ROOT/'App/Inc/app.h').exists():raise SystemExit('App/Inc/app.h is missing; application must be supplied before full firmware build.')
 common=['-mcpu=cortex-m4','-mthumb','-mfpu=fpv4-sp-d16','-mfloat-abi=hard','-g3','-Os','-ffunction-sections','-fdata-sections',
  '-DUSE_HAL_DRIVER','-DSTM32F407xx']+['-D'+v for v in a.define]+['-I'+str(ROOT/v) for v in INCLUDES]
 cmds=[];logs=[]
 src_hash={str(p.relative_to(ROOT)):hashlib.sha256(p.read_bytes()).hexdigest() for p in sources()+list((ROOT/'Core/Inc').glob('*.h'))+list((ROOT/'App/Inc').glob('*.h'))+[ROOT/'STM32F407ZG_FLASH.ld']}
 def run(cmd):
  cmds.append([str(x) for x in cmd]);r=subprocess.run(cmd,cwd=ROOT,text=True,encoding='utf8',errors='replace',capture_output=True)
  logs.append(r.stdout+r.stderr)
  if r.stdout.strip():print(r.stdout)
  if r.stderr.strip():print(r.stderr,file=sys.stderr)
  (out/'build.log').write_text('\n'.join(logs),'utf8')
  if r.returncode:raise SystemExit(r.returncode)
  return r.stdout
 objects=[]
 for src in sources()+[ROOT/'Core/Startup/startup_stm32f407xx.s']:
  rel=src.relative_to(ROOT);obj=out/('obj/'+'_'.join(rel.parts)+'.o');obj.parent.mkdir(exist_ok=True)
  flags=['-x','assembler-with-cpp'] if src.suffix=='.s' else ['-std=c11','-Wall','-Wextra','-Werror=implicit-function-declaration']
  # ST's shared F4 driver has unused Banks parameters on single-bank F407.
  # Limit this suppression to third-party source; keep application diagnostics.
  if 'Drivers' in rel.parts:flags+=['-Wno-unused-parameter']
  run([str(gcc),*common,*flags,'-c',str(src),'-o',str(obj)]);objects.append(obj)
 elf=out/'F407_Straight_CAN1.elf'
 run([str(gcc),*common,*map(str,objects),'-T',str(ROOT/'STM32F407ZG_FLASH.ld'),
      '--specs=nano.specs','--specs=nosys.specs','-Wl,--gc-sections','-Wl,-Map='+str(out/'F407_Straight_CAN1.map'),
      '-Wl,--print-memory-usage','-Wl,--start-group','-lc','-lm','-Wl,--end-group','-o',str(elf)])
 for fmt,ext in [('ihex','hex'),('binary','bin')]:
  run([str(gcc.parent/('arm-none-eabi-objcopy'+suffix)),'-O',fmt,str(elf),str(elf.with_suffix('.'+ext))])
 size=run([str(gcc.parent/('arm-none-eabi-size'+suffix)),str(elf)])
 version=run([str(gcc),'--version']).splitlines()[0]
 assert all(hashlib.sha256((ROOT/p).read_bytes()).hexdigest()==sha for p,sha in src_hash.items()), 'Sources changed during build; rerun build for a consistent artifact'
 (out/'build_record.json').write_text(json.dumps({'compiler':version,'defines':a.define,'size':size,'commands':cmds,
  'source_sha256':src_hash,'hardware_tested':False,'sha256':{p.name:hashlib.sha256(p.read_bytes()).hexdigest() for p in [elf,elf.with_suffix('.hex'),elf.with_suffix('.bin')]}},indent=2),'utf8')
 print('BUILD OK: '+str(elf))
if __name__=='__main__':main()
