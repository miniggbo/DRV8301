"""最小ABZ关桥镜像验证；不初始化或启动电机输出。"""
from pathlib import Path
import sys,hashlib,json,subprocess,time,re
import serial
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT/'tools'))
import mesc_control_board_check as h
from mesc_bridge_probe_run import locked_snapshot
h.ROOT=ROOT;h.PREFIX='minimal-abz-20261212'
def main():
 target=ROOT/'evidence/minimal-abz-result.json'
 if target.exists():raise RuntimeError('不覆盖记录')
 elf=ROOT/'build/MinimalABZ/ABZ_Minimal.elf';audit=json.loads((ROOT/'build/minimal-audit.json').read_text());assert hashlib.sha256(elf.read_bytes()).hexdigest()==audit['elf_sha256']
 connect=['-c','port=SWD',f'sn={h.SN}','mode=HOTPLUG','freq=1000'];locked,_=locked_snapshot(connect,'before');assert locked
 # 用户串口助手可以继续占用；ST-LINK烧录和读回不依赖串口。
 try:port=serial.Serial('COM23',115200,timeout=.1)
 except serial.SerialException:port=None
 try:
  h.run('flash',['-c','port=SWD',f'sn={h.SN}','mode=UR','freq=1000','-d',str(elf),'-v','-rst'])
  expected=ROOT/'evidence/minimal-abz-expected.bin';actual=ROOT/'evidence/minimal-abz-flash-readback.bin'
  subprocess.run([h.OBJCOPY,'-O','binary',str(elf),str(expected)],check=True)
  h.run('image',connect+['-u','0x08000000',str(expected.stat().st_size),str(actual)]);assert expected.read_bytes()==actual.read_bytes()
  lines=[]
  if port:
   data=bytearray();end=time.monotonic()+2
   while time.monotonic()<end:data.extend(port.read(4096))
   (ROOT/'evidence/minimal-abz-serial.txt').write_bytes(data);lines=[line for line in data.decode(errors='replace').splitlines() if line.startswith('ABZ_MIN ')]
   assert len(lines)>=5,lines
   ticks=[int(re.search(r'T_MS=(\d+)',line)[1]) for line in lines if re.search(r'T_MS=(\d+)',line)];assert len(set(ticks))>=5
  locked,registers=locked_snapshot(connect,'after');assert locked
  tim3=h.words(h.run('tim3',connect+['-r32','0x40000400','56']),0x40000400,14)
  r={'motor_started':False,'image_exact_match':True,'final_bridges_locked':locked,'elf_sha256':audit['elf_sha256'],'serial_available':port is not None,'serial_lines':lines,'TIM3':tim3,'source':'minimal_abz/main.c'}
  target.write_text(json.dumps(r,ensure_ascii=False,indent=2),encoding='utf-8');print(json.dumps(r,ensure_ascii=False))
 finally:
  if port:port.close()
if __name__=='__main__':main()
