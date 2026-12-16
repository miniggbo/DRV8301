"""仅烧录独立关桥版本并启用TIM3输入计数，不发送任何电机启动命令。"""
import hashlib,json,pathlib,sys,time,subprocess
import serial
ROOT=pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'tools'))
import mesc_control_board_check as hardware
from mesc_bridge_probe_run import locked_snapshot
hardware.ROOT=ROOT;hardware.PREFIX='encoder-stream-v2-20261212'
def receive(port,seconds):
 data=bytearray();end=time.monotonic()+seconds
 while time.monotonic()<end:data.extend(port.read(4096))
 return data

def main():
 (ROOT/'evidence').mkdir(exist_ok=True);target=ROOT/'evidence/encoder-stream-v2-result.json'
 if target.exists():raise RuntimeError('不覆盖已有硬件记录')
 elf=ROOT/'build/EncoderDry/DRV8301_EncoderFOC.elf';audit=json.loads((ROOT/'build/encoder-stream-v2-audit.json').read_text());assert hashlib.sha256(elf.read_bytes()).hexdigest()==audit['elf_sha256'] and not audit['power_capable']
 connect=['-c','port=SWD',f'sn={hardware.SN}','mode=HOTPLUG','freq=1000'];boot=bytearray();result={'motor_started':False,'elf_sha256':audit['elf_sha256']}
 with serial.Serial('COM23',115200,timeout=.1) as port:
  try:
   port.write(b'STOP\r\n');port.flush();receive(port,.3)
   locked,before=locked_snapshot(connect,'before');assert locked,'烧录前未确认关桥'
   hardware.run('flash',['-c','port=SWD',f'sn={hardware.SN}','mode=UR','freq=1000','-d',str(elf),'-v','-rst']);boot.extend(receive(port,3));assert b'POWER_DISABLED' in boot,boot.decode(errors='replace')
   locked,afterboot=locked_snapshot(connect,'boot');assert locked
   expected=ROOT/'evidence/encoder-stream-v2-expected.bin';actual=ROOT/'evidence/encoder-stream-v2-readback.bin'
   subprocess.run([hardware.OBJCOPY,'-O','binary','--only-section=.itcm',str(elf),str(expected)],check=True)
   hardware.run('itcm',connect+['-u','0x100',str(expected.stat().st_size),str(actual)]);assert expected.read_bytes()==actual.read_bytes()
   port.write(b'ENC1 START\r\n');port.flush();data=receive(port,.5);boot.extend(data);assert b'ENC1 STARTED INPUT_ONLY BRIDGE_OFF' in data,data.decode(errors='replace')
   port.write(b'ENC2 START\r\n');port.flush();data=receive(port,.5);boot.extend(data);assert b'ENC2 STARTED INPUT_ONLY BRIDGE_OFF' in data,data.decode(errors='replace')
   rows=[]
   for index in range(8):
    port.write(b'ENC1 READ\r\n' if index%2==0 else b'ENC2 READ\r\n');port.flush();data=receive(port,.3);boot.extend(data);assert b'INPUT_ONLY=1' in data and b'BRIDGE_OFF=1' in data;rows.append(data.decode(errors='replace').strip())
   port.write(b'ENC STREAM ON\r\n');port.flush();data=receive(port,1.2);boot.extend(data);assert b'ENC STREAM ON RATE_HZ=10' in data and data.count(b'T_MS=')>=10,data.decode(errors='replace')
   stream_lines=data.decode(errors='replace').splitlines()
   port.write(b'ENC STREAM OFF\r\n');port.flush();data=receive(port,.3);boot.extend(data);assert b'ENC STREAM OFF' in data
   data=receive(port,.3);boot.extend(data);assert b'T_MS=' not in data
   result.update(passed=True,initial_readings=rows,itcm_exact_match=True,counter_left_running_input_only=True,stream_lines=stream_lines,stream_stop_verified=True)
  finally:
   port.write(b'STOP\r\n');port.flush();boot.extend(receive(port,.2));locked,registers=locked_snapshot(connect,'after');result['final_bridges_locked']=locked
   if result.get('passed') and locked:
    port.write(b'ENC STREAM ON\r\n');port.flush();data=receive(port,.3);boot.extend(data);assert b'ENC STREAM ON RATE_HZ=10' in data
    result['stream_left_enabled_input_only']=True
   (ROOT/'evidence/encoder-stream-v2-boot.txt').write_bytes(boot);target.write_text(json.dumps(result,ensure_ascii=False,indent=2),encoding='utf-8')
 print(json.dumps(result,ensure_ascii=False))
if __name__=='__main__':main()
