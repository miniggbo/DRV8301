import ast,importlib.util,pathlib,subprocess,tempfile,unittest
ROOT=pathlib.Path(__file__).resolve().parents[1]
def fixture():
    tree=ast.parse((ROOT/'tests/foc_run_adapter_test.py').read_text(encoding='utf-8'))
    method=next(n for n in ast.walk(tree) if isinstance(n,ast.FunctionDef) and n.name=='test_actual_adapter_guards_and_stop_during_initialization')
    environment={'ast':ast,'ROOT':ROOT};statements=[]
    for node in method.body:
        statements.append(node)
        if isinstance(node,ast.Assign) and any(isinstance(t,ast.Name) and t.id=='source' for t in node.targets):break
    exec(compile(ast.Module(body=statements,type_ignores=[]),str(ROOT/'tests/foc_run_adapter_test.py'),'exec'),environment)
    modules=next(ast.literal_eval(n.value) for n in ast.walk(method) if isinstance(n,ast.Assign) and any(isinstance(t,ast.Name) and t.id=='modules' for t in n.targets))
    return environment['fake'],environment['source'].split('int main(void){')[0],modules
class InductanceAdapterTest(unittest.TestCase):
    def test_actual_adc_dry_capture_and_faults(self):
        self.assertIn('FOC_INDUCTANCE_DRY',(ROOT/'Core/Inc/foc_run.h').read_text(encoding='utf-8'),'缺少独立关桥采集配置')
        fake,prefix,modules=fixture();fake=fake.replace('uart_calls++;','uart_calls++;fwrite(b,1,n,stdout);',1);code=prefix+r'''
int main(void){
 reset();assert(!foc_run_start(true));off();
 assert(foc_run_arm());assert(!foc_run_start(true));off();
 assert(!foc_run_rotate(false,foc_run_generation()));off();
 reset();dwt_read_step=1;assert(foc_run_start(false));
 for(unsigned i=0;i<320;i++){frame(i);assert(run_state.active && !run_state.powered && !run_state.bridge && !timer1.CCER && !(timer1.BDTR&TIM_BDTR_MOE) && !timer8.CCER);}
 assert(motor_inductance_capture_count()==256 && !motor_inductance_capture_fault());
 motor_inductance_record_t first,last;assert(motor_inductance_capture_get(0,&first) && motor_inductance_capture_get(255,&last));
 assert(first.period==64 && !first.applied_valid && last.period==319 && last.applied_valid && last.compare[1]==1500);
 assert(first.raw_u==32768 && last.raw_v==32760 && first.offset_v==32760 && last.source==1);
 update(320);off();assert(!run_state.reason && foc_run_dump());
 assert(motor_inductance_capture_complete());
 reset();dwt_read_step=1;assert(foc_run_start(false));for(unsigned i=0;i<320;i++)frame(i);
 foc_run_stop();off();assert(!motor_inductance_capture_complete());
 const uint32_t captured_reason=motor_inductance_capture_reason();assert(captured_reason==FOC_RUN_CANCEL);
 assert(foc_run_clear());assert(!motor_inductance_capture_complete() && motor_inductance_capture_reason()==captured_reason);
 reset();dwt_read_step=1;assert(foc_run_start(false));for(unsigned i=0;i<319;i++)frame(i);
 update(319);update(320);off();assert(run_state.reason==FOC_RUN_MODEL && !motor_inductance_capture_complete());
 reset();dwt_read_step=1;assert(foc_run_start(false));for(unsigned i=0;i<65;i++)frame(i);
 unmask_action=1;frame(65);off();assert(motor_inductance_capture_count()==1);
 reset();stop_during_driver=true;assert(!foc_run_start(false));off();
 for(unsigned fault=0;fault<11;fault++){
  reset();dwt_read_step=1;assert(foc_run_start(false));for(unsigned i=0;i<65;i++)frame(i);
  update(65);timer1.CNT=3300;clock_register.CYCCNT+=13200;adc1.ISR=adc2.ISR=ADC_FLAG_JEOS;adc1.JDR1=32768;adc2.JDR1=32760;
  if(fault==0)adc1.JDR1=65000;if(fault==1)bus_ok=false;if(fault==2)timer5.SR=TIM_SR_UIF;
  if(fault==3)adc2.ISR=0;if(fault==4)timer1.CNT=5820;if(fault==5)dwt_read_step=6000;
  if(fault==6)run_state.powered=true;if(fault==7)run_state.stream.offset_u++;
  if(fault==8)timer8.CCER=1;if(fault==9)write_fault_channel=1,write_fault_action=1;
  if(fault==10)adc1.JDR1=32768+3500;
  assert(foc_run_adc_irq());off();
  const unsigned reasons[]={FOC_RUN_OVERCURRENT,FOC_RUN_BUS,FOC_RUN_TIMEOUT,FOC_RUN_ADC,FOC_RUN_TIMING,FOC_RUN_MATH,FOC_RUN_OUTPUT,FOC_RUN_MODEL,FOC_RUN_OUTPUT,FOC_RUN_TIMING,FOC_RUN_OVERCURRENT};
  if(run_state.reason!=reasons[fault])fprintf(stderr,"fault=%u actual=%u expected=%u\n",fault,(unsigned)run_state.reason,reasons[fault]);
  assert(run_state.reason==reasons[fault]);
 }
 reset();dwt_read_step=1;assert(foc_run_start(false));for(unsigned i=0;i<65;i++)frame(i);
 clock_register.CYCCNT+=72000;timer5.SR=TIM_SR_UIF;foc_run_watchdog_irq();off();assert(run_state.reason==FOC_RUN_TIMEOUT);
 return 0;
}'''
        with tempfile.TemporaryDirectory() as directory:
            folder=pathlib.Path(directory);(folder/'fake.h').write_text(fake,encoding='utf-8')
            for name in ('adc.h','tim.h','drv8301.h','usart.h'):(folder/name).write_text('#include "fake.h"\n',encoding='utf-8')
            path=folder/'test.c';path.write_text(code,encoding='utf-8')
            for opt in ('-O0','-O2'):
                exe=path.with_suffix('.exe');r=subprocess.run(['gcc','-std=gnu11',opt,'-DFOC_INDUCTANCE_DRY=1','-DFOC_RUNTIME_ONLY=1','-DFOC_ENABLE_TRIGGER_PROBE=0','-Werror=implicit-function-declaration','-I',str(folder),'-I',str(ROOT/'Core/Inc'),'-I',str(ROOT/'Core/Src'),str(path),*[str(ROOT/'Core/Src'/m) for m in modules],str(ROOT/'Core/Src/motor_inductance_capture.c'),'-lm','-o',str(exe)],capture_output=True,text=True)
                self.assertEqual(r.returncode,0,r.stderr);r=subprocess.run([str(exe)],capture_output=True,text=True);self.assertEqual(r.returncode,0,r.stderr)
                spec=importlib.util.spec_from_file_location('ind_decode',ROOT/'tools/foc_inductance_decode.py');decoder=importlib.util.module_from_spec(spec);spec.loader.exec_module(decoder)
                decoded=decoder.decode(r.stdout);self.assertEqual(len(decoded['rows']),256);self.assertEqual(decoded['noise']['u']['std_ma'],0)
if __name__=='__main__':unittest.main()
