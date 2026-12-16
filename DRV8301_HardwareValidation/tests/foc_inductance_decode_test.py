import importlib.util,pathlib,unittest
ROOT=pathlib.Path(__file__).resolve().parents[1]
class InductanceDecodeTest(unittest.TestCase):
    def decode(self,text):
        path=ROOT/'tools/foc_inductance_decode.py';self.assertTrue(path.exists(),'缺少原始记录严格解码器')
        spec=importlib.util.spec_from_file_location('ind_decode',path);module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module);return module.decode(text)
    def log(self):
        lines=['INDMETA1 count=256 capacity=256 complete=1 reason=0 fault=0 source=1 powered=0 excitation=0 hardware_qualified=0 frame_clock=480000000 frame_time=SOFTWARE trigger=2790 ready=3210 close=5820 timer_period=6000 gain=20 shunt_mohm=5 correction_num=10161 correction_den=10000']
        for n in range(256):
            cycle=(0xffff0000+n*24000)&0xffffffff
            row=[64+n,cycle,64+n if n else 0,11500,(cycle-13000)&0xffffffff,(cycle-1)&0xffffffff,
                32768+n%3-1,32760,32768,32760,3300,3300,*([1500]*3 if n else [0]*3),1,int(n!=0),1,0]
            lines.append('INDRAW1,'+','.join(map(str,row)))
        return '\n'.join([*lines,'INDEND1 count=256'])
    def test_complete_noise_only_wrap_and_statistics(self):
        result=self.decode(self.log());self.assertEqual(len(result['rows']),256)
        self.assertGreater(result['noise']['u']['std_ma'],0);self.assertEqual(result['noise']['v']['std_ma'],0)
        self.assertFalse(result['current_error_bound_certified']);self.assertFalse(result['inductance_identification_allowed'])
        self.assertEqual(result['timestamp_domain'],'SOFTWARE_FRAME_NOT_ADC_APERTURE')
    def test_corrupt_truncated_source_excitation_and_duplicate_rejected(self):
        log=self.log();lines=log.splitlines()
        cases=[log.replace('complete=1','complete=0'),log.replace('excitation=0','excitation=1'),log.replace('source=1 powered','source=3 powered'),
            '\n'.join(lines[:-1]),'\n'.join(lines[:55]+lines[56:]),log+'\n'+lines[0],log.replace('gain=20','gain=0')]
        for case in cases:
            with self.subTest(case=case[:50]),self.assertRaises(ValueError):self.decode(case)
    def test_raw_and_metadata_tampering_rejected(self):
        lines=self.log().splitlines()
        for field,value in ((0,'99'),(1,'5'),(6,'0'),(8,'32769'),(10,'3301'),(11,'5820'),(12,'1501'),(15,'3'),(16,'0'),(18,'3'),(18,'1')):
            changed=lines.copy();parts=changed[2].split(',');parts[field+1]=value;changed[2]=','.join(parts)
            with self.subTest(field=field),self.assertRaises(ValueError):self.decode('\n'.join(changed))
if __name__=='__main__':unittest.main()
