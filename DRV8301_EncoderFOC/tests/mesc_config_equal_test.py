"""对完整对象字节作黄金比较，覆盖不同尺寸及每个填充位。"""
import pathlib,subprocess,tempfile,unittest
ROOT=pathlib.Path(__file__).resolve().parents[1]
class ConfigEqualTest(unittest.TestCase):
    def test_all_words_and_each_byte(self):
        code=r'''
#include "mesc_config_equal.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>
static void compare(const void *a,const void *b,size_t size){
 assert(mesc_config_equal(a,b,size)==(memcmp(a,b,size)==0));
 assert(mesc_config_equal(b,a,size)==(memcmp(a,b,size)==0));
}
int main(void){
 _Alignas(4) unsigned char a[256],b[256];unsigned count=0;
 for(size_t size=0;size<=sizeof(a);size+=4){
  for(unsigned i=0;i<sizeof(a);i++)a[i]=b[i]=(unsigned char)(i*73+11);
  compare(a,b,size);count++;
  for(size_t position=0;position<size;position++)for(unsigned bit=0;bit<8;bit++){
   b[position]^=1U<<bit;compare(a,b,size);b[position]^=1U<<bit;count++;
  }
 }
 uint32_t words[]={0,0x80000000U,0x7fc00000U,0x7fc00001U,0x7f800000U,0xff800000U};
 for(unsigned i=0;i<6;i++)for(unsigned j=0;j<6;j++)compare(&words[i],&words[j],4);
 printf("%u个尺寸/单比特对照及符号零、NaN/Inf位比较通过\n",count);return 0;
}
'''
        folder=ROOT/'build/host-tests';folder.mkdir(parents=True,exist_ok=True)
        with tempfile.TemporaryDirectory(dir=folder) as temporary:
            path=pathlib.Path(temporary);source=path/'check.c';source.write_text(code,encoding='utf-8')
            for flags in (['-O0'],['-O2'],['-O3','-flto']):
                exe=path/'check.exe';command=['gcc','-std=gnu11',*flags,'-Wall','-Wextra','-Werror','-I',str(ROOT/'Core/Inc'),str(source),'-o',str(exe)]
                built=subprocess.run(command,capture_output=True,text=True,encoding='utf-8');self.assertEqual(built.returncode,0,built.stderr)
                ran=subprocess.run([str(exe)],capture_output=True,text=True,encoding='utf-8');self.assertEqual(ran.returncode,0,ran.stdout+ran.stderr);print(' '.join(flags),ran.stdout.strip())
if __name__=='__main__':unittest.main()
