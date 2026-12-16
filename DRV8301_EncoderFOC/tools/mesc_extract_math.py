"""从固定上游原样抽取角度依赖，保留原版权与ODrive来源。"""
import argparse,hashlib,pathlib
EXPECTED='3d46e63d1877023b8b53a43c65702ecdae40a27261e4ad30c35c267cc9daf7a1'
def function(source,name,kind='float'):
    start=source.index(kind+' '+name+'(');opening=source.index('{',start);depth=1;end=opening+1
    while depth:
        depth+=(source[end]=='{')-(source[end]=='}');end+=1
    return source[start:end]
def main():
    parser=argparse.ArgumentParser(description=__doc__);parser.add_argument('--source',type=pathlib.Path,required=True);parser.add_argument('--output',type=pathlib.Path,required=True);args=parser.parse_args()
    raw=args.source.read_bytes()
    if hashlib.sha256(raw).hexdigest()!=EXPECTED:raise ValueError('上游角度函数来源SHA不符')
    source=raw.decode('utf-8')
    output=source[:source.index('#include')]+'\n#include <math.h>\n#include "MESCfoc.h"\n'+source[source.index('// fast_atan2 based'):source.index('float min(float')]+ '\n'.join(function(source,name) for name in ('min','max','fast_atan2'))+'\n'+function(source,'OLGenerateAngle','void')+'\n'
    args.output.parent.mkdir(parents=True,exist_ok=True)
    args.output.write_text(output,encoding='utf-8',newline='\n')
if __name__=='__main__':main()
