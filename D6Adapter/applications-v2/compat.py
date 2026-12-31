"""MSVC's __m128 exposes named integer members. Use the same lane values on MinGW."""
from pathlib import Path
import shutil,os,difflib,re
W=Path(os.environ['W'])
src=Path(os.environ['A']).parent/'D6/physx/include'
root=W/'physx/include'
if not root.exists():shutil.copytree(src,root)
header='foundation/PxVecMathSSE.h'
a=(src/header).read_text()
b=a
def replace_body(key,body):
    global b
    start=b.index('{',b.index(' '+key+'('))
    end=b.index('\n}',start)
    assert '.m128_' in b[start:end]
    b=b[:start+1]+'\n'+body+b[end:]
replace_body('V4U16CompareGt','''    PxU16 av[8],bv[8],rv[8];
    __builtin_memcpy(av,&a,16);__builtin_memcpy(bv,&b,16);
    for(unsigned i=0;i<8;++i)rv[i]=PxU16(av[i]>bv[i]);
    VecU16V result;__builtin_memcpy(&result,rv,16);return result;''')
replace_body('Vec4V_From_VecU32V','''    PxU32 v[4];__builtin_memcpy(v,&a,16);
    return V4LoadXYZW(PxF32(v[0]),PxF32(v[1]),PxF32(v[2]),PxF32(v[3]));''')
replace_body('U4LoadXYZW','''    const PxU32 v[4]={x,y,z,w};
    VecU32V result;__builtin_memcpy(&result,v,16);return result;''')
if (root/header).read_text()!=b:(root/header).write_text(b)
(Path(os.environ['R'])/'windows-compat.patch').write_text(''.join(difflib.unified_diff(a.splitlines(True),b.splitlines(True),'original/'+header,'private/'+header)))

# Preserve all original 16-byte layout contracts under GNU Windows.
n='foundation/PxPreprocessor.h'
x=(src/n).read_text()
y=re.sub(r'(#ifndef PX_ALIGN\s*#if PX_WINDOWS_FAMILY)(\s*\n)',r'\1 && !PX_GCC_FAMILY\2',x)
assert x!=y
if (root/n).read_text()!=y:(root/n).write_text(y)
with (Path(os.environ['R'])/'windows-compat.patch').open('a') as out:
    out.write(''.join(difflib.unified_diff(x.splitlines(True),y.splitlines(True),'original/'+n,'private/'+n)))

n='foundation/windows/PxWindowsTrigConstants.h'
x=(src/n).read_text()
y=x.replace('__declspec(align(16)) struct PX_VECTORF32','struct alignas(16) PX_VECTORF32')
assert x!=y
if (root/n).read_text()!=y:(root/n).write_text(y)
with (Path(os.environ['R'])/'windows-compat.patch').open('a') as out:
    out.write(''.join(difflib.unified_diff(x.splitlines(True),y.splitlines(True),'original/'+n,'private/'+n)))
