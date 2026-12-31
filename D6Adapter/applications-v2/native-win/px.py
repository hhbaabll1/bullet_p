from pathlib import Path
import shutil, difflib
root=Path(__file__).resolve().parent
def save(p,v):
 if not p.exists() or p.read_text()!=v:p.write_text(v)
src=root.parent/'D6/physx/include'
dest=root/'private/abi/include'
if not dest.exists():shutil.copytree(src,dest)
f='foundation/PxVecMathSSE.h'
before=(src/f).read_text()
def change(t,start,end,repl):
 assert t.count(start)==1 and t.count(end)==1
 i=t.index(start)
 return t[:i]+repl+t[t.index(end,i)+len(end):]
t=change(before,'result.m128_u16[0] =','(b).m128_u16[7]);','''PxU16 av[8], bv[8], rv[8];
    __builtin_memcpy(av,&a,sizeof(av));
    __builtin_memcpy(bv,&b,sizeof(bv));
    for(unsigned i=0;i<8;i++)rv[i]=PxU16(av[i]>bv[i]);
    __builtin_memcpy(&result,rv,sizeof(rv));''')
t=t.replace('Vec4V result = V4LoadXYZW(PxF32(a.m128_u32','PxU32 vals[4]; __builtin_memcpy(vals,&a,sizeof(vals));\n    Vec4V result = V4LoadXYZW(PxF32(vals').replace('PxF32(a.m128_u32','PxF32(vals')
t=change(t,'result.m128_u32[0] = x;','result.m128_u32[3] = w;','''const PxU32 vals[4]={x,y,z,w};
    __builtin_memcpy(&result,vals,sizeof(vals));''')
assert '.m128_u' not in t
save(dest/f,t)
patch=''.join(difflib.unified_diff(before.splitlines(True),t.splitlines(True),f,'private/'+f))
# LLP64 long is 4 bytes. Keep PhysX's 8-byte probe and use its standard Windows long long branch.
f='foundation/PxPreprocessor.h'
before=(src/f).read_text()
old='#if PX_APPLE_FAMILY || (PX_CLANG && !PX_ARM)\n\tstruct PxPackValidation'
assert before.count(old)==1 and 'PX_OFFSET_OF(PxPackValidation, a) == 8' in before
t=before.replace(old,old.replace('!PX_ARM)','!PX_ARM && !PX_WINDOWS_FAMILY)'))
guard='#ifndef PX_ALIGN\n\t#if PX_WINDOWS_FAMILY\n'
assert t.count(guard)==1
t=t.replace(guard,guard.replace('PX_WINDOWS_FAMILY','PX_WINDOWS_FAMILY && !PX_GCC_FAMILY'))
save(dest/f,t)
patch+=''.join(difflib.unified_diff(before.splitlines(True),t.splitlines(True),f,'private/'+f))
f='foundation/windows/PxWindowsTrigConstants.h'
before=(src/f).read_text()
old='__declspec(align(16)) struct PX_VECTORF32'
assert before.count(old)==1
t=before.replace(old,'struct alignas(16) PX_VECTORF32')
idx=t.index('};',t.index('struct alignas(16) PX_VECTORF32'))+2
t=t[:idx]+'\nstatic_assert(alignof(PX_VECTORF32)==16,"PhysX SIMD constants alignment");'+t[idx:]
save(dest/f,t)
patch+=''.join(difflib.unified_diff(before.splitlines(True),t.splitlines(True),f,'private/'+f))
save(root/'logs/port.patch',patch)
