import subprocess, re, shlex, sys, os
os.chdir(sys.argv[1])
cmd = open(sys.argv[2]).read().strip()
cxx = shlex.split(cmd)[0]
cc = cxx[:-2]
flags = ["-target","armv7m-none-eabi","-mcpu=cortex-m3","-mfloat-abi=soft","-Os","-ffunction-sections","-c"]
subprocess.run([cxx,*flags,"../../../size-analysis/rtti_stub.cpp","-o","rtti_stub.o"],check=True)
open("abort_stub.c","w").write("extern void _exit(int) __attribute__((noreturn));\nvoid abort(void) { _exit(134); }\n")
subprocess.run([cc,*flags,"abort_stub.c","-o","abort_stub.o"],check=True)
base = re.sub(r" -o \S+", " -o usb_v", cmd)
steps = [("baseline (main)", lambda c: c),
         ] + ([] if len(sys.argv) > 3 else [("+ integer printf", lambda c: c+" -Wl,--defsym=vfprintf=__i_vfprintf")]) + [
         ("+ semihosting off", lambda c: c.replace("-lcrt0-semihost -lsemihost","-lcrt0")),
         ("+ libexcept RTTI vtables", lambda c: c.replace(cxx+" ", cxx+" rtti_stub.o ",1)),
         ("+ abort() without signals (#306)", lambda c: c.replace(cxx+" ", cxx+" abort_stub.o ",1))]
c = base
for name, f in steps:
    c = f(c)
    r = subprocess.run(c, shell=True, capture_output=True, text=True)
    if r.returncode: print("FAIL", name, r.stderr[-800:]); break
    out = subprocess.run(["llvm-size","usb_v"],capture_output=True,text=True).stdout.splitlines()[1].split()
    print(f"| {name} | {int(out[0]):,} | {int(out[1]):,} | {int(out[2]):,} |")
open("trimmed_link.txt","w").write(c)
