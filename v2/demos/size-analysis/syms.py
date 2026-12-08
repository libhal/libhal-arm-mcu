import subprocess, sys, collections
NM='/Users/kammce/.conan2/p/b/llvm-fbb031302e8fa/p/bin/llvm-nm'
def syms(path):
    out = subprocess.run([NM,'-S','--size-sort','-C',path],capture_output=True,text=True).stdout
    r = {}
    for l in out.splitlines():
        p = l.split(' ',3)
        if len(p) < 4: continue
        addr, size, kind, name = p
        r[name] = (int(size,16), kind, addr)
    return r
if __name__ == '__main__':
    s = syms(sys.argv[1]); n = int(sys.argv[2]) if len(sys.argv) > 2 else 50
    for name,(size,kind,addr) in sorted(s.items(), key=lambda x:-x[1][0])[:n]:
        print(f"{size:6d} {kind} {name[:150]}")
