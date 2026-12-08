import re, sys, collections, subprocess
CXXFILT='/Users/kammce/.conan2/p/b/llvm-fbb031302e8fa/p/bin/llvm-cxxfilt'
FLASH = ('.boot_flash','.text','.except_ordered','.except_unordered','.rodata','.data')
RAM = ('.data','.tbss','.bss')
def bucket_for_symbol(name):
    n = name
    rules = [
        ('libexcept', ('except::','__wrap___cxa','__wrap__Unwind','__wrap_sys','_GLOBAL__sub_I_exception')),
        ('libc++abi RTTI/dynamic_cast', ('__cxxabiv1','__dynamic_cast','typeinfo','vtable for __cxxabiv1')),
        ('libc++abi other', ('__cxa','std::terminate','std::__terminate','std::set_terminate','__abort_message','std::exception','std::bad')),
        ('arm-mcu stm32f1', ('hal::stm32f1','hal::stm32_generic','vtable for hal::stm32f1','vtable for hal::stm32_generic','typeinfo for hal::stm32')),
        ('arm-mcu cortex_m', ('hal::cortex_m','vtable for hal::cortex_m','void hal::cortex_m')),
        ('libhal-util', ('hal::v6','hal::print','hal::write','vtable for hal::v6')),
        ('libhal', ('hal::v5','vtable for hal::v5','typeinfo for hal::v5','typeinfo name for hal::v5','hal::')),
        ('demo app', ('initialize_platform','application','resources::','(anonymous namespace)','main','arm_mcu_demos')),
    ]
    for b, prefixes in rules:
        for p in prefixes:
            if n.startswith(p) or (' '+p) in n[:60]:
                return b
    return 'other: ' + n[:70]
def parse(path):
    lines = open(path).read().splitlines()[1:]
    out_sec = None
    flash, ram = collections.Counter(), collections.Counter()
    detail = collections.defaultdict(collections.Counter)
    cur_in = None
    in_re = re.compile(r'^\s*([0-9a-f]+)\s+([0-9a-f]+)\s+([0-9a-f]+)\s+(\d+)\s(.*)$')
    for l in lines:
        m = in_re.match(l)
        if not m: continue
        size = int(m.group(3),16); rest = m.group(5)
        depth = len(rest) - len(rest.lstrip(' '))
        text = rest.strip()
        if not text: continue
        if depth == 0:
            out_sec = text.split()[0]; cur_in=None; continue
        if depth == 8:
            mm = re.match(r'(.*?)(?:\((.*?)\))?:\((.*)\)$', text)
            if not mm: cur_in=None; continue
            path_, member, sect = mm.groups()
            arch = path_.split('/')[-1]
            cur_in = dict(arch=arch, member=member, sect=sect, size=size, syms=[])
            region = []
            if out_sec in FLASH: region.append(flash)
            if out_sec in RAM: region.append(ram)
            if arch.endswith('.lto.o'):
                # attribute by the first real symbol in the section
                cur_in['pending'] = region
            else:
                b = {'libc.a':'picolibc','libc++.a':'libc++/libc++abi','libclang_rt.builtins.a':'compiler-rt','libcrt0-semihost.a':'crt0-semihost','libsemihost.a':'semihost','libm.a':'libm'}.get(arch, arch)
                for r in region: r[b]+=size
                detail[b][(member or '') + ' ' + sect] += size
            continue
        if depth >= 16 and cur_in is not None and cur_in.get('pending') is not None:
            name = text
            if name.startswith('$'): continue
            dem = subprocess.run([CXXFILT, name], capture_output=True, text=True).stdout.strip()
            b = bucket_for_symbol(dem)
            for r in cur_in['pending']: r[b]+=cur_in['size']
            detail[b][dem[:110]] += cur_in['size']
            cur_in['pending'] = None
    return flash, ram, detail
if __name__ == '__main__':
    f, r, d = parse(sys.argv[1])
    print(f"FLASH total {sum(f.values())}")
    for k,v in f.most_common(): print(f"  {v:6d} {k}")
    print(f"RAM total {sum(r.values())}")
    for k,v in r.most_common(): print(f"  {v:6d} {k}")
    if len(sys.argv) > 2:
        for b in sys.argv[2:]:
            print(f"== {b}")
            for k,v in d[b].most_common(25): print(f"  {v:6d} {k}")
