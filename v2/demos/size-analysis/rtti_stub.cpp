// Experiment: define the three type_info vtables so libc++abi's
// private_typeinfo.o (the __dynamic_cast machinery) isn't linked.
extern "C" {
__attribute__((used)) void* _ZTVN10__cxxabiv117__class_type_infoE[10] = {};
__attribute__((used)) void* _ZTVN10__cxxabiv120__si_class_type_infoE[10] = {};
__attribute__((used)) void* _ZTVN10__cxxabiv121__vmi_class_type_infoE[10] = {};
}
