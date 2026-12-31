// Stack-only. Negative RTTI results belong to one traversal, never to a
// frame, DLL or constraint ID. Include the base subobject offset so that
// multiple inheritance cannot confuse two distinct source bases.
#include <typeinfo>
#include <cstdint>
namespace btIdle {
struct Absent {
    const std::type_info* kind;
    std::uintptr_t offset;
};
struct Providers {
    Absent recent[4] = {};
    unsigned next = 0;
    btBackendPreparation* find(btTypedConstraint* owner) {
        if (!owner) return nullptr;
        const auto* kind = &typeid(*owner);
        const auto offset = reinterpret_cast<std::uintptr_t>(owner) -
            reinterpret_cast<std::uintptr_t>(dynamic_cast<void*>(owner));
        for (const auto& t:recent)
            if (kind == t.kind && offset == t.offset) return nullptr;
        auto* ext = dynamic_cast<btBackendPreparation*>(owner);
        if (!ext) recent[next++ & 3u] = Absent{kind,offset};
        return ext;
    }
};
template<class Pool> inline bool ordinaryPool(Pool& rows) {
    Providers test;
    btTypedConstraint* prior=nullptr;
    for(int i=0;i<rows.size();++i){
        auto* q=static_cast<btTypedConstraint*>(rows[i].m_originalContactPoint);
        if(q!=prior && test.find(q))return false;
        prior=q;
    }
    return true;
}
inline bool ordinary(const btAlignedObjectArray<btTypedConstraint*>& constraints) {
    Providers check;
    for (int i=0;i<constraints.size();++i)
        if (check.find(constraints[i])) return false;
    return true;
}
}
#ifdef D6HC_INSTRUMENT
extern "C" void d6hc_trace(unsigned);
#define D6HC_MARK(x) d6hc_trace(x)
#else
#define D6HC_MARK(x) ((void)0)
#endif
