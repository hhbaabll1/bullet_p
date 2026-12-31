// Linked only into the allocation probe. Caller and solver run synchronously on the same thread.
#include <new>
#include <cstddef>
#include <cstdio>
#include <cstdlib>

namespace {
struct Scope {
    bool active;
    std::size_t count, bytes, arrays, aligned;
};
thread_local Scope current{};

void* allocate(std::size_t bytes, bool array, std::size_t alignment) {
    for (;;) {
        void* p=nullptr;
        const auto size=bytes?bytes:1;
        if (alignment) {
            if (posix_memalign(&p, alignment<sizeof(void*)?sizeof(void*):alignment, size)) p=nullptr;
        } else p=std::malloc(size);
        if (p) {
            if (current.active) {
                ++current.count;
                current.bytes+=bytes;
                current.arrays+=array;
                current.aligned+=alignment!=0;
            }
            return p;
        }
        auto handler=std::get_new_handler();
        if (!handler) throw std::bad_alloc();
        handler();
    }
}
}

void alloc_begin() {
    if(current.active) std::abort();
    current={true,0,0,0,0};
}
void alloc_end(int sample,int frame) {
    if (!current.active) std::abort();
    current.active=false;
    std::fprintf(stderr,"ALLOC,%d,%d,%zu,%zu,%zu,%zu\n",sample,frame,current.count,current.bytes,current.arrays,current.aligned);
}

#define REPLACE(arr, is_array) \
void* operator new arr(std::size_t n) {return allocate(n,is_array,0);} \
void* operator new arr(std::size_t n,std::align_val_t a) {return allocate(n,is_array,std::size_t(a));} \
void* operator new arr(std::size_t n,const std::nothrow_t&) noexcept {try {return allocate(n,is_array,0);} catch (...) {return nullptr;}} \
void* operator new arr(std::size_t n,std::align_val_t a,const std::nothrow_t&) noexcept {try {return allocate(n,is_array,std::size_t(a));} catch (...) {return nullptr;}} \
void operator delete arr(void* p) noexcept {std::free(p);} \
void operator delete arr(void* p,std::size_t) noexcept {std::free(p);} \
void operator delete arr(void* p,std::align_val_t) noexcept {std::free(p);} \
void operator delete arr(void* p,std::size_t,std::align_val_t) noexcept {std::free(p);} \
void operator delete arr(void* p,const std::nothrow_t&) noexcept {std::free(p);} \
void operator delete arr(void* p,std::align_val_t,const std::nothrow_t&) noexcept {std::free(p);}
REPLACE(,false)
REPLACE([],true)
#undef REPLACE
