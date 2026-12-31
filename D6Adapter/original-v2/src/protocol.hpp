#pragma once
#include <d6x/original.h>
#include <sys/socket.h>
#include <cerrno>
#include <cstddef>
#include <cstring>
#include <type_traits>
namespace wire {
enum Op : uint32_t { Open,Stop,Configure,AddBody,RemoveBody,Change,State,AddJoint,RemoveJoint,Update,Control,Result,Step,Conveyor,GetJoint,GetWorld };
constexpr uint32_t magic=D6O_PROTOCOL;
struct Command {
    uint32_t tag=magic;
    Op op;
    uint64_t id=0;
    uint32_t action=0;
    D6Quat seed[2]{};
    alignas(8) unsigned char bytes[sizeof(D6OJoint)]{};
    template<class T> T get() const {
        static_assert(sizeof(T)<=sizeof(bytes) && std::is_trivially_copyable<T>::value);
        T x;std::memcpy(&x,bytes,sizeof(T));return x;
    }
};
struct Reply {
    uint32_t tag=magic;
    D6Status rc=D6_OK;
    char message[384]{};
    uint32_t count=0;
    alignas(8) unsigned char bytes[sizeof(D6OResult)];
    template<class T> void put(const T& x) {
        static_assert(sizeof(T)<=sizeof(bytes) && std::is_trivially_copyable<T>::value);
        std::memcpy(bytes,&x,sizeof(T));count=sizeof(T);
    }
};
constexpr size_t offset=offsetof(Reply,bytes);
inline bool sendPacket(int fd,const void* p,size_t n) {
    ssize_t s;
    do { s=send(fd,p,n,MSG_NOSIGNAL); }while(s<0 && errno==EINTR);
    return s==ssize_t(n);
}
inline ssize_t readPacket(int fd,void* p,size_t n) {
    ssize_t s;
    do { s=recv(fd,p,n,MSG_TRUNC); }while(s<0 && errno==EINTR);
    return s;
}
}
