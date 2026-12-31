#pragma once
#include <d6adapter/joint.hpp>
#include <LinearMath/btAlignedObjectArray.h>
#include <LinearMath/btQuaternion.h>
#include <LinearMath/btVector3.h>
#include <cerrno>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <limits>
#include <string>
#include <vector>
#include <fcntl.h>
#include <sys/stat.h>
#include <unistd.h>

namespace d6 {
#if D6_HOST_BYTES == 8
inline namespace fp64 {
#else
inline namespace fp32 {
#endif
namespace detail {

// V1 uses little-endian scalars and explicitly named fields. A reader must
// check done() before committing any decoded state to the simulation.
class Wire {
    static_assert(sizeof(float)==4 && std::numeric_limits<float>::is_iec559 &&
                  sizeof(double)==8 && std::numeric_limits<double>::is_iec559,
                  "wire format requires IEEE binary32 and binary64");
    static_assert(sizeof(D6_SOURCE_REVISION)==41,"expected a 40-character prep revision");
    static constexpr size_t headerSize=72;
    static constexpr size_t maxFile=64u*1024u*1024u;
    std::vector<unsigned char> bytes_;
    size_t pos_=0;
    bool reading_=false,ok_=true;

    template<class U> static void put(unsigned char* dst,U v) noexcept {
        for (size_t i=0;i<sizeof(U);++i) dst[i]=static_cast<unsigned char>(v>>(8*i));
    }
    template<class U> static U get(const unsigned char* src) noexcept {
        U v=0;
        for (size_t i=0;i<sizeof(U);++i) v|=static_cast<U>(src[i])<<(8*i);
        return v;
    }
    uint32_t crc32() const noexcept {
        struct Table {
            uint32_t entries[256];
            Table() {
                for (uint32_t i=0;i<256;++i) {
                    uint32_t v=i;
                    for (int j=0;j<8;++j) v=(v>>1)^((v&1u)?0xedb88320u:0u);
                    entries[i]=v;
                }
            }
        };
        static const Table table;
        uint32_t crc=0xffffffffu;
        for (unsigned char b:bytes_) crc=(crc>>8)^table.entries[(crc^b)&255u];
        return ~crc;
    }
    static void header(unsigned char* h,uint32_t length,uint32_t crc) noexcept {
        std::memcpy(h,"D6WIRE01",8);
        put<uint32_t>(h+8,1);
        put<uint32_t>(h+12,D6_HOST_BYTES);
        put<uint32_t>(h+16,D6PREP_ABI_V1);
        put<uint32_t>(h+20,sizeof(float));
        std::memcpy(h+24,D6_SOURCE_REVISION,40);
        put(h+64,length);
        put(h+68,crc);
    }
    static bool readAll(int fd,unsigned char* p,size_t n) noexcept {
        while (n) {
            const ssize_t count=::read(fd,p,n);
            if (count<0 && errno==EINTR) continue;
            if (count<=0) return false;
            p+=count;
            n-=static_cast<size_t>(count);
        }
        return true;
    }
    static bool writeAll(int fd,const unsigned char* p,size_t n) noexcept {
        while (n) {
            const ssize_t count=::write(fd,p,n);
            if (count<0 && errno==EINTR) continue;
            if (count<=0) return false;
            p+=count;
            n-=static_cast<size_t>(count);
        }
        return true;
    }
    bool readFile(int fd) noexcept {
        struct stat st;
        if (::fstat(fd,&st)!=0 || !S_ISREG(st.st_mode) ||
            st.st_size<static_cast<off_t>(headerSize) || st.st_size>static_cast<off_t>(maxFile))
            return false;
        const uint32_t n=static_cast<uint32_t>(st.st_size-headerSize);
        unsigned char actual[headerSize],expected[headerSize];
        header(expected,n,0);
        if (!readAll(fd,actual,headerSize) || std::memcmp(actual,expected,68)!=0) return false;
        try { bytes_.resize(n); } catch (...) { return false; }
        if (!readAll(fd,bytes_.data(),n)) return false;
        unsigned char extra;
        ssize_t count;
        do { count=::read(fd,&extra,1); } while (count<0 && errno==EINTR);
        return count==0 && get<uint32_t>(actual+68)==crc32();
    }
    static bool replaceable(const char* path) noexcept {
        struct stat st;
        if (::lstat(path,&st)==0) return S_ISREG(st.st_mode);
        return errno==ENOENT;
    }
    void transfer(unsigned char* p,size_t n) noexcept {
        if (!ok_ || !n) return;
        if (reading_) {
            if (n>bytes_.size()-pos_) return fail();
            std::memcpy(p,bytes_.data()+pos_,n);
            pos_+=n;
        } else {
            if (n>maxFile-headerSize-bytes_.size()) return fail();
            try { bytes_.insert(bytes_.end(),p,p+n); } catch (...) { fail(); }
        }
    }
    template<class U> void integer(U& v) noexcept {
        if (!ok_) return;
        unsigned char b[sizeof(U)];
        if (!reading_) put(b,v);
        transfer(b,sizeof(b));
        if (reading_ && ok_) v=get<U>(b);
    }
    template<class U,class F> void floating(F& v) noexcept {
        if (!ok_) return;
        U bits=0;
        if (!reading_) {
            if (!std::isfinite(v)) return fail();
            std::memcpy(&bits,&v,sizeof(bits));
        }
        integer(bits);
        if (reading_ && ok_) {
            F decoded;
            std::memcpy(&decoded,&bits,sizeof(bits));
            if (!std::isfinite(decoded)) return fail();
            v=decoded;
        }
    }
    void option(uint32_t& value,uint32_t maximum=1) noexcept {
        io(value);
        if (ok_ && value>maximum) fail();
    }
    void limit(D6Limit& l) noexcept {
        io(l.stiffness); io(l.damping); io(l.restitution); io(l.bounce_threshold);
    }
    void drive(D6Drive& d) noexcept {
        io(d.stiffness); io(d.damping); io(d.force_limit);
        option(d.acceleration); option(d.output_force);
    }
    void vector(D6Vec3& v) noexcept { io(v.x); io(v.y); io(v.z); }
    void quaternion(D6Quat& q) noexcept { io(q.x); io(q.y); io(q.z); io(q.w); }

public:
    const std::vector<unsigned char>& encoded() const {return bytes_;}
    Wire()=default;
    bool good() const noexcept { return ok_; }
    bool done() const noexcept { return ok_ && (!reading_ || pos_==bytes_.size()); }
    void fail() noexcept { ok_=false; }

    bool load(const char* path) noexcept {
        reading_=true;
        ok_=false;
        bytes_.clear();
        pos_=0;
        if (!path || !*path) return false;
        const int fd=::open(path,O_RDONLY|O_CLOEXEC|O_NOFOLLOW|O_NONBLOCK);
        if (fd<0) return false;
        const bool valid=readFile(fd);
        ok_=(::close(fd)==0 && valid);
        return ok_;
    }
    bool save(const char* path) const noexcept {
        if (reading_ || !ok_ || !path || !*path || !replaceable(path)) return false;
        std::string tmp;
        try { tmp=path; tmp+=".tmp.XXXXXX"; } catch (...) { return false; }
        unsigned char h[headerSize];
        header(h,static_cast<uint32_t>(bytes_.size()),crc32());
        const int fd=::mkstemp(&tmp[0]);
        if (fd<0) return false;
        const bool written=writeAll(fd,h,headerSize) && writeAll(fd,bytes_.data(),bytes_.size())
                           && ::fsync(fd)==0;
        if (::close(fd)==0 && written && replaceable(path) && ::rename(tmp.c_str(),path)==0)
            return true;
        ::unlink(tmp.c_str());
        return false;
    }

    void io(uint32_t& v) noexcept { integer(v); }
    void io(uint64_t& v) noexcept { integer(v); }
    void io(float& v) noexcept { floating<uint32_t>(v); }
    void io(double& v) noexcept { floating<uint64_t>(v); }
    void io(bool& v) noexcept {
        if (!ok_) return;
        unsigned char b=reading_?0:static_cast<unsigned char>(v);
        transfer(&b,1);
        if (b>1) return fail();
        if (reading_ && ok_) v=(b!=0);
    }
    void io(btVector3& v) noexcept {
        if (!ok_) return;
        btScalar x=0,y=0,z=0;
        if (!reading_) { x=v.x(); y=v.y(); z=v.z(); }
        io(x); io(y); io(z);
        if (reading_ && ok_) v.setValue(x,y,z);
    }
    void io(btQuaternion& q) noexcept {
        if (!ok_) return;
        btScalar x=0,y=0,z=0,w=0;
        if (!reading_) { x=q.x(); y=q.y(); z=q.z(); w=q.w(); }
        io(x); io(y); io(z); io(w);
        if (reading_ && ok_) q=btQuaternion(x,y,z,w);
    }
    void io(D6Pose& pose) noexcept { vector(pose.p); quaternion(pose.q); }

    // Wire-level domains are checked here. The session validates the
    // physical limits and endpoint semantics before creation or update.
    void io(Parameters& value) noexcept {
        if (!ok_) return;
        Parameters decoded;
        Parameters& p=reading_?decoded:value;
        io(p.version);
        if (!ok_ || p.version!=D6PREP_ABI_V1) return fail();
        D6DescV1& d=p.desc;
        for (auto& f:d.frame) io(f);
        for (auto& a:d.axis) {
            option(a.motion,D6_LOCKED);
            io(a.target_position); io(a.target_velocity); io(a.lower); io(a.upper);
            drive(a.drive); limit(a.limit);
        }
        io(d.mass_scale.linear0); io(d.mass_scale.angular0);
        io(d.mass_scale.linear1); io(d.mass_scale.angular1);
        option(d.angular_locked,7); option(d.angular_limited,7);
        if (d.angular_locked&d.angular_limited) return fail();
        option(d.extended_limits); option(d.limits_are_forces);
        io(d.twist_lower); io(d.twist_upper); io(d.swing_y); io(d.swing_z);
        limit(d.twist_limit); limit(d.swing_limit);
        option(d.cone_enabled); option(d.pyramid_enabled);
        io(d.pyramid_y_lower); io(d.pyramid_y_upper);
        io(d.pyramid_z_lower); io(d.pyramid_z_upper);
        limit(d.pyramid_limit);
        option(d.angular_config,D6_SLERP);
        drive(d.twist); drive(d.swing); drive(d.swing1); drive(d.swing2); drive(d.slerp);
        quaternion(d.angular_target); vector(d.angular_velocity);
        option(d.distance_enabled); option(d.linear_intervals_enabled);
        io(d.distance); io(d.tolerance_length); limit(d.distance_limit);
        option(d.preprocessing,D6_PRE_IMPROVED_SLERP);
        option(d.allow_pair_reduction); option(d.omit_zero_equalities);
        option(d.allow_small_spring); option(d.allow_small_scaled_response);
        for (auto& space:p.space) {
            uint32_t raw=static_cast<uint32_t>(space);
            option(raw,static_cast<uint32_t>(FrameSpace::World));
            if (reading_ && ok_) space=static_cast<FrameSpace>(raw);
        }
        if (reading_ && ok_) value=decoded;
    }
    void blob(btAlignedObjectArray<unsigned char>& data) noexcept {
        if (!ok_) return;
        uint32_t n=reading_?0u:static_cast<uint32_t>(data.size());
        option(n,4096);
        if (!ok_) return;
        if (reading_) {
            if (n>bytes_.size()-pos_) return fail();
            try { data.resize(static_cast<int>(n)); } catch (...) { return fail(); }
        }
        if (n) transfer(&data[0],n);
    }
};

} // namespace detail
}
} // namespace d6
