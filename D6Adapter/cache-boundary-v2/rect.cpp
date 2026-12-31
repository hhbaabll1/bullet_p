#include "protocol.hpp"
#include "packet.hpp"
#include <sys/wait.h>
#include <unistd.h>
#include <cstdlib>
#include <cstdio>
#include <cmath>
#define REQUIRE(x) do{ if(!(x)){std::fprintf(stderr,"rect %d %s variant=%u frame=%u\n",__LINE__,#x,variant,frame);std::exit(1);} }while(0)
int main(int argc,char** argv){
    unsigned variant=0,frame=0;
    REQUIRE(argc==3);
    FILE* file=std::fopen(argv[2],"w");REQUIRE(file);
    std::fprintf(file,"strict,variant,frame,joint,admission,capture,omitted,converted,direct,condition,pos_mask,vel_mask,physical_checks,nonzero,angular\n");
    int fd[2];REQUIRE(!socketpair(AF_UNIX,SOCK_SEQPACKET,0,fd));
    auto child=fork();REQUIRE(child>=0);
    if(!child){
        close(fd[0]);if(dup2(fd[1],3)<0)_exit(2);if(fd[1]!=3)close(fd[1]);
        execl(argv[1],argv[1],nullptr);_exit(3);
    }
    close(fd[1]);
    unsigned hits=0,direct=0,nz=0,ang=0,checks=0;
    {
        wire::Command req{};req.op=wire::CacheRead;FixtureStep pre{0,0,2};
        std::memcpy(req.bytes,&pre,sizeof pre);
        REQUIRE(wire::sendPacket(fd[0],&req,sizeof req));wire::Reply b{};
        REQUIRE(wire::readPacket(fd[0],&b,sizeof b)==ssize_t(wire::offset+sizeof(FixtureReply)));
        REQUIRE(!b.rc && b.tag==wire::magic && b.count==sizeof(FixtureReply));
        FixtureReply r{};std::memcpy(&r,b.bytes,sizeof r);
        REQUIRE(!r.failed && r.count==462 && r.checks>0 && r.nonzero>0);
        std::printf("PREFLIGHT PASS shapes=%u rejected=%u checks=%u\n",r.count,r.nonzero,r.checks);
    }
    unsigned mismatch=0,policy=0;
    for(unsigned strict=0;strict<2;++strict)for(variant=0;variant<64;++variant)for(frame=0;frame<9;++frame){
        wire::Command c{};c.op=wire::CacheRead;
        FixtureStep s{variant,frame,strict};std::memcpy(c.bytes,&s,sizeof s);
        REQUIRE(wire::sendPacket(fd[0],&c,sizeof c));
        wire::Reply b{};
        REQUIRE(wire::readPacket(fd[0],&b,sizeof b)==ssize_t(wire::offset+sizeof(FixtureReply)));
        REQUIRE(b.rc==D6_OK && b.tag==wire::magic && b.count==sizeof(FixtureReply));
        FixtureReply r{};std::memcpy(&r,b.bytes,sizeof r);
        REQUIRE(r.count==1+(variant&1) && r.checks>0 && r.failed==0);
        nz+=r.nonzero;ang+=r.angular;checks+=r.checks;
        for(unsigned i=0;i<r.count;++i){
            const auto& e=r.data[i];
            int expected=frame?D6_REUSE_READY:D6_REUSE_NO_HISTORY;
            if(strict && frame && frame<3){expected=D6_REUSE_PREPARED_LAYOUT_CHANGED;++mismatch;}
            if(strict && frame==3){expected=D6_REUSE_SOLVER_POLICY_CHANGED;++policy;}
            const bool approved=expected==D6_REUSE_READY;
            REQUIRE(e.admit==expected && e.capture==D6_REUSE_READY);
            REQUIRE(e.changed==unsigned(approved && frame<8) && e.direct==unsigned(frame==8));
            REQUIRE(e.omitted==2 && e.condition>=1 && e.condition<=256);
            REQUIRE(e.positionMask==(approved?3u:0u) && e.velocityMask==((approved && (variant&8))?3u:0u));
            for(int stage=0;stage<2;++stage)for(int j=0;j<3;++j){
                auto* lambda=stage?e.velocity:e.position;
                const double a=double(e.t[0][j])*lambda[0],d=double(e.t[1][j])*lambda[1];
                REQUIRE(std::abs(a+d-e.source[stage][j])<=2e-6*(std::abs(a)+std::abs(d)));
            }
            hits+=e.changed;direct+=e.direct;
            std::fprintf(file,"%u,%u,%u,%u,%d,%d,%u,%u,%u,%.9g,%u,%u,%u,%u,%u\n",strict,variant,frame,i,e.admit,e.capture,e.omitted,
                e.changed,e.direct,double(e.condition),e.positionMask,e.velocityMask,i?0:r.checks,i?0:r.nonzero,i?0:r.angular);
        }
    }
    wire::Command stop{};stop.op=wire::Stop;REQUIRE(wire::sendPacket(fd[0],&stop,sizeof stop));close(fd[0]);
    int status;REQUIRE(waitpid(child,&status,0)==child && WIFEXITED(status)&&!WEXITSTATUS(status));
    REQUIRE(!std::ferror(file)&&!std::fclose(file));
    REQUIRE(hits==1056 && direct==192 && mismatch==192 && policy==96 && nz>0 && ang>0);
    std::printf("RECT PASS frames=1152 mismatches=192 policy=96 converted=%u direct=%u nonzero=%u angular=%u checks=%u\n",hits,direct,nz,ang,checks);
}
