#include "protocol.hpp"
#include "packet.hpp"
FixtureReply runFixture(FixtureStep);
void certifyBasis(const wire::Command& cmd,wire::Reply& reply){
    reply.put(runFixture(cmd.get<FixtureStep>()));
}
