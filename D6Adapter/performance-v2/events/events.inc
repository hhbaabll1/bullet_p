        // One batch of eight requests. Validation and traffic logging are outside both clocks.
        const int event=frame%4;
        long long eventNs=0;
        if(frame>=Warm){
            REQUIRE(policy==Single && route==3);
            const bool reject=event==1||event==2;
            const unsigned nextBackend=tgs?D6X_PGS:D6X_TGS;
            D6XJointInfoV2 before[N]{};
            D6XJointV2 invalid[N]{};
            D6Status resultCodes[N]{};
            for(int n=0;n<N;++n){
                auto j=rigs[n].j;
                OK(host.info(world,j,&before[n],sizeof before[n]));
                REQUIRE(before[n].batch_valid && before[n].feedback_valid && before[n].completed==unsigned(frame));
                REQUIRE(before[n].backend==unsigned(tgs?D6X_TGS:D6X_PGS));
                if(event==2){
                    OK(host.get(world,j,&invalid[n],sizeof invalid[n]));
                    invalid[n].id+=1000000;
                }
            }
            const auto t0=Clock::now();
            for(int n=0;n<N;++n){
                auto j=rigs[n].j;
                if(event==0)resultCodes[n]=host.control(world,j,D6X_CLEAR_CONTINUITY);
                else if(event==1)resultCodes[n]=host.reroute(world,j,0xffffffffu);
                else if(event==2)resultCodes[n]=host.update(world,j,&invalid[n],sizeof invalid[n]);
                else resultCodes[n]=host.reroute(world,j,nextBackend);
            }
            eventNs=std::chrono::duration_cast<std::chrono::nanoseconds>(Clock::now()-t0).count();
            if(event==3)tgs=!tgs;
            for(int n=0;n<N;++n){
                REQUIRE(resultCodes[n]==(reject?D6_INVALID:D6_OK));
                D6XJointInfoV2 a{};
                OK(host.info(world,rigs[n].j,&a,sizeof a));
                const auto& b=before[n];
                REQUIRE(a.backend==unsigned(tgs?D6X_TGS:D6X_PGS));
                REQUIRE(a.id==b.id && a.completed==b.completed && a.prepare_calls==b.prepare_calls);
                REQUIRE(a.revision==b.revision+unsigned(!reject) && a.batch_valid==unsigned(reject));
                if(reject){
                    REQUIRE(a.feedback_valid && a.last_status==b.last_status);
                    REQUIRE(!std::memcmp(a.force,b.force,sizeof a.force) && !std::memcmp(a.torque,b.torque,sizeof a.torque));
                }
            }
        }
