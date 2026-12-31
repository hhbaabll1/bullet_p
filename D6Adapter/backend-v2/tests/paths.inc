// Exercise the exact four Step 7 route families using the opt-in entry.
// Check active/solver ordinals independently of the measured coefficients.
D6KHostV2 backend{};
D6XPolicyV2 policy{};
unsigned checked=0;
void prepared(const D6KTraceV2& t){
    const auto& plan=t.map.plan;
    for(unsigned i=0;i<plan.active.count;++i){
        const auto& a=plan.active.rows[i];
        const auto& c=t.rows[i];
        CHECK(c.ready && c.slot==unsigned(t.map.result.active_to_backend[i]));
        CHECK(c.dt==step.dt && c.position_count>0 && c.response>0 && near(c.response,plan.response[i]));
        double factor=((a.flags&D6_DRIVE_LIMIT) && plan.limits_are_forces)?c.dt:1;
        CHECK(near(c.lower,factor*a.min_impulse) && near(c.upper,factor*a.max_impulse));
        const double velocity[6]={.25,-.375,.5,.375,-.125,.125};
        double speed=0;
        for(unsigned j=0;j<6;++j)speed+=t.map.prepared[c.slot][6+j]*velocity[j];
        CHECK(near(c.initial_speed,speed) && c.kinematic_speed==0);
        if(!tgs()){
            D6CoefficientsV1 z{};
            OK(policy.coefficients(session,&a,sizeof a,c.dt,c.response,c.initial_speed,0,&z,sizeof z));
            CHECK(c.h==c.dt && c.target_velocity==a.velocity_target);
            CHECK(c.position_rhs==z.constant && c.velocity_rhs==z.unbiased);
            CHECK(c.inverse_diagonal==z.inverse_diagonal && c.cfm==z.cfm);
            CHECK(c.last_position_rhs==c.position_rhs);
            if(route==D6X_ROUTE_3A)CHECK(c.velocity_count && c.last_velocity_rhs==c.velocity_rhs);
        }else{
            CHECK(c.h>0 && near(c.position_count*c.h,c.dt));
            CHECK(c.cfm==0 && near(c.inverse_diagonal*c.response,1));
            double mult=-1,target=a.velocity_target,bias=-1./(std::sqrt(double(c.position_count))*c.h);
            if(a.flags&D6_SPRING){
                const bool acc=a.flags&D6_ACCELERATION;
                double alpha=c.h*(c.h*a.mod0+a.mod1);
                double x=(acc?1./c.response:1.)/(1.+alpha*(acc?1.:c.response));
                mult=-alpha*x;
                bias=-a.mod0*c.h*x;
                target=c.h*a.mod1*a.velocity_target*x;
                CHECK(!c.velocity_count && c.velocity_rhs==0);
            }else CHECK(c.velocity_count);
            CHECK(near(c.velocity_multiplier,mult) && near(c.bias_scale,bias));
            CHECK(near(c.target_velocity,target) && near(c.initial_bias,bias*a.geometric_error));
            CHECK(near(c.last_position_rhs,c.rhs[1]));
            if(c.velocity_count)CHECK(near(c.last_velocity_rhs,c.rhs[2]));
        }
        ++checked;
    }
}
