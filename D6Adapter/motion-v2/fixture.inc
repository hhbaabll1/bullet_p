D6YJoint make55(int index,const physxbridge::D6Drive& p){
    D6YJoint j{};j.a=index;j.b=index+1;auto& d=j.raw;
    check55(!api.defaults(&d,sizeof d),"defaults");
    d.preprocessing=unsigned(p.preprocessing);d.limits_are_forces=p.limitsAreForces;
    d.allow_small_spring=p.allowSmallSpringCoefficients;
    d.frame[0].p=d6(p.frame0.p);d.frame[1].p=d6(p.frame1.p);
    for(int k=0;k<3;++k){
        auto& a=d.axis[k];auto& x=p.axes[k];a.motion=unsigned(x.motion);a.lower=x.lower;a.upper=x.upper;
        a.target_position=x.targetPosition;a.target_velocity=x.targetVelocity;
        a.drive={x.driveStiffness,x.driveDamping,x.forceLimit,x.acceleration,x.driveOutputForce};
    }
    return j;
}
