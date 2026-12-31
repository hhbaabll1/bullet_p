template<class A,class B> bool copyJoint(const A& a,B& b,bool exact){
    b.version=D6X_ABI_V2;b.size=sizeof(b);
    b.id=a.id;
    for(unsigned i1=0;i1<2;++i1){
        b.bodies[i1]=a.bodies[i1];
    }
    for(unsigned i1=0;i1<2;++i1){
        if(!d6n::input(a.actor_in_com[i1].p.x,b.actor_in_com[i1].p.x,exact))return false;
        if(!d6n::input(a.actor_in_com[i1].p.y,b.actor_in_com[i1].p.y,exact))return false;
        if(!d6n::input(a.actor_in_com[i1].p.z,b.actor_in_com[i1].p.z,exact))return false;
        if(!d6n::input(a.actor_in_com[i1].q.x,b.actor_in_com[i1].q.x,exact))return false;
        if(!d6n::input(a.actor_in_com[i1].q.y,b.actor_in_com[i1].q.y,exact))return false;
        if(!d6n::input(a.actor_in_com[i1].q.z,b.actor_in_com[i1].q.z,exact))return false;
        if(!d6n::input(a.actor_in_com[i1].q.w,b.actor_in_com[i1].q.w,exact))return false;
    }
    for(unsigned i1=0;i1<2;++i1){
        if(!d6n::input(a.desc.frame[i1].p.x,b.desc.frame[i1].p.x,exact))return false;
        if(!d6n::input(a.desc.frame[i1].p.y,b.desc.frame[i1].p.y,exact))return false;
        if(!d6n::input(a.desc.frame[i1].p.z,b.desc.frame[i1].p.z,exact))return false;
        if(!d6n::input(a.desc.frame[i1].q.x,b.desc.frame[i1].q.x,exact))return false;
        if(!d6n::input(a.desc.frame[i1].q.y,b.desc.frame[i1].q.y,exact))return false;
        if(!d6n::input(a.desc.frame[i1].q.z,b.desc.frame[i1].q.z,exact))return false;
        if(!d6n::input(a.desc.frame[i1].q.w,b.desc.frame[i1].q.w,exact))return false;
    }
    for(unsigned i1=0;i1<3;++i1){
        b.desc.axis[i1].motion=a.desc.axis[i1].motion;
        if(!d6n::input(a.desc.axis[i1].target_position,b.desc.axis[i1].target_position,exact))return false;
        if(!d6n::input(a.desc.axis[i1].target_velocity,b.desc.axis[i1].target_velocity,exact))return false;
        if(!d6n::input(a.desc.axis[i1].lower,b.desc.axis[i1].lower,exact))return false;
        if(!d6n::input(a.desc.axis[i1].upper,b.desc.axis[i1].upper,exact))return false;
        if(!d6n::input(a.desc.axis[i1].drive.stiffness,b.desc.axis[i1].drive.stiffness,exact))return false;
        if(!d6n::input(a.desc.axis[i1].drive.damping,b.desc.axis[i1].drive.damping,exact))return false;
        if(!d6n::input(a.desc.axis[i1].drive.force_limit,b.desc.axis[i1].drive.force_limit,exact))return false;
        b.desc.axis[i1].drive.acceleration=a.desc.axis[i1].drive.acceleration;
        b.desc.axis[i1].drive.output_force=a.desc.axis[i1].drive.output_force;
        if(!d6n::input(a.desc.axis[i1].limit.stiffness,b.desc.axis[i1].limit.stiffness,exact))return false;
        if(!d6n::input(a.desc.axis[i1].limit.damping,b.desc.axis[i1].limit.damping,exact))return false;
        if(!d6n::input(a.desc.axis[i1].limit.restitution,b.desc.axis[i1].limit.restitution,exact))return false;
        if(!d6n::input(a.desc.axis[i1].limit.bounce_threshold,b.desc.axis[i1].limit.bounce_threshold,exact))return false;
    }
    if(!d6n::input(a.desc.mass_scale.linear0,b.desc.mass_scale.linear0,exact))return false;
    if(!d6n::input(a.desc.mass_scale.angular0,b.desc.mass_scale.angular0,exact))return false;
    if(!d6n::input(a.desc.mass_scale.linear1,b.desc.mass_scale.linear1,exact))return false;
    if(!d6n::input(a.desc.mass_scale.angular1,b.desc.mass_scale.angular1,exact))return false;
    b.desc.angular_locked=a.desc.angular_locked;
    b.desc.angular_limited=a.desc.angular_limited;
    b.desc.extended_limits=a.desc.extended_limits;
    b.desc.limits_are_forces=a.desc.limits_are_forces;
    if(!d6n::input(a.desc.twist_lower,b.desc.twist_lower,exact))return false;
    if(!d6n::input(a.desc.twist_upper,b.desc.twist_upper,exact))return false;
    if(!d6n::input(a.desc.swing_y,b.desc.swing_y,exact))return false;
    if(!d6n::input(a.desc.swing_z,b.desc.swing_z,exact))return false;
    if(!d6n::input(a.desc.twist_limit.stiffness,b.desc.twist_limit.stiffness,exact))return false;
    if(!d6n::input(a.desc.twist_limit.damping,b.desc.twist_limit.damping,exact))return false;
    if(!d6n::input(a.desc.twist_limit.restitution,b.desc.twist_limit.restitution,exact))return false;
    if(!d6n::input(a.desc.twist_limit.bounce_threshold,b.desc.twist_limit.bounce_threshold,exact))return false;
    if(!d6n::input(a.desc.swing_limit.stiffness,b.desc.swing_limit.stiffness,exact))return false;
    if(!d6n::input(a.desc.swing_limit.damping,b.desc.swing_limit.damping,exact))return false;
    if(!d6n::input(a.desc.swing_limit.restitution,b.desc.swing_limit.restitution,exact))return false;
    if(!d6n::input(a.desc.swing_limit.bounce_threshold,b.desc.swing_limit.bounce_threshold,exact))return false;
    b.desc.cone_enabled=a.desc.cone_enabled;
    b.desc.pyramid_enabled=a.desc.pyramid_enabled;
    if(!d6n::input(a.desc.pyramid_y_lower,b.desc.pyramid_y_lower,exact))return false;
    if(!d6n::input(a.desc.pyramid_y_upper,b.desc.pyramid_y_upper,exact))return false;
    if(!d6n::input(a.desc.pyramid_z_lower,b.desc.pyramid_z_lower,exact))return false;
    if(!d6n::input(a.desc.pyramid_z_upper,b.desc.pyramid_z_upper,exact))return false;
    if(!d6n::input(a.desc.pyramid_limit.stiffness,b.desc.pyramid_limit.stiffness,exact))return false;
    if(!d6n::input(a.desc.pyramid_limit.damping,b.desc.pyramid_limit.damping,exact))return false;
    if(!d6n::input(a.desc.pyramid_limit.restitution,b.desc.pyramid_limit.restitution,exact))return false;
    if(!d6n::input(a.desc.pyramid_limit.bounce_threshold,b.desc.pyramid_limit.bounce_threshold,exact))return false;
    b.desc.angular_config=a.desc.angular_config;
    if(!d6n::input(a.desc.twist.stiffness,b.desc.twist.stiffness,exact))return false;
    if(!d6n::input(a.desc.twist.damping,b.desc.twist.damping,exact))return false;
    if(!d6n::input(a.desc.twist.force_limit,b.desc.twist.force_limit,exact))return false;
    b.desc.twist.acceleration=a.desc.twist.acceleration;
    b.desc.twist.output_force=a.desc.twist.output_force;
    if(!d6n::input(a.desc.swing.stiffness,b.desc.swing.stiffness,exact))return false;
    if(!d6n::input(a.desc.swing.damping,b.desc.swing.damping,exact))return false;
    if(!d6n::input(a.desc.swing.force_limit,b.desc.swing.force_limit,exact))return false;
    b.desc.swing.acceleration=a.desc.swing.acceleration;
    b.desc.swing.output_force=a.desc.swing.output_force;
    if(!d6n::input(a.desc.swing1.stiffness,b.desc.swing1.stiffness,exact))return false;
    if(!d6n::input(a.desc.swing1.damping,b.desc.swing1.damping,exact))return false;
    if(!d6n::input(a.desc.swing1.force_limit,b.desc.swing1.force_limit,exact))return false;
    b.desc.swing1.acceleration=a.desc.swing1.acceleration;
    b.desc.swing1.output_force=a.desc.swing1.output_force;
    if(!d6n::input(a.desc.swing2.stiffness,b.desc.swing2.stiffness,exact))return false;
    if(!d6n::input(a.desc.swing2.damping,b.desc.swing2.damping,exact))return false;
    if(!d6n::input(a.desc.swing2.force_limit,b.desc.swing2.force_limit,exact))return false;
    b.desc.swing2.acceleration=a.desc.swing2.acceleration;
    b.desc.swing2.output_force=a.desc.swing2.output_force;
    if(!d6n::input(a.desc.slerp.stiffness,b.desc.slerp.stiffness,exact))return false;
    if(!d6n::input(a.desc.slerp.damping,b.desc.slerp.damping,exact))return false;
    if(!d6n::input(a.desc.slerp.force_limit,b.desc.slerp.force_limit,exact))return false;
    b.desc.slerp.acceleration=a.desc.slerp.acceleration;
    b.desc.slerp.output_force=a.desc.slerp.output_force;
    if(!d6n::input(a.desc.angular_target.x,b.desc.angular_target.x,exact))return false;
    if(!d6n::input(a.desc.angular_target.y,b.desc.angular_target.y,exact))return false;
    if(!d6n::input(a.desc.angular_target.z,b.desc.angular_target.z,exact))return false;
    if(!d6n::input(a.desc.angular_target.w,b.desc.angular_target.w,exact))return false;
    if(!d6n::input(a.desc.angular_velocity.x,b.desc.angular_velocity.x,exact))return false;
    if(!d6n::input(a.desc.angular_velocity.y,b.desc.angular_velocity.y,exact))return false;
    if(!d6n::input(a.desc.angular_velocity.z,b.desc.angular_velocity.z,exact))return false;
    b.desc.distance_enabled=a.desc.distance_enabled;
    b.desc.linear_intervals_enabled=a.desc.linear_intervals_enabled;
    if(!d6n::input(a.desc.distance,b.desc.distance,exact))return false;
    if(!d6n::input(a.desc.tolerance_length,b.desc.tolerance_length,exact))return false;
    if(!d6n::input(a.desc.distance_limit.stiffness,b.desc.distance_limit.stiffness,exact))return false;
    if(!d6n::input(a.desc.distance_limit.damping,b.desc.distance_limit.damping,exact))return false;
    if(!d6n::input(a.desc.distance_limit.restitution,b.desc.distance_limit.restitution,exact))return false;
    if(!d6n::input(a.desc.distance_limit.bounce_threshold,b.desc.distance_limit.bounce_threshold,exact))return false;
    b.desc.preprocessing=a.desc.preprocessing;
    b.desc.allow_pair_reduction=a.desc.allow_pair_reduction;
    b.desc.omit_zero_equalities=a.desc.omit_zero_equalities;
    b.desc.allow_small_spring=a.desc.allow_small_spring;
    b.desc.allow_small_scaled_response=a.desc.allow_small_scaled_response;
    for(unsigned i1=0;i1<2;++i1){
        b.frame_space[i1]=a.frame_space[i1];
    }
    b.backend=a.backend;
    b.reserved=a.reserved;
    return true;
}
template<class A,class B> bool copyBatch(const A& a,B& b,bool exact){
    b.version=D6X_ABI_V2;b.size=sizeof(b);
    b.count=a.count;
    b.locked=a.locked;
    b.limited=a.limited;
    b.driving=a.driving;
    if(!d6n::input(a.mass_scale.linear0,b.mass_scale.linear0,exact))return false;
    if(!d6n::input(a.mass_scale.angular0,b.mass_scale.angular0,exact))return false;
    if(!d6n::input(a.mass_scale.linear1,b.mass_scale.linear1,exact))return false;
    if(!d6n::input(a.mass_scale.angular1,b.mass_scale.angular1,exact))return false;
    for(unsigned i1=0;i1<2;++i1){
        if(!d6n::input(a.anchor[i1].x,b.anchor[i1].x,exact))return false;
        if(!d6n::input(a.anchor[i1].y,b.anchor[i1].y,exact))return false;
        if(!d6n::input(a.anchor[i1].z,b.anchor[i1].z,exact))return false;
    }
    if(!d6n::input(a.body0_world_offset.x,b.body0_world_offset.x,exact))return false;
    if(!d6n::input(a.body0_world_offset.y,b.body0_world_offset.y,exact))return false;
    if(!d6n::input(a.body0_world_offset.z,b.body0_world_offset.z,exact))return false;
    for(unsigned i1=0;i1<a.count;++i1){
        if(!d6n::input(a.rows[i1].linear0.x,b.rows[i1].linear0.x,exact))return false;
        if(!d6n::input(a.rows[i1].linear0.y,b.rows[i1].linear0.y,exact))return false;
        if(!d6n::input(a.rows[i1].linear0.z,b.rows[i1].linear0.z,exact))return false;
        if(!d6n::input(a.rows[i1].angular0.x,b.rows[i1].angular0.x,exact))return false;
        if(!d6n::input(a.rows[i1].angular0.y,b.rows[i1].angular0.y,exact))return false;
        if(!d6n::input(a.rows[i1].angular0.z,b.rows[i1].angular0.z,exact))return false;
        if(!d6n::input(a.rows[i1].linear1.x,b.rows[i1].linear1.x,exact))return false;
        if(!d6n::input(a.rows[i1].linear1.y,b.rows[i1].linear1.y,exact))return false;
        if(!d6n::input(a.rows[i1].linear1.z,b.rows[i1].linear1.z,exact))return false;
        if(!d6n::input(a.rows[i1].angular1.x,b.rows[i1].angular1.x,exact))return false;
        if(!d6n::input(a.rows[i1].angular1.y,b.rows[i1].angular1.y,exact))return false;
        if(!d6n::input(a.rows[i1].angular1.z,b.rows[i1].angular1.z,exact))return false;
        if(!d6n::input(a.rows[i1].geometric_error,b.rows[i1].geometric_error,exact))return false;
        if(!d6n::input(a.rows[i1].velocity_target,b.rows[i1].velocity_target,exact))return false;
        if(!d6n::input(a.rows[i1].min_impulse,b.rows[i1].min_impulse,exact))return false;
        if(!d6n::input(a.rows[i1].max_impulse,b.rows[i1].max_impulse,exact))return false;
        if((a.rows[i1].flags & (D6_SPRING|D6_RESTITUTION)) && !d6n::input(a.rows[i1].mod0,b.rows[i1].mod0,exact))return false;
        if((a.rows[i1].flags & (D6_SPRING|D6_RESTITUTION)) && !d6n::input(a.rows[i1].mod1,b.rows[i1].mod1,exact))return false;
        b.rows[i1].flags=a.rows[i1].flags;
        b.rows[i1].solve_hint=a.rows[i1].solve_hint;
        b.rows[i1].axis=a.rows[i1].axis;
        b.rows[i1].kind=a.rows[i1].kind;
    }
    return true;
}
