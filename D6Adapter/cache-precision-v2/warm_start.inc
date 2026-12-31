    // Validate and stage both phases before publishing anything.
    btScalar checked[2][D6PREP_MAX_ROWS]{};
    const bool restart=pair && pair->restart && request;
    for(unsigned i=0;i<d.active_count;++i){
        const auto* q=ext->prepared1D(int(i));
        if(!q || !q->ready || !(q->response>0) || !(q->lower<=q->upper)){
            d.admission=D6_REUSE_INVALID_INPUT;return;
        }
        double lo=q->lower,hi=q->upper;
        // A real float backend must never round a seed past a physical bound.
        const bool fp32=c.ordered && ((!tgs && jPolicy==D6J_SOURCE32) || (tgs && e.native));
        if(fp32){
            lo=d6j::bound<float>(lo,true);hi=d6j::bound<float>(hi,false);
            if(!(lo<=hi)){d.admission=D6_REUSE_INVALID_INPUT;return;}
        }
        for(int f=0;f<2;++f){
            if(f!=int(e.single) && !(f==1 && restart))continue;
            const double v=c.ordered?c.ordered[1].candidate[f][i]:
                double(f?d.candidate.velocity[i]:d.candidate.position[i]);
            const double z=std::max(lo,std::min(hi,v));
            const double applied=fp32?double(d6j::value<float>(z)):z;
            if(!std::isfinite(v)||!std::isfinite(applied)){d.admission=D6_REUSE_INVALID_INPUT;return;}
            if(v!=z)d.clamped_rows|=1u<<i;
            checked[f][i]=btScalar(applied);
        }
    }
    if(request)for(unsigned i=0;i<d.active_count;++i){
        d.seed[i]=checked[int(e.single)][i];
        if(restart)pair->history[ext->prepared1D(int(i))].velocitySeed=checked[1][i];
        if(c.ordered)for(int f=0;f<2;++f)c.ordered[1].seed[f][i]=checked[f][i];
    }
