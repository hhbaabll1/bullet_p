// Added to the matching precision namespace. The body poses come from the
// same endpoints as the latched shader input, never from a second world.
D6Status Joint::actorFrame(unsigned k,D6Pose& out) const noexcept {
    if (!alive())return D6_NO_JOINT;
    if(k>1)return D6_INVALID;
    out=state_->ends[k].actorInCom;
    return D6_OK;
}
bool Joint::sourceMode() const noexcept{return alive() && state_->sourceSetter;}
void Joint::enableSourceMode() {
    if(!alive() || state_->sourceSetter || state_->life().busy() || state_->diag.completed)return;
    state_->sourceSetter=true;
    state_->rawValid=false;
    state_->wakeActors();
}
D6Status Joint::sourcePair(D6Quat* out) const noexcept {
    if(!out || !sourceMode() || !state_->config.desc.extended_limits)return D6_INVALID;
    const auto& s=*state_;
    if(!s.pairValid)return D6_NO_SAMPLE;
    D6Quat current[2];
    for(int k=0;k<2;++k){
        current[k]=s.sourceOrientation(k);
        if(!d6b::body(current[k],&s.pair[k]))return D6_SOURCE_REJECTED;
    }
    out[0]=current[0];out[1]=current[1];
    return D6_OK;
}
D6Status Joint::setSourcePair(const D6Quat* in) {
    if(!in || !sourceMode() || !state_->config.desc.extended_limits)return D6_INVALID;
    auto& s=*state_;
    D6Quat candidate[2]={in[0],in[1]};
    for(int k=0;k<2;++k)if(!d6b::seed(candidate[k],s.sourceOrientation(k)))return D6_INVALID;
    if(auto rc=resetContinuity())return rc;
    s.pair[0]=candidate[0];s.pair[1]=candidate[1];s.pairValid=true;
    s.wakeActors();
    return D6_OK;
}
