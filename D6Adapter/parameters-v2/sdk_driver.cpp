// Additional transaction tests, in a separate SDK instance after the original suite.
#include "guarded.cpp"
int main(){
    if(int rc=originalMatrix())return rc;
    PNSDK sdk;
    PNReference ref(sdk,PxTransform(PxIdentity),PxTransform(PxIdentity));
    ref.set(pnBase());
    const auto initial=ref.common(pnBase());
    const PxTransform valid(PxVec3(2.f,3.f,4.f),PxQuat(PxIdentity));
    PxTransform bad(PxIdentity);bad.q.w=.98f;
    sdk.errors.expectingInvalid=true;
    for(int k=0;k<3;++k){
        if(d6u::setPoses(*ref.joint,k==0?bad:valid,k==1?bad:valid,k==2?bad:valid,false))return 30;
        const auto after=ref.common(pnBase());
        if(sdk.errors.invalid!=k+1 || !pnSameQ(initial.angularTarget,after.angularTarget) ||
           !pnSameQ(initial.frame0.q,after.frame0.q) || !pnSameQ(initial.frame1.q,after.frame1.q) ||
           !same(initial.frame0.p,after.frame0.p)||!same(initial.frame1.p,after.frame1.p) ||
           !same(ref.joint->getDrivePosition().p,PxVec3(0)))return 31;
    }
    sdk.errors.expectingInvalid=false;
    if(!d6u::setPoses(*ref.joint,valid,valid,valid,false) || sdk.errors.unexpected ||
       !same(ref.joint->getLocalPose(PxJointActorIndex::eACTOR0).p,valid.p) ||
       !same(ref.joint->getLocalPose(PxJointActorIndex::eACTOR1).p,valid.p) ||
       !same(ref.joint->getDrivePosition().p,valid.p))return 32;
    std::puts("D6U_GUARDED_GROUP_PASS 3 invalid + 1 valid");
}
