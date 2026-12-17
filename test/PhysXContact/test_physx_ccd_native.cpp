#include "geometry_native_fixture.h"
#include "ccd_fixture.h"

namespace
{
using namespace physx;
const Trial* current=nullptr;
struct Record : PxSimulationEventCallback, PxCCDContactModifyCallback
{
	int events=0,points=0,changes=0;
	void onCCDContactModify(PxContactModifyPair* pairs,PxU32 count) override
	{
		for (PxU32 i=0;i<count;++i)
			for (PxU32 k=0;k<pairs[i].contacts.size();++k)
			{
				pairs[i].contacts.setMaxImpulse(k,current->mode=="edit_sdk"?11.f:0.f);
				++changes;
			}
	}
	void onContact(const PxContactPairHeader&,const PxContactPair* pairs,PxU32 count) override
	{
		for (PxU32 i=0;i<count;++i)
		{
			if (pairs[i].events & PxPairFlag::eNOTIFY_TOUCH_CCD) ++events;
			points+=pairs[i].contactCount;
		}
	}
	void onTrigger(PxTriggerPair*,PxU32) override {}
	void onConstraintBreak(PxConstraintInfo*,PxU32) override {}
	void onWake(PxActor**,PxU32) override {}
	void onSleep(PxActor**,PxU32) override {}
	void onAdvance(const PxRigidBody* const*,const PxTransform*,const PxU32) override {}
};

PxFilterFlags ccdFilter(PxFilterObjectAttributes, PxFilterData, PxFilterObjectAttributes, PxFilterData,
	PxPairFlags& flags,const void*,PxU32)
{
	flags=PxPairFlag::eCONTACT_DEFAULT;
	if (current->p.m_ccdPairFlags) flags|=PxPairFlag::eDETECT_CCD_CONTACT;
	if (current->mode=="report") flags=PxPairFlag::eDETECT_CCD_CONTACT;
	if (current->mode=="event_stream") flags|=PxPairFlag::eNOTIFY_TOUCH_FOUND|PxPairFlag::eNOTIFY_TOUCH_CCD|PxPairFlag::eNOTIFY_CONTACT_POINTS;
	if (current->mode=="edit_sdk" || current->mode=="ignore_sdk") flags|=PxPairFlag::eMODIFY_CONTACTS;
	return PxFilterFlag::eDEFAULT;
}

bool compare(PxFoundation& base,const Trial& trial)
{
	current=&trial;
	Record record;
	CpuScene sdk;
	CHECK(sdk.open(base,PxVec3(trial.x,0,0),PxVec3(trial.speed,trial.tangent,0),trial.p.m_narrowPhase,
		&record,ccdFilter,&trial.p,&record));
	auto* a=sdk.moving;
	a->setRigidBodyFlag(PxRigidBodyFlag::eENABLE_CCD,trial.body.m_enableCcd);
	a->setRigidBodyFlag(PxRigidBodyFlag::eENABLE_SPECULATIVE_CCD,trial.mode=="speculative" || trial.mode=="angular");
	if (trial.mode=="angular") a->setAngularVelocity(PxVec3(0,0,6));
	a->setRigidBodyFlag(PxRigidBodyFlag::eENABLE_CCD_FRICTION,trial.body.m_enableCcdFriction);
	a->setRigidBodyFlag(PxRigidBodyFlag::eENABLE_CCD_MAX_CONTACT_IMPULSE,trial.body.m_enableCcdMaxContactImpulse);
	a->setMaxContactImpulse(16);
	a->setMinCCDAdvanceCoefficient(trial.body.m_minAdvanceCoefficient);
	sdk.material->setRestitution(trial.bounce);
	sdk.material->setStaticFriction(trial.friction);
	sdk.material->setDynamicFriction(trial.friction);
	const PxBoxGeometry wall(.05f,4,4);
	auto attach=[&](PxRigidActor& actor,const PxGeometry& g)
	{
		auto* shape=sdk.physics->createShape(g,*sdk.material,true);
		CHECK(shape);
		shape->setRestOffset(trial.rest);
		CHECK(actor.attachShape(*shape));
		shape->release();
		sdk.scene->addActor(actor);
		return true;
	};
	if (trial.mode=="box") { CHECK(attach(*a,PxBoxGeometry(.2f,.2f,.2f))); }
	else if (trial.mode=="capsule")
	{
		a->setGlobalPose(PxTransform(a->getGlobalPose().p,PxQuat(PxHalfPi,PxVec3(0,0,1))));
		CHECK(attach(*a,PxCapsuleGeometry(.2f,.175f)));
	}
	else CHECK(attach(*a,PxSphereGeometry(.2f)));
	PxRigidStatic* left=nullptr;
	PxRigidDynamic* peer=nullptr;
	if (trial.second)
	{
		left=sdk.physics->createRigidStatic(PxTransform(PxVec3(-2,0,0)));
		CHECK(attach(*left,wall));
	}
	if (trial.peer)
	{
		peer=sdk.physics->createRigidDynamic(PxTransform(PxIdentity));
		peer->setMass(1);
		peer->setMassSpaceInertiaTensor(PxVec3(1));
		if (trial.mode=="kinematic") peer->setRigidBodyFlag(PxRigidBodyFlag::eKINEMATIC,true);
		else peer->setLinearVelocity(PxVec3(trial.peerSpeed,0,0));
		if (trial.mode=="dom_direct") peer->setDominanceGroup(1);
		if (trial.mode=="dom_reverse") a->setDominanceGroup(1);
		CHECK(attach(*peer,wall));
		if (trial.mode=="kinematic") peer->setKinematicTarget(PxTransform(PxVec3(dt*trial.peerSpeed,0,0)));
	}
	else CHECK(attach(*sdk.fixed,wall));
	sdk.scene->simulate(float(dt));
	CHECK(sdk.scene->fetchResults(true));
	const PxVec3 p=a->getGlobalPose().p, v=a->getLinearVelocity();
	const PxVec3 peerP=peer?peer->getGlobalPose().p:PxVec3(0);
	const PxVec3 peerV=peer?peer->getLinearVelocity():PxVec3(0);
	if (left) left->release();
	if (peer) peer->release();
	Result actual;
	CHECK(project(trial,actual));
	const auto diff=[](const btVector3& a,const PxVec3& b){ return (a-btVector3(b.x,b.y,b.z)).length(); };
	const auto dp=btMax(diff(actual.p,p),diff(actual.peerP,peerP));
	const auto dv=btMax(diff(actual.v,v),diff(actual.peerV,peerV));
	std::cout<<"sdk p="<<p.x<<","<<p.y<<" v="<<v.x<<","<<v.y<<" peer="<<peerP.x<<","<<peerV.x
		<<" dp="<<dp<<" dv="<<dv<<std::endl;
	std::cout<<"events="<<record.events<<" points="<<record.points<<" edits="<<record.changes<<std::endl;
	if (trial.mode=="event_stream") CHECK(record.events>0 && record.points==actual.hits);
	if (trial.mode=="edit_sdk" || trial.mode=="ignore_sdk") CHECK(record.changes==1);
	CHECK(dp<btScalar(2e-4) && dv<btScalar(2e-3));
	CHECK((actual.hits>0)==trial.expectHit());
	return true;
}
}

int main(int argc,char** argv)
{
	if (argc!=2) return 2;
	PxDefaultAllocator allocator;
	NativeErrors errors;
	auto* foundation=PxCreateFoundation(PX_PHYSICS_VERSION,allocator,errors);
	if (!foundation) return 3;
	const bool ok=compare(*foundation,Trial(argv[1]));
	foundation->release();
	return ok && !errors.failed?0:1;
}
