#ifndef BT_TEST_REPORT_FIXTURE_H
#define BT_TEST_REPORT_FIXTURE_H
#include "ccd_fixture.h"
#include "BulletDynamics/ConstraintSolver/btPhysXFixedConstraint.h"
#include <algorithm>
#include <sstream>
#include <vector>

namespace
{
const unsigned reportExtras=BT_PHYSX_SCENE_CONTACT_EVENT_POSE | BT_PHYSX_SCENE_PRE_SOLVER_VELOCITY |
	BT_PHYSX_SCENE_POST_SOLVER_VELOCITY;

struct ReportCase
{
	std::string mode;
	bool sweep,trigger,compound,second;
	int breaks,steps;
	btScalar x,speed;
	unsigned bytes=8192, extras=reportExtras;
	bool locked=false, third=false, previews=false;
	explicit ReportCase(const std::string& name) : mode(name)
	{
		const unsigned pre=BT_PHYSX_SCENE_PRE_SOLVER_VELOCITY,post=BT_PHYSX_SCENE_POST_SOLVER_VELOCITY;
		const unsigned poses=BT_PHYSX_SCENE_CONTACT_EVENT_POSE;
		struct Limits { const char *key,*base; unsigned size,bits; };
		const Limits cases[]={
			{"capacity_base_fit","points",144u,0},
			{"capacity_base_short","points",143u,0},
			{"capacity_pre_fit","points",208u,pre},
			{"capacity_pre_short","points",207u,pre},
			{"capacity_post_fit","points",208u,post},
			{"capacity_pose_fit","actor_frame",224u,poses},
			{"capacity_pose_short","actor_frame",223u,poses},
			{"capacity_velocities","points",256u,pre|post},
			{"capacity_fit","points",320u,reportExtras},
			{"capacity_short","points",319u,reportExtras},
			{"capacity_grow","points",1u,reportExtras},
			{"capacity_max","points",4294967295u,reportExtras},
			{"capacity_compound","compound",320u,reportExtras},
			{"capacity_partial","compound",463u,reportExtras},
			{"capacity_extend","compound",464u,reportExtras},
			{"capacity_independent","independent",639u,reportExtras},
			{"capacity_both","independent",640u,reportExtras},
			{"capacity_persist","persist",320u,reportExtras},
			{"capacity_removed","removed",320u,reportExtras},
			{"capacity_lost","lost",320u,reportExtras},
			{"capacity_handover","handover",320u,reportExtras},
			{"capacity_ccd","ccd",320u,reportExtras},
			{"capacity_ccd_drop","ccd",319u,reportExtras},
			{"capacity_triple","triple",640u,reportExtras},
			{"capacity_triple_tight","triple",1135u,reportExtras},
			{"capacity_triple_fit","triple",1136u,reportExtras},
			{"capacity_recovery","lost",144u,reportExtras},
			{"capacity_repeat","persist",319u,reportExtras},
			{"capacity_triple_grow","triple",80u,reportExtras},
			{"capacity_order","order",1u,reportExtras},
			{"capacity_timing","order",320u,reportExtras},
			{"capacity_preview_ccd","ccd",320u,reportExtras},
			{"capacity_preview_frame","actor_frame",320u,reportExtras},
			{"capacity_preview_drop","ccd",1u,reportExtras},
		};
		for (const auto& cfg:cases)
			if (name==cfg.key)
			{
				mode=cfg.base;
				bytes=cfg.size;
				extras=cfg.bits;
				locked=name.find("grow")==std::string::npos;
				third=name=="capacity_partial" || name=="capacity_extend";
				previews=name.find("capacity_preview_")==0 || mode=="order";
			}
		sweep=mode.find("ccd")==0 || mode=="triple" || mode.find("before_")==0;
		trigger=mode=="order" || mode=="trigger" || mode=="double_break";
		compound=mode=="compound" || mode=="handover";
		second=mode=="independent" || mode.find("before_")==0 || mode=="triple" || mode=="ccd_retouch";
		breaks=mode=="double_break"?2:(mode=="order"?1:0);
		steps=mode=="handover" || mode=="persist" || mode=="lost" || mode=="removed" || mode=="trigger" || mode=="ccd_lost"?2:1;
		x=sweep?-1:btScalar(-.4);
		speed=mode=="handover"?0:(sweep?256:4);
	}
	btPhysXContactSceneParameters settings() const
	{
		btPhysXContactSceneParameters p;
		p.m_contactReportStreamBufferSize=bytes;
		p.m_disableContactReportBufferResize=locked;
		p.m_enableCcd=sweep;
		p.m_ccdMaxPasses=(mode=="triple" || mode=="ccd_retouch")?3:(mode=="ccd_free"?2:1);
		p.m_narrowPhase.m_enablePcm=mode!="legacy";
		return p;
	}
};

struct Sample
{
	int index;
	btScalar before,after,x;
};
struct Batch
{
	std::string flags;
	int points=0;
	btScalar impulse=0;
	std::vector<Sample> samples;
};
struct Trace
{
	std::string order;
	std::vector<Batch> batches;
	btScalar advanceX=0;
	int breaks=0,triggerCount=0,removed=0,first=0,last=0;
	bool ok=true;
	std::string dump() const
	{
		std::ostringstream s;
		s<<order<<" breaks="<<breaks<<" triggers="<<triggerCount<<" removed="<<removed<<" first="<<first<<" last="<<last;
		for (const auto& b:batches)
		{
			s<<" ["<<b.flags<<" n="<<b.points<<" J="<<b.impulse;
			for (const auto& v:b.samples) s<<" #"<<v.index<<" "<<v.before<<">"<<v.after<<" x="<<v.x;
			s<<"]";
		}
		return s.str();
	}
	void canonical()
	{
		std::sort(batches.begin(),batches.end(),[](const Batch& a,const Batch& b){
			if (a.flags!=b.flags) return a.flags<b.flags;
			return a.impulse<b.impulse;
		});
	}
};

struct Reporter : Trace, btPhysXContactSceneCallbacks, btPhysXConstraintBreakListener, btPhysXActorEventListener
{
	ReportCase trial;
	const btCollisionObject* moving=nullptr;
	btPhysXContactRouting* route=nullptr;
	std::string legacy;
	int flat=0;
	btScalar finalV=0, finalX=0;
	std::vector<btPhysXContactReportBufferStats> stats;
	int partial=0;
	void onAdvance(const btPhysXActorEvent* e,int n) override
	{
		order+='A';
		ok &= n==1 && e->m_body==moving && !route->flushContactReportStream().isOk();
		ok &= !route->setSceneFilter(nullptr).isOk();
		route->setSceneCallbacks(nullptr);  // Must not drop the pending trigger/contact callbacks.
		advanceX=e->m_actorPose.getOrigin().x();
	}
	void onWake(const btPhysXActorEvent* e,int n) override { order+='W'; ok &= n==1 && e->m_body==moving; }
	void onSleep(const btPhysXActorEvent*,int) override { order+='S'; }
	explicit Reporter(const std::string& name) : trial(name) {}
	unsigned int filterPair(const btPhysXContactSceneShape& a,const btPhysXContactSceneShape& b,bool isTrigger) override
	{
		if (isTrigger) return BT_PHYSX_SCENE_TRIGGER_DEFAULT;
		unsigned int f=BT_PHYSX_SCENE_CONTACT_DEFAULT | trial.extras;
		if (trial.mode!="ccd_only" && trial.mode!="ccd_retouch")
			f|=BT_PHYSX_SCENE_NOTIFY_FOUND|BT_PHYSX_SCENE_NOTIFY_PERSISTS|BT_PHYSX_SCENE_NOTIFY_LOST;
		if (trial.sweep && !(trial.mode=="before_unflagged" && a.m_geometryType==Geometry::Sphere && b.m_geometryType==Geometry::Sphere))
		{
			f|=BT_PHYSX_SCENE_DETECT_CCD;
			if (trial.mode!="ccd_found") f|=BT_PHYSX_SCENE_NOTIFY_CCD;
		}
		if (trial.mode!="off_points") f|=BT_PHYSX_SCENE_NOTIFY_CONTACT_POINTS;
		if (trial.mode=="nonsolving" || trial.mode=="ccd_report" || trial.compound || trial.mode=="independent") f&=~BT_PHYSX_SCENE_SOLVE;
		if (trial.mode=="ccd_ignore") f|=BT_PHYSX_SCENE_MODIFY;
		return f;
	}
	void modifyCcdContact(const btPhysXContactSceneShape&,const btPhysXContactSceneShape&,btPhysXContactPoint& p) override
	{
		p.m_hasMaxImpulse=true;
		p.m_maxImpulse=0;
	}
	void onConstraintBreak(const btPhysXConstraintBreak* e,int n) override
	{
		order+='B';
		breaks+=n;
		ok &= n==1 && e->constraint->isPhysXBroken() && e->feedback.m_linearImpulse.length2()>0;
		if (route) ok &= !route->setDefaultBackend(BT_CONSTRAINT_BACKEND_BULLET).isOk();
	}
	void onTrigger(const btPhysXContactSceneEvent* events,int n) override
	{
		order+='T';
		triggerCount+=n;
		for (int i=0;i<n;++i) ok &= events[i].m_trigger && (events[i].m_shapes[0].m_attributes & BT_PHYSX_SCENE_TRIGGER)
			&& !events[i].m_extraData && !events[i].m_reportPointCount;
	}
	void onContact(const btPhysXContactReport& h) override
	{
		order+='C';
		if (h.m_incomplete) ++partial;
		if (route) ok &= !route->flushContactReportStream().isOk();
		batches.emplace_back();
		auto& b=batches.back();
		if (h.m_removedActorMask) ++removed;
		const int side=h.m_actors[0]==moving?0:1;
		for (int i=0;i<h.m_pairCount;++i)
		{
			const auto& e=h.m_pairs[i];
			ok &= !e.m_trigger && e.m_substep==h.m_substep && e.m_actorIds[0] && e.m_actorIds[1];
			if (e.m_eventFlags&BT_PHYSX_SCENE_NOTIFY_FOUND) b.flags+='F';
			if (e.m_eventFlags&BT_PHYSX_SCENE_NOTIFY_PERSISTS) b.flags+='P';
			if (e.m_eventFlags&BT_PHYSX_SCENE_NOTIFY_LOST) b.flags+='L';
			if (e.m_eventFlags&BT_PHYSX_SCENE_NOTIFY_CCD) b.flags+='X';
			b.flags+='.';
			first+=e.m_actorPairFirstTouch;
			last+=e.m_actorPairLostTouch;
			b.points+=e.m_reportPointCount;
			for (int k=0;k<e.m_reportPointCount;++k)
			{
				const auto& pt=e.m_reportPoints[k];
				ok &= btFabs(pt.m_normal.length2()-1)<btScalar(.001) && pt.m_impulse.dot(pt.m_normal)>=0;
				b.impulse+=pt.m_impulse.length();
			}
		}
		for (int i=0;i<h.m_extraDataCount;++i)
		{
			const int index=h.m_extraDataIndices[i];
			const auto& e=h.m_pairs[index];
			ok &= e.m_extraData==trial.extras;
			b.samples.push_back({index,e.m_preLinear[side].x(),e.m_postLinear[side].x(),e.m_actorPose[side].getOrigin().x()});
		}
	}
	void onSceneEvents(const btPhysXContactSceneEvent* e,int n) override
	{
		++flat;
		for (int i=0;i<n;++i) legacy+=e[i].m_trigger?'T':'C';
	}
};

template<class World>
bool registerBreak(World& w,btPhysXFixedConstraint& joint,bool si,bool disable)
{
	auto p=joint.getCommonParameters();
	p.m_breakForce=1;
	CHECK(joint.setCommonParameters(p).isOk());
	w.addConstraint(&joint,disable);
	CHECK(w.setConstraintBackend(&joint,si?BT_CONSTRAINT_BACKEND_BULLET:BT_CONSTRAINT_BACKEND_PHYSX_TGS).isOk());
	return true;
}

template<class Fixture>
bool drive(Reporter& report,bool mixed=false)
{
	Fixture fixture;
	auto& w=fixture.world;
	auto& r=w.getContactRouting();
	auto& api=w.getConstraintLifecycle();
	auto& cfg=report.trial;
	CHECK(enableCcd(w,cfg.settings()));
	CHECK(r.getContactReportStreamBufferSize()==cfg.bytes);
	if (cfg.previews) CHECK(api.setActorEventListener(&report).isOk());
	r.setSceneCallbacks(&report);
	report.route=&r;
	CHECK(api.setBreakListener(&report).isOk());
	btSphereShape ball(btScalar(.2)),small(btScalar(.1));
	btBoxShape wall(btVector3(.05,4,4));
	btCompoundShape compound;
	compound.addChildShape(pose(cfg.mode=="handover"?zero:btScalar(.12)*Y),&ball);
	compound.addChildShape(pose((cfg.mode=="handover"?btScalar(.25):btScalar(-.12))*Y),&ball);
	if (cfg.third) compound.addChildShape(pose(zero),&ball);
	btCollisionShape* other=cfg.sweep?static_cast<btCollisionShape*>(&wall):static_cast<btCollisionShape*>(&ball);
	if (cfg.compound) other=&compound;
	Body a(w,ball,1,cfg.x*X),b(w,*other,0,zero);
	report.moving=&a;
	if (cfg.previews) CHECK(api.setActorNotificationFlags(a,BT_PHYSX_SEND_SLEEP_NOTIFIES|BT_PHYSX_ENABLE_POSE_INTEGRATION_PREVIEW).isOk());
	a.setFriction(0);
	a.setLinearVelocity(cfg.speed*X);
	b.setFriction(0);
	btVector3 pos=(cfg.mode=="triple" || cfg.mode=="ccd_retouch")?-2*X:(cfg.mode.find("before_")==0?-X-btScalar(.4)*Y:cfg.x*X+btScalar(.39)*Y);
	Body extra(w,(cfg.mode=="triple" || cfg.mode=="ccd_retouch")?static_cast<btCollisionShape&>(wall):static_cast<btCollisionShape&>(ball),0,cfg.second?pos:20*Y);
	extra.setFriction(0);
	if (cfg.mode=="triple" || cfg.mode=="ccd_retouch" || cfg.mode=="ccd_free") { a.setRestitution(1); b.setRestitution(1); extra.setRestitution(1); }
	if (cfg.sweep) CHECK(r.setSceneCcdBodySettings(a,swept()).isOk());
	if (cfg.mode=="actor_frame") CHECK(api.notifyComShift(a,pose(btScalar(.1)*X)).isOk());
	Body trigger(w,ball,0,cfg.trigger?cfg.x*X:25*Y);
	if (cfg.trigger)
	{
		btPhysXContactSceneShapeSettings t;
		t.m_trigger=true;
		CHECK(r.setSceneShapeSettings(trigger,t).isOk());
	}
	Body u(w,small,1,6*Y),v(w,small,1,8*Y);
	btPhysXFixedConstraint j(u,I,pose(6*Y)),k(v,I,pose(8*Y));
	if (cfg.breaks>0) { CHECK(registerBreak(w,j,mixed,false)); u.setLinearVelocity(2*X); }
	if (cfg.breaks>1) { CHECK(registerBreak(w,k,false,false)); v.setLinearVelocity(3*X); }
	for (int i=0;i<cfg.steps;++i)
	{
		if (i && (cfg.mode=="lost" || cfg.mode=="trigger" || cfg.mode=="ccd_lost")) a.move(-5*X);
		if (i && cfg.mode=="removed") w.removeRigidBody(&b);
		if (i && cfg.mode=="handover") a.move(cfg.x*X+btScalar(.25)*Y);
		CHECK(w.stepSimulation(dt,0)==1 && r.getStatus().isOk() && !r.getSceneFallbackPairCount());
		for (int j=0;j<r.getSceneContactReports().size();++j) CHECK(r.getSceneContactReports()[j].m_pairCount>0);
		report.stats.push_back(r.getContactReportBufferStats());
		report.finalV=a.getLinearVelocity().x();
		report.finalX=a.getCenterOfMassPosition().x();
		CHECK(r.getContactReportStreamBufferSize()==cfg.bytes);
		report.order+='|';
	}
	if (cfg.breaks>1) w.removeConstraint(&k);
	if (cfg.breaks>0) w.removeConstraint(&j);
	report.canonical();
	report.route=nullptr;
	return report.ok;
}
}
#endif
