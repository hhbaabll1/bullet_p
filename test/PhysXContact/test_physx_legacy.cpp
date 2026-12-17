#include "geometry_fixture.h"
namespace
{
using Cache=btPhysXSceneGeometryCache;
struct PlaneBox
{
	Geometry plane,box;
	Cache cache;
	btAlignedObjectArray<btPhysXSceneGeometryPoint> points;
	btPhysXNarrowPhaseOptions options=narrowOptions("legacy");
	bool init()
	{
		btStaticPlaneShape p(X,0);
		btBoxShape b(btVector3(.5,.4,.3));
		return plane.build(p) && box.build(b);
	}
	bool query(const btTransform& t,Cache::Result result,btScalar scale=1)
	{
		CHECK(plane.generate(box,I,t,.04,scale,.01,cache,points,options));
		CHECK(cache.lastResult()==result);
		return true;
	}
};

bool direct(const std::string& mode)
{
	PlaneBox pair;
	CHECK(pair.init());
	const auto t=pose(X*btScalar(.48));
	if (mode=="empty")
	{
		CHECK(pair.query(pose(X*btScalar(.541)),Cache::LegacyMiss) && !pair.points.size());
		CHECK(pair.query(pose(X*btScalar(.539)),Cache::LegacyHit) && !pair.points.size());
		pair.options.m_disableContactCache=true;
		CHECK(pair.query(pose(X*btScalar(.539)),Cache::LegacyUncached) && pair.points.size()==4);
		return true;
	}
	CHECK(pair.query(t,Cache::LegacyMiss) && pair.points.size()==4);
	const auto initial=pair.points[0];
	if (mode=="motion")
	{
		const btVector3 delta(.003,.008,-.006);
		CHECK(pair.query(pose(t.getOrigin()+delta),Cache::LegacyHit));
		const auto& hit=pair.points[0];
		CHECK(near((hit.m_position-initial.m_position-delta*half).length(),0));
		CHECK(near(hit.m_separation,initial.m_separation+.003) && hit.m_normal==initial.m_normal);
		CHECK(pair.query(pose(t.getOrigin()+delta*btScalar(1.4)),Cache::LegacyMiss));
		CHECK(pair.query(pose(t.getOrigin()+delta*btScalar(1.4)),Cache::LegacyHit));
		return true;
	}
	if (mode=="scale")
	{
		pair.cache.reset();
		CHECK(pair.cache.lastResult()==Cache::NotGenerated && pair.query(t,Cache::LegacyMiss,2));
		CHECK(pair.query(pose(t.getOrigin()+Y*btScalar(.019)),Cache::LegacyHit,2));
		CHECK(pair.query(pose(t.getOrigin()+Y*btScalar(.020)),Cache::LegacyMiss,2));
		return true;
	}
	if (mode=="rotation")
	{
		auto v=t;
		v.setRotation(btQuaternion(X,btScalar(.019)));
		CHECK(pair.query(v,Cache::LegacyHit));
		v.setRotation(btQuaternion(X,btScalar(.021)));
		CHECK(pair.query(v,Cache::LegacyMiss));
		return true;
	}
	if (mode=="switch")
	{
		for (int repeat=0; repeat<5; ++repeat)
		{
			pair.options=narrowOptions("pcm");
			CHECK(pair.query(t,Cache::Pcm));
			pair.options=narrowOptions("uncached");
			CHECK(pair.query(t,Cache::LegacyUncached));
			pair.options=narrowOptions("legacy");
			CHECK(pair.query(t,Cache::LegacyMiss) && pair.query(t,Cache::LegacyHit));
			CHECK(pair.box.generate(pair.plane,t,I,.04,1,.01,pair.cache,pair.points,pair.options));
			CHECK(pair.cache.lastResult()==Cache::LegacyMiss && pair.points[0].m_normal==-initial.m_normal);
			CHECK(pair.query(t,Cache::LegacyMiss));
			CHECK(pair.init() && pair.query(t,Cache::LegacyMiss));
		}
		return true;
	}
	if (mode=="modified")
	{
		pair.points[0].m_position=Y*20;
		pair.points[0].m_separation=30;
		CHECK(pair.query(t,Cache::LegacyHit));
		CHECK(near((pair.points[0].m_position-initial.m_position).length(),0));
		CHECK(near(pair.points[0].m_separation,initial.m_separation));
		return true;
	}
	return false;
}

bool custom(const std::string& profile)
{
	auto ball=std::make_shared<CustomBall>();
	ball->persistent=true;
	Geometry a,b;
	Cache cache;
	btSphereShape sphere(half);
	CHECK(a.buildCustom(ball) && b.build(sphere));
	const auto options=narrowOptions(profile);
	btAlignedObjectArray<btPhysXSceneGeometryPoint> points;
	for (int i=0; i<3; ++i)
	{
		CHECK(a.generate(b,I,pose(X*btScalar(.98)),.04,1,.01,cache,points,options));
		CHECK(cache.lastResult()==(options.m_enablePcm?Cache::Pcm:Cache::LegacyUncached));
		CHECK(points.size()==1 && points[0].m_normal.x()<0);
	}
	CHECK(ball->calls==(options.m_enablePcm?1:3));
	cache.reset();
	ball->malformed=true;
	CHECK(!a.generate(b,I,pose(X*btScalar(.98)),.04,1,.01,cache,points,options));
	CHECK(!points.size() && cache.lastResult()==Cache::NotGenerated);
	return true;
}

bool scene(const std::string& mode)
{
	Services services;
	btPhysXTgsDynamicsWorld w(&services.m_dispatcher,&services.m_broadphase,&services.m_config);
	const auto options=narrowOptions("legacy");
	CHECK(geometryScene(w,options));
	auto& route=w.getContactRouting();
	btStaticPlaneShape plane(X,0);
	btBoxShape box(btVector3(.5,.4,.3));
	Body a(w,plane,0,zero),b(w,box,1,X*btScalar(.48));
	auto detect=[&](int pairs,int hits,int misses)
	{
		w.performDiscreteCollisionDetection();
		const auto s=route.getSceneNarrowPhaseStatistics();
		CHECK(!s.m_pcmPairs && s.m_legacyPairs==pairs && s.m_contactCacheHits==hits && s.m_contactCacheMisses==misses);
		CHECK(route.getStatus().isOk() && !route.getSceneFallbackPairCount());
		return true;
	};
	CHECK(detect(1,0,1) && detect(1,1,0));
	if (mode=="flags")
	{
		btPhysXContactSceneParameters changed;
		CHECK(!route.setSceneContactGeneration(true,changed).isOk());
		changed.m_narrowPhase=narrowOptions("uncached");
		CHECK(!route.setSceneContactGeneration(true,changed).isOk());
		CHECK(detect(1,1,0));
		CHECK(route.setSceneContactGeneration(false).isOk() && !route.getSceneNarrowPhaseStatistics().m_legacyPairs);
		CHECK(route.setSceneContactGeneration(true,changed).isOk() && detect(1,0,0) && detect(1,0,0));
		CHECK(route.setSceneContactGeneration(false).isOk() && route.setSceneContactGeneration(true).isOk());
		w.performDiscreteCollisionDetection();
		CHECK(usedNarrowPhase(route,narrowOptions("pcm")));
		return true;
	}
	if (mode=="backend")
	{
		CHECK(route.setPairBackend(a,b,BT_CONSTRAINT_BACKEND_BULLET).isOk() && detect(0,0,0));
		route.clearPairBackend(a,b);
	}
	else if (mode=="reset")
	{
		const auto* before=manifold(services.m_dispatcher,a,b);
		CHECK(before && !route.resetSceneContactCache(b,1).isOk());
		CHECK(route.resetSceneContactCache(b,0).isOk() && detect(1,0,1));
		CHECK(before==manifold(services.m_dispatcher,a,b) && detect(1,1,0));
		CHECK(route.resetSceneContactCache(a).isOk());
	}
	else if (mode=="filter") CHECK(route.resetSceneFiltering(b,0).isOk());
	else if (mode=="replace") route.invalidateSceneGeometry(b);
	else if (mode=="remove")
	{
		w.removeRigidBody(&b);
		w.addRigidBody(&b);
	}
	else
	{
		btPhysXContactSceneShapeSettings cfg;
		CHECK(route.getSceneShapeSettings(b,0,cfg).isOk());
		if (mode=="trigger") cfg.m_trigger=true;
		else if (mode=="disabled") cfg.m_enabled=false;
		else if (mode=="offset") cfg.m_endpoint.m_contactOffset=btScalar(.025);
		else return false;
		CHECK(route.setSceneShapeSettings(b,0,cfg).isOk());
		if (mode!="offset")
		{
			CHECK(detect(0,0,0) && !manifold(services.m_dispatcher,a,b));
			CHECK(route.clearSceneShapeSettings(b,0).isOk());
		}
	}
	CHECK(detect(1,0,1) && detect(1,1,0));
	return true;
}
}

int main(int argc,char** argv)
{
	if (argc!=3) return 2;
	const std::string test=argv[1], mode=argv[2];
	if (test=="direct") return direct(mode)?0:1;
	if (test=="custom") return custom(mode)?0:1;
	if (test=="scene") return scene(mode)?0:1;
	return 2;
}
