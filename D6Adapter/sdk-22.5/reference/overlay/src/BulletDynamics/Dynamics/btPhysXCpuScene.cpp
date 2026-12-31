// D6Adapter special-contact-v2 private derivative
#include "special.hpp"
/* Native CPU task layout and per-island step timing. Bullet zlib license. */
#include "btPhysXCpuScene.h"
#include "btRigidBody.h"
#include "btDiscreteDynamicsWorld.h"
#include "btPhysXTgsBody.h"
#include "BulletDynamics/ConstraintSolver/btSolverBody.h"
#include "BulletDynamics/ConstraintSolver/btPhysXTgsJointRows.h"
#include "BulletDynamics/Featherstone/btMultiBody.h"
#include "BulletDynamics/Featherstone/btMultiBodyLinkCollider.h"
#include <algorithm>
#include "BulletDynamics/Featherstone/btPhysXArticulation.h"
#include <tuple>

void btPhysXCpuResidual::addScalar(btScalar change,btScalar multiplier)
{
	// Featherstone internal rows call the PxReal overload, not FDivFast.
	const float value = float(multiplier)==0 ? 0.f : float(change)/float(multiplier);
	m_sumSquares+=value*value;
	m_maxResidual=btMax(m_maxResidual,btFabs(btScalar(value)));
	++m_count;
}
void btPhysXCpuResidual::combine(const btPhysXCpuResidual& other)
{
	m_sumSquares += other.m_sumSquares;
	m_maxResidual = btMax(m_maxResidual,other.m_maxResidual);
	m_count += other.m_count;
}
void btPhysXCpuScene::includeJoint(const btPhysXConstraintResidual& r,const btPhysXTgsStep&)
{
	if (!enabled() || !m_options.m_enableSolverResidualReporting) return;
	// ScPipeline combines one already squared solver writeback per 1D constraint.
	auto include=[](btPhysXCpuResidual& s,btScalar error) {
		s.m_sumSquares+=error*error;
		s.m_maxResidual=btMax(s.m_maxResidual,btFabs(error));
		++s.m_count;
	};
	include(m_stats.m_position,r.positionIterationResidual);
	include(m_stats.m_velocity,r.velocityIterationResidual);
}
void btPhysXCpuScene::clear()
{
	m_nodes.clear();
	m_lookup.clear();
	m_trees.clear();
	m_links.clear();
	m_headers.clear();
	m_tasks.clear();
	m_steps.clear();
	m_active.clear();
	m_stats = btPhysXCpuSceneStatistics();
	m_iterations = 0;
}
void btPhysXCpuScene::begin(btDiscreteDynamicsWorld& world, btScalar dt)
{
	clear();
	m_dt = dt;
	std::vector<btRigidBody*> bodies;
	for (int i=0; i<world.getNumCollisionObjects(); ++i)
	{
		btRigidBody* b = btRigidBody::upcast(world.getCollisionObjectArray()[i]);
		if (b && !b->isStaticOrKinematicObject() && b->getActivationState()!=DISABLE_SIMULATION)
			bodies.push_back(b);
	}
	// Proxy creation IDs are independent of pointer values and swap-removal.
	if (m_options.m_enhancedDeterminism)
		std::stable_sort(bodies.begin(),bodies.end(),[](const btRigidBody* a,const btRigidBody* b) {
			return a->getBroadphaseHandle()->getUid() < b->getBroadphaseHandle()->getUid();
		});
	for (auto* b : bodies)
	{
		Node n;
		n.parent = m_lookup[b] = int(m_nodes.size());
		n.body = b;
		n.linear = b->m_physXPreviousLinear;
		n.angular = b->m_physXPreviousAngular;
		m_nodes.push_back(n);
	}
}
void btPhysXCpuScene::addTree(btMultiBody& tree, const btPhysXArticulation& state, int positions, int velocities)
{
	Node n;
	n.tree = &tree;
	n.state = &state;
	n.parent = m_trees[&tree] = int(m_nodes.size());
	n.info.m_positions = positions;
	n.info.m_velocities = velocities;
	if (tree.getBaseCollider()) m_lookup[tree.getBaseCollider()] = n.parent;
	for (int i=0; i<tree.getNumLinks(); ++i)
		if (tree.getLinkCollider(i)) m_lookup[tree.getLinkCollider(i)] = n.parent;
	m_nodes.push_back(n);
}
int btPhysXCpuScene::node(const btCollisionObject* object) const
{
	auto it = m_lookup.find(object);
	return it==m_lookup.end() ? -1 : it->second;
}
int btPhysXCpuScene::root(int index)
{
	while (index!=m_nodes[index].parent)
	{
		m_nodes[index].parent = m_nodes[m_nodes[index].parent].parent;
		index = m_nodes[index].parent;
	}
	return index;
}
void btPhysXCpuScene::connect(const btCollisionObject* a, const btCollisionObject* b)
{
	const int i=node(a), j=node(b);
	if (i<0 || j<0) return; // An immovable endpoint never joins two islands.
	const int x=root(i), y=root(j);
	if (x!=y) m_nodes[btMax(x,y)].parent=btMin(x,y);
}
void btPhysXCpuScene::defer(btRigidBody& b, const btVector3& linear, const btVector3& angular)
{
	const int index=node(&b);
	if (index<0) return;
	Node& n=m_nodes[index];
	n.linAcc=linear*btPhysXTgsAxisMask(b.getLinearFactor());
	n.angAcc=angular*btPhysXTgsAxisMask(b.getAngularFactor());
}
void btPhysXCpuScene::plan(int positions, int velocities, btScalar maxLinear, btScalar maxAngular)
{
	struct Island
	{
		int bodies=0, trees=0, positions=0, velocities=0, batch=-1;
	};
	std::vector<Island> islands;
	std::map<int,int> ids;
	for (int i=0; i<int(m_nodes.size()); ++i)
	{
		Node& n=m_nodes[i];
		if ((n.body && !n.body->isActive()) || (n.state && n.state->isSleeping())) continue;
		const auto entry=ids.emplace(root(i),int(islands.size()));
		if (entry.second) islands.emplace_back();
		n.info.m_island=entry.first->second;
		Island& island=islands[n.info.m_island];
		if (n.body)
		{
			const auto& s=n.body->getPhysXTgsRigidBodySettings();
			n.info.m_positions=s.m_positionIterations ? s.m_positionIterations : positions;
			n.info.m_velocities=s.m_positionIterations ? s.m_velocityIterations : velocities;
			++island.bodies;
		}
		else ++island.trees;
		island.positions=btMax(island.positions,n.info.m_positions);
		island.velocities=btMax(island.velocities,n.info.m_velocities);
	}
	// DyTGSDynamics groups whole active islands until either threshold is hit.
	for (size_t i=0; i<islands.size();)
	{
		int nb=0, na=0, p=0, v=0;
		do
		{
			Island& x=islands[i++];
			x.batch=int(m_steps.size());
			nb+=x.bodies;
			na+=x.trees;
			p=btMax(p,x.positions);
			v=btMax(v,x.velocities);
		}
		while (i<islands.size() && nb<m_options.m_solverBatchSize && na<m_options.m_solverArticulationBatchSize);
		m_steps.emplace_back(m_dt,p,v);
		m_iterations=btMax(m_iterations,p+v);
		m_stats.m_maxPositionIterations=btMax(m_stats.m_maxPositionIterations,p);
		m_stats.m_maxVelocityIterations=btMax(m_stats.m_maxVelocityIterations,v);
	}
	m_stats.m_islands=int(islands.size());
	m_stats.m_batches=int(m_steps.size());
	for (auto& n : m_nodes)
	{
		if (n.info.m_island<0) continue;
		n.info.m_batch=islands[n.info.m_island].batch;
		const auto& step=m_steps[n.info.m_batch];
		n.info.m_positions=step.m_positions;
		n.info.m_velocities=step.m_iterations-step.m_positions;
		if (!n.body || n.body->getPhysXRuntime().enabled()) continue;
		// The scene owns unconstrained motion while SI owns its row impulses.
		btRigidBody& b=*n.body;
		n.force=b.getTotalForce();
		n.torque=b.getTotalTorque();
		n.flags=b.getFlags();
		n.held=true;
		btVector3 lin=n.force*b.getInvMass();
		if (!(n.flags & BT_DISABLE_WORLD_GRAVITY) && b.getInvMass()>0) lin+=b.getGravity();
		const btVector3 ang=b.getInvInertiaTensorWorld()*n.torque;
		const auto& s=b.getPhysXTgsRigidBodySettings();
		btVector3 v=b.getLinearVelocity(), w=b.getAngularVelocity();
        if(d6s::enabled(D6S_GYRO))
            w+=d6s::active->gyro(b,m_dt,d6s::active->gyroCap);
		const auto& load=b.m_physXForces;
		if (m_options.m_externalForcesEveryIteration)
			defer(b,lin+load.linearDelta(m_dt)/m_dt,ang+load.angularDelta(m_dt)/m_dt);
		else
		{
			v+=lin*m_dt+load.linearDelta(m_dt);
			w+=ang*m_dt+load.angularDelta(m_dt);
		}
		v*=btMax(btScalar(0),1-b.getLinearDamping()*m_dt);
		w*=btMax(btScalar(0),1-b.getAngularDamping()*m_dt);
		b.setLinearVelocity(btPhysXTgsLimitVelocity(v*btPhysXTgsAxisMask(b.getLinearFactor()),s.m_maxLinearVelocity<0?maxLinear:s.m_maxLinearVelocity));
		b.setAngularVelocity(btPhysXTgsLimitVelocity(w*btPhysXTgsAxisMask(b.getAngularFactor()),s.m_maxAngularVelocity<0?maxAngular:s.m_maxAngularVelocity));
		b.clearForces();
		b.setFlags(n.flags & ~(BT_ENABLE_GYROSCOPIC_FORCE_EXPLICIT|BT_ENABLE_GYROSCOPIC_FORCE_IMPLICIT_WORLD|BT_ENABLE_GYROSCOPIC_FORCE_IMPLICIT_BODY));
	}
}
void btPhysXCpuScene::applyForces(btAlignedObjectArray<btSolverBody>& pool,int iteration)
{
	if (!m_options.m_externalForcesEveryIteration) return;
	for (int i=0; i<pool.size(); ++i)
	{
		btSolverBody& body=pool[i];
		const int index=node(body.m_originalBody);
		if (index<0) continue;
		const Node& n=m_nodes[index];
		if (iteration>=n.info.m_positions) continue;
		const btScalar h=m_steps[n.info.m_batch].m_positionDt;
		body.m_deltaLinearVelocity+=n.linAcc*h;
		body.m_deltaAngularVelocity+=n.angAcc*h;
		++m_stats.m_forceApplications;
	}
}
btPhysXTgsStep btPhysXCpuScene::step(const btCollisionObject* a, const btCollisionObject* b, const btPhysXTgsStep& fallback) const
{
	if (!enabled()) return fallback;
	const int i=node(a), j=node(b);
	const int id=i>=0 && m_nodes[i].info.m_batch>=0 ? i : j;
	if (id<0 || m_nodes[id].info.m_batch<0) return fallback;
	return m_steps[m_nodes[id].info.m_batch];
}
btPhysXTgsStep btPhysXCpuScene::treeStep(const btMultiBody& tree,const btPhysXTgsStep& fallback) const
{
	const auto it=m_trees.find(&tree);
	const int batch=it==m_trees.end() ? -1 : m_nodes[it->second].info.m_batch;
	return batch<0 ? fallback : m_steps[batch];
}
void btPhysXCpuScene::task(const btCollisionObject* a, const btCollisionObject* b, int index, bool contact)
{
	const int i=node(a), j=node(b);
	const int k=i>=0 && m_nodes[i].info.m_batch>=0 ? i : j;
	if (k<0 || m_nodes[k].info.m_batch<0) return;
	const bool extended=(i>=0 && m_nodes[i].tree) || (j>=0 && m_nodes[j].tree);
	auto id=[](const btCollisionObject* obj) {
		return obj && obj->getBroadphaseHandle() ? obj->getBroadphaseHandle()->getUid() : -1;
	};
	const int x=id(a), y=id(b);
	m_tasks.push_back({i,j,m_nodes[k].info.m_batch,0,index,btMin(x,y),btMax(x,y),contact,extended,extended && (i<0 || j<0)});
}
void btPhysXCpuScene::partition()
{
	// setupDescs uses descending constraint index before contact managers.
	std::stable_sort(m_tasks.begin(),m_tasks.end(),[this](const Task& x,const Task& y) {
		if (x.batch!=y.batch) return x.batch<y.batch;
		if (x.contact!=y.contact) return !x.contact;
		if (!x.contact) return x.index>y.index;
		if (!m_options.m_enhancedDeterminism) return false;
		return std::tie(x.proxyA,x.proxyB)<std::tie(y.proxyA,y.proxyB);
	});
	std::vector<uint64_t> mask(m_nodes.size(),0);
	std::vector<int> next(m_nodes.size(),0);
	for (auto& t : m_tasks)
	{
		if (t.a<0 || t.b<0) continue;
		const uint64_t unavailable=mask[t.a]|mask[t.b];
		if (~unavailable==uint64_t(0))
		{
			t.partition=-1;
			++m_stats.m_overflow;
			continue;
		}
		int p=0;
		while (unavailable & (uint64_t(1)<<p)) ++p;
		t.partition=p;
		mask[t.a]|=uint64_t(1)<<p;
		mask[t.b]|=uint64_t(1)<<p;
		next[t.a]=btMax(next[t.a],p+1);
		next[t.b]=btMax(next[t.b],p+1);
	}
	// Attached statics start after that endpoint's last dynamic partition.
	for (auto& t : m_tasks)
		if (t.a<0 || t.b<0) t.partition=next[btMax(t.a,t.b)]++;
	std::stable_sort(m_tasks.begin(),m_tasks.end(),[](const Task& x,const Task& y) {
		return std::tie(x.batch,x.staticLink,x.partition)<std::tie(y.batch,y.staticLink,y.partition);
	});
	for (int i=0; i<int(m_tasks.size());)
	{
		const Task& t=m_tasks[i];
		if (!i || t.batch!=m_tasks[i-1].batch || t.partition!=m_tasks[i-1].partition ||
			t.staticLink!=m_tasks[i-1].staticLink) ++m_stats.m_partitions;
		int width=1;
		if (!t.extended && t.partition>=0)
			while (width<4 && i+width<int(m_tasks.size()))
			{
				const auto& u=m_tasks[i+width];
				if (u.extended || u.batch!=t.batch || u.partition!=t.partition || u.contact!=t.contact) break;
				++width;
			}
		m_headers.push_back({i,width});
		if (width==4) ++m_stats.m_fourWideHeaders;
		i+=width;
	}
	m_stats.m_headers=int(m_headers.size());
}
void btPhysXCpuScene::finish(btDiscreteDynamicsWorld& world,bool success)
{
	for (auto& n : m_nodes)
	{
		if (!n.body) continue;
		btRigidBody& b=*n.body;
		if (n.held)
		{
			b.m_totalForce+=n.force;
			b.m_totalTorque+=n.torque;
			b.setFlags(n.flags);
			n.held=false;
		}
		if (!success) continue;
		b.m_physXPreviousLinear=b.getLinearVelocity();
		b.m_physXPreviousAngular=b.getAngularVelocity();
		if (!m_options.m_enableBodyAccelerations) continue;
		n.info.m_linearAcceleration=(b.getLinearVelocity()-n.linear)/m_dt;
		n.info.m_angularAcceleration=(b.getAngularVelocity()-n.angular)/m_dt;
	}
	if (!success) { clear(); return; }
	if (m_options.m_enableActiveActors)
		for (int i=0; i<world.getNumCollisionObjects(); ++i)
		{
			const btCollisionObject* b=world.getCollisionObjectArray()[i];
			if (b->isActive() && (!b->isStaticObject() || b->isKinematicObject()) &&
				(!b->isKinematicObject() || !m_options.m_excludeKinematicsFromActiveActors))
				m_active.push_back(b);
		}
}
void btPhysXCpuScene::remove(const btCollisionObject* object)
{
	m_lookup.erase(object);
	m_links.erase(object);
	m_active.erase(std::remove(m_active.begin(),m_active.end(),object),m_active.end());
}
bool btPhysXCpuScene::getBodyInfo(const btCollisionObject& object,btPhysXCpuBodyInfo& out) const
{
	const int id=node(&object);
	if (id<0) return false;
	const auto link=m_links.find(&object);
	out=link==m_links.end() ? m_nodes[id].info : link->second;
	return true;
}
