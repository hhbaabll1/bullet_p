#ifndef PHYSX_CONTACT_ACCEPTANCE_FIXTURE_H
#define PHYSX_CONTACT_ACCEPTANCE_FIXTURE_H

#include "btBulletDynamicsCommon.h"
#include "BulletDynamics/Dynamics/btPhysXTgsDynamicsWorld.h"
#include <fstream>
#include <iomanip>
#include <iostream>
#include <vector>

#define ACCEPT(condition) do { if (!(condition)) { std::cerr << __LINE__ << ": " << #condition << '\n'; return false; } } while (false)
#define ACCEPT_STATUS(expression) do { const btConstraintStatus status = (expression); if (!status.isOk()) { \
	std::cerr << __LINE__ << ": " << #expression << " [" << status.m_code << ", " << status.m_index << "] " << status.m_message << '\n'; return false; } } while (false)

namespace ContactAcceptance
{
const btScalar dt = btScalar(1) / 128;
const int positions = 8, velocities = 2;
const btVector3 zero(0, 0, 0);
const btVector3 gravity(0, -10, 0);

enum Path { Mixed, Full };
inline const char* pathName(Path path) { return path == Mixed ? "mixed" : "full"; }

struct Services
{
	btDefaultCollisionConfiguration config;
	btCollisionDispatcher dispatcher;
	btDbvtBroadphase broadphase;
	Services() : dispatcher(&config) {}
};

inline btTransform at(const btVector3& origin)
{
	btTransform pose = btTransform::getIdentity();
	pose.setOrigin(origin);
	return pose;
}

inline btVector3 inertia(btCollisionShape& shape, btScalar mass)
{
	btVector3 result(0, 0, 0);
	if (mass > 0) shape.calculateLocalInertia(mass, result);
	return result;
}

struct Rigid : btRigidBody
{
	btDiscreteDynamicsWorld& world;
	Rigid(btDiscreteDynamicsWorld& owner, btCollisionShape& shape, btScalar mass, const btVector3& initial,
		btDefaultMotionState* motion = 0, bool kinematic = false)
		: btRigidBody(mass, motion, &shape, inertia(shape, mass)), world(owner)
	{
		setCenterOfMassTransform(at(initial));
		setInterpolationWorldTransform(getWorldTransform());
		if (kinematic)
			setCollisionFlags((getCollisionFlags() & ~CF_STATIC_OBJECT) | CF_KINEMATIC_OBJECT);
		if (mass > 0 || kinematic) setActivationState(DISABLE_DEACTIVATION);
		world.addRigidBody(this);
	}
	~Rigid() { world.removeRigidBody(this); }
	void move(const btVector3& initial)
	{
		setCenterOfMassTransform(at(initial));
		setInterpolationWorldTransform(getWorldTransform());
		world.updateSingleAabb(this);
		activate();
	}
};

inline bool configure(btPhysXContactRouting& routes, btDiscreteDynamicsWorld& world, const btVector3& g = gravity)
{
	world.setGravity(g);
	world.getSolverInfo().m_numIterations = positions + velocities;
	ACCEPT_STATUS(routes.setSceneContactGeneration(true));
	ACCEPT_STATUS(routes.setDefaultBackend(BT_CONSTRAINT_BACKEND_PHYSX_TGS, true));
	return true;
}

inline bool setBackend(btPhysXContactRouting& routes, btCollisionObject& a, btCollisionObject& b, bool native)
{
	btPhysXContactPairSettings settings;
	settings.m_enablePatchFriction = true;
	ACCEPT_STATUS(routes.setPairBackend(a, b, native ? BT_CONSTRAINT_BACKEND_PHYSX_TGS : BT_CONSTRAINT_BACKEND_BULLET, settings));
	return true;
}

struct ContactReadback
{
	int points = 0, tgsRows = 0, bulletPoints = 0, anchors = 0, torsionalRows = 0;
	btScalar normal = 0, torsion = 0, minSeparation = BT_LARGE_FLOAT;
	btVector3 tangent = zero;  // On the requested first object.
};

struct Contact : ContactReadback
{
	const btPersistentManifold* marker = 0;
	const btPhysXContactFrame* frame = 0;
};

inline bool observe(btPhysXContactRouting& routes, btDispatcher& dispatcher,
	const btCollisionObject& first, const btCollisionObject& second, Contact& out)
{
	for (int i = 0; i < dispatcher.getNumManifolds(); ++i)
	{
		const btPersistentManifold& manifold = *dispatcher.getManifoldByIndexInternal(i);
		const bool direct = manifold.getBody0() == &first && manifold.getBody1() == &second;
		const bool reversed = manifold.getBody1() == &first && manifold.getBody0() == &second;
		if ((!direct && !reversed) || !manifold.getNumContacts()) continue;
		// Each fixture pair has exactly one leaf per endpoint.
		ACCEPT(!out.marker);
		out.marker = &manifold;
		const btScalar sign = direct ? 1 : -1;
		out.frame = routes.getSceneContactFrame(manifold);
		if (out.frame)
		{
			out.points = out.frame->m_input.m_points.size();
			const auto* normal = routes.getNormalImpulses(manifold);
			ACCEPT(normal && normal->size() == out.points && out.points > 0);
			out.tgsRows = normal->size();
			for (int j = 0; j < out.points; ++j)
			{
				const auto& point = out.frame->m_input.m_points[j];
				ACCEPT(btConstraintVectorFinite(point.m_normal) && btConstraintScalarFinite(point.m_separation));
				out.minSeparation = btMin(out.minSeparation, point.m_separation);
				const int source = out.frame->m_sourceIndices[j];
				int matches = 0;
				for (int k = 0; k < normal->size(); ++k)
					if ((*normal)[k].m_sourceIndex == source)
					{
						const btScalar impulse = (*normal)[k].m_impulse;
						ACCEPT(btConstraintScalarFinite(impulse) && impulse >= 0 && impulse <= point.m_maxImpulse + btScalar(1e-6));
						if (j < manifold.getNumContacts()) ACCEPT(impulse == manifold.getContactPoint(j).m_appliedImpulse);
						out.normal += impulse;
						++matches;
					}
				ACCEPT(matches == 1);
			}
			if (const auto* friction = routes.getFrictionImpulses(manifold))
			{
				out.anchors = friction->size();
				for (int j = 0; j < friction->size(); ++j)
				{
					const btVector3 impulse = (*friction)[j].getWorldImpulse();
					ACCEPT(btConstraintVectorFinite(impulse));
					out.tangent += impulse * sign;
				}
			}
			if (const auto* torsion = routes.getTorsionalImpulses(manifold))
			{
				out.torsionalRows = torsion->size();
				for (int j = 0; j < torsion->size(); ++j)
				{
					ACCEPT(btConstraintScalarFinite((*torsion)[j].m_impulse) && (*torsion)[j].m_effectiveRadius > 0);
					out.torsion += btFabs((*torsion)[j].m_impulse);
				}
			}
		}
		else
		{
			out.points = out.bulletPoints = manifold.getNumContacts();
			for (int j = 0; j < manifold.getNumContacts(); ++j)
			{
				const auto& point = manifold.getContactPoint(j);
				out.minSeparation = btMin(out.minSeparation, point.getDistance());
				ACCEPT(btConstraintScalarFinite(point.m_appliedImpulse) && point.m_appliedImpulse >= 0);
				out.normal += point.m_appliedImpulse;
				out.tangent += sign * (point.m_lateralFrictionDir1 * point.m_appliedImpulseLateral1 +
					point.m_lateralFrictionDir2 * point.m_appliedImpulseLateral2);
			}
		}
	}
	return true;
}

struct Sample
{
	btTransform pose;
	btVector3 linear, angular;
	ContactReadback contact;
};

inline Sample sample(const btRigidBody& body, const ContactReadback& contact)
{
	return {body.getWorldTransform(), body.getLinearVelocity(), body.getAngularVelocity(), contact};
}

class Trace
{
	std::ofstream m_file;
public:
	explicit Trace(const char* file)
	{
		if (file)
		{
			m_file.open(file);
			if (m_file)
				m_file << std::setprecision(12)
					<< "scene,path,step,body,x,y,z,qx,qy,qz,qw,vx,vy,vz,wx,wy,wz,points,tgs_rows,bullet_points,normal_impulse,tangent_x,tangent_y,tangent_z,anchors,torsional_rows,torsional_impulse,min_separation\n";
		}
	}
	bool ready(const char* file) const { return !file || m_file.good(); }
	void write(const char* scene, const char* path, int step, int body, const Sample& s)
	{
		if (!m_file.is_open()) return;
		const btVector3& p = s.pose.getOrigin();
		const btQuaternion q = s.pose.getRotation();
		const ContactReadback& c = s.contact;
		m_file << scene << ',' << path << ',' << step << ',' << body << ','
			<< p.x() << ',' << p.y() << ',' << p.z() << ',' << q.x() << ',' << q.y() << ',' << q.z() << ',' << q.w() << ','
			<< s.linear.x() << ',' << s.linear.y() << ',' << s.linear.z() << ','
			<< s.angular.x() << ',' << s.angular.y() << ',' << s.angular.z() << ','
			<< c.points << ',' << c.tgsRows << ',' << c.bulletPoints << ',' << c.normal << ','
			<< c.tangent.x() << ',' << c.tangent.y() << ',' << c.tangent.z() << ','
			<< c.anchors << ',' << c.torsionalRows << ',' << c.torsion << ',';
		if (c.points) m_file << c.minSeparation;
		m_file << '\n';
	}
};

enum Shape { Box, Sphere };
struct BodySpec
{
	Shape shape;
	btScalar halfSize, mass, contactOffset, restOffset, friction, restitution, damping, twist;
	unsigned int materialFlags;
	btVector3 center, velocity, spin;
	int support;  // -1 is the plane.
};

struct SceneSpec
{
	const char* name;
	int steps, mixedBulletBody;
	std::vector<BodySpec> bodies;
};

inline SceneSpec stackSpec()
{
	const btScalar half = btScalar(.25);
	return {"stack", 768, 0, {
		{Box, half, 1, btScalar(.02), 0, btScalar(.6), 0, 0, 0, 0, btVector3(0, btScalar(.26), 0), zero, zero, -1},
		{Box, half, 1, btScalar(.02), 0, btScalar(.6), 0, 0, 0, 0, btVector3(0, btScalar(.77), 0), zero, zero, 0},
		{Box, half, 1, btScalar(.02), 0, btScalar(.6), 0, 0, 0, 0, btVector3(0, btScalar(1.28), 0), zero, zero, 1}}};
}

inline SceneSpec materialsSpec()
{
	const btScalar r = btScalar(.5), offset = btScalar(.04), rest = btScalar(.01), friction = btScalar(.6);
	return {"materials", 512, 3, {
		{Sphere, r, 1, offset, rest, 0, btScalar(.65), 0, 0, BT_PHYSX_CONTACT_DISABLE_FRICTION,
			btVector3(0, btScalar(.515), -6), btVector3(0, -4, 0), zero, -1},
		{Sphere, r, 2, offset, rest, friction, -400, 30, btScalar(.2), 0,
			btVector3(0, btScalar(.52), -2), btVector3(2, -1, 0), btVector3(0, 7, 0), -1},
		{Sphere, r, 2, offset, rest, friction, -400, 30, btScalar(.2), BT_PHYSX_CONTACT_ACCELERATION_SPRING,
			btVector3(0, btScalar(.52), 2), btVector3(2, -1, 0), btVector3(0, 7, 0), -1},
		{Sphere, r, 1, btScalar(.02), 0, friction, 0, 0, 0, 0,
			btVector3(0, btScalar(.5), 6), zero, zero, -1},
		{Sphere, r, 1, offset, rest, 0, btScalar(.65), 0, 0, BT_PHYSX_CONTACT_DISABLE_FRICTION,
			btVector3(0, btScalar(1.1), 10), btVector3(0, -2, 0), zero, -1}}};
}

typedef std::vector<std::vector<Sample> > History;
bool runRigids(const SceneSpec& spec, Path path, Trace& trace, History& history);

inline bool stateValid(const Sample& s)
{
	return btConstraintTransformValid(s.pose) && btConstraintVectorFinite(s.linear) && btConstraintVectorFinite(s.angular);
}
}

#endif
