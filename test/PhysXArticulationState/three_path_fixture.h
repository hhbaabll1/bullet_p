/* Shared physical inputs and samples for CPU scene acceptance. Bullet zlib license. */
#ifndef BT_TEST_PHYSX_THREE_PATH_H
#define BT_TEST_PHYSX_THREE_PATH_H
#include "BulletDynamics/Featherstone/btPhysXArticulationTgs.h"
#include <string>
#include <vector>

namespace ThreePath
{
enum Route { Mixed, Full, Reference };
struct Spec
{
	std::string name, kind;
	bool rigid=false, pair=false, gear=false, rack=false, fixed=true;
	bool complex=false, loop=false, cross=false, changing=false, stop=false, restart=false;
	int passes=0, probes=0;
	btScalar launch=0;
	btVector3 probeStart(int slot) const;
	btScalar probeSpeed() const;
	btScalar torque(int frame) const;
	int frames=96, tip=1, positions=8, velocities=2;
	btScalar dt=btScalar(1)/128, radius=btScalar(.25), gap=btScalar(1)/32;
	btScalar massA=1, massB=2, speed=btScalar(.375), ratio=btScalar(-1.25);
	btScalar friction=0, twist=0, stiffness=0, damping=0;
	btVector3 start{0,0,0}, wall{0,0,0}, spin{0,0,0};
	btTransform first{btTransform::getIdentity()}, second{btTransform::getIdentity()};
	btAlignedObjectArray<btPhysXArticulationLinkDesc> links;
	btPhysXArticulationTgsInput input;
	btPhysXArticulation initial,peer;
	btPhysXArticulationTgsInput peerInput;
	int dofs() const { return initial.getDofCount()+int(cross); }
	bool init(const std::string& mode);
	bool bulletJoint(int frame) const;
	bool bulletPair(int frame) const;
	btScalar load(int frame) const;
};

// All routes report the same physical quantities in the same order. The
// separate counters are project observations, never inferred for the SDK.
struct Sample
{
	std::vector<double> q,qd;
	btVector3 root{0,0,0},rootV{0,0,0},tip{0,0,0},tipV{0,0,0};
	btVector3 a{0,0,0},b{0,0,0},va{0,0,0},vb{0,0,0},wa{0,0,0},wb{0,0,0};
	btQuaternion ra{0,0,0,1},rb{0,0,0,1};
	double normal=0,linkNormal=0,bridge=0,other=0,coupling=0;
	double tangent=0,torsion=0,acceleration=0,residual=0;
	double closure=0, loopGap=0, peerResidual=0;
	int anchors=0,reused=0;
	struct Sweep
	{
		double x=0, v=0, impulse=0;
		int hits=0;
	};
	Sweep probe[2];
	int points=0,linkPoints=0;
	int bulletJ=0,bulletC=0,rigid=0,extended=0,normalRows=0,frictionRows=0,twistRows=0;
	int jointSweeps=0,contactSweeps=0;
	int fallback=0,sweeps=0,positions=0,velocities=0,islands=0,treeRows=0;
};
typedef std::vector<Sample> Trace;
typedef bool (*Oracle)(const Spec&,Trace&);
bool run(const std::string& mode, Oracle oracle, const char* output, bool routesOnly=false);
}
#endif
