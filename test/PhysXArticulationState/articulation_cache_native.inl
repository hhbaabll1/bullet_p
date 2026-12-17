// Included by the pinned CPU oracle only. Both link and DOF orders can differ.
struct CacheComparison
{
	double maximum = 0, scaled = 0, actual = 0, expected = 0;
	int worst = -1, samples = 0;
	void add(double a, double b)
	{
		const double e = std::isfinite(a-b) ? std::abs(a-b) : std::numeric_limits<double>::infinity();
		maximum = std::max(maximum,e);
		if (e/(1+std::abs(b))>scaled || !std::isfinite(e))
		{
			scaled=e/(1+std::abs(b));
			actual=a; expected=b; worst=samples;
		}
		++samples;
	}
	void add(const btVector3& a, const PxVec3& b)
	{
		for (int k=0; k<3; ++k) add(a[k],b[k]);
	}
};

bool cacheOracle(const std::string& rawScenario)
{
	using namespace ArticulationStateFixture;
	const bool change = rawScenario.compare(0,5,"mass_")==0;
	const std::string scenario = change ? rawScenario.substr(5) : rawScenario;
	const auto split = scenario.find('_');
	const std::string fixture = scenario.substr(0,split), mode = scenario.substr(split+1);
	const bool fixed = fixture[0]=='f', angular = fixture[1]=='r', simple = fixture[1]=='s';
	const auto definitions = simple ? slider(2) : angular ? rotationalBranch() : freeBranch();
	auto initial = angular ? rotationalState(!fixed,2) : state(simple ? 1 : 3,!fixed,2);
	btPhysXArticulation tree;
	CHECK(tree.initialize(903,fixed,definitions,&initial).isOk());
	const int d = tree.getDofCount(), n = tree.getLinkCount(), base = fixed ? 0 : 6, cols = d+base;
	btPhysXArticulationTgsInput input;
	input.m_gravity = btVector3(.3,-9.8,.7);
	input.m_enableSolverResidualReporting = true;
	input.m_externalForcesEveryPositionIteration = mode=="substeps";
	input.m_positionIterations = mode=="residual" ? 1 : 4;
	input.m_velocityIterations = 2;
	for (int i=0; i<d; ++i) input.m_armature.push_back(btScalar(.15+.05*i));
	if (mode=="residual" || mode=="targets")
	{
		btPhysXArticulationJointParameters p;
		p.m_frictionCoefficient = 0;
		auto& axis = p.m_axes[BT_CONSTRAINT_X];
		axis.m_driveType = BT_PHYSX_ART_DRIVE_FORCE;
		axis.m_stiffness = 73; axis.m_damping = 4; axis.m_maxForce = 100;
		axis.m_targetPosition = btScalar(.73);
		CHECK(tree.setJointParameters(1,p).isOk());
	}
	Sdk sdk;
	std::vector<PxArticulationLink*> links;
	CHECK(setupTree(sdk,tree,definitions,links,&input,false,true));
	auto& px = *sdk.m_tree;
	auto& ref = *sdk.m_cache;
	if (change)
	{
		ArticulationHybridFixture::Scene scene;
		auto& w = scene.m_world;
		CHECK(w.addArticulation(tree,input).isOk());
		Errors errors;
		for (int i=0; i<n; ++i)
		{
			const btScalar mass=btScalar(1.4+.32*i);
			const btVector3 inertia(.8+.1*i,1.1+.12*i,1.3+.14*i);
			const auto com=pose(btVector3(1,2,3),btScalar(.11*(i+1)),btVector3(.14-.04*i,.13*i,-.07));
			links[i]->setMass(float(mass));
			links[i]->setMassSpaceInertiaTensor(toPx(inertia));
			links[i]->setCMassLocalPose(toPx(com));
			px.updateKinematic(PxArticulationKinematicFlag::ePOSITION);
			CHECK(w.setArticulationLinkMassProperties(tree,i,mass,inertia,com).isOk());
			CHECK(compare(sdk,tree,links,errors));
		}
		CHECK(errors.report());
		CHECK(w.removeArticulation(tree).isOk());
	}
	px.commonInit();
	px.copyInternalStateToCache(ref,PxArticulationCacheFlag::eALL);
	btPhysXArticulationDynamics query;
	btPhysXArticulationCache c;
	CHECK(tree.createCache(c).isOk() && tree.copyInternalStateToCache(c).isOk());
	CHECK(query.commonInit(tree,input.m_gravity,input.m_armature).isOk());
	CacheComparison compare;
	auto slot = [&](int k){return int(nativeDofIndex(tree,k,links));};
	auto index = [&](int k){return k<base ? k : base+slot(k-base);};
	using Flag = btPhysXArticulationCacheFlag;
	using PxFlag = PxArticulationCacheFlag;
	if (mode=="mass" || mode=="reduced")
	{
		const bool legacy = mode=="reduced";
		if (legacy) { px.computeGeneralizedMassMatrix(ref); CHECK(query.computeGeneralizedMassMatrix(c).isOk()); }
		else { px.computeMassMatrix(ref); CHECK(query.computeMassMatrix(c).isOk()); }
		const int size = legacy ? d : cols;
		CHECK(c.m_massMatrixSize==size);
		for (int i=0;i<size;++i)
			for (int j=0;j<size;++j)
				compare.add(c.m_massMatrix[i*size+j],ref.massMatrix[(legacy?slot(i):index(i))*size+(legacy?slot(j):index(j))]);
	}
	else if (mode=="jacobian")
	{
		PxU32 rows=0, columns=0;
		px.computeDenseJacobian(ref,rows,columns);
		CHECK(query.computeDenseJacobian(c).isOk() && int(rows)==c.m_jacobianRows && int(columns)==c.m_jacobianCols);
		for (int i=int(fixed); i<n; ++i)
			for (int k=0; k<6; ++k)
				for (int j=0; j<cols; ++j)
					compare.add(c.m_denseJacobian[((i-int(fixed))*6+k)*cols+j],
						ref.denseJacobian[((links[i]->getLinkIndex()-int(fixed))*6+k)*cols+index(j)]);
	}
	else if (mode=="com")
	{
		for (int local=0; local<2; ++local)
		{
			btVector3 com;
			CHECK(query.computeArticulationCOM(com,local!=0).isOk());
			compare.add(com,px.computeArticulationCOM(local!=0));
		}
	}
	else if (mode=="gravity" || mode=="coriolis" || mode=="centroid")
	{
		if (mode!="coriolis")
		{
			px.computeMassMatrix(ref);
			px.computeGravityCompensation(ref);
			CHECK(query.computeGravityCompensation(c).isOk());
			for (int j=0;j<cols;++j) compare.add(c.m_gravityCompensationForce[j],ref.gravityCompensationForce[index(j)]);
		}
		if (mode!="gravity")
		{
			px.computeCoriolisCompensation(ref);
			CHECK(query.computeCoriolisCompensation(c).isOk());
			for (int j=0;j<cols;++j) compare.add(c.m_coriolisForce[j],ref.coriolisForce[index(j)]);
		}
		if (mode=="centroid")
		{
			px.computeCentroidalMomentumMatrix(ref);
			CHECK(query.computeCentroidalMomentumMatrix(c).isOk());
			for (int i=0;i<6;++i)
			{
				compare.add(c.m_centroidalMomentumBias[i],ref.centroidalMomentumBias[i]);
				for (int j=0;j<cols;++j)
					compare.add(c.m_centroidalMomentumMatrix[i*cols+j],ref.centroidalMomentumMatrix[i*cols+index(j)]);
			}
		}
	}
	else if (mode=="pack")
	{
		btAlignedObjectArray<btScalar> maximum,reduced;
		std::vector<PxReal> full((n-1)*6), packed(d);
		for (int i=1;i<n;++i)
			for (int k=0;k<6;++k)
			{
				float value=float(i*6+k+1);
				maximum.push_back(value);
				full[(links[i]->getLinkIndex()-1)*6+k]=value;
			}
		px.packJointData(full.data(),packed.data());
		CHECK(tree.packJointData(maximum,reduced).isOk());
		for (int i=0;i<d;++i) compare.add(reduced[i],packed[slot(i)]);
		px.unpackJointData(packed.data(),full.data());
		CHECK(tree.unpackJointData(reduced,maximum).isOk());
		for (int i=1;i<n;++i)
			for (int k=0;k<6;++k) compare.add(maximum[(i-1)*6+k],full[(links[i]->getLinkIndex()-1)*6+k]);
	}
	else if (mode=="legacyG" || mode=="legacyC" || mode=="external" || mode=="inverse" || mode=="forward")
	{
		for (int i=0;i<d;++i)
		{
			c.m_jointForce[i] = ref.jointForce[slot(i)] = float(1.5-.17*i);
			c.m_jointAcceleration[i] = ref.jointAcceleration[slot(i)] = float(-.6+.25*i);
		}
		if (mode=="external")
		{
			for (int i=0;i<n;++i)
			{
				auto& load = c.m_externalForces[i];
				load.setLinear(btVector3(1+.27*i,-.3*i,.2));
				load.setAngular(btVector3(.13*i,.5,-.7));
				auto& ext = ref.externalForces[links[i]->getLinkIndex()];
				ext.force = toPx(load.getLinear()); ext.torque = toPx(load.getAngular());
			}
			px.computeGeneralizedExternalForce(ref);
			CHECK(query.computeGeneralizedExternalForce(c).isOk());
		}
		if (mode=="inverse") { px.computeJointForce(ref); CHECK(query.computeJointForce(c).isOk()); }
		if (mode=="forward") { px.computeJointAcceleration(ref); CHECK(query.computeJointAcceleration(c).isOk()); }
		if (mode=="legacyG") { px.computeGeneralizedGravityForce(ref); CHECK(query.computeGeneralizedGravityForce(c).isOk()); }
		if (mode=="legacyC") { px.computeCoriolisAndCentrifugalForce(ref); CHECK(query.computeCoriolisAndCentrifugalForce(c).isOk()); }
		for (int j=0;j<d;++j)
			if (mode=="forward") compare.add(c.m_jointAcceleration[j],ref.jointAcceleration[slot(j)]);
			else compare.add(c.m_jointForce[j],ref.jointForce[slot(j)]);
	}
	else if (mode=="state" || mode=="incoming" || mode=="accel" || mode=="loads" ||
		mode=="targets" || mode=="residual" || mode=="substeps")
	{
		if (mode=="state")
		{
			c.m_jointPosition[0] = ref.jointPosition[slot(0)] = .27f;
			c.m_jointVelocity[0] = ref.jointVelocity[slot(0)] = -.39f;
			c.m_rootLinkData.m_transform.getOrigin() += btVector3(.1,-.2,.5);
			ref.rootLinkData->transform = toPx(c.m_rootLinkData.m_transform);
			px.applyCache(ref,PxFlag::ePOSITION|PxFlag::eVELOCITY|PxFlag::eROOT_TRANSFORM);
			CHECK(tree.applyCache(c,Flag::ePOSITION|Flag::eVELOCITY|Flag::eROOT_TRANSFORM).isOk());
		}
		else if (mode=="targets")
		{
			c.m_jointTargetPositions[0] = ref.jointTargetPositions[0] = -.4f;
			c.m_jointTargetVelocities[0] = ref.jointTargetVelocities[0] = .3f;
			px.applyCache(ref,PxFlag::eJOINT_TARGET_POSITIONS|PxFlag::eJOINT_TARGET_VELOCITIES);
			CHECK(tree.applyCache(c,Flag::eJOINT_TARGET_POSITIONS|Flag::eJOINT_TARGET_VELOCITIES).isOk());
		}
		else
		{
			for (int i=0;i<d;++i) c.m_jointForce[i] = ref.jointForce[slot(i)] = float(2.5-.09*i);
			for (int i=0;i<n;++i)
			{
				c.m_linkForce[i] = btVector3(.2*i,.45,-.37);
				c.m_linkTorque[i] = btVector3(.12,-.11*i,.41);
				ref.linkForce[links[i]->getLinkIndex()] = toPx(c.m_linkForce[i]);
				ref.linkTorque[links[i]->getLinkIndex()] = toPx(c.m_linkTorque[i]);
			}
			px.applyCache(ref,PxFlag::eFORCE|PxFlag::eLINK_FORCE|PxFlag::eLINK_TORQUE);
			CHECK(tree.applyCache(c,Flag::eFORCE|Flag::eLINK_FORCE|Flag::eLINK_TORQUE).isOk());
		}
		const float dt=1.f/120;
		btPhysXArticulationTgs solver;
		for (int step=0;step<(mode=="loads"?3:1);++step)
		{
			if (mode!="state")
			{
				sdk.m_scene->simulate(dt);
				CHECK(sdk.m_scene->fetchResults(true));
				CHECK(solver.step(tree,dt,input).isOk());
			}
			px.copyInternalStateToCache(ref,PxFlag::eALL|PxFlag::eLINK_INCOMING_JOINT_FORCE|PxFlag::eFORCE|
				PxFlag::eJOINT_TARGET_POSITIONS|PxFlag::eJOINT_TARGET_VELOCITIES);
			CHECK(tree.copyInternalStateToCache(c,Flag::eALL|Flag::eLINK_INCOMING_JOINT_FORCE|Flag::eFORCE|
				Flag::eJOINT_TARGET_POSITIONS|Flag::eJOINT_TARGET_VELOCITIES).isOk());
			for (int i=0;i<d;++i)
			{
				compare.add(c.m_jointVelocity[i],ref.jointVelocity[slot(i)]);
				compare.add(c.m_jointPosition[i],ref.jointPosition[slot(i)]);
				if (mode=="accel" || mode=="substeps" || mode=="targets" || mode=="residual") compare.add(c.m_jointAcceleration[i],ref.jointAcceleration[slot(i)]);
				if (mode=="loads") compare.add(c.m_jointForce[i],ref.jointForce[slot(i)]);
				if (mode=="targets")
				{
					compare.add(c.m_jointTargetPositions[i],ref.jointTargetPositions[slot(i)]);
					compare.add(c.m_jointTargetVelocities[i],ref.jointTargetVelocities[slot(i)]);
				}
			}
			if (mode=="accel" || mode=="substeps" || mode=="targets" || mode=="residual")
			{
				compare.add(c.m_rootLinkData.m_worldLinAccel,ref.rootLinkData->worldLinAccel);
				compare.add(c.m_rootLinkData.m_worldAngAccel,ref.rootLinkData->worldAngAccel);
			}
			if (mode=="state") compare.add(c.m_rootLinkData.m_transform.getOrigin(),ref.rootLinkData->transform.p);
			for (int i=0;i<n;++i)
			{
				const auto k=links[i]->getLinkIndex();
				if (mode=="state" || mode=="loads")
				{
					compare.add(c.m_linkVelocity[i].getLinear(),ref.linkVelocity[k].linear);
					compare.add(c.m_linkVelocity[i].getAngular(),ref.linkVelocity[k].angular);
				}
				if (mode=="accel" || mode=="substeps" || mode=="targets" || mode=="residual")
				{
					compare.add(c.m_linkAcceleration[i].getLinear(),ref.linkAcceleration[k].linear);
					compare.add(c.m_linkAcceleration[i].getAngular(),ref.linkAcceleration[k].angular);
				}
				if (mode=="incoming" || mode=="targets" || mode=="residual" || mode=="substeps")
				{
					compare.add(c.m_linkIncomingJointForce[i].getLinear(),ref.linkIncomingJointForce[k].force);
					compare.add(c.m_linkIncomingJointForce[i].getAngular(),ref.linkIncomingJointForce[k].torque);
				}
			}
			if (mode=="residual")
			{
				const auto a=tree.getSolverResidual();
				const auto b=px.getSolverResidual();
				CHECK(a.m_position.m_count>0 && b.positionIterationResidual.maxResidual>0);
				compare.add(a.m_position.rms(),b.positionIterationResidual.rmsResidual);
				compare.add(a.m_position.m_maxResidual,b.positionIterationResidual.maxResidual);
				compare.add(a.m_velocity.rms(),b.velocityIterationResidual.rmsResidual);
				compare.add(a.m_velocity.m_maxResidual,b.velocityIterationResidual.maxResidual);
			}
		}
	}
	else return false;
	std::cout<<"case="<<rawScenario<<" samples="<<compare.samples<<" max_abs="<<compare.maximum<<" max_scaled="<<compare.scaled
		<<" worst="<<compare.worst<<" project="<<compare.actual<<" sdk="<<compare.expected<<'\n';
	CHECK(compare.samples && compare.scaled < 1.e-4);
	return true;
}
