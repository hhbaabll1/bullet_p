#include "b3RobotSimulatorClientAPI_NoGUI.h"
#include <filesystem>
#include <fstream>
#include <iostream>
#include <iomanip>
#include <array>
#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <sstream>
#include <vector>
namespace fs=std::filesystem;
static const char* stateHeader="time_s,wrist_x,wrist_y,wrist_z,wrist_qx,wrist_qy,wrist_qz,wrist_qw,cube_x,cube_y,cube_z,cube_qx,cube_qy,cube_qz,cube_qw\n";
static std::array<double,14> readState(b3RobotSimulatorClientAPI_NoGUI& sim,int robot,int cube,const btTransform* comFromTracker=nullptr){
 b3LinkState link;btVector3 p;btQuaternion q;
 if(!sim.getLinkState(robot,6,0,1,&link)||!sim.getBasePositionAndOrientation(cube,p,q))throw std::runtime_error("state read failed");
 std::array<double,14> values{};
 for(int k=0;k<3;k++){values[k]=link.m_worldPosition[k];values[7+k]=p[k];}
 for(int k=0;k<4;k++){values[3+k]=link.m_worldOrientation[k];values[10+k]=q[k];}
 if(comFromTracker){btTransform frame(btQuaternion(values[3],values[4],values[5],values[6]),btVector3(values[0],values[1],values[2]));frame=frame*(*comFromTracker);for(int k=0;k<3;k++)values[k]=frame.getOrigin()[k];for(int k=0;k<4;k++)values[3+k]=frame.getRotation()[k];}
 return values;
}
static void writeState(std::ostream& out,double t,const std::array<double,14>& state){
 out<<std::setprecision(17)<<t;for(double x:state)out<<","<<x;out<<"\n";
}
#include "aligned_initialization.h"
int main(int argc,char**argv){try{
 if(argc<4||argc>5)throw std::runtime_error("usage: test_kinova ROOT Single|Double|Cube legacy|velocity|pd|aligned|aligned_initial_only [repeat:1..20]");
 fs::path root=fs::absolute(argv[1]);std::string exp=argv[2],mode=argv[3];
 if(exp!="Single"&&exp!="Double"&&exp!="Cube")throw std::runtime_error("unknown experiment");
 const bool aligned=mode=="aligned"||mode=="aligned_initial_only";
 if(mode!="legacy"&&mode!="velocity"&&mode!="pd"&&!aligned)throw std::runtime_error("unknown mode");
 if(aligned&&exp!="Cube")throw std::runtime_error("aligned protocol is specific to Experiment3");
 AlignedInitialization initialization;btTransform mount;int delaySteps=0;
 if(aligned){int repeat=argc==5?std::stoi(argv[4]):1;if(repeat<1||repeat>20)throw std::runtime_error("repeat outside 1..20");initialization.load(root,repeat);mount=initialization.comFromTrackerTransform();if(mode=="aligned")delaySteps=std::lround(initialization.motionOnset/.01);}
 const bool pd=mode=="pd",legacy=mode=="legacy"; const double dt=pd?0.0001:0.01;const int period=pd?500:5;
 const int controls=legacy?7:6;
 const int steps=std::lround((exp=="Single"?6.:20.)/dt);
 fs::path out=root/"results"/(exp+"_"+mode);if(aligned){std::ostringstream trial;trial<<"repeat_"<<std::setw(2)<<std::setfill('0')<<initialization.repeat;out/=trial.str();}fs::create_directories(out);
 fs::remove(out/"run_config.json"); // A failed rerun must not retain a completion marker.
 b3RobotSimulatorClientAPI_NoGUI sim;if(!sim.connect(eCONNECT_DIRECT))throw std::runtime_error("connect failed");
 sim.resetSimulation();sim.setGravity(btVector3(0,0,-9.8));sim.setTimeStep(dt);
 b3RobotSimulatorLoadUrdfFileArgs pa;int plane=sim.loadURDF((root/"../../data/plane.urdf").lexically_normal().string(),pa);
 b3RobotSimulatorLoadUrdfFileArgs ra;ra.m_startPosition=btVector3(0,0,0.055);ra.m_forceOverrideFixedBase=true;
 int robot=sim.loadURDF((root/(legacy?"historical/kinova_description/urdf/m1n6s300.urdf":"upstream/Software/kinova_description/urdf/m1n6s300.urdf")).string(),ra);
 if(plane<0||robot<0)throw std::runtime_error("URDF loading failed");
 if(aligned)initialization.setAndVerifyJoints(sim,robot);
 std::ofstream topology(out/"topology.txt");
 for(int j=0;j<sim.getNumJoints(robot);j++){b3JointInfo info;sim.getJointInfo(robot,j,&info);topology<<j<<" "<<info.m_jointName<<" "<<info.m_linkName<<" "<<info.m_jointType<<"\n";
  if(pd){b3RobotSimulatorChangeDynamicsArgs d;d.m_linearDamping=0;d.m_angularDamping=0;sim.changeDynamics(robot,j,d);b3RobotSimulatorJointMotorArgs a(CONTROL_MODE_POSITION_VELOCITY_PD);a.m_maxTorqueValue=(j<6?0:2000);a.m_targetPosition=0;sim.setJointMotorControl(robot,j,a);}
 }
 // Preserve the otherwise unused createMultiBody(0,0) in kinova_pb.py.
 if(!pd){b3RobotSimulatorCreateMultiBodyArgs dummy;dummy.m_baseMass=0;dummy.m_baseCollisionShapeIndex=0;int id=sim.createMultiBody(dummy);topology<<"source_dummy_body "<<id<<"\n";}
 b3RobotSimulatorCreateCollisionShapeArgs shape;shape.m_halfExtents=btVector3(.0375,.0375,.0375);int cs=sim.createCollisionShape(GEOM_BOX,shape);
 b3RobotSimulatorCreateMultiBodyArgs body;body.m_baseMass=.0884;body.m_baseCollisionShapeIndex=cs;body.m_basePosition=btVector3(.5,0,.0375);
 if(aligned){const auto& p=initialization.cube;body.m_basePosition=btVector3(p[0],p[1],p[2]);body.m_baseOrientation=btQuaternion(p[3],p[4],p[5],p[6]);}
 int cube=sim.createMultiBody(body);
 if(cube<0)throw std::runtime_error("cube failed");
 if(aligned)initialization.audit(sim,robot,cube,out,delaySteps*.01);
 // Save the effective engine defaults, including geometry-derived inertia.
 std::ofstream dynamics(out/"dynamics.csv");
 dynamics<<"object,link,mass,inertia_x,inertia_y,inertia_z,lateral_friction,rolling_friction,spinning_friction,restitution,linear_damping,angular_damping,collision_margin\n"<<std::setprecision(17);
 auto dumpDynamics=[&](const char* name,int id){for(int link=-1;link<sim.getNumJoints(id);link++){b3DynamicsInfo d{};if(!sim.getDynamicsInfo(id,link,&d))throw std::runtime_error("dynamics read failed");dynamics<<name<<","<<link<<","<<d.m_mass;for(double x:d.m_localInertialDiagonal)dynamics<<","<<x;dynamics<<","<<d.m_lateralFrictionCoeff<<","<<d.m_rollingFrictionCoeff<<","<<d.m_spinningFrictionCoeff<<","<<d.m_restitution<<","<<d.m_linearDamping<<","<<d.m_angularDamping<<","<<d.m_collisionMargin<<"\n";}};
 dumpDynamics("plane",plane);dumpDynamics("robot",robot);dumpDynamics("cube",cube);
 b3RobotSimulatorSetPhysicsEngineParameters engine;
 if(!sim.getPhysicsEngineParameters(engine))throw std::runtime_error("engine parameters read failed");
 std::ofstream defaults(out/"engine_parameters.json");defaults<<std::setprecision(17)
  <<"{\n  \"bullet_version\": "<<BT_BULLET_VERSION<<",\n  \"precision\": \"double\",\n  \"dt\": "<<engine.m_deltaTime
  <<",\n  \"solver_iterations\": "<<engine.m_numSolverIterations<<",\n  \"simulation_substeps\": "<<engine.m_numSimulationSubSteps
  <<",\n  \"split_impulse\": "<<engine.m_useSplitImpulse<<",\n  \"contact_erp\": "<<engine.m_defaultContactERP
  <<",\n  \"noncontact_erp\": "<<engine.m_defaultNonContactERP<<",\n  \"global_cfm\": "<<engine.m_defaultGlobalCFM
  <<",\n  \"cone_friction\": "<<engine.m_enableConeFriction<<",\n  \"solver_residual_threshold\": "<<engine.m_solverResidualThreshold<<"\n}\n";
 std::ofstream traj(out/"trajectory.csv"),raw(out/"archive_format.csv"),joints(out/"joints.csv");
 std::ofstream comTrajectory,events;
 if(aligned){comTrajectory.open(out/"trajectory_com.csv");comTrajectory<<stateHeader;events.open(out/"control_events.csv");events<<"time_s,phase,target_joint2_deg,target_joint3_deg,target_joint4_deg\n";}
 traj<<stateHeader;
 joints<<"time_s";for(int j=0;j<controls;j++){int api=legacy?j:j+2;joints<<",q_api"<<api<<",dq_api"<<api<<",target_deg_api"<<api<<",target_velocity_api"<<api;}joints<<"\n";
 traj<<std::setprecision(17);raw<<std::setprecision(17);joints<<std::setprecision(17);
 std::array<double,9> target{},v{};double kv[]={10,40,10,4,4,2};
 for(int i=0;i<steps;i++){
  const int controlStep=i-delaySteps;
  bool changed=controlStep==0||(exp=="Double"&&(controlStep==steps/4||controlStep==steps/2||controlStep==3*steps/4))||(exp=="Cube"&&(controlStep==steps*4/10||controlStep==steps*7/10));
  if(exp=="Single"&&controlStep==0)target[1]=-100;
  if(exp=="Double"){if(controlStep==0){target[1]=-90;target[4]=-90;}else if(controlStep==steps/2){target[1]=-90;target[4]=90;}else if(controlStep==steps/4||controlStep==3*steps/4){target[1]=target[4]=0;}}
  if(exp=="Cube"){if(controlStep==0){target[1]=30;target[2]=120;target[3]=90;}else if(controlStep==steps*4/10){target[1]=-60;target[2]=65;target[3]=90;}else if(controlStep==steps*7/10){target[1]=-67;target[2]=30;target[3]=90;}}
  // The historical Rotations.py rotates the PID OBJECT list at EACH target
  // change, not merely once. Retain this behavior when auditing the archive.
  if(legacy&&changed)std::rotate(target.begin(),target.end()-2,target.end());
  if(aligned&&changed)events<<std::setprecision(17)<<i*dt<<","<<(controlStep==0?1:controlStep==steps*4/10?2:3)<<","<<target[1]<<","<<target[2]<<","<<target[3]<<"\n";
  const bool controlTick=aligned?(i==0||(controlStep>=0&&controlStep%period==0)):i%period==0;
  if(controlTick){
   for(int j=0;j<controls;j++){int api=legacy?j:j+2;b3JointSensorState s;if(!sim.getJointState(robot,api,&s))throw std::runtime_error("joint read failed");
    // Exact PID.py calculation: kp=.1, sample_time=.01, output clipped in deg/s.
    v[j]=std::clamp((target[j]-s.m_jointPosition*180/M_PI)*10.,-30.,30.)/57.295779578552;
    if(aligned&&controlStep<0)v[j]=0; // Native velocity motors hold until inferred onset.
    if(!pd){b3RobotSimulatorJointMotorArgs a(CONTROL_MODE_VELOCITY);a.m_targetVelocity=v[j];a.m_maxTorqueValue=legacy?2000:10;a.m_kd=1;sim.setJointMotorControl(robot,api,a);}
   }
  }
  if(i%period==0){
   joints<<i*dt;
   for(int j=0;j<controls;j++){int api=legacy?j:j+2;b3JointSensorState s;if(!sim.getJointState(robot,api,&s))throw std::runtime_error("joint read failed");joints<<","<<s.m_jointPosition<<","<<s.m_jointVelocity<<","<<target[j]<<","<<v[j];}joints<<"\n";
   auto state=readState(sim,robot,cube,aligned?&mount:nullptr);writeState(traj,i*dt,state);
   if(aligned)writeState(comTrajectory,i*dt,readState(sim,robot,cube));
   for(size_t k=0;k<state.size();k++){if(k)raw<<" ";raw<<state[k];}raw<<"\n";
  }
  // The C++ array wrapper does not implement CONTROL_MODE_PD. Its single-joint
  // wrapper does, submitting the same native PD plugin commands as PyBullet.
  if(pd)for(int j=0;j<6;j++){b3RobotSimulatorJointMotorArgs a(CONTROL_MODE_PD);a.m_targetPosition=0;a.m_targetVelocity=v[j];a.m_kp=0;a.m_kd=kv[j];a.m_maxTorqueValue=2000;sim.setJointMotorControl(robot,j+2,a);}
  sim.stepSimulation();
 }
 std::ofstream finalState(out/"final_state.csv");finalState<<stateHeader;writeState(finalState,steps*dt,readState(sim,robot,cube,aligned?&mount:nullptr));
 std::ofstream completed(out/"run_config.json");completed<<"{\"completed\":true,\"experiment\":\""<<exp<<"\",\"mode\":\""<<mode<<"\",\"steps\":"<<steps<<",\"dt\":"<<dt<<",\"logging_interval_s\":0.05,\"logging_phase\":\"before_step\",\"wrist_api_link_index\":6,\"native_bullet_only\":true}\n";
 sim.disconnect();std::cout<<exp<<" "<<mode<<" steps="<<steps<<" output="<<out<<"\n";return 0;
}catch(const std::exception&e){std::cerr<<e.what()<<"\n";return 1;}}
