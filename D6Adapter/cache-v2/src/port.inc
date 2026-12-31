// Indexed in actual prepared order. The owner supplies an optional bounded
// total. SI/TGS continue to apply that total via the existing batch machinery.
struct btCachePort {
    typedef bool (*Supply)(void*,int,btScalar&);
    Supply supply=nullptr;
    void* state=nullptr;
    unsigned slot=0,positions=0,velocities=0;
    bool mixed=false,cpu=false,native=false,groupScaled=false,single=false;
};
class btPhysXTgsDynamicsWorld;
bool btCacheHooksActive(const btPhysXTgsDynamicsWorld* w);
unsigned btCacheVersion();
