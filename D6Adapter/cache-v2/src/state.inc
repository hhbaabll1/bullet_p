    struct Cache {
        D6COptionsV2 options{};
        D6PApiV2 projection{};
        D6CReportV2 report{};
        D6PResultV2 snapshot{};
        uint64_t token=0,epoch=1,substep=0;
        D6ReuseResult reason=D6_REUSE_NO_HISTORY;
        uint32_t visited=0,signature=0,fpMode=0;
        int solverMode=0;
        btScalar lastDt=0;
        btVector3 mass[2],inertia[2];
        bool published=false,sampled=false,exhausted=false;
    };
    std::unique_ptr<Cache> common;
    void dropCache(D6ReuseResult reason);
    static bool supplyCache(void*,int,btScalar&);
    void finishCache(bool,btScalar);
    void beginCache(btPrepared1D& first);
