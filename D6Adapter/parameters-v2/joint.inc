    D6UPreviewV2 previewParameters(const D6DescV1& rawDesc) {
        if(config.kind!=D6O_D6)throw std::invalid_argument("expected D6 joint");
        auto normalized=rawDesc;
        if(!d6b::setter(normalized))throw std::invalid_argument("invalid D6 pose");
        const auto p=mapDrive(normalized);
        auto& d=static_cast<Drive&>(raw());
        auto pose=[](const btRigidBody& body) {
            const auto x=physxbridge::toPhysX(body.getCenterOfMassTransform());
            if(!x.isValid())throw std::runtime_error("invalid D6 endpoint");
            return x.getNormalized();
        };
        const auto a=pose(d.getRigidBodyA()), b=pose(d.getRigidBodyB());
        physxbridge::D6DriveRows proposed{};
        if(!physxbridge::prepareD6Drive(p,a,b,proposed))
            throw std::invalid_argument("invalid D6 parameters");
        D6UPreviewV2 v{};
        v.version=D6X_ABI_V2;v.size=sizeof v;v.id=config.id;v.revision=d.getParameterRevision();
        v.input.version=D6PREP_ABI_V1;v.input.size=sizeof v.input;v.input.desc=normalized;
        v.input.body[0]={vec(a.p),quat(a.q)};v.input.body[1]={vec(b.p),quat(b.q)};
        v.locked=proposed.locked;v.limited=proposed.limited;v.driving=proposed.driving;
        v.count=uint32_t(proposed.count);
        if(v.count>D6PREP_MAX_ROWS)throw std::runtime_error("original row capacity exceeded");
        for(int i=0;i<proposed.count;++i)v.rows[i]=row(proposed,i);
        return v;
    }

    void setParameters(const D6DescV1& rawDesc) {
        if(config.kind!=D6O_D6)throw std::invalid_argument("expected D6 joint");
        // The original setter validates using live poses before its first write.
        // Passing the raw value here is essential, even if isUnit() is true.
        static_cast<Drive&>(raw()).setParameters(mapDrive(rawDesc));
        config.desc=rawDesc;
    }
