        // Independent of PATCH torsion radius. Build once for each normal,
        // never once per anchor. The spin gate also applies with a zero cap.
        if (d6pair && d6pair->roll>0 && !(first.m_material.m_flags & BT_PHYSX_CONTACT_DISABLE_FRICTION))
        {
            auto& info=d6s::active->info;
            btVector3 dir[3];dir[0]=normal;
            btPlaneSpace1(normal,dir[1],dir[2]);
            bool keep[3]={true,true,true};
            for(int k=1;k<3;++k){
                dir[k].normalize();
                d6pair->transform(dir[k],btCollisionObject::CF_ANISOTROPIC_ROLLING_FRICTION);
                if(!d6s::valid(dir[k]) || !std::isfinite(dir[k].length2()))d6s::reject(D6S_OVERFLOW);
                keep[k]=dir[k].length()>0.001;
            }
            for(int i=patch.m_firstNormal;i<patch.m_firstNormal+patch.m_normalCount;++i)
                for(int k=0;k<3;++k){
                    if(!keep[k]){++info.omitted_axes;continue;}
                    const btVector3& axis=dir[k];
                    Jacobian j;
                    const auto status=next.prepareJacobian(j,btVector3(0,0,0),axis,axis,0,true);
                    if(!status.isOk() || !(j.m_inverseResponse>0))d6s::reject(D6S_RESPONSE);
                    btScalar target=0;
                    for(int e=0;e<2;++e)
                        if(input.m_endpoints[e].m_type==BT_PHYSX_CONTACT_KINEMATIC)
                            target+=(e==0?-1:1)*axis.dot(initial[e].m_angularVelocity);
                    if(!btConstraintScalarFinite(target))d6s::reject(D6S_OVERFLOW);
                    d6pair->rows.push_back({i,{j.m_scaledCross[0],j.m_scaledCross[1]},
                        j.m_inverseResponse,target,k?d6pair->roll:d6pair->spin,0,k==0});
                    if(k)++info.roll_rows;else ++info.spin_rows;
                }
        }
