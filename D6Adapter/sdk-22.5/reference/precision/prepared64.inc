    double a[Capacity][Capacity]={},q[Capacity][Capacity]={},r[Capacity][Capacity]={};
    double norm=0,maxColumnNorm=0;
    for(int i=0;i<n;++i){
        double sum=0;
        for(int j=0;j<m;++j){a[i][j]=t.weights[j][i];sum+=std::fabs(a[i][j]);}
        norm=std::max(norm,sum);
    }
    for(int j=0;j<m;++j){
        double squared=0;
        for(int i=0;i<n;++i)squared+=a[i][j]*a[i][j];
        maxColumnNorm=std::max(maxColumnNorm,std::sqrt(squared));
    }
    const double rankFloor=64.*std::max(1,n)*std::numeric_limits<double>::epsilon()*maxColumnNorm;
    for(int j=0;j<m;++j){
        double column[Capacity]={};
        for(int i=0;i<n;++i)column[i]=a[i][j];
        // Modified Gram-Schmidt with a second pass restores orthogonality
        // before the triangular solve and left-inverse condition estimate.
        for(int pass=0;pass<2;++pass)for(int k=0;k<j;++k){
            double projection=0;
            for(int i=0;i<n;++i)projection+=q[i][k]*column[i];
            r[k][j]+=projection;
            for(int i=0;i<n;++i)column[i]-=q[i][k]*projection;
        }
        double squared=0;
        for(int i=0;i<n;++i)squared+=column[i]*column[i];
        const double diagonal=std::sqrt(squared);
        if(diagonal==0)return D6_REUSE_SINGULAR_TRANSFORM;
        // This relative double-roundoff floor never hides a uniformly small,
        // well-conditioned transform behind an absolute coefficient epsilon.
        if(!std::isfinite(diagonal)||diagonal<=rankFloor)return D6_REUSE_ILL_CONDITIONED_TRANSFORM;
        r[j][j]=diagonal;
        for(int i=0;i<n;++i)q[i][j]=column[i]/diagonal;
    }

    // A+=R^-1 Q^T is a left inverse. Its rectangular infinity-norm product
    // reduces to the existing square condition estimate when m==n.
    double inverse[Capacity][Capacity]={};
    for(int i=0;i<n;++i)for(int j=m-1;j>=0;--j){
        double value=q[i][j];
        for(int k=j+1;k<m;++k)value-=r[j][k]*inverse[k][i];
        inverse[j][i]=value/r[j][j];
        if(!std::isfinite(inverse[j][i]))return D6_REUSE_ILL_CONDITIONED_TRANSFORM;
    }
    double inverseNorm=0;
    for(int j=0;j<m;++j){
        double sum=0;
        for(int i=0;i<n;++i)sum+=std::fabs(inverse[j][i]);
        inverseNorm=std::max(inverseNorm,sum);
    }
    const double condition=m?norm*inverseNorm:1;
    if(!std::isfinite(condition)||condition>256)return D6_REUSE_ILL_CONDITIONED_TRANSFORM;

