    double a[Capacity][Capacity]={},inverse[Capacity][Capacity]={},norm=0;
    for(int i=0;i<n;++i){double sum=0;for(int j=0;j<n;++j){a[i][j]=t.weights[j][i];sum+=std::fabs(a[i][j]);}norm=std::max(norm,sum);inverse[i][i]=1;}
    // Gauss-Jordan with partial pivoting. Small but nonsingular pivots are not
    // hidden behind an arbitrary absolute epsilon; condition admission follows.
    for(int k=0;k<n;++k){int pivot=k;for(int i=k+1;i<n;++i)if(std::fabs(a[i][k])>std::fabs(a[pivot][k]))pivot=i;
        if(a[pivot][k]==0)return D6_REUSE_SINGULAR_TRANSFORM;
        for(int j=0;j<n;++j){std::swap(a[k][j],a[pivot][j]);std::swap(inverse[k][j],inverse[pivot][j]);}
        const double diagonal=a[k][k];for(int j=0;j<n;++j){a[k][j]/=diagonal;inverse[k][j]/=diagonal;}
        for(int i=0;i<n;++i)if(i!=k){const double factor=a[i][k];for(int j=0;j<n;++j){a[i][j]-=factor*a[k][j];inverse[i][j]-=factor*inverse[k][j];}}
    }
    double inverseNorm=0;for(int i=0;i<n;++i){double sum=0;for(int j=0;j<n;++j){if(!std::isfinite(inverse[i][j]))return D6_REUSE_ILL_CONDITIONED_TRANSFORM;sum+=std::fabs(inverse[i][j]);}inverseNorm=std::max(inverseNorm,sum);}
    const double condition=n?norm*inverseNorm:1;
    if(!std::isfinite(condition)||condition>256)return D6_REUSE_ILL_CONDITIONED_TRANSFORM;
