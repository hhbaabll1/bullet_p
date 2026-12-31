        if(live){
            auto& xout=live->e;
            if(live->passes++){
                xout.split_called=1;xout.split_ok=ok;
                if(opt.backend==D6H_NEWTON){
                    auto& s=newton.getStatistics();
                    xout.split_status=s.m_lastStatus;xout.split_linear_status=s.m_lastLinearStatus;
                    xout.split_iterations=s.m_lastIterations;xout.split_residual_valid=s.m_lastResidualComputed;
                    xout.split_residual=p.newton_residual;xout.split_threshold=p.threshold;
                }else{
                    xout.split_residual_valid=1;xout.split_residual=projected.m_leastSquaresResidual;
                    xout.split_threshold=projected.m_leastSquaresResidualThreshold;
                }
            }else{
            if(opt.backend==D6H_NEWTON){
                const auto& s=newton.getStatistics();
                xout.newton_status=s.m_lastStatus;xout.linear_status=s.m_lastLinearStatus;
                xout.line_search=s.m_lastLineSearchIterations;xout.iterations=s.m_lastIterations;
                xout.accepted_step=s.m_lastAcceptedStepSize;
                xout.residual_valid=s.m_lastResidualComputed;xout.residual=p.newton_residual;
                xout.initial_residual=p.initial_residual;xout.threshold=p.threshold;
            }else{
                xout.pgs_residual=projected.m_leastSquaresResidual;
                xout.threshold=projected.m_leastSquaresResidualThreshold;
                xout.pgs_threshold_met=xout.pgs_residual<xout.threshold;
            }
#ifdef D6HF_TEST_ONLY
            // Test worker only. Route real backend exits through the source's
            // candidate guard. No selector in the shipping process.
            const int kind=opt.line_search_iterations-100-10*int(phase);
            if(journal.result.generation==1 && journal.substep==1 && !opt.custom_newton && x.rows()){
                if(kind==4)throw std::runtime_error("test backend aborted");
                if(kind==1){x[0]=9999;ok=false;}
                if(x.rows()<int(xout.full_rows)){
                    if(kind==2){x[0]=std::numeric_limits<float>::quiet_NaN();ok=true;}
                    if(kind==3)for(int i=0;i<x.rows();++i)if(hi[i]<1e10f){
                        x[i]=hi[i]+1;ok=true;break;
                    }
                }
            }
#endif
            xout.primary_ok=ok;
            // D6H retains the last call. Save the primary before the native
            // solver overwrites that view with its optional split solve.
            if(xout.split && opt.capture && ok && journal.data.size()<D6HF_RECORD_LIMIT &&
               m.n>0 && unsigned(m.n)<=journal.cellBudget/unsigned(m.n)/2){
                m.end(x);try{live->images[1]=m;}catch(const std::bad_alloc&){live->images[1]=Image{};}
            }
            }
        }
