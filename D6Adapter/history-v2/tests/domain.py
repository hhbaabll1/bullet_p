"""Only add trace prints in a scratch copy. Preserve every original assertion."""
from pathlib import Path
import sys
src=Path(sys.argv[1]).read_text()
def insert(key,code):
    global src
    assert src.count(key)==1
    src=src.replace(key,code+key)
insert('        const bool ok=useNewton?newton.solveMLCP(',r'''        if(useNewton && A.rows()==20){
            for(int i=0;i<20;++i)for(int j=0;j<20;++j)
                std::printf("matrix,%u,%u,%d,%d,%.9g,%.9g,%.9g,%.9g,%.9g\n",
                  unsigned(gUseMatrixMultiply),stage,i,j,A(i,j),b[i],lo[i],hi[i],x[i]);
        }
''')
insert('        if(!ok){++failures;if(useNewton)',r'''        if(useNewton && A.rows()==20){
            const auto& info=newton.getStatistics();
            std::printf("status,%u,%u,%u,%d,%d,%.9g,%.9g,%.9g\n",unsigned(gUseMatrixMultiply),stage,
                        unsigned(ok),int(info.m_lastStatus),info.m_lastIterations,
                        info.m_lastInitialResidualNorm,info.m_lastResidualNorm,info.m_lastResidualThreshold);
        }
''')
insert('        require(w.fallbacks()==(mode==2?2:0)',r'''        if(mode==2)std::printf("fallback,%u,%d\n",unsigned(matrix),w.fallbacks());
''')
Path(sys.argv[2]).write_text(src)
