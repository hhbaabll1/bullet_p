"""Add observation to a build copy of the stock frozen driver. No new flags."""
from pathlib import Path
import sys
src=Path(sys.argv[1]).read_text()
key='            record(c,frame,0,a);'
if src.count(key)!=1:raise RuntimeError('reference source drift')
inject=r'''            for(int k=0;k<count;++k){
                const auto& z=joint.diagnostics[k];
                std::fprintf(stderr,"%s,%d,%d,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g\n",
                    c.name,frame,k,double(z.positionRhs),double(z.velocityRhs),
                    double(z.positionImpulse),double(z.velocityImpulse),double(z.lower),double(z.upper));
            }
'''
Path(sys.argv[2]).write_text(src.replace(key,inject+key))
