template<class T>D6Status readJournal(H h,Op op,uint64_t generation,uint32_t index,uint32_t space,
                                       uint32_t row,uint32_t col,T* out,uint32_t n){
    if(!out || space>D6HF_SPLIT)return D6_INVALID;
    if(n!=sizeof(T))return D6_BUFFER_SIZE;
    Command cmd{};cmd.op=op;cmd.id=generation;cmd.action=index;
    cmd.row=row;cmd.col=col;cmd.space=space;
    return withWorld(h,[&](Channel& c){return c.call(cmd,out,n);});
}
D6Status readOutcome(H w,D6HFOutcome* o,uint32_t n){
    return readJournal(w,Outcome,0,0,0,0,0,o,n);
}
D6Status readEvent(H w,uint64_t g,uint32_t e,D6HFEvent* o,uint32_t n){
    return readJournal(w,Event,g,e,0,0,0,o,n);
}
D6Status readRow(H w,uint64_t g,uint32_t e,uint32_t i,D6HFRow* o,uint32_t n){
    return readJournal(w,Row,g,e,0,i,0,o,n);
}
D6Status readCell(H w,uint64_t g,uint32_t e,uint32_t space,uint32_t i,uint32_t j,D6HCell* o,uint32_t n){
    return readJournal(w,MatrixCell,g,e,space,i,j,o,n);
}
