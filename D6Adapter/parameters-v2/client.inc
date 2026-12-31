D6Status parameters(H w,uint64_t id,const D6DescV1* p,uint32_t n,
                    D6UPreviewV2* out,uint32_t bytes,bool preview) noexcept {
    if(!p || (preview && !out))return D6_INVALID;
    if(n!=sizeof(*p) || (preview && bytes!=sizeof(*out)))return D6_BUFFER_SIZE;
    Command cmd{};cmd.id=id;cmd.op=preview?PreviewParameters:SetParameters;
    static_assert(sizeof(*p)<=sizeof(cmd.bytes),"D6 descriptor packet");
    std::memcpy(cmd.bytes,p,n);
    return withWorld(w,[&](Channel& c){return c.call(cmd,out,bytes);});
}
D6Status previewParameters(H w,uint64_t id,const D6DescV1* p,uint32_t n,D6UPreviewV2* out,uint32_t bytes) {
    return parameters(w,id,p,n,out,bytes,true);
}
D6Status setParameters(H w,uint64_t id,const D6DescV1* p,uint32_t n) {
    return parameters(w,id,p,n,nullptr,0,false);
}
