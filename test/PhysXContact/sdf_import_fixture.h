#ifndef BT_TEST_SDF_IMPORT_FIXTURE_H
#define BT_TEST_SDF_IMPORT_FIXTURE_H
#include "geometry_fixture.h"
#include <algorithm>
#include <cmath>
#include <cstring>
#include <vector>

namespace
{
// A known field independent of the SDK mesh generator. Asymmetric dimensions,
// a different texture axis order and an adjustable level set expose re-cooking
// and incorrect indexing. The triangle mesh is always the same unit cube.
struct ImportField
{
	static constexpr unsigned width=16, height=20, depth=24;
	unsigned bits;
	std::vector<float> samples;
	std::vector<uint32_t> slots;
	std::vector<unsigned char> texture;

	static float distance(float x,float y,float z)
	{
		const float a=std::abs(x/8-1)-.5f,b=std::abs(y/8-1.25f)-.5f,c=std::abs(z/8-1.5f)-.5f;
		const float u=btMax(a,0.f),v=btMax(b,0.f),w=btMax(c,0.f);
		return std::sqrt(u*u+v*v+w*w)+btMin(0.f,btMax(a,btMax(b,c)));
	}

	explicit ImportField(const std::string& mode,float bias=.015625f)
		: bits(mode=="import_dense"?0:mode=="import_sparse8"?8:mode=="import_sparse16"?16:32)
	{
		if (!bits)
		{
			for (unsigned z=0; z<depth; ++z)
				for (unsigned y=0; y<height; ++y)
					for (unsigned x=0; x<width; ++x)
						samples.push_back(distance(x+.5f,y+.5f,z+.5f)+bias);
			return;
		}
		const bool coarse=mode=="import_coarse";
		for (unsigned z=0; z<=depth; z+=4)
			for (unsigned y=0; y<=height; y+=4)
				for (unsigned x=0; x<=width; x+=4)
					samples.push_back(distance(float(x),float(y),float(z))+(coarse?bias:0));
		if (!coarse) texture.resize(30*25*20*(bits/8));
		for (unsigned z=0; z<6; ++z)
			for (unsigned y=0; y<5; ++y)
				for (unsigned x=0; x<4; ++x)
				{
					if (coarse || (x==0 && y==0 && z==0))
					{
						slots.push_back(UINT32_MAX);
						continue;
					}
					slots.push_back(z | (y<<10) | (x<<20));
					for (unsigned k=0; k<=4; ++k)
						for (unsigned j=0; j<=4; ++j)
							for (unsigned i=0; i<=4; ++i)
							{
								const float f=distance(float(4*x+i),float(4*y+j),float(4*z+k))+bias;
								const unsigned p=5*z+i+30*(5*y+j+25*(5*x+k));
								if (bits==32) std::memcpy(&texture[4*p],&f,4);
								else if (bits==16)
								{
									const uint16_t q=uint16_t((f+1)*21845+.5f);
									std::memcpy(&texture[2*p],&q,2);
								}
								else texture[p]=uint8_t((f+1)*85+.5f);
							}
				}
	}

	btPhysXSdfData data() const
	{
		btPhysXSdfData d;
		d.m_dims[0]=width; d.m_dims[1]=height; d.m_dims[2]=depth;
		d.m_meshLower=btVector3(-1,-1.25,-1.5);
		d.m_sdf={samples.data(),samples.size()*sizeof(float)};
		if (bits) d.m_startSlots={slots.data(),slots.size()*sizeof(uint32_t)};
		if (!texture.empty())
		{
			d.m_subgridTextureBlocks[0]=6; d.m_subgridTextureBlocks[1]=5; d.m_subgridTextureBlocks[2]=4;
			d.m_subgrids={texture.data(),texture.size()};
			d.m_subgridsMinSdfValue=-1;
			d.m_subgridsMaxSdfValue=2;
		}
		return d;
	}

	btPhysXSdfSettings settings(const btPhysXSdfData& d) const
	{
		btPhysXSdfSettings s;
		s.m_spacing=btScalar(.125);
		s.m_subgridSize=bits?4:0;
		s.m_bitsPerPixel=bits?bits:16;
		s.m_preferProjection=!bits;
		s.m_precomputed=&d;
		return s;
	}
};

bool importField(Geometry& g,const std::string& mode,float bias=.015625f)
{
	ImportField field(mode,bias);
	const auto d=field.data();
	return g.buildSdf(cube,8,indices,36,field.settings(d));
}
}
#endif
