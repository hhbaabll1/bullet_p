/* Portable constraint archive primitives. Bullet zlib license. */
#ifndef BT_CONSTRAINT_BINARY_H
#define BT_CONSTRAINT_BINARY_H

#include "btConstraintExtension.h"
#include <cmath>
#include <cstring>
#include <limits>

namespace btConstraintBinary
{
struct Writer
{
	btAlignedObjectArray<unsigned char>& m_bytes;
	explicit Writer(btAlignedObjectArray<unsigned char>& bytes) : m_bytes(bytes) {}
	void u64(uint64_t value)
	{
		for (int i = 0; i < 8; ++i)
		{
			m_bytes.push_back(static_cast<unsigned char>(value & 255));
			value >>= 8;
		}
	}
	void scalar(btScalar value)
	{
		static_assert(sizeof(double) == 8 && std::numeric_limits<double>::is_iec559, "archives require IEEE binary64");
		const double stored = static_cast<double>(value);
		uint64_t bits;
		std::memcpy(&bits, &stored, sizeof(bits));
		u64(bits);
	}
	void flag(bool value) { u64(value ? 1 : 0); }
	void vector(const btVector3& value)
	{
		for (int i = 0; i < 3; ++i) scalar(value[i]);
	}
	void transform(const btTransform& value)
	{
		vector(value.getOrigin());
		for (int i = 0; i < 3; ++i) vector(value.getBasis()[i]);
	}
};

struct Reader
{
	const unsigned char* m_bytes;
	int m_size, m_offset;
	bool m_ok;
	Reader(const unsigned char* bytes, int size) : m_bytes(bytes), m_size(size), m_offset(0), m_ok(bytes != 0 && size >= 0) {}
	uint64_t u64()
	{
		if (!m_ok || m_size - m_offset < 8)
		{
			m_ok = false;
			return 0;
		}
		uint64_t value = 0;
		for (int i = 0; i < 8; ++i) value |= uint64_t(m_bytes[m_offset++]) << (8 * i);
		return value;
	}
	btScalar scalar()
	{
		const uint64_t bits = u64();
		double value;
		std::memcpy(&value, &bits, sizeof(value));
		if (!std::isfinite(value) || std::fabs(value) > double(std::numeric_limits<btScalar>::max()))
		{
			m_ok = false;
			return 0;
		}
		return static_cast<btScalar>(value);
	}
	int count(int max)
	{
		const uint64_t value = u64();
		if (value > uint64_t(max))
		{
			m_ok = false;
			return 0;
		}
		return int(value);
	}
	bool flag()
	{
		const uint64_t value = u64();
		if (value > 1) m_ok = false;
		return value == 1;
	}
	unsigned int enumeration(unsigned int max = 0xffff)
	{
		const uint64_t value = u64();
		if (value > max)
		{
			m_ok = false;
			return 0;
		}
		return static_cast<unsigned int>(value);
	}
	btVector3 vector()
	{
		btVector3 value(0, 0, 0);
		for (int i = 0; i < 3; ++i) value[i] = scalar();
		return value;
	}
	btTransform transform()
	{
		const btVector3 origin = vector();
		btMatrix3x3 basis;
		for (int i = 0; i < 3; ++i) basis[i] = vector();
		return btTransform(basis, origin);
	}
	bool finished() const { return m_ok && m_offset == m_size; }
};
}

#endif
