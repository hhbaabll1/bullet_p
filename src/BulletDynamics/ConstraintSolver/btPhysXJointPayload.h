/* Bullet extension, distributed under the Bullet zlib license. */
#ifndef BT_PHYSX_JOINT_PAYLOAD_H
#define BT_PHYSX_JOINT_PAYLOAD_H

#include "btConstraintExtension.h"
#include <cstring>

namespace btPhysXJointPayload
{
inline void put(btAlignedObjectArray<unsigned char>& bytes, btScalar value)
{
    const double stored = double(value);
    uint64_t bits;
    std::memcpy(&bits, &stored, sizeof(bits));
    for (int i = 0; i < 8; ++i) bytes.push_back(static_cast<unsigned char>(bits >> (8*i)));
}

class Reader
{
    const btAlignedObjectArray<unsigned char>& m_bytes;
    int m_position;
    bool m_ok;
public:
    explicit Reader(const btAlignedObjectArray<unsigned char>& bytes)
        : m_bytes(bytes), m_position(0), m_ok(true) {}
    int byte()
    {
        if (m_position == m_bytes.size()) { m_ok = false; return 0; }
        return m_bytes[m_position++];
    }
    btScalar scalar()
    {
        uint64_t bits = 0;
        for (int i = 0; i < 8; ++i) bits |= uint64_t(byte()) << (8*i);
        double stored;
        std::memcpy(&stored, &bits, sizeof(stored));
        const btScalar value = btScalar(stored);
        if (!btConstraintScalarFinite(value)) m_ok = false;
        return value;
    }
    bool finished() const { return m_ok && m_position == m_bytes.size(); }
};
}
#endif
