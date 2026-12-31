#pragma once
#include <d6adapter/prep.h>
// PhysX types remain entirely inside orientation.cpp.
namespace d6b {
bool setter(D6DescV1&) noexcept;
bool body(D6Quat& raw,const D6Quat* previous) noexcept;
bool seed(D6Quat& candidate,D6Quat pose) noexcept;
}
