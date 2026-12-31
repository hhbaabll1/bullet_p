#pragma once
#include <d6adapter/prep.h>
namespace d6t {
// No SDK type enters the host ABI. The function receives the pre-integration
// offset and active order, never the source row totals or COM feedback.
bool evaluate(const D6BatchV1&,D6Vec3,const float*,float,float,float,
              D6Vec3& linear,D6Vec3& angular,bool& broken);
}
