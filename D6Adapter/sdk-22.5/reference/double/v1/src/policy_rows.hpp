#pragma once
#include <d6adapter/advanced.h>
#include "PhysXPreprocess.h"

namespace policy {
bool unpack(const D6PolicyPlanV1&,physxbridge::D6DriveRows&,physxbridge::D6DriveRows&,
            physxbridge::D6RowTransform&);
}
D6ReuseApiV1 reuseApi() noexcept;
