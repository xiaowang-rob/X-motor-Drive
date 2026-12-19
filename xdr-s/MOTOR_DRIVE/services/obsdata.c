#include "obsdata.h"

#include <string.h>

void dm_data_init(tObsDataService *dm, const tObsData *data) {
#define D_SLOT(id, field, type)                                                \
    dm->slots[id] = (tDataField){data->field, type};
    DATA_FIELDS(D_SLOT)

#undef D_SLOT
}

// 无效或未绑定的通道返回零长度。
void dm_data_get(const tObsDataService *dm, eObsData data, uint8_t *val, uint8_t *len) {
    if (!len)
        return;
    *len = 0U;
    if (!val || (unsigned)data >= DATA_NUM || !dm->slots[data].ptr)
        return;

    *len = field_value_type_size(dm->slots[data].type);
    // The ISR can update a float between byte loads in nano-libc memcpy.
    // Snapshot the aligned field once before writing the unaligned payload.
    if (dm->slots[data].type == FLD_F32) {
        float snapshot = *(const volatile float *)dm->slots[data].ptr;
        memcpy(val, &snapshot, sizeof snapshot);
    } else {
        memcpy(val, dm->slots[data].ptr, *len);
    }
}
