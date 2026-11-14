#include "lvgl.h"
#include <stdint.h>

extern const uint8_t _binary_audi_loader_466x466_bin_start[];

const lv_img_dsc_t ui_img_audi_loader = {
    .header = {
        .always_zero = 0,
        .reserved = 0,
        .w = 466,
        .h = 466,
        .cf = LV_IMG_CF_INDEXED_4BIT,
    },
    .data_size = 108642,
    .data = _binary_audi_loader_466x466_bin_start,
};
