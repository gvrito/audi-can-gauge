#include "boot_screen.h"
#include "ui.h"

LV_IMG_DECLARE(ui_img_audi_loader);

lv_obj_t *boot_screen= NULL;

/* ---------- Create startup screen ---------- */
void boot_screen_create(void)
{
    boot_screen = lv_obj_create(NULL);
    lv_obj_set_style_bg_color(boot_screen, lv_color_white(), 0);
    lv_obj_set_style_bg_opa(boot_screen, LV_OPA_COVER, 0);

    lv_obj_t *logo = lv_img_create(boot_screen);
    lv_img_set_src(logo, &ui_img_audi_loader);
    lv_obj_center(logo);
}

/* ---------- Display startup screen ---------- */
void boot_start(void)
{
    lv_scr_load(boot_screen);
}

/* ---------- Switch to application UI ---------- */
void boot_finish(lv_obj_t *next_screen)
{
    if (boot_screen != NULL) {
        lv_scr_load_anim(next_screen, LV_SCR_LOAD_ANIM_FADE_ON, 400, 0, true);
        boot_screen = NULL;
    } else {
        lv_scr_load(next_screen);
    }
}