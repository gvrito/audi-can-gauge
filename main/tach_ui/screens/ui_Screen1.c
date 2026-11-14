#include "../ui.h"

#define DISPLAY_WIDTH 466
#define DISPLAY_HEIGHT 466

lv_obj_t *ui_Screen1 = NULL;
lv_obj_t *ui_boost_arc = NULL;
lv_obj_t *ui_label_boost_value = NULL;
lv_obj_t *ui_label_afr_value = NULL;
lv_obj_t *ui_label_oil_pressure_value = NULL;
lv_obj_t *ui_label_oil_temp_value = NULL;

static lv_obj_t *create_label(lv_obj_t *parent, const char *text, const lv_font_t *font,
                              lv_coord_t y, lv_color_t color)
{
    lv_obj_t *label = lv_label_create(parent);
    lv_label_set_text(label, text);
    lv_obj_set_width(label, DISPLAY_WIDTH);
    lv_obj_set_style_text_align(label, LV_TEXT_ALIGN_CENTER, LV_PART_MAIN);
    lv_obj_set_style_text_color(label, color, LV_PART_MAIN);
    lv_obj_set_style_text_font(label, font, LV_PART_MAIN);
    lv_obj_set_style_bg_opa(label, LV_OPA_TRANSP, LV_PART_MAIN);
    lv_obj_set_style_border_opa(label, LV_OPA_TRANSP, LV_PART_MAIN);
    lv_obj_align(label, LV_ALIGN_TOP_MID, 0, y);
    lv_obj_clear_flag(label, LV_OBJ_FLAG_CLICKABLE | LV_OBJ_FLAG_SCROLLABLE);
    return label;
}

static void style_tile(lv_obj_t *tile)
{
    lv_obj_set_style_bg_color(tile, lv_color_black(), LV_PART_MAIN);
    lv_obj_set_style_bg_opa(tile, LV_OPA_COVER, LV_PART_MAIN);
    lv_obj_set_style_border_width(tile, 0, LV_PART_MAIN);
    lv_obj_set_style_pad_all(tile, 0, LV_PART_MAIN);
}

static void create_divider(lv_obj_t *tile)
{
    lv_obj_t *divider = lv_obj_create(tile);
    lv_obj_set_size(divider, DISPLAY_WIDTH - 48, 2);
    lv_obj_align(divider, LV_ALIGN_TOP_MID, 0, DISPLAY_HEIGHT / 2);
    lv_obj_set_style_bg_color(divider, lv_color_hex(0x454545), LV_PART_MAIN);
    lv_obj_set_style_bg_opa(divider, LV_OPA_COVER, LV_PART_MAIN);
    lv_obj_set_style_border_width(divider, 0, LV_PART_MAIN);
    lv_obj_set_style_radius(divider, 0, LV_PART_MAIN);
    lv_obj_clear_flag(divider, LV_OBJ_FLAG_CLICKABLE | LV_OBJ_FLAG_SCROLLABLE);
}

static void create_boost_page(lv_obj_t *tile)
{
    style_tile(tile);
    create_divider(tile);

    const lv_color_t white = lv_color_white();
    const lv_color_t muted = lv_color_hex(0xA6A6A6);

    lv_obj_t *boost_title = create_label(tile, "BOOST", &lv_font_montserrat_16, 12, white);
    lv_obj_set_style_text_letter_space(boost_title, 3, LV_PART_MAIN);

    ui_boost_arc = lv_arc_create(tile);
    lv_obj_set_size(ui_boost_arc, 205, 178);
    lv_obj_align(ui_boost_arc, LV_ALIGN_TOP_MID, 0, 27);
    lv_arc_set_range(ui_boost_arc, -15, 45);
    lv_arc_set_bg_angles(ui_boost_arc, 135, 45);
    lv_arc_set_rotation(ui_boost_arc, 0);
    lv_arc_set_value(ui_boost_arc, 0);
    lv_obj_set_style_arc_color(ui_boost_arc, lv_color_hex(0x454545), LV_PART_MAIN);
    lv_obj_set_style_arc_width(ui_boost_arc, 7, LV_PART_MAIN);
    lv_obj_set_style_arc_opa(ui_boost_arc, LV_OPA_COVER, LV_PART_MAIN);
    lv_obj_set_style_arc_color(ui_boost_arc, white, LV_PART_INDICATOR);
    lv_obj_set_style_arc_width(ui_boost_arc, 7, LV_PART_INDICATOR);
    lv_obj_set_style_arc_opa(ui_boost_arc, LV_OPA_COVER, LV_PART_INDICATOR);
    lv_obj_set_style_bg_opa(ui_boost_arc, LV_OPA_TRANSP, LV_PART_KNOB);
    lv_obj_set_style_border_opa(ui_boost_arc, LV_OPA_TRANSP, LV_PART_KNOB);
    lv_obj_clear_flag(ui_boost_arc, LV_OBJ_FLAG_CLICKABLE | LV_OBJ_FLAG_SCROLLABLE);

    ui_label_boost_value = create_label(tile, "0.0", &ui_font_Doto_48, 91, white);
    create_label(tile, "PSI", &lv_font_montserrat_14, 158, muted);

    lv_obj_t *afr_title = create_label(tile, "AFR", &lv_font_montserrat_16, 254, white);
    lv_obj_set_style_text_letter_space(afr_title, 3, LV_PART_MAIN);
    ui_label_afr_value = create_label(tile, "--.-", &ui_font_Doto_48, 311, white);
}

static void create_oil_page(lv_obj_t *tile)
{
    style_tile(tile);
    create_divider(tile);

    const lv_color_t white = lv_color_white();
    const lv_color_t muted = lv_color_hex(0xA6A6A6);

    lv_obj_t *pressure_title = create_label(tile, "OIL PRESSURE", &lv_font_montserrat_16, 35, white);
    lv_obj_set_style_text_letter_space(pressure_title, 2, LV_PART_MAIN);
    ui_label_oil_pressure_value = create_label(tile, "--.-", &ui_font_Doto_48, 90, white);
    create_label(tile, "PSI", &lv_font_montserrat_14, 151, muted);

    lv_obj_t *temp_title = create_label(tile, "OIL TEMPERATURE", &lv_font_montserrat_16, 266, white);
    lv_obj_set_style_text_letter_space(temp_title, 2, LV_PART_MAIN);
    ui_label_oil_temp_value = create_label(tile, "--", &ui_font_Doto_48, 318, white);
    create_label(tile, "\xC2\xB0" "F", &lv_font_montserrat_14, 380, muted);
}

void ui_Screen1_screen_init(void)
{
    ui_Screen1 = lv_obj_create(NULL);
    lv_obj_set_style_bg_color(ui_Screen1, lv_color_black(), LV_PART_MAIN);
    lv_obj_set_style_bg_opa(ui_Screen1, LV_OPA_COVER, LV_PART_MAIN);
    lv_obj_set_style_border_width(ui_Screen1, 0, LV_PART_MAIN);
    lv_obj_set_style_pad_all(ui_Screen1, 0, LV_PART_MAIN);

    lv_obj_t *tileview = lv_tileview_create(ui_Screen1);
    lv_obj_set_size(tileview, DISPLAY_WIDTH, DISPLAY_HEIGHT);
    lv_obj_set_pos(tileview, 0, 0);
    lv_obj_set_scroll_dir(tileview, LV_DIR_HOR);
    lv_obj_set_scrollbar_mode(tileview, LV_SCROLLBAR_MODE_OFF);
    lv_obj_set_style_bg_color(tileview, lv_color_black(), LV_PART_MAIN);
    lv_obj_set_style_bg_opa(tileview, LV_OPA_COVER, LV_PART_MAIN);
    lv_obj_set_style_border_width(tileview, 0, LV_PART_MAIN);
    lv_obj_set_style_pad_all(tileview, 0, LV_PART_MAIN);

    lv_obj_t *boost_tile = lv_tileview_add_tile(tileview, 0, 0, LV_DIR_RIGHT);
    lv_obj_t *oil_tile = lv_tileview_add_tile(tileview, 1, 0, LV_DIR_LEFT);
    create_boost_page(boost_tile);
    create_oil_page(oil_tile);
}

void ui_Screen1_screen_destroy(void)
{
    if (ui_Screen1) {
        lv_obj_del(ui_Screen1);
    }

    ui_Screen1 = NULL;
    ui_boost_arc = NULL;
    ui_label_boost_value = NULL;
    ui_label_afr_value = NULL;
    ui_label_oil_pressure_value = NULL;
    ui_label_oil_temp_value = NULL;
}
