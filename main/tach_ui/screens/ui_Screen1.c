#include "../ui.h"
#include <stdio.h>

#define DISPLAY_WIDTH 466
#define DISPLAY_HEIGHT 466
#define BOOST_MIN_PSI (-15)
#define BOOST_MAX_PSI 30
#define BOOST_METER_SIZE 390
#define BOOST_METER_X ((DISPLAY_WIDTH - BOOST_METER_SIZE) / 2)
#define BOOST_METER_Y 8
#define BOOST_DIVIDER_Y 294

lv_obj_t *ui_Screen1 = NULL;
lv_obj_t *ui_boost_meter = NULL;
lv_obj_t *ui_label_afr_value = NULL;
lv_obj_t *ui_label_oil_pressure_value = NULL;
lv_obj_t *ui_label_oil_temp_value = NULL;
lv_meter_indicator_t *ui_boost_needle = NULL;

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

static void create_divider(lv_obj_t *tile, lv_coord_t y)
{
    lv_obj_t *divider = lv_obj_create(tile);
    lv_obj_set_size(divider, DISPLAY_WIDTH - 48, 2);
    lv_obj_align(divider, LV_ALIGN_TOP_MID, 0, y);
    lv_obj_set_style_bg_color(divider, lv_color_hex(0x454545), LV_PART_MAIN);
    lv_obj_set_style_bg_opa(divider, LV_OPA_COVER, LV_PART_MAIN);
    lv_obj_set_style_border_width(divider, 0, LV_PART_MAIN);
    lv_obj_set_style_radius(divider, 0, LV_PART_MAIN);
    lv_obj_clear_flag(divider, LV_OBJ_FLAG_CLICKABLE | LV_OBJ_FLAG_SCROLLABLE);
}

static void boost_meter_draw_event(lv_event_t *event)
{
    lv_obj_draw_part_dsc_t *part = lv_event_get_draw_part_dsc(event);
    static const char *labels[] = {"-15", "-7", "0", "7", "15", "22", "30"};

    if (part != NULL && part->type == LV_METER_DRAW_PART_TICK && part->text != NULL &&
        part->id % 4 == 0 && part->id / 4 < sizeof(labels) / sizeof(labels[0])) {
        snprintf(part->text, 16, "%s", labels[part->id / 4]);
    }
}

static void create_boost_page(lv_obj_t *tile)
{
    style_tile(tile);
    create_divider(tile, BOOST_DIVIDER_Y);

    const lv_color_t white = lv_color_white();
    const lv_color_t red = lv_color_hex(0xF20D18);

    lv_obj_t *outer_arc = lv_arc_create(tile);
    lv_obj_set_size(outer_arc, BOOST_METER_SIZE, BOOST_METER_SIZE);
    lv_obj_set_pos(outer_arc, BOOST_METER_X, BOOST_METER_Y);
    lv_arc_set_bg_angles(outer_arc, 180, 360);
    lv_obj_set_style_arc_color(outer_arc, lv_color_hex(0x303030), LV_PART_MAIN);
    lv_obj_set_style_arc_width(outer_arc, 2, LV_PART_MAIN);
    lv_obj_set_style_arc_opa(outer_arc, LV_OPA_COVER, LV_PART_MAIN);
    lv_obj_set_style_arc_opa(outer_arc, LV_OPA_TRANSP, LV_PART_INDICATOR);
    lv_obj_set_style_bg_opa(outer_arc, LV_OPA_TRANSP, LV_PART_KNOB);
    lv_obj_set_style_border_opa(outer_arc, LV_OPA_TRANSP, LV_PART_KNOB);
    lv_obj_clear_flag(outer_arc, LV_OBJ_FLAG_CLICKABLE | LV_OBJ_FLAG_SCROLLABLE);

    ui_boost_meter = lv_meter_create(tile);
    lv_obj_set_size(ui_boost_meter, BOOST_METER_SIZE, BOOST_METER_SIZE);
    lv_obj_set_pos(ui_boost_meter, BOOST_METER_X, BOOST_METER_Y);
    lv_obj_set_style_bg_opa(ui_boost_meter, LV_OPA_TRANSP, LV_PART_MAIN);
    lv_obj_set_style_border_width(ui_boost_meter, 0, LV_PART_MAIN);
    lv_obj_set_style_pad_all(ui_boost_meter, 0, LV_PART_MAIN);
    lv_obj_set_style_text_color(ui_boost_meter, white, LV_PART_TICKS);
    lv_obj_set_style_text_font(ui_boost_meter, &lv_font_montserrat_16, LV_PART_TICKS);
    lv_obj_set_style_line_color(ui_boost_meter, white, LV_PART_TICKS);
    lv_obj_clear_flag(ui_boost_meter, LV_OBJ_FLAG_CLICKABLE | LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_add_event_cb(ui_boost_meter, boost_meter_draw_event, LV_EVENT_DRAW_PART_BEGIN, NULL);

    lv_meter_scale_t *scale = lv_meter_add_scale(ui_boost_meter);
    lv_meter_set_scale_range(ui_boost_meter, scale, BOOST_MIN_PSI, BOOST_MAX_PSI, 180, 180);
    lv_meter_set_scale_ticks(ui_boost_meter, scale, 25, 2, 8, white);
    lv_meter_set_scale_major_ticks(ui_boost_meter, scale, 4, 3, 16, white, 31);
    ui_boost_needle = lv_meter_add_needle_line(ui_boost_meter, scale, 6, red, -48);
    lv_meter_set_indicator_value(ui_boost_meter, ui_boost_needle, 0);

    lv_obj_t *hub = lv_obj_create(tile);
    lv_obj_set_size(hub, 32, 32);
    lv_obj_align(hub, LV_ALIGN_TOP_MID, 0, BOOST_METER_Y + BOOST_METER_SIZE / 2 - 16);
    lv_obj_set_style_radius(hub, LV_RADIUS_CIRCLE, LV_PART_MAIN);
    lv_obj_set_style_bg_color(hub, lv_color_black(), LV_PART_MAIN);
    lv_obj_set_style_bg_opa(hub, LV_OPA_COVER, LV_PART_MAIN);
    lv_obj_set_style_border_color(hub, white, LV_PART_MAIN);
    lv_obj_set_style_border_width(hub, 3, LV_PART_MAIN);
    lv_obj_clear_flag(hub, LV_OBJ_FLAG_CLICKABLE | LV_OBJ_FLAG_SCROLLABLE);

    lv_obj_t *boost_title = create_label(tile, "BOOST", &lv_font_montserrat_16, 231, white);
    lv_obj_set_style_text_letter_space(boost_title, 2, LV_PART_MAIN);
    create_label(tile, "PSI", &lv_font_montserrat_16, 255, white);

    lv_obj_t *afr_title = create_label(tile, "AFR", &lv_font_montserrat_16, 300, white);
    lv_obj_set_style_text_letter_space(afr_title, 3, LV_PART_MAIN);
    ui_label_afr_value = create_label(tile, "--.-", &ui_font_DotoLarge, 322, white);
}

static void create_oil_page(lv_obj_t *tile)
{
    style_tile(tile);
    create_divider(tile, DISPLAY_HEIGHT / 2);

    const lv_color_t white = lv_color_white();

    lv_obj_t *pressure_title = create_label(tile, "OIL PRESSURE", &lv_font_montserrat_16, 20, white);
    lv_obj_set_style_text_letter_space(pressure_title, 2, LV_PART_MAIN);
    ui_label_oil_pressure_value = create_label(tile, "--.-", &ui_font_DotoLarge, 53, white);
    create_label(tile, "PSI", &lv_font_montserrat_16, 177, white);

    lv_obj_t *temp_title = create_label(tile, "OIL TEMPERATURE", &lv_font_montserrat_16, 252, white);
    lv_obj_set_style_text_letter_space(temp_title, 2, LV_PART_MAIN);
    ui_label_oil_temp_value = create_label(tile, "--", &ui_font_DotoLarge, 291, white);
    create_label(tile, "\xC2\xB0" "C", &lv_font_montserrat_16, 411, white);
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
    ui_boost_meter = NULL;
    ui_boost_needle = NULL;
    ui_label_afr_value = NULL;
    ui_label_oil_pressure_value = NULL;
    ui_label_oil_temp_value = NULL;
}
