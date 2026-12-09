#include "../ui.h"
#include <stdio.h>
#include <string.h>

LV_FONT_DECLARE(ui_gear_font);

#define DISPLAY_WIDTH 466
#define DISPLAY_HEIGHT 466
#define BOOST_MIN_PSI (-15)
#define BOOST_MAX_PSI 30
#define BOOST_METER_SIZE 390
#define BOOST_METER_X ((DISPLAY_WIDTH - BOOST_METER_SIZE) / 2)
#define BOOST_METER_Y 8
#define BOOST_DIVIDER_Y 294
#define DOUBLE_TAP_INTERVAL_MS 350

lv_obj_t *ui_Screen1 = NULL;
lv_obj_t *ui_rpm_page = NULL;
lv_obj_t *ui_boost_page = NULL;
lv_obj_t *ui_temperature_page = NULL;
lv_obj_t *ui_accel_page = NULL;
lv_obj_t *ui_diagnostics_page = NULL;
lv_obj_t *ui_diagnostics_scan_button = NULL;
lv_obj_t *ui_tach_background = NULL;
lv_obj_t *ui_tach_meter = NULL;
lv_obj_t *ui_boost_meter = NULL;
lv_obj_t *ui_label_gear_value = NULL;
lv_obj_t *ui_label_boost_value = NULL;
lv_obj_t *ui_label_mixture_title = NULL;
lv_obj_t *ui_label_mixture_value = NULL;
static lv_obj_t *ui_label_target_title = NULL;
lv_obj_t *ui_label_target_value = NULL;
lv_obj_t *ui_label_coolant_temp_value = NULL;
lv_obj_t *ui_label_oil_temp_value = NULL;
lv_obj_t *ui_rev_limit_minus_button = NULL;
lv_obj_t *ui_rev_limit_plus_button = NULL;
lv_obj_t *ui_coolant_temp_meter = NULL;
lv_obj_t *ui_oil_temp_meter = NULL;
lv_meter_indicator_t *ui_boost_needle = NULL;
lv_meter_indicator_t *ui_tach_progress = NULL;
lv_meter_indicator_t *ui_coolant_temp_needle = NULL;
lv_meter_indicator_t *ui_oil_temp_needle = NULL;

static lv_obj_t *ui_label_boost_title;
static lv_obj_t *ui_label_coolant_title;
static lv_obj_t *ui_label_oil_title;
lv_obj_t *ui_rev_limit_panel;
static lv_obj_t *ui_rev_limit_value;
static lv_obj_t *ui_rev_limit_status;
static lv_obj_t *ui_accel_time_label;
static lv_obj_t *ui_accel_status_label;
static lv_obj_t *ui_accel_speed_label;
static lv_obj_t *ui_diagnostics_text_label;
static lv_obj_t *ui_tileview;
static lv_meter_indicator_t *ui_tach_redline;
static bool lambda_mode;
static uint32_t last_boost_page_tap;

bool ui_is_lambda_mode(void)
{
    return lambda_mode;
}

void ui_set_rev_limit(uint16_t rpm)
{
    if (ui_tach_meter != NULL && ui_tach_redline != NULL) {
        lv_meter_set_indicator_start_value(ui_tach_meter, ui_tach_redline, rpm);
    }
}

void ui_set_rev_limit_adjustment(bool visible, uint16_t rpm, bool save_failed)
{
    if (ui_rev_limit_panel == NULL) {
        return;
    }

    if (!visible) {
        lv_obj_add_flag(ui_rev_limit_panel, LV_OBJ_FLAG_HIDDEN);
        return;
    }

    char value[16];
    snprintf(value, sizeof(value), "%u RPM", (unsigned)rpm);
    lv_label_set_text(ui_rev_limit_value, value);
    lv_label_set_text(ui_rev_limit_status,
                      save_failed ? "SAVE FAILED - HOLD TO RETRY" : "TAP +/-; HOLD TO SAVE");
    lv_obj_clear_flag(ui_rev_limit_panel, LV_OBJ_FLAG_HIDDEN);
}

void ui_set_peak_mode(bool boost_peak, bool temperature_peak)
{
    if (ui_label_boost_title != NULL) {
        lv_label_set_text(ui_label_boost_title, boost_peak ? "BOOST MAX" : "BOOST");
    }
    if (ui_label_coolant_title != NULL) {
        lv_label_set_text(ui_label_coolant_title, temperature_peak ? "COOLANT MAX" : "COOLANT");
    }
    if (ui_label_oil_title != NULL) {
        lv_label_set_text(ui_label_oil_title,
                          temperature_peak ? "OIL TEMPERATURE MAX" : "OIL TEMPERATURE");
    }
}

void ui_set_accel_timer(const char *elapsed, const char *status, const char *speed)
{
    if (ui_accel_time_label != NULL &&
        strcmp(lv_label_get_text(ui_accel_time_label), elapsed) != 0) {
        lv_label_set_text(ui_accel_time_label, elapsed);
    }
    if (ui_accel_status_label != NULL &&
        strcmp(lv_label_get_text(ui_accel_status_label), status) != 0) {
        lv_label_set_text(ui_accel_status_label, status);
    }
    if (ui_accel_speed_label != NULL &&
        strcmp(lv_label_get_text(ui_accel_speed_label), speed) != 0) {
        lv_label_set_text(ui_accel_speed_label, speed);
    }
}

void ui_set_diagnostics_text(const char *text)
{
    if (ui_diagnostics_text_label != NULL &&
        strcmp(lv_label_get_text(ui_diagnostics_text_label), text) != 0) {
        lv_label_set_text(ui_diagnostics_text_label, text);
    }
}

bool ui_is_diagnostics_page_active(void)
{
    return ui_tileview != NULL && ui_diagnostics_page != NULL &&
           lv_tileview_get_tile_act(ui_tileview) == ui_diagnostics_page;
}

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

static void set_centered_zoom(lv_obj_t *label, lv_coord_t zoom)
{
    lv_obj_set_style_transform_pivot_x(label, lv_pct(50), LV_PART_MAIN);
    lv_obj_set_style_transform_pivot_y(label, lv_pct(50), LV_PART_MAIN);
    lv_obj_set_style_transform_zoom(label, zoom, LV_PART_MAIN);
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

    lv_obj_t *accent = lv_obj_create(tile);
    lv_obj_set_size(accent, 28, 2);
    lv_obj_align(accent, LV_ALIGN_TOP_MID, 0, y);
    lv_obj_set_style_bg_color(accent, lv_color_hex(0xE52B3A), LV_PART_MAIN);
    lv_obj_set_style_bg_opa(accent, LV_OPA_COVER, LV_PART_MAIN);
    lv_obj_set_style_border_width(accent, 0, LV_PART_MAIN);
    lv_obj_set_style_radius(accent, 0, LV_PART_MAIN);
    lv_obj_clear_flag(accent, LV_OBJ_FLAG_CLICKABLE | LV_OBJ_FLAG_SCROLLABLE);
}

static void boost_meter_draw_event(lv_event_t *event)
{
    lv_obj_draw_part_dsc_t *part = lv_event_get_draw_part_dsc(event);
    static const char *labels[] = {"-15", "-7", "0", "7", "15", "22", "30"};

    if (part != NULL && part->type == LV_METER_DRAW_PART_TICK && part->text != NULL &&
        part->id % 4 == 0 && part->id / 4 < sizeof(labels) / sizeof(labels[0])) {
        snprintf(part->text, 16, "%s", labels[part->id / 4]);
    }

    if (part != NULL && part->type == LV_METER_DRAW_PART_TICK && part->value >= 22 &&
        part->label_dsc != NULL) {
        part->label_dsc->color = lv_color_hex(0xE52B3A);
    }
}

static void boost_page_click_event(lv_event_t *event)
{
    (void)event;
    uint32_t now = lv_tick_get();

    if (last_boost_page_tap != 0 &&
        (uint32_t)(now - last_boost_page_tap) <= DOUBLE_TAP_INTERVAL_MS) {
        lambda_mode = !lambda_mode;
        last_boost_page_tap = 0;
        lv_label_set_text(ui_label_mixture_title, lambda_mode ? "LAMBDA" : "AFR");
        return;
    }

    last_boost_page_tap = now;
}

static void create_boost_page(lv_obj_t *tile)
{
    ui_boost_page = tile;
    style_tile(tile);
    create_divider(tile, BOOST_DIVIDER_Y);
    lv_obj_add_flag(tile, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_add_event_cb(tile, boost_page_click_event, LV_EVENT_CLICKED, NULL);

    const lv_color_t white = lv_color_hex(0xF2F2EF);
    const lv_color_t red = lv_color_hex(0xFF3043);

    lv_obj_t *outer_arc = lv_arc_create(tile);
    lv_obj_set_size(outer_arc, 412, 412);
    lv_obj_set_pos(outer_arc, (DISPLAY_WIDTH - 412) / 2, 1);
    lv_arc_set_bg_angles(outer_arc, 180, 360);
    lv_obj_set_style_arc_color(outer_arc, lv_color_hex(0x55585B), LV_PART_MAIN);
    lv_obj_set_style_arc_width(outer_arc, 3, LV_PART_MAIN);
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
    lv_obj_set_style_line_color(ui_boost_meter, lv_color_hex(0xD6D8D8), LV_PART_TICKS);
    lv_obj_clear_flag(ui_boost_meter, LV_OBJ_FLAG_CLICKABLE | LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_add_event_cb(ui_boost_meter, boost_meter_draw_event, LV_EVENT_DRAW_PART_BEGIN, NULL);

    lv_meter_scale_t *scale = lv_meter_add_scale(ui_boost_meter);
    lv_meter_set_scale_range(ui_boost_meter, scale, BOOST_MIN_PSI, BOOST_MAX_PSI, 180, 180);
    lv_meter_set_scale_ticks(ui_boost_meter, scale, 25, 2, 9, lv_color_hex(0xD6D8D8));
    lv_meter_set_scale_major_ticks(ui_boost_meter, scale, 4, 3, 18, white, 31);
    lv_meter_indicator_t *redline = lv_meter_add_scale_lines(
        ui_boost_meter, scale, red, red, true, 2);
    lv_meter_set_indicator_start_value(ui_boost_meter, redline, 22);
    lv_meter_set_indicator_end_value(ui_boost_meter, redline, BOOST_MAX_PSI);
    ui_boost_needle = lv_meter_add_needle_line(ui_boost_meter, scale, 7, red, -48);
    lv_meter_set_indicator_value(ui_boost_meter, ui_boost_needle, 0);

    lv_obj_t *hub = lv_obj_create(tile);
    lv_obj_set_size(hub, 32, 32);
    lv_obj_align(hub, LV_ALIGN_TOP_MID, 0, BOOST_METER_Y + BOOST_METER_SIZE / 2 - 16);
    lv_obj_set_style_radius(hub, LV_RADIUS_CIRCLE, LV_PART_MAIN);
    lv_obj_set_style_bg_color(hub, lv_color_black(), LV_PART_MAIN);
    lv_obj_set_style_bg_opa(hub, LV_OPA_COVER, LV_PART_MAIN);
    lv_obj_set_style_border_color(hub, lv_color_hex(0xA8AAAC), LV_PART_MAIN);
    lv_obj_set_style_border_width(hub, 3, LV_PART_MAIN);
    lv_obj_clear_flag(hub, LV_OBJ_FLAG_CLICKABLE | LV_OBJ_FLAG_SCROLLABLE);

    lv_obj_t *hub_core = lv_obj_create(tile);
    lv_obj_set_size(hub_core, 12, 12);
    lv_obj_align(hub_core, LV_ALIGN_TOP_MID, 0, BOOST_METER_Y + BOOST_METER_SIZE / 2 - 6);
    lv_obj_set_style_radius(hub_core, LV_RADIUS_CIRCLE, LV_PART_MAIN);
    lv_obj_set_style_bg_color(hub_core, red, LV_PART_MAIN);
    lv_obj_set_style_bg_opa(hub_core, LV_OPA_COVER, LV_PART_MAIN);
    lv_obj_set_style_border_width(hub_core, 0, LV_PART_MAIN);
    lv_obj_clear_flag(hub_core, LV_OBJ_FLAG_CLICKABLE | LV_OBJ_FLAG_SCROLLABLE);

    ui_label_boost_title = create_label(tile, "BOOST", &lv_font_montserrat_14, 220, white);
    lv_obj_set_style_text_letter_space(ui_label_boost_title, 3, LV_PART_MAIN);
    ui_label_boost_value = create_label(tile, "0.0", &lv_font_montserrat_28, 238, white);
    create_label(tile, "PSI", &lv_font_montserrat_14, 270, lv_color_hex(0xB6B8BA));

    ui_label_mixture_title = create_label(tile, "AFR", &lv_font_montserrat_16, 298, white);
    lv_obj_set_style_text_letter_space(ui_label_mixture_title, 3, LV_PART_MAIN);
    ui_label_mixture_value = create_label(tile, "--.-", &lv_font_montserrat_48, 325, white);
    set_centered_zoom(ui_label_mixture_value, 340);
    ui_label_target_title = create_label(tile, "TARGET", &lv_font_montserrat_14, 397, white);
    ui_label_target_value = create_label(tile, "--.-", &lv_font_montserrat_28, 420, white);
    set_centered_zoom(ui_label_target_value, 320);
}

static void create_rev_limit_panel(lv_obj_t *tile)
{
    const lv_color_t white = lv_color_hex(0xF2F2EF);
    const lv_color_t red = lv_color_hex(0xFF3043);

    ui_rev_limit_panel = lv_obj_create(tile);
    lv_obj_set_size(ui_rev_limit_panel, 360, 218);
    lv_obj_align(ui_rev_limit_panel, LV_ALIGN_CENTER, 0, 0);
    lv_obj_set_style_bg_color(ui_rev_limit_panel, lv_color_black(), LV_PART_MAIN);
    lv_obj_set_style_bg_opa(ui_rev_limit_panel, LV_OPA_COVER, LV_PART_MAIN);
    lv_obj_set_style_border_color(ui_rev_limit_panel, red, LV_PART_MAIN);
    lv_obj_set_style_border_width(ui_rev_limit_panel, 2, LV_PART_MAIN);
    lv_obj_set_style_radius(ui_rev_limit_panel, 16, LV_PART_MAIN);
    lv_obj_set_style_pad_all(ui_rev_limit_panel, 0, LV_PART_MAIN);
    lv_obj_add_flag(ui_rev_limit_panel, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_clear_flag(ui_rev_limit_panel, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_add_flag(ui_rev_limit_panel, LV_OBJ_FLAG_HIDDEN);

    lv_obj_t *title = lv_label_create(ui_rev_limit_panel);
    lv_label_set_text(title, "REV LIMIT");
    lv_obj_set_style_text_color(title, white, LV_PART_MAIN);
    lv_obj_set_style_text_font(title, &lv_font_montserrat_16, LV_PART_MAIN);
    lv_obj_align(title, LV_ALIGN_TOP_MID, 0, 12);

    ui_rev_limit_status = lv_label_create(ui_rev_limit_panel);
    lv_label_set_text(ui_rev_limit_status, "TAP +/-; HOLD TO SAVE");
    lv_obj_set_style_text_color(ui_rev_limit_status, lv_color_hex(0xB6B8BA), LV_PART_MAIN);
    lv_obj_set_style_text_font(ui_rev_limit_status, &lv_font_montserrat_14, LV_PART_MAIN);
    lv_obj_align(ui_rev_limit_status, LV_ALIGN_TOP_MID, 0, 40);

    ui_rev_limit_value = lv_label_create(ui_rev_limit_panel);
    lv_label_set_text(ui_rev_limit_value, "6000 RPM");
    lv_obj_set_style_text_color(ui_rev_limit_value, white, LV_PART_MAIN);
    lv_obj_set_style_text_font(ui_rev_limit_value, &lv_font_montserrat_28, LV_PART_MAIN);
    lv_obj_align(ui_rev_limit_value, LV_ALIGN_TOP_MID, 0, 66);

    ui_rev_limit_minus_button = lv_btn_create(ui_rev_limit_panel);
    lv_obj_set_size(ui_rev_limit_minus_button, 130, 58);
    lv_obj_set_pos(ui_rev_limit_minus_button, 28, 140);
    lv_obj_set_style_bg_color(ui_rev_limit_minus_button, lv_color_hex(0x303030), LV_PART_MAIN);
    lv_obj_set_style_bg_opa(ui_rev_limit_minus_button, LV_OPA_COVER, LV_PART_MAIN);
    lv_obj_set_style_border_width(ui_rev_limit_minus_button, 0, LV_PART_MAIN);
    lv_obj_set_style_radius(ui_rev_limit_minus_button, 12, LV_PART_MAIN);

    lv_obj_t *minus_label = lv_label_create(ui_rev_limit_minus_button);
    lv_label_set_text(minus_label, "-100");
    lv_obj_set_style_text_color(minus_label, white, LV_PART_MAIN);
    lv_obj_set_style_text_font(minus_label, &lv_font_montserrat_16, LV_PART_MAIN);
    lv_obj_center(minus_label);

    ui_rev_limit_plus_button = lv_btn_create(ui_rev_limit_panel);
    lv_obj_set_size(ui_rev_limit_plus_button, 130, 58);
    lv_obj_set_pos(ui_rev_limit_plus_button, 202, 140);
    lv_obj_set_style_bg_color(ui_rev_limit_plus_button, red, LV_PART_MAIN);
    lv_obj_set_style_bg_opa(ui_rev_limit_plus_button, LV_OPA_COVER, LV_PART_MAIN);
    lv_obj_set_style_border_width(ui_rev_limit_plus_button, 0, LV_PART_MAIN);
    lv_obj_set_style_radius(ui_rev_limit_plus_button, 12, LV_PART_MAIN);

    lv_obj_t *plus_label = lv_label_create(ui_rev_limit_plus_button);
    lv_label_set_text(plus_label, "+100");
    lv_obj_set_style_text_color(plus_label, white, LV_PART_MAIN);
    lv_obj_set_style_text_font(plus_label, &lv_font_montserrat_16, LV_PART_MAIN);
    lv_obj_center(plus_label);
}

static void create_rpm_page(lv_obj_t *tile)
{
    style_tile(tile);
    ui_rpm_page = tile;

    const lv_color_t white = lv_color_hex(0xF2F2EF);
    const lv_color_t red = lv_color_hex(0xFF3043);

    ui_tach_background = lv_obj_create(tile);
    lv_obj_set_size(ui_tach_background, DISPLAY_WIDTH, DISPLAY_HEIGHT);
    lv_obj_align(ui_tach_background, LV_ALIGN_CENTER, 0, 0);
    lv_obj_set_style_bg_color(ui_tach_background, lv_color_hex(0xD40020), LV_PART_MAIN);
    lv_obj_set_style_bg_opa(ui_tach_background, LV_OPA_COVER, LV_PART_MAIN);
    lv_obj_set_style_border_width(ui_tach_background, 0, LV_PART_MAIN);
    lv_obj_set_style_radius(ui_tach_background, 0, LV_PART_MAIN);
    lv_obj_set_style_pad_all(ui_tach_background, 0, LV_PART_MAIN);
    lv_obj_add_flag(ui_tach_background, LV_OBJ_FLAG_HIDDEN);
    lv_obj_clear_flag(ui_tach_background, LV_OBJ_FLAG_CLICKABLE | LV_OBJ_FLAG_SCROLLABLE);

    ui_tach_meter = lv_meter_create(tile);
    lv_obj_set_size(ui_tach_meter, 440, 440);
    lv_obj_align(ui_tach_meter, LV_ALIGN_CENTER, 0, 0);
    lv_obj_set_style_bg_opa(ui_tach_meter, LV_OPA_TRANSP, LV_PART_MAIN);
    lv_obj_set_style_border_width(ui_tach_meter, 0, LV_PART_MAIN);
    lv_obj_set_style_pad_all(ui_tach_meter, 0, LV_PART_MAIN);
    lv_obj_remove_style(ui_tach_meter, NULL, LV_PART_INDICATOR);
    lv_obj_set_style_width(ui_tach_meter, 0, LV_PART_INDICATOR);
    lv_obj_set_style_height(ui_tach_meter, 0, LV_PART_INDICATOR);
    lv_obj_set_style_bg_opa(ui_tach_meter, LV_OPA_TRANSP, LV_PART_INDICATOR);
    lv_obj_clear_flag(ui_tach_meter, LV_OBJ_FLAG_CLICKABLE | LV_OBJ_FLAG_SCROLLABLE);

    lv_meter_scale_t *scale = lv_meter_add_scale(ui_tach_meter);
    lv_meter_set_scale_range(ui_tach_meter, scale, 0, UI_TACH_MAX_RPM, 270, 135);

    lv_meter_indicator_t *tach_track = lv_meter_add_arc(
        ui_tach_meter, scale, 5, lv_color_hex(0x414141), 0);
    lv_meter_set_indicator_start_value(ui_tach_meter, tach_track, 0);
    lv_meter_set_indicator_end_value(ui_tach_meter, tach_track, UI_TACH_MAX_RPM);

    ui_tach_progress = lv_meter_add_arc(ui_tach_meter, scale, 5, white, 0);
    lv_meter_set_indicator_start_value(ui_tach_meter, ui_tach_progress, 0);
    lv_meter_set_indicator_end_value(ui_tach_meter, ui_tach_progress, 0);

    ui_tach_redline = lv_meter_add_arc(ui_tach_meter, scale, 7, red, 0);
    lv_meter_set_indicator_start_value(ui_tach_meter, ui_tach_redline, UI_TACH_REDLINE_RPM);
    lv_meter_set_indicator_end_value(ui_tach_meter, ui_tach_redline, UI_TACH_MAX_RPM);

    ui_label_gear_value = lv_label_create(tile);
    lv_label_set_text(ui_label_gear_value, "--");
    lv_obj_set_width(ui_label_gear_value, DISPLAY_WIDTH);
    lv_obj_set_style_text_align(ui_label_gear_value, LV_TEXT_ALIGN_CENTER, LV_PART_MAIN);
    lv_obj_set_style_text_color(ui_label_gear_value, white, LV_PART_MAIN);
    lv_obj_set_style_text_font(ui_label_gear_value, &ui_gear_font, LV_PART_MAIN);
    lv_obj_set_style_bg_opa(ui_label_gear_value, LV_OPA_TRANSP, LV_PART_MAIN);
    lv_obj_set_style_border_opa(ui_label_gear_value, LV_OPA_TRANSP, LV_PART_MAIN);
    lv_obj_align(ui_label_gear_value, LV_ALIGN_CENTER, 0, 0);
    lv_obj_clear_flag(ui_label_gear_value, LV_OBJ_FLAG_CLICKABLE | LV_OBJ_FLAG_SCROLLABLE);

    create_rev_limit_panel(tile);
}

static lv_obj_t *create_temperature_meter(lv_obj_t *tile, lv_coord_t y, uint32_t rotation,
                                          int32_t min_value, int32_t max_value,
                                          int32_t cold_end, int32_t hot_start,
                                          uint16_t tick_count, uint16_t major_nth,
                                          int32_t center_mark, bool show_temp_zones,
                                          lv_meter_indicator_t **needle)
{
    const lv_color_t white = lv_color_hex(0xF2F2EF);
    const lv_color_t red = lv_color_hex(0xFF3043);
    const lv_color_t cool = lv_color_hex(0x59B9C9);
    const lv_coord_t size = 270;

    lv_obj_t *meter = lv_meter_create(tile);
    lv_obj_set_size(meter, size, size);
    lv_obj_set_pos(meter, (DISPLAY_WIDTH - size) / 2, y);
    lv_obj_set_style_bg_opa(meter, LV_OPA_TRANSP, LV_PART_MAIN);
    lv_obj_set_style_border_width(meter, 0, LV_PART_MAIN);
    lv_obj_set_style_pad_all(meter, 0, LV_PART_MAIN);
    lv_obj_set_style_text_color(meter, white, LV_PART_TICKS);
    lv_obj_set_style_text_font(meter, &lv_font_montserrat_16, LV_PART_TICKS);
    lv_obj_set_style_line_color(meter, lv_color_hex(0xD6D8D8), LV_PART_TICKS);
    lv_obj_clear_flag(meter, LV_OBJ_FLAG_CLICKABLE | LV_OBJ_FLAG_SCROLLABLE);

    lv_meter_scale_t *scale = lv_meter_add_scale(meter);
    lv_meter_set_scale_range(meter, scale, min_value, max_value, 180, rotation);
    lv_meter_set_scale_ticks(meter, scale, tick_count, 2, 8, lv_color_hex(0xD6D8D8));
    lv_meter_set_scale_major_ticks(meter, scale, major_nth, 3, 16, white, 22);

    if (show_temp_zones) {
        lv_meter_indicator_t *cold_zone = lv_meter_add_scale_lines(
            meter, scale, cool, cool, true, 1);
        lv_meter_set_indicator_start_value(meter, cold_zone, min_value);
        lv_meter_set_indicator_end_value(meter, cold_zone, cold_end);

        lv_meter_indicator_t *hot_zone = lv_meter_add_scale_lines(
            meter, scale, red, red, true, 1);
        lv_meter_set_indicator_start_value(meter, hot_zone, hot_start);
        lv_meter_set_indicator_end_value(meter, hot_zone, max_value);
    }

    if (center_mark >= min_value && center_mark <= max_value) {
        lv_meter_indicator_t *marker = lv_meter_add_scale_lines(
            meter, scale, red, red, true, 2);
        lv_meter_set_indicator_start_value(meter, marker, center_mark);
        lv_meter_set_indicator_end_value(meter, marker, center_mark);
    }

    *needle = lv_meter_add_needle_line(meter, scale, 5, red, -30);
    lv_meter_set_indicator_value(meter, *needle, min_value);

    lv_obj_t *hub = lv_obj_create(tile);
    lv_obj_set_size(hub, 22, 22);
    lv_obj_align(hub, LV_ALIGN_TOP_MID, 0, y + size / 2 - 11);
    lv_obj_set_style_radius(hub, LV_RADIUS_CIRCLE, LV_PART_MAIN);
    lv_obj_set_style_bg_color(hub, lv_color_black(), LV_PART_MAIN);
    lv_obj_set_style_bg_opa(hub, LV_OPA_COVER, LV_PART_MAIN);
    lv_obj_set_style_border_color(hub, lv_color_hex(0xA8AAAC), LV_PART_MAIN);
    lv_obj_set_style_border_width(hub, 2, LV_PART_MAIN);
    lv_obj_clear_flag(hub, LV_OBJ_FLAG_CLICKABLE | LV_OBJ_FLAG_SCROLLABLE);

    lv_obj_t *hub_core = lv_obj_create(tile);
    lv_obj_set_size(hub_core, 8, 8);
    lv_obj_align(hub_core, LV_ALIGN_TOP_MID, 0, y + size / 2 - 4);
    lv_obj_set_style_radius(hub_core, LV_RADIUS_CIRCLE, LV_PART_MAIN);
    lv_obj_set_style_bg_color(hub_core, red, LV_PART_MAIN);
    lv_obj_set_style_bg_opa(hub_core, LV_OPA_COVER, LV_PART_MAIN);
    lv_obj_set_style_border_width(hub_core, 0, LV_PART_MAIN);
    lv_obj_clear_flag(hub_core, LV_OBJ_FLAG_CLICKABLE | LV_OBJ_FLAG_SCROLLABLE);

    return meter;
}

static void create_temperature_page(lv_obj_t *tile)
{
    ui_temperature_page = tile;
    style_tile(tile);
    create_divider(tile, DISPLAY_HEIGHT / 2);

    const lv_color_t white = lv_color_white();

    ui_coolant_temp_meter = create_temperature_meter(
        tile, 0, 180, 70, 120, 75, 110, 11, 2, 95, true,
        &ui_coolant_temp_needle);
    ui_oil_temp_meter = create_temperature_meter(
        tile, 196, 0, 60, 140, 80, 120, 17, 2, 100, true,
        &ui_oil_temp_needle);

    ui_label_coolant_temp_value = create_label(tile, "--", &lv_font_montserrat_48, 147, white);
    ui_label_coolant_title = create_label(tile, "COOLANT", &lv_font_montserrat_14, 208, white);
    lv_obj_set_style_text_letter_space(ui_label_coolant_title, 2, LV_PART_MAIN);

    ui_label_oil_title = create_label(tile, "OIL TEMPERATURE", &lv_font_montserrat_14, 238, white);
    lv_obj_set_style_text_letter_space(ui_label_oil_title, 2, LV_PART_MAIN);
    ui_label_oil_temp_value = create_label(tile, "--", &lv_font_montserrat_48, 258, white);
    lv_obj_add_flag(tile, LV_OBJ_FLAG_CLICKABLE);
}

static void create_accel_page(lv_obj_t *tile)
{
    ui_accel_page = tile;
    style_tile(tile);

    const lv_color_t white = lv_color_hex(0xF2F2EF);
    create_label(tile, "0-100 KM/H", &lv_font_montserrat_16, 54, white);
    ui_accel_time_label = create_label(tile, "--.--", &lv_font_montserrat_48, 154, white);
    create_label(tile, "SECONDS", &lv_font_montserrat_14, 220,
                 lv_color_hex(0xB6B8BA));
    ui_accel_status_label = create_label(tile, "WAITING FOR SPEED",
                                         &lv_font_montserrat_16, 294, white);
    ui_accel_speed_label = create_label(tile, "SPEED --.- KM/H",
                                        &lv_font_montserrat_14, 334,
                                        lv_color_hex(0xB6B8BA));
}

static void create_diagnostics_page(lv_obj_t *tile)
{
    ui_diagnostics_page = tile;
    style_tile(tile);

    const lv_color_t white = lv_color_hex(0xF2F2EF);
    create_label(tile, "ENGINE DIAGNOSTICS", &lv_font_montserrat_16, 16, white);
    create_label(tile, "READ ONLY - OBD-II + UDS DTCs",
                 &lv_font_montserrat_12, 44, lv_color_hex(0xB6B8BA));

    ui_diagnostics_scan_button = lv_btn_create(tile);
    lv_obj_set_size(ui_diagnostics_scan_button, 142, 40);
    lv_obj_align(ui_diagnostics_scan_button, LV_ALIGN_TOP_MID, 0, 68);
    lv_obj_set_style_bg_color(ui_diagnostics_scan_button, lv_color_hex(0x303030),
                              LV_PART_MAIN);
    lv_obj_set_style_bg_opa(ui_diagnostics_scan_button, LV_OPA_COVER, LV_PART_MAIN);
    lv_obj_set_style_border_width(ui_diagnostics_scan_button, 0, LV_PART_MAIN);
    lv_obj_set_style_radius(ui_diagnostics_scan_button, 10, LV_PART_MAIN);

    lv_obj_t *scan_label = lv_label_create(ui_diagnostics_scan_button);
    lv_label_set_text(scan_label, "SCAN CODES");
    lv_obj_set_style_text_color(scan_label, white, LV_PART_MAIN);
    lv_obj_set_style_text_font(scan_label, &lv_font_montserrat_14, LV_PART_MAIN);
    lv_obj_center(scan_label);

    lv_obj_t *scroll = lv_obj_create(tile);
    lv_obj_set_size(scroll, 418, 330);
    lv_obj_set_pos(scroll, 24, 122);
    lv_obj_set_style_bg_color(scroll, lv_color_hex(0x101010), LV_PART_MAIN);
    lv_obj_set_style_bg_opa(scroll, LV_OPA_COVER, LV_PART_MAIN);
    lv_obj_set_style_border_color(scroll, lv_color_hex(0x454545), LV_PART_MAIN);
    lv_obj_set_style_border_width(scroll, 1, LV_PART_MAIN);
    lv_obj_set_style_radius(scroll, 12, LV_PART_MAIN);
    lv_obj_set_style_pad_all(scroll, 12, LV_PART_MAIN);
    lv_obj_set_scroll_dir(scroll, LV_DIR_VER);
    lv_obj_set_scrollbar_mode(scroll, LV_SCROLLBAR_MODE_AUTO);

    ui_diagnostics_text_label = lv_label_create(scroll);
    lv_label_set_text(ui_diagnostics_text_label, "Open this page to scan the ECU.");
    lv_label_set_long_mode(ui_diagnostics_text_label, LV_LABEL_LONG_WRAP);
    lv_obj_set_width(ui_diagnostics_text_label, 390);
    lv_obj_set_style_text_color(ui_diagnostics_text_label, white, LV_PART_MAIN);
    lv_obj_set_style_text_font(ui_diagnostics_text_label, &lv_font_montserrat_16,
                               LV_PART_MAIN);
    lv_obj_set_style_text_line_space(ui_diagnostics_text_label, 4, LV_PART_MAIN);
    lv_obj_clear_flag(ui_diagnostics_text_label,
                      LV_OBJ_FLAG_CLICKABLE | LV_OBJ_FLAG_SCROLLABLE);
}

void ui_Screen1_screen_init(void)
{
    lambda_mode = false;
    last_boost_page_tap = 0;

    ui_Screen1 = lv_obj_create(NULL);
    lv_obj_set_style_bg_color(ui_Screen1, lv_color_black(), LV_PART_MAIN);
    lv_obj_set_style_bg_opa(ui_Screen1, LV_OPA_COVER, LV_PART_MAIN);
    lv_obj_set_style_border_width(ui_Screen1, 0, LV_PART_MAIN);
    lv_obj_set_style_pad_all(ui_Screen1, 0, LV_PART_MAIN);

    ui_tileview = lv_tileview_create(ui_Screen1);
    lv_obj_set_size(ui_tileview, DISPLAY_WIDTH, DISPLAY_HEIGHT);
    lv_obj_set_pos(ui_tileview, 0, 0);
    lv_obj_set_scroll_dir(ui_tileview, LV_DIR_HOR);
    lv_obj_set_scrollbar_mode(ui_tileview, LV_SCROLLBAR_MODE_OFF);
    lv_obj_set_style_bg_color(ui_tileview, lv_color_black(), LV_PART_MAIN);
    lv_obj_set_style_bg_opa(ui_tileview, LV_OPA_COVER, LV_PART_MAIN);
    lv_obj_set_style_border_width(ui_tileview, 0, LV_PART_MAIN);
    lv_obj_set_style_pad_all(ui_tileview, 0, LV_PART_MAIN);

    lv_obj_t *rpm_tile = lv_tileview_add_tile(ui_tileview, 0, 0, LV_DIR_RIGHT);
    lv_obj_t *boost_tile = lv_tileview_add_tile(
        ui_tileview, 1, 0, LV_DIR_LEFT | LV_DIR_RIGHT);
    lv_obj_t *temperature_tile = lv_tileview_add_tile(
        ui_tileview, 2, 0, LV_DIR_LEFT | LV_DIR_RIGHT);
    lv_obj_t *accel_tile = lv_tileview_add_tile(
        ui_tileview, 3, 0, LV_DIR_LEFT | LV_DIR_RIGHT);
    lv_obj_t *diagnostics_tile = lv_tileview_add_tile(
        ui_tileview, 4, 0, LV_DIR_LEFT);
    create_rpm_page(rpm_tile);
    create_boost_page(boost_tile);
    create_temperature_page(temperature_tile);
    create_accel_page(accel_tile);
    create_diagnostics_page(diagnostics_tile);
    lv_obj_set_tile_id(ui_tileview, 1, 0, LV_ANIM_OFF);
}

void ui_Screen1_screen_destroy(void)
{
    if (ui_Screen1) {
        lv_obj_del(ui_Screen1);
    }

    ui_Screen1 = NULL;
    ui_rpm_page = NULL;
    ui_boost_page = NULL;
    ui_temperature_page = NULL;
    ui_accel_page = NULL;
    ui_diagnostics_page = NULL;
    ui_diagnostics_scan_button = NULL;
    ui_accel_time_label = NULL;
    ui_accel_status_label = NULL;
    ui_accel_speed_label = NULL;
    ui_diagnostics_text_label = NULL;
    ui_tileview = NULL;
    ui_tach_background = NULL;
    ui_tach_meter = NULL;
    ui_boost_meter = NULL;
    ui_label_gear_value = NULL;
    ui_tach_progress = NULL;
    ui_label_boost_value = NULL;
    ui_boost_needle = NULL;
    ui_label_mixture_title = NULL;
    ui_label_mixture_value = NULL;
    ui_label_target_title = NULL;
    ui_label_target_value = NULL;
    ui_label_coolant_temp_value = NULL;
    ui_label_oil_temp_value = NULL;
    ui_rev_limit_minus_button = NULL;
    ui_rev_limit_plus_button = NULL;
    ui_coolant_temp_meter = NULL;
    ui_oil_temp_meter = NULL;
    ui_coolant_temp_needle = NULL;
    ui_oil_temp_needle = NULL;
    ui_label_boost_title = NULL;
    ui_label_coolant_title = NULL;
    ui_label_oil_title = NULL;
    ui_rev_limit_panel = NULL;
    ui_rev_limit_value = NULL;
    ui_rev_limit_status = NULL;
    ui_tach_redline = NULL;
}
