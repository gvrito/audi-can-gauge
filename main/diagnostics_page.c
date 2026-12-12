#include "diagnostics_page.h"

#include "canbus.h"
#include "lvgl.h"
#include "ui.h"

#include <stdint.h>
#include <stdio.h>

static bool page_was_active;
static uint32_t displayed_generation = UINT32_MAX;
static can_dtc_snapshot_t latest_snapshot;
static char diagnostics_text[4096];

static void append_text(size_t *used, const char *text)
{
    if (*used >= sizeof(diagnostics_text) - 1) {
        return;
    }

    // Append only into the remaining space so a large ECU response cannot
    // write past the fixed display buffer.
    int written = snprintf(diagnostics_text + *used,
                           sizeof(diagnostics_text) - *used, "%s", text);
    if (written > 0) {
        size_t remaining = sizeof(diagnostics_text) - *used;
        *used += (size_t)written < remaining ? (size_t)written : remaining - 1;
    }
}

static void format_dtc_code(uint32_t code, uint8_t code_width, uint8_t status,
                            char *text, size_t text_size)
{
    // UDS codes are three-byte hexadecimal values; OBD-II codes use P/C/B/U.
    if (code_width == 3) {
        snprintf(text, text_size, "%06lX  ST:%02X\n",
                 (unsigned long)(code & 0xFFFFFFU), (unsigned)status);
        return;
    }

    static const char prefixes[] = {'P', 'C', 'B', 'U'};
    // In a two-byte OBD code, the top bits choose P/C/B/U and the next
    // two bits form its first digit; the remaining bits are hexadecimal.
    uint8_t first = (uint8_t)(code >> 8);
    uint8_t second = (uint8_t)code;
    snprintf(text, text_size, "%c%u%X%X%X\n",
             prefixes[(first >> 6) & 0x03U],
             (unsigned)((first >> 4) & 0x03U),
             (unsigned)(first & 0x0FU),
             (unsigned)(second >> 4),
             (unsigned)(second & 0x0FU));
}

static void format_diagnostics(const can_dtc_snapshot_t *snapshot)
{
    static const char *const headings[CAN_DTC_CATEGORY_COUNT] = {
        "STORED CODES (MODE 03)\n",
        "PENDING CODES (MODE 07)\n",
        "PERMANENT CODES (MODE 0A)\n",
        "UDS CODES (STATUS MASK FF)\n"
    };
    size_t used = 0;
    diagnostics_text[0] = '\0';

    append_text(&used, snapshot->scanning ? "SCANNING ECU...\n\n"
                                          : "ENGINE ECU - READ ONLY\n\n");

    if (snapshot->unavailable) {
        append_text(&used, "ECU SCAN UNAVAILABLE\n\n");
        append_text(&used, "CAN is listen-only. Active CAN requests are required "
                           "to read fault codes.\n");
        ui_set_diagnostics_text(diagnostics_text);
        return;
    }

    // The headings use the same order as the scanner's four result categories.
    for (size_t category_index = 0;
         category_index < CAN_DTC_CATEGORY_COUNT;
         category_index++) {
        const can_dtc_category_t *category =
            &snapshot->categories[category_index];
        append_text(&used, headings[category_index]);

        switch (category->status) {
            case CAN_DTC_NOT_SCANNED:
                append_text(&used, "Waiting to scan\n\n");
                break;
            case CAN_DTC_SCANNING:
                append_text(&used, "Reading ECU...\n\n");
                break;
            case CAN_DTC_COMPLETE:
                if (category->count == 0) {
                    append_text(&used, "No codes\n");
                } else {
                    for (uint8_t code_index = 0; code_index < category->count;
                         code_index++) {
                        char code_text[20];
                        format_dtc_code(category->codes[code_index],
                                        category->code_width,
                                        category->status_bytes[code_index],
                                        code_text, sizeof(code_text));
                        append_text(&used, code_text);
                    }
                }
                if (category->truncated) {
                    append_text(&used, "List truncated\n");
                }
                append_text(&used, "\n");
                break;
            case CAN_DTC_NO_RESPONSE:
                append_text(&used, "No ECU response\n\n");
                break;
            case CAN_DTC_UNSUPPORTED:
                append_text(&used, "Not supported by ECU\n\n");
                break;
            case CAN_DTC_INVALID_RESPONSE:
                append_text(&used, "Invalid ECU response\n\n");
                break;
        }
    }

    ui_set_diagnostics_text(diagnostics_text);
}

static void scan_button_event(lv_event_t *event)
{
    (void)event;
    canbus_request_dtc_scan();
    canbus_get_dtc_snapshot(&latest_snapshot);
    displayed_generation = latest_snapshot.generation;
    format_diagnostics(&latest_snapshot);
}

void diagnostics_page_bind_events(void)
{
    lv_obj_add_event_cb(ui_diagnostics_scan_button, scan_button_event,
                        LV_EVENT_CLICKED, NULL);
}

void diagnostics_page_update(void)
{
    bool page_active = ui_is_diagnostics_page_active();
    if (!page_active) {
        // Leaving and reopening the page should trigger a new scan.
        page_was_active = false;
    } else if (!page_was_active) {
        page_was_active = true;
        // Opening the page starts a fresh read-only scan.
        canbus_request_dtc_scan();
    }

    canbus_get_dtc_snapshot(&latest_snapshot);
    if (latest_snapshot.generation != displayed_generation) {
        // Reformat only when CAN has published a changed scan result.
        displayed_generation = latest_snapshot.generation;
        format_diagnostics(&latest_snapshot);
    }
}
