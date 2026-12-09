#include "odometer.h"
#include "nvs_flash.h"
#include "nvs.h"
#include "esp_log.h"
#include "esp_crc.h"
#define ODOMETER_NAMESPACE "odometer"
#define ODOMETER_SLOT_A_KEY "odo_a"
#define ODOMETER_SLOT_B_KEY "odo_b"
#define ODOMETER_SAVE_INTERVAL_METERS 100

static const char *TAG = "ODOMETER";

typedef struct {
    // Each NVS slot stores distance, a sequence number, and a CRC for recovery.
    uint64_t meters;
    uint32_t version;
    uint32_t crc;
} odo_record_t;

static nvs_handle_t odo_handle;

static uint64_t total_meters = 3701491; // Fallback distance if NVS has no valid record.
static uint64_t last_saved_meters = 0;
static uint32_t current_version = 0;
static bool use_slot_a = true;

// The CRC covers the meter total and version, but not the CRC field itself.
static uint32_t calculate_record_crc(const odo_record_t *record)
{
    return esp_crc32_le(0,
                        (const uint8_t *)record,
                        sizeof(odo_record_t) - sizeof(uint32_t));
}

static bool record_is_valid(const odo_record_t *record)
{
    return calculate_record_crc(record) == record->crc;
}

static bool read_valid_record(const char *key, odo_record_t *record)
{
    size_t record_size = sizeof(*record);
    esp_err_t err = nvs_get_blob(odo_handle, key, record, &record_size);
    if (err == ESP_ERR_NVS_NOT_FOUND) {
        return false;
    }
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "Cannot read %s: %s", key, esp_err_to_name(err));
        return false;
    }
    if (record_size != sizeof(*record) || !record_is_valid(record)) {
        ESP_LOGW(TAG, "Ignoring invalid odometer record in %s", key);
        return false;
    }

    return true;
}

void odometer_init(void)
{
    // Two alternating records let startup recover from an interrupted write.
    esp_err_t err = nvs_flash_init();

    if (err == ESP_ERR_NVS_NO_FREE_PAGES ||
        err == ESP_ERR_NVS_NEW_VERSION_FOUND)
    {
        // NVS cannot be used until it is erased and initialized again.
        // This is a whole-partition reset, not just an odometer reset.
        ESP_ERROR_CHECK(nvs_flash_erase());
        ESP_ERROR_CHECK(nvs_flash_init());
    }

    ESP_ERROR_CHECK(nvs_open(ODOMETER_NAMESPACE, NVS_READWRITE, &odo_handle));

    odo_record_t record_a = {0};
    odo_record_t record_b = {0};
    bool valid_a = read_valid_record(ODOMETER_SLOT_A_KEY, &record_a);
    bool valid_b = read_valid_record(ODOMETER_SLOT_B_KEY, &record_b);

    if (valid_a && valid_b) {
        // Pick the newest complete copy; the next save will replace the older one.
        if (record_a.version >= record_b.version) {
            total_meters = record_a.meters;
            current_version = record_a.version;
            use_slot_a = false;
        } else {
            total_meters = record_b.meters;
            current_version = record_b.version;
            use_slot_a = true;
        }
        ESP_LOGI(TAG, "Loaded dual copy: %llu meters (v%u)",
                 total_meters, current_version);
    }
    else if (valid_a) {
        total_meters = record_a.meters;
        current_version = record_a.version;
        use_slot_a = false;
        ESP_LOGW(TAG, "Recovered from slot A only");
    }
    else if (valid_b) {
        total_meters = record_b.meters;
        current_version = record_b.version;
        use_slot_a = true;
        ESP_LOGW(TAG, "Recovered from slot B only");
    }
    else {
        ESP_LOGW(TAG, "No valid record found. Using default: %llu meters",
                 total_meters);
        current_version = 1;
    }

    last_saved_meters = total_meters;
}

void odometer_add_meters(uint32_t meters)
{
    total_meters += meters;
}

static void save_record(void)
{
    odo_record_t record;

    record.meters = total_meters;
    record.version = ++current_version;
    record.crc = calculate_record_crc(&record);

    // Alternate slots so an interrupted write leaves the other copy intact.
    const char *key = use_slot_a ? ODOMETER_SLOT_A_KEY : ODOMETER_SLOT_B_KEY;

    ESP_ERROR_CHECK(nvs_set_blob(odo_handle, key, &record, sizeof(record)));
    ESP_ERROR_CHECK(nvs_commit(odo_handle));

    use_slot_a = !use_slot_a;
    last_saved_meters = total_meters;

    ESP_LOGI(TAG, "Saved %llu meters (v%u) to %s",
             total_meters, record.version, key);
}

void odometer_periodic_save(void)
{
    // Avoid writing flash for every CAN speed update.
    if ((total_meters - last_saved_meters) >= ODOMETER_SAVE_INTERVAL_METERS) {
        save_record();
    }
}

void odometer_force_save(void)
{
    save_record();
}

uint64_t odometer_get_meters(void)
{
    return total_meters;
}

double odometer_get_miles(void)
{
    // One international mile is exactly 1609.344 meters.
    return (double)total_meters / 1609.344;
}