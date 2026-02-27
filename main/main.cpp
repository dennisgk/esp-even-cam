#include <stdio.h>
#include <string.h>

#include <algorithm>
#include <deque>
#include <dirent.h>
#include <errno.h>
#include <string>
#include <sys/stat.h>
#include <vector>

#include "cJSON.h"
#include "esp_camera.h"
#include "esp_crt_bundle.h"
#include "esp_event.h"
#include "esp_heap_caps.h"
#include "esp_http_client.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "esp_psram.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "esp_vfs_fat.h"
#include "esp_wifi.h"
#include "freertos/FreeRTOS.h"
#include "freertos/event_groups.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "mbedtls/base64.h"
#include "nvs_flash.h"

#include "driver/uart.h"
#include "driver/gpio.h"
#include "driver/rtc_io.h"
#include "driver/sdmmc_host.h"
#include "sdkconfig.h"
#include "sdmmc_cmd.h"

#include "esp_bt.h"
#include "esp_bt_defs.h"
#include "esp_bt_main.h"
#include "esp_gap_ble_api.h"
#include "esp_gatt_defs.h"
#include "esp_gattc_api.h"
#include "esp_gatts_api.h"

#include "g1_glasses.hpp"
#include "camera_profile.hpp"
#include "secrets.hpp"

static const char *TAG = "ESP_EVEN_CAM";

#ifndef CONFIG_OPENAI_MODEL
#define CONFIG_OPENAI_MODEL "gpt-4.1-mini"
#endif

#ifndef CONFIG_GLASSES_LEFT_NAME_CONTAINS
#define CONFIG_GLASSES_LEFT_NAME_CONTAINS "G1_59_L"
#endif

#ifndef CONFIG_GLASSES_RIGHT_NAME_CONTAINS
#define CONFIG_GLASSES_RIGHT_NAME_CONTAINS "G1_59_R"
#endif

#ifndef CONFIG_EXTRA_PROMPT_DEFAULT
#define CONFIG_EXTRA_PROMPT_DEFAULT "response should be in text only format (ASCII)"
#endif
// Startup self-test mode:
// 0 = disabled
// 1 = one-time text probe ("OPENAI_OK")
// 2 = one-time camera capture + OpenAI vision request
#define STARTUP_SELF_TEST_MODE 0
// Input mode:
// 0 = serial input ('1' = select, '2' = next)
// 1 = GPIO button input (double-click = select/'1', single-click = next/'2')
#define DEF_INPUT_MODE 1
// Button GPIO for DEF_INPUT_MODE=1. DO NOT use GPIO0 on ESP32-CAM (camera XCLK).
#define DEF_INPUT_GPIO GPIO_NUM_13
// Debug mode:
// 0 = normal app behavior
// 1 = wait 5 seconds, capture one image to SD, skip Wi-Fi/BLE startup
#define DEBUG_5_SEC_CAPTURE 0
// In debug 5-sec mode only: set 1 to avoid touching flash LED GPIO state/hold.
#define DEBUG_5_SEC_SKIP_FLASH_PIN_CONTROL 0
// Discard first N frames before saving (avoids stale first frame).
#define DEBUG_5_SEC_FLUSH_FRAMES 3
// Delay between flush frames.
#define DEBUG_5_SEC_FRAME_SETTLE_MS 120
// Normal app capture: discard first N frames before each capture.
#define APP_CAPTURE_FLUSH_FRAMES 3
// Delay between flush frames for normal app captures.
#define APP_CAPTURE_FRAME_SETTLE_MS 120
// OpenAI image transport:
// 1 = inline base64 data URL in Responses API
// 0 = multipart file upload + file_id
#define OPENAI_USE_BASE64_IMAGE_INPUT 1
// HTTP timeout for OpenAI calls.
#define OPENAI_HTTP_TIMEOUT_MS 240000
// OAIP relay settings
#define OAIP_PASSWORD "1234"
#define OAIP_TYPE "test"
#define OAIP_BASE_URL "https://oaip.kountouris.org"
#define OAIP_CHUNK_SIZE 4096
// Larger HTTP buffers help with proxy/CDN response headers.
#define OAIP_HTTP_BUFFER_SIZE 8192
#define OAIP_HTTP_BUFFER_SIZE_TX 4096
// Safety watchdog for stuck chat state (seconds).
#define CHAT_RUNNING_WATCHDOG_SECONDS (1800)
// On connection-reset style upload failures, increase JPEG quality value (more compression)
// by this step and retry with a fresh capture.
#define ADAPTIVE_JPEG_STEP_ON_RESET 2
#define ADAPTIVE_JPEG_MAX_QUALITY 30

static constexpr const char *kWifiSsid = "Dennys iPhone";
static constexpr const char *kWifiPass = "denny123";

//static constexpr const char *kWifiSsid = "LAPTOP-EI5K5P61 2927";
//static constexpr const char *kWifiPass = "791N-q14";

static constexpr int kAnswerBytesBudget = 64 * 1024;
static constexpr int kAnswerMaxEntries = 24;
static constexpr size_t kScreenChunkChars = 150;
static constexpr size_t kFsTextMaxBytes = 32 * 1024;
static constexpr size_t kFsFileWrapCols = 40;
// Total FS file page should be <= 5 lines including header, so body is 4 lines.
static constexpr int kFsFileMaxLinesPerPage = 4;
// Body chars only (header excluded) so full rendered screen stays under ~250 chars.
static constexpr size_t kFsFileMaxBodyCharsPerPage = 220;
static constexpr const char *kSdMountPoint = "/sdcard";
static constexpr const char *kFsRootDir = "/sdcard/FS";
static constexpr const char *kFsUiRoot = "/FS";
static constexpr const char *kImagesDir = "/sdcard/IMAGES";
static constexpr const char *kResponsesDir = "/sdcard/FS/RESPONSES";

// AI Thinker ESP32-CAM pins
#define PWDN_GPIO_NUM 32
#define RESET_GPIO_NUM -1
#define XCLK_GPIO_NUM 0
#define SIOD_GPIO_NUM 26
#define SIOC_GPIO_NUM 27
#define Y9_GPIO_NUM 35
#define Y8_GPIO_NUM 34
#define Y7_GPIO_NUM 39
#define Y6_GPIO_NUM 36
#define Y5_GPIO_NUM 21
#define Y4_GPIO_NUM 19
#define Y3_GPIO_NUM 18
#define Y2_GPIO_NUM 5
#define VSYNC_GPIO_NUM 25
#define HREF_GPIO_NUM 23
#define PCLK_GPIO_NUM 22
#define FLASH_LED_GPIO_NUM 4

// Note: GPIO0 is camera XCLK on ESP32-CAM. If selected for input mode, camera must be
// re-initialized only during capture windows.

static EventGroupHandle_t g_wifi_events;
static constexpr int WIFI_CONNECTED_BIT = BIT0;

static SemaphoreHandle_t g_state_lock;

enum class UiPage {
    Home = 0,
    State,
    LastAnswer,
    ChatCountdown,
    FsBrowser,
    FsFile,
};

struct FsEntry {
    std::string name;
    std::string abs_path;
    bool is_dir = false;
};

struct AppState {
    UiPage page = UiPage::Home;
    int home_cursor = 0;      // 0=Chat,1=State,2=Last Answer,3=FS,4=Hide,5=Reboot
    int answer_page = 0;
    int fs_cursor = 0;
    int fs_file_page = 0;
    int countdown = 0;
    bool wifi_connected = false;
    bool chat_running = false;
    bool ble_connected = false;
    bool sd_ready = false;
    bool hidden_display = false;
    int64_t chat_started_us = 0;
    std::string chat_status_text;
    std::string last_error;
    std::string extra_prompt = CONFIG_EXTRA_PROMPT_DEFAULT;
    std::string fs_current_path = "/FS";
    std::string fs_file_name;
    std::string fs_file_text;
    std::vector<std::string> fs_file_pages;
    std::deque<std::string> answers;
    size_t answer_bytes = 0;
};

static AppState g_app;

static esp_ble_scan_params_t g_scan_params = {
    .scan_type = BLE_SCAN_TYPE_ACTIVE,
    .own_addr_type = BLE_ADDR_TYPE_PUBLIC,
    .scan_filter_policy = BLE_SCAN_FILTER_ALLOW_ALL,
    .scan_interval = 0x50,
    .scan_window = 0x30,
    .scan_duplicate = BLE_SCAN_DUPLICATE_DISABLE,
};

static esp_gatt_if_t g_gattc_if = ESP_GATT_IF_NONE;
static g1_glasses_conn_t g_glasses_left;
static g1_glasses_conn_t g_glasses_right;
static bool g_scan_active = false;
static bool g_scan_starting = false;
static bool g_scan_stopping = false;
static esp_gatt_if_t g_gatts_if = ESP_GATT_IF_NONE;

static std::string g_last_sent_screen;
static bool g_startup_self_test_done = false;
static bool g_startup_self_test_running = false;
static std::vector<FsEntry> g_fs_entries;
static uint32_t g_capture_index = 1;
static uint32_t g_response_index = 1;
static sdmmc_card_t *g_sd_card = nullptr;
static bool g_sd_mounted = false;
static bool g_camera_ready = false;
static int g_runtime_jpeg_quality = CAM_PRIMARY_JPEG_QUALITY;
#if DEF_INPUT_MODE == 1
static volatile bool g_input_pause = false;
#endif

typedef enum {
    ST_SCAN = 0,
    ST_CONNECT_LEFT,
    ST_CONNECT_RIGHT,
    ST_READY,
} orchestrator_state_t;

static orchestrator_state_t g_state = ST_SCAN;

// -------------------- UUIDs (NUS) mirror even-watch --------------------
static const uint8_t UUID_NUS_SERVICE[16] = {
    0x9e,0xca,0xdc,0x24,0x0e,0xe5,0xa9,0xe0,0x93,0xf3,0xa3,0xb5,0x01,0x00,0x40,0x6e
};
static const uint8_t UUID_NUS_TX[16] = {
    0x9e,0xca,0xdc,0x24,0x0e,0xe5,0xa9,0xe0,0x93,0xf3,0xa3,0xb5,0x02,0x00,0x40,0x6e
};
static const uint8_t UUID_NUS_RX[16] = {
    0x9e,0xca,0xdc,0x24,0x0e,0xe5,0xa9,0xe0,0x93,0xf3,0xa3,0xb5,0x03,0x00,0x40,0x6e
};

// -------------------- GATTS mirror even-watch --------------------
static uint16_t g_handle_svc = 0;
static uint16_t g_handle_tx = 0;
static uint16_t g_handle_rx = 0;
static uint16_t g_handle_cccd = 0;
static bool g_gatts_connected = false;
static uint16_t g_gatts_conn_id = 0;
static bool g_tx_notify_enabled = false;

enum {
    IDX_SVC,
    IDX_TX_CHAR,
    IDX_TX_VAL,
    IDX_TX_CCCD,
    IDX_RX_CHAR,
    IDX_RX_VAL,
    IDX_NB,
};

static uint16_t g_attr_handle_table[IDX_NB];
static const uint16_t PRIMARY_SERVICE_UUID = ESP_GATT_UUID_PRI_SERVICE;
static const uint16_t CHAR_DECL_UUID = ESP_GATT_UUID_CHAR_DECLARE;
static const uint16_t CCCD_UUID = ESP_GATT_UUID_CHAR_CLIENT_CONFIG;
static const uint8_t CHAR_PROP_NOTIFY = ESP_GATT_CHAR_PROP_BIT_NOTIFY;
static const uint8_t CHAR_PROP_WRITE = ESP_GATT_CHAR_PROP_BIT_WRITE | ESP_GATT_CHAR_PROP_BIT_WRITE_NR;
static uint16_t zero = 0;
static uint8_t g_tx_value[20] = {0};

static const esp_gatts_attr_db_t g_gatts_db[IDX_NB] = {
    [IDX_SVC] = {
        {ESP_GATT_AUTO_RSP},
        {ESP_UUID_LEN_16, (uint8_t *)&PRIMARY_SERVICE_UUID, ESP_GATT_PERM_READ,
         ESP_UUID_LEN_128, ESP_UUID_LEN_128, (uint8_t *)UUID_NUS_SERVICE}
    },
    [IDX_TX_CHAR] = {
        {ESP_GATT_AUTO_RSP},
        {ESP_UUID_LEN_16, (uint8_t *)&CHAR_DECL_UUID, ESP_GATT_PERM_READ,
         sizeof(uint8_t), sizeof(uint8_t), (uint8_t *)&CHAR_PROP_NOTIFY}
    },
    [IDX_TX_VAL] = {
        {ESP_GATT_AUTO_RSP},
        {ESP_UUID_LEN_128, (uint8_t *)UUID_NUS_TX, ESP_GATT_PERM_READ,
         sizeof(g_tx_value), 0, g_tx_value}
    },
    [IDX_TX_CCCD] = {
        {ESP_GATT_AUTO_RSP},
        {ESP_UUID_LEN_16, (uint8_t *)&CCCD_UUID, ESP_GATT_PERM_READ | ESP_GATT_PERM_WRITE,
         sizeof(uint16_t), sizeof(uint16_t), reinterpret_cast<uint8_t *>(&zero)}
    },
    [IDX_RX_CHAR] = {
        {ESP_GATT_AUTO_RSP},
        {ESP_UUID_LEN_16, (uint8_t *)&CHAR_DECL_UUID, ESP_GATT_PERM_READ,
         sizeof(uint8_t), sizeof(uint8_t), (uint8_t *)&CHAR_PROP_WRITE}
    },
    [IDX_RX_VAL] = {
        {ESP_GATT_AUTO_RSP},
        {ESP_UUID_LEN_128, (uint8_t *)UUID_NUS_RX, ESP_GATT_PERM_WRITE,
         512, 0, nullptr}
    },
};

static esp_ble_adv_params_t g_adv_params = {
    .adv_int_min = 0x20,
    .adv_int_max = 0x40,
    .adv_type = ADV_TYPE_IND,
    .own_addr_type = BLE_ADDR_TYPE_PUBLIC,
    .channel_map = ADV_CHNL_ALL,
    .adv_filter_policy = ADV_FILTER_ALLOW_SCAN_ANY_CON_ANY,
};

static esp_ble_adv_data_t g_adv_data = {
    .set_scan_rsp = false,
    .include_name = true,
    .include_txpower = true,
    .min_interval = 0x10,
    .max_interval = 0x20,
    .appearance = 0x00,
    .manufacturer_len = 0,
    .p_manufacturer_data = nullptr,
    .service_data_len = 0,
    .p_service_data = nullptr,
    .service_uuid_len = 16,
    .p_service_uuid = (uint8_t *)UUID_NUS_SERVICE,
    .flag = (ESP_BLE_ADV_FLAG_GEN_DISC | ESP_BLE_ADV_FLAG_BREDR_NOT_SPT),
};

static bool conn_ready(const g1_glasses_conn_t &c) {
    return c.connected && c.tx_found && c.rx_found;
}

static bool addr_matches(const g1_glasses_conn_t &c, const esp_bd_addr_t bda) {
    return c.have_addr && (memcmp(c.bda, bda, ESP_BD_ADDR_LEN) == 0);
}

static void clear_conn_runtime(g1_glasses_conn_t &c) {
    c.connected = false;
    c.connecting = false;
    c.service_found = false;
    c.tx_found = false;
    c.rx_found = false;
    c.tx_handle = 0;
    c.rx_handle = 0;
}

static void lock_state() { xSemaphoreTake(g_state_lock, portMAX_DELAY); }
static void unlock_state() { xSemaphoreGive(g_state_lock); }

static std::string status_word_locked() {
    if (g_app.chat_running) return "Running";
    return g_app.wifi_connected ? "Connected" : "Disconnected";
}

static bool is_connect_reset_error(const std::string &err) {
    return err.find("ESP_ERR_HTTP_CONNECT") != std::string::npos ||
           err.find("connection reset by peer") != std::string::npos ||
           err.find("Software caused connection abort") != std::string::npos;
}

static void increase_runtime_jpeg_quality() {
    int next = g_runtime_jpeg_quality + ADAPTIVE_JPEG_STEP_ON_RESET;
    if (next > ADAPTIVE_JPEG_MAX_QUALITY) next = ADAPTIVE_JPEG_MAX_QUALITY;
    if (next != g_runtime_jpeg_quality) {
        g_runtime_jpeg_quality = next;
        ESP_LOGW(TAG, "Adaptive JPEG quality increased to %d after connect reset", g_runtime_jpeg_quality);
    }
}

static bool remount_sd_card(const char *reason);
static camera_fb_t *capture_frame_with_flush(int flush_frames, int settle_ms);
static void release_camera_after_capture();

static void push_answer_locked(const std::string &answer) {
    if (answer.empty()) return;
    g_app.answers.push_back(answer);
    g_app.answer_bytes += answer.size();

    while (!g_app.answers.empty() &&
           (g_app.answer_bytes > static_cast<size_t>(kAnswerBytesBudget) ||
            static_cast<int>(g_app.answers.size()) > kAnswerMaxEntries)) {
        g_app.answer_bytes -= g_app.answers.front().size();
        g_app.answers.pop_front();
    }

    g_app.answer_page = 0;
}

static std::vector<std::string> paginate_text(const std::string &text, size_t chunk_size) {
    std::vector<std::string> pages;
    if (text.empty()) {
        pages.push_back("No answers yet.");
        return pages;
    }

    size_t pos = 0;
    while (pos < text.size()) {
        size_t end = std::min(pos + chunk_size, text.size());
        pages.emplace_back(text.substr(pos, end - pos));
        pos = end;
    }

    if (pages.empty()) pages.push_back("No answers yet.");
    return pages;
}

static int page_count_for_text(const std::string &text, size_t chunk_size) {
    if (chunk_size == 0) return 1;
    if (text.empty()) return 1;
    return static_cast<int>((text.size() + chunk_size - 1) / chunk_size);
}

static std::string page_slice_for_text(const std::string &text, size_t chunk_size, int index) {
    if (text.empty()) return "No answers yet.";
    int pages = page_count_for_text(text, chunk_size);
    if (index < 0) index = 0;
    if (index >= pages) index = 0;
    size_t start = static_cast<size_t>(index) * chunk_size;
    size_t end = std::min(start + chunk_size, text.size());
    return text.substr(start, end - start);
}

static std::vector<std::string> wrap_text_lines(const std::string &text, size_t max_cols) {
    std::vector<std::string> lines;
    if (max_cols == 0) {
        lines.push_back(text);
        return lines;
    }

    size_t pos = 0;
    while (pos <= text.size()) {
        size_t nl = text.find('\n', pos);
        bool has_nl = (nl != std::string::npos);
        std::string raw = has_nl ? text.substr(pos, nl - pos) : text.substr(pos);

        if (raw.empty()) {
            lines.push_back("");
        } else {
            std::string cur;
            size_t i = 0;
            while (i < raw.size()) {
                while (i < raw.size() && raw[i] == ' ') i++;
                if (i >= raw.size()) break;

                size_t j = i;
                while (j < raw.size() && raw[j] != ' ') j++;
                std::string word = raw.substr(i, j - i);

                while (word.size() > max_cols) {
                    if (!cur.empty()) {
                        lines.push_back(cur);
                        cur.clear();
                    }
                    lines.push_back(word.substr(0, max_cols));
                    word.erase(0, max_cols);
                }

                if (cur.empty()) {
                    cur = word;
                } else if (cur.size() + 1 + word.size() <= max_cols) {
                    cur.push_back(' ');
                    cur += word;
                } else {
                    lines.push_back(cur);
                    cur = word;
                }
                i = j;
            }
            if (!cur.empty()) lines.push_back(cur);
            if (lines.empty()) lines.push_back("");
        }

        if (!has_nl) break;
        pos = nl + 1;
    }
    if (lines.empty()) lines.push_back("");
    return lines;
}

static std::vector<std::string> build_fs_pages(const std::string &text, size_t wrap_cols, int max_lines_per_page, size_t max_chars_per_page) {
    std::vector<std::string> wrapped = wrap_text_lines(text, wrap_cols);
    std::vector<std::string> pages;
    std::string cur;
    int lines = 0;

    for (const std::string &line : wrapped) {
        size_t extra = line.size() + (lines > 0 ? 1 : 0);  // '\n' between lines
        if (lines >= max_lines_per_page || (!cur.empty() && cur.size() + extra > max_chars_per_page)) {
            pages.push_back(cur);
            cur.clear();
            lines = 0;
        }
        if (lines > 0) cur.push_back('\n');
        cur += line;
        lines++;
    }

    if (!cur.empty()) pages.push_back(cur);
    if (pages.empty()) pages.push_back("(empty file)");
    return pages;
}

static int wrapped_page_count_for_text(const std::string &text, size_t max_cols, int lines_per_page) {
    if (lines_per_page <= 0) return 1;
    std::vector<std::string> lines = wrap_text_lines(text, max_cols);
    return std::max(1, static_cast<int>((lines.size() + static_cast<size_t>(lines_per_page) - 1) / static_cast<size_t>(lines_per_page)));
}

static std::string wrapped_page_slice_for_text(const std::string &text, size_t max_cols, int lines_per_page, int page_index) {
    std::vector<std::string> lines = wrap_text_lines(text, max_cols);
    int total_pages = wrapped_page_count_for_text(text, max_cols, lines_per_page);
    if (page_index < 0) page_index = 0;
    if (page_index >= total_pages) page_index = 0;
    size_t start = static_cast<size_t>(page_index) * static_cast<size_t>(lines_per_page);
    size_t end = std::min(lines.size(), start + static_cast<size_t>(lines_per_page));
    std::string out;
    for (size_t i = start; i < end; ++i) {
        out += lines[i];
        if (i + 1 < end) out += "\n";
    }
    return out;
}

static bool ensure_dir(const char *path) {
    struct stat st = {};
    if (stat(path, &st) == 0) return S_ISDIR(st.st_mode);
    return mkdir(path, 0777) == 0 || errno == EEXIST;
}

static bool ensure_dir_recursive(const char *path) {
    if (!path || !path[0]) return false;
    std::string p(path);
    if (p.back() == '/' && p.size() > 1) p.pop_back();
    if (p.empty()) return false;

    size_t pos = 0;
    while (true) {
        pos = p.find('/', pos + 1);
        std::string part = (pos == std::string::npos) ? p : p.substr(0, pos);
        if (part.empty()) {
            if (pos == std::string::npos) break;
            continue;
        }
        if (!ensure_dir(part.c_str())) {
            ESP_LOGW(TAG, "mkdir failed for %s errno=%d", part.c_str(), errno);
            return false;
        }
        if (pos == std::string::npos) break;
    }
    return true;
}

static bool has_suffix(const std::string &s, const std::string &suffix) {
    if (suffix.size() > s.size()) return false;
    return s.compare(s.size() - suffix.size(), suffix.size(), suffix) == 0;
}

static uint32_t scan_next_index(const char *dir_path, const char *prefix, const char *suffix) {
    DIR *dir = opendir(dir_path);
    if (!dir) return 1;

    uint32_t max_idx = 0;
    const std::string pfx(prefix);
    const std::string sfx(suffix);

    struct dirent *ent = nullptr;
    while ((ent = readdir(dir)) != nullptr) {
        const std::string name(ent->d_name);
        if (name.size() <= pfx.size() + sfx.size()) continue;
        if (name.rfind(pfx, 0) != 0) continue;
        if (!has_suffix(name, sfx)) continue;

        const size_t num_start = pfx.size();
        const size_t num_end = name.size() - sfx.size();
        bool all_digits = true;
        for (size_t i = num_start; i < num_end; ++i) {
            if (name[i] < '0' || name[i] > '9') {
                all_digits = false;
                break;
            }
        }
        if (!all_digits) continue;

        unsigned long idx = strtoul(name.substr(num_start, num_end - num_start).c_str(), nullptr, 10);
        if (idx > max_idx) max_idx = static_cast<uint32_t>(idx);
    }
    closedir(dir);
    return max_idx + 1;
}

static bool save_buffer_to_file(const std::string &path, const uint8_t *buf, size_t len) {
    FILE *f = fopen(path.c_str(), "wb");
    if (!f) return false;
    size_t written = fwrite(buf, 1, len, f);
    fclose(f);
    return written == len;
}

static bool save_text_to_file(const std::string &path, const std::string &text) {
    FILE *f = fopen(path.c_str(), "wb");
    if (!f) return false;
    size_t written = fwrite(text.data(), 1, text.size(), f);
    fclose(f);
    return written == text.size();
}

static bool save_capture_to_sd(const uint8_t *jpg, size_t jpg_len, std::string &saved_path_out, std::string &error_out) {
    if (!ensure_dir_recursive(kImagesDir)) {
        if (!remount_sd_card("ensure /IMAGES failed") || !ensure_dir_recursive(kImagesDir)) {
            error_out = "failed to ensure /IMAGES";
            return false;
        }
    }
    uint32_t idx = g_capture_index++;
    char name[64];
    snprintf(name, sizeof(name), "capture_%lu.jpeg", static_cast<unsigned long>(idx));
    std::string path = std::string(kImagesDir) + "/" + name;
    if (!save_buffer_to_file(path, jpg, jpg_len)) {
        ESP_LOGW(TAG, "capture write failed %s errno=%d", path.c_str(), errno);
        if (!remount_sd_card("capture write failed") || !save_buffer_to_file(path, jpg, jpg_len)) {
            error_out = "failed writing image to SD";
            return false;
        }
    }
    saved_path_out = path;
    return true;
}

static bool save_response_to_sd(const std::string &text, std::string &saved_path_out, std::string &error_out) {
    if (!ensure_dir_recursive(kResponsesDir)) {
        if (!remount_sd_card("ensure /FS/RESPONSES failed") || !ensure_dir_recursive(kResponsesDir)) {
            error_out = "failed to ensure /FS/RESPONSES";
            return false;
        }
    }
    uint32_t idx = g_response_index++;
    char name[64];
    snprintf(name, sizeof(name), "resp_%lu.txt", static_cast<unsigned long>(idx));
    std::string path = std::string(kResponsesDir) + "/" + name;
    if (!save_text_to_file(path, text)) {
        ESP_LOGW(TAG, "response write failed %s errno=%d", path.c_str(), errno);
        if (!remount_sd_card("response write failed") || !save_text_to_file(path, text)) {
            error_out = "failed writing response to SD";
            return false;
        }
    }
    saved_path_out = path;
    return true;
}

static void force_camera_led_off() {
    gpio_reset_pin((gpio_num_t)FLASH_LED_GPIO_NUM);
    gpio_set_direction((gpio_num_t)FLASH_LED_GPIO_NUM, GPIO_MODE_OUTPUT);
    gpio_set_level((gpio_num_t)FLASH_LED_GPIO_NUM, 0);
    rtc_gpio_hold_en((gpio_num_t)FLASH_LED_GPIO_NUM);
}

static std::string fs_abs_from_ui_path(const std::string &ui_path) {
    if (ui_path == "/fs" || ui_path == "/FS") return kFsRootDir;
    return std::string(kSdMountPoint) + ui_path;
}

static std::string fs_ui_path_from_abs(const std::string &abs_path) {
    const std::string root(kFsRootDir);
    if (abs_path == root) return kFsUiRoot;
    if (abs_path.rfind(root + "/", 0) == 0) return std::string(kFsUiRoot) + abs_path.substr(root.size());
    return kFsUiRoot;
}

static std::vector<FsEntry> fs_read_entries(const std::string &abs_dir) {
    std::vector<FsEntry> out;
    FsEntry up;
    up.name = "..";
    size_t cut = abs_dir.find_last_of('/');
    std::string parent = (cut == std::string::npos) ? std::string(kFsRootDir) : abs_dir.substr(0, cut);
    if (parent.size() < strlen(kFsRootDir)) parent = kFsRootDir;
    up.abs_path = parent;
    up.is_dir = true;
    out.push_back(up);

    (void)ensure_dir(abs_dir.c_str());

    DIR *dir = opendir(abs_dir.c_str());
    if (!dir) {
        int e = errno;
        ESP_LOGW(TAG, "opendir failed for %s errno=%d", abs_dir.c_str(), e);
        if (remount_sd_card("opendir failed")) {
            dir = opendir(abs_dir.c_str());
        }
    }
    if (!dir) return out;

    std::vector<FsEntry> dirs;
    std::vector<FsEntry> files;
    struct dirent *ent = nullptr;
    while ((ent = readdir(dir)) != nullptr) {
        if (strcmp(ent->d_name, ".") == 0 || strcmp(ent->d_name, "..") == 0) continue;
        FsEntry e;
        e.name = ent->d_name;
        e.abs_path = abs_dir + "/" + e.name;

        struct stat st = {};
        if (stat(e.abs_path.c_str(), &st) == 0 && S_ISDIR(st.st_mode)) e.is_dir = true;
        if (e.is_dir) dirs.push_back(e);
        else files.push_back(e);
    }
    closedir(dir);

    auto cmp_name = [](const FsEntry &a, const FsEntry &b) { return a.name < b.name; };
    std::sort(dirs.begin(), dirs.end(), cmp_name);
    std::sort(files.begin(), files.end(), cmp_name);
    out.insert(out.end(), dirs.begin(), dirs.end());
    out.insert(out.end(), files.begin(), files.end());
    return out;
}

static std::string fs_read_text_limited(const std::string &abs_path) {
    FILE *f = fopen(abs_path.c_str(), "rb");
    if (!f) {
        ESP_LOGW(TAG, "fopen failed for %s errno=%d", abs_path.c_str(), errno);
        if (remount_sd_card("fopen text failed")) {
            f = fopen(abs_path.c_str(), "rb");
        }
    }
    if (!f) return "Failed to open file.";

    std::string out;
    out.reserve(2048);
    char buf[256];
    size_t total = 0;
    while (true) {
        size_t n = fread(buf, 1, sizeof(buf), f);
        if (n == 0) break;
        total += n;
        size_t remaining = (out.size() < kFsTextMaxBytes) ? (kFsTextMaxBytes - out.size()) : 0;
        if (remaining > 0) {
            size_t cp = std::min(remaining, n);
            out.append(buf, cp);
        }
        if (total >= kFsTextMaxBytes) break;
    }
    if (ferror(f)) {
        fclose(f);
        ESP_LOGW(TAG, "fread failed for %s errno=%d", abs_path.c_str(), errno);
        if (remount_sd_card("fread text failed")) {
            f = fopen(abs_path.c_str(), "rb");
            if (!f) return "Failed to open file.";
            out.clear();
            total = 0;
            while (true) {
                size_t n = fread(buf, 1, sizeof(buf), f);
                if (n == 0) break;
                total += n;
                size_t remaining = (out.size() < kFsTextMaxBytes) ? (kFsTextMaxBytes - out.size()) : 0;
                if (remaining > 0) {
                    size_t cp = std::min(remaining, n);
                    out.append(buf, cp);
                }
                if (total >= kFsTextMaxBytes) break;
            }
        }
    }
    fclose(f);

    if (out.empty()) return "(empty file)";

    // Normalize for glasses text rendering:
    // - drop NUL bytes (common in UTF-16LE text files)
    // - normalize CRLF/CR to LF
    // - convert tabs to spaces
    // - keep printable ASCII and newlines
    std::string norm;
    norm.reserve(out.size());
    for (size_t i = 0; i < out.size(); ++i) {
        unsigned char uc = static_cast<unsigned char>(out[i]);
        if (uc == 0x00) continue;
        if (uc == '\r') {
            if (i + 1 < out.size() && out[i + 1] == '\n') ++i;
            norm.push_back('\n');
            continue;
        }
        if (uc == '\n') {
            norm.push_back('\n');
            continue;
        }
        if (uc == '\t') {
            norm.push_back(' ');
            continue;
        }
        if (uc >= 32 && uc <= 126) {
            norm.push_back(static_cast<char>(uc));
        } else {
            norm.push_back('.');
        }
    }

    if (norm.empty()) return "(empty file)";
    if (total > kFsTextMaxBytes) norm += "\n...(truncated)";
    return norm;
}

static void fs_refresh_locked() {
    std::string abs_dir = fs_abs_from_ui_path(g_app.fs_current_path);
    g_fs_entries = fs_read_entries(abs_dir);
    if (g_fs_entries.empty()) {
        FsEntry placeholder;
        placeholder.name = "(empty)";
        placeholder.abs_path = abs_dir;
        placeholder.is_dir = false;
        g_fs_entries.push_back(placeholder);
    }
    if (g_app.fs_cursor < 0 || g_app.fs_cursor >= static_cast<int>(g_fs_entries.size())) g_app.fs_cursor = 0;
}

static std::string build_screen_text() {
    lock_state();

    UiPage page = g_app.page;
    int home_cursor = g_app.home_cursor;
    int answer_page = g_app.answer_page;
    int fs_cursor = g_app.fs_cursor;
    int fs_file_page = g_app.fs_file_page;
    int countdown = g_app.countdown;
    bool wifi = g_app.wifi_connected;
    bool ble = g_app.ble_connected;
    bool sd_ready = g_app.sd_ready;
    bool running = g_app.chat_running;
    bool hidden_display = g_app.hidden_display;
    std::string chat_status_text = g_app.chat_status_text;
    std::string status = status_word_locked();
    std::string last_error = g_app.last_error;
    std::string last_answer = g_app.answers.empty() ? std::string() : g_app.answers.back();
    std::string fs_current_path = g_app.fs_current_path;
    std::string fs_file_name = g_app.fs_file_name;
    std::vector<std::string> fs_file_pages = g_app.fs_file_pages;

    unlock_state();

    if (hidden_display) return "";

    std::string out;
    if (page == UiPage::Home) {
        out += (home_cursor == 0 ? "* " : "  ");
        out += "Chat\n";
        out += (home_cursor == 1 ? "* " : "  ");
        out += "State: " + status + "\n";
        out += (home_cursor == 2 ? "* " : "  ");
        out += "Last Answer\n";
        out += (home_cursor == 3 ? "* " : "  ");
        out += "FS\n";
        out += (home_cursor == 4 ? "* " : "  ");
        out += "Hide  ";
        out += (home_cursor == 5 ? "* " : "  ");
        out += "Reboot";
    } else if (page == UiPage::State) {
        out += "State\n";
        out += "WiFi: ";
        out += wifi ? "Connected" : "Disconnected";
        out += "\nBLE: ";
        out += ble ? "Connected" : "Disconnected";
        out += "\nSD: ";
        out += sd_ready ? "Mounted" : "Missing";
        out += "\nChat: ";
        out += running ? "Running" : "Idle";
        if (!last_error.empty()) {
            out += "\nErr: ";
            out += last_error.substr(0, 60);
        }
        out += "\n1 Back";
    } else if (page == UiPage::ChatCountdown) {
        out += "Chat\n";
        if (countdown > 0) {
            out += "Picture taking in ";
            out += std::to_string(countdown);
            out += " seconds";
        } else {
            out += chat_status_text.empty() ? std::string("Working...") : chat_status_text;
        }
    } else if (page == UiPage::LastAnswer) {
        int total_pages = page_count_for_text(last_answer, kScreenChunkChars);
        int idx = answer_page;
        if (idx < 0) idx = 0;
        if (idx >= total_pages) idx = 0;

        out += "Last Answer ";
        out += std::to_string(idx + 1);
        out += "/";
        out += std::to_string(total_pages);
        out += "\n";
        out += page_slice_for_text(last_answer, kScreenChunkChars, idx);
        out += "\n1 Back 2 Next";
    } else if (page == UiPage::FsBrowser) {
        out += "FS ";
        out += fs_current_path;
        out += "\n";
        constexpr int kFsVisibleRows = 4;
        int idx = fs_cursor;
        if (idx < 0 || idx >= static_cast<int>(g_fs_entries.size())) idx = 0;
        if (g_fs_entries.empty()) {
            out += "(empty)\n1 Back";
        } else {
            const int total = static_cast<int>(g_fs_entries.size());
            int start = 0;
            if (total > kFsVisibleRows) {
                // Keep cursor on the bottom row while moving forward; window shifts by 1.
                start = idx - (kFsVisibleRows - 1);
                if (start < 0) start = 0;
                const int max_start = total - kFsVisibleRows;
                if (start > max_start) start = max_start;
            }
            const int end = std::min(total, start + kFsVisibleRows);
            for (int i = start; i < end; ++i) {
                const FsEntry &e = g_fs_entries[i];
                out += (i == idx) ? "* " : "  ";
                out += e.is_dir ? "[D] " : "[F] ";
                out += e.name;
                if (i + 1 < end) out += "\n";
            }
        }
    } else {
        int total_pages = static_cast<int>(fs_file_pages.size());
        if (total_pages <= 0) total_pages = 1;
        int idx = fs_file_page;
        if (idx < 0) idx = 0;
        if (idx >= total_pages) idx = 0;
        out += "File ";
        out += fs_file_name.empty() ? "(unknown)" : fs_file_name;
        out += " ";
        out += std::to_string(idx + 1);
        out += "/";
        out += std::to_string(total_pages);
        out += "\n";
        if (!fs_file_pages.empty() && idx < static_cast<int>(fs_file_pages.size())) {
            out += fs_file_pages[idx];
        } else {
            out += "(empty file)";
        }
    }
    return out;
}

static void send_screen_if_needed(bool force = false) {
    if (g_gattc_if == ESP_GATT_IF_NONE) return;
    if (g_state != ST_READY) return;

    std::string now = build_screen_text();
    if (!force && now == g_last_sent_screen) return;

    g1_glasses_send_text(&g_glasses_left, g_gattc_if, now.c_str());
    g1_glasses_send_text(&g_glasses_right, g_gattc_if, now.c_str());
    g_last_sent_screen = now;
}

static void on_serial_select();
static void on_serial_next();

static void parse_serial_line(const std::string &line) {
    if (line.empty()) return;

    if (line.rfind("prompt ", 0) == 0) {
        std::string value = line.substr(strlen("prompt "));
        lock_state();
        g_app.extra_prompt = value;
        unlock_state();
        ESP_LOGI(TAG, "Updated extra prompt: %s", value.c_str());
        return;
    }

    if (line == "1") {
#if DEF_INPUT_MODE == 0
        on_serial_select();
        return;
#endif
    }

    if (line == "2") {
#if DEF_INPUT_MODE == 0
        on_serial_next();
        return;
#endif
    }

    if (line == "help") {
        ESP_LOGI(TAG, "Commands: 1, 2, prompt <text>, help");
        return;
    }
}

static esp_err_t http_event_handler(esp_http_client_event_t *evt) {
    if (evt->event_id == HTTP_EVENT_ON_DATA && evt->user_data && evt->data && evt->data_len > 0) {
        std::string *buf = static_cast<std::string *>(evt->user_data);
        buf->append(static_cast<const char *>(evt->data), evt->data_len);
    }
    return ESP_OK;
}

static std::string extract_response_text(cJSON *root) {
    cJSON *output_text = cJSON_GetObjectItemCaseSensitive(root, "output_text");
    if (cJSON_IsString(output_text) && output_text->valuestring) {
        return output_text->valuestring;
    }

    cJSON *output = cJSON_GetObjectItemCaseSensitive(root, "output");
    if (!cJSON_IsArray(output)) return "";

    cJSON *item = nullptr;
    cJSON_ArrayForEach(item, output) {
        cJSON *content = cJSON_GetObjectItemCaseSensitive(item, "content");
        if (!cJSON_IsArray(content)) continue;

        cJSON *c = nullptr;
        cJSON_ArrayForEach(c, content) {
            cJSON *text = cJSON_GetObjectItemCaseSensitive(c, "text");
            if (cJSON_IsString(text) && text->valuestring) {
                return text->valuestring;
            }
        }
    }

    return "";
}

static std::string json_escape(const std::string &in) {
    std::string out;
    out.reserve(in.size() + 16);
    for (char ch : in) {
        switch (ch) {
            case '\"': out += "\\\""; break;
            case '\\': out += "\\\\"; break;
            case '\b': out += "\\b"; break;
            case '\f': out += "\\f"; break;
            case '\n': out += "\\n"; break;
            case '\r': out += "\\r"; break;
            case '\t': out += "\\t"; break;
            default:
                if (static_cast<unsigned char>(ch) < 0x20) {
                    out += ' ';
                } else {
                    out += ch;
                }
                break;
        }
    }
    return out;
}

static std::string make_random_hex_id(size_t hex_len) {
    static const char *kHex = "0123456789abcdef";
    std::string out;
    out.resize(hex_len);
    for (size_t i = 0; i < hex_len; ++i) {
        uint32_t r = esp_random();
        out[i] = kHex[r & 0x0F];
    }
    return out;
}

static bool oaip_http_post_binary(const std::string &url, const uint8_t *data, size_t len, std::string &resp, int &status, std::string &error_out) {
    resp.clear();
    status = 0;

    esp_http_client_config_t cfg = {};
    cfg.url = url.c_str();
    cfg.method = HTTP_METHOD_POST;
    cfg.timeout_ms = OPENAI_HTTP_TIMEOUT_MS;
    cfg.buffer_size = OAIP_HTTP_BUFFER_SIZE;
    cfg.buffer_size_tx = OAIP_HTTP_BUFFER_SIZE_TX;
    cfg.keep_alive_enable = false;
    cfg.event_handler = http_event_handler;
    cfg.user_data = &resp;
    cfg.crt_bundle_attach = esp_crt_bundle_attach;
    cfg.transport_type = HTTP_TRANSPORT_OVER_SSL;

    esp_http_client_handle_t client = esp_http_client_init(&cfg);
    if (!client) {
        error_out = "oaip http init failed";
        return false;
    }
    esp_http_client_set_header(client, "Connection", "close");
    esp_http_client_set_header(client, "Content-Type", "application/octet-stream");
    esp_http_client_set_post_field(client, reinterpret_cast<const char *>(data), len);

    esp_err_t err = esp_http_client_perform(client);
    if (err != ESP_OK) {
        int eno = esp_http_client_get_errno(client);
        error_out = std::string("oaip post failed: ") + esp_err_to_name(err) + " errno=" + std::to_string(eno);
        esp_http_client_cleanup(client);
        return false;
    }
    status = esp_http_client_get_status_code(client);
    esp_http_client_cleanup(client);
    return true;
}

static bool oaip_http_get(const std::string &url, std::string &resp, int &status, std::string &error_out) {
    resp.clear();
    status = 0;

    esp_http_client_config_t cfg = {};
    cfg.url = url.c_str();
    cfg.method = HTTP_METHOD_GET;
    cfg.timeout_ms = OPENAI_HTTP_TIMEOUT_MS;
    cfg.buffer_size = OAIP_HTTP_BUFFER_SIZE;
    cfg.buffer_size_tx = OAIP_HTTP_BUFFER_SIZE_TX;
    cfg.keep_alive_enable = false;
    cfg.event_handler = http_event_handler;
    cfg.user_data = &resp;
    cfg.crt_bundle_attach = esp_crt_bundle_attach;
    cfg.transport_type = HTTP_TRANSPORT_OVER_SSL;

    esp_http_client_handle_t client = esp_http_client_init(&cfg);
    if (!client) {
        error_out = "oaip http init failed";
        return false;
    }
    esp_http_client_set_header(client, "Connection", "close");
    esp_err_t err = esp_http_client_perform(client);
    if (err != ESP_OK) {
        int eno = esp_http_client_get_errno(client);
        error_out = std::string("oaip get failed: ") + esp_err_to_name(err) + " errno=" + std::to_string(eno);
        esp_http_client_cleanup(client);
        return false;
    }
    status = esp_http_client_get_status_code(client);
    esp_http_client_cleanup(client);
    return true;
}

static std::string send_openai_body(const std::string &body, std::string &error_out) {
    size_t free_before = heap_caps_get_free_size(MALLOC_CAP_8BIT);
    size_t largest_before = heap_caps_get_largest_free_block(MALLOC_CAP_8BIT);
    ESP_LOGI(TAG, "Heap before OpenAI TLS: free=%u largest=%u body=%u",
             (unsigned)free_before, (unsigned)largest_before, (unsigned)body.size());

    if (strlen(kOpenAiApiKey) == 0) {
        error_out = "OPENAI_API_KEY not set";
        return "";
    }

    std::string auth = "Bearer ";
    auth += kOpenAiApiKey;

    std::string response_buf;
    for (int attempt = 1; attempt <= 3; ++attempt) {
        response_buf.clear();

        esp_http_client_config_t cfg = {};
        cfg.url = "https://api.openai.com/v1/responses";
        cfg.method = HTTP_METHOD_POST;
        cfg.timeout_ms = OPENAI_HTTP_TIMEOUT_MS;
        cfg.buffer_size = 2048;
        cfg.buffer_size_tx = 2048;
        cfg.keep_alive_enable = false;
        cfg.event_handler = http_event_handler;
        cfg.user_data = &response_buf;
        cfg.crt_bundle_attach = esp_crt_bundle_attach;
        cfg.transport_type = HTTP_TRANSPORT_OVER_SSL;

        esp_http_client_handle_t client = esp_http_client_init(&cfg);
        if (!client) {
            error_out = "http init failed";
            return "";
        }

        esp_http_client_set_header(client, "Authorization", auth.c_str());
        esp_http_client_set_header(client, "Content-Type", "application/json");
        esp_http_client_set_post_field(client, body.c_str(), body.size());

        esp_err_t err = esp_http_client_perform(client);
        if (err == ESP_OK) {
            int status = esp_http_client_get_status_code(client);
            esp_http_client_cleanup(client);
            if (status >= 200 && status < 300) {
                cJSON *resp = cJSON_ParseWithLength(response_buf.c_str(), response_buf.size());
                if (!resp) {
                    error_out = "response parse failed";
                    return "";
                }
                std::string text = extract_response_text(resp);
                cJSON_Delete(resp);
                if (text.empty()) {
                    error_out = "no output_text in response";
                    return "";
                }
                return text;
            }
            error_out = "HTTP status " + std::to_string(status) + ": " + response_buf;
        } else {
            error_out = std::string("HTTP perform failed: ") + esp_err_to_name(err);
        }
        esp_http_client_cleanup(client);
        ESP_LOGW(TAG, "OpenAI attempt %d failed: %s", attempt, error_out.c_str());
        vTaskDelay(pdMS_TO_TICKS(1200));
    }
    return "";
}

static bool upload_image_multipart_to_openai(const uint8_t *jpg, size_t jpg_len, std::string &file_id_out, std::string &error_out) {
    if (strlen(kOpenAiApiKey) == 0) {
        error_out = "OPENAI_API_KEY not set";
        return false;
    }

    const char *boundary = "----esp32camopenaiboundary7d1f4a";
    std::string auth = "Bearer ";
    auth += kOpenAiApiKey;

    std::string prefix;
    prefix.reserve(256);
    prefix += "--";
    prefix += boundary;
    prefix += "\r\nContent-Disposition: form-data; name=\"purpose\"\r\n\r\nuser_data\r\n";
    prefix += "--";
    prefix += boundary;
    prefix += "\r\nContent-Disposition: form-data; name=\"file\"; filename=\"capture.jpg\"\r\nContent-Type: image/jpeg\r\n\r\n";

    std::string suffix;
    suffix.reserve(64);
    suffix += "\r\n--";
    suffix += boundary;
    suffix += "--\r\n";

    std::string body;
    body.reserve(prefix.size() + jpg_len + suffix.size());
    body += prefix;
    body.append(reinterpret_cast<const char *>(jpg), jpg_len);
    body += suffix;

    std::string response_buf;
    esp_http_client_config_t cfg = {};
    cfg.url = "https://api.openai.com/v1/files";
    cfg.method = HTTP_METHOD_POST;
    cfg.timeout_ms = OPENAI_HTTP_TIMEOUT_MS;
    cfg.buffer_size = 2048;
    cfg.buffer_size_tx = 2048;
    cfg.keep_alive_enable = false;
    cfg.event_handler = http_event_handler;
    cfg.user_data = &response_buf;
    cfg.crt_bundle_attach = esp_crt_bundle_attach;
    cfg.transport_type = HTTP_TRANSPORT_OVER_SSL;

    esp_http_client_handle_t client = esp_http_client_init(&cfg);
    if (!client) {
        error_out = "http init failed";
        return false;
    }

    std::string ctype = "multipart/form-data; boundary=";
    ctype += boundary;
    esp_http_client_set_header(client, "Authorization", auth.c_str());
    esp_http_client_set_header(client, "Content-Type", ctype.c_str());
    esp_http_client_set_post_field(client, body.data(), body.size());

    esp_err_t err = esp_http_client_perform(client);
    if (err != ESP_OK) {
        error_out = std::string("file upload failed: ") + esp_err_to_name(err);
        esp_http_client_cleanup(client);
        return false;
    }

    int status = esp_http_client_get_status_code(client);
    esp_http_client_cleanup(client);
    if (status < 200 || status >= 300) {
        error_out = "file upload HTTP status " + std::to_string(status) + ": " + response_buf;
        return false;
    }

    cJSON *root = cJSON_ParseWithLength(response_buf.c_str(), response_buf.size());
    if (!root) {
        error_out = "file upload parse failed";
        return false;
    }
    cJSON *id = cJSON_GetObjectItemCaseSensitive(root, "id");
    if (!cJSON_IsString(id) || !id->valuestring || !id->valuestring[0]) {
        cJSON_Delete(root);
        error_out = "file upload missing id";
        return false;
    }
    file_id_out = id->valuestring;
    cJSON_Delete(root);
    return true;
}

static std::string send_image_to_openai(const uint8_t *jpg, size_t jpg_len, const std::string &extra_prompt, std::string &error_out) {
    (void)extra_prompt;
    std::string id = make_random_hex_id(24);
    ESP_LOGI(TAG, "OAIP job start id=%s image_bytes=%u chunk_size=%d", id.c_str(), (unsigned)jpg_len, OAIP_CHUNK_SIZE);

    // Upload image in chunks.
    size_t offset = 0;
    int chunk = 0;
    int total_chunks = static_cast<int>((jpg_len + OAIP_CHUNK_SIZE - 1) / OAIP_CHUNK_SIZE);
    while (offset < jpg_len) {
        size_t n = std::min(static_cast<size_t>(OAIP_CHUNK_SIZE), jpg_len - offset);
        bool last = (offset + n) >= jpg_len;

        lock_state();
        g_app.chat_status_text = "Sending to server... " + std::to_string(chunk + 1) + "/" + std::to_string(total_chunks);
        unlock_state();

        char url[512];
        snprintf(url, sizeof(url), "%s/upload/%s/%s/%s/%d%s",
                 OAIP_BASE_URL, OAIP_PASSWORD, OAIP_TYPE, id.c_str(), chunk, last ? "?last=1" : "");

        std::string resp;
        int status = 0;
        std::string err;
        ESP_LOGI(TAG, "OAIP upload chunk %d/%d (%u bytes) begin", chunk + 1, total_chunks, static_cast<unsigned>(n));
        bool ok = oaip_http_post_binary(url, jpg + offset, n, resp, status, err);
        if (!ok || status < 200 || status >= 300) {
            error_out = ok ? ("oaip upload status " + std::to_string(status) + ": " + resp) : err;
            ESP_LOGE(TAG, "OAIP upload chunk %d/%d failed: %s", chunk + 1, total_chunks, error_out.c_str());
            return "";
        }

        ESP_LOGI(TAG, "OAIP upload chunk %d/%d (%u bytes) ok", chunk + 1, total_chunks, static_cast<unsigned>(n));

        offset += n;
        chunk++;
    }

    // Poll for readiness.
    char poll_url[512];
    snprintf(poll_url, sizeof(poll_url), "%s/poll/%s/%s/%s", OAIP_BASE_URL, OAIP_PASSWORD, OAIP_TYPE, id.c_str());
    const int kMaxPolls = 180;  // about 6 minutes at 2s interval
    bool ready = false;
    for (int i = 0; i < kMaxPolls; ++i) {
        lock_state();
        g_app.chat_status_text = "Polling server... " + std::to_string(i + 1) + "/" + std::to_string(kMaxPolls);
        unlock_state();

        std::string resp;
        int status = 0;
        std::string err;
        bool ok = oaip_http_get(poll_url, resp, status, err);
        if (!ok) {
            error_out = err;
            ESP_LOGE(TAG, "OAIP poll %d/%d request failed: %s", i + 1, kMaxPolls, error_out.c_str());
            return "";
        }
        ESP_LOGI(TAG, "OAIP poll %d/%d status=%d body=%s", i + 1, kMaxPolls, status, resp.c_str());
        if (status >= 200 && status < 300) {
            if (resp.find("\"ready\":true") != std::string::npos ||
                resp.find("\"ready\": true") != std::string::npos) {
                ready = true;
                break;
            }
            if (resp.find("\"error\"") != std::string::npos && resp.find("\"status\":\"error\"") != std::string::npos) {
                error_out = "oaip poll reported error: " + resp;
                ESP_LOGE(TAG, "OAIP poll returned error: %s", error_out.c_str());
                return "";
            }
        }
        vTaskDelay(pdMS_TO_TICKS(2000));
    }
    if (!ready) {
        error_out = "oaip poll timeout";
        ESP_LOGE(TAG, "OAIP poll timeout id=%s", id.c_str());
        return "";
    }

    // Fetch response.
    char resp_url[512];
    snprintf(resp_url, sizeof(resp_url), "%s/resp/%s/%s/%s", OAIP_BASE_URL, OAIP_PASSWORD, OAIP_TYPE, id.c_str());
    {
        std::string resp;
        int status = 0;
        std::string err;
        bool ok = oaip_http_get(resp_url, resp, status, err);
        if (!ok) {
            error_out = err;
            ESP_LOGE(TAG, "OAIP resp request failed: %s", error_out.c_str());
            return "";
        }
        if (status < 200 || status >= 300) {
            error_out = "oaip resp status " + std::to_string(status) + ": " + resp;
            ESP_LOGE(TAG, "OAIP resp failed: %s", error_out.c_str());
            return "";
        }
        cJSON *root = cJSON_ParseWithLength(resp.c_str(), resp.size());
        if (root) {
            cJSON *r = cJSON_GetObjectItemCaseSensitive(root, "response");
            if (cJSON_IsString(r) && r->valuestring && r->valuestring[0]) {
                std::string out = r->valuestring;
                cJSON_Delete(root);
                return out;
            }
            cJSON_Delete(root);
        }
        return resp;
    }
}

static std::string send_text_probe_to_openai(std::string &error_out) {
    std::string body = std::string("{\"model\":\"") + CONFIG_OPENAI_MODEL +
                       "\",\"input\":[{\"role\":\"user\",\"content\":[{\"type\":\"input_text\",\"text\":\"Reply exactly: OPENAI_OK\"}]}],\"max_output_tokens\":16}";
    return send_openai_body(body, error_out);
}

static const char *camera_model_name_from_pid(uint16_t pid) {
    switch (pid) {
#ifdef OV2640_PID
        case OV2640_PID: return "OV2640";
#endif
#ifdef OV3660_PID
        case OV3660_PID: return "OV3660";
#endif
#ifdef OV5640_PID
        case OV5640_PID: return "OV5640";
#endif
#ifdef NT99141_PID
        case NT99141_PID: return "NT99141";
#endif
#ifdef GC2145_PID
        case GC2145_PID: return "GC2145";
#endif
#ifdef GC032A_PID
        case GC032A_PID: return "GC032A";
#endif
#ifdef GC0308_PID
        case GC0308_PID: return "GC0308";
#endif
#ifdef BF3005_PID
        case BF3005_PID: return "BF3005";
#endif
#ifdef BF20A6_PID
        case BF20A6_PID: return "BF20A6";
#endif
        default: return "UNKNOWN";
    }
}

static bool init_camera() {
    bool psram_ok = esp_psram_is_initialized();
    size_t psram_free = heap_caps_get_free_size(MALLOC_CAP_SPIRAM);
    ESP_LOGI(TAG, "PSRAM init=%d free=%u", psram_ok ? 1 : 0, static_cast<unsigned>(psram_free));
#if CAM_REQUIRE_PSRAM
    if (!psram_ok) {
        ESP_LOGE(TAG, "PSRAM is required by camera_profile.hpp but not available");
        return false;
    }
#endif

    camera_config_t cfg = {
        .pin_pwdn = PWDN_GPIO_NUM,
        .pin_reset = RESET_GPIO_NUM,
        .pin_xclk = XCLK_GPIO_NUM,
        .pin_sccb_sda = SIOD_GPIO_NUM,
        .pin_sccb_scl = SIOC_GPIO_NUM,
        .pin_d7 = Y9_GPIO_NUM,
        .pin_d6 = Y8_GPIO_NUM,
        .pin_d5 = Y7_GPIO_NUM,
        .pin_d4 = Y6_GPIO_NUM,
        .pin_d3 = Y5_GPIO_NUM,
        .pin_d2 = Y4_GPIO_NUM,
        .pin_d1 = Y3_GPIO_NUM,
        .pin_d0 = Y2_GPIO_NUM,
        .pin_vsync = VSYNC_GPIO_NUM,
        .pin_href = HREF_GPIO_NUM,
        .pin_pclk = PCLK_GPIO_NUM,
        .xclk_freq_hz = 20000000,
        .ledc_timer = LEDC_TIMER_0,
        .ledc_channel = LEDC_CHANNEL_0,
        .pixel_format = PIXFORMAT_JPEG,
        .frame_size = CAM_PRIMARY_FRAME_SIZE,
        .jpeg_quality = g_runtime_jpeg_quality,
        .fb_count = CAM_PRIMARY_FB_COUNT,
        .fb_location = psram_ok ? CAMERA_FB_IN_PSRAM : CAMERA_FB_IN_DRAM,
        .grab_mode = CAMERA_GRAB_WHEN_EMPTY,
    };

    esp_err_t err = esp_camera_init(&cfg);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "Camera init profile-1 failed: %s; retrying smaller frame", esp_err_to_name(err));
        cfg.frame_size = CAM_FALLBACK_FRAME_SIZE;
        cfg.jpeg_quality = std::max(CAM_FALLBACK_JPEG_QUALITY, g_runtime_jpeg_quality);
        cfg.fb_count = CAM_FALLBACK_FB_COUNT;
        cfg.grab_mode = CAMERA_GRAB_WHEN_EMPTY;
        err = esp_camera_init(&cfg);
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "Camera init failed: %s", esp_err_to_name(err));
            g_camera_ready = false;
            return false;
        }
    }
    g_camera_ready = true;
    sensor_t *sensor = esp_camera_sensor_get();
    if (sensor) {
        ESP_LOGI(TAG, "Camera sensor detected: model=%s pid=0x%04x ver=0x%02x midh=0x%02x midl=0x%02x",
                 camera_model_name_from_pid(sensor->id.PID),
                 sensor->id.PID,
                 sensor->id.VER,
                 sensor->id.MIDH,
                 sensor->id.MIDL);
    } else {
        ESP_LOGW(TAG, "Camera sensor detected: unavailable");
    }
    return true;
}

static bool init_sd_card() {
    if (g_sd_mounted) return true;

    // ESP32-CAM SD_MMC 1-bit lines: CLK=GPIO14, CMD=GPIO15, D0=GPIO2
    gpio_pullup_en(GPIO_NUM_2);
    gpio_pullup_en(GPIO_NUM_14);
    gpio_pullup_en(GPIO_NUM_15);

    sdmmc_host_t host = SDMMC_HOST_DEFAULT();
    host.slot = SDMMC_HOST_SLOT_1;
    host.flags = SDMMC_HOST_FLAG_1BIT;
    host.max_freq_khz = 10000;

    sdmmc_slot_config_t slot_config = SDMMC_SLOT_CONFIG_DEFAULT();
    slot_config.width = 1;
    slot_config.flags |= SDMMC_SLOT_FLAG_INTERNAL_PULLUP;

    esp_vfs_fat_sdmmc_mount_config_t mount_config = {};
    mount_config.format_if_mount_failed = false;
    mount_config.max_files = 8;
    mount_config.allocation_unit_size = 16 * 1024;

    esp_err_t err = ESP_FAIL;
    for (int attempt = 1; attempt <= 3; ++attempt) {
        err = esp_vfs_fat_sdmmc_mount(kSdMountPoint, &host, &slot_config, &mount_config, &g_sd_card);
        if (err == ESP_OK) break;
        ESP_LOGW(TAG, "SD mount attempt %d/3 failed: %s", attempt, esp_err_to_name(err));
        vTaskDelay(pdMS_TO_TICKS(200));
    }
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "SD mount failed: %s", esp_err_to_name(err));
        g_sd_mounted = false;
        g_sd_card = nullptr;
        return false;
    }
    g_sd_mounted = true;

    if (!ensure_dir_recursive(kFsRootDir)) {
        ESP_LOGW(TAG, "Failed to ensure /FS directory on SD");
        esp_vfs_fat_sdcard_unmount(kSdMountPoint, g_sd_card);
        g_sd_mounted = false;
        g_sd_card = nullptr;
        return false;
    }
    if (!ensure_dir_recursive(kResponsesDir)) {
        ESP_LOGW(TAG, "Failed to ensure /FS/RESPONSES directory on SD");
        esp_vfs_fat_sdcard_unmount(kSdMountPoint, g_sd_card);
        g_sd_mounted = false;
        g_sd_card = nullptr;
        return false;
    }
    if (!ensure_dir_recursive(kImagesDir)) {
        ESP_LOGW(TAG, "Failed to ensure /IMAGES directory on SD");
        esp_vfs_fat_sdcard_unmount(kSdMountPoint, g_sd_card);
        g_sd_mounted = false;
        g_sd_card = nullptr;
        return false;
    }
    g_capture_index = scan_next_index(kImagesDir, "capture_", ".jpeg");
    g_response_index = scan_next_index(kResponsesDir, "resp_", ".txt");
    ESP_LOGI(TAG, "Storage ready: next capture=%lu next response=%lu",
             static_cast<unsigned long>(g_capture_index),
             static_cast<unsigned long>(g_response_index));
    ESP_LOGI(TAG, "SD mounted at %s", kSdMountPoint);
    return true;
}

static bool remount_sd_card(const char *reason) {
    ESP_LOGW(TAG, "Attempting SD remount (%s)", reason ? reason : "unknown");
    if (g_sd_mounted && g_sd_card) {
        esp_vfs_fat_sdcard_unmount(kSdMountPoint, g_sd_card);
    }
    g_sd_mounted = false;
    g_sd_card = nullptr;
    vTaskDelay(pdMS_TO_TICKS(80));
    bool ok = init_sd_card();
    g_app.sd_ready = ok;
    ESP_LOGI(TAG, "SD remount result: %s", ok ? "ok" : "failed");
    return ok;
}

static void wifi_event_handler(void *arg, esp_event_base_t event_base, int32_t event_id, void *event_data) {
    (void)arg;
    (void)event_data;

    if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_STA_START) {
        esp_wifi_connect();
    } else if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_STA_DISCONNECTED) {
        lock_state();
        g_app.wifi_connected = false;
        unlock_state();
        xEventGroupClearBits(g_wifi_events, WIFI_CONNECTED_BIT);
        esp_wifi_connect();
    } else if (event_base == IP_EVENT && event_id == IP_EVENT_STA_GOT_IP) {
        lock_state();
        g_app.wifi_connected = true;
        unlock_state();
        xEventGroupSetBits(g_wifi_events, WIFI_CONNECTED_BIT);
    }
}

static void init_wifi() {
    g_wifi_events = xEventGroupCreate();

    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    esp_netif_create_default_wifi_sta();

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));

    ESP_ERROR_CHECK(esp_event_handler_instance_register(WIFI_EVENT, ESP_EVENT_ANY_ID, &wifi_event_handler, nullptr, nullptr));
    ESP_ERROR_CHECK(esp_event_handler_instance_register(IP_EVENT, IP_EVENT_STA_GOT_IP, &wifi_event_handler, nullptr, nullptr));

    wifi_config_t wifi_cfg = {};
    strncpy(reinterpret_cast<char *>(wifi_cfg.sta.ssid), kWifiSsid, sizeof(wifi_cfg.sta.ssid) - 1);
    strncpy(reinterpret_cast<char *>(wifi_cfg.sta.password), kWifiPass, sizeof(wifi_cfg.sta.password) - 1);
    wifi_cfg.sta.threshold.authmode = WIFI_AUTH_WPA2_PSK;

    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_STA, &wifi_cfg));
    ESP_ERROR_CHECK(esp_wifi_set_ps(WIFI_PS_NONE));
    ESP_ERROR_CHECK(esp_wifi_start());
}

static void setup_security() {
    esp_ble_auth_req_t auth_req = ESP_LE_AUTH_BOND;
    esp_ble_io_cap_t iocap = ESP_IO_CAP_NONE;
    uint8_t key_size = 16;
    uint8_t init_key = ESP_BLE_ENC_KEY_MASK | ESP_BLE_ID_KEY_MASK;
    uint8_t rsp_key = ESP_BLE_ENC_KEY_MASK | ESP_BLE_ID_KEY_MASK;

    esp_ble_gap_set_security_param(ESP_BLE_SM_AUTHEN_REQ_MODE, &auth_req, sizeof(auth_req));
    esp_ble_gap_set_security_param(ESP_BLE_SM_IOCAP_MODE, &iocap, sizeof(iocap));
    esp_ble_gap_set_security_param(ESP_BLE_SM_MAX_KEY_SIZE, &key_size, sizeof(key_size));
    esp_ble_gap_set_security_param(ESP_BLE_SM_SET_INIT_KEY, &init_key, sizeof(init_key));
    esp_ble_gap_set_security_param(ESP_BLE_SM_SET_RSP_KEY, &rsp_key, sizeof(rsp_key));
}

static void setup_privacy() {
    // Keep public address mode on ESP32-CAM to avoid repeated random-address controller errors.
    esp_ble_gap_config_local_privacy(false);
}

static void start_advertising(void) {
    esp_ble_gap_start_advertising(&g_adv_params);
}

static void log_progress(void) {
    bool left_ready = conn_ready(g_glasses_left);
    bool right_ready = conn_ready(g_glasses_right);
    lock_state();
    g_app.ble_connected = left_ready || right_ready;
    unlock_state();
    ESP_LOGI(TAG, "STATE=%d left(addr=%d conn=%d tx=%d rx=%d) right(addr=%d conn=%d tx=%d rx=%d)",
             (int)g_state,
             (int)g_glasses_left.have_addr, (int)g_glasses_left.connected, (int)g_glasses_left.tx_found, (int)g_glasses_left.rx_found,
             (int)g_glasses_right.have_addr, (int)g_glasses_right.connected, (int)g_glasses_right.tx_found, (int)g_glasses_right.rx_found);
}

static void stop_scan() {
    if (!g_scan_active) return;
    if (g_scan_starting || g_scan_stopping) return;
    esp_err_t err = esp_ble_gap_stop_scanning();
    if (err == ESP_OK) {
        g_scan_stopping = true;
        return;
    }
    if (err == ESP_ERR_INVALID_STATE) {
        g_scan_active = false;
        g_scan_starting = false;
        g_scan_stopping = false;
    }
}

static void ensure_scanning() {
    if (g_scan_active) return;
    if (g_scan_starting || g_scan_stopping) return;
    esp_err_t err = esp_ble_gap_start_scanning(0);
    if (err == ESP_OK) {
        g_scan_starting = true;
        return;
    }
    if (err == ESP_ERR_INVALID_STATE) {
        g_scan_active = true;
        g_scan_starting = false;
        g_scan_stopping = false;
        return;
    }
    ESP_LOGW(TAG, "Scan start failed: %s", esp_err_to_name(err));
}

static bool on_scan_stopped_kick_connects(void) {
    if (g_state == ST_CONNECT_LEFT) {
        return g1_glasses_request_connect(&g_glasses_left, g_gattc_if);
    }
    if (g_state == ST_CONNECT_RIGHT) {
        return g1_glasses_request_connect(&g_glasses_right, g_gattc_if);
    }
    return false;
}

static void tick_ble_orchestrator() {
    switch (g_state) {
        case ST_SCAN:
            if (g_glasses_left.have_addr && g_glasses_right.have_addr) {
                g_state = ST_CONNECT_LEFT;
                log_progress();
                return;
            }
            break;
        case ST_CONNECT_LEFT:
            // Mirror EvenDemo pairing flow more closely: once LEFT link is up,
            // proceed to connecting RIGHT without waiting for full discovery.
            if (g_glasses_left.connected) {
                g_state = ST_CONNECT_RIGHT;
                log_progress();
                return;
            }
            if (!g_glasses_left.have_addr) {
                ensure_scanning();
                return;
            }
            if (g_scan_active) stop_scan();
            else on_scan_stopped_kick_connects();
            break;
        case ST_CONNECT_RIGHT:
            // Enter READY as soon as both links are established; service discovery can continue.
            if (g_glasses_right.connected) {
                g_state = ST_READY;
                log_progress();
                return;
            }
            if (!g_glasses_right.have_addr) {
                ensure_scanning();
                return;
            }
            if (g_scan_active) stop_scan();
            else on_scan_stopped_kick_connects();
            break;
        case ST_READY:
        default:
            break;
    }

    if (g_state == ST_SCAN || g_state == ST_READY) {
        ensure_scanning();
    }

    lock_state();
    g_app.ble_connected = conn_ready(g_glasses_left) || conn_ready(g_glasses_right);
    unlock_state();
}

static void gatts_cb(esp_gatts_cb_event_t event, esp_gatt_if_t gatts_if, esp_ble_gatts_cb_param_t *param) {
    switch (event) {
        case ESP_GATTS_REG_EVT:
            g_gatts_if = gatts_if;
            esp_ble_gap_config_adv_data(&g_adv_data);
            esp_ble_gatts_create_attr_tab(g_gatts_db, gatts_if, IDX_NB, 0);
            break;
        case ESP_GATTS_CREAT_ATTR_TAB_EVT:
            if (param->add_attr_tab.status != ESP_GATT_OK || param->add_attr_tab.num_handle != IDX_NB) break;
            memcpy(g_attr_handle_table, param->add_attr_tab.handles, sizeof(g_attr_handle_table));
            g_handle_svc = g_attr_handle_table[IDX_SVC];
            g_handle_tx = g_attr_handle_table[IDX_TX_VAL];
            g_handle_cccd = g_attr_handle_table[IDX_TX_CCCD];
            g_handle_rx = g_attr_handle_table[IDX_RX_VAL];
            esp_ble_gatts_start_service(g_handle_svc);
            break;
        case ESP_GATTS_CONNECT_EVT:
            g_gatts_connected = true;
            g_gatts_conn_id = param->connect.conn_id;
            g_tx_notify_enabled = false;
            esp_ble_set_encryption(param->connect.remote_bda, ESP_BLE_SEC_ENCRYPT);
            break;
        case ESP_GATTS_DISCONNECT_EVT:
            g_gatts_connected = false;
            g_tx_notify_enabled = false;
            start_advertising();
            break;
        case ESP_GATTS_WRITE_EVT:
            if (!param->write.is_prep) {
                if (param->write.handle == g_handle_cccd && param->write.len == 2) {
                    uint16_t cfg = param->write.value[0] | (param->write.value[1] << 8);
                    g_tx_notify_enabled = (cfg == 0x0001);
                }
                if (param->write.handle == g_handle_rx && g_gatts_connected && g_tx_notify_enabled) {
                    uint16_t send_len = param->write.len > 20 ? 20 : param->write.len;
                    esp_ble_gatts_send_indicate(g_gatts_if, g_gatts_conn_id, g_handle_tx, send_len, param->write.value, false);
                }
            }
            break;
        default:
            break;
    }
}

static void gap_cb(esp_gap_ble_cb_event_t event, esp_ble_gap_cb_param_t *param) {
    switch (event) {
        case ESP_GAP_BLE_ADV_DATA_SET_COMPLETE_EVT:
            start_advertising();
            break;
        case ESP_GAP_BLE_SCAN_PARAM_SET_COMPLETE_EVT:
            ensure_scanning();
            break;
        case ESP_GAP_BLE_SCAN_START_COMPLETE_EVT:
            g_scan_starting = false;
            if (param->scan_start_cmpl.status == ESP_BT_STATUS_SUCCESS) {
                g_scan_active = true;
                g_scan_stopping = false;
            }
            break;
        case ESP_GAP_BLE_SCAN_STOP_COMPLETE_EVT:
            g_scan_starting = false;
            g_scan_stopping = false;
            g_scan_active = false;
            if (!on_scan_stopped_kick_connects()) {
                ensure_scanning();
            }
            break;
        case ESP_GAP_BLE_SCAN_RESULT_EVT:
            if (param->scan_rst.search_evt == ESP_GAP_SEARCH_INQ_RES_EVT) {
                g1_glasses_on_adv_report(&g_glasses_left, param, CONFIG_GLASSES_LEFT_NAME_CONTAINS);
                g1_glasses_on_adv_report(&g_glasses_right, param, CONFIG_GLASSES_RIGHT_NAME_CONTAINS);
                tick_ble_orchestrator();
            }
            break;
        case ESP_GAP_BLE_SEC_REQ_EVT:
            esp_ble_gap_security_rsp(param->ble_security.ble_req.bd_addr, true);
            break;
        case ESP_GAP_BLE_NC_REQ_EVT:
            esp_ble_confirm_reply(param->ble_security.key_notif.bd_addr, true);
            break;
        default:
            break;
    }
}

static void gattc_cb(esp_gattc_cb_event_t event, esp_gatt_if_t gattc_if, esp_ble_gattc_cb_param_t *param) {
    if (event == ESP_GATTC_REG_EVT && param->reg.app_id == 0xAB) {
        g_gattc_if = gattc_if;
    }

    if (g_gattc_if != ESP_GATT_IF_NONE && gattc_if == g_gattc_if) {
        (void)g1_glasses_on_gattc_event(&g_glasses_left, event, gattc_if, param);
        (void)g1_glasses_on_gattc_event(&g_glasses_right, event, gattc_if, param);
    }

    if (event == ESP_GATTC_DISCONNECT_EVT && gattc_if == g_gattc_if) {
        if (addr_matches(g_glasses_left, param->disconnect.remote_bda)) {
            clear_conn_runtime(g_glasses_left);
            g_state = ST_CONNECT_LEFT;
            if (g_scan_active) stop_scan();
            else on_scan_stopped_kick_connects();
        }
        if (addr_matches(g_glasses_right, param->disconnect.remote_bda)) {
            clear_conn_runtime(g_glasses_right);
            g_state = conn_ready(g_glasses_left) ? ST_CONNECT_RIGHT : ST_CONNECT_LEFT;
            if (g_scan_active) stop_scan();
            else on_scan_stopped_kick_connects();
        }
    }

    tick_ble_orchestrator();
}

static void init_ble() {
    ESP_ERROR_CHECK(esp_bt_controller_mem_release(ESP_BT_MODE_CLASSIC_BT));

    esp_bt_controller_config_t bt_cfg = BT_CONTROLLER_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_bt_controller_init(&bt_cfg));
    ESP_ERROR_CHECK(esp_bt_controller_enable(ESP_BT_MODE_BLE));

    ESP_ERROR_CHECK(esp_bluedroid_init());
    ESP_ERROR_CHECK(esp_bluedroid_enable());

    setup_privacy();
    setup_security();

    g1_glasses_init(&g_glasses_left, G1_SIDE_LEFT);
    g1_glasses_init(&g_glasses_right, G1_SIDE_RIGHT);

    ESP_ERROR_CHECK(esp_ble_gap_register_callback(gap_cb));
    ESP_ERROR_CHECK(esp_ble_gattc_register_callback(gattc_cb));
    ESP_ERROR_CHECK(esp_ble_gatts_register_callback(gatts_cb));
    ESP_ERROR_CHECK(esp_ble_gattc_app_register(0xAB));
    ESP_ERROR_CHECK(esp_ble_gatts_app_register(0xCD));
    ESP_ERROR_CHECK(esp_ble_gap_set_scan_params(&g_scan_params));
}

static void fs_select_locked() {
    if (g_fs_entries.empty()) return;
    int idx = g_app.fs_cursor;
    if (idx < 0 || idx >= static_cast<int>(g_fs_entries.size())) idx = 0;

    const FsEntry &entry = g_fs_entries[idx];
    if (entry.name == "(empty)") return;
    if (entry.name == ".." && (g_app.fs_current_path == "/fs" || g_app.fs_current_path == "/FS")) {
        g_app.page = UiPage::Home;
        g_app.home_cursor = 3;
        return;
    }

    if (entry.is_dir) {
        g_app.fs_current_path = fs_ui_path_from_abs(entry.abs_path);
        g_app.fs_cursor = 0;
        fs_refresh_locked();
        return;
    }

    g_app.fs_file_name = entry.name;
    g_app.fs_file_text = fs_read_text_limited(entry.abs_path);
    g_app.fs_file_pages = build_fs_pages(
        g_app.fs_file_text,
        kFsFileWrapCols,
        kFsFileMaxLinesPerPage,
        kFsFileMaxBodyCharsPerPage);
    g_app.fs_file_page = 0;
    g_app.page = UiPage::FsFile;
}

static void on_serial_next() {
    lock_state();
    if (g_app.hidden_display) {
        g_app.hidden_display = false;
        unlock_state();
        return;
    }
    if (g_app.page == UiPage::Home) {
        g_app.home_cursor = (g_app.home_cursor + 1) % 6;
    } else if (g_app.page == UiPage::LastAnswer) {
        std::string last = g_app.answers.empty() ? std::string() : g_app.answers.back();
        int total_pages = page_count_for_text(last, kScreenChunkChars);
        if (total_pages > 0) g_app.answer_page = (g_app.answer_page + 1) % total_pages;
    } else if (g_app.page == UiPage::FsBrowser) {
        if (!g_fs_entries.empty()) g_app.fs_cursor = (g_app.fs_cursor + 1) % static_cast<int>(g_fs_entries.size());
    } else if (g_app.page == UiPage::FsFile) {
        int total_pages = static_cast<int>(g_app.fs_file_pages.size());
        if (total_pages > 0) g_app.fs_file_page = (g_app.fs_file_page + 1) % total_pages;
    }
    unlock_state();
}

static void chat_task(void *arg) {
    (void)arg;
    force_camera_led_off();

    for (int i = 3; i >= 1; --i) {
        lock_state();
        g_app.page = UiPage::ChatCountdown;
        g_app.countdown = i;
        g_app.chat_status_text.clear();
        unlock_state();
        vTaskDelay(pdMS_TO_TICKS(1000));
    }

    std::string extra;
    bool sd_ready = false;
    lock_state();
    extra = g_app.extra_prompt;
    sd_ready = g_app.sd_ready;
    unlock_state();

    std::string err;
    std::string answer;
    for (int attempt = 1; attempt <= 4; ++attempt) {
        lock_state();
        g_app.page = UiPage::ChatCountdown;
        g_app.countdown = 0;
        g_app.chat_status_text = "Capturing image...";
        unlock_state();
        camera_fb_t *fb = capture_frame_with_flush(APP_CAPTURE_FLUSH_FRAMES, APP_CAPTURE_FRAME_SETTLE_MS);
        if (!fb) {
            release_camera_after_capture();
            err = "camera capture failed";
            break;
        }

        if (sd_ready) {
            std::string image_save_path;
            std::string image_save_err;
            if (!save_capture_to_sd(fb->buf, fb->len, image_save_path, image_save_err)) {
                ESP_LOGW(TAG, "Capture save failed: %s", image_save_err.c_str());
            } else {
                ESP_LOGI(TAG, "Saved capture: %s", image_save_path.c_str());
            }
        }

        lock_state();
        g_app.chat_status_text = "Sending to server...";
        unlock_state();
        answer = send_image_to_openai(fb->buf, fb->len, extra, err);
        esp_camera_fb_return(fb);
        release_camera_after_capture();
        if (answer.empty()) {
            ESP_LOGW(TAG, "Chat attempt %d failed: %s", attempt, err.c_str());
        }
        lock_state();
        g_app.chat_status_text = answer.empty() ? "Waiting/Retrying..." : "Received response.";
        unlock_state();
        if (!answer.empty()) break;

        if (is_connect_reset_error(err)) {
            increase_runtime_jpeg_quality();
            continue;
        }
        break;
    }

    if (!answer.empty() && sd_ready) {
        std::string resp_save_path;
        std::string resp_save_err;
        if (!save_response_to_sd(answer, resp_save_path, resp_save_err)) {
            ESP_LOGW(TAG, "Response save failed: %s", resp_save_err.c_str());
        } else {
            ESP_LOGI(TAG, "Saved response: %s", resp_save_path.c_str());
        }
    }

    lock_state();
    if (answer.empty()) {
        g_app.last_error = err;
        g_app.page = UiPage::ChatCountdown;
        g_app.countdown = 0;
        std::string short_err = err.substr(0, 90);
        g_app.chat_status_text = std::string("Failed: ") + short_err;
    } else {
        g_app.last_error.clear();
        push_answer_locked(answer);
        g_app.chat_status_text.clear();
    }
    unlock_state();
    if (answer.empty()) {
        vTaskDelay(pdMS_TO_TICKS(4000));
    }
    lock_state();
    g_app.chat_running = false;
    g_app.chat_started_us = 0;
    g_app.chat_status_text.clear();
    g_app.page = UiPage::Home;
    unlock_state();

    vTaskDelete(nullptr);
}

static void startup_self_test_task(void *arg) {
    (void)arg;
    force_camera_led_off();
    std::string err;
    std::string answer;

#if STARTUP_SELF_TEST_MODE == 1
    answer = send_text_probe_to_openai(err);
#elif STARTUP_SELF_TEST_MODE == 2
    std::string prompt = "Startup camera self-test. Describe the image in one short sentence.";
    for (int attempt = 1; attempt <= 4; ++attempt) {
        camera_fb_t *fb = capture_frame_with_flush(APP_CAPTURE_FLUSH_FRAMES, APP_CAPTURE_FRAME_SETTLE_MS);
        if (!fb) {
            release_camera_after_capture();
            err = "startup probe camera capture failed";
            break;
        }
        answer = send_image_to_openai(fb->buf, fb->len, prompt, err);
        esp_camera_fb_return(fb);
        release_camera_after_capture();
        if (!answer.empty()) break;
        if (is_connect_reset_error(err)) {
            increase_runtime_jpeg_quality();
            continue;
        }
        break;
    }
#endif

    bool sd_ready = false;
    lock_state();
    sd_ready = g_app.sd_ready;
    unlock_state();

    if (!answer.empty() && sd_ready) {
        std::string resp_save_path;
        std::string resp_save_err;
        if (!save_response_to_sd(answer, resp_save_path, resp_save_err)) {
            ESP_LOGW(TAG, "Startup response save failed: %s", resp_save_err.c_str());
        } else {
            ESP_LOGI(TAG, "Saved startup response: %s", resp_save_path.c_str());
        }
    }

    lock_state();
    if (answer.empty()) {
        g_app.last_error = std::string("startup probe failed: ") + err;
    } else {
        g_app.last_error.clear();
        push_answer_locked(std::string("Startup probe: ") + answer);
    }
    g_app.chat_running = false;
    g_app.chat_started_us = 0;
    g_startup_self_test_done = true;
    g_startup_self_test_running = false;
    unlock_state();

    vTaskDelete(nullptr);
}

static void on_serial_select() {
    bool start_chat = false;
    bool try_mount_sd = false;
    bool do_reboot = false;

    lock_state();
    if (g_app.hidden_display) {
        g_app.hidden_display = false;
        unlock_state();
        return;
    }
    if (g_app.page == UiPage::Home) {
        if (g_app.home_cursor == 0) {
            if (!g_app.chat_running) {
                g_app.chat_running = true;
                g_app.chat_started_us = esp_timer_get_time();
                g_app.page = UiPage::ChatCountdown;
                g_app.countdown = 3;
                g_app.chat_status_text.clear();
                start_chat = true;
            }
        } else if (g_app.home_cursor == 1) {
            g_app.page = UiPage::State;
        } else if (g_app.home_cursor == 2) {
            g_app.page = UiPage::LastAnswer;
            g_app.answer_page = 0;
        } else if (g_app.home_cursor == 3) {
            if (g_app.sd_ready) {
                g_app.page = UiPage::FsBrowser;
                g_app.fs_current_path = kFsUiRoot;
                g_app.fs_cursor = 0;
                fs_refresh_locked();
            } else {
                try_mount_sd = true;
            }
        } else if (g_app.home_cursor == 4) {
            g_app.hidden_display = true;
        } else if (g_app.home_cursor == 5) {
            do_reboot = true;
        }
    } else if (g_app.page == UiPage::FsBrowser) {
        fs_select_locked();
    } else if (g_app.page == UiPage::FsFile) {
        g_app.page = UiPage::FsBrowser;
    } else {
        g_app.page = UiPage::Home;
    }
    unlock_state();

    if (try_mount_sd) {
        bool sd_ok = init_sd_card();
        lock_state();
        g_app.sd_ready = sd_ok;
        if (sd_ok) {
            g_app.last_error.clear();
            g_app.page = UiPage::FsBrowser;
            g_app.fs_current_path = kFsUiRoot;
            g_app.fs_cursor = 0;
            fs_refresh_locked();
        } else {
            g_app.last_error = "SD card not mounted";
        }
        unlock_state();
    }

    if (start_chat) {
        BaseType_t ok = xTaskCreate(chat_task, "chat_task", 16384, nullptr, 5, nullptr);
        if (ok != pdPASS) {
            lock_state();
            g_app.chat_running = false;
            g_app.chat_started_us = 0;
            g_app.chat_status_text.clear();
            g_app.page = UiPage::Home;
            g_app.last_error = "chat task create failed";
            unlock_state();
            ESP_LOGE(TAG, "Failed to create chat_task");
        }
    }

    if (do_reboot) {
        ESP_LOGW(TAG, "Reboot requested from UI");
        vTaskDelay(pdMS_TO_TICKS(50));
        esp_restart();
    }
}

static void serial_task(void *arg) {
    (void)arg;
    std::string line;

    while (true) {
        uint8_t c = 0;
        int n = uart_read_bytes(UART_NUM_0, &c, 1, pdMS_TO_TICKS(50));
        if (n <= 0) continue;

#if DEF_INPUT_MODE == 0
        if (c == '1') {
            on_serial_select();
            continue;
        }

        if (c == '2') {
            on_serial_next();
            continue;
        }
#endif

        if (c == '\r' || c == '\n') {
            if (!line.empty()) {
                parse_serial_line(line);
                line.clear();
            }
            continue;
        }

        if (c >= 32 && c <= 126) {
            line.push_back(static_cast<char>(c));
            if (line.size() > 256) line.erase(0, line.size() - 256);
        }
    }
}

#if DEF_INPUT_MODE == 1
static void gpio0_input_task(void *arg) {
    (void)arg;

    gpio_config_t io = {};
    io.pin_bit_mask = (1ULL << DEF_INPUT_GPIO);
    io.mode = GPIO_MODE_INPUT;
    io.pull_up_en = GPIO_PULLUP_ENABLE;
    io.pull_down_en = GPIO_PULLDOWN_DISABLE;
    io.intr_type = GPIO_INTR_DISABLE;
    gpio_config(&io);

    const int64_t debounce_ms = 25;
    const int64_t click_min_ms = 25;
    const int64_t click_max_ms = 700;
    const int64_t double_click_ms = 350;
    const int64_t startup_ignore_ms = 1200;

    int raw = gpio_get_level(DEF_INPUT_GPIO);
    int stable = raw;
    int64_t last_change_ms = esp_timer_get_time() / 1000;
    int64_t press_start_ms = 0;
    bool waiting_second = false;
    int64_t first_click_ms = 0;
    const int64_t start_ms = esp_timer_get_time() / 1000;

    while (true) {
        vTaskDelay(pdMS_TO_TICKS(10));
#if DEF_INPUT_MODE == 1
        if (g_input_pause) continue;
#endif
        int64_t now_ms = esp_timer_get_time() / 1000;
        int cur = gpio_get_level(DEF_INPUT_GPIO);

        if (cur != raw) {
            raw = cur;
            last_change_ms = now_ms;
        }

        if (stable != raw && (now_ms - last_change_ms) >= debounce_ms) {
            int prev = stable;
            stable = raw;

            if (prev == 1 && stable == 0) {
                press_start_ms = now_ms;
            } else if (prev == 0 && stable == 1) {
                int64_t held_ms = now_ms - press_start_ms;
                if (held_ms >= click_min_ms && held_ms <= click_max_ms && (now_ms - start_ms) > startup_ignore_ms) {
                    if (waiting_second && (now_ms - first_click_ms) <= double_click_ms) {
                        waiting_second = false;
                        on_serial_select();  // double-click -> "1"
                    } else {
                        waiting_second = true;
                        first_click_ms = now_ms;
                    }
                }
            }
        }

        if (waiting_second && (now_ms - first_click_ms) > double_click_ms) {
            waiting_second = false;
            on_serial_next();  // single-click -> "2"
        }
    }
}
#endif

static void pump_task(void *arg) {
    (void)arg;
    uint32_t tick = 0;

    while (true) {
        vTaskDelay(pdMS_TO_TICKS(250));
        tick++;

        tick_ble_orchestrator();

        if ((tick % 16) == 0) {
            g1_glasses_send_heartbeat(&g_glasses_left, g_gattc_if);
            g1_glasses_send_heartbeat(&g_glasses_right, g_gattc_if);
        }

        bool force = ((tick % 20) == 0);
        send_screen_if_needed(force);

        lock_state();
        if (g_app.chat_running && g_app.chat_started_us > 0) {
            const int64_t elapsed_us = esp_timer_get_time() - g_app.chat_started_us;
            if (elapsed_us > (int64_t)CHAT_RUNNING_WATCHDOG_SECONDS * 1000LL * 1000LL) {
                g_app.chat_running = false;
                g_app.chat_started_us = 0;
                g_app.chat_status_text.clear();
                g_app.page = UiPage::Home;
                g_app.last_error = "chat timeout reset";
                ESP_LOGW(TAG, "chat_running watchdog reset after timeout");
            }
        }
        unlock_state();

#if STARTUP_SELF_TEST_MODE != 0
        bool should_start_probe = false;
        lock_state();
        if (!g_startup_self_test_done &&
            !g_startup_self_test_running &&
            g_app.wifi_connected &&
            !g_app.chat_running) {
            g_startup_self_test_running = true;
            g_app.chat_running = true;
            g_app.chat_started_us = esp_timer_get_time();
            should_start_probe = true;
        }
        unlock_state();

        if (should_start_probe) {
            ESP_LOGI(TAG, "Starting one-time startup self-test mode=%d...", (int)STARTUP_SELF_TEST_MODE);
            BaseType_t ok = xTaskCreate(startup_self_test_task, "startup_probe", 12288, nullptr, 5, nullptr);
            if (ok != pdPASS) {
                lock_state();
                g_app.chat_running = false;
                g_app.chat_started_us = 0;
                g_startup_self_test_running = false;
                g_app.last_error = "startup probe task create failed";
                unlock_state();
                ESP_LOGE(TAG, "Failed to create startup_self_test_task");
            }
        }
#endif
    }
}

static bool ensure_camera_for_capture() {
#if DEF_INPUT_MODE == 1
    if (DEF_INPUT_GPIO == GPIO_NUM_0) {
        g_input_pause = true;
        vTaskDelay(pdMS_TO_TICKS(20));
    }
#endif
    if (g_camera_ready) return true;
    return init_camera();
}

static void release_camera_after_capture() {
#if DEF_INPUT_MODE == 1
    if (DEF_INPUT_GPIO == GPIO_NUM_0) {
        if (g_camera_ready) {
            esp_camera_deinit();
            g_camera_ready = false;
        }
        gpio_config_t io = {};
        io.pin_bit_mask = (1ULL << DEF_INPUT_GPIO);
        io.mode = GPIO_MODE_INPUT;
        io.pull_up_en = GPIO_PULLUP_ENABLE;
        io.pull_down_en = GPIO_PULLDOWN_DISABLE;
        io.intr_type = GPIO_INTR_DISABLE;
        gpio_config(&io);
        g_input_pause = false;
    }
#endif
}

static camera_fb_t *capture_frame_with_flush(int flush_frames, int settle_ms) {
    if (!ensure_camera_for_capture()) return nullptr;
    ESP_LOGI(TAG, "Capture started (flush_frames=%d settle_ms=%d)", flush_frames, settle_ms);
    sensor_t *sensor = esp_camera_sensor_get();
    const framesize_t frame_try_order[] = {FRAMESIZE_SXGA, FRAMESIZE_XGA};
    const int quality_start = CAM_PRIMARY_JPEG_QUALITY;

    camera_fb_t *best_fb = nullptr;
    int best_quality = quality_start;

    for (size_t fs_idx = 0; fs_idx < (sizeof(frame_try_order) / sizeof(frame_try_order[0])); ++fs_idx) {
        framesize_t frame_size = frame_try_order[fs_idx];

        for (int quality = quality_start; quality <= CAM_TARGET_MAX_QUALITY; quality += CAM_TARGET_QUALITY_STEP) {
            ESP_LOGI(TAG, "Capture attempt config: frame=%d quality=%d", (int)frame_size, quality);
            if (sensor && sensor->set_framesize) sensor->set_framesize(sensor, frame_size);
            if (sensor && sensor->set_quality) sensor->set_quality(sensor, quality);

            for (int i = 0; i < flush_frames; ++i) {
                camera_fb_t *warm = esp_camera_fb_get();
                if (warm) esp_camera_fb_return(warm);
                if (settle_ms > 0) vTaskDelay(pdMS_TO_TICKS(settle_ms));
            }

            camera_fb_t *fb = esp_camera_fb_get();
            if (!fb) continue;

            ESP_LOGI(TAG, "Capture trial: frame=%d quality=%d size=%u", (int)frame_size, quality, (unsigned)fb->len);

            if (best_fb) esp_camera_fb_return(best_fb);
            best_fb = fb;
            best_quality = quality;

#if CAM_ENABLE_TARGET_UPLOAD_SIZE
            if (fb->len <= CAM_TARGET_MAX_UPLOAD_BYTES) {
                g_runtime_jpeg_quality = quality;
                ESP_LOGI(TAG, "Capture accepted: frame=%d quality=%d size=%u", (int)frame_size, quality, (unsigned)fb->len);
                return best_fb;
            }
#else
            g_runtime_jpeg_quality = quality;
            ESP_LOGI(TAG, "Capture accepted: frame=%d quality=%d size=%u", (int)frame_size, quality, (unsigned)fb->len);
            return best_fb;
#endif
        }
    }

    if (best_fb) {
        ESP_LOGW(TAG, "Capture above target even after UXGA->SXGA quality sweep; using best effort size=%u",
                 (unsigned)best_fb->len);
        g_runtime_jpeg_quality = best_quality;
    } else {
        ESP_LOGE(TAG, "Capture failed: no frame from any config");
    }
    return best_fb;
}

static void run_debug_5_sec_capture_mode() {
    ESP_LOGI(TAG, "DEBUG_5_SEC_CAPTURE enabled: skipping Wi-Fi/BLE");

    bool sd_ok = init_sd_card();
    g_app.sd_ready = sd_ok;
    if (!sd_ok) {
        ESP_LOGE(TAG, "Debug capture mode: SD init failed");
        return;
    }
    if (!init_camera()) {
        ESP_LOGE(TAG, "Debug capture mode: camera init failed");
        return;
    }

    ESP_LOGI(TAG, "Debug capture mode: waiting 5 seconds before capture...");
    vTaskDelay(pdMS_TO_TICKS(5000));

    camera_fb_t *fb = capture_frame_with_flush(DEBUG_5_SEC_FLUSH_FRAMES, DEBUG_5_SEC_FRAME_SETTLE_MS);
    if (!fb) {
        release_camera_after_capture();
        ESP_LOGE(TAG, "Debug capture mode: camera capture failed");
        return;
    }

    std::string saved_path;
    std::string save_err;
    if (!save_capture_to_sd(fb->buf, fb->len, saved_path, save_err)) {
        ESP_LOGE(TAG, "Debug capture mode: save failed: %s", save_err.c_str());
    } else {
        ESP_LOGI(TAG, "Debug capture mode: saved image at %s", saved_path.c_str());
    }
    esp_camera_fb_return(fb);
    release_camera_after_capture();
}

extern "C" void app_main(void) {
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ESP_ERROR_CHECK(nvs_flash_init());
    }

    g_state_lock = xSemaphoreCreateMutex();
#if DEBUG_5_SEC_CAPTURE != 0
#if DEBUG_5_SEC_SKIP_FLASH_PIN_CONTROL == 0
    force_camera_led_off();
#endif
#else
    force_camera_led_off();
#endif

#if DEBUG_5_SEC_CAPTURE != 0
    run_debug_5_sec_capture_mode();
    while (true) {
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
#endif

    init_wifi();

    bool sd_ok = init_sd_card();
    lock_state();
    g_app.sd_ready = sd_ok;
    if (sd_ok) {
        g_app.fs_current_path = kFsUiRoot;
        g_app.fs_cursor = 0;
        fs_refresh_locked();
    }
    unlock_state();

#if DEF_INPUT_MODE == 1
    if (DEF_INPUT_GPIO == GPIO_NUM_0) {
        g_camera_ready = false;
        ESP_LOGW(TAG, "GPIO0 input mode active: camera will init only during capture");
    } else
#endif
    if (!init_camera()) {
        lock_state();
        g_app.last_error = "camera init failed";
        unlock_state();
    }

    init_ble();

    uart_driver_install(UART_NUM_0, 1024, 0, 0, nullptr, 0);

    xTaskCreate(serial_task, "serial_task", 4096, nullptr, 5, nullptr);
#if DEF_INPUT_MODE == 1
    xTaskCreate(gpio0_input_task, "gpio0_input", 4096, nullptr, 5, nullptr);
#endif
    xTaskCreate(pump_task, "pump_task", 6144, nullptr, 5, nullptr);

    ESP_LOGI(TAG, "esp-even-cam started. Serial: '1' select, '2' next, 'prompt <text>' set extra prompt.");
}
