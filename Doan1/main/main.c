#include <stdio.h>
#include <stdint.h>
#include <stdbool.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <time.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "driver/uart.h"
#include "driver/i2c_master.h"
#include "nvs_flash.h"
#include "esp_log.h"
#include "esp_wifi.h"
#include "esp_event.h"
#include "esp_netif.h"
#include "esp_http_server.h"

/* ---------- CAU HINH ---------- */
#define NODE_ID     "train01"
#define AP_SSID     "TAU01-ESP32"                
#define AP_PASS     "12345678"                    
#define LOG_N       1800                         
#define GPS_UART    UART_NUM_2
#define GPS_RX_PIN  16                           
#define GPS_TX_PIN  17                            
#define I2C_SDA     21
#define I2C_SCL     22
#define MPU_ADDR    0x68

static const char *TAG = "NODE";

// Cam bien (chi node_task doc/ghi) 
static i2c_master_bus_handle_t i2c_bus;
static i2c_master_dev_handle_t mpu;
static float  acc[3], rest[3];          
static int    imu_ok;
static int    fix, sats, inview;
static double lat, lon;
static float  speed_ms, hdop = 99.0f;
static TickType_t rmc_tick, gps_epoch_tick;
static uint32_t gps_epoch;                        

// Mau du lieu: node_task ghi, web server doc (qua mutex)
typedef struct {
    uint32_t t, unix_utc;                         // giay ke tu luc bat nguon, gio UTC tu GPS
    int32_t  lat_e6, lon_e6;                      // do * 1e6
    float    speed_ms, acc[3], hdop;
    uint8_t  sats, inview, status;                // status: 0 no_gps, 1 warn, 2 ok
} sample_t;
static const char *STATUS_NAME[] = {"no_gps", "warn", "ok"};

static sample_t *ring, cur;
static int head, count;
static SemaphoreHandle_t mtx;

// IMU MPU6050 
static esp_err_t mpu_rd(uint8_t reg, uint8_t *d, size_t n)
{
    return i2c_master_transmit_receive(mpu, &reg, 1, d, n, 100);
}

static void mpu_cfg(void)
{
    static const uint8_t cfg[][2] = {{0x6B, 0x00}, {0x1C, 0x00}, {0x1A, 0x03}};  
    for (int i = 0; i < 3; i++) i2c_master_transmit(mpu, cfg[i], 2, 100);
}

static esp_err_t mpu_acc_g(float a[3])
{
    uint8_t d[6];
    esp_err_t e = mpu_rd(0x3B, d, 6);
    for (int i = 0; i < 3 && e == ESP_OK; i++) a[i] = (int16_t)((d[2 * i] << 8) | d[2 * i + 1]) / 16384.0f;
    return e;
}

static void imu_init(void)
{
    i2c_master_bus_config_t bc = {
        .i2c_port = I2C_NUM_0, .sda_io_num = I2C_SDA, .scl_io_num = I2C_SCL,
        .clk_source = I2C_CLK_SRC_DEFAULT, .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,
    };
    ESP_ERROR_CHECK(i2c_new_master_bus(&bc, &i2c_bus));
    i2c_device_config_t dc = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7, .device_address = MPU_ADDR,
        .scl_speed_hz = 100000,                       // 100 kHz cho day jumper
    };
    ESP_ERROR_CHECK(i2c_master_bus_add_device(i2c_bus, &dc, &mpu));

    vTaskDelay(pdMS_TO_TICKS(150));
    uint8_t who = 0;
    esp_err_t e = ESP_FAIL;
    for (int i = 0; i < 5 && e != ESP_OK; i++) {
        e = mpu_rd(0x75, &who, 1);
        if (e != ESP_OK) vTaskDelay(pdMS_TO_TICKS(100));
    }
    mpu_cfg();
    vTaskDelay(pdMS_TO_TICKS(100));

// Lay muc dung yen lam moc 0: khu ca trong luc va do lech (offset) cua cam bien
    ESP_LOGI(TAG, "Hieu chuan MPU, GIU YEN module trong 2 giay...");
    float sum[3] = {0};
    int n = 0;
    for (int i = 0; i < 100; i++) {
        float a[3];
        if (mpu_acc_g(a) == ESP_OK) { for (int k = 0; k < 3; k++) sum[k] += a[k]; n++; }
        vTaskDelay(pdMS_TO_TICKS(20));
    }
    if (!n) { ESP_LOGE(TAG, "Khong doc duoc MPU"); return; }
    for (int k = 0; k < 3; k++) rest[k] = sum[k] / n;
    ESP_LOGI(TAG, "Muc dung yen (g): X=%.3f Y=%.3f Z=%.3f", rest[0], rest[1], rest[2]);
    imu_ok = 1;
}

static void imu_step(void)
{
    static int fail;
    float a[3];
    if (!imu_ok) return;
    if (mpu_acc_g(a) == ESP_OK) {
        fail = 0;
        for (int i = 0; i < 3; i++) acc[i] += 0.1f * ((a[i] - rest[i]) * 9.81f - acc[i]);   // loc thong thap, giam rung
    } else if (++fail >= 3) {                         // loi lien tiep: reset bus, cau hinh lai MPU
        ESP_LOGW(TAG, "I2C loi lien tiep, reset bus va cau hinh lai MPU");
        i2c_master_bus_reset(i2c_bus);
        vTaskDelay(pdMS_TO_TICKS(50));
        mpu_cfg();
        fail = 0;
    }
}

// GPS NEO-6M
static double nmea_deg(const char *s, char hemi)
{
    double v = atof(s);
    int deg = (int)(v / 100);
    double d = deg + (v - deg * 100) / 60.0;
    return (hemi == 'S' || hemi == 'W') ? -d : d;
}

static uint32_t to_epoch(int y, int m, int d, int hh, int mm, int ss)
{
    y -= (m <= 2);
    int era = y / 400, yoe = y - era * 400;
    int doy = (153 * (m + (m > 2 ? -3 : 9)) + 2) / 5 + d - 1;
    int doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
    return (uint32_t)((era * 146097L + doe - 719468L) * 86400L + hh * 3600 + mm * 60 + ss);
}

static void gps_line(char *line)
{
    char *f[20];
    int n = 0;
    f[n++] = line;
    for (char *p = line; *p && n < 20; p++)
        if (*p == ',' || *p == '*') { *p = '\0'; f[n++] = p + 1; }
    if (strlen(f[0]) < 6) return;
    const char *type = f[0] + 3;

    if (n >= 10 && !strcmp(type, "GGA")) {
        sats = atoi(f[7]);
        hdop = f[8][0] ? (float)atof(f[8]) : 99.0f;
    } else if (n >= 4 && !strcmp(type, "GSV") && f[2][0] == '1') {
        inview = atoi(f[3]);                          // so ve tinh thay duoc
    } else if (n >= 10 && !strcmp(type, "RMC")) {
        rmc_tick = xTaskGetTickCount();
        fix = (f[2][0] == 'A');
        if (fix && f[1][0] && f[9][0]) {                       // gio UTC + ngay tu GPS
            int hms = atoi(f[1]), dmy = atoi(f[9]);
            gps_epoch = to_epoch(2000 + dmy % 100, (dmy / 100) % 100, dmy / 10000,
                                 hms / 10000, (hms / 100) % 100, hms % 100);
            gps_epoch_tick = rmc_tick;
        }
        if (fix) {
            lat = nmea_deg(f[3], f[4][0]);
            lon = nmea_deg(f[5], f[6][0]);
            double kmh = atof(f[7]) * 1.852;
            speed_ms = (kmh < 2.0) ? 0.0f : (float)(kmh / 3.6);   // duoi 2 km/h coi la dung yen
        }
    }
}

static void gps_init(void)
{
    uart_config_t cfg = {
        .baud_rate = 9600, .data_bits = UART_DATA_8_BITS, .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1, .flow_ctrl = UART_HW_FLOWCTRL_DISABLE, .source_clk = UART_SCLK_DEFAULT,
    };
    uart_driver_install(GPS_UART, 4096, 0, 0, NULL, 0);
    uart_param_config(GPS_UART, &cfg);
    uart_set_pin(GPS_UART, GPS_TX_PIN, GPS_RX_PIN, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);
}

static void gps_poll(void)                            // doc het byte dang cho, ghep thanh tung dong NMEA
{
    static char line[128];
    static int idx;
    uint8_t buf[128];
    int len;
    while ((len = uart_read_bytes(GPS_UART, buf, sizeof(buf), 0)) > 0) {
        for (int i = 0; i < len; i++) {
            char c = (char)buf[i];
            if (c == '$') { idx = 0; line[idx++] = c; }
            else if (c == '\n') { line[idx] = '\0'; if (idx > 6 && line[0] == '$') gps_line(line); idx = 0; }
            else if (idx > 0 && idx < (int)sizeof(line) - 1 && c != '\r') line[idx++] = c;
        }
    }
}

// Luu mau + Web server 
static void store(const sample_t *s)
{
    xSemaphoreTake(mtx, portMAX_DELAY);
    cur = *s;
    if (ring) {
        ring[head] = *s;
        head = (head + 1) % LOG_N;
        if (count < LOG_N) count++;
    }
    xSemaphoreGive(mtx);
}

static void vn_time(uint32_t unix_utc, char *out, size_t n)      // gio Viet Nam = UTC+7
{
    if (!unix_utc) { snprintf(out, n, "-"); return; }
    time_t t = (time_t)unix_utc + 7 * 3600;
    struct tm tmv;
    gmtime_r(&t, &tmv);
    strftime(out, n, "%d/%m %H:%M:%S", &tmv);
}

// Trang web + Leaflet (da nen gzip, nhung san trong flash qua EMBED_FILES) 
extern const uint8_t index_start[] asm("_binary_index_html_gz_start");
extern const uint8_t index_end[]   asm("_binary_index_html_gz_end");
extern const uint8_t ljs_start[]   asm("_binary_leaflet_js_gz_start");
extern const uint8_t ljs_end[]     asm("_binary_leaflet_js_gz_end");
extern const uint8_t lcss_start[]  asm("_binary_leaflet_css_gz_start");
extern const uint8_t lcss_end[]    asm("_binary_leaflet_css_gz_end");

static esp_err_t send_gz(httpd_req_t *req, const char *type, const uint8_t *s, const uint8_t *e, const char *cache)
{
    httpd_resp_set_type(req, type);
    httpd_resp_set_hdr(req, "Content-Encoding", "gzip");
    httpd_resp_set_hdr(req, "Cache-Control", cache);
    return httpd_resp_send(req, (const char *)s, (ssize_t)(e - s));
}

static esp_err_t h_root(httpd_req_t *req)
{
    return send_gz(req, "text/html; charset=utf-8", index_start, index_end, "no-cache");
}

static esp_err_t h_ljs(httpd_req_t *req)
{
    return send_gz(req, "application/javascript", ljs_start, ljs_end, "max-age=86400");
}

static esp_err_t h_lcss(httpd_req_t *req)
{
    return send_gz(req, "text/css", lcss_start, lcss_end, "max-age=86400");
}

static esp_err_t h_data(httpd_req_t *req)
{
    sample_t s;
    int n;
    xSemaphoreTake(mtx, portMAX_DELAY);
    s = cur;
    n = count;
    xSemaphoreGive(mtx);

    char vn[24], buf[400];
    vn_time(s.unix_utc, vn, sizeof(vn));
    float amag = sqrtf(s.acc[0] * s.acc[0] + s.acc[1] * s.acc[1] + s.acc[2] * s.acc[2]);
    int len = snprintf(buf, sizeof(buf),
        "{\"fix\":%d,\"lat\":%.6f,\"lon\":%.6f,\"speed\":%.2f,\"sats\":%d,\"inview\":%d,\"hdop\":%.1f,"
        "\"acc\":[%.2f,%.2f,%.2f],\"amag\":%.2f,\"status\":\"%s\",\"n\":%d,\"vn\":\"%s\"}",
        s.status != 0, s.lat_e6 / 1e6, s.lon_e6 / 1e6, s.speed_ms, s.sats, s.inview, s.hdop,
        s.acc[0], s.acc[1], s.acc[2], amag, STATUS_NAME[s.status], n, vn);
    if (len > (int)sizeof(buf)) len = (int)sizeof(buf);
    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    return httpd_resp_send(req, buf, len);
}

static esp_err_t h_csv(httpd_req_t *req)
{
    httpd_resp_set_type(req, "text/csv; charset=utf-8");
    httpd_resp_set_hdr(req, "Content-Disposition", "attachment; filename=\"hanh_trinh.csv\"");
    static const char hdr[] = "\xEF\xBB\xBF" "gio_vn,t_s,lat,lon,speed_kmh,ax,ay,az,sats,hdop,status\n";
    httpd_resp_send_chunk(req, hdr, sizeof(hdr) - 1);

    xSemaphoreTake(mtx, portMAX_DELAY);
    int total = count, first = (head - count + LOG_N) % LOG_N;
    xSemaphoreGive(mtx);

    sample_t batch[16];
    char out[2048];
    for (int i = 0; i < total; i += 16) {
        int m = (total - i < 16) ? total - i : 16;
        xSemaphoreTake(mtx, portMAX_DELAY);
        for (int k = 0; k < m; k++) batch[k] = ring[(first + i + k) % LOG_N];
        xSemaphoreGive(mtx);
        int len = 0;
        for (int k = 0; k < m; k++) {
            char vn[24];
            vn_time(batch[k].unix_utc, vn, sizeof(vn));
            len += snprintf(out + len, sizeof(out) - len, "%s,%lu,%.6f,%.6f,%.1f,%.2f,%.2f,%.2f,%d,%.1f,%s\n",
                            vn, (unsigned long)batch[k].t, batch[k].lat_e6 / 1e6, batch[k].lon_e6 / 1e6,
                            batch[k].speed_ms * 3.6f, batch[k].acc[0], batch[k].acc[1], batch[k].acc[2],
                            batch[k].sats, batch[k].hdop, STATUS_NAME[batch[k].status]);
        }
        if (len > (int)sizeof(out)) len = (int)sizeof(out);
        if (httpd_resp_send_chunk(req, out, len) != ESP_OK) return ESP_FAIL;
    }
    return httpd_resp_send_chunk(req, NULL, 0);
}

static esp_err_t h_clear(httpd_req_t *req)
{
    xSemaphoreTake(mtx, portMAX_DELAY);
    head = count = 0;
    xSemaphoreGive(mtx);
    httpd_resp_set_status(req, "303 See Other");
    httpd_resp_set_hdr(req, "Location", "/");
    return httpd_resp_send(req, NULL, 0);
}

// Ban do the gioi (da nen gzip, nhung san trong flash qua EMBED_FILES) 
extern const uint8_t world_start[] asm("_binary_world_json_gz_start");
extern const uint8_t world_end[]   asm("_binary_world_json_gz_end");

static esp_err_t h_world(httpd_req_t *req)
{
    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_hdr(req, "Content-Encoding", "gzip");
    httpd_resp_set_hdr(req, "Cache-Control", "max-age=86400");
    return httpd_resp_send(req, (const char *)world_start, (ssize_t)(world_end - world_start));
}

// Ban do Viet Nam chi tiet ngoai tuyen (gzip, nhung san trong flash) 
extern const uint8_t vn_start[] asm("_binary_vn_json_gz_start");
extern const uint8_t vn_end[]   asm("_binary_vn_json_gz_end");

static esp_err_t h_vn(httpd_req_t *req)
{
    return send_gz(req, "application/json", vn_start, vn_end, "max-age=86400");
}

static esp_err_t h_track(httpd_req_t *req)                // duong di da ghi: [[kinh_e6, vi_e6], ...] toi da ~420 diem
{
    int32_t (*pts)[2] = malloc(sizeof(int32_t) * 2 * 420);
    if (!pts) return ESP_FAIL;
    int n = 0;
    xSemaphoreTake(mtx, portMAX_DELAY);
    int total = count, first = (head - count + LOG_N) % LOG_N, step = total / 400 + 1;
    for (int i = 0; i < total && n < 420; i += step) {
        const sample_t *s = &ring[(first + i) % LOG_N];
        if (s->status != 0) { pts[n][0] = s->lon_e6; pts[n][1] = s->lat_e6; n++; }
    }
    xSemaphoreGive(mtx);

    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    char out[1024];
    int len = 0;
    httpd_resp_send_chunk(req, "[", 1);
    for (int i = 0; i < n; i++) {
        len += snprintf(out + len, sizeof(out) - len, "%s[%ld,%ld]", i ? "," : "", (long)pts[i][0], (long)pts[i][1]);
        if (len > 960) { httpd_resp_send_chunk(req, out, len); len = 0; }     // con du cho muc tiep theo
    }
    if (len) httpd_resp_send_chunk(req, out, len);
    httpd_resp_send_chunk(req, "]", 1);
    free(pts);
    return httpd_resp_send_chunk(req, NULL, 0);
}

static void web_start(void)
{
    httpd_config_t cfg = HTTPD_DEFAULT_CONFIG();
    cfg.stack_size = 6144;
    cfg.max_uri_handlers = 12;      // mac dinh chi 8 route
    cfg.lru_purge_enable = true;    // trinh duyet mo nhieu ket noi song song de tai Leaflet
    httpd_handle_t srv = NULL;
    ESP_ERROR_CHECK(httpd_start(&srv, &cfg));
    static const httpd_uri_t routes[] = {
        {.uri = "/",        .method = HTTP_GET, .handler = h_root},
        {.uri = "/data",    .method = HTTP_GET, .handler = h_data},
        {.uri = "/log.csv", .method = HTTP_GET, .handler = h_csv},
        {.uri = "/clear",   .method = HTTP_GET, .handler = h_clear},
        {.uri = "/world.bin", .method = HTTP_GET, .handler = h_world},
        {.uri = "/vn.bin",  .method = HTTP_GET, .handler = h_vn},
        {.uri = "/leaflet.js",  .method = HTTP_GET, .handler = h_ljs},
        {.uri = "/leaflet.css", .method = HTTP_GET, .handler = h_lcss},
        {.uri = "/track",   .method = HTTP_GET, .handler = h_track},
    };
    for (int i = 0; i < (int)(sizeof(routes) / sizeof(routes[0])); i++) httpd_register_uri_handler(srv, &routes[i]);
}

// WiFi: ESP32 tu phat WiFi (soft-AP) 
static void on_event(void *arg, esp_event_base_t base, int32_t id, void *data)
{
    if (base == WIFI_EVENT && id == WIFI_EVENT_AP_STACONNECTED) {
        ESP_LOGI(TAG, "Co thiet bi vua noi vao WiFi cua ESP32");
    } else if (base == WIFI_EVENT && id == WIFI_EVENT_AP_STADISCONNECTED) {
        ESP_LOGI(TAG, "Thiet bi da roi WiFi");
    }
}

static void wifi_ap_start(void)
{
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    esp_netif_create_default_wifi_ap();                       // dia chi mac dinh: 192.168.4.1
    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));
    ESP_ERROR_CHECK(esp_event_handler_register(WIFI_EVENT, ESP_EVENT_ANY_ID, on_event, NULL));

    wifi_config_t wc = {0};
    strncpy((char *)wc.ap.ssid, AP_SSID, sizeof(wc.ap.ssid) - 1);
    wc.ap.ssid_len = (uint8_t)strlen(AP_SSID);
    strncpy((char *)wc.ap.password, AP_PASS, sizeof(wc.ap.password) - 1);
    wc.ap.channel = 1;
    wc.ap.max_connection = 4;
    wc.ap.authmode = (strlen(AP_PASS) >= 8) ? WIFI_AUTH_WPA2_PSK : WIFI_AUTH_OPEN;
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_AP));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_AP, &wc));
    ESP_ERROR_CHECK(esp_wifi_start());
    ESP_ERROR_CHECK(esp_wifi_set_max_tx_power(60));          // 15 dBm (mac dinh 20): giam dong dinh, do sut ap khi dung sac/pin yeu
    ESP_LOGI(TAG, "WiFi '%s' dang phat. Noi dien thoai vao roi mo http://192.168.4.1", AP_SSID);
}

// Task chinh
static void node_task(void *arg)
{
    gps_init();                                       // UART giu san du lieu NMEA trong luc cho
    wifi_ap_start();                                  // phat WiFi truoc: dien thoai thay mang sau ~1 giay
    web_start();
    imu_init();                                       // mat ~2 giay, giu yen board

    TickType_t next = xTaskGetTickCount() + pdMS_TO_TICKS(1000);
    for (;;) {
        imu_step();                                   // 50 Hz
        gps_poll();

        if ((int32_t)(xTaskGetTickCount() - next) >= 0) {        
            next += pdMS_TO_TICKS(1000);
            TickType_t now = xTaskGetTickCount();
            int fresh = fix && (now - rmc_tick) < pdMS_TO_TICKS(5000);

            sample_t s = {0};
            s.t = (uint32_t)(now / configTICK_RATE_HZ);
            s.unix_utc = gps_epoch ? gps_epoch + (now - gps_epoch_tick) / configTICK_RATE_HZ : 0;
            s.lat_e6 = fresh ? (int32_t)llround(lat * 1e6) : 0;
            s.lon_e6 = fresh ? (int32_t)llround(lon * 1e6) : 0;
            s.speed_ms = fresh ? speed_ms : 0.0f;
            for (int i = 0; i < 3; i++) s.acc[i] = acc[i];
            s.hdop = hdop;
            s.sats = (uint8_t)sats;
            s.inview = (uint8_t)inview;
            s.status = !fresh ? 0 : (sats < 5 || hdop > 2.5f) ? 1 : 2;
            store(&s);

            ESP_LOGI(TAG, "t=%lus | GPS %s thay %d dung %d VT hdop %.1f | %.6f, %.6f | %.1f m/s | |a|=%.2f | mau=%d",
                     (unsigned long)s.t, fresh ? "fix" : "chua fix", inview, sats, hdop, lat, lon, speed_ms,
                     sqrtf(acc[0] * acc[0] + acc[1] * acc[1] + acc[2] * acc[2]), count);
        }
        vTaskDelay(pdMS_TO_TICKS(20));
    }
}

void app_main(void)
{
    esp_err_t r = nvs_flash_init();
    if (r == ESP_ERR_NVS_NO_FREE_PAGES || r == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        r = nvs_flash_init();
    }
    ESP_ERROR_CHECK(r);

    mtx = xSemaphoreCreateMutex();
    ring = calloc(LOG_N, sizeof(sample_t));
    if (!ring) ESP_LOGE(TAG, "Khong du RAM cho bo nho ghi (LOG_N=%d), giam LOG_N", LOG_N);
    xTaskCreate(node_task, "node", 8192, NULL, 5, NULL);
}