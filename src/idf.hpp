#pragma once
// exports.hpp has a pasted copy of this file: `pragma once` alone can't see that it's the same one
#ifndef MORGANA_IDF
#define MORGANA_IDF

#include <filesystem>
#include <fstream>
#include <iterator>
#include <string>

/*
 * The ESP-IDF project that boots a program of Carla, for the native Xtensa and for LLVM. The program
 * is `app_main`. The files in C are for the drivers of the IDF that are configured with structs: with
 * the names of the fields, the compiler of the IDF sees when a version changes them. Each one is only
 * linked in the programs that use that part of `hal` (carla-std/hal_esp32.crl).
 */
namespace idf_project {
    inline const char* adc_c = R"IDF(#include "esp_adc/adc_oneshot.h"
#include <sys/lock.h>

static adc_oneshot_unit_handle_t units[SOC_ADC_PERIPH_NUM];
static _lock_t lock;

int carla_esp_adc_start(int pin) {
    adc_unit_t unit; adc_channel_t channel;
    if( adc_oneshot_io_to_channel(pin, &unit, &channel) != ESP_OK ) return 0;
    _lock_acquire(&lock);
    adc_oneshot_unit_init_cfg_t of_unit = { .unit_id = unit };
    adc_oneshot_chan_cfg_t of_channel = { .atten = ADC_ATTEN_DB_12, .bitwidth = ADC_BITWIDTH_12 };
    int ok = (units[unit] || adc_oneshot_new_unit(&of_unit, &units[unit]) == ESP_OK)
          && adc_oneshot_config_channel(units[unit], channel, &of_channel) == ESP_OK;
    _lock_release(&lock);
    return ok;
}

// -1: the pin has no ADC, it wasn't started, or the Wi-Fi is using the second ADC
int carla_esp_adc_read(int pin) {
    adc_unit_t unit; adc_channel_t channel; int value;
    if( adc_oneshot_io_to_channel(pin, &unit, &channel) != ESP_OK || ! units[unit] ) return -1;
    return adc_oneshot_read(units[unit], channel, &value) == ESP_OK ? value : -1;
}
)IDF";

    inline const char* i2c_c = R"IDF(#include "driver/i2c_master.h"
#include "esp_log.h"
#include <sys/lock.h>

static struct {
    i2c_master_bus_handle_t bus;
    i2c_master_dev_handle_t device;     // the last one that was used
    int sda, scl, address, hz;
} buses[SOC_HP_I2C_NUM];
static _lock_t lock;

// Which one, or -1 when all of them are in other pins
int carla_esp_i2c_start(int sda, int scl) {
    int found = -1;
    _lock_acquire(&lock);
    esp_log_level_set("i2c.master", ESP_LOG_NONE);      // nobody answering is a result, not an error
    for( int k = 0; k < SOC_HP_I2C_NUM && found < 0; k++ ) {
        if( buses[k].bus ) { if( buses[k].sda == sda && buses[k].scl == scl ) found = k; continue; }
        i2c_master_bus_config_t of_bus = {
            .i2c_port = k, .sda_io_num = sda, .scl_io_num = scl, .clk_source = I2C_CLK_SRC_DEFAULT,
            .glitch_ignore_cnt = 7, .flags.enable_internal_pullup = 1,
        };
        if( i2c_new_master_bus(&of_bus, &buses[k].bus) != ESP_OK ) { buses[k].bus = NULL; continue; }
        buses[k].sda = sda; buses[k].scl = scl; found = k;
    }
    _lock_release(&lock);
    return found;
}

// Writes, reads, or writes and reads without letting the bus go. With nothing to move: is it there?
int carla_esp_i2c_move(int k, int hz, int address, const uint8_t* out, int out_count, uint8_t* in, int in_count) {
    if( k < 0 || k >= SOC_HP_I2C_NUM || ! buses[k].bus ) return 0;
    if( out_count <= 0 && in_count <= 0 ) return i2c_master_probe(buses[k].bus, address, 50) == ESP_OK;
    _lock_acquire(&lock);
    if( ! buses[k].device || buses[k].address != address || buses[k].hz != hz ) {
        if( buses[k].device ) i2c_master_bus_rm_device(buses[k].device);
        buses[k].device = NULL;
        i2c_device_config_t of_device = { .dev_addr_length = I2C_ADDR_BIT_LEN_7, .device_address = address, .scl_speed_hz = hz };
        if( i2c_master_bus_add_device(buses[k].bus, &of_device, &buses[k].device) != ESP_OK ) buses[k].device = NULL;
        buses[k].address = address; buses[k].hz = hz;
    }
    i2c_master_dev_handle_t device = buses[k].device;
    int limit = 100 + (int) (((long long) out_count + in_count) * 20000 / hz);      // ms: twice the time that it takes
    esp_err_t r = ! device ? ESP_FAIL
        : in_count <= 0    ? i2c_master_transmit(device, out, out_count, limit)
        : out_count <= 0   ? i2c_master_receive(device, in, in_count, limit)
                           : i2c_master_transmit_receive(device, out, out_count, in, in_count, limit);
    _lock_release(&lock);
    return r == ESP_OK;
}
)IDF";

    inline const char* spi_c = R"IDF(#include "driver/spi_master.h"

#if CONFIG_IDF_TARGET_ESP32
#define HOST SPI3_HOST
#else
#define HOST SPI2_HOST
#endif
#define MOST 32768

// The bus is made once, and each `spi_dma.init` adds one device to it. NULL when it can't.
void* carla_esp_spi_start(int sck, int mosi, int miso, int hz) {
    static int made;
    spi_bus_config_t of_bus = {
        .sclk_io_num = sck, .mosi_io_num = mosi, .miso_io_num = miso, .quadwp_io_num = -1, .quadhd_io_num = -1, .max_transfer_sz = MOST,
    };
    if( ! made && spi_bus_initialize(HOST, &of_bus, SPI_DMA_CH_AUTO) != ESP_OK ) return NULL;
    made = 1;
    spi_device_interface_config_t of_device = { .clock_speed_hz = hz, .mode = 0, .spics_io_num = -1, .queue_size = 1 };
    spi_device_handle_t device;
    return spi_bus_add_device(HOST, &of_device, &device) == ESP_OK ? device : NULL;
}

// The task sleeps while the DMA moves the bytes. `in` can be `out`, or NULL.
int carla_esp_spi_move(void* device, const uint8_t* out, uint8_t* in, int count) {
    while( count > 0 ) {
        int now = count > MOST ? MOST : count;
        spi_transaction_t move = { .length = now * 8, .tx_buffer = out, .rx_buffer = in };
        // a few bytes take less than what the task needs to sleep and wake up
        esp_err_t r = now <= 32 ? spi_device_polling_transmit(device, &move) : spi_device_transmit(device, &move);
        if( r != ESP_OK ) return 0;
        out += now; count -= now;
        if( in ) in += now;
    }
    return 1;
}
)IDF";

    inline const char* wifi_c = R"IDF(#include "sdkconfig.h"
#if CONFIG_SOC_WIFI_SUPPORTED
#include <stdlib.h>
#include <string.h>
#include "esp_event.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "esp_wifi.h"
#include "nvs_flash.h"

// The values of `wifi_state` in hal.crl
enum { OFF, IDLE, JOINING, CONNECTED, WRONG_PASSWORD, NOT_FOUND, LOST };
static volatile int state = OFF, wanted;
static esp_netif_t *station, *point;
static wifi_ap_record_t* found;
static uint16_t found_count;

static void on_event(void* arg, esp_event_base_t base, int32_t id, void* data) {
    if( base == IP_EVENT && id == IP_EVENT_STA_GOT_IP ) { state = CONNECTED; return; }
    if( base == IP_EVENT && id == IP_EVENT_STA_LOST_IP ) { if( state == CONNECTED ) state = JOINING; return; }
    if( base != WIFI_EVENT || id != WIFI_EVENT_STA_DISCONNECTED ) return;
    if( ! wanted ) { state = IDLE; return; }
    switch( ((wifi_event_sta_disconnected_t*) data)->reason ) {
        case WIFI_REASON_AUTH_EXPIRE: case WIFI_REASON_4WAY_HANDSHAKE_TIMEOUT: case WIFI_REASON_AUTH_FAIL:
        case WIFI_REASON_HANDSHAKE_TIMEOUT: case WIFI_REASON_MIC_FAILURE: state = WRONG_PASSWORD; break;
        case WIFI_REASON_NO_AP_FOUND: case WIFI_REASON_NO_AP_FOUND_W_COMPATIBLE_SECURITY:
        case WIFI_REASON_NO_AP_FOUND_IN_AUTHMODE_THRESHOLD: case WIFI_REASON_NO_AP_FOUND_IN_RSSI_THRESHOLD: state = NOT_FOUND; break;
        default: state = LOST;
    }
    esp_wifi_connect();         // and tries again, until `leave`
}

int carla_esp_wifi_start(void) {
    if( state != OFF ) return 1;
    // what the chip says by itself goes to the same serial port of the program
    for( const char* const* tag = (const char* const[]) { "wifi", "wifi_init", "phy_init", "pp", "net80211", "esp_netif_handlers", NULL }; *tag; tag++ )
        esp_log_level_set(*tag, ESP_LOG_WARN);
    esp_err_t r = nvs_flash_init();
    if( r == ESP_ERR_NVS_NO_FREE_PAGES || r == ESP_ERR_NVS_NEW_VERSION_FOUND ) {
        if( nvs_flash_erase() != ESP_OK ) return 0;
        r = nvs_flash_init();
    }
    if( r != ESP_OK || esp_netif_init() != ESP_OK ) return 0;
    r = esp_event_loop_create_default();
    if( r != ESP_OK && r != ESP_ERR_INVALID_STATE ) return 0;          // somebody already made it
    if( ! station ) station = esp_netif_create_default_wifi_sta();
    wifi_init_config_t first = WIFI_INIT_CONFIG_DEFAULT();
    if( ! station || esp_wifi_init(&first) != ESP_OK ) return 0;
    if( esp_wifi_set_storage(WIFI_STORAGE_RAM) != ESP_OK
     || esp_event_handler_register(WIFI_EVENT, ESP_EVENT_ANY_ID, on_event, NULL) != ESP_OK
     || esp_event_handler_register(IP_EVENT, ESP_EVENT_ANY_ID, on_event, NULL) != ESP_OK
     || esp_wifi_set_mode(WIFI_MODE_STA) != ESP_OK || esp_wifi_start() != ESP_OK ) return 0;
    state = IDLE;
    return 1;
}

int carla_esp_wifi_state(void) { return state; }

int carla_esp_wifi_join(const char* name, const char* password) {
    wifi_config_t to = { 0 };
    size_t n = strlen(name), p = strlen(password);
    if( state == OFF || ! n || n > sizeof to.sta.ssid || p > sizeof to.sta.password ) return 0;
    memcpy(to.sta.ssid, name, n);
    memcpy(to.sta.password, password, p);
    to.sta.threshold.authmode = p ? WIFI_AUTH_WPA2_PSK : WIFI_AUTH_OPEN;      // never less than what was asked
    to.sta.pmf_cfg.capable = true;
    wanted = 0;
    esp_wifi_disconnect();
    if( esp_wifi_set_config(WIFI_IF_STA, &to) != ESP_OK ) return 0;
    state = JOINING; wanted = 1;
    esp_err_t r = esp_wifi_connect();
    return r == ESP_OK;
}

void carla_esp_wifi_leave(void) { if( state != OFF ) { wanted = 0; esp_wifi_disconnect(); state = IDLE; } }

static uint32_t address_of(esp_netif_t* of) {
    esp_netif_ip_info_t ip;
    return of && esp_netif_get_ip_info(of, &ip) == ESP_OK ? ip.ip.addr : 0;
}
uint32_t carla_esp_wifi_address(void) { return state == CONNECTED ? address_of(station) : address_of(point); }

int carla_esp_wifi_signal(void) {
    int rssi;
    return state == CONNECTED && esp_wifi_sta_get_rssi(&rssi) == ESP_OK ? rssi : 0;
}

void carla_esp_wifi_mac(uint8_t* to) { esp_wifi_get_mac(WIFI_IF_STA, to); }

int carla_esp_wifi_share(const char* name, const char* password, int channel) {
    wifi_config_t of = { 0 };
    size_t n = strlen(name), p = strlen(password);
    // WPA2 has no password of less than 8: an open network is only what was asked for, with ""
    if( state == OFF || ! n || n > sizeof of.ap.ssid || (p && p < 8) || p >= sizeof of.ap.password ) return 0;
    memcpy(of.ap.ssid, name, n);
    memcpy(of.ap.password, password, p);
    of.ap.ssid_len = n;
    of.ap.channel = channel;
    of.ap.max_connection = 4;
    of.ap.authmode = p ? WIFI_AUTH_WPA2_PSK : WIFI_AUTH_OPEN;
    if( ! point ) point = esp_netif_create_default_wifi_ap();
    return point && esp_wifi_set_mode(WIFI_MODE_APSTA) == ESP_OK && esp_wifi_set_config(WIFI_IF_AP, &of) == ESP_OK;
}

int carla_esp_wifi_guests(void) {
    wifi_sta_list_t all;
    return point && esp_wifi_ap_get_sta_list(&all) == ESP_OK ? all.num : 0;
}

int carla_esp_wifi_scan(void) {
    free(found); found = NULL; found_count = 0;
    uint16_t count = 0;
    if( state == OFF || esp_wifi_scan_start(NULL, true) != ESP_OK || esp_wifi_scan_get_ap_num(&count) != ESP_OK ) return -1;
    if( count > 32 ) count = 32;
    if( ! count || ! (found = malloc(count * sizeof *found)) ) { esp_wifi_clear_ap_list(); return count ? -1 : 0; }
    if( esp_wifi_scan_get_ap_records(&count, found) != ESP_OK ) return -1;
    return found_count = count;
}

// `name` has room for 33 bytes
int carla_esp_wifi_found(int k, char* name, int* rssi, int* channel, int* open) {
    if( k < 0 || k >= found_count ) return 0;
    memcpy(name, found[k].ssid, 32); name[32] = 0;
    *rssi = found[k].rssi; *channel = found[k].primary; *open = found[k].authmode == WIFI_AUTH_OPEN;
    return 1;
}
#endif
)IDF";

    // unchanged: the IDF doesn't build everything again
    inline void write_file(const std::filesystem::path& f, const std::string& text) {
        std::filesystem::create_directories(f.parent_path());
        std::ifstream in(f);
        std::string old((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
        if( in.is_open() && old == text ) return;
        std::ofstream(f) << text;
    }

    // `source` is a file of main/, and `more` other lines of its CMakeLists.txt
    inline void write(const std::filesystem::path& idf, const std::string& name, const std::string& source, const std::string& more = "") {
        write_file(idf / "CMakeLists.txt",
            "cmake_minimum_required(VERSION 3.16)\n"
            "include($ENV{IDF_PATH}/tools/cmake/project.cmake)\n"
            "project(" + name + ")\n");
        write_file(idf / "main" / "CMakeLists.txt",
            "idf_component_register(SRCS \"" + source + "\" \"carla_adc.c\" \"carla_i2c.c\" \"carla_spi.c\" \"carla_wifi.c\" INCLUDE_DIRS \".\")\n" + more);
        const std::string mark = "/* Made by Morgana: src/idf.hpp */\n";
        write_file(idf / "main" / "carla_adc.c",  mark + adc_c);
        write_file(idf / "main" / "carla_i2c.c",  mark + i2c_c);
        write_file(idf / "main" / "carla_spi.c",  mark + spi_c);
        write_file(idf / "main" / "carla_wifi.c", mark + wifi_c);
    }
}

#endif
