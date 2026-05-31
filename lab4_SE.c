/*
 * Laboratorio 4 - Sistemas Embebidos - EIA 2026-1
 * Panel de mensajeria industrial con acceso restringido
 * ESP-IDF puro + NimBLE, sin librerias de terceros
 *
 * Pines:
 *   RC522  : SDA=5  SCK=18  MOSI=23  MISO=19  RST=4   (SPI)
 *   DS1307 : SDA=21  SCL=22                            (I2C)
 *   LCD    : SDA=21  SCL=22  (mismo bus I2C, addr 0x27)(I2C)
 *   LED R  : GPIO 2   (+ R 220Ω a GND)
 *   LED G  : GPIO 15  (+ R 220Ω a GND)
 *   LED B  : GPIO 16  (RX2)
 *   Buzzer : GPIO 17  (TX2)
 *
 * PRIMER USO: flashea, abre el monitor serie, acerca una tarjeta
 * y copia el UID que aparece en el log dentro de AUTHORIZED_UIDS[].
 *
 * NOTA LCD: si no se ve nada, ajusta el potenciometro de contraste
 * del modulo I2C. Si sigue sin verse, cambia LCD_I2C_ADDR a 0x3F.
 */

#include <stdio.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "driver/gpio.h"
#include "driver/spi_master.h"
#include "driver/i2c.h"
#include "driver/ledc.h"
#include "rom/ets_sys.h"
#include "esp_log.h"
#include "nvs_flash.h"
/* NimBLE */
#include "nimble/nimble_port.h"
#include "nimble/nimble_port_freertos.h"
#include "host/ble_hs.h"
#include "host/ble_uuid.h"
#include "services/gap/ble_svc_gap.h"
#include "services/gatt/ble_svc_gatt.h"

static const char *TAG = "LAB4";

/* ════════════════════════════════════════════════════════════
 * CREDENCIALES AUTORIZADAS
 * Sustituye los bytes con los UIDs reales de tus tarjetas.
 * ════════════════════════════════════════════════════════════ */
typedef struct { uint8_t b[4]; } uid_t;

static const uid_t AUTHORIZED_UIDS[] = {
    { .b = {0x26, 0xBD, 0x23, 0x73} },
    { .b = {0x44, 0xBD, 0x72, 0x93} },
    { .b = {0xF6, 0xDF, 0x49, 0x28} },
};
#define NUM_AUTH  (sizeof(AUTHORIZED_UIDS) / sizeof(AUTHORIZED_UIDS[0]))

/* ════════════════════════════════════════════════════════════
 * PINES
 * ════════════════════════════════════════════════════════════ */
#define RC522_CS    15
#define RC522_SCK   18
#define RC522_MOSI  23
#define RC522_MISO  19
#define RC522_RST   4
#define I2C_SDA     21
#define I2C_SCL     22
/* LCD en bus I2C separado */
#define LCD_I2C_SDA 25
#define LCD_I2C_SCL 26
#define LED_RED     2
#define LED_GREEN   33
#define LED_BLUE    16
#define PIN_BUZZER  17

/* ════════════════════════════════════════════════════════════
 * COLA DE EVENTOS
 * ════════════════════════════════════════════════════════════ */
typedef enum { EVT_RFID_OK, EVT_RFID_FAIL, EVT_BLE_MSG } evt_type_t;
typedef struct { evt_type_t type; char msg[17]; } evt_t;
static QueueHandle_t g_queue;

/* ════════════════════════════════════════════════════════════
 * I2C - BUS COMPARTIDO (DS1307 + LCD)
 * ════════════════════════════════════════════════════════════ */
static void i2c_init(void) {
    i2c_config_t c = {
        .mode             = I2C_MODE_MASTER,
        .sda_io_num       = I2C_SDA,
        .scl_io_num       = I2C_SCL,
        .sda_pullup_en    = GPIO_PULLUP_ENABLE,
        .scl_pullup_en    = GPIO_PULLUP_ENABLE,
        .master.clk_speed = 100000,
    };
    i2c_param_config(I2C_NUM_0, &c);
    i2c_driver_install(I2C_NUM_0, I2C_MODE_MASTER, 0, 0, 0);
}

/* Bus I2C exclusivo para el LCD (aislado del DS1307) */
static void i2c_lcd_init(void) {
    i2c_config_t c = {
        .mode             = I2C_MODE_MASTER,
        .sda_io_num       = LCD_I2C_SDA,
        .scl_io_num       = LCD_I2C_SCL,
        .sda_pullup_en    = GPIO_PULLUP_ENABLE,
        .scl_pullup_en    = GPIO_PULLUP_ENABLE,
        .master.clk_speed = 50000,   /* 50 kHz: mas tolerante con nivel 5V */
    };
    i2c_param_config(I2C_NUM_1, &c);
    i2c_driver_install(I2C_NUM_1, I2C_MODE_MASTER, 0, 0, 0);
}

/* ════════════════════════════════════════════════════════════
 * DS1307 - DRIVER I2C
 * ════════════════════════════════════════════════════════════ */
#define DS1307_ADDR 0x68

static uint8_t bcd2dec(uint8_t b) { return (b >> 4) * 10 + (b & 0x0F); }

static void ds1307_init(void) {
    uint8_t sec;
    i2c_cmd_handle_t cmd = i2c_cmd_link_create();
    i2c_master_start(cmd);
    i2c_master_write_byte(cmd, (DS1307_ADDR << 1) | I2C_MASTER_WRITE, true);
    i2c_master_write_byte(cmd, 0x00, true);
    i2c_master_start(cmd);
    i2c_master_write_byte(cmd, (DS1307_ADDR << 1) | I2C_MASTER_READ, true);
    i2c_master_read_byte(cmd, &sec, I2C_MASTER_NACK);
    i2c_master_stop(cmd);
    i2c_master_cmd_begin(I2C_NUM_0, cmd, pdMS_TO_TICKS(100));
    i2c_cmd_link_delete(cmd);

    if (sec & 0x80) {
        uint8_t d[3] = {0, 0, 0};
        cmd = i2c_cmd_link_create();
        i2c_master_start(cmd);
        i2c_master_write_byte(cmd, (DS1307_ADDR << 1) | I2C_MASTER_WRITE, true);
        i2c_master_write_byte(cmd, 0x00, true);
        i2c_master_write(cmd, d, 3, true);
        i2c_master_stop(cmd);
        i2c_master_cmd_begin(I2C_NUM_0, cmd, pdMS_TO_TICKS(100));
        i2c_cmd_link_delete(cmd);
    }
}

static void ds1307_get_time(uint8_t *h, uint8_t *m, uint8_t *s) {
    uint8_t d[3];
    i2c_cmd_handle_t cmd = i2c_cmd_link_create();
    i2c_master_start(cmd);
    i2c_master_write_byte(cmd, (DS1307_ADDR << 1) | I2C_MASTER_WRITE, true);
    i2c_master_write_byte(cmd, 0x00, true);
    i2c_master_start(cmd);
    i2c_master_write_byte(cmd, (DS1307_ADDR << 1) | I2C_MASTER_READ, true);
    i2c_master_read(cmd, d, 3, I2C_MASTER_LAST_NACK);
    i2c_master_stop(cmd);
    i2c_master_cmd_begin(I2C_NUM_0, cmd, pdMS_TO_TICKS(100));
    i2c_cmd_link_delete(cmd);
    *s = bcd2dec(d[0] & 0x7F);
    *m = bcd2dec(d[1] & 0x7F);
    *h = bcd2dec(d[2] & 0x3F);
}

/* ════════════════════════════════════════════════════════════
 * LCD HD44780 + PCF8574 - DRIVER I2C
 * Si no se ve nada en el LCD cambia 0x27 por 0x3F
 * ════════════════════════════════════════════════════════════ */
#define LCD_I2C_ADDR  0x27
#define LCD_BL        0x08   /* Backlight */
#define LCD_EN        0x04   /* Enable    */
#define LCD_RW        0x02   /* Read/Write (siempre 0 = write) */
#define LCD_RS        0x01   /* Register Select */

static void lcd_i2c_write(uint8_t data) {
    i2c_cmd_handle_t cmd = i2c_cmd_link_create();
    i2c_master_start(cmd);
    i2c_master_write_byte(cmd, (LCD_I2C_ADDR << 1) | I2C_MASTER_WRITE, true);
    i2c_master_write_byte(cmd, data, true);
    i2c_master_stop(cmd);
    i2c_master_cmd_begin(I2C_NUM_1, cmd, pdMS_TO_TICKS(20));
    i2c_cmd_link_delete(cmd);
}

static void lcd_pulse_en(uint8_t data) {
    lcd_i2c_write(data | LCD_EN);
    ets_delay_us(1);
    lcd_i2c_write(data & ~LCD_EN);
    ets_delay_us(50);
}

/* Envia un nibble (4 bits) al LCD */
static void lcd_nibble(uint8_t nibble, uint8_t rs) {
    uint8_t data = (nibble << 4) | LCD_BL | (rs ? LCD_RS : 0);
    lcd_pulse_en(data);
}

/* Envia un byte completo en dos nibbles */
static void lcd_send(uint8_t val, uint8_t rs) {
    lcd_nibble(val >> 4,   rs);
    lcd_nibble(val & 0x0F, rs);
}

static void lcd_cmd(uint8_t c) {
    lcd_send(c, 0);
    ets_delay_us(c <= 0x03 ? 2000 : 50);
}

static void lcd_char(uint8_t c) {
    lcd_send(c, 1);
    ets_delay_us(50);
}

static void lcd_init(void) {
    ets_delay_us(50000); /* Esperar encendido del LCD */

    /* Secuencia de inicializacion HD44780 en modo 4 bits via I2C */
    lcd_nibble(0x03, 0); ets_delay_us(5000);
    lcd_nibble(0x03, 0); ets_delay_us(200);
    lcd_nibble(0x03, 0); ets_delay_us(200);
    lcd_nibble(0x02, 0); ets_delay_us(200);

    lcd_cmd(0x28); /* 4 bits, 2 lineas, 5x8 */
    lcd_cmd(0x08); /* Display off           */
    lcd_cmd(0x01); /* Clear display         */
    lcd_cmd(0x06); /* Entry mode            */
    lcd_cmd(0x0C); /* Display on            */
}

static void lcd_cursor(uint8_t row, uint8_t col) {
    lcd_cmd(0x80 | (col + (row ? 0x40 : 0x00)));
}

/* Escribe una linea completa de 16 caracteres (rellena con espacios) */
static void lcd_line(uint8_t row, const char *str) {
    lcd_cursor(row, 0);
    char buf[17];
    memset(buf, ' ', 16);
    buf[16] = '\0';
    size_t len = strlen(str);
    if (len > 16) len = 16;
    memcpy(buf, str, len);
    for (int i = 0; i < 16; i++) lcd_char((uint8_t)buf[i]);
}

/* ════════════════════════════════════════════════════════════
 * ACTUADORES - LEDs y BUZZER
 * ════════════════════════════════════════════════════════════ */
static void actuators_init(void) {
    uint64_t mask = (1ULL << LED_RED) | (1ULL << LED_GREEN) | (1ULL << LED_BLUE);
    gpio_config_t io = { .pin_bit_mask = mask, .mode = GPIO_MODE_OUTPUT };
    gpio_config(&io);
    gpio_set_level(LED_RED, 0);
    gpio_set_level(LED_GREEN, 0);
    gpio_set_level(LED_BLUE, 0);

    ledc_timer_config_t tmr = {
        .speed_mode      = LEDC_HIGH_SPEED_MODE,
        .timer_num       = LEDC_TIMER_0,
        .duty_resolution = LEDC_TIMER_8_BIT,
        .freq_hz         = 2000,
        .clk_cfg         = LEDC_AUTO_CLK,
    };
    ledc_timer_config(&tmr);
    ledc_channel_config_t ch = {
        .gpio_num   = PIN_BUZZER,
        .speed_mode = LEDC_HIGH_SPEED_MODE,
        .channel    = LEDC_CHANNEL_0,
        .timer_sel  = LEDC_TIMER_0,
        .duty       = 0,
        .hpoint     = 0,
    };
    ledc_channel_config(&ch);
}

static void buzzer_on(void) {
    ledc_set_duty(LEDC_HIGH_SPEED_MODE, LEDC_CHANNEL_0, 128);
    ledc_update_duty(LEDC_HIGH_SPEED_MODE, LEDC_CHANNEL_0);
}
static void buzzer_off(void) {
    ledc_set_duty(LEDC_HIGH_SPEED_MODE, LEDC_CHANNEL_0, 0);
    ledc_update_duty(LEDC_HIGH_SPEED_MODE, LEDC_CHANNEL_0);
}
static void beep(uint32_t ms) {
    buzzer_on();
    vTaskDelay(pdMS_TO_TICKS(ms));
    buzzer_off();
}

/* ════════════════════════════════════════════════════════════
 * RC522 - DRIVER SPI
 * ════════════════════════════════════════════════════════════ */
#define REG_COMMAND      0x01
#define REG_COM_IRQ      0x04
#define REG_ERROR        0x06
#define REG_FIFO_DATA    0x09
#define REG_FIFO_LEVEL   0x0A
#define REG_BIT_FRAMING  0x0D
#define REG_MODE         0x11
#define REG_TX_CONTROL   0x14
#define REG_TX_ASK       0x15
#define REG_T_MODE       0x2A
#define REG_T_PRESCALER  0x2B
#define REG_T_RELOAD_H   0x2C
#define REG_T_RELOAD_L   0x2D
#define CMD_IDLE         0x00
#define CMD_TRANSCEIVE   0x0C
#define CMD_SOFT_RESET   0x0F
#define PICC_REQA        0x26
#define PICC_SEL_CL1     0x93
#define PICC_ANTICOLL    0x20

static spi_device_handle_t s_spi;

static uint8_t rc522_read(uint8_t reg) {
    spi_transaction_t t = {
        .flags   = SPI_TRANS_USE_TXDATA | SPI_TRANS_USE_RXDATA,
        .length  = 16,
        .tx_data = { ((reg << 1) & 0x7E) | 0x80, 0x00 },
    };
    spi_device_transmit(s_spi, &t);
    return t.rx_data[1];
}

static void rc522_write(uint8_t reg, uint8_t val) {
    spi_transaction_t t = {
        .flags   = SPI_TRANS_USE_TXDATA,
        .length  = 16,
        .tx_data = { (reg << 1) & 0x7E, val },
    };
    spi_device_transmit(s_spi, &t);
}

static void rc522_set_bit(uint8_t reg, uint8_t m) { rc522_write(reg, rc522_read(reg) |  m); }
static void rc522_clr_bit(uint8_t reg, uint8_t m) { rc522_write(reg, rc522_read(reg) & ~m); }

static void rc522_init(void) {
    gpio_config_t io = { .pin_bit_mask = 1ULL << RC522_RST, .mode = GPIO_MODE_OUTPUT };
    gpio_config(&io);
    gpio_set_level(RC522_RST, 1);

    spi_bus_config_t bus = {
        .mosi_io_num   = RC522_MOSI, .miso_io_num = RC522_MISO,
        .sclk_io_num   = RC522_SCK,  .quadwp_io_num = -1, .quadhd_io_num = -1,
    };
    spi_bus_initialize(SPI2_HOST, &bus, SPI_DMA_CH_AUTO);

    spi_device_interface_config_t dev = {
        .clock_speed_hz = 1000000, .mode = 3,
        .spics_io_num   = RC522_CS, .queue_size = 1,
    };
    spi_bus_add_device(SPI2_HOST, &dev, &s_spi);

    rc522_write(REG_COMMAND, CMD_SOFT_RESET);
    vTaskDelay(pdMS_TO_TICKS(50));
    rc522_write(REG_T_MODE,      0x8D);
    rc522_write(REG_T_PRESCALER, 0x3E);
    rc522_write(REG_T_RELOAD_H,  0x00);
    rc522_write(REG_T_RELOAD_L,  0x1E);
    rc522_write(REG_TX_ASK,      0x40);
    rc522_write(REG_MODE,        0x3D);
    uint8_t tx = rc522_read(REG_TX_CONTROL);
    if (!(tx & 0x03)) rc522_write(REG_TX_CONTROL, tx | 0x03);
}

static esp_err_t rc522_transceive(uint8_t *tx, uint8_t tx_len,
                                   uint8_t *rx, uint8_t *rx_len, uint8_t last_bits) {
    rc522_write(REG_COMMAND,     CMD_IDLE);
    rc522_write(REG_COM_IRQ,     0x7F);
    rc522_write(REG_FIFO_LEVEL,  0x80);
    for (uint8_t i = 0; i < tx_len; i++) rc522_write(REG_FIFO_DATA, tx[i]);
    rc522_write(REG_BIT_FRAMING, last_bits & 0x07);
    rc522_write(REG_COMMAND,     CMD_TRANSCEIVE);
    rc522_set_bit(REG_BIT_FRAMING, 0x80);

    uint32_t to = 50000; uint8_t irq;
    do { irq = rc522_read(REG_COM_IRQ); to--; } while (to && !(irq & 0x31));
    rc522_clr_bit(REG_BIT_FRAMING, 0x80);

    if (!to || (irq & 0x01))           return ESP_ERR_TIMEOUT;
    if (rc522_read(REG_ERROR) & 0x1B)  return ESP_FAIL;

    uint8_t n = rc522_read(REG_FIFO_LEVEL);
    if (!n) return ESP_FAIL;
    if (n > *rx_len) n = *rx_len;
    *rx_len = n;
    for (uint8_t i = 0; i < n; i++) rx[i] = rc522_read(REG_FIFO_DATA);
    return ESP_OK;
}

static bool rc522_read_uid(uint8_t uid[4]) {
    uint8_t cmd = PICC_REQA, atqa[2], al = 2;
    if (rc522_transceive(&cmd, 1, atqa, &al, 7) != ESP_OK) return false;
    uint8_t sel[2] = {PICC_SEL_CL1, PICC_ANTICOLL}, resp[10], rl = 10;
    if (rc522_transceive(sel, 2, resp, &rl, 0) != ESP_OK) return false;
    if (rl < 5 || (resp[0] ^ resp[1] ^ resp[2] ^ resp[3]) != resp[4]) return false;
    memcpy(uid, resp, 4);
    return true;
}

/* ════════════════════════════════════════════════════════════
 * BLE NUS - NIMBLE
 * ════════════════════════════════════════════════════════════ */
static const ble_uuid128_t NUS_SVC_UUID = BLE_UUID128_INIT(
    0x9E,0xCA,0xDC,0x24,0x0E,0xE5,0xA9,0xE0,
    0x93,0xF3,0xA3,0xB5,0x01,0x00,0x40,0x6E);
static const ble_uuid128_t NUS_RX_UUID = BLE_UUID128_INIT(
    0x9E,0xCA,0xDC,0x24,0x0E,0xE5,0xA9,0xE0,
    0x93,0xF3,0xA3,0xB5,0x02,0x00,0x40,0x6E);
static const ble_uuid128_t NUS_TX_UUID = BLE_UUID128_INIT(
    0x9E,0xCA,0xDC,0x24,0x0E,0xE5,0xA9,0xE0,
    0x93,0xF3,0xA3,0xB5,0x03,0x00,0x40,0x6E);

static uint16_t s_conn_handle = BLE_HS_CONN_HANDLE_NONE;
static uint16_t s_tx_val_handle;

static int nus_rx_write_cb(uint16_t conn_handle, uint16_t attr_handle,
                            struct ble_gatt_access_ctxt *ctxt, void *arg) {
    if (ctxt->op != BLE_GATT_ACCESS_OP_WRITE_CHR) return 0;
    uint16_t len = OS_MBUF_PKTLEN(ctxt->om);
    if (len == 0 || len > 20) return BLE_ATT_ERR_INVALID_ATTR_VALUE_LEN;
    uint8_t  data[21]; uint16_t out_len;
    ble_hs_mbuf_to_flat(ctxt->om, data, len, &out_len);
    data[out_len] = '\0';
    evt_t e = { .type = EVT_BLE_MSG };
    uint16_t n = out_len > 16 ? 16 : out_len;
    memcpy(e.msg, data, n);
    e.msg[n] = '\0';
    for (int i = 0; i < (int)n; i++)
        if (e.msg[i] == '\r' || e.msg[i] == '\n') { e.msg[i] = '\0'; break; }
    xQueueSend(g_queue, &e, 0);
    return 0;
}

static int nus_tx_access_cb(uint16_t conn_handle, uint16_t attr_handle,
                             struct ble_gatt_access_ctxt *ctxt, void *arg) { return 0; }

/*
 * IMPORTANTE: esta tabla NO puede ser const porque NimBLE escribe
 * el handle asignado en val_handle al registrar el servicio.
 * Si es const el ESP32 hace crash (escritura en memoria de solo lectura).
 */
static struct ble_gatt_chr_def s_nus_chrs[] = {
    {
        .uuid      = &NUS_RX_UUID.u,
        .access_cb = nus_rx_write_cb,
        .flags     = BLE_GATT_CHR_F_WRITE | BLE_GATT_CHR_F_WRITE_NO_RSP,
    },
    {
        .uuid       = &NUS_TX_UUID.u,
        .access_cb  = nus_tx_access_cb,
        .val_handle = &s_tx_val_handle,
        .flags      = BLE_GATT_CHR_F_NOTIFY,
    },
    { 0 } /* terminador obligatorio */
};

static const struct ble_gatt_svc_def s_nus_svcs[] = {
    {
        .type            = BLE_GATT_SVC_TYPE_PRIMARY,
        .uuid            = &NUS_SVC_UUID.u,
        .characteristics = s_nus_chrs,
    },
    { 0 } /* terminador obligatorio */
};

static void ble_advertise(void);

int gap_event_cb(struct ble_gap_event *event, void *arg) {
    switch (event->type) {
    case BLE_GAP_EVENT_CONNECT:
        if (event->connect.status == 0) {
            s_conn_handle = event->connect.conn_handle;
            ESP_LOGI(TAG, "BLE conectado");
        } else { ble_advertise(); }
        break;
    case BLE_GAP_EVENT_DISCONNECT:
        s_conn_handle = BLE_HS_CONN_HANDLE_NONE;
        ESP_LOGI(TAG, "BLE desconectado");
        ble_advertise();
        break;
    default: break;
    }
    return 0;
}

static void ble_advertise(void) {
    struct ble_gap_adv_params adv_params = {0};
    struct ble_hs_adv_fields  fields     = {0};
    fields.flags            = BLE_HS_ADV_F_DISC_GEN | BLE_HS_ADV_F_BREDR_UNSUP;
    fields.name             = (const uint8_t *)"PanelHMI";
    fields.name_len         = 8;
    fields.name_is_complete = 1;
    ble_gap_adv_set_fields(&fields);
    adv_params.conn_mode = BLE_GAP_CONN_MODE_UND;
    adv_params.disc_mode = BLE_GAP_DISC_MODE_GEN;
    ble_gap_adv_start(BLE_OWN_ADDR_PUBLIC, NULL, BLE_HS_FOREVER,
                      &adv_params, gap_event_cb, NULL);
    ESP_LOGI(TAG, "Advertising como 'PanelHMI'");
}

static void ble_on_sync(void) {
    uint8_t addr_type;
    int rc = ble_hs_id_infer_auto(0, &addr_type);
    if (rc != 0) {
        ESP_LOGE(TAG, "ble_hs_id_infer_auto error: %d", rc);
        return;
    }
    ble_advertise();
}

static void nimble_host_task(void *arg) {
    nimble_port_run();
    nimble_port_freertos_deinit();
}

static void ble_init(void) {
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        nvs_flash_erase(); nvs_flash_init();
    }
    nimble_port_init();
    ble_svc_gap_init();
    ble_svc_gatt_init();
    ble_svc_gap_device_name_set("PanelHMI");
    ble_gatts_count_cfg(s_nus_svcs);
    ble_gatts_add_svcs(s_nus_svcs);
    ble_hs_cfg.sync_cb = ble_on_sync;
    nimble_port_freertos_init(nimble_host_task);
}

/* ════════════════════════════════════════════════════════════
 * TASK RFID
 * ════════════════════════════════════════════════════════════ */
static void rfid_task(void *arg) {
    uint8_t    uid[4];
    TickType_t last      = 0;
    uint32_t   attempts  = 0;
    while (1) {
        vTaskDelay(pdMS_TO_TICKS(200));
        if ((xTaskGetTickCount() - last) < pdMS_TO_TICKS(2000)) continue;

        attempts++;
        /* Cada 10 intentos fallidos avisar que sigue buscando */
        if (attempts % 10 == 0)
            ESP_LOGI(TAG, "RFID: buscando tarjeta... (intento %lu)", attempts);

        if (!rc522_read_uid(uid)) continue;
        last = xTaskGetTickCount();
        ESP_LOGI(TAG, "UID: %02X:%02X:%02X:%02X", uid[0], uid[1], uid[2], uid[3]);
        bool ok = false;
        for (size_t i = 0; i < NUM_AUTH; i++)
            if (memcmp(uid, AUTHORIZED_UIDS[i].b, 4) == 0) { ok = true; break; }
        evt_t e = { .type = ok ? EVT_RFID_OK : EVT_RFID_FAIL };
        xQueueSend(g_queue, &e, 0);
    }
}

/* ════════════════════════════════════════════════════════════
 * APP MAIN - MAQUINA DE ESTADOS
 * ════════════════════════════════════════════════════════════ */
typedef enum { STATE_LOCKED, STATE_ACTIVE } state_t;

static void i2c_scan(void) {
    ESP_LOGI(TAG, "Escaneando bus I2C...");
    int found = 0;
    for (uint8_t addr = 0x08; addr < 0x78; addr++) {
        i2c_cmd_handle_t cmd = i2c_cmd_link_create();
        i2c_master_start(cmd);
        i2c_master_write_byte(cmd, (addr << 1) | I2C_MASTER_WRITE, true);
        i2c_master_stop(cmd);
        esp_err_t ret = i2c_master_cmd_begin(I2C_NUM_0, cmd, pdMS_TO_TICKS(10));
        i2c_cmd_link_delete(cmd);
        if (ret == ESP_OK) {
            ESP_LOGI(TAG, "  Dispositivo en: 0x%02X", addr);
            found++;
        }
    }
    if (found == 0) ESP_LOGW(TAG, "  Ningun dispositivo encontrado");
}

static void show_time(void) {
    uint8_t h, m, s;
    char    buf[16];
    ds1307_get_time(&h, &m, &s);
    snprintf(buf, sizeof(buf), "%02d:%02d:%02d", h, m, s);
    lcd_line(1, buf);
}

void app_main(void) {
    ESP_LOGI(TAG, "=== Panel HMI Industrial - Lab 4 ===");

    actuators_init();
    i2c_init();
    i2c_lcd_init();
    i2c_scan();       /* Ver que dispositivos responden en el bus */
    ds1307_init();
    lcd_init();
    rc522_init();

    /* Fijar hora del RTC con la hora de compilacion.
     * El DS1307 guarda la hora aunque se reinicie (tiene bateria).
     * Si la hora sigue siendo incorrecta, recompila y reflashea. */
    {
        /* __TIME__ = "HH:MM:SS" en tiempo de compilacion */
        int ch = (__TIME__[0]-'0')*10 + (__TIME__[1]-'0');
        int cm = (__TIME__[3]-'0')*10 + (__TIME__[4]-'0');
        int cs = (__TIME__[6]-'0')*10 + (__TIME__[7]-'0');
        uint8_t fh = ch, fm = cm, fs = cs;
        uint8_t d[3] = {
            ((fs/10)<<4)|(fs%10),
            ((fm/10)<<4)|(fm%10),
            ((fh/10)<<4)|(fh%10)
        };
        i2c_cmd_handle_t cmd = i2c_cmd_link_create();
        i2c_master_start(cmd);
        i2c_master_write_byte(cmd, (DS1307_ADDR<<1)|I2C_MASTER_WRITE, true);
        i2c_master_write_byte(cmd, 0x00, true);
        i2c_master_write(cmd, d, 3, true);
        i2c_master_stop(cmd);
        i2c_master_cmd_begin(I2C_NUM_0, cmd, pdMS_TO_TICKS(100));
        i2c_cmd_link_delete(cmd);
        ESP_LOGI(TAG, "RTC configurado: %02d:%02d:%02d", ch, cm, cs);
    }

    g_queue = xQueueCreate(8, sizeof(evt_t));
    ble_init();
    xTaskCreatePinnedToCore(rfid_task, "rfid", 4096, NULL, 5, NULL, 1);

    /* Esperar que BLE termine calibracion antes de usar LCD */
    vTaskDelay(pdMS_TO_TICKS(1500));

    /* Estado inicial: BLOQUEADO */
    state_t    state  = STATE_LOCKED;
    TickType_t t_last = xTaskGetTickCount();

    gpio_set_level(LED_RED, 1);
    lcd_line(0, "Panel bloqueado");
    vTaskDelay(pdMS_TO_TICKS(5));
    lcd_line(1, "Acerque tarjeta");

    while (1) {
        evt_t      e;
        TickType_t wait = (state == STATE_ACTIVE) ? pdMS_TO_TICKS(100) : portMAX_DELAY;

        if (xQueueReceive(g_queue, &e, wait) == pdTRUE) {

            /* ─────── BLOQUEADO ─────── */
            if (state == STATE_LOCKED) {

                if (e.type == EVT_RFID_OK) {
                    uint8_t h, m, s; char buf[16];
                    gpio_set_level(LED_RED, 0);
                    gpio_set_level(LED_GREEN, 1);
                    beep(500);
                    vTaskDelay(pdMS_TO_TICKS(50));
                    ds1307_get_time(&h, &m, &s);
                    snprintf(buf, sizeof(buf), "%02d:%02d:%02d", h, m, s);
                    lcd_line(0, "Acceso concedido");
                    vTaskDelay(pdMS_TO_TICKS(5));
                    lcd_line(1, buf);
                    vTaskDelay(pdMS_TO_TICKS(1000));
                    gpio_set_level(LED_GREEN, 0);
                    gpio_set_level(LED_BLUE, 1);
                    lcd_line(0, "Sin mensajes");
                    vTaskDelay(pdMS_TO_TICKS(5));
                    show_time();
                    t_last = xTaskGetTickCount();
                    state  = STATE_ACTIVE;
                    ESP_LOGI(TAG, "Estado: ACTIVO");

                } else if (e.type == EVT_RFID_FAIL) {
                    lcd_line(0, "Acceso denegado");
                    vTaskDelay(pdMS_TO_TICKS(5));
                    lcd_line(1, "UID no valido");
                    vTaskDelay(pdMS_TO_TICKS(10));
                    buzzer_on();
                    for (int i = 0; i < 3; i++) {
                        gpio_set_level(LED_RED, 1); vTaskDelay(pdMS_TO_TICKS(330));
                        gpio_set_level(LED_RED, 0); vTaskDelay(pdMS_TO_TICKS(337));
                    }
                    buzzer_off();
                    vTaskDelay(pdMS_TO_TICKS(50));
                    gpio_set_level(LED_RED, 1);
                    lcd_line(0, "Panel bloqueado");
                    vTaskDelay(pdMS_TO_TICKS(5));
                    lcd_line(1, "Acerque tarjeta");
                }

            /* ─────── ACTIVO ─────── */
            } else {

                if (e.type == EVT_RFID_OK) {
                    beep(500);
                    vTaskDelay(pdMS_TO_TICKS(50));
                    gpio_set_level(LED_BLUE, 0);
                    gpio_set_level(LED_RED,  1);
                    lcd_line(0, "Panel bloqueado");
                    vTaskDelay(pdMS_TO_TICKS(5));
                    lcd_line(1, "Acerque tarjeta");
                    state = STATE_LOCKED;

                } else if (e.type == EVT_BLE_MSG) {
                    lcd_line(0, e.msg);
                    ESP_LOGI(TAG, "BLE: '%s'", e.msg);
                }
            }
        }

        /* Actualizar hora cada segundo en estado ACTIVO */
        if (state == STATE_ACTIVE) {
            TickType_t now = xTaskGetTickCount();
            if ((now - t_last) >= pdMS_TO_TICKS(1000)) {
                t_last = now;
                show_time();
            }
        }
    }
}