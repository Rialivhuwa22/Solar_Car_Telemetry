/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Solar-car telemetry v8.2: INA219, Hall, NEO-M8N, dual SX1278, ESP-01 WiFi
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <string.h>
#include <stdio.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
typedef struct
{
    uint32_t bus_mV;         /* VIN- relative to module GND */
    int32_t shunt_uV;        /* VIN+ minus VIN- in microvolts */
    int32_t current_tenth_mA;/* current in 0.1 mA, R100=0.1 ohm shunt */
    int32_t power_tenth_mW;  /* signed measured bus power in 0.1 mW */
    uint8_t conversion_ready;
    uint8_t overflow;
    uint8_t valid;           /* I2C registers could be read */
} INA219_Reading;
/* USER CODE END PTD */
/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
/*
 * Current bench radio topology. Keep 1 for the verified wiring:
 * LoRa 1 transmits and LoRa 2 receives on this STM32.
 * Change to 0 ONLY AFTER LoRa 2 is moved to a separate receiving controller:
 * LoRa 1 transmits and does not require LoRa 2 at startup.
 */
#define LORA_BENCH_DUAL_RADIO       1U
#if (LORA_BENCH_DUAL_RADIO != 0U) && (LORA_BENCH_DUAL_RADIO != 1U)
#error "LORA_BENCH_DUAL_RADIO must be 0 or 1"
#endif

/* Working wheel-speed settings from manual tests. Both are provisional.
 * The magnet is mounted on the motor-side shaft, not directly on the wheel.
 * Confirm pulses per wheel revolution and tyre diameter before claiming
 * vehicle speed accuracy under powered driving.
 */
#define HALL_PULSES_PER_WHEEL_REV  1U
#define WHEEL_DIAMETER_MM        66U
#if HALL_PULSES_PER_WHEEL_REV == 0U
#error "HALL_PULSES_PER_WHEEL_REV must not be zero"
#endif
#define HALL_DEBOUNCE_MS          10U
#define HALL_SAMPLE_MS          5000U
#define SENSOR_REPORT_MS        1000U
#define GPS_LINE_SIZE            128U
#define GPS_STALE_MS             6000U
/* Sensor addresses from the working wiring:
 * I2C 0x40 -> 3.8 V LiPo battery via dedicated 1 kOhm load.
 * I2C 0x41 -> solar panel via dedicated 1 kOhm load.
 * Swap logical mapping ONLY. Do not swap sensor I2C addresses on hardware.
 */
#define INA219_SOLAR_ADDR        0x41U
#define INA219_BATTERY_ADDR      0x40U
/* Voltage thresholds for percentage display (mV).
 * Battery: single-cell LiPo  3000 mV = 0 %,  4200 mV = 100 %.
 * Solar:   small panel        0 mV = 0 %,  5000 mV = 100 %.
 * Adjust INA219_SOLAR_MAX_MV to match your panel's open-circuit voltage. */
#define INA219_BATT_MIN_MV      3000U
#define INA219_BATT_MAX_MV      4200U
#define INA219_SOLAR_MAX_MV     5000U
#define INA219_REG_CONFIG       0x00U
#define INA219_REG_SHUNT        0x01U
#define INA219_REG_BUS          0x02U
/* Default 32V, +/-320mV shunt, 12-bit continuous bus+shunt conversion. */
#define INA219_CONFIG_DEFAULT   0x399FU

/*
 * TWO SEPARATE 1 kOhm TEST LOADS, with user-verified R100 (0.1 Ohm) shunts:
 * source (+) -> INA219 VIN+ -> VIN- -> 1 kOhm -> source (-) / common GND.
 * User has now applied a 3.7 V nominal LiPo to device 0x40 (Battery)
 * and a 5 V / 2 W solar panel to device 0x41 (Solar).
 * These remain TEST-LOAD measurements. They are NOT powertrain current,
 * charge current, or proof that either source can power a motor safely.
 * Never connect battery directly to panel without a suitable LiPo charger.
 */
#define INA219_INPUTS_WIRED     1U
#define INA219_SHUNT_MOHMS    100U
#define SX1278_REG_VERSION      0x42U
#define SX1278_VERSION_EXPECTED 0x12U
/* Both modes use 433.000 MHz / SF7 / 125 kHz / CR4/5 / CRC. */
#define LORA_TX_NSS              GPIO_PIN_12
#define LORA_RX_NSS              GPIO_PIN_13
/* 112 bytes fits the TX FIFO starting at 0x80, even with GPS coordinates
 * and packet sequence. SX1278 permits up to 255 bytes if FIFO is arranged. */
#define LORA_MAX_PACKET         112U
#define LORA_TEST_INTERVAL_MS  5000U
#define LORA_TX_TIMEOUT_MS     1500U
#define LORA_RX_TIMEOUT_MS     1200U
#define LORA_REG_FIFO          0x00U
#define LORA_REG_OP_MODE       0x01U
#define LORA_REG_FRF_MSB       0x06U
#define LORA_REG_FRF_MID       0x07U
#define LORA_REG_FRF_LSB       0x08U
#define LORA_REG_PA_CONFIG     0x09U
#define LORA_REG_FIFO_ADDR_PTR 0x0DU
#define LORA_REG_FIFO_TX_BASE  0x0EU
#define LORA_REG_FIFO_RX_BASE  0x0FU
#define LORA_REG_FIFO_RX_CURR  0x10U
#define LORA_REG_IRQ_FLAGS     0x12U
#define LORA_REG_RX_NB_BYTES   0x13U
#define LORA_REG_MODEM_CONFIG1 0x1DU
#define LORA_REG_MODEM_CONFIG2 0x1EU
#define LORA_REG_PREAMBLE_MSB  0x20U
#define LORA_REG_PREAMBLE_LSB  0x21U
#define LORA_REG_PAYLOAD_LEN   0x22U
#define LORA_REG_MODEM_CONFIG3 0x26U
#define LORA_REG_SYNC_WORD     0x39U
#define LORA_IRQ_TX_DONE       0x08U
#define LORA_IRQ_PAYLOAD_CRC_ERR 0x20U
#define LORA_IRQ_RX_DONE       0x40U
#define LORA_MODE_SLEEP        0x88U /* LoRa + LF 433 MHz + sleep */
#define LORA_MODE_STDBY        0x89U
#define LORA_MODE_TX           0x8BU
#define LORA_MODE_RX_CONT      0x8DU

/* ESP-01 WiFi module on USART6 (PC6=TX, PC7=RX, 115200 baud, 3.3 V).
 * Wiring: ESP TX->PC7, ESP RX->PC6, ESP EN->3V3, ESP IO0->3V3, ESP RST->3V3.
 * Change SSID and password to match your network before building.          */
#define ESP_WIFI_SSID           ""
#define ESP_WIFI_PASS           ""
#define ESP_UDP_HOST            ""
#define ESP_UDP_PORT            4210U
#define ESP_AT_TIMEOUT_MS       3000U
#define ESP_CONNECT_TIMEOUT_MS  20000U
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */
/* USER CODE END PM */
/* Private variables ---------------------------------------------------------*/
I2C_HandleTypeDef hi2c1;
SPI_HandleTypeDef hspi2;
UART_HandleTypeDef huart1;
UART_HandleTypeDef huart2;
UART_HandleTypeDef huart6;   /* ESP-01 WiFi */
/* USER CODE BEGIN PV */
/* Hall-effect sensor counters increment in the EXTI0 interrupt. */
static volatile uint32_t hall_pulses = 0U;
static volatile uint32_t hall_total = 0U;
static volatile uint32_t last_hall_ms = 0U;
static uint32_t last_rpm_sample_ms = 0U;
/* GPS NMEA reception on USART1 (interrupt driven, one byte at a time). */
static uint8_t gps_rx_byte = 0U;
static volatile uint8_t gps_sentence_ready = 0U;
static char gps_build_buffer[GPS_LINE_SIZE];
static char gps_complete_buffer[GPS_LINE_SIZE];
static uint16_t gps_build_index = 0U;
/* GPS position is used only after a checksum-valid RMC sentence with status A.
   All coordinates are signed decimal degrees multiplied by 100000. */
static uint8_t gps_rmc_seen = 0U;
static uint8_t gps_fix_valid = 0U;
static uint8_t gps_speed_valid = 0U;
static uint32_t gps_last_rmc_ms = 0U;
static int32_t gps_lat_e5 = 0;
static int32_t gps_lon_e5 = 0;
static uint32_t gps_speed_kmh_x10 = 0U;
/* SX1278 communication flags. The RX module is polled over SPI. */
static uint8_t lora_radios_ready = 0U;
static uint32_t last_lora_test_ms = 0U;
static uint32_t lora_test_number = 0U;
static INA219_Reading solar_latest = {0};
static INA219_Reading battery_latest = {0};
static uint32_t last_rpm_x10 = 0U;
static uint32_t last_wheel_kmh_x100 = 0U; /* estimated speed, 0.01 km/h */
static uint32_t last_esp_reconnect_ms = 0U; /* WiFi auto-reconnect timer */
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_I2C1_Init(void);
static void MX_USART2_UART_Init(void);
static void MX_USART1_UART_Init(void);
static void MX_SPI2_Init(void);
static void MX_USART6_UART_Init(void);  /* ESP-01 WiFi */
/* USER CODE BEGIN PFP */
/* USER CODE END PFP */
/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
/*
 * Firmware wiring (as tested):
 *   I2C1: PB8=SCL, PB9=SDA, INA219 0x40=battery, 0x41=solar
 *   EXTI0: PA0 Hall sensor falling-edge input
 *   USART1: PA10=GPS RX, 9600 baud (GPS TX -> PA10)
 *   USART2: ST-LINK VCP / COM3, 115200 baud
 *   SPI2: PB10=SCK, PC1=MOSI, PC2=MISO; PB12=LoRa TX NSS,
 *         PB13=LoRa RX NSS, PC3=shared reset
 *   USART6: PC6=TX->ESP RX, PC7=RX<-ESP TX, 115200 baud (ESP-01 WiFi)
 * Packet format and serial diagnostics remain Dashboard v5 compatible.
 */
/* For a wheel diameter D [mm] and RPM in tenths:
 * speed [km/h] * 100 = (RPM_x10 * D * pi * 6) / 10000.
 * Use integer pi = 3.1416 and 64-bit intermediate to avoid float printf.
 */
static uint32_t WheelSpeedKmhX100(uint32_t rpm_x10)
{
    uint64_t numerator = (uint64_t)rpm_x10 * WHEEL_DIAMETER_MM * 188496ULL;
    return (uint32_t)((numerator + 50000000ULL) / 100000000ULL);
}

/* USART2 goes to the ST-LINK virtual COM port (115200, 8N1). */
static void Serial_Send(const char *message)
{
    if (message != NULL)
    {
        (void)HAL_UART_Transmit(&huart2,
                                (uint8_t *)message,
                                (uint16_t)strlen(message),
                                1000U);
    }
}

/* -----------------------------------------------------------------------
 * ESP-01 WiFi driver (USART6, PC6=STM32-TX->ESP-RX, PC7=STM32-RX<-ESP-TX).
 * AT commands are polled. ESP_Init() runs once; ESP_SendTelemetry() is
 * called every LoRa cycle so the same packet goes to both RF and WiFi.
 * ----------------------------------------------------------------------- */
static uint8_t esp_wifi_ready = 0U;

/* Send one AT command string and wait until <expected> appears in the
 * response, or timeout_ms elapses.  Pass cmd=NULL to only read a response.
 * Returns 1 on match, 0 on timeout. */
static uint8_t ESP_SendAT(const char *cmd, const char *expected,
                          uint32_t timeout_ms)
{
    uint8_t buf[256];
    uint16_t idx = 0U;
    uint32_t start = HAL_GetTick();

    if (cmd != NULL)
    {
        (void)HAL_UART_Transmit(&huart6, (uint8_t *)cmd,
                                (uint16_t)strlen(cmd), 1000U);
        (void)HAL_UART_Transmit(&huart6, (uint8_t *)"\r\n", 2U, 100U);
    }

    memset(buf, 0, sizeof(buf));
    while ((HAL_GetTick() - start) < timeout_ms)
    {
        uint8_t ch = 0U;
        if (HAL_UART_Receive(&huart6, &ch, 1U, 10U) == HAL_OK)
        {
            if (idx < sizeof(buf) - 1U)
                buf[idx++] = ch;
            buf[idx] = '\0';
            if (strstr((char *)buf, expected) != NULL)
                return 1U;
        }
    }
    return 0U;
}

/* Connect to WiFi AP and open a persistent UDP socket on port 4210.
 * Called once after LoRa initialisation.  Sets esp_wifi_ready = 1 on success. */
static void ESP_Init(void)
{
    char cmd[128];
    Serial_Send("\r\nESP: Initializing WiFi module...\r\n");
    HAL_Delay(1500U);   /* ESP-01 needs ~1 s to boot after power-on */

    if (ESP_SendAT("AT", "OK", ESP_AT_TIMEOUT_MS) == 0U)
    { Serial_Send("ESP: no response to AT — check wiring PC6/PC7\r\n"); return; }
    Serial_Send("ESP: AT OK\r\n");

    if (ESP_SendAT("AT+CWMODE=1", "OK", ESP_AT_TIMEOUT_MS) == 0U)
    { Serial_Send("ESP: station mode failed\r\n"); return; }
    Serial_Send("ESP: station mode OK\r\n");

    snprintf(cmd, sizeof(cmd), "AT+CWJAP=\"%s\",\"%s\"",
             ESP_WIFI_SSID, ESP_WIFI_PASS);
    Serial_Send("ESP: joining WiFi (up to 20 s)...\r\n");
    if (ESP_SendAT(cmd, "WIFI GOT IP", ESP_CONNECT_TIMEOUT_MS) == 0U)
    { Serial_Send("ESP: WiFi join failed — check SSID/password\r\n"); return; }
    Serial_Send("ESP: WiFi connected — got IP\r\n");

    HAL_Delay(2000U);   /* let DHCP settle before opening UDP socket */

    /* Close any leftover socket from a previous session before opening. */
    ESP_SendAT("AT+CIPCLOSE", "OK", 1000U);  /* ignore result — may already be closed */
    HAL_Delay(200U);

    snprintf(cmd, sizeof(cmd), "AT+CIPSTART=\"UDP\",\"%s\",%u,%u,2",
             ESP_UDP_HOST, (unsigned)ESP_UDP_PORT, (unsigned)ESP_UDP_PORT);
    {
        uint8_t sock_attempt;
        uint8_t socket_ok = 0U;
        for (sock_attempt = 0U; sock_attempt < 3U; sock_attempt++)
        {
            if (sock_attempt > 0U)
            {
                Serial_Send("ESP: retrying UDP socket...\r\n");
                HAL_Delay(500U);
            }
            if (ESP_SendAT(cmd, "OK", ESP_AT_TIMEOUT_MS) != 0U)
            { socket_ok = 1U; break; }
        }
        if (socket_ok == 0U)
        { Serial_Send("ESP: UDP socket failed after 3 attempts\r\n"); return; }
    }

    Serial_Send("ESP: UDP socket open — ready to send\r\n");
    esp_wifi_ready = 1U;
}

/* Called from the main loop when esp_wifi_ready == 0.
 * Tries to restore the UDP socket without a full WiFi rejoin first.
 * Sets esp_wifi_ready = 1 on success. */
static void ESP_Reconnect(void)
{
    char cmd[128];
    uint8_t attempts;

    Serial_Send("ESP: reconnecting...\r\n");

    /* Check if still associated — AT+CWJAP? returns +CWJAP:<ssid>,... */
    if (ESP_SendAT("AT+CWJAP?", "+CWJAP", 3000U) != 0U)
    {
        Serial_Send("ESP: still on WiFi — reopening UDP socket\r\n");
    }
    else
    {
        Serial_Send("ESP: WiFi lost — rejoining...\r\n");
        snprintf(cmd, sizeof(cmd), "AT+CWJAP=\"%s\",\"%s\"",
                 ESP_WIFI_SSID, ESP_WIFI_PASS);
        if (ESP_SendAT(cmd, "WIFI GOT IP", ESP_CONNECT_TIMEOUT_MS) == 0U)
        { Serial_Send("ESP: WiFi rejoin failed\r\n"); return; }
        Serial_Send("ESP: WiFi rejoined\r\n");
        HAL_Delay(500U);
    }

    /* Close any stale socket before reopening */
    ESP_SendAT("AT+CIPCLOSE", "OK", 1000U);  /* ignore result — may already be closed */
    HAL_Delay(200U);

    snprintf(cmd, sizeof(cmd), "AT+CIPSTART=\"UDP\",\"%s\",%u,%u,2",
             ESP_UDP_HOST, (unsigned)ESP_UDP_PORT, (unsigned)ESP_UDP_PORT);
    for (attempts = 0U; attempts < 3U; attempts++)
    {
        if (attempts > 0U) HAL_Delay(500U);
        if (ESP_SendAT(cmd, "OK", ESP_AT_TIMEOUT_MS) != 0U)
        {
            Serial_Send("ESP: UDP socket restored\r\n");
            esp_wifi_ready = 1U;
            return;
        }
    }
    Serial_Send("ESP: UDP socket restore failed\r\n");
}

/* Broadcast the telemetry payload as a UDP packet.
 * Reuses the same string that was just sent over LoRa. */
static void ESP_SendTelemetry(const char *packet)
{
    char cmd[32];
    uint16_t len;

    if ((esp_wifi_ready == 0U) || (packet == NULL))
    {
        Serial_Send("ESP_TX: skipped — not ready\r\n");
        return;
    }

    len = (uint16_t)strlen(packet);
    snprintf(cmd, sizeof(cmd), "AT+CIPSEND=%u", (unsigned)len);
    if (ESP_SendAT(cmd, ">", 1000U) == 0U)
    {
        Serial_Send("ESP_TX: no '>' prompt — socket lost, reconnecting\r\n");
        esp_wifi_ready = 0U;        /* trigger auto-reconnect in main loop */
        last_esp_reconnect_ms = 0U; /* reconnect immediately, not after 30 s */
        return;
    }
    (void)HAL_UART_Transmit(&huart6, (uint8_t *)packet, len, 1000U);
    Serial_Send("ESP_TX: packet sent\r\n");
}

/* Read one 16-bit register from the INA219 (register MSB first). */
static HAL_StatusTypeDef INA219_ReadRegister(uint8_t address_7bit,
                                            uint8_t reg,
                                            uint16_t *raw)
{
    uint8_t data[2] = {0U, 0U};
    if (raw == NULL)
        return HAL_ERROR;

    HAL_StatusTypeDef st = HAL_I2C_Mem_Read(
        &hi2c1, ((uint16_t)address_7bit << 1),
        reg, I2C_MEMADD_SIZE_8BIT, data, 2U, 100U);

    if (st == HAL_OK)
        *raw = (uint16_t)(((uint16_t)data[0] << 8) | data[1]);

    return st;
}

/* Set continuous conversion at startup; no Current/Power calibration needed
   because current is derived from the raw shunt-voltage register. */
static HAL_StatusTypeDef INA219_Start(uint8_t address_7bit)
{
    uint8_t data[2] = {
        (uint8_t)(INA219_CONFIG_DEFAULT >> 8),
        (uint8_t)(INA219_CONFIG_DEFAULT & 0xFFU)
    };
    return HAL_I2C_Mem_Write(&hi2c1,
            ((uint16_t)address_7bit << 1), INA219_REG_CONFIG,
            I2C_MEMADD_SIZE_8BIT, data, 2U, 100U);
}

static HAL_StatusTypeDef INA219_Sample(uint8_t address_7bit,
                                      INA219_Reading *value)
{
    uint16_t bus_raw = 0U;
    uint16_t shunt_raw = 0U;

    if (value == NULL)
        return HAL_ERROR;

    value->valid = 0U;

    if (HAL_I2C_IsDeviceReady(&hi2c1,
          ((uint16_t)address_7bit << 1), 2U, 100U) != HAL_OK)
        return HAL_ERROR;

    if (INA219_ReadRegister(address_7bit, INA219_REG_BUS,
                            &bus_raw) != HAL_OK)
        return HAL_ERROR;
    if (INA219_ReadRegister(address_7bit, INA219_REG_SHUNT,
                            &shunt_raw) != HAL_OK)
        return HAL_ERROR;

    /* INA219 bus-voltage register: [15:3] at 4 mV per bit. */
    value->bus_mV = (uint32_t)(bus_raw >> 3) * 4U;
    value->conversion_ready = ((bus_raw & 0x0002U) != 0U);
    value->overflow = ((bus_raw & 0x0001U) != 0U);

    /* Raw shunt register: signed, 10 microvolts per bit. */
    value->shunt_uV = (int32_t)(int16_t)shunt_raw * 10;

    /* R100 confirmed on both modules (100 milliohms).
       I[0.1mA] = 10 * shunt_uV / shunt_mOhm.
       This is signed current from VIN+ to VIN-. */
    value->current_tenth_mA =
        (value->shunt_uV * 10) / (int32_t)INA219_SHUNT_MOHMS;

    /* P[0.1mW] = V[mV] * I[0.1mA] / 1000.
       Use int64 for the intermediate product and nearest-unit rounding.
       This is power at VIN- (the load side), not total car power. */
    {
        int64_t vi = (int64_t)value->bus_mV *
                     (int64_t)value->current_tenth_mA;
        value->power_tenth_mW = (int32_t)(
            ((vi >= 0) ? (vi + 500) : (vi - 500)) / 1000);
    }

    value->valid = 1U;
    return HAL_OK;
}

/* Print fixed-point values without needing _printf_float. */
static void INA219_PrintReading(const char *name,
                               const INA219_Reading *value)
{
    char line[192];
    if ((value == NULL) || (value->valid == 0U))
    {
        snprintf(line, sizeof(line), "%s INA219: I2C READ ERROR\r\n", name);
        Serial_Send(line);
        return;
    }

    int32_t tenth_mA = value->current_tenth_mA;
    int32_t tenth_mW = value->power_tenth_mW;
    uint32_t current_magnitude = (uint32_t)(tenth_mA < 0 ?
                                              -tenth_mA : tenth_mA);
    uint32_t power_magnitude = (uint32_t)(tenth_mW < 0 ?
                                            -tenth_mW : tenth_mW);

    /* Percentage: Battery uses 3.0–4.2 V range; Solar uses 0–5.0 V range. */
    uint32_t pct;
    if (name[0] == 'B') /* Battery */
    {
        uint32_t v = value->bus_mV;
        if (v <= INA219_BATT_MIN_MV)
            pct = 0U;
        else if (v >= INA219_BATT_MAX_MV)
            pct = 100U;
        else
            pct = (uint32_t)(((v - INA219_BATT_MIN_MV) * 100U) /
                             (INA219_BATT_MAX_MV - INA219_BATT_MIN_MV));
    }
    else /* Solar */
    {
        uint32_t v = value->bus_mV;
        if (v >= INA219_SOLAR_MAX_MV)
            pct = 100U;
        else
            pct = (uint32_t)((v * 100U) / INA219_SOLAR_MAX_MV);
    }

    snprintf(line, sizeof(line),
             "%s: %lu.%03lu V (%lu%%) | %s%lu.%lu mA | "
             "%s%lu.%lu mW | shunt=%ld uV%s\r\n",
             name,
             (unsigned long)(value->bus_mV / 1000U),
             (unsigned long)(value->bus_mV % 1000U),
             (unsigned long)pct,
             (tenth_mA < 0) ? "-" : "",
             (unsigned long)(current_magnitude / 10U),
             (unsigned long)(current_magnitude % 10U),
             (tenth_mW < 0) ? "-" : "",
             (unsigned long)(power_magnitude / 10U),
             (unsigned long)(power_magnitude % 10U),
             (long)value->shunt_uV,
             value->overflow ? " | OVERFLOW / INVALID" : "");
    Serial_Send(line);
}

/* Decode GPS RMC in foreground code, never in the UART interrupt.
 * Only checksum-valid RMC sentences are accepted. RMC status A means a
 * valid fix; V means no fix. A stale fix is never put in telemetry. */
static int GPS_HexDigit(char c)
{
    if ((c >= '0') && (c <= '9')) return c - '0';
    if ((c >= 'A') && (c <= 'F')) return c - 'A' + 10;
    if ((c >= 'a') && (c <= 'f')) return c - 'a' + 10;
    return -1;
}

static uint8_t GPS_ChecksumValid(const char *line)
{
    const char *star;
    const char *p;
    uint8_t checksum = 0U;
    int high;
    int low;
    if ((line == NULL) || (line[0] != '$')) return 0U;
    star = strchr(line, '*');
    if ((star == NULL) || (star[1] == '\0') ||
        (star[2] == '\0') || (star[3] != '\0')) return 0U;
    high = GPS_HexDigit(star[1]);
    low = GPS_HexDigit(star[2]);
    if ((high < 0) || (low < 0)) return 0U;
    for (p = line + 1; p < star; p++)
        checksum ^= (uint8_t)*p;
    return checksum == (uint8_t)((high << 4) | low);
}

/* NMEA ddmm.mmmmm or dddmm.mmmmm -> signed decimal degrees x 100000. */
static uint8_t GPS_ParseCoordinate(const char *value, uint8_t degree_digits,
                                   char hemisphere, int32_t *result)
{
    uint32_t degrees = 0U;
    uint32_t minutes = 0U;
    uint32_t fraction = 0U;
    uint32_t scale = 1U;
    uint32_t total;
    const char *p;
    uint8_t i;
    uint8_t fraction_digits = 0U;
    if ((value == NULL) || (result == NULL)) return 0U;
    p = value;
    for (i = 0U; i < degree_digits; i++)
    {
        if ((*p < '0') || (*p > '9')) return 0U;
        degrees = degrees * 10U + (uint32_t)(*p++ - '0');
    }
    for (i = 0U; i < 2U; i++)
    {
        if ((*p < '0') || (*p > '9')) return 0U;
        minutes = minutes * 10U + (uint32_t)(*p++ - '0');
    }
    if (*p == '.')
    {
        p++;
        while ((*p >= '0') && (*p <= '9'))
        {
            if (fraction_digits < 5U)
            {
                fraction = fraction * 10U + (uint32_t)(*p - '0');
                scale *= 10U;
                fraction_digits++;
            }
            p++;
        }
    }
    if ((*p != '\0') || (minutes >= 60U)) return 0U;
    if ((degree_digits == 2U) && (degrees > 90U)) return 0U;
    if ((degree_digits == 3U) && (degrees > 180U)) return 0U;
    if (degree_digits == 2U)
    {
        if ((hemisphere != 'N') && (hemisphere != 'S')) return 0U;
    }
    else if ((hemisphere != 'E') && (hemisphere != 'W')) return 0U;
    /* minutes, including fractional part, are divided by 60. */
    total = degrees * 100000U +
            ((minutes * 100000U + fraction * (100000U / scale) + 30U) / 60U);
    if (((degree_digits == 2U) && (total > 9000000U)) ||
        ((degree_digits == 3U) && (total > 18000000U))) return 0U;
    *result = ((hemisphere == 'S') || (hemisphere == 'W')) ?
              -(int32_t)total : (int32_t)total;
    return 1U;
}

/* Convert knots from an RMC speed field to km/h x 10, without float printf. */
static uint8_t GPS_ParseSpeed(const char *value, uint32_t *speed_x10)
{
    uint32_t knots_milli = 0U;
    uint32_t decimal_places = 0U;
    uint32_t whole = 0U;
    uint8_t saw_digit = 0U;
    const char *p = value;
    if ((value == NULL) || (speed_x10 == NULL)) return 0U;
    while ((*p >= '0') && (*p <= '9'))
    {
        saw_digit = 1U;
        whole = whole * 10U + (uint32_t)(*p++ - '0');
        if (whole > 1000U) return 0U;
    }
    knots_milli = whole * 1000U;
    if (*p == '.')
    {
        p++;
        while ((*p >= '0') && (*p <= '9'))
        {
            if (decimal_places < 3U)
                knots_milli += (uint32_t)(*p - '0') *
                               (decimal_places == 0U ? 100U :
                                (decimal_places == 1U ? 10U : 1U));
            decimal_places++;
            p++;
        }
    }
    if ((*p != '\0') || (saw_digit == 0U)) return 0U;
    /* 1 knot = 1.852 km/h. Result is in tenths of km/h. */
    *speed_x10 = (uint32_t)(((uint64_t)knots_milli * 1852ULL + 50000ULL) /
                            100000ULL);
    return 1U;
}

static void GPS_ProcessRMC(const char *sentence)
{
    char local[GPS_LINE_SIZE];
    char *fields[8];
    char *cursor;
    char *comma;
    char *asterisk;
    uint8_t i;
    int32_t lat = 0;
    int32_t lon = 0;
    uint32_t speed = 0U;
    if ((sentence == NULL) || (GPS_ChecksumValid(sentence) == 0U)) return;
    if (!((sentence[0] == '$') && (sentence[1] == 'G') &&
          (sentence[3] == 'R') && (sentence[4] == 'M') &&
          (sentence[5] == 'C') && (sentence[6] == ','))) return;

    memcpy(local, sentence, strlen(sentence) + 1U);
    asterisk = strchr(local, '*');
    if (asterisk != NULL) *asterisk = '\0';
    cursor = local;
    for (i = 0U; i < 8U; i++)
    {
        fields[i] = cursor;
        comma = strchr(cursor, ',');
        if (comma == NULL)
        {
            if (i < 7U) return;
            break;
        }
        *comma = '\0';
        cursor = comma + 1;
    }

    gps_rmc_seen = 1U;
    gps_last_rmc_ms = HAL_GetTick();
    gps_fix_valid = 0U;
    gps_speed_valid = 0U;
    if (strcmp(fields[2], "A") != 0) return;
    if ((strlen(fields[4]) != 1U) || (strlen(fields[6]) != 1U)) return;
    if (GPS_ParseCoordinate(fields[3], 2U, fields[4][0], &lat) == 0U)
        return;
    if (GPS_ParseCoordinate(fields[5], 3U, fields[6][0], &lon) == 0U)
        return;

    gps_lat_e5 = lat;
    gps_lon_e5 = lon;
    gps_fix_valid = 1U;
    if (GPS_ParseSpeed(fields[7], &speed) != 0U)
    {
        gps_speed_kmh_x10 = speed;
        gps_speed_valid = 1U;
    }
}

static void GPS_ProcessPending(void)
{
    if (gps_sentence_ready != 0U)
    {
        char sentence[GPS_LINE_SIZE];
        __disable_irq();
        memcpy(sentence, gps_complete_buffer, sizeof(sentence));
        gps_sentence_ready = 0U;
        __enable_irq();
        sentence[GPS_LINE_SIZE - 1U] = '\0';
        GPS_ProcessRMC(sentence);
    }
}

static char GPS_Status(uint32_t now)
{
    if (gps_rmc_seen == 0U) return 'N'; /* no valid RMC received yet */
    if ((now - gps_last_rmc_ms) > GPS_STALE_MS) return 'S';
    return gps_fix_valid != 0U ? 'A' : 'V';
}

static void GPS_PrintStatus(void)
{
    char line[160];
    char status = GPS_Status(HAL_GetTick());
    if (status == 'A')
    {
        long lat = (long)gps_lat_e5;
        long lon = (long)gps_lon_e5;
        unsigned long lat_abs = (unsigned long)(lat < 0 ? -lat : lat);
        unsigned long lon_abs = (unsigned long)(lon < 0 ? -lon : lon);
        if (gps_speed_valid != 0U)
            snprintf(line, sizeof(line),
                     "GPS: FIX | lat=%s%lu.%05lu lon=%s%lu.%05lu | speed=%lu.%lu km/h\r\n",
                     lat < 0 ? "-" : "", lat_abs / 100000UL, lat_abs % 100000UL,
                     lon < 0 ? "-" : "", lon_abs / 100000UL, lon_abs % 100000UL,
                     (unsigned long)(gps_speed_kmh_x10 / 10U),
                     (unsigned long)(gps_speed_kmh_x10 % 10U));
        else
            snprintf(line, sizeof(line),
                     "GPS: FIX | lat=%s%lu.%05lu lon=%s%lu.%05lu | speed=NA\r\n",
                     lat < 0 ? "-" : "", lat_abs / 100000UL, lat_abs % 100000UL,
                     lon < 0 ? "-" : "", lon_abs / 100000UL, lon_abs % 100000UL);
        Serial_Send(line);
    }
    else if (status == 'V') Serial_Send("GPS: NO FIX (RMC status V)\r\n");
    else if (status == 'S') Serial_Send("GPS: STALE RMC (no recent valid data)\r\n");
    else Serial_Send("GPS: WAITING FOR RMC\r\n");
}

/* Read one SX1278 register, selecting only the requested LoRa module.
 * PB12 selects LoRa 1 (TX); PB13 selects LoRa 2 (RX).
 * SPI read: bit 7 clear, then dummy byte; the register value is rx[1].
 */
static HAL_StatusTypeDef LoRa_ReadRegister(uint16_t nss_pin,
                                           uint8_t reg,
                                           uint8_t *value)
{
    uint8_t tx[2] = {(uint8_t)(reg & 0x7FU), 0x00U};
    uint8_t rx[2] = {0x00U, 0x00U};
    HAL_StatusTypeDef status;

    if ((value == NULL) ||
        ((nss_pin != GPIO_PIN_12) && (nss_pin != GPIO_PIN_13)))
    {
        return HAL_ERROR;
    }

    /* Never select both slaves at once. */
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_12 | GPIO_PIN_13, GPIO_PIN_SET);
    HAL_GPIO_WritePin(GPIOB, nss_pin, GPIO_PIN_RESET);
    status = HAL_SPI_TransmitReceive(&hspi2, tx, rx, 2U, 100U);
    HAL_GPIO_WritePin(GPIOB, nss_pin, GPIO_PIN_SET);

    if (status == HAL_OK)
    {
        *value = rx[1];
    }
    return status;
}

/* SPI register write. Bit 7 selects write, bit 7 clear selects read. */
static HAL_StatusTypeDef LoRa_WriteRegister(uint16_t nss_pin,
                                            uint8_t reg, uint8_t value)
{
    uint8_t tx[2] = {(uint8_t)(reg | 0x80U), value};
    HAL_StatusTypeDef status;
    HAL_GPIO_WritePin(GPIOB, LORA_TX_NSS | LORA_RX_NSS, GPIO_PIN_SET);
    HAL_GPIO_WritePin(GPIOB, nss_pin, GPIO_PIN_RESET);
    status = HAL_SPI_Transmit(&hspi2, tx, 2U, 100U);
    HAL_GPIO_WritePin(GPIOB, nss_pin, GPIO_PIN_SET);
    return status;
}

/* Transmit an SPI burst into one radio's LoRa FIFO (not an RF transmission). */
static HAL_StatusTypeDef LoRa_WriteFifo(uint16_t nss_pin,
                                        const uint8_t *data, uint8_t length)
{
    uint8_t tx[LORA_MAX_PACKET + 1U];
    HAL_StatusTypeDef status;
    if ((data == NULL) || (length == 0U) || (length > LORA_MAX_PACKET))
        return HAL_ERROR;

    tx[0] = (uint8_t)(LORA_REG_FIFO | 0x80U);
    memcpy(&tx[1], data, length);
    HAL_GPIO_WritePin(GPIOB, LORA_TX_NSS | LORA_RX_NSS, GPIO_PIN_SET);
    HAL_GPIO_WritePin(GPIOB, nss_pin, GPIO_PIN_RESET);
    status = HAL_SPI_Transmit(&hspi2, tx, (uint16_t)length + 1U, 100U);
    HAL_GPIO_WritePin(GPIOB, nss_pin, GPIO_PIN_SET);
    return status;
}

/* Read N bytes from the receiver's FIFO in a single SPI transaction. */
static HAL_StatusTypeDef LoRa_ReadFifo(uint16_t nss_pin,
                                       uint8_t *data, uint8_t length)
{
    uint8_t tx[LORA_MAX_PACKET + 1U] = {0U};
    uint8_t rx[LORA_MAX_PACKET + 1U] = {0U};
    HAL_StatusTypeDef status;
    if ((data == NULL) || (length == 0U) || (length > LORA_MAX_PACKET))
        return HAL_ERROR;

    tx[0] = LORA_REG_FIFO; /* read address */
    HAL_GPIO_WritePin(GPIOB, LORA_TX_NSS | LORA_RX_NSS, GPIO_PIN_SET);
    HAL_GPIO_WritePin(GPIOB, nss_pin, GPIO_PIN_RESET);
    status = HAL_SPI_TransmitReceive(&hspi2, tx, rx,
                                      (uint16_t)length + 1U, 100U);
    HAL_GPIO_WritePin(GPIOB, nss_pin, GPIO_PIN_SET);
    if (status == HAL_OK)
        memcpy(data, &rx[1], length);
    return status;
}

static void LoRa_ResetBoth(void)
{
    HAL_GPIO_WritePin(GPIOB, LORA_TX_NSS | LORA_RX_NSS, GPIO_PIN_SET);
    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_3, GPIO_PIN_RESET);
    HAL_Delay(10U);
    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_3, GPIO_PIN_SET);
    HAL_Delay(200U);   /* increased from 100 to 200 ms: SX1278 needs time to wake */
}

/* Configure one SX1278 for 433.000 MHz, BW 125 kHz, SF7, CR4/5,
 * explicit header, CRC enabled, preamble 8, sync word 0x12.
 * Do not change LongRangeMode except in SLEEP.
 */
static HAL_StatusTypeDef LoRa_Configure(uint16_t nss_pin, uint8_t is_tx)
{
    HAL_StatusTypeDef st;
#define LORA_WRITE(reg, value) do { \
    st = LoRa_WriteRegister(nss_pin, (reg), (value)); \
    if (st != HAL_OK) return st; \
} while (0)

    LORA_WRITE(LORA_REG_OP_MODE, 0x08U); /* FSK sleep, LF bit set */
    HAL_Delay(2U);
    LORA_WRITE(LORA_REG_OP_MODE, LORA_MODE_SLEEP);
    HAL_Delay(10U);
    /* Freq = 433 MHz => FRF 0x6C4000 at 32 MHz oscillator. */
    LORA_WRITE(LORA_REG_FRF_MSB, 0x6CU);
    LORA_WRITE(LORA_REG_FRF_MID, 0x40U);
    LORA_WRITE(LORA_REG_FRF_LSB, 0x00U);

    LORA_WRITE(LORA_REG_FIFO_TX_BASE, 0x80U);
    LORA_WRITE(LORA_REG_FIFO_RX_BASE, 0x00U);
    LORA_WRITE(LORA_REG_MODEM_CONFIG1, 0x72U); /* 125 kHz + CR4/5 */
    LORA_WRITE(LORA_REG_MODEM_CONFIG2, 0x74U); /* SF7 + CRC on */
    LORA_WRITE(LORA_REG_MODEM_CONFIG3, 0x04U); /* AGC on */
    LORA_WRITE(LORA_REG_PREAMBLE_MSB, 0x00U);
    LORA_WRITE(LORA_REG_PREAMBLE_LSB, 0x08U);
    LORA_WRITE(LORA_REG_SYNC_WORD, 0x12U);
    if (is_tx != 0U)
    {
        /* PA_BOOST with minimum output power (~2 dBm) for close bench test. */
        LORA_WRITE(LORA_REG_PA_CONFIG, 0x80U);
    }
    LORA_WRITE(LORA_REG_IRQ_FLAGS, 0xFFU); /* clear prior IRQ flags */
    LORA_WRITE(LORA_REG_OP_MODE, LORA_MODE_STDBY);
    HAL_Delay(3U);
#undef LORA_WRITE
    return HAL_OK;
}

static HAL_StatusTypeDef LoRa_StartReceiver(void)
{
    if (LoRa_WriteRegister(LORA_RX_NSS, LORA_REG_OP_MODE,
                           LORA_MODE_STDBY) != HAL_OK) return HAL_ERROR;
    if (LoRa_WriteRegister(LORA_RX_NSS, LORA_REG_FIFO_ADDR_PTR,
                           0x00U) != HAL_OK) return HAL_ERROR;
    if (LoRa_WriteRegister(LORA_RX_NSS, LORA_REG_IRQ_FLAGS,
                           0xFFU) != HAL_OK) return HAL_ERROR;
    if (LoRa_WriteRegister(LORA_RX_NSS, LORA_REG_OP_MODE,
                           LORA_MODE_RX_CONT) != HAL_OK) return HAL_ERROR;
    HAL_Delay(20U);
    return HAL_OK;
}

/* Read the LoRa receiver after RxDone. Destination needs LORA_MAX_PACKET+1 bytes. */
static HAL_StatusTypeDef LoRa_GetPacket(char *dest, uint8_t *length_out)
{
    uint8_t length = 0U;
    uint8_t addr = 0U;
    if (LoRa_ReadRegister(LORA_RX_NSS, LORA_REG_RX_NB_BYTES,
                          &length) != HAL_OK) return HAL_ERROR;
    if ((length == 0U) || (length > LORA_MAX_PACKET)) return HAL_ERROR;
    if (LoRa_ReadRegister(LORA_RX_NSS, LORA_REG_FIFO_RX_CURR,
                          &addr) != HAL_OK) return HAL_ERROR;
    if (LoRa_WriteRegister(LORA_RX_NSS, LORA_REG_FIFO_ADDR_PTR,
                           addr) != HAL_OK) return HAL_ERROR;
    if (LoRa_ReadFifo(LORA_RX_NSS, (uint8_t *)dest, length) != HAL_OK)
        return HAL_ERROR;
    dest[length] = '\0';
    *length_out = length;
    return HAL_OK;
}

/* Format telemetry packet; transmit from radio 1 and verify on radio 2.
 * The same payload is also broadcast over WiFi via ESP_SendTelemetry(). */
static void LoRa_SendAndVerify(void)
{
    char payload[LORA_MAX_PACKET + 1U];
    char line[155];
#if LORA_BENCH_DUAL_RADIO
    char received[LORA_MAX_PACKET + 1U];
    uint8_t rx_len = 0U;
    uint8_t rx_done = 0U;
#endif
    uint8_t irq = 0U;
    uint8_t tx_done = 0U;
    uint32_t start;
    uint8_t length;

    lora_test_number++;
    /* T=B means two separate 1k test loads, not motor or charging current.
       S and B: mV / 0.1mA; P: solar/battery power in 0.1mW;
       R: measured pulse-derived wheel RPM x10;
       W: estimated wheel speed in 0.01 km/h (66mm, 1 pulse/rev assumed);
       Q: rolling sequence number (0..65535);
       G: GPS status, then lat_e5/lon_e5/speed_kmh_x10 when G=A.
       112-byte limit safely includes a valid GPS coordinate fix. */
    {
        int written;
        char gps_state = GPS_Status(HAL_GetTick());
        if ((solar_latest.valid != 0U) && (battery_latest.valid != 0U) &&
            (solar_latest.overflow == 0U) && (battery_latest.overflow == 0U))
        {
            written = snprintf(payload, sizeof(payload),
                "T=B,S=%lu/%ld,B=%lu/%ld,P=%ld/%ld,R=%lu,W=%lu,Q=%lu,G=%c",
                (unsigned long)solar_latest.bus_mV,
                (long)solar_latest.current_tenth_mA,
                (unsigned long)battery_latest.bus_mV,
                (long)battery_latest.current_tenth_mA,
                (long)solar_latest.power_tenth_mW,
                (long)battery_latest.power_tenth_mW,
                (unsigned long)last_rpm_x10,
                (unsigned long)last_wheel_kmh_x100,
                (unsigned long)(lora_test_number & 0xFFFFU), gps_state);
        }
        else
        {
            written = snprintf(payload, sizeof(payload),
                "T=B,S=%s,B=%s,R=%lu,W=%lu,Q=%lu,G=%c",
                (solar_latest.valid != 0U && solar_latest.overflow == 0U) ?
                    "OK" : "ERR",
                (battery_latest.valid != 0U && battery_latest.overflow == 0U) ?
                    "OK" : "ERR",
                (unsigned long)last_rpm_x10,
                (unsigned long)last_wheel_kmh_x100,
                (unsigned long)(lora_test_number & 0xFFFFU), gps_state);
        }
        if ((written < 0) || ((size_t)written >= sizeof(payload)))
        {
            Serial_Send("LORA: telemetry exceeded packet buffer\r\n");
            return;
        }
        if (gps_state == 'A')
        {
            int extra;
            if (gps_speed_valid != 0U)
                extra = snprintf(payload + written, sizeof(payload) - (size_t)written,
                    ",%ld,%ld,%lu", (long)gps_lat_e5, (long)gps_lon_e5,
                    (unsigned long)gps_speed_kmh_x10);
            else
                extra = snprintf(payload + written, sizeof(payload) - (size_t)written,
                    ",%ld,%ld,X", (long)gps_lat_e5, (long)gps_lon_e5);
            if ((extra < 0) || ((size_t)extra >= sizeof(payload) - (size_t)written))
            {
                Serial_Send("LORA: GPS telemetry exceeded packet buffer\r\n");
                return;
            }
        }
    }
    length = (uint8_t)strlen(payload);
    Serial_Send("\r\n=== WIRELESS TEST ===\r\n");
    snprintf(line, sizeof(line), "LoRa 1 TX -> %s\r\n", payload);
    Serial_Send(line);

    /* When building for a separate ground station, there is NO receiver
       connected to this STM32. Never touch LoRa 2 SPI in that mode. */
#if LORA_BENCH_DUAL_RADIO
    if (LoRa_WriteRegister(LORA_RX_NSS, LORA_REG_IRQ_FLAGS,
                           0xFFU) != HAL_OK) goto spi_error;
#endif
    if (LoRa_WriteRegister(LORA_TX_NSS, LORA_REG_OP_MODE,
                           LORA_MODE_STDBY) != HAL_OK) goto spi_error;
    if (LoRa_WriteRegister(LORA_TX_NSS, LORA_REG_FIFO_ADDR_PTR,
                           0x80U) != HAL_OK) goto spi_error;
    if (LoRa_WriteFifo(LORA_TX_NSS, (const uint8_t *)payload,
                       length) != HAL_OK) goto spi_error;
    if (LoRa_WriteRegister(LORA_TX_NSS, LORA_REG_PAYLOAD_LEN,
                           length) != HAL_OK) goto spi_error;
    if (LoRa_WriteRegister(LORA_TX_NSS, LORA_REG_IRQ_FLAGS,
                           0xFFU) != HAL_OK) goto spi_error;
    if (LoRa_WriteRegister(LORA_TX_NSS, LORA_REG_OP_MODE,
                           LORA_MODE_TX) != HAL_OK) goto spi_error;

    start = HAL_GetTick();
    while ((HAL_GetTick() - start) < LORA_TX_TIMEOUT_MS)
    {
        if (LoRa_ReadRegister(LORA_TX_NSS, LORA_REG_IRQ_FLAGS,
                              &irq) != HAL_OK) goto spi_error;
        if ((irq & LORA_IRQ_TX_DONE) != 0U)
        {
            tx_done = 1U;
            break;
        }
        HAL_Delay(5U);
    }
    /* Finish TX and return radio 1 to standby. */
    if (LoRa_WriteRegister(LORA_TX_NSS, LORA_REG_OP_MODE,
                           LORA_MODE_STDBY) != HAL_OK) goto spi_error;
    if (LoRa_WriteRegister(LORA_TX_NSS, LORA_REG_IRQ_FLAGS,
                           0xFFU) != HAL_OK) goto spi_error;
    if (tx_done == 0U)
    {
        Serial_Send("TX FAILED: timeout waiting for TxDone\r\n");
        return;
    }
    Serial_Send("LoRa 1: TX DONE\r\n");
#if !LORA_BENCH_DUAL_RADIO
    /* Optional transmitter-only mode for a future separate receiving controller.
       Successful TX does not confirm that a remote receiver got the packet. */
    Serial_Send("LORA: TX ONLY (remote reception not confirmed here)\r\n");
    ESP_SendTelemetry(payload);   /* also broadcast over WiFi */
    return;
#else
    /* RX IRQ may already be set; do not clear it until after reading. */
    start = HAL_GetTick();
    while ((HAL_GetTick() - start) < LORA_RX_TIMEOUT_MS)
    {
        if (LoRa_ReadRegister(LORA_RX_NSS, LORA_REG_IRQ_FLAGS,
                              &irq) != HAL_OK) goto spi_error;
        if ((irq & LORA_IRQ_RX_DONE) != 0U)
        {
            rx_done = 1U;
            break;
        }
        HAL_Delay(5U);
    }
    if (rx_done == 0U)
    {
        Serial_Send("LoRa 2: RX TIMEOUT (no valid packet)\r\n");
        return;
    }
    if ((irq & LORA_IRQ_PAYLOAD_CRC_ERR) != 0U)
    {
        Serial_Send("LoRa 2: RX CRC ERROR\r\n");
        (void)LoRa_WriteRegister(LORA_RX_NSS, LORA_REG_IRQ_FLAGS, 0xFFU);
        return;
    }
    if (LoRa_GetPacket(received, &rx_len) != HAL_OK) goto spi_error;
    (void)LoRa_WriteRegister(LORA_RX_NSS, LORA_REG_IRQ_FLAGS, 0xFFU);
    snprintf(line, sizeof(line), "LoRa 2 RX <- %s (%u bytes)\r\n",
             received, (unsigned int)rx_len);
    Serial_Send(line);
    if ((rx_len == length) && (memcmp(received, payload, length) == 0))
        Serial_Send("WIRELESS LINK: PASS\r\n");
    else
        Serial_Send("WIRELESS LINK: PAYLOAD MISMATCH\r\n");
    ESP_SendTelemetry(payload);   /* also broadcast over WiFi */
    return;
#endif /* LORA_BENCH_DUAL_RADIO */

spi_error:
    Serial_Send("LORA SPI ERROR during wireless test\r\n");
}

/* Identify and configure radios once at startup. No resets in main loop. */
static void LoRa_InitializeRadios(void)
{
    uint8_t tx_version = 0U;
    HAL_StatusTypeDef tx_result = HAL_ERROR;
    char line[128];
    uint8_t attempts;

    LoRa_ResetBoth();  /* PC3 reset pin: LoRa 1 always present */

    /* Retry up to 20 times (1 s total) waiting for the SX1278 to wake up.
     * Version register reads 0x00 immediately after reset; 0x12 means ready. */
    for (attempts = 0U; attempts < 20U; attempts++)
    {
        tx_result = LoRa_ReadRegister(LORA_TX_NSS, SX1278_REG_VERSION, &tx_version);
        if ((tx_result == HAL_OK) && (tx_version == SX1278_VERSION_EXPECTED))
            break;
        HAL_Delay(50U);
    }

#if LORA_BENCH_DUAL_RADIO
    {
        uint8_t rx_version = 0U;
        HAL_StatusTypeDef rx_result = HAL_ERROR;

        for (attempts = 0U; attempts < 20U; attempts++)
        {
            rx_result = LoRa_ReadRegister(LORA_RX_NSS, SX1278_REG_VERSION, &rx_version);
            if ((rx_result == HAL_OK) && (rx_version == SX1278_VERSION_EXPECTED))
                break;
            HAL_Delay(50U);
        }

        Serial_Send("\r\n=== BENCH: DUAL LORA SPI TEST ===\r\n");
        snprintf(line, sizeof(line),
                 "LoRa 1 TX: %s / version 0x%02X\r\n"
                 "LoRa 2 RX: %s / version 0x%02X\r\n",
                 tx_result == HAL_OK ? "SPI OK" : "SPI ERROR", tx_version,
                 rx_result == HAL_OK ? "SPI OK" : "SPI ERROR", rx_version);
        Serial_Send(line);
        if ((tx_result == HAL_OK) && (rx_result == HAL_OK) &&
            (tx_version == SX1278_VERSION_EXPECTED) &&
            (rx_version == SX1278_VERSION_EXPECTED) &&
            (LoRa_Configure(LORA_TX_NSS, 1U) == HAL_OK) &&
            (LoRa_Configure(LORA_RX_NSS, 0U) == HAL_OK) &&
            (LoRa_StartReceiver() == HAL_OK))
        {
            lora_radios_ready = 1U;
            Serial_Send("BENCH RADIOS READY: TX + RX / 433 MHz / SF7 / BW125 / CRC\r\n");
        }
        else
            Serial_Send("LORA BENCH STARTUP FAILED: check both modules\r\n");
    }
#else
    Serial_Send("\r\n=== CAR: LORA TX ONLY ===\r\n");
    snprintf(line, sizeof(line), "LoRa 1 TX: %s / version 0x%02X\r\n",
             tx_result == HAL_OK ? "SPI OK" : "SPI ERROR", tx_version);
    Serial_Send(line);
    if ((tx_result == HAL_OK) &&
        (tx_version == SX1278_VERSION_EXPECTED) &&
        (LoRa_Configure(LORA_TX_NSS, 1U) == HAL_OK))
    {
        lora_radios_ready = 1U;
        Serial_Send("CAR TX READY: LoRa 1 / 433 MHz / SF7 / BW125 / CRC\r\n");
    }
    else
        Serial_Send("LORA CAR STARTUP FAILED: check LoRa 1\r\n");
#endif
}
/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{
  /* USER CODE BEGIN 1 */
  /* USER CODE END 1 */
  /* MCU Configuration--------------------------------------------------------*/
  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();
  /* USER CODE BEGIN Init */
  /* USER CODE END Init */
  /* Configure the system clock */
  SystemClock_Config();
  /* USER CODE BEGIN SysInit */
  /* USER CODE END SysInit */
  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_I2C1_Init();
  MX_USART2_UART_Init();
  MX_USART1_UART_Init();
  MX_SPI2_Init();
  MX_USART6_UART_Init();   /* ESP-01 WiFi */
  /* USER CODE BEGIN 2 */
  HAL_Delay(500U);
  Serial_Send("\r\n============================================\r\n");
  Serial_Send("SOLAR CAR TELEMETRY v8.2 - LORA + WIFI\r\n");
  Serial_Send("STM32F446RE | COM3 115200 | GPS NEO-M8N\r\n");
  Serial_Send("============================================\r\n");

  if (HAL_UART_Receive_IT(&huart1, &gps_rx_byte, 1U) != HAL_OK)
  {
      Serial_Send("GPS UART receive could not start\r\n");
  }

  /* Configure both INA219 chips for continuous shunt+bus conversion. */
  if (INA219_Start(INA219_SOLAR_ADDR) != HAL_OK)
      Serial_Send("Solar INA219: CONFIGURATION FAILED\r\n");
  if (INA219_Start(INA219_BATTERY_ADDR) != HAL_OK)
      Serial_Send("Battery INA219: CONFIGURATION FAILED\r\n");
  Serial_Send("INA219: BATTERY=0x40 SOLAR=0x41 / R100 / 1k test loads\r\n");
  Serial_Send("NOTE: P=measured TEST-LOAD POWER only - not motor/charge power\r\n");
  Serial_Send("GPS RMC: A=fix, V=no fix, N=waiting, S=stale\r\n");
#if LORA_BENCH_DUAL_RADIO
  Serial_Send("LORA MODE: BENCH (both SX1278 radios on STM32)\r\n");
#else
  Serial_Send("LORA MODE: CAR TX ONLY (second LoRa not needed here)\r\n");
#endif

  /* Only once after initialization. NEVER reset both LoRa chips in the loop. */
  LoRa_InitializeRadios();
  /* ESP-01 WiFi init — runs after LoRa so serial log is already streaming. */
  ESP_Init();
  last_rpm_sample_ms = HAL_GetTick();
  last_lora_test_ms = HAL_GetTick() - LORA_TEST_INTERVAL_MS;
/* USER CODE END 2 */
  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */
    /* USER CODE BEGIN 3 */
    uint32_t now;
    uint32_t elapsed;

    /* Consume the most recent GPS RMC, if any, without blocking UART RX. */
    GPS_ProcessPending();
    /* Read actual source voltages/current under separate 1k TEST loads.
       The sensor assignments (battery 0x40, solar 0x41) are intentional. */
    (void)INA219_Sample(INA219_SOLAR_ADDR, &solar_latest);
    (void)INA219_Sample(INA219_BATTERY_ADDR, &battery_latest);

    Serial_Send("\r\n----------------------------\r\n");
    INA219_PrintReading("Solar", &solar_latest);
    INA219_PrintReading("Battery", &battery_latest);
    /* Count the falling edges detected by EXTI0 over the actual interval. */
    now = HAL_GetTick();
    elapsed = now - last_rpm_sample_ms;
    if (elapsed >= HALL_SAMPLE_MS)
    {
        uint32_t sample_pulses;
        uint32_t total_pulses;
        uint32_t rpm_x10;
        char line[110];

        __disable_irq();
        sample_pulses = hall_pulses;
        hall_pulses = 0U;
        total_pulses = hall_total;
        __enable_irq();

        /* x10 units allow one decimal place without floating-point printf. */
        rpm_x10 = (uint32_t)(((uint64_t)sample_pulses * 600000ULL) /
                              ((uint64_t)HALL_PULSES_PER_WHEEL_REV * elapsed));
        last_rpm_x10 = rpm_x10;
        last_wheel_kmh_x100 = WheelSpeedKmhX100(rpm_x10);
        snprintf(line, sizeof(line),
                 "Hall: Pulses=%lu | Total=%lu | RPM=%lu.%lu | Wheel=%lu.%02lu km/h (est)\r\n",
                 (unsigned long)sample_pulses,
                 (unsigned long)total_pulses,
                 (unsigned long)(rpm_x10 / 10U),
                 (unsigned long)(rpm_x10 % 10U),
                 (unsigned long)(last_wheel_kmh_x100 / 100U),
                 (unsigned long)(last_wheel_kmh_x100 % 100U));
        Serial_Send(line);
        last_rpm_sample_ms = now;
    }

    GPS_PrintStatus();

    /* Every five seconds: transmit; verify on same board only in BENCH mode. */
    if ((lora_radios_ready != 0U) &&
        ((HAL_GetTick() - last_lora_test_ms) >= LORA_TEST_INTERVAL_MS))
    {
        last_lora_test_ms = HAL_GetTick();
        LoRa_SendAndVerify();
    }

    /* Auto-reconnect WiFi/UDP if dropped */
    if ((esp_wifi_ready == 0U) &&
        ((HAL_GetTick() - last_esp_reconnect_ms) >= 30000U))
    {
        last_esp_reconnect_ms = HAL_GetTick();
        ESP_Reconnect();
    }

    HAL_Delay(SENSOR_REPORT_MS);
    /* USER CODE END 3 */
  }
}
/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};
  /** Configure the main internal regulator output voltage
  */
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE3);
  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_NONE;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }
  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_HSI;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;
  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_0) != HAL_OK)
  {
    Error_Handler();
  }
}
/**
  * @brief I2C1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_I2C1_Init(void)
{
  /* USER CODE BEGIN I2C1_Init 0 */
  /* USER CODE END I2C1_Init 0 */
  /* USER CODE BEGIN I2C1_Init 1 */
  /* USER CODE END I2C1_Init 1 */
  hi2c1.Instance = I2C1;
  hi2c1.Init.ClockSpeed = 100000;
  hi2c1.Init.DutyCycle = I2C_DUTYCYCLE_2;
  hi2c1.Init.OwnAddress1 = 0;
  hi2c1.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c1.Init.OwnAddress2 = 0;
  hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c1.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2C1_Init 2 */
  /* USER CODE END I2C1_Init 2 */
}
/**
  * @brief SPI2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_SPI2_Init(void)
{
  /* USER CODE BEGIN SPI2_Init 0 */
  /* USER CODE END SPI2_Init 0 */
  /* USER CODE BEGIN SPI2_Init 1 */
  /* USER CODE END SPI2_Init 1 */
  /* SPI2 parameter configuration*/
  hspi2.Instance = SPI2;
  hspi2.Init.Mode = SPI_MODE_MASTER;
  hspi2.Init.Direction = SPI_DIRECTION_2LINES;
  hspi2.Init.DataSize = SPI_DATASIZE_8BIT;
  hspi2.Init.CLKPolarity = SPI_POLARITY_LOW;
  hspi2.Init.CLKPhase = SPI_PHASE_1EDGE;
  hspi2.Init.NSS = SPI_NSS_SOFT;
  hspi2.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_16;
  hspi2.Init.FirstBit = SPI_FIRSTBIT_MSB;
  hspi2.Init.TIMode = SPI_TIMODE_DISABLE;
  hspi2.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
  hspi2.Init.CRCPolynomial = 10;
  if (HAL_SPI_Init(&hspi2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN SPI2_Init 2 */
  /* USER CODE END SPI2_Init 2 */
}
/**
  * @brief USART1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART1_UART_Init(void)
{
  /* USER CODE BEGIN USART1_Init 0 */
  /* USER CODE END USART1_Init 0 */
  /* USER CODE BEGIN USART1_Init 1 */
  /* USER CODE END USART1_Init 1 */
  huart1.Instance = USART1;
  huart1.Init.BaudRate = 9600;
  huart1.Init.WordLength = UART_WORDLENGTH_8B;
  huart1.Init.StopBits = UART_STOPBITS_1;
  huart1.Init.Parity = UART_PARITY_NONE;
  huart1.Init.Mode = UART_MODE_TX_RX;
  huart1.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart1.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART1_Init 2 */
  /* USER CODE END USART1_Init 2 */
}
/**
  * @brief USART2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART2_UART_Init(void)
{
  /* USER CODE BEGIN USART2_Init 0 */
  /* USER CODE END USART2_Init 0 */
  /* USER CODE BEGIN USART2_Init 1 */
  /* USER CODE END USART2_Init 1 */
  huart2.Instance = USART2;
  huart2.Init.BaudRate = 115200;
  huart2.Init.WordLength = UART_WORDLENGTH_8B;
  huart2.Init.StopBits = UART_STOPBITS_1;
  huart2.Init.Parity = UART_PARITY_NONE;
  huart2.Init.Mode = UART_MODE_TX_RX;
  huart2.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart2.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART2_Init 2 */
  /* USER CODE END USART2_Init 2 */
}
/**
  * @brief USART6 Initialization Function — ESP-01 WiFi (PC6=TX, PC7=RX, 115200)
  * @param None
  * @retval None
  */
static void MX_USART6_UART_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};

  /* Enable USART6 clock.  GPIOC clock already on from MX_GPIO_Init. */
  __HAL_RCC_USART6_CLK_ENABLE();
  __HAL_RCC_GPIOC_CLK_ENABLE();

  /* PC6 = USART6_TX  (STM32 -> ESP RX)
   * PC7 = USART6_RX  (ESP TX -> STM32)
   * Alternate function 8 on STM32F446. */
  GPIO_InitStruct.Pin = GPIO_PIN_6 | GPIO_PIN_7;
  GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  GPIO_InitStruct.Alternate = GPIO_AF8_USART6;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  huart6.Instance = USART6;
  huart6.Init.BaudRate = 115200;
  huart6.Init.WordLength = UART_WORDLENGTH_8B;
  huart6.Init.StopBits = UART_STOPBITS_1;
  huart6.Init.Parity = UART_PARITY_NONE;
  huart6.Init.Mode = UART_MODE_TX_RX;
  huart6.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart6.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart6) != HAL_OK)
  {
    Error_Handler();
  }
}
/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  /* USER CODE BEGIN MX_GPIO_Init_1 */
  /* USER CODE END MX_GPIO_Init_1 */
  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();
  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(LORA_RESET_GPIO_Port, LORA_RESET_Pin, GPIO_PIN_SET);
  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOB, LORA_TX_NSS_Pin|LORA_RX_NSS_Pin, GPIO_PIN_SET);
  /*Configure GPIO pin : LORA_RESET_Pin */
  GPIO_InitStruct.Pin = LORA_RESET_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(LORA_RESET_GPIO_Port, &GPIO_InitStruct);
  /*Configure GPIO pin : PA0 */
  GPIO_InitStruct.Pin = GPIO_PIN_0;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_FALLING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);
  /*Configure GPIO pin : LORA_TX_DIO0_Pin */
  GPIO_InitStruct.Pin = LORA_TX_DIO0_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(LORA_TX_DIO0_GPIO_Port, &GPIO_InitStruct);
  /*Configure GPIO pins : LORA_TX_NSS_Pin LORA_RX_NSS_Pin */
  GPIO_InitStruct.Pin = LORA_TX_NSS_Pin|LORA_RX_NSS_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);
  /* EXTI interrupt init*/
  HAL_NVIC_SetPriority(EXTI0_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(EXTI0_IRQn);
  /* USER CODE BEGIN MX_GPIO_Init_2 */
  /* USER CODE END MX_GPIO_Init_2 */
}
/* USER CODE BEGIN 4 */
/* PA0 falling edge from KY-003 Hall sensor. */
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
    if (GPIO_Pin == GPIO_PIN_0)
    {
        uint32_t now = HAL_GetTick();
        if ((now - last_hall_ms) >= HALL_DEBOUNCE_MS)
        {
            hall_pulses++;
            hall_total++;
            last_hall_ms = now;
        }
    }
}

/* GPS UART interrupt callback: assemble one ASCII NMEA sentence. */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART1)
    {
        char c = (char)gps_rx_byte;

        if (c == '\n')
        {
            gps_build_buffer[gps_build_index] = '\0';
            /* Only save RMC (GNRMC/GPRMC); GGA/GSA/GSV are ignored here. */
            if ((gps_sentence_ready == 0U) && (gps_build_index >= 7U) &&
                (gps_build_buffer[0] == '$') &&
                (gps_build_buffer[1] == 'G') &&
                (gps_build_buffer[3] == 'R') &&
                (gps_build_buffer[4] == 'M') &&
                (gps_build_buffer[5] == 'C') &&
                (gps_build_buffer[6] == ','))
            {
                memcpy(gps_complete_buffer, gps_build_buffer,
                       (size_t)gps_build_index + 1U);
                gps_sentence_ready = 1U;
            }
            gps_build_index = 0U;
        }
        else if (c != '\r')
        {
            if (gps_build_index < (GPS_LINE_SIZE - 1U))
            {
                gps_build_buffer[gps_build_index++] = c;
            }
            else
            {
                /* Discard overlong line and resynchronize at next newline. */
                gps_build_index = 0U;
            }
        }

        (void)HAL_UART_Receive_IT(&huart1, &gps_rx_byte, 1U);
    }
}
/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
