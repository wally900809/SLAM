/******************************************************************************
 * Project : Cora Z7-07S Sensor Integrated Firmware
 * Tool    : Vivado/Vitis 2022.2
 * OS      : standalone / bare-metal
 *
 * Sensors:
 *  - C4001 mmWave sensor     : AXI UARTLite, 9600bps
 *  - AMG8833 thermal sensors : AXI IIC x3, I2C address 0x69 or 0x68
 *  - MMC5603 magnetometer    : AXI IIC, I2C address 0x30
 *
 * Runtime command through PS UART0 USB-UART:
 *  - '1' : C4001 check mode
 *  - '2' : AMG8833 3-array check mode
 *  - '3' : MMC5603 check mode
 *  - '4' : Integrated detection mode
 *  - 'b' : Recalibrate MMC5603 baseline
 *  - 'h' : Help
 *
 * Default mode:
 *  - Integrated detection mode
 ******************************************************************************/

#include "xparameters.h"
#include "xstatus.h"
#include "xil_printf.h"
#include "xil_types.h"
#include "sleep.h"

#include "xuartlite.h"
#include "xuartps_hw.h"
#include "xiic.h"

#include <stdint.h>
#include <stdbool.h>
#include <string.h>
#include <stdlib.h>

/* ============================================================================
 * Hardware macro check
 * ========================================================================== */

#ifndef XPAR_AXI_UARTLITE_C4001_DEVICE_ID
#error "XPAR_AXI_UARTLITE_C4001_DEVICE_ID not found. Check xparameters.h."
#endif

#ifndef XPAR_AXI_IIC_AMG8833_BASEADDR
#error "XPAR_AXI_IIC_AMG8833_BASEADDR not found. Check xparameters.h."
#endif

#ifndef XPAR_AXI_IIC_L_AMG8833_BASEADDR
#error "XPAR_AXI_IIC_L_AMG8833_BASEADDR not found. Check xparameters.h."
#endif

#ifndef XPAR_AXI_IIC_R_AMG8833_BASEADDR
#error "XPAR_AXI_IIC_R_AMG8833_BASEADDR not found. Check xparameters.h."
#endif

#ifndef XPAR_AXI_IIC_MMC5603_BASEADDR
#error "XPAR_AXI_IIC_MMC5603_BASEADDR not found. Check xparameters.h."
#endif

#define C4001_UART_DEVICE_ID        XPAR_AXI_UARTLITE_C4001_DEVICE_ID
#define AMG8833_CENTER_IIC_BASEADDR XPAR_AXI_IIC_AMG8833_BASEADDR
#define AMG8833_LEFT_IIC_BASEADDR   XPAR_AXI_IIC_L_AMG8833_BASEADDR
#define AMG8833_RIGHT_IIC_BASEADDR  XPAR_AXI_IIC_R_AMG8833_BASEADDR
#define MMC5603_IIC_BASEADDR        XPAR_AXI_IIC_MMC5603_BASEADDR

#if defined(XPAR_PS7_UART_0_BASEADDR)
#define PS_UART_BASEADDR            XPAR_PS7_UART_0_BASEADDR
#elif defined(STDIN_BASEADDRESS)
#define PS_UART_BASEADDR            STDIN_BASEADDRESS
#else
#warning "PS UART base address not found. Runtime serial mode switching may not work."
#define PS_UART_BASEADDR            0U
#endif

/* ============================================================================
 * Mode
 * ========================================================================== */

typedef enum {
    APP_MODE_C4001_CHECK = 1,
    APP_MODE_AMG8833_CHECK = 2,
    APP_MODE_MMC5603_CHECK = 3,
    APP_MODE_INTEGRATED = 4
} AppMode_t;

#define DEFAULT_APP_MODE            APP_MODE_INTEGRATED
#define ENABLE_RUNTIME_MODE_SWITCH  1

/* ============================================================================
 * Timing
 * ========================================================================== */

#define MAIN_LOOP_DELAY_MS          5U

#define C4001_PRINT_PERIOD_MS       500U
#define AMG8833_PRINT_PERIOD_MS     1000U
#define MMC5603_PRINT_PERIOD_MS     500U
#define INTEGRATED_REPORT_MS        500U
#define ALIVE_PRINT_PERIOD_MS       5000U

/* ============================================================================
 * C4001
 * ========================================================================== */

#define C4001_CMD_SENSOR_STOP       "sensorStop"
#define C4001_CMD_SENSOR_START      "sensorStart"
#define C4001_CMD_SAVE_CONFIG       "saveConfig"
#define C4001_CMD_SPEED_MODE        "setRunApp 1"


//#define C4001_APPLY_OPTIONAL_CONFIG 0
#define C4001_APPLY_OPTIONAL_CONFIG 1 //TEST 260615

#define C4001_CMD_SET_RANGE_1P2_12M "setRange 1.2 12.0"
#define C4001_CMD_SET_RANGE_2P0_12M "setRange 2.0 12.0"//TEST 260615

#define C4001_CMD_SET_THR_FACTOR_10 "setThrFactor 10"
#define C4001_CMD_SET_THR_FACTOR_5  "setThrFactor 5"

#define C4001_CMD_MICRO_MOTION_ON   "setMicroMotion 1"

#define C4001_FRAME_BUF_SIZE        256
#define C4001_PRINT_RAW_FRAME       0

#define C4001_MAX_RANGE_M_X100      3000
#define C4001_MAX_ABS_SPEED_X100    1200

/* ============================================================================
 * AMG8833
 * ========================================================================== */

#define AMG8833_ADDR_DEFAULT        0x69U
#define AMG8833_ADDR_ALT            0x68U

#define AMG8833_REG_PCTL            0x00U
#define AMG8833_REG_RST             0x01U
#define AMG8833_REG_FPSC            0x02U
#define AMG8833_REG_INTC            0x03U
#define AMG8833_REG_TTHL            0x0EU
#define AMG8833_REG_PIXEL_BASE      0x80U

#define AMG8833_NORMAL_MODE         0x00U
#define AMG8833_INITIAL_RESET       0x3FU
#define AMG8833_FPS_10              0x00U
#define AMG8833_INT_DISABLED        0x00U

#define AMG8833_SENSOR_COUNT        3U
#define AMG8833_SENSOR_CENTER       0U
#define AMG8833_SENSOR_LEFT         1U
#define AMG8833_SENSOR_RIGHT        2U

#define IR_ARRAY_PANEL_WIDTH        8U
#define IR_ARRAY_PANEL_HEIGHT       8U
#define IR_ARRAY_GLOBAL_WIDTH       (IR_ARRAY_PANEL_WIDTH * AMG8833_SENSOR_COUNT)
#define IR_MOVING_MIN_STEP_PIXELS   1

#define AMG8833_DETECT_DELTA_C_X100 300
#define AMG8833_PRINT_GRID_IN_CHECK 1

/* ============================================================================
 * MMC5603
 * ========================================================================== */

#define MMC5603_ADDR                0x30U

#define MMC5603_REG_XOUT0           0x00U
#define MMC5603_REG_TEMP            0x09U
#define MMC5603_REG_STATUS          0x18U
#define MMC5603_REG_CTRL0           0x1BU
#define MMC5603_REG_CTRL1           0x1CU
#define MMC5603_REG_CTRL2           0x1DU
#define MMC5603_REG_PRODUCT_ID      0x39U

#define MMC5603_CHIP_ID             0x10U

#define MMC5603_CTRL0_TAKE_MEAS_M   0x01U
#define MMC5603_CTRL0_TAKE_MEAS_T   0x02U
#define MMC5603_CTRL0_SET           0x08U
#define MMC5603_CTRL0_RESET         0x10U
#define MMC5603_CTRL1_SW_RESET      0x80U

#define MMC5603_BASELINE_SAMPLES    20U
#define MMC5603_DELTA_THR_UT_X100   3000

/* ============================================================================
 * Integrated detection
 * ========================================================================== */

#define INTEGRATED_NEAR_RANGE_X100  500
#define INTEGRATED_CAND_RANGE_X100  1000

/* ============================================================================
 * Driver instances
 * ========================================================================== */

static XUartLite UartC4001;

/* ============================================================================
 * Data structures
 * ========================================================================== */

typedef struct {
    bool valid;
    bool present;
    uint8_t target_num;
    int32_t range_m_x100;
    int32_t speed_mps_x100;
    uint32_t energy;
    char raw_frame[C4001_FRAME_BUF_SIZE];
} C4001_Data_t;

typedef struct {
    bool valid;
    bool detected;

    int16_t thermistor_c_x100;
    int16_t pixel_c_x100[64];

    int16_t min_c_x100;
    int16_t max_c_x100;
    int16_t avg_c_x100;
    int16_t delta_c_x100;

    uint8_t hot_x;
    uint8_t hot_y;
} AMG8833_Data_t;

typedef struct {
    const char *name;
    UINTPTR base_addr;
    uint8_t panel_order;
} AMG8833_Config_t;

typedef struct {
    bool valid;
    bool hot_detected;
    bool moving;

    uint8_t active_count;
    uint8_t hot_sensor;
    uint8_t hot_x;
    uint8_t hot_y;
    uint8_t global_x;
    uint8_t global_y;

    int16_t max_c_x100;
    int16_t delta_c_x100;
    int16_t avg_c_x100;

    int16_t dx;
    int16_t dy;
    const char *direction;

    bool prev_valid;
    uint8_t prev_global_x;
    uint8_t prev_global_y;

    uint32_t last_update_ms;
} IR_Array_t;

typedef struct {
    bool valid;

    int32_t raw_x;
    int32_t raw_y;
    int32_t raw_z;

    int32_t x_uT_x100;
    int32_t y_uT_x100;
    int32_t z_uT_x100;

    int32_t abs_sum_uT_x100;
    int32_t delta_uT_x100;

    int16_t temp_c_x100;

    bool anomaly;
} MMC5603_Data_t;

typedef struct {
    bool candidate;
    bool detected;
    uint8_t confidence;
    const char *state;
} FusionResult_t;

/* ============================================================================
 * Global states
 * ========================================================================== */

static AppMode_t g_mode = DEFAULT_APP_MODE;

static C4001_Data_t g_c4001;
static AMG8833_Data_t g_amg8833[AMG8833_SENSOR_COUNT];
static IR_Array_t g_ir_array;
static MMC5603_Data_t g_mmc5603;

static bool g_c4001_ready = false;
static bool g_amg8833_ready = false;
static bool g_amg8833_sensor_ready[AMG8833_SENSOR_COUNT] = {false, false, false};
static bool g_mmc5603_ready = false;

static bool g_c4001_have_frame = false;
static uint32_t g_c4001_valid_frames = 0;
static uint32_t g_c4001_rejected_frames = 0;

static uint8_t g_amg8833_addr[AMG8833_SENSOR_COUNT] = {
    AMG8833_ADDR_DEFAULT,
    AMG8833_ADDR_DEFAULT,
    AMG8833_ADDR_DEFAULT
};

static const AMG8833_Config_t g_amg8833_cfg[AMG8833_SENSOR_COUNT] = {
    {"CENTER", AMG8833_CENTER_IIC_BASEADDR, 1U},
    {"LEFT",   AMG8833_LEFT_IIC_BASEADDR,   0U},
    {"RIGHT",  AMG8833_RIGHT_IIC_BASEADDR,  2U}
};

static int32_t g_mmc_baseline_abs_sum_uT_x100 = 0;
static bool g_mmc_baseline_valid = false;

static uint32_t g_elapsed_ms = 0;

/* ============================================================================
 * Utility
 * ========================================================================== */

static void delay_ms(uint32_t ms)
{
    usleep(ms * 1000U);
}

static int32_t abs32(int32_t v)
{
    return (v < 0) ? -v : v;
}

static void print_x100(int32_t value_x100)
{
    if (value_x100 < 0) {
        xil_printf("-");
        value_x100 = -value_x100;
    }

    xil_printf("%d.%02d",
               (int)(value_x100 / 100),
               (int)(value_x100 % 100));
}

static int32_t parse_decimal_x100(const char *s)
{
    if (s == NULL) {
        return 0;
    }

    int sign = 1;

    if (*s == '-') {
        sign = -1;
        s++;
    }

    int32_t whole = 0;

    while (*s >= '0' && *s <= '9') {
        whole = whole * 10 + (*s - '0');
        s++;
    }

    int32_t frac = 0;
    int32_t frac_digits = 0;

    if (*s == '.') {
        s++;

        while (*s >= '0' && *s <= '9' && frac_digits < 2) {
            frac = frac * 10 + (*s - '0');
            frac_digits++;
            s++;
        }
    }

    while (frac_digits < 2) {
        frac *= 10;
        frac_digits++;
    }

    return sign * (whole * 100 + frac);
}

static int split_csv_preserve_empty(char *s, char *fields[], int max_fields)
{
    int count = 0;

    if (s == NULL || fields == NULL || max_fields <= 0) {
        return 0;
    }

    fields[count++] = s;

    for (char *p = s; *p != '\0'; p++) {
        if (*p == ',') {
            *p = '\0';

            if (count < max_fields) {
                fields[count++] = p + 1;
            } else {
                break;
            }
        }
    }

    return count;
}

/* ============================================================================
 * PC UART command input
 * ========================================================================== */

static bool pc_uart_get_char(uint8_t *ch)
{
#if ENABLE_RUNTIME_MODE_SWITCH
    if (PS_UART_BASEADDR == 0U || ch == NULL) {
        return false;
    }

    if (XUartPs_IsReceiveData(PS_UART_BASEADDR)) {
        *ch = (uint8_t)XUartPs_ReadReg(PS_UART_BASEADDR, XUARTPS_FIFO_OFFSET);
        return true;
    }
#endif

    return false;
}

static const char *mode_name(AppMode_t mode)
{
    switch (mode) {
    case APP_MODE_C4001_CHECK:
        return "C4001_CHECK";
    case APP_MODE_AMG8833_CHECK:
        return "AMG8833_3ARRAY_CHECK";
    case APP_MODE_MMC5603_CHECK:
        return "MMC5603_CHECK";
    case APP_MODE_INTEGRATED:
        return "INTEGRATED_DETECTION";
    default:
        return "UNKNOWN";
    }
}

static void print_help(void)
{
    xil_printf("\r\n");
    xil_printf("============================================\r\n");
    xil_printf(" Runtime command help\r\n");
    xil_printf("============================================\r\n");
    xil_printf("  1 : C4001 check mode\r\n");
    xil_printf("  2 : AMG8833 3-array check mode\r\n");
    xil_printf("  3 : MMC5603 check mode\r\n");
    xil_printf("  4 : Integrated detection mode\r\n");
    xil_printf("  b : Recalibrate MMC5603 baseline\r\n");
    xil_printf("  h : Help\r\n");
    xil_printf("Current mode: %s\r\n", mode_name(g_mode));
    xil_printf("============================================\r\n\r\n");
}

/* ============================================================================
 * I2C low-level helpers
 * ========================================================================== */

static int i2c_write_reg8(UINTPTR base_addr,
                          uint8_t dev_addr,
                          uint8_t reg,
                          uint8_t value)
{
    uint8_t buf[2];

    buf[0] = reg;
    buf[1] = value;

    int sent = XIic_Send(base_addr, dev_addr, buf, 2, XIIC_STOP);

    return (sent == 2) ? XST_SUCCESS : XST_FAILURE;
}

static int i2c_read_reg(UINTPTR base_addr,
                        uint8_t dev_addr,
                        uint8_t reg,
                        uint8_t *data,
                        int len)
{
    if (data == NULL || len <= 0) {
        return XST_FAILURE;
    }

    int sent = XIic_Send(base_addr, dev_addr, &reg, 1, XIIC_REPEATED_START);

    if (sent != 1) {
        return XST_FAILURE;
    }

    int received = XIic_Recv(base_addr, dev_addr, data, len, XIIC_STOP);

    return (received == len) ? XST_SUCCESS : XST_FAILURE;
}

static bool i2c_probe(UINTPTR base_addr, uint8_t dev_addr)
{
    uint8_t dummy_reg = 0x00U;
    int sent = XIic_Send(base_addr, dev_addr, &dummy_reg, 1, XIIC_STOP);

    return (sent == 1);
}

/* ============================================================================
 * C4001
 * ========================================================================== */

static int c4001_uart_init(void)
{
    int status;

    status = XUartLite_Initialize(&UartC4001, C4001_UART_DEVICE_ID);

    if (status != XST_SUCCESS) {
        xil_printf("[ERR] C4001 XUartLite_Initialize failed\r\n");
        return XST_FAILURE;
    }

    status = XUartLite_SelfTest(&UartC4001);

    if (status != XST_SUCCESS) {
        xil_printf("[ERR] C4001 XUartLite_SelfTest failed\r\n");
        return XST_FAILURE;
    }

    XUartLite_ResetFifos(&UartC4001);

    xil_printf("[OK] C4001 UARTLite init done\r\n");
    return XST_SUCCESS;
}

static int c4001_uart_send_bytes(const uint8_t *data, int len)
{
    int total_sent = 0;

    while (total_sent < len) {
        int sent = XUartLite_Send(&UartC4001,
                                  (u8 *)&data[total_sent],
                                  len - total_sent);

        if (sent > 0) {
            total_sent += sent;
        }
    }

    while (XUartLite_IsSending(&UartC4001)) {
        /* wait */
    }

    return total_sent;
}

static int c4001_uart_send_string(const char *s)
{
    return c4001_uart_send_bytes((const uint8_t *)s, (int)strlen(s));
}

static int c4001_uart_recv_byte(uint8_t *ch)
{
    return XUartLite_Recv(&UartC4001, ch, 1);
}

static void c4001_uart_drain_rx(uint32_t drain_ms)
{
    uint8_t ch;

    for (uint32_t t = 0; t < drain_ms; t++) {
        while (c4001_uart_recv_byte(&ch) == 1) {
            /* discard */
        }

        delay_ms(1);
    }
}

static int c4001_read_to_buffer(char *buf, int buf_size, uint32_t timeout_ms)
{
    uint32_t waited = 0;
    int len = 0;

    if (buf == NULL || buf_size <= 0) {
        return 0;
    }

    memset(buf, 0, buf_size);

    while (waited < timeout_ms) {
        uint8_t ch;

        while (c4001_uart_recv_byte(&ch) == 1) {
            if (len < buf_size - 1) {
                buf[len++] = (char)ch;
                buf[len] = '\0';
            }

            if (ch == '\n' || ch == '\r') {
                return len;
            }
        }

        delay_ms(1);
        waited++;
    }

    return len;
}

static bool c4001_send_cmd_wait_contains(const char *cmd,
                                         const char *expected,
                                         uint32_t timeout_ms)
{
    char resp[256];

    xil_printf("[C4001 CMD] %s\r\n", cmd);

    c4001_uart_drain_rx(20);
    c4001_uart_send_string(cmd);

    int len = c4001_read_to_buffer(resp, sizeof(resp), timeout_ms);

    if (len > 0) {
        xil_printf("[C4001 RESP] %s\r\n", resp);
    } else {
        xil_printf("[C4001 RESP] timeout\r\n");
    }

    if (expected == NULL) {
        return len > 0;
    }

    return (strstr(resp, expected) != NULL);
}

static void c4001_send_cmd_only(const char *cmd, uint32_t delay_after_ms)
{
    xil_printf("[C4001 CMD] %s\r\n", cmd);
    c4001_uart_send_string(cmd);
    delay_ms(delay_after_ms);
}

static void c4001_config_speed_mode(void)
{
    xil_printf("[C4001] configuration start\r\n");

    bool stop_ok = false;

    for (int i = 0; i < 3; i++) {
        if (c4001_send_cmd_wait_contains(C4001_CMD_SENSOR_STOP,
                                         "sensorStop",
                                         1500)) {
            stop_ok = true;
            break;
        }

        delay_ms(300);
    }

    if (stop_ok) {
        xil_printf("[OK] C4001 stop response detected\r\n");
    } else {
        xil_printf("[WARN] C4001 stop response not detected. Continue anyway.\r\n");
    }

    c4001_send_cmd_only(C4001_CMD_SPEED_MODE, 100);

#if C4001_APPLY_OPTIONAL_CONFIG
    //c4001_send_cmd_only(C4001_CMD_SET_RANGE_1P2_12M, 100);
    c4001_send_cmd_only(C4001_CMD_SET_RANGE_2P0_12M, 100);//TEST 260615
    c4001_send_cmd_only(C4001_CMD_SET_THR_FACTOR_10, 100);
    c4001_send_cmd_only(C4001_CMD_MICRO_MOTION_ON, 100);
#endif

    c4001_send_cmd_only(C4001_CMD_SAVE_CONFIG, 800);
    c4001_send_cmd_only(C4001_CMD_SENSOR_START, 300);

    c4001_uart_drain_rx(100);

    xil_printf("[OK] C4001 configuration done\r\n");
}

static bool c4001_is_reasonable_value(const C4001_Data_t *d)
{
    if (d == NULL || !d->valid) {
        return false;
    }

    if (d->range_m_x100 < 0 || d->range_m_x100 > C4001_MAX_RANGE_M_X100) {
        return false;
    }

    if (d->speed_mps_x100 > C4001_MAX_ABS_SPEED_X100 ||
        d->speed_mps_x100 < -C4001_MAX_ABS_SPEED_X100) {
        return false;
    }

    return true;
}

static bool c4001_parse_dfdmd(char *frame, C4001_Data_t *out)
{
    char *fields[10] = {0};

    if (frame == NULL || out == NULL) {
        return false;
    }

    for (char *p = frame; *p != '\0'; p++) {
        if (*p == '*' || *p == '\r' || *p == '\n') {
            *p = '\0';
            break;
        }
    }

    int count = split_csv_preserve_empty(frame, fields, 10);

    if (count < 6 || strcmp(fields[0], "$DFDMD") != 0) {
        g_c4001_rejected_frames++;
        return false;
    }

    memset(out, 0, sizeof(*out));

    out->valid = true;
    out->target_num = (uint8_t)atoi(fields[1]);
    out->present = (out->target_num > 0);

    if (fields[3] != NULL && fields[3][0] != '\0') {
        out->range_m_x100 = parse_decimal_x100(fields[3]);
    }

    if (fields[4] != NULL && fields[4][0] != '\0') {
        out->speed_mps_x100 = parse_decimal_x100(fields[4]);
    }

    if (fields[5] != NULL && fields[5][0] != '\0') {
        out->energy = (uint32_t)atoi(fields[5]);
    }

    if (!c4001_is_reasonable_value(out)) {
        g_c4001_rejected_frames++;
        return false;
    }

    return true;
}

static bool c4001_parse_dfhpd(char *frame, C4001_Data_t *out)
{
    char *fields[5] = {0};

    if (frame == NULL || out == NULL) {
        return false;
    }

    for (char *p = frame; *p != '\0'; p++) {
        if (*p == '*' || *p == '\r' || *p == '\n') {
            *p = '\0';
            break;
        }
    }

    int count = split_csv_preserve_empty(frame, fields, 5);

    if (count < 2 || strcmp(fields[0], "$DFHPD") != 0) {
        g_c4001_rejected_frames++;
        return false;
    }

    memset(out, 0, sizeof(*out));

    out->valid = true;
    out->present = (atoi(fields[1]) != 0);
    out->target_num = out->present ? 1 : 0;

    return true;
}

static bool c4001_parse_frame(const char *raw, C4001_Data_t *out)
{
    char work[C4001_FRAME_BUF_SIZE];

    if (raw == NULL || out == NULL) {
        return false;
    }

    memset(work, 0, sizeof(work));
    strncpy(work, raw, sizeof(work) - 1);

    char *start = strchr(work, '$');

    if (start == NULL) {
        g_c4001_rejected_frames++;
        return false;
    }

    if (strncmp(start, "$DFDMD", 6) == 0) {
        bool ok = c4001_parse_dfdmd(start, out);

        if (ok) {
            strncpy(out->raw_frame, raw, sizeof(out->raw_frame) - 1);
        }

        return ok;
    }

    if (strncmp(start, "$DFHPD", 6) == 0) {
        bool ok = c4001_parse_dfhpd(start, out);

        if (ok) {
            strncpy(out->raw_frame, raw, sizeof(out->raw_frame) - 1);
        }

        return ok;
    }

    g_c4001_rejected_frames++;
    return false;
}

static bool c4001_poll_frame(C4001_Data_t *out)
{
    static char frame[C4001_FRAME_BUF_SIZE];
    static int idx = 0;
    static bool in_frame = false;

    uint8_t ch;
    bool parsed = false;

    while (c4001_uart_recv_byte(&ch) == 1) {
        if (ch == '$') {
            memset(frame, 0, sizeof(frame));
            idx = 0;
            in_frame = true;
        }

        if (!in_frame) {
            continue;
        }

        if (idx < C4001_FRAME_BUF_SIZE - 1) {
            frame[idx++] = (char)ch;
            frame[idx] = '\0';
        } else {
            idx = 0;
            in_frame = false;
            memset(frame, 0, sizeof(frame));
            g_c4001_rejected_frames++;
            continue;
        }

        if (ch == '\n' || ch == '\r' || ch == '*') {
            if (c4001_parse_frame(frame, out)) {
                parsed = true;
                g_c4001_valid_frames++;
            }

            idx = 0;
            in_frame = false;
            memset(frame, 0, sizeof(frame));
            break;
        }
    }

    return parsed;
}

static void c4001_poll_update(void)
{
    C4001_Data_t data;

    while (c4001_poll_frame(&data)) {
        g_c4001 = data;
        g_c4001_have_frame = true;
    }
}

static void c4001_print_check(void)
{
    xil_printf("[C4001] frames=%u, rejected=%u, ",
               (unsigned int)g_c4001_valid_frames,
               (unsigned int)g_c4001_rejected_frames);

    if (!g_c4001_have_frame || !g_c4001.valid) {
        xil_printf("waiting frame\r\n");
        return;
    }

    xil_printf("target_num=%d, present=%d, range=",
               g_c4001.target_num,
               g_c4001.present ? 1 : 0);

    print_x100(g_c4001.range_m_x100);

    xil_printf(" m, speed=");
    print_x100(g_c4001.speed_mps_x100);

    xil_printf(" m/s, energy=%u\r\n", (unsigned int)g_c4001.energy);

#if C4001_PRINT_RAW_FRAME
    xil_printf("        raw: %s\r\n", g_c4001.raw_frame);
#endif
}

/* ============================================================================
 * AMG8833
 * ========================================================================== */

static int16_t amg8833_decode_pixel_x100(uint8_t lo, uint8_t hi)
{
    uint16_t raw = ((uint16_t)hi << 8) | lo;
    raw &= 0x0FFFU;

    int16_t signed_raw;

    if (raw & 0x0800U) {
        signed_raw = (int16_t)(raw | 0xF000U);
    } else {
        signed_raw = (int16_t)raw;
    }

    return (int16_t)(signed_raw * 25);
}

static int16_t amg8833_decode_thermistor_x100(uint8_t lo, uint8_t hi)
{
    uint16_t raw = ((uint16_t)hi << 8) | lo;
    raw &= 0x0FFFU;

    int sign = (raw & 0x0800U) ? -1 : 1;
    int16_t magnitude = (int16_t)(raw & 0x07FFU);

    return (int16_t)(sign * ((magnitude * 625) / 100));
}

static const char *amg8833_sensor_name(uint8_t sensor_idx)
{
    if (sensor_idx >= AMG8833_SENSOR_COUNT) {
        return "UNKNOWN";
    }

    return g_amg8833_cfg[sensor_idx].name;
}

static uint8_t amg8833_global_hot_x(uint8_t sensor_idx, uint8_t hot_x)
{
    if (sensor_idx >= AMG8833_SENSOR_COUNT) {
        return hot_x;
    }

    return (uint8_t)(g_amg8833_cfg[sensor_idx].panel_order *
                     IR_ARRAY_PANEL_WIDTH +
                     hot_x);
}

static int amg8833_find_address(uint8_t sensor_idx)
{
    if (sensor_idx >= AMG8833_SENSOR_COUNT) {
        return XST_FAILURE;
    }

    UINTPTR base_addr = g_amg8833_cfg[sensor_idx].base_addr;
    const char *name = amg8833_sensor_name(sensor_idx);

    if (i2c_probe(base_addr, AMG8833_ADDR_DEFAULT)) {
        g_amg8833_addr[sensor_idx] = AMG8833_ADDR_DEFAULT;
        xil_printf("[AMG8833-%s] detected at 0x%02X\r\n",
                   name,
                   g_amg8833_addr[sensor_idx]);
        return XST_SUCCESS;
    }

    if (i2c_probe(base_addr, AMG8833_ADDR_ALT)) {
        g_amg8833_addr[sensor_idx] = AMG8833_ADDR_ALT;
        xil_printf("[AMG8833-%s] detected at 0x%02X\r\n",
                   name,
                   g_amg8833_addr[sensor_idx]);
        return XST_SUCCESS;
    }

    xil_printf("[ERR] AMG8833-%s not found at 0x69 or 0x68\r\n", name);
    return XST_FAILURE;
}

static int amg8833_init(uint8_t sensor_idx)
{
    if (sensor_idx >= AMG8833_SENSOR_COUNT) {
        return XST_FAILURE;
    }

    UINTPTR base_addr = g_amg8833_cfg[sensor_idx].base_addr;
    const char *name = amg8833_sensor_name(sensor_idx);

    if (amg8833_find_address(sensor_idx) != XST_SUCCESS) {
        return XST_FAILURE;
    }

    if (i2c_write_reg8(base_addr,
                       g_amg8833_addr[sensor_idx],
                       AMG8833_REG_PCTL,
                       AMG8833_NORMAL_MODE) != XST_SUCCESS) {
        return XST_FAILURE;
    }

    delay_ms(10);

    if (i2c_write_reg8(base_addr,
                       g_amg8833_addr[sensor_idx],
                       AMG8833_REG_RST,
                       AMG8833_INITIAL_RESET) != XST_SUCCESS) {
        return XST_FAILURE;
    }

    delay_ms(100);

    i2c_write_reg8(base_addr,
                   g_amg8833_addr[sensor_idx],
                   AMG8833_REG_INTC,
                   AMG8833_INT_DISABLED);

    if (i2c_write_reg8(base_addr,
                       g_amg8833_addr[sensor_idx],
                       AMG8833_REG_FPSC,
                       AMG8833_FPS_10) != XST_SUCCESS) {
        return XST_FAILURE;
    }

    delay_ms(100);

    xil_printf("[OK] AMG8833-%s init done\r\n", name);
    return XST_SUCCESS;
}

static int amg8833_read_thermistor(uint8_t sensor_idx,
                                   int16_t *thermistor_c_x100)
{
    uint8_t raw[2];

    if (sensor_idx >= AMG8833_SENSOR_COUNT || thermistor_c_x100 == NULL) {
        return XST_FAILURE;
    }

    if (i2c_read_reg(g_amg8833_cfg[sensor_idx].base_addr,
                     g_amg8833_addr[sensor_idx],
                     AMG8833_REG_TTHL,
                     raw,
                     2) != XST_SUCCESS) {
        return XST_FAILURE;
    }

    *thermistor_c_x100 = amg8833_decode_thermistor_x100(raw[0], raw[1]);
    return XST_SUCCESS;
}

static int amg8833_read_pixels(uint8_t sensor_idx, AMG8833_Data_t *out)
{
    uint8_t raw[128];

    if (sensor_idx >= AMG8833_SENSOR_COUNT || out == NULL) {
        return XST_FAILURE;
    }

    memset(out, 0, sizeof(*out));

    if (amg8833_read_thermistor(sensor_idx,
                                &out->thermistor_c_x100) != XST_SUCCESS) {
        out->valid = false;
        return XST_FAILURE;
    }

    if (i2c_read_reg(g_amg8833_cfg[sensor_idx].base_addr,
                     g_amg8833_addr[sensor_idx],
                     AMG8833_REG_PIXEL_BASE,
                     raw,
                     128) != XST_SUCCESS) {
        out->valid = false;
        return XST_FAILURE;
    }

    int32_t sum = 0;
    int16_t min_v = 32767;
    int16_t max_v = -32768;
    uint8_t max_idx = 0;

    for (int i = 0; i < 64; i++) {
        int16_t t = amg8833_decode_pixel_x100(raw[i * 2], raw[i * 2 + 1]);

        out->pixel_c_x100[i] = t;
        sum += t;

        if (t < min_v) {
            min_v = t;
        }

        if (t > max_v) {
            max_v = t;
            max_idx = (uint8_t)i;
        }
    }

    out->avg_c_x100 = (int16_t)(sum / 64);
    out->min_c_x100 = min_v;
    out->max_c_x100 = max_v;
    out->delta_c_x100 = max_v - out->avg_c_x100;

    out->hot_x = (uint8_t)(max_idx % IR_ARRAY_PANEL_WIDTH);
    out->hot_y = (uint8_t)(max_idx / IR_ARRAY_PANEL_WIDTH);

    out->detected = (out->delta_c_x100 >= AMG8833_DETECT_DELTA_C_X100);
    out->valid = true;

    return XST_SUCCESS;
}

static const char *ir_array_direction_from_delta(int16_t dx, int16_t dy)
{
    int32_t abs_dx = abs32(dx);
    int32_t abs_dy = abs32(dy);

    if (abs_dx == 0 && abs_dy == 0) {
        return "STATIONARY";
    }

    if (abs_dx >= abs_dy) {
        return (dx > 0) ? "LEFT_TO_RIGHT" : "RIGHT_TO_LEFT";
    }

    return (dy > 0) ? "TOP_TO_BOTTOM" : "BOTTOM_TO_TOP";
}

static void ir_array_update(void)
{
    bool prev_valid = g_ir_array.hot_detected;
    uint8_t prev_x = g_ir_array.global_x;
    uint8_t prev_y = g_ir_array.global_y;

    IR_Array_t next;
    memset(&next, 0, sizeof(next));
    next.direction = "NO_HOTSPOT";
    next.last_update_ms = g_elapsed_ms;

    bool best_valid = false;
    uint8_t best_sensor = 0;

    for (uint8_t i = 0; i < AMG8833_SENSOR_COUNT; i++) {
        const AMG8833_Data_t *d = &g_amg8833[i];

        if (d->valid) {
            next.valid = true;
        }

        if (!d->valid || !d->detected) {
            continue;
        }

        next.active_count++;

        if (!best_valid ||
            d->delta_c_x100 > g_amg8833[best_sensor].delta_c_x100 ||
            (d->delta_c_x100 == g_amg8833[best_sensor].delta_c_x100 &&
             d->max_c_x100 > g_amg8833[best_sensor].max_c_x100)) {
            best_valid = true;
            best_sensor = i;
        }
    }

    if (best_valid) {
        const AMG8833_Data_t *best = &g_amg8833[best_sensor];

        next.hot_detected = true;
        next.hot_sensor = best_sensor;
        next.hot_x = best->hot_x;
        next.hot_y = best->hot_y;
        next.global_x = amg8833_global_hot_x(best_sensor, best->hot_x);
        next.global_y = best->hot_y;
        next.max_c_x100 = best->max_c_x100;
        next.delta_c_x100 = best->delta_c_x100;
        next.avg_c_x100 = best->avg_c_x100;

        if (prev_valid) {
            next.dx = (int16_t)((int32_t)next.global_x - (int32_t)prev_x);
            next.dy = (int16_t)((int32_t)next.global_y - (int32_t)prev_y);

            if ((abs32(next.dx) + abs32(next.dy)) >= IR_MOVING_MIN_STEP_PIXELS) {
                next.moving = true;
                next.direction = ir_array_direction_from_delta(next.dx, next.dy);
            } else {
                next.moving = false;
                next.direction = "STATIONARY";
            }
        } else {
            next.direction = "NEW_HOTSPOT";
        }

        next.prev_valid = true;
        next.prev_global_x = next.global_x;
        next.prev_global_y = next.global_y;
    }

    g_ir_array = next;
}

static uint32_t amg8833_read_all_update(void)
{
    uint32_t ok_count = 0;

    for (uint8_t i = 0; i < AMG8833_SENSOR_COUNT; i++) {
        if (!g_amg8833_sensor_ready[i]) {
            g_amg8833[i].valid = false;
            continue;
        }

        if (amg8833_read_pixels(i, &g_amg8833[i]) == XST_SUCCESS &&
            g_amg8833[i].valid) {
            ok_count++;
        } else {
            g_amg8833[i].valid = false;
        }

        if (g_c4001_ready) {
            c4001_poll_update();
        }
    }

    ir_array_update();
    return ok_count;
}

static void amg8833_print_summary(uint8_t sensor_idx, const AMG8833_Data_t *d)
{
    const char *name = amg8833_sensor_name(sensor_idx);

    if (d == NULL || !d->valid) {
        xil_printf("[AMG8833-%s] invalid\r\n", name);
        return;
    }

    xil_printf("[AMG8833-%s] thermistor=", name);
    print_x100(d->thermistor_c_x100);

    xil_printf(" C, avg=");
    print_x100(d->avg_c_x100);

    xil_printf(" C, min=");
    print_x100(d->min_c_x100);

    xil_printf(" C, max=");
    print_x100(d->max_c_x100);

    xil_printf(" C, delta=");
    print_x100(d->delta_c_x100);

    xil_printf(" C, hot=(%d,%d), global=(%d,%d), detected=%d\r\n",
               d->hot_x,
               d->hot_y,
               amg8833_global_hot_x(sensor_idx, d->hot_x),
               d->hot_y,
               d->detected ? 1 : 0);
}

static void ir_array_print_summary(void)
{
    xil_printf("[IR_ARRAY] valid=%d, active=%d, hot=%d, moving=%d, dir=%s, ",
               g_ir_array.valid ? 1 : 0,
               g_ir_array.active_count,
               g_ir_array.hot_detected ? 1 : 0,
               g_ir_array.moving ? 1 : 0,
               g_ir_array.direction);

    xil_printf("best=%s, global=(%d,%d), dxy=(%d,%d), max=",
               g_ir_array.hot_detected ?
                   amg8833_sensor_name(g_ir_array.hot_sensor) : "NONE",
               g_ir_array.global_x,
               g_ir_array.global_y,
               g_ir_array.dx,
               g_ir_array.dy);
    print_x100(g_ir_array.max_c_x100);

    xil_printf(" C, delta=");
    print_x100(g_ir_array.delta_c_x100);

    xil_printf(" C\r\n");
}

static void amg8833_print_grid(uint8_t sensor_idx, const AMG8833_Data_t *d)
{
    if (d == NULL || !d->valid) {
        return;
    }

    xil_printf("  AMG8833-%s 8x8 pixel temperature grid [C]\r\n",
               amg8833_sensor_name(sensor_idx));

    for (int y = 0; y < 8; y++) {
        xil_printf("  ");

        for (int x = 0; x < 8; x++) {
            int idx = y * 8 + x;
            print_x100(d->pixel_c_x100[idx]);

            if (x < 7) {
                xil_printf(", ");
            }
        }

        xil_printf("\r\n");
    }
}

/* ============================================================================
 * MMC5603
 * ========================================================================== */

static int mmc5603_read_product_id(uint8_t *id)
{
    if (id == NULL) {
        return XST_FAILURE;
    }

    return i2c_read_reg(MMC5603_IIC_BASEADDR,
                        MMC5603_ADDR,
                        MMC5603_REG_PRODUCT_ID,
                        id,
                        1);
}

static int mmc5603_set_reset_pulse(void)
{
    if (i2c_write_reg8(MMC5603_IIC_BASEADDR,
                       MMC5603_ADDR,
                       MMC5603_REG_CTRL0,
                       MMC5603_CTRL0_SET) != XST_SUCCESS) {
        return XST_FAILURE;
    }

    delay_ms(2);

    if (i2c_write_reg8(MMC5603_IIC_BASEADDR,
                       MMC5603_ADDR,
                       MMC5603_REG_CTRL0,
                       MMC5603_CTRL0_RESET) != XST_SUCCESS) {
        return XST_FAILURE;
    }

    delay_ms(2);

    return XST_SUCCESS;
}

static int mmc5603_init(void)
{
    uint8_t id = 0;

    if (!i2c_probe(MMC5603_IIC_BASEADDR, MMC5603_ADDR)) {
        xil_printf("[ERR] MMC5603 not found at 0x%02X\r\n", MMC5603_ADDR);
        return XST_FAILURE;
    }

    if (mmc5603_read_product_id(&id) != XST_SUCCESS) {
        xil_printf("[ERR] MMC5603 PRODUCT_ID read failed\r\n");
        return XST_FAILURE;
    }

    xil_printf("[MMC5603] PRODUCT_ID = 0x%02X\r\n", id);

    if (id != MMC5603_CHIP_ID && id != 0x00U) {
        xil_printf("[WARN] Unexpected MMC5603 PRODUCT_ID\r\n");
    }

    if (i2c_write_reg8(MMC5603_IIC_BASEADDR,
                       MMC5603_ADDR,
                       MMC5603_REG_CTRL1,
                       MMC5603_CTRL1_SW_RESET) != XST_SUCCESS) {
        xil_printf("[ERR] MMC5603 software reset failed\r\n");
        return XST_FAILURE;
    }

    delay_ms(100);

    if (mmc5603_set_reset_pulse() != XST_SUCCESS) {
        xil_printf("[ERR] MMC5603 SET/RESET pulse failed\r\n");
        return XST_FAILURE;
    }

    delay_ms(20);

    if (i2c_write_reg8(MMC5603_IIC_BASEADDR,
                       MMC5603_ADDR,
                       MMC5603_REG_CTRL2,
                       0x00U) != XST_SUCCESS) {
        xil_printf("[ERR] MMC5603 CTRL2 write failed\r\n");
        return XST_FAILURE;
    }

    xil_printf("[OK] MMC5603 init done\r\n");
    return XST_SUCCESS;
}

static int mmc5603_read_temperature(int16_t *temp_c_x100)
{
    uint8_t raw = 0;

    if (temp_c_x100 == NULL) {
        return XST_FAILURE;
    }

    if (i2c_write_reg8(MMC5603_IIC_BASEADDR,
                       MMC5603_ADDR,
                       MMC5603_REG_CTRL0,
                       MMC5603_CTRL0_TAKE_MEAS_T) != XST_SUCCESS) {
        return XST_FAILURE;
    }

    delay_ms(20);

    if (i2c_read_reg(MMC5603_IIC_BASEADDR,
                     MMC5603_ADDR,
                     MMC5603_REG_TEMP,
                     &raw,
                     1) != XST_SUCCESS) {
        return XST_FAILURE;
    }

    *temp_c_x100 = (int16_t)((int32_t)raw * 80 - 7500);
    return XST_SUCCESS;
}

static int mmc5603_read_mag(MMC5603_Data_t *out)
{
    uint8_t status = 0;
    uint8_t buf[9];

    if (out == NULL) {
        return XST_FAILURE;
    }

    memset(out, 0, sizeof(*out));
    memset(buf, 0, sizeof(buf));

    if (i2c_write_reg8(MMC5603_IIC_BASEADDR,
                       MMC5603_ADDR,
                       MMC5603_REG_CTRL0,
                       MMC5603_CTRL0_TAKE_MEAS_M) != XST_SUCCESS) {
        out->valid = false;
        return XST_FAILURE;
    }

    delay_ms(20);

    i2c_read_reg(MMC5603_IIC_BASEADDR,
                 MMC5603_ADDR,
                 MMC5603_REG_STATUS,
                 &status,
                 1);

    if (i2c_read_reg(MMC5603_IIC_BASEADDR,
                     MMC5603_ADDR,
                     MMC5603_REG_XOUT0,
                     buf,
                     9) != XST_SUCCESS) {
        out->valid = false;
        return XST_FAILURE;
    }

    bool all_zero = true;

    for (int i = 0; i < 9; i++) {
        if (buf[i] != 0x00U) {
            all_zero = false;
            break;
        }
    }

    if (all_zero) {
        out->valid = false;
        return XST_FAILURE;
    }

    int32_t x_raw = ((uint32_t)buf[0] << 12) |
                    ((uint32_t)buf[1] << 4) |
                    ((uint32_t)buf[6] >> 4);

    int32_t y_raw = ((uint32_t)buf[2] << 12) |
                    ((uint32_t)buf[3] << 4) |
                    ((uint32_t)buf[7] >> 4);

    int32_t z_raw = ((uint32_t)buf[4] << 12) |
                    ((uint32_t)buf[5] << 4) |
                    ((uint32_t)buf[8] >> 4);

    x_raw -= (1L << 19);
    y_raw -= (1L << 19);
    z_raw -= (1L << 19);

    out->raw_x = x_raw;
    out->raw_y = y_raw;
    out->raw_z = z_raw;

    out->x_uT_x100 = (x_raw * 625L) / 1000L;
    out->y_uT_x100 = (y_raw * 625L) / 1000L;
    out->z_uT_x100 = (z_raw * 625L) / 1000L;

    out->abs_sum_uT_x100 = abs32(out->x_uT_x100) +
                           abs32(out->y_uT_x100) +
                           abs32(out->z_uT_x100);

    if (g_mmc_baseline_valid) {
        out->delta_uT_x100 =
            abs32(out->abs_sum_uT_x100 - g_mmc_baseline_abs_sum_uT_x100);
        out->anomaly =
            (out->delta_uT_x100 >= MMC5603_DELTA_THR_UT_X100);
    } else {
        out->delta_uT_x100 = 0;
        out->anomaly = false;
    }

    if (mmc5603_read_temperature(&out->temp_c_x100) != XST_SUCCESS) {
        out->temp_c_x100 = 0;
    }

    out->valid = true;
    return XST_SUCCESS;
}

static int mmc5603_calibrate_baseline(void)
{
    MMC5603_Data_t data;
    int64_t sum = 0;
    uint32_t count = 0;

    xil_printf("[MMC5603] Baseline calibration start. Keep sensor still.\r\n");

    for (uint32_t i = 0; i < MMC5603_BASELINE_SAMPLES; i++) {
        if (g_c4001_ready) {
            c4001_poll_update();
        }

        if (mmc5603_read_mag(&data) == XST_SUCCESS && data.valid) {
            sum += data.abs_sum_uT_x100;
            count++;
        }

        if (g_c4001_ready) {
            c4001_poll_update();
        }

        delay_ms(50);
    }

    if (count == 0) {
        xil_printf("[ERR] MMC5603 baseline calibration failed\r\n");
        return XST_FAILURE;
    }

    g_mmc_baseline_abs_sum_uT_x100 = (int32_t)(sum / count);
    g_mmc_baseline_valid = true;

    xil_printf("[OK] MMC5603 baseline abs_sum = ");
    print_x100(g_mmc_baseline_abs_sum_uT_x100);
    xil_printf(" uT\r\n");

    return XST_SUCCESS;
}

static void mmc5603_print_check(void)
{
    const MMC5603_Data_t *d = &g_mmc5603;

    if (!d->valid) {
        xil_printf("[MMC5603] invalid\r\n");
        return;
    }

    xil_printf("[MMC5603] X=");
    print_x100(d->x_uT_x100);

    xil_printf(" uT, Y=");
    print_x100(d->y_uT_x100);

    xil_printf(" uT, Z=");
    print_x100(d->z_uT_x100);

    xil_printf(" uT, abs_sum=");
    print_x100(d->abs_sum_uT_x100);

    xil_printf(" uT, delta=");
    print_x100(d->delta_uT_x100);

    xil_printf(" uT, anomaly=%d, temp=",
               d->anomaly ? 1 : 0);

    print_x100(d->temp_c_x100);

    xil_printf(" C, raw=(%ld,%ld,%ld)\r\n",
               (long)d->raw_x,
               (long)d->raw_y,
               (long)d->raw_z);
}

/* ============================================================================
 * Fusion
 * ========================================================================== */

static FusionResult_t fusion_process(void)
{
    FusionResult_t r;

    bool mmw = g_c4001.valid && g_c4001.present;
    bool ir = g_ir_array.valid && g_ir_array.hot_detected;
    bool ir_moving = ir && g_ir_array.moving;
    bool mag = g_mmc5603.valid && g_mmc5603.anomaly;

    memset(&r, 0, sizeof(r));

    if (mmw && ir_moving && mag) {
        r.candidate = true;
        r.detected = true;
        r.confidence = 98;
        r.state = "CONFIRMED_MMW_MOVING_IR_MAG";
    } else if (mmw && ir_moving) {
        r.candidate = true;
        r.detected = true;
        r.confidence = 93;
        r.state = "CONFIRMED_MMW_MOVING_IR";
    } else if (ir_moving && mag) {
        r.candidate = true;
        r.detected = true;
        r.confidence = 75;
        r.state = "CONFIRMED_MOVING_IR_MAG";
    } else if (mmw && ir && mag) {
        r.candidate = true;
        r.detected = true;
        r.confidence = 95;
        r.state = "CONFIRMED_MMW_IR_MAG";
    } else if (mmw && ir) {
        r.candidate = true;
        r.detected = true;
        r.confidence = 90;
        r.state = "CONFIRMED_MMW_IR";
    } else if (mmw && mag) {
        r.candidate = true;
        r.detected = true;
        r.confidence = 85;
        r.state = "CONFIRMED_MMW_MAG";
    } else if (mmw) {
        r.candidate = true;
        r.detected = false;
        r.confidence = 70;
        r.state = "MMW_CANDIDATE";
    } else if (ir && mag) {
        r.candidate = true;
        r.detected = false;
        r.confidence = 60;
        r.state = "IR_MAG_LOCAL_CANDIDATE";
    } else if (ir_moving) {
        r.candidate = true;
        r.detected = false;
        r.confidence = 55;
        r.state = "MOVING_IR_ONLY";
    } else if (ir) {
        r.candidate = true;
        r.detected = false;
        r.confidence = 45;
        r.state = "IR_ONLY";
    } else if (mag) {
        r.candidate = true;
        r.detected = false;
        r.confidence = 30;
        r.state = "MAG_ONLY";
    } else {
        r.candidate = false;
        r.detected = false;
        r.confidence = 0;
        r.state = "IDLE";
    }

    return r;
}

static void print_integrated_report(void)
{
    FusionResult_t f = fusion_process();

    xil_printf("[INTEGRATED] STATE=%s, CAND=%d, DET=%d, CONF=%d, ",
               f.state,
               f.candidate ? 1 : 0,
               f.detected ? 1 : 0,
               f.confidence);

    xil_printf("MMW=%d, R=",
               (g_c4001.valid && g_c4001.present) ? 1 : 0);
    print_x100(g_c4001.range_m_x100);

    xil_printf("m, S=");
    print_x100(g_c4001.speed_mps_x100);

    xil_printf("m/s, E=%u, ",
               (unsigned int)g_c4001.energy);

    xil_printf("IR=%d, IR_MOV=%d, IR_DIR=%s, IR_ACTIVE=%d, IR_SENSOR=%s, IR_G=(%d,%d), IR_MAX=",
               (g_ir_array.valid && g_ir_array.hot_detected) ? 1 : 0,
               g_ir_array.moving ? 1 : 0,
               g_ir_array.direction,
               g_ir_array.active_count,
               g_ir_array.hot_detected ?
                   amg8833_sensor_name(g_ir_array.hot_sensor) : "NONE",
               g_ir_array.global_x,
               g_ir_array.global_y);
    print_x100(g_ir_array.max_c_x100);

    xil_printf("C, IR_D=");
    print_x100(g_ir_array.delta_c_x100);

    xil_printf("C, IR_DXY=(%d,%d), ",
               g_ir_array.dx,
               g_ir_array.dy);

    xil_printf("MAG=%d, MAG_D=",
               (g_mmc5603.valid && g_mmc5603.anomaly) ? 1 : 0);
    print_x100(g_mmc5603.delta_uT_x100);

    xil_printf("uT\r\n");
}

/* ============================================================================
 * Mode handling
 * ========================================================================== */

static void process_pc_command(void)
{
    uint8_t ch;

    while (pc_uart_get_char(&ch)) {
        if (ch == '\r' || ch == '\n' || ch == ' ') {
            continue;
        }

        if (ch == '1') {
            g_mode = APP_MODE_C4001_CHECK;
            xil_printf("\r\n[MODE] C4001_CHECK\r\n");
        } else if (ch == '2') {
            g_mode = APP_MODE_AMG8833_CHECK;
            xil_printf("\r\n[MODE] AMG8833_3ARRAY_CHECK\r\n");
        } else if (ch == '3') {
            g_mode = APP_MODE_MMC5603_CHECK;
            xil_printf("\r\n[MODE] MMC5603_CHECK\r\n");
        } else if (ch == '4') {
            g_mode = APP_MODE_INTEGRATED;
            xil_printf("\r\n[MODE] INTEGRATED_DETECTION\r\n");
        } else if (ch == 'b' || ch == 'B') {
            xil_printf("\r\n[CMD] Recalibrate MMC5603 baseline\r\n");

            if (g_mmc5603_ready) {
                mmc5603_calibrate_baseline();
            } else {
                xil_printf("[WARN] MMC5603 is not ready\r\n");
            }
        } else if (ch == 'h' || ch == 'H' || ch == '?') {
            print_help();
        } else {
            xil_printf("\r\n[WARN] Unknown command '%c'. Press h for help.\r\n", ch);
        }
    }
}

/* ============================================================================
 * Initialization
 * ========================================================================== */

static void app_init_all(void)
{
    xil_printf("\r\n");
    xil_printf("============================================\r\n");
    xil_printf(" Cora Z7-07S Sensor Integrated Firmware\r\n");
    xil_printf(" Vivado/Vitis 2022.2 / Bare-metal\r\n");
    xil_printf("============================================\r\n");
    xil_printf("Default mode : %s\r\n", mode_name(g_mode));
    xil_printf("Commands     : 1=C4001, 2=AMG8833x3, 3=MMC5603, 4=Integrated, b=baseline, h=help\r\n");
    xil_printf("============================================\r\n\r\n");

    memset(&g_c4001, 0, sizeof(g_c4001));
    memset(&g_amg8833, 0, sizeof(g_amg8833));
    memset(&g_ir_array, 0, sizeof(g_ir_array));
    g_ir_array.direction = "NO_HOTSPOT";
    memset(&g_mmc5603, 0, sizeof(g_mmc5603));

    if (c4001_uart_init() == XST_SUCCESS) {
        g_c4001_ready = true;
        c4001_config_speed_mode();
    } else {
        g_c4001_ready = false;
        xil_printf("[WARN] C4001 init failed\r\n");
    }

    g_amg8833_ready = false;

    for (uint8_t i = 0; i < AMG8833_SENSOR_COUNT; i++) {
        if (amg8833_init(i) == XST_SUCCESS) {
            g_amg8833_sensor_ready[i] = true;
            g_amg8833_ready = true;
        } else {
            g_amg8833_sensor_ready[i] = false;
            xil_printf("[WARN] AMG8833-%s init failed\r\n",
                       amg8833_sensor_name(i));
        }
    }

    if (mmc5603_init() == XST_SUCCESS) {
        g_mmc5603_ready = true;

        if (mmc5603_calibrate_baseline() != XST_SUCCESS) {
            xil_printf("[WARN] MMC5603 baseline not valid\r\n");
        }
    } else {
        g_mmc5603_ready = false;
        xil_printf("[WARN] MMC5603 init failed\r\n");
    }

    xil_printf("\r\n[READY] Current mode: %s\r\n", mode_name(g_mode));
    xil_printf("[READY] Press h for command help.\r\n\r\n");
}

/* ============================================================================
 * Main
 * ========================================================================== */

int main(void)
{
    uint32_t last_c4001_print_ms = 0;
    uint32_t last_amg_print_ms = 0;
    uint32_t last_mmc_print_ms = 0;
    uint32_t last_integrated_report_ms = 0;
    uint32_t last_alive_ms = 0;

    app_init_all();

    while (1) {
        process_pc_command();

        /*
         * C4001 UART는 모든 모드에서 가능한 자주 polling합니다.
         * 이유:
         *  - C4001은 sensorStart 후 계속 UART frame을 출력할 수 있음
         *  - AXI UARTLite FIFO가 작기 때문에 장시간 방치하면 overflow 가능
         *  - 모드 전환 시 오래된 frame이 누적되는 것을 줄일 수 있음
         */
        if (g_c4001_ready) {
            c4001_poll_update();
        }

        if (g_mode == APP_MODE_C4001_CHECK) {
            if ((g_elapsed_ms - last_c4001_print_ms) >= C4001_PRINT_PERIOD_MS) {
                c4001_print_check();

                if (g_c4001_ready) {
                    c4001_poll_update();
                }

                last_c4001_print_ms = g_elapsed_ms;
            }
        }

        if (g_mode == APP_MODE_AMG8833_CHECK) {
            if ((g_elapsed_ms - last_amg_print_ms) >= AMG8833_PRINT_PERIOD_MS) {
                if (g_c4001_ready) {
                    c4001_poll_update();
                }

                if (g_amg8833_ready && amg8833_read_all_update() > 0U) {
                    for (uint8_t i = 0; i < AMG8833_SENSOR_COUNT; i++) {
                        if (g_amg8833_sensor_ready[i] && g_amg8833[i].valid) {
                            amg8833_print_summary(i, &g_amg8833[i]);
                        } else {
                            xil_printf("[AMG8833-%s] read failed or not ready\r\n",
                                       amg8833_sensor_name(i));
                        }
                    }

                    ir_array_print_summary();

#if AMG8833_PRINT_GRID_IN_CHECK
                    for (uint8_t i = 0; i < AMG8833_SENSOR_COUNT; i++) {
                        amg8833_print_grid(i, &g_amg8833[i]);
                    }
#endif
                } else {
                    xil_printf("[AMG8833] all sensors read failed or not ready\r\n");
                }

                if (g_c4001_ready) {
                    c4001_poll_update();
                }

                last_amg_print_ms = g_elapsed_ms;
            }
        }

        if (g_mode == APP_MODE_MMC5603_CHECK) {
            if ((g_elapsed_ms - last_mmc_print_ms) >= MMC5603_PRINT_PERIOD_MS) {
                if (g_c4001_ready) {
                    c4001_poll_update();
                }

                if (g_mmc5603_ready &&
                    mmc5603_read_mag(&g_mmc5603) == XST_SUCCESS &&
                    g_mmc5603.valid) {
                    mmc5603_print_check();
                } else {
                    xil_printf("[MMC5603] read failed or not ready\r\n");
                }

                if (g_c4001_ready) {
                    c4001_poll_update();
                }

                last_mmc_print_ms = g_elapsed_ms;
            }
        }

        if (g_mode == APP_MODE_INTEGRATED) {
            if ((g_elapsed_ms - last_integrated_report_ms) >= INTEGRATED_REPORT_MS) {

                /*
                 * I2C sensor read 전 C4001 UART FIFO를 먼저 비웁니다.
                 */
                if (g_c4001_ready) {
                    c4001_poll_update();
                }

                if (g_amg8833_ready) {
                    if (amg8833_read_all_update() == 0U) {
                        for (uint8_t i = 0; i < AMG8833_SENSOR_COUNT; i++) {
                            g_amg8833[i].valid = false;
                        }
                        ir_array_update();
                    }
                }

                /*
                 * AMG8833 read 후 다시 C4001 UART를 비웁니다.
                 */
                if (g_c4001_ready) {
                    c4001_poll_update();
                }

                if (g_mmc5603_ready) {
                    if (mmc5603_read_mag(&g_mmc5603) != XST_SUCCESS) {
                        g_mmc5603.valid = false;
                    }
                }

                /*
                 * MMC5603 read 후 다시 C4001 UART를 비웁니다.
                 */
                if (g_c4001_ready) {
                    c4001_poll_update();
                }

                print_integrated_report();

                /*
                 * printf 이후에도 C4001 UART를 한 번 더 비워 줍니다.
                 */
                if (g_c4001_ready) {
                    c4001_poll_update();
                }

                last_integrated_report_ms = g_elapsed_ms;
            }
        }

        if ((g_elapsed_ms - last_alive_ms) >= ALIVE_PRINT_PERIOD_MS) {
            xil_printf("[ALIVE] elapsed=%u ms, mode=%s\r\n",
                       (unsigned int)g_elapsed_ms,
                       mode_name(g_mode));

            if (g_c4001_ready) {
                c4001_poll_update();
            }

            last_alive_ms = g_elapsed_ms;
        }

        delay_ms(MAIN_LOOP_DELAY_MS);
        g_elapsed_ms += MAIN_LOOP_DELAY_MS;
    }

    return 0;
}
