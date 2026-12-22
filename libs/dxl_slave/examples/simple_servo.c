/**
 * @file simple_servo.c
 * @brief Linux DYNAMIXEL Protocol 2.0 slave with a simulated position register.
 *
 * Run with no arguments to initialize an idle mock transport. Pass a serial
 * device or a pseudo-terminal to answer requests at 1 Mbps. This example
 * models a small control table and never drives a motor.
 */

#include <stdio.h>
#include <string.h>
#include <signal.h>

#include "dxl_slave.h"
#include "dxl_control_table.h"
#include "dxl_hal_linux.h"

/*============================================================================*/
/* Configuration                                                              */
/*============================================================================*/

#define DEVICE_ID           1
#define MODEL_NUMBER        0x0160      /* Example identity */
#define FIRMWARE_VERSION    1

#define BAUDRATE            1000000
#define BAUD_INDEX          3           /* 1 Mbps */
#define CENTER_POSITION     2048
#define UPDATE_PERIOD_US    10000u

/* Control table size */
#define CT_SIZE             256

/* Control table addresses (simplified) */
#define ADDR_MODEL_NUMBER       0       /* 2 bytes */
#define ADDR_MODEL_INFO         2       /* 4 bytes */
#define ADDR_FIRMWARE_VERSION   6       /* 1 byte */
#define ADDR_ID                 7       /* 1 byte */
#define ADDR_BAUD_RATE          8       /* 1 byte */
#define ADDR_RETURN_DELAY_TIME  9       /* 1 byte */

#define ADDR_TORQUE_ENABLE      64      /* 1 byte */
#define ADDR_LED                65      /* 1 byte */
#define ADDR_STATUS_RETURN_LVL  68      /* 1 byte */

#define ADDR_GOAL_POSITION      116     /* 4 bytes */
#define ADDR_PRESENT_POSITION   132     /* 4 bytes */
#define ADDR_PRESENT_VELOCITY   128     /* 4 bytes */
#define ADDR_PRESENT_LOAD       126     /* 2 bytes */

/*============================================================================*/
/* Global State                                                               */
/*============================================================================*/

static volatile sig_atomic_t running = 1;
static dxl_slave_t slave;
static dxl_control_table_t control_table;
static uint8_t ct_data[CT_SIZE];
static dxl_hal_t *hal = NULL;

/* Simulated servo state */
static int32_t current_position;
static int32_t goal_position;
static bool torque_enabled = false;

/*============================================================================*/
/* Signal Handler                                                             */
/*============================================================================*/

static void signal_handler(int sig)
{
    (void)sig;
    running = 0;
}

/*============================================================================*/
/* Control Table Callbacks                                                    */
/*============================================================================*/

/**
 * @brief Called when data is written to the control table
 */
static void on_write_notify(uint16_t address, uint16_t length, void *user_data)
{
    (void)user_data;
    
    /* Check for specific addresses that need handling */
    
    /* Torque Enable */
    if (address <= ADDR_TORQUE_ENABLE && address + length > ADDR_TORQUE_ENABLE) {
        torque_enabled = (dxl_ct_read8(&control_table, ADDR_TORQUE_ENABLE) != 0);
        printf("[CTRL] Torque %s\n", torque_enabled ? "ENABLED" : "DISABLED");
    }
    
    /* LED */
    if (address <= ADDR_LED && address + length > ADDR_LED) {
        uint8_t led = dxl_ct_read8(&control_table, ADDR_LED);
        printf("[CTRL] LED %s\n", led ? "ON" : "OFF");
    }
    
    /* Goal Position */
    if (address <= ADDR_GOAL_POSITION + 3 && address + length > ADDR_GOAL_POSITION) {
        goal_position = (int32_t)dxl_ct_read32(&control_table, ADDR_GOAL_POSITION);
        printf("[CTRL] Goal Position: %d\n", goal_position);
    }
    
    /* ID change */
    if (address <= ADDR_ID && address + length > ADDR_ID) {
        uint8_t new_id = dxl_ct_read8(&control_table, ADDR_ID);
        if (new_id <= DXL_MAX_ID && new_id != slave.id) {
            printf("[CTRL] ID changed from %d to %d\n", slave.id, new_id);
            dxl_slave_set_id(&slave, new_id);
        }
    }
}

/*============================================================================*/
/* Event Callback                                                             */
/*============================================================================*/

static void on_event(dxl_slave_t *s, dxl_event_t event, const dxl_packet_t *packet)
{
    (void)s;
    (void)packet;
    
    switch (event) {
        case DXL_EVENT_PING_REQUEST:
            printf("[EVENT] Ping received\n");
            break;
        case DXL_EVENT_READ_REQUEST:
            printf("[EVENT] Read request\n");
            break;
        case DXL_EVENT_WRITE_REQUEST:
            printf("[EVENT] Write request\n");
            break;
        case DXL_EVENT_REBOOT_REQUEST:
            printf("[EVENT] Reboot requested\n");
            break;
        case DXL_EVENT_RESET_REQUEST:
            printf("[EVENT] Factory reset requested\n");
            break;
        default:
            break;
    }
}

/*============================================================================*/
/* Reboot/Reset Callbacks                                                     */
/*============================================================================*/

static void reset_motion(void)
{
    current_position = CENTER_POSITION;
    goal_position = CENTER_POSITION;
    torque_enabled = false;
    dxl_ct_write8(&control_table, ADDR_TORQUE_ENABLE, 0);
    dxl_ct_write8(&control_table, ADDR_LED, 0);
    dxl_ct_write32(&control_table, ADDR_GOAL_POSITION, CENTER_POSITION);
    dxl_ct_write32(&control_table, ADDR_PRESENT_POSITION, CENTER_POSITION);
}

static void set_defaults(uint8_t id, uint8_t baud_index)
{
    memset(ct_data, 0, sizeof(ct_data));
    dxl_ct_write16(&control_table, ADDR_MODEL_NUMBER, MODEL_NUMBER);
    dxl_ct_write8(&control_table, ADDR_FIRMWARE_VERSION, FIRMWARE_VERSION);
    dxl_ct_write8(&control_table, ADDR_ID, id);
    dxl_ct_write8(&control_table, ADDR_BAUD_RATE, baud_index);
    dxl_ct_write8(&control_table, ADDR_RETURN_DELAY_TIME, 250);
    dxl_ct_write8(&control_table, ADDR_STATUS_RETURN_LVL, 2);
    reset_motion();
}

static void on_reboot(dxl_slave_t *s)
{
    (void)s;
    reset_motion();
    puts("[EVENT] Reboot complete");
    fflush(stdout);
}

static void on_factory_reset(dxl_slave_t *s, uint8_t option)
{
    bool keep_id = option == DXL_RESET_EXCEPT_ID || option == DXL_RESET_EXCEPT_ID_BAUD;
    uint8_t id = keep_id ? s->id : DEVICE_ID;
    uint8_t baud = option == DXL_RESET_EXCEPT_ID_BAUD
        ? dxl_ct_read8(&control_table, ADDR_BAUD_RATE) : BAUD_INDEX;

    set_defaults(id, baud);
    dxl_slave_set_id(s, id);
    puts("[EVENT] Factory reset complete");
    fflush(stdout);
}

/*============================================================================*/
/* Servo Simulation                                                           */
/*============================================================================*/

/**
 * @brief Simulate servo motor physics (called periodically)
 */
static void update_servo(void)
{
    if (!torque_enabled) {
        return;
    }
    
    /* Simple proportional control */
    int64_t error = (int64_t)goal_position - current_position;
    
    if (error != 0) {
        /* Move towards goal (simplified) */
        int32_t step = (int32_t)(error / 4);
        if (step == 0) {
            step = (error > 0) ? 1 : -1;
        }
        
        /* Limit step size */
        if (step > 50) step = 50;
        if (step < -50) step = -50;
        
        current_position += step;
        
        /* Update control table */
        dxl_ct_write32(&control_table, ADDR_PRESENT_POSITION, (uint32_t)current_position);
    }
}

/*============================================================================*/
/* Initialization                                                             */
/*============================================================================*/

static bool init_control_table(void)
{
    /* Initialize control table */
    if (!dxl_ct_init(&control_table, ct_data, CT_SIZE)) {
        fprintf(stderr, "Failed to initialize control table\n");
        return false;
    }
    
    set_defaults(DEVICE_ID, BAUD_INDEX);
    dxl_ct_set_notify_callback(&control_table, on_write_notify, NULL);
    
    return true;
}

static bool init_slave(const char *port)
{
    /* Initialize slave */
    if (!dxl_slave_init(&slave, DEVICE_ID, MODEL_NUMBER, FIRMWARE_VERSION)) {
        fprintf(stderr, "Failed to initialize slave\n");
        return false;
    }
    
    /* Create HAL */
    if (port != NULL) {
        hal = dxl_hal_linux_create(port, BAUDRATE);
    } else {
        printf("No port specified, running in mock mode\n");
        hal = dxl_hal_mock_create(1024);
    }
    
    if (hal == NULL) {
        fprintf(stderr, "Failed to create HAL\n");
        return false;
    }
    
    /* Open port (if real port) */
    if (port != NULL) {
        if (!dxl_hal_linux_open(hal)) {
            fprintf(stderr, "Failed to open port: %s\n", port);
            return false;
        }
    }
    
    /* Attach HAL and control table */
    if (!dxl_slave_attach_hal(&slave, hal)) {
        fprintf(stderr, "Failed to attach HAL\n");
        return false;
    }
    
    if (!dxl_slave_attach_control_table(&slave, &control_table)) {
        fprintf(stderr, "Failed to attach control table\n");
        return false;
    }
    
    /* Set callbacks */
    dxl_slave_set_event_callback(&slave, on_event, NULL);
    dxl_slave_set_reboot_callback(&slave, on_reboot);
    dxl_slave_set_reset_callback(&slave, on_factory_reset);
    
    /* Set return delay */
    dxl_slave_set_return_delay(&slave, 500);  /* 500us */
    
    return true;
}

/*============================================================================*/
/* Main                                                                       */
/*============================================================================*/

int main(int argc, char *argv[])
{
    const char *port = NULL;
    
    /* Parse arguments */
    if (argc > 1) {
        port = argv[1];
    }
    
    printf("=== Dynamixel Slave Example - Simple Servo ===\n");
    printf("Device ID: %d\n", DEVICE_ID);
    printf("Model: 0x%04X\n", MODEL_NUMBER);
    printf("Baud Rate: %d\n", BAUDRATE);
    printf("\n");
    
    /* Setup signal handler */
    signal(SIGINT, signal_handler);
    signal(SIGTERM, signal_handler);
    
    /* Initialize */
    if (!init_control_table()) {
        return 1;
    }
    
    if (!init_slave(port)) {
        dxl_hal_linux_destroy(hal);
        return 1;
    }
    
    printf("Slave device initialized and ready\n");
    if (port != NULL) {
        printf("Listening on %s\n", port);
    }
    printf("Press Ctrl+C to exit\n\n");
    
    fflush(stdout);

    /* A delay is a lower bound. Measure elapsed time instead of counting polls. */
    uint32_t last_update = hal->get_time_us(hal);
    while (running) {
        dxl_slave_process(&slave);

        uint32_t now = hal->get_time_us(hal);
        if (now - last_update >= UPDATE_PERIOD_US) {
            last_update = now;
            update_servo();
        }
        hal->delay_us(hal, 10);
    }

    /* Cleanup */
    printf("\nShutdown complete\n");
    
    /* Print statistics */
    uint32_t rx, tx, err;
    dxl_slave_get_stats(&slave, &rx, &tx, &err);
    printf("Statistics: RX=%u, TX=%u, Errors=%u\n", rx, tx, err);
    
    dxl_hal_linux_destroy(hal);
    
    return 0;
}
