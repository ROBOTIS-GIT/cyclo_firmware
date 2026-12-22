/**
 * @file dxl_hal_linux.c
 * @brief Linux HAL implementation for Dynamixel Slave Library
 * 
 * Provides UART communication via Linux serial ports.
 * Can also operate in loopback/mock mode for testing.
 */

/* Enable POSIX extensions for CRTSCTS, usleep, etc. */
#define _DEFAULT_SOURCE
#define _BSD_SOURCE

#include "dxl_hal.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <fcntl.h>
#include <termios.h>
#include <time.h>
#include <sys/ioctl.h>
#include <errno.h>

#ifdef __linux__
#include <linux/serial.h>
#endif

/*============================================================================*/
/* Configuration                                                              */
/*============================================================================*/

#define LATENCY_TIMER_MS    2       /* Default USB latency timer */

/*============================================================================*/
/* Platform-specific data                                                     */
/*============================================================================*/

typedef struct {
    int fd;                     /* File descriptor for serial port */
    char port_name[128];        /* Port name (e.g., "/dev/ttyUSB0") */
    uint32_t baudrate;          /* Current baud rate */
    
    /* Loopback/mock mode for testing */
    bool mock_mode;             /* If true, use internal buffer instead of real port */
    uint8_t *mock_rx_buffer;    /* Mock receive buffer */
    uint16_t mock_rx_size;      /* Size of mock buffer */
    uint16_t mock_rx_head;      /* Read position */
    uint16_t mock_rx_tail;      /* Write position */
    uint16_t mock_rx_count;     /* Bytes available */
    
} linux_hal_data_t;

/*============================================================================*/
/* Forward declarations                                                       */
/*============================================================================*/

static bool linux_hal_init(dxl_hal_t *hal, void *user_data);
static void linux_hal_deinit(dxl_hal_t *hal);
static bool linux_hal_set_baudrate(dxl_hal_t *hal, uint32_t baudrate);
static uint32_t linux_hal_get_baudrate(dxl_hal_t *hal);
static void linux_hal_set_direction(dxl_hal_t *hal, dxl_dir_t dir);
static uint16_t linux_hal_read(dxl_hal_t *hal, uint8_t *buffer, uint16_t length);
static uint16_t linux_hal_write(dxl_hal_t *hal, const uint8_t *buffer, uint16_t length);
static uint16_t linux_hal_available(dxl_hal_t *hal);
static void linux_hal_flush_rx(dxl_hal_t *hal);
static void linux_hal_flush_tx(dxl_hal_t *hal);
static uint32_t linux_hal_get_time_us(dxl_hal_t *hal);
static void linux_hal_delay_us(dxl_hal_t *hal, uint32_t us);

/*============================================================================*/
/* Baud Rate Conversion                                                       */
/*============================================================================*/

static speed_t get_baud_code(uint32_t baudrate)
{
    switch (baudrate) {
        case 9600:    return B9600;
        case 19200:   return B19200;
        case 38400:   return B38400;
        case 57600:   return B57600;
        case 115200:  return B115200;
        case 230400:  return B230400;
#ifdef B460800
        case 460800:  return B460800;
#endif
#ifdef B500000
        case 500000:  return B500000;
#endif
#ifdef B576000
        case 576000:  return B576000;
#endif
#ifdef B921600
        case 921600:  return B921600;
#endif
#ifdef B1000000
        case 1000000: return B1000000;
#endif
#ifdef B1152000
        case 1152000: return B1152000;
#endif
#ifdef B1500000
        case 1500000: return B1500000;
#endif
#ifdef B2000000
        case 2000000: return B2000000;
#endif
#ifdef B2500000
        case 2500000: return B2500000;
#endif
#ifdef B3000000
        case 3000000: return B3000000;
#endif
#ifdef B3500000
        case 3500000: return B3500000;
#endif
#ifdef B4000000
        case 4000000: return B4000000;
#endif
        default:      return B115200;
    }
}

/*============================================================================*/
/* HAL Implementation                                                         */
/*============================================================================*/

static bool linux_hal_init(dxl_hal_t *hal, void *user_data)
{
    if (hal == NULL) {
        return false;
    }
    
    linux_hal_data_t *data = (linux_hal_data_t *)hal->user_data;
    if (data == NULL) {
        return false;
    }
    
    /* Check if mock mode */
    if (data->mock_mode) {
        return true;  /* No port to open */
    }
    
    /* User data is the port name */
    const char *port_name = (const char *)user_data;
    if (port_name != NULL) {
        strncpy(data->port_name, port_name, sizeof(data->port_name) - 1);
        data->port_name[sizeof(data->port_name) - 1] = '\0';
    }
    
    /* Open serial port */
    data->fd = open(data->port_name, O_RDWR | O_NOCTTY | O_NONBLOCK);
    if (data->fd < 0) {
        return false;
    }
    
    /* Configure port */
    struct termios tty;
    memset(&tty, 0, sizeof(tty));
    
    if (tcgetattr(data->fd, &tty) != 0) {
        close(data->fd);
        data->fd = -1;
        return false;
    }
    
    /* Set baud rate */
    speed_t baud = get_baud_code(data->baudrate);
    cfsetispeed(&tty, baud);
    cfsetospeed(&tty, baud);
    
    /* 8N1 mode */
    tty.c_cflag &= ~PARENB;         /* No parity */
    tty.c_cflag &= ~CSTOPB;         /* 1 stop bit */
    tty.c_cflag &= ~CSIZE;
    tty.c_cflag |= CS8;              /* 8 data bits */
    
    /* No hardware flow control */
    tty.c_cflag &= ~CRTSCTS;
    
    /* Enable receiver, ignore modem control lines */
    tty.c_cflag |= CREAD | CLOCAL;
    
    /* Raw mode */
    tty.c_lflag &= ~(ICANON | ECHO | ECHOE | ISIG);
    tty.c_iflag &= ~(IXON | IXOFF | IXANY);
    tty.c_iflag &= ~(IGNBRK | BRKINT | PARMRK | ISTRIP | INLCR | IGNCR | ICRNL);
    tty.c_oflag &= ~OPOST;
    
    /* Non-blocking read */
    tty.c_cc[VMIN] = 0;
    tty.c_cc[VTIME] = 0;
    
    if (tcsetattr(data->fd, TCSANOW, &tty) != 0) {
        close(data->fd);
        data->fd = -1;
        return false;
    }
    
    /* Flush buffers */
    tcflush(data->fd, TCIOFLUSH);
    
    return true;
}

static void linux_hal_deinit(dxl_hal_t *hal)
{
    if (hal == NULL || hal->user_data == NULL) {
        return;
    }
    
    linux_hal_data_t *data = (linux_hal_data_t *)hal->user_data;
    
    if (data->fd >= 0) {
        close(data->fd);
        data->fd = -1;
    }
    
    /* Free mock buffer if allocated */
    if (data->mock_rx_buffer != NULL) {
        free(data->mock_rx_buffer);
        data->mock_rx_buffer = NULL;
    }
}

static bool linux_hal_set_baudrate(dxl_hal_t *hal, uint32_t baudrate)
{
    if (hal == NULL || hal->user_data == NULL) {
        return false;
    }
    
    linux_hal_data_t *data = (linux_hal_data_t *)hal->user_data;
    data->baudrate = baudrate;
    hal->baudrate = baudrate;
    
    if (data->mock_mode || data->fd < 0) {
        return true;
    }
    
    struct termios tty;
    if (tcgetattr(data->fd, &tty) != 0) {
        return false;
    }
    
    speed_t baud = get_baud_code(baudrate);
    cfsetispeed(&tty, baud);
    cfsetospeed(&tty, baud);
    
    if (tcsetattr(data->fd, TCSANOW, &tty) != 0) {
        return false;
    }
    
    return true;
}

static uint32_t linux_hal_get_baudrate(dxl_hal_t *hal)
{
    if (hal == NULL) {
        return 0;
    }
    return hal->baudrate;
}

static void linux_hal_set_direction(dxl_hal_t *hal, dxl_dir_t dir)
{
    /* RS-485 requires automatic direction control on the adapter or driver. */
    (void)hal;
    (void)dir;
}

static uint16_t linux_hal_read(dxl_hal_t *hal, uint8_t *buffer, uint16_t length)
{
    if (hal == NULL || hal->user_data == NULL || buffer == NULL) {
        return 0;
    }
    
    linux_hal_data_t *data = (linux_hal_data_t *)hal->user_data;
    
    /* Mock mode - read from internal buffer */
    if (data->mock_mode) {
        uint16_t count = 0;
        while (count < length && data->mock_rx_count > 0) {
            buffer[count++] = data->mock_rx_buffer[data->mock_rx_head];
            data->mock_rx_head = (data->mock_rx_head + 1) % data->mock_rx_size;
            data->mock_rx_count--;
        }
        return count;
    }
    
    /* Real serial port */
    if (data->fd < 0) {
        return 0;
    }
    
    ssize_t result = read(data->fd, buffer, length);
    if (result < 0) {
        if (errno == EAGAIN || errno == EWOULDBLOCK) {
            return 0;
        }
        return 0;
    }
    
    return (uint16_t)result;
}

static uint16_t linux_hal_write(dxl_hal_t *hal, const uint8_t *buffer, uint16_t length)
{
    if (hal == NULL || hal->user_data == NULL || buffer == NULL) {
        return 0;
    }
    
    linux_hal_data_t *data = (linux_hal_data_t *)hal->user_data;
    
    /* Mock mode - discard or loopback */
    if (data->mock_mode) {
        /* For testing, we might want to loopback data */
        return length;  /* Just pretend it was written */
    }
    
    /* Real serial port */
    if (data->fd < 0) {
        return 0;
    }
    
    ssize_t result = write(data->fd, buffer, length);
    if (result < 0) {
        return 0;
    }
    
    return (uint16_t)result;
}

static uint16_t linux_hal_available(dxl_hal_t *hal)
{
    if (hal == NULL || hal->user_data == NULL) {
        return 0;
    }
    
    linux_hal_data_t *data = (linux_hal_data_t *)hal->user_data;
    
    /* Mock mode */
    if (data->mock_mode) {
        return data->mock_rx_count;
    }
    
    /* Real serial port */
    if (data->fd < 0) {
        return 0;
    }
    
    int bytes_available = 0;
    if (ioctl(data->fd, FIONREAD, &bytes_available) < 0) {
        return 0;
    }
    
    return (uint16_t)bytes_available;
}

static void linux_hal_flush_rx(dxl_hal_t *hal)
{
    if (hal == NULL || hal->user_data == NULL) {
        return;
    }
    
    linux_hal_data_t *data = (linux_hal_data_t *)hal->user_data;
    
    if (data->mock_mode) {
        data->mock_rx_head = 0;
        data->mock_rx_tail = 0;
        data->mock_rx_count = 0;
        return;
    }
    
    if (data->fd >= 0) {
        tcflush(data->fd, TCIFLUSH);
    }
}

static void linux_hal_flush_tx(dxl_hal_t *hal)
{
    if (hal == NULL || hal->user_data == NULL) {
        return;
    }
    
    linux_hal_data_t *data = (linux_hal_data_t *)hal->user_data;
    
    if (data->mock_mode) {
        return;
    }
    
    if (data->fd >= 0) {
        tcdrain(data->fd);
    }
}

static uint32_t linux_hal_get_time_us(dxl_hal_t *hal)
{
    (void)hal;
    
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint32_t)ts.tv_sec * 1000000u + (uint32_t)ts.tv_nsec / 1000u;
}

static void linux_hal_delay_us(dxl_hal_t *hal, uint32_t us)
{
    (void)hal;
    usleep(us);
}

/*============================================================================*/
/* Public API                                                                 */
/*============================================================================*/

/**
 * @brief Create a Linux HAL instance
 * @param port_name Serial port name (e.g., "/dev/ttyUSB0") or NULL for mock mode
 * @param baudrate Initial baud rate
 * @return Pointer to HAL structure, or NULL on failure
 */
dxl_hal_t* dxl_hal_linux_create(const char *port_name, uint32_t baudrate)
{
    /* Allocate HAL structure */
    dxl_hal_t *hal = (dxl_hal_t *)malloc(sizeof(dxl_hal_t));
    if (hal == NULL) {
        return NULL;
    }
    
    /* Allocate platform data */
    linux_hal_data_t *data = (linux_hal_data_t *)malloc(sizeof(linux_hal_data_t));
    if (data == NULL) {
        free(hal);
        return NULL;
    }
    
    /* Initialize data */
    memset(data, 0, sizeof(linux_hal_data_t));
    data->fd = -1;
    data->baudrate = baudrate;
    data->mock_mode = (port_name == NULL);
    
    if (port_name != NULL) {
        strncpy(data->port_name, port_name, sizeof(data->port_name) - 1);
    }
    
    /* Initialize HAL structure */
    dxl_hal_init_struct(hal);
    hal->init = linux_hal_init;
    hal->deinit = linux_hal_deinit;
    hal->set_baudrate = linux_hal_set_baudrate;
    hal->get_baudrate = linux_hal_get_baudrate;
    hal->set_direction = linux_hal_set_direction;
    hal->read = linux_hal_read;
    hal->write = linux_hal_write;
    hal->available = linux_hal_available;
    hal->flush_rx = linux_hal_flush_rx;
    hal->flush_tx = linux_hal_flush_tx;
    hal->get_time_us = linux_hal_get_time_us;
    hal->delay_us = linux_hal_delay_us;
    hal->user_data = data;
    hal->baudrate = baudrate;
    
    return hal;
}

/**
 * @brief Create a mock HAL instance for testing
 * @param buffer_size Size of internal mock buffer
 * @return Pointer to HAL structure, or NULL on failure
 */
dxl_hal_t* dxl_hal_mock_create(uint16_t buffer_size)
{
    dxl_hal_t *hal = dxl_hal_linux_create(NULL, 1000000);
    if (hal == NULL) {
        return NULL;
    }
    
    linux_hal_data_t *data = (linux_hal_data_t *)hal->user_data;
    
    /* Allocate mock buffer */
    data->mock_rx_buffer = (uint8_t *)malloc(buffer_size);
    if (data->mock_rx_buffer == NULL) {
        free(data);
        free(hal);
        return NULL;
    }
    
    data->mock_rx_size = buffer_size;
    data->mock_rx_head = 0;
    data->mock_rx_tail = 0;
    data->mock_rx_count = 0;
    
    return hal;
}

/**
 * @brief Inject data into mock HAL receive buffer
 * @param hal Pointer to HAL structure
 * @param data Data to inject
 * @param length Length of data
 * @return Number of bytes injected
 */
uint16_t dxl_hal_mock_inject(dxl_hal_t *hal, const uint8_t *data_in, uint16_t length)
{
    if (hal == NULL || hal->user_data == NULL || data_in == NULL) {
        return 0;
    }
    
    linux_hal_data_t *data = (linux_hal_data_t *)hal->user_data;
    
    if (!data->mock_mode || data->mock_rx_buffer == NULL) {
        return 0;
    }
    
    uint16_t count = 0;
    while (count < length && data->mock_rx_count < data->mock_rx_size) {
        data->mock_rx_buffer[data->mock_rx_tail] = data_in[count++];
        data->mock_rx_tail = (data->mock_rx_tail + 1) % data->mock_rx_size;
        data->mock_rx_count++;
    }
    
    return count;
}

/**
 * @brief Destroy a Linux HAL instance
 * @param hal Pointer to HAL structure
 */
void dxl_hal_linux_destroy(dxl_hal_t *hal)
{
    if (hal == NULL) {
        return;
    }
    
    if (hal->deinit != NULL) {
        hal->deinit(hal);
    }
    
    if (hal->user_data != NULL) {
        free(hal->user_data);
    }
    
    free(hal);
}

/**
 * @brief Open the serial port
 * @param hal Pointer to HAL structure
 * @return true on success, false on failure
 */
bool dxl_hal_linux_open(dxl_hal_t *hal)
{
    if (hal == NULL || hal->init == NULL) {
        return false;
    }
    
    /* NULL reuses the name stored by create() without copying it onto itself. */
    return hal->init(hal, NULL);
}

/**
 * @brief Close the serial port
 * @param hal Pointer to HAL structure
 */
void dxl_hal_linux_close(dxl_hal_t *hal)
{
    if (hal != NULL && hal->deinit != NULL) {
        hal->deinit(hal);
    }
}
