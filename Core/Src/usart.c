/**
  ******************************************************************************
  * @file    usart.c
  * @brief   USART1 console, interrupt driven RX/TX with a tiny formatter.
  *
  * Using interrupt driven transmission is important here: the control loop
  * runs in the main loop and a blocking 60-character status line would
  * stall FOC for more than 5 ms.
  ******************************************************************************
  */
#include "usart.h"
#include "app_config.h"
#include <stdarg.h>

UART_HandleTypeDef huart1;

/* ------------------------------------------------------------------------- */
/* RX ring buffer                                                            */
/* ------------------------------------------------------------------------- */
static uint8_t           rx_ring[UART_RX_RING_SIZE];
static volatile uint16_t rx_head = 0;
static volatile uint16_t rx_tail = 0;
static uint8_t           rx_byte = 0;
static volatile uint8_t  rx_overflow;

/* ------------------------------------------------------------------------- */
/* TX ring buffer                                                            */
/* ------------------------------------------------------------------------- */
#define TX_RING_SIZE 512u
static uint8_t           tx_ring[TX_RING_SIZE];
static volatile uint16_t tx_head = 0;
static volatile uint16_t tx_tail = 0;
static uint8_t           tx_byte = 0;
static volatile uint8_t  tx_active = 0;

static void uart_tx_kick(void)
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();

    if ((tx_active == 0u) && (tx_head != tx_tail))
    {
        tx_byte   = tx_ring[tx_tail];
        tx_tail   = (uint16_t)((tx_tail + 1u) % TX_RING_SIZE);
        tx_active = 1u;
        (void)HAL_UART_Transmit_IT(&huart1, &tx_byte, 1u);
    }

    if (primask == 0u)
    {
        __enable_irq();
    }
}

void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART1)
    {
        tx_active = 0u;
        uart_tx_kick();
    }
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART1)
    {
        uint16_t next = (uint16_t)((rx_head + 1u) % UART_RX_RING_SIZE);
        if (next != rx_tail)
        {
            rx_ring[rx_head] = rx_byte;
            rx_head = next;
        }
        else
        {
            rx_overflow = 1u;
        }
        (void)HAL_UART_Receive_IT(&huart1, &rx_byte, 1u);
    }
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART1)
    {
        rx_overflow = 1u;
        __HAL_UART_CLEAR_OREFLAG(huart);
        __HAL_UART_CLEAR_NEFLAG(huart);
        __HAL_UART_CLEAR_FEFLAG(huart);
        __HAL_UART_CLEAR_PEFLAG(huart);
        (void)HAL_UART_Receive_IT(&huart1, &rx_byte, 1u);
    }
}

/* ------------------------------------------------------------------------- */
/* Public API                                                                */
/* ------------------------------------------------------------------------- */
void UART_StartRx(void)
{
    (void)HAL_UART_Receive_IT(&huart1, &rx_byte, 1u);
}

int UART_ReadByte(uint8_t *out)
{
    if (rx_overflow != 0u)
    {
        uint32_t primask = __get_PRIMASK();
        __disable_irq();
        rx_tail = rx_head;
        rx_overflow = 0u;
        __set_PRIMASK(primask);
        return -1;
    }
    if (rx_head == rx_tail)
    {
        return 0;
    }
    *out   = rx_ring[rx_tail];
    rx_tail = (uint16_t)((rx_tail + 1u) % UART_RX_RING_SIZE);
    return 1;
}

void UART_Write(const uint8_t *data, uint16_t len)
{
    for (uint16_t i = 0; i < len; i++)
    {
        uint16_t next = (uint16_t)((tx_head + 1u) % TX_RING_SIZE);
        if (next == tx_tail)
        {
            break;              /* buffer full: drop the rest */
        }
        tx_ring[tx_head] = data[i];
        tx_head = next;
    }
    uart_tx_kick();
}

void UART_WriteString(const char *s)
{
    uint16_t len = 0;
    while ((s[len] != '\0') && (len < 512u))
    {
        len++;
    }
    UART_Write((const uint8_t *)s, len);
}

/* ------------------------------------------------------------------------- */
/* Minimal printf ----------------------------------------------------------- */
/* Supports %s %c %d %i %u %x %X %f and zero-padded integers (%02x, %04d).     */
/* Deliberately avoids newlib's printf to save flash on the 32 KB part.       */
/* ------------------------------------------------------------------------- */
static void fmt_char(char *buf, uint16_t *n, uint16_t cap, char c)
{
    if (*n < (uint16_t)(cap - 1u))
    {
        buf[(*n)++] = c;
    }
}

static void fmt_str(char *buf, uint16_t *n, uint16_t cap, const char *s)
{
    while ((*s != '\0'))
    {
        fmt_char(buf, n, cap, *s++);
    }
}

static void fmt_uint(char *buf, uint16_t *n, uint16_t cap, uint32_t value,
                     uint8_t base, uint16_t width, uint8_t zero_pad)
{
    char     tmp[12];
    uint8_t  len = 0;

    if (value == 0u)
    {
        tmp[len++] = '0';
    }
    else
    {
        while ((value != 0u) && (len < sizeof(tmp)))
        {
            uint8_t d = (uint8_t)(value % base);
            if (d < 10u)
            {
                tmp[len++] = (char)('0' + d);
            }
            else
            {
                tmp[len++] = (char)('a' + d - 10u);
            }
            value /= base;
        }
    }

    while (((uint16_t)len < width) && (len < sizeof(tmp)))
    {
        tmp[len++] = zero_pad ? '0' : ' ';
    }

    while (len > 0u)
    {
        fmt_char(buf, n, cap, tmp[--len]);
    }
}

static void fmt_int(char *buf, uint16_t *n, uint16_t cap, int32_t value,
                    uint16_t width, uint8_t zero_pad)
{
    uint32_t mag;

    if (value < 0)
    {
        fmt_char(buf, n, cap, '-');
        mag = (uint32_t)(-(value + 1)) + 1u;
    }
    else
    {
        mag = (uint32_t)value;
    }
    fmt_uint(buf, n, cap, mag, 10u, width, zero_pad);
}

static void fmt_float(char *buf, uint16_t *n, uint16_t cap, float value,
                      uint8_t precision)
{
    uint32_t scale = 1u;
    uint32_t ip;
    uint32_t frac;

    if (value < 0.0f)
    {
        fmt_char(buf, n, cap, '-');
        value = -value;
    }

    for (uint8_t i = 0; i < precision; i++)
    {
        scale *= 10u;
    }

    if (!(value < 0x1p32f))
    {
        fmt_str(buf, n, cap, "out-of-range");
        return;
    }
    ip   = (uint32_t)value;
    frac = (uint32_t)((value - (float)ip) * (float)scale + 0.5f);
    if (frac >= scale)
    {
        ip++;
        frac -= scale;
    }

    fmt_uint(buf, n, cap, ip, 10u, 0u, 0u);

    if (precision > 0u)
    {
        uint32_t div = scale / 10u;
        fmt_char(buf, n, cap, '.');
        while (div > 0u)
        {
            uint32_t digit = (frac / div) % 10u;
            fmt_char(buf, n, cap, (char)('0' + digit));
            div /= 10u;
        }
    }
}

void UART_Printf(const char *fmt, ...)
{
    char     buf[128];
    uint16_t n = 0;
    va_list  ap;

    va_start(ap, fmt);

    for (const char *p = fmt; (*p != '\0') && (n < (uint16_t)(sizeof(buf) - 1u)); p++)
    {
        if (*p != '%')
        {
            fmt_char(buf, &n, sizeof(buf), *p);
            continue;
        }

        p++;
        if (*p == '%')
        {
            fmt_char(buf, &n, sizeof(buf), '%');
            continue;
        }

        uint8_t  zero_pad  = 0u;
        uint16_t width     = 0u;
        uint8_t  precision = 3u; /* printf default for %f */

        if (*p == '0')
        {
            zero_pad = 1u;
            p++;
        }
        while ((*p >= '0') && (*p <= '9'))
        {
            width = (uint16_t)(width * 10u + (uint16_t)(*p - '0'));
            p++;
        }
        /* optional ".<digits>" precision, e.g. "%.2f" or "%6.1f" */
        if (*p == '.')
        {
            p++;
            precision = 0u;
            while ((*p >= '0') && (*p <= '9'))
            {
                if (precision < 6u)
                {
                    precision = (uint8_t)(precision * 10u + (uint8_t)(*p - '0'));
                }
                p++;
            }
            if (precision > 6u)
            {
                precision = 6u;
            }
        }

        uint8_t is_long = 0u;
        if (*p == 'l')
        {
            is_long = 1u;
            p++;
        }

        switch (*p)
        {
        case 'd':
        case 'i':
        {
            int32_t v = is_long ? (int32_t)va_arg(ap, long) : (int32_t)va_arg(ap, int);
            fmt_int(buf, &n, sizeof(buf), v, width, zero_pad);
            break;
        }
        case 'u':
        {
            uint32_t v = is_long ? (uint32_t)va_arg(ap, unsigned long)
                                 : (uint32_t)va_arg(ap, unsigned int);
            fmt_uint(buf, &n, sizeof(buf), v, 10u, width, zero_pad);
            break;
        }
        case 'x':
        case 'X':
        {
            uint32_t v = is_long ? (uint32_t)va_arg(ap, unsigned long)
                                 : (uint32_t)va_arg(ap, unsigned int);
            fmt_uint(buf, &n, sizeof(buf), v, 16u, width, zero_pad);
            break;
        }
        case 'c':
        {
            char c = (char)va_arg(ap, int);
            fmt_char(buf, &n, sizeof(buf), c);
            break;
        }
        case 's':
        {
            const char *s = va_arg(ap, const char *);
            fmt_str(buf, &n, sizeof(buf), (s != NULL) ? s : "(null)");
            break;
        }
        case 'f':
        {
            float v = (float)va_arg(ap, double);
            fmt_float(buf, &n, sizeof(buf), v, precision);
            break;
        }
        default:
        {
            fmt_char(buf, &n, sizeof(buf), '%');
            if (*p != '\0')
            {
                fmt_char(buf, &n, sizeof(buf), *p);
            }
            else
            {
                /* Trailing '%': step back so the loop can terminate. */
                p--;
            }
            break;
        }
        }
    }

    va_end(ap);
    UART_Write((const uint8_t *)buf, n);
}

/* ------------------------------------------------------------------------- */
/* Initialisation                                                            */
/* ------------------------------------------------------------------------- */
void MX_USART1_UART_Init(void)
{
    huart1.Instance          = USART1;
    huart1.Init.BaudRate     = UART_BAUDRATE;
    huart1.Init.WordLength   = UART_WORDLENGTH_8B;
    huart1.Init.StopBits     = UART_STOPBITS_1;
    huart1.Init.Parity       = UART_PARITY_NONE;
    huart1.Init.Mode         = UART_MODE_TX_RX;
    huart1.Init.HwFlowCtl    = UART_HWCONTROL_NONE;
    huart1.Init.OverSampling = UART_OVERSAMPLING_16;

    if (HAL_UART_Init(&huart1) != HAL_OK)
    {
        Error_Handler();
    }

    UART_StartRx();
}
