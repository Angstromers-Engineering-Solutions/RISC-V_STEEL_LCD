#include "libsteel.h"
#include "i2c.h"
#include "lcd_i2c.h"

#define UART0 ((UartController *)0x80000000)

static void print(UartController *uart, const char *s)
{
    while (*s) {
        uart_write(uart, *s++);
    }
}

static void println(UartController *uart, const char *s)
{
    print(uart, s);
    uart_write(uart, '\n');
}

static void delay(uint32_t n)
{
    for (volatile uint32_t i = 0; i < n; i++);
}

void main(void)
{
    UartController *uart = UART0;
    LcdI2c lcd;

    println(uart, "LCD DEBUG");

    /* I2C initialization */
    println(uart, "I2C INIT");

    i2c_init(I2C0, 50000000, 100000);

    println(uart, "I2C OK");

    /* Probe 0x27 */
    println(uart, "PROBE 27");

    if (i2c_probe(I2C0, 0x27)) {
        println(uart, "ACK 27");
    }
    else {
        println(uart, "NO ACK 27");

        /* Try 0x3F */
        println(uart, "PROBE 3F");

        if (i2c_probe(I2C0, 0x3F)) {
            println(uart, "ACK 3F");
        }
        else {
            println(uart, "NO ACK 3F");

            while (1);
        }
    }

    /* LCD initialization */
    println(uart, "LCD INIT");

    lcd_init(&lcd, I2C0, 0x27);

    println(uart, "LCD INIT OK");

    /* Test first line */
    println(uart, "LCD WRITE");

    lcd_set_cursor(&lcd, 0, 0);
    lcd_print_string(&lcd, "RVX LCD TEST");

    println(uart, "LCD WRITE OK");

    while (1) {
        delay(1250000);
    }
}
