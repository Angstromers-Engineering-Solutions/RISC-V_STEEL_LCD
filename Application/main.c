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
    print(uart, "\r\n");
}

static void print_hex8(UartController *uart, uint8_t val)
{
    const char hex[] = "0123456789ABCDEF";
    uart_write(uart, '0');
    uart_write(uart, 'x');
    uart_write(uart, hex[(val >> 4) & 0x0F]);
    uart_write(uart, hex[val & 0x0F]);
}

static void delay(uint32_t n)
{
    for (volatile uint32_t i = 0; i < n; i++);
}

void main(void)
{
    UartController *uart = UART0;
    LcdI2c lcd;
    uint8_t lcd_addr = 0;

    println(uart, "LCD DEBUG");

    /* I2C initialization */
    println(uart, "I2C INIT");
    i2c_init(I2C0, 50000000, 100000);
    println(uart, "I2C OK");

    /* Full I2C Bus Scan (0x03 to 0x77) */
    println(uart, "SCANNING I2C...");
    for (uint8_t addr = 0x03; addr <= 0x77; addr++) {
        if (i2c_probe(I2C0, addr)) {
            print(uart, "FOUND: ");
            print_hex8(uart, addr);
            print(uart, "\r\n");

            if (lcd_addr == 0) {
                lcd_addr = addr; // Use the first device found
            }
        }
    }

    if (lcd_addr == 0) {
        println(uart, "NO I2C DEVICE FOUND");
        while (1);
    }

    print(uart, "USING ADDR: ");
    print_hex8(uart, lcd_addr);
    print(uart, "\r\n");

    /* Set struct fields early for the backlight blink test */
    lcd.i2c = I2C0;
    lcd.addr = lcd_addr;

    println(uart, "BACKLIGHT TEST");
    for (int i = 0; i < 3; i++) {
        lcd_backlight_off(&lcd);
        delay(2000000);
        lcd_backlight_on(&lcd);
        delay(2000000);
    }
    println(uart, "BACKLIGHT TEST OK");

    /* LCD initialization */
    println(uart, "LCD INIT");
    lcd_init(&lcd, I2C0, lcd_addr);
    println(uart, "LCD INIT OK");

    /* Test both lines of the 16x2 LCD */
    println(uart, "LCD WRITE");
    lcd_set_cursor(&lcd, 0, 0);
    lcd_print_string(&lcd, "RVX LCD TEST");
    lcd_set_cursor(&lcd, 1, 0);
    lcd_print_string(&lcd, "16x2 READY!");
    println(uart, "LCD WRITE OK");

    while (1) {
        delay(1250000);
    }
}
