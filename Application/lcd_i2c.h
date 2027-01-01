// ----------------------------------------------------------------------------
// Copyright (c) 2020-2025 RVX contributors
// SPDX-License-Identifier: MIT
// ----------------------------------------------------------------------------
// Bare-metal driver for a 20x4 HD44780 LCD via a PCF8574 I2C backpack.
// Specifically tested with JHD204A module.
#ifndef LCD_I2C_H
#define LCD_I2C_H

#include <stdint.h>
#include <stdbool.h>
#include "i2c.h"

// PCF8574 I2C address (Change to 0x3F if your backpack uses that address)
#define LCD_I2C_ADDR 0x27

// PCF8574 Pin mappings to HD44780 (Standard Backpack Wiring)
#define LCD_BACKLIGHT 0x08  // P3
#define LCD_ENABLE    0x04  // P2
#define LCD_READWRITE 0x02  // P1 (Tied to GND on most backpacks, always write)
#define LCD_REGSELECT 0x01  // P0
#define LCD_DATA_MASK 0xF0  // P4-P7

// HD44780 Commands
#define LCD_CLEARDISPLAY   0x01
#define LCD_RETURNHOME     0x02
#define LCD_ENTRYMODESET   0x04
#define LCD_DISPLAYCONTROL 0x08
#define LCD_FUNCTIONSET    0x20
#define LCD_SETDDRAMADDR   0x80

// Flags
#define LCD_DISPLAYON  0x04
#define LCD_CURSOROFF  0x00
#define LCD_BLINKOFF   0x00
#define LCD_ENTRYLEFT  0x02
#define LCD_4BITMODE   0x00
#define LCD_2LINE      0x08  // Required for 4-line displays too
#define LCD_5x8DOTS    0x00

// Row offsets for 20x4 display (HD44780 DDRAM addresses)
static const uint8_t row_offsets[] = { 0x00, 0x40, 0x14, 0x54 };

typedef struct {
    I2cController *i2c;
    uint8_t addr;
    uint8_t backlight;
    uint8_t displaycontrol;
    uint8_t displaymode;
} LcdI2c;

// Helper: Write a single byte to the PCF8574 via I2C
static inline bool pcf8574_write(LcdI2c *lcd, uint8_t data) {
    bool ok = i2c_start_write(lcd->i2c, (uint8_t)((lcd->addr << 1) | 0));
    ok = ok && i2c_write_byte(lcd->i2c, data);
    i2c_stop(lcd->i2c);
    return ok;
}

// Helper: Pulse the Enable pin to latch data into the HD44780
static inline void lcd_pulse_enable(LcdI2c *lcd, uint8_t data) {
    pcf8574_write(lcd, data | LCD_ENABLE);
    for(volatile uint32_t i=0; i<50; i++); // ~1us delay
    pcf8574_write(lcd, data & ~LCD_ENABLE);
    for(volatile uint32_t i=0; i<50; i++); // ~1us delay
}

// Helper: Write 4 bits to the LCD (value is the nibble 0x0-0xF to place on D4-D7)
static inline void lcd_write4bits(LcdI2c *lcd, uint8_t value) {
    uint8_t data = ((value << 4) & LCD_DATA_MASK) | lcd->backlight;
    pcf8574_write(lcd, data);
    lcd_pulse_enable(lcd, data);
}

// Helper: Write 8 bits (command or data) in 4-bit mode
static inline void lcd_write8bits(LcdI2c *lcd, uint8_t value, uint8_t mode) {
    // Send upper 4 bits
    uint8_t data = (value & LCD_DATA_MASK) | mode | lcd->backlight;
    pcf8574_write(lcd, data);
    lcd_pulse_enable(lcd, data);
    
    // Send lower 4 bits
    data = ((value << 4) & LCD_DATA_MASK) | mode | lcd->backlight;
    pcf8574_write(lcd, data);
    lcd_pulse_enable(lcd, data);
}

static inline void lcd_send_command(LcdI2c *lcd, uint8_t cmd) {
    lcd_write8bits(lcd, cmd, 0); // RS = 0 for command
    
    // Delays calibrated for 50MHz RVX clock
    if (cmd == LCD_CLEARDISPLAY || cmd == LCD_RETURNHOME) {
        for(volatile uint32_t i=0; i<20000; i++); // ~1.5ms
    } else {
        for(volatile uint32_t i=0; i<500; i++);   // ~40us
    }
}

static inline void lcd_send_data(LcdI2c *lcd, uint8_t data) {
    lcd_write8bits(lcd, data, LCD_REGSELECT); // RS = 1 for data
    for(volatile uint32_t i=0; i<500; i++);   // ~40us
}

static inline void lcd_init(LcdI2c *lcd, I2cController *i2c, uint8_t addr) {
    lcd->i2c = i2c;
    lcd->addr = addr;
    lcd->backlight = LCD_BACKLIGHT;
    lcd->displaycontrol = LCD_DISPLAYON | LCD_CURSOROFF | LCD_BLINKOFF;
    lcd->displaymode = LCD_ENTRYLEFT;

    // Wait for LCD to power up (>40ms)
    for(volatile uint32_t i=0; i<500000; i++); 

    // Initialize in 4-bit mode (HD44780 datasheet sequence)
    lcd_write4bits(lcd, 0x03);
    for(volatile uint32_t i=0; i<50000; i++); // >4.1ms

    lcd_write4bits(lcd, 0x03);
    for(volatile uint32_t i=0; i<5000; i++);  // >100us

    lcd_write4bits(lcd, 0x03);
    for(volatile uint32_t i=0; i<5000; i++);  // >100us

    lcd_write4bits(lcd, 0x02); // Set 4-bit mode

    // Function set: 4-bit, 2 lines (required for 4-line too), 5x8 dots
    lcd_send_command(lcd, LCD_FUNCTIONSET | LCD_4BITMODE | LCD_2LINE | LCD_5x8DOTS);
    // Display ON, cursor off, blink off
    lcd_send_command(lcd, LCD_DISPLAYCONTROL | lcd->displaycontrol);
    // Clear display
    lcd_send_command(lcd, LCD_CLEARDISPLAY);
    // Entry mode: left to right, no shift
    lcd_send_command(lcd, LCD_ENTRYMODESET | lcd->displaymode);
}

static inline void lcd_clear(LcdI2c *lcd) {
    lcd_send_command(lcd, LCD_CLEARDISPLAY);
}

static inline void lcd_set_cursor(LcdI2c *lcd, uint8_t row, uint8_t col) {
    if (row > 3) row = 3;  // 4 rows: 0-3
    if (col > 19) col = 19; // 20 columns: 0-19
    lcd_send_command(lcd, LCD_SETDDRAMADDR | (col + row_offsets[row]));
}

static inline void lcd_print_string(LcdI2c *lcd, const char *str) {
    while (*str) {
        lcd_send_data(lcd, (uint8_t)*str);
        str++;
    }
}

static inline void lcd_backlight_on(LcdI2c *lcd) {
    lcd->backlight = LCD_BACKLIGHT;
    pcf8574_write(lcd, lcd->backlight);
}

static inline void lcd_backlight_off(LcdI2c *lcd) {
    lcd->backlight = 0;
    pcf8574_write(lcd, 0);
}

#endif // LCD_I2C_H
