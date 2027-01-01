// ----------------------------------------------------------------------------
// Copyright (c) 2020-2025 RVX contributors
//
// This work is licensed under the MIT License, see LICENSE file for details.
// SPDX-License-Identifier: MIT
// ----------------------------------------------------------------------------
//
// Bare-metal driver for the rvx_i2c peripheral.
// Register map matches rvx_i2c.v (base address D5_I2C = 0x8004_0000).

#ifndef RVX_I2C_H
#define RVX_I2C_H

#include <stdint.h>
#include <stdbool.h>

typedef struct
{
  volatile uint32_t PRESCALE; // 0x00  RW  clock divider
  volatile uint32_t CMD;      // 0x04  WO  command bits (self-clearing)
  volatile uint32_t TXDATA;   // 0x08  RW  byte to transmit
  volatile uint32_t RXDATA;   // 0x0C  RO  last byte received
  volatile uint32_t STATUS;   // 0x10  RO  {arb_lost, rxack, busy, done}
} I2cController;

#define I2C0 ((I2cController *)0x80040000)

// CMD bits
#define I2C_CMD_STA (1u << 0)
#define I2C_CMD_STO (1u << 1)
#define I2C_CMD_WR  (1u << 2)
#define I2C_CMD_RD  (1u << 3)
#define I2C_CMD_ACK (1u << 4)

// STATUS bits
#define I2C_STATUS_DONE     (1u << 0)
#define I2C_STATUS_BUSY     (1u << 1)
#define I2C_STATUS_RXACK    (1u << 2)
#define I2C_STATUS_ARB_LOST (1u << 3)

// Set the clock divider. prescale = (clk_freq / (4 * scl_freq)) - 1
static inline void i2c_init(I2cController *i2c, uint32_t clk_freq, uint32_t scl_freq)
{
  uint32_t prescale = (clk_freq / (4u * scl_freq));
  if (prescale > 0) prescale -= 1;
  if (prescale > 255) prescale = 255;
  i2c->PRESCALE = prescale;
}

// Block until the current command finishes, or timeout expires.
// Returns true if DONE was seen, false on timeout (bus likely stuck -
// e.g. SCL/SDA not physically connected, no pull-ups, or a slave holding
// the clock low indefinitely).
static inline bool i2c_wait_done(I2cController *i2c)
{
  uint32_t timeout = 500000;
  while ((i2c->STATUS & I2C_STATUS_DONE) == 0)
  {
    if (--timeout == 0)
      return false;
  }
  return true;
}

// Issue a (repeated) START and transmit one address/data byte, return true if ACKed
static inline bool i2c_start_write(I2cController *i2c, uint8_t byte)
{
  i2c->TXDATA = byte;
  i2c->CMD = I2C_CMD_STA | I2C_CMD_WR;
  if (!i2c_wait_done(i2c)) return false;
  return (i2c->STATUS & I2C_STATUS_RXACK) == 0; // 0 = ACK
}

// Transmit one more byte on an already-open transaction, return true if ACKed
static inline bool i2c_write_byte(I2cController *i2c, uint8_t byte)
{
  i2c->TXDATA = byte;
  i2c->CMD = I2C_CMD_WR;
  if (!i2c_wait_done(i2c)) return false;
  return (i2c->STATUS & I2C_STATUS_RXACK) == 0;
}

// Read one byte. ack=true to ACK (more bytes follow), false to NACK (last byte).
// Returns 0xFF on timeout - check i2c_wait_done separately if you need to
// distinguish a real 0xFF read from a bus timeout.
static inline uint8_t i2c_read_byte(I2cController *i2c, bool ack)
{
  i2c->CMD = I2C_CMD_RD | (ack ? I2C_CMD_ACK : 0);
  if (!i2c_wait_done(i2c)) return 0xFF;
  return (uint8_t)i2c->RXDATA;
}

static inline void i2c_stop(I2cController *i2c)
{
  i2c->CMD = I2C_CMD_STO;
  i2c_wait_done(i2c); // best-effort; nothing more to do even if this times out
}

// Probe a single 7-bit address: START + address(write) + STOP. Returns true if ACKed.
static inline bool i2c_probe(I2cController *i2c, uint8_t addr7)
{
  bool acked = i2c_start_write(i2c, (uint8_t)((addr7 << 1) | 0)); // write bit = 0
  i2c_stop(i2c);
  return acked;
}

#endif // RVX_I2C_H
