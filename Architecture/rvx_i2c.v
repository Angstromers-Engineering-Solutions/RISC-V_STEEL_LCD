// ----------------------------------------------------------------------------
// Copyright (c) 2020-2025 RVX contributors
//
// This work is licensed under the MIT License, see LICENSE file for details.
// SPDX-License-Identifier: MIT
// ----------------------------------------------------------------------------
//
// rvx_i2c - Single-master I2C controller (bit-banged, clock-stretch aware)
//
// Register map (byte offsets, word-addressed like the other rvx peripherals):
//
//   0x00  I2C_PRESCALE  [7:0]   RW  Clock divider: scl_period = 4 * (PRESCALE+1) * clk_period
//   0x04  I2C_CMD       [7:0]   WO  Command register (self-clearing, see bits below)
//   0x08  I2C_TXDATA    [7:0]   RW  Byte to transmit / address+R/W byte
//   0x0C  I2C_RXDATA    [7:0]   RO  Last byte received
//   0x10  I2C_STATUS    [3:0]   RO  {arb_lost, rxack, busy, done}

module rvx_i2c (

  // Global signals
  input   wire        clock              ,
  input   wire        reset              ,

  // IO interface (matches rvx_gpio / rvx_spi style: word address, byte data)
  input   wire  [4:0]  rw_address         ,
  output  reg   [31:0] read_data          ,
  input   wire         read_request       ,
  output  reg          read_response      ,
  input   wire  [7:0]  write_data         ,
  input   wire  [3:0]  write_strobe       ,
  input   wire         write_request      ,
  output  reg          write_response     ,

  // I2C pins (open-drain, resolved at the top level)
  output  reg          scl_o              ,
  output  reg          scl_oe             ,
  input   wire         scl_i              ,
  output  reg          sda_o              ,
  output  reg          sda_oe             ,
  input   wire         sda_i

  );

  // Register offsets (word-aligned, matching rw_address[4:2])
  localparam ADDR_PRESCALE = 3'b000; // 0x00
  localparam ADDR_CMD      = 3'b001; // 0x04
  localparam ADDR_TXDATA   = 3'b010; // 0x08
  localparam ADDR_RXDATA   = 3'b011; // 0x0C
  localparam ADDR_STATUS   = 3'b100; // 0x10

  wire [2:0] reg_sel = rw_address[4:2];

  // Software-visible registers
  reg   [7:0]  prescale;
  reg   [7:0]  txdata;
  reg   [7:0]  rxdata;
  reg          busy;
  reg          done;
  reg          rxack;

  // Command bit decode (FIX 1: accept byte or word writes)
  wire         cmd_write = write_request & write_strobe[0] & (reg_sel == ADDR_CMD);
  reg   [4:0]  cmd_latched;

  localparam CMD_STA = 0;
  localparam CMD_STO = 1;
  localparam CMD_WR  = 2;
  localparam CMD_RD  = 3;
  localparam CMD_ACK = 4;

  // Clock generator: produces 4 phase ticks per SCL period
  reg   [7:0] clk_counter;
  reg   [1:0] phase;
  reg         phase_tick;

  always @(posedge clock) begin
    if (reset) begin
      clk_counter <= 8'b0;
      phase       <= 2'b0;
      phase_tick  <= 1'b0;
    end else if (busy) begin
      if (clk_counter == prescale) begin
        clk_counter <= 8'b0;
        phase       <= phase + 2'b1;
        phase_tick  <= 1'b1;
      end else begin
        clk_counter <= clk_counter + 8'b1;
        phase_tick  <= 1'b0;
      end
    end else begin
      clk_counter <= 8'b0;
      phase       <= 2'b0;
      phase_tick  <= 1'b0;
    end
  end

  // Main FSM
  localparam S_IDLE        = 4'd0;
  localparam S_START       = 4'd1;
  localparam S_SHIFT_LOW   = 4'd2;
  localparam S_SHIFT_RISE  = 4'd3;
  localparam S_SHIFT_HIGH  = 4'd4;
  localparam S_SHIFT_FALL  = 4'd5;
  localparam S_ACKBIT_LOW  = 4'd6;
  localparam S_ACKBIT_RISE = 4'd7;
  localparam S_ACKBIT_HIGH = 4'd8;
  localparam S_ACKBIT_FALL = 4'd9;
  localparam S_STOP        = 4'd10;

  reg   [3:0] state;
  reg   [2:0] bit_index;
  reg   [7:0] shift_reg;
  reg         op_is_write;
  reg         op_is_start;
  reg         op_is_stop;
  reg         send_ack;

  always @(posedge clock) begin
    if (reset) begin
      state         <= S_IDLE;
      busy          <= 1'b0;
      done          <= 1'b0;
      rxack         <= 1'b0;
      rxdata        <= 8'b0;
      scl_o         <= 1'b0;
      scl_oe        <= 1'b0;
      sda_o         <= 1'b0;
      sda_oe        <= 1'b0;
      bit_index     <= 3'b0;
      shift_reg     <= 8'b0;
      cmd_latched   <= 5'b0;
      op_is_write   <= 1'b0;
      op_is_start   <= 1'b0;
      op_is_stop    <= 1'b0;
      send_ack      <= 1'b0;
    end else begin

      // Latch a new command whenever CMD is written and the engine is idle
      if (cmd_write && !busy) begin
        cmd_latched <= write_data[4:0];
        busy        <= |write_data[4:0];
        done        <= ~|write_data[4:0];
        op_is_start <= write_data[CMD_STA];
        op_is_stop  <= write_data[CMD_STO];
        op_is_write <= write_data[CMD_WR];
        send_ack    <= write_data[CMD_ACK];
        shift_reg   <= txdata;
        bit_index   <= 3'd7;
        state       <= S_IDLE;
      end

      case (state)

        // ---------------------------------------------------------
        S_IDLE: begin
          if (busy) begin
            if (op_is_start) begin
              state <= S_START;
            end else if (op_is_write || cmd_latched[CMD_RD]) begin
              sda_oe <= op_is_write;
              sda_o  <= op_is_write ? shift_reg[7] : 1'b1;
              scl_oe <= 1'b1;
              scl_o  <= 1'b0;
              state  <= S_SHIFT_LOW;
            end else if (op_is_stop) begin
              state <= S_STOP;
            end else begin
              busy <= 1'b0;
              done <= 1'b1;
            end
          end
        end

        // ---------------------------------------------------------
        // START: pull SDA low while SCL is high, then bring SCL low
        S_START: begin
          scl_oe <= 1'b1;
          sda_oe <= 1'b1;
          if (phase_tick) begin
            case (phase)
              2'd0: begin sda_o <= 1'b1; scl_o <= 1'b1; end
              2'd1: begin sda_o <= 1'b0; end
              2'd2: begin scl_o <= 1'b0; end
              2'd3: begin
                // FIX 2: chain directly into WR/RD if requested
                op_is_start <= 1'b0;
                if (op_is_write || cmd_latched[CMD_RD]) begin
                  sda_oe <= op_is_write;
                  sda_o  <= op_is_write ? shift_reg[7] : 1'b1;
                  state  <= S_SHIFT_LOW;
                end else begin
                  busy  <= 1'b0;
                  done  <= 1'b1;
                  state <= S_IDLE;
                end
              end
            endcase
          end
        end

        // ---------------------------------------------------------
        // Shift 8 data bits
        S_SHIFT_LOW: begin
          if (phase_tick) begin
            sda_o  <= op_is_write ? shift_reg[bit_index] : 1'b1;
            sda_oe <= op_is_write;
            scl_o  <= 1'b0;
            state  <= S_SHIFT_RISE;
          end
        end

        S_SHIFT_RISE: begin
          if (phase_tick) begin
            scl_o <= 1'b1;
            state <= S_SHIFT_HIGH;
          end
        end

        S_SHIFT_HIGH: begin
          if (scl_i == 1'b0) begin
            // slave stretching the clock - hold
          end else if (phase_tick) begin
            if (!op_is_write) begin
              shift_reg[bit_index] <= sda_i;
            end
            state <= S_SHIFT_FALL;
          end
        end

        S_SHIFT_FALL: begin
          if (phase_tick) begin
            scl_o <= 1'b0;
            if (bit_index == 3'd0) begin
              rxdata <= op_is_write ? rxdata : shift_reg;
              sda_oe <= 1'b0;
              state  <= S_ACKBIT_LOW;
            end else begin
              bit_index <= bit_index - 3'd1;
              state     <= S_SHIFT_LOW;
            end
          end
        end

        // ---------------------------------------------------------
        // 9th clock: ACK/NACK bit
        S_ACKBIT_LOW: begin
          if (phase_tick) begin
            if (op_is_write) begin
              sda_oe <= 1'b0;
            end else begin
              sda_oe <= 1'b1;
              sda_o  <= ~send_ack;
            end
            state <= S_ACKBIT_RISE;
          end
        end

        S_ACKBIT_RISE: begin
          if (phase_tick) begin
            scl_o <= 1'b1;
            state <= S_ACKBIT_HIGH;
          end
        end

        S_ACKBIT_HIGH: begin
          if (scl_i == 1'b0) begin
            // clock stretch
          end else if (phase_tick) begin
            if (op_is_write) rxack <= sda_i; // 0 = ACK, 1 = NACK
            state <= S_ACKBIT_FALL;
          end
        end

        S_ACKBIT_FALL: begin
          if (phase_tick) begin
            scl_o  <= 1'b0;
            sda_oe <= 1'b0;
            busy   <= 1'b0;
            done   <= 1'b1;
            state  <= S_IDLE;
          end
        end

        // ---------------------------------------------------------
        // STOP: SDA rises while SCL is high
        S_STOP: begin
          scl_oe <= 1'b1;
          sda_oe <= 1'b1;
          if (phase_tick) begin
            case (phase)
              2'd0: begin sda_o <= 1'b0; scl_o <= 1'b0; end
              2'd1: begin scl_o <= 1'b1; end
              2'd2: begin sda_o <= 1'b1; end
              2'd3: begin
                sda_oe <= 1'b0;
                scl_oe <= 1'b0;
                busy   <= 1'b0;
                done   <= 1'b1;
                state  <= S_IDLE;
              end
            endcase
          end
        end

        default: state <= S_IDLE;

      endcase

    end
  end

  // ---------------------------------------------------------------------
  // Bus interface
  // ---------------------------------------------------------------------
  always @(posedge clock) begin
    if (reset) begin
      prescale       <= 8'd124; // ~100kHz SCL @ 50MHz
      txdata         <= 8'b0;
      read_data      <= 32'b0;
      read_response  <= 1'b0;
      write_response <= 1'b0;
    end else begin

      read_response  <= 1'b0;
      write_response <= 1'b0;

      if (read_request) begin
        case (reg_sel)
          ADDR_PRESCALE: read_data <= {24'b0, prescale};
          ADDR_TXDATA:   read_data <= {24'b0, txdata};
          ADDR_RXDATA:   read_data <= {24'b0, rxdata};
          ADDR_STATUS:   read_data <= {28'b0, 1'b0, rxack, busy, done};
          default:       read_data <= 32'b0;
        endcase
        read_response <= 1'b1;
      end

      // FIX 1: accept byte or word writes
      if (write_request && write_strobe[0]) begin
        case (reg_sel)
          ADDR_PRESCALE: prescale <= write_data;
          ADDR_TXDATA:   txdata   <= write_data;
          default: ;
        endcase
        write_response <= 1'b1;
      end

    end
  end

endmodule
