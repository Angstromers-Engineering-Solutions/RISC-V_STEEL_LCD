`timescale 1ns/1ns

module tb_rvx_i2c;

  reg clock = 0;
  reg reset = 1;

  always #10 clock = ~clock; // 50MHz

  reg  [4:0]  rw_address;
  wire [31:0] read_data;
  reg         read_request;
  wire        read_response;
  reg  [7:0]  write_data;
  reg  [3:0]  write_strobe;
  reg         write_request;
  wire        write_response;

  wire        scl_o, scl_oe, sda_o, sda_oe;
  reg         scl_i_drv, sda_i_drv; // slave/pullup drive
  wire        scl_line, sda_line;

  // open-drain resolution (master side)
  assign scl_line = scl_oe ? scl_o : 1'b1;
  assign sda_line = sda_oe ? sda_o : 1'bz;

  // simple pullup + slave model drives sda_line when acking
  pullup(sda_line);
  pullup(scl_line);

  wire scl_i = scl_line;
  wire sda_i = sda_line;

  rvx_i2c dut (
    .clock(clock), .reset(reset),
    .rw_address(rw_address),
    .read_data(read_data), .read_request(read_request), .read_response(read_response),
    .write_data(write_data), .write_strobe(write_strobe), .write_request(write_request), .write_response(write_response),
    .scl_o(scl_o), .scl_oe(scl_oe), .scl_i(scl_i),
    .sda_o(sda_o), .sda_oe(sda_oe), .sda_i(sda_i)
  );

  // ---- tiny task-based slave model: watches for START, addr byte, ACKs ----
  reg [7:0] slave_shift;
  integer   i;
  reg       slave_drive_sda;
  reg       slave_sda_val;

  assign sda_line = slave_drive_sda ? slave_sda_val : 1'bz;

  initial slave_drive_sda = 0;

  // Task: wait for one SCL rising edge and sample SDA
  task wait_scl_rise;
    begin
      @(posedge scl_line);
    end
  endtask

  // Register write helper
  task reg_write(input [4:0] addr, input [7:0] data);
    begin
      @(posedge clock);
      rw_address = addr; write_data = data; write_strobe = 4'b1111; write_request = 1;
      @(posedge clock);
      write_request = 0; write_strobe = 4'b0000;
      @(posedge clock);
    end
  endtask

  task reg_read(input [4:0] addr, output [31:0] data);
    begin
      @(posedge clock);
      rw_address = addr; read_request = 1;
      @(posedge clock);
      read_request = 0;
      data = read_data;
      @(posedge clock);
    end
  endtask

  reg [31:0] status;
  integer timeout;

  initial begin
    rw_address = 0; read_request = 0; write_request = 0; write_data = 0; write_strobe = 0;
    #40 reset = 0;

    // prescale small for fast sim
    reg_write(5'h00, 8'd2);

    // TXDATA = 7'h50 addr << 1 | write(0) = 8'hA0
    reg_write(5'h08, 8'hA0);
    // CMD = STA | WR = 0b00110 = 0x06
    reg_write(5'h04, 8'h06);

    // ACK the address byte as the slave: after 8 bits, drive SDA low during ACK phase
    // wait for 8 SCL pulses then ack
    for (i = 0; i < 8; i = i + 1) begin
      @(posedge scl_line);
      @(negedge scl_line);
    end
    // 9th clock = ACK slot: drive SDA low while SCL high
    @(posedge scl_line);
    slave_drive_sda = 1; slave_sda_val = 0;
    @(negedge scl_line);
    slave_drive_sda = 0;

    // poll DONE
    timeout = 0;
    status = 0;
    while (!status[0] && timeout < 2000) begin
      reg_read(5'h10, status);
      timeout = timeout + 1;
    end

    if (status[0] && !status[2])
      $display("PASS: address phase completed, ACK received (status=%b)", status);
    else
      $display("FAIL: address phase status=%b timeout=%0d", status, timeout);

    // STOP
    reg_write(5'h04, 8'h02); // CMD = STO

    timeout = 0; status = 0;
    while (!status[0] && timeout < 2000) begin
      reg_read(5'h10, status);
      timeout = timeout + 1;
    end
    $display("STOP status=%b", status);

    #200;
    $display("TB DONE");
    $finish;
  end

  initial begin
    #200000;
    $display("TIMEOUT - simulation hung");
    $finish;
  end

endmodule
