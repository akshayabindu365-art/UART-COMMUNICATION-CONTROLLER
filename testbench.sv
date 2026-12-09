// ============================================================
//  UART Testbench - testbench.sv
//  1) Loopback tests  : TX output -> RX input, data compare
//  2) Error injection : bad parity, bad stop bit (framing)
// ============================================================
`timescale 1ns/1ps

module tb_uart;

  localparam int  CLK_FREQ   = 50_000_000;   // 50 MHz -> 20 ns period
  localparam int  BAUD_RATE  = 115200;
  localparam int  DATA_BITS  = 8;
  localparam bit  PARITY_EN  = 1;
  localparam bit  PARITY_ODD = 0;            // even parity
  localparam int  STOP_BITS  = 1;
  localparam int  BIT_CLKS   = (CLK_FREQ / (BAUD_RATE * 16)) * 16;

  logic clk = 0, rst_n = 0;
  logic tx_start = 0;
  logic [DATA_BITS-1:0] tx_data = '0;
  logic tx_line, tx_busy, tx_done;

  logic rx_line;
  logic rx_manual = 1'b1;   // manually driven line for error tests
  logic inject    = 1'b0;   // 0 = loopback, 1 = manual frame

  logic [DATA_BITS-1:0] rx_data;
  logic rx_valid, parity_err, framing_err;

  int errors = 0;
  int tests  = 0;

  always #10 clk = ~clk;

  assign rx_line = inject ? rx_manual : tx_line;

  uart_top #(
    .CLK_FREQ(CLK_FREQ), .BAUD_RATE(BAUD_RATE), .DATA_BITS(DATA_BITS),
    .PARITY_EN(PARITY_EN), .PARITY_ODD(PARITY_ODD), .STOP_BITS(STOP_BITS)
  ) dut (
    .clk(clk), .rst_n(rst_n),
    .tx_start(tx_start), .tx_data(tx_data),
    .tx(tx_line), .tx_busy(tx_busy), .tx_done(tx_done),
    .rx(rx_line), .rx_data(rx_data), .rx_valid(rx_valid),
    .parity_err(parity_err), .framing_err(framing_err)
  );

  // ---------- Loopback: send a byte through TX, check RX ----------
  task automatic send_byte(input logic [DATA_BITS-1:0] d);
    @(posedge clk);
    tx_data  <= d;
    tx_start <= 1'b1;
    @(posedge clk);
    tx_start <= 1'b0;

    @(posedge rx_valid);
    @(negedge clk);
    tests++;
    if (rx_data !== d || parity_err || framing_err) begin
      errors++;
      $display("[%0t] FAIL : sent 0x%02h, got 0x%02h (perr=%0b ferr=%0b)",
               $time, d, rx_data, parity_err, framing_err);
    end else
      $display("[%0t] PASS : sent 0x%02h, got 0x%02h", $time, d, rx_data);

    wait (!tx_busy);
    repeat (BIT_CLKS) @(posedge clk);
  endtask

  // ---------- Manually drive one frame on the RX line ----------
  task automatic send_raw(input logic [DATA_BITS-1:0] d,
                          input logic bad_parity,
                          input logic bad_stop);
    logic p;
    p = (^d) ^ PARITY_ODD ^ bad_parity;
    inject = 1'b1;

    rx_manual = 1'b0;                                   // start
    repeat (BIT_CLKS) @(posedge clk);
    for (int i = 0; i < DATA_BITS; i++) begin           // data, LSB first
      rx_manual = d[i];
      repeat (BIT_CLKS) @(posedge clk);
    end
    if (PARITY_EN) begin                                // parity
      rx_manual = p;
      repeat (BIT_CLKS) @(posedge clk);
    end
    rx_manual = ~bad_stop;                              // stop
    repeat (BIT_CLKS) @(posedge clk);

    rx_manual = 1'b1;                                   // back to idle
    repeat (2*BIT_CLKS) @(posedge clk);
    inject = 1'b0;
  endtask

  // ---------- Error test: expect given error flags ----------
  task automatic error_test(input logic [DATA_BITS-1:0] d,
                            input logic bad_parity,
                            input logic bad_stop);
    logic got_p, got_f;
    fork
      send_raw(d, bad_parity, bad_stop);
      begin
        @(posedge rx_valid);
        @(negedge clk);
        got_p = parity_err;
        got_f = framing_err;
      end
    join
    tests++;
    if (got_p !== bad_parity || got_f !== bad_stop) begin
      errors++;
      $display("[%0t] FAIL : error test 0x%02h expected perr=%0b ferr=%0b, got perr=%0b ferr=%0b",
               $time, d, bad_parity, bad_stop, got_p, got_f);
    end else
      $display("[%0t] PASS : error test 0x%02h -> perr=%0b ferr=%0b",
               $time, d, got_p, got_f);
  endtask

  // ---------- Main stimulus ----------
  initial begin
    $dumpfile("dump.vcd");
    $dumpvars(0, tb_uart);

    repeat (5) @(posedge clk);
    rst_n = 1'b1;
    repeat (5) @(posedge clk);

    $display("---- Loopback tests ----");
    send_byte(8'h55);
    send_byte(8'hA5);
    send_byte(8'h00);
    send_byte(8'hFF);
    send_byte(8'h3C);
    repeat (5) send_byte($urandom_range(0, 255));

    $display("---- Error injection tests ----");
    error_test(8'h5A, 1'b0, 1'b0);   // good frame
    error_test(8'h5A, 1'b1, 1'b0);   // parity error
    error_test(8'hC3, 1'b0, 1'b1);   // framing error

    $display("----------------------------------------");
    if (errors == 0)
      $display("ALL %0d TESTS PASSED", tests);
    else
      $display("%0d of %0d TESTS FAILED", errors, tests);
    $display("----------------------------------------");
    $finish;
  end

  // Timeout watchdog
  initial begin
    #20_000_000;
    $display("TIMEOUT - simulation stuck");
    $finish;
  end

endmodule
