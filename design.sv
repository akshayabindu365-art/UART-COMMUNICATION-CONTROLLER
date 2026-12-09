// ============================================================
//  UART Communication Controller - design.sv
//  Parameterized UART: TX + RX + baud generator,
//  start/stop bits, optional parity, parity & framing errors
// ============================================================

// ------------------------------------------------------------
// Baud-rate generator: 16x oversampling tick
// ------------------------------------------------------------
module baud_gen #(
  parameter int CLK_FREQ  = 50_000_000,
  parameter int BAUD_RATE = 115200
)(
  input  logic clk,
  input  logic rst_n,
  output logic tick              // 1-clock pulse, 16 per bit
);
  localparam int DIV = CLK_FREQ / (BAUD_RATE * 16);
  localparam int W   = (DIV > 1) ? $clog2(DIV) : 1;

  logic [W-1:0] cnt;

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      cnt  <= '0;
      tick <= 1'b0;
    end else if (cnt == DIV-1) begin
      cnt  <= '0;
      tick <= 1'b1;
    end else begin
      cnt  <= cnt + 1'b1;
      tick <= 1'b0;
    end
  end
endmodule


// ------------------------------------------------------------
// UART Transmitter
// Frame: START(0) | DATA (LSB first) | [PARITY] | STOP(1) x N
// ------------------------------------------------------------
module uart_tx #(
  parameter int DATA_BITS  = 8,
  parameter bit PARITY_EN  = 1,
  parameter bit PARITY_ODD = 0,   // 0 = even, 1 = odd
  parameter int STOP_BITS  = 1
)(
  input  logic                 clk,
  input  logic                 rst_n,
  input  logic                 tick,
  input  logic                 tx_start,
  input  logic [DATA_BITS-1:0] tx_data,
  output logic                 tx,
  output logic                 tx_busy,
  output logic                 tx_done
);
  typedef enum logic [2:0] {IDLE, START, DATA, PARITY, STOP} state_t;
  state_t state;

  logic [3:0]                   tick_cnt;
  logic [$clog2(DATA_BITS)-1:0] bit_idx;
  logic [DATA_BITS-1:0]         shreg;
  logic                         parity_bit;
  logic [1:0]                   stop_cnt;

  assign tx_busy = (state != IDLE);

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      state      <= IDLE;
      tx         <= 1'b1;
      tick_cnt   <= '0;
      bit_idx    <= '0;
      shreg      <= '0;
      parity_bit <= 1'b0;
      stop_cnt   <= '0;
      tx_done    <= 1'b0;
    end else begin
      tx_done <= 1'b0;
      case (state)
        IDLE: begin
          tx <= 1'b1;
          if (tx_start) begin
            shreg      <= tx_data;
            parity_bit <= (^tx_data) ^ PARITY_ODD;
            tick_cnt   <= '0;
            state      <= START;
          end
        end

        START: begin
          tx <= 1'b0;
          if (tick) begin
            if (tick_cnt == 15) begin
              tick_cnt <= '0;
              bit_idx  <= '0;
              state    <= DATA;
            end else tick_cnt <= tick_cnt + 1'b1;
          end
        end

        DATA: begin
          tx <= shreg[0];
          if (tick) begin
            if (tick_cnt == 15) begin
              tick_cnt <= '0;
              shreg    <= shreg >> 1;
              if (bit_idx == DATA_BITS-1)
                state <= PARITY_EN ? PARITY : STOP;
              else
                bit_idx <= bit_idx + 1'b1;
            end else tick_cnt <= tick_cnt + 1'b1;
          end
        end

        PARITY: begin
          tx <= parity_bit;
          if (tick) begin
            if (tick_cnt == 15) begin
              tick_cnt <= '0;
              state    <= STOP;
            end else tick_cnt <= tick_cnt + 1'b1;
          end
        end

        STOP: begin
          tx <= 1'b1;
          if (tick) begin
            if (tick_cnt == 15) begin
              tick_cnt <= '0;
              if (stop_cnt == STOP_BITS-1) begin
                stop_cnt <= '0;
                tx_done  <= 1'b1;
                state    <= IDLE;
              end else stop_cnt <= stop_cnt + 1'b1;
            end else tick_cnt <= tick_cnt + 1'b1;
          end
        end

        default: state <= IDLE;
      endcase
    end
  end
endmodule


// ------------------------------------------------------------
// UART Receiver (16x oversampling, samples mid-bit)
// ------------------------------------------------------------
module uart_rx #(
  parameter int DATA_BITS  = 8,
  parameter bit PARITY_EN  = 1,
  parameter bit PARITY_ODD = 0
)(
  input  logic                 clk,
  input  logic                 rst_n,
  input  logic                 tick,
  input  logic                 rx,
  output logic [DATA_BITS-1:0] rx_data,
  output logic                 rx_valid,     // 1-clock pulse
  output logic                 parity_err,   // valid with rx_valid
  output logic                 framing_err   // valid with rx_valid
);
  typedef enum logic [2:0] {IDLE, START, DATA, PARITY, STOP, WAIT_IDLE} state_t;
  state_t state;

  // 2-FF synchronizer (rx is asynchronous)
  logic rx_meta, rx_sync;
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      rx_meta <= 1'b1;
      rx_sync <= 1'b1;
    end else begin
      rx_meta <= rx;
      rx_sync <= rx_meta;
    end
  end

  logic [3:0]                   tick_cnt;
  logic [$clog2(DATA_BITS)-1:0] bit_idx;
  logic [DATA_BITS-1:0]         shreg;
  logic                         rx_parity;

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      state       <= IDLE;
      tick_cnt    <= '0;
      bit_idx     <= '0;
      shreg       <= '0;
      rx_parity   <= 1'b0;
      rx_data     <= '0;
      rx_valid    <= 1'b0;
      parity_err  <= 1'b0;
      framing_err <= 1'b0;
    end else begin
      rx_valid <= 1'b0;
      case (state)
        IDLE: begin
          if (!rx_sync) begin            // falling edge = start bit
            tick_cnt <= '0;
            state    <= START;
          end
        end

        START: begin                     // go to middle of start bit
          if (tick) begin
            if (tick_cnt == 7) begin
              tick_cnt <= '0;
              bit_idx  <= '0;
              state    <= rx_sync ? IDLE : DATA;   // glitch -> ignore
            end else tick_cnt <= tick_cnt + 1'b1;
          end
        end

        DATA: begin
          if (tick) begin
            if (tick_cnt == 15) begin
              tick_cnt <= '0;
              shreg    <= {rx_sync, shreg[DATA_BITS-1:1]};  // LSB first
              if (bit_idx == DATA_BITS-1)
                state <= PARITY_EN ? PARITY : STOP;
              else
                bit_idx <= bit_idx + 1'b1;
            end else tick_cnt <= tick_cnt + 1'b1;
          end
        end

        PARITY: begin
          if (tick) begin
            if (tick_cnt == 15) begin
              tick_cnt  <= '0;
              rx_parity <= rx_sync;
              state     <= STOP;
            end else tick_cnt <= tick_cnt + 1'b1;
          end
        end

        STOP: begin
          if (tick) begin
            if (tick_cnt == 15) begin
              tick_cnt    <= '0;
              rx_data     <= shreg;
              rx_valid    <= 1'b1;
              framing_err <= ~rx_sync;                       // stop must be 1
              parity_err  <= PARITY_EN ?
                             (((^shreg) ^ PARITY_ODD) != rx_parity) : 1'b0;
              state       <= rx_sync ? IDLE : WAIT_IDLE;
            end else tick_cnt <= tick_cnt + 1'b1;
          end
        end

        WAIT_IDLE: begin                 // after framing error, wait for line high
          if (rx_sync) state <= IDLE;
        end

        default: state <= IDLE;
      endcase
    end
  end
endmodule


// ------------------------------------------------------------
// Top module
// ------------------------------------------------------------
module uart_top #(
  parameter int CLK_FREQ   = 50_000_000,
  parameter int BAUD_RATE  = 115200,
  parameter int DATA_BITS  = 8,
  parameter bit PARITY_EN  = 1,
  parameter bit PARITY_ODD = 0,
  parameter int STOP_BITS  = 1
)(
  input  logic                 clk,
  input  logic                 rst_n,
  // TX side
  input  logic                 tx_start,
  input  logic [DATA_BITS-1:0] tx_data,
  output logic                 tx,
  output logic                 tx_busy,
  output logic                 tx_done,
  // RX side
  input  logic                 rx,
  output logic [DATA_BITS-1:0] rx_data,
  output logic                 rx_valid,
  output logic                 parity_err,
  output logic                 framing_err
);
  logic tick;

  baud_gen #(.CLK_FREQ(CLK_FREQ), .BAUD_RATE(BAUD_RATE)) u_baud (
    .clk(clk), .rst_n(rst_n), .tick(tick)
  );

  uart_tx #(.DATA_BITS(DATA_BITS), .PARITY_EN(PARITY_EN),
            .PARITY_ODD(PARITY_ODD), .STOP_BITS(STOP_BITS)) u_tx (
    .clk(clk), .rst_n(rst_n), .tick(tick),
    .tx_start(tx_start), .tx_data(tx_data),
    .tx(tx), .tx_busy(tx_busy), .tx_done(tx_done)
  );

  uart_rx #(.DATA_BITS(DATA_BITS), .PARITY_EN(PARITY_EN),
            .PARITY_ODD(PARITY_ODD)) u_rx (
    .clk(clk), .rst_n(rst_n), .tick(tick), .rx(rx),
    .rx_data(rx_data), .rx_valid(rx_valid),
    .parity_err(parity_err), .framing_err(framing_err)
  );
endmodule
