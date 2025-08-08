// tb_axis_async_fifo.sv
`timescale 1ns/1ps

module tb_axis_async_fifo;
  // -------------------------
  // Params
  // -------------------------
  localparam int DATA_W = 32;
  localparam int KEEP_W = DATA_W/8;
  localparam int USER_W = 4;
  localparam int DEPTH  = 32;
  localparam int N_TXN  = 200;

  // -------------------------
  // Clocks / resets
  // -------------------------
  logic s_clk=0, m_clk=0;
  logic s_rst_n=0, m_rst_n=0;

  always #3.5  s_clk = ~s_clk;  // ~143 MHz
  always #5.0  m_clk = ~m_clk;  // 100 MHz

  // -------------------------
  // AXIS interfaces
  // -------------------------
  // NOTE: axis_if is defined in axis_async_fifo.sv (compiled together)
  axis_if #(.DATA_W(DATA_W), .KEEP_W(KEEP_W), .USER_W(USER_W)) s_axis();
  axis_if #(.DATA_W(DATA_W), .KEEP_W(KEEP_W), .USER_W(USER_W)) m_axis();

  // -------------------------
  // DUT
  // -------------------------
  axis_async_fifo #(
    .DATA_W(DATA_W), .KEEP_W(KEEP_W), .USER_W(USER_W), .DEPTH(DEPTH)
  ) dut (
    .s_clk(s_clk), .s_rst_n(s_rst_n), .s_axis(s_axis),
    .m_clk(m_clk), .m_rst_n(m_rst_n), .m_axis(m_axis)
  );

  // -------------------------
  // Types & queues
  // -------------------------
  typedef struct packed {
    logic [DATA_W-1:0] data;
    logic [KEEP_W-1:0] keep;
    logic              last;
    logic [USER_W-1:0] user;
  } beat_t;

  beat_t exp_q[$];
  beat_t got_q[$];
  bit driver_done;

  // -------------------------
  // Reset sequence
  // -------------------------
  initial begin
    s_rst_n = 0; m_rst_n = 0;
    s_axis.tvalid = 0;
    s_axis.tdata  = '0;
    s_axis.tkeep  = '0;
    s_axis.tlast  = 0;
    s_axis.tuser  = '0;
    m_axis.tready = 0;

    repeat (5) @(posedge s_clk);
    repeat (3) @(posedge m_clk);
    s_rst_n = 1; m_rst_n = 1;
  end

  // -------------------------
  // Driver task
  // -------------------------
  task automatic driver();
    int pkt;
    int length;
    logic [USER_W-1:0] user;
    int i;
    beat_t b;
    driver_done = 0;

    // Wait for reset deassert
    @(posedge s_clk);
    wait (s_rst_n == 1);
    @(posedge s_clk);

    for (pkt = 0; pkt < N_TXN; pkt++) begin
      length = $urandom_range(1,8);
      user   = $urandom;

      for (i = 0; i < length; i++) begin
        b.data = $urandom();
        b.keep = {KEEP_W{1'b1}};
        b.last = (i == length-1);
        b.user = user;

        s_axis.tvalid <= 1;
        s_axis.tdata  <= b.data;
        s_axis.tkeep  <= b.keep;
        s_axis.tlast  <= b.last;
        s_axis.tuser  <= b.user;

        // Wait for handshake
        do @(posedge s_clk); while (!s_axis.tready);

        exp_q.push_back(b);
      end
      // Deassert between packets
      s_axis.tvalid <= 0;
      @(posedge s_clk);
    end
    driver_done = 1;
  endtask

  // -------------------------
  // Sink task (random backpressure)
  // -------------------------
  task automatic sink();
    int rnd;
    beat_t b;

    @(posedge m_clk);
    wait (m_rst_n == 1);
    @(posedge m_clk);

    forever begin
      rnd = $urandom_range(0,3);
      m_axis.tready <= (rnd != 0); // ~75% ready
      @(posedge m_clk);
      if (m_axis.tvalid && m_axis.tready) begin
        b.data = m_axis.tdata;
        b.keep = m_axis.tkeep;
        b.last = m_axis.tlast;
        b.user = m_axis.tuser;
        got_q.push_back(b);
      end
    end
  endtask

// -------------------------
// Scoreboard + finish (cycle-based, no $time math)
// -------------------------
initial begin
  int idle_cycles;        // counts cycles with no new beats observed
  int max_wait_cycles;    // absolute timeout in m_clk cycles
  int mclk_cycles;        // free-running cycle count
  bit driver_done;        // set by driver when it queued all packets
  int i;

  // defaults
  idle_cycles     = 0;
  mclk_cycles     = 0;
  max_wait_cycles = 200_000;  // ~2 ms at 100 MHz

  // start driver & sink
  fork
    // driver task with "done" flag
    begin : DRIVER_WRAPPER
      driver_done = 0;
      driver();
      driver_done = 1;
    end
    sink();
  join_none

  // progress & completion monitor
  forever begin
    @(posedge m_clk);
    mclk_cycles++;

    // If driver finished and counts match, start idling out
    if (driver_done && (exp_q.size() == got_q.size()) && (exp_q.size() != 0))
      idle_cycles++;
    else
      idle_cycles = 0;

    // Optional progress print every 10,000 m_clk cycles (~100 us)
    if ((mclk_cycles % 10_000) == 0) begin
      $display("[mclk %0d] exp=%0d got=%0d tvalid=%0b tready=%0b driver_done=%0b",
               mclk_cycles, exp_q.size(), got_q.size(), m_axis.tvalid, m_axis.tready, driver_done);
    end

    // Finish when we've been idle (no new beats) for a bit after driver finished
    if (idle_cycles > 500) begin
      break;
    end

    // Hard timeout
    if (mclk_cycles > max_wait_cycles) begin
      $fatal(1, "Timeout: exp=%0d got=%0d (driver_done=%0b).", exp_q.size(), got_q.size(), driver_done);
    end
  end

  // Final equality check
  if (exp_q.size() != got_q.size())
    $fatal(1, "Count mismatch: exp %0d, got %0d", exp_q.size(), got_q.size());

  for (i = 0; i < exp_q.size(); i++) begin
    if (exp_q[i] !== got_q[i]) begin
      $display("Mismatch @%0d exp=%p got=%p", i, exp_q[i], got_q[i]);
      $fatal(1, "Scoreboard mismatch");
    end
  end

  $display("PASS: %0d beats checked", exp_q.size());
  $finish;
end


  // Simple protocol assertion for DUT output side
  property hold_valid_until_ready;
    @(posedge m_clk) disable iff(!m_rst_n)
      m_axis.tvalid |-> (m_axis.tvalid throughout (!m_axis.tready));
  endproperty
  assert property (hold_valid_until_ready);

endmodule
