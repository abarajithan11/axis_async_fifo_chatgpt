// axis_async_fifo.sv
// AXI-Stream Asynchronous FIFO (CDC via Gray pointers), XSIM-friendly
// - Supports: TDATA/TKEEP/TLAST/TUSER
// - DEPTH must be a power of 2
// - Read side uses registered prefetch (synchronous read)
`timescale 1ns/1ps

interface axis_if #(
  parameter int DATA_W = 32,
  parameter int KEEP_W = DATA_W/8,
  parameter int USER_W = 1
);
  logic                 tvalid;
  logic                 tready;
  logic [DATA_W-1:0]    tdata;
  logic [KEEP_W-1:0]    tkeep;
  logic                 tlast;
  logic [USER_W-1:0]    tuser;

  modport master (output tvalid, output tdata, output tkeep, output tlast, output tuser,
                  input  tready);
  modport slave  (input  tvalid, input  tdata, input  tkeep, input  tlast, input  tuser,
                  output tready);
endinterface

module axis_async_fifo #(
  parameter int DATA_W = 32,
  parameter int KEEP_W = DATA_W/8,
  parameter int USER_W = 1,
  parameter int DEPTH  = 16  // power of 2
)(
  // S-axis (write) clock domain
  input  logic                 s_clk,
  input  logic                 s_rst_n,
  axis_if.slave                s_axis,

  // M-axis (read) clock domain
  input  logic                 m_clk,
  input  logic                 m_rst_n,
  axis_if.master               m_axis
);
  // -------------------------
  // Types & params
  // -------------------------
  typedef struct packed {
    logic [DATA_W-1:0] data;
    logic [KEEP_W-1:0] keep;
    logic              last;
    logic [USER_W-1:0] user;
  } payload_t;

  localparam int ADDR_W = $clog2(DEPTH);
  typedef logic [ADDR_W:0] ptr_t; // +1 MSB for full/empty

  // -------------------------
  // Memory (simple array; for FPGA infer a true dual-port RAM if needed)
  // -------------------------
  payload_t mem [DEPTH];

  // -------------------------
  // Pointers & synchronizers
  // -------------------------
  ptr_t wptr_bin, wptr_gray;
  ptr_t rptr_bin, rptr_gray;

  // Cross-domain sync (Gray)
  ptr_t wptr_gray_mclk_q1, wptr_gray_mclk_q2;
  ptr_t rptr_gray_sclk_q1, rptr_gray_sclk_q2;

  // -------------------------
  // Helper functions
  // -------------------------
  function automatic ptr_t bin2gray(ptr_t b);
    return (b >> 1) ^ b;
  endfunction

  function automatic ptr_t gray2bin(ptr_t g);
    ptr_t b;
    int   k;
    b[ADDR_W] = g[ADDR_W];
    for (k = ADDR_W-1; k >= 0; k--) begin
      b[k] = b[k+1] ^ g[k];
    end
    return b;
  endfunction

  // -------------------------
  // WRITE DOMAIN (s_clk)
  // -------------------------
  wire push;
  ptr_t rptr_gray_sclk;
  ptr_t rptr_bin_sclk;
  logic full;

  assign push           = s_axis.tvalid & s_axis.tready;
  assign rptr_gray_sclk = rptr_gray_sclk_q2;
  assign rptr_bin_sclk  = gray2bin(rptr_gray_sclk);

  // Full when MSBs differ and lower bits equal
  always_comb begin
    full = ((wptr_bin[ADDR_W]     != rptr_bin_sclk[ADDR_W]) &&
            (wptr_bin[ADDR_W-1:0] == rptr_bin_sclk[ADDR_W-1:0]));
  end
  assign s_axis.tready = ~full;

  // Write pointer + memory write
  always_ff @(posedge s_clk or negedge s_rst_n) begin
    if (!s_rst_n) begin
      wptr_bin  <= '0;
      wptr_gray <= '0;
    end else begin
      if (push) begin
        mem[wptr_bin[ADDR_W-1:0]] <= '{data:s_axis.tdata, keep:s_axis.tkeep,
                                       last:s_axis.tlast, user:s_axis.tuser};
        wptr_bin  <= wptr_bin + 1;
        wptr_gray <= bin2gray(wptr_bin + 1);
      end
    end
  end

  // Sync read pointer (Gray) into s_clk
  always_ff @(posedge s_clk or negedge s_rst_n) begin
    if (!s_rst_n) begin
      rptr_gray_sclk_q1 <= '0;
      rptr_gray_sclk_q2 <= '0;
    end else begin
      rptr_gray_sclk_q1 <= rptr_gray;
      rptr_gray_sclk_q2 <= rptr_gray_sclk_q1;
    end
  end

  // -------------------------
  // READ DOMAIN (m_clk) - synchronous prefetch buffer
  // -------------------------
  wire pop;
  ptr_t wptr_gray_mclk;
  ptr_t wptr_bin_mclk;
  logic empty;

  assign pop            = m_axis.tvalid & m_axis.tready;
  assign wptr_gray_mclk = wptr_gray_mclk_q2;
  assign wptr_bin_mclk  = gray2bin(wptr_gray_mclk);
  assign empty          = (rptr_bin == wptr_bin_mclk);

  // Output register & valid
  payload_t data_q;
  logic     vld_q;
  logic     do_prefetch;

  assign m_axis.tvalid = vld_q;
  assign m_axis.tdata  = data_q.data;
  assign m_axis.tkeep  = data_q.keep;
  assign m_axis.tlast  = data_q.last;
  assign m_axis.tuser  = data_q.user;

  always_comb begin
    do_prefetch = (!vld_q) && (!empty);
  end

  always_ff @(posedge m_clk or negedge m_rst_n) begin
    if (!m_rst_n) begin
      rptr_bin  <= '0;
      rptr_gray <= '0;
      data_q    <= '0;
      vld_q     <= 1'b0;
    end else begin
      // Consume current output when handshaked
      if (vld_q && m_axis.tready) begin
        vld_q     <= 1'b0;
        rptr_bin  <= rptr_bin + 1;
        rptr_gray <= bin2gray(rptr_bin + 1);
      end

      // Prefetch next word if we don't have valid data and FIFO not empty
      if (do_prefetch) begin
        data_q <= mem[rptr_bin[ADDR_W-1:0]];
        vld_q  <= 1'b1;
      end
    end
  end

  // Sync write pointer (Gray) into m_clk
  always_ff @(posedge m_clk or negedge m_rst_n) begin
    if (!m_rst_n) begin
      wptr_gray_mclk_q1 <= '0;
      wptr_gray_mclk_q2 <= '0;
    end else begin
      wptr_gray_mclk_q1 <= wptr_gray;
      wptr_gray_mclk_q2 <= wptr_gray_mclk_q1;
    end
  end

`ifndef SYNTHESIS
  // AXIS: once tvalid asserted, hold until handshake
  property hold_valid_until_ready(clk, rstn, vld, rdy);
    @(posedge clk) disable iff(!rstn)
      vld |-> (vld throughout (!rdy));
  endproperty
  // Source side (user drives s_axis – assertion here is advisory)
  // assert property (hold_valid_until_ready(s_clk, s_rst_n, s_axis.tvalid, s_axis.tready));
  // DUT output side
  assert property (hold_valid_until_ready(m_clk, m_rst_n, m_axis.tvalid, m_axis.tready));
`endif

endmodule
