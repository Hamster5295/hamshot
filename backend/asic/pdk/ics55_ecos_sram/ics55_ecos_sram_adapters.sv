// Adapters from firtool --repl-seq-mem external memory interfaces to ICS55
// single-port SRAM macros.
//
// Firtool emits separate R0_* and W0_* ports with both clocks driven by the
// same cache clock. The cache controller guarantees that a read and a write
// are not issued in the same cycle; writes have priority in the mux below.

// Packed L1I/L1D tag+valid+dirty metadata: 256 words x 42 bits, bit-write.
module mem_ext (
  input  [7:0]  R0_addr,
  input         R0_en,
  input         R0_clk,
  output [41:0] R0_data,
  input  [7:0]  W0_addr,
  input         W0_en,
  input         W0_clk,
  input  [41:0] W0_data,
  input  [41:0] W0_mask
);
  wire [7:0]  sram_addr   = W0_en ? W0_addr : R0_addr;
  wire        sram_ce_n   = ~(R0_en | W0_en);
  wire        sram_gweb_n = ~W0_en;
  wire [41:0] sram_web_n  = ~W0_mask;

  ics55_ecos_sram_256x42_m8 u_sram (
    .MAR  (4'b0000),
    .D    (W0_data),
    .Q    (R0_data),
    .MARE (1'b0),
    .GWEB (sram_gweb_n),
    .WEB  (sram_web_n),
    .A    (sram_addr),
    .CLK  (R0_clk),
    .CEB  (sram_ce_n)
  );
endmodule

// Banked L1I data array: each 256-word x 64-bit bank uses two 256x42 macros.
module mems_0_ext (
  input  [7:0]  R0_addr,
  input         R0_en,
  input         R0_clk,
  output [63:0] R0_data,
  input  [7:0]  W0_addr,
  input         W0_en,
  input         W0_clk,
  input  [63:0] W0_data
);
  wire [7:0]  sram_addr   = W0_en ? W0_addr : R0_addr;
  wire        sram_ce_n   = ~(R0_en | W0_en);
  wire        sram_gweb_n = ~W0_en;
  wire [41:0] q_lo;
  wire [41:0] q_hi;

  ics55_ecos_sram_256x42_m8 u_lo (
    .MAR  (4'b0000),
    .D    (W0_data[41:0]),
    .Q    (q_lo),
    .MARE (1'b0),
    .GWEB (sram_gweb_n),
    .WEB  (42'b0),
    .A    (sram_addr),
    .CLK  (R0_clk),
    .CEB  (sram_ce_n)
  );
  ics55_ecos_sram_256x42_m8 u_hi (
    .MAR  (4'b0000),
    .D    ({20'b0, W0_data[63:42]}),
    .Q    (q_hi),
    .MARE (1'b0),
    .GWEB (sram_gweb_n),
    .WEB  (42'b0),
    .A    (sram_addr),
    .CLK  (R0_clk),
    .CEB  (sram_ce_n)
  );
  assign R0_data = {q_hi[21:0], q_lo};
endmodule

// L1D data array: 4096 words x 32 bits, word write.
module mem_0_ext (
  input  [11:0] R0_addr,
  input         R0_en,
  input         R0_clk,
  output [31:0] R0_data,
  input  [11:0] W0_addr,
  input         W0_en,
  input         W0_clk,
  input  [31:0] W0_data
);
  wire [11:0] sram_addr = W0_en ? W0_addr : R0_addr;
  wire        sram_ce_n = ~(R0_en | W0_en);
  wire        sram_we_n = ~W0_en;

  ics55_ecos_sram_4096x32_m16_ww u_sram (
    .MAR  (4'b0000),
    .D    (W0_data),
    .Q    (R0_data),
    .MARE (1'b0),
    .GWEB (sram_we_n),
    .A    (sram_addr),
    .CLK  (R0_clk),
    .CEB  (sram_ce_n)
  );
endmodule
