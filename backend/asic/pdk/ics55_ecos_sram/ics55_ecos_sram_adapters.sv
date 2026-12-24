// Adapters from firtool --repl-seq-mem external memory interfaces to ICS55
// single-port SRAM macros.
//
// Firtool emits separate R0_* and W0_* ports with both clocks driven by the
// same cache clock. The cache controller guarantees that a read and a write
// are not issued in the same cycle; writes have priority in the mux below.

module mem_ext (
  input  [10:0] R0_addr,
  input         R0_en,
  input         R0_clk,
  output [63:0] R0_data,
  input  [10:0] W0_addr,
  input         W0_en,
  input         W0_clk,
  input  [63:0] W0_data
);
  wire [10:0] sram_addr = W0_en ? W0_addr : R0_addr;
  wire        sram_ce_n = ~(R0_en | W0_en);
  wire        sram_we_n = ~W0_en;

  ics55_ecos_sram_2048x64_m8_ww u_sram (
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
