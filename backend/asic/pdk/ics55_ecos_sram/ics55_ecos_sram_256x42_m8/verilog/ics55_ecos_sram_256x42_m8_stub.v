`resetall
`timescale 10ps/1ps
`celldefine

module ics55_ecos_sram_256x42_m8 (
`ifdef POWER_PIN
    VSS,
    VDD,
`endif
    MAR,
    D,
    Q,
    MARE,
    GWEB,
    A,
    WEB,
    CLK,
    CEB
  );


  input [7:0] A;
  input CEB;
  input CLK;
  input [41:0] D;
  input GWEB;
  input [3:0] MAR;
  input MARE;
  input [41:0] WEB;
  output [41:0] Q;
`ifdef POWER_PIN
  inout VSS;
  supply0 VSS;
  inout VDD;
  supply1 VDD;
`endif



endmodule
`endcelldefine



