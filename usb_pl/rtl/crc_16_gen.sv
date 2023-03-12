
module crc_16_gen
(
  input  logic        clk,
  input  logic        rst_n,
  input  logic        init,
  input  logic        data_valid,
  input  logic [7:0]  data_in,
  output logic [15:0] crc_out
);

  localparam logic [15:0] CRC16_INIT = 16'hFFFF;
  localparam logic [15:0] CRC16_POLY = 16'h8005;


  function automatic logic [15:0] crc16_byte(input logic [15:0] c, input logic [7:0] d);
    logic [15:0] r;
    logic        fb;
    r = c;
    for (int i = 0; i < 8; i++) begin
      fb = r[15] ^ d[i];
      r  = {r[14:0], 1'b0};
      if (fb) r = r ^ CRC16_POLY;
    end
    return r;
  endfunction

  logic [15:0] crc_q, crc_nxt,crc_out_w;
  logic [7:0]   crc_next_msb , crc_next_lsb ;

  assign crc_nxt        = crc16_byte(crc_q, data_in);
  assign crc_out_w      = ~crc_q;
  assign crc_next_lsb   =   {crc_out_w[0],crc_out_w[1],crc_out_w[2],crc_out_w[3],crc_out_w[4],crc_out_w[5],crc_out_w[6],crc_out_w[7]} ;
  assign crc_next_msb   =   {crc_out_w[8],crc_out_w[9],crc_out_w[10],crc_out_w[11],crc_out_w[12],crc_out_w[13],crc_out_w[14],crc_out_w[15]} ;
  assign crc_out        =   {crc_next_msb,crc_next_lsb} ;

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n)          crc_q <= CRC16_INIT;
    else if (init)       crc_q <= CRC16_INIT;
    else if (data_valid) crc_q <= crc_nxt;
  end
endmodule

