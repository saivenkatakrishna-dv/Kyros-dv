module      data_toggle_synchronizer            (

    input   logic           clk                 ,
    input   logic           rst_n               ,
    input   logic           valid               ,
    input   logic           ack_valid           ,
    input   logic           init_toggle_bit     ,

    output  logic   [7:0]   data_pid

)                                               ;


localparam     [7:0]     DATA0   =   8'hc3      ;
localparam     [7:0]     DATA1   =   8'h4B      ;


logic   data_toggle_bit    ;


always_ff@(posedge clk or negedge rst_n)
begin

    if(!rst_n)
        data_toggle_bit <=  1'b0                ;

    else if(init_toggle_bit)
        data_toggle_bit <=  1'b0                ;

    else if(valid && ack_valid)
        data_toggle_bit <=  ~data_toggle_bit    ;

end



assign  data_pid = data_toggle_bit ? DATA1 : DATA0  ;



endmodule

