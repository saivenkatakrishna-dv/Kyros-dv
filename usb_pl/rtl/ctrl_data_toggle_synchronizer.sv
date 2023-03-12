module  ctrl_data_toggle_synchronizer    (

    input   logic           clk                 ,
    input   logic           rst_n               ,
    input   logic           valid               ,
    input   logic           init_ctrl_toggle    ,
    input   logic           ack_valid           ,

    output  logic   [7:0]   data_pid

)       ;



localparam     [7:0]     DATA0   =   8'hc3      ;
localparam     [7:0]     DATA1   =   8'h4B      ;


logic   data_toggle_bit    ;



always_ff@(posedge clk or negedge rst_n)
begin

    if(!rst_n)
        data_toggle_bit <=  1'b1                ;

    else if(init_ctrl_toggle)
        data_toggle_bit <=  1'b1                ;

    else if(valid && ack_valid)
        data_toggle_bit <=  ~data_toggle_bit    ;

end


assign  data_pid = data_toggle_bit ? DATA1 : DATA0  ;



endmodule

