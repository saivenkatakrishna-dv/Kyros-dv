module iso_data_toggle_synchronizer (


    input   logic           clk                 ,
    input   logic           rst_n               ,
    input   logic   [1:0]   frame_transaction   ,
    input   logic   [1:0]   speed               ,
    input   logic           mf_start_indicator  ,
    input   logic           is_in_transaction   ,

    output  logic   [7:0]   data_pid        

)                                               ;



localparam     [7:0]    DATA0                   =   8'hc3       ;
localparam     [1:0]    FULL_SPEED              =   2'b01       ;

logic           is_full_speed       ;


logic   [7:0]   tran2_data_pid      ;
logic   [7:0]   tran3_data_pid      ;


assign  is_full_speed           =   speed               ==  FULL_SPEED          ;



iso_trans2_data_pid_generator   trans2_data_pid_generator   (


            .clk                    (clk)                   ,
            .rst_n                  (rst_n)                 ,
            .mf_start_indicator     (mf_start_indicator)    ,
            .is_in_transaction      (is_in_transaction)     ,
            .data_pid               (tran2_data_pid)    

                                    )                       ;



iso_trans3_data_pid_generator   trans3_data_pid_generator   (


            .clk                    (clk)                   ,
            .rst_n                  (rst_n)                 ,
            .mf_start_indicator     (mf_start_indicator)    ,
            .is_in_transaction      (is_in_transaction)     ,
            .data_pid               (tran3_data_pid)    

                                    )                       ;


always_comb
begin

    if(is_full_speed)

        data_pid    =   DATA0   ;

    else    begin

        case(frame_transaction)

            2'b00   : data_pid      =   DATA0           ;
            2'b01   : data_pid      =   tran2_data_pid  ;
            2'b10   : data_pid      =   tran3_data_pid  ;
            default : data_pid      =   DATA0           ;

        endcase

    end

end


endmodule










