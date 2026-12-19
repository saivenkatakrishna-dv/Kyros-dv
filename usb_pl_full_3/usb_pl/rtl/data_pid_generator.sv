module      data_pid_generator   (


    input   logic           clk                         ,
    input   logic           rst_n                       ,
    input   logic   [1:0]   speed                       ,
    input   logic   [1:0]   transfer_type               ,
    input   logic   [1:0]   frame_transaction           ,
    input   logic           mf_start_indicator          ,
    input   logic           init_ctrl_toggle            ,
    input   logic           is_in_transaction           ,
    input   logic           in_ack_valid                ,
    input   logic           init_toggle_bit             ,

    output  logic   [7:0]   data_pid            

)                                                       ;


localparam  logic   [1:0]   CONTROL_TRANSFER        =   2'b00       ;
localparam  logic   [1:0]   BULK_TRANSFER           =   2'b01       ;
localparam  logic   [1:0]   INTERRUPT_TRANSFER      =   2'b10       ;
localparam  logic   [1:0]   ISOCHRONOUS_TRANSFER    =   2'b11       ;


logic           is_bulk_transfer        ;
logic           is_control_transfer     ;
logic           is_interrupt_transfer   ;

logic   [7:0]   bulk_data_pid           ;
logic   [7:0]   control_data_pid        ;
logic   [7:0]   interrupt_data_pid      ;
logic   [7:0]   iso_data_pid            ;



assign  is_bulk_transfer        =   (   transfer_type   ==  BULK_TRANSFER           )   ;
assign  is_control_transfer     =   (   transfer_type   ==  CONTROL_TRANSFER        )   ;
assign  is_interrupt_transfer   =   (   transfer_type   ==  INTERRUPT_TRANSFER      )   ;




data_toggle_synchronizer    bulk_toggle_synchronizer        (

            .clk                (clk)                       ,
            .rst_n              (rst_n)                     ,
            .valid              (is_bulk_transfer)          ,
            .ack_valid          (in_ack_valid)              ,
            .init_toggle_bit    (init_toggle_bit)           ,
            .data_pid           (bulk_data_pid) 

                                )                           ;



data_toggle_synchronizer    interrupt_toggle_synchronizer   (

            .clk                (clk)                       ,
            .rst_n              (rst_n)                     ,
            .valid              (is_interrupt_transfer)     ,
            .ack_valid          (in_ack_valid)              ,
            .init_toggle_bit    (init_toggle_bit)           ,
            .data_pid           (interrupt_data_pid) 

                                )                           ;


 
ctrl_data_toggle_synchronizer   ctrl_toggle_synchronizer    (

            .clk                (clk)                       ,
            .rst_n              (rst_n)                     ,
            .valid              (is_control_transfer)       ,
            .init_ctrl_toggle   (init_ctrl_toggle)          ,
            .ack_valid          (in_ack_valid)              ,
            .data_pid           (control_data_pid) 

                                )                           ;


 
iso_data_toggle_synchronizer    iso_togle_synchronzer       (


            .clk                (clk)                       ,
            .rst_n              (rst_n)                     ,
            .frame_transaction  (frame_transaction)         ,
            .speed              (speed)                     ,
            .mf_start_indicator (mf_start_indicator)        ,
            .is_in_transaction  (is_in_transaction)         ,
            .data_pid           (iso_data_pid)            

                                )                           ;



always_comb
begin

    case(transfer_type)

        BULK_TRANSFER       :   data_pid    =   bulk_data_pid       ;
        CONTROL_TRANSFER    :   data_pid    =   control_data_pid    ;
        INTERRUPT_TRANSFER  :   data_pid    =   interrupt_data_pid  ;
        ISOCHRONOUS_TRANSFER:   data_pid    =   iso_data_pid        ;

    endcase

end



endmodule                                
                                
                                







