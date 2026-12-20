module      tx_top_protocol     (

    input   logic           clk                         ,
    input   logic           rst_n                       ,
    input   logic           endpoint_stalled            ,
    input   logic           pid_valid                   ,
    input   logic   [3:0]   pid_in                      ,
    input   logic   [1:0]   speed                       ,
    input   logic   [1:0]   transaction_type            ,
    input   logic   [7:0]   payload_byte                ,
    input   logic           payload_byte_valid          ,
    input   logic           endpoint_nyet               ,
    input   logic           error_detected              ,
    input   logic           send_zlp                    ,
    input   logic           send_setup_ack              ,
    input   logic           send_out_ack                ,
    input   logic           tx_ready                    ,
    input   logic           underrun                    ,
    input   logic           prev_error_detected         ,
    input   logic   [15:0]  endpoint_toggle_clr         ,

    input   logic           data_last                   ,
    input   logic           space_available             ,
    input   logic           data_available              ,
    input   logic           bt_timeout                  ,
    input   logic           in_ack_valid                ,
    input   logic   [1:0]   frame_transaction           ,
    input   logic   [3:0]   endpoint_address            ,
    input   logic           mf_start_indicator          ,

    output  logic   [7:0]   tx_byte                     ,
    output  logic           tx_byte_valid               ,
    output  logic           tx_byte_start               ,
    output  logic           tx_byte_end                 ,
    output  logic           payload_request             ,
    output  logic           payload_ready               ,
    output  logic           force_bitstuff_err

                            )                           ;


localparam  logic   [7:0]       ACK         =   8'hD2   ;
localparam  logic   [7:0]       NAK         =   8'h5A   ;
localparam  logic   [7:0]       STALL       =   8'h1E   ;
localparam  logic   [7:0]       NYET        =   8'h96   ;

localparam  logic   [3:0]       S_OUT       =   4'h1    ;
localparam  logic   [3:0]       S_IN        =   4'h9    ;
localparam  logic   [3:0]       PING        =   4'h4    ;
localparam  logic   [3:0]       SETUP       =   4'hD    ;

localparam  logic   [7:0]       DATA1       =   8'h4B   ;



logic               is_in_pid               ;
logic               is_ping_pid             ;
logic               is_in_transaction       ;

logic   [15:0]      crc16_out               ;
logic               crc_data_in_valid       ;
logic               crc_initialize          ;
logic   [7:0]       data_pid_byte           ;
logic               send_data_pid           ;
logic               send_data_packet        ;
logic               send_crc_byte0_packet   ;
logic               send_crc_byte1_packet   ;
logic               send_ack_packet         ;
logic               send_nack_packet        ;
logic               send_stall_packet       ;
logic               send_nyet_packet        ;
logic               send_zeros              ;
logic               send_data1_pid          ;
logic               init_ctrl_toggle        ;
logic               send_crc_lsb_comp       ;
logic               send_crc_msb_comp       ;


assign  is_in_pid           =   pid_in  ==  S_IN                    ;
assign  is_ping_pid         =   pid_in  ==  PING                    ;


assign  crc_data_in_valid   =   payload_byte_valid && payload_ready ;
assign  init_ctrl_toggle    =   ( pid_in  == SETUP ) && pid_valid   ; 




transmiting_controller    transmiting_controller_instance           (

            .clk                        (clk)                       ,
            .rst_n                      (rst_n)                     ,
            .endpoint_stalled           (endpoint_stalled)          ,
            .pid_valid                  (pid_valid)                 ,
            .is_pid_in_i                (is_in_pid)                 ,
            .is_pid_out_i               (send_out_ack)              ,
            .is_pid_ping                (is_ping_pid)               ,
            .speed                      (speed)                     ,
            .transaction_type           (transaction_type)          ,
            .endpoint_nyet              (endpoint_nyet)             ,
            .error_detected             (error_detected)            ,
            .data_last                  (data_last)                 ,
            .space_available            (space_available)           ,
            .data_available             (data_available)            ,
            .data_valid                 (payload_byte_valid)        ,
            .send_zlp                   (send_zlp)                  ,
            .bt_timeout                 (bt_timeout)                ,
            .send_setup_ack             (send_setup_ack)            ,
            .tx_ready                   (tx_ready)                  ,
            .underrun                   (underrun)                  ,
            .prev_error_detected        (prev_error_detected)       ,

            .send_data_pid              (send_data_pid)             ,
            .send_data_packet           (send_data_packet)          ,
            .send_crc_byte0_packet      (send_crc_byte0_packet)     ,
            .send_crc_byte1_packet      (send_crc_byte1_packet)     ,
            .send_ack_packet            (send_ack_packet)           ,
            .send_nack_packet           (send_nack_packet)          ,
            .send_stall_packet          (send_stall_packet)         ,
            .send_nyet_packet           (send_nyet_packet)          ,
            .tx_byte_valid              (tx_byte_valid)             ,
            .tx_byte_start              (tx_byte_start)             ,
            .tx_byte_end                (tx_byte_end)               ,
            .data_request               (payload_request)           ,
            .data_ready                 (payload_ready)             ,
            .crc_initialize             (crc_initialize)            ,
            .is_in_transaction          (is_in_transaction)         ,
            .send_zeros                 (send_zeros)                ,
            .send_data1_pid             (send_data1_pid)            ,
            .send_crc_lsb_comp          (send_crc_lsb_comp)         ,
            .send_crc_msb_comp          (send_crc_msb_comp)         ,
            .force_bitstuff_err         (force_bitstuff_err)


                                        )                           ;



data_pid_generator_top          data_pid_generator_instance         (


            .clk                        (clk)                       ,
            .rst_n                      (rst_n)                     ,
            .speed                      (speed)                     ,
            .transfer_type              (transaction_type)          ,
            .frame_transaction          (frame_transaction)         ,
            .mf_start_indicator         (mf_start_indicator)        ,
            .init_ctrl_toggle           (init_ctrl_toggle)          ,
            .is_in_transaction          (is_in_transaction)         ,
            .in_ack_valid               (in_ack_valid)              ,
            .endpoint_address           (endpoint_address)          ,
            .endpoint_toggle_clr        (endpoint_toggle_clr)       ,
            .data_pid                   (data_pid_byte)             

                                        )                           ;

                                        

crc_16_gen      crc16_gen_instance      (

            .clk                        (clk)                       ,
            .rst_n                      (rst_n)                     ,
            .init                       (crc_initialize)            ,
            .data_valid                 (crc_data_in_valid)         ,
            .data_in                    (payload_byte)              ,
            .crc_out                    (crc16_out)  

                                        )                           ;




always_comb
begin

    case({send_data_pid,send_data_packet,send_crc_byte0_packet,send_crc_byte1_packet,send_ack_packet,send_nack_packet,send_stall_packet,send_nyet_packet,send_data1_pid,send_zeros,send_crc_lsb_comp,send_crc_msb_comp})

        12'b1000_0000_0000      :   tx_byte     =   data_pid_byte       ;
        12'b0100_0000_0000      :   tx_byte     =   payload_byte        ;
        12'b0010_0000_0000      :   tx_byte     =   crc16_out[7:0]      ;
        12'b0001_0000_0000      :   tx_byte     =   crc16_out[15:8]     ;
        12'b0000_1000_0000      :   tx_byte     =   ACK                 ;
        12'b0000_0100_0000      :   tx_byte     =   NAK                 ;
        12'b0000_0010_0000      :   tx_byte     =   STALL               ;
        12'b0000_0001_0000      :   tx_byte     =   NYET                ;
        12'b0000_0000_1000      :   tx_byte     =   DATA1               ;
        12'b0000_0000_0100      :   tx_byte     =   8'd0                ;
        12'b0000_0000_0010      :   tx_byte     =   ~crc16_out[7:0]     ;
        12'b0000_0000_0001      :   tx_byte     =   ~crc16_out[15:8]    ;
        default                 :   tx_byte     =   8'd0                ;

    endcase

end


endmodule
        


