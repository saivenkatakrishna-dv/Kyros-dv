module      data_pid_generator_top                      (

    input   logic           clk                         ,
    input   logic           rst_n                       ,
    input   logic   [1:0]   speed                       ,
    input   logic   [1:0]   transfer_type               ,
    input   logic   [1:0]   frame_transaction           ,
    input   logic           in_ack_valid                ,
    input   logic           mf_start_indicator          ,
    input   logic           init_ctrl_toggle            ,
    input   logic           is_in_transaction           ,
    input   logic   [3:0]   endpoint_address            ,
    input   logic   [15:0]  endpoint_toggle_clr         ,

    output  logic   [7:0]   data_pid            

                    )                                   ;



localparam  logic   [3:0]   EP0     =   4'd0            ;
localparam  logic   [3:0]   EP1     =   4'd1            ;
localparam  logic   [3:0]   EP2     =   4'd2            ;
localparam  logic   [3:0]   EP3     =   4'd3            ;
localparam  logic   [3:0]   EP4     =   4'd4            ;
localparam  logic   [3:0]   EP5     =   4'd5            ;
localparam  logic   [3:0]   EP6     =   4'd6            ;
localparam  logic   [3:0]   EP7     =   4'd7            ;
localparam  logic   [3:0]   EP8     =   4'd8            ;
localparam  logic   [3:0]   EP9     =   4'd9            ;
localparam  logic   [3:0]   EP10    =   4'd10           ;
localparam  logic   [3:0]   EP11    =   4'd11           ;
localparam  logic   [3:0]   EP12    =   4'd12           ;
localparam  logic   [3:0]   EP13    =   4'd13           ;
localparam  logic   [3:0]   EP14    =   4'd14           ;
localparam  logic   [3:0]   EP15    =   4'd15           ;




logic           is_ep0_valid        ;
logic           is_ep1_valid        ;
logic           is_ep2_valid        ;
logic           is_ep3_valid        ;
logic           is_ep4_valid        ;
logic           is_ep5_valid        ;
logic           is_ep6_valid        ;
logic           is_ep7_valid        ;
logic           is_ep8_valid        ;
logic           is_ep9_valid        ;
logic           is_ep10_valid       ;
logic           is_ep11_valid       ;
logic           is_ep12_valid       ;
logic           is_ep13_valid       ;
logic           is_ep14_valid       ;
logic           is_ep15_valid       ;


logic   [7:0]   ep0_data_pid        ;   
logic   [7:0]   ep1_data_pid        ;
logic   [7:0]   ep2_data_pid        ;
logic   [7:0]   ep3_data_pid        ;
logic   [7:0]   ep4_data_pid        ;
logic   [7:0]   ep5_data_pid        ;
logic   [7:0]   ep6_data_pid        ;
logic   [7:0]   ep7_data_pid        ;
logic   [7:0]   ep8_data_pid        ;
logic   [7:0]   ep9_data_pid        ;
logic   [7:0]   ep10_data_pid       ;
logic   [7:0]   ep11_data_pid       ;
logic   [7:0]   ep12_data_pid       ;
logic   [7:0]   ep13_data_pid       ;
logic   [7:0]   ep14_data_pid       ;
logic   [7:0]   ep15_data_pid       ;

logic           ep0_in_transaction  ;
logic           ep1_in_transaction  ;
logic           ep2_in_transaction  ;
logic           ep3_in_transaction  ;
logic           ep4_in_transaction  ;
logic           ep5_in_transaction  ;
logic           ep6_in_transaction  ;
logic           ep7_in_transaction  ;
logic           ep8_in_transaction  ;
logic           ep9_in_transaction  ;
logic           ep10_in_transaction ;
logic           ep11_in_transaction ;
logic           ep12_in_transaction ;
logic           ep13_in_transaction ;
logic           ep14_in_transaction ;
logic           ep15_in_transaction ;



assign  is_ep0_valid        =   ( endpoint_address  ==  EP0 )   && in_ack_valid         ;
assign  is_ep1_valid        =   ( endpoint_address  ==  EP1 )   && in_ack_valid         ;
assign  is_ep2_valid        =   ( endpoint_address  ==  EP2 )   && in_ack_valid         ;
assign  is_ep3_valid        =   ( endpoint_address  ==  EP3 )   && in_ack_valid         ;
assign  is_ep4_valid        =   ( endpoint_address  ==  EP4 )   && in_ack_valid         ;
assign  is_ep5_valid        =   ( endpoint_address  ==  EP5 )   && in_ack_valid         ;
assign  is_ep6_valid        =   ( endpoint_address  ==  EP6 )   && in_ack_valid         ;
assign  is_ep7_valid        =   ( endpoint_address  ==  EP7 )   && in_ack_valid         ;
assign  is_ep8_valid        =   ( endpoint_address  ==  EP8 )   && in_ack_valid         ;
assign  is_ep9_valid        =   ( endpoint_address  ==  EP9 )   && in_ack_valid         ;
assign  is_ep10_valid       =   ( endpoint_address  ==  EP10)   && in_ack_valid         ;
assign  is_ep11_valid       =   ( endpoint_address  ==  EP11)   && in_ack_valid         ;
assign  is_ep12_valid       =   ( endpoint_address  ==  EP12)   && in_ack_valid         ;
assign  is_ep13_valid       =   ( endpoint_address  ==  EP13)   && in_ack_valid         ;
assign  is_ep14_valid       =   ( endpoint_address  ==  EP14)   && in_ack_valid         ;
assign  is_ep15_valid       =   ( endpoint_address  ==  EP15)   && in_ack_valid         ;


assign  ep0_in_transaction  =   ( endpoint_address  ==  EP0 )   && is_in_transaction    ;
assign  ep1_in_transaction  =   ( endpoint_address  ==  EP1 )   && is_in_transaction    ;
assign  ep2_in_transaction  =   ( endpoint_address  ==  EP2 )   && is_in_transaction    ;
assign  ep3_in_transaction  =   ( endpoint_address  ==  EP3 )   && is_in_transaction    ;
assign  ep4_in_transaction  =   ( endpoint_address  ==  EP4 )   && is_in_transaction    ;
assign  ep5_in_transaction  =   ( endpoint_address  ==  EP5 )   && is_in_transaction    ;
assign  ep6_in_transaction  =   ( endpoint_address  ==  EP6 )   && is_in_transaction    ;
assign  ep7_in_transaction  =   ( endpoint_address  ==  EP7 )   && is_in_transaction    ;
assign  ep8_in_transaction  =   ( endpoint_address  ==  EP8 )   && is_in_transaction    ;
assign  ep9_in_transaction  =   ( endpoint_address  ==  EP9 )   && is_in_transaction    ;
assign  ep10_in_transaction =   ( endpoint_address  ==  EP10)   && is_in_transaction    ;
assign  ep11_in_transaction =   ( endpoint_address  ==  EP11)   && is_in_transaction    ;
assign  ep12_in_transaction =   ( endpoint_address  ==  EP12)   && is_in_transaction    ;
assign  ep13_in_transaction =   ( endpoint_address  ==  EP13)   && is_in_transaction    ;
assign  ep14_in_transaction =   ( endpoint_address  ==  EP14)   && is_in_transaction    ;
assign  ep15_in_transaction =   ( endpoint_address  ==  EP15)   && is_in_transaction    ;


data_pid_generator      ep0_data_pid_generator_instance             (


            .clk                        (clk)                       ,
            .rst_n                      (rst_n)                     ,
            .speed                      (speed)                     ,
            .transfer_type              (transfer_type)             ,
            .frame_transaction          (frame_transaction)         ,
            .mf_start_indicator         (mf_start_indicator)        ,
            .init_ctrl_toggle           (init_ctrl_toggle)          ,
            .is_in_transaction          (ep0_in_transaction)        ,
            .in_ack_valid               (is_ep0_valid)              ,
            .init_toggle_bit            (endpoint_toggle_clr[0])    ,
            .data_pid                   (ep0_data_pid)   

                                        )                           ;


data_pid_generator      ep1_data_pid_generator_instance             (


            .clk                        (clk)                       ,
            .rst_n                      (rst_n)                     ,
            .speed                      (speed)                     ,
            .transfer_type              (transfer_type)             ,
            .frame_transaction          (frame_transaction)         ,
            .mf_start_indicator         (mf_start_indicator)        ,
            .init_ctrl_toggle           (init_ctrl_toggle)          ,
            .is_in_transaction          (ep1_in_transaction)        ,
            .in_ack_valid               (is_ep1_valid)              ,
            .init_toggle_bit            (endpoint_toggle_clr[1])    ,
            .data_pid                   (ep1_data_pid)   

                                        )                           ;


data_pid_generator      ep2_data_pid_generator_instance             (


            .clk                        (clk)                       ,
            .rst_n                      (rst_n)                     ,
            .speed                      (speed)                     ,
            .transfer_type              (transfer_type)             ,
            .frame_transaction          (frame_transaction)         ,
            .is_in_transaction          (ep2_in_transaction)        ,
            .mf_start_indicator         (mf_start_indicator)        ,
            .init_ctrl_toggle           (init_ctrl_toggle)          ,
            .in_ack_valid               (is_ep2_valid)              ,
            .init_toggle_bit            (endpoint_toggle_clr[2])    ,
            .data_pid                   (ep2_data_pid)   

                                        )                           ;


data_pid_generator      ep3_data_pid_generator_instance             (


            .clk                        (clk)                       ,
            .rst_n                      (rst_n)                     ,
            .speed                      (speed)                     ,
            .transfer_type              (transfer_type)             ,
            .frame_transaction          (frame_transaction)         ,
            .mf_start_indicator         (mf_start_indicator)        ,
            .init_ctrl_toggle           (init_ctrl_toggle)          ,
            .is_in_transaction          (ep3_in_transaction)        ,
            .in_ack_valid               (is_ep3_valid)              ,
            .init_toggle_bit            (endpoint_toggle_clr[3])    ,
            .data_pid                   (ep3_data_pid)   

                                        )                           ;


data_pid_generator      ep4_data_pid_generator_instance             (


            .clk                        (clk)                       ,
            .rst_n                      (rst_n)                     ,
            .speed                      (speed)                     ,
            .transfer_type              (transfer_type)             ,
            .frame_transaction          (frame_transaction)         ,
            .mf_start_indicator         (mf_start_indicator)        ,
            .init_ctrl_toggle           (init_ctrl_toggle)          ,
            .is_in_transaction          (ep4_in_transaction)        ,
            .in_ack_valid               (is_ep4_valid)              ,
            .init_toggle_bit            (endpoint_toggle_clr[4])    ,
            .data_pid                   (ep4_data_pid)   

                                        )                           ;


data_pid_generator      ep5_data_pid_generator_instance             (


            .clk                        (clk)                       ,
            .rst_n                      (rst_n)                     ,
            .speed                      (speed)                     ,
            .transfer_type              (transfer_type)             ,
            .frame_transaction          (frame_transaction)         ,
            .mf_start_indicator         (mf_start_indicator)        ,
            .init_ctrl_toggle           (init_ctrl_toggle)          ,
            .is_in_transaction          (ep5_in_transaction)        ,
            .in_ack_valid               (is_ep5_valid)              ,
            .init_toggle_bit            (endpoint_toggle_clr[5])    ,
            .data_pid                   (ep5_data_pid)   

                                        )                           ;
                                        


data_pid_generator      ep6_data_pid_generator_instance             (


            .clk                        (clk)                       ,
            .rst_n                      (rst_n)                     ,
            .speed                      (speed)                     ,
            .transfer_type              (transfer_type)             ,
            .frame_transaction          (frame_transaction)         ,
            .mf_start_indicator         (mf_start_indicator)        ,
            .init_ctrl_toggle           (init_ctrl_toggle)          ,
            .is_in_transaction          (ep6_in_transaction)        ,
            .in_ack_valid               (is_ep6_valid)              ,
            .init_toggle_bit            (endpoint_toggle_clr[6])    ,
            .data_pid                   (ep6_data_pid)   

                                        )                           ;


data_pid_generator      ep7_data_pid_generator_instance             (


            .clk                        (clk)                       ,
            .rst_n                      (rst_n)                     ,
            .speed                      (speed)                     ,
            .transfer_type              (transfer_type)             ,
            .frame_transaction          (frame_transaction)         ,
            .mf_start_indicator         (mf_start_indicator)        ,
            .init_ctrl_toggle           (init_ctrl_toggle)          ,
            .is_in_transaction          (ep7_in_transaction)        ,
            .in_ack_valid               (is_ep7_valid)              ,
            .init_toggle_bit            (endpoint_toggle_clr[7])    ,
            .data_pid                   (ep7_data_pid)   

                                        )                           ;


data_pid_generator      ep8_data_pid_generator_instance             (


            .clk                        (clk)                       ,
            .rst_n                      (rst_n)                     ,
            .speed                      (speed)                     ,
            .transfer_type              (transfer_type)             ,
            .frame_transaction          (frame_transaction)         ,
            .mf_start_indicator         (mf_start_indicator)        ,
            .init_ctrl_toggle           (init_ctrl_toggle)          ,
            .is_in_transaction          (ep8_in_transaction)        ,
            .in_ack_valid               (is_ep8_valid)              ,
            .init_toggle_bit            (endpoint_toggle_clr[8])    ,
            .data_pid                   (ep8_data_pid)   

                                        )                           ;


data_pid_generator      ep9_data_pid_generator_instance             (


            .clk                        (clk)                       ,
            .rst_n                      (rst_n)                     ,
            .speed                      (speed)                     ,
            .transfer_type              (transfer_type)             ,
            .frame_transaction          (frame_transaction)         ,
            .mf_start_indicator         (mf_start_indicator)        ,
            .init_ctrl_toggle           (init_ctrl_toggle)          ,
            .is_in_transaction          (ep9_in_transaction)        ,
            .in_ack_valid               (is_ep9_valid)              ,
            .init_toggle_bit            (endpoint_toggle_clr[9])    ,
            .data_pid                   (ep9_data_pid)   

                                        )                           ;


data_pid_generator      ep10_data_pid_generator_instance            (


            .clk                        (clk)                       ,
            .rst_n                      (rst_n)                     ,
            .speed                      (speed)                     ,
            .transfer_type              (transfer_type)             ,
            .frame_transaction          (frame_transaction)         ,
            .mf_start_indicator         (mf_start_indicator)        ,
            .init_ctrl_toggle           (init_ctrl_toggle)          ,
            .is_in_transaction          (ep10_in_transaction)       ,
            .in_ack_valid               (is_ep10_valid)             ,
            .init_toggle_bit            (endpoint_toggle_clr[10])   ,
            .data_pid                   (ep10_data_pid)   

                                        )                           ;


data_pid_generator      ep11_data_pid_generator_instance            (


            .clk                        (clk)                       ,
            .rst_n                      (rst_n)                     ,
            .speed                      (speed)                     ,
            .transfer_type              (transfer_type)             ,
            .frame_transaction          (frame_transaction)         ,
            .mf_start_indicator         (mf_start_indicator)        ,
            .init_ctrl_toggle           (init_ctrl_toggle)          ,
            .is_in_transaction          (ep11_in_transaction)       ,
            .in_ack_valid               (is_ep11_valid)             ,
            .init_toggle_bit            (endpoint_toggle_clr[11])   ,
            .data_pid                   (ep11_data_pid)   

                                        )                           ;


data_pid_generator      ep12_data_pid_generator_instance            (


            .clk                        (clk)                       ,
            .rst_n                      (rst_n)                     ,
            .speed                      (speed)                     ,
            .transfer_type              (transfer_type)             ,
            .frame_transaction          (frame_transaction)         ,
            .mf_start_indicator         (mf_start_indicator)        ,
            .init_ctrl_toggle           (init_ctrl_toggle)          ,
            .is_in_transaction          (ep12_in_transaction)       ,
            .in_ack_valid               (is_ep12_valid)             ,
            .init_toggle_bit            (endpoint_toggle_clr[12])   ,
            .data_pid                   (ep12_data_pid)   

                                        )                           ;


data_pid_generator      ep13_data_pid_generator_instance            (


            .clk                        (clk)                       ,
            .rst_n                      (rst_n)                     ,
            .speed                      (speed)                     ,
            .transfer_type              (transfer_type)             ,
            .frame_transaction          (frame_transaction)         ,
            .mf_start_indicator         (mf_start_indicator)        ,
            .init_ctrl_toggle           (init_ctrl_toggle)          ,
            .is_in_transaction          (ep13_in_transaction)       ,
            .in_ack_valid               (is_ep13_valid)             ,
            .init_toggle_bit            (endpoint_toggle_clr[13])   ,
            .data_pid                   (ep13_data_pid)   

                                        )                           ;


data_pid_generator      ep14_data_pid_generator_instance            (


            .clk                        (clk)                       ,
            .rst_n                      (rst_n)                     ,
            .speed                      (speed)                     ,
            .transfer_type              (transfer_type)             ,
            .frame_transaction          (frame_transaction)         ,
            .mf_start_indicator         (mf_start_indicator)        ,
            .init_ctrl_toggle           (init_ctrl_toggle)          ,
            .is_in_transaction          (ep14_in_transaction)       ,
            .in_ack_valid               (is_ep14_valid)             ,
            .init_toggle_bit            (endpoint_toggle_clr[14])   ,
            .data_pid                   (ep14_data_pid)   

                                        )                           ;


data_pid_generator      ep15_data_pid_generator_instance            (


            .clk                        (clk)                       ,
            .rst_n                      (rst_n)                     ,
            .speed                      (speed)                     ,
            .transfer_type              (transfer_type)             ,
            .frame_transaction          (frame_transaction)         ,
            .mf_start_indicator         (mf_start_indicator)        ,
            .init_ctrl_toggle           (init_ctrl_toggle)          ,
            .is_in_transaction          (ep15_in_transaction)       ,
            .in_ack_valid               (is_ep15_valid)             ,
            .init_toggle_bit            (endpoint_toggle_clr[15])   ,
            .data_pid                   (ep15_data_pid)   

                                        )                           ;




always_comb
begin

    case(endpoint_address)

        EP0     :   data_pid    =   ep0_data_pid        ;
        EP1     :   data_pid    =   ep1_data_pid        ;
        EP2     :   data_pid    =   ep2_data_pid        ;
        EP3     :   data_pid    =   ep3_data_pid        ;
        EP4     :   data_pid    =   ep4_data_pid        ;
        EP5     :   data_pid    =   ep5_data_pid        ;
        EP6     :   data_pid    =   ep6_data_pid        ;
        EP7     :   data_pid    =   ep7_data_pid        ;
        EP8     :   data_pid    =   ep8_data_pid        ;
        EP9     :   data_pid    =   ep9_data_pid        ;
        EP10    :   data_pid    =   ep10_data_pid       ;
        EP11    :   data_pid    =   ep11_data_pid       ;
        EP12    :   data_pid    =   ep12_data_pid       ;
        EP13    :   data_pid    =   ep13_data_pid       ;
        EP14    :   data_pid    =   ep14_data_pid       ;
        EP15    :   data_pid    =   ep15_data_pid       ;


    endcase

end


endmodule


                                        
