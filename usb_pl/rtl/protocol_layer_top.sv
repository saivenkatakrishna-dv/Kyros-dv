
module      protocol_layer_top      #(

    parameter int                           COUNTER_WIDTH       =   32      ,

    parameter logic [COUNTER_WIDTH-1:0]     FS_TURNAROUND_MIN   =   32'd17       ,
    parameter logic [COUNTER_WIDTH-1:0]     FS_TURNAROUND_MAX   =   32'd54       ,

    parameter logic [COUNTER_WIDTH-1:0]     LS_TURNAROUND_MIN   =   32'd134       ,
    parameter logic [COUNTER_WIDTH-1:0]     LS_TURNAROUND_MAX   =   32'd433       ,

    parameter logic [COUNTER_WIDTH-1:0]     HS_TURNAROUND_MIN   =   32'd2       ,
    parameter logic [COUNTER_WIDTH-1:0]     HS_TURNAROUND_MAX   =   32'd40

)  

(

//-------------------CLOCK AND ACTIVE LOW RESET SIGNAL-----------------


    input   logic           clk                         ,
    input   logic           rst_n                       ,

//-------------------TRANSACTION SPEED SIGNAL FROM THE ANALOG---------


    input   logic   [1:0]   speed                       ,

//--------------------FROM THE ENDPOINT TOP-----------------------------


    input   logic   [1:0]   transaction_type            ,

//----------------FROM THE ENDPOINT TOP TO TX_TOP------------------------


    input   logic           endpoint_stalled            ,
    input   logic   [7:0]   payload_in                  ,
    input   logic           payload_in_valid            ,
    input   logic           payload_in_last             ,
    input   logic           endpoint_space_available    ,
    input   logic           endpoint_data_available     ,
    input   logic   [1:0]   transaction_per_frame       ,
    input   logic           endpoint_nyet               ,
    input   logic           send_zlp                    ,

//---------------FROM THE TX_TOP TO THE ENDPOINT-------------------------


    output  logic           payload_request             ,
    output  logic           payload_ready               ,

//----------------FROM THE TX_TOP TO THE PHY TOP-------------------------


    output  logic   [7:0]   tx_byte                     ,
    output  logic           tx_byte_valid               ,
    output  logic           tx_byte_sop                 ,
    output  logic           tx_byte_eop                 ,


//----------------FROM THE PHY TOP TO THE TX_TOP-------------------------


    input   logic           tx_byte_ready               ,


//----------------FROM THE PHY TOP TO THE RX_TOP-------------------------

    input   logic           rx_active                   ,               
    input   logic           rx_sop                      , 
    input   logic           rx_eop                      ,
    input   logic   [7:0]   rx_byte                     ,
    input   logic           rx_byte_valid               ,
    input   logic           rx_stuff_error              ,
    input   logic           rx_sync_error               ,
    input   logic           rx_align_error              ,
    input   logic           rx_line_error               ,


//---------------FROM THE RX_TOP TO THE ENDPOINT TOP-------------------- 


    output  logic   [3:0]   endpoint_address            ,
    output  logic   [6:0]   device_address              ,                       
    output  logic   [7:0]   payload_out                 ,             
    output  logic           payload_out_last            ,        
    output  logic           payload_out_valid           , 
    output  logic   [3:0]   pid_out                     ,
    output  logic           pid_valid                   ,

//--------------FROM THE RX_TOP TO THE DEVICE FRAME WORK----------------


    output  logic   [7:0]   setup_data                  ,              
    output  logic           setup_valid                 ,             
    output  logic           setup_last                  , 

//--------------FROM THE DEVICE FRAME WORK TO RX_TOP--------------------


    input   logic           ep_q_ok                                     

                            )                           ;



//---------------------LOCAL PARAMETER DECLARATION-----------------------                            


localparam  logic   [3:0]       S_OUT       =   4'h1    ;
localparam  logic   [3:0]       S_IN        =   4'h9    ;


//---------------------INTERNAL WIRE DECLARATION------------------------


logic               tx_pid_valid                        ;
logic  [3:0]        pid_in                              ;
logic               bt_timeout                          ;
logic               in_transaction_ack_valid            ;
logic               mf_start_indicator                  ;
logic               bt_pid_valid                        ;
logic               bt_timeout_status                   ;
logic               bt_timing_valid                     ;
logic   [9:0]       error_flags                         ;             
logic               error_valid                         ;  
logic               error_detected                      ;
logic               rx_payload_valid                    ;
logic               rx_pkt_valid                        ;  
logic               send_setup_ack                      ;
logic   [3:0]       prev_pid                            ;
logic	[3:0]	    sec_prev_pid			;
logic               reg_send_zlp                        ;
logic               rx_send_zlp                         ;
logic               send_setup_zlp_w                    ;


//--------------------------------GLUE LOGIC-----------------------------


assign      bt_timeout          =   bt_timeout_status       &&  bt_timing_valid         ;
assign      error_detected      =   ( error_flags > 10'd0 ) &&  error_valid             ;
assign      payload_out_valid   =   rx_payload_valid        &&  rx_pkt_valid            ;
assign      send_setup_ack      =   setup_valid             &&  setup_last              ;
assign      reg_send_zlp        =   ( sec_prev_pid == S_OUT )   &&  tx_pid_valid    && ( pid_in == S_IN ) && ( error_flags == 10'd0 )   ;
assign      send_setup_zlp_w    =   send_zlp                ||  rx_send_zlp             ;
assign      pid_out             =   pid_in                                              ;
assign      pid_valid           =   bt_pid_valid                                        ;




always_ff@(posedge clk or negedge rst_n)
begin

    if(!rst_n) begin
        prev_pid    <=  4'd0        ;
	sec_prev_pid	<=	4'd0	;

	end

    else if(tx_pid_valid) begin
        prev_pid    <=  pid_in      ;
	sec_prev_pid	<=	prev_pid	;

	end

end



always_ff@(posedge clk or negedge rst_n)
begin

    if(!rst_n)
        rx_send_zlp     <=      1'd0            ;

    else
        rx_send_zlp     <=      reg_send_zlp    ;

end



//--------------------------TX TOP INSTANTIATION------------------------


tx_top_protocol         tx_top_instance                                 (


        .clk                        (clk)                               ,
        .rst_n                      (rst_n)                             ,
        .endpoint_stalled           (endpoint_stalled)                  ,
        .pid_valid                  (tx_pid_valid)                      ,
        .pid_in                     (pid_in)                            ,
        .speed                      (speed)                             ,
        .transaction_type           (transaction_type)                  ,
        .payload_byte               (payload_in)                        ,
        .payload_byte_valid         (payload_in_valid)                  ,
        .data_last                  (payload_in_last)                   ,
        .space_available            (endpoint_space_available)          ,
        .data_available             (endpoint_data_available)           ,
        .endpoint_nyet              (endpoint_nyet)                     ,
        .send_zlp                   (send_setup_zlp_w)                  ,
        .send_setup_ack             (send_setup_ack)                    ,
        .tx_ready                   (tx_byte_ready)                     ,
        .error_detected             (error_detected)                    ,
        .bt_timeout                 (bt_timeout)                        ,
        .in_ack_valid               (in_transaction_ack_valid)          ,
        .frame_transaction          (transaction_per_frame)             ,
        .endpoint_address           (endpoint_address)                  ,
        .mf_start_indicator         (mf_start_indicator)                ,
        .tx_byte                    (tx_byte)                           ,
        .tx_byte_valid              (tx_byte_valid)                     ,
        .tx_byte_start              (tx_byte_sop)                       ,
        .tx_byte_end                (tx_byte_eop)                       ,
        .payload_request            (payload_request)                   ,
        .payload_ready              (payload_ready)              


                                    )                                   ;


//----------------------BUS TURNAROUND MODULE INSTANTIATION-------------------


bt_top                              #(

        .COUNTER_WIDTH              (COUNTER_WIDTH)                     ,

        .FS_TURNAROUND_MIN          (FS_TURNAROUND_MIN)                 ,
        .FS_TURNAROUND_MAX          (FS_TURNAROUND_MAX)                 ,
        
        .LS_TURNAROUND_MIN          (LS_TURNAROUND_MIN)                 ,
        .LS_TURNAROUND_MAX          (LS_TURNAROUND_MAX)                 ,
        
        .HS_TURNAROUND_MIN          (HS_TURNAROUND_MIN)                 ,
        .HS_TURNAROUND_MAX          (HS_TURNAROUND_MAX) 

)

            bus_turnaround_top_instance                                 (


        .clk                        (clk)                               ,
        .rst_n                      (rst_n)                             ,
        .speed_cfg                  (speed)                             ,
        .transaction_type           (transaction_type)                  ,
        .phy_eop_ref                (rx_eop)                            ,
        .phy_packet_start           (tx_byte_sop)                       ,
        .packet_error               (error_detected)                    ,
        .packet_valid               (bt_pid_valid)                      ,
        .packet_pid                 (pid_in)                            ,
        .bt_timeout_status          (bt_timeout_status)                 ,
        .bt_timing_valid            (bt_timing_valid)     

                                    )                                   ;


//-----------------------RX_TOP MODULE INSTANTIATION---------------------------


rx_protocol_top         rx_top_instance                                 (

        
        .clk                        (clk)                               ,
        .rst_n                      (rst_n)                             ,
        .rx_active                  (rx_active)                         ,
        .sop                        (rx_sop)                            ,
        .eop                        (rx_eop)                            ,
        .stuff_err                  (rx_stuff_error)                    ,
        .sync_err                   (rx_sync_error)                     ,
        .align_err                  (rx_align_error)                    ,
        .line_err                   (rx_line_error)                     ,
        .rx_byte                    (rx_byte)                           ,
        .rx_byte_valid              (rx_byte_valid)                     ,
        .speed                      (speed)                             ,
        .rsp_expected               (bt_timeout)                        ,
        .rx_ep_num                  (endpoint_address)                  ,
        .rx_addr                    (device_address)                    ,
        .setup_data                 (setup_data)                        ,
        .setup_valid                (setup_valid)                       ,
        .setup_last                 (setup_last)                        ,
        .rx_payload                 (payload_out)                       ,
        .rx_payload_last            (payload_out_last)                  ,
        .rx_payload_valid           (rx_payload_valid)                  ,
        .rx_pkt_valid               (rx_pkt_valid)                      ,
        .rx_err_flags               (error_flags)                       ,
        .tx_pid_valid               (tx_pid_valid)                      ,
        .bt_pid_valid               (bt_pid_valid)                      ,
        .tx_ack                     (in_transaction_ack_valid)          ,
        .tx_err                     (error_valid)                       ,
        .rx_pid                     (pid_in)                            ,
       // .ep_q_ok                    (ep_q_ok)                           ,
        .rx_sof_valid               (mf_start_indicator)                
     //   .ep_type                    (transaction_type)              


                                    )                                   ;     
                                    


endmodule                                    
