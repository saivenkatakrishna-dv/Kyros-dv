module      transmiting_controller                      (


    input   logic           clk                         ,
    input   logic           rst_n                       ,
    input   logic           endpoint_stalled            ,
    input   logic           pid_valid                   ,
    input   logic           is_pid_in_i                 ,
    input   logic           is_pid_out_i                ,
    input   logic           is_pid_ping                 ,
    input   logic   [1:0]   speed                       ,
    input   logic   [1:0]   transaction_type            ,
    input   logic           endpoint_nyet               ,
    input   logic           error_detected              ,
    input   logic           data_last                   ,
    input   logic           space_available             ,
    input   logic           data_available              ,
    input   logic           data_valid                  ,
    input   logic           send_zlp                    ,
    input   logic           bt_timeout                  ,
    input   logic           send_setup_ack              ,
    input   logic           tx_ready                    ,
    input   logic           underrun                    ,
    input   logic           prev_error_detected         ,

    output  logic           send_data_pid               ,
    output  logic           send_data_packet            ,
    output  logic           send_crc_byte0_packet       ,
    output  logic           send_crc_byte1_packet       ,
    output  logic           send_ack_packet             ,
    output  logic           send_nack_packet            ,
    output  logic           send_stall_packet           ,
    output  logic           send_nyet_packet            ,
    output  logic           tx_byte_valid               ,
    output  logic           tx_byte_start               ,
    output  logic           tx_byte_end                 ,
    output  logic           data_request                ,
    output  logic           data_ready                  ,
    output  logic           crc_initialize              ,
    output  logic           is_in_transaction           ,
    output  logic           send_zeros                  ,
    output  logic           send_data1_pid              ,
    output  logic           send_crc_lsb_comp           ,
    output  logic           send_crc_msb_comp           ,
    output  logic           force_bitstuff_err  


)                                                       ;



localparam  logic   [1:0]    ISOCHRONUS              =   2'b11      ;
localparam  logic   [1:0]    LOW_SPEED               =   2'b00      ;
localparam  logic   [1:0]    FULL_SPEED              =   2'b01      ;
localparam  logic   [1:0]    HIGH_SPEED              =   2'b10      ;
localparam  logic   [1:0]    CONTROL                 =   2'b00      ;
localparam  logic   [6:0]    LOW_SPEED_MIN_COUNT     =   7'd74      ;
localparam  logic   [6:0]    FULL_SPEEDD_MIN_COUNT   =   7'd4       ;



typedef enum logic  [4:0]           {


    IDLE                            ,
    LOAD_COUNTER                    ,
    DECREMENT_COUNTER               ,
    IN_TRANSACTION                  ,
    OUT_TRANSACTION                 ,
    CHECK_SETUP_ERROR               ,
    PING                            ,
    ISSUE_DATA_REQUEST              ,
    NACK                            ,
    ACK                             ,
    STALL                           ,
    NYET                            ,
    ISSUE_DATA_PID                  ,
    TRANSMITT_DATA                  ,
    SEND_CRC_LSB                    ,
    SEND_CRC_MSB                    ,
    SEND_ZLP_PID                    ,
    SEND_FIRST_ZERO_BYTE            ,
    SEND_SECOND_ZERO_BYTE           ,
    SEND_CRC_COMP_LSB               ,
    SEND_CRC_COMP_MSB


    }   state_t                     ;


state_t     present_state, next_state   ;


logic   is_isochronus           ;
logic   is_high_speed           ;
logic   is_low_speed            ;
logic   is_full_speed           ;
logic   is_control              ;
logic   is_pid_ping_packet      ;
logic   force_bitstuff_err_w    ;
logic   hs_crc_comp             ;
logic   underrun_taken          ;
logic   load_counter_value      ;
logic   decrement_count_value   ;
logic   reg_is_pid_ping_packet  ;
logic   reg_is_pid_out_i        ;
logic   reg_is_pid_in_i         ;
logic   reg_send_zlp            ;
logic   reg_send_setup_ack      ;
logic   reg_error_detected      ;
logic   reg_prev_error_detected ;
logic   reg_pid_valid           ;


logic   [6:0]   counter         ;



assign  is_isochronus           =   ( transaction_type  ==  ISOCHRONUS  )                                       ;
assign  is_high_speed           =   ( speed             ==  HIGH_SPEED  )                                       ;
assign  is_low_speed            =   ( speed             ==  LOW_SPEED   )                                       ;
assign  is_full_speed           =   ( speed             ==  FULL_SPEED  )                                       ;
assign  is_control              =   ( transaction_type  ==  CONTROL     )                                       ;
assign  is_pid_ping_packet      =   ( is_pid_ping   &&  is_high_speed   )                                       ;
assign  force_bitstuff_err_w    =   ( is_full_speed     ||  is_low_speed)   && underrun_taken                   ;
assign  hs_crc_comp             =     is_high_speed     &&  underrun_taken                                      ;



always_ff@(posedge clk or negedge rst_n)
begin

    if(!rst_n)
        reg_pid_valid   <=  1'd0        ;

    else
        reg_pid_valid   <=  pid_valid   ;

end



always_ff@(posedge clk or negedge rst_n)
begin

    if(!rst_n)
        underrun_taken  <=  1'd0        ;

    else if(present_state == IDLE)
        underrun_taken  <=  1'd0        ;

    else if(data_valid  && underrun)
        underrun_taken  <=  1'd1        ;

end



always_ff@(posedge clk or negedge rst_n)
begin

    if(!rst_n)  begin

        reg_error_detected          <=  1'd0        ;
        reg_send_zlp                <=  1'd0        ;

    end

    else if(present_state == IDLE) begin

        reg_error_detected          <=  1'd0        ;
        reg_send_zlp                <=  1'd0        ;

    end

    else if(reg_pid_valid) begin
        
        reg_error_detected          <=  error_detected  ;
        reg_send_zlp                <=  send_zlp        ;

    end

end



always_ff@(posedge clk or negedge rst_n)
begin

    if(!rst_n)  

        reg_prev_error_detected     <=  1'd0                ;

    else if(present_state   ==  IDLE    )

        reg_prev_error_detected     <=  1'd0                ;

    else if(reg_pid_valid)
        
        reg_prev_error_detected     <=  prev_error_detected ;

end



always_ff@(posedge clk or negedge rst_n)
begin

    if(!rst_n)  begin

        reg_is_pid_in_i             <=  1'd0                    ;
        reg_is_pid_out_i            <=  1'd0                    ;
        reg_is_pid_ping_packet      <=  1'd0                    ;
        reg_send_setup_ack          <=  1'd0                    ;

    end

    else if(pid_valid) begin

        reg_is_pid_in_i             <=  is_pid_in_i             ;
        reg_is_pid_out_i            <=  is_pid_out_i            ;
        reg_is_pid_ping_packet      <=  is_pid_ping_packet      ;
        reg_send_setup_ack          <=  send_setup_ack          ;

    end

    else if(present_state   ==  IDLE ) begin

        reg_is_pid_in_i             <=  1'd0                    ;
        reg_is_pid_out_i            <=  1'd0                    ;
        reg_is_pid_ping_packet      <=  1'd0                    ;
        reg_send_setup_ack          <=  1'd0                    ;

    end

end



always_ff@(posedge clk or negedge rst_n)
begin

    if(!rst_n)
        counter     <=  7'd0        ;

    else if(load_counter_value) begin

        case({is_low_speed,is_full_speed})
            2'b10   :   counter     <=      LOW_SPEED_MIN_COUNT     ;
            2'b01   :   counter     <=      FULL_SPEEDD_MIN_COUNT   ;
            default :   counter     <=      7'd0                    ;
        endcase

    end

    else if(decrement_count_value)
        counter     <=  counter - 7'd1  ;

end



always_ff@(posedge clk or negedge rst_n)
begin

    if(!rst_n)
        present_state   <=  IDLE        ;
    else
        present_state   <=  next_state  ;

end



always_comb
begin

    case(present_state)

        IDLE :  begin

            if(pid_valid)  begin

                if(is_high_speed) begin

                    case({is_pid_in_i,is_pid_out_i,is_pid_ping_packet,send_setup_ack})

                        4'b1000 : next_state =  IN_TRANSACTION      ;
                        4'b0100 : next_state =  OUT_TRANSACTION     ;
                        4'b0010 : next_state =  PING                ;
                        4'b0001 : next_state =  CHECK_SETUP_ERROR   ;
                        default : next_state =  IDLE                ;

                    endcase
                end

                else if((is_low_speed || is_full_speed ) && ( is_pid_in_i || is_pid_out_i || is_pid_ping_packet|| send_setup_ack))

                    next_state      =   LOAD_COUNTER    ;

                else
                    next_state      =   IDLE            ;

                end
 

            else
                next_state      =   IDLE            ;

            end


            LOAD_COUNTER : begin

                    next_state  =   DECREMENT_COUNTER   ;

                end


            DECREMENT_COUNTER   :   begin

                if(counter  ==  7'd0)   begin

                    case({reg_is_pid_in_i,reg_is_pid_out_i,reg_is_pid_ping_packet,reg_send_setup_ack})

                    4'b1000 : next_state =  IN_TRANSACTION      ;
                    4'b0100 : next_state =  OUT_TRANSACTION     ;
                    4'b0010 : next_state =  PING                ;
                    4'b0001 : next_state =  CHECK_SETUP_ERROR   ;
                    default : next_state =  IDLE                ; 

                endcase

            end

            else
                    next_state  =   DECREMENT_COUNTER           ;

            end


            CHECK_SETUP_ERROR   :   begin

                if(((is_low_speed || is_full_speed) && (reg_error_detected || reg_prev_error_detected)) || (is_high_speed & (error_detected || prev_error_detected)) ) 
                    next_state  =  IDLE                 ;

                else  
                    next_state  =  ACK                  ;   

            end


            IN_TRANSACTION  : begin


                if((is_isochronus && ((is_full_speed && reg_error_detected) ||(is_high_speed && error_detected) || endpoint_stalled || ~data_available)) || ( ((is_full_speed || is_low_speed) && reg_error_detected) ||(is_high_speed && error_detected)) )
                    next_state  =   IDLE            ;

                else if(is_control && (reg_send_zlp || send_zlp))
                    next_state  =   SEND_ZLP_PID    ;

                else if(endpoint_stalled)
                        next_state  =   STALL           ;

                else if(~data_available)
                        next_state  =   NACK            ;

                else
                        next_state = ISSUE_DATA_REQUEST ;

            end


            ISSUE_DATA_REQUEST  : begin

                if(bt_timeout)
                    next_state  =   IDLE                ;    

                else if(data_valid)
                    next_state  =   ISSUE_DATA_PID      ;

                else
                    next_state  =   ISSUE_DATA_REQUEST  ;

            end


            ISSUE_DATA_PID : begin

                if(tx_ready)
                    next_state  =   TRANSMITT_DATA      ;

                else
                    next_state  =   ISSUE_DATA_PID      ;

            end


            TRANSMITT_DATA : begin

                if(data_last && tx_ready && hs_crc_comp)
                    next_state  =   SEND_CRC_COMP_MSB   ;

                else if(data_last && tx_ready && ~hs_crc_comp)
                    next_state  =   SEND_CRC_MSB        ;

                else
                    next_state  =   TRANSMITT_DATA      ;

            end


            SEND_CRC_MSB : begin

                if(tx_ready)
                    next_state  =   SEND_CRC_LSB    ;

                else
                    next_state  =   SEND_CRC_MSB    ;

            end


            SEND_CRC_LSB : begin

                if(tx_ready)
                    next_state  =   IDLE            ;

                else
                    next_state  =   SEND_CRC_LSB    ;

            end


            SEND_CRC_COMP_MSB : begin

                if(tx_ready)
                    next_state  =   SEND_CRC_COMP_LSB   ;

                else
                    next_state  =   SEND_CRC_COMP_MSB   ;

            end


            SEND_CRC_COMP_LSB : begin

                if(tx_ready)
                    next_state  =   IDLE                ;

                else
                    next_state  =   SEND_CRC_COMP_LSB   ;

            end


            OUT_TRANSACTION   :   begin


               if(is_isochronus || ((is_full_speed || is_low_speed) && ( reg_error_detected || reg_prev_error_detected )) || (is_high_speed && ( error_detected || prev_error_detected))) 
                   next_state  =   IDLE                ;

               else if(is_high_speed && endpoint_nyet)
                   next_state  =   NYET                ;

               else if(endpoint_stalled)
                   next_state  =   STALL               ;

               else if(~space_available) 
                   next_state  =   NACK                ;

               else
                   next_state  =   ACK                 ;
               
            end


            PING : begin

                if(((is_full_speed || is_low_speed) && reg_error_detected ) || (is_high_speed && error_detected)) 
                    next_state  =   IDLE    ;

                else if(~space_available)
                    next_state  =   NACK    ;

                else if(endpoint_stalled)
                    next_state  =   STALL   ;

                else
                    next_state  =   ACK     ;

            end


            SEND_ZLP_PID    :   begin

                if(tx_ready) 
                    next_state  =   SEND_FIRST_ZERO_BYTE    ;

                else
                    next_state  =   SEND_ZLP_PID            ;

            end


            SEND_FIRST_ZERO_BYTE    :   begin

                if(tx_ready)
                    next_state  =   SEND_SECOND_ZERO_BYTE   ;

                else
                    next_state  =   SEND_FIRST_ZERO_BYTE    ;

            end


            SEND_SECOND_ZERO_BYTE  :   begin

                if(tx_ready)
                    next_state  =   IDLE                    ;

                else
                    next_state  =   SEND_SECOND_ZERO_BYTE   ;

            end


            NACK    :    begin

                if(tx_ready)
                    next_state  =   IDLE    ;

                else
                    next_state  =   NACK    ;

            end


            ACK : begin

                if(tx_ready)
                    next_state  =   IDLE    ;

                else
                    next_state  =   ACK     ;

            end


            STALL   : begin

                if(tx_ready)
                    next_state  =   IDLE    ;

                else
                    next_state  =   STALL   ;

            end


            NYET    :   begin

                if(tx_ready)
                    next_state  =   IDLE    ;

                else
                    next_state  =   NYET    ;

            end


            default : begin

                next_state  =   IDLE    ;

            end

    endcase

end



always_comb
begin

    case(present_state)
        
        IDLE : begin

            send_data_pid           =   1'b0    ;   
            send_data_packet        =   1'b0    ;
            send_crc_byte0_packet   =   1'b0    ;
            send_crc_byte1_packet   =   1'b0    ;
            send_ack_packet         =   1'b0    ;
            send_nack_packet        =   1'b0    ;
            send_stall_packet       =   1'b0    ;
            send_nyet_packet        =   1'b0    ;   
            tx_byte_valid           =   1'b0    ;    
            tx_byte_start           =   1'b0    ;      
            tx_byte_end             =   1'b0    ;
            data_request            =   1'b0    ;
            data_ready              =   1'b0    ;
            crc_initialize          =   1'b0    ;
            is_in_transaction       =   1'b0    ;
            send_zeros              =   1'b0    ;
            send_data1_pid          =   1'b0    ;
            send_crc_lsb_comp       =   1'b0    ;
            send_crc_msb_comp       =   1'b0    ;
            force_bitstuff_err      =   1'b0    ;
            load_counter_value      =   1'b0    ;
            decrement_count_value   =   1'b0    ;    

        end

        LOAD_COUNTER    :   begin

            send_data_pid           =   1'b0    ;   
            send_data_packet        =   1'b0    ;
            send_crc_byte0_packet   =   1'b0    ;
            send_crc_byte1_packet   =   1'b0    ;
            send_ack_packet         =   1'b0    ;
            send_nack_packet        =   1'b0    ;
            send_stall_packet       =   1'b0    ;
            send_nyet_packet        =   1'b0    ;   
            tx_byte_valid           =   1'b0    ;    
            tx_byte_start           =   1'b0    ;      
            tx_byte_end             =   1'b0    ;
            data_request            =   1'b0    ;
            data_ready              =   1'b0    ;
            crc_initialize          =   1'b0    ;
            is_in_transaction       =   1'b0    ;
            send_zeros              =   1'b0    ;
            send_data1_pid          =   1'b0    ;
            send_crc_lsb_comp       =   1'b0    ;
            send_crc_msb_comp       =   1'b0    ;
            force_bitstuff_err      =   1'b0    ;
            load_counter_value      =   1'b1    ;
            decrement_count_value   =   1'b0    ;    

        end


        DECREMENT_COUNTER   :   begin


            send_data_pid           =   1'b0    ;   
            send_data_packet        =   1'b0    ;
            send_crc_byte0_packet   =   1'b0    ;
            send_crc_byte1_packet   =   1'b0    ;
            send_ack_packet         =   1'b0    ;
            send_nack_packet        =   1'b0    ;
            send_stall_packet       =   1'b0    ;
            send_nyet_packet        =   1'b0    ;   
            tx_byte_valid           =   1'b0    ;    
            tx_byte_start           =   1'b0    ;      
            tx_byte_end             =   1'b0    ;
            data_request            =   1'b0    ;
            data_ready              =   1'b0    ;
            crc_initialize          =   1'b0    ;
            is_in_transaction       =   1'b0    ;
            send_zeros              =   1'b0    ;
            send_data1_pid          =   1'b0    ;
            send_crc_lsb_comp       =   1'b0    ;
            send_crc_msb_comp       =   1'b0    ;
            force_bitstuff_err      =   1'b0    ;
            load_counter_value      =   1'b0    ;
            decrement_count_value   =   1'b1    ;    

        end

        CHECK_SETUP_ERROR : begin

            send_data_pid           =   1'b0    ;   
            send_data_packet        =   1'b0    ;
            send_crc_byte0_packet   =   1'b0    ;
            send_crc_byte1_packet   =   1'b0    ;
            send_ack_packet         =   1'b0    ;
            send_nack_packet        =   1'b0    ;
            send_stall_packet       =   1'b0    ;
            send_nyet_packet        =   1'b0    ;   
            tx_byte_valid           =   1'b0    ;    
            tx_byte_start           =   1'b0    ;      
            tx_byte_end             =   1'b0    ;
            data_request            =   1'b0    ;
            data_ready              =   1'b0    ;
            crc_initialize          =   1'b0    ;
            is_in_transaction       =   1'b0    ;
            send_zeros              =   1'b0    ;
            send_data1_pid          =   1'b0    ;
            send_crc_lsb_comp       =   1'b0    ;
            send_crc_msb_comp       =   1'b0    ;
            force_bitstuff_err      =   1'b0    ;
            load_counter_value      =   1'b0    ;
            decrement_count_value   =   1'b0    ;    

        end


        IN_TRANSACTION : begin

            send_data_pid           =   1'b0    ;   
            send_data_packet        =   1'b0    ;
            send_crc_byte0_packet   =   1'b0    ;
            send_crc_byte1_packet   =   1'b0    ;
            send_ack_packet         =   1'b0    ;
            send_nack_packet        =   1'b0    ;
            send_stall_packet       =   1'b0    ;
            send_nyet_packet        =   1'b0    ;   
            tx_byte_valid           =   1'b0    ;    
            tx_byte_start           =   1'b0    ;      
            tx_byte_end             =   1'b0    ;
            data_request            =   1'b0    ;
            data_ready              =   1'b0    ;
            crc_initialize          =   1'b0    ;
            is_in_transaction       =   1'b0    ;
            send_zeros              =   1'b0    ;
            send_data1_pid          =   1'b0    ;
            send_crc_lsb_comp       =   1'b0    ;
            send_crc_msb_comp       =   1'b0    ;
            force_bitstuff_err      =   1'b0    ;
            load_counter_value      =   1'b0    ;
            decrement_count_value   =   1'b0    ;    

        end


        ISSUE_DATA_REQUEST : begin

            send_data_pid           =   1'b0    ;   
            send_data_packet        =   1'b0    ;
            send_crc_byte0_packet   =   1'b0    ;
            send_crc_byte1_packet   =   1'b0    ;
            send_ack_packet         =   1'b0    ;
            send_nack_packet        =   1'b0    ;
            send_stall_packet       =   1'b0    ;
            send_nyet_packet        =   1'b0    ;   
            tx_byte_valid           =   1'b0    ;    
            tx_byte_start           =   1'b0    ;      
            tx_byte_end             =   1'b0    ;
            data_request            =   1'b1    ;
            data_ready              =   1'b0    ;
            crc_initialize          =   1'b0    ;
            is_in_transaction       =   1'b0    ;
            send_zeros              =   1'b0    ;
            send_data1_pid          =   1'b0    ;
            send_crc_lsb_comp       =   1'b0    ;
            send_crc_msb_comp       =   1'b0    ;
            force_bitstuff_err      =   1'b0    ;
            load_counter_value      =   1'b0    ;
            decrement_count_value   =   1'b0    ;    

        end


        ISSUE_DATA_PID : begin

            send_data_pid           =   1'b1    ;   
            send_data_packet        =   1'b0    ;
            send_crc_byte0_packet   =   1'b0    ;
            send_crc_byte1_packet   =   1'b0    ;
            send_ack_packet         =   1'b0    ;
            send_nack_packet        =   1'b0    ;
            send_stall_packet       =   1'b0    ;
            send_nyet_packet        =   1'b0    ;   
            tx_byte_valid           =   1'b1    ;    
            tx_byte_start           =   1'b1    ;      
            tx_byte_end             =   1'b0    ;
            data_request            =   1'b0    ;
            data_ready              =   1'b0    ;
            crc_initialize          =   1'b1    ;
            is_in_transaction       =   tx_ready;
            send_zeros              =   1'b0    ;
            send_data1_pid          =   1'b0    ;
            send_crc_lsb_comp       =   1'b0    ;
            send_crc_msb_comp       =   1'b0    ;
            force_bitstuff_err      =   force_bitstuff_err_w    ;
            load_counter_value      =   1'b0    ;
            decrement_count_value   =   1'b0    ;    

        end


        TRANSMITT_DATA : begin

            send_data_pid           =   1'b0    ;   
            send_data_packet        =   1'b1    ;
            send_crc_byte0_packet   =   1'b0    ;
            send_crc_byte1_packet   =   1'b0    ;
            send_ack_packet         =   1'b0    ;
            send_nack_packet        =   1'b0    ;
            send_stall_packet       =   1'b0    ;
            send_nyet_packet        =   1'b0    ;   
            tx_byte_valid           =   1'b1    ;    
            tx_byte_start           =   1'b0    ;      
            tx_byte_end             =   1'b0    ;
            data_request            =   1'b0    ;
            data_ready              =   tx_ready;
            crc_initialize          =   1'b0    ;
            is_in_transaction       =   1'b0    ;
            send_zeros              =   1'b0    ;
            send_data1_pid          =   1'b0    ;
            send_crc_lsb_comp       =   1'b0    ;
            send_crc_msb_comp       =   1'b0    ;
            force_bitstuff_err      =   1'b0    ;
            load_counter_value      =   1'b0    ;
            decrement_count_value   =   1'b0    ;    

        end


        STALL : begin

            send_data_pid           =   1'b0    ;   
            send_data_packet        =   1'b0    ;
            send_crc_byte0_packet   =   1'b0    ;
            send_crc_byte1_packet   =   1'b0    ;
            send_ack_packet         =   1'b0    ;
            send_nack_packet        =   1'b0    ;
            send_stall_packet       =   1'b1    ;
            send_nyet_packet        =   1'b0    ;   
            tx_byte_valid           =   1'b1    ;    
            tx_byte_start           =   1'b1    ;      
            tx_byte_end             =   1'b1    ;
            data_request            =   1'b0    ;
            data_ready              =   1'b0    ;
            crc_initialize          =   1'b0    ;
            is_in_transaction       =   1'b0    ;
            send_zeros              =   1'b0    ;
            send_data1_pid          =   1'b0    ;
            send_crc_lsb_comp       =   1'b0    ;
            send_crc_msb_comp       =   1'b0    ;
            force_bitstuff_err      =   1'b0    ;
            load_counter_value      =   1'b0    ;
            decrement_count_value   =   1'b0    ;    

        end


        NACK : begin

            send_data_pid           =   1'b0    ;   
            send_data_packet        =   1'b0    ;
            send_crc_byte0_packet   =   1'b0    ;
            send_crc_byte1_packet   =   1'b0    ;
            send_ack_packet         =   1'b0    ;
            send_nack_packet        =   1'b1    ;
            send_stall_packet       =   1'b0    ;
            send_nyet_packet        =   1'b0    ;   
            tx_byte_valid           =   1'b1    ;    
            tx_byte_start           =   1'b1    ;      
            tx_byte_end             =   1'b1    ;
            data_request            =   1'b0    ;
            data_ready              =   1'b0    ;
            crc_initialize          =   1'b0    ;
            is_in_transaction       =   1'b0    ;
            send_zeros              =   1'b0    ;
            send_data1_pid          =   1'b0    ;
            send_crc_lsb_comp       =   1'b0    ;
            send_crc_msb_comp       =   1'b0    ;
            force_bitstuff_err      =   1'b0    ;
            load_counter_value      =   1'b0    ;
            decrement_count_value   =   1'b0    ;    

        end


        ACK : begin

            send_data_pid           =   1'b0    ;   
            send_data_packet        =   1'b0    ;
            send_crc_byte0_packet   =   1'b0    ;
            send_crc_byte1_packet   =   1'b0    ;
            send_ack_packet         =   1'b1    ;
            send_nack_packet        =   1'b0    ;
            send_stall_packet       =   1'b0    ;
            send_nyet_packet        =   1'b0    ;   
            tx_byte_valid           =   1'b1    ;    
            tx_byte_start           =   1'b1    ;      
            tx_byte_end             =   1'b1    ;
            data_request            =   1'b0    ;
            data_ready              =   1'b0    ;
            crc_initialize          =   1'b0    ;
            is_in_transaction       =   1'b0    ;
            send_zeros              =   1'b0    ;
            send_data1_pid          =   1'b0    ;
            send_crc_lsb_comp       =   1'b0    ;
            send_crc_msb_comp       =   1'b0    ;
            force_bitstuff_err      =   1'b0    ;
            load_counter_value      =   1'b0    ;
            decrement_count_value   =   1'b0    ;    

        end


        SEND_CRC_LSB : begin

            send_data_pid           =   1'b0    ;   
            send_data_packet        =   1'b0    ;
            send_crc_byte0_packet   =   1'b1    ;
            send_crc_byte1_packet   =   1'b0    ;
            send_ack_packet         =   1'b0    ;
            send_nack_packet        =   1'b0    ;
            send_stall_packet       =   1'b0    ;
            send_nyet_packet        =   1'b0    ;   
            tx_byte_valid           =   1'b1    ;    
            tx_byte_start           =   1'b0    ;      
            tx_byte_end             =   1'b1    ;
            data_request            =   1'b0    ;
            data_ready              =   1'b0    ;
            crc_initialize          =   1'b0    ;
            is_in_transaction       =   1'b0    ;
            send_zeros              =   1'b0    ;
            send_data1_pid          =   1'b0    ;
            send_crc_lsb_comp       =   1'b0    ;
            send_crc_msb_comp       =   1'b0    ;
            force_bitstuff_err      =   1'b0    ;
            load_counter_value      =   1'b0    ;
            decrement_count_value   =   1'b0    ;    

        end


        SEND_CRC_MSB : begin

            send_data_pid           =   1'b0    ;   
            send_data_packet        =   1'b0    ;
            send_crc_byte0_packet   =   1'b0    ;
            send_crc_byte1_packet   =   1'b1    ;
            send_ack_packet         =   1'b0    ;
            send_nack_packet        =   1'b0    ;
            send_stall_packet       =   1'b0    ;
            send_nyet_packet        =   1'b0    ;   
            tx_byte_valid           =   1'b1    ;    
            tx_byte_start           =   1'b0    ;      
            tx_byte_end             =   1'b0    ;
            data_request            =   1'b0    ;
            data_ready              =   1'b0    ;
            crc_initialize          =   1'b0    ;
            is_in_transaction       =   1'b0    ;
            send_zeros              =   1'b0    ;
            send_data1_pid          =   1'b0    ;
            send_crc_lsb_comp       =   1'b0    ;
            send_crc_msb_comp       =   1'b0    ;
            force_bitstuff_err      =   1'b0    ;
            load_counter_value      =   1'b0    ;
            decrement_count_value   =   1'b0    ;    

        end


        OUT_TRANSACTION : begin

            send_data_pid           =   1'b0    ;   
            send_data_packet        =   1'b0    ;
            send_crc_byte0_packet   =   1'b0    ;
            send_crc_byte1_packet   =   1'b0    ;
            send_ack_packet         =   1'b0    ;
            send_nack_packet        =   1'b0    ;
            send_stall_packet       =   1'b0    ;
            send_nyet_packet        =   1'b0    ;   
            tx_byte_valid           =   1'b0    ;    
            tx_byte_start           =   1'b0    ;      
            tx_byte_end             =   1'b0    ;
            data_request            =   1'b0    ;
            data_ready              =   1'b0    ;
            crc_initialize          =   1'b0    ;
            is_in_transaction       =   1'b0    ;
            send_zeros              =   1'b0    ;
            send_data1_pid          =   1'b0    ;
            send_crc_lsb_comp       =   1'b0    ;
            send_crc_msb_comp       =   1'b0    ;
            force_bitstuff_err      =   1'b0    ;
            load_counter_value      =   1'b0    ;
            decrement_count_value   =   1'b0    ;    

        end


        NYET : begin

            send_data_pid           =   1'b0    ;   
            send_data_packet        =   1'b0    ;
            send_crc_byte0_packet   =   1'b0    ;
            send_crc_byte1_packet   =   1'b0    ;
            send_ack_packet         =   1'b0    ;
            send_nack_packet        =   1'b0    ;
            send_stall_packet       =   1'b0    ;
            send_nyet_packet        =   1'b1    ;   
            tx_byte_valid           =   1'b1    ;    
            tx_byte_start           =   1'b1    ;      
            tx_byte_end             =   1'b1    ;
            data_request            =   1'b0    ;
            data_ready              =   1'b0    ;
            crc_initialize          =   1'b0    ;
            is_in_transaction       =   1'b0    ;
            send_zeros              =   1'b0    ;
            send_data1_pid          =   1'b0    ;
            send_crc_lsb_comp       =   1'b0    ;
            send_crc_msb_comp       =   1'b0    ;
            force_bitstuff_err      =   1'b0    ;
            load_counter_value      =   1'b0    ;
            decrement_count_value   =   1'b0    ;    

        end


        PING : begin

            send_data_pid           =   1'b0    ;   
            send_data_packet        =   1'b0    ;
            send_crc_byte0_packet   =   1'b0    ;
            send_crc_byte1_packet   =   1'b0    ;
            send_ack_packet         =   1'b0    ;
            send_nack_packet        =   1'b0    ;
            send_stall_packet       =   1'b0    ;
            send_nyet_packet        =   1'b0    ;   
            tx_byte_valid           =   1'b0    ;    
            tx_byte_start           =   1'b0    ;      
            tx_byte_end             =   1'b0    ;
            data_request            =   1'b0    ;
            data_ready              =   1'b0    ;
            crc_initialize          =   1'b0    ;
            is_in_transaction       =   1'b0    ;
            send_zeros              =   1'b0    ;
            send_data1_pid          =   1'b1    ;
            send_crc_lsb_comp       =   1'b0    ;
            send_crc_msb_comp       =   1'b0    ;
            force_bitstuff_err      =   1'b0    ;
            load_counter_value      =   1'b0    ;
            decrement_count_value   =   1'b0    ;    

        end


        SEND_ZLP_PID : begin

            send_data_pid           =   1'b0    ;   
            send_data_packet        =   1'b0    ;
            send_crc_byte0_packet   =   1'b0    ;
            send_crc_byte1_packet   =   1'b0    ;
            send_ack_packet         =   1'b0    ;
            send_nack_packet        =   1'b0    ;
            send_stall_packet       =   1'b0    ;
            send_nyet_packet        =   1'b0    ;   
            tx_byte_valid           =   1'b1    ;    
            tx_byte_start           =   1'b1    ;      
            tx_byte_end             =   1'b0    ;
            data_request            =   1'b0    ;
            data_ready              =   1'b0    ;
            crc_initialize          =   1'b0    ;
            is_in_transaction       =   1'b0    ;
            send_zeros              =   1'b0    ;
            send_data1_pid          =   1'b1    ;
            send_crc_lsb_comp       =   1'b0    ;
            send_crc_msb_comp       =   1'b0    ;
            force_bitstuff_err      =   1'b0    ;
            load_counter_value      =   1'b0    ;
            decrement_count_value   =   1'b0    ;    

        end


        SEND_FIRST_ZERO_BYTE    : begin

            send_data_pid           =   1'b0    ;   
            send_data_packet        =   1'b0    ;
            send_crc_byte0_packet   =   1'b0    ;
            send_crc_byte1_packet   =   1'b0    ;
            send_ack_packet         =   1'b0    ;
            send_nack_packet        =   1'b0    ;
            send_stall_packet       =   1'b0    ;
            send_nyet_packet        =   1'b0    ;   
            tx_byte_valid           =   1'b1    ;    
            tx_byte_start           =   1'b0    ;      
            tx_byte_end             =   1'b0    ;
            data_request            =   1'b0    ;
            data_ready              =   1'b0    ;
            crc_initialize          =   1'b0    ;
            is_in_transaction       =   1'b0    ;
            send_zeros              =   1'b1    ;
            send_data1_pid          =   1'b0    ;
            send_crc_lsb_comp       =   1'b0    ;
            send_crc_msb_comp       =   1'b0    ;
            force_bitstuff_err      =   1'b0    ;
            load_counter_value      =   1'b0    ;
            decrement_count_value   =   1'b0    ;    

        end


        SEND_SECOND_ZERO_BYTE : begin

            send_data_pid           =   1'b0    ;   
            send_data_packet        =   1'b0    ;
            send_crc_byte0_packet   =   1'b0    ;
            send_crc_byte1_packet   =   1'b0    ;
            send_ack_packet         =   1'b0    ;
            send_nack_packet        =   1'b0    ;
            send_stall_packet       =   1'b0    ;
            send_nyet_packet        =   1'b0    ;   
            tx_byte_valid           =   1'b1    ;    
            tx_byte_start           =   1'b0    ;      
            tx_byte_end             =   1'b1    ;
            data_request            =   1'b0    ;
            data_ready              =   1'b0    ;
            crc_initialize          =   1'b0    ;
            is_in_transaction       =   1'b0    ;
            send_zeros              =   1'b1    ;
            send_data1_pid          =   1'b0    ;
            send_crc_lsb_comp       =   1'b0    ;
            send_crc_msb_comp       =   1'b0    ;
            force_bitstuff_err      =   1'b0    ;
            load_counter_value      =   1'b0    ;
            decrement_count_value   =   1'b0    ;    

        end


        SEND_CRC_COMP_LSB : begin

            send_data_pid           =   1'b0    ;   
            send_data_packet        =   1'b0    ;
            send_crc_byte0_packet   =   1'b0    ;
            send_crc_byte1_packet   =   1'b0    ;
            send_ack_packet         =   1'b0    ;
            send_nack_packet        =   1'b0    ;
            send_stall_packet       =   1'b0    ;
            send_nyet_packet        =   1'b0    ;   
            tx_byte_valid           =   1'b1    ;    
            tx_byte_start           =   1'b0    ;      
            tx_byte_end             =   1'b1    ;
            data_request            =   1'b0    ;
            data_ready              =   1'b0    ;
            crc_initialize          =   1'b0    ;
            is_in_transaction       =   1'b0    ;
            send_zeros              =   1'b0    ;
            send_data1_pid          =   1'b0    ;
            send_crc_lsb_comp       =   1'b1    ;
            send_crc_msb_comp       =   1'b0    ;
            force_bitstuff_err      =   1'b0    ;
            load_counter_value      =   1'b0    ;
            decrement_count_value   =   1'b0    ;    

        end


        SEND_CRC_COMP_MSB : begin

            send_data_pid           =   1'b0    ;   
            send_data_packet        =   1'b0    ;
            send_crc_byte0_packet   =   1'b0    ;
            send_crc_byte1_packet   =   1'b0    ;
            send_ack_packet         =   1'b0    ;
            send_nack_packet        =   1'b0    ;
            send_stall_packet       =   1'b0    ;
            send_nyet_packet        =   1'b0    ;   
            tx_byte_valid           =   1'b1    ;    
            tx_byte_start           =   1'b0    ;      
            tx_byte_end             =   1'b0    ;
            data_request            =   1'b0    ;
            data_ready              =   1'b0    ;
            crc_initialize          =   1'b0    ;
            is_in_transaction       =   1'b0    ;
            send_zeros              =   1'b0    ;
            send_data1_pid          =   1'b0    ;
            send_crc_lsb_comp       =   1'b0    ;
            send_crc_msb_comp       =   1'b1    ;
            force_bitstuff_err      =   1'b0    ;
            load_counter_value      =   1'b0    ;
            decrement_count_value   =   1'b0    ;    

        end


        default : begin

            send_data_pid           =   1'b0    ;   
            send_data_packet        =   1'b0    ;
            send_crc_byte0_packet   =   1'b0    ;
            send_crc_byte1_packet   =   1'b0    ;
            send_ack_packet         =   1'b0    ;
            send_nack_packet        =   1'b0    ;
            send_stall_packet       =   1'b0    ;
            send_nyet_packet        =   1'b0    ;   
            tx_byte_valid           =   1'b0    ;    
            tx_byte_start           =   1'b0    ;      
            tx_byte_end             =   1'b0    ;
            data_request            =   1'b0    ;
            data_ready              =   1'b0    ;
            crc_initialize          =   1'b0    ;
            is_in_transaction       =   1'b0    ;
            send_zeros              =   1'b0    ;
            send_data1_pid          =   1'b0    ;
            send_crc_lsb_comp       =   1'b0    ;
            send_crc_msb_comp       =   1'b0    ;
            force_bitstuff_err      =   1'b0    ;
            load_counter_value      =   1'b0    ;
            decrement_count_value   =   1'b0    ;    

        end


    endcase

end



endmodule






