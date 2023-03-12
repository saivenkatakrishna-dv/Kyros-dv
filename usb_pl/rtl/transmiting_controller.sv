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



localparam  ISOCHRONUS  =   2'b11   ;
localparam  LOW_SPEED   =   2'b00   ;
localparam  FULL_SPEED  =   2'b01   ;
localparam  HIGH_SPEED  =   2'b10   ;
localparam  CONTROL     =   2'b00   ;



typedef enum logic  [4:0]   {


    IDLE                            ,
    IN_TRANSACTION                  ,
    OUT_TRANSACTION                 ,
    WAIT_OUT_DATA_PID               ,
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
logic   is_control              ;
logic   is_pid_ping_packet      ;
logic   force_bitstuff_err_w    ;
logic   hs_crc_comp             ;
logic   underrun_taken          ;



assign  is_isochronus           =   ( transaction_type  ==  ISOCHRONUS  )                                       ;
assign  is_high_speed           =   ( speed             ==  HIGH_SPEED  )                                       ;
assign  is_control              =   ( transaction_type  ==  CONTROL     )                                       ;
assign  is_pid_ping_packet      =   ( is_pid_ping   &&  is_high_speed   )                                       ;
assign  force_bitstuff_err_w    =   ((speed ==  FULL_SPEED ) || ( speed ==  LOW_SPEED )) && underrun_taken      ;
assign  hs_crc_comp             =   is_high_speed   && underrun_taken                                           ;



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

    if(!rst_n)
        present_state   <=  IDLE        ;
    else
        present_state   <=  next_state  ;

end



always_comb
begin

    case(present_state)

        IDLE :  begin

            if(is_control && send_setup_ack)
                next_state  =   ACK     ;

            else if(pid_valid) begin

                case({is_pid_in_i,is_pid_out_i,is_pid_ping_packet})

                    3'b100 : next_state =  IN_TRANSACTION   ;
                    3'b010 : next_state =  OUT_TRANSACTION  ;
                    3'b001 : next_state =  PING             ;
                    default: next_state =  IDLE             ; 

                endcase

            end

            else
                    next_state  =   IDLE        ;

            end

        
            IN_TRANSACTION  : begin

                if(is_control && send_zlp)
                    next_state  =   SEND_ZLP_PID    ;

                else begin

                    if((is_isochronus && (error_detected || endpoint_stalled || ~data_available)) || error_detected)
                        next_state  =   IDLE            ;

                    else if(endpoint_stalled)
                        next_state  =   STALL           ;

                    else if(~data_available)
                        next_state  =   NACK            ;

                    else
                        next_state = ISSUE_DATA_REQUEST ;
                end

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


            OUT_TRANSACTION : begin
    
                    if(is_isochronus || error_detected)
                            next_state  =   IDLE            ;

                    else if(pid_valid)
                        next_state  =   WAIT_OUT_DATA_PID   ;

                    else 
                        next_state  =   OUT_TRANSACTION     ;

                end


            WAIT_OUT_DATA_PID   :   begin

	    	if(pid_valid) begin

                    if(error_detected)
                        next_state  =   IDLE        ;

                    else if(is_high_speed && endpoint_nyet)
                        next_state  =   NYET        ;

                    else if(endpoint_stalled)
                        next_state  =   STALL       ;

                    else if(~space_available) 
                        next_state  =   NACK        ;

                    else
                            next_state  =   ACK         ;

			    end

			    else next_state = WAIT_OUT_DATA_PID ;
                end


            PING : begin

                if(error_detected)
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

        end

        WAIT_OUT_DATA_PID : begin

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

        end


    endcase

end



endmodule






