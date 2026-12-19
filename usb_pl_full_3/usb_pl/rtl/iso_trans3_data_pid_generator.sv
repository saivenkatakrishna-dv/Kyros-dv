module      iso_trans3_data_pid_generator   (

    input   logic   clk                     ,
    input   logic   rst_n                   ,
    input   logic   mf_start_indicator      ,
    input   logic   is_in_transaction       ,

    output  logic   [7:0]   data_pid    

)                                           ;


localparam     [7:0]     DATA0   =   8'hc3      ;
localparam     [7:0]     DATA1   =   8'h4B      ;
localparam     [7:0]     DATA2   =   8'h87      ;



typedef enum logic [1:0]  {

    S_DATA0     ,
    S_DATA1     ,
    S_DATA2     


    } state_t   ;

state_t present_state, next_state   ;



always_ff@(posedge clk or negedge rst_n)
begin

    if(!rst_n)
        present_state   <=  S_DATA2     ;

    else
        present_state   <=  next_state  ;

end


always_comb
begin

    case(present_state)

        S_DATA2 : begin

            if(is_in_transaction)
                next_state  =  S_DATA1 ;

            else
                next_state  =  S_DATA2 ;

        end

        S_DATA1 : begin

            if(mf_start_indicator)
                next_state  =   S_DATA2 ;

            else if(is_in_transaction)
                next_state  =   S_DATA0 ;

            else
                next_state  =   S_DATA1 ;

        end

        S_DATA0 : begin

            if(mf_start_indicator || is_in_transaction)
                next_state  =  S_DATA2 ;

            else
                next_state  =  S_DATA0 ;

        end

        default : begin

            next_state  =  S_DATA2     ;

        end
        
    endcase

end


always_comb
begin

    case(present_state)

        S_DATA2 : begin

            data_pid    =   DATA2   ;

        end

        S_DATA1 : begin

            data_pid    =   DATA1   ;

        end

        S_DATA0 : begin

            data_pid    =   DATA0   ;

        end

        default : begin

            data_pid    =   DATA2   ;

        end

    endcase

end



endmodule

