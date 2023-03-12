module  iso_trans2_data_pid_generator       (

    input   logic   clk                     ,
    input   logic   rst_n                   ,
    input   logic   mf_start_indicator      ,
    input   logic   is_in_transaction       ,

    output  logic   [7:0]   data_pid    

)   ;


localparam     [7:0]    DATA0   =   8'hc3       ;
localparam     [7:0]    DATA1   =   8'h4B       ;


typedef enum   {
    
    S_DATA0     ,
    S_DATA1

    } state_t   ;

state_t present_state, next_state ;


always_ff@(posedge clk or negedge rst_n)
begin

    if(!rst_n)
        present_state   <=  S_DATA1        ;

    else
        present_state   <=  next_state  ;

end


always_comb
begin

    case(present_state)


        S_DATA1 : begin

            if(is_in_transaction)
                next_state  =  S_DATA0 ;

            else
                next_state  =  S_DATA1 ;

        end

        S_DATA0 : begin

            if(mf_start_indicator || is_in_transaction)
                next_state  =  S_DATA1 ;

            else
                next_state  =  S_DATA0 ;

        end

        default : begin

            next_state  =   S_DATA1     ;

        end

    endcase

end

assign  data_pid = ( present_state == S_DATA1 ) ? DATA1 : DATA0 ;


endmodule


